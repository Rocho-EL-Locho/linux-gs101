// SPDX-License-Identifier: GPL-2.0-only
/*
 * DSIM0 - MIPI DSI controller of the gs101, DSI host for the panel.
 * Commands go, as on Android, in HS mode via the SFR FIFOs
 * (DSIM_PAYLOAD/DSIM_PKTHDR); the DSIM interleaves them itself with the
 * frame transfers. At boot the bootloader state is adopted;
 * from the first off/on on, the driver stops and initializes DSIM and
 * D-PHY itself (phase 5b, sequences in gs101_dsim_seq.c). CMU_DISP has
 * no mainline driver; the clocks stay as the bootloader set
 * them.
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>

#include <drm/drm_bridge.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_panel.h>
#include <drm/panel-samsung-s6e3fc3.h>
#include <video/mipi_display.h>

#include "gs101_drm.h"
#include "gs101_dsim_seq.h"
#include "gs101_hiber.h"
#include "gs101_hw.h"
#include "gs101_regs.h"

/* like Android MIPI_WR_TIMEOUT: enough to wait for the first frame after TE-on */
#define GS101_DSIM_FIFO_TIMEOUT_US	80000
#define GS101_DSIM_RX_TIMEOUT_US	100000

/* Recovery after a DSI hang (spec 5b 4.5) */
#define GS101_DSIM_RECOVER_GAP		(10 * HZ)
#define GS101_DSIM_RECOVER_STREAK	3
/* Hibernation step 3: autosuspend like Android's dsim_probe (ULPS after 20 ms without command) */
#define GS101_DSIM_AUTOSUSPEND_MS	20

static bool lp_cmds;
module_param(lp_cmds, bool, 0644);
MODULE_PARM_DESC(lp_cmds, "DSI-Befehle im LP- statt HS-Modus senden (Notschalter, Spec 4.3)");

bool gs101_dsim_keep;
module_param_named(dsim_keep, gs101_dsim_keep, bool, 0644);
MODULE_PARM_DESC(dsim_keep, "DSIM bei Display aus nie stoppen (Verhalten 5a, Notschalter Spec 5b 4.8)");

/*
 * 5e.1, kill switch: when set, the connector offers only the 60 Hz mode
 * (mode_valid of the CRTC, gs101_decon.c; takes effect at the next query of
 * the modes and in every modeset), and debugfs "hz" rejects 90 Hz. It does
 * not change an already running 90 Hz mode.
 */
bool gs101_nur_60hz;
module_param_named(nur_60hz, gs101_nur_60hz, bool, 0644);
MODULE_PARM_DESC(nur_60hz, "Nur der 60-Hz-Modus: Connector meldet 90 Hz nicht, Umschalten auf 90 Hz gesperrt (Notschalter, Plan 5e.1)");

/*
 * 5e.1 step 5: idle lowering. Shape from Android's panel_idle
 * (exynos_panel: with a static frame the kernel lowers the panel rate, the
 * DRM mode stays, the next commit raises it again), numbers from
 * SurfaceFlinger (ro.surface_flinger.set_idle_timer_ms=1500), because on the
 * S6E3FC3 only SurfaceFlinger goes to 60 Hz after idle and phoc
 * has no such rule. Switch names like Android's sysfs nodes.
 */
static bool gs101_panel_idle = true;
module_param_named(panel_idle, gs101_panel_idle, bool, 0644);
MODULE_PARM_DESC(panel_idle, "Leerlauf-Absenkung: Panel im 90-Hz-Modus nach idle_delay_ms ohne Bild auf 60 Hz, beim nächsten Bild zurück (5e.1 Schritt 5; 0 = aus)");

static unsigned int gs101_idle_delay_ms = 1500;
module_param_named(idle_delay_ms, gs101_idle_delay_ms, uint, 0644);
MODULE_PARM_DESC(idle_delay_ms, "Leerlauf-Absenkung: Wartezeit nach dem letzten Bild in ms (Vorgabe 1500 wie Androids set_idle_timer_ms, mindestens 100)");

static int gs101_idle_min_dbv = S6E3FC3_IDLE_MIN_DBV;
module_param_named(idle_min_dbv, gs101_idle_min_dbv, int, 0644);
MODULE_PARM_DESC(idle_min_dbv, "Leerlauf-Absenkung nur über dieser Panel-Helligkeit (DBV, Vorgabe 146 = Androids untere Zone 11/255; darunter bleibt es bei 90 Hz)");

/*
 * Cap for the power saving mode: at most 60 Hz, even if the UI has set
 * the 90 Hz mode. Takes effect from the next frame; unlike
 * nur_60hz the mode list stays as it is.
 */
static bool gs101_hoechstens_60hz;
module_param_named(hoechstens_60hz, gs101_hoechstens_60hz, bool, 0644);
MODULE_PARM_DESC(hoechstens_60hz, "Energiesparmodus: Panel höchstens 60 Hz, zur Laufzeit umschaltbar");

static bool gs101_video_60hz = true;
module_param_named(video_60hz, gs101_video_60hz, bool, 0644);
MODULE_PARM_DESC(video_60hz, "Bei Videos mit höchstens 30 Bildern/s geht das Panel auf 60 Hz wie unter Android (0 = aus)");

/* shortest delay: do not lower into the frame just triggered */
#define GS101_IDLE_MIN_MS	100

enum gs101_dsim_state {
	GS101_DSIM_ADOPTED,	/* bootloader state adopted (boot) */
	GS101_DSIM_ON,		/* selbst initialisiert */
	GS101_DSIM_OFF,		/* gestoppt: PLL aus, PHY isoliert */
	GS101_DSIM_ERROR,	/* Init gescheitert */
	GS101_DSIM_ULPS,	/* Runtime-Suspend: ULPS, PLL aus, PHY isoliert (Hibernation) */
};

static const char * const gs101_dsim_state_name[] = {
	[GS101_DSIM_ADOPTED] = "übernommen",
	[GS101_DSIM_ON] = "an",
	[GS101_DSIM_OFF] = "aus",
	[GS101_DSIM_ERROR] = "fehler",
	[GS101_DSIM_ULPS] = "ulps",
};

struct gs101_dsim {
	struct device *dev;
	void __iomem *regs;
	void __iomem *dphy;
	void __iomem *bias;
	phys_addr_t regs_phys;
	phys_addr_t dphy_phys;
	phys_addr_t bias_phys;
	struct regmap *pmu;		/* PHY isolation via SMC, optional */
	struct regmap *sysreg;		/* D-PHY-Reset (SYSREG_DISP), optional */
	struct pinctrl *pins;		/* TE-Pin, optional */
	struct pinctrl_state *te_on;
	struct pinctrl_state *te_off;
	struct gs101_seq_ctx seq;	/* Bereiche DSIM, D-PHY, Bias, SYSREG */
	struct mutex cmd_lock;		/* SFR FIFOs, ESCMODE, state, sequences */
	enum gs101_dsim_state state;
	int idle_ip;			/* like Android's exynos_drm_dsim: busy from init to stop */
	bool phy_isolated;		/* PMU-Isolation an: D-PHY nicht lesen */
	unsigned int inits;
	unsigned int stops;
	unsigned int init_errors;
	struct work_struct recover_work;
	struct dentry *recover_file;
	struct gs101_pd pd;		/* Phase 5d.2: domains DPU/DISP */
	struct device_link *dev_link;	/* Hibernation Schritt 4: DSIM → DECON (Runtime-PM) */
	unsigned long next_recover;	/* jiffies: earliest next recovery */
	unsigned int recover_frames;	/* DECON frame-done counter at the last recovery */
	unsigned int recover_streak;	/* Rettungen ohne Bild dazwischen */
	unsigned int recoveries;
	/*
	 * 5e.1: init and ULPS exit per frame rate (index
	 * gs101_dsim_rate_idx()), equally long. The sequence of the
	 * DSIM rate @hz is replayed - on display on, on every hibernation exit, in
	 * the recovery.
	 */
	struct gs101_seq_op init_ops[GS101_RATES][GS101_SEQ_MAX_OPS];
	struct gs101_seq_op stop_ops[GS101_SEQ_MAX_OPS];
	int n_init;
	int n_stop;
	/* Hibernation step 2 (measuring aid): ULPS sequences and result of the last probe */
	struct gs101_seq_op ulps_in_ops[GS101_SEQ_MAX_OPS];
	struct gs101_seq_op ulps_out_ops[GS101_RATES][GS101_SEQ_MAX_OPS];
	int n_ulps_in;
	int n_ulps_out;
	/*
	 * 5e.1 frame rate (plan section 4.1), under cmd_lock:
	 * @hz_soll: configured frame rate = that of the DRM mode or the one fixed
	 *	by hand (@hz_fest). Applies to the next full init.
	 * @hz: DSIM rate - what UNDERRUN_CTRL/CMD_TE_CTRL1 were last written for
	 *	or what the next init/the next ULPS exit writes.
	 *	Never below the panel's frame rate (otherwise 45 frames/s).
	 */
	unsigned int hz_soll;
	unsigned int hz;
	unsigned int hz_reg_writes;	/* registers switched during operation (otherwise only remembered) */
	/*
	 * Frame-rate lock: one switch at a time. The DECON flush holds it
	 * from the decision until after the frame is triggered
	 * (gs101_dsim_flush_begin/_end), debugfs "hz" and the
	 * idle lowering take it as well. Order: hz_lock, then
	 * the panel lock, then cmd_lock. The fields below are
	 * under hz_lock; debugfs reads the counters without the lock.
	 */
	struct mutex hz_lock;
	unsigned int hz_modus;		/* Bildrate des DRM-Modus (Commit bzw. Einschalten) */
	unsigned int hz_fest;		/* debugfs "hz": 60/90 = by hand, 0 = mode */
	unsigned int hz_wechsel;	/* panel commands for switching (mode, debugfs "hz") */
	unsigned int hz_fehler;		/* gescheiterte Panel-Befehle (Umschalten und Anheben) */
	unsigned int modus_nahtlos;	/* mode switches in the flush (without off/on) */
	unsigned int modus_voll;	/* mode switches with full init (off/on, enable) */
	/* 5e.1 Schritt 5: Leerlauf-Absenkung */
	struct delayed_work idle_work;
	unsigned long last_flush;	/* jiffies of the last triggered frame */
	unsigned int idle_ab;		/* Panel auf 60 Hz abgesenkt */
	unsigned int idle_auf;		/* back to 90 Hz before the next frame */
	unsigned int idle_dunkel;	/* nicht abgesenkt: untere Helligkeitszone */
	unsigned int idle_fehler;	/* Befehl zum Absenken gescheitert */
	/* Videotakt (gs101_video_takt) */
	ktime_t bild_zeit;		/* Zeitpunkt des letzten Flushs */
	unsigned int video_bilder;	/* langsame Bilder in Folge */
	unsigned int video_ab;		/* lowered to 60 Hz while a video plays */
	struct dentry *hz_file;
	struct dentry *ulps_file;
	unsigned int ulps_ok, ulps_fehler;
	/* Hibernation Schritt 3: Runtime-PM (ULPS) wie Androids dsim_runtime_suspend/_resume */
	unsigned int rpm_ulps_in, rpm_ulps_out, rpm_err;
	struct {
		u32 dphy_vor, dphy_ulps, dphy_nach, link1_nach, link1_befehl;
		int ret_ein, ret_aus, ret_lesen, ret_nop;
		u8 power_mode;
		s64 us_ein, us_aus;
	} ulps;
	struct mipi_dsi_host host;
	struct drm_panel *panel;
	struct drm_encoder encoder;
};

static inline struct gs101_dsim *host_to_dsim(struct mipi_dsi_host *host)
{
	return container_of(host, struct gs101_dsim, host);
}

static inline struct gs101_dsim *encoder_to_dsim(struct drm_encoder *encoder)
{
	return container_of(encoder, struct gs101_dsim, encoder);
}

/* Run under cmd_lock; "best effort" see gs101_seq_run() */
static int gs101_dsim_run(struct gs101_dsim *dsim, const struct gs101_seq_op *ops,
			  int n, const char *what, bool best_effort)
{
	lockdep_assert_held(&dsim->cmd_lock);
	return gs101_seq_run(&dsim->seq, ops, n, what, best_effort);
}

/* Folgen der DSIM-Rate; cmd_lock gehalten */
static const struct gs101_seq_op *gs101_dsim_init_ops(struct gs101_dsim *dsim)
{
	lockdep_assert_held(&dsim->cmd_lock);
	return dsim->init_ops[max(gs101_dsim_rate_idx(dsim->hz), 0)];
}

static const struct gs101_seq_op *gs101_dsim_ulps_out_ops(struct gs101_dsim *dsim)
{
	lockdep_assert_held(&dsim->cmd_lock);
	return dsim->ulps_out_ops[max(gs101_dsim_rate_idx(dsim->hz), 0)];
}

static void gs101_dsim_te_pins(struct gs101_dsim *dsim, bool on)
{
	int ret;

	if (!dsim->pins)
		return;
	ret = pinctrl_select_state(dsim->pins, on ? dsim->te_on : dsim->te_off);
	if (ret)
		dev_warn(dsim->dev, "TE-Pin %s: %d\n", on ? "an" : "aus", ret);
}

/*
 * PMU MIPI_DCPHY_M4M4 bit 0 (Android phy-exynos-mipi.c, ISO_BYPASS):
 * 1 = PHY on, 0 = isolated. Only via regmap_update_bits - on gs101 this
 * runs as SMC RMW in EL3 without non-secure read access to the PMU.
 * Returns 0 if switched, -ENODEV without PMU (review 5b: the
 * read paths depend on the result, not on the DSIM state).
 */
static int gs101_dsim_phy_power(struct gs101_dsim *dsim, bool on)
{
	int ret;

	if (!dsim->pmu)
		return -ENODEV;
	ret = regmap_update_bits(dsim->pmu, GS101_PHY_CTRL_MIPI_DCPHY_M4M4,
				 MIPI_PHY_ISO_BYPASS, on ? MIPI_PHY_ISO_BYPASS : 0);
	if (ret)
		dev_warn(dsim->dev, "PMU: PHY %s fehlgeschlagen: %d\n",
			 on ? "einschalten" : "isolieren", ret);
	return ret;
}

static int gs101_dsim_show(struct seq_file *s, void *data)
{
	struct gs101_dsim *dsim = dev_get_drvdata(s->private);
	static const struct {
		const char *name;
		u32 reg;
	} regs[] = {
		{ "VERSION     ", DSIM_VERSION },
		{ "LINK_STATUS0", DSIM_LINK_STATUS0 },
		{ "LINK_STATUS1", DSIM_LINK_STATUS1 },
		{ "LINK_STATUS2", DSIM_LINK_STATUS2 },
		{ "LINK_STATUS3", DSIM_LINK_STATUS3 },
		{ "MIPI_STATUS ", DSIM_MIPI_STATUS },
		{ "DPHY_STATUS ", DSIM_DPHY_STATUS },
		{ "CLK_CTRL    ", DSIM_CLK_CTRL },
		{ "ESCMODE     ", DSIM_ESCMODE },
		{ "CONFIG      ", DSIM_CONFIG },
		{ "INTSRC      ", DSIM_INTSRC },
		{ "FIFOCTRL    ", DSIM_FIFOCTRL },
	};
	unsigned int i;

	guard(mutex)(&dsim->cmd_lock);
	seq_printf(s, "Zustand      %s\n", gs101_dsim_state_name[dsim->state]);
	seq_printf(s, "Inits        %u (Fehler %u)\n", dsim->inits, dsim->init_errors);
	seq_printf(s, "Stopps       %u\n", dsim->stops);
	seq_printf(s, "Rettungen    %u (in Folge %u)\n", dsim->recoveries, dsim->recover_streak);
	seq_printf(s, "Abläufe      Init %d, Stopp %d, ULPS-Eintritt %d, ULPS-Austritt %d Schritte\n",
		   dsim->n_init, dsim->n_stop, dsim->n_ulps_in, dsim->n_ulps_out);
	seq_printf(s, "Bildrate     eingestellt %u Hz, DSIM %u Hz (Modus %u, von Hand %u, Wechsel %u, Fehler %u, Register im Betrieb umgestellt %u)\n",
		   dsim->hz_soll, dsim->hz, READ_ONCE(dsim->hz_modus), READ_ONCE(dsim->hz_fest),
		   READ_ONCE(dsim->hz_wechsel), READ_ONCE(dsim->hz_fehler),
		   dsim->hz_reg_writes);
	if (dsim->ulps_ok || dsim->ulps_fehler)
		seq_printf(s, "ULPS-Probe   ok %u, Fehler %u; zuletzt DPHY_STATUS vor 0x%08x, im ULPS 0x%08x, nach 0x%08x, LINK_STATUS1 nach Austritt 0x%08x, nach Befehl 0x%08x, Eintritt %d (%lld µs), Austritt %d (%lld µs), NOP %d, Lesen %d (Power-Mode 0x%02x)\n",
			   dsim->ulps_ok, dsim->ulps_fehler, dsim->ulps.dphy_vor, dsim->ulps.dphy_ulps,
			   dsim->ulps.dphy_nach, dsim->ulps.link1_nach, dsim->ulps.link1_befehl,
			   dsim->ulps.ret_ein, dsim->ulps.us_ein, dsim->ulps.ret_aus, dsim->ulps.us_aus,
			   dsim->ulps.ret_nop, dsim->ulps.ret_lesen, dsim->ulps.power_mode);
	seq_printf(s, "Runtime-PM   ULPS-Eintritte %u, -Austritte %u, Fehler %u, Nutzung %d\n",
		   dsim->rpm_ulps_in, dsim->rpm_ulps_out, dsim->rpm_err,
		   atomic_read(&dsim->dev->power.usage_count));
	seq_printf(s, "PMU/SYSREG/TE %s/%s/%s\n", dsim->pmu ? "ja" : "nein",
		   dsim->sysreg ? "ja" : "nein", dsim->pins ? "ja" : "nein");
	seq_printf(s, "Domäne       %s (an %u, aus %u)\n",
		   dsim->pd.held ? "gehalten" : "abgegeben", dsim->pd.ons, dsim->pd.offs);
	seq_printf(s, "Panel        %s\n", dsim->panel ? "angemeldet" : "-");
	seq_printf(s, "Gerätelink   %s\n", dsim->dev_link ? "DECON" : "-");
	/* without device link nobody holds the DECON's cmu_dpu clocks (step 4) */
	if (!dsim->dev_link) {
		seq_puts(s, "# kein Gerätelink zum DECON: Register nicht gelesen\n");
		return 0;
	}
	if (!gs101_pd_active(&dsim->pd)) {
		seq_puts(s, "# Domäne aus: Register nicht gelesen\n");
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(s, "%s 0x%08x\n", regs[i].name,
			   readl(dsim->regs + regs[i].reg));
	/* isolierte PHY nicht lesen (Spec 5b 4.8, Review 5b) */
	if (dsim->phy_isolated) {
		seq_puts(s, "D-PHY        isoliert, nicht gelesen\n");
	} else {
		seq_printf(s, "PLL_CON0     0x%08x\n", readl(dsim->dphy + DPHY_PLL_CON(0)));
		seq_printf(s, "PLL_STAT0    0x%08x\n", readl(dsim->dphy + DPHY_PLL_STAT0));
	}
	gs101_pd_idle(&dsim->pd);
	return 0;
}

static void gs101_dsim_reg_line(struct seq_file *s, const char *blk,
				phys_addr_t base, u32 off, u32 val)
{
	seq_printf(s, "%-14s 0x%08llX +0x%04X = 0x%08X\n", blk,
		   (unsigned long long)base + off, off, val);
}

/*
 * All DSIM and D-PHY registers in the line format of scripts/dpu-regdump.py,
 * so that they can be compared directly with docs/phase5/2026-10-13-regdump-2.txt.
 * FIFOs (PKTHDR, PAYLOAD, RXFIFO) are left out as there; reading RXFIFO
 * would pop data.
 */
static int gs101_dsim_regs_show(struct seq_file *s, void *data)
{
	struct gs101_dsim *dsim = dev_get_drvdata(s->private);
	u32 off;

	guard(mutex)(&dsim->cmd_lock);
	if (!dsim->dev_link) {
		seq_puts(s, "# kein Gerätelink zum DECON: nicht gelesen\n");
		return 0;
	}
	if (!gs101_pd_active(&dsim->pd)) {
		seq_puts(s, "# Domäne aus: nicht gelesen\n");
		return 0;
	}
	for (off = 0; off <= DSIM_REGS_END; off += 4) {
		if (off == DSIM_PKTHDR || off == DSIM_PAYLOAD || off == DSIM_RXFIFO)
			continue;
		gs101_dsim_reg_line(s, "DSIM0", dsim->regs_phys, off,
				    readl(dsim->regs + off));
	}
	if (dsim->phy_isolated) {
		seq_puts(s, "# D-PHY isoliert: nicht gelesen\n");
		gs101_pd_idle(&dsim->pd);
		return 0;
	}
	for (off = 0; off < DPHY_BIAS_SIZE; off += 4)
		gs101_dsim_reg_line(s, "DCPHY", dsim->bias_phys, off,
				    readl(dsim->bias + off));
	for (off = 0; off < DPHY_REGS_SIZE; off += 4)
		gs101_dsim_reg_line(s, "DCPHY", dsim->bias_phys, DPHY_BIAS_SIZE + off,
				    readl(dsim->dphy + off));
	gs101_pd_idle(&dsim->pd);
	return 0;
}

static int gs101_dsim_map(struct platform_device *pdev, const char *name,
			  void __iomem **base, phys_addr_t *phys)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	*base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(*base))
		return PTR_ERR(*base);
	*phys = res->start;
	return 0;
}

/*
 * DSI hang: a complete off/on like Android's exynos_recovery, under
 * a single set of modeset locks. Not via drm_atomic_helper_suspend/
 * resume: resume replaces the states without locks (drm_mode_config_reset)
 * and would thus run into concurrent commits from phoc (review 5b). Always in
 * the work item, never in the commit itself - that already holds the locks.
 */
static void gs101_dsim_recover_work(struct work_struct *work)
{
	struct gs101_dsim *dsim = container_of(work, struct gs101_dsim, recover_work);
	struct drm_device *drm = dsim->encoder.dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_atomic_commit *state;
	struct gs101_hiber *hiber;
	bool done = false;
	int ret;

	if (!drm)
		return;
	/*
	 * Hibernation (step 4): block during the recovery and exit
	 * beforehand (before the locks: the exit is a commit of its own).
	 * If self refresh remains anyway (exit failed or
	 * disabled), the off/on below runs from self refresh.
	 * Android does not block during recovery (decon_trigger_recovery); the
	 * port needs the block so that no entry runs between off
	 * and on.
	 */
	hiber = gs101_decon_hiber(drm_crtc_from_index(drm, 0));
	gs101_hiber_block_exit(hiber);
	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	/*
	 * under the locks: neither switch on during shutdown nor with display
	 * off. Hibernation (step 4): in self refresh the display is
	 * on for the user (effectively_active); the off/on then runs from
	 * self refresh (display off from hibernation, then on).
	 */
	if (system_state != SYSTEM_RUNNING ||
	    !drm_atomic_crtc_effectively_active(drm_crtc_from_index(drm, 0)->state))
		goto unlock;
	dev_warn(dsim->dev, "Rettung: Anzeige aus und wieder an\n");
	state = drm_atomic_helper_duplicate_state(drm, &ctx);
	if (IS_ERR(state)) {
		ret = PTR_ERR(state);
		goto unlock;
	}
	ret = drm_atomic_helper_disable_all(drm, &ctx);
	if (!ret)
		ret = drm_atomic_helper_commit_duplicated_state(state, &ctx);
	drm_atomic_commit_put(state);
	done = true;
unlock:
	DRM_MODESET_LOCK_ALL_END(drm, ctx, ret);
	gs101_hiber_unblock_enter(hiber);

	scoped_guard(mutex, &dsim->cmd_lock) {
		if (done) {
			dsim->recoveries++;
		} else {
			/* nothing recovered: do not consume the interval and sequence counter */
			dsim->recover_streak = 0;
			dsim->next_recover = jiffies;
		}
	}
	if (done)
		dev_info(dsim->dev, "Rettung fertig (%d)\n", ret);
	else
		dev_info(dsim->dev, "Rettung übersprungen: Anzeige aus oder Herunterfahren (%d)\n",
			 ret);
}

/* cmd_lock held; @forced (debugfs) bypasses interval and sequence counter */
static void gs101_dsim_request_recover(struct gs101_dsim *dsim, bool forced)
{
	struct drm_device *drm = dsim->encoder.dev;
	unsigned int frames;

	lockdep_assert_held(&dsim->cmd_lock);
	if (!drm)
		return;		/* not bound yet (panel probe) */
	frames = gs101_decon_frames(drm_crtc_from_index(drm, 0));
	if (!forced) {
		if (time_before(jiffies, dsim->next_recover))
			return;
		if (frames != dsim->recover_frames)
			dsim->recover_streak = 0;
		if (dsim->recover_streak >= GS101_DSIM_RECOVER_STREAK) {
			dev_err_ratelimited(dsim->dev,
				"%u Rettungen ohne Bild dazwischen: keine weitere\n",
				dsim->recover_streak);
			return;
		}
	}
	/* forced recoveries (debugfs) do not consume the budget of the automatic ones */
	if (!forced) {
		dsim->recover_streak++;
		dsim->recover_frames = frames;
		dsim->next_recover = jiffies + GS101_DSIM_RECOVER_GAP;
	}
	schedule_work(&dsim->recover_work);
}

static ssize_t gs101_dsim_recover_write(struct file *file, const char __user *ubuf,
					size_t len, loff_t *ppos)
{
	struct gs101_dsim *dsim = file->private_data;
	bool go;
	int ret;

	ret = kstrtobool_from_user(ubuf, len, &go);
	if (ret)
		return ret;
	if (go) {
		guard(mutex)(&dsim->cmd_lock);
		gs101_dsim_request_recover(dsim, true);
	}
	return len;
}

static const struct file_operations gs101_dsim_recover_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = gs101_dsim_recover_write,
	.llseek = noop_llseek,
};

static void gs101_dsim_dump(struct gs101_dsim *dsim, const char *what)
{
	dev_err_ratelimited(dsim->dev,
		"%s: INTSRC 0x%08x FIFOCTRL 0x%08x LINK_STATUS0-3 0x%08x 0x%08x 0x%08x 0x%08x\n",
		what, readl(dsim->regs + DSIM_INTSRC),
		readl(dsim->regs + DSIM_FIFOCTRL),
		readl(dsim->regs + DSIM_LINK_STATUS0),
		readl(dsim->regs + DSIM_LINK_STATUS1),
		readl(dsim->regs + DSIM_LINK_STATUS2),
		readl(dsim->regs + DSIM_LINK_STATUS3));
}

/* Waits until all bits of @mask in FIFOCTRL are set (@set) or cleared */
static int gs101_dsim_wait_fifo(struct gs101_dsim *dsim, u32 mask, bool set)
{
	u32 v;

	return readl_poll_timeout(dsim->regs + DSIM_FIFOCTRL, v,
				  set ? (v & mask) == mask : !(v & mask),
				  10, GS101_DSIM_FIFO_TIMEOUT_US);
}

/* Send one packet via the SFR FIFOs and wait until it has left the link */
static int gs101_dsim_send(struct gs101_dsim *dsim,
			   const struct mipi_dsi_packet *pkt, bool bta)
{
	size_t off;
	int ret;

	writel(INTSRC_SFR_PH_FIFO_EMPTY | INTSRC_SFR_PL_FIFO_EMPTY,
	       dsim->regs + DSIM_INTSRC);

	for (off = 0; off < pkt->payload_length; off += 4) {
		ret = gs101_dsim_wait_fifo(dsim, FIFOCTRL_FULL_PL_SFR, false);
		if (ret)
			goto err;
		writel(gs101_dsi_payload_word(pkt->payload, pkt->payload_length, off),
		       dsim->regs + DSIM_PAYLOAD);
	}

	ret = gs101_dsim_wait_fifo(dsim, FIFOCTRL_FULL_PH_SFR, false);
	if (ret)
		goto err;
	writel(gs101_dsi_hdr_word(pkt->header, bta), dsim->regs + DSIM_PKTHDR);

	ret = gs101_dsim_wait_fifo(dsim, FIFOCTRL_EMPTY_PH_SFR |
				   FIFOCTRL_EMPTY_PL_SFR, true);
	if (ret)
		goto err;
	return 0;

err:
	gs101_dsim_dump(dsim, "DSI-Senden hängt");
	gs101_dsim_request_recover(dsim, false);
	return ret;
}

static ssize_t gs101_dsim_read(struct gs101_dsim *dsim,
			       const struct mipi_dsi_msg *msg,
			       const struct mipi_dsi_packet *pkt)
{
	u8 max_size[2] = { msg->rx_len & 0xff, msg->rx_len >> 8 };
	struct mipi_dsi_msg max_msg = {
		.channel = msg->channel,
		.type = MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE,
		.tx_len = sizeof(max_size),
		.tx_buf = max_size,
	};
	struct mipi_dsi_packet max_pkt;
	size_t long_len, got = 0;
	u8 *buf = msg->rx_buf;
	unsigned int i;
	int ret;
	u32 v;

	ret = mipi_dsi_create_packet(&max_pkt, &max_msg);
	if (ret)
		return ret;

	writel(INTSRC_RX_DATA_DONE, dsim->regs + DSIM_INTSRC);
	ret = gs101_dsim_send(dsim, &max_pkt, false);
	if (ret)
		return ret;
	ret = gs101_dsim_send(dsim, pkt, true);
	if (ret)
		return ret;

	ret = readl_poll_timeout(dsim->regs + DSIM_INTSRC, v,
				 v & INTSRC_RX_DATA_DONE, 50,
				 GS101_DSIM_RX_TIMEOUT_US);
	if (ret) {
		gs101_dsim_dump(dsim, "keine DSI-Antwort");
		return ret;
	}

	ret = gs101_dsi_rx_header(readl(dsim->regs + DSIM_RXFIFO), buf,
				  msg->rx_len, &long_len);
	if (ret > 0)
		got = ret;
	while (ret >= 0 && got < long_len) {
		size_t n = min_t(size_t, 4, long_len - got);

		gs101_dsi_rx_unpack(readl(dsim->regs + DSIM_RXFIFO), buf + got, n);
		got += n;
	}

	/* discard the rest (checksum, EoT, padding) */
	for (i = 0; i < 64 && !(readl(dsim->regs + DSIM_FIFOCTRL) & FIFOCTRL_EMPTY_RX); i++)
		readl(dsim->regs + DSIM_RXFIFO);

	if (ret < 0) {
		dev_warn_ratelimited(dsim->dev, "DSI-Lesen 0x%02x fehlgeschlagen: %d\n",
				     msg->tx_len ? ((const u8 *)msg->tx_buf)[0] : 0, ret);
		return ret;
	}
	return got;
}

static ssize_t gs101_dsim_transfer(struct mipi_dsi_host *host,
				   const struct mipi_dsi_msg *msg)
{
	struct gs101_dsim *dsim = host_to_dsim(host);
	bool lp = lp_cmds || (msg->flags & MIPI_DSI_MSG_USE_LPM);
	struct mipi_dsi_packet pkt;
	ssize_t ret;

	ret = mipi_dsi_create_packet(&pkt, msg);
	if (ret)
		return ret;

	/*
	 * Display off or init failed: fail immediately, without waking the
	 * domain. Deliberate deviation: Android's dsim_host_transfer wakes first
	 * and then refuses (WARN, -EPERM).
	 */
	scoped_guard(mutex, &dsim->cmd_lock) {
		if (dsim->state == GS101_DSIM_OFF)
			return -ENODEV;
		if (dsim->state == GS101_DSIM_ERROR)
			return -EIO;
	}

	/*
	 * Hibernation step 3, like Android's dsim_host_transfer: take the reference
	 * before cmd_lock (wakes the DSIM from ULPS, the callback takes cmd_lock
	 * itself), then drop it with autosuspend.
	 *
	 * HIBERNATION COMMAND PATH (step 4, plan risk 2): in hibernation a
	 * command, as on Android, only wakes the DSIM - via the device link
	 * also the domains and cmu_dpu clocks of the DECON, the DECON itself stays
	 * stopped, there is no frame. If the DSIM blocked commands after the ULPS
	 * exit until the first frame (CMD_LOCK, to be measured on the device), an
	 * exit with a frame would be needed here instead: gs101_hiber_block_exit()
	 * + gs101_hiber_unblock_enter() before the reference. That would only work
	 * from outside a commit (backlight sysfs) - panel commands from the
	 * commit tail (panel bridge enable/disable) would otherwise run into their
	 * own commit (blocking commit under modeset locks). That would need
	 * an "in commit" flag and the asynchronous exit.
	 */
	ret = pm_runtime_resume_and_get(dsim->dev);
	if (ret) {
		dev_err_ratelimited(dsim->dev, "Runtime-Resume vor dem Befehl: %zd\n", ret);
		return ret;
	}

	scoped_guard(mutex, &dsim->cmd_lock) {
		/* check again: a failed ULPS exit sets "error" */
		if (dsim->state == GS101_DSIM_OFF) {
			ret = -ENODEV;
		} else if (dsim->state != GS101_DSIM_ON && dsim->state != GS101_DSIM_ADOPTED) {
			ret = -EIO;
		} else {
			if (lp)
				writel(readl(dsim->regs + DSIM_ESCMODE) | ESCMODE_CMD_LPDT,
				       dsim->regs + DSIM_ESCMODE);

			if (msg->rx_len)
				ret = gs101_dsim_read(dsim, msg, &pkt);
			else
				ret = gs101_dsim_send(dsim, &pkt, false) ?: msg->tx_len;

			if (lp)
				writel(readl(dsim->regs + DSIM_ESCMODE) & ~ESCMODE_CMD_LPDT,
				       dsim->regs + DSIM_ESCMODE);
		}
	}

	pm_runtime_put_autosuspend(dsim->dev);
	return ret;
}

/*
 * Hibernation step 3: runtime PM like Android's dsim_runtime_suspend/
 * _resume (exynos_drm_dsim.c). Display on holds a reference (gs101_pd_on);
 * only when it is dropped and no DSI command is running any more does the DSIM
 * enter ULPS after 20 ms (autosuspend): sequence like dsim_reg_stop_and_enter_ulps,
 * PLL off, PHY isolated, idle-ip idle. Resume from ULPS: PHY on, full
 * init including ULPS exit and start (dsim_reg_init +
 * dsim_reg_exit_ulps_and_start), idle-ip busy. From "off" and
 * "error" both do nothing: display off drops the reference only after its
 * own stop. genpd calls suspend before powering off and
 * resume after powering on the domain, the registers are reachable in both
 * callbacks. Both take cmd_lock: whoever holds cmd_lock must not
 * trigger a synchronous runtime resume/suspend.
 *
 * As long as there is no trigger (hibernation step 4), the DSIM never drops
 * its reference with the display on; the callbacks then only run at
 * display off and do nothing.
 */
static int gs101_dsim_runtime_suspend(struct device *dev)
{
	struct gs101_dsim *dsim = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&dsim->cmd_lock);
	if (dsim->state != GS101_DSIM_ON && dsim->state != GS101_DSIM_ADOPTED)
		return 0;
	if (dsim->phy_isolated) {
		/* isolierte D-PHY nicht anfassen (Review 5c) */
		dev_warn(dsim->dev, "ULPS-Eintritt: D-PHY isoliert, Ablauf übersprungen\n");
		dsim->rpm_err++;
	} else {
		/*
		 * Keep TE away until after the start on exit (deviation from
		 * Android, see gs101_dsim_ulps_probe): a TE event during the
		 * re-setup locks the DSIM (CMD_LOCK) until the next frame.
		 */
		gs101_dsim_te_pins(dsim, false);
		/* like dsim_reg_stop_and_enter_ulps(): the CAL continues even after an error */
		ret = gs101_dsim_run(dsim, dsim->ulps_in_ops, dsim->n_ulps_in,
				     "ULPS-Eintritt", true);
		if (ret)
			dsim->rpm_err++;
		dsim->phy_isolated = !gs101_dsim_phy_power(dsim, false);
	}
	dsim->state = GS101_DSIM_ULPS;
	dsim->rpm_ulps_in++;
	exynos_update_ip_idle_status(dsim->idle_ip, EXYNOS_IDLE_IP_RUHEND);
	return 0;
}

static int gs101_dsim_runtime_resume(struct device *dev)
{
	struct gs101_dsim *dsim = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&dsim->cmd_lock);
	if (dsim->state != GS101_DSIM_ULPS)
		return 0;
	exynos_update_ip_idle_status(dsim->idle_ip, EXYNOS_IDLE_IP_BESCHAEFTIGT);
	ret = gs101_dsim_phy_power(dsim, true);
	if (ret == -ENODEV)
		ret = 0;		/* without PMU: never isolated */
	if (!ret) {
		dsim->phy_isolated = false;
		/* 5e.1: the sequence of the current frame rate (TE guard, underrun) */
		ret = gs101_dsim_run(dsim, gs101_dsim_ulps_out_ops(dsim),
				     dsim->n_ulps_out, "ULPS-Austritt", false);
	}
	dsim->rpm_ulps_out++;
	/* after the start TE no longer disturbs; after an error the recovery sets it anyway */
	gs101_dsim_te_pins(dsim, true);
	if (ret) {
		/*
		 * like a failed init: state "error", trigger the recovery (off/on).
		 * Return 0 like Android - an error here would block the
		 * runtime PM of the DSIM until reboot.
		 */
		dsim->rpm_err++;
		dsim->state = GS101_DSIM_ERROR;
		gs101_dsim_dump(dsim, "ULPS-Austritt fehlgeschlagen");
		gs101_dsim_request_recover(dsim, false);
		return 0;
	}
	dsim->state = GS101_DSIM_ON;
	return 0;
}

static const struct dev_pm_ops gs101_dsim_pm_ops = {
	RUNTIME_PM_OPS(gs101_dsim_runtime_suspend, gs101_dsim_runtime_resume, NULL)
};

/*
 * Hibernation, step 2 of the plan (measuring aid, to be removed later):
 * debugfs "ulps-probe", write <ms> (1-60000). With the display on,
 * under all modeset locks (phoc waits): halt the DECON
 * (gs101_decon_quiesce), ULPS entry like Android, isolate the PHY, wait
 * <ms>, isolation off, ULPS exit like Android, then without a new frame a
 * DCS NOP and get_power_mode. The domains stay on, the DECON is not
 * stopped; the next frame starts it like any commit. Result in
 * debugfs "dsim" (line ULPS probe). Mainly clarifies whether the DSIM
 * accepts commands after the exit (CMD_LOCK, LINK_STATUS1).
 */
static int gs101_dsim_ulps_probe(struct gs101_dsim *dsim, unsigned int ms)
{
	struct drm_device *drm = dsim->encoder.dev;
	static const u8 nop = MIPI_DCS_NOP, power = MIPI_DCS_GET_POWER_MODE;
	struct mipi_dsi_msg msg_nop = {
		.type = MIPI_DSI_DCS_SHORT_WRITE, .tx_len = 1, .tx_buf = &nop,
	};
	struct mipi_dsi_msg msg_power = {
		.type = MIPI_DSI_DCS_READ, .tx_len = 1, .tx_buf = &power,
		.rx_len = 1,
	};
	struct drm_modeset_acquire_ctx ctx;
	ktime_t t0;
	u8 mode = 0;
	int ret;

	if (!drm)
		return -ENODEV;
	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	if (!drm_crtc_from_index(drm, 0)->state->active) {
		ret = -ENODEV;
		goto unlock;
	}
	gs101_decon_quiesce(drm_crtc_from_index(drm, 0));

	scoped_guard(mutex, &dsim->cmd_lock) {
		if ((dsim->state != GS101_DSIM_ON && dsim->state != GS101_DSIM_ADOPTED) ||
		    !dsim->pd.held || dsim->phy_isolated) {
			ret = -ENODEV;
			break;
		}
		memset(&dsim->ulps, 0, sizeof(dsim->ulps));
		/*
		 * Keep TE away from the DSIM while it is in ULPS and being set
		 * up again (deviation from Android, 2026-11-27): if a TE event
		 * hits the re-setup, the DSIM is afterwards in
		 * CMD_MODE + CMD_LOCK (LINK_STATUS1 0x06000000), the data lanes
		 * accept no ULPS request and only a frame releases the
		 * lock (~4 % of the exits; with TE off 0 of 200). Android
		 * rarely hits this, its exits come from commits at vsync.
		 */
		gs101_dsim_te_pins(dsim, false);
		dsim->ulps.dphy_vor = readl(dsim->regs + DSIM_DPHY_STATUS);
		t0 = ktime_get();
		/* like dsim_reg_stop_and_enter_ulps(): the CAL continues even after an error */
		ret = gs101_dsim_run(dsim, dsim->ulps_in_ops, dsim->n_ulps_in, "ULPS-Eintritt",
				     true);
		dsim->ulps.us_ein = ktime_us_delta(ktime_get(), t0);
		dsim->ulps.ret_ein = ret;
		dsim->ulps.dphy_ulps = readl(dsim->regs + DSIM_DPHY_STATUS);
		dsim->phy_isolated = !gs101_dsim_phy_power(dsim, false);
		msleep(ms);
		if (dsim->phy_isolated && !gs101_dsim_phy_power(dsim, true))
			dsim->phy_isolated = false;
		t0 = ktime_get();
		/* isolierte D-PHY nicht anfassen (Review 5c) */
		dsim->ulps.ret_aus = dsim->phy_isolated ? -EIO :
			gs101_dsim_run(dsim, gs101_dsim_ulps_out_ops(dsim), dsim->n_ulps_out,
				       "ULPS-Austritt", false);
		dsim->ulps.us_aus = ktime_us_delta(ktime_get(), t0);
		dsim->ulps.dphy_nach = readl(dsim->regs + DSIM_DPHY_STATUS);
		dsim->ulps.link1_nach = readl(dsim->regs + DSIM_LINK_STATUS1);
		/* after the start TE no longer disturbs (the test commands below run with TE on) */
		gs101_dsim_te_pins(dsim, true);
		ret = dsim->ulps.ret_ein ?: dsim->ulps.ret_aus;
		if (dsim->ulps.ret_aus) {
			/*
			 * like a failed init: state "error" and trigger the
			 * recovery (off/on); the work item waits for the
			 * modeset locks, which we release below.
			 */
			dsim->state = GS101_DSIM_ERROR;
			gs101_dsim_request_recover(dsim, true);
		}
	}
	if (ret)
		goto unlock;

	/* without a new frame: write and read command via the normal path */
	msg_power.rx_buf = &mode;
	dsim->ulps.ret_nop = gs101_dsim_transfer(&dsim->host, &msg_nop) < 0 ? -EIO : 0;
	ret = gs101_dsim_transfer(&dsim->host, &msg_power);
	dsim->ulps.ret_lesen = ret < 0 ? ret : 0;
	dsim->ulps.power_mode = mode;
	scoped_guard(mutex, &dsim->cmd_lock)
		dsim->ulps.link1_befehl = readl(dsim->regs + DSIM_LINK_STATUS1);
	ret = dsim->ulps.ret_nop ?: dsim->ulps.ret_lesen;
unlock:
	DRM_MODESET_LOCK_ALL_END(drm, ctx, ret);

	scoped_guard(mutex, &dsim->cmd_lock) {
		if (ret)
			dsim->ulps_fehler++;
		else
			dsim->ulps_ok++;
	}
	dev_info(dsim->dev,
		 "ULPS-Probe %u ms: %d; DPHY_STATUS 0x%08x → 0x%08x → 0x%08x, LINK_STATUS1 0x%08x / 0x%08x, Power-Mode 0x%02x, Eintritt %lld µs, Austritt %lld µs\n",
		 ms, ret, dsim->ulps.dphy_vor, dsim->ulps.dphy_ulps, dsim->ulps.dphy_nach,
		 dsim->ulps.link1_nach, dsim->ulps.link1_befehl, dsim->ulps.power_mode,
		 dsim->ulps.us_ein, dsim->ulps.us_aus);
	return ret;
}

static ssize_t gs101_dsim_ulps_write(struct file *file, const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	struct gs101_dsim *dsim = file->private_data;
	unsigned int ms;
	int ret;

	ret = kstrtouint_from_user(ubuf, len, 0, &ms);
	if (ret)
		return ret;
	if (!ms || ms > 60000)
		return -EINVAL;
	/*
	 * Not alongside hibernation: the tail of an entry commit runs without
	 * modeset locks; the probe could still consider the DECON held
	 * while the tail switches it off (review step 5, race 3).
	 */
	if (gs101_hiber_switch_on())
		return -EBUSY;
	ret = gs101_dsim_ulps_probe(dsim, ms);
	return ret ?: len;
}

static const struct file_operations gs101_dsim_ulps_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = gs101_dsim_ulps_write,
	.llseek = noop_llseek,
};

static void gs101_dsim_log_stop(struct gs101_dsim *dsim, int ret)
{
	u32 pll = readl(dsim->dphy + DPHY_PLL_CON(0));
	u32 stat = readl(dsim->dphy + DPHY_PLL_STAT0);
	u32 mc = readl(dsim->dphy + DPHY_MC_GNR_CON0);

	/* Proof "PLL and lanes off", read before the isolation (acceptance 4) */
	if (dsim->stops == 1 || ret)
		dev_info(dsim->dev, "Stopp (%d): PLL_CON0 0x%08x PLL_STAT0 0x%08x MC_GNR_CON0 0x%08x\n",
			 ret, pll, stat, mc);
	else
		dev_dbg(dsim->dev, "Stopp (%d): PLL_CON0 0x%08x PLL_STAT0 0x%08x MC_GNR_CON0 0x%08x\n",
			ret, pll, stat, mc);
}

static void gs101_dsim_enable_rate(struct gs101_dsim *dsim, unsigned int hz);

/*
 * Encoder on: runs after panel prepare (supply only) and before
 * panel enable (reset + commands), like Android's dsim_encoder_enable.
 */
static void gs101_dsim_encoder_enable(struct drm_encoder *encoder,
				      struct drm_atomic_commit *state)
{
	struct gs101_dsim *dsim = encoder_to_dsim(encoder);
	struct drm_crtc *crtc = drm_atomic_get_new_crtc_for_encoder(state, encoder);
	struct drm_crtc_state *old = crtc ? drm_atomic_get_old_crtc_state(state, crtc) : NULL;
	struct drm_crtc_state *new;
	int ret;

	/*
	 * Hibernation (step 4), exit like Android's dsim_encoder_enable:
	 * take back the reference dropped at entry; the runtime resume
	 * leaves ULPS (full init, ULPS exit, start). A failed
	 * exit sets "error" there and triggers the recovery. Without cmd_lock:
	 * the resume callback takes it itself.
	 */
	if (old && old->self_refresh_active) {
		gs101_pd_on(&dsim->pd);
		scoped_guard(mutex, &dsim->cmd_lock)
			if (dsim->state == GS101_DSIM_ON || dsim->state == GS101_DSIM_ADOPTED)
				return;
		/*
		 * Review: exit failed ("error") and the recovery
		 * ratelimited - then full init as at display on, otherwise
		 * the DECON would start frames into nothing until someone switches
		 * the display off and on again.
		 */
		dev_warn(dsim->dev, "Self-Refresh-Austritt im Zustand %s: volle Init\n",
			 gs101_dsim_state_name[dsim->state]);
	}

	/* adopted: hardware already running (handover, like Android skip_init) */
	scoped_guard(mutex, &dsim->cmd_lock)
		if (dsim->state == GS101_DSIM_ADOPTED || dsim->state == GS101_DSIM_ON)
			return;
	/*
	 * 5e.1 step 3: take over the frame rate of the new mode before DSIM and
	 * panel are set up (Android: encoder atomic_mode_set and
	 * exynos_panel_bridge_mode_set run before enabling and only
	 * remember). Without cmd_lock: lock order hz_lock, panel, cmd_lock.
	 */
	new = crtc ? drm_atomic_get_new_crtc_state(state, crtc) : NULL;
	if (new)
		gs101_dsim_enable_rate(dsim, gs101_mode_hz(drm_mode_vrefresh(&new->mode)));
	/* Android _dsim_enable: busy (blocks SICD), even if the init fails */
	exynos_update_ip_idle_status(dsim->idle_ip, EXYNOS_IDLE_IP_BESCHAEFTIGT);
	/*
	 * Phase 5d.2: domains on before any DSIM/D-PHY register is
	 * touched. Without cmd_lock like Android's _dsim_enable (pm_runtime_get_sync
	 * before state_lock): the runtime resume takes cmd_lock itself.
	 */
	ret = gs101_pd_on(&dsim->pd);

	guard(mutex)(&dsim->cmd_lock);
	if (ret) {
		dsim->init_errors++;
		dsim->state = GS101_DSIM_ERROR;
		return;
	}
	ret = gs101_dsim_phy_power(dsim, true);
	if (ret == -ENODEV)
		ret = 0;		/* without PMU: never isolated */
	if (!ret) {
		dsim->phy_isolated = false;
		/*
		 * 5e.1: full init with the configured frame rate (taken over from the
		 * mode above), like Android's encoder atomic_mode_set before
		 * enabling (dsim->config carries the frame rate of the mode into
		 * dsim_reg_init). The panel gets the same right after that in
		 * its init (s6e3fc3_init) - the first flush then finds nothing
		 * to switch and sends no command into the lock between
		 * TE-on and the first frame.
		 */
		dsim->hz = dsim->hz_soll;
		ret = gs101_dsim_run(dsim, gs101_dsim_init_ops(dsim), dsim->n_init, "Init",
				     false);
	}
	dsim->inits++;
	if (ret) {
		dsim->init_errors++;
		dsim->state = GS101_DSIM_ERROR;
		gs101_dsim_dump(dsim, "Init fehlgeschlagen");
		return;
	}
	gs101_dsim_te_pins(dsim, true);
	dsim->state = GS101_DSIM_ON;
	if (dsim->inits == 1)
		dev_info(dsim->dev, "erste eigene Init: PLL_STAT0 0x%08x DPHY_STATUS 0x%08x CLK_CTRL 0x%08x\n",
			 readl(dsim->dphy + DPHY_PLL_STAT0),
			 readl(dsim->regs + DSIM_DPHY_STATUS),
			 readl(dsim->regs + DSIM_CLK_CTRL));
}

/*
 * Encoder off: runs after panel disable (sleep in) and before
 * panel unprepare (reset, VCI off). Afterwards: PLL off, PHY isolated.
 *
 * Hibernation (step 4) like Android's dsim_encoder_disable: at entry
 * (new state self_refresh_active) panel and TE pin stay on, the
 * DSIM only drops its display-on reference synchronously (pm_runtime_put_sync)
 * - directly, not via gs101_pd_off, so that pd_keep=1 keeps the domains
 * (DECON, DPP), but ULPS still comes. After 20 ms autosuspend since the
 * last command the ULPS entry follows in runtime suspend. Display off
 * from hibernation first takes the reference (ULPS exit), then the
 * usual stop follows; the panel bridge has already switched off via DSI
 * before (wakes the DSIM itself).
 */
static void gs101_dsim_encoder_disable(struct drm_encoder *encoder,
				       struct drm_atomic_commit *state)
{
	struct gs101_dsim *dsim = encoder_to_dsim(encoder);
	struct drm_crtc_state *old, *new;
	struct drm_crtc *crtc;
	int ret;

	if (READ_ONCE(gs101_dsim_keep))
		return;
	crtc = drm_atomic_get_old_crtc_for_encoder(state, encoder);
	if (!crtc)
		crtc = drm_crtc_from_index(encoder->dev, 0);
	old = drm_atomic_get_old_crtc_state(state, crtc);
	new = drm_atomic_get_new_crtc_state(state, crtc);
	switch (gs101_dsim_disable_act(old && old->self_refresh_active,
				       new && new->self_refresh_active)) {
	case GS101_DSIM_DIS_NONE:
		WARN_ONCE(1, "gs101-dsim: schon im Self-Refresh (%s)\n",
			  gs101_dsim_state_name[dsim->state]);
		return;
	case GS101_DSIM_DIS_SR_ENTER:
		/*
		 * Android's regular self refresh: only into runtime idle.
		 * Wait for the running frame first (port order: encoder
		 * before CRTC, Android halts the DECON before that). TE pin stays on.
		 * Without cmd_lock: the suspend callback takes it itself.
		 */
		gs101_decon_quiesce(crtc);
		gs101_pd_put_sync(&dsim->pd);
		return;
	case GS101_DSIM_DIS_SR_STOP:
		/* take back the reference that the entry dropped (ULPS exit in resume) */
		gs101_pd_on(&dsim->pd);
		break;
	case GS101_DSIM_DIS_STOP:
		break;
	}
	gs101_decon_quiesce(crtc);

	guard(mutex)(&dsim->cmd_lock);
	if (dsim->state == GS101_DSIM_OFF)
		return;
	/* Phase 5d.2, review: powering on the domain failed - touch nothing */
	if (!dsim->pd.held) {
		gs101_dsim_te_pins(dsim, false);
		dsim->state = GS101_DSIM_OFF;
		exynos_update_ip_idle_status(dsim->idle_ip, EXYNOS_IDLE_IP_RUHEND);
		return;
	}
	dsim->stops++;
	if (dsim->phy_isolated) {
		/* powering on the PHY failed (error): do not touch the isolated D-PHY (review 5c) */
		dev_warn(dsim->dev, "Stopp: D-PHY isoliert, Ablauf übersprungen\n");
	} else {
		ret = gs101_dsim_run(dsim, dsim->stop_ops, dsim->n_stop, "Stopp", true);
		gs101_dsim_log_stop(dsim, ret);
		dsim->phy_isolated = !gs101_dsim_phy_power(dsim, false);
	}
	gs101_dsim_te_pins(dsim, false);
	/* also after an error: the next init starts with a software reset */
	dsim->state = GS101_DSIM_OFF;
	/* Android _dsim_disable: ruhend */
	exynos_update_ip_idle_status(dsim->idle_ip, EXYNOS_IDLE_IP_RUHEND);
	/*
	 * Phase 5d.2: stopped, PHY isolated - drop the reference (DECON drops
	 * last). pm_runtime_put is asynchronous: the suspend callback runs
	 * only after cmd_lock (or after 20 ms autosuspend) and sees "off".
	 */
	gs101_pd_off(&dsim->pd);
}

/*
 * Hibernation (step 4) like Android's exynos_panel_atomic_check
 * (panel-samsung-drv.c): self refresh only in command mode - the port knows
 * only that (S6E3FC3, frame buffer in the panel). Without self_refresh_aware
 * the hibernation controller skips the entry commit.
 */
static int gs101_dsim_encoder_atomic_check(struct drm_encoder *encoder,
					   struct drm_crtc_state *crtc_state,
					   struct drm_connector_state *conn_state)
{
	conn_state->self_refresh_aware = true;
	return 0;
}

static const struct drm_encoder_helper_funcs gs101_dsim_encoder_helpers = {
	.atomic_check = gs101_dsim_encoder_atomic_check,
	.atomic_enable = gs101_dsim_encoder_enable,
	.atomic_disable = gs101_dsim_encoder_disable,
};

/*
 * 5e.1 step 2: set the DSIM rate like Android's dsim_set_display_mode():
 * remember it (for init and ULPS exit) and, only if the DSIM is running,
 * dsim_reg_set_vrr_config() - in command mode exactly UNDERRUN_CTRL and
 * CMD_TE_CTRL0/1. In ULPS, off and error it is only remembered: the
 * next sequence writes the values. "on"/"adopted" under cmd_lock means
 * runtime active (the suspend callback sets "ulps" under cmd_lock), i.e. via
 * the device link domain and cmu_dpu clocks on.
 */
static int gs101_dsim_set_rate(struct gs101_dsim *dsim, unsigned int hz)
{
	struct gs101_dsim_rate r;
	int ret = gs101_dsim_rate_regs(hz, &r);

	if (ret)
		return ret;
	guard(mutex)(&dsim->cmd_lock);
	dsim->hz = hz;
	if (dsim->state != GS101_DSIM_ON && dsim->state != GS101_DSIM_ADOPTED)
		return 0;
	writel(r.underrun, dsim->regs + DSIM_UNDERRUN_CTRL);
	writel(r.te_ctrl0, dsim->regs + DSIM_CMD_TE_CTRL0);
	writel(r.te_ctrl1, dsim->regs + DSIM_CMD_TE_CTRL1);
	dsim->hz_reg_writes++;
	return 0;
}

/*
 * 5e.1 steps 3 and 5: establish the configured frame rate, sequence like
 * Android's decon_seamless_mode_set(): first the panel command
 * (drm_bridge_chain_mode_set → s6e3fc3_change_frequency), then the
 * DSIM registers (atomic_mode_set → dsim_reg_set_vrr_config); no off/on,
 * no PLL change. Configured is the frame rate of the DRM mode or the one
 * fixed by hand. It is compared with the hardware state
 * (gs101_rate_act): the same path cancels the idle lowering (panel 60,
 * DSIM 90 - only the panel command) and retries a failed command.
 * If the panel is not on, panel and DSIM only remember the frame rate.
 *
 * If the panel command fails, the panel's frame rate is unknown: the
 * DSIM then goes to 90 Hz (never below the panel rate, plan 4.1); the
 * next commit sends again.
 */
static int gs101_dsim_apply_rate(struct gs101_dsim *dsim)
{
	unsigned int soll = gs101_rate_soll(dsim->hz_fest, dsim->hz_modus,
					    READ_ONCE(gs101_hoechstens_60hz));
	unsigned int p_soll = 0, p_sent = 0, hz, ziel, act;
	int ret = 0, ret2 = 0;

	lockdep_assert_held(&dsim->hz_lock);
	scoped_guard(mutex, &dsim->cmd_lock) {
		dsim->hz_soll = soll;
		hz = dsim->hz;
	}
	if (s6e3fc3_get_refresh(dsim->panel, &p_soll, &p_sent))
		return -ENODEV;
	act = gs101_rate_act(soll, p_soll, p_sent, hz);
	if (!act)
		return 0;
	if (act & GS101_RATE_PANEL) {
		ret = s6e3fc3_set_refresh(dsim->panel, soll);
		if (ret < 0) {
			dsim->hz_fehler++;
			dev_warn_ratelimited(dsim->dev,
					     "Bildrate %u Hz: Panel-Befehl gescheitert (%d), DSIM auf 90 Hz\n",
					     soll, ret);
		} else if (ret > 0) {
			/* panel ran lowered (remembers 90, got 60) and goes back to 90 */
			if (soll == GS101_HZ_90 && p_soll == GS101_HZ_90 &&
			    p_sent == GS101_HZ_60)
				dsim->idle_auf++;
			else
				dsim->hz_wechsel++;
		}
	}
	ziel = gs101_rate_dsim_after_panel(soll, ret);
	if (ziel != hz)
		ret2 = gs101_dsim_set_rate(dsim, ziel);
	return ret < 0 ? ret : ret2;
}

/*
 * Encoder enable before the full init: remember the frame rate of the new mode -
 * panel (for its init) and DSIM (hz_soll). Nothing is sent here.
 */
static void gs101_dsim_enable_rate(struct gs101_dsim *dsim, unsigned int hz)
{
	unsigned int soll;

	guard(mutex)(&dsim->hz_lock);
	if (dsim->hz_modus != hz) {
		dsim->hz_modus = hz;
		dsim->modus_voll++;
	}
	soll = gs101_rate_soll(dsim->hz_fest, dsim->hz_modus,
			       READ_ONCE(gs101_hoechstens_60hz));
	s6e3fc3_note_refresh(dsim->panel, soll);
	scoped_guard(mutex, &dsim->cmd_lock)
		dsim->hz_soll = soll;
}

/* the DSIM of the card (there is exactly one encoder of this driver) */
static struct gs101_dsim *gs101_dsim_find(struct drm_device *drm)
{
	struct drm_encoder *encoder;

	drm_for_each_encoder(encoder, drm)
		if (encoder->helper_private == &gs101_dsim_encoder_helpers)
			return encoder_to_dsim(encoder);
	return NULL;
}

static unsigned long gs101_dsim_idle_delay(void)
{
	return msecs_to_jiffies(max_t(unsigned int, READ_ONCE(gs101_idle_delay_ms),
				      GS101_IDLE_MIN_MS));
}

/*
 * If a video with at most 30 frames/s is playing, the panel stays at or goes to
 * 60 Hz - the same way as the idle lowering (configured stays
 * 90, lower brightness zone excepted). true: do not raise again.
 */
static bool gs101_dsim_video(struct gs101_dsim *dsim)
{
	unsigned int p_soll = 0, p_sent = 0;
	ktime_t jetzt = ktime_get();
	s64 abstand = ktime_us_delta(jetzt, dsim->bild_zeit);
	bool dunkel;

	dsim->bild_zeit = jetzt;
	if (!READ_ONCE(gs101_video_60hz) || READ_ONCE(gs101_hoechstens_60hz) ||
	    !gs101_idle_wanted(true, dsim->hz_modus, dsim->hz_fest)) {
		dsim->video_bilder = 0;
		return false;
	}
	if (!gs101_video_takt(&dsim->video_bilder, abstand))
		return false;
	if (s6e3fc3_idle_lower(dsim->panel, READ_ONCE(gs101_idle_min_dbv), &dunkel) > 0)
		dsim->video_ab++;
	/* only if it is really lowered, otherwise take the usual path */
	return !s6e3fc3_get_refresh(dsim->panel, &p_soll, &p_sent) &&
	       p_soll == GS101_HZ_90 && p_sent == GS101_HZ_60;
}

/*
 * DECON flush, before decon_reg_start (Android's decon_atomic_flush →
 * decon_seamless_mode_set): establish the frame rate of the mode @hz and set
 * the idle-lowering timer to "now + idle_delay_ms".
 * Returns with hz_lock held; gs101_dsim_flush_end() releases it
 * once the frame is triggered. The DSIM is running here (encoder enable
 * or hibernation exit are done) and accepts commands, except right
 * after enabling - then there is nothing to switch (see
 * gs101_dsim_encoder_enable).
 */
struct gs101_dsim *gs101_dsim_flush_begin(struct drm_crtc *crtc, unsigned int hz)
{
	struct gs101_dsim *dsim = gs101_dsim_find(crtc->dev);

	if (!dsim || !dsim->panel)
		return NULL;
	mutex_lock(&dsim->hz_lock);
	if (dsim->hz_modus != hz) {
		dsim->hz_modus = hz;
		dsim->modus_nahtlos++;
	}
	if (!gs101_dsim_video(dsim))
		gs101_dsim_apply_rate(dsim);
	dsim->last_flush = jiffies;
	if (gs101_idle_wanted(READ_ONCE(gs101_panel_idle), dsim->hz_modus, dsim->hz_fest))
		mod_delayed_work(system_dfl_wq, &dsim->idle_work, gs101_dsim_idle_delay());
	return dsim;
}

void gs101_dsim_flush_end(struct gs101_dsim *dsim)
{
	if (dsim)
		mutex_unlock(&dsim->hz_lock);
}

/*
 * 5e.1 step 5: idle lowering. idle_delay_ms after the last
 * triggered frame the panel goes from 90 to 60 Hz; mode and DSIM rate
 * stay 90 (DSIM rate ≥ panel rate is harmless). The next flush
 * sees panel ≠ mode and sends 90 Hz again before the frame.
 *
 * Hibernation: the work runs long after the entry (50 ms). The command
 * goes like the brightness via gs101_dsim_transfer: runtime resume wakes
 * only the DSIM (via the device link domains and clocks), the DECON stays
 * stopped, there is no frame and no commit; 20 ms later the DSIM goes
 * back into ULPS. So per standstill exactly one additional wakeup of the
 * domains, no frame. Deliberately not sent at hibernation entry:
 * that would be 50 ms instead of Android's 1500 ms after the last frame,
 * every short pause would begin with a frame-rate switch.
 *
 * No lowering at display off, with a frame rate fixed by hand
 * and in the lower brightness zone (s6e3fc3_idle_lower).
 */
static void gs101_dsim_idle_work(struct work_struct *work)
{
	struct gs101_dsim *dsim = container_of(to_delayed_work(work), struct gs101_dsim,
					       idle_work);
	unsigned long due;
	bool dunkel;
	int ret;

	guard(mutex)(&dsim->hz_lock);
	if (!dsim->panel ||
	    !gs101_idle_wanted(READ_ONCE(gs101_panel_idle), dsim->hz_modus, dsim->hz_fest))
		return;
	/* a frame came in the meantime (the flush held the lock): retry later */
	due = dsim->last_flush + gs101_dsim_idle_delay();
	if (time_before(jiffies, due)) {
		mod_delayed_work(system_dfl_wq, &dsim->idle_work, due - jiffies);
		return;
	}
	ret = s6e3fc3_idle_lower(dsim->panel, READ_ONCE(gs101_idle_min_dbv), &dunkel);
	if (ret > 0)
		dsim->idle_ab++;
	else if (ret < 0)
		dsim->idle_fehler++;
	else if (dunkel)
		dsim->idle_dunkel++;
}

/*
 * Fix the frame rate by hand (debugfs "hz", diagnostics): 60 or 90 applies
 * instead of the mode's frame rate, 0 follows the mode again. Before that,
 * like the switch "hibernation", block and exit: the exit commit
 * transfers a frame, afterwards the DSIM reliably accepts commands. Switching
 * uses the same path as in the commit (gs101_dsim_apply_rate). A
 * fixed frame rate disables the idle lowering.
 *
 * Never under modeset locks or from a commit (gs101_hiber_block_exit).
 */
static int gs101_dsim_switch_rate(struct gs101_dsim *dsim, unsigned int hz)
{
	struct drm_device *drm = dsim->encoder.dev;
	struct gs101_hiber *hiber;
	unsigned int soll;
	int ret;

	if (!drm || !dsim->panel)
		return -ENODEV;
	hiber = gs101_decon_hiber(drm_crtc_from_index(drm, 0));
	gs101_hiber_block_exit(hiber);
	scoped_guard(mutex, &dsim->hz_lock) {
		dsim->hz_fest = hz;
		ret = gs101_dsim_apply_rate(dsim);
		scoped_guard(mutex, &dsim->cmd_lock)
			soll = dsim->hz_soll;
	}
	gs101_hiber_unblock_enter(hiber);
	if (!ret)
		dev_info(dsim->dev, "Bildrate %u Hz eingestellt (%s)\n", soll,
			 hz ? "von Hand" : "Modus");
	return ret;
}

static ssize_t gs101_dsim_hz_write(struct file *file, const char __user *ubuf,
				   size_t len, loff_t *ppos)
{
	struct gs101_dsim *dsim = file->private_data;
	unsigned int hz;
	int ret;

	ret = kstrtouint_from_user(ubuf, len, 0, &hz);
	if (ret)
		return ret;
	/* 0 = wieder dem Modus folgen */
	if (hz && gs101_dsim_rate_idx(hz) < 0)
		return -EINVAL;
	if (hz == GS101_HZ_90 && READ_ONCE(gs101_nur_60hz))
		return -EPERM;
	ret = gs101_dsim_switch_rate(dsim, hz);
	return ret ?: len;
}

/*
 * configured/DSIM and what the panel has remembered or last got
 * (0 = unknown or off). Call without cmd_lock.
 */
static void gs101_dsim_rates(struct gs101_dsim *dsim, unsigned int *soll,
			     unsigned int *panel_soll, unsigned int *panel,
			     unsigned int *hz)
{
	scoped_guard(mutex, &dsim->cmd_lock) {
		*soll = dsim->hz_soll;
		*hz = dsim->hz;
	}
	/* panel lock never under cmd_lock: the panel sends under its lock */
	if (s6e3fc3_get_refresh(dsim->panel, panel_soll, panel)) {
		*panel_soll = 0;
		*panel = 0;
	}
}

static ssize_t gs101_dsim_hz_read(struct file *file, char __user *ubuf, size_t len,
				  loff_t *ppos)
{
	struct gs101_dsim *dsim = file->private_data;
	unsigned int soll, panel_soll, panel, hz;
	char buf[256];
	int n;

	gs101_dsim_rates(dsim, &soll, &panel_soll, &panel, &hz);
	n = scnprintf(buf, sizeof(buf),
		      "eingestellt %u, Panel %u, DSIM %u Hz (Modus %u, von Hand %u, nur_60hz %d, höchstens 60 %d, Wechsel %u, Fehler %u, Leerlauf ab %u/auf %u, Video ab %u)\n",
		      soll, panel, hz, READ_ONCE(dsim->hz_modus), READ_ONCE(dsim->hz_fest),
		      READ_ONCE(gs101_nur_60hz), READ_ONCE(gs101_hoechstens_60hz),
		      READ_ONCE(dsim->hz_wechsel),
		      READ_ONCE(dsim->hz_fehler), READ_ONCE(dsim->idle_ab),
		      READ_ONCE(dsim->idle_auf), READ_ONCE(dsim->video_ab));
	return simple_read_from_buffer(ubuf, len, ppos, buf, n);
}

static const struct file_operations gs101_dsim_hz_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = gs101_dsim_hz_read,
	.write = gs101_dsim_hz_write,
	.llseek = default_llseek,
};

/* Lines on frame rate, mode switch and idle lowering for debugfs "decon" */
void gs101_dsim_rate_show(struct drm_device *drm, struct seq_file *s)
{
	struct gs101_dsim *dsim = gs101_dsim_find(drm);
	unsigned int soll, panel_soll, panel, hz;

	if (!dsim)
		return;
	gs101_dsim_rates(dsim, &soll, &panel_soll, &panel, &hz);
	seq_printf(s, "Bildrate       eingestellt %u, Panel %u, DSIM %u Hz (Modus %u, von Hand %u)\n",
		   soll, panel, hz, READ_ONCE(dsim->hz_modus), READ_ONCE(dsim->hz_fest));
	seq_printf(s, "Moduswechsel   nahtlos %u, mit voller Init %u; Panel-Befehle %u, Fehler %u\n",
		   READ_ONCE(dsim->modus_nahtlos), READ_ONCE(dsim->modus_voll),
		   READ_ONCE(dsim->hz_wechsel), READ_ONCE(dsim->hz_fehler));
	seq_printf(s, "Leerlauf       %s: abgesenkt %u, angehoben %u, gesperrt (Helligkeit) %u, Fehler %u (panel_idle %d, %u ms, über DBV %d)\n",
		   panel_soll == GS101_HZ_90 && panel == GS101_HZ_60 ?
		   "Panel abgesenkt auf 60 Hz" : "nicht abgesenkt",
		   READ_ONCE(dsim->idle_ab), READ_ONCE(dsim->idle_auf),
		   READ_ONCE(dsim->idle_dunkel), READ_ONCE(dsim->idle_fehler),
		   READ_ONCE(gs101_panel_idle), READ_ONCE(gs101_idle_delay_ms),
		   READ_ONCE(gs101_idle_min_dbv));
}

/*
 * Hibernation step 4: device link DSIM → DECON with DL_FLAG_PM_RUNTIME like
 * Android's dsim_encoder_enable. If the DSIM is active (runtime PM), so is
 * the DECON - and with it the cmu_dpu clocks that the DSIM needs for every
 * register access (DSIM is in DISP, the gates in CMU_DPU). A
 * DSI command in hibernation thus wakes via pm_runtime_resume_and_get
 * first the DECON (domains, clocks), then the DSIM (ULPS exit); the
 * DECON sleeps only after the DSIM.
 *
 * Deviation: Android creates the link in encoder enable, on the transition from
 * "suspend" before the first pm_runtime_get_sync. In the port the DSIM is
 * active since probe (adopted, reference held) and encoder enable
 * then returns immediately. Therefore here at bind time, with DL_FLAG_RPM_ACTIVE
 * (the active DSIM holds the DECON from now on) and without management by the
 * driver core (DL_FLAG_STATELESS instead of AUTOREMOVE_SUPPLIER): binding
 * often still runs within the DSIM probe, and there is only one DECON.
 */
static int gs101_dsim_link_decon(struct gs101_dsim *dsim, struct drm_crtc *crtc)
{
	if (dsim->dev_link)
		return 0;
	dsim->dev_link = device_link_add(dsim->dev, gs101_decon_device(crtc),
					 DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME |
					 DL_FLAG_RPM_ACTIVE);
	if (!dsim->dev_link)
		return dev_err_probe(dsim->dev, -EINVAL, "Gerätelink zum DECON\n");
	return 0;
}

static int gs101_dsim_bind(struct device *dev, struct device *master,
			   void *data)
{
	struct gs101_dsim *dsim = dev_get_drvdata(dev);
	struct drm_device *drm = data;
	struct drm_connector *connector;
	struct drm_bridge *bridge;
	int ret;

	ret = drm_simple_encoder_init(drm, &dsim->encoder, DRM_MODE_ENCODER_DSI);
	if (ret)
		return ret;
	dsim->encoder.possible_crtcs = drm_crtc_mask(drm_crtc_from_index(drm, 0));
	drm_encoder_helper_add(&dsim->encoder, &gs101_dsim_encoder_helpers);

	bridge = drmm_panel_bridge_add(drm, dsim->panel);
	if (IS_ERR(bridge))
		return PTR_ERR(bridge);
	ret = drm_bridge_attach(&dsim->encoder, bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	connector = drm_bridge_connector_init(drm, &dsim->encoder);
	if (IS_ERR(connector))
		return PTR_ERR(connector);
	ret = drm_connector_attach_encoder(connector, &dsim->encoder);
	if (ret)
		return ret;
	return gs101_dsim_link_decon(dsim, drm_crtc_from_index(drm, 0));
}

static void gs101_dsim_unbind(struct device *dev, struct device *master,
			      void *data)
{
	struct gs101_dsim *dsim = dev_get_drvdata(dev);

	if (dsim->dev_link)
		device_link_del(dsim->dev_link);
	dsim->dev_link = NULL;
}

static const struct component_ops gs101_dsim_component_ops = {
	.bind = gs101_dsim_bind,
	.unbind = gs101_dsim_unbind,
};

static int gs101_dsim_attach(struct mipi_dsi_host *host,
			     struct mipi_dsi_device *device)
{
	struct gs101_dsim *dsim = host_to_dsim(host);
	struct drm_panel *panel;

	panel = of_drm_find_panel(device->dev.of_node);
	if (IS_ERR(panel))
		return dev_err_probe(dsim->dev, PTR_ERR(panel),
				     "Panel nicht gefunden\n");
	dsim->panel = panel;
	dev_info(dsim->dev, "Panel %s angemeldet (%u Lanes)\n",
		 dev_name(&device->dev), device->lanes);
	/* only now bind along: the panel holds VCI before simpledrm is displaced */
	return component_add(dsim->dev, &gs101_dsim_component_ops);
}

static int gs101_dsim_detach(struct mipi_dsi_host *host,
			     struct mipi_dsi_device *device)
{
	struct gs101_dsim *dsim = host_to_dsim(host);

	component_del(dsim->dev, &gs101_dsim_component_ops);
	dsim->panel = NULL;
	return 0;
}

static const struct mipi_dsi_host_ops gs101_dsim_host_ops = {
	.attach = gs101_dsim_attach,
	.detach = gs101_dsim_detach,
	.transfer = gs101_dsim_transfer,
};

/* devm: remove debugfs "recover", wait for a running recovery (review 5b) */
static void gs101_dsim_cleanup(void *data)
{
	struct gs101_dsim *dsim = data;

	debugfs_remove(dsim->hz_file);
	debugfs_remove(dsim->ulps_file);
	debugfs_remove(dsim->recover_file);
	cancel_delayed_work_sync(&dsim->idle_work);
	cancel_work_sync(&dsim->recover_work);
}

/*
 * 5e.1: build init and ULPS exit for 60 and 90 Hz. Both rates must
 * yield sequences of equal length (only two values differ).
 */
static int gs101_dsim_build_rates(struct gs101_dsim *dsim)
{
	static const unsigned int rates[] = { GS101_HZ_60, GS101_HZ_90 };
	bool sysreg = dsim->sysreg != NULL;
	unsigned int i;
	int idx, ni, nu;

	BUILD_BUG_ON(ARRAY_SIZE(rates) != GS101_RATES);
	for (i = 0; i < ARRAY_SIZE(rates); i++) {
		idx = gs101_dsim_rate_idx(rates[i]);
		if (idx < 0)
			return idx;
		ni = gs101_dsim_init_seq(sysreg, rates[i], dsim->init_ops[idx],
					 GS101_SEQ_MAX_OPS);
		if (ni < 0)
			return ni;
		nu = gs101_dsim_ulps_exit_seq(sysreg, rates[i], dsim->ulps_out_ops[idx],
					      GS101_SEQ_MAX_OPS);
		if (nu < 0)
			return nu;
		if (i && (ni != dsim->n_init || nu != dsim->n_ulps_out))
			return -EINVAL;
		dsim->n_init = ni;
		dsim->n_ulps_out = nu;
	}
	return 0;
}

static int gs101_dsim_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_dsim *dsim;
	const char *why;
	u32 status1;
	int ret;

	dsim = devm_kzalloc(dev, sizeof(*dsim), GFP_KERNEL);
	if (!dsim)
		return -ENOMEM;
	dsim->dev = dev;
	dsim->idle_ip = -1;
	platform_set_drvdata(pdev, dsim);
	INIT_WORK(&dsim->recover_work, gs101_dsim_recover_work);
	INIT_DELAYED_WORK(&dsim->idle_work, gs101_dsim_idle_work);
	dsim->next_recover = jiffies;
	ret = devm_mutex_init(dev, &dsim->cmd_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &dsim->hz_lock);
	if (ret)
		return ret;
	/* Handover: the bootloader leaves DSIM and panel at 60 Hz */
	dsim->hz_soll = GS101_HZ_60;
	dsim->hz = GS101_HZ_60;
	dsim->hz_modus = GS101_HZ_60;

	ret = gs101_dsim_map(pdev, "dsi", &dsim->regs, &dsim->regs_phys);
	if (!ret)
		ret = gs101_dsim_map(pdev, "dphy", &dsim->dphy, &dsim->dphy_phys);
	if (!ret)
		ret = gs101_dsim_map(pdev, "dphy-bias", &dsim->bias, &dsim->bias_phys);
	if (ret)
		return dev_err_probe(dev, ret, "Registerbereiche\n");

	dsim->pmu = exynos_get_pmu_regmap_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(dsim->pmu)) {
		if (PTR_ERR(dsim->pmu) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "keine PMU (%pe): D-PHY wird bei Display aus nicht isoliert\n",
			 dsim->pmu);
		dsim->pmu = NULL;
	}
	dsim->sysreg = syscon_regmap_lookup_by_phandle_optional(dev->of_node,
								 "samsung,disp-sysreg");
	if (IS_ERR(dsim->sysreg))
		return dev_err_probe(dev, PTR_ERR(dsim->sysreg), "SYSREG_DISP\n");

	gs101_seq_ctx_init(&dsim->seq, dev);
	dsim->seq.base[GS101_RG_DSIM] = dsim->regs;
	dsim->seq.base[GS101_RG_DPHY] = dsim->dphy;
	dsim->seq.base[GS101_RG_BIAS] = dsim->bias;
	dsim->seq.sysreg = dsim->sysreg;

	/* TE pin: the states are not called "default", so the core selects nothing at probe */
	dsim->pins = devm_pinctrl_get(dev);
	if (!IS_ERR_OR_NULL(dsim->pins)) {
		dsim->te_on = pinctrl_lookup_state(dsim->pins, "hw_te_on");
		dsim->te_off = pinctrl_lookup_state(dsim->pins, "hw_te_off");
	}
	if (IS_ERR_OR_NULL(dsim->pins) || IS_ERR(dsim->te_on) || IS_ERR(dsim->te_off)) {
		dev_warn(dev, "kein TE-pinctrl: TE-Pin bleibt, wie der Bootloader ihn gesetzt hat\n");
		dsim->pins = NULL;
	}

	ret = gs101_dsim_build_rates(dsim);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Init-/ULPS-Austritt-Abläufe je Bildrate\n");
	ret = gs101_dsim_stop_seq(dsim->sysreg != NULL, dsim->stop_ops,
				  ARRAY_SIZE(dsim->stop_ops));
	if (ret < 0)
		return dev_err_probe(dev, ret, "Stopp-Ablauf\n");
	dsim->n_stop = ret;
	ret = gs101_dsim_ulps_enter_seq(dsim->ulps_in_ops, ARRAY_SIZE(dsim->ulps_in_ops));
	if (ret < 0)
		return dev_err_probe(dev, ret, "ULPS-Eintritt-Ablauf\n");
	dsim->n_ulps_in = ret;

	/* domains on (bootloader): runtime PM "active" with a reference (phase 5d.2) */
	ret = gs101_pd_init(&dsim->pd, dev, false);
	if (ret)
		return ret;
	/* Hibernation step 3 like Android's dsim_probe; devm undoes it with pm_runtime_disable */
	pm_runtime_set_autosuspend_delay(dev, GS101_DSIM_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);

	/*
	 * Android exynos_dsim_probe reports idle and _dsim_enable right
	 * afterwards busy. Here the DSIM is already running (bootloader) - even
	 * if the boot check fails and simpledrm keeps transferring.
	 */
	dsim->idle_ip = exynos_get_idle_ip_index(dev_name(dev));
	status1 = readl(dsim->regs + DSIM_LINK_STATUS1);
	ret = gs101_dsim_check_boot(status1, &why);
	if (ret)
		return dev_err_probe(dev, ret,
			"Bootzustand passt nicht: %s (LINK_STATUS1 0x%08x) - simpledrm bleibt\n",
			why, status1);

	dsim->state = GS101_DSIM_ADOPTED;
	/* Check the SMC path: the PHY is on (bootloader), bit 0 stays 1 */
	gs101_dsim_phy_power(dsim, true);

	dev_info(dev, "DSIM0 Version 0x%08x übernommen (Command-Mode), D-PHY %pa, PMU %s, SYSREG %s, TE-pinctrl %s, Init %d/Stopp %d Schritte\n",
		 readl(dsim->regs + DSIM_VERSION), &dsim->dphy_phys,
		 dsim->pmu ? "ja" : "nein", dsim->sysreg ? "ja" : "nein",
		 dsim->pins ? "ja" : "nein", dsim->n_init, dsim->n_stop);
	debugfs_create_devm_seqfile(dev, "dsim", gs101_debugfs_root,
				    gs101_dsim_show);
	debugfs_create_devm_seqfile(dev, "dsim-regs", gs101_debugfs_root,
				    gs101_dsim_regs_show);
	ret = devm_add_action_or_reset(dev, gs101_dsim_cleanup, dsim);
	if (ret)
		return ret;

	/* creates the panel (DT child panel@0) as DSI device */
	dsim->host.dev = dev;
	dsim->host.ops = &gs101_dsim_host_ops;
	ret = mipi_dsi_host_register(&dsim->host);
	if (ret)
		return dev_err_probe(dev, ret, "DSI-Host nicht angemeldet\n");
	/* only now: a recovery needs the registered host (review 5b) */
	dsim->recover_file = debugfs_create_file("recover", 0200, gs101_debugfs_root,
						 dsim, &gs101_dsim_recover_fops);
	dsim->ulps_file = debugfs_create_file("ulps-probe", 0200, gs101_debugfs_root,
					      dsim, &gs101_dsim_ulps_fops);
	dsim->hz_file = debugfs_create_file("hz", 0600, gs101_debugfs_root, dsim,
					    &gs101_dsim_hz_fops);
	return 0;
}

static const struct of_device_id gs101_dsim_of_match[] = {
	{ .compatible = "google,gs101-dsim" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_dsim_of_match);

struct platform_driver gs101_dsim_driver = {
	.probe = gs101_dsim_probe,
	.driver = {
		.name = "gs101-dsim",
		.of_match_table = gs101_dsim_of_match,
		.pm = pm_ptr(&gs101_dsim_pm_ops),
		.suppress_bind_attrs = true,
	},
};

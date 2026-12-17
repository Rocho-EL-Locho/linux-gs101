// SPDX-License-Identifier: GPL-2.0-only
/*
 * DSIM0 – MIPI-DSI-Controller des gs101, DSI-Host für das Panel.
 * Befehle gehen wie bei Android im HS-Modus über die SFR-FIFOs
 * (DSIM_PAYLOAD/DSIM_PKTHDR); der DSIM verschachtelt sie selbst mit den
 * Bildübertragungen. Beim Boot wird der Bootloader-Zustand übernommen;
 * ab dem ersten Aus/An stoppt und initialisiert der Treiber DSIM und
 * D-PHY selbst (Phase 5b, Abläufe in gs101_dsim_seq.c). CMU_DISP hat
 * keinen Mainline-Treiber; die Takte bleiben, wie der Bootloader sie
 * gesetzt hat.
 *
 * Lokal für das Pixel 6, nicht für upstream.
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

/* wie Android MIPI_WR_TIMEOUT: reicht, um auf das erste Bild nach TE-an zu warten */
#define GS101_DSIM_FIFO_TIMEOUT_US	80000
#define GS101_DSIM_RX_TIMEOUT_US	100000

/* Rettung nach DSI-Hänger (Spec 5b 4.5) */
#define GS101_DSIM_RECOVER_GAP		(10 * HZ)
#define GS101_DSIM_RECOVER_STREAK	3
/* Hibernation Schritt 3: Autosuspend wie Androids dsim_probe (ULPS nach 20 ms ohne Befehl) */
#define GS101_DSIM_AUTOSUSPEND_MS	20

static bool lp_cmds;
module_param(lp_cmds, bool, 0644);
MODULE_PARM_DESC(lp_cmds, "DSI-Befehle im LP- statt HS-Modus senden (Notschalter, Spec 4.3)");

bool gs101_dsim_keep;
module_param_named(dsim_keep, gs101_dsim_keep, bool, 0644);
MODULE_PARM_DESC(dsim_keep, "DSIM bei Display aus nie stoppen (Verhalten 5a, Notschalter Spec 5b 4.8)");

/*
 * 5e.1, Notschalter: Gesetzt bietet der Connector nur den 60-Hz-Modus
 * (mode_valid des CRTC, gs101_decon.c; wirkt beim nächsten Abfragen der
 * Modi und in jedem Modeset), und debugfs „hz“ lehnt 90 Hz ab. Einen schon
 * laufenden 90-Hz-Modus ändert er nicht.
 */
bool gs101_nur_60hz;
module_param_named(nur_60hz, gs101_nur_60hz, bool, 0644);
MODULE_PARM_DESC(nur_60hz, "Nur der 60-Hz-Modus: Connector meldet 90 Hz nicht, Umschalten auf 90 Hz gesperrt (Notschalter, Plan 5e.1)");

/*
 * 5e.1 Schritt 5: Leerlauf-Absenkung. Form von Androids panel_idle
 * (exynos_panel: bei stehendem Bild senkt der Kernel die Panel-Rate, der
 * DRM-Modus bleibt, der nächste Commit hebt sie wieder), Zahlen von
 * SurfaceFlinger (ro.surface_flinger.set_idle_timer_ms=1500), weil am
 * S6E3FC3 allein SurfaceFlinger nach dem Leerlauf auf 60 Hz geht und phoc
 * keine solche Regel hat. Namen der Schalter wie Androids sysfs-Knoten.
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
 * Deckel für den Energiesparmodus: höchstens 60 Hz, auch wenn die Oberfläche
 * den 90-Hz-Modus eingestellt hat. Wirkt ab dem nächsten Bild; anders als
 * nur_60hz bleibt die Modusliste, wie sie ist.
 */
static bool gs101_hoechstens_60hz;
module_param_named(hoechstens_60hz, gs101_hoechstens_60hz, bool, 0644);
MODULE_PARM_DESC(hoechstens_60hz, "Energiesparmodus: Panel höchstens 60 Hz, zur Laufzeit umschaltbar");

static bool gs101_video_60hz = true;
module_param_named(video_60hz, gs101_video_60hz, bool, 0644);
MODULE_PARM_DESC(video_60hz, "Bei Videos mit höchstens 30 Bildern/s geht das Panel auf 60 Hz wie unter Android (0 = aus)");

/* kürzeste Wartezeit: nicht in das gerade ausgelöste Bild hinein absenken */
#define GS101_IDLE_MIN_MS	100

enum gs101_dsim_state {
	GS101_DSIM_ADOPTED,	/* Bootloader-Zustand übernommen (Boot) */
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
	struct regmap *pmu;		/* PHY-Isolation über SMC, optional */
	struct regmap *sysreg;		/* D-PHY-Reset (SYSREG_DISP), optional */
	struct pinctrl *pins;		/* TE-Pin, optional */
	struct pinctrl_state *te_on;
	struct pinctrl_state *te_off;
	struct gs101_seq_ctx seq;	/* Bereiche DSIM, D-PHY, Bias, SYSREG */
	struct mutex cmd_lock;		/* SFR-FIFOs, ESCMODE, Zustand, Abläufe */
	enum gs101_dsim_state state;
	int idle_ip;			/* wie Androids exynos_drm_dsim: beschäftigt von Init bis Stopp */
	bool phy_isolated;		/* PMU-Isolation an: D-PHY nicht lesen */
	unsigned int inits;
	unsigned int stops;
	unsigned int init_errors;
	struct work_struct recover_work;
	struct dentry *recover_file;
	struct gs101_pd pd;		/* Phase 5d.2: Domänen DPU/DISP */
	struct device_link *dev_link;	/* Hibernation Schritt 4: DSIM → DECON (Runtime-PM) */
	unsigned long next_recover;	/* jiffies: frühestens wieder retten */
	unsigned int recover_frames;	/* DECON-Bildende-Zähler bei der letzten Rettung */
	unsigned int recover_streak;	/* Rettungen ohne Bild dazwischen */
	unsigned int recoveries;
	/*
	 * 5e.1: Init und ULPS-Austritt je Bildrate (Index
	 * gs101_dsim_rate_idx()), gleich lang. Abgespielt wird die Folge der
	 * DSIM-Rate @hz – bei Display an, bei jedem Hibernation-Austritt, in
	 * der Rettung.
	 */
	struct gs101_seq_op init_ops[GS101_RATES][GS101_SEQ_MAX_OPS];
	struct gs101_seq_op stop_ops[GS101_SEQ_MAX_OPS];
	int n_init;
	int n_stop;
	/* Hibernation Schritt 2 (Messhilfe): ULPS-Folgen und Ergebnis der letzten Probe */
	struct gs101_seq_op ulps_in_ops[GS101_SEQ_MAX_OPS];
	struct gs101_seq_op ulps_out_ops[GS101_RATES][GS101_SEQ_MAX_OPS];
	int n_ulps_in;
	int n_ulps_out;
	/*
	 * 5e.1 Bildrate (Plan Abschnitt 4.1), unter cmd_lock:
	 * @hz_soll: eingestellte Bildrate = die des DRM-Modus bzw. die von Hand
	 *	festgelegte (@hz_fest). Gilt für die nächste volle Init.
	 * @hz: DSIM-Rate – wofür UNDERRUN_CTRL/CMD_TE_CTRL1 zuletzt geschrieben
	 *	wurden bzw. die nächste Init/der nächste ULPS-Austritt schreibt.
	 *	Nie unter der Bildrate des Panels (sonst 45 Bilder/s).
	 */
	unsigned int hz_soll;
	unsigned int hz;
	unsigned int hz_reg_writes;	/* Register im Betrieb umgestellt (sonst nur gemerkt) */
	/*
	 * Sperre der Bildrate: eine Umschaltung zur Zeit. Der Flush des DECON
	 * hält sie von der Entscheidung bis nach dem Auslösen des Bildes
	 * (gs101_dsim_flush_begin/_end), debugfs „hz“ und die
	 * Leerlauf-Absenkung nehmen sie ebenfalls. Reihenfolge: hz_lock, dann
	 * die Sperre des Panels, dann cmd_lock. Die Felder darunter stehen
	 * unter hz_lock; debugfs liest die Zähler ohne Sperre.
	 */
	struct mutex hz_lock;
	unsigned int hz_modus;		/* Bildrate des DRM-Modus (Commit bzw. Einschalten) */
	unsigned int hz_fest;		/* debugfs „hz“: 60/90 = von Hand, 0 = Modus */
	unsigned int hz_wechsel;	/* Panel-Befehle zum Umschalten (Modus, debugfs „hz“) */
	unsigned int hz_fehler;		/* gescheiterte Panel-Befehle (Umschalten und Anheben) */
	unsigned int modus_nahtlos;	/* Moduswechsel im Flush (ohne Aus/An) */
	unsigned int modus_voll;	/* Moduswechsel mit voller Init (Aus/An, Einschalten) */
	/* 5e.1 Schritt 5: Leerlauf-Absenkung */
	struct delayed_work idle_work;
	unsigned long last_flush;	/* jiffies des letzten ausgelösten Bildes */
	unsigned int idle_ab;		/* Panel auf 60 Hz abgesenkt */
	unsigned int idle_auf;		/* vor dem nächsten Bild wieder auf 90 Hz */
	unsigned int idle_dunkel;	/* nicht abgesenkt: untere Helligkeitszone */
	unsigned int idle_fehler;	/* Befehl zum Absenken gescheitert */
	/* Videotakt (gs101_video_takt) */
	ktime_t bild_zeit;		/* Zeitpunkt des letzten Flushs */
	unsigned int video_bilder;	/* langsame Bilder in Folge */
	unsigned int video_ab;		/* bei laufendem Video auf 60 Hz abgesenkt */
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

/* Ausführen unter cmd_lock; „best effort“ siehe gs101_seq_run() */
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
 * PMU MIPI_DCPHY_M4M4 Bit 0 (Android phy-exynos-mipi.c, ISO_BYPASS):
 * 1 = PHY an, 0 = isoliert. Nur per regmap_update_bits – das läuft bei
 * gs101 als SMC-RMW in EL3 ohne non-secure Lesezugriff auf die PMU.
 * Liefert 0, wenn geschaltet wurde, -ENODEV ohne PMU (Review 5b: die
 * Lesepfade hängen am Ergebnis, nicht am DSIM-Zustand).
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
	/* ohne Gerätelink hält niemand die cmu_dpu-Takte des DECON (Schritt 4) */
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
 * Alle DSIM- und D-PHY-Register im Zeilenformat von scripts/dpu-regdump.py,
 * damit sie sich direkt mit docs/phase5/2026-10-13-regdump-2.txt
 * vergleichen lassen. FIFOs (PKTHDR, PAYLOAD, RXFIFO) werden wie dort
 * ausgelassen; RXFIFO zu lesen entnähme Daten.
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
 * DSI-Hänger: ein komplettes Aus/An wie Androids exynos_recovery, unter
 * einem einzigen Satz Modeset-Sperren. Nicht per drm_atomic_helper_suspend/
 * resume: resume ersetzt die Zustände ohne Sperren (drm_mode_config_reset)
 * und liefe so in gleichzeitige Commits von phoc (Review 5b). Immer im
 * Work-Item, nie im Commit selbst – der hält die Sperren schon.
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
	 * Hibernation (Schritt 4): während der Rettung sperren und vorher
	 * austreten (vor den Sperren: der Austritt ist ein eigener Commit).
	 * Bleibt der Self-Refresh trotzdem (Austritt gescheitert oder
	 * ausgeschaltet), läuft das Aus/An unten aus dem Self-Refresh.
	 * Android sperrt bei der Rettung nicht (decon_trigger_recovery); der
	 * Port braucht die Sperre, damit nicht zwischen Aus und An ein
	 * Eintritt läuft.
	 */
	hiber = gs101_decon_hiber(drm_crtc_from_index(drm, 0));
	gs101_hiber_block_exit(hiber);
	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	/*
	 * unter den Sperren: weder beim Herunterfahren noch bei Display aus
	 * einschalten. Hibernation (Schritt 4): Im Self-Refresh ist das Display
	 * für den Nutzer an (effectively_active); das Aus/An läuft dann aus
	 * dem Self-Refresh (Display aus aus der Hibernation, dann An).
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
			/* nichts gerettet: Abstand und Folgezähler nicht verbrauchen */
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

/* cmd_lock gehalten; @forced (debugfs) umgeht Abstand und Folgezähler */
static void gs101_dsim_request_recover(struct gs101_dsim *dsim, bool forced)
{
	struct drm_device *drm = dsim->encoder.dev;
	unsigned int frames;

	lockdep_assert_held(&dsim->cmd_lock);
	if (!drm)
		return;		/* noch nicht gebunden (Panel-Probe) */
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
	/* erzwungene Rettungen (debugfs) verbrauchen kein Budget der automatischen */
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

/* Wartet, bis in FIFOCTRL alle Bits aus @mask gesetzt (@set) bzw. gelöscht sind */
static int gs101_dsim_wait_fifo(struct gs101_dsim *dsim, u32 mask, bool set)
{
	u32 v;

	return readl_poll_timeout(dsim->regs + DSIM_FIFOCTRL, v,
				  set ? (v & mask) == mask : !(v & mask),
				  10, GS101_DSIM_FIFO_TIMEOUT_US);
}

/* Ein Paket über die SFR-FIFOs senden und warten, bis es den Link verlassen hat */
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

	/* Rest verwerfen (Prüfsumme, EoT, Polsterung) */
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
	 * Display aus bzw. Init gescheitert: sofort Fehler, ohne die Domäne zu
	 * wecken. Bewusste Abweichung: Androids dsim_host_transfer weckt erst
	 * und lehnt dann ab (WARN, -EPERM).
	 */
	scoped_guard(mutex, &dsim->cmd_lock) {
		if (dsim->state == GS101_DSIM_OFF)
			return -ENODEV;
		if (dsim->state == GS101_DSIM_ERROR)
			return -EIO;
	}

	/*
	 * Hibernation Schritt 3, wie Androids dsim_host_transfer: Referenz vor
	 * cmd_lock holen (weckt den DSIM aus ULPS, der Rückruf nimmt cmd_lock
	 * selbst), danach mit Autosuspend abgeben.
	 *
	 * HIBERNATION-BEFEHLSWEG (Schritt 4, Plan Risiko 2): In der Hibernation
	 * weckt ein Befehl wie bei Android nur den DSIM – über den Gerätelink
	 * dazu Domänen und cmu_dpu-Takte des DECON, der DECON selbst bleibt
	 * gestoppt, es gibt kein Bild. Sperrt der DSIM nach dem ULPS-Austritt
	 * Befehle bis zum ersten Bild (CMD_LOCK, wird am Gerät gemessen), wäre
	 * hier stattdessen ein Austritt mit Bild nötig: gs101_hiber_block_exit()
	 * + gs101_hiber_unblock_enter() vor der Referenz. Das ginge nur von
	 * außerhalb eines Commits (Backlight-sysfs) – Panel-Befehle aus dem
	 * Commit-Tail (Panel-Bridge enable/disable) liefen sonst in den eigenen
	 * Commit (blockierender Commit unter Modeset-Sperren). Dafür bräuchte
	 * es einen Merker „im Commit“ und den asynchronen Austritt.
	 */
	ret = pm_runtime_resume_and_get(dsim->dev);
	if (ret) {
		dev_err_ratelimited(dsim->dev, "Runtime-Resume vor dem Befehl: %zd\n", ret);
		return ret;
	}

	scoped_guard(mutex, &dsim->cmd_lock) {
		/* erneut prüfen: Ein gescheiterter ULPS-Austritt setzt „fehler“ */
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
 * Hibernation Schritt 3: Runtime-PM wie Androids dsim_runtime_suspend/
 * _resume (exynos_drm_dsim.c). Display an hält eine Referenz (gs101_pd_on);
 * erst wenn sie abgegeben ist und kein DSI-Befehl mehr läuft, geht der DSIM
 * nach 20 ms (Autosuspend) in ULPS: Folge wie dsim_reg_stop_and_enter_ulps,
 * PLL aus, PHY isoliert, idle-ip ruhend. Resume aus ULPS: PHY an, volle
 * Init samt ULPS-Austritt und Start (dsim_reg_init +
 * dsim_reg_exit_ulps_and_start), idle-ip beschäftigt. Aus „aus“ und
 * „fehler“ tun beide nichts: Display aus gibt die Referenz erst nach dem
 * eigenen Stopp ab. genpd ruft den Suspend vor dem Abschalten und den
 * Resume nach dem Einschalten der Domäne, die Register sind in beiden
 * Rückrufen erreichbar. Beide nehmen cmd_lock: Wer cmd_lock hält, darf
 * keinen synchronen Runtime-Resume/-Suspend auslösen.
 *
 * Solange es keinen Auslöser gibt (Hibernation Schritt 4), gibt der DSIM
 * bei Display an seine Referenz nie ab; die Rückrufe laufen dann nur bei
 * Display aus und tun nichts.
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
		 * TE fernhalten bis nach dem Start beim Austritt (Abweichung von
		 * Android, siehe gs101_dsim_ulps_probe): ein TE-Ereignis in der
		 * Neueinrichtung sperrt den DSIM (CMD_LOCK) bis zum nächsten Bild.
		 */
		gs101_dsim_te_pins(dsim, false);
		/* wie dsim_reg_stop_and_enter_ulps(): die CAL läuft auch nach einem Fehler weiter */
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
		ret = 0;		/* ohne PMU: nie isoliert */
	if (!ret) {
		dsim->phy_isolated = false;
		/* 5e.1: die Folge der laufenden Bildrate (TE-Schutz, Underrun) */
		ret = gs101_dsim_run(dsim, gs101_dsim_ulps_out_ops(dsim),
				     dsim->n_ulps_out, "ULPS-Austritt", false);
	}
	dsim->rpm_ulps_out++;
	/* nach dem Start stört TE nicht mehr; nach einem Fehler setzt die Rettung ihn ohnehin */
	gs101_dsim_te_pins(dsim, true);
	if (ret) {
		/*
		 * wie eine gescheiterte Init: Zustand „fehler“, Rettung (Aus/An)
		 * anstoßen. 0 zurück wie Android – ein Fehler hier sperrte die
		 * Runtime-PM des DSIM bis zum Neustart.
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
 * Hibernation, Schritt 2 des Plans (Messhilfe, wird später entfernt):
 * debugfs „ulps-probe“, Schreiben von <ms> (1–60000). Bei eingeschaltetem
 * Display unter allen Modeset-Sperren (phoc wartet): DECON anhalten
 * (gs101_decon_quiesce), ULPS-Eintritt wie Android, PHY isolieren, <ms>
 * warten, Isolation aus, ULPS-Austritt wie Android, dann ohne neues Bild ein
 * DCS-NOP und get_power_mode. Die Domänen bleiben an, der DECON wird nicht
 * gestoppt; das nächste Bild startet ihn wie jeder Commit. Ergebnis in
 * debugfs „dsim“ (Zeile ULPS-Probe). Klärt vor allem, ob der DSIM nach dem
 * Austritt Befehle annimmt (CMD_LOCK, LINK_STATUS1).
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
		 * TE vom DSIM fernhalten, solange er im ULPS ist und neu
		 * eingerichtet wird (Abweichung von Android, 2026-11-27): Trifft
		 * ein TE-Ereignis die Neueinrichtung, steht der DSIM danach in
		 * CMD_MODE + CMD_LOCK (LINK_STATUS1 0x06000000), die Datenlanes
		 * nehmen keine ULPS-Anforderung an und erst ein Bild löst die
		 * Sperre (~4 % der Austritte; mit TE aus 0 von 200). Android
		 * trifft das kaum, seine Austritte kommen aus Commits am Vsync.
		 */
		gs101_dsim_te_pins(dsim, false);
		dsim->ulps.dphy_vor = readl(dsim->regs + DSIM_DPHY_STATUS);
		t0 = ktime_get();
		/* wie dsim_reg_stop_and_enter_ulps(): die CAL läuft auch nach einem Fehler weiter */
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
		/* nach dem Start stört TE nicht mehr (die Testbefehle unten laufen mit TE an) */
		gs101_dsim_te_pins(dsim, true);
		ret = dsim->ulps.ret_ein ?: dsim->ulps.ret_aus;
		if (dsim->ulps.ret_aus) {
			/*
			 * wie eine gescheiterte Init: Zustand „fehler“ und die
			 * Rettung (Aus/An) anstoßen; das Work-Item wartet auf die
			 * Modeset-Sperren, die wir unten freigeben.
			 */
			dsim->state = GS101_DSIM_ERROR;
			gs101_dsim_request_recover(dsim, true);
		}
	}
	if (ret)
		goto unlock;

	/* ohne neues Bild: Schreib- und Lesebefehl über den normalen Weg */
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
	 * Nicht neben der Hibernation: Der Tail eines Eintritts-Commits läuft ohne
	 * Modeset-Sperren; die Probe könnte den DECON noch für gehalten halten,
	 * während der Tail ihn abschaltet (Durchsicht Schritt 5, Wettlauf 3).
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

	/* Nachweis „PLL und Lanes aus“, gelesen vor der Isolation (Abnahme 4) */
	if (dsim->stops == 1 || ret)
		dev_info(dsim->dev, "Stopp (%d): PLL_CON0 0x%08x PLL_STAT0 0x%08x MC_GNR_CON0 0x%08x\n",
			 ret, pll, stat, mc);
	else
		dev_dbg(dsim->dev, "Stopp (%d): PLL_CON0 0x%08x PLL_STAT0 0x%08x MC_GNR_CON0 0x%08x\n",
			ret, pll, stat, mc);
}

static void gs101_dsim_enable_rate(struct gs101_dsim *dsim, unsigned int hz);

/*
 * Encoder an: läuft nach Panel-prepare (nur Versorgung) und vor
 * Panel-enable (Reset + Befehle), wie Androids dsim_encoder_enable.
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
	 * Hibernation (Schritt 4), Austritt wie Androids dsim_encoder_enable:
	 * die beim Eintritt abgegebene Referenz zurückholen; der Runtime-Resume
	 * verlässt ULPS (volle Init, ULPS-Austritt, Start). Ein gescheiterter
	 * Austritt setzt dort „fehler“ und stößt die Rettung an. Ohne cmd_lock:
	 * Der Resume-Rückruf nimmt ihn selbst.
	 */
	if (old && old->self_refresh_active) {
		gs101_pd_on(&dsim->pd);
		scoped_guard(mutex, &dsim->cmd_lock)
			if (dsim->state == GS101_DSIM_ON || dsim->state == GS101_DSIM_ADOPTED)
				return;
		/*
		 * Durchsicht: Austritt gescheitert („fehler“) und die Rettung
		 * gedrosselt – dann volle Init wie bei Display an, sonst startete
		 * der DECON Bilder ins Leere, bis jemand das Display aus- und
		 * wieder einschaltet.
		 */
		dev_warn(dsim->dev, "Self-Refresh-Austritt im Zustand %s: volle Init\n",
			 gs101_dsim_state_name[dsim->state]);
	}

	/* übernommen: Hardware läuft schon (Handover, wie Android skip_init) */
	scoped_guard(mutex, &dsim->cmd_lock)
		if (dsim->state == GS101_DSIM_ADOPTED || dsim->state == GS101_DSIM_ON)
			return;
	/*
	 * 5e.1 Schritt 3: Bildrate des neuen Modus übernehmen, bevor DSIM und
	 * Panel eingerichtet werden (Android: Encoder-atomic_mode_set und
	 * exynos_panel_bridge_mode_set laufen vor dem Einschalten und merken
	 * nur). Ohne cmd_lock: Sperrenfolge hz_lock, Panel, cmd_lock.
	 */
	new = crtc ? drm_atomic_get_new_crtc_state(state, crtc) : NULL;
	if (new)
		gs101_dsim_enable_rate(dsim, gs101_mode_hz(drm_mode_vrefresh(&new->mode)));
	/* Android _dsim_enable: beschäftigt (sperrt SICD), auch wenn die Init scheitert */
	exynos_update_ip_idle_status(dsim->idle_ip, EXYNOS_IDLE_IP_BESCHAEFTIGT);
	/*
	 * Phase 5d.2: Domänen an, bevor ein DSIM-/D-PHY-Register angefasst
	 * wird. Ohne cmd_lock wie Androids _dsim_enable (pm_runtime_get_sync
	 * vor state_lock): Der Runtime-Resume nimmt cmd_lock selbst.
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
		ret = 0;		/* ohne PMU: nie isoliert */
	if (!ret) {
		dsim->phy_isolated = false;
		/*
		 * 5e.1: Volle Init mit der eingestellten Bildrate (oben aus dem
		 * Modus übernommen), wie Androids Encoder-atomic_mode_set vor dem
		 * Einschalten (dsim->config trägt die Bildrate des Modus in
		 * dsim_reg_init). Das Panel bekommt dieselbe gleich danach in
		 * seiner Init (s6e3fc3_init) – der erste Flush findet dann nichts
		 * umzustellen und sendet keinen Befehl in die Sperre zwischen
		 * TE-an und erstem Bild.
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
 * Encoder aus: läuft nach Panel-disable (Sleep-In) und vor
 * Panel-unprepare (Reset, VCI aus). Danach: PLL aus, PHY isoliert.
 *
 * Hibernation (Schritt 4) wie Androids dsim_encoder_disable: Beim Eintritt
 * (neuer Zustand self_refresh_active) bleiben Panel und TE-Pin an, der
 * DSIM gibt nur seine Display-an-Referenz synchron ab (pm_runtime_put_sync)
 * – direkt, nicht über gs101_pd_off, damit pd_keep=1 die Domänen hält
 * (DECON, DPP), ULPS aber trotzdem kommt. Nach 20 ms Autosuspend seit dem
 * letzten Befehl folgt der ULPS-Eintritt im Runtime-Suspend. Display aus
 * aus der Hibernation holt erst die Referenz (ULPS-Austritt), dann folgt
 * der gewohnte Stopp; die Panel-Bridge hat vorher schon per DSI abgeschaltet
 * (weckt den DSIM selbst).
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
		 * Androids regulärer Self-Refresh: nur in den Runtime-Leerlauf.
		 * Vorher das laufende Bild abwarten (Port-Reihenfolge: Encoder
		 * vor CRTC, Android hält den DECON davor an). TE-Pin bleibt an.
		 * Ohne cmd_lock: Der Suspend-Rückruf nimmt ihn selbst.
		 */
		gs101_decon_quiesce(crtc);
		gs101_pd_put_sync(&dsim->pd);
		return;
	case GS101_DSIM_DIS_SR_STOP:
		/* Referenz zurück, die der Eintritt abgab (ULPS-Austritt im Resume) */
		gs101_pd_on(&dsim->pd);
		break;
	case GS101_DSIM_DIS_STOP:
		break;
	}
	gs101_decon_quiesce(crtc);

	guard(mutex)(&dsim->cmd_lock);
	if (dsim->state == GS101_DSIM_OFF)
		return;
	/* Phase 5d.2, Review: Einschalten der Domäne gescheitert – nichts anfassen */
	if (!dsim->pd.held) {
		gs101_dsim_te_pins(dsim, false);
		dsim->state = GS101_DSIM_OFF;
		exynos_update_ip_idle_status(dsim->idle_ip, EXYNOS_IDLE_IP_RUHEND);
		return;
	}
	dsim->stops++;
	if (dsim->phy_isolated) {
		/* Einschalten der PHY scheiterte (fehler): die isolierte D-PHY nicht anfassen (Review 5c) */
		dev_warn(dsim->dev, "Stopp: D-PHY isoliert, Ablauf übersprungen\n");
	} else {
		ret = gs101_dsim_run(dsim, dsim->stop_ops, dsim->n_stop, "Stopp", true);
		gs101_dsim_log_stop(dsim, ret);
		dsim->phy_isolated = !gs101_dsim_phy_power(dsim, false);
	}
	gs101_dsim_te_pins(dsim, false);
	/* auch nach einem Fehler: die nächste Init beginnt mit Software-Reset */
	dsim->state = GS101_DSIM_OFF;
	/* Android _dsim_disable: ruhend */
	exynos_update_ip_idle_status(dsim->idle_ip, EXYNOS_IDLE_IP_RUHEND);
	/*
	 * Phase 5d.2: gestoppt, PHY isoliert – Referenz abgeben (DECON gibt
	 * zuletzt ab). pm_runtime_put ist asynchron: Der Suspend-Rückruf läuft
	 * erst nach cmd_lock (bzw. nach 20 ms Autosuspend) und sieht „aus“.
	 */
	gs101_pd_off(&dsim->pd);
}

/*
 * Hibernation (Schritt 4) wie Androids exynos_panel_atomic_check
 * (panel-samsung-drv.c): Self-Refresh nur im Command-Mode – der Port kennt
 * nur ihn (S6E3FC3, Bildspeicher im Panel). Ohne self_refresh_aware lässt
 * die Hibernation-Steuerung den Eintritts-Commit aus.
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
 * 5e.1 Schritt 2: DSIM-Rate setzen wie Androids dsim_set_display_mode():
 * merken (für Init und ULPS-Austritt) und, nur wenn der DSIM läuft,
 * dsim_reg_set_vrr_config() – im Command-Mode genau UNDERRUN_CTRL und
 * CMD_TE_CTRL0/1. In ULPS, aus und fehler bleibt es beim Merken: Die
 * nächste Folge schreibt die Werte. „an“/„übernommen“ unter cmd_lock heißt
 * Runtime-aktiv (der Suspend-Rückruf setzt „ulps“ unter cmd_lock), über den
 * Gerätelink also Domäne und cmu_dpu-Takte an.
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
 * 5e.1 Schritte 3 und 5: die eingestellte Bildrate herstellen, Ablauf wie
 * Androids decon_seamless_mode_set(): erst der Panel-Befehl
 * (drm_bridge_chain_mode_set → s6e3fc3_change_frequency), dann die
 * DSIM-Register (atomic_mode_set → dsim_reg_set_vrr_config); kein Aus/An,
 * kein PLL-Wechsel. Eingestellt ist die Bildrate des DRM-Modus oder die von
 * Hand festgelegte. Verglichen wird mit dem Stand der Hardware
 * (gs101_rate_act): Derselbe Weg hebt die Leerlauf-Absenkung auf (Panel 60,
 * DSIM 90 – nur der Panel-Befehl) und holt einen gescheiterten Befehl nach.
 * Ist das Panel nicht an, merken sich Panel und DSIM die Bildrate nur.
 *
 * Scheitert der Panel-Befehl, ist die Bildrate des Panels unbekannt: Der
 * DSIM geht dann auf 90 Hz (nie unter die Panel-Rate, Plan 4.1); der
 * nächste Commit sendet erneut.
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
			/* Panel lief abgesenkt (merkt 90, bekam 60) und geht zurück auf 90 */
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
 * Encoder-enable vor der vollen Init: Bildrate des neuen Modus merken –
 * Panel (für seine Init) und DSIM (hz_soll). Gesendet wird hier nichts.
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

/* der DSIM der Karte (es gibt genau einen Encoder dieses Treibers) */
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
 * Läuft ein Video mit höchstens 30 Bildern/s, steht oder geht das Panel auf
 * 60 Hz – auf demselben Weg wie die Leerlauf-Absenkung (eingestellt bleibt
 * 90, untere Helligkeitszone ausgenommen). true: nicht wieder anheben.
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
	/* nur wenn es wirklich abgesenkt ist, sonst den üblichen Weg gehen */
	return !s6e3fc3_get_refresh(dsim->panel, &p_soll, &p_sent) &&
	       p_soll == GS101_HZ_90 && p_sent == GS101_HZ_60;
}

/*
 * Flush des DECON, vor decon_reg_start (Androids decon_atomic_flush →
 * decon_seamless_mode_set): Bildrate des Modus @hz herstellen und den
 * Zeitgeber der Leerlauf-Absenkung auf „jetzt + idle_delay_ms“ stellen.
 * Kommt mit gehaltener hz_lock zurück; gs101_dsim_flush_end() gibt sie
 * frei, wenn das Bild ausgelöst ist. Der DSIM läuft hier (Encoder-enable
 * bzw. Hibernation-Austritt sind durch) und nimmt Befehle an, außer direkt
 * nach dem Einschalten – dann gibt es nichts umzustellen (siehe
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
 * 5e.1 Schritt 5: Leerlauf-Absenkung. idle_delay_ms nach dem letzten
 * ausgelösten Bild geht das Panel von 90 auf 60 Hz; Modus und DSIM-Rate
 * bleiben 90 (DSIM-Rate ≥ Panel-Rate ist unschädlich). Der nächste Flush
 * sieht Panel ≠ Modus und sendet vor dem Bild wieder 90 Hz.
 *
 * Hibernation: Die Arbeit läuft lange nach dem Eintritt (50 ms). Der Befehl
 * geht wie die Helligkeit über gs101_dsim_transfer: Runtime-Resume weckt
 * nur den DSIM (über den Gerätelink Domänen und Takte), der DECON bleibt
 * gestoppt, es gibt kein Bild und keinen Commit; 20 ms später geht der DSIM
 * wieder in ULPS. Je Stillstand also genau ein zusätzliches Wecken der
 * Domänen, kein Bild. Bewusst nicht beim Eintritt in die Hibernation
 * gesendet: Das wäre 50 ms statt Androids 1500 ms nach dem letzten Bild,
 * jede kurze Pause begänne mit einem Bildratenwechsel.
 *
 * Nicht abgesenkt wird bei Display aus, bei von Hand festgelegter Bildrate
 * und in der unteren Helligkeitszone (s6e3fc3_idle_lower).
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
	/* inzwischen kam ein Bild (der Flush hielt die Sperre): später erneut */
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
 * Bildrate von Hand festlegen (debugfs „hz“, Diagnose): 60 oder 90 gilt
 * statt der Bildrate des Modus, 0 folgt wieder dem Modus. Vorher wie der
 * Schalter „hibernation“ sperren und austreten: Der Austritts-Commit
 * überträgt ein Bild, danach nimmt der DSIM Befehle sicher an. Umgestellt
 * wird auf demselben Weg wie im Commit (gs101_dsim_apply_rate). Eine
 * festgelegte Bildrate schaltet die Leerlauf-Absenkung ab.
 *
 * Nie unter Modeset-Sperren oder aus einem Commit (gs101_hiber_block_exit).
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
 * eingestellt/DSIM und was das Panel sich gemerkt hat bzw. zuletzt bekam
 * (0 = unbekannt oder aus). Ohne cmd_lock aufrufen.
 */
static void gs101_dsim_rates(struct gs101_dsim *dsim, unsigned int *soll,
			     unsigned int *panel_soll, unsigned int *panel,
			     unsigned int *hz)
{
	scoped_guard(mutex, &dsim->cmd_lock) {
		*soll = dsim->hz_soll;
		*hz = dsim->hz;
	}
	/* Panel-Sperre nie unter cmd_lock: Das Panel sendet unter seiner Sperre */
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

/* Zeilen zu Bildrate, Moduswechsel und Leerlauf-Absenkung für debugfs „decon“ */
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
 * Hibernation Schritt 4: Gerätelink DSIM → DECON mit DL_FLAG_PM_RUNTIME wie
 * Androids dsim_encoder_enable. Ist der DSIM aktiv (Runtime-PM), ist es der
 * DECON auch – und mit ihm die cmu_dpu-Takte, die der DSIM für jeden
 * Registerzugriff braucht (DSIM liegt in DISP, die Gates in CMU_DPU). Ein
 * DSI-Befehl in der Hibernation weckt so über pm_runtime_resume_and_get
 * erst den DECON (Domänen, Takte), dann den DSIM (ULPS-Austritt); der
 * DECON schläft erst nach dem DSIM.
 *
 * Abweichung: Android legt den Link im Encoder-enable an, beim Wechsel aus
 * „suspend“ vor dem ersten pm_runtime_get_sync. Im Port ist der DSIM seit
 * dem Probe aktiv (übernommen, Referenz gehalten) und der Encoder-enable
 * kehrt dann sofort zurück. Darum hier beim Binden, mit DL_FLAG_RPM_ACTIVE
 * (der aktive DSIM hält den DECON ab sofort) und ohne Verwaltung durch den
 * Treiberkern (DL_FLAG_STATELESS statt AUTOREMOVE_SUPPLIER): Das Binden
 * läuft oft noch im Probe des DSIM, und es gibt nur einen DECON.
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
	/* erst jetzt mitbinden: Das Panel hält VCI, bevor simpledrm verdrängt wird */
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

/* devm: debugfs „recover“ entfernen, laufende Rettung abwarten (Review 5b) */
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
 * 5e.1: Init und ULPS-Austritt für 60 und 90 Hz bauen. Beide Raten müssen
 * gleich lange Folgen liefern (es unterscheiden sich nur zwei Werte).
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
	/* Übernahme: Der Bootloader hinterlässt DSIM und Panel in 60 Hz */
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

	/* TE-Pin: Zustände heißen nicht „default“, also wählt der Kern beim Probe nichts */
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

	/* Domänen an (Bootloader): Runtime-PM „aktiv“ mit Referenz (Phase 5d.2) */
	ret = gs101_pd_init(&dsim->pd, dev, false);
	if (ret)
		return ret;
	/* Hibernation Schritt 3 wie Androids dsim_probe; devm nimmt es mit pm_runtime_disable zurück */
	pm_runtime_set_autosuspend_delay(dev, GS101_DSIM_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);

	/*
	 * Android exynos_dsim_probe meldet ruhend und _dsim_enable gleich
	 * danach beschäftigt. Hier läuft der DSIM schon (Bootloader) – auch
	 * wenn die Bootprüfung scheitert und simpledrm weiter überträgt.
	 */
	dsim->idle_ip = exynos_get_idle_ip_index(dev_name(dev));
	status1 = readl(dsim->regs + DSIM_LINK_STATUS1);
	ret = gs101_dsim_check_boot(status1, &why);
	if (ret)
		return dev_err_probe(dev, ret,
			"Bootzustand passt nicht: %s (LINK_STATUS1 0x%08x) - simpledrm bleibt\n",
			why, status1);

	dsim->state = GS101_DSIM_ADOPTED;
	/* SMC-Weg prüfen: Die PHY ist an (Bootloader), Bit 0 bleibt 1 */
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

	/* legt das Panel (DT-Kind panel@0) als DSI-Gerät an */
	dsim->host.dev = dev;
	dsim->host.ops = &gs101_dsim_host_ops;
	ret = mipi_dsi_host_register(&dsim->host);
	if (ret)
		return dev_err_probe(dev, ret, "DSI-Host nicht angemeldet\n");
	/* erst jetzt: Eine Rettung braucht den angemeldeten Host (Review 5b) */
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

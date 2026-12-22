// SPDX-License-Identifier: GPL-2.0-only
/*
 * DECON0 - display controller of the gs101, the CRTC in DRM.
 *
 * At boot it adopts the bootloader state (command mode, hardware
 * trigger via the panel's TE, window 5 → DPP L0, DSC0+DSC1 → DSIM0). From
 * the first display off on, the driver stops DECON0, resets it together with
 * DSC and rebuilds everything itself on enable (phase 5c, sequences in
 * gs101_decon_seq.c). Transfers only happen on change (spec 5a 4.2):
 * commit → start + shadow update + unmask trigger, IRQ frame start →
 * mask trigger and flip event (like Android, 5e.1 step 6; with
 * gs101_drm.flip_bei_start=0 only at IRQ frame done as up to r294).
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/ratelimit.h>
#include <linux/samsung-iommu.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "gs101_decon_seq.h"
#include "gs101_drm.h"
#include "gs101_hiber.h"
#include "gs101_hw.h"
#include "gs101_plan.h"
#include "gs101_plane.h"
#include "gs101_qos.h"
#include "gs101_regs.h"

#define GS101_FRAME_TIMEOUT_MS	100

bool gs101_decon_keep;
module_param_named(decon_keep, gs101_decon_keep, bool, 0644);
MODULE_PARM_DESC(decon_keep, "DECON, DSC und DPP bei Display aus nie stoppen oder zurücksetzen (Verhalten 5b, Notschalter Spec 5c 4.5)");

/*
 * 5e.1 step 6: Android reports the flip at frame start
 * (decon_check_fs_pending_locked → decon_send_vblank_event_locked): the
 * shadow registers have been taken over, the old buffer is no longer read.
 * The compositor thus gets the whole frame period for the next frame instead
 * of period minus frame duration (4.8 ms; at 90 Hz 6.3 ms would remain → 45 frames/s).
 */
static bool gs101_flip_bei_start = true;
module_param_named(flip_bei_start, gs101_flip_bei_start, bool, 0644);
MODULE_PARM_DESC(flip_bei_start, "Flip-Ereignis beim Bildstart wie Android (5e.1 Schritt 6); 0 = beim Bildende wie bis r294 (Notschalter, gilt ab dem nächsten Commit)");

/*
 * 5e.1 step 3: switch between the modes 60 and 90 Hz without off/on like
 * Android's decon_check_modeset (seamless_mode_changed); with 0 it runs as a
 * full modeset (panel reset, about 0.3 s dark) - except from
 * hibernation, see gs101_decon_atomic_check.
 */
static bool gs101_seamless = true;
module_param_named(seamless, gs101_seamless, bool, 0644);
MODULE_PARM_DESC(seamless, "Moduswechsel 60/90 Hz nahtlos wie Android (5e.1 Schritt 3); 0 = voller Modeset mit Aus/An (Notschalter; aus der Hibernation immer nahtlos)");

static unsigned int gs101_decon_fifo;
module_param_named(decon_fifo, gs101_decon_fifo, uint, 0644);
MODULE_PARM_DESC(decon_fifo, "Ausgabepuffer des DECON wie Android statt wie der Bootloader, Summe aus 1 = alle 13 SRAMs, 2 = Urgent, 4 = DTA (Vorgabe 0); wirkt ab der nächsten Einrichtung (Display aus/an, Hibernation)");

/* who sent the flip event (counters in debugfs) */
enum gs101_flip_src {
	GS101_FLIP_START,	/* IRQ Bildstart (Android) */
	GS101_FLIP_DONE,	/* IRQ Bildende (flip_bei_start=0) */
	GS101_FLIP_WD,		/* watchdog: frame did not come */
	GS101_FLIP_OTHER,	/* no start possible, disable */
	GS101_FLIP_SRCS,
};

static const char * const gs101_decon_state_name[] = {
	[GS101_DECON_ADOPTED] = "übernommen",
	[GS101_DECON_ON] = "an",
	[GS101_DECON_OFF] = "aus",
	[GS101_DECON_OFF_NORESET] = "aus-ohne-reset",
	[GS101_DECON_ERROR] = "fehler",
	[GS101_DECON_HIBERNATION] = "hibernation",
};

/* Phase 5f: CRC of the frames sent, ring for debugfs "crc" */
#define GS101_CRC_RING		64

enum gs101_crc_mode {
	GS101_CRC_OFF,
	GS101_CRC_ON,		/* start bit stays set (Android's decon_reg_set_start_crc(1)) */
	GS101_CRC_REARM,	/* start bit off and on again before every frame */
	GS101_CRC_MODES
};

struct gs101_crc {
	enum gs101_crc_mode want;	/* debugfs */
	bool running;			/* start bit set since the last DECON init */
	unsigned int n;			/* entries so far */
	struct {
		unsigned int frame;	/* frame_dones, like frame_count */
		u32 rgb[3];
	} ring[GS101_CRC_RING];
};

/* CRTC state with the window plan and the clock demand of the commit (phase 5f) */
struct gs101_crtc_state {
	struct drm_crtc_state base;
	struct gs101_plan plan;
	struct gs101_bts_need need;
	struct gs101_qos_req req;	/* what of it is requested */
};

struct gs101_decon {
	struct device *dev;
	void __iomem *main;
	void __iomem *win;
	void __iomem *sub;
	void __iomem *wincon;
	phys_addr_t main_phys;
	phys_addr_t win_phys;
	phys_addr_t sub_phys;
	phys_addr_t wincon_phys;
	/* Phase 5d.2: power domains, write back CMU_DISP after power-on */
	struct gs101_pd pd;
	void __iomem *cmu_disp;
	void __iomem *sysreg_disp;
	struct gs101_seq_ctx pdseq;
	struct gs101_seq_buf disp_restore_seq;
	struct notifier_block pd_nb;
	unsigned int disp_restores;
	unsigned int disp_restore_errors;
	unsigned int rpm_suspends;	/* Hibernation Schritt 4: Gates per Runtime-PM aus */
	unsigned int rpm_resumes;	/* ... and on again */
	bool sleep_forced;		/* Systemschlaf: Gates per force_suspend aus (Durchsicht) */
	bool irqs_off;			/* with released domain: no register access in the IRQ */
	/*
	 * TRIG_CON, INT_PEND and the flip event: commit, IRQ and watchdog
	 * (Android's decon->slock). Order: reg_lock, inside it
	 * drm->event_lock, inside that stat_lock.
	 */
	spinlock_t reg_lock;
	struct drm_crtc crtc;
	struct drm_pending_vblank_event *event;	/* under reg_lock and drm->event_lock */
	struct delayed_work watchdog;
	unsigned int wd_retries;	/* watchdog rounds for the running frame */
	bool frame_active;		/* frame start seen, frame done not yet */
	/* 5e.1 Schritt 6, alle unter reg_lock */
	bool flip_start;		/* flip_bei_start, je Commit festgehalten */
	bool armed;			/* commit triggered, its frame start is pending */
	bool started;			/* Bildstart des letzten Commits gesehen */
	ktime_t armed_at;		/* trigger time (trigger unmasked) */
	unsigned int flips[GS101_FLIP_SRCS];
	unsigned int overlaps;		/* commit triggered while a frame was running */
	unsigned int done_timeouts;	/* watchdog: frame done did not come (flip was already out) */
	int irqs[3];
	unsigned int frame_starts;
	unsigned int frame_dones;
	unsigned int timeouts;
	/*
	 * 5e.1 step 1, measuring aid (under stat_lock, IRQ): interval between
	 * frame starts and frame duration (frame start → frame done) of the last
	 * GS101_FRAME_RING frames, each in µs. The port only transfers on
	 * change: with a static frame nothing is added, pauses appear as
	 * large intervals in the ring.
	 */
	spinlock_t stat_lock;
	ktime_t last_start;
	bool start_seen;		/* last_start valid */
	bool start_open;		/* frame start without frame done */
	u32 gaps[GS101_FRAME_RING];
	u32 durs[GS101_FRAME_RING];
	u32 waits[GS101_FRAME_RING];	/* step 6: trigger in the commit → frame start */
	unsigned int n_gaps;		/* each counted, ring index = n % GS101_FRAME_RING */
	unsigned int n_durs;
	unsigned int n_waits;
	unsigned int extra_irqs;	/* INT_PEND_EXTRA ≠ 0 (Review 5c: Dauerfeuer erkennen) */
	u32 last_extra;
	unsigned int conflicts;		/* INT_EXTRA_RESOURCE_CONFLICT */
	unsigned int extra_timeouts;	/* INT_EXTRA_TIME_OUT */
	/*
	 * Phase 5c: state and sequences; changed only in the commit path, which
	 * DRM processes per CRTC in order (commit dependencies)
	 */
	struct gs101_seq_ctx seq;
	enum gs101_decon_state state;
	unsigned int inits;
	unsigned int stops;
	unsigned int inst_stops;
	unsigned int resets;
	unsigned int nachgeholt;	/* r272: stop after off-without-reset made up in the flush */
	unsigned int init_errors;
	unsigned int start_errors;
	struct gs101_seq_buf init_seq;
	struct gs101_seq_buf irq_seq;
	struct gs101_seq_buf start_seq;
	struct gs101_seq_buf stop_seq;
	struct gs101_seq_buf inst_seq;
	struct gs101_seq_buf reset_seq;
	/* Phase 5f: channels, and the plan the window registers currently hold */
	struct gs101_dpp *dpp;
	struct gs101_plan plan;
	struct gs101_bts_need need;	/* of the last commit, for debugfs */
	unsigned int plan_writes;
	unsigned int vg_dropped;	/* frames without the video, channel not ready */
	/* debugfs tests of phase 5f, under reg_lock */
	struct gs101_win_test win_test;
	struct gs101_crc crc;
	struct dentry *win_test_file;
	struct dentry *crc_file;
	/* Hibernation Schritt 4 (gs101_hiber.c); Android: decon->hibernation */
	struct gs101_hiber hiber;
	/* 5e.3 Schritt 3: Seitenfehler der SysMMU (Handler unten) */
	bool iommu_handler;		/* registered with the SysMMU */
	unsigned int iommu_faults;
	unsigned long iommu_fault_iova;	/* zuletzt */
	struct ratelimit_state iommu_rs;
};

static inline struct gs101_decon *to_decon(struct drm_crtc *crtc)
{
	return container_of(crtc, struct gs101_decon, crtc);
}

static inline struct gs101_crtc_state *to_gs101_crtc_state(struct drm_crtc_state *cs)
{
	return container_of(cs, struct gs101_crtc_state, base);
}

/* Frame counter readable without root: if it stands still, nothing is transferred */
static ssize_t frame_count_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);
	u32 n = 0;

	/* domain off: registers not readable (SError), the counter is 0 anyway */
	if (gs101_pd_active(&decon->pd)) {
		n = readl(decon->main + DECON_FRAME_COUNT);
		gs101_pd_idle(&decon->pd);
	}
	return sysfs_emit(buf, "%u\n", n);
}
static DEVICE_ATTR_RO(frame_count);

static struct attribute *gs101_decon_attrs[] = {
	&dev_attr_frame_count.attr,
	NULL
};
ATTRIBUTE_GROUPS(gs101_decon);

/* 5e.3: operating mode of the DECON as client of the SysMMU (in the DT from step 4) */
static const char *gs101_decon_iommu_mode(struct gs101_decon *decon)
{
	switch (samsung_iommu_client_mode(decon->dev)) {
	case SAMSUNG_IOMMU_DURCHLASS:
		return "Kunde, Durchlass";
	case SAMSUNG_IOMMU_UEBERSETZUNG:
		return "Kunde, Übersetzung";
	default:
		return "kein Kunde";
	}
}

static u32 gs101_decon_us(ktime_t from, ktime_t to)
{
	return min_t(s64, max_t(s64, ktime_us_delta(to, from), 0), U32_MAX);
}

/* IRQ frame start; @armed: when the commit of this frame triggered, else NULL */
static void gs101_decon_note_start(struct gs101_decon *decon, const ktime_t *armed)
{
	ktime_t now = ktime_get();
	unsigned long flags;

	spin_lock_irqsave(&decon->stat_lock, flags);
	if (armed)
		decon->waits[decon->n_waits++ % GS101_FRAME_RING] =
			gs101_decon_us(*armed, now);
	if (decon->start_seen)
		decon->gaps[decon->n_gaps++ % GS101_FRAME_RING] =
			gs101_decon_us(decon->last_start, now);
	decon->last_start = now;
	decon->start_seen = true;
	decon->start_open = true;
	spin_unlock_irqrestore(&decon->stat_lock, flags);
}

/* IRQ Bildende */
static void gs101_decon_note_done(struct gs101_decon *decon)
{
	ktime_t now = ktime_get();
	unsigned long flags;

	spin_lock_irqsave(&decon->stat_lock, flags);
	if (decon->start_open)
		decon->durs[decon->n_durs++ % GS101_FRAME_RING] =
			gs101_decon_us(decon->last_start, now);
	decon->start_open = false;
	spin_unlock_irqrestore(&decon->stat_lock, flags);
}

/* print statistics of a ring; @n: values counted so far */
static void gs101_decon_stat_show(struct seq_file *s, struct gs101_decon *decon,
				  const char *name, const u32 *ring, const unsigned int *n,
				  bool classes)
{
	struct gs101_frame_stat st;
	u32 v[GS101_FRAME_RING];
	unsigned int have;
	unsigned long flags;

	spin_lock_irqsave(&decon->stat_lock, flags);
	have = min_t(unsigned int, *n, GS101_FRAME_RING);
	memcpy(v, ring, have * sizeof(*v));
	spin_unlock_irqrestore(&decon->stat_lock, flags);

	gs101_frame_stat(v, have, &st);
	if (!st.n) {
		seq_printf(s, "%s noch keine Messung\n", name);
		return;
	}
	seq_printf(s, "%s letzte %u: min %u, Median %u, Mittel %u, max %u µs\n",
		   name, st.n, st.min, st.median, st.mean, st.max);
	if (classes)
		seq_printf(s, "Abstandsklassen <9 ms: %u, 9–14 ms (90 Hz): %u, 14–20 ms (60 Hz): %u, 20–28 ms (45/s): %u, ≥28 ms: %u\n",
			   st.cls[GS101_FRAME_LT9], st.cls[GS101_FRAME_90],
			   st.cls[GS101_FRAME_60], st.cls[GS101_FRAME_45],
			   st.cls[GS101_FRAME_GE28]);
}

static int gs101_decon_show(struct seq_file *s, void *data)
{
	struct gs101_decon *decon = dev_get_drvdata(s->private);

	seq_printf(s, "Zustand        %s\n", gs101_decon_state_name[READ_ONCE(decon->state)]);
	seq_printf(s, "Inits          %u (Fehler %u)\n", decon->inits, decon->init_errors);
	seq_printf(s, "Stopps         %u (sofort %u, Resets %u, im Flush nachgeholt %u)\n",
		   decon->stops, decon->inst_stops, decon->resets, decon->nachgeholt);
	seq_printf(s, "Starts ohne RUN %u\n", decon->start_errors);
	seq_printf(s, "Domäne         %s (an %u, aus %u, pd_keep %d)\n",
		   decon->pd.held ? "gehalten" : "abgegeben", decon->pd.ons,
		   decon->pd.offs, READ_ONCE(gs101_pd_keep));
	seq_printf(s, "CMU_DISP       %u× zurückgeschrieben (Fehler %u)\n",
		   decon->disp_restores, decon->disp_restore_errors);
	seq_printf(s, "Runtime-PM     Gates aus %u, an %u, Nutzung %d\n",
		   READ_ONCE(decon->rpm_suspends), READ_ONCE(decon->rpm_resumes),
		   atomic_read(&decon->dev->power.usage_count));
	seq_printf(s, "SysMMU         %s, Fehler-Handler %s, Seitenfehler %u (zuletzt 0x%lx)\n",
		   gs101_decon_iommu_mode(decon),
		   decon->iommu_handler ? "angemeldet" : "nicht angemeldet",
		   READ_ONCE(decon->iommu_faults), READ_ONCE(decon->iommu_fault_iova));
	seq_printf(s, "frame_starts   %u\n", decon->frame_starts);
	seq_printf(s, "frame_dones    %u\n", decon->frame_dones);
	seq_printf(s, "timeouts       %u (Bildende blieb aus: %u)\n", decon->timeouts,
		   decon->done_timeouts);
	/* 5e.1 Schritt 6 */
	seq_printf(s, "Flip-Ereignis  beim %s (flip_bei_start %d); geschickt beim Bildstart %u, Bildende %u, vom Wächter %u, sonst %u\n",
		   READ_ONCE(decon->flip_start) ? "Bildstart" : "Bildende",
		   READ_ONCE(gs101_flip_bei_start), decon->flips[GS101_FLIP_START],
		   decon->flips[GS101_FLIP_DONE], decon->flips[GS101_FLIP_WD],
		   decon->flips[GS101_FLIP_OTHER]);
	seq_printf(s, "Commits bei laufendem Bild %u\n", decon->overlaps);
	seq_printf(s, "EXTRA-IRQs     %u (zuletzt 0x%08x; Konflikte %u, Zeitüberschreitungen %u)\n",
		   READ_ONCE(decon->extra_irqs), READ_ONCE(decon->last_extra),
		   READ_ONCE(decon->conflicts), READ_ONCE(decon->extra_timeouts));
	seq_printf(s, "frame_active   %d\n", READ_ONCE(decon->frame_active));
	/* 5e.1 step 1: frame rate and measurements, without register access */
	if (decon->crtc.dev)
		gs101_dsim_rate_show(decon->crtc.dev, s);
	gs101_decon_stat_show(s, decon, "Bildabstand   ", decon->gaps, &decon->n_gaps, true);
	gs101_decon_stat_show(s, decon, "Bilddauer     ", decon->durs, &decon->n_durs, false);
	gs101_decon_stat_show(s, decon, "Commit→Bildstart", decon->waits, &decon->n_waits,
			      false);
	if (!gs101_pd_active(&decon->pd)) {
		seq_puts(s, "# Domäne aus: Register nicht gelesen\n");
		return 0;
	}
	seq_printf(s, "FRAME_COUNT    %u\n", readl(decon->main + DECON_FRAME_COUNT));
	seq_printf(s, "GLOBAL_CON     0x%08x\n", readl(decon->main + DECON_GLOBAL_CON));
	seq_printf(s, "TRIG_CON       0x%08x\n", readl(decon->main + DECON_TRIG_CON));
	seq_printf(s, "SHD_REG_UP_REQ 0x%08x\n", readl(decon->main + DECON_SHD_REG_UP_REQ));
	seq_printf(s, "INT_EN         0x%08x\n", readl(decon->main + DECON_INT_EN));
	seq_printf(s, "INT_PEND       0x%08x\n", readl(decon->main + DECON_INT_PEND));
	seq_printf(s, "INT_PEND_EXTRA 0x%08x\n", readl(decon->main + DECON_INT_PEND_EXTRA));
	gs101_pd_idle(&decon->pd);
	return 0;
}

/* Phase 5f: the programmed window plan; software state only, no register access */
static int gs101_decon_plan_show(struct seq_file *s, void *data)
{
	struct gs101_decon *decon = dev_get_drvdata(s->private);
	struct gs101_plan p = decon->plan;
	unsigned int i;

	seq_printf(s, "video_ebene    %d\n", READ_ONCE(gs101_video_ebene));
	seq_printf(s, "Fenster geschrieben %u×\n", decon->plan_writes);
	seq_printf(s, "Bilder ohne Video   %u (Kanal nicht eingerichtet)\n", decon->vg_dropped);
	for (i = 0; i < ARRAY_SIZE(p.win); i++) {
		const struct gs101_win *w = &p.win[i];

		if (!w->on) {
			seq_printf(s, "Fenster %d      aus\n", GS101_PLAN_WIN(i));
			continue;
		}
		seq_printf(s, "Fenster %d      Kanal L%u, %u,%u bis %u,%u, FUNC 0x%08x 0x%08x\n",
			   GS101_PLAN_WIN(i), w->ch, w->start & 0xffff, w->start >> 16,
			   w->end & 0xffff, w->end >> 16, w->func0, w->func1);
	}
	for (i = 0; i < ARRAY_SIZE(p.plane_ch); i++) {
		if (p.plane_ch[i] < 0)
			seq_printf(s, "Ebene %u        aus\n", i);
		else
			seq_printf(s, "Ebene %u        Kanal L%d\n", i, p.plane_ch[i]);
	}
	seq_printf(s, "Bedarf         DISP %u kHz (Stufe %u), MIF %u kHz (Stufe %u), INT %u kHz\n",
		   decon->need.disp_khz, decon->need.disp_level, decon->need.mif_khz,
		   decon->need.mif_level, decon->need.int_khz);
	gs101_qos_show(s);
	return 0;
}

/*
 * Tests of phase 5f without a second DMA. Both files only leave a request, the
 * next frame carries it out (gs101_decon_atomic_flush) - there the DECON is
 * powered, and no register is touched from here.
 */
static ssize_t gs101_win_test_write(struct file *file, const char __user *ubuf,
				    size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct gs101_decon *decon = s->private;
	struct gs101_win_test t;
	char buf[64];
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	ret = gs101_win_test_parse(buf, &t);
	if (ret)
		return ret;
	guard(spinlock_irqsave)(&decon->reg_lock);
	decon->win_test = t;
	return len;
}

static int gs101_win_test_show(struct seq_file *s, void *data)
{
	static const char * const name[] = { "off", "user", "below", "above" };
	struct gs101_decon *decon = s->private;
	struct gs101_win_test t;

	scoped_guard(spinlock_irqsave, &decon->reg_lock)
		t = decon->win_test;
	seq_puts(s, "# off | user | below X Y B H RRGGBB | above X Y B H RRGGBB; wirkt mit dem nächsten Bild\n");
	seq_puts(s, name[t.mode]);
	if (t.mode >= GS101_WIN_TEST_BELOW)
		seq_printf(s, " %u %u %u %u %06x", t.x, t.y, t.w, t.h, t.rgb);
	seq_putc(s, '\n');
	return 0;
}

static int gs101_win_test_open(struct inode *inode, struct file *file)
{
	return single_open(file, gs101_win_test_show, inode->i_private);
}

static const struct file_operations gs101_win_test_fops = {
	.owner = THIS_MODULE,
	.open = gs101_win_test_open,
	.read = seq_read,
	.write = gs101_win_test_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static ssize_t gs101_crc_write(struct file *file, const char __user *ubuf,
			       size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct gs101_decon *decon = s->private;
	unsigned int mode;
	int ret;

	ret = kstrtouint_from_user(ubuf, len, 0, &mode);
	if (ret)
		return ret;
	if (mode >= GS101_CRC_MODES)
		return -EINVAL;
	guard(spinlock_irqsave)(&decon->reg_lock);
	decon->crc.want = mode;
	decon->crc.n = 0;
	return len;
}

static int gs101_crc_show(struct seq_file *s, void *data)
{
	struct gs101_decon *decon = s->private;
	struct gs101_crc *crc;
	unsigned int i;

	crc = kmalloc_obj(*crc);
	if (!crc)
		return -ENOMEM;
	scoped_guard(spinlock_irqsave, &decon->reg_lock)
		memcpy(crc, &decon->crc, sizeof(*crc));
	seq_printf(s, "# Modus %u (0 aus, 1 an, 2 je Bild neu gestartet), %s, %u Bilder; Bild R G B\n",
		   crc->want, crc->running ? "läuft" : "steht", crc->n);
	i = crc->n > GS101_CRC_RING ? crc->n - GS101_CRC_RING : 0;
	for (; i < crc->n; i++)
		seq_printf(s, "%u %08x %08x %08x\n", crc->ring[i % GS101_CRC_RING].frame,
			   crc->ring[i % GS101_CRC_RING].rgb[0],
			   crc->ring[i % GS101_CRC_RING].rgb[1],
			   crc->ring[i % GS101_CRC_RING].rgb[2]);
	kfree(crc);
	return 0;
}

static int gs101_crc_open(struct inode *inode, struct file *file)
{
	return single_open(file, gs101_crc_show, inode->i_private);
}

static const struct file_operations gs101_crc_fops = {
	.owner = THIS_MODULE,
	.open = gs101_crc_open,
	.read = seq_read,
	.write = gs101_crc_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void gs101_decon_remove_files(void *data)
{
	struct gs101_decon *decon = data;

	debugfs_remove(decon->crc_file);
	debugfs_remove(decon->win_test_file);
}

/* Regions like scripts/dpu-regdump.py, plus CLOCK_CON (reset measurement 5c) */
static const struct gs101_reg_range gs101_decon_main_ranges[] = {
	{ 0x0000, 0x0350 }, { 0x0800, 0x0B50 },
	{ DECON_CLOCK_CON, DECON_CLOCK_CON + 4 },
};
static const struct gs101_reg_range gs101_decon_win_ranges[] = {
	{ 0x0000, 0x0024 }, { 0x1000, 0x1024 }, { 0x2000, 0x2024 },
	{ 0x3000, 0x3024 }, { 0x4000, 0x4024 }, { 0x5000, 0x5024 },
};
static const struct gs101_reg_range gs101_decon_wincon_ranges[] = {
	{ 0x0000, 0x0010 }, { 0x1000, 0x1010 }, { 0x2000, 0x2010 },
	{ 0x3000, 0x3010 }, { 0x4000, 0x4010 }, { 0x5000, 0x5010 },
};
static const struct gs101_reg_range gs101_decon_sub_ranges[] = {
	{ 0x0000, 0x00A0 }, { 0x1000, 0x10A0 }, { 0x8000, 0x8040 }, { 0x9000, 0x9040 },
};

/* alle DECON-Register im Format der Dumps (Spec 5c 4.7) */
static int gs101_decon_regs_show(struct seq_file *s, void *data)
{
	struct gs101_decon *decon = dev_get_drvdata(s->private);

	if (!gs101_pd_active(&decon->pd)) {
		seq_puts(s, "# Domäne aus: nicht gelesen\n");
		return 0;
	}
	gs101_dump_ranges(s, "DECON0", decon->main, decon->main_phys,
			  gs101_decon_main_ranges, ARRAY_SIZE(gs101_decon_main_ranges));
	gs101_dump_ranges(s, "DECON_WIN", decon->win, decon->win_phys,
			  gs101_decon_win_ranges, ARRAY_SIZE(gs101_decon_win_ranges));
	gs101_dump_ranges(s, "DECON0_WINCON", decon->wincon, decon->wincon_phys,
			  gs101_decon_wincon_ranges, ARRAY_SIZE(gs101_decon_wincon_ranges));
	gs101_dump_ranges(s, "DECON_SUB", decon->sub, decon->sub_phys,
			  gs101_decon_sub_ranges, ARRAY_SIZE(gs101_decon_sub_ranges));
	gs101_pd_idle(&decon->pd);
	return 0;
}

static void gs101_decon_trigger_locked(struct gs101_decon *decon, bool unmask)
{
	u32 v;

	lockdep_assert_held(&decon->reg_lock);
	v = readl(decon->main + DECON_TRIG_CON);
	writel(gs101_trig_con(v, unmask), decon->main + DECON_TRIG_CON);
}

static void gs101_decon_set_trigger(struct gs101_decon *decon, bool unmask)
{
	unsigned long flags;

	spin_lock_irqsave(&decon->reg_lock, flags);
	gs101_decon_trigger_locked(decon, unmask);
	spin_unlock_irqrestore(&decon->reg_lock, flags);
}

static int gs101_decon_run(struct gs101_decon *decon, const struct gs101_seq_buf *b,
			   const char *what)
{
	return gs101_seq_run(&decon->seq, b->ops, b->n, what, false);
}

/*
 * Send the pending flip event (IRQ, watchdog, disable); like
 * Android's decon_send_vblank_event_locked under the DECON lock. A
 * late frame start then no longer belongs to any commit.
 */
static bool gs101_decon_finish_locked(struct gs101_decon *decon, enum gs101_flip_src src)
{
	struct drm_device *drm = decon->crtc.dev;
	bool sent = false;

	lockdep_assert_held(&decon->reg_lock);
	decon->armed = false;
	if (!drm)
		return false;
	spin_lock(&drm->event_lock);
	if (decon->event) {
		drm_crtc_send_vblank_event(&decon->crtc, decon->event);
		decon->event = NULL;
		decon->flips[src]++;
		sent = true;
	}
	spin_unlock(&drm->event_lock);
	return sent;
}

static bool gs101_decon_finish(struct gs101_decon *decon, enum gs101_flip_src src)
{
	unsigned long flags;
	bool sent;

	spin_lock_irqsave(&decon->reg_lock, flags);
	sent = gs101_decon_finish_locked(decon, src);
	spin_unlock_irqrestore(&decon->reg_lock, flags);
	return sent;
}

/*
 * Take over the event of the current commit (Android's
 * decon_arm_event_locked): if, unexpectedly, one is still pending, it goes
 * out now.
 */
static void gs101_decon_take_event_locked(struct gs101_decon *decon)
{
	struct drm_crtc *crtc = &decon->crtc;

	lockdep_assert_held(&decon->reg_lock);
	spin_lock(&crtc->dev->event_lock);
	if (crtc->state->event) {
		if (WARN_ON(decon->event)) {
			drm_crtc_send_vblank_event(crtc, decon->event);
			decon->flips[GS101_FLIP_OTHER]++;
		}
		decon->event = crtc->state->event;
		crtc->state->event = NULL;
	}
	spin_unlock(&crtc->dev->event_lock);
}

static void gs101_decon_watchdog(struct work_struct *work)
{
	struct gs101_decon *decon = container_of(to_delayed_work(work),
						 struct gs101_decon, watchdog);

	if (gs101_watchdog_action(READ_ONCE(decon->frame_active),
				  decon->wd_retries) == GS101_WD_RETRY) {
		decon->wd_retries++;
		mod_delayed_work(system_percpu_wq, &decon->watchdog,
				 msecs_to_jiffies(GS101_FRAME_TIMEOUT_MS));
		return;
	}

	/*
	 * If the event is still pending, with flip_bei_start no frame start came
	 * (Android: "framestart timeout" in decon_wait_for_flip_done, which also
	 * forces the event and masks the trigger), otherwise no
	 * frame done. If it is already out and the frame is still running, only the
	 * frame done is missing (Android: "wait for frame done timed out" on disable).
	 */
	gs101_decon_set_trigger(decon, false);
	if (gs101_decon_finish(decon, GS101_FLIP_WD)) {
		decon->timeouts++;
		dev_warn_ratelimited(decon->dev,
			"kein %s nach %u ms (TRIG_CON 0x%08x INT_PEND 0x%08x Bildzähler %u)\n",
			READ_ONCE(decon->flip_start) && !READ_ONCE(decon->frame_active) ?
			"Bildstart" : "Bildende",
			(decon->wd_retries + 1) * GS101_FRAME_TIMEOUT_MS,
			readl(decon->main + DECON_TRIG_CON),
			readl(decon->main + DECON_INT_PEND),
			readl(decon->main + DECON_FRAME_COUNT));
	} else if (READ_ONCE(decon->frame_active)) {
		decon->done_timeouts++;
		dev_warn_ratelimited(decon->dev,
			"Bild läuft nach %u ms noch, kein Bildende (INT_PEND 0x%08x Bildzähler %u)\n",
			(decon->wd_retries + 1) * GS101_FRAME_TIMEOUT_MS,
			readl(decon->main + DECON_INT_PEND),
			readl(decon->main + DECON_FRAME_COUNT));
	}
}

/* decon_reg_get_crc_data(); at frame done the domain is on */
static void gs101_decon_crc_read_locked(struct gs101_decon *decon)
{
	void __iomem *dsimif = decon->sub + DSIMIF_OFFSET(0);
	struct gs101_crc *crc = &decon->crc;
	unsigned int i = crc->n % GS101_CRC_RING;

	lockdep_assert_held(&decon->reg_lock);
	crc->ring[i].frame = decon->frame_dones;
	crc->ring[i].rgb[0] = readl(dsimif + DSIMIF_CRC_DATA_R);
	crc->ring[i].rgb[1] = readl(dsimif + DSIMIF_CRC_DATA_G);
	crc->ring[i].rgb[2] = readl(dsimif + DSIMIF_CRC_DATA_B);
	crc->n++;
}

/*
 * decon_reg_set_start_crc() before the start of a frame, DECON powered and set
 * up. Without a request in debugfs no register is touched.
 */
static void gs101_decon_crc_arm(struct gs101_decon *decon)
{
	void __iomem *con = decon->sub + DSIMIF_OFFSET(0) + DSIMIF_CRC_CON;
	struct gs101_crc *crc = &decon->crc;
	unsigned long flags;

	spin_lock_irqsave(&decon->reg_lock, flags);
	if (crc->running && crc->want != GS101_CRC_ON) {
		writel(0, con);
		crc->running = false;
	}
	if (!crc->running && crc->want != GS101_CRC_OFF) {
		writel(DSIMIF_CRC_START, con);
		crc->running = true;
	}
	spin_unlock_irqrestore(&decon->reg_lock, flags);
}

static void gs101_decon_crc_stop(struct gs101_decon *decon)
{
	guard(spinlock_irqsave)(&decon->reg_lock);
	writel(0, decon->sub + DSIMIF_OFFSET(0) + DSIMIF_CRC_CON);
	decon->crc.running = false;
}

static irqreturn_t gs101_decon_irq(int irq, void *data)
{
	struct gs101_decon *decon = data;
	bool start, done, own = false;
	u32 pend, extra;

	/*
	 * 5e.1 step 6: read and clear INT_PEND, trigger and flip event
	 * in one piece against the commit (Android's decon->slock): under the same
	 * lock the flush clears an old frame start before it arms the
	 * event - a frame start that arrives here with an armed commit
	 * has taken over its shadow registers.
	 */
	spin_lock(&decon->reg_lock);
	pend = readl(decon->main + DECON_INT_PEND);
	extra = readl(decon->main + DECON_INT_PEND_EXTRA);
	if (!pend && !extra) {
		spin_unlock(&decon->reg_lock);
		return IRQ_NONE;
	}
	writel(pend, decon->main + DECON_INT_PEND);
	writel(extra, decon->main + DECON_INT_PEND_EXTRA);
	start = pend & INT_PEND_FRAME_START;
	done = pend & INT_PEND_FRAME_DONE;

	if (start) {
		/*
		 * Single frame: mask again immediately. Android masks after
		 * flip_done in the commit path (decon_wait_for_flip_done), i.e.
		 * likewise right after the frame start.
		 */
		gs101_decon_trigger_locked(decon, false);
		WRITE_ONCE(decon->frame_active, true);
		decon->frame_starts++;
		own = decon->armed;
		gs101_decon_note_start(decon, own ? &decon->armed_at : NULL);
		if (own) {
			decon->armed = false;
			decon->started = true;
		}
	}
	if (done) {
		decon->frame_dones++;
		gs101_decon_note_done(decon);
		if (decon->crc.running)
			gs101_decon_crc_read_locked(decon);
		WRITE_ONCE(decon->frame_active, false);
	}
	if (gs101_flip_now(decon->flip_start, start && own, done, decon->started))
		gs101_decon_finish_locked(decon, decon->flip_start ? GS101_FLIP_START :
					  GS101_FLIP_DONE);
	/*
	 * With the flip at frame start the next commit may already have
	 * triggered while this frame was still running: then the watchdog belongs to it.
	 */
	if (done && gs101_done_stops_watchdog(decon->event))
		cancel_delayed_work(&decon->watchdog);
	spin_unlock(&decon->reg_lock);

	if (extra) {
		WRITE_ONCE(decon->extra_irqs, decon->extra_irqs + 1);
		WRITE_ONCE(decon->last_extra, extra);
		if (extra & INT_EXTRA_RESOURCE_CONFLICT)
			WRITE_ONCE(decon->conflicts, decon->conflicts + 1);
		if (extra & INT_EXTRA_TIME_OUT)
			WRITE_ONCE(decon->extra_timeouts, decon->extra_timeouts + 1);
		dev_warn_ratelimited(decon->dev, "DECON-Fehler INT_PEND_EXTRA 0x%08x\n",
				     extra);
	}
	return IRQ_HANDLED;
}

static enum drm_mode_status gs101_decon_mode_valid(struct drm_crtc *crtc,
						   const struct drm_display_mode *mode)
{
	if (mode->hdisplay != GS101_MODE_W || mode->vdisplay != GS101_MODE_H)
		return MODE_BAD;
	/*
	 * 5e.1 step 3: like Android only 60 and 90 Hz; with the kill switch
	 * gs101_drm.nur_60hz the 90 Hz mode already drops out of the connector's
	 * list (drm_mode_validate_pipeline) and out of every modeset.
	 */
	if (!gs101_mode_rate_ok(drm_mode_vrefresh(mode), READ_ONCE(gs101_nur_60hz)))
		return MODE_VSYNC;
	return MODE_OK;
}

static int gs101_decon_atomic_check(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_crtc_state *old = drm_atomic_get_old_crtc_state(state, crtc);
	struct gs101_decon *decon = to_decon(crtc);
	const char *why;
	int ret = 0;

	/*
	 * Phase 5f: windows and channels of all planes. Without a visible plane
	 * the DECON would read a possibly already freed buffer: rejected.
	 */
	if (cs->active) {
		struct gs101_crtc_state *gs = to_gs101_crtc_state(cs);

		ret = gs101_planes_plan(cs, &gs->plan, &gs->need, &why) ?:
		      gs101_qos_check(&gs->need, gs->plan.channels & BIT(GS101_CH_VG),
				      &to_gs101_crtc_state(old)->req, &gs->req, &why);
		if (ret)
			drm_dbg_kms(crtc->dev, "Commit abgelehnt: %s\n", why);
	}
	/*
	 * 5e.1 step 3, like Android's decon_check_modeset: if old and new mode
	 * differ only in the clock (60 <-> 90 Hz) and the display is running
	 * (also in self refresh), it is not a modeset - mode_changed is dropped,
	 * the outputs are not switched off and on. The flush switches the frame
	 * rate before the frame (gs101_dsim_flush_begin, Android's
	 * decon_seamless_mode_set). From self refresh active_changed remains:
	 * first the exit runs, then the switch.
	 *
	 * The kill switch seamless=0 only works with the DECON running. From
	 * self refresh the DRM core knows no disable branch
	 * (crtc_needs_disable, the panel bridge skips its enable):
	 * with mode_changed only the exit would run there - without panel reset and
	 * with the warning from gs101_decon_atomic_enable -, the flush would switch
	 * the frame rate anyway. Therefore always seamless there; whoever wants to
	 * force the full modeset switches hibernation off for that.
	 */
	if (gs101_mode_seamless(READ_ONCE(gs101_seamless) || old->self_refresh_active,
				cs->mode_changed, cs->connectors_changed,
				drm_atomic_crtc_effectively_active(old), cs->active,
				drm_mode_equal_no_clocks(&old->mode, &cs->mode)))
		cs->mode_changed = false;
	/*
	 * Hibernation like Android's decon_atomic_check: on every check with an
	 * active CRTC push the timer behind the commit (block and
	 * unblock), also for test commits
	 */
	if (cs->active) {
		gs101_hiber_block(&decon->hiber);
		gs101_hiber_unblock_enter(&decon->hiber);
	}
	return ret;
}

/* reset DECON + DSC; state afterwards "off" or "error" */
static int gs101_decon_reset(struct gs101_decon *decon)
{
	int ret = gs101_decon_run(decon, &decon->reset_seq, "DECON-Reset");

	decon->resets++;
	WRITE_ONCE(decon->state, ret ? GS101_DECON_ERROR : GS101_DECON_OFF);
	return ret;
}

static void gs101_decon_log(struct gs101_decon *decon, const char *what, int ret)
{
	dev_info(decon->dev,
		 "%s (%d): Zustand %s, GLOBAL_CON 0x%08x TRIG_CON 0x%08x DATA_PATH 0x%08x WINCON5 0x%08x DSC0 CONTROL_1 0x%08x\n",
		 what, ret, gs101_decon_state_name[decon->state],
		 readl(decon->main + DECON_GLOBAL_CON),
		 readl(decon->main + DECON_TRIG_CON),
		 readl(decon->main + DECON_DATA_PATH_CON_0),
		 readl(decon->wincon + DECON_WIN_OFFSET(GS101_BOOT_WIN) + WINCON_CON_WIN),
		 readl(decon->sub + DSC_OFFSET(0) + DSC_CONTROL_1));
}

/*
 * 5e.3 step 3: SysMMU page fault, like Android's
 * dpu_sysmmu_fault_handler (exynos_drm_decon.c): only record and print the
 * state of DECON and plane, return 0 - what happens next is decided by
 * the SysMMU driver (Android: panic-action; in the port clear the interrupt
 * and carry on, panic with samsung_iommu.fehler_panik=1). Runs
 * in the IRQ thread of the SysMMU. Deviation: Android prints all
 * registers every time (decon_dump_all), here ratelimited - in stall mode a
 * missing mapping causes fault after fault. Like Android nothing while the
 * DECON is not running (decon_is_effectively_active); counted anyway.
 *
 * Registered at bind time; without a SysMMU at the DECON (up to step 3, or
 * SysMMU node "disabled") there is nothing to register. It can only fire
 * with a translation domain (samsung_iommu.durchlass=0, step 5).
 */
static int gs101_decon_iommu_fault(struct device *dev, unsigned long iova,
				   int flags, void *token)
{
	struct gs101_decon *decon = token;
	enum gs101_decon_state st = READ_ONCE(decon->state);

	WRITE_ONCE(decon->iommu_faults, decon->iommu_faults + 1);
	WRITE_ONCE(decon->iommu_fault_iova, iova);
	if (!__ratelimit(&decon->iommu_rs))
		return 0;

	dev_err(decon->dev, "SysMMU-Seitenfehler %u bei 0x%lx (%s), DECON %s\n",
		decon->iommu_faults, iova,
		flags & IOMMU_FAULT_WRITE ? "Schreiben" : "Lesen",
		gs101_decon_state_name[st]);
	if (st != GS101_DECON_ADOPTED && st != GS101_DECON_ON)
		return 0;
	if (gs101_pd_active(&decon->pd)) {
		gs101_decon_log(decon, "SysMMU-Seitenfehler", 0);
		gs101_pd_idle(&decon->pd);
	}
	gs101_dpp_fault_dump(decon->dpp, iova);
	return 0;
}

static void gs101_decon_iommu_init(struct gs101_decon *decon)
{
	int ret;

	ret = samsung_iommu_register_fault_handler(decon->dev, gs101_decon_iommu_fault,
						   decon);
	decon->iommu_handler = !ret;
	/* -ENODEV: the DECON is not attached to any SysMMU */
	if (ret && ret != -ENODEV)
		dev_warn(decon->dev, "Fehler-Handler der SysMMU nicht angemeldet: %d\n", ret);
	dev_info(decon->dev, "DMA-Gerät der Anzeige, SysMMU: %s\n",
		 gs101_decon_iommu_mode(decon));
}

/*
 * Phase 5d.2: genpd reports "DPU is about to power on" (PRE_ON). The parent
 * DISP is already on then and its access rights are established (EL3).
 * If the power-off cleared CMU_DISP, write it back here - like Android before
 * powering on the DPU (pmucal disp_save). Does not abort the power-on.
 */
static int gs101_decon_pd_notify(struct notifier_block *nb, unsigned long action,
				 void *data)
{
	struct gs101_decon *decon = container_of(nb, struct gs101_decon, pd_nb);
	int ret;

	if (action != GENPD_NOTIFY_PRE_ON)
		return NOTIFY_OK;
	if (!gs101_disp_needs_restore(readl(decon->cmu_disp + CMU_DISP_PLL_CON0_BUS_USER),
				      readl(decon->cmu_disp + CMU_DISP_CONTROLLER_OPTION)))
		return NOTIFY_OK;
	ret = gs101_seq_run(&decon->pdseq, decon->disp_restore_seq.ops,
			    decon->disp_restore_seq.n, "CMU_DISP zurückschreiben", false);
	decon->disp_restores++;
	if (ret)
		decon->disp_restore_errors++;
	if (decon->disp_restores == 1 || ret)
		dev_info(decon->dev, "CMU_DISP zurückgeschrieben (%d): BUS_USER 0x%08x OPTION 0x%08x\n",
			 ret, readl(decon->cmu_disp + CMU_DISP_PLL_CON0_BUS_USER),
			 readl(decon->cmu_disp + CMU_DISP_CONTROLLER_OPTION));
	return NOTIFY_OK;
}

/* devm: unregister the notifier before @decon is freed (probe error) */
static void gs101_decon_pd_nb_remove(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

/*
 * Phase 5d.2: release the domains when the DECON is stopped and reset.
 * Disable the IRQs first: with the domain unpowered the handler must not
 * read any register.
 */
static void gs101_decon_power_off(struct gs101_decon *decon)
{
	unsigned int i;

	if (!decon->pd.held || READ_ONCE(gs101_pd_keep) ||
	    !gs101_decon_may_power_off(decon->state))
		return;
	for (i = 0; i < ARRAY_SIZE(decon->irqs); i++)
		disable_irq(decon->irqs[i]);
	decon->irqs_off = true;
	gs101_pd_off(&decon->pd);
}

/* Output FIFO as on Android instead of as the bootloader left it (phase 5f step 6) */
static void gs101_decon_fifo_setup(struct gs101_decon *decon)
{
	struct gs101_seq_op ops[GS101_DECON_FIFO_OPS];
	unsigned int set = READ_ONCE(gs101_decon_fifo);
	int n;

	if (!set)
		return;
	n = gs101_decon_fifo_seq(set, ops, ARRAY_SIZE(ops));
	if (!WARN_ON_ONCE(n < 0))
		gs101_seq_run(&decon->seq, ops, n, "DECON-FIFO", false);
}

static int gs101_decon_power_on(struct gs101_decon *decon)
{
	unsigned int i;
	int ret = gs101_pd_on(&decon->pd);

	if (ret)
		return ret;
	if (decon->irqs_off) {
		for (i = 0; i < ARRAY_SIZE(decon->irqs); i++)
			enable_irq(decon->irqs[i]);
		decon->irqs_off = false;
	}
	return 0;
}

/*
 * CRTC on: before panel prepare and DSIM init. Adopted or not
 * stopped → only IRQs on (like 5b); otherwise own init after decon_reg_init.
 * After a failed stop, stop again first: only a stopped DECON is
 * reset (CAL, review 5c). Starting happens only in the
 * commit, once the plane is set up (spec 5c 4.4).
 */
/* Set up after gs101_decon_enable_act(); domain held, trigger masked */
static void gs101_decon_einrichten(struct gs101_decon *decon,
				   enum gs101_decon_enable_act act)
{
	int ret = 0;

	if (act == GS101_DECON_ACT_STOP_RESET_INIT) {
		decon->inst_stops++;
		ret = gs101_decon_run(decon, &decon->inst_seq, "DECON-Stopp sofort");
		if (ret) {
			/* still not stopped: no reset, no init, no start (stays off-without-reset) */
			gs101_decon_log(decon, "Einschalten ohne Init", ret);
			return;
		}
	}
	if (act == GS101_DECON_ACT_STOP_RESET_INIT || act == GS101_DECON_ACT_RESET_INIT)
		ret = gs101_decon_reset(decon);
	if (act != GS101_DECON_ACT_KEEP) {
		if (!ret)
			ret = gs101_decon_run(decon, &decon->init_seq, "DECON-Init");
		decon->inits++;
		if (ret)
			decon->init_errors++;
		WRITE_ONCE(decon->state, ret ? GS101_DECON_ERROR : GS101_DECON_ON);
		gs101_plan_default(&decon->plan);	/* the init sequence wrote it */
		/* the DSIMIF can survive the reset (5c): the next frame starts the CRC again */
		if (READ_ONCE(decon->crc.running))
			gs101_decon_crc_stop(decon);
		if (!ret)
			gs101_decon_fifo_setup(decon);
		if (decon->inits == 1 || ret)
			gs101_decon_log(decon, "eigene Init", ret);
	}
	/* no IRQs in state error: it will not be started anyway */
	if (decon->state == GS101_DECON_ADOPTED || decon->state == GS101_DECON_ON)
		gs101_decon_run(decon, &decon->irq_seq, "DECON-IRQ");
}

static void gs101_decon_atomic_enable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct gs101_decon *decon = to_decon(crtc);
	int ret;

	/*
	 * Hibernation (step 4): exit like Android's decon_exit_hibernation
	 * - domains and clocks on, full init (decon_reg_init including DSC), IRQs.
	 * Android warns if the old state was not self refresh or if
	 * mode/connector change.
	 */
	if (decon->state == GS101_DECON_HIBERNATION) {
		struct drm_crtc_state *old = drm_atomic_get_old_crtc_state(state, crtc);

		WARN_ON_ONCE(!old->self_refresh_active || crtc->state->mode_changed ||
			     crtc->state->connectors_changed);
	}

	/* Phase 5d.2: domains and clocks first, then the first register access */
	ret = gs101_decon_power_on(decon);
	if (ret) {
		WRITE_ONCE(decon->state, GS101_DECON_ERROR);
		return;
	}
	gs101_decon_set_trigger(decon, false);
	gs101_decon_einrichten(decon, gs101_decon_enable_act(decon->state));
}

/*
 * CRTC off: after DSIM stop and panel unprepare. Stop like
 * decon_reg_stop (per frame, otherwise instantly), then reset DECON + DSC,
 * finally the channels (DPP reset, gs101_dpp.c) - but only if the DECON
 * is stopped: otherwise the DMA may still be reading (spec 5c 4.3, review 5c).
 *
 * Hibernation (step 4) like Android's decon_disable: with
 * self_refresh_active in the new state the same stop, then state
 * "hibernation" and drop the reference (decon_enter_hibernation). Deviation
 * (plan 2.3): Android stops there without reset (reset only after a
 * timeout) and resets the DPP without reset; the port takes the
 * proven display-off path with reset of DECON, DSC and DPP - without effect
 * anyway with the domain off, and the test stage pd_keep=1
 * needs no second path. Display off from hibernation only sets
 * the state (Android likewise): the DECON is already stopped and has dropped
 * its reference.
 */
static void gs101_decon_atomic_disable(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);
	struct gs101_decon *decon = to_decon(crtc);
	enum gs101_decon_disable_act act;
	enum gs101_decon_state st;
	int pf, inst = 0, rst = -ECANCELED;
	unsigned int i;

	act = gs101_decon_disable_act(decon->state, new && new->self_refresh_active);
	if (act == GS101_DECON_DIS_NONE) {
		WARN_ONCE(1, "gs101-decon: schon in der Hibernation\n");
		return;
	}
	if (act == GS101_DECON_DIS_HIBER_OFF) {
		/* no register access: watchdog and IRQs have been off since the entry */
		cancel_delayed_work_sync(&decon->watchdog);
		gs101_decon_finish(decon, GS101_FLIP_OTHER);
		WRITE_ONCE(decon->frame_active, false);
		WRITE_ONCE(decon->state, GS101_DECON_OFF);
		/* if pd_keep held the reference at entry, catch up now */
		gs101_decon_power_off(decon);
		return;
	}

	/*
	 * Phase 5d.2, review: if powering on the domain failed, the DECON
	 * holds no reference - the domain may be off. Then only complete the
	 * event; the state stays error, the next power-on tries
	 * again (reset + init).
	 */
	if (!decon->pd.held) {
		cancel_delayed_work_sync(&decon->watchdog);
		gs101_decon_finish(decon, GS101_FLIP_OTHER);
		WRITE_ONCE(decon->frame_active, false);
		return;
	}
	gs101_decon_set_trigger(decon, false);
	writel(readl(decon->main + DECON_INT_EN) & ~INT_EN_MASTER,
	       decon->main + DECON_INT_EN);
	/* a frame start already accepted must not set frame_active after this */
	for (i = 0; i < ARRAY_SIZE(decon->irqs); i++)
		synchronize_irq(decon->irqs[i]);
	cancel_delayed_work_sync(&decon->watchdog);
	gs101_decon_finish(decon, GS101_FLIP_OTHER);
	/* the last frame is done or discarded; nothing is running any more (ledger 5a) */
	WRITE_ONCE(decon->frame_active, false);
	if (gs101_decon_keep)
		return;

	pf = gs101_decon_run(decon, &decon->stop_seq, "DECON-Stopp");
	if (pf) {
		decon->inst_stops++;
		inst = gs101_decon_run(decon, &decon->inst_seq, "DECON-Stopp sofort");
	}
	if (!pf || !inst) {
		rst = gs101_decon_run(decon, &decon->reset_seq, "DECON-Reset");
		decon->resets++;
	}
	decon->stops++;
	st = gs101_decon_stop_state(pf, inst, rst);
	if (act == GS101_DECON_DIS_HIBER_ENTER)
		st = gs101_decon_hiber_state(st);
	WRITE_ONCE(decon->state, st);
	if (decon->stops == 1 || (st != GS101_DECON_OFF && st != GS101_DECON_HIBERNATION))
		gs101_decon_log(decon, "Stopp", pf ?: inst ?: rst);

	if (gs101_decon_may_reset_dpp(decon->state))
		gs101_dpp_stop(decon->dpp);
	/* Phase 5d.2: last, after DPP and DSIM - the last device switches off */
	gs101_decon_power_off(decon);
}

/*
 * Before the DSIM stop (gs101_dsim.c, encoder disable): trigger no new frame
 * and let a running one finish. The CRTC itself is only switched off
 * after the encoder (drm_atomic_helper_commit_modeset_disables).
 */
void gs101_decon_quiesce(struct drm_crtc *crtc)
{
	struct gs101_decon *decon = to_decon(crtc);
	bool active;

	/*
	 * Domain never powered on (power-on failed): no register access
	 * (review 5d.2). Hibernation: already stopped (display off from
	 * hibernation), with pd_keep=1 also while holding the reference.
	 */
	if (!decon->pd.held || decon->state == GS101_DECON_HIBERNATION)
		return;
	gs101_decon_set_trigger(decon, false);
	if (read_poll_timeout(READ_ONCE, active, !active, 1000,
			      GS101_FRAME_TIMEOUT_MS * 1000, false,
			      decon->frame_active))
		dev_warn(decon->dev, "Abschalten: Bild läuft nach %u ms noch (Bildzähler %u)\n",
			 GS101_FRAME_TIMEOUT_MS, readl(decon->main + DECON_FRAME_COUNT));
}

unsigned int gs101_decon_frames(struct drm_crtc *crtc)
{
	return READ_ONCE(to_decon(crtc)->frame_dones);
}

struct device *gs101_decon_device(struct drm_crtc *crtc)
{
	return to_decon(crtc)->dev;
}

/* Clock requests of a CRTC state for the commit tail (gs101_qos.c); none when off */
struct gs101_qos_req gs101_decon_qos(struct drm_crtc_state *cs)
{
	return cs->active ? to_gs101_crtc_state(cs)->req : (struct gs101_qos_req){ };
}

struct gs101_hiber *gs101_decon_hiber(struct drm_crtc *crtc)
{
	return &to_decon(crtc)->hiber;
}

/*
 * Phase 5f: windows of the commit, shadow registers like those of the channels -
 * both take effect with the shadow update of the start sequence. No frame can
 * start in between: the previous commit has had its frame start (flip_done),
 * and since then the trigger is masked. Written only on change, with the
 * surface alone that is never the case (gs101_plan_default).
 */
static void gs101_decon_write_plan(struct gs101_decon *decon, const struct gs101_plan *plan)
{
	struct gs101_seq_op ops[GS101_PLAN_OPS];
	int n;

	if (!gs101_plan_same_windows(plan, &decon->plan)) {
		n = gs101_plan_seq(plan, ops, ARRAY_SIZE(ops));
		if (WARN_ON_ONCE(n < 0) ||
		    gs101_seq_run(&decon->seq, ops, n, "DECON-Fenster", false))
			return;
		decon->plan_writes++;
	}
	decon->plan = *plan;
}

static void gs101_decon_atomic_flush(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct gs101_plan plan = to_gs101_crtc_state(crtc->state)->plan;
	struct gs101_decon *decon = to_decon(crtc);
	struct gs101_dsim *dsim;
	unsigned long flags;
	bool ready;

	/*
	 * Recovery (r272): if the instant stop during enable failed, there was
	 * usually still half a frame hanging on the stopped DSIM (the CRTC is
	 * enabled before the encoder; r269, ULPS probe: afterwards 63× "no start"
	 * until the next display off). Here in the flush the DSIM is running again -
	 * make up the stop including reset and init once per commit.
	 */
	if (decon->state == GS101_DECON_OFF_NORESET && decon->pd.held) {
		decon->nachgeholt++;
		gs101_decon_einrichten(decon, GS101_DECON_ACT_STOP_RESET_INIT);
		dev_info_ratelimited(decon->dev, "Stopp im Flush nachgeholt: %s\n",
				     gs101_decon_state_name[decon->state]);
	}

	/*
	 * Phase 5f: a video channel that could not be set up only costs the
	 * video, not the frame. The next new picture is rejected if the channel
	 * stays unusable, and the compositor takes the GPU.
	 */
	if ((plan.channels & BIT(GS101_CH_VG)) &&
	    !gs101_dpp_ready(decon->dpp, BIT(GS101_CH_VG)) &&
	    gs101_plan_drop(&plan, GS101_CH_VG)) {
		decon->vg_dropped++;
		dev_warn_ratelimited(decon->dev, "Bild ohne Video: L1 nicht eingerichtet\n");
	}

	/*
	 * After a reset RDMA_BASEADDR_Y8 is 0, a half set-up
	 * DECON transfers something unknown: then do not start
	 */
	ready = gs101_dpp_ready(decon->dpp, plan.channels);
	if (!gs101_decon_may_start(decon->state, ready)) {
		dev_warn_ratelimited(decon->dev, "kein Start (DECON %s, Ebene %s): kein Bild\n",
				     gs101_decon_state_name[decon->state],
				     ready ? "bereit" : "nicht eingerichtet");
		spin_lock_irqsave(&decon->reg_lock, flags);
		gs101_decon_take_event_locked(decon);
		gs101_decon_finish_locked(decon, GS101_FLIP_OTHER);
		spin_unlock_irqrestore(&decon->reg_lock, flags);
		return;
	}
	scoped_guard(spinlock_irqsave, &decon->reg_lock)
		gs101_win_test_apply(&decon->win_test, &plan);
	gs101_decon_write_plan(decon, &plan);
	gs101_dpp_idle(decon->dpp, plan.channels);
	decon->need = to_gs101_crtc_state(crtc->state)->need;
	gs101_decon_crc_arm(decon);
	/*
	 * 5e.1 steps 3 and 5, like Android's decon_atomic_flush →
	 * decon_seamless_mode_set before decon_reg_start: if the frame rate of
	 * panel or DSIM deviates from that of the mode (seamless mode switch, or
	 * the panel has been lowered to 60 Hz while idle), first the panel command,
	 * then the DSIM registers. The frame-rate lock stays held until after the
	 * trigger: switching by hand (debugfs "hz") and the
	 * idle lowering never come between frame rate and frame.
	 */
	dsim = gs101_dsim_flush_begin(crtc, gs101_mode_hz(drm_mode_vrefresh(&crtc->state->mode)));
	/* decon_reg_start(): EN|EN_F, Shadow-Update, RUN_STATUS; im Betrieb ohne Wirkung */
	if (gs101_decon_run(decon, &decon->start_seq, "DECON-Start")) {
		decon->start_errors++;
		dev_warn_ratelimited(decon->dev, "Start: kein RUN_STATUS (GLOBAL_CON 0x%08x)\n",
				     readl(decon->main + DECON_GLOBAL_CON));
	}
	/*
	 * Trigger exactly one frame; if none comes, the watchdog sends the
	 * event. Like Android's decon_atomic_flush under the lock: clear a
	 * still pending frame start (decon_reg_start: "to ensure next
	 * frame start reflects new update"), arm the event, unmask.
	 * The trigger is masked up to here (IRQ frame start or watchdog); if
	 * the previous frame is still running, this one starts with the next TE after it -
	 * the registers above are shadow registers.
	 */
	decon->wd_retries = 0;
	spin_lock_irqsave(&decon->reg_lock, flags);
	writel(INT_PEND_FRAME_START, decon->main + DECON_INT_PEND);
	gs101_decon_take_event_locked(decon);
	decon->flip_start = READ_ONCE(gs101_flip_bei_start);
	decon->armed = true;
	decon->started = false;
	decon->armed_at = ktime_get();
	if (READ_ONCE(decon->frame_active))
		decon->overlaps++;
	gs101_decon_trigger_locked(decon, true);
	spin_unlock_irqrestore(&decon->reg_lock, flags);
	mod_delayed_work(system_percpu_wq, &decon->watchdog,
			 msecs_to_jiffies(GS101_FRAME_TIMEOUT_MS));
	gs101_dsim_flush_end(dsim);
}

static const struct drm_crtc_helper_funcs gs101_decon_helper_funcs = {
	.mode_valid = gs101_decon_mode_valid,
	.atomic_check = gs101_decon_atomic_check,
	.atomic_flush = gs101_decon_atomic_flush,
	.atomic_enable = gs101_decon_atomic_enable,
	.atomic_disable = gs101_decon_atomic_disable,
};

/* The three state functions of drm_atomic_state_helper.c for gs101_crtc_state */
static struct drm_crtc_state *gs101_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct gs101_crtc_state *s;

	if (WARN_ON(!crtc->state))
		return NULL;
	s = kmalloc_obj(*s);
	if (!s)
		return NULL;
	__drm_atomic_helper_crtc_duplicate_state(crtc, &s->base);
	s->plan = to_gs101_crtc_state(crtc->state)->plan;
	s->need = to_gs101_crtc_state(crtc->state)->need;
	s->req = to_gs101_crtc_state(crtc->state)->req;
	return &s->base;
}

static void gs101_crtc_destroy_state(struct drm_crtc *crtc, struct drm_crtc_state *cs)
{
	__drm_atomic_helper_crtc_destroy_state(cs);
	kfree(to_gs101_crtc_state(cs));
}

static void gs101_crtc_reset(struct drm_crtc *crtc)
{
	struct gs101_crtc_state *s = kzalloc_obj(*s);

	if (crtc->state)
		gs101_crtc_destroy_state(crtc, crtc->state);
	if (s)
		gs101_plan_default(&s->plan);
	__drm_atomic_helper_crtc_reset(crtc, s ? &s->base : NULL);
}

static const struct drm_crtc_funcs gs101_decon_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.destroy = drm_crtc_cleanup,
	.reset = gs101_crtc_reset,
	.atomic_duplicate_state = gs101_crtc_duplicate_state,
	.atomic_destroy_state = gs101_crtc_destroy_state,
};

/*
 * Hibernation step 4: cmu_dpu gates in runtime PM like Android's
 * decon_runtime_suspend/_resume (aclk, aclk_disp). Rationale and
 * invariant "active ⇒ domain and clocks on" at gs101_pd_clk_on()
 * (gs101_drm_drv.c). The callbacks touch no DECON registers: via the
 * device link a DSI command in hibernation only wakes the DECON
 * (domain, clocks), state and registers stay (Android likewise).
 *
 * Like Android never with the DECON running (on, adopted). Deviation: Android
 * returns -EINVAL then; that would stay as runtime_error and block the
 * runtime PM of the DECON until reboot. Here -EBUSY: the device stays in
 * a consistent state (clocks match the status), the next attempt works
 * again. In system sleep (pm_runtime_force_suspend/_resume, runtime PM
 * off) only a warning - otherwise sleep would fail if the display
 * was never bound (simpledrm, DECON "adopted").
 */
static int gs101_decon_rpm_check(struct gs101_decon *decon, const char *what)
{
	enum gs101_decon_state st = READ_ONCE(decon->state);

	if (gs101_decon_rpm_ok(st))
		return 0;
	dev_warn(decon->dev, "%s im Zustand %s\n", what, gs101_decon_state_name[st]);
	if (!pm_runtime_enabled(decon->dev))
		return 0;
	WARN_ON_ONCE(1);
	return -EBUSY;
}

static int gs101_decon_runtime_suspend(struct device *dev)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);
	int ret = gs101_decon_rpm_check(decon, "Runtime-Suspend");

	if (ret)
		return ret;
	gs101_pd_clk_off(&decon->pd);
	WRITE_ONCE(decon->rpm_suspends, decon->rpm_suspends + 1);
	return 0;
}

static int gs101_decon_runtime_resume(struct device *dev)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);
	int ret = gs101_decon_rpm_check(decon, "Runtime-Resume");

	if (ret)
		return ret;
	ret = gs101_pd_clk_on(&decon->pd);
	if (ret)
		dev_err(dev, "cmu_dpu-Takte an: %d\n", ret);
	else
		WRITE_ONCE(decon->rpm_resumes, decon->rpm_resumes + 1);
	return ret;
}

/*
 * System sleep: the reference from device_prepare() keeps the DECON (and via
 * the device link the DSIM) active, so the display off in the DRM master's
 * suspend releases no gates. Therefore here in suspend_late, before CMU_DPU
 * (supplier, sleeps later) and before the domain power-off in the noirq phase,
 * following the pattern of CMU_DPU (clk-gs101.c, gs101_cmu_suspend_noirq).
 */
static int gs101_decon_suspend_late(struct device *dev)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);

	/*
	 * Review: if the DECON is still running (stop failed, "adopted"
	 * without a bound display with simpledrm continuous transfer), leave the
	 * gates on as up to r269 - otherwise they would go off in the middle of
	 * running DMA. They then go away with the domain in the noirq phase.
	 */
	decon->sleep_forced = gs101_decon_may_power_off(READ_ONCE(decon->state));
	if (!decon->sleep_forced) {
		dev_warn(dev, "Systemschlaf im Zustand %s: Gates bleiben an\n",
			 gs101_decon_state_name[READ_ONCE(decon->state)]);
		return 0;
	}
	return pm_runtime_force_suspend(dev);
}

static int gs101_decon_resume_early(struct device *dev)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);

	if (!decon->sleep_forced)
		return 0;
	decon->sleep_forced = false;
	return pm_runtime_force_resume(dev);
}

static const struct dev_pm_ops gs101_decon_pm_ops = {
	RUNTIME_PM_OPS(gs101_decon_runtime_suspend, gs101_decon_runtime_resume, NULL)
	LATE_SYSTEM_SLEEP_PM_OPS(gs101_decon_suspend_late, gs101_decon_resume_early)
};

static int gs101_decon_bind(struct device *dev, struct device *master,
			    void *data)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);
	struct drm_plane *primary = NULL, *plane;
	struct drm_device *drm = data;
	int ret;

	drm_for_each_plane(plane, drm)
		if (plane->type == DRM_PLANE_TYPE_PRIMARY)
			primary = plane;
	if (!primary)
		return dev_err_probe(dev, -ENODEV, "keine Primärebene (DPP)\n");

	ret = drm_crtc_init_with_planes(drm, &decon->crtc, primary, NULL,
					&gs101_decon_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&decon->crtc, &gs101_decon_helper_funcs);
	drm_for_each_plane(plane, drm)
		plane->possible_crtcs = drm_crtc_mask(&decon->crtc);
	decon->dpp = gs101_plane_dpp(primary);
	decon->hiber.crtc = &decon->crtc;

	/*
	 * 5e.3 step 3: allocate and map GEM buffers against the DECON, like
	 * Android's priv->iommu_client (decon_bind) - the DECON is the client
	 * of the SysMMU, not the DPP. Without IOMMU as before at the DPP: 32-bit mask
	 * (probe), buffers from the global CMA area (cma=..., no
	 * memory-region on the device).
	 */
	drm_dev_set_dma_dev(drm, dev);
	ret = gs101_dpp_link_decon(decon->dpp, dev);
	if (ret)
		return ret;
	gs101_decon_iommu_init(decon);
	return 0;
}

/*
 * After the DRM device is unregistered, neither IRQ nor watchdog may
 * touch it. (Practically unreachable: no unloading, suppress_bind_attrs.)
 */
static void gs101_decon_unbind(struct device *dev, struct device *master,
			       void *data)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);
	unsigned int i;

	if (decon->pd.held)
		writel(readl(decon->main + DECON_INT_EN) & ~INT_EN_MASTER,
		       decon->main + DECON_INT_EN);
	for (i = 0; i < ARRAY_SIZE(decon->irqs); i++)
		synchronize_irq(decon->irqs[i]);
	cancel_delayed_work_sync(&decon->watchdog);
	decon->event = NULL;
	samsung_iommu_unregister_fault_handler(dev);
	decon->iommu_handler = false;
	if (decon->dpp)
		gs101_dpp_unlink_decon(decon->dpp);
}

static const struct component_ops gs101_decon_component_ops = {
	.bind = gs101_decon_bind,
	.unbind = gs101_decon_unbind,
};

/* build all sequences once (gs101_decon_seq.c) */
static int gs101_decon_build(struct gs101_decon *d)
{
	return gs101_seq_fill(&d->init_seq,
			      gs101_decon_init_seq(d->init_seq.ops, GS101_SEQ_MAX_OPS)) ?:
	       gs101_seq_fill(&d->irq_seq,
			      gs101_decon_irq_seq(d->irq_seq.ops, GS101_SEQ_MAX_OPS)) ?:
	       gs101_seq_fill(&d->start_seq,
			      gs101_decon_start_seq(d->start_seq.ops, GS101_SEQ_MAX_OPS)) ?:
	       gs101_seq_fill(&d->stop_seq,
			      gs101_decon_stop_seq(false, d->stop_seq.ops, GS101_SEQ_MAX_OPS)) ?:
	       gs101_seq_fill(&d->inst_seq,
			      gs101_decon_stop_seq(true, d->inst_seq.ops, GS101_SEQ_MAX_OPS)) ?:
	       gs101_seq_fill(&d->reset_seq,
			      gs101_decon_reset_seq(d->reset_seq.ops, GS101_SEQ_MAX_OPS));
}

static int gs101_decon_probe(struct platform_device *pdev)
{
	static const char * const irq_names[] = {
		"frame_start", "frame_done", "extra",
	};
	struct device *dev = &pdev->dev;
	struct gs101_decon_boot boot;
	struct gs101_decon *decon;
	const char *why;
	phys_addr_t phys;
	unsigned int i;
	int ret;

	decon = devm_kzalloc(dev, sizeof(*decon), GFP_KERNEL);
	if (!decon)
		return -ENOMEM;
	decon->dev = dev;
	spin_lock_init(&decon->reg_lock);
	spin_lock_init(&decon->stat_lock);
	INIT_DELAYED_WORK(&decon->watchdog, gs101_decon_watchdog);
	/* SysMMU page faults: at most two messages per 10 s */
	ratelimit_state_init(&decon->iommu_rs, 10 * HZ, 2);
	platform_set_drvdata(pdev, decon);

	/*
	 * 5e.3 step 3: the DECON is the DMA device of the card. Like Android's
	 * decon_probe 32 bits - RDMA_BASEADDR_Y8 has 32 bits, with SysMMU the
	 * IOVAs are thus also below 4 GiB. Deviations: Android only sets
	 * dma_set_mask(); here also the coherent mask, because the GEM buffers
	 * come from dma_alloc_wc() (Android: dma-buf heaps), and the
	 * segment size (default 64 KiB), so that an imported buffer behind
	 * the SysMMU can be mapped in one piece (plan 5e.3, 5.3).
	 */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "keine 32-Bit-DMA-Maske\n");
	dma_set_max_seg_size(dev, UINT_MAX);

	decon->main = gs101_map(pdev, "main", &decon->main_phys);
	if (IS_ERR(decon->main))
		return PTR_ERR(decon->main);
	decon->win = gs101_map(pdev, "win", &decon->win_phys);
	if (IS_ERR(decon->win))
		return PTR_ERR(decon->win);
	decon->sub = gs101_map(pdev, "sub", &decon->sub_phys);
	if (IS_ERR(decon->sub))
		return PTR_ERR(decon->sub);
	decon->wincon = gs101_map(pdev, "wincon", &decon->wincon_phys);
	if (IS_ERR(decon->wincon))
		return PTR_ERR(decon->wincon);
	/* Phase 5d.2: CMU_DISP/SYSREG_DISP after a power-off of domain DISP */
	decon->cmu_disp = gs101_map(pdev, "cmu-disp", &phys);
	if (IS_ERR(decon->cmu_disp))
		return dev_err_probe(dev, PTR_ERR(decon->cmu_disp), "cmu-disp\n");
	decon->sysreg_disp = gs101_map(pdev, "sysreg-disp", &phys);
	if (IS_ERR(decon->sysreg_disp))
		return dev_err_probe(dev, PTR_ERR(decon->sysreg_disp), "sysreg-disp\n");

	gs101_seq_ctx_init(&decon->seq, dev);
	decon->seq.base[GS101_RG_DECON] = decon->main;
	decon->seq.base[GS101_RG_WIN] = decon->win;
	decon->seq.base[GS101_RG_SUB] = decon->sub;
	decon->seq.base[GS101_RG_WINCON] = decon->wincon;
	ret = gs101_decon_build(decon) ?:
	      gs101_seq_fill(&decon->disp_restore_seq,
			     gs101_disp_restore_seq(decon->disp_restore_seq.ops,
						    GS101_SEQ_MAX_OPS));
	if (ret)
		return dev_err_probe(dev, ret, "DECON-Abläufe\n");
	gs101_seq_ctx_init(&decon->pdseq, dev);
	decon->pdseq.base[GS101_RG_CMUDISP] = decon->cmu_disp;
	decon->pdseq.base[GS101_RG_SYSREGDISP] = decon->sysreg_disp;

	/*
	 * The domains are on and the cmu_dpu clocks are already running (bootloader);
	 * runtime PM "active" with a reference, only count the clocks up (phase 5d.2).
	 * From here on the clocks belong to the runtime state (callbacks above).
	 */
	ret = gs101_pd_init(&decon->pd, dev, true);
	if (ret)
		return ret;
	decon->pd_nb.notifier_call = gs101_decon_pd_notify;
	ret = dev_pm_genpd_add_notifier(dev, &decon->pd_nb);
	if (ret)
		dev_warn(dev, "keine Energiedomäne (%d): CMU_DISP wird nicht zurückgeschrieben, pd_keep empfohlen\n",
			 ret);
	else if ((ret = devm_add_action_or_reset(dev, gs101_decon_pd_nb_remove, dev)))
		return ret;

	boot.global_con = readl(decon->main + DECON_GLOBAL_CON);
	boot.data_path = readl(decon->main + DECON_DATA_PATH_CON_0);
	boot.wincon = readl(decon->wincon + DECON_WIN_OFFSET(GS101_BOOT_WIN) +
			    WINCON_CON_WIN);
	boot.win_end = readl(decon->win + DECON_WIN_OFFSET(GS101_BOOT_WIN) +
			     WIN_END_POSITION);
	ret = gs101_decon_check_boot(&boot, &why);
	if (ret)
		return dev_err_probe(dev, ret,
			"Bootzustand passt nicht: %s (GLOBAL_CON 0x%08x DATA_PATH 0x%08x WINCON 0x%08x WIN_END 0x%08x) - simpledrm bleibt\n",
			why, boot.global_con, boot.data_path, boot.wincon,
			boot.win_end);
	decon->state = GS101_DECON_ADOPTED;
	gs101_plan_default(&decon->plan);	/* window 5 checked above */

	/* INT_EN master switch is off (bootloader) - IRQs come only after atomic_enable */
	BUILD_BUG_ON(ARRAY_SIZE(irq_names) != ARRAY_SIZE(decon->irqs));
	for (i = 0; i < ARRAY_SIZE(irq_names); i++) {
		int irq = platform_get_irq_byname(pdev, irq_names[i]);

		if (irq < 0)
			return irq;
		decon->irqs[i] = irq;
		ret = devm_request_irq(dev, irq, gs101_decon_irq, 0,
				       dev_name(dev), decon);
		if (ret)
			return dev_err_probe(dev, ret, "IRQ %s\n", irq_names[i]);
	}

	dev_info(dev, "DECON0 Version 0x%08x übernommen (TRIG_CON 0x%08x, Bildzähler %u), Abläufe Init %d/Stopp %d/Reset %d Schritte\n",
		 readl(decon->main + DECON_VERSION),
		 readl(decon->main + DECON_TRIG_CON),
		 readl(decon->main + DECON_FRAME_COUNT),
		 decon->init_seq.n, decon->stop_seq.n, decon->reset_seq.n);
	debugfs_create_devm_seqfile(dev, "decon", gs101_debugfs_root,
				    gs101_decon_show);
	debugfs_create_devm_seqfile(dev, "decon-regs", gs101_debugfs_root,
				    gs101_decon_regs_show);
	debugfs_create_devm_seqfile(dev, "ebenen", gs101_debugfs_root,
				    gs101_decon_plan_show);
	decon->win_test_file = debugfs_create_file("fenster-test", 0600, gs101_debugfs_root,
						   decon, &gs101_win_test_fops);
	decon->crc_file = debugfs_create_file("crc", 0600, gs101_debugfs_root, decon,
					      &gs101_crc_fops);
	ret = devm_add_action_or_reset(dev, gs101_decon_remove_files, decon);
	if (ret)
		return ret;
	ret = gs101_hiber_init(&decon->hiber, dev, &decon->state);
	if (ret)
		return dev_err_probe(dev, ret, "Hibernation\n");
	return component_add(dev, &gs101_decon_component_ops);
}

static const struct of_device_id gs101_decon_of_match[] = {
	{ .compatible = "google,gs101-decon" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_decon_of_match);

struct platform_driver gs101_decon_driver = {
	.probe = gs101_decon_probe,
	.driver = {
		.name = "gs101-decon",
		.of_match_table = gs101_decon_of_match,
		.dev_groups = gs101_decon_groups,
		.pm = pm_ptr(&gs101_decon_pm_ops),
		.suppress_bind_attrs = true,
	},
};

// SPDX-License-Identifier: GPL-2.0-only
/*
 * DECON0 – Display-Controller des gs101, in DRM die CRTC.
 *
 * Beim Boot übernimmt er den Bootloader-Zustand (Command-Mode, Hardware-
 * Trigger per TE des Panels, Fenster 5 → DPP L0, DSC0+DSC1 → DSIM0). Ab dem
 * ersten Display aus stoppt der Treiber DECON0, setzt ihn samt DSC zurück
 * und baut beim Einschalten alles selbst wieder auf (Phase 5c, Abläufe in
 * gs101_decon_seq.c). Übertragen wird nur bei Änderung (Spec 5a 4.2):
 * Commit → Start + Shadow-Update + Trigger entmaskieren, IRQ Bildstart →
 * Trigger maskieren und Flip-Ereignis (wie Android, 5e.1 Schritt 6; mit
 * gs101_drm.flip_bei_start=0 erst beim IRQ Bildende wie bis r294).
 *
 * Lokal für das Pixel 6, nicht für upstream.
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
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_vblank.h>

#include "gs101_decon_seq.h"
#include "gs101_drm.h"
#include "gs101_hiber.h"
#include "gs101_hw.h"
#include "gs101_regs.h"

#define GS101_FRAME_TIMEOUT_MS	100

bool gs101_decon_keep;
module_param_named(decon_keep, gs101_decon_keep, bool, 0644);
MODULE_PARM_DESC(decon_keep, "DECON, DSC und DPP bei Display aus nie stoppen oder zurücksetzen (Verhalten 5b, Notschalter Spec 5c 4.5)");

/*
 * 5e.1 Schritt 6: Android meldet den Flip beim Bildstart
 * (decon_check_fs_pending_locked → decon_send_vblank_event_locked): Die
 * Schattenregister sind übernommen, der alte Puffer wird nicht mehr gelesen.
 * Der Compositor bekommt so die ganze Bildperiode für das nächste Bild statt
 * Periode minus Bilddauer (4,8 ms; bei 90 Hz blieben 6,3 ms → 45 Bilder/s).
 */
static bool gs101_flip_bei_start = true;
module_param_named(flip_bei_start, gs101_flip_bei_start, bool, 0644);
MODULE_PARM_DESC(flip_bei_start, "Flip-Ereignis beim Bildstart wie Android (5e.1 Schritt 6); 0 = beim Bildende wie bis r294 (Notschalter, gilt ab dem nächsten Commit)");

/*
 * 5e.1 Schritt 3: Wechsel zwischen den Modi 60 und 90 Hz ohne Aus/An wie
 * Androids decon_check_modeset (seamless_mode_changed); mit 0 läuft er als
 * voller Modeset (Panel-Reset, etwa 0,3 s dunkel) – außer aus der
 * Hibernation, siehe gs101_decon_atomic_check.
 */
static bool gs101_seamless = true;
module_param_named(seamless, gs101_seamless, bool, 0644);
MODULE_PARM_DESC(seamless, "Moduswechsel 60/90 Hz nahtlos wie Android (5e.1 Schritt 3); 0 = voller Modeset mit Aus/An (Notschalter; aus der Hibernation immer nahtlos)");

/* wer das Flip-Ereignis geschickt hat (Zähler in debugfs) */
enum gs101_flip_src {
	GS101_FLIP_START,	/* IRQ Bildstart (Android) */
	GS101_FLIP_DONE,	/* IRQ Bildende (flip_bei_start=0) */
	GS101_FLIP_WD,		/* Wächter: Bild blieb aus */
	GS101_FLIP_OTHER,	/* kein Start möglich, Abschalten */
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
	/* Phase 5d.2: Energiedomänen, CMU_DISP nach dem An zurückschreiben */
	struct gs101_pd pd;
	void __iomem *cmu_disp;
	void __iomem *sysreg_disp;
	struct gs101_seq_ctx pdseq;
	struct gs101_seq_buf disp_restore_seq;
	struct notifier_block pd_nb;
	unsigned int disp_restores;
	unsigned int disp_restore_errors;
	unsigned int rpm_suspends;	/* Hibernation Schritt 4: Gates per Runtime-PM aus */
	unsigned int rpm_resumes;	/* … und wieder an */
	bool sleep_forced;		/* Systemschlaf: Gates per force_suspend aus (Durchsicht) */
	bool irqs_off;			/* bei abgegebener Domäne: kein Registerzugriff im IRQ */
	/*
	 * TRIG_CON, INT_PEND und das Flip-Ereignis: Commit, IRQ und Wächter
	 * (Androids decon->slock). Reihenfolge: reg_lock, darin
	 * drm->event_lock, darin stat_lock.
	 */
	spinlock_t reg_lock;
	struct drm_crtc crtc;
	struct drm_pending_vblank_event *event;	/* unter reg_lock und drm->event_lock */
	struct delayed_work watchdog;
	unsigned int wd_retries;	/* Runden des Wächters für das laufende Bild */
	bool frame_active;		/* Bildstart gesehen, Bildende noch nicht */
	/* 5e.1 Schritt 6, alle unter reg_lock */
	bool flip_start;		/* flip_bei_start, je Commit festgehalten */
	bool armed;			/* Commit ausgelöst, sein Bildstart steht aus */
	bool started;			/* Bildstart des letzten Commits gesehen */
	ktime_t armed_at;		/* Auslösen (Trigger entmaskiert) */
	unsigned int flips[GS101_FLIP_SRCS];
	unsigned int overlaps;		/* Commit ausgelöst, während ein Bild lief */
	unsigned int done_timeouts;	/* Wächter: Bildende blieb aus (Flip war schon raus) */
	int irqs[3];
	unsigned int frame_starts;
	unsigned int frame_dones;
	unsigned int timeouts;
	/*
	 * 5e.1 Schritt 1, Messmittel (unter stat_lock, IRQ): Abstand der
	 * Bildstarts und Bilddauer (Bildstart → Bildende) der letzten
	 * GS101_FRAME_RING Bilder, je in µs. Der Port überträgt nur bei
	 * Änderung: Bei stehendem Bild kommt nichts dazu, Pausen stehen als
	 * große Abstände im Ring.
	 */
	spinlock_t stat_lock;
	ktime_t last_start;
	bool start_seen;		/* last_start gültig */
	bool start_open;		/* Bildstart ohne Bildende */
	u32 gaps[GS101_FRAME_RING];
	u32 durs[GS101_FRAME_RING];
	u32 waits[GS101_FRAME_RING];	/* Schritt 6: Auslösen im Commit → Bildstart */
	unsigned int n_gaps;		/* je gezählt, Ringindex = n % GS101_FRAME_RING */
	unsigned int n_durs;
	unsigned int n_waits;
	unsigned int extra_irqs;	/* INT_PEND_EXTRA ≠ 0 (Review 5c: Dauerfeuer erkennen) */
	u32 last_extra;
	/*
	 * Phase 5c: Zustand und Abläufe; geändert nur im Commit-Ablauf, den
	 * DRM je CRTC der Reihe nach abarbeitet (Commit-Abhängigkeiten)
	 */
	struct gs101_seq_ctx seq;
	enum gs101_decon_state state;
	unsigned int inits;
	unsigned int stops;
	unsigned int inst_stops;
	unsigned int resets;
	unsigned int nachgeholt;	/* r272: Stopp nach aus-ohne-reset im Flush nachgeholt */
	unsigned int init_errors;
	unsigned int start_errors;
	struct gs101_seq_buf init_seq;
	struct gs101_seq_buf irq_seq;
	struct gs101_seq_buf start_seq;
	struct gs101_seq_buf stop_seq;
	struct gs101_seq_buf inst_seq;
	struct gs101_seq_buf reset_seq;
	/* Hibernation Schritt 4 (gs101_hiber.c); Android: decon->hibernation */
	struct gs101_hiber hiber;
	/* 5e.3 Schritt 3: Seitenfehler der SysMMU (Handler unten) */
	bool iommu_handler;		/* bei der SysMMU angemeldet */
	unsigned int iommu_faults;
	unsigned long iommu_fault_iova;	/* zuletzt */
	struct ratelimit_state iommu_rs;
};

static inline struct gs101_decon *to_decon(struct drm_crtc *crtc)
{
	return container_of(crtc, struct gs101_decon, crtc);
}

/* Bildzähler ohne root lesbar: steht er still, wird nichts übertragen */
static ssize_t frame_count_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);
	u32 n = 0;

	/* Domäne aus: Register nicht lesbar (SError), der Zähler steht ohnehin auf 0 */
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

/* 5e.3: Betriebsart des DECON als Kunde der SysMMU (ab Schritt 4 im DT) */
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

/* IRQ Bildstart; @armed: wann der Commit dieses Bildes ausgelöst hat, sonst NULL */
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

/* Kennwerte eines Rings ausgeben; @n: bisher gezählte Werte */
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
	seq_printf(s, "EXTRA-IRQs     %u (zuletzt 0x%08x)\n", READ_ONCE(decon->extra_irqs),
		   READ_ONCE(decon->last_extra));
	seq_printf(s, "frame_active   %d\n", READ_ONCE(decon->frame_active));
	/* 5e.1 Schritt 1: Bildrate und Messwerte, ohne Registerzugriff */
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

/* Bereiche wie scripts/dpu-regdump.py, dazu CLOCK_CON (Reset-Messung 5c) */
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
 * Vorgemerktes Flip-Ereignis abschicken (IRQ, Wächter, Abschalten); wie
 * Androids decon_send_vblank_event_locked unter der Sperre des DECON. Ein
 * später Bildstart gehört danach zu keinem Commit mehr.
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
 * Ereignis des laufenden Commits übernehmen (Androids
 * decon_arm_event_locked): Steht wider Erwarten noch eins aus, geht es
 * jetzt raus.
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
	 * Steht das Ereignis noch aus, kam mit flip_bei_start kein Bildstart
	 * (Android: „framestart timeout“ in decon_wait_for_flip_done, dort
	 * ebenfalls Ereignis erzwingen und Trigger maskieren), sonst kein
	 * Bildende. Ist es schon raus und das Bild läuft noch, fehlt nur das
	 * Bildende (Android: „wait for frame done timed out“ beim Abschalten).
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

static irqreturn_t gs101_decon_irq(int irq, void *data)
{
	struct gs101_decon *decon = data;
	bool start, done, own = false;
	u32 pend, extra;

	/*
	 * 5e.1 Schritt 6: INT_PEND lesen und löschen, Trigger und Flip-Ereignis
	 * in einem Stück gegen den Commit (Androids decon->slock): Der Flush
	 * löscht unter derselben Sperre einen alten Bildstart, bevor er das
	 * Ereignis stellt – ein Bildstart, der hier mit gestelltem Commit
	 * ankommt, hat dessen Schattenregister übernommen.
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
		 * Einzelbild: sofort wieder maskieren. Android maskiert nach
		 * flip_done im Commit-Ablauf (decon_wait_for_flip_done), also
		 * ebenfalls gleich nach dem Bildstart.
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
		WRITE_ONCE(decon->frame_active, false);
	}
	if (gs101_flip_now(decon->flip_start, start && own, done, decon->started))
		gs101_decon_finish_locked(decon, decon->flip_start ? GS101_FLIP_START :
					  GS101_FLIP_DONE);
	/*
	 * Mit dem Flip beim Bildstart kann der nächste Commit schon ausgelöst
	 * haben, während dieses Bild noch lief: Dann gehört der Wächter ihm.
	 */
	if (done && gs101_done_stops_watchdog(decon->event))
		cancel_delayed_work(&decon->watchdog);
	spin_unlock(&decon->reg_lock);

	if (extra) {
		WRITE_ONCE(decon->extra_irqs, decon->extra_irqs + 1);
		WRITE_ONCE(decon->last_extra, extra);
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
	 * 5e.1 Schritt 3: wie Android nur 60 und 90 Hz; mit dem Notschalter
	 * gs101_drm.nur_60hz fällt der 90-Hz-Modus schon aus der Liste des
	 * Connectors (drm_mode_validate_pipeline) und aus jedem Modeset.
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
	int ret = 0;

	/* ohne Ebene würde DECON einen womöglich schon freigegebenen Puffer lesen */
	if (cs->active && !(cs->plane_mask & drm_plane_mask(crtc->primary)))
		ret = -EINVAL;
	/*
	 * 5e.1 Schritt 3, wie Androids decon_check_modeset: Unterscheiden sich
	 * alter und neuer Modus nur im Takt (60 <-> 90 Hz) und läuft die Anzeige
	 * (auch im Self-Refresh), ist es kein Modeset – mode_changed fällt weg,
	 * die Ausgänge werden nicht ab- und eingeschaltet. Die Bildrate stellt
	 * der Flush vor dem Bild um (gs101_dsim_flush_begin, Androids
	 * decon_seamless_mode_set). Aus dem Self-Refresh bleibt active_changed:
	 * Erst läuft der Austritt, dann der Wechsel.
	 *
	 * Der Notschalter seamless=0 wirkt nur bei laufendem DECON. Aus dem
	 * Self-Refresh kennt der DRM-Kern keinen Abschaltzweig
	 * (crtc_needs_disable, die Panel-Bridge überspringt ihr Einschalten):
	 * Mit mode_changed liefe dort nur der Austritt – ohne Panel-Reset und
	 * mit der Warnung aus gs101_decon_atomic_enable –, die Bildrate stellte
	 * trotzdem der Flush um. Darum dort immer nahtlos; wer den vollen
	 * Modeset erzwingen will, schaltet dazu die Hibernation aus.
	 */
	if (gs101_mode_seamless(READ_ONCE(gs101_seamless) || old->self_refresh_active,
				cs->mode_changed, cs->connectors_changed,
				drm_atomic_crtc_effectively_active(old), cs->active,
				drm_mode_equal_no_clocks(&old->mode, &cs->mode)))
		cs->mode_changed = false;
	/*
	 * Hibernation wie Androids decon_atomic_check: bei jedem Check mit
	 * aktivem CRTC den Zeitgeber vor den Commit schieben (sperren und
	 * entsperren), auch für Test-Commits
	 */
	if (cs->active) {
		gs101_hiber_block(&decon->hiber);
		gs101_hiber_unblock_enter(&decon->hiber);
	}
	return ret;
}

/* DECON + DSC zurücksetzen; Zustand danach „aus“ bzw. „fehler“ */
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
 * 5e.3 Schritt 3: Seitenfehler der SysMMU, wie Androids
 * dpu_sysmmu_fault_handler (exynos_drm_decon.c): nur festhalten und den
 * Stand von DECON und Ebene ausgeben, Rückgabe 0 – was danach geschieht,
 * entscheidet der SysMMU-Treiber (Android: panic-action; im Port Interrupt
 * löschen und weiterlaufen, Panik mit samsung_iommu.fehler_panik=1). Läuft
 * im IRQ-Thread der SysMMU. Abweichung: Android gibt jedes Mal alle
 * Register aus (decon_dump_all), hier gedrosselt – im Stall-Modus folgt bei
 * fehlender Abbildung Fehler auf Fehler. Wie Android nichts, solange der
 * DECON nicht läuft (decon_is_effectively_active); gezählt wird trotzdem.
 *
 * Angemeldet wird beim Binden; ohne SysMMU am DECON (bis Schritt 3, oder
 * SysMMU-Knoten „disabled“) gibt es nichts anzumelden. Auslösen kann er
 * erst mit einer Übersetzungsdomäne (samsung_iommu.durchlass=0, Schritt 5).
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
	gs101_dpp_fault_dump(decon->crtc.primary, iova);
	return 0;
}

static void gs101_decon_iommu_init(struct gs101_decon *decon)
{
	int ret;

	ret = samsung_iommu_register_fault_handler(decon->dev, gs101_decon_iommu_fault,
						   decon);
	decon->iommu_handler = !ret;
	/* -ENODEV: der DECON hängt an keiner SysMMU */
	if (ret && ret != -ENODEV)
		dev_warn(decon->dev, "Fehler-Handler der SysMMU nicht angemeldet: %d\n", ret);
	dev_info(decon->dev, "DMA-Gerät der Anzeige, SysMMU: %s\n",
		 gs101_decon_iommu_mode(decon));
}

/*
 * Phase 5d.2: genpd meldet „DPU geht gleich an“ (PRE_ON). Das Elternteil
 * DISP ist dann schon an und seine Zugriffsrechte sind hergestellt (EL3).
 * Hat das Aus CMU_DISP gelöscht, hier zurückschreiben – wie Android vor dem
 * An der DPU (pmucal disp_save). Kein Abbruch des Einschaltens.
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

/* devm: Notifier vor dem Freigeben von @decon abmelden (Probe-Fehler) */
static void gs101_decon_pd_nb_remove(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

/*
 * Phase 5d.2: Domänen abgeben, wenn der DECON steht und zurückgesetzt ist.
 * Vorher die IRQs abschalten: Bei stromloser Domäne darf der Handler kein
 * Register lesen.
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
 * CRTC an: vor Panel-prepare und DSIM-Init. Übernommen bzw. nicht
 * gestoppt → nur IRQs an (wie 5b); sonst eigene Init nach decon_reg_init.
 * Nach einem gescheiterten Stopp erst erneut stoppen: zurückgesetzt wird
 * nur ein stehender DECON (CAL, Review 5c). Gestartet wird erst im
 * Commit, wenn die Ebene steht (Spec 5c 4.4).
 */
/* Einrichten nach gs101_decon_enable_act(); Domäne gehalten, Trigger maskiert */
static void gs101_decon_einrichten(struct gs101_decon *decon,
				   enum gs101_decon_enable_act act)
{
	int ret = 0;

	if (act == GS101_DECON_ACT_STOP_RESET_INIT) {
		decon->inst_stops++;
		ret = gs101_decon_run(decon, &decon->inst_seq, "DECON-Stopp sofort");
		if (ret) {
			/* steht noch nicht: kein Reset, keine Init, kein Start (bleibt aus-ohne-reset) */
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
		if (decon->inits == 1 || ret)
			gs101_decon_log(decon, "eigene Init", ret);
	}
	/* im Zustand fehler keine IRQs: es wird ohnehin nicht gestartet */
	if (decon->state == GS101_DECON_ADOPTED || decon->state == GS101_DECON_ON)
		gs101_decon_run(decon, &decon->irq_seq, "DECON-IRQ");
}

static void gs101_decon_atomic_enable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct gs101_decon *decon = to_decon(crtc);
	int ret;

	/*
	 * Hibernation (Schritt 4): Austritt wie Androids decon_exit_hibernation
	 * – Domänen und Takte an, volle Init (decon_reg_init samt DSC), IRQs.
	 * Android warnt, wenn der alte Zustand kein Self-Refresh war oder sich
	 * Modus/Connector ändern.
	 */
	if (decon->state == GS101_DECON_HIBERNATION) {
		struct drm_crtc_state *old = drm_atomic_get_old_crtc_state(state, crtc);

		WARN_ON_ONCE(!old->self_refresh_active || crtc->state->mode_changed ||
			     crtc->state->connectors_changed);
	}

	/* Phase 5d.2: erst Domänen und Takte, dann der erste Registerzugriff */
	ret = gs101_decon_power_on(decon);
	if (ret) {
		WRITE_ONCE(decon->state, GS101_DECON_ERROR);
		return;
	}
	gs101_decon_set_trigger(decon, false);
	gs101_decon_einrichten(decon, gs101_decon_enable_act(decon->state));
}

/*
 * CRTC aus: nach DSIM-Stopp und Panel-unprepare. Stoppen wie
 * decon_reg_stop (per-frame, sonst sofort), dann DECON + DSC zurücksetzen,
 * zuletzt die Ebene (DPP-Reset, gs101_dpp.c) – aber nur, wenn der DECON
 * steht: sonst liest der DMA womöglich noch (Spec 5c 4.3, Review 5c).
 *
 * Hibernation (Schritt 4) wie Androids decon_disable: Mit
 * self_refresh_active im neuen Zustand derselbe Stopp, danach Zustand
 * „hibernation“ und Referenz abgeben (decon_enter_hibernation). Abweichung
 * (Plan 2.3): Android stoppt dort ohne Reset (Reset nur nach
 * Zeitüberschreitung) und setzt die DPP ohne Reset zurück; der Port nimmt
 * den erprobten Display-aus-Weg mit Reset von DECON, DSC und DPP – bei
 * abgeschalteter Domäne ohnehin ohne Wirkung, und die Prüfstufe pd_keep=1
 * braucht keinen zweiten Weg. Display aus aus der Hibernation setzt nur
 * den Zustand (Android ebenso): Der DECON steht schon und hat seine
 * Referenz abgegeben.
 */
static void gs101_decon_atomic_disable(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct drm_crtc_state *old = drm_atomic_get_old_crtc_state(state, crtc);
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
		/* kein Registerzugriff: Wächter und IRQs sind seit dem Eintritt aus */
		cancel_delayed_work_sync(&decon->watchdog);
		gs101_decon_finish(decon, GS101_FLIP_OTHER);
		WRITE_ONCE(decon->frame_active, false);
		WRITE_ONCE(decon->state, GS101_DECON_OFF);
		/* hielt pd_keep die Referenz beim Eintritt, jetzt nachholen */
		gs101_decon_power_off(decon);
		return;
	}

	/*
	 * Phase 5d.2, Review: Ist das Einschalten der Domäne gescheitert, hält
	 * der DECON keine Referenz – die Domäne ist womöglich aus. Dann nur das
	 * Ereignis abschließen; Zustand bleibt fehler, das nächste An versucht
	 * es erneut (Reset + Init).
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
	/* ein schon angenommener Bildstart darf frame_active nicht danach setzen */
	for (i = 0; i < ARRAY_SIZE(decon->irqs); i++)
		synchronize_irq(decon->irqs[i]);
	cancel_delayed_work_sync(&decon->watchdog);
	gs101_decon_finish(decon, GS101_FLIP_OTHER);
	/* das letzte Bild ist fertig oder verworfen; nichts läuft mehr (Ledger 5a) */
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
		drm_atomic_helper_disable_planes_on_crtc(old, false);
	/* Phase 5d.2: zuletzt, nach DPP und DSIM – das letzte Gerät schaltet ab */
	gs101_decon_power_off(decon);
}

/*
 * Vor dem DSIM-Stopp (gs101_dsim.c, Encoder-disable): kein neues Bild
 * auslösen und ein laufendes zu Ende gehen lassen. Der CRTC selbst wird
 * erst nach dem Encoder abgeschaltet (drm_atomic_helper_commit_modeset_disables).
 */
void gs101_decon_quiesce(struct drm_crtc *crtc)
{
	struct gs101_decon *decon = to_decon(crtc);
	bool active;

	/*
	 * Domäne nie angegangen (Einschalten gescheitert): kein Registerzugriff
	 * (Review 5d.2). Hibernation: steht schon (Display aus aus der
	 * Hibernation), mit pd_keep=1 auch bei gehaltener Referenz.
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

struct gs101_hiber *gs101_decon_hiber(struct drm_crtc *crtc)
{
	return &to_decon(crtc)->hiber;
}

static void gs101_decon_atomic_flush(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct gs101_decon *decon = to_decon(crtc);
	struct gs101_dsim *dsim;
	unsigned long flags;
	bool ready;

	/*
	 * Rettung (r272): Scheiterte der Sofort-Stopp im Einschalten, hing
	 * meist noch ein halbes Bild am gestoppten DSIM (der CRTC wird vor dem
	 * Encoder eingeschaltet; r269, ULPS-Probe: danach 63× „kein Start“ bis
	 * zum nächsten Display aus). Hier im Flush läuft der DSIM wieder – den
	 * Stopp samt Reset und Init einmal je Commit nachholen.
	 */
	if (decon->state == GS101_DECON_OFF_NORESET && decon->pd.held) {
		decon->nachgeholt++;
		gs101_decon_einrichten(decon, GS101_DECON_ACT_STOP_RESET_INIT);
		dev_info_ratelimited(decon->dev, "Stopp im Flush nachgeholt: %s\n",
				     gs101_decon_state_name[decon->state]);
	}

	/*
	 * Nach einem Reset steht RDMA_BASEADDR_Y8 auf 0, ein halb
	 * eingerichteter DECON überträgt Unbekanntes: dann nicht starten
	 */
	ready = gs101_dpp_ready(crtc->primary);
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
	/*
	 * 5e.1 Schritte 3 und 5, wie Androids decon_atomic_flush →
	 * decon_seamless_mode_set vor decon_reg_start: Weicht die Bildrate von
	 * Panel oder DSIM von der des Modus ab (nahtloser Moduswechsel, oder
	 * das Panel ist im Leerlauf auf 60 Hz abgesenkt), erst der Panel-Befehl,
	 * dann die DSIM-Register. Die Sperre der Bildrate bleibt bis nach dem
	 * Auslösen gehalten: Umschalten von Hand (debugfs „hz“) und die
	 * Leerlauf-Absenkung kommen nie zwischen Bildrate und Bild.
	 */
	dsim = gs101_dsim_flush_begin(crtc, gs101_mode_hz(drm_mode_vrefresh(&crtc->state->mode)));
	/* decon_reg_start(): EN|EN_F, Shadow-Update, RUN_STATUS; im Betrieb ohne Wirkung */
	if (gs101_decon_run(decon, &decon->start_seq, "DECON-Start")) {
		decon->start_errors++;
		dev_warn_ratelimited(decon->dev, "Start: kein RUN_STATUS (GLOBAL_CON 0x%08x)\n",
				     readl(decon->main + DECON_GLOBAL_CON));
	}
	/*
	 * Genau ein Bild auslösen; kommt keins, schickt der Wächter das
	 * Ereignis. Wie Androids decon_atomic_flush unter der Sperre: einen
	 * noch anstehenden Bildstart löschen (decon_reg_start: „to ensure next
	 * frame start reflects new update“), Ereignis stellen, entmaskieren.
	 * Der Trigger ist bis hier maskiert (IRQ Bildstart bzw. Wächter); läuft
	 * das vorige Bild noch, startet dieses mit dem nächsten TE danach –
	 * die Register oben sind Schattenregister.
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

static const struct drm_crtc_funcs gs101_decon_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.destroy = drm_crtc_cleanup,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

/*
 * Hibernation Schritt 4: cmu_dpu-Gates im Runtime-PM wie Androids
 * decon_runtime_suspend/_resume (aclk, aclk_disp). Begründung und
 * Invariante „aktiv ⇒ Domäne und Takte an“ bei gs101_pd_clk_on()
 * (gs101_drm_drv.c). Die Rückrufe fassen keine DECON-Register an: Über den
 * Gerätelink weckt ein DSI-Befehl in der Hibernation den DECON nur
 * (Domäne, Takte), Zustand und Register bleiben (Android ebenso).
 *
 * Wie Android nie bei laufendem DECON (an, übernommen). Abweichung: Android
 * liefert dann -EINVAL; das bliebe als runtime_error stehen und sperrte die
 * Runtime-PM des DECON bis zum Neustart. Hier -EBUSY: Das Gerät bleibt in
 * einem stimmigen Zustand (Takte wie der Status), der nächste Versuch geht
 * wieder. Im Systemschlaf (pm_runtime_force_suspend/_resume, Runtime-PM
 * aus) nur eine Warnung – sonst scheiterte der Schlaf, wenn die Anzeige
 * nie gebunden wurde (simpledrm, DECON „übernommen“).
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
 * Systemschlaf: Die Referenz aus device_prepare() hält den DECON (und über
 * den Gerätelink der DSIM) aktiv, das Display aus im Suspend des DRM-Masters
 * gibt also keine Gates frei. Darum hier in suspend_late, vor CMU_DPU
 * (Lieferant, schläft später) und vor dem Domänen-Aus in der noirq-Phase,
 * wie das Muster von CMU_DPU (clk-gs101.c, gs101_cmu_suspend_noirq).
 */
static int gs101_decon_suspend_late(struct device *dev)
{
	struct gs101_decon *decon = dev_get_drvdata(dev);

	/*
	 * Durchsicht: Läuft der DECON noch (Stopp gescheitert, „übernommen“
	 * ohne gebundene Anzeige mit simpledrm-Dauerübertragung), die Gates an
	 * lassen wie bis r269 – sonst gingen sie mitten in laufendem DMA aus.
	 * Sie fallen dann mit der Domäne in der noirq-Phase.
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
	primary->possible_crtcs = drm_crtc_mask(&decon->crtc);
	decon->hiber.crtc = &decon->crtc;

	/*
	 * 5e.3 Schritt 3: GEM-Puffer gegen den DECON anlegen und abbilden, wie
	 * Androids priv->iommu_client (decon_bind) – der DECON ist der Kunde
	 * der SysMMU, nicht die DPP. Ohne IOMMU wie bisher am DPP: 32-Bit-Maske
	 * (Probe), Puffer aus dem globalen CMA-Bereich (cma=…, keine
	 * memory-region am Gerät).
	 */
	drm_dev_set_dma_dev(drm, dev);
	ret = gs101_dpp_link_decon(primary, dev);
	if (ret)
		return ret;
	gs101_decon_iommu_init(decon);
	return 0;
}

/*
 * Nach dem Abmelden des DRM-Geräts dürfen weder IRQ noch Wächter es noch
 * anfassen. (Praktisch unerreichbar: kein Entladen, suppress_bind_attrs.)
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
	if (decon->crtc.primary)
		gs101_dpp_unlink_decon(decon->crtc.primary);
}

static const struct component_ops gs101_decon_component_ops = {
	.bind = gs101_decon_bind,
	.unbind = gs101_decon_unbind,
};

/* alle Abläufe einmal bauen (gs101_decon_seq.c) */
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
	/* SysMMU-Seitenfehler: höchstens zwei Ausgaben je 10 s */
	ratelimit_state_init(&decon->iommu_rs, 10 * HZ, 2);
	platform_set_drvdata(pdev, decon);

	/*
	 * 5e.3 Schritt 3: Der DECON ist das DMA-Gerät der Karte. Wie Androids
	 * decon_probe 32 Bit – RDMA_BASEADDR_Y8 hat 32 Bit, mit SysMMU liegen
	 * damit auch die IOVA unter 4 GiB. Abweichungen: Android setzt nur
	 * dma_set_mask(); hier auch die kohärente Maske, weil die GEM-Puffer
	 * über dma_alloc_wc() kommen (Android: dma-buf-Heaps), und die
	 * Segmentgröße (Vorgabe 64 KiB), damit ein importierter Puffer hinter
	 * der SysMMU in einem Stück abgebildet werden kann (Plan 5e.3, 5.3).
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
	/* Phase 5d.2: CMU_DISP/SYSREG_DISP nach einem Aus der Domäne DISP */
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
	 * Die Domänen sind an und die cmu_dpu-Takte laufen schon (Bootloader);
	 * Runtime-PM „aktiv“ mit Referenz, Takte nur hochzählen (Phase 5d.2).
	 * Ab hier gehören die Takte zum Runtime-Zustand (Rückrufe oben).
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

	/* INT_EN-Hauptschalter ist aus (Bootloader) – IRQs kommen erst nach atomic_enable */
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

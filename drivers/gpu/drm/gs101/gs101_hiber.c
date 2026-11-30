// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hibernation der Anzeige wie Androids exynos_drm_hibernation.c: Steht das
 * Bild 50 ms, ohne dass etwas sperrt, schickt die Steuerung selbst einen
 * Atomic-Commit mit active = 0 und self_refresh_active = 1. DECON und DSIM
 * gehen dann in ihre Self-Refresh-Zweige (gs101_decon.c, gs101_dsim.c): der
 * DECON stoppt und gibt seine Referenz ab, der DSIM geht per Runtime-PM in
 * ULPS, das Panel zeigt weiter seinen Bildspeicher. Den Austritt löst jeder
 * folgende Commit aus; das erledigt der DRM-Kern (Duplizieren setzt active
 * auf effectively_active). Für Userspace bleibt die Anzeige an.
 *
 * Wer sperrt: CRTC-atomic_check (nur den Zeitgeber schieben), der äußere
 * Commit-Tail (gs101_drm_drv.c), die Rettung (gs101_dsim.c), der
 * Systemschlaf und der Schalter. Plan: Pixel6-Repo,
 * docs/phase5/2026-11-25-decon-hibernation-plan.md, Schritt 4.
 *
 * Abweichungen von Android (Plan 2.3):
 * - Arbeit auf einer eigenen geordneten Workqueue statt auf dem DECON-
 *   kthread (SCHED_FIFO): Der Port hat keinen; seine Commits laufen auf
 *   system_dfl_wq. Die Reihenfolge sichern Sperrzähler, lock und die
 *   Commit-Abhängigkeiten des DRM-Kerns.
 * - Ausgeschaltet stellt hibernation_block() keinen Zeitgeber: Schalter 0
 *   entspricht Android ohne DT-Eigenschaft „hibernation“ (kein Objekt,
 *   nichts geplant). So bleibt das Verhalten mit 0 wie vor Schritt 4.
 * - Systemschlaf: sperren und die Arbeit abbrechen, statt einzutreten; der
 *   DRM-Master schaltet die Anzeige danach ganz ab (kein AOD unter Phosh).
 * - Kein Merker hibernation_exit im CRTC-Zustand: Er dient bei Android der
 *   Stall-Regel für den nicht blockierenden Austritt (early_wakeup) und
 *   skip_update – beides übernimmt der Port nicht (Plan Schritt 7).
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/moduleparam.h>
#include <linux/seq_file.h>

#include <drm/drm_atomic.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_modeset_lock.h>

#include "gs101_drm.h"
#include "gs101_hiber.h"

/* Androids HIBERNATION_ENTRY_MIN_TIME_MS: fester Wert, keine Versuchsreihen */
#define GS101_HIBER_MS	50

/*
 * Schalter gs101_drm.hibernation (Vorgabe 0). Umschalten wie Androids
 * debugfs „hibernation“ (exynos_drm_debug.c): 0 = sperren, austreten,
 * aus; 1 = an, sperren; danach entsperren und den Zeitgeber stellen.
 * gs101_hiber_inst ist die gestartete Instanz (DECON0); beides unter
 * kernel_param_lock, den der Kern auch beim Schreiben über sysfs hält.
 */
static bool gs101_hiber_param;
static struct gs101_hiber *gs101_hiber_inst;

/* Schalter gs101_drm.hibernation gesetzt? (Messhilfe ulps-probe sperrt sich dann) */
bool gs101_hiber_switch_on(void)
{
	return READ_ONCE(gs101_hiber_param);
}

static bool gs101_hiber_enabled(struct gs101_hiber *h)
{
	/*
	 * Androids is_hibernation_enabled (der Port ist immer im Command-Mode);
	 * dazu sperren die Notschalter decon_keep und dsim_keep (Plan Schritt 4)
	 */
	return READ_ONCE(h->enabled) && !READ_ONCE(gs101_decon_keep) &&
	       !READ_ONCE(gs101_dsim_keep);
}

static enum gs101_hiber_try gs101_hiber_state(struct gs101_hiber *h)
{
	return gs101_hiber_try(gs101_hiber_enabled(h), atomic_read(&h->block_cnt),
			       READ_ONCE(*h->decon_state));
}

static void gs101_hiber_schedule(struct gs101_hiber *h)
{
	mod_delayed_work(h->wq, &h->dwork, msecs_to_jiffies(GS101_HIBER_MS));
}

/* hibernation_block: sperren und den Zeitgeber auf +50 ms stellen */
int gs101_hiber_block(struct gs101_hiber *h)
{
	int n = atomic_inc_return(&h->block_cnt);

	if (gs101_hiber_enabled(h))
		gs101_hiber_schedule(h);
	return n;
}

static void gs101_hiber_unblock(struct gs101_hiber *h)
{
	WARN_ON(!atomic_add_unless(&h->block_cnt, -1, 0));
}

/* hibernation_unblock_enter: entsperren, und sperrt nichts mehr, Zeitgeber +50 ms */
void gs101_hiber_unblock_enter(struct gs101_hiber *h)
{
	gs101_hiber_unblock(h);
	if (gs101_hiber_state(h) == GS101_HIBER_TRY_ENTER)
		gs101_hiber_schedule(h);
}

/*
 * exynos_crtc_self_refresh_update: Eintritt (@enable) bzw. Austritt per
 * Atomic-Commit, nur wenn alle Connectoren self_refresh_aware sind.
 */
static int gs101_hiber_sr_update(struct gs101_hiber *h, bool enable, bool nonblock)
{
	struct drm_crtc *crtc = h->crtc;
	struct drm_device *dev = crtc->dev;
	struct drm_connector_state *conn_state;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_crtc_state *crtc_state;
	struct drm_atomic_commit *state;
	struct drm_connector *conn;
	int i, ret = 0;

	drm_modeset_acquire_init(&ctx, 0);
	state = drm_atomic_commit_alloc(dev);
	if (!state) {
		ret = -ENOMEM;
		goto out_drop_locks;
	}
retry:
	state->acquire_ctx = &ctx;
	crtc_state = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto out;
	}
	if (!crtc_state->enable) {
		ret = -ENOTCONN;
		goto out;
	}
	/* schon im gewünschten Zustand (Software-Zustand, unter der CRTC-Sperre) */
	if (crtc->state->active == !enable)
		goto out;
	/*
	 * Austritt nur aus dem Self-Refresh: gs101_hiber_block_exit versucht ihn
	 * auch ohne DECON-Zustand HIBERNATION (siehe dort) und darf ein per
	 * DPMS ausgeschaltetes Display (active 0, kein Self-Refresh) nicht
	 * einschalten. Android braucht das nicht, es ruft den Austritt nur bei
	 * DECON in der Hibernation.
	 */
	if (!enable && !crtc->state->self_refresh_active)
		goto out;
	crtc_state->active = !enable;
	crtc_state->self_refresh_active = enable;
	ret = drm_atomic_add_affected_connectors(state, crtc);
	if (ret)
		goto out;
	for_each_new_connector_in_state(state, conn, conn_state, i)
		if (!conn_state->self_refresh_aware)
			goto out;
	ret = nonblock ? drm_atomic_nonblocking_commit(state) : drm_atomic_commit(state);
out:
	if (ret == -EDEADLK) {
		drm_atomic_commit_clear(state);
		ret = drm_modeset_backoff(&ctx);
		if (!ret)
			goto retry;
	}
	drm_atomic_commit_put(state);
out_drop_locks:
	drm_modeset_drop_locks(&ctx);
	drm_modeset_acquire_fini(&ctx);
	return ret;
}

/*
 * Androids exynos_hibernation_check: keine Kamera in Betrieb (gs101/Oriole
 * hat kein Kind „camera-operation“ im DECON-Knoten → nie) und kein
 * DQE-Dimmen (Port ohne DQE). Bleibt als Stelle für spätere Bedingungen.
 */
static bool gs101_hiber_check(struct gs101_hiber *h)
{
	return true;
}

/* _exynos_hibernation_run */
static int gs101_hiber_run(struct gs101_hiber *h, bool nonblock)
{
	unsigned long flags;
	int rc = 0;

	guard(mutex)(&h->lock);
	switch (gs101_hiber_state(h)) {
	case GS101_HIBER_TRY_BUSY:
		spin_lock_irqsave(&h->stat_lock, flags);
		h->blocked++;
		spin_unlock_irqrestore(&h->stat_lock, flags);
		return -EBUSY;
	case GS101_HIBER_TRY_SKIP:
		return 0;
	case GS101_HIBER_TRY_ENTER:
		break;
	}
	if (!gs101_hiber_check(h))
		return -EAGAIN;

	gs101_hiber_block(h);
	rc = gs101_hiber_sr_update(h, true, nonblock);
	gs101_hiber_unblock(h);

	if (!rc || rc == -ENOTCONN)
		return rc;
	spin_lock_irqsave(&h->stat_lock, flags);
	if (rc == -EBUSY) {
		/* Android: „aborted due to normal commit pending“ */
		h->busy++;
	} else {
		h->errors++;
		h->last_err = rc;
	}
	spin_unlock_irqrestore(&h->stat_lock, flags);
	if (rc != -EBUSY)
		dev_warn_ratelimited(h->crtc->dev->dev, "Hibernation: Eintritt gescheitert (%d)\n",
				     rc);
	return rc;
}

/* exynos_hibernation_handler */
static void gs101_hiber_work(struct work_struct *work)
{
	struct gs101_hiber *h = container_of(to_delayed_work(work), struct gs101_hiber,
					     dwork);

	if (gs101_hiber_run(h, true) == -EAGAIN)
		gs101_hiber_schedule(h);
}

/*
 * exynos_hibernation_cancel/hibernation_block_sync: sperren, laufende
 * Eintrittsarbeit abbrechen bzw. abwarten.
 */
static void gs101_hiber_cancel(struct gs101_hiber *h)
{
	gs101_hiber_block(h);
	cancel_delayed_work_sync(&h->dwork);
	gs101_hiber_unblock(h);
}

/*
 * hibernation_block_exit: sperren, Arbeit abbrechen und – ist die
 * Hibernation eingeschaltet – synchron austreten. Nie unter Modeset-Sperren
 * oder aus einem Commit aufrufen: Der Austritt ist ein blockierender Commit,
 * und das Abbrechen wartet auf eine Arbeit, die selbst Sperren nimmt.
 *
 * Abweichung: Android tritt nur aus, wenn der DECON schon im Zustand
 * HIBERNATION steht. Hat die Arbeit den Eintritts-Commit aber eben erst
 * nicht blockierend abgeschickt, steht der Self-Refresh nur im
 * Software-Zustand, und der Eintritt käme nach der Sperre noch. Darum hier
 * immer den Austritts-Commit versuchen: gs101_hiber_sr_update prüft unter
 * der CRTC-Sperre den Software-Zustand und tut bei „aktiv“ nichts, sonst
 * wartet der blockierende Commit auf den Eintritt und tritt gleich aus.
 * Das macht den Rückfall „Schalter 0“ verlässlich.
 */
void gs101_hiber_block_exit(struct gs101_hiber *h)
{
	int ret;

	gs101_hiber_block(h);
	if (!gs101_hiber_enabled(h))
		return;
	gs101_hiber_cancel(h);
	ret = gs101_hiber_sr_update(h, false, false);
	if (ret && ret != -ENOTCONN)
		dev_warn(h->crtc->dev->dev, "Hibernation: Austritt gescheitert (%d)\n", ret);
}

/*
 * Systemschlaf (Abweichung zu exynos_hibernation_suspend, Plan 2.3): nur
 * sperren und die Eintrittsarbeit abbrechen; die Anzeige schaltet danach
 * drm_mode_config_helper_suspend ganz ab, auch aus dem Self-Refresh.
 */
void gs101_hiber_suspend(struct gs101_hiber *h)
{
	gs101_hiber_block(h);
	cancel_delayed_work_sync(&h->dwork);
}

void gs101_hiber_resume(struct gs101_hiber *h)
{
	gs101_hiber_unblock_enter(h);
}

/* Schalter umlegen wie Androids hibernation_write (exynos_drm_debug.c) */
static void gs101_hiber_set_enabled(struct gs101_hiber *h, bool en)
{
	if (!en) {
		/* erst austreten, dann ausschalten */
		gs101_hiber_block_exit(h);
		WRITE_ONCE(h->enabled, false);
	} else {
		/* einschalten und sperren, damit unblock_enter den Zeitgeber stellt */
		WRITE_ONCE(h->enabled, true);
		gs101_hiber_block(h);
	}
	gs101_hiber_unblock_enter(h);
}

static int gs101_hiber_param_set(const char *val, const struct kernel_param *kp)
{
	bool en;
	int ret = kstrtobool(val, &en);

	if (ret)
		return ret;
	*(bool *)kp->arg = en;
	if (gs101_hiber_inst)
		gs101_hiber_set_enabled(gs101_hiber_inst, en);
	return 0;
}

static const struct kernel_param_ops gs101_hiber_param_ops = {
	.set = gs101_hiber_param_set,
	.get = param_get_bool,
};
module_param_cb(hibernation, &gs101_hiber_param_ops, &gs101_hiber_param, 0644);
MODULE_PARM_DESC(hibernation, "Anzeige-Hibernation wie Android: DECON aus und DSIM in ULPS nach 50 ms Stillstand (Hibernation-Plan Schritt 4, 0 = aus, wie vorher)");

/*
 * Ein-/Austritt aus dem inneren Commit-Tail (gs101_drm_drv.c): @t0..@t1 =
 * Abschalten und Einschalten der Ausgänge (DECON-Stopp/Init, Domänen,
 * ULPS-Austritt; der ULPS-Eintritt folgt asynchron nach dem Autosuspend).
 */
void gs101_hiber_note(struct gs101_hiber *h, bool old_sr, bool new_sr,
		      bool new_active, ktime_t t0, ktime_t t1)
{
	unsigned long flags;

	if (old_sr == new_sr)
		return;
	spin_lock_irqsave(&h->stat_lock, flags);
	if (new_sr) {
		h->entries++;
		h->last_enter_us = ktime_us_delta(t1, t0);
		h->entered = t1;
		h->in_sr = true;
	} else {
		if (h->in_sr)
			h->total_us += ktime_us_delta(t0, h->entered);
		h->in_sr = false;
		if (new_active) {
			h->exits++;
			h->last_exit_us = ktime_us_delta(t1, t0);
		} else {
			h->exits_off++;
		}
	}
	spin_unlock_irqrestore(&h->stat_lock, flags);
}

static int gs101_hiber_show(struct seq_file *s, void *unused)
{
	static const char * const was[] = {
		[GS101_HIBER_TRY_ENTER] = "frei",
		[GS101_HIBER_TRY_BUSY] = "gesperrt",
		[GS101_HIBER_TRY_SKIP] = "DECON läuft nicht",
	};
	struct gs101_hiber *h = s->private;
	unsigned long flags;
	u64 total;
	bool in;

	/* erste Zeile wie Androids debugfs „hibernation“ */
	seq_printf(s, "%s, block_cnt(%d)\n", READ_ONCE(h->enabled) ? "enabled" : "disabled",
		   atomic_read(&h->block_cnt));
	seq_printf(s, "Schalter        %s%s\n", READ_ONCE(h->enabled) ? "an" : "aus",
		   READ_ONCE(gs101_decon_keep) || READ_ONCE(gs101_dsim_keep) ?
		   " (gesperrt: decon_keep/dsim_keep)" : "");
	seq_printf(s, "Eintritt        %s\n", was[gs101_hiber_state(h)]);
	spin_lock_irqsave(&h->stat_lock, flags);
	in = h->in_sr;
	total = h->total_us + (in ? ktime_us_delta(ktime_get(), h->entered) : 0);
	seq_printf(s, "Zustand         %s\n", in ? "in Hibernation" : "aktiv");
	seq_printf(s, "Eintritte       %u\n", h->entries);
	seq_printf(s, "Austritte       %u (dazu %u× ganz aus)\n", h->exits, h->exits_off);
	seq_printf(s, "EBUSY-Abbrüche  %u (Commit offen)\n", h->busy);
	seq_printf(s, "gesperrt        %u (Versuche bei Sperre)\n", h->blocked);
	seq_printf(s, "Fehler          %u (zuletzt %d)\n", h->errors, h->last_err);
	seq_printf(s, "Zeit in Hib.    %llu ms\n", total / 1000);
	seq_printf(s, "letzter Eintritt %lld µs\n", h->last_enter_us);
	seq_printf(s, "letzter Austritt %lld µs\n", h->last_exit_us);
	spin_unlock_irqrestore(&h->stat_lock, flags);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs101_hiber);

/* devm: debugfs weg, Arbeit abbrechen (vor der Workqueue, devm rückwärts) */
static void gs101_hiber_release(void *data)
{
	struct gs101_hiber *h = data;

	debugfs_remove(h->file);
	WRITE_ONCE(h->enabled, false);
	cancel_delayed_work_sync(&h->dwork);
}

/* exynos_hibernation_register (DECON-Probe); @decon_state: Zustand des DECON */
int gs101_hiber_init(struct gs101_hiber *h, struct device *dev,
		     const enum gs101_decon_state *decon_state)
{
	int ret;

	h->decon_state = decon_state;
	atomic_set(&h->block_cnt, 0);
	spin_lock_init(&h->stat_lock);
	ret = devm_mutex_init(dev, &h->lock);
	if (ret)
		return ret;
	h->wq = devm_alloc_ordered_workqueue(dev, "gs101-hiber", 0);
	if (!h->wq)
		return -ENOMEM;
	INIT_DELAYED_WORK(&h->dwork, gs101_hiber_work);
	h->file = debugfs_create_file("hibernation", 0444, gs101_debugfs_root, h,
				      &gs101_hiber_fops);
	return devm_add_action_or_reset(dev, gs101_hiber_release, h);
}

/*
 * Nach drm_dev_register (gs101_drm_drv.c): erst dann darf die Arbeit
 * committen. Übernimmt den Schalter (Kernel-Zeile oder vor dem Binden
 * gesetzt); ist er an, wie beim Umschalten sperren und entsperren.
 */
void gs101_hiber_start(struct gs101_hiber *h)
{
	kernel_param_lock(THIS_MODULE);
	gs101_hiber_inst = h;
	WRITE_ONCE(h->enabled, false);
	if (READ_ONCE(gs101_hiber_param))
		gs101_hiber_set_enabled(h, true);
	kernel_param_unlock(THIS_MODULE);
	dev_info(h->crtc->dev->dev, "Hibernation %s (Schalter gs101_drm.hibernation)\n",
		 READ_ONCE(h->enabled) ? "an" : "aus");
}

/* Vor drm_dev_unregister: Schalter abkoppeln, nichts mehr planen */
void gs101_hiber_stop(struct gs101_hiber *h)
{
	kernel_param_lock(THIS_MODULE);
	gs101_hiber_inst = NULL;
	WRITE_ONCE(h->enabled, false);
	kernel_param_unlock(THIS_MODULE);
	cancel_delayed_work_sync(&h->dwork);
}

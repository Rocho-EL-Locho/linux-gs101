// SPDX-License-Identifier: GPL-2.0-only
/*
 * Display hibernation like Android's exynos_drm_hibernation.c: if the
 * frame stands still for 50 ms without anything blocking, the controller
 * itself sends an atomic commit with active = 0 and self_refresh_active = 1.
 * DECON and DSIM then take their self-refresh branches (gs101_decon.c,
 * gs101_dsim.c): the DECON stops and drops its reference, the DSIM goes into
 * ULPS via runtime PM, the panel keeps showing its frame buffer. Any
 * following commit triggers the exit; the DRM core takes care of that
 * (duplicating sets active to effectively_active). For userspace the display
 * stays on.
 *
 * Who blocks: CRTC atomic_check (only pushes the timer), the outer
 * commit tail (gs101_drm_drv.c), the recovery (gs101_dsim.c), system
 * sleep and the switch. Plan: Pixel6 repo,
 * docs/phase5/2026-11-25-decon-hibernation-plan.md, step 4.
 *
 * Deviations from Android (plan 2.3):
 * - Work on an own ordered workqueue instead of the DECON kthread
 *   (SCHED_FIFO): the port has none; its commits run on
 *   system_dfl_wq. Ordering is ensured by the block counter, lock and the
 *   commit dependencies of the DRM core.
 * - When disabled, hibernation_block() arms no timer: switch 0
 *   corresponds to Android without the DT property "hibernation" (no object,
 *   nothing scheduled). So the behaviour with 0 stays as before step 4.
 * - System sleep: block and cancel the work instead of entering; the
 *   DRM master then switches the display fully off (no AOD under Phosh).
 * - No hibernation_exit flag in the CRTC state: on Android it serves the
 *   stall rule for the non-blocking exit (early_wakeup) and
 *   skip_update - the port adopts neither (plan step 7).
 *
 * Local for the Pixel 6, not for upstream.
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
 * Switch gs101_drm.hibernation (default 0). Toggling like Android's
 * debugfs "hibernation" (exynos_drm_debug.c): 0 = block, exit,
 * off; 1 = on, block; then unblock and arm the timer.
 * gs101_hiber_inst is the started instance (DECON0); both under
 * kernel_param_lock, which the core also holds when writing via sysfs.
 */
static bool gs101_hiber_param;
static struct gs101_hiber *gs101_hiber_inst;

/* switch gs101_drm.hibernation set? (measuring aid ulps-probe then refuses) */
bool gs101_hiber_switch_on(void)
{
	return READ_ONCE(gs101_hiber_param);
}

static bool gs101_hiber_enabled(struct gs101_hiber *h)
{
	/*
	 * Android's is_hibernation_enabled (the port is always in command mode);
	 * in addition the kill switches decon_keep and dsim_keep block (plan step 4)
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

/* hibernation_block: block and set the timer to +50 ms */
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

/* hibernation_unblock_enter: unblock, and if nothing blocks any more, timer +50 ms */
void gs101_hiber_unblock_enter(struct gs101_hiber *h)
{
	gs101_hiber_unblock(h);
	if (gs101_hiber_state(h) == GS101_HIBER_TRY_ENTER)
		gs101_hiber_schedule(h);
}

/*
 * exynos_crtc_self_refresh_update: entry (@enable) or exit via
 * atomic commit, only if all connectors are self_refresh_aware.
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
	/* already in the requested state (software state, under the CRTC lock) */
	if (crtc->state->active == !enable)
		goto out;
	/*
	 * Exit only from self refresh: gs101_hiber_block_exit also tries it
	 * without DECON state HIBERNATION (see there) and must not switch on a
	 * display that was switched off via DPMS (active 0, no self refresh).
	 * Android does not need this, it only calls the exit with the
	 * DECON in hibernation.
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
 * Android's exynos_hibernation_check: no camera in operation (gs101/Oriole
 * has no child "camera-operation" in the DECON node → never) and no
 * DQE dimming (port without DQE). Kept as the place for later conditions.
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
		/* Android: "aborted due to normal commit pending" */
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
 * hibernation_block_exit: block, cancel the work and - if hibernation
 * is enabled - exit synchronously. Never call under modeset locks
 * or from a commit: the exit is a blocking commit, and cancelling
 * waits for a work that takes locks itself.
 *
 * Deviation: Android only exits if the DECON is already in state
 * HIBERNATION. But if the work has only just sent the entry commit
 * non-blocking, the self refresh exists only in the software state, and
 * the entry would still come after the block. Therefore always try the
 * exit commit here: gs101_hiber_sr_update checks the software state under
 * the CRTC lock and does nothing if "active", otherwise the blocking commit
 * waits for the entry and exits right away.
 * This makes the fallback "switch 0" reliable.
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
 * System sleep (deviation from exynos_hibernation_suspend, plan 2.3): only
 * block and cancel the entry work; afterwards
 * drm_mode_config_helper_suspend switches the display fully off, also from
 * self refresh.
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
		/* exit first, then switch off */
		gs101_hiber_block_exit(h);
		WRITE_ONCE(h->enabled, false);
	} else {
		/* switch on and block, so that unblock_enter arms the timer */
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
 * Entry/exit from the inner commit tail (gs101_drm_drv.c): @t0..@t1 =
 * disabling and enabling of the outputs (DECON stop/init, domains,
 * ULPS exit; the ULPS entry follows asynchronously after autosuspend).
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

	/* first line like Android's debugfs "hibernation" */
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

/* devm: remove debugfs, cancel work (before the workqueue, devm in reverse) */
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
 * After drm_dev_register (gs101_drm_drv.c): only then may the work
 * commit. Takes over the switch (kernel command line or set before
 * bind); if it is on, block and unblock as when toggling.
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

/* Before drm_dev_unregister: detach the switch, schedule nothing more */
void gs101_hiber_stop(struct gs101_hiber *h)
{
	kernel_param_lock(THIS_MODULE);
	gs101_hiber_inst = NULL;
	WRITE_ONCE(h->enabled, false);
	kernel_param_unlock(THIS_MODULE);
	cancel_delayed_work_sync(&h->dwork);
}

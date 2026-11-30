/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Hibernation der Anzeige (DRM-Self-Refresh) nach Androids
 * exynos_drm_hibernation.h. Plan: Pixel6-Repo,
 * docs/phase5/2026-11-25-decon-hibernation-plan.md, Schritt 4.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __GS101_HIBER_H__
#define __GS101_HIBER_H__

#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "gs101_hw.h"

struct dentry;
struct device;
struct drm_atomic_commit;
struct drm_crtc;

struct gs101_hiber {
	struct drm_crtc *crtc;
	const enum gs101_decon_state *decon_state;	/* gs101_decon.c */
	atomic_t block_cnt;
	struct mutex lock;		/* Eintrittsversuch (Android: hiber->lock) */
	struct workqueue_struct *wq;	/* geordnet; Android: DECON-kthread */
	struct delayed_work dwork;
	bool enabled;			/* Schalter gs101_drm.hibernation */
	struct dentry *file;
	/* debugfs „hibernation“, unter stat_lock */
	spinlock_t stat_lock;
	unsigned int entries;		/* Eintritte (Commit mit Self-Refresh fertig) */
	unsigned int exits;		/* Austritte in „an“ */
	unsigned int exits_off;		/* aus der Hibernation ganz aus */
	unsigned int busy;		/* Eintritts-Commit -EBUSY (normaler Commit offen) */
	unsigned int blocked;		/* Versuch bei Sperre und laufendem DECON */
	unsigned int errors;		/* andere Fehler des Eintritts-Commits */
	int last_err;
	bool in_sr;
	ktime_t entered;
	u64 total_us;
	s64 last_enter_us;
	s64 last_exit_us;
};

int gs101_hiber_init(struct gs101_hiber *h, struct device *dev,
		     const enum gs101_decon_state *decon_state);
void gs101_hiber_start(struct gs101_hiber *h);
bool gs101_hiber_switch_on(void);
void gs101_hiber_stop(struct gs101_hiber *h);

int gs101_hiber_block(struct gs101_hiber *h);
void gs101_hiber_unblock_enter(struct gs101_hiber *h);
void gs101_hiber_block_exit(struct gs101_hiber *h);
void gs101_hiber_suspend(struct gs101_hiber *h);
void gs101_hiber_resume(struct gs101_hiber *h);
void gs101_hiber_note(struct gs101_hiber *h, bool old_sr, bool new_sr,
		      bool new_active, ktime_t t0, ktime_t t1);

/* gs101_decon.c */
struct gs101_hiber *gs101_decon_hiber(struct drm_crtc *crtc);

#endif

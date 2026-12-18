/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung S6E3FC3 (Pixel 6): panel refresh rate for the display driver
 * gs101-drm. The DRM core's panel bridge does not pass mode_set on;
 * therefore gs101-drm calls the panel driver directly (Plan 5e.1, section 4.2,
 * way B).
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __PANEL_SAMSUNG_S6E3FC3_H__
#define __PANEL_SAMSUNG_S6E3FC3_H__

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct drm_panel;

/*
 * Idle drop (Plan 5e.1, 1.7 and 4.5): Android blocks switching the
 * refresh rate in the lower brightness zone
 * (config_brightnessThresholdsOfPeakRefreshRate 7 or 11 of 255, the
 * second value at no more than 30 lx). The kernel knows no ambient light,
 * hence the larger value: 11/255 ≈ 37 nit ≈ DBV 146. Up to and including
 * this brightness the panel stays at 90 Hz.
 */
#define S6E3FC3_IDLE_MIN_DBV	146

/* @dbv: last sent brightness, < 0 = unknown (then do not switch) */
static inline bool s6e3fc3_idle_dbv_ok(int dbv, int min_dbv)
{
	return dbv >= 0 && dbv > min_dbv;
}

#if IS_REACHABLE(CONFIG_DRM_PANEL_SAMSUNG_S6E3FC3)
int s6e3fc3_set_refresh(struct drm_panel *panel, unsigned int hz);
int s6e3fc3_note_refresh(struct drm_panel *panel, unsigned int hz);
int s6e3fc3_idle_lower(struct drm_panel *panel, int min_dbv, bool *dark);
int s6e3fc3_get_refresh(struct drm_panel *panel, unsigned int *hz,
			unsigned int *hz_sent);
#else
static inline int s6e3fc3_set_refresh(struct drm_panel *panel, unsigned int hz)
{
	return -ENODEV;
}

static inline int s6e3fc3_note_refresh(struct drm_panel *panel, unsigned int hz)
{
	return -ENODEV;
}

static inline int s6e3fc3_idle_lower(struct drm_panel *panel, int min_dbv, bool *dark)
{
	*dark = false;
	return -ENODEV;
}

static inline int s6e3fc3_get_refresh(struct drm_panel *panel, unsigned int *hz,
				      unsigned int *hz_sent)
{
	return -ENODEV;
}
#endif

#endif

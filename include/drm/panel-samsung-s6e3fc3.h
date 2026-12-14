/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung S6E3FC3 (Pixel 6): Bildrate des Panels für den Anzeigetreiber
 * gs101-drm. Die Panel-Bridge des DRM-Kerns reicht kein mode_set weiter;
 * darum ruft gs101-drm den Panel-Treiber direkt (Plan 5e.1, Abschnitt 4.2,
 * Weg B).
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __PANEL_SAMSUNG_S6E3FC3_H__
#define __PANEL_SAMSUNG_S6E3FC3_H__

#include <linux/errno.h>
#include <linux/kconfig.h>

struct drm_panel;

#if IS_REACHABLE(CONFIG_DRM_PANEL_SAMSUNG_S6E3FC3)
int s6e3fc3_set_refresh(struct drm_panel *panel, unsigned int hz);
int s6e3fc3_get_refresh(struct drm_panel *panel, unsigned int *hz,
			unsigned int *hz_sent);
#else
static inline int s6e3fc3_set_refresh(struct drm_panel *panel, unsigned int hz)
{
	return -ENODEV;
}

static inline int s6e3fc3_get_refresh(struct drm_panel *panel, unsigned int *hz,
				      unsigned int *hz_sent)
{
	return -ENODEV;
}
#endif

#endif

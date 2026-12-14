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
#include <linux/types.h>

struct drm_panel;

/*
 * Leerlauf-Absenkung (Plan 5e.1, 1.7 und 4.5): Android sperrt das Umschalten
 * der Bildrate in der unteren Helligkeitszone
 * (config_brightnessThresholdsOfPeakRefreshRate 7 bzw. 11 von 255, der
 * zweite Wert bei höchstens 30 lx). Der Kernel kennt kein Umgebungslicht,
 * darum der größere Wert: 11/255 ≈ 37 nit ≈ DBV 146. Bis einschließlich
 * dieser Helligkeit bleibt das Panel bei 90 Hz.
 */
#define S6E3FC3_IDLE_MIN_DBV	146

/* @dbv: zuletzt gesendete Helligkeit, < 0 = unbekannt (dann nicht umschalten) */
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

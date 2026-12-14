/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MAX77759-Fuel-Gauge (Maxim "M5"): Akkumodell wie Android (lokal, Pixel 6).
 */
#ifndef _MAX77759_FG_MODEL_H
#define _MAX77759_FG_MODEL_H

#include <linux/kconfig.h>

struct device;
struct regmap;

/* Stufen des Schalters max17042_battery.gs101_modell */
#define MAX77759_FG_MODELL_AUS		0	/* wie r296: nichts lesen, kein debugfs */
#define MAX77759_FG_MODELL_LESEN	1	/* Erkennung und debugfs, nur lesend */
#define MAX77759_FG_MODELL_LADEN	2	/* selbsttätig laden (ab Schritt 4) */

#if IS_ENABLED(CONFIG_BATTERY_MAX77759_FG_MODEL)
int max77759_fg_model_probe(struct device *dev, struct regmap *map,
			    unsigned int r_sns, int stufe, int batt_id_zwang);
#else
static inline int max77759_fg_model_probe(struct device *dev,
					  struct regmap *map,
					  unsigned int r_sns, int stufe,
					  int batt_id_zwang)
{
	return 0;
}
#endif

#endif /* _MAX77759_FG_MODEL_H */

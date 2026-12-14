/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MAX77759-Fuel-Gauge (Maxim "M5"): Akkumodell wie Android (lokal, Pixel 6).
 */
#ifndef _MAX77759_FG_MODEL_H
#define _MAX77759_FG_MODEL_H

#include <linux/kconfig.h>

struct device;
struct mutex;
struct regmap;

/**
 * struct max77759_fg_model_wirt - Anbindung an den Treiber des Messchips
 * @sperre: Sperre, die der Treiber in get_property/set_property und im
 *	IRQ-Handler nimmt (Androids model_lock). Das Modell hält sie, solange
 *	es lädt oder den Chip zurücksetzt, damit kein Zwischenwert
 *	(RepCap = 0) nach außen kommt.
 * @chip_neu: unter @sperre, nachdem das Modell geladen (@modell = true) oder
 *	der Chip zurückgesetzt wurde (false): TaskPeriod neu lesen, nach dem
 *	Reset Kapazität und Alarme wie beim Start einrichten.
 * @geaendert: ohne Sperre danach (power_supply_changed).
 * @ctx: Zeiger für beide Rückrufe.
 */
struct max77759_fg_model_wirt {
	struct mutex *sperre;
	void (*chip_neu)(void *ctx, bool modell);
	void (*geaendert)(void *ctx);
	void *ctx;
};

/* Stufen des Schalters max17042_battery.gs101_modell */
#define MAX77759_FG_MODELL_AUS		0	/* wie r296: nichts lesen, kein debugfs */
#define MAX77759_FG_MODELL_LESEN	1	/* Erkennung, debugfs, Laden nur von Hand */
#define MAX77759_FG_MODELL_LADEN	2	/* selbsttätig laden (ab Schritt 4) */

#if IS_ENABLED(CONFIG_BATTERY_MAX77759_FG_MODEL)
int max77759_fg_model_probe(struct device *dev, struct regmap *map,
			    unsigned int r_sns, int stufe, int batt_id_zwang,
			    const struct max77759_fg_model_wirt *wirt);
bool max77759_fg_model_im_chip(struct regmap *map);
#else
static inline int max77759_fg_model_probe(struct device *dev,
					  struct regmap *map,
					  unsigned int r_sns, int stufe,
					  int batt_id_zwang,
					  const struct max77759_fg_model_wirt *wirt)
{
	return 0;
}

static inline bool max77759_fg_model_im_chip(struct regmap *map)
{
	return false;
}
#endif

#endif /* _MAX77759_FG_MODEL_H */

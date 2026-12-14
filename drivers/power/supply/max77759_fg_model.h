/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MAX77759-Fuel-Gauge (Maxim "M5"): Akkumodell wie Android (lokal, Pixel 6).
 */
#ifndef _MAX77759_FG_MODEL_H
#define _MAX77759_FG_MODEL_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device;
struct mutex;
struct regmap;

struct max77759_fg_model;

/* Stand des Chips, den das Modell dem Treiber über chip_neu meldet */
#define MAX77759_FG_CHIP_MODELL	0	/* Modell steht im Chip (geladen oder vorgefunden) */
#define MAX77759_FG_CHIP_RESET	1	/* kein Modell: Kapazität, Alarme wie Mainline */
#define MAX77759_FG_CHIP_WARTET	2	/* Einschaltwerte, das Modell wird gleich geladen */

/**
 * struct max77759_fg_model_wirt - Anbindung an den Treiber des Messchips
 * @sperre: Sperre, die der Treiber in get_property/set_property und im
 *	IRQ-Handler nimmt (Androids model_lock). Das Modell hält sie, solange
 *	es lädt oder den Chip zurücksetzt, damit kein Zwischenwert
 *	(RepCap = 0) nach außen kommt.
 * @chip_neu: unter @sperre, sobald sich der Stand des Chips geändert hat
 *	(MAX77759_FG_CHIP_*): TaskPeriod neu lesen; bei _RESET Kapazität und
 *	Alarme wie Mainline einrichten (auch als Rückfall, wenn es kein
 *	Modell gibt).
 * @geaendert: ohne Sperre danach (power_supply_changed).
 * @ctx: Zeiger für beide Rückrufe.
 * @speichern: Schalter gs101_speichern (MAX77759_FG_SPEICHERN_*), zur
 *	Laufzeit änderbar; NULL = nie schreiben.
 */
struct max77759_fg_model_wirt {
	struct mutex *sperre;
	void (*chip_neu)(void *ctx, int zustand);
	void (*geaendert)(void *ctx);
	void *ctx;
	const int *speichern;
};

/* Stufen des Schalters max17042_battery.gs101_modell */
#define MAX77759_FG_MODELL_AUS		0	/* wie r296: nichts lesen, kein debugfs */
#define MAX77759_FG_MODELL_LESEN	1	/* Erkennung, debugfs, Laden nur von Hand */
#define MAX77759_FG_MODELL_LADEN	2	/* selbsttätig wie Android */

/* Stufen des Schalters max17042_battery.gs101_speichern (Pack-EEPROM) */
#define MAX77759_FG_SPEICHERN_NIE	0
#define MAX77759_FG_SPEICHERN_HAND	1	/* nur debugfs max77759-fg/speichern */
#define MAX77759_FG_SPEICHERN_SELBST	2	/* wie Android (GMSR, CNHS) */

#if IS_ENABLED(CONFIG_BATTERY_MAX77759_FG_MODEL)
struct max77759_fg_model *
max77759_fg_model_probe(struct device *dev, struct regmap *map,
			unsigned int r_sns, int stufe, int batt_id_zwang,
			const struct max77759_fg_model_wirt *wirt);
bool max77759_fg_model_im_chip(struct regmap *map);
u16 max77759_fg_model_status_clr(u16 status, u16 config);
void max77759_fg_model_status(struct max77759_fg_model *m, u16 status,
			      bool irq);
void max77759_fg_model_temp(struct max77759_fg_model *m, int temp);
int max77759_fg_model_zyklen(struct max77759_fg_model *m);
#else
static inline struct max77759_fg_model *
max77759_fg_model_probe(struct device *dev, struct regmap *map,
			unsigned int r_sns, int stufe, int batt_id_zwang,
			const struct max77759_fg_model_wirt *wirt)
{
	return NULL;
}

static inline bool max77759_fg_model_im_chip(struct regmap *map)
{
	return false;
}

static inline u16 max77759_fg_model_status_clr(u16 status, u16 config)
{
	return status;
}

static inline void max77759_fg_model_status(struct max77759_fg_model *m,
					    u16 status, bool irq)
{
}

static inline void max77759_fg_model_temp(struct max77759_fg_model *m,
					  int temp)
{
}

static inline int max77759_fg_model_zyklen(struct max77759_fg_model *m)
{
	return -ENODEV;
}
#endif

#endif /* _MAX77759_FG_MODEL_H */

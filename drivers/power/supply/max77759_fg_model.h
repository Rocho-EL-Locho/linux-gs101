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

/* Chip state that the model reports to the driver via chip_neu */
#define MAX77759_FG_CHIP_MODELL	0	/* Modell steht im Chip (geladen oder vorgefunden) */
#define MAX77759_FG_CHIP_RESET	1	/* no model: capacity, alerts as in mainline */
#define MAX77759_FG_CHIP_WARTET	2	/* power-on values, model is loaded next */

/**
 * struct max77759_fg_model_wirt - binding to the gauge driver
 * @sperre: lock that the driver takes in get_property/set_property and in
 *	the IRQ handler (Android's model_lock). The model holds it while
 *	loading or resetting the chip, so that no intermediate value
 *	(RepCap = 0) leaks out.
 * @chip_neu: under @sperre, as soon as the chip state has changed
 *	(MAX77759_FG_CHIP_*): re-read TaskPeriod; on _RESET set up capacity
 *	and alerts as in mainline (also as fallback if there is no
 *	model).
 * @geaendert: afterwards without the lock (power_supply_changed).
 * @ctx: pointer for both callbacks.
 * @speichern: switch gs101_speichern (MAX77759_FG_SPEICHERN_*), changeable
 *	at runtime; NULL = never write.
 */
struct max77759_fg_model_wirt {
	struct mutex *sperre;
	void (*chip_neu)(void *ctx, int zustand);
	void (*geaendert)(void *ctx);
	void *ctx;
	const int *speichern;
};

/* Stufen des Schalters max17042_battery.gs101_modell */
#define MAX77759_FG_MODELL_AUS		0	/* as r296: read nothing, no debugfs */
#define MAX77759_FG_MODELL_LESEN	1	/* detection, debugfs, loading only manually */
#define MAX77759_FG_MODELL_LADEN	2	/* automatic as on Android */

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

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Charge limit of the MAX77759 charger (Pixel 6, local):
 * charge_control_start_threshold and charge_control_end_threshold on the
 * battery of the fuel gauge, because user space (PowerDevil, UPower) only looks
 * for them on supplies of type "Battery".
 */
#ifndef MAX77759_LIMIT_H
#define MAX77759_LIMIT_H

#include <linux/compiler.h>
#include <linux/notifier.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct device;
struct power_supply;

/**
 * struct max77759_limit - charge limit
 * @start: as written by user space, percent; 0 = right below @end
 * @end: percent; 100 = no limit
 * @paused: battery rests because of the limit; belongs to the charging step
 * @dev: charger
 * @step: charging step of the charger, started when a threshold changes
 * @psy: battery that carries the properties, NULL until it has appeared
 * @nb: tells when the battery appears
 * @attach: adds the properties to @psy
 */
struct max77759_limit {
	int start, end;
	bool paused;
	struct device *dev;
	struct delayed_work *step;
	struct power_supply *psy;
	struct notifier_block nb;
	struct work_struct attach;
};

/**
 * max77759_limit_rests() - decide whether the battery rests
 * @l: limit
 * @soc: state of charge in percent
 *
 * Same hysteresis as chg_work_is_charging_disabled() in Google's
 * google_charger.c: at @end charging stops, and it only goes on once the
 * battery is down to @start.
 *
 * PowerDevil writes start 0 for "always charge up to the limit", so 0 cannot
 * mean "wait until the battery is empty". Like a start that is not below the
 * end, it counts as one percent below the end, which is also the distance
 * Android uses for its limit (80/79).
 *
 * Return: true if the battery must not be charged.
 */
static inline bool max77759_limit_rests(struct max77759_limit *l, int soc)
{
	int start = READ_ONCE(l->start);
	const int end = READ_ONCE(l->end);

	if (end <= 0 || end >= 100) {
		l->paused = false;
		return false;
	}
	if (start <= 0 || start >= end)
		start = end - 1;

	if (!l->paused && soc >= end)
		l->paused = true;
	else if (l->paused && soc <= start)
		l->paused = false;

	return l->paused;
}

int devm_max77759_limit_init(struct device *dev, struct max77759_limit *l,
			     struct delayed_work *step);

#endif

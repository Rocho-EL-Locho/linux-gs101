/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Charging current of the MAX77759 charger as a cooling device (Pixel 6, local),
 * like "fcc" in Google's google_charger.c.
 */
#ifndef MAX77759_COOLING_H
#define MAX77759_COOLING_H

#include <linux/types.h>
#include <linux/workqueue.h>

#define MAX77759_COOLING_MAX	8

struct device;

/**
 * struct max77759_cooling - thermal limit of the charging current
 * @ua: current per level in µA from the device tree, falling; @ua[0] is level 0
 *      and not used, level 0 means no limit
 * @levels: number of entries in @ua; as a level it means "do not charge"
 * @state: current level
 * @step: charging step of the charger, started when the level changes
 */
struct max77759_cooling {
	u32 ua[MAX77759_COOLING_MAX];
	int levels;
	unsigned long state;
	struct delayed_work *step;
};

/**
 * max77759_cooling_limit() - apply a level to the charging current
 * @c: cooling device
 * @state: level
 * @cc_ua: current of the charge table
 *
 * Return: @cc_ua or less, never more; 0 = do not charge.
 */
static inline int max77759_cooling_limit(const struct max77759_cooling *c,
					 unsigned long state, int cc_ua)
{
	if (!state || !c->levels)
		return cc_ua;
	if (state >= c->levels)
		return 0;
	return cc_ua < (int)c->ua[state] ? cc_ua : (int)c->ua[state];
}

int max77759_cooling_current(const struct max77759_cooling *c, int cc_ua);
void devm_max77759_cooling_init(struct device *dev, struct max77759_cooling *c,
				struct delayed_work *step);

#endif

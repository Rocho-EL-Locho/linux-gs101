// SPDX-License-Identifier: GPL-2.0-only
/*
 * Charging current of the MAX77759 charger as a cooling device (Pixel 6, local).
 * Follows chg_set_fcc_charge_cntl_limit() in Google's google_charger.c. Whoever
 * watches the case temperature sets the level; without that it stays 0 and
 * nothing changes.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/moduleparam.h>
#include <linux/property.h>
#include <linux/thermal.h>

#include "max77759_cooling.h"

static bool cooling = true;
module_param(cooling, bool, 0644);
MODULE_PARM_DESC(cooling, "Let the thermal framework lower the charging current (0 = ignore it)");

int max77759_cooling_current(const struct max77759_cooling *c, int cc_ua)
{
	return max77759_cooling_limit(c, READ_ONCE(cooling) ? READ_ONCE(c->state) : 0, cc_ua);
}

static int max77759_cooling_max(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct max77759_cooling *c = cdev->devdata;

	*state = c->levels;
	return 0;
}

static int max77759_cooling_get(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct max77759_cooling *c = cdev->devdata;

	*state = READ_ONCE(c->state);
	return 0;
}

static int max77759_cooling_set(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct max77759_cooling *c = cdev->devdata;

	if (state > c->levels)
		return -EINVAL;
	if (state == c->state)
		return 0;

	WRITE_ONCE(c->state, state);
	/* does nothing without a supply */
	mod_delayed_work(system_freezable_wq, c->step, 0);
	return 0;
}

static const struct thermal_cooling_device_ops max77759_cooling_ops = {
	.get_max_state = max77759_cooling_max,
	.get_cur_state = max77759_cooling_get,
	.set_cur_state = max77759_cooling_set,
};

/* Charging also works without it, so a failure is only reported */
void devm_max77759_cooling_init(struct device *dev, struct max77759_cooling *c,
				struct delayed_work *step)
{
	struct thermal_cooling_device *cdev;
	int i, n, ret;

	n = device_property_count_u32(dev, "google,thermal-mitigation");
	if (n <= 0)
		return;
	if (n < 2 || n > MAX77759_COOLING_MAX) {
		dev_warn(dev, "google,thermal-mitigation: %d values are not usable\n", n);
		return;
	}
	ret = device_property_read_u32_array(dev, "google,thermal-mitigation", c->ua, n);
	if (ret) {
		dev_warn(dev, "google,thermal-mitigation: %d\n", ret);
		return;
	}
	for (i = 1; i < n; i++) {
		if (!c->ua[i] || c->ua[i] > c->ua[i - 1] || c->ua[i] > INT_MAX) {
			dev_warn(dev, "google,thermal-mitigation does not fall\n");
			return;
		}
	}
	c->step = step;
	c->levels = n;

	cdev = devm_thermal_of_cooling_device_register(dev, 0, "fcc", c, &max77759_cooling_ops);
	if (IS_ERR(cdev))
		dev_warn(dev, "no thermal limit for charging: %pe\n", cdev);
}

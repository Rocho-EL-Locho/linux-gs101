// SPDX-License-Identifier: GPL-2.0-only
/*
 * Charge limit of the MAX77759 charger (Pixel 6, local): the standard
 * properties on the battery of the fuel gauge. The decision itself is in
 * max77759_limit.h, the charging step in max77759_charger.c applies it.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/power_supply.h>
#include <linux/property.h>

#include "max77759_limit.h"

static const enum power_supply_property max77759_limit_props[] = {
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int max77759_limit_get(struct power_supply *psy, const struct power_supply_ext *ext,
			      void *data, enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct max77759_limit *l = data;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = READ_ONCE(l->start);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = READ_ONCE(l->end);
		return 0;
	default:
		return -EINVAL;
	}
}

static int max77759_limit_set(struct power_supply *psy, const struct power_supply_ext *ext,
			      void *data, enum power_supply_property psp,
			      const union power_supply_propval *val)
{
	struct max77759_limit *l = data;

	/*
	 * User space writes the two values one after the other. In between, the
	 * start may lie above the end, so that is no error here.
	 */
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval > 100)
			return -EINVAL;
		WRITE_ONCE(l->start, val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 1 || val->intval > 100)
			return -EINVAL;
		WRITE_ONCE(l->end, val->intval);
		break;
	default:
		return -EINVAL;
	}

	/* does nothing without a supply */
	mod_delayed_work(system_freezable_wq, l->step, 0);
	return 0;
}

static int max77759_limit_writeable(struct power_supply *psy, const struct power_supply_ext *ext,
				    void *data, enum power_supply_property psp)
{
	return true;
}

static const struct power_supply_ext max77759_limit_ext = {
	.name = "max77759-charge-limit",
	.properties = max77759_limit_props,
	.num_properties = ARRAY_SIZE(max77759_limit_props),
	.get_property = max77759_limit_get,
	.set_property = max77759_limit_set,
	.property_is_writeable = max77759_limit_writeable,
};

/* The gauge is a module of its own and may appear long after the charger */
static void max77759_limit_attach(struct work_struct *work)
{
	struct max77759_limit *l = container_of(work, struct max77759_limit, attach);
	struct power_supply *psy;
	int ret;

	if (l->psy)
		return;

	psy = power_supply_get_by_reference(dev_fwnode(l->dev), "google,fuel-gauge");
	if (IS_ERR_OR_NULL(psy))
		return;

	ret = power_supply_register_extension(psy, &max77759_limit_ext, l->dev, l);
	if (ret) {
		dev_warn_once(l->dev, "no charge limit on %s: %d\n", psy->desc->name, ret);
		power_supply_put(psy);
		return;
	}
	WRITE_ONCE(l->psy, psy);
}

static int max77759_limit_notify(struct notifier_block *nb, unsigned long evt, void *data)
{
	struct max77759_limit *l = container_of(nb, struct max77759_limit, nb);

	if (evt == PSY_EVENT_PROP_CHANGED && !READ_ONCE(l->psy))
		schedule_work(&l->attach);
	return NOTIFY_OK;
}

static void max77759_limit_release(void *data)
{
	struct max77759_limit *l = data;

	power_supply_unreg_notifier(&l->nb);
	cancel_work_sync(&l->attach);
	if (l->psy) {
		power_supply_unregister_extension(l->psy, &max77759_limit_ext);
		power_supply_put(l->psy);
	}
}

/* @step must be initialized before, so that it is also stopped after the limit */
int devm_max77759_limit_init(struct device *dev, struct max77759_limit *l,
			     struct delayed_work *step)
{
	int ret;

	l->start = 0;
	l->end = 100;
	l->dev = dev;
	l->step = step;
	l->nb.notifier_call = max77759_limit_notify;
	INIT_WORK(&l->attach, max77759_limit_attach);

	ret = power_supply_reg_notifier(&l->nb);
	if (ret)
		return ret;

	schedule_work(&l->attach);
	return devm_add_action_or_reset(dev, max77759_limit_release, l);
}

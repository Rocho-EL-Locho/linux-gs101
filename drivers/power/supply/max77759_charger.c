// SPDX-License-Identifier: GPL-2.0-only
/*
 * max77759_charger.c - Battery charger driver for MAX77759 charger device.
 *
 * Copyright 2025 Google LLC.
 */

#include <linux/alarmtimer.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/linear_range.h>
#include <linux/mfd/max77759.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/seq_file.h>
#include <linux/string_choices.h>
#include <linux/workqueue.h>

#include "max77759_msc.h"
#include "max77759_cooling.h"
#include "max77759_limit.h"

/* Default values for Fast Charge Current & Float Voltage */
#define CHG_CC_DEFAULT_UA			2266770
#define CHG_FV_DEFAULT_MV			4300

#define MAX_NUM_RETRIES				3
#define PSY_WORK_RETRY_DELAY_MS			10

/*
 * Charging as on Android (Pixel 6, local): multi-step per the table of the
 * stock device tree, maximum current by battery temperature, float voltage by
 * age. Only with "google,chg-temp-limits" in the device tree; otherwise fixed
 * 4.30 V/2.27 A as upstream.
 */
static bool msc = true;
module_param(msc, bool, 0444);
MODULE_PARM_DESC(msc, "Laden wie Android in Stufen (0 = fest 4,30 V/2,27 A wie upstream)");

static bool aafv = true;
module_param(aafv, bool, 0644);
MODULE_PARM_DESC(aafv, "Endspannung mit den Ladezyklen senken (Androids Akkuschonung)");

#define MSC_NACHLADEN_SOC	95	/* DEFAULT_BATT_DRV_RL_SOC_THRESHOLD */
#define MSC_VOLL_ABSTAND_UV	50000
#define MSC_RUHE_MS		60000
#define MSC_FEHLER_MS		1000	/* CHG_WORK_ERROR_RETRY_MS */
#define MSC_FEHLER_LANG_MS	5000	/* CHG_WORK_EAGAIN_RETRY_MS */
#define MSC_SCHLAF_MS		30000

#define FOREACH_IRQ(S)			\
	S(AICL),			\
	S(CHGIN),			\
	S(CHG),				\
	S(INLIM),			\
	S(BAT_OILO),			\
	S(CHG_STA_CC),			\
	S(CHG_STA_CV),			\
	S(CHG_STA_TO),			\
	S(CHG_STA_DONE)

#define GENERATE_ENUM(e)		e
#define GENERATE_STRING(s)		#s

enum {
	FOREACH_IRQ(GENERATE_ENUM)
};

static const char *const chgr_irqs_str[] = {
	FOREACH_IRQ(GENERATE_STRING)
};

#define NUM_IRQS			ARRAY_SIZE(chgr_irqs_str)

/* Fast charge current limits (in uA) */
static const struct linear_range chgcc_limit_ranges[] = {
	LINEAR_RANGE(133330, 0x0, 0x2, 0),
	LINEAR_RANGE(200000, 0x3, 0x3C, 66670),
};

/* Charge Termination Voltage Limits (in mV) */
static const struct linear_range chg_cv_prm_ranges[] = {
	LINEAR_RANGE(3800, 0x38, 0x39, 100),
	LINEAR_RANGE(4000, 0x0, 0x32, 10),
};

/* USB input current limits (in uA) */
static const struct linear_range chgin_ilim_ranges[] = {
	LINEAR_RANGE(100000, 0x3, 0x7F, 25000),
};

struct max77759_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct regulator_dev *chgin_otg_rdev;
	struct notifier_block nb;
	struct power_supply *tcpm_psy;
	struct delayed_work psy_work;
	struct mutex retry_lock; /* Protects psy_work_retry_cnt */
	u32 psy_work_retry_cnt;
	int irqs[NUM_IRQS];
	struct mutex lock; /* protects the state below */
	enum max77759_chgr_mode mode;

	/* Charging as on Android; everything under msc_lock */
	bool msc_an;
	struct mutex msc_lock;
	struct max77759_msc msc;
	struct delayed_work msc_work;
	struct alarm msc_alarm;
	struct max77759_limit limit;	/* charge_control_*_threshold */
	struct max77759_cooling cooling;	/* limit by the thermal framework */
	struct power_supply *fg;	/* Messchip: Temperatur, Spannung, Strom */
	struct power_supply *usb_psy;	/* BC1.2 supply "usb" (maxim_bc12.c) */
	int eingang_ua;			/* input limit, 0 = no supply */
	bool neu;			/* first step after plugging in */
	bool voll;			/* fertig geladen, Akku ruht */
	int voll_soc;
	int fehler;
	int fv_mv, cc_ua;		/* zuletzt gesetzt */
	int temp, vbatt, ibatt, soc, zyklen;
	u32 dtls;
};

static inline int unlock_prot_regs(struct max77759_charger *chg, bool unlock)
{
	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_06,
				  MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT, unlock
				  ? MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT : 0);
}

static int charger_input_valid(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_INT_OK, &val);
	if (ret)
		return ret;

	/* CHG_OK is also missing when the battery only rests (full, too warm) */
	if (chg->msc_an)
		return !!(val & MAX77759_CHGR_REG_CHG_INT_CHGIN);

	return (val & MAX77759_CHGR_REG_CHG_INT_CHG) &&
		(val & MAX77759_CHGR_REG_CHG_INT_CHGIN);
}

static int get_online(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = charger_input_valid(chg);
	if (ret <= 0)
		return ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_02, &val);
	if (ret)
		return ret;

	guard(mutex)(&chg->lock);

	return (val & MAX77759_CHGR_REG_CHG_DETAILS_02_CHGIN_STS) &&
		(chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON ||
		 chg->mode == MAX77759_CHGR_MODE_BUCK_ON);
}

static int get_status(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	/* The supply powers the device, the battery rests: full or temperature */
	if (READ_ONCE(chg->mode) == MAX77759_CHGR_MODE_BUCK_ON)
		return READ_ONCE(chg->voll) ? POWER_SUPPLY_STATUS_FULL :
					      POWER_SUPPLY_STATUS_NOT_CHARGING;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
	case MAX77759_CHGR_CHG_DTLS_CC:
	case MAX77759_CHGR_CHG_DTLS_CV:
	case MAX77759_CHGR_CHG_DTLS_TO:
		return POWER_SUPPLY_STATUS_CHARGING;
	case MAX77759_CHGR_CHG_DTLS_DONE:
		return POWER_SUPPLY_STATUS_FULL;
	case MAX77759_CHGR_CHG_DTLS_TIMER_FAULT:
	case MAX77759_CHGR_CHG_DTLS_SUSP_BATT_THM:
	case MAX77759_CHGR_CHG_DTLS_OFF_WDOG_TIMER:
	case MAX77759_CHGR_CHG_DTLS_SUSP_JEITA:
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	case MAX77759_CHGR_CHG_DTLS_OFF:
		return POWER_SUPPLY_STATUS_DISCHARGING;
	default:
		break;
	}

	return POWER_SUPPLY_STATUS_UNKNOWN;
}

static int get_charge_type(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
		return POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	case MAX77759_CHGR_CHG_DTLS_CC:
	case MAX77759_CHGR_CHG_DTLS_CV:
		return POWER_SUPPLY_CHARGE_TYPE_FAST;
	case MAX77759_CHGR_CHG_DTLS_TO:
		return POWER_SUPPLY_CHARGE_TYPE_STANDARD;
	case MAX77759_CHGR_CHG_DTLS_DONE:
	case MAX77759_CHGR_CHG_DTLS_TIMER_FAULT:
	case MAX77759_CHGR_CHG_DTLS_SUSP_BATT_THM:
	case MAX77759_CHGR_CHG_DTLS_OFF_WDOG_TIMER:
	case MAX77759_CHGR_CHG_DTLS_SUSP_JEITA:
	case MAX77759_CHGR_CHG_DTLS_OFF:
		return POWER_SUPPLY_CHARGE_TYPE_NONE;
	default:
		break;
	}

	return POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
}

static int get_chg_health(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_00, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_CHGIN_DTLS, val)) {
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE:
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_MARGINAL_VOLTAGE:
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID:
		return POWER_SUPPLY_HEALTH_GOOD;
	default:
		break;
	}

	return POWER_SUPPLY_HEALTH_UNKNOWN;
}

static int get_batt_health(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_BAT_DTLS, val)) {
	case MAX77759_CHGR_BAT_DTLS_NO_BATT_CHG_SUSP:
		return POWER_SUPPLY_HEALTH_NO_BATTERY;
	case MAX77759_CHGR_BAT_DTLS_DEAD_BATTERY:
		return POWER_SUPPLY_HEALTH_DEAD;
	case MAX77759_CHGR_BAT_DTLS_BAT_CHG_TIMER_FAULT:
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OKAY:
	case MAX77759_CHGR_BAT_DTLS_BAT_ONLY_MODE:
		return POWER_SUPPLY_HEALTH_GOOD;
	case MAX77759_CHGR_BAT_DTLS_BAT_UNDERVOLTAGE:
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OVERCURRENT:
		return POWER_SUPPLY_HEALTH_OVERCURRENT;
	default:
		break;
	}

	return POWER_SUPPLY_HEALTH_UNKNOWN;
}

static int get_health(struct max77759_charger *chg)
{
	int ret;

	ret = get_online(chg);
	if (ret < 0)
		return ret;

	if (ret) {
		ret = get_chg_health(chg);
		if (ret < 0 || ret != POWER_SUPPLY_HEALTH_GOOD)
			return ret;
	}

	return get_batt_health(chg);
}

static int get_fast_charge_current(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
	ret = linear_range_get_value_array(chgcc_limit_ranges,
					   ARRAY_SIZE(chgcc_limit_ranges),
					   regval, &val);
	return ret ? ret : val;
}

static int set_fast_charge_current_limit(struct max77759_charger *chg,
					 u32 cc_max_ua)
{
	bool found;
	u32 regval;

	linear_range_get_selector_high_array(chgcc_limit_ranges,
					     ARRAY_SIZE(chgcc_limit_ranges),
					     cc_max_ua, &regval, &found);
	if (!found)
		return -EINVAL;

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02,
				  MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
}

static int get_float_voltage(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_04, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM, regval);
	ret = linear_range_get_value_array(chg_cv_prm_ranges,
					   ARRAY_SIZE(chg_cv_prm_ranges),
					   regval, &val);

	return ret ? ret : val;
}

static int set_float_voltage_limit(struct max77759_charger *chg, u32 fv_mv)
{
	u32 regval;
	bool found;

	linear_range_get_selector_high_array(chg_cv_prm_ranges,
					     ARRAY_SIZE(chg_cv_prm_ranges),
					     fv_mv, &regval, &found);
	if (!found)
		return -EINVAL;

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_04,
				  MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM,
				  regval);
}

static int get_input_current_limit(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_09, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM, regval);
	regval = umax(regval, chgin_ilim_ranges[0].min_sel);

	ret = linear_range_get_value_array(chgin_ilim_ranges,
					   ARRAY_SIZE(chgin_ilim_ranges),
					   regval, &val);

	return ret ? ret : val;
}

static int set_input_current_limit(struct max77759_charger *chg, int ilim_ua)
{
	u32 regval;

	if (ilim_ua < 0)
		return -EINVAL;

	linear_range_get_selector_within(chgin_ilim_ranges, ilim_ua, &regval);

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_09,
				  MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM,
				  regval);
}

static const enum power_supply_property max77759_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static int max77759_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *pval)
{
	struct max77759_charger *chg = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = get_online(chg);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = charger_input_valid(chg);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = get_status(chg);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = get_charge_type(chg);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ret = get_health(chg);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = get_fast_charge_current(chg);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = get_float_voltage(chg);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = get_input_current_limit(chg);
		break;
	default:
		ret = -EINVAL;
	}

	pval->intval = ret;
	return ret < 0 ? ret : 0;
}

static const struct power_supply_desc max77759_charger_desc = {
	.name = "max77759-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = max77759_charger_props,
	.num_properties = ARRAY_SIZE(max77759_charger_props),
	.get_property = max77759_charger_get_property,
};

static int __charger_set_mode(struct max77759_charger *chg,
			      enum max77759_chgr_mode mode)
{
	int ret;

	lockdep_assert_held(&chg->lock);

	if (chg->mode == mode)
		return 0;

	if (mode == MAX77759_CHGR_MODE_CHG_BUCK_ON &&
	    chg->mode == MAX77759_CHGR_MODE_BUCK_ON) {
		/* Laden fortsetzen, das Netzteil bleibt verbunden */
	} else if ((mode == MAX77759_CHGR_MODE_CHG_BUCK_ON ||
	     mode == MAX77759_CHGR_MODE_OTG_BOOST_ON) &&
	    chg->mode != MAX77759_CHGR_MODE_OFF) {
		dev_err(chg->dev, "Invalid mode transition from %d to %d\n",
			chg->mode, mode);
		return -EINVAL;
	}

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00,
				 MAX77759_CHGR_REG_CHG_CNFG_00_MODE, mode);
	if (ret)
		return ret;

	chg->mode = mode;
	return 0;
}

/*
 * Operating mode for charging. As long as the chip outputs 5 V, the regulator
 * "chgin-otg" is in charge: the end of charging (role swap) comes afterwards
 * as separate work and must not switch the 5 V off again.
 */
static int charger_set_mode(struct max77759_charger *chg,
			    enum max77759_chgr_mode mode)
{
	guard(mutex)(&chg->lock);

	if (chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON)
		return mode == MAX77759_CHGR_MODE_OFF ? 0 : -EBUSY;

	return __charger_set_mode(chg, mode);
}

static int enable_chgin_otg(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	guard(mutex)(&chg->lock);

	/* gs101_otg_bypass_enable(): 5,0 V */
	ret = regmap_write(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_11, 0);
	if (!ret)
		ret = regmap_set_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_18,
				      MAX77759_CHGR_REG_CHG_CNFG_18_OTG_V_PGM);
	if (ret)
		return ret;

	/* leaving charging is only possible via mode 0 (gs101_to_standby()) */
	if (chg->mode != MAX77759_CHGR_MODE_OTG_BOOST_ON) {
		ret = __charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
		if (ret)
			return ret;
	}

	return __charger_set_mode(chg, MAX77759_CHGR_MODE_OTG_BOOST_ON);
}

static int disable_chgin_otg(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);

	return __charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
}

static int chgin_otg_status(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);

	return chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON;
}

static const struct regulator_ops chgin_otg_reg_ops = {
	.enable = enable_chgin_otg,
	.disable = disable_chgin_otg,
	.is_enabled = chgin_otg_status,
};

static const struct regulator_desc chgin_otg_reg_desc = {
	.name = "chgin-otg",
	.of_match = of_match_ptr("chgin-otg-regulator"),
	.owner = THIS_MODULE,
	.ops = &chgin_otg_reg_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static irqreturn_t irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

/* evaluate "done" right away, the next step sees everything else */
static irqreturn_t done_irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	if (chg->msc_an)
		mod_delayed_work(system_freezable_wq, &chg->msc_work, 0);

	return irq_handler(irq, data);
}

static irqreturn_t bat_oilo_irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	dev_warn_ratelimited(chg->dev,
			     "Battery over-current threshold crossed\n");

	return irq_handler(irq, data);
}

static int max77759_init_irqhandler(struct max77759_charger *chg)
{
	struct device *dev = chg->dev;
	irq_handler_t thread_fn;
	char *name;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(chgr_irqs_str); i++) {
		ret = platform_get_irq_byname(to_platform_device(dev),
					      chgr_irqs_str[i]);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "Failed to get irq resource for %s\n",
					     chgr_irqs_str[i]);

		chg->irqs[i] = ret;
		name = devm_kasprintf(dev, GFP_KERNEL, "%s:%s", dev_name(dev),
				      chgr_irqs_str[i]);
		if (!name)
			return dev_err_probe(dev, -ENOMEM,
					     "Failed to allocate space for irqname: %s\n",
					     chgr_irqs_str[i]);

		if (i == BAT_OILO)
			thread_fn = bat_oilo_irq_handler;
		else if (i == CHG_STA_DONE)
			thread_fn = done_irq_handler;
		else
			thread_fn = irq_handler;

		ret = devm_request_threaded_irq(dev, chg->irqs[i], NULL,
						thread_fn, 0, name, chg);
		if (ret)
			return ret;
	}

	return 0;
}

static int max77759_charger_init(struct max77759_charger *chg)
{
	struct power_supply_battery_info *info;
	u32 regval, fast_chg_curr, fv;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &regval);
	if (ret)
		return ret;

	chg->mode = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, regval);
	scoped_guard(mutex, &chg->lock)
		ret = __charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	if (ret)
		return ret;

	if (power_supply_get_battery_info(chg->psy, &info)) {
		fv = CHG_FV_DEFAULT_MV;
		fast_chg_curr = CHG_CC_DEFAULT_UA;
	} else {
		fv = info->constant_charge_voltage_max_uv / 1000;
		fast_chg_curr = info->constant_charge_current_max_ua;
	}

	/* start cautiously until the first step has applied the table */
	if (chg->msc_an) {
		fv = chg->msc.p.volt[0] / 1000;
		fast_chg_curr = 500000;
	}

	ret = set_fast_charge_current_limit(chg, fast_chg_curr);
	if (ret)
		return ret;

	ret = set_float_voltage_limit(chg, fv);
	if (ret)
		return ret;

	ret = unlock_prot_regs(chg, true);
	if (ret)
		return ret;

	if (chg->msc_an) {
		/*
		 * As on Android: no safety timer (on weak supplies it aborts
		 * charging after hours) and no THM2 monitoring (b/193355117,
		 * the pin is not connected on the Pixel 6).
		 */
		ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_01,
					 MAX77759_CHGR_REG_CHG_CNFG_01_FCHGTIME, 0);
		if (!ret)
			ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_13,
						 MAX77759_CHGR_REG_CHG_CNFG_13_THM2_HW_CTRL |
						 MAX77759_CHGR_REG_CHG_CNFG_13_USB_TEMP, 0);
		if (ret)
			goto relock;
	}

	/* Disable wireless charging input */
	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_12,
				 MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL, 0);
	if (ret)
		goto relock;

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_18,
				 MAX77759_CHGR_REG_CHG_CNFG_18_WDTEN, 0);
	if (ret)
		goto relock;

	return unlock_prot_regs(chg, false);

relock:
	(void)unlock_prot_regs(chg, false);
	return ret;
}

static int msc_fg(struct max77759_charger *chg, enum power_supply_property p, int *wert)
{
	union power_supply_propval v;
	int ret = power_supply_get_property(chg->fg, p, &v);

	if (!ret)
		*wert = v.intval;
	return ret;
}

/* all measurements of a step; without them there is no charging */
static int msc_messen(struct max77759_charger *chg)
{
	int ret;

	if (!chg->fg) {
		struct power_supply *fg =
			power_supply_get_by_reference(dev_fwnode(chg->dev), "google,fuel-gauge");

		if (IS_ERR_OR_NULL(fg))
			return fg ? PTR_ERR(fg) : -EPROBE_DEFER;
		chg->fg = fg;
	}

	ret = msc_fg(chg, POWER_SUPPLY_PROP_TEMP, &chg->temp) ?:
	      msc_fg(chg, POWER_SUPPLY_PROP_VOLTAGE_NOW, &chg->vbatt) ?:
	      msc_fg(chg, POWER_SUPPLY_PROP_CURRENT_NOW, &chg->ibatt) ?:
	      msc_fg(chg, POWER_SUPPLY_PROP_CAPACITY, &chg->soc) ?:
	      regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &chg->dtls);
	if (ret)
		return ret;

	chg->dtls = FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, chg->dtls);
	/* unplausibel: lieber nicht laden als falsch */
	if (chg->vbatt < 2000000 || chg->vbatt > 4700000 || chg->temp < -400 || chg->temp > 1000)
		return -ERANGE;
	return 0;
}

static enum max77759_msc_art msc_art(u32 dtls)
{
	switch (dtls) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
		return MSC_ART_VORLADEN;
	case MAX77759_CHGR_CHG_DTLS_CC:
		return MSC_ART_SCHNELL;
	case MAX77759_CHGR_CHG_DTLS_CV:
	case MAX77759_CHGR_CHG_DTLS_TO:
		return MSC_ART_AUSLAUF;
	default:
		return MSC_ART_KEINE;
	}
}

/* cc_ua = 0: battery rests, the supply keeps powering the device (mode 4) */
static int msc_setzen(struct max77759_charger *chg, int fv_uv, int cc_ua)
{
	const int fv_mv = min(fv_uv, (int)chg->msc.p.volt[chg->msc.p.volt_n - 1]) / 1000;
	bool geaendert = false;
	int ret;

	if (!cc_ua)
		return charger_set_mode(chg, MAX77759_CHGR_MODE_BUCK_ON);

	if (fv_mv != chg->fv_mv) {
		ret = set_float_voltage_limit(chg, fv_mv);
		if (ret)
			return ret;
		chg->fv_mv = fv_mv;
		geaendert = true;
	}
	if (cc_ua != chg->cc_ua) {
		ret = set_fast_charge_current_limit(chg, min(cc_ua, 4000000));
		if (ret)
			return ret;
		chg->cc_ua = cc_ua;
		geaendert = true;
	}
	/* max77759_enable_sw_recharge(): only mode 0 leads out of "done" */
	if (geaendert && chg->dtls == MAX77759_CHGR_CHG_DTLS_DONE &&
	    chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON) {
		ret = charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
		if (ret)
			return ret;
	}
	return charger_set_mode(chg, MAX77759_CHGR_MODE_CHG_BUCK_ON);
}

/*
 * The battery is meant to rest. Ask the chip itself, the mode register is in the
 * regmap cache: the mode must have arrived, and a chip that was already resting
 * before this step must not report charging. Otherwise write the mode again.
 */
static int msc_check_rest(struct max77759_charger *chg, enum max77759_chgr_mode before)
{
	u32 val;
	int ret;

	guard(mutex)(&chg->lock);

	/* somebody else (5 V output, no supply) has switched in the meantime */
	if (chg->mode != MAX77759_CHGR_MODE_BUCK_ON)
		return 0;

	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &val);
	if (ret)
		return ret;

	val = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, val);
	if (val == MAX77759_CHGR_MODE_BUCK_ON &&
	    (before != MAX77759_CHGR_MODE_BUCK_ON || msc_art(chg->dtls) == MSC_ART_KEINE))
		return 0;

	dev_warn_ratelimited(chg->dev, "still charging (mode 0x%x, state %u), stopping again\n",
			     val, chg->dtls);
	ret = regmap_write_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00,
				MAX77759_CHGR_REG_CHG_CNFG_00_MODE, MAX77759_CHGR_MODE_BUCK_ON);
	return ret ?: -EAGAIN;
}

static void msc_work_item(struct work_struct *work)
{
	struct max77759_charger *chg = container_of(work, struct max77759_charger, msc_work.work);
	struct max77759_msc *m = &chg->msc;
	enum max77759_chgr_mode mode_alt;
	bool voll_alt;
	int ret, warte, vi_alt, cc_ua;
	bool rest;

	guard(mutex)(&chg->msc_lock);

	if (!chg->eingang_ua)
		return;

	mode_alt = chg->mode;
	voll_alt = chg->voll;

	ret = msc_messen(chg);
	if (ret) {
		if (!chg->fehler++)
			dev_warn(chg->dev, "Laden: keine Akkuwerte (%d), Akku ruht bis dahin\n", ret);
		msc_setzen(chg, 0, 0);
		mod_delayed_work(system_freezable_wq, &chg->msc_work,
				 msecs_to_jiffies(chg->fehler < 30 ? MSC_FEHLER_MS :
							MSC_FEHLER_LANG_MS));
		return;
	}
	chg->fehler = 0;

	if (chg->neu) {
		int abzug = 0;

		/*
		 * The battery model only provides cycles after it has started (gauge
		 * as a module, ~15 s). Until then the largest aging deduction applies.
		 */
		ret = msc_fg(chg, POWER_SUPPLY_PROP_CYCLE_COUNT, &chg->zyklen);
		if (aafv)
			abzug = max77759_msc_aafv(&m->p, ret ? INT_MAX : chg->zyklen);
		max77759_msc_neu(m, abzug);
		chg->limit.paused = false;
		WRITE_ONCE(chg->voll, false);
		chg->neu = ret == -EAGAIN;
		dev_info(chg->dev, "Laden: Eingang %d mA, %d Zyklen, Endspannung -%d mV\n",
			 chg->eingang_ua / 1000, ret ? -1 : chg->zyklen, abzug / 1000);
	}

	vi_alt = m->vbatt_idx;
	max77759_msc_schritt(m, chg->temp, chg->vbatt, -chg->ibatt, msc_art(chg->dtls));
	warte = m->warte_ms;

	/* done: let the battery rest until it is noticeably emptier again */
	if (!chg->voll && m->letzte && chg->dtls == MAX77759_CHGR_CHG_DTLS_DONE &&
	    chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON &&
	    chg->vbatt >= m->fv_uv - MSC_VOLL_ABSTAND_UV) {
		chg->voll_soc = chg->soc;
		WRITE_ONCE(chg->voll, true);
	} else if (chg->voll && chg->soc <= min(MSC_NACHLADEN_SOC, chg->voll_soc - 5)) {
		WRITE_ONCE(chg->voll, false);
	}
	if (chg->voll || m->zustand == MSC_JEITA)
		warte = MSC_RUHE_MS / (chg->voll ? 1 : 2);
	if (chg->neu)
		warte = MSC_FEHLER_LANG_MS;

	/* charge limit: the battery rests, the input stays on and powers the phone */
	rest = max77759_limit_rests(&chg->limit, chg->soc);
	/* case temperature: less current, at the last level none */
	cc_ua = max77759_cooling_current(&chg->cooling, m->cc_ua);
	if (m->cc_ua && !cc_ua)
		rest = true;
	if (rest && !chg->neu)
		warte = MSC_RUHE_MS;

	ret = msc_setzen(chg, m->fv_uv, chg->voll || rest ? 0 : cc_ua);
	if (!ret && rest)
		ret = msc_check_rest(chg, mode_alt);
	if (ret)
		dev_err(chg->dev, "Laden: Einstellen gescheitert: %d\n", ret);
	if (ret && rest)
		warte = MSC_FEHLER_LANG_MS;

	if (vi_alt != m->vbatt_idx || chg->voll != voll_alt || chg->mode != mode_alt) {
		dev_info(chg->dev,
			 "Laden: %s %d,%d Grad %d mV %d mA %d %% -> Stufe %d, %d mV, %d mA%s\n",
			 max77759_msc_name(m->zustand), chg->temp / 10, abs(chg->temp % 10),
			 chg->vbatt / 1000, chg->ibatt / 1000, chg->soc, m->vbatt_idx + 1,
			 chg->fv_mv, chg->cc_ua / 1000,
			 chg->voll ? ", voll" : chg->mode == MAX77759_CHGR_MODE_BUCK_ON ?
			 ", Akku ruht" : "");
		power_supply_changed(chg->psy);
	}

	mod_delayed_work(system_freezable_wq, &chg->msc_work, msecs_to_jiffies(warte));
}

/* Input changed: limit in µA, 0 = supply gone */
static void msc_eingang(struct max77759_charger *chg, int grenze_ua)
{
	guard(mutex)(&chg->msc_lock);

	if (grenze_ua == chg->eingang_ua)
		return;

	if (!grenze_ua) {
		charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
		WRITE_ONCE(chg->voll, false);
	} else if (!chg->eingang_ua) {
		chg->neu = true;
	}
	chg->eingang_ua = grenze_ua;
	mod_delayed_work(system_freezable_wq, &chg->msc_work, 0);
}

/*
 * Nobody checks the battery temperature during system sleep. So while the chip
 * charges, wake up regularly as on Android (chg_wakeup_alarm in google_charger.c).
 */
static void msc_alarm_fn(struct alarm *alarm, ktime_t jetzt)
{
	struct max77759_charger *chg = container_of(alarm, struct max77759_charger, msc_alarm);

	pm_wakeup_event(chg->dev, 2000);
}

static int max77759_charger_suspend(struct device *dev)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);
	u32 val;

	if (chg->msc_an && chg->eingang_ua && chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON &&
	    !regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val) &&
	    msc_art(FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) != MSC_ART_KEINE)
		alarm_start_timer(&chg->msc_alarm, ms_to_ktime(MSC_SCHLAF_MS), true);
	return 0;
}

static int max77759_charger_resume(struct device *dev)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);

	if (chg->msc_an) {
		alarm_cancel(&chg->msc_alarm);
		if (chg->eingang_ua)
			mod_delayed_work(system_freezable_wq, &chg->msc_work, 0);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77759_charger_pm, max77759_charger_suspend,
				max77759_charger_resume);

static int msc_stand_show(struct seq_file *s, void *unused)
{
	struct max77759_charger *chg = s->private;
	struct max77759_msc *m = &chg->msc;

	guard(mutex)(&chg->msc_lock);

	seq_printf(s, "Eingang: %d mA\n", chg->eingang_ua / 1000);
	seq_printf(s, "Chip: Modus 0x%x, Zustand %u\n", chg->mode, chg->dtls);
	seq_printf(s, "Akku: %d,%d Grad, %d mV, %d mA, %d %%, %d Zyklen\n", chg->temp / 10,
		   abs(chg->temp % 10), chg->vbatt / 1000, chg->ibatt / 1000, chg->soc, chg->zyklen);
	seq_printf(s, "Regler: %s, Temperaturbereich %d, Stufe %d%s, %d mV, %d mA\n",
		   max77759_msc_name(m->zustand), m->temp_idx, m->vbatt_idx + 1,
		   m->letzte ? " (letzte)" : "", m->fv_uv / 1000, m->cc_ua / 1000);
	seq_printf(s, "Zähler: CV %d, OV %d, Wechsel %d\n", m->cv_zahl, m->ov_zahl, m->wechsel_zahl);
	seq_printf(s, "Alterung: -%d mV\n", m->aafv_uv / 1000);
	seq_printf(s, "Limit: %d/%d %%%s\n", chg->limit.start, chg->limit.end,
		   chg->limit.paused ? ", paused" : "");
	seq_printf(s, "Thermal level: %lu of %d\n", chg->cooling.state, chg->cooling.levels);
	seq_printf(s, "Gesetzt: %d mV, %d mA%s\n", chg->fv_mv, chg->cc_ua / 1000,
		   chg->voll ? ", voll" : "");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(msc_stand);

static void msc_debugfs_weg(void *d)
{
	debugfs_remove_recursive(d);
}

static void msc_fg_weg(void *data)
{
	struct max77759_charger *chg = data;

	alarm_cancel(&chg->msc_alarm);
	if (chg->fg)
		power_supply_put(chg->fg);
}

static int msc_probe(struct max77759_charger *chg)
{
	struct device *dev = chg->dev;
	struct dentry *d;
	int ret;

	ret = devm_mutex_init(dev, &chg->msc_lock);
	if (ret)
		return ret;
	alarm_init(&chg->msc_alarm, ALARM_BOOTTIME, msc_alarm_fn);
	ret = devm_add_action_or_reset(dev, msc_fg_weg, chg);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &chg->msc_work, msc_work_item);
	if (ret)
		return ret;

	if (!msc || !device_property_present(dev, "google,chg-temp-limits"))
		return 0;

	ret = max77759_msc_profil_lesen(dev, &chg->msc.p);
	if (ret) {
		dev_err(dev, "Laden: Tabelle im Gerätebaum unbrauchbar (%d), fest 4,30 V\n", ret);
		return 0;
	}
	max77759_msc_neu(&chg->msc, 0);
	chg->msc_an = true;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	ret = devm_max77759_limit_init(dev, &chg->limit, &chg->msc_work);
	if (ret)
		return ret;
	devm_max77759_cooling_init(dev, &chg->cooling, &chg->msc_work);
	d = debugfs_create_dir("max77759-lader", NULL);
	debugfs_create_file("stand", 0400, d, chg, &msc_stand_fops);
	return devm_add_action_or_reset(dev, msc_debugfs_weg, d);
}

/*
 * tcpm reports supplies without a Type-C current advertisement (every cable with a
 * USB-A plug) with 0 mA. Then, as on Android, BC1.2 detection applies
 * (T/tcpci_max77759.c, "Rp-Default").
 */
static void bc12_grenze(struct max77759_charger *chg, union power_supply_propval *grenze)
{
	if (!grenze->intval && chg->usb_psy &&
	    power_supply_get_property(chg->usb_psy, POWER_SUPPLY_PROP_CURRENT_MAX, grenze))
		grenze->intval = 0;
}

static void psy_work_item(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, psy_work.work);
	union power_supply_propval current_limit, online;
	int ret;

	ret = power_supply_get_property(chg->tcpm_psy,
					POWER_SUPPLY_PROP_CURRENT_MAX,
					&current_limit);
	if (ret) {
		dev_err(chg->dev,
			"Failed to get CURRENT_MAX psy property, ret=%d\n",
			ret);
		goto err;
	}

	ret = power_supply_get_property(chg->tcpm_psy, POWER_SUPPLY_PROP_ONLINE,
					&online);
	if (ret) {
		dev_err(chg->dev,
			"Failed to get ONLINE psy property, ret=%d\n",
			ret);
		goto err;
	}

	bc12_grenze(chg, &current_limit);

	if (online.intval && current_limit.intval) {
		ret = set_input_current_limit(chg, current_limit.intval);
		if (ret) {
			dev_err(chg->dev,
				"Unable to set current limit, ret=%d\n", ret);
			goto err;
		}

		if (chg->msc_an)
			msc_eingang(chg, current_limit.intval);
		else
			charger_set_mode(chg, MAX77759_CHGR_MODE_CHG_BUCK_ON);
	} else if (chg->msc_an) {
		msc_eingang(chg, 0);
	} else {
		charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	}

	scoped_guard(mutex, &chg->retry_lock) {
		if (chg->psy_work_retry_cnt)
			dev_dbg(chg->dev,
				"chg psy_work succeeded after %u tries\n",
				chg->psy_work_retry_cnt);
		chg->psy_work_retry_cnt = 0;
	}

	return;

err:
	if (chg->msc_an)
		msc_eingang(chg, 0);
	else
		charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	scoped_guard(mutex, &chg->retry_lock) {
		if (chg->psy_work_retry_cnt >= MAX_NUM_RETRIES) {
			dev_err(chg->dev, "chg psy work failed, giving up\n");
			return;
		}

		++chg->psy_work_retry_cnt;
		dev_dbg(chg->dev, "Retrying %u/%u chg psy_work\n",
			chg->psy_work_retry_cnt, MAX_NUM_RETRIES);
		schedule_delayed_work(&chg->psy_work,
				      msecs_to_jiffies(PSY_WORK_RETRY_DELAY_MS));
	}
}

static int psy_changed(struct notifier_block *nb, unsigned long evt, void *data)
{
	struct max77759_charger *chg = container_of(nb, struct max77759_charger,
						    nb);
	static const char *psy_name = "tcpm-source";
	struct power_supply *psy = data;

	if (evt != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_OK;

	if (!strcmp(psy->desc->name, "usb")) {
		chg->usb_psy = psy;
		if (!chg->tcpm_psy)
			return NOTIFY_OK;
	} else if (strnstr(psy->desc->name, psy_name, strlen(psy_name))) {
		chg->tcpm_psy = psy;
	} else {
		return NOTIFY_OK;
	}

	scoped_guard(mutex, &chg->retry_lock)
		chg->psy_work_retry_cnt = 0;

	schedule_delayed_work(&chg->psy_work, 0);

	return NOTIFY_OK;
}

static void max_tcpci_unregister_psy_notifier(void *nb)
{
	power_supply_unreg_notifier(nb);
}

static char *max77759_charger_supplied_to[] = { "max170xx_battery" };

static int max77759_charger_probe(struct platform_device *pdev)
{
	struct regulator_config chgin_otg_reg_cfg = {};
	struct power_supply_config psy_cfg = {};
	struct device *dev = &pdev->dev;
	struct max77759_charger *chg;
	int ret;

	device_set_of_node_from_dev(dev, dev->parent);
	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	platform_set_drvdata(pdev, chg);
	chg->dev = dev;
	chg->regmap = dev_get_regmap(dev->parent, "charger");
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "Missing regmap\n");

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize lock\n");

	ret = devm_mutex_init(dev, &chg->retry_lock);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize retry_lock\n");

	ret = msc_probe(chg);
	if (ret)
		return dev_err_probe(dev, ret, "Laden wie Android: Anlegen gescheitert\n");

	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.drv_data = chg;
	/* so that the battery knows its charging state (shown in the UI) */
	psy_cfg.supplied_to = max77759_charger_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(max77759_charger_supplied_to);
	chg->psy = devm_power_supply_register(dev, &max77759_charger_desc,
					      &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "Failed to register psy\n");

	ret = max77759_charger_init(chg);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize max77759 charger\n");

	chgin_otg_reg_cfg.dev = dev;
	chgin_otg_reg_cfg.driver_data = chg;
	chgin_otg_reg_cfg.of_node = dev_of_node(dev);
	chg->chgin_otg_rdev = devm_regulator_register(dev, &chgin_otg_reg_desc,
						      &chgin_otg_reg_cfg);
	if (IS_ERR(chg->chgin_otg_rdev))
		return dev_err_probe(dev, PTR_ERR(chg->chgin_otg_rdev),
				     "Failed to register chgin otg regulator\n");

	ret = devm_delayed_work_autocancel(dev, &chg->psy_work, psy_work_item);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize psy work\n");

	chg->nb.notifier_call = psy_changed;
	ret = power_supply_reg_notifier(&chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Unable to register psy notifier\n");

	ret = devm_add_action_or_reset(dev, max_tcpci_unregister_psy_notifier,
				       &chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to add devm action to unregister psy notifier\n");

	return max77759_init_irqhandler(chg);
}

static const struct platform_device_id max77759_charger_id[] = {
	{ .name = "max77759-charger" },
	{ }
};
MODULE_DEVICE_TABLE(platform, max77759_charger_id);

static struct platform_driver max77759_charger_driver = {
	.driver = {
		.name = "max77759-charger",
		.pm = pm_sleep_ptr(&max77759_charger_pm),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = max77759_charger_probe,
	.id_table = max77759_charger_id,
};
module_platform_driver(max77759_charger_driver);

MODULE_AUTHOR("Amit Sunil Dhamne <amitsd@google.com>");
MODULE_DESCRIPTION("Maxim MAX77759 charger driver");
MODULE_LICENSE("GPL");

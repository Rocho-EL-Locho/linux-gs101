// SPDX-License-Identifier: GPL-2.0+
//
// SLG51000 High PSRR, Multi-Output Regulators
// Copyright (C) 2019  Dialog Semiconductor
//
// Author: Eric Jeong <eric.jeong.opensource@diasemi.com>

#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/array_size.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include "slg51000-regulator.h"

#define SLG51000_SCTL_EVT               7
#define SLG51000_MAX_EVT_REGISTER       8
#define SLG51000_LDOHP_LV_MIN           1200000
#define SLG51000_LDOHP_HV_MIN           2400000

enum slg51000_regulators {
	SLG51000_REGULATOR_LDO1 = 0,
	SLG51000_REGULATOR_LDO2,
	SLG51000_REGULATOR_LDO3,
	SLG51000_REGULATOR_LDO4,
	SLG51000_REGULATOR_LDO5,
	SLG51000_REGULATOR_LDO6,
	SLG51000_REGULATOR_LDO7,
	SLG51000_MAX_REGULATORS,
};

/*
 * Lokal (Pixel 6, wie Googles slg51000-core): Der Chip und seine externen
 * Wandler (Freigaben bb/buck am s2mpg11) werden nur versorgt, solange auf
 * ihn zugegriffen wird. Jeder Registerzugriff schaltet ein und stellt eine
 * Frist von 1 s; danach wird abgeschaltet, wenn kein Ausgang mehr an ist
 * (MATRIX_CONF_A == 0). Nach dem Einschalten steht der Chip auf seinen
 * OTP-Werten; Android schreibt dann seine reg-init-Werte neu
 * (slg51000_config_tuning), hier werden alle bisher geschriebenen
 * Register (Spannungen) wiederhergestellt.
 */
#define SLG51000_AUS_FRIST		(1 * HZ)
#define SLG51000_MAX_SCHATTEN		16

struct slg51000_schatten {
	unsigned int reg;
	unsigned int val;
};

struct slg51000 {
	struct device *dev;
	struct regmap *regmap;		/* schaltet bei jedem Zugriff ein */
	struct regmap *i2c;		/* roher Zugriff, nur mit pwr_lock */
	struct regulator_desc *rdesc[SLG51000_MAX_REGULATORS];
	struct regulator_dev *rdev[SLG51000_MAX_REGULATORS];
	struct gpio_desc *cs_gpiod;
	struct gpio_desc *pu_gpiod;
	struct gpio_desc *bb_gpiod;
	struct gpio_desc *buck_gpiod;
	int chip_irq;

	struct mutex pwr_lock;
	bool is_power_on;
	struct delayed_work aus_work;
	struct slg51000_schatten schatten[SLG51000_MAX_SCHATTEN];
	unsigned int n_schatten;
	unsigned int n_an, n_aus;
};

static bool immer_an;
module_param(immer_an, bool, 0644);
MODULE_PARM_DESC(immer_an,
		 "Kamera-PMIC nie abschalten (Notschalter, Verhalten bis r258)");

struct slg51000_evt_sta {
	unsigned int ereg;
	unsigned int sreg;
};

static const struct slg51000_evt_sta es_reg[SLG51000_MAX_EVT_REGISTER] = {
	{SLG51000_LDO1_EVENT, SLG51000_LDO1_STATUS},
	{SLG51000_LDO2_EVENT, SLG51000_LDO2_STATUS},
	{SLG51000_LDO3_EVENT, SLG51000_LDO3_STATUS},
	{SLG51000_LDO4_EVENT, SLG51000_LDO4_STATUS},
	{SLG51000_LDO5_EVENT, SLG51000_LDO5_STATUS},
	{SLG51000_LDO6_EVENT, SLG51000_LDO6_STATUS},
	{SLG51000_LDO7_EVENT, SLG51000_LDO7_STATUS},
	{SLG51000_SYSCTL_EVENT, SLG51000_SYSCTL_STATUS},
};

static const struct regmap_range slg51000_writeable_ranges[] = {
	regmap_reg_range(SLG51000_SYSCTL_MATRIX_CONF_A,
			 SLG51000_SYSCTL_MATRIX_CONF_A),
	regmap_reg_range(SLG51000_LDO1_VSEL, SLG51000_LDO1_VSEL),
	regmap_reg_range(SLG51000_LDO1_MINV, SLG51000_LDO1_MAXV),
	regmap_reg_range(SLG51000_LDO1_IRQ_MASK, SLG51000_LDO1_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO2_VSEL, SLG51000_LDO2_VSEL),
	regmap_reg_range(SLG51000_LDO2_MINV, SLG51000_LDO2_MAXV),
	regmap_reg_range(SLG51000_LDO2_IRQ_MASK, SLG51000_LDO2_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO3_VSEL, SLG51000_LDO3_VSEL),
	regmap_reg_range(SLG51000_LDO3_MINV, SLG51000_LDO3_MAXV),
	regmap_reg_range(SLG51000_LDO3_IRQ_MASK, SLG51000_LDO3_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO4_VSEL, SLG51000_LDO4_VSEL),
	regmap_reg_range(SLG51000_LDO4_MINV, SLG51000_LDO4_MAXV),
	regmap_reg_range(SLG51000_LDO4_IRQ_MASK, SLG51000_LDO4_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO5_VSEL, SLG51000_LDO5_VSEL),
	regmap_reg_range(SLG51000_LDO5_MINV, SLG51000_LDO5_MAXV),
	regmap_reg_range(SLG51000_LDO5_IRQ_MASK, SLG51000_LDO5_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO6_VSEL, SLG51000_LDO6_VSEL),
	regmap_reg_range(SLG51000_LDO6_MINV, SLG51000_LDO6_MAXV),
	regmap_reg_range(SLG51000_LDO6_IRQ_MASK, SLG51000_LDO6_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO7_VSEL, SLG51000_LDO7_VSEL),
	regmap_reg_range(SLG51000_LDO7_MINV, SLG51000_LDO7_MAXV),
	regmap_reg_range(SLG51000_LDO7_IRQ_MASK, SLG51000_LDO7_IRQ_MASK),
	regmap_reg_range(SLG51000_OTP_IRQ_MASK, SLG51000_OTP_IRQ_MASK),
};

static const struct regmap_range slg51000_readable_ranges[] = {
	regmap_reg_range(SLG51000_SYSCTL_PATN_ID_B0,
			 SLG51000_SYSCTL_PATN_ID_B2),
	regmap_reg_range(SLG51000_SYSCTL_SYS_CONF_A,
			 SLG51000_SYSCTL_SYS_CONF_A),
	regmap_reg_range(SLG51000_SYSCTL_SYS_CONF_D,
			 SLG51000_SYSCTL_MATRIX_CONF_B),
	regmap_reg_range(SLG51000_SYSCTL_REFGEN_CONF_C,
			 SLG51000_SYSCTL_UVLO_CONF_A),
	regmap_reg_range(SLG51000_SYSCTL_FAULT_LOG1, SLG51000_SYSCTL_IRQ_MASK),
	regmap_reg_range(SLG51000_IO_GPIO1_CONF, SLG51000_IO_GPIO_STATUS),
	regmap_reg_range(SLG51000_LUTARRAY_LUT_VAL_0,
			 SLG51000_LUTARRAY_LUT_VAL_11),
	regmap_reg_range(SLG51000_MUXARRAY_INPUT_SEL_0,
			 SLG51000_MUXARRAY_INPUT_SEL_63),
	regmap_reg_range(SLG51000_PWRSEQ_RESOURCE_EN_0,
			 SLG51000_PWRSEQ_INPUT_SENSE_CONF_B),
	regmap_reg_range(SLG51000_LDO1_VSEL, SLG51000_LDO1_VSEL),
	regmap_reg_range(SLG51000_LDO1_MINV, SLG51000_LDO1_MAXV),
	regmap_reg_range(SLG51000_LDO1_MISC1, SLG51000_LDO1_VSEL_ACTUAL),
	regmap_reg_range(SLG51000_LDO1_EVENT, SLG51000_LDO1_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO2_VSEL, SLG51000_LDO2_VSEL),
	regmap_reg_range(SLG51000_LDO2_MINV, SLG51000_LDO2_MAXV),
	regmap_reg_range(SLG51000_LDO2_MISC1, SLG51000_LDO2_VSEL_ACTUAL),
	regmap_reg_range(SLG51000_LDO2_EVENT, SLG51000_LDO2_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO3_VSEL, SLG51000_LDO3_VSEL),
	regmap_reg_range(SLG51000_LDO3_MINV, SLG51000_LDO3_MAXV),
	regmap_reg_range(SLG51000_LDO3_CONF1, SLG51000_LDO3_VSEL_ACTUAL),
	regmap_reg_range(SLG51000_LDO3_EVENT, SLG51000_LDO3_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO4_VSEL, SLG51000_LDO4_VSEL),
	regmap_reg_range(SLG51000_LDO4_MINV, SLG51000_LDO4_MAXV),
	regmap_reg_range(SLG51000_LDO4_CONF1, SLG51000_LDO4_VSEL_ACTUAL),
	regmap_reg_range(SLG51000_LDO4_EVENT, SLG51000_LDO4_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO5_VSEL, SLG51000_LDO5_VSEL),
	regmap_reg_range(SLG51000_LDO5_MINV, SLG51000_LDO5_MAXV),
	regmap_reg_range(SLG51000_LDO5_TRIM2, SLG51000_LDO5_TRIM2),
	regmap_reg_range(SLG51000_LDO5_CONF1, SLG51000_LDO5_VSEL_ACTUAL),
	regmap_reg_range(SLG51000_LDO5_EVENT, SLG51000_LDO5_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO6_VSEL, SLG51000_LDO6_VSEL),
	regmap_reg_range(SLG51000_LDO6_MINV, SLG51000_LDO6_MAXV),
	regmap_reg_range(SLG51000_LDO6_TRIM2, SLG51000_LDO6_TRIM2),
	regmap_reg_range(SLG51000_LDO6_CONF1, SLG51000_LDO6_VSEL_ACTUAL),
	regmap_reg_range(SLG51000_LDO6_EVENT, SLG51000_LDO6_IRQ_MASK),
	regmap_reg_range(SLG51000_LDO7_VSEL, SLG51000_LDO7_VSEL),
	regmap_reg_range(SLG51000_LDO7_MINV, SLG51000_LDO7_MAXV),
	regmap_reg_range(SLG51000_LDO7_CONF1, SLG51000_LDO7_VSEL_ACTUAL),
	regmap_reg_range(SLG51000_LDO7_EVENT, SLG51000_LDO7_IRQ_MASK),
	regmap_reg_range(SLG51000_OTP_EVENT, SLG51000_OTP_EVENT),
	regmap_reg_range(SLG51000_OTP_IRQ_MASK, SLG51000_OTP_IRQ_MASK),
	regmap_reg_range(SLG51000_OTP_LOCK_OTP_PROG, SLG51000_OTP_LOCK_CTRL),
	regmap_reg_range(SLG51000_LOCK_GLOBAL_LOCK_CTRL1,
			 SLG51000_LOCK_GLOBAL_LOCK_CTRL1),
};

static const struct regmap_range slg51000_volatile_ranges[] = {
	regmap_reg_range(SLG51000_SYSCTL_FAULT_LOG1, SLG51000_SYSCTL_STATUS),
	regmap_reg_range(SLG51000_IO_GPIO_STATUS, SLG51000_IO_GPIO_STATUS),
	regmap_reg_range(SLG51000_LDO1_EVENT, SLG51000_LDO1_STATUS),
	regmap_reg_range(SLG51000_LDO2_EVENT, SLG51000_LDO2_STATUS),
	regmap_reg_range(SLG51000_LDO3_EVENT, SLG51000_LDO3_STATUS),
	regmap_reg_range(SLG51000_LDO4_EVENT, SLG51000_LDO4_STATUS),
	regmap_reg_range(SLG51000_LDO5_EVENT, SLG51000_LDO5_STATUS),
	regmap_reg_range(SLG51000_LDO6_EVENT, SLG51000_LDO6_STATUS),
	regmap_reg_range(SLG51000_LDO7_EVENT, SLG51000_LDO7_STATUS),
	regmap_reg_range(SLG51000_OTP_EVENT, SLG51000_OTP_EVENT),
};

static const struct regmap_access_table slg51000_writeable_table = {
	.yes_ranges	= slg51000_writeable_ranges,
	.n_yes_ranges	= ARRAY_SIZE(slg51000_writeable_ranges),
};

static const struct regmap_access_table slg51000_readable_table = {
	.yes_ranges	= slg51000_readable_ranges,
	.n_yes_ranges	= ARRAY_SIZE(slg51000_readable_ranges),
};

static const struct regmap_access_table slg51000_volatile_table = {
	.yes_ranges	= slg51000_volatile_ranges,
	.n_yes_ranges	= ARRAY_SIZE(slg51000_volatile_ranges),
};

static int slg51000_reg_read(void *context, unsigned int reg,
			     unsigned int *val);
static int slg51000_reg_write(void *context, unsigned int reg,
			      unsigned int val);

static const struct regmap_config slg51000_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x8000,
	.wr_table = &slg51000_writeable_table,
	.rd_table = &slg51000_readable_table,
	.volatile_table = &slg51000_volatile_table,
	.reg_read = slg51000_reg_read,
	.reg_write = slg51000_reg_write,
};

static const struct regmap_config slg51000_i2c_regmap_config = {
	.name = "i2c",
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x8000,
	.cache_type = REGCACHE_NONE,
};

/* Einschalten wie Googles slg51000_power_on(): bb, buck, cs (10 ms), pu. */
static void slg51000_power_on_locked(struct slg51000 *chip)
{
	unsigned int i;
	int ret;

	lockdep_assert_held(&chip->pwr_lock);

	if (chip->is_power_on)
		return;

	if (chip->bb_gpiod) {
		gpiod_set_value_cansleep(chip->bb_gpiod, 1);
		usleep_range(2000, 2020);
	}
	if (chip->buck_gpiod) {
		gpiod_set_value_cansleep(chip->buck_gpiod, 1);
		usleep_range(2000, 2020);
	}
	if (chip->cs_gpiod) {
		gpiod_set_value_cansleep(chip->cs_gpiod, 1);
		/* Datenblatt: CS high bis bereit ~10 ms */
		usleep_range(10000, 10020);
	}

	chip->is_power_on = true;
	chip->n_an++;

	/* an Stelle von slg51000_config_tuning(): Spannungen zurück */
	for (i = 0; i < chip->n_schatten; i++) {
		ret = regmap_write(chip->i2c, chip->schatten[i].reg,
				   chip->schatten[i].val);
		if (ret)
			dev_err(chip->dev,
				"Register 0x%04x nicht wiederhergestellt: %d\n",
				chip->schatten[i].reg, ret);
	}

	if (chip->pu_gpiod) {
		gpiod_set_value_cansleep(chip->pu_gpiod, 1);
		usleep_range(1000, 1020);
	}

	dev_dbg(chip->dev, "an\n");
}

/* Abschalten wie Googles slg51000_power_off(): pu, cs (10 ms), buck, bb. */
static void slg51000_power_off_locked(struct slg51000 *chip)
{
	unsigned int val = 0;
	int ret;

	lockdep_assert_held(&chip->pwr_lock);

	if (!chip->is_power_on || immer_an)
		return;

	ret = regmap_read(chip->i2c, SLG51000_SYSCTL_MATRIX_CONF_A, &val);
	if (ret < 0 || val)
		return;

	if (chip->pu_gpiod) {
		gpiod_set_value_cansleep(chip->pu_gpiod, 0);
		usleep_range(1000, 1020);
	}
	if (chip->cs_gpiod) {
		gpiod_set_value_cansleep(chip->cs_gpiod, 0);
		/* zurück in den Reset-Zustand */
		usleep_range(10000, 10020);
	}
	if (chip->buck_gpiod) {
		gpiod_set_value_cansleep(chip->buck_gpiod, 0);
		usleep_range(1000, 1020);
	}
	if (chip->bb_gpiod) {
		gpiod_set_value_cansleep(chip->bb_gpiod, 0);
		usleep_range(1000, 1020);
	}

	chip->is_power_on = false;
	chip->n_aus++;
	dev_dbg(chip->dev, "aus\n");
}

static void slg51000_aus_work(struct work_struct *work)
{
	struct slg51000 *chip = container_of(to_delayed_work(work),
					     struct slg51000, aus_work);

	mutex_lock(&chip->pwr_lock);
	slg51000_power_off_locked(chip);
	mutex_unlock(&chip->pwr_lock);
}

static void slg51000_schatten_merken(struct slg51000 *chip, unsigned int reg,
				     unsigned int val)
{
	unsigned int i;

	/* Ausgänge schaltet der Regler-Kern, nicht die Wiederherstellung */
	if (reg == SLG51000_SYSCTL_MATRIX_CONF_A)
		return;

	for (i = 0; i < chip->n_schatten; i++) {
		if (chip->schatten[i].reg == reg) {
			chip->schatten[i].val = val;
			return;
		}
	}
	if (chip->n_schatten == SLG51000_MAX_SCHATTEN) {
		dev_warn_once(chip->dev,
			      "Schattenliste voll, 0x%04x geht beim Abschalten verloren\n",
			      reg);
		return;
	}
	chip->schatten[chip->n_schatten].reg = reg;
	chip->schatten[chip->n_schatten].val = val;
	chip->n_schatten++;
}

/*
 * Anders als Googles Fassung bleibt pwr_lock über den ganzen Zugriff
 * gehalten, damit die Abschaltung nicht zwischen Einschalten und Zugriff
 * fallen kann.
 */
static int slg51000_reg_read(void *context, unsigned int reg,
			     unsigned int *val)
{
	struct slg51000 *chip = context;
	int ret;

	mutex_lock(&chip->pwr_lock);
	slg51000_power_on_locked(chip);
	ret = regmap_read(chip->i2c, reg, val);
	mod_delayed_work(system_dfl_wq, &chip->aus_work, SLG51000_AUS_FRIST);
	mutex_unlock(&chip->pwr_lock);

	return ret;
}

static int slg51000_reg_write(void *context, unsigned int reg,
			      unsigned int val)
{
	struct slg51000 *chip = context;
	int ret;

	mutex_lock(&chip->pwr_lock);
	slg51000_power_on_locked(chip);
	ret = regmap_write(chip->i2c, reg, val);
	if (!ret)
		slg51000_schatten_merken(chip, reg, val);
	mod_delayed_work(system_dfl_wq, &chip->aus_work, SLG51000_AUS_FRIST);
	mutex_unlock(&chip->pwr_lock);

	return ret;
}

static ssize_t an_aus_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct slg51000 *chip = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&chip->pwr_lock);
	n = sysfs_emit(buf, "Zustand %s\nan %u\naus %u\nSchatten %u\n",
		       chip->is_power_on ? "an" : "aus", chip->n_an,
		       chip->n_aus, chip->n_schatten);
	mutex_unlock(&chip->pwr_lock);

	return n;
}
static DEVICE_ATTR_RO(an_aus);

static struct attribute *slg51000_attrs[] = {
	&dev_attr_an_aus.attr,
	NULL,
};

static const struct attribute_group slg51000_attr_group = {
	.attrs = slg51000_attrs,
};

static void slg51000_aus_abbrechen(void *data)
{
	struct slg51000 *chip = data;

	cancel_delayed_work_sync(&chip->aus_work);
}

static const struct regulator_ops slg51000_regl_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

static const struct regulator_ops slg51000_switch_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static int slg51000_of_parse_cb(struct device_node *np,
				const struct regulator_desc *desc,
				struct regulator_config *config)
{
	struct gpio_desc *ena_gpiod;

	ena_gpiod = fwnode_gpiod_get_index(of_fwnode_handle(np), "enable", 0,
					   GPIOD_OUT_LOW |
						GPIOD_FLAGS_BIT_NONEXCLUSIVE,
					   "gpio-en-ldo");
	if (!IS_ERR(ena_gpiod))
		config->ena_gpiod = ena_gpiod;

	return 0;
}

#define SLG51000_REGL_DESC(_id, _name, _s_name, _min, _step) \
	[SLG51000_REGULATOR_##_id] = {                             \
		.name = #_name,                                    \
		.supply_name = _s_name,				   \
		.id = SLG51000_REGULATOR_##_id,                    \
		.of_match = of_match_ptr(#_name),                  \
		.of_parse_cb = slg51000_of_parse_cb,               \
		.ops = &slg51000_regl_ops,                         \
		.regulators_node = of_match_ptr("regulators"),     \
		.n_voltages = 256,                                 \
		.min_uV = _min,                                    \
		.uV_step = _step,                                  \
		.linear_min_sel = 0,                               \
		.vsel_mask = SLG51000_VSEL_MASK,                   \
		.vsel_reg = SLG51000_##_id##_VSEL,                 \
		.enable_reg = SLG51000_SYSCTL_MATRIX_CONF_A,       \
		.enable_mask = BIT(SLG51000_REGULATOR_##_id),      \
		.type = REGULATOR_VOLTAGE,                         \
		.owner = THIS_MODULE,                              \
	}

static struct regulator_desc regls_desc[SLG51000_MAX_REGULATORS] = {
	SLG51000_REGL_DESC(LDO1, ldo1, NULL,   2400000,  5000),
	SLG51000_REGL_DESC(LDO2, ldo2, NULL,   2400000,  5000),
	SLG51000_REGL_DESC(LDO3, ldo3, "vin3", 1200000, 10000),
	SLG51000_REGL_DESC(LDO4, ldo4, "vin4", 1200000, 10000),
	SLG51000_REGL_DESC(LDO5, ldo5, "vin5",  400000,  5000),
	SLG51000_REGL_DESC(LDO6, ldo6, "vin6",  400000,  5000),
	SLG51000_REGL_DESC(LDO7, ldo7, "vin7", 1200000, 10000),
};

/*
 * Lokal (Pixel 6, Kamera): Google betreibt den SLG51000 auf oriole im
 * "control register"-Modus (dlg,op-mode = 4) mit einer achten Schiene
 * "ldo_dummy": Enable-Bit 7 in MATRIX_CONF_A, Spannung über das VSEL-
 * Register von ldo7 (0x3100, OTP 1,8 V). Der Frontsensor IMX355 hängt an
 * ldo1 + ldo_dummy. Registriert wird sie nur, wenn der DT sie beschreibt.
 */
static struct regulator_desc slg51000_ldo_dummy_desc = {
	.name = "ldo_dummy",
	.id = SLG51000_MAX_REGULATORS,
	.of_match = of_match_ptr("ldo_dummy"),
	.of_parse_cb = slg51000_of_parse_cb,
	.ops = &slg51000_regl_ops,
	.regulators_node = of_match_ptr("regulators"),
	.vsel_mask = SLG51000_VSEL_MASK,
	.vsel_reg = SLG51000_LDO7_VSEL,
	.enable_reg = SLG51000_SYSCTL_MATRIX_CONF_A,
	.enable_mask = BIT(7),
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
};

static int slg51000_ldo_dummy_init(struct slg51000 *chip)
{
	const struct regulator_desc *ldo7 = chip->rdesc[SLG51000_REGULATOR_LDO7];
	struct regulator_desc *rdesc = &slg51000_ldo_dummy_desc;
	struct regulator_config config = { };
	struct device_node *regs, *np;
	struct regulator_dev *rdev;

	regs = of_get_child_by_name(chip->dev->of_node, "regulators");
	np = of_get_child_by_name(regs, "ldo_dummy");
	of_node_put(np);
	of_node_put(regs);
	if (!np)
		return 0;

	/* gleiche Spannungstabelle wie ldo7 (gemeinsames VSEL-Register) */
	rdesc->n_voltages = ldo7->n_voltages;
	rdesc->min_uV = ldo7->min_uV;
	rdesc->uV_step = ldo7->uV_step;
	rdesc->linear_min_sel = ldo7->linear_min_sel;

	config.regmap = chip->regmap;
	config.dev = chip->dev;
	config.driver_data = chip;

	rdev = devm_regulator_register(chip->dev, rdesc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(chip->dev, PTR_ERR(rdev),
				     "Failed to register regulator(ldo_dummy)\n");

	return 0;
}

static int slg51000_regulator_init(struct slg51000 *chip)
{
	struct regulator_config config = { };
	struct regulator_desc *rdesc;
	unsigned int reg, val;
	u8 vsel_range[2];
	int id, ret = 0;
	const unsigned int min_regs[SLG51000_MAX_REGULATORS] = {
		SLG51000_LDO1_MINV, SLG51000_LDO2_MINV, SLG51000_LDO3_MINV,
		SLG51000_LDO4_MINV, SLG51000_LDO5_MINV, SLG51000_LDO6_MINV,
		SLG51000_LDO7_MINV,
	};

	for (id = 0; id < SLG51000_MAX_REGULATORS; id++) {
		chip->rdesc[id] = &regls_desc[id];
		rdesc = chip->rdesc[id];
		config.regmap = chip->regmap;
		config.dev = chip->dev;
		config.driver_data = chip;

		ret = regmap_bulk_read(chip->regmap, min_regs[id],
				       vsel_range, 2);
		if (ret < 0) {
			dev_err(chip->dev,
				"Failed to read the MIN register\n");
			return ret;
		}

		switch (id) {
		case SLG51000_REGULATOR_LDO1:
		case SLG51000_REGULATOR_LDO2:
			if (id == SLG51000_REGULATOR_LDO1)
				reg = SLG51000_LDO1_MISC1;
			else
				reg = SLG51000_LDO2_MISC1;

			ret = regmap_read(chip->regmap, reg, &val);
			if (ret < 0) {
				dev_err(chip->dev,
					"Failed to read voltage range of ldo%d\n",
					id + 1);
				return ret;
			}

			rdesc->linear_min_sel = vsel_range[0];
			rdesc->n_voltages = vsel_range[1] + 1;
			if (val & SLG51000_SEL_VRANGE_MASK)
				rdesc->min_uV = SLG51000_LDOHP_HV_MIN
						+ (vsel_range[0]
						   * rdesc->uV_step);
			else
				rdesc->min_uV = SLG51000_LDOHP_LV_MIN
						+ (vsel_range[0]
						   * rdesc->uV_step);
			break;

		case SLG51000_REGULATOR_LDO5:
		case SLG51000_REGULATOR_LDO6:
			if (id == SLG51000_REGULATOR_LDO5)
				reg = SLG51000_LDO5_TRIM2;
			else
				reg = SLG51000_LDO6_TRIM2;

			ret = regmap_read(chip->regmap, reg, &val);
			if (ret < 0) {
				dev_err(chip->dev,
					"Failed to read LDO mode register\n");
				return ret;
			}

			if (val & SLG51000_SEL_BYP_MODE_MASK) {
				rdesc->ops = &slg51000_switch_ops;
				rdesc->n_voltages = 0;
				rdesc->min_uV = 0;
				rdesc->uV_step = 0;
				rdesc->linear_min_sel = 0;
				break;
			}
			fallthrough;	/* to the check below */

		default:
			rdesc->linear_min_sel = vsel_range[0];
			rdesc->n_voltages = vsel_range[1] + 1;
			rdesc->min_uV = rdesc->min_uV
					+ (vsel_range[0] * rdesc->uV_step);
			break;
		}

		chip->rdev[id] = devm_regulator_register(chip->dev, rdesc,
							 &config);
		if (IS_ERR(chip->rdev[id])) {
			ret = PTR_ERR(chip->rdev[id]);
			dev_err(chip->dev,
				"Failed to register regulator(%s):%d\n",
				chip->rdesc[id]->name, ret);
			return ret;
		}
	}

	return slg51000_ldo_dummy_init(chip);
}

static irqreturn_t slg51000_irq_handler(int irq, void *data)
{
	struct slg51000 *chip = data;
	struct regmap *regmap = chip->regmap;
	enum { R0 = 0, R1, R2, REG_MAX };
	u8 evt[SLG51000_MAX_EVT_REGISTER][REG_MAX];
	int ret, i, handled = IRQ_NONE;
	unsigned int evt_otp, mask_otp;

	/* Read event[R0], status[R1] and mask[R2] register */
	for (i = 0; i < SLG51000_MAX_EVT_REGISTER; i++) {
		ret = regmap_bulk_read(regmap, es_reg[i].ereg, evt[i], REG_MAX);
		if (ret < 0) {
			dev_err(chip->dev,
				"Failed to read event registers(%d)\n", ret);
			return IRQ_NONE;
		}
	}

	ret = regmap_read(regmap, SLG51000_OTP_EVENT, &evt_otp);
	if (ret < 0) {
		dev_err(chip->dev,
			"Failed to read otp event registers(%d)\n", ret);
		return IRQ_NONE;
	}

	ret = regmap_read(regmap, SLG51000_OTP_IRQ_MASK, &mask_otp);
	if (ret < 0) {
		dev_err(chip->dev,
			"Failed to read otp mask register(%d)\n", ret);
		return IRQ_NONE;
	}

	if ((evt_otp & SLG51000_EVT_CRC_MASK) &&
	    !(mask_otp & SLG51000_IRQ_CRC_MASK)) {
		dev_info(chip->dev,
			 "OTP has been read or OTP crc is not zero\n");
		handled = IRQ_HANDLED;
	}

	for (i = 0; i < SLG51000_MAX_REGULATORS; i++) {
		if (!(evt[i][R2] & SLG51000_IRQ_ILIM_FLAG_MASK) &&
		    (evt[i][R0] & SLG51000_EVT_ILIM_FLAG_MASK)) {
			regulator_notifier_call_chain(chip->rdev[i],
					    REGULATOR_EVENT_OVER_CURRENT, NULL);

			if (evt[i][R1] & SLG51000_STA_ILIM_FLAG_MASK)
				dev_warn(chip->dev,
					 "Over-current limit(ldo%d)\n", i + 1);
			handled = IRQ_HANDLED;
		}
	}

	if (!(evt[SLG51000_SCTL_EVT][R2] & SLG51000_IRQ_HIGH_TEMP_WARN_MASK) &&
	    (evt[SLG51000_SCTL_EVT][R0] & SLG51000_EVT_HIGH_TEMP_WARN_MASK)) {
		for (i = 0; i < SLG51000_MAX_REGULATORS; i++) {
			if (!(evt[i][R1] & SLG51000_STA_ILIM_FLAG_MASK) &&
			    (evt[i][R1] & SLG51000_STA_VOUT_OK_FLAG_MASK)) {
				regulator_notifier_call_chain(chip->rdev[i],
					       REGULATOR_EVENT_OVER_TEMP, NULL);
			}
		}
		handled = IRQ_HANDLED;
		if (evt[SLG51000_SCTL_EVT][R1] &
		    SLG51000_STA_HIGH_TEMP_WARN_MASK)
			dev_warn(chip->dev, "High temperature warning!\n");
	}

	return handled;
}

static void slg51000_clear_fault_log(struct slg51000 *chip)
{
	unsigned int val = 0;
	int ret = 0;

	ret = regmap_read(chip->regmap, SLG51000_SYSCTL_FAULT_LOG1, &val);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to read Fault log register\n");
		return;
	}

	if (val & SLG51000_FLT_OVER_TEMP_MASK)
		dev_dbg(chip->dev, "Fault log: FLT_OVER_TEMP\n");
	if (val & SLG51000_FLT_POWER_SEQ_CRASH_REQ_MASK)
		dev_dbg(chip->dev, "Fault log: FLT_POWER_SEQ_CRASH_REQ\n");
	if (val & SLG51000_FLT_RST_MASK)
		dev_dbg(chip->dev, "Fault log: FLT_RST\n");
	if (val & SLG51000_FLT_POR_MASK)
		dev_dbg(chip->dev, "Fault log: FLT_POR\n");
}

static int slg51000_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct slg51000 *chip;
	struct gpio_desc *cs_gpiod;
	int error, ret;

	chip = devm_kzalloc(dev, sizeof(struct slg51000), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	/*
	 * Einschalten wie Googles slg51000_i2c_probe(): bb, buck (je 2 ms),
	 * cs (10 ms), danach pu (1 ms). Gleichzeitiges/ungeordnetes Setzen
	 * (z. B. GPIO-Hogs) latcht den SLG51000 bis zu einem Kaltstart.
	 * (Bis r258 stand hier pu, bb, buck, cs.)
	 */
	chip->bb_gpiod = devm_gpiod_get_optional(dev, "dlg,bb", GPIOD_OUT_HIGH);
	if (IS_ERR(chip->bb_gpiod))
		return PTR_ERR(chip->bb_gpiod);
	if (chip->bb_gpiod)
		usleep_range(2000, 2020);

	chip->buck_gpiod = devm_gpiod_get_optional(dev, "dlg,buck",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(chip->buck_gpiod))
		return PTR_ERR(chip->buck_gpiod);
	if (chip->buck_gpiod)
		usleep_range(2000, 2020);

	cs_gpiod = devm_gpiod_get_optional(dev, "dlg,cs",
					   GPIOD_OUT_HIGH |
						GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(cs_gpiod))
		return PTR_ERR(cs_gpiod);

	if (cs_gpiod) {
		dev_info(dev, "Found chip selector property\n");
		chip->cs_gpiod = cs_gpiod;
	}

	usleep_range(10000, 11000);

	chip->pu_gpiod = devm_gpiod_get_optional(dev, "dlg,pu", GPIOD_OUT_HIGH);
	if (IS_ERR(chip->pu_gpiod))
		return PTR_ERR(chip->pu_gpiod);
	if (chip->pu_gpiod)
		usleep_range(1000, 1020);

	mutex_init(&chip->pwr_lock);
	INIT_DELAYED_WORK(&chip->aus_work, slg51000_aus_work);
	chip->is_power_on = true;

	i2c_set_clientdata(client, chip);
	chip->chip_irq = client->irq;
	chip->dev = dev;
	chip->i2c = devm_regmap_init_i2c(client, &slg51000_i2c_regmap_config);
	if (IS_ERR(chip->i2c))
		return dev_err_probe(dev, PTR_ERR(chip->i2c),
				     "Failed to allocate i2c register map\n");

	chip->regmap = devm_regmap_init(dev, NULL, chip,
					&slg51000_regmap_config);
	if (IS_ERR(chip->regmap)) {
		error = PTR_ERR(chip->regmap);
		dev_err(dev, "Failed to allocate register map: %d\n",
			error);
		return error;
	}

	/*
	 * Erst nach den Regmaps anmelden: devres räumt in umgekehrter Folge
	 * auf, die Abschalt-Arbeit muss vor der Freigabe der Regmaps beendet
	 * sein (und nach dem Abmelden der Regler, die sie neu stellen können).
	 */
	error = devm_add_action_or_reset(dev, slg51000_aus_abbrechen, chip);
	if (error)
		return error;

	ret = slg51000_regulator_init(chip);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to init regulator(%d)\n", ret);
		return ret;
	}

	slg51000_clear_fault_log(chip);

	if (chip->chip_irq) {
		ret = devm_request_threaded_irq(dev, chip->chip_irq, NULL,
						slg51000_irq_handler,
						(IRQF_TRIGGER_HIGH |
						IRQF_ONESHOT),
						"slg51000-irq", chip);
		if (ret != 0) {
			dev_err(dev, "Failed to request IRQ: %d\n",
				chip->chip_irq);
			return ret;
		}
	} else {
		dev_info(dev, "No IRQ configured\n");
	}

	ret = devm_device_add_group(dev, &slg51000_attr_group);
	if (ret)
		dev_warn(dev, "sysfs-Gruppe nicht angelegt: %d\n", ret);

	return 0;
}

static const struct i2c_device_id slg51000_i2c_id[] = {
	{ .name = "slg51000" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, slg51000_i2c_id);

/* Lokal (Pixel 6, Kamera): DT-Match, damit udev das Modul beim Auftauchen
 * des DT-Knotens automatisch laedt (ohne of:-Modalias wurde es nie
 * autogeladen -> imx355 blieb ewig deferred). */
static const struct of_device_id slg51000_of_match[] = {
	{ .compatible = "dlg,slg51000" },
	{ }
};
MODULE_DEVICE_TABLE(of, slg51000_of_match);

static struct i2c_driver slg51000_regulator_driver = {
	.driver = {
		.name = "slg51000-regulator",
		.of_match_table = slg51000_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = slg51000_i2c_probe,
	.id_table = slg51000_i2c_id,
};

module_i2c_driver(slg51000_regulator_driver);

MODULE_AUTHOR("Eric Jeong <eric.jeong.opensource@diasemi.com>");
MODULE_DESCRIPTION("SLG51000 regulator driver");
MODULE_LICENSE("GPL");


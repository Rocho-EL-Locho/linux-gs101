// SPDX-License-Identifier: GPL-2.0-only
/*
 * Thermistors at the meter block of the S2MPG11 (Pixel 6, local): temperatures
 * in the case, near the USB port, the display and the wireless charging coil.
 * Sequence, conversion table and channel layout follow Google's
 * gs101_spmic_thermal.c. This driver only reads: no thresholds, no interrupts.
 *
 * Careful with NTC_H_WARN0..7: below that value (low = hot) the PMIC turns the
 * phone off by itself. 0 means never. So the thresholds are set to 0 and read
 * back before a channel is switched on.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/math.h>
#include <linux/mfd/samsung/s2mpg11.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define S2MPG11_NTC_CHANNELS		8
#define S2MPG11_POWER_METER		BIT(0)		/* in METER_CTRL1 */
#define S2MPG11_NTC_RATE		GENMASK(7, 5)	/* in METER_CTRL1 */
#define S2MPG11_NTC_RATE_0P15625HZ	1
#define S2MPG11_NTC_HIGH		GENMASK(3, 0)	/* upper bits of a value */

struct s2mpg11_ntc_point {
	int raw;
	int temp;	/* millidegrees */
};

/* Falling voltage, rising temperature */
static const struct s2mpg11_ntc_point s2mpg11_ntc_map[] = {
	{ 0xf8d, -26428 }, { 0xf6a, -21922 }, { 0xf29, -15958 },
	{ 0xee4, -11060 }, { 0xe9d, -6890 },  { 0xe3f, -2264 },
	{ 0xdbf, 2961 },   { 0xd33, 7818 },   { 0xc97, 12525 },
	{ 0xbf5, 16945 },  { 0xb3a, 21623 },  { 0xa42, 27431 },
	{ 0x7f1, 40631 },  { 0x734, 44960 },  { 0x66b, 49757 },
	{ 0x5a3, 54854 },  { 0x4ee, 59898 },  { 0x446, 65076 },
	{ 0x43a, 65779 },  { 0x430, 65856 },  { 0x3c3, 69654 },
	{ 0x3bd, 69873 },  { 0x33b, 74910 },  { 0x2bb, 80691 },
	{ 0x259, 85844 },  { 0x206, 90915 },  { 0x1ce, 94873 },
	{ 0x191, 99720 },  { 0x160, 104216 }, { 0x12e, 109531 },
	{ 0x0f9, 116445 }, { 0x0d7, 121600 }, { 0x09f, 131839 },
};

/*
 * Google clamps values outside the table. They mean a broken or missing
 * thermistor (or 0: not measured yet), so here they are no temperature at all.
 */
static int s2mpg11_ntc_to_temp(int raw)
{
	const struct s2mpg11_ntc_point *p = s2mpg11_ntc_map;
	int i;

	if (raw > p[0].raw || raw < p[ARRAY_SIZE(s2mpg11_ntc_map) - 1].raw)
		return THERMAL_TEMP_INVALID;

	for (i = 0; raw < p[i].raw; i++)
		;
	if (raw == p[i].raw)
		return p[i].temp;

	return p[i].temp + mult_frac(p[i - 1].temp - p[i].temp, raw - p[i].raw,
				     p[i - 1].raw - p[i].raw);
}

struct s2mpg11_ntc_sensor {
	struct regmap *meter;
	unsigned int reg;
};

struct s2mpg11_ntc {
	struct regmap *meter;
	struct s2mpg11_ntc_sensor sensor[S2MPG11_NTC_CHANNELS];
};

/*
 * After switching on it takes up to a minute until the first values arrive.
 * Without a value the thermal core reports ENODATA to whoever asks and does not
 * retry on its own.
 */
static int s2mpg11_ntc_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct s2mpg11_ntc_sensor *s = thermal_zone_device_priv(tz);
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(s->meter, s->reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*temp = s2mpg11_ntc_to_temp(buf[0] | FIELD_GET(S2MPG11_NTC_HIGH, buf[1]) << 8);
	return 0;
}

static const struct thermal_zone_device_ops s2mpg11_ntc_ops = {
	.get_temp = s2mpg11_ntc_get_temp,
};

/* No threshold may switch the phone off or raise an interrupt */
static int s2mpg11_ntc_clear_thresholds(struct regmap *meter)
{
	unsigned int reg, val;
	int ret;

	for (reg = S2MPG11_METER_NTC_L_WARN0; reg <= S2MPG11_METER_NTC_H_WARN7; reg++) {
		ret = regmap_write(meter, reg, 0);
		if (ret)
			return ret;
	}
	for (reg = S2MPG11_METER_NTC_L_WARN0; reg <= S2MPG11_METER_NTC_H_WARN7; reg++) {
		ret = regmap_read_bypassed(meter, reg, &val);
		if (ret)
			return ret;
		if (val)
			return -EIO;
	}
	return 0;
}

static void s2mpg11_ntc_off(void *data)
{
	struct s2mpg11_ntc *ntc = data;

	regmap_write(ntc->meter, S2MPG11_METER_CTRL3, 0);
}

static int s2mpg11_ntc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	struct regmap *common;
	struct s2mpg11_ntc *ntc;
	unsigned int id, channels = 0;
	int i, ret;

	ntc = devm_kzalloc(dev, sizeof(*ntc), GFP_KERNEL);
	if (!ntc)
		return -ENOMEM;

	common = dev_get_regmap(dev->parent, "common");
	ntc->meter = dev_get_regmap(dev->parent, "meter");
	if (!common || !ntc->meter)
		return dev_err_probe(dev, -ENODEV, "no access to the PMIC\n");

	/*
	 * The first chip revision (ID 0 and 1) powers off at the thresholds in a
	 * different way, Google works around that in the trim registers.
	 */
	ret = regmap_read(common, S2MPG11_COMMON_CHIPID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the chip ID\n");
	if (id <= 1)
		return dev_err_probe(dev, -ENODEV, "chip revision %u is not supported\n", id);

	ret = s2mpg11_ntc_clear_thresholds(ntc->meter);
	if (ret)
		return dev_err_probe(dev, ret, "thresholds not off, sensors stay off\n");

	/*
	 * The power meter in the same block runs since the bootloader and has no
	 * user here. It disturbs the thermistors: twice in 205 s one measurement
	 * of all channels drops to 0.29 of the voltage, which reads as 43 degrees
	 * too much for 6.4 s. So switch it off.
	 */
	ret = regmap_update_bits(ntc->meter, S2MPG11_METER_CTRL1,
				 S2MPG11_NTC_RATE | S2MPG11_POWER_METER,
				 FIELD_PREP(S2MPG11_NTC_RATE, S2MPG11_NTC_RATE_0P15625HZ));
	if (ret)
		return dev_err_probe(dev, ret, "cannot set up the meter\n");

	ret = devm_add_action_or_reset(dev, s2mpg11_ntc_off, ntc);
	if (ret)
		return ret;

	/* Only channels with a thermal zone are connected */
	for (i = 0; i < S2MPG11_NTC_CHANNELS; i++) {
		ntc->sensor[i].meter = ntc->meter;
		ntc->sensor[i].reg = S2MPG11_METER_LPF_DATA_NTC0_1 + 2 * i;

		tz = devm_thermal_of_zone_register(dev, i, &ntc->sensor[i], &s2mpg11_ntc_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tz), "channel %d\n", i);
		}
		channels |= BIT(i);
	}

	ret = regmap_write(ntc->meter, S2MPG11_METER_CTRL3, channels);
	if (ret)
		return dev_err_probe(dev, ret, "cannot switch the sensors on\n");

	return 0;
}

static const struct of_device_id s2mpg11_ntc_of_match[] = {
	{ .compatible = "google,gs101-spmic-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpg11_ntc_of_match);

static struct platform_driver s2mpg11_ntc_driver = {
	.driver = {
		.name = "s2mpg11-thermal",
		.of_match_table = s2mpg11_ntc_of_match,
	},
	.probe = s2mpg11_ntc_probe,
};
module_platform_driver(s2mpg11_ntc_driver);

MODULE_DESCRIPTION("Thermistors at the Samsung S2MPG11 PMIC of the Pixel 6");
MODULE_LICENSE("GPL");

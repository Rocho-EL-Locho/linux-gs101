// SPDX-License-Identifier: GPL-2.0-only
/*
 * 5 V on the USB-C port of the Pixel 6 (OTG), sequence as on Android: Google's
 * max77759_usecase.c (gs101_otg_enable, gs101_to_standby) and max20339.c.
 *
 * Involved are the protection switch MAX20339 (this I2C device), an external
 * voltage converter behind its load switch 1 and the converter in the charger
 * MAX77759 ("chgin-otg", mode 0xa). The charger raises VBUS first, then the
 * external converter takes over and the charger goes back to mode 0. The TCPC
 * closes load switch 1 (EXT_BST_EN, tcpci_maxim_core.c) before it enables this
 * regulator.
 *
 * Deviations: Android's GPIO provider for the MAX20339 is omitted, as is the
 * interrupt (only a message there). If enabling fails, everything is reverted
 * and the error is reported. Local (pixel6), not upstream.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define MAX20339_STATUS1		0x01
#define   MAX20339_STATUS1_VINVALID	BIT(5)
#define MAX20339_STATUS2		0x02
#define   MAX20339_STATUS2_LSW1CLOSED	BIT(0)
#define MAX20339_SW_CNTL		0x0a
#define   MAX20339_SW_CNTL_LSW1EN	BIT(0)
#define MAX20339_IN_CTR			0x10
#define   MAX20339_IN_CTR_SWEN		GENMASK(1, 0)
#define   MAX20339_IN_CTR_SWEN_ON	0x3
#define MAX20339_OVLOSEL		0x11
#define   MAX20339_OVLOSEL_IN		GENMASK(1, 0)
#define   MAX20339_OVLOSEL_IN_5_85V	0x0
#define   MAX20339_OVLOSEL_IN_14_5V	0x2

struct max20339_otg {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *lader;	/* Wandler im MAX77759, Modus 0xa */
	struct gpio_desc *bst_on;	/* externer Wandler an */
	struct gpio_desc *bst_sel;	/* 0 = 5 V, 1 = 7,5 V */
	struct gpio_desc *bst_mode;	/* only for OTG alongside wireless charging */
	bool an;
};

static int max20339_lsw1(struct max20339_otg *o, bool zu)
{
	u32 val;

	return regmap_read_poll_timeout(o->regmap, MAX20339_STATUS2, val,
					!!(val & MAX20339_STATUS2_LSW1CLOSED) == zu,
					5000, 100000);
}

static int max20339_ovlo(struct max20339_otg *o, u32 wert)
{
	return regmap_update_bits(o->regmap, MAX20339_OVLOSEL, MAX20339_OVLOSEL_IN, wert);
}

/* Order as in gs101_to_standby(); the TCPC has already deasserted EXT_BST_EN */
static int max20339_otg_stopp(struct max20339_otg *o)
{
	int ret, i;

	gpiod_set_value_cansleep(o->bst_mode, 0);

	ret = max20339_lsw1(o, false);
	for (i = 0; ret == -ETIMEDOUT && i < 3; i++) {
		regmap_update_bits(o->regmap, MAX20339_SW_CNTL, MAX20339_SW_CNTL_LSW1EN, 0);
		ret = max20339_lsw1(o, false);
	}
	if (ret)
		dev_err(o->dev, "Lastschalter 1 öffnet nicht: %d\n", ret);

	/* even then: without the converter there is no voltage anymore */
	gpiod_set_value_cansleep(o->bst_on, 0);
	msleep(100);
	max20339_ovlo(o, MAX20339_OVLOSEL_IN_14_5V);

	return ret;
}

static int max20339_otg_enable(struct regulator_dev *rdev)
{
	struct max20339_otg *o = rdev_get_drvdata(rdev);
	bool lader_an = false;
	u32 val = 0, st2 = 0;
	int ret;

	/* b/178458456: overvoltage threshold for 5 V */
	ret = max20339_ovlo(o, MAX20339_OVLOSEL_IN_5_85V);
	if (ret)
		return ret;

	ret = max20339_lsw1(o, true);
	if (ret) {
		dev_err(o->dev, "Lastschalter 1 schließt nicht: %d\n", ret);
		goto fehler;
	}

	ret = regulator_enable(o->lader);
	if (ret) {
		dev_err(o->dev, "Wandler im Lader startet nicht: %d\n", ret);
		goto fehler;
	}
	lader_an = true;

	ret = regmap_read_poll_timeout(o->regmap, MAX20339_STATUS1, val,
				       val & MAX20339_STATUS1_VINVALID, 5000, 100000);
	if (ret) {
		dev_err(o->dev, "VBUS kommt nicht hoch: %d (Status %#x)\n", ret, val);
		goto fehler;
	}

	gpiod_set_value_cansleep(o->bst_sel, 0);
	msleep(100);
	gpiod_set_value_cansleep(o->bst_on, 1);
	usleep_range(5000, 5100);

	/* the external converter takes over, the charger goes to mode 0 */
	ret = regulator_disable(o->lader);
	if (ret)
		goto fehler;
	lader_an = false;

	usleep_range(5000, 5100);
	regmap_read(o->regmap, MAX20339_STATUS1, &val);
	regmap_read(o->regmap, MAX20339_STATUS2, &st2);
	if (!(val & MAX20339_STATUS1_VINVALID)) {
		dev_err(o->dev, "VBUS bricht ohne den Lader ein (Status %#x/%#x)\n", val, st2);
		ret = -EIO;
		goto fehler;
	}

	o->an = true;
	dev_info(o->dev, "5 V am USB-C-Anschluss an (Status %#x/%#x)\n", val, st2);
	return 0;

fehler:
	gpiod_set_value_cansleep(o->bst_on, 0);
	if (lader_an)
		regulator_disable(o->lader);
	max20339_ovlo(o, MAX20339_OVLOSEL_IN_14_5V);
	return ret;
}

static int max20339_otg_disable(struct regulator_dev *rdev)
{
	struct max20339_otg *o = rdev_get_drvdata(rdev);

	max20339_otg_stopp(o);
	o->an = false;
	dev_info(o->dev, "5 V am USB-C-Anschluss aus\n");
	return 0;
}

static int max20339_otg_is_enabled(struct regulator_dev *rdev)
{
	struct max20339_otg *o = rdev_get_drvdata(rdev);

	return o->an;
}

static const struct regulator_ops max20339_otg_ops = {
	.enable = max20339_otg_enable,
	.disable = max20339_otg_disable,
	.is_enabled = max20339_otg_is_enabled,
};

static const struct regulator_desc max20339_otg_desc = {
	.name = "usb-otg-vbus",
	.owner = THIS_MODULE,
	.ops = &max20339_otg_ops,
	.type = REGULATOR_VOLTAGE,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static const struct regmap_config max20339_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x2f,
};

static int max20339_otg_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config cfg = { };
	struct regulator_dev *rdev;
	struct max20339_otg *o;
	u32 in_ctr, ovlo;
	int ret;

	o = devm_kzalloc(dev, sizeof(*o), GFP_KERNEL);
	if (!o)
		return -ENOMEM;
	o->dev = dev;

	o->regmap = devm_regmap_init_i2c(client, &max20339_regmap_config);
	if (IS_ERR(o->regmap))
		return PTR_ERR(o->regmap);

	o->lader = devm_regulator_get(dev, "lader");
	if (IS_ERR(o->lader))
		return dev_err_probe(dev, PTR_ERR(o->lader), "Wandler im Lader fehlt\n");

	/* Idle state: external converter off, 5 V selected */
	o->bst_on = devm_gpiod_get(dev, "bst-on", GPIOD_OUT_LOW);
	if (IS_ERR(o->bst_on))
		return dev_err_probe(dev, PTR_ERR(o->bst_on), "bst-on fehlt\n");
	o->bst_sel = devm_gpiod_get(dev, "bst-sel", GPIOD_OUT_LOW);
	if (IS_ERR(o->bst_sel))
		return dev_err_probe(dev, PTR_ERR(o->bst_sel), "bst-sel fehlt\n");
	o->bst_mode = devm_gpiod_get(dev, "bst-mode", GPIOD_OUT_LOW);
	if (IS_ERR(o->bst_mode))
		return dev_err_probe(dev, PTR_ERR(o->bst_mode), "bst-mode fehlt\n");

	ret = regmap_read(o->regmap, MAX20339_OVLOSEL, &ovlo);
	if (!ret)
		ret = regmap_read(o->regmap, MAX20339_IN_CTR, &in_ctr);
	if (ret)
		return dev_err_probe(dev, ret, "MAX20339 antwortet nicht\n");

	/*
	 * Like max20339_init_regs(): threshold 14.5 V (9 V charging), briefly open
	 * the switch to take it over. If the threshold is already set (bootloader),
	 * VBUS stays without interruption.
	 */
	if ((ovlo & MAX20339_OVLOSEL_IN) != MAX20339_OVLOSEL_IN_14_5V) {
		ret = max20339_ovlo(o, MAX20339_OVLOSEL_IN_14_5V);
		if (!ret)
			ret = regmap_write(o->regmap, MAX20339_IN_CTR, 0);
		if (ret)
			return ret;
	}
	ret = regmap_write(o->regmap, MAX20339_IN_CTR, in_ctr | MAX20339_IN_CTR_SWEN_ON);
	if (ret)
		return ret;

	cfg.dev = dev;
	cfg.driver_data = o;
	cfg.of_node = dev->of_node;
	cfg.init_data = of_get_regulator_init_data(dev, dev->of_node, &max20339_otg_desc);
	rdev = devm_regulator_register(dev, &max20339_otg_desc, &cfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev), "Regler anlegen gescheitert\n");

	dev_info(dev, "bereit (OVLOSEL %#x, IN_CTR %#x)\n", ovlo, in_ctr);
	return 0;
}

static const struct of_device_id max20339_otg_of_match[] = {
	{ .compatible = "google,gs101-otg-max20339" },
	{ }
};
MODULE_DEVICE_TABLE(of, max20339_otg_of_match);

static struct i2c_driver max20339_otg_driver = {
	.driver = {
		.name = "max20339-otg",
		.of_match_table = max20339_otg_of_match,
	},
	.probe = max20339_otg_probe,
};
module_i2c_driver(max20339_otg_driver);

MODULE_DESCRIPTION("5-V-Ausgang am USB-C-Anschluss des Pixel 6 (MAX20339, externer Wandler)");
MODULE_LICENSE("GPL");

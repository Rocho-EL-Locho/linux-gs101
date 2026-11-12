// SPDX-License-Identifier: GPL-2.0
/*
 * TI LM3644/LM3644TT – zweikanaliger LED-Blitztreiber, hier nur Dauerlicht
 * (Torch) als LED-Klasse. Lokal für das Pixel 6 (Taschenlampe).
 *
 * Beide Ausgänge leuchten mit demselben Strom (LED2 folgt LED1). Im
 * Ruhezustand liegt HWEN auf Low, der Chip verliert dabei seine Register;
 * sie werden bei jedem Einschalten neu geschrieben.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define LM3644_REG_ENABLE	0x01
#define LM3644_ENABLE_LED1	BIT(0)
#define LM3644_ENABLE_LED2	BIT(1)
#define LM3644_ENABLE_TORCH	(2 << 2)
#define LM3644_ENABLE_TX	BIT(7)		/* Reset-Vorgabe, bleibt gesetzt */
#define LM3644_REG_TORCH1	0x05
#define LM3644_TORCH_LED2_WIE_1	BIT(7)
#define LM3644_TORCH_CODE_MAX	0x7f
#define LM3644_REG_FLAGS1	0x0a
#define LM3644_REG_FLAGS2	0x0b
#define LM3644_REG_ID		0x0c
#define LM3644_ID_MASK		0x3f
#define LM3644_ID_LM3644	0x02
#define LM3644_ID_LM3644TT	0x04

struct lm3644 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *enable;
	struct led_classdev cdev;
	struct mutex lock;	/* Einschalten und Register */
	bool an;
};

static const struct regmap_config lm3644_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x0d,
};

static int lm3644_ein(struct lm3644 *chip)
{
	if (chip->an)
		return 0;
	gpiod_set_value_cansleep(chip->enable, 1);
	/* Datenblatt: I²C frühestens 0,5 ms nach HWEN */
	usleep_range(1000, 2000);
	chip->an = true;
	return 0;
}

static void lm3644_aus(struct lm3644 *chip)
{
	gpiod_set_value_cansleep(chip->enable, 0);
	chip->an = false;
}

static int lm3644_set(struct led_classdev *cdev, enum led_brightness wert)
{
	struct lm3644 *chip = container_of(cdev, struct lm3644, cdev);
	unsigned int f1 = 0, f2 = 0;
	int ret;

	mutex_lock(&chip->lock);
	if (!wert) {
		ret = chip->an ? regmap_write(chip->regmap, LM3644_REG_ENABLE,
					      LM3644_ENABLE_TX) : 0;
		lm3644_aus(chip);
		goto out;
	}

	lm3644_ein(chip);
	/* Helligkeit 1…max entspricht den Stromcodes 0…max-1 */
	ret = regmap_write(chip->regmap, LM3644_REG_TORCH1,
			   LM3644_TORCH_LED2_WIE_1 | (wert - 1));
	if (!ret)
		ret = regmap_write(chip->regmap, LM3644_REG_ENABLE,
				   LM3644_ENABLE_TX | LM3644_ENABLE_TORCH |
				   LM3644_ENABLE_LED1 | LM3644_ENABLE_LED2);
	if (ret) {
		lm3644_aus(chip);
		goto out;
	}
	regmap_read(chip->regmap, LM3644_REG_FLAGS1, &f1);
	regmap_read(chip->regmap, LM3644_REG_FLAGS2, &f2);
	if (f1 || f2)
		dev_warn(chip->dev, "Fehlermerker 0x%02x 0x%02x\n", f1, f2);
out:
	mutex_unlock(&chip->lock);
	return ret;
}

static int lm3644_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct led_init_data init = {};
	struct fwnode_handle *led;
	struct lm3644 *chip;
	unsigned int id, schritt;
	u32 max_ua = 0;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = dev;
	ret = devm_mutex_init(dev, &chip->lock);
	if (ret)
		return ret;

	chip->regmap = devm_regmap_init_i2c(client, &lm3644_regmap);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);

	chip->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(chip->enable))
		return dev_err_probe(dev, PTR_ERR(chip->enable),
				     "enable-gpios fehlt\n");

	lm3644_ein(chip);
	ret = regmap_read(chip->regmap, LM3644_REG_ID, &id);
	lm3644_aus(chip);
	if (ret)
		return dev_err_probe(dev, ret, "Chip antwortet nicht\n");
	id &= LM3644_ID_MASK;
	if (id != LM3644_ID_LM3644 && id != LM3644_ID_LM3644TT)
		return dev_err_probe(dev, -ENODEV, "unbekannte Kennung 0x%02x\n",
				     id);
	/* Torch-Strom je Ausgang: LM3644 1,4 mA/Schritt, LM3644TT 2,8 mA */
	schritt = id == LM3644_ID_LM3644TT ? 2800 : 1400;

	led = device_get_named_child_node(dev, "led");
	if (!led)
		return dev_err_probe(dev, -ENODEV, "Knoten led fehlt\n");
	fwnode_property_read_u32(led, "led-max-microamp", &max_ua);

	chip->cdev.max_brightness = LM3644_TORCH_CODE_MAX + 1;
	if (max_ua) {
		/* I = Code × Schritt + 0,7 × Schritt (Datenblatt) */
		unsigned int code = max_ua > schritt ?
				    (max_ua - schritt * 7 / 10) / schritt : 0;

		chip->cdev.max_brightness =
			min(code, (unsigned int)LM3644_TORCH_CODE_MAX) + 1;
	}
	chip->cdev.brightness_set_blocking = lm3644_set;
	chip->cdev.flags = LED_CORE_SUSPENDRESUME;

	init.fwnode = led;
	init.devicename = "lm3644";
	init.default_label = "torch";
	ret = devm_led_classdev_register_ext(dev, &chip->cdev, &init);
	fwnode_handle_put(led);
	if (ret)
		return dev_err_probe(dev, ret, "LED nicht angemeldet\n");

	dev_info(dev, "Kennung 0x%02x, Torch bis Stufe %u (%u µA je Ausgang)\n",
		 id, chip->cdev.max_brightness,
		 (chip->cdev.max_brightness - 1) * schritt + schritt * 7 / 10);
	return 0;
}

static const struct of_device_id lm3644_of_match[] = {
	{ .compatible = "ti,lm3644" },
	{ }
};
MODULE_DEVICE_TABLE(of, lm3644_of_match);

static struct i2c_driver lm3644_driver = {
	.driver = {
		.name = "leds-lm3644",
		.of_match_table = lm3644_of_match,
	},
	.probe = lm3644_probe,
};
module_i2c_driver(lm3644_driver);

MODULE_DESCRIPTION("TI LM3644 Taschenlampe (Torch) als LED-Klasse");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0
/*
 * TI LM3644/LM3644TT - dual-channel LED flash driver: steady light (torch) and
 * flash as LED flash class and V4L2 sub-device. Local for the Pixel 6.
 *
 * Both outputs light with the same current (LED2 follows LED1). In the
 * idle state HWEN is low, the chip loses its registers then; they are
 * rewritten on every power-on.
 *
 * The flash is started by I2C like in Google's camera HAL, the STROBE pin is
 * not used. The chip ends it by itself after the timeout and clears the mode
 * bits. Limits (current, timeout) come from the device tree.
 *
 * Neither the chip nor the HAL limits how often the flash is started, so a
 * faulty program could keep the LEDs at the flash current. The driver enforces
 * a rest after every flash.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/led-class-flash.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-flash-led-class.h>

#define LM3644_REG_ENABLE	0x01
#define LM3644_ENABLE_LED1	BIT(0)
#define LM3644_ENABLE_LED2	BIT(1)
#define LM3644_ENABLE_TORCH	(2 << 2)
#define LM3644_ENABLE_FLASH	(3 << 2)
#define LM3644_ENABLE_MODE	(3 << 2)
#define LM3644_ENABLE_TX	BIT(7)		/* Reset-Vorgabe, bleibt gesetzt */
#define LM3644_REG_FLASH1	0x03
#define LM3644_FLASH_LED2_WIE_1	BIT(7)
#define LM3644_FLASH_CODE_MAX	0x7f
#define LM3644_FLASH_MIN_UA	10900
#define LM3644_FLASH_STEP_UA	11725
#define LM3644_REG_TORCH1	0x05
#define LM3644_TORCH_LED2_WIE_1	BIT(7)
#define LM3644_TORCH_CODE_MAX	0x7f
#define LM3644_REG_TIMING	0x08
#define LM3644_TIMING_TIMEOUT	0x0f		/* the rest: torch ramp */
#define LM3644_TIMEOUT_LINEAR	9		/* codes 0..9, equal steps */
#define LM3644_REG_FLAGS1	0x0a
#define LM3644_FLAGS1_TIMEOUT	BIT(0)
#define LM3644_FLAGS1_UVLO	BIT(1)
#define LM3644_FLAGS1_TSD	BIT(2)
#define LM3644_FLAGS1_CURRENT	BIT(3)
#define LM3644_FLAGS1_SHORT	(BIT(4) | BIT(5) | BIT(6))	/* LED2, LED1, VOUT */
#define LM3644_REG_FLAGS2	0x0b
#define LM3644_FLAGS2_TEMP	BIT(0)
#define LM3644_FLAGS2_OVP	BIT(1)
#define LM3644_FLAGS2_IVFM	BIT(2)
#define LM3644_REG_ID		0x0c
#define LM3644_ID_MASK		0x3f
#define LM3644_ID_LM3644	0x02
#define LM3644_ID_LM3644TT	0x04

/* The chip ends the flash itself; look after it this much later */
#define LM3644_FLASH_MARGIN_MS	10

/*
 * Rest after a flash, as a multiple of the time the LEDs were lit: 9 is a duty
 * cycle of 10 %. Flash LEDs are usually specified for that with pulses of up to
 * 400 or 500 ms, and for more with short ones; the data of the LEDs in the
 * Pixel 6 is not known. A flash of 200 ms is followed by 1.8 s of rest.
 */
#define LM3644_REST_FACTOR	9

#define LM3644_FAULTS		(LED_FAULT_TIMEOUT | LED_FAULT_UNDER_VOLTAGE |	\
				 LED_FAULT_OVER_TEMPERATURE | LED_FAULT_OVER_CURRENT | \
				 LED_FAULT_SHORT_CIRCUIT | LED_FAULT_OVER_VOLTAGE | \
				 LED_FAULT_INPUT_VOLTAGE | LED_FAULT_LED_OVER_TEMPERATURE)

struct lm3644 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *enable;
	struct led_classdev_flash fled;
	struct v4l2_flash *v4l2;
	struct v4l2_subdev_internal_ops v4l2_ops;	/* with our close() */
	const struct v4l2_subdev_internal_ops *v4l2_core_ops;
	struct delayed_work flash_work;
	struct mutex lock;	/* power-on, registers and all below */
	bool an;
	bool flash;		/* started and not yet seen to have ended */
	unsigned int torch;	/* requested brightness, 0 = off */
	u32 flash_ua;
	u32 timeout_us;
	u32 faults;		/* LED_FAULT_* of the last flash */
	ktime_t flash_start;	/* boot time, also counts in suspend */
	u32 flash_us;		/* timeout of the last flash */
	ktime_t rest_end;	/* no flash before */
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
	/* Datasheet: I²C no earlier than 0.5 ms after HWEN */
	usleep_range(1000, 2000);
	chip->an = true;
	return 0;
}

static void lm3644_aus(struct lm3644 *chip)
{
	gpiod_set_value_cansleep(chip->enable, 0);
	chip->an = false;
}

static struct lm3644 *cdev_to_lm3644(struct led_classdev *cdev)
{
	return container_of(lcdev_to_flcdev(cdev), struct lm3644, fled);
}

/* Reading the flags also clears them, the chip stays off after a fault until then */
static u32 lm3644_read_faults(struct lm3644 *chip)
{
	unsigned int f1 = 0, f2 = 0;
	u32 faults = 0;

	regmap_read(chip->regmap, LM3644_REG_FLAGS1, &f1);
	regmap_read(chip->regmap, LM3644_REG_FLAGS2, &f2);

	if (f1 & LM3644_FLAGS1_TIMEOUT)
		faults |= LED_FAULT_TIMEOUT;
	if (f1 & LM3644_FLAGS1_UVLO)
		faults |= LED_FAULT_UNDER_VOLTAGE;
	if (f1 & LM3644_FLAGS1_TSD)
		faults |= LED_FAULT_OVER_TEMPERATURE;
	if (f1 & LM3644_FLAGS1_CURRENT)
		faults |= LED_FAULT_OVER_CURRENT;
	if (f1 & LM3644_FLAGS1_SHORT)
		faults |= LED_FAULT_SHORT_CIRCUIT;
	if (f2 & LM3644_FLAGS2_OVP)
		faults |= LED_FAULT_OVER_VOLTAGE;
	if (f2 & LM3644_FLAGS2_IVFM)
		faults |= LED_FAULT_INPUT_VOLTAGE;
	if (f2 & LM3644_FLAGS2_TEMP)
		faults |= LED_FAULT_LED_OVER_TEMPERATURE;

	/* The timeout is the normal end of a flash */
	if ((f1 & ~LM3644_FLAGS1_TIMEOUT) || f2)
		dev_warn(chip->dev, "Fehlermerker 0x%02x 0x%02x\n", f1, f2);
	return faults;
}

/* Torch as requested, off if nothing is requested */
static int lm3644_torch(struct lm3644 *chip)
{
	int ret;

	if (!chip->torch) {
		ret = chip->an ? regmap_write(chip->regmap, LM3644_REG_ENABLE,
					      LM3644_ENABLE_TX) : 0;
		lm3644_aus(chip);
		return ret;
	}

	lm3644_ein(chip);
	/* Helligkeit 1…max entspricht den Stromcodes 0…max-1 */
	ret = regmap_write(chip->regmap, LM3644_REG_TORCH1,
			   LM3644_TORCH_LED2_WIE_1 | (chip->torch - 1));
	if (!ret)
		ret = regmap_write(chip->regmap, LM3644_REG_ENABLE,
				   LM3644_ENABLE_TX | LM3644_ENABLE_TORCH |
				   LM3644_ENABLE_LED1 | LM3644_ENABLE_LED2);
	if (ret) {
		lm3644_aus(chip);
		return ret;
	}
	lm3644_read_faults(chip);
	return 0;
}

static int lm3644_set(struct led_classdev *cdev, enum led_brightness wert)
{
	struct lm3644 *chip = cdev_to_lm3644(cdev);
	int ret = 0;

	mutex_lock(&chip->lock);
	chip->torch = wert;
	/* During a flash only remember it, lm3644_flash_end() applies it */
	if (!chip->flash)
		ret = lm3644_torch(chip);
	mutex_unlock(&chip->lock);
	return ret;
}

/* After the flash: collect the flags, then back to torch or off */
static int lm3644_flash_end(struct lm3644 *chip)
{
	ktime_t now;
	s64 lit;
	int ret;

	chip->flash = false;
	ret = regmap_write(chip->regmap, LM3644_REG_ENABLE, LM3644_ENABLE_TX);

	/* The chip has ended it after the timeout at the latest */
	now = ktime_get_boottime();
	lit = min_t(s64, ktime_us_delta(now, chip->flash_start), chip->flash_us);
	chip->rest_end = ktime_add_us(now, lit * LM3644_REST_FACTOR);

	chip->faults = lm3644_read_faults(chip);
	return lm3644_torch(chip) ?: ret;
}

static void lm3644_flash_work(struct work_struct *work)
{
	struct lm3644 *chip = container_of(to_delayed_work(work), struct lm3644,
					   flash_work);

	mutex_lock(&chip->lock);
	if (chip->flash)
		lm3644_flash_end(chip);
	mutex_unlock(&chip->lock);
}

/* LM3644TT: 40..400 ms in steps of 40, then up to 1.6 s; LM3644 a quarter */
static unsigned int lm3644_timeout_code(struct lm3644 *chip)
{
	struct led_flash_setting *t = &chip->fled.timeout;

	return min(chip->timeout_us / t->step - 1, (u32)LM3644_TIMEOUT_LINEAR);
}

static int lm3644_flash_start(struct lm3644 *chip)
{
	unsigned int code = (chip->flash_ua - LM3644_FLASH_MIN_UA) / LM3644_FLASH_STEP_UA;
	int ret;

	if (ktime_before(ktime_get_boottime(), chip->rest_end))
		return -EBUSY;

	lm3644_ein(chip);
	chip->faults = 0;
	chip->flash_us = chip->timeout_us;
	chip->flash_start = ktime_get_boottime();
	ret = regmap_update_bits(chip->regmap, LM3644_REG_TIMING, LM3644_TIMING_TIMEOUT,
				 lm3644_timeout_code(chip));
	ret = ret ?: regmap_write(chip->regmap, LM3644_REG_FLASH1,
				  LM3644_FLASH_LED2_WIE_1 | code);
	ret = ret ?: regmap_write(chip->regmap, LM3644_REG_ENABLE,
				  LM3644_ENABLE_TX | LM3644_ENABLE_FLASH |
				  LM3644_ENABLE_LED1 | LM3644_ENABLE_LED2);
	if (ret) {
		dev_err(chip->dev, "Blitz nicht ausgelöst: %d\n", ret);
		lm3644_flash_end(chip);
		return ret;
	}
	chip->flash = true;
	mod_delayed_work(system_percpu_wq, &chip->flash_work,
			 usecs_to_jiffies(chip->timeout_us) +
			 msecs_to_jiffies(LM3644_FLASH_MARGIN_MS));
	return 0;
}

static struct lm3644 *fled_to_lm3644(struct led_classdev_flash *fled)
{
	return container_of(fled, struct lm3644, fled);
}

static int lm3644_strobe_set(struct led_classdev_flash *fled, bool an)
{
	struct lm3644 *chip = fled_to_lm3644(fled);
	int ret = 0;

	mutex_lock(&chip->lock);
	if (an)
		ret = chip->flash ? -EBUSY : lm3644_flash_start(chip);
	else if (chip->flash)
		ret = lm3644_flash_end(chip);
	mutex_unlock(&chip->lock);
	return ret;
}

static int lm3644_strobe_get(struct led_classdev_flash *fled, bool *an)
{
	struct lm3644 *chip = fled_to_lm3644(fled);
	unsigned int wert;
	int ret = 0;

	mutex_lock(&chip->lock);
	*an = false;
	if (chip->flash) {
		ret = regmap_read(chip->regmap, LM3644_REG_ENABLE, &wert);
		*an = !ret && (wert & LM3644_ENABLE_MODE);
	}
	mutex_unlock(&chip->lock);
	return ret;
}

/* Current and timeout reach the chip with the next flash, it may be off now */
static int lm3644_flash_brightness_set(struct led_classdev_flash *fled, u32 ua)
{
	struct lm3644 *chip = fled_to_lm3644(fled);

	mutex_lock(&chip->lock);
	chip->flash_ua = ua;
	mutex_unlock(&chip->lock);
	return 0;
}

static int lm3644_timeout_set(struct led_classdev_flash *fled, u32 us)
{
	struct lm3644 *chip = fled_to_lm3644(fled);

	mutex_lock(&chip->lock);
	chip->timeout_us = us;
	mutex_unlock(&chip->lock);
	return 0;
}

static int lm3644_fault_get(struct led_classdev_flash *fled, u32 *faults)
{
	struct lm3644 *chip = fled_to_lm3644(fled);

	mutex_lock(&chip->lock);
	*faults = chip->faults;
	mutex_unlock(&chip->lock);
	return 0;
}

static const struct led_flash_ops lm3644_flash_ops = {
	.flash_brightness_set = lm3644_flash_brightness_set,
	.strobe_set = lm3644_strobe_set,
	.strobe_get = lm3644_strobe_get,
	.timeout_set = lm3644_timeout_set,
	.fault_get = lm3644_fault_get,
};

/*
 * Flash limits per output from the device tree. Without them there is no
 * flash, only the torch.
 */
static bool lm3644_flash_limits(struct lm3644 *chip, struct fwnode_handle *led, bool tt)
{
	struct led_flash_setting *i = &chip->fled.brightness;
	struct led_flash_setting *t = &chip->fled.timeout;
	u32 ua, us;

	if (fwnode_property_read_u32(led, "flash-max-microamp", &ua) ||
	    fwnode_property_read_u32(led, "flash-max-timeout-us", &us))
		return false;

	t->step = tt ? 40000 : 10000;
	if (ua < LM3644_FLASH_MIN_UA || us < t->step) {
		dev_warn(chip->dev, "Blitzgrenzen zu klein, Blitz aus\n");
		return false;
	}

	i->min = LM3644_FLASH_MIN_UA;
	i->step = LM3644_FLASH_STEP_UA;
	i->max = i->min + i->step * min((ua - i->min) / i->step,
					(u32)LM3644_FLASH_CODE_MAX);
	i->val = i->max;
	t->min = t->step;
	t->max = t->step * min(us / t->step, (u32)LM3644_TIMEOUT_LINEAR + 1);
	t->val = t->max;
	chip->flash_ua = i->val;
	chip->timeout_us = t->val;
	return true;
}

/*
 * An application that crashes in torch mode, for example during the metering of
 * a flash, must not leave the LEDs on. The V4L2 flash class does not care.
 */
static int lm3644_v4l2_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct lm3644 *chip = container_of(sd->internal_ops, struct lm3644, v4l2_ops);
	struct v4l2_ctrl *mode = v4l2_ctrl_find(sd->ctrl_handler, V4L2_CID_FLASH_LED_MODE);

	if (mode && v4l2_fh_is_singular(&fh->vfh))
		v4l2_ctrl_s_ctrl(mode, V4L2_FLASH_LED_MODE_NONE);
	return chip->v4l2_core_ops->close(sd, fh);
}

static void lm3644_v4l2_release(void *data)
{
	v4l2_flash_release(data);
}

static void lm3644_stop(void *data)
{
	struct lm3644 *chip = data;

	cancel_delayed_work_sync(&chip->flash_work);
	lm3644_aus(chip);
}

static void lm3644_flash_abort(struct lm3644 *chip)
{
	cancel_delayed_work_sync(&chip->flash_work);
	mutex_lock(&chip->lock);
	if (chip->flash)
		lm3644_flash_end(chip);
	mutex_unlock(&chip->lock);
}

/*
 * The LED class device is a child and already asleep: it has set the torch to
 * 0, and restores it on resume.
 */
static int lm3644_suspend(struct device *dev)
{
	lm3644_flash_abort(i2c_get_clientdata(to_i2c_client(dev)));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(lm3644_pm, lm3644_suspend, NULL);

/* Nobody else switches the LEDs off when the phone restarts */
static void lm3644_shutdown(struct i2c_client *client)
{
	struct lm3644 *chip = i2c_get_clientdata(client);

	lm3644_flash_abort(chip);
	mutex_lock(&chip->lock);
	chip->torch = 0;
	lm3644_torch(chip);
	mutex_unlock(&chip->lock);
}

static int lm3644_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_flash_config v4l2_cfg = {};
	struct led_init_data init = {};
	struct led_classdev *cdev;
	struct fwnode_handle *led;
	struct lm3644 *chip;
	unsigned int id, schritt;
	u32 max_ua = 0;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = dev;
	i2c_set_clientdata(client, chip);
	INIT_DELAYED_WORK(&chip->flash_work, lm3644_flash_work);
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

	cdev = &chip->fled.led_cdev;
	cdev->max_brightness = LM3644_TORCH_CODE_MAX + 1;
	if (max_ua) {
		/* I = Code × Schritt + 0,7 × Schritt (Datenblatt) */
		unsigned int code = max_ua > schritt ?
				    (max_ua - schritt * 7 / 10) / schritt : 0;

		cdev->max_brightness =
			min(code, (unsigned int)LM3644_TORCH_CODE_MAX) + 1;
	}
	cdev->brightness_set_blocking = lm3644_set;
	cdev->flags = LED_CORE_SUSPENDRESUME;
	if (lm3644_flash_limits(chip, led, id == LM3644_ID_LM3644TT)) {
		cdev->flags |= LED_DEV_CAP_FLASH;
		chip->fled.ops = &lm3644_flash_ops;
	}

	/* Runs after the LED is gone: devres works backwards */
	ret = devm_add_action_or_reset(dev, lm3644_stop, chip);
	if (ret)
		goto out_led;

	init.fwnode = led;
	init.devicename = "lm3644";
	init.default_label = "torch";
	ret = devm_led_classdev_flash_register_ext(dev, &chip->fled, &init);
	if (ret) {
		dev_err_probe(dev, ret, "LED nicht angemeldet\n");
		goto out_led;
	}

	dev_info(dev, "Kennung 0x%02x, Torch bis Stufe %u (%u µA je Ausgang)\n",
		 id, cdev->max_brightness,
		 (cdev->max_brightness - 1) * schritt + schritt * 7 / 10);

	if (!(cdev->flags & LED_DEV_CAP_FLASH))
		goto out_led;

	dev_info(dev, "Blitz bis %u µA je Ausgang, höchstens %u ms\n",
		 chip->fled.brightness.max, chip->fled.timeout.max / 1000);

	strscpy(v4l2_cfg.dev_name, "lm3644 flash", sizeof(v4l2_cfg.dev_name));
	v4l2_cfg.intensity.min = schritt * 7 / 10;
	v4l2_cfg.intensity.step = schritt;
	v4l2_cfg.intensity.max = v4l2_cfg.intensity.min +
				 (cdev->max_brightness - 1) * schritt;
	v4l2_cfg.intensity.val = v4l2_cfg.intensity.max;
	v4l2_cfg.flash_faults = LM3644_FAULTS;
	chip->v4l2 = v4l2_flash_init(dev, led, &chip->fled, NULL, &v4l2_cfg);
	if (IS_ERR(chip->v4l2)) {
		ret = dev_err_probe(dev, PTR_ERR(chip->v4l2), "V4L2-Blitz\n");
		goto out_led;
	}
	chip->v4l2_core_ops = chip->v4l2->sd.internal_ops;
	chip->v4l2_ops = *chip->v4l2_core_ops;
	chip->v4l2_ops.close = lm3644_v4l2_close;
	chip->v4l2->sd.internal_ops = &chip->v4l2_ops;
	ret = devm_add_action_or_reset(dev, lm3644_v4l2_release, chip->v4l2);

out_led:
	fwnode_handle_put(led);
	return ret;
}

static const struct of_device_id lm3644_of_match[] = {
	{ .compatible = "ti,lm3644" },
	{ }
};
MODULE_DEVICE_TABLE(of, lm3644_of_match);

static struct i2c_driver lm3644_driver = {
	.driver = {
		.name = "leds-lm3644",
		.pm = pm_sleep_ptr(&lm3644_pm),
		.of_match_table = lm3644_of_match,
	},
	.probe = lm3644_probe,
	.shutdown = lm3644_shutdown,
};
module_i2c_driver(lm3644_driver);

MODULE_DESCRIPTION("TI LM3644 Taschenlampe und Blitz als LED-Klasse");
MODULE_LICENSE("GPL");

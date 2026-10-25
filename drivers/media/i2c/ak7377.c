// SPDX-License-Identifier: GPL-2.0
/*
 * Asahi Kasei AK7377 VCM driver, focus lens of the Pixel 6 main camera GN1.
 *
 * Sequences from Google's camera HAL (liblyric_hwl.so, Ak73Family driver,
 * basic variant for the GN1; REA docs/kamera/k6/2026-10-25-k6d-af-rea.md):
 * power ldo1..ldo3, at least 48 ms after power-on before the first access,
 * active mode CONT1 = 0x00 then 4 ms, standby CONT1 = 0x40 then 0.8 ms.
 * The 12-bit position is written as two single byte writes (POSITION1 =
 * DAC >> 4, POSITION2 = (DAC & 0xf) << 4), without a ramp. AUTO_CLIP is not
 * used: it writes the non-volatile memory of the chip.
 *
 * Local for the Pixel 6, not for upstream.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define AK7377_REG_POSITION1	0x00
#define AK7377_REG_POSITION2	0x01
#define AK7377_REG_CONT1	0x02
#define  AK7377_CONT1_ACTIVE	0x00
#define  AK7377_CONT1_STANDBY	0x40
#define AK7377_REG_AD_POSI1	0x84	/* hall readout, 2 bytes */

#define AK7377_MAX_DAC		4095
#define AK7377_POWER_DELAY_US	48000
#define AK7377_ACTIVE_DELAY_US	4000
#define AK7377_STANDBY_DELAY_US	800

static const char * const ak7377_supplies[] = { "ldo1", "ldo2", "ldo3" };

struct ak7377 {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ak7377_supplies)];
	ktime_t power_on;
	bool active;
	int dac;		/* last written position, -1 = none */
};

static inline struct ak7377 *to_ak7377(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ak7377, sd);
}

static int ak7377_write(struct ak7377 *ak, u8 reg, u8 val)
{
	struct i2c_client *client = v4l2_get_subdevdata(&ak->sd);
	int ret = i2c_smbus_write_byte_data(client, reg, val);

	if (ret < 0)
		dev_err(&client->dev, "Schreiben 0x%02x = 0x%02x: %d\n", reg, val, ret);
	return ret < 0 ? ret : 0;
}

static int ak7377_set_position(struct ak7377 *ak, u32 dac)
{
	int ret;

	if (ak->dac == dac)
		return 0;
	ret = ak7377_write(ak, AK7377_REG_POSITION1, dac >> 4);
	ret = ret ?: ak7377_write(ak, AK7377_REG_POSITION2, (dac & 0xf) << 4);
	ak->dac = ret ? -1 : dac;
	return ret;
}

/*
 * Power follows the position requests, not the open file: libcamera keeps
 * the lens open as long as a camera manager runs, the shared supplies of
 * the sensor would stay on. The control executes on every write (the IPA
 * repeats the position with each frame while streaming), off again 2 s
 * after the last request.
 */
static int ak7377_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ak7377 *ak = container_of(ctrl->handler, struct ak7377, ctrls);
	struct device *dev = ak->sd.dev;
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	ret = pm_runtime_resume_and_get(dev);	/* resume writes ctrl->val */
	if (ret)
		return ret;
	if (pm_runtime_active(dev) && ak->active)
		ret = ak7377_set_position(ak, ctrl->val);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	return ret;
}

static const struct v4l2_ctrl_ops ak7377_ctrl_ops = {
	.s_ctrl = ak7377_set_ctrl,
};

static const struct v4l2_subdev_ops ak7377_ops = { };

static int ak7377_power_off(struct device *dev)
{
	struct ak7377 *ak = to_ak7377(dev_get_drvdata(dev));
	int ret;

	if (ak->active) {
		ak7377_write(ak, AK7377_REG_CONT1, AK7377_CONT1_STANDBY);
		usleep_range(AK7377_STANDBY_DELAY_US, AK7377_STANDBY_DELAY_US + 100);
		ak->active = false;
		ak->dac = -1;
	}
	/* HAL: ldo3, 2 ms, ldo2, 1 ms, ldo1 (shared with the sensor) */
	ret = regulator_disable(ak->supplies[2].consumer);
	usleep_range(2000, 2100);
	ret = regulator_disable(ak->supplies[1].consumer) ?: ret;
	usleep_range(1000, 1100);
	return regulator_disable(ak->supplies[0].consumer) ?: ret;
}

static int ak7377_power_on(struct device *dev)
{
	struct ak7377 *ak = to_ak7377(dev_get_drvdata(dev));
	unsigned int i;
	s64 since;
	int ret;

	for (i = 0; i < ARRAY_SIZE(ak->supplies); i++) {
		ret = regulator_enable(ak->supplies[i].consumer);
		if (ret)
			goto err;
		usleep_range(1000, 1100);
	}
	ak->power_on = ktime_get();

	since = ktime_us_delta(ktime_get(), ak->power_on);
	if (since < AK7377_POWER_DELAY_US)
		fsleep(AK7377_POWER_DELAY_US - since);

	ret = ak7377_write(ak, AK7377_REG_CONT1, AK7377_CONT1_ACTIVE);
	if (ret)
		goto err;
	usleep_range(AK7377_ACTIVE_DELAY_US, AK7377_ACTIVE_DELAY_US + 100);
	ak->active = true;

	ret = ak7377_set_position(ak, ak->focus->val);
	if (ret) {
		ak7377_power_off(dev);
		return ret;
	}
	return 0;

err:
	while (i--)
		regulator_disable(ak->supplies[i].consumer);
	return ret;
}

static int ak7377_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ak7377 *ak;
	unsigned int i;
	int ret;

	ak = devm_kzalloc(dev, sizeof(*ak), GFP_KERNEL);
	if (!ak)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(ak7377_supplies); i++)
		ak->supplies[i].supply = ak7377_supplies[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ak->supplies), ak->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Regler\n");

	v4l2_i2c_subdev_init(&ak->sd, client, &ak7377_ops);
	ak->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ak->sd.entity.function = MEDIA_ENT_F_LENS;

	v4l2_ctrl_handler_init(&ak->ctrls, 1);
	/* Start at the low end; libcamera sets the position */
	ak->focus = v4l2_ctrl_new_std(&ak->ctrls, &ak7377_ctrl_ops, V4L2_CID_FOCUS_ABSOLUTE,
				      0, AK7377_MAX_DAC, 1, 0);
	if (ak->ctrls.error) {
		ret = ak->ctrls.error;
		goto err_ctrls;
	}
	ak->focus->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	ak->dac = -1;
	ak->sd.ctrl_handler = &ak->ctrls;

	ret = media_entity_pads_init(&ak->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;

	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 2000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev(&ak->sd);
	if (ret)
		goto err_pm;

	dev_info(dev, "AK7377 bereit\n");
	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&ak->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&ak->ctrls);
	return ret;
}

static void ak7377_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ak7377 *ak = to_ak7377(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ak7377_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ak->ctrls);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ak7377_pm, ak7377_power_off, ak7377_power_on, NULL);

static const struct of_device_id ak7377_of_match[] = {
	{ .compatible = "asahi-kasei,ak7377" },
	{ }
};
MODULE_DEVICE_TABLE(of, ak7377_of_match);

static struct i2c_driver ak7377_driver = {
	.driver = {
		.name = "ak7377",
		.pm = pm_ptr(&ak7377_pm),
		.of_match_table = ak7377_of_match,
	},
	.probe = ak7377_probe,
	.remove = ak7377_remove,
};
module_i2c_driver(ak7377_driver);

MODULE_DESCRIPTION("AK7377 VCM driver (Pixel 6 main camera)");
MODULE_LICENSE("GPL");

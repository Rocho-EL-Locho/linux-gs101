// SPDX-License-Identifier: GPL-2.0
/*
 * ON Semiconductor LC898128, optical image stabilizer of the Pixel 6 main
 * camera (GN1).
 *
 * The chip runs on its own: it boots its firmware from internal flash, reads
 * its own gyroscope and closes the hall loop of the lens shift. The host only
 * selects the operating mode and tells it the focus position. Sequences from
 * Google's camera HAL (OIS-LC8981FAMILY driver, variant of the GN1):
 *
 *  - 16-bit register address, 32-bit big-endian value
 *  - supplies ldo1..ldo3 (shared with sensor and focus lens), first access
 *    320 ms after power-on, no firmware download
 *  - before every command wait until bit 24 of the status register is clear
 *  - only changed values are written, in the order servo, state, still/movie,
 *    shift correction, standby
 *  - before power-off the chip is put into standby, no further access
 *
 * Unlike there, the state after power-on is taken as unknown and everything is
 * written once: the supplies are shared, so the chip may have kept its power
 * and still be in the standby of the last use.
 *
 * The internal flash also holds the factory calibration (gyro gain, hall,
 * servo filters). It is written through the 0xc000/0xd000 window and a few
 * commands. This driver never does that: every write passes lc898128_write(),
 * which only lets the mode and focus registers through. There is deliberately
 * no regmap and no raw register access from user space.
 *
 * Local for the Pixel 6, not for upstream.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>

#define LC898128_REG_SERVO		0xf010
#define  LC898128_SERVO_ON		0x00000003
#define  LC898128_SERVO_OFF		0x00030000
#define LC898128_REG_STATE		0xf012	/* 1 = stabilize, 0 = centre */
#define LC898128_REG_SCENE		0xf013
#define  LC898128_SCENE_MOVIE		0x00000002
#define  LC898128_SCENE_STILL		0x00000003
#define LC898128_REG_FOCUS		0xf01a	/* AK7377 DAC / 4 */
#define LC898128_REG_SHIFT_CORR		0xf01c
#define LC898128_REG_STANDBY		0xf01f
#define  LC898128_STANDBY_OFF		0x00000000
#define  LC898128_STANDBY_ON		0x00000003
#define LC898128_REG_STATUS		0xf100
#define  LC898128_STATUS_BUSY		BIT(24)

#define LC898128_BOOT_MS		320
#define LC898128_READY_US		20000
#define LC898128_FOCUS_MAX		4095	/* AK7377 DAC */
/*
 * Longer than the sensor (1 s) and the focus lens (2 s) hold the supplies. As
 * long as they do, the chip is powered anyway, and a camera that starts again
 * within that time is stabilized from its first frame.
 */
#define LC898128_AUTOSUSPEND_MS		2500

/* Private controls, no standard ones exist for this */
#define LC898128_CID_MODE		(V4L2_CID_USER_BASE + 0x1f00)
#define LC898128_CID_FOCUS		(V4L2_CID_USER_BASE + 0x1f01)

enum lc898128_mode {
	LC898128_MODE_STANDBY,	/* servo off, no power requested */
	LC898128_MODE_OFF,	/* lens held in the centre */
	LC898128_MODE_STILL,
	LC898128_MODE_MOVIE,
};

static const char * const lc898128_mode_menu[] = {
	"Standby", "Off", "Still", "Movie", NULL
};

static const char * const lc898128_supplies[] = { "ldo1", "ldo2", "ldo3" };

/* Mode registers in the order in which they are written */
enum { SERVO, STATE, SCENE, SHIFT_CORR, STANDBY, NUM_MODE_REGS };

static const u16 lc898128_mode_regs[NUM_MODE_REGS] = {
	[SERVO]		= LC898128_REG_SERVO,
	[STATE]		= LC898128_REG_STATE,
	[SCENE]		= LC898128_REG_SCENE,
	[SHIFT_CORR]	= LC898128_REG_SHIFT_CORR,
	[STANDBY]	= LC898128_REG_STANDBY,
};

struct lc898128 {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *mode;
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898128_supplies)];
	struct delayed_work boot_work;

	/* Protects everything below and the chip access */
	struct mutex lock;
	bool ready;		/* booted and answering */
	bool failed;		/* gave up until the next power-on */
	enum lc898128_mode want_mode;
	int want_focus;		/* DAC, -1 = never set */
	int focus;		/* last value written to the chip, -1 = unknown */
	u32 regs[NUM_MODE_REGS];
	unsigned long known;	/* which of regs[] the chip has for sure */
};

static inline struct lc898128 *to_lc898128(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898128, sd);
}

static int lc898128_read(struct lc898128 *ois, u16 reg, u32 *val)
{
	struct i2c_client *client = ois->client;
	__be16 addr = cpu_to_be16(reg);
	__be32 data;
	struct i2c_msg msgs[] = {
		{
			.addr = client->addr,
			.len = sizeof(addr),
			.buf = (u8 *)&addr,
		}, {
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = sizeof(data),
			.buf = (u8 *)&data,
		},
	};
	int ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;
	*val = be32_to_cpu(data);
	return 0;
}

static int lc898128_wait_ready(struct lc898128 *ois)
{
	u32 status = 0;
	int err, ret;

	ret = read_poll_timeout(lc898128_read, err,
				err || !(status & LC898128_STATUS_BUSY),
				500, LC898128_READY_US, false,
				ois, LC898128_REG_STATUS, &status);
	return err ?: ret;
}

/*
 * The only place that writes to the chip. Everything that is not listed is
 * refused: 0xc000/0xd000 is the window to the internal flash, other 0xf0xx
 * commands store calibration data.
 */
static int lc898128_write(struct lc898128 *ois, u16 reg, u32 val)
{
	struct i2c_client *client = ois->client;
	u8 buf[6];
	int ret;

	switch (reg) {
	case LC898128_REG_SERVO:
	case LC898128_REG_STATE:
	case LC898128_REG_SCENE:
	case LC898128_REG_FOCUS:
	case LC898128_REG_SHIFT_CORR:
	case LC898128_REG_STANDBY:
		break;
	default:
		dev_WARN_ONCE(&client->dev, 1, "write to 0x%04x refused\n", reg);
		return -EPERM;
	}

	ret = lc898128_wait_ready(ois);
	if (ret) {
		dev_err(&client->dev, "not ready before 0x%04x: %d\n", reg, ret);
		return ret;
	}

	put_unaligned_be16(reg, buf);
	put_unaligned_be32(val, buf + 2);
	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret != sizeof(buf)) {
		ret = ret < 0 ? ret : -EIO;
		dev_err(&client->dev, "write 0x%04x = 0x%08x: %d\n", reg, val, ret);
		return ret;
	}
	return 0;
}

static int lc898128_set_reg(struct lc898128 *ois, unsigned int idx, u32 val)
{
	int ret;

	if (test_bit(idx, &ois->known) && ois->regs[idx] == val)
		return 0;
	/* After an error nobody knows whether the chip took the value */
	__clear_bit(idx, &ois->known);
	ret = lc898128_write(ois, lc898128_mode_regs[idx], val);
	if (!ret) {
		ois->regs[idx] = val;
		__set_bit(idx, &ois->known);
	}
	return ret;
}

static int lc898128_apply_mode(struct lc898128 *ois, enum lc898128_mode mode)
{
	bool active = mode == LC898128_MODE_STILL || mode == LC898128_MODE_MOVIE;
	int ret;

	ret = lc898128_set_reg(ois, SERVO, mode == LC898128_MODE_STANDBY ?
			       LC898128_SERVO_OFF : LC898128_SERVO_ON);
	ret = ret ?: lc898128_set_reg(ois, STATE, active);
	if (active)
		ret = ret ?: lc898128_set_reg(ois, SCENE, mode == LC898128_MODE_MOVIE ?
					      LC898128_SCENE_MOVIE : LC898128_SCENE_STILL);
	ret = ret ?: lc898128_set_reg(ois, SHIFT_CORR, 1);
	if (mode == LC898128_MODE_STANDBY)
		ret = ret ?: lc898128_set_reg(ois, STANDBY, LC898128_STANDBY_ON);
	return ret;
}

static int lc898128_apply_focus(struct lc898128 *ois)
{
	int focus = ois->want_focus / 4;
	int ret;

	if (ois->want_focus < 0 || ois->focus == focus)
		return 0;
	ret = lc898128_write(ois, LC898128_REG_FOCUS, focus);
	if (!ret)
		ois->focus = focus;
	return ret;
}

/*
 * Leave standby first. The focus position comes before the mode, the chip needs
 * it for the shift correction.
 */
static int lc898128_apply(struct lc898128 *ois)
{
	lockdep_assert_held(&ois->lock);

	if (!ois->ready)
		return ois->failed ? -EIO : 0;	/* boot_work catches up */
	if (ois->want_mode == LC898128_MODE_STANDBY)
		return lc898128_apply_mode(ois, ois->want_mode);
	return lc898128_set_reg(ois, STANDBY, LC898128_STANDBY_OFF) ?:
	       lc898128_apply_focus(ois) ?:
	       lc898128_apply_mode(ois, ois->want_mode);
}

static void lc898128_boot_work(struct work_struct *work)
{
	struct lc898128 *ois = container_of(to_delayed_work(work), struct lc898128,
					    boot_work);
	int ret;

	mutex_lock(&ois->lock);
	ret = lc898128_wait_ready(ois);
	if (!ret) {
		ois->ready = true;
		ret = lc898128_apply(ois);
	}
	if (ret) {
		/* The camera works without, the lens stays as the chip left it */
		dev_err(&ois->client->dev, "no stabilization: %d\n", ret);
		ois->ready = false;
		ois->failed = true;
	}
	mutex_unlock(&ois->lock);
}

/*
 * Runtime PM is held in every mode but standby. On an error the old mode stays
 * in effect here as well, because the control keeps its old value and would
 * not call the driver for a change back.
 */
static int lc898128_set_mode(struct lc898128 *ois, enum lc898128_mode mode)
{
	struct device *dev = &ois->client->dev;
	enum lc898128_mode old = ois->want_mode;	/* only changed here */
	int ret;

	if (mode == old)
		return 0;

	if (old == LC898128_MODE_STANDBY) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			return ret;
	}

	mutex_lock(&ois->lock);
	ois->want_mode = mode;
	ret = lc898128_apply(ois);
	if (mode == LC898128_MODE_STANDBY)
		ret = 0;	/* the supplies go off in any case */
	if (ret)
		ois->want_mode = old;
	mutex_unlock(&ois->lock);

	if (ois->want_mode != LC898128_MODE_STANDBY)
		return ret;
	if (ois->failed)
		pm_runtime_put_sync_suspend(dev);	/* the next start is a new try */
	else
		pm_runtime_put_autosuspend(dev);
	return ret;
}

/* Called with the lock of the control handler held */
static int lc898128_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898128 *ois = container_of(ctrl->handler, struct lc898128, ctrls);
	int ret;

	switch (ctrl->id) {
	case LC898128_CID_MODE:
		return lc898128_set_mode(ois, ctrl->val);
	case LC898128_CID_FOCUS:
		mutex_lock(&ois->lock);
		ois->want_focus = ctrl->val;
		/* In standby apply() catches up on the way out */
		ret = ois->ready && ois->want_mode != LC898128_MODE_STANDBY ?
		      lc898128_apply_focus(ois) : 0;
		mutex_unlock(&ois->lock);
		return ret;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops lc898128_ctrl_ops = {
	.s_ctrl = lc898128_set_ctrl,
};

static const struct v4l2_ctrl_config lc898128_mode_ctrl = {
	.ops = &lc898128_ctrl_ops,
	.id = LC898128_CID_MODE,
	.name = "Stabilization Mode",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = LC898128_MODE_MOVIE,
	.def = LC898128_MODE_STANDBY,
	.qmenu = lc898128_mode_menu,
};

static const struct v4l2_ctrl_config lc898128_focus_ctrl = {
	.ops = &lc898128_ctrl_ops,
	.id = LC898128_CID_FOCUS,
	.name = "Focus Position",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.max = LC898128_FOCUS_MAX,
	.step = 1,
};

/* A crashed camera application must not leave the servo powered */
static int lc898128_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct lc898128 *ois = to_lc898128(sd);

	if (v4l2_fh_is_singular(&fh->vfh))
		v4l2_ctrl_s_ctrl(ois->mode, LC898128_MODE_STANDBY);
	return 0;
}

static const struct v4l2_subdev_internal_ops lc898128_internal_ops = {
	.close = lc898128_close,
};

static const struct v4l2_subdev_ops lc898128_ops = { };

static int lc898128_power_off(struct device *dev)
{
	struct lc898128 *ois = to_lc898128(dev_get_drvdata(dev));
	int ret;

	cancel_delayed_work_sync(&ois->boot_work);

	mutex_lock(&ois->lock);
	/* Already in standby unless the system suspends while streaming */
	if (ois->ready)
		lc898128_apply_mode(ois, LC898128_MODE_STANDBY);
	ois->ready = false;
	mutex_unlock(&ois->lock);

	/* Same order as the focus lens: ldo3, 2 ms, ldo2, 1 ms, ldo1 */
	ret = regulator_disable(ois->supplies[2].consumer);
	usleep_range(2000, 2100);
	ret = regulator_disable(ois->supplies[1].consumer) ?: ret;
	usleep_range(1000, 1100);
	return regulator_disable(ois->supplies[0].consumer) ?: ret;
}

/*
 * The chip needs 320 ms before the first access. Nobody waits for that here:
 * boot_work applies focus position and mode once the time is over. If the
 * sensor already holds the supplies the chip is up earlier, but there is no
 * way to tell.
 */
static int lc898128_power_on(struct device *dev)
{
	struct lc898128 *ois = to_lc898128(dev_get_drvdata(dev));
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(ois->supplies); i++) {
		ret = regulator_enable(ois->supplies[i].consumer);
		if (ret)
			goto err;
		usleep_range(1000, 1100);
	}

	mutex_lock(&ois->lock);
	ois->ready = false;
	ois->failed = false;
	ois->focus = -1;
	ois->known = 0;
	mutex_unlock(&ois->lock);
	schedule_delayed_work(&ois->boot_work, msecs_to_jiffies(LC898128_BOOT_MS));
	return 0;

err:
	while (i--)
		regulator_disable(ois->supplies[i].consumer);
	return ret;
}

/*
 * No chip access here: the camera graph is only complete with this driver, a
 * silent stabilizer must not take the cameras with it.
 */
static int lc898128_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lc898128 *ois;
	unsigned int i;
	int ret;

	ois = devm_kzalloc(dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;
	ois->client = client;
	ois->want_mode = LC898128_MODE_STANDBY;
	ois->want_focus = -1;
	INIT_DELAYED_WORK(&ois->boot_work, lc898128_boot_work);
	ret = devm_mutex_init(dev, &ois->lock);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(lc898128_supplies); i++)
		ois->supplies[i].supply = lc898128_supplies[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ois->supplies), ois->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	v4l2_i2c_subdev_init(&ois->sd, client, &lc898128_ops);
	ois->sd.internal_ops = &lc898128_internal_ops;
	ois->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	/*
	 * Not MEDIA_ENT_F_LENS: libcamera takes that for the focus lens of the
	 * sensor. No function describes a stabilizer, the media core notes that
	 * with a warning.
	 */
	ois->sd.entity.function = MEDIA_ENT_F_V4L2_SUBDEV_UNKNOWN;

	v4l2_ctrl_handler_init(&ois->ctrls, 2);
	ois->mode = v4l2_ctrl_new_custom(&ois->ctrls, &lc898128_mode_ctrl, NULL);
	v4l2_ctrl_new_custom(&ois->ctrls, &lc898128_focus_ctrl, NULL);
	if (ois->ctrls.error) {
		ret = ois->ctrls.error;
		goto err_ctrls;
	}
	ois->sd.ctrl_handler = &ois->ctrls;

	ret = media_entity_pads_init(&ois->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;

	pm_runtime_set_autosuspend_delay(dev, LC898128_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&ois->sd);
	if (ret)
		goto err_pm;
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_dont_use_autosuspend(dev);
	media_entity_cleanup(&ois->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&ois->ctrls);
	return ret;
}

static void lc898128_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898128 *ois = to_lc898128(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		lc898128_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	pm_runtime_dont_use_autosuspend(&client->dev);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ois->ctrls);
}

static DEFINE_RUNTIME_DEV_PM_OPS(lc898128_pm, lc898128_power_off, lc898128_power_on, NULL);

static const struct of_device_id lc898128_of_match[] = {
	{ .compatible = "onnn,lc898128" },
	{ }
};
MODULE_DEVICE_TABLE(of, lc898128_of_match);

static struct i2c_driver lc898128_driver = {
	.driver = {
		.name = "lc898128",
		.pm = pm_ptr(&lc898128_pm),
		.of_match_table = lc898128_of_match,
	},
	.probe = lc898128_probe,
	.remove = lc898128_remove,
};
module_i2c_driver(lc898128_driver);

MODULE_DESCRIPTION("LC898128 optical image stabilizer (Pixel 6 main camera)");
MODULE_LICENSE("GPL");

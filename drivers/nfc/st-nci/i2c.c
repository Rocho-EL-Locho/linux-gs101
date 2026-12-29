// SPDX-License-Identifier: GPL-2.0-only
/*
 * I2C Link Layer for ST NCI NFC controller familly based Driver
 * Copyright (C) 2014-2015 STMicroelectronics SAS. All rights reserved.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/gpio/consumer.h>
#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/nfc.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include "st-nci.h"

#define DRIVER_DESC "NCI NFC driver for ST_NCI"

/* ndlc header */
#define ST_NCI_FRAME_HEADROOM 1
#define ST_NCI_FRAME_TAILROOM 0
#define ST_NCI_RAW_FRAME_HEADROOM 0

#define ST_NCI_I2C_MIN_SIZE 4   /* PCB(1) + NCI Packet header(3) */
#define ST_NCI_NCI_HDR_SIZE 3   /* raw NCI: MT/PBF/GID + OID + len */
#define ST_NCI_IDLE_BYTE 0x7e   /* raw NCI: nothing to send */
#define ST_NCI_MAX_BAD_READS 50 /* raw NCI: then give up until reopened */

#define ST_NCI_I2C_MAX_SIZE 250 /* req 4.2.1 */

/* flags, raw NCI only */
#define ST_NCI_I2C_IRQ_ON 0

enum st_nci_i2c_proto {
	ST_NCI_I2C_PROTO_NDLC = 0,
	ST_NCI_I2C_PROTO_RAW_NCI,
};

#define ST_NCI_DRIVER_NAME "st_nci"
#define ST_NCI_I2C_DRIVER_NAME "st_nci_i2c"

struct st_nci_i2c_phy {
	struct i2c_client *i2c_dev;
	struct llt_ndlc *ndlc;

	bool irq_active;
	bool raw_nci;
	unsigned long flags;
	unsigned int bad_reads;
	struct mutex raw_lock;	/* one raw frame at a time on the bus */

	struct gpio_desc *gpiod_reset;

	struct st_nci_se_status se_status;
};

static void st_nci_i2c_set_running(struct st_nci_i2c_phy *phy, bool running)
{
	if (gpiod_is_active_low(phy->gpiod_reset))
		running = !running;

	gpiod_set_value_cansleep(phy->gpiod_reset, running);
}

/*
 * Two pulses with the times of Android's st21nfc driver: the first one only
 * takes the chip out of its quick boot mode. The interrupt goes on last; its
 * first cause is the CORE_RESET_NTF that ends the reset.
 */
static int st_nci_i2c_enable_raw(void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;

	st_nci_i2c_set_running(phy, false);
	msleep(20);
	st_nci_i2c_set_running(phy, true);
	usleep_range(10000, 11000);
	st_nci_i2c_set_running(phy, false);
	msleep(20);
	st_nci_i2c_set_running(phy, true);

	phy->bad_reads = 0;
	if (!test_and_set_bit(ST_NCI_I2C_IRQ_ON, &phy->flags))
		enable_irq(phy->i2c_dev->irq);

	return 0;
}

/* The chip keeps running, as on Android; only the interrupt goes off. */
static void st_nci_i2c_disable_raw(void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;

	if (test_and_clear_bit(ST_NCI_I2C_IRQ_ON, &phy->flags))
		disable_irq_nosync(phy->i2c_dev->irq);
	synchronize_irq(phy->i2c_dev->irq);
}

static int st_nci_i2c_enable(void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;

	/*
	 * Existing DTS uses GPIO_ACTIVE_HIGH and treats logical 1 as
	 * chip-running. GPIO_ACTIVE_LOW: logical 1 asserts reset
	 * (physical LOW).
	 */
	if (gpiod_is_active_low(phy->gpiod_reset)) {
		gpiod_set_value(phy->gpiod_reset, 1);
		usleep_range(10000, 15000);
		gpiod_set_value(phy->gpiod_reset, 0);
	} else {
		gpiod_set_value(phy->gpiod_reset, 0);
		usleep_range(10000, 15000);
		gpiod_set_value(phy->gpiod_reset, 1);
	}
	usleep_range(80000, 85000);

	if (phy->ndlc->powered == 0 && phy->irq_active == 0) {
		enable_irq(phy->i2c_dev->irq);
		phy->irq_active = true;
	}

	return 0;
}

static void st_nci_i2c_disable(void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;

	disable_irq_nosync(phy->i2c_dev->irq);
	phy->irq_active = false;
}

/*
 * In standby the chip does not acknowledge its address until it is awake.
 * Android's HAL tries three times, 4 ms apart, and again after 500 ms, as some
 * chips are away for that long.
 */
static int st_nci_i2c_write_raw(struct st_nci_i2c_phy *phy, struct sk_buff *skb)
{
	int i, r;

	for (i = 0; i < 6; i++) {
		if (i == 3)
			msleep(500);
		else if (i)
			usleep_range(4000, 5000);

		mutex_lock(&phy->raw_lock);
		r = i2c_master_send(phy->i2c_dev, skb->data, skb->len);
		mutex_unlock(&phy->raw_lock);
		if (r >= 0)
			break;
	}

	if (r < 0)
		return r;

	return r == skb->len ? 0 : -EREMOTEIO;
}

/*
 * Writing a frame must not return the number of written bytes.
 * It must return either zero for success, or <0 for error.
 * In addition, it must not alter the skb
 */
static int st_nci_i2c_write(void *phy_id, struct sk_buff *skb)
{
	int r;
	struct st_nci_i2c_phy *phy = phy_id;
	struct i2c_client *client = phy->i2c_dev;

	if (phy->ndlc->hard_fault != 0)
		return phy->ndlc->hard_fault;

	if (phy->raw_nci)
		return st_nci_i2c_write_raw(phy, skb);

	r = i2c_master_send(client, skb->data, skb->len);
	if (r < 0) {  /* Retry, chip was in standby */
		usleep_range(1000, 4000);
		r = i2c_master_send(client, skb->data, skb->len);
	}

	if (r >= 0) {
		if (r != skb->len)
			r = -EREMOTEIO;
		else
			r = 0;
	}

	return r;
}

/*
 * Every part of a frame is tried again if the chip does not answer, not only
 * the first one: what is left of a dropped frame would be taken for the next.
 */
static int st_nci_i2c_recv_raw(struct st_nci_i2c_phy *phy, u8 *buf, int len)
{
	int i, r;

	for (i = 0; i < 3; i++) {
		if (i)
			usleep_range(4000, 5000);

		r = i2c_master_recv(phy->i2c_dev, buf, len);
		if (r >= 0)
			break;
	}

	return r == len ? 0 : -EREMOTEIO;
}

/*
 * Reads a raw NCI frame and returns it in a newly allocated sk_buff.
 *
 * With nothing to send the chip answers a read with idle bytes (0x7e), and it
 * may still put some of them in front of a frame. 0x7e cannot start a frame
 * (a notification of the reserved group 0xe). Like Android's st21nfc driver
 * and HAL, skip them and complete the header; dropping the header instead
 * would shift all following reads.
 *
 * returns 0, or one of the errors of st_nci_i2c_read(), or
 * -ENODATA : only idle bytes
 */
static int st_nci_i2c_read_raw(struct st_nci_i2c_phy *phy,
			       struct sk_buff **skb)
{
	u8 hdr[ST_NCI_NCI_HDR_SIZE];
	int idle, len, r;

	/* no command between the header and the payload */
	guard(mutex)(&phy->raw_lock);

	r = st_nci_i2c_recv_raw(phy, hdr, sizeof(hdr));
	if (r)
		return r;

	for (idle = 0; idle < sizeof(hdr); idle++)
		if (hdr[idle] != ST_NCI_IDLE_BYTE)
			break;

	if (idle == sizeof(hdr))
		return -ENODATA;

	if (idle) {
		memmove(hdr, hdr + idle, sizeof(hdr) - idle);
		r = st_nci_i2c_recv_raw(phy, hdr + sizeof(hdr) - idle, idle);
		if (r)
			return r;
	}

	len = hdr[2];
	*skb = alloc_skb(sizeof(hdr) + len, GFP_KERNEL);
	if (!*skb)
		return -ENOMEM;

	skb_put_data(*skb, hdr, sizeof(hdr));
	if (!len)
		return 0;

	r = st_nci_i2c_recv_raw(phy, skb_put(*skb, len), len);
	if (r) {
		kfree_skb(*skb);
		*skb = NULL;
	}

	return r;
}

/*
 * Reads an ndlc frame and returns it in a newly allocated sk_buff.
 * returns:
 * 0 : if received frame is complete
 * -EREMOTEIO : i2c read error (fatal)
 * -EBADMSG : frame was incorrect and discarded
 * -ENOMEM : cannot allocate skb, frame dropped
 */
static int st_nci_i2c_read(struct st_nci_i2c_phy *phy,
				 struct sk_buff **skb)
{
	int r;
	u8 len;
	u8 buf[ST_NCI_I2C_MAX_SIZE];
	struct i2c_client *client = phy->i2c_dev;

	r = i2c_master_recv(client, buf, ST_NCI_I2C_MIN_SIZE);
	if (r < 0) {  /* Retry, chip was in standby */
		usleep_range(1000, 4000);
		r = i2c_master_recv(client, buf, ST_NCI_I2C_MIN_SIZE);
	}

	if (r != ST_NCI_I2C_MIN_SIZE)
		return -EREMOTEIO;

	len = be16_to_cpu(*(__be16 *) (buf + 2));
	if (len > ST_NCI_I2C_MAX_SIZE) {
		nfc_err(&client->dev, "invalid frame len\n");
		return -EBADMSG;
	}

	*skb = alloc_skb(ST_NCI_I2C_MIN_SIZE + len, GFP_KERNEL);
	if (*skb == NULL)
		return -ENOMEM;

	skb_reserve(*skb, ST_NCI_I2C_MIN_SIZE);
	skb_put(*skb, ST_NCI_I2C_MIN_SIZE);
	memcpy((*skb)->data, buf, ST_NCI_I2C_MIN_SIZE);

	if (!len)
		return 0;

	r = i2c_master_recv(client, buf, len);
	if (r != len) {
		kfree_skb(*skb);
		return -EREMOTEIO;
	}

	skb_put(*skb, len);
	memcpy((*skb)->data + ST_NCI_I2C_MIN_SIZE, buf, len);

	return 0;
}

/*
 * Reads an ndlc frame from the chip.
 *
 * On ST_NCI, IRQ goes in idle state when read starts.
 */
static irqreturn_t st_nci_irq_thread_fn(int irq, void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;
	struct sk_buff *skb = NULL;
	int r;

	if (!phy || !phy->ndlc || irq != phy->i2c_dev->irq) {
		WARN_ON_ONCE(1);
		return IRQ_NONE;
	}

	if (phy->ndlc->hard_fault)
		return IRQ_HANDLED;

	if (!phy->ndlc->powered) {
		st_nci_i2c_disable(phy);
		return IRQ_HANDLED;
	}

	r = st_nci_i2c_read(phy, &skb);
	if (r == -EREMOTEIO || r == -ENOMEM || r == -EBADMSG || r == -ENODATA)
		return IRQ_HANDLED;

	ndlc_recv(phy->ndlc, skb);

	return IRQ_HANDLED;
}

static const struct nfc_phy_ops i2c_phy_ops = {
	.write = st_nci_i2c_write,
	.enable = st_nci_i2c_enable,
	.disable = st_nci_i2c_disable,
};

static const struct nfc_phy_ops i2c_raw_phy_ops = {
	.write = st_nci_i2c_write,
	.enable = st_nci_i2c_enable_raw,
	.disable = st_nci_i2c_disable_raw,
};

static irqreturn_t st_nci_irq_raw_thread_fn(int irq, void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;
	struct sk_buff *skb = NULL;
	int r;

	r = st_nci_i2c_read_raw(phy, &skb);
	if (!r) {
		phy->bad_reads = 0;
		ndlc_recv(phy->ndlc, skb);
		return IRQ_HANDLED;
	}

	/* the interrupt is level triggered, do not spin on a dead chip */
	if (++phy->bad_reads >= ST_NCI_MAX_BAD_READS &&
	    test_and_clear_bit(ST_NCI_I2C_IRQ_ON, &phy->flags)) {
		nfc_err(&phy->i2c_dev->dev, "no valid frame (%d), giving up\n", r);
		disable_irq_nosync(irq);
	}

	return IRQ_HANDLED;
}

static const struct acpi_gpio_params reset_gpios = { 1, 0, false };

static const struct acpi_gpio_mapping acpi_st_nci_gpios[] = {
	{ "reset-gpios", &reset_gpios, 1 },
	{},
};

static int st_nci_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct st_nci_i2c_phy *phy;
	int r;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		nfc_err(&client->dev, "Need I2C_FUNC_I2C\n");
		return -ENODEV;
	}

	phy = devm_kzalloc(dev, sizeof(struct st_nci_i2c_phy), GFP_KERNEL);
	if (!phy)
		return -ENOMEM;

	phy->i2c_dev = client;
	phy->raw_nci = (uintptr_t)device_get_match_data(dev) ==
			ST_NCI_I2C_PROTO_RAW_NCI;

	mutex_init(&phy->raw_lock);

	i2c_set_clientdata(client, phy);

	r = devm_acpi_dev_add_driver_gpios(dev, acpi_st_nci_gpios);
	if (r)
		dev_dbg(dev, "Unable to add GPIO mapping table\n");

	r = devm_regulator_get_enable_optional(dev, "vdd-io");
	if (r && r != -ENODEV)
		return dev_err_probe(dev, r, "failed to enable vdd-io\n");

	/* raw NCI: st_nci_probe() takes the clock, for the time it is needed */
	if (!phy->raw_nci) {
		r = PTR_ERR_OR_ZERO(devm_clk_get_optional_enabled(dev, NULL));
		if (r)
			return dev_err_probe(dev, r, "failed to enable clock\n");
	}

	/* Get RESET GPIO */
	phy->gpiod_reset = devm_gpiod_get(dev, "reset",
					  phy->raw_nci ? GPIOD_ASIS :
							 GPIOD_OUT_HIGH);
	if (IS_ERR(phy->gpiod_reset)) {
		nfc_err(dev, "Unable to get RESET GPIO\n");
		return -ENODEV;
	}

	if (phy->raw_nci) {
		/* running from the start, without a glitch on the line */
		r = !gpiod_is_active_low(phy->gpiod_reset);
		r = gpiod_direction_output(phy->gpiod_reset, r);
		if (r)
			return dev_err_probe(dev, r, "failed to set reset\n");

		/* off until the chip is opened, which registering it allows */
		r = devm_request_threaded_irq(dev, client->irq, NULL,
					      st_nci_irq_raw_thread_fn,
					      IRQF_ONESHOT | IRQF_NO_AUTOEN,
					      ST_NCI_DRIVER_NAME, phy);
		if (r)
			return dev_err_probe(dev, r, "failed to request IRQ\n");
	}

	phy->se_status.is_ese_present =
				device_property_read_bool(dev, "ese-present");
	phy->se_status.is_uicc_present =
				device_property_read_bool(dev, "uicc-present");

	r = ndlc_probe(phy, phy->raw_nci ? &i2c_raw_phy_ops : &i2c_phy_ops,
			&client->dev,
			phy->raw_nci ? ST_NCI_RAW_FRAME_HEADROOM :
				       ST_NCI_FRAME_HEADROOM,
			ST_NCI_FRAME_TAILROOM,
			&phy->ndlc, &phy->se_status, phy->raw_nci);
	if (r < 0) {
		nfc_err(&client->dev, "Unable to register ndlc layer\n");
		return r;
	}

	if (phy->raw_nci)
		return 0;

	phy->irq_active = true;
	r = devm_request_threaded_irq(&client->dev, client->irq, NULL,
				st_nci_irq_thread_fn,
				IRQF_ONESHOT,
				ST_NCI_DRIVER_NAME, phy);
	if (r < 0)
		nfc_err(&client->dev, "Unable to register IRQ handler\n");

	return r;
}

static void st_nci_i2c_remove(struct i2c_client *client)
{
	struct st_nci_i2c_phy *phy = i2c_get_clientdata(client);

	ndlc_remove(phy->ndlc);
}

static int st_nci_i2c_suspend(struct device *dev)
{
	struct st_nci_i2c_phy *phy = dev_get_drvdata(dev);

	if (phy->raw_nci)
		st_nci_suspend(phy->ndlc->ndev);

	return 0;
}

static int st_nci_i2c_resume(struct device *dev)
{
	struct st_nci_i2c_phy *phy = dev_get_drvdata(dev);

	if (phy->raw_nci)
		st_nci_resume(phy->ndlc->ndev);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(st_nci_i2c_pm_ops, st_nci_i2c_suspend,
				st_nci_i2c_resume);

static const struct i2c_device_id st_nci_i2c_id_table[] = {
	{ .name = ST_NCI_DRIVER_NAME },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st_nci_i2c_id_table);

static const struct acpi_device_id st_nci_i2c_acpi_match[] = {
	{ .id = "SMO2101" },
	{ .id = "SMO2102" },
	{ }
};
MODULE_DEVICE_TABLE(acpi, st_nci_i2c_acpi_match);

static const struct of_device_id of_st_nci_i2c_match[] = {
	{ .compatible = "st,st21nfcb-i2c" },
	{ .compatible = "st,st21nfcb_i2c" },
	{ .compatible = "st,st21nfcc-i2c" },
	{ .compatible = "st,st21nfcd",
	  .data = (void *)ST_NCI_I2C_PROTO_RAW_NCI },
	{ }
};
MODULE_DEVICE_TABLE(of, of_st_nci_i2c_match);

static struct i2c_driver st_nci_i2c_driver = {
	.driver = {
		.name = ST_NCI_I2C_DRIVER_NAME,
		.pm = pm_sleep_ptr(&st_nci_i2c_pm_ops),
		.of_match_table = of_match_ptr(of_st_nci_i2c_match),
		.acpi_match_table = ACPI_PTR(st_nci_i2c_acpi_match),
	},
	.probe = st_nci_i2c_probe,
	.id_table = st_nci_i2c_id_table,
	.remove = st_nci_i2c_remove,
};
module_i2c_driver(st_nci_i2c_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION(DRIVER_DESC);

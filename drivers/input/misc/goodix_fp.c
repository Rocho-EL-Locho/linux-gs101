// SPDX-License-Identifier: GPL-2.0
/*
 * Goodix fingerprint sensor below the display of the Pixel 6 (local port)
 *
 * The sensor sits on a SPI controller owned by Trusty; Linux never sees an
 * image. This driver only offers what Goodix' userspace needs: reset line,
 * interrupt (forwarded over netlink), supply and the clocks of the secure
 * SPI controller and its DMA.
 *
 * User interface (/dev/goodix_fp, netlink protocol 25) as in Google's
 * drivers/input/fingerprint (goodixfp, android-gs-pixel-6.1):
 * Copyright (C) 2016-2017 Goodix
 *
 * Differences: supply and clocks are only on while the device is open
 * (Android never turns them off), no key events, the netlink peer has to
 * belong to the user who opened the device.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netlink.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>
#include <net/net_namespace.h>
#include <net/netlink.h>
#include <net/sock.h>

#define GF_IOC_MAGIC		'g'
#define GF_IOC_INIT		_IOR(GF_IOC_MAGIC, 0, u8)
#define GF_IOC_EXIT		_IO(GF_IOC_MAGIC, 1)
#define GF_IOC_RESET		_IO(GF_IOC_MAGIC, 2)
#define GF_IOC_ENABLE_IRQ	_IO(GF_IOC_MAGIC, 3)
#define GF_IOC_DISABLE_IRQ	_IO(GF_IOC_MAGIC, 4)
#define GF_IOC_ENABLE_SPI_CLK	_IOW(GF_IOC_MAGIC, 5, u32)
#define GF_IOC_DISABLE_SPI_CLK	_IO(GF_IOC_MAGIC, 6)
#define GF_IOC_ENABLE_POWER	_IO(GF_IOC_MAGIC, 7)
#define GF_IOC_DISABLE_POWER	_IO(GF_IOC_MAGIC, 8)
#define GF_IOC_CHIP_INFO	_IOW(GF_IOC_MAGIC, 13, struct gf_ioc_chip_info)

struct gf_ioc_chip_info {
	u8 vendor_id;
	u8 mode;
	u8 operation;
	u8 reserved[5];
};

#define GF_NETLINK		25	/* Goodix' fixed protocol number */
#define GF_NET_EVENT_IRQ	1
#define GF_MSG_SIZE		32
#define GF_WAKE_MS		500

struct goodix_fp {
	struct device *dev;
	struct miscdevice misc;
	struct gpio_desc *reset;
	struct gpio_desc *irq_gpio;
	struct regulator *avdd;
	struct clk_bulk_data *clks;
	int num_clks;
	int irq;
	bool irq_on;
	bool open;
	kuid_t owner;
	struct mutex lock;	/* ioctl, open, release */
	struct sock *nl;
	u32 portid;
	unsigned long irqs;
};

static struct goodix_fp *goodix_fp_nl;	/* protocol 25 exists only once */

static void goodix_fp_reset(struct goodix_fp *fp, unsigned int ms)
{
	gpiod_set_value_cansleep(fp->reset, 1);
	usleep_range(ms * 1000, ms * 1000 + 500);
	gpiod_set_value_cansleep(fp->reset, 0);
	usleep_range(ms * 1000, ms * 1000 + 500);
}

static void goodix_fp_irq_enable(struct goodix_fp *fp, bool on)
{
	if (fp->irq_on == on)
		return;

	if (on) {
		enable_irq(fp->irq);
		enable_irq_wake(fp->irq);
	} else {
		disable_irq_wake(fp->irq);
		disable_irq(fp->irq);
	}
	fp->irq_on = on;
}

static void goodix_fp_send(struct goodix_fp *fp, u8 event)
{
	u32 portid = READ_ONCE(fp->portid);
	struct nlmsghdr *nlh;
	struct sk_buff *skb;

	if (!portid)
		return;

	skb = nlmsg_new(GF_MSG_SIZE, GFP_KERNEL);
	if (!skb)
		return;

	nlh = nlmsg_put(skb, 0, 0, 0, GF_MSG_SIZE, 0);
	if (!nlh) {
		kfree_skb(skb);
		return;
	}
	memset(nlmsg_data(nlh), 0, GF_MSG_SIZE);
	*(u8 *)nlmsg_data(nlh) = event;
	netlink_unicast(fp->nl, skb, portid, MSG_DONTWAIT);
}

static irqreturn_t goodix_fp_irq(int irq, void *data)
{
	struct goodix_fp *fp = data;

	fp->irqs++;
	pm_wakeup_event(fp->dev, GF_WAKE_MS);
	goodix_fp_send(fp, GF_NET_EVENT_IRQ);

	return IRQ_HANDLED;
}

/* The daemon registers by sending any message. */
static void goodix_fp_nl_input(struct sk_buff *skb)
{
	struct goodix_fp *fp = goodix_fp_nl;

	if (!fp || skb->len < NLMSG_HDRLEN || !READ_ONCE(fp->open) ||
	    !uid_eq(NETLINK_CREDS(skb)->uid, fp->owner))
		return;

	WRITE_ONCE(fp->portid, NETLINK_CB(skb).portid);
}

static int goodix_fp_open(struct inode *inode, struct file *file)
{
	struct goodix_fp *fp = container_of(file->private_data,
					    struct goodix_fp, misc);
	int ret;

	guard(mutex)(&fp->lock);

	if (fp->open)
		return -EBUSY;

	ret = regulator_enable(fp->avdd);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(fp->num_clks, fp->clks);
	if (ret)
		goto err_regulator;

	usleep_range(10000, 10500);	/* Android: on since boot */
	goodix_fp_reset(fp, 10);

	fp->owner = current_fsuid();
	fp->portid = 0;
	WRITE_ONCE(fp->open, true);
	goodix_fp_irq_enable(fp, true);

	return nonseekable_open(inode, file);

err_regulator:
	regulator_disable(fp->avdd);
	return ret;
}

static int goodix_fp_release(struct inode *inode, struct file *file)
{
	struct goodix_fp *fp = container_of(file->private_data,
					    struct goodix_fp, misc);

	guard(mutex)(&fp->lock);

	goodix_fp_irq_enable(fp, false);
	WRITE_ONCE(fp->open, false);
	WRITE_ONCE(fp->portid, 0);
	gpiod_set_value_cansleep(fp->reset, 1);
	clk_bulk_disable_unprepare(fp->num_clks, fp->clks);
	regulator_disable(fp->avdd);

	return 0;
}

static long goodix_fp_ioctl(struct file *file, unsigned int cmd,
			    unsigned long arg)
{
	struct goodix_fp *fp = container_of(file->private_data,
					    struct goodix_fp, misc);
	struct gf_ioc_chip_info info;
	void __user *p = (void __user *)arg;
	u8 route = GF_NETLINK;

	if (_IOC_TYPE(cmd) != GF_IOC_MAGIC)
		return -ENODEV;

	guard(mutex)(&fp->lock);

	switch (cmd) {
	case GF_IOC_INIT:
		return copy_to_user(p, &route, sizeof(route)) ? -EFAULT : 0;
	case GF_IOC_ENABLE_IRQ:
		goodix_fp_irq_enable(fp, true);
		return 0;
	case GF_IOC_DISABLE_IRQ:
		goodix_fp_irq_enable(fp, false);
		return 0;
	case GF_IOC_RESET:
		goodix_fp_reset(fp, 3);
		return 0;
	case GF_IOC_CHIP_INFO:
		if (copy_from_user(&info, p, sizeof(info)))
			return -EFAULT;
		dev_info(fp->dev, "vendor_id %#x, mode %#x, operation %#x\n",
			 info.vendor_id, info.mode, info.operation);
		return 0;
	default:
		/* Like Google's driver: the rest is accepted without effect */
		dev_dbg(fp->dev, "ioctl %#x ignored\n", cmd);
		return 0;
	}
}

static const struct file_operations goodix_fp_fops = {
	.owner = THIS_MODULE,
	.open = goodix_fp_open,
	.release = goodix_fp_release,
	.unlocked_ioctl = goodix_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static ssize_t irqs_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct goodix_fp *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%lu\n", fp->irqs);
}
static DEVICE_ATTR_RO(irqs);

static struct attribute *goodix_fp_attrs[] = {
	&dev_attr_irqs.attr,
	NULL
};
ATTRIBUTE_GROUPS(goodix_fp);

static int goodix_fp_probe(struct platform_device *pdev)
{
	struct netlink_kernel_cfg cfg = { .input = goodix_fp_nl_input };
	struct device *dev = &pdev->dev;
	struct goodix_fp *fp;
	int ret;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	fp->dev = dev;
	platform_set_drvdata(pdev, fp);

	ret = devm_mutex_init(dev, &fp->lock);
	if (ret)
		return ret;

	/* held in reset until the first open */
	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset), "reset\n");

	fp->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fp->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->irq_gpio), "irq\n");

	fp->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(fp->avdd))
		return dev_err_probe(dev, PTR_ERR(fp->avdd), "avdd\n");

	fp->num_clks = devm_clk_bulk_get_all(dev, &fp->clks);
	if (fp->num_clks < 0)
		return dev_err_probe(dev, fp->num_clks, "clocks\n");

	fp->irq = gpiod_to_irq(fp->irq_gpio);
	if (fp->irq < 0)
		return fp->irq;

	ret = devm_request_threaded_irq(dev, fp->irq, NULL, goodix_fp_irq,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT |
					IRQF_NO_AUTOEN, "goodix_fp", fp);
	if (ret)
		return dev_err_probe(dev, ret, "interrupt\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	fp->nl = netlink_kernel_create(&init_net, GF_NETLINK, &cfg);
	if (!fp->nl)
		return dev_err_probe(dev, -EBUSY, "netlink\n");
	goodix_fp_nl = fp;

	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.name = "goodix_fp";
	fp->misc.fops = &goodix_fp_fops;
	fp->misc.parent = dev;
	ret = misc_register(&fp->misc);
	if (ret) {
		netlink_kernel_release(fp->nl);
		goodix_fp_nl = NULL;
		return ret;
	}

	return 0;
}

static void goodix_fp_remove(struct platform_device *pdev)
{
	struct goodix_fp *fp = platform_get_drvdata(pdev);

	misc_deregister(&fp->misc);
	netlink_kernel_release(fp->nl);
	goodix_fp_nl = NULL;
}

static const struct of_device_id goodix_fp_of_match[] = {
	{ .compatible = "goodix,fingerprint" },
	{ }
};
MODULE_DEVICE_TABLE(of, goodix_fp_of_match);

static struct platform_driver goodix_fp_driver = {
	.probe = goodix_fp_probe,
	.remove = goodix_fp_remove,
	.driver = {
		.name = "goodix_fp",
		.of_match_table = goodix_fp_of_match,
		.dev_groups = goodix_fp_groups,
		/* unbinding with the device open would free it under its user */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(goodix_fp_driver);

MODULE_DESCRIPTION("Goodix fingerprint sensor (Trusty side owns the SPI bus)");
MODULE_LICENSE("GPL");

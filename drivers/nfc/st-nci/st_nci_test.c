// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the raw NCI path of st-nci with a model of the ST21NFCD:
 * an I2C bus with the reset line, the level interrupt and the reference clock
 * of the chip. The model answers like the chip does according to Android's
 * HAL (hardware/st/nfc) and keeps a list of what the HAL would never do.
 */
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/gpio/driver.h>
#include <linux/i2c.h>
#include <linux/irq.h>
#include <linux/irq_work.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/net.h>
#include <linux/nfc.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/prandom.h>
#include <linux/random.h>
#include <linux/rfkill.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>
#include <kunit/of.h>
#include <kunit/platform_device.h>
#include <kunit/test.h>
#include <net/nfc/nfc.h>

#include "../../../net/nfc/nfc.h"

#define OUT_SIZE	4096

enum violation {
	V_XFER_IN_RESET,	/* talked to a chip in reset */
	V_CMD_BEFORE_BOOT,	/* command before the reset was reported */
	V_INIT_TWICE,		/* CORE_INIT without a reset */
	V_MODE_BEFORE_CREDITS,	/* mode set before the credits were read */
	V_CLOCK_BEFORE_MODE,	/* reference clock on before the mode was */
	V_POLL_WITHOUT_CLOCK,
	V_POLL_WITHOUT_MODE,
	V_SECURE_ELEMENT,	/* asked for secure elements */
	V_SPLIT_FRAME,		/* a command inside a frame that is read */
	V_UNKNOWN_CMD,
	V_COUNT
};

static const char * const violations[V_COUNT] = {
	"transfer in reset", "command before boot", "init twice",
	"mode before credits", "clock before mode", "poll without clock",
	"poll without mode", "secure element", "command within a frame", "unknown command",
};

struct chip {
	struct device *dev;
	struct i2c_adapter adap;
	struct gpio_chip gc;
	struct clk_hw clk;
	struct irq_domain *domain;
	struct irq_work irq_work;
	struct workqueue_struct *wq;
	struct work_struct cmd_work;
	struct delayed_work boot_work;
	struct delayed_work edge_work;

	raw_spinlock_t lock;		/* everything below */
	u8 out[OUT_SIZE];
	unsigned int head, tail;
	bool inside[OUT_SIZE];		/* not the first byte of a frame */
	unsigned int credits_end;	/* tail after the credits */
	u8 cmd[260];
	int cmd_len;
	bool masked, running, booted, inited, mode, clk_on, polling, active;
	bool stuck;			/* line high with nothing to read */

	/* set by the tests */
	unsigned int idle;		/* idle bytes in front of a frame */
	unsigned int naks;		/* transfers that are not answered */
	unsigned int nak_inside;	/* the same, but only within a frame */
	unsigned int delay_us;
	bool dead, loader, no_mode_reset, tag;
	bool late_tag;			/* found while the search ends */
	bool late_peer;			/* found by another device then */
	unsigned int edge_us;		/* tag at the edge: lost up to then, found again */
	struct rnd_state rnd;
	bool mute;			/* the tag does not answer */

	/* counted */
	unsigned int resets, boots, irqs, reads, idle_reads, mode_on, mode_off;
	unsigned int polls, clk_ons;
	unsigned int bad[V_COUNT];
};

static struct chip *the_chip;

static void chip_line(struct chip *c)
{
	irq_work_queue(&c->irq_work);
}

/* hard interrupt context */
static void chip_irq_work(struct irq_work *work)
{
	struct chip *c = container_of(work, struct chip, irq_work);
	bool fire;

	scoped_guard(raw_spinlock_irqsave, &c->lock) {
		fire = (c->stuck || c->head != c->tail) && !c->masked;
		c->irqs += fire;
	}

	if (fire)
		generic_handle_domain_irq(c->domain, 0);
}

static void chip_push(struct chip *c, const u8 *data, unsigned int len)
{
	unsigned int i;

	lockdep_assert_held(&c->lock);

	for (i = 0; i < c->idle + len; i++) {
		c->inside[c->tail % OUT_SIZE] = i > c->idle;
		c->out[c->tail++ % OUT_SIZE] = i < c->idle ? 0x7e : data[i - c->idle];
	}
	WARN_ON(c->tail - c->head > OUT_SIZE);
	chip_line(c);
}

#define PUSH(c, ...) do {						\
	static const u8 d[] = { __VA_ARGS__ };				\
	chip_push(c, d, sizeof(d));					\
} while (0)

static void chip_reset_ntf(struct chip *c, u8 trigger)
{
	const u8 d[] = { 0x60, 0x00, 0x09, trigger, 0x01, 0x20, 0x02, 0x04,
			 0x05, 0x01, 0x15, 0x99 };

	c->inited = false;
	c->polling = false;
	c->active = false;
	chip_push(c, d, sizeof(d));
}

static void chip_boot_work(struct work_struct *work)
{
	struct chip *c = container_of(work, struct chip, boot_work.work);

	guard(raw_spinlock_irqsave)(&c->lock);
	if (!c->running || c->dead)
		return;
	c->booted = true;
	c->boots++;
	chip_reset_ntf(c, c->loader ? 0xa0 : 0x01);
}

static void chip_tag(struct chip *c)
{
	c->active = true;
	if (c->edge_us)
		queue_delayed_work(c->wq, &c->edge_work,
				   usecs_to_jiffies(prandom_u32_state(&c->rnd) % c->edge_us));
	/* NFC-A, type 2, UID 04 01 02 03 04 05 06 */
	PUSH(c, 0x61, 0x05, 0x17, 0x01, 0x01, 0x02, 0x00, 0xff, 0x01, 0x0c,
	     0x44, 0x00, 0x07, 0x04, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x01,
	     0x00, 0x00, 0x00, 0x00, 0x00);
}

/*
 * The field loses the tag, the chip goes on searching by itself and finds it
 * again if it is still there.
 */
static void chip_edge_work(struct work_struct *work)
{
	struct chip *c = container_of(work, struct chip, edge_work.work);

	guard(raw_spinlock_irqsave)(&c->lock);
	if (!c->active || !c->edge_us)
		return;
	/* discovery, link loss */
	PUSH(c, 0x61, 0x06, 0x02, 0x03, 0x02);
	c->active = false;
	if (c->tag)
		chip_tag(c);
}

static void chip_late(struct chip *c)
{
	if (c->late_tag)
		chip_tag(c);
	if (c->late_peer) {
		c->active = true;
		/* listening, NFC-A, NFC-DEP */
		PUSH(c, 0x61, 0x05, 0x0b, 0x01, 0x03, 0x05, 0x80, 0xff, 0x01,
		     0x00, 0x80, 0x00, 0x00, 0x00);
	}
}

static void chip_cmd(struct chip *c, const u8 *cmd, int len)
{
	lockdep_assert_held(&c->lock);

	if (!c->booted)
		c->bad[V_CMD_BEFORE_BOOT]++;

	if (cmd[0] == 0x00) {	/* data: READ of a type 2 tag */
		u8 d[3 + 17] = { 0x00, 0x00, 17 };
		int i;

		if (c->mute)
			return;
		for (i = 0; i < 16; i++)
			d[3 + i] = cmd[4] * 4 + i;
		PUSH(c, 0x60, 0x06, 0x03, 0x01, 0x00, 0x01);
		chip_push(c, d, sizeof(d));
		return;
	}

	switch (cmd[0] << 8 | cmd[1]) {
	case 0x2000:
		if (c->polling)
			chip_late(c);
		PUSH(c, 0x40, 0x00, 0x01, 0x00);
		chip_reset_ntf(c, 0x02);
		break;
	case 0x2001:
		if (c->inited) {
			c->bad[V_INIT_TWICE]++;
			PUSH(c, 0x40, 0x01, 0x01, 0x06);
			break;
		}
		c->inited = true;
		PUSH(c, 0x40, 0x01, 0x16, 0x00, 0x1f, 0x0e, 0x03, 0x00, 0x02,
		     0x00, 0x02, 0xff, 0xff, 0x01, 0x00, 0x01, 0x04, 0x01, 0x00,
		     0x02, 0x00, 0x03, 0x00, 0x80, 0x00);
		PUSH(c, 0x60, 0x06, 0x03, 0x01, 0x01, 0x01);
		c->credits_end = c->tail;
		break;
	case 0x2002:
		PUSH(c, 0x40, 0x02, 0x02, 0x00, 0x00);
		break;
	case 0x2f02:
		if (len != 5 || cmd[2] != 2 || cmd[3] != 2 || cmd[4] > 1) {
			c->bad[V_UNKNOWN_CMD]++;	/* firmware update! */
			break;
		}
		if (!cmd[4]) {
			c->mode_off++;
			c->mode = false;
			PUSH(c, 0x4f, 0x02, 0x01, 0x00);
			break;
		}
		if ((int)(c->head - c->credits_end) < 0)
			c->bad[V_MODE_BEFORE_CREDITS]++;
		c->mode_on++;
		c->mode = true;
		PUSH(c, 0x4f, 0x02, 0x01, 0x00);
		if (!c->no_mode_reset)
			chip_reset_ntf(c, 0x01);
		break;
	case 0x2100:
		PUSH(c, 0x41, 0x00, 0x01, 0x00);
		break;
	case 0x2103:
		if (!c->clk_on)
			c->bad[V_POLL_WITHOUT_CLOCK]++;
		if (!c->mode)
			c->bad[V_POLL_WITHOUT_MODE]++;
		c->polls++;
		c->polling = true;
		PUSH(c, 0x41, 0x03, 0x01, 0x00);
		PUSH(c, 0x6f, 0x02, 0x04, 0x01, 0x02, 0x03, 0x04);
		if (c->tag)
			chip_tag(c);
		break;
	case 0x2106:
		if (c->polling && !c->active)
			chip_late(c);
		PUSH(c, 0x41, 0x06, 0x01, 0x00);
		if (c->active)
			chip_push(c, (u8[]){ 0x61, 0x06, 0x02, cmd[3], 0x00 }, 5);
		c->active = false;
		c->polling = cmd[3] == 3;
		if (c->polling && c->tag)
			chip_tag(c);
		break;
	case 0x2200:	/* two of them, the core expects one */
		c->bad[V_SECURE_ELEMENT]++;
		PUSH(c, 0x42, 0x00, 0x02, 0x00, 0x02);
		PUSH(c, 0x62, 0x00, 0x06, 0x01, 0x01, 0x01, 0x03, 0x00, 0x00);
		PUSH(c, 0x62, 0x00, 0x06, 0x81, 0x01, 0x01, 0x80, 0x00, 0x00);
		break;
	default:
		c->bad[V_UNKNOWN_CMD]++;
		pr_err("model: unknown command %*ph\n", len, cmd);
	}
}

static void chip_cmd_work(struct work_struct *work)
{
	struct chip *c = container_of(work, struct chip, cmd_work);

	if (c->delay_us)
		fsleep(c->delay_us);

	guard(raw_spinlock_irqsave)(&c->lock);
	if (c->cmd_len && c->running && !c->dead)
		chip_cmd(c, c->cmd, c->cmd_len);
	c->cmd_len = 0;
}

static int chip_msg(struct chip *c, struct i2c_msg *m)
{
	int i;

	guard(raw_spinlock_irqsave)(&c->lock);

	if (m->addr != 0x08)
		return -ENXIO;
	if (!c->running) {
		c->bad[V_XFER_IN_RESET]++;
		return -ENXIO;
	}
	if (c->dead)
		return -ENXIO;
	if (c->naks) {
		c->naks--;
		return -ENXIO;
	}
	if (c->nak_inside && c->head != c->tail &&
	    c->inside[c->head % OUT_SIZE]) {
		c->nak_inside--;
		return -ENXIO;
	}

	if (m->flags & I2C_M_RD) {
		c->reads++;
		if (c->head == c->tail)
			c->idle_reads++;
		for (i = 0; i < m->len; i++) {
			u8 b = 0x7e;

			if (c->head != c->tail)
				b = c->out[c->head++ % OUT_SIZE];
			m->buf[i] = b;
		}
		chip_line(c);
		return 0;
	}

	if (c->head != c->tail && c->inside[c->head % OUT_SIZE])
		c->bad[V_SPLIT_FRAME]++;
	if (WARN_ON(c->cmd_len || m->len > sizeof(c->cmd)))
		return -EIO;
	memcpy(c->cmd, m->buf, m->len);
	c->cmd_len = m->len;
	queue_work(c->wq, &c->cmd_work);
	return 0;
}

static int chip_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct chip *c = i2c_get_adapdata(adap);
	int i, r;

	for (i = 0; i < num; i++) {
		usleep_range(25 * msgs[i].len, 30 * msgs[i].len);	/* 370 kHz */
		r = chip_msg(c, &msgs[i]);
		if (r)
			return r;
	}
	return num;
}

static u32 chip_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C;
}

static const struct i2c_algorithm chip_algo = {
	.xfer = chip_xfer,
	.functionality = chip_func,
};

static int chip_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct chip *c = gpiochip_get_data(gc);

	guard(raw_spinlock_irqsave)(&c->lock);
	if (c->running == !!value)
		return 0;
	c->running = value;
	c->booted = false;
	c->mode = value ? c->mode : false;
	c->head = c->tail;
	c->cmd_len = 0;
	if (value) {
		c->resets++;
		queue_delayed_work(c->wq, &c->boot_work, msecs_to_jiffies(4));
	}
	return 0;
}

static int chip_gpio_out(struct gpio_chip *gc, unsigned int offset, int value)
{
	return chip_gpio_set(gc, offset, value);
}

static int chip_clk_prepare(struct clk_hw *hw)
{
	struct chip *c = container_of(hw, struct chip, clk);

	guard(raw_spinlock_irqsave)(&c->lock);
	if (!c->mode)
		c->bad[V_CLOCK_BEFORE_MODE]++;
	c->clk_on = true;
	c->clk_ons++;
	return 0;
}

static void chip_clk_unprepare(struct clk_hw *hw)
{
	struct chip *c = container_of(hw, struct chip, clk);

	guard(raw_spinlock_irqsave)(&c->lock);
	c->clk_on = false;
}

static const struct clk_ops chip_clk_ops = {
	.prepare = chip_clk_prepare,
	.unprepare = chip_clk_unprepare,
};

static void chip_irq_mask(struct irq_data *d)
{
	struct chip *c = irq_data_get_irq_chip_data(d);

	guard(raw_spinlock_irqsave)(&c->lock);
	c->masked = true;
}

static void chip_irq_unmask(struct irq_data *d)
{
	struct chip *c = irq_data_get_irq_chip_data(d);

	guard(raw_spinlock_irqsave)(&c->lock);
	c->masked = false;
	chip_line(c);
}

static int chip_irq_set_type(struct irq_data *d, unsigned int type)
{
	return type == IRQ_TYPE_LEVEL_HIGH ? 0 : -EINVAL;
}

static const struct irq_chip chip_irq_chip = {
	.name = "st-nci-model",
	.irq_mask = chip_irq_mask,
	.irq_unmask = chip_irq_unmask,
	.irq_set_type = chip_irq_set_type,
};

static int chip_irq_map(struct irq_domain *d, unsigned int virq,
			irq_hw_number_t hw)
{
	irq_set_chip_data(virq, d->host_data);
	irq_set_chip_and_handler(virq, &chip_irq_chip, handle_level_irq);
	return 0;
}

static const struct irq_domain_ops chip_domain_ops = {
	.map = chip_irq_map,
	.xlate = irq_domain_xlate_twocell,
};

static void chip_stop(void *data)
{
	struct chip *c = data;

	cancel_delayed_work_sync(&c->boot_work);
	WRITE_ONCE(c->edge_us, 0);
	cancel_delayed_work_sync(&c->edge_work);
	cancel_work_sync(&c->cmd_work);
	irq_work_sync(&c->irq_work);
	irq_dispose_mapping(irq_find_mapping(c->domain, 0));
	irq_domain_remove(c->domain);
	destroy_workqueue(c->wq);
	the_chip = NULL;
}

static int chip_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = { .name = "st-nci-model", .ops = &chip_clk_ops };
	struct chip *c;
	int r;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	c->masked = true;
	c->running = true;	/* as the bootloader leaves it */
	c->booted = true;
	c->delay_us = 800;
	raw_spin_lock_init(&c->lock);
	c->irq_work = IRQ_WORK_INIT_HARD(chip_irq_work);
	INIT_WORK(&c->cmd_work, chip_cmd_work);
	INIT_DELAYED_WORK(&c->boot_work, chip_boot_work);
	INIT_DELAYED_WORK(&c->edge_work, chip_edge_work);
	prandom_seed_state(&c->rnd, get_random_u64());

	c->wq = alloc_ordered_workqueue("st-nci-model", 0);
	if (!c->wq)
		return -ENOMEM;
	c->domain = irq_domain_create_linear(dev_fwnode(dev), 1, &chip_domain_ops, c);
	if (!c->domain)
		return -ENOMEM;
	r = devm_add_action_or_reset(dev, chip_stop, c);
	if (r)
		return r;

	c->clk.init = &init;
	r = devm_clk_hw_register(dev, &c->clk);
	if (r)
		return r;
	r = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &c->clk);
	if (r)
		return r;

	c->gc = (struct gpio_chip) {
		.label = "st-nci-model", .parent = dev, .owner = THIS_MODULE,
		.base = -1, .ngpio = 1, .can_sleep = true,
		.set = chip_gpio_set, .direction_output = chip_gpio_out,
	};
	r = devm_gpiochip_add_data(dev, &c->gc, c);
	if (r)
		return r;

	the_chip = c;

	c->adap.owner = THIS_MODULE;
	c->adap.algo = &chip_algo;
	c->adap.dev.parent = dev;
	c->adap.dev.of_node = dev->of_node;
	strscpy(c->adap.name, "st-nci-model");
	i2c_set_adapdata(&c->adap, c);
	return devm_i2c_add_adapter(dev, &c->adap);
}

static const struct of_device_id chip_of_match[] = {
	{ .compatible = "test,st-nci-bus" },
	{ }
};

static struct platform_driver chip_driver = {
	.probe = chip_probe,
	.driver = { .name = "st-nci-test-bus", .of_match_table = chip_of_match },
};

/* ---- */

struct ctx {
	struct chip *c;
	struct device *client;
	struct nfc_dev *nfc;
	struct completion data_done;
	struct sk_buff *data;
	int data_err;
};

OF_OVERLAY_DECLARE(st_nci_test_overlay);

static int st_nci_test_init(struct kunit *test)
{
	struct device_node *np;
	struct i2c_client *client;
	struct ctx *x;
	int i;

	x = kunit_kzalloc(test, sizeof(*x), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, x);
	init_completion(&x->data_done);
	test->priv = x;

	KUNIT_ASSERT_EQ(test, 0, kunit_platform_driver_register(test, &chip_driver));
	KUNIT_ASSERT_EQ(test, 0, of_overlay_apply_kunit(test, st_nci_test_overlay));

	for (i = 0; i < 100 && !the_chip; i++)
		msleep(20);
	x->c = the_chip;
	KUNIT_ASSERT_NOT_NULL(test, x->c);

	np = of_find_compatible_node(NULL, NULL, "st,st21nfcd");
	KUNIT_ASSERT_NOT_NULL(test, np);
	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	KUNIT_ASSERT_NOT_NULL(test, client);
	x->client = &client->dev;

	for (i = 0; i < 100 && !device_is_bound(x->client); i++)
		msleep(20);
	KUNIT_ASSERT_TRUE_MSG(test, device_is_bound(x->client),
			      "driver %s not bound",
			      x->client->driver ? x->client->driver->name : "none");
	for (i = 0; i < 256 && !x->nfc; i++)	/* the only one there is */
		x->nfc = nfc_get_device(i);
	KUNIT_ASSERT_NOT_NULL_MSG(test, x->nfc, "no NFC device registered");
	return 0;
}

static void st_nci_test_exit(struct kunit *test)
{
	struct ctx *x = test->priv;

	if (!x)
		return;
	if (x->nfc) {
		nfc_stop_poll(x->nfc);
		nfc_dev_down(x->nfc);
		nfc_put_device(x->nfc);
	}
	if (x->client)
		put_device(x->client);
	kfree_skb(x->data);
}

static void no_violations(struct kunit *test)
{
	struct ctx *x = test->priv;
	int i;

	for (i = 0; i < V_COUNT; i++)
		KUNIT_EXPECT_EQ_MSG(test, x->c->bad[i], 0, "%s", violations[i]);
}

static bool wait_tag(struct ctx *x)
{
	int i;

	/* the list may still have the last one, the end of the search counts */
	for (i = 0; i < 100 && READ_ONCE(x->nfc->polling); i++)
		msleep(10);
	/* polling ends first, then the list is filled */
	guard(device)(&x->nfc->dev);
	return !x->nfc->polling && x->nfc->n_targets == 1;
}

/* the index of the tag that was found */
static int found_tag(struct ctx *x, u32 *idx)
{
	bool found = wait_tag(x);

	guard(device)(&x->nfc->dev);
	if (!found || !x->nfc->targets)
		return -ENODEV;
	*idx = x->nfc->targets[0].idx;
	return 0;
}

static void data_cb(void *context, struct sk_buff *skb, int err)
{
	struct ctx *x = context;

	x->data = skb;
	x->data_err = err;
	complete(&x->data_done);
}

/* poll, find the tag, read four pages */
static void read_tag(struct kunit *test)
{
	struct ctx *x = test->priv;
	struct nfc_dev *nfc = x->nfc;
	struct sk_buff *skb;
	u32 idx;

	x->c->tag = true;
	KUNIT_ASSERT_EQ(test, 0, nfc_start_poll(nfc, NFC_PROTO_MIFARE_MASK, 0));
	KUNIT_ASSERT_TRUE_MSG(test, wait_tag(x), "tag not found");
	KUNIT_EXPECT_EQ(test, nfc->targets[0].nfcid1_len, 7);
	KUNIT_EXPECT_EQ(test, nfc->targets[0].nfcid1[1], 1);
	idx = nfc->targets[0].idx;
	KUNIT_ASSERT_EQ(test, 0, nfc_activate_target(nfc, idx, NFC_PROTO_MIFARE));

	skb = nfc_alloc_recv_skb(8, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, skb);
	skb_reserve(skb, 6);
	skb_put_data(skb, ((u8[]){ 0x30, 0x04 }), 2);
	reinit_completion(&x->data_done);
	KUNIT_ASSERT_EQ(test, 0, nfc_data_exchange(nfc, idx, skb, data_cb, x));
	KUNIT_ASSERT_NE(test, 0, wait_for_completion_timeout(&x->data_done, HZ * 2));
	KUNIT_EXPECT_EQ(test, 0, x->data_err);
	KUNIT_ASSERT_NOT_NULL(test, x->data);
	KUNIT_EXPECT_GE(test, x->data->len, 16);
	KUNIT_EXPECT_EQ(test, x->data->data[1], 0x11);
	kfree_skb(x->data);
	x->data = NULL;

	KUNIT_EXPECT_EQ(test, 0, nfc_deactivate_target(nfc, idx,
						       NFC_TARGET_MODE_IDLE));
}

static void probe_is_quiet(struct kunit *test)
{
	struct ctx *x = test->priv;

	/* taken over running, nothing sent, no clock, no interrupt */
	msleep(50);
	KUNIT_EXPECT_EQ(test, x->c->resets, 0);
	KUNIT_EXPECT_EQ(test, x->c->reads, 0);
	KUNIT_EXPECT_EQ(test, x->c->clk_ons, 0);
	KUNIT_EXPECT_TRUE(test, x->c->masked);
	no_violations(test);
}

static void on_and_off(struct kunit *test)
{
	struct ctx *x = test->priv;
	unsigned int irqs;
	int i;

	for (i = 0; i < 10; i++) {
		KUNIT_ASSERT_EQ_MSG(test, 0, nfc_dev_up(x->nfc), "round %d", i);
		KUNIT_EXPECT_TRUE(test, x->c->mode);
		KUNIT_EXPECT_TRUE(test, x->c->clk_on);
		read_tag(test);
		KUNIT_ASSERT_EQ_MSG(test, 0, nfc_dev_down(x->nfc), "round %d", i);
		KUNIT_EXPECT_FALSE(test, x->c->mode);
		KUNIT_EXPECT_FALSE(test, x->c->clk_on);
		KUNIT_EXPECT_TRUE(test, x->c->running);
	}
	KUNIT_EXPECT_EQ(test, x->c->mode_on, 10);
	KUNIT_EXPECT_EQ(test, x->c->mode_off, 10);
	KUNIT_EXPECT_EQ(test, x->c->clk_ons, 10);
	KUNIT_EXPECT_EQ(test, x->c->polls, 10);
	irqs = x->c->irqs;
	msleep(100);
	KUNIT_EXPECT_EQ(test, x->c->irqs, irqs);
	no_violations(test);
}

static void idle_bytes(struct kunit *test)
{
	struct ctx *x = test->priv;

	for (x->c->idle = 1; x->c->idle <= 4; x->c->idle++) {
		KUNIT_ASSERT_EQ_MSG(test, 0, nfc_dev_up(x->nfc), "%u idle bytes",
				    x->c->idle);
		read_tag(test);
		KUNIT_ASSERT_EQ(test, 0, nfc_dev_down(x->nfc));
	}
	no_violations(test);
}

static void standby(struct kunit *test)
{
	struct ctx *x = test->priv;

	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	x->c->naks = 2;			/* woken by the first attempt */
	read_tag(test);
	x->c->nak_inside = 2;		/* not even within a frame */
	read_tag(test);
	KUNIT_EXPECT_EQ(test, x->c->nak_inside, 0);
	x->c->naks = 4;			/* away for up to 500 ms */
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_down(x->nfc));
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	read_tag(test);
	no_violations(test);
}

/* the chip does not reset itself, e.g. because the mode was on already */
static void mode_without_reset(struct kunit *test)
{
	struct ctx *x = test->priv;

	x->c->no_mode_reset = true;
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	read_tag(test);
	no_violations(test);
}

static void dead_chip(struct kunit *test)
{
	struct ctx *x = test->priv;

	x->c->dead = true;
	KUNIT_EXPECT_NE(test, 0, nfc_dev_up(x->nfc));
	KUNIT_EXPECT_FALSE(test, x->c->clk_on);
	x->c->dead = false;
	x->c->loader = true;		/* waits for a firmware: leave it alone */
	KUNIT_EXPECT_NE(test, 0, nfc_dev_up(x->nfc));
	KUNIT_EXPECT_EQ(test, x->c->mode_on, 0);
	KUNIT_EXPECT_EQ(test, x->c->mode_off, 0);
	x->c->loader = false;
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	read_tag(test);

	x->c->dead = true;		/* in use */
	KUNIT_EXPECT_EQ(test, 0, nfc_dev_down(x->nfc));
	KUNIT_EXPECT_FALSE(test, x->c->clk_on);
	x->c->dead = false;
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	read_tag(test);
	no_violations(test);
}

static void stuck_line(struct kunit *test)
{
	struct ctx *x = test->priv;
	unsigned int irqs;

	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	x->c->stuck = true;
	chip_line(x->c);
	msleep(300);
	irqs = x->c->irqs;
	msleep(200);
	KUNIT_EXPECT_EQ_MSG(test, x->c->irqs, irqs, "interrupt storm");
	KUNIT_EXPECT_LE(test, x->c->idle_reads, 60);
	x->c->stuck = false;
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_down(x->nfc));
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	read_tag(test);
}

static void long_frame(struct kunit *test)
{
	struct ctx *x = test->priv;
	u8 d[258] = { 0x6f, 0x02, 0xff };
	int i;

	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	for (i = 0; i < 5; i++)
		scoped_guard(raw_spinlock_irqsave, &x->c->lock)
			chip_push(x->c, d, sizeof(d));
	read_tag(test);
	no_violations(test);
}

static void sleep_and_wake(struct kunit *test)
{
	struct ctx *x = test->priv;
	const struct dev_pm_ops *pm = x->client->driver->pm;
	int i;

	/* off: stays off */
	KUNIT_ASSERT_EQ(test, 0, pm->suspend(x->client));
	KUNIT_ASSERT_EQ(test, 0, pm->resume(x->client));
	msleep(100);
	KUNIT_EXPECT_EQ(test, x->c->resets, 0);

	/* polling: goes on afterwards */
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	KUNIT_ASSERT_EQ(test, 0, nfc_start_poll(x->nfc, NFC_PROTO_MIFARE_MASK, 0));
	for (i = 0; i < 5; i++) {
		x->c->tag = false;
		KUNIT_ASSERT_EQ(test, 0, pm->suspend(x->client));
		KUNIT_EXPECT_FALSE(test, x->c->clk_on);
		KUNIT_EXPECT_FALSE(test, x->c->mode);
		KUNIT_EXPECT_TRUE(test, x->c->masked || x->c->head == x->c->tail);
		x->c->tag = i == 4;
		KUNIT_ASSERT_EQ(test, 0, pm->resume(x->client));
		if (i % 2)		/* asleep again before it is up */
			msleep(400);
	}
	KUNIT_ASSERT_TRUE_MSG(test, wait_tag(x), "not polling after wakeup");

	/* a tag on the phone is gone afterwards */
	KUNIT_ASSERT_EQ(test, 0, nfc_activate_target(x->nfc, x->nfc->targets[0].idx,
						     NFC_PROTO_MIFARE));
	KUNIT_ASSERT_EQ(test, 0, pm->suspend(x->client));
	KUNIT_EXPECT_EQ(test, x->nfc->n_targets, 0);
	KUNIT_ASSERT_EQ(test, 0, pm->resume(x->client));
	msleep(400);
	read_tag(test);

	/* switched off while it comes back */
	KUNIT_ASSERT_EQ(test, 0, pm->suspend(x->client));
	KUNIT_ASSERT_EQ(test, 0, pm->resume(x->client));
	nfc_dev_down(x->nfc);
	msleep(400);
	KUNIT_EXPECT_FALSE(test, x->c->clk_on);
	KUNIT_EXPECT_FALSE(test, x->c->mode);
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	read_tag(test);
	no_violations(test);
}

/* something shows up in the moment the search is given up */
static void late(struct kunit *test, bool *what)
{
	struct ctx *x = test->priv;
	const struct dev_pm_ops *pm = x->client->driver->pm;
	unsigned long start;
	int i;

	*what = true;
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));

	for (i = 0; i < 3; i++) {
		KUNIT_ASSERT_EQ(test, 0, nfc_start_poll(x->nfc, NFC_PROTO_MIFARE_MASK, 0));
		msleep(30);
		start = jiffies;
		KUNIT_EXPECT_EQ(test, 0, nfc_stop_poll(x->nfc));
		KUNIT_EXPECT_LT_MSG(test, jiffies_to_msecs(jiffies - start), 1000,
				    "stop_poll blocked");
	}

	for (i = 0; i < 3; i++) {
		KUNIT_ASSERT_EQ(test, 0, nfc_start_poll(x->nfc, NFC_PROTO_MIFARE_MASK, 0));
		msleep(30);
		start = jiffies;
		KUNIT_EXPECT_EQ(test, 0, pm->suspend(x->client));
		KUNIT_EXPECT_LT_MSG(test, jiffies_to_msecs(jiffies - start), 1500,
				    "suspend blocked");
		KUNIT_ASSERT_EQ(test, 0, pm->resume(x->client));
		msleep(500);
		KUNIT_EXPECT_TRUE_MSG(test, x->c->polling, "not polling after wakeup");
		KUNIT_EXPECT_EQ(test, 0, nfc_stop_poll(x->nfc));
	}
	*what = false;
	read_tag(test);
	no_violations(test);
}

static void tag_at_the_end(struct kunit *test)
{
	struct ctx *x = test->priv;

	late(test, &x->c->late_tag);
}

static void peer_at_the_end(struct kunit *test)
{
	struct ctx *x = test->priv;

	late(test, &x->c->late_peer);
}

/* the tag is taken away: the chip loses it and finds it again while it is being given back */
static void tag_at_the_edge(struct kunit *test)
{
	struct ctx *x = test->priv;
	struct nfc_dev *nfc = x->nfc;
	unsigned int i, ms, found = 0, busy = 0;
	u32 idx;
	unsigned long start;
	int r;

	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(nfc));
	x->c->tag = true;
	x->c->edge_us = 12000;

	for (i = 0; i < 100; i++) {
		start = jiffies;
		r = nfc_start_poll(nfc, NFC_PROTO_MIFARE_MASK, 0);
		ms = jiffies_to_msecs(jiffies - start);
		KUNIT_ASSERT_LT_MSG(test, ms, 1000, "round %u: start_poll blocked", i);
		busy += !!r;
		if (r || found_tag(x, &idx)) {
			nfc_stop_poll(nfc);
			continue;
		}
		found++;
		nfc_activate_target(nfc, idx, NFC_PROTO_MIFARE);
		usleep_range(500, 500 + get_random_u32_below(14000));
		start = jiffies;
		nfc_deactivate_target(nfc, idx, NFC_TARGET_MODE_IDLE);
		ms = jiffies_to_msecs(jiffies - start);
		KUNIT_ASSERT_LT_MSG(test, ms, 1000, "round %u: deactivate_target blocked", i);
	}
	kunit_info(test, "%u of %u found, search refused %u times\n", found, i, busy);
	KUNIT_EXPECT_GT(test, found, i * 9 / 10);
	KUNIT_EXPECT_EQ(test, busy, 0);

	x->c->edge_us = 0;
	msleep(50);
	nfc_stop_poll(nfc);
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_down(nfc));
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(nfc));
	read_tag(test);
	no_violations(test);
}

/* the tag is gone for good: the search has to start again at once */
static void tag_taken_away(struct kunit *test)
{
	struct ctx *x = test->priv;
	struct nfc_dev *nfc = x->nfc;
	unsigned long start;
	int i, r, early = 0;
	u32 idx;

	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(nfc));

	for (i = 0; i < 40; i++) {
		x->c->tag = true;
		x->c->edge_us = 25000;
		KUNIT_ASSERT_EQ_MSG(test, 0, nfc_start_poll(nfc, NFC_PROTO_MIFARE_MASK, 0),
				    "round %d", i);
		x->c->tag = false;
		KUNIT_ASSERT_EQ_MSG(test, 0, found_tag(x, &idx), "round %d: tag not found", i);
		r = nfc_activate_target(nfc, idx, NFC_PROTO_MIFARE);
		msleep(i % 2 ? 60 : 1);
		start = jiffies;
		nfc_deactivate_target(nfc, idx,
				      i % 3 ? NFC_TARGET_MODE_IDLE : NFC_TARGET_MODE_SLEEP);
		KUNIT_ASSERT_LT_MSG(test, jiffies_to_msecs(jiffies - start), 1000,
				    "round %d: deactivate_target blocked", i);
		if (!r)		/* given back: the field is off */
			KUNIT_EXPECT_FALSE_MSG(test, READ_ONCE(x->c->polling),
					       "round %d: still searching", i);
		else
			early++;
	}
	kunit_info(test, "lost before it was activated: %d of %d\n", early, i);

	x->c->edge_us = 0;
	read_tag(test);
	no_violations(test);
}

/* as neard uses a tag: the socket is closed while the tag still has to answer, and then the tag is gone */
static void socket_closed_early(struct kunit *test)
{
	struct ctx *x = test->priv;
	struct nfc_dev *nfc = x->nfc;
	struct sockaddr_nfc addr = { .sa_family = AF_NFC, .nfc_protocol = NFC_PROTO_MIFARE };
	u8 read[] = { 0x30, 0x04 };
	struct kvec vec = { read, sizeof(read) };
	struct msghdr msg = { .msg_flags = MSG_DONTWAIT };
	struct socket *sock;
	unsigned long start;
	int i;

	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(nfc));
	addr.dev_idx = nfc->idx;

	for (i = 0; i < 3; i++) {
		x->c->tag = true;
		x->c->mute = true;
		KUNIT_ASSERT_EQ_MSG(test, 0, nfc_start_poll(nfc, NFC_PROTO_MIFARE_MASK, 0),
				    "round %d", i);
		KUNIT_ASSERT_EQ(test, 0, found_tag(x, &addr.target_idx));
		KUNIT_ASSERT_EQ(test, 0, sock_create_kern(&init_net, AF_NFC, SOCK_SEQPACKET,
							  NFC_SOCKPROTO_RAW, &sock));
		KUNIT_EXPECT_EQ(test, 0, kernel_connect(sock, (struct sockaddr_unsized *)&addr,
							sizeof(addr), 0));
		KUNIT_EXPECT_EQ(test, sizeof(read), kernel_sendmsg(sock, &msg, &vec, 1, sizeof(read)));
		msleep(30);

		x->c->tag = false;
		start = jiffies;
		sock_release(sock);
		scoped_guard(raw_spinlock_irqsave, &x->c->lock) {
			if (x->c->active) {	/* link loss */
				PUSH(x->c, 0x61, 0x06, 0x02, 0x03, 0x02);
				x->c->active = false;
			}
		}
		msleep(30);
		x->c->mute = false;
		KUNIT_EXPECT_EQ_MSG(test, 0, nfc_start_poll(nfc, NFC_PROTO_MIFARE_MASK, 0),
				    "round %d: no new search", i);
		KUNIT_ASSERT_LT_MSG(test, jiffies_to_msecs(jiffies - start), 1000,
				    "round %d: blocked", i);
		KUNIT_EXPECT_EQ(test, 0, nfc_stop_poll(nfc));
	}

	read_tag(test);
	no_violations(test);
}

/* the radio is blocked while the system sleeps */
static void blocked_in_sleep(struct kunit *test)
{
	struct ctx *x = test->priv;
	const struct dev_pm_ops *pm = x->client->driver->pm;

	if (!x->nfc->rfkill)
		kunit_skip(test, "no rfkill");

	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	KUNIT_ASSERT_EQ(test, 0, nfc_start_poll(x->nfc, NFC_PROTO_MIFARE_MASK, 0));
	KUNIT_ASSERT_EQ(test, 0, pm->suspend(x->client));
	rfkill_set_sw_state(x->nfc->rfkill, true);
	KUNIT_ASSERT_EQ(test, 0, pm->resume(x->client));
	msleep(400);
	KUNIT_EXPECT_FALSE(test, x->c->clk_on);
	KUNIT_EXPECT_FALSE(test, x->c->mode);
	KUNIT_EXPECT_FALSE(test, x->c->polling);
	KUNIT_EXPECT_EQ(test, -ERFKILL, nfc_dev_up(x->nfc));

	rfkill_set_sw_state(x->nfc->rfkill, false);
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	read_tag(test);
	no_violations(test);
}

static void unbind_in_use(struct kunit *test)
{
	struct ctx *x = test->priv;

	x->c->tag = true;
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	KUNIT_ASSERT_EQ(test, 0, nfc_start_poll(x->nfc, NFC_PROTO_MIFARE_MASK, 0));
	KUNIT_ASSERT_TRUE(test, wait_tag(x));
	nfc_put_device(x->nfc);
	x->nfc = NULL;
	device_release_driver(x->client);
	KUNIT_EXPECT_FALSE(test, x->c->clk_on);
	KUNIT_EXPECT_FALSE(test, x->c->mode);
	no_violations(test);
}

/* everything at random times */
static void at_random(struct kunit *test)
{
	struct ctx *x = test->priv;
	const struct dev_pm_ops *pm = x->client->driver->pm;
	unsigned long start;
	unsigned int op;
	int i;

	for (i = 0; i < 60; i++) {
		x->c->idle = get_random_u32_below(4);
		x->c->delay_us = get_random_u32_below(3000);
		x->c->naks = get_random_u32_below(8) ? 0 : 1;
		x->c->tag = get_random_u32_below(2);
		x->c->late_tag = get_random_u32_below(2);
		start = jiffies;
		op = get_random_u32_below(5);
		switch (op) {
		case 0:
			nfc_dev_up(x->nfc);
			break;
		case 1:
			nfc_dev_down(x->nfc);
			break;
		case 2:
			nfc_start_poll(x->nfc, NFC_PROTO_MIFARE_MASK, 0);
			break;
		case 3:
			nfc_stop_poll(x->nfc);
			break;
		case 4:
			pm->suspend(x->client);
			pm->resume(x->client);
			break;
		}
		KUNIT_EXPECT_LT_MSG(test, jiffies_to_msecs(jiffies - start), 3000,
				    "round %d, operation %u blocked", i, op);
		if (get_random_u32_below(2))
			msleep(get_random_u32_below(120));
	}

	x->c->idle = 0;
	x->c->naks = 0;
	x->c->late_tag = false;
	x->c->delay_us = 800;
	msleep(500);
	nfc_stop_poll(x->nfc);		/* refuses to go down while polling */
	nfc_dev_down(x->nfc);
	KUNIT_EXPECT_FALSE(test, x->c->clk_on);
	KUNIT_ASSERT_EQ(test, 0, nfc_dev_up(x->nfc));
	read_tag(test);
	no_violations(test);
}

static struct kunit_case st_nci_test_cases[] = {
	KUNIT_CASE(probe_is_quiet),
	KUNIT_CASE_SLOW(on_and_off),
	KUNIT_CASE_SLOW(idle_bytes),
	KUNIT_CASE_SLOW(standby),
	KUNIT_CASE_SLOW(mode_without_reset),
	KUNIT_CASE_SLOW(dead_chip),
	KUNIT_CASE_SLOW(stuck_line),
	KUNIT_CASE_SLOW(long_frame),
	KUNIT_CASE_SLOW(sleep_and_wake),
	KUNIT_CASE_SLOW(tag_at_the_end),
	KUNIT_CASE_SLOW(peer_at_the_end),
	KUNIT_CASE_SLOW(tag_at_the_edge),
	KUNIT_CASE_SLOW(tag_taken_away),
	KUNIT_CASE_SLOW(socket_closed_early),
	KUNIT_CASE_SLOW(blocked_in_sleep),
	KUNIT_CASE_SLOW(unbind_in_use),
	KUNIT_CASE_SLOW(at_random),
	{}
};

static struct kunit_suite st_nci_test_suite = {
	.name = "st-nci-raw",
	.init = st_nci_test_init,
	.exit = st_nci_test_exit,
	.test_cases = st_nci_test_cases,
};
kunit_test_suite(st_nci_test_suite);

MODULE_DESCRIPTION("KUnit tests for the raw NCI path of st-nci");
MODULE_LICENSE("GPL");

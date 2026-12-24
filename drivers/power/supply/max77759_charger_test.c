// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit for max77759_charger.c (included there): switching between USB, the
 * wireless receiver and the 5 V output, against mocks of the chip's registers
 * and of both power supplies.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/prandom.h>

struct chg_mock {
	struct max77759_charger chg;
	struct regulator_dev rdev;
	struct kunit *test;
	u8 reg[0x100];
	int fail;		/* register accesses until one fails, 0 = never */
	bool dead;		/* all of them fail */
	atomic_t started;	/* times psy_work has been started */

	struct power_supply *usb, *wlc;
	int usb_online, usb_ua;
	int wlc_online, wlc_ua;
	int wlc_allowed;	/* what the charger has told the receiver */
};

#define CHG_INSEL	(MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL | \
			 MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL)

static u8 chg_mode(struct chg_mock *m)
{
	return FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, m->reg[MAX77759_CHGR_REG_CHG_CNFG_00]);
}

static u8 chg_insel(struct chg_mock *m)
{
	return m->reg[MAX77759_CHGR_REG_CHG_CNFG_12] & CHG_INSEL;
}

static bool chg_fail(struct chg_mock *m)
{
	return m->dead || (m->fail && !--m->fail);
}

static int chg_reg_read(void *ctx, unsigned int reg, unsigned int *val)
{
	struct chg_mock *m = ctx;

	if (chg_fail(m))
		return -EIO;
	*val = m->reg[reg];
	return 0;
}

/* the rules that must hold at every single write */
static int chg_reg_write(void *ctx, unsigned int reg, unsigned int val)
{
	struct chg_mock *m = ctx;
	const u8 insel = chg_insel(m), mode = chg_mode(m);

	if (chg_fail(m))
		return -EIO;

	if (reg == MAX77759_CHGR_REG_CHG_CNFG_12 && (val & CHG_INSEL) != insel) {
		KUNIT_EXPECT_EQ(m->test, mode, MAX77759_CHGR_MODE_OFF);
		KUNIT_EXPECT_EQ(m->test, m->reg[MAX77759_CHGR_REG_CHG_CNFG_06] &
				MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT,
				MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT);
	}
	m->reg[reg] = val;

	if (reg == MAX77759_CHGR_REG_CHG_CNFG_00 && chg_mode(m) != mode) {
		/* one input only while the chip works, and only USB for the 5 V output */
		if (chg_mode(m) == MAX77759_CHGR_MODE_OTG_BOOST_ON)
			KUNIT_EXPECT_EQ(m->test, insel, MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);
		else if (chg_mode(m) != MAX77759_CHGR_MODE_OFF)
			KUNIT_EXPECT_TRUE(m->test,
					  insel == MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL ||
					  insel == MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL);
	}
	return 0;
}

static const struct regmap_config chg_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.reg_read = chg_reg_read,
	.reg_write = chg_reg_write,
};

static const enum power_supply_property chg_psy_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int chg_usb_get(struct power_supply *psy, enum power_supply_property psp,
		       union power_supply_propval *val)
{
	struct chg_mock *m = power_supply_get_drvdata(psy);

	val->intval = psp == POWER_SUPPLY_PROP_ONLINE ? m->usb_online : m->usb_ua;
	return 0;
}

static int chg_wlc_get(struct power_supply *psy, enum power_supply_property psp,
		       union power_supply_propval *val)
{
	struct chg_mock *m = power_supply_get_drvdata(psy);

	val->intval = psp == POWER_SUPPLY_PROP_ONLINE ? m->wlc_online : m->wlc_ua;
	return 0;
}

static int chg_wlc_set(struct power_supply *psy, enum power_supply_property psp,
		       const union power_supply_propval *val)
{
	struct chg_mock *m = power_supply_get_drvdata(psy);

	/* never cut the receiver off while the chip still charges from it */
	if (!val->intval && m->wlc_allowed && !m->fail && !m->dead)
		KUNIT_EXPECT_FALSE(m->test, chg_mode(m) == MAX77759_CHGR_MODE_CHG_BUCK_ON &&
				   chg_insel(m) == MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL);
	m->wlc_allowed = val->intval;
	return 0;
}

static const struct power_supply_desc chg_usb_desc = {
	.name = "tcpm-source-test",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = chg_psy_props,
	.num_properties = ARRAY_SIZE(chg_psy_props),
	.get_property = chg_usb_get,
};

static const struct power_supply_desc chg_wlc_desc = {
	.name = P9412_PSY_NAME,
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = chg_psy_props,
	.num_properties = ARRAY_SIZE(chg_psy_props),
	.get_property = chg_wlc_get,
	.set_property = chg_wlc_set,
};

/* the tests call the work functions themselves */
static void chg_no_work(struct work_struct *work)
{
}

static void chg_psy_started(struct work_struct *work)
{
	atomic_inc(&container_of(work, struct chg_mock, chg.psy_work.work)->started);
}

/* has psy_work been queued since the last call, whether it has run already or not? */
static bool chg_queued(struct chg_mock *m)
{
	flush_delayed_work(&m->chg.psy_work);
	return atomic_xchg(&m->started, 0);
}

static void chg_cancel(void *data)
{
	struct chg_mock *m = data;

	cancel_delayed_work_sync(&m->chg.psy_work);
	cancel_delayed_work_sync(&m->chg.msc_work);
}

static void chg_voltage(struct chg_mock *m, int chgin, int wcin)
{
	m->reg[MAX77759_CHGR_REG_CHG_DETAILS_00] =
		FIELD_PREP(MAX77759_CHGR_REG_CHG_DETAILS_00_CHGIN_DTLS, chgin) |
		FIELD_PREP(MAX77759_CHGR_REG_CHG_DETAILS_00_WCIN_DTLS, wcin);
}

static struct chg_mock *chg_new(struct kunit *test, bool receiver)
{
	struct power_supply_config cfg = { };
	struct max77759_charger *chg;
	struct chg_mock *m;
	struct device *dev;

	/* before the device, so that it outlives the supplies and their work */
	m = kunit_kzalloc(test, sizeof(*m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m);
	dev = kunit_device_register(test, "max77759-charger");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	m->test = test;
	m->wlc_allowed = -1;
	m->reg[MAX77759_CHGR_REG_CHG_CNFG_12] = MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL;

	chg = &m->chg;
	m->rdev.reg_data = chg;
	chg->dev = dev;
	mutex_init(&chg->lock);
	mutex_init(&chg->msc_lock);
	mutex_init(&chg->retry_lock);
	INIT_DELAYED_WORK(&chg->psy_work, chg_psy_started);
	INIT_DELAYED_WORK(&chg->msc_work, chg_no_work);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, chg_cancel, m), 0);
	chg->msc_an = true;
	chg->insel = MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL;
	chg->otg_end = jiffies;
	chg->regmap = devm_regmap_init(dev, NULL, m, &chg_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, chg->regmap);

	cfg.drv_data = m;
	m->usb = devm_power_supply_register(dev, &chg_usb_desc, &cfg);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m->usb);
	chg->tcpm_psy = m->usb;
	if (receiver) {
		m->wlc = devm_power_supply_register(dev, &chg_wlc_desc, &cfg);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m->wlc);
		chg->wlc_there = true;
	}
	return m;
}

/* psy_work, then what the charging table would do */
static void chg_step(struct chg_mock *m)
{
	psy_work_item(&m->chg.psy_work.work);
	if (m->chg.eingang_ua)
		charger_set_mode(&m->chg, MAX77759_CHGR_MODE_CHG_BUCK_ON);
}

static void chg_steps(struct chg_mock *m, int n)
{
	while (n--)
		chg_step(m);
}

static void chg_usb(struct chg_mock *m, int ua)
{
	m->usb_online = !!ua;
	m->usb_ua = ua;
	chg_voltage(m, ua ? MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID : 0,
		    FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_WCIN_DTLS,
			      m->reg[MAX77759_CHGR_REG_CHG_DETAILS_00]));
}

static void chg_pad(struct chg_mock *m, int ua)
{
	m->wlc_online = !!ua;
	m->wlc_ua = ua;
	chg_voltage(m, FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_CHGIN_DTLS,
				 m->reg[MAX77759_CHGR_REG_CHG_DETAILS_00]),
		    ua ? MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID : 0);
}

/* without the receiver driver everything stays as it was */
static void chg_test_usb_only(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, false);

	chg_pad(m, 700000);
	chg_steps(m, 5);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);

	chg_usb(m, 3000000);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	KUNIT_EXPECT_EQ(test, get_input_current_limit(&m->chg), 3000000);
	KUNIT_EXPECT_TRUE(test, m->chg.neu);
	m->chg.neu = false;

	/* other limit: goes on in the same session */
	chg_usb(m, 1500000);
	chg_step(m);
	KUNIT_EXPECT_FALSE(test, m->chg.neu);
	KUNIT_EXPECT_EQ(test, get_input_current_limit(&m->chg), 1500000);

	chg_usb(m, 0);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);
	KUNIT_EXPECT_EQ(test, m->reg[MAX77759_CHGR_REG_CHG_CNFG_10], 0);
}

static void chg_test_wireless(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, true);
	int i, before = 0;

	chg_step(m);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 1);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_EQ(test, chg_insel(m), CHG_INSEL);

	/* ramp */
	chg_pad(m, 700000);
	for (i = 0; i < 10; i++) {
		int ua;

		chg_step(m);
		ua = get_input_current_limit(&m->chg);
		KUNIT_EXPECT_LE(test, ua - before, 131250);
		KUNIT_EXPECT_LE(test, ua, 700000);
		before = ua;
		if (!i)
			KUNIT_EXPECT_EQ(test, ua, 125000);
	}
	KUNIT_EXPECT_EQ(test, before, 687500);	/* 700 mA rounded down */
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL);
	m->reg[MAX77759_CHGR_REG_CHG_DETAILS_02] = MAX77759_CHGR_REG_CHG_DETAILS_02_WCIN_STS;
	KUNIT_EXPECT_EQ(test, get_online(&m->chg), 1);
	KUNIT_EXPECT_EQ(test, get_chg_health(&m->chg), POWER_SUPPLY_HEALTH_GOOD);

	/* less at once */
	m->wlc_ua = 250000;
	chg_step(m);
	KUNIT_EXPECT_EQ(test, get_input_current_limit(&m->chg), 250000);

	/* voltage lost while the receiver still reports online: ramp starts again */
	m->wlc_ua = 700000;
	chg_steps(m, 10);
	chg_voltage(m, 0, 0);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_EQ(test, get_online(&m->chg), 0);
	chg_voltage(m, 0, MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, get_input_current_limit(&m->chg), 125000);

	/* above the overvoltage threshold: off */
	chg_voltage(m, 0, MAX77759_CHGR_CHGIN_DTLS_VBUS_OVERVOLTAGE);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
}

/* without the table nobody watches the battery: the receiver stays off, USB works */
static void chg_test_no_table(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, true);

	m->chg.msc_an = false;
	m->wlc_allowed = 1;
	chg_pad(m, 700000);
	chg_steps(m, 5);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 0);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);
	KUNIT_EXPECT_FALSE(test, chg_queued(m));

	chg_usb(m, 3000000);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 0);
}

static void chg_test_usb_wins(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, true);

	chg_pad(m, 700000);
	chg_steps(m, 10);

	/* plugged in, current not negotiated yet: neither input */
	chg_voltage(m, MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID, MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 0);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);

	chg_usb(m, 3000000);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 0);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	KUNIT_EXPECT_EQ(test, get_input_current_limit(&m->chg), 3000000);

	/* USB directly from wireless, then back */
	chg_usb(m, 0);
	chg_steps(m, 10);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 1);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	m->chg.neu = false;
	chg_usb(m, 1500000);
	chg_step(m);
	KUNIT_EXPECT_TRUE(test, m->chg.neu);		/* new session */
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
}

static void chg_test_otg(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, true);

	chg_pad(m, 700000);
	chg_steps(m, 10);

	KUNIT_EXPECT_EQ(test, enable_chgin_otg(&m->rdev), 0);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OTG_BOOST_ON);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);

	/*
	 * The external converter takes over before psy_work has run: the table must
	 * not charge the battery from our own 5 V.
	 */
	KUNIT_EXPECT_EQ(test, disable_chgin_otg(&m->rdev), 0);
	KUNIT_EXPECT_NE(test, m->chg.eingang_ua, 0);
	KUNIT_EXPECT_EQ(test, charger_set_mode(&m->chg, MAX77759_CHGR_MODE_CHG_BUCK_ON), -EBUSY);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);

	/* nor right afterwards */
	chg_queued(m);
	chg_steps(m, 5);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 0);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_TRUE(test, chg_queued(m));

	/* the pause is over, no 5 V any more */
	m->chg.otg_end = jiffies;
	chg_steps(m, 10);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 1);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL);

	/* a supply right after the 5 V output does not have to wait */
	KUNIT_EXPECT_EQ(test, enable_chgin_otg(&m->rdev), 0);
	KUNIT_EXPECT_EQ(test, disable_chgin_otg(&m->rdev), 0);
	chg_usb(m, 3000000);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);
}

/* the bus fails while the 5 V output is being switched on, at any access */
static void chg_test_otg_error(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, true);
	int i;

	for (i = 1; i < 12; i++) {
		int ret;

		chg_pad(m, 700000);
		chg_steps(m, 10);
		KUNIT_ASSERT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL);
		chg_queued(m);

		m->fail = i;
		ret = enable_chgin_otg(&m->rdev);
		m->fail = 0;
		KUNIT_EXPECT_TRUE(test, chg_queued(m));
		KUNIT_EXPECT_EQ(test, charger_set_mode(&m->chg, MAX77759_CHGR_MODE_CHG_BUCK_ON),
				-EBUSY);
		if (!ret)
			disable_chgin_otg(&m->rdev);
		m->chg.otg_end = jiffies;
	}
}

/* a dead bus: never give up while the chip may still charge or a receiver is there */
static void chg_test_dead_bus(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, false);
	int i;

	chg_usb(m, 3000000);
	chg_step(m);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);

	/* unplugged, but the chip cannot be switched off */
	chg_usb(m, 0);
	m->dead = true;
	for (i = 0; i < 10; i++) {
		psy_work_item(&m->chg.psy_work.work);
		KUNIT_EXPECT_TRUE(test, chg_queued(m));
	}
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	m->dead = false;
	chg_queued(m);
	psy_work_item(&m->chg.psy_work.work);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_FALSE(test, chg_queued(m));

	/* off, no receiver: gives up as before */
	chg_usb(m, 3000000);
	m->dead = true;
	for (i = 0; i <= MAX_NUM_RETRIES; i++) {
		KUNIT_EXPECT_EQ(test, chg_queued(m), i > 0);
		psy_work_item(&m->chg.psy_work.work);
	}
	KUNIT_EXPECT_FALSE(test, chg_queued(m));
}

static void chg_test_dead_bus_wireless(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, true);
	int i;

	/* nothing is on, but nothing else would allow the receiver again either */
	chg_step(m);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 1);
	chg_queued(m);
	m->dead = true;
	for (i = 0; i < 10; i++) {
		psy_work_item(&m->chg.psy_work.work);
		KUNIT_EXPECT_TRUE(test, chg_queued(m));
	}
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 0);
	m->dead = false;

	chg_pad(m, 700000);
	chg_steps(m, 10);
	chg_queued(m);
	m->dead = true;
	for (i = 0; i < 10; i++) {
		psy_work_item(&m->chg.psy_work.work);
		KUNIT_EXPECT_TRUE(test, chg_queued(m));
	}
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 0);

	/* the receiver may start again without any other event */
	m->dead = false;
	chg_steps(m, 10);
	KUNIT_EXPECT_EQ(test, m->wlc_allowed, 1);
	KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_CHG_BUCK_ON);
	KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL);
}

/* random events and register errors; the rules are checked at every write */
static void chg_test_random(struct kunit *test)
{
	struct chg_mock *m = chg_new(test, true);
	struct rnd_state rnd;
	bool otg = false;
	int i;

	prandom_seed_state(&rnd, 9412);
	for (i = 0; i < 20000; i++) {
		const u32 r = prandom_u32_state(&rnd);

		switch (r % 8) {
		case 0:
			chg_usb(m, r & BIT(8) ? 1500000 : 0);
			break;
		case 1:
			chg_pad(m, r & BIT(8) ? 100000 + (r >> 9) % 10 * 100000 : 0);
			break;
		case 2:
			chg_voltage(m, (r >> 8) & 3, (r >> 10) & 3);
			break;
		case 3:
			if (!otg)
				otg = !enable_chgin_otg(&m->rdev);
			else
				otg = !!disable_chgin_otg(&m->rdev);
			break;
		case 4:
			m->chg.otg_end = jiffies;
			break;
		case 5:
			m->fail = 1 + (r >> 8) % 12;
			break;
		}
		chg_steps(m, 1 + (r >> 20) % 3);
		if (m->chg.insel != INSEL_UNKNOWN)
			KUNIT_EXPECT_EQ(test, chg_insel(m), m->chg.insel);

		/* without errors the result has to match the inputs */
		if (m->fail)
			continue;
		m->chg.psy_work_retry_cnt = 0;
		chg_steps(m, 2);
		if (m->usb_online && !otg)
			KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);
		if (m->usb_online || otg)
			KUNIT_EXPECT_EQ(test, m->wlc_allowed, 0);
		if (m->chg.source == MAX77759_SOURCE_WIRELESS) {
			KUNIT_EXPECT_EQ(test, chg_insel(m), MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL);
			KUNIT_EXPECT_LE(test, max77759_wcin_get_ilim(m->chg.regmap),
					max(m->wlc_ua, 125000));
		} else if (m->chg.source == MAX77759_SOURCE_NONE && !otg) {
			KUNIT_EXPECT_EQ(test, chg_mode(m), MAX77759_CHGR_MODE_OFF);
		}
	}
}

static struct kunit_case chg_cases[] = {
	KUNIT_CASE(chg_test_usb_only),
	KUNIT_CASE(chg_test_wireless),
	KUNIT_CASE(chg_test_no_table),
	KUNIT_CASE(chg_test_usb_wins),
	KUNIT_CASE(chg_test_otg),
	KUNIT_CASE(chg_test_otg_error),
	KUNIT_CASE(chg_test_dead_bus),
	KUNIT_CASE(chg_test_dead_bus_wireless),
	KUNIT_CASE(chg_test_random),
	{ }
};

static struct kunit_suite chg_suite = {
	.name = "max77759_charger",
	.test_cases = chg_cases,
};
kunit_test_suite(chg_suite);

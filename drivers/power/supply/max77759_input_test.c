// SPDX-License-Identifier: GPL-2.0-only
/* KUnit for max77759_input.c (included there): decision and register writes against a mock */

#include <kunit/device.h>
#include <kunit/test.h>

struct inp_mock {
	u8 reg[0x100];
	int locked_writes;	/* writes to CNFG_12 without the protection removed */
};

static int inp_read(void *ctx, unsigned int reg, unsigned int *val)
{
	struct inp_mock *m = ctx;

	*val = m->reg[reg];
	return 0;
}

static int inp_write(void *ctx, unsigned int reg, unsigned int val)
{
	struct inp_mock *m = ctx;

	if (reg == MAX77759_CHGR_REG_CHG_CNFG_12 &&
	    (m->reg[MAX77759_CHGR_REG_CHG_CNFG_06] & MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT) !=
	    MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT) {
		m->locked_writes++;
		return 0;
	}
	m->reg[reg] = val;
	return 0;
}

static const struct regmap_config inp_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.reg_read = inp_read,
	.reg_write = inp_write,
};

static struct regmap *inp_setup(struct kunit *test, struct inp_mock **m)
{
	struct device *dev = kunit_device_register(test, "max77759-input");
	struct regmap *r;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	*m = kunit_kzalloc(test, sizeof(**m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, *m);
	r = devm_regmap_init(dev, NULL, *m, &inp_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, r);
	return r;
}

/* all combinations: the rules must hold in every one of them */
static void inp_rules(struct kunit *test)
{
	int i;

	for (i = 0; i < 128; i++) {
		struct max77759_input_state st = {
			.otg = i & 1,
			.chgin_valid = i & 2,
			.usb_ua = i & 4 ? 500000 : 0,
			.wlc_present = i & 8,
			.wlc_online = i & 16,
			.wlc_ua = i & 32 ? 125000 : 0,
			.wcin_valid = i & 64,
		};
		const bool usb = st.chgin_valid || st.usb_ua;
		struct max77759_input in;

		max77759_input_choose(&st, &in);

		/* USB and 5 V output always turn the receiver off */
		if (st.otg || usb || !st.wlc_present) {
			KUNIT_EXPECT_FALSE_MSG(test, in.wlc_allowed, "case %#x", i);
			KUNIT_EXPECT_EQ_MSG(test, in.insel, INSEL_USB, "case %#x", i);
			KUNIT_EXPECT_NE_MSG(test, in.source, MAX77759_SOURCE_WIRELESS,
					    "case %#x", i);
		} else {
			KUNIT_EXPECT_TRUE_MSG(test, in.wlc_allowed, "case %#x", i);
		}
		if (st.otg)
			KUNIT_EXPECT_EQ_MSG(test, in.source, MAX77759_SOURCE_NONE, "case %#x", i);
		else if (st.usb_ua)
			KUNIT_EXPECT_EQ_MSG(test, in.source, MAX77759_SOURCE_USB, "case %#x", i);

		/* a source always has a limit and exactly one selected input */
		KUNIT_EXPECT_EQ_MSG(test, in.source != MAX77759_SOURCE_NONE, in.ua > 0,
				    "case %#x", i);
		if (in.source == MAX77759_SOURCE_WIRELESS) {
			KUNIT_EXPECT_EQ_MSG(test, in.insel, INSEL_WIRELESS, "case %#x", i);
			KUNIT_EXPECT_TRUE_MSG(test, st.wcin_valid && st.wlc_online, "case %#x", i);
		}
	}
}

static void inp_select(struct kunit *test)
{
	struct inp_mock *m;
	struct regmap *r = inp_setup(test, &m);

	/* other bits of the register stay, WCIN_REG goes to 4.5 V */
	m->reg[MAX77759_CHGR_REG_CHG_CNFG_12] = 0x80 | INSEL_USB | 0x18 | 0x06 | 0x01;
	m->reg[MAX77759_CHGR_REG_CHG_CNFG_06] = 0x01;

	KUNIT_EXPECT_EQ(test, max77759_input_select(r, INSEL_WIRELESS), 0);
	KUNIT_EXPECT_EQ(test, m->reg[MAX77759_CHGR_REG_CHG_CNFG_12],
			0x80 | INSEL_WIRELESS | 0x18 | 0x01);
	KUNIT_EXPECT_EQ(test, m->locked_writes, 0);
	/* protected again */
	KUNIT_EXPECT_EQ(test, m->reg[MAX77759_CHGR_REG_CHG_CNFG_06], 0x01);

	KUNIT_EXPECT_EQ(test, max77759_input_select(r, INSEL_USB), 0);
	KUNIT_EXPECT_EQ(test, m->reg[MAX77759_CHGR_REG_CHG_CNFG_12],
			0x80 | INSEL_USB | 0x18 | 0x01);
}

static void inp_ilim(struct kunit *test)
{
	/* values from Android's max77759_wcin_set_ilim_max_ua() */
	static const struct { int ua; u8 sel; } v[] = {
		{ 0, 0x00 }, { 100000, 0x01 }, { 125000, 0x01 }, { 156250, 0x04 },
		{ 250000, 0x07 }, { 500000, 0x0f }, { 700000, 0x15 }, { 1100000, 0x22 },
	};
	struct inp_mock *m;
	struct regmap *r = inp_setup(test, &m);
	int i, ua;

	m->reg[MAX77759_CHGR_REG_CHG_CNFG_10] = 0x80;
	for (i = 0; i < ARRAY_SIZE(v); i++) {
		KUNIT_EXPECT_EQ(test, max77759_wcin_set_ilim(r, v[i].ua), 0);
		KUNIT_EXPECT_EQ(test, m->reg[MAX77759_CHGR_REG_CHG_CNFG_10], 0x80 | v[i].sel);
	}

	/* never more than requested, apart from the lowest step */
	for (ua = WCIN_ILIM_MIN_UA; ua <= 3000000; ua += 7000) {
		KUNIT_EXPECT_EQ(test, max77759_wcin_set_ilim(r, ua), 0);
		KUNIT_EXPECT_LE(test, max77759_wcin_get_ilim(r), ua);
	}
	KUNIT_EXPECT_EQ(test, max77759_wcin_set_ilim(r, 5000000), 0);
	KUNIT_EXPECT_EQ(test, max77759_wcin_get_ilim(r), 2000000);
	KUNIT_EXPECT_EQ(test, max77759_wcin_set_ilim(r, -1), -EINVAL);
}

static void inp_ramp(struct kunit *test)
{
	int ua = 0, steps = 0;

	KUNIT_EXPECT_EQ(test, max77759_input_ramp(0, 700000), 125000);
	while (ua != 700000 && steps < 20) {
		const int next = max77759_input_ramp(ua, 700000);

		KUNIT_EXPECT_LE(test, next - ua, 125000);
		ua = next;
		steps++;
	}
	KUNIT_EXPECT_EQ(test, steps, 7);
	KUNIT_EXPECT_EQ(test, max77759_input_ramp(700000, 700000), 700000);
	KUNIT_EXPECT_EQ(test, max77759_input_ramp(700000, 250000), 250000);
	KUNIT_EXPECT_EQ(test, max77759_input_ramp(0, 100000), 100000);
}

static struct kunit_case inp_cases[] = {
	KUNIT_CASE(inp_ramp),
	KUNIT_CASE(inp_rules),
	KUNIT_CASE(inp_select),
	KUNIT_CASE(inp_ilim),
	{ }
};

static struct kunit_suite inp_suite = {
	.name = "max77759_input",
	.test_cases = inp_cases,
};
kunit_test_suite(inp_suite);

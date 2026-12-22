// SPDX-License-Identifier: GPL-2.0-only
/* KUnit for p9412_charger.c (included there): the state machine against a mock of the chip */

#include <kunit/device.h>
#include <kunit/test.h>

struct p9412_mock {
	struct p9412 r;
	u8 reg[0x200];
	bool field;
	int reads_fail;		/* next accesses fail, then it answers again */
	bool fod_stuck;
	bool no_vout;		/* the output voltage cannot be read */
	bool vbus;
	bool otg;
	int temp, soc, batt_ret;
	u64 now;
	int changed;
	int writes;		/* everything apart from interrupt bits */
	int epts, csps;
	u8 last_ept;
	int cut_after_ept;	/* the pad cuts the power after so many */
	int stale;		/* interrupts that were still set when they were enabled */
};

static struct p9412_mock *mock_of(struct p9412 *r)
{
	return container_of(r, struct p9412_mock, r);
}

static bool mock_answers(struct p9412_mock *m)
{
	if (m->reads_fail) {
		m->reads_fail--;
		return false;
	}
	return m->field && m->vbus;
}

static int mock_read(void *ctx, unsigned int reg, unsigned int *val)
{
	struct p9412_mock *m = ctx;

	if (!mock_answers(m))
		return -ENXIO;
	if (m->no_vout && reg == P9412_VOUT_REG)
		return -EIO;
	*val = m->reg[reg];
	return 0;
}

static int mock_write(void *ctx, unsigned int reg, unsigned int val)
{
	struct p9412_mock *m = ctx;

	if (!mock_answers(m))
		return -ENXIO;

	if (reg >= P9412_INT_ENABLE_REG && reg < P9412_INT_CLEAR_REG + 2) {
		m->reg[reg] = val;
		if (reg == P9412_INT_ENABLE_REG && get_unaligned_le16(&m->reg[P9412_INT_REG]))
			m->stale++;
		return 0;
	}
	if (reg == P9412_COM_REG) {
		if (val & P9412_COM_CLRINT) {
			m->reg[P9412_INT_REG] &= ~m->reg[P9412_INT_CLEAR_REG];
			m->reg[P9412_INT_REG + 1] &= ~m->reg[P9412_INT_CLEAR_REG + 1];
		}
		if (val & P9412_COM_SENDEPT) {
			m->last_ept = m->reg[P9412_EPT_REG];
			if (++m->epts == m->cut_after_ept)
				m->field = false;
		}
		if (val & P9412_COM_SENDCSP)
			m->csps++;
		if (val & ~P9412_COM_CLRINT)
			m->writes++;
		return 0;	/* done at once */
	}
	if (reg == P9412_COM_REG + 1 && !val)
		return 0;	/* upper half of a command */
	m->writes++;
	if (m->fod_stuck && reg >= P9412_FOD_REG && reg < P9412_FOD_REG + P9412_FOD_LEN)
		return 0;
	m->reg[reg] = val;
	return 0;
}

static const struct regmap_config mock_regmap = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x1ff,
	.reg_read = mock_read,
	.reg_write = mock_write,
};

static u64 mock_now(struct p9412 *r)
{
	return mock_of(r)->now;
}

static void mock_sleep(struct p9412 *r, unsigned int ms)
{
	mock_of(r)->now += ms;
}

static int mock_battery(struct p9412 *r, int *temp, int *soc)
{
	struct p9412_mock *m = mock_of(r);

	*temp = m->temp;
	*soc = m->soc;
	return m->batt_ret;
}

static bool mock_otg(struct p9412 *r)
{
	return mock_of(r)->otg;
}

static void mock_power(struct p9412 *r, bool on)
{
	mock_of(r)->vbus = on;
}

static void mock_changed(struct p9412 *r)
{
	mock_of(r)->changed++;
}

static const struct p9412_ops mock_ops = {
	.now_ms = mock_now,
	.sleep = mock_sleep,
	.battery = mock_battery,
	.otg = mock_otg,
	.power = mock_power,
	.changed = mock_changed,
};

static void mock_set16(struct p9412_mock *m, unsigned int reg, u16 val)
{
	put_unaligned_le16(val, &m->reg[reg]);
}

static void test_restore_params(void *unused)
{
	monitor = true;
	min_level = 1;
}

/* charging allowed and no fixed thermal step, unless a test wants something else */
static struct p9412_mock *mock_new(struct kunit *test)
{
	struct p9412_mock *m;
	struct device *dev;
	int i;

	/* before the device, so that it outlives the supply and its work */
	m = kunit_kzalloc(test, sizeof(*m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m);
	dev = kunit_device_register(test, "p9412");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	m->r.dev = dev;
	m->r.ops = &mock_ops;
	m->r.state = P9412_IDLE;
	m->r.allowed = true;
	m->r.q_factor = 67;
	m->r.limit_ua[0] = 1100000;
	m->r.limit_ua[1] = 500000;
	m->r.limit_ua[2] = 250000;
	m->r.limit_ua[3] = 100000;
	for (i = 0; i < P9412_FOD_LEN; i++) {
		m->r.fod_bpp[i] = 0x10 + i;
		m->r.fod_epp[i] = 0x80 + i;
	}
	mutex_init(&m->r.lock);
	m->r.regmap = devm_regmap_init(dev, NULL, m, &mock_regmap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m->r.regmap);

	m->vbus = true;
	m->temp = 250;
	m->soc = 50;
	m->now = 1000000;
	mock_set16(m, P9412_CHIP_ID_REG, P9412_CHIP_ID);

	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, test_restore_params, NULL), 0);
	monitor = false;
	min_level = 0;
	return m;
}

static void mock_pad(struct p9412_mock *m, u8 mode, u16 mfg, u8 neg_power, u16 vout_mv)
{
	m->field = true;
	m->reg[P9412_MODE_REG] = mode;
	m->reg[P9412_NEG_POWER_REG] = neg_power;
	mock_set16(m, P9412_MFG_CODE_REG, mfg);
	mock_set16(m, P9412_VOUT_SET_REG, vout_mv / 10);
	mock_set16(m, P9412_VOUT_REG, vout_mv);
	mock_set16(m, P9412_IOUT_REG, 100);
	mock_set16(m, P9412_STATUS_REG, P9412_INT_VOUT);
}

/* let the state machine run for a time, as the work would do */
static void mock_run(struct p9412_mock *m, unsigned int ms)
{
	const u64 end = m->now + ms;

	while (m->now < end) {
		unsigned int next = p9412_step(&m->r);

		if (!next)
			break;
		m->now += next;
	}
	m->now = max(m->now, end);
}

static void test_bpp(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), 0);	/* no pad: wait for the interrupt */
	KUNIT_EXPECT_EQ(test, m->changed, 0);

	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	mock_set16(m, P9412_INT_REG, P9412_INT_VRECTON | P9412_INT_CCERROR | P9412_INT_PPRCVD);
	mock_run(m, 1000);
	KUNIT_EXPECT_EQ(test, m->stale, 0);
	KUNIT_EXPECT_EQ(test, m->r.sessions, 1);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 700000);
	KUNIT_EXPECT_EQ(test, m->reg[P9412_Q_FACTOR_REG], 67);
	KUNIT_EXPECT_EQ(test, m->reg[P9412_ILIM_REG], 15);
	KUNIT_EXPECT_MEMEQ(test, &m->reg[P9412_FOD_REG], m->r.fod_bpp, P9412_FOD_LEN);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(&m->reg[P9412_INT_ENABLE_REG]), P9412_INT_USED);
	KUNIT_EXPECT_EQ(test, m->reg[P9412_CSP_REG], 50);
	KUNIT_EXPECT_EQ(test, m->csps, 1);

	mock_run(m, 8 * 60 * 1000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 900000);
	KUNIT_EXPECT_EQ(test, m->csps, 1);		/* only when it changes */

	/* pad gone: one more look, then only the interrupt counts */
	m->field = false;
	mock_run(m, 1000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_IDLE);
	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), 0);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 0);
	KUNIT_EXPECT_EQ(test, m->epts, 0);
}

static void test_epp(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	mock_pad(m, P9412_MODE_EPP, 0x20, 30, 9000);
	m->reg[P9412_EPP_CAL_REG] = BIT(3);
	mock_run(m, 1000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 1100000);
	KUNIT_EXPECT_EQ(test, m->reg[P9412_MOT_REG], P9412_MOT_40PCT);
	KUNIT_EXPECT_MEMEQ(test, &m->reg[P9412_FOD_REG], m->r.fod_epp, P9412_FOD_LEN);
	KUNIT_EXPECT_EQ(test, m->csps, 0);		/* still calibrating */

	m->reg[P9412_EPP_CAL_REG] = 0;
	mock_run(m, 6000);
	KUNIT_EXPECT_EQ(test, m->csps, 1);
}

static void test_monitor(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	monitor = true;
	mock_pad(m, P9412_MODE_EPP, 0x20, 30, 9000);
	mock_run(m, 60000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	KUNIT_EXPECT_TRUE(test, m->r.watch);
	KUNIT_EXPECT_EQ(test, m->r.vout_mv, 9000);

	/* USB and heat cut the power, without a word to the pad */
	m->r.allowed = false;
	p9412_step(&m->r);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	m->r.allowed = true;
	mock_run(m, 5000);
	KUNIT_EXPECT_TRUE(test, m->vbus);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	m->temp = 500;
	mock_run(m, 60000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	KUNIT_EXPECT_EQ(test, m->writes, 0);

	/* switching it off only counts from the next session on */
	m->temp = 250;
	mock_run(m, 60000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	monitor = false;
	mock_run(m, 20000);
	KUNIT_EXPECT_TRUE(test, m->r.watch);
	KUNIT_EXPECT_EQ(test, m->writes, 0);
	m->r.events = P9412_INT_VRECTON;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	KUNIT_EXPECT_FALSE(test, m->r.watch);

	/* switching it on ends charging with the next step and goes on watching */
	monitor = true;
	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), P9412_BOOT_MS);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 0);
	KUNIT_EXPECT_EQ(test, m->epts, 3);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	KUNIT_EXPECT_TRUE(test, m->r.watch);
}

/* min_level = 4 switches the receiver off at once and for as long as it is set */
static void test_off_switch(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	mock_run(m, 1000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	min_level = P9412_LEVELS;
	mock_run(m, P9412_POLL_MS);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	mock_run(m, 10 * 60 * 1000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	min_level = 3;
	mock_run(m, 40000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 100000);
}

static void test_usb(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	mock_run(m, 1000);

	m->r.allowed = false;
	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), 0);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	KUNIT_EXPECT_EQ(test, m->epts, 3);
	KUNIT_EXPECT_EQ(test, m->last_ept, P9412_EPT_RESTART);
	KUNIT_EXPECT_EQ(test, m->reg[P9412_CMFET_REG], P9412_CMFET_ALL_OFF);
	KUNIT_EXPECT_EQ(test, m->reg[P9412_HIVOUT_CMFET_REG], P9412_CMFET_ALL_OFF);

	/* unplugged: starts again on the pad */
	m->r.allowed = true;
	mock_run(m, 2000);
	KUNIT_EXPECT_TRUE(test, m->vbus);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);

	/* the pad cuts the power after the first packet */
	m->epts = 0;
	m->cut_after_ept = 1;
	m->otg = true;
	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), 0);
	KUNIT_EXPECT_EQ(test, m->epts, 1);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	m->otg = false;
	mock_run(m, 2000);
	KUNIT_EXPECT_TRUE(test, m->vbus);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_IDLE);
}

static void test_temperature(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	mock_run(m, 1000);
	m->temp = 370;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 500000);
	m->temp = 390;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 250000);
	m->temp = 371;		/* hysteresis: 39 - 2 */
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 250000);
	m->temp = 370;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 500000);

	m->temp = 430;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	KUNIT_EXPECT_EQ(test, m->last_ept, P9412_EPT_UNKNOWN);
	mock_run(m, 5 * 60 * 1000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	m->temp = 400;		/* below 43 - 2, but not below 41 - 2 */
	mock_run(m, 35000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 100000);
	m->temp = 390;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 250000);

	/* no temperature: lowest current, never more */
	m->temp = 250;
	mock_run(m, 5000);
	m->batt_ret = -EAGAIN;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 100000);
	m->batt_ret = 0;

	/* default of the module: never above 500 mA */
	min_level = 1;
	mock_run(m, 8 * 60 * 1000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 500000);
}

static void test_faults(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	mock_run(m, 1000);

	/* chip too hot; plugging USB does not shorten the pause */
	m->r.events = P9412_INT_OVT;
	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), P9412_HOLD_MS);
	KUNIT_EXPECT_EQ(test, m->last_ept, P9412_EPT_OVERTEMP);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	m->r.allowed = false;
	p9412_step(&m->r);
	m->r.allowed = true;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	mock_run(m, 32000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);

	/* chip hot, but no interrupt yet */
	mock_set16(m, P9412_DIE_TEMP_REG, 79);
	mock_run(m, P9412_POLL_MS);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	mock_set16(m, P9412_DIE_TEMP_REG, 80);
	m->last_ept = 0;
	mock_run(m, P9412_POLL_MS);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_EQ(test, m->last_ept, P9412_EPT_OVERTEMP);
	mock_set16(m, P9412_DIE_TEMP_REG, 40);
	mock_run(m, 40000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);

	/* overcurrent that goes away: 100 mA less for this session */
	mock_run(m, 8 * 60 * 1000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 900000);
	m->r.icl_ua = 1000000;
	m->r.events = P9412_INT_OVC;
	p9412_step(&m->r);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 900000);
	KUNIT_EXPECT_EQ(test, m->r.link.ocp_ua, 900000);

	/* overcurrent that stays */
	mock_set16(m, P9412_IOUT_REG, 1500);
	mock_set16(m, P9412_STATUS_REG, P9412_INT_VOUT | P9412_INT_OVC);
	p9412_step(&m->r);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_EQ(test, m->last_ept, P9412_EPT_OVERCURRENT);

	/* output voltage higher than anything we negotiate: never online for the charger */
	mock_pad(m, P9412_MODE_EPP, 0x20, 30, 19000);
	m->changed = 0;
	mock_run(m, 31000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 0);
	KUNIT_EXPECT_EQ(test, m->last_ept, P9412_EPT_OVERVOLTAGE);
}

static void test_bus(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);
	int i;

	/* wrong chip: nothing is written */
	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	mock_set16(m, P9412_CHIP_ID_REG, 0x9222);
	mock_run(m, 20000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_FIELD);
	KUNIT_EXPECT_EQ(test, m->writes, 0);
	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), P9412_POLL_MS);
	mock_set16(m, P9412_CHIP_ID_REG, P9412_CHIP_ID);

	/* foreign object detection does not take the values: no charging */
	m->fod_stuck = true;
	mock_run(m, 20000);
	KUNIT_EXPECT_LT(test, m->r.state, P9412_ONLINE);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 0);
	m->fod_stuck = false;
	mock_run(m, 10000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);

	/* a single missing answer neither ends the session nor loses a fault */
	m->reads_fail = 1;
	m->r.events = P9412_INT_OVT;
	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), P9412_MISS_MS);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	p9412_step(&m->r);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	mock_run(m, 40000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);

	/* whatever access fails, it recovers and stays within the limit */
	for (i = 1; i < 60; i++) {
		m->reads_fail = i;
		mock_run(m, 5000);
		KUNIT_EXPECT_LE(test, m->r.icl_ua, 700000);
		m->reads_fail = 0;
		if (m->r.state == P9412_IDLE)
			m->r.events = P9412_INT_VRECTON;
		mock_run(m, 12000);
		KUNIT_EXPECT_EQ_MSG(test, m->r.state, P9412_ONLINE, "%d failures", i);
	}

	/* the bus is blocked for a while: goes on without a new interrupt */
	m->reads_fail = P9412_MISSES;
	for (i = 1; i < P9412_MISSES; i++)
		KUNIT_EXPECT_EQ(test, p9412_step(&m->r), P9412_MISS_MS);
	KUNIT_EXPECT_EQ(test, p9412_step(&m->r), P9412_POLL_MS);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_IDLE);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 0);
	mock_run(m, 1000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);

	/* it answers, but without measurements: ends soon, although the battery is hot */
	m->no_vout = true;
	m->temp = 500;
	m->epts = 0;
	mock_run(m, 6000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_EQ(test, m->epts, 3);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	m->no_vout = false;
	m->temp = 250;
	mock_run(m, 40000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);

	/* put down again unnoticed: new session with its own limits */
	m->r.sessions = 0;
	m->r.link.ocp_ua = 300000;
	m->r.events = P9412_INT_VRECTON;
	p9412_step(&m->r);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_FIELD);
	mock_run(m, 1000);
	KUNIT_EXPECT_EQ(test, m->r.sessions, 1);
	KUNIT_EXPECT_EQ(test, m->r.link.ocp_ua, 0);
}

/* unloading: the charger may still allow charging, but nothing starts any more */
static void test_unload(struct kunit *test)
{
	const union power_supply_propval on = { .intval = 1 };
	struct p9412_mock *m = mock_new(test);
	struct power_supply_config cfg = { .drv_data = &m->r };
	struct power_supply *psy;

	INIT_DELAYED_WORK(&m->r.work, p9412_work);
	psy = devm_power_supply_register(m->r.dev, &p9412_psy_desc, &cfg);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, psy);

	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	mock_run(m, 1000);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_ONLINE);
	p9412_cleanup(&m->r);
	KUNIT_EXPECT_EQ(test, m->r.state, P9412_OFF);
	KUNIT_EXPECT_FALSE(test, m->vbus);
	KUNIT_EXPECT_EQ(test, power_supply_set_property(psy, POWER_SUPPLY_PROP_ONLINE, &on), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&m->r.work));
	msleep(20);
	KUNIT_EXPECT_FALSE(test, m->vbus);
}

/* the packet of a phone may come before the output is on */
static void test_phone(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	m->reg[P9412_PP_RECV_REG] = 0x4f;
	m->reg[P9412_PP_RECV_REG + 4] = BIT(2);
	m->r.events = P9412_INT_VRECTON | P9412_INT_PPRCVD;
	mock_run(m, 1000);
	KUNIT_EXPECT_TRUE(test, m->r.link.phone);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 600000);
}

/* no combination may exceed Android's limits */
static void test_limits(struct kunit *test)
{
	static const u32 limit[P9412_LEVELS] = { 1100000, 500000, 250000, 100000 };
	static const u16 mfg[] = { 0, 0x20, P9412_MFG_GOOGLE, P9412_MFG_GOOGLE_2 };
	static const u32 t[] = { 0, 399999, 400000, 420000, 10000000 };
	int mode, np, i, j, level;

	for (mode = 0; mode < 5; mode++)
	for (np = 0; np < 64; np++)
	for (i = 0; i < ARRAY_SIZE(mfg); i++)
	for (j = 0; j < ARRAY_SIZE(t); j++)
	for (level = 0; level <= P9412_LEVELS; level++) {
		struct p9412_link l = {
			.mode = mode, .neg_power = np, .mfg = mfg[i],
			.online_ms = t[j], .level = level,
		};
		int ua = p9412_icl(&l, limit), most;

		if (level == P9412_LEVELS) {
			KUNIT_EXPECT_EQ(test, ua, 0);
			continue;
		}
		most = mode == P9412_MODE_EPP ? 1100000 :
		       mode == P9412_MODE_BPP ? (t[j] < P9412_BPP_LATE_MS ? 700000 : 900000) :
		       500000;
		KUNIT_EXPECT_GT(test, ua, 0);
		KUNIT_EXPECT_LE(test, ua, most);
		KUNIT_EXPECT_LE(test, ua, (int)limit[level]);
		if (p9412_google(mfg[i]) && t[j] < 400000)
			KUNIT_EXPECT_LE(test, ua, 500000);
		if (mode == P9412_MODE_EPP && mfg[i] != P9412_MFG_GOOGLE && np < 20)
			KUNIT_EXPECT_LE(test, ua, 700000);
	}
}

static void test_soft_limit(struct kunit *test)
{
	struct p9412_mock *m = mock_new(test);

	KUNIT_EXPECT_EQ(test, p9412_soft_limit(0, 300000), 340000);
	KUNIT_EXPECT_EQ(test, p9412_soft_limit(340000, 330000), 390000);	/* limits itself */
	KUNIT_EXPECT_EQ(test, p9412_soft_limit(340000, 310000), 340000);
	KUNIT_EXPECT_EQ(test, p9412_soft_limit(340000, 200000), 240000);

	/* only BPP and only near the end; never above the normal limit */
	mock_pad(m, P9412_MODE_BPP, 0, 0, 5000);
	mock_set16(m, P9412_IOUT_REG, 690);
	m->soc = 91;
	mock_run(m, 60000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 700000);
	mock_set16(m, P9412_IOUT_REG, 200);
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 240000);
	m->soc = 90;
	mock_run(m, 5000);
	KUNIT_EXPECT_EQ(test, m->r.icl_ua, 700000);
}

static struct kunit_case p9412_cases[] = {
	KUNIT_CASE(test_bpp),
	KUNIT_CASE(test_epp),
	KUNIT_CASE(test_monitor),
	KUNIT_CASE(test_off_switch),
	KUNIT_CASE(test_usb),
	KUNIT_CASE(test_temperature),
	KUNIT_CASE(test_faults),
	KUNIT_CASE(test_bus),
	KUNIT_CASE(test_unload),
	KUNIT_CASE(test_phone),
	KUNIT_CASE(test_limits),
	KUNIT_CASE(test_soft_limit),
	{ }
};

static struct kunit_suite p9412_suite = {
	.name = "p9412",
	.test_cases = p9412_cases,
};
kunit_test_suite(p9412_suite);

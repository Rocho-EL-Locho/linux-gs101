// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qi receiver Renesas/IDT P9412 of the Pixel 6 (local, not for upstream)
 *
 * Registers, sequence and limits follow p9221_charger.c and p9221_chip.c of
 * kernel/google-modules/bms, branch android-gs-raviole-6.1-android16, GPL-2.0,
 * Copyright 2017-2022 Google LLC. Values of the board come from the device tree.
 *
 * The chip runs from the field of the pad: without a pad it does not answer on
 * I2C. Its firmware negotiates with the pad on its own (BPP 5 W, EPP) and
 * switches the output on. This driver watches that, sets the foreign object
 * detection values, limits the current and ends the transfer when USB is
 * plugged in, when the battery gets warm or when the chip reports a fault.
 * The current itself flows through WCIN of the charger (max77759_charger.c).
 *
 * Left out compared to Android: Google's proprietary high power mode with the
 * 2:1 converter (Pixel Stand), authentication, reverse charging and the
 * alignment hint.
 *
 * Deviations, all to the careful side:
 *  - Android limits by a skin temperature from sensors that Linux cannot read
 *    yet. Until then the first thermal step (500 mA) always applies and the
 *    battery temperature raises it, with thresholds of our own.
 *  - Output voltages above 14 V end the transfer (nothing without the high
 *    power mode needs them).
 *  - A chip temperature of 80 degrees ends the transfer. Android only waits for
 *    the chip's own overtemperature interrupt, but it knows the skin temperature.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/power/p9412.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/string_choices.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define P9412_CHIP_ID_REG	0x00	/* 16 bit */
#define   P9412_CHIP_ID		0x9412
#define P9412_STATUS_REG	0x34	/* 16 bit, same bits as INT */
#define P9412_INT_REG		0x36
#define P9412_INT_ENABLE_REG	0x38
#define P9412_INT_CLEAR_REG	0x3a
#define   P9412_INT_PPRCVD	BIT(15)	/* proprietary packet from the pad */
#define   P9412_INT_CCERROR	BIT(0)
#define   P9412_INT_OVT		BIT(2)	/* chip too hot */
#define   P9412_INT_OVC		BIT(3)	/* output overcurrent */
#define   P9412_INT_VRECTON	BIT(6)	/* a field appeared */
#define   P9412_INT_VOUT	BIT(7)	/* status: output is on */
#define P9412_ILIM_REG		0x3d	/* mA / 100 - 1 */
#define P9412_CSP_REG		0x3e	/* charge status for the pad, % */
#define P9412_EPT_REG		0x3f	/* reason for the end of the transfer */
#define P9412_VRECT_REG		0x40	/* 16 bit, mV */
#define P9412_VOUT_REG		0x42	/* 16 bit, mV */
#define P9412_IOUT_REG		0x44	/* 16 bit, mA */
#define P9412_DIE_TEMP_REG	0x46	/* 16 bit, degrees C */
#define P9412_MODE_REG		0x4c
#define   P9412_MODE_BPP	1
#define   P9412_MODE_EPP	2
#define   P9412_MODE_PROP	3
#define P9412_COM_REG		0x4e	/* 16 bit, reads 0 when done */
#define   P9412_COM_SENDEPT	BIT(3)
#define   P9412_COM_SENDCSP	BIT(4)
#define   P9412_COM_CLRINT	BIT(5)
#define P9412_PP_RECV_REG	0x58
#define P9412_VOUT_SET_REG	0x6c	/* 16 bit, 10 mV */
#define P9412_FOD_REG		0x70
#define   P9412_FOD_LEN		16
#define P9412_Q_FACTOR_REG	0x83
#define P9412_NEG_POWER_REG	0x89	/* 0.5 W */
#define P9412_EPP_CAL_REG	0xb8
#define   P9412_EPP_CAL_BUSY	(BIT(1) | BIT(3))
#define P9412_MFG_CODE_REG	0xba	/* 16 bit, maker of the pad */
#define P9412_MOT_REG		0xd0
#define   P9412_MOT_40PCT	0x10
#define P9412_CMFET_REG		0xf4
#define P9412_HIVOUT_CMFET_REG	0x11b
#define   P9412_CMFET_ALL_OFF	0xf0

/* Android's mask for the receiver without its high power and data channel part */
#define P9412_INT_USED		(P9412_INT_OVT | P9412_INT_OVC | P9412_INT_CCERROR | \
				 P9412_INT_PPRCVD | P9412_INT_VRECTON | P9412_INT_VOUT)

#define P9412_INT_ALL		0xffff

#define P9412_EPT_UNKNOWN	0x00
#define P9412_EPT_OVERTEMP	0x03
#define P9412_EPT_OVERVOLTAGE	0x04
#define P9412_EPT_OVERCURRENT	0x05
#define P9412_EPT_RESTART	0x0b

#define P9412_MFG_GOOGLE	0x72
#define P9412_MFG_GOOGLE_2	0x108

#define P9412_SETTLE_MS		100	/* Android: wait after VRECTON and after DC in */
#define P9412_BOOT_MS		500
#define P9412_VOUT_WAIT_MS	5000
#define P9412_POLL_MS		5000
#define P9412_MISS_MS		100
#define P9412_MISSES		3
#define P9412_TRIES		3
#define P9412_HOLD_MS		30000	/* pause after a fault or too high temperature */
#define P9412_EPT_WAIT_MS	500

#define P9412_BPP_UA		700000
#define P9412_BPP_LATE_UA	900000
#define P9412_BPP_LATE_MS	(7 * 60 * 1000)
#define P9412_EPP_10W_UA	1000000
#define P9412_EPP_UA		1100000
#define P9412_PROP_UA		500000
#define P9412_PHONE_UA		600000	/* another phone charges us */
#define P9412_AUTH_UA		500000	/* Google's pads until they are authenticated ... */
#define P9412_AUTH_MS		(400 * 1000)	/* ... or this time has passed */
#define P9412_RX_ILIM_MA	1600
#define P9412_OCP_STEP_UA	100000
#define P9412_OCP_MIN_UA	900000
#define P9412_OCP_MA		1400
#define P9412_SOFT_SOC		90
#define P9412_SOFT_MARGIN_UA	40000
#define P9412_SOFT_STEP_UA	50000
#define P9412_VOUT_MAX_MV	14000
#define P9412_DIE_MAX		80	/* degrees C */
#define P9412_FOD_EPP_MV	5500

#define P9412_LEVELS		4	/* thermal steps with a current, then off */
#define P9412_TEMP_HYST		20	/* 0.1 K */

#define P9412_IRQ_ERRORS	20
#define P9412_IRQ_PAUSE_MS	10000

/*
 * Only watch until the test plan has been done on the phone: report the pad and
 * its values, but write nothing except interrupt bits and never report ONLINE.
 * USB, the 5 V output and our limits still cut the power of the receiver. Setting
 * it while charging ends the transfer with the next step, within 5 s.
 */
static bool monitor = true;
module_param(monitor, bool, 0644);
MODULE_PARM_DESC(monitor, "Only watch the pad, do not charge (default: yes)");

static unsigned int min_level = 1;
module_param(min_level, uint, 0644);
MODULE_PARM_DESC(min_level, "Thermal step that always applies: 0 = none, 1 = 500 mA (default), 2 = 250 mA, 3 = 100 mA, 4 = receiver off");

enum p9412_state {
	P9412_OFF,		/* USB, 5 V output, temperature or fault */
	P9412_IDLE,		/* no pad */
	P9412_FIELD,		/* pad there, chip starting */
	P9412_WAIT_VOUT,
	P9412_SETTLE,		/* output on, waiting for it to settle */
	P9412_ONLINE,
};

static const char *const p9412_state_name[] = {
	"off", "no pad", "pad found", "waiting for output", "output on", "online",
};

struct p9412;

/* everything outside the chip, replaced by the tests */
struct p9412_ops {
	u64 (*now_ms)(struct p9412 *r);
	void (*sleep)(struct p9412 *r, unsigned int ms);
	int (*battery)(struct p9412 *r, int *temp, int *soc);
	bool (*otg)(struct p9412 *r);
	void (*power)(struct p9412 *r, bool on);
	void (*changed)(struct p9412 *r);
};

/* what the current limit depends on */
struct p9412_link {
	u8 mode;
	u8 neg_power;		/* 0.5 W */
	u16 mfg;
	bool phone;
	u64 online_ms;
	int level;
	int ocp_ua;		/* limit after overcurrent, 0 = none */
	int soft_ua;		/* limit near the end of charging, 0 = none */
};

struct p9412 {
	struct device *dev;
	struct regmap *regmap;
	const struct p9412_ops *ops;
	struct power_supply *psy;
	struct power_supply *fg;
	struct regulator *otg;
	struct notifier_block otg_nb;
	struct gpio_desc *vbus;
	struct delayed_work work;
	struct delayed_work irq_work;
	struct dentry *debugfs;
	int irq;

	u8 fod_bpp[P9412_FOD_LEN];
	u8 fod_epp[P9412_FOD_LEN];
	u8 q_factor;
	u32 limit_ua[P9412_LEVELS];

	struct mutex lock;	/* protects the following */
	enum p9412_state state;
	bool allowed;		/* by the charger */
	bool watch;		/* monitor; only switched off between sessions */
	u16 events;
	u64 since;		/* start of the state */
	u64 hold;		/* stay off until then */
	int misses;		/* no answer */
	int tries;		/* answers, but a transfer failed */
	int irq_errors;
	int batt_level;
	int soc_sent;
	struct p9412_link link;
	int icl_ua;
	int vout_set_mv, vout_mv, vrect_mv, iout_ma, die_temp;
	int batt_temp, soc;
	u8 ept;			/* last reason */
	unsigned int sessions, epts;
};

static int p9412_read8(struct p9412 *r, unsigned int reg, u8 *val)
{
	return regmap_bulk_read(r->regmap, reg, val, 1);
}

static int p9412_read16(struct p9412 *r, unsigned int reg, u16 *val)
{
	u8 b[2];
	int ret = regmap_bulk_read(r->regmap, reg, b, sizeof(b));

	if (!ret)
		*val = get_unaligned_le16(b);
	return ret;
}

static int p9412_write16(struct p9412 *r, unsigned int reg, u16 val)
{
	u8 b[2];

	put_unaligned_le16(val, b);
	return regmap_bulk_write(r->regmap, reg, b, sizeof(b));
}

static int p9412_command(struct p9412 *r, u16 cmd)
{
	u16 busy;
	int i, ret;

	for (i = 0; i < 5; i++) {
		ret = p9412_read16(r, P9412_COM_REG, &busy);
		if (ret)
			return ret;
		if (!busy)
			return p9412_write16(r, P9412_COM_REG, cmd);
		r->ops->sleep(r, 25);
	}
	return -EBUSY;
}

static bool p9412_google(u16 mfg)
{
	return mfg == P9412_MFG_GOOGLE || mfg == P9412_MFG_GOOGLE_2;
}

/* smallest of all limits, as Android's DC_ICL votable; 0 = off */
static int p9412_icl(const struct p9412_link *l, const u32 *limit_ua)
{
	int ua;

	if (l->level >= P9412_LEVELS)
		return 0;

	switch (l->mode) {
	case P9412_MODE_BPP:
		ua = l->online_ms < P9412_BPP_LATE_MS ? P9412_BPP_UA : P9412_BPP_LATE_UA;
		break;
	case P9412_MODE_EPP:
		if (l->mfg == P9412_MFG_GOOGLE)
			ua = P9412_EPP_10W_UA;
		else if (l->neg_power < 20)
			ua = P9412_BPP_UA;
		else if (l->neg_power < 22)
			ua = P9412_EPP_10W_UA;
		else
			ua = P9412_EPP_UA;
		break;
	default:
		ua = P9412_PROP_UA;
	}

	if (l->phone)
		ua = min(ua, P9412_PHONE_UA);
	if (p9412_google(l->mfg) && l->online_ms < P9412_AUTH_MS)
		ua = min(ua, P9412_AUTH_UA);
	if (l->ocp_ua)
		ua = min(ua, l->ocp_ua);
	if (l->soft_ua)
		ua = min(ua, l->soft_ua);
	return min_t(int, ua, limit_ua[max(l->level, 0)]);
}

/*
 * BPP near the end of charging: stay just above the current that flows, so
 * that load steps do not pull the output down (Android's WCIN_INLIM).
 */
static int p9412_soft_limit(int soft_ua, int iout_ua)
{
	if (soft_ua && iout_ua >= soft_ua - P9412_SOFT_MARGIN_UA / 2)
		return soft_ua + P9412_SOFT_STEP_UA;
	if (!soft_ua || soft_ua > iout_ua + P9412_SOFT_MARGIN_UA)
		return iout_ua + P9412_SOFT_MARGIN_UA;
	return soft_ua;
}

/* thermal step from the battery temperature (0.1 degrees C) */
static int p9412_batt_level(int temp, int old)
{
	static const int limit[P9412_LEVELS] = { 370, 390, 410, 430 };
	int up = 0, down = 0, i;

	for (i = 0; i < P9412_LEVELS; i++) {
		up += temp >= limit[i];
		down += temp > limit[i] - P9412_TEMP_HYST;
	}
	return max(up, min(old, down));
}

static int p9412_level(struct p9412 *r)
{
	if (r->ops->battery(r, &r->batt_temp, &r->soc)) {
		/* unknown temperature: lowest current */
		r->batt_temp = INT_MIN;
		r->soc = -1;
		r->batt_level = P9412_LEVELS - 1;
	} else {
		r->batt_level = p9412_batt_level(r->batt_temp, r->batt_level);
	}
	return max(r->batt_level, (int)min(READ_ONCE(min_level), P9412_LEVELS));
}

static void p9412_offline(struct p9412 *r, enum p9412_state state)
{
	const bool was_there = r->state > P9412_IDLE;

	WRITE_ONCE(r->state, state);
	r->since = r->ops->now_ms(r);
	r->misses = 0;
	r->tries = 0;
	if (state <= P9412_IDLE)
		r->events = 0;
	r->icl_ua = 0;
	r->vout_mv = 0;
	r->vrect_mv = 0;
	r->iout_ma = 0;
	if (was_there || state > P9412_IDLE)
		r->ops->changed(r);
}

/* End of power transfer, three times as Android; stops when the pad has cut the power */
static void p9412_send_ept(struct p9412 *r, u8 reason)
{
	u8 val;
	int i;

	r->ept = reason;
	r->epts++;
	for (i = 0; i < 3; i++) {
		if (regmap_write(r->regmap, P9412_EPT_REG, reason) ||
		    p9412_command(r, P9412_COM_SENDEPT))
			return;
		r->ops->sleep(r, P9412_EPT_WAIT_MS);
		if (p9412_read8(r, P9412_STATUS_REG, &val))
			return;
	}
}

static void p9412_off(struct p9412 *r, u8 reason, unsigned int hold_ms)
{
	u8 mode;

	/* plugging USB in and out does not shorten the pause after a fault */
	if (hold_ms)
		r->hold = r->ops->now_ms(r) + hold_ms;
	if (r->state == P9412_OFF)
		return;

	/*
	 * First tell the charger, then cut the power. While only watching, there
	 * are no words to the pad, but Android's rule still holds that the receiver
	 * is off next to USB (b/202526678), and so do our limits.
	 */
	p9412_offline(r, P9412_OFF);
	if (!r->watch && !p9412_read8(r, P9412_MODE_REG, &mode)) {
		p9412_send_ept(r, reason);
		/* no more load modulation; fails when the power is gone already */
		regmap_write(r->regmap, P9412_CMFET_REG, P9412_CMFET_ALL_OFF);
		regmap_write(r->regmap, P9412_HIVOUT_CMFET_REG, P9412_CMFET_ALL_OFF);
	}
	r->ops->power(r, false);
}

static int p9412_write_fod(struct p9412 *r, const u8 *fod)
{
	u8 back[P9412_FOD_LEN];
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = regmap_bulk_write(r->regmap, P9412_FOD_REG, fod, P9412_FOD_LEN);
		if (!ret)
			ret = regmap_bulk_read(r->regmap, P9412_FOD_REG, back, P9412_FOD_LEN);
		if (!ret && !memcmp(fod, back, P9412_FOD_LEN))
			return 0;
		r->ops->sleep(r, P9412_SETTLE_MS);
	}
	return ret ?: -EIO;
}

/* p9221_set_online(): the chip has just started */
static int p9412_setup(struct p9412 *r)
{
	u16 id;
	int ret;

	ret = p9412_read16(r, P9412_CHIP_ID_REG, &id);
	if (ret)
		return ret;
	if (id != P9412_CHIP_ID) {
		dev_warn_once(r->dev, "unknown chip %#x, not touched\n", id);
		return -ENODEV;
	}

	/*
	 * As Android: clear everything first. A VRECTON left over from the start
	 * would look like a new session, over and over again. As there, go on if
	 * clearing fails; the faults are also read from the status.
	 */
	if (!p9412_write16(r, P9412_INT_CLEAR_REG, P9412_INT_ALL))
		p9412_command(r, P9412_COM_CLRINT);
	ret = p9412_write16(r, P9412_INT_ENABLE_REG, P9412_INT_USED);
	if (ret || r->watch)
		return ret;

	if (r->q_factor) {
		ret = regmap_write(r->regmap, P9412_Q_FACTOR_REG, r->q_factor);
		if (ret)
			return ret;
	}
	return p9412_write_fod(r, r->fod_bpp);
}

static int p9412_measure(struct p9412 *r)
{
	u16 vout, vrect, iout, temp;
	int ret;

	ret = p9412_read16(r, P9412_VOUT_REG, &vout) ?:
	      p9412_read16(r, P9412_VRECT_REG, &vrect) ?:
	      p9412_read16(r, P9412_IOUT_REG, &iout) ?:
	      p9412_read16(r, P9412_DIE_TEMP_REG, &temp);
	if (ret)
		return ret;

	r->vout_mv = vout;
	r->vrect_mv = vrect;
	r->iout_ma = iout;
	r->die_temp = (s16)temp;
	return 0;
}

/* The output is on: what does the pad offer? */
static int p9412_connect(struct p9412 *r, u8 mode)
{
	struct p9412_link *l = &r->link;
	u16 vout_set;
	int ret;

	*l = (struct p9412_link) { .mode = mode };
	r->soc_sent = -1;

	ret = p9412_read16(r, P9412_VOUT_SET_REG, &vout_set) ?:
	      p9412_read16(r, P9412_MFG_CODE_REG, &l->mfg) ?:
	      p9412_measure(r);
	if (!ret && mode == P9412_MODE_EPP)
		ret = p9412_read8(r, P9412_NEG_POWER_REG, &l->neg_power);
	if (ret)
		return ret;

	r->vout_set_mv = vout_set * 10;
	if (r->watch)
		return 0;

	if (mode == P9412_MODE_EPP) {
		ret = regmap_write(r->regmap, P9412_MOT_REG, P9412_MOT_40PCT);
		if (ret)
			return ret;
	}
	ret = regmap_write(r->regmap, P9412_ILIM_REG, P9412_RX_ILIM_MA / 100 - 1);
	if (ret)
		return ret;
	return p9412_write_fod(r, mode == P9412_MODE_EPP && r->vout_set_mv > P9412_FOD_EPP_MV ?
				  r->fod_epp : r->fod_bpp);
}

static void p9412_send_csp(struct p9412 *r)
{
	const int soc = min(r->soc, 100);
	u8 cal;

	if (r->watch || soc < 0 || soc == r->soc_sent)
		return;
	/* not while an EPP pad is still being calibrated */
	if (p9412_read8(r, P9412_EPP_CAL_REG, &cal) || (cal & P9412_EPP_CAL_BUSY))
		return;
	if (!regmap_write(r->regmap, P9412_CSP_REG, soc) &&
	    !p9412_command(r, P9412_COM_SENDCSP))
		r->soc_sent = soc;
}

/* p9221_over_handle(): less current; if it does not help, end the transfer */
static bool p9412_overcurrent(struct p9412 *r)
{
	bool high = false;
	u16 status, iout;
	int i;

	if (r->icl_ua > P9412_OCP_MIN_UA) {
		r->link.ocp_ua = r->icl_ua - P9412_OCP_STEP_UA;
		r->icl_ua = r->link.ocp_ua;
		r->ops->changed(r);
	}
	for (i = 0; i < 3; i++) {
		if (p9412_write16(r, P9412_INT_CLEAR_REG, P9412_INT_OVC) ||
		    p9412_command(r, P9412_COM_CLRINT))
			return false;
		r->ops->sleep(r, 50);
		if (p9412_read16(r, P9412_IOUT_REG, &iout) ||
		    p9412_read16(r, P9412_STATUS_REG, &status))
			return false;
		if (!(status & P9412_INT_OVC))
			return false;
		high |= iout > P9412_OCP_MA;
	}
	return high;
}

/* A phone that charges us says so in a proprietary packet */
static void p9412_packet(struct p9412 *r)
{
	u8 b[5];

	if (!regmap_bulk_read(r->regmap, P9412_PP_RECV_REG, b, sizeof(b)) &&
	    b[0] == 0x4f && (b[4] & 0x7) == BIT(2))
		r->link.phone = true;
}

/* a few quick attempts, then slowly: the chip answers, but something is wrong */
static unsigned int p9412_retry(struct p9412 *r)
{
	if (r->tries < P9412_TRIES)
		return r->tries++, P9412_MISS_MS;
	dev_warn_ratelimited(r->dev, "setting up the receiver failed, no charging\n");
	return P9412_POLL_MS;
}

static unsigned int p9412_online(struct p9412 *r, u16 events, u64 now)
{
	struct p9412_link *l = &r->link;
	int icl;

	if (events & P9412_INT_OVT) {
		dev_warn(r->dev, "receiver too hot, transfer ended\n");
		p9412_off(r, P9412_EPT_OVERTEMP, P9412_HOLD_MS);
		return P9412_HOLD_MS;
	}
	if ((events & P9412_INT_OVC) && p9412_overcurrent(r)) {
		dev_warn(r->dev, "overcurrent, transfer ended\n");
		p9412_off(r, P9412_EPT_OVERCURRENT, P9412_HOLD_MS);
		return P9412_HOLD_MS;
	}

	/* the temperature is checked below: never go on without it for long */
	if (p9412_measure(r)) {
		if (r->tries++ < P9412_TRIES)
			return P9412_MISS_MS;
		dev_warn(r->dev, "no measurements from the receiver, transfer ended\n");
		p9412_off(r, P9412_EPT_UNKNOWN, P9412_HOLD_MS);
		return P9412_HOLD_MS;
	}
	r->tries = 0;
	if (max(r->vout_mv, r->vout_set_mv) > P9412_VOUT_MAX_MV) {
		dev_warn(r->dev, "output at %d mV (set %d mV), transfer ended\n",
			 r->vout_mv, r->vout_set_mv);
		p9412_off(r, P9412_EPT_OVERVOLTAGE, P9412_HOLD_MS);
		return P9412_HOLD_MS;
	}

	if (r->die_temp >= P9412_DIE_MAX) {
		dev_warn(r->dev, "receiver at %d degrees, transfer ended\n", r->die_temp);
		p9412_off(r, P9412_EPT_OVERTEMP, P9412_HOLD_MS);
		return P9412_HOLD_MS;
	}

	l->level = p9412_level(r);
	if (l->level >= P9412_LEVELS) {
		if (r->batt_level >= P9412_LEVELS)
			dev_info(r->dev, "battery at %d.%d degrees, wireless charging pauses\n",
				 r->batt_temp / 10, abs(r->batt_temp % 10));
		else
			dev_info(r->dev, "receiver switched off with min_level\n");
		p9412_off(r, P9412_EPT_UNKNOWN, P9412_HOLD_MS);
		return P9412_HOLD_MS;
	}

	if (events & P9412_INT_PPRCVD)
		p9412_packet(r);
	p9412_send_csp(r);

	l->online_ms = now - r->since;
	l->soft_ua = l->mode == P9412_MODE_BPP && r->soc > P9412_SOFT_SOC ?
		     p9412_soft_limit(l->soft_ua, r->iout_ma * 1000) : 0;
	icl = p9412_icl(l, r->limit_ua);
	if (icl != r->icl_ua) {
		r->icl_ua = icl;
		r->ops->changed(r);
	}
	return P9412_POLL_MS;
}

/* One step; returns the time until the next one, 0 = wait for an event */
static unsigned int p9412_step(struct p9412 *r)
{
	const u64 now = r->ops->now_ms(r);
	u16 events = r->events;
	u16 status;
	u8 mode;
	int ret;

	/* a packet of the pad counts as soon as we are online */
	r->events = r->state < P9412_ONLINE ? events & P9412_INT_PPRCVD : 0;
	if (r->state <= P9412_FIELD) {
		r->watch = READ_ONCE(monitor);
	} else if (READ_ONCE(monitor) && !r->watch) {
		/* the switch has to work while charging, too */
		p9412_off(r, P9412_EPT_UNKNOWN, 0);
		return P9412_BOOT_MS;
	}

	if (!r->allowed || r->ops->otg(r)) {
		p9412_off(r, P9412_EPT_RESTART, 0);
		return 0;
	}

	if (r->state == P9412_OFF) {
		if (now < r->hold)
			return r->hold - now;
		if (p9412_level(r) >= P9412_LEVELS) {
			r->hold = now + P9412_HOLD_MS;
			return P9412_HOLD_MS;
		}
		r->ops->power(r, true);
		p9412_offline(r, P9412_IDLE);
		return P9412_BOOT_MS;
	}

	/* no answer = no field */
	ret = p9412_read8(r, P9412_MODE_REG, &mode) ?:
	      p9412_read16(r, P9412_STATUS_REG, &status);
	if (ret || mode < P9412_MODE_BPP || mode > P9412_MODE_PROP) {
		if (r->state == P9412_IDLE)
			return 0;
		if (++r->misses < P9412_MISSES) {
			r->events |= events;
			return P9412_MISS_MS;
		}
		dev_info(r->dev, "pad gone\n");
		p9412_offline(r, P9412_IDLE);
		/* or only the bus was blocked: then no interrupt follows, look once more */
		return P9412_POLL_MS;
	}
	r->misses = 0;

	/* lifted and put down again without anybody noticing */
	if (r->state == P9412_IDLE || (r->state > P9412_FIELD && (events & P9412_INT_VRECTON))) {
		r->sessions++;
		p9412_offline(r, P9412_FIELD);
		return P9412_SETTLE_MS;
	}

	switch (r->state) {
	case P9412_FIELD:
		if (now - r->since < P9412_SETTLE_MS)
			return r->since + P9412_SETTLE_MS - now;
		if (p9412_setup(r))
			return p9412_retry(r);
		WRITE_ONCE(r->state, P9412_WAIT_VOUT);
		r->since = now;
		fallthrough;
	case P9412_WAIT_VOUT:
		if (!(status & P9412_INT_VOUT))
			return now - r->since < P9412_VOUT_WAIT_MS ? 250 : P9412_POLL_MS;
		WRITE_ONCE(r->state, P9412_SETTLE);
		r->since = now;
		return P9412_SETTLE_MS;
	case P9412_SETTLE:
		if (now - r->since < P9412_SETTLE_MS)
			return r->since + P9412_SETTLE_MS - now;
		break;
	default:
		break;
	}

	if (!(status & P9412_INT_VOUT)) {
		p9412_offline(r, P9412_WAIT_VOUT);
		return 250;
	}

	if (r->state == P9412_SETTLE) {
		if (p9412_connect(r, mode))
			return p9412_retry(r);
		WRITE_ONCE(r->state, P9412_ONLINE);
		r->events = 0;
		r->since = now;
		dev_info(r->dev, "pad: mode %u, maker %#x, %u.%u W negotiated, output %d mV%s\n",
			 mode, r->link.mfg, r->link.neg_power / 2, r->link.neg_power % 2 * 5,
			 r->vout_set_mv, r->watch ? ", only watching" : "");
	}
	/* faults that are still there count without an interrupt, too */
	events |= status & (P9412_INT_OVT | P9412_INT_OVC);
	return p9412_online(r, events, now);
}

static void p9412_work(struct work_struct *work)
{
	struct p9412 *r = container_of(work, struct p9412, work.work);
	unsigned int ms;

	guard(mutex)(&r->lock);
	ms = p9412_step(r);
	if (ms)
		mod_delayed_work(system_freezable_wq, &r->work, msecs_to_jiffies(ms));
}

static void p9412_kick(struct p9412 *r)
{
	mod_delayed_work(system_freezable_wq, &r->work, 0);
}

/* The line is level triggered: never return with it low without taking a break */
static irqreturn_t p9412_irq(int irq, void *data)
{
	struct p9412 *r = data;
	u16 val = 0;
	int ret;

	guard(mutex)(&r->lock);

	ret = p9412_read16(r, P9412_INT_REG, &val);
	if (ret || !val) {
		if (++r->irq_errors >= P9412_IRQ_ERRORS) {
			r->irq_errors = 0;
			disable_irq_nosync(irq);
			mod_delayed_work(system_freezable_wq, &r->irq_work,
					 msecs_to_jiffies(P9412_IRQ_PAUSE_MS));
		} else {
			msleep(25);
		}
		return IRQ_HANDLED;
	}
	r->irq_errors = 0;

	p9412_write16(r, P9412_INT_CLEAR_REG, val);
	p9412_command(r, P9412_COM_CLRINT);
	r->events |= val;
	if (val & (P9412_INT_VRECTON | P9412_INT_VOUT))
		pm_wakeup_event(r->dev, 3000);
	p9412_kick(r);

	return IRQ_HANDLED;
}

static void p9412_irq_work(struct work_struct *work)
{
	struct p9412 *r = container_of(work, struct p9412, irq_work.work);

	enable_irq(r->irq);
}

static const enum power_supply_property p9412_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_TEMP,
};

/* Without the lock: ending a transfer holds it for 1.5 s. The values are from the last step. */
static int p9412_get_property(struct power_supply *psy, enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct p9412 *r = power_supply_get_drvdata(psy);
	const enum p9412_state state = READ_ONCE(r->state);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = state == P9412_ONLINE && !r->watch;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = state > P9412_IDLE;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = READ_ONCE(r->icl_ua);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = READ_ONCE(r->iout_ma) * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = state == P9412_ONLINE ? READ_ONCE(r->vout_set_mv) * 1000 : 0;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = READ_ONCE(r->vout_mv) * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		if (state != P9412_ONLINE)
			return -ENODATA;
		val->intval = READ_ONCE(r->die_temp) * 10;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

/* Only the charger driver gets here: there is no property_is_writeable */
static int p9412_set_property(struct power_supply *psy, enum power_supply_property psp,
			      const union power_supply_propval *val)
{
	struct p9412 *r = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	if (READ_ONCE(r->allowed) == !!val->intval)
		return 0;

	guard(mutex)(&r->lock);
	WRITE_ONCE(r->allowed, !!val->intval);
	if (r->allowed)
		p9412_kick(r);
	else
		p9412_step(r);	/* off when this returns */
	return 0;
}

static const struct power_supply_desc p9412_psy_desc = {
	.name = P9412_PSY_NAME,
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = p9412_props,
	.num_properties = ARRAY_SIZE(p9412_props),
	.get_property = p9412_get_property,
	.set_property = p9412_set_property,
	.no_thermal = true,	/* there is only a temperature while a pad is there */
};

static u64 p9412_hw_now(struct p9412 *r)
{
	return ktime_to_ms(ktime_get_boottime());
}

static void p9412_hw_sleep(struct p9412 *r, unsigned int ms)
{
	msleep(ms);
}

static int p9412_hw_battery(struct p9412 *r, int *temp, int *soc)
{
	union power_supply_propval t, s;
	int ret;

	if (!r->fg) {
		struct power_supply *fg =
			power_supply_get_by_reference(dev_fwnode(r->dev), "google,fuel-gauge");

		if (IS_ERR_OR_NULL(fg))
			return fg ? PTR_ERR(fg) : -EPROBE_DEFER;
		r->fg = fg;
	}

	ret = power_supply_get_property(r->fg, POWER_SUPPLY_PROP_TEMP, &t) ?:
	      power_supply_get_property(r->fg, POWER_SUPPLY_PROP_CAPACITY, &s);
	if (ret)
		return ret;
	/* same plausibility check as the charger */
	if (t.intval < -400 || t.intval > 1000)
		return -ERANGE;
	*temp = t.intval;
	*soc = s.intval;
	return 0;
}

/* The phone outputs 5 V on USB-C */
static bool p9412_hw_otg(struct p9412 *r)
{
	return r->otg && regulator_is_enabled(r->otg) > 0;
}

static void p9412_hw_power(struct p9412 *r, bool on)
{
	int ret = gpiod_set_value_cansleep(r->vbus, on);

	/* the charger does not use the receiver then, but it stays on the pad */
	if (ret)
		dev_err(r->dev, "switching the receiver %s failed: %d\n", str_on_off(on), ret);
}

static void p9412_hw_changed(struct p9412 *r)
{
	power_supply_changed(r->psy);
}

static const struct p9412_ops p9412_hw_ops = {
	.now_ms = p9412_hw_now,
	.sleep = p9412_hw_sleep,
	.battery = p9412_hw_battery,
	.otg = p9412_hw_otg,
	.power = p9412_hw_power,
	.changed = p9412_hw_changed,
};

/* Called with the lock of the regulator: only start the work */
static int p9412_otg_event(struct notifier_block *nb, unsigned long event, void *data)
{
	if (event & (REGULATOR_EVENT_ENABLE | REGULATOR_EVENT_DISABLE))
		p9412_kick(container_of(nb, struct p9412, otg_nb));
	return NOTIFY_OK;
}

static int p9412_state_show(struct seq_file *s, void *unused)
{
	struct p9412 *r = s->private;
	const struct p9412_link *l = &r->link;

	guard(mutex)(&r->lock);

	seq_printf(s, "state: %s%s%s\n", p9412_state_name[r->state],
		   r->allowed ? "" : ", not allowed (USB)", r->watch ? ", only watching" : "");
	seq_printf(s, "pad: mode %u, maker %#x, %u.%u W%s\n", l->mode, l->mfg,
		   l->neg_power / 2, l->neg_power % 2 * 5, l->phone ? ", a phone" : "");
	seq_printf(s, "output: %d mV (set %d mV), rectifier %d mV, %d mA, chip %d degrees\n",
		   r->vout_mv, r->vout_set_mv, r->vrect_mv, r->iout_ma, r->die_temp);
	seq_printf(s, "limit: %d mA, thermal step %d, overcurrent %d mA, soft %d mA\n",
		   r->icl_ua / 1000, l->level, l->ocp_ua / 1000, l->soft_ua / 1000);
	seq_printf(s, "battery: %d (0.1 degrees), %d %%\n", r->batt_temp, r->soc);
	seq_printf(s, "sessions: %u, transfers ended by us: %u, last reason %#x\n",
		   r->sessions, r->epts, r->ept);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(p9412_state);

static const struct regmap_config p9412_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x1fff,
};

static int p9412_parse(struct p9412 *r)
{
	struct device *dev = r->dev;
	u32 q = 0;
	int ret;

	ret = device_property_read_u8_array(dev, "google,fod-bpp", r->fod_bpp, P9412_FOD_LEN) ?:
	      device_property_read_u8_array(dev, "google,fod-epp", r->fod_epp, P9412_FOD_LEN) ?:
	      device_property_read_u32_array(dev, "google,thermal-limits-microamp", r->limit_ua,
					     P9412_LEVELS);
	if (ret)
		return ret;

	device_property_read_u32(dev, "google,q-factor", &q);
	r->q_factor = q;
	return 0;
}

/* Runs before the interrupt is released: afterwards nothing may enable it again */
static void p9412_irq_stop(void *data)
{
	struct p9412 *r = data;

	disable_irq(r->irq);
	disable_delayed_work_sync(&r->irq_work);
}

/*
 * The interrupt and the regulator events are gone already, but the charger can
 * still allow us to go on until the power supply is gone, too. So the work must
 * not only be cancelled.
 */
static void p9412_cleanup(void *data)
{
	struct p9412 *r = data;

	debugfs_remove_recursive(r->debugfs);
	scoped_guard(mutex, &r->lock) {
		WRITE_ONCE(r->allowed, false);
		p9412_step(r);
	}
	disable_delayed_work_sync(&r->work);
	/* the charger reads us once more because of that; let it finish */
	msleep(P9412_SETTLE_MS);
	if (r->fg)
		power_supply_put(r->fg);
}

static int p9412_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = { };
	struct device *dev = &client->dev;
	struct gpio_desc *gpio;
	struct p9412 *r;
	int ret;

	r = devm_kzalloc(dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	r->dev = dev;
	r->irq = client->irq;
	r->ops = &p9412_hw_ops;
	r->state = P9412_IDLE;
	r->allowed = true;
	r->watch = true;
	i2c_set_clientdata(client, r);
	INIT_DELAYED_WORK(&r->work, p9412_work);
	INIT_DELAYED_WORK(&r->irq_work, p9412_irq_work);
	ret = devm_mutex_init(dev, &r->lock);
	if (ret)
		return ret;

	ret = p9412_parse(r);
	if (ret)
		return dev_err_probe(dev, ret, "device tree incomplete\n");

	r->regmap = devm_regmap_init_i2c(client, &p9412_regmap_config);
	if (IS_ERR(r->regmap))
		return PTR_ERR(r->regmap);

	r->otg = devm_regulator_get_optional(dev, "usb-otg");
	if (IS_ERR(r->otg)) {
		if (PTR_ERR(r->otg) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(r->otg), "usb-otg-supply\n");
		r->otg = NULL;
	}

	/* same levels as Android's probe: output switch off, chip on, its supply path on */
	gpio = devm_gpiod_get(dev, "dc-switch", GPIOD_OUT_LOW);
	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio), "dc-switch-gpios\n");
	gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio), "enable-gpios\n");
	r->vbus = devm_gpiod_get(dev, "vbus", GPIOD_OUT_HIGH);
	if (IS_ERR(r->vbus))
		return dev_err_probe(dev, PTR_ERR(r->vbus), "vbus-gpios\n");

	cfg.drv_data = r;
	cfg.fwnode = dev_fwnode(dev);
	r->psy = devm_power_supply_register(dev, &p9412_psy_desc, &cfg);
	if (IS_ERR(r->psy))
		return dev_err_probe(dev, PTR_ERR(r->psy), "power supply\n");

	r->debugfs = debugfs_create_dir("p9412", NULL);
	debugfs_create_file("state", 0400, r->debugfs, r, &p9412_state_fops);
	ret = devm_add_action_or_reset(dev, p9412_cleanup, r);
	if (ret)
		return ret;

	if (r->otg) {
		r->otg_nb.notifier_call = p9412_otg_event;
		ret = devm_regulator_register_notifier(r->otg, &r->otg_nb);
		if (ret)
			return dev_err_probe(dev, ret, "usb-otg events\n");
	}

	ret = devm_request_threaded_irq(dev, client->irq, NULL, p9412_irq, IRQF_ONESHOT,
					"p9412", r);
	if (ret)
		return dev_err_probe(dev, ret, "interrupt\n");
	ret = devm_add_action_or_reset(dev, p9412_irq_stop, r);
	if (ret)
		return ret;

	/* the phone may be on a pad already */
	p9412_kick(r);
	return 0;
}

/* As Android: do not leave the receiver running without anybody watching it */
static void p9412_shutdown(struct i2c_client *client)
{
	struct p9412 *r = i2c_get_clientdata(client);

	p9412_irq_stop(r);
	disable_delayed_work_sync(&r->work);
	guard(mutex)(&r->lock);
	if (r->state == P9412_ONLINE && !r->watch)
		r->ops->power(r, false);
}

/* The pad may have been removed during sleep: the chip cannot report that */
static int p9412_resume(struct device *dev)
{
	struct p9412 *r = dev_get_drvdata(dev);

	if (READ_ONCE(r->state) != P9412_IDLE)
		p9412_kick(r);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(p9412_pm, NULL, p9412_resume);

static const struct of_device_id p9412_of_match[] = {
	{ .compatible = "google,gs101-p9412" },
	{ }
};
MODULE_DEVICE_TABLE(of, p9412_of_match);

static struct i2c_driver p9412_driver = {
	.driver = {
		.name = "p9412-charger",
		.of_match_table = p9412_of_match,
		.pm = pm_sleep_ptr(&p9412_pm),
	},
	.probe = p9412_probe,
	.shutdown = p9412_shutdown,
};
module_i2c_driver(p9412_driver);

MODULE_DESCRIPTION("Qi receiver Renesas P9412 (Pixel 6)");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_CHARGER_P9412_KUNIT_TEST)
#include "p9412_charger_test.c"
#endif

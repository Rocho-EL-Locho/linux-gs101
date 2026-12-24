// SPDX-License-Identifier: GPL-2.0-only
/*
 * Input selection of the MAX77759: USB (CHGIN) or wireless (WCIN).
 *
 * Follows max77759_set_insel() and max77759_wcin_set_ilim_max_ua() of
 * max77759_charger.c in kernel/google-modules/bms, branch
 * android-gs-raviole-6.1-android16, GPL-2.0, Copyright 2020 Google LLC.
 * Local (Pixel 6), not for upstream.
 *
 * Only one input is ever enabled while the chip charges. USB always wins, and
 * then the wireless receiver has to be off as well (Android b/182973431).
 *
 * Deviations from Android, all to the careful side:
 *  - No wireless charging while the phone outputs 5 V. Android allows it by
 *    raising the receiver's output to 5.2 V; we never tested that.
 *  - WCIN_DTLS = 2 (above the overvoltage threshold) does not count as valid.
 */

#include <linux/bitfield.h>
#include <linux/kernel.h>
#include <linux/mfd/max77759.h>
#include <linux/minmax.h>
#include <linux/regmap.h>

#include "max77759_input.h"

#define WCIN_ILIM_MIN_UA	125000
#define WCIN_ILIM_STEP_UA	31250
#define WCIN_ILIM_MIN_SEL	0x3

/* Android's soft start of the wireless input, dcicl_work in p9221_charger.c */
#define RAMP_START_UA		125000
#define RAMP_STEP_UA		100000

#define INSEL_USB		MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL
#define INSEL_WIRELESS		MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL

void max77759_input_choose(const struct max77759_input_state *st, struct max77759_input *in)
{
	*in = (struct max77759_input) { .insel = INSEL_USB };

	if (st->otg)
		return;

	/* voltage without a supply that tcpm knows: still no wireless charging */
	if (st->usb_ua > 0 || st->chgin_valid) {
		if (st->usb_ua > 0) {
			in->source = MAX77759_SOURCE_USB;
			in->ua = st->usb_ua;
		}
		return;
	}

	if (!st->wlc_present)
		return;

	in->wlc_allowed = true;
	if (st->wlc_online && st->wlc_ua > 0 && st->wcin_valid) {
		in->source = MAX77759_SOURCE_WIRELESS;
		in->ua = st->wlc_ua;
		in->insel = INSEL_WIRELESS;
	} else {
		/* nothing connected: wait on both, the chip is in mode 0 */
		in->insel = INSEL_USB | INSEL_WIRELESS;
	}
}

/*
 * Next wireless limit, one step every MAX77759_RAMP_MS: the pad has to follow
 * the load. Downwards at once. now_ua = 0: start.
 */
int max77759_input_ramp(int now_ua, int target_ua)
{
	return min(target_ua, now_ua ? now_ua + RAMP_STEP_UA : RAMP_START_UA);
}

/* The register is write protected. The caller makes sure that the chip is in mode 0. */
int max77759_input_select(struct regmap *regmap, u8 insel)
{
	int ret, ret2;

	ret = regmap_set_bits(regmap, MAX77759_CHGR_REG_CHG_CNFG_06,
			      MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, MAX77759_CHGR_REG_CHG_CNFG_12,
				 INSEL_USB | INSEL_WIRELESS |
				 MAX77759_CHGR_REG_CHG_CNFG_12_WCIN_REG,
				 insel);

	ret2 = regmap_clear_bits(regmap, MAX77759_CHGR_REG_CHG_CNFG_06,
				 MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT);

	return ret ?: ret2;
}

/* 0 = no current; the lowest step is 125 mA, everything else is rounded down */
int max77759_wcin_set_ilim(struct regmap *regmap, int ua)
{
	u32 sel;

	if (ua < 0)
		return -EINVAL;

	if (!ua)
		sel = 0;
	else if (ua <= WCIN_ILIM_MIN_UA)
		sel = 1;
	else
		sel = min(WCIN_ILIM_MIN_SEL + (ua - WCIN_ILIM_MIN_UA) / WCIN_ILIM_STEP_UA,
			  FIELD_MAX(MAX77759_CHGR_REG_CHG_CNFG_10_WCIN_ILIM));

	return regmap_update_bits(regmap, MAX77759_CHGR_REG_CHG_CNFG_10,
				  MAX77759_CHGR_REG_CHG_CNFG_10_WCIN_ILIM,
				  FIELD_PREP(MAX77759_CHGR_REG_CHG_CNFG_10_WCIN_ILIM, sel));
}

int max77759_wcin_get_ilim(struct regmap *regmap)
{
	u32 val;
	int ret;

	ret = regmap_read(regmap, MAX77759_CHGR_REG_CHG_CNFG_10, &val);
	if (ret)
		return ret;

	val = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_10_WCIN_ILIM, val);
	if (!val)
		return 0;
	if (val <= WCIN_ILIM_MIN_SEL)
		return WCIN_ILIM_MIN_UA;
	return WCIN_ILIM_MIN_UA + (val - WCIN_ILIM_MIN_SEL) * WCIN_ILIM_STEP_UA;
}

/* same coding as CHGIN_DTLS: enum max77759_chgr_chgin_dtls_status */
int max77759_wcin_details(struct regmap *regmap)
{
	u32 val;
	int ret;

	ret = regmap_read(regmap, MAX77759_CHGR_REG_CHG_DETAILS_00, &val);
	if (ret)
		return ret;

	return FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_WCIN_DTLS, val);
}

#if IS_ENABLED(CONFIG_CHARGER_MAX77759_KUNIT_TEST)
#include "max77759_input_test.c"
#endif

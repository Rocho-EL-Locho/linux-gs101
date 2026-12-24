/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Input selection of the MAX77759: USB (CHGIN) or wireless (WCIN), following
 * Google's max77759_charger.c. Decision and register access only, so that it
 * can be tested without the chip.
 */
#ifndef MAX77759_INPUT_H
#define MAX77759_INPUT_H

#include <linux/types.h>

struct regmap;

#define MAX77759_RAMP_MS	100

enum max77759_source {
	MAX77759_SOURCE_NONE,
	MAX77759_SOURCE_USB,
	MAX77759_SOURCE_WIRELESS,
};

struct max77759_input_state {
	bool otg;		/* the chip outputs 5 V on CHGIN */
	bool chgin_valid;	/* voltage on CHGIN */
	int usb_ua;		/* USB limit, 0 = no supply */
	bool wlc_present;	/* receiver driver is there */
	bool wlc_online;	/* receiver delivers and has allowed a current */
	int wlc_ua;		/* limit of the receiver */
	bool wcin_valid;	/* voltage on WCIN */
};

struct max77759_input {
	enum max77759_source source;
	int ua;
	bool wlc_allowed;	/* receiver may stay on */
	u8 insel;		/* WCINSEL/CHGINSEL of CHG_CNFG_12 */
};

void max77759_input_choose(const struct max77759_input_state *st, struct max77759_input *in);
int max77759_input_ramp(int now_ua, int target_ua);
int max77759_input_select(struct regmap *regmap, u8 insel);
int max77759_wcin_set_ilim(struct regmap *regmap, int ua);
int max77759_wcin_get_ilim(struct regmap *regmap);
int max77759_wcin_details(struct regmap *regmap);

#endif

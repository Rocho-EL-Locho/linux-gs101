/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Multi-step charging as on Android (Pixel 6, local): Google's google_battery.c
 * (msc_logic, msc_logic_irdrop) and google_bms.c from kernel/google-modules/bms,
 * branch android-gs-raviole-6.1-android16. Pure calculation without hardware.
 */
#ifndef MAX77759_MSC_H
#define MAX77759_MSC_H

#include <linux/types.h>

#define MSC_TEMP_MAX	10
#define MSC_VOLT_MAX	5
#define MSC_AAFV_MAX	16

struct device;

/* Charge table from the device tree (names and values as in Android's google,battery) */
struct max77759_msc_profil {
	int temp_n, volt_n, aafv_n;
	u32 temp[MSC_TEMP_MAX];				/* Zehntelgrad */
	u32 volt[MSC_VOLT_MAX];				/* µV */
	u32 cc[MSC_TEMP_MAX - 1][MSC_VOLT_MAX];		/* µA */
	u32 aafv_zyklen[MSC_AAFV_MAX];
	u32 aafv_mv[MSC_AAFV_MAX];
	int fv_schritt;			/* µV */
	int fv_spielraum_dpct;		/* Zehntelprozent */
	int cv_naehe;			/* µV */
	int cv_ueber;			/* µV */
	int cv_entprellen;
	int cv_ov_zahl;
	int cv_wechsel_zahl;
};

enum max77759_msc_zustand {
	MSC_NONE,
	MSC_SEED,
	MSC_DSG,
	MSC_LAST,
	MSC_VSWITCH,
	MSC_VOVER,
	MSC_PULLBACK,
	MSC_FAST,
	MSC_TYPE,
	MSC_DLY,
	MSC_STEADY,
	MSC_TIERCNTING,
	MSC_RAISE,
	MSC_WAIT,
	MSC_RSTC,
	MSC_NEXT,
	MSC_NYET,
	MSC_DONE,
	MSC_JEITA,
};

/* Charge type of the chip, grouped like Android's max77759_get_charge_type() */
enum max77759_msc_art {
	MSC_ART_KEINE,			/* aus, fertig, Fehler */
	MSC_ART_VORLADEN,
	MSC_ART_SCHNELL,		/* Konstantstrom */
	MSC_ART_AUSLAUF,		/* Konstantspannung, Top-off */
};

struct max77759_msc {
	struct max77759_msc_profil p;
	/* Zustand eines Ladevorgangs; -1 = noch keiner */
	int temp_idx, vbatt_idx, fv_uv;
	int cv_zahl, ov_zahl, wechsel_zahl;
	int aafv_uv;			/* deduction from the last step */
	enum max77759_msc_zustand zustand;
	/* Ergebnis */
	int cc_ua;			/* 0 = do not charge */
	int warte_ms;			/* next step */
	bool letzte;			/* last step: "full" is possible here */
};

int max77759_msc_profil_lesen(struct device *dev, struct max77759_msc_profil *p);
int max77759_msc_aafv(const struct max77759_msc_profil *p, int zyklen);
void max77759_msc_neu(struct max77759_msc *m, int aafv_uv);
void max77759_msc_schritt(struct max77759_msc *m, int temp, int vbatt_uv,
			  int ibatt_ua, enum max77759_msc_art art);
const char *max77759_msc_name(enum max77759_msc_zustand z);

#endif

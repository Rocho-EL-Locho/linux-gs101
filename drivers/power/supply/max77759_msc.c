// SPDX-License-Identifier: GPL-2.0-only
/*
 * Multi-step charging as on Android (Pixel 6, local).
 *
 * Reimplementation of Google's msc_logic()/msc_logic_irdrop() (google_battery.c)
 * and the table functions from google_bms.c, kernel/google-modules/bms, branch
 * android-gs-raviole-6.1-android16, GPL-2.0, Copyright 2018-2022 Google LLC.
 *
 * The battery is charged in voltage steps (Pixel 6: 4.20/4.30/4.45 V). Per step
 * and battery temperature a maximum current applies. If the current at the end
 * of a step drops below that of the next step, charging continues there. So
 * that the battery gets full current up to the step voltage despite the voltage
 * drop, the regulator raises the chip voltage in 10 mV steps up to 2.5 % above
 * it, never in the last step.
 *
 * Omitted: direct charging (PPS, pca9468), adaptive overnight charging, statistics.
 */

#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/property.h>
#include <linux/string.h>

#include "max77759_msc.h"

#define MSC_WARTE_MS		30000	/* MSC_DEFAULT_UPDATE_INTERVAL */
#define MSC_WARTE_CV_MS		2000	/* GBMS_DEFAULT_CV_UPDATE_INTERVAL */

static const char * const msc_namen[] = {
	[MSC_NONE] = "NONE", [MSC_SEED] = "SEED", [MSC_DSG] = "DSG",
	[MSC_LAST] = "LAST", [MSC_VSWITCH] = "VSWITCH", [MSC_VOVER] = "VOVER",
	[MSC_PULLBACK] = "PULLBACK", [MSC_FAST] = "FAST", [MSC_TYPE] = "TYPE",
	[MSC_DLY] = "DLY", [MSC_STEADY] = "STEADY",
	[MSC_TIERCNTING] = "TIERCNTING", [MSC_RAISE] = "RAISE",
	[MSC_WAIT] = "WAIT", [MSC_RSTC] = "RSTC", [MSC_NEXT] = "NEXT",
	[MSC_NYET] = "NYET", [MSC_DONE] = "DONE", [MSC_JEITA] = "JEITA",
};

const char *max77759_msc_name(enum max77759_msc_zustand z)
{
	return z < ARRAY_SIZE(msc_namen) ? msc_namen[z] : "?";
}

static int msc_liste(struct device *dev, const char *name, u32 *ziel, int max)
{
	int n = device_property_count_u32(dev, name);

	if (n <= 0)
		return n ? n : -EINVAL;
	if (n > max)
		return -E2BIG;
	return device_property_read_u32_array(dev, name, ziel, n) ?: n;
}

int max77759_msc_profil_lesen(struct device *dev, struct max77759_msc_profil *p)
{
	u32 cc[(MSC_TEMP_MAX - 1) * MSC_VOLT_MAX], kapazitaet;
	int i, j, n;

	memset(p, 0, sizeof(*p));

	p->temp_n = msc_liste(dev, "google,chg-temp-limits", p->temp, MSC_TEMP_MAX);
	if (p->temp_n < 2)
		return p->temp_n < 0 ? p->temp_n : -EINVAL;
	p->volt_n = msc_liste(dev, "google,chg-cv-limits", p->volt, MSC_VOLT_MAX);
	if (p->volt_n < 0)
		return p->volt_n;
	n = msc_liste(dev, "google,chg-cc-limits", cc, ARRAY_SIZE(cc));
	if (n != (p->temp_n - 1) * p->volt_n)
		return n < 0 ? n : -EINVAL;
	if (device_property_read_u32(dev, "google,chg-battery-capacity", &kapazitaet))
		return -EINVAL;

	p->fv_schritt = 10000;
	p->fv_spielraum_dpct = 1025;
	p->cv_naehe = 20000;
	p->cv_ueber = 25000;
	p->cv_entprellen = 3;
	p->cv_ov_zahl = 10;
	p->cv_wechsel_zahl = 3;
	device_property_read_u32(dev, "google,fv-uv-resolution", (u32 *)&p->fv_schritt);
	device_property_read_u32(dev, "google,fv-uv-margin-dpct", (u32 *)&p->fv_spielraum_dpct);
	device_property_read_u32(dev, "google,cv-range-accuracy", (u32 *)&p->cv_naehe);
	device_property_read_u32(dev, "google,cv-otv-margin", (u32 *)&p->cv_ueber);
	device_property_read_u32(dev, "google,cv-debounce-cnt", (u32 *)&p->cv_entprellen);
	device_property_read_u32(dev, "google,cv-tier-ov-cnt", (u32 *)&p->cv_ov_zahl);
	device_property_read_u32(dev, "google,cv-tier-switch-cnt", (u32 *)&p->cv_wechsel_zahl);
	if (p->fv_schritt <= 0)
		return -EINVAL;

	/* Percent of nominal capacity -> µA, rounded like gbms_init_chg_table() */
	for (i = 0; i < p->temp_n - 1; i++)
		for (j = 0; j < p->volt_n; j++)
			p->cc[i][j] = DIV_ROUND_CLOSEST(cc[i * p->volt_n + j] * kapazitaet * 10,
							p->fv_schritt) * p->fv_schritt;
	for (j = 0; j < p->volt_n; j++)
		p->volt[j] = p->volt[j] / p->fv_schritt * p->fv_schritt;

	/* Aging: deduction from the float voltage depending on charge cycles */
	n = msc_liste(dev, "google,aafv-ref-cycles", p->aafv_zyklen, MSC_AAFV_MAX);
	if (n > 0 && msc_liste(dev, "google,aafv-ref-offset", p->aafv_mv, MSC_AAFV_MAX) == n)
		p->aafv_n = n;

	return 0;
}

/* Abzug in µV, gbms_aafv_get_offset() */
int max77759_msc_aafv(const struct max77759_msc_profil *p, int zyklen)
{
	int i;

	if (!p->aafv_n || zyklen < 0)
		return 0;

	for (i = 0; i < p->aafv_n - 1; i++)
		if (zyklen < p->aafv_zyklen[i])
			break;

	return p->aafv_mv[i] * 1000;
}

/* neuer Ladevorgang, batt_reset_chg_drv_state() */
void max77759_msc_neu(struct max77759_msc *m, int aafv_uv)
{
	m->temp_idx = -1;
	m->vbatt_idx = -1;
	m->fv_uv = -1;
	m->cv_zahl = 0;
	m->ov_zahl = 0;
	m->wechsel_zahl = 0;
	m->aafv_uv = aafv_uv;
	m->zustand = MSC_NONE;
	m->cc_ua = 0;
	m->warte_ms = MSC_WARTE_MS;
	m->letzte = false;
}

static int msc_temp_idx(const struct max77759_msc_profil *p, int temp)
{
	int i = 0;

	while (i < p->temp_n - 2 && temp >= (int)p->temp[i + 1])
		i++;
	return i;
}

/* gbms_msc_voltage_idx_merge_tiers(): Stufen mit gleichem Strom zusammenfassen */
static int msc_volt_idx(const struct max77759_msc_profil *p, int vbatt, int ti)
{
	int vi = 0;

	while (vi < p->volt_n - 1 && vbatt > (int)p->volt[vi])
		vi++;
	if (vi != p->volt_n - 1 && (int)p->volt[vi] - vbatt < p->fv_schritt * 3)
		vi++;
	while (vi < p->volt_n - 2 && p->cc[ti][vi] == p->cc[ti][vi + 1])
		vi++;
	return vi;
}

/* last step in which current still flows at this temperature */
static int msc_letzte_idx(const struct max77759_msc_profil *p, int ti)
{
	int vi = p->volt_n - 1;

	while (vi > 0 && !p->cc[ti][vi])
		vi--;
	return vi;
}

static int msc_fv_runden(const struct max77759_msc_profil *p, int vstufe, int fv)
{
	fv = min(fv, vstufe / 1000 * p->fv_spielraum_dpct);
	fv += p->fv_schritt / 2;
	return fv - fv % p->fv_schritt;
}

/*
 * msc_logic_irdrop(). On the MAX77759 Android's vchrg is the battery voltage
 * from the gauge, truncated to mV: never larger than vbatt, so "FAST"
 * compensates nothing; it is only raised in the taper phase (RAISE).
 */
static enum max77759_msc_zustand msc_irdrop(struct max77759_msc *m, int vbatt, int ibatt,
					    int ti, enum max77759_msc_art art,
					    int *vi, int *fv)
{
	const struct max77759_msc_profil *p = &m->p;
	const int vstufe = p->volt[*vi];

	if (vbatt - vstufe > p->cv_ueber) {
		*fv = max(msc_fv_runden(p, vstufe, *fv - p->fv_schritt), vstufe);
		m->warte_ms = MSC_WARTE_CV_MS;
		m->ov_zahl = p->cv_ov_zahl;
		m->cv_zahl = 0;

		if (m->wechsel_zahl > 0) {
			*vi = m->vbatt_idx + 1;
			return MSC_VSWITCH;
		}
		if (-ibatt == (int)p->cc[ti][*vi]) {
			m->ov_zahl *= 2;
			return MSC_VOVER;
		}
		return MSC_PULLBACK;
	}

	switch (art) {
	case MSC_ART_SCHNELL:
		/* kein Stufenwechsel im Konstantstrom */
		if (!m->cv_zahl)
			m->cv_zahl = 1;
		return MSC_FAST;
	case MSC_ART_VORLADEN:
		if (!m->cv_zahl)
			m->cv_zahl = 1;
		return MSC_TYPE;
	case MSC_ART_KEINE:
		if (vbatt > vstufe - p->cv_naehe) {
			m->warte_ms = MSC_WARTE_CV_MS;
			m->cv_zahl = 0;
		} else {
			m->cv_zahl = 1;
		}
		return MSC_TYPE;
	case MSC_ART_AUSLAUF:
		break;
	}

	m->warte_ms = MSC_WARTE_CV_MS;
	if (m->ov_zahl) {
		m->ov_zahl--;
		return MSC_DLY;
	}
	if (vstufe - vbatt < p->cv_naehe)
		return MSC_STEADY;
	if (m->wechsel_zahl >= p->cv_wechsel_zahl - 1)
		return MSC_TIERCNTING;

	*fv = msc_fv_runden(p, vstufe, *fv + p->fv_schritt);
	m->cv_zahl = p->cv_entprellen;
	return MSC_RAISE;
}

/**
 * max77759_msc_schritt - ein Durchlauf von Androids msc_logic()
 * @m: Zustand, Ergebnis in @fv_uv, @cc_ua, @warte_ms, @letzte
 * @temp: Akkutemperatur in Zehntelgrad
 * @vbatt_uv: Akkuspannung
 * @ibatt_ua: Akkustrom mit Androids Vorzeichen (positiv = Entladen)
 * @art: Ladeart des Chips
 */
void max77759_msc_schritt(struct max77759_msc *m, int temp, int vbatt_uv,
			  int ibatt_ua, enum max77759_msc_art art)
{
	const struct max77759_msc_profil *p = &m->p;
	int vi = m->vbatt_idx, fv = m->fv_uv, ti;
	enum max77759_msc_zustand z;

	/* msc_logic_soft_jeita(): do not charge outside the table */
	if (temp < (int)p->temp[0] || temp >= (int)p->temp[p->temp_n - 1]) {
		max77759_msc_neu(m, m->aafv_uv);
		m->zustand = MSC_JEITA;
		return;
	}

	m->warte_ms = MSC_WARTE_MS;
	ti = msc_temp_idx(p, temp);

	if (ti != m->temp_idx || m->fv_uv == -1 || m->vbatt_idx == -1) {
		z = MSC_SEED;
		if (m->vbatt_idx == -1 || ti != m->temp_idx)
			vi = msc_volt_idx(p, vbatt_uv, ti);
		if (!m->wechsel_zahl)
			m->cv_zahl = p->cv_entprellen;
	} else if (m->zustand == MSC_DONE) {
		z = vbatt_uv < (int)p->volt[vi] - 200000 ? MSC_DSG : MSC_DONE;
	} else if (ibatt_ua > 0) {
		z = MSC_DSG;
		vi = msc_volt_idx(p, vbatt_uv, ti);
	} else if (m->vbatt_idx == msc_letzte_idx(p, ti)) {
		z = art == MSC_ART_SCHNELL ? MSC_FAST :
		    art == MSC_ART_AUSLAUF ? MSC_LAST : MSC_TYPE;
	} else {
		const int cc_naechste = p->cc[ti][vi + 1];

		z = msc_irdrop(m, vbatt_uv, ibatt_ua, ti, art, &vi, &fv);

		if (m->cv_zahl > 0) {
			m->cv_zahl--;
			if (-ibatt_ua > cc_naechste)
				m->wechsel_zahl = 0;
			z = MSC_WAIT;
		} else if (cc_naechste && -ibatt_ua > cc_naechste) {
			m->wechsel_zahl = 0;
			z = MSC_RSTC;
		} else if (m->wechsel_zahl >= p->cv_wechsel_zahl) {
			vi = m->vbatt_idx + 1;
			z = MSC_NEXT;
		} else {
			m->wechsel_zahl++;
			z = MSC_NYET;
		}
	}

	/* new voltage only on a new step or temperature */
	if (vi != m->vbatt_idx || ti != m->temp_idx) {
		vi = msc_volt_idx(p, vbatt_uv, ti);
		fv = p->volt[vi];
		m->wechsel_zahl = 0;
		m->ov_zahl = 0;
		/* aafv_update_float_voltage(): last step only, never below the one before */
		if (vi == p->volt_n - 1 && p->cc[ti][vi] && m->aafv_uv > 0) {
			const int alt = fv - m->aafv_uv;

			if (vi == 0 || alt > (int)p->volt[vi - 1])
				fv = alt;
		}
	}

	m->zustand = z;
	m->vbatt_idx = vi;
	m->temp_idx = ti;
	m->fv_uv = fv;
	m->cc_ua = p->cc[ti][vi];
	m->letzte = vi == msc_letzte_idx(p, ti);
}

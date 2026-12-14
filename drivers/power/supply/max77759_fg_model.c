// SPDX-License-Identifier: GPL-2.0
/*
 * MAX77759-Fuel-Gauge (Maxim "M5"): Akkumodell wie Android (lokal, Pixel 6).
 *
 * Vorlage: Googles max_m5.c, max1720x_battery.c und google_eeprom.c
 * (kernel/google-modules/bms). Plan: Pixel6-Repo,
 * docs/e/2026-12-14-akkumodell-portierungsplan.md.
 *
 * Schritt 2: Modelldaten aus dem Gerätebaum, Zellerkennung über das
 * Pack-EEPROM (BRID), gesicherte Lernwerte (GMSR) und Zyklenstand (CNHS)
 * lesen und prüfen, Vergleich mit dem Chip in debugfs.
 *
 * Schritt 3: Androids Ladeweg (max_m5_load_gauge_model samt
 * max1720x_model_load/-_work), ausgelöst nur von Hand über debugfs "laden",
 * und der Chip-Reset als Rückweg ("zuruecksetzen"). In den Messchip schreiben
 * nur diese beiden Wege; das EEPROM wird nie beschrieben.
 */

#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/ktime.h>
#include <linux/kstrtox.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "max77759_fg_model.h"

/* Register, Namen wie Androids max_m5_reg.h */
#define M5_STATUS		0x00
#define M5_STATUS_POR		BIT(1)
#define M5_TALRTTH		0x02	/* oberes Byte: Modellversion */
#define M5_REPCAP		0x05
#define M5_REPSOC		0x06
#define M5_VCELL		0x09
#define M5_CURRENT		0x0A
#define M5_CYCLES		0x17
#define M5_FULLCAPNOM		0x23
#define M5_FULLCAPREP		0x35
#define M5_TASKPERIOD		0x3C
#define M5_FSTAT		0x3D
#define M5_FSTAT_DNR		BIT(0)
#define M5_VFSOC0		0x48
#define M5_CONFIG2		0xBB
#define M5_CONFIG2_LDMDL	BIT(5)
#define M5_CV_MIXCAP		0xB6
#define M5_CV_HALFTIME		0xB7
#define M5_VFSOC		0xFF

#define M5_TASKPERIOD_175MS	0x1680
#define M5_TASKPERIOD_351MS	0x2D00

#define M5_MODELL_START		0x80
#define M5_MODELL_WOERTER	48
#define M5_MODELL_GESPERRT	0xFFFF	/* so liest sich der gesperrte Bereich */
#define M5_VERSION_UNGUELTIG	(-1)
#define M5_VERSION_EINSCHALT	0x7F	/* oberes Byte von TAlrtTh nach POR */

/*
 * Register 0x60 (max_m5.h): 0x0080 gibt die Zusatzkonfiguration frei, 0
 * sperrt sie, 0x000F ist der Chip-Reset. Nur über diese Namen schreiben.
 */
#define M5_COMMAND			0x60
#define M5_COMMAND_EXTRA_FREI		0x0080
#define M5_COMMAND_EXTRA_GESPERRT	0x0000
#define M5_COMMAND_HARDWARE_RESET	0x000F

/* Kennlinie entsperren: 0x62 = 0x0059 und 0x63 = 0x00C4 in einer Übertragung */
#define M5_MLOCK		0x62
#define M5_MLOCK_FREI1		0x0059
#define M5_MLOCK_FREI2		0x00C4
#define M5_MLOCK_GESPERRT	0x0000

#define M5_CV_HALFTIME_WERT	0x0600

/* Wartezeiten und Wiederholungen wie Android */
#define M5_VERSUCHE		3	/* MAX_M5_RETRY_TIMES, Kennlinie, WRITE_VERIFY */
#define M5_WARTE_VERIFY_US	10000	/* WAIT_VERIFY */
#define M5_DNR_VERSUCHE		20
#define M5_DNR_ABSTAND_MS	50
#define M5_PARAM_WARTE_MS	500
#define M5_LDMDL_VERSUCHE	20
#define M5_LDMDL_ABSTAND_MS	50
#define M5_TPOR_MS		150	/* MAX17X0X_TPOR_MS */

/* Bedingungen für das Laden von Hand (Plan, Schritt 3) */
#define M5_LADEN_SOC_MIN	40
#define M5_LADEN_SOC_MAX	80
#define M5_LADEN_STROM_MAX_UA	50000
#define M5_CGAIN_RESET		0x0400
#define M5_CAP_MAX_RATIO	110
#define M5_CRC8_POLYNOM		0x07	/* x^8 + x^2 + x + 1 */

/* Pack-EEPROM, Zellen im Gerätebaum (google_eeprom.c: 0x17/1, 0x42/23, 0x5A/2) */
#define M5_GMSR_LAENGE		23
#define M5_CNHS_LEER		0xFFFF
#define M5_CNHS_UEBERLAUF	BIT(15)
#define M5_CNHS_UEBERLAUF_ZYKLEN 655

#define M5_EEPROM_VERSUCHE	60
#define M5_EEPROM_ABSTAND_MS	1000

/* Reihenfolge = "maxim,fg-params" = struct max_m5_custom_parameters */
enum m5_param {
	M5_P_IAVGEMPTY,
	M5_P_RELAXCFG,
	M5_P_LEARNCFG,
	M5_P_CONFIG,
	M5_P_CONFIG2,
	M5_P_FULLSOCTHR,
	M5_P_FULLCAPREP,
	M5_P_DESIGNCAP,
	M5_P_DPACC,
	M5_P_DQACC,
	M5_P_FULLCAPNOM,
	M5_P_VEMPTY,
	M5_P_QRTABLE00,
	M5_P_QRTABLE10,
	M5_P_QRTABLE20,
	M5_P_QRTABLE30,
	M5_P_RCOMP0,
	M5_P_TEMPCO,
	M5_P_ICHGTERM,
	M5_P_TGAIN,
	M5_P_TOFF,
	M5_P_TCURVE,
	M5_P_MISCCFG,
	M5_P_ATRATE,
	M5_P_CONVGCFG,
	M5_P_FILTERCFG,
	M5_P_TASKPERIOD,
	M5_P_CGAIN,		/* fehlt im DT, dann 0x0400 */
	M5_P_ANZAHL
};

struct m5_param_info {
	const char *name;
	u8 reg;
	bool kapazitaet;
};

static const struct m5_param_info m5_param_tab[M5_P_ANZAHL] = {
	[M5_P_IAVGEMPTY]  = { "IAvgEmpty",  0x36 },
	[M5_P_RELAXCFG]   = { "RelaxCfg",   0x2A },
	[M5_P_LEARNCFG]   = { "LearnCfg",   0x28 },
	[M5_P_CONFIG]     = { "Config",     0x1D },
	[M5_P_CONFIG2]    = { "Config2",    0xBB },
	[M5_P_FULLSOCTHR] = { "FullSOCThr", 0x13 },
	[M5_P_FULLCAPREP] = { "FullCapRep", 0x35, true },
	[M5_P_DESIGNCAP]  = { "DesignCap",  0x18, true },
	[M5_P_DPACC]      = { "dPacc",      0x46 },
	[M5_P_DQACC]      = { "dQacc",      0x45 },
	[M5_P_FULLCAPNOM] = { "FullCapNom", 0x23, true },
	[M5_P_VEMPTY]     = { "V_empty",    0x3A },
	[M5_P_QRTABLE00]  = { "QRTable00",  0x12 },
	[M5_P_QRTABLE10]  = { "QRTable10",  0x22 },
	[M5_P_QRTABLE20]  = { "QRTable20",  0x32 },
	[M5_P_QRTABLE30]  = { "QRTable30",  0x42 },
	[M5_P_RCOMP0]     = { "RCOMP0",     0x38 },
	[M5_P_TEMPCO]     = { "TempCo",     0x39 },
	[M5_P_ICHGTERM]   = { "IChgTerm",   0x1E },
	[M5_P_TGAIN]      = { "TGain",      0x2C },
	[M5_P_TOFF]       = { "TOff",       0x2D },
	[M5_P_TCURVE]     = { "Curve",      0xB9 },
	[M5_P_MISCCFG]    = { "MiscCfg",    0x2B },
	[M5_P_ATRATE]     = { "AtRate",     0x04 },
	[M5_P_CONVGCFG]   = { "ConvgCfg",   0x49 },
	[M5_P_FILTERCFG]  = { "FilterCfg",  0x29 },
	[M5_P_TASKPERIOD] = { "TaskPeriod", 0x3C },
	[M5_P_CGAIN]      = { "CGain",      0x2E },
};

/* Kindknoten von "maxim,config" */
struct m5_zelle {
	const char *name;
	u32 batt_id;
	int version;		/* 0..255 oder M5_VERSION_UNGUELTIG */
	bool modell_ok;
	bool params_ok;
	int n_params;		/* 27 oder 28 */
	u16 modell[M5_MODELL_WOERTER];
	u16 params[M5_P_ANZAHL];
};

/* struct model_state_save (max_m5.h), im EEPROM Little Endian */
struct m5_gmsr {
	u16 rcomp0;
	u16 tempco;
	u16 fullcaprep;
	u16 cycles;
	u16 fullcapnom;
	u16 qrtable00;
	u16 qrtable10;
	u16 qrtable20;
	u16 qrtable30;
	u16 cv_mixcap;
	u16 halftime;
	u8 crc;
};

enum m5_gmsr_urteil {
	M5_GMSR_GUELTIG,
	M5_GMSR_LEER,		/* alles 0xFF, Android -ENODATA */
	M5_GMSR_RCOMP0,
	M5_GMSR_TEMPCO,
	M5_GMSR_QRTABLE,
	M5_GMSR_FULLCAPREP,
	M5_GMSR_FULLCAPNOM,
	M5_GMSR_CRC,
};

enum m5_urteil {
	M5_URTEIL_KEIN_MODELL,	/* keine passende Zelle: Android lädt nie */
	M5_URTEIL_LADEN_POR,
	M5_URTEIL_LADEN_VERSION,	/* Chip-Reset (0x60 = 0x000F), dann laden */
	M5_URTEIL_IN_ORDNUNG,
};

enum m5_quelle {
	M5_QUELLE_KEINE,
	M5_QUELLE_EEPROM,
	M5_QUELLE_ERZWUNGEN,
};

struct m5_eeprom {
	int fehler;		/* 0 oder -errno des letzten Lesens */
	u32 brid_adr, gmsr_adr, cnhs_adr;
	u8 brid;
	u8 gmsr[M5_GMSR_LAENGE];
	u16 cnhs;
};

/* Stand des Chips vor und nach dem Laden bzw. Zurücksetzen */
struct m5_abzug {
	u16 params[M5_P_ANZAHL];
	u16 status, talrt, repsoc, vfsoc, repcap, cycles, cv_mixcap,
	    cv_halftime, vcell;
};

struct m5_ergebnis {
	bool versucht;
	bool ok;
	int fehler;
	const char *schritt;
	time64_t zeit;
	s64 boot_s;
	unsigned int dauer_ms;
	unsigned int anzahl;
};

struct max77759_fg_model {
	struct device *dev;
	struct regmap *map;
	unsigned int r_sns;
	int stufe;
	int batt_id_zwang;
	struct max77759_fg_model_wirt wirt;
	struct wakeup_source *ws;

	/* Laden (unter lock): Arbeitswerte wie m5_data->parameters */
	u16 params[M5_P_ANZAHL];
	bool zustand_gueltig;	/* Androids model_state_valid */
	bool gmsr_eingesetzt;
	int load_retry;
	const char *schritt;
	unsigned int ldmdl_ms;
	int por_fehler, zyklen_fehler;
	struct m5_abzug vor, nach;
	struct m5_ergebnis laden, reset;

	struct m5_zelle *zellen;
	int n_zellen;
	u32 range_pct;
	bool filtercfg_ok;
	u32 filtercfg_temp, filtercfg_hysterese;
	u16 filtercfg_standard, filtercfg_angepasst;

	struct mutex lock;	/* Erkennung und EEPROM-Stand */
	struct delayed_work work;
	int versuche;
	bool fertig;
	enum m5_quelle quelle;
	int batt_id;
	int zelle;		/* Index in zellen[] oder -1 */
	struct m5_eeprom eeprom;
};

DECLARE_CRC8_TABLE(m5_crc8_tab);

static void m5_ergebnis_zeigen(struct seq_file *s, const char *was,
			       const struct m5_ergebnis *e);

/* nur für Tests: Akkustand- und Laderbedingung von "laden" übergehen */
static bool laden_erzwingen;
module_param(laden_erzwingen, bool, 0600);
MODULE_PARM_DESC(laden_erzwingen,
		 "debugfs max77759-fg/laden: Bedingungen (40-80 %, Lader aus, noch nicht geladen) übergehen, nur für Tests");

/* ---- reine Rechnung (KUnit) ------------------------------------------- */

/* max_m5_crc: crc8 MSB zuerst, Polynom 0x07, Startwert 0xFF */
static u8 m5_crc8(const u8 *daten, size_t n)
{
	return crc8(m5_crc8_tab, daten, n, CRC8_INIT_VALUE);
}

static void m5_gmsr_dekodieren(const u8 *roh, struct m5_gmsr *g)
{
	g->rcomp0 = get_unaligned_le16(roh + 0);
	g->tempco = get_unaligned_le16(roh + 2);
	g->fullcaprep = get_unaligned_le16(roh + 4);
	g->cycles = get_unaligned_le16(roh + 6);
	g->fullcapnom = get_unaligned_le16(roh + 8);
	g->qrtable00 = get_unaligned_le16(roh + 10);
	g->qrtable10 = get_unaligned_le16(roh + 12);
	g->qrtable20 = get_unaligned_le16(roh + 14);
	g->qrtable30 = get_unaligned_le16(roh + 16);
	g->cv_mixcap = get_unaligned_le16(roh + 18);
	g->halftime = get_unaligned_le16(roh + 20);
	g->crc = roh[22];
}

/*
 * max_m5_check_state_data, danach die CRC wie max_m5_load_state_data
 * (Reihenfolge wie dort). designcap = DesignCap des gewählten Modells.
 */
static enum m5_gmsr_urteil m5_gmsr_pruefen(const u8 *roh, u16 designcap)
{
	int max_cap = designcap * M5_CAP_MAX_RATIO / 100;
	struct m5_gmsr g;

	if (!memchr_inv(roh, 0xff, M5_GMSR_LAENGE))
		return M5_GMSR_LEER;

	m5_gmsr_dekodieren(roh, &g);

	if (g.rcomp0 == 0xFF)
		return M5_GMSR_RCOMP0;
	if (g.tempco == 0xFFFF)
		return M5_GMSR_TEMPCO;
	if (g.qrtable00 == 0xffff && g.qrtable10 == 0xffff &&
	    g.qrtable20 == 0xffff && g.qrtable30 == 0xffff)
		return M5_GMSR_QRTABLE;
	if (g.fullcaprep > max_cap)
		return M5_GMSR_FULLCAPREP;
	if (g.fullcapnom > max_cap)
		return M5_GMSR_FULLCAPNOM;
	if (m5_crc8(roh, M5_GMSR_LAENGE - 1) != g.crc)
		return M5_GMSR_CRC;

	return M5_GMSR_GUELTIG;
}

static const char *m5_gmsr_urteil_text(enum m5_gmsr_urteil u)
{
	switch (u) {
	case M5_GMSR_GUELTIG:
		return "gültig";
	case M5_GMSR_LEER:
		return "leer (alles 0xFF)";
	case M5_GMSR_RCOMP0:
		return "verworfen: RCOMP0 = 0xFF";
	case M5_GMSR_TEMPCO:
		return "verworfen: TempCo = 0xFFFF";
	case M5_GMSR_QRTABLE:
		return "verworfen: alle QRTable 0xFFFF";
	case M5_GMSR_FULLCAPREP:
		return "verworfen: FullCapRep > 110 % DesignCap";
	case M5_GMSR_FULLCAPNOM:
		return "verworfen: FullCapNom > 110 % DesignCap";
	case M5_GMSR_CRC:
		return "verworfen: CRC falsch";
	}
	return "?";
}

/*
 * dQacc, das Android nach dem Einsetzen der Lernwerte rechnet
 * (max_m5_load_state_data, b/278492168). false = Android lässt den DT-Wert.
 */
static bool m5_gmsr_dqacc(u16 fullcapnom, u16 taskperiod, u16 dpacc, u16 *dqacc)
{
	if (taskperiod != M5_TASKPERIOD_351MS)
		return false;
	if (dpacc == 0x3200)
		*dqacc = fullcapnom >> 2;
	else if (dpacc == 0x0c80)
		*dqacc = fullcapnom >> 4;
	else
		return false;
	return true;
}

/* max1720x_find_batt_node: Vergleich wörtlich wie dort */
static int m5_zelle_waehlen(const struct m5_zelle *zellen, int n, int batt_id,
			    u32 range_pct)
{
	int i;

	for (i = 0; i < n; i++) {
		u32 kohm = zellen[i].batt_id;

		if (!range_pct && batt_id == kohm)
			return i;
		if ((batt_id < (kohm * (100 + range_pct) / 100)) &&
		    (batt_id > (kohm * (100 - range_pct) / 100)))
			return i;
	}

	return -ENOENT;
}

/* max_m5_period2caplsb: 351 ms -> Schritt zählt doppelt */
static int m5_cap_lsb(u16 taskperiod)
{
	if (taskperiod == M5_TASKPERIOD_351MS)
		return 1;
	if (taskperiod == M5_TASKPERIOD_175MS)
		return 0;
	return -EINVAL;
}

/*
 * Kapazitätsregister in µAh: 5 µVh/Rsense je Schritt bei 175 ms, mit der
 * Taktperiode skaliert (dieselbe Rechnung wie max17042_battery.c; für
 * 0x1680/0x2D00 gleich Androids Faktor 1/2).
 */
static u32 m5_cap_uah(u16 reg, u16 taskperiod, unsigned int r_sns)
{
	if (!r_sns)
		return 0;

	return mul_u64_u32_div((u64)reg * 5000000, taskperiod,
			       r_sns * M5_TASKPERIOD_175MS);
}

/* CNHS: halber Registerwert, Bit 15 = Überlauf (+655 Zyklen); in Hundertstel */
static bool m5_cnhs_hundertstel(u16 cnhs, u32 *hundertstel)
{
	if (cnhs == M5_CNHS_LEER)
		return false;

	*hundertstel = (u16)(cnhs << 1);
	if (cnhs & M5_CNHS_UEBERLAUF)
		*hundertstel += M5_CNHS_UEBERLAUF_ZYKLEN * 100;
	return true;
}

/* max_m5_model_read_version */
static int m5_version_aus_talrt(u16 talrt)
{
	return (talrt >> 8) & 0xff;
}

/*
 * Was Android beim Start täte: max1720x_init_chip/max1720x_init_max_m5
 * und max_m5_fg_model_check_version. Die Zustandsprüfung bei passender
 * Version (max_m5_model_check_state, Config.TEN) folgt mit Schritt 4.
 */
static enum m5_urteil m5_urteil(bool zelle, u16 status, u16 talrt,
				int version_dt)
{
	if (!zelle)
		return M5_URTEIL_KEIN_MODELL;
	if (status & M5_STATUS_POR)
		return M5_URTEIL_LADEN_POR;
	if (version_dt == M5_VERSION_UNGUELTIG ||
	    m5_version_aus_talrt(talrt) != version_dt)
		return M5_URTEIL_LADEN_VERSION;
	return M5_URTEIL_IN_ORDNUNG;
}

static const char *m5_urteil_text(enum m5_urteil u)
{
	switch (u) {
	case M5_URTEIL_KEIN_MODELL:
		return "kein Modell für diese Zelle, Android würde nie laden";
	case M5_URTEIL_LADEN_POR:
		return "Android würde das Modell laden (POR)";
	case M5_URTEIL_LADEN_VERSION:
		return "Android würde den Chip zurücksetzen und das Modell laden (Version)";
	case M5_URTEIL_IN_ORDNUNG:
		return "Modell im Chip, Android würde nicht laden";
	}
	return "?";
}

/* ---- Gerätebaum -------------------------------------------------------- */

/* max_m5_init_data und m5_init_custom_parameters */
static void m5_zelle_einlesen(struct device *dev, struct device_node *np,
			      struct m5_zelle *z)
{
	u32 version;
	int n, ret;

	z->name = np->name;
	z->params[M5_P_CGAIN] = M5_CGAIN_RESET;

	n = of_property_count_u16_elems(np, "maxim,fg-model");
	if (n != M5_MODELL_WOERTER) {
		dev_err(dev, "%s: maxim,fg-model fehlt oder hat %d Wörter\n",
			z->name, n);
	} else {
		ret = of_property_read_u16_array(np, "maxim,fg-model",
						 z->modell, n);
		z->modell_ok = !ret;
	}

	ret = of_property_read_u32(np, "maxim,model-version", &version);
	z->version = (ret < 0 || version > 255) ? M5_VERSION_UNGUELTIG : version;

	n = of_property_count_u16_elems(np, "maxim,fg-params");
	if (n != M5_P_ANZAHL - 1 && n != M5_P_ANZAHL) {
		dev_err(dev, "%s: maxim,fg-params hat %d Werte, nötig %d\n",
			z->name, n, M5_P_ANZAHL - 1);
		return;
	}
	ret = of_property_read_u16_array(np, "maxim,fg-params", z->params, n);
	if (ret)
		return;
	z->n_params = n;
	z->params_ok = true;
}

static int m5_dt_einlesen(struct max77759_fg_model *m)
{
	struct device_node *np = m->dev->of_node;
	struct device_node *daten, *config, *kind;
	int n = 0, ret = 0;

	/* Android: Vorgabe 20, für raviole 0 = genaue Übereinstimmung */
	m->range_pct = 20;
	of_property_read_u32(np, "maxim,batt-id-range-pct", &m->range_pct);

	m->filtercfg_ok =
		!of_property_read_u32(np, "maxim,filtercfg-temp",
				      &m->filtercfg_temp) &&
		!of_property_read_u32(np, "maxim,filtercfg-temp-hysteresis",
				      &m->filtercfg_hysterese) &&
		!of_property_read_u16(np, "maxim,filtercfg-default",
				      &m->filtercfg_standard) &&
		!of_property_read_u16(np, "maxim,filtercfg-adjust",
				      &m->filtercfg_angepasst);

	daten = of_get_child_by_name(np, "maxim,fg-data");
	config = daten ? of_get_child_by_name(daten, "maxim,config") : NULL;
	of_node_put(daten);
	if (!config)
		return 0;

	for_each_child_of_node(config, kind)
		if (of_property_present(kind, "maxim,batt-id-kohm"))
			n++;
	if (!n)
		goto aus;

	m->zellen = devm_kcalloc(m->dev, n, sizeof(*m->zellen), GFP_KERNEL);
	if (!m->zellen) {
		ret = -ENOMEM;
		goto aus;
	}

	for_each_child_of_node(config, kind) {
		struct m5_zelle *z = &m->zellen[m->n_zellen];

		if (of_property_read_u32(kind, "maxim,batt-id-kohm",
					 &z->batt_id))
			continue;
		m5_zelle_einlesen(m->dev, kind, z);
		m->n_zellen++;
	}
aus:
	of_node_put(config);
	return ret;
}

/* ---- Pack-EEPROM, nur lesend ------------------------------------------- */

static int m5_eeprom_zelle(struct nvmem_device *nv, struct device_node *layout,
			   const char *name, void *buf, size_t len, u32 *adr)
{
	struct device_node *kind;
	u32 reg[2];
	int ret;

	kind = of_get_child_by_name(layout, name);
	if (!kind)
		return -ENOENT;
	ret = of_property_read_u32_array(kind, "reg", reg, ARRAY_SIZE(reg));
	of_node_put(kind);
	if (ret)
		return ret;
	if (reg[1] != len)
		return -EINVAL;

	ret = nvmem_device_read(nv, reg[0], len, buf);
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EIO;

	*adr = reg[0];
	return 0;
}

/*
 * Liest BRID, GMSR und CNHS aus den im Gerätebaum beschriebenen Zellen des
 * Pack-EEPROMs. Der Verweis ist "nvmem"/"nvmem-names" (Gerät), nicht
 * "nvmem-cells": Letzteres macht das EEPROM über fw_devlink zum Lieferanten,
 * ein gescheiterter EEPROM-Probe hielte dann den Messchip für immer auf.
 * Android fällt in dem Fall auf die Akku-ID 0 zurück; hier bleibt die Zelle
 * unbekannt. -EPROBE_DEFER, solange at24 (Modul) noch fehlt.
 */
static int m5_eeprom_lesen(struct device *dev, struct m5_eeprom *e)
{
	struct device_node *ee, *layout;
	struct nvmem_device *nv;
	u8 cnhs[2];
	int ret;

	nv = of_nvmem_device_get(dev->of_node, "pack");
	if (IS_ERR(nv))
		return PTR_ERR(nv);

	ee = of_parse_phandle(dev->of_node, "nvmem", 0);
	layout = ee ? of_get_child_by_name(ee, "nvmem-layout") : NULL;
	of_node_put(ee);
	if (!layout) {
		ret = -ENOENT;
		goto aus;
	}

	ret = m5_eeprom_zelle(nv, layout, "brid", &e->brid, sizeof(e->brid),
			      &e->brid_adr);
	if (!ret)
		ret = m5_eeprom_zelle(nv, layout, "gmsr", e->gmsr,
				      sizeof(e->gmsr), &e->gmsr_adr);
	if (!ret)
		ret = m5_eeprom_zelle(nv, layout, "cnhs", cnhs, sizeof(cnhs),
				      &e->cnhs_adr);
	if (!ret)
		e->cnhs = get_unaligned_le16(cnhs);

	of_node_put(layout);
aus:
	nvmem_device_put(nv);
	return ret;
}

/* ---- Erkennung --------------------------------------------------------- */

static int m5_reg(struct max77759_fg_model *m, unsigned int reg, u16 *wert)
{
	unsigned int v;
	int ret;

	ret = regmap_read(m->map, reg, &v);
	if (ret)
		return ret;
	*wert = v;
	return 0;
}

static const struct m5_zelle *m5_zelle(const struct max77759_fg_model *m)
{
	return m->zelle >= 0 ? &m->zellen[m->zelle] : NULL;
}

static const char *m5_quelle_text(enum m5_quelle q)
{
	switch (q) {
	case M5_QUELLE_EEPROM:
		return "EEPROM (BRID)";
	case M5_QUELLE_ERZWUNGEN:
		return "erzwungen (gs101_batt_id)";
	case M5_QUELLE_KEINE:
		break;
	}
	return "keine";
}

static void m5_erkennen(struct work_struct *work)
{
	struct max77759_fg_model *m =
		container_of(to_delayed_work(work), struct max77759_fg_model,
			     work);
	const struct m5_zelle *z;
	u16 status = 0, talrt = 0;
	int ret;

	mutex_lock(&m->lock);

	ret = m5_eeprom_lesen(m->dev, &m->eeprom);
	if (ret == -EPROBE_DEFER && ++m->versuche < M5_EEPROM_VERSUCHE) {
		mutex_unlock(&m->lock);
		queue_delayed_work(system_freezable_wq, &m->work,
				   msecs_to_jiffies(M5_EEPROM_ABSTAND_MS));
		return;
	}
	m->eeprom.fehler = ret;
	if (ret)
		dev_warn(m->dev, "Akkumodell: Pack-EEPROM nicht lesbar (%d)\n",
			 ret);

	if (m->batt_id_zwang >= 0) {
		m->batt_id = m->batt_id_zwang;
		m->quelle = M5_QUELLE_ERZWUNGEN;
	} else if (!ret) {
		m->batt_id = m->eeprom.brid;
		m->quelle = M5_QUELLE_EEPROM;
	}

	if (m->quelle != M5_QUELLE_KEINE)
		m->zelle = m5_zelle_waehlen(m->zellen, m->n_zellen, m->batt_id,
					    m->range_pct);
	if (m->zelle < 0)
		m->zelle = -1;
	m->fertig = true;
	z = m5_zelle(m);

	ret = m5_reg(m, M5_STATUS, &status);
	if (!ret)
		ret = m5_reg(m, M5_TALRTTH, &talrt);

	if (m->quelle == M5_QUELLE_KEINE) {
		dev_warn(m->dev, "Akkumodell: Akku-ID unbekannt, kein Modell\n");
	} else if (!z) {
		dev_warn(m->dev, "Akkumodell: kein Modell für Akku-ID %d (%s)\n",
			 m->batt_id, m5_quelle_text(m->quelle));
	} else if (ret) {
		dev_warn(m->dev, "Akkumodell: Zelle %s, Chip nicht lesbar (%d)\n",
			 z->name, ret);
	} else {
		enum m5_gmsr_urteil g = M5_GMSR_LEER;
		bool gmsr = !m->eeprom.fehler && z->params_ok;

		if (gmsr)
			g = m5_gmsr_pruefen(m->eeprom.gmsr,
					    z->params[M5_P_DESIGNCAP]);
		dev_info(m->dev,
			 "Akkumodell: Zelle %s (ID %d, %s), Version Chip %d / Soll %d, Status 0x%04x: %s; GMSR %s; Laden nur von Hand (Schritt 3)\n",
			 z->name, m->batt_id, m5_quelle_text(m->quelle),
			 m5_version_aus_talrt(talrt), z->version, status,
			 m5_urteil_text(m5_urteil(true, status, talrt,
						  z->version)),
			 gmsr ? m5_gmsr_urteil_text(g) : "nicht geprüft");
	}

	mutex_unlock(&m->lock);
}

/* ---- debugfs ----------------------------------------------------------- */

static void m5_mah(struct seq_file *s, u16 reg, u16 taskperiod,
		   unsigned int r_sns)
{
	seq_printf(s, "%u mAh", m5_cap_uah(reg, taskperiod, r_sns) / 1000);
}

static int m5_modell_show(struct seq_file *s, void *unused)
{
	struct max77759_fg_model *m = s->private;
	const struct m5_zelle *z;
	u16 status = 0, talrt = 0, period = 0;
	int i, ret;

	seq_puts(s, "Schritt 3 (r298): Laden von Hand über \"laden\", Rückweg \"zuruecksetzen\"; kein Schreiben ins EEPROM\n");
	seq_printf(s, "Schalter: gs101_modell=%d gs101_batt_id=%d\n",
		   m->stufe, m->batt_id_zwang);

	mutex_lock(&m->lock);

	if (!m->fertig) {
		seq_printf(s, "Erkennung: läuft (wartet auf das Pack-EEPROM, Versuch %d/%d)\n",
			   m->versuche, M5_EEPROM_VERSUCHE);
	} else {
		seq_puts(s, "Erkennung: fertig\n");
		if (m->eeprom.fehler)
			seq_printf(s, "Pack-EEPROM: nicht lesbar (%d)\n",
				   m->eeprom.fehler);
		if (m->quelle == M5_QUELLE_KEINE)
			seq_puts(s, "Akku-ID: unbekannt\n");
		else
			seq_printf(s, "Akku-ID: %d, Quelle: %s\n", m->batt_id,
				   m5_quelle_text(m->quelle));
	}
	z = m5_zelle(m);
	seq_printf(s, "Zelle: %s\n", z ? z->name : "keine");

	ret = m5_reg(m, M5_STATUS, &status);
	if (!ret)
		ret = m5_reg(m, M5_TALRTTH, &talrt);
	if (!ret)
		ret = m5_reg(m, M5_TASKPERIOD, &period);
	if (ret) {
		seq_printf(s, "Chip: nicht lesbar (%d)\n", ret);
	} else {
		seq_printf(s, "Modellversion: Chip %d (TAlrtTh 0x%04x)",
			   m5_version_aus_talrt(talrt), talrt);
		if (z)
			seq_printf(s, " / DT %d -> %s", z->version,
				   m5_version_aus_talrt(talrt) == z->version ?
				   "gleich" : "weicht ab");
		seq_printf(s, "\nStatus: 0x%04x, POR %d\n", status,
			   !!(status & M5_STATUS_POR));
		seq_printf(s, "TaskPeriod: Chip 0x%04x", period);
		if (z && z->params_ok)
			seq_printf(s, " / Modell 0x%04x",
				   z->params[M5_P_TASKPERIOD]);
		seq_printf(s, "\nUrteil: %s\n",
			   m5_urteil_text(m5_urteil(z, status, talrt,
						    z ? z->version : 0)));
	}
	m5_ergebnis_zeigen(s, "Geladen", &m->laden);
	if (m->laden.ok)
		seq_printf(s, "  Lernwerte: %s; LdMdl %u ms; POR löschen %d; Zyklen %d\n",
			   m->gmsr_eingesetzt ? "GMSR" : "Gerätebaum",
			   m->ldmdl_ms, m->por_fehler, m->zyklen_fehler);
	m5_ergebnis_zeigen(s, "Zurückgesetzt", &m->reset);
	if (!ret)
		seq_printf(s, "Modell im Chip (POR gelöscht, Version, TaskPeriod 0x2d00): %s\n",
			   max77759_fg_model_im_chip(m->map) ? "ja" : "nein");

	seq_printf(s, "maxim,batt-id-range-pct: %u\n", m->range_pct);
	if (m->filtercfg_ok)
		seq_printf(s, "FilterCfg nach Temperatur (ab Schritt 4): unter %u,%u °C 0x%04x, sonst 0x%04x, Hysterese %u,%u K\n",
			   m->filtercfg_temp / 10, m->filtercfg_temp % 10,
			   m->filtercfg_angepasst, m->filtercfg_standard,
			   m->filtercfg_hysterese / 10,
			   m->filtercfg_hysterese % 10);

	seq_printf(s, "Zellen im DT: %d\n", m->n_zellen);
	for (i = 0; i < m->n_zellen; i++) {
		const struct m5_zelle *k = &m->zellen[i];

		seq_printf(s, "  %c %s: ID %u, Version %d, Kennlinie %s, Parameter %d%s\n",
			   i == m->zelle ? '*' : ' ', k->name, k->batt_id,
			   k->version, k->modell_ok ? "48" : "fehlt",
			   k->n_params, k->params_ok ? "" : " (ungültig)");
	}

	if (z && z->modell_ok) {
		seq_printf(s, "Kennlinie %s (für 0x%02x-0x%02x):", z->name,
			   M5_MODELL_START,
			   M5_MODELL_START + M5_MODELL_WOERTER - 1);
		for (i = 0; i < M5_MODELL_WOERTER; i++)
			seq_printf(s, "%s%04x", i % 8 ? " " : "\n  ",
				   z->modell[i]);
		seq_putc(s, '\n');
	}
	if (z && z->params_ok) {
		seq_printf(s, "Parameter %s:\n", z->name);
		for (i = 0; i < M5_P_ANZAHL; i++) {
			seq_printf(s, "  %-10s 0x%02x = 0x%04x", m5_param_tab[i].name,
				   m5_param_tab[i].reg, z->params[i]);
			if (m5_param_tab[i].kapazitaet) {
				seq_puts(s, "  ");
				m5_mah(s, z->params[i],
				       z->params[M5_P_TASKPERIOD], m->r_sns);
			}
			if (i == M5_P_CGAIN && z->n_params < M5_P_ANZAHL)
				seq_puts(s, "  (nicht im DT, Vorgabe)");
			seq_putc(s, '\n');
		}
	}

	mutex_unlock(&m->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(m5_modell);

static void m5_zyklen(struct seq_file *s, u32 hundertstel)
{
	seq_printf(s, "%u,%02u Zyklen", hundertstel / 100, hundertstel % 100);
}

/* Liest das EEPROM bei jedem Öffnen neu */
static int m5_gmsr_show(struct seq_file *s, void *unused)
{
	struct max77759_fg_model *m = s->private;
	const struct m5_zelle *z;
	struct m5_eeprom eeprom = {}, *e = &eeprom;
	struct m5_gmsr g;
	u16 period = M5_TASKPERIOD_351MS, designcap = 0, dqacc;
	u32 hundertstel;
	int i, ret;

	ret = m5_eeprom_lesen(m->dev, e);
	if (ret) {
		seq_printf(s, "Pack-EEPROM: nicht lesbar (%d)\n", ret);
		return 0;
	}

	mutex_lock(&m->lock);
	m->eeprom = *e;
	z = m5_zelle(m);
	if (z && z->params_ok) {
		period = z->params[M5_P_TASKPERIOD];
		designcap = z->params[M5_P_DESIGNCAP];
	}

	seq_printf(s, "BRID 0x%02x = %u\n", e->brid_adr, e->brid);

	seq_printf(s, "GMSR 0x%02x, %d Byte:", e->gmsr_adr, M5_GMSR_LAENGE);
	for (i = 0; i < M5_GMSR_LAENGE; i++)
		seq_printf(s, " %02x", e->gmsr[i]);
	seq_putc(s, '\n');

	m5_gmsr_dekodieren(e->gmsr, &g);
	seq_printf(s, "  RCOMP0     = 0x%04x\n", g.rcomp0);
	seq_printf(s, "  TempCo     = 0x%04x\n", g.tempco);
	seq_printf(s, "  FullCapRep = 0x%04x  ", g.fullcaprep);
	m5_mah(s, g.fullcaprep, period, m->r_sns);
	seq_printf(s, "\n  Cycles     = 0x%04x  ", g.cycles);
	m5_zyklen(s, g.cycles);
	seq_printf(s, "\n  FullCapNom = 0x%04x  ", g.fullcapnom);
	m5_mah(s, g.fullcapnom, period, m->r_sns);
	seq_printf(s, "\n  QRTable00  = 0x%04x\n", g.qrtable00);
	seq_printf(s, "  QRTable10  = 0x%04x\n", g.qrtable10);
	seq_printf(s, "  QRTable20  = 0x%04x\n", g.qrtable20);
	seq_printf(s, "  QRTable30  = 0x%04x\n", g.qrtable30);
	seq_printf(s, "  CV_MixCap  = 0x%04x  ", g.cv_mixcap);
	m5_mah(s, g.cv_mixcap, period, m->r_sns);
	seq_printf(s, "\n  CV_HalfTime= 0x%04x\n", g.halftime);
	seq_printf(s, "  CRC8       = 0x%02x, gerechnet 0x%02x -> %s\n", g.crc,
		   m5_crc8(e->gmsr, M5_GMSR_LAENGE - 1),
		   g.crc == m5_crc8(e->gmsr, M5_GMSR_LAENGE - 1) ?
		   "stimmt" : "FALSCH");
	seq_printf(s, "  Kapazitäten bei TaskPeriod 0x%04x (%s)\n", period,
		   z && z->params_ok ? z->name : "Annahme, keine Zelle");

	if (z && z->params_ok) {
		enum m5_gmsr_urteil u = m5_gmsr_pruefen(e->gmsr, designcap);

		seq_printf(s, "Androids Prüfung (DesignCap 0x%04x): %s\n",
			   designcap, m5_gmsr_urteil_text(u));
		if (u == M5_GMSR_GUELTIG) {
			seq_puts(s, "Android setzte ein: RCOMP0, TempCo, FullCapRep, FullCapNom, QRTable00-30");
			if (m5_gmsr_dqacc(g.fullcapnom, period,
					  z->params[M5_P_DPACC], &dqacc))
				seq_printf(s, ", dQacc = 0x%04x", dqacc);
			seq_puts(s, "; CV_MixCap, CV_HalfTime, Cycles gemerkt\n");
		}
	} else {
		seq_puts(s, "Androids Prüfung: ohne Zelle nicht möglich (DesignCap fehlt)\n");
	}

	seq_printf(s, "CNHS 0x%02x = 0x%04x -> ", e->cnhs_adr, e->cnhs);
	if (m5_cnhs_hundertstel(e->cnhs, &hundertstel)) {
		m5_zyklen(s, hundertstel);
		seq_printf(s, " (Register-Soll 0x%04x, Überlauf %d)\n",
			   (u16)(e->cnhs << 1),
			   !!(e->cnhs & M5_CNHS_UEBERLAUF));
	} else {
		seq_puts(s, "leer\n");
	}

	mutex_unlock(&m->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(m5_gmsr);

/* Wert der GMSR, der beim Laden den DT-Wert von Parameter i ersetzt */
static bool m5_gmsr_param(const struct m5_gmsr *g, const struct m5_zelle *z,
			  int i, u16 *wert)
{
	switch (i) {
	case M5_P_RCOMP0:
		*wert = g->rcomp0;
		return true;
	case M5_P_TEMPCO:
		*wert = g->tempco;
		return true;
	case M5_P_FULLCAPREP:
		*wert = g->fullcaprep;
		return true;
	case M5_P_FULLCAPNOM:
		*wert = g->fullcapnom;
		return true;
	case M5_P_QRTABLE00:
		*wert = g->qrtable00;
		return true;
	case M5_P_QRTABLE10:
		*wert = g->qrtable10;
		return true;
	case M5_P_QRTABLE20:
		*wert = g->qrtable20;
		return true;
	case M5_P_QRTABLE30:
		*wert = g->qrtable30;
		return true;
	case M5_P_DQACC:
		return m5_gmsr_dqacc(g->fullcapnom, z->params[M5_P_TASKPERIOD],
				     z->params[M5_P_DPACC], wert);
	}
	return false;
}

static void m5_vergleich_zeile(struct seq_file *s, const char *name,
			       unsigned int reg, int ret, u16 chip,
			       bool hat_modell, u16 modell, bool hat_gmsr,
			       u16 gmsr)
{
	seq_printf(s, "%-11s 0x%02x  ", name, reg);
	if (ret)
		seq_printf(s, "E%-5d", -ret);
	else
		seq_printf(s, "0x%04x", chip);
	if (hat_modell)
		seq_printf(s, "  0x%04x", modell);
	else
		seq_puts(s, "  -     ");
	if (hat_gmsr)
		seq_printf(s, "  0x%04x", gmsr);
	else
		seq_puts(s, "  -     ");
	if (!ret && (hat_modell || hat_gmsr))
		seq_printf(s, "  %s",
			   chip == (hat_gmsr ? gmsr : modell) ?
			   "gleich" : "weicht ab");
	seq_putc(s, '\n');
}

/*
 * Chip gegen Modell (DT) gegen Lernwerte (GMSR). Soll = GMSR, wo Android
 * sie beim Laden einsetzt, sonst der DT-Wert. Der gesperrte Kennlinien-
 * bereich 0x80-0xAF wird nicht gelesen.
 */
static int m5_vergleich_show(struct seq_file *s, void *unused)
{
	struct max77759_fg_model *m = s->private;
	const struct m5_zelle *z;
	struct m5_gmsr g = {};
	bool gmsr_ok = false;
	u16 chip[M5_P_ANZAHL] = {}, wert, period_chip, period_soll;
	int fehler[M5_P_ANZAHL], i, ret;
	u32 hundertstel;

	mutex_lock(&m->lock);
	z = m5_zelle(m);
	if (!z || !z->params_ok) {
		seq_puts(s, "keine Zelle mit Modelldaten gewählt (siehe modell)\n");
		mutex_unlock(&m->lock);
		return 0;
	}

	if (!m->eeprom.fehler &&
	    m5_gmsr_pruefen(m->eeprom.gmsr, z->params[M5_P_DESIGNCAP]) ==
	    M5_GMSR_GUELTIG) {
		m5_gmsr_dekodieren(m->eeprom.gmsr, &g);
		gmsr_ok = true;
	}

	seq_printf(s, "Zelle %s, GMSR %s\n", z->name,
		   gmsr_ok ? "gültig" : "nicht verwendbar");
	seq_puts(s, "Register    Adr   Chip    Modell  GMSR\n");
	for (i = 0; i < M5_P_ANZAHL; i++) {
		bool hat_gmsr = gmsr_ok && m5_gmsr_param(&g, z, i, &wert);

		fehler[i] = m5_reg(m, m5_param_tab[i].reg, &chip[i]);
		m5_vergleich_zeile(s, m5_param_tab[i].name, m5_param_tab[i].reg,
				   fehler[i], chip[i], true, z->params[i],
				   hat_gmsr, wert);
	}

	ret = m5_reg(m, M5_CV_MIXCAP, &wert);
	m5_vergleich_zeile(s, "CV_MixCap", M5_CV_MIXCAP, ret, wert, false, 0,
			   gmsr_ok, g.cv_mixcap);
	ret = m5_reg(m, M5_CV_HALFTIME, &wert);
	m5_vergleich_zeile(s, "CV_HalfTime", M5_CV_HALFTIME, ret, wert, false,
			   0, gmsr_ok, g.halftime);
	ret = m5_reg(m, M5_CYCLES, &wert);
	m5_vergleich_zeile(s, "Cycles", M5_CYCLES, ret, wert, false, 0, gmsr_ok,
			   g.cycles);
	if (!ret) {
		seq_puts(s, "  Zyklen: Chip ");
		m5_zyklen(s, wert);
		if (!m->eeprom.fehler &&
		    m5_cnhs_hundertstel(m->eeprom.cnhs, &hundertstel)) {
			seq_puts(s, ", CNHS ");
			m5_zyklen(s, hundertstel);
			seq_printf(s, " -> Android schriebe %s",
				   (u16)(m->eeprom.cnhs << 1) > wert ?
				   "den CNHS-Stand ins Register" : "nichts");
		}
		seq_putc(s, '\n');
	}

	ret = m5_reg(m, M5_TALRTTH, &wert);
	if (!ret)
		seq_printf(s, "Modellversion: Chip %d / Modell %d -> %s\n",
			   m5_version_aus_talrt(wert), z->version,
			   m5_version_aus_talrt(wert) == z->version ?
			   "gleich" : "weicht ab");

	period_chip = chip[M5_P_TASKPERIOD];
	period_soll = z->params[M5_P_TASKPERIOD];
	if (!fehler[M5_P_TASKPERIOD]) {
		seq_printf(s, "Kapazitäten (Chip bei TaskPeriod 0x%04x, Modell/GMSR bei 0x%04x):\n",
			   period_chip, period_soll);
		for (i = 0; i < M5_P_ANZAHL; i++) {
			if (!m5_param_tab[i].kapazitaet || fehler[i])
				continue;
			seq_printf(s, "  %-10s Chip ", m5_param_tab[i].name);
			m5_mah(s, chip[i], period_chip, m->r_sns);
			seq_puts(s, ", Modell ");
			m5_mah(s, z->params[i], period_soll, m->r_sns);
			if (gmsr_ok && m5_gmsr_param(&g, z, i, &wert)) {
				seq_puts(s, ", GMSR ");
				m5_mah(s, wert, period_soll, m->r_sns);
			}
			seq_putc(s, '\n');
		}
		if (m5_cap_lsb(period_chip) < 0)
			seq_puts(s, "  Achtung: TaskPeriod des Chips ist weder 0x1680 noch 0x2d00\n");
	}

	if (!m5_reg(m, M5_REPSOC, &wert))
		seq_printf(s, "RepSOC %u,%02u %%", wert >> 8,
			   (wert & 0xff) * 100 / 256);
	if (!m5_reg(m, M5_VFSOC, &wert))
		seq_printf(s, ", VFSOC %u,%02u %%", wert >> 8,
			   (wert & 0xff) * 100 / 256);
	seq_putc(s, '\n');

	mutex_unlock(&m->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(m5_vergleich);

/* ---- Laden wie Android (Schritt 3) -------------------------------------- */

static int m5_schreiben(struct max77759_fg_model *m, unsigned int reg, u16 wert)
{
	return regmap_write(m->map, reg, wert);
}

/* max1720x_regmap_writeverify (REGMAP_WRITE_VERIFY) */
static int m5_schreiben_pruefen(struct max77759_fg_model *m, unsigned int reg,
				u16 wert)
{
	int versuche, ret;
	u16 gelesen;

	for (versuche = M5_VERSUCHE; versuche > 0; versuche--) {
		ret = regmap_write(m->map, reg, wert);
		if (ret < 0)
			continue;

		usleep_range(M5_WARTE_VERIFY_US, M5_WARTE_VERIFY_US + 100);

		ret = m5_reg(m, reg, &gelesen);
		if (ret < 0)
			continue;

		if (gelesen == wert)
			return 0;
	}

	dev_err(m->dev, "Akkumodell laden: Register 0x%02x nimmt 0x%04x nicht an\n",
		reg, wert);
	return -EIO;
}

/*
 * max_m5_model_lock: 0x62 und 0x63 in EINER Übertragung, am Bus
 * 62 59 00 c4 00 (frei) bzw. 62 00 00 00 00 (gesperrt).
 */
static int m5_kennlinie_sperre(struct max77759_fg_model *m, bool sperren)
{
	__le16 code[2] = {
		cpu_to_le16(sperren ? M5_MLOCK_GESPERRT : M5_MLOCK_FREI1),
		cpu_to_le16(sperren ? M5_MLOCK_GESPERRT : M5_MLOCK_FREI2),
	};

	return regmap_raw_write(m->map, M5_MLOCK, code, sizeof(code));
}

/* max_m5_write_custom_model: 48 Wörter ab 0x80 als ein Block */
static int m5_kennlinie_schreiben(struct max77759_fg_model *m, const u16 *modell)
{
	__le16 roh[M5_MODELL_WOERTER];
	int i;

	for (i = 0; i < M5_MODELL_WOERTER; i++)
		roh[i] = cpu_to_le16(modell[i]);

	return regmap_raw_write(m->map, M5_MODELL_START, roh, sizeof(roh));
}

static int m5_kennlinie_lesen(struct max77759_fg_model *m, u16 *modell)
{
	__le16 roh[M5_MODELL_WOERTER];
	int i, ret;

	ret = regmap_raw_read(m->map, M5_MODELL_START, roh, sizeof(roh));
	if (ret)
		return ret;

	for (i = 0; i < M5_MODELL_WOERTER; i++)
		modell[i] = le16_to_cpu(roh[i]);
	return 0;
}

static void m5_kennlinie_melden(struct max77759_fg_model *m, const char *was,
				const u16 *d)
{
	int i;

	for (i = 0; i < M5_MODELL_WOERTER; i += 8)
		dev_err(m->dev,
			"Akkumodell laden: %s 0x%02x: %04x %04x %04x %04x %04x %04x %04x %04x\n",
			was, M5_MODELL_START + i, d[i], d[i + 1], d[i + 2],
			d[i + 3], d[i + 4], d[i + 5], d[i + 6], d[i + 7]);
}

/*
 * max_m5_update_custom_model. Abweichung von Android: Scheitern alle drei
 * Versuche, wird der Bereich trotzdem wieder gesperrt (Android kehrt mit
 * offenem Bereich zurück).
 */
static int m5_kennlinie_laden(struct max77759_fg_model *m,
			      const struct m5_zelle *z)
{
	u16 gelesen[M5_MODELL_WOERTER];
	int versuche, ret = 0, i;
	bool gleich = false, gesperrt = false;

	for (versuche = M5_VERSUCHE; !gleich && versuche > 0; versuche--) {
		ret = m5_kennlinie_sperre(m, false);
		if (ret < 0) {
			dev_err(m->dev, "Akkumodell laden: Entsperren der Kennlinie scheitert (%d)\n",
				ret);
			continue;
		}

		ret = m5_kennlinie_schreiben(m, z->modell);
		if (ret < 0) {
			dev_err(m->dev, "Akkumodell laden: Schreiben der Kennlinie scheitert (%d)\n",
				ret);
			continue;
		}

		ret = m5_kennlinie_lesen(m, gelesen);
		if (ret < 0) {
			dev_err(m->dev, "Akkumodell laden: Zurücklesen der Kennlinie scheitert (%d)\n",
				ret);
			continue;
		}

		gleich = !memcmp(z->modell, gelesen, sizeof(gelesen));
		if (!gleich) {
			dev_err(m->dev, "Akkumodell laden: Kennlinie weicht beim Zurücklesen ab (Versuch %d/%d)\n",
				M5_VERSUCHE - versuche + 1, M5_VERSUCHE);
			m5_kennlinie_melden(m, "Soll", z->modell);
			m5_kennlinie_melden(m, "Ist ", gelesen);
		}
	}

	if (!gleich) {
		i = m5_kennlinie_sperre(m, true);
		dev_err(m->dev, "Akkumodell laden: Kennlinie nicht geschrieben (%d), Bereich wieder gesperrt (%d)\n",
			ret, i);
		return -EIO;
	}
	dev_info(m->dev, "Akkumodell laden: Kennlinie %s geschrieben (0x%02x-0x%02x, %d Wörter), Zurücklesen gleich, %d. Versuch\n",
		 z->name, M5_MODELL_START,
		 M5_MODELL_START + M5_MODELL_WOERTER - 1, M5_MODELL_WOERTER,
		 M5_VERSUCHE - versuche);

	/* sperren und prüfen: gesperrt liefert der M5 0xFFFF; kein Fehler */
	for (versuche = M5_VERSUCHE; versuche > 0; versuche--) {
		ret = m5_kennlinie_sperre(m, true);
		if (ret < 0) {
			dev_err(m->dev, "Akkumodell laden: Sperren der Kennlinie scheitert (%d)\n",
				ret);
			continue;
		}

		ret = m5_kennlinie_lesen(m, gelesen);
		if (ret < 0) {
			dev_err(m->dev, "Akkumodell laden: Lesen nach dem Sperren scheitert (%d)\n",
				ret);
			continue;
		}

		gesperrt = true;
		for (i = 0; i < M5_MODELL_WOERTER; i++)
			if (gelesen[i] != M5_MODELL_GESPERRT)
				gesperrt = false;
		if (gesperrt)
			break;
	}
	dev_info(m->dev, "Akkumodell laden: Kennlinie gesperrt, Lesen liefert %s (erstes Wort 0x%04x)\n",
		 gesperrt ? "0xFFFF wie bei Android" : "NICHT durchgehend 0xFFFF",
		 gelesen[0]);

	return 0;
}

/* max_m5_update_custom_parameters, Reihenfolge wörtlich */
static int m5_parameter_schreiben(struct max77759_fg_model *m)
{
	const u16 *cp = m->params;
	int tmp, ret;
	u16 vfsoc;

	ret = m5_schreiben_pruefen(m, M5_REPCAP, 0x0);
	if (ret == 0)
		ret = m5_schreiben_pruefen(m, m5_param_tab[M5_P_RELAXCFG].reg,
					   cp[M5_P_RELAXCFG]);
	if (ret < 0)
		return -EIO;

	ret = m5_schreiben_pruefen(m, M5_COMMAND, M5_COMMAND_EXTRA_FREI);
	if (ret < 0) {
		dev_err(m->dev, "Akkumodell laden: Zusatzkonfiguration nicht freigegeben (%d)\n",
			ret);
		return -EIO;
	}

	ret = m5_reg(m, M5_VFSOC, &vfsoc);
	if (ret < 0)
		return ret;

#define M5_WV(p) m5_schreiben_pruefen(m, m5_param_tab[p].reg, cp[p])
#define M5_W(p) m5_schreiben(m, m5_param_tab[p].reg, cp[p])
	ret = m5_schreiben_pruefen(m, M5_VFSOC0, vfsoc);
	if (ret == 0)
		ret = M5_WV(M5_P_LEARNCFG);
	if (ret == 0)
		ret = M5_W(M5_P_CONFIG);
	if (ret == 0)
		ret = M5_W(M5_P_CONFIG2);
	if (ret == 0)
		ret = M5_W(M5_P_FULLSOCTHR);
	if (ret == 0)
		ret = M5_WV(M5_P_FULLCAPREP);
	if (ret == 0)
		ret = M5_WV(M5_P_DESIGNCAP);
	if (ret == 0)
		ret = M5_WV(M5_P_DPACC);
	if (ret == 0)
		ret = M5_WV(M5_P_DQACC);
	if (ret == 0)
		ret = M5_WV(M5_P_FULLCAPNOM);
	if (ret == 0)
		ret = M5_W(M5_P_VEMPTY);
	if (ret == 0)
		ret = M5_WV(M5_P_QRTABLE00);
	if (ret == 0)
		ret = M5_WV(M5_P_QRTABLE10);
	if (ret == 0)
		ret = M5_WV(M5_P_QRTABLE20);
	if (ret == 0)
		ret = M5_WV(M5_P_QRTABLE30);
	if (ret == 0)
		ret = M5_WV(M5_P_RCOMP0);
	if (ret == 0)
		ret = M5_WV(M5_P_TEMPCO);
	if (ret == 0)
		ret = M5_W(M5_P_TASKPERIOD);
	if (ret == 0)
		ret = M5_W(M5_P_ICHGTERM);
	if (ret == 0)
		ret = M5_W(M5_P_TGAIN);
	if (ret == 0)
		ret = M5_W(M5_P_TOFF);
	if (ret == 0)
		ret = M5_W(M5_P_MISCCFG);
	if (ret < 0)
		goto sperren;

	ret = m5_schreiben_pruefen(m, M5_COMMAND, M5_COMMAND_EXTRA_FREI);
	if (ret < 0) {
		dev_err(m->dev, "Akkumodell laden: Zusatzkonfiguration nicht freigegeben (%d)\n",
			ret);
		goto sperren;
	}

	ret = M5_W(M5_P_ATRATE);
	if (ret == 0)
		ret = m5_schreiben_pruefen(m, M5_CV_MIXCAP,
					   (cp[M5_P_FULLCAPNOM] * 75) / 100);
	if (ret == 0)
		ret = m5_schreiben_pruefen(m, M5_CV_HALFTIME,
					   M5_CV_HALFTIME_WERT);
	if (ret == 0)
		ret = M5_W(M5_P_CONVGCFG);
#undef M5_WV
#undef M5_W

sperren:
	tmp = m5_schreiben_pruefen(m, M5_COMMAND, M5_COMMAND_EXTRA_GESPERRT);
	if (tmp < 0) {
		dev_err(m->dev, "Akkumodell laden: Zusatzkonfiguration nicht gesperrt (%d)\n",
			tmp);
		return tmp;
	}

	return ret;
}

/* max_m5_model_write_version: oberes Byte von TAlrtTh */
static int m5_version_schreiben(struct max77759_fg_model *m, int version)
{
	u16 talrt;
	int ret;

	if (version == M5_VERSION_UNGUELTIG)
		return 0;

	ret = m5_reg(m, M5_TALRTTH, &talrt);
	if (ret)
		return ret;

	talrt &= ~(0xff << 8);
	talrt |= (version & 0xff) << 8;
	return m5_schreiben(m, M5_TALRTTH, talrt);
}

/*
 * max_m5_update_gauge_custom_parameters. Abweichung von Android: msleep
 * statt mdelay in der Warteschleife.
 */
static int m5_parameter_und_ldmdl(struct max77759_fg_model *m,
				  const struct m5_zelle *z)
{
	int ret, versuche;
	u16 data;

	ret = m5_parameter_schreiben(m);
	if (ret < 0) {
		dev_err(m->dev, "Akkumodell laden: Parameter nicht geschrieben (%d)\n",
			ret);
		return ret;
	}

	/* TCurve, FilterCfg, CGain und die Version gehören nicht zum Modell */
	ret = m5_schreiben(m, m5_param_tab[M5_P_TCURVE].reg,
			   m->params[M5_P_TCURVE]);
	if (ret < 0) {
		dev_err(m->dev, "Akkumodell laden: TCurve nicht geschrieben (%d)\n",
			ret);
		return ret;
	}

	ret = m5_schreiben(m, m5_param_tab[M5_P_FILTERCFG].reg,
			   m->params[M5_P_FILTERCFG]);
	if (ret < 0) {
		dev_err(m->dev, "Akkumodell laden: FilterCfg nicht geschrieben (%d)\n",
			ret);
		return ret;
	}

	ret = m5_schreiben(m, m5_param_tab[M5_P_CGAIN].reg,
			   m->params[M5_P_CGAIN]);
	if (ret < 0)
		dev_err(m->dev, "Akkumodell laden: CGain nicht geschrieben (%d)\n",
			ret);

	ret = m5_version_schreiben(m, z->version);
	if (ret < 0) {
		dev_err(m->dev, "Akkumodell laden: Version nicht geschrieben (%d)\n",
			ret);
		return ret;
	}
	dev_info(m->dev, "Akkumodell laden: Parameter, TCurve, FilterCfg, CGain und Version %d geschrieben\n",
		 z->version);

	/* Übernahme anstoßen */
	ret = m5_reg(m, M5_CONFIG2, &data);
	if (ret == 0)
		ret = m5_schreiben(m, M5_CONFIG2, data | M5_CONFIG2_LDMDL);
	if (ret < 0) {
		dev_err(m->dev, "Akkumodell laden: LdMdl nicht gesetzt (%d)\n",
			ret);
		return ret;
	}

	/* Android: meist etwa 400 ms */
	for (versuche = M5_LDMDL_VERSUCHE; versuche > 0; versuche--) {
		msleep(M5_LDMDL_ABSTAND_MS);

		ret = m5_reg(m, M5_CONFIG2, &data);
		if (ret == 0 && !(data & M5_CONFIG2_LDMDL)) {
			ret = m5_reg(m, M5_REPCAP, &data);
			if (ret == 0 && data != 0) {
				int version;
				u16 talrt;

				m->ldmdl_ms = (M5_LDMDL_VERSUCHE - versuche + 1) *
					      M5_LDMDL_ABSTAND_MS;
				dev_info(m->dev, "Akkumodell laden: LdMdl gelöscht nach %u ms, RepCap 0x%04x\n",
					 m->ldmdl_ms, data);

				ret = m5_reg(m, M5_TALRTTH, &talrt);
				version = ret ? ret : m5_version_aus_talrt(talrt);
				if (z->version == M5_VERSION_UNGUELTIG) {
					dev_info(m->dev, "Akkumodell laden: keine Modellversion, im Chip %d\n",
						 version);
				} else if (version != z->version) {
					dev_err(m->dev, "Akkumodell laden: Modellversion %d, im Chip %d\n",
						z->version, version);
					return -EINVAL;
				}

				return 0;
			}
		}
	}

	dev_err(m->dev, "Akkumodell laden: LdMdl nach %d ms nicht gelöscht oder RepCap = 0\n",
		M5_LDMDL_VERSUCHE * M5_LDMDL_ABSTAND_MS);
	return -ETIMEDOUT;
}

/* max_m5_check_model_parameters (b/240115405) */
static int m5_plausibel(struct max77759_fg_model *m)
{
	const u16 *cp = m->params;
	int schwelle, abstand, ret;
	u16 fullcaprep, fullcapnom;

	schwelle = abs(cp[M5_P_FULLCAPNOM] - cp[M5_P_FULLCAPREP]) +
		   cp[M5_P_DESIGNCAP] / 100;

	ret = m5_reg(m, M5_FULLCAPREP, &fullcaprep);
	if (ret < 0)
		return ret;

	ret = m5_reg(m, M5_FULLCAPNOM, &fullcapnom);
	if (ret < 0)
		return ret;

	abstand = abs(fullcapnom - fullcaprep);

	dev_info(m->dev,
		 "Akkumodell laden: geschrieben FullCapNom 0x%04x, FullCapRep 0x%04x, DesignCap 0x%04x (Schwelle %d); gelesen Nom 0x%04x, Rep 0x%04x (Abstand %d), Durchlauf %d\n",
		 cp[M5_P_FULLCAPNOM], cp[M5_P_FULLCAPREP], cp[M5_P_DESIGNCAP],
		 schwelle, fullcapnom, fullcaprep, abstand, m->load_retry);

	if (abstand > schwelle && m->load_retry < M5_VERSUCHE)
		return -ERANGE;

	return 0;
}

/* max_m5_load_state_data: Lernwerte der GMSR über die DT-Startwerte */
static void m5_lernwerte_einsetzen(struct max77759_fg_model *m,
				   const struct m5_zelle *z,
				   const struct m5_eeprom *e)
{
	enum m5_gmsr_urteil u;
	struct m5_gmsr g;
	u16 wert;
	int i;

	memcpy(m->params, z->params, sizeof(m->params));
	m->gmsr_eingesetzt = false;

	if (!e || e->fehler) {
		dev_warn(m->dev, "Akkumodell laden: GMSR nicht lesbar (%d), Startwerte aus dem Gerätebaum\n",
			 e ? e->fehler : -ENODEV);
		return;
	}

	u = m5_gmsr_pruefen(e->gmsr, m->params[M5_P_DESIGNCAP]);
	if (u != M5_GMSR_GUELTIG) {
		dev_warn(m->dev, "Akkumodell laden: GMSR %s, Startwerte aus dem Gerätebaum\n",
			 m5_gmsr_urteil_text(u));
		return;
	}

	m5_gmsr_dekodieren(e->gmsr, &g);
	for (i = 0; i < M5_P_ANZAHL; i++) {
		if (!m5_gmsr_param(&g, z, i, &wert))
			continue;
		dev_info(m->dev, "Akkumodell laden: Lernwert %s 0x%04x statt 0x%04x\n",
			 m5_param_tab[i].name, wert, m->params[i]);
		m->params[i] = wert;
	}
	m->gmsr_eingesetzt = true;
}

/* max1720x_clear_por */
static int m5_por_loeschen(struct max77759_fg_model *m)
{
	u16 status;
	int ret;

	ret = m5_reg(m, M5_STATUS, &status);
	if (ret < 0)
		return ret;

	if (!(status & M5_STATUS_POR))
		return 0;

	return regmap_update_bits(m->map, M5_STATUS, M5_STATUS_POR, 0x0);
}

/*
 * max1720x_restore_battery_cycle. Abweichung von Android: Bei leerem CNHS
 * schriebe Android den halben Registerstand ins EEPROM; hier wird das
 * EEPROM nicht beschrieben (bis Schritt 6).
 */
static int m5_zyklen_wiederherstellen(struct max77759_fg_model *m,
				      const struct m5_eeprom *e)
{
	u16 reg, soll;
	int ret;

	ret = m5_reg(m, M5_CYCLES, &reg);
	if (ret < 0)
		return ret;

	if (!e || e->fehler)
		return e ? e->fehler : -ENODEV;

	if (e->cnhs == M5_CNHS_LEER) {
		dev_info(m->dev, "Akkumodell laden: CNHS leer, Zyklenregister bleibt 0x%04x\n",
			 reg);
		return 0;
	}

	soll = e->cnhs << 1;
	dev_info(m->dev, "Akkumodell laden: Zyklen Register %u, CNHS %u (Überlauf %d), schreiben: %s\n",
		 reg, soll, !!(e->cnhs & M5_CNHS_UEBERLAUF),
		 soll > reg ? "ja" : "nein");
	if (soll > reg)
		return m5_schreiben_pruefen(m, M5_CYCLES, soll);

	return 0;
}

static void m5_abzug(struct max77759_fg_model *m, struct m5_abzug *a)
{
	int i;

	memset(a, 0, sizeof(*a));
	for (i = 0; i < M5_P_ANZAHL; i++)
		m5_reg(m, m5_param_tab[i].reg, &a->params[i]);
	m5_reg(m, M5_STATUS, &a->status);
	m5_reg(m, M5_TALRTTH, &a->talrt);
	m5_reg(m, M5_REPSOC, &a->repsoc);
	m5_reg(m, M5_VFSOC, &a->vfsoc);
	m5_reg(m, M5_REPCAP, &a->repcap);
	m5_reg(m, M5_CYCLES, &a->cycles);
	m5_reg(m, M5_CV_MIXCAP, &a->cv_mixcap);
	m5_reg(m, M5_CV_HALFTIME, &a->cv_halftime);
	m5_reg(m, M5_VCELL, &a->vcell);
}

static void m5_abzug_melden(struct max77759_fg_model *m, const char *wann,
			    const struct m5_abzug *a)
{
	dev_info(m->dev,
		 "Akkumodell %s: Status 0x%04x, TAlrtTh 0x%04x (Version %d), RepSOC %u,%02u %%, VFSOC %u,%02u %%, RepCap 0x%04x, VCell %u mV, Cycles 0x%04x, CV_MixCap 0x%04x, CV_HalfTime 0x%04x\n",
		 wann, a->status, a->talrt, m5_version_aus_talrt(a->talrt),
		 a->repsoc >> 8, (a->repsoc & 0xff) * 100 / 256,
		 a->vfsoc >> 8, (a->vfsoc & 0xff) * 100 / 256, a->repcap,
		 (a->vcell >> 3) * 625 / 1000, a->cycles, a->cv_mixcap,
		 a->cv_halftime);
}

/*
 * max1720x_model_work/max1720x_model_load/max_m5_load_gauge_model: ein
 * Durchgang, ohne Androids Wiederholung nach 60 s. Aufrufer hält m->lock
 * und die Sperre des Treibers. e = frisch gelesenes Pack-EEPROM.
 */
static int m5_laden_kern(struct max77759_fg_model *m, const struct m5_zelle *z,
			 const struct m5_eeprom *e)
{
	struct m5_abzug *vor = &m->vor, *nach = &m->nach;
	int ret, versuche, i;
	u16 data = 0;

	m->schritt = "Vorbereitung";
	m->ldmdl_ms = 0;
	if (!z->modell_ok || !z->params_ok)
		return -ENODATA;

	m5_abzug(m, vor);
	m5_abzug_melden(m, "laden, vorher", vor);

	/* Lernwerte nur beim ersten Laden seit dem Start (model_state_valid) */
	if (!m->zustand_gueltig)
		m5_lernwerte_einsetzen(m, z, e);

	/* FStat.DNR abwarten; Android lädt auch, wenn es stehen bleibt */
	m->schritt = "FStat.DNR";
	for (versuche = M5_DNR_VERSUCHE; versuche > 0; versuche--) {
		ret = m5_reg(m, M5_FSTAT, &data);
		if (ret == 0 && !(data & M5_FSTAT_DNR))
			break;
		msleep(M5_DNR_ABSTAND_MS);
	}
	dev_info(m->dev, "Akkumodell laden: FStat 0x%04x, DNR %s (Versuche übrig %d)\n",
		 data, versuche ? "gelöscht" : "STEHT NOCH", versuche);

	m->schritt = "LdMdl frei";
	ret = m5_reg(m, M5_CONFIG2, &data);
	if (ret == 0 && (data & M5_CONFIG2_LDMDL)) {
		dev_err(m->dev, "Akkumodell laden: Übernahme läuft schon (Config2 0x%04x)\n",
			data);
		return -EINVAL;
	}

	m->schritt = "Kennlinie";
	ret = m5_kennlinie_laden(m, z);
	if (ret < 0)
		return ret;

	do {
		msleep(M5_PARAM_WARTE_MS);

		m->schritt = "Parameter und LdMdl";
		ret = m5_parameter_und_ldmdl(m, z);
		if (ret < 0)
			return ret;

		m->schritt = "Plausibilität";
		ret = m5_plausibel(m);
		if (ret < 0) {
			m->load_retry++;
		} else {
			m->load_retry = 0;
			break;
		}
	} while (m->load_retry < M5_VERSUCHE);
	if (ret < 0)
		return ret;

	/* ab hier wie max1720x_model_work: Fehler werden nur gemeldet */
	m->zustand_gueltig = true;

	m->schritt = "POR löschen";
	m->por_fehler = m5_por_loeschen(m);
	dev_info(m->dev, "Akkumodell laden: Modell in Ordnung, POR gelöscht (%d)\n",
		 m->por_fehler);

	m->schritt = "Zyklen";
	m->zyklen_fehler = m5_zyklen_wiederherstellen(m, e);
	if (m->zyklen_fehler < 0)
		dev_err(m->dev, "Akkumodell laden: Zyklen nicht wiederhergestellt (%d)\n",
			m->zyklen_fehler);

	m->schritt = "fertig";
	m5_abzug(m, nach);
	for (i = 0; i < M5_P_ANZAHL; i++)
		dev_info(m->dev, "Akkumodell laden: %-10s 0x%02x: 0x%04x -> 0x%04x (Modell 0x%04x%s)\n",
			 m5_param_tab[i].name, m5_param_tab[i].reg,
			 vor->params[i], nach->params[i], m->params[i],
			 i == M5_P_IAVGEMPTY ? ", wird nicht geschrieben" :
			 m->params[i] != z->params[i] ? ", Lernwert" : "");
	m5_abzug_melden(m, "laden, nachher", nach);

	return 0;
}

/* Warum laden gerade nicht darf; reine Rechnung (KUnit) */
enum m5_sperre {
	M5_FREI,
	M5_SPERRE_GELADEN,
	M5_SPERRE_SOC_TIEF,
	M5_SPERRE_SOC_HOCH,
	M5_SPERRE_LADER,
};

/* Akkustrom in µA: 1,5625 µV / Rsense je Schritt, positiv = lädt */
static int m5_strom_ua(u16 reg, unsigned int r_sns)
{
	if (!r_sns)
		return 0;

	return div_s64((s64)(s16)reg * 1562500, r_sns);
}

static enum m5_sperre m5_laden_sperre(enum m5_urteil urteil, u16 repsoc,
				      u16 vfsoc, int strom_ua, bool erzwingen)
{
	if (erzwingen)
		return M5_FREI;
	if (urteil == M5_URTEIL_IN_ORDNUNG)
		return M5_SPERRE_GELADEN;
	if (repsoc < (M5_LADEN_SOC_MIN << 8) || vfsoc < (M5_LADEN_SOC_MIN << 8))
		return M5_SPERRE_SOC_TIEF;
	if (repsoc > (M5_LADEN_SOC_MAX << 8) || vfsoc > (M5_LADEN_SOC_MAX << 8))
		return M5_SPERRE_SOC_HOCH;
	if (strom_ua > M5_LADEN_STROM_MAX_UA)
		return M5_SPERRE_LADER;
	return M5_FREI;
}

static const char *m5_sperre_text(enum m5_sperre s)
{
	switch (s) {
	case M5_FREI:
		return "frei";
	case M5_SPERRE_GELADEN:
		return "gesperrt: Modell steht schon im Chip (POR gelöscht, Version stimmt)";
	case M5_SPERRE_SOC_TIEF:
		return "gesperrt: RepSOC oder VFSOC unter 40 %";
	case M5_SPERRE_SOC_HOCH:
		return "gesperrt: RepSOC oder VFSOC über 80 %";
	case M5_SPERRE_LADER:
		return "gesperrt: Akku wird geladen (Strom über +50 mA), Lader ausschalten";
	}
	return "?";
}

/* Bedingungen jetzt; Aufrufer hält m->lock */
static int m5_laden_bedingung(struct max77759_fg_model *m,
			      const struct m5_zelle *z, enum m5_sperre *sperre,
			      u16 *repsoc, u16 *vfsoc, int *strom_ua)
{
	u16 status, talrt, strom;
	int ret;

	ret = m5_reg(m, M5_STATUS, &status);
	if (!ret)
		ret = m5_reg(m, M5_TALRTTH, &talrt);
	if (!ret)
		ret = m5_reg(m, M5_REPSOC, repsoc);
	if (!ret)
		ret = m5_reg(m, M5_VFSOC, vfsoc);
	if (!ret)
		ret = m5_reg(m, M5_CURRENT, &strom);
	if (ret)
		return ret;

	*strom_ua = m5_strom_ua(strom, m->r_sns);
	*sperre = m5_laden_sperre(m5_urteil(true, status, talrt, z->version),
				  *repsoc, *vfsoc, *strom_ua, laden_erzwingen);
	return 0;
}

static void m5_wirt_sperren(struct max77759_fg_model *m)
{
	if (m->wirt.sperre)
		mutex_lock(m->wirt.sperre);
}

static void m5_wirt_freigeben(struct max77759_fg_model *m)
{
	if (m->wirt.sperre)
		mutex_unlock(m->wirt.sperre);
}

static void m5_ergebnis_start(struct m5_ergebnis *e)
{
	e->versucht = true;
	e->zeit = ktime_get_real_seconds();
	e->boot_s = ktime_get_boottime_seconds();
	e->anzahl++;
}

/* Androids sync_model, einmal je Aufruf */
static int m5_laden(struct max77759_fg_model *m)
{
	struct m5_eeprom eeprom = {};
	const struct m5_zelle *z;
	enum m5_sperre sperre;
	u16 repsoc, vfsoc;
	ktime_t t0;
	int strom_ua, ret;

	if (m->stufe < MAX77759_FG_MODELL_LESEN)
		return -EPERM;

	__pm_stay_awake(m->ws);
	eeprom.fehler = m5_eeprom_lesen(m->dev, &eeprom);

	mutex_lock(&m->lock);
	z = m5_zelle(m);
	if (!m->fertig) {
		ret = -EAGAIN;
		goto aus;
	}
	if (!z || !z->modell_ok || !z->params_ok) {
		dev_warn(m->dev, "Akkumodell laden: keine Zelle mit Modelldaten\n");
		ret = -ENODEV;
		goto aus;
	}

	ret = m5_laden_bedingung(m, z, &sperre, &repsoc, &vfsoc, &strom_ua);
	if (ret)
		goto aus;
	dev_info(m->dev, "Akkumodell laden: Zelle %s, RepSOC %u %%, VFSOC %u %%, Strom %d mA, laden_erzwingen=%d: %s\n",
		 z->name, repsoc >> 8, vfsoc >> 8, strom_ua / 1000,
		 laden_erzwingen, m5_sperre_text(sperre));
	if (sperre != M5_FREI) {
		ret = -EBUSY;
		goto aus;
	}

	/* Android lüde mit den Startwerten; von Hand nur mit lesbarem EEPROM */
	if (eeprom.fehler && !laden_erzwingen) {
		dev_warn(m->dev, "Akkumodell laden: gesperrt: Pack-EEPROM nicht lesbar (%d), Lernwerte und Zyklen fehlten\n",
			 eeprom.fehler);
		ret = -EIO;
		goto aus;
	}
	if (!eeprom.fehler)
		m->eeprom = eeprom;

	m5_ergebnis_start(&m->laden);
	t0 = ktime_get();
	m5_wirt_sperren(m);
	ret = m5_laden_kern(m, z, &eeprom);
	if (!ret && m->wirt.chip_neu)
		m->wirt.chip_neu(m->wirt.ctx, true);
	m5_wirt_freigeben(m);
	m->laden.dauer_ms = ktime_ms_delta(ktime_get(), t0);
	m->laden.fehler = ret;
	m->laden.schritt = m->schritt;
	m->laden.ok = !ret;
	if (ret)
		dev_err(m->dev, "Akkumodell laden: GESCHEITERT bei \"%s\" (%d) nach %u ms; POR bleibt stehen\n",
			m->schritt, ret, m->laden.dauer_ms);
	else
		dev_info(m->dev, "Akkumodell laden: fertig in %u ms (LdMdl %u ms), Zelle %s, Version %d, Lernwerte %s\n",
			 m->laden.dauer_ms, m->ldmdl_ms, z->name, z->version,
			 m->gmsr_eingesetzt ? "aus der GMSR" : "aus dem Gerätebaum");
aus:
	mutex_unlock(&m->lock);
	if (!ret && m->wirt.geaendert)
		m->wirt.geaendert(m->wirt.ctx);
	__pm_relax(m->ws);
	return ret;
}

/*
 * Rückweg: Androids max1720x_full_reset (0x60 = 0x000F, 150 ms). Der Chip
 * steht danach auf seinen Einschaltwerten und meldet POR, wie nach jedem
 * Start; Android lüde jetzt das Modell. Danach FStat.DNR abwarten wie vor
 * dem Laden und den Treiber Kapazität und Alarme neu einrichten lassen.
 */
static int m5_zuruecksetzen(struct max77759_fg_model *m)
{
	u16 status = 0, fstat = 0;
	int versuche, ret;
	ktime_t t0;

	if (m->stufe < MAX77759_FG_MODELL_LESEN)
		return -EPERM;

	__pm_stay_awake(m->ws);
	mutex_lock(&m->lock);
	m5_ergebnis_start(&m->reset);
	t0 = ktime_get();
	m5_wirt_sperren(m);

	m5_abzug(m, &m->vor);
	m5_abzug_melden(m, "zurücksetzen, vorher", &m->vor);

	m->schritt = "Reset-Befehl";
	ret = m5_schreiben(m, M5_COMMAND, M5_COMMAND_HARDWARE_RESET);
	if (ret)
		dev_warn(m->dev, "Akkumodell zurücksetzen: Befehl 0x%04x nach 0x%02x meldet %d\n",
			 M5_COMMAND_HARDWARE_RESET, M5_COMMAND, ret);
	msleep(M5_TPOR_MS);

	m->schritt = "POR";
	ret = m5_reg(m, M5_STATUS, &status);
	if (!ret && !(status & M5_STATUS_POR))
		ret = -EIO;
	if (ret) {
		dev_err(m->dev, "Akkumodell zurücksetzen: kein POR nach dem Reset (Status 0x%04x, %d)\n",
			status, ret);
		goto aus;
	}

	m->schritt = "FStat.DNR";
	for (versuche = M5_DNR_VERSUCHE; versuche > 0; versuche--) {
		ret = m5_reg(m, M5_FSTAT, &fstat);
		if (ret == 0 && !(fstat & M5_FSTAT_DNR))
			break;
		msleep(M5_DNR_ABSTAND_MS);
	}
	dev_info(m->dev, "Akkumodell zurücksetzen: Status 0x%04x (POR), FStat 0x%04x, DNR %s\n",
		 status, fstat, versuche ? "gelöscht" : "STEHT NOCH");
	ret = 0;

	m->zustand_gueltig = false;
	m->load_retry = 0;
	m->laden.ok = false;
	if (m->wirt.chip_neu)
		m->wirt.chip_neu(m->wirt.ctx, false);
	m->schritt = "fertig";
	m5_abzug(m, &m->nach);
	m5_abzug_melden(m, "zurücksetzen, nachher", &m->nach);
aus:
	m5_wirt_freigeben(m);
	m->reset.dauer_ms = ktime_ms_delta(ktime_get(), t0);
	m->reset.fehler = ret;
	m->reset.schritt = m->schritt;
	m->reset.ok = !ret;
	mutex_unlock(&m->lock);
	if (!ret && m->wirt.geaendert)
		m->wirt.geaendert(m->wirt.ctx);
	__pm_relax(m->ws);
	return ret;
}

/**
 * max77759_fg_model_im_chip - steht Androids Akkumodell im Messchip?
 * @map: Regmap des Messchips
 *
 * POR gelöscht, eine Modellversion im oberen Byte von TAlrtTh (Einschaltwert
 * 0x7F) und die Taktperiode des Modells (0x2D00, Einschaltwert 0x1680).
 */
bool max77759_fg_model_im_chip(struct regmap *map)
{
	unsigned int status, talrt, period;

	if (regmap_read(map, M5_STATUS, &status) ||
	    regmap_read(map, M5_TALRTTH, &talrt) ||
	    regmap_read(map, M5_TASKPERIOD, &period))
		return false;

	return !(status & M5_STATUS_POR) &&
	       m5_version_aus_talrt(talrt) != M5_VERSION_EINSCHALT &&
	       period == M5_TASKPERIOD_351MS;
}
EXPORT_SYMBOL_GPL(max77759_fg_model_im_chip);

static void m5_ergebnis_zeigen(struct seq_file *s, const char *was,
			       const struct m5_ergebnis *e)
{
	if (!e->versucht) {
		seq_printf(s, "%s: seit dem Start nicht versucht\n", was);
		return;
	}
	seq_printf(s, "%s: %s, %ptTs UTC (%lld s seit dem Start), Dauer %u ms, Versuche %u",
		   was, e->ok ? "ja" : "NEIN", &e->zeit, e->boot_s,
		   e->dauer_ms, e->anzahl);
	if (e->fehler)
		seq_printf(s, ", Fehler %d bei \"%s\"", e->fehler, e->schritt);
	seq_putc(s, '\n');
}

static int m5_laden_show(struct seq_file *s, void *unused)
{
	struct max77759_fg_model *m = s->private;
	const struct m5_zelle *z;
	enum m5_sperre sperre;
	u16 repsoc, vfsoc;
	int strom_ua, ret;

	seq_puts(s, "echo 1 = Modell einmal laden wie Android (Schritt 3)\n");
	seq_printf(s, "Bedingungen: RepSOC und VFSOC %d-%d %%, Akkustrom höchstens +%d mA (Lader aus); /sys/module/max77759_fg_model/parameters/laden_erzwingen=%d\n",
		   M5_LADEN_SOC_MIN, M5_LADEN_SOC_MAX,
		   M5_LADEN_STROM_MAX_UA / 1000, laden_erzwingen);

	mutex_lock(&m->lock);
	z = m5_zelle(m);
	if (!m->fertig) {
		seq_puts(s, "Jetzt: gesperrt: Erkennung läuft noch\n");
	} else if (!z || !z->modell_ok || !z->params_ok) {
		seq_puts(s, "Jetzt: gesperrt: keine Zelle mit Modelldaten\n");
	} else {
		ret = m5_laden_bedingung(m, z, &sperre, &repsoc, &vfsoc,
					 &strom_ua);
		if (ret)
			seq_printf(s, "Jetzt: Chip nicht lesbar (%d)\n", ret);
		else
			seq_printf(s, "Jetzt: RepSOC %u %%, VFSOC %u %%, Strom %d mA -> %s\n",
				   repsoc >> 8, vfsoc >> 8, strom_ua / 1000,
				   m5_sperre_text(sperre));
	}
	m5_ergebnis_zeigen(s, "Geladen", &m->laden);
	mutex_unlock(&m->lock);
	return 0;
}

static int m5_eins_lesen(const char __user *buf, size_t count)
{
	bool an;
	int ret;

	ret = kstrtobool_from_user(buf, count, &an);
	if (ret)
		return ret;
	return an ? 0 : -EINVAL;
}

static ssize_t m5_laden_write(struct file *file, const char __user *buf,
			      size_t count, loff_t *ppos)
{
	struct max77759_fg_model *m =
		((struct seq_file *)file->private_data)->private;
	int ret;

	ret = m5_eins_lesen(buf, count);
	if (!ret)
		ret = m5_laden(m);
	return ret ? ret : count;
}
DEFINE_SHOW_STORE_ATTRIBUTE(m5_laden);

static int m5_zuruecksetzen_show(struct seq_file *s, void *unused)
{
	struct max77759_fg_model *m = s->private;

	seq_puts(s, "echo 1 = Chip-Reset wie Android (0x60 = 0x000F, 150 ms): Einschaltwerte, POR, Modell weg; danach Kapazität und Alarme wie beim Start\n");
	mutex_lock(&m->lock);
	m5_ergebnis_zeigen(s, "Zurückgesetzt", &m->reset);
	mutex_unlock(&m->lock);
	return 0;
}

static ssize_t m5_zuruecksetzen_write(struct file *file,
				      const char __user *buf, size_t count,
				      loff_t *ppos)
{
	struct max77759_fg_model *m =
		((struct seq_file *)file->private_data)->private;
	int ret;

	ret = m5_eins_lesen(buf, count);
	if (!ret)
		ret = m5_zuruecksetzen(m);
	return ret ? ret : count;
}
DEFINE_SHOW_STORE_ATTRIBUTE(m5_zuruecksetzen);

static void m5_ws_weg(void *data)
{
	wakeup_source_unregister(data);
}

static void m5_debugfs_weg(void *data)
{
	debugfs_remove_recursive(data);
}

/* ---- Anbindung --------------------------------------------------------- */

/**
 * max77759_fg_model_probe - Akkumodell des MAX77759-Messchips einrichten
 * @dev: Gerät des Messchips (mit of_node)
 * @map: Regmap des Messchips
 * @r_sns: Messwiderstand in µΩ
 * @stufe: Schalter gs101_modell (MAX77759_FG_MODELL_*)
 * @batt_id_zwang: Schalter gs101_batt_id, < 0 = aus dem EEPROM
 *
 * @wirt: Sperre und Rückrufe des Treibers, NULL = keine
 *
 * Liest und erkennt nur; geladen wird von Hand über debugfs. Fehler hier
 * dürfen den Messchip nicht aufhalten, der Aufrufer wertet den Rückgabewert
 * nur als Meldung.
 */
int max77759_fg_model_probe(struct device *dev, struct regmap *map,
			    unsigned int r_sns, int stufe, int batt_id_zwang,
			    const struct max77759_fg_model_wirt *wirt)
{
	struct max77759_fg_model *m;
	struct dentry *dir;
	int ret;

	if (stufe <= MAX77759_FG_MODELL_AUS || !dev->of_node)
		return 0;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;

	m->dev = dev;
	m->map = map;
	m->r_sns = r_sns;
	m->stufe = stufe;
	m->batt_id_zwang = batt_id_zwang;
	m->batt_id = -1;
	m->zelle = -1;
	if (wirt)
		m->wirt = *wirt;

	m->ws = wakeup_source_register(dev, "max77759-fg-modell");
	if (!m->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, m5_ws_weg, m->ws);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &m->lock);
	if (ret)
		return ret;

	crc8_populate_msb(m5_crc8_tab, M5_CRC8_POLYNOM);

	ret = m5_dt_einlesen(m);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &m->work, m5_erkennen);
	if (ret)
		return ret;

	dir = debugfs_create_dir("max77759-fg", NULL);
	debugfs_create_file("modell", 0400, dir, m, &m5_modell_fops);
	debugfs_create_file("gmsr", 0400, dir, m, &m5_gmsr_fops);
	debugfs_create_file("vergleich", 0400, dir, m, &m5_vergleich_fops);
	debugfs_create_file("laden", 0600, dir, m, &m5_laden_fops);
	debugfs_create_file("zuruecksetzen", 0600, dir, m,
			    &m5_zuruecksetzen_fops);
	ret = devm_add_action_or_reset(dev, m5_debugfs_weg, dir);
	if (ret)
		return ret;

	queue_delayed_work(system_freezable_wq, &m->work, 0);

	return 0;
}
EXPORT_SYMBOL_GPL(max77759_fg_model_probe);

#ifdef CONFIG_BATTERY_MAX77759_FG_MODEL_KUNIT_TEST
#include "max77759_fg_model_test.c"
#endif

MODULE_DESCRIPTION("MAX77759 Fuel Gauge: Akkumodell wie Android");
MODULE_LICENSE("GPL");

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
 * lesen und prüfen, Vergleich mit dem Chip in debugfs. Diese Datei
 * schreibt weder in den Messchip noch ins EEPROM.
 */

#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "max77759_fg_model.h"

/* Register, Namen wie Androids max_m5_reg.h */
#define M5_STATUS		0x00
#define M5_STATUS_POR		BIT(1)
#define M5_TALRTTH		0x02	/* oberes Byte: Modellversion */
#define M5_REPSOC		0x06
#define M5_CYCLES		0x17
#define M5_TASKPERIOD		0x3C
#define M5_CV_MIXCAP		0xB6
#define M5_CV_HALFTIME		0xB7
#define M5_VFSOC		0xFF

#define M5_TASKPERIOD_175MS	0x1680
#define M5_TASKPERIOD_351MS	0x2D00

#define M5_MODELL_START		0x80
#define M5_MODELL_WOERTER	48
#define M5_VERSION_UNGUELTIG	(-1)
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

struct max77759_fg_model {
	struct device *dev;
	struct regmap *map;
	unsigned int r_sns;
	int stufe;
	int batt_id_zwang;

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
			 "Akkumodell: Zelle %s (ID %d, %s), Version Chip %d / Soll %d, Status 0x%04x: %s; GMSR %s; nur lesend (Schritt 2)\n",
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

	seq_puts(s, "Schritt 2 (r297): nur lesend, kein Schreiben in Messchip oder EEPROM\n");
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
	seq_puts(s, "Laden: gesperrt (folgt mit Schritt 3)\n");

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

/* Vorbereitet für Schritt 3 (Androids sync_model); in r297 gesperrt */
static int m5_laden_show(struct seq_file *s, void *unused)
{
	seq_puts(s, "gesperrt: das Laden des Modells folgt mit Schritt 3 (Schreiben gibt -EPERM)\n");
	return 0;
}

static ssize_t m5_laden_write(struct file *file, const char __user *buf,
			      size_t count, loff_t *ppos)
{
	return -EPERM;
}
DEFINE_SHOW_STORE_ATTRIBUTE(m5_laden);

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
 * Schritt 2: nur lesend. Fehler hier dürfen den Messchip nicht aufhalten,
 * der Aufrufer wertet den Rückgabewert nur als Meldung.
 */
int max77759_fg_model_probe(struct device *dev, struct regmap *map,
			    unsigned int r_sns, int stufe, int batt_id_zwang)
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

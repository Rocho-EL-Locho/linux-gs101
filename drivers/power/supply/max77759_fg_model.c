// SPDX-License-Identifier: GPL-2.0
/*
 * MAX77759 fuel gauge (Maxim "M5"): battery model as on Android (local, Pixel 6).
 *
 * Based on Google's max_m5.c, max1720x_battery.c and google_eeprom.c
 * (kernel/google-modules/bms). Plan: Pixel6 repo,
 * docs/e/2026-12-14-akkumodell-portierungsplan.md.
 *
 * Step 2: model data from the device tree, cell detection via the pack
 * EEPROM (BRID), read and check the saved learned values (GMSR) and cycle
 * count (CNHS), comparison with the chip in debugfs.
 *
 * Step 3: Android's load path (max_m5_load_gauge_model including
 * max1720x_model_load/-_work), manually via debugfs "laden", and the
 * chip reset as the way back ("zuruecksetzen").
 *
 * Steps 4 to 6 (gs101_modell=2): automatic as on Android. At start
 * max1720x_init_chip/-_init_max_m5 (version and state check, chip reset
 * on wrong version), load on POR from a work item with retry after
 * 60 s (max1720x_model_work), 1 % report via dSOCi, FilterCfg by
 * temperature, cycle counter (CNHS) and learned values (GMSR) into the pack
 * EEPROM (max1720x_update_cycle_count, -_set_next_update,
 * max_m5_save_state_data). Only m5_eeprom_schreiben writes to the EEPROM,
 * and only these two cells.
 */

#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/bitops.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/ktime.h>
#include <linux/kstrtox.h>
#include <linux/math.h>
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
#define M5_STATUS_DSOCI		BIT(7)
#define M5_STATUS_VMN		BIT(8)
#define M5_STATUS_TMN		BIT(9)
#define M5_STATUS_SMN		BIT(10)
#define M5_STATUS_BI		BIT(11)
#define M5_STATUS_VMX		BIT(12)
#define M5_STATUS_TMX		BIT(13)
#define M5_STATUS_SMX		BIT(14)
#define M5_STATUS_BR		BIT(15)
#define M5_TALRTTH		0x02	/* oberes Byte: Modellversion */
#define M5_SALRTTH		0x03
#define M5_SALRT_AUS		0xFF00	/* Einschaltwert: kein SOC-Alarm */
#define M5_REPCAP		0x05
#define M5_REPSOC		0x06
#define M5_VCELL		0x09
#define M5_CURRENT		0x0A
#define M5_CYCLES		0x17
#define M5_CONFIG		0x1D
#define M5_CONFIG_AEN		BIT(2)
#define M5_CONFIG_TEN		BIT(9)
#define M5_CONFIG_VS		BIT(12)
#define M5_CONFIG_TS		BIT(13)
#define M5_CONFIG_SS		BIT(14)
#define M5_LEARNCFG		0x28
#define M5_LEARNCFG_RC_VER	BIT(3)
#define M5_LEARNCFG_RC1		0
#define M5_FILTERCFG		0x29
#define M5_FULLCAPNOM		0x23
#define M5_FULLCAPREP		0x35
#define M5_TASKPERIOD		0x3C
#define M5_FSTAT		0x3D
#define M5_FSTAT_DNR		BIT(0)
#define M5_VFSOC0		0x48
#define M5_CONFIG2		0xBB
#define M5_CONFIG2_LDMDL	BIT(5)
#define M5_CONFIG2_DSOCEN	BIT(7)
#define M5_CV_MIXCAP		0xB6
#define M5_CV_HALFTIME		0xB7
#define M5_VFSOC		0xFF

#define M5_TASKPERIOD_175MS	0x1680
#define M5_TASKPERIOD_351MS	0x2D00

#define M5_MODELL_START		0x80
#define M5_MODELL_WOERTER	48
#define M5_MODELL_GESPERRT	0xFFFF	/* this is how the locked area reads */
#define M5_VERSION_UNGUELTIG	(-1)
#define M5_VERSION_EINSCHALT	0x7F	/* upper byte of TAlrtTh after POR */

/*
 * Register 0x60 (max_m5.h): 0x0080 enables the extra configuration, 0
 * locks it, 0x000F is the chip reset. Only write via these names.
 */
#define M5_COMMAND			0x60
#define M5_COMMAND_EXTRA_FREI		0x0080
#define M5_COMMAND_EXTRA_GESPERRT	0x0000
#define M5_COMMAND_HARDWARE_RESET	0x000F

/* Unlock the curve: 0x62 = 0x0059 and 0x63 = 0x00C4 in one transfer */
#define M5_MLOCK		0x62
#define M5_MLOCK_FREI1		0x0059
#define M5_MLOCK_FREI2		0x00C4
#define M5_MLOCK_GESPERRT	0x0000

#define M5_CV_HALFTIME_WERT	0x0600

/* Delays and retries as on Android */
#define M5_VERSUCHE		3	/* MAX_M5_RETRY_TIMES, Kennlinie, WRITE_VERIFY */
#define M5_WARTE_VERIFY_US	10000	/* WAIT_VERIFY */
#define M5_DNR_VERSUCHE		20
#define M5_DNR_ABSTAND_MS	50
#define M5_PARAM_WARTE_MS	500
#define M5_LDMDL_VERSUCHE	20
#define M5_LDMDL_ABSTAND_MS	50
#define M5_TPOR_MS		150	/* MAX17X0X_TPOR_MS */

/* Conditions for manual loading (plan, step 3) */
#define M5_LADEN_SOC_MIN	40
#define M5_LADEN_SOC_MAX	80
#define M5_LADEN_STROM_MAX_UA	50000
#define M5_CGAIN_RESET		0x0400
#define M5_CAP_MAX_RATIO	110
#define M5_CRC8_POLYNOM		0x07	/* x^8 + x^2 + x + 1 */

/* Pack EEPROM, cells in the device tree (google_eeprom.c: 0x17/1, 0x42/23, 0x5A/2) */
#define M5_GMSR_LAENGE		23
#define M5_CNHS_LEER		0xFFFF
#define M5_CNHS_UEBERLAUF	BIT(15)
#define M5_CNHS_UEBERLAUF_ZYKLEN 655

/*
 * Only these two cells are writable, at Android's fixed addresses
 * (google_eeprom.c). If the device tree differs, nothing is written.
 */
#define M5_EE_GMSR_ADR		0x42
#define M5_EE_CNHS_ADR		0x5A
#define M5_CNHS_LAENGE		2
#define M5_EE_BYTE_WARTE_MS	1	/* BATT_WAIT_INTERNAL_WRITE_MS */

/* Android's model_reload: -1 off, 0 idle, from 1 request or number of attempts */
#define M5_RELOAD_AUS		(-1)
#define M5_RELOAD_RUHE		0
#define M5_RELOAD_ANFRAGE	1
#define M5_NEULADEN_MS		60000
/* GMSR alle 64 Schritte des Zyklenregisters = 0,64 Zyklen */
#define M5_SICHERN_SCHRITT	BIT(6)
#define M5_BATT_ID_STANDARD	0	/* DEFAULT_BATTERY_ID */
#define M5_BATT_ID_ATTRAPPE	170	/* DUMMY_BATTERY_ID */

#define M5_OFFEN_POR		0
#define M5_OFFEN_DSOCI		1

#define M5_EEPROM_VERSUCHE	60
#define M5_EEPROM_ABSTAND_MS	1000
#define M5_EEPROM_ABSTAND_LANG_MS	10000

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
	int n_params;		/* 27 or 28 */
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
	M5_URTEIL_KEIN_MODELL,	/* no matching cell: Android never loads */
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
	int fehler;		/* 0 or -errno of the last read */
	u32 brid_adr, gmsr_adr, cnhs_adr;
	u8 brid;
	u8 gmsr[M5_GMSR_LAENGE];
	u16 cnhs;
};

/* Chip state before and after loading or resetting */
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

/* Protokoll der Schreibzugriffe aufs Pack-EEPROM */
struct m5_sicher_prot {
	unsigned int gmsr_n, gmsr_fehler, cnhs_n, cnhs_fehler, ausgelassen;
	int gmsr_ret, cnhs_ret;
	time64_t gmsr_zeit, cnhs_zeit;
	u8 gmsr_alt[M5_GMSR_LAENGE], gmsr_neu[M5_GMSR_LAENGE];
	u16 cnhs_alt, cnhs_neu;
};

struct max77759_fg_model {
	struct device *dev;
	struct regmap *map;
	unsigned int r_sns;
	int stufe;
	int batt_id_zwang;
	struct max77759_fg_model_wirt wirt;
	struct wakeup_source *ws, *ws_status;

	/*
	 * Automatic as on Android (under lock, names as in max1720x_chip):
	 * selbst = level 2 with cell and model data.
	 */
	bool selbst;
	bool por;
	bool model_ok;
	bool cycle_reg_ok;
	int model_reload;
	int model_next_update;
	u16 eeprom_cycle;
	int cycle_count, cycle_count_offset;
	u16 cycles, cv_mixcap, halftime;	/* max_m5_model_read_state */
	struct delayed_work model_work;
	struct work_struct status_work;
	unsigned long status_offen;
	u16 filtercfg_jetzt;	/* under wirt.sperre; 0 = never written */
	struct m5_sicher_prot sicher;
	u8 *ee_test;		/* KUnit only: image instead of nvmem */
	int ee_test_n;

	/* Loading (under lock): working values like m5_data->parameters */
	u16 params[M5_P_ANZAHL];
	bool zustand_gueltig;	/* Androids model_state_valid */
	bool gmsr_eingesetzt;
	const char *lernquelle;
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
	int versuche_eeprom;
	bool fertig;
	enum m5_quelle quelle;
	int batt_id;
	int zelle;		/* Index in zellen[] oder -1 */
	struct m5_eeprom eeprom;
};

DECLARE_CRC8_TABLE(m5_crc8_tab);

static void m5_ergebnis_zeigen(struct seq_file *s, const char *was,
			       const struct m5_ergebnis *e);

/* tests only: skip the charge level and charger conditions of "laden" */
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
 * max_m5_check_state_data, then the CRC as in max_m5_load_state_data
 * (same order as there). designcap = DesignCap of the selected model.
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
 * dQacc, which Android computes after inserting the learned values
 * (max_m5_load_state_data, b/278492168). false = Android keeps the DT value.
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

/* max1720x_find_batt_node: comparison verbatim as there */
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

/* max_m5_period2caplsb: 351 ms -> step counts double */
static int m5_cap_lsb(u16 taskperiod)
{
	if (taskperiod == M5_TASKPERIOD_351MS)
		return 1;
	if (taskperiod == M5_TASKPERIOD_175MS)
		return 0;
	return -EINVAL;
}

/*
 * Capacity register in µAh: 5 µVh/Rsense per step at 175 ms, scaled with
 * the clock period (same calculation as max17042_battery.c; for
 * 0x1680/0x2D00 equal to Android's factor 1/2).
 */
static u32 m5_cap_uah(u16 reg, u16 taskperiod, unsigned int r_sns)
{
	if (!r_sns)
		return 0;

	return mul_u64_u32_div((u64)reg * 5000000, taskperiod,
			       r_sns * M5_TASKPERIOD_175MS);
}

/* CNHS: half the register value, bit 15 = overflow (+655 cycles); in hundredths */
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
 * What Android would do at start: max1720x_init_chip/max1720x_init_max_m5
 * and max_m5_fg_model_check_version. The state check on a matching
 * version (max_m5_model_check_state, Config.TEN) follows with step 4.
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

/*
 * max1720x_fg_irq_thread_fn: value Android writes back to STATUS after
 * reading. Only dSOCi and the alerts that stay latched according to Config
 * (VS/TS/SS) are cleared; all other set bits, including POR, are written
 * back as 1. POR is only cleared by a successful load.
 */
u16 max77759_fg_model_status_clr(u16 status, u16 config)
{
	u16 clr = status;

	clr &= ~M5_STATUS_DSOCI;
	if (config & M5_CONFIG_VS)
		clr &= ~(M5_STATUS_VMN | M5_STATUS_VMX);
	if (config & M5_CONFIG_TS)
		clr &= ~(M5_STATUS_TMN | M5_STATUS_TMX);
	if (config & M5_CONFIG_SS)
		clr &= ~(M5_STATUS_SMN | M5_STATUS_SMX);

	return clr;
}
EXPORT_SYMBOL_GPL(max77759_fg_model_status_clr);

/*
 * max1720x_handle_update_filtercfg, temperatures in tenths of a degree: up
 * to the threshold the adjusted value applies, above it the default value.
 * As on Android, it is only written below the threshold or from threshold +
 * hysteresis; in between the last value stays. jetzt = 0: never written,
 * then always.
 */
static bool m5_filtercfg_wahl(int temp, int schwelle, int hysterese,
			      u16 standard, u16 angepasst, u16 jetzt, u16 *neu)
{
	u16 wert = temp <= schwelle ? angepasst : standard;

	if (wert == jetzt)
		return false;
	if (jetzt != 0 && temp >= schwelle && temp < schwelle + hysterese)
		return false;

	*neu = wert;
	return true;
}

/* max_m5_model_check_state: is the state from the chip usable? */
static int m5_zustand_pruefen(const u16 *params)
{
	if (params[M5_P_RCOMP0] == 0xFF)
		return -ERANGE;
	if (params[M5_P_TEMPCO] == 0xFFFF)
		return -ERANGE;
	if (params[M5_P_QRTABLE00] == 0xffff &&
	    params[M5_P_QRTABLE10] == 0xffff &&
	    params[M5_P_QRTABLE20] == 0xffff &&
	    params[M5_P_QRTABLE30] == 0xffff)
		return -EINVAL;

	return 0;
}

/* struct model_state_save with CRC8 over the first 22 bytes */
static void m5_gmsr_kodieren(struct m5_gmsr *g, u8 *roh)
{
	put_unaligned_le16(g->rcomp0, roh + 0);
	put_unaligned_le16(g->tempco, roh + 2);
	put_unaligned_le16(g->fullcaprep, roh + 4);
	put_unaligned_le16(g->cycles, roh + 6);
	put_unaligned_le16(g->fullcapnom, roh + 8);
	put_unaligned_le16(g->qrtable00, roh + 10);
	put_unaligned_le16(g->qrtable10, roh + 12);
	put_unaligned_le16(g->qrtable20, roh + 14);
	put_unaligned_le16(g->qrtable30, roh + 16);
	put_unaligned_le16(g->cv_mixcap, roh + 18);
	put_unaligned_le16(g->halftime, roh + 20);
	g->crc = m5_crc8(roh, M5_GMSR_LAENGE - 1);
	roh[M5_GMSR_LAENGE - 1] = g->crc;
}

/*
 * max1720x_save_battery_cycle: new CNHS value for the cycle register
 * (half value; if it is below the remembered one, the register overflowed
 * at 655.35 cycles: bit 15). false = nothing to write.
 */
static bool m5_cnhs_neu(u16 reg_cycle, u16 eeprom_cycle, u16 *neu)
{
	if (reg_cycle == 0)
		return false;

	reg_cycle /= 2;
	if (reg_cycle < eeprom_cycle)
		reg_cycle |= M5_CNHS_UEBERLAUF;
	if (reg_cycle <= eeprom_cycle)
		return false;

	*neu = reg_cycle;
	return true;
}

/* reg_to_cycles (M5: 1 Schritt = 1 % eines Zyklus) */
static int m5_zyklen_ganz(u16 reg_cycle, int versatz)
{
	return DIV_ROUND_CLOSEST((u32)reg_cycle, 100) + versatz;
}

/* max1720x_set_next_update: next boundary of 64 register steps */
static int m5_naechste_grenze(u16 reg_cycle)
{
	return (reg_cycle + M5_SICHERN_SCHRITT) & ~(M5_SICHERN_SCHRITT - 1);
}

/* The only areas of the pack EEPROM that are ever written */
static bool m5_eeprom_schreibbar(u32 adr, size_t len)
{
	return (adr == M5_EE_GMSR_ADR && len == M5_GMSR_LAENGE) ||
	       (adr == M5_EE_CNHS_ADR && len == M5_CNHS_LAENGE);
}

/* ---- Device tree ------------------------------------------------------- */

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

	/* Android: default 20, for raviole 0 = exact match */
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
 * Reads BRID, GMSR and CNHS from the pack EEPROM cells described in the
 * device tree. The reference is "nvmem"/"nvmem-names" (device), not
 * "nvmem-cells": the latter makes the EEPROM a supplier via fw_devlink,
 * and a failed EEPROM probe would then hold up the gauge forever.
 * Android falls back to battery ID 0 in that case; here the cell stays
 * unknown. -EPROBE_DEFER as long as at24 (module) is still missing.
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

static int m5_ee_lesen(struct max77759_fg_model *m, struct m5_eeprom *e)
{
	if (m->ee_test) {
		e->brid_adr = 0x17;
		e->gmsr_adr = M5_EE_GMSR_ADR;
		e->cnhs_adr = M5_EE_CNHS_ADR;
		e->brid = m->ee_test[e->brid_adr];
		memcpy(e->gmsr, m->ee_test + e->gmsr_adr, sizeof(e->gmsr));
		e->cnhs = get_unaligned_le16(m->ee_test + e->cnhs_adr);
		return 0;
	}

	return m5_eeprom_lesen(m->dev, e);
}

/*
 * The only write path to the pack EEPROM: only the whole GMSR or the whole
 * CNHS, byte by byte with 1 ms spacing like gbee_storage_write. The device
 * tree additionally limits at24 to the same areas (lokal,schreibbereiche).
 */
static int m5_eeprom_schreiben(struct max77759_fg_model *m, u32 adr,
			       const u8 *buf, size_t len)
{
	struct nvmem_device *nv;
	size_t i;
	int ret = 0;

	if (!m5_eeprom_schreibbar(adr, len)) {
		dev_err_ratelimited(m->dev, "Akkumodell: Schreiben ins Pack-EEPROM abgelehnt (0x%x, %zu Byte)\n",
				    adr, len);
		return -EPERM;
	}

	if (m->ee_test) {
		memcpy(m->ee_test + adr, buf, len);
		m->ee_test_n++;
		return 0;
	}

	nv = of_nvmem_device_get(m->dev->of_node, "pack");
	if (IS_ERR(nv))
		return PTR_ERR(nv);

	for (i = 0; i < len; i++) {
		u8 byte = buf[i];

		ret = nvmem_device_write(nv, adr + i, 1, &byte);
		if (ret < 0)
			break;
		ret = 0;
		msleep(M5_EE_BYTE_WARTE_MS);
	}

	nvmem_device_put(nv);
	return ret;
}

static int m5_speichern_stufe(const struct max77759_fg_model *m)
{
	return m->wirt.speichern ? READ_ONCE(*m->wirt.speichern) :
				   MAX77759_FG_SPEICHERN_NIE;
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

static int m5_start(struct max77759_fg_model *m);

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
	/*
	 * at24 is a module on the root file system, and an encrypted one waits
	 * for the PIN as long as the user takes. Only a battery ID set by hand
	 * can do without the EEPROM.
	 */
	if (ret == -EPROBE_DEFER &&
	    (++m->versuche_eeprom < M5_EEPROM_VERSUCHE || m->batt_id_zwang < 0)) {
		bool lang = m->versuche_eeprom >= M5_EEPROM_VERSUCHE;

		mutex_unlock(&m->lock);
		queue_delayed_work(system_freezable_wq, &m->work,
				   msecs_to_jiffies(lang ? M5_EEPROM_ABSTAND_LANG_MS :
							   M5_EEPROM_ABSTAND_MS));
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
			 "Akkumodell: Zelle %s (ID %d, %s), Version Chip %d / Soll %d, Status 0x%04x: %s; GMSR %s; %s\n",
			 z->name, m->batt_id, m5_quelle_text(m->quelle),
			 m5_version_aus_talrt(talrt), z->version, status,
			 m5_urteil_text(m5_urteil(true, status, talrt,
						  z->version)),
			 gmsr ? m5_gmsr_urteil_text(g) : "nicht geprüft",
			 m->stufe >= MAX77759_FG_MODELL_LADEN ?
			 "selbsttätig wie Android" : "Laden nur von Hand");
	}

	/* Android retries the start if the chip is not readable */
	if (m5_start(m) == -EAGAIN) {
		if (++m->versuche < M5_EEPROM_VERSUCHE) {
			m->fertig = false;
			mutex_unlock(&m->lock);
			queue_delayed_work(system_freezable_wq, &m->work,
					   msecs_to_jiffies(M5_EEPROM_ABSTAND_MS));
			return;
		}
		dev_err(m->dev, "Akkumodell: Start aufgegeben, Messchip wie Mainline\n");
		if (m->wirt.sperre)
			mutex_lock(m->wirt.sperre);
		if (m->wirt.chip_neu)
			m->wirt.chip_neu(m->wirt.ctx, MAX77759_FG_CHIP_RESET);
		if (m->wirt.sperre)
			mutex_unlock(m->wirt.sperre);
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

	seq_puts(s, "Schritte 4-6 (r299): gs101_modell=2 lädt selbsttätig wie Android; von Hand \"laden\", Rückweg \"zuruecksetzen\", EEPROM \"speichern\"\n");
	seq_printf(s, "Schalter: gs101_modell=%d gs101_batt_id=%d gs101_speichern=%d\n",
		   m->stufe, m->batt_id_zwang, m5_speichern_stufe(m));

	mutex_lock(&m->lock);

	if (!m->fertig) {
		seq_printf(s, "Erkennung: läuft (wartet auf das Pack-EEPROM, Versuch %d)\n",
			   m->versuche_eeprom);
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
			   m->lernquelle, m->ldmdl_ms, m->por_fehler,
			   m->zyklen_fehler);
	m5_ergebnis_zeigen(s, "Zurückgesetzt", &m->reset);
	if (!ret)
		seq_printf(s, "Modell im Chip (POR gelöscht, Version, TaskPeriod 0x2d00): %s\n",
			   max77759_fg_model_im_chip(m->map) ? "ja" : "nein");

	seq_printf(s, "Selbsttätig: %s; POR gemerkt %d, Modell in Ordnung %d, Neuladen %d (-1 aus, 0 Ruhe, ab 1 Versuche), Zustand gültig %d\n",
		   m->selbst ? "ja" : "nein", m->por, m->model_ok,
		   m->model_reload, m->zustand_gueltig);

	seq_printf(s, "maxim,batt-id-range-pct: %u\n", m->range_pct);
	if (m->filtercfg_ok)
		seq_printf(s, "FilterCfg nach Temperatur: bis %u,%u °C 0x%04x, sonst 0x%04x, Hysterese %u,%u K; zuletzt geschrieben 0x%04x (0 = noch nie)\n",
			   m->filtercfg_temp / 10, m->filtercfg_temp % 10,
			   m->filtercfg_angepasst, m->filtercfg_standard,
			   m->filtercfg_hysterese / 10,
			   m->filtercfg_hysterese % 10, m->filtercfg_jetzt);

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

/* Re-reads the EEPROM on every open */
static int m5_gmsr_show(struct seq_file *s, void *unused)
{
	struct max77759_fg_model *m = s->private;
	const struct m5_zelle *z;
	struct m5_eeprom eeprom = {}, *e = &eeprom;
	struct m5_gmsr g;
	u16 period = M5_TASKPERIOD_351MS, designcap = 0, dqacc;
	u32 hundertstel;
	int i, ret;

	ret = m5_ee_lesen(m, e);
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

/* GMSR value that replaces the DT value of parameter i when loading */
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
 * Chip vs. model (DT) vs. learned values (GMSR). Expected = GMSR where
 * Android inserts it when loading, otherwise the DT value. The locked
 * curve area 0x80-0xAF is not read.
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
 * max_m5_model_lock: 0x62 and 0x63 in ONE transfer, on the bus
 * 62 59 00 c4 00 (unlocked) or 62 00 00 00 00 (locked).
 */
static int m5_kennlinie_sperre(struct max77759_fg_model *m, bool sperren)
{
	__le16 code[2] = {
		cpu_to_le16(sperren ? M5_MLOCK_GESPERRT : M5_MLOCK_FREI1),
		cpu_to_le16(sperren ? M5_MLOCK_GESPERRT : M5_MLOCK_FREI2),
	};

	return regmap_raw_write(m->map, M5_MLOCK, code, sizeof(code));
}

/* max_m5_write_custom_model: 48 words from 0x80 as one block */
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
 * max_m5_update_custom_model. Deviation from Android: if all three
 * attempts fail, the area is locked again anyway (Android returns with
 * the area unlocked).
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

	/* lock and check: when locked the M5 returns 0xFFFF; not an error */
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

/* max_m5_update_custom_parameters, order verbatim */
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
 * max_m5_update_gauge_custom_parameters. Deviation from Android: msleep
 * instead of mdelay in the wait loop.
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

	/* TCurve, FilterCfg, CGain and the version are not part of the model */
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

	/* trigger the takeover */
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

/* max_m5_load_state_data: learned values from GMSR over the DT start values */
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
	m->lernquelle = "aus dem Gerätebaum";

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
	m->lernquelle = "aus der GMSR";
}

/* ---- Save state and cycles as on Android (steps 5 and 6) --------------- */

/* max_m5_model_read_state: learned values from the chip into the working values */
static int m5_zustand_lesen(struct max77759_fg_model *m)
{
	static const u8 welche[] = {
		M5_P_RCOMP0, M5_P_TEMPCO, M5_P_FULLCAPREP, M5_P_FULLCAPNOM,
		M5_P_QRTABLE00, M5_P_QRTABLE10, M5_P_QRTABLE20, M5_P_QRTABLE30,
		M5_P_CGAIN,
	};
	u16 wert[ARRAY_SIZE(welche)], cycles, cv_mixcap, halftime;
	int i, ret = 0;

	for (i = 0; !ret && i < ARRAY_SIZE(welche); i++)
		ret = m5_reg(m, m5_param_tab[welche[i]].reg, &wert[i]);
	if (!ret)
		ret = m5_reg(m, M5_CYCLES, &cycles);
	if (!ret)
		ret = m5_reg(m, M5_CV_MIXCAP, &cv_mixcap);
	if (!ret)
		ret = m5_reg(m, M5_CV_HALFTIME, &halftime);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(welche); i++)
		m->params[welche[i]] = wert[i];
	m->cycles = cycles;
	m->cv_mixcap = cv_mixcap;
	m->halftime = halftime;
	return 0;
}

/*
 * Write CNHS (gbms_storage_write(GBMS_TAG_CNHS)). Report the old content
 * first, read back afterwards (Android does not read back here).
 */
static int m5_cnhs_schreiben(struct max77759_fg_model *m, u16 neu)
{
	struct m5_sicher_prot *p = &m->sicher;
	struct m5_eeprom e = {};
	u8 roh[M5_CNHS_LAENGE];
	int ret;

	ret = m5_ee_lesen(m, &e);
	if (!ret && e.cnhs_adr != M5_EE_CNHS_ADR)
		ret = -EPERM;
	if (ret)
		goto aus;

	dev_info(m->dev, "Akkumodell sichern: CNHS 0x%02x alt 0x%04x, neu 0x%04x\n",
		 M5_EE_CNHS_ADR, e.cnhs, neu);
	p->cnhs_alt = e.cnhs;
	p->cnhs_neu = neu;

	put_unaligned_le16(neu, roh);
	ret = m5_eeprom_schreiben(m, M5_EE_CNHS_ADR, roh, sizeof(roh));
	if (!ret)
		ret = m5_ee_lesen(m, &e);
	if (!ret && e.cnhs != neu)
		ret = -EINVAL;
	if (!ret)
		m->eeprom = e;
aus:
	p->cnhs_ret = ret;
	p->cnhs_zeit = ktime_get_real_seconds();
	if (ret) {
		p->cnhs_fehler++;
		dev_err(m->dev, "Akkumodell sichern: CNHS nicht geschrieben (%d)\n",
			ret);
	} else {
		p->cnhs_n++;
	}
	return ret;
}

/*
 * max_m5_save_state_data: write the learned values (as read by
 * m5_zustand_lesen) with CRC8 into the GMSR and read back. Not in the RC1
 * state (b/213425610).
 */
static int m5_gmsr_sichern(struct max77759_fg_model *m)
{
	struct m5_sicher_prot *p = &m->sicher;
	struct m5_eeprom e = {};
	struct m5_gmsr g = {
		.rcomp0 = m->params[M5_P_RCOMP0],
		.tempco = m->params[M5_P_TEMPCO],
		.fullcaprep = m->params[M5_P_FULLCAPREP],
		.cycles = m->cycles,
		.fullcapnom = m->params[M5_P_FULLCAPNOM],
		.qrtable00 = m->params[M5_P_QRTABLE00],
		.qrtable10 = m->params[M5_P_QRTABLE10],
		.qrtable20 = m->params[M5_P_QRTABLE20],
		.qrtable30 = m->params[M5_P_QRTABLE30],
		.cv_mixcap = m->cv_mixcap,
		.halftime = m->halftime,
	};
	u8 neu[M5_GMSR_LAENGE];
	u16 learncfg;
	int ret;

	ret = m5_reg(m, M5_LEARNCFG, &learncfg);
	if (ret < 0)
		return ret;
	if ((learncfg & M5_LEARNCFG_RC_VER) == M5_LEARNCFG_RC1)
		return -EOPNOTSUPP;	/* Android: -ENOSYS */

	m5_gmsr_kodieren(&g, neu);

	ret = m5_ee_lesen(m, &e);
	if (!ret && e.gmsr_adr != M5_EE_GMSR_ADR)
		ret = -EPERM;
	if (ret)
		goto aus;

	dev_info(m->dev, "Akkumodell sichern: GMSR 0x%02x alt %*ph\n",
		 M5_EE_GMSR_ADR, M5_GMSR_LAENGE, e.gmsr);
	dev_info(m->dev, "Akkumodell sichern: GMSR 0x%02x neu %*ph (CRC8 0x%02x, Cycles 0x%04x)\n",
		 M5_EE_GMSR_ADR, M5_GMSR_LAENGE, neu, g.crc, g.cycles);
	memcpy(p->gmsr_alt, e.gmsr, sizeof(p->gmsr_alt));
	memcpy(p->gmsr_neu, neu, sizeof(p->gmsr_neu));

	ret = m5_eeprom_schreiben(m, M5_EE_GMSR_ADR, neu, sizeof(neu));
	if (!ret)
		ret = m5_ee_lesen(m, &e);
	if (!ret && memcmp(e.gmsr, neu, sizeof(neu)))
		ret = -EINVAL;
	if (!ret)
		m->eeprom = e;
aus:
	p->gmsr_ret = ret;
	p->gmsr_zeit = ktime_get_real_seconds();
	if (ret) {
		p->gmsr_fehler++;
		dev_err(m->dev, "Akkumodell sichern: GMSR nicht gesichert (%d)\n",
			ret);
	} else {
		p->gmsr_n++;
		dev_info(m->dev, "Akkumodell sichern: GMSR geschrieben, Zurücklesen gleich\n");
	}
	return ret;
}

/*
 * max1720x_set_next_update: read and check the state from the chip; from
 * the remembered boundary save it into the GMSR, then remember the next
 * boundary (64 steps of the cycle register). model_next_update = 0 (after a
 * start with the model in the chip) only sets the boundary. If
 * gs101_speichern is below 2, the boundary stays and the save is done later
 * as soon as the switch allows it. erzwingen: debugfs, without boundary and
 * switch level 2.
 */
static int m5_naechste_sicherung(struct max77759_fg_model *m, bool erzwingen)
{
	u16 reg_cycle;
	int rc;

	/* Android does not save when the battery ID is unclear */
	if (m->batt_id == M5_BATT_ID_STANDARD)
		return 0;

	rc = m5_reg(m, M5_CYCLES, &reg_cycle);
	if (rc < 0)
		return rc;

	if (!erzwingen && m->model_next_update &&
	    reg_cycle < m->model_next_update)
		return 0;

	rc = m5_zustand_lesen(m);
	if (rc == 0) {
		rc = m5_zustand_pruefen(m->params);
		if (rc < 0) {
			dev_warn(m->dev, "Akkumodell sichern: Zustand im Chip verdorben (%d), nicht gesichert\n",
				 rc);
			return -EINVAL;
		}
	}

	if (rc == 0 && (m->model_next_update || erzwingen)) {
		if (!erzwingen &&
		    m5_speichern_stufe(m) < MAX77759_FG_SPEICHERN_SELBST) {
			m->sicher.ausgelassen++;
			return 0;
		}
		rc = m5_gmsr_sichern(m);
	}
	if (rc == 0)
		m->model_next_update = m5_naechste_grenze(reg_cycle);

	return rc;
}

static int m5_zyklen_wiederherstellen(struct max77759_fg_model *m,
				      const struct m5_eeprom *e);

/*
 * max1720x_update_cycle_count, on every dSOCi: count cycles, update CNHS,
 * save the GMSR at the boundary. Not while POR is set (the register is
 * reset then).
 */
static int m5_zyklen_aktualisieren(struct max77759_fg_model *m)
{
	int cycle_count, ret;
	u16 reg_cycle, neu;

	if (m->por)
		return -ECANCELED;

	if (!m->cycle_reg_ok) {
		struct m5_eeprom e = {};

		e.fehler = m5_ee_lesen(m, &e);
		ret = m5_zyklen_wiederherstellen(m, &e);
		if (ret < 0)
			dev_err(m->dev, "Akkumodell: Zyklen nicht wiederhergestellt (%d)\n",
				ret);
		return ret;
	}

	ret = m5_reg(m, M5_CYCLES, &reg_cycle);
	if (ret < 0)
		return ret;

	cycle_count = m5_zyklen_ganz(reg_cycle, m->cycle_count_offset);
	if (cycle_count < m->cycle_count) {
		m->cycle_count_offset = M5_CNHS_UEBERLAUF_ZYKLEN;
		m->model_next_update = -1;
		dev_info(m->dev, "Akkumodell: Zyklen zuletzt %d, jetzt %d: Versatz %d\n",
			 m->cycle_count, cycle_count, m->cycle_count_offset);
	}

	if (m5_cnhs_neu(reg_cycle, m->eeprom_cycle, &neu)) {
		if (m5_speichern_stufe(m) < MAX77759_FG_SPEICHERN_SELBST)
			m->sicher.ausgelassen++;
		else if (!m5_cnhs_schreiben(m, neu))
			m->eeprom_cycle = neu;
	}

	WRITE_ONCE(m->cycle_count, cycle_count);

	if (m->model_ok && (int)reg_cycle >= m->model_next_update)
		m5_naechste_sicherung(m, false);

	return cycle_count;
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
 * max1720x_restore_battery_cycle: if CNHS * 2 is larger than the register
 * (after a chip reset), the value from the EEPROM goes into the register.
 * Empty CNHS: Android creates half the register value; here only if
 * gs101_speichern allows automatic writing.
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
		u16 halb = reg / 2;

		dev_info(m->dev, "Akkumodell: CNHS leer, Zyklenregister bleibt 0x%04x\n",
			 reg);
		if (m5_speichern_stufe(m) >= MAX77759_FG_SPEICHERN_SELBST &&
		    !m5_cnhs_schreiben(m, halb))
			m->eeprom_cycle = halb;
		m->cycle_reg_ok = true;
		return 0;
	}

	if (e->cnhs & M5_CNHS_UEBERLAUF)
		m->cycle_count_offset = M5_CNHS_UEBERLAUF_ZYKLEN;

	m->eeprom_cycle = e->cnhs;
	soll = e->cnhs << 1;
	dev_info(m->dev, "Akkumodell: Zyklen Register %u, CNHS %u (Überlauf %d), schreiben: %s\n",
		 reg, soll, !!(e->cnhs & M5_CNHS_UEBERLAUF),
		 soll > reg ? "ja" : "nein");
	if (soll > reg) {
		ret = m5_schreiben_pruefen(m, M5_CYCLES, soll);
		if (ret < 0)
			return ret;
	}

	m->cycle_reg_ok = true;
	m5_zyklen_aktualisieren(m);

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
 * max1720x_model_work/max1720x_model_load/max_m5_load_gauge_model: one
 * pass, without Android's retry after 60 s. The caller holds m->lock
 * and the driver's lock. e = freshly read pack EEPROM.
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

	/* Learned values only on the first load since start (model_state_valid) */
	if (!m->zustand_gueltig) {
		m5_lernwerte_einsetzen(m, z, e);
	} else {
		/* as on Android: the state last read from the chip */
		m->gmsr_eingesetzt = false;
		m->lernquelle = "wie zuletzt aus dem Chip gelesen";
	}

	/* wait for FStat.DNR; Android also loads if it stays set */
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

	/* from here as in max1720x_model_work: errors are only reported */
	m->zustand_gueltig = true;

	m->schritt = "POR löschen";
	m->por_fehler = m5_por_loeschen(m);
	if (!m->por_fehler)
		m->por = false;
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

/* Why loading is not allowed right now; pure calculation (KUnit) */
enum m5_sperre {
	M5_FREI,
	M5_SPERRE_GELADEN,
	M5_SPERRE_SOC_TIEF,
	M5_SPERRE_SOC_HOCH,
	M5_SPERRE_LADER,
};

/* Battery current in µA: 1.5625 µV / Rsense per step, positive = charging */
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

/* Current conditions; caller holds m->lock */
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

/* ---- Automatic as on Android (step 4) ---------------------------------- */

static void m5_chip_neu(struct max77759_fg_model *m, int zustand)
{
	if (m->wirt.chip_neu)
		m->wirt.chip_neu(m->wirt.ctx, zustand);
}

/*
 * 1 % report as on Android via dSOCi (Config2.DSOCEN and Config.AEN come
 * from the model). Android never writes SALRT, it holds the power-on value
 * 0xFF00 (off). Mainline wrote the register with +-1 % up to r298 and
 * the model survives reboots: back to the power-on value, otherwise there
 * would be two reports per percent.
 */
static int m5_dsoci_einrichten(struct max77759_fg_model *m)
{
	u16 salrt, config, config2;
	int ret;

	ret = m5_reg(m, M5_SALRTTH, &salrt);
	if (!ret && salrt != M5_SALRT_AUS) {
		ret = m5_schreiben(m, M5_SALRTTH, M5_SALRT_AUS);
		dev_info(m->dev, "Akkumodell: SALRT 0x%04x -> 0x%04x (aus wie Android, %d)\n",
			 salrt, M5_SALRT_AUS, ret);
	}
	if (!ret)
		ret = m5_reg(m, M5_CONFIG, &config);
	if (!ret)
		ret = m5_reg(m, M5_CONFIG2, &config2);
	if (ret) {
		dev_err(m->dev, "Akkumodell: dSOCi nicht geprüft (%d)\n", ret);
		return ret;
	}

	if (!(config2 & M5_CONFIG2_DSOCEN) || !(config & M5_CONFIG_AEN)) {
		dev_warn(m->dev, "Akkumodell: keine 1-%%-Meldung: Config 0x%04x (AEN %d), Config2 0x%04x (dSOCen %d)\n",
			 config, !!(config & M5_CONFIG_AEN), config2,
			 !!(config2 & M5_CONFIG2_DSOCEN));
		return -ENXIO;
	}

	return 0;
}

/* after a successful m5_laden_kern, under both locks (max1720x_model_work) */
static void m5_nach_laden(struct max77759_fg_model *m)
{
	u16 reg;

	/* Loading set FilterCfg to the model value: select again */
	m->filtercfg_jetzt = 0;

	if (m->selbst) {
		if (!m5_reg(m, M5_CYCLES, &reg)) {
			m->model_reload = M5_RELOAD_RUHE;
			WRITE_ONCE(m->model_ok, true);
			/* saved on the next dSOCi */
			m->model_next_update = reg > 0 ? reg - 1 : 0;
		}
		m5_dsoci_einrichten(m);
	}

	m5_chip_neu(m, MAX77759_FG_CHIP_MODELL);
}

/* max1720x_full_reset: the chip is at its power-on values afterwards */
static int m5_voll_reset(struct max77759_fg_model *m)
{
	int ret;

	ret = m5_schreiben(m, M5_COMMAND, M5_COMMAND_HARDWARE_RESET);
	msleep(M5_TPOR_MS);

	m->zustand_gueltig = false;
	m->load_retry = 0;
	m->filtercfg_jetzt = 0;
	return ret;
}

/* max1720x_model_reload; caller holds m->lock */
static int m5_neuladen_anfragen(struct max77759_fg_model *m, bool erzwingen)
{
	const struct m5_zelle *z = m5_zelle(m);
	int jetzt = -1;
	u16 talrt;

	if (!z || !m->selbst)
		return -EINVAL;

	if (!erzwingen && m->model_reload != M5_RELOAD_RUHE)
		return -EEXIST;

	if (!m5_reg(m, M5_TALRTTH, &talrt))
		jetzt = m5_version_aus_talrt(talrt);
	if (!erzwingen && jetzt == z->version)
		return -EEXIST;

	dev_info(m->dev, "Akkumodell: Laden angesetzt, Akku-ID %d, Version %d -> %d\n",
		 m->batt_id, jetzt, z->version);

	m->model_reload = M5_RELOAD_ANFRAGE;
	WRITE_ONCE(m->model_ok, false);
	mod_delayed_work(system_freezable_wq, &m->model_work, 0);
	return 0;
}

/*
 * The part of max1720x_fg_irq_thread_fn that does not clear STATUS: note
 * POR and schedule the reload, on dSOCi cycles and saving.
 * Caller holds m->lock and the driver's lock.
 */
static void m5_status_behandeln(struct max77759_fg_model *m, bool dsoci)
{
	u16 status;

	if (m5_reg(m, M5_STATUS, &status))
		return;

	if (status & M5_STATUS_POR) {
		if (!m->por)
			dev_warn(m->dev, "Akkumodell: POR steht (Status 0x%04x), Neuladen %d\n",
				 status, m->model_reload);
		WRITE_ONCE(m->por, true);
		m->cycle_reg_ok = false;
		/* POR is only cleared after a successful load */
		if (m->model_reload != M5_RELOAD_ANFRAGE)
			m5_neuladen_anfragen(m, false);
	} else {
		WRITE_ONCE(m->por, false);
	}

	if (dsoci)
		m5_zyklen_aktualisieren(m);
}

/* max1720x_init_max_m5: Start ohne POR */
static int m5_start_ohne_por(struct max77759_fg_model *m,
			     const struct m5_zelle *z, u16 status, u16 talrt)
{
	u16 config;
	int ret, rret;

	if (m5_urteil(true, status, talrt, z->version) ==
	    M5_URTEIL_LADEN_VERSION) {
		rret = m5_voll_reset(m);
		dev_warn(m->dev, "Akkumodell: Version im Chip %d, Soll %d: Chip zurückgesetzt (%d), Modell wird geladen\n",
			 m5_version_aus_talrt(talrt), z->version, rret);
		return 0;
	}

	ret = m5_zustand_lesen(m);
	if (ret < 0) {
		dev_err(m->dev, "Akkumodell: Zustand im Chip nicht lesbar (%d)\n",
			ret);
		return ret;
	}

	ret = m5_zustand_pruefen(m->params);
	if (ret < 0) {
		rret = m5_voll_reset(m);
		dev_err(m->dev, "Akkumodell: Zustand im Chip verdorben (%d), Chip zurückgesetzt (%d), Modell wird geladen\n",
			ret, rret);
		return 0;
	}

	/* max1720x_check_config */
	ret = m5_reg(m, M5_CONFIG, &config);
	if (ret == 0 && !(config & M5_CONFIG_TEN)) {
		rret = m5_voll_reset(m);
		dev_err(m->dev, "Akkumodell: Config 0x%04x ohne TEN, Chip zurückgesetzt (%d), Modell wird geladen\n",
			config, rret);
		return 0;
	}

	m5_naechste_sicherung(m, false);
	m->zustand_gueltig = true;
	WRITE_ONCE(m->model_ok, true);
	dev_info(m->dev, "Akkumodell: Modell im Chip, nichts zu laden (Version %d, Cycles 0x%04x, nächste GMSR-Sicherung ab 0x%04x)\n",
		 m5_version_aus_talrt(talrt), m->cycles, m->model_next_update);
	return 0;
}

/*
 * max1720x_init_chip from the battery ID on, at the end the look at STATUS
 * as in max1720x_init_work. Caller holds m->lock. -EAGAIN: chip not
 * readable, try again later. Deviation from Android: battery ID 0 and 170
 * do not load (Android would load the generic model and write Config2 = 0).
 */
static int m5_start(struct max77759_fg_model *m)
{
	const struct m5_zelle *z = m5_zelle(m);
	u16 status, talrt;
	int ret;

	if (m->stufe < MAX77759_FG_MODELL_LADEN)
		return 0;

	m5_wirt_sperren(m);

	if (!z || !z->modell_ok || !z->params_ok ||
	    m->batt_id == M5_BATT_ID_STANDARD ||
	    m->batt_id == M5_BATT_ID_ATTRAPPE) {
		dev_warn(m->dev, "Akkumodell: kein selbsttätiges Laden (%s), Messchip wie Mainline\n",
			 !z ? "keine Zelle" :
			 !z->modell_ok || !z->params_ok ? "Modelldaten fehlen" :
			 "Akku-ID 0 oder 170");
		m5_chip_neu(m, MAX77759_FG_CHIP_RESET);
		ret = 0;
		goto aus;
	}

	ret = m5_reg(m, M5_STATUS, &status);
	if (!ret)
		ret = m5_reg(m, M5_TALRTTH, &talrt);
	if (ret) {
		dev_err(m->dev, "Akkumodell: Chip nicht lesbar (%d)\n", ret);
		ret = -EAGAIN;
		goto aus;
	}

	memcpy(m->params, z->params, sizeof(m->params));
	WRITE_ONCE(m->por, !!(status & M5_STATUS_POR));

	if (status & M5_STATUS_BR)
		regmap_update_bits(m->map, M5_STATUS, M5_STATUS_BR, 0x0);
	if (status & M5_STATUS_BI)
		regmap_update_bits(m->map, M5_STATUS, M5_STATUS_BI, 0x0);

	ret = m5_zyklen_wiederherstellen(m, &m->eeprom);
	if (ret < 0)
		dev_err(m->dev, "Akkumodell: Zyklen nicht wiederhergestellt (%d)\n",
			ret);

	if (!m->por && m5_start_ohne_por(m, z, status, talrt) < 0) {
		ret = -EAGAIN;
		goto aus;
	}

	WRITE_ONCE(m->selbst, true);
	m5_status_behandeln(m, false);
	if (m->model_ok) {
		m5_dsoci_einrichten(m);
		m5_chip_neu(m, MAX77759_FG_CHIP_MODELL);
	} else {
		if (m->model_reload == M5_RELOAD_RUHE)
			dev_warn(m->dev, "Akkumodell: POR steht bei passender Version, Android lädt dann nicht\n");
		m5_chip_neu(m, MAX77759_FG_CHIP_WARTET);
	}
	ret = 0;
aus:
	m5_wirt_freigeben(m);
	return ret;
}

/* Loading including log; caller holds m->lock */
static int m5_laden_ausfuehren(struct max77759_fg_model *m,
			       const struct m5_zelle *z,
			       const struct m5_eeprom *e)
{
	ktime_t t0;
	int ret;

	m5_ergebnis_start(&m->laden);
	t0 = ktime_get();
	m5_wirt_sperren(m);
	ret = m5_laden_kern(m, z, e);
	if (!ret)
		m5_nach_laden(m);
	else if (m->selbst)
		m5_chip_neu(m, MAX77759_FG_CHIP_WARTET);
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
			 m->lernquelle);

	return ret;
}

/*
 * max1720x_model_work: loads as long as a request is pending; if it fails,
 * again after 60 s.
 */
static void m5_modell_arbeit(struct work_struct *work)
{
	struct max77759_fg_model *m =
		container_of(to_delayed_work(work), struct max77759_fg_model,
			     model_work);
	struct m5_eeprom eeprom = {};
	const struct m5_zelle *z;
	bool neu = false;

	__pm_stay_awake(m->ws);
	eeprom.fehler = m5_ee_lesen(m, &eeprom);

	mutex_lock(&m->lock);
	z = m5_zelle(m);
	if (z && m->selbst && m->model_reload >= M5_RELOAD_ANFRAGE) {
		if (!eeprom.fehler)
			m->eeprom = eeprom;
		if (!m5_laden_ausfuehren(m, z, &eeprom))
			neu = true;
		else
			m->model_reload++;
	}

	if (m->model_reload >= M5_RELOAD_ANFRAGE)
		mod_delayed_work(system_freezable_wq, &m->model_work,
				 msecs_to_jiffies(M5_NEULADEN_MS));
	mutex_unlock(&m->lock);

	if (neu && m->wirt.geaendert)
		m->wirt.geaendert(m->wirt.ctx);
	__pm_relax(m->ws);
}

static void m5_status_arbeit(struct work_struct *work)
{
	struct max77759_fg_model *m =
		container_of(work, struct max77759_fg_model, status_work);
	unsigned long offen = xchg(&m->status_offen, 0);

	mutex_lock(&m->lock);
	if (m->fertig && m->selbst) {
		m5_wirt_sperren(m);
		m5_status_behandeln(m, offen & BIT(M5_OFFEN_DSOCI));
		m5_wirt_freigeben(m);
	}
	mutex_unlock(&m->lock);
	__pm_relax(m->ws_status);
}

/**
 * max77759_fg_model_status - report the gauge STATUS to the battery model
 * @m: battery model or NULL
 * @status: value read from STATUS
 * @irq: from the IRQ handler (then dSOCi counts too), otherwise from the
 *	PRESENT query (this is how Android notices a POR without an alert)
 *
 * May be called under the driver's lock; the work runs afterwards
 * from a workqueue.
 */
void max77759_fg_model_status(struct max77759_fg_model *m, u16 status,
			      bool irq)
{
	bool por, dsoci;

	if (!m || !READ_ONCE(m->selbst))
		return;

	por = (status & M5_STATUS_POR) && (irq || READ_ONCE(m->model_ok));
	dsoci = irq && (status & M5_STATUS_DSOCI);
	if (!por && !dsoci)
		return;

	if (por)
		set_bit(M5_OFFEN_POR, &m->status_offen);
	if (dsoci)
		set_bit(M5_OFFEN_DSOCI, &m->status_offen);
	__pm_stay_awake(m->ws_status);
	queue_work(system_freezable_wq, &m->status_work);
}
EXPORT_SYMBOL_GPL(max77759_fg_model_status);

/**
 * max77759_fg_model_temp - FilterCfg by battery temperature as on Android
 * @m: battery model or NULL
 * @temp: temperature in tenths of a degree
 *
 * Under the driver's lock, on every temperature query
 * (max1720x_handle_update_filtercfg). Not while POR is set.
 */
void max77759_fg_model_temp(struct max77759_fg_model *m, int temp)
{
	u16 neu;
	int ret;

	if (!m || !READ_ONCE(m->selbst) || !m->filtercfg_ok ||
	    READ_ONCE(m->por))
		return;

	if (!m5_filtercfg_wahl(temp, m->filtercfg_temp, m->filtercfg_hysterese,
			       m->filtercfg_standard, m->filtercfg_angepasst,
			       m->filtercfg_jetzt, &neu))
		return;

	ret = m5_schreiben(m, M5_FILTERCFG, neu);
	dev_info(m->dev, "Akkumodell: FilterCfg 0x%04x bei %d Zehntelgrad (%d)\n",
		 neu, temp, ret);
	m->filtercfg_jetzt = neu;
}
EXPORT_SYMBOL_GPL(max77759_fg_model_temp);

/**
 * max77759_fg_model_zyklen - charge cycles as on Android
 * @m: battery model or NULL
 *
 * Whole cycles (register / 100, rounded, plus 655 per overflow), as of the
 * last dSOCi. -ENODEV if the model does not run automatically.
 */
int max77759_fg_model_zyklen(struct max77759_fg_model *m)
{
	if (!m || !READ_ONCE(m->selbst))
		return -ENODEV;

	return READ_ONCE(m->cycle_count);
}
EXPORT_SYMBOL_GPL(max77759_fg_model_zyklen);

/* Androids sync_model, einmal je Aufruf */
static int m5_laden(struct max77759_fg_model *m)
{
	struct m5_eeprom eeprom = {};
	const struct m5_zelle *z;
	enum m5_sperre sperre;
	u16 repsoc, vfsoc;
	int strom_ua, ret;

	if (m->stufe < MAX77759_FG_MODELL_LESEN)
		return -EPERM;

	__pm_stay_awake(m->ws);
	eeprom.fehler = m5_ee_lesen(m, &eeprom);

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

	/* Android would load with the start values; manually only with a readable EEPROM */
	if (eeprom.fehler && !laden_erzwingen) {
		dev_warn(m->dev, "Akkumodell laden: gesperrt: Pack-EEPROM nicht lesbar (%d), Lernwerte und Zyklen fehlten\n",
			 eeprom.fehler);
		ret = -EIO;
		goto aus;
	}
	if (!eeprom.fehler)
		m->eeprom = eeprom;

	ret = m5_laden_ausfuehren(m, z, &eeprom);
aus:
	mutex_unlock(&m->lock);
	if (!ret && m->wirt.geaendert)
		m->wirt.geaendert(m->wirt.ctx);
	__pm_relax(m->ws);
	return ret;
}

/*
 * Way back: Android's max1720x_full_reset (0x60 = 0x000F, 150 ms). The chip
 * is at its power-on values afterwards and reports POR, as after every
 * start. Then wait for FStat.DNR as before loading. In automatic mode
 * (gs101_modell=2) the look at STATUS schedules the load as on Android;
 * otherwise the driver sets up capacity and alerts as in mainline.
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
	ret = m5_voll_reset(m);
	if (ret)
		dev_warn(m->dev, "Akkumodell zurücksetzen: Befehl 0x%04x nach 0x%02x meldet %d\n",
			 M5_COMMAND_HARDWARE_RESET, M5_COMMAND, ret);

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

	m->laden.ok = false;
	if (m->selbst) {
		m5_chip_neu(m, MAX77759_FG_CHIP_WARTET);
		m5_status_behandeln(m, false);
	} else {
		m5_chip_neu(m, MAX77759_FG_CHIP_RESET);
	}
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
 * max77759_fg_model_im_chip - is Android's battery model in the gauge?
 * @map: regmap of the gauge
 *
 * POR cleared, a model version in the upper byte of TAlrtTh (power-on
 * value 0x7F) and the model's clock period (0x2D00, power-on value 0x1680).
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

/*
 * debugfs "speichern": save the GMSR once now (without the 0.64-cycle
 * boundary), CNHS by Android's rule. For the acceptance test of step 6.
 */
static int m5_speichern_hand(struct max77759_fg_model *m)
{
	const struct m5_zelle *z;
	u16 status, reg, neu;
	int ret;

	if (m5_speichern_stufe(m) < MAX77759_FG_SPEICHERN_HAND)
		return -EPERM;

	__pm_stay_awake(m->ws);
	mutex_lock(&m->lock);
	m5_wirt_sperren(m);

	z = m5_zelle(m);
	if (!m->fertig || !z || !z->params_ok) {
		ret = -ENODEV;
		goto aus;
	}
	if (m->batt_id == M5_BATT_ID_STANDARD) {
		ret = -EPERM;
		goto aus;
	}

	ret = m5_reg(m, M5_STATUS, &status);
	if (ret)
		goto aus;
	if (!max77759_fg_model_im_chip(m->map)) {
		dev_warn(m->dev, "Akkumodell sichern: gesperrt, kein Modell im Chip (Status 0x%04x)\n",
			 status);
		ret = -EBUSY;
		goto aus;
	}

	ret = m5_naechste_sicherung(m, true);
	if (ret)
		goto aus;

	if (!m->cycle_reg_ok) {
		dev_info(m->dev, "Akkumodell sichern: CNHS bleibt, das Zyklenregister ist in diesem Lauf nicht aus dem EEPROM wiederhergestellt\n");
		goto aus;
	}

	ret = m5_reg(m, M5_CYCLES, &reg);
	if (ret)
		goto aus;
	if (m5_cnhs_neu(reg, m->eeprom_cycle, &neu)) {
		ret = m5_cnhs_schreiben(m, neu);
		if (!ret)
			m->eeprom_cycle = neu;
	} else {
		dev_info(m->dev, "Akkumodell sichern: CNHS bleibt 0x%04x (Zyklenregister 0x%04x)\n",
			 m->eeprom_cycle, reg);
	}
aus:
	m5_wirt_freigeben(m);
	mutex_unlock(&m->lock);
	__pm_relax(m->ws);
	return ret;
}

static int m5_speichern_show(struct seq_file *s, void *unused)
{
	struct max77759_fg_model *m = s->private;
	const struct m5_sicher_prot *p = &m->sicher;
	u16 reg = 0;
	int ret;

	seq_printf(s, "Schalter max17042_battery.gs101_speichern=%d (0 nie, 1 nur von Hand hier, 2 selbsttätig wie Android)\n",
		   m5_speichern_stufe(m));
	seq_puts(s, "echo 1 = GMSR jetzt einmal sichern (Zustand aus dem Chip, CRC8, Zurücklesen), CNHS nach Androids Regel\n");
	seq_printf(s, "Schreibbar sind nur GMSR 0x%02x/%d Byte und CNHS 0x%02x/%d Byte\n",
		   M5_EE_GMSR_ADR, M5_GMSR_LAENGE, M5_EE_CNHS_ADR,
		   M5_CNHS_LAENGE);

	mutex_lock(&m->lock);
	ret = m5_reg(m, M5_CYCLES, &reg);
	seq_printf(s, "Selbsttätig %d, POR gemerkt %d, Modell in Ordnung %d, Zyklenregister wiederhergestellt %d\n",
		   m->selbst, m->por, m->model_ok, m->cycle_reg_ok);
	if (!ret)
		seq_printf(s, "Zyklenregister 0x%04x (%u), gezählt %d ganze Zyklen (Versatz %d), CNHS gemerkt 0x%04x\n",
			   reg, reg, m->cycle_count, m->cycle_count_offset,
			   m->eeprom_cycle);
	seq_printf(s, "Nächste GMSR-Sicherung ab Zyklenregister %d (alle %lu Schritte = 0,64 Zyklen; 0 = Grenze noch nicht gesetzt)\n",
		   m->model_next_update, M5_SICHERN_SCHRITT);

	seq_printf(s, "GMSR geschrieben: %u, Fehler %u", p->gmsr_n,
		   p->gmsr_fehler);
	if (p->gmsr_n || p->gmsr_fehler) {
		seq_printf(s, ", zuletzt %ptTs UTC (%d)\n  alt %*ph\n  neu %*ph (CRC8 0x%02x)\n",
			   &p->gmsr_zeit, p->gmsr_ret, M5_GMSR_LAENGE,
			   p->gmsr_alt, M5_GMSR_LAENGE, p->gmsr_neu,
			   p->gmsr_neu[M5_GMSR_LAENGE - 1]);
	} else {
		seq_putc(s, '\n');
	}
	seq_printf(s, "CNHS geschrieben: %u, Fehler %u", p->cnhs_n,
		   p->cnhs_fehler);
	if (p->cnhs_n || p->cnhs_fehler)
		seq_printf(s, ", zuletzt %ptTs UTC (%d): 0x%04x -> 0x%04x",
			   &p->cnhs_zeit, p->cnhs_ret, p->cnhs_alt,
			   p->cnhs_neu);
	seq_printf(s, "\nAusgelassen, weil der Schalter unter 2 steht: %u\n",
		   p->ausgelassen);
	mutex_unlock(&m->lock);
	return 0;
}

static ssize_t m5_speichern_write(struct file *file, const char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct max77759_fg_model *m =
		((struct seq_file *)file->private_data)->private;
	int ret;

	ret = m5_eins_lesen(buf, count);
	if (!ret)
		ret = m5_speichern_hand(m);
	return ret ? ret : count;
}
DEFINE_SHOW_STORE_ATTRIBUTE(m5_speichern);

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
 * max77759_fg_model_probe - set up the battery model of the MAX77759 gauge
 * @dev: device of the gauge (with of_node)
 * @map: regmap of the gauge
 * @r_sns: sense resistor in µΩ
 * @stufe: switch gs101_modell (MAX77759_FG_MODELL_*)
 * @batt_id_zwang: switch gs101_batt_id, < 0 = from the EEPROM
 * @wirt: lock, callbacks and switches of the driver, NULL = none
 *
 * Detection runs from a work item as soon as the pack EEPROM is readable;
 * from level 2 on the start follows as on Android. In level 2 the model
 * reports exactly one state to the driver via chip_neu, even if there is no
 * model (MAX77759_FG_CHIP_RESET).
 *
 * Return: the battery model, NULL at level 0, ERR_PTR on an error. Errors
 * must not hold up the gauge.
 */
struct max77759_fg_model *
max77759_fg_model_probe(struct device *dev, struct regmap *map,
			unsigned int r_sns, int stufe, int batt_id_zwang,
			const struct max77759_fg_model_wirt *wirt)
{
	struct max77759_fg_model *m;
	struct dentry *dir;
	int ret;

	if (stufe <= MAX77759_FG_MODELL_AUS || !dev->of_node)
		return NULL;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return ERR_PTR(-ENOMEM);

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
		return ERR_PTR(-ENOMEM);
	ret = devm_add_action_or_reset(dev, m5_ws_weg, m->ws);
	if (ret)
		return ERR_PTR(ret);

	m->ws_status = wakeup_source_register(dev, "max77759-fg-status");
	if (!m->ws_status)
		return ERR_PTR(-ENOMEM);
	ret = devm_add_action_or_reset(dev, m5_ws_weg, m->ws_status);
	if (ret)
		return ERR_PTR(ret);

	ret = devm_mutex_init(dev, &m->lock);
	if (ret)
		return ERR_PTR(ret);

	crc8_populate_msb(m5_crc8_tab, M5_CRC8_POLYNOM);

	ret = m5_dt_einlesen(m);
	if (ret)
		return ERR_PTR(ret);

	ret = devm_delayed_work_autocancel(dev, &m->model_work,
					   m5_modell_arbeit);
	if (ret)
		return ERR_PTR(ret);
	ret = devm_work_autocancel(dev, &m->status_work, m5_status_arbeit);
	if (ret)
		return ERR_PTR(ret);
	ret = devm_delayed_work_autocancel(dev, &m->work, m5_erkennen);
	if (ret)
		return ERR_PTR(ret);

	dir = debugfs_create_dir("max77759-fg", NULL);
	debugfs_create_file("modell", 0400, dir, m, &m5_modell_fops);
	debugfs_create_file("gmsr", 0400, dir, m, &m5_gmsr_fops);
	debugfs_create_file("vergleich", 0400, dir, m, &m5_vergleich_fops);
	debugfs_create_file("laden", 0600, dir, m, &m5_laden_fops);
	debugfs_create_file("zuruecksetzen", 0600, dir, m,
			    &m5_zuruecksetzen_fops);
	debugfs_create_file("speichern", 0600, dir, m, &m5_speichern_fops);
	ret = devm_add_action_or_reset(dev, m5_debugfs_weg, dir);
	if (ret)
		return ERR_PTR(ret);

	queue_delayed_work(system_freezable_wq, &m->work, 0);

	return m;
}
EXPORT_SYMBOL_GPL(max77759_fg_model_probe);

#ifdef CONFIG_BATTERY_MAX77759_FG_MODEL_KUNIT_TEST
#include "max77759_fg_model_test.c"
#endif

MODULE_DESCRIPTION("MAX77759 Fuel Gauge: Akkumodell wie Android");
MODULE_LICENSE("GPL");

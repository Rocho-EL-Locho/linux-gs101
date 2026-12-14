// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit für max77759_fg_model.c (wird dort eingebunden): CRC8,
 * GMSR-Dekodierung und -Prüfung, Zellwahl, Umrechnungen; Ladeweg und
 * Chip-Reset gegen eine Register-Attrappe (Bytefolge am Bus, Reihenfolge,
 * Abbruch bei falschem Zurücklesen).
 */

#include <kunit/device.h>
#include <kunit/test.h>

/*
 * GMSR des Handys (Pack-EEPROM 0x42, Lishen, 2026-12-14): Felder aus dem
 * Abzug von fg-lesen.py --eeprom, CRC 0xCA wie dort gelesen.
 */
static const u8 m5_test_gmsr[M5_GMSR_LAENGE] = {
	0x57, 0x07, 0x02, 0x10, 0x41, 0x08, 0xe2, 0xba, 0x26, 0x08, 0x00, 0x2d,
	0x00, 0x14, 0x80, 0x07, 0x80, 0x06, 0x1c, 0x06, 0x00, 0x06, 0xca,
};

/* maxim,fg-params von maxim,lsn-a1-3k in der Reihenfolge des Gerätebaums */
static const u16 m5_test_lsn[] = {
	0xf060, 0x0839, 0x260E, 0x4217, 0x0090, 0x5f00, 0x0921, 0x08D6, 0x0C80,
	0x0092, 0x0921, 0xA561, 0x2d00, 0x1400, 0x0780, 0x0680, 0x0760, 0x0c02,
	0x05a0, 0xED51, 0x1EBA, 0x0014, 0x3870, 0x0000, 0x2241, 0xc623, 0x2D00,
};

#define M5_TEST_DESIGNCAP	0x08D6

static void m5_test_gmsr_setzen(u8 *roh, int feld, u16 wert)
{
	put_unaligned_le16(wert, roh + 2 * feld);
	roh[M5_GMSR_LAENGE - 1] = m5_crc8(roh, M5_GMSR_LAENGE - 1);
}

static void m5_test_crc8(struct kunit *test)
{
	static const u8 pruefwort[] = "123456789";
	static const u8 null[4];

	/* Polynom 0x07, Startwert 0xFF, MSB zuerst, kein Schluss-XOR */
	KUNIT_EXPECT_EQ(test, m5_crc8(pruefwort, 9), 0xfb);
	KUNIT_EXPECT_EQ(test, m5_crc8(null, 0), 0xff);
	KUNIT_EXPECT_EQ(test, m5_crc8(m5_test_gmsr, M5_GMSR_LAENGE - 1), 0xca);
}

static void m5_test_gmsr_dekodieren(struct kunit *test)
{
	struct m5_gmsr g;

	m5_gmsr_dekodieren(m5_test_gmsr, &g);
	KUNIT_EXPECT_EQ(test, g.rcomp0, 0x0757);
	KUNIT_EXPECT_EQ(test, g.tempco, 0x1002);
	KUNIT_EXPECT_EQ(test, g.fullcaprep, 0x0841);
	KUNIT_EXPECT_EQ(test, g.cycles, 0xbae2);
	KUNIT_EXPECT_EQ(test, g.fullcapnom, 0x0826);
	KUNIT_EXPECT_EQ(test, g.qrtable00, 0x2d00);
	KUNIT_EXPECT_EQ(test, g.qrtable10, 0x1400);
	KUNIT_EXPECT_EQ(test, g.qrtable20, 0x0780);
	KUNIT_EXPECT_EQ(test, g.qrtable30, 0x0680);
	KUNIT_EXPECT_EQ(test, g.cv_mixcap, 0x061c);
	KUNIT_EXPECT_EQ(test, g.halftime, 0x0600);
	KUNIT_EXPECT_EQ(test, g.crc, 0xca);
}

static void m5_test_gmsr_pruefen(struct kunit *test)
{
	u8 roh[M5_GMSR_LAENGE];
	int i;

	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(m5_test_gmsr, M5_TEST_DESIGNCAP),
			M5_GMSR_GUELTIG);

	memset(roh, 0xff, sizeof(roh));
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_LEER);

	memcpy(roh, m5_test_gmsr, sizeof(roh));
	roh[M5_GMSR_LAENGE - 1] ^= 1;
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_CRC);

	memcpy(roh, m5_test_gmsr, sizeof(roh));
	roh[6] ^= 0x10;
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_CRC);

	memcpy(roh, m5_test_gmsr, sizeof(roh));
	m5_test_gmsr_setzen(roh, 0, 0x00ff);
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_RCOMP0);

	memcpy(roh, m5_test_gmsr, sizeof(roh));
	m5_test_gmsr_setzen(roh, 1, 0xffff);
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_TEMPCO);

	/* erst alle vier QRTable 0xFFFF verwerfen */
	memcpy(roh, m5_test_gmsr, sizeof(roh));
	for (i = 5; i < 8; i++)
		m5_test_gmsr_setzen(roh, i, 0xffff);
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_GUELTIG);
	m5_test_gmsr_setzen(roh, 8, 0xffff);
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_QRTABLE);

	/* Grenze 110 % von 0x08D6 = 2488 */
	memcpy(roh, m5_test_gmsr, sizeof(roh));
	m5_test_gmsr_setzen(roh, 2, 2488);
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_GUELTIG);
	m5_test_gmsr_setzen(roh, 2, 2489);
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_FULLCAPREP);

	memcpy(roh, m5_test_gmsr, sizeof(roh));
	m5_test_gmsr_setzen(roh, 4, 2489);
	KUNIT_EXPECT_EQ(test, m5_gmsr_pruefen(roh, M5_TEST_DESIGNCAP),
			M5_GMSR_FULLCAPNOM);
}

static void m5_test_gmsr_einsetzen(struct kunit *test)
{
	struct m5_zelle *z;
	struct m5_gmsr g;
	u16 wert = 0;
	int i;

	z = kunit_kzalloc(test, sizeof(*z), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, z);
	memcpy(z->params, m5_test_lsn, sizeof(m5_test_lsn));
	m5_gmsr_dekodieren(m5_test_gmsr, &g);

	KUNIT_EXPECT_TRUE(test, m5_gmsr_param(&g, z, M5_P_RCOMP0, &wert));
	KUNIT_EXPECT_EQ(test, wert, 0x0757);
	KUNIT_EXPECT_TRUE(test, m5_gmsr_param(&g, z, M5_P_TEMPCO, &wert));
	KUNIT_EXPECT_EQ(test, wert, 0x1002);
	KUNIT_EXPECT_TRUE(test, m5_gmsr_param(&g, z, M5_P_FULLCAPREP, &wert));
	KUNIT_EXPECT_EQ(test, wert, 0x0841);
	KUNIT_EXPECT_TRUE(test, m5_gmsr_param(&g, z, M5_P_FULLCAPNOM, &wert));
	KUNIT_EXPECT_EQ(test, wert, 0x0826);
	KUNIT_EXPECT_TRUE(test, m5_gmsr_param(&g, z, M5_P_QRTABLE30, &wert));
	KUNIT_EXPECT_EQ(test, wert, 0x0680);
	/* dQacc = FullCapNom >> 4 bei TaskPeriod 0x2D00 und dPacc 0x0C80 */
	KUNIT_EXPECT_TRUE(test, m5_gmsr_param(&g, z, M5_P_DQACC, &wert));
	KUNIT_EXPECT_EQ(test, wert, 0x0082);

	/* alles andere bleibt beim DT-Wert */
	for (i = 0; i < M5_P_ANZAHL; i++) {
		bool ersetzt = i == M5_P_RCOMP0 || i == M5_P_TEMPCO ||
			       i == M5_P_FULLCAPREP || i == M5_P_FULLCAPNOM ||
			       i == M5_P_DQACC ||
			       (i >= M5_P_QRTABLE00 && i <= M5_P_QRTABLE30);

		KUNIT_EXPECT_EQ(test, m5_gmsr_param(&g, z, i, &wert), ersetzt);
	}

	KUNIT_EXPECT_TRUE(test, m5_gmsr_dqacc(0x0826, 0x2d00, 0x3200, &wert));
	KUNIT_EXPECT_EQ(test, wert, 0x0209);
	KUNIT_EXPECT_FALSE(test, m5_gmsr_dqacc(0x0826, 0x1680, 0x0c80, &wert));
	KUNIT_EXPECT_FALSE(test, m5_gmsr_dqacc(0x0826, 0x2d00, 0x1900, &wert));
}

static void m5_test_zellwahl(struct kunit *test)
{
	/* oriole: generisch 0, Coslight 2, Lishen 3 */
	static const struct m5_zelle oriole[] = {
		{ .batt_id = 0 }, { .batt_id = 2 }, { .batt_id = 3 },
	};
	static const struct m5_zelle kohm[] = {
		{ .batt_id = 10 }, { .batt_id = 100 },
	};

	/* maxim,batt-id-range-pct = <0>: genaue Übereinstimmung */
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(oriole, 3, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(oriole, 3, 2, 0), 1);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(oriole, 3, 3, 0), 2);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(oriole, 3, 1, 0), -ENOENT);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(oriole, 3, 170, 0), -ENOENT);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(oriole, 0, 3, 0), -ENOENT);

	/* Bereich wie Android: offene Grenzen, ganzzahlig gerechnet */
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(kohm, 2, 10, 20), 0);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(kohm, 2, 9, 20), 0);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(kohm, 2, 11, 20), 0);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(kohm, 2, 8, 20), -ENOENT);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(kohm, 2, 12, 20), -ENOENT);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(kohm, 2, 119, 20), 1);
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(kohm, 2, 120, 20), -ENOENT);
	/* mit Bereich passt die ID 0 nie (0 < 0) */
	KUNIT_EXPECT_EQ(test, m5_zelle_waehlen(oriole, 3, 0, 20), -ENOENT);
}

static void m5_test_parameter(struct kunit *test)
{
	static const struct {
		enum m5_param p;
		u8 reg;
		u16 lsn;
	} soll[] = {
		{ M5_P_IAVGEMPTY, 0x36, 0xf060 }, { M5_P_RELAXCFG, 0x2a, 0x0839 },
		{ M5_P_LEARNCFG, 0x28, 0x260e }, { M5_P_CONFIG, 0x1d, 0x4217 },
		{ M5_P_CONFIG2, 0xbb, 0x0090 }, { M5_P_FULLSOCTHR, 0x13, 0x5f00 },
		{ M5_P_FULLCAPREP, 0x35, 0x0921 }, { M5_P_DESIGNCAP, 0x18, 0x08d6 },
		{ M5_P_DPACC, 0x46, 0x0c80 }, { M5_P_DQACC, 0x45, 0x0092 },
		{ M5_P_FULLCAPNOM, 0x23, 0x0921 }, { M5_P_VEMPTY, 0x3a, 0xa561 },
		{ M5_P_QRTABLE00, 0x12, 0x2d00 }, { M5_P_QRTABLE10, 0x22, 0x1400 },
		{ M5_P_QRTABLE20, 0x32, 0x0780 }, { M5_P_QRTABLE30, 0x42, 0x0680 },
		{ M5_P_RCOMP0, 0x38, 0x0760 }, { M5_P_TEMPCO, 0x39, 0x0c02 },
		{ M5_P_ICHGTERM, 0x1e, 0x05a0 }, { M5_P_TGAIN, 0x2c, 0xed51 },
		{ M5_P_TOFF, 0x2d, 0x1eba }, { M5_P_TCURVE, 0xb9, 0x0014 },
		{ M5_P_MISCCFG, 0x2b, 0x3870 }, { M5_P_ATRATE, 0x04, 0x0000 },
		{ M5_P_CONVGCFG, 0x49, 0x2241 }, { M5_P_FILTERCFG, 0x29, 0xc623 },
		{ M5_P_TASKPERIOD, 0x3c, 0x2d00 },
	};
	int i;

	/* 27 Werte im DT, CGain als 28. Feld */
	KUNIT_ASSERT_EQ(test, (int)ARRAY_SIZE(m5_test_lsn), M5_P_ANZAHL - 1);
	KUNIT_ASSERT_EQ(test, (int)ARRAY_SIZE(soll), M5_P_ANZAHL - 1);
	KUNIT_EXPECT_EQ(test, (int)M5_P_CGAIN, M5_P_ANZAHL - 1);
	KUNIT_EXPECT_EQ(test, m5_param_tab[M5_P_CGAIN].reg, 0x2e);

	for (i = 0; i < ARRAY_SIZE(soll); i++) {
		KUNIT_EXPECT_EQ(test, (int)soll[i].p, i);
		KUNIT_EXPECT_EQ(test, m5_param_tab[soll[i].p].reg, soll[i].reg);
		KUNIT_EXPECT_EQ(test, m5_test_lsn[soll[i].p], soll[i].lsn);
		KUNIT_EXPECT_NOT_NULL(test, m5_param_tab[i].name);
	}
}

static void m5_test_umrechnung(struct kunit *test)
{
	u32 hundertstel = 0;

	/* Androids Faktor: 175 ms -> 1, 351 ms -> 2, sonst unbekannt */
	KUNIT_EXPECT_EQ(test, m5_cap_lsb(0x1680), 0);
	KUNIT_EXPECT_EQ(test, m5_cap_lsb(0x2d00), 1);
	KUNIT_EXPECT_EQ(test, m5_cap_lsb(0x1681), -EINVAL);

	/* 5 mOhm: 1 mAh je Schritt bei 175 ms, 2 mAh bei 351 ms */
	KUNIT_EXPECT_EQ(test, m5_cap_uah(3000, 0x1680, 5000), 3000000);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(4524, 0x1680, 5000), 4524000);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(0x08d6, 0x2d00, 5000), 4524000);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(0x0921, 0x2d00, 5000), 4674000);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(0x0940, 0x2d00, 5000), 4736000);
	/* GMSR des Handys */
	KUNIT_EXPECT_EQ(test, m5_cap_uah(0x0841, 0x2d00, 5000), 4226000);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(0x0826, 0x2d00, 5000), 4172000);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(0x061c, 0x2d00, 5000), 3128000);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(1000, 0x1680, 10000), 500000);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(0xffff, 0xffff, 5000), 745631289);
	KUNIT_EXPECT_EQ(test, m5_cap_uah(1000, 0x1680, 0), 0);

	/* CNHS: halber Registerwert, Bit 15 = +655 Zyklen */
	KUNIT_EXPECT_FALSE(test, m5_cnhs_hundertstel(0xffff, &hundertstel));
	KUNIT_EXPECT_TRUE(test, m5_cnhs_hundertstel(23935, &hundertstel));
	KUNIT_EXPECT_EQ(test, hundertstel, 47870);
	KUNIT_EXPECT_TRUE(test, m5_cnhs_hundertstel(0x8000 | 100, &hundertstel));
	KUNIT_EXPECT_EQ(test, hundertstel, 65700);
	KUNIT_EXPECT_TRUE(test, m5_cnhs_hundertstel(0, &hundertstel));
	KUNIT_EXPECT_EQ(test, hundertstel, 0);

	KUNIT_EXPECT_EQ(test, m5_version_aus_talrt(0x7f80), 127);
	KUNIT_EXPECT_EQ(test, m5_version_aus_talrt(0x0780), 7);
}

static void m5_test_urteil(struct kunit *test)
{
	/* Stand des Handys: POR, Version 127 */
	KUNIT_EXPECT_EQ(test, m5_urteil(true, 0x0082, 0x7f80, 7),
			M5_URTEIL_LADEN_POR);
	KUNIT_EXPECT_EQ(test, m5_urteil(true, 0x0002, 0x0780, 7),
			M5_URTEIL_LADEN_POR);
	KUNIT_EXPECT_EQ(test, m5_urteil(true, 0x0080, 0x7f80, 7),
			M5_URTEIL_LADEN_VERSION);
	KUNIT_EXPECT_EQ(test, m5_urteil(true, 0x0080, 0x0780, 7),
			M5_URTEIL_IN_ORDNUNG);
	/* ohne Versionsangabe lädt Android immer */
	KUNIT_EXPECT_EQ(test, m5_urteil(true, 0x0080, 0x0780,
					M5_VERSION_UNGUELTIG),
			M5_URTEIL_LADEN_VERSION);
	KUNIT_EXPECT_EQ(test, m5_urteil(false, 0x0082, 0x7f80, 7),
			M5_URTEIL_KEIN_MODELL);
}

/* ---- Register-Attrappe -------------------------------------------------- */

/* maxim,fg-model von maxim,lsn-a1-3k (gleich der Stock-dtbo, Plan Schritt 0) */
static const u16 m5_test_lsn_modell[M5_MODELL_WOERTER] = {
	0xa500, 0xb750, 0xb840, 0xb9a0, 0xbbe0, 0xbcb0, 0xbe30, 0xbfb0,
	0xc0e0, 0xc3f0, 0xc760, 0xca40, 0xcd20, 0xd160, 0xd500, 0xdc40,
	0x0120, 0x12a0, 0x0e80, 0x0ef0, 0x1450, 0x1ae0, 0x12f0, 0x10f0,
	0x0a10, 0x0790, 0x07e0, 0x0800, 0x0680, 0x0700, 0x0660, 0x0660,
	0x0200, 0x0200, 0x0200, 0x0200, 0x0200, 0x0200, 0x0200, 0x0200,
	0x0200, 0x0200, 0x0200, 0x0200, 0x0200, 0x0200, 0x0200, 0x0200,
};

#define M5_TEST_VFSOC		0x3f80	/* 63,5 % */
#define M5_TEST_CNHS		0x5d7f	/* 478,70 Zyklen */
#define M5_TEST_PROT_MAX	400

struct m5_test_eintrag {
	u8 reg;
	u8 bytes;	/* Nutzbytes der Übertragung */
	u8 roh[4];	/* die ersten vier */
};

struct m5_attrappe {
	u16 reg[256];
	/* Verhalten */
	int dnr_lesungen;		/* so oft meldet FStat noch DNR */
	bool ldmdl_haengt;
	int nom_verfaelschen;		/* so oft FullCapNom nach LdMdl verfälschen */
	int kennlinie_verfaelschen;	/* so viele Blöcke falsch ablegen */
	/* Zustand */
	int ldmdl_lesungen;
	int resets;
	int verboten;			/* Schreiben auf nicht erlaubte Register */
	int bloecke;
	u8 block[1 + 2 * M5_MODELL_WOERTER];
	int n;
	struct m5_test_eintrag prot[M5_TEST_PROT_MAX];
	/* Wirt */
	struct mutex sperre;
	int chip_neu_modell, chip_neu_reset, geaendert;
	bool chip_neu_gesperrt;
};

static void m5_att_einschalten(struct m5_attrappe *a)
{
	memset(a->reg, 0, sizeof(a->reg));
	a->reg[M5_STATUS] = 0x0002;
	a->reg[M5_TALRTTH] = 0x7f80;
	a->reg[M5_REPCAP] = 0x0700;
	a->reg[M5_REPSOC] = 0x4100;
	a->reg[M5_CYCLES] = 0x0000;
	a->reg[0x18] = 0x0bb8;		/* DesignCap 3000 */
	a->reg[0x1d] = 0x2350;		/* Config */
	a->reg[M5_FULLCAPNOM] = 0x0bb8;
	a->reg[M5_FULLCAPREP] = 0x0bb8;
	a->reg[M5_TASKPERIOD] = 0x1680;
	a->reg[M5_CONFIG2] = 0x0050;
	a->reg[M5_VFSOC] = M5_TEST_VFSOC;
}

/* Stand des Handys vor dem Laden (Plan, Nachtrag Schritt 1) */
static void m5_att_handy(struct m5_attrappe *a)
{
	m5_att_einschalten(a);
	a->reg[M5_STATUS] = 0x0082;
	a->reg[M5_CYCLES] = 0x006c;
	a->reg[0x18] = 0x11ac;		/* Patch 0005: 4524 */
	a->reg[0x1d] = 0x2354;
	a->reg[M5_CONFIG2] = 0x0054;
	a->reg[M5_FULLCAPREP] = 4048;
	a->reg[M5_FULLCAPNOM] = 4314;
}

static bool m5_att_frei(const struct m5_attrappe *a)
{
	return a->reg[M5_MLOCK] == M5_MLOCK_FREI1 &&
	       a->reg[M5_MLOCK + 1] == M5_MLOCK_FREI2;
}

/* Schreibbar laut max77759_fg_write_table in max17042_battery.c */
static bool m5_att_schreibbar(unsigned int reg)
{
	if (reg == M5_FSTAT)
		return false;
	return reg <= 0x4f || reg == 0x60 || reg == 0x62 || reg == 0x63 ||
	       (reg >= 0x80 && reg <= 0xbe);
}

static void m5_att_wort(struct m5_attrappe *a, unsigned int reg, u16 wert,
			bool block)
{
	if (!m5_att_schreibbar(reg)) {
		a->verboten++;
		return;
	}

	if (reg >= M5_MODELL_START &&
	    reg < M5_MODELL_START + M5_MODELL_WOERTER) {
		if (!m5_att_frei(a))
			return;
		if (block && a->kennlinie_verfaelschen > 0 &&
		    reg == M5_MODELL_START + 5)
			wert ^= 0x0010;
		a->reg[reg] = wert;
		return;
	}

	if (reg == M5_COMMAND && wert == M5_COMMAND_HARDWARE_RESET) {
		a->resets++;
		m5_att_einschalten(a);
		return;
	}

	a->reg[reg] = wert;
	if (reg == M5_CONFIG2 && (wert & M5_CONFIG2_LDMDL))
		a->ldmdl_lesungen = 3;
}

static int m5_att_write(void *context, const void *data, size_t count)
{
	struct m5_attrappe *a = context;
	const u8 *d = data;
	unsigned int reg = d[0];
	size_t i, n = count - 1;

	if (count < 3 || (n & 1))
		return -EINVAL;

	if (a->n < M5_TEST_PROT_MAX) {
		struct m5_test_eintrag *e = &a->prot[a->n];

		e->reg = reg;
		e->bytes = n;
		memcpy(e->roh, d + 1, min_t(size_t, n, sizeof(e->roh)));
	}
	a->n++;

	if (reg == M5_MODELL_START && count == sizeof(a->block)) {
		memcpy(a->block, d, count);
		a->bloecke++;
	}

	for (i = 0; i < n / 2; i++)
		m5_att_wort(a, reg + i, get_unaligned_le16(d + 1 + 2 * i),
			    n > 2);
	if (reg == M5_MODELL_START && a->kennlinie_verfaelschen > 0)
		a->kennlinie_verfaelschen--;

	return 0;
}

static u16 m5_att_lesen(struct m5_attrappe *a, unsigned int reg)
{
	if (reg >= M5_MODELL_START &&
	    reg < M5_MODELL_START + M5_MODELL_WOERTER && !m5_att_frei(a))
		return M5_MODELL_GESPERRT;

	if (reg == M5_FSTAT && a->dnr_lesungen > 0) {
		a->dnr_lesungen--;
		return M5_FSTAT_DNR;
	}

	if (reg == M5_CONFIG2 && a->ldmdl_lesungen > 0 && !a->ldmdl_haengt &&
	    !--a->ldmdl_lesungen) {
		a->reg[M5_CONFIG2] &= ~M5_CONFIG2_LDMDL;
		a->reg[M5_REPCAP] = 0x0540;
		a->reg[M5_REPSOC] = a->reg[M5_VFSOC];
		if (a->nom_verfaelschen > 0) {
			a->nom_verfaelschen--;
			a->reg[M5_FULLCAPNOM] += 0x0100;
		}
	}

	return a->reg[reg & 0xff];
}

static int m5_att_read(void *context, const void *reg_buf, size_t reg_size,
		       void *val_buf, size_t val_size)
{
	struct m5_attrappe *a = context;
	unsigned int reg = *(const u8 *)reg_buf;
	u8 *v = val_buf;
	size_t i;

	if (reg_size != 1 || (val_size & 1))
		return -EINVAL;

	for (i = 0; i < val_size / 2; i++)
		put_unaligned_le16(m5_att_lesen(a, reg + i), v + 2 * i);

	return 0;
}

static const struct regmap_bus m5_att_bus = {
	.write = m5_att_write,
	.read = m5_att_read,
	.reg_format_endian_default = REGMAP_ENDIAN_NATIVE,
	.val_format_endian_default = REGMAP_ENDIAN_NATIVE,
};

/* wie max77759_fg_regmap_cfg, ohne die Zugriffstabellen (siehe m5_att_schreibbar) */
static const struct regmap_config m5_att_cfg = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = 0xff,
	.val_format_endian = REGMAP_ENDIAN_NATIVE,
	.cache_type = REGCACHE_NONE,
};

static void m5_att_chip_neu(void *ctx, bool modell)
{
	struct m5_attrappe *a = ctx;

	if (modell)
		a->chip_neu_modell++;
	else
		a->chip_neu_reset++;
	a->chip_neu_gesperrt = mutex_is_locked(&a->sperre);
}

static void m5_att_geaendert(void *ctx)
{
	struct m5_attrappe *a = ctx;

	a->geaendert++;
}

struct m5_test_aufbau {
	struct m5_attrappe *a;
	struct max77759_fg_model *m;
	struct m5_zelle *z;
	struct m5_eeprom e;
};

/* name: je Aufbau in einem Test ein eigener Gerätename */
static void m5_test_aufbauen_name(struct kunit *test, struct m5_test_aufbau *t,
				  const char *name)
{
	struct device *dev;

	t->a = kunit_kzalloc(test, sizeof(*t->a), GFP_KERNEL);
	t->m = kunit_kzalloc(test, sizeof(*t->m), GFP_KERNEL);
	t->z = kunit_kzalloc(test, sizeof(*t->z), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->a);
	KUNIT_ASSERT_NOT_NULL(test, t->m);
	KUNIT_ASSERT_NOT_NULL(test, t->z);

	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	mutex_init(&t->a->sperre);
	m5_att_handy(t->a);

	t->z->name = "maxim,lsn-a1-3k";
	t->z->batt_id = 3;
	t->z->version = 7;
	t->z->modell_ok = true;
	t->z->params_ok = true;
	t->z->n_params = M5_P_ANZAHL - 1;
	memcpy(t->z->modell, m5_test_lsn_modell, sizeof(t->z->modell));
	memcpy(t->z->params, m5_test_lsn, sizeof(m5_test_lsn));
	t->z->params[M5_P_CGAIN] = M5_CGAIN_RESET;

	t->m->dev = dev;
	t->m->map = devm_regmap_init(dev, &m5_att_bus, t->a, &m5_att_cfg);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->m->map);
	t->m->r_sns = 5000;
	t->m->stufe = MAX77759_FG_MODELL_LESEN;
	t->m->zellen = t->z;
	t->m->n_zellen = 1;
	t->m->zelle = 0;
	t->m->fertig = true;
	mutex_init(&t->m->lock);
	t->m->wirt.sperre = &t->a->sperre;
	t->m->wirt.chip_neu = m5_att_chip_neu;
	t->m->wirt.geaendert = m5_att_geaendert;
	t->m->wirt.ctx = t->a;

	memset(&t->e, 0, sizeof(t->e));
	t->e.brid = 3;
	memcpy(t->e.gmsr, m5_test_gmsr, sizeof(t->e.gmsr));
	t->e.cnhs = M5_TEST_CNHS;
}

static void m5_test_aufbauen(struct kunit *test, struct m5_test_aufbau *t)
{
	m5_test_aufbauen_name(test, t, "m5-attrappe");
}

struct m5_test_schreib {
	u8 reg;
	u16 wert;
};

/* Einzelübertragung: Register, dann das Wort mit dem niederen Byte zuerst */
static void m5_test_einzeln(struct kunit *test, const struct m5_attrappe *a,
			    int i, u8 reg, u16 wert)
{
	KUNIT_ASSERT_LT(test, i, a->n);
	KUNIT_EXPECT_EQ_MSG(test, a->prot[i].reg, reg, "Übertragung %d", i);
	KUNIT_EXPECT_EQ_MSG(test, a->prot[i].bytes, 2, "Übertragung %d", i);
	KUNIT_EXPECT_EQ_MSG(test, a->prot[i].roh[0], wert & 0xff,
			    "Übertragung %d, Register 0x%02x", i, reg);
	KUNIT_EXPECT_EQ_MSG(test, a->prot[i].roh[1], wert >> 8,
			    "Übertragung %d, Register 0x%02x", i, reg);
}

/* 0x62 und 0x63 in einer Übertragung */
static void m5_test_mlock(struct kunit *test, const struct m5_attrappe *a,
			  int i, bool frei)
{
	static const u8 auf[4] = { 0x59, 0x00, 0xc4, 0x00 };
	static const u8 zu[4] = { 0x00, 0x00, 0x00, 0x00 };

	KUNIT_ASSERT_LT(test, i, a->n);
	KUNIT_EXPECT_EQ_MSG(test, a->prot[i].reg, 0x62, "Übertragung %d", i);
	KUNIT_EXPECT_EQ_MSG(test, a->prot[i].bytes, 4, "Übertragung %d", i);
	KUNIT_EXPECT_MEMEQ_MSG(test, a->prot[i].roh, frei ? auf : zu, 4,
			       "Übertragung %d", i);
}

static void m5_test_block(struct kunit *test, const struct m5_attrappe *a,
			  int i)
{
	int k;

	KUNIT_ASSERT_LT(test, i, a->n);
	KUNIT_EXPECT_EQ_MSG(test, a->prot[i].reg, 0x80, "Übertragung %d", i);
	KUNIT_EXPECT_EQ_MSG(test, a->prot[i].bytes, 96, "Übertragung %d", i);
	/* 80 00 a5 50 b7 ... */
	KUNIT_EXPECT_EQ(test, a->block[0], 0x80);
	for (k = 0; k < M5_MODELL_WOERTER; k++) {
		KUNIT_EXPECT_EQ_MSG(test, a->block[1 + 2 * k],
				    m5_test_lsn_modell[k] & 0xff, "Wort %d", k);
		KUNIT_EXPECT_EQ_MSG(test, a->block[2 + 2 * k],
				    m5_test_lsn_modell[k] >> 8, "Wort %d", k);
	}
}

/* Folge nach Kennlinie und Sperren, mit den Lernwerten des Handys */
static const struct m5_test_schreib m5_test_folge_gmsr[] = {
	{ 0x05, 0x0000 },		/* RepCap = 0 */
	{ 0x2a, 0x0839 },		/* RelaxCfg */
	{ 0x60, 0x0080 },		/* Zusatzkonfiguration frei, NICHT 0x000F */
	{ 0x48, M5_TEST_VFSOC },	/* VFSOC0 = VFSOC */
	{ 0x28, 0x260e },		/* LearnCfg */
	{ 0x1d, 0x4217 },		/* Config */
	{ 0xbb, 0x0090 },		/* Config2 */
	{ 0x13, 0x5f00 },		/* FullSOCThr */
	{ 0x35, 0x0841 },		/* FullCapRep, GMSR */
	{ 0x18, 0x08d6 },		/* DesignCap */
	{ 0x46, 0x0c80 },		/* dPacc */
	{ 0x45, 0x0082 },		/* dQacc = FullCapNom >> 4 */
	{ 0x23, 0x0826 },		/* FullCapNom, GMSR */
	{ 0x3a, 0xa561 },		/* V_empty */
	{ 0x12, 0x2d00 }, { 0x22, 0x1400 }, { 0x32, 0x0780 }, { 0x42, 0x0680 },
	{ 0x38, 0x0757 },		/* RCOMP0, GMSR */
	{ 0x39, 0x1002 },		/* TempCo, GMSR */
	{ 0x3c, 0x2d00 },		/* TaskPeriod */
	{ 0x1e, 0x05a0 },		/* IChgTerm */
	{ 0x2c, 0xed51 }, { 0x2d, 0x1eba },	/* TGain, TOff */
	{ 0x2b, 0x3870 },		/* MiscCfg */
	{ 0x60, 0x0080 },
	{ 0x04, 0x0000 },		/* AtRate */
	{ 0xb6, 0x061c },		/* CV_MixCap = FullCapNom * 75 % */
	{ 0xb7, 0x0600 },		/* CV_HalfTime */
	{ 0x49, 0x2241 },		/* ConvgCfg */
	{ 0x60, 0x0000 },		/* sperren */
	{ 0xb9, 0x0014 },		/* TCurve */
	{ 0x29, 0xc623 },		/* FilterCfg */
	{ 0x2e, 0x0400 },		/* CGain */
	{ 0x02, 0x0780 },		/* Version 7 ins obere Byte von TAlrtTh */
	{ 0xbb, 0x00b0 },		/* Config2 | LdMdl */
	{ 0x00, 0x0080 },		/* POR löschen */
	{ 0x17, 0xbafe },		/* Cycles = CNHS * 2 */
};

static void m5_test_laden_folge(struct kunit *test)
{
	struct m5_test_aufbau t;
	struct m5_attrappe *a;
	int i, ret;

	m5_test_aufbauen(test, &t);
	a = t.a;
	a->dnr_lesungen = 2;

	ret = m5_laden_kern(t.m, t.z, &t.e);
	KUNIT_ASSERT_EQ(test, ret, 0);

	/* Bytefolge am Bus in genau dieser Reihenfolge */
	KUNIT_ASSERT_EQ(test, a->n, 3 + (int)ARRAY_SIZE(m5_test_folge_gmsr));
	m5_test_mlock(test, a, 0, true);
	m5_test_block(test, a, 1);
	m5_test_mlock(test, a, 2, false);
	for (i = 0; i < ARRAY_SIZE(m5_test_folge_gmsr); i++)
		m5_test_einzeln(test, a, 3 + i, m5_test_folge_gmsr[i].reg,
				m5_test_folge_gmsr[i].wert);

	KUNIT_EXPECT_EQ(test, a->bloecke, 1);
	KUNIT_EXPECT_EQ(test, a->resets, 0);
	KUNIT_EXPECT_EQ(test, a->verboten, 0);

	/* Endstand */
	KUNIT_EXPECT_EQ(test, a->reg[M5_STATUS], 0x0080);
	KUNIT_EXPECT_EQ(test, a->reg[M5_TALRTTH], 0x0780);
	KUNIT_EXPECT_EQ(test, a->reg[M5_CONFIG2], 0x0090);
	KUNIT_EXPECT_EQ(test, a->reg[0x1d], 0x4217);
	KUNIT_EXPECT_EQ(test, a->reg[M5_TASKPERIOD], 0x2d00);
	KUNIT_EXPECT_EQ(test, a->reg[M5_COMMAND], 0x0000);
	KUNIT_EXPECT_EQ(test, a->reg[M5_CYCLES], 0xbafe);
	KUNIT_EXPECT_FALSE(test, m5_att_frei(a));
	KUNIT_EXPECT_MEMEQ(test, &a->reg[M5_MODELL_START], m5_test_lsn_modell,
			   sizeof(m5_test_lsn_modell));
	/* IAvgEmpty steht im Gerätebaum, wird aber nicht geschrieben */
	KUNIT_EXPECT_EQ(test, a->reg[0x36], 0);
	KUNIT_EXPECT_TRUE(test, t.m->zustand_gueltig);
	KUNIT_EXPECT_TRUE(test, t.m->gmsr_eingesetzt);
	KUNIT_EXPECT_EQ(test, t.m->load_retry, 0);
	KUNIT_EXPECT_TRUE(test, max77759_fg_model_im_chip(t.m->map));
}

/* GMSR verworfen und CNHS leer: Startwerte des Gerätebaums, Cycles bleibt */
static void m5_test_laden_ohne_gmsr(struct kunit *test)
{
	struct m5_test_aufbau t;
	struct m5_attrappe *a;
	int i, n = ARRAY_SIZE(m5_test_folge_gmsr) - 1;

	m5_test_aufbauen(test, &t);
	a = t.a;
	t.e.gmsr[M5_GMSR_LAENGE - 1] ^= 1;
	t.e.cnhs = M5_CNHS_LEER;

	KUNIT_ASSERT_EQ(test, m5_laden_kern(t.m, t.z, &t.e), 0);
	KUNIT_ASSERT_EQ(test, a->n, 3 + n);
	for (i = 0; i < n; i++) {
		u16 wert = m5_test_folge_gmsr[i].wert;

		switch (m5_test_folge_gmsr[i].reg) {
		case 0x35:
		case 0x23:
			wert = 0x0921;
			break;
		case 0x45:
			wert = 0x0092;
			break;
		case 0x38:
			wert = 0x0760;
			break;
		case 0x39:
			wert = 0x0c02;
			break;
		case 0xb6:
			wert = 0x0921 * 75 / 100;
			break;
		}
		m5_test_einzeln(test, a, 3 + i, m5_test_folge_gmsr[i].reg,
				wert);
	}
	KUNIT_EXPECT_FALSE(test, t.m->gmsr_eingesetzt);
	KUNIT_EXPECT_EQ(test, a->reg[M5_CYCLES], 0x006c);
	KUNIT_EXPECT_EQ(test, a->reg[M5_STATUS], 0x0080);
	KUNIT_EXPECT_EQ(test, a->verboten, 0);
}

/* Zurücklesen der Kennlinie falsch: drei Versuche, dann Abbruch */
static void m5_test_laden_ruecklesen(struct kunit *test)
{
	struct m5_test_aufbau t;
	struct m5_attrappe *a;
	int i;

	m5_test_aufbauen(test, &t);
	a = t.a;
	a->kennlinie_verfaelschen = 100;

	KUNIT_EXPECT_EQ(test, m5_laden_kern(t.m, t.z, &t.e), -EIO);
	/* dreimal entsperren + Block, dann sperren; kein Parameter */
	KUNIT_ASSERT_EQ(test, a->n, 7);
	for (i = 0; i < 3; i++) {
		m5_test_mlock(test, a, 2 * i, true);
		KUNIT_EXPECT_EQ(test, a->prot[2 * i + 1].reg, 0x80);
		KUNIT_EXPECT_EQ(test, a->prot[2 * i + 1].bytes, 96);
	}
	m5_test_mlock(test, a, 6, false);
	KUNIT_EXPECT_EQ(test, a->bloecke, 3);
	KUNIT_EXPECT_FALSE(test, m5_att_frei(a));
	/* POR und alles andere unberührt */
	KUNIT_EXPECT_EQ(test, a->reg[M5_STATUS], 0x0082);
	KUNIT_EXPECT_EQ(test, a->reg[M5_TALRTTH], 0x7f80);
	KUNIT_EXPECT_EQ(test, a->reg[M5_REPCAP], 0x0700);
	KUNIT_EXPECT_EQ(test, a->reg[M5_TASKPERIOD], 0x1680);
	KUNIT_EXPECT_FALSE(test, t.m->zustand_gueltig);
	KUNIT_EXPECT_FALSE(test, max77759_fg_model_im_chip(t.m->map));
	KUNIT_EXPECT_STREQ(test, t.m->schritt, "Kennlinie");

	/* ein falscher Block: zweiter Versuch gelingt */
	m5_test_aufbauen_name(test, &t, "m5-attrappe-2");
	a = t.a;
	a->kennlinie_verfaelschen = 1;
	KUNIT_EXPECT_EQ(test, m5_laden_kern(t.m, t.z, &t.e), 0);
	KUNIT_EXPECT_EQ(test, a->bloecke, 2);
	KUNIT_EXPECT_EQ(test, a->n, 5 + (int)ARRAY_SIZE(m5_test_folge_gmsr));
	m5_test_mlock(test, a, 0, true);
	m5_test_mlock(test, a, 2, true);
	m5_test_mlock(test, a, 4, false);
	KUNIT_EXPECT_MEMEQ(test, &a->reg[M5_MODELL_START], m5_test_lsn_modell,
			   sizeof(m5_test_lsn_modell));
}

static void m5_test_laden_ldmdl(struct kunit *test)
{
	struct m5_test_aufbau t;
	struct m5_attrappe *a;

	/* Übernahme läuft schon: Abbruch ohne einen Schreibzugriff */
	m5_test_aufbauen(test, &t);
	a = t.a;
	a->reg[M5_CONFIG2] |= M5_CONFIG2_LDMDL;
	KUNIT_EXPECT_EQ(test, m5_laden_kern(t.m, t.z, &t.e), -EINVAL);
	KUNIT_EXPECT_EQ(test, a->n, 0);

	/* LdMdl bleibt stehen: Zeitüberschreitung, POR bleibt */
	m5_test_aufbauen_name(test, &t, "m5-attrappe-2");
	a = t.a;
	a->ldmdl_haengt = true;
	KUNIT_EXPECT_EQ(test, m5_laden_kern(t.m, t.z, &t.e), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, a->n, 2 + (int)ARRAY_SIZE(m5_test_folge_gmsr) - 1);
	KUNIT_EXPECT_TRUE(test, a->reg[M5_STATUS] & M5_STATUS_POR);
	KUNIT_EXPECT_EQ(test, a->reg[M5_CYCLES], 0x006c);
	KUNIT_EXPECT_FALSE(test, t.m->zustand_gueltig);
	KUNIT_EXPECT_FALSE(test, max77759_fg_model_im_chip(t.m->map));
}

static void m5_test_laden_plausibel(struct kunit *test)
{
	struct m5_test_aufbau t;
	struct m5_attrappe *a;
	/* Parameter bis Config2 | LdMdl je Durchlauf */
	const int durchlauf = ARRAY_SIZE(m5_test_folge_gmsr) - 2;

	/* einmal unplausibel: zweiter Durchlauf ohne neue Kennlinie */
	m5_test_aufbauen(test, &t);
	a = t.a;
	a->nom_verfaelschen = 1;
	KUNIT_EXPECT_EQ(test, m5_laden_kern(t.m, t.z, &t.e), 0);
	KUNIT_EXPECT_EQ(test, a->bloecke, 1);
	KUNIT_EXPECT_EQ(test, a->n, 3 + 2 * durchlauf + 2);
	KUNIT_EXPECT_EQ(test, t.m->load_retry, 0);
	KUNIT_EXPECT_EQ(test, a->reg[M5_STATUS], 0x0080);

	/* immer unplausibel: nach drei Durchläufen -ERANGE, POR bleibt */
	m5_test_aufbauen_name(test, &t, "m5-attrappe-2");
	a = t.a;
	a->nom_verfaelschen = 100;
	KUNIT_EXPECT_EQ(test, m5_laden_kern(t.m, t.z, &t.e), -ERANGE);
	KUNIT_EXPECT_EQ(test, a->n, 3 + 3 * durchlauf);
	KUNIT_EXPECT_EQ(test, t.m->load_retry, M5_VERSUCHE);
	KUNIT_EXPECT_TRUE(test, a->reg[M5_STATUS] & M5_STATUS_POR);
	KUNIT_EXPECT_FALSE(test, t.m->zustand_gueltig);
}

static void m5_test_zuruecksetzen(struct kunit *test)
{
	struct m5_test_aufbau t;
	struct m5_attrappe *a;
	int n;

	m5_test_aufbauen(test, &t);
	a = t.a;
	KUNIT_ASSERT_EQ(test, m5_laden_kern(t.m, t.z, &t.e), 0);
	KUNIT_ASSERT_TRUE(test, max77759_fg_model_im_chip(t.m->map));
	n = a->n;
	a->dnr_lesungen = 3;

	KUNIT_EXPECT_EQ(test, m5_zuruecksetzen(t.m), 0);
	/* genau ein Schreibzugriff: 0x60 = 0x000F */
	KUNIT_ASSERT_EQ(test, a->n, n + 1);
	m5_test_einzeln(test, a, n, 0x60, 0x000f);
	KUNIT_EXPECT_EQ(test, a->resets, 1);
	KUNIT_EXPECT_EQ(test, a->reg[M5_STATUS], 0x0002);
	KUNIT_EXPECT_EQ(test, a->reg[M5_TALRTTH], 0x7f80);
	KUNIT_EXPECT_EQ(test, a->reg[M5_TASKPERIOD], 0x1680);
	KUNIT_EXPECT_FALSE(test, max77759_fg_model_im_chip(t.m->map));
	KUNIT_EXPECT_FALSE(test, t.m->zustand_gueltig);
	KUNIT_EXPECT_TRUE(test, t.m->reset.ok);
	KUNIT_EXPECT_EQ(test, a->chip_neu_reset, 1);
	KUNIT_EXPECT_EQ(test, a->chip_neu_modell, 0);
	KUNIT_EXPECT_TRUE(test, a->chip_neu_gesperrt);
	KUNIT_EXPECT_EQ(test, a->geaendert, 1);
	KUNIT_EXPECT_FALSE(test, mutex_is_locked(&a->sperre));
	KUNIT_EXPECT_EQ(test, a->verboten, 0);
}

static void m5_test_sperre(struct kunit *test)
{
	const enum m5_urteil por = M5_URTEIL_LADEN_POR;

	KUNIT_EXPECT_EQ(test, m5_laden_sperre(por, 0x3f80, 0x3c00, -60000,
					      false), M5_FREI);
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(por, 40 << 8, 80 << 8, 50000,
					      false), M5_FREI);
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(por, (40 << 8) - 1, 0x3c00, 0,
					      false), M5_SPERRE_SOC_TIEF);
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(por, 0x3c00, (40 << 8) - 1, 0,
					      false), M5_SPERRE_SOC_TIEF);
	/* Stand des Handys heute: RepSOC 100 %, VFSOC 95,5 % */
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(por, 0x63fb, 0x5f80, 0, false),
			M5_SPERRE_SOC_HOCH);
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(por, 0x3c00, (80 << 8) + 1, 0,
					      false), M5_SPERRE_SOC_HOCH);
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(por, 0x3c00, 0x3c00, 50001,
					      false), M5_SPERRE_LADER);
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(M5_URTEIL_IN_ORDNUNG, 0x3c00,
					      0x3c00, 0, false),
			M5_SPERRE_GELADEN);
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(M5_URTEIL_LADEN_VERSION, 0x3c00,
					      0x3c00, 0, false), M5_FREI);
	/* laden_erzwingen übergeht alle Bedingungen */
	KUNIT_EXPECT_EQ(test, m5_laden_sperre(M5_URTEIL_IN_ORDNUNG, 0x63fb,
					      0x0100, 2000000, true), M5_FREI);

	/* 5 mOhm: 312,5 µA je Schritt, Vorzeichen: positiv lädt */
	KUNIT_EXPECT_EQ(test, m5_strom_ua(0x0100, 5000), 80000);
	KUNIT_EXPECT_EQ(test, m5_strom_ua(0xff00, 5000), -80000);
	KUNIT_EXPECT_EQ(test, m5_strom_ua(0x0100, 0), 0);
}

static int m5_test_init(struct kunit_suite *suite)
{
	crc8_populate_msb(m5_crc8_tab, M5_CRC8_POLYNOM);
	return 0;
}

static struct kunit_case m5_test_faelle[] = {
	KUNIT_CASE(m5_test_crc8),
	KUNIT_CASE(m5_test_gmsr_dekodieren),
	KUNIT_CASE(m5_test_gmsr_pruefen),
	KUNIT_CASE(m5_test_gmsr_einsetzen),
	KUNIT_CASE(m5_test_zellwahl),
	KUNIT_CASE(m5_test_parameter),
	KUNIT_CASE(m5_test_umrechnung),
	KUNIT_CASE(m5_test_urteil),
	KUNIT_CASE(m5_test_sperre),
	KUNIT_CASE_SLOW(m5_test_laden_folge),
	KUNIT_CASE_SLOW(m5_test_laden_ohne_gmsr),
	KUNIT_CASE_SLOW(m5_test_laden_ruecklesen),
	KUNIT_CASE_SLOW(m5_test_laden_ldmdl),
	KUNIT_CASE_SLOW(m5_test_laden_plausibel),
	KUNIT_CASE_SLOW(m5_test_zuruecksetzen),
	{}
};

static struct kunit_suite m5_test_suite = {
	.name = "max77759_fg_model",
	.suite_init = m5_test_init,
	.test_cases = m5_test_faelle,
};
kunit_test_suite(m5_test_suite);

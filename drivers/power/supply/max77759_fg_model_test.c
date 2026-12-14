// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit für max77759_fg_model.c (wird dort eingebunden): CRC8,
 * GMSR-Dekodierung und -Prüfung, Zellwahl, Umrechnungen.
 */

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
	{}
};

static struct kunit_suite m5_test_suite = {
	.name = "max77759_fg_model",
	.suite_init = m5_test_init,
	.test_cases = m5_test_faelle,
};
kunit_test_suite(m5_test_suite);

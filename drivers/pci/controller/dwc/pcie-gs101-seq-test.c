// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit-Tests für pcie-gs101-seq.c und die erzeugten PHY-Abläufe in
 * pcie-gs101-cal.c (Spec C.1, Abschnitt 3.6). Statt MMIO liegen die
 * „Register“ in normalem Speicher. Geprüft wird gegen Eckwerte aus Googles
 * pcie-exynos-gs101-rc-cal.c, die nicht vom Generator stammen: Reset-Folge im
 * ELBI, Anfang und Ende der Folge, Zahl der PHY-Schreibzugriffe (111),
 * eine Lane, RMW-Masken (Vergiftungslauf) und das Paar pwrdn/pwrdn_clear.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <kunit/test.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/exynos-pci-noti.h>

#include "pcie-gs101-seq.h"

#define RG_SIZE		0x2000		/* ELBI bis 0x1408, PHY bis 0x1250 */

struct fix {
	u32 *rg[GS101_PCIE_RG_COUNT];
	void __iomem *base[GS101_PCIE_RG_COUNT];
};

static struct fix *fix_new(struct kunit *test, u32 fill)
{
	struct fix *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, f);
	for (i = 0; i < GS101_PCIE_RG_COUNT; i++) {
		f->rg[i] = kunit_kzalloc(test, RG_SIZE, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, f->rg[i]);
		for (j = 0; j < RG_SIZE / 4; j++)
			f->rg[i][j] = fill;
		f->base[i] = (void __force __iomem *)f->rg[i];
	}
	return f;
}

static u32 reg(struct fix *f, int rg, u32 off)
{
	return f->rg[rg][off / 4];
}

static bool op_eq(const struct gs101_pcie_op *a, const struct gs101_pcie_op *b)
{
	if (a->kind != b->kind)
		return false;
	if (a->kind == GS101_PCIE_OP_DELAY)
		return a->val == b->val;
	return a->rg == b->rg && a->off == b->off && a->mask == b->mask && a->val == b->val;
}

/* Ausführer: Schreiben, RMW nur innerhalb der Maske, Warten, fehlender Bereich */
static void gs101_pcie_test_run(struct kunit *test)
{
	static const struct gs101_pcie_op ops[] = {
		GS101_PCIE_W(GS101_PCIE_RG_PHY, 0x010, 0x12345678),
		GS101_PCIE_RMW(GS101_PCIE_RG_PHY, 0x010, 0x0000FF00, 0x0000AB00),
		GS101_PCIE_DELAY(1),
		GS101_PCIE_RMW(GS101_PCIE_RG_ELBI, 0x020, 0xF0, 0x5A),	/* Bits außerhalb der Maske bleiben */
	};
	const struct gs101_pcie_seq seq = { ops, ARRAY_SIZE(ops) };
	struct fix *f = fix_new(test, 0);

	KUNIT_EXPECT_EQ(test, gs101_pcie_seq_run(f->base, &seq), 0);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_PHY, 0x010), 0x1234AB78U);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_ELBI, 0x020), 0x50U);

	f->base[GS101_PCIE_RG_ELBI] = NULL;
	KUNIT_EXPECT_EQ(test, gs101_pcie_seq_run(f->base, &seq), -EINVAL);
}

/* phy_config: Anfang, Reset-Folge im ELBI, Ende – Werte aus der Android-CAL */
static void gs101_pcie_test_phy_config_shape(struct kunit *test)
{
	static const struct gs101_pcie_op head[] = {
		GS101_PCIE_W(GS101_PCIE_RG_PHY, 0x0D8, 0x28),		/* Eingangstakt */
		GS101_PCIE_RMW(GS101_PCIE_RG_PCS, 0x008, BIT(7), BIT(7)),	/* MUX-Glitch-W/A */
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1404, 1),		/* CMN/INIT/PORT-RST */
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1408, 1),
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1400, 1),
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1404, 0),
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1408, 0),
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1400, 0),
		GS101_PCIE_DELAY(10),
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1404, 1),
		GS101_PCIE_DELAY(10),
		GS101_PCIE_W(GS101_PCIE_RG_PHY, 0x018, 0x50),		/* erste PMA-Zeile */
	};
	static const struct gs101_pcie_op tail[] = {
		GS101_PCIE_W(GS101_PCIE_RG_PCS, 0x004, 0x00),
		GS101_PCIE_W(GS101_PCIE_RG_PCS, 0x154, 0x700D5),
		GS101_PCIE_W(GS101_PCIE_RG_PCS, 0x150, 0x300FF),
		GS101_PCIE_W(GS101_PCIE_RG_PCS, 0x170, 0x40),
		GS101_PCIE_RMW(GS101_PCIE_RG_PCS, 0x008, BIT(4) | BIT(5), BIT(4)),
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1400, 1),		/* CMN/PORT-RST frei */
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x1408, 1),
		GS101_PCIE_RMW(GS101_PCIE_RG_PHY, 0x5D0, BIT(4) | BIT(3), BIT(4)),	/* XO */
		GS101_PCIE_W(GS101_PCIE_RG_PHY, 0xBF4, 0x04),		/* AFC neu starten */
	};
	const struct gs101_pcie_seq *s = &gs101_pcie_phy_config;
	unsigned int i, phy_w = 0, t0;

	KUNIT_ASSERT_GE(test, s->n, (unsigned int)(ARRAY_SIZE(head) + ARRAY_SIZE(tail)));
	for (i = 0; i < ARRAY_SIZE(head); i++)
		KUNIT_EXPECT_TRUE_MSG(test, op_eq(&s->ops[i], &head[i]), "Anfang, Schritt %u", i);
	t0 = s->n - ARRAY_SIZE(tail);
	for (i = 0; i < ARRAY_SIZE(tail); i++)
		KUNIT_EXPECT_TRUE_MSG(test, op_eq(&s->ops[t0 + i], &tail[i]), "Ende, Schritt %u", i);

	for (i = 0; i < s->n; i++) {
		const struct gs101_pcie_op *op = &s->ops[i];

		if (op->kind == GS101_PCIE_OP_WRITE && op->rg == GS101_PCIE_RG_PHY)
			phy_w++;
		/* eine Lane: nichts im Bereich der zweiten Lane (+0x800 ab 0x800) */
		if (op->kind != GS101_PCIE_OP_DELAY && op->rg == GS101_PCIE_RG_PHY)
			KUNIT_EXPECT_LT_MSG(test, op->off, 0x1000, "Schritt %u", i);
		if (op->kind != GS101_PCIE_OP_DELAY && op->rg == GS101_PCIE_RG_PCS)
			KUNIT_EXPECT_LT_MSG(test, op->off, 0x800, "Schritt %u", i);
	}
	KUNIT_EXPECT_EQ(test, phy_w, 111U);	/* Android-CAL ohne Kommentare */
}

/* Vergiftungslauf: RMW setzt/löscht nur die vorgesehenen Bits; letzte Werte gelten */
static void gs101_pcie_test_phy_config_poison(struct kunit *test)
{
	struct fix *ones = fix_new(test, 0xFFFFFFFF);
	struct fix *zero = fix_new(test, 0);

	KUNIT_ASSERT_EQ(test, gs101_pcie_seq_run(ones->base, &gs101_pcie_phy_config), 0);
	KUNIT_ASSERT_EQ(test, gs101_pcie_seq_run(zero->base, &gs101_pcie_phy_config), 0);

	KUNIT_EXPECT_EQ(test, reg(ones, GS101_PCIE_RG_PCS, 0x008), 0xFFFFFFDFU);	/* Bit 5 aus */
	KUNIT_EXPECT_EQ(test, reg(zero, GS101_PCIE_RG_PCS, 0x008), 0x90U);	/* Bit 7 + Bit 4 */
	KUNIT_EXPECT_EQ(test, reg(ones, GS101_PCIE_RG_PHY, 0x5D0), 0xFFFFFFF7U);	/* Bit 3 aus */
	KUNIT_EXPECT_EQ(test, reg(zero, GS101_PCIE_RG_PHY, 0x5D0), 0x10U);
	/* TX pre_lvl überschreibt die früheren Werte 0x08 und 0x0F */
	KUNIT_EXPECT_EQ(test, reg(ones, GS101_PCIE_RG_PHY, 0x82C), 0x4FU);
	/* Reset-Freigabe am Ende */
	KUNIT_EXPECT_EQ(test, reg(zero, GS101_PCIE_RG_ELBI, 0x1400), 1U);
	KUNIT_EXPECT_EQ(test, reg(zero, GS101_PCIE_RG_ELBI, 0x1404), 1U);
	KUNIT_EXPECT_EQ(test, reg(zero, GS101_PCIE_RG_ELBI, 0x1408), 1U);
}

/* pwrdn und pwrdn_clear: dieselben Register, clear setzt alles auf 0 zurück */
static void gs101_pcie_test_pwrdn_pair(struct kunit *test)
{
	const struct gs101_pcie_seq *dn = &gs101_pcie_phy_pwrdn;
	const struct gs101_pcie_seq *clr = &gs101_pcie_phy_pwrdn_clear;
	struct fix *f = fix_new(test, 0xFFFFFFFF);
	unsigned int i, j, writes = 0;

	for (i = 0; i < dn->n; i++) {
		bool found = false;

		if (dn->ops[i].kind != GS101_PCIE_OP_WRITE)
			continue;
		writes++;
		for (j = 0; j < clr->n; j++)
			found |= clr->ops[j].kind == GS101_PCIE_OP_WRITE &&
				 clr->ops[j].off == dn->ops[i].off && clr->ops[j].val == 0;
		KUNIT_EXPECT_TRUE_MSG(test, found, "pwrdn 0x%03x fehlt in pwrdn_clear",
				      dn->ops[i].off);
	}
	KUNIT_EXPECT_EQ(test, writes, 17U);
	/* pwrdn endet mit „PMA aus“ (0x400 Bit 7), clear beginnt mit dem Eingangstakt */
	KUNIT_EXPECT_TRUE(test, op_eq(&dn->ops[dn->n - 1],
		&(struct gs101_pcie_op)GS101_PCIE_RMW(GS101_PCIE_RG_PHY, 0x400, BIT(7), 0)));
	KUNIT_EXPECT_TRUE(test, op_eq(&clr->ops[0],
		&(struct gs101_pcie_op)GS101_PCIE_W(GS101_PCIE_RG_PHY, 0x0D8, 0x28)));
	KUNIT_EXPECT_TRUE(test, op_eq(&clr->ops[1],
		&(struct gs101_pcie_op)GS101_PCIE_DELAY(1000)));

	KUNIT_ASSERT_EQ(test, gs101_pcie_seq_run(f->base, dn), 0);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_PHY, 0x400), 0xFFFFFF7FU);
	KUNIT_ASSERT_EQ(test, gs101_pcie_seq_run(f->base, clr), 0);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_PHY, 0x404), 0U);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_PHY, 0x1250), 0U);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_PHY, 0x0D8), 0x28U);
}

static void gs101_pcie_test_next_step(struct kunit *test)
{
	static const struct {
		u32 ltssm, speed, max;
		unsigned int tries;
		enum gs101_pcie_next want;
	} c[] = {
		{ GS101_LTSSM_L0, 2, 2, 1, GS101_PCIE_NEXT_UP },
		{ GS101_LTSSM_L0 | 0x40, 2, 2, 1, GS101_PCIE_NEXT_UP },	/* Bits über der Maske */
		{ GS101_LTSSM_L0, 1, 2, 1, GS101_PCIE_NEXT_RETRY },	/* zu langsam */
		{ GS101_LTSSM_L0, 1, 2, 9, GS101_PCIE_NEXT_RETRY },
		{ GS101_LTSSM_L0, 1, 2, 10, GS101_PCIE_NEXT_UP },	/* letzter Versuch: nehmen */
		{ GS101_LTSSM_L0, 1, 1, 1, GS101_PCIE_NEXT_UP },	/* Gen1 gewünscht */
		{ 0x00, 0, 2, 1, GS101_PCIE_NEXT_RETRY },		/* DETECT_QUIET */
		{ 0x02, 0, 2, 9, GS101_PCIE_NEXT_RETRY },
		{ 0x02, 0, 2, 10, GS101_PCIE_NEXT_GIVE_UP },
		{ GS101_LTSSM_L1_IDLE, 2, 2, 1, GS101_PCIE_NEXT_RETRY },	/* Aufbau verlangt L0 */
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(c); i++)
		KUNIT_EXPECT_EQ_MSG(test, gs101_pcie_next_step(c[i].ltssm, c[i].speed, c[i].max,
							       c[i].tries),
				    c[i].want, "Fall %u", i);
}

static void gs101_pcie_test_ltssm(struct kunit *test)
{
	KUNIT_EXPECT_STREQ(test, gs101_pcie_ltssm_name(0x11), "L0");
	KUNIT_EXPECT_STREQ(test, gs101_pcie_ltssm_name(0x00), "DETECT_QUIET");
	KUNIT_EXPECT_STREQ(test, gs101_pcie_ltssm_name(0x1f), "HOT_RESET");
	KUNIT_EXPECT_STREQ(test, gs101_pcie_ltssm_name(0x3f), "?");
	KUNIT_EXPECT_FALSE(test, gs101_pcie_ltssm_up(0x10));
	KUNIT_EXPECT_TRUE(test, gs101_pcie_ltssm_up(0x11));
	KUNIT_EXPECT_TRUE(test, gs101_pcie_ltssm_up(0x14));
	KUNIT_EXPECT_FALSE(test, gs101_pcie_ltssm_up(0x15));
}

/* Eigen ist nur, was gesetzt UND freigegeben ist (Review C.1: IRQ2 meldet 0x30000000 dauerhaft) */
static void gs101_pcie_test_irq_owned(struct kunit *test)
{
	static const struct {
		u32 st[3], en[3], want;
	} c[] = {
		{ { 0, 0, 0x30000000 }, { 0x154000, 0x400, 0x01000000 }, 0 },	/* r31-Ruhezustand */
		{ { 0, BIT(10), 0x30000000 }, { 0x154000, 0x400, 0x01000000 }, BIT(10) },	/* Link-Abbruch */
		{ { BIT(14), 0, 0 }, { 0x154000, 0x400, 0x01000000 }, BIT(14) },	/* INTA */
		{ { BIT(14), 0, 0 }, { 0, 0, 0 }, 0 },				/* aus: nichts eigen */
		{ { 0, 0, BIT(24) }, { 0, 0, BIT(24) }, BIT(24) },		/* CPL-Timeout */
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(c); i++)
		KUNIT_EXPECT_EQ_MSG(test, gs101_pcie_irq_owned(c[i].st, c[i].en), c[i].want,
				    "Fall %u", i);
}

/* Vor dem PHY-Aufbau: LTSSM aus (Warmstart ohne .shutdown) und alle IRQ-Freigaben 0 */
static void gs101_pcie_test_core_pre(struct kunit *test)
{
	struct fix *f = fix_new(test, 0xFFFFFFFF);
	const struct gs101_pcie_seq *s = &gs101_pcie_core_pre;

	KUNIT_ASSERT_GE(test, s->n, 1U);
	KUNIT_EXPECT_TRUE(test, op_eq(&s->ops[0],
		&(struct gs101_pcie_op)GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x054, 0)));
	KUNIT_ASSERT_EQ(test, gs101_pcie_seq_run(f->base, s), 0);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_ELBI, 0x054), 0U);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_ELBI, 0x010), 0U);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_ELBI, 0x014), 0U);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_ELBI, 0x018), 0U);
}

/* C.2: Kompatibilitätsschicht für bcmdhd – nur Kanal 1 */
static void gs101_pcie_test_compat_ch(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_pcie_compat_ch(1), 0);
	KUNIT_EXPECT_EQ(test, gs101_pcie_compat_ch(0), -ENODEV);
	KUNIT_EXPECT_EQ(test, gs101_pcie_compat_ch(2), -ENODEV);
	KUNIT_EXPECT_EQ(test, gs101_pcie_compat_ch(-1), -ENODEV);
}

/* pm_resume: aus → Strom + Link; kein Endgerät → Bus scannen; alles da → nichts */
static void gs101_pcie_test_resume_action(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_pcie_resume_action(true, true), 0U);
	KUNIT_EXPECT_EQ(test, gs101_pcie_resume_action(true, false), GS101_PCIE_RES_SCAN);
	KUNIT_EXPECT_EQ(test, gs101_pcie_resume_action(false, true), GS101_PCIE_RES_AN);
	KUNIT_EXPECT_EQ(test, gs101_pcie_resume_action(false, false),
			GS101_PCIE_RES_AN | GS101_PCIE_RES_SCAN);
}

/* pm_suspend: an → aus; Endgerät ohne Treiber zusätzlich entfernen (nach rmmod) */
static void gs101_pcie_test_suspend_action(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_pcie_suspend_action(true, true, true), GS101_PCIE_SUS_AUS);
	KUNIT_EXPECT_EQ(test, gs101_pcie_suspend_action(true, true, false),
			GS101_PCIE_SUS_AUS | GS101_PCIE_SUS_ENTFERNEN);
	KUNIT_EXPECT_EQ(test, gs101_pcie_suspend_action(true, false, false), GS101_PCIE_SUS_AUS);
	KUNIT_EXPECT_EQ(test, gs101_pcie_suspend_action(false, true, true), 0U);
	KUNIT_EXPECT_EQ(test, gs101_pcie_suspend_action(false, true, false),
			GS101_PCIE_SUS_ENTFERNEN);
	KUNIT_EXPECT_EQ(test, gs101_pcie_suspend_action(false, false, false), 0U);
}

/* Abfrage für bcmdhds späte PM-Rückrufe: fremder Kanal/keine Instanz nie „an“ */
static void gs101_pcie_test_link_zustand(struct kunit *test)
{
	/* fremder Kanal oder keine Instanz: -ENODEV, nie „an“ */
	KUNIT_EXPECT_EQ(test, gs101_pcie_link_zustand(-ENODEV, true, true), -ENODEV);
	KUNIT_EXPECT_EQ(test, gs101_pcie_link_zustand(0, false, true), -ENODEV);
	KUNIT_EXPECT_EQ(test, gs101_pcie_link_zustand(0, true, false), 0);
	KUNIT_EXPECT_EQ(test, gs101_pcie_link_zustand(0, true, true), 1);
}

static void gs101_pcie_test_cb(struct exynos_pcie_notify *n)
{
}

/* genau ein Abonnent; ohne Rückruf ungültig; fremdes Abmelden abgelehnt */
static void gs101_pcie_test_event_sub(struct kunit *test)
{
	struct exynos_pcie_register_event a = {
		.events = EXYNOS_PCIE_EVENT_LINKDOWN, .callback = gs101_pcie_test_cb,
	};
	struct exynos_pcie_register_event b = a;
	struct exynos_pcie_register_event ohne = { .events = EXYNOS_PCIE_EVENT_LINKDOWN };
	struct exynos_pcie_register_event *slot = NULL;

	KUNIT_EXPECT_EQ(test, gs101_pcie_event_set(&slot, NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_pcie_event_set(&slot, &ohne), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_pcie_event_set(&slot, &a), 0);
	KUNIT_EXPECT_PTR_EQ(test, slot, &a);
	KUNIT_EXPECT_EQ(test, gs101_pcie_event_set(&slot, &a), 0);
	KUNIT_EXPECT_EQ(test, gs101_pcie_event_set(&slot, &b), -EBUSY);
	KUNIT_EXPECT_EQ(test, gs101_pcie_event_clear(&slot, &b), -EINVAL);
	KUNIT_EXPECT_PTR_EQ(test, slot, &a);
	KUNIT_EXPECT_EQ(test, gs101_pcie_event_clear(&slot, &a), 0);
	KUNIT_EXPECT_NULL(test, slot);
	KUNIT_EXPECT_EQ(test, gs101_pcie_event_clear(&slot, &a), -EINVAL);
}

/* Ereignis nur an einen Abonnenten, der es bestellt hat */
static void gs101_pcie_test_event_wanted(struct kunit *test)
{
	struct exynos_pcie_register_event beide = {
		.events = EXYNOS_PCIE_EVENT_LINKDOWN | EXYNOS_PCIE_EVENT_CPL_TIMEOUT,
		.callback = gs101_pcie_test_cb,
	};
	struct exynos_pcie_register_event nur_ld = {
		.events = EXYNOS_PCIE_EVENT_LINKDOWN, .callback = gs101_pcie_test_cb,
	};

	KUNIT_EXPECT_TRUE(test, gs101_pcie_event_wanted(&beide, EXYNOS_PCIE_EVENT_LINKDOWN));
	KUNIT_EXPECT_TRUE(test, gs101_pcie_event_wanted(&beide, EXYNOS_PCIE_EVENT_CPL_TIMEOUT));
	KUNIT_EXPECT_FALSE(test, gs101_pcie_event_wanted(&nur_ld, EXYNOS_PCIE_EVENT_CPL_TIMEOUT));
	KUNIT_EXPECT_FALSE(test, gs101_pcie_event_wanted(NULL, EXYNOS_PCIE_EVENT_LINKDOWN));
}

static struct kunit_case gs101_pcie_cases[] = {
	KUNIT_CASE(gs101_pcie_test_irq_owned),
	KUNIT_CASE(gs101_pcie_test_core_pre),
	KUNIT_CASE(gs101_pcie_test_run),
	KUNIT_CASE(gs101_pcie_test_phy_config_shape),
	KUNIT_CASE(gs101_pcie_test_phy_config_poison),
	KUNIT_CASE(gs101_pcie_test_pwrdn_pair),
	KUNIT_CASE(gs101_pcie_test_next_step),
	KUNIT_CASE(gs101_pcie_test_ltssm),
	KUNIT_CASE(gs101_pcie_test_compat_ch),
	KUNIT_CASE(gs101_pcie_test_resume_action),
	KUNIT_CASE(gs101_pcie_test_suspend_action),
	KUNIT_CASE(gs101_pcie_test_link_zustand),
	KUNIT_CASE(gs101_pcie_test_event_sub),
	KUNIT_CASE(gs101_pcie_test_event_wanted),
	{}
};

static struct kunit_suite gs101_pcie_suite = {
	.name = "pcie-gs101",
	.test_cases = gs101_pcie_cases,
};
kunit_test_suite(gs101_pcie_suite);

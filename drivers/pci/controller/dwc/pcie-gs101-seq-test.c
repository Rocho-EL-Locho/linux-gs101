// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit-Tests für pcie-gs101-seq.c und die erzeugten PHY-Abläufe in
 * pcie-gs101-cal.c (Spec C.1, Abschnitt 3.6). Statt MMIO liegen die
 * „Register“ in normalem Speicher. Geprüft wird gegen Eckwerte aus Googles
 * pcie-exynos-gs101-rc-cal.c, die nicht vom Generator stammen: Reset-Folge im
 * ELBI, Anfang und Ende der Folge, Zahl der PHY-Schreibzugriffe (111),
 * eine Lane, RMW-Masken (Vergiftungslauf) und das Paar pwrdn/pwrdn_clear.
 * Dazu L1ss (Plan docs/wlan/2026-11-24-pcie-l1ss-portierungsplan.md): der
 * I/A-Ablauf, die Sperrmaske und die Ein-/Ausschaltfolge gegen Androids
 * pcie-exynos-rc.c.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <kunit/test.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/exynos-pci-ctrl.h>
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

/*
 * Kanal 0 (Modem): zwei Lanes. Jeder Schritt an Lane 1 steht mit demselben
 * Wert 0x800 weiter; dazu kommt nur, was schon die eine Lane hat.
 */
static void gs101_pcie_test_phy_config_2l(struct kunit *test)
{
	const struct gs101_pcie_seq *s = &gs101_pcie_phy_config_2l;
	struct fix *f1 = fix_new(test, 0);
	struct fix *f2 = fix_new(test, 0);
	unsigned int i, phy_w = 0, lane1 = 0;
	u32 off;

	for (i = 0; i < s->n; i++) {
		if (s->ops[i].kind != GS101_PCIE_OP_WRITE || s->ops[i].rg != GS101_PCIE_RG_PHY)
			continue;
		phy_w++;
		lane1 += s->ops[i].off >= 0x1000;
	}
	KUNIT_EXPECT_EQ(test, lane1, 85U);		/* Schleifenrumpf der CAL */
	KUNIT_EXPECT_EQ(test, phy_w, 111U + 85U);

	KUNIT_ASSERT_EQ(test, gs101_pcie_seq_run(f1->base, &gs101_pcie_phy_config), 0);
	KUNIT_ASSERT_EQ(test, gs101_pcie_seq_run(f2->base, s), 0);
	for (off = 0; off < 0x1000; off += 4)
		KUNIT_EXPECT_EQ_MSG(test, reg(f2, GS101_PCIE_RG_PHY, off),
				    reg(f1, GS101_PCIE_RG_PHY, off), "Lane 0, 0x%x", off);
	/* 0xBF4 (AFC) setzt die CAL erst nach der Schleife, nur an Lane 0 */
	for (off = 0x800; off < 0x1000; off += 4)
		KUNIT_EXPECT_EQ_MSG(test, reg(f2, GS101_PCIE_RG_PHY, off + 0x800),
				    off == 0xbf4 ? 0 : reg(f1, GS101_PCIE_RG_PHY, off),
				    "Lane 1, 0x%x", off);
	for (off = 0; off < 0x800; off += 4)
		KUNIT_EXPECT_EQ_MSG(test, reg(f2, GS101_PCIE_RG_PCS, off + 0x800),
				    reg(f1, GS101_PCIE_RG_PCS, off), "PCS 0x%x", off);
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
	KUNIT_EXPECT_FALSE(test, gs101_pcie_ltssm_up(0x0c));
	KUNIT_EXPECT_TRUE(test, gs101_pcie_ltssm_up(0x0d));
	KUNIT_EXPECT_TRUE(test, gs101_pcie_ltssm_up(0x10));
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

/* Kompatibilitätsschicht: Kanal 0 (cpif) und 1 (bcmdhd), sonst nichts */
static void gs101_pcie_test_compat_ch(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_pcie_compat_ch(1), 0);
	KUNIT_EXPECT_EQ(test, gs101_pcie_compat_ch(0), 0);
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

/*
 * I/A-Sequenzer gegen Androids exynos_pcie_rc_use_ia (pcie-exynos-rc.c
 * :2530–2655), hier von Hand abgeschrieben, nicht vom Generator: erst die
 * Interruptauswahl im ELBI, dann Basen und Schleifenintervall, die 32 Worte
 * SQ0–SQ15 in aufsteigender Folge, zuletzt das Einschalten.
 */
static void gs101_pcie_test_ia(struct kunit *test)
{
	static const u32 sq[32] = {
		0x50000004, 0x00000100, 0x20420008, 0x00000100,	/* SQ0, SQ1 */
		0x50000004, 0x00000400, 0x10000008, 0x00000000,	/* SQ2, SQ3 */
		0x40020008, 0x00000100, 0x50000004, 0x000000F0,	/* SQ4, SQ5 */
		0x20D10FC0, 0x000000F0, 0x40010A48, 0x00000020,	/* SQ6, SQ7 */
		0x40010A48, 0x00000030, 0x40010A48, 0x00000000,	/* SQ8, SQ9 */
		0x40010BF4, 0x00000005, 0x40010BF4, 0x00000004,	/* SQ10, SQ11 */
		0x30010FC0, 0x000000F0, 0x40010BF4, 0x00000005,	/* SQ12, SQ13 */
		0x40000008, 0x00000400, 0x80000000, 0x00000000,	/* SQ14, SQ15 */
	};
	static const struct gs101_pcie_op kopf[] = {
		GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x388, 0x400),
		GS101_PCIE_W(GS101_PCIE_RG_IA, 0x030, 0x14520000),
		GS101_PCIE_W(GS101_PCIE_RG_IA, 0x034, 0x14550000),
		GS101_PCIE_W(GS101_PCIE_RG_IA, 0x038, 0x14500000),
		GS101_PCIE_W(GS101_PCIE_RG_IA, 0x040, 0x00023000),
	};
	const struct gs101_pcie_op ende = GS101_PCIE_W(GS101_PCIE_RG_IA, 0x000, 0x1);
	const struct gs101_pcie_seq *seq = &gs101_pcie_ia;
	struct fix *f = fix_new(test, 0);
	unsigned int i;

	KUNIT_ASSERT_EQ(test, seq->n, ARRAY_SIZE(kopf) + ARRAY_SIZE(sq) + 1);
	for (i = 0; i < ARRAY_SIZE(kopf); i++)
		KUNIT_EXPECT_TRUE_MSG(test, op_eq(&seq->ops[i], &kopf[i]), "Kopf %u", i);
	for (i = 0; i < ARRAY_SIZE(sq); i++) {
		const struct gs101_pcie_op soll =
			GS101_PCIE_W(GS101_PCIE_RG_IA, 0x100 + 4 * i, sq[i]);

		KUNIT_EXPECT_TRUE_MSG(test, op_eq(&seq->ops[ARRAY_SIZE(kopf) + i], &soll),
				      "SQ-Wort %u", i);
	}
	KUNIT_EXPECT_TRUE(test, op_eq(&seq->ops[seq->n - 1], &ende));

	/* ohne den I/A-Bereich (älteres DT) läuft der Ablauf nicht */
	KUNIT_EXPECT_EQ(test, gs101_pcie_seq_run(f->base, seq), 0);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_IA, 0x000), 1U);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_PHY, 0x000), 0U);
	KUNIT_EXPECT_EQ(test, reg(f, GS101_PCIE_RG_PCS, 0x000), 0U);
	f->base[GS101_PCIE_RG_IA] = NULL;
	KUNIT_EXPECT_EQ(test, gs101_pcie_seq_run(f->base, seq), -EINVAL);
}

/* Sperrmaske wie Android exynos_pcie_rc_set_l1ss (Plan 1.4) */
static void gs101_pcie_test_l1ss_step(struct kunit *test)
{
	const u32 wifi = PCIE_L1SS_CTRL_WIFI, tst = PCIE_L1SS_CTRL_TEST;
	u32 m = 0;

#define STEP(en, id, link)	((int)gs101_pcie_l1ss_step(&m, en, id, link))

	/* Link aus: nur die Maske, „später“ – auch beim Freigeben */
	KUNIT_EXPECT_EQ(test, STEP(false, wifi, false), (int)GS101_PCIE_L1SS_SPAETER);
	KUNIT_EXPECT_EQ(test, m, wifi);
	KUNIT_EXPECT_EQ(test, STEP(true, wifi, false), (int)GS101_PCIE_L1SS_SPAETER);
	KUNIT_EXPECT_EQ(test, m, 0U);

	/* Link an, Maske frei: jedes Einschalten schreibt die Folge (auch wiederholt) */
	KUNIT_EXPECT_EQ(test, STEP(true, wifi, true), (int)GS101_PCIE_L1SS_AN);
	KUNIT_EXPECT_EQ(test, STEP(true, wifi, true), (int)GS101_PCIE_L1SS_AN);
	KUNIT_EXPECT_EQ(test, m, 0U);

	/* erster Sperrer schaltet aus, ein zweiter merkt sich nur */
	KUNIT_EXPECT_EQ(test, STEP(false, wifi, true), (int)GS101_PCIE_L1SS_AUS);
	KUNIT_EXPECT_EQ(test, m, wifi);
	KUNIT_EXPECT_EQ(test, STEP(false, wifi, true), (int)GS101_PCIE_L1SS_NICHTS);
	KUNIT_EXPECT_EQ(test, STEP(false, tst, true), (int)GS101_PCIE_L1SS_NICHTS);
	KUNIT_EXPECT_EQ(test, m, wifi | tst);

	/* erst wenn der letzte Sperrer geht, wird eingeschaltet */
	KUNIT_EXPECT_EQ(test, STEP(true, wifi, true), (int)GS101_PCIE_L1SS_NICHTS);
	KUNIT_EXPECT_EQ(test, m, tst);
	KUNIT_EXPECT_EQ(test, STEP(true, tst, true), (int)GS101_PCIE_L1SS_AN);
	KUNIT_EXPECT_EQ(test, m, 0U);

	/* bei Link aus gesetzte Sperre: späteres Sperren eines anderen schaltet nicht aus */
	KUNIT_EXPECT_EQ(test, STEP(false, tst, false), (int)GS101_PCIE_L1SS_SPAETER);
	KUNIT_EXPECT_EQ(test, STEP(false, wifi, true), (int)GS101_PCIE_L1SS_NICHTS);
	KUNIT_EXPECT_EQ(test, m, wifi | tst);
#undef STEP
}

/* Konfigurationsräume von RC und EP im Speicher, dazu das Protokoll der Schreibzugriffe */
#define CFG_SIZE	0x1000
#define CFG_LOG_N	16

struct cfg_fix {
	u32 *cfg[2];			/* [0] RC, [1] EP */
	struct { u8 ep; u16 off; u32 val; } log[CFG_LOG_N];
	unsigned int n_log, n_rd;
	int fehler_ab;			/* ab diesem Schreibzugriff -EIO, <0 = nie */
};

static int cfg_fix_rd(void *ctx, bool ep, u32 off, u32 *val)
{
	struct cfg_fix *c = ctx;

	c->n_rd++;
	*val = c->cfg[ep][off / 4];
	return 0;
}

static int cfg_fix_wr(void *ctx, bool ep, u32 off, u32 val)
{
	struct cfg_fix *c = ctx;

	if (c->fehler_ab >= 0 && c->n_log >= c->fehler_ab)
		return -EIO;
	if (c->n_log < CFG_LOG_N) {
		c->log[c->n_log].ep = ep;
		c->log[c->n_log].off = off;
		c->log[c->n_log].val = val;
	}
	c->n_log++;
	c->cfg[ep][off / 4] = val;
	return 0;
}

static const struct gs101_pcie_cfg_io cfg_fix_io = { .rd = cfg_fix_rd, .wr = cfg_fix_wr };

static struct cfg_fix *cfg_fix_new(struct kunit *test)
{
	struct cfg_fix *c = kunit_kzalloc(test, sizeof(*c), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, c);
	for (i = 0; i < 2; i++) {
		c->cfg[i] = kunit_kzalloc(test, CFG_SIZE, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, c->cfg[i]);
	}
	c->fehler_ab = -1;
	return c;
}

#define EXPECT_LOG(test, c, i, e, o, v) do {					\
	KUNIT_EXPECT_EQ_MSG(test, (u32)(c)->log[i].ep, (u32)(e), "Schritt %d", i);	\
	KUNIT_EXPECT_EQ_MSG(test, (u32)(c)->log[i].off, (u32)(o), "Schritt %d", i);	\
	KUNIT_EXPECT_EQ_MSG(test, (c)->log[i].val, (u32)(v), "Schritt %d", i);		\
} while (0)

/*
 * Einschaltfolge gegen Android (:3960–4045, Werte aus pcie-exynos-rc.h von
 * Hand): Reihenfolge PCIPM RC, PCIPM EP, ASPM RC, ASPM EP; ganze Schreib-
 * zugriffe ohne Lesen, ODER-Zugriffe behalten den Bestand (T_COMMON-Vorgabe
 * 0xA im RC ergibt 0x2A), in LNKCTL fällt nur das ASPM-Feld (L0s) weg.
 */
static void gs101_pcie_test_l1ss_ein(struct kunit *test)
{
	struct cfg_fix *c = cfg_fix_new(test);

	c->cfg[0][0x19c / 4] = 0x00000a00;	/* RC L1SS CTL1: T_COMMON-Vorgabe */
	c->cfg[0][0x098 / 4] = 0x00000010;	/* RC DEVCTL2: fremdes Bit bleibt */
	c->cfg[0][0x080 / 4] = 0x10110001;	/* RC LNKCTL: L0s an, LNKSTA oben */
	c->cfg[1][0x0bc / 4] = 0x10110003;	/* EP LNKCTL: L0s+L1 an */
	c->cfg[1][0x0d4 / 4] = 0x00000020;
	c->cfg[1][0x248 / 4] = 0x00000000;
	c->cfg[0][0x1a0 / 4] = 0xffffffff;	/* ganz überschrieben */
	c->cfg[1][0x1b4 / 4] = 0xffffffff;

	KUNIT_ASSERT_EQ(test, gs101_pcie_cfg_run(&gs101_pcie_l1ss_ein, &cfg_fix_io, c, true, NULL), 0);
	KUNIT_ASSERT_EQ(test, c->n_log, 10U);
	KUNIT_EXPECT_EQ(test, c->n_rd, 6U);
	EXPECT_LOG(test, c, 0, 0, 0x1a0, 0x00000069U);
	EXPECT_LOG(test, c, 1, 0, 0xb44, 0x000000eaU);
	EXPECT_LOG(test, c, 2, 0, 0x098, 0x00000410U);
	EXPECT_LOG(test, c, 3, 0, 0x19c, 0x40a02a0fU);
	EXPECT_LOG(test, c, 4, 1, 0x24c, 0x00000069U);
	EXPECT_LOG(test, c, 5, 1, 0x1b4, 0x10031003U);
	EXPECT_LOG(test, c, 6, 1, 0x0d4, 0x00000420U);
	EXPECT_LOG(test, c, 7, 1, 0x248, 0x40a00a0fU);
	EXPECT_LOG(test, c, 8, 0, 0x080, 0x10110042U);
	EXPECT_LOG(test, c, 9, 1, 0x0bc, 0x10110142U);
}

/* Ausschaltfolge (:4169–4207): ASPM EP, ASPM RC, PCIPM EP, PCIPM RC; alles andere bleibt */
static void gs101_pcie_test_l1ss_aus(struct kunit *test)
{
	struct cfg_fix *c = cfg_fix_new(test);

	c->cfg[1][0x0bc / 4] = 0x10110142;
	c->cfg[0][0x080 / 4] = 0x10110042;
	c->cfg[1][0x248 / 4] = 0x40a00a0f;
	c->cfg[0][0x19c / 4] = 0x40a02a0f;

	KUNIT_ASSERT_EQ(test, gs101_pcie_cfg_run(&gs101_pcie_l1ss_aus, &cfg_fix_io, c, true, NULL), 0);
	KUNIT_ASSERT_EQ(test, c->n_log, 4U);
	EXPECT_LOG(test, c, 0, 1, 0x0bc, 0x10110140U);	/* CLKREQ-Freigabe und CCC bleiben */
	EXPECT_LOG(test, c, 1, 0, 0x080, 0x10110040U);
	EXPECT_LOG(test, c, 2, 1, 0x248, 0x40a00a00U);
	EXPECT_LOG(test, c, 3, 0, 0x19c, 0x40a02a00U);
}

/*
 * Modem (EP_SAMSUNG_MODEM, :3887–3959 und :4137–4168): Lage der EP-
 * Capabilities gesucht, DEVCTL2 und 0x70C fest; fehlt eine Capability, wird
 * nichts mehr geschrieben.
 */
static void gs101_pcie_test_l1ss_modem(struct kunit *test)
{
	static const u32 basen[GS101_PCIE_CFG_BASEN] = {
		[GS101_PCIE_CFG_EP_EXP] = 0x70, [GS101_PCIE_CFG_EP_L1SS] = 0x2a0,
	};
	static const u32 ohne[GS101_PCIE_CFG_BASEN] = { [GS101_PCIE_CFG_EP_EXP] = 0x70 };
	struct cfg_fix *c = cfg_fix_new(test);

	c->cfg[0][0x19c / 4] = 0x00000a00;
	c->cfg[0][0x098 / 4] = 0x00000010;	/* ganz überschrieben */
	c->cfg[1][0x098 / 4] = 0x00000010;	/* bleibt */
	c->cfg[1][0x70c / 4] = 0x18ffff00;
	c->cfg[0][0x080 / 4] = 0x10230001;
	c->cfg[1][0x080 / 4] = 0x10230000;

	KUNIT_ASSERT_EQ(test, gs101_pcie_cfg_run(&gs101_pcie_l1ss_modem_ein, &cfg_fix_io, c,
						 true, basen), 0);
	KUNIT_ASSERT_EQ(test, c->n_log, 9U);
	EXPECT_LOG(test, c, 0, 0, 0x19c, 0x00002a0fU);
	EXPECT_LOG(test, c, 1, 0, 0x1a0, 0x000000a1U);
	EXPECT_LOG(test, c, 2, 0, 0x098, 0x00000400U);
	EXPECT_LOG(test, c, 3, 1, 0x098, 0x00000410U);
	EXPECT_LOG(test, c, 4, 1, 0x2ac, 0x000000a1U);
	EXPECT_LOG(test, c, 5, 1, 0x70c, 0x38ffff00U);
	EXPECT_LOG(test, c, 6, 1, 0x2a8, 0x0000000fU);
	EXPECT_LOG(test, c, 7, 0, 0x080, 0x10230042U);
	EXPECT_LOG(test, c, 8, 1, 0x080, 0x10230142U);

	c->n_log = 0;
	KUNIT_ASSERT_EQ(test, gs101_pcie_cfg_run(&gs101_pcie_l1ss_modem_aus, &cfg_fix_io, c,
						 true, basen), 0);
	KUNIT_ASSERT_EQ(test, c->n_log, 4U);
	EXPECT_LOG(test, c, 0, 1, 0x080, 0x10230140U);
	EXPECT_LOG(test, c, 1, 0, 0x080, 0x10230040U);
	EXPECT_LOG(test, c, 2, 1, 0x2a8, 0x00000000U);
	EXPECT_LOG(test, c, 3, 0, 0x19c, 0x00002a00U);

	c = cfg_fix_new(test);
	KUNIT_EXPECT_EQ(test, gs101_pcie_cfg_run(&gs101_pcie_l1ss_modem_ein, &cfg_fix_io, c,
						 true, ohne), -ENXIO);
	KUNIT_EXPECT_EQ(test, c->n_log, 4U);
	KUNIT_EXPECT_EQ(test, gs101_pcie_cfg_run(&gs101_pcie_l1ss_modem_aus, &cfg_fix_io, c,
						 true, NULL), -ENXIO);
}

/* ohne Endgerät nur die RC-Schritte; ein Fehler bricht ab und kommt zurück */
static void gs101_pcie_test_cfg_run(struct kunit *test)
{
	struct cfg_fix *c = cfg_fix_new(test);

	KUNIT_EXPECT_EQ(test, gs101_pcie_cfg_run(&gs101_pcie_l1ss_aus, &cfg_fix_io, c, false, NULL), 0);
	KUNIT_ASSERT_EQ(test, c->n_log, 2U);
	KUNIT_EXPECT_EQ(test, (u32)c->log[0].ep, 0U);
	KUNIT_EXPECT_EQ(test, (u32)c->log[1].ep, 0U);

	c = cfg_fix_new(test);
	c->fehler_ab = 3;
	KUNIT_EXPECT_EQ(test, gs101_pcie_cfg_run(&gs101_pcie_l1ss_ein, &cfg_fix_io, c, true, NULL), -EIO);
	KUNIT_EXPECT_EQ(test, c->n_log, 3U);
}

/* nur Androids feste Lage der Capabilities wird angenommen */
static void gs101_pcie_test_l1ss_offsets(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, gs101_pcie_l1ss_offsets_ok(0x70, 0x194, 0xac, 0x1b0, 0x240));
	KUNIT_EXPECT_FALSE(test, gs101_pcie_l1ss_offsets_ok(0x40, 0x194, 0xac, 0x1b0, 0x240));
	KUNIT_EXPECT_FALSE(test, gs101_pcie_l1ss_offsets_ok(0x70, 0, 0xac, 0x1b0, 0x240));
	KUNIT_EXPECT_FALSE(test, gs101_pcie_l1ss_offsets_ok(0x70, 0x194, 0xc0, 0x1b0, 0x240));
	KUNIT_EXPECT_FALSE(test, gs101_pcie_l1ss_offsets_ok(0x70, 0x194, 0xac, 0, 0x240));
	KUNIT_EXPECT_FALSE(test, gs101_pcie_l1ss_offsets_ok(0x70, 0x194, 0xac, 0x1b0, 0x250));
}

/* PCS PM_POWER_STATE wie Android (:749–773) */
static void gs101_pcie_test_pm_state(struct kunit *test)
{
	KUNIT_EXPECT_STREQ(test, gs101_pcie_pm_state_name(0), "L0");
	KUNIT_EXPECT_STREQ(test, gs101_pcie_pm_state_name(2), "L1");
	KUNIT_EXPECT_STREQ(test, gs101_pcie_pm_state_name(5), "L1.1");
	KUNIT_EXPECT_STREQ(test, gs101_pcie_pm_state_name(0xfff6), "L1.2");
	KUNIT_EXPECT_STREQ(test, gs101_pcie_pm_state_name(7), "?");
}

static struct kunit_case gs101_pcie_cases[] = {
	KUNIT_CASE(gs101_pcie_test_irq_owned),
	KUNIT_CASE(gs101_pcie_test_core_pre),
	KUNIT_CASE(gs101_pcie_test_run),
	KUNIT_CASE(gs101_pcie_test_phy_config_shape),
	KUNIT_CASE(gs101_pcie_test_phy_config_2l),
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
	KUNIT_CASE(gs101_pcie_test_ia),
	KUNIT_CASE(gs101_pcie_test_l1ss_step),
	KUNIT_CASE(gs101_pcie_test_l1ss_ein),
	KUNIT_CASE(gs101_pcie_test_l1ss_aus),
	KUNIT_CASE(gs101_pcie_test_l1ss_modem),
	KUNIT_CASE(gs101_pcie_test_cfg_run),
	KUNIT_CASE(gs101_pcie_test_l1ss_offsets),
	KUNIT_CASE(gs101_pcie_test_pm_state),
	{}
};

static struct kunit_suite gs101_pcie_suite = {
	.name = "pcie-gs101",
	.test_cases = gs101_pcie_cases,
};
kunit_test_suite(gs101_pcie_suite);

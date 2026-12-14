// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit-Tests der DSIM/D-PHY-Abläufe (gs101_dsim_seq.c). Die Abläufe laufen
 * gegen ein einfaches Registermodell (PLL-Lock, Lane-Bereit, Stop-Zustand
 * der Taktlane und Software-Reset mit den gemessenen Reset-Werten
 * nachgebildet). Danach muss jedes Konfigurationsregister dem
 * Bootloader-Dump entsprechen (Pixel6-Repo,
 * docs/phase5/2026-10-13-regdump-2.txt, Spec 5b Abschnitt 3).
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/string.h>

#include "gs101_dsim_seq.h"
#include "gs101_regs.h"

static const u32 gs101_rg_size[GS101_RG_COUNT] = {
	[GS101_RG_DSIM] = 0x300,
	[GS101_RG_DPHY] = DPHY_REGS_SIZE,
	[GS101_RG_BIAS] = DPHY_BIAS_SIZE,
	[GS101_RG_SYSREG] = SYSREG_DISP_SIZE,
};

struct gs101_model {
	u32 rg[GS101_RG_COUNT][DPHY_REGS_SIZE / 4];
};

/*
 * DSIM nach Software-Reset, gemessen (Pixel6-Repo,
 * docs/phase5/2026-10-13-dsim-regs-r20-aus.txt; Review 5b: nicht 0).
 * Ohne Statusregister (DPHY_STATUS, INTSRC, FIFOCTRL); nicht genannte = 0.
 */
static const struct { u16 off; u32 val; } gs101_dsim_reset[] = {
	{ 0x000, 0x02060000 },	/* VERSION */
	{ 0x020, 0x000200FF },	/* CLK_CTRL */
	{ 0x028, 0xFFFFFFFF },	/* TIMEOUT */
	{ 0x034, 0x0000FFFF },	/* UNDERRUN_CTRL */
	{ 0x038, 0x00000100 },	/* THRESHOLD */
	{ 0x03C, 0x03000400 },	/* RESOL */
	{ 0x04C, 0x04807D00 },	/* CONFIG */
	{ 0x054, 0xBFFFE447 },	/* INTMSK */
	{ 0x078, 0x00180018 },	/* SLICE01 */
	{ 0x07C, 0x00180018 },	/* SLICE23 */
	{ 0x094, 0x00FFFF00 },
	{ 0x0AC, 0xFFFFFFFF },
	{ 0x100, 0x00781919 },
	{ 0x108, 0x000F0001 },
	{ 0x110, 0x000F00FF },
	{ 0x114, 0x000F000F },
	{ 0x11C, 0x00200100 },
};

static void model_dsim_reset(struct gs101_model *m)
{
	u32 *dsim = m->rg[GS101_RG_DSIM];
	unsigned int i;

	memset(dsim, 0, sizeof(m->rg[GS101_RG_DSIM]));
	for (i = 0; i < ARRAY_SIZE(gs101_dsim_reset); i++)
		dsim[gs101_dsim_reset[i].off / 4] = gs101_dsim_reset[i].val;
}

/* Lane meldet „bereit“, wenn sie an ist und die PLL läuft */
static void model_ready(u32 *gnr, bool pll)
{
	if ((*gnr & GNR_CON0_PHY_ENABLE) && pll)
		*gnr |= GNR_CON0_PHY_READY;
	else
		*gnr &= ~GNR_CON0_PHY_READY;
}

/* Hardware-Antworten, auf die die Abläufe warten */
static void model_hw(struct gs101_model *m)
{
	u32 *dsim = m->rg[GS101_RG_DSIM], *dphy = m->rg[GS101_RG_DPHY];
	u32 con0 = dphy[DPHY_PLL_CON(0) / 4];
	bool lock = (con0 & PLL_CON0_PLL_EN) && (con0 & PLL_CON0_PMS_P) &&
		    (dphy[DPHY_PLL_CON(2) / 4] & PLL_CON2_PMS_M);
	unsigned int l;

	if (lock)
		dphy[DPHY_PLL_STAT0 / 4] |= PLL_STAT0_LOCK;
	else
		dphy[DPHY_PLL_STAT0 / 4] &= ~PLL_STAT0_LOCK;
	model_ready(&dphy[DPHY_MC_GNR_CON0 / 4], lock);
	for (l = 0; l < DPHY_LANES; l++)
		model_ready(&dphy[DPHY_MD_GNR_CON0(l) / 4], lock);
	if (dsim[DSIM_CLK_CTRL / 4] & CLK_CTRL_TX_REQUEST_HSCLK)
		dsim[DSIM_DPHY_STATUS / 4] &= ~DPHY_STATUS_STOPSTATE_CLK;
	else
		dsim[DSIM_DPHY_STATUS / 4] |= DPHY_STATUS_STOPSTATE_CLK;
	/*
	 * Hibernation: Mit Austrittsanforderung verlassen die Lanes den ULPS,
	 * mit ULPS-Anforderung bei laufender PHY betreten sie ihn; danach
	 * bleiben sie darin, bis sie verlassen oder abgeschaltet werden.
	 */
	if (!(dphy[DPHY_MC_GNR_CON0 / 4] & GNR_CON0_PHY_READY) ||
	    (dsim[DSIM_ESCMODE / 4] & (ESCMODE_TX_ULPS_CLK_EXIT | ESCMODE_TX_ULPS_DATA_EXIT)))
		dsim[DSIM_DPHY_STATUS / 4] &= ~(DPHY_STATUS_ULPS_DAT | DPHY_STATUS_ULPS_CLK);
	else if ((dsim[DSIM_ESCMODE / 4] & (ESCMODE_TX_ULPS_CLK | ESCMODE_TX_ULPS_DATA)) ==
		 (ESCMODE_TX_ULPS_CLK | ESCMODE_TX_ULPS_DATA))
		dsim[DSIM_DPHY_STATUS / 4] |= DPHY_STATUS_ULPS_DAT | DPHY_STATUS_ULPS_CLK;
}

static void model_run(struct kunit *test, struct gs101_model *m,
		      const struct gs101_seq_op *ops, int n)
{
	int i;

	KUNIT_ASSERT_GT(test, n, 0);
	for (i = 0; i < n; i++) {
		const struct gs101_seq_op *op = &ops[i];
		u32 *r;

		KUNIT_ASSERT_LT_MSG(test, op->region, GS101_RG_COUNT, "Schritt %d", i);
		KUNIT_ASSERT_LT_MSG(test, op->off, gs101_rg_size[op->region], "Schritt %d", i);
		KUNIT_ASSERT_EQ_MSG(test, op->off % 4, 0, "Schritt %d", i);
		if (op->region == GS101_RG_SYSREG)
			KUNIT_EXPECT_EQ_MSG(test, op->kind, GS101_OP_RMW,
					    "Schritt %d: SYSREG nur per regmap_update_bits", i);
		r = &m->rg[op->region][op->off / 4];
		switch (op->kind) {
		case GS101_OP_WRITE:
			*r = op->val;
			break;
		case GS101_OP_RMW:
			*r = (*r & ~op->mask) | (op->val & op->mask);
			break;
		case GS101_OP_POLL:
			KUNIT_EXPECT_EQ_MSG(test, *r & op->mask, op->val,
					    "Schritt %d wartet vergeblich (Bereich %u +0x%03x)",
					    i, op->region, op->off);
			break;
		case GS101_OP_DELAY:
			break;
		default:
			KUNIT_FAIL(test, "Schritt %d: unbekannte Art %u", i, op->kind);
		}
		/* Software-Reset: DSIM-Register auf die gemessenen Reset-Werte */
		if (op->region == GS101_RG_DSIM && op->off == DSIM_SWRST &&
		    op->kind == GS101_OP_WRITE && (op->val & SWRST_RESET))
			model_dsim_reset(m);
		model_hw(m);
	}
}

struct gs101_dump_val {
	u8 region;
	u16 off;
	u32 val;
};

/* regdump-2.txt; D-PHY-Offsets relativ zu 0x1C2E0100, Bias zu 0x1C2E0000 */
static const struct gs101_dump_val gs101_dump[] = {
	{ GS101_RG_DSIM, 0x020, 0x06131F04 },	/* CLK_CTRL */
	{ GS101_RG_DSIM, 0x024, 0x00000000 },	/* DESKEW_CTRL */
	{ GS101_RG_DSIM, 0x028, 0x00FFFFFF },	/* TIMEOUT */
	{ GS101_RG_DSIM, 0x02C, 0x01400000 },	/* ESCMODE */
	{ GS101_RG_DSIM, 0x030, 0x00000960 },	/* NUM_OF_TRANSFER */
	{ GS101_RG_DSIM, 0x034, 0x00001DA7 },	/* UNDERRUN_CTRL */
	{ GS101_RG_DSIM, 0x038, 0x00000168 },	/* THRESHOLD */
	{ GS101_RG_DSIM, 0x03C, 0x09600168 },	/* RESOL */
	{ GS101_RG_DSIM, 0x04C, 0x04887CFF },	/* CONFIG */
	{ GS101_RG_DSIM, 0x054, 0xFFFFE447 },	/* INTMSK */
	{ GS101_RG_DSIM, 0x064, 0x00000003 },	/* SFR_CTRL */
	{ GS101_RG_DSIM, 0x074, 0x0000000A },	/* CPRS_CTRL */
	{ GS101_RG_DSIM, 0x078, 0x021C021C },	/* SLICE01 */
	{ GS101_RG_DSIM, 0x07C, 0x00180018 },	/* SLICE23 */
	{ GS101_RG_DSIM, 0x080, 0x00000000 },	/* CMD_CONFIG */
	{ GS101_RG_DSIM, 0x084, 0x00000040 },	/* CMD_TE_CTRL0 */
	{ GS101_RG_DSIM, 0x088, 0x2B343138 },	/* CMD_TE_CTRL1 */
	{ GS101_RG_BIAS, 0x000, 0x00000010 },	/* BIAS_CON0–4 */
	{ GS101_RG_BIAS, 0x004, 0x00000110 },
	{ GS101_RG_BIAS, 0x008, 0x00003223 },
	{ GS101_RG_BIAS, 0x00C, 0x00000000 },
	{ GS101_RG_BIAS, 0x010, 0x00000000 },
	{ GS101_RG_DPHY, 0x000, 0x00001202 },	/* PLL_CON0–8 */
	{ GS101_RG_DPHY, 0x004, 0x00004AAB },
	{ GS101_RG_DPHY, 0x008, 0x000000B6 },
	{ GS101_RG_DPHY, 0x00C, 0x00000000 },
	{ GS101_RG_DPHY, 0x010, 0x00000000 },
	{ GS101_RG_DPHY, 0x014, 0x00000500 },
	{ GS101_RG_DPHY, 0x018, 0x0000038E },
	{ GS101_RG_DPHY, 0x01C, 0x000003E8 },
	{ GS101_RG_DPHY, 0x020, 0x00000A28 },
	{ GS101_RG_DPHY, 0x040, 0x00000001 },	/* PLL_STAT0 (Lock) */
	{ GS101_RG_DPHY, 0x200, 0x00000003 },	/* MC_GNR_CON0 (an + bereit) */
	{ GS101_RG_DPHY, 0x204, 0x00001450 },	/* MC_GNR_CON1 */
	{ GS101_RG_DPHY, 0x208, 0x00007033 },	/* MC_ANA_CON0/1 */
	{ GS101_RG_DPHY, 0x20C, 0x00000000 },
	{ GS101_RG_DPHY, 0x230, 0x00001210 },	/* MC_TIME_CON0–4 */
	{ GS101_RG_DPHY, 0x234, 0x0000122C },
	{ GS101_RG_DPHY, 0x238, 0x00000640 },
	{ GS101_RG_DPHY, 0x23C, 0x00000004 },
	{ GS101_RG_DPHY, 0x240, 0x000001A9 },
	{ GS101_RG_DPHY, 0x250, 0x00000000 },	/* MC_DESKEW_CON0 */
};

/* Datenlane 0; die Lanes 1–3 liegen je 0x100 weiter (Dump 0x1C2E0400 …0700) */
static const struct { u16 off; u32 val; } gs101_dump_md[] = {
	{ 0x300, 0x00000003 }, { 0x304, 0x00001450 },
	{ 0x308, 0x00007033 }, { 0x30C, 0x00000000 },
	{ 0x310, 0x00000000 }, { 0x314, 0x00000000 },
	{ 0x330, 0x00001210 }, { 0x334, 0x0000072C },
	{ 0x338, 0x00000639 }, { 0x33C, 0x00000030 },
	{ 0x340, 0x000001A9 },
};

/* CAL-Werte für 90 Hz (Plan 5e.1, Abschnitt 1.4), von Hand nachgerechnet */
#define TEST_UNDERRUN_90	0x00000F6EU
#define TEST_TE_CTRL1_90	0x1CDC216BU

/*
 * @fps 60: jedes Register wie im Bootloader-Dump. @fps 90: ebenso, nur
 * UNDERRUN_CTRL und CMD_TE_CTRL1 tragen die 90-Hz-Werte.
 */
static void expect_dump_fps(struct kunit *test, const struct gs101_model *m, u32 fps)
{
	unsigned int i, l;

	for (i = 0; i < ARRAY_SIZE(gs101_dump); i++) {
		u32 want = gs101_dump[i].val;

		if (fps == 90 && gs101_dump[i].region == GS101_RG_DSIM) {
			if (gs101_dump[i].off == DSIM_UNDERRUN_CTRL)
				want = TEST_UNDERRUN_90;
			else if (gs101_dump[i].off == DSIM_CMD_TE_CTRL1)
				want = TEST_TE_CTRL1_90;
		}
		KUNIT_EXPECT_EQ_MSG(test,
			m->rg[gs101_dump[i].region][gs101_dump[i].off / 4],
			want, "Bereich %u +0x%03x bei %u Hz",
			gs101_dump[i].region, gs101_dump[i].off, fps);
	}
	for (l = 0; l < DPHY_LANES; l++)
		for (i = 0; i < ARRAY_SIZE(gs101_dump_md); i++)
			KUNIT_EXPECT_EQ_MSG(test,
				m->rg[GS101_RG_DPHY][(gs101_dump_md[i].off + 0x100 * l) / 4],
				gs101_dump_md[i].val, "Datenlane %u +0x%03x",
				l, gs101_dump_md[i].off);
}

static void expect_dump(struct kunit *test, const struct gs101_model *m)
{
	expect_dump_fps(test, m, 60);
}

static struct gs101_model *model_new(struct kunit *test)
{
	struct gs101_model *m = kunit_kzalloc(test, sizeof(*m), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, m);
	return m;
}

static int seq_build_fps(struct kunit *test, bool init, bool sysreg, u32 fps,
			 struct gs101_seq_op **ops)
{
	int n;

	*ops = kunit_kcalloc(test, GS101_SEQ_MAX_OPS, sizeof(**ops), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, *ops);
	n = init ? gs101_dsim_init_seq(sysreg, fps, *ops, GS101_SEQ_MAX_OPS) :
		   gs101_dsim_stop_seq(sysreg, *ops, GS101_SEQ_MAX_OPS);
	KUNIT_ASSERT_GT(test, n, 0);
	return n;
}

static int seq_build(struct kunit *test, bool init, bool sysreg,
		     struct gs101_seq_op **ops)
{
	return seq_build_fps(test, init, sysreg, 60, ops);
}

/* erster Schritt mit Bereich/Art/Offset, dessen Maske @mask abdeckt und unter @mask @val schreibt bzw. erwartet */
static int find_op(const struct gs101_seq_op *ops, int n, u8 rg, u8 kind,
		   u16 off, u32 mask, u32 val)
{
	int i;

	for (i = 0; i < n; i++)
		if (ops[i].region == rg && ops[i].kind == kind &&
		    ops[i].off == off && (ops[i].mask & mask) == mask &&
		    (ops[i].val & mask) == (val & mask))
			return i;
	return -1;
}

static void gs101_test_esc(struct kunit *test)
{
	/* Wort-Takt 70 MHz: Teiler 3 ergäbe 23 MHz > 20 → 4 (17,5 MHz) */
	KUNIT_EXPECT_EQ(test, gs101_dsim_esc_div(1120, 20), 4U);
	KUNIT_EXPECT_EQ(test, gs101_dsim_esc_div(1120, 0), 0U);
	/* Wort-Takt unter dem Wunsch: Teiler 1 statt Division durch 0 */
	KUNIT_EXPECT_EQ(test, gs101_dsim_esc_div(160, 20), 1U);
	KUNIT_EXPECT_EQ(test, gs101_dphy_b_dphyctl(17), 0x1A9);	/* Dump MC_TIME_CON4 */
	KUNIT_EXPECT_EQ(test, gs101_dphy_b_dphyctl(7), 0x0AF);
	KUNIT_EXPECT_EQ(test, gs101_dphy_b_dphyctl(20), 0x1F4);
	KUNIT_EXPECT_EQ(test, gs101_dphy_b_dphyctl(6), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_dphy_b_dphyctl(21), -EINVAL);
}

static void gs101_test_dphy_timing(struct kunit *test)
{
	struct gs101_dphy_timing t;

	KUNIT_ASSERT_EQ(test, gs101_dphy_timing(1120, &t), 0);
	KUNIT_EXPECT_EQ(test, t.clk_prepare, 44);
	KUNIT_EXPECT_EQ(test, t.clk_zero, 18);
	KUNIT_EXPECT_EQ(test, t.clk_post, 4);
	KUNIT_EXPECT_EQ(test, t.clk_trail, 64);
	KUNIT_EXPECT_EQ(test, t.hs_prepare, 44);
	KUNIT_EXPECT_EQ(test, t.hs_zero, 7);
	KUNIT_EXPECT_EQ(test, t.hs_trail, 57);
	KUNIT_EXPECT_EQ(test, t.lpx, 33);
	KUNIT_EXPECT_EQ(test, t.hs_exit, 6);
	/* nur die eine benutzte Zeile ist hinterlegt */
	KUNIT_EXPECT_EQ(test, gs101_dphy_timing(1100, &t), -EINVAL);
}

/* Init ohne SYSREG vom Reset-Zustand: jedes Register wie im Dump */
static void gs101_test_init_dump(struct kunit *test)
{
	struct gs101_model *m = model_new(test);
	struct gs101_seq_op *ops;
	int n = seq_build(test, true, false, &ops), i;

	for (i = 0; i < n; i++)
		KUNIT_EXPECT_NE_MSG(test, ops[i].region, GS101_RG_SYSREG,
				    "Schritt %d nutzt SYSREG ohne SYSREG", i);
	model_run(test, m, ops, n);
	expect_dump(test, m);
}

/* mit SYSREG: Reset vor „PLL an“ gesetzt, erst nach „Lanes bereit“ gelöst */
static void gs101_test_init_sysreg(struct kunit *test)
{
	struct gs101_model *m = model_new(test);
	struct gs101_seq_op *ops;
	int n = seq_build(test, true, true, &ops);
	int i_rst, i_pll, i_ready, i_rel;

	model_run(test, m, ops, n);
	expect_dump(test, m);
	KUNIT_EXPECT_EQ(test, m->rg[GS101_RG_SYSREG][SYSREG_DISP_MIPI_PHY_CON / 4],
			(u32)MIPI_PHY_CON_M_RESETN_M0);
	i_rst = find_op(ops, n, GS101_RG_SYSREG, GS101_OP_RMW, SYSREG_DISP_MIPI_PHY_CON,
			MIPI_PHY_CON_M_RESETN_M0, 0);
	i_pll = find_op(ops, n, GS101_RG_DPHY, GS101_OP_RMW, DPHY_PLL_CON(0),
			PLL_CON0_PLL_EN, PLL_CON0_PLL_EN);
	i_ready = find_op(ops, n, GS101_RG_DPHY, GS101_OP_POLL,
			  DPHY_MD_GNR_CON0(DPHY_LANES - 1), GNR_CON0_PHY_READY,
			  GNR_CON0_PHY_READY);
	i_rel = find_op(ops, n, GS101_RG_SYSREG, GS101_OP_RMW, SYSREG_DISP_MIPI_PHY_CON,
			MIPI_PHY_CON_M_RESETN_M0, MIPI_PHY_CON_M_RESETN_M0);
	KUNIT_EXPECT_GE(test, i_rst, 0);
	KUNIT_EXPECT_GT(test, i_pll, i_rst);
	KUNIT_EXPECT_GT(test, i_ready, i_pll);
	KUNIT_EXPECT_GT(test, i_rel, i_ready);
}

/* Reihenfolge wie dsim_reg_init/dsim_reg_set_config/dsim_reg_start */
static void gs101_test_init_order(struct kunit *test)
{
	struct gs101_seq_op *ops;
	int n = seq_build(test, true, false, &ops);
	int i_m = find_op(ops, n, GS101_RG_DPHY, GS101_OP_RMW, DPHY_PLL_CON(2),
			  PLL_CON2_PMS_M, 0xB6);
	int i_en = find_op(ops, n, GS101_RG_DPHY, GS101_OP_RMW, DPHY_PLL_CON(0),
			   PLL_CON0_PLL_EN, PLL_CON0_PLL_EN);
	int i_ready = find_op(ops, n, GS101_RG_DPHY, GS101_OP_POLL,
			      DPHY_MD_GNR_CON0(DPHY_LANES - 1), GNR_CON0_PHY_READY,
			      GNR_CON0_PHY_READY);
	int i_word = find_op(ops, n, GS101_RG_DSIM, GS101_OP_RMW, DSIM_CLK_CTRL,
			     CLK_CTRL_CLOCK_SEL, CLK_CTRL_CLOCK_SEL);
	int i_shadow = find_op(ops, n, GS101_RG_DSIM, GS101_OP_RMW, DSIM_SFR_CTRL,
			       SFR_CTRL_SHADOW_EN, SFR_CTRL_SHADOW_EN);
	int i_cfg = find_op(ops, n, GS101_RG_DSIM, GS101_OP_WRITE, DSIM_CONFIG,
			    ~0U, 0x04887CFF);
	int i_te = find_op(ops, n, GS101_RG_DSIM, GS101_OP_WRITE, DSIM_CMD_TE_CTRL1,
			   ~0U, 0x2B343138);
	int i_hs = find_op(ops, n, GS101_RG_DSIM, GS101_OP_RMW, DSIM_CLK_CTRL,
			   CLK_CTRL_TX_REQUEST_HSCLK, CLK_CTRL_TX_REQUEST_HSCLK);

	KUNIT_EXPECT_GE(test, i_m, 0);
	KUNIT_EXPECT_GE(test, i_shadow, 0);
	KUNIT_EXPECT_GE(test, i_te, 0);
	KUNIT_EXPECT_GT(test, i_en, i_m);	/* PMS vor PLL an */
	KUNIT_EXPECT_GT(test, i_word, i_ready);	/* Wort-Takt erst mit bereiten Lanes */
	KUNIT_EXPECT_GT(test, i_cfg, i_shadow);	/* Command-Mode/DSC nur mit Shadow */
	KUNIT_EXPECT_GT(test, i_hs, i_te);	/* HS-Takt erst nach der Konfiguration */
}

/* Stopp nach Init (mit SYSREG): PLL, Lanes aus, Software-Reset zuletzt */
static void gs101_test_stop(struct kunit *test)
{
	struct gs101_model *m = model_new(test);
	struct gs101_seq_op *init, *stop;
	int ni = seq_build(test, true, true, &init);
	int ns = seq_build(test, false, true, &stop);
	u32 *dphy = m->rg[GS101_RG_DPHY];
	int i_stop, i_osc, i_lane, i_pll;
	unsigned int l;

	model_run(test, m, init, ni);
	model_run(test, m, stop, ns);
	KUNIT_EXPECT_EQ(test, dphy[DPHY_PLL_CON(0) / 4] & PLL_CON0_PLL_EN, 0U);
	KUNIT_EXPECT_EQ(test, dphy[DPHY_PLL_STAT0 / 4], 0U);
	KUNIT_EXPECT_EQ(test, dphy[DPHY_MC_GNR_CON0 / 4], 0U);
	for (l = 0; l < DPHY_LANES; l++)
		KUNIT_EXPECT_EQ(test, dphy[DPHY_MD_GNR_CON0(l) / 4], 0U);
	/* nach SWRST: Reset-Wert wie am Gerät gemessen (dsim-regs-r20-aus.txt) */
	KUNIT_EXPECT_EQ(test, m->rg[GS101_RG_DSIM][DSIM_CLK_CTRL / 4], 0x000200FFU);
	KUNIT_EXPECT_EQ(test, m->rg[GS101_RG_DSIM][DSIM_CONFIG / 4], 0x04807D00U);
	KUNIT_EXPECT_EQ(test, stop[ns - 1].kind, GS101_OP_POLL);
	KUNIT_EXPECT_EQ(test, stop[ns - 1].off, DSIM_SWRST);
	KUNIT_EXPECT_EQ(test, m->rg[GS101_RG_SYSREG][SYSREG_DISP_MIPI_PHY_CON / 4] &
			MIPI_PHY_CON_M_RESETN_M0, 0U);
	/* dsim_reg_stop(): HS aus → Stop-Zustand → OSC → Lanes aus → PLL aus */
	i_stop = find_op(stop, ns, GS101_RG_DSIM, GS101_OP_POLL, DSIM_DPHY_STATUS,
			 DPHY_STATUS_STOPSTATE_CLK, DPHY_STATUS_STOPSTATE_CLK);
	i_osc = find_op(stop, ns, GS101_RG_DSIM, GS101_OP_RMW, DSIM_CLK_CTRL,
			CLK_CTRL_CLOCK_SEL, 0);
	i_lane = find_op(stop, ns, GS101_RG_DPHY, GS101_OP_WRITE, DPHY_MC_GNR_CON0,
			 ~0U, 0);
	i_pll = find_op(stop, ns, GS101_RG_DPHY, GS101_OP_RMW, DPHY_PLL_CON(0),
			PLL_CON0_PLL_EN, 0);
	KUNIT_EXPECT_GE(test, i_stop, 0);
	KUNIT_EXPECT_GT(test, i_osc, i_stop);
	KUNIT_EXPECT_GT(test, i_lane, i_osc);
	KUNIT_EXPECT_GT(test, i_pll, i_lane);
}

/* zweites Einschalten: Init aus dem gestoppten Zustand ergibt wieder den Dump */
static void gs101_test_reinit(struct kunit *test)
{
	struct gs101_model *m = model_new(test);
	struct gs101_seq_op *init, *stop;
	int ni = seq_build(test, true, false, &init);
	int ns = seq_build(test, false, false, &stop);

	model_run(test, m, init, ni);
	model_run(test, m, stop, ns);
	model_run(test, m, init, ni);
	expect_dump(test, m);
}

/* Hibernation-Abläufe bauen */
static int ulps_build_fps(struct kunit *test, bool enter, bool sysreg, u32 fps,
			  struct gs101_seq_op **ops)
{
	int n;

	*ops = kunit_kcalloc(test, GS101_SEQ_MAX_OPS, sizeof(**ops), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, *ops);
	n = enter ? gs101_dsim_ulps_enter_seq(*ops, GS101_SEQ_MAX_OPS) :
		    gs101_dsim_ulps_exit_seq(sysreg, fps, *ops, GS101_SEQ_MAX_OPS);
	KUNIT_ASSERT_GT(test, n, 0);
	return n;
}

static int ulps_build(struct kunit *test, bool enter, bool sysreg, struct gs101_seq_op **ops)
{
	return ulps_build_fps(test, enter, sysreg, 60, ops);
}

/*
 * ULPS-Eintritt nach Init (mit SYSREG) wie dsim_reg_stop_and_enter_ulps():
 * HS aus → Stop-Zustand → ULPS anfordern → ULPS erreicht → Anforderung weg →
 * OSC → Lanes aus → PLL aus → Reset; kein SYSREG, Escape-Takt der Lanes bleibt.
 */
static void gs101_test_ulps_enter(struct kunit *test)
{
	struct gs101_model *m = model_new(test);
	struct gs101_seq_op *init, *ulps;
	int ni = seq_build(test, true, true, &init);
	int nu = ulps_build(test, true, false, &ulps);
	u32 *dphy = m->rg[GS101_RG_DPHY];
	u32 st = DPHY_STATUS_ULPS_DAT | DPHY_STATUS_ULPS_CLK;
	u32 req = ESCMODE_TX_ULPS_CLK | ESCMODE_TX_ULPS_DATA;
	int i_stop, i_req, i_wait, i_clr, i_osc, i_lane, i_pll, i;
	unsigned int l;

	for (i = 0; i < nu; i++) {
		KUNIT_EXPECT_NE_MSG(test, ulps[i].region, GS101_RG_SYSREG,
				    "Schritt %d: kein D-PHY-Reset im ULPS-Eintritt", i);
		KUNIT_EXPECT_FALSE_MSG(test, ulps[i].kind == GS101_OP_RMW &&
				       ulps[i].off == DSIM_CLK_CTRL &&
				       (ulps[i].mask & CLK_CTRL_LANE_ESCCLK_EN),
				       "Schritt %d: Escape-Takt der Lanes bleibt an", i);
	}
	model_run(test, m, init, ni);
	model_run(test, m, ulps, nu);
	KUNIT_EXPECT_EQ(test, dphy[DPHY_PLL_CON(0) / 4] & PLL_CON0_PLL_EN, 0U);
	KUNIT_EXPECT_EQ(test, dphy[DPHY_MC_GNR_CON0 / 4], 0U);
	for (l = 0; l < DPHY_LANES; l++)
		KUNIT_EXPECT_EQ(test, dphy[DPHY_MD_GNR_CON0(l) / 4], 0U);
	KUNIT_EXPECT_EQ(test, m->rg[GS101_RG_SYSREG][SYSREG_DISP_MIPI_PHY_CON / 4] &
			MIPI_PHY_CON_M_RESETN_M0, (u32)MIPI_PHY_CON_M_RESETN_M0);
	KUNIT_EXPECT_EQ(test, ulps[nu - 1].kind, GS101_OP_POLL);
	KUNIT_EXPECT_EQ(test, ulps[nu - 1].off, DSIM_SWRST);

	i_stop = find_op(ulps, nu, GS101_RG_DSIM, GS101_OP_POLL, DSIM_DPHY_STATUS,
			 DPHY_STATUS_STOPSTATE_CLK, DPHY_STATUS_STOPSTATE_CLK);
	i_req = find_op(ulps, nu, GS101_RG_DSIM, GS101_OP_RMW, DSIM_ESCMODE, req, req);
	i_wait = find_op(ulps, nu, GS101_RG_DSIM, GS101_OP_POLL, DSIM_DPHY_STATUS, st, st);
	i_clr = find_op(ulps, nu, GS101_RG_DSIM, GS101_OP_RMW, DSIM_ESCMODE, req, 0);
	i_osc = find_op(ulps, nu, GS101_RG_DSIM, GS101_OP_RMW, DSIM_CLK_CTRL,
			CLK_CTRL_CLOCK_SEL, 0);
	i_lane = find_op(ulps, nu, GS101_RG_DPHY, GS101_OP_WRITE, DPHY_MC_GNR_CON0, ~0U, 0);
	i_pll = find_op(ulps, nu, GS101_RG_DPHY, GS101_OP_RMW, DPHY_PLL_CON(0),
			PLL_CON0_PLL_EN, 0);
	KUNIT_EXPECT_GE(test, i_stop, 0);
	KUNIT_EXPECT_GT(test, i_req, i_stop);
	KUNIT_EXPECT_GT(test, i_wait, i_req);
	KUNIT_EXPECT_GT(test, i_clr, i_wait);
	KUNIT_EXPECT_GT(test, i_osc, i_clr);
	KUNIT_EXPECT_GT(test, i_lane, i_osc);
	KUNIT_EXPECT_GT(test, i_pll, i_lane);
}

/*
 * ULPS-Austritt aus dem ULPS-Eintritt (mit und ohne SYSREG): danach jedes
 * Register wie im Bootloader-Dump (= wie nach der Init), ULPS-Bits weg,
 * HS-Takt erst nach dem Verlassen und den 100 µs.
 */
static void gs101_test_ulps_exit(struct kunit *test)
{
	u32 st = DPHY_STATUS_ULPS_DAT | DPHY_STATUS_ULPS_CLK;
	u32 req = ESCMODE_TX_ULPS_CLK | ESCMODE_TX_ULPS_DATA;
	u32 ex = ESCMODE_TX_ULPS_CLK_EXIT | ESCMODE_TX_ULPS_DATA_EXIT;
	unsigned int sysreg;

	for (sysreg = 0; sysreg < 2; sysreg++) {
		struct gs101_model *m = model_new(test);
		struct gs101_seq_op *init, *enter, *exit;
		int ni = seq_build(test, true, sysreg, &init);
		int nen = ulps_build(test, true, sysreg, &enter);
		int nex = ulps_build(test, false, sysreg, &exit);
		int i_wait, i_ex, i_left, i_delay, i_clr, i_exclr, i_hs;

		model_run(test, m, init, ni);
		model_run(test, m, enter, nen);
		model_run(test, m, exit, nex);
		expect_dump(test, m);
		KUNIT_EXPECT_EQ(test, m->rg[GS101_RG_DSIM][DSIM_DPHY_STATUS / 4] & st, 0U);
		KUNIT_EXPECT_EQ(test, m->rg[GS101_RG_DSIM][DSIM_ESCMODE / 4] & (req | ex), 0U);

		i_wait = find_op(exit, nex, GS101_RG_DSIM, GS101_OP_POLL, DSIM_DPHY_STATUS, st, st);
		i_ex = find_op(exit, nex, GS101_RG_DSIM, GS101_OP_RMW, DSIM_ESCMODE, ex, ex);
		i_left = find_op(exit, nex, GS101_RG_DSIM, GS101_OP_POLL, DSIM_DPHY_STATUS, st, 0);
		i_delay = find_op(exit, nex, GS101_RG_DSIM, GS101_OP_DELAY, 0, 0, 0);
		i_clr = find_op(exit, nex, GS101_RG_DSIM, GS101_OP_RMW, DSIM_ESCMODE, req, 0);
		i_exclr = find_op(exit, nex, GS101_RG_DSIM, GS101_OP_RMW, DSIM_ESCMODE, ex, 0);
		i_hs = find_op(exit, nex, GS101_RG_DSIM, GS101_OP_RMW, DSIM_CLK_CTRL,
			       CLK_CTRL_TX_REQUEST_HSCLK, CLK_CTRL_TX_REQUEST_HSCLK);
		KUNIT_EXPECT_GE(test, i_wait, 0);
		KUNIT_EXPECT_GT(test, i_ex, i_wait);
		KUNIT_EXPECT_GT(test, i_left, i_ex);
		KUNIT_EXPECT_GT(test, i_delay, i_left);
		KUNIT_EXPECT_EQ(test, exit[i_delay].val, 100U);
		KUNIT_EXPECT_GT(test, i_clr, i_delay);
		KUNIT_EXPECT_GT(test, i_exclr, i_clr);
		KUNIT_EXPECT_GT(test, i_hs, i_exclr);
	}
}

/* Die bisherige Init ist durch die Aufteilung unverändert: Init = Austritt ohne ULPS-Schritte */
static void gs101_test_ulps_exit_is_init(struct kunit *test)
{
	struct gs101_seq_op *init, *exit;
	int ni = seq_build(test, true, true, &init);
	int nex = ulps_build(test, false, true, &exit);
	int i, j = 0;

	for (i = 0; i < nex; i++) {
		if (exit[i].off == DSIM_ESCMODE && exit[i].region == GS101_RG_DSIM &&
		    exit[i].kind == GS101_OP_RMW &&
		    (exit[i].mask & (ESCMODE_TX_ULPS_CLK | ESCMODE_TX_ULPS_CLK_EXIT)))
			continue;
		if (exit[i].kind == GS101_OP_DELAY ||
		    (exit[i].region == GS101_RG_DSIM && exit[i].kind == GS101_OP_POLL &&
		     exit[i].off == DSIM_DPHY_STATUS && (exit[i].mask & DPHY_STATUS_ULPS_CLK)))
			continue;
		KUNIT_ASSERT_LT(test, j, ni);
		KUNIT_EXPECT_EQ_MSG(test, memcmp(&exit[i], &init[j], sizeof(*init)), 0,
				    "Austritt Schritt %d gegen Init Schritt %d", i, j);
		j++;
	}
	KUNIT_EXPECT_EQ(test, j, ni);
}

/* zu kleiner Puffer: Fehler statt Überlauf */
static void gs101_test_overflow(struct kunit *test)
{
	struct gs101_seq_op ops[11];

	memset(ops, 0xa5, sizeof(ops));
	KUNIT_EXPECT_EQ(test, gs101_dsim_init_seq(false, 60, ops, 10), -E2BIG);
	KUNIT_EXPECT_EQ(test, gs101_dsim_stop_seq(true, ops, 10), -E2BIG);
	KUNIT_EXPECT_EQ(test, gs101_dsim_ulps_enter_seq(ops, 10), -E2BIG);
	KUNIT_EXPECT_EQ(test, gs101_dsim_ulps_exit_seq(true, 90, ops, 10), -E2BIG);
	KUNIT_EXPECT_EQ(test, ops[10].region, (u8)0xa5);
	KUNIT_EXPECT_EQ(test, ops[10].off, (u16)0xa5a5);
}

/*
 * 5e.1: Formeln der CAL je Bildrate (dsim_reg_get_cmd_timer,
 * dsim_calc_underrun) gegen die von Hand gerechneten Werte des Plans.
 */
static void gs101_test_rate_formulas(struct kunit *test)
{
	u32 te60 = gs101_dsim_te_ctrl1(GS101_DSI_HS_MBPS, 60);
	u32 te90 = gs101_dsim_te_ctrl1(GS101_DSI_HS_MBPS, 90);
	/* Einheit 100 Worttakte: µs = Zähler × 100 × 16 / HS-Takt in Mbit/s */
	u32 schutz60 = (te60 >> 16) * 1600 / GS101_DSI_HS_MBPS;
	u32 schutz90 = (te90 >> 16) * 1600 / GS101_DSI_HS_MBPS;
	u32 tout90 = (te90 & 0xffff) * 1600 / GS101_DSI_HS_MBPS;

	KUNIT_EXPECT_EQ(test, te60, 0x2B4B3221U);
	KUNIT_EXPECT_EQ(test, te90, TEST_TE_CTRL1_90);
	KUNIT_EXPECT_EQ(test, gs101_dsim_underrun(GS101_DSI_HS_MBPS, 60), 0x1E79U);
	KUNIT_EXPECT_EQ(test, gs101_dsim_underrun(GS101_DSI_HS_MBPS, 90), TEST_UNDERRUN_90);

	/* TE-Schutz 95 % der Periode: 15,8 ms bei 60 Hz, 10,6 ms bei 90 Hz */
	KUNIT_EXPECT_EQ(test, schutz60, 15832U);
	KUNIT_EXPECT_EQ(test, schutz90, 10554U);
	/* der Kern des Plans: der 60-Hz-Schutz verdeckt das nächste TE eines 90-Hz-Panels */
	KUNIT_EXPECT_GT(test, schutz60, 1000000U / 90);
	/* der 90-Hz-Schutz endet vor dem nächsten TE, das Timeout liegt dahinter */
	KUNIT_EXPECT_LT(test, schutz90, 1000000U / 90);
	KUNIT_EXPECT_GT(test, tout90, 1000000U / 90);

	/* Grenzfälle: keine Division durch 0; bei 240 Hz passt das Bild nicht in die Periode */
	KUNIT_EXPECT_EQ(test, gs101_dsim_te_ctrl1(GS101_DSI_HS_MBPS, 0), 0U);
	KUNIT_EXPECT_EQ(test, gs101_dsim_underrun(GS101_DSI_HS_MBPS, 0), 0U);
	KUNIT_EXPECT_EQ(test, gs101_dsim_underrun(0, 60), 0U);
	KUNIT_EXPECT_EQ(test, gs101_dsim_underrun(GS101_DSI_HS_MBPS, 240), 0U);
}

/* Registerwerte je Bildrate: 60 Hz Bootloader (wie seit 5b), 90 Hz CAL, sonst Fehler */
static void gs101_test_rate_regs(struct kunit *test)
{
	struct gs101_dsim_rate r;
	struct gs101_seq_op ops[4];

	KUNIT_EXPECT_EQ(test, gs101_dsim_rate_regs(60, &r), 0);
	KUNIT_EXPECT_EQ(test, r.underrun, 0x1DA7U);
	KUNIT_EXPECT_EQ(test, r.te_ctrl0, 0x40U);
	KUNIT_EXPECT_EQ(test, r.te_ctrl1, 0x2B343138U);
	KUNIT_EXPECT_EQ(test, gs101_dsim_rate_regs(90, &r), 0);
	KUNIT_EXPECT_EQ(test, r.underrun, TEST_UNDERRUN_90);
	KUNIT_EXPECT_EQ(test, r.te_ctrl0, 0x40U);
	KUNIT_EXPECT_EQ(test, r.te_ctrl1, TEST_TE_CTRL1_90);
	KUNIT_EXPECT_EQ(test, gs101_dsim_rate_regs(30, &r), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_dsim_rate_regs(120, &r), -EINVAL);

	KUNIT_EXPECT_EQ(test, gs101_dsim_rate_idx(60), 0);
	KUNIT_EXPECT_EQ(test, gs101_dsim_rate_idx(90), 1);
	KUNIT_EXPECT_EQ(test, gs101_dsim_rate_idx(0), -EINVAL);
	KUNIT_EXPECT_LT(test, gs101_dsim_rate_idx(90), GS101_RATES);

	/* unbekannte Bildrate: kein Ablauf, nichts geschrieben */
	memset(ops, 0xa5, sizeof(ops));
	KUNIT_EXPECT_EQ(test, gs101_dsim_init_seq(true, 75, ops, ARRAY_SIZE(ops)), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_dsim_ulps_exit_seq(true, 0, ops, ARRAY_SIZE(ops)), -EINVAL);
	KUNIT_EXPECT_EQ(test, ops[0].region, (u8)0xa5);
}

/*
 * 90-Hz-Folgen: Init und ULPS-Austritt (Hibernation) schreiben die
 * 90-Hz-Werte, alles andere wie im Dump; gegenüber 60 Hz ändern sich genau
 * die zwei Schreibschritte UNDERRUN_CTRL und CMD_TE_CTRL1.
 */
static void gs101_test_rate_seqs(struct kunit *test)
{
	unsigned int sysreg;

	for (sysreg = 0; sysreg < 2; sysreg++) {
		struct gs101_model *m = model_new(test);
		struct gs101_seq_op *i60, *i90, *x60, *x90, *enter;
		int n60 = seq_build_fps(test, true, sysreg, 60, &i60);
		int n90 = seq_build_fps(test, true, sysreg, 90, &i90);
		int nx60 = ulps_build_fps(test, false, sysreg, 60, &x60);
		int nx90 = ulps_build_fps(test, false, sysreg, 90, &x90);
		int nen = ulps_build(test, true, sysreg, &enter);
		int i, diff;

		/* Init bei 90 Hz */
		model_run(test, m, i90, n90);
		expect_dump_fps(test, m, 90);
		/* Hibernation: Eintritt, Austritt bei 90 Hz – die Werte bleiben 90 Hz */
		model_run(test, m, enter, nen);
		model_run(test, m, x90, nx90);
		expect_dump_fps(test, m, 90);
		/* zurück auf 60 Hz über den Austritt: wieder der Dump */
		model_run(test, m, enter, nen);
		model_run(test, m, x60, nx60);
		expect_dump_fps(test, m, 60);

		KUNIT_ASSERT_EQ(test, n60, n90);
		for (i = 0, diff = 0; i < n60; i++) {
			if (!memcmp(&i60[i], &i90[i], sizeof(*i60)))
				continue;
			diff++;
			KUNIT_EXPECT_EQ(test, i90[i].region, (u8)GS101_RG_DSIM);
			KUNIT_EXPECT_EQ(test, i90[i].kind, (u8)GS101_OP_WRITE);
			KUNIT_EXPECT_TRUE(test, i90[i].off == DSIM_UNDERRUN_CTRL ||
					  i90[i].off == DSIM_CMD_TE_CTRL1);
			KUNIT_EXPECT_EQ(test, i60[i].off, i90[i].off);
		}
		KUNIT_EXPECT_EQ(test, diff, 2);
		KUNIT_ASSERT_EQ(test, nx60, nx90);
		for (i = 0, diff = 0; i < nx60; i++)
			if (memcmp(&x60[i], &x90[i], sizeof(*x60)))
				diff++;
		KUNIT_EXPECT_EQ(test, diff, 2);
	}
}

static struct kunit_case gs101_dsim_seq_cases[] = {
	KUNIT_CASE(gs101_test_esc),
	KUNIT_CASE(gs101_test_dphy_timing),
	KUNIT_CASE(gs101_test_init_dump),
	KUNIT_CASE(gs101_test_init_sysreg),
	KUNIT_CASE(gs101_test_init_order),
	KUNIT_CASE(gs101_test_stop),
	KUNIT_CASE(gs101_test_reinit),
	KUNIT_CASE(gs101_test_ulps_enter),
	KUNIT_CASE(gs101_test_ulps_exit),
	KUNIT_CASE(gs101_test_ulps_exit_is_init),
	KUNIT_CASE(gs101_test_overflow),
	KUNIT_CASE(gs101_test_rate_formulas),
	KUNIT_CASE(gs101_test_rate_regs),
	KUNIT_CASE(gs101_test_rate_seqs),
	{ }
};

static struct kunit_suite gs101_dsim_seq_suite = {
	.name = "gs101-drm-dsim-seq",
	.test_cases = gs101_dsim_seq_cases,
};
kunit_test_suite(gs101_dsim_seq_suite);

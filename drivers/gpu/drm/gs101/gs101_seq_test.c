// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests of the sequence executor gs101_seq_run() (gs101_seq.c).
 * Instead of MMIO the "registers" live in normal memory; readl/writel
 * access them. Plus the case from the 5b review "STOPSTATE stays 0": the
 * DSIM stop reports the timeout but still switches PLL and lanes off.
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/bits.h>
#include <linux/errno.h>

#include "gs101_dsim_seq.h"
#include "gs101_regs.h"
#include "gs101_seq.h"

#define GS101_TEST_RG_SIZE	0x1000

struct gs101_seq_fix {
	struct gs101_seq_ctx ctx;
	u32 *rg[GS101_RG_COUNT];
};

/* Memory for the regions in @mask (BIT(GS101_RG_…)), the others are missing */
static struct gs101_seq_fix *fix_new(struct kunit *test, unsigned long mask)
{
	struct gs101_seq_fix *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	gs101_seq_ctx_init(&f->ctx, kunit_device_register(test, "gs101-seq-test"));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, f->ctx.dev);
	for (i = 0; i < GS101_RG_COUNT; i++) {
		if (!(mask & BIT(i)))
			continue;
		f->rg[i] = kunit_kzalloc(test, GS101_TEST_RG_SIZE, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, f->rg[i]);
		f->ctx.base[i] = (void __force __iomem *)f->rg[i];
	}
	return f;
}

static void gs101_test_seq_ops(struct kunit *test)
{
	struct gs101_seq_fix *f = fix_new(test, BIT(GS101_RG_DECON));
	static const struct gs101_seq_op ops[] = {
		{ GS101_RG_DECON, GS101_OP_WRITE, 0x020, ~0U, 0x00000113 },
		{ GS101_RG_DECON, GS101_OP_RMW, 0x020, 0x3, 0x0 },
		{ GS101_RG_DECON, GS101_OP_POLL, 0x020, 0x110, 0x110 },
		{ GS101_RG_DECON, GS101_OP_POLL_FRAME, 0x020, 0x3, 0x0 },
		{ GS101_RG_DECON, GS101_OP_RMW, 0xFFC, 0xF0, 0x5A },
	};
	u32 *r = f->rg[GS101_RG_DECON];

	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, ops, ARRAY_SIZE(ops), "Test", false), 0);
	KUNIT_EXPECT_EQ(test, r[0x020 / 4], 0x110U);
	KUNIT_EXPECT_EQ(test, r[0xFFC / 4], 0x50U);	/* only mask 0xF0 written */
}

static void gs101_test_seq_timeout(struct kunit *test)
{
	struct gs101_seq_fix *f = fix_new(test, BIT(GS101_RG_DECON));
	static const struct gs101_seq_op ops[] = {
		{ GS101_RG_DECON, GS101_OP_POLL, 0x010, 0x1, 0x1 },	/* bleibt 0 */
		{ GS101_RG_DECON, GS101_OP_WRITE, 0x014, ~0U, 0xA5 },
		{ GS101_RG_DECON, GS101_OP_POLL, 0x018, 0x1, 0x1 },	/* bleibt 0 */
		{ GS101_RG_DECON, GS101_OP_WRITE, 0x01C, ~0U, 0x5A },
	};
	u32 *r = f->rg[GS101_RG_DECON];

	/* without "best effort": abort at the first timeout */
	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, ops, ARRAY_SIZE(ops), "Test", false),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r[0x014 / 4], 0U);
	/* with "best effort": all steps, the first error is returned */
	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, ops, ARRAY_SIZE(ops), "Test", true),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, r[0x014 / 4], 0xA5U);
	KUNIT_EXPECT_EQ(test, r[0x01C / 4], 0x5AU);
}

/* programming errors abort even with "best effort" */
static void gs101_test_seq_invalid(struct kunit *test)
{
	struct gs101_seq_fix *f = fix_new(test, BIT(GS101_RG_DPP));
	static const struct gs101_seq_op missing[] = {
		{ GS101_RG_DMA, GS101_OP_WRITE, 0x000, ~0U, 1 },	/* not mapped */
		{ GS101_RG_DPP, GS101_OP_WRITE, 0x000, ~0U, 1 },
	};
	static const struct gs101_seq_op kind[] = {
		{ GS101_RG_DPP, 7, 0x004, ~0U, 1 },			/* unbekannte Art */
		{ GS101_RG_DPP, GS101_OP_WRITE, 0x008, ~0U, 1 },
	};
	static const struct gs101_seq_op region[] = {
		{ GS101_RG_COUNT, GS101_OP_WRITE, 0x000, ~0U, 1 },
	};
	u32 *r = f->rg[GS101_RG_DPP];

	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, missing, ARRAY_SIZE(missing), "Test", true),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, r[0x000 / 4], 0U);
	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, kind, ARRAY_SIZE(kind), "Test", true),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, r[0x008 / 4], 0U);
	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, region, ARRAY_SIZE(region), "Test", true),
			-EINVAL);
}

/* SYSREG: skipped without regmap, only allowed via RMW */
static void gs101_test_seq_sysreg(struct kunit *test)
{
	struct gs101_seq_fix *f = fix_new(test, BIT(GS101_RG_DSIM));
	static const struct gs101_seq_op ops[] = {
		{ GS101_RG_SYSREG, GS101_OP_RMW, SYSREG_DISP_MIPI_PHY_CON,
		  MIPI_PHY_CON_M_RESETN_M0, 0 },
		{ GS101_RG_DSIM, GS101_OP_WRITE, DSIM_SWRST, ~0U, SWRST_RESET },
	};
	static const struct gs101_seq_op bad[] = {
		{ GS101_RG_SYSREG, GS101_OP_WRITE, SYSREG_DISP_MIPI_PHY_CON, ~0U, 0 },
	};

	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, ops, ARRAY_SIZE(ops), "Test", false), 0);
	KUNIT_EXPECT_EQ(test, f->rg[GS101_RG_DSIM][DSIM_SWRST / 4], (u32)SWRST_RESET);
	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, bad, ARRAY_SIZE(bad), "Test", false),
			-EINVAL);
}

/*
 * Review 5b: if the link hangs, STOPSTATE never comes. The stop continues
 * "best effort": timeout returned, HS clock, lanes and PLL off anyway.
 */
static void gs101_test_seq_dsim_stuck(struct kunit *test)
{
	struct gs101_seq_fix *f = fix_new(test, BIT(GS101_RG_DSIM) |
					  BIT(GS101_RG_DPHY) | BIT(GS101_RG_BIAS));
	struct gs101_seq_op *ops;
	u32 *dphy = f->rg[GS101_RG_DPHY];
	unsigned int l;
	int n;

	ops = kunit_kcalloc(test, GS101_SEQ_MAX_OPS, sizeof(*ops), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ops);
	n = gs101_dsim_stop_seq(false, ops, GS101_SEQ_MAX_OPS);
	KUNIT_ASSERT_GT(test, n, 0);

	/* Link as after own init: HS clock on, PLL and lanes on; STOPSTATE 0 */
	f->rg[GS101_RG_DSIM][DSIM_CLK_CTRL / 4] = 0x06131F04;
	dphy[DPHY_PLL_CON(0) / 4] = 0x00001202;
	dphy[DPHY_MC_GNR_CON0 / 4] = GNR_CON0_PHY_ENABLE;
	for (l = 0; l < DPHY_LANES; l++)
		dphy[DPHY_MD_GNR_CON0(l) / 4] = GNR_CON0_PHY_ENABLE;

	KUNIT_EXPECT_EQ(test, gs101_seq_run(&f->ctx, ops, n, "Stopp", true), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, f->rg[GS101_RG_DSIM][DSIM_CLK_CTRL / 4] &
			CLK_CTRL_TX_REQUEST_HSCLK, 0U);
	KUNIT_EXPECT_EQ(test, dphy[DPHY_PLL_CON(0) / 4] & PLL_CON0_PLL_EN, 0U);
	KUNIT_EXPECT_EQ(test, dphy[DPHY_MC_GNR_CON0 / 4], 0U);
	for (l = 0; l < DPHY_LANES; l++)
		KUNIT_EXPECT_EQ(test, dphy[DPHY_MD_GNR_CON0(l) / 4], 0U);
}

static struct kunit_case gs101_seq_cases[] = {
	KUNIT_CASE(gs101_test_seq_ops),
	KUNIT_CASE(gs101_test_seq_timeout),
	KUNIT_CASE(gs101_test_seq_invalid),
	KUNIT_CASE(gs101_test_seq_sysreg),
	KUNIT_CASE(gs101_test_seq_dsim_stuck),
	{ }
};

static struct kunit_suite gs101_seq_suite = {
	.name = "gs101-drm-seq",
	.test_cases = gs101_seq_cases,
};
kunit_test_suite(gs101_seq_suite);

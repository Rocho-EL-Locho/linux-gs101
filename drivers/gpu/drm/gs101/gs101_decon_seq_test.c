// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit-Tests der DECON/DPP-Abläufe (gs101_decon_seq.c). Das Modell startet
 * im Bootloader-Zustand (Pixel6-Repo, docs/phase5/2026-10-13-regdump-2.txt).
 * Die Software-Resets setzen genau die Register zurück, die die
 * Reset-Messung gelöscht hat (docs/phase5/2026-10-13-reset-probe/, Spec 5c
 * 3.1); alle übrigen bleiben wie am Gerät stehen. Nach Stopp, Reset, Init,
 * Commit und Start muss jedes Konfigurationsregister wieder dem Dump
 * entsprechen. Im Vergiftungslauf schreiben die Resets 0xDEADBEEF statt der
 * Reset-Werte: Die Init darf sich auf keinen Reset-Wert verlassen.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <kunit/test.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/string.h>

#include "gs101_decon_seq.h"
#include "gs101_hw.h"
#include "gs101_regs.h"

#define GS101_POISON	0xDEADBEEF

static const u32 gs101_rg_size[GS101_RG_COUNT] = {
	[GS101_RG_DECON] = 0x6000,
	[GS101_RG_WIN] = 0x6000,
	[GS101_RG_SUB] = 0xA000,
	[GS101_RG_WINCON] = 0x6000,
	[GS101_RG_DMA] = 0x1000,
	[GS101_RG_DPP] = 0x1000,
	[GS101_RG_CMUDISP] = CMU_DISP_SIZE,
	[GS101_RG_SYSREGDISP] = SYSREG_DISP_BLK_SIZE,
};

struct gs101_dmodel {
	u32 *rg[GS101_RG_COUNT];
	bool poison;		/* Resets vergiften statt Reset-Werte zu setzen */
	bool run_stuck;		/* RUN_STATUS bleibt 1 (Stopp scheitert) */
};

struct gs101_reg_val {
	u8 region;
	u16 off;
	u32 val;
};

/* gemessen: was GLOBAL_CON.SRESET löscht (Dump A → B); GLOBAL_CON selbst → 0x20 */
static const struct gs101_reg_val gs101_reset_decon[] = {
	{ GS101_RG_DECON, 0x0004, 0x00000000 },	/* FRAME_COUNT */
	{ GS101_RG_DECON, 0x0060, 0x00000000 },	/* INT_EN */
	{ GS101_RG_DECON, 0x0064, 0x00000000 },	/* INT_EN_EXTRA */
	{ GS101_RG_DECON, 0x0200, 0x00000000 },	/* DATA_PATH_CON_0 */
	{ GS101_RG_DECON, 0x0210, 0x00000000 },	/* SRAM_EN_OF_PRI_0 */
	{ GS101_RG_DECON, 0x0214, 0x00000000 },	/* SRAM_EN_OF_PRI_1 (gemessen 0 → 0; Spec 3.1 „SRAM_EN_*“) */
	{ GS101_RG_DECON, 0x0218, 0x00000000 },	/* SRAM_EN_OF_SEC_0 */
	{ GS101_RG_DECON, 0x0220, 0x00000000 },	/* BLD_BG_IMG_SIZE_PRI */
	{ GS101_RG_DECON, 0x0290, 0x00000000 },	/* OF_SIZE_0 */
	{ GS101_RG_DECON, 0x0294, 0x00000000 },	/* OF_SIZE_1 */
	{ GS101_RG_DECON, 0x0298, 0x00000000 },	/* OF_SIZE_2 */
	{ GS101_RG_DECON, 0x029C, 0x00000000 },	/* OF_TH_TYPE */
	{ GS101_RG_WINCON, 0x5000, 0x00000000 },	/* WINCON5 */
};

/* gemessen: DSC_SW_RESET je Encoder (Dump B → C1), Offsets relativ zu DSC_OFFSET(i) */
static const struct gs101_reg_val gs101_reset_dsc[] = {
	{ GS101_RG_SUB, 0x000, 0x00000000 },	/* CONTROL_0 */
	{ GS101_RG_SUB, 0x004, 0x00000020 },	/* CONTROL_1 */
	{ GS101_RG_SUB, 0x00C, 0x00000000 },	/* CONTROL_3 */
	{ GS101_RG_SUB, 0x024, 0x30800000 },	/* PPS04_07 */
	{ GS101_RG_SUB, 0x028, 0x00000000 },
	{ GS101_RG_SUB, 0x02C, 0x00000000 },
	{ GS101_RG_SUB, 0x030, 0x020804C0 },
	{ GS101_RG_SUB, 0x034, 0x00200000 },
	{ GS101_RG_SUB, 0x038, 0x0000000F },
	{ GS101_RG_SUB, 0x03C, 0x00000000 },
	{ GS101_RG_SUB, 0x040, 0x18000000 },	/* PPS32_35 */
	{ GS101_RG_SUB, 0x06C, 0x1AB62AB6 },	/* PPS76_79 */
	{ GS101_RG_SUB, 0x070, 0x2AF42AF4 },
	{ GS101_RG_SUB, 0x074, 0x4B346374 },	/* PPS84_87 */
};

/* gemessen: IDMA_SRESET (DMA) und DPP_SRESET (DPP), Dump C2 → D */
static const struct gs101_reg_val gs101_reset_idma[] = {
	{ GS101_RG_DMA, 0x004, 0x00000FF6 },	/* RDMA_IRQ */
	{ GS101_RG_DMA, 0x008, 0x00400000 },	/* RDMA_IN_CTRL_0 */
	{ GS101_RG_DMA, 0x010, 0x00000000 },	/* RDMA_SRC_SIZE */
	{ GS101_RG_DMA, 0x018, 0x00000000 },	/* RDMA_IMG_SIZE */
	{ GS101_RG_DMA, 0x040, 0x00000000 },	/* RDMA_BASEADDR_Y8 */
	{ GS101_RG_DMA, 0x070, 0xFFFFFFFE },	/* RDMA_RECOVERY_CTRL */
	{ GS101_RG_DMA, 0x100, 0xFFFFFFFE },	/* RDMA_DEADLOCK_CTRL */
};

static const struct gs101_reg_val gs101_reset_dpp[] = {
	{ GS101_RG_DPP, 0x014, 0x00000003 },	/* DPP_COM_IRQ_MASK */
	{ GS101_RG_DPP, 0x020, 0x00000000 },	/* DPP_COM_LC_CON */
	{ GS101_RG_DPP, 0x038, 0x00000000 },	/* DPP_COM_IO_CON */
	{ GS101_RG_DPP, 0x03C, 0x00000000 },	/* DPP_COM_IMG_SIZE */
};

/*
 * Konfigurationsregister: Startwert = Bootloader-Dump; nach eigener Init,
 * Commit und Start müssen die Bits aus @mask @want sein (meist = Dump).
 */
struct gs101_dump_reg {
	u8 region;
	u16 off;
	u32 boot;
	u32 mask;
	u32 want;
};

#define DUMP(rg, o, v)	{ GS101_RG_##rg, o, v, ~0U, v }

static const struct gs101_dump_reg gs101_dump[] = {
	/* GLOBAL_CON ohne IDLE_STATUS (Status; im Dauerbetrieb des Bootloaders 0) */
	{ GS101_RG_DECON, 0x0020, 0x00000113, ~(u32)GLOBAL_CON_IDLE_STATUS, 0x00000113 },
	/* TRIG_CON: Dump mit Hook 0x3061 (Dauerübertragung); bei uns maskiert */
	{ GS101_RG_DECON, 0x0030, 0x00003061, ~0U, 0x00003070 },
	DUMP(DECON, 0x003C, 0x00000070),	/* TRIG_CON_SECURE (bleibt) */
	/* INT_EN: CAL ohne DQE (Bootloader 0x3000, IRQs aus) */
	{ GS101_RG_DECON, 0x0060, 0x00003000, ~0U, 0x00003011 },
	DUMP(DECON, 0x0064, 0x00000011),
	DUMP(DECON, 0x0068, 0xFFFFFFFF),	/* INT_TIMEOUT_VAL (bleibt) */
	DUMP(DECON, 0x0200, 0x000000B1),
	DUMP(DECON, 0x0210, 0x00001111),
	DUMP(DECON, 0x0214, 0x00000000),
	DUMP(DECON, 0x0218, 0x00001111),
	DUMP(DECON, 0x0220, 0x09600438),
	DUMP(DECON, 0x0224, 0x00000000),
	DUMP(DECON, 0x0228, 0x00000000),
	DUMP(DECON, 0x0290, 0x096000B4),
	DUMP(DECON, 0x0294, 0x000000B4),
	DUMP(DECON, 0x0298, 0x003000B4),
	DUMP(DECON, 0x029C, 0x00000005),
	DUMP(DECON, 0x02A0, 0x00000000),
	DUMP(DECON, 0x02C0, 0x00000000),
	DUMP(DECON, 0x02C4, 0x00000000),
	DUMP(DECON, 0x02C8, 0x00000000),
	DUMP(DECON, 0x02CC, 0x00000000),
	DUMP(DECON, 0x02D0, 0x00000000),
	DUMP(DECON, 0x02D4, 0x00000000),
	DUMP(DECON, 0x02E0, 0x00000040),	/* OF_WM_CON (bleibt) */
	DUMP(DECON, 0x0340, 0x00000004),	/* WAIT_CYCLE (bleibt) */
	DUMP(DECON, 0x5000, 0x00000000),	/* CLOCK_CON, gemessen (nicht im Dump) */
	DUMP(WIN, 0x0000, 0x00000001),		/* WIN0–5 SECURE_CON (bleiben) */
	DUMP(WIN, 0x1000, 0x00000001),
	DUMP(WIN, 0x2000, 0x00000001),
	DUMP(WIN, 0x3000, 0x00000001),
	DUMP(WIN, 0x4000, 0x00000001),
	DUMP(WIN, 0x5000, 0x00000001),
	DUMP(WIN, 0x5004, 0x00000102),
	DUMP(WIN, 0x5008, 0x00000000),
	DUMP(WIN, 0x500C, 0x00000000),
	DUMP(WIN, 0x5010, 0x095F0437),
	DUMP(WIN, 0x5014, 0x00000000),
	DUMP(WIN, 0x5018, 0x00000000),
	DUMP(WIN, 0x501C, 0x00000000),
	DUMP(WINCON, 0x0000, 0x00000000),
	DUMP(WINCON, 0x1000, 0x00000000),
	DUMP(WINCON, 0x2000, 0x00000000),
	DUMP(WINCON, 0x3000, 0x00000000),
	DUMP(WINCON, 0x4000, 0x00000000),
	DUMP(WINCON, 0x5000, 0x00000001),
	DUMP(SUB, 0x8000, 0x00000000),		/* DSIMIF0_SEL */
	DUMP(SUB, 0x8004, 0x00000032),		/* DSIMIF0_TE_TIMEOUT (bleibt) */
	DUMP(SUB, 0x9000, 0x00000004),		/* DSIMIF1_SEL (bleibt) */
	DUMP(SUB, 0x9004, 0x00000032),
	/* RDMA_ENABLE ohne OP_STATUS, RDMA_IRQ ohne anhängige Bits */
	{ GS101_RG_DMA, 0x000, 0x40000004, ~(u32)IDMA_OP_STATUS, 0x40000000 },
	{ GS101_RG_DMA, 0x004, 0x00010000, 0x0000FFFF, 0x00000000 },
	DUMP(DMA, 0x008, 0xFF400000),
	DUMP(DMA, 0x010, 0x09600438),
	DUMP(DMA, 0x014, 0x00000000),
	DUMP(DMA, 0x018, 0x09600438),
	DUMP(DMA, 0x040, 0xFAC00000),
	DUMP(DMA, 0x044, 0x00000000),
	DUMP(DMA, 0x070, 0x001339E0),
	DUMP(DMA, 0x100, 0x03D487A1),
	DUMP(DMA, 0x110, 0x00003333),		/* RDMA_BUS_CTRL (bleibt) */
	DUMP(DMA, 0x130, 0x44444444),
	DUMP(DMA, 0x134, 0x44444444),
	DUMP(DMA, 0x140, 0x00000000),
	DUMP(DMA, 0x200, 0x00000001),		/* MST/SLV_SECURITY (bleiben) */
	DUMP(DMA, 0x204, 0x00000001),
	DUMP(DPP, 0x010, 0x00000000),
	DUMP(DPP, 0x014, 0x00000000),
	DUMP(DPP, 0x020, 0x00000001),
	DUMP(DPP, 0x034, 0x00000001),		/* DPP_COM_TZPC (bleibt) */
	DUMP(DPP, 0x038, 0x00000080),
	DUMP(DPP, 0x03C, 0x09600438),
};

/* DSC0; DSC1 liegt 0x1000 weiter und ist im Dump identisch */
static const struct { u16 off; u32 val; } gs101_dump_dsc[] = {
	{ 0x000, 0x0000000E }, { 0x004, 0x00000222 }, { 0x008, 0x00000001 },
	{ 0x00C, 0x000030B4 }, { 0x010, 0x00008408 },
	{ 0x020, 0x11000089 }, { 0x024, 0x30800960 }, { 0x028, 0x021C0030 },
	{ 0x02C, 0x021C021C }, { 0x030, 0x020001B4 }, { 0x034, 0x002004A6 },
	{ 0x038, 0x0007000C }, { 0x03C, 0x020B021F }, { 0x040, 0x180010F0 },
	{ 0x044, 0x030C2000 }, { 0x048, 0x060B0B33 }, { 0x04C, 0x0E1C2A38 },
	{ 0x050, 0x46546269 }, { 0x054, 0x7077797B }, { 0x058, 0x7D7E0102 },
	{ 0x05C, 0x01000940 }, { 0x060, 0x09BE19FC }, { 0x064, 0x19FA19F8 },
	{ 0x068, 0x1A381A78 }, { 0x06C, 0x1AB62AF6 }, { 0x070, 0x2B342B74 },
	{ 0x074, 0x3B746BF4 },
};

/* Bootloader-Puffer: 1080×2400 ARGB8888 bei 0xFAC00000 (Formatcode 0) */
static const struct gs101_dpp_frame gs101_boot_frame = {
	.addr = 0xFAC00000, .width = 1080, .height = 2400,
	.src_w = 1080, .src_h = 2400, .dma_fmt = 0, .alpha = true,
};

static u32 *reg(struct gs101_dmodel *m, u8 rg, u16 off)
{
	return &m->rg[rg][off / 4];
}

static struct gs101_dmodel *model_new(struct kunit *test, bool poison)
{
	struct gs101_dmodel *m = kunit_kzalloc(test, sizeof(*m), GFP_KERNEL);
	unsigned int i, d;

	KUNIT_ASSERT_NOT_NULL(test, m);
	for (i = 0; i < GS101_RG_COUNT; i++) {
		if (!gs101_rg_size[i])
			continue;
		m->rg[i] = kunit_kzalloc(test, gs101_rg_size[i], GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, m->rg[i]);
	}
	m->poison = poison;
	for (i = 0; i < ARRAY_SIZE(gs101_dump); i++)
		*reg(m, gs101_dump[i].region, gs101_dump[i].off) = gs101_dump[i].boot;
	for (d = 0; d < GS101_DSC_COUNT; d++)
		for (i = 0; i < ARRAY_SIZE(gs101_dump_dsc); i++)
			*reg(m, GS101_RG_SUB, DSC_OFFSET(d) + gs101_dump_dsc[i].off) =
				gs101_dump_dsc[i].val;
	return m;
}

static void model_apply(struct gs101_dmodel *m, u16 base,
			const struct gs101_reg_val *t, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		*reg(m, t[i].region, base + t[i].off) = m->poison ? GS101_POISON : t[i].val;
}

/* Hardware-Antworten nach einem Schreibzugriff */
static void model_hw(struct gs101_dmodel *m, const struct gs101_seq_op *op)
{
	u32 *gc = reg(m, GS101_RG_DECON, DECON_GLOBAL_CON);
	u32 *r = reg(m, op->region, op->off);
	unsigned int i;

	switch (op->region) {
	case GS101_RG_DECON:
		if (op->off == DECON_GLOBAL_CON && (*gc & GLOBAL_CON_SRESET)) {
			model_apply(m, 0, gs101_reset_decon, ARRAY_SIZE(gs101_reset_decon));
			*gc = GLOBAL_CON_IDLE_STATUS;		/* gemessen 0x20 */
		}
		if (op->off == DECON_SHD_REG_UP_REQ) {
			bool en = (*gc & GLOBAL_CON_DECON_EN) && (*gc & GLOBAL_CON_DECON_EN_F);

			if ((*r & SHD_REG_UP_REQ_GLOBAL) && (en || m->run_stuck))
				*gc |= GLOBAL_CON_RUN_STATUS;
			else if (*r & SHD_REG_UP_REQ_GLOBAL)
				*gc &= ~GLOBAL_CON_RUN_STATUS;
			*r = 0;					/* löscht sich selbst */
		}
		break;
	case GS101_RG_SUB:
		for (i = 0; i < GS101_DSC_COUNT; i++) {
			if (op->off != DSC_OFFSET(i) + DSC_CONTROL_1 || !(*r & DSC_SW_RESET))
				continue;
			model_apply(m, DSC_OFFSET(i), gs101_reset_dsc,
				    ARRAY_SIZE(gs101_reset_dsc));
			*r &= ~DSC_SW_RESET;
		}
		break;
	case GS101_RG_DMA:
		if (op->off == RDMA_ENABLE && (*r & IDMA_SRESET)) {
			model_apply(m, 0, gs101_reset_idma, ARRAY_SIZE(gs101_reset_idma));
			*r &= ~IDMA_SRESET;
		}
		break;
	case GS101_RG_DPP:
		if (op->off == DPP_COM_SWRST_CON && (*r & DPP_SRESET)) {
			model_apply(m, 0, gs101_reset_dpp, ARRAY_SIZE(gs101_reset_dpp));
			*r &= ~DPP_SRESET;
		}
		break;
	}
}

/* spielt @ops ab; Rückgabe: Zahl der Warteschritte, deren Bedingung nicht gilt */
static int model_run(struct kunit *test, struct gs101_dmodel *m,
		     const struct gs101_seq_op *ops, int n)
{
	int i, failed = 0;

	KUNIT_ASSERT_GT(test, n, 0);
	for (i = 0; i < n; i++) {
		const struct gs101_seq_op *op = &ops[i];
		u32 *r;

		KUNIT_ASSERT_LT_MSG(test, op->region, GS101_RG_COUNT, "Schritt %d", i);
		KUNIT_ASSERT_LT_MSG(test, op->off, gs101_rg_size[op->region],
				    "Schritt %d: Bereich %u +0x%04x", i, op->region, op->off);
		KUNIT_ASSERT_EQ_MSG(test, op->off % 4, 0, "Schritt %d", i);
		r = reg(m, op->region, op->off);
		switch (op->kind) {
		case GS101_OP_WRITE:
			*r = op->val;
			model_hw(m, op);
			break;
		case GS101_OP_RMW:
			*r = (*r & ~op->mask) | (op->val & op->mask);
			model_hw(m, op);
			break;
		case GS101_OP_POLL:
		case GS101_OP_POLL_FRAME:
			if ((*r & op->mask) != op->val)
				failed++;
			break;
		default:
			KUNIT_FAIL(test, "Schritt %d: unbekannte Art %u", i, op->kind);
		}
	}
	return failed;
}

typedef int (*gs101_build_t)(struct gs101_seq_op *ops, size_t max);

static int build(struct kunit *test, gs101_build_t fn, struct gs101_seq_op **ops)
{
	int n;

	*ops = kunit_kcalloc(test, GS101_SEQ_MAX_OPS, sizeof(**ops), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, *ops);
	n = fn(*ops, GS101_SEQ_MAX_OPS);
	KUNIT_ASSERT_GT(test, n, 0);
	return n;
}

static int stop_perframe(struct gs101_seq_op *ops, size_t max)
{
	return gs101_decon_stop_seq(false, ops, max);
}

static int stop_instant(struct gs101_seq_op *ops, size_t max)
{
	return gs101_decon_stop_seq(true, ops, max);
}

static void run_fn(struct kunit *test, struct gs101_dmodel *m, gs101_build_t fn)
{
	struct gs101_seq_op *ops;
	int n = build(test, fn, &ops);

	KUNIT_EXPECT_EQ(test, model_run(test, m, ops, n), 0);
}

static void run_commit(struct kunit *test, struct gs101_dmodel *m,
		       const struct gs101_dpp_frame *f)
{
	struct gs101_seq_op ops[GS101_DPP_COMMIT_OPS];
	int n = gs101_dpp_commit_seq(f, ops, ARRAY_SIZE(ops));

	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, model_run(test, m, ops, n), 0);
}

/* Display aus wie gs101_decon.c/gs101_dpp.c: DECON stoppen, zurücksetzen, dann DPP */
static void model_off(struct kunit *test, struct gs101_dmodel *m)
{
	run_fn(test, m, stop_perframe);
	run_fn(test, m, gs101_decon_reset_seq);
	run_fn(test, m, gs101_dpp_stop_seq);
}

/* Display an: DECON-Init + IRQs, DPP-Init + Commit, Start */
static void model_on(struct kunit *test, struct gs101_dmodel *m)
{
	run_fn(test, m, gs101_decon_init_seq);
	run_fn(test, m, gs101_decon_irq_seq);
	run_fn(test, m, gs101_dpp_init_seq);
	run_commit(test, m, &gs101_boot_frame);
	run_fn(test, m, gs101_decon_start_seq);
}

static void expect_dump(struct kunit *test, struct gs101_dmodel *m)
{
	unsigned int i, d;

	for (i = 0; i < ARRAY_SIZE(gs101_dump); i++) {
		const struct gs101_dump_reg *e = &gs101_dump[i];

		KUNIT_EXPECT_EQ_MSG(test, *reg(m, e->region, e->off) & e->mask,
				    e->want & e->mask, "Bereich %u +0x%04x",
				    e->region, e->off);
	}
	for (d = 0; d < GS101_DSC_COUNT; d++)
		for (i = 0; i < ARRAY_SIZE(gs101_dump_dsc); i++)
			KUNIT_EXPECT_EQ_MSG(test,
				*reg(m, GS101_RG_SUB, DSC_OFFSET(d) + gs101_dump_dsc[i].off),
				gs101_dump_dsc[i].val, "DSC%u +0x%03x", d, gs101_dump_dsc[i].off);
}

/* nach Display aus: die gemessenen Reset-Werte (Abnahme 3) */
static void gs101_test_decon_off(struct kunit *test)
{
	struct gs101_dmodel *m = model_new(test, false);
	unsigned int d;

	model_off(test, m);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DECON, DECON_GLOBAL_CON), 0x00000020U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DECON, DECON_DATA_PATH_CON_0), 0U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DECON, DECON_TRIG_CON), 0x00003070U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_WINCON, DECON_WIN_OFFSET(5)), 0U);
	for (d = 0; d < GS101_DSC_COUNT; d++)
		KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_SUB, DSC_OFFSET(d) + DSC_CONTROL_1),
				0x00000020U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DMA, RDMA_IN_CTRL_0), 0x00400000U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DMA, RDMA_BASEADDR_Y8), 0U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DPP, DPP_COM_IO_CON), 0U);
}

/* Aus/An zweimal hintereinander: jedes Konfigurationsregister wie im Dump */
static void gs101_test_decon_cycle(struct kunit *test)
{
	struct gs101_dmodel *m = model_new(test, false);

	model_off(test, m);
	model_on(test, m);
	expect_dump(test, m);
	model_off(test, m);
	model_on(test, m);
	expect_dump(test, m);
}

/* Vergiftung: die Init hängt an keinem Reset-Wert (Spec 5c 4.8) */
static void gs101_test_decon_poison(struct kunit *test)
{
	struct gs101_dmodel *m = model_new(test, true);

	model_off(test, m);
	model_on(test, m);
	expect_dump(test, m);
}

/* RUN_STATUS bleibt 1: beide Stopps melden ihr Zeitlimit (dann kein Reset) */
static void gs101_test_decon_stop_stuck(struct kunit *test)
{
	struct gs101_dmodel *m = model_new(test, false);
	struct gs101_seq_op *pf, *inst;
	int npf = build(test, stop_perframe, &pf);
	int ninst = build(test, stop_instant, &inst);

	m->run_stuck = true;
	KUNIT_EXPECT_EQ(test, model_run(test, m, pf, npf), 1);
	KUNIT_EXPECT_EQ(test, model_run(test, m, inst, ninst), 1);
	KUNIT_EXPECT_EQ(test, pf[npf - 1].kind, GS101_OP_POLL_FRAME);
	KUNIT_EXPECT_EQ(test, inst[ninst - 1].kind, GS101_OP_POLL_FRAME);
	/* Daten bleiben stehen, nur Trigger maskiert und DECON_EN aus */
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DECON, DECON_DATA_PATH_CON_0), 0x000000B1U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DECON, DECON_GLOBAL_CON) &
			(GLOBAL_CON_DECON_EN | GLOBAL_CON_DECON_EN_F), 0U);
}

/*
 * Review 5c: Stopp gescheitert (RUN_STATUS hing) → kein Reset, auch nicht
 * des DPP. Beim nächsten An steht der DECON wieder: Der Treiber stoppt
 * erneut, setzt zurück und initialisiert; der DPP behält seine Register.
 */
static void gs101_test_decon_noreset_on(struct kunit *test)
{
	struct gs101_dmodel *m = model_new(test, false);
	struct gs101_seq_op *pf, *inst;
	int npf = build(test, stop_perframe, &pf);
	int ninst = build(test, stop_instant, &inst);
	enum gs101_decon_state st;

	m->run_stuck = true;
	KUNIT_EXPECT_EQ(test, model_run(test, m, pf, npf), 1);
	KUNIT_EXPECT_EQ(test, model_run(test, m, inst, ninst), 1);
	st = gs101_decon_stop_state(-ETIMEDOUT, -ETIMEDOUT, -ECANCELED);
	KUNIT_ASSERT_EQ(test, st, GS101_DECON_OFF_NORESET);
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_reset_dpp(st));
	/* DPP unberührt: Bildadresse und Format stehen noch */
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DMA, RDMA_BASEADDR_Y8), 0xFAC00000U);

	m->run_stuck = false;
	KUNIT_ASSERT_EQ(test, gs101_decon_enable_act(st), GS101_DECON_ACT_STOP_RESET_INIT);
	KUNIT_EXPECT_EQ(test, model_run(test, m, inst, ninst), 0);
	run_fn(test, m, gs101_decon_reset_seq);
	run_fn(test, m, gs101_decon_init_seq);
	run_fn(test, m, gs101_decon_irq_seq);
	run_commit(test, m, &gs101_boot_frame);	/* DPP ohne Init: nicht zurückgesetzt */
	run_fn(test, m, gs101_decon_start_seq);
	expect_dump(test, m);
}

/* erster Schritt mit Bereich/Art/Offset, dessen Maske @mask abdeckt und dort @val setzt */
static int find_op(const struct gs101_seq_op *ops, int n, u8 rg, u8 kind,
		   u16 off, u32 mask, u32 val)
{
	int i;

	for (i = 0; i < n; i++)
		if (ops[i].region == rg && ops[i].kind == kind && ops[i].off == off &&
		    (ops[i].mask & mask) == mask && (ops[i].val & mask) == (val & mask))
			return i;
	return -1;
}

/* Reihenfolge wie decon_reg_init/decon_reg_stop/decon_reg_start */
static void gs101_test_decon_order(struct kunit *test)
{
	struct gs101_seq_op *init, *stop, *start;
	int ni = build(test, gs101_decon_init_seq, &init);
	int ns = build(test, stop_perframe, &stop);
	int nst = build(test, gs101_decon_start_seq, &start);
	int i_path = find_op(init, ni, GS101_RG_DECON, GS101_OP_WRITE,
			     DECON_DATA_PATH_CON_0, ~0U, GS101_BOOT_DATA_PATH);
	int i_dsc = find_op(init, ni, GS101_RG_SUB, GS101_OP_WRITE,
			    DSC_OFFSET(0) + DSC_CONTROL_1, ~0U, 0x222);
	int i_of = find_op(init, ni, GS101_RG_DECON, GS101_OP_WRITE, DECON_OF_SIZE_0,
			   ~0U, 0x096000B4);
	int i_win = find_op(stop, ns, GS101_RG_WINCON, GS101_OP_RMW,
			    DECON_WIN_OFFSET(5), WIN_EN, 0);
	int i_ef = find_op(stop, ns, GS101_RG_DECON, GS101_OP_RMW, DECON_GLOBAL_CON,
			   GLOBAL_CON_DECON_EN_F, 0);
	int i_en = find_op(start, nst, GS101_RG_DECON, GS101_OP_RMW, DECON_GLOBAL_CON,
			   GLOBAL_CON_DECON_EN | GLOBAL_CON_DECON_EN_F,
			   GLOBAL_CON_DECON_EN | GLOBAL_CON_DECON_EN_F);
	int i_shd = find_op(start, nst, GS101_RG_DECON, GS101_OP_WRITE,
			    DECON_SHD_REG_UP_REQ, ~0U, gs101_shd_up_req());
	int i;

	KUNIT_EXPECT_GE(test, i_path, 0);
	KUNIT_EXPECT_GT(test, i_dsc, i_path);	/* DSC-Encoder nach dem Datenpfad */
	KUNIT_EXPECT_GT(test, i_of, i_dsc);	/* FIFO-Größen aus der DSC-Rechnung */
	KUNIT_EXPECT_GE(test, i_win, 0);
	KUNIT_EXPECT_GT(test, i_ef, i_win);	/* Fenster aus vor dem Stopp */
	KUNIT_EXPECT_GE(test, i_en, 0);
	KUNIT_EXPECT_GT(test, i_shd, i_en);	/* EN vor dem Shadow-Update */
	KUNIT_EXPECT_EQ(test, start[nst - 1].kind, GS101_OP_POLL);
	/* die Init startet nichts: DECON_EN wird nie gesetzt */
	for (i = 0; i < ni; i++)
		KUNIT_EXPECT_FALSE_MSG(test, init[i].region == GS101_RG_DECON &&
				       init[i].off == DECON_GLOBAL_CON &&
				       (init[i].val & init[i].mask & GLOBAL_CON_DECON_EN),
				       "Schritt %d setzt DECON_EN", i);
}

/* DECON-Abläufe berühren den DPP nicht und umgekehrt (getrennte Kontexte) */
static void gs101_test_decon_regions(struct kunit *test)
{
	static const gs101_build_t decon[] = {
		gs101_decon_init_seq, gs101_decon_irq_seq, gs101_decon_start_seq,
		stop_perframe, stop_instant, gs101_decon_reset_seq,
	};
	static const gs101_build_t dpp[] = { gs101_dpp_init_seq, gs101_dpp_stop_seq };
	struct gs101_seq_op *ops;
	unsigned int k;
	int i, n;

	for (k = 0; k < ARRAY_SIZE(decon); k++) {
		n = build(test, decon[k], &ops);
		for (i = 0; i < n; i++)
			KUNIT_EXPECT_TRUE_MSG(test, ops[i].region >= GS101_RG_DECON &&
					      ops[i].region <= GS101_RG_WINCON,
					      "DECON-Ablauf %u Schritt %d: Bereich %u",
					      k, i, ops[i].region);
	}
	for (k = 0; k < ARRAY_SIZE(dpp); k++) {
		n = build(test, dpp[k], &ops);
		for (i = 0; i < n; i++)
			KUNIT_EXPECT_TRUE_MSG(test, ops[i].region == GS101_RG_DMA ||
					      ops[i].region == GS101_RG_DPP,
					      "DPP-Ablauf %u Schritt %d: Bereich %u",
					      k, i, ops[i].region);
	}
}

/* Commit-Werte für einen gepolsterten XRGB-Puffer (phoc) */
static void gs101_test_dpp_commit(struct kunit *test)
{
	struct gs101_dmodel *m = model_new(test, false);
	struct gs101_seq_op ops[GS101_DPP_COMMIT_OPS];
	struct gs101_dpp_frame f = {
		.addr = 0xF1500000, .width = 1088, .height = 2400,
		.src_w = 1080, .src_h = 2400, .dma_fmt = 4, .alpha = false,
	};

	run_commit(test, m, &f);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DMA, RDMA_SRC_SIZE), 0x09600440U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DMA, RDMA_IMG_SIZE), 0x09600438U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DPP, DPP_COM_IMG_SIZE), 0x09600438U);
	/* Format 4, Alpha und IC_MAX bleiben (Dump A unter r22: 0xFF400400) */
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DMA, RDMA_IN_CTRL_0), 0xFF400400U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DMA, RDMA_BASEADDR_Y8), 0xF1500000U);
	KUNIT_EXPECT_EQ(test, *reg(m, GS101_RG_DPP, DPP_COM_IO_CON), 0U);
	f.dma_fmt = 0x40;
	KUNIT_EXPECT_EQ(test, gs101_dpp_commit_seq(&f, ops, ARRAY_SIZE(ops)), -EINVAL);
}

/* zu kleiner Puffer: Fehler statt Überlauf */
static void gs101_test_decon_overflow(struct kunit *test)
{
	struct gs101_seq_op ops[4];

	memset(ops, 0xa5, sizeof(ops));
	KUNIT_EXPECT_EQ(test, gs101_decon_init_seq(ops, 3), -E2BIG);
	KUNIT_EXPECT_EQ(test, gs101_decon_reset_seq(ops, 3), -E2BIG);
	KUNIT_EXPECT_EQ(test, gs101_dpp_init_seq(ops, 3), -E2BIG);
	KUNIT_EXPECT_EQ(test, gs101_dpp_commit_seq(&gs101_boot_frame, ops, 3), -E2BIG);
	KUNIT_EXPECT_EQ(test, ops[3].region, (u8)0xa5);
}

/*
 * Phase 5d.2: CMU_DISP und SYSREG_DISP nach dem Aus der Domäne DISP. Reset-
 * Werte aus Vorab-Test 3 (docs/phase5/2026-10-13-vorab-5d2/pd-test-r27.txt),
 * Sollwerte aus Vorab-Lesetest 1 (reg-probe-1-cmu-disp-s2mpu0.log). Im
 * Vergiftungslauf stehen überall 0xDEADBEEF: Der Ablauf muss jedes
 * Register selbst schreiben, auch die, die das Aus behält.
 */
static void gs101_test_disp_restore(struct kunit *test)
{
	struct {
		u8 rg;
		u16 off;
		u32 reset;
		u32 boot;
	} r[3 + CMU_DISP_QCH_COUNT + 2] = {
		{ GS101_RG_CMUDISP, CMU_DISP_DIV_BUSP, 0, 0x00000001 },
		{ GS101_RG_CMUDISP, CMU_DISP_PLL_CON0_BUS_USER, 0, 0x00000010 },
		{ GS101_RG_CMUDISP, CMU_DISP_CONTROLLER_OPTION, 0, 0xF1000000 },
	};
	struct gs101_seq_op *ops;
	struct gs101_dmodel *m;
	unsigned int i, k, n_r = 3;
	int n, pos_mux = -1, pos_opt = -1;

	for (i = 0; i < CMU_DISP_QCH_COUNT; i++)
		r[n_r++] = (typeof(r[0])){ GS101_RG_CMUDISP, CMU_DISP_QCH_CON(i),
					   0x003F0002, 0x003F0002 };
	r[n_r++] = (typeof(r[0])){ GS101_RG_SYSREGDISP, SYSREG_DISP_DRCG_EN, 0, 0 };
	r[n_r++] = (typeof(r[0])){ GS101_RG_SYSREGDISP, SYSREG_DISP_MEMCLK, 1, 1 };
	KUNIT_ASSERT_EQ(test, n_r, (unsigned int)ARRAY_SIZE(r));

	n = build(test, gs101_disp_restore_seq, &ops);
	for (i = 0; i < n; i++) {
		KUNIT_EXPECT_TRUE_MSG(test, ops[i].region == GS101_RG_CMUDISP ||
				      ops[i].region == GS101_RG_SYSREGDISP,
				      "Schritt %u: Bereich %u", i, ops[i].region);
		KUNIT_EXPECT_EQ_MSG(test, ops[i].kind, (u8)GS101_OP_WRITE, "Schritt %u", i);
		if (ops[i].off == CMU_DISP_PLL_CON0_BUS_USER)
			pos_mux = i;
		if (ops[i].off == CMU_DISP_CONTROLLER_OPTION)
			pos_opt = i;
	}
	/* wie Android disp_save: erst Teiler und Mux, zuletzt die Auto-Gating-Option */
	KUNIT_EXPECT_GE(test, pos_mux, 0);
	KUNIT_EXPECT_GT(test, pos_opt, pos_mux);

	for (k = 0; k < 2; k++) {
		m = model_new(test, false);
		for (i = 0; i < ARRAY_SIZE(r); i++)
			*reg(m, r[i].rg, r[i].off) = k ? GS101_POISON : r[i].reset;
		KUNIT_EXPECT_TRUE(test, gs101_disp_needs_restore(
			*reg(m, GS101_RG_CMUDISP, CMU_DISP_PLL_CON0_BUS_USER),
			*reg(m, GS101_RG_CMUDISP, CMU_DISP_CONTROLLER_OPTION)));
		KUNIT_EXPECT_EQ(test, model_run(test, m, ops, n), 0);
		for (i = 0; i < ARRAY_SIZE(r); i++)
			KUNIT_EXPECT_EQ_MSG(test, *reg(m, r[i].rg, r[i].off), r[i].boot,
					    "%s: Bereich %u +0x%04x", k ? "vergiftet" : "Reset",
					    r[i].rg, r[i].off);
		KUNIT_EXPECT_FALSE(test, gs101_disp_needs_restore(
			*reg(m, GS101_RG_CMUDISP, CMU_DISP_PLL_CON0_BUS_USER),
			*reg(m, GS101_RG_CMUDISP, CMU_DISP_CONTROLLER_OPTION)));
	}
}

static struct kunit_case gs101_decon_seq_cases[] = {
	KUNIT_CASE(gs101_test_decon_off),
	KUNIT_CASE(gs101_test_decon_cycle),
	KUNIT_CASE(gs101_test_decon_poison),
	KUNIT_CASE(gs101_test_decon_stop_stuck),
	KUNIT_CASE(gs101_test_decon_noreset_on),
	KUNIT_CASE(gs101_test_decon_order),
	KUNIT_CASE(gs101_test_decon_regions),
	KUNIT_CASE(gs101_test_dpp_commit),
	KUNIT_CASE(gs101_test_decon_overflow),
	KUNIT_CASE(gs101_test_disp_restore),
	{ }
};

static struct kunit_suite gs101_decon_seq_suite = {
	.name = "gs101-drm-decon-seq",
	.test_cases = gs101_decon_seq_cases,
};
kunit_test_suite(gs101_decon_seq_suite);

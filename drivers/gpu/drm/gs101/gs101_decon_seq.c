// SPDX-License-Identifier: GPL-2.0-only
/*
 * Abläufe für DECON0 und DPP L0 (gs101_decon_seq.h). Werte und Reihenfolge
 * nach der Android-CAL; wo der Bootloader von ihr abweicht, gilt sein Wert
 * (Spec 5c, Abschnitt 3.2/3.3; Dump docs/phase5/2026-10-13-regdump-2.txt).
 * Register, die ein Software-Reset löscht (Spec 5c 3.1), werden ganz
 * geschrieben, nicht per RMW – so hängt nichts an Reset-Werten.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/kernel.h>

#include "gs101_decon_seq.h"
#include "gs101_hw.h"
#include "gs101_regs.h"

/* 1080×2400; DSC: 2 Encoder à 1 Slice von 540 × 48 Pixel, 8 bpp */
#define GS101_SIZE(w, h)	(((h) << 16) | (w))
#define GS101_DSC_COMP_W	180	/* ALIGN(DIV_ROUND_UP(540, 3), 4) */
#define GS101_DSC_SLICE_H	48

/* Bootloader-Werte, wo CAL bzw. Android-DT abweichen (Spec 5c 3.2/3.3) */
#define GS101_SRAM_PRI_0	0x00001111	/* CAL 0x11111111 (alle 13 SRAMs) */
#define GS101_SRAM_PRI_1	0x00000000	/* CAL 0x00011111 */
#define GS101_SRAM_SEC_0	0x00001111	/* = CAL */
#define GS101_TRIG_CON_IDLE	0x00003070	/* HW-Trigger von DDI0, maskiert; Bits 5/6/12/13 wie gemessen */
#define GS101_DSC_CONTROL_0	0x0000000E	/* nur Bootloader (CAL schreibt nie; Reset 0) */
#define GS101_DSC_CONTROL_1	0x00000222	/* Swap, Slice-Wechsel, Flatness 2 */
#define GS101_DSC_CONTROL_3	0x000030B4	/* Rest 3, 180 Gruppen je Zeile */
#define GS101_WIN_FUNC_COPY	0x00000102	/* PD_FUNC_COPY; CAL USER_DEFINED 0x00FF0D02 */
#define GS101_RDMA_IN_CTRL_0	0xFF400000	/* Alpha 0xFF, IC_MAX 0x40 */
#define GS101_RDMA_MO		0x40000000	/* ASSIGNED_MO 0x40 */
#define GS101_RDMA_QOS_LUT	0x44444444
/* rcv_num 630000 (DISP-Takt des Bootloaders; die CAL nimmt den Laufzeit-Takt) */
#define GS101_RDMA_RECOVERY	0x001339E0	/* NUM 630000, EN 0 */
#define GS101_RDMA_DEADLOCK	0x03D487A1	/* NUM 630000 × 51, EN 1 */

#define GS101_DECON_INT_EN	(INT_EN_FRAME_DONE | INT_EN_FRAME_START | \
				 INT_EN_EXTRA | INT_EN_MASTER)	/* CAL ohne DQE */
#define GS101_INT_EXTRA		(INT_EXTRA_RESOURCE_CONFLICT | INT_EXTRA_TIME_OUT)
#define GS101_INT_PEND_ALL	(INT_PEND_DQE_DIMMING_END | INT_PEND_DQE_DIMMING_START | \
				 INT_PEND_FRAME_DONE | INT_PEND_FRAME_START)
/* je Commit gesetzte Felder in RDMA_IN_CTRL_0: Format, keine Drehung/Kompression/Blöcke */
#define GS101_IN_CTRL_COMMIT	(IDMA_IMG_FORMAT_MASK | IDMA_SBWC_LOSSY | IDMA_ROT_MASK | \
				 IDMA_CSET_EN | IDMA_SBWC_EN | IDMA_AFBC_EN | IDMA_BLOCK_EN)

/* PPS je Encoder (dsc_calc_pps_info, cfg = NULL): PPS00–35 … */
static const struct { u8 byte; u32 val; } gs101_dsc_pps_lo[] = {
	{  0, 0x11000089 },	/* DSC 1.1, 8 bpc, Zeilenpuffer 9 Bit */
	{  4, 0x30800960 },	/* comp_cfg 0x30, 8 bpp, Höhe 2400 */
	{  8, 0x021C0030 },	/* Breite 540, Slice-Höhe 48 */
	{ 12, 0x021C021C },	/* Slice-Breite 540, Chunk 540 */
	{ 16, 0x020001B4 },	/* Bootloader: initial_dec_delay 436; CAL und Panel 0x0200020E */
	{ 20, 0x002004A6 },	/* Skalierung 0x20, Inkrement 1190 */
	{ 24, 0x0007000C },	/* Dekrement 7, first_line_bpg 12 */
	{ 28, 0x020B021F },	/* nfl_bpg 523, slice_bpg 543 */
	{ 32, 0x180010F0 },	/* initial_offset 0x1800, final_offset 4336 */
};

/* … und PPS76–87 (is_scrv4 = 0); PPS36–75 überleben den Reset (Spec 3.4) */
static const struct { u8 byte; u32 val; } gs101_dsc_pps_hi[] = {
	{ 76, 0x1AB62AF6 },
	{ 80, 0x2B342B74 },
	{ 84, 0x3B746BF4 },
};

/* dsc_reg_config_control() + dsc_reg_set_pps() für Encoder @i */
static void seq_dsc(struct gs101_seq *s, unsigned int i)
{
	u16 b = DSC_OFFSET(i);
	unsigned int k;

	seq_w(s, GS101_RG_SUB, b + DSC_CONTROL_0, GS101_DSC_CONTROL_0);
	seq_w(s, GS101_RG_SUB, b + DSC_CONTROL_1, GS101_DSC_CONTROL_1);
	seq_w(s, GS101_RG_SUB, b + DSC_CONTROL_3, GS101_DSC_CONTROL_3);
	for (k = 0; k < ARRAY_SIZE(gs101_dsc_pps_lo); k++)
		seq_w(s, GS101_RG_SUB, b + DSC_PPS(gs101_dsc_pps_lo[k].byte),
		      gs101_dsc_pps_lo[k].val);
	/* RC-Bereich 0 (min_qp 0, max_qp 4, bpg 2); oberes Halbwort bleibt */
	seq_rmw(s, GS101_RG_SUB, b + DSC_PPS(56), 0xffff, 0x0102);
	for (k = 0; k < ARRAY_SIZE(gs101_dsc_pps_hi); k++)
		seq_w(s, GS101_RG_SUB, b + DSC_PPS(gs101_dsc_pps_hi[k].byte),
		      gs101_dsc_pps_hi[k].val);
}

/*
 * decon_reg_init() für DSI0 im Command-Mode mit DSC, dazu Fenster 5 wie
 * decon_reg_set_window_control() und 8 bpc ohne Dither wie
 * decon_reg_set_bpc_and_dither_path(). DECON_EN bleibt 0: Gestartet wird
 * erst im Commit (gs101_decon_start_seq), nach der Ebene.
 */
int gs101_decon_init_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	u16 w5 = DECON_WIN_OFFSET(GS101_BOOT_WIN);
	unsigned int i;

	seq_rmw(&s, GS101_RG_DECON, DECON_CLOCK_CON, CLOCK_CON_GATING_MASK, 0);
	seq_w(&s, GS101_RG_DECON, DECON_SRAM_EN_OF_PRI_0, GS101_SRAM_PRI_0);
	seq_w(&s, GS101_RG_DECON, DECON_SRAM_EN_OF_SEC_0, GS101_SRAM_SEC_0);
	seq_w(&s, GS101_RG_DECON, DECON_SRAM_EN_OF_PRI_1, GS101_SRAM_PRI_1);
	seq_rmw(&s, GS101_RG_DECON, DECON_GLOBAL_CON,
		GLOBAL_CON_OPERATION_MODE_CMD | GLOBAL_CON_TEN_BPC_MODE,
		GLOBAL_CON_OPERATION_MODE_CMD);
	seq_w(&s, GS101_RG_DECON, DECON_BLD_BG_IMG_SIZE_PRI,
	      GS101_SIZE(GS101_MODE_W, GS101_MODE_H));
	/* decon_reg_set_urgent(): der Bootloader lässt Urgent und DTA aus */
	seq_w(&s, GS101_RG_DECON, DECON_OF_URGENT_EN, 0);
	seq_w(&s, GS101_RG_DECON, DECON_OF_RD_URGENT_0, 0);
	seq_w(&s, GS101_RG_DECON, DECON_OF_RD_URGENT_1, 0);
	seq_w(&s, GS101_RG_DECON, DECON_OF_WR_URGENT_0, 0);
	seq_w(&s, GS101_RG_DECON, DECON_OF_DTA_CONTROL, 0);
	seq_w(&s, GS101_RG_DECON, DECON_OF_DTA_THRESHOLD, 0);
	seq_w(&s, GS101_RG_DECON, DECON_TRIG_CON, GS101_TRIG_CON_IDLE);
	/* decon_reg_configure_lcd(): RGB-Reihenfolge (mit DSC: RGB), Datenpfad, DSC */
	seq_rmw(&s, GS101_RG_DECON, DECON_OF_PIXEL_ORDER, OF_PIXEL_ORDER_SWAP_MASK, 0);
	seq_w(&s, GS101_RG_SUB, DSIMIF_OFFSET(0) + DSIMIF_SEL, 0);	/* DSIM0 */
	seq_w(&s, GS101_RG_DECON, DECON_DATA_PATH_CON_0, GS101_BOOT_DATA_PATH);
	for (i = 0; i < GS101_DSC_COUNT; i++)
		seq_dsc(&s, i);
	/* decon_reg_config_data_path_size(): Ausgabe-FIFO in komprimierter Breite */
	seq_w(&s, GS101_RG_DECON, DECON_OF_SIZE_0, GS101_SIZE(GS101_DSC_COMP_W, GS101_MODE_H));
	seq_w(&s, GS101_RG_DECON, DECON_OF_TH_TYPE, OF_TH_TYPE_1H);
	seq_w(&s, GS101_RG_DECON, DECON_OF_SIZE_1, GS101_DSC_COMP_W);
	seq_w(&s, GS101_RG_DECON, DECON_OF_SIZE_2,
	      GS101_SIZE(GS101_DSC_COMP_W, GS101_DSC_SLICE_H));
	seq_rmw(&s, GS101_RG_DECON, DECON_GLOBAL_CON, GLOBAL_CON_DECON_EN_F, 0);
	seq_w(&s, GS101_RG_DECON, DECON_INT_PEND, GS101_INT_PEND_ALL);
	seq_w(&s, GS101_RG_DECON, DECON_INT_PEND_EXTRA, GS101_INT_EXTRA);
	/* Fenster 5 → Kanal 0 (DPP L0), Vollbild, „Kopieren“; die übrigen aus */
	seq_w(&s, GS101_RG_WIN, w5 + WIN_FUNC_CON_0, GS101_WIN_FUNC_COPY);
	seq_w(&s, GS101_RG_WIN, w5 + WIN_FUNC_CON_1, 0);
	seq_w(&s, GS101_RG_WIN, w5 + WIN_START_POSITION, 0);
	seq_w(&s, GS101_RG_WIN, w5 + WIN_END_POSITION,
	      GS101_SIZE(GS101_MODE_W - 1, GS101_MODE_H - 1));
	seq_w(&s, GS101_RG_WIN, w5 + WIN_COLORMAP_0, 0);
	seq_w(&s, GS101_RG_WIN, w5 + WIN_COLORMAP_1, 0);
	seq_w(&s, GS101_RG_WIN, w5 + WIN_START_TIME_CON, 0);
	for (i = 0; i < GS101_WINDOWS; i++)
		seq_w(&s, GS101_RG_WINCON, DECON_WIN_OFFSET(i) + WINCON_CON_WIN,
		      i == GS101_BOOT_WIN ? WIN_EN : 0);
	return seq_end(&s);
}

/* decon_reg_set_interrupts(…, 1) ohne DQE: anhängige löschen, IRQs an */
int gs101_decon_irq_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };

	seq_w(&s, GS101_RG_DECON, DECON_INT_PEND, GS101_INT_PEND_ALL);
	seq_w(&s, GS101_RG_DECON, DECON_INT_PEND_EXTRA, GS101_INT_EXTRA);
	seq_w(&s, GS101_RG_DECON, DECON_INT_EN, GS101_DECON_INT_EN);
	seq_w(&s, GS101_RG_DECON, DECON_INT_EN_EXTRA, GS101_INT_EXTRA);
	return seq_end(&s);
}

/*
 * decon_reg_start() ohne das Entmaskieren (macht gs101_decon.c unter der
 * Sperre): DECON_EN|EN_F, Shadow-Update für DECON, DSC und Fenster 5,
 * dann wartet er auf RUN_STATUS – ohne TE sofort. Im laufenden Betrieb
 * ohne Wirkung.
 */
int gs101_decon_start_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	u32 en = GLOBAL_CON_DECON_EN | GLOBAL_CON_DECON_EN_F;

	seq_rmw(&s, GS101_RG_DECON, DECON_GLOBAL_CON, en, en);
	seq_w(&s, GS101_RG_DECON, DECON_SHD_REG_UP_REQ, gs101_shd_up_req());
	seq_poll(&s, GS101_RG_DECON, DECON_GLOBAL_CON, GLOBAL_CON_RUN_STATUS,
		 GLOBAL_CON_RUN_STATUS);
	return seq_end(&s);
}

/*
 * decon_reg_stop_perframe_dsi() bzw. mit @instant decon_reg_stop_inst_dsi().
 * Davor wie _decon_reinit_locked() alle Fenster aus und wie
 * decon_reg_set_interrupts(…, 0) die IRQs aus.
 */
int gs101_decon_stop_seq(bool instant, struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	unsigned int i;

	if (!instant) {
		seq_rmw(&s, GS101_RG_DECON, DECON_INT_EN, INT_EN_EXTRA | INT_EN_MASTER, 0);
		for (i = 0; i < GS101_WINDOWS; i++)
			seq_rmw(&s, GS101_RG_WINCON, DECON_WIN_OFFSET(i) + WINCON_CON_WIN,
				WIN_EN, 0);
	}
	seq_rmw(&s, GS101_RG_DECON, DECON_TRIG_CON,
		TRIG_CON_HW_TRIG_EN | TRIG_CON_HW_TRIG_MASK_DECON,
		TRIG_CON_HW_TRIG_MASK_DECON);
	seq_rmw(&s, GS101_RG_DECON, DECON_GLOBAL_CON,
		instant ? GLOBAL_CON_DECON_EN | GLOBAL_CON_DECON_EN_F :
			  GLOBAL_CON_DECON_EN_F, 0);
	seq_w(&s, GS101_RG_DECON, DECON_SHD_REG_UP_REQ,
	      SHD_REG_UP_REQ_GLOBAL | SHD_REG_UP_REQ_CMP);
	seq_poll_frame(&s, GS101_RG_DECON, DECON_GLOBAL_CON, GLOBAL_CON_RUN_STATUS, 0);
	return seq_end(&s);
}

/*
 * decon_reg_reset() und – anders als Android – beide DSC-Encoder. Die CAL
 * setzt DSC_SW_RESET nie (dsc_reg_swreset schreibt 0); gemessen wirkt das
 * Bit sofort und löscht sich selbst.
 */
int gs101_decon_reset_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	unsigned int i;

	seq_rmw(&s, GS101_RG_DECON, DECON_GLOBAL_CON, GLOBAL_CON_SRESET, GLOBAL_CON_SRESET);
	seq_poll(&s, GS101_RG_DECON, DECON_GLOBAL_CON, GLOBAL_CON_SRESET, 0);
	for (i = 0; i < GS101_DSC_COUNT; i++) {
		seq_rmw(&s, GS101_RG_SUB, DSC_OFFSET(i) + DSC_CONTROL_1,
			DSC_SW_RESET, DSC_SW_RESET);
		seq_poll(&s, GS101_RG_SUB, DSC_OFFSET(i) + DSC_CONTROL_1, DSC_SW_RESET, 0);
	}
	seq_w(&s, GS101_RG_DECON, DECON_INT_PEND, GS101_INT_PEND_ALL);
	seq_w(&s, GS101_RG_DECON, DECON_INT_PEND_EXTRA, GS101_INT_EXTRA);
	return seq_end(&s);
}

/*
 * dpp_reg_init() für IDMA + DPP. Die IRQs bleiben aus wie beim Bootloader
 * (Masken 0, IRQ_ENABLE 0): Der Treiber fordert die DMA-/DPP-IRQ nicht an.
 * RECOVERY/DEADLOCK setzt die CAL je Commit aus dem Laufzeit-Takt; hier
 * fest wie im Dump.
 */
int gs101_dpp_init_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };

	seq_w(&s, GS101_RG_DMA, RDMA_IRQ, 0);
	seq_w(&s, GS101_RG_DMA, RDMA_QOS_LUT_LOW, GS101_RDMA_QOS_LUT);
	seq_w(&s, GS101_RG_DMA, RDMA_QOS_LUT_HIGH, GS101_RDMA_QOS_LUT);
	seq_w(&s, GS101_RG_DMA, RDMA_DYNAMIC_GATING_EN, 0);
	seq_w(&s, GS101_RG_DMA, RDMA_IN_CTRL_0, GS101_RDMA_IN_CTRL_0);
	seq_rmw(&s, GS101_RG_DMA, RDMA_ENABLE, IDMA_ASSIGNED_MO_MASK, GS101_RDMA_MO);
	seq_w(&s, GS101_RG_DMA, RDMA_RECOVERY_CTRL, GS101_RDMA_RECOVERY);
	seq_w(&s, GS101_RG_DMA, RDMA_DEADLOCK_CTRL, GS101_RDMA_DEADLOCK);
	seq_w(&s, GS101_RG_DPP, DPP_COM_IRQ_MASK, 0);
	seq_w(&s, GS101_RG_DPP, DPP_COM_IRQ_CON, 0);
	seq_w(&s, GS101_RG_DPP, DPP_COM_LC_CON, DPP_LC_EN);
	return seq_end(&s);
}

/* dpp_reg_configure_params() für ein RGB-Vollbild ohne Skalierung */
int gs101_dpp_commit_seq(const struct gs101_dpp_frame *f, struct gs101_seq_op *ops,
			 size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	u32 img = gs101_rdma_size(f->src_w, f->src_h);

	if (f->dma_fmt > 0x3f)
		return -EINVAL;
	seq_w(&s, GS101_RG_DMA, RDMA_SRC_OFFSET, 0);
	/* kein Stride-Register: Pufferbreite samt Polsterung (Spec 5a) */
	seq_w(&s, GS101_RG_DMA, RDMA_SRC_SIZE, gs101_rdma_size(f->width, f->height));
	seq_w(&s, GS101_RG_DMA, RDMA_IMG_SIZE, img);
	seq_w(&s, GS101_RG_DPP, DPP_COM_IMG_SIZE, img);
	seq_rmw(&s, GS101_RG_DMA, RDMA_IN_CTRL_0, GS101_IN_CTRL_COMMIT,
		IDMA_IMG_FORMAT(f->dma_fmt));
	seq_w(&s, GS101_RG_DMA, RDMA_BASEADDR_Y8, f->addr);
	seq_w(&s, GS101_RG_DMA, RDMA_BASEADDR_C8, 0);
	/* 8 bpc, Format ARGB8888-Klasse; Alpha je Pixel nur mit Alphakanal */
	seq_w(&s, GS101_RG_DPP, DPP_COM_IO_CON, f->alpha ? DPP_ALPHA_SEL_PIXEL : 0);
	return seq_end(&s);
}

/*
 * dpp_reg_deinit(…, reset = true) für IDMA + DPP (Android ruft es nur mit
 * false): IRQ-Status löschen, alles maskieren, dann beide Resets. Beide
 * löschen sich selbst (gemessen).
 */
int gs101_dpp_stop_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };

	seq_rmw(&s, GS101_RG_DMA, RDMA_IRQ, IDMA_ALL_IRQ_CLEAR, IDMA_ALL_IRQ_CLEAR);
	seq_rmw(&s, GS101_RG_DMA, RDMA_IRQ, IDMA_ALL_IRQ_MASK, IDMA_ALL_IRQ_MASK);
	seq_rmw(&s, GS101_RG_DPP, DPP_COM_IRQ_STATUS, DPP_ALL_IRQ, DPP_ALL_IRQ);
	seq_rmw(&s, GS101_RG_DPP, DPP_COM_IRQ_MASK, DPP_ALL_IRQ, DPP_ALL_IRQ);
	seq_rmw(&s, GS101_RG_DMA, RDMA_ENABLE, IDMA_SRESET, IDMA_SRESET);
	seq_rmw(&s, GS101_RG_DPP, DPP_COM_SWRST_CON, DPP_SRESET, DPP_SRESET);
	seq_poll(&s, GS101_RG_DMA, RDMA_ENABLE, IDMA_SRESET, 0);
	seq_poll(&s, GS101_RG_DPP, DPP_COM_SWRST_CON, DPP_SRESET, 0);
	return seq_end(&s);
}

/*
 * Phase 5d.2: was ein Aus der Domäne DISP verliert, zurückschreiben – in
 * der Reihenfolge von Androids disp_save (flexpmu_cal_local_gs101.h), mit
 * den Bootloader-Werten (Vorab-Lesetest 1). Ganz schreiben, auch die
 * Register, die das Aus behielt (QCH, SYSREG): so hängt nichts an
 * Reset-Werten. Läuft vor dem An der Domäne DPU (genpd PRE_ON).
 */
#define GS101_CMU_DISP_DIV_BUSP		0x00000001	/* Bus/2 */
#define GS101_CMU_DISP_BUS_USER		0x00000010	/* Bus-Takt statt OSCCLK */
#define GS101_CMU_DISP_QCH		0x003F0002	/* EXPIRE_VAL 0x3F, CLOCK_REQ */
#define GS101_CMU_DISP_OPTION		0xF1000000	/* Auto-Gating + Energieverwaltung */

int gs101_disp_restore_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	int i;

	seq_w(&s, GS101_RG_CMUDISP, CMU_DISP_DIV_BUSP, GS101_CMU_DISP_DIV_BUSP);
	seq_w(&s, GS101_RG_CMUDISP, CMU_DISP_PLL_CON0_BUS_USER, GS101_CMU_DISP_BUS_USER);
	for (i = CMU_DISP_QCH_COUNT - 1; i >= 0; i--)
		seq_w(&s, GS101_RG_CMUDISP, CMU_DISP_QCH_CON(i), GS101_CMU_DISP_QCH);
	seq_w(&s, GS101_RG_CMUDISP, CMU_DISP_CONTROLLER_OPTION, GS101_CMU_DISP_OPTION);
	seq_w(&s, GS101_RG_SYSREGDISP, SYSREG_DISP_DRCG_EN, 0);
	seq_w(&s, GS101_RG_SYSREGDISP, SYSREG_DISP_MEMCLK, 1);
	return seq_end(&s);
}

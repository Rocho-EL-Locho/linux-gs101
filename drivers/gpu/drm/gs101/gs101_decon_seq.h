/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * DECON0 (main, window 5, DSC0/1, DSIMIF0) and DPU_DMA/DPP L0 as data
 * (phase 5c), after Android cal_9845/decon_reg.c (decon_reg_init,
 * decon_reg_set_interrupts, decon_reg_start, decon_reg_stop,
 * decon_reg_set_window_control) and cal_9845/dpp_reg.c (dpp_reg_init,
 * dpp_reg_configure_params, dpp_reg_deinit). Pure, no hardware access:
 * gs101_decon.c and gs101_dpp.c run the sequences with gs101_seq_run(),
 * KUnit (gs101_decon_seq_test.c) replays them against a register model
 * with the measured reset values and compares with the bootloader dump.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_DECON_SEQ_H__
#define __GS101_DECON_SEQ_H__

#include <linux/types.h>

#include "gs101_seq.h"

/* Commit-Werte der Ebene L0 (dpp_reg_configure_params) */
struct gs101_dpp_frame {
	u32 addr;		/* RDMA_BASEADDR_Y8; ganzer Puffer unter 4 GiB */
	u32 width;		/* Pufferbreite samt Polsterung: pitch / 4 */
	u32 height;		/* buffer height */
	u32 src_w;		/* sichtbarer Bereich (= Modus) */
	u32 src_h;
	u32 dma_fmt;		/* IDMA-Formatcode (gs101_dpp_format) */
	bool alpha;		/* Alpha je Pixel (ARGB8888) */
};

#define GS101_DPP_COMMIT_OPS	16

int gs101_decon_init_seq(struct gs101_seq_op *ops, size_t max);
/* gs101_drm.decon_fifo */
#define GS101_FIFO_SRAM		BIT(0)
#define GS101_FIFO_URGENT	BIT(1)
#define GS101_FIFO_DTA		BIT(2)
#define GS101_DECON_FIFO_OPS	7
int gs101_decon_fifo_seq(unsigned int set, struct gs101_seq_op *ops, size_t max);
int gs101_decon_irq_seq(struct gs101_seq_op *ops, size_t max);
int gs101_decon_start_seq(struct gs101_seq_op *ops, size_t max);
int gs101_decon_stop_seq(bool instant, struct gs101_seq_op *ops, size_t max);
int gs101_decon_reset_seq(struct gs101_seq_op *ops, size_t max);
int gs101_dpp_init_seq(struct gs101_seq_op *ops, size_t max);
int gs101_dpp_commit_seq(const struct gs101_dpp_frame *f, struct gs101_seq_op *ops,
			 size_t max);
int gs101_dpp_stop_seq(struct gs101_seq_op *ops, size_t max);
/* Phase 5d.2: CMU_DISP + SYSREG_DISP after power-on of domain DISP (Android disp_save) */
int gs101_disp_restore_seq(struct gs101_seq_op *ops, size_t max);

#endif

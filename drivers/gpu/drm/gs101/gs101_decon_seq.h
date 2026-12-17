/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * DECON0 (main, Fenster 5, DSC0/1, DSIMIF0) und DPU_DMA/DPP L0 als Daten
 * (Phase 5c), nach Android cal_9845/decon_reg.c (decon_reg_init,
 * decon_reg_set_interrupts, decon_reg_start, decon_reg_stop,
 * decon_reg_set_window_control) und cal_9845/dpp_reg.c (dpp_reg_init,
 * dpp_reg_configure_params, dpp_reg_deinit). Rein, ohne Hardwarezugriff:
 * gs101_decon.c und gs101_dpp.c führen die Abläufe mit gs101_seq_run()
 * aus, KUnit (gs101_decon_seq_test.c) spielt sie gegen ein Registermodell
 * mit den gemessenen Reset-Werten ab und vergleicht mit dem Bootloader-Dump.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __GS101_DECON_SEQ_H__
#define __GS101_DECON_SEQ_H__

#include <linux/types.h>

#include "gs101_seq.h"

/* Commit-Werte der Ebene L0 (dpp_reg_configure_params) */
struct gs101_dpp_frame {
	u32 addr;		/* RDMA_BASEADDR_Y8; ganzer Puffer unter 4 GiB */
	u32 width;		/* Pufferbreite samt Polsterung: pitch / 4 */
	u32 height;		/* Pufferhöhe */
	u32 src_w;		/* sichtbarer Bereich (= Modus) */
	u32 src_h;
	u32 dma_fmt;		/* IDMA-Formatcode (gs101_dpp_format) */
	bool alpha;		/* Alpha je Pixel (ARGB8888) */
};

#define GS101_DPP_COMMIT_OPS	16

int gs101_decon_init_seq(struct gs101_seq_op *ops, size_t max);
int gs101_decon_irq_seq(struct gs101_seq_op *ops, size_t max);
int gs101_decon_start_seq(struct gs101_seq_op *ops, size_t max);
int gs101_decon_stop_seq(bool instant, struct gs101_seq_op *ops, size_t max);
int gs101_decon_reset_seq(struct gs101_seq_op *ops, size_t max);
int gs101_dpp_init_seq(struct gs101_seq_op *ops, size_t max);
int gs101_dpp_commit_seq(const struct gs101_dpp_frame *f, struct gs101_seq_op *ops,
			 size_t max);
int gs101_dpp_stop_seq(struct gs101_seq_op *ops, size_t max);
/* Phase 5d.2: CMU_DISP + SYSREG_DISP nach dem An der Domäne DISP (Android disp_save) */
int gs101_disp_restore_seq(struct gs101_seq_op *ops, size_t max);

#endif

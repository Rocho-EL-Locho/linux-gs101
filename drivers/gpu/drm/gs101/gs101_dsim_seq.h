/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Init- und Stoppablauf von DSIM0 + D-PHY als Daten (Phase 5b), nach
 * Android cal_9845/dsim_reg.c (dsim_reg_init, dsim_reg_start,
 * dsim_reg_stop). Rein, ohne Hardwarezugriff: gs101_dsim.c führt die
 * Schritte aus, KUnit (gs101_dsim_seq_test.c) spielt sie gegen ein
 * Registermodell ab und vergleicht mit dem Bootloader-Dump.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __GS101_DSIM_SEQ_H__
#define __GS101_DSIM_SEQ_H__

#include <linux/types.h>

#include "gs101_seq.h"

/* Link des S6E3FC3: 1080×2400 bei 60 Hz, 4 Lanes, DSC 2 × 540 Pixel */
#define GS101_DSI_HS_MBPS	1120
#define GS101_DSI_ESC_MHZ	20	/* angefordert; wirksam 17,5 MHz (Teiler 4) */

struct gs101_dphy_timing {
	u8 clk_prepare;
	u8 clk_zero;
	u8 clk_post;
	u8 clk_trail;
	u8 hs_prepare;
	u8 hs_zero;
	u8 hs_trail;
	u8 lpx;
	u8 hs_exit;
};

u32 gs101_dsim_esc_div(u32 hs_mbps, u32 esc_mhz);
int gs101_dphy_b_dphyctl(u32 esc_mhz);
int gs101_dphy_timing(u32 hs_mbps, struct gs101_dphy_timing *t);
int gs101_dsim_init_seq(bool sysreg, struct gs101_seq_op *ops, size_t max);
int gs101_dsim_stop_seq(bool sysreg, struct gs101_seq_op *ops, size_t max);
/* Hibernation (Phase 5, Plan docs/phase5/2026-11-25-decon-hibernation-plan.md, Schritt 1) */
int gs101_dsim_ulps_enter_seq(struct gs101_seq_op *ops, size_t max);
int gs101_dsim_ulps_exit_seq(bool sysreg, struct gs101_seq_op *ops, size_t max);
int gs101_dsim_ulps_retry_seq(struct gs101_seq_op *ops, size_t max);

#endif

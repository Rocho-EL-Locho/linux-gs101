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

/* Link des S6E3FC3: 1080×2400 bei 60 und 90 Hz, 4 Lanes, DSC 2 × 540 Pixel */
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

/*
 * Bildrate (5e.1, Plan docs/phase5/2026-12-14-5e1-90hz-portierungsplan.md):
 * Von ihr hängen im Command-Mode genau UNDERRUN_CTRL und CMD_TE_CTRL0/1 ab
 * (Androids dsim_reg_set_vrr_config). Android kennt am S6E3FC3 nur 60 und
 * 90 Hz.
 */
#define GS101_HZ_60		60
#define GS101_HZ_90		90
#define GS101_RATES		2	/* Folgen je Bildrate: Index gs101_dsim_rate_idx() */

struct gs101_dsim_rate {
	u32 underrun;		/* DSIM_UNDERRUN_CTRL */
	u32 te_ctrl0;		/* DSIM_CMD_TE_CTRL0 */
	u32 te_ctrl1;		/* DSIM_CMD_TE_CTRL1 */
};

int gs101_dsim_rate_idx(u32 fps);
u32 gs101_dsim_te_ctrl1(u32 hs_mbps, u32 fps);
u32 gs101_dsim_underrun(u32 hs_mbps, u32 fps);
int gs101_dsim_rate_regs(u32 fps, struct gs101_dsim_rate *r);
int gs101_dsim_init_seq(bool sysreg, u32 fps, struct gs101_seq_op *ops, size_t max);
int gs101_dsim_stop_seq(bool sysreg, struct gs101_seq_op *ops, size_t max);
/* Hibernation (Phase 5, Plan docs/phase5/2026-11-25-decon-hibernation-plan.md, Schritt 1) */
int gs101_dsim_ulps_enter_seq(struct gs101_seq_op *ops, size_t max);
int gs101_dsim_ulps_exit_seq(bool sysreg, u32 fps, struct gs101_seq_op *ops, size_t max);

#endif

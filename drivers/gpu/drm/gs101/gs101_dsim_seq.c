// SPDX-License-Identifier: GPL-2.0-only
/*
 * Init- und Stoppablauf von DSIM0 + D-PHY als Daten (gs101_dsim_seq.h).
 * Reihenfolge und Werte nach Android cal_9845/dsim_reg.c: dsim_reg_init()
 * → dsim_reg_set_clocks() → dsim_reg_set_lanes_dphy() →
 * dsim_reg_set_config() → dsim_reg_start() bzw. dsim_reg_stop(). Wo der
 * Bootloader von der CAL-Formel abweicht, gilt sein Wert (Spec 5b,
 * Abschnitt 3; Dump docs/phase5/2026-10-13-regdump-2.txt).
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/time64.h>

#include "gs101_dsim_seq.h"
#include "gs101_regs.h"

/* PMSK aus dem Android-DT (gs101-display-timing.dtsi, Modus 1080x2400) */
#define GS101_PLL_P		2
#define GS101_PLL_M		0xB6
#define GS101_PLL_S		2
#define GS101_PLL_K		0x4AAB
#define GS101_PLL_LOCK_CNT	(500 * GS101_PLL_P)	/* PLL_LOCK_CNT_MUL × P */
#define GS101_WCLK_BUF_SFT	3
#define GS101_T_PHY_READY	0x1450

/* Link: 2400 Zeilen, DSC 2 Slices à 540 Pixel bei 8 bpp → 2 × 180 */
#define GS101_LINK_LINES	2400
#define GS101_LINK_WIDTH	360
#define GS101_SLICE_W		540
#define GS101_DSIM_LANES	4
#define GS101_DSIM_PIXFMT_RGB24	0x3E

/*
 * Bootloader-Werte, wo die CAL-Formel abweicht (Spec 5b, Abschnitt 3).
 * UNDERRUN und TE_CTRL1 gelten für 60 Hz; für 90 Hz gibt es keinen
 * Bootloader-Wert, dort rechnet gs101_dsim_rate_regs() nach der CAL.
 */
#define GS101_DSIM_UNDERRUN	0x00001DA7	/* CAL dsim_calc_underrun(): 0x1E79 */
#define GS101_DSIM_TE_CTRL0	0x00000040	/* CAL: 1080 × 2 / 100 = 0x15 */
#define GS101_DSIM_TE_CTRL1	0x2B343138	/* CAL dsim_reg_get_cmd_timer(): 0x2B4B3221 */
/* Androids Panel-Treiber: s6e3fc3_underrun_param (te_idle_us 700, te_var 1) */
#define GS101_TE_IDLE_US	700
#define GS101_TE_VAR		1
#define GS101_TE_MARGIN		5	/* CAL TE_MARGIN, Prozent */
#define GS101_LINK_BPP		24
#define GS101_DSIM_INTMSK	0xFFFFE447	/* CAL entmaskt IRQs; der Treiber pollt */
#define GS101_DSIM_SLICE23	0x00180018	/* CAL schreibt es bei 2 Slices nicht */
/* 0x04887CFF: CAL-Felder plus Bit 26/23 (Video-Mode-Bits, im Command-Mode ohne Wirkung) */
#define GS101_DSIM_CONFIG	(DSIM_CFG_BURST_MODE | DSIM_CFG_HSE_DISABLE |		\
				 DSIM_CFG_CPRS_EN |					\
				 FIELD_PREP(DSIM_CFG_PIXEL_FORMAT, GS101_DSIM_PIXFMT_RGB24) | \
				 DSIM_CFG_EOTP_EN |					\
				 FIELD_PREP(DSIM_CFG_NUM_OF_DATA_LANE, GS101_DSIM_LANES - 1) | \
				 DSIM_CFG_LANES_EN)

/* Tabellen aus cal_9845/dsim_reg.c */
static const u32 gs101_bias_con[] = { 0x10, 0x110, 0x3223, 0, 0 };
static const u32 gs101_pll_con[] = { 0, 0, 0, 0, 0, 0x500, 0x8E, 0x1450, 0xA28 };
static const u32 gs101_mc_ana_con[] = { 0x7033, 0 };
static const u32 gs101_md_ana_con[] = { 0x7033, 0, 0, 0 };
/* b_dphyctl[]: ULPS-Ausstiegszeit je Escape-Takt 7–20 MHz */
static const u16 gs101_b_dphyctl[] = {
	0x0af, 0x0c8, 0x0e1, 0x0fa, 0x113, 0x12c, 0x145,
	0x15e, 0x177, 0x190, 0x1a9, 0x1c2, 0x1db, 0x1f4,
};
/* dphy_timing[], Zeile 1120 Mbit/s; weitere Takte erst bei Bedarf (5e) */
static const struct gs101_dphy_timing gs101_timing_1120 = {
	.clk_prepare = 44, .clk_zero = 18, .clk_post = 4, .clk_trail = 64,
	.hs_prepare = 44, .hs_zero = 7, .hs_trail = 57, .lpx = 33, .hs_exit = 6,
};

int gs101_dsim_rate_idx(u32 fps)
{
	switch (fps) {
	case GS101_HZ_60:
		return 0;
	case GS101_HZ_90:
		return 1;
	default:
		return -EINVAL;
	}
}

/*
 * CAL dsim_reg_get_cmd_timer() + dsim_reg_set_cmd_te_ctrl1(): TE-Schutz
 * (Bits 31:16) = 95 %, TE-Timeout (Bits 15:0) = 110 % der Bildperiode, in
 * Einheiten von 100 Worttakten (Worttakt = HS-Takt / 16). Der TE-Schutz
 * verdeckt TE-Flanken: Mit den 60-Hz-Werten (15,8 ms) an einem Panel in
 * 90 Hz (TE alle 11,1 ms) löst nur jedes zweite TE aus.
 */
u32 gs101_dsim_te_ctrl1(u32 hs_mbps, u32 fps)
{
	u32 protect, tout;

	if (!fps)
		return 0;
	protect = hs_mbps * (100 - GS101_TE_MARGIN) * 100 / fps / 16;
	tout = hs_mbps * (100 + GS101_TE_MARGIN * 2) * 100 / fps / 16;
	return (protect & 0xffff) << 16 | (tout & 0xffff);
}

/*
 * Android dsim_calc_underrun() (exynos_drm_dsim.c): längste LP-Zeit
 * zwischen zwei Bildern = längste Bildzeit (Periode mit te_var Prozent
 * Toleranz, minus te_idle_us) minus kürzeste Übertragungszeit eines Bildes,
 * in Einheiten von 100 Worttakten, aufgerundet. 0, wenn die Übertragung
 * nicht in die Periode passt (Android: Fehler, Wert bleibt).
 */
u32 gs101_dsim_underrun(u32 hs_mbps, u32 fps)
{
	u64 wclk = (u64)hs_mbps * 1000000 / 16;
	u64 max_frame, frame_data, header, min_transfer;

	if (!fps || !wclk)
		return 0;
	max_frame = div_u64((u64)NSEC_PER_SEC * 100, fps * (100 + GS101_TE_VAR));
	if (max_frame < (u64)NSEC_PER_USEC * GS101_TE_IDLE_US)
		return 0;
	max_frame -= (u64)NSEC_PER_USEC * GS101_TE_IDLE_US;
	frame_data = (u64)GS101_LINK_LINES * GS101_LINK_WIDTH * GS101_LINK_BPP / 8;
	header = (u64)GS101_LINK_LINES * 7;
	min_transfer = div64_u64((frame_data + header) * NSEC_PER_SEC,
				 2 * GS101_DSIM_LANES * wclk);
	if (max_frame < min_transfer)
		return 0;
	return DIV_ROUND_UP_ULL(div_u64((max_frame - min_transfer) * wclk, NSEC_PER_SEC),
				100);
}

/*
 * Registerwerte je Bildrate. 60 Hz: die Bootloader-Werte wie seit 5b
 * (bestehende Abweichung von der CAL, Spec 5b Abschnitt 3); 90 Hz: CAL.
 * TE_CTRL0 (stablevfp) hängt nicht von der Bildrate ab.
 */
int gs101_dsim_rate_regs(u32 fps, struct gs101_dsim_rate *r)
{
	r->te_ctrl0 = GS101_DSIM_TE_CTRL0;
	switch (fps) {
	case GS101_HZ_60:
		r->underrun = GS101_DSIM_UNDERRUN;
		r->te_ctrl1 = GS101_DSIM_TE_CTRL1;
		return 0;
	case GS101_HZ_90:
		r->underrun = gs101_dsim_underrun(GS101_DSI_HS_MBPS, fps);
		r->te_ctrl1 = gs101_dsim_te_ctrl1(GS101_DSI_HS_MBPS, fps);
		return r->underrun ? 0 : -EINVAL;
	default:
		return -EINVAL;
	}
}

/* Escape-Teiler wie dsim_reg_set_clocks(): einmal aufrunden, wenn zu schnell */
u32 gs101_dsim_esc_div(u32 hs_mbps, u32 esc_mhz)
{
	u32 word = hs_mbps / 16, div;

	if (!esc_mhz)
		return 0;
	div = max(word / esc_mhz, 1U);
	if (word / div > esc_mhz)
		div++;
	return div;
}

int gs101_dphy_b_dphyctl(u32 esc_mhz)
{
	if (esc_mhz < 7 || esc_mhz > 20)
		return -EINVAL;
	return gs101_b_dphyctl[esc_mhz - 7];
}

int gs101_dphy_timing(u32 hs_mbps, struct gs101_dphy_timing *t)
{
	if (hs_mbps != 1120)
		return -EINVAL;
	*t = gs101_timing_1120;
	return 0;
}

/* dsim_reg_set_dphy_timing_values(): HS < 1500 Mbit/s → HSTX_CLK_SEL, kein Skew-Abgleich */
static void seq_dphy_timing(struct gs101_seq *s, const struct gs101_dphy_timing *t,
			    u32 b_dphyctl)
{
	u32 con0 = TIME_CON0_HSTX_CLK_SEL | TIME_CON0_TLPX(t->lpx);
	unsigned int l;

	seq_w(s, GS101_RG_DPHY, DPHY_MC_TIME_CON(4), b_dphyctl);
	seq_w(s, GS101_RG_DPHY, DPHY_MC_TIME_CON(0), con0);
	seq_w(s, GS101_RG_DPHY, DPHY_MC_DESKEW_CON0, 0);
	seq_w(s, GS101_RG_DPHY, DPHY_MC_TIME_CON(1),
	      TIME_CON1_ZERO(t->clk_zero) | t->clk_prepare);
	seq_w(s, GS101_RG_DPHY, DPHY_MC_TIME_CON(2),
	      TIME_CON2_THS_EXIT(t->hs_exit) | t->clk_trail);
	seq_w(s, GS101_RG_DPHY, DPHY_MC_TIME_CON(3), t->clk_post);
	for (l = 0; l < DPHY_LANES; l++) {
		seq_w(s, GS101_RG_DPHY, DPHY_MD_TIME_CON(l, 4), b_dphyctl);
		seq_w(s, GS101_RG_DPHY, DPHY_MD_TIME_CON(l, 0), con0);
		seq_w(s, GS101_RG_DPHY, DPHY_MD_TIME_CON(l, 1),
		      TIME_CON1_ZERO(t->hs_zero) | t->hs_prepare);
		seq_w(s, GS101_RG_DPHY, DPHY_MD_TIME_CON(l, 2),
		      TIME_CON2_THS_EXIT(t->hs_exit) | t->hs_trail);
		seq_w(s, GS101_RG_DPHY, DPHY_MD_TIME_CON(l, 3), TIME_CON3_TTA_GET(3));
	}
}

/* dsim_reg_set_clocks(…, 1): Bias, PLL, Escape-Takt, Timings, Lanes analog, PMS, PLL an */
static void seq_clocks(struct gs101_seq *s, u32 esc_div,
		       const struct gs101_dphy_timing *t, u32 b_dphyctl)
{
	unsigned int i, l;

	for (i = 0; i < ARRAY_SIZE(gs101_bias_con); i++)
		seq_w(s, GS101_RG_BIAS, DPHY_BIAS_CON(i), gs101_bias_con[i]);
	for (i = 0; i < ARRAY_SIZE(gs101_pll_con); i++)
		seq_w(s, GS101_RG_DPHY, DPHY_PLL_CON(i), gs101_pll_con[i]);
	seq_rmw(s, GS101_RG_DSIM, DSIM_CLK_CTRL,
		CLK_CTRL_ESCCLK_EN | CLK_CTRL_ESC_PRESCALER,
		CLK_CTRL_ESCCLK_EN | FIELD_PREP(CLK_CTRL_ESC_PRESCALER, esc_div));
	seq_dphy_timing(s, t, b_dphyctl);
	seq_w(s, GS101_RG_DPHY, DPHY_MC_GNR_CON0, 0);
	seq_w(s, GS101_RG_DPHY, DPHY_MC_GNR_CON1, GS101_T_PHY_READY);
	for (i = 0; i < ARRAY_SIZE(gs101_mc_ana_con); i++)
		seq_w(s, GS101_RG_DPHY, DPHY_MC_ANA_CON(i), gs101_mc_ana_con[i]);
	for (l = 0; l < DPHY_LANES; l++) {
		seq_w(s, GS101_RG_DPHY, DPHY_MD_GNR_CON0(l), 0);
		seq_w(s, GS101_RG_DPHY, DPHY_MD_GNR_CON1(l), GS101_T_PHY_READY);
	}
	for (l = 0; l < DPHY_LANES; l++)
		for (i = 0; i < ARRAY_SIZE(gs101_md_ana_con); i++)
			seq_w(s, GS101_RG_DPHY, DPHY_MD_ANA_CON(l, i), gs101_md_ana_con[i]);
	/* dsim_reg_set_pll_freq(), WCLK-Puffer, Lock-Zeit */
	seq_w(s, GS101_RG_DPHY, DPHY_PLL_CON(1), GS101_PLL_K);
	seq_rmw(s, GS101_RG_DPHY, DPHY_PLL_CON(0), PLL_CON0_PMS_P | PLL_CON0_PMS_S,
		FIELD_PREP(PLL_CON0_PMS_P, GS101_PLL_P) |
		FIELD_PREP(PLL_CON0_PMS_S, GS101_PLL_S));
	seq_rmw(s, GS101_RG_DPHY, DPHY_PLL_CON(2), PLL_CON2_PMS_M, GS101_PLL_M);
	seq_rmw(s, GS101_RG_DPHY, DPHY_PLL_CON(6), PLL_CON6_WCLK_BUF_SFT,
		FIELD_PREP(PLL_CON6_WCLK_BUF_SFT, GS101_WCLK_BUF_SFT));
	seq_w(s, GS101_RG_DPHY, DPHY_PLL_CON(7), GS101_PLL_LOCK_CNT);
	/* dsim_reg_enable_pll() */
	seq_w(s, GS101_RG_DSIM, DSIM_INTSRC, INTSRC_PLL_STABLE);
	seq_rmw(s, GS101_RG_DPHY, DPHY_PLL_CON(0), PLL_CON0_PLL_EN, PLL_CON0_PLL_EN);
	seq_poll(s, GS101_RG_DPHY, DPHY_PLL_STAT0, PLL_STAT0_LOCK, PLL_STAT0_LOCK);
}

/*
 * dsim_reg_set_lanes_dphy(): Takt- und Datenlanes an bzw. aus und auf
 * „bereit“ warten. Die CAL schreibt ~0; nur Bit 0 schaltet, Bit 1 meldet
 * die PHY (Dump: 0x3).
 */
static void seq_lanes(struct gs101_seq *s, bool on)
{
	u32 en = on ? GNR_CON0_PHY_ENABLE : 0;
	u32 ready = on ? GNR_CON0_PHY_READY : 0;
	unsigned int l;

	seq_w(s, GS101_RG_DPHY, DPHY_MC_GNR_CON0, en);
	for (l = 0; l < DPHY_LANES; l++)
		seq_w(s, GS101_RG_DPHY, DPHY_MD_GNR_CON0(l), en);
	seq_poll(s, GS101_RG_DPHY, DPHY_MC_GNR_CON0, GNR_CON0_PHY_READY, ready);
	for (l = 0; l < DPHY_LANES; l++)
		seq_poll(s, GS101_RG_DPHY, DPHY_MD_GNR_CON0(l), GNR_CON0_PHY_READY, ready);
}

/* dsim_reg_set_config() für Command-Mode mit DSC; @r: Werte der Bildrate */
static void seq_config(struct gs101_seq *s, const struct gs101_dsim_rate *r)
{
	seq_rmw(s, GS101_RG_DSIM, DSIM_SFR_CTRL, SFR_CTRL_SHADOW_REG_READ_EN,
		SFR_CTRL_SHADOW_REG_READ_EN);
	seq_rmw(s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_NONCONT_CLOCK_LANE,
		CLK_CTRL_NONCONT_CLOCK_LANE);
	seq_rmw(s, GS101_RG_DSIM, DSIM_DESKEW_CTRL, DESKEW_CTRL_HW_EN, 0);
	seq_w(s, GS101_RG_DSIM, DSIM_TIMEOUT, 0x00ffffff);	/* BTA 0xFF, LP-RX 0xFFFF */
	seq_rmw(s, GS101_RG_DSIM, DSIM_ESCMODE, ESCMODE_CMD_LPDT, 0);
	seq_rmw(s, GS101_RG_DSIM, DSIM_ESCMODE, ESCMODE_STOP_STATE_CNT,
		FIELD_PREP(ESCMODE_STOP_STATE_CNT, 0xa));
	seq_w(s, GS101_RG_DSIM, DSIM_UNDERRUN_CTRL, r->underrun);
	seq_w(s, GS101_RG_DSIM, DSIM_THRESHOLD, GS101_LINK_WIDTH);
	seq_w(s, GS101_RG_DSIM, DSIM_RESOL, (GS101_LINK_LINES << 16) | GS101_LINK_WIDTH);
	/* DSC: genau eine Zeile je Übertragung */
	seq_w(s, GS101_RG_DSIM, DSIM_NUM_OF_TRANSFER, GS101_LINK_LINES);
	seq_rmw(s, GS101_RG_DSIM, DSIM_CONFIG,
		DSIM_CFG_NUM_OF_DATA_LANE | DSIM_CFG_EOTP_EN |
		DSIM_CFG_PER_FRAME_READ_EN | DSIM_CFG_PIXEL_FORMAT | DSIM_CFG_VC_ID,
		FIELD_PREP(DSIM_CFG_NUM_OF_DATA_LANE, GS101_DSIM_LANES - 1) |
		DSIM_CFG_EOTP_EN |
		FIELD_PREP(DSIM_CFG_PIXEL_FORMAT, GS101_DSIM_PIXFMT_RGB24));
	/* CAL: „CPSR & VIDEO MODE can be set when shadow enable on“ */
	seq_rmw(s, GS101_RG_DSIM, DSIM_SFR_CTRL, SFR_CTRL_SHADOW_EN, SFR_CTRL_SHADOW_EN);
	seq_w(s, GS101_RG_DSIM, DSIM_CONFIG, GS101_DSIM_CONFIG);
	seq_w(s, GS101_RG_DSIM, DSIM_CPRS_CTRL,
	      CPRS_CTRL_MULTI_SLICE | FIELD_PREP(CPRS_CTRL_NUM_SLICE, 2));
	seq_w(s, GS101_RG_DSIM, DSIM_SLICE01, (GS101_SLICE_W << 16) | GS101_SLICE_W);
	seq_w(s, GS101_RG_DSIM, DSIM_SLICE23, GS101_DSIM_SLICE23);
	seq_rmw(s, GS101_RG_DSIM, DSIM_CMD_CONFIG, CMD_CONFIG_PKT_GO_EN, 0);
	seq_w(s, GS101_RG_DSIM, DSIM_CMD_TE_CTRL0, r->te_ctrl0);
	seq_w(s, GS101_RG_DSIM, DSIM_CMD_TE_CTRL1, r->te_ctrl1);
}

/* dsim_reg_init(): bis einschließlich dsim_reg_set_config() */
static int seq_init(struct gs101_seq *s, bool sysreg, u32 fps)
{
	u32 esc_div = gs101_dsim_esc_div(GS101_DSI_HS_MBPS, GS101_DSI_ESC_MHZ);
	struct gs101_dphy_timing t;
	struct gs101_dsim_rate r;
	int b;

	if (!esc_div || gs101_dphy_timing(GS101_DSI_HS_MBPS, &t))
		return -EINVAL;
	b = gs101_dsim_rate_regs(fps, &r);
	if (b)
		return b;
	b = gs101_dphy_b_dphyctl(GS101_DSI_HS_MBPS / 16 / esc_div);
	if (b < 0)
		return b;

	if (sysreg)	/* D-PHY-Reset kommt aus dem SYSREG */
		seq_rmw(s, GS101_RG_SYSREG, SYSREG_DISP_MIPI_PHY_CON,
			MIPI_PHY_CON_SEL_RESET_DPHY0, 0);
	seq_rmw(s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_CLOCK_SEL, 0);	/* OSC */
	seq_w(s, GS101_RG_DSIM, DSIM_SWRST, SWRST_RESET);
	seq_poll(s, GS101_RG_DSIM, DSIM_SWRST, SWRST_RESET, 0);
	seq_rmw(s, GS101_RG_DSIM, DSIM_CONFIG, DSIM_CFG_LANES_EN, DSIM_CFG_LANES_EN);
	/* dsim_reg_set_esc_clk_on_lane(): (0x1F >> 1) | Taktlane = alle fünf */
	seq_rmw(s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_LANE_ESCCLK_EN,
		CLK_CTRL_LANE_ESCCLK_EN);
	seq_rmw(s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_WORDCLK_EN, CLK_CTRL_WORDCLK_EN);
	if (sysreg)
		seq_rmw(s, GS101_RG_SYSREG, SYSREG_DISP_MIPI_PHY_CON,
			MIPI_PHY_CON_M_RESETN_M0, 0);
	seq_clocks(s, esc_div, &t, b);
	seq_lanes(s, true);
	if (sysreg)
		seq_rmw(s, GS101_RG_SYSREG, SYSREG_DISP_MIPI_PHY_CON,
			MIPI_PHY_CON_M_RESETN_M0, MIPI_PHY_CON_M_RESETN_M0);
	seq_rmw(s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_CLOCK_SEL, CLK_CTRL_CLOCK_SEL);
	seq_config(s, &r);
	return 0;
}

/* dsim_reg_start(): HS-Takt anfordern (nicht-kontinuierlich: ohne Warten) */
static void seq_start(struct gs101_seq *s)
{
	seq_rmw(s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_TX_REQUEST_HSCLK,
		CLK_CTRL_TX_REQUEST_HSCLK);
	seq_w(s, GS101_RG_DSIM, DSIM_INTMSK, GS101_DSIM_INTMSK);
	seq_w(s, GS101_RG_DSIM, DSIM_INTSRC, ~0U);
}

/*
 * dsim_reg_init() + dsim_reg_start(). Die PMU-Isolation schaltet der
 * Treiber vorher selbst aus (phy_power_on, gs101_dsim.c). @fps: Bildrate,
 * für die UNDERRUN_CTRL und CMD_TE_CTRL1 gelten (bei Android trägt sie
 * dsim->config.p_timing.vrefresh in dieselbe Folge).
 */
int gs101_dsim_init_seq(bool sysreg, u32 fps, struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	int ret = seq_init(&s, sysreg, fps);

	if (ret)
		return ret;
	seq_start(&s);
	return seq_end(&s);
}

/* Hibernation: dsim_reg_enter_ulps(1) bzw. (0) – ULPS für Takt- und Datenlanes anfordern */
static void seq_ulps_request(struct gs101_seq *s, bool an)
{
	u32 m = ESCMODE_TX_ULPS_CLK | ESCMODE_TX_ULPS_DATA;

	seq_rmw(s, GS101_RG_DSIM, DSIM_ESCMODE, m, an ? m : 0);
}

/* dsim_reg_exit_ulps(1) bzw. (0) */
static void seq_ulps_exit_request(struct gs101_seq *s, bool an)
{
	u32 m = ESCMODE_TX_ULPS_CLK_EXIT | ESCMODE_TX_ULPS_DATA_EXIT;

	seq_rmw(s, GS101_RG_DSIM, DSIM_ESCMODE, m, an ? m : 0);
}

/* dsim_reg_wait_enter_ulps_state(): alle vier Datenlanes und die Taktlane im ULPS */
static void seq_ulps_wait_enter(struct gs101_seq *s)
{
	u32 m = DPHY_STATUS_ULPS_DAT | DPHY_STATUS_ULPS_CLK;

	seq_poll(s, GS101_RG_DSIM, DSIM_DPHY_STATUS, m, m);
}

/*
 * Hibernation, Eintritt: dsim_reg_stop_and_enter_ulps() für eine Samsung-DDI
 * (dsim_reg_set_smddi_ulps(…, 1)). Gegenüber gs101_dsim_stop_seq(): ULPS
 * vor „Lanes aus“, kein D-PHY-Reset über das SYSREG, Escape-Takt der Lanes
 * bleibt an. Interrupts maskiert der Treiber ohnehin (er pollt). Die
 * PMU-Isolation schaltet der Treiber danach selbst ein.
 */
int gs101_dsim_ulps_enter_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };

	seq_w(&s, GS101_RG_DSIM, DSIM_INTSRC, ~0U);
	/* 1. Taktlane aus dem HS-Modus, auf Stop-Zustand warten */
	seq_rmw(&s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_TX_REQUEST_HSCLK, 0);
	seq_poll(&s, GS101_RG_DSIM, DSIM_DPHY_STATUS, DPHY_STATUS_STOPSTATE_CLK,
		 DPHY_STATUS_STOPSTATE_CLK);
	/* 2. ULPS anfordern, warten, Anforderung löschen */
	seq_ulps_request(&s, true);
	seq_ulps_wait_enter(&s);
	seq_ulps_request(&s, false);
	/* 3. Command-Mode: kein Warten auf Leerlauf; OSC, D-PHY aus, PLL aus, Reset */
	seq_rmw(&s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_CLOCK_SEL, 0);
	seq_lanes(&s, false);
	/* dsim_reg_set_clocks(…, 0): Escape-Teiler 0xFF (ESCCLK aus), PLL aus */
	seq_rmw(&s, GS101_RG_DSIM, DSIM_CLK_CTRL,
		CLK_CTRL_ESCCLK_EN | CLK_CTRL_ESC_PRESCALER,
		FIELD_PREP(CLK_CTRL_ESC_PRESCALER, 0xff));
	seq_rmw(&s, GS101_RG_DPHY, DPHY_PLL_CON(0), PLL_CON0_PLL_EN, 0);
	seq_poll(&s, GS101_RG_DPHY, DPHY_PLL_STAT0, PLL_STAT0_LOCK, 0);
	seq_w(&s, GS101_RG_DSIM, DSIM_SWRST, SWRST_RESET);
	seq_poll(&s, GS101_RG_DSIM, DSIM_SWRST, SWRST_RESET, 0);
	return seq_end(&s);
}

/*
 * Hibernation, Austritt wie _dsim_exit_ulps_locked(): volles dsim_reg_init(),
 * dann dsim_reg_exit_ulps_and_start() für eine Samsung-DDI: ULPS anfordern
 * und abwarten, verlassen und abwarten, 100 µs (Kommentar der CAL: 1 ms
 * Twakeup, Code 100 µs), beide Anforderungen löschen, dsim_reg_start().
 * Die PMU-Isolation schaltet der Treiber vorher selbst aus. @fps wie bei
 * gs101_dsim_init_seq(): Jeder Austritt aus der Hibernation richtet den
 * DSIM neu ein und muss die laufende Bildrate schreiben – mit den
 * 60-Hz-Werten an einem Panel in 90 Hz kämen nur 45 Bilder/s (Plan 5e.1,
 * Abschnitt 1.4 und 6).
 */
int gs101_dsim_ulps_exit_seq(bool sysreg, u32 fps, struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	int ret = seq_init(&s, sysreg, fps);

	if (ret)
		return ret;
	seq_ulps_request(&s, true);
	seq_ulps_wait_enter(&s);
	seq_ulps_exit_request(&s, true);
	seq_poll(&s, GS101_RG_DSIM, DSIM_DPHY_STATUS,
		 DPHY_STATUS_ULPS_DAT | DPHY_STATUS_ULPS_CLK, 0);
	seq_delay(&s, 100);
	seq_ulps_request(&s, false);
	seq_ulps_exit_request(&s, false);
	seq_start(&s);
	return seq_end(&s);
}

/*
 * dsim_reg_stop() im Command-Mode (kein Warten auf Video-Leerlauf). Die
 * PMU-Isolation schaltet der Treiber danach selbst ein (phy_power_off).
 */
int gs101_dsim_stop_seq(bool sysreg, struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };

	seq_w(&s, GS101_RG_DSIM, DSIM_INTSRC, ~0U);
	seq_rmw(&s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_TX_REQUEST_HSCLK, 0);
	seq_poll(&s, GS101_RG_DSIM, DSIM_DPHY_STATUS, DPHY_STATUS_STOPSTATE_CLK,
		 DPHY_STATUS_STOPSTATE_CLK);
	seq_rmw(&s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_CLOCK_SEL, 0);	/* OSC */
	if (sysreg)
		seq_rmw(&s, GS101_RG_SYSREG, SYSREG_DISP_MIPI_PHY_CON,
			MIPI_PHY_CON_M_RESETN_M0, 0);
	seq_lanes(&s, false);
	seq_rmw(&s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_LANE_ESCCLK_EN, 0);
	seq_rmw(&s, GS101_RG_DSIM, DSIM_CLK_CTRL, CLK_CTRL_ESCCLK_EN, 0);
	/* dsim_reg_set_clocks(…, 0): Teiler 0xFF, PLL aus */
	seq_rmw(&s, GS101_RG_DSIM, DSIM_CLK_CTRL,
		CLK_CTRL_ESCCLK_EN | CLK_CTRL_ESC_PRESCALER,
		FIELD_PREP(CLK_CTRL_ESC_PRESCALER, 0xff));
	seq_rmw(&s, GS101_RG_DPHY, DPHY_PLL_CON(0), PLL_CON0_PLL_EN, 0);
	seq_poll(&s, GS101_RG_DPHY, DPHY_PLL_STAT0, PLL_STAT0_LOCK, 0);
	seq_w(&s, GS101_RG_DSIM, DSIM_SWRST, SWRST_RESET);
	seq_poll(&s, GS101_RG_DSIM, DSIM_SWRST, SWRST_RESET, 0);
	return seq_end(&s);
}

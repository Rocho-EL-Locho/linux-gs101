// SPDX-License-Identifier: GPL-2.0-only
/*
 * Pure register logic of the gs101 CSIS (camera K.2): values for CSIS registers
 * (bit fields per Samsung's CSIS v5.2) and the DC-PHY sequence after Google's
 * __set_phy_cfg_0504_0000_dcphy (phy-exynos-mipi.c) as data.
 *
 * Local for the Pixel 6, not for upstream.
 */

#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>

#include "gs101_csis_hw.h"
#include "gs101_csis_regs.h"

/* Samsung fimc-is-hw-settle-8nm-lpp.h (GPL): settle per 10 Mbit/s from 80 to 6500 */
#define GS101_CSIS_SETTLE_MIN_MBPS	80
#define GS101_CSIS_SETTLE_MAX_MBPS	6500
static const u8 gs101_csis_settle_tab[] = {
	5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
	13, 14, 14, 14, 15, 15, 16, 16, 17, 17, 18, 18, 19, 19, 20, 20,
	21, 21, 22, 22, 23, 23, 24, 24, 25, 25, 26, 26, 27, 27, 27, 28,
	28, 29, 29, 30, 30, 31, 31, 32, 32, 33, 33, 34, 34, 35, 35, 36,
	36, 37, 37, 38, 38, 39, 39, 39, 40, 40, 41, 41, 42, 42, 43, 43,
	44, 44, 45, 45, 46, 46, 47, 47, 48, 48, 49, 49, 50, 50, 51, 51,
	52, 52, 52, 53, 53, 54, 54, 55, 55, 56, 56, 57, 57, 58, 58, 59,
	59, 60, 60, 61, 61, 62, 62, 63, 63, 64, 64, 64, 65, 65, 66, 66,
	67, 67, 68, 68, 69, 69, 70, 70, 71, 71, 72, 72, 73, 73, 7, 7,
	7, 7, 7, 7, 7, 7, 7, 8, 8, 8, 8, 8, 8, 8, 8, 8,
	8, 8, 8, 8, 8, 8, 8, 9, 9, 9, 9, 9, 9, 9, 9, 9,
	9, 9, 9, 9, 9, 9, 9, 9, 10, 10, 10, 10, 10, 10, 10, 10,
	10, 10, 10, 10, 10, 10, 10, 10, 11, 11, 11, 11, 11, 11, 11, 11,
	11, 11, 11, 11, 11, 11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12,
	12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 13, 13, 13, 13, 13, 13,
	13, 13, 13, 13, 13, 13, 13, 13, 13, 13, 14, 14, 14, 14, 14, 14,
	14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 15, 15, 15, 15, 15,
	15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 16, 16, 16, 16,
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 17, 17, 17,
	17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 18, 18, 18,
	18, 18, 18, 18, 18, 18, 18, 18, 18, 18, 18, 18, 18, 18, 19, 19,
	19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 20, 20,
	20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 21,
	21, 21, 21, 21, 21, 21, 21, 21, 21, 21, 21, 21, 21, 21, 21, 22,
	22, 22, 22, 22, 22, 22, 22, 22, 22, 22, 22, 22, 22, 22, 22, 22,
	23, 23, 23, 23, 23, 23, 23, 23, 23, 23, 23, 23, 23, 23, 23, 23,
	23, 24, 24, 24, 24, 24, 24, 24, 24, 24, 24, 24, 24, 24, 24, 24,
	24, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25,
	25, 25, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
	26, 26, 26, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27,
	27, 27, 27, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28,
	28, 28, 28, 28, 29, 29, 29, 29, 29, 29, 29, 29, 29, 29, 29, 29,
	29, 29, 29, 29, 29, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30,
	30, 30, 30, 30, 30, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31,
	31, 31, 31, 31, 31, 31, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32,
	32, 32, 32, 32, 32, 32, 33, 33, 33, 33, 33, 33, 33, 33, 33, 33,
	33, 33, 33, 33, 33, 33, 33, 34, 34, 34, 34, 34, 34, 34, 34, 34,
	34, 34, 34, 34, 34, 34, 34, 34, 35, 35, 35, 35, 35, 35, 35, 35,
	35, 35, 35, 35, 35, 35, 35, 35, 36, 36, 36, 36, 36, 36, 36, 36,
	36, 36, 36, 36, 36, 36, 36, 36, 36, 37, 37, 37, 37, 37, 37, 37,
	37, 37, 37,
};

/* settle_override != 0 wins; else table, bit rate rounded up to 10 Mbit/s */
u32 gs101_csis_settle(u32 mbps, u32 settle_override)
{
	u32 idx;

	if (settle_override)
		return settle_override;
	mbps = clamp_t(u32, ALIGN(mbps, 10), GS101_CSIS_SETTLE_MIN_MBPS,
		       GS101_CSIS_SETTLE_MAX_MBPS);
	idx = (mbps - GS101_CSIS_SETTLE_MIN_MBPS) / 10;
	return gs101_csis_settle_tab[idx];
}

/*
 * Values as in Google's HAL (REA K.3): interleave 3 (VC and DT), deskew 2; for
 * C-PHY PHY_SEL and trios - 1 as lane count (REA K.6b).
 */
u32 gs101_csis_cmn_ctrl(u32 old, unsigned int lanes, bool cphy, bool enable)
{
	u32 v = old & ~(CSIS_CMN_CTRL_LANE_NUMBER | CSIS_CMN_CTRL_PHY_SEL |
			CSIS_CMN_CTRL_CSI_EN | CSIS_CMN_CTRL_INTERLEAVE |
			CSIS_CMN_CTRL_DESKEW_LEVEL);

	v |= FIELD_PREP(CSIS_CMN_CTRL_LANE_NUMBER, lanes - 1) |
	     FIELD_PREP(CSIS_CMN_CTRL_INTERLEAVE, 3) |
	     FIELD_PREP(CSIS_CMN_CTRL_DESKEW_LEVEL, 2);
	if (cphy)
		v |= CSIS_CMN_CTRL_PHY_SEL;
	if (enable)
		v |= FIELD_PREP(CSIS_CMN_CTRL_UPDATE_SHADOW, 0xf) | CSIS_CMN_CTRL_CSI_EN;
	return v;
}

/* Ascending; Android picks the smallest level >= request (PM QoS CAM) */
static const struct gs101_csis_bus_level gs101_csis_bus_levels[] = {
	{  67000, GS101_CSIS_BUS_SHARED2_DIV2, 5 },
	{ 134000, GS101_CSIS_BUS_SHARED2_DIV2, 2 },
	{ 233000, GS101_CSIS_BUS_SHARED1_DIV4, 1 },
	{ 332000, GS101_CSIS_BUS_SHARED3, 1 },
	{ 465000, GS101_CSIS_BUS_SHARED1_DIV4, 0 },
	{ 533000, GS101_CSIS_BUS_SHARED0_DIV4, 0 },
	{ 664000, GS101_CSIS_BUS_SHARED3, 0 },
};

const struct gs101_csis_bus_level *gs101_csis_bus_level(u64 need_hz)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_csis_bus_levels) - 1; i++)
		if ((u64)gs101_csis_bus_levels[i].khz * 1000 >= need_hz)
			break;
	return &gs101_csis_bus_levels[i];
}

/*
 * Bus clock request at 4 pixels per clock (quad). Android (HAL
 * dpm_bandwidth_controller_v1, PPC fixed 4): (width + HBlank) x (height +
 * VBlank) x fps / 4 = pixel rate / 4; the PD lines of the HAL formula are
 * missing here (no PD channel). Deviation: on Android the CAM domain has
 * further votes (PDP/ISP), so additionally the line burst rate at the
 * link as lower bound (output rate / 4, 0.5 % margin for the link FIFO;
 * device test K.6c: IMX386 overflows at 134 MHz, GN1 with 0.13 % deficit
 * error-free at 465 MHz).
 */
u64 gs101_csis_bus_need(u64 pixel_rate, u64 link_freq, unsigned int lanes, bool cphy, u32 bpp)
{
	u64 bits = 2 * link_freq * lanes;	/* D-PHY: DDR; C-PHY: Symbole/s */
	u64 burst;

	if (cphy)
		bits = div_u64(bits * 16, 7);	/* 16 Bit je 7 Symbole */
	burst = div_u64(div_u64(bits, bpp ?: 10) * 199, 4 * 200);
	return max(div_u64(pixel_rate + 3, 4), burst);
}

u32 gs101_csis_isp_config(u32 old, u32 vc, u32 dataformat)
{
	u32 v = old & ~(CSIS_ISP_CONFIG_VC | CSIS_ISP_CONFIG_DATAFORMAT |
			CSIS_ISP_CONFIG_DECOMP_EN | CSIS_ISP_CONFIG_DECOMP_PREDICT |
			CSIS_ISP_CONFIG_RGB_SWAP | CSIS_ISP_CONFIG_PIXEL_MODE |
			CSIS_ISP_CONFIG_BIT15_14);

	return v | FIELD_PREP(CSIS_ISP_CONFIG_VC, vc) |
	       FIELD_PREP(CSIS_ISP_CONFIG_DATAFORMAT, dataformat) |
	       FIELD_PREP(CSIS_ISP_CONFIG_PIXEL_MODE, CSIS_PIXEL_MODE_QUAD);
}

u32 gs101_csis_isp_resol(u32 width, u32 height)
{
	return FIELD_PREP(CSIS_ISP_RESOL_VRESOL, height) |
	       FIELD_PREP(CSIS_ISP_RESOL_HRESOL, width);
}

/* EBUF chid0_size: width in quad pixels | height << 16 (HAL) */
u32 gs101_csis_ebuf_size(u32 width, u32 height)
{
	return (width / 4) | (height << 16);
}

/* Gepacktes RAW10: 4 Pixel in 5 Byte; Zeilen auf 16 Byte ausgerichtet */
u32 gs101_csis_dma_stride(u32 width)
{
	return ALIGN(DIV_ROUND_UP(width * 10, 8), 16);
}

/*
 * Line pitch for a video format: what user space asks for in bytesperline, for
 * example because the GPU can only read lines aligned to 64 bytes in place. At
 * least the packed line, at most a page more.
 */
u32 gs101_csis_video_stride(u32 width, u32 wanted)
{
	const u32 shortest = gs101_csis_dma_stride(width);

	return ALIGN(clamp_t(u32, wanted, shortest, shortest + SZ_4K), 16);
}

u32 gs101_csis_dma_ctrl(bool enable)
{
	if (!enable)
		return 0;
	return DMA_CH_CTRL_ENABLE | DMA_CH_CTRL_UPDT_PTR_EN |
	       FIELD_PREP(DMA_CH_CTRL_UPDT_FRAMEPTR, 0) |
	       FIELD_PREP(DMA_CH_CTRL_UPDT_SKIPPTR, 0x1f);
}

u32 gs101_csis_phy_cmn_ctrl(unsigned int lanes, bool on)
{
	if (!on)
		return 0;
	return FIELD_PREP(CSIS_PHY_CMN_ENABLE_DAT, (1 << lanes) - 1) |
	       CSIS_PHY_CMN_ENABLE_CLK;
}

/* User mux to CLKCMU_CSIS_BUS (CMU_TOP) instead of OSCCLK; BUSY is read-only */
u32 gs101_csis_cmu_user_mux(u32 old)
{
	return (old & ~CMU_CSIS_BUS_USER_BUSY) | CMU_CSIS_BUS_USER_MUX_SEL;
}

/* Back to OSCCLK before power-off (review K.3 I2) */
u32 gs101_csis_cmu_user_mux_osc(u32 old)
{
	return old & ~(CMU_CSIS_BUS_USER_MUX_SEL | CMU_CSIS_BUS_USER_BUSY);
}

/* APB clock BUSP = BUSD / 2 as on Android (cal-if blk_csis), set before the mux */
u32 gs101_csis_cmu_busp_div(u32 old)
{
	return (old & ~(CMU_CSIS_DIV_BUSP_RATIO | CMU_CSIS_DIV_BUSP_BUSY)) |
	       FIELD_PREP(CMU_CSIS_DIV_BUSP_RATIO, 1);
}

/* Bus-Code des Sensors <-> gepacktes RAW10 (MIPI-Packung, WDMA fmt 7) */
static const struct {
	u32 code;
	u32 pixfmt;
} gs101_csis_fmts[] = {
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_SRGGB10P },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_SGRBG10P },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, V4L2_PIX_FMT_SGBRG10P },
	{ MEDIA_BUS_FMT_SBGGR10_1X10, V4L2_PIX_FMT_SBGGR10P },
};

/* 0 for a supported code (pixfmt may be NULL), else -EINVAL */
int gs101_csis_fmt_info(u32 mbus_code, u32 *pixfmt)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_csis_fmts); i++) {
		if (gs101_csis_fmts[i].code != mbus_code)
			continue;
		if (pixfmt)
			*pixfmt = gs101_csis_fmts[i].pixfmt;
		return 0;
	}
	return -EINVAL;
}

/* Pixel format for the bus code, 0 if not supported */
u32 gs101_csis_fmt_code(u32 pixfmt)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_csis_fmts); i++)
		if (gs101_csis_fmts[i].pixfmt == pixfmt)
			return gs101_csis_fmts[i].code;
	return 0;
}

/* Bus code number index, 0 after the last */
u32 gs101_csis_fmt_enum(unsigned int index)
{
	return index < ARRAY_SIZE(gs101_csis_fmts) ? gs101_csis_fmts[index].code : 0;
}

/*
 * Adjust the format to what is supported: RAW10 Bayer (else RGGB), width
 * a multiple of 4 (EBUF counts width/4), both dimensions 64...8192.
 */
void gs101_csis_fmt_adjust(u32 *code, u32 *width, u32 *height)
{
	if (gs101_csis_fmt_info(*code, NULL))
		*code = MEDIA_BUS_FMT_SRGGB10_1X10;
	*width = ALIGN_DOWN(clamp(*width, GS101_CSIS_MIN_SIZE, GS101_CSIS_MAX_SIZE), 4);
	*height = clamp(*height, GS101_CSIS_MIN_SIZE, GS101_CSIS_MAX_SIZE);
}

/*
 * Frame start: the previous frame is complete in r->active unless the
 * DMA keeps writing there (no free buffer at the last FS). A free
 * buffer is loaded for the frame after next. After arming, the first
 * buffer stays one frame longer: when the WDMA takes over the start
 * address is unknown (costs one frame).
 */
struct gs101_csis_ring_step gs101_csis_ring_fs(struct gs101_csis_ring *r, void *free)
{
	struct gs101_csis_ring_step s = {};

	if (r->active && r->active != r->next)
		s.done = r->active;
	else if (r->active)
		s.dropped = true;
	r->active = r->next;
	if (!r->first && free) {
		r->next = free;
		s.take = true;
	}
	r->first = false;
	return s;
}

/* Minimum size of every video buffer: frame plus guard zone */
u32 gs101_csis_buf_size(const struct v4l2_pix_format *pix)
{
	return pix->sizeimage + GS101_CSIS_GUARD_LINES * pix->bytesperline;
}

/*
 * PD lines (K.6e) after the frame in the same buffer: densely packed RAW10
 * as in the HAL (ch1_stride 5080 at 4064 pixels), start aligned to 256 bytes.
 */
u32 gs101_csis_pd_stride(u32 pd_width)
{
	return pd_width * 10 / 8;
}

u32 gs101_csis_pd_offset(const struct v4l2_pix_format *pix)
{
	return ALIGN(pix->bytesperline * pix->height, 256);
}

/* sizeimage with PD area; without PD (pd_width 0) only the frame */
u32 gs101_csis_pd_sizeimage(const struct v4l2_pix_format *pix, u32 pd_width, u32 pd_height)
{
	if (!pd_width || !pd_height)
		return pix->bytesperline * pix->height;
	return gs101_csis_pd_offset(pix) + gs101_csis_pd_stride(pd_width) * pd_height;
}

/*
 * Does the bus format the DMA is programmed with match the video format
 * the buffers are sized for? 0 or -EPIPE.
 */
int gs101_csis_video_fmt_check(const struct v4l2_mbus_framefmt *mf,
			       const struct v4l2_pix_format *pix)
{
	u32 pixfmt;

	/* The DMA writes at the pitch of the video format, see gs101_csis_video_stride() */
	if (gs101_csis_fmt_info(mf->code, &pixfmt) || pixfmt != pix->pixelformat ||
	    mf->width != pix->width || mf->height != pix->height ||
	    pix->bytesperline != gs101_csis_video_stride(mf->width, pix->bytesperline) ||
	    (u64)pix->bytesperline * mf->height > pix->sizeimage)
		return -EPIPE;
	return 0;
}

/* Same frame dimensions and same bus code (sensor vs. stored format) */
bool gs101_csis_mbus_same(const struct v4l2_mbus_framefmt *a,
			  const struct v4l2_mbus_framefmt *b)
{
	return a->width == b->width && a->height == b->height && a->code == b->code;
}

struct gs101_csis_wr_list {
	struct gs101_csis_wr *out;
	int max, n;
};

static void wr(struct gs101_csis_wr_list *l, u8 region, u16 off, u32 mask, u32 val)
{
	if (l->n < l->max)
		l->out[l->n] = (struct gs101_csis_wr){ region, off, mask, val };
	l->n++;
}

/*
 * DC-PHY in D-PHY mode, clock lane at the window start, data lanes at
 * +0x100 * i (Google's 0504_0000, extended by the values of the camera HAL,
 * csi_context.cc FUN_01035a10, REA K.3). For 4 lanes on links 2/4/6 the
 * window is the pair starting at the even half. Returns: number of steps or
 * -ENOSPC if max is too small.
 */
int gs101_csis_dcphy_seq(struct gs101_csis_wr *out, int max, unsigned int lanes,
			 u32 mbps, u32 settle)
{
	struct gs101_csis_wr_list l = { .out = out, .max = max };
	u32 skew_delay_sel, settle_clk_sel = mbps >= 1500 ? 0 : 1;
	unsigned int i;

	if (mbps >= 4000 && mbps <= 6500)
		skew_delay_sel = 0;
	else if (mbps >= 3000 && mbps < 4000)
		skew_delay_sel = 1;
	else if (mbps >= 2000 && mbps < 3000)
		skew_delay_sel = 2;
	else if (mbps >= 1500 && mbps < 2000)
		skew_delay_sel = 3;
	else
		skew_delay_sel = 0;

	/* Turn off the PHY for the analog reset */
	wr(&l, GS101_CSIS_RG_PHY, 0x0000, 0, 0);			/* SC_GNR_CON0 */
	for (i = 1; i <= lanes; i++)
		wr(&l, GS101_CSIS_RG_PHY, i * 0x100, 0, 0);		/* SD_GNR_CON0 */
	wr(&l, GS101_CSIS_RG_PAUSE, 0, 0, 0);

	wr(&l, GS101_CSIS_RG_BIAS, 0x0000, 0, 0x10);			/* M_BIAS_CON0 */
	wr(&l, GS101_CSIS_RG_BIAS, 0x0004, 0, 0x110);			/* M_BIAS_CON1 */
	wr(&l, GS101_CSIS_RG_BIAS, 0x0008, 0, 0x3223);			/* M_BIAS_CON2 */
	wr(&l, GS101_CSIS_RG_BIAS, 0x000c, 0, 0);			/* M_BIAS_CON3 */
	wr(&l, GS101_CSIS_RG_BIAS, 0x0010, 0, 0x200);			/* M_BIAS_CON4 */

	/* Takt-Lane */
	wr(&l, GS101_CSIS_RG_PHY, 0x0004, 0, 0x1450);			/* SC_GNR_CON1 */
	wr(&l, GS101_CSIS_RG_PHY, 0x0008, 0, 0x9);			/* SC_ANA_CON0 */
	wr(&l, GS101_CSIS_RG_PHY, 0x000c, 0, 0xea40);			/* SC_ANA_CON1 */
	wr(&l, GS101_CSIS_RG_PHY, 0x0010, 0, 0x2);			/* SC_ANA_CON2 */
	wr(&l, GS101_CSIS_RG_PHY, 0x0014, 0, 0x8600);			/* SC_ANA_CON3 */
	wr(&l, GS101_CSIS_RG_PHY, 0x0018, 0, 0x4000);			/* SC_ANA_CON4 */
	wr(&l, GS101_CSIS_RG_PHY, 0x001c, 0, 0);			/* SC_ANA_CON5 */
	wr(&l, GS101_CSIS_RG_PHY, 0x0030, 0, 0x301);			/* SC_TIME_CON0 */
	wr(&l, GS101_CSIS_RG_PHY, 0x0040, 0, 0x1);			/* SC_DATA_CON0 */
	wr(&l, GS101_CSIS_RG_PHY, 0x0000, 0, 0x1);			/* SC_GNR_CON0: an */

	/* Daten-Lanes */
	for (i = 1; i <= lanes; i++) {
		u16 b = i * 0x100;

		wr(&l, GS101_CSIS_RG_PHY, b + 0x00, 0, 0);		/* SD_GNR_CON0: aus */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x04, 0, 0x1450);		/* SD_GNR_CON1 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x08, 0, 0x9);		/* SD_ANA_CON0 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x0c, 0, 0xea40);		/* SD_ANA_CON1 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x10, 0, 0x2);		/* SD_ANA_CON2 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x10, 0x300, skew_delay_sel << 8);
		wr(&l, GS101_CSIS_RG_PHY, b + 0x14, 0, 0x8600);		/* SD_ANA_CON3 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x18, 0, 0x4000);		/* SD_ANA_CON4 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x1c, 0, 0);		/* SD_ANA_CON5 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x20, 0, 0);		/* SD_ANA_CON6 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x24, 0, 0x40);		/* SD_ANA_CON7 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x30, 0xff, settle);	/* SD_TIME_CON0 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x30, 0x100, settle_clk_sel << 8);
		wr(&l, GS101_CSIS_RG_PHY, b + 0x34, 0, 0x3);		/* SD_TIME_CON1 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x40, 0x1, 0x1);		/* SD_DESKEW_CON0 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x50, 0, 0x81a);		/* SD_DESKEW_CON4 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x00, 0, 0x1);		/* SD_GNR_CON0: an */
	}
	wr(&l, GS101_CSIS_RG_PAUSE, 0, 0, 0);

	return l.n <= max ? l.n : -ENOSPC;
}

/* C-PHY settle as in the camera HAL: 7 from 1000 Msps, else 9 */
u32 gs101_csis_cphy_settle(u32 msps, u32 settle_override)
{
	if (settle_override)
		return settle_override;
	return ((msps + 9) & ~9u) > 999 ? 7 : 9;
}

/*
 * DC-PHY in C-PHY mode (camera HAL csi_context.cc FUN_01035a10, branch
 * use_cphy, REA K.6b): bias with I_MUX 530 mV, per trio t the window
 * +0x100 * t (like the data lanes in D-PHY), no clock lane, no
 * deskew. The HAL turns nothing off beforehand and enables the trio first.
 */
int gs101_csis_cphy_seq(struct gs101_csis_wr *out, int max, unsigned int trios,
			u32 msps, u32 settle)
{
	struct gs101_csis_wr_list l = { .out = out, .max = max };
	unsigned int i;

	wr(&l, GS101_CSIS_RG_BIAS, 0x0000, 0, 0x10);			/* M_BIAS_CON0 */
	wr(&l, GS101_CSIS_RG_BIAS, 0x0004, 0, 0x110);			/* M_BIAS_CON1 */
	wr(&l, GS101_CSIS_RG_BIAS, 0x0008, 0, 0x3223);			/* M_BIAS_CON2 */
	wr(&l, GS101_CSIS_RG_BIAS, 0x000c, 0, 0);			/* M_BIAS_CON3 */
	wr(&l, GS101_CSIS_RG_BIAS, 0x0010, 0, 0x40);			/* M_BIAS_CON4 */

	for (i = 1; i <= trios; i++) {
		u16 b = i * 0x100;

		wr(&l, GS101_CSIS_RG_PHY, b + 0x00, 0, 0x1);		/* SD_GNR_CON0: an */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x04, 0, 0x1450);		/* SD_GNR_CON1 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x08, 0, 0x9);		/* SD_ANA_CON0 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x0c, 0, 0x82b8);		/* SD_ANA_CON1 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x10, 0, 0x1);		/* SD_ANA_CON2 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x14, 0, 0x8600);		/* SD_ANA_CON3 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x18, 0, 0x4000);		/* SD_ANA_CON4 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x1c, 0, 0x200);		/* SD_ANA_CON5 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x20, 0, 0x638);		/* SD_ANA_CON6 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x24, 0, 0x40);		/* SD_ANA_CON7 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x30, 0xff, settle);	/* SD_TIME_CON0 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x30, 0x100, (msps <= 499) << 8);
		wr(&l, GS101_CSIS_RG_PHY, b + 0x34, 0, 0x32);		/* SD_TIME_CON1 */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x64, 0, 0x1503);		/* nur C-PHY */
		wr(&l, GS101_CSIS_RG_PHY, b + 0x68, 0, 0x32);		/* nur C-PHY */
	}

	return l.n <= max ? l.n : -ENOSPC;
}

/*
 * Data path link -> EBUF channel -> CSIS WDMA in SYSREG_CSIS (REA K.3,
 * csi_context.cc: start writes 0x430 + 4 * EBUF channel = link, the
 * context setup 0x414 + 4 * WDMA = EBUF channel). Returns: number of
 * steps, -EINVAL for an invalid number, -ENOSPC if max is too small.
 */
int gs101_csis_route(struct gs101_csis_wr *out, int max, unsigned int link,
		     unsigned int ebuf_ch, unsigned int wdma)
{
	struct gs101_csis_wr_list l = { .out = out, .max = max };

	if (link >= GS101_CSIS_LINKS || ebuf_ch >= GS101_CSIS_EBUFS ||
	    wdma >= GS101_CSIS_WDMAS)
		return -EINVAL;
	wr(&l, GS101_CSIS_RG_SYSREG, SYSREG_CSIS_EBUF_IN(ebuf_ch), 0, link);
	wr(&l, GS101_CSIS_RG_SYSREG, SYSREG_CSIS_WDMA_IN(wdma), 0, ebuf_ch);

	return l.n <= max ? l.n : -ENOSPC;
}

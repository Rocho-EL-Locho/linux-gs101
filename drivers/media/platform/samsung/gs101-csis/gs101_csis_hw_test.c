// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests of the gs101 CSIS register logic (camera K.2 task 2).
 * Expected values from Samsung's CSIS v5.2 (fimc-is-hw-csi-v5_2.[ch]),
 * the settle table fimc-is-hw-settle-8nm-lpp.h and Google's DC-PHY sequence
 * __set_phy_cfg_0504_0000_dcphy (phy-exynos-mipi.c), copied by hand.
 *
 * Local for the Pixel 6, not for upstream.
 */

#include <kunit/test.h>

#include "gs101_csis_hw.h"

static void settle_tabelle(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_settle(740, 0), 37);
	KUNIT_EXPECT_EQ(test, gs101_csis_settle(735, 0), 37);	/* auf 740 aufgerundet */
	KUNIT_EXPECT_EQ(test, gs101_csis_settle(740, 12), 12);
}

/* HAL-Werte (REA, docs/kamera/2026-10-20-k3-rea-hal.md): Interleave 3, Deskew 2 */
static void cmn_ctrl_vier_lanes(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_cmn_ctrl(0x4000, 4, false, true), 0x000F4F01);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmn_ctrl(0x000F4F01, 4, false, false), 0x000F4F00);
	/* C-PHY, 3 Trios (HAL, REA K.6b): PHY_SEL und Lane-Zahl 2 */
	KUNIT_EXPECT_EQ(test, gs101_csis_cmn_ctrl(0, 3, true, true) & ~0xf0000u, 0x00204E01);
	KUNIT_EXPECT_EQ(test, gs101_csis_cphy_settle(2715, 0), 7);
	KUNIT_EXPECT_EQ(test, gs101_csis_cphy_settle(990, 0), 9);
}

/* v5.4: VC in [20:16], pixel mode quad (2) as in the HAL */
static void isp_config_raw10(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_isp_config(0, 0, 0x2B), 0x000020AC);
	KUNIT_EXPECT_EQ(test, gs101_csis_isp_config(0, 1, 0x3F), 0x000120FC);
}

/* EBUF chid0_size: width/4 (quad) | height << 16 */
static void ebuf_size(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_ebuf_size(3280, 2464), 0x09A00334);
}

static void isp_resol(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_isp_resol(3280, 2464), 0x09A00CD0);
}

static void phy_cmn_ctrl(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_phy_cmn_ctrl(4, true), 0x1F);
	KUNIT_EXPECT_EQ(test, gs101_csis_phy_cmn_ctrl(4, false), 0x0);
}

#define P GS101_CSIS_RG_PHY
#define B GS101_CSIS_RG_BIAS
#define Z GS101_CSIS_RG_PAUSE
/* HAL csi_context.cc FUN_01035a10 (REA K.3), D-PHY-Zweig */
#define LANE(i) \
	{ P, (i) * 0x100 + 0x00, 0, 0x0 }, \
	{ P, (i) * 0x100 + 0x04, 0, 0x1450 }, \
	{ P, (i) * 0x100 + 0x08, 0, 0x9 }, \
	{ P, (i) * 0x100 + 0x0c, 0, 0xea40 }, \
	{ P, (i) * 0x100 + 0x10, 0, 0x2 }, \
	{ P, (i) * 0x100 + 0x10, 0x300, 0x0 },	/* skew_delay_sel 0 (< 1500) */ \
	{ P, (i) * 0x100 + 0x14, 0, 0x8600 }, \
	{ P, (i) * 0x100 + 0x18, 0, 0x4000 }, \
	{ P, (i) * 0x100 + 0x1c, 0, 0x0 }, \
	{ P, (i) * 0x100 + 0x20, 0, 0x0 }, \
	{ P, (i) * 0x100 + 0x24, 0, 0x40 }, \
	{ P, (i) * 0x100 + 0x30, 0xff, 37 },	/* SETTLE */ \
	{ P, (i) * 0x100 + 0x30, 0x100, 0x100 },	/* settle_clk_sel 1 (< 1500) */ \
	{ P, (i) * 0x100 + 0x34, 0, 0x3 }, \
	{ P, (i) * 0x100 + 0x40, 0x1, 0x1 },	/* skew_cal_en */ \
	{ P, (i) * 0x100 + 0x50, 0, 0x81A }, \
	{ P, (i) * 0x100 + 0x00, 0, 0x1 }

static const struct gs101_csis_wr dcphy_0504_740_37[] = {
	{ P, 0x0000, 0, 0 }, { P, 0x0100, 0, 0 }, { P, 0x0200, 0, 0 },
	{ P, 0x0300, 0, 0 }, { P, 0x0400, 0, 0 },
	{ Z, 0, 0, 0 },
	{ B, 0x0000, 0, 0x10 }, { B, 0x0004, 0, 0x110 }, { B, 0x0008, 0, 0x3223 },
	{ B, 0x000c, 0, 0 }, { B, 0x0010, 0, 0x200 },
	{ P, 0x0004, 0, 0x1450 }, { P, 0x0008, 0, 0x9 }, { P, 0x000c, 0, 0xea40 },
	{ P, 0x0010, 0, 0x2 }, { P, 0x0014, 0, 0x8600 }, { P, 0x0018, 0, 0x4000 },
	{ P, 0x001c, 0, 0 }, { P, 0x0030, 0, 0x301 }, { P, 0x0040, 0, 0x1 },
	{ P, 0x0000, 0, 0x1 },
	LANE(1), LANE(2), LANE(3), LANE(4),
	{ Z, 0, 0, 0 },
};

static void dcphy_0504_vier_lanes(struct kunit *test)
{
	struct gs101_csis_wr out[GS101_CSIS_DCPHY_MAX_WR];
	int n, i;

	n = gs101_csis_dcphy_seq(out, ARRAY_SIZE(out), 4, 740, 37);
	KUNIT_ASSERT_EQ(test, n, (int)ARRAY_SIZE(dcphy_0504_740_37));
	for (i = 0; i < n; i++) {
		KUNIT_EXPECT_EQ_MSG(test, out[i].region, dcphy_0504_740_37[i].region, "Schritt %d", i);
		KUNIT_EXPECT_EQ_MSG(test, out[i].off, dcphy_0504_740_37[i].off, "Schritt %d", i);
		KUNIT_EXPECT_EQ_MSG(test, out[i].mask, dcphy_0504_740_37[i].mask, "Schritt %d", i);
		KUNIT_EXPECT_EQ_MSG(test, out[i].val, dcphy_0504_740_37[i].val, "Schritt %d", i);
	}
}

/*
 * DMA (REA K.3): stride = RAW10 bytes per line, aligned to 16 bytes; CTRL as
 * in the HAL for one buffer (csi_wdma.cc): ENABLE|UPDT_PTR_EN, UPDT_FRAMEPTR
 * [6:2] = 0, UPDT_SKIPPTR [11:7] = 0x1f.
 */
static void dma_werte(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_dma_stride(3280), 4112);
	KUNIT_EXPECT_EQ(test, gs101_csis_dma_stride(1640), 2064);
	KUNIT_EXPECT_EQ(test, gs101_csis_dma_ctrl(true), 0xf83);
	KUNIT_EXPECT_EQ(test, gs101_csis_dma_ctrl(false), 0x0);
}

/*
 * SYSREG-Route (REA K.3, csi_context.cc FUN_01034b40/FUN_010347b0):
 * 0x430 + 4 * EBUF-Kanal = Link, 0x414 + 4 * CSIS-WDMA = EBUF-Kanal.
 */
static void route_link_ebuf_wdma(struct kunit *test)
{
	struct gs101_csis_wr w[4];

	KUNIT_ASSERT_EQ(test, gs101_csis_route(w, ARRAY_SIZE(w), 4, 0, 0), 2);
	KUNIT_EXPECT_EQ(test, w[0].off, 0x430);
	KUNIT_EXPECT_EQ(test, w[0].val, 4);
	KUNIT_EXPECT_EQ(test, w[1].off, 0x414);
	KUNIT_EXPECT_EQ(test, w[1].val, 0);
	KUNIT_ASSERT_EQ(test, gs101_csis_route(w, ARRAY_SIZE(w), 7, 3, 3), 2);
	KUNIT_EXPECT_EQ(test, w[0].off, 0x43c);
	KUNIT_EXPECT_EQ(test, w[0].val, 7);
	KUNIT_EXPECT_EQ(test, w[1].off, 0x420);
	KUNIT_EXPECT_EQ(test, w[1].val, 3);
	KUNIT_EXPECT_EQ(test, w[0].mask, 0);
	KUNIT_EXPECT_EQ(test, w[0].region, GS101_CSIS_RG_SYSREG);
	KUNIT_EXPECT_EQ(test, gs101_csis_route(w, ARRAY_SIZE(w), 8, 0, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_csis_route(w, ARRAY_SIZE(w), 4, 4, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_csis_route(w, ARRAY_SIZE(w), 4, 0, 4), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_csis_route(w, 1, 4, 0, 0), -ENOSPC);
}

/* CMU_CSIS PLL_CON0_MUX_CLKCMU_CSIS_BUS_USER (cal-if gs101): MUX_SEL Bit 4, BUSY Bit 16 (nur lesbar) */
static void cmu_user_mux(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_user_mux(0x0), 0x10);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_user_mux(0x10000), 0x10);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_user_mux(0x10), 0x10);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_user_mux(0x20000004), 0x20000014);
}

/* Review K.3 I2: back to OSCCLK (MUX_SEL 0) before power-off, never write BUSY */
static void cmu_user_mux_osc(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_user_mux_osc(0x10), 0x0);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_user_mux_osc(0x10011), 0x1);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_user_mux_osc(0x20000010), 0x20000000);
}

/* CLK_CON_DIV_DIV_CLK_CSIS_BUSP: DIVRATIO [2:0] = 1 (cal-if blk_csis), BUSY Bit 16 */
static void cmu_busp_div(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_busp_div(0x10), 0x11);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_busp_div(0x17), 0x11);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_busp_div(0x10010), 0x11);
	KUNIT_EXPECT_EQ(test, gs101_csis_cmu_busp_div(0x10000010), 0x10000011);
}

/* K.4: Bus-Code des Sensors -> gepacktes RAW10 am Videoknoten (WDMA fmt 7) */
static void fmt_info_raw10(struct kunit *test)
{
	u32 pix = 0;

	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_info(MEDIA_BUS_FMT_SRGGB10_1X10, &pix), 0);
	KUNIT_EXPECT_EQ(test, pix, V4L2_PIX_FMT_SRGGB10P);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_info(MEDIA_BUS_FMT_SGRBG10_1X10, &pix), 0);
	KUNIT_EXPECT_EQ(test, pix, V4L2_PIX_FMT_SGRBG10P);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_info(MEDIA_BUS_FMT_SGBRG10_1X10, &pix), 0);
	KUNIT_EXPECT_EQ(test, pix, V4L2_PIX_FMT_SGBRG10P);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_info(MEDIA_BUS_FMT_SBGGR10_1X10, &pix), 0);
	KUNIT_EXPECT_EQ(test, pix, V4L2_PIX_FMT_SBGGR10P);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_info(MEDIA_BUS_FMT_SRGGB8_1X8, &pix), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_info(MEDIA_BUS_FMT_SRGGB10_1X10, NULL), 0);
}

/* K.4: pixel format -> bus code (reverse direction for the video node) */
static void fmt_code_raw10(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_code(V4L2_PIX_FMT_SGBRG10P), MEDIA_BUS_FMT_SGBRG10_1X10);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_code(V4L2_PIX_FMT_SBGGR10P), MEDIA_BUS_FMT_SBGGR10_1X10);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_code(V4L2_PIX_FMT_SRGGB10), 0);
}

/* K.4: enumeration for enum_mbus_code/enum_fmt, 0 after the last entry */
static void fmt_enum_raw10(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_enum(0), MEDIA_BUS_FMT_SRGGB10_1X10);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_enum(3), MEDIA_BUS_FMT_SBGGR10_1X10);
	KUNIT_EXPECT_EQ(test, gs101_csis_fmt_enum(4), 0);
}

/* K.4: Subdev/Video normalisieren: RAW10-Code, Breite Vielfaches von 4 (EBUF W/4), 64…8192 */
static void fmt_adjust(struct kunit *test)
{
	u32 code = MEDIA_BUS_FMT_SRGGB8_1X8, w = 3281, h = 2464;

	gs101_csis_fmt_adjust(&code, &w, &h);
	KUNIT_EXPECT_EQ(test, code, MEDIA_BUS_FMT_SRGGB10_1X10);
	KUNIT_EXPECT_EQ(test, w, 3280);
	KUNIT_EXPECT_EQ(test, h, 2464);
	code = MEDIA_BUS_FMT_SBGGR10_1X10; w = 10; h = 10;
	gs101_csis_fmt_adjust(&code, &w, &h);
	KUNIT_EXPECT_EQ(test, code, MEDIA_BUS_FMT_SBGGR10_1X10);
	KUNIT_EXPECT_EQ(test, w, 64);
	KUNIT_EXPECT_EQ(test, h, 64);
	w = 9000; h = 9000;
	gs101_csis_fmt_adjust(&code, &w, &h);
	KUNIT_EXPECT_EQ(test, w, 8192);
	KUNIT_EXPECT_EQ(test, h, 8192);
	w = 1641; h = 1232;
	gs101_csis_fmt_adjust(&code, &w, &h);
	KUNIT_EXPECT_EQ(test, w, 1640);
}

/*
 * K.4 buffer ring: the WDMA takes over the address at frame end (r139: loaded
 * at FRAME_END it came too late in 10-25 % of cases, a whole frame went into
 * the already returned buffer). Hence advance at frame start.
 */
static void ring_start_behaelt_ersten(struct kunit *test)
{
	int a, b;
	struct gs101_csis_ring r = { .next = &a, .first = true };
	struct gs101_csis_ring_step s = gs101_csis_ring_fs(&r, &b);

	KUNIT_EXPECT_NULL(test, s.done);
	KUNIT_EXPECT_FALSE(test, s.take);
	KUNIT_EXPECT_FALSE(test, s.dropped);
	KUNIT_EXPECT_PTR_EQ(test, r.active, (void *)&a);
	KUNIT_EXPECT_PTR_EQ(test, r.next, (void *)&a);	/* first takeover uncertain */
	KUNIT_EXPECT_FALSE(test, r.first);
}

static void ring_zweites_fs_verwirft_startbild(struct kunit *test)
{
	int a, b;
	struct gs101_csis_ring r = { .active = &a, .next = &a };
	struct gs101_csis_ring_step s = gs101_csis_ring_fs(&r, &b);

	KUNIT_EXPECT_NULL(test, s.done);
	KUNIT_EXPECT_TRUE(test, s.dropped);
	KUNIT_EXPECT_TRUE(test, s.take);
	KUNIT_EXPECT_PTR_EQ(test, r.active, (void *)&a);
	KUNIT_EXPECT_PTR_EQ(test, r.next, (void *)&b);
}

static void ring_gibt_vorigen_ab(struct kunit *test)
{
	int a, b, c;
	struct gs101_csis_ring r = { .active = &a, .next = &b };
	struct gs101_csis_ring_step s = gs101_csis_ring_fs(&r, &c);

	KUNIT_EXPECT_PTR_EQ(test, s.done, (void *)&a);
	KUNIT_EXPECT_TRUE(test, s.take);
	KUNIT_EXPECT_FALSE(test, s.dropped);
	KUNIT_EXPECT_PTR_EQ(test, r.active, (void *)&b);
	KUNIT_EXPECT_PTR_EQ(test, r.next, (void *)&c);
}

/* Without a free buffer the next frame writes into the active one: drop this frame */
static void ring_ohne_freien_puffer(struct kunit *test)
{
	int a, b, c;
	struct gs101_csis_ring r = { .active = &a, .next = &b };
	struct gs101_csis_ring_step s = gs101_csis_ring_fs(&r, NULL);

	KUNIT_EXPECT_PTR_EQ(test, s.done, (void *)&a);
	KUNIT_EXPECT_FALSE(test, s.take);
	KUNIT_EXPECT_PTR_EQ(test, r.active, (void *)&b);
	KUNIT_EXPECT_PTR_EQ(test, r.next, (void *)&b);
	s = gs101_csis_ring_fs(&r, &c);
	KUNIT_EXPECT_NULL(test, s.done);
	KUNIT_EXPECT_TRUE(test, s.dropped);
	KUNIT_EXPECT_TRUE(test, s.take);
	s = gs101_csis_ring_fs(&r, NULL);
	KUNIT_EXPECT_PTR_EQ(test, s.done, (void *)&b);
}

/* Never return the buffer the DMA is writing to now or next */
static void ring_gibt_nie_dma_ziel_ab(struct kunit *test)
{
	int bufs[4];
	void *frei[4] = { &bufs[1], &bufs[2], &bufs[3], NULL };
	struct gs101_csis_ring r = { .next = &bufs[0], .first = true };
	unsigned int n = 3, i, abgaben = 0;

	for (i = 0; i < 200; i++) {
		void *f = (i % 7 == 3 || !n) ? NULL : frei[--n];
		struct gs101_csis_ring_step s = gs101_csis_ring_fs(&r, f);

		if (f && !s.take)
			frei[n++] = f;
		if (s.done) {
			KUNIT_ASSERT_PTR_NE(test, s.done, r.active);
			KUNIT_ASSERT_PTR_NE(test, s.done, r.next);
			frei[n++] = s.done;		/* app returns it immediately */
			abgaben++;
		}
		KUNIT_ASSERT_LE(test, n, 3U);
	}
	KUNIT_EXPECT_GT(test, abgaben, 150U);
}

/*
 * Security review K.4: the WDMA has no hardware limit (SysMMU in
 * bypass). Every buffer needs the guard zone, and the DMA dimensions must
 * match the video format the buffers are sized for.
 */
static void buf_size_mit_schutzzone(struct kunit *test)
{
	struct v4l2_pix_format pix = { .bytesperline = 2432, .sizeimage = 2432 * 1096 };

	KUNIT_EXPECT_EQ(test, gs101_csis_buf_size(&pix), 2432U * (1096 + GS101_CSIS_GUARD_LINES));
	KUNIT_EXPECT_EQ(test, GS101_CSIS_GUARD_LINES, 64);
}

/* K.6e: PD of the GN1 after the frame, densely packed as in the HAL (5080 at 4064) */
static void pd_bereich(struct kunit *test)
{
	struct v4l2_pix_format voll = { .width = 4080, .height = 3072, .bytesperline = 5104 };
	struct v4l2_pix_format bin = { .width = 2032, .height = 1536, .bytesperline = 2544 };

	KUNIT_EXPECT_EQ(test, gs101_csis_pd_stride(4064), 5080U);
	KUNIT_EXPECT_EQ(test, gs101_csis_pd_stride(2016), 2520U);
	KUNIT_EXPECT_EQ(test, gs101_csis_pd_offset(&voll), 5104U * 3072);
	KUNIT_EXPECT_EQ(test, gs101_csis_pd_sizeimage(&voll, 4064, 768), 5104U * 3072 + 5080 * 768);
	KUNIT_EXPECT_EQ(test, gs101_csis_pd_sizeimage(&bin, 2016, 384), 2544U * 1536 + 2520 * 384);
	KUNIT_EXPECT_EQ(test, gs101_csis_pd_sizeimage(&bin, 0, 0), 2544U * 1536);
	KUNIT_EXPECT_EQ(test, gs101_csis_pd_offset(&bin) % 256, 0U);
}

static void video_fmt_passt(struct kunit *test)
{
	struct v4l2_pix_format pix = {
		.width = 1936, .height = 1096, .pixelformat = V4L2_PIX_FMT_SRGGB10P,
		.bytesperline = 2432, .sizeimage = 2432 * 1096,
	};
	struct v4l2_mbus_framefmt mf = {
		.width = 1936, .height = 1096, .code = MEDIA_BUS_FMT_SRGGB10_1X10,
	};

	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), 0);
	mf.height = 1097;				/* eine Zeile zu viel */
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
	mf.height = 1095;
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
	mf.height = 1096;
	mf.width = 3280;
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
	mf.width = 1936;
	mf.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
	mf.code = MEDIA_BUS_FMT_SRGGB8_1X8;		/* not supported */
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
	mf.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	pix.sizeimage--;				/* Videoformat zu klein */
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
	pix.sizeimage++;
	pix.bytesperline = 2448;			/* wider lines, but no room for them */
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
	pix.sizeimage = 2448 * 1096;
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), 0);
	pix.bytesperline = 2440;			/* not aligned to 16 */
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
	pix.bytesperline = 2416;			/* shorter than the packed line */
	KUNIT_EXPECT_EQ(test, gs101_csis_video_fmt_check(&mf, &pix), -EPIPE);
}

static void video_stride(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_video_stride(4080, 0), 5104U);
	KUNIT_EXPECT_EQ(test, gs101_csis_video_stride(4080, 5100), 5104U);
	KUNIT_EXPECT_EQ(test, gs101_csis_video_stride(4080, 5120), 5120U);
	KUNIT_EXPECT_EQ(test, gs101_csis_video_stride(1640, 2304), 2304U);
	KUNIT_EXPECT_EQ(test, gs101_csis_video_stride(1640, 2100), 2112U);
	KUNIT_EXPECT_EQ(test, gs101_csis_video_stride(1640, U32_MAX), 2064U + SZ_4K);
}

static void mbus_gleich(struct kunit *test)
{
	struct v4l2_mbus_framefmt a = {
		.width = 1936, .height = 1096, .code = MEDIA_BUS_FMT_SRGGB10_1X10,
	};
	struct v4l2_mbus_framefmt b = a;

	b.field = V4L2_FIELD_NONE;			/* side fields do not count */
	KUNIT_EXPECT_TRUE(test, gs101_csis_mbus_same(&a, &b));
	b.height = 2464;
	KUNIT_EXPECT_FALSE(test, gs101_csis_mbus_same(&a, &b));
	b = a;
	b.width = 3280;
	KUNIT_EXPECT_FALSE(test, gs101_csis_mbus_same(&a, &b));
	b = a;
	b.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	KUNIT_EXPECT_FALSE(test, gs101_csis_mbus_same(&a, &b));
}

/*
 * CSIS bus clock (K.6c): ECT levels of the CAM domain, demand = max(pixel
 * rate/4, 99.5 % link burst/4). Device values: GN1 465, IMX386 233, IMX355 134 MHz.
 */
static void bus_stufen(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(1)->khz, 67000);
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(134000000)->khz, 134000);
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(134000001)->khz, 233000);
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(465000000)->khz, 465000);
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(900000000)->khz, 664000);
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(400000000)->parent, GS101_CSIS_BUS_SHARED1_DIV4);
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(400000000)->div, 0);
}

static void bus_bedarf(struct kunit *test)
{
	/* GN1 4080x3072@30: VT 1307,66 MP/s, C-PHY 3 Trios, Linkfrequenz 1357,824 MHz */
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(gs101_csis_bus_need(1307660000,
					1357824000, 3, true, 10))->khz, 465000);
	/* IMX386 4032x3016: VT 399,36 MP/s, D-PHY 4 Lanes 774,144 MHz */
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(gs101_csis_bus_need(399360000,
					774144000, 4, false, 10))->khz, 233000);
	/* IMX355 3280x2464: 4 Lanes 368,64 MHz */
	KUNIT_EXPECT_EQ(test, gs101_csis_bus_level(gs101_csis_bus_need(282624000,
					368640000, 4, false, 10))->khz, 134000);
}

static struct kunit_case gs101_csis_hw_cases[] = {
	KUNIT_CASE(bus_stufen),
	KUNIT_CASE(bus_bedarf),
	KUNIT_CASE(buf_size_mit_schutzzone),
	KUNIT_CASE(video_fmt_passt),
	KUNIT_CASE(video_stride),
	KUNIT_CASE(mbus_gleich),
	KUNIT_CASE(ring_start_behaelt_ersten),
	KUNIT_CASE(ring_zweites_fs_verwirft_startbild),
	KUNIT_CASE(ring_gibt_vorigen_ab),
	KUNIT_CASE(ring_ohne_freien_puffer),
	KUNIT_CASE(ring_gibt_nie_dma_ziel_ab),
	KUNIT_CASE(settle_tabelle),
	KUNIT_CASE(fmt_info_raw10),
	KUNIT_CASE(fmt_code_raw10),
	KUNIT_CASE(fmt_enum_raw10),
	KUNIT_CASE(fmt_adjust),
	KUNIT_CASE(cmu_user_mux),
	KUNIT_CASE(cmu_user_mux_osc),
	KUNIT_CASE(cmu_busp_div),
	KUNIT_CASE(route_link_ebuf_wdma),
	KUNIT_CASE(cmn_ctrl_vier_lanes),
	KUNIT_CASE(isp_config_raw10),
	KUNIT_CASE(ebuf_size),
	KUNIT_CASE(pd_bereich),
	KUNIT_CASE(dma_werte),
	KUNIT_CASE(isp_resol),
	KUNIT_CASE(phy_cmn_ctrl),
	KUNIT_CASE(dcphy_0504_vier_lanes),
	{ }
};

static struct kunit_suite gs101_csis_hw_suite = {
	.name = "gs101-csis-hw",
	.test_cases = gs101_csis_hw_cases,
};
kunit_test_suite(gs101_csis_hw_suite);

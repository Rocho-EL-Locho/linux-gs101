// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests of phase 5f without a device: video channel (gs101_vg.c),
 * window plan (gs101_plan.c) and clock demand (gs101_bts.c). The expected
 * values of the clock demand come from an independent calculation of
 * Android's formulas (plan 5f section 4.2).
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <kunit/test.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/string.h>
#include <drm/drm_atomic.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_colorop.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_plane.h>
#include <drm/drm_rect.h>

#include "gs101_bts.h"
#include "gs101_decon_seq.h"
#include "gs101_hw.h"
#include "gs101_plan.h"
#include "gs101_plane.h"
#include "gs101_regs.h"
#include "gs101_vg.h"

#define GS101_VMODEL_SIZE	0xa000

/* Registers of the channel or the windows as plain memory */
struct gs101_vmodel {
	u32 reg[GS101_RG_COUNT][GS101_VMODEL_SIZE / 4];
	struct gs101_seq_op ops[GS101_SEQ_MAX_OPS];	/* too large for the stack */
};

static struct gs101_vmodel *vmodel_new(struct kunit *test)
{
	struct gs101_vmodel *m = kunit_kzalloc(test, sizeof(*m), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, m);
	return m;
}

static u32 *vreg(struct gs101_vmodel *m, u8 rg, u16 off)
{
	return &m->reg[rg][off / 4];
}

static void vmodel_run(struct kunit *test, struct gs101_vmodel *m,
		       const struct gs101_seq_op *ops, int n)
{
	int i;

	KUNIT_ASSERT_GE(test, n, 0);
	for (i = 0; i < n; i++) {
		u32 *r;

		KUNIT_ASSERT_LT(test, ops[i].region, GS101_RG_COUNT);
		KUNIT_ASSERT_LT(test, ops[i].off, GS101_VMODEL_SIZE);
		KUNIT_ASSERT_LE(test, ops[i].kind, GS101_OP_RMW);
		r = vreg(m, ops[i].region, ops[i].off);
		*r = (*r & ~ops[i].mask) | (ops[i].val & ops[i].mask);
	}
}

/* 1080p from the video codec: pitch 1920, 1088 lines, chroma right behind */
static struct gs101_vg_frame vg_1080p(void)
{
	return (struct gs101_vg_frame) {
		.fmt = gs101_vg_format(DRM_FORMAT_NV12),
		.addr_y = 0x90000000, .addr_c = 0x901FE000,
		.pitch_y = 1920, .pitch_c = 1920, .buf_h = 1080,
		.src_w = 1920, .src_h = 1080,
		.dst_x = 0, .dst_y = 896, .dst_w = 1080, .dst_h = 608,
	};
}

static int vg_check(const struct gs101_vg_frame *f)
{
	const char *why;
	int ret = gs101_vg_check(f, GS101_MODE_W, GS101_MODE_H, &why);

	return ret && !why ? 1 : ret;	/* an error needs a reason */
}

static void gs101_test_vg_format(struct kunit *test)
{
	const struct gs101_vg_fmt *f = gs101_vg_format(DRM_FORMAT_NV12);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_EXPECT_EQ(test, f->dma_fmt, 25);
	KUNIT_EXPECT_EQ(test, f->dpp_fmt, 2);
	KUNIT_EXPECT_EQ(test, f->bpp, 12);
	f = gs101_vg_format(DRM_FORMAT_NV21);
	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_EXPECT_EQ(test, f->dma_fmt, 24);
	f = gs101_vg_format(DRM_FORMAT_P010);
	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_EXPECT_EQ(test, f->dma_fmt, 29);
	KUNIT_EXPECT_EQ(test, f->cpp, 2);
	KUNIT_EXPECT_NULL(test, gs101_vg_format(DRM_FORMAT_XRGB8888));
	KUNIT_EXPECT_NULL(test, gs101_vg_format(DRM_FORMAT_NV16));

	KUNIT_EXPECT_EQ(test, gs101_vg_csc(DRM_COLOR_YCBCR_BT601,
					   DRM_COLOR_YCBCR_LIMITED_RANGE), 0x0U);
	KUNIT_EXPECT_EQ(test, gs101_vg_csc(DRM_COLOR_YCBCR_BT709,
					   DRM_COLOR_YCBCR_LIMITED_RANGE), 0x4U);
	KUNIT_EXPECT_EQ(test, gs101_vg_csc(DRM_COLOR_YCBCR_BT709,
					   DRM_COLOR_YCBCR_FULL_RANGE), 0x6U);
	KUNIT_EXPECT_EQ(test, gs101_vg_csc(DRM_COLOR_YCBCR_BT2020,
					   DRM_COLOR_YCBCR_LIMITED_RANGE), 0x8U);

	/* enum dpp_rotate as Android's driver fills it */
	KUNIT_EXPECT_EQ(test, gs101_vg_rot_android(DRM_MODE_ROTATE_0), 0);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot_android(DRM_MODE_ROTATE_90), 4);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot_android(DRM_MODE_ROTATE_180), 3);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot_android(DRM_MODE_ROTATE_270), 7);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot_android(DRM_MODE_ROTATE_0 | DRM_MODE_REFLECT_X), 1);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot_android(DRM_MODE_ROTATE_90 | DRM_MODE_REFLECT_Y), 6);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot_android(DRM_MODE_ROTATE_270 | DRM_MODE_REFLECT_X), 6);
}

/* Where the hardware shows pixel (@x, @y) of a @w x @h picture (measured 2026-12-22) */
static struct drm_rect vg_hw_pixel(u8 rot, int x, int y, int w, int h)
{
	if (rot & GS101_VG_ROT) {	/* clockwise */
		int old = x;

		x = h - 1 - y;
		y = old;
		swap(w, h);
	}
	if (rot & GS101_VG_XFLIP)
		y = h - 1 - y;
	if (rot & GS101_VG_YFLIP)
		x = w - 1 - x;
	return DRM_RECT_INIT(x, y, 1, 1);
}

/* All 16 values of the property against what the DRM core means by them */
static void gs101_test_vg_rot(struct kunit *test)
{
	static const unsigned int turns[] = {
		DRM_MODE_ROTATE_0, DRM_MODE_ROTATE_90, DRM_MODE_ROTATE_180, DRM_MODE_ROTATE_270
	};
	const int w = 5, h = 3;

	for (unsigned int i = 0; i < 4 * ARRAY_SIZE(turns); i++) {
		unsigned int r = turns[i / 4] | (i & 1 ? DRM_MODE_REFLECT_X : 0) |
				 (i & 2 ? DRM_MODE_REFLECT_Y : 0);

		KUNIT_EXPECT_EQ(test, !!(gs101_vg_rot(r) & GS101_VG_ROT),
				drm_rotation_90_or_270(r));
		for (int n = 0; n < w * h; n++) {
			struct drm_rect want = DRM_RECT_INIT(n % w, n / w, 1, 1);
			struct drm_rect is = vg_hw_pixel(gs101_vg_rot(r), n % w, n / w, w, h);

			drm_rect_rotate(&want, w, h, r);
			KUNIT_EXPECT_TRUE_MSG(test, drm_rect_equals(&want, &is),
					      "rotation 0x%x: " DRM_RECT_FMT " instead of "
					      DRM_RECT_FMT, r, DRM_RECT_ARG(&is),
					      DRM_RECT_ARG(&want));
		}
	}

	/* the values seen right on the phone with vg_drehung=2 */
	KUNIT_EXPECT_EQ(test, gs101_vg_rot(DRM_MODE_ROTATE_0), 0);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot(DRM_MODE_ROTATE_90), 7);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot(DRM_MODE_ROTATE_180), 3);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot(DRM_MODE_ROTATE_270), 4);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot(DRM_MODE_ROTATE_90 | DRM_MODE_REFLECT_X), 6);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot(DRM_MODE_ROTATE_90 | DRM_MODE_REFLECT_Y), 5);
	/* and the two that were shown the other way round */
	KUNIT_EXPECT_EQ(test, gs101_vg_rot(DRM_MODE_ROTATE_0 | DRM_MODE_REFLECT_X), 2);
	KUNIT_EXPECT_EQ(test, gs101_vg_rot(DRM_MODE_ROTATE_0 | DRM_MODE_REFLECT_Y), 1);
}

static void gs101_test_vg_check(struct kunit *test)
{
	struct gs101_vg_frame f = vg_1080p();

	KUNIT_EXPECT_EQ(test, vg_check(&f), 0);
	KUNIT_EXPECT_TRUE(test, gs101_vg_is_scaled(&f));

#define VG_BAD(...) do {						\
		f = vg_1080p();						\
		__VA_ARGS__;						\
		KUNIT_EXPECT_EQ_MSG(test, vg_check(&f), -EINVAL, #__VA_ARGS__); \
	} while (0)
#define VG_GOOD(...) do {						\
		f = vg_1080p();						\
		__VA_ARGS__;						\
		KUNIT_EXPECT_EQ_MSG(test, vg_check(&f), 0, #__VA_ARGS__); \
	} while (0)

	VG_BAD(f.fmt = NULL);
	VG_BAD(f.pitch_c = 1984);
	VG_GOOD(f.pitch_y = f.pitch_c = 2048);
	VG_BAD(f.pitch_y = f.pitch_c = 1921);
	VG_BAD(f.pitch_y = f.pitch_c = 1856);		/* narrower than the source */
	VG_BAD(f.src_w = 1919);
	VG_BAD(f.src_x = 1; f.src_w = 1918);
	VG_GOOD(f.src_x = 2; f.src_w = 1918);
	VG_BAD(f.src_x = 2);				/* beyond the buffer */
	VG_BAD(f.src_y = 2);
	VG_BAD(f.buf_h = 1081);
	VG_BAD(f.src_w = 30; f.src_h = 32; f.dst_w = 100; f.dst_h = 100);
	VG_GOOD(f.src_w = 32; f.src_h = 32; f.dst_w = 100; f.dst_h = 100);
	VG_BAD(f.dst_x = -1);
	VG_BAD(f.dst_x = 1);				/* 1081 > 1080 */
	VG_BAD(f.dst_y = 1793);
	VG_GOOD(f.dst_y = 1792);
	VG_GOOD(f.dst_w = 480; f.dst_h = 270);		/* exactly 1/4 */
	VG_BAD(f.dst_w = 479; f.dst_h = 270);
	VG_BAD(f.dst_w = 480; f.dst_h = 269);
	VG_BAD(f.dst_w = 1080; f.dst_h = 15);
	VG_GOOD(f.src_w = 136; f.src_h = 300; f.dst_y = 0; f.dst_w = 1080; f.dst_h = 2400);
	VG_BAD(f.src_w = 134; f.src_h = 300; f.dst_y = 0; f.dst_w = 1080; f.dst_h = 2400);
	VG_BAD(f.src_w = 136; f.src_h = 298; f.dst_y = 0; f.dst_w = 1080; f.dst_h = 2400);
	VG_BAD(f.addr_y = 0);
	VG_BAD(f.addr_y = 0xFFFFF000);
	VG_BAD(f.addr_c = 0x100000000ULL);
	VG_BAD(f.addr_y += 8);
	VG_BAD(f.addr_c += 2);
	VG_GOOD(f.addr_y += 16; f.addr_c += 16);

	/* 90 degrees: the scaling limits apply to the turned source */
	VG_GOOD(f.rot = GS101_VG_ROT; f.dst_y = 240; f.dst_h = 1920);
	f = vg_1080p();
	f.rot = GS101_VG_ROT;
	f.pitch_y = 3840;
	f.pitch_c = 3840;
	f.addr_c = 0x91000000;
	f.buf_h = 2160;
	f.src_w = 3840;
	f.src_h = 2160;
	f.dst_y = 240;
	f.dst_h = 1920;
	KUNIT_EXPECT_EQ(test, vg_check(&f), 0);
	f.buf_h = 2176;
	f.src_h = 2162;
	KUNIT_EXPECT_EQ(test, vg_check(&f), -EINVAL);	/* line buffer of the rotator */
	f.rot = 0;
	KUNIT_EXPECT_EQ(test, vg_check(&f), 0);
#undef VG_BAD
#undef VG_GOOD
}

/* 1080p at @dst as drm_atomic_helper_check_plane_state() clips it to the screen */
static struct gs101_vg_frame vg_clipped(unsigned int rotation, struct drm_rect dst)
{
	const struct drm_rect screen = DRM_RECT_INIT(0, 0, GS101_MODE_W, GS101_MODE_H);
	struct drm_rect src = DRM_RECT_INIT(0, 0, 1920 << 16, 1080 << 16);
	struct gs101_vg_frame f = vg_1080p();

	drm_rect_rotate(&src, 1920 << 16, 1080 << 16, rotation);
	drm_rect_clip_scaled(&src, &dst, &screen);
	drm_rect_rotate_inv(&src, 1920 << 16, 1080 << 16, rotation);
	src = gs101_vg_src(&src);
	f.src_x = src.x1;
	f.src_y = src.y1;
	f.src_w = drm_rect_width(&src);
	f.src_h = drm_rect_height(&src);
	f.dst_x = dst.x1;
	f.dst_y = dst.y1;
	f.dst_w = drm_rect_width(&dst);
	f.dst_h = drm_rect_height(&dst);
	f.rot = gs101_vg_rot(rotation);
	return f;
}

/*
 * Plasma with a scale of 2.75: the screen is 393 wide there, which makes 1081
 * pixels again, one too many.
 */
static void gs101_test_vg_clip(struct kunit *test)
{
	static const struct {
		unsigned int rotation;
		struct drm_rect dst;
		u32 x, y, w, h;		/* source */
	} c[] = {
		{ DRM_MODE_ROTATE_0, DRM_RECT_INIT(0, 896, 1080, 608), 0, 0, 1920, 1080 },
		{ DRM_MODE_ROTATE_0, DRM_RECT_INIT(0, 896, 1081, 608), 0, 0, 1918, 1080 },
		{ DRM_MODE_ROTATE_0, DRM_RECT_INIT(-1, 896, 1081, 608), 2, 0, 1918, 1080 },
		{ DRM_MODE_ROTATE_180, DRM_RECT_INIT(0, 896, 1081, 608), 2, 0, 1918, 1080 },
		/* landscape: the short side of the picture is clipped */
		{ DRM_MODE_ROTATE_90, DRM_RECT_INIT(0, 239, 1081, 1922), 0, 0, 1920, 1078 },
		{ DRM_MODE_ROTATE_90, DRM_RECT_INIT(-1, 239, 1081, 1922), 0, 0, 1920, 1080 },
		{ DRM_MODE_ROTATE_270, DRM_RECT_INIT(0, 239, 1081, 1922), 0, 0, 1920, 1080 },
		{ DRM_MODE_ROTATE_270, DRM_RECT_INIT(-1, 239, 1081, 1922), 0, 0, 1920, 1078 },
		/* both sides */
		{ DRM_MODE_ROTATE_90, DRM_RECT_INIT(0, 0, 1081, 2401), 0, 0, 1920, 1078 },
		/* only half of it on the screen */
		{ DRM_MODE_ROTATE_0, DRM_RECT_INIT(-541, 0, 1081, 608), 960, 0, 960, 1080 },
	};
	static const struct {
		int x1, x2;		/* 16.16 */
		int x, w;
	} r[] = {
		{ 0, 100 << 16, 0, 100 },
		{ 1 << 16, 101 << 16, 2, 98 },
		{ 0xffff, 101 << 16, 0, 100 },
		{ 0x10000 + 1, 102 << 16, 2, 100 },
		{ 0, (99 << 16) + 6553, 0, 98 },
		{ 0, (99 << 16) + 6554, 0, 100 },
		{ 1 << 16, 2 << 16, 2, 0 },
		{ 3 << 16, 3 << 16, 4, 0 },
	};
	struct gs101_vg_frame f;
	struct drm_rect src;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(c); i++) {
		f = vg_clipped(c[i].rotation, c[i].dst);
		KUNIT_EXPECT_EQ_MSG(test, f.src_x, c[i].x, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, f.src_y, c[i].y, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, f.src_w, c[i].w, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, f.src_h, c[i].h, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, vg_check(&f), 0, "case %u", i);
	}

	for (i = 0; i < ARRAY_SIZE(r); i++) {
		src = (struct drm_rect) { r[i].x1, r[i].x1, r[i].x2, r[i].x2 };
		src = gs101_vg_src(&src);
		KUNIT_EXPECT_EQ_MSG(test, src.x1, r[i].x, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, src.y1, r[i].x, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, drm_rect_width(&src), r[i].w, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, drm_rect_height(&src), r[i].w, "case %u", i);
	}

	/* the limits hold for the rounded source: 135 -> 1080 becomes 134 -> 1080 */
	src = (struct drm_rect) { 0, 0, 135 << 16, 300 << 16 };
	src = gs101_vg_src(&src);
	f = vg_1080p();
	f.src_w = drm_rect_width(&src);
	f.src_h = drm_rect_height(&src);
	f.dst_y = 0;
	f.dst_h = GS101_MODE_H;
	KUNIT_EXPECT_EQ(test, vg_check(&f), -EINVAL);
}

static void gs101_test_vg_scaler(struct kunit *test)
{
	struct gs101_vg_frame f = vg_1080p();
	unsigned int i, k, set;
	unsigned long *seen;
	u16 off;
	u32 val;

	KUNIT_EXPECT_EQ(test, gs101_vg_h_ratio(&f), 0x1C71C7U);	/* 1920/1080 */
	KUNIT_EXPECT_EQ(test, gs101_vg_v_ratio(&f), 0x1C6BCAU);	/* 1080/608 */
	f.rot = GS101_VG_ROT;
	f.dst_h = 1920;
	KUNIT_EXPECT_EQ(test, gs101_vg_h_ratio(&f), 1U << 20);
	KUNIT_EXPECT_EQ(test, gs101_vg_v_ratio(&f), 1U << 20);
	KUNIT_EXPECT_FALSE(test, gs101_vg_is_scaled(&f));

	KUNIT_EXPECT_EQ(test, gs101_vg_coef_set(1U << 17), 0U);
	KUNIT_EXPECT_EQ(test, gs101_vg_coef_set(1U << 20), 0U);
	KUNIT_EXPECT_EQ(test, gs101_vg_coef_set((1U << 20) + 1), 1U);
	KUNIT_EXPECT_EQ(test, gs101_vg_coef_set((1U << 20) * 8 / 7), 1U);
	KUNIT_EXPECT_EQ(test, gs101_vg_coef_set(0x1C71C7), 4U);	/* 8:4.5 */
	KUNIT_EXPECT_EQ(test, gs101_vg_coef_set((1U << 20) * 8 / 3), 5U);
	KUNIT_EXPECT_EQ(test, gs101_vg_coef_set((1U << 20) * 8 / 3 + 1), 6U);
	KUNIT_EXPECT_EQ(test, gs101_vg_coef_set(1U << 22), 6U);

	/* every register 0x210-0x56C once, the taps of a phase add up to 512 */
	seen = kunit_kcalloc(test, BITS_TO_LONGS(0x1000 / 4), sizeof(long), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, seen);
	for (set = 0; set < 7; set++) {
		int h[9] = { 0 }, v[9] = { 0 };

		memset(seen, 0, BITS_TO_LONGS(0x1000 / 4) * sizeof(long));
		for (i = 0; i < GS101_VG_COEFS; i++) {
			gs101_vg_coef(i, set, set, &off, &val);
			KUNIT_ASSERT_GE(test, off, 0x210);
			KUNIT_ASSERT_LE(test, off, 0x56C);
			KUNIT_EXPECT_FALSE(test, test_and_set_bit(off / 4, seen));
			if (off >= 0x3C0)
				continue;	/* chroma */
			k = (off < 0x2A0 ? off - 0x210 : off - 0x2A0) % 0x24 / 4;
			if (off < 0x2A0)
				v[k] += (s32)val;
			else
				h[k] += (s32)val;
		}
		for (k = 0; k < 9; k++) {
			KUNIT_EXPECT_EQ_MSG(test, h[k], 512, "h %u/%u", set, k);
			KUNIT_EXPECT_EQ_MSG(test, v[k], 512, "v %u/%u", set, k);
		}
	}
	/* sign-extended without a mask, as the CAL writes them */
	gs101_vg_coef(16, 0, 0, &off, &val);
	KUNIT_EXPECT_EQ(test, off, 0x2A4);
	KUNIT_EXPECT_EQ(test, val, 0xFFFFFFFEU);
}

static void gs101_test_vg_commit(struct kunit *test)
{
	struct gs101_vg_frame f = vg_1080p();
	struct gs101_vmodel *m = vmodel_new(test);
	struct gs101_seq_op *ops = m->ops;

	*vreg(m, GS101_RG_DMA, RDMA_IRQ) = 0xDEADBEEF;
	*vreg(m, GS101_RG_DMA, RDMA_IN_CTRL_0) = 0xDEADBEEF;
	vmodel_run(test, m, ops, gs101_vg_init_seq(ops, GS101_SEQ_MAX_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_IRQ), 0x07FB0001U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_IN_CTRL_0), 0xFF400000U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_QOS_LUT_LOW), 0x44444444U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_COM_IRQ_CON), 1U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_COM_IRQ_MASK), 0U);

	f.src_x = 16;
	f.src_y = 8;
	f.src_w = 1888;
	f.src_h = 1062;
	f.csc = gs101_vg_csc(DRM_COLOR_YCBCR_BT709, DRM_COLOR_YCBCR_LIMITED_RANGE);
	vmodel_run(test, m, ops, gs101_vg_commit_seq(&f, ops, GS101_VG_COMMIT_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_IN_CTRL_0), 0xFF401900U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_SRC_OFFSET), 8U << 16 | 16);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_SRC_SIZE), 1080U << 16 | 1920);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_IMG_SIZE), 1062U << 16 | 1888);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_COM_IMG_SIZE), 1062U << 16 | 1888);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_SCL_SCALED_IMG_SIZE),
			608U << 16 | 1080);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_BASEADDR_Y8), 0x90000000U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_BASEADDR_C8), 0x901FE000U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_COM_IO_CON), 2U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_COM_CSC_CON), 4U);

	/* turned by 90 degrees: only the DPP side swaps width and height */
	f = vg_1080p();
	f.rot = GS101_VG_ROT;
	f.dst_h = 1920;
	vmodel_run(test, m, ops, gs101_vg_commit_seq(&f, ops, GS101_VG_COMMIT_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_IN_CTRL_0), 0xFF401940U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_IMG_SIZE), 1080U << 16 | 1920);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_COM_IMG_SIZE), 1920U << 16 | 1080);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_SCL_MAIN_H_RATIO), 1U << 20);

	/* P010: width in pixels, 10 bit */
	f = vg_1080p();
	f.fmt = gs101_vg_format(DRM_FORMAT_P010);
	f.pitch_y = 3840;
	f.pitch_c = 3840;
	vmodel_run(test, m, ops, gs101_vg_commit_seq(&f, ops, GS101_VG_COMMIT_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_SRC_SIZE), 1080U << 16 | 1920);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_IN_CTRL_0), 0xFF401D00U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_COM_IO_CON), 0x43U);

	/* off while the DECON keeps running: masked, no reset */
	vmodel_run(test, m, ops, gs101_vg_idle_seq(ops, GS101_SEQ_MAX_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_IRQ), 0x07FB0FF7U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DPP, DPP_COM_IRQ_MASK), 3U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DMA, RDMA_ENABLE) & IDMA_SRESET, 0U);

	KUNIT_EXPECT_EQ(test, gs101_vg_commit_seq(&f, ops, 3), -E2BIG);
	KUNIT_EXPECT_EQ(test, gs101_vg_init_seq(ops, 3), -E2BIG);
	KUNIT_EXPECT_EQ(test, gs101_vg_init_seq(ops, 12), -E2BIG);
}

/* Surface (XRGB unless told otherwise) and video below or above it */
static void plan_planes(struct gs101_plan_plane *p)
{
	p[0] = (struct gs101_plan_plane) {
		.visible = true, .zpos = 0, .alpha = DRM_BLEND_ALPHA_OPAQUE,
		.blend = DRM_MODE_BLEND_PREMULTI, .w = GS101_MODE_W, .h = GS101_MODE_H,
	};
	p[1] = (struct gs101_plan_plane) {
		.visible = true, .yuv = true, .zpos = 1, .alpha = DRM_BLEND_ALPHA_OPAQUE,
		.blend = DRM_MODE_BLEND_PREMULTI, .y = 896, .w = 1080, .h = 608,
	};
}

static int plan(const struct gs101_plan_plane *p, struct gs101_plan *out)
{
	const char *why;
	int ret = gs101_plan_make(p, GS101_MODE_W, GS101_MODE_H, out, &why);

	return ret && !why ? 1 : ret;
}

static void gs101_test_vg_fault(struct kunit *test)
{
	const u32 y = 0x90000000, c = 0x901FE000, size = 1088U << 16 | 1920;
	const u32 nv12 = 0xFF400000 | IDMA_IMG_FORMAT(IDMA_IMG_FORMAT_NV12);
	const u32 p010 = 0xFF400000 | IDMA_IMG_FORMAT(IDMA_IMG_FORMAT_YUV420_P010);

	KUNIT_EXPECT_NULL(test, gs101_vg_fault_plane(y - 1, y, c, size, nv12));
	KUNIT_EXPECT_STREQ(test, gs101_vg_fault_plane(y, y, c, size, nv12), "Luma");
	KUNIT_EXPECT_STREQ(test, gs101_vg_fault_plane(c - 1, y, c, size, nv12), "Luma");
	KUNIT_EXPECT_STREQ(test, gs101_vg_fault_plane(c, y, c, size, nv12), "Chroma");
	KUNIT_EXPECT_STREQ(test, gs101_vg_fault_plane(c + 1920 * 544 - 1, y, c, size, nv12),
			   "Chroma");
	KUNIT_EXPECT_NULL(test, gs101_vg_fault_plane(c + 1920 * 544, y, c, size, nv12));
	/* two bytes per sample, width in samples */
	KUNIT_EXPECT_STREQ(test, gs101_vg_fault_plane(y + 3840 * 1088 - 1, y, y + 3840 * 1088,
						      size, p010), "Luma");
	KUNIT_EXPECT_STREQ(test, gs101_vg_fault_plane(y + 3840 * 1088, y, y + 3840 * 1088,
						      size, p010), "Chroma");
	/* after a reset both addresses are 0 */
	KUNIT_EXPECT_NULL(test, gs101_vg_fault_plane(0, 0, 0, size, nv12));
}

/* The surface alone: exactly what the init sequence and the bootloader have */
static void gs101_test_plan_alone(struct kunit *test)
{
	struct gs101_vmodel *a = vmodel_new(test), *b = vmodel_new(test);
	struct gs101_seq_op *ops = a->ops;
	struct gs101_plan_plane p[GS101_PLANES];
	struct gs101_plan pl, def;
	unsigned int i, w;

	gs101_plan_default(&def);
	for (i = 0; i < 4; i++) {
		plan_planes(p);
		p[1].visible = false;
		p[0].has_alpha = i & 1;
		p[0].blend = i & 2 ? DRM_MODE_BLEND_PREMULTI : DRM_MODE_BLEND_PIXEL_NONE;
		KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
		KUNIT_EXPECT_TRUE(test, gs101_plan_same_windows(&pl, &def));
		KUNIT_EXPECT_EQ(test, pl.channels, BIT(GS101_CH_UI));
		KUNIT_EXPECT_EQ(test, pl.plane_ch[0], GS101_CH_UI);
		KUNIT_EXPECT_EQ(test, pl.plane_ch[1], -1);
	}

	/* the default plan written = the windows after the init sequence */
	vmodel_run(test, a, ops, gs101_plan_seq(&def, ops, GS101_PLAN_OPS));
	i = gs101_decon_init_seq(ops, GS101_SEQ_MAX_OPS);
	KUNIT_ASSERT_GT(test, (int)i, 0);
	for (w = 0; w < i; w++)
		if (ops[w].region == GS101_RG_WIN || ops[w].region == GS101_RG_WINCON)
			*vreg(b, ops[w].region, ops[w].off) = ops[w].val;
	KUNIT_EXPECT_MEMEQ(test, a->reg[GS101_RG_WIN], b->reg[GS101_RG_WIN], 0x6000);
	KUNIT_EXPECT_MEMEQ(test, a->reg[GS101_RG_WINCON], b->reg[GS101_RG_WINCON], 0x6000);

	/* no plane at all: rejected (Android puts a black colour window there) */
	p[0].visible = false;
	KUNIT_EXPECT_EQ(test, plan(p, &pl), -EINVAL);
}

static void gs101_test_plan_two(struct kunit *test)
{
	struct gs101_vmodel *m = vmodel_new(test);
	struct gs101_seq_op *ops = m->ops;
	struct gs101_plan_plane p[GS101_PLANES], tmp;
	struct gs101_plan pl, pl2;

	/* overlay: video on top, opaque without its own alpha */
	plan_planes(p);
	KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
	KUNIT_EXPECT_EQ(test, pl.channels, 3);
	KUNIT_EXPECT_EQ(test, pl.win[0].ch, GS101_CH_VG);
	KUNIT_EXPECT_EQ(test, pl.win[0].start, 896U << 16);
	KUNIT_EXPECT_EQ(test, pl.win[0].end, 1503U << 16 | 1079);
	KUNIT_EXPECT_EQ(test, pl.win[0].func0, 0x00FF0D02U);
	KUNIT_EXPECT_EQ(test, pl.win[0].func1, 0x060B060BU);
	KUNIT_EXPECT_EQ(test, pl.win[1].ch, GS101_CH_UI);
	KUNIT_EXPECT_EQ(test, pl.win[1].func0, 0x00FF0D02U);
	KUNIT_EXPECT_EQ(test, pl.win[1].func1, 0x06000600U);

	/* underlay: surface with a hole on top, video at the bottom */
	p[0].zpos = 2;
	p[0].has_alpha = true;
	KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
	KUNIT_EXPECT_EQ(test, pl.win[0].ch, GS101_CH_UI);
	KUNIT_EXPECT_EQ(test, pl.win[0].func1, 0x060B060BU);
	KUNIT_EXPECT_EQ(test, pl.win[1].ch, GS101_CH_VG);
	KUNIT_EXPECT_EQ(test, pl.win[1].func1, 0x06000600U);
	KUNIT_EXPECT_EQ(test, pl.plane_ch[0], GS101_CH_UI);
	KUNIT_EXPECT_EQ(test, pl.plane_ch[1], GS101_CH_VG);

	vmodel_run(test, m, ops, gs101_plan_seq(&pl, ops, GS101_SEQ_MAX_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WINCON, 0x5000), 0x01U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WINCON, 0x4000), 0x11U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WIN, 0x400C), 896U << 16);

	/* swapped DRM planes, same picture: the windows do not change */
	tmp = p[0];
	p[0] = p[1];
	p[1] = tmp;
	KUNIT_ASSERT_EQ(test, plan(p, &pl2), 0);
	KUNIT_EXPECT_TRUE(test, gs101_plan_same_windows(&pl, &pl2));
	KUNIT_EXPECT_EQ(test, pl2.plane_ch[0], GS101_CH_VG);

	/* video alone: window 5, the surface channel is free */
	p[1].visible = false;
	KUNIT_ASSERT_EQ(test, plan(p, &pl2), 0);
	KUNIT_EXPECT_EQ(test, pl2.channels, BIT(GS101_CH_VG));
	KUNIT_EXPECT_FALSE(test, gs101_plan_same_windows(&pl, &pl2));
	vmodel_run(test, m, ops, gs101_plan_seq(&pl2, ops, GS101_SEQ_MAX_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WINCON, 0x5000), 0x11U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WINCON, 0x4000), 0U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WIN, 0x5008), 0x06000600U);
}

static void gs101_test_win_test(struct kunit *test)
{
	struct gs101_vmodel *m = vmodel_new(test);
	struct gs101_seq_op *ops = m->ops;
	struct gs101_plan_plane p[GS101_PLANES];
	struct gs101_plan pl, def;
	struct gs101_win_test t;

	gs101_plan_default(&def);
	pl = def;
	KUNIT_ASSERT_EQ(test, gs101_win_test_parse("off\n", &t), 0);
	KUNIT_EXPECT_FALSE(test, gs101_win_test_apply(&t, &pl));
	KUNIT_EXPECT_TRUE(test, gs101_plan_same_windows(&pl, &def));

	KUNIT_ASSERT_EQ(test, gs101_win_test_parse("user\n", &t), 0);
	KUNIT_EXPECT_TRUE(test, gs101_win_test_apply(&t, &pl));
	KUNIT_EXPECT_EQ(test, pl.win[0].func0, 0x00FF0D02U);
	KUNIT_EXPECT_EQ(test, pl.win[0].func1, 0x06000600U);
	KUNIT_EXPECT_FALSE(test, pl.win[1].on);

	/* colour below: window 4, no channel of its own to be set up */
	pl = def;
	KUNIT_ASSERT_EQ(test, gs101_win_test_parse("below 100 200 300 400 12ab34\n", &t), 0);
	KUNIT_EXPECT_TRUE(test, gs101_win_test_apply(&t, &pl));
	KUNIT_EXPECT_EQ(test, pl.channels, BIT(GS101_CH_UI));
	vmodel_run(test, m, ops, gs101_plan_seq(&pl, ops, GS101_PLAN_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WINCON, 0x5000), 0x01U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WIN, 0x5008), 0x060B060BU);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WINCON, 0x4000), 0x13U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WIN, 0x4008), 0x06000600U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WIN, 0x400C), 200U << 16 | 100);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WIN, 0x4010), 599U << 16 | 399);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WIN, 0x4014), 0x00FF0012U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WIN, 0x4018), 0x00AB0034U);

	/* colour on top: the surface moves to window 4 */
	pl = def;
	KUNIT_ASSERT_EQ(test, gs101_win_test_parse("above 0 0 1080 2400 0", &t), 0);
	KUNIT_EXPECT_TRUE(test, gs101_win_test_apply(&t, &pl));
	vmodel_run(test, m, ops, gs101_plan_seq(&pl, ops, GS101_PLAN_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WINCON, 0x5000), 0x13U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_WINCON, 0x4000), 0x01U);

	/* with two planes in use there is no window for it */
	plan_planes(p);
	KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
	KUNIT_EXPECT_FALSE(test, gs101_win_test_apply(&t, &pl));

	KUNIT_EXPECT_EQ(test, gs101_win_test_parse("", &t), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_win_test_parse("above", &t), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_win_test_parse("off 1", &t), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_win_test_parse("above 1 0 1080 2400 0", &t), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_win_test_parse("above 0 0 1 0 0", &t), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_win_test_parse("above 0 0 1 1 1000000", &t), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_win_test_parse("above 0 0 1 1 0 9", &t), -EINVAL);
}

/* A video channel that cannot be set up costs the video, not the frame */
static void gs101_test_plan_drop(struct kunit *test)
{
	struct gs101_plan_plane p[GS101_PLANES] = {
		{ .visible = true, .has_alpha = true, .zpos = 1, .alpha = DRM_BLEND_ALPHA_OPAQUE,
		  .blend = DRM_MODE_BLEND_PREMULTI, .w = GS101_MODE_W, .h = GS101_MODE_H },
		{ .visible = true, .yuv = true, .alpha = DRM_BLEND_ALPHA_OPAQUE,
		  .y = 896, .w = 1080, .h = 608 },
	};
	struct gs101_plan plan, before;
	const char *why;

	KUNIT_ASSERT_EQ(test, gs101_plan_make(p, GS101_MODE_W, GS101_MODE_H, &plan, &why), 0);
	KUNIT_EXPECT_TRUE(test, gs101_plan_drop(&plan, GS101_CH_VG));
	KUNIT_EXPECT_EQ(test, plan.channels, BIT(GS101_CH_UI));
	KUNIT_EXPECT_TRUE(test, plan.win[0].on);
	KUNIT_EXPECT_FALSE(test, plan.win[1].on);
	KUNIT_EXPECT_EQ(test, plan.plane_ch[0], GS101_CH_UI);
	KUNIT_EXPECT_EQ(test, plan.plane_ch[1], -1);

	/* the video alone: nothing would be left */
	p[0].visible = false;
	KUNIT_ASSERT_EQ(test, gs101_plan_make(p, GS101_MODE_W, GS101_MODE_H, &plan, &why), 0);
	before = plan;
	KUNIT_EXPECT_FALSE(test, gs101_plan_drop(&plan, GS101_CH_VG));
	KUNIT_EXPECT_TRUE(test, gs101_plan_same_windows(&plan, &before));
}

static void gs101_test_plan_limits(struct kunit *test)
{
	struct gs101_plan_plane p[GS101_PLANES];
	struct gs101_plan pl;

	/* one channel per format class */
	plan_planes(p);
	p[1].yuv = false;
	KUNIT_EXPECT_EQ(test, plan(p, &pl), -EINVAL);
	p[0].yuv = true;
	p[1].yuv = true;
	KUNIT_EXPECT_EQ(test, plan(p, &pl), -EINVAL);

	/* same zpos: the higher index lies on top */
	plan_planes(p);
	p[1].zpos = 0;
	KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
	KUNIT_EXPECT_EQ(test, pl.win[0].ch, GS101_CH_VG);

	plan_planes(p);
	p[1].y = GS101_MODE_H - 607;
	KUNIT_EXPECT_EQ(test, plan(p, &pl), -EINVAL);

	/* plane alpha: half-transparent surface over the video */
	plan_planes(p);
	p[0].zpos = 2;
	p[0].has_alpha = true;
	p[0].alpha = 0x8000;
	KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
	KUNIT_EXPECT_EQ(test, pl.win[0].func0, 0x00800D02U);
	KUNIT_EXPECT_EQ(test, pl.win[0].func1, 0x060B060BU);
	p[0].blend = DRM_MODE_BLEND_COVERAGE;
	KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
	KUNIT_EXPECT_EQ(test, pl.win[0].func1, 0x0A0B0A0BU);
	/* "none" ignores the pixel alpha, the hardware cannot with plane alpha */
	p[0].blend = DRM_MODE_BLEND_PIXEL_NONE;
	KUNIT_EXPECT_EQ(test, plan(p, &pl), -EINVAL);
	p[0].has_alpha = false;
	KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
	KUNIT_EXPECT_EQ(test, pl.win[0].func1, 0x060B060BU);
	p[0].has_alpha = true;
	p[0].alpha = DRM_BLEND_ALPHA_OPAQUE;
	KUNIT_ASSERT_EQ(test, plan(p, &pl), 0);
	KUNIT_EXPECT_EQ(test, pl.win[0].func1, 0x06000600U);
}

/* Plan 5f section 4.2, in MHz: surface plus video on L1 (@ch 1) or L3 */
static void gs101_test_bts(struct kunit *test)
{
	static const struct {
		u32 sw, sh, dh;
		bool rot;
		u8 bpp, hz, ch;
		u32 disp, level, mif, intr, mif_level;
	} c[] = {
		{    0,    0,    0, false,  0, 60, 1,   90, 134, 107, 100,    0 },
		{ 1920, 1080,  608, false, 12, 60, 1,  285, 310, 234, 155,    0 },
		{ 1920, 1080, 1920, true,  12, 60, 1,  267, 267, 219, 155,    0 },
		{ 1920, 1080,  608, false, 24, 60, 1,  285, 310, 360, 200,    0 },
		{ 1920, 1080, 1920, true,  24, 60, 1,  267, 267, 332, 200,    0 },
		{ 3840, 2160,  608, false, 12, 60, 1, 1141,   0, 613, 332, 1716 },
		{ 3840, 2160, 1920, true,  12, 60, 1,  405, 465, 332, 200,    0 },
		{ 3840, 2160, 1920, true,  24, 60, 1,  405, 465, 557, 332, 1716 },
		{    0,    0,    0, false,  0, 90, 1,  136, 267, 160, 100,    0 },
		{ 1920, 1080,  608, false, 12, 90, 1,  428, 465, 350, 200,    0 },
		{ 1920, 1080, 1920, true,  12, 90, 1,  267, 267, 273, 155,    0 },
		{ 1920, 1080,  608, false, 24, 90, 1,  428, 465, 540, 332, 1716 },
		{ 3840, 2160,  608, false, 12, 90, 1, 1712,   0, 920, 533, 3172 },
		{ 3840, 2160, 1920, true,  12, 90, 1,  664, 664, 401, 200,    0 },
		{ 3840, 2160, 1920, true,  24, 90, 1,  664, 664, 642, 332, 1716 },
		{ 1920, 1080,  608, false, 12, 60, 3,  285, 310, 234, 100,    0 },
		{ 3840, 2160, 1920, true,  24, 60, 3,  405, 465, 557, 267, 1539 },
	};
	struct gs101_bts_layer l[2] = {
		{ .ch = 0, .bpp = 32, .src_w = GS101_MODE_W, .src_h = GS101_MODE_H,
		  .dst_w = GS101_MODE_W, .dst_h = GS101_MODE_H },
	};
	struct gs101_bts_need n;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(c); i++) {
		l[1] = (struct gs101_bts_layer) {
			.ch = c[i].ch, .bpp = c[i].bpp, .rot = c[i].rot,
			.src_w = c[i].sw, .src_h = c[i].sh,
			.dst_w = GS101_MODE_W, .dst_h = c[i].dh,
		};
		gs101_bts_calc(l, c[i].sw ? 2 : 1, c[i].hz, &n);
		KUNIT_EXPECT_EQ_MSG(test, DIV_ROUND_CLOSEST(n.disp_khz, 1000),
				    c[i].disp, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, n.disp_level / 1000, c[i].level, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, DIV_ROUND_CLOSEST(n.mif_khz, 1000),
				    c[i].mif, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, n.int_khz / 1000, c[i].intr, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, n.mif_level / 1000, c[i].mif_level, "case %u", i);
	}

	/* nothing to read: the pixel rate alone */
	gs101_bts_calc(l, 0, 60, &n);
	KUNIT_EXPECT_EQ(test, n.disp_level, 134000U);
	KUNIT_EXPECT_EQ(test, n.mif_level, 0U);
}

/*
 * One axis pair of the HDR block as the hardware sees it: segment by its start,
 * the last entries are width and height, the division is a shift.
 */
static u32 vg_curve(struct kunit *test, const u32 *x, const u32 *y, unsigned int n, u32 in)
{
	unsigned int i = n - 2;
	u32 w, h;

	while (i && x[i] > in)
		i--;
	w = i == n - 2 ? x[n - 1] : x[i + 1] - x[i];
	h = i == n - 2 ? y[n - 1] : y[i + 1] - y[i];
	KUNIT_EXPECT_TRUE(test, is_power_of_2(w));
	KUNIT_EXPECT_LT(test, in - x[i], w);
	return y[i] + ((in - x[i]) * h >> ilog2(w));
}

static void gs101_test_vg_lut(struct kunit *test)
{
	/* as read back from the registers; packed entries with one to spare */
	u32 ex[130], ox[34], oy[34], *ey, in, out;
	const u32 lsb = 0x10001, tol = GS101_VG_LUT_TOLERANCE;	/* one of 65535 */
	struct drm_color_lut32 *lut;
	bool *seen;
	u16 *eotf, *noisy;
	unsigned int i;
	u32 *regs;
	u16 off;
	u32 val;

	lut = kunit_kcalloc(test, GS101_VG_LUT, sizeof(*lut), GFP_KERNEL);
	eotf = kunit_kcalloc(test, GS101_VG_LUT, sizeof(*eotf), GFP_KERNEL);
	noisy = kunit_kcalloc(test, GS101_VG_LUT, sizeof(*noisy), GFP_KERNEL);
	seen = kunit_kcalloc(test, 0x400 / 4, sizeof(*seen), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, lut);
	KUNIT_ASSERT_NOT_NULL(test, eotf);
	KUNIT_ASSERT_NOT_NULL(test, noisy);
	KUNIT_ASSERT_NOT_NULL(test, seen);
	regs = kunit_kcalloc(test, 0x400 / 4, sizeof(*regs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);

	for (i = 0; i < GS101_VG_LUT; i++) {
		lut[i].red = div_u64((u64)i * U32_MAX, GS101_VG_LUT - 1);
		lut[i].green = lut[i].red;
		lut[i].blue = lut[i].red;
	}
	KUNIT_ASSERT_EQ(test, gs101_vg_lut(lut, eotf), 0);
	KUNIT_EXPECT_EQ(test, eotf[0], 0);
	/* 0x7fffffff * 65535 / 0xffffffff = 32767.49999 */
	KUNIT_EXPECT_EQ(test, eotf[64], 32767);
	KUNIT_EXPECT_EQ(test, eotf[128], 65535);
	/* one curve for all colours: a tint has to go through the GPU */
	lut[64].blue -= lsb * (tol + 1);
	KUNIT_EXPECT_EQ(test, gs101_vg_lut(lut, eotf), -EINVAL);
	lut[64].blue = lut[64].red;
	/* a flat piece is fine, a falling one is not */
	lut[64] = lut[63];
	KUNIT_EXPECT_EQ(test, gs101_vg_lut(lut, eotf), 0);
	lut[64] = lut[62];
	KUNIT_EXPECT_EQ(test, gs101_vg_lut(lut, eotf), -EINVAL);
	lut[64].red = 0x7fffffff;
	lut[64].green = lut[64].red;
	lut[64].blue = lut[64].red;
	KUNIT_ASSERT_EQ(test, gs101_vg_lut(lut, eotf), 0);
	/* rounding of the compositor: green counts */
	for (i = 1; i < GS101_VG_LUT - 1; i++) {
		lut[i].red += i & 1 ? lsb * tol : -lsb * tol;
		lut[i].blue += i & 2 ? lsb * tol : -lsb * tol;
	}
	KUNIT_EXPECT_EQ(test, gs101_vg_lut(lut, noisy), 0);
	KUNIT_EXPECT_MEMEQ(test, noisy, eotf, GS101_VG_LUT * sizeof(*eotf));
	/* one step more in only one entry */
	lut[1].red += lsb;
	KUNIT_EXPECT_EQ(test, gs101_vg_lut(lut, noisy), -EINVAL);
	lut[1].red -= lsb;
	lut[2].blue += lsb;
	KUNIT_EXPECT_EQ(test, gs101_vg_lut(lut, noisy), -EINVAL);
	/* a small step down becomes flat, many of them are a falling curve */
	for (i = 0; i < GS101_VG_LUT; i++) {
		lut[i].green = lsb * (i < 100 ? 30000 : 30000 - tol);
		lut[i].red = lut[i].green;
		lut[i].blue = lut[i].green;
	}
	KUNIT_EXPECT_EQ(test, gs101_vg_lut(lut, noisy), 0);
	KUNIT_EXPECT_EQ(test, noisy[99], noisy[0]);
	KUNIT_EXPECT_EQ(test, noisy[GS101_VG_LUT - 1], noisy[0]);
	for (i = 0; i < GS101_VG_LUT; i++) {
		lut[i].green = lsb * (30000 - i);
		lut[i].red = lut[i].green;
		lut[i].blue = lut[i].green;
	}
	KUNIT_EXPECT_EQ(test, gs101_vg_lut(lut, noisy), -EINVAL);

	/* every register from EOTF_POSX and OETF_POSX to the end exactly once */
	for (i = 0; i < GS101_VG_LUT_REGS; i++) {
		gs101_vg_lut_reg(i, eotf, &off, &val);
		KUNIT_ASSERT_LT(test, off, 0x400);
		KUNIT_ASSERT_FALSE(test, seen[off / 4]);
		seen[off / 4] = true;
		regs[off / 4] = val;
	}
	for (off = 0; off < 0x400; off += 4)
		KUNIT_EXPECT_EQ(test, seen[off / 4], off >= 0x00c && off <= 0x398);

	gs101_vg_lut_reg(0, eotf, &off, &val);
	KUNIT_EXPECT_EQ(test, off, 0x094);
	KUNIT_EXPECT_EQ(test, val, 8U << 16);
	gs101_vg_lut_reg(64, eotf, &off, &val);
	KUNIT_EXPECT_EQ(test, off, 0x194);
	KUNIT_EXPECT_EQ(test, val, 8U);
	gs101_vg_lut_reg(65 + 128, eotf, &off, &val);
	KUNIT_EXPECT_EQ(test, off, 0x398);
	KUNIT_EXPECT_EQ(test, val, 65535U - eotf[127]);
	gs101_vg_lut_reg(65 + 129 + 16, eotf, &off, &val);
	KUNIT_EXPECT_EQ(test, off, 0x04c);
	KUNIT_EXPECT_EQ(test, val, 2048U);
	gs101_vg_lut_reg(65 + 129 + 17, eotf, &off, &val);
	KUNIT_EXPECT_EQ(test, off, 0x050);
	KUNIT_EXPECT_EQ(test, val, 32U << 16);
	gs101_vg_lut_reg(GS101_VG_LUT_REGS - 1, eotf, &off, &val);
	KUNIT_EXPECT_EQ(test, off, 0x090);
	KUNIT_EXPECT_EQ(test, val, 32U);

	/* the straight line must come out as one, over all 10-bit values */
	for (i = 0; i < ARRAY_SIZE(ex); i++)
		ex[i] = regs[HDR_EOTF_POSX(i / 2) / 4] >> (i & 1 ? 16 : 0) & 0xffff;
	for (i = 0; i < ARRAY_SIZE(ox); i++) {
		ox[i] = regs[HDR_OETF_POSX(i / 2) / 4] >> (i & 1 ? 16 : 0) & 0xffff;
		oy[i] = regs[HDR_OETF_POSY(i / 2) / 4] >> (i & 1 ? 16 : 0) & 0xffff;
	}
	ey = &regs[HDR_EOTF_POSY(0) / 4];
	for (in = 0; in < 1024; in++) {
		out = vg_curve(test, ex, ey, GS101_VG_LUT, in);
		KUNIT_EXPECT_LE(test, out, 65535);
		out = vg_curve(test, ox, oy, GS101_VG_OETF, out);
		KUNIT_EXPECT_LE(test, out, in);
		KUNIT_EXPECT_GE(test, out + 2, in);
	}
}

static void gs101_test_vg_fixed_matrix(struct kunit *test)
{
	u32 csc;

	KUNIT_ASSERT_EQ(test, gs101_vg_csc_fixed(DRM_COLOROP_FM_YCBCR601_LIMITED_RGB, &csc), 0);
	KUNIT_EXPECT_EQ(test, csc, 0x0U);
	KUNIT_ASSERT_EQ(test, gs101_vg_csc_fixed(DRM_COLOROP_FM_YCBCR709_LIMITED_RGB, &csc), 0);
	KUNIT_EXPECT_EQ(test, csc, 0x4U);
	KUNIT_ASSERT_EQ(test, gs101_vg_csc_fixed(DRM_COLOROP_FM_YCBCR709_FULL_RGB, &csc), 0);
	KUNIT_EXPECT_EQ(test, csc, 0x6U);
	KUNIT_ASSERT_EQ(test, gs101_vg_csc_fixed(DRM_COLOROP_FM_YCBCR2020_NC_FULL_RGB, &csc), 0);
	KUNIT_EXPECT_EQ(test, csc, 0xaU);
	KUNIT_EXPECT_EQ(test, gs101_vg_csc_fixed(DRM_COLOROP_FM_COUNT, &csc), -EINVAL);
}

static void gs101_test_bts_decide(struct kunit *test)
{
	const u32 base = GS101_DISP_BOOT_KHZ;
	const struct gs101_qos_req none = { }, high = { .disp_khz = 465000 };
	const struct gs101_bts_need ui = { .disp_level = 267000 };
	const struct gs101_bts_need low = { .disp_level = 310000 };
	const struct gs101_bts_need up = { .disp_level = 465000 };
	const struct gs101_bts_need mem = { .disp_level = 310000, .mif_level = 1716000 };
	const struct gs101_bts_need never = { .disp_level = 0 };
	struct gs101_qos_req r;
	const char *why;
	unsigned int m;

	KUNIT_EXPECT_TRUE(test, gs101_bts_is_disp_level(base));
	KUNIT_EXPECT_FALSE(test, gs101_bts_is_disp_level(0));
	for (m = GS101_BTS_FIXED; m <= GS101_BTS_REQUEST; m++) {
		/* the surface alone: always allowed, never a request */
		KUNIT_EXPECT_EQ(test, gs101_bts_decide(m, base, &ui, false, &none, &r, &why), 0);
		KUNIT_EXPECT_EQ(test, r.disp_khz | r.mif_khz, 0);
		KUNIT_EXPECT_EQ(test, gs101_bts_decide(m, base, &low, true, &none, &r, &why), 0);
		KUNIT_EXPECT_EQ(test, r.disp_khz | r.mif_khz, 0);
		KUNIT_EXPECT_EQ(test, gs101_bts_decide(m, base, &never, true, &high, &r, &why),
				-EINVAL);
	}
	KUNIT_EXPECT_EQ(test, gs101_bts_decide(1, base, &up, true, &none, &r, &why), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_bts_decide(1, base, &mem, true, &high, &r, &why), -EINVAL);
	/* the same picture again after bts has been switched off */
	KUNIT_EXPECT_EQ(test, gs101_bts_decide(0, base, &up, true, &high, &r, &why), 0);
	KUNIT_EXPECT_EQ(test, r.disp_khz, 465000);

	KUNIT_EXPECT_EQ(test, gs101_bts_decide(2, base, &up, true, &none, &r, &why), 0);
	KUNIT_EXPECT_EQ(test, r.disp_khz, 465000);
	KUNIT_EXPECT_EQ(test, r.mif_khz, 0);
	KUNIT_EXPECT_EQ(test, gs101_bts_decide(2, base, &mem, true, &none, &r, &why), 0);
	KUNIT_EXPECT_EQ(test, r.disp_khz, 0);
	KUNIT_EXPECT_EQ(test, r.mif_khz, 1716000);

	KUNIT_EXPECT_EQ(test, gs101_bts_decide(3, base, &ui, false, &none, &r, &why), 0);
	KUNIT_EXPECT_EQ(test, r.disp_khz, 267000);
	KUNIT_EXPECT_EQ(test, gs101_bts_decide(3, base, &up, true, &none, &r, &why), 0);
	KUNIT_EXPECT_EQ(test, r.disp_khz, 465000);
}

static void gs101_test_fifo(struct kunit *test)
{
	struct gs101_vmodel *m = vmodel_new(test);
	struct gs101_seq_op *ops = m->ops;

	KUNIT_EXPECT_EQ(test, gs101_decon_fifo_seq(0, ops, GS101_DECON_FIFO_OPS), 0);
	vmodel_run(test, m, ops, gs101_decon_init_seq(ops, GS101_SEQ_MAX_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_SRAM_EN_OF_PRI_0), 0x1111U);
	vmodel_run(test, m, ops, gs101_decon_fifo_seq(7, ops, GS101_DECON_FIFO_OPS));
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_SRAM_EN_OF_PRI_0), 0x11111111U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_SRAM_EN_OF_PRI_1), 0x00011111U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_OF_URGENT_EN), 1U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_OF_RD_URGENT_0), 0x08000400U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_OF_RD_URGENT_1), 0x10U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_OF_WR_URGENT_0), 0U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_OF_DTA_CONTROL), 1U);
	KUNIT_EXPECT_EQ(test, *vreg(m, GS101_RG_DECON, DECON_OF_DTA_THRESHOLD), 0x32000600U);
}

/*
 * A colour pipeline that is not bypassed, with and without a client that knows
 * pipelines. Internal commits (hibernation, resume) do not count as one.
 */
static void gs101_test_color_client(struct kunit *test)
{
	struct drm_atomic_commit *commit = kunit_kzalloc(test, sizeof(*commit), GFP_KERNEL);
	struct drm_plane_state *ps = kunit_kzalloc(test, sizeof(*ps), GFP_KERNEL);
	struct drm_colorop *op = kunit_kzalloc(test, sizeof(*op), GFP_KERNEL);
	struct drm_framebuffer *fb = kunit_kzalloc(test, sizeof(*fb), GFP_KERNEL);
	struct gs101_vg_color *c = kunit_kzalloc(test, sizeof(*c), GFP_KERNEL);
	struct drm_colorop_state os = {
		.fixed_matrix_type = DRM_COLOROP_FM_YCBCR709_LIMITED_RGB,
	};
	struct __drm_colorops_state none = { };
	const char *why;

	KUNIT_ASSERT_NOT_NULL(test, commit);
	KUNIT_ASSERT_NOT_NULL(test, ps);
	KUNIT_ASSERT_NOT_NULL(test, op);
	KUNIT_ASSERT_NOT_NULL(test, fb);
	KUNIT_ASSERT_NOT_NULL(test, c);
	op->type = DRM_COLOROP_FIXED_MATRIX;
	op->state = &os;
	commit->colorops = &none;	/* index 0, not part of this commit */
	ps->fb = fb;
	ps->color_pipeline = op;

	/* RGB: an error of a client that knows better, otherwise left over */
	fb->format = drm_format_info(DRM_FORMAT_XRGB8888);
	commit->plane_color_pipeline = true;
	KUNIT_EXPECT_EQ(test, gs101_plane_color(commit, ps, c, &why), -EINVAL);
	commit->plane_color_pipeline = false;
	KUNIT_EXPECT_EQ(test, gs101_plane_color(commit, ps, c, &why), 0);
	KUNIT_EXPECT_EQ(test, c->csc, 0U);
	KUNIT_EXPECT_FALSE(test, c->lut);

	/* a video keeps its matrix, also across the exit from the hibernation */
	fb->format = drm_format_info(DRM_FORMAT_NV12);
	KUNIT_EXPECT_EQ(test, gs101_plane_color(commit, ps, c, &why), 0);
	KUNIT_EXPECT_EQ(test, c->csc, 0x4U);

	os.bypass = true;
	KUNIT_EXPECT_EQ(test, gs101_plane_color(commit, ps, c, &why), -EINVAL);
	fb->format = drm_format_info(DRM_FORMAT_XRGB8888);
	commit->plane_color_pipeline = true;
	KUNIT_EXPECT_EQ(test, gs101_plane_color(commit, ps, c, &why), 0);
}

static struct kunit_case gs101_vg_cases[] = {
	KUNIT_CASE(gs101_test_vg_format),
	KUNIT_CASE(gs101_test_vg_rot),
	KUNIT_CASE(gs101_test_vg_check),
	KUNIT_CASE(gs101_test_vg_clip),
	KUNIT_CASE(gs101_test_vg_scaler),
	KUNIT_CASE(gs101_test_vg_commit),
	KUNIT_CASE(gs101_test_vg_fault),
	KUNIT_CASE(gs101_test_plan_alone),
	KUNIT_CASE(gs101_test_plan_two),
	KUNIT_CASE(gs101_test_plan_drop),
	KUNIT_CASE(gs101_test_plan_limits),
	KUNIT_CASE(gs101_test_win_test),
	KUNIT_CASE(gs101_test_bts),
	KUNIT_CASE(gs101_test_vg_lut),
	KUNIT_CASE(gs101_test_vg_fixed_matrix),
	KUNIT_CASE(gs101_test_color_client),
	KUNIT_CASE(gs101_test_bts_decide),
	KUNIT_CASE(gs101_test_fifo),
	{ }
};

static struct kunit_suite gs101_vg_suite = {
	.name = "gs101-drm-vg",
	.test_cases = gs101_vg_cases,
};
kunit_test_suite(gs101_vg_suite);

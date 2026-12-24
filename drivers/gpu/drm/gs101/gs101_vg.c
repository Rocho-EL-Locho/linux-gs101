// SPDX-License-Identifier: GPL-2.0-only
/*
 * Video channel DPP L1 (gs101_vg.h). Order and values after Android's
 * cal_9845/dpp_reg.c (dpp_reg_init 804-845, dpp_reg_configure_params
 * 909-964, dpp_reg_deinit 847-894), limits after exynos_drm_dpp.c
 * (dpp_check_scale 657-700, dpp_check_size 702-768).
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/wordpart.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_colorop.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_rect.h>

#include "gs101_decon_seq.h"
#include "gs101_hw.h"
#include "gs101_regs.h"
#include "gs101_vg.h"
#include "gs101_vg_coef.h"

/*
 * exynos_drm_format.c: NV12, NV21, P010. The bandwidth counts the padding of
 * P010 (15 + 9 bits). P010 is prepared (step 9), no plane offers it yet.
 */
static const struct gs101_vg_fmt gs101_vg_fmts[] = {
	{ DRM_FORMAT_NV12, IDMA_IMG_FORMAT_NV12, DPP_IMG_FORMAT_YUV420_8P, 1, 12, false },
	{ DRM_FORMAT_NV21, IDMA_IMG_FORMAT_NV21, DPP_IMG_FORMAT_YUV420_8P, 1, 12, false },
	{ DRM_FORMAT_P010, IDMA_IMG_FORMAT_YUV420_P010, DPP_IMG_FORMAT_YUV420_P010, 2, 24, true },
};

/* NULL = not a video format (RGB goes to channel L0) */
const struct gs101_vg_fmt *gs101_vg_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_vg_fmts); i++)
		if (gs101_vg_fmts[i].fourcc == fourcc)
			return &gs101_vg_fmts[i];
	return NULL;
}

/*
 * dpp_reg_set_csc_params(): hardwired matrix, limited range is the default.
 * Limited range is exact. Full range is as on Android and not quite right: the
 * hardware takes Y as it is, but still scales Cb and Cr by 219/224 as in limited
 * range (Cr to R 1.371 instead of 1.402, so also in Android's own table,
 * exynos_dpp_coef.h:315-320). Greys are exact, the most saturated colours up to
 * 5 of 255 steps too dull.
 */
u32 gs101_vg_csc(unsigned int drm_encoding, unsigned int drm_range)
{
	u32 type;

	switch (drm_encoding) {
	case DRM_COLOR_YCBCR_BT709:
		type = 1;
		break;
	case DRM_COLOR_YCBCR_BT2020:
		type = 2;
		break;
	default:
		type = 0;
		break;
	}
	return DPP_CSC_TYPE(type) |
	       (drm_range == DRM_COLOR_YCBCR_FULL_RANGE ? DPP_CSC_RANGE_FULL : 0);
}

/* the same for the colorop "Fixed Matrix" */
int gs101_vg_csc_fixed(unsigned int fixed_matrix, u32 *csc)
{
	static const struct {
		u8 encoding;
		u8 range;
	} fm[] = {
		[DRM_COLOROP_FM_YCBCR601_FULL_RGB] = {
			DRM_COLOR_YCBCR_BT601, DRM_COLOR_YCBCR_FULL_RANGE },
		[DRM_COLOROP_FM_YCBCR601_LIMITED_RGB] = {
			DRM_COLOR_YCBCR_BT601, DRM_COLOR_YCBCR_LIMITED_RANGE },
		[DRM_COLOROP_FM_YCBCR709_FULL_RGB] = {
			DRM_COLOR_YCBCR_BT709, DRM_COLOR_YCBCR_FULL_RANGE },
		[DRM_COLOROP_FM_YCBCR709_LIMITED_RGB] = {
			DRM_COLOR_YCBCR_BT709, DRM_COLOR_YCBCR_LIMITED_RANGE },
		[DRM_COLOROP_FM_YCBCR2020_NC_FULL_RGB] = {
			DRM_COLOR_YCBCR_BT2020, DRM_COLOR_YCBCR_FULL_RANGE },
		[DRM_COLOROP_FM_YCBCR2020_NC_LIMITED_RGB] = {
			DRM_COLOR_YCBCR_BT2020, DRM_COLOR_YCBCR_LIMITED_RANGE },
	};

	if (fixed_matrix >= ARRAY_SIZE(fm))
		return -EINVAL;
	*csc = gs101_vg_csc(fm[fixed_matrix].encoding, fm[fixed_matrix].range);
	return 0;
}

/*
 * GS101_VG_LUT entries; -EINVAL if the hardware's one curve does not do for all
 * colours. Nor may it fall: the last entry in the hardware is a height (see
 * gs101_vg_lut_reg) without a sign, and all curves of Android rise.
 *
 * Compositors calculate their curves with matrices whose rounding differs from
 * colour to colour. What stays below GS101_VG_LUT_TOLERANCE cannot be seen
 * behind the block (10 bits): green counts, and a falling step becomes a flat
 * one. It is compared with the lifted value before it, so a curve that falls
 * slowly is still rejected.
 *
 * White of limited range comes in at 1020 and not 1023 (measured 2026-12-22;
 * the matrix probably cuts Y off at 940), so it ends just below the last entry.
 * The same on Android, whose tables have their end at 1024, too.
 */
int gs101_vg_lut(const struct drm_color_lut32 *lut, u16 *eotf)
{
	unsigned int i;

	for (i = 0; i < GS101_VG_LUT; i++) {
		int r = drm_color_lut32_extract(lut[i].red, 16);
		int g = drm_color_lut32_extract(lut[i].green, 16);
		int b = drm_color_lut32_extract(lut[i].blue, 16);
		int prev = i ? eotf[i - 1] : 0;

		if (abs(r - g) > GS101_VG_LUT_TOLERANCE ||
		    abs(b - g) > GS101_VG_LUT_TOLERANCE ||
		    prev - g > GS101_VG_LUT_TOLERANCE)
			return -EINVAL;
		eotf[i] = max(g, prev);
	}
	return 0;
}

/*
 * Entry @i of the @n entries of an axis with @n - 1 equal segments, together
 * @total. Each entry is the start of a segment, except for the last one: that
 * is the size of the last segment and not its end. All tables of Android are
 * made like that (cal_common/exynos_hdr_lut.h, libdisplaycolor.so), and all
 * segments on the x axis have a power of two as their width.
 */
static u32 gs101_vg_entry(unsigned int i, unsigned int n, u32 total)
{
	if (i >= n)
		return 0;
	if (i == n - 1)
		return total - DIV_ROUND_CLOSEST((i - 1) * total, n - 1);
	return DIV_ROUND_CLOSEST(i * total, n - 1);
}

/*
 * Register @i of GS101_VG_LUT_REGS in the order of hdr_reg_set_eotf_lut() and
 * hdr_reg_set_oetf_lut() (cal_9845/hdr_reg.c:51-135), packed like
 * cal_pack_lut_into_reg_pairs() (cal_common/cal_config.h:160-189).
 */
void gs101_vg_lut_reg(unsigned int i, const u16 *eotf, u16 *off, u32 *val)
{
	unsigned int n;
	u32 total;

	if (i < 65) {
		*off = HDR_EOTF_POSX(i);
		n = GS101_VG_LUT;
		total = 1024;		/* 128 segments of 8 */
	} else if (i < 65 + 129) {
		i -= 65;
		*off = HDR_EOTF_POSY(i);
		*val = i < GS101_VG_LUT - 1 ? eotf[i] : eotf[i] - eotf[i - 1];
		return;
	} else if (i < 65 + 129 + 17) {
		i -= 65 + 129;
		*off = HDR_OETF_POSX(i);
		n = GS101_VG_OETF;
		total = 65536;		/* 32 segments of 2048 */
	} else {
		i -= 65 + 129 + 17;
		*off = HDR_OETF_POSY(i);
		n = GS101_VG_OETF;
		total = 1023;
	}
	*val = gs101_vg_entry(2 * i, n, total) | gs101_vg_entry(2 * i + 1, n, total) << 16;
}

/*
 * dpp_convert_plane_state_to_config(): everything expressed as flips + 90
 * degrees, bit by bit. That is not what DRM means by these names, see below.
 */
u8 gs101_vg_rot_android(unsigned int drm_rotation)
{
	unsigned int r = drm_rotation_simplify(drm_rotation,
					       DRM_MODE_ROTATE_0 | DRM_MODE_ROTATE_90 |
					       DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y);

	return (r & DRM_MODE_ROTATE_90 ? GS101_VG_ROT : 0) |
	       (r & DRM_MODE_REFLECT_X ? GS101_VG_XFLIP : 0) |
	       (r & DRM_MODE_REFLECT_Y ? GS101_VG_YFLIP : 0);
}

/*
 * What DRM means: first mirror (REFLECT_X left and right, REFLECT_Y top and
 * bottom), then turn counterclockwise. The hardware first turns clockwise,
 * then mirrors on the screen, with X and Y the other way round (gs101_vg.h).
 * So X and Y change places without a turn. With one they change places twice,
 * and the half turn between the two directions is both flips more.
 */
u8 gs101_vg_rot(unsigned int drm_rotation)
{
	u8 rot = gs101_vg_rot_android(drm_rotation);

	if (rot & GS101_VG_ROT)
		return rot ^ (GS101_VG_XFLIP | GS101_VG_YFLIP);
	return (rot & GS101_VG_XFLIP ? GS101_VG_YFLIP : 0) |
	       (rot & GS101_VG_YFLIP ? GS101_VG_XFLIP : 0);
}

/*
 * Source @src (16.16, not rotated) in whole pixels. Fractions are normal: a
 * picture that reaches one pixel beyond the screen is clipped by the DRM core,
 * and its source with it. NV12 also needs even values. Rounded as Android's HWC
 * does it with the crop it gets from SurfaceFlinger, clipped in the same way
 * (ExynosLayer::doPreProcess): the start cut off and then up to an even pixel,
 * the end plus 0.9 and cut off, the size down to an even one. So no pixel is
 * read that the source does not touch, and less than three are lost. The scaler
 * makes up for it.
 */
struct drm_rect gs101_vg_src(const struct drm_rect *src)
{
	const int end = 65536 * 9 / 10;
	int x = round_up(src->x1 >> 16, 2);
	int y = round_up(src->y1 >> 16, 2);
	int w = round_down(max(((src->x2 + end) >> 16) - x, 0), 2);
	int h = round_down(max(((src->y2 + end) >> 16) - y, 0), 2);

	return DRM_RECT_INIT(x, y, w, h);
}

/* Source size as the scaler sees it: behind the rotator */
static u32 gs101_vg_scl_w(const struct gs101_vg_frame *f)
{
	return f->rot & GS101_VG_ROT ? f->src_h : f->src_w;
}

static u32 gs101_vg_scl_h(const struct gs101_vg_frame *f)
{
	return f->rot & GS101_VG_ROT ? f->src_w : f->src_h;
}

bool gs101_vg_is_scaled(const struct gs101_vg_frame *f)
{
	return gs101_vg_scl_w(f) != f->dst_w || gs101_vg_scl_h(f) != f->dst_h;
}

/*
 * What the channel cannot do. @why names the reason for the debug log; the
 * compositor then falls back to the GPU. Stricter than Android in one point:
 * the destination must lie completely on the screen (there the HWC clips).
 */
int gs101_vg_check(const struct gs101_vg_frame *f, u32 mode_w, u32 mode_h,
		   const char **why)
{
	bool rot = f->rot & GS101_VG_ROT;
	u32 buf_w, sw, sh;

	*why = "format";
	if (!f->fmt)
		return -EINVAL;

	*why = "pitch";
	if (f->pitch_y != f->pitch_c || f->pitch_y % f->fmt->cpp)
		return -EINVAL;
	buf_w = f->pitch_y / f->fmt->cpp;	/* no stride register, like L0 */

	*why = "source alignment";
	if ((f->src_x | f->src_y | f->src_w | f->src_h | buf_w | f->buf_h) & 1)
		return -EINVAL;

	*why = "source size";
	if (f->src_w < GS101_VG_SRC_MIN || f->src_w > GS101_VG_SRC_MAX ||
	    f->src_h < GS101_VG_SRC_MIN ||
	    f->src_h > (rot ? GS101_VG_SRC_H_ROT_MAX : GS101_VG_SRC_MAX) ||
	    buf_w > GS101_VG_BUF_W_MAX ||
	    f->buf_h < GS101_VG_BUF_H_MIN || f->buf_h > GS101_VG_BUF_H_MAX)
		return -EINVAL;

	*why = "source outside the buffer";
	if ((u64)f->src_x + f->src_w > buf_w || (u64)f->src_y + f->src_h > f->buf_h)
		return -EINVAL;

	*why = "destination size";
	if (f->dst_w < GS101_VG_DST_MIN || f->dst_w > GS101_VG_DST_MAX ||
	    f->dst_h < GS101_VG_DST_MIN || f->dst_h > GS101_VG_DST_MAX)
		return -EINVAL;

	*why = "destination off the screen";
	if (f->dst_x < 0 || f->dst_y < 0 ||
	    (u64)f->dst_x + f->dst_w > mode_w || (u64)f->dst_y + f->dst_h > mode_h)
		return -EINVAL;

	*why = "scaling factor";
	sw = gs101_vg_scl_w(f);
	sh = gs101_vg_scl_h(f);
	if (sw > f->dst_w * GS101_VG_SCALE_DOWN || sh > f->dst_h * GS101_VG_SCALE_DOWN ||
	    sw * GS101_VG_SCALE_UP < f->dst_w || sh * GS101_VG_SCALE_UP < f->dst_h)
		return -EINVAL;

	/* 32-bit base registers, the whole plane must be below 4 GiB */
	*why = "address";
	if (gs101_dpp_check_addr(f->addr_y, (u64)f->pitch_y * f->buf_h) ||
	    gs101_dpp_check_addr(f->addr_c, (u64)f->pitch_c * f->buf_h / 2))
		return -EINVAL;

	/*
	 * The offsets of the planes come from userspace unchecked. The hardware
	 * knows an error for a wrong base address (IDMA_CFG_ERR_BASE_ADDR_Y8/_C8),
	 * but what it accepts is not documented, and Android's driver relies on
	 * gralloc. The planes of our video codec start at multiples of 1024.
	 */
	*why = "address alignment";
	if ((f->addr_y | f->addr_c) & (GS101_VG_ADDR_ALIGN - 1))
		return -EINVAL;

	*why = NULL;
	return 0;
}

/* DPP_SCL_MAIN_H/V_RATIO: source / destination in 4.20, exynos_drm_dpp.c:462-468 */
u32 gs101_vg_h_ratio(const struct gs101_vg_frame *f)
{
	return mult_frac(1U << 20, gs101_vg_scl_w(f), f->dst_w);
}

u32 gs101_vg_v_ratio(const struct gs101_vg_frame *f)
{
	return mult_frac(1U << 20, gs101_vg_scl_h(f), f->dst_h);
}

/* dpp_reg_set_h_coef()/_v_coef(): filter by reduction, DPP_SC_RATIO_* are 8/8 ... 8/3 */
unsigned int gs101_vg_coef_set(u32 ratio)
{
	unsigned int set;

	for (set = 0; set < GS101_VG_COEF_SETS - 1; set++)
		if (ratio <= (1U << 20) * 8 / (8 - set))
			break;
	return set;
}

/*
 * Coefficient register @i of GS101_VG_COEFS: first all horizontal ones, then
 * the vertical ones, luma and chroma the same. Not part of the sequence
 * because of the number; the driver writes them only when the set changes.
 * The value is sign-extended like in the CAL.
 */
void gs101_vg_coef(unsigned int i, unsigned int h_set, unsigned int v_set,
		   u16 *off, u32 *val)
{
	const unsigned int h = GS101_VG_PHASES * GS101_VG_H_TAPS * 2;
	unsigned int n, s, x;

	BUILD_BUG_ON(GS101_VG_PHASES * (GS101_VG_H_TAPS + GS101_VG_V_TAPS) * 2 != GS101_VG_COEFS);

	if (i < h) {
		n = i / (GS101_VG_H_TAPS * 2);
		s = i / 2 % GS101_VG_H_TAPS;
		x = i % 2;
		*off = DPP_H_COEF(n, s, x);
		*val = gs101_vg_h_coef_8t[h_set][n][s];
	} else {
		i -= h;
		n = i / (GS101_VG_V_TAPS * 2);
		s = i / 2 % GS101_VG_V_TAPS;
		x = i % 2;
		*off = DPP_V_COEF(n, s, x);
		*val = gs101_vg_v_coef_4t[v_set][n][s];
	}
}

/*
 * dpp_reg_init(): like gs101_dpp_init_seq() for L0, but with all IRQs on as
 * on Android - on this channel the driver requests them.
 */
int gs101_vg_init_seq(struct gs101_seq_op *ops, size_t max)
{
	int n = gs101_dpp_init_seq(ops, max);
	struct gs101_seq s = { .ops = ops, .max = max };

	if (n < 0)
		return n;
	s.n = n;
	/* masks 0, pending status cleared by the read-modify-write of the CAL */
	seq_w(&s, GS101_RG_DMA, RDMA_IRQ, IDMA_ALL_IRQ_CLEAR | IDMA_IRQ_ENABLE);
	seq_w(&s, GS101_RG_DPP, DPP_COM_IRQ_STATUS, DPP_ALL_IRQ);
	seq_w(&s, GS101_RG_DPP, DPP_COM_IRQ_MASK, 0);
	seq_w(&s, GS101_RG_DPP, DPP_COM_IRQ_CON, 1);
	return seq_end(&s);
}

/* dpp_reg_configure_params() for YUV without compression, coefficients apart */
int gs101_vg_commit_seq(const struct gs101_vg_frame *f, struct gs101_seq_op *ops,
			size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	bool rot = f->rot & GS101_VG_ROT;

	if (!f->fmt || !f->dst_w || !f->dst_h)
		return -EINVAL;
	seq_w(&s, GS101_RG_DPP, DPP_COM_CSC_CON, f->csc);
	seq_w(&s, GS101_RG_DPP, DPP_SCL_MAIN_H_RATIO, gs101_vg_h_ratio(f));
	seq_w(&s, GS101_RG_DPP, DPP_SCL_MAIN_V_RATIO, gs101_vg_v_ratio(f));
	/* the rotator works on the source, the DPP sees the rotated size */
	seq_w(&s, GS101_RG_DMA, RDMA_SRC_OFFSET, gs101_rdma_size(f->src_x, f->src_y));
	seq_w(&s, GS101_RG_DMA, RDMA_SRC_SIZE,
	      gs101_rdma_size(f->pitch_y / f->fmt->cpp, f->buf_h));
	seq_w(&s, GS101_RG_DMA, RDMA_IMG_SIZE, gs101_rdma_size(f->src_w, f->src_h));
	seq_w(&s, GS101_RG_DPP, DPP_COM_IMG_SIZE,
	      rot ? gs101_rdma_size(f->src_h, f->src_w) : gs101_rdma_size(f->src_w, f->src_h));
	seq_w(&s, GS101_RG_DPP, DPP_SCL_SCALED_IMG_SIZE, gs101_rdma_size(f->dst_w, f->dst_h));
	seq_w(&s, GS101_RG_DMA, RDMA_BASEADDR_Y8, lower_32_bits(f->addr_y));
	seq_w(&s, GS101_RG_DMA, RDMA_BASEADDR_C8, lower_32_bits(f->addr_c));
	seq_rmw(&s, GS101_RG_DMA, RDMA_IN_CTRL_0,
		IDMA_IMG_FORMAT_MASK | IDMA_SBWC_LOSSY | IDMA_ROT_MASK | IDMA_CSET_EN |
		IDMA_SBWC_EN | IDMA_AFBC_EN | IDMA_BLOCK_EN,
		IDMA_IMG_FORMAT(f->fmt->dma_fmt) | IDMA_ROT(f->rot));
	seq_w(&s, GS101_RG_DPP, DPP_COM_IO_CON,
	      f->fmt->dpp_fmt | (f->fmt->ten_bit ? DPP_BPC_MODE_10BPC : 0));
	return seq_end(&s);
}

/*
 * dpp_reg_deinit(..., reset = false): the channel leaves the window plan while
 * the DECON keeps running. Android does not reset here either; the reset
 * follows after the DECON stop (gs101_dpp_stop_seq).
 */
int gs101_vg_idle_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };

	seq_rmw(&s, GS101_RG_DMA, RDMA_IRQ, IDMA_ALL_IRQ_CLEAR, IDMA_ALL_IRQ_CLEAR);
	seq_rmw(&s, GS101_RG_DMA, RDMA_IRQ, IDMA_ALL_IRQ_MASK, IDMA_ALL_IRQ_MASK);
	seq_rmw(&s, GS101_RG_DPP, DPP_COM_IRQ_STATUS, DPP_ALL_IRQ, DPP_ALL_IRQ);
	seq_rmw(&s, GS101_RG_DPP, DPP_COM_IRQ_MASK, DPP_ALL_IRQ, DPP_ALL_IRQ);
	return seq_end(&s);
}

/*
 * idma_reg_set_test_pattern() (dpp_reg.c:169-189) with pattern 0 of the CAL:
 * four words 0xffffffff, common to L0 and L1 and therefore in the block of L0
 * (@GS101_RG_DMA is L0 here). The switch RDMA_IN_REQ_DEST of L1 is not included.
 */
int gs101_vg_pattern_seq(struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };

	seq_w(&s, GS101_RG_DMA, GLB_TEST_PATTERN0_0, 0xffffffff);
	seq_w(&s, GS101_RG_DMA, GLB_TEST_PATTERN0_1, 0xffffffff);
	seq_w(&s, GS101_RG_DMA, GLB_TEST_PATTERN0_2, 0xffffffff);
	seq_w(&s, GS101_RG_DMA, GLB_TEST_PATTERN0_3, 0xffffffff);
	return seq_end(&s);
}

/*
 * SysMMU page fault: which plane of the frame the channel is reading does
 * @addr belong to? Arguments are the (shadow) registers BASEADDR_Y8/_C8,
 * SRC_SIZE and IN_CTRL_0. NULL = outside of both.
 */
const char *gs101_vg_fault_plane(u64 addr, u32 base_y, u32 base_c, u32 src_size,
				 u32 in_ctrl)
{
	u32 fmt = (in_ctrl & IDMA_IMG_FORMAT_MASK) / IDMA_IMG_FORMAT(1);
	u64 len = (u64)(src_size & 0xffff) * (src_size >> 16);

	if (fmt == IDMA_IMG_FORMAT_YUV420_P010)
		len *= 2;
	if (base_y && addr >= base_y && addr - base_y < len)
		return "Luma";
	if (base_c && addr >= base_c && addr - base_c < len / 2)
		return "Chroma";
	return NULL;
}

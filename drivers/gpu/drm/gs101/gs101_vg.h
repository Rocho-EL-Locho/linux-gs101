/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Video channel DPP L1 ("VG", phase 5f): formats, limits, colour matrix,
 * scaler and rotation as register sequences, after Android's
 * cal_9845/dpp_reg.c and exynos_drm_dpp.c. Pure, no hardware access:
 * gs101_dpp.c runs the sequences, KUnit (gs101_vg_test.c) checks them.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_VG_H__
#define __GS101_VG_H__

#include <linux/types.h>

#include "gs101_seq.h"

struct drm_color_lut32;
struct drm_rect;

/* DPP channel numbers (Android: DPP_CHANNEL, L0-L5) */
#define GS101_CH_UI		0	/* L0: RGB only, the surface */
#define GS101_CH_VG		1	/* L1: YUV, scaler, rotation */
#define GS101_CHANNELS		2	/* channels used by the driver */

struct gs101_vg_fmt {
	u32 fourcc;
	u8 dma_fmt;		/* RDMA_IN_CTRL_0 */
	u8 dpp_fmt;		/* DPP_COM_IO_CON */
	u8 cpp;			/* bytes per luma sample */
	u8 bpp;			/* bits per pixel for the bandwidth, incl. padding */
	bool ten_bit;
};

/*
 * enum dpp_rotate (dpp_cal.h). Measured on the phone (2026-12-22): the turn is
 * clockwise and comes first, then "X" mirrors top and bottom and "Y" left and
 * right on the screen.
 */
#define GS101_VG_XFLIP		0x1
#define GS101_VG_YFLIP		0x2
#define GS101_VG_ROT		0x4

struct gs101_vg_frame {
	const struct gs101_vg_fmt *fmt;
	u64 addr_y;
	u64 addr_c;
	u32 pitch_y;		/* bytes */
	u32 pitch_c;
	u32 buf_h;		/* lines of the luma plane */
	u32 src_x;		/* whole pixels, not rotated (gs101_vg_src) */
	u32 src_y;
	u32 src_w;
	u32 src_h;
	s32 dst_x;		/* on the screen */
	s32 dst_y;
	u32 dst_w;
	u32 dst_h;
	u32 csc;		/* DPP_COM_CSC_CON (gs101_vg_csc) */
	u8 rot;			/* GS101_VG_* (gs101_vg_rot) */
};

/*
 * EOTF of the HDR block: 128 segments, 10 bits in, 16 bits out (regs-hdr.h).
 * Used for the whole curve; the OETF behind it (32 segments, 16 -> 10 bits) is
 * a straight line.
 */
#define GS101_VG_LUT		129
#define GS101_VG_LUT_TOLERANCE	16	/* of 65535: a quarter of a 10-bit step */
#define GS101_VG_OETF		33
#define GS101_VG_LUT_REGS	(65 + 129 + 17 + 17)

struct gs101_vg_color {
	u32 csc;		/* DPP_COM_CSC_CON */
	bool lut;
	u16 eotf[GS101_VG_LUT];
};

/* exynos_drm_dpp.c dpp_restriction, gs101-drm-dpu.dtsi scale_down/scale_up */
#define GS101_VG_SRC_MIN	32	/* 16, doubled for YUV */
#define GS101_VG_SRC_MAX	4096
#define GS101_VG_SRC_H_ROT_MAX	2160
#define GS101_VG_BUF_W_MAX	65534
#define GS101_VG_BUF_H_MIN	16
#define GS101_VG_BUF_H_MAX	8190
#define GS101_VG_DST_MIN	16
#define GS101_VG_DST_MAX	4096
#define GS101_VG_ADDR_ALIGN	16	/* one beat on the bus, see gs101_vg_check() */
#define GS101_VG_SCALE_DOWN	4
#define GS101_VG_SCALE_UP	8

#define GS101_VG_COMMIT_OPS	16
#define GS101_VG_PATTERN_OPS	4
#define GS101_VG_COEFS		216	/* (8 + 4 taps) * 9 phases * luma/chroma */

const struct gs101_vg_fmt *gs101_vg_format(u32 fourcc);
u32 gs101_vg_csc(unsigned int drm_encoding, unsigned int drm_range);
int gs101_vg_csc_fixed(unsigned int fixed_matrix, u32 *csc);
int gs101_vg_lut(const struct drm_color_lut32 *lut, u16 *eotf);
void gs101_vg_lut_reg(unsigned int i, const u16 *eotf, u16 *off, u32 *val);
u8 gs101_vg_rot_android(unsigned int drm_rotation);
u8 gs101_vg_rot(unsigned int drm_rotation);
struct drm_rect gs101_vg_src(const struct drm_rect *src);
bool gs101_vg_is_scaled(const struct gs101_vg_frame *f);
int gs101_vg_check(const struct gs101_vg_frame *f, u32 mode_w, u32 mode_h,
		   const char **why);
u32 gs101_vg_h_ratio(const struct gs101_vg_frame *f);
u32 gs101_vg_v_ratio(const struct gs101_vg_frame *f);
unsigned int gs101_vg_coef_set(u32 ratio);
void gs101_vg_coef(unsigned int i, unsigned int h_set, unsigned int v_set,
		   u16 *off, u32 *val);

int gs101_vg_init_seq(struct gs101_seq_op *ops, size_t max);
int gs101_vg_commit_seq(const struct gs101_vg_frame *f, struct gs101_seq_op *ops,
			size_t max);
int gs101_vg_idle_seq(struct gs101_seq_op *ops, size_t max);
int gs101_vg_pattern_seq(struct gs101_seq_op *ops, size_t max);
const char *gs101_vg_fault_plane(u64 addr, u32 base_y, u32 base_c, u32 src_size,
				 u32 in_ctrl);

#endif

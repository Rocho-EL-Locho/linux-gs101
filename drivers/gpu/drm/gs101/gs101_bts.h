/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Clock and bandwidth demand of the display (phase 5f): Android's
 * exynos_drm_bts.c and drivers/bts/exynos-bts.c as a pure calculation for
 * our fixed display path (DECON0, 1080x2400, DSC with two encoders,
 * command mode). Tested in gs101_vg_test.c.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_BTS_H__
#define __GS101_BTS_H__

#include <linux/types.h>

/* DISP clock without a request: the bootloader level, no other user */
#define GS101_DISP_BOOT_KHZ	400000

struct gs101_bts_layer {
	u8 ch;		/* DPP channel; two channels each share an AXI port */
	u8 bpp;		/* bits per pixel incl. padding (gs101_vg_fmt.bpp, RGB 32) */
	bool rot;	/* turned by 90 degrees */
	u32 src_w;	/* in the buffer, not rotated */
	u32 src_h;
	u32 dst_y;
	u32 dst_w;
	u32 dst_h;
};

struct gs101_bts_need {
	u32 disp_khz;	/* calculated demand */
	u32 disp_level;	/* the lowest level that covers it, 0 = none does */
	u32 int_khz;	/* bus clock Android would ask for */
	u32 mif_khz;	/* memory clock from the bandwidth */
	u32 mif_level;	/* memory level that also covers int_khz, 0 = the lowest is enough */
};

/* gs101_drm.bts */
enum gs101_bts_mode {
	GS101_BTS_FIXED,	/* 0 and 1: no request, the demand is only shown */
	GS101_BTS_CALC,
	GS101_BTS_REQUEST,	/* raise if a video needs more */
	GS101_BTS_LOWER,	/* also below the level of the bootloader */
};

/* Clocks requested for a CRTC state; 0 = no request, level as without the driver */
struct gs101_qos_req {
	u32 disp_khz;
	u32 mif_khz;
};

bool gs101_bts_is_disp_level(u32 khz);
int gs101_bts_decide(unsigned int mode, u32 base_khz, const struct gs101_bts_need *need,
		     bool video, const struct gs101_qos_req *old,
		     struct gs101_qos_req *req, const char **why);
void gs101_bts_calc(const struct gs101_bts_layer *l, unsigned int n, unsigned int hz,
		    struct gs101_bts_need *need);

#endif

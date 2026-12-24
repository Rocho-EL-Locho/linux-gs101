/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Window plan (phase 5f): which DPP channel lies in which DECON window and
 * how it is blended. DRM plane and channel are not the same object here: a
 * plane gets the channel that fits its format, so that both planes can offer
 * all formats and the compositor may put the video on either of them.
 * Pure, tested in gs101_vg_test.c.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_PLAN_H__
#define __GS101_PLAN_H__

#include <linux/types.h>

#include "gs101_seq.h"
#include "gs101_vg.h"

#define GS101_PLANES		2
/* window of the topmost plane; the one below gets the next lower window */
#define GS101_PLAN_WIN(slot)	(GS101_BOOT_WIN - (slot))

struct gs101_plan_plane {
	bool visible;
	bool yuv;
	bool has_alpha;		/* format with alpha channel */
	unsigned int zpos;
	u16 alpha;		/* DRM_BLEND_ALPHA_OPAQUE = opaque */
	u16 blend;		/* DRM_MODE_BLEND_* */
	u32 x;			/* on the screen */
	u32 y;
	u32 w;
	u32 h;
};

struct gs101_win {
	bool on;
	u8 ch;			/* DPP channel */
	u32 func0;		/* WIN_FUNC_CON_0 */
	u32 func1;		/* WIN_FUNC_CON_1 */
	u32 start;		/* WIN_START_POSITION */
	u32 end;		/* WIN_END_POSITION */
	u32 color0;		/* WIN_COLORMAP_0, colour window (@color) only */
	u32 color1;
	bool color;		/* colour instead of a channel (test window) */
};

struct gs101_plan {
	struct gs101_win win[GS101_PLANES];	/* [0] = window 5 = topmost */
	u8 channels;				/* BIT(channel) in use */
	s8 plane_ch[GS101_PLANES];		/* channel of each plane or -1 */
};

#define GS101_PLAN_OPS		(GS101_PLANES * 8)

/*
 * Window test (debugfs "fenster-test"): a second window without a second DMA.
 * The colour window has no memory access (WIN_MAPCOLOR_EN), like Android's
 * decon_set_color_map().
 */
enum gs101_win_test_mode {
	GS101_WIN_TEST_OFF,
	GS101_WIN_TEST_USER,	/* surface alone, but USER_DEFINED instead of COPY */
	GS101_WIN_TEST_BELOW,	/* colour below the surface, visible where it is transparent */
	GS101_WIN_TEST_ABOVE,	/* colour on top of the surface */
};

struct gs101_win_test {
	enum gs101_win_test_mode mode;
	u32 x;
	u32 y;
	u32 w;
	u32 h;
	u32 rgb;		/* 0xRRGGBB */
};

int gs101_win_test_parse(const char *buf, struct gs101_win_test *t);
/* false = plan unchanged (off, or no window free) */
bool gs101_win_test_apply(const struct gs101_win_test *t, struct gs101_plan *plan);

int gs101_plan_make(const struct gs101_plan_plane *p, u32 mode_w, u32 mode_h,
		    struct gs101_plan *plan, const char **why);
void gs101_plan_default(struct gs101_plan *plan);
/* Without the window of @ch; false = nothing would be left (plan unchanged) */
bool gs101_plan_drop(struct gs101_plan *plan, u8 ch);
bool gs101_plan_same_windows(const struct gs101_plan *a, const struct gs101_plan *b);
int gs101_plan_seq(const struct gs101_plan *plan, struct gs101_seq_op *ops, size_t max);

#endif

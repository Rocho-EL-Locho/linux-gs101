// SPDX-License-Identifier: GPL-2.0-only
/*
 * Window plan (gs101_plan.h). Blending after Android's
 * decon_reg_set_win_bnd_function() (cal_9845/decon_reg.c:1710-1752) and
 * exynos_drm_decon.c:670-680, window registers after
 * decon_reg_set_window_control() (decon_reg.c:2020-2034).
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/array_size.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/string.h>
#include <drm/drm_blend.h>

#include "gs101_hw.h"
#include "gs101_plan.h"
#include "gs101_regs.h"

#define GS101_WIN_FUNC_COPY	0x00000102	/* PD_FUNC_COPY, as the bootloader (init seq) */

static u32 gs101_win_pos(u32 x, u32 y)
{
	return y << 16 | x;
}

/*
 * One window. @bottom: nothing below it. Android then forces "none" for an
 * opaque plane (exynos_drm_decon.c:675). The surface alone on the full screen
 * keeps the bootloader's "copy" - the picture is the same and the registers
 * are those of the last years.
 */
static int gs101_plan_win(const struct gs101_plan_plane *p, bool bottom, bool alone,
			  u32 mode_w, u32 mode_h, struct gs101_win *w, const char **why)
{
	u32 alpha = DIV_ROUND_CLOSEST(p->alpha * 0xff, 0xffff);
	u32 blend = p->blend;

	w->on = true;
	w->ch = p->yuv ? GS101_CH_VG : GS101_CH_UI;
	w->start = gs101_win_pos(p->x, p->y);
	w->end = gs101_win_pos(p->x + p->w - 1, p->y + p->h - 1);

	if (alone && !p->yuv && alpha == 0xff && !p->x && !p->y &&
	    p->w == mode_w && p->h == mode_h) {
		w->func0 = GS101_WIN_FUNC_COPY;
		w->func1 = 0;
		return 0;
	}

	if (bottom && alpha == 0xff)
		blend = DRM_MODE_BLEND_PIXEL_NONE;

	/*
	 * "None" with a transparent plane: Android's coefficients (alpha0, 0)
	 * drop what lies below. DRM wants it mixed in with the plane alpha; for
	 * a format without alpha channel that is the premultiplied case (the
	 * channel delivers the frame alpha 0xFF). With alpha channel the
	 * hardware cannot ignore the pixel alpha for the background only.
	 */
	if (blend == DRM_MODE_BLEND_PIXEL_NONE && alpha != 0xff) {
		if (p->has_alpha) {
			*why = "plane alpha with blend mode none";
			return -EINVAL;
		}
		blend = DRM_MODE_BLEND_PREMULTI;
	}

	w->func0 = WIN_ALPHA0(alpha) | WIN_FUNC_USER_DEFINED | WIN_ALPHA_MULT_SRC_AF;
	switch (blend) {
	case DRM_MODE_BLEND_PIXEL_NONE:
		w->func1 = WIN_COEF(WIN_COEF_PLANE_ALPHA0, WIN_COEF_ZERO,
				    WIN_COEF_PLANE_ALPHA0, WIN_COEF_ZERO);
		break;
	case DRM_MODE_BLEND_COVERAGE:
		w->func1 = WIN_COEF(WIN_COEF_ALPHA_MULT, WIN_COEF_1_M_ALPHA_MULT,
				    WIN_COEF_ALPHA_MULT, WIN_COEF_1_M_ALPHA_MULT);
		break;
	case DRM_MODE_BLEND_PREMULTI:
		w->func1 = WIN_COEF(WIN_COEF_PLANE_ALPHA0, WIN_COEF_1_M_ALPHA_MULT,
				    WIN_COEF_PLANE_ALPHA0, WIN_COEF_1_M_ALPHA_MULT);
		break;
	default:
		*why = "blend mode";
		return -EINVAL;
	}
	return 0;
}

/*
 * Plan for the @p[GS101_PLANES] planes. The higher zpos lies on top, on a tie
 * the higher plane index (like drm_atomic_normalize_zpos()). -EINVAL if two
 * planes need the same channel; the compositor then uses the GPU.
 */
int gs101_plan_make(const struct gs101_plan_plane *p, u32 mode_w, u32 mode_h,
		    struct gs101_plan *plan, const char **why)
{
	unsigned int top, slot, k, n;
	int ret;

	memset(plan, 0, sizeof(*plan));
	*why = NULL;
	for (k = 0; k < GS101_PLANES; k++)
		plan->plane_ch[k] = -1;

	n = p[0].visible + p[1].visible;
	if (!n) {
		*why = "no visible plane";
		return -EINVAL;
	}
	top = p[0].zpos > p[1].zpos ? 0 : 1;
	if (!p[top].visible)
		top = !top;

	for (slot = 0; slot < n; slot++) {
		k = slot ? !top : top;
		if (p[k].w == 0 || p[k].h == 0 || (u64)p[k].x + p[k].w > mode_w ||
		    (u64)p[k].y + p[k].h > mode_h) {
			*why = "plane off the screen";
			return -EINVAL;
		}
		ret = gs101_plan_win(&p[k], slot == n - 1, n == 1, mode_w, mode_h,
				     &plan->win[slot], why);
		if (ret)
			return ret;
		if (plan->channels & BIT(plan->win[slot].ch)) {
			*why = "two planes for one channel";
			return -EINVAL;
		}
		plan->channels |= BIT(plan->win[slot].ch);
		plan->plane_ch[k] = plan->win[slot].ch;
	}
	return 0;
}

/* State after gs101_decon_init_seq() and as left by the bootloader */
void gs101_plan_default(struct gs101_plan *plan)
{
	memset(plan, 0, sizeof(*plan));
	plan->win[0].on = true;
	plan->win[0].ch = GS101_CH_UI;
	plan->win[0].func0 = GS101_WIN_FUNC_COPY;
	plan->win[0].end = gs101_win_pos(GS101_MODE_W - 1, GS101_MODE_H - 1);
	plan->channels = BIT(GS101_CH_UI);
	plan->plane_ch[0] = GS101_CH_UI;
	plan->plane_ch[1] = -1;
}

bool gs101_plan_drop(struct gs101_plan *plan, u8 ch)
{
	unsigned int i;

	if (!(plan->channels & ~BIT(ch)))
		return false;
	for (i = 0; i < GS101_PLANES; i++) {
		if (plan->win[i].on && plan->win[i].ch == ch)
			memset(&plan->win[i], 0, sizeof(plan->win[i]));
		if (plan->plane_ch[i] == ch)
			plan->plane_ch[i] = -1;
	}
	plan->channels &= ~BIT(ch);
	return true;
}

/* "off", "user", "below X Y W H RRGGBB" or "above X Y W H RRGGBB" */
int gs101_win_test_parse(const char *buf, struct gs101_win_test *t)
{
	char mode[8], extra;
	int n;

	memset(t, 0, sizeof(*t));
	n = sscanf(buf, "%7s %u %u %u %u %x %c", mode, &t->x, &t->y, &t->w, &t->h,
		   &t->rgb, &extra);
	if (n == 1 && !strcmp(mode, "off")) {
		t->mode = GS101_WIN_TEST_OFF;
		return 0;
	}
	if (n == 1 && !strcmp(mode, "user")) {
		t->mode = GS101_WIN_TEST_USER;
		return 0;
	}
	if (n != 6)
		return -EINVAL;
	if (!strcmp(mode, "below"))
		t->mode = GS101_WIN_TEST_BELOW;
	else if (!strcmp(mode, "above"))
		t->mode = GS101_WIN_TEST_ABOVE;
	else
		return -EINVAL;
	if (!t->w || !t->h || t->rgb > 0xffffff ||
	    (u64)t->x + t->w > GS101_MODE_W || (u64)t->y + t->h > GS101_MODE_H)
		return -EINVAL;
	return 0;
}

bool gs101_win_test_apply(const struct gs101_win_test *t, struct gs101_plan *plan)
{
	const u32 func0 = WIN_ALPHA0(0xff) | WIN_FUNC_USER_DEFINED | WIN_ALPHA_MULT_SRC_AF;
	const u32 none = WIN_COEF(WIN_COEF_PLANE_ALPHA0, WIN_COEF_ZERO,
				  WIN_COEF_PLANE_ALPHA0, WIN_COEF_ZERO);
	const u32 premulti = WIN_COEF(WIN_COEF_PLANE_ALPHA0, WIN_COEF_1_M_ALPHA_MULT,
				      WIN_COEF_PLANE_ALPHA0, WIN_COEF_1_M_ALPHA_MULT);
	struct gs101_win surface = plan->win[0];
	const struct gs101_win color = {
		.on = true,
		/* like Android the channel of the plane that is not used */
		.ch = GS101_CH_VG,
		.func0 = func0,
		.func1 = none,
		.start = gs101_win_pos(t->x, t->y),
		.end = gs101_win_pos(t->x + t->w - 1, t->y + t->h - 1),
		/* 8 bits per colour (decon_reg_set_win_mapcolor(), in_bpc 8) */
		.color0 = WIN_COLORMAP_AR(0xff, t->rgb >> 16 & 0xff),
		.color1 = WIN_COLORMAP_GB(t->rgb >> 8 & 0xff, t->rgb & 0xff),
		.color = true,
	};

	if (t->mode == GS101_WIN_TEST_OFF || !surface.on || plan->win[1].on ||
	    surface.ch != GS101_CH_UI)
		return false;

	surface.func0 = func0;
	switch (t->mode) {
	case GS101_WIN_TEST_BELOW:
		surface.func1 = premulti;
		plan->win[0] = surface;
		plan->win[1] = color;
		break;
	case GS101_WIN_TEST_ABOVE:
		surface.func1 = none;
		plan->win[0] = color;
		plan->win[1] = surface;
		break;
	default:
		surface.func1 = none;
		plan->win[0] = surface;
		break;
	}
	return true;
}

static bool gs101_win_same(const struct gs101_win *a, const struct gs101_win *b)
{
	if (a->on != b->on)
		return false;
	return !a->on ||
	       (a->ch == b->ch && a->func0 == b->func0 && a->func1 == b->func1 &&
		a->start == b->start && a->end == b->end && a->color == b->color &&
		a->color0 == b->color0 && a->color1 == b->color1);
}

/* true = the DECON windows need not be written again */
bool gs101_plan_same_windows(const struct gs101_plan *a, const struct gs101_plan *b)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(a->win); i++)
		if (!gs101_win_same(&a->win[i], &b->win[i]))
			return false;
	return true;
}

/*
 * decon_reg_set_window_control() per window in use, WIN_EN off for the other.
 * Takes effect with the next shadow update (all window bits, gs101_shd_up_req).
 */
int gs101_plan_seq(const struct gs101_plan *plan, struct gs101_seq_op *ops, size_t max)
{
	struct gs101_seq s = { .ops = ops, .max = max };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(plan->win); i++) {
		const struct gs101_win *w = &plan->win[i];
		u16 off = DECON_WIN_OFFSET(GS101_PLAN_WIN(i));

		if (!w->on) {
			seq_w(&s, GS101_RG_WINCON, off + WINCON_CON_WIN, 0);
			continue;
		}
		seq_w(&s, GS101_RG_WIN, off + WIN_FUNC_CON_0, w->func0);
		seq_w(&s, GS101_RG_WIN, off + WIN_FUNC_CON_1, w->func1);
		seq_w(&s, GS101_RG_WIN, off + WIN_START_POSITION, w->start);
		seq_w(&s, GS101_RG_WIN, off + WIN_END_POSITION, w->end);
		seq_w(&s, GS101_RG_WIN, off + WIN_START_TIME_CON, 0);
		seq_w(&s, GS101_RG_WIN, off + WIN_COLORMAP_0, w->color0);
		seq_w(&s, GS101_RG_WIN, off + WIN_COLORMAP_1, w->color1);
		seq_w(&s, GS101_RG_WINCON, off + WINCON_CON_WIN,
		      WIN_CHMAP(w->ch) | (w->color ? WIN_MAPCOLOR_EN : 0) | WIN_EN);
	}
	return seq_end(&s);
}

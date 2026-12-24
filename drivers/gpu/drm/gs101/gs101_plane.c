// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM planes of the gs101 (gs101_plane.h). Without gs101_drm.video_ebene
 * there is only the primary plane, exactly as before phase 5f: RGB, full
 * screen, no additional properties. With it there are two equal planes that
 * both take the surface (RGB, channel L0) or a video (YUV, channel L1); the
 * compositor may choose freely, but only one of each kind at a time.
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/module.h>
#include <linux/samsung-iommu.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_rect.h>

#include "gs101_hw.h"
#include "gs101_plane.h"

bool gs101_video_ebene;
module_param_named(video_ebene, gs101_video_ebene, bool, 0644);
MODULE_PARM_DESC(video_ebene, "zweite Anzeige-Ebene für Videos (Phase 5f): beim Laden 1 = anbieten; zur Laufzeit 0 = ablehnen, der Compositor nimmt dann die GPU (Notschalter)");

static bool gs101_vg_scaler = true;
module_param_named(vg_skalierer, gs101_vg_scaler, bool, 0644);
MODULE_PARM_DESC(vg_skalierer, "Skalierer der Video-Ebene (Vorgabe 1; 0 = nur 1:1, sonst GPU)");

enum gs101_vg_rotation {
	GS101_VG_ROT_OFF,
	GS101_VG_ROT_ANDROID,		/* the bits as Android's driver sets them */
	GS101_VG_ROT_DRM,		/* what DRM means, measured on the phone */
};

static unsigned int gs101_vg_rotation = GS101_VG_ROT_DRM;
module_param_named(vg_drehung, gs101_vg_rotation, uint, 0644);
MODULE_PARM_DESC(vg_drehung, "Drehung und Spiegelung der Video-Ebene (Vorgabe 2 = wie DRM sie meint, am Gerät gemessen; 0 = ablehnen, 1 = Bits wie in Androids Treiber, dann 90° und 270° sowie die Spiegelungen vertauscht)");

static inline struct gs101_plane *to_gs101_plane(struct drm_plane *plane)
{
	return container_of(plane, struct gs101_plane, base);
}

struct gs101_dpp *gs101_plane_dpp(struct drm_plane *plane)
{
	return to_gs101_plane(plane)->dpp;
}

/* without video_ebene only the first two */
#define GS101_RGB_FORMATS	2
static const u32 gs101_plane_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
};

/* Channel L0: RGB, full screen, 1:1 */
static int gs101_plane_check_rgb(struct drm_plane_state *ps, const struct drm_crtc_state *cs)
{
	struct gs101_layout l = {
		.fb_width = ps->fb->width,
		.fb_height = ps->fb->height,
		.pitch = ps->fb->pitches[0],
		.cpp = ps->fb->format->cpp[0],
		.src_x = ps->src.x1 >> 16,
		.src_y = ps->src.y1 >> 16,
		.src_w = drm_rect_width(&ps->src) >> 16,
		.src_h = drm_rect_height(&ps->src) >> 16,
		.mode_w = cs->mode.hdisplay,
		.mode_h = cs->mode.vdisplay,
	};
	dma_addr_t addr;
	int ret;

	if (gs101_vg_rot(ps->rotation)) {
		drm_dbg_kms(ps->plane->dev, "Ebene abgelehnt: RGB nur ungedreht\n");
		return -EINVAL;
	}
	ret = gs101_dpp_check_layout(&l);
	if (ret) {
		drm_dbg_kms(ps->plane->dev,
			    "Ebene abgelehnt: fb %ux%u pitch %u cpp %u src %u,%u %ux%u\n",
			    l.fb_width, l.fb_height, l.pitch, l.cpp,
			    l.src_x, l.src_y, l.src_w, l.src_h);
		return ret;
	}

	addr = drm_fb_dma_get_gem_addr(ps->fb, ps, 0);
	ret = gs101_dpp_check_addr(addr, (u64)ps->fb->pitches[0] * ps->fb->height);
	if (ret)
		drm_dbg_kms(ps->plane->dev,
			    "Ebene abgelehnt: Puffer bei %pad nicht unter 4 GiB\n", &addr);
	return ret;
}

/*
 * Video frame as the channel reads it. The base addresses are those of the
 * buffer, cropping goes through RDMA_SRC_OFFSET as on Android;
 * drm_fb_dma_get_gem_addr() would already add src_x/src_y.
 */
int gs101_plane_vg_frame(const struct drm_plane_state *ps, u32 csc, struct gs101_vg_frame *f,
			 const char **why)
{
	struct drm_framebuffer *fb = ps->fb;
	struct drm_gem_dma_object *y = drm_fb_dma_get_gem_obj(fb, 0);
	struct drm_gem_dma_object *c = drm_fb_dma_get_gem_obj(fb, 1);
	const struct drm_rect src = gs101_vg_src(&ps->src);

	memset(f, 0, sizeof(*f));
	*why = "video buffer";
	if (!y || !c)
		return -EINVAL;
	*f = (struct gs101_vg_frame) {
		.fmt = gs101_vg_format(fb->format->format),
		.addr_y = y->dma_addr + fb->offsets[0],
		.addr_c = c->dma_addr + fb->offsets[1],
		.pitch_y = fb->pitches[0],
		.pitch_c = fb->pitches[1],
		.buf_h = fb->height,
		.src_x = src.x1,
		.src_y = src.y1,
		.src_w = drm_rect_width(&src),
		.src_h = drm_rect_height(&src),
		.dst_x = ps->dst.x1,
		.dst_y = ps->dst.y1,
		.dst_w = drm_rect_width(&ps->dst),
		.dst_h = drm_rect_height(&ps->dst),
		.csc = csc,
		.rot = READ_ONCE(gs101_vg_rotation) == GS101_VG_ROT_ANDROID ?
		       gs101_vg_rot_android(ps->rotation) : gs101_vg_rot(ps->rotation),
	};
	*why = NULL;
	return 0;
}

/*
 * The switches apply to new pictures. The same picture again must pass,
 * otherwise the driver could not leave the hibernation with it. Nor may they
 * keep the display dark after the system sleep or a recovery, where the saved
 * state comes back.
 */
static bool gs101_plane_new_picture(const struct drm_plane_state *ps,
				    const struct drm_plane_state *old)
{
	return ps->fb != old->fb && !ps->state->duplicated;
}

/* Channel L1: YUV anywhere on the screen */
static int gs101_plane_check_yuv(const struct drm_plane_state *ps,
				 const struct drm_plane_state *old,
				 const struct gs101_vg_color *color,
				 const struct drm_crtc_state *cs, const char **why)
{
	struct drm_device *drm = ps->plane->dev;
	struct gs101_vg_frame f;
	int ret;

	ret = gs101_plane_vg_frame(ps, color->csc, &f, why);
	if (ret)
		return ret;
	if (gs101_plane_new_picture(ps, old)) {
		*why = "video_ebene=0";
		if (!READ_ONCE(gs101_video_ebene))
			return -EINVAL;
		*why = "channel L1 not usable";
		if (!gs101_dpp_vg_usable(to_gs101_plane(ps->plane)->dpp))
			return -EINVAL;
		*why = "vg_skalierer=0";
		if (!READ_ONCE(gs101_vg_scaler) && gs101_vg_is_scaled(&f))
			return -EINVAL;
		*why = "vg_drehung=0";
		if (READ_ONCE(gs101_vg_rotation) == GS101_VG_ROT_OFF && f.rot)
			return -EINVAL;
		*why = "vg_lut=0";
		if (color->lut && !gs101_color_lut_allowed())
			return -EINVAL;
	}
	/*
	 * Only with translation: a wrong size or address then ends in a page
	 * fault of the SysMMU and not in foreign memory.
	 */
	*why = "SysMMU does not translate";
	if (samsung_iommu_client_mode(drm_dev_dma_dev(drm)) != SAMSUNG_IOMMU_UEBERSETZUNG)
		return -EINVAL;
	return gs101_vg_check(&f, cs->mode.hdisplay, cs->mode.vdisplay, why);
}

static int gs101_plane_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	const struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct gs101_vg_color color;
	struct drm_crtc_state *cs;
	const char *why;
	bool yuv;
	int ret;

	if (!ps->crtc)
		return 0;
	yuv = ps->fb && ps->fb->format->is_yuv;
	cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs,
						  yuv ? DRM_PLANE_NO_SCALING / GS101_VG_SCALE_UP :
							DRM_PLANE_NO_SCALING,
						  yuv ? DRM_PLANE_NO_SCALING * GS101_VG_SCALE_DOWN :
							DRM_PLANE_NO_SCALING,
						  yuv, false);
	if (ret || !ps->visible)
		return ret;

	ret = gs101_plane_color(state, ps, &color, &why);
	if (!ret && yuv)
		ret = gs101_plane_check_yuv(ps, old, &color, cs, &why);
	if (ret)
		drm_dbg_kms(plane->dev, "Ebene %u abgelehnt: %s (%p4cc %ux%u, Pitch %u/%u)\n",
			    plane->index, why, &ps->fb->format->format, ps->fb->width,
			    ps->fb->height, ps->fb->pitches[0], ps->fb->pitches[1]);
	if (ret || yuv)
		return ret;
	if (plane->type != DRM_PLANE_TYPE_PRIMARY && !READ_ONCE(gs101_video_ebene) &&
	    gs101_plane_new_picture(ps, old)) {
		drm_dbg_kms(plane->dev, "Ebene abgelehnt: video_ebene=0\n");
		return -EINVAL;
	}
	return gs101_plane_check_rgb(ps, cs);
}

static void gs101_plane_atomic_update(struct drm_plane *plane,
				      struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct gs101_vg_color color;
	const char *why;

	if (!ps->visible || !ps->fb)
		return;
	/* the check has already accepted it */
	if (!WARN_ON_ONCE(gs101_plane_color(state, ps, &color, &why)))
		gs101_dpp_update(gs101_plane_dpp(plane), ps, &color);
}

/*
 * Nothing to do here: the window goes off with the window plan in the flush of
 * the CRTC, and the channels are reset by the DECON after its stop
 * (gs101_dpp_stop) - at that time the DRM core has no plane to call for, and
 * the domain may already be off.
 */
static void gs101_plane_atomic_disable(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
}

static const struct drm_plane_helper_funcs gs101_plane_helper_funcs = {
	.atomic_check = gs101_plane_atomic_check,
	.atomic_update = gs101_plane_atomic_update,
	.atomic_disable = gs101_plane_atomic_disable,
};

static const struct drm_plane_funcs gs101_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

/*
 * Window plan and clock demand of the new CRTC state, from all planes on the
 * CRTC (also those that are not part of this commit). Called from the CRTC
 * check, after the plane checks have set "visible".
 */
int gs101_planes_plan(struct drm_crtc_state *cs, struct gs101_plan *plan,
		      struct gs101_bts_need *need, const char **why)
{
	struct gs101_plan_plane p[GS101_PLANES] = { };
	struct gs101_bts_layer l[GS101_PLANES];
	const struct drm_plane_state *ps;
	struct drm_plane *plane;
	unsigned int n = 0;
	int ret;

	drm_atomic_crtc_state_for_each_plane_state(plane, ps, cs) {
		const struct gs101_vg_fmt *fmt;
		unsigned int i = drm_plane_index(plane);
		struct drm_rect src;

		if (WARN_ON_ONCE(i >= GS101_PLANES) || !ps->visible || !ps->fb)
			continue;
		p[i] = (struct gs101_plan_plane) {
			.visible = true,
			.yuv = ps->fb->format->is_yuv,
			.has_alpha = ps->fb->format->has_alpha,
			.zpos = ps->zpos,
			.alpha = ps->alpha,
			.blend = ps->pixel_blend_mode,
			.x = ps->dst.x1,
			.y = ps->dst.y1,
			.w = drm_rect_width(&ps->dst),
			.h = drm_rect_height(&ps->dst),
		};
		fmt = gs101_vg_format(ps->fb->format->format);
		if (fmt)	/* as in gs101_plane_vg_frame() */
			src = gs101_vg_src(&ps->src);
		else
			drm_rect_fp_to_int(&src, &ps->src);
		l[n++] = (struct gs101_bts_layer) {
			.ch = fmt ? GS101_CH_VG : GS101_CH_UI,
			.bpp = fmt ? fmt->bpp : 32,
			.rot = gs101_vg_rot(ps->rotation) & GS101_VG_ROT,
			.src_w = drm_rect_width(&src),
			.src_h = drm_rect_height(&src),
			.dst_y = ps->dst.y1,
			.dst_w = drm_rect_width(&ps->dst),
			.dst_h = drm_rect_height(&ps->dst),
		};
	}
	ret = gs101_plan_make(p, cs->mode.hdisplay, cs->mode.vdisplay, plan, why);
	if (ret)
		return ret;
	gs101_bts_calc(l, n, gs101_mode_hz(drm_mode_vrefresh(&cs->mode)), need);
	return 0;
}

/* Primary plane first: its index is 0 */
int gs101_planes_init(struct drm_device *drm, struct gs101_plane *planes,
		      struct gs101_dpp *dpp)
{
	unsigned int i, n = READ_ONCE(gs101_video_ebene) ? GS101_PLANES : 1;
	unsigned int formats = n > 1 && gs101_dpp_vg_usable(dpp) ?
			       ARRAY_SIZE(gs101_plane_formats) : GS101_RGB_FORMATS;
	int ret;

	for (i = 0; i < n; i++) {
		struct drm_plane *plane = &planes[i].base;

		planes[i].dpp = dpp;
		ret = drm_universal_plane_init(drm, plane, 0, &gs101_plane_funcs,
					       gs101_plane_formats, formats, NULL,
					       i ? DRM_PLANE_TYPE_OVERLAY :
						   DRM_PLANE_TYPE_PRIMARY, NULL);
		if (ret)
			return ret;
		drm_plane_helper_add(plane, &gs101_plane_helper_funcs);
		if (n == 1)
			break;
		ret = drm_plane_create_zpos_property(plane, i, 0, GS101_PLANES - 1) ?:
		      drm_plane_create_alpha_property(plane) ?:
		      drm_plane_create_blend_mode_property(plane,
							   BIT(DRM_MODE_BLEND_PIXEL_NONE) |
							   BIT(DRM_MODE_BLEND_PREMULTI) |
							   BIT(DRM_MODE_BLEND_COVERAGE));
		if (ret)
			return ret;
		if (formats == GS101_RGB_FORMATS)
			continue;
		/* default as on Android without a statement: BT.601, limited */
		ret = drm_plane_create_rotation_property(plane, DRM_MODE_ROTATE_0,
							 DRM_MODE_ROTATE_MASK |
							 DRM_MODE_REFLECT_MASK) ?:
		      drm_plane_create_color_properties(plane,
							BIT(DRM_COLOR_YCBCR_BT601) |
							BIT(DRM_COLOR_YCBCR_BT709) |
							BIT(DRM_COLOR_YCBCR_BT2020),
							BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
							BIT(DRM_COLOR_YCBCR_FULL_RANGE),
							DRM_COLOR_YCBCR_BT601,
							DRM_COLOR_YCBCR_LIMITED_RANGE) ?:
		      gs101_color_pipeline_init(plane);
		if (ret)
			return ret;
	}
	if (n > 1)
		drm_info(drm, "Video-Ebene angeboten (video_ebene=1, %s)\n",
			 formats > GS101_RGB_FORMATS ? "RGB und NV12/NV21" : "nur RGB, L1 fehlt");
	return 0;
}

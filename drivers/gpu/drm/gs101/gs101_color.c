// SPDX-License-Identifier: GPL-2.0-only
/*
 * COLOR_PIPELINE of the planes (phase 5f step 8): "Fixed Matrix" (the CSC
 * block of the DPP) followed by "1D LUT" (its HDR block). Both exist only in
 * the video channel L1, so with an RGB picture everything must be bypassed.
 *
 * KWin 6.8 puts a video on a plane only through such a pipeline, and needs
 * the curve as well: videos count as BT.1886, KWin blends in gamma 2.2. It
 * combines all steps after the matrix into one table (SIZE >= 128).
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <drm/drm_atomic.h>
#include <drm/drm_colorop.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_plane.h>
#include <drm/drm_property.h>

#include "gs101_plane.h"
#include "gs101_vg.h"

static bool gs101_vg_lut_on = true;
module_param_named(vg_lut, gs101_vg_lut_on, bool, 0644);
MODULE_PARM_DESC(vg_lut, "Farbkette der Video-Ebene (COLOR_PIPELINE; Vorgabe 1): beim Laden 0 = nicht anbieten; zur Laufzeit 0 = neue Bilder mit Kurve ablehnen, sonst GPU");

bool gs101_color_lut_allowed(void)
{
	return READ_ONCE(gs101_vg_lut_on);
}

static const struct drm_colorop_funcs gs101_colorop_funcs = {
	.destroy = drm_colorop_destroy,
};

/* Freed by drm_mode_config_cleanup(), also after an error in here */
int gs101_color_pipeline_init(struct drm_plane *plane)
{
	const u64 matrices = BIT(DRM_COLOROP_FM_YCBCR601_FULL_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR601_LIMITED_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR709_FULL_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR709_LIMITED_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR2020_NC_FULL_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR2020_NC_LIMITED_RGB);
	struct drm_prop_enum_list pipeline = { .name = "Fixed Matrix + 1D LUT" };
	struct drm_device *drm = plane->dev;
	struct drm_colorop *matrix, *lut;
	int ret;

	if (!gs101_color_lut_allowed())
		return 0;
	matrix = kzalloc_obj(*matrix);
	if (!matrix)
		return -ENOMEM;
	ret = drm_plane_colorop_fixed_matrix_init(drm, matrix, plane, &gs101_colorop_funcs,
						  matrices, DRM_COLOROP_FLAG_ALLOW_BYPASS);
	if (ret)
		goto err_matrix;
	lut = kzalloc_obj(*lut);
	if (!lut)
		return -ENOMEM;
	ret = drm_plane_colorop_curve_1d_lut_init(drm, lut, plane, &gs101_colorop_funcs,
						  GS101_VG_LUT,
						  DRM_COLOROP_LUT1D_INTERPOLATION_LINEAR,
						  DRM_COLOROP_FLAG_ALLOW_BYPASS);
	if (ret)
		goto err_lut;
	drm_colorop_set_next_property(matrix, lut);
	pipeline.type = matrix->base.id;
	return drm_plane_create_color_pipeline_property(plane, &pipeline, 1);

	/* on the list of the device only if the object got its ID */
err_lut:
	if (!lut->dev)
		kfree(lut);
	return ret;
err_matrix:
	if (!matrix->dev)
		kfree(matrix);
	return ret;
}

/*
 * State of @op for this commit. If it is not part of it, the current one
 * counts: the check holds the lock of the plane, and in the commit tail the
 * next commit only swaps its states after drm_atomic_helper_commit_hw_done().
 */
static const struct drm_colorop_state *gs101_colorop_state(struct drm_atomic_commit *state,
							   struct drm_colorop *op)
{
	return drm_atomic_get_new_colorop_state(state, op) ?: op->state;
}

/* Matrix and curve for the picture of @ps; without a pipeline the legacy properties */
int gs101_plane_color(struct drm_atomic_commit *state, const struct drm_plane_state *ps,
		      struct gs101_vg_color *c, const char **why)
{
	bool yuv = ps->fb->format->is_yuv, matrix = false;
	struct drm_colorop *op;

	memset(c, 0, sizeof(*c));
	if (!ps->color_pipeline) {
		/* a client with pipelines does not see COLOR_ENCODING and COLOR_RANGE */
		*why = "YUV without a matrix";
		if (yuv && state->plane_color_pipeline)
			return -EINVAL;
		c->csc = gs101_vg_csc(ps->color_encoding, ps->color_range);
		return 0;
	}
	for (op = ps->color_pipeline; op; op = op->next) {
		const struct drm_colorop_state *os = gs101_colorop_state(state, op);

		if (os->bypass)
			continue;
		if (!yuv) {
			/*
			 * Left over from a compositor that died with a video on
			 * this plane. A client without pipelines cannot see or
			 * bypass it, rejecting would keep its screen black. L0
			 * has none of these blocks, so ignoring it is right.
			 */
			if (!state->plane_color_pipeline)
				continue;
			*why = "colour pipeline with RGB";
			return -EINVAL;
		}
		switch (op->type) {
		case DRM_COLOROP_FIXED_MATRIX:
			*why = "matrix";
			if (gs101_vg_csc_fixed(os->fixed_matrix_type, &c->csc))
				return -EINVAL;
			matrix = true;
			break;
		case DRM_COLOROP_1D_LUT:
			*why = "curve missing, falling or not the same for R, G and B";
			if (!os->data || gs101_vg_lut(os->data->data, c->eotf))
				return -EINVAL;
			c->lut = true;
			break;
		default:
			*why = "colorop";
			return -EINVAL;
		}
	}
	*why = "YUV without a matrix";
	return yuv && !matrix ? -EINVAL : 0;
}

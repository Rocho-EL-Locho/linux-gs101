/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * DRM planes and DPP channels (phase 5f). The planes (gs101_plane.c) only
 * check and describe; the channels L0/L1 (gs101_dpp.c) carry the hardware
 * state. Which plane uses which channel is decided per commit by the window
 * plan in the CRTC state (gs101_plan.c), which the DECON programs.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_PLANE_H__
#define __GS101_PLANE_H__

#include <drm/drm_plane.h>

#include "gs101_bts.h"
#include "gs101_plan.h"

struct drm_atomic_commit;
struct drm_crtc_state;
struct gs101_dpp;

struct gs101_plane {
	struct drm_plane base;
	struct gs101_dpp *dpp;
};

/* Switch gs101_drm.video_ebene */
extern bool gs101_video_ebene;

struct gs101_dpp *gs101_plane_dpp(struct drm_plane *plane);
int gs101_planes_init(struct drm_device *drm, struct gs101_plane *planes,
		      struct gs101_dpp *dpp);
int gs101_planes_plan(struct drm_crtc_state *cs, struct gs101_plan *plan,
		      struct gs101_bts_need *need, const char **why);
int gs101_plane_vg_frame(const struct drm_plane_state *ps, u32 csc, struct gs101_vg_frame *f,
			 const char **why);

/* gs101_color.c */
int gs101_color_pipeline_init(struct drm_plane *plane);
bool gs101_color_lut_allowed(void);
int gs101_plane_color(struct drm_atomic_commit *state, const struct drm_plane_state *ps,
		      struct gs101_vg_color *c, const char **why);

/* gs101_dpp.c: commit path only, after the CRTC has powered on the domain */
void gs101_dpp_update(struct gs101_dpp *dpp, struct drm_plane_state *ps,
		      const struct gs101_vg_color *color);
void gs101_dpp_stop(struct gs101_dpp *dpp);
/* channels that are no longer in @channels, after the windows have been written */
void gs101_dpp_idle(struct gs101_dpp *dpp, unsigned int channels);
/* channel L1 there and without too many errors since the last reset */
bool gs101_dpp_vg_usable(struct gs101_dpp *dpp);
/* all @channels (BIT(channel)) set up, not in reset state: the DECON may start */
bool gs101_dpp_ready(struct gs101_dpp *dpp, unsigned int channels);

/*
 * 5e.3 step 3: the DECON is the DMA device of the card (Android's
 * priv->iommu_client) and from step 4 on a client of the SysMMU. The device
 * link DPP → DECON enforces "DPP active ⇒ DECON active" (and thus later
 * "⇒ SysMMU programmed"); gs101_dpp_fault_dump() prints the state of the
 * channels on a SysMMU page fault.
 */
int gs101_dpp_link_decon(struct gs101_dpp *dpp, struct device *decon);
void gs101_dpp_unlink_decon(struct gs101_dpp *dpp);
void gs101_dpp_fault_dump(struct gs101_dpp *dpp, unsigned long iova);

#endif

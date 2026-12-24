/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Clock requests of the display (phase 5f step 6), after Android's
 * dpu_bts_update_resources() (exynos_drm_bts.c:871-925): raise before the
 * commit, lower after the new frame has started. The demand itself comes from
 * gs101_bts.c.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_QOS_H__
#define __GS101_QOS_H__

#include "gs101_bts.h"

struct drm_crtc_state;
struct seq_file;

void gs101_qos_init(void);
void gs101_qos_exit(void);
/* atomic_check: which clocks the new state needs, or an error if it cannot get them */
int gs101_qos_check(const struct gs101_bts_need *need, bool video,
		    const struct gs101_qos_req *old, struct gs101_qos_req *req,
		    const char **why);
/* commit path, may sleep; the same @req for both */
void gs101_qos_raise(const struct gs101_qos_req *req);
void gs101_qos_lower(const struct gs101_qos_req *req);
void gs101_qos_idle(void);
void gs101_qos_release(void);
void gs101_qos_show(struct seq_file *s);

/* gs101_decon.c: the requests of a CRTC state, none when it is off */
struct gs101_qos_req gs101_decon_qos(struct drm_crtc_state *cs);

#endif

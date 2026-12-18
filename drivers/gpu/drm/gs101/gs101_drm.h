/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared declarations of the gs101 display driver.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_DRM_H__
#define __GS101_DRM_H__

#include <linux/platform_device.h>

struct dentry;

extern struct platform_driver gs101_decon_driver;
extern struct platform_driver gs101_dpp_driver;
extern struct platform_driver gs101_dsim_driver;

/* debugfs directory "gs101-drm", created when the module is loaded */
extern struct dentry *gs101_debugfs_root;

struct drm_crtc;
struct drm_plane;
struct seq_file;

/* Mask the trigger and wait for a running frame (before the DSIM stop) */
void gs101_decon_quiesce(struct drm_crtc *crtc);
/* "frame done" counter (IRQ), for the recovery in the DSIM */
unsigned int gs101_decon_frames(struct drm_crtc *crtc);
/* Plane L0 set up (not in reset state): the DECON may start */
bool gs101_dpp_ready(struct drm_plane *plane);

/* 5e.1: frame rate, mode switch, idle lowering (gs101_dsim.c) for debugfs "decon" */
struct drm_device;
void gs101_dsim_rate_show(struct drm_device *drm, struct seq_file *s);

/*
 * 5e.1 steps 3 and 5 (gs101_dsim.c): before the frame, the DECON flush
 * establishes the frame rate of the mode (@hz, panel first, then DSIM) and
 * re-arms the idle-lowering timer. _begin returns with the frame-rate lock
 * held, _end releases it after the trigger
 * (return NULL: no DSIM bound, _end tolerates that).
 */
struct gs101_dsim;
struct gs101_dsim *gs101_dsim_flush_begin(struct drm_crtc *crtc, unsigned int hz);
void gs101_dsim_flush_end(struct gs101_dsim *dsim);
/* Kill switch: only the 60 Hz mode (mode_valid of the CRTC, debugfs "hz") */
extern bool gs101_nur_60hz;

/* DECON device (device link DSIM → DECON, hibernation step 4) */
struct device *gs101_decon_device(struct drm_crtc *crtc);

/*
 * 5e.3 step 3: the DECON is the DMA device of the card (Android's
 * priv->iommu_client) and from step 4 on a client of the SysMMU. The device
 * link DPP → DECON enforces "DPP active ⇒ DECON active" (and thus later
 * "⇒ SysMMU programmed"); gs101_dpp_fault_dump() prints the state of the
 * plane on a SysMMU page fault.
 */
int gs101_dpp_link_decon(struct drm_plane *plane, struct device *decon);
void gs101_dpp_unlink_decon(struct drm_plane *plane);
void gs101_dpp_fault_dump(struct drm_plane *plane, unsigned long iova);

/*
 * Phase 5d.2: power domains DPU/DISP via runtime PM. Each device (DECON,
 * DPP, DSIM) holds its reference while it runs; when the last one drops it,
 * genpd switches both domains off. From hibernation step 4 on, DECON and
 * DPP switch their cmu_dpu clocks in the runtime callbacks (gs101_pd_clk_*),
 * the DSIM hangs off the DECON via a device link.
 */
struct clk_bulk_data;

struct gs101_pd {
	struct device *dev;
	struct clk_bulk_data *clks;
	int nclks;
	bool held;		/* eigene Display-an-Referenz gehalten */
	unsigned int ons;	/* abgegeben und wieder geholt */
	unsigned int offs;	/* abgegeben */
};

/* Kill switch: never release the domains (behaviour 5d.1) */
extern bool gs101_pd_keep;
/* Kill switches decon_keep (spec 5c 4.5) and dsim_keep (spec 5b 4.8); also block hibernation */
extern bool gs101_decon_keep;
extern bool gs101_dsim_keep;

int gs101_pd_init(struct gs101_pd *pd, struct device *dev, bool clocks);
int gs101_pd_on(struct gs101_pd *pd);
void gs101_pd_off(struct gs101_pd *pd);
void gs101_pd_put_sync(struct gs101_pd *pd);
/* Runtime callbacks of DECON and DPP */
int gs101_pd_clk_on(struct gs101_pd *pd);
void gs101_pd_clk_off(struct gs101_pd *pd);
/* Reading: only if the device is active (domain and clocks on); then gs101_pd_idle() */
bool gs101_pd_active(struct gs101_pd *pd);
void gs101_pd_idle(struct gs101_pd *pd);

/* Map a register region by name, remember the physical base for debugfs */
void __iomem *gs101_map(struct platform_device *pdev, const char *name,
			phys_addr_t *phys);

/* debugfs: Register im Zeilenformat von scripts/dpu-regdump.py */
struct gs101_reg_range {
	u32 from;
	u32 to;		/* exclusive */
};

void gs101_dump_ranges(struct seq_file *s, const char *blk, void __iomem *base,
		       phys_addr_t phys, const struct gs101_reg_range *r, size_t n);

#endif

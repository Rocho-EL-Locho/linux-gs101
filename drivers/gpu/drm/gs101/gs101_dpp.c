// SPDX-License-Identifier: GPL-2.0-only
/*
 * DPP L0 (DPU_DMA + DPP) of the gs101, the primary plane in DRM. Per commit
 * frame address, sizes and format are set (dpp_reg_configure_params).
 * At boot everything else stays as the bootloader set it up;
 * from the first display off on the driver resets IDMA and DPP and
 * sets them up itself at the next commit (phase 5c, sequences in
 * gs101_decon_seq.c).
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_device.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_rect.h>

#include "gs101_decon_seq.h"
#include "gs101_drm.h"
#include "gs101_hw.h"
#include "gs101_regs.h"

enum gs101_dpp_state {
	GS101_DPP_ADOPTED,	/* bootloader state adopted (boot) */
	GS101_DPP_ON,		/* nach Reset selbst eingerichtet */
	GS101_DPP_OFF,		/* reset: BASEADDR 0, do not let it read */
};

static const char * const gs101_dpp_state_name[] = {
	[GS101_DPP_ADOPTED] = "übernommen",
	[GS101_DPP_ON] = "an",
	[GS101_DPP_OFF] = "aus",
};

struct gs101_dpp {
	struct device *dev;
	void __iomem *dma;
	void __iomem *dpp;
	phys_addr_t dma_phys;
	phys_addr_t dpp_phys;
	/* Phase 5f: video channel L1 with HDR block, NULL = not in the DT */
	void __iomem *vg_dma;
	void __iomem *vg_dpp;
	void __iomem *vg_hdr;
	struct gs101_pd pd;		/* Phase 5d.2: domains DPU/DISP */
	struct device_link *decon_link;	/* 5e.3 Schritt 3: DPP → DECON (Runtime-PM) */
	struct drm_plane plane;
	u32 format_override;	/* debugfs; > 0x3f = aus (Formattest, Aufgabe 5) */
	/* Phase 5c: changed only in the commit path (DRM processes it per CRTC in order) */
	struct gs101_seq_ctx seq;
	enum gs101_dpp_state state;
	bool sleep_forced;		/* Systemschlaf: Gates per force_suspend aus (Durchsicht) */
	unsigned int inits;
	unsigned int stops;
	struct gs101_seq_buf init_seq;
	struct gs101_seq_buf stop_seq;
};

static inline struct gs101_dpp *to_dpp(struct drm_plane *plane)
{
	return container_of(plane, struct gs101_dpp, plane);
}

static const u32 gs101_dpp_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

bool gs101_dpp_ready(struct drm_plane *plane)
{
	return READ_ONCE(to_dpp(plane)->state) != GS101_DPP_OFF;
}

static int gs101_dpp_show(struct seq_file *s, void *data)
{
	struct gs101_dpp *dpp = dev_get_drvdata(s->private);
	static const struct {
		const char *name;
		u32 reg;
	} regs[] = {
		{ "RDMA_ENABLE     ", RDMA_ENABLE },
		{ "RDMA_IN_CTRL_0  ", RDMA_IN_CTRL_0 },
		{ "RDMA_SRC_SIZE   ", RDMA_SRC_SIZE },
		{ "RDMA_SRC_OFFSET ", RDMA_SRC_OFFSET },
		{ "RDMA_IMG_SIZE   ", RDMA_IMG_SIZE },
		{ "RDMA_BASEADDR_Y8", RDMA_BASEADDR_Y8 },
	};
	unsigned int i;

	seq_printf(s, "Zustand          %s\n", gs101_dpp_state_name[READ_ONCE(dpp->state)]);
	seq_printf(s, "Inits            %u\n", dpp->inits);
	seq_printf(s, "Stopps           %u\n", dpp->stops);
	seq_printf(s, "Domäne           %s (an %u, aus %u)\n",
		   dpp->pd.held ? "gehalten" : "abgegeben", dpp->pd.ons, dpp->pd.offs);
	seq_printf(s, "Gerätelink DECON %s\n", dpp->decon_link ? "ja" : "nein");
	seq_printf(s, "format_override 0x%x\n", dpp->format_override);
	if (!gs101_pd_active(&dpp->pd)) {
		seq_puts(s, "# Domäne aus: Register nicht gelesen\n");
		return 0;
	}
	/* Column 2 = shadow register: what the hardware is currently using */
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(s, "%s 0x%08x  Schatten 0x%08x\n", regs[i].name,
			   readl(dpp->dma + regs[i].reg),
			   readl(dpp->dma + DMA_SHD_OFFSET + regs[i].reg));
	gs101_pd_idle(&dpp->pd);
	return 0;
}

/* Bereiche wie scripts/dpu-regdump.py */
static const struct gs101_reg_range gs101_dpp_dma_ranges[] = {
	{ 0x000, 0x080 }, { 0x100, 0x150 }, { 0x200, 0x208 }, { 0x300, 0x324 },
	{ 0x400, 0x480 }, { 0x730, 0x744 }, { 0xF00, 0xF18 },
};
static const struct gs101_reg_range gs101_dpp_dpp_ranges[] = {
	{ 0x000, 0x200 },
};

static int gs101_dpp_regs_show(struct seq_file *s, void *data)
{
	struct gs101_dpp *dpp = dev_get_drvdata(s->private);

	if (!gs101_pd_active(&dpp->pd)) {
		seq_puts(s, "# Domäne aus: nicht gelesen\n");
		return 0;
	}
	gs101_dump_ranges(s, "DPU_DMA_L0", dpp->dma, dpp->dma_phys,
			  gs101_dpp_dma_ranges, ARRAY_SIZE(gs101_dpp_dma_ranges));
	gs101_dump_ranges(s, "DPP_L0", dpp->dpp, dpp->dpp_phys,
			  gs101_dpp_dpp_ranges, ARRAY_SIZE(gs101_dpp_dpp_ranges));
	gs101_pd_idle(&dpp->pd);
	return 0;
}

/*
 * Phase 5f step 1: L1 is only read, register by register and only those that
 * Android dumps as well (dma_dump_regs/dpp_dump_regs, cal_9845/dpp_reg.c:
 * 1094-1161). L0 next to it for comparison. The security registers decide
 * whether the DMA of L1 may read at all: 1 = non-secure as on L0. Reading
 * never powers on the domain.
 */
static int gs101_dpp1_show(struct seq_file *s, void *data)
{
	struct gs101_dpp *dpp = dev_get_drvdata(s->private);
	static const struct {
		const char *name;
		u32 reg;
		bool dma;
	} regs[] = {
		{ "RDMA_ENABLE           ", RDMA_ENABLE, true },
		{ "RDMA_IRQ              ", RDMA_IRQ, true },
		{ "RDMA_IN_CTRL_0        ", RDMA_IN_CTRL_0, true },
		{ "RDMA_BASEADDR_Y8      ", RDMA_BASEADDR_Y8, true },
		{ "RDMA_MST_SECURITY     ", RDMA_MST_SECURITY, true },
		{ "RDMA_SLV_SECURITY     ", RDMA_SLV_SECURITY, true },
		{ "RDMA_CONFIG_ERR_STATUS", RDMA_CONFIG_ERR_STATUS, true },
		{ "DPP_COM_TZPC          ", DPP_COM_TZPC, false },
		{ "DPP_COM_IO_CON        ", DPP_COM_IO_CON, false },
	};
	unsigned int i;

	if (!gs101_pd_active(&dpp->pd)) {
		seq_puts(s, "# Domäne aus: Register nicht gelesen\n");
		return 0;
	}
	seq_puts(s, "#                       L0         L1\n");
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(s, "%s 0x%08x 0x%08x\n", regs[i].name,
			   readl((regs[i].dma ? dpp->dma : dpp->dpp) + regs[i].reg),
			   readl((regs[i].dma ? dpp->vg_dma : dpp->vg_dpp) + regs[i].reg));
	gs101_pd_idle(&dpp->pd);
	return 0;
}

/*
 * The HDR block apart: Android never dumps it. COM_CTRL is the one register it
 * reads anyway (hdr_write_mask, cal_9845/hdr_reg.c:43-49).
 */
static int gs101_dpp1_hdr_show(struct seq_file *s, void *data)
{
	struct gs101_dpp *dpp = dev_get_drvdata(s->private);

	if (!gs101_pd_active(&dpp->pd)) {
		seq_puts(s, "# Domäne aus: Register nicht gelesen\n");
		return 0;
	}
	seq_printf(s, "HDR_COM_CTRL 0x%08x\n", readl(dpp->vg_hdr + HDR_COM_CTRL));
	gs101_pd_idle(&dpp->pd);
	return 0;
}

static int gs101_dpp_atomic_check(struct drm_plane *plane,
				  struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs;
	struct gs101_layout l;
	dma_addr_t addr;
	int ret;

	if (!ps->crtc)
		return 0;
	cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret || !ps->visible)
		return ret;

	l = (struct gs101_layout) {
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
	ret = gs101_dpp_check_layout(&l);
	if (ret) {
		drm_dbg_kms(plane->dev,
			    "Ebene abgelehnt: fb %ux%u pitch %u cpp %u src %u,%u %ux%u\n",
			    l.fb_width, l.fb_height, l.pitch, l.cpp,
			    l.src_x, l.src_y, l.src_w, l.src_h);
		return ret;
	}

	addr = drm_fb_dma_get_gem_addr(ps->fb, ps, 0);
	ret = gs101_dpp_check_addr(addr, (u64)ps->fb->pitches[0] * ps->fb->height);
	if (ret)
		drm_dbg_kms(plane->dev, "Ebene abgelehnt: Puffer bei %pad nicht unter 4 GiB\n",
			    &addr);
	return ret;
}

static void gs101_dpp_atomic_update(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct gs101_seq_op ops[GS101_DPP_COMMIT_OPS];
	struct gs101_dpp *dpp = to_dpp(plane);
	struct drm_framebuffer *fb = ps->fb;
	struct gs101_dpp_frame f;
	dma_addr_t addr;
	int n;

	if (!ps->visible || !fb)
		return;

	addr = drm_fb_dma_get_gem_addr(fb, ps, 0);
	/* atomic_check has already excluded that (gs101_dpp_check_addr) */
	if (WARN_ON_ONCE(upper_32_bits(addr)))
		return;

	f = (struct gs101_dpp_frame) {
		.addr = lower_32_bits(addr),
		/* Pufferbreite samt Polsterung (kein Stride-Register), sichtbarer Bereich */
		.width = fb->pitches[0] / 4,
		.height = fb->height,
		.src_w = drm_rect_width(&ps->src) >> 16,
		.src_h = drm_rect_height(&ps->src) >> 16,
		.dma_fmt = dpp->format_override <= 0x3f ? dpp->format_override :
					gs101_dpp_format(fb->format->format),
		.alpha = fb->format->has_alpha,
	};
	n = gs101_dpp_commit_seq(&f, ops, ARRAY_SIZE(ops));
	if (WARN_ON_ONCE(n < 0))
		return;

	/*
	 * After a reset, dpp_reg_init first (spec 5c 4.4). "on" only once
	 * the frame address is set too: otherwise the DECON would start with
	 * BASEADDR 0 (review 5c).
	 */
	if (dpp->state == GS101_DPP_OFF) {
		/* Phase 5d.2: reference and clocks before the first register access */
		if (gs101_pd_on(&dpp->pd))
			return;
		if (gs101_seq_run(&dpp->seq, dpp->init_seq.ops, dpp->init_seq.n,
				  "DPP-Init", false))
			return;
		dpp->inits++;
	}
	if (!gs101_seq_run(&dpp->seq, ops, n, "DPP-Commit", false) &&
	    dpp->state == GS101_DPP_OFF)
		WRITE_ONCE(dpp->state, GS101_DPP_ON);
}

/*
 * Plane off: only via drm_atomic_helper_disable_planes_on_crtc() from the
 * DECON disable (@state is NULL then), after the DECON stop.
 * dpp_reg_deinit with reset of IDMA and DPP (spec 5c 4.3).
 */
static void gs101_dpp_atomic_disable(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct gs101_dpp *dpp = to_dpp(plane);
	int ret;

	if (dpp->state == GS101_DPP_OFF)
		return;
	ret = gs101_seq_run(&dpp->seq, dpp->stop_seq.ops, dpp->stop_seq.n,
			    "DPP-Stopp", true);
	dpp->stops++;
	/* also after an error: the next init rewrites everything */
	WRITE_ONCE(dpp->state, GS101_DPP_OFF);
	if (dpp->stops == 1 || ret)
		dev_info(dpp->dev, "Stopp (%d): RDMA_IN_CTRL_0 0x%08x BASEADDR_Y8 0x%08x DPP_IO_CON 0x%08x\n",
			 ret, readl(dpp->dma + RDMA_IN_CTRL_0),
			 readl(dpp->dma + RDMA_BASEADDR_Y8),
			 readl(dpp->dpp + DPP_COM_IO_CON));
	/*
	 * Phase 5d.2: stopped and reset - drop the reference (DECON drops
	 * last); runtime suspend switches the clocks off
	 */
	gs101_pd_off(&dpp->pd);
}

/*
 * 5e.3 step 3: device link DPP → DECON with DL_FLAG_PM_RUNTIME, like the
 * link DSIM → DECON (gs101_dsim.c). The SysMMU client is the DECON
 * (Android: iommus on drmdecon0, the DPP nodes have none); the SysMMU
 * is only programmed between runtime resume and suspend of the DECON. The
 * DMA of the plane may therefore only run while the DECON is active.
 *
 * The flow already respects that: on enable the CRTC takes its
 * reference before the first commit of the plane (modeset_enables before
 * commit_planes), the DECON only starts in the states on/adopted and
 * holds its reference there, and on disable the plane is reset
 * before the DECON drops its reference (gs101_decon_atomic_disable). It
 * did not hold strictly in two cases: if powering on the domain failed at
 * the DECON (state error), the following plane commit set up the DPP
 * alone with its own reference; and if pd_keep=1 held the references on
 * entering hibernation, display off afterwards only drops the DECON's.
 * With the link every resume of the DPP first wakes the DECON (and that
 * its suppliers), and the DECON only sleeps after the DPP.
 *
 * As with the DSIM: at bind time, with DL_FLAG_RPM_ACTIVE (the DPP is
 * active since probe) and DL_FLAG_STATELESS. The link puts the DPP after
 * the DECON in the device list: in system sleep the DPP suspends before it
 * (suspend_late) and resumes after it.
 */
int gs101_dpp_link_decon(struct drm_plane *plane, struct device *decon)
{
	struct gs101_dpp *dpp = to_dpp(plane);

	if (dpp->decon_link)
		return 0;
	dpp->decon_link = device_link_add(dpp->dev, decon,
					  DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME |
					  DL_FLAG_RPM_ACTIVE);
	if (!dpp->decon_link)
		return dev_err_probe(dpp->dev, -EINVAL, "Gerätelink zum DECON\n");
	return 0;
}

void gs101_dpp_unlink_decon(struct drm_plane *plane)
{
	struct gs101_dpp *dpp = to_dpp(plane);

	if (dpp->decon_link)
		device_link_del(dpp->decon_link);
	dpp->decon_link = NULL;
}

/*
 * 5e.3 step 3: state of the plane on a SysMMU page fault (Android:
 * decon_dump_all from dpu_sysmmu_fault_handler). Runs in the IRQ thread of
 * the SysMMU; registers only if the DPP is active.
 */
void gs101_dpp_fault_dump(struct drm_plane *plane, unsigned long iova)
{
	struct gs101_dpp *dpp = to_dpp(plane);
	u32 base, shd, size;

	if (!gs101_pd_active(&dpp->pd)) {
		dev_err(dpp->dev, "SysMMU-Seitenfehler bei 0x%lx: Ebene %s, Domäne aus\n",
			iova, gs101_dpp_state_name[READ_ONCE(dpp->state)]);
		return;
	}
	base = readl(dpp->dma + RDMA_BASEADDR_Y8);
	shd = readl(dpp->dma + DMA_SHD_OFFSET + RDMA_BASEADDR_Y8);
	size = readl(dpp->dma + DMA_SHD_OFFSET + RDMA_SRC_SIZE);
	dev_err(dpp->dev,
		"SysMMU-Seitenfehler bei 0x%lx (%s des Bilds): Ebene %s, BASEADDR_Y8 0x%08x Schatten 0x%08x SRC_SIZE 0x%08x RDMA_ENABLE 0x%08x\n",
		iova, gs101_dpp_addr_in_frame(iova, shd, size) ? "innerhalb" : "außerhalb",
		gs101_dpp_state_name[READ_ONCE(dpp->state)], base, shd, size,
		readl(dpp->dma + RDMA_ENABLE));
	gs101_pd_idle(&dpp->pd);
}

static const struct drm_plane_helper_funcs gs101_dpp_helper_funcs = {
	.atomic_check = gs101_dpp_atomic_check,
	.atomic_update = gs101_dpp_atomic_update,
	.atomic_disable = gs101_dpp_atomic_disable,
};

static const struct drm_plane_funcs gs101_dpp_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

/*
 * Hibernation step 4: like the DECON (gs101_decon.c) the cmu_dpu gates of
 * the DPP follow its runtime state, so that "active" also means
 * "domain and clocks on" here (read path dpp/dpp-regs). Previously
 * gs101_pd_off switched the clocks off before the asynchronous release:
 * until runtime suspend the DPP was still "active", but without its own
 * clocks. Android has no clocks of its own for the DPP; in the port it
 * holds the same gates as the DECON.
 */
static int gs101_dpp_runtime_suspend(struct device *dev)
{
	struct gs101_dpp *dpp = dev_get_drvdata(dev);

	gs101_pd_clk_off(&dpp->pd);
	return 0;
}

static int gs101_dpp_runtime_resume(struct device *dev)
{
	struct gs101_dpp *dpp = dev_get_drvdata(dev);
	int ret = gs101_pd_clk_on(&dpp->pd);

	if (ret)
		dev_err(dev, "cmu_dpu-Takte an: %d\n", ret);
	return ret;
}

/*
 * System sleep: like the DECON (reference from device_prepare). Only if the
 * DPP is reset (review: after a failed DECON stop or when "adopted"
 * without a bound display its DMA may still be running - then leave the
 * gates on as up to r269, they go away with the domain in noirq).
 */
static int gs101_dpp_suspend_late(struct device *dev)
{
	struct gs101_dpp *dpp = dev_get_drvdata(dev);

	dpp->sleep_forced = READ_ONCE(dpp->state) == GS101_DPP_OFF;
	if (!dpp->sleep_forced) {
		dev_warn(dev, "Systemschlaf im Zustand %s: Gates bleiben an\n",
			 gs101_dpp_state_name[READ_ONCE(dpp->state)]);
		return 0;
	}
	return pm_runtime_force_suspend(dev);
}

static int gs101_dpp_resume_early(struct device *dev)
{
	struct gs101_dpp *dpp = dev_get_drvdata(dev);

	if (!dpp->sleep_forced)
		return 0;
	dpp->sleep_forced = false;
	return pm_runtime_force_resume(dev);
}

static const struct dev_pm_ops gs101_dpp_pm_ops = {
	RUNTIME_PM_OPS(gs101_dpp_runtime_suspend, gs101_dpp_runtime_resume, NULL)
	LATE_SYSTEM_SLEEP_PM_OPS(gs101_dpp_suspend_late, gs101_dpp_resume_early)
};

static int gs101_dpp_bind(struct device *dev, struct device *master,
			  void *data)
{
	struct gs101_dpp *dpp = dev_get_drvdata(dev);
	struct drm_device *drm = data;
	int ret;

	/* DMA device of the card is the DECON from 5e.3 step 3 on (gs101_decon_bind) */
	ret = drm_universal_plane_init(drm, &dpp->plane, 0,
				       &gs101_dpp_plane_funcs,
				       gs101_dpp_formats,
				       ARRAY_SIZE(gs101_dpp_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&dpp->plane, &gs101_dpp_helper_funcs);
	return 0;
}

static const struct component_ops gs101_dpp_component_ops = {
	.bind = gs101_dpp_bind,
};

/* Phase 5f: without the regions of L1 in the DT everything stays as with L0 alone */
static int gs101_dpp_map_vg(struct platform_device *pdev, struct gs101_dpp *dpp)
{
	phys_addr_t phys;

	if (!platform_get_resource_byname(pdev, IORESOURCE_MEM, "dma1"))
		return 0;
	dpp->vg_dma = gs101_map(pdev, "dma1", &phys);
	if (IS_ERR(dpp->vg_dma))
		return PTR_ERR(dpp->vg_dma);
	dpp->vg_dpp = gs101_map(pdev, "dpp1", &phys);
	if (IS_ERR(dpp->vg_dpp))
		return PTR_ERR(dpp->vg_dpp);
	dpp->vg_hdr = gs101_map(pdev, "hdr1", &phys);
	return PTR_ERR_OR_ZERO(dpp->vg_hdr);
}

static int gs101_dpp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_dpp *dpp;
	const char *why;
	u32 size, base;
	int ret;

	dpp = devm_kzalloc(dev, sizeof(*dpp), GFP_KERNEL);
	if (!dpp)
		return -ENOMEM;
	dpp->dev = dev;
	dpp->format_override = U32_MAX;
	platform_set_drvdata(pdev, dpp);

	dpp->dma = gs101_map(pdev, "dma", &dpp->dma_phys);
	if (IS_ERR(dpp->dma))
		return PTR_ERR(dpp->dma);
	dpp->dpp = gs101_map(pdev, "dpp", &dpp->dpp_phys);
	if (IS_ERR(dpp->dpp))
		return PTR_ERR(dpp->dpp);

	gs101_seq_ctx_init(&dpp->seq, dev);
	dpp->seq.base[GS101_RG_DMA] = dpp->dma;
	dpp->seq.base[GS101_RG_DPP] = dpp->dpp;
	ret = gs101_seq_fill(&dpp->init_seq,
			     gs101_dpp_init_seq(dpp->init_seq.ops, GS101_SEQ_MAX_OPS)) ?:
	      gs101_seq_fill(&dpp->stop_seq,
			     gs101_dpp_stop_seq(dpp->stop_seq.ops, GS101_SEQ_MAX_OPS));
	if (ret)
		return dev_err_probe(dev, ret, "DPP-Abläufe\n");

	/*
	 * RDMA_BASEADDR_Y8 has 32 bits; from 5e.3 step 3 on the DECON as DMA
	 * device carries the matching DMA mask (Android likewise: the DPP has none).
	 * gs101_dpp_check_addr() checks the address per commit.
	 */
	/* domains on, clocks running (bootloader): runtime PM "active" (phase 5d.2) */
	ret = gs101_pd_init(&dpp->pd, dev, true);
	if (ret)
		return ret;

	size = readl(dpp->dma + RDMA_IMG_SIZE);
	base = readl(dpp->dma + RDMA_BASEADDR_Y8);
	ret = gs101_dpp_check_boot(size, base, &why);
	if (ret)
		return dev_err_probe(dev, ret,
			"Bootzustand passt nicht: %s (IMG_SIZE 0x%08x BASEADDR 0x%08x) - simpledrm bleibt\n",
			why, size, base);
	dpp->state = GS101_DPP_ADOPTED;

	dev_info(dev, "DPP L0 Version 0x%08x/0x%08x übernommen, Bild bei 0x%08x\n",
		 readl(dpp->dpp + DPP_COM_VERSION),
		 readl(dpp->dma + GLB_DPU_DMA_VERSION), base);
	debugfs_create_devm_seqfile(dev, "dpp", gs101_debugfs_root,
				    gs101_dpp_show);
	debugfs_create_devm_seqfile(dev, "dpp-regs", gs101_debugfs_root,
				    gs101_dpp_regs_show);
	debugfs_create_x32("dpp_format_override", 0600, gs101_debugfs_root,
			   &dpp->format_override);
	/* Never keep the display from starting because of L1: log and go on without it */
	ret = gs101_dpp_map_vg(pdev, dpp);
	if (ret) {
		dev_warn(dev, "Videokanal L1 nicht nutzbar: %d\n", ret);
		dpp->vg_dma = NULL;
	}
	if (dpp->vg_dma) {
		debugfs_create_devm_seqfile(dev, "dpp1", gs101_debugfs_root,
					    gs101_dpp1_show);
		debugfs_create_devm_seqfile(dev, "dpp1-hdr", gs101_debugfs_root,
					    gs101_dpp1_hdr_show);
	}
	return component_add(dev, &gs101_dpp_component_ops);
}

static const struct of_device_id gs101_dpp_of_match[] = {
	{ .compatible = "google,gs101-dpp" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_dpp_of_match);

struct platform_driver gs101_dpp_driver = {
	.probe = gs101_dpp_probe,
	.driver = {
		.name = "gs101-dpp",
		.of_match_table = gs101_dpp_of_match,
		.pm = pm_ptr(&gs101_dpp_pm_ops),
		.suppress_bind_attrs = true,
	},
};

// SPDX-License-Identifier: GPL-2.0-only
/*
 * DPP (DPU_DMA + DPP) of the gs101: the channels that read the pictures for
 * the DRM planes (gs101_plane.c). L0 carries the surface; per commit
 * frame address, sizes and format are set (dpp_reg_configure_params).
 * At boot everything else stays as the bootloader set it up;
 * from the first display off on the driver resets IDMA and DPP and
 * sets them up itself at the next commit (phase 5c, sequences in
 * gs101_decon_seq.c). L1 is the video channel (phase 5f), so far only read.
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

#include <drm/drm_device.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_plane.h>
#include <drm/drm_rect.h>

#include "gs101_decon_seq.h"
#include "gs101_drm.h"
#include "gs101_hw.h"
#include "gs101_plane.h"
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

/* One channel (L0, L1) with its own reset state */
struct gs101_dpp_ch {
	const char *name;
	void __iomem *dma;		/* NULL = not in the DT */
	void __iomem *dpp;
	void __iomem *hdr;		/* L1 only */
	phys_addr_t dma_phys;
	phys_addr_t dpp_phys;
	/* Phase 5c: changed only in the commit path (DRM processes it per CRTC in order) */
	struct gs101_seq_ctx seq;
	enum gs101_dpp_state state;
	unsigned int inits;
	unsigned int stops;
	struct gs101_seq_buf init_seq;
	struct gs101_seq_buf stop_seq;
};

struct gs101_dpp {
	struct device *dev;
	struct gs101_dpp_ch ch[GS101_CHANNELS];
	/* Phase 5d.2: domains DPU/DISP; held from the first channel on until gs101_dpp_stop() */
	struct gs101_pd pd;
	struct device_link *decon_link;	/* 5e.3 Schritt 3: DPP → DECON (Runtime-PM) */
	struct gs101_plane planes[GS101_PLANES];
	u32 format_override;	/* debugfs; > 0x3f = aus (Formattest, Aufgabe 5) */
	bool sleep_forced;		/* Systemschlaf: Gates per force_suspend aus (Durchsicht) */
};

bool gs101_dpp_ready(struct gs101_dpp *dpp, unsigned int channels)
{
	unsigned int i;

	for (i = 0; i < GS101_CHANNELS; i++)
		if ((channels & BIT(i)) &&
		    READ_ONCE(dpp->ch[i].state) == GS101_DPP_OFF)
			return false;
	return true;
}

static int gs101_dpp_show(struct seq_file *s, void *data)
{
	struct gs101_dpp *dpp = dev_get_drvdata(s->private);
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_UI];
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

	seq_printf(s, "Zustand          %s\n", gs101_dpp_state_name[READ_ONCE(ch->state)]);
	seq_printf(s, "Inits            %u\n", ch->inits);
	seq_printf(s, "Stopps           %u\n", ch->stops);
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
			   readl(ch->dma + regs[i].reg),
			   readl(ch->dma + DMA_SHD_OFFSET + regs[i].reg));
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
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_UI];

	if (!gs101_pd_active(&dpp->pd)) {
		seq_puts(s, "# Domäne aus: nicht gelesen\n");
		return 0;
	}
	gs101_dump_ranges(s, "DPU_DMA_L0", ch->dma, ch->dma_phys,
			  gs101_dpp_dma_ranges, ARRAY_SIZE(gs101_dpp_dma_ranges));
	gs101_dump_ranges(s, "DPP_L0", ch->dpp, ch->dpp_phys,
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
	const struct gs101_dpp_ch *l0 = &dpp->ch[GS101_CH_UI], *l1 = &dpp->ch[GS101_CH_VG];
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
			   readl((regs[i].dma ? l0->dma : l0->dpp) + regs[i].reg),
			   readl((regs[i].dma ? l1->dma : l1->dpp) + regs[i].reg));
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
	seq_printf(s, "HDR_COM_CTRL 0x%08x\n",
		   readl(dpp->ch[GS101_CH_VG].hdr + HDR_COM_CTRL));
	gs101_pd_idle(&dpp->pd);
	return 0;
}

/* Channel L0: RGB full screen (checked in gs101_plane_check_rgb) */
static int gs101_dpp_rgb_seq(struct gs101_dpp *dpp, struct drm_plane_state *ps,
			     struct gs101_seq_op *ops, size_t max)
{
	struct drm_framebuffer *fb = ps->fb;
	struct gs101_dpp_frame f;
	dma_addr_t addr;

	addr = drm_fb_dma_get_gem_addr(fb, ps, 0);
	/* atomic_check has already excluded that (gs101_dpp_check_addr) */
	if (WARN_ON_ONCE(upper_32_bits(addr)))
		return -EINVAL;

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
	return gs101_dpp_commit_seq(&f, ops, max);
}

/* Set up the channel that fits the format of @ps (visible, checked) */
void gs101_dpp_update(struct gs101_dpp *dpp, struct drm_plane_state *ps)
{
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_UI];
	struct gs101_seq_op ops[GS101_DPP_COMMIT_OPS];
	int n;

	n = gs101_dpp_rgb_seq(dpp, ps, ops, ARRAY_SIZE(ops));
	if (WARN_ON_ONCE(n < 0))
		return;

	/*
	 * After a reset, dpp_reg_init first (spec 5c 4.4). "on" only once
	 * the frame address is set too: otherwise the DECON would start with
	 * BASEADDR 0 (review 5c).
	 */
	if (ch->state == GS101_DPP_OFF) {
		/* Phase 5d.2: reference and clocks before the first register access */
		if (gs101_pd_on(&dpp->pd))
			return;
		if (gs101_seq_run(&ch->seq, ch->init_seq.ops, ch->init_seq.n,
				  "DPP-Init", false))
			return;
		ch->inits++;
	}
	if (!gs101_seq_run(&ch->seq, ops, n, "DPP-Commit", false) &&
	    ch->state == GS101_DPP_OFF)
		WRITE_ONCE(ch->state, GS101_DPP_ON);
}

/* dpp_reg_deinit with reset of IDMA and DPP (spec 5c 4.3) */
static void gs101_dpp_ch_stop(struct gs101_dpp *dpp, struct gs101_dpp_ch *ch)
{
	int ret;

	if (ch->state == GS101_DPP_OFF)
		return;
	ret = gs101_seq_run(&ch->seq, ch->stop_seq.ops, ch->stop_seq.n,
			    "DPP-Stopp", true);
	ch->stops++;
	/* also after an error: the next init rewrites everything */
	WRITE_ONCE(ch->state, GS101_DPP_OFF);
	if (ch->stops == 1 || ret)
		dev_info(dpp->dev, "%s Stopp (%d): RDMA_IN_CTRL_0 0x%08x BASEADDR_Y8 0x%08x DPP_IO_CON 0x%08x\n",
			 ch->name, ret, readl(ch->dma + RDMA_IN_CTRL_0),
			 readl(ch->dma + RDMA_BASEADDR_Y8),
			 readl(ch->dpp + DPP_COM_IO_CON));
}

/*
 * All channels off: only from the DECON disable, after the DECON stop - before
 * that a channel may still be reading, and a reset would stall the DECON.
 */
void gs101_dpp_stop(struct gs101_dpp *dpp)
{
	unsigned int i;

	for (i = 0; i < GS101_CHANNELS; i++)
		gs101_dpp_ch_stop(dpp, &dpp->ch[i]);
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
int gs101_dpp_link_decon(struct gs101_dpp *dpp, struct device *decon)
{
	if (dpp->decon_link)
		return 0;
	dpp->decon_link = device_link_add(dpp->dev, decon,
					  DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME |
					  DL_FLAG_RPM_ACTIVE);
	if (!dpp->decon_link)
		return dev_err_probe(dpp->dev, -EINVAL, "Gerätelink zum DECON\n");
	return 0;
}

void gs101_dpp_unlink_decon(struct gs101_dpp *dpp)
{
	if (dpp->decon_link)
		device_link_del(dpp->decon_link);
	dpp->decon_link = NULL;
}

/*
 * 5e.3 step 3: state of the plane on a SysMMU page fault (Android:
 * decon_dump_all from dpu_sysmmu_fault_handler). Runs in the IRQ thread of
 * the SysMMU; registers only if the DPP is active.
 */
void gs101_dpp_fault_dump(struct gs101_dpp *dpp, unsigned long iova)
{
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_UI];
	u32 base, shd, size;

	if (!gs101_pd_active(&dpp->pd)) {
		dev_err(dpp->dev, "SysMMU-Seitenfehler bei 0x%lx: Ebene %s, Domäne aus\n",
			iova, gs101_dpp_state_name[READ_ONCE(ch->state)]);
		return;
	}
	base = readl(ch->dma + RDMA_BASEADDR_Y8);
	shd = readl(ch->dma + DMA_SHD_OFFSET + RDMA_BASEADDR_Y8);
	size = readl(ch->dma + DMA_SHD_OFFSET + RDMA_SRC_SIZE);
	dev_err(dpp->dev,
		"SysMMU-Seitenfehler bei 0x%lx (%s des Bilds): Ebene %s, BASEADDR_Y8 0x%08x Schatten 0x%08x SRC_SIZE 0x%08x RDMA_ENABLE 0x%08x\n",
		iova, gs101_dpp_addr_in_frame(iova, shd, size) ? "innerhalb" : "außerhalb",
		gs101_dpp_state_name[READ_ONCE(ch->state)], base, shd, size,
		readl(ch->dma + RDMA_ENABLE));
	gs101_pd_idle(&dpp->pd);
}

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
	unsigned int i;

	dpp->sleep_forced = true;
	for (i = 0; i < GS101_CHANNELS; i++) {
		enum gs101_dpp_state st = READ_ONCE(dpp->ch[i].state);

		if (st == GS101_DPP_OFF)
			continue;
		dpp->sleep_forced = false;
		dev_warn(dev, "%s Systemschlaf im Zustand %s: Gates bleiben an\n",
			 dpp->ch[i].name, gs101_dpp_state_name[st]);
	}
	if (!dpp->sleep_forced)
		return 0;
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

	/* DMA device of the card is the DECON from 5e.3 step 3 on (gs101_decon_bind) */
	return gs101_planes_init(data, dpp->planes, dpp);
}

static const struct component_ops gs101_dpp_component_ops = {
	.bind = gs101_dpp_bind,
};

/* Regions and sequences of one channel, no register access */
static int gs101_dpp_ch_init(struct platform_device *pdev, struct gs101_dpp_ch *ch,
			     const char *name, const char *dma, const char *dpp)
{
	ch->name = name;
	ch->state = GS101_DPP_OFF;
	ch->dma = gs101_map(pdev, dma, &ch->dma_phys);
	if (IS_ERR(ch->dma))
		return PTR_ERR(ch->dma);
	ch->dpp = gs101_map(pdev, dpp, &ch->dpp_phys);
	if (IS_ERR(ch->dpp))
		return PTR_ERR(ch->dpp);

	gs101_seq_ctx_init(&ch->seq, &pdev->dev);
	ch->seq.base[GS101_RG_DMA] = ch->dma;
	ch->seq.base[GS101_RG_DPP] = ch->dpp;
	return gs101_seq_fill(&ch->init_seq,
			      gs101_dpp_init_seq(ch->init_seq.ops, GS101_SEQ_MAX_OPS)) ?:
	       gs101_seq_fill(&ch->stop_seq,
			      gs101_dpp_stop_seq(ch->stop_seq.ops, GS101_SEQ_MAX_OPS));
}

/* Phase 5f: without the regions of L1 in the DT everything stays as with L0 alone */
static int gs101_dpp_vg_init(struct platform_device *pdev, struct gs101_dpp_ch *ch)
{
	phys_addr_t phys;
	int ret;

	if (!platform_get_resource_byname(pdev, IORESOURCE_MEM, "dma1"))
		return -ENODEV;
	ret = gs101_dpp_ch_init(pdev, ch, "L1", "dma1", "dpp1");
	if (ret)
		return ret;
	ch->hdr = gs101_map(pdev, "hdr1", &phys);
	return PTR_ERR_OR_ZERO(ch->hdr);
}

static int gs101_dpp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_dpp_ch *l0, *l1;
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

	l0 = &dpp->ch[GS101_CH_UI];
	ret = gs101_dpp_ch_init(pdev, l0, "L0", "dma", "dpp");
	if (ret)
		return dev_err_probe(dev, ret, "DPP L0\n");

	/*
	 * RDMA_BASEADDR_Y8 has 32 bits; from 5e.3 step 3 on the DECON as DMA
	 * device carries the matching DMA mask (Android likewise: the DPP has none).
	 * gs101_dpp_check_addr() checks the address per commit.
	 */
	/* domains on, clocks running (bootloader): runtime PM "active" (phase 5d.2) */
	ret = gs101_pd_init(&dpp->pd, dev, true);
	if (ret)
		return ret;

	size = readl(l0->dma + RDMA_IMG_SIZE);
	base = readl(l0->dma + RDMA_BASEADDR_Y8);
	ret = gs101_dpp_check_boot(size, base, &why);
	if (ret)
		return dev_err_probe(dev, ret,
			"Bootzustand passt nicht: %s (IMG_SIZE 0x%08x BASEADDR 0x%08x) - simpledrm bleibt\n",
			why, size, base);
	l0->state = GS101_DPP_ADOPTED;

	dev_info(dev, "DPP L0 Version 0x%08x/0x%08x übernommen, Bild bei 0x%08x\n",
		 readl(l0->dpp + DPP_COM_VERSION),
		 readl(l0->dma + GLB_DPU_DMA_VERSION), base);
	debugfs_create_devm_seqfile(dev, "dpp", gs101_debugfs_root,
				    gs101_dpp_show);
	debugfs_create_devm_seqfile(dev, "dpp-regs", gs101_debugfs_root,
				    gs101_dpp_regs_show);
	debugfs_create_x32("dpp_format_override", 0600, gs101_debugfs_root,
			   &dpp->format_override);
	/* Never keep the display from starting because of L1: log and go on without it */
	l1 = &dpp->ch[GS101_CH_VG];
	ret = gs101_dpp_vg_init(pdev, l1);
	if (ret) {
		dev_warn(dev, "Videokanal L1 nicht nutzbar: %d\n", ret);
		l1->dma = NULL;
	} else {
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

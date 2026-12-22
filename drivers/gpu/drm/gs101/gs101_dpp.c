// SPDX-License-Identifier: GPL-2.0-only
/*
 * DPP (DPU_DMA + DPP) of the gs101: the channels that read the pictures for
 * the DRM planes (gs101_plane.c). L0 carries the surface; per commit
 * frame address, sizes and format are set (dpp_reg_configure_params).
 * At boot everything else stays as the bootloader set it up;
 * from the first display off on the driver resets IDMA and DPP and
 * sets them up itself at the next commit (phase 5c, sequences in
 * gs101_decon_seq.c). L1 is the video channel (phase 5f, sequences in
 * gs101_vg.c): unlike L0 it comes and goes while the DECON is running, and its
 * IRQs are on, so that errors of the DMA show up.
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/interrupt.h>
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
	GS101_DPP_IDLE,		/* L1: set up, but in no window and IRQs off */
};

static const char * const gs101_dpp_state_name[] = {
	[GS101_DPP_ADOPTED] = "übernommen",
	[GS101_DPP_ON] = "an",
	[GS101_DPP_OFF] = "aus",
	[GS101_DPP_IDLE] = "ruht",
};

/* More errors than this since the last reset: no more videos over L1 until then */
#define GS101_VG_MAX_ERRORS	8

/* IRQs of L1; written in the IRQ handlers only */
struct gs101_dpp_irqs {
	unsigned int dma_frames;	/* frame done, once per frame */
	unsigned int dpp_frames;
	unsigned int recoveries;
	unsigned int errors;
	unsigned int errors_since_reset;	/* cleared with the IRQs off */
	u32 last_error;			/* RDMA_IRQ or DPP_COM_IRQ_STATUS << 28 */
	u32 last_cfg;			/* CONFIG_ERR_STATUS or CFG_ERROR_STATUS */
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
	/* L1 only */
	struct gs101_seq_buf idle_seq;
	unsigned int idles;
	int irq_dma;
	int irq_dpp;
	bool irqs_on;			/* commit path */
	bool pattern_on;		/* reads the test pattern instead of the memory */
	bool insecure;			/* not ours since the domain came on, not touched */
	bool coefs_valid;		/* scaler coefficients written since the reset */
	u8 h_set;
	u8 v_set;
	unsigned int coef_writes;
	bool hdr_used;			/* ever since the start; not touched before */
	bool hdr_known;			/* hdr_on written since the reset */
	bool hdr_on;
	bool lut_valid;			/* eotf[] written since the reset */
	u16 eotf[GS101_VG_LUT];
	unsigned int lut_writes;
	struct gs101_dpp_irqs irqs;
};

struct gs101_dpp {
	struct device *dev;
	struct gs101_dpp_ch ch[GS101_CHANNELS];
	/* Phase 5d.2: domains DPU/DISP; held from the first channel on until gs101_dpp_stop() */
	struct gs101_pd pd;
	struct device_link *decon_link;	/* 5e.3 Schritt 3: DPP → DECON (Runtime-PM) */
	struct gs101_plane planes[GS101_PLANES];
	u32 format_override;	/* debugfs; > 0x3f = aus (Formattest, Aufgabe 5) */
	u32 vg_format_override;	/* the same for L1 */
	bool vg_pattern;	/* debugfs: test pattern on L1 */
	bool sleep_forced;		/* Systemschlaf: Gates per force_suspend aus (Durchsicht) */
};

bool gs101_dpp_ready(struct gs101_dpp *dpp, unsigned int channels)
{
	unsigned int i;

	for (i = 0; i < GS101_CHANNELS; i++) {
		enum gs101_dpp_state st = READ_ONCE(dpp->ch[i].state);

		if ((channels & BIT(i)) && (st == GS101_DPP_OFF || st == GS101_DPP_IDLE))
			return false;
	}
	return true;
}

bool gs101_dpp_vg_usable(struct gs101_dpp *dpp)
{
	const struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_VG];

	return ch->dma && !READ_ONCE(ch->insecure) &&
	       READ_ONCE(ch->irqs.errors_since_reset) <= GS101_VG_MAX_ERRORS;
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

	seq_printf(s, "Zustand            %s\n", gs101_dpp_state_name[READ_ONCE(l1->state)]);
	seq_printf(s, "Inits/Ruhe/Stopps  %u/%u/%u\n", l1->inits, l1->idles, l1->stops);
	seq_printf(s, "Bildenden DMA/DPP  %u/%u\n", READ_ONCE(l1->irqs.dma_frames),
		   READ_ONCE(l1->irqs.dpp_frames));
	seq_printf(s, "Fehler             %u (seit Reset %u%s; zuletzt 0x%08x, Ursache 0x%08x)\n",
		   READ_ONCE(l1->irqs.errors), READ_ONCE(l1->irqs.errors_since_reset),
		   gs101_dpp_vg_usable(dpp) ? "" :
		   READ_ONCE(l1->insecure) ? ", gesperrt: Sicherheitsregister" : ", gesperrt",
		   READ_ONCE(l1->irqs.last_error), READ_ONCE(l1->irqs.last_cfg));
	seq_printf(s, "Recovery           %u\n", READ_ONCE(l1->irqs.recoveries));
	seq_printf(s, "Skalierer          Satz %u/%u%s, %u× geschrieben\n", l1->h_set, l1->v_set,
		   l1->coefs_valid ? "" : " (ungültig)", l1->coef_writes);
	seq_printf(s, "Kurve              %s, %u× geschrieben\n",
		   !l1->hdr_used ? "nie benutzt" : !l1->hdr_known ? "nach Reset offen" :
		   l1->hdr_on ? "an" : "aus", l1->lut_writes);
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
 * The HDR block apart: Android never dumps it. COM_CTRL and MOD_CTRL it
 * reads anyway (hdr_write_mask, cal_9845/hdr_reg.c:43-49).
 */
static int gs101_dpp1_hdr_show(struct seq_file *s, void *data)
{
	struct gs101_dpp *dpp = dev_get_drvdata(s->private);

	if (!gs101_pd_active(&dpp->pd)) {
		seq_puts(s, "# Domäne aus: Register nicht gelesen\n");
		return 0;
	}
	seq_printf(s, "HDR_COM_CTRL 0x%08x\nHDR_MOD_CTRL 0x%08x\n",
		   readl(dpp->ch[GS101_CH_VG].hdr + HDR_COM_CTRL),
		   readl(dpp->ch[GS101_CH_VG].hdr + HDR_MOD_CTRL));
	gs101_pd_idle(&dpp->pd);
	return 0;
}

/* dma_dump_regs() and dpp_dump_regs() of the CAL for L1, with the shadow registers */
static const struct gs101_reg_range gs101_dpp1_dma_ranges[] = {
	{ 0x000, 0x144 }, { 0x200, 0x208 }, { 0x300, 0x324 }, { 0x730, 0x734 },
	{ 0x740, 0x744 },
	{ DMA_SHD_OFFSET, DMA_SHD_OFFSET + 0x144 },
};

static const struct gs101_reg_range gs101_dpp1_dpp_ranges[] = {
	{ 0x000, 0x064 }, { DPP_COM_SHD_OFFSET, DPP_COM_SHD_OFFSET + 0x064 },
	{ 0x200, 0x20C }, { DPP_SCL_SHD_OFFSET + 0x200, DPP_SCL_SHD_OFFSET + 0x20C },
};

static int gs101_dpp1_regs_show(struct seq_file *s, void *data)
{
	struct gs101_dpp *dpp = dev_get_drvdata(s->private);
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_VG];

	if (!gs101_pd_active(&dpp->pd)) {
		seq_puts(s, "# Domäne aus: nicht gelesen\n");
		return 0;
	}
	gs101_dump_ranges(s, "DPU_DMA_L1", ch->dma, ch->dma_phys,
			  gs101_dpp1_dma_ranges, ARRAY_SIZE(gs101_dpp1_dma_ranges));
	gs101_dump_ranges(s, "DPP_L1", ch->dpp, ch->dpp_phys,
			  gs101_dpp1_dpp_ranges, ARRAY_SIZE(gs101_dpp1_dpp_ranges));
	gs101_pd_idle(&dpp->pd);
	return 0;
}

/*
 * IRQs of L1 after Android's dma_irq_handler()/dpp_irq_handler()
 * (exynos_drm_dpp.c:1108-1195). They are only enabled between init and
 * idle/stop, and there the channel holds the domain.
 */
static void gs101_dpp_vg_error(struct gs101_dpp *dpp, u32 status, u32 cfg)
{
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_VG];
	struct gs101_dpp_irqs *irqs = &ch->irqs;

	WRITE_ONCE(irqs->errors, irqs->errors + 1);
	WRITE_ONCE(irqs->errors_since_reset, irqs->errors_since_reset + 1);
	WRITE_ONCE(irqs->last_error, status);
	WRITE_ONCE(irqs->last_cfg, cfg);
	dev_warn_ratelimited(dpp->dev, "L1 Fehler 0x%08x (Ursache 0x%08x)%s\n", status, cfg,
			     gs101_dpp_vg_usable(dpp) ? "" :
			     ", keine Videos mehr bis zum nächsten Reset");
	if (READ_ONCE(irqs->errors_since_reset) <= GS101_VG_MAX_ERRORS)
		return;
	/*
	 * The interrupts are level triggered: an error the hardware reports
	 * again at once would keep the CPU in here. The channel is given up
	 * anyway, so mask them like gs101_vg_idle_seq(). The next init sequence
	 * clears the masks.
	 */
	writel((readl(ch->dma + RDMA_IRQ) & ~IDMA_ALL_IRQ_CLEAR) | IDMA_ALL_IRQ_MASK,
	       ch->dma + RDMA_IRQ);
	writel(DPP_ALL_IRQ, ch->dpp + DPP_COM_IRQ_MASK);
}

static irqreturn_t gs101_dpp_vg_dma_irq(int irq, void *data)
{
	struct gs101_dpp *dpp = data;
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_VG];
	u32 v = readl(ch->dma + RDMA_IRQ), cfg = 0;

	if (!(v & IDMA_ALL_IRQ_CLEAR))
		return IRQ_NONE;
	/* cleared along with the pending bit, so read it first (dpp_reg.c:987-1000) */
	if (v & IDMA_IRQ_CONFIG_ERR)
		cfg = readl(ch->dma + RDMA_CONFIG_ERR_STATUS);
	writel(v, ch->dma + RDMA_IRQ);

	if (v & IDMA_IRQ_FRAME_DONE)
		WRITE_ONCE(ch->irqs.dma_frames, ch->irqs.dma_frames + 1);
	if (v & IDMA_IRQ_RECOVERY)
		WRITE_ONCE(ch->irqs.recoveries, ch->irqs.recoveries + 1);
	if (v & IDMA_IRQ_ERRORS)
		gs101_dpp_vg_error(dpp, v, cfg);
	return IRQ_HANDLED;
}

static irqreturn_t gs101_dpp_vg_dpp_irq(int irq, void *data)
{
	struct gs101_dpp *dpp = data;
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_VG];
	u32 v = readl(ch->dpp + DPP_COM_IRQ_STATUS) & DPP_ALL_IRQ, cfg = 0;

	if (!v)
		return IRQ_NONE;
	if (v & DPP_IRQ_CFG_ERR)
		cfg = readl(ch->dpp + DPP_COM_CFG_ERROR_STATUS);
	writel(v, ch->dpp + DPP_COM_IRQ_STATUS);

	if (v & DPP_IRQ_FRAME_DONE)
		WRITE_ONCE(ch->irqs.dpp_frames, ch->irqs.dpp_frames + 1);
	if (v & DPP_IRQ_CFG_ERR)
		gs101_dpp_vg_error(dpp, v << 28, cfg);
	return IRQ_HANDLED;
}

static void gs101_dpp_ch_irqs(struct gs101_dpp_ch *ch, bool on)
{
	if (!ch->irq_dma || ch->irqs_on == on)
		return;
	ch->irqs_on = on;
	if (on) {
		enable_irq(ch->irq_dma);
		enable_irq(ch->irq_dpp);
	} else {
		disable_irq(ch->irq_dma);
		disable_irq(ch->irq_dpp);
	}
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

/* Channel L1: YUV (checked in gs101_plane_check_yuv) */
static int gs101_dpp_vg_seq(struct gs101_dpp *dpp, const struct drm_plane_state *ps, u32 csc,
			    struct gs101_seq_op *ops, size_t max, u8 *h_set, u8 *v_set)
{
	struct gs101_vg_fmt fmt;
	struct gs101_vg_frame f;
	const char *why;
	int ret;

	ret = gs101_plane_vg_frame(ps, csc, &f, &why);
	if (ret)
		return ret;
	/* format test: is the code of NV12 and NV21 the right way round? */
	if (f.fmt && dpp->vg_format_override <= 0x3f) {
		fmt = *f.fmt;
		fmt.dma_fmt = dpp->vg_format_override;
		f.fmt = &fmt;
	}
	*h_set = gs101_vg_coef_set(gs101_vg_h_ratio(&f));
	*v_set = gs101_vg_coef_set(gs101_vg_v_ratio(&f));
	return gs101_vg_commit_seq(&f, ops, max);
}

/*
 * Filter of the scaler, shadow registers. Android writes them when the ratio
 * register changes (dpp_reg.c:603-622). That is not enough here: after a reset
 * the ratio may match by chance while the coefficients are gone.
 */
static void gs101_dpp_vg_coefs(struct gs101_dpp_ch *ch, u8 h_set, u8 v_set)
{
	unsigned int i;
	u32 val;
	u16 off;

	if (ch->coefs_valid && ch->h_set == h_set && ch->v_set == v_set)
		return;
	for (i = 0; i < GS101_VG_COEFS; i++) {
		gs101_vg_coef(i, h_set, v_set, &off, &val);
		writel(val, ch->dpp + off);
	}
	ch->h_set = h_set;
	ch->v_set = v_set;
	ch->coefs_valid = true;
	ch->coef_writes++;
}

/*
 * HDR block with the combined curve, order of dpp_hdr_update()
 * (exynos_drm_dpp.c:943-958): tables, module bits, block enable. Shadow
 * registers. Untouched as long as no picture ever needed a curve. The reset of
 * the DPP may leave the block alone, so afterwards everything is written again,
 * also "off".
 */
static void gs101_dpp_vg_lut(struct gs101_dpp_ch *ch, const struct gs101_vg_color *c)
{
	const u32 all = HDR_MOD_OEN | HDR_MOD_EEN | HDR_MOD_GEN | HDR_MOD_TEN;
	unsigned int i;
	u32 val;
	u16 off;

	if (!c->lut && !ch->hdr_used)
		return;
	if (c->lut && !(ch->lut_valid && !memcmp(ch->eotf, c->eotf, sizeof(ch->eotf)))) {
		for (i = 0; i < GS101_VG_LUT_REGS; i++) {
			gs101_vg_lut_reg(i, c->eotf, &off, &val);
			writel(val, ch->hdr + off);
		}
		memcpy(ch->eotf, c->eotf, sizeof(ch->eotf));
		ch->lut_valid = true;
		ch->lut_writes++;
	}
	if (ch->hdr_known && ch->hdr_on == c->lut)
		return;
	val = readl(ch->hdr + HDR_MOD_CTRL) & ~all;
	writel(val | (c->lut ? HDR_MOD_OEN | HDR_MOD_EEN : 0), ch->hdr + HDR_MOD_CTRL);
	val = readl(ch->hdr + HDR_COM_CTRL) & ~HDR_COM_CTRL_EN;
	writel(val | (c->lut ? HDR_COM_CTRL_EN : 0), ch->hdr + HDR_COM_CTRL);
	ch->hdr_on = c->lut;
	ch->hdr_known = true;
	ch->hdr_used = true;
}

/*
 * Before the first write after a reset or after the domain was off.
 *
 * EL3 sets the security registers up again when the domain comes on; Android
 * expects bit 0 set for a normal channel (exynos_drm_dpp.c:585-587,
 * dma_reg_is_mst_security_enabled()). If it is not, neither the registers nor
 * the DMA are ours: leave the channel alone until the domain was off again.
 *
 * dpp_reg_init() (dpp_reg.c:804-812): "sometimes the hardware state of DPU_DMA
 * is not cleaned up normally" by the bootloader - a pending deadlock is reset
 * away first. The channel is in no window here, so nothing is reading.
 */
static int gs101_dpp_vg_first(struct gs101_dpp *dpp, struct gs101_dpp_ch *ch)
{
	u32 mst = readl(ch->dma + RDMA_MST_SECURITY);
	u32 slv = readl(ch->dma + RDMA_SLV_SECURITY);
	u32 tzpc = readl(ch->dpp + DPP_COM_TZPC);

	if (!(mst & slv & tzpc & BIT(0))) {
		WRITE_ONCE(ch->insecure, true);
		dev_warn_ratelimited(dpp->dev,
				     "L1 gesperrt (MST 0x%x, SLV 0x%x, TZPC 0x%x): Videos über die GPU\n",
				     mst, slv, tzpc);
		return -EACCES;
	}
	if (readl(ch->dma + RDMA_IRQ) & IDMA_IRQ_DEADLOCK) {
		dev_info(dpp->dev, "L1 mit gemeldetem Deadlock übernommen, Reset\n");
		gs101_seq_run(&ch->seq, ch->stop_seq.ops, ch->stop_seq.n, "DPP-Reset L1", true);
	}
	return 0;
}

/* Test pattern instead of memory (debugfs "dpp1_muster"), untouched while never used */
static void gs101_dpp_vg_set_pattern(struct gs101_dpp *dpp, struct gs101_dpp_ch *ch)
{
	struct gs101_seq_op ops[GS101_VG_PATTERN_OPS];
	bool on = READ_ONCE(dpp->vg_pattern);
	u32 v;
	int n;

	if (on == ch->pattern_on)
		return;
	if (on) {
		n = gs101_vg_pattern_seq(ops, ARRAY_SIZE(ops));
		if (WARN_ON_ONCE(n < 0) ||
		    gs101_seq_run(&dpp->ch[GS101_CH_UI].seq, ops, n, "DPP-Muster", false))
			return;
	}
	v = readl(ch->dma + RDMA_IN_REQ_DEST) & ~IDMA_REQ_DEST_SEL_MASK;
	writel(v | (on ? IDMA_REQ_DEST_SEL_MASK : 0), ch->dma + RDMA_IN_REQ_DEST);
	ch->pattern_on = on;
}

/* Set up the channel that fits the format of @ps (visible, checked) */
void gs101_dpp_update(struct gs101_dpp *dpp, struct drm_plane_state *ps,
		      const struct gs101_vg_color *color)
{
	struct gs101_seq_op ops[MAX(GS101_DPP_COMMIT_OPS, GS101_VG_COMMIT_OPS)];
	bool vg = ps->fb->format->is_yuv, start;
	struct gs101_dpp_ch *ch = &dpp->ch[vg ? GS101_CH_VG : GS101_CH_UI];
	u8 h_set, v_set;
	int n;

	n = vg ? gs101_dpp_vg_seq(dpp, ps, color->csc, ops, ARRAY_SIZE(ops), &h_set, &v_set) :
		 gs101_dpp_rgb_seq(dpp, ps, ops, ARRAY_SIZE(ops));
	if (WARN_ON_ONCE(n < 0))
		return;
	start = ch->state == GS101_DPP_OFF || ch->state == GS101_DPP_IDLE;

	/*
	 * After a reset, dpp_reg_init first (spec 5c 4.4). "on" only once
	 * the frame address is set too: otherwise the DECON would start with
	 * BASEADDR 0 (review 5c).
	 */
	if (start) {
		/* Phase 5d.2: reference and clocks before the first register access */
		if (gs101_pd_on(&dpp->pd))
			return;
		if (vg && ch->state == GS101_DPP_OFF && gs101_dpp_vg_first(dpp, ch))
			return;
		if (gs101_seq_run(&ch->seq, ch->init_seq.ops, ch->init_seq.n,
				  "DPP-Init", false))
			return;
		ch->inits++;
	}
	if (vg) {
		gs101_dpp_vg_set_pattern(dpp, ch);
		gs101_dpp_vg_coefs(ch, h_set, v_set);
		gs101_dpp_vg_lut(ch, color);
	}
	if (gs101_seq_run(&ch->seq, ops, n, "DPP-Commit", false) || !start)
		return;
	WRITE_ONCE(ch->state, GS101_DPP_ON);
	gs101_dpp_ch_irqs(ch, true);
}

/*
 * The video has left the window plan while the DECON keeps running, as in
 * Android's _dpp_disable(): only quiet the IRQs, no reset - the frame still
 * being sent may be reading (dpp_reg_deinit(reset = false)). The reference to
 * the domain stays until gs101_dpp_stop().
 */
void gs101_dpp_idle(struct gs101_dpp *dpp, unsigned int channels)
{
	static const struct gs101_vg_color no_curve;
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_VG];

	if ((channels & BIT(GS101_CH_VG)) || ch->state != GS101_DPP_ON)
		return;
	gs101_dpp_ch_irqs(ch, false);
	gs101_dpp_vg_lut(ch, &no_curve);
	gs101_seq_run(&ch->seq, ch->idle_seq.ops, ch->idle_seq.n, "DPP-Ruhe L1", true);
	ch->idles++;
	WRITE_ONCE(ch->state, GS101_DPP_IDLE);
}

/* dpp_reg_deinit with reset of IDMA and DPP (spec 5c 4.3) */
static void gs101_dpp_ch_stop(struct gs101_dpp *dpp, struct gs101_dpp_ch *ch)
{
	int ret;

	if (ch->state == GS101_DPP_OFF)
		return;
	gs101_dpp_ch_irqs(ch, false);
	ret = gs101_seq_run(&ch->seq, ch->stop_seq.ops, ch->stop_seq.n,
			    "DPP-Stopp", true);
	ch->stops++;
	/* also after an error: the next init rewrites everything */
	WRITE_ONCE(ch->state, GS101_DPP_OFF);
	WRITE_ONCE(ch->irqs.errors_since_reset, 0);
	ch->pattern_on = false;
	ch->coefs_valid = false;
	ch->lut_valid = false;
	ch->hdr_known = false;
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
	/* a new look when the domain comes on again (gs101_dpp_vg_first) */
	WRITE_ONCE(dpp->ch[GS101_CH_VG].insecure, false);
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
	ch = &dpp->ch[GS101_CH_VG];
	if (READ_ONCE(ch->state) == GS101_DPP_ON) {
		void __iomem *shadow = ch->dma + DMA_SHD_OFFSET;
		u32 c = readl(shadow + RDMA_BASEADDR_C8);
		const char *plane;

		base = readl(shadow + RDMA_BASEADDR_Y8);
		size = readl(shadow + RDMA_SRC_SIZE);
		plane = gs101_vg_fault_plane(iova, base, c, size,
					     readl(shadow + RDMA_IN_CTRL_0));
		dev_err(dpp->dev, "Video L1 (%s): Luma 0x%08x Chroma 0x%08x SRC_SIZE 0x%08x RDMA_ENABLE 0x%08x\n",
			plane ?: "Adresse außerhalb", base, c, size,
			readl(ch->dma + RDMA_ENABLE));
	}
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
static int gs101_dpp_vg_init(struct platform_device *pdev, struct gs101_dpp *dpp)
{
	struct gs101_dpp_ch *ch = &dpp->ch[GS101_CH_VG];
	struct device *dev = &pdev->dev;
	int ret, irq_dma, irq_dpp;
	phys_addr_t phys;

	if (!platform_get_resource_byname(pdev, IORESOURCE_MEM, "dma1"))
		return -ENODEV;
	ret = gs101_dpp_ch_init(pdev, ch, "L1", "dma1", "dpp1");
	if (ret)
		return ret;
	ch->hdr = gs101_map(pdev, "hdr1", &phys);
	if (IS_ERR(ch->hdr))
		return PTR_ERR(ch->hdr);
	ret = gs101_seq_fill(&ch->init_seq,
			     gs101_vg_init_seq(ch->init_seq.ops, GS101_SEQ_MAX_OPS)) ?:
	      gs101_seq_fill(&ch->idle_seq,
			     gs101_vg_idle_seq(ch->idle_seq.ops, GS101_SEQ_MAX_OPS));
	if (ret)
		return ret;

	/* off until the first init: before that nothing holds the domain for L1 */
	irq_dma = platform_get_irq_byname(pdev, "dma1");
	if (irq_dma < 0)
		return irq_dma;
	irq_dpp = platform_get_irq_byname(pdev, "dpp1");
	if (irq_dpp < 0)
		return irq_dpp;
	ret = devm_request_irq(dev, irq_dma, gs101_dpp_vg_dma_irq, IRQF_NO_AUTOEN,
			       "gs101-dpp1-dma", dpp) ?:
	      devm_request_irq(dev, irq_dpp, gs101_dpp_vg_dpp_irq, IRQF_NO_AUTOEN,
			       "gs101-dpp1", dpp);
	if (ret)
		return ret;
	ch->irq_dma = irq_dma;
	ch->irq_dpp = irq_dpp;
	return 0;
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
	dpp->vg_format_override = U32_MAX;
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
	ret = gs101_dpp_vg_init(pdev, dpp);
	if (ret) {
		dev_warn(dev, "Videokanal L1 nicht nutzbar: %d\n", ret);
		l1->dma = NULL;
	} else {
		debugfs_create_devm_seqfile(dev, "dpp1", gs101_debugfs_root,
					    gs101_dpp1_show);
		debugfs_create_devm_seqfile(dev, "dpp1-hdr", gs101_debugfs_root,
					    gs101_dpp1_hdr_show);
		debugfs_create_devm_seqfile(dev, "dpp1-regs", gs101_debugfs_root,
					    gs101_dpp1_regs_show);
		debugfs_create_x32("dpp1_format_override", 0600, gs101_debugfs_root,
				   &dpp->vg_format_override);
		debugfs_create_bool("dpp1_muster", 0600, gs101_debugfs_root,
				    &dpp->vg_pattern);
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

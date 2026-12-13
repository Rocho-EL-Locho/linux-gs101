// SPDX-License-Identifier: GPL-2.0-only
/*
 * DPP L0 (DPU_DMA + DPP) des gs101, in DRM die Primärebene. Je Commit
 * werden Bildadresse, Größen und Format gesetzt (dpp_reg_configure_params).
 * Beim Boot bleibt alles Übrige, wie der Bootloader es eingerichtet hat;
 * ab dem ersten Display aus setzt der Treiber IDMA und DPP zurück und
 * richtet sie beim nächsten Commit selbst ein (Phase 5c, Abläufe in
 * gs101_decon_seq.c).
 *
 * Lokal für das Pixel 6, nicht für upstream.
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
	GS101_DPP_ADOPTED,	/* Bootloader-Zustand übernommen (Boot) */
	GS101_DPP_ON,		/* nach Reset selbst eingerichtet */
	GS101_DPP_OFF,		/* zurückgesetzt: BASEADDR 0, nicht lesen lassen */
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
	struct gs101_pd pd;		/* Phase 5d.2: Domänen DPU/DISP */
	struct device_link *decon_link;	/* 5e.3 Schritt 3: DPP → DECON (Runtime-PM) */
	struct drm_plane plane;
	u32 format_override;	/* debugfs; > 0x3f = aus (Formattest, Aufgabe 5) */
	/* Phase 5c: geändert nur im Commit-Ablauf (DRM arbeitet ihn je CRTC der Reihe nach ab) */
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
	/* Spalte 2 = Schattenregister: das, was die Hardware gerade benutzt */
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
	/* atomic_check hat das schon ausgeschlossen (gs101_dpp_check_addr) */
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
	 * Nach einem Reset zuerst dpp_reg_init (Spec 5c 4.4). „an“ erst, wenn
	 * auch die Bildadresse steht: Sonst startete der DECON mit
	 * BASEADDR 0 (Review 5c).
	 */
	if (dpp->state == GS101_DPP_OFF) {
		/* Phase 5d.2: Referenz und Takte vor dem ersten Registerzugriff */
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
 * Ebene aus: nur über drm_atomic_helper_disable_planes_on_crtc() aus dem
 * DECON-Abschalten (@state ist dann NULL), nach dem DECON-Stopp.
 * dpp_reg_deinit mit Reset von IDMA und DPP (Spec 5c 4.3).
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
	/* auch nach einem Fehler: die nächste Init schreibt alles neu */
	WRITE_ONCE(dpp->state, GS101_DPP_OFF);
	if (dpp->stops == 1 || ret)
		dev_info(dpp->dev, "Stopp (%d): RDMA_IN_CTRL_0 0x%08x BASEADDR_Y8 0x%08x DPP_IO_CON 0x%08x\n",
			 ret, readl(dpp->dma + RDMA_IN_CTRL_0),
			 readl(dpp->dma + RDMA_BASEADDR_Y8),
			 readl(dpp->dpp + DPP_COM_IO_CON));
	/*
	 * Phase 5d.2: gestoppt und zurückgesetzt – Referenz abgeben (DECON gibt
	 * zuletzt ab); die Takte schaltet der Runtime-Suspend ab
	 */
	gs101_pd_off(&dpp->pd);
}

/*
 * 5e.3 Schritt 3: Gerätelink DPP → DECON mit DL_FLAG_PM_RUNTIME, wie der
 * Link DSIM → DECON (gs101_dsim.c). Kunde der SysMMU ist der DECON
 * (Android: iommus an drmdecon0, die DPP-Knoten haben keins); die SysMMU
 * ist nur zwischen Runtime-Resume und -Suspend des DECON programmiert. Der
 * DMA der Ebene darf darum nur laufen, solange der DECON aktiv ist.
 *
 * Der Ablauf hält das schon ein: Beim Einschalten holt der CRTC seine
 * Referenz vor dem ersten Commit der Ebene (modeset_enables vor
 * commit_planes), der DECON startet nur in den Zuständen an/übernommen und
 * hält dort seine Referenz, und beim Abschalten ist die Ebene
 * zurückgesetzt, bevor der DECON abgibt (gs101_decon_atomic_disable). Nicht
 * hart galt es in zwei Fällen: Scheitert das Einschalten der Domäne am
 * DECON (Zustand fehler), richtete der folgende Ebenen-Commit den DPP mit
 * eigener Referenz allein ein; und hielt pd_keep=1 beim Eintritt in die
 * Hibernation die Referenzen, gibt Display aus danach nur die des DECON
 * ab. Mit dem Link weckt jedes Resume des DPP zuerst den DECON (und der
 * seine Lieferanten), und der DECON schläft erst nach dem DPP.
 *
 * Wie beim DSIM: beim Binden, mit DL_FLAG_RPM_ACTIVE (der DPP ist seit dem
 * Probe aktiv) und DL_FLAG_STATELESS. Der Link stellt den DPP in der
 * Geräteliste hinter den DECON: Im Systemschlaf ruht der DPP vor ihm
 * (suspend_late) und wacht nach ihm auf.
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
 * 5e.3 Schritt 3: Stand der Ebene bei einem SysMMU-Seitenfehler (Android:
 * decon_dump_all aus dpu_sysmmu_fault_handler). Läuft im IRQ-Thread der
 * SysMMU; Register nur, wenn der DPP aktiv ist.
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
 * Hibernation Schritt 4: wie der DECON (gs101_decon.c) hängen die
 * cmu_dpu-Gates des DPP an seinem Runtime-Zustand, damit „aktiv“ auch hier
 * „Domäne und Takte an“ heißt (Leseweg dpp/dpp-regs). Bisher schaltete
 * gs101_pd_off die Takte vor dem asynchronen Abgeben ab: Bis zum
 * Runtime-Suspend war der DPP noch „aktiv“, aber ohne eigene Takte. Android
 * hat für den DPP keine eigenen Takte; im Port hält er dieselben Gates wie
 * der DECON.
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
 * Systemschlaf: wie beim DECON (Referenz aus device_prepare). Nur wenn der
 * DPP zurückgesetzt ist (Durchsicht: nach gescheitertem DECON-Stopp oder
 * „übernommen“ ohne gebundene Anzeige läuft sein DMA womöglich noch – dann
 * Gates an lassen wie bis r269, sie fallen mit der Domäne in noirq).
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

	/* DMA-Gerät der Karte ist ab 5e.3 Schritt 3 der DECON (gs101_decon_bind) */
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
	 * RDMA_BASEADDR_Y8 hat 32 Bit; die passende DMA-Maske trägt ab 5e.3
	 * Schritt 3 der DECON als DMA-Gerät (Android ebenso: die DPP hat keine).
	 * gs101_dpp_check_addr() prüft die Adresse je Commit.
	 */
	/* Domänen an, Takte laufen (Bootloader): Runtime-PM „aktiv“ (Phase 5d.2) */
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

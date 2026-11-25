// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM-Treiber für die Anzeige des Google gs101 (Pixel 6), Phase 5a:
 * übernimmt die vom Bootloader eingerichtete Kette DECON0 → DSC → DSIM0
 * → Panel. Spec: Pixel6-Repo, docs/superpowers/specs/
 * 2026-10-13-pixel6-phase5a-display-treiber-design.md
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/aperture.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>

#include "gs101_drm.h"

struct dentry *gs101_debugfs_root;

bool gs101_pd_keep;
module_param_named(pd_keep, gs101_pd_keep, bool, 0644);
MODULE_PARM_DESC(pd_keep, "Energiedomänen DPU/DISP bei Display aus nicht abschalten (Verhalten 5d.1, Notschalter Spec 5d.2 3.4)");

/*
 * devm: Referenz abgeben und – solange das Gerät laut Runtime-PM aktiv ist –
 * die Takte, die dieser Zustand hält (Probe-Fehler, Review 5d.2). Läuft
 * nach pm_runtime_disable (devm gibt in umgekehrter Reihenfolge frei).
 */
static void gs101_pd_release(void *data)
{
	struct gs101_pd *pd = data;

	if (!pm_runtime_status_suspended(pd->dev)) {
		clk_bulk_disable_unprepare(pd->nclks, pd->clks);
		pm_runtime_set_suspended(pd->dev);
	}
	if (pd->held)
		pm_runtime_put_noidle(pd->dev);
	pd->held = false;
}

/*
 * Probe: Die Domänen sind an (Bootloader), die Takte laufen. Runtime-PM
 * „aktiv“ mit gehaltener Referenz, Takte einschalten (zählt nur hoch) –
 * „aktiv“ heißt ab Hibernation Schritt 4 immer „Takte an“ (siehe unten).
 * Scheitert der Probe danach, gibt devm beides wieder ab; die Domänen
 * bleiben trotzdem an, weil genpd vor sync_state nichts abschaltet.
 */
int gs101_pd_init(struct gs101_pd *pd, struct device *dev, bool clocks)
{
	int ret;

	pd->dev = dev;
	if (clocks) {
		pd->nclks = devm_clk_bulk_get_all(dev, &pd->clks);
		if (pd->nclks < 0)
			return dev_err_probe(dev, pd->nclks, "cmu_dpu-Takte fehlen\n");
		ret = clk_bulk_prepare_enable(pd->nclks, pd->clks);
		if (ret)
			return dev_err_probe(dev, ret, "cmu_dpu-Takte\n");
	}
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pd->held = true;
	/* vor devm_pm_runtime_enable anmelden: devm gibt in umgekehrter Reihenfolge frei */
	ret = devm_add_action_or_reset(dev, gs101_pd_release, pd);
	if (ret)
		return ret;
	return devm_pm_runtime_enable(dev);
}

/*
 * Display an, vor dem ersten Registerzugriff: Domänen an. Die cmu_dpu-Takte
 * von DECON und DPP schaltet ihr Runtime-Resume ein (gs101_pd_clk_on).
 */
int gs101_pd_on(struct gs101_pd *pd)
{
	int ret;

	if (pd->held)
		return 0;
	ret = pm_runtime_resume_and_get(pd->dev);
	if (ret) {
		dev_err(pd->dev, "Energiedomäne an: %d\n", ret);
		return ret;
	}
	pd->held = true;
	pd->ons++;
	return 0;
}

/* Display aus, nach dem Stopp: Referenz abgeben (außer pd_keep); Takte im Runtime-Suspend */
void gs101_pd_off(struct gs101_pd *pd)
{
	if (!pd->held || READ_ONCE(gs101_pd_keep))
		return;
	pd->held = false;
	pd->offs++;
	pm_runtime_put(pd->dev);
}

/*
 * Hibernation (Schritt 4), DSIM-Eintritt wie Androids dsim_encoder_disable
 * (pm_runtime_put_sync): Referenz synchron abgeben, auch bei pd_keep – der
 * DSIM soll in ULPS gehen; die Domänen hält dann der DECON (pd_keep).
 */
void gs101_pd_put_sync(struct gs101_pd *pd)
{
	if (!pd->held)
		return;
	pd->held = false;
	pd->offs++;
	pm_runtime_put_sync(pd->dev);
}

/*
 * Hibernation Schritt 4, Punkt 7 des Auftrags: Die cmu_dpu-Gates von DECON
 * und DPP hängen an deren Runtime-PM-Zustand wie bei Androids
 * decon_runtime_suspend/_resume (aclk). Damit gilt: Runtime-PM aktiv ⇒
 * Domäne an und Takte an. Den DSIM hält der Gerätelink DSIM → DECON
 * (gs101_dsim.c): DSIM aktiv ⇒ DECON aktiv ⇒ Takte an. Die Lesewege
 * prüfen „aktiv“ über gs101_pd_active() (pm_runtime_get_if_active): Der
 * Status ist erst nach dem Resume-Rückruf ACTIVE und schon vor dem
 * Suspend-Rückruf SUSPENDING, und bei abgeschaltetem Runtime-PM
 * (Systemschlaf ab suspend_late) liefert die Abfrage -EINVAL – dann wird
 * nichts gelesen. Im Systemschlaf hält die Referenz aus device_prepare()
 * die Geräte aktiv; darum schalten DECON und DPP ihre Gates in
 * suspend_late per pm_runtime_force_suspend() ab und in resume_early bzw.
 * beim nächsten Display an wieder ein.
 */
int gs101_pd_clk_on(struct gs101_pd *pd)
{
	return clk_bulk_prepare_enable(pd->nclks, pd->clks);
}

void gs101_pd_clk_off(struct gs101_pd *pd)
{
	clk_bulk_disable_unprepare(pd->nclks, pd->clks);
}

bool gs101_pd_active(struct gs101_pd *pd)
{
	return pm_runtime_get_if_active(pd->dev) > 0;
}

void gs101_pd_idle(struct gs101_pd *pd)
{
	pm_runtime_put(pd->dev);
}

void __iomem *gs101_map(struct platform_device *pdev, const char *name,
			phys_addr_t *phys)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	void __iomem *base = devm_ioremap_resource(&pdev->dev, res);

	if (!IS_ERR(base))
		*phys = res->start;
	return base;
}

/* gleiche Zeilen wie scripts/dpu-regdump.py: diff gegen die Dumps geht direkt */
void gs101_dump_ranges(struct seq_file *s, const char *blk, void __iomem *base,
		       phys_addr_t phys, const struct gs101_reg_range *r, size_t n)
{
	size_t i;
	u32 off;

	for (i = 0; i < n; i++)
		for (off = r[i].from; off < r[i].to; off += 4)
			seq_printf(s, "%-14s 0x%08llX +0x%04X = 0x%08X\n", blk,
				   (unsigned long long)phys + off, off,
				   readl(base + off));
}

/* Reihenfolge = Bind-Reihenfolge: DPP (Ebene) vor DECON (CRTC) vor DSIM */
static struct platform_driver * const gs101_drivers[] = {
	&gs101_dpp_driver,
	&gs101_decon_driver,
	&gs101_dsim_driver,
};

DEFINE_DRM_GEM_DMA_FOPS(gs101_drm_fops);

static const struct drm_driver gs101_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.fops = &gs101_drm_fops,
	.name = "gs101-drm",
	.desc = "Google gs101 (Pixel 6) Anzeige",
	.major = 1,
	.minor = 0,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

/*
 * Ohne Vblank-Unterstützung: Das Flip-Ereignis schickt der DECON bei
 * „Bildende“ (oder der Wächter). Darum hier auf flip_done warten statt
 * auf Vblanks; erst danach dürfen alte Puffer freigegeben werden.
 */
static void gs101_drm_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;

	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_funcs gs101_mode_config_funcs = {
	/* „dirty“: CPU-Zeichner (fbdev-Konsole) lösen so einen Commit aus */
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const struct drm_mode_config_helper_funcs gs101_mode_config_helpers = {
	.atomic_commit_tail = gs101_drm_commit_tail,
};

/*
 * simple-framebuffer wartet auf dieselben Regulatoren wie das Panel und
 * bindet sonst womöglich erst nach uns – aperture erfasst nur schon
 * gebundene Geräte. Zwei Anzeige-Geräte zwingen phoc in den Mehr-GPU-Modus
 * mit Pufferimporten, die der DPP nicht kann (32 Bit, zusammenhängend):
 * Der Greeter stürzt dann ab (2026-10-13, r15). Darum das Gerät endgültig
 * entfernen. Ist gs101-drm gesperrt, läuft das hier nicht: simpledrm bleibt
 * als Rückfall.
 */
static void gs101_drm_remove_simplefb(struct drm_device *drm)
{
	struct device_node *chosen, *np;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return;
	for_each_child_of_node(chosen, np) {
		struct platform_device *pdev;

		if (!of_device_is_compatible(np, "simple-framebuffer"))
			continue;
		pdev = of_find_device_by_node(np);
		if (!pdev)
			continue;
		drm_info(drm, "entferne %s (simpledrm)\n", dev_name(&pdev->dev));
		of_platform_device_destroy(&pdev->dev, NULL);
		put_device(&pdev->dev);
	}
	of_node_put(chosen);
}

static int gs101_drm_bind(struct device *dev)
{
	struct drm_device *drm;
	int ret;

	drm = __devm_drm_dev_alloc(dev, &gs101_drm_driver, sizeof(*drm), 0);
	if (IS_ERR(drm))
		return PTR_ERR(drm);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.funcs = &gs101_mode_config_funcs;
	drm->mode_config.helper_private = &gs101_mode_config_helpers;

	ret = component_bind_all(dev, drm);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	/* erst jetzt: Das Panel hält VCI bereits (Spec 4.4) */
	ret = aperture_remove_all_conflicting_devices(gs101_drm_driver.name);
	if (ret)
		goto err_unbind;
	gs101_drm_remove_simplefb(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_unbind;
	/*
	 * Erst nach erfolgreichem Anmelden: Scheitert das Binden, gibt der
	 * Component-Kern das devm-drm_device frei – System-Suspend/Shutdown
	 * dürfen dann keinen alten Zeiger finden (Review S.1).
	 */
	dev_set_drvdata(dev, drm);

	drm_client_setup(drm, NULL);
	drm_info(drm, "gs101-drm angemeldet, simpledrm verdrängt\n");
	return 0;

err_unbind:
	component_unbind_all(dev, drm);
	return ret;
}

static void gs101_drm_unbind(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);

	drm_dev_unregister(drm);
	drm_atomic_helper_shutdown(drm);
	component_unbind_all(dev, drm);
	dev_set_drvdata(dev, NULL);
}

static const struct component_master_ops gs101_drm_master_ops = {
	.bind = gs101_drm_bind,
	.unbind = gs101_drm_unbind,
};

static int gs101_drm_probe(struct platform_device *pdev)
{
	struct component_match *match = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_drivers); i++) {
		struct device_driver *drv = &gs101_drivers[i]->driver;
		struct device *p = NULL, *d;

		while ((d = platform_find_device_by_driver(p, drv))) {
			put_device(p);
			component_match_add(&pdev->dev, &match,
					    component_compare_dev, d);
			p = d;
		}
		put_device(p);
	}
	if (IS_ERR_OR_NULL(match))
		return match ? PTR_ERR(match) : -ENODEV;

	return component_master_add_with_match(&pdev->dev,
					       &gs101_drm_master_ops, match);
}

static void gs101_drm_remove(struct platform_device *pdev)
{
	component_master_del(&pdev->dev, &gs101_drm_master_ops);
}

/* Beim Ausschalten/Neustart das Panel sauber schlafen legen */
static void gs101_drm_shutdown(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	if (drm)
		drm_atomic_helper_shutdown(drm);
}

/*
 * S.1: System-Suspend wie „Display aus“ – Pipeline und Panel ab, bevor
 * genpd die Domänen DPU/DISP in der noirq-Phase anfasst (ohne das: kein
 * Bildende, DSI-Ausfall, Phosh-Absturz nach dem Aufwachen). DECON/DPP/DSIM
 * haben keine eigenen Sleep-Ops, die Reihenfolge zu ihnen spielt keine Rolle.
 */
static int gs101_drm_sys_suspend(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);

	return drm ? drm_mode_config_helper_suspend(drm) : 0;
}

static int gs101_drm_sys_resume(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);

	return drm ? drm_mode_config_helper_resume(drm) : 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gs101_drm_pm_ops, gs101_drm_sys_suspend,
				gs101_drm_sys_resume);

static struct platform_driver gs101_drm_platform_driver = {
	.probe = gs101_drm_probe,
	.remove = gs101_drm_remove,
	.shutdown = gs101_drm_shutdown,
	.driver = {
		.name = "gs101-drm",
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&gs101_drm_pm_ops),
	},
};

static int __init gs101_drm_init(void)
{
	struct platform_device *pdev;
	int ret;

	gs101_debugfs_root = debugfs_create_dir("gs101-drm", NULL);
	ret = platform_register_drivers(gs101_drivers, ARRAY_SIZE(gs101_drivers));
	if (ret)
		return ret;
	ret = platform_driver_register(&gs101_drm_platform_driver);
	if (ret)
		goto err_drivers;

	/* Master ohne DT-Knoten (wie exynos_drm); sammelt DPP, DECON, DSIM */
	pdev = platform_device_register_simple("gs101-drm", -1, NULL, 0);
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
		goto err_master;
	}
	return 0;

err_master:
	platform_driver_unregister(&gs101_drm_platform_driver);
err_drivers:
	platform_unregister_drivers(gs101_drivers, ARRAY_SIZE(gs101_drivers));
	return ret;
}
/* Kein module_exit: Entladen würde die Takte der laufenden Anzeige abgeben (Spec 4.5). */
module_init(gs101_drm_init);

MODULE_DESCRIPTION("Google gs101: Anzeige (DECON/DPP/DSIM)");
MODULE_LICENSE("GPL");

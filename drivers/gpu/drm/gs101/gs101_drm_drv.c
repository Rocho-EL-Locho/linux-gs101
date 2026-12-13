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
#include "gs101_hiber.h"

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
	/*
	 * 5e.3 Schritt 4: „aktiv“ setzen weckt die Lieferanten des Geräts –
	 * beim DECON die drei SysMMUs der DPU (Gerätelinks mit
	 * DL_FLAG_PM_RUNTIME). Scheitert das, bliebe das Gerät „suspended“,
	 * während der Treiber es für aktiv hielte: dann lieber kein Probe
	 * (simpledrm bleibt).
	 */
	ret = pm_runtime_set_active(dev);
	if (ret) {
		clk_bulk_disable_unprepare(pd->nclks, pd->clks);
		return dev_err_probe(dev, ret, "Runtime-PM aktiv setzen (Lieferanten)\n");
	}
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
 * Hibernation (Schritt 4): Ein- und Austritt bestehen aus dem Ab- und
 * Einschalten der Ausgänge; deren Dauer geht an die Steuerung (debugfs).
 */
/*
 * Hibernation: drm_atomic_helper_update_legacy_modeset_state() (aus
 * modeset_disables) leitet den Legacy-DPMS-Wert aus crtc_state->active ab und
 * meldet in der Hibernation (active = 0, self_refresh_active = 1) „Off“, obwohl
 * das Panel sein Bild weiter zeigt. Bewusste Abweichung: Der Wert bleibt „On“,
 * denn er ist der einzige Display-Zustand, den Userspace ohne Compositor lesen
 * kann (sysfs „dpms“; der Einschlafdienst schliefe sonst bei stehendem Bild
 * ein). Android liest ihn nicht, daher dort ohne Folgen.
 */
static void gs101_drm_hiber_legacy_dpms(struct drm_atomic_commit *state)
{
	struct drm_connector_state *new_conn_state;
	struct drm_connector *connector;
	struct drm_crtc_state *crtc_state;
	int i;

	for_each_new_connector_in_state(state, connector, new_conn_state, i) {
		if (!new_conn_state->crtc)
			continue;
		crtc_state = drm_atomic_get_new_crtc_state(state, new_conn_state->crtc);
		if (crtc_state && crtc_state->self_refresh_active)
			connector->dpms = DRM_MODE_DPMS_ON;
	}
}

static void gs101_drm_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;
	struct drm_crtc_state *old_cs, *new_cs;
	struct drm_crtc *crtc;
	ktime_t t0, t1;
	int i;

	t0 = ktime_get();
	drm_atomic_helper_commit_modeset_disables(drm, state);
	gs101_drm_hiber_legacy_dpms(state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	t1 = ktime_get();
	for_each_oldnew_crtc_in_state(state, crtc, old_cs, new_cs, i)
		gs101_hiber_note(gs101_decon_hiber(crtc), old_cs->self_refresh_active,
				 new_cs->self_refresh_active, new_cs->active, t0, t1);
	drm_atomic_helper_commit_planes(drm, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

/*
 * Hibernation (Schritt 4): äußerer Tail wie Androids commit_tail
 * (exynos_drm_drv.c): Betrifft der Commit einen aktiven CRTC (alt oder
 * neu), ist die Hibernation vom Warten auf die Fences bis nach dem inneren
 * Tail gesperrt; danach stellt unblock_enter den 50-ms-Zeitgeber neu.
 * Sonst wie commit_tail in drm_atomic_helper.c; ohne
 * drm_self_refresh_helper_update_avg_times – der Port nutzt die
 * Self-Refresh-Helfer des DRM-Kerns nicht (Android ebenso).
 */
static void gs101_drm_commit_tail_outer(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;
	const struct drm_mode_config_helper_funcs *funcs = dev->mode_config.helper_private;
	struct drm_crtc_state *old_cs, *new_cs;
	struct drm_crtc *crtc;
	unsigned int mask = 0;
	int i;

	for_each_oldnew_crtc_in_state(state, crtc, old_cs, new_cs, i) {
		if (new_cs->active || old_cs->active) {
			gs101_hiber_block(gs101_decon_hiber(crtc));
			mask |= drm_crtc_mask(crtc);
		}
	}

	drm_atomic_helper_wait_for_fences(dev, state, false);
	drm_atomic_helper_wait_for_dependencies(state);
	funcs->atomic_commit_tail(state);

	/* nach hw_done nur noch die CRTC-Zeiger, nicht die Zustände */
	for_each_new_crtc_in_state(state, crtc, new_cs, i)
		if (mask & drm_crtc_mask(crtc))
			gs101_hiber_unblock_enter(gs101_decon_hiber(crtc));

	drm_atomic_helper_commit_cleanup_done(state);
	drm_atomic_commit_put(state);
}

static void gs101_drm_commit_work(struct work_struct *work)
{
	gs101_drm_commit_tail_outer(container_of(work, struct drm_atomic_commit,
						 commit_work));
}

/*
 * Hibernation (Schritt 4): drm_atomic_helper_commit mit Androids
 * Stall-Regel (exynos_atomic_commit): War der alte Zustand Self-Refresh,
 * wartet ein nicht blockierender Commit auf den vorigen, statt -EBUSY zu
 * liefern – sonst bekäme phoc beim ersten Bild nach dem Eintritt, solange
 * der Eintritts-Commit sein flip_done noch nicht hat, „Device or resource
 * busy“ (Plan Risiko 3). Der Commit bleibt nicht blockierend (Arbeit auf
 * system_dfl_wq wie bisher). Sonst Zeile für Zeile wie der DRM-Helfer,
 * damit sich mit Hibernation aus nichts ändert.
 */
static int gs101_drm_atomic_commit(struct drm_device *dev,
				   struct drm_atomic_commit *state, bool nonblock)
{
	struct drm_crtc_state *old_cs;
	struct drm_crtc *crtc;
	bool stall = !nonblock;
	int i, ret;

	if (state->async_update) {
		ret = drm_atomic_helper_prepare_planes(dev, state);
		if (ret)
			return ret;
		drm_atomic_helper_async_commit(dev, state);
		drm_atomic_helper_unprepare_planes(dev, state);
		return 0;
	}

	if (!stall) {
		for_each_old_crtc_in_state(state, crtc, old_cs, i) {
			if (old_cs->self_refresh_active) {
				stall = true;
				break;
			}
		}
	}

	ret = drm_atomic_helper_setup_commit(state, !stall);
	if (ret)
		return ret;

	INIT_WORK(&state->commit_work, gs101_drm_commit_work);

	ret = drm_atomic_helper_prepare_planes(dev, state);
	if (ret)
		return ret;

	if (!nonblock) {
		ret = drm_atomic_helper_wait_for_fences(dev, state, true);
		if (ret)
			goto err;
	}

	ret = drm_atomic_helper_swap_state(state, true);
	if (ret)
		goto err;

	drm_atomic_commit_get(state);
	if (nonblock)
		queue_work(system_dfl_wq, &state->commit_work);
	else
		gs101_drm_commit_tail_outer(state);
	return 0;

err:
	drm_atomic_helper_unprepare_planes(dev, state);
	return ret;
}

static const struct drm_mode_config_funcs gs101_mode_config_funcs = {
	/* „dirty“: CPU-Zeichner (fbdev-Konsole) lösen so einen Commit aus */
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = gs101_drm_atomic_commit,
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
	/* Hibernation (Schritt 4): erst jetzt darf die Steuerung committen */
	gs101_hiber_start(gs101_decon_hiber(drm_crtc_from_index(drm, 0)));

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

	gs101_hiber_stop(gs101_decon_hiber(drm_crtc_from_index(drm, 0)));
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

/*
 * Beim Ausschalten/Neustart das Panel sauber schlafen legen. Hibernation
 * (Schritt 4): vorher sperren und die Eintrittsarbeit abbrechen; aus dem
 * Self-Refresh schaltet drm_atomic_helper_shutdown ganz ab.
 */
static void gs101_drm_shutdown(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	if (!drm)
		return;
	gs101_hiber_suspend(gs101_decon_hiber(drm_crtc_from_index(drm, 0)));
	drm_atomic_helper_shutdown(drm);
}

/*
 * S.1: System-Suspend wie „Display aus“ – Pipeline und Panel ab, bevor
 * genpd die Domänen DPU/DISP in der noirq-Phase anfasst (ohne das: kein
 * Bildende, DSI-Ausfall, Phosh-Absturz nach dem Aufwachen). DECON/DPP/DSIM
 * haben keine eigenen Sleep-Ops in dieser Phase (DECON und DPP erst in
 * suspend_late), die Reihenfolge zu ihnen spielt keine Rolle. Achtung
 * (Durchsicht): Der Gerätelink DSIM→DECON schiebt DSIM samt Panel und
 * Backlight in dpm_list hinter diesen Master – sie suspendieren also vor
 * ihm. Bekommen Panel oder Backlight je eigene Sleep- oder Shutdown-
 * Rückrufe, liefen die vor dem Display aus hier.
 *
 * Hibernation (Schritt 4): vorher sperren und die Eintrittsarbeit
 * abbrechen, nach dem Resume entsperren. Steht die Anzeige im Self-Refresh,
 * schaltet drm_atomic_helper_suspend sie von dort ganz ab (dupliziert mit
 * active = effectively_active). Abweichung (Plan 2.3): Android tritt im
 * Suspend in die Hibernation ein (für AOD); Phosh kennt kein AOD.
 */
static int gs101_drm_sys_suspend(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct gs101_hiber *h;
	int ret;

	if (!drm)
		return 0;
	h = gs101_decon_hiber(drm_crtc_from_index(drm, 0));
	gs101_hiber_suspend(h);
	ret = drm_mode_config_helper_suspend(drm);
	if (ret)
		gs101_hiber_resume(h);
	return ret;
}

static int gs101_drm_sys_resume(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	int ret;

	if (!drm)
		return 0;
	ret = drm_mode_config_helper_resume(drm);
	gs101_hiber_resume(gs101_decon_hiber(drm_crtc_from_index(drm, 0)));
	return ret;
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

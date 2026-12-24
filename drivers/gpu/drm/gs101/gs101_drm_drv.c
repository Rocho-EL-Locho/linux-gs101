// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM driver for the display of the Google gs101 (Pixel 6), phase 5a:
 * takes over the chain DECON0 → DSC → DSIM0 → panel set up by the
 * bootloader. Spec: Pixel6 repo, docs/superpowers/specs/
 * 2026-10-13-pixel6-phase5a-display-treiber-design.md
 *
 * Local for the Pixel 6, not for upstream.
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
#include "gs101_qos.h"

struct dentry *gs101_debugfs_root;

bool gs101_pd_keep;
module_param_named(pd_keep, gs101_pd_keep, bool, 0644);
MODULE_PARM_DESC(pd_keep, "Energiedomänen DPU/DISP bei Display aus nicht abschalten (Verhalten 5d.1, Notschalter Spec 5d.2 3.4)");

/*
 * devm: drop the reference and - as long as runtime PM considers the device
 * active - the clocks that this state holds (probe error, review 5d.2). Runs
 * after pm_runtime_disable (devm releases in reverse order).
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
 * Probe: the domains are on (bootloader), the clocks are running. Runtime PM
 * "active" with a held reference, enable the clocks (only counts up) -
 * from hibernation step 4 on "active" always means "clocks on" (see below).
 * If the probe fails afterwards, devm releases both again; the domains
 * stay on anyway, because genpd switches nothing off before sync_state.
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
	 * 5e.3 step 4: setting "active" wakes the suppliers of the device -
	 * for the DECON the three SysMMUs of the DPU (device links with
	 * DL_FLAG_PM_RUNTIME). If that fails, the device would stay "suspended"
	 * while the driver considered it active: then better no probe
	 * (simpledrm stays).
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
 * Display on, before the first register access: domains on. The cmu_dpu
 * clocks of DECON and DPP are enabled by their runtime resume (gs101_pd_clk_on).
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

/* Display off, after the stop: drop the reference (unless pd_keep); clocks in runtime suspend */
void gs101_pd_off(struct gs101_pd *pd)
{
	if (!pd->held || READ_ONCE(gs101_pd_keep))
		return;
	pd->held = false;
	pd->offs++;
	pm_runtime_put(pd->dev);
}

/*
 * Hibernation (step 4), DSIM entry like Android's dsim_encoder_disable
 * (pm_runtime_put_sync): drop the reference synchronously, even with pd_keep -
 * the DSIM is to enter ULPS; the domains are then held by the DECON (pd_keep).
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
 * Hibernation step 4, item 7 of the task: the cmu_dpu gates of DECON
 * and DPP follow their runtime PM state as in Android's
 * decon_runtime_suspend/_resume (aclk). Thus: runtime PM active ⇒
 * domain on and clocks on. The DSIM is held by the device link DSIM → DECON
 * (gs101_dsim.c): DSIM active ⇒ DECON active ⇒ clocks on. The read paths
 * check "active" via gs101_pd_active() (pm_runtime_get_if_active): the
 * status is ACTIVE only after the resume callback and already
 * SUSPENDING before the suspend callback, and with runtime PM disabled
 * (system sleep from suspend_late on) the query returns -EINVAL - then
 * nothing is read. In system sleep the reference from device_prepare()
 * keeps the devices active; therefore DECON and DPP switch their gates off
 * in suspend_late via pm_runtime_force_suspend() and on again in
 * resume_early or at the next display on.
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

/* same lines as scripts/dpu-regdump.py: diff against the dumps works directly */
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

/* Order = bind order: DPP (plane) before DECON (CRTC) before DSIM */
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
 * Without vblank support: the DECON sends the flip event at
 * "frame done" (or the watchdog). Therefore wait for flip_done here instead
 * of vblanks; only then may old buffers be released.
 * Hibernation (step 4): entry and exit consist of disabling and
 * enabling the outputs; their duration goes to the controller (debugfs).
 */
/*
 * Hibernation: drm_atomic_helper_update_legacy_modeset_state() (from
 * modeset_disables) derives the legacy DPMS value from crtc_state->active and
 * reports "Off" in hibernation (active = 0, self_refresh_active = 1), although
 * the panel keeps showing its frame. Deliberate deviation: the value stays "On",
 * because it is the only display state that userspace can read without a
 * compositor (sysfs "dpms"; the suspend service would otherwise go to sleep
 * with a static frame). Android does not read it, so no consequences there.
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
	struct gs101_qos_req req = { };
	struct drm_crtc *crtc;
	ktime_t t0, t1;
	bool active = false, off = false;
	int i;

	t0 = ktime_get();
	drm_atomic_helper_commit_modeset_disables(drm, state);
	gs101_drm_hiber_legacy_dpms(state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	t1 = ktime_get();
	for_each_oldnew_crtc_in_state(state, crtc, old_cs, new_cs, i)
		gs101_hiber_note(gs101_decon_hiber(crtc), old_cs->self_refresh_active,
				 new_cs->self_refresh_active, new_cs->active, t0, t1);
	/* Phase 5f: one CRTC; a copy, as the state is not ours any more after hw_done */
	for_each_new_crtc_in_state(state, crtc, new_cs, i) {
		req = gs101_decon_qos(new_cs);
		active = new_cs->active;
		off = !active;
	}
	/*
	 * Off or into hibernation: the DECON has been stopped above, nothing
	 * needs the clocks any more. Before hw_done, so that the next commit
	 * cannot have raised them already.
	 */
	if (active)
		gs101_qos_raise(&req);
	else if (off)
		gs101_qos_idle();
	drm_atomic_helper_commit_planes(drm, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	if (active)
		gs101_qos_lower(&req);
	drm_atomic_helper_cleanup_planes(drm, state);
}

/*
 * Hibernation (step 4): outer tail like Android's commit_tail
 * (exynos_drm_drv.c): if the commit affects an active CRTC (old or
 * new), hibernation is blocked from waiting for the fences until after the
 * inner tail; afterwards unblock_enter re-arms the 50 ms timer.
 * Otherwise like commit_tail in drm_atomic_helper.c; without
 * drm_self_refresh_helper_update_avg_times - the port does not use the
 * self-refresh helpers of the DRM core (Android likewise).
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

	/* after hw_done only the CRTC pointers, not the states */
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
 * Hibernation (step 4): drm_atomic_helper_commit with Android's
 * stall rule (exynos_atomic_commit): if the old state was self refresh,
 * a non-blocking commit waits for the previous one instead of returning
 * -EBUSY - otherwise phoc would get "Device or resource busy" at the first
 * frame after the entry, as long as the entry commit has not got its
 * flip_done yet (plan risk 3). The commit stays non-blocking (work on
 * system_dfl_wq as before). Otherwise line by line like the DRM helper,
 * so that nothing changes with hibernation off.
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
	/* "dirty": CPU renderers (fbdev console) trigger such a commit */
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = gs101_drm_atomic_commit,
};

static const struct drm_mode_config_helper_funcs gs101_mode_config_helpers = {
	.atomic_commit_tail = gs101_drm_commit_tail,
};

/*
 * simple-framebuffer waits for the same regulators as the panel and
 * may otherwise bind only after us - aperture only covers already
 * bound devices. Two display devices force phoc into multi-GPU mode
 * with buffer imports that the DPP cannot handle (32 bit, contiguous):
 * the greeter then crashes (2026-10-13, r15). Therefore remove the device
 * for good. If gs101-drm is blacklisted, this does not run: simpledrm stays
 * as fallback.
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
	gs101_qos_init();

	drm_mode_config_reset(drm);

	/* only now: the panel already holds VCI (spec 4.4) */
	ret = aperture_remove_all_conflicting_devices(gs101_drm_driver.name);
	if (ret)
		goto err_unbind;
	gs101_drm_remove_simplefb(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_unbind;
	/*
	 * Only after successful registration: if binding fails, the
	 * component core frees the devm drm_device - system suspend/shutdown
	 * must then not find a stale pointer (review S.1).
	 */
	dev_set_drvdata(dev, drm);
	/* Hibernation (step 4): only now may the controller commit */
	gs101_hiber_start(gs101_decon_hiber(drm_crtc_from_index(drm, 0)));

	drm_client_setup(drm, NULL);
	drm_info(drm, "gs101-drm angemeldet, simpledrm verdrängt\n");
	return 0;

err_unbind:
	gs101_qos_exit();
	component_unbind_all(dev, drm);
	return ret;
}

static void gs101_drm_unbind(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);

	gs101_hiber_stop(gs101_decon_hiber(drm_crtc_from_index(drm, 0)));
	drm_dev_unregister(drm);
	drm_atomic_helper_shutdown(drm);
	gs101_qos_exit();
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
 * On power-off/reboot put the panel to sleep cleanly. Hibernation
 * (step 4): block and cancel the entry work first; from
 * self refresh drm_atomic_helper_shutdown switches fully off.
 */
static void gs101_drm_shutdown(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	if (!drm)
		return;
	gs101_hiber_suspend(gs101_decon_hiber(drm_crtc_from_index(drm, 0)));
	drm_atomic_helper_shutdown(drm);
	gs101_qos_release();
}

/*
 * S.1: system suspend like "display off" - pipeline and panel off before
 * genpd touches the domains DPU/DISP in the noirq phase (without that: no
 * frame done, DSI failure, Phosh crash after wakeup). DECON/DPP/DSIM
 * have no sleep ops of their own in this phase (DECON and DPP only in
 * suspend_late), the order relative to them does not matter. Caution
 * (review): the device link DSIM→DECON moves DSIM together with panel and
 * backlight in dpm_list behind this master - so they suspend before
 * it. If panel or backlight get their own sleep or shutdown
 * callbacks, those would run before the display off here.
 *
 * Hibernation (step 4): block and cancel the entry work first,
 * unblock after resume. If the display is in self refresh,
 * drm_atomic_helper_suspend switches it fully off from there (duplicated with
 * active = effectively_active). Deviation (plan 2.3): Android enters
 * hibernation on suspend (for AOD); Phosh has no AOD.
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
	if (ret) {
		gs101_hiber_resume(h);
		return ret;
	}
	/* sleep with the clocks of the bootloader; the resume commit asks again */
	gs101_qos_release();
	return 0;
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

	/* Master without DT node (like exynos_drm); collects DPP, DECON, DSIM */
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
/* No module_exit: unloading would release the clocks of the running display (spec 4.5). */
module_init(gs101_drm_init);

MODULE_DESCRIPTION("Google gs101: Anzeige (DECON/DPP/DSIM)");
MODULE_LICENSE("GPL");

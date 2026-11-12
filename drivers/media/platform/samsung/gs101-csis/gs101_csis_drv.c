// SPDX-License-Identifier: GPL-2.0-only
/*
 * CSIS-Empfänger und DC-PHY des Google gs101 (Pixel 6), Kamera K.2.
 *
 * Die Register liegen in der Energiedomäne pd_csis; jeder Zugriff bei
 * abgeschalteter Domäne hängt das Gerät auf. Zugriffe deshalb nur mit
 * gs101_csis_power(c, true) (Runtime-PM) und unter c->lock.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kstrtox.h>
#include <linux/lockdep.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/suspend.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mc.h>

#include "gs101_csis.h"
#include "gs101_csis_hw.h"

unsigned int gs101_csis_link_param = UINT_MAX;
module_param_named(link, gs101_csis_link_param, uint, 0644);
MODULE_PARM_DESC(link, "benutzter CSIS-Link 0..7 (Vorgabe: DT google,csis-link, sonst 0)");

/* Aufrufer hält c->lock. Referenzgezählt: jedes „an" braucht ein „aus". */
/*
 * CMU_CSIS liegt in pd_csis und startet nach jedem Einschalten mit OSCCLK
 * als Bustakt – zu langsam für den Link (K.3: ~39 % jeder Zeile). Erst den
 * APB-Teiler auf /2 (sonst liefe BUSP mit vollen 399 MHz), dann auf
 * CLKCMU_CSIS_BUS umschalten. Nur beim ersten Einschalten (Review K.3 M2).
 */
static int gs101_csis_cmu_setup(struct gs101_csis *c)
{
	u32 v;
	int ret;

	c->cmu_mux_seen = readl(c->cmu + CMU_CSIS_BUS_USER);
	writel(gs101_csis_cmu_busp_div(readl(c->cmu + CMU_CSIS_DIV_BUSP)),
	       c->cmu + CMU_CSIS_DIV_BUSP);
	ret = readl_poll_timeout(c->cmu + CMU_CSIS_DIV_BUSP, v,
				 !(v & CMU_CSIS_DIV_BUSP_BUSY), 1, 1000);
	if (!ret) {
		writel(gs101_csis_cmu_user_mux(c->cmu_mux_seen), c->cmu + CMU_CSIS_BUS_USER);
		ret = readl_poll_timeout(c->cmu + CMU_CSIS_BUS_USER, v,
					 !(v & CMU_CSIS_BUS_USER_BUSY), 1, 1000);
	}
	if (ret)
		dev_err(c->dev, "CMU_CSIS: Teiler/Mux bleibt beschäftigt (0x%08x)\n", v);
	return ret;
}

/*
 * Vor dem Abschalten des Bustakts zurück auf OSCCLK, damit der Block beim
 * Abschalten der Domäne nicht ohne Takt dasteht (Review K.3 I2, wie
 * clk-exynos5433 *_suspend_regs).
 */
static void gs101_csis_cmu_release(struct gs101_csis *c)
{
	u32 v;

	writel(gs101_csis_cmu_user_mux_osc(readl(c->cmu + CMU_CSIS_BUS_USER)),
	       c->cmu + CMU_CSIS_BUS_USER);
	if (readl_poll_timeout(c->cmu + CMU_CSIS_BUS_USER, v,
			       !(v & CMU_CSIS_BUS_USER_BUSY), 1, 1000))
		dev_warn(c->dev, "CMU_CSIS: Mux-Rückstellung beschäftigt (0x%08x)\n", v);
}

/*
 * Takte für die Stufenwahl des CSIS-Bus (K.6c). Fehlen sie im DT, bleibt
 * der Takt fest (assigned-clock-rates).
 */
static int gs101_csis_get_bus_clks(struct gs101_csis *c)
{
	static const struct {
		const char *name;
		unsigned int idx;
	} parents[] = {
		{ "shared3", GS101_CSIS_BUS_SHARED3 },
		{ "shared0_div4", GS101_CSIS_BUS_SHARED0_DIV4 },
		{ "shared1_div4", GS101_CSIS_BUS_SHARED1_DIV4 },
		{ "shared2_div2", GS101_CSIS_BUS_SHARED2_DIV2 },
	};
	unsigned int i;

	/*
	 * Android stellt die CAM-Stufe über die ACPM-Firmware (PM-QoS CAM):
	 * sie setzt Spannung und CLKCMU_CSIS_BUS gemeinsam. Mux und Teiler
	 * allein lassen die Spannung auf der 67-MHz-Stufe – bei stromlosem
	 * DISP reicht sie nicht für 465 MHz (externer Abbruch, 2026-11-12).
	 */
	c->dvfs = devm_clk_get_optional(c->dev, "dvfs");
	if (IS_ERR(c->dvfs))
		return dev_err_probe(c->dev, PTR_ERR(c->dvfs), "Takt dvfs\n");
	c->bus_mux = devm_clk_get_optional(c->dev, "bus_mux");
	if (IS_ERR(c->bus_mux))
		return dev_err_probe(c->dev, PTR_ERR(c->bus_mux), "Takt bus_mux\n");
	if (!c->bus_mux)
		return 0;
	c->bus_div = devm_clk_get(c->dev, "bus_div");
	if (IS_ERR(c->bus_div))
		return dev_err_probe(c->dev, PTR_ERR(c->bus_div), "Takt bus_div\n");
	for (i = 0; i < ARRAY_SIZE(parents); i++) {
		struct clk *p = devm_clk_get(c->dev, parents[i].name);

		if (IS_ERR(p))
			return dev_err_probe(c->dev, PTR_ERR(p), "Takt %s\n", parents[i].name);
		c->bus_parent[parents[i].idx] = p;
	}
	return 0;
}

int gs101_csis_power(struct gs101_csis *c, bool on)
{
	int ret;

	lockdep_assert_held(&c->lock);

	if (!on) {
		if (WARN_ON(!c->pwr_refs))
			return -EINVAL;
		if (!--c->pwr_refs)
			gs101_csis_cmu_release(c);
		clk_disable_unprepare(c->bus_clk);
		pm_runtime_put_sync(c->dev);
		return 0;
	}

	ret = pm_runtime_resume_and_get(c->dev);
	if (ret)
		return ret;
	ret = clk_prepare_enable(c->bus_clk);
	if (ret) {
		pm_runtime_put_sync(c->dev);
		return ret;
	}
	if (!c->pwr_refs) {
		ret = gs101_csis_cmu_setup(c);
		if (ret) {
			clk_disable_unprepare(c->bus_clk);
			pm_runtime_put_sync(c->dev);
			return ret;
		}
	}
	c->pwr_refs++;
	return 0;
}

bool gs101_csis_powered(struct gs101_csis *c)
{
	lockdep_assert_held(&c->lock);
	return c->pwr_refs > 0;
}

static int gs101_csis_status_show(struct seq_file *s, void *data)
{
	struct gs101_csis *c = s->private;
	unsigned int n, pmu = 0;

	mutex_lock(&c->lock);
	seq_printf(s, "Link %u, Domäne %s (Referenzen %u, debugfs %s)\n",
		   c->link_id, c->pwr_refs ? "an" : "aus", c->pwr_refs,
		   c->dbg_power ? "an" : "aus");
	if (!regmap_read(c->pmu, GS101_PMU_PHY_CTRL_MIPI_CSIS, &pmu))
		seq_printf(s, "PMU 0x%04x: 0x%08x\n", GS101_PMU_PHY_CTRL_MIPI_CSIS, pmu);
	if (!gs101_csis_powered(c)) {
		seq_puts(s, "Domäne aus – keine Registerzugriffe\n");
		goto out;
	}
	for (n = 0; n < GS101_CSIS_LINKS; n++)
		seq_printf(s, "link%u VERSION 0x%08x CMN_CTRL 0x%08x PHY_STATUS 0x%08x PHY_CMN_CTRL 0x%08x\n",
			   n, readl(c->link[n] + CSIS_VERSION),
			   readl(c->link[n] + CSIS_CMN_CTRL),
			   readl(c->link[n] + CSIS_PHY_STATUS),
			   readl(c->link[n] + CSIS_PHY_CMN_CTRL));
	seq_printf(s, "SYSREG +0x%03x: 0x%08x +0x%03x: 0x%08x\n",
		   SYSREG_CSIS_PHY_RESET, readl(c->sysreg + SYSREG_CSIS_PHY_RESET),
		   SYSREG_CSIS_PHY_RESET + 4, readl(c->sysreg + SYSREG_CSIS_PHY_RESET + 4));
	for (n = 0; n < 3; n++)
		seq_printf(s, "SYSREG +0x%03x (SC_CON%u): 0x%08x\n", SYSREG_CSIS_SC_CON(n),
			   n, readl(c->sysreg + SYSREG_CSIS_SC_CON(n)));
	seq_printf(s, "CMU_CSIS BUS_USER 0x%08x (beim Einschalten 0x%08x) DIV_BUSP 0x%08x\n",
		   readl(c->cmu + CMU_CSIS_BUS_USER), c->cmu_mux_seen,
		   readl(c->cmu + CMU_CSIS_DIV_BUSP));
out:
	mutex_unlock(&c->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs101_csis_status);

static ssize_t gs101_csis_power_write(struct file *f, const char __user *buf,
				      size_t len, loff_t *ppos)
{
	struct gs101_csis *c = f->private_data;
	bool on;
	int ret;

	ret = kstrtobool_from_user(buf, len, &on);
	if (ret)
		return ret;

	mutex_lock(&c->lock);
	if (on != c->dbg_power) {
		ret = gs101_csis_power(c, on);
		if (!ret)
			c->dbg_power = on;
	}
	mutex_unlock(&c->lock);
	return ret ?: len;
}

static const struct file_operations gs101_csis_power_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = gs101_csis_power_write,
	.llseek = noop_llseek,
};

static ssize_t gs101_csis_stream_write(struct file *f, const char __user *buf,
				       size_t len, loff_t *ppos)
{
	struct gs101_csis *c = f->private_data;
	bool on;
	int ret;

	ret = kstrtobool_from_user(buf, len, &on);
	if (ret)
		return ret;
	ret = gs101_csis_stream(c, on);
	return ret ?: len;
}

static const struct file_operations gs101_csis_stream_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = gs101_csis_stream_write,
	.llseek = noop_llseek,
};

static ssize_t gs101_csis_reset_write(struct file *f, const char __user *buf,
				      size_t len, loff_t *ppos)
{
	gs101_csis_reset_counters(f->private_data);
	return len;
}

static const struct file_operations gs101_csis_reset_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = gs101_csis_reset_write,
	.llseek = noop_llseek,
};

static ssize_t gs101_csis_regw_write(struct file *f, const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	char buf[32];
	u32 off, val;
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (sscanf(buf, "%x %x", &off, &val) != 2)
		return -EINVAL;
	ret = gs101_csis_reg_write(f->private_data, off, val);
	return ret ?: len;
}

static const struct file_operations gs101_csis_regw_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = gs101_csis_regw_write,
	.llseek = noop_llseek,
};

static ssize_t gs101_csis_capture_write(struct file *f, const char __user *buf,
					size_t len, loff_t *ppos)
{
	int ret = gs101_csis_capture(f->private_data);

	return ret ?: len;
}

static const struct file_operations gs101_csis_capture_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = gs101_csis_capture_write,
	.llseek = noop_llseek,
};

static int gs101_csis_dma_counters_show(struct seq_file *s, void *data)
{
	gs101_csis_show_dma_counters(s->private, s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs101_csis_dma_counters);

static int gs101_csis_counters_show(struct seq_file *s, void *data)
{
	gs101_csis_show_counters(s->private, s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs101_csis_counters);

static int gs101_csis_video_show(struct seq_file *s, void *data)
{
	gs101_csis_show_video_counters(s->private, s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs101_csis_video);

static int gs101_csis_bound(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
			    struct v4l2_async_connection *asc)
{
	struct gs101_csis *c = container_of(nf, struct gs101_csis, notifier);
	struct gs101_csis_asc *in = container_of(asc, struct gs101_csis_asc, asc);
	int ret;

	/*
	 * Alle Sensoren an dieselbe Senke, nur der erste aktiviert; libcamera
	 * schaltet beim Wechsel die übrigen Links dieser Senke ab. Erst nach
	 * erfolgreicher Link-Erzeugung merken: bei Fehler ruft v4l2-async kein
	 * unbind, der Zeiger bliebe sonst hängen.
	 */
	ret = v4l2_create_fwnode_links_to_pad(sd, &c->pads[GS101_CSIS_PAD_SINK],
					      c->sensor ? 0 : MEDIA_LNK_FL_ENABLED);
	if (ret)
		return ret;
	gs101_csis_attach_sensor(c, sd, in->link, in->lanes, in->cphy);
	dev_info(c->dev, "Sensor %s gebunden (Link %u, %u %s)\n", sd->name,
		 in->link, in->lanes, in->cphy ? "Trios C-PHY" : "Lanes");
	return 0;
}

static void gs101_csis_unbind(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
			      struct v4l2_async_connection *asc)
{
	struct gs101_csis *c = container_of(nf, struct gs101_csis, notifier);

	gs101_csis_detach_sensor(c, sd);
}

static int gs101_csis_complete(struct v4l2_async_notifier *nf)
{
	struct gs101_csis *c = container_of(nf, struct gs101_csis, notifier);

	return v4l2_device_register_subdev_nodes(&c->v4l2_dev);
}

static const struct v4l2_async_notifier_operations gs101_csis_nf_ops = {
	.bound = gs101_csis_bound,
	.unbind = gs101_csis_unbind,
	.complete = gs101_csis_complete,
};

/*
 * Sensoren über den DT-Graph anbinden: je Endpunkt ein Sensor, die Port-
 * Nummer ist der CSIS-Link (K.6). Ohne Endpunkt kein Sensor.
 */
static int gs101_csis_async(struct gs101_csis *c)
{
	struct fwnode_handle *ep;
	unsigned int n = 0;
	int ret;

	v4l2_async_nf_init(&c->notifier, &c->v4l2_dev);
	fwnode_graph_for_each_endpoint(dev_fwnode(c->dev), ep) {
		struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_UNKNOWN };
		struct fwnode_endpoint fep;
		struct gs101_csis_asc *asc;

		if (fwnode_graph_parse_endpoint(ep, &fep) || fep.port >= GS101_CSIS_LINKS) {
			dev_warn(c->dev, "Endpunkt ohne gültigen Link übersprungen\n");
			continue;
		}
		if (v4l2_fwnode_endpoint_parse(ep, &vep))
			vep.bus.mipi_csi2.num_data_lanes = 0;
		asc = v4l2_async_nf_add_fwnode_remote(&c->notifier, ep,
						      struct gs101_csis_asc);
		if (IS_ERR(asc)) {
			fwnode_handle_put(ep);
			v4l2_async_nf_cleanup(&c->notifier);
			return PTR_ERR(asc);
		}
		asc->link = fep.port;
		asc->lanes = vep.bus.mipi_csi2.num_data_lanes;
		asc->cphy = vep.bus_type == V4L2_MBUS_CSI2_CPHY;
		n++;
	}
	if (!n) {
		dev_info(c->dev, "kein Sensor im DT-Graph\n");
		return 0;
	}
	c->notifier.ops = &gs101_csis_nf_ops;
	ret = v4l2_async_nf_register(&c->notifier);
	if (ret)
		v4l2_async_nf_cleanup(&c->notifier);
	return ret;
}

static int gs101_csis_media_init(struct gs101_csis *c)
{
	int ret;

	c->mdev.dev = c->dev;
	strscpy(c->mdev.model, "gs101-csis", sizeof(c->mdev.model));
	media_device_init(&c->mdev);
	c->v4l2_dev.mdev = &c->mdev;
	ret = v4l2_device_register(c->dev, &c->v4l2_dev);
	if (ret)
		goto err_media;

	ret = gs101_csis_subdev_init(c);
	if (ret)
		goto err_v4l2;
	ret = v4l2_device_register_subdev(&c->v4l2_dev, &c->sd);
	if (ret)
		goto err_entity;
	ret = gs101_csis_video_register(c);
	if (ret)
		goto err_sd;
	ret = gs101_csis_async(c);
	if (ret)
		goto err_video;
	ret = media_device_register(&c->mdev);
	if (ret)
		goto err_nf;
	return 0;

err_nf:
	v4l2_async_nf_unregister(&c->notifier);
	v4l2_async_nf_cleanup(&c->notifier);
err_video:
	gs101_csis_video_unregister(c);
err_sd:
	v4l2_device_unregister_subdev(&c->sd);
err_entity:
	gs101_csis_subdev_cleanup(c);
err_v4l2:
	v4l2_device_unregister(&c->v4l2_dev);
err_media:
	media_device_cleanup(&c->mdev);
	return ret;
}

static void gs101_csis_media_cleanup(struct gs101_csis *c)
{
	media_device_unregister(&c->mdev);
	gs101_csis_video_unregister(c);		/* stoppt einen laufenden Strom */
	v4l2_async_nf_unregister(&c->notifier);
	v4l2_async_nf_cleanup(&c->notifier);
	v4l2_device_unregister_subdev(&c->sd);
	gs101_csis_subdev_cleanup(c);
	v4l2_device_unregister(&c->v4l2_dev);
	media_device_cleanup(&c->mdev);
}

/*
 * Vor dem System-Suspend den Stream beenden: PM_SUSPEND_PREPARE kommt vor
 * dem Einfrieren und vor allen Geräte-Suspends, der Sensor ist dann noch
 * ansprechbar (Muster wie der GPS-PM-Notifier). Kein automatisches
 * Wiederaufnehmen in K.2.
 */
static int gs101_csis_pm_notify(struct notifier_block *nb, unsigned long action,
				void *data)
{
	struct gs101_csis *c = container_of(nb, struct gs101_csis, pm_nb);

	if (action == PM_SUSPEND_PREPARE || action == PM_HIBERNATION_PREPARE)
		gs101_csis_stream(c, false);	/* Videoknoten bleibt an (video_on) */
	else if (action == PM_POST_SUSPEND || action == PM_POST_HIBERNATION)
		gs101_csis_video_resume(c);
	return NOTIFY_DONE;
}

static int gs101_csis_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_csis *c;
	char name[8];
	unsigned int n;
	u32 dt_link = 0;
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	platform_set_drvdata(pdev, c);
	ret = devm_mutex_init(dev, &c->lock);
	if (ret)
		return ret;
	spin_lock_init(&c->cnt_lock);

	for (n = 0; n < GS101_CSIS_LINKS; n++) {
		snprintf(name, sizeof(name), "link%u", n);
		c->link[n] = devm_platform_ioremap_resource_byname(pdev, name);
		if (IS_ERR(c->link[n]))
			return dev_err_probe(dev, PTR_ERR(c->link[n]), "%s\n", name);
		c->irq[n] = platform_get_irq(pdev, n);
		if (c->irq[n] < 0)
			return c->irq[n];
	}
	for (n = 0; n < GS101_CSIS_WDMAS; n++) {
		c->irq_dma[n] = platform_get_irq(pdev, GS101_CSIS_LINKS + n);
		if (c->irq_dma[n] < 0)
			return c->irq_dma[n];
	}
	init_completion(&c->dma_done);
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "DMA-Maske\n");
	c->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(c->phy))
		return dev_err_probe(dev, PTR_ERR(c->phy), "phy\n");
	c->sysreg = devm_platform_ioremap_resource_byname(pdev, "sysreg");
	if (IS_ERR(c->sysreg))
		return dev_err_probe(dev, PTR_ERR(c->sysreg), "sysreg\n");
	c->ebuf = devm_platform_ioremap_resource_byname(pdev, "ebuf");
	if (IS_ERR(c->ebuf))
		return dev_err_probe(dev, PTR_ERR(c->ebuf), "ebuf\n");
	c->dma = devm_platform_ioremap_resource_byname(pdev, "dma");
	if (IS_ERR(c->dma))
		return dev_err_probe(dev, PTR_ERR(c->dma), "dma\n");
	c->cmu = devm_platform_ioremap_resource_byname(pdev, "cmu");
	if (IS_ERR(c->cmu))
		return dev_err_probe(dev, PTR_ERR(c->cmu), "cmu\n");
	c->sysmmu = devm_platform_ioremap_resource_byname(pdev, "sysmmu");
	if (IS_ERR(c->sysmmu))
		return dev_err_probe(dev, PTR_ERR(c->sysmmu), "sysmmu\n");
	c->s2mpu = devm_platform_ioremap_resource_byname(pdev, "s2mpu");
	if (IS_ERR(c->s2mpu))
		return dev_err_probe(dev, PTR_ERR(c->s2mpu), "s2mpu\n");

	c->bus_clk = devm_clk_get(dev, "bus");
	if (IS_ERR(c->bus_clk))
		return dev_err_probe(dev, PTR_ERR(c->bus_clk), "Takt bus\n");
	ret = gs101_csis_get_bus_clks(c);
	if (ret)
		return ret;
	c->pmu = exynos_get_pmu_regmap_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(c->pmu))
		return dev_err_probe(dev, PTR_ERR(c->pmu), "PMU\n");

	of_property_read_u32(dev->of_node, "google,csis-link", &dt_link);
	c->link_id = gs101_csis_link_param < GS101_CSIS_LINKS ?
		     gs101_csis_link_param : dt_link;
	if (c->link_id >= GS101_CSIS_LINKS)
		return dev_err_probe(dev, -EINVAL, "Link %u gibt es nicht\n", c->link_id);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = gs101_csis_media_init(c);
	if (ret)
		return dev_err_probe(dev, ret, "V4L2/Media\n");

	c->pm_nb.notifier_call = gs101_csis_pm_notify;
	ret = register_pm_notifier(&c->pm_nb);
	if (ret) {
		gs101_csis_media_cleanup(c);
		return dev_err_probe(dev, ret, "PM-Notifier\n");
	}

	c->dbg = debugfs_create_dir("gs101-csis", NULL);
	debugfs_create_file("status", 0400, c->dbg, c, &gs101_csis_status_fops);
	debugfs_create_file("power", 0200, c->dbg, c, &gs101_csis_power_fops);
	debugfs_create_file("stream", 0200, c->dbg, c, &gs101_csis_stream_fops);
	debugfs_create_file("counters", 0400, c->dbg, c, &gs101_csis_counters_fops);
	debugfs_create_file("reset_counters", 0200, c->dbg, c, &gs101_csis_reset_fops);
	/* Versuchszugang: "<offset> <wert>" hexadezimal, Link-Register */
	debugfs_create_file("regw", 0200, c->dbg, c, &gs101_csis_regw_fops);
	/* K.3: Einzelbild per DMA */
	debugfs_create_file("capture", 0200, c->dbg, c, &gs101_csis_capture_fops);
	debugfs_create_file("dma_counters", 0400, c->dbg, c, &gs101_csis_dma_counters_fops);
	debugfs_create_file("video", 0400, c->dbg, c, &gs101_csis_video_fops);
	debugfs_create_blob("frame", 0400, c->dbg, &c->blob);
	debugfs_create_blob("pdframe", 0400, c->dbg, &c->pdblob);

	dev_info(dev, "CSIS: 8 Links, benutzt Link %u (IRQ %d), Domäne aus\n",
		 c->link_id, c->irq[c->link_id]);
	return 0;
}

static void gs101_csis_remove(struct platform_device *pdev)
{
	struct gs101_csis *c = platform_get_drvdata(pdev);

	unregister_pm_notifier(&c->pm_nb);
	gs101_csis_stream(c, false);
	debugfs_remove_recursive(c->dbg);
	gs101_csis_media_cleanup(c);
	mutex_lock(&c->lock);
	if (c->dbg_power) {
		gs101_csis_power(c, false);
		c->dbg_power = false;
	}
	mutex_unlock(&c->lock);
}

static const struct of_device_id gs101_csis_of_match[] = {
	{ .compatible = "google,gs101-csis" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_csis_of_match);

static struct platform_driver gs101_csis_driver = {
	.probe = gs101_csis_probe,
	.remove = gs101_csis_remove,
	.driver = {
		.name = "gs101-csis",
		.of_match_table = gs101_csis_of_match,
	},
};
module_platform_driver(gs101_csis_driver);

MODULE_DESCRIPTION("CSIS-Empfänger Google gs101 (lokal, Pixel 6)");
MODULE_LICENSE("GPL");

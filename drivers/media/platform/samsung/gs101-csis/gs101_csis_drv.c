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
#include <linux/io.h>
#include <linux/kstrtox.h>
#include <linux/lockdep.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/soc/samsung/exynos-pmu.h>

#include "gs101_csis.h"

static unsigned int link = UINT_MAX;
module_param(link, uint, 0644);
MODULE_PARM_DESC(link, "benutzter CSIS-Link 0..7 (Vorgabe: DT google,csis-link, sonst 0)");

/* Aufrufer hält c->lock. Referenzgezählt: jedes „an" braucht ein „aus". */
int gs101_csis_power(struct gs101_csis *c, bool on)
{
	int ret;

	lockdep_assert_held(&c->lock);

	if (!on) {
		if (WARN_ON(!c->pwr_refs))
			return -EINVAL;
		c->pwr_refs--;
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

	for (n = 0; n < GS101_CSIS_LINKS; n++) {
		snprintf(name, sizeof(name), "link%u", n);
		c->link[n] = devm_platform_ioremap_resource_byname(pdev, name);
		if (IS_ERR(c->link[n]))
			return dev_err_probe(dev, PTR_ERR(c->link[n]), "%s\n", name);
		c->irq[n] = platform_get_irq(pdev, n);
		if (c->irq[n] < 0)
			return c->irq[n];
	}
	c->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(c->phy))
		return dev_err_probe(dev, PTR_ERR(c->phy), "phy\n");
	c->sysreg = devm_platform_ioremap_resource_byname(pdev, "sysreg");
	if (IS_ERR(c->sysreg))
		return dev_err_probe(dev, PTR_ERR(c->sysreg), "sysreg\n");

	c->bus_clk = devm_clk_get(dev, "bus");
	if (IS_ERR(c->bus_clk))
		return dev_err_probe(dev, PTR_ERR(c->bus_clk), "Takt bus\n");
	c->pmu = exynos_get_pmu_regmap_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(c->pmu))
		return dev_err_probe(dev, PTR_ERR(c->pmu), "PMU\n");

	of_property_read_u32(dev->of_node, "google,csis-link", &dt_link);
	c->link_id = link < GS101_CSIS_LINKS ? link : dt_link;
	if (c->link_id >= GS101_CSIS_LINKS)
		return dev_err_probe(dev, -EINVAL, "Link %u gibt es nicht\n", c->link_id);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	c->dbg = debugfs_create_dir("gs101-csis", NULL);
	debugfs_create_file("status", 0400, c->dbg, c, &gs101_csis_status_fops);
	debugfs_create_file("power", 0200, c->dbg, c, &gs101_csis_power_fops);

	dev_info(dev, "CSIS: 8 Links, benutzt Link %u (IRQ %d), Domäne aus\n",
		 c->link_id, c->irq[c->link_id]);
	return 0;
}

static void gs101_csis_remove(struct platform_device *pdev)
{
	struct gs101_csis *c = platform_get_drvdata(pdev);

	debugfs_remove_recursive(c->dbg);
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

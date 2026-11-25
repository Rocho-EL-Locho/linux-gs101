// SPDX-License-Identifier: GPL-2.0
/*
 * dwc3-exynos.c - Samsung Exynos DWC3 Specific Glue layer
 *
 * Copyright (c) 2012 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Author: Anton Tikhomirov <av.tikhomirov@samsung.com>
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/platform_device.h>
#include <linux/clk.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos-pmu.h>

#define DWC3_EXYNOS_MAX_CLOCKS	4

struct dwc3_exynos_driverdata {
	const char		*clk_names[DWC3_EXYNOS_MAX_CLOCKS];
	int			num_clks;
	int			suspend_clk_idx;
	/* lokal (Pixel 6, S.2.3): Glue mit Runtime-PM wie Androids dwc3-exynos */
	bool			rpm;
};

/*
 * Lokal (Pixel 6, S.2.3): den dwc3-Kern für Runtime-PM freigeben (Android:
 * pm_runtime_allow im Glue). Vorgabe an ab Schritt 6: ohne Datenrolle am
 * Typ-C-Port ruhen Kern und Glue, und die Domäne HSI0 geht aus.
 * Notschalter: dwc3_exynos.gs101_rpm=0 (Kern und Glue ruhen nie).
 */
static bool gs101_rpm = true;
module_param(gs101_rpm, bool, 0444);

struct dwc3_exynos {
	struct device		*dev;

	const char		**clk_names;
	struct clk		*clks[DWC3_EXYNOS_MAX_CLOCKS];
	int			num_clks;
	int			suspend_clk_idx;
	bool			rpm;
	int			idle_ip;	/* nur mit Runtime-PM (gs101): wie Android, sonst -1 */

	struct regulator	*vdd33;
	struct regulator	*vdd10;
};

static int dwc3_exynos_probe(struct platform_device *pdev)
{
	struct dwc3_exynos	*exynos;
	struct device		*dev = &pdev->dev;
	struct device_node	*node = dev->of_node;
	const struct dwc3_exynos_driverdata *driver_data;
	int			i, ret;

	exynos = devm_kzalloc(dev, sizeof(*exynos), GFP_KERNEL);
	if (!exynos)
		return -ENOMEM;

	driver_data = of_device_get_match_data(dev);
	exynos->dev = dev;
	exynos->num_clks = driver_data->num_clks;
	exynos->clk_names = (const char **)driver_data->clk_names;
	exynos->suspend_clk_idx = driver_data->suspend_clk_idx;
	exynos->rpm = driver_data->rpm;
	exynos->idle_ip = -1;
	/*
	 * Mit Runtime-PM keine zweite Freigabe von susp_clk: sonst bliebe
	 * immer ein HSI0-Takt vorbereitet und CMU_HSI0 ruhte nie.
	 */
	if (exynos->rpm)
		exynos->suspend_clk_idx = -1;

	platform_set_drvdata(pdev, exynos);

	for (i = 0; i < exynos->num_clks; i++) {
		exynos->clks[i] = devm_clk_get(dev, exynos->clk_names[i]);
		if (IS_ERR(exynos->clks[i])) {
			dev_err(dev, "failed to get clock: %s\n",
				exynos->clk_names[i]);
			return PTR_ERR(exynos->clks[i]);
		}
	}

	/* Android dwc3_exynos_probe: idle-ip anmelden, beschäftigt */
	if (exynos->rpm)
		exynos->idle_ip = exynos_get_idle_ip_index(dev_name(dev));

	for (i = 0; i < exynos->num_clks; i++) {
		ret = clk_prepare_enable(exynos->clks[i]);
		if (ret) {
			while (i-- > 0)
				clk_disable_unprepare(exynos->clks[i]);
			exynos_update_ip_idle_status(exynos->idle_ip, EXYNOS_IDLE_IP_RUHEND);
			return ret;
		}
	}

	if (exynos->suspend_clk_idx >= 0)
		clk_prepare_enable(exynos->clks[exynos->suspend_clk_idx]);

	exynos->vdd33 = devm_regulator_get(dev, "vdd33");
	if (IS_ERR(exynos->vdd33)) {
		ret = PTR_ERR(exynos->vdd33);
		goto vdd33_err;
	}
	ret = regulator_enable(exynos->vdd33);
	if (ret) {
		dev_err(dev, "Failed to enable VDD33 supply\n");
		goto vdd33_err;
	}

	exynos->vdd10 = devm_regulator_get(dev, "vdd10");
	if (IS_ERR(exynos->vdd10)) {
		ret = PTR_ERR(exynos->vdd10);
		goto vdd10_err;
	}
	ret = regulator_enable(exynos->vdd10);
	if (ret) {
		dev_err(dev, "Failed to enable VDD10 supply\n");
		goto vdd10_err;
	}

	/*
	 * Kind aktiv => Eltern aktiv: vor dem Anlegen des Kerns einschalten.
	 * Der Glue bleibt gesperrt wach (forbid), bis feststeht, dass der Kern
	 * gebunden ist: bindet der Kern erst später (verzögertes Probe, so
	 * nach einem Kaltstart mit r239), ruhte der Glue sonst sofort, nähme
	 * dem Controller die Takte und der Kern käme nie in Betrieb (Gerät
	 * meldet sich am Rechner an, antwortet aber nicht).
	 */
	if (exynos->rpm) {
		pm_runtime_set_active(dev);
		pm_runtime_enable(dev);
		pm_runtime_forbid(dev);
	}

	if (node) {
		ret = of_platform_populate(node, NULL, NULL, dev);
		if (ret) {
			dev_err(dev, "failed to add dwc3 core\n");
			goto populate_err;
		}
	} else {
		dev_err(dev, "no device node, failed to add dwc3 core\n");
		ret = -ENODEV;
		goto populate_err;
	}

	if (exynos->rpm) {
		struct device_node *kn = of_get_compatible_child(node, "snps,dwc3");
		struct platform_device *kern = kn ? of_find_device_by_node(kn) : NULL;
		bool gebunden = kern && kern->dev.driver;

		dev_info(dev, "dwc3-Kern beim Anlegen %s, Runtime-PM %s\n",
			 gebunden ? "gebunden" : "noch nicht gebunden",
			 gs101_rpm && gebunden ? "freigegeben" : "gesperrt");
		/* nur ein schon gebundener Kern: sein Probe sperrt sonst wieder */
		if (gs101_rpm && gebunden) {
			pm_runtime_allow(&kern->dev);
			pm_runtime_allow(dev);
		}
		if (kern)
			put_device(&kern->dev);
		of_node_put(kn);
	}

	return 0;

populate_err:
	if (exynos->rpm) {
		pm_runtime_disable(dev);
		pm_runtime_set_suspended(dev);
	}
	regulator_disable(exynos->vdd10);
vdd10_err:
	regulator_disable(exynos->vdd33);
vdd33_err:
	for (i = exynos->num_clks - 1; i >= 0; i--)
		clk_disable_unprepare(exynos->clks[i]);

	if (exynos->suspend_clk_idx >= 0)
		clk_disable_unprepare(exynos->clks[exynos->suspend_clk_idx]);
	exynos_update_ip_idle_status(exynos->idle_ip, EXYNOS_IDLE_IP_RUHEND);

	return ret;
}

static void dwc3_exynos_remove(struct platform_device *pdev)
{
	struct dwc3_exynos	*exynos = platform_get_drvdata(pdev);
	int i;

	/* Takte müssen an sein, bevor sie unten abgeschaltet werden */
	if (exynos->rpm)
		pm_runtime_get_sync(&pdev->dev);

	of_platform_depopulate(&pdev->dev);

	if (exynos->rpm) {
		pm_runtime_disable(&pdev->dev);
		pm_runtime_put_noidle(&pdev->dev);
		pm_runtime_set_suspended(&pdev->dev);
	}

	for (i = exynos->num_clks - 1; i >= 0; i--)
		clk_disable_unprepare(exynos->clks[i]);

	if (exynos->suspend_clk_idx >= 0)
		clk_disable_unprepare(exynos->clks[exynos->suspend_clk_idx]);

	regulator_disable(exynos->vdd33);
	regulator_disable(exynos->vdd10);
	exynos_update_ip_idle_status(exynos->idle_ip, EXYNOS_IDLE_IP_RUHEND);
}

static const struct dwc3_exynos_driverdata exynos2200_drvdata = {
	.clk_names = { "link_aclk" },
	.num_clks = 1,
	.suspend_clk_idx = -1,
};

static const struct dwc3_exynos_driverdata exynos5250_drvdata = {
	.clk_names = { "usbdrd30" },
	.num_clks = 1,
	.suspend_clk_idx = -1,
};

static const struct dwc3_exynos_driverdata exynos5433_drvdata = {
	.clk_names = { "aclk", "susp_clk", "pipe_pclk", "phyclk" },
	.num_clks = 4,
	.suspend_clk_idx = 1,
};

static const struct dwc3_exynos_driverdata exynos7_drvdata = {
	.clk_names = { "usbdrd30", "usbdrd30_susp_clk", "usbdrd30_axius_clk" },
	.num_clks = 3,
	.suspend_clk_idx = 1,
};

static const struct dwc3_exynos_driverdata exynos7870_drvdata = {
	.clk_names = { "bus_early", "ref", "ctrl" },
	.num_clks = 3,
	.suspend_clk_idx = -1,
};

static const struct dwc3_exynos_driverdata exynos850_drvdata = {
	.clk_names = { "bus_early", "ref" },
	.num_clks = 2,
	.suspend_clk_idx = -1,
};

static const struct dwc3_exynos_driverdata gs101_drvdata = {
	.clk_names = { "bus_early", "susp_clk", "link_aclk", "link_pclk" },
	.num_clks = 4,
	.suspend_clk_idx = 1,
	.rpm = true,
};

static const struct dwc3_exynos_driverdata exynosautov920_drvdata = {
	.clk_names = { "ref", "susp_clk"},
	.num_clks = 2,
	.suspend_clk_idx = 1,
};

static const struct of_device_id exynos_dwc3_match[] = {
	{
		.compatible = "samsung,exynos2200-dwusb3",
		.data = &exynos2200_drvdata,
	}, {
		.compatible = "samsung,exynos5250-dwusb3",
		.data = &exynos5250_drvdata,
	}, {
		.compatible = "samsung,exynos5433-dwusb3",
		.data = &exynos5433_drvdata,
	}, {
		.compatible = "samsung,exynos7-dwusb3",
		.data = &exynos7_drvdata,
	}, {
		.compatible = "samsung,exynos7870-dwusb3",
		.data = &exynos7870_drvdata,
	}, {
		.compatible = "samsung,exynos850-dwusb3",
		.data = &exynos850_drvdata,
	}, {
		.compatible = "samsung,exynosautov920-dwusb3",
		.data = &exynosautov920_drvdata,
	}, {
		.compatible = "google,gs101-dwusb3",
		.data = &gs101_drvdata,
	}, {
	}
};
MODULE_DEVICE_TABLE(of, exynos_dwc3_match);

/*
 * Lokal (Pixel 6, S.2.3): Runtime-PM nach Androids Muster
 * (dwc3_exynos_runtime_suspend/_resume): nur die Takte. Ruht auch der Glue,
 * ruht CMU_HSI0, und die Energiedomäne HSI0 darf aus.
 */
static int dwc3_exynos_runtime_suspend(struct device *dev)
{
	struct dwc3_exynos *exynos = dev_get_drvdata(dev);
	int i;

	for (i = exynos->num_clks - 1; i >= 0; i--)
		clk_disable_unprepare(exynos->clks[i]);
	/* Android: „inform what USB state is idle to IDLE_IP“ */
	exynos_update_ip_idle_status(exynos->idle_ip, EXYNOS_IDLE_IP_RUHEND);

	return 0;
}

static int dwc3_exynos_runtime_resume(struct device *dev)
{
	struct dwc3_exynos *exynos = dev_get_drvdata(dev);
	int i, ret;

	/* Android: „inform what USB state is not idle to IDLE_IP“ */
	exynos_update_ip_idle_status(exynos->idle_ip, EXYNOS_IDLE_IP_BESCHAEFTIGT);
	for (i = 0; i < exynos->num_clks; i++) {
		ret = clk_prepare_enable(exynos->clks[i]);
		if (ret) {
			while (i-- > 0)
				clk_disable_unprepare(exynos->clks[i]);
			exynos_update_ip_idle_status(exynos->idle_ip, EXYNOS_IDLE_IP_RUHEND);
			return ret;
		}
	}

	return 0;
}

static int dwc3_exynos_suspend(struct device *dev)
{
	struct dwc3_exynos *exynos = dev_get_drvdata(dev);
	int i;

	/* schon zur Laufzeit ruhend: Takte sind aus (Android ebenso) */
	if (exynos->rpm && pm_runtime_status_suspended(dev))
		return 0;

	for (i = exynos->num_clks - 1; i >= 0; i--)
		clk_disable_unprepare(exynos->clks[i]);

	regulator_disable(exynos->vdd33);
	regulator_disable(exynos->vdd10);

	return 0;
}

static int dwc3_exynos_resume(struct device *dev)
{
	struct dwc3_exynos *exynos = dev_get_drvdata(dev);
	int i, ret;

	if (exynos->rpm && pm_runtime_status_suspended(dev))
		return 0;

	ret = regulator_enable(exynos->vdd33);
	if (ret) {
		dev_err(dev, "Failed to enable VDD33 supply\n");
		return ret;
	}
	ret = regulator_enable(exynos->vdd10);
	if (ret) {
		dev_err(dev, "Failed to enable VDD10 supply\n");
		return ret;
	}

	for (i = 0; i < exynos->num_clks; i++) {
		ret = clk_prepare_enable(exynos->clks[i]);
		if (ret) {
			while (i-- > 0)
				clk_disable_unprepare(exynos->clks[i]);
			return ret;
		}
	}

	return 0;
}

static const struct dev_pm_ops dwc3_exynos_dev_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(dwc3_exynos_suspend, dwc3_exynos_resume)
	RUNTIME_PM_OPS(dwc3_exynos_runtime_suspend,
		       dwc3_exynos_runtime_resume, NULL)
};

static struct platform_driver dwc3_exynos_driver = {
	.probe		= dwc3_exynos_probe,
	.remove		= dwc3_exynos_remove,
	.driver		= {
		.name	= "exynos-dwc3",
		.of_match_table = exynos_dwc3_match,
		.pm	= pm_ptr(&dwc3_exynos_dev_pm_ops),
	},
};

module_platform_driver(dwc3_exynos_driver);

MODULE_AUTHOR("Anton Tikhomirov <av.tikhomirov@samsung.com>");
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("DesignWare USB3 Exynos Glue Layer");

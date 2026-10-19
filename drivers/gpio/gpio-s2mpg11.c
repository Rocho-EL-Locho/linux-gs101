// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO-Treiber fuer den Samsung S2MPG11 Sub-PMIC (Google Tensor gs101),
 * minimal ueber gpio-regmap. Wird u. a. fuer die CS-/Enable-Leitung des
 * Kamera-PMIC SLG51000 gebraucht (Kamera K.1b). Lokal (postmarketOS/pixel6),
 * NICHT upstream.
 *
 * Register (S2MPG11 PMIC-Block, je ein Bit pro GPIO, Bit = GPIO-Nummer):
 *   GPIO_CTRL1  input data
 *   GPIO_CTRL2  output data
 *   GPIO_CTRL3  output enable (1 = Ausgang)
 * S2MPG11 hat GPIO0..5 (6 Stueck).
 */
#include <linux/gpio/regmap.h>
#include <linux/mfd/samsung/core.h>
#include <linux/mfd/samsung/s2mpg11.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define S2MPG11_GPIO_NGPIO	6

static int s2mpg11_gpio_probe(struct platform_device *pdev)
{
	struct sec_pmic_dev *iodev = dev_get_drvdata(pdev->dev.parent);
	struct gpio_regmap_config config = { };

	if (!iodev || !iodev->regmap_pmic)
		return -ENODEV;

	config.parent = &pdev->dev;
	config.regmap = iodev->regmap_pmic;
	config.ngpio = S2MPG11_GPIO_NGPIO;
	config.ngpio_per_reg = 8;
	config.reg_dat_base = S2MPG11_PMIC_GPIO_CTRL1;		/* input data */
	config.reg_set_base = S2MPG11_PMIC_GPIO_CTRL2;		/* output data */
	config.reg_dir_out_base = S2MPG11_PMIC_GPIO_CTRL3;	/* 1 = output */

	return PTR_ERR_OR_ZERO(devm_gpio_regmap_register(&pdev->dev, &config));
}

static const struct of_device_id s2mpg11_gpio_of_match[] = {
	{ .compatible = "samsung,s2mpg11-gpio" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpg11_gpio_of_match);

static struct platform_driver s2mpg11_gpio_driver = {
	.driver = {
		.name = "s2mpg11-gpio",
		.of_match_table = s2mpg11_gpio_of_match,
	},
	.probe = s2mpg11_gpio_probe,
};
module_platform_driver(s2mpg11_gpio_driver);

MODULE_DESCRIPTION("Samsung S2MPG11 PMIC GPIO driver (minimal, gpio-regmap)");
MODULE_LICENSE("GPL");

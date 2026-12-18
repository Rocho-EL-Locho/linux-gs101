// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO driver for the Samsung S2MPG11 sub-PMIC (Google Tensor gs101),
 * minimal via gpio-regmap. Needed among others for the CS/enable line of
 * the camera PMIC SLG51000 (camera K.1b). Local (postmarketOS/pixel6),
 * NOT upstream.
 *
 * Registers (S2MPG11 PMIC block, one bit per GPIO, bit = GPIO number):
 *   GPIO_CTRL1  input data
 *   GPIO_CTRL2  output data
 *   GPIO_CTRL3  output enable (1 = output)
 * S2MPG11 has GPIO0..5 (6 of them), S2MPG10 likewise with the same layout
 * (there: GPIO3/4 = voltage selection and mode of the external USB converter).
 */
#include <linux/gpio/regmap.h>
#include <linux/mfd/samsung/core.h>
#include <linux/mfd/samsung/s2mpg10.h>
#include <linux/mfd/samsung/s2mpg11.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define S2MPG11_GPIO_NGPIO	6

static int s2mpg11_gpio_probe(struct platform_device *pdev)
{
	struct sec_pmic_dev *iodev = dev_get_drvdata(pdev->dev.parent);
	const unsigned int basis = (uintptr_t)device_get_match_data(&pdev->dev);
	struct gpio_regmap_config config = { };

	if (!iodev || !iodev->regmap_pmic)
		return -ENODEV;

	config.parent = &pdev->dev;
	config.regmap = iodev->regmap_pmic;
	config.ngpio = S2MPG11_GPIO_NGPIO;
	config.ngpio_per_reg = 8;
	config.reg_dat_base = basis;		/* input data */
	config.reg_set_base = basis + 1;		/* output data */
	config.reg_dir_out_base = basis + 2;	/* 1 = output */

	return PTR_ERR_OR_ZERO(devm_gpio_regmap_register(&pdev->dev, &config));
}

static const struct of_device_id s2mpg11_gpio_of_match[] = {
	{ .compatible = "samsung,s2mpg10-gpio", .data = (void *)S2MPG10_PMIC_GPIO_CTRL1 },
	{ .compatible = "samsung,s2mpg11-gpio", .data = (void *)S2MPG11_PMIC_GPIO_CTRL1 },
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

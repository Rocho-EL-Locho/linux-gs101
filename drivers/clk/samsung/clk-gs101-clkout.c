// SPDX-License-Identifier: GPL-2.0-only
/*
 * CLKOUT0 pad of Google gs101
 *
 * The PMU can put its 24.576 MHz oscillator clock (TCXO) on this pad. The
 * Pixel 6 feeds the NFC controller with it. Register and values as in the
 * clkout tables of Google's cal-if (clkout_gs101.c): mux 0 is TCXO.
 *
 * Unlike the CLKOUT of older Exynos SoCs (clk-exynos-clkout.c) the gate is not
 * inverted, and writes have to go through the firmware, thus the regmap of the
 * PMU.
 */

#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>

#define CLKOUT_ENABLE	BIT(0)
#define CLKOUT_SEL	GENMASK(13, 8)
#define CLKOUT_SEL_TCXO	0

struct gs101_clkout {
	struct clk_hw hw;
	struct regmap *pmu;
};

static inline struct gs101_clkout *to_gs101_clkout(struct clk_hw *hw)
{
	return container_of(hw, struct gs101_clkout, hw);
}

static int gs101_clkout_enable(struct clk_hw *hw)
{
	struct gs101_clkout *clkout = to_gs101_clkout(hw);
	int ret;

	/* the mux first, the PMU regmap sets one bit after the other */
	ret = regmap_update_bits(clkout->pmu, GS101_PAD_CTRL_CLKOUT0,
				 CLKOUT_SEL, CLKOUT_SEL_TCXO);
	if (ret)
		return ret;

	return regmap_set_bits(clkout->pmu, GS101_PAD_CTRL_CLKOUT0,
			       CLKOUT_ENABLE);
}

static void gs101_clkout_disable(struct clk_hw *hw)
{
	struct gs101_clkout *clkout = to_gs101_clkout(hw);

	regmap_clear_bits(clkout->pmu, GS101_PAD_CTRL_CLKOUT0, CLKOUT_ENABLE);
}

static int gs101_clkout_is_enabled(struct clk_hw *hw)
{
	struct gs101_clkout *clkout = to_gs101_clkout(hw);

	return regmap_test_bits(clkout->pmu, GS101_PAD_CTRL_CLKOUT0,
				CLKOUT_ENABLE) > 0;
}

static const struct clk_ops gs101_clkout_ops = {
	.enable = gs101_clkout_enable,
	.disable = gs101_clkout_disable,
	.is_enabled = gs101_clkout_is_enabled,
};

static int gs101_clkout_probe(struct platform_device *pdev)
{
	static const struct clk_parent_data parent = { .index = 0 };
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.name = "clkout0",
		.ops = &gs101_clkout_ops,
		.parent_data = &parent,
		.num_parents = 1,
	};
	struct gs101_clkout *clkout;
	int ret;

	if (!dev->parent)
		return -ENODEV;

	clkout = devm_kzalloc(dev, sizeof(*clkout), GFP_KERNEL);
	if (!clkout)
		return -ENOMEM;

	clkout->pmu = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(clkout->pmu))
		return dev_err_probe(dev, PTR_ERR(clkout->pmu),
				     "failed to get the PMU regmap\n");

	clkout->hw.init = &init;
	ret = devm_clk_hw_register(dev, &clkout->hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register clock\n");

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get,
					   &clkout->hw);
}

static const struct of_device_id gs101_clkout_of_match[] = {
	{ .compatible = "google,gs101-clkout" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_clkout_of_match);

static struct platform_driver gs101_clkout_driver = {
	.driver = {
		.name = "gs101-clkout",
		.of_match_table = gs101_clkout_of_match,
	},
	.probe = gs101_clkout_probe,
};
module_platform_driver(gs101_clkout_driver);

MODULE_DESCRIPTION("Google gs101 CLKOUT0 pad driver");
MODULE_LICENSE("GPL");

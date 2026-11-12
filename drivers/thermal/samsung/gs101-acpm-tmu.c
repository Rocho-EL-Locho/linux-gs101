// SPDX-License-Identifier: GPL-2.0
/*
 * Google Tensor gs101: SoC-Temperaturen über die ACPM-Firmware (TMU-Kanal).
 * Lokal für das Pixel 6. Nur Lesen; die Firmware misst von sich aus, die
 * Zonen fragt Linux per Polling ab (kein Interrupt, keine Schwellen in der
 * Firmware). Zonen wie bei Android: 0 BIG, 1 MID, 2 LITTLE, 3 G3D, 4 ISP,
 * 5 TPU.
 */
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#define GS101_TMU_KANAL		9	/* Androids acpm_tmu: acpm-ipc-channel */
#define GS101_TMU_ZONEN		6

struct gs101_tmu_sensor {
	struct acpm_handle *handle;
	u8 id;
	bool angemeldet;
};

struct gs101_tmu {
	struct acpm_handle *handle;
	struct gs101_tmu_sensor sensor[GS101_TMU_ZONEN];
};

static int gs101_tmu_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct gs101_tmu_sensor *s = thermal_zone_device_priv(tz);
	int ret, grad;

	ret = s->handle->ops->tmu.read_temp(s->handle, GS101_TMU_KANAL, s->id,
					    &grad);
	if (ret)
		return ret;
	*temp = grad * 1000;
	return 0;
}

static const struct thermal_zone_device_ops gs101_tmu_ops = {
	.get_temp = gs101_tmu_get_temp,
};

static int gs101_tmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_tmu_sensor *sensoren;
	struct acpm_handle *handle;
	struct gs101_tmu *tmu;
	unsigned int i, n = 0;

	handle = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(handle))
		return dev_err_probe(dev, PTR_ERR(handle), "kein ACPM-Handle\n");

	tmu = devm_kzalloc(dev, sizeof(*tmu), GFP_KERNEL);
	if (!tmu)
		return -ENOMEM;
	tmu->handle = handle;
	sensoren = tmu->sensor;
	platform_set_drvdata(pdev, tmu);

	for (i = 0; i < GS101_TMU_ZONEN; i++) {
		struct thermal_zone_device *tz;

		sensoren[i].handle = handle;
		sensoren[i].id = i;
		/* wie Android beim Start: Messung der Zone einschalten */
		handle->ops->tmu.tz_control(handle, GS101_TMU_KANAL, i, true);
		tz = devm_thermal_of_zone_register(dev, i, &sensoren[i],
						   &gs101_tmu_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;	/* Zone nicht im Gerätebaum */
			return dev_err_probe(dev, PTR_ERR(tz),
					     "Zone %u nicht angemeldet\n", i);
		}
		sensoren[i].angemeldet = true;
		n++;
	}
	dev_info(dev, "%u Zonen über ACPM\n", n);
	return 0;
}

/*
 * Wie Androids gs_tmu: vor dem Schlaf die Zonen aus und die Firmware in den
 * Schlafzustand, danach zurück. Nach SYS_SLEEP liefert die Firmware sonst
 * für alle Zonen 10 °C, bis tz_control die Messung wieder einschaltet
 * (gemessen, r201).
 */
static int gs101_tmu_suspend(struct device *dev)
{
	struct gs101_tmu *tmu = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < GS101_TMU_ZONEN; i++)
		tmu->handle->ops->tmu.tz_control(tmu->handle, GS101_TMU_KANAL,
						 i, false);
	return tmu->handle->ops->tmu.suspend(tmu->handle, GS101_TMU_KANAL);
}

static int gs101_tmu_resume(struct device *dev)
{
	struct gs101_tmu *tmu = dev_get_drvdata(dev);
	unsigned int i;
	int ret;

	ret = tmu->handle->ops->tmu.resume(tmu->handle, GS101_TMU_KANAL);
	if (ret)
		dev_warn(dev, "ACPM_TMU_RESUME: %d\n", ret);
	for (i = 0; i < GS101_TMU_ZONEN; i++)
		tmu->handle->ops->tmu.tz_control(tmu->handle, GS101_TMU_KANAL,
						 i, true);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gs101_tmu_pm, gs101_tmu_suspend,
				gs101_tmu_resume);

static const struct of_device_id gs101_tmu_of_match[] = {
	{ .compatible = "google,gs101-acpm-tmu" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_tmu_of_match);

static struct platform_driver gs101_tmu_driver = {
	.probe = gs101_tmu_probe,
	.driver = {
		.name = "gs101-acpm-tmu",
		.pm = pm_sleep_ptr(&gs101_tmu_pm),
		.of_match_table = gs101_tmu_of_match,
	},
};
module_platform_driver(gs101_tmu_driver);

MODULE_DESCRIPTION("Google gs101: SoC-Temperaturen über ACPM");
MODULE_LICENSE("GPL");

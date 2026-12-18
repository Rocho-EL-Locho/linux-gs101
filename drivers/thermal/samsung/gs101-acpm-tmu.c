// SPDX-License-Identifier: GPL-2.0
/*
 * Google Tensor gs101: SoC temperatures via the ACPM firmware (TMU channel).
 * Local for the Pixel 6. The firmware measures on its own. Like Android's
 * gs_tmu it gets the thresholds per zone (= trips of the zone) and reports
 * when they are exceeded via the TMU interrupt (TMU_TOP: BIG/MID/LITTLE,
 * TMU_SUB: G3D/ISP/TPU); Linux then evaluates the zone immediately instead of
 * waiting for the next poll. Zones as on Android: 0 BIG, 1 MID,
 * 2 LITTLE, 3 G3D, 4 ISP, 5 TPU.
 */
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "../thermal_core.h"

#define GS101_TMU_KANAL		9	/* Androids acpm_tmu: acpm-ipc-channel */
#define GS101_TMU_ZONEN		6
#define GS101_TMU_JE_IRQ		3	/* Zonen 0–2 an TMU_TOP, 3–5 an TMU_SUB */
#define GS101_TMU_SCHWELLEN	8

struct gs101_tmu_sensor {
	struct acpm_handle *handle;
	struct thermal_zone_device *tz;
	u8 id;
	u8 schwelle[GS101_TMU_SCHWELLEN];
	u8 hysterese[GS101_TMU_SCHWELLEN];
	u8 inten;
	u8 n;
};

struct gs101_tmu {
	struct acpm_handle *handle;
	struct gs101_tmu_sensor sensor[GS101_TMU_ZONEN];
	bool irq;
};

struct gs101_tmu_irq {
	struct gs101_tmu *tmu;
	unsigned int erste;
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

static int gs101_tmu_trip(struct thermal_trip *trip, void *arg)
{
	struct gs101_tmu_sensor *s = arg;

	if (s->n >= GS101_TMU_SCHWELLEN)
		return 0;
	s->schwelle[s->n] = trip->temperature / 1000;
	s->hysterese[s->n] = trip->hysteresis / 1000;
	s->inten |= BIT(s->n);
	s->n++;
	return 0;
}

/*
 * Thresholds, hysteresis and interrupt enable of the zone to the firmware, then
 * switch the zone on. Order as in Android's gs_tmu (initialize before
 * control): the firmware only remembers the values and writes them into the
 * TMU registers when the zone is switched on (ACPM firmware FUN_00015e88).
 */
static void gs101_tmu_ein(struct gs101_tmu *tmu, struct gs101_tmu_sensor *s)
{
	const struct acpm_tmu_ops *ops = &tmu->handle->ops->tmu;

	/* complete tables only: the position has a meaning in the firmware */
	if (!tmu->irq || !s->tz || s->n != GS101_TMU_SCHWELLEN) {
		ops->tz_control(tmu->handle, GS101_TMU_KANAL, s->id, true);
		return;
	}
	ops->set_threshold(tmu->handle, GS101_TMU_KANAL, s->id, s->schwelle,
			   GS101_TMU_SCHWELLEN);
	ops->set_hysteresis(tmu->handle, GS101_TMU_KANAL, s->id, s->hysterese,
			    GS101_TMU_SCHWELLEN);
	ops->set_interrupt_enable(tmu->handle, GS101_TMU_KANAL, s->id,
				  s->inten);
	ops->tz_control(tmu->handle, GS101_TMU_KANAL, s->id, true);
}

/*
 * Android's PI controller (gs_tmu, use-pi-thermal) corresponds to the governor
 * power_allocator. Zones with google,k-po != 0 get it together with Android's
 * coefficients; the control target is the last "passive" threshold, control
 * starts at the first one. Android's i_max has no counterpart.
 */
static void gs101_tmu_regler(struct device *dev, struct thermal_zone_device *tz,
			     unsigned int i)
{
	static char pa[] = "power_allocator";
	struct device_node *np = dev->of_node;
	u32 k_po = 0, k_pu = 0, k_i = 0, cutoff = 0;
	int ret;

	of_property_read_u32_index(np, "google,k-po", i, &k_po);
	of_property_read_u32_index(np, "google,k-pu", i, &k_pu);
	of_property_read_u32_index(np, "google,k-i", i, &k_i);
	of_property_read_u32_index(np, "google,integral-cutoff", i, &cutoff);
	if (!k_po || !k_pu || !tz->tzp)
		return;
	ret = thermal_zone_device_set_policy(tz, pa);
	if (ret) {
		dev_warn(dev, "Zone %u: power_allocator nicht gesetzt (%d)\n",
			 i, ret);
		return;
	}
	/*
	 * Only after the governor change: when binding, power_allocator estimates
	 * the coefficients itself and overwrites them. Android computes in mW/°C
	 * and °C, power_allocator in fixed point (x1024) per m°C and in m°C.
	 */
	tz->tzp->k_po = k_po * 1024 / 1000;
	tz->tzp->k_pu = k_pu * 1024 / 1000;
	tz->tzp->k_i = k_i * 1024 / 1000;
	tz->tzp->integral_cutoff = cutoff * 1000;
}

static irqreturn_t gs101_tmu_irq(int irq, void *arg)
{
	struct gs101_tmu_irq *ti = arg;
	struct gs101_tmu *tmu = ti->tmu;
	unsigned int i;

	for (i = ti->erste; i < ti->erste + GS101_TMU_JE_IRQ; i++) {
		struct gs101_tmu_sensor *s = &tmu->sensor[i];

		if (!s->tz)
			continue;
		thermal_zone_device_update(s->tz, THERMAL_EVENT_UNSPECIFIED);
		tmu->handle->ops->tmu.clear_tz_irq(tmu->handle,
						   GS101_TMU_KANAL, s->id);
	}
	return IRQ_HANDLED;
}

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

	/*
	 * Like Android's gs_tmu before everything else: TMU_IPC_INIT. The reply
	 * carries the capabilities of the firmware (bit 0 interrupt via ACPM,
	 * bit 1 divider), not an error code - hence only print it.
	 */
	dev_info(dev, "ACPM_TMU_INIT: %d\n",
		 handle->ops->tmu.init(handle, GS101_TMU_KANAL));

	for (i = 0; i < GS101_TMU_ZONEN; i++) {
		struct thermal_zone_device *tz;

		sensoren[i].handle = handle;
		sensoren[i].id = i;
		/* as on Android at start: switch on the measurement of the zone */
		handle->ops->tmu.tz_control(handle, GS101_TMU_KANAL, i, true);
		tz = devm_thermal_of_zone_register(dev, i, &sensoren[i],
						   &gs101_tmu_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;	/* zone not in the device tree */
			return dev_err_probe(dev, PTR_ERR(tz),
					     "Zone %u nicht angemeldet\n", i);
		}
		sensoren[i].tz = tz;
		thermal_zone_for_each_trip(tz, gs101_tmu_trip, &sensoren[i]);
		gs101_tmu_regler(dev, tz, i);
		n++;
	}

	/* without interrupts in the device tree it stays with plain polling */
	for (i = 0; i < GS101_TMU_ZONEN / GS101_TMU_JE_IRQ; i++) {
		struct gs101_tmu_irq *ti;
		int irq = platform_get_irq_optional(pdev, i);
		int ret;

		if (irq < 0)
			break;
		ti = devm_kzalloc(dev, sizeof(*ti), GFP_KERNEL);
		if (!ti)
			return -ENOMEM;
		ti->tmu = tmu;
		ti->erste = i * GS101_TMU_JE_IRQ;
		ret = devm_request_threaded_irq(dev, irq, NULL, gs101_tmu_irq,
						IRQF_ONESHOT, dev_name(dev), ti);
		if (ret)
			return dev_err_probe(dev, ret, "IRQ %u\n", i);
		tmu->irq = true;
	}
	if (tmu->irq) {
		for (i = 0; i < GS101_TMU_ZONEN; i++) {
			handle->ops->tmu.tz_control(handle, GS101_TMU_KANAL, i,
						    false);
			gs101_tmu_ein(tmu, &sensoren[i]);
		}
	}

	dev_info(dev, "%u Zonen über ACPM%s\n", n,
		 tmu->irq ? ", mit Interrupt" : "");
	return 0;
}

/*
 * Like Android's gs_tmu: before sleep switch the zones off and put the firmware
 * into its sleep state, afterwards back. Otherwise after SYS_SLEEP the firmware
 * reports 10 °C for all zones until tz_control switches the measurement on again
 * (measured, r201).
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
		gs101_tmu_ein(tmu, &tmu->sensor[i]);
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

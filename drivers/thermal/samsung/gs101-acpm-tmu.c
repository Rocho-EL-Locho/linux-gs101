// SPDX-License-Identifier: GPL-2.0
/*
 * Google Tensor gs101: SoC-Temperaturen über die ACPM-Firmware (TMU-Kanal).
 * Lokal für das Pixel 6. Die Firmware misst von sich aus. Wie Androids
 * gs_tmu bekommt sie je Zone die Schwellen (= Trips der Zone) und meldet
 * deren Überschreiten über den TMU-Interrupt (TMU_TOP: BIG/MID/LITTLE,
 * TMU_SUB: G3D/ISP/TPU); Linux wertet die Zone dann sofort aus, statt auf
 * die nächste Abfrage zu warten. Zonen wie bei Android: 0 BIG, 1 MID,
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
 * Schwellen, Hysterese und Interrupt-Freigabe der Zone an die Firmware, dann
 * die Zone einschalten. Reihenfolge wie Androids gs_tmu (initialize vor
 * control): Die Firmware merkt sich die Werte nur und schreibt sie erst beim
 * Einschalten der Zone in die TMU-Register (ACPM-Firmware FUN_00015e88).
 */
static void gs101_tmu_ein(struct gs101_tmu *tmu, struct gs101_tmu_sensor *s)
{
	const struct acpm_tmu_ops *ops = &tmu->handle->ops->tmu;

	/* nur vollständige Tabellen: der Platz hat in der Firmware Bedeutung */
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
 * Androids PI-Regler (gs_tmu, use-pi-thermal) entspricht dem Regler
 * power_allocator. Zonen mit google,k-po ≠ 0 bekommen ihn samt Androids
 * Beiwerten; Regelziel ist die letzte „passive“-Schwelle, ab der ersten wird
 * geregelt. Androids i_max hat kein Gegenstück.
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
	 * Erst nach dem Reglerwechsel: beim Anbinden schätzt power_allocator
	 * die Beiwerte selbst und überschreibt sie. Android rechnet in mW/°C
	 * und °C, power_allocator in Festkomma (×1024) je m°C und in m°C.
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
	 * Wie Androids gs_tmu vor allem anderen: TMU_IPC_INIT. Die Antwort
	 * trägt die Fähigkeiten der Firmware (Bit 0 Interrupt über ACPM,
	 * Bit 1 Teiler), kein Fehlercode – daher nur ausgeben.
	 */
	dev_info(dev, "ACPM_TMU_INIT: %d\n",
		 handle->ops->tmu.init(handle, GS101_TMU_KANAL));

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
		sensoren[i].tz = tz;
		thermal_zone_for_each_trip(tz, gs101_tmu_trip, &sensoren[i]);
		gs101_tmu_regler(dev, tz, i);
		n++;
	}

	/* ohne Interrupts im Gerätebaum bleibt es beim reinen Abfragen */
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

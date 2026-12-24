// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Collabora ltd. */

#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq-governor.h>
#include <linux/devfreq_cooling.h>
#include <linux/math64.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/soc/samsung/gs101-mif.h>

#include <drm/drm_print.h>

#include "panfrost_device.h"
#include "panfrost_devfreq.h"

static void panfrost_devfreq_update_utilization(struct panfrost_devfreq *pfdevfreq)
{
	ktime_t now, last;

	now = ktime_get();
	last = pfdevfreq->time_last_update;

	if (pfdevfreq->busy_count > 0)
		pfdevfreq->busy_time += ktime_sub(now, last);
	else
		pfdevfreq->idle_time += ktime_sub(now, last);

	pfdevfreq->time_last_update = now;
}

/*
 * Local (Pixel 6): on gs101 the ACPM firmware controls the voltages; the
 * G3D clock (shader cores) comes from the OPP table. L2 (G3DL2) follows
 * Android's gpu_dvfs_table_v2, the memory clock (MIF) a mapping of its own,
 * because under Linux nobody else raises MIF.
 */
static const struct {
	unsigned long g3d, l2, mif;
} gs101_dvfs[] = {
	{ 848000000, 996000000, 1716000000 },
	{ 762000000, 996000000, 1716000000 },
	{ 701000000, 885000000, 1716000000 },
	{ 572000000, 750000000, 1716000000 },
	{ 510000000, 750000000, 1352000000 },
	{ 471000000, 603000000, 1352000000 },
	{ 400000000, 603000000, 1014000000 },
	{ 351000000, 603000000, 1014000000 },
	{ 302000000, 434000000,  845000000 },
	{ 251000000, 434000000,  845000000 },
	{ 202000000, 302000000,  421000000 },
	{ 151000000, 302000000,  421000000 },
};

static void panfrost_devfreq_gs101_follow(struct panfrost_devfreq *pfdevfreq,
					  struct device *dev, unsigned long freq)
{
	unsigned int i;

	if (!pfdevfreq->gs101_l2_clk && !pfdevfreq->gs101_mif_clk)
		return;

	for (i = 0; i < ARRAY_SIZE(gs101_dvfs) - 1; i++)
		if (freq >= gs101_dvfs[i].g3d)
			break;

	if (pfdevfreq->gs101_l2_clk &&
	    clk_set_rate(pfdevfreq->gs101_l2_clk, gs101_dvfs[i].l2))
		dev_warn_once(dev, "gs101: L2-Takt nicht gesetzt\n");
	/*
	 * The memory clock is set by gs101-mif (the largest request from GPU and
	 * CPU load wins); here only report the demand of the GPU level.
	 */
	if (pfdevfreq->gs101_mif_clk)
		gs101_mif_anfordern(GS101_MIF_GPU, gs101_dvfs[i].mif / 1000);

	dev_dbg(dev, "gs101: g3d %lu l2 %lu mif %lu MHz\n", freq / 1000000,
		clk_get_rate(pfdevfreq->gs101_l2_clk) / 1000000,
		clk_get_rate(pfdevfreq->gs101_mif_clk) / 1000000);
}

static int panfrost_devfreq_apply(struct panfrost_device *pfdev,
				  struct device *dev, unsigned long freq)
{
	int err = dev_pm_opp_set_rate(dev, freq);

	if (!err) {
		pfdev->pfdevfreq.current_frequency = freq;
		panfrost_devfreq_gs101_follow(&pfdev->pfdevfreq, dev, freq);
	}

	return err;
}

static int panfrost_devfreq_target(struct device *dev, unsigned long *freq,
				   u32 flags)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	/*
	 * Local (Pixel 6): while the GPU is idle, the G3D domain including CMU_G3D
	 * is off. A level change by the firmware would then touch the PLL of an
	 * unpowered CMU (reset). As on Android, set the level only while the GPU
	 * is on and otherwise catch up at the next power-on. gs101_an changes
	 * under devfreq->lock, under which target also runs.
	 */
	if (pfdev->pfdevfreq.gs101_l2_clk && !pfdev->pfdevfreq.gs101_an) {
		pfdev->pfdevfreq.gs101_offen = *freq;
		return 0;
	}

	return panfrost_devfreq_apply(pfdev, dev, *freq);
}

static void panfrost_devfreq_reset(struct panfrost_devfreq *pfdevfreq)
{
	pfdevfreq->busy_time = 0;
	pfdevfreq->idle_time = 0;
	pfdevfreq->time_last_update = ktime_get();
}

static int panfrost_devfreq_get_dev_status(struct device *dev,
					   struct devfreq_dev_status *status)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	unsigned long irqflags;

	status->current_frequency = clk_get_rate(pfdev->clock);

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	status->total_time = ktime_to_ns(ktime_add(pfdevfreq->busy_time,
						   pfdevfreq->idle_time));

	status->busy_time = ktime_to_ns(pfdevfreq->busy_time);

	panfrost_devfreq_reset(pfdevfreq);

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);

	dev_dbg(pfdev->base.dev, "busy %lu total %lu %lu %% freq %lu MHz\n",
		status->busy_time, status->total_time,
		status->busy_time * 100 / MAX(status->total_time, 1),
		status->current_frequency / 1000 / 1000);

	return 0;
}

static struct devfreq_dev_profile panfrost_devfreq_profile = {
	.timer = DEVFREQ_TIMER_DELAYED,
	.polling_ms = 50, /* ~3 frames */
	.target = panfrost_devfreq_target,
	.get_dev_status = panfrost_devfreq_get_dev_status,
};

/*
 * Local (Pixel 6): governor like Android's "quickstep", with its table for this
 * GPU (gpu_dvfs_table_v2 in gs101-gpu.dtsi). simple_ondemand with the thresholds
 * below goes to the highest level at a load of 45 percent, and that level needs
 * a much higher voltage. This one goes up when the load exceeds the limit of
 * the level, by two levels if it does so clearly, and down one level after
 * enough polls below the lower limit.
 */
#define GS101_GOV_QUICKSTEP	"gs101_quickstep"
#define GS101_POLLING_MS	20

static const struct gs101_gpu_level {
	unsigned long freq;
	u8 down;		/* load in percent */
	u8 up;
	u8 hysteresis;		/* polls */
} gs101_gpu_levels[] = {
	{ 848000000, 78, 100, 1 },
	{ 762000000, 78,  99, 1 },
	{ 701000000, 73,  98, 1 },
	{ 572000000, 78,  96, 2 },
	{ 510000000, 78,  95, 3 },
	{ 471000000, 75,  95, 5 },
	{ 400000000, 72,  92, 4 },
	{ 351000000, 70,  90, 4 },
	{ 302000000, 60,  90, 3 },
	{ 251000000, 50,  80, 2 },
	{ 202000000, 45,  67, 1 },
	{ 151000000,  0,  70, 1 },
};

static int gs101_quickstep_target(struct devfreq *df, unsigned long *freq)
{
	struct panfrost_devfreq *pfdevfreq =
		container_of(df->data, struct panfrost_devfreq, gov_data);
	const unsigned int lowest = ARRAY_SIZE(gs101_gpu_levels) - 1;
	const struct gs101_gpu_level *cur;
	struct devfreq_dev_status *stat = &df->last_status;
	unsigned int level = 0, util;
	int err;

	err = devfreq_update_stats(df);
	if (err)
		return err;

	while (level < lowest && stat->current_frequency < gs101_gpu_levels[level].freq)
		level++;
	cur = &gs101_gpu_levels[level];

	/* Right after switching on there is nothing to go by */
	if (!stat->total_time) {
		*freq = cur->freq;
		return 0;
	}
	util = div64_ul((u64)stat->busy_time * 100, stat->total_time);

	if (level && util > cur->up) {
		level -= level > 1 && util > (100 + cur->up) / 2 ? 2 : 1;
		pfdevfreq->gs101_hysteresis = gs101_gpu_levels[level].hysteresis;
	} else if (level < lowest && util < cur->down) {
		if (pfdevfreq->gs101_hysteresis > 1) {
			pfdevfreq->gs101_hysteresis--;
		} else {
			level++;
			pfdevfreq->gs101_hysteresis = gs101_gpu_levels[level].hysteresis;
		}
	} else {
		pfdevfreq->gs101_hysteresis = cur->hysteresis;
	}

	*freq = gs101_gpu_levels[level].freq;
	return 0;
}

static int gs101_quickstep_handler(struct devfreq *df, unsigned int event, void *data)
{
	switch (event) {
	case DEVFREQ_GOV_START:
		devfreq_monitor_start(df);
		break;
	case DEVFREQ_GOV_STOP:
		devfreq_monitor_stop(df);
		break;
	case DEVFREQ_GOV_UPDATE_INTERVAL:
		devfreq_update_interval(df, data);
		break;
	case DEVFREQ_GOV_SUSPEND:
		devfreq_monitor_suspend(df);
		break;
	case DEVFREQ_GOV_RESUME:
		devfreq_monitor_resume(df);
		break;
	}

	return 0;
}

static struct devfreq_governor gs101_quickstep = {
	.name = GS101_GOV_QUICKSTEP,
	.attrs = DEVFREQ_GOV_ATTR_POLLING_INTERVAL | DEVFREQ_GOV_ATTR_TIMER,
	.get_target_freq = gs101_quickstep_target,
	.event_handler = gs101_quickstep_handler,
};

static int panfrost_read_speedbin(struct device *dev)
{
	u32 val;
	int ret;

	ret = nvmem_cell_read_variable_le_u32(dev, "speed-bin", &val);
	if (ret) {
		/*
		 * -ENOENT means that this platform doesn't support speedbins
		 * as it didn't declare any speed-bin nvmem: in this case, we
		 * keep going without it; any other error means that we are
		 * supposed to read the bin value, but we failed doing so.
		 */
		if (ret != -ENOENT && ret != -EOPNOTSUPP) {
			DRM_DEV_ERROR(dev, "Cannot read speed-bin (%d).", ret);
			return ret;
		}

		return 0;
	}
	DRM_DEV_DEBUG(dev, "Using speed-bin = 0x%x\n", val);

	return devm_pm_opp_set_supported_hw(dev, &val, 1);
}

int panfrost_devfreq_init(struct panfrost_device *pfdev)
{
	int ret;
	struct dev_pm_opp *opp;
	unsigned long cur_freq;
	struct device *dev = pfdev->base.dev;
	struct devfreq *devfreq;
	struct thermal_cooling_device *cooling;
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	unsigned long freq = ULONG_MAX;
	bool gs101 = of_device_is_compatible(dev->of_node, "google,gs101-mali");

	if (pfdev->comp->num_supplies > 1 && !gs101) {
		/*
		 * GPUs with more than 1 supply require platform-specific handling:
		 * continue without devfreq
		 */
		DRM_DEV_INFO(dev, "More than 1 supply is not supported yet\n");
		return 0;
	}

	ret = panfrost_read_speedbin(dev);
	if (ret)
		return ret;

	if (gs101) {
		/* Voltages are controlled by the ACPM firmware, no OPP regulators. */
		pfdevfreq->gs101_l2_clk = devm_clk_get_optional(dev, "l2");
		if (IS_ERR(pfdevfreq->gs101_l2_clk))
			return PTR_ERR(pfdevfreq->gs101_l2_clk);
		pfdevfreq->gs101_mif_clk = devm_clk_get_optional(dev, "mif");
		if (IS_ERR(pfdevfreq->gs101_mif_clk))
			return PTR_ERR(pfdevfreq->gs101_mif_clk);
		ret = 0;
	} else {
		ret = devm_pm_opp_set_regulators(dev, pfdev->comp->supply_names);
	}
	if (ret) {
		/* Continue if the optional regulator is missing */
		if (ret != -ENODEV) {
			if (ret != -EPROBE_DEFER)
				DRM_DEV_ERROR(dev, "Couldn't set OPP regulators\n");
			return ret;
		}
	}

	ret = devm_pm_opp_of_add_table(dev);
	if (ret) {
		/* Optional, continue without devfreq */
		if (ret == -ENODEV)
			ret = 0;
		return ret;
	}
	pfdevfreq->opp_of_table_added = true;

	spin_lock_init(&pfdevfreq->lock);

	panfrost_devfreq_reset(pfdevfreq);

	cur_freq = clk_get_rate(pfdev->clock);

	opp = devfreq_recommended_opp(dev, &cur_freq, 0);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	panfrost_devfreq_profile.initial_freq = cur_freq;

	/*
	 * We could wait until panfrost_devfreq_target() to set this value, but
	 * since the simple_ondemand governor works asynchronously, there's a
	 * chance by the time someone opens the device's fdinfo file, current
	 * frequency hasn't been updated yet, so let's just do an early set.
	 */
	pfdevfreq->current_frequency = cur_freq;

	/*
	 * Set the recommend OPP this will enable and configure the regulator
	 * if any and will avoid a switch off by regulator_late_cleanup()
	 */
	ret = dev_pm_opp_set_opp(dev, opp);
	dev_pm_opp_put(opp);
	if (ret) {
		DRM_DEV_ERROR(dev, "Couldn't set recommended OPP\n");
		return ret;
	}
	panfrost_devfreq_gs101_follow(pfdevfreq, dev, cur_freq);

	/* Find the fastest defined rate  */
	opp = dev_pm_opp_find_freq_floor(dev, &freq);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	pfdevfreq->fast_rate = freq;

	dev_pm_opp_put(opp);

	/*
	 * Setup default thresholds for the simple_ondemand governor.
	 * The values are chosen based on experiments.
	 */
	pfdevfreq->gov_data.upthreshold = 45;
	pfdevfreq->gov_data.downdifferential = 5;

	if (gs101) {
		ret = devm_devfreq_add_governor(dev, &gs101_quickstep);
		if (ret) {
			DRM_DEV_ERROR(dev, "Couldn't add the GPU governor\n");
			return ret;
		}
		panfrost_devfreq_profile.polling_ms = GS101_POLLING_MS;
	}

	pfdevfreq->gs101_an = true;
	devfreq = devm_devfreq_add_device(dev, &panfrost_devfreq_profile,
					  gs101 ? GS101_GOV_QUICKSTEP
						: DEVFREQ_GOV_SIMPLE_ONDEMAND,
					  &pfdevfreq->gov_data);
	if (IS_ERR(devfreq)) {
		DRM_DEV_ERROR(dev, "Couldn't initialize GPU devfreq\n");
		return PTR_ERR(devfreq);
	}
	pfdevfreq->devfreq = devfreq;

	cooling = devfreq_cooling_em_register(devfreq, NULL);
	if (IS_ERR(cooling))
		DRM_DEV_INFO(dev, "Failed to register cooling device\n");
	else
		pfdevfreq->cooling = cooling;

	return 0;
}

void panfrost_devfreq_fini(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (pfdevfreq->cooling) {
		devfreq_cooling_unregister(pfdevfreq->cooling);
		pfdevfreq->cooling = NULL;
	}
}

/*
 * Local (Pixel 6): after SYS_SLEEP ("deep") the firmware's G3D elements in
 * CMU_TOP (CLKCMU_G3D_BUSD mux/divider) are at 0/0 = ~1066 MHz instead of
 * the table value of the level (151 MHz: 5/4 = ~124 MHz), but the firmware
 * still keeps the old level. Requesting the same level again has no effect
 * (firmware and clock core skip it); only a level change writes the elements.
 * Hence after a system sleep, on the first power-on, go once via the
 * neighbouring level 202 MHz to 151 MHz and then to the actual level
 * (measured 2026-11-25: otherwise BUSD stayed at 0/0 with an unchanged level).
 * Only while the G3D domain is on (otherwise reset, see gs101_an).
 */
#define GS101_G3D_TIEF_HZ	151000000
#define GS101_G3D_NACHBAR_HZ	202000000

static void panfrost_devfreq_gs101_auffrischen(struct panfrost_device *pfdev)
{
	unsigned long ziel = pfdev->pfdevfreq.current_frequency;
	struct device *dev = pfdev->base.dev;

	if (clk_set_rate(pfdev->clock, GS101_G3D_NACHBAR_HZ) ||
	    clk_set_rate(pfdev->clock, GS101_G3D_TIEF_HZ)) {
		dev_warn(dev, "gs101: G3D-Stufe nach dem Schlaf nicht aufgefrischt\n");
		return;
	}
	if (ziel && ziel != GS101_G3D_TIEF_HZ && clk_set_rate(pfdev->clock, ziel))
		dev_warn(dev, "gs101: G3D-Stufe %lu Hz nicht wieder gesetzt\n", ziel);
	dev_dbg(dev, "gs101: G3D-Stufe nach dem Schlaf aufgefrischt (%lu Hz)\n", ziel);
}

void panfrost_devfreq_resume(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (!pfdevfreq->devfreq)
		return;

	panfrost_devfreq_reset(pfdevfreq);

	/* Lokal (Pixel 6): im Ruhezustand aufgeschobene Stufe nachholen */
	mutex_lock(&pfdevfreq->devfreq->lock);
	pfdevfreq->gs101_an = true;
	if (pfdevfreq->gs101_l2_clk && READ_ONCE(pfdevfreq->gs101_nach_schlaf)) {
		WRITE_ONCE(pfdevfreq->gs101_nach_schlaf, false);
		panfrost_devfreq_gs101_auffrischen(pfdev);
	}
	if (pfdevfreq->gs101_offen) {
		panfrost_devfreq_apply(pfdev, pfdev->base.dev,
				       pfdevfreq->gs101_offen);
		pfdevfreq->gs101_offen = 0;
	}
	mutex_unlock(&pfdevfreq->devfreq->lock);

	devfreq_resume_device(pfdevfreq->devfreq);
}

void panfrost_devfreq_suspend(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (!pfdevfreq->devfreq)
		return;

	devfreq_suspend_device(pfdevfreq->devfreq);

	/* Local (Pixel 6): no more level changes from here on, G3D goes off */
	mutex_lock(&pfdevfreq->devfreq->lock);
	pfdevfreq->gs101_an = false;
	mutex_unlock(&pfdevfreq->devfreq->lock);
}

void panfrost_devfreq_record_busy(struct panfrost_devfreq *pfdevfreq)
{
	unsigned long irqflags;

	if (!pfdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	pfdevfreq->busy_count++;

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);
}

void panfrost_devfreq_record_idle(struct panfrost_devfreq *pfdevfreq)
{
	unsigned long irqflags;

	if (!pfdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	WARN_ON(--pfdevfreq->busy_count < 0);

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);
}

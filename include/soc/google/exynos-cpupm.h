/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Local (Pixel 6): subset of Android's include/soc/google/exynos-cpupm.h
 * for the AoC driver. disable_power_mode()/enable_power_mode() only act
 * on the system mode (SICD) and go to the SICD block in exynos-pmu
 * (counted there as on Android); nobody blocks the cluster mode in the port.
 */
#ifndef __SHIM_EXYNOS_CPUPM_H
#define __SHIM_EXYNOS_CPUPM_H

#include <linux/soc/samsung/exynos-pmu.h>

enum {
	POWERMODE_TYPE_CLUSTER = 0,
	POWERMODE_TYPE_SYSTEM,
	POWERMODE_TYPE_END,
};

static inline void disable_power_mode(int cpu, int type)
{
	if (type == POWERMODE_TYPE_SYSTEM)
		exynos_cpupm_sicd_sperren();
}

static inline void enable_power_mode(int cpu, int type)
{
	if (type == POWERMODE_TYPE_SYSTEM)
		exynos_cpupm_sicd_freigeben();
}

#endif

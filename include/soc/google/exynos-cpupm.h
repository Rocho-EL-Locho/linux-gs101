/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Lokal (Pixel 6): Teilmenge von Androids include/soc/google/exynos-cpupm.h
 * für den AoC-Treiber. disable_power_mode()/enable_power_mode() wirken nur
 * auf den Systemmodus (SICD) und gehen auf die SICD-Sperre in exynos-pmu
 * (dort wie Android gezählt); den Cluster-Modus sperrt im Port niemand.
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

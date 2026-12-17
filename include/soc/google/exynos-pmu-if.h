/* SPDX-License-Identifier: GPL-2.0 */
/* Shim: nur im AoC-Watchdog-Restart genutzt. */
#ifndef __SHIM_EXYNOS_PMU_IF_H
#define __SHIM_EXYNOS_PMU_IF_H
static inline int exynos_pmu_read(unsigned int offset, unsigned int *val)
{ if (val) *val = 0; return 0; }
static inline int exynos_pmu_write(unsigned int offset, unsigned int val)
{ return 0; }
#endif

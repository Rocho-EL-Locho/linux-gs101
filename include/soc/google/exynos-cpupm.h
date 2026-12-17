/* SPDX-License-Identifier: GPL-2.0 */
/* Shim: AoC-Boot-Powermode. No-op – AoC bootet auch ohne (Spike bestätigt). */
#ifndef __SHIM_EXYNOS_CPUPM_H
#define __SHIM_EXYNOS_CPUPM_H
#define POWERMODE_TYPE_SYSTEM 0
static inline void disable_power_mode(int cpu, int type) { }
static inline void enable_power_mode(int cpu, int type) { }
#endif

/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2014 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Header for Exynos PMU Driver support
 */

#ifndef __LINUX_SOC_EXYNOS_PMU_H
#define __LINUX_SOC_EXYNOS_PMU_H

#include <linux/errno.h>

struct regmap;
struct device_node;

enum sys_powerdown {
	SYS_AFTR,
	SYS_LPA,
	SYS_SLEEP,
	NUM_SYS_POWERDOWN,
};

extern void exynos_sys_powerdown_conf(enum sys_powerdown mode);
#ifdef CONFIG_EXYNOS_PMU
struct regmap *exynos_get_pmu_regmap(void);
struct regmap *exynos_get_pmu_regmap_by_phandle(struct device_node *np,
						const char *propname);
#else
static inline struct regmap *exynos_get_pmu_regmap(void)
{
	return ERR_PTR(-ENODEV);
}

static inline struct regmap *exynos_get_pmu_regmap_by_phandle(struct device_node *np,
							      const char *propname)
{
	return ERR_PTR(-ENODEV);
}
#endif

/*
 * Lokal (Pixel 6): idle-ip wie Androids exynos-cpupm (soc/gs,
 * drivers/soc/google/exynos-cpupm.c). Ein Gerät, das den Systemleerlauf SICD
 * verhindern muss, meldet sich einmal an (Anfangszustand beschäftigt) und
 * meldet danach „beschäftigt“ (0) bzw. „ruhend“ (1). Die SICD-Sperre
 * entspricht disable_power_mode()/enable_power_mode() für den Systemmodus.
 */
#define EXYNOS_IDLE_IP_BESCHAEFTIGT	0
#define EXYNOS_IDLE_IP_RUHEND		1
/* Ereignisse der SICD-Notifier-Kette (Werte wie Androids SICD_ENTER/SICD_EXIT) */
#define EXYNOS_SICD_ENTER		2
#define EXYNOS_SICD_EXIT		3
struct notifier_block;
#ifdef CONFIG_EXYNOS_PMU
int exynos_get_idle_ip_index(const char *name);
void exynos_update_ip_idle_status(int index, int idle);
void exynos_cpupm_sicd_sperren(void);
void exynos_cpupm_sicd_freigeben(void);
int exynos_sicd_notifier_register(struct notifier_block *nb);
int exynos_sicd_notifier_unregister(struct notifier_block *nb);
#else
static inline int exynos_sicd_notifier_register(struct notifier_block *nb)
{
	return 0;
}

static inline int exynos_sicd_notifier_unregister(struct notifier_block *nb)
{
	return 0;
}

static inline int exynos_get_idle_ip_index(const char *name)
{
	return -ENODEV;
}

static inline void exynos_update_ip_idle_status(int index, int idle) { }
static inline void exynos_cpupm_sicd_sperren(void) { }
static inline void exynos_cpupm_sicd_freigeben(void) { }
#endif

/*
 * drivers/pinctrl/samsung/pinctrl-exynos.c (lokal): EINT-Weckmaske i wie
 * Androids exynos_eint_wake_mask_array (Bit = 1: maskiert), für SICD.
 */
#ifdef CONFIG_PINCTRL_EXYNOS
u32 gs101_eint_weckmaske(unsigned int i);
#else
static inline u32 gs101_eint_weckmaske(unsigned int i)
{
	return 0xffffffff;
}
#endif

/* drivers/pinctrl/samsung/pinctrl-samsung.c (lokal, Pixel 6 S.2.3) */
#ifdef CONFIG_PINCTRL_SAMSUNG
void samsung_pinctrl_frueh_zurueck(void);
#else
static inline void samsung_pinctrl_frueh_zurueck(void) { }
#endif

#endif /* __LINUX_SOC_EXYNOS_PMU_H */

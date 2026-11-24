/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_SOC_SAMSUNG_EXYNOS_USI_H
#define __LINUX_SOC_SAMSUNG_EXYNOS_USI_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct device;

#if IS_REACHABLE(CONFIG_EXYNOS_USI)
int exynos_usi_reconfigure(struct device *dev);
#else
static inline int exynos_usi_reconfigure(struct device *dev)
{
	return -ENODEV;
}
#endif

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Interface of the SysMMU v8 driver (samsung-iommu) for its clients.
 *
 * Android reports a page fault to the client via
 * iommu_register_device_fault_handler(). The core of this tree no longer
 * supports that for devices on the DMA domain (iommu_set_fault_handler()
 * only works on own domains); so the driver keeps the handler per client.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __LINUX_SAMSUNG_IOMMU_H
#define __LINUX_SAMSUNG_IOMMU_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct device;

/*
 * Runs in the SysMMU IRQ thread (may sleep). @flags: IOMMU_FAULT_READ
 * or IOMMU_FAULT_WRITE. Return as on Android: -EAGAIN = fault handled,
 * only report briefly; anything else = driver default (dump, clear
 * interrupt, or panic with samsung_iommu.fehler_panik=1).
 */
typedef int (*samsung_iommu_fault_handler_t)(struct device *dev,
					     unsigned long iova, int flags,
					     void *token);

/* Betriebsart eines Kunden, samsung_iommu_client_mode() */
#define SAMSUNG_IOMMU_DURCHLASS		0	/* identity domain, SysMMU untouched */
#define SAMSUNG_IOMMU_UEBERSETZUNG	1	/* translation domain attached */

#if IS_ENABLED(CONFIG_SAMSUNG_IOMMU)
int samsung_iommu_register_fault_handler(struct device *dev,
					 samsung_iommu_fault_handler_t handler,
					 void *token);
void samsung_iommu_unregister_fault_handler(struct device *dev);
int samsung_iommu_client_mode(struct device *dev);
#else
static inline int
samsung_iommu_register_fault_handler(struct device *dev,
				     samsung_iommu_fault_handler_t handler,
				     void *token)
{
	return -ENODEV;
}

static inline void samsung_iommu_unregister_fault_handler(struct device *dev)
{
}

static inline int samsung_iommu_client_mode(struct device *dev)
{
	return -ENODEV;
}
#endif

#endif /* __LINUX_SAMSUNG_IOMMU_H */

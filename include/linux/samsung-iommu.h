/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Schnittstelle des SysMMU-v8-Treibers (samsung-iommu) für seine Kunden.
 *
 * Android meldet einen Seitenfehler über iommu_register_device_fault_handler()
 * an den Kunden. Der Kern dieses Baums kennt das für Geräte an der
 * DMA-Domäne nicht mehr (iommu_set_fault_handler() geht nur an eigenen
 * Domänen); darum hält der Treiber den Handler je Kunde selbst.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __LINUX_SAMSUNG_IOMMU_H
#define __LINUX_SAMSUNG_IOMMU_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct device;

/*
 * Läuft im IRQ-Thread der SysMMU (darf schlafen). @flags: IOMMU_FAULT_READ
 * oder IOMMU_FAULT_WRITE. Rückgabe wie bei Android: -EAGAIN = Fehler
 * behoben, nur kurz melden; alles andere = Vorgabe des Treibers (Dump,
 * Interrupt löschen bzw. Panik mit samsung_iommu.fehler_panik=1).
 */
typedef int (*samsung_iommu_fault_handler_t)(struct device *dev,
					     unsigned long iova, int flags,
					     void *token);

/* Betriebsart eines Kunden, samsung_iommu_client_mode() */
#define SAMSUNG_IOMMU_DURCHLASS		0	/* Identitätsdomäne, SysMMU unberührt */
#define SAMSUNG_IOMMU_UEBERSETZUNG	1	/* Übersetzungsdomäne angebunden */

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

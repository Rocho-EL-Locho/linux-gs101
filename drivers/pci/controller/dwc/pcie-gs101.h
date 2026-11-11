/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * gs101-PCIe, Kanal 1 (WLAN): gemeinsame Struktur von pcie-gs101-drv.c und
 * der bcmdhd-Kompatibilitätsschicht pcie-gs101-exynos.c (Phase C.2).
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __PCIE_GS101_H__
#define __PCIE_GS101_H__

#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "pcie-designware.h"
#include "pcie-gs101-seq.h"

struct clk_bulk_data;
struct dentry;
struct exynos_pcie_register_event;
struct gpio_desc;
struct pci_saved_state;
struct regmap;
struct regulator;

/* Scheitert der Link-Aufbau, bricht der Probe ab – einen Zustand „Fehler“ gibt es nicht */
enum gs101_pcie_state {
	GS101_PCIE_AUS,
	GS101_PCIE_AN,
};

struct gs101_pcie {
	struct dw_pcie pci;
	struct device *dev;
	void __iomem *base[GS101_PCIE_RG_COUNT];	/* ELBI, PHY, PCS */
	void __iomem *cmu;
	struct regmap *pmu;
	u32 pmu_off;
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator *vdd18;
	struct regulator *vdd085;
	struct regulator *vpcie;			/* WL_REG_ON (regulator-fixed) */
	struct gpio_desc *perst;
	int irq;
	bool irq_requested;
	u32 irq_en[3];			/* zuletzt geschriebene ELBI IRQ0–2_EN (Handler) */
	struct dentry *debugfs;

	struct mutex lock;		/* state; debugfs liest Register nur im Zustand „an“ */
	struct pci_ops *child_ops;	/* Bus-1-Zugriffe des DW-Kerns (hinter gs101_pcie_child_ops) */
	raw_spinlock_t cfg_lock;	/* Konfigzugriffe (Root-Port, Bus 1) gegen Zustandswechsel (C.2); unter pci_lock */
	enum gs101_pcie_state state;	/* der IRQ liest es mit READ_ONCE */
	bool powered;			/* PHY-Regler, Isolation, Takte an */
	bool chip_on;			/* WL_REG_ON (vpcie); unabhängig vom Link (C.2) */

	/* Diagnose */
	unsigned int bringups;		/* Link-Aufbauten */
	unsigned int failed_tries;	/* gescheiterte Versuche insgesamt */
	unsigned int tries_last;	/* Versuche beim letzten Aufbau */
	unsigned int link_downs;
	unsigned int cpl_timeouts;
	u32 last_ltssm;
	u32 last_speed;
	bool pll, cdr, oc;

	/* C.2: Kompatibilitätsschicht (pcie-gs101-exynos.c) */
	struct pci_saved_state *rp_state;	/* Root-Port-Konfiguration während „aus“ */
	unsigned int pm_ons, pm_offs;		/* An/Aus über die Kompatibilitätsschicht */
	spinlock_t event_lock;			/* schützt event_pending */
	u32 event_pending;			/* EXYNOS_PCIE_EVENT_* aus dem IRQ */
	struct work_struct event_work;
	struct mutex event_mutex;		/* event_sub; während des Rückrufs gehalten */
	struct exynos_pcie_register_event *event_sub;
};

#define to_gs101_pcie(x) container_of(x, struct gs101_pcie, pci)

/* pcie-gs101-drv.c */
int gs101_pcie_bring_up(struct gs101_pcie *p);
void gs101_pcie_link_off(struct gs101_pcie *p);		/* Link aus, Chip bleibt versorgt */
int gs101_pcie_chip_power(struct gs101_pcie *p, bool on);	/* WL_REG_ON */

/* pcie-gs101-exynos.c */
int gs101_pcie_compat_init(struct gs101_pcie *p);	/* Probe, vor dw_pcie_host_init() */
void gs101_pcie_compat_attach(struct gs101_pcie *p);	/* Probe, nach dw_pcie_host_init() */
void gs101_pcie_compat_detach(struct gs101_pcie *p);	/* Remove, vor dw_pcie_host_deinit() */
void gs101_pcie_compat_release(struct gs101_pcie *p);	/* Remove, nach dw_pcie_host_deinit() */
void gs101_pcie_event_raise(struct gs101_pcie *p, u32 event);	/* aus dem IRQ */

#endif

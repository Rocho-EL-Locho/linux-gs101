/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CSIS-Empfänger des gs101 (Kamera K.2): gemeinsame Struktur.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __GS101_CSIS_H__
#define __GS101_CSIS_H__

#include <linux/mutex.h>
#include <linux/types.h>

#include "gs101_csis_regs.h"

struct clk;
struct dentry;
struct device;
struct regmap;

struct gs101_csis {
	struct device *dev;
	void __iomem *link[GS101_CSIS_LINKS];	/* je 0x1000 */
	void __iomem *phy;			/* CSIS-PHY-Block, 0x10000 */
	void __iomem *sysreg;			/* SYSREG_CSIS, 0x1000 */
	struct regmap *pmu;			/* PHY-Isolation über SMC */
	struct clk *bus_clk;			/* CMU_TOP CSIS_BUS */
	int irq[GS101_CSIS_LINKS];
	unsigned int link_id;			/* benutzter Link */

	struct mutex lock;			/* Domäne, debugfs */
	unsigned int pwr_refs;			/* > 0: Domäne an, Register zugänglich */
	bool dbg_power;				/* Referenz von debugfs „power" */
	struct dentry *dbg;
};

int gs101_csis_power(struct gs101_csis *c, bool on);
bool gs101_csis_powered(struct gs101_csis *c);

#endif /* __GS101_CSIS_H__ */

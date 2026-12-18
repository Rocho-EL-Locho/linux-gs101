/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * gs101 PCIe, channel 0 (modem) and 1 (WLAN): structure shared by
 * pcie-gs101-drv.c and the compatibility layer pcie-gs101-exynos.c for
 * Google's bcmdhd (phase C.2) and cpif (telephony M.1).
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __PCIE_GS101_H__
#define __PCIE_GS101_H__

#include <linux/bits.h>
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

/* If link bring-up fails, the probe aborts - there is no "error" state */
enum gs101_pcie_state {
	GS101_PCIE_AUS,
	GS101_PCIE_AN,
};

/*
 * Differences between the two channels, as Android keeps them in the device
 * description (board DT) and via ep_device_type/ch_num in the driver.
 */
struct gs101_pcie_kanal {
	int ch;
	const char *debugfs;
	resource_size_t phys[GS101_PCIE_RG_COUNT];	/* Basen im I/A-Ablauf */
	const struct gs101_pcie_seq *phy_config;
	const struct gs101_pcie_seq *ia;
	const struct gs101_pcie_cfg_seq *l1ss_ein;
	const struct gs101_pcie_cfg_seq *l1ss_aus;
	unsigned int perst_ms;		/* Wartezeit nach PERST# frei */
	bool phy_isol;			/* use-phy-isol-en: isolate PHY when link is down */
	/*
	 * Modem: no link at probe (the modem first loads its boot loader via
	 * SPI), MSI instead of INTx, cache-coherent, speed per bring-up.
	 */
	bool modem;
};

struct gs101_pcie {
	struct dw_pcie pci;
	const struct gs101_pcie_kanal *k;
	struct device *dev;
	void __iomem *base[GS101_PCIE_RG_COUNT];	/* ELBI, PHY, PCS; I/A only if in the DT */
	void __iomem *cmu;		/* nur WLAN */
	struct regmap *pmu;
	u32 pmu_off;
	struct regmap *sysreg;		/* nur Modem: Shareability (IOCC) */
	u32 sysreg_off;
	struct clk_bulk_data *clks;
	int num_clks;			/* without the I/A clocks */
	struct clk_bulk_data *ia_clks;	/* DT: at the end of the list, names "ia..."; only with L1ss on */
	int num_ia_clks;
	struct regulator *vdd18;
	struct regulator *vdd085;
	struct regulator *vpcie;			/* WL_REG_ON (regulator-fixed), nur WLAN */
	struct gpio_desc *perst;
	int irq;
	bool irq_requested;
	u32 irq_en[3];			/* zuletzt geschriebene ELBI IRQ0–2_EN (Handler) */
	struct dentry *debugfs;

	struct mutex lock;		/* state; debugfs reads registers only in state "an" */
	struct pci_ops *child_ops;	/* Bus-1-Zugriffe des DW-Kerns (hinter gs101_pcie_child_ops) */
	raw_spinlock_t cfg_lock;	/* config accesses (root port, bus 1) vs. state changes (C.2); under pci_lock */
	enum gs101_pcie_state state;	/* the IRQ reads it with READ_ONCE */
	bool powered;			/* PHY-Regler, Isolation, Takte an */
	bool chip_on;			/* WL_REG_ON (vpcie); independent of the link (C.2) */
	int idle_ip;			/* as on Android with use-sicd: link powered = busy, else -1 */

	/*
	 * ASPM L1 / L1-Substates wie Android (Schalter pcie_gs101.l1ss, Plan
	 * docs/wlan/2026-11-24-pcie-l1ss-portierungsplan.md); alles unter
	 * der Kanalsperre (pcie-gs101-exynos.c) bzw. im Probe.
	 */
	bool ia_ok;			/* region "ia", I/A clock and bases as expected */
	bool l1ss_link;			/* this link was brought up for L1ss (I/A, LNKCAP, 0xB44) */
	bool ia_clk_on;
	bool l1ss_an;			/* power-on sequence written, not yet reverted */
	bool l1ss_fremd;		/* watchdog: ASPM set in LNKCTL without us → blocked until link down */
	u32 l1ss_maske;			/* Sperrer (PCIE_L1SS_CTRL_*), 0 = erlaubt; Android l1ss_ctrl_id_state */
	unsigned int l1ss_ein, l1ss_ausg;	/* geschriebene Ein-/Ausschaltfolgen */

	/* Diagnose */
	unsigned int bringups;		/* Link-Aufbauten */
	unsigned int phydowns;		/* resumed_phydown after system sleep */
	unsigned int failed_tries;	/* gescheiterte Versuche insgesamt */
	unsigned int tries_last;	/* Versuche beim letzten Aufbau */
	unsigned int link_downs;
	unsigned int cpl_timeouts;
	u32 last_ltssm;
	u32 last_speed;
	bool pll, cdr, oc;
	unsigned int msis;		/* MSI-Interrupts (Modem) */

	/*
	 * Modem: fault detected (Android sudden_linkdown/cpl_timeout_recovery).
	 * Set by the IRQ or by cpif, cleared at the next link bring-up.
	 */
	bool linkdown;
	bool cto;
	bool schienen;			/* PHY rails held for the running modem */

	/* C.2: compatibility layer (pcie-gs101-exynos.c) */
	struct pci_saved_state *rp_state;	/* root port configuration while "aus" */
	unsigned int pm_ons, pm_offs;		/* on/off via the compatibility layer */
	spinlock_t event_lock;			/* protects event_pending */
	u32 event_pending;			/* EXYNOS_PCIE_EVENT_* from the IRQ */
	struct work_struct event_work;
	struct mutex event_mutex;		/* event_sub; held during the callback */
	struct exynos_pcie_register_event *event_sub;
};

#define to_gs101_pcie(x) container_of(x, struct gs101_pcie, pci)

/* ELBI-Register, die beide Dateien brauchen (Android pcie-exynos-rc.h) */
#define ELBI_APP_REQ_EXIT_L1		0x06c
#define ELBI_RDLH_LINKUP		0x2c8
#define ELBI_APP_REQ_EXIT_L1_MODE	0x3bc
#define  APP_REQ_EXIT_L1_MODE		BIT(0)	/* 1 = Hardware-Modus */
#define ELBI_STATE_HISTORY_CHECK	0xc00

/* pcie-gs101-drv.c */
void gs101_pcie_abschuetteln(struct gs101_pcie *p);	/* PERST# asserted, LTSSM off (fault) */
void gs101_pcie_melden(struct gs101_pcie *p);		/* Zustand ins Protokoll */
int gs101_pcie_bring_up(struct gs101_pcie *p);
void gs101_pcie_link_off(struct gs101_pcie *p);		/* Link aus, Chip bleibt versorgt */
int gs101_pcie_chip_power(struct gs101_pcie *p, bool on);	/* WL_REG_ON */

/* pcie-gs101-exynos.c */
int gs101_pcie_compat_init(struct gs101_pcie *p);	/* Probe, vor dw_pcie_host_init() */
void gs101_pcie_compat_attach(struct gs101_pcie *p);	/* Probe, nach dw_pcie_host_init() */
void gs101_pcie_compat_detach(struct gs101_pcie *p);	/* Remove, vor dw_pcie_host_deinit() */
void gs101_pcie_compat_release(struct gs101_pcie *p);	/* Remove, nach dw_pcie_host_deinit() */
void gs101_pcie_rp_sichern(struct gs101_pcie *p);	/* root port configuration before "aus" */
void gs101_pcie_event_raise(struct gs101_pcie *p, u32 event);	/* from the IRQ */
bool gs101_pcie_l1ss_schalter(void);			/* Modulparameter l1ss */

#endif

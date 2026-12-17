/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * gs101-PCIe, Kanal 0 (Modem) und 1 (WLAN): gemeinsame Struktur von
 * pcie-gs101-drv.c und der Kompatibilitätsschicht pcie-gs101-exynos.c für
 * Googles bcmdhd (Phase C.2) und cpif (Telefonie M.1).
 *
 * Lokal für das Pixel 6, nicht für upstream.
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

/* Scheitert der Link-Aufbau, bricht der Probe ab – einen Zustand „Fehler“ gibt es nicht */
enum gs101_pcie_state {
	GS101_PCIE_AUS,
	GS101_PCIE_AN,
};

/*
 * Unterschiede der beiden Kanäle, wie Android sie in der Gerätebeschreibung
 * (Board-DT) und über ep_device_type/ch_num im Treiber führt.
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
	bool phy_isol;			/* use-phy-isol-en: PHY bei Link aus isolieren */
	/*
	 * Modem: kein Link beim Probe (das Modem lädt erst seinen Starter über
	 * SPI), MSI statt INTx, cache-kohärent, Geschwindigkeit je Aufbau.
	 */
	bool modem;
};

struct gs101_pcie {
	struct dw_pcie pci;
	const struct gs101_pcie_kanal *k;
	struct device *dev;
	void __iomem *base[GS101_PCIE_RG_COUNT];	/* ELBI, PHY, PCS; I/A nur wenn im DT */
	void __iomem *cmu;		/* nur WLAN */
	struct regmap *pmu;
	u32 pmu_off;
	struct regmap *sysreg;		/* nur Modem: Shareability (IOCC) */
	u32 sysreg_off;
	struct clk_bulk_data *clks;
	int num_clks;			/* ohne die I/A-Takte */
	struct clk_bulk_data *ia_clks;	/* DT: am Ende der Liste, Namen „ia…“; nur mit L1ss an */
	int num_ia_clks;
	struct regulator *vdd18;
	struct regulator *vdd085;
	struct regulator *vpcie;			/* WL_REG_ON (regulator-fixed), nur WLAN */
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
	int idle_ip;			/* wie Android mit use-sicd: Link versorgt = beschäftigt, sonst -1 */

	/*
	 * ASPM L1 / L1-Substates wie Android (Schalter pcie_gs101.l1ss, Plan
	 * docs/wlan/2026-11-24-pcie-l1ss-portierungsplan.md); alles unter
	 * der Kanalsperre (pcie-gs101-exynos.c) bzw. im Probe.
	 */
	bool ia_ok;			/* Bereich „ia“, I/A-Takt und Basen wie erwartet */
	bool l1ss_link;			/* dieser Link wurde für L1ss aufgebaut (I/A, LNKCAP, 0xB44) */
	bool ia_clk_on;
	bool l1ss_an;			/* Einschaltfolge geschrieben, noch nicht zurückgenommen */
	bool l1ss_fremd;		/* Wächter: ASPM stand ohne uns in LNKCTL → gesperrt bis Link aus */
	u32 l1ss_maske;			/* Sperrer (PCIE_L1SS_CTRL_*), 0 = erlaubt; Android l1ss_ctrl_id_state */
	unsigned int l1ss_ein, l1ss_ausg;	/* geschriebene Ein-/Ausschaltfolgen */

	/* Diagnose */
	unsigned int bringups;		/* Link-Aufbauten */
	unsigned int phydowns;		/* resumed_phydown nach dem Systemschlaf */
	unsigned int failed_tries;	/* gescheiterte Versuche insgesamt */
	unsigned int tries_last;	/* Versuche beim letzten Aufbau */
	unsigned int link_downs;
	unsigned int cpl_timeouts;
	u32 last_ltssm;
	u32 last_speed;
	bool pll, cdr, oc;
	unsigned int msis;		/* MSI-Interrupts (Modem) */

	/*
	 * Modem: Störung erkannt (Android sudden_linkdown/cpl_timeout_recovery).
	 * Gesetzt vom IRQ oder von cpif, gelöscht beim nächsten Link-Aufbau.
	 */
	bool linkdown;
	bool cto;
	bool schienen;			/* PHY-Schienen für das laufende Modem gehalten */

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

/* ELBI-Register, die beide Dateien brauchen (Android pcie-exynos-rc.h) */
#define ELBI_APP_REQ_EXIT_L1		0x06c
#define ELBI_RDLH_LINKUP		0x2c8
#define ELBI_APP_REQ_EXIT_L1_MODE	0x3bc
#define  APP_REQ_EXIT_L1_MODE		BIT(0)	/* 1 = Hardware-Modus */
#define ELBI_STATE_HISTORY_CHECK	0xc00

/* pcie-gs101-drv.c */
void gs101_pcie_abschuetteln(struct gs101_pcie *p);	/* PERST# an, LTSSM aus (Störung) */
void gs101_pcie_melden(struct gs101_pcie *p);		/* Zustand ins Protokoll */
int gs101_pcie_bring_up(struct gs101_pcie *p);
void gs101_pcie_link_off(struct gs101_pcie *p);		/* Link aus, Chip bleibt versorgt */
int gs101_pcie_chip_power(struct gs101_pcie *p, bool on);	/* WL_REG_ON */

/* pcie-gs101-exynos.c */
int gs101_pcie_compat_init(struct gs101_pcie *p);	/* Probe, vor dw_pcie_host_init() */
void gs101_pcie_compat_attach(struct gs101_pcie *p);	/* Probe, nach dw_pcie_host_init() */
void gs101_pcie_compat_detach(struct gs101_pcie *p);	/* Remove, vor dw_pcie_host_deinit() */
void gs101_pcie_compat_release(struct gs101_pcie *p);	/* Remove, nach dw_pcie_host_deinit() */
void gs101_pcie_rp_sichern(struct gs101_pcie *p);	/* Root-Port-Konfiguration vor „aus“ */
void gs101_pcie_event_raise(struct gs101_pcie *p, u32 event);	/* aus dem IRQ */
bool gs101_pcie_l1ss_schalter(void);			/* Modulparameter l1ss */

#endif

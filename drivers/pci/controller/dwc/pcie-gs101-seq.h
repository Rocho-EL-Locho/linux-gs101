/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * gs101-PCIe (Kanal 0 Modem, Kanal 1 WLAN): Registerabläufe als Daten und ihr Ausführer,
 * dazu die reinen Helfer für LTSSM-Namen und die Wiederholungsentscheidung.
 * Die PHY-Abläufe in pcie-gs101-cal.c erzeugt scripts/gen-pcie-gs101-cal.py
 * aus Googles pcie-exynos-gs101-rc-cal.c (Kanal 1: num_lanes = 1, Kanal 0: 2).
 * KUnit: pcie-gs101-seq-test.c. Phase C.1, Kanal 0 ab Telefonie M.1.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __PCIE_GS101_SEQ_H__
#define __PCIE_GS101_SEQ_H__

#include <linux/types.h>

enum gs101_pcie_rg {
	GS101_PCIE_RG_ELBI,	/* „elbi“ 0x14520000 (Kanal 0: 0x11920000) */
	GS101_PCIE_RG_PHY,	/* „phy“  0x14550000 (0x11950000) */
	GS101_PCIE_RG_PCS,	/* „pcs“  0x14540000 (0x11940000) */
	GS101_PCIE_RG_IA,	/* „ia“   0x14500000 (0x11900000), nur mit L1ss (I/A-Sequenzer) */
	GS101_PCIE_RG_COUNT,
};

/*
 * Physische Basen von Kanal 1, die der I/A-Sequenzer als Werte bekommt
 * (Android: aus den Ressourcen, Kommentar in exynos_pcie_rc_use_ia: „ch1>
 * 0x1452_0000 / 0x1455_0000 / 0x1450_0000“). Der Treiber vergleicht sie beim
 * Probe mit dem DT.
 */
#define GS101_PCIE_ELBI_PHYS	0x14520000
#define GS101_PCIE_PHY_PHYS	0x14550000
#define GS101_PCIE_IA_PHYS	0x14500000
/* dieselben Basen von Kanal 0 (Modem) */
#define GS101_PCIE0_ELBI_PHYS	0x11920000
#define GS101_PCIE0_PHY_PHYS	0x11950000
#define GS101_PCIE0_IA_PHYS	0x11900000

enum gs101_pcie_kind {
	GS101_PCIE_OP_WRITE,	/* reg = val */
	GS101_PCIE_OP_RMW,	/* reg = (reg & ~mask) | (val & mask) */
	GS101_PCIE_OP_DELAY,	/* val µs warten */
};

struct gs101_pcie_op {
	u8 rg;			/* enum gs101_pcie_rg */
	u8 kind;		/* enum gs101_pcie_kind */
	u16 off;
	u32 mask;
	u32 val;
};

#define GS101_PCIE_W(r, o, v) \
	{ .rg = (r), .kind = GS101_PCIE_OP_WRITE, .off = (o), .mask = ~0U, .val = (v) }
#define GS101_PCIE_RMW(r, o, m, v) \
	{ .rg = (r), .kind = GS101_PCIE_OP_RMW, .off = (o), .mask = (m), .val = (v) }
#define GS101_PCIE_DELAY(us) \
	{ .kind = GS101_PCIE_OP_DELAY, .val = (us) }

struct gs101_pcie_seq {
	const struct gs101_pcie_op *ops;
	unsigned int n;
};

/* pcie-gs101-cal.c (erzeugt) */
extern const struct gs101_pcie_seq gs101_pcie_phy_config;	/* CAL pcie_phy_config */
extern const struct gs101_pcie_seq gs101_pcie_phy_pwrdn;	/* CAL phy_all_pwrdn */
extern const struct gs101_pcie_seq gs101_pcie_phy_pwrdn_clear;	/* CAL phy_all_pwrdn_clear */
extern const struct gs101_pcie_seq gs101_pcie_phy_config_2l;	/* dasselbe, num_lanes = 2 (Kanal 0) */
extern const struct gs101_pcie_seq gs101_pcie_ia;		/* exynos_pcie_rc_use_ia */
extern const struct gs101_pcie_seq gs101_pcie_ia_ch0;		/* dasselbe mit den Basen von Kanal 0 */

/* Vor dem PHY-Aufbau (Review C.1): LTSSM aus, alle ELBI-IRQ-Freigaben 0 */
extern const struct gs101_pcie_seq gs101_pcie_core_pre;

/*
 * Eigene Interrupt-Bits: in ELBI IRQ0–2 gesetzt UND freigegeben (ODER über
 * alle drei). IRQ2 meldet dauerhaft nicht freigegebene Bits (0x30000000),
 * die zählen nicht – sonst sähe Linux eine hängende Leitung nie.
 */
u32 gs101_pcie_irq_owned(const u32 st[3], const u32 en[3]);

/* Führt @seq auf den Bereichen @base aus; ein fehlender Bereich ist ein Fehler */
int gs101_pcie_seq_run(void __iomem *const base[GS101_PCIE_RG_COUNT],
		       const struct gs101_pcie_seq *seq);

/* LTSSM-Zustand (ELBI 0x2C8 & 0x3F), Werte wie Android __ltssm_states */
#define GS101_LTSSM_MASK	0x3f
#define GS101_LTSSM_RCVRY_LOCK	0x0d
#define GS101_LTSSM_L0		0x11
#define GS101_LTSSM_L1_IDLE	0x14

const char *gs101_pcie_ltssm_name(u32 ltssm);
/*
 * Android exynos_pcie_rc_link_up: RCVRY_LOCK … L1_IDLE. Recovery zählt als „oben“ –
 * sonst beantwortet der DWC-Kern Konfigzugriffe während eines L1-Ausstiegs mit
 * 0xffffffff, und bcmdhd hält den Link für tot (r249/r250, 2026-11-24).
 */
bool gs101_pcie_ltssm_up(u32 ltssm);

/* Wiederholungen beim Link-Aufbau (Android: try_cnt < 10) */
#define GS101_PCIE_MAX_TRIES	10

enum gs101_pcie_next {
	GS101_PCIE_NEXT_UP,		/* L0 erreicht */
	GS101_PCIE_NEXT_RETRY,		/* PHY neu, noch einmal */
	GS101_PCIE_NEXT_GIVE_UP,	/* aufgeben, alles aus */
};

/*
 * Nach einem Versuch (Android establish_link): kein L0 → erneut bzw. nach
 * GS101_PCIE_MAX_TRIES aufgeben; L0, aber langsamer als @max_speed → erneut,
 * nach dem letzten Versuch trotzdem nehmen (Android meldet es nur).
 * @speed/@max_speed: 1 = 2,5 GT/s, 2 = 5 GT/s; @tries = Versuche einschließlich
 * des gerade beendeten.
 */
enum gs101_pcie_next gs101_pcie_next_step(u32 ltssm, u32 speed, u32 max_speed,
					  unsigned int tries);

/*
 * C.2: Kompatibilitätsschicht für bcmdhd (pcie-gs101-exynos.c), reine Entscheidungen.
 * Semantik wie Samsungs exynos_pcie_rc_poweron/poweroff: Aus/An lässt das
 * PCI-Gerät bestehen; nur ein Endgerät ohne Treiber (nach rmmod) wird entfernt.
 */
#define GS101_PCIE_MODEM_CH		0	/* cpif: DT „pci_ch_num“ */
#define GS101_PCIE_WLAN_CH		1	/* bcmdhd: DT „ch-num“ */
#define GS101_PCIE_KANAELE		2

#define GS101_PCIE_RES_AN		0x1U	/* Strom an, Link aufbauen */
#define GS101_PCIE_RES_SCAN		0x2U	/* Bus 1 neu scannen */
#define GS101_PCIE_SUS_ENTFERNEN	0x1U	/* Endgerät ohne Treiber entfernen */
#define GS101_PCIE_SUS_AUS		0x2U	/* Link aus, Strom aus */

struct exynos_pcie_register_event;

int gs101_pcie_compat_ch(int ch);
unsigned int gs101_pcie_resume_action(bool an, bool ep_da);
unsigned int gs101_pcie_suspend_action(bool an, bool ep_da, bool ep_treiber);
int gs101_pcie_link_zustand(int ch_ret, bool inst, bool an);
int gs101_pcie_event_set(struct exynos_pcie_register_event **slot,
			 struct exynos_pcie_register_event *reg);
int gs101_pcie_event_clear(struct exynos_pcie_register_event **slot,
			   struct exynos_pcie_register_event *reg);
bool gs101_pcie_event_wanted(const struct exynos_pcie_register_event *reg, u32 event);

/*
 * ASPM L1 / L1-Substates wie Android exynos_pcie_rc_set_l1ss() für
 * EP_BCM_WIFI (Plan docs/wlan/2026-11-24-pcie-l1ss-portierungsplan.md 1.3/1.4).
 *
 * Sperrmaske (Android l1ss_ctrl_id_state): ein Bit je Sperrer
 * (PCIE_L1SS_CTRL_*), 0 = L1ss erlaubt. gs101_pcie_l1ss_step() führt die
 * Maske für einen Aufruf von exynos_pcie_rc_l1ss_ctrl() nach und sagt, was
 * mit den Registern zu tun ist.
 */
enum gs101_pcie_l1ss_tun {
	GS101_PCIE_L1SS_NICHTS,		/* nur die Maske */
	GS101_PCIE_L1SS_AN,		/* Einschaltfolge schreiben (auch wenn schon an) */
	GS101_PCIE_L1SS_AUS,		/* Ausschaltfolge schreiben */
	GS101_PCIE_L1SS_SPAETER,	/* Link nicht oben: nur die Maske, Android meldet -1 */
};

enum gs101_pcie_l1ss_tun gs101_pcie_l1ss_step(u32 *maske, bool enable, u32 id, bool link_an);

/*
 * Konfigurationsregister von Root-Port (RC, über DBI) und Endgerät (EP):
 * reg = (reg & ~clr) | set; mit @voll ohne vorheriges Lesen reg = set. Alle
 * Zugriffe 32 Bit breit an Androids festen Offsets. Beim Modem sucht Android
 * die Capabilities des Endgeräts (exynos_pcie_rc_set_l1ss): dort zählt @off
 * ab der Capability @basis.
 */
enum gs101_pcie_cfg_basis {
	GS101_PCIE_CFG_FEST,		/* @off ist die Adresse */
	GS101_PCIE_CFG_EP_EXP,		/* ab der PCIe-Capability des EP */
	GS101_PCIE_CFG_EP_L1SS,		/* ab der L1SS-Capability des EP */
	GS101_PCIE_CFG_BASEN,
};

struct gs101_pcie_cfg_op {
	u8 ep;			/* 0 = RC, 1 = EP */
	u8 voll;
	u8 basis;		/* enum gs101_pcie_cfg_basis */
	u16 off;
	u32 clr;
	u32 set;
};

struct gs101_pcie_cfg_seq {
	const struct gs101_pcie_cfg_op *ops;
	unsigned int n;
};

struct gs101_pcie_cfg_io {
	int (*rd)(void *ctx, bool ep, u32 off, u32 *val);
	int (*wr)(void *ctx, bool ep, u32 off, u32 val);
};

extern const struct gs101_pcie_cfg_seq gs101_pcie_l1ss_ein;	/* set_l1ss, enable */
extern const struct gs101_pcie_cfg_seq gs101_pcie_l1ss_aus;	/* set_l1ss, disable */
extern const struct gs101_pcie_cfg_seq gs101_pcie_l1ss_modem_ein;	/* EP_SAMSUNG_MODEM */
extern const struct gs101_pcie_cfg_seq gs101_pcie_l1ss_modem_aus;

/*
 * Ohne @mit_ep (Endgerät fehlt) werden die EP-Schritte übersprungen; erster
 * Fehler bricht ab. @basen: Lage der Capabilities je enum gs101_pcie_cfg_basis
 * (NULL, wenn die Folge nur feste Adressen hat; 0 = fehlt → -ENXIO).
 */
int gs101_pcie_cfg_run(const struct gs101_pcie_cfg_seq *seq, const struct gs101_pcie_cfg_io *io,
		       void *ctx, bool mit_ep, const u32 *basen);

/* Androids feste Lage der Capabilities (pcie-exynos-rc.h), vor dem Schreiben geprüft */
#define GS101_PCIE_RC_EXP_CAP		0x70	/* PCIE_CAP_OFFSET */
#define GS101_PCIE_RC_L1SS_CAP		0x194	/* PCIE_LINK_L1SS_CONTROL 0x19C − 8 */
#define GS101_PCIE_EP_EXP_CAP		0xac	/* WIFI_L1SS_LINKCTRL 0xBC − 0x10 */
#define GS101_PCIE_EP_LTR_CAP		0x1b0	/* WIFI_L1SS_LTR_LATENCY 0x1B4 − 4 */
#define GS101_PCIE_EP_L1SS_CAP		0x240	/* WIFI_L1SS_CAPID */

bool gs101_pcie_l1ss_offsets_ok(u32 rc_exp, u32 rc_l1ss, u32 ep_exp, u32 ep_ltr, u32 ep_l1ss);

/* PCS PM_POWER_STATE (0x188) Bits 2:0, Namen wie Android (L0 … L1.2) */
const char *gs101_pcie_pm_state_name(u32 pm);

#endif

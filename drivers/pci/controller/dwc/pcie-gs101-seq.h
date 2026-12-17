/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * gs101-PCIe, Kanal 1 (WLAN): Registerabläufe als Daten und ihr Ausführer,
 * dazu die reinen Helfer für LTSSM-Namen und die Wiederholungsentscheidung.
 * Die PHY-Abläufe in pcie-gs101-cal.c erzeugt scripts/gen-pcie-gs101-cal.py
 * aus Googles pcie-exynos-gs101-rc-cal.c (num_lanes = 1). KUnit:
 * pcie-gs101-seq-test.c. Phase C.1.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __PCIE_GS101_SEQ_H__
#define __PCIE_GS101_SEQ_H__

#include <linux/types.h>

enum gs101_pcie_rg {
	GS101_PCIE_RG_ELBI,	/* „elbi“ 0x14520000 */
	GS101_PCIE_RG_PHY,	/* „phy“  0x14550000 */
	GS101_PCIE_RG_PCS,	/* „pcs“  0x14540000 */
	GS101_PCIE_RG_COUNT,
};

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
bool gs101_pcie_ltssm_up(u32 ltssm);		/* L0 … L1_IDLE */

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
#define GS101_PCIE_WLAN_CH		1	/* bcmdhd: DT „ch-num“ */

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

#endif

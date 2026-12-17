// SPDX-License-Identifier: GPL-2.0-only
/*
 * gs101-PCIe (Modem und WLAN): Ausführer für die Registerabläufe aus
 * pcie-gs101-cal.c sowie LTSSM-Namen und Wiederholungsentscheidung. Rein
 * genug für KUnit (pcie-gs101-seq-test.c), dort mit Speicher statt MMIO.
 * Phase C.1.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/exynos-pci-noti.h>
#include <linux/io.h>
#include <linux/kernel.h>

#include "pcie-gs101-seq.h"

int gs101_pcie_seq_run(void __iomem *const base[GS101_PCIE_RG_COUNT],
		       const struct gs101_pcie_seq *seq)
{
	unsigned int i;

	for (i = 0; i < seq->n; i++) {
		const struct gs101_pcie_op *op = &seq->ops[i];
		void __iomem *reg;

		if (op->kind == GS101_PCIE_OP_DELAY) {
			fsleep(op->val);
			continue;
		}
		if (op->rg >= GS101_PCIE_RG_COUNT || !base[op->rg])
			return -EINVAL;
		reg = base[op->rg] + op->off;
		if (op->kind == GS101_PCIE_OP_WRITE)
			writel(op->val, reg);
		else
			writel((readl(reg) & ~op->mask) | (op->val & op->mask), reg);
	}
	return 0;
}

static const struct gs101_pcie_op gs101_pcie_core_pre_ops[] = {
	GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x054, 0),	/* APP_LTSSM_ENABLE: kein Training vor PERST# */
	GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x010, 0),	/* IRQ0_EN */
	GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x014, 0),	/* IRQ1_EN */
	GS101_PCIE_W(GS101_PCIE_RG_ELBI, 0x018, 0),	/* IRQ2_EN */
};

const struct gs101_pcie_seq gs101_pcie_core_pre = {
	gs101_pcie_core_pre_ops, ARRAY_SIZE(gs101_pcie_core_pre_ops)
};

u32 gs101_pcie_irq_owned(const u32 st[3], const u32 en[3])
{
	return (st[0] & en[0]) | (st[1] & en[1]) | (st[2] & en[2]);
}

static const char * const gs101_ltssm_names[] = {
	"DETECT_QUIET", "DETECT_ACT", "POLL_ACTIVE", "POLL_COMPLIANCE",
	"POLL_CONFIG", "PRE_DETECT_QUIET", "DETECT_WAIT", "CFG_LINKWD_START",
	"CFG_LINKWD_ACEPT", "CFG_LANENUM_WAIT", "CFG_LANENUM_ACEPT", "CFG_COMPLETE",
	"CFG_IDLE", "RCVRY_LOCK", "RCVRY_SPEED", "RCVRY_RCVRCFG",
	"RCVRY_IDLE", "L0", "L0S", "L123_SEND_EIDLE",
	"L1_IDLE", "L2_IDLE", "L2_WAKE", "DISABLED_ENTRY",
	"DISABLED_IDLE", "DISABLED", "LPBK_ENTRY", "LPBK_ACTIVE",
	"LPBK_EXIT", "LPBK_EXIT_TIMEOUT", "HOT_RESET_ENTRY", "HOT_RESET",
};

const char *gs101_pcie_ltssm_name(u32 ltssm)
{
	ltssm &= GS101_LTSSM_MASK;
	return ltssm < ARRAY_SIZE(gs101_ltssm_names) ? gs101_ltssm_names[ltssm] : "?";
}

bool gs101_pcie_ltssm_up(u32 ltssm)
{
	ltssm &= GS101_LTSSM_MASK;
	return ltssm >= GS101_LTSSM_RCVRY_LOCK && ltssm <= GS101_LTSSM_L1_IDLE;
}

enum gs101_pcie_next gs101_pcie_next_step(u32 ltssm, u32 speed, u32 max_speed,
					  unsigned int tries)
{
	bool last = tries >= GS101_PCIE_MAX_TRIES;

	if ((ltssm & GS101_LTSSM_MASK) != GS101_LTSSM_L0)
		return last ? GS101_PCIE_NEXT_GIVE_UP : GS101_PCIE_NEXT_RETRY;
	if (speed >= max_speed || last)
		return GS101_PCIE_NEXT_UP;
	return GS101_PCIE_NEXT_RETRY;
}

int gs101_pcie_compat_ch(int ch)
{
	return ch >= 0 && ch < GS101_PCIE_KANAELE ? 0 : -ENODEV;
}

unsigned int gs101_pcie_resume_action(bool an, bool ep_da)
{
	unsigned int act = 0;

	if (!an)
		act |= GS101_PCIE_RES_AN;
	if (!ep_da)
		act |= GS101_PCIE_RES_SCAN;
	return act;
}

unsigned int gs101_pcie_suspend_action(bool an, bool ep_da, bool ep_treiber)
{
	unsigned int act = 0;

	if (ep_da && !ep_treiber)
		act |= GS101_PCIE_SUS_ENTFERNEN;
	if (an)
		act |= GS101_PCIE_SUS_AUS;
	return act;
}

/*
 * Für bcmdhds späte PM-Rückrufe: BAR-Zugriffe bei Link aus frieren auf
 * gs101 den Bus ein (Suspend-Spike 2026-10-16). -ENODEV = fremder Kanal
 * oder kein Treiber, 0 = aus, 1 = an.
 */
int gs101_pcie_link_zustand(int ch_ret, bool inst, bool an)
{
	if (ch_ret || !inst)
		return -ENODEV;
	return an ? 1 : 0;
}

int gs101_pcie_event_set(struct exynos_pcie_register_event **slot,
			 struct exynos_pcie_register_event *reg)
{
	if (!reg || !reg->callback)
		return -EINVAL;
	if (*slot && *slot != reg)
		return -EBUSY;
	*slot = reg;
	return 0;
}

int gs101_pcie_event_clear(struct exynos_pcie_register_event **slot,
			   struct exynos_pcie_register_event *reg)
{
	if (!reg || *slot != reg)
		return -EINVAL;
	*slot = NULL;
	return 0;
}

bool gs101_pcie_event_wanted(const struct exynos_pcie_register_event *reg, u32 event)
{
	return reg && reg->callback && (reg->events & event);
}

enum gs101_pcie_l1ss_tun gs101_pcie_l1ss_step(u32 *maske, bool enable, u32 id, bool link_an)
{
	bool war_frei = !*maske;

	if (enable)
		*maske &= ~id;
	else
		*maske |= id;
	if (!link_an)
		return GS101_PCIE_L1SS_SPAETER;
	if (enable)
		return *maske ? GS101_PCIE_L1SS_NICHTS : GS101_PCIE_L1SS_AN;
	return war_frei ? GS101_PCIE_L1SS_AUS : GS101_PCIE_L1SS_NICHTS;
}

/* Register und Werte: Android pcie-exynos-rc.h (RC :140–176, EP :233–264) */
#define RC_LNKCTL		0x080	/* PCIE_CAP_OFFSET + PCI_EXP_LNKCTL */
#define RC_DEVCTL2		0x098	/* PCIE_CAP_OFFSET + PCI_EXP_DEVCTL2 */
#define RC_L1SS_CTL1		0x19c	/* PCIE_LINK_L1SS_CONTROL */
#define RC_L1SS_CTL2		0x1a0	/* PCIE_LINK_L1SS_CONTROL2 */
#define RC_L1_SUBSTATES		0xb44	/* PCIE_L1_SUBSTATES_OFF */
#define EP_LNKCTL		0x0bc	/* WIFI_L1SS_LINKCTRL */
#define EP_DEVCTL2		0x0d4	/* WIFI_PCI_EXP_DEVCTL2 */
#define EP_LTR_LATENCY		0x1b4	/* WIFI_L1SS_LTR_LATENCY */
#define EP_L1SS_CTL1		0x248	/* WIFI_L1SS_CONTROL */
#define EP_L1SS_CTL2		0x24c	/* WIFI_L1SS_CONTROL2 */

#define TPOWERON_130US		0x69		/* PORT_LINK_TPOWERON_130US */
#define L1_SUB_VAL		0xea		/* PCIE_L1_SUB_VAL */
#define LTR_EN			0x400		/* PCI_EXP_DEVCTL2_LTR_EN */
#define L12_LTR_THRESHOLD	(0x40a0U << 16)	/* PORT_LINK_L12_LTR_THRESHOLD: 160 × 1024 ns */
#define RC_TCOMMON		(0x20 << 8)	/* PORT_LINK_TCOMMON_32US (ODER auf die Vorgabe) */
#define EP_TCOMMON		(0xa << 8)	/* WIFI_COMMON_RESTORE_TIME */
#define L1SS_ALLE		0xf		/* PORT_LINK_L1SS_ENABLE / WIFI_ALL_PM_ENABEL */
#define LTR_3MS_3MS		0x10031003	/* MAX_(NO_)SNOOP_LAT_SCALE_MS | …_VALUE_3 */
#define ASPMC			0x3		/* PCI_EXP_LNKCTL_ASPMC / WIFI_ASPM_CONTROL_MASK */
#define ASPM_L1			0x2
#define CCC			0x40		/* PCI_EXP_LNKCTL_CCC / WIFI_USE_SAME_REF_CLK */
#define EP_CLKREQ_EN		0x100		/* WIFI_CLK_REQ_EN */

#define CFG_W(e, o, v)		{ .ep = (e), .voll = 1, .off = (o), .clr = ~0U, .set = (v) }
#define CFG_RMW(e, o, c, s)	{ .ep = (e), .off = (o), .clr = (c), .set = (s) }

/* Android :3960–4045: 1. PCIPM RC, 2. PCIPM EP, 3. ASPM RC, 4. ASPM EP */
static const struct gs101_pcie_cfg_op gs101_pcie_l1ss_ein_ops[] = {
	CFG_W(0, RC_L1SS_CTL2, TPOWERON_130US),
	CFG_W(0, RC_L1_SUBSTATES, L1_SUB_VAL),
	CFG_RMW(0, RC_DEVCTL2, 0, LTR_EN),
	CFG_RMW(0, RC_L1SS_CTL1, 0, L12_LTR_THRESHOLD | RC_TCOMMON | L1SS_ALLE),
	CFG_W(1, EP_L1SS_CTL2, TPOWERON_130US),
	CFG_W(1, EP_LTR_LATENCY, LTR_3MS_3MS),
	CFG_RMW(1, EP_DEVCTL2, 0, LTR_EN),
	CFG_RMW(1, EP_L1SS_CTL1, 0, L12_LTR_THRESHOLD | EP_TCOMMON | L1SS_ALLE),
	CFG_RMW(0, RC_LNKCTL, ASPMC, CCC | ASPM_L1),
	CFG_RMW(1, EP_LNKCTL, ASPMC, EP_CLKREQ_EN | CCC | ASPM_L1),
};

const struct gs101_pcie_cfg_seq gs101_pcie_l1ss_ein = {
	gs101_pcie_l1ss_ein_ops, ARRAY_SIZE(gs101_pcie_l1ss_ein_ops)
};

/* Android :4169–4207: 1. ASPM EP, 2. ASPM RC, 3. PCIPM EP, 4. PCIPM RC; der Rest bleibt stehen */
static const struct gs101_pcie_cfg_op gs101_pcie_l1ss_aus_ops[] = {
	CFG_RMW(1, EP_LNKCTL, ASPMC, 0),
	CFG_RMW(0, RC_LNKCTL, ASPMC, 0),
	CFG_RMW(1, EP_L1SS_CTL1, L1SS_ALLE, 0),
	CFG_RMW(0, RC_L1SS_CTL1, L1SS_ALLE, 0),
};

const struct gs101_pcie_cfg_seq gs101_pcie_l1ss_aus = {
	gs101_pcie_l1ss_aus_ops, ARRAY_SIZE(gs101_pcie_l1ss_aus_ops)
};

/*
 * Modem (EP_SAMSUNG_MODEM), Android exynos_pcie_rc_set_l1ss: andere
 * Reihenfolge und Werte als beim WLAN. DEVCTL2 und das Port-Logic-Register
 * 0x70C des Endgeräts spricht auch Android an festen Adressen an.
 */
#define TPOWERON_200US		0xa1		/* PORT_LINK_TPOWERON_200US */
#define EP_ACK_F_ASPM		0x70c		/* PCIE_ACK_F_ASPM_CONTROL */
#define L1_EINTRITT_64US	(0x7 << 27)	/* PCIE_L1_ENTERANCE_LATENCY(_64us) */
#define CLKREQ_EN		0x100		/* PCI_EXP_LNKCTL_CLKREQ_EN */

#define CFG_EXP(o, c, s)	{ .ep = 1, .basis = GS101_PCIE_CFG_EP_EXP, .off = (o), .clr = (c), .set = (s) }
#define CFG_L1SS(o, c, s)	{ .ep = 1, .basis = GS101_PCIE_CFG_EP_L1SS, .off = (o), .clr = (c), .set = (s) }

static const struct gs101_pcie_cfg_op gs101_pcie_l1ss_modem_ein_ops[] = {
	CFG_RMW(0, RC_L1SS_CTL1, 0, RC_TCOMMON | L1SS_ALLE),
	CFG_W(0, RC_L1SS_CTL2, TPOWERON_200US),
	CFG_W(0, RC_DEVCTL2, LTR_EN),
	CFG_RMW(1, RC_DEVCTL2, 0, LTR_EN),
	{ .ep = 1, .voll = 1, .basis = GS101_PCIE_CFG_EP_L1SS, .off = 0xc, .clr = ~0U,
	  .set = TPOWERON_200US },		/* PCI_L1SS_CTL2 */
	CFG_RMW(1, EP_ACK_F_ASPM, L1_EINTRITT_64US, L1_EINTRITT_64US),
	CFG_L1SS(0x8, 0, L1SS_ALLE),		/* PCI_L1SS_CTL1 */
	CFG_RMW(0, RC_LNKCTL, ASPMC, CCC | ASPM_L1),
	CFG_EXP(0x10, 0, CCC | CLKREQ_EN | ASPM_L1),	/* PCI_EXP_LNKCTL */
};

const struct gs101_pcie_cfg_seq gs101_pcie_l1ss_modem_ein = {
	gs101_pcie_l1ss_modem_ein_ops, ARRAY_SIZE(gs101_pcie_l1ss_modem_ein_ops)
};

static const struct gs101_pcie_cfg_op gs101_pcie_l1ss_modem_aus_ops[] = {
	CFG_EXP(0x10, ASPMC, 0),
	CFG_RMW(0, RC_LNKCTL, ASPMC, 0),
	CFG_L1SS(0x8, L1SS_ALLE, 0),
	CFG_RMW(0, RC_L1SS_CTL1, L1SS_ALLE, 0),
};

const struct gs101_pcie_cfg_seq gs101_pcie_l1ss_modem_aus = {
	gs101_pcie_l1ss_modem_aus_ops, ARRAY_SIZE(gs101_pcie_l1ss_modem_aus_ops)
};

int gs101_pcie_cfg_run(const struct gs101_pcie_cfg_seq *seq, const struct gs101_pcie_cfg_io *io,
		       void *ctx, bool mit_ep, const u32 *basen)
{
	unsigned int i;
	u32 val, off;
	int ret;

	for (i = 0; i < seq->n; i++) {
		const struct gs101_pcie_cfg_op *op = &seq->ops[i];

		if (op->ep && !mit_ep)
			continue;
		off = op->off;
		if (op->basis != GS101_PCIE_CFG_FEST) {
			if (!basen || op->basis >= GS101_PCIE_CFG_BASEN || !basen[op->basis])
				return -ENXIO;
			off += basen[op->basis];
		}
		val = 0;
		if (!op->voll) {
			ret = io->rd(ctx, op->ep, off, &val);
			if (ret)
				return ret;
		}
		ret = io->wr(ctx, op->ep, off, (val & ~op->clr) | op->set);
		if (ret)
			return ret;
	}
	return 0;
}

bool gs101_pcie_l1ss_offsets_ok(u32 rc_exp, u32 rc_l1ss, u32 ep_exp, u32 ep_ltr, u32 ep_l1ss)
{
	return rc_exp == GS101_PCIE_RC_EXP_CAP && rc_l1ss == GS101_PCIE_RC_L1SS_CAP &&
	       ep_exp == GS101_PCIE_EP_EXP_CAP && ep_ltr == GS101_PCIE_EP_LTR_CAP &&
	       ep_l1ss == GS101_PCIE_EP_L1SS_CAP;
}

const char *gs101_pcie_pm_state_name(u32 pm)
{
	static const char * const names[] = {
		"L0", "L0s", "L1", "L2V", "L2", "L1.1", "L1.2",
	};

	pm &= 0x7;
	return pm < ARRAY_SIZE(names) ? names[pm] : "?";
}

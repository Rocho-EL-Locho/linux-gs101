// SPDX-License-Identifier: GPL-2.0-only
/*
 * gs101-PCIe, Kanal 1 (WLAN): Ausführer für die Registerabläufe aus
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
	return ltssm >= GS101_LTSSM_L0 && ltssm <= GS101_LTSSM_L1_IDLE;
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
	return ch == GS101_PCIE_WLAN_CH ? 0 : -ENODEV;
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

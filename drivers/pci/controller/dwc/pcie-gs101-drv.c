// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCIe-Controller des Google gs101 (Pixel 6), Kanal 1 (HSI2, „GEN4_1“,
 * Instanz 003) zum WLAN-Chip BCM4389: DesignWare-Glue. Baut beim Probe den
 * Link auf (x1 Gen2, INTx; ASPM L1/L1-Substates nur mit pcie_gs101.l1ss=1,
 * dann schaltet sie bcmdhd über pcie-gs101-exynos.c) und beim
 * Remove/Shutdown wieder ab.
 * Dazu Kanal 0 (HSI1, „GEN4_0“) zum Modem Exynos 5123 (Telefonie M.1): x2,
 * MSI, beim Probe nur der Root-Port; den Link schaltet Googles cpif über
 * exynos_pcie_poweron/poweroff. Unterschiede: struct gs101_pcie_kanal.
 * Reihenfolgen und Werte nach Googles pcie-exynos-rc.c (establish_link,
 * poweron, poweroff, setup_rc) und pcie-exynos-gs101-rc-cal.c; die PHY-
 * Abläufe stehen als Daten in pcie-gs101-cal.c. Phase C.1, Spec
 * docs/superpowers/specs/2026-10-14-pixel6-c1-pcie-link-design.md.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/exynos-pci-noti.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/string.h>

#include "pcie-gs101.h"

/* ELBI (Android pcie-exynos-rc.h) */
#define ELBI_IRQ0			0x000
#define ELBI_IRQ1			0x004
#define ELBI_IRQ2			0x008
#define ELBI_IRQ0_EN			0x010
#define ELBI_IRQ1_EN			0x014
#define ELBI_IRQ2_EN			0x018
#define  IRQ0_INTX			(BIT(14) | BIT(16) | BIT(18) | BIT(20))
#define  IRQ0_PM_TO_ACK			BIT(29)
#define  IRQ1_LINK_DOWN			BIT(10)
#define  IRQ2_MSI_RISING		BIT(17)
#define  IRQ2_CPL_TIMEOUT		BIT(24)
#define ELBI_APP_LTSSM_ENABLE		0x054
#define ELBI_DEVICE_TYPE		0x080
#define  DEVICE_TYPE_RC			0x4
#define ELBI_XMIT_PME_TURNOFF		0x118
#define ELBI_LINKDOWN_RST_CTRL_SEL	0x3a0
#define  LINKDOWN_RST_MANUAL		BIT(1)
#define ELBI_SOFT_RESET			0x3a4
#define  SOFT_PWR_RESET			BIT(1)
#define  SOFT_NON_STICKY_RESET		BIT(3)
#define ELBI_QCH_SEL			0x3a8
#define  QCH_GATING_ALL			GENMASK(11, 0)	/* PMU 11:8, APB 7:4, AXI 3:0 */
#define  L1_REQ_NAK_CONTROL_MASTER	BIT(4)	/* in ELBI_APP_REQ_EXIT_L1_MODE */
#define ELBI_MSTR_PEND_SEL_NAK		0x474
#define  NACK_ENABLE			BIT(0)
#define ELBI_DBI_L1_EXIT_DISABLE	0x1078
#define  DBI_L1_EXIT_DISABLE		BIT(0)
#define  HISTORY_BUFFER_ENABLE		0x3	/* in ELBI_STATE_HISTORY_CHECK */
#define  HISTORY_BUFFER_CONDITION_SEL	BIT(2)
#define ELBI_STATE_POWER_S		0xc04
#define ELBI_STATE_POWER_M		0xc08

/* PHY-Status nach phy_config (Android establish_link) */
#define PHY_PLL_LOCK			0x3f0
#define  PLL_LOCK			BIT(3)
#define PHY_CDR_LOCK			0xe0c
#define  CDR_LOCK			BIT(2)
#define PHY_OC_DONE			0xde8
#define  OC_DONE			GENMASK(3, 0)

/* DBI (Android setup_rc / establish_link) */
#define DBI_GEN3_RELATED_OFF		0x890
#define  GEN3_EQ_OFF			0x12000
#define DBI_AUX_CLK_FREQ_OFF		0xb40
#define  AUX_CLK_FREQ_26MHZ		0x1a
#define DBI_L1_SUBSTATES_OFF		0xb44	/* Android: Dauer L1.2/L1.2-Eintritt */
#define  L1_SUB_VAL			0xea
#define DBI_COHERENCY_CONTROL_3		0x8e8
#define  AXCACHE_KOHAERENT		0x10101010	/* Android set_iocc: AxCACHE[1] = 1 */
#define DBI2_BAR0_MASKE			0x100010	/* Android: „Disable BAR and Expansion ROM BAR“ */
#define DBI2_ROM_MASKE			0x100030
#define GS101_PCIE_DEVICE_ID		0xecec	/* Android: PCI_DEVICE_ID_EXYNOS, + Kanal */

/* SYSREG_HSI1 0x704 (DT: samsung,sysreg), Android PCIE_SYSREG_HSIX_SHARABLE_* */
#define SYSREG_SHARABLE			GENMASK(1, 0)

/* CMU_HSI2 CONTROLLER_OPTION (Bereich „cmu“ = 0x14400800) */
#define CMU_OSCCLK_AUTO_GATING		BIT(28)

/* PMU PCIE_PHY_CONTROL (DT: samsung,pmu-syscon, Offset 0x3ec4) */
#define PMU_PHY_BYPASS			BIT(0)		/* 0 = PHY isoliert */

#define GS101_PCIE_LOCK_TIMEOUT_US	10000		/* Android: 10000 × 1 µs */
#define GS101_PCIE_L0_TIMEOUT_US	48000		/* Android: MAX_TIMEOUT 4800 × 10 µs */
#define GS101_PCIE_L2_TIMEOUT_US	20000		/* Android: MAX_L2_TIMEOUT 2000 × 10 µs */

static const char * const gs101_pcie_state_name[] = {
	[GS101_PCIE_AUS] = "aus",
	[GS101_PCIE_AN] = "an",
};

/*
 * Notschalter: ohne ihn fasst der Treiber Kanal 0 nicht an. Zur Laufzeit
 * wirksam mit „echo 11920000.pcie > /sys/bus/platform/drivers/gs101-pcie/bind“.
 */
static bool gs101_pcie_mit_modem = true;
module_param_named(modem, gs101_pcie_mit_modem, bool, 0644);
MODULE_PARM_DESC(modem, "PCIe-Kanal 0 (Modem) in Betrieb nehmen (Vorgabe 1)");

static const struct gs101_pcie_kanal gs101_pcie_wlan = {
	.ch = GS101_PCIE_WLAN_CH,
	.debugfs = "pcie-gs101",
	.phys = {
		[GS101_PCIE_RG_ELBI] = GS101_PCIE_ELBI_PHYS,
		[GS101_PCIE_RG_PHY] = GS101_PCIE_PHY_PHYS,
		[GS101_PCIE_RG_IA] = GS101_PCIE_IA_PHYS,
	},
	.phy_config = &gs101_pcie_phy_config,
	.ia = &gs101_pcie_ia,
	.l1ss_ein = &gs101_pcie_l1ss_ein,
	.l1ss_aus = &gs101_pcie_l1ss_aus,
	.perst_ms = 20,			/* Android: EP_BCM_WIFI */
	.phy_isol = true,
};

static const struct gs101_pcie_kanal gs101_pcie_modem = {
	.ch = GS101_PCIE_MODEM_CH,
	.debugfs = "pcie-gs101-modem",
	.phys = {
		[GS101_PCIE_RG_ELBI] = GS101_PCIE0_ELBI_PHYS,
		[GS101_PCIE_RG_PHY] = GS101_PCIE0_PHY_PHYS,
		[GS101_PCIE_RG_IA] = GS101_PCIE0_IA_PHYS,
	},
	.phy_config = &gs101_pcie_phy_config_2l,
	.ia = &gs101_pcie_ia_ch0,
	.l1ss_ein = &gs101_pcie_l1ss_modem_ein,
	.l1ss_aus = &gs101_pcie_l1ss_modem_aus,
	.perst_ms = 18,
	.modem = true,
};

static u32 elbi_r(struct gs101_pcie *p, u32 off)
{
	return readl(p->base[GS101_PCIE_RG_ELBI] + off);
}

static void elbi_w(struct gs101_pcie *p, u32 off, u32 val)
{
	writel(val, p->base[GS101_PCIE_RG_ELBI] + off);
}

static void gs101_pcie_set_state(struct gs101_pcie *p, enum gs101_pcie_state s)
{
	unsigned long flags;

	guard(mutex)(&p->lock);
	/* kein Root-Port-Konfigzugriff überlappt den Wechsel (Wächter, pcie-gs101-exynos.c) */
	raw_spin_lock_irqsave(&p->cfg_lock, flags);
	WRITE_ONCE(p->state, s);
	raw_spin_unlock_irqrestore(&p->cfg_lock, flags);
}

/* OSCCLK-Auto-Gating in CMU_HSI2 (Android: aus während des Link-Aufbaus) */
static void gs101_pcie_osc_gating(struct gs101_pcie *p, bool on)
{
	u32 v;

	if (!p->cmu)	/* Android: nur Kanal 1 */
		return;
	v = readl(p->cmu);
	writel(on ? v | CMU_OSCCLK_AUTO_GATING : v & ~CMU_OSCCLK_AUTO_GATING, p->cmu);
}

/*
 * WL_REG_ON (Regler vpcie) getrennt vom Link (C.2): bcmdhd lässt die Firmware
 * bei „wlan0 down“ weiterlaufen („WiFi-Accel“) und schaltet nur den Link –
 * wie Samsungs exynos_pcie_pm_suspend, das WL_REG_ON nicht anfasst.
 */
int gs101_pcie_chip_power(struct gs101_pcie *p, bool on)
{
	int ret;

	if (on == p->chip_on || !p->vpcie)	/* das Modem versorgt cpif */
		return 0;
	ret = on ? regulator_enable(p->vpcie) : regulator_disable(p->vpcie);	/* an: 200 ms (DT) */
	if (!ret)
		p->chip_on = on;
	return ret;
}

/*
 * Wird dieser Link für L1ss aufgebaut? Fest für die Dauer des Links, weil
 * I/A-Sequenzer, LNKCAP und die L1SS-Fähigkeit des RC nur beim Aufbau gesetzt
 * werden. Voraussetzung ist die Kernel-Zeile „pcie_aspm=off“: sonst schaltet
 * der ASPM-Kern von 7.3 bei der Aufzählung L0s/L1 selbst ein (vor dem
 * Firmware-Download, Plan 3.3). Von hier aus lässt sich das nicht vorab
 * prüfen (pcie_aspm_support_enabled() ist für Module nicht exportiert); der
 * Wächter in pcie-gs101-exynos.c meldet es nach der Aufzählung.
 */
static bool gs101_pcie_l1ss_wahl(struct gs101_pcie *p)
{
	if (!gs101_pcie_l1ss_schalter())
		return false;
	if (!p->ia_ok) {
		dev_err(p->dev, "L1ss: I/A-Bereich oder -Takt fehlt im DT, bleibt aus\n");
		return false;
	}
	return true;
}

/* Schritte 1–4 (Spec 3.3): Regler, PHY-Isolation, Takte, OSCCLK-Gating */
static int gs101_pcie_power_on(struct gs101_pcie *p)
{
	bool chip_was_on = p->chip_on;
	int ret;

	/* Android exynos_pcie_rc_poweron (use-sicd): beschäftigt */
	exynos_update_ip_idle_status(p->idle_ip, EXYNOS_IDLE_IP_BESCHAEFTIGT);
	p->l1ss_link = gs101_pcie_l1ss_wahl(p);
	p->pci.l1ss_support = p->l1ss_link;	/* sonst löscht dw_pcie_setup_rc() die L1SS-Fähigkeit */
	ret = regulator_enable(p->vdd18);
	if (ret)
		goto err_idle;
	ret = regulator_enable(p->vdd085);
	if (ret)
		goto err_vdd18;
	ret = gs101_pcie_chip_power(p, true);	/* WL_REG_ON; schon an: nichts */
	if (ret)
		goto err_vdd085;
	ret = regmap_update_bits(p->pmu, p->pmu_off, PMU_PHY_BYPASS, PMU_PHY_BYPASS);
	if (ret)
		goto err_vpcie;
	ret = clk_bulk_prepare_enable(p->num_clks, p->clks);
	if (ret)
		goto err_isol;
	if (p->l1ss_link) {	/* vor dem ersten Zugriff auf den I/A-Block (core_up) */
		ret = clk_bulk_prepare_enable(p->num_ia_clks, p->ia_clks);
		if (ret)
			goto err_clks;
		p->ia_clk_on = true;
	}
	gs101_pcie_osc_gating(p, false);
	p->powered = true;
	return 0;

err_clks:
	clk_bulk_disable_unprepare(p->num_clks, p->clks);
err_isol:
	regmap_update_bits(p->pmu, p->pmu_off, PMU_PHY_BYPASS, 0);
err_vpcie:
	if (!chip_was_on)
		gs101_pcie_chip_power(p, false);
err_vdd085:
	regulator_disable(p->vdd085);
err_vdd18:
	regulator_disable(p->vdd18);
err_idle:
	exynos_update_ip_idle_status(p->idle_ip, EXYNOS_IDLE_IP_RUHEND);
	return ret;
}

/* Gegenstück zu gs101_pcie_power_on(), Schritte 4–5 von Link-Aus */
static void gs101_pcie_power_off(struct gs101_pcie *p)
{
	if (!p->powered)
		return;
	gs101_pcie_osc_gating(p, true);		/* Bootloader-Zustand */
	if (p->ia_clk_on) {
		clk_bulk_disable_unprepare(p->num_ia_clks, p->ia_clks);
		p->ia_clk_on = false;
	}
	clk_bulk_disable_unprepare(p->num_clks, p->clks);
	if (p->k->phy_isol)
		regmap_update_bits(p->pmu, p->pmu_off, PMU_PHY_BYPASS, 0);
	regulator_disable(p->vdd085);
	regulator_disable(p->vdd18);
	p->powered = false;
	/* Android exynos_pcie_rc_poweroff (use-sicd): ruhend */
	exynos_update_ip_idle_status(p->idle_ip, EXYNOS_IDLE_IP_RUHEND);
}

/* Schritte 5–10 (Spec 3.3): PHY, Resets, EQ aus, PERST# frei, ELBI */
static int gs101_pcie_core_up(struct gs101_pcie *p)
{
	void __iomem *phy = p->base[GS101_PCIE_RG_PHY];
	u32 v;
	int ret;

	gpiod_set_value_cansleep(p->perst, 1);
	/* LTSSM aus (überlebt evtl. einen Warmstart ohne .shutdown), Freigaben 0 */
	memset(p->irq_en, 0, sizeof(p->irq_en));
	ret = gs101_pcie_seq_run(p->base, &gs101_pcie_core_pre);
	if (!ret)
		ret = gs101_pcie_seq_run(p->base, &gs101_pcie_phy_pwrdn_clear);
	if (!ret)
		ret = gs101_pcie_seq_run(p->base, p->k->phy_config);
	/*
	 * Android exynos_pcie_rc_use_ia („Added for CDR Lock“), direkt nach
	 * phy_config: Hardware-Ablauf für den L1.2-Ausstieg. Nur mit L1ss –
	 * ohne den Schalter kein Zugriff auf den I/A-Block (Android: immer).
	 */
	if (!ret && p->l1ss_link)
		ret = gs101_pcie_seq_run(p->base, p->k->ia);
	if (ret)
		return ret;

	/* wie Android nur prüfen und melden */
	p->pll = !readl_poll_timeout(phy + PHY_PLL_LOCK, v, v & PLL_LOCK, 1,
				     GS101_PCIE_LOCK_TIMEOUT_US);
	p->cdr = !readl_poll_timeout(phy + PHY_CDR_LOCK, v, v & CDR_LOCK, 1,
				     GS101_PCIE_LOCK_TIMEOUT_US);
	p->oc = !readl_poll_timeout(phy + PHY_OC_DONE, v, (v & OC_DONE) == OC_DONE, 1,
				    GS101_PCIE_LOCK_TIMEOUT_US);
	if (!p->pll || !p->cdr || !p->oc)
		dev_warn(p->dev, "PHY: PLL-Lock %d, CDR-Lock %d, Kalibrierung %d\n",
			 p->pll, p->cdr, p->oc);

	v = elbi_r(p, ELBI_SOFT_RESET);
	elbi_w(p, ELBI_SOFT_RESET, v & ~SOFT_PWR_RESET);
	usleep_range(1000, 1100);
	elbi_w(p, ELBI_SOFT_RESET, v | SOFT_PWR_RESET);

	elbi_w(p, ELBI_DEVICE_TYPE, DEVICE_TYPE_RC);

	v = elbi_r(p, ELBI_SOFT_RESET) | SOFT_NON_STICKY_RESET;
	elbi_w(p, ELBI_SOFT_RESET, v);
	usleep_range(10, 12);
	elbi_w(p, ELBI_SOFT_RESET, v & ~SOFT_NON_STICKY_RESET);
	usleep_range(1000, 1100);
	elbi_w(p, ELBI_SOFT_RESET, v);

	dw_pcie_writel_dbi(&p->pci, DBI_GEN3_RELATED_OFF, GEN3_EQ_OFF);

	gpiod_set_value_cansleep(p->perst, 0);
	msleep(p->k->perst_ms);

	v = elbi_r(p, ELBI_APP_REQ_EXIT_L1_MODE);
	elbi_w(p, ELBI_APP_REQ_EXIT_L1_MODE, v | APP_REQ_EXIT_L1_MODE | L1_REQ_NAK_CONTROL_MASTER);
	elbi_w(p, ELBI_LINKDOWN_RST_CTRL_SEL, LINKDOWN_RST_MANUAL);
	elbi_w(p, ELBI_QCH_SEL, elbi_r(p, ELBI_QCH_SEL) & ~QCH_GATING_ALL);
	elbi_w(p, ELBI_MSTR_PEND_SEL_NAK, NACK_ENABLE);
	elbi_w(p, ELBI_DBI_L1_EXIT_DISABLE, DBI_L1_EXIT_DISABLE);
	return 0;
}

/* Schritt 11 (Spec 3.3), nach dw_pcie_setup_rc(): wie Android exynos_pcie_setup_rc */
static void gs101_pcie_rc_setup(struct gs101_pcie *p)
{
	struct dw_pcie *pci = &p->pci;
	u8 exp = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u8 pm = dw_pcie_find_capability(pci, PCI_CAP_ID_PM);
	u32 v;

	dw_pcie_dbi_ro_wr_en(pci);
	if (p->k->modem) {
		dw_pcie_writel_dbi(pci, DBI2_BAR0_MASKE, 0);
		dw_pcie_writel_dbi(pci, DBI2_ROM_MASKE, 0);
	}
	dw_pcie_writew_dbi(pci, PCI_VENDOR_ID, PCI_VENDOR_ID_SAMSUNG);
	dw_pcie_writew_dbi(pci, PCI_DEVICE_ID, GS101_PCIE_DEVICE_ID + p->k->ch);

	/*
	 * Ohne L1ss ohne ASPM-Unterstützung melden: 7.3 schaltet auf DT-Plattformen
	 * L0s/L1 sonst von selbst ein (pcie_aspm_override_default_link_state),
	 * L1SS blendet der DW-Kern ohnehin aus. Mit L1ss bleibt das ASPM-Feld wie
	 * bei Android so, wie die Hardware es meldet; der ASPM-Kern muss dann per
	 * „pcie_aspm=off“ still sein (gs101_pcie_l1ss_wahl).
	 */
	v = dw_pcie_readl_dbi(pci, exp + PCI_EXP_LNKCAP);
	v &= ~(PCI_EXP_LNKCAP_L1EL | PCI_EXP_LNKCAP_SLS);
	if (!p->l1ss_link)
		v &= ~PCI_EXP_LNKCAP_ASPMS;
	v |= FIELD_PREP(PCI_EXP_LNKCAP_L1EL, 7);	/* L1-Exit 64 µs */
	/* Android meldet immer Gen3; das Modem wechselt je Aufbau zwischen Gen1 und Gen3 */
	v |= p->k->modem ? PCI_EXP_LNKCAP_SLS_8_0GB : pci->max_link_speed;
	dw_pcie_writel_dbi(pci, exp + PCI_EXP_LNKCAP, v);

	dw_pcie_writel_dbi(pci, DBI_AUX_CLK_FREQ_OFF, AUX_CLK_FREQ_26MHZ);
	if (p->l1ss_link)
		dw_pcie_writel_dbi(pci, DBI_L1_SUBSTATES_OFF, L1_SUB_VAL);
	if (pm)
		dw_pcie_writel_dbi(pci, pm + PCI_PM_CTRL, 0);

	v = dw_pcie_readl_dbi(pci, exp + PCI_EXP_LNKCTL2);
	v = (v & ~PCI_EXP_LNKCTL2_TLS) | pci->max_link_speed;
	dw_pcie_writel_dbi(pci, exp + PCI_EXP_LNKCTL2, v);
	dw_pcie_dbi_ro_wr_dis(pci);

	/* Android exynos_pcie_rc_set_iocc, direkt nach setup_rc */
	if (p->sysreg) {
		dw_pcie_writel_dbi(pci, DBI_COHERENCY_CONTROL_3, AXCACHE_KOHAERENT);
		regmap_update_bits(p->sysreg, p->sysreg_off, SYSREG_SHARABLE, SYSREG_SHARABLE);
	}
}

static u32 gs101_pcie_ltssm(struct gs101_pcie *p)
{
	return elbi_r(p, ELBI_RDLH_LINKUP) & GS101_LTSSM_MASK;
}

static bool gs101_pcie_link_up(struct dw_pcie *pci)
{
	struct gs101_pcie *p = to_gs101_pcie(pci);

	return p->powered && gs101_pcie_ltssm_up(gs101_pcie_ltssm(p));
}

/* Schritte 11–13 (Spec 3.3): LTSSM an, auf L0 warten, sonst bis zu 10 Versuche */
static int gs101_pcie_start_link(struct dw_pcie *pci)
{
	struct gs101_pcie *p = to_gs101_pcie(pci);
	u8 exp = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	unsigned int tries = 0;
	u32 ltssm, speed;
	int ret;

	for (;;) {
		tries++;
		speed = 0;
		gs101_pcie_rc_setup(p);
		elbi_w(p, ELBI_APP_LTSSM_ENABLE, 1);
		ret = readl_poll_timeout(p->base[GS101_PCIE_RG_ELBI] + ELBI_RDLH_LINKUP, ltssm,
					 (ltssm & GS101_LTSSM_MASK) == GS101_LTSSM_L0, 10,
					 GS101_PCIE_L0_TIMEOUT_US);
		ltssm &= GS101_LTSSM_MASK;
		if (!ret) {
			usleep_range(2800, 3000);	/* Android: Wechsel auf die Zielgeschwindigkeit */
			speed = dw_pcie_readw_dbi(pci, exp + PCI_EXP_LNKSTA) & PCI_EXP_LNKSTA_CLS;
		}
		p->last_ltssm = ltssm;
		p->last_speed = speed;

		switch (gs101_pcie_next_step(ltssm, speed, pci->max_link_speed, tries)) {
		case GS101_PCIE_NEXT_UP:
			p->tries_last = tries;
			p->bringups++;
			/*
			 * Mit bcmdhd-Runtime-PM kommt der Link nach jedem
			 * Leerlauf neu hoch: nur Auffälliges melden, der Rest
			 * steht in debugfs (status).
			 */
			if (tries > 1)
				dev_info(p->dev, "Link oben: Gen%u nach %u Versuchen, PLL %d CDR %d OC %d\n",
					 speed, tries, p->pll, p->cdr, p->oc);
			else
				dev_dbg(p->dev, "Link oben: Gen%u, PLL %d CDR %d OC %d\n",
					speed, p->pll, p->cdr, p->oc);
			return 0;
		case GS101_PCIE_NEXT_GIVE_UP:
			p->tries_last = tries;
			dev_err(p->dev, "kein Link nach %u Versuchen (LTSSM 0x%02x %s)\n",
				tries, ltssm, gs101_pcie_ltssm_name(ltssm));
			return -ETIMEDOUT;
		case GS101_PCIE_NEXT_RETRY:
			break;
		}

		p->failed_tries++;
		dev_warn(p->dev, "Versuch %u: LTSSM 0x%02x %s, Gen%u – PHY neu\n",
			 tries, ltssm, gs101_pcie_ltssm_name(ltssm), speed);
		gpiod_set_value_cansleep(p->perst, 1);
		elbi_w(p, ELBI_APP_LTSSM_ENABLE, 0);
		clk_bulk_disable(p->num_clks, p->clks);
		ret = clk_bulk_enable(p->num_clks, p->clks);
		if (!ret)
			ret = gs101_pcie_core_up(p);
		if (!ret)
			ret = dw_pcie_setup_rc(&pci->pp);
		if (ret)
			return ret;
	}
}

/* Android send_pme_turn_off: Endgerät in L2/L3 Ready, begrenzt warten */
static void gs101_pcie_pme_turn_off(struct gs101_pcie *p)
{
	u32 v;

	elbi_w(p, ELBI_APP_REQ_EXIT_L1, 1);
	v = elbi_r(p, ELBI_APP_REQ_EXIT_L1_MODE);
	elbi_w(p, ELBI_APP_REQ_EXIT_L1_MODE,
	       (v & ~APP_REQ_EXIT_L1_MODE) | L1_REQ_NAK_CONTROL_MASTER);
	elbi_w(p, ELBI_XMIT_PME_TURNOFF, 1);
	if (readl_poll_timeout(p->base[GS101_PCIE_RG_ELBI] + ELBI_IRQ0, v, v & IRQ0_PM_TO_ACK,
			       10, GS101_PCIE_L2_TIMEOUT_US))
		dev_warn(p->dev, "kein PME_TO_Ack vom Endgerät\n");
	elbi_w(p, ELBI_XMIT_PME_TURNOFF, 0);
	if (readl_poll_timeout(p->base[GS101_PCIE_RG_ELBI] + ELBI_RDLH_LINKUP, v,
			       (v & GS101_LTSSM_MASK) == 0x15 /* L2_IDLE */, 10,
			       GS101_PCIE_L2_TIMEOUT_US))
		dev_warn(p->dev, "kein L2_IDLE (LTSSM 0x%02x)\n", v & GS101_LTSSM_MASK);
}

/*
 * Android exynos_pcie_set_ready_cto_recovery: nach einer Störung (Link-Abbruch,
 * Completion-Timeout) das Endgerät in den Reset und das Training anhalten. Den
 * Rest räumt gs101_pcie_link_off() vor dem nächsten Aufbau ab.
 */
void gs101_pcie_abschuetteln(struct gs101_pcie *p)
{
	gpiod_set_value_cansleep(p->perst, 1);
	if (p->powered)
		elbi_w(p, ELBI_APP_LTSSM_ENABLE, 0);
}

/* Für cpif bei einer Störung (Android exynos_pcie_rc_register_dump, gekürzt) */
void gs101_pcie_melden(struct gs101_pcie *p)
{
	struct dw_pcie *pci = &p->pci;
	u8 exp;

	if (!p->powered) {
		dev_info(p->dev, "Zustand: Link aus, PHY stromlos\n");
		return;
	}
	exp = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	dev_info(p->dev, "Zustand: %s, LTSSM 0x%02x %s, LNKSTA 0x%04x, IRQ0–2 0x%08x 0x%08x 0x%08x\n",
		 gs101_pcie_state_name[READ_ONCE(p->state)], gs101_pcie_ltssm(p),
		 gs101_pcie_ltssm_name(gs101_pcie_ltssm(p)),
		 dw_pcie_readw_dbi(pci, exp + PCI_EXP_LNKSTA),
		 elbi_r(p, ELBI_IRQ0), elbi_r(p, ELBI_IRQ1), elbi_r(p, ELBI_IRQ2));
}

/* Link-Aus (Spec 3.4); auch bei endgültigem Scheitern und beim Shutdown */
void gs101_pcie_link_off(struct gs101_pcie *p)
{
	u32 v;

	if (!p->powered) {
		gs101_pcie_set_state(p, GS101_PCIE_AUS);
		return;
	}
	/* erst die Freigaben, dann der Zustand: sonst meldete der Handler IRQ_NONE */
	memset(p->irq_en, 0, sizeof(p->irq_en));
	elbi_w(p, ELBI_IRQ0_EN, 0);
	elbi_w(p, ELBI_IRQ1_EN, 0);
	elbi_w(p, ELBI_IRQ2_EN, 0);
	synchronize_irq(p->irq);
	gs101_pcie_set_state(p, GS101_PCIE_AUS);

	v = gs101_pcie_ltssm(p);
	if (v >= GS101_LTSSM_RCVRY_LOCK && v <= GS101_LTSSM_L1_IDLE)
		gs101_pcie_pme_turn_off(p);

	/* die L1ss-Register sind mit dem Link weg; bcmdhd schaltet nach dem Aufbau neu ein */
	p->l1ss_an = false;
	p->l1ss_fremd = false;
	if (p->l1ss_link)	/* Android poweroff: „Disable history buffer“ */
		elbi_w(p, ELBI_STATE_HISTORY_CHECK,
		       elbi_r(p, ELBI_STATE_HISTORY_CHECK) & ~HISTORY_BUFFER_ENABLE);

	gpiod_set_value_cansleep(p->perst, 1);
	elbi_w(p, ELBI_APP_LTSSM_ENABLE, 0);
	v = elbi_r(p, ELBI_SOFT_RESET);
	elbi_w(p, ELBI_SOFT_RESET, v & ~SOFT_PWR_RESET);
	udelay(20);
	elbi_w(p, ELBI_SOFT_RESET, v | SOFT_PWR_RESET);

	gs101_pcie_seq_run(p->base, &gs101_pcie_phy_pwrdn);
	gs101_pcie_power_off(p);
}

/* Link und Chip aus: Remove, Shutdown, gescheiterter Probe */
static void gs101_pcie_all_off(struct gs101_pcie *p)
{
	gs101_pcie_link_off(p);
	gs101_pcie_chip_power(p, false);
}

static irqreturn_t gs101_pcie_irq(int irq, void *data);

static int gs101_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct gs101_pcie *p = to_gs101_pcie(to_dw_pcie_from_pp(pp));
	int ret;

	ret = gs101_pcie_power_on(p);
	if (ret)
		return dev_err_probe(p->dev, ret, "Einschalten fehlgeschlagen\n");
	if (p->k->modem) {
		/*
		 * Das Modem ist noch aus: wie Androids Probe (resumed_phydown)
		 * nur Takte an, Freigaben 0, PHY abgeschaltet. PERST# bleibt
		 * gesetzt, die DBI-Register gehen auch so.
		 */
		memset(p->irq_en, 0, sizeof(p->irq_en));
		ret = gs101_pcie_seq_run(p->base, &gs101_pcie_core_pre);
		if (!ret)
			ret = gs101_pcie_seq_run(p->base, &gs101_pcie_phy_pwrdn);
	} else {
		ret = gs101_pcie_core_up(p);
	}
	if (ret) {
		gs101_pcie_all_off(p);
		return dev_err_probe(p->dev, ret, "PHY/Controller-Init fehlgeschlagen\n");
	}
	/*
	 * Erst jetzt anfordern: core_up hat die ELBI-Freigaben gelöscht, die
	 * Leitung ist ruhig. Vorher könnte ein vom Bootloader hinterlassener
	 * Pegel während der 200 ms WL_REG_ON-Verzögerung als unbehandelt gelten.
	 */
	if (!p->irq_requested) {
		ret = devm_request_irq(p->dev, p->irq, gs101_pcie_irq, IRQF_SHARED,
				       "gs101-pcie", p);
		if (ret) {
			gs101_pcie_all_off(p);
			return dev_err_probe(p->dev, ret, "IRQ %d\n", p->irq);
		}
		p->irq_requested = true;
	}
	return 0;
}

/* Schritt 14 (Spec 3.3): nach der Aufzählung */
static void gs101_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct gs101_pcie *p = to_gs101_pcie(to_dw_pcie_from_pp(pp));

	/* Android poweron nach establish_link: Verlaufspuffer (LTSSM, L1sub, D-Zustand) an */
	if (p->l1ss_link) {
		elbi_w(p, ELBI_STATE_HISTORY_CHECK,
		       elbi_r(p, ELBI_STATE_HISTORY_CHECK) & ~HISTORY_BUFFER_CONDITION_SEL);
		elbi_w(p, ELBI_STATE_POWER_S, 0xffffffff);
		elbi_w(p, ELBI_STATE_POWER_M, 0xffffffff);
		elbi_w(p, ELBI_STATE_HISTORY_CHECK,
		       elbi_r(p, ELBI_STATE_HISTORY_CHECK) | HISTORY_BUFFER_ENABLE);
	}
	gs101_pcie_osc_gating(p, true);
	/*
	 * Erst alte Statusbits quittieren (ELBI überlebt das Aus, z. B. ein
	 * Link-Abbruch vom letzten unbind), dann „an“, dann freigeben: Sonst
	 * stünde die Pegel-SPI sofort an, während der Handler noch IRQ_NONE
	 * meldet (Review C.1).
	 */
	elbi_w(p, ELBI_IRQ0, elbi_r(p, ELBI_IRQ0));
	elbi_w(p, ELBI_IRQ1, elbi_r(p, ELBI_IRQ1));
	elbi_w(p, ELBI_IRQ2, elbi_r(p, ELBI_IRQ2));
	p->irq_en[0] = elbi_r(p, ELBI_IRQ0_EN) | (p->k->modem ? 0 : IRQ0_INTX);
	p->irq_en[1] = elbi_r(p, ELBI_IRQ1_EN) | IRQ1_LINK_DOWN;
	p->irq_en[2] = elbi_r(p, ELBI_IRQ2_EN) | IRQ2_CPL_TIMEOUT |
		       (p->k->modem ? IRQ2_MSI_RISING : 0);
	gs101_pcie_set_state(p, GS101_PCIE_AN);
	elbi_w(p, ELBI_IRQ0_EN, p->irq_en[0]);
	elbi_w(p, ELBI_IRQ1_EN, p->irq_en[1]);
	elbi_w(p, ELBI_IRQ2_EN, p->irq_en[2]);
}

/*
 * C.2: Aufbau ohne dw_pcie_host_init() (keine devm-Neuzuteilung) für
 * exynos_pcie_pm_resume(): wie Samsungs exynos_pcie_rc_poweron.
 */
int gs101_pcie_bring_up(struct gs101_pcie *p)
{
	int ret;

	ret = gs101_pcie_power_on(p);
	if (ret)
		return ret;
	ret = gs101_pcie_core_up(p);
	if (!ret)
		ret = dw_pcie_setup_rc(&p->pci.pp);
	if (!ret)
		ret = gs101_pcie_start_link(&p->pci);
	if (ret) {
		gs101_pcie_link_off(p);
		return ret;
	}
	gs101_pcie_host_post_init(&p->pci.pp);
	return 0;
}

/* Modem: Root-Port ist aufgezählt, bis cpif den Link verlangt, alles aus */
static void gs101_pcie_modem_post_init(struct dw_pcie_rp *pp)
{
	struct gs101_pcie *p = to_gs101_pcie(to_dw_pcie_from_pp(pp));

	gs101_pcie_rp_sichern(p);
	gs101_pcie_link_off(p);
}

static void gs101_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	gs101_pcie_all_off(to_gs101_pcie(to_dw_pcie_from_pp(pp)));
}

/* kein MSI in C.1 (Android: use-msi = "false"); INTx über interrupt-map */
static int gs101_pcie_msi_init(struct dw_pcie_rp *pp)
{
	return 0;
}

static const struct dw_pcie_host_ops gs101_pcie_host_ops = {
	.init = gs101_pcie_host_init,
	.deinit = gs101_pcie_host_deinit,
	.post_init = gs101_pcie_host_post_init,
	.msi_init = gs101_pcie_msi_init,
};

static const struct dw_pcie_ops gs101_pcie_dw_ops = {
	.link_up = gs101_pcie_link_up,
	.start_link = gs101_pcie_start_link,
};

/*
 * Modem: MSI über den Empfänger im DesignWare-Kern (iMSI-RX). Seine Leitung
 * ist dieselbe SPI wie ELBI – der eigene Handler verteilt die MSI, deshalb
 * meldet der Probe dem Kern keine MSI-Leitung (pp.msi_irq[0] < 0).
 */
static const struct dw_pcie_host_ops gs101_pcie_modem_host_ops = {
	.init = gs101_pcie_host_init,
	.deinit = gs101_pcie_host_deinit,
	.post_init = gs101_pcie_modem_post_init,
};

/*
 * Beim Probe kein Training, nur Androids exynos_pcie_setup_rc vor der
 * Aufzählung: Es blendet BAR0 und ROM des Root-Ports aus, die sonst den Anfang
 * des Speicherfensters belegten (dort liegt bei Android BAR0 des Modems).
 */
static int gs101_pcie_modem_start_link(struct dw_pcie *pci)
{
	gs101_pcie_rc_setup(to_gs101_pcie(pci));
	return 0;
}

static const struct dw_pcie_ops gs101_pcie_modem_dw_ops = {
	.link_up = gs101_pcie_link_up,
	.start_link = gs101_pcie_modem_start_link,
};

/*
 * Android exynos_pcie_msi_post_process: Die ELBI-Leitung meldet nur die
 * steigende Flanke. Kommt während des Abarbeitens eine weitere MSI, bliebe sie
 * liegen; kurz alles sperren und wieder freigeben erzeugt eine neue Flanke.
 */
static void gs101_pcie_msi(struct gs101_pcie *p)
{
	struct dw_pcie_rp *pp = &p->pci.pp;
	u32 ctrl;

	p->msis++;
	dw_handle_msi_irq(pp);
	guard(raw_spinlock)(&pp->lock);
	for (ctrl = 0; ctrl < pp->num_vectors / MAX_MSI_IRQS_PER_CTRL; ctrl++) {
		dw_pcie_writel_dbi(&p->pci, PCIE_MSI_INTR0_MASK + ctrl * MSI_REG_CTRL_BLOCK_SIZE,
				   ~0);
		dw_pcie_writel_dbi(&p->pci, PCIE_MSI_INTR0_MASK + ctrl * MSI_REG_CTRL_BLOCK_SIZE,
				   pp->irq_mask[ctrl]);
	}
}

/*
 * Geteilt mit dem INTx des Endgeräts und den Root-Port-Diensten (PME, AER,
 * bwctrl) auf derselben SPI. Quittiert wie Android alle ELBI-Statusbits,
 * meldet aber nur bei gesetzten UND freigegebenen Bits IRQ_HANDLED (IRQ2
 * steht dauerhaft auf 0x30000000) – sonst erkennte Linux eine hängende
 * Leitung nie (Review C.1). Keine automatische Rettung in C.1: Link-Abbruch
 * einmal melden, dann seine Freigabe abschalten.
 */
static irqreturn_t gs101_pcie_irq(int irq, void *data)
{
	struct gs101_pcie *p = data;
	u32 st[3];

	if (READ_ONCE(p->state) != GS101_PCIE_AN)
		return IRQ_NONE;
	st[0] = elbi_r(p, ELBI_IRQ0);
	st[1] = elbi_r(p, ELBI_IRQ1);
	st[2] = elbi_r(p, ELBI_IRQ2);
	elbi_w(p, ELBI_IRQ0, st[0]);
	elbi_w(p, ELBI_IRQ1, st[1]);
	elbi_w(p, ELBI_IRQ2, st[2]);
	if (!gs101_pcie_irq_owned(st, p->irq_en))
		return IRQ_NONE;

	if (st[2] & p->irq_en[2] & IRQ2_MSI_RISING)
		gs101_pcie_msi(p);
	if (st[1] & p->irq_en[1] & IRQ1_LINK_DOWN) {
		p->link_downs++;
		p->irq_en[1] &= ~IRQ1_LINK_DOWN;
		elbi_w(p, ELBI_IRQ1_EN, p->irq_en[1]);
		dev_err(p->dev, "Link-Abbruch (IRQ0 0x%08x IRQ1 0x%08x IRQ2 0x%08x), Meldung abgeschaltet\n",
			st[0], st[1], st[2]);
		gs101_pcie_event_raise(p, EXYNOS_PCIE_EVENT_LINKDOWN);
	}
	if (st[2] & p->irq_en[2] & IRQ2_CPL_TIMEOUT) {
		p->cpl_timeouts++;
		dev_err_ratelimited(p->dev, "Completion-Timeout (IRQ2 0x%08x)\n", st[2]);
		gs101_pcie_event_raise(p, EXYNOS_PCIE_EVENT_CPL_TIMEOUT);
	}
	return IRQ_HANDLED;
}

static void gs101_pcie_dump(struct seq_file *s, const char *name, void __iomem *base,
			    u32 from, u32 to)
{
	u32 off;

	for (off = from; off <= to; off += 4)
		seq_printf(s, "%-6s +0x%04X = 0x%08X\n", name, off, readl(base + off));
}

static int gs101_pcie_status_show(struct seq_file *s, void *data)
{
	struct gs101_pcie *p = s->private;

	guard(mutex)(&p->lock);
	seq_printf(s, "Zustand        %s\n", gs101_pcie_state_name[p->state]);
	if (p->state == GS101_PCIE_AN) {
		u32 ltssm = gs101_pcie_ltssm(p);

		seq_printf(s, "LTSSM          0x%02x %s\n", ltssm, gs101_pcie_ltssm_name(ltssm));
	}
	seq_printf(s, "Link-Aufbauten %u\n", p->bringups);
	seq_printf(s, "PHY-Aus nach Schlaf %u\n", p->phydowns);
	seq_printf(s, "Versuche zuletzt %u, gescheitert insgesamt %u\n",
		   p->tries_last, p->failed_tries);
	seq_printf(s, "letzter Versuch LTSSM 0x%02x %s, Gen%u\n", p->last_ltssm,
		   gs101_pcie_ltssm_name(p->last_ltssm), p->last_speed);
	seq_printf(s, "PHY            PLL-Lock %d, CDR-Lock %d, Kalibrierung %d\n",
		   p->pll, p->cdr, p->oc);
	seq_printf(s, "Link-Abbrüche  %u\n", p->link_downs);
	seq_printf(s, "CPL-Timeouts   %u\n", p->cpl_timeouts);
	if (p->k->modem)
		seq_printf(s, "MSI            %u\nStörung        %s%s\n", p->msis,
			   p->linkdown ? "Link-Abbruch " : "", p->cto ? "CPL-Timeout" : "");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs101_pcie_status);

static int gs101_pcie_regs_show(struct seq_file *s, void *data)
{
	struct gs101_pcie *p = s->private;

	guard(mutex)(&p->lock);
	if (p->state != GS101_PCIE_AN) {
		seq_printf(s, "# %s: nicht gelesen\n", gs101_pcie_state_name[p->state]);
		return 0;
	}
	gs101_pcie_dump(s, "ELBI", p->base[GS101_PCIE_RG_ELBI], 0x000, 0x018);
	gs101_pcie_dump(s, "ELBI", p->base[GS101_PCIE_RG_ELBI], 0x054, 0x054);
	gs101_pcie_dump(s, "ELBI", p->base[GS101_PCIE_RG_ELBI], 0x080, 0x080);
	gs101_pcie_dump(s, "ELBI", p->base[GS101_PCIE_RG_ELBI], 0x2c8, 0x2c8);
	gs101_pcie_dump(s, "ELBI", p->base[GS101_PCIE_RG_ELBI], 0x3a0, 0x3bc);
	gs101_pcie_dump(s, "PCS", p->base[GS101_PCIE_RG_PCS], 0x000, 0x00c);
	gs101_pcie_dump(s, "PCS", p->base[GS101_PCIE_RG_PCS], 0x150, 0x170);
	gs101_pcie_dump(s, "PHY", p->base[GS101_PCIE_RG_PHY], PHY_PLL_LOCK, PHY_PLL_LOCK);
	gs101_pcie_dump(s, "PHY", p->base[GS101_PCIE_RG_PHY], PHY_OC_DONE, PHY_OC_DONE);
	gs101_pcie_dump(s, "PHY", p->base[GS101_PCIE_RG_PHY], PHY_CDR_LOCK, PHY_CDR_LOCK);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs101_pcie_regs);

static void gs101_pcie_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static int gs101_pcie_probe(struct platform_device *pdev)
{
	static const char * const rg_names[GS101_PCIE_RG_COUNT] = {
		[GS101_PCIE_RG_ELBI] = "elbi",
		[GS101_PCIE_RG_PHY] = "phy",
		[GS101_PCIE_RG_PCS] = "pcs",
		[GS101_PCIE_RG_IA] = "ia",
	};
	struct device *dev = &pdev->dev;
	struct resource *res;
	const struct gs101_pcie_kanal *k = of_device_get_match_data(dev);
	struct gs101_pcie *p;
	unsigned int i;
	int ret;

	if (k->modem && !gs101_pcie_mit_modem) {
		dev_info(dev, "Kanal 0 (Modem) abgeschaltet (pcie_gs101.modem=0)\n");
		return -ENODEV;
	}
	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;
	p->k = k;
	p->idle_ip = -1;
	p->pci.dev = dev;
	p->pci.ops = p->k->modem ? &gs101_pcie_modem_dw_ops : &gs101_pcie_dw_ops;
	p->pci.pp.ops = p->k->modem ? &gs101_pcie_modem_host_ops : &gs101_pcie_host_ops;
	if (p->k->modem)
		p->pci.pp.msi_irq[0] = -ENXIO;	/* s. gs101_pcie_modem_host_ops */
	ret = devm_mutex_init(dev, &p->lock);
	if (ret)
		return ret;

	p->ia_ok = true;
	for (i = 0; i < GS101_PCIE_RG_COUNT; i++) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, rg_names[i]);
		/* I/A fehlt in einem älteren DT: Treiber läuft, nur L1ss nicht */
		if (!res && i == GS101_PCIE_RG_IA) {
			p->ia_ok = false;
			continue;
		}
		/* der I/A-Ablauf bekommt die Basen des Kanals als feste Werte */
		if (res && p->k->phys[i] && res->start != p->k->phys[i])
			p->ia_ok = false;
		p->base[i] = devm_platform_ioremap_resource_byname(pdev, rg_names[i]);
		if (IS_ERR(p->base[i]))
			return PTR_ERR(p->base[i]);
	}
	/* sonst fordert dw_pcie_get_resources() „elbi“ ein zweites Mal an (-EBUSY) */
	p->pci.elbi_base = p->base[GS101_PCIE_RG_ELBI];
	/* nur ein Wort in CMU_HSI2, die der Takttreiber schon belegt: nicht anfordern */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "cmu");
	if (!res && !p->k->modem)
		return dev_err_probe(dev, -EINVAL, "Bereich „cmu“ fehlt\n");
	if (res) {
		p->cmu = devm_ioremap(dev, res->start, resource_size(res));
		if (!p->cmu)
			return -ENOMEM;
	}
	if (p->k->modem) {
		p->sysreg = syscon_regmap_lookup_by_phandle_args(dev->of_node, "samsung,sysreg",
								 1, &p->sysreg_off);
		if (IS_ERR(p->sysreg))
			return dev_err_probe(dev, PTR_ERR(p->sysreg), "SYSREG fehlt\n");
	}

	p->pmu = syscon_regmap_lookup_by_phandle_args(dev->of_node, "samsung,pmu-syscon",
						      1, &p->pmu_off);
	if (IS_ERR(p->pmu))
		return dev_err_probe(dev, PTR_ERR(p->pmu), "PMU fehlt\n");

	p->num_clks = devm_clk_bulk_get_all(dev, &p->clks);
	if (p->num_clks < 0)
		return dev_err_probe(dev, p->num_clks, "Takte fehlen\n");
	/*
	 * Die Takte des I/A-Blocks stehen im DT am Ende (Namen „ia…“) und
	 * laufen nur an einem Link mit L1ss – ohne den Schalter bleibt die
	 * Taktliste, wie sie war.
	 */
	while (p->num_clks > 0 && p->clks[p->num_clks - 1].id &&
	       str_has_prefix(p->clks[p->num_clks - 1].id, "ia")) {
		p->num_clks--;
		p->num_ia_clks++;
	}
	p->ia_clks = p->clks + p->num_clks;
	if (!p->num_ia_clks)
		p->ia_ok = false;

	p->vdd18 = devm_regulator_get(dev, "vdd18");
	if (IS_ERR(p->vdd18))
		return dev_err_probe(dev, PTR_ERR(p->vdd18), "vdd18 fehlt\n");
	p->vdd085 = devm_regulator_get(dev, "vdd085");
	if (IS_ERR(p->vdd085))
		return dev_err_probe(dev, PTR_ERR(p->vdd085), "vdd085 fehlt\n");
	if (!p->k->modem) {
		p->vpcie = devm_regulator_get(dev, "vpcie");
		if (IS_ERR(p->vpcie))
			return dev_err_probe(dev, PTR_ERR(p->vpcie), "vpcie (WL_REG_ON) fehlt\n");
	}

	p->perst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);	/* PERST# gesetzt */
	if (IS_ERR(p->perst))
		return dev_err_probe(dev, PTR_ERR(p->perst), "PERST# fehlt\n");

	p->irq = platform_get_irq(pdev, 0);	/* angefordert in gs101_pcie_host_init() */
	if (p->irq < 0)
		return p->irq;

	platform_set_drvdata(pdev, p);

	p->debugfs = debugfs_create_dir(p->k->debugfs, NULL);
	debugfs_create_file("status", 0444, p->debugfs, p, &gs101_pcie_status_fops);
	debugfs_create_file("regs", 0400, p->debugfs, p, &gs101_pcie_regs_fops);
	ret = devm_add_action_or_reset(dev, gs101_pcie_debugfs_remove, p->debugfs);
	if (ret)
		return ret;

	/*
	 * Android exynos_pcie_rc_probe: mit use-sicd = "true" ein idle-ip,
	 * gleich ruhend; beschäftigt, solange der Link versorgt ist.
	 */
	if (of_property_match_string(dev->of_node, "use-sicd", "true") == 0) {
		p->idle_ip = exynos_get_idle_ip_index(dev_name(dev));
		exynos_update_ip_idle_status(p->idle_ip, EXYNOS_IDLE_IP_RUHEND);
	}

	ret = gs101_pcie_compat_init(p);
	if (ret)
		return ret;
	ret = dw_pcie_host_init(&p->pci.pp);
	if (ret)
		return dev_err_probe(dev, ret, "Host-Init fehlgeschlagen\n");
	gs101_pcie_compat_attach(p);
	return 0;
}

static void gs101_pcie_remove(struct platform_device *pdev)
{
	struct gs101_pcie *p = platform_get_drvdata(pdev);

	gs101_pcie_compat_detach(p);
	dw_pcie_host_deinit(&p->pci.pp);	/* ruft gs101_pcie_host_deinit() */
	gs101_pcie_compat_release(p);	/* erst jetzt: IRQ ist still, keine neue Ereignis-Arbeit */
}

/* vor Neustart/Ausschalten: Chip aus, PHY isoliert (Bootloader-Ausgangszustand) */
static void gs101_pcie_shutdown(struct platform_device *pdev)
{
	struct gs101_pcie *p = platform_get_drvdata(pdev);

	if (p)
		gs101_pcie_all_off(p);
}

static const struct of_device_id gs101_pcie_of_match[] = {
	{ .compatible = "google,gs101-pcie", .data = &gs101_pcie_wlan },
	{ .compatible = "google,gs101-pcie-modem", .data = &gs101_pcie_modem },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_pcie_of_match);

/*
 * Android exynos_pcie_rc_suspend_noirq: mit Link aus die PHY isolieren. Bei
 * uns nach gs101_pcie_power_off() schon so; nach resumed_phydown steht sie wie
 * bei Android auf Bypass und wird hier wieder isoliert. Ein Link, der noch
 * oben ist (kein Abonnent hat ihn abgeschaltet), bleibt wie bei Android
 * unberührt.
 */
static int gs101_pcie_suspend_noirq(struct device *dev)
{
	struct gs101_pcie *p = dev_get_drvdata(dev);

	if (READ_ONCE(p->state) != GS101_PCIE_AN && !p->powered)
		regmap_update_bits(p->pmu, p->pmu_off, PMU_PHY_BYPASS, 0);
	return 0;
}

/*
 * Android exynos_pcie_rc_resumed_phydown (resume_noirq bei Link aus): nach dem
 * Systemschlaf steht die PHY im Reset-Zustand des Blocks, nicht im
 * abgeschalteten. Takte an, Interrupt-Freigaben 0, Bypass, OSCCLK-Gating aus,
 * CAL phy_all_pwrdn, Takte aus. Das Gating bleibt wie bei Android aus, bis der
 * Link aufgebaut wird; den Bypass nimmt .complete wieder zurück.
 * TCXO_BUF_CTRL (PMU 0x3C10) prüft Android hier und setzt fehlende Bits
 * (Maske 0x40C, pcie-exynos-rc.c:2692-2702); gelesen 2026-11-24: 0xf0f.
 */
#define PMU_TCXO_BUF_CTRL		0x3c10
#define PMU_TCXO_CHECK_MASK		0x40c

static int gs101_pcie_resume_noirq(struct device *dev)
{
	struct gs101_pcie *p = dev_get_drvdata(dev);
	unsigned int tcxo;

	if (READ_ONCE(p->state) == GS101_PCIE_AN || p->powered)
		return 0;
	if (p->k->modem && !p->schienen)	/* Modem aus: PHY ohne Strom, nichts abzuschalten */
		return 0;
	if (clk_bulk_prepare_enable(p->num_clks, p->clks)) {
		dev_warn(dev, "resumed_phydown: Takte nicht an\n");
		return 0;
	}
	elbi_w(p, ELBI_IRQ0_EN, 0);
	elbi_w(p, ELBI_IRQ1_EN, 0);
	elbi_w(p, ELBI_IRQ2_EN, 0);
	regmap_update_bits(p->pmu, p->pmu_off, PMU_PHY_BYPASS, PMU_PHY_BYPASS);
	if (p->cmu && !regmap_read(p->pmu, PMU_TCXO_BUF_CTRL, &tcxo) &&
	    (tcxo & PMU_TCXO_CHECK_MASK) != PMU_TCXO_CHECK_MASK) {
		dev_err(dev, "PMU TCXO_BUF_CTRL = %#x, setze %#x\n", tcxo,
			PMU_TCXO_CHECK_MASK);
		regmap_update_bits(p->pmu, PMU_TCXO_BUF_CTRL,
				   PMU_TCXO_CHECK_MASK, PMU_TCXO_CHECK_MASK);
	}
	gs101_pcie_osc_gating(p, false);
	gs101_pcie_seq_run(p->base, &gs101_pcie_phy_pwrdn);
	clk_bulk_disable_unprepare(p->num_clks, p->clks);
	p->phydowns++;
	return 0;
}

/*
 * Android exynos_pcie_suspend_prepare/exynos_pcie_resume_complete (Kanal 1:
 * use-phy-isol-en): vor dem Schlaf Bypass, nach dem Aufwachen bei Link aus
 * wieder isolieren. Ohne .complete bliebe die PHY nach jedem Aufwachen ohne
 * Link-Aufbau (WLAN aus) im Bypass.
 */
static int gs101_pcie_prepare(struct device *dev)
{
	struct gs101_pcie *p = dev_get_drvdata(dev);

	guard(mutex)(&p->lock);
	if (p->k->phy_isol && READ_ONCE(p->state) != GS101_PCIE_AN && !p->powered)
		regmap_update_bits(p->pmu, p->pmu_off, PMU_PHY_BYPASS, PMU_PHY_BYPASS);
	return 0;
}

static void gs101_pcie_complete(struct device *dev)
{
	struct gs101_pcie *p = dev_get_drvdata(dev);

	guard(mutex)(&p->lock);
	if (p->k->phy_isol && READ_ONCE(p->state) != GS101_PCIE_AN && !p->powered)
		regmap_update_bits(p->pmu, p->pmu_off, PMU_PHY_BYPASS, 0);
}

static const struct dev_pm_ops gs101_pcie_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(gs101_pcie_suspend_noirq, gs101_pcie_resume_noirq)
	.prepare = pm_sleep_ptr(gs101_pcie_prepare),
	.complete = pm_sleep_ptr(gs101_pcie_complete),
};

static struct platform_driver gs101_pcie_driver = {
	.probe = gs101_pcie_probe,
	.remove = gs101_pcie_remove,
	.shutdown = gs101_pcie_shutdown,
	.driver = {
		.name = "gs101-pcie",
		.of_match_table = gs101_pcie_of_match,
		.pm = pm_sleep_ptr(&gs101_pcie_pm_ops),
	},
};
module_platform_driver(gs101_pcie_driver);

MODULE_DESCRIPTION("Google gs101 PCIe-Controller (Pixel 6, WLAN und Modem) – lokal");
MODULE_LICENSE("GPL");

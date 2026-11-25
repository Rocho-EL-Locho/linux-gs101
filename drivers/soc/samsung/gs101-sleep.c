// SPDX-License-Identifier: GPL-2.0
/*
 * gs101: Suspend-to-RAM („deep“, Androids SYS_SLEEP) – lokal für das Pixel 6
 * (Phase S.2.3), nicht für upstream.
 *
 * Wie Android (exynos-pm.c, pmucal_system.c): Der Kernel schaltet den SoC nicht
 * selbst ab. Er stellt im syscore-Suspend die Weckquellen ein, setzt den
 * Modus-Hinweis CPU_INFORM = SLEEP, sichert die Takt-/Steuerregister der
 * Tabelle save_sleep und führt enter_sleep aus; danach ruft der generische
 * Suspend-Code PSCI SYSTEM_SUSPEND, den Rest erledigt die Firmware (ACPM).
 * Beim Aufwachen exit_sleep und die gesicherten Register zurück. Die Tabellen
 * stammen aus Androids flexpmu_cal_system_gs101.h (gs101-sleep-cal.h, erzeugt
 * mit scripts/gen-gs101-sleep-cal.py).
 *
 * Vorzeitiges Aufwachen wie Android (exynos_pm_syscore_resume): Hat sich der
 * ACPM-Zähler „apsocdn“ im Puffer FLEXPMU_DBG über den Schlaf nicht erhöht,
 * war der SoC nie aus – dann earlywkup_sleep statt exit_sleep.
 */
#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/smp.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>
#include <linux/syscore_ops.h>

#include "exynos-pmu.h"

enum gs101_slp_typ {
	GS101_SLP_SAVE,
	GS101_SLP_COND_SAVE,
	GS101_SLP_WRITE,
	GS101_SLP_COND_WRITE,
	GS101_SLP_CHECK_SKIP,
	GS101_SLP_WAIT,
	GS101_SLP_CLEAR_PEND,
	GS101_SLP_SET_BIT_ATOMIC,
};

struct gs101_slp_op {
	u8 typ;
	u32 base, off, mask, val;
	u32 cbase, coff, cmask, cval;
};

#include "gs101-sleep-cal.h"

#define GS101_SLP_PMU		0x17460000	/* nur per SMC-Regmap */
#define GS101_SLP_SEITE		0x10000
#define GS101_SLP_WAKEUP_INT_EN		0x3944
#define GS101_SLP_WAKEUP_STAT		0x3950
#define GS101_SLP_WAKEUP2_STAT		0x3954
#define GS101_SLP_WAKEUP2_INT_EN	0x3964
/* Android gs101.dtsi exynos-pm: RTC, TRTC, EINT, EINT_FAR, MAILBOX_AOC2AP, USB_REWA */
#define GS101_SLP_WAKEUP	0x100bf
#define GS101_SLP_HINWEIS	4		/* CPU_INFORM: SLEEP */
#define GS101_SLP_WARTEN_US	5000

/*
 * 0 (Vorgabe): „deep“ wird abgelehnt (Suspend scheitert sauber mit -EPERM),
 * s2idle ist nicht betroffen. 1: Androids SYS_SLEEP-Vorbereitung ausführen.
 */
static bool gs101_deep;
module_param(gs101_deep, bool, 0644);
MODULE_PARM_DESC(gs101_deep, "gs101: Suspend-to-RAM (deep, SYS_SLEEP) zulassen");
/* Diagnose: Durchläufe, zuletzt gelesene Weckgründe, gescheiterte Zugriffe/Wartezeiten */
static unsigned int gs101_deep_zahl, gs101_deep_wakeup_stat, gs101_deep_wakeup2_stat;
static unsigned int gs101_deep_gesichert, gs101_deep_fehler;
module_param(gs101_deep_zahl, uint, 0444);
module_param(gs101_deep_wakeup_stat, uint, 0444);
module_param(gs101_deep_wakeup2_stat, uint, 0444);
module_param(gs101_deep_gesichert, uint, 0444);
module_param(gs101_deep_fehler, uint, 0444);

/*
 * Lokal, bewusste Abweichung von Androids save_sleep: Beim Aufwachen aus
 * SYS_SLEEP läuft der BL2 als Warmstart und richtet die CMUs neu ein, der ABL
 * nicht (quellen/abl-rea/bl2-dekomp.c FUN_000034ec, :1495-1690). Dabei stehen
 * danach (gemessen 2026-11-25):
 *  - die Teiler der USI-/I3C-Takte in CMU_PERIC0/1 auf 0 (bl2-dekomp.c
 *    :1627-1637, :1660 ff.) – Linux hatte sie per clk_set_rate verstellt
 *    (Touch-SPI 40 MHz, Verstärker-SPI 12,288 MHz);
 *  - CLKCMU_HSI2_UFS_EMBD auf 2 = ÷3 (bl2-dekomp.c:1504), beim Kaltstart setzt
 *    der ABL 3 = ÷4 (abl-dekomp.c:57690-57691) – UniPro-Takt 177,7 statt
 *    133,2 MHz.
 * Android schreibt sie nicht zurück, liest aber jeden vclk über cal-if aus der
 * Hardware (CLK_GET_RATE_NOCACHE, clk/gs/composite.c:1627), setzt die
 * SPI-Rate neu, sobald sie abweicht (spi-s3c64xx.c:847), und rechnet die
 * UFS-Zeitwerte bei jedem Host-Reset aus der echten Rate (ufs-exynos.c
 * config_host). Der Mainline-Taktbaum hält die Raten im Cache: clk_set_rate()
 * bricht ab, ohne zu schreiben (Touch-SPI hing mit 399 statt 40 MHz bis zum
 * Neustart – Touch-Störung 23.11.), und ufs-exynos rechnet seine Zeitwerte
 * einmal beim Probe (nach deep 25 % zu kurz). Darum hier den Stand vor dem
 * Schlaf zurückschreiben wie die Mainline-CMU-Sicherung
 * (samsung_clk_save/restore, auf gs101 abgeschaltet); für UFS ist das Androids
 * Kaltstart-Zustand. Register wie *_clk_regs in clk-gs101.c.
 */
static const struct {
	u32 base;
	u16 off;
} gs101_slp_lokal[] = {
	/* CMU_PERIC0: I3C, USI0_UART, USI14, USI1 … USI8 */
	{ 0x10800000, 0x1800 }, { 0x10800000, 0x1804 }, { 0x10800000, 0x180c },
	{ 0x10800000, 0x1810 }, { 0x10800000, 0x1814 }, { 0x10800000, 0x1820 },
	{ 0x10800000, 0x1824 }, { 0x10800000, 0x1828 }, { 0x10800000, 0x182c },
	{ 0x10800000, 0x1830 }, { 0x10800000, 0x1834 },
	/* CMU_PERIC1: I3C, USI0, USI10 … USI13, USI9 */
	{ 0x10c00000, 0x1800 }, { 0x10c00000, 0x1804 }, { 0x10c00000, 0x1808 },
	{ 0x10c00000, 0x180c }, { 0x10c00000, 0x1810 }, { 0x10c00000, 0x1814 },
	{ 0x10c00000, 0x1818 },
	/* CMU_TOP: CLK_CON_DIV_CLKCMU_HSI2_UFS_EMBD */
	{ 0x1e080000, 0x18a4 },
};

static struct regmap *gs101_slp_pmu;
static void __iomem *gs101_slp_va[ARRAY_SIZE(gs101_slp_basen)];
static u32 gs101_slp_wert[ARRAY_SIZE(gs101_slp_save)];
static DECLARE_BITMAP(gs101_slp_zurueck, ARRAY_SIZE(gs101_slp_save));
static u32 gs101_slp_lokal_wert[ARRAY_SIZE(gs101_slp_lokal)];
static bool gs101_slp_lokal_gesichert;

static void __iomem *gs101_slp_adr(u32 base, u32 off)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_slp_basen); i++)
		if (gs101_slp_basen[i] == base)
			return gs101_slp_va[i] + off;
	return NULL;
}

static u32 gs101_slp_rd(u32 base, u32 off)
{
	unsigned int v = 0;

	if (base == GS101_SLP_PMU) {
		if (regmap_read(gs101_slp_pmu, off, &v))
			gs101_deep_fehler++;
		return v;
	}
	return readl(gs101_slp_adr(base, off));
}

static void gs101_slp_wr(u32 base, u32 off, u32 mask, u32 val)
{
	if (base == GS101_SLP_PMU) {
		int ret = mask == U32_MAX ? regmap_write(gs101_slp_pmu, off, val) :
			  regmap_update_bits(gs101_slp_pmu, off, mask, val);

		if (ret)
			gs101_deep_fehler++;
		return;
	}
	if (mask != U32_MAX)
		val = (readl(gs101_slp_adr(base, off)) & ~mask) | (val & mask);
	writel(val, gs101_slp_adr(base, off));
}

static bool gs101_slp_bedingung(const struct gs101_slp_op *op)
{
	return (gs101_slp_rd(op->cbase, op->coff) & op->cmask) == op->cval;
}

/* wie pmucal_rae_handle_seq() für die hier vorkommenden Arten */
static void gs101_slp_folge(const struct gs101_slp_op *op, unsigned int n)
{
	bool auslassen = false;
	unsigned int i, t;

	for (i = 0; i < n; i++, op++) {
		if (auslassen) {
			auslassen = false;
			continue;
		}
		switch (op->typ) {
		case GS101_SLP_COND_WRITE:
			if (!gs101_slp_bedingung(op))
				break;
			fallthrough;
		case GS101_SLP_WRITE:
			gs101_slp_wr(op->base, op->off, op->mask, op->val);
			break;
		case GS101_SLP_CHECK_SKIP:
			auslassen = (gs101_slp_rd(op->base, op->off) & op->mask) == op->val;
			break;
		case GS101_SLP_WAIT:
			if (op->cbase && op->coff && !gs101_slp_bedingung(op))
				break;
			for (t = 0; t <= GS101_SLP_WARTEN_US; t++) {
				if ((gs101_slp_rd(op->base, op->off) & op->mask) == op->val)
					break;
				udelay(1);
			}
			if (t > GS101_SLP_WARTEN_US)
				gs101_deep_fehler++;
			break;
		case GS101_SLP_CLEAR_PEND:
			gs101_slp_wr(op->base, op->off, U32_MAX,
				     gs101_slp_rd(op->cbase, op->coff) & op->cmask & op->mask);
			break;
		case GS101_SLP_SET_BIT_ATOMIC:
			/* Android: Offset | 0xc000, Wert = Bitnummer; hier über die Regmap */
			if (op->base == GS101_SLP_PMU && op->off <= 0x3fff)
				gs101_slp_wr(op->base, op->off, BIT(op->val), BIT(op->val));
			break;
		}
	}
}

/* wie pmucal_rae_save_seq() */
static void gs101_slp_sichern(void)
{
	const struct gs101_slp_op *op = gs101_slp_save;
	unsigned int i, n = 0;

	bitmap_zero(gs101_slp_zurueck, ARRAY_SIZE(gs101_slp_save));
	for (i = 0; i < ARRAY_SIZE(gs101_slp_save); i++, op++) {
		if (op->typ == GS101_SLP_COND_SAVE && !gs101_slp_bedingung(op))
			continue;
		gs101_slp_wert[i] = gs101_slp_rd(op->base, op->off) & op->mask;
		__set_bit(i, gs101_slp_zurueck);
		n++;
	}

	/* lokal: vom BL2-Warmstart verstellte Teiler (siehe gs101_slp_lokal) */
	for (i = 0; i < ARRAY_SIZE(gs101_slp_lokal); i++, n++)
		gs101_slp_lokal_wert[i] = gs101_slp_rd(gs101_slp_lokal[i].base,
						       gs101_slp_lokal[i].off);
	gs101_slp_lokal_gesichert = true;
	gs101_deep_gesichert = n;
}

/* wie pmucal_rae_restore_seq() */
static void gs101_slp_zurueckschreiben(void)
{
	const struct gs101_slp_op *op = gs101_slp_save;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_slp_save); i++, op++) {
		if (op->typ == GS101_SLP_COND_SAVE && !gs101_slp_bedingung(op))
			continue;
		if (__test_and_clear_bit(i, gs101_slp_zurueck))
			gs101_slp_wr(op->base, op->off, op->mask, gs101_slp_wert[i]);
	}

	/* lokal: Teiler, ganze Register wie samsung_clk_restore() */
	if (!gs101_slp_lokal_gesichert)
		return;
	for (i = 0; i < ARRAY_SIZE(gs101_slp_lokal); i++)
		gs101_slp_wr(gs101_slp_lokal[i].base, gs101_slp_lokal[i].off,
			     U32_MAX, gs101_slp_lokal_wert[i]);
	gs101_slp_lokal_gesichert = false;
}

/*
 * Diagnose: echo 1 > /sys/module/exynos_pmu/parameters/gs101_deep_probe liest
 * im Wachzustand alle Register der Tabelle save_sleep (nur lesen) und zählt
 * sie in gs101_deep_gesichert bzw. gs101_deep_fehler.
 */
static int gs101_slp_probe_set(const char *val, const struct kernel_param *kp)
{
	if (!gs101_slp_pmu)
		return -ENODEV;
	gs101_slp_sichern();
	bitmap_zero(gs101_slp_zurueck, ARRAY_SIZE(gs101_slp_save));
	gs101_slp_lokal_gesichert = false;
	return 0;
}

static const struct kernel_param_ops gs101_slp_probe_ops = { .set = gs101_slp_probe_set };
module_param_cb(gs101_deep_probe, &gs101_slp_probe_ops, NULL, 0200);

/*
 * ACPM-Puffer FLEXPMU_DBG im APM-SRAM, nur lesend (wie Androids
 * acpm_flexpmu_dbg.c / scripts/acpm-flexpmu.py). Der Anfang des SRAM ist
 * geschützt – dort hängt jeder Lesezugriff das Gerät auf; darum wird jede
 * Adresse geprüft, bevor ihr gefolgt wird.
 */
#define GS101_SRAM_BASIS	0x02039000
#define GS101_SRAM_LAENGE	0x40000
#define GS101_SRAM_FREI_AB	0x5250
#define GS101_SRAM_INITDATA	0xa000
#define GS101_FLEXPMU_APSOCDN	(16 * 22 + 8 + 4)	/* DID_AP_COUNT_SLEEP, Wort 1 */

static void __iomem *gs101_sram;
static u32 gs101_flexpmu;	/* Offset des Puffers, 0 = nicht gefunden */
static u32 gs101_apsocdn_vor;
static unsigned int gs101_deep_frueh;
module_param(gs101_deep_frueh, uint, 0444);

static bool gs101_sram_ok(u32 off)
{
	return off >= GS101_SRAM_FREI_AB && off <= GS101_SRAM_LAENGE - 0x40 &&
	       !(off & 3);
}

static void gs101_flexpmu_suchen(struct device *dev)
{
	u32 plugins, anzahl, i;

	gs101_sram = devm_ioremap(dev, GS101_SRAM_BASIS, GS101_SRAM_LAENGE);
	if (!gs101_sram)
		return;
	plugins = readl(gs101_sram + GS101_SRAM_INITDATA);
	anzahl = readl(gs101_sram + GS101_SRAM_INITDATA + 4);
	if (anzahl > 32)
		return;
	for (i = 0; i < anzahl; i++) {
		u32 p = plugins + 48 * i, ops, nxt, runden = 0;

		if (!gs101_sram_ok(p))
			return;
		ops = readl(gs101_sram + p + 12);
		if (!ops)
			continue;
		if (!gs101_sram_ok(ops))
			return;
		/* ops + 60: Byte 3 = „stream“, ops + 64: Byte 0 = major */
		if ((readl(gs101_sram + ops + 60) >> 24) ||
		    !(readl(gs101_sram + ops + 64) & 0xff))
			continue;
		nxt = readl(gs101_sram + ops + 68);
		while (nxt && runden++ < 64) {
			u32 adr;

			if (!gs101_sram_ok(nxt))
				return;
			adr = readl(gs101_sram + nxt + 4);
			/* Name „FLEXPMU_DBG“ ab nxt + 12 */
			if (readl(gs101_sram + nxt + 12) == 0x58454c46 &&
			    readl(gs101_sram + nxt + 16) == 0x5f554d50 &&
			    (readl(gs101_sram + nxt + 20) & 0xffffff) == 0x474244) {
				if (gs101_sram_ok(adr))
					gs101_flexpmu = adr;
				return;
			}
			nxt = readl(gs101_sram + nxt + 8);
		}
	}
}

static u32 gs101_apsocdn(void)
{
	return gs101_flexpmu ?
	       readl(gs101_sram + gs101_flexpmu + GS101_FLEXPMU_APSOCDN) : 0;
}

static int gs101_slp_suspend(void *data)
{
	if (!gs101_deep) {
		pr_info("gs101-sleep: deep nicht freigegeben (exynos_pmu.gs101_deep=0)\n");
		return -EPERM;
	}

	/* exynos_set_wakeupmask(); die EINT-Masken schreibt gs101_pinctrl_suspend */
	regmap_write(gs101_slp_pmu, GS101_SLP_WAKEUP_STAT, 0);
	regmap_write(gs101_slp_pmu, GS101_SLP_WAKEUP_INT_EN, GS101_SLP_WAKEUP);
	regmap_write(gs101_slp_pmu, GS101_SLP_WAKEUP2_STAT, 0);
	regmap_write(gs101_slp_pmu, GS101_SLP_WAKEUP2_INT_EN, 0);

	/* pmucal_system_enter(SYS_SLEEP) */
	regmap_write(gs101_slp_pmu, GS101_CPU_INFORM(smp_processor_id()), GS101_SLP_HINWEIS);
	gs101_slp_sichern();
	gs101_slp_folge(gs101_slp_enter, ARRAY_SIZE(gs101_slp_enter));
	gs101_deep_zahl++;
	gs101_apsocdn_vor = gs101_apsocdn();
	return 0;
}

static void gs101_slp_resume(void *data)
{
	unsigned int v;
	bool frueh;

	if (!gs101_deep)
		return;
	if (!regmap_read(gs101_slp_pmu, GS101_SLP_WAKEUP_STAT, &v))
		gs101_deep_wakeup_stat = v;
	if (!regmap_read(gs101_slp_pmu, GS101_SLP_WAKEUP2_STAT, &v))
		gs101_deep_wakeup2_stat = v;

	/*
	 * Erst die Pin-Register, dann exit_sleep (hebt die Pad-Haltung auf) –
	 * Reihenfolge wie Android (Pin-Treiber-syscore vor exynos_pm).
	 */
	samsung_pinctrl_frueh_zurueck();

	/*
	 * pmucal_system_exit(SYS_SLEEP) bzw. pmucal_system_earlywakeup(),
	 * wenn der SoC laut ACPM-Zähler nie aus war.
	 */
	frueh = gs101_flexpmu && gs101_apsocdn() == gs101_apsocdn_vor;
	if (frueh) {
		gs101_deep_frueh++;
		gs101_slp_folge(gs101_slp_early, ARRAY_SIZE(gs101_slp_early));
	} else {
		gs101_slp_folge(gs101_slp_exit, ARRAY_SIZE(gs101_slp_exit));
	}
	gs101_slp_zurueckschreiben();
	regmap_write(gs101_slp_pmu, GS101_CPU_INFORM(smp_processor_id()), 0);
	pr_info("gs101-sleep: aufgewacht%s, WAKEUP_STAT 0x%08x WAKEUP2_STAT 0x%08x, %u Register, Fehler %u\n",
		frueh ? " (vorzeitig, SoC war nicht aus)" : "",
		gs101_deep_wakeup_stat, gs101_deep_wakeup2_stat, gs101_deep_gesichert,
		gs101_deep_fehler);
}

static const struct syscore_ops gs101_slp_syscore_ops = {
	.suspend = gs101_slp_suspend,
	.resume = gs101_slp_resume,
};

static struct syscore gs101_slp_syscore = {
	.ops = &gs101_slp_syscore_ops,
};

/*
 * Androids pmucal_lpm_init (cal_if_init): einmalige Grundeinstellung der
 * Energieverwaltung – TCXO_DURATION, DRCG/MEMCLK der Buskomponenten,
 * HCHGEN/SHORTSTOP/CLKDIVSTEP der CMUs, Schlafmodus der Speicher-Controller.
 * Abschalten: exynos_pmu.gs101_lpm_init=0 auf der Kernel-Zeile.
 */
#include "gs101-lpm-cal.h"

static bool gs101_lpm_init_an = true;
module_param_named(gs101_lpm_init, gs101_lpm_init_an, bool, 0444);
static unsigned int gs101_lpm_geschrieben;
module_param(gs101_lpm_geschrieben, uint, 0444);

static int gs101_lpm_lesen(u32 base, u32 off, u32 *v, void __iomem **va)
{
	*va = NULL;
	if (base == GS101_SLP_PMU)
		return regmap_read(gs101_slp_pmu, off, v);
	*va = ioremap(base + (off & ~0xfff), 0x1000);
	if (!*va)
		return -ENOMEM;
	*v = readl(*va + (off & 0xfff));
	return 0;
}

static int __init gs101_lpm_init(void)
{
	const struct gs101_lpm_op *op = gs101_lpm_ops;
	unsigned int i;

	if (!gs101_slp_pmu || !gs101_lpm_init_an)
		return 0;

	for (i = 0; i < ARRAY_SIZE(gs101_lpm_ops); i++, op++) {
		void __iomem *va;
		u32 alt, soll;

		if (op->cmask) {
			if (gs101_lpm_lesen(op->cbase, op->coff, &alt, &va))
				continue;
			if (va)
				iounmap(va);
			if ((alt & op->cmask) != op->cval)
				continue;
		}
		if (gs101_lpm_lesen(op->base, op->off, &alt, &va))
			continue;
		soll = (alt & ~op->mask) | (op->val & op->mask);
		if (alt != soll) {
			if (va)
				writel(soll, va + (op->off & 0xfff));
			else
				regmap_write(gs101_slp_pmu, op->off, soll);
			gs101_lpm_geschrieben++;
		}
		if (va)
			iounmap(va);
	}
	pr_info("gs101-sleep: lpm_init, %u von %zu Registern angepasst\n",
		gs101_lpm_geschrieben, ARRAY_SIZE(gs101_lpm_ops));
	return 0;
}
late_initcall(gs101_lpm_init);

int gs101_sleep_init(struct device *dev, struct regmap *pmureg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_slp_basen); i++) {
		if (gs101_slp_basen[i] == GS101_SLP_PMU)
			continue;
		gs101_slp_va[i] = devm_ioremap(dev, gs101_slp_basen[i], GS101_SLP_SEITE);
		if (!gs101_slp_va[i])
			return -ENOMEM;
	}
	gs101_slp_pmu = pmureg;
	gs101_flexpmu_suchen(dev);
	dev_info(dev, "gs101-sleep: FLEXPMU_DBG %s (0x%x)\n",
		 gs101_flexpmu ? "gefunden" : "nicht gefunden", gs101_flexpmu);
	register_syscore(&gs101_slp_syscore);
	return 0;
}

// SPDX-License-Identifier: GPL-2.0
//
// Copyright (c) 2011-2014 Samsung Electronics Co., Ltd.
//		http://www.samsung.com/
//
// Exynos - CPU PMU(Power Management Unit) support

#include <linux/array_size.h>
#include <linux/bitmap.h>
#include <linux/cpuhotplug.h>
#include <linux/cpu_pm.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/mfd/core.h>
#include <linux/mfd/syscon.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/moduleparam.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/suspend.h>

#include <linux/soc/samsung/exynos-regs-pmu.h>
#include <linux/soc/samsung/exynos-pmu.h>

#include "exynos-pmu.h"

struct exynos_pmu_context {
	struct device *dev;
	const struct exynos_pmu_data *pmu_data;
	struct regmap *pmureg;
	struct regmap *pmuintrgen;
	/*
	 * Serialization lock for CPU hot plug and cpuidle ACPM hint
	 * programming. Also protects in_cpuhp, sys_insuspend & sys_inreboot
	 * flags.
	 */
	raw_spinlock_t cpupm_lock;
	unsigned long *in_cpuhp;
	bool sys_insuspend;
	bool sys_inreboot;
	int cpuhp_prepare_state;
	int cpuhp_online_state;
	/* Lokal (Pixel 6, S.2.2): CPD/SICD im s2idle, geschützt durch cpupm_lock */
	bool in_s2idle;
	unsigned long tief_idle;	/* CPUs im C2 (über CPU_PM_ENTER) */
	int tief_cpd[3];		/* CPU, die für Cluster 1/2 CPD gemeldet hat, sonst -1 */
	bool tief_sicd;
};

void __iomem *pmu_base_addr;
static struct exynos_pmu_context *pmu_context;
/* forward declaration */
static struct platform_driver exynos_pmu_driver;

void pmu_raw_writel(u32 val, u32 offset)
{
	writel_relaxed(val, pmu_base_addr + offset);
}

u32 pmu_raw_readl(u32 offset)
{
	return readl_relaxed(pmu_base_addr + offset);
}

void exynos_sys_powerdown_conf(enum sys_powerdown mode)
{
	unsigned int i;
	const struct exynos_pmu_data *pmu_data;

	if (!pmu_context || !pmu_context->pmu_data)
		return;

	pmu_data = pmu_context->pmu_data;

	if (pmu_data->powerdown_conf)
		pmu_data->powerdown_conf(mode);

	if (pmu_data->pmu_config) {
		for (i = 0; (pmu_data->pmu_config[i].offset != PMU_TABLE_END); i++)
			pmu_raw_writel(pmu_data->pmu_config[i].val[mode],
					pmu_data->pmu_config[i].offset);
	}

	if (pmu_data->powerdown_conf_extra)
		pmu_data->powerdown_conf_extra(mode);

	if (pmu_data->pmu_config_extra) {
		for (i = 0; pmu_data->pmu_config_extra[i].offset != PMU_TABLE_END; i++)
			pmu_raw_writel(pmu_data->pmu_config_extra[i].val[mode],
				       pmu_data->pmu_config_extra[i].offset);
	}
}

/*
 * Split the data between ARM architectures because it is relatively big
 * and useless on other arch.
 */
#ifdef CONFIG_EXYNOS_PMU_ARM_DRIVERS
#define exynos_pmu_data_arm_ptr(data)	(&data)
#else
#define exynos_pmu_data_arm_ptr(data)	NULL
#endif

static const struct regmap_config regmap_smccfg = {
	.name = "pmu_regs",
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.fast_io = true,
	.use_single_read = true,
	.use_single_write = true,
	.reg_read = tensor_sec_reg_read,
	.reg_write = tensor_sec_reg_write,
	.reg_update_bits = tensor_sec_update_bits,
	.use_raw_spinlock = true,
};

static const struct regmap_config regmap_pmu_intr = {
	.name = "pmu_intr_gen",
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.use_raw_spinlock = true,
};

/*
 * PMU platform driver and devicetree bindings.
 */
static const struct of_device_id exynos_pmu_of_device_ids[] = {
	{
		.compatible = "google,gs101-pmu",
		.data = &gs101_pmu_data,
	}, {
		.compatible = "samsung,exynos3250-pmu",
		.data = exynos_pmu_data_arm_ptr(exynos3250_pmu_data),
	}, {
		.compatible = "samsung,exynos4210-pmu",
		.data = exynos_pmu_data_arm_ptr(exynos4210_pmu_data),
	}, {
		.compatible = "samsung,exynos4212-pmu",
		.data = exynos_pmu_data_arm_ptr(exynos4212_pmu_data),
	}, {
		.compatible = "samsung,exynos4412-pmu",
		.data = exynos_pmu_data_arm_ptr(exynos4412_pmu_data),
	}, {
		.compatible = "samsung,exynos5250-pmu",
		.data = exynos_pmu_data_arm_ptr(exynos5250_pmu_data),
	}, {
		.compatible = "samsung,exynos5410-pmu",
	}, {
		.compatible = "samsung,exynos5420-pmu",
		.data = exynos_pmu_data_arm_ptr(exynos5420_pmu_data),
	}, {
		.compatible = "samsung,exynos5433-pmu",
	}, {
		.compatible = "samsung,exynos7-pmu",
	}, {
		.compatible = "samsung,exynos850-pmu",
	},
	{ /*sentinel*/ },
};

static const struct mfd_cell exynos_pmu_devs[] = {
	{ .name = "exynos-clkout", },
};

/**
 * exynos_get_pmu_regmap() - Obtain pmureg regmap
 *
 * Find the pmureg regmap previously configured in probe() and return regmap
 * pointer.
 *
 * Return: A pointer to regmap if found or ERR_PTR error value.
 */
struct regmap *exynos_get_pmu_regmap(void)
{
	struct device_node *np __free(device_node) =
		of_find_matching_node(NULL, exynos_pmu_of_device_ids);
	if (np)
		return exynos_get_pmu_regmap_by_phandle(np, NULL);
	return ERR_PTR(-ENODEV);
}
EXPORT_SYMBOL_GPL(exynos_get_pmu_regmap);

/**
 * exynos_get_pmu_regmap_by_phandle() - Obtain pmureg regmap via phandle
 * @np: Device node holding PMU phandle property
 * @propname: Name of property holding phandle value
 *
 * Find the pmureg regmap previously configured in probe() and return regmap
 * pointer.
 *
 * Return: A pointer to regmap if found or ERR_PTR error value.
 */
struct regmap *exynos_get_pmu_regmap_by_phandle(struct device_node *np,
						const char *propname)
{
	struct device_node *pmu_np;
	struct device *dev;

	if (propname)
		pmu_np = of_parse_phandle(np, propname, 0);
	else
		pmu_np = np;

	if (!pmu_np)
		return ERR_PTR(-ENODEV);

	/*
	 * Determine if exynos-pmu device has probed and therefore regmap
	 * has been created and can be returned to the caller. Otherwise we
	 * return -EPROBE_DEFER.
	 */
	dev = driver_find_device_by_of_node(&exynos_pmu_driver.driver,
					    (void *)pmu_np);

	if (propname)
		of_node_put(pmu_np);

	if (!dev)
		return ERR_PTR(-EPROBE_DEFER);

	put_device(dev);

	return syscon_node_to_regmap(pmu_np);
}
EXPORT_SYMBOL_GPL(exynos_get_pmu_regmap_by_phandle);

/*
 * CPU_INFORM register "hint" values are required to be programmed in addition to
 * the standard PSCI calls to have functional CPU hotplug and CPU idle states.
 * This is required to workaround limitations in the el3mon/ACPM firmware.
 */
#define CPU_INFORM_CLEAR	0
#define CPU_INFORM_C2		1

/*
 * Lokal (Pixel 6, S.2.2): tiefere Leerlaufstufen im s2idle wie Androids
 * exynos-cpupm (soc/gs, flexpmu_cal_*_gs101.h). Der letzte ruhende Kern eines
 * Clusters meldet CPD (Cluster 1 = CPU 4–5, Cluster 2 = CPU 6–7; Cluster 0 nie),
 * der letzte ruhende Kern überhaupt SICD (System Idle Clock Down) mit
 * Androids Weckkonfiguration. Den Rest erledigt die ACPM-Firmware.
 * gs101_tief: 0 = nur C2 (Mainline), 1 = + CPD, 2 = + SICD. Nur im s2idle
 * und nur, wenn C2 im Schlaf erlaubt ist (Hook: C2_IM_SCHLAF=an).
 */
#define CPU_INFORM_CPD		2
#define CPU_INFORM_SICD		3
#define GS101_WAKEUP_INT_EN	0x3944
#define GS101_WAKEUP_STAT	0x3950
#define GS101_WAKEUP2_STAT	0x3954
#define GS101_WAKEUP2_INT_EN	0x3964
#define GS101_SICD_WAKEUP	0x7f8f00ff	/* Android gs101-cpu.dtsi: + TIMER, nIRQOUT CPU0–7 */
#define GS101_SICD_WAKEUP2	0xc
#define GS101_GRP4_INTR_BID_UPEND	0x0408
#define GS101_GRP4_INTR_BID_CLEAR	0x040c
#define GS101_GRP27_INTR_BID_UPEND	0x1b08
#define GS101_GRP27_INTR_BID_CLEAR	0x1b0c
#define GS101_GRP31_INTR_BID_UPEND	0x1f08
#define GS101_GRP31_INTR_BID_CLEAR	0x1f0c

static unsigned int gs101_tief;
module_param(gs101_tief, uint, 0644);
MODULE_PARM_DESC(gs101_tief, "gs101 im s2idle: 0 = C2, 1 = + CPD (Cluster 1/2), 2 = + SICD");
static unsigned int gs101_cpd_zahl, gs101_sicd_zahl;
module_param(gs101_cpd_zahl, uint, 0444);
module_param(gs101_sicd_zahl, uint, 0444);
/* Diagnose (S.2.2): s2idle-Durchläufe, CPU_PM_ENTER im s2idle, je CPU gesehen (Bitmaske) */
static unsigned int gs101_s2idle_zahl, gs101_eintritt_zahl, gs101_eintritt_maske;
static unsigned int gs101_online_maske, gs101_max_idle;
module_param(gs101_s2idle_zahl, uint, 0444);
module_param(gs101_eintritt_zahl, uint, 0444);
module_param(gs101_eintritt_maske, uint, 0444);
module_param(gs101_online_maske, uint, 0444);
module_param(gs101_max_idle, uint, 0444);

static int gs101_cluster(unsigned int cpu)
{
	return cpu < 4 ? 0 : cpu < 6 ? 1 : 2;
}

static unsigned long gs101_cluster_maske(int cluster)
{
	return cluster == 0 ? 0x0f : cluster == 1 ? 0x30 : 0xc0;
}

static void gs101_ausstehend_loeschen(unsigned int upend, unsigned int clear, u32 maske)
{
	u32 reg;

	regmap_read(pmu_context->pmuintrgen, upend, &reg);
	if (reg & maske)
		regmap_write(pmu_context->pmuintrgen, clear, reg & maske);
}

/* CPU_PM_ENTER im s2idle, nach dem C2-Hinweis; IRQs aus, cpupm_lock gehalten */
static void gs101_tief_enter(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;
	unsigned long online = cpumask_bits(cpu_online_mask)[0] & 0xff;
	int cl = gs101_cluster(cpu), i;
	unsigned int hinweis = 0;
	bool cluster_ruhig = true;

	__set_bit(cpu, &c->tief_idle);
	gs101_online_maske = online;
	if (hweight_long(c->tief_idle) > gs101_max_idle)
		gs101_max_idle = hweight_long(c->tief_idle);

	/* CPD: alle Online-Kerne des Clusters ruhen, noch niemand hat gemeldet */
	if (cl && c->tief_cpd[cl] < 0 &&
	    !(online & gs101_cluster_maske(cl) & ~c->tief_idle)) {
		c->tief_cpd[cl] = cpu;
		hinweis = CPU_INFORM_CPD;
		gs101_cpd_zahl++;
	}

	/* SICD: alle Online-Kerne ruhen, Cluster 1/2 aus (gemeldet oder ohne Online-Kerne) */
	for (i = 1; i <= 2; i++)
		if ((online & gs101_cluster_maske(i)) && c->tief_cpd[i] < 0)
			cluster_ruhig = false;
	if (gs101_tief >= 2 && !c->tief_sicd && cluster_ruhig && !(online & ~c->tief_idle)) {
		regmap_write(c->pmureg, GS101_WAKEUP_STAT, 0);
		regmap_write(c->pmureg, GS101_WAKEUP_INT_EN, GS101_SICD_WAKEUP);
		regmap_write(c->pmureg, GS101_WAKEUP2_STAT, 0);
		regmap_write(c->pmureg, GS101_WAKEUP2_INT_EN, GS101_SICD_WAKEUP2);
		c->tief_sicd = true;
		hinweis = CPU_INFORM_SICD;
		gs101_sicd_zahl++;
	}

	if (hinweis)
		regmap_write(c->pmureg, GS101_CPU_INFORM(smp_processor_id()), hinweis);
}

/*
 * CPU_PM_EXIT, vor dem Löschen des Hinweises; IRQs aus, cpupm_lock gehalten.
 * Der erste aufwachende Kern räumt SICD auf – immer wie Androids
 * earlywkup_sicd (Obermenge von exit_sicd), so bleibt der Abbruch-Merker der
 * EL3-Seite 0xBFFFF000 ungelesen.
 */
static void gs101_tief_exit(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;
	int cl = gs101_cluster(cpu);

	if (!__test_and_clear_bit(cpu, &c->tief_idle))
		return;
	if (c->tief_sicd) {
		regmap_write(c->pmureg, GS101_WAKEUP_INT_EN, 0);
		regmap_write(c->pmureg, GS101_WAKEUP2_INT_EN, 0);
		gs101_ausstehend_loeschen(GS101_GRP27_INTR_BID_UPEND, GS101_GRP27_INTR_BID_CLEAR, ~0U);
		gs101_ausstehend_loeschen(GS101_GRP31_INTR_BID_UPEND, GS101_GRP31_INTR_BID_CLEAR, ~0U);
		regmap_update_bits(c->pmureg, GS101_SYSTEM_CTRL, BIT(14), 0);
		gs101_ausstehend_loeschen(GS101_GRP4_INTR_BID_UPEND, GS101_GRP4_INTR_BID_CLEAR, BIT(0));
		c->tief_sicd = false;
	}
	/* Meldung nur durch den meldenden Kern selbst zurücknehmen (kein Doppel-CPD) */
	if (cl && c->tief_cpd[cl] == cpu)
		c->tief_cpd[cl] = -1;
}

static void gs101_tief_reset(void)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;

	c->tief_idle = 0;
	c->tief_cpd[0] = c->tief_cpd[1] = c->tief_cpd[2] = -1;
	if (c->tief_sicd) {
		regmap_write(c->pmureg, GS101_WAKEUP_INT_EN, 0);
		regmap_write(c->pmureg, GS101_WAKEUP2_INT_EN, 0);
		c->tief_sicd = false;
	}
}

/*
 * __gs101_cpu_pmu_ prefix functions are common code shared by CPU PM notifiers
 * (CPUIdle) and CPU hotplug callbacks. Functions should be called with IRQs
 * disabled and cpupm_lock held.
 */
static int __gs101_cpu_pmu_online(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	unsigned int cpuhint = smp_processor_id();
	u32 reg, mask;

	/* clear cpu inform hint */
	regmap_write(pmu_context->pmureg, GS101_CPU_INFORM(cpuhint),
		     CPU_INFORM_CLEAR);

	mask = BIT(cpu);

	regmap_update_bits(pmu_context->pmuintrgen, GS101_GRP2_INTR_BID_ENABLE,
			   mask, (0 << cpu));

	regmap_read(pmu_context->pmuintrgen, GS101_GRP2_INTR_BID_UPEND, &reg);

	regmap_write(pmu_context->pmuintrgen, GS101_GRP2_INTR_BID_CLEAR,
		     reg & mask);

	return 0;
}

/* Called from CPU PM notifier (CPUIdle code path) with IRQs disabled */
static int gs101_cpu_pmu_online(void)
{
	int cpu;

	raw_spin_lock(&pmu_context->cpupm_lock);

	if (pmu_context->sys_inreboot) {
		raw_spin_unlock(&pmu_context->cpupm_lock);
		return NOTIFY_OK;
	}

	cpu = smp_processor_id();
	if (pmu_context->in_s2idle)
		gs101_tief_exit(cpu);
	__gs101_cpu_pmu_online(cpu);
	raw_spin_unlock(&pmu_context->cpupm_lock);

	return NOTIFY_OK;
}

/* Called from CPU hot plug callback with IRQs enabled */
static int gs101_cpuhp_pmu_online(unsigned int cpu)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&pmu_context->cpupm_lock, flags);

	__gs101_cpu_pmu_online(cpu);
	/* Lokal (S.2.3): Hinweis des Kerns selbst löschen (Android: cal_cluster_enable/cal_cpu_enable) */
	regmap_write(pmu_context->pmureg, GS101_CPU_INFORM(cpu), CPU_INFORM_CLEAR);
	/*
	 * Mark this CPU as having finished the hotplug.
	 * This means this CPU can now enter C2 idle state.
	 */
	clear_bit(cpu, pmu_context->in_cpuhp);
	raw_spin_unlock_irqrestore(&pmu_context->cpupm_lock, flags);

	return 0;
}

/* Common function shared by both CPU hot plug and CPUIdle */
static int __gs101_cpu_pmu_offline(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	unsigned int cpuhint = smp_processor_id();
	u32 reg, mask;

	/* set cpu inform hint */
	regmap_write(pmu_context->pmureg, GS101_CPU_INFORM(cpuhint),
		     CPU_INFORM_C2);

	mask = BIT(cpu);
	regmap_update_bits(pmu_context->pmuintrgen, GS101_GRP2_INTR_BID_ENABLE,
			   mask, BIT(cpu));

	regmap_read(pmu_context->pmuintrgen, GS101_GRP1_INTR_BID_UPEND, &reg);
	regmap_write(pmu_context->pmuintrgen, GS101_GRP1_INTR_BID_CLEAR,
		     reg & mask);

	mask = (BIT(cpu + 8));
	regmap_read(pmu_context->pmuintrgen, GS101_GRP1_INTR_BID_UPEND, &reg);
	regmap_write(pmu_context->pmuintrgen, GS101_GRP1_INTR_BID_CLEAR,
		     reg & mask);

	return 0;
}

/* Called from CPU PM notifier (CPUIdle code path) with IRQs disabled */
static int gs101_cpu_pmu_offline(void)
{
	int cpu;

	raw_spin_lock(&pmu_context->cpupm_lock);
	cpu = smp_processor_id();

	if (test_bit(cpu, pmu_context->in_cpuhp)) {
		raw_spin_unlock(&pmu_context->cpupm_lock);
		return NOTIFY_BAD;
	}

	/* Ignore CPU_PM_ENTER event in reboot or suspend sequence. */
	if (pmu_context->sys_insuspend || pmu_context->sys_inreboot) {
		raw_spin_unlock(&pmu_context->cpupm_lock);
		return NOTIFY_OK;
	}

	__gs101_cpu_pmu_offline(cpu);
	if (pmu_context->in_s2idle) {
		gs101_eintritt_zahl++;
		gs101_eintritt_maske |= BIT(cpu);
	}
	/*
	 * CPD/SICD nur in der s2idle-Schleife selbst (s2idle_state == ENTER).
	 * in_s2idle steht von unserem suspend_noirq bis zu unserem
	 * resume_noirq; davor und danach laufen die noirq-Rückrufe anderer
	 * Geräte. Ruhten dabei kurz alle Kerne, ging die Firmware noch einmal
	 * in SICD, nachdem z. B. USI schon wieder eingerichtet war. Android
	 * sperrt SICD dort über idle-ip (exynos-cpupm).
	 */
	if (pmu_context->in_s2idle && gs101_tief && idle_should_enter_s2idle())
		gs101_tief_enter(cpu);
	raw_spin_unlock(&pmu_context->cpupm_lock);

	return NOTIFY_OK;
}

/* Called from CPU hot plug callback with IRQs enabled */
static int gs101_cpuhp_pmu_offline(unsigned int cpu)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&pmu_context->cpupm_lock, flags);
	/*
	 * Mark this CPU as entering hotplug. So as not to confuse
	 * ACPM the CPU entering hotplug should not enter C2 idle state.
	 */
	set_bit(cpu, pmu_context->in_cpuhp);
	__gs101_cpu_pmu_offline(cpu);
	/*
	 * Lokal (Pixel 6, S.2.3): wie Androids cpuhp_cpupm_offline() →
	 * cal_cluster_disable(): Geht der letzte Kern eines Clusters aus, meldet
	 * er der Firmware „Cluster aus“ (CPD) statt nur C2. Ohne das wartet der
	 * SLEEP-Ablauf der Firmware beim Suspend-to-RAM auf die Cluster.
	 */
	if (hweight_long(cpumask_bits(cpu_online_mask)[0] &
			 gs101_cluster_maske(gs101_cluster(cpu))) == 1)
		regmap_write(pmu_context->pmureg, GS101_CPU_INFORM(cpu), CPU_INFORM_CPD);

	raw_spin_unlock_irqrestore(&pmu_context->cpupm_lock, flags);

	return 0;
}

static int gs101_cpu_pm_notify_callback(struct notifier_block *self,
					unsigned long action, void *v)
{
	switch (action) {
	case CPU_PM_ENTER:
		return gs101_cpu_pmu_offline();

	case CPU_PM_EXIT:
		return gs101_cpu_pmu_online();
	}

	return NOTIFY_OK;
}

static struct notifier_block gs101_cpu_pm_notifier = {
	.notifier_call = gs101_cpu_pm_notify_callback,
	/*
	 * We want to be called first, as the ACPM hint and handshake is what
	 * puts the CPU into C2.
	 */
	.priority = INT_MAX
};

static int exynos_cpupm_reboot_notifier(struct notifier_block *nb,
					unsigned long event, void *v)
{
	unsigned long flags;

	switch (event) {
	case SYS_POWER_OFF:
	case SYS_RESTART:
		raw_spin_lock_irqsave(&pmu_context->cpupm_lock, flags);
		pmu_context->sys_inreboot = true;
		raw_spin_unlock_irqrestore(&pmu_context->cpupm_lock, flags);
		break;
	}

	return NOTIFY_OK;
}

static struct notifier_block exynos_cpupm_reboot_nb = {
	.priority = INT_MAX,
	.notifier_call = exynos_cpupm_reboot_notifier,
};

static int setup_cpuhp_and_cpuidle(struct device *dev)
{
	struct device_node *intr_gen_node __free(device_node) =
		of_parse_phandle(dev->of_node, "google,pmu-intr-gen-syscon", 0);
	struct resource intrgen_res;
	void __iomem *virt_addr;
	int ret, cpu;

	if (!intr_gen_node) {
		/*
		 * To maintain support for older DTs that didn't specify syscon
		 * phandle just issue a warning rather than fail to probe.
		 */
		dev_warn(dev, "pmu-intr-gen syscon unavailable\n");
		return 0;
	}

	/*
	 * To avoid lockdep issues (CPU PM notifiers use raw spinlocks) create
	 * a mmio regmap for pmu-intr-gen that uses raw spinlocks instead of
	 * syscon provided regmap.
	 */
	ret = of_address_to_resource(intr_gen_node, 0, &intrgen_res);
	virt_addr = devm_ioremap(dev, intrgen_res.start,
				 resource_size(&intrgen_res));
	if (!virt_addr)
		return -ENOMEM;

	pmu_context->pmuintrgen = devm_regmap_init_mmio(dev, virt_addr,
							&regmap_pmu_intr);
	if (IS_ERR(pmu_context->pmuintrgen)) {
		dev_err(dev, "failed to initialize pmu-intr-gen regmap\n");
		return PTR_ERR(pmu_context->pmuintrgen);
	}

	/* register custom mmio regmap with syscon */
	ret = of_syscon_register_regmap(intr_gen_node,
					pmu_context->pmuintrgen);
	if (ret)
		return ret;

	pmu_context->in_cpuhp = devm_bitmap_zalloc(dev, num_possible_cpus(),
						   GFP_KERNEL);
	if (!pmu_context->in_cpuhp)
		return -ENOMEM;

	/* set PMU to power on */
	for_each_online_cpu(cpu)
		gs101_cpuhp_pmu_online(cpu);

	/* register CPU hotplug callbacks */
	pmu_context->cpuhp_prepare_state = CPUHP_INVALID;
	pmu_context->cpuhp_online_state = CPUHP_INVALID;

	ret = cpuhp_setup_state(CPUHP_BP_PREPARE_DYN, "soc/exynos-pmu:prepare",
				gs101_cpuhp_pmu_online, NULL);
	if (ret < 0)
		return ret;

	pmu_context->cpuhp_prepare_state = ret;

	ret = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN, "soc/exynos-pmu:online",
				NULL, gs101_cpuhp_pmu_offline);
	if (ret < 0)
		goto clean_cpuhp_state_prepare;

	pmu_context->cpuhp_online_state = ret;

	/* register CPU PM notifiers for cpuidle */
	ret = cpu_pm_register_notifier(&gs101_cpu_pm_notifier);
	if (ret)
		goto clean_cpuhp_states;

	ret = register_reboot_notifier(&exynos_cpupm_reboot_nb);
	if (!ret)
		/* Success */
		return ret;

	cpu_pm_unregister_notifier(&gs101_cpu_pm_notifier);

clean_cpuhp_states:
	cpuhp_remove_state(pmu_context->cpuhp_online_state);
	pmu_context->cpuhp_online_state = CPUHP_INVALID;

clean_cpuhp_state_prepare:
	cpuhp_remove_state(pmu_context->cpuhp_prepare_state);
	pmu_context->cpuhp_prepare_state = CPUHP_INVALID;

	return ret;
}

static void destroy_cpuhp_and_cpuidle(void)
{
	cpu_pm_unregister_notifier(&gs101_cpu_pm_notifier);
	unregister_reboot_notifier(&exynos_cpupm_reboot_nb);

	if (pmu_context->cpuhp_prepare_state != CPUHP_INVALID)
		cpuhp_remove_state(pmu_context->cpuhp_prepare_state);
	if (pmu_context->cpuhp_online_state != CPUHP_INVALID)
		cpuhp_remove_state(pmu_context->cpuhp_online_state);
}

static int exynos_pmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regmap_config pmu_regmcfg;
	struct regmap *regmap;
	struct resource *res;
	int ret;

	pmu_base_addr = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pmu_base_addr))
		return PTR_ERR(pmu_base_addr);

	pmu_context = devm_kzalloc(&pdev->dev,
			sizeof(struct exynos_pmu_context),
			GFP_KERNEL);
	if (!pmu_context)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;

	pmu_context->pmu_data = of_device_get_match_data(dev);

	/* For SoCs that secure PMU register writes use custom regmap */
	if (pmu_context->pmu_data && pmu_context->pmu_data->pmu_secure) {
		pmu_regmcfg = regmap_smccfg;
		pmu_regmcfg.max_register = resource_size(res) -
					   pmu_regmcfg.reg_stride;
		pmu_regmcfg.wr_table = pmu_context->pmu_data->wr_table;
		pmu_regmcfg.rd_table = pmu_context->pmu_data->rd_table;

		/* Need physical address for SMC call */
		regmap = devm_regmap_init(dev, NULL,
					  (void *)(uintptr_t)res->start,
					  &pmu_regmcfg);

		if (IS_ERR(regmap))
			return dev_err_probe(&pdev->dev, PTR_ERR(regmap),
					     "regmap init failed\n");

		ret = of_syscon_register_regmap(dev->of_node, regmap);
		if (ret)
			return ret;
	} else {
		/* let syscon create mmio regmap */
		regmap = syscon_node_to_regmap(dev->of_node);
		if (IS_ERR(regmap))
			return dev_err_probe(&pdev->dev, PTR_ERR(regmap),
					     "syscon_node_to_regmap failed\n");
	}

	pmu_context->pmureg = regmap;
	pmu_context->dev = dev;
	raw_spin_lock_init(&pmu_context->cpupm_lock);
	pmu_context->sys_inreboot = false;
	pmu_context->sys_insuspend = false;

	if (pmu_context->pmu_data && pmu_context->pmu_data->pmu_cpuhp) {
		ret = setup_cpuhp_and_cpuidle(dev);
		if (ret)
			return ret;
		/* Lokal (Pixel 6, S.2.3): Suspend-to-RAM wie Androids SYS_SLEEP */
		ret = gs101_sleep_init(dev, regmap);
		if (ret)
			return ret;
	}

	if (pmu_context->pmu_data && pmu_context->pmu_data->pmu_init)
		pmu_context->pmu_data->pmu_init();

	platform_set_drvdata(pdev, pmu_context);

	ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_NONE, exynos_pmu_devs,
				   ARRAY_SIZE(exynos_pmu_devs), NULL, 0, NULL);
	if (ret) {
		if (pmu_context->pmu_data && pmu_context->pmu_data->pmu_cpuhp)
			destroy_cpuhp_and_cpuidle();

		return ret;
	}

	if (devm_of_platform_populate(dev))
		dev_err(dev, "Error populating children, reboot and poweroff might not work properly\n");

	dev_dbg(dev, "Exynos PMU Driver probe done\n");
	return 0;
}

static int exynos_cpupm_suspend_noirq(struct device *dev)
{
	/*
	 * Pixel 6 (S.1): Bei s2idle schlafen die CPUs per cpuidle in C2 und
	 * brauchen dafür weiter CPU_INFORM und die Weck-Freigabe im
	 * PMU-Interrupt-Generator – sonst weckt kein Interrupt die CPU mehr
	 * (zufälliger Hänger, ~1 von 5 Schläfen). Nur Plattform-Suspend
	 * (deep, CPUs per Hotplug aus) übergibt an ACPM.
	 */
	if (pm_suspend_target_state == PM_SUSPEND_TO_IDLE) {
		raw_spin_lock(&pmu_context->cpupm_lock);
		gs101_tief_reset();
		pmu_context->in_s2idle = true;
		gs101_s2idle_zahl++;
		raw_spin_unlock(&pmu_context->cpupm_lock);
		return 0;
	}

	raw_spin_lock(&pmu_context->cpupm_lock);
	pmu_context->sys_insuspend = true;
	raw_spin_unlock(&pmu_context->cpupm_lock);
	return 0;
}

static int exynos_cpupm_resume_noirq(struct device *dev)
{
	raw_spin_lock(&pmu_context->cpupm_lock);
	pmu_context->sys_insuspend = false;
	pmu_context->in_s2idle = false;
	gs101_tief_reset();
	raw_spin_unlock(&pmu_context->cpupm_lock);
	return 0;
}

static const struct dev_pm_ops cpupm_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(exynos_cpupm_suspend_noirq,
				  exynos_cpupm_resume_noirq)
};

static struct platform_driver exynos_pmu_driver = {
	.driver  = {
		.name   = "exynos-pmu",
		.of_match_table = exynos_pmu_of_device_ids,
		.pm = pm_sleep_ptr(&cpupm_pm_ops),
	},
	.probe = exynos_pmu_probe,
};

static int __init exynos_pmu_init(void)
{
	return platform_driver_register(&exynos_pmu_driver);

}
postcore_initcall(exynos_pmu_init);

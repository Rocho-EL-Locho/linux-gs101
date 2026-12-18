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
#include <linux/cpuidle.h>
#include <linux/debugfs.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/jump_label.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/seq_file.h>
#include <linux/smp.h>
#include <linux/timekeeping.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/mfd/core.h>
#include <linux/mfd/syscon.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/moduleparam.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/suspend.h>

#include <linux/soc/samsung/exynos-regs-pmu.h>
#include <linux/soc/samsung/exynos-pmu.h>

#include "exynos-pmu.h"

/*
 * Local (Pixel 6): CPD at runtime, one mode per cluster like Android's
 * struct power_mode (exynos-cpupm.c) including counters for the debugfs view.
 */
struct gs101_cpd_modus {
	bool ruht;		/* Modus betreten (Android: CPUPM_STATE_IDLE) */
	u64 seit_ns;		/* time of entry */
	u64 eintritte;		/* Android: entry_count */
	u64 zeit_ns;		/* Android: residency_time */
	u64 hinweise;		/* entries for which the CPD hint was written */
	u64 kurz;		/* entries shorter than the target residency */
	u64 versuche;		/* C2 entries of a core that were checked */
	u64 wach;		/* rejected: a core of the cluster is not idle */
	u64 knapp;		/* rejected: next timer closer than the target time */
	u64 letzter;		/* abgelehnt: anderer Kern meldet gerade CPD/SICD */
	/* nur Systemmodus (SICD) */
	u64 gesperrt;		/* abgelehnt: Modus gesperrt (Android: mode->disable) */
	u64 cluster;		/* abgelehnt: Cluster 1/2 nicht betreten (cluster_busy) */
	u64 ip;			/* rejected: idle-ip busy (ip_busy) */
	u64 ungeleert;		/* abgelehnt: ACPM-Kanal 0 nicht geleert */
	u64 abbrueche;		/* Austritte mit Abbruch-Merker (Android: cancel_count) */
	u64 notifier;		/* abgelehnt: SICD-Notifier lehnte ab */
};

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
	/* Local (Pixel 6, S.2.2): CPD/SICD in s2idle, protected by cpupm_lock */
	bool in_s2idle;
	unsigned long tief_idle;	/* CPUs in C2 (via CPU_PM_ENTER) */
	int tief_cpd[3];		/* CPU that reported CPD for cluster 1/2, else -1 */
	bool tief_sicd;
	/* Local (Pixel 6): CPD at runtime and dry run, protected by cpupm_lock */
	bool betr_aktiv;		/* accounting active (switch or counting on) */
	bool betr_zaehlen;		/* dry run: decide and count */
	unsigned int betr_maske;	/* Bit je Cluster: CPD-Hinweis wirklich schreiben */
	unsigned long betr_idle;	/* CPUs im C2 (Android: CPUPM_STATE_IDLE je Kern) */
	ktime_t betr_timer[8];		/* next timer per CPU at C2 entry */
	struct gs101_cpd_modus betr[3];	/* Index = Cluster; Cluster 0 bleibt unbenutzt */
	bool betr_sys_zaehlen;		/* SICD-Trockenlauf */
	bool betr_sys_echt;		/* SICD im Betrieb wirklich betreten */
	bool betr_sys_hinweis;		/* SICD-Hinweis und Weckmasken geschrieben */
	struct gs101_cpd_modus betr_sys;	/* Systemmodus SICD */
	u64 betr_start_ns, betr_stop_ns;	/* start/end of the running count */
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
 * Local (Pixel 6, S.2.2): deeper idle states in s2idle like Android's
 * exynos-cpupm (soc/gs, flexpmu_cal_*_gs101.h). The last idle core of a
 * cluster reports CPD (cluster 1 = CPU 4-5, cluster 2 = CPU 6-7; never cluster 0),
 * the last idle core overall reports SICD (System Idle Clock Down) with
 * Android's wakeup configuration. The ACPM firmware does the rest.
 * gs101_tief: 0 = C2 only (mainline), 1 = + CPD, 2 = + SICD. Only in s2idle
 * and only if C2 is allowed during sleep (hook: C2_IM_SCHLAF=an).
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
/* Diagnostics (S.2.2): s2idle passes, CPU_PM_ENTER in s2idle, CPUs seen (bitmask) */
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

/* CPU_PM_ENTER in s2idle, after the C2 hint; IRQs off, cpupm_lock held */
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

	/* CPD: all online cores of the cluster are idle, nobody has reported yet */
	if (cl && c->tief_cpd[cl] < 0 &&
	    !(online & gs101_cluster_maske(cl) & ~c->tief_idle)) {
		c->tief_cpd[cl] = cpu;
		hinweis = CPU_INFORM_CPD;
		gs101_cpd_zahl++;
	}

	/* SICD: all online cores idle, cluster 1/2 off (reported or without online cores) */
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
 * CPU_PM_EXIT, before clearing the hint; IRQs off, cpupm_lock held.
 * The first core to wake up cleans up SICD - always like Android's
 * earlywkup_sicd (superset of exit_sicd), so the cancel flag of the
 * EL3 page 0xBFFFF000 stays unread.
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
	/* Only the reporting core itself withdraws its report (no double CPD) */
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
 * Local (Pixel 6): idle-ip like Android's exynos-cpupm (exynos-cpupm.c, section
 * IDLE_IP). Devices register with exynos_get_idle_ip_index() (initial state
 * busy) and then report busy/idle. In addition, as on Android
 * (gs101-cpu.dtsi: idle-ip { extern-idle-ip = "dbg_core"; }), there is an external
 * idle-ip: PMU IDLE_IP(0), busy while it is 0. If any of them is
 * busy, SICD is blocked. A fixed array instead of Android's list; the
 * index is the position, there is no unregistering, as on Android; an already
 * known name gets its entry back.
 */
#define GS101_IDLE_IP_MAX	64

struct gs101_idle_ip {
	const char *name;
	unsigned int pmu_offset;	/* nur extern */
	bool extern_ip;
	bool ruhend;			/* nur normal: zuletzt gemeldeter Zustand */
	u32 beschaeftigt;		/* Android: busy_count */
};

static struct gs101_idle_ip gs101_idle_ip[GS101_IDLE_IP_MAX];
static unsigned int gs101_idle_ip_zahl;
static u32 gs101_idle_ip_pruefungen;		/* Android: idle_ip_check_count */
static DEFINE_RAW_SPINLOCK(gs101_idle_ip_lock);

static int gs101_idle_ip_anlegen(const char *name, bool extern_ip, unsigned int pmu_offset)
{
	const char *kopie = kstrdup_const(name, GFP_KERNEL);
	unsigned long flags;
	int index = -ENOSPC;

	if (!kopie)
		return -ENOMEM;

	raw_spin_lock_irqsave(&gs101_idle_ip_lock, flags);
	/*
	 * Deviation from Android: a name that is already registered (repeated
	 * probe after -EPROBE_DEFER, module reloaded) gets its old
	 * entry back, again as busy - otherwise the old entry
	 * would be orphaned and the array would fill up.
	 */
	for (index = 0; index < gs101_idle_ip_zahl; index++) {
		if (gs101_idle_ip[index].extern_ip == extern_ip &&
		    !strcmp(gs101_idle_ip[index].name, kopie)) {
			gs101_idle_ip[index].ruhend = false;
			raw_spin_unlock_irqrestore(&gs101_idle_ip_lock, flags);
			kfree_const(kopie);
			return index;
		}
	}
	index = -ENOSPC;
	if (gs101_idle_ip_zahl < GS101_IDLE_IP_MAX) {
		index = gs101_idle_ip_zahl++;
		gs101_idle_ip[index] = (struct gs101_idle_ip) {
			.name = kopie,
			.pmu_offset = pmu_offset,
			.extern_ip = extern_ip,
			.ruhend = false,
		};
	}
	raw_spin_unlock_irqrestore(&gs101_idle_ip_lock, flags);

	if (index < 0) {
		pr_err("exynos-pmu: idle-ip %s: Verzeichnis voll\n", kopie);
		kfree_const(kopie);
	}

	return index;
}

/* Android exynos_get_idle_ip_index(): new idle-ip, initial state busy */
int exynos_get_idle_ip_index(const char *name)
{
	return gs101_idle_ip_anlegen(name, false, 0);
}
EXPORT_SYMBOL_GPL(exynos_get_idle_ip_index);

/* Android exynos_update_ip_idle_status(): idle 0 = busy, 1 = idle */
void exynos_update_ip_idle_status(int index, int idle)
{
	unsigned long flags;

	if (index < 0)
		return;

	raw_spin_lock_irqsave(&gs101_idle_ip_lock, flags);
	if (index < gs101_idle_ip_zahl && !gs101_idle_ip[index].extern_ip)
		gs101_idle_ip[index].ruhend = idle != EXYNOS_IDLE_IP_BESCHAEFTIGT;
	raw_spin_unlock_irqrestore(&gs101_idle_ip_lock, flags);
}
EXPORT_SYMBOL_GPL(exynos_update_ip_idle_status);

/* Android __ip_busy(); Lock gehalten */
static bool gs101_idle_ip_ist_beschaeftigt(struct gs101_idle_ip *ip)
{
	u32 wert = 0;

	if (!ip->extern_ip)
		return !ip->ruhend;
	if (!pmu_context || regmap_read(pmu_context->pmureg, ip->pmu_offset, &wert))
		return true;

	return !wert;
}

/* Android ip_busy() with cpupm_profile_idle_ip(); IRQs off */
static bool gs101_idle_ip_beschaeftigt(void)
{
	bool beschaeftigt = false;
	unsigned int i;

	raw_spin_lock(&gs101_idle_ip_lock);
	gs101_idle_ip_pruefungen++;
	for (i = 0; i < gs101_idle_ip_zahl; i++) {
		if (gs101_idle_ip_ist_beschaeftigt(&gs101_idle_ip[i])) {
			gs101_idle_ip[i].beschaeftigt++;
			beschaeftigt = true;
		}
	}
	raw_spin_unlock(&gs101_idle_ip_lock);

	return beschaeftigt;
}

/*
 * Android disable_power_mode()/enable_power_mode() for POWERMODE_TYPE_SYSTEM
 * (the AoC driver blocks SICD for 2 s during firmware start). When blocking,
 * the idle cores are woken as in __disable_power_mode(), so that an
 * entered mode has been left.
 */
static atomic_t gs101_sicd_sperre = ATOMIC_INIT(0);

void exynos_cpupm_sicd_sperren(void)
{
	if (atomic_inc_return(&gs101_sicd_sperre) == 1)
		wake_up_all_idle_cpus();
}
EXPORT_SYMBOL_GPL(exynos_cpupm_sicd_sperren);

void exynos_cpupm_sicd_freigeben(void)
{
	WARN_ON_ONCE(atomic_dec_return(&gs101_sicd_sperre) < 0);
}
EXPORT_SYMBOL_GPL(exynos_cpupm_sicd_freigeben);

/*
 * SICD notifier like Android's exynos-cpupm (section Notifier): participants
 * (UART with RTS control) are called before SICD entry and after
 * exit, in the idle path with IRQs off. If one rejects the entry,
 * it stays at C2/CPD.
 */
static DEFINE_RWLOCK(gs101_sicd_notifier_lock);
static RAW_NOTIFIER_HEAD(gs101_sicd_notifier_kette);

int exynos_sicd_notifier_register(struct notifier_block *nb)
{
	unsigned long flags;
	int ret;

	write_lock_irqsave(&gs101_sicd_notifier_lock, flags);
	ret = raw_notifier_chain_register(&gs101_sicd_notifier_kette, nb);
	write_unlock_irqrestore(&gs101_sicd_notifier_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(exynos_sicd_notifier_register);

/* Unregistering waits via the write lock until no idle path is calling anymore */
int exynos_sicd_notifier_unregister(struct notifier_block *nb)
{
	unsigned long flags;
	int ret;

	write_lock_irqsave(&gs101_sicd_notifier_lock, flags);
	ret = raw_notifier_chain_unregister(&gs101_sicd_notifier_kette, nb);
	write_unlock_irqrestore(&gs101_sicd_notifier_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(exynos_sicd_notifier_unregister);

static int gs101_sicd_notify(int ereignis, int v)
{
	int ret;

	read_lock(&gs101_sicd_notifier_lock);
	ret = raw_notifier_call_chain(&gs101_sicd_notifier_kette, ereignis, &v);
	read_unlock(&gs101_sicd_notifier_lock);

	return notifier_to_errno(ret);
}

/*
 * Local (Pixel 6): CPD at runtime like Android's exynos-cpupm
 * (quellen/soc/gs/drivers/soc/google/exynos-cpupm.c, modes cpd_cl1/cpd_cl2 from
 * gs101-cpu.dtsi). When a core enters C2, it checks like entry_allow() whether its
 * cluster may be powered down: every online core of the cluster is idle, the
 * next timer of each of these cores is at least the target residency away and
 * no other core of the cluster is itself reporting CPD/SICD while it is
 * still powered. Then it writes the hint CPD instead of C2 into its CPU_INFORM
 * (cal_cluster_disable); the ACPM firmware does the rest. The
 * first core of the cluster to wake up ends the mode; its hint is cleared in
 * __gs101_cpu_pmu_online() (cal_cluster_enable/cal_cpu_enable).
 *
 * gs101_cpd_betrieb: bit 1 = cluster 1 (CPU 4-5), bit 2 = cluster 2
 * (CPU 6-7); never cluster 0 (Android lacks entry-allowed). Default 0.
 * gs101_cpd_zaehlen: dry run - the same decision, but without the hint;
 * counters and times in debugfs gs101-cpupm/time_in_state.
 *
 * If both are off, the idle path stays as before except for a static branch.
 * Nothing is decided during system sleep (Android: system_suspended);
 * in the s2idle loop only gs101_tief (above) applies.
 *
 * gs101_sicd_zaehlen: dry run of the system mode SICD (Android: mode "sicd",
 * all cores, target residency 10 ms) - entry_allow() including cluster_busy() and
 * ip_busy() and the ACPM flush check, but without the hint and without
 * wakeup masks. Also enables CPD counting (cluster_busy() needs it).
 *
 * Deviations from Android: the cancel flag of the EL3 page is not
 * read, cancel_count stays 0 and cancelled entries count with their
 * duration; the scheduler callback set_cluster_enabled_cb has no counterpart.
 */
#define GS101_CPD_ZIELZEIT_US	10000			/* Android: target-residency */
#define GS101_CPD_ERLAUBT	(BIT(1) | BIT(2))	/* Android: entry-allowed */

static DEFINE_STATIC_KEY_FALSE(gs101_betrieb_key);
static DEFINE_MUTEX(gs101_betrieb_mutex);	/* switch, counting, static branch */
static bool gs101_betrieb_bereit;
static unsigned int gs101_cpd_betrieb;
static bool gs101_cpd_zaehlen;
static bool gs101_sicd_zaehlen;
static bool gs101_sicd_betrieb;

/*
 * Step 4 of the plan: cancel flag of the EL3 page like Android's nscode_base
 * (exynos-cpupm.c: ioremap(0xBFFFF000), core state +0x2C + 4 * cpu, bit 5 =
 * CANCEL_FLAG). Mapped in the PMU probe like Android (gs101_betrieb_init, from
 * r272), only if the page is not in Linux RAM. Without the flag every
 * exit counts as a cancel and goes through earlywkup_sicd (superset of exit_sicd,
 * as in s2idle).
 */
#define GS101_NSCODE_BASE		0xBFFFF000
#define GS101_NSCODE_CPU_STATE(cpu)	(0x2C + 4 * (cpu))
#define GS101_NSCODE_CANCEL		BIT(5)
static void __iomem *gs101_nscode;
static unsigned int gs101_cpd_zielzeit_us = GS101_CPD_ZIELZEIT_US;
module_param(gs101_cpd_zielzeit_us, uint, 0644);
MODULE_PARM_DESC(gs101_cpd_zielzeit_us,
		 "gs101 CPD im Betrieb: Zielzeit in µs (Android: target-residency, 10000)");

/* Android pmucal_is_lastcore_detecting(): hint CPD/SICD and core still powered */
static bool gs101_letzter_kern_meldet(unsigned int cpu)
{
	static const unsigned int basis[] = {
		GS101_CLUSTER0_OFFSET, GS101_CLUSTER1_OFFSET, GS101_CLUSTER2_OFFSET,
	};
	static const unsigned int erster[] = { 0, 4, 6 };
	int cl = gs101_cluster(cpu);
	u32 hinweis = 0, status = 0;

	regmap_read(pmu_context->pmureg, GS101_CPU_INFORM(cpu), &hinweis);
	regmap_read(pmu_context->pmureg,
		    GS101_CLUSTER_CPU_STATUS(basis[cl], cpu - erster[cl]), &status);
	if (!(status & BIT(0)))
		return false;

	return hinweis == CPU_INFORM_CPD || hinweis == CPU_INFORM_SICD;
}

/* Modus verlassen und Dauer buchen (Android: cpupm_profile_end, set_state_busy) */
static void gs101_betrieb_modus_ende(struct gs101_cpd_modus *m)
	__must_hold(&pmu_context->cpupm_lock)
{
	u64 dauer = ktime_get_mono_fast_ns() - m->seit_ns;

	m->ruht = false;
	m->zeit_ns += dauer;
	if (dauer < (u64)READ_ONCE(gs101_cpd_zielzeit_us) * NSEC_PER_USEC)
		m->kurz++;
}

/* Android cpus_busy(): a core from kerne is not idle or its timer is too close */
static bool gs101_kerne_wach(unsigned long kerne, struct gs101_cpd_modus *m)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;
	s64 ziel = READ_ONCE(gs101_cpd_zielzeit_us);
	unsigned int i;
	ktime_t jetzt;

	if (kerne & ~c->betr_idle) {
		m->wach++;
		return true;
	}
	jetzt = ktime_get();
	for_each_set_bit(i, &kerne, 8) {
		if (ktime_to_us(ktime_sub(c->betr_timer[i], jetzt)) < ziel) {
			m->knapp++;
			return true;
		}
	}

	return false;
}

/* Android cpus_last_core_detecting() */
static bool gs101_anderer_meldet(unsigned int cpu, unsigned long kerne,
				 struct gs101_cpd_modus *m)
{
	unsigned int i;

	for_each_set_bit(i, &kerne, 8) {
		if (i != cpu && gs101_letzter_kern_meldet(i)) {
			m->letzter++;
			return true;
		}
	}

	return false;
}

/* Modus betreten buchen (Android: set_state_idle, cpupm_profile_begin) */
static void gs101_betrieb_modus_beginn(struct gs101_cpd_modus *m)
	__must_hold(&pmu_context->cpupm_lock)
{
	/*
	 * Already entered means: a core was added via hotplug without any
	 * core having woken up. Android then counts anew; here book the duration first.
	 */
	if (m->ruht)
		gs101_betrieb_modus_ende(m);
	m->ruht = true;
	m->seit_ns = ktime_get_mono_fast_ns();
	m->eintritte++;
}

static void gs101_betrieb_cluster(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;
	int cl = gs101_cluster(cpu);
	struct gs101_cpd_modus *m = &c->betr[cl];
	unsigned long kerne;

	/* entry_allow(): Modus gesperrt bzw. Kern nicht in entry-allowed */
	if (!(BIT(cl) & GS101_CPD_ERLAUBT))
		return;
	if (!(c->betr_maske & BIT(cl)) && !c->betr_zaehlen)
		return;
	m->versuche++;

	/* cpus_busy(): jeder Online-Kern des Clusters ruht, Timer weit genug */
	kerne = cpumask_bits(cpu_online_mask)[0] & gs101_cluster_maske(cl);
	if (gs101_kerne_wach(kerne, m))
		return;
	if (gs101_anderer_meldet(cpu, kerne, m))
		return;

	/* enter_power_mode(): cal_cluster_disable() = Hinweis CPD im eigenen CPU_INFORM */
	if (c->betr_maske & BIT(cl)) {
		regmap_write(c->pmureg, GS101_CPU_INFORM(smp_processor_id()), CPU_INFORM_CPD);
		m->hinweise++;
	}
	gs101_betrieb_modus_beginn(m);
}

/*
 * System mode SICD as dry run: entry_allow() for "sicd" (siblings and
 * entry-allowed = all cores, target residency as for the clusters) and
 * enter_power_mode() up to just before cal_pm_enter(SYS_SICD). No hint, no
 * wakeup masks; the SICD notifier has no participants in the port yet.
 */
static void gs101_betrieb_system(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;
	struct gs101_cpd_modus *m = &c->betr_sys;
	unsigned long kerne = cpumask_bits(cpu_online_mask)[0] & 0xff;
	int cl;

	m->versuche++;
	if (atomic_read(&gs101_sicd_sperre)) {
		m->gesperrt++;
		return;
	}
	if (gs101_kerne_wach(kerne, m))
		return;
	if (gs101_anderer_meldet(cpu, kerne, m))
		return;
	/* system_busy(): cluster_busy() - every cluster mode except the boot core's entered */
	for (cl = 1; cl < ARRAY_SIZE(c->betr); cl++) {
		if ((kerne & gs101_cluster_maske(cl)) && !c->betr[cl].ruht) {
			m->cluster++;
			return;
		}
	}
	/* ... and ip_busy() */
	if (gs101_idle_ip_beschaeftigt()) {
		m->ip++;
		return;
	}
	/* enter_power_mode(): system_disabled, is_acpm_ipc_flushed() (wirklich: bis 5 ms warten) */
	if (m->ruht)
		return;
	if (!exynos_acpm_fvp_geleert(c->betr_sys_echt)) {
		m->ungeleert++;
		return;
	}
	/*
	 * exynos_sicd_notify(SICD_ENTER) (participant: BT UART with RTS control),
	 * then cal_pm_enter(SYS_SICD): hint 3 in the own CPU_INFORM (save_sicd
	 * and enter_sicd are empty); then set_wakeup_mask() including EINT masks.
	 */
	if (c->betr_sys_echt) {
		unsigned int i;

		if (gs101_sicd_notify(EXYNOS_SICD_ENTER, 0)) {
			m->notifier++;
			return;
		}
		regmap_write(c->pmureg, GS101_CPU_INFORM(smp_processor_id()), CPU_INFORM_SICD);
		regmap_write(c->pmureg, GS101_WAKEUP_STAT, 0);
		regmap_write(c->pmureg, GS101_WAKEUP_INT_EN, GS101_SICD_WAKEUP);
		regmap_write(c->pmureg, GS101_WAKEUP2_STAT, 0);
		regmap_write(c->pmureg, GS101_WAKEUP2_INT_EN, GS101_SICD_WAKEUP2);
		for (i = 0; i < 3; i++)
			regmap_write(c->pmureg, GS101_EINT_WAKEUP_MASK + 4 * i,
				     gs101_eint_weckmaske(i));
		c->betr_sys_hinweis = true;
		m->hinweise++;
	}
	gs101_betrieb_modus_beginn(m);
}

/*
 * exit_power_mode(SYSTEM) for the first core to wake up: with cancel flag
 * cal_pm_earlywakeup(SYS_SICD) = earlywkup_sicd, else cal_pm_exit(SYS_SICD) =
 * exit_sicd (flexpmu_cal_system_gs101.h); then exynos_sicd_notify(SICD_EXIT).
 * __gs101_cpu_pmu_online() clears the core's CPU_INFORM right afterwards.
 */
static void gs101_sicd_verlassen(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;
	void __iomem *ns = READ_ONCE(gs101_nscode);
	bool abbruch = true;

	if (ns)
		abbruch = readl_relaxed(ns + GS101_NSCODE_CPU_STATE(cpu)) & GS101_NSCODE_CANCEL;

	regmap_write(c->pmureg, GS101_WAKEUP_INT_EN, 0);
	regmap_write(c->pmureg, GS101_WAKEUP2_INT_EN, 0);
	gs101_ausstehend_loeschen(GS101_GRP27_INTR_BID_UPEND, GS101_GRP27_INTR_BID_CLEAR, ~0U);
	gs101_ausstehend_loeschen(GS101_GRP31_INTR_BID_UPEND, GS101_GRP31_INTR_BID_CLEAR, ~0U);
	if (abbruch) {
		regmap_update_bits(c->pmureg, GS101_SYSTEM_CTRL, BIT(14), 0);
		gs101_ausstehend_loeschen(GS101_GRP4_INTR_BID_UPEND, GS101_GRP4_INTR_BID_CLEAR, BIT(0));
		if (ns)
			c->betr_sys.abbrueche++;
	}
	c->betr_sys_hinweis = false;
	gs101_sicd_notify(EXYNOS_SICD_EXIT, abbruch);
}

/*
 * debugfs gs101-cpupm/sicd_notify (step 7, acceptance test without SICD): "1" calls
 * the participants as before a SICD entry, "0" as after the exit -
 * with IRQs off as in the idle path.
 */
static ssize_t gs101_sicd_notify_write(struct file *f, const char __user *buf,
				       size_t len, loff_t *pos)
{
	unsigned long flags;
	bool an;
	int ret;

	ret = kstrtobool_from_user(buf, len, &an);
	if (ret)
		return ret;

	/* as in the idle path: IRQs off, cpupm_lock held (no race with SICD) */
	raw_spin_lock_irqsave(&pmu_context->cpupm_lock, flags);
	ret = gs101_sicd_notify(an ? EXYNOS_SICD_ENTER : EXYNOS_SICD_EXIT, 0);
	raw_spin_unlock_irqrestore(&pmu_context->cpupm_lock, flags);

	return ret ?: len;
}

static const struct file_operations gs101_sicd_notify_fops = {
	.write = gs101_sicd_notify_write,
	.llseek = noop_llseek,
};

/*
 * CPU_PM_ENTER outside system sleep, after the C2 hint; IRQs off,
 * cpupm_lock held. Corresponds to exynos_cpupm_enter() from set_state_idle():
 * first the cluster mode, then the system mode.
 */
static void gs101_betrieb_enter(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;
	struct cpuidle_device *dev = cpuidle_get_device();

	/* The static branch may briefly lag behind switching off */
	if (!c->betr_aktiv)
		return;

	/*
	 * Android copies dev->next_hrtimer in the vendor hook at idle entry;
	 * cpuidle_enter() sets the field before entry and to 0 afterwards. Without
	 * a cpuidle device, 0 = timer due immediately = no CPD.
	 */
	c->betr_timer[cpu] = dev ? READ_ONCE(dev->next_hrtimer) : 0;
	__set_bit(cpu, &c->betr_idle);

	gs101_betrieb_cluster(cpu);
	if (c->betr_sys_zaehlen)
		gs101_betrieb_system(cpu);
}

/*
 * CPU_PM_EXIT, before clearing the hint; IRQs off, cpupm_lock held.
 * Corresponds to exynos_cpupm_exit(): the first core to wake up ends the mode.
 */
static void gs101_betrieb_exit(unsigned int cpu)
	__must_hold(&pmu_context->cpupm_lock)
{
	struct exynos_pmu_context *c = pmu_context;
	struct gs101_cpd_modus *m = &c->betr[gs101_cluster(cpu)];

	if (m->ruht)
		gs101_betrieb_modus_ende(m);
	if (c->betr_sys.ruht) {
		if (c->betr_sys_hinweis)
			gs101_sicd_verlassen(cpu);
		gs101_betrieb_modus_ende(&c->betr_sys);
	}
	__clear_bit(cpu, &c->betr_idle);
}

static void gs101_betrieb_nichts(void *unbenutzt)
{
}

/*
 * Apply switch and counting. Accounting starts empty on every
 * enable: cores that are currently idle count as awake until their next
 * C2 entry. Then, like Android's __disable_power_mode() and
 * __enable_power_mode(), wake the cores of clusters 1/2 so that an
 * entered mode has been left when the call returns.
 */
static void gs101_betrieb_anwenden(void)
{
	struct exynos_pmu_context *c = pmu_context;
	bool sys = gs101_sicd_zaehlen || gs101_sicd_betrieb;
	bool an = gs101_cpd_betrieb || gs101_cpd_zaehlen || sys;
	unsigned int cpu, cl;
	unsigned long flags;
	bool war;

	lockdep_assert_held(&gs101_betrieb_mutex);
	if (!gs101_betrieb_bereit)
		return;

	raw_spin_lock_irqsave(&c->cpupm_lock, flags);
	war = c->betr_aktiv;
	if (an != war) {
		c->betr_idle = 0;
		if (an) {
			unsigned int i;

			memset(c->betr, 0, sizeof(c->betr));
			memset(&c->betr_sys, 0, sizeof(c->betr_sys));
			/* restart the idle-ip counters as well (Android: profile start) */
			raw_spin_lock(&gs101_idle_ip_lock);
			gs101_idle_ip_pruefungen = 0;
			for (i = 0; i < gs101_idle_ip_zahl; i++)
				gs101_idle_ip[i].beschaeftigt = 0;
			raw_spin_unlock(&gs101_idle_ip_lock);
			c->betr_start_ns = ktime_get_mono_fast_ns();
		} else {
			for (cl = 0; cl < ARRAY_SIZE(c->betr); cl++)
				if (c->betr[cl].ruht)
					gs101_betrieb_modus_ende(&c->betr[cl]);
			c->betr_stop_ns = ktime_get_mono_fast_ns();
		}
	}
	/* a running core has already left an entered system mode (exit) */
	WARN_ON_ONCE(c->betr_sys_hinweis);
	if (c->betr_sys.ruht && !sys)
		gs101_betrieb_modus_ende(&c->betr_sys);
	c->betr_maske = gs101_cpd_betrieb;
	c->betr_zaehlen = gs101_cpd_zaehlen || sys;
	c->betr_sys_zaehlen = sys;
	c->betr_sys_echt = gs101_sicd_betrieb;
	c->betr_aktiv = an;
	raw_spin_unlock_irqrestore(&c->cpupm_lock, flags);

	if (an && !war)
		static_branch_enable(&gs101_betrieb_key);
	else if (!an && war)
		static_branch_disable(&gs101_betrieb_key);

	for_each_online_cpu(cpu)
		smp_call_function_single(cpu, gs101_betrieb_nichts, NULL, 1);
}

static int gs101_cpd_betrieb_set(const char *val, const struct kernel_param *kp)
{
	unsigned int maske;
	int ret;

	ret = kstrtouint(val, 0, &maske);
	if (ret)
		return ret;
	if (maske & ~GS101_CPD_ERLAUBT)
		return -EINVAL;

	mutex_lock(&gs101_betrieb_mutex);
	/* SICD at runtime requires, as on Android, that both clusters are really off */
	if (gs101_sicd_betrieb && maske != GS101_CPD_ERLAUBT) {
		mutex_unlock(&gs101_betrieb_mutex);
		return -EBUSY;
	}
	gs101_cpd_betrieb = maske;
	gs101_betrieb_anwenden();
	mutex_unlock(&gs101_betrieb_mutex);

	return 0;
}

static const struct kernel_param_ops gs101_cpd_betrieb_ops = {
	.set = gs101_cpd_betrieb_set,
	.get = param_get_uint,
};
module_param_cb(gs101_cpd_betrieb, &gs101_cpd_betrieb_ops, &gs101_cpd_betrieb, 0644);
MODULE_PARM_DESC(gs101_cpd_betrieb,
		 "gs101 CPD im Betrieb wie Android: Bit 1 = Cluster 1 (CPU 4–5), Bit 2 = Cluster 2 (CPU 6–7)");

static int gs101_cpd_zaehlen_set(const char *val, const struct kernel_param *kp)
{
	bool an;
	int ret;

	ret = kstrtobool(val, &an);
	if (ret)
		return ret;

	mutex_lock(&gs101_betrieb_mutex);
	gs101_cpd_zaehlen = an;
	gs101_betrieb_anwenden();
	mutex_unlock(&gs101_betrieb_mutex);

	return 0;
}

static const struct kernel_param_ops gs101_cpd_zaehlen_ops = {
	.set = gs101_cpd_zaehlen_set,
	.get = param_get_bool,
};
module_param_cb(gs101_cpd_zaehlen, &gs101_cpd_zaehlen_ops, &gs101_cpd_zaehlen, 0644);
MODULE_PARM_DESC(gs101_cpd_zaehlen,
		 "gs101 CPD im Betrieb: Trockenlauf, nur zählen (debugfs gs101-cpupm/time_in_state)");

static int gs101_sicd_zaehlen_set(const char *val, const struct kernel_param *kp)
{
	bool an;
	int ret;

	ret = kstrtobool(val, &an);
	if (ret)
		return ret;

	mutex_lock(&gs101_betrieb_mutex);
	gs101_sicd_zaehlen = an;
	gs101_betrieb_anwenden();
	mutex_unlock(&gs101_betrieb_mutex);

	return 0;
}

static const struct kernel_param_ops gs101_sicd_zaehlen_ops = {
	.set = gs101_sicd_zaehlen_set,
	.get = param_get_bool,
};
module_param_cb(gs101_sicd_zaehlen, &gs101_sicd_zaehlen_ops, &gs101_sicd_zaehlen, 0644);
MODULE_PARM_DESC(gs101_sicd_zaehlen,
		 "gs101 SICD im Betrieb: Trockenlauf wie Android (idle-ip, ACPM-Flush), nur zählen");

/*
 * Step 9: really enter SICD at runtime (hint, wakeup masks, exit
 * as on Android). Only with gs101_cpd_betrieb = 6 (both clusters), default off.
 */
static int gs101_sicd_betrieb_set(const char *val, const struct kernel_param *kp)
{
	bool an;
	int ret;

	ret = kstrtobool(val, &an);
	if (ret)
		return ret;

	mutex_lock(&gs101_betrieb_mutex);
	if (an && gs101_cpd_betrieb != GS101_CPD_ERLAUBT) {
		mutex_unlock(&gs101_betrieb_mutex);
		return -EBUSY;
	}
	gs101_sicd_betrieb = an;
	gs101_betrieb_anwenden();
	mutex_unlock(&gs101_betrieb_mutex);

	return 0;
}

static const struct kernel_param_ops gs101_sicd_betrieb_ops = {
	.set = gs101_sicd_betrieb_set,
	.get = param_get_bool,
};
module_param_cb(gs101_sicd_betrieb, &gs101_sicd_betrieb_ops, &gs101_sicd_betrieb, 0644);
MODULE_PARM_DESC(gs101_sicd_betrieb,
		 "gs101 SICD im Betrieb wirklich betreten wie Android (nur mit gs101_cpd_betrieb=6)");

/*
 * Map the page of the cancel flag like Android's exynos_cpupm_probe
 * (ioremap(NSCODE_BASE, SZ_4K)). Since r272 in the PMU probe (gs101_betrieb_init);
 * shown to be readable on the device (r271: all core states 0x0). Under
 * gs101_betrieb_mutex.
 */
static int gs101_nscode_abbilden(bool melden)
{
	void __iomem *p;
	unsigned int cpu;
	int ret;

	lockdep_assert_held(&gs101_betrieb_mutex);
	if (gs101_nscode) {
		ret = 0;
	} else if (region_intersects(GS101_NSCODE_BASE, SZ_4K, IORESOURCE_SYSTEM_RAM,
				     IORES_DESC_NONE) != REGION_DISJOINT) {
		pr_warn("exynos-pmu: %#x liegt im Linux-RAM – Abbruch-Merker nicht nutzbar\n",
			GS101_NSCODE_BASE);
		ret = -EBUSY;
	} else {
		p = ioremap(GS101_NSCODE_BASE, SZ_4K);
		if (!p) {
			ret = -ENOMEM;
		} else {
			for (cpu = 0; melden && cpu < 8; cpu++)
				pr_info("exynos-pmu: nscode CPU%u-Zustand %#010x\n", cpu,
					readl_relaxed(p + GS101_NSCODE_CPU_STATE(cpu)));
			WRITE_ONCE(gs101_nscode, p);
			ret = 0;
		}
	}
	return ret;
}

/* write 1: map (if not yet done) and report the core states */
static int gs101_nscode_probe_set(const char *val, const struct kernel_param *kp)
{
	bool an;
	int ret;

	ret = kstrtobool(val, &an);
	if (ret || !an)
		return ret;

	mutex_lock(&gs101_betrieb_mutex);
	ret = gs101_nscode_abbilden(true);
	mutex_unlock(&gs101_betrieb_mutex);

	return ret;
}

static int gs101_nscode_probe_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(gs101_nscode) != NULL);
}

static const struct kernel_param_ops gs101_nscode_probe_ops = {
	.set = gs101_nscode_probe_set,
	.get = gs101_nscode_probe_get,
};
module_param_cb(gs101_nscode_probe, &gs101_nscode_probe_ops, NULL, 0644);
MODULE_PARM_DESC(gs101_nscode_probe,
		 "gs101: Abbruch-Merker der EL3-Seite (0xBFFFF000) prüfen und nutzen (1 schreiben)");

/* debugfs gs101-cpupm/time_in_state: Kopf und Moduszeilen im Format Androids */
static int gs101_cpupm_show(struct seq_file *s, void *unbenutzt)
{
	struct exynos_pmu_context *c = pmu_context;
	struct gs101_cpd_modus m[ARRAY_SIZE(c->betr)], sys;
	unsigned int maske, cl, i;
	unsigned long flags;
	bool aktiv, zaehlen, sys_zaehlen;
	u64 gesamt;
	u32 pruefungen;

	raw_spin_lock_irqsave(&c->cpupm_lock, flags);
	memcpy(m, c->betr, sizeof(m));
	sys = c->betr_sys;
	sys_zaehlen = c->betr_sys_zaehlen;
	aktiv = c->betr_aktiv;
	zaehlen = c->betr_zaehlen;
	maske = c->betr_maske;
	gesamt = (aktiv ? ktime_get_mono_fast_ns() : c->betr_stop_ns) - c->betr_start_ns;
	raw_spin_unlock_irqrestore(&c->cpupm_lock, flags);

	gesamt = div_u64(gesamt, NSEC_PER_USEC);
	seq_puts(s, "format : [mode] [entry_count] [cancel_count] [time] [(ratio)]\n\n");
	for (cl = 1; cl < ARRAY_SIZE(m); cl++)
		seq_printf(s, "cpd_cl%u %llu 0 %llu (%llu%%)\n", cl, m[cl].eintritte,
			   div_u64(m[cl].zeit_ns, NSEC_PER_USEC),
			   div64_u64(div_u64(m[cl].zeit_ns, NSEC_PER_USEC) * 100,
				     max(gesamt, 1ULL)));
	seq_printf(s, "%-7s %llu %llu %llu (%llu%%)\n", "sicd", sys.eintritte, sys.abbrueche,
		   div_u64(sys.zeit_ns, NSEC_PER_USEC),
		   div64_u64(div_u64(sys.zeit_ns, NSEC_PER_USEC) * 100, max(gesamt, 1ULL)));

	raw_spin_lock_irqsave(&gs101_idle_ip_lock, flags);
	pruefungen = gs101_idle_ip_pruefungen;
	raw_spin_unlock_irqrestore(&gs101_idle_ip_lock, flags);
	seq_puts(s, "\nIDLE-IP statistics (E:Extern IP)\n");
	for (i = 0; i < READ_ONCE(gs101_idle_ip_zahl); i++) {
		struct gs101_idle_ip ip;
		bool jetzt;

		raw_spin_lock_irqsave(&gs101_idle_ip_lock, flags);
		ip = gs101_idle_ip[i];
		jetzt = gs101_idle_ip_ist_beschaeftigt(&gs101_idle_ip[i]);
		raw_spin_unlock_irqrestore(&gs101_idle_ip_lock, flags);
		seq_printf(s, "* %-20s: busy %u/%u %s[jetzt %s]\n", ip.name, ip.beschaeftigt,
			   pruefungen, ip.extern_ip ? "(E) " : "",
			   jetzt ? "beschäftigt" : "ruhend");
	}
	seq_printf(s, "\n(total %lluus)\n\n", gesamt);

	seq_printf(s, "gs101_cpd_betrieb %#x, gs101_cpd_zaehlen %d, Zielzeit %u us, Zählung %s\n",
		   maske, zaehlen, READ_ONCE(gs101_cpd_zielzeit_us),
		   aktiv ? "läuft" : "steht");
	for (cl = 1; cl < ARRAY_SIZE(m); cl++) {
		u32 status = 0;

		/* Android cal_cluster_status(): Bit 0 = Cluster versorgt */
		regmap_read(c->pmureg, GS101_CLUSTER_NONCPU_STATUS(cl), &status);
		seq_printf(s,
			   "cpd_cl%u: versuche %llu, kern_wach %llu, timer_knapp %llu, letzter_kern %llu, eintritte %llu, mit_hinweis %llu, kuerzer_als_ziel %llu, noncpu_status %#x\n",
			   cl, m[cl].versuche, m[cl].wach, m[cl].knapp, m[cl].letzter,
			   m[cl].eintritte, m[cl].hinweise, m[cl].kurz, status);
	}
	seq_printf(s,
		   "sicd (Zählung %s, wirklich %s, Abbruch-Merker %s): versuche %llu, gesperrt %llu (Sperre %d), kern_wach %llu, timer_knapp %llu, letzter_kern %llu, cluster_wach %llu, idle_ip %llu, acpm_ungeleert %llu, notifier %llu, eintritte %llu, mit_hinweis %llu, abbrueche %llu, kuerzer_als_ziel %llu\n",
		   sys_zaehlen ? "an" : "aus", READ_ONCE(gs101_sicd_betrieb) ? "ja" : "nein",
		   READ_ONCE(gs101_nscode) ? "ja" : "nein", sys.versuche, sys.gesperrt,
		   atomic_read(&gs101_sicd_sperre), sys.wach, sys.knapp, sys.letzter,
		   sys.cluster, sys.ip, sys.ungeleert, sys.notifier, sys.eintritte, sys.hinweise,
		   sys.abbrueche,
		   sys.kurz);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs101_cpupm);

static void gs101_betrieb_init(void)
{
	/* Android gs101-cpu.dtsi: idle-ip { extern-idle-ip = "dbg_core"; } = PMU IDLE_IP(0) */
	gs101_idle_ip_anlegen("dbg_core", true, GS101_IDLE_IP(0));

	{
		struct dentry *d = debugfs_create_dir("gs101-cpupm", NULL);

		debugfs_create_file("time_in_state", 0400, d, NULL, &gs101_cpupm_fops);
		debugfs_create_file("sicd_notify", 0200, d, NULL, &gs101_sicd_notify_fops);
	}

	/* take over the switches from the kernel command line */
	mutex_lock(&gs101_betrieb_mutex);
	/* map the cancel flag in the probe like Android (before the first SICD) */
	if (gs101_nscode_abbilden(false))
		pr_warn("exynos-pmu: Abbruch-Merker nicht abgebildet – SICD-Austritt immer über earlywkup_sicd\n");
	gs101_betrieb_bereit = true;
	gs101_betrieb_anwenden();
	mutex_unlock(&gs101_betrieb_mutex);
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
	if (static_branch_unlikely(&gs101_betrieb_key))
		gs101_betrieb_exit(cpu);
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
	/* Local (S.2.3): clear the core's own hint (Android: cal_cluster_enable/cal_cpu_enable) */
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
	 * CPD/SICD only in the s2idle loop itself (s2idle_state == ENTER).
	 * in_s2idle is set from our suspend_noirq until our
	 * resume_noirq; before and after that, the noirq callbacks of other
	 * devices run. If all cores were briefly idle then, the firmware entered
	 * SICD once more after e.g. USI had already been set up again. Android
	 * blocks SICD there via idle-ip (exynos-cpupm).
	 */
	if (pmu_context->in_s2idle && gs101_tief && idle_should_enter_s2idle())
		gs101_tief_enter(cpu);
	/*
	 * CPD at runtime or dry run like Android's exynos-cpupm. Not from
	 * our suspend_noirq until our resume_noirq (Android:
	 * system_suspended); there only the path above applies.
	 */
	if (static_branch_unlikely(&gs101_betrieb_key) && !pmu_context->in_s2idle)
		gs101_betrieb_enter(cpu);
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
	 * Local (Pixel 6, S.2.3): like Android's cpuhp_cpupm_offline() ->
	 * cal_cluster_disable(): when the last core of a cluster goes offline, it
	 * reports "cluster off" (CPD) to the firmware instead of just C2. Without this,
	 * the firmware's SLEEP sequence waits for the clusters during suspend-to-RAM.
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

	case CPU_PM_ENTER_FAILED:
		/*
		 * Local (Pixel 6): a later notifier has rejected the
		 * entry, the core stays awake. With CPD at runtime or
		 * dry run it must not remain booked as idle (a
		 * sibling core would otherwise report CPD next to a running
		 * core) - so withdraw accounting and hint as on wakeup.
		 * Without the switch the old behaviour remains.
		 */
		if (static_branch_unlikely(&gs101_betrieb_key))
			return gs101_cpu_pmu_online();
		break;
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
	if (!ret) {
		/* Success */
		gs101_betrieb_init();
		return ret;
	}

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
	 * Pixel 6 (S.1): during s2idle the CPUs sleep in C2 via cpuidle and
	 * still need CPU_INFORM and the wakeup enable in the
	 * PMU interrupt generator - otherwise no interrupt wakes the CPU anymore
	 * (random hang, ~1 in 5 sleeps). Only platform suspend
	 * (deep, CPUs offlined via hotplug) hands over to ACPM.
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

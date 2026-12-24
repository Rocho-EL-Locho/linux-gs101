// SPDX-License-Identifier: GPL-2.0
//
// Exynos Generic power domain support.
//
// Copyright (c) 2012 Samsung Electronics Co., Ltd.
//		http://www.samsung.com
//
// Implementation of Exynos specific power domain control which is used in
// conjunction with runtime-pm. Support for both device-tree and non-device-tree
// based power domain support is included.

#include <linux/arm-smccc.h>
#include <linux/debugfs.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/mfd/syscon.h>
#include <linux/pm_domain.h>
#include <linux/delay.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos-pmu.h>

#define EXYNOS_SMC_CMD_PREPARE_PD_ONOFF		0x82000410
#define EXYNOS_GET_IN_PD_DOWN			0
#define EXYNOS_WAKEUP_PD_DOWN			1
#define EXYNOS_RUNTIME_PM_TZPC_GROUP		2

#define to_exynos_pd(gpd) container_of_const(gpd, struct exynos_pm_domain, pd)

/*
 * gs101: Android (cal-if pmucal_local.c) saves a register list (CMU, SYSREG)
 * before every power-off of a domain and writes it back after every power-on.
 * Without this the CMU is at reset values after power-on, and the next power-off
 * gets stuck in the PMU (STATUS stays 1) - e.g. after every system suspend, when
 * genpd switches the domains on in the noirq phase and then off again.
 */
enum gs101_pd_cal_type {
	GS101_CAL_SAVE_RESTORE,	/* read before power-off, write after power-on */
	GS101_CAL_CHECK_SKIP,	/* on restore: if the value matches, skip the next step */
	GS101_CAL_WAIT,		/* on restore: wait for the value */
	GS101_CAL_COND_WRITE,	/* before power-off: write if the condition holds */
	GS101_CAL_WRITE,	/* before power-on/after power-off: masked write */
	GS101_CAL_PMU_SET_BIT,	/* before power-on: set PMU bit no. value (pa = PMU offset) */
	GS101_CAL_DELAY,	/* before power-on: wait value µs */
};

struct gs101_pd_cal_op {
	u8 type;
	u32 pa;
	u32 mask;
	u32 value;
	u32 cond_pa;
	u32 cond_mask;
	u32 cond_value;
};

struct gs101_pd_cal {
	u32 pmu_offset;
	const struct gs101_pd_cal_op *save;
	unsigned int num_save;
	const struct gs101_pd_cal_op *pre_off;
	unsigned int num_pre_off;
	const struct gs101_pd_cal_op *pre_on;
	unsigned int num_pre_on;
	const struct gs101_pd_cal_op *post_off;
	unsigned int num_post_off;
};

#include "exynos-pd-gs101-cal.h"

#define GS101_CAL_WAIT_US	5000	/* wie pmucal_rae_wait() */
#define GS101_HSI0_PLL_CON3_PLL_USB	0x1100014c

struct exynos_pd_cal_page {
	phys_addr_t pa;
	void __iomem *va;
};

struct exynos_pm_domain_config {
	/* Value for LOCAL_PWR_CFG and STATUS fields for each domain */
	u32 local_pwr_cfg;
	u32 smc_offset;
	bool use_parent_regmap;
	const struct gs101_pd_cal *cals;
	unsigned int num_cals;
};

/*
 * Exynos specific wrapper around the generic power domain
 */
struct exynos_pm_domain {
	struct regmap *regmap;
	struct device *dev;
	struct regulator *supply;
	struct generic_pm_domain pd;
	const struct exynos_pm_domain_config *cfg;
	u32 configuration_reg;
	u32 status_reg;
	phys_addr_t ac_pa;
	/* save/restore as on Android (gs101 only) */
	const struct gs101_pd_cal *cal;
	struct exynos_pd_cal_page *cal_pages;
	unsigned int num_cal_pages;
	u32 *cal_saved;
	bool *cal_need_restore;
	unsigned int cal_restores;
	/* gs101 HSI0: USB-Schienen wie Androids exynos-pd_hsi0 */
	struct regulator *hsi0_reg[4];
	bool hsi0;		/* this is the HSI0 domain */
	bool hsi0_reg_da;	/* rails acquired (only possible after the PMIC) */
	/*
	 * Power-off skipped during system sleep (Android: power_down_ok /
	 * power_down_skipped): genpd also switches off domains with active
	 * consumers in the noirq phase - HSI0 with a cable plugged in
	 * stays on across sleep as on Android.
	 */
	bool hsi0_aus_uebersprungen;
	unsigned int hsi0_uebersprungen;
	/*
	 * idle-ip like Android's exynos-pd.c: busy before power-on,
	 * idle after power-off; domains with skip-idle-ip report nothing.
	 */
	int idle_ip;
};

/* power-on order; off: first [1..3], then [0] (Android exynos-pd.c) */
static const char * const gs101_hsi0_supplies[] = {
	"vdd-hsi", "vdd085", "vdd18", "vdd30",
};

/*
 * gs101: never switch off HSI0 (USB) - behaviour before the HSI0 port.
 * Default off from step 6: the domain goes off when the dwc3 core, glue, PHY
 * and CMU_HSI0 are idle (cable unplugged). Emergency switch: exynos_pm_domains.hsi0_immer_an=1
 */
static bool hsi0_immer_an;
module_param(hsi0_immer_an, bool, 0444);

static int exynos_pd_access_controller_power(struct exynos_pm_domain *pd,
					     bool power_on)
{
	struct arm_smccc_res res;

	if (!pd->ac_pa || !pd->cfg->smc_offset)
		return 0;

	arm_smccc_smc(EXYNOS_SMC_CMD_PREPARE_PD_ONOFF,
		      power_on ? EXYNOS_WAKEUP_PD_DOWN : EXYNOS_GET_IN_PD_DOWN,
		      pd->ac_pa + pd->cfg->smc_offset,
		      EXYNOS_RUNTIME_PM_TZPC_GROUP, 0, 0, 0, 0, &res);

	return res.a0;
}

static void __iomem *exynos_pd_cal_va(struct exynos_pm_domain *pd, u32 pa)
{
	unsigned int i;

	for (i = 0; i < pd->num_cal_pages; i++)
		if (pd->cal_pages[i].pa == (pa & PAGE_MASK))
			return pd->cal_pages[i].va + offset_in_page(pa);
	return NULL;
}

static int exynos_pd_cal_map(struct exynos_pm_domain *pd, u32 pa)
{
	struct exynos_pd_cal_page *page;

	if (!pa || exynos_pd_cal_va(pd, pa))
		return 0;
	page = &pd->cal_pages[pd->num_cal_pages];
	page->pa = pa & PAGE_MASK;
	/* no request_region: the CMU/SYSREG drivers map the same pages */
	page->va = devm_ioremap(pd->dev, page->pa, PAGE_SIZE);
	if (!page->va)
		return -ENOMEM;
	pd->num_cal_pages++;
	return 0;
}

/* debugfs exynos-pd/<domain>: last saved values, without hardware access */
static int exynos_pd_cal_show(struct seq_file *s, void *unused)
{
	struct exynos_pm_domain *pd = s->private;
	unsigned int i, status = 0;
	bool live = false;

	if (pd->hsi0)
		seq_printf(s, "# hsi0: Aus im Systemschlaf %u× übersprungen\n",
			   pd->hsi0_uebersprungen);
	seq_printf(s, "# %s: %u× zurückgeschrieben\n", pd->pd.name,
		   pd->cal_restores);
	/*
	 * HSI0 only: if the domain is on, additionally read the current register
	 * value (debugging PLL_USB after re-enabling). For the
	 * other domains there is no hardware access.
	 */
	if (pd->hsi0) {
		regmap_read(pd->regmap, pd->status_reg, &status);
		live = (status & pd->cfg->local_pwr_cfg) == pd->cfg->local_pwr_cfg &&
		       !pd->hsi0_aus_uebersprungen;
		seq_printf(s, "# hsi0: STATUS 0x%x, %s\n", status,
			   live ? "Spalte 3 = jetzt gelesen" : "aus, nichts gelesen");
	}
	for (i = 0; i < pd->cal->num_save; i++) {
		if (pd->cal->save[i].type != GS101_CAL_SAVE_RESTORE)
			continue;
		seq_printf(s, "%08x: %08x%s", pd->cal->save[i].pa,
			   pd->cal_saved[i],
			   pd->cal_need_restore[i] ? "" : " (alt)");
		if (live)
			seq_printf(s, " %08x",
				   readl(exynos_pd_cal_va(pd, pd->cal->save[i].pa)));
		seq_putc(s, '\n');
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(exynos_pd_cal);

static int exynos_pd_cal_init(struct exynos_pm_domain *pd)
{
	const struct exynos_pm_domain_config *cfg = pd->cfg;
	const struct gs101_pd_cal *cal = NULL;
	unsigned int i, n;
	int ret;

	for (i = 0; i < cfg->num_cals; i++)
		if (cfg->cals[i].pmu_offset == pd->configuration_reg)
			cal = &cfg->cals[i];
	if (!cal)
		return 0;

	n = cal->num_save + 2 * cal->num_pre_off + cal->num_pre_on +
	    cal->num_post_off;
	pd->cal_pages = devm_kcalloc(pd->dev, n, sizeof(*pd->cal_pages),
				     GFP_KERNEL);
	pd->cal_saved = devm_kcalloc(pd->dev, cal->num_save,
				     sizeof(*pd->cal_saved), GFP_KERNEL);
	pd->cal_need_restore = devm_kcalloc(pd->dev, cal->num_save,
					    sizeof(*pd->cal_need_restore),
					    GFP_KERNEL);
	if (!pd->cal_pages || !pd->cal_saved || !pd->cal_need_restore)
		return -ENOMEM;

	for (i = 0; i < cal->num_save; i++) {
		ret = exynos_pd_cal_map(pd, cal->save[i].pa);
		if (ret)
			return ret;
	}
	for (i = 0; i < cal->num_pre_off; i++) {
		ret = exynos_pd_cal_map(pd, cal->pre_off[i].pa);
		if (!ret)
			ret = exynos_pd_cal_map(pd, cal->pre_off[i].cond_pa);
		if (ret)
			return ret;
	}
	for (i = 0; i < cal->num_pre_on; i++) {
		if (cal->pre_on[i].type != GS101_CAL_WRITE)
			continue;
		ret = exynos_pd_cal_map(pd, cal->pre_on[i].pa);
		if (ret)
			return ret;
	}
	for (i = 0; i < cal->num_post_off; i++) {
		if (cal->post_off[i].type != GS101_CAL_WRITE)
			continue;
		ret = exynos_pd_cal_map(pd, cal->post_off[i].pa);
		if (ret)
			return ret;
	}
	pd->cal = cal;
	debugfs_create_file(pd->pd.name, 0400,
			    debugfs_lookup("exynos-pd", NULL) ?:
			    debugfs_create_dir("exynos-pd", NULL),
			    pd, &exynos_pd_cal_fops);
	return 0;
}

/* Before power-off (domain on): like pmucal_rae_save_seq() */
static void exynos_pd_cal_save(struct exynos_pm_domain *pd)
{
	const struct gs101_pd_cal *cal = pd->cal;
	unsigned int i;

	if (!cal)
		return;
	for (i = 0; i < cal->num_save; i++) {
		const struct gs101_pd_cal_op *op = &cal->save[i];

		if (op->type != GS101_CAL_SAVE_RESTORE)
			continue;
		pd->cal_saved[i] = readl(exynos_pd_cal_va(pd, op->pa)) & op->mask;
		pd->cal_need_restore[i] = true;
	}
}

/* Before power-off: conditional writes of the power-off sequence (tnr_off) */
static void exynos_pd_cal_pre_off(struct exynos_pm_domain *pd)
{
	const struct gs101_pd_cal *cal = pd->cal;
	unsigned int i;

	if (!cal)
		return;
	for (i = 0; i < cal->num_pre_off; i++) {
		const struct gs101_pd_cal_op *op = &cal->pre_off[i];
		void __iomem *va = exynos_pd_cal_va(pd, op->pa);

		/* hsi0_off schreibt unbedingt (PLL_USB auf Umgehung) */
		if (op->type == GS101_CAL_COND_WRITE) {
			u32 cond = readl(exynos_pd_cal_va(pd, op->cond_pa));

			if ((cond & op->cond_mask) != op->cond_value)
				continue;
		}
		writel((readl(va) & ~op->mask) | (op->value & op->mask), va);
	}
}

/*
 * Steps of the power-on sequence before CONFIGURATION = 1 or of the power-off
 * sequence after STATUS = 0 (embedded_g3d: PLL mux, EMBEDDED_G3D_OUT, pause), like
 * pmucal_rae_handle_seq()
 */
static void exynos_pd_cal_seq(struct exynos_pm_domain *pd,
			      const struct gs101_pd_cal_op *ops,
			      unsigned int num)
{
	unsigned int i;

	for (i = 0; i < num; i++) {
		const struct gs101_pd_cal_op *op = &ops[i];
		void __iomem *va;

		switch (op->type) {
		case GS101_CAL_WRITE:
			va = exynos_pd_cal_va(pd, op->pa);
			writel((readl(va) & ~op->mask) | (op->value & op->mask),
			       va);
			break;
		case GS101_CAL_PMU_SET_BIT:
			regmap_update_bits(pd->regmap, op->pa, BIT(op->value),
					   BIT(op->value));
			break;
		case GS101_CAL_DELAY:
			if (op->value <= 10)
				udelay(op->value);
			else
				usleep_range(op->value, op->value);
			break;
		}
	}
}

/* After power-on and the TZPC SMC: like pmucal_rae_restore_seq() */
static int exynos_pd_cal_restore(struct exynos_pm_domain *pd)
{
	const struct gs101_pd_cal *cal = pd->cal;
	bool skip = false;
	unsigned int i;
	u32 val;
	int ret;

	if (!cal)
		return 0;
	for (i = 0; i < cal->num_save; i++) {
		const struct gs101_pd_cal_op *op = &cal->save[i];
		void __iomem *va = exynos_pd_cal_va(pd, op->pa);

		if (skip) {
			skip = false;
			continue;
		}
		switch (op->type) {
		case GS101_CAL_SAVE_RESTORE:
			if (!pd->cal_need_restore[i])
				break;
			pd->cal_need_restore[i] = false;
			/*
			 * HSI0: always restore PLL_USB as enabled.
			 * Android's list assumes this (there the PLL is on
			 * when saving): write PLL_CON3, wait for lock,
			 * only then switch the mux (PLL_CON0) to the PLL.
			 * Here the clock framework switches off the unused PLL
			 * before the domain goes off; restored that way
			 * (mux to the stopped PLL, enabling only later
			 * via clk_enable) it never locked after
			 * re-enabling (r241/r242: PLL_CON3
			 * 0x80640206, "Could not lock PLL fout_usb_pll").
			 */
			if (pd->hsi0 && op->pa == GS101_HSI0_PLL_CON3_PLL_USB)
				pd->cal_saved[i] |= BIT(31);
			if (op->mask == U32_MAX)
				writel(pd->cal_saved[i], va);
			else
				writel((readl(va) & ~op->mask) |
				       (pd->cal_saved[i] & op->mask), va);
			break;
		case GS101_CAL_CHECK_SKIP:
			skip = (readl(va) & op->mask) == op->value;
			break;
		case GS101_CAL_WAIT:
			ret = readl_poll_timeout_atomic(va, val,
					(val & op->mask) == op->value, 1,
					GS101_CAL_WAIT_US);
			if (ret) {
				dev_err(pd->dev,
					"Zurückschreiben: Warten auf 0x%08x scheitert (0x%08x)\n",
					op->pa, val);
				return ret;
			}
			break;
		}
	}
	pd->cal_restores++;
	return 0;
}

static int exynos_pd_power(struct generic_pm_domain *domain, bool power_on)
{
	struct exynos_pm_domain *pd = to_exynos_pd(domain);
	unsigned int val;
	u32 pwr;
	int err, ret;

	if (!power_on) {
		exynos_pd_cal_save(pd);
		err = exynos_pd_access_controller_power(pd, power_on);
		if (err) {
			dev_err(pd->dev,
				"SMC for power domain %s %sable failed: %d\n",
				domain->name, power_on ? "en" : "dis", err);
			return err;
		}
		exynos_pd_cal_pre_off(pd);
	} else if (pd->cal) {
		exynos_pd_cal_seq(pd, pd->cal->pre_on, pd->cal->num_pre_on);
	}

	pwr = power_on ? pd->cfg->local_pwr_cfg : 0;
	err = regmap_write(pd->regmap, pd->configuration_reg, pwr);
	if (err) {
		dev_err(pd->dev,
			"Regmap write for power domain %s %sable failed: %d\n",
			domain->name, power_on ? "en" : "dis", err);
		return err;
	}

	/* Wait max 5ms (wie pmucal_rae_wait) */
	err = regmap_read_poll_timeout(pd->regmap, pd->status_reg, val,
				       (val & pd->cfg->local_pwr_cfg) == pwr,
				       100, 5000);
	if (err) {
		unsigned int states = 0;

		regmap_read(pd->regmap, pd->status_reg + 4, &states);
		dev_err(pd->dev, "Power domain %s %sable failed: %d (status 0x%x, states 0x%x)\n",
			domain->name, power_on ? "en" : "dis", err, val, states);
		return err;
	}

	if (!power_on && pd->cal)
		exynos_pd_cal_seq(pd, pd->cal->post_off, pd->cal->num_post_off);

	if (power_on) {
		err = exynos_pd_access_controller_power(pd, power_on);
		if (err) {
			dev_err(pd->dev,
				"SMC for power domain %s %sable failed: %d\n",
				domain->name, power_on ? "en" : "dis", err);
			return err;
		}
		ret = exynos_pd_cal_restore(pd);
		if (ret)
			return ret;
	}

	return err;
}

static int exynos_pd_regulator_enable(struct regulator *supply)
{
	return supply ? regulator_enable(supply) : 0;
}

static int exynos_pd_regulator_disable(struct regulator *supply)
{
	return supply ? regulator_disable(supply) : 0;
}

/*
 * gs101 HSI0: the four USB rails (L7M vdd_hsi, L8M 0.85 V, L9M 1.8 V,
 * L10M 3.0 V) are, as on Android, not attached to the domain itself but to
 * a separate device (Android: "exynos-pd-hsi0", here
 * "google,gs101-pd-hsi0-supplies"). As *-supply on pd_hsi0, fw_devlink would make
 * the domain wait for the PMIC (r227/r228: no USB). The device registers the
 * regulators here; if the domain is on at that point, it casts the votes like Android's
 * exynos_pd_hsi0_probe ("vote on due to the regulators already turned on").
 * gs101_hsi0_lock protects registration against power-on/off of the domain.
 */
static struct exynos_pm_domain *gs101_hsi0_pd;
static DEFINE_MUTEX(gs101_hsi0_lock);

/* Notschalter exynos_pm_domains.hsi0_schienen=0: Schienen nie abschalten */
static bool hsi0_schienen = true;
module_param(hsi0_schienen, bool, 0444);

static int exynos_pd_hsi0_regulators(struct exynos_pm_domain *pd, bool an)
{
	int i, ret;

	if (!pd->hsi0_reg_da)
		return 0;

	if (an) {
		for (i = 0; i < ARRAY_SIZE(pd->hsi0_reg); i++) {
			ret = exynos_pd_regulator_enable(pd->hsi0_reg[i]);
			if (ret) {
				while (--i >= 0)
					exynos_pd_regulator_disable(pd->hsi0_reg[i]);
				return ret;
			}
		}
		return 0;
	}
	for (i = 1; i < ARRAY_SIZE(pd->hsi0_reg); i++)
		exynos_pd_regulator_disable(pd->hsi0_reg[i]);
	exynos_pd_regulator_disable(pd->hsi0_reg[0]);
	return 0;
}

static int exynos_pd_power_on(struct generic_pm_domain *domain)
{
	struct exynos_pm_domain *pd = to_exynos_pd(domain);
	int ret;

	if (pd->hsi0)
		mutex_lock(&gs101_hsi0_lock);

	/* im Systemschlaf nicht abgeschaltet: nichts einzuschalten */
	if (pd->hsi0_aus_uebersprungen) {
		pd->hsi0_aus_uebersprungen = false;
		ret = 0;
		goto aus;
	}

	ret = exynos_pd_regulator_enable(pd->supply);
	if (ret)
		goto aus;

	/* Android exynos_pd_power_on_pre: first vdd_hsi, then 0.85/1.8/3.0 V */
	ret = exynos_pd_hsi0_regulators(pd, true);
	if (ret) {
		exynos_pd_regulator_disable(pd->supply);
		goto aus;
	}

	/* Android exynos_pd_power_on_pre */
	exynos_update_ip_idle_status(pd->idle_ip, EXYNOS_IDLE_IP_BESCHAEFTIGT);
	ret = exynos_pd_power(domain, true);
	if (ret) {
		exynos_pd_hsi0_regulators(pd, false);
		exynos_pd_regulator_disable(pd->supply);
	}
aus:
	if (pd->hsi0)
		mutex_unlock(&gs101_hsi0_lock);
	return ret;
}

static int exynos_pd_power_off(struct generic_pm_domain *domain)
{
	struct exynos_pm_domain *pd = to_exynos_pd(domain);
	int ret;

	/*
	 * At runtime genpd only calls this when all consumers are idle
	 * (cable unplugged). During system sleep the call also comes with the cable
	 * plugged in: then we report "off" but leave the domain on - without
	 * saving, SMC and regulators (Android exynos-pd.c, power_down_skipped).
	 */
	if (pd->hsi0)
		mutex_lock(&gs101_hsi0_lock);

	if (pd->hsi0 && pm_suspend_target_state != PM_SUSPEND_ON) {
		pd->hsi0_aus_uebersprungen = true;
		pd->hsi0_uebersprungen++;
		ret = 0;
		goto aus;
	}

	ret = exynos_pd_power(domain, false);
	if (ret)
		goto aus;
	/* Android exynos_pd_power_off_post */
	exynos_update_ip_idle_status(pd->idle_ip, EXYNOS_IDLE_IP_RUHEND);

	/*
	 * Ignore regulator errors - the domain was disabled after all.
	 * Android exynos_pd_power_off_post: 0,85/1,8/3,0 V, danach vdd_hsi.
	 */
	exynos_pd_hsi0_regulators(pd, false);
	exynos_pd_regulator_disable(pd->supply);
aus:
	if (pd->hsi0)
		mutex_unlock(&gs101_hsi0_lock);
	return ret;
}

/* The device with the USB rails (counterpart of Android's exynos-pd_hsi0.c) */
static int gs101_pd_hsi0_schienen_probe(struct platform_device *pdev)
{
	struct exynos_pm_domain *pd = gs101_hsi0_pd;
	struct regulator *r[ARRAY_SIZE(pd->hsi0_reg)];
	unsigned int status = 0;
	bool an;
	int i;

	if (!pd)
		return -EPROBE_DEFER;
	for (i = 0; i < ARRAY_SIZE(r); i++) {
		r[i] = devm_regulator_get(&pdev->dev, gs101_hsi0_supplies[i]);
		if (IS_ERR(r[i]))
			return dev_err_probe(&pdev->dev, PTR_ERR(r[i]),
					     "Schiene %s\n", gs101_hsi0_supplies[i]);
	}

	mutex_lock(&gs101_hsi0_lock);
	regmap_read(pd->regmap, pd->status_reg, &status);
	an = (status & pd->cfg->local_pwr_cfg) == pd->cfg->local_pwr_cfg;
	for (i = 0; i < ARRAY_SIZE(r); i++) {
		/* domain on (or emergency switch): cast the vote */
		if ((an || !hsi0_schienen) && regulator_enable(r[i]))
			dev_warn(&pdev->dev, "%s nicht einschaltbar\n",
				 gs101_hsi0_supplies[i]);
		pd->hsi0_reg[i] = r[i];
	}
	/* with the emergency switch the votes stay forever */
	pd->hsi0_reg_da = hsi0_schienen;
	mutex_unlock(&gs101_hsi0_lock);

	dev_info(&pdev->dev, "USB-Schienen angemeldet, Domäne HSI0 %s, Schalten %s\n",
		 an ? "an" : "aus", hsi0_schienen ? "ein" : "gesperrt");
	return 0;
}

static const struct of_device_id gs101_pd_hsi0_schienen_match[] = {
	{ .compatible = "google,gs101-pd-hsi0-supplies" },
	{ }
};

static struct platform_driver gs101_pd_hsi0_schienen_driver = {
	.probe = gs101_pd_hsi0_schienen_probe,
	.driver = {
		.name = "gs101-pd-hsi0-supplies",
		.of_match_table = gs101_pd_hsi0_schienen_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(gs101_pd_hsi0_schienen_driver);

static const struct exynos_pm_domain_config exynos4210_cfg = {
	.local_pwr_cfg		= 0x7,
};

static const struct exynos_pm_domain_config exynos5433_cfg = {
	.local_pwr_cfg		= 0xf,
};

static const struct exynos_pm_domain_config gs101_cfg = {
	.local_pwr_cfg		= BIT(0),
	.smc_offset		= 0x0204,
	.use_parent_regmap	= true,
	.cals			= gs101_pd_cals,
	.num_cals		= ARRAY_SIZE(gs101_pd_cals),
};

static const struct of_device_id exynos_pm_domain_of_match[] = {
	{
		.compatible = "google,gs101-pd",
		.data = &gs101_cfg,
	}, {
		.compatible = "samsung,exynos4210-pd",
		.data = &exynos4210_cfg,
	}, {
		.compatible = "samsung,exynos5433-pd",
		.data = &exynos5433_cfg,
	},
	{ },
};

static const char *exynos_get_domain_name(struct device *dev,
					  struct device_node *node)
{
	const char *name;

	if (of_property_read_string(node, "label", &name) < 0)
		name = kbasename(node->full_name);
	return devm_kstrdup_const(dev, name, GFP_KERNEL);
}

static int exynos_pd_get_access_controller(struct exynos_pm_domain *pd)
{
	struct device_node *ac_np;
	struct resource ac_res;
	int ret;

	ac_np = of_parse_phandle(pd->dev->of_node, "samsung,dtzpc", 0);
	if (!ac_np)
		return 0;

	ret = of_address_to_resource(ac_np, 0, &ac_res);
	of_node_put(ac_np);
	if (ret)
		return dev_err_probe(pd->dev, ret,
				     "failed to get access controller\n");

	pd->ac_pa = ac_res.start;

	/*
	 * For some domains, TZ save/restore might not be implemented. If that
	 * is the case, simply mark it as always on, as otherwise a power cycle
	 * will lead to lost TZ configuration, making it impossible to access
	 * registers from Linux afterwards.
	 */
	if (exynos_pd_access_controller_power(pd, false) == -ENOENT) {
		pd->ac_pa = 0;
		pd->pd.flags |= GENPD_FLAG_ALWAYS_ON;
	}

	return 0;
}

static int exynos_pd_probe(struct platform_device *pdev)
{
	const struct exynos_pm_domain_config *pm_domain_cfg;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct of_phandle_args child, parent;
	struct exynos_pm_domain *pd;
	struct resource *res;
	unsigned int val;
	int on, ret;

	pm_domain_cfg = of_device_get_match_data(dev);
	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->dev = dev;
	pd->idle_ip = -1;

	pd->pd.name = exynos_get_domain_name(dev, np);
	if (!pd->pd.name)
		return -ENOMEM;

	/*
	 * The resource typically points into the address space of the PMU and
	 * we have to consider two cases:
	 *   1) some implementations require a custom regmap (from PMU parent)
	 *   2) this driver might map the same addresses as the PMU driver
	 * Therefore, avoid using devm_platform_get_and_ioremap_resource() and
	 * instead use platform_get_resource() here, and below for case 1) use
	 * syscon_node_to_regmap() while for case 2) use devm_ioremap() to avoid
	 * conflicts due to address space overlap.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return dev_err_probe(dev, -ENXIO, "missing IO resources\n");

	if (pm_domain_cfg->use_parent_regmap) {
		const struct resource *pres;

		pres = platform_get_resource(to_platform_device(dev->parent),
					     IORESOURCE_MEM, 0);
		if (!pres)
			return dev_err_probe(dev, -ENXIO,
					     "missing parent IO resources\n");

		pd->regmap = syscon_node_to_regmap(dev->parent->of_node);
		if (IS_ERR(pd->regmap))
			return dev_err_probe(dev, PTR_ERR(pd->regmap),
					     "failed to acquire PMU regmap\n");

		pd->configuration_reg = res->start - pres->start;
		pd->status_reg = res->start - pres->start;
	} else {
		void __iomem *base;

		const struct regmap_config reg_config = {
			.reg_bits = 32,
			.val_bits = 32,
			.reg_stride = 4,
			.use_relaxed_mmio = true,
			.max_register = (resource_size(res)
					 - reg_config.reg_stride),
		};

		base = devm_ioremap(dev, res->start, resource_size(res));
		if (!base)
			return dev_err_probe(dev, -ENOMEM,
					     "failed to ioremap PMU regs\n");

		pd->regmap = devm_regmap_init_mmio(dev, base, &reg_config);
		if (IS_ERR(pd->regmap))
			return dev_err_probe(dev, PTR_ERR(base),
					     "failed to init regmap\n");
	}

	pd->pd.power_off = exynos_pd_power_off;
	pd->pd.power_on = exynos_pd_power_on;
	pd->cfg = pm_domain_cfg;
	pd->configuration_reg += 0;
	pd->status_reg += 4;

	ret = exynos_pd_get_access_controller(pd);
	if (ret)
		return ret;

	ret = exynos_pd_cal_init(pd);
	if (ret)
		return dev_err_probe(dev, ret, "failed to map save/restore registers\n");

	/* get the domain power supply if required */
	pd->supply = devm_regulator_get_optional(dev, "domain");
	if (IS_ERR(pd->supply)) {
		if (PTR_ERR(pd->supply) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(pd->supply),
					     "failed to get domain supply\n");

		pd->supply = NULL;
	}

	/*
	 * Some Samsung platforms with bootloaders turning on the splash-screen
	 * and handing it over to the kernel, requires the power-domains to be
	 * reset during boot.
	 */
	if (IS_ENABLED(CONFIG_ARM) &&
	    of_device_is_compatible(np, "samsung,exynos4210-pd"))
		exynos_pd_power_off(&pd->pd);

	ret = regmap_read(pd->regmap, pd->status_reg, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read status\n");

	on = val & pd->cfg->local_pwr_cfg;

	/*
	 * idle-ip like Android's exynos_pd_probe (gs101 only). Android reports
	 * "idle" only at the first power-off; here a domain that is already off
	 * is idle from the start (Android starts with all domains on).
	 */
	if (of_device_is_compatible(np, "google,gs101-pd") &&
	    !of_property_read_bool(np, "skip-idle-ip")) {
		pd->idle_ip = exynos_get_idle_ip_index(pd->pd.name);
		if (!on)
			exynos_update_ip_idle_status(pd->idle_ip, EXYNOS_IDLE_IP_RUHEND);
	}

	pd->hsi0 = of_device_is_compatible(np, "google,gs101-pd") &&
		   !strcmp(pd->pd.name, "hsi0");
	if (pd->hsi0)
		gs101_hsi0_pd = pd;

	/*
	 * Local (Pixel 6, S.2.3): never switch off HSI0 (USB) for now, until PHY,
	 * dwc3 and CMU_HSI0 are attached as consumers with runtime PM.
	 */
	if (hsi0_immer_an && on && !strcmp(pd->pd.name, "hsi0"))
		pd->pd.flags |= GENPD_FLAG_ALWAYS_ON;

	ret = pm_genpd_init(&pd->pd, NULL, !on);
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(np, &pd->pd);
	if (ret) {
		pm_genpd_remove(&pd->pd);
		return ret;
	}

	if (of_parse_phandle_with_args(np, "power-domains",
				       "#power-domain-cells", 0, &parent) == 0) {
		child.np = np;
		child.args_count = 0;

		if (of_genpd_add_subdomain(&parent, &child))
			pr_warn("%pOF failed to add subdomain: %pOF\n",
				parent.np, child.np);
		else
			pr_info("%pOF has as child subdomain: %pOF.\n",
				parent.np, child.np);
		of_node_put(parent.np);
	}

	pm_runtime_enable(dev);
	return 0;
}

static struct platform_driver exynos_pd_driver = {
	.probe	= exynos_pd_probe,
	.driver	= {
		.name		= "exynos-pd",
		.of_match_table	= exynos_pm_domain_of_match,
		.suppress_bind_attrs = true,
	}
};

static __init int exynos4_pm_init_power_domain(void)
{
	return platform_driver_register(&exynos_pd_driver);
}
core_initcall(exynos4_pm_init_power_domain);

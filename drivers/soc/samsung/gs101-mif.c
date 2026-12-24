// SPDX-License-Identifier: GPL-2.0
/*
 * gs101: memory clock (MIF) on demand - local for the Pixel 6, not for
 * upstream.
 *
 * The bootloader leaves the DRAM clock at the lowest level (421 MHz). On
 * Android a devfreq governor raises it according to the measured bus load (up to
 * 3172 MHz); in mainline nobody requests anything anymore, memory-bound work then
 * runs 4 to 5 times slower. This module combines the requests
 * (the largest wins) and sets the clock via the ACPM firmware
 * (clk-acpm, GS101_CLK_ACPM_DVFS_MIF):
 *
 *  - GPU: panfrost_devfreq reports the clock matching the GPU level,
 *  - CPU: sampling of the load. If a core is heavily loaded in a sampling
 *    window, the clock is raised immediately; it is lowered only when several
 *    consecutive windows request less. Sampling is triggered
 *    by a frequency increase of a CPU cluster (cpufreq transition) - a
 *    deferrable timer is no good for this, it does not fire on a
 *    sleeping core while another one is computing. When idle only
 *    a slow fallback timer runs.
 *
 * The bus clock INT is carried along as on Android (table mif_int_map from
 * Android's gs101.dtsi, devfreq_mif): a high memory clock with INT at the
 * bootloader level of 200 MHz hard-resets the device at camera start
 * (r189, 2026-11-12). When raising, INT goes first, when lowering, MIF first.
 * INT does not go below 200 MHz here (Android's idle level of 100 MHz is
 * untested here).
 *
 * Before sleep (suspend) the lowest level applies as on Android.
 *
 * Start and reboot follow Android's devfreq_mif (boot_info and freq_info in
 * gs101.dtsi): for the first 60 s the clock stays at 2730 MHz or higher, for a
 * reboot it goes to 1014 MHz or higher. The first boots from a new A/B slot
 * retrain the DRAM and start with 2028 MHz and INT at 200 MHz, which is less
 * than the table asks for. Dropping to 421 MHz at once, while udev loaded all
 * drivers, went along with resets about 1 s after the root was mounted.
 *
 * Switches (/sys/module/gs101_mif/parameters): cpu (0 = CPU coupling off),
 * hoch/mittel/niedrig (thresholds in percent), halten (windows until
 * lowering); read only: stand, zahl_*.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/percpu.h>
#include <linux/reboot.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/tick.h>
#include <linux/workqueue.h>

#ifdef GS101_MIF_EXTERN
#include "gs101-mif.h"
#else
#include <linux/soc/samsung/gs101-mif.h>
#endif

#define MIF_MIN_KHZ	421000		/* Androids Leerlauf- und Suspend-Stufe */
#define MIF_STUFE1_KHZ	1352000		/* Androids hispeed_freq */
#define MIF_STUFE2_KHZ	2028000
#define MIF_MAX_KHZ	3172000
#define INT_BASIS_KHZ	200000		/* Bootloader-Stufe, darunter nicht */
#define MIF_BOOT_KHZ	2730000		/* Android's boot_info: at least this ... */
#define MIF_BOOT_S	60		/* ... for this long */
#define MIF_REBOOT_KHZ	1014000		/* Android's reboot_freq */
#define FENSTER_AKTIV_MS	40
#define FENSTER_ERST_MS		20	/* first window after a trigger */
#define FENSTER_RUHE_MS		250	/* fallback without trigger */
#define VERSUCHE_TAKT		60	/* auf clk-acpm warten, je 1 s */
/*
 * If clk-acpm is a module on an encrypted root, it only loads after the PIN, which can take minutes; giving up then left
 * the memory at its boot frequency for the whole uptime (DRAM on VDD2H, +47 mW in deep sleep). After the first minute
 * keep looking every 10 s, without a limit. Better build it in: it then follows the mailbox driver, before the PIN.
 */
#define TAKT_SPAETER_S		10

static bool cpu = true;
module_param(cpu, bool, 0644);
static unsigned int hoch = 60, mittel = 30, niedrig = 15, halten = 4;
module_param(hoch, uint, 0644);
module_param(mittel, uint, 0644);
module_param(niedrig, uint, 0644);
module_param(halten, uint, 0644);
static unsigned int zahl_setzen, zahl_fehler, zahl_hoch, zahl_mittel, zahl_niedrig;
module_param(zahl_setzen, uint, 0444);
module_param(zahl_fehler, uint, 0444);
module_param(zahl_hoch, uint, 0444);
module_param(zahl_mittel, uint, 0444);
module_param(zahl_niedrig, uint, 0444);

/* Androids mif_int_map (gs101.dtsi, devfreq_mif): Speichertakt -> Bustakt, kHz */
static const struct {
	unsigned int mif, intr;
} mif_int_map[] = {
	{ 3172000, 465000 }, { 2730000, 465000 }, { 2535000, 465000 },
	{ 2288000, 465000 }, { 2028000, 332000 }, { 1716000, 332000 },
	{ 1539000, 267000 }, { 1352000, 200000 }, { 1014000, 155000 },
	{  845000, 155000 }, {  676000, 155000 }, {  546000, 100000 },
	{  421000, 100000 },
};

static struct clk *mif_clk, *int_clk;
static DEFINE_SPINLOCK(mif_lock);
static unsigned long mif_anf[GS101_MIF_QUELLEN];	/* kHz, unter mif_lock */
static unsigned long mif_ist, int_ist;			/* kHz, nur im Setz-Work */
static bool mif_schlaf;					/* unter mif_lock */
static unsigned long mif_boden = MIF_MIN_KHZ;		/* kHz, lower limit, under mif_lock */
module_param_named(boden, mif_boden, ulong, 0444);
static struct work_struct mif_setz_work;
static struct delayed_work mif_aktiv_work, mif_takt_work, mif_boot_work;
/*
 * Idle window (CPU request 0, memory clock at the minimum level) with a
 * deferrable timer: wakes no idle core, runs at the next wakeup that is
 * due anyway. Like Android's memlat (CONFIG_TICK_DRIVEN_LATGOV,
 * samples only in the scheduler tick of running cores); rising load is reported
 * immediately by the cpufreq notifier. While raised, the normal
 * timer stays so that the clock also falls back when idle.
 */
static struct delayed_work mif_ruhe_work;
static unsigned int mif_tiefer, mif_versuche;
static bool mif_frisch;	/* trigger: first reset the counters, then measure */

struct mif_cpu {
	u64 wall, idle;
};
static DEFINE_PER_CPU(struct mif_cpu, mif_cpu);

/* like Android's mif_to_int_freq(): the lowest table level from the memory clock on */
static unsigned long mif_int_zu(unsigned long mif)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mif_int_map); i++)
		if (mif > mif_int_map[i].mif)
			break;
	i = i ? i - 1 : i;
	return max_t(unsigned long, mif_int_map[i].intr, INT_BASIS_KHZ);
}

static void mif_setzen(struct work_struct *work)
{
	unsigned long ziel = MIF_MIN_KHZ, intz, flags;
	unsigned int i;

	if (!mif_clk)
		return;
	spin_lock_irqsave(&mif_lock, flags);
	if (!mif_schlaf) {
		ziel = mif_boden;
		for (i = 0; i < GS101_MIF_QUELLEN; i++)
			ziel = max(ziel, mif_anf[i]);
	}
	spin_unlock_irqrestore(&mif_lock, flags);

	/* without the INT clock only as high as the bootloader level of INT supports */
	if (!int_clk)
		ziel = min_t(unsigned long, ziel, MIF_STUFE1_KHZ);
	if (ziel == mif_ist)
		return;
	intz = mif_int_zu(ziel);
	if (int_clk && intz > int_ist) {
		if (clk_set_rate(int_clk, intz * 1000)) {
			zahl_fehler++;
			return;
		}
		int_ist = intz;
	}
	if (clk_set_rate(mif_clk, ziel * 1000)) {
		zahl_fehler++;
		return;
	}
	mif_ist = ziel;
	zahl_setzen++;
	if (int_clk && intz < int_ist) {
		if (clk_set_rate(int_clk, intz * 1000))
			zahl_fehler++;
		else
			int_ist = intz;
	}
}

void gs101_mif_anfordern(enum gs101_mif_quelle quelle, unsigned long khz)
{
	unsigned long flags;
	bool neu;

	if (quelle >= GS101_MIF_QUELLEN)
		return;
	spin_lock_irqsave(&mif_lock, flags);
	neu = mif_anf[quelle] != khz;
	mif_anf[quelle] = khz;
	spin_unlock_irqrestore(&mif_lock, flags);
	if (neu)
		queue_work(system_dfl_wq, &mif_setz_work);
}
EXPORT_SYMBOL_GPL(gs101_mif_anfordern);

void gs101_mif_flush(void)
{
	flush_work(&mif_setz_work);
}
EXPORT_SYMBOL_GPL(gs101_mif_flush);

/* highest load of a core since the last sample, in percent */
static unsigned int mif_auslastung(void)
{
	unsigned int cpunr, last = 0;

	for_each_online_cpu(cpunr) {
		struct mif_cpu *c = &per_cpu(mif_cpu, cpunr);
		u64 wall, idle = get_cpu_idle_time_us(cpunr, &wall);
		u64 dw, di;

		if (idle == -1ULL)
			continue;
		dw = wall - c->wall;
		di = idle - c->idle;
		c->wall = wall;
		c->idle = idle;
		/* zu kurze Fenster sagen nichts */
		if (dw < 5 * USEC_PER_MSEC || di > dw)
			continue;
		last = max_t(unsigned int, last, div64_u64(100 * (dw - di), dw));
	}
	return last;
}

/* exactly one sampling chain: idle = deferrable, otherwise the normal timer */
static void mif_naechste(unsigned int ms, bool ruhe)
{
	if (ruhe) {
		cancel_delayed_work(&mif_aktiv_work);
		queue_delayed_work(system_dfl_wq, &mif_ruhe_work, msecs_to_jiffies(ms));
	} else {
		cancel_delayed_work(&mif_ruhe_work);
		queue_delayed_work(system_dfl_wq, &mif_aktiv_work, msecs_to_jiffies(ms));
	}
}

static void mif_abtasten(struct work_struct *work)
{
	unsigned long ziel = 0, jetzt, flags;
	unsigned int last;

	if (!cpu) {
		gs101_mif_anfordern(GS101_MIF_CPU, 0);
		mif_naechste(1000, true);
		return;
	}

	last = mif_auslastung();
	if (READ_ONCE(mif_frisch)) {
		/* after a trigger: counters are fresh now, measure briefly */
		WRITE_ONCE(mif_frisch, false);
		mif_naechste(FENSTER_ERST_MS, false);
		return;
	}
	if (last >= hoch) {
		ziel = MIF_MAX_KHZ;
		zahl_hoch++;
	} else if (last >= mittel) {
		ziel = MIF_STUFE2_KHZ;
		zahl_mittel++;
	} else if (last >= niedrig) {
		ziel = MIF_STUFE1_KHZ;
		zahl_niedrig++;
	}

	spin_lock_irqsave(&mif_lock, flags);
	jetzt = mif_anf[GS101_MIF_CPU];
	spin_unlock_irqrestore(&mif_lock, flags);

	if (ziel >= jetzt) {
		mif_tiefer = 0;
		gs101_mif_anfordern(GS101_MIF_CPU, ziel);
	} else if (++mif_tiefer >= halten) {
		mif_tiefer = 0;
		gs101_mif_anfordern(GS101_MIF_CPU, ziel);
		jetzt = ziel;
	} else {
		ziel = jetzt;
	}

	/* while raised, keep sampling densely; otherwise only the fallback */
	mif_naechste(ziel ? FENSTER_AKTIV_MS : FENSTER_RUHE_MS, !ziel);
}

/* A CPU cluster gets faster: load is coming, measure again immediately */
static int mif_cpufreq(struct notifier_block *nb, unsigned long was, void *daten)
{
	struct cpufreq_freqs *f = daten;

	if (was == CPUFREQ_POSTCHANGE && f->new > f->old && cpu &&
	    !READ_ONCE(mif_frisch)) {
		unsigned long flags, jetzt;

		spin_lock_irqsave(&mif_lock, flags);
		jetzt = mif_schlaf ? MIF_MAX_KHZ : mif_anf[GS101_MIF_CPU];
		spin_unlock_irqrestore(&mif_lock, flags);
		if (jetzt < MIF_MAX_KHZ) {
			WRITE_ONCE(mif_frisch, true);
			cancel_delayed_work(&mif_ruhe_work);
			mod_delayed_work(system_dfl_wq, &mif_aktiv_work, 0);
		}
	}
	return NOTIFY_OK;
}

static struct notifier_block mif_cpufreq_nb = { .notifier_call = mif_cpufreq };

static int mif_pm(struct notifier_block *nb, unsigned long was, void *daten)
{
	unsigned long flags;

	switch (was) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		spin_lock_irqsave(&mif_lock, flags);
		mif_schlaf = true;
		spin_unlock_irqrestore(&mif_lock, flags);
		cancel_delayed_work_sync(&mif_aktiv_work);
		cancel_delayed_work_sync(&mif_ruhe_work);
		spin_lock_irqsave(&mif_lock, flags);
		mif_anf[GS101_MIF_CPU] = 0;
		spin_unlock_irqrestore(&mif_lock, flags);
		queue_work(system_dfl_wq, &mif_setz_work);
		flush_work(&mif_setz_work);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		spin_lock_irqsave(&mif_lock, flags);
		mif_schlaf = false;
		spin_unlock_irqrestore(&mif_lock, flags);
		queue_work(system_dfl_wq, &mif_setz_work);
		mif_naechste(FENSTER_RUHE_MS, true);
		break;
	}
	return NOTIFY_OK;
}

static struct notifier_block mif_pm_nb = { .notifier_call = mif_pm };

static void mif_boden_setzen(unsigned long khz)
{
	unsigned long flags;

	spin_lock_irqsave(&mif_lock, flags);
	mif_boden = khz;
	spin_unlock_irqrestore(&mif_lock, flags);
	queue_work(system_dfl_wq, &mif_setz_work);
}

/* the boot phase is over: from now on the clock follows the requests */
static void mif_boot_ende(struct work_struct *work)
{
	mif_boden_setzen(MIF_MIN_KHZ);
}

static int mif_reboot(struct notifier_block *nb, unsigned long was, void *daten)
{
	cancel_delayed_work_sync(&mif_boot_work);
	mif_boden_setzen(MIF_REBOOT_KHZ);
	flush_work(&mif_setz_work);
	return NOTIFY_DONE;
}

static struct notifier_block mif_reboot_nb = { .notifier_call = mif_reboot };

static int mif_stand_get(char *buf, const struct kernel_param *kp)
{
	unsigned long flags, c, g, d;

	spin_lock_irqsave(&mif_lock, flags);
	c = mif_anf[GS101_MIF_CPU];
	g = mif_anf[GS101_MIF_GPU];
	d = mif_anf[GS101_MIF_DPU];
	spin_unlock_irqrestore(&mif_lock, flags);
	return sysfs_emit(buf, "ist %lu kHz, cpu %lu, gpu %lu, int %lu, dpu %lu%s%s%s\n", mif_ist,
			  c, g, int_ist, d, mif_clk ? "" : ", Takt fehlt",
			  mif_clk && !int_clk ? ", INT fehlt" : "",
			  mif_schlaf ? ", Schlaf" : "");
}

static const struct kernel_param_ops mif_stand_ops = { .get = mif_stand_get };
module_param_cb(stand, &mif_stand_ops, NULL, 0444);

/* clk-acpm comes as a module or late: get the clock until it is there */
static void mif_takt_holen(struct work_struct *work)
{
	struct device_node *np = of_find_node_by_path("/firmware/power-management");
	struct of_phandle_args spec = { .np = np, .args_count = 1, .args = { 0 } };
	struct clk *clk, *iclk;

	if (!np)
		return;
	clk = of_clk_get_from_provider(&spec);
	spec.args[0] = 1;	/* GS101_CLK_ACPM_DVFS_INT */
	iclk = IS_ERR(clk) ? ERR_PTR(-ENOENT) : of_clk_get_from_provider(&spec);
	of_node_put(np);
	if (IS_ERR(clk)) {
		if (++mif_versuche == VERSUCHE_TAKT)
			pr_warn("gs101-mif: ACPM-Takt MIF nach %u s nicht gefunden (%ld), suche alle %u s weiter\n",
				VERSUCHE_TAKT, PTR_ERR(clk), TAKT_SPAETER_S);
		queue_delayed_work(system_dfl_wq, &mif_takt_work,
				   mif_versuche < VERSUCHE_TAKT ? HZ : TAKT_SPAETER_S * HZ);
		return;
	}
	mif_ist = clk_get_rate(clk) / 1000;
	if (IS_ERR(iclk)) {
		pr_warn("gs101-mif: ACPM-Takt INT nicht gefunden (%ld), Speichertakt höchstens %u kHz\n",
			PTR_ERR(iclk), MIF_STUFE1_KHZ);
	} else {
		int_ist = clk_get_rate(iclk) / 1000;
		int_clk = iclk;
	}
	mif_clk = clk;
	pr_info("gs101-mif: Speichertakt %lu kHz, Bustakt INT %lu kHz, CPU-Kopplung %s (nach %u Versuchen)\n",
		mif_ist, int_ist, cpu ? "an" : "aus", mif_versuche + 1);
	register_pm_notifier(&mif_pm_nb);
	cpufreq_register_notifier(&mif_cpufreq_nb, CPUFREQ_TRANSITION_NOTIFIER);
	register_reboot_notifier(&mif_reboot_nb);
	mif_boden_setzen(MIF_BOOT_KHZ);
	queue_delayed_work(system_dfl_wq, &mif_boot_work, MIF_BOOT_S * HZ);
	mif_naechste(FENSTER_RUHE_MS, true);
}

static int __init gs101_mif_init(void)
{
	if (!of_machine_is_compatible("google,gs101"))
		return 0;
	INIT_WORK(&mif_setz_work, mif_setzen);
	INIT_DELAYED_WORK(&mif_aktiv_work, mif_abtasten);
	INIT_DEFERRABLE_WORK(&mif_ruhe_work, mif_abtasten);
	INIT_DELAYED_WORK(&mif_takt_work, mif_takt_holen);
	INIT_DELAYED_WORK(&mif_boot_work, mif_boot_ende);
	queue_delayed_work(system_dfl_wq, &mif_takt_work, HZ);
	return 0;
}

#ifdef GS101_MIF_EXTERN
static void __exit gs101_mif_exit(void)
{
	unsigned long flags;

	cancel_delayed_work_sync(&mif_takt_work);
	if (mif_clk) {
		unregister_reboot_notifier(&mif_reboot_nb);
		cancel_delayed_work_sync(&mif_boot_work);
		cpufreq_unregister_notifier(&mif_cpufreq_nb, CPUFREQ_TRANSITION_NOTIFIER);
		unregister_pm_notifier(&mif_pm_nb);
	}
	spin_lock_irqsave(&mif_lock, flags);
	mif_schlaf = true;	/* back to the lowest level, no new trigger */
	spin_unlock_irqrestore(&mif_lock, flags);
	cancel_delayed_work_sync(&mif_aktiv_work);
	cancel_delayed_work_sync(&mif_ruhe_work);
	queue_work(system_dfl_wq, &mif_setz_work);
	flush_work(&mif_setz_work);
	if (int_clk)
		clk_put(int_clk);
	if (mif_clk)
		clk_put(mif_clk);
}
module_init(gs101_mif_init);
module_exit(gs101_mif_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("gs101: Speichertakt (MIF) nach Bedarf (Pixel 6, lokal)");
#else
late_initcall(gs101_mif_init);
#endif

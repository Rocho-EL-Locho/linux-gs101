// SPDX-License-Identifier: GPL-2.0
/*
 * gs101: Speichertakt (MIF) nach Bedarf – lokal für das Pixel 6, nicht für
 * upstream.
 *
 * Der Bootloader lässt den DRAM-Takt auf der kleinsten Stufe (421 MHz). Unter
 * Android hebt ihn ein devfreq-Regler nach der gemessenen Buslast an (bis
 * 3172 MHz); in Mainline fordert niemand mehr an, speicherlastige Arbeit läuft
 * dann 4- bis 5-mal langsamer. Dieser Baustein führt die Anforderungen
 * zusammen (größte gewinnt) und setzt den Takt über die ACPM-Firmware
 * (clk-acpm, GS101_CLK_ACPM_DVFS_MIF):
 *
 *  - GPU: panfrost_devfreq meldet den zur GPU-Stufe passenden Takt,
 *  - CPU: Abtastung der Auslastung. Ist ein Kern in einem Abtastfenster stark
 *    ausgelastet, wird sofort angehoben; abgesenkt wird erst, wenn mehrere
 *    Fenster hintereinander weniger verlangen. Angestoßen wird die Abtastung
 *    von einem Frequenzanstieg eines CPU-Clusters (cpufreq-Übergang) – ein
 *    aufschiebbarer Zeitgeber taugt dafür nicht, er feuert auf einem
 *    schlafenden Kern nicht, während ein anderer rechnet. Im Leerlauf läuft
 *    nur ein langsamer Rückfall-Zeitgeber.
 *
 * Vor dem Schlaf (Suspend) gilt die kleinste Stufe wie unter Android.
 *
 * Schalter (/sys/module/gs101_mif/parameters): cpu (0 = CPU-Kopplung aus),
 * hoch/mittel/niedrig (Schwellen in Prozent), halten (Fenster bis zum
 * Absenken); nur lesen: stand, zahl_*.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/percpu.h>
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
#define FENSTER_AKTIV_MS	40
#define FENSTER_ERST_MS		20	/* erstes Fenster nach einem Anstoß */
#define FENSTER_RUHE_MS		250	/* Rückfall ohne Anstoß */
#define VERSUCHE_TAKT		60	/* auf clk-acpm warten, je 1 s */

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

static struct clk *mif_clk;
static DEFINE_SPINLOCK(mif_lock);
static unsigned long mif_anf[GS101_MIF_QUELLEN];	/* kHz, unter mif_lock */
static unsigned long mif_ist;				/* kHz, nur im Setz-Work */
static bool mif_schlaf;					/* unter mif_lock */
static struct work_struct mif_setz_work;
static struct delayed_work mif_aktiv_work, mif_takt_work;
static unsigned int mif_tiefer, mif_versuche;
static bool mif_frisch;	/* Anstoß: erst die Zähler neu setzen, dann messen */

struct mif_cpu {
	u64 wall, idle;
};
static DEFINE_PER_CPU(struct mif_cpu, mif_cpu);

static void mif_setzen(struct work_struct *work)
{
	unsigned long ziel = MIF_MIN_KHZ, flags;
	unsigned int i;

	if (!mif_clk)
		return;
	spin_lock_irqsave(&mif_lock, flags);
	if (!mif_schlaf)
		for (i = 0; i < GS101_MIF_QUELLEN; i++)
			ziel = max(ziel, mif_anf[i]);
	spin_unlock_irqrestore(&mif_lock, flags);

	if (ziel == mif_ist)
		return;
	if (clk_set_rate(mif_clk, ziel * 1000)) {
		zahl_fehler++;
		return;
	}
	mif_ist = ziel;
	zahl_setzen++;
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
		queue_work(system_unbound_wq, &mif_setz_work);
}
EXPORT_SYMBOL_GPL(gs101_mif_anfordern);

/* höchste Auslastung eines Kerns seit der letzten Abtastung, in Prozent */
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

static void mif_abtasten(struct work_struct *work)
{
	unsigned long ziel = 0, jetzt, flags;
	unsigned int last;

	if (!cpu) {
		gs101_mif_anfordern(GS101_MIF_CPU, 0);
		queue_delayed_work(system_unbound_wq, &mif_aktiv_work, msecs_to_jiffies(1000));
		return;
	}

	last = mif_auslastung();
	if (READ_ONCE(mif_frisch)) {
		/* nach einem Anstoß: Zähler stehen jetzt neu, kurz messen */
		WRITE_ONCE(mif_frisch, false);
		queue_delayed_work(system_unbound_wq, &mif_aktiv_work,
				   msecs_to_jiffies(FENSTER_ERST_MS));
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

	/* solange angehoben ist, dicht weiter abtasten; sonst nur der Rückfall */
	queue_delayed_work(system_unbound_wq, &mif_aktiv_work,
			   msecs_to_jiffies(ziel ? FENSTER_AKTIV_MS : FENSTER_RUHE_MS));
}

/* Ein CPU-Cluster wird schneller: Last kommt auf, sofort neu messen */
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
			mod_delayed_work(system_unbound_wq, &mif_aktiv_work, 0);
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
		spin_lock_irqsave(&mif_lock, flags);
		mif_anf[GS101_MIF_CPU] = 0;
		spin_unlock_irqrestore(&mif_lock, flags);
		queue_work(system_unbound_wq, &mif_setz_work);
		flush_work(&mif_setz_work);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		spin_lock_irqsave(&mif_lock, flags);
		mif_schlaf = false;
		spin_unlock_irqrestore(&mif_lock, flags);
		queue_work(system_unbound_wq, &mif_setz_work);
		queue_delayed_work(system_unbound_wq, &mif_aktiv_work,
				   msecs_to_jiffies(FENSTER_RUHE_MS));
		break;
	}
	return NOTIFY_OK;
}

static struct notifier_block mif_pm_nb = { .notifier_call = mif_pm };

static int mif_stand_get(char *buf, const struct kernel_param *kp)
{
	unsigned long flags, c, g;

	spin_lock_irqsave(&mif_lock, flags);
	c = mif_anf[GS101_MIF_CPU];
	g = mif_anf[GS101_MIF_GPU];
	spin_unlock_irqrestore(&mif_lock, flags);
	return sysfs_emit(buf, "ist %lu kHz, cpu %lu, gpu %lu%s%s\n", mif_ist, c, g,
			  mif_clk ? "" : ", Takt fehlt", mif_schlaf ? ", Schlaf" : "");
}

static const struct kernel_param_ops mif_stand_ops = { .get = mif_stand_get };
module_param_cb(stand, &mif_stand_ops, NULL, 0444);

/* clk-acpm kommt als Modul oder spät: Takt holen, bis er da ist */
static void mif_takt_holen(struct work_struct *work)
{
	struct device_node *np = of_find_node_by_path("/firmware/power-management");
	struct of_phandle_args spec = { .np = np, .args_count = 1, .args = { 0 } };
	struct clk *clk;

	if (!np)
		return;
	clk = of_clk_get_from_provider(&spec);
	of_node_put(np);
	if (IS_ERR(clk)) {
		if (++mif_versuche < VERSUCHE_TAKT)
			schedule_delayed_work(&mif_takt_work, HZ);
		else
			pr_warn("gs101-mif: ACPM-Takt MIF nicht gefunden (%ld)\n", PTR_ERR(clk));
		return;
	}
	mif_ist = clk_get_rate(clk) / 1000;
	mif_clk = clk;
	pr_info("gs101-mif: Speichertakt %lu kHz, CPU-Kopplung %s\n", mif_ist, cpu ? "an" : "aus");
	register_pm_notifier(&mif_pm_nb);
	cpufreq_register_notifier(&mif_cpufreq_nb, CPUFREQ_TRANSITION_NOTIFIER);
	queue_work(system_unbound_wq, &mif_setz_work);
	queue_delayed_work(system_unbound_wq, &mif_aktiv_work,
			   msecs_to_jiffies(FENSTER_RUHE_MS));
}

static int __init gs101_mif_init(void)
{
	if (!of_machine_is_compatible("google,gs101"))
		return 0;
	INIT_WORK(&mif_setz_work, mif_setzen);
	INIT_DELAYED_WORK(&mif_aktiv_work, mif_abtasten);
	INIT_DELAYED_WORK(&mif_takt_work, mif_takt_holen);
	schedule_delayed_work(&mif_takt_work, HZ);
	return 0;
}

#ifdef GS101_MIF_EXTERN
static void __exit gs101_mif_exit(void)
{
	unsigned long flags;

	cancel_delayed_work_sync(&mif_takt_work);
	if (mif_clk) {
		cpufreq_unregister_notifier(&mif_cpufreq_nb, CPUFREQ_TRANSITION_NOTIFIER);
		unregister_pm_notifier(&mif_pm_nb);
	}
	spin_lock_irqsave(&mif_lock, flags);
	mif_schlaf = true;	/* zurück auf die kleinste Stufe, kein neuer Anstoß */
	spin_unlock_irqrestore(&mif_lock, flags);
	cancel_delayed_work_sync(&mif_aktiv_work);
	queue_work(system_unbound_wq, &mif_setz_work);
	flush_work(&mif_setz_work);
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

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clock requests of the display (gs101_qos.h).
 *
 * DISP only through the ACPM firmware (clock "disp"), which also sets the
 * voltage: going past it in CMU_TOP resets the phone. The memory clock goes
 * through gs101-mif, which takes the bus clock INT along - a high memory clock
 * with a low INT resets the phone as well.
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cleanup.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/ratelimit.h>
#include <linux/seq_file.h>
#include <linux/soc/samsung/gs101-mif.h>
#include <linux/workqueue.h>

#include "gs101_plane.h"
#include "gs101_qos.h"

#define GS101_CLK_ACPM_DISP	12	/* GS101_CLK_ACPM_DVFS_DISP */
#define GS101_QOS_TRIES		60	/* wait for clk-acpm, 1 s each ... */
#define GS101_QOS_LATER_S	10	/* ... then more slowly, like gs101-mif */

static int gs101_bts = -1;
module_param_named(bts, gs101_bts, int, 0644);
MODULE_PARM_DESC(bts, "Takte für die Video-Ebene: -1 = 2 mit video_ebene=1, sonst 1 (Vorgabe); 0 und 1 = feste Takte wie bisher, der Bedarf steht in debugfs ebenen; 2 = DISP und Speicher anfordern, wenn ein Video mehr braucht; 3 = DISP zusätzlich unter 400 MHz senken, auch für die Oberfläche allein");

/* One display, one clock: a single instance like gs101-mif */
static struct {
	struct mutex lock;		/* everything below */
	struct clk *disp;		/* NULL = clk-acpm not there (yet) */
	struct delayed_work get_work;
	unsigned long wanted;		/* bit 0: get_work has been started */
	unsigned int tries;
	u32 base_khz;			/* level without a request */
	u32 disp_khz;			/* set last */
	struct gs101_qos_req want;	/* of the latest commit */
	u32 mif_khz;
	unsigned int raises;
	unsigned int lowers;
	unsigned int errors;
	unsigned int max_us;		/* longest change */
} qos = {
	.lock = __MUTEX_INITIALIZER(qos.lock),
	.base_khz = GS101_DISP_BOOT_KHZ,
	.disp_khz = GS101_DISP_BOOT_KHZ,
};

static void gs101_qos_get(struct work_struct *work)
{
	struct device_node *np = of_find_node_by_path("/firmware/power-management");
	struct of_phandle_args spec = {
		.np = np, .args_count = 1, .args = { GS101_CLK_ACPM_DISP },
	};
	unsigned long khz;
	struct clk *clk;

	if (!np)
		return;
	clk = of_clk_get_from_provider(&spec);
	of_node_put(np);
	if (IS_ERR(clk)) {
		if (++qos.tries == GS101_QOS_TRIES)
			pr_warn("gs101-drm: ACPM-Takt DISP nicht gefunden (%ld), suche alle %u s weiter\n",
				PTR_ERR(clk), GS101_QOS_LATER_S);
		queue_delayed_work(system_dfl_wq, &qos.get_work,
				   (qos.tries < GS101_QOS_TRIES ? 1 : GS101_QOS_LATER_S) * HZ);
		return;
	}
	khz = clk_get_rate(clk) / 1000;
	guard(mutex)(&qos.lock);
	/* what the bootloader set is the level without a request */
	if (gs101_bts_is_disp_level(khz)) {
		qos.base_khz = khz;
		qos.disp_khz = khz;
	}
	WRITE_ONCE(qos.disp, clk);
	pr_info("gs101-drm: ACPM-Takt DISP gelesen %lu kHz, ohne Anforderung %u kHz\n",
		khz, qos.base_khz);
}

/*
 * The clock comes from clk-acpm, a module in the root file system: with an
 * encrypted root it appears minutes after this driver. So never wait for it
 * and never defer the probe, only look for it in the background - from the
 * first time on that somebody could need it.
 */
static void gs101_qos_want(void)
{
	if (!test_and_set_bit(0, &qos.wanted))
		queue_delayed_work(system_dfl_wq, &qos.get_work, 0);
}

/* Android always requests; here only once a video can need it */
static unsigned int gs101_bts_mode(void)
{
	int mode = READ_ONCE(gs101_bts);

	if (mode >= 0)
		return mode;
	return READ_ONCE(gs101_video_ebene) ? GS101_BTS_REQUEST : GS101_BTS_CALC;
}

/* Only with the video plane or bts=2/3: otherwise nothing here touches a clock */
void gs101_qos_init(void)
{
	INIT_DELAYED_WORK(&qos.get_work, gs101_qos_get);
	qos.wanted = 0;
	qos.tries = 0;
	if (gs101_video_ebene || gs101_bts_mode() >= GS101_BTS_REQUEST)
		gs101_qos_want();
}

void gs101_qos_exit(void)
{
	disable_delayed_work_sync(&qos.get_work);
	gs101_qos_release();
	guard(mutex)(&qos.lock);
	if (qos.disp)
		clk_put(qos.disp);
	WRITE_ONCE(qos.disp, NULL);
}

int gs101_qos_check(const struct gs101_bts_need *need, bool video,
		    const struct gs101_qos_req *old, struct gs101_qos_req *req,
		    const char **why)
{
	unsigned int mode = gs101_bts_mode();

	if (!READ_ONCE(qos.disp)) {
		/*
		 * clk-acpm is not there yet, or bts=2/3 was set at runtime: this
		 * state does without, the next ones can have it
		 */
		if (mode >= GS101_BTS_REQUEST)
			gs101_qos_want();
		mode = min_t(unsigned int, mode, GS101_BTS_CALC);
	}
	return gs101_bts_decide(mode, READ_ONCE(qos.base_khz), need, video, old, req, why);
}

static void gs101_qos_set_disp(u32 khz)
{
	ktime_t t0 = ktime_get();
	int ret;

	lockdep_assert_held(&qos.lock);
	if (!qos.disp || khz == qos.disp_khz)
		return;
	ret = clk_set_rate(qos.disp, khz * 1000UL);
	if (ret) {
		qos.errors++;
		pr_warn_ratelimited("gs101-drm: DISP %u -> %u kHz: %d\n", qos.disp_khz, khz, ret);
		return;
	}
	if (khz > qos.disp_khz)
		qos.raises++;
	else
		qos.lowers++;
	qos.disp_khz = khz;
	qos.max_us = max_t(u32, qos.max_us, ktime_us_delta(ktime_get(), t0));
}

static void gs101_qos_set_mif(u32 khz)
{
	lockdep_assert_held(&qos.lock);
	if (khz == qos.mif_khz)
		return;
	gs101_mif_anfordern(GS101_MIF_DPU, khz);
	/* the request only queues a work; a raise must be done before the commit */
	if (khz > qos.mif_khz)
		gs101_mif_flush();
	qos.mif_khz = khz;
}

/* Before the registers of the commit: memory first, then DISP as on Android */
void gs101_qos_raise(const struct gs101_qos_req *req)
{
	guard(mutex)(&qos.lock);
	qos.want = *req;
	if (req->mif_khz > qos.mif_khz)
		gs101_qos_set_mif(req->mif_khz);
	if ((req->disp_khz ?: qos.base_khz) > qos.disp_khz)
		gs101_qos_set_disp(req->disp_khz ?: qos.base_khz);
}

/*
 * After the frame of the commit has started. The next commit may already have
 * raised: it is not on the screen yet, so the higher of the two counts.
 */
void gs101_qos_lower(const struct gs101_qos_req *req)
{
	u32 disp, mif;

	guard(mutex)(&qos.lock);
	disp = max(req->disp_khz ?: qos.base_khz, qos.want.disp_khz ?: qos.base_khz);
	mif = max(req->mif_khz, qos.want.mif_khz);
	if (mif < qos.mif_khz)
		gs101_qos_set_mif(mif);
	if (disp < qos.disp_khz)
		gs101_qos_set_disp(disp);
}

/*
 * Display off or in hibernation: give up what goes beyond the level of the
 * bootloader. A lower level (bts=3) stays, otherwise the clock would go up and
 * down with every hibernation.
 */
void gs101_qos_idle(void)
{
	guard(mutex)(&qos.lock);
	qos.want = (struct gs101_qos_req){ };
	gs101_qos_set_mif(0);
	if (qos.disp_khz > qos.base_khz)
		gs101_qos_set_disp(qos.base_khz);
}

/* Without any display state: back to the level of the bootloader, also upwards */
void gs101_qos_release(void)
{
	guard(mutex)(&qos.lock);
	qos.want = (struct gs101_qos_req){ };
	gs101_qos_set_mif(0);
	gs101_qos_set_disp(qos.base_khz);
}

void gs101_qos_show(struct seq_file *s)
{
	guard(mutex)(&qos.lock);
	seq_printf(s, "Takte          bts %u%s, DISP %u kHz (ohne Anforderung %u), MIF-Anforderung %u kHz\n",
		   gs101_bts_mode(), qos.disp ? "" :
		   qos.wanted ? " (ACPM-Takt fehlt noch)" : " (ACPM-Takt nicht gebraucht)",
		   qos.disp_khz, qos.base_khz, qos.mif_khz);
	seq_printf(s, "DISP-Wechsel   %u hoch, %u herunter, %u Fehler, längster %u µs\n",
		   qos.raises, qos.lowers, qos.errors, qos.max_us);
}

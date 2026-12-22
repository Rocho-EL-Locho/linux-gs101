// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests of the hardware-independent helpers (gs101_hw.c).
 * Expected values from the register dumps (Pixel6 repo,
 * docs/phase5/2026-10-13-regdump-*.txt) and the MIPI DSI packet definition.
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <kunit/test.h>
#include <linux/errno.h>
#include <drm/drm_fourcc.h>
#include <drm/panel-samsung-s6e3fc3.h>

#include "gs101_hw.h"

static void gs101_test_rdma_size(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_rdma_size(1080, 2400), 0x09600438U);
	/* auf 64 Byte gepolsterte Zeile: 4352 / 4 = 1088 Pixel */
	KUNIT_EXPECT_EQ(test, gs101_rdma_size(1088, 2400), 0x09600440U);
}

static void gs101_test_trig_con(struct kunit *test)
{
	/* 0x3061 = hook 00-enable-fb.sh (continuous transfer), 0x3070 = masked */
	KUNIT_EXPECT_EQ(test, gs101_trig_con(0x3061, false), 0x3070U);
	KUNIT_EXPECT_EQ(test, gs101_trig_con(0x3070, true), 0x3061U);
	KUNIT_EXPECT_EQ(test, gs101_trig_con(0x3061, true), 0x3061U);
	KUNIT_EXPECT_EQ(test, gs101_trig_con(0x3070, false), 0x3070U);
}

static void gs101_test_shd_up_req(struct kunit *test)
{
	/* GLOBAL | CMP | all six windows (Android: SHD_REG_UP_REQ_FOR_DECON) */
	KUNIT_EXPECT_EQ(test, gs101_shd_up_req(), 0x8010003FU);
}

static void gs101_test_dpp_format(struct kunit *test)
{
	/* Default = bootloader assignment; cross-check on the device in task 5 */
	KUNIT_EXPECT_EQ(test, gs101_dpp_format(DRM_FORMAT_ARGB8888), 0);
	KUNIT_EXPECT_EQ(test, gs101_dpp_format(DRM_FORMAT_XRGB8888), 4);
	KUNIT_EXPECT_EQ(test, gs101_dpp_format(DRM_FORMAT_RGB565), -EINVAL);
}

static void gs101_test_dpp_addr(struct kunit *test)
{
	/* CMA at 0xf0800000 (r13): whole buffer below 4 GiB */
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_addr(0xf0800000, 4352 * 2400), 0);
	/* End exactly at the 4 GiB boundary is still allowed */
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_addr(0x100000000ULL - 4096, 4096), 0);
	/* Start above 4 GiB or buffer across the boundary: rejected */
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_addr(0x100000000ULL, 4096), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_addr(0xfff00000, 4352 * 2400), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_addr(0, 4096), -EINVAL);
}

/* 5e.3 step 3: SysMMU fault address against the frame of the plane */
static void gs101_test_dpp_addr_in_frame(struct kunit *test)
{
	const u32 size = gs101_rdma_size(1088, 2400);
	const u32 base = 0xf0800000;
	const u64 len = 1088ULL * 2400 * 4;

	KUNIT_EXPECT_TRUE(test, gs101_dpp_addr_in_frame(base, base, size));
	KUNIT_EXPECT_TRUE(test, gs101_dpp_addr_in_frame(base + len - 1, base, size));
	/* first byte after the frame (prefetch) and before it */
	KUNIT_EXPECT_FALSE(test, gs101_dpp_addr_in_frame(base + len, base, size));
	KUNIT_EXPECT_FALSE(test, gs101_dpp_addr_in_frame(base - 1, base, size));
	/* Plane reset: BASEADDR 0 or size 0 */
	KUNIT_EXPECT_FALSE(test, gs101_dpp_addr_in_frame(0x1000, 0, size));
	KUNIT_EXPECT_FALSE(test, gs101_dpp_addr_in_frame(base, base, 0));
	/* Frame up to the 4 GiB boundary: no overflow */
	KUNIT_EXPECT_TRUE(test, gs101_dpp_addr_in_frame(0xffffffffULL, 0xfffff000,
						       gs101_rdma_size(1024, 1)));
	KUNIT_EXPECT_FALSE(test, gs101_dpp_addr_in_frame(0x100000000ULL, 0xfffff000,
							gs101_rdma_size(1024, 1)));
}

static void gs101_test_watchdog(struct kunit *test)
{
	/* no frame started: sending the event is safe (trigger is masked) */
	KUNIT_EXPECT_EQ(test, gs101_watchdog_action(false, 0), GS101_WD_COMPLETE);
	/* frame running (frame start without frame done): keep waiting, buffer still in use */
	KUNIT_EXPECT_EQ(test, gs101_watchdog_action(true, 0), GS101_WD_RETRY);
	KUNIT_EXPECT_EQ(test, gs101_watchdog_action(true, GS101_WD_MAX_RETRIES - 1),
			GS101_WD_RETRY);
	/* give up after 1 s so the compositor does not hang forever */
	KUNIT_EXPECT_EQ(test, gs101_watchdog_action(true, GS101_WD_MAX_RETRIES),
			GS101_WD_COMPLETE);
}

/* 5e.1 step 6: flip event at frame start (Android) or at frame done */
static void gs101_test_flip_now(struct kunit *test)
{
	/* like Android: at the frame start of the triggered commit, never at frame done */
	KUNIT_EXPECT_TRUE(test, gs101_flip_now(true, true, false, true));
	KUNIT_EXPECT_FALSE(test, gs101_flip_now(true, false, true, true));
	/* frame done of the previous frame, the new commit has already triggered */
	KUNIT_EXPECT_FALSE(test, gs101_flip_now(true, false, true, false));
	/* frame start without a triggered commit (watchdog was faster) */
	KUNIT_EXPECT_FALSE(test, gs101_flip_now(true, false, false, false));
	/* Bildstart und Bildende im selben IRQ */
	KUNIT_EXPECT_TRUE(test, gs101_flip_now(true, true, true, true));

	/* Kill switch: at frame done, not at frame start */
	KUNIT_EXPECT_FALSE(test, gs101_flip_now(false, true, false, true));
	KUNIT_EXPECT_TRUE(test, gs101_flip_now(false, false, true, true));
	KUNIT_EXPECT_TRUE(test, gs101_flip_now(false, true, true, true));
	/* frame done of a frame before the triggered commit (switch at runtime) */
	KUNIT_EXPECT_FALSE(test, gs101_flip_now(false, false, true, false));

	/* frame done clears the watchdog only without a pending event */
	KUNIT_EXPECT_TRUE(test, gs101_done_stops_watchdog(false));
	KUNIT_EXPECT_FALSE(test, gs101_done_stops_watchdog(true));
}

/* Phase 5f: when is the CRC of the DSIMIF started, read and thrown away? */
static void gs101_test_crc(struct kunit *test)
{
	const unsigned int again = GS101_CRC_ACT_STOP | GS101_CRC_ACT_START;
	struct gs101_crc_state c = {};

	/* without a request no register is touched, whatever comes */
	KUNIT_EXPECT_EQ(test, gs101_crc_arm(&c), 0U);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, true, false), 0U);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, false, true), 0U);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, true, true), 0U);

	/* requested while a frame is sent: no value for that one */
	gs101_crc_irq(&c, true, false);
	c.want = GS101_CRC_REARM;
	KUNIT_EXPECT_EQ(test, gs101_crc_arm(&c), 0U);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, false, true), GS101_CRC_ACT_START);
	/* flip at frame start: the next commit comes before the end of the frame */
	for (int i = 0; i < 3; i++) {
		KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, true, false), 0U);
		KUNIT_EXPECT_EQ(test, gs101_crc_arm(&c), 0U);
		KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, false, true), GS101_CRC_ACT_READ | again);
	}
	/* commit with nothing on the way */
	KUNIT_EXPECT_EQ(test, gs101_crc_arm(&c), again);
	/* late IRQ, start and end of the same frame */
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, true, true), GS101_CRC_ACT_READ | again);
	/* end of one frame and start of the next: read, but the next value is worth nothing */
	gs101_crc_irq(&c, true, false);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, true, true), GS101_CRC_ACT_READ);
	KUNIT_EXPECT_EQ(test, gs101_crc_arm(&c), 0U);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, false, true), again);
	gs101_crc_irq(&c, true, false);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, false, true), GS101_CRC_ACT_READ | again);

	/* other mode: the frame on its way still belongs to the old one */
	gs101_crc_irq(&c, true, false);
	c.want = GS101_CRC_ON;
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, false, true), again);
	/* once started, a steady mode only reads */
	KUNIT_EXPECT_EQ(test, gs101_crc_arm(&c), 0U);
	gs101_crc_irq(&c, true, false);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, true, true), GS101_CRC_ACT_READ);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, false, true), GS101_CRC_ACT_READ);
	c.want = GS101_CRC_OFF;
	KUNIT_EXPECT_EQ(test, gs101_crc_arm(&c), GS101_CRC_ACT_STOP);
	KUNIT_EXPECT_EQ(test, gs101_crc_arm(&c), 0U);
	KUNIT_EXPECT_EQ(test, gs101_crc_irq(&c, true, true), 0U);
}

/* 5e.1 step 3: modes 60/90 Hz and seamless switch like decon_check_modeset */
static void gs101_test_mode_seamless(struct kunit *test)
{
	/* Frame rate of the mode; clocks 168498 and 252747 kHz give exactly 60 and 90 */
	KUNIT_EXPECT_EQ(test, gs101_mode_hz(60), 60U);
	KUNIT_EXPECT_EQ(test, gs101_mode_hz(90), 90U);
	KUNIT_EXPECT_EQ(test, gs101_mode_hz(0), 60U);

	/* mode_valid: nur Androids zwei Bildraten, Notschalter nimmt 90 heraus */
	KUNIT_EXPECT_TRUE(test, gs101_mode_rate_ok(60, false));
	KUNIT_EXPECT_TRUE(test, gs101_mode_rate_ok(90, false));
	KUNIT_EXPECT_TRUE(test, gs101_mode_rate_ok(60, true));
	KUNIT_EXPECT_FALSE(test, gs101_mode_rate_ok(90, true));
	KUNIT_EXPECT_FALSE(test, gs101_mode_rate_ok(75, false));
	KUNIT_EXPECT_FALSE(test, gs101_mode_rate_ok(120, false));
	KUNIT_EXPECT_FALSE(test, gs101_mode_rate_ok(30, false));

	/* Wechsel 60 <-> 90 bei laufender Anzeige: nahtlos */
	KUNIT_EXPECT_TRUE(test, gs101_mode_seamless(true, true, false, true, true, true));
	/* Schalter seamless=0: voller Modeset */
	KUNIT_EXPECT_FALSE(test, gs101_mode_seamless(false, true, false, true, true, true));
	/* no mode switch: nothing to undo */
	KUNIT_EXPECT_FALSE(test, gs101_mode_seamless(true, false, false, true, true, true));
	/* Connector wechselt */
	KUNIT_EXPECT_FALSE(test, gs101_mode_seamless(true, true, true, true, true, true));
	/* Enable from "off" (also after system sleep): full init */
	KUNIT_EXPECT_FALSE(test, gs101_mode_seamless(true, true, false, false, true, true));
	/* mode switch together with display off */
	KUNIT_EXPECT_FALSE(test, gs101_mode_seamless(true, true, false, true, false, true));
	/* different timings (not only the clock) */
	KUNIT_EXPECT_FALSE(test, gs101_mode_seamless(true, true, false, true, true, false));
}

/* 5e.1 steps 3 and 5: what the flush changes before the frame */
static void gs101_test_rate_act(struct kunit *test)
{
	/* everything matches (also right after enabling): no command */
	KUNIT_EXPECT_EQ(test, gs101_rate_act(60, 60, 60, 60), 0U);
	KUNIT_EXPECT_EQ(test, gs101_rate_act(90, 90, 90, 90), 0U);
	/* Mode switch 60 -> 90 and back: panel and DSIM */
	KUNIT_EXPECT_EQ(test, gs101_rate_act(90, 60, 60, 60),
			(unsigned int)(GS101_RATE_PANEL | GS101_RATE_DSIM));
	KUNIT_EXPECT_EQ(test, gs101_rate_act(60, 90, 90, 90),
			(unsigned int)(GS101_RATE_PANEL | GS101_RATE_DSIM));
	/* Idle lowering: panel 60, DSIM stayed 90 -> only the panel command */
	KUNIT_EXPECT_EQ(test, gs101_rate_act(90, 90, 60, 90), (unsigned int)GS101_RATE_PANEL);
	/* switch to 60 during the lowering: panel remembers 60, DSIM follows */
	KUNIT_EXPECT_EQ(test, gs101_rate_act(60, 90, 60, 90),
			(unsigned int)(GS101_RATE_PANEL | GS101_RATE_DSIM));
	/* Panel-Befehl gescheitert (unbekannt): erneut senden */
	KUNIT_EXPECT_EQ(test, gs101_rate_act(90, 90, 0, 90), (unsigned int)GS101_RATE_PANEL);
	/* DSIM at 90 after a panel error, panel meanwhile surely 60 */
	KUNIT_EXPECT_EQ(test, gs101_rate_act(60, 60, 60, 90), (unsigned int)GS101_RATE_DSIM);

	/* never below the panel rate: 90 Hz after an error */
	KUNIT_EXPECT_EQ(test, gs101_rate_dsim_after_panel(60, 1), 60U);
	KUNIT_EXPECT_EQ(test, gs101_rate_dsim_after_panel(60, 0), 60U);
	KUNIT_EXPECT_EQ(test, gs101_rate_dsim_after_panel(90, 1), 90U);
	KUNIT_EXPECT_EQ(test, gs101_rate_dsim_after_panel(60, -ETIMEDOUT), 90U);
	KUNIT_EXPECT_EQ(test, gs101_rate_dsim_after_panel(90, -ETIMEDOUT), 90U);
}

/* 5e.1 Schritt 5: Leerlauf-Absenkung, Sperre in der unteren Helligkeitszone */
static void gs101_test_idle(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, gs101_idle_wanted(true, 90, 0));
	/* switch off, mode 60 Hz, frame rate fixed by hand */
	KUNIT_EXPECT_FALSE(test, gs101_idle_wanted(false, 90, 0));
	KUNIT_EXPECT_FALSE(test, gs101_idle_wanted(true, 60, 0));
	KUNIT_EXPECT_FALSE(test, gs101_idle_wanted(true, 90, 90));
	KUNIT_EXPECT_FALSE(test, gs101_idle_wanted(true, 90, 60));

	/* Android's lower zone: 11/255 = 37 nit = DBV 146; up to there it stays at 90 Hz */
	KUNIT_EXPECT_EQ(test, S6E3FC3_IDLE_MIN_DBV, 146);
	KUNIT_EXPECT_FALSE(test, s6e3fc3_idle_dbv_ok(4, S6E3FC3_IDLE_MIN_DBV));
	KUNIT_EXPECT_FALSE(test, s6e3fc3_idle_dbv_ok(146, S6E3FC3_IDLE_MIN_DBV));
	KUNIT_EXPECT_TRUE(test, s6e3fc3_idle_dbv_ok(147, S6E3FC3_IDLE_MIN_DBV));
	KUNIT_EXPECT_TRUE(test, s6e3fc3_idle_dbv_ok(2047, S6E3FC3_IDLE_MIN_DBV));
	/* brightness unknown (panel never set by us): do not switch */
	KUNIT_EXPECT_FALSE(test, s6e3fc3_idle_dbv_ok(-1, S6E3FC3_IDLE_MIN_DBV));
	KUNIT_EXPECT_FALSE(test, s6e3fc3_idle_dbv_ok(-1, -5));
	/* threshold 0 (measuring aid): every known brightness above 0 */
	KUNIT_EXPECT_TRUE(test, s6e3fc3_idle_dbv_ok(4, 0));
}

static void gs101_test_rate_soll(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_rate_soll(0, 90, false), 90);
	KUNIT_EXPECT_EQ(test, gs101_rate_soll(0, 90, true), 60);
	KUNIT_EXPECT_EQ(test, gs101_rate_soll(0, 60, true), 60);
	KUNIT_EXPECT_EQ(test, gs101_rate_soll(0, 60, false), 60);
	/* fixed by hand always applies (diagnostics) */
	KUNIT_EXPECT_EQ(test, gs101_rate_soll(90, 60, true), 90);
}

static void gs101_test_video_takt(struct kunit *test)
{
	unsigned int n = 0, i;

	/* 24 Bilder/s am 90-Hz-Raster: 33 und 44 ms im Wechsel */
	for (i = 1; i < GS101_VIDEO_BILDER; i++)
		KUNIT_EXPECT_FALSE(test, gs101_video_takt(&n, i % 2 ? 33333 : 44444));
	KUNIT_EXPECT_TRUE(test, gs101_video_takt(&n, 33333));
	/* skipped frame and pause change nothing */
	KUNIT_EXPECT_TRUE(test, gs101_video_takt(&n, 83333));
	KUNIT_EXPECT_TRUE(test, gs101_video_takt(&n, 33333));
	/* interaction: the first fast frame ends it, also on the 60 Hz grid */
	KUNIT_EXPECT_FALSE(test, gs101_video_takt(&n, 16667));
	KUNIT_EXPECT_EQ(test, n, 0);
	KUNIT_EXPECT_FALSE(test, gs101_video_takt(&n, 33333));
	/* only rare frames (clock, cursor): never */
	n = 0;
	for (i = 0; i < 200; i++)
		KUNIT_EXPECT_FALSE(test, gs101_video_takt(&n, 500000));
}

static const struct gs101_layout gs101_full = {
	.fb_width = 1080, .fb_height = 2400, .pitch = 4320, .cpp = 4,
	.src_w = 1080, .src_h = 2400, .mode_w = 1080, .mode_h = 2400,
};

static void gs101_test_decon_stop_state(struct kunit *test)
{
	/* per-frame gelungen, Reset gelungen */
	KUNIT_EXPECT_EQ(test, gs101_decon_stop_state(0, 0, 0), GS101_DECON_OFF);
	/* per-frame gescheitert, sofort gelungen, Reset gelungen */
	KUNIT_EXPECT_EQ(test, gs101_decon_stop_state(-ETIMEDOUT, 0, 0), GS101_DECON_OFF);
	/* both stops failed: no reset (like CAL), not "error" */
	KUNIT_EXPECT_EQ(test, gs101_decon_stop_state(-ETIMEDOUT, -ETIMEDOUT, -ECANCELED),
			GS101_DECON_OFF_NORESET);
	/* reset bit does not clear itself */
	KUNIT_EXPECT_EQ(test, gs101_decon_stop_state(0, 0, -ETIMEDOUT), GS101_DECON_ERROR);
}

/* Review 5c: start, DPP reset and enable depend on the DECON state */
static void gs101_test_decon_decisions(struct kunit *test)
{
	/* start only when set up and with a ready plane */
	KUNIT_EXPECT_TRUE(test, gs101_decon_may_start(GS101_DECON_ADOPTED, true));
	KUNIT_EXPECT_TRUE(test, gs101_decon_may_start(GS101_DECON_ON, true));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_start(GS101_DECON_ON, false));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_start(GS101_DECON_ERROR, true));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_start(GS101_DECON_OFF_NORESET, true));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_start(GS101_DECON_OFF, true));
	/* DPP reset only if the DECON is stopped: not after a failed stop */
	KUNIT_EXPECT_TRUE(test, gs101_decon_may_reset_dpp(GS101_DECON_OFF));
	KUNIT_EXPECT_TRUE(test, gs101_decon_may_reset_dpp(GS101_DECON_ERROR));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_reset_dpp(GS101_DECON_OFF_NORESET));
	/* Enable: adopted/on nothing, off init, error reset + init,
	 * off-without-reset stop again first (CAL: reset only after stop) */
	KUNIT_EXPECT_EQ(test, gs101_decon_enable_act(GS101_DECON_ADOPTED), GS101_DECON_ACT_KEEP);
	KUNIT_EXPECT_EQ(test, gs101_decon_enable_act(GS101_DECON_ON), GS101_DECON_ACT_KEEP);
	KUNIT_EXPECT_EQ(test, gs101_decon_enable_act(GS101_DECON_OFF), GS101_DECON_ACT_INIT);
	KUNIT_EXPECT_EQ(test, gs101_decon_enable_act(GS101_DECON_ERROR), GS101_DECON_ACT_RESET_INIT);
	KUNIT_EXPECT_EQ(test, gs101_decon_enable_act(GS101_DECON_OFF_NORESET),
			GS101_DECON_ACT_STOP_RESET_INIT);
	/* Hibernation: no start, plane may be reset, exit = full init */
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_start(GS101_DECON_HIBERNATION, true));
	KUNIT_EXPECT_TRUE(test, gs101_decon_may_reset_dpp(GS101_DECON_HIBERNATION));
	KUNIT_EXPECT_EQ(test, gs101_decon_enable_act(GS101_DECON_HIBERNATION),
			GS101_DECON_ACT_INIT);
}

/* Hibernation (step 4): CRTC off like Android's decon_disable */
static void gs101_test_decon_disable_act(struct kunit *test)
{
	/* entry only from "running" (on, adopted) */
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_ON, true),
			GS101_DECON_DIS_HIBER_ENTER);
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_ADOPTED, true),
			GS101_DECON_DIS_HIBER_ENTER);
	/* already in hibernation: nothing (Android: enter only from ON) */
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_HIBERNATION, true),
			GS101_DECON_DIS_NONE);
	/* display off from hibernation: state only, no register access */
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_HIBERNATION, false),
			GS101_DECON_DIS_HIBER_OFF);
	/* display off as before */
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_ON, false),
			GS101_DECON_DIS_STOP);
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_ADOPTED, false),
			GS101_DECON_DIS_STOP);
	/* error states: usual path, also on entry */
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_ERROR, true),
			GS101_DECON_DIS_STOP);
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_OFF_NORESET, true),
			GS101_DECON_DIS_STOP);
	KUNIT_EXPECT_EQ(test, gs101_decon_disable_act(GS101_DECON_OFF, true),
			GS101_DECON_DIS_STOP);
	/* state after the entry stop: only "stopped and reset" becomes hibernation */
	KUNIT_EXPECT_EQ(test, gs101_decon_hiber_state(GS101_DECON_OFF),
			GS101_DECON_HIBERNATION);
	KUNIT_EXPECT_EQ(test, gs101_decon_hiber_state(GS101_DECON_OFF_NORESET),
			GS101_DECON_OFF_NORESET);
	KUNIT_EXPECT_EQ(test, gs101_decon_hiber_state(GS101_DECON_ERROR), GS101_DECON_ERROR);
	/* runtime callbacks (cmu_dpu gates) never with the DECON running */
	KUNIT_EXPECT_FALSE(test, gs101_decon_rpm_ok(GS101_DECON_ON));
	KUNIT_EXPECT_FALSE(test, gs101_decon_rpm_ok(GS101_DECON_ADOPTED));
	KUNIT_EXPECT_TRUE(test, gs101_decon_rpm_ok(GS101_DECON_OFF));
	KUNIT_EXPECT_TRUE(test, gs101_decon_rpm_ok(GS101_DECON_HIBERNATION));
	KUNIT_EXPECT_TRUE(test, gs101_decon_rpm_ok(GS101_DECON_ERROR));
	KUNIT_EXPECT_TRUE(test, gs101_decon_rpm_ok(GS101_DECON_OFF_NORESET));
}

/* Hibernation (step 4): encoder off like Android's dsim_encoder_disable */
static void gs101_test_dsim_disable_act(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, gs101_dsim_disable_act(false, false), GS101_DSIM_DIS_STOP);
	KUNIT_EXPECT_EQ(test, gs101_dsim_disable_act(false, true), GS101_DSIM_DIS_SR_ENTER);
	KUNIT_EXPECT_EQ(test, gs101_dsim_disable_act(true, false), GS101_DSIM_DIS_SR_STOP);
	KUNIT_EXPECT_EQ(test, gs101_dsim_disable_act(true, true), GS101_DSIM_DIS_NONE);
}

/* Hibernation (Schritt 4): Androids is_hibernaton_blocked/_exynos_hibernation_run */
static void gs101_test_hiber_try(struct kunit *test)
{
	/* free and running: entry */
	KUNIT_EXPECT_EQ(test, gs101_hiber_try(true, 0, GS101_DECON_ON), GS101_HIBER_TRY_ENTER);
	KUNIT_EXPECT_EQ(test, gs101_hiber_try(true, 0, GS101_DECON_ADOPTED),
			GS101_HIBER_TRY_ENTER);
	/* blocked or disabled with the DECON running: -EBUSY */
	KUNIT_EXPECT_EQ(test, gs101_hiber_try(true, 1, GS101_DECON_ON), GS101_HIBER_TRY_BUSY);
	KUNIT_EXPECT_EQ(test, gs101_hiber_try(false, 0, GS101_DECON_ON), GS101_HIBER_TRY_BUSY);
	/* DECON not running (off, already hibernation, error): nothing */
	KUNIT_EXPECT_EQ(test, gs101_hiber_try(true, 0, GS101_DECON_HIBERNATION),
			GS101_HIBER_TRY_SKIP);
	KUNIT_EXPECT_EQ(test, gs101_hiber_try(true, 0, GS101_DECON_OFF), GS101_HIBER_TRY_SKIP);
	KUNIT_EXPECT_EQ(test, gs101_hiber_try(true, 0, GS101_DECON_ERROR), GS101_HIBER_TRY_SKIP);
	KUNIT_EXPECT_EQ(test, gs101_hiber_try(true, 2, GS101_DECON_OFF_NORESET),
			GS101_HIBER_TRY_SKIP);
}

/* Phase 5d.2: release domains only with the DECON stopped and reset */
static void gs101_test_pd_decisions(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, gs101_decon_may_power_off(GS101_DECON_OFF));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_power_off(GS101_DECON_ADOPTED));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_power_off(GS101_DECON_ON));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_power_off(GS101_DECON_OFF_NORESET));
	KUNIT_EXPECT_FALSE(test, gs101_decon_may_power_off(GS101_DECON_ERROR));
	/* Hibernation: stopped and reset like off */
	KUNIT_EXPECT_TRUE(test, gs101_decon_may_power_off(GS101_DECON_HIBERNATION));
	/* CMU_DISP: bootloader values → nothing to do; reset values (pre-test 3) → write back */
	KUNIT_EXPECT_FALSE(test, gs101_disp_needs_restore(0x10, 0xF1000000));
	KUNIT_EXPECT_TRUE(test, gs101_disp_needs_restore(0, 0));
	KUNIT_EXPECT_TRUE(test, gs101_disp_needs_restore(0, 0xF1000000));
	KUNIT_EXPECT_TRUE(test, gs101_disp_needs_restore(0x10, 0));
}

static void gs101_test_layout(struct kunit *test)
{
	struct gs101_layout l = gs101_full;

	KUNIT_EXPECT_EQ(test, gs101_dpp_check_layout(&l), 0);

	l.pitch = 4352;		/* Polsterung durch panfrost */
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_layout(&l), 0);

	l = gs101_full;
	l.pitch = 4322;		/* not a multiple of 4 */
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_layout(&l), -EINVAL);

	l = gs101_full;
	l.pitch = 4316;		/* shorter than one line */
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_layout(&l), -EINVAL);

	l = gs101_full;
	l.cpp = 2;
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_layout(&l), -EINVAL);

	l = gs101_full;
	l.src_x = 8;
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_layout(&l), -EINVAL);

	l = gs101_full;
	l.src_w = 540;
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_layout(&l), -EINVAL);

	l = gs101_full;
	l.fb_height = 1200;
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_layout(&l), -EINVAL);
}

/* Bootloader-Werte aus regdump-1 */
static const struct gs101_decon_boot gs101_boot = {
	.global_con = 0x113, .data_path = 0xB1,
	.wincon = 0x1, .win_end = 0x095F0437,
};

static void gs101_test_decon_boot(struct kunit *test)
{
	struct gs101_decon_boot b = gs101_boot;
	const char *why = NULL;

	KUNIT_EXPECT_EQ(test, gs101_decon_check_boot(&b, &why), 0);

	b.global_con = 0x013;	/* Video-Mode */
	KUNIT_EXPECT_EQ(test, gs101_decon_check_boot(&b, &why), -ENODEV);
	KUNIT_EXPECT_NOT_NULL(test, why);

	b = gs101_boot;
	b.global_con = 0x110;	/* DECON aus */
	KUNIT_EXPECT_EQ(test, gs101_decon_check_boot(&b, &why), -ENODEV);

	b = gs101_boot;
	b.data_path = 0xA1;
	KUNIT_EXPECT_EQ(test, gs101_decon_check_boot(&b, &why), -ENODEV);

	b = gs101_boot;
	b.wincon = 0x11;	/* Kanal 1 */
	KUNIT_EXPECT_EQ(test, gs101_decon_check_boot(&b, &why), -ENODEV);

	b = gs101_boot;
	b.wincon = 0x0;		/* Fenster aus */
	KUNIT_EXPECT_EQ(test, gs101_decon_check_boot(&b, &why), -ENODEV);

	b = gs101_boot;
	b.win_end = 0x04AF0437;	/* half height */
	KUNIT_EXPECT_EQ(test, gs101_decon_check_boot(&b, &why), -ENODEV);
}

static void gs101_test_dpp_boot(struct kunit *test)
{
	const char *why = NULL;

	KUNIT_EXPECT_EQ(test, gs101_dpp_check_boot(0x09600438, 0xFAC00000, &why), 0);
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_boot(0x09600438, 0, &why), -ENODEV);
	KUNIT_EXPECT_EQ(test, gs101_dpp_check_boot(0x04B00438, 0xFAC00000, &why), -ENODEV);
}

static void gs101_test_dsim_boot(struct kunit *test)
{
	const char *why = NULL;

	KUNIT_EXPECT_EQ(test, gs101_dsim_check_boot(0x06000351, &why), 0);
	KUNIT_EXPECT_EQ(test, gs101_dsim_check_boot(0x02000351, &why), -ENODEV);
}

static void gs101_test_dsi_hdr(struct kunit *test)
{
	/* DCS-Long-Write mit 3 Byte (0x51 + 2 Byte Helligkeit) */
	static const u8 wr[4] = { 0x39, 0x03, 0x00, 0x00 };
	/* DCS-Read 0x0A (Power-Mode), mit Bus-Turnaround */
	static const u8 rd[4] = { 0x06, 0x0a, 0x00, 0x00 };

	KUNIT_EXPECT_EQ(test, gs101_dsi_hdr_word(wr, false), 0x00000339U);
	KUNIT_EXPECT_EQ(test, gs101_dsi_hdr_word(rd, true), 0x01000a06U);
}

static void gs101_test_dsi_payload(struct kunit *test)
{
	static const u8 p[] = { 0x51, 0x03, 0xff, 0xaa, 0xbb };

	KUNIT_EXPECT_EQ(test, gs101_dsi_payload_word(p, 5, 0), 0xAAFF0351U);
	KUNIT_EXPECT_EQ(test, gs101_dsi_payload_word(p, 5, 4), 0x000000BBU);
	KUNIT_EXPECT_EQ(test, gs101_dsi_payload_word(p, 3, 0), 0x00FF0351U);
}

static void gs101_test_dsi_rx(struct kunit *test)
{
	u8 buf[4] = { };
	size_t ll = 99;

	/* DCS-Short-Read, 1 Byte (Power-Mode 0x9C) */
	KUNIT_EXPECT_EQ(test, gs101_dsi_rx_header(0x00009C21, buf, 1, &ll), 1);
	KUNIT_EXPECT_EQ(test, buf[0], 0x9C);
	KUNIT_EXPECT_EQ(test, ll, 0);

	/* DCS-Short-Read, 2 Byte */
	KUNIT_EXPECT_EQ(test, gs101_dsi_rx_header(0x00347A22, buf, 2, &ll), 2);
	KUNIT_EXPECT_EQ(test, buf[0], 0x7A);
	KUNIT_EXPECT_EQ(test, buf[1], 0x34);

	/* DCS-Long-Read, Wortzahl 3 bzw. 16 (auf rx_len begrenzt) */
	KUNIT_EXPECT_EQ(test, gs101_dsi_rx_header(0x0000031C, buf, 3, &ll), 0);
	KUNIT_EXPECT_EQ(test, ll, 3);
	KUNIT_EXPECT_EQ(test, gs101_dsi_rx_header(0x0000101C, buf, 3, &ll), 0);
	KUNIT_EXPECT_EQ(test, ll, 3);

	/* Acknowledge-and-Error-Report bzw. unbekannter Typ */
	KUNIT_EXPECT_EQ(test, gs101_dsi_rx_header(0x00000002, buf, 1, &ll), -EIO);
	KUNIT_EXPECT_EQ(test, gs101_dsi_rx_header(0x0000002F, buf, 1, &ll), -EPROTO);

	gs101_dsi_rx_unpack(0x00C3B2A1, buf, 3);
	KUNIT_EXPECT_EQ(test, buf[0], 0xA1);
	KUNIT_EXPECT_EQ(test, buf[1], 0xB2);
	KUNIT_EXPECT_EQ(test, buf[2], 0xC3);
}

/* 5e.1 step 1: statistics of the frame intervals */
static void gs101_test_frame_stat(struct kunit *test)
{
	/* 90 Hz with one skipped TE and a pause before it */
	u32 v[] = { 250000, 11112, 11098, 22240, 11120, 11105 };
	struct gs101_frame_stat st;
	u32 one = 16667;

	KUNIT_EXPECT_EQ(test, gs101_frame_cls(8999), GS101_FRAME_LT9);
	KUNIT_EXPECT_EQ(test, gs101_frame_cls(11111), GS101_FRAME_90);
	KUNIT_EXPECT_EQ(test, gs101_frame_cls(13999), GS101_FRAME_90);
	KUNIT_EXPECT_EQ(test, gs101_frame_cls(16667), GS101_FRAME_60);
	KUNIT_EXPECT_EQ(test, gs101_frame_cls(22222), GS101_FRAME_45);
	KUNIT_EXPECT_EQ(test, gs101_frame_cls(33333), GS101_FRAME_GE28);

	gs101_frame_stat(v, ARRAY_SIZE(v), &st);
	KUNIT_EXPECT_EQ(test, st.n, 6U);
	KUNIT_EXPECT_EQ(test, st.min, 11098U);
	KUNIT_EXPECT_EQ(test, st.max, 250000U);
	/* sortiert: 11098 11105 11112 11120 22240 250000 → unterer mittlerer */
	KUNIT_EXPECT_EQ(test, st.median, 11112U);
	KUNIT_EXPECT_EQ(test, st.mean, 316675U / 6);
	KUNIT_EXPECT_EQ(test, st.cls[GS101_FRAME_LT9], 0U);
	KUNIT_EXPECT_EQ(test, st.cls[GS101_FRAME_90], 4U);
	KUNIT_EXPECT_EQ(test, st.cls[GS101_FRAME_60], 0U);
	KUNIT_EXPECT_EQ(test, st.cls[GS101_FRAME_45], 1U);
	KUNIT_EXPECT_EQ(test, st.cls[GS101_FRAME_GE28], 1U);

	gs101_frame_stat(&one, 1, &st);
	KUNIT_EXPECT_EQ(test, st.n, 1U);
	KUNIT_EXPECT_EQ(test, st.min, 16667U);
	KUNIT_EXPECT_EQ(test, st.median, 16667U);
	KUNIT_EXPECT_EQ(test, st.mean, 16667U);
	KUNIT_EXPECT_EQ(test, st.cls[GS101_FRAME_60], 1U);

	/* no measurement: everything 0, no access to the array */
	gs101_frame_stat(NULL, 0, &st);
	KUNIT_EXPECT_EQ(test, st.n, 0U);
	KUNIT_EXPECT_EQ(test, st.max, 0U);
}

static struct kunit_case gs101_hw_cases[] = {
	KUNIT_CASE(gs101_test_rdma_size),
	KUNIT_CASE(gs101_test_trig_con),
	KUNIT_CASE(gs101_test_shd_up_req),
	KUNIT_CASE(gs101_test_dpp_format),
	KUNIT_CASE(gs101_test_layout),
	KUNIT_CASE(gs101_test_dpp_addr),
	KUNIT_CASE(gs101_test_dpp_addr_in_frame),
	KUNIT_CASE(gs101_test_watchdog),
	KUNIT_CASE(gs101_test_flip_now),
	KUNIT_CASE(gs101_test_crc),
	KUNIT_CASE(gs101_test_mode_seamless),
	KUNIT_CASE(gs101_test_rate_act),
	KUNIT_CASE(gs101_test_idle),
	KUNIT_CASE(gs101_test_rate_soll),
	KUNIT_CASE(gs101_test_video_takt),
	KUNIT_CASE(gs101_test_decon_stop_state),
	KUNIT_CASE(gs101_test_decon_decisions),
	KUNIT_CASE(gs101_test_pd_decisions),
	KUNIT_CASE(gs101_test_decon_disable_act),
	KUNIT_CASE(gs101_test_dsim_disable_act),
	KUNIT_CASE(gs101_test_hiber_try),
	KUNIT_CASE(gs101_test_decon_boot),
	KUNIT_CASE(gs101_test_dpp_boot),
	KUNIT_CASE(gs101_test_dsim_boot),
	KUNIT_CASE(gs101_test_dsi_hdr),
	KUNIT_CASE(gs101_test_dsi_payload),
	KUNIT_CASE(gs101_test_dsi_rx),
	KUNIT_CASE(gs101_test_frame_stat),
	{ }
};

static struct kunit_suite gs101_hw_suite = {
	.name = "gs101-drm-hw",
	.test_cases = gs101_hw_cases,
};
kunit_test_suite(gs101_hw_suite);

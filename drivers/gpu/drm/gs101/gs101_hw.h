/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Hardware-independent helpers of the gs101 display driver: compute
 * register values and check the bootloader state. Kept apart from the
 * rest so that KUnit can test them without a device (gs101_hw_test.c).
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_HW_H__
#define __GS101_HW_H__

#include <linux/types.h>

/* Feste Anzeige in 5a: Panel S6E3FC3 mit 1080×2400 */
#define GS101_MODE_W	1080
#define GS101_MODE_H	2400

struct gs101_decon_boot {
	u32 global_con;		/* DECON_GLOBAL_CON */
	u32 data_path;		/* DECON_DATA_PATH_CON_0 */
	u32 wincon;		/* WINCON_CON_WIN des Bootloader-Fensters */
	u32 win_end;		/* WIN_END_POSITION des Bootloader-Fensters */
};

struct gs101_layout {
	u32 fb_width;
	u32 fb_height;
	u32 pitch;		/* Bytes je Zeile */
	u32 cpp;		/* Bytes je Pixel */
	u32 src_x;		/* ganze Pixel */
	u32 src_y;
	u32 src_w;
	u32 src_h;
	u32 mode_w;
	u32 mode_h;
};

/* Watchdog for a missing "frame done" (gs101_decon.c), 100 ms per round */
#define GS101_WD_MAX_RETRIES	10

enum gs101_wd_action {
	GS101_WD_COMPLETE,	/* Flip-Ereignis schicken */
	GS101_WD_RETRY,		/* frame still running: re-arm the watchdog */
};

/* Zustand des DECON (Phase 5c, Spec 4.2) */
enum gs101_decon_state {
	GS101_DECON_ADOPTED,		/* bootloader state adopted (boot) */
	GS101_DECON_ON,			/* selbst initialisiert */
	GS101_DECON_OFF,		/* stopped and reset */
	GS101_DECON_OFF_NORESET,	/* stop failed, therefore not reset */
	GS101_DECON_ERROR,		/* Init oder Reset gescheitert */
	GS101_DECON_HIBERNATION,	/* self refresh: stopped, reset, reference dropped */
};

/* What the CRTC must do when enabling (review 5c) */
enum gs101_decon_enable_act {
	GS101_DECON_ACT_KEEP,		/* already running (adopted/on): IRQs only */
	GS101_DECON_ACT_INIT,		/* reset: own init */
	GS101_DECON_ACT_RESET_INIT,	/* error: reset first */
	GS101_DECON_ACT_STOP_RESET_INIT,	/* off-without-reset: stop again first */
};

/*
 * Hibernation (step 4): what the CRTC must do when disabling, like
 * Android's decon_disable/decon_enter_hibernation
 */
enum gs101_decon_disable_act {
	GS101_DECON_DIS_STOP,		/* display off: stop, reset, plane off, release domain */
	GS101_DECON_DIS_HIBER_ENTER,	/* the same, state afterwards "hibernation" */
	GS101_DECON_DIS_HIBER_OFF,	/* display off from hibernation: only state "off" */
	GS101_DECON_DIS_NONE,		/* already in hibernation */
};

/* Hibernation (step 4): encoder off, like Android's dsim_encoder_disable */
enum gs101_dsim_disable_act {
	GS101_DSIM_DIS_STOP,		/* Display aus: stoppen, Referenz abgeben */
	GS101_DSIM_DIS_SR_ENTER,	/* Eintritt: nur Referenz abgeben (ULPS per Runtime-PM) */
	GS101_DSIM_DIS_SR_STOP,		/* display off from hibernation: get reference, stop */
	GS101_DSIM_DIS_NONE,		/* schon im Self-Refresh */
};

/* Hibernation (Schritt 4): Eintrittsversuch wie Androids _exynos_hibernation_run */
enum gs101_hiber_try {
	GS101_HIBER_TRY_ENTER,		/* Eintritts-Commit schicken */
	GS101_HIBER_TRY_BUSY,		/* blocked, DECON running: -EBUSY */
	GS101_HIBER_TRY_SKIP,		/* blocked, DECON not running: nothing */
};

/* Phase 5f: CRC of the frames sent, debugfs "crc" */
enum gs101_crc_mode {
	GS101_CRC_OFF,
	GS101_CRC_ON,		/* start bit stays set (Android's decon_reg_set_start_crc(1)) */
	GS101_CRC_REARM,	/* start bit off and on again between two frames */
	GS101_CRC_MODES
};

struct gs101_crc_state {
	enum gs101_crc_mode want;	/* debugfs */
	enum gs101_crc_mode running;	/* as the start bit was last written for */
	bool busy;			/* a frame is being sent */
	bool valid;			/* the CRC started before the frame did */
};

/* What to do with the registers, in this order */
#define GS101_CRC_ACT_READ	BIT(0)
#define GS101_CRC_ACT_STOP	BIT(1)
#define GS101_CRC_ACT_START	BIT(2)

unsigned int gs101_crc_arm(struct gs101_crc_state *c);
unsigned int gs101_crc_irq(struct gs101_crc_state *c, bool start, bool done);
enum gs101_wd_action gs101_watchdog_action(bool frame_active, unsigned int retries);
bool gs101_flip_now(bool at_start, bool own_start, bool done, bool started);
bool gs101_done_stops_watchdog(bool event_pending);
enum gs101_decon_state gs101_decon_stop_state(int perframe, int instant, int reset);
bool gs101_decon_may_start(enum gs101_decon_state s, bool dpp_ready);
bool gs101_decon_may_reset_dpp(enum gs101_decon_state s);
enum gs101_decon_enable_act gs101_decon_enable_act(enum gs101_decon_state s);
/* Phase 5d.2: power domains DPU/DISP */
bool gs101_decon_may_power_off(enum gs101_decon_state s);
bool gs101_disp_needs_restore(u32 bus_user, u32 option);
/* Hibernation (Schritt 4) */
enum gs101_decon_disable_act gs101_decon_disable_act(enum gs101_decon_state s,
						     bool self_refresh);
enum gs101_decon_state gs101_decon_hiber_state(enum gs101_decon_state stopped);
bool gs101_decon_rpm_ok(enum gs101_decon_state s);
enum gs101_dsim_disable_act gs101_dsim_disable_act(bool was_self_refresh,
						   bool self_refresh);
enum gs101_hiber_try gs101_hiber_try(bool enabled, int block_cnt,
				     enum gs101_decon_state s);

/*
 * 5e.1 step 1, measuring aid: statistics of the last frames (interval between
 * frame starts or duration frame start → frame done, in µs). The classes map
 * an interval to a frame sequence: TE every 11.1 ms (90 Hz), 16.7 ms
 * (60 Hz), 22.2 ms (45 frames/s = every second TE at 90 Hz).
 */
#define GS101_FRAME_RING	64

enum gs101_frame_cls {
	GS101_FRAME_LT9,	/* < 9 ms */
	GS101_FRAME_90,		/* 9 bis < 14 ms */
	GS101_FRAME_60,		/* 14 bis < 20 ms */
	GS101_FRAME_45,		/* 20 bis < 28 ms */
	GS101_FRAME_GE28,	/* ≥ 28 ms: Pause oder ausgelassene Bilder */
	GS101_FRAME_CLS,
};

struct gs101_frame_stat {
	unsigned int n;
	u32 min;
	u32 max;
	u32 mean;
	u32 median;		/* for an even count the lower of the two middle ones */
	unsigned int cls[GS101_FRAME_CLS];
};

/*
 * 5e.1 steps 3 and 5: modes 60/90 Hz, seamless switch and idle
 * lowering (plan sections 4.1, 4.4, 4.5). The frame rates themselves
 * are GS101_HZ_60/GS101_HZ_90 (gs101_dsim_seq.h).
 */
#define GS101_RATE_PANEL	0x1	/* panel command needed (s6e3fc3_set_refresh) */
#define GS101_RATE_DSIM		0x2	/* DSIM-Rate umstellen (gs101_dsim_set_rate) */

unsigned int gs101_mode_hz(int vrefresh);
bool gs101_mode_rate_ok(int vrefresh, bool nur_60hz);
bool gs101_mode_seamless(bool allowed, bool mode_changed, bool connectors_changed,
			 bool old_active, bool new_active, bool same_timings);
unsigned int gs101_rate_act(unsigned int soll, unsigned int panel_soll,
			    unsigned int panel_sent, unsigned int dsim_hz);
unsigned int gs101_rate_dsim_after_panel(unsigned int soll, int panel_ret);
bool gs101_idle_wanted(bool panel_idle, unsigned int modus_hz, unsigned int fest_hz);

/* Video cadence: this many slow frames in a row until the panel goes to 60 Hz */
#define GS101_VIDEO_BILDER	60
#define GS101_VIDEO_MIN_US	28000	/* shorter: interaction or more than 30 frames/s */
#define GS101_VIDEO_MAX_US	60000	/* longer: pause, does not count */

unsigned int gs101_rate_soll(unsigned int fest_hz, unsigned int modus_hz, bool deckel);
bool gs101_video_takt(unsigned int *bilder, s64 abstand_us);

enum gs101_frame_cls gs101_frame_cls(u32 us);
void gs101_frame_stat(u32 *us, unsigned int n, struct gs101_frame_stat *st);
u32 gs101_rdma_size(u32 width, u32 height);
u32 gs101_trig_con(u32 cur, bool unmask);
u32 gs101_shd_up_req(void);
int gs101_dpp_format(u32 fourcc);
int gs101_dpp_check_layout(const struct gs101_layout *l);
int gs101_dpp_check_addr(u64 addr, u64 size);
bool gs101_dpp_addr_in_frame(u64 addr, u32 base, u32 src_size);
int gs101_decon_check_boot(const struct gs101_decon_boot *b, const char **why);
int gs101_dpp_check_boot(u32 img_size, u32 base, const char **why);
int gs101_dsim_check_boot(u32 link_status1, const char **why);
u32 gs101_dsi_hdr_word(const u8 *hdr, bool bta);
u32 gs101_dsi_payload_word(const u8 *buf, size_t len, size_t off);
int gs101_dsi_rx_header(u32 word, u8 *buf, size_t rx_len, size_t *long_len);
void gs101_dsi_rx_unpack(u32 word, u8 *buf, size_t n);

#endif

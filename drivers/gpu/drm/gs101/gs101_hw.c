// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hardware-independent helpers of the gs101 display driver (see gs101_hw.h).
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/sort.h>
#include <linux/string.h>
#include <drm/drm_fourcc.h>
#include <video/mipi_display.h>

#include "gs101_hw.h"
#include "gs101_regs.h"

/* RDMA_SRC_SIZE/RDMA_IMG_SIZE: height in bits 31:16, width in bits 15:0 */
u32 gs101_rdma_size(u32 width, u32 height)
{
	return ((height & 0xffff) << 16) | (width & 0xffff);
}

/*
 * TRIG_CON like Android decon_reg_set_trigger() in hardware trigger mode:
 * unmasked = HW_TRIG_EN, masked = HW_TRIG_MASK_DECON. Other bits
 * (polarity, slave masks) stay as set by the bootloader.
 */
u32 gs101_trig_con(u32 cur, bool unmask)
{
	cur &= ~(TRIG_CON_HW_TRIG_EN | TRIG_CON_HW_TRIG_MASK_DECON);
	return cur | (unmask ? TRIG_CON_HW_TRIG_EN : TRIG_CON_HW_TRIG_MASK_DECON);
}

/*
 * Watchdog (gs101_decon.c): if a frame has started but is not finished yet,
 * the DPP may still be reading - the flip event must not go out then,
 * otherwise DRM frees the buffer while it is being scanned. Give up only
 * after GS101_WD_MAX_RETRIES rounds. With the flip at frame start (5e.1
 * step 6) the event has then mostly gone out already; if it is still
 * pending, the frame before it is running - wait as well.
 */
enum gs101_wd_action gs101_watchdog_action(bool frame_active, unsigned int retries)
{
	if (frame_active && retries < GS101_WD_MAX_RETRIES)
		return GS101_WD_RETRY;
	return GS101_WD_COMPLETE;
}

/*
 * 5e.1 step 6: when does the flip event go out (DECON IRQ)?
 * @at_start: like Android at frame start (decon_check_fs_pending_locked),
 * otherwise at frame done as up to r294. @own_start: this IRQ reports the
 * frame start of the triggered commit. @done: this IRQ reports a frame done.
 * @started: the frame start of the last commit has been seen (also in this
 * IRQ) - a frame done before that belongs to the previous frame and reports nothing.
 */
bool gs101_flip_now(bool at_start, bool own_start, bool done, bool started)
{
	return at_start ? own_start : done && started;
}

/*
 * Phase 5f: start the CRC as requested, before the trigger of a commit and at
 * the end of a frame. With the flip at frame start the commit usually comes
 * while the frame before is still being sent: then its end does it.
 */
unsigned int gs101_crc_arm(struct gs101_crc_state *c)
{
	unsigned int act = 0;

	if (c->busy)
		return 0;
	c->valid = c->want != GS101_CRC_OFF;
	if (c->running == c->want && c->want != GS101_CRC_REARM)
		return 0;
	if (c->running != GS101_CRC_OFF)
		act |= GS101_CRC_ACT_STOP;
	if (c->want != GS101_CRC_OFF)
		act |= GS101_CRC_ACT_START;
	c->running = c->want;
	return act;
}

/*
 * Phase 5f: frame start and frame done in the DECON IRQ. If both come at once
 * while a frame was being sent, the done belongs to that one and the next is
 * already on its way: too late to restart the CRC for it, its value is dropped.
 */
unsigned int gs101_crc_irq(struct gs101_crc_state *c, bool start, bool done)
{
	bool next = start && done && c->busy;
	unsigned int act = 0;

	if (start)
		c->busy = true;
	if (!done)
		return 0;
	if (c->valid && c->running == c->want && c->want != GS101_CRC_OFF)
		act = GS101_CRC_ACT_READ;
	c->busy = next;
	if (next) {
		c->valid = c->want == GS101_CRC_ON && c->running == GS101_CRC_ON;
		return act;
	}
	return act | gs101_crc_arm(c);
}

/*
 * Frame done clears the watchdog only if no flip event is pending:
 * with the flip at frame start the next commit already triggers while
 * the frame is still running - the watchdog then belongs to it.
 */
bool gs101_done_stops_watchdog(bool event_pending)
{
	return !event_pending;
}

/*
 * 5e.1 step 3: frame rate of a DRM mode. Like Android the connector offers
 * exactly 60 and 90 Hz (s6e3fc3_modes); mode_valid lets nothing else through.
 */
unsigned int gs101_mode_hz(int vrefresh)
{
	return vrefresh == 90 ? 90 : 60;
}

/* mode_valid of the CRTC: only 60 and 90 Hz, with kill switch nur_60hz only 60 */
bool gs101_mode_rate_ok(int vrefresh, bool nur_60hz)
{
	return vrefresh == 60 || (vrefresh == 90 && !nur_60hz);
}

/*
 * Seamless mode switch like Android's decon_check_modeset together with
 * exynos_panel_atomic_check (seamless_possible) and s6e3fc3_is_mode_seamless:
 * the old state is effectively active (on or self refresh), the new one active,
 * the connector stays and the modes differ only in the clock
 * (@same_timings = drm_mode_equal_no_clocks). Then the check reverts
 * mode_changed: no off/on, the flush switches the frame rate.
 * @allowed: switch gs101_drm.seamless.
 */
bool gs101_mode_seamless(bool allowed, bool mode_changed, bool connectors_changed,
			 bool old_active, bool new_active, bool same_timings)
{
	return allowed && mode_changed && !connectors_changed && old_active &&
	       new_active && same_timings;
}

/*
 * What the flush must switch before the frame (Android's
 * decon_seamless_mode_set: panel first, then DSIM). @soll: frame rate of the
 * mode (or the one fixed by hand), @panel_soll/@panel_sent: what the panel
 * has remembered and what it got last (0 = unknown or off),
 * @dsim_hz: DSIM rate. After enabling everything matches (init with the
 * frame rate of the mode): then no command may go out, the DSIM blocks
 * commands between TE-on and the first frame. During idle lowering the
 * panel is at 60, the DSIM at 90: only the panel command.
 */
unsigned int gs101_rate_act(unsigned int soll, unsigned int panel_soll,
			    unsigned int panel_sent, unsigned int dsim_hz)
{
	unsigned int act = 0;

	if (panel_soll != soll || panel_sent != soll)
		act |= GS101_RATE_PANEL;
	if (dsim_hz != soll)
		act |= GS101_RATE_DSIM;
	return act;
}

/*
 * DSIM rate after the panel command (@panel_ret like s6e3fc3_set_refresh):
 * if it failed, the panel's frame rate is unknown - then 90 Hz, never
 * below the panel rate (TE guard 15.8 ms hid every second TE of a
 * 90 Hz panel, plan 4.1).
 */
unsigned int gs101_rate_dsim_after_panel(unsigned int soll, int panel_ret)
{
	return panel_ret < 0 ? 90 : soll;
}

/*
 * 5e.1 step 5: idle lowering only if the switch panel_idle is
 * set, the mode has 90 Hz and nobody has fixed the frame rate by hand
 * (debugfs "hz"). At 60 Hz there is nothing to lower.
 */
bool gs101_idle_wanted(bool panel_idle, unsigned int modus_hz, unsigned int fest_hz)
{
	return panel_idle && !fest_hz && modus_hz == 90;
}

/*
 * Frame rate to set: fixed by hand, otherwise that of the mode, with the
 * cap (power saving mode, Android's PRIORITY_LOW_POWER_MODE) at most 60.
 */
unsigned int gs101_rate_soll(unsigned int fest_hz, unsigned int modus_hz, bool deckel)
{
	if (fest_hz)
		return fest_hz;
	return deckel && modus_hz > 60 ? 60 : modus_hz;
}

/*
 * Is a video with at most 30 frames/s playing? SurfaceFlinger picks
 * 60 Hz per content for that (24, 25 and 30 fit there as well as at 90). Here
 * the interval between frames @abstand_us counts: after GS101_VIDEO_BILDER
 * slow ones in a row yes, one fast frame (interaction, animation) ends
 * it immediately. The caller keeps @bilder.
 */
bool gs101_video_takt(unsigned int *bilder, s64 abstand_us)
{
	if (abstand_us < GS101_VIDEO_MIN_US)
		*bilder = 0;
	else if (abstand_us <= GS101_VIDEO_MAX_US && *bilder < GS101_VIDEO_BILDER)
		(*bilder)++;

	return *bilder >= GS101_VIDEO_BILDER;
}

/*
 * State after display off (CAL decon_reg_stop): first stop per frame,
 * if that fails, instantly. Reset only after a successful
 * stop. @perframe, @instant, @reset are the results of the sequences;
 * sequences that did not run do not count (@instant 0, @reset -ECANCELED).
 */
enum gs101_decon_state gs101_decon_stop_state(int perframe, int instant, int reset)
{
	if (perframe && instant)
		return GS101_DECON_OFF_NORESET;
	return reset ? GS101_DECON_ERROR : GS101_DECON_OFF;
}

/*
 * Start in the commit only with a set-up DECON and a ready plane: after
 * a reset RDMA_BASEADDR_Y8 is 0, a half set-up DECON (error,
 * off-without-reset) would transfer something unknown (review 5c).
 */
bool gs101_decon_may_start(enum gs101_decon_state s, bool dpp_ready)
{
	return (s == GS101_DECON_ADOPTED || s == GS101_DECON_ON) && dpp_ready;
}

/*
 * Reset the DPP (IDMA) only when the DECON is stopped: after a
 * failed stop the DMA may still be reading (spec 5c 4.3, review 5c).
 */
bool gs101_decon_may_reset_dpp(enum gs101_decon_state s)
{
	return s != GS101_DECON_OFF_NORESET;
}

/*
 * Phase 5d.2: the DECON drops its runtime PM reference (and with it the
 * domains DPU/DISP) only when it is stopped and reset. After
 * a failed stop or reset it could still be running. Hibernation
 * (step 4): the entry stops and resets like display off.
 */
bool gs101_decon_may_power_off(enum gs101_decon_state s)
{
	return s == GS101_DECON_OFF || s == GS101_DECON_HIBERNATION;
}

/*
 * Phase 5d.2: has a power-off of domain DISP cleared CMU_DISP? Then the
 * bus clock mux is at OSCCLK (reset 0) or the auto-gating option at 0
 * (pre-test 3). Bootloader values: mux 0x10, option 0xF1000000.
 */
bool gs101_disp_needs_restore(u32 bus_user, u32 option)
{
	return bus_user != 0x00000010 || option != 0xF1000000;
}

/* CRTC on: what is needed before the first commit (spec 5c 4.4, review 5c) */
enum gs101_decon_enable_act gs101_decon_enable_act(enum gs101_decon_state s)
{
	switch (s) {
	case GS101_DECON_ADOPTED:
	case GS101_DECON_ON:
		return GS101_DECON_ACT_KEEP;
	case GS101_DECON_OFF:
	case GS101_DECON_HIBERNATION:	/* Austritt: wie Androids decon_exit_hibernation volle Init */
		return GS101_DECON_ACT_INIT;
	case GS101_DECON_OFF_NORESET:
		return GS101_DECON_ACT_STOP_RESET_INIT;
	case GS101_DECON_ERROR:
	default:
		return GS101_DECON_ACT_RESET_INIT;
	}
}

/*
 * Hibernation (step 4), CRTC off, like Android's decon_disable: with
 * @self_refresh (new state self_refresh_active) a running DECON enters
 * hibernation; if it is already there, everything stays as it
 * is. Without @self_refresh (display off) a DECON in hibernation only
 * becomes "off" - it is already stopped and has dropped its reference.
 * A DECON in an error state takes the usual path (stop, reset).
 */
enum gs101_decon_disable_act gs101_decon_disable_act(enum gs101_decon_state s,
						     bool self_refresh)
{
	if (s == GS101_DECON_HIBERNATION)
		return self_refresh ? GS101_DECON_DIS_NONE : GS101_DECON_DIS_HIBER_OFF;
	if (self_refresh && (s == GS101_DECON_ADOPTED || s == GS101_DECON_ON))
		return GS101_DECON_DIS_HIBER_ENTER;
	return GS101_DECON_DIS_STOP;
}

/*
 * State after the stop at hibernation entry: stopped and
 * reset means "hibernation". A failed stop or reset stays what it is
 * (off-without-reset, error): then the DECON does not drop its
 * reference, and the next power-on stops or resets again.
 */
enum gs101_decon_state gs101_decon_hiber_state(enum gs101_decon_state stopped)
{
	return stopped == GS101_DECON_OFF ? GS101_DECON_HIBERNATION : stopped;
}

/*
 * Runtime callbacks of the DECON (cmu_dpu gates) like Android's
 * decon_runtime_suspend/_resume: not while it is running (on, adopted).
 */
bool gs101_decon_rpm_ok(enum gs101_decon_state s)
{
	return s != GS101_DECON_ADOPTED && s != GS101_DECON_ON;
}

/*
 * Encoder off like Android's dsim_encoder_disable: self refresh in the new
 * state = entry (only drop the reference); from self refresh to fully off
 * = first get the reference (ULPS exit), then the usual stop.
 */
enum gs101_dsim_disable_act gs101_dsim_disable_act(bool was_self_refresh,
						   bool self_refresh)
{
	if (self_refresh)
		return was_self_refresh ? GS101_DSIM_DIS_NONE : GS101_DSIM_DIS_SR_ENTER;
	return was_self_refresh ? GS101_DSIM_DIS_SR_STOP : GS101_DSIM_DIS_STOP;
}

/*
 * Android's is_hibernaton_blocked/_exynos_hibernation_run: entry only
 * if enabled, nothing blocks and the DECON is running. Blocked with the
 * DECON running, Android returns -EBUSY, otherwise nothing. "Adopted" counts
 * as running here (deviation: Android blocks in state HANDOVER, which
 * ends there with the first enable; in the port "adopted" stays until
 * the first display off, phase 5c).
 */
enum gs101_hiber_try gs101_hiber_try(bool enabled, int block_cnt,
				     enum gs101_decon_state s)
{
	bool on = s == GS101_DECON_ADOPTED || s == GS101_DECON_ON;

	if (!enabled || block_cnt > 0 || !on)
		return on ? GS101_HIBER_TRY_BUSY : GS101_HIBER_TRY_SKIP;
	return GS101_HIBER_TRY_ENTER;
}

/*
 * Shadow update for DECON (global + compression) and all six windows like
 * Android (decon_reg_all_win_shadow_update_req, cal_9845/decon_reg.c:
 * 2011-2018) - up to r331 only window 5. Both planes thus change in the same
 * frame, and a window that was switched off really goes away.
 */
u32 gs101_shd_up_req(void)
{
	return SHD_REG_UP_REQ_GLOBAL | SHD_REG_UP_REQ_CMP | SHD_REG_UP_REQ_WINS;
}

/*
 * Format code for RDMA_IN_CTRL_0. Open according to spec 4.2: the bootloader
 * uses 0 with correct colours for a8r8g8b8 (= DRM ARGB8888), the Android table
 * says 3 or 7. Default is the bootloader assignment; the cross-check with a
 * test image happens in task 5 (debugfs dpp_format_override).
 */
int gs101_dpp_format(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_ARGB8888:
		return 0;
	case DRM_FORMAT_XRGB8888:
		return 4;
	default:
		return -EINVAL;
	}
}

/*
 * The DPP has no stride register in the path used: the buffer width including
 * padding (pitch / 4) is in RDMA_SRC_SIZE, the visible area in
 * RDMA_IMG_SIZE. A full screen from (0,0) without scaling is required.
 */
int gs101_dpp_check_layout(const struct gs101_layout *l)
{
	if (l->cpp != 4 || l->pitch % 4 || l->pitch < l->fb_width * 4)
		return -EINVAL;
	if (l->src_x || l->src_y || l->src_w != l->mode_w ||
	    l->src_h != l->mode_h)
		return -EINVAL;
	if (l->fb_width < l->mode_w || l->fb_height < l->mode_h)
		return -EINVAL;
	if (l->pitch / 4 > 0xffff || l->fb_height > 0xffff)
		return -EINVAL;
	return 0;
}

/*
 * RDMA_BASEADDR_Y8 has 32 bits: the whole buffer must be below 4 GiB,
 * otherwise the DPP reads at a truncated address. Checked in
 * atomic_check, so that such a commit does not trigger a frame at all
 * (otherwise the DPP would keep showing the old, then freed buffer).
 */
int gs101_dpp_check_addr(u64 addr, u64 size)
{
	if (!addr || !size || addr + size > 0x100000000ULL)
		return -EINVAL;
	return 0;
}

/*
 * 5e.3 step 3 (SysMMU fault handler): is @addr inside the frame that
 * the DMA is currently reading? @base = RDMA_BASEADDR_Y8, @src_size = RDMA_SRC_SIZE
 * (height in bits 31:16, width in bits 15:0, 4 bytes per pixel). A fault
 * inside means "mapping missing or already removed", outside "the DMA
 * reads beyond the frame" (prefetch) or the address is wrong.
 */
bool gs101_dpp_addr_in_frame(u64 addr, u32 base, u32 src_size)
{
	u64 len = (u64)(src_size & 0xffff) * (src_size >> 16) * 4;

	return base && len && addr >= base && addr - base < len;
}

int gs101_decon_check_boot(const struct gs101_decon_boot *b, const char **why)
{
	const u32 need = GLOBAL_CON_DECON_EN | GLOBAL_CON_DECON_EN_F |
			 GLOBAL_CON_OPERATION_MODE_CMD;

	if ((b->global_con & need) != need) {
		*why = "DECON0 aus oder nicht im Command-Mode";
		return -ENODEV;
	}
	if (b->data_path != GS101_BOOT_DATA_PATH) {
		*why = "Datenpfad ist nicht DSC0+DSC1 -> DSIM0";
		return -ENODEV;
	}
	if (!(b->wincon & WIN_EN) || WIN_CHMAP_GET(b->wincon) != 0) {
		*why = "Fenster 5 nicht aktiv auf Kanal 0";
		return -ENODEV;
	}
	if (b->win_end != (((GS101_MODE_H - 1) << 16) | (GS101_MODE_W - 1))) {
		*why = "Fenster 5 nicht im Vollbild";
		return -ENODEV;
	}
	return 0;
}

int gs101_dpp_check_boot(u32 img_size, u32 base, const char **why)
{
	if (img_size != gs101_rdma_size(GS101_MODE_W, GS101_MODE_H)) {
		*why = "Ebene L0 nicht 1080x2400";
		return -ENODEV;
	}
	if (!base) {
		*why = "Ebene L0 ohne Bildadresse";
		return -ENODEV;
	}
	return 0;
}

int gs101_dsim_check_boot(u32 link_status1, const char **why)
{
	if (!(link_status1 & LINK_STATUS1_CMD_MODE)) {
		*why = "DSIM0 nicht im Command-Mode";
		return -ENODEV;
	}
	return 0;
}

/* DSIM_PKTHDR: Datentyp | Daten0 << 8 | Daten1 << 16 | BTA; ECC rechnet der DSIM */
u32 gs101_dsi_hdr_word(const u8 *hdr, bool bta)
{
	return hdr[0] | (hdr[1] << 8) | (hdr[2] << 16) | (bta ? PKTHDR_BTA : 0);
}

/* Up to 4 payload bytes from @off, little endian, as DSIM_PAYLOAD expects them */
u32 gs101_dsi_payload_word(const u8 *buf, size_t len, size_t off)
{
	u32 v = 0;
	size_t i;

	for (i = 0; i < 4 && off + i < len; i++)
		v |= (u32)buf[off + i] << (8 * i);
	return v;
}

/*
 * Evaluates the first word from DSIM_RXFIFO (like Android dsim_read_data()).
 * Short responses go directly into @buf (return: number of bytes). For long
 * ones @long_len returns the payload length, limited to @rx_len; the caller
 * fetches it word by word with gs101_dsi_rx_unpack() (return 0).
 */
int gs101_dsi_rx_header(u32 word, u8 *buf, size_t rx_len, size_t *long_len)
{
	size_t n;

	*long_len = 0;
	switch (word & 0xff) {
	case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
		return -EIO;
	case MIPI_DSI_RX_END_OF_TRANSMISSION:
		return 0;
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
		n = min_t(size_t, rx_len, 2);
		break;
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
		n = min_t(size_t, rx_len, 1);
		break;
	case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
	case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
		*long_len = min_t(size_t, rx_len, (word >> 8) & 0xffff);
		return 0;
	default:
		return -EPROTO;
	}
	gs101_dsi_rx_unpack(word >> 8, buf, n);
	return n;
}

void gs101_dsi_rx_unpack(u32 word, u8 *buf, size_t n)
{
	size_t i;

	for (i = 0; i < n && i < 4; i++)
		buf[i] = (word >> (8 * i)) & 0xff;
}

enum gs101_frame_cls gs101_frame_cls(u32 us)
{
	if (us < 9000)
		return GS101_FRAME_LT9;
	if (us < 14000)
		return GS101_FRAME_90;
	if (us < 20000)
		return GS101_FRAME_60;
	if (us < 28000)
		return GS101_FRAME_45;
	return GS101_FRAME_GE28;
}

static int gs101_cmp_u32(const void *a, const void *b)
{
	u32 x = *(const u32 *)a, y = *(const u32 *)b;

	return x < y ? -1 : x > y;
}

/* @us gets sorted (pass a copy); @n = 0 yields all zeros */
void gs101_frame_stat(u32 *us, unsigned int n, struct gs101_frame_stat *st)
{
	unsigned int i;
	u64 sum = 0;

	memset(st, 0, sizeof(*st));
	if (!n)
		return;
	sort(us, n, sizeof(*us), gs101_cmp_u32, NULL);
	for (i = 0; i < n; i++) {
		sum += us[i];
		st->cls[gs101_frame_cls(us[i])]++;
	}
	st->n = n;
	st->min = us[0];
	st->max = us[n - 1];
	st->median = us[(n - 1) / 2];
	st->mean = div_u64(sum, n);
}

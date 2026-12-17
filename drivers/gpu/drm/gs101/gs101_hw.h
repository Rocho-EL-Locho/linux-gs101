/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Hardware-unabhängige Helfer des gs101-Anzeigetreibers: Registerwerte
 * berechnen und den Bootloader-Zustand prüfen. Getrennt vom Rest, damit
 * KUnit sie ohne Gerät testen kann (gs101_hw_test.c).
 *
 * Lokal für das Pixel 6, nicht für upstream.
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

/* Wächter für ausbleibendes „Bildende“ (gs101_decon.c), je Runde 100 ms */
#define GS101_WD_MAX_RETRIES	10

enum gs101_wd_action {
	GS101_WD_COMPLETE,	/* Flip-Ereignis schicken */
	GS101_WD_RETRY,		/* Bild läuft noch: Wächter neu stellen */
};

/* Zustand des DECON (Phase 5c, Spec 4.2) */
enum gs101_decon_state {
	GS101_DECON_ADOPTED,		/* Bootloader-Zustand übernommen (Boot) */
	GS101_DECON_ON,			/* selbst initialisiert */
	GS101_DECON_OFF,		/* gestoppt und zurückgesetzt */
	GS101_DECON_OFF_NORESET,	/* Stopp gescheitert, darum nicht zurückgesetzt */
	GS101_DECON_ERROR,		/* Init oder Reset gescheitert */
	GS101_DECON_HIBERNATION,	/* Self-Refresh: gestoppt, zurückgesetzt, Referenz abgegeben */
};

/* Was der CRTC beim Einschalten tun muss (Review 5c) */
enum gs101_decon_enable_act {
	GS101_DECON_ACT_KEEP,		/* läuft schon (übernommen/an): nur IRQs */
	GS101_DECON_ACT_INIT,		/* zurückgesetzt: eigene Init */
	GS101_DECON_ACT_RESET_INIT,	/* fehler: erst zurücksetzen */
	GS101_DECON_ACT_STOP_RESET_INIT,	/* aus-ohne-reset: erst erneut stoppen */
};

/*
 * Hibernation (Schritt 4): was der CRTC beim Abschalten tun muss, wie
 * Androids decon_disable/decon_enter_hibernation
 */
enum gs101_decon_disable_act {
	GS101_DECON_DIS_STOP,		/* Display aus: stoppen, zurücksetzen, Ebene ab, Domäne abgeben */
	GS101_DECON_DIS_HIBER_ENTER,	/* dasselbe, Zustand danach „hibernation“ */
	GS101_DECON_DIS_HIBER_OFF,	/* Display aus aus der Hibernation: nur Zustand „aus“ */
	GS101_DECON_DIS_NONE,		/* schon in der Hibernation */
};

/* Hibernation (Schritt 4): Encoder aus, wie Androids dsim_encoder_disable */
enum gs101_dsim_disable_act {
	GS101_DSIM_DIS_STOP,		/* Display aus: stoppen, Referenz abgeben */
	GS101_DSIM_DIS_SR_ENTER,	/* Eintritt: nur Referenz abgeben (ULPS per Runtime-PM) */
	GS101_DSIM_DIS_SR_STOP,		/* Display aus aus der Hibernation: Referenz holen, stoppen */
	GS101_DSIM_DIS_NONE,		/* schon im Self-Refresh */
};

/* Hibernation (Schritt 4): Eintrittsversuch wie Androids _exynos_hibernation_run */
enum gs101_hiber_try {
	GS101_HIBER_TRY_ENTER,		/* Eintritts-Commit schicken */
	GS101_HIBER_TRY_BUSY,		/* gesperrt, DECON läuft: -EBUSY */
	GS101_HIBER_TRY_SKIP,		/* gesperrt, DECON läuft nicht: nichts */
};

enum gs101_wd_action gs101_watchdog_action(bool frame_active, unsigned int retries);
bool gs101_flip_now(bool at_start, bool own_start, bool done, bool started);
bool gs101_done_stops_watchdog(bool event_pending);
enum gs101_decon_state gs101_decon_stop_state(int perframe, int instant, int reset);
bool gs101_decon_may_start(enum gs101_decon_state s, bool dpp_ready);
bool gs101_decon_may_reset_dpp(enum gs101_decon_state s);
enum gs101_decon_enable_act gs101_decon_enable_act(enum gs101_decon_state s);
/* Phase 5d.2: Energiedomänen DPU/DISP */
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
 * 5e.1 Schritt 1, Messmittel: Kennwerte der letzten Bilder (Abstand der
 * Bildstarts bzw. Dauer Bildstart → Bildende, in µs). Die Klassen ordnen
 * einen Abstand einer Bildfolge zu: TE alle 11,1 ms (90 Hz), 16,7 ms
 * (60 Hz), 22,2 ms (45 Bilder/s = jedes zweite TE bei 90 Hz).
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
	u32 median;		/* bei gerader Anzahl der untere der beiden mittleren */
	unsigned int cls[GS101_FRAME_CLS];
};

/*
 * 5e.1 Schritte 3 und 5: Modi 60/90 Hz, nahtloser Wechsel und
 * Leerlauf-Absenkung (Plan Abschnitte 4.1, 4.4, 4.5). Die Bildraten selbst
 * sind GS101_HZ_60/GS101_HZ_90 (gs101_dsim_seq.h).
 */
#define GS101_RATE_PANEL	0x1	/* Panel-Befehl nötig (s6e3fc3_set_refresh) */
#define GS101_RATE_DSIM		0x2	/* DSIM-Rate umstellen (gs101_dsim_set_rate) */

unsigned int gs101_mode_hz(int vrefresh);
bool gs101_mode_rate_ok(int vrefresh, bool nur_60hz);
bool gs101_mode_seamless(bool allowed, bool mode_changed, bool connectors_changed,
			 bool old_active, bool new_active, bool same_timings);
unsigned int gs101_rate_act(unsigned int soll, unsigned int panel_soll,
			    unsigned int panel_sent, unsigned int dsim_hz);
unsigned int gs101_rate_dsim_after_panel(unsigned int soll, int panel_ret);
bool gs101_idle_wanted(bool panel_idle, unsigned int modus_hz, unsigned int fest_hz);

/* Videotakt: so viele langsame Bilder in Folge, bis das Panel auf 60 Hz geht */
#define GS101_VIDEO_BILDER	60
#define GS101_VIDEO_MIN_US	28000	/* kürzer: Bedienung oder mehr als 30 Bilder/s */
#define GS101_VIDEO_MAX_US	60000	/* länger: Pause, zählt nicht */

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

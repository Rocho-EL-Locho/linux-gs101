// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hardware-unabhängige Helfer des gs101-Anzeigetreibers (siehe gs101_hw.h).
 *
 * Lokal für das Pixel 6, nicht für upstream.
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

/* RDMA_SRC_SIZE/RDMA_IMG_SIZE: Höhe in Bit 31:16, Breite in Bit 15:0 */
u32 gs101_rdma_size(u32 width, u32 height)
{
	return ((height & 0xffff) << 16) | (width & 0xffff);
}

/*
 * TRIG_CON wie Android decon_reg_set_trigger() im Hardware-Trigger-Modus:
 * entmaskiert = HW_TRIG_EN, maskiert = HW_TRIG_MASK_DECON. Übrige Bits
 * (Polarität, Slave-Masken) bleiben wie vom Bootloader gesetzt.
 */
u32 gs101_trig_con(u32 cur, bool unmask)
{
	cur &= ~(TRIG_CON_HW_TRIG_EN | TRIG_CON_HW_TRIG_MASK_DECON);
	return cur | (unmask ? TRIG_CON_HW_TRIG_EN : TRIG_CON_HW_TRIG_MASK_DECON);
}

/*
 * Wächter (gs101_decon.c): Ist ein Bild gestartet, aber noch nicht fertig,
 * liest der DPP womöglich noch – das Flip-Ereignis darf dann nicht raus,
 * sonst gibt DRM den Puffer frei, während er gescannt wird. Erst nach
 * GS101_WD_MAX_RETRIES Runden aufgeben. Mit dem Flip beim Bildstart (5e.1
 * Schritt 6) ist das Ereignis dann meist schon raus; steht es noch aus,
 * läuft das Bild davor – ebenfalls warten.
 */
enum gs101_wd_action gs101_watchdog_action(bool frame_active, unsigned int retries)
{
	if (frame_active && retries < GS101_WD_MAX_RETRIES)
		return GS101_WD_RETRY;
	return GS101_WD_COMPLETE;
}

/*
 * 5e.1 Schritt 6: Wann geht das Flip-Ereignis raus (IRQ des DECON)?
 * @at_start: wie Android beim Bildstart (decon_check_fs_pending_locked),
 * sonst beim Bildende wie bis r294. @own_start: Dieser IRQ meldet den
 * Bildstart des ausgelösten Commits. @done: Dieser IRQ meldet ein Bildende.
 * @started: Der Bildstart des letzten Commits ist gesehen (auch in diesem
 * IRQ) – ein Bildende davor gehört zum vorigen Bild und meldet nichts.
 */
bool gs101_flip_now(bool at_start, bool own_start, bool done, bool started)
{
	return at_start ? own_start : done && started;
}

/*
 * Das Bildende räumt den Wächter nur ab, wenn kein Flip-Ereignis aussteht:
 * Mit dem Flip beim Bildstart löst der nächste Commit schon aus, während
 * das Bild noch läuft – der Wächter gehört dann ihm.
 */
bool gs101_done_stops_watchdog(bool event_pending)
{
	return !event_pending;
}

/*
 * 5e.1 Schritt 3: Bildrate eines DRM-Modus. Der Connector bietet wie Android
 * genau 60 und 90 Hz (s6e3fc3_modes); mode_valid lässt nichts anderes durch.
 */
unsigned int gs101_mode_hz(int vrefresh)
{
	return vrefresh == 90 ? 90 : 60;
}

/* mode_valid des CRTC: nur 60 und 90 Hz, mit dem Notschalter nur_60hz nur 60 */
bool gs101_mode_rate_ok(int vrefresh, bool nur_60hz)
{
	return vrefresh == 60 || (vrefresh == 90 && !nur_60hz);
}

/*
 * Nahtloser Moduswechsel wie Androids decon_check_modeset zusammen mit
 * exynos_panel_atomic_check (seamless_possible) und s6e3fc3_is_mode_seamless:
 * Der alte Zustand ist effektiv aktiv (an oder Self-Refresh), der neue aktiv,
 * der Connector bleibt und die Modi unterscheiden sich nur im Takt
 * (@same_timings = drm_mode_equal_no_clocks). Dann nimmt der Check
 * mode_changed zurück: kein Aus/An, die Bildrate stellt der Flush um.
 * @allowed: Schalter gs101_drm.seamless.
 */
bool gs101_mode_seamless(bool allowed, bool mode_changed, bool connectors_changed,
			 bool old_active, bool new_active, bool same_timings)
{
	return allowed && mode_changed && !connectors_changed && old_active &&
	       new_active && same_timings;
}

/*
 * Was der Flush vor dem Bild umstellen muss (Androids
 * decon_seamless_mode_set: erst Panel, dann DSIM). @soll: Bildrate des Modus
 * (bzw. die von Hand festgelegte), @panel_soll/@panel_sent: was das Panel
 * sich gemerkt hat und was es zuletzt bekam (0 = unbekannt oder aus),
 * @dsim_hz: DSIM-Rate. Nach dem Einschalten stimmt alles (Init mit der
 * Bildrate des Modus): Dann darf kein Befehl gehen, der DSIM sperrt Befehle
 * zwischen TE-an und erstem Bild. Während der Leerlauf-Absenkung steht das
 * Panel auf 60, der DSIM auf 90: nur der Panel-Befehl.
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
 * DSIM-Rate nach dem Panel-Befehl (@panel_ret wie s6e3fc3_set_refresh):
 * Scheiterte er, ist die Bildrate des Panels unbekannt – dann 90 Hz, nie
 * unter die Panel-Rate (TE-Schutz 15,8 ms verdeckte jedes zweite TE eines
 * 90-Hz-Panels, Plan 4.1).
 */
unsigned int gs101_rate_dsim_after_panel(unsigned int soll, int panel_ret)
{
	return panel_ret < 0 ? 90 : soll;
}

/*
 * 5e.1 Schritt 5: Leerlauf-Absenkung nur, wenn der Schalter panel_idle
 * gesetzt ist, der Modus 90 Hz hat und niemand die Bildrate von Hand
 * festgelegt hat (debugfs „hz“). Bei 60 Hz gibt es nichts abzusenken.
 */
bool gs101_idle_wanted(bool panel_idle, unsigned int modus_hz, unsigned int fest_hz)
{
	return panel_idle && !fest_hz && modus_hz == 90;
}

/*
 * Einzustellende Bildrate: von Hand festgelegt, sonst die des Modus, mit dem
 * Deckel (Energiesparmodus, Androids PRIORITY_LOW_POWER_MODE) höchstens 60.
 */
unsigned int gs101_rate_soll(unsigned int fest_hz, unsigned int modus_hz, bool deckel)
{
	if (fest_hz)
		return fest_hz;
	return deckel && modus_hz > 60 ? 60 : modus_hz;
}

/*
 * Spielt gerade ein Video mit höchstens 30 Bildern/s? SurfaceFlinger wählt
 * dafür je Inhalt 60 Hz (24, 25 und 30 passen dort so gut wie bei 90). Hier
 * zählt der Abstand der Bilder @abstand_us: nach GS101_VIDEO_BILDER
 * langsamen in Folge ja, ein schnelles Bild (Bedienung, Animation) beendet
 * es sofort. @bilder merkt sich der Aufrufer.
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
 * Zustand nach Display aus (CAL decon_reg_stop): erst per-frame stoppen,
 * scheitert das, sofort. Zurückgesetzt wird nur nach einem gelungenen
 * Stopp. @perframe, @instant, @reset sind die Ergebnisse der Abläufe;
 * nicht gelaufene Abläufe zählen nicht (@instant 0, @reset -ECANCELED).
 */
enum gs101_decon_state gs101_decon_stop_state(int perframe, int instant, int reset)
{
	if (perframe && instant)
		return GS101_DECON_OFF_NORESET;
	return reset ? GS101_DECON_ERROR : GS101_DECON_OFF;
}

/*
 * Start im Commit nur mit eingerichtetem DECON und fertiger Ebene: Nach
 * einem Reset steht RDMA_BASEADDR_Y8 auf 0, ein halb eingerichteter
 * DECON (fehler, aus-ohne-reset) würde Unbekanntes übertragen (Review 5c).
 */
bool gs101_decon_may_start(enum gs101_decon_state s, bool dpp_ready)
{
	return (s == GS101_DECON_ADOPTED || s == GS101_DECON_ON) && dpp_ready;
}

/*
 * Den DPP (IDMA) erst zurücksetzen, wenn der DECON steht: Nach einem
 * gescheiterten Stopp liest der DMA womöglich noch (Spec 5c 4.3, Review 5c).
 */
bool gs101_decon_may_reset_dpp(enum gs101_decon_state s)
{
	return s != GS101_DECON_OFF_NORESET;
}

/*
 * Phase 5d.2: Der DECON gibt seine Runtime-PM-Referenz (und damit die
 * Domänen DPU/DISP) nur ab, wenn er gestoppt und zurückgesetzt ist. Nach
 * einem gescheiterten Stopp oder Reset könnte er noch laufen. Hibernation
 * (Schritt 4): Der Eintritt stoppt und setzt zurück wie Display aus.
 */
bool gs101_decon_may_power_off(enum gs101_decon_state s)
{
	return s == GS101_DECON_OFF || s == GS101_DECON_HIBERNATION;
}

/*
 * Phase 5d.2: Hat ein Aus der Domäne DISP CMU_DISP gelöscht? Dann steht der
 * Bus-Takt-Mux auf OSCCLK (Reset 0) bzw. die Auto-Gating-Option auf 0
 * (Vorab-Test 3). Bootloader-Werte: Mux 0x10, Option 0xF1000000.
 */
bool gs101_disp_needs_restore(u32 bus_user, u32 option)
{
	return bus_user != 0x00000010 || option != 0xF1000000;
}

/* CRTC an: was vor dem ersten Commit nötig ist (Spec 5c 4.4, Review 5c) */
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
 * Hibernation (Schritt 4), CRTC aus, wie Androids decon_disable: Mit
 * @self_refresh (neuer Zustand self_refresh_active) tritt ein laufender
 * DECON in die Hibernation ein; steht er schon dort, bleibt alles, wie es
 * ist. Ohne @self_refresh (Display aus) wird ein DECON in der Hibernation
 * nur „aus“ – er ist schon gestoppt und hat seine Referenz abgegeben.
 * Ein DECON in einem Fehlerzustand geht den gewohnten Weg (Stopp, Reset).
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
 * Zustand nach dem Stopp beim Hibernation-Eintritt: gestoppt und
 * zurückgesetzt heißt „hibernation“. Ein gescheiterter Stopp oder Reset
 * bleibt, was er ist (aus-ohne-reset, fehler): Dann gibt der DECON seine
 * Referenz nicht ab, und das nächste An stoppt bzw. setzt erneut zurück.
 */
enum gs101_decon_state gs101_decon_hiber_state(enum gs101_decon_state stopped)
{
	return stopped == GS101_DECON_OFF ? GS101_DECON_HIBERNATION : stopped;
}

/*
 * Runtime-Rückrufe des DECON (cmu_dpu-Gates) wie Androids
 * decon_runtime_suspend/_resume: nicht, solange er läuft (an, übernommen).
 */
bool gs101_decon_rpm_ok(enum gs101_decon_state s)
{
	return s != GS101_DECON_ADOPTED && s != GS101_DECON_ON;
}

/*
 * Encoder aus wie Androids dsim_encoder_disable: Self-Refresh im neuen
 * Zustand = Eintritt (nur Referenz abgeben); aus dem Self-Refresh ganz aus
 * = erst Referenz holen (ULPS-Austritt), dann der gewohnte Stopp.
 */
enum gs101_dsim_disable_act gs101_dsim_disable_act(bool was_self_refresh,
						   bool self_refresh)
{
	if (self_refresh)
		return was_self_refresh ? GS101_DSIM_DIS_NONE : GS101_DSIM_DIS_SR_ENTER;
	return was_self_refresh ? GS101_DSIM_DIS_SR_STOP : GS101_DSIM_DIS_STOP;
}

/*
 * Androids is_hibernaton_blocked/_exynos_hibernation_run: Eintritt nur,
 * wenn eingeschaltet, nichts sperrt und der DECON läuft. Gesperrt bei
 * laufendem DECON liefert Android -EBUSY, sonst nichts. „Übernommen“ zählt
 * hier als laufend (Abweichung: Android sperrt im Zustand HANDOVER, der
 * dort mit dem ersten Einschalten endet; im Port bleibt „übernommen“ bis
 * zum ersten Display aus, Phase 5c).
 */
enum gs101_hiber_try gs101_hiber_try(bool enabled, int block_cnt,
				     enum gs101_decon_state s)
{
	bool on = s == GS101_DECON_ADOPTED || s == GS101_DECON_ON;

	if (!enabled || block_cnt > 0 || !on)
		return on ? GS101_HIBER_TRY_BUSY : GS101_HIBER_TRY_SKIP;
	return GS101_HIBER_TRY_ENTER;
}

/* Shadow-Update für DECON (global + Kompression) und das Bootloader-Fenster */
u32 gs101_shd_up_req(void)
{
	return SHD_REG_UP_REQ_GLOBAL | SHD_REG_UP_REQ_CMP |
	       SHD_REG_UP_REQ_WIN(GS101_BOOT_WIN);
}

/*
 * Formatcode für RDMA_IN_CTRL_0. Offen laut Spec 4.2: Der Bootloader nutzt 0
 * mit korrekten Farben für a8r8g8b8 (= DRM ARGB8888), die Android-Tabelle
 * nennt 3 bzw. 7. Vorgabe ist die Bootloader-Belegung; die Gegenprobe mit
 * Testbild passiert in Aufgabe 5 (debugfs dpp_format_override).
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
 * Der DPP hat im genutzten Pfad kein Stride-Register: Die Pufferbreite samt
 * Polsterung (pitch / 4) steht in RDMA_SRC_SIZE, der sichtbare Bereich in
 * RDMA_IMG_SIZE. Verlangt wird ein Vollbild ab (0,0) ohne Skalierung.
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
 * RDMA_BASEADDR_Y8 hat 32 Bit: Der ganze Puffer muss unter 4 GiB liegen,
 * sonst liest der DPP an einer abgeschnittenen Adresse. Geprüft wird im
 * atomic_check, damit ein solcher Commit gar nicht erst ein Bild auslöst
 * (sonst zeigte der DPP weiter den alten, danach freigegebenen Puffer).
 */
int gs101_dpp_check_addr(u64 addr, u64 size)
{
	if (!addr || !size || addr + size > 0x100000000ULL)
		return -EINVAL;
	return 0;
}

/*
 * 5e.3 Schritt 3 (Fehler-Handler der SysMMU): Liegt @addr in dem Bild, das
 * der DMA gerade liest? @base = RDMA_BASEADDR_Y8, @src_size = RDMA_SRC_SIZE
 * (Höhe in Bit 31:16, Breite in Bit 15:0, 4 Byte je Pixel). Ein Fehler
 * innerhalb heißt „Abbildung fehlt oder schon gelöst“, außerhalb „der DMA
 * liest über das Bild hinaus“ (Vorabruf) oder die Adresse stimmt nicht.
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

/* Bis zu 4 Nutzdaten-Bytes ab @off, little endian, wie sie DSIM_PAYLOAD erwartet */
u32 gs101_dsi_payload_word(const u8 *buf, size_t len, size_t off)
{
	u32 v = 0;
	size_t i;

	for (i = 0; i < 4 && off + i < len; i++)
		v |= (u32)buf[off + i] << (8 * i);
	return v;
}

/*
 * Wertet das erste Wort aus DSIM_RXFIFO aus (wie Android dsim_read_data()).
 * Kurze Antworten landen direkt in @buf (Rückgabe: Anzahl Bytes). Bei langen
 * liefert @long_len die Nutzdatenlänge, begrenzt auf @rx_len; der Aufrufer
 * holt sie wortweise mit gs101_dsi_rx_unpack() (Rückgabe 0).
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

/* @us wird dabei sortiert (Kopie übergeben); @n = 0 liefert lauter Nullen */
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

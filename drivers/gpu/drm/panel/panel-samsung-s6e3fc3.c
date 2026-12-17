// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6E3FC3 (AMOLED, MIPI DSI Command-Mode mit DSC) im Pixel 6.
 * Befehlsfolgen nach Android kernel/google-modules/display
 * (panel/panel-samsung-s6e3fc3.c, panel/panel-samsung-drv.c), ohne
 * Prototyp-/EVT-Befehle und ohne LHBM (Spec 4.3).
 *
 * Übernahme: Der Bootloader hat das Panel eingeschaltet. Der Treiber hält
 * VCI/VDDI ab dem Probe und überspringt beim ersten Einschalten die
 * Einschaltfolge (Spec 4.4).
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/backlight.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/panel-samsung-s6e3fc3.h>
#include <drm/drm_connector.h>
#include <video/mipi_display.h>

#define S6E3FC3_BL_MAX		2047	/* Normalbereich bis 500 Nits; darüber nur "sonne" */
#define S6E3FC3_BL_MIN		4
#define S6E3FC3_BL_DEFAULT	1023

/* MIPI_DCS_WRITE_CONTROL_DISPLAY (0x53), Namen wie Android */
#define S6E3FC3_WRCTRLD_DIMMING	0x08
#define S6E3FC3_WRCTRLD_BCTRL	0x20
#define S6E3FC3_WRCTRLD_HBM	0xc0
#define S6E3FC3_WRCTRLD_LHBM	0x10

/* heller Fleck unter dem Finger (LHBM): Androids LOCAL_HBM_MAX_TIMEOUT_MS */
#define S6E3FC3_LHBM_MS		3000

/*
 * Sonnenmodus (HBM, 550-800 Nits, Stufe 2048-4095) wie Android: nur bei 90 Hz und
 * höchstens 5 Minuten in jeder halben Stunde, eingeschaltet nur mit mindestens einer
 * Minute Rest (displayconfig highBrightnessMode, HighBrightnessModeController).
 * Die Grenze steht hier und nicht im Userspace, weil sie das Panel schützt.
 */
#define S6E3FC3_HBM_MIN		2048
#define S6E3FC3_HBM_MAX		4095
#define S6E3FC3_HBM_FENSTER_MS	(1800 * 1000)
#define S6E3FC3_HBM_ZEIT_MS	(300 * 1000)
#define S6E3FC3_HBM_REST_MS	(60 * 1000)
#define S6E3FC3_HBM_DIMMEN_MS	5000	/* kHbmDimmingTimeUs */
#define S6E3FC3_HBM_ZEITEN	16

struct s6e3fc3 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *vci;
	struct regulator *vddi;
	struct gpio_desc *reset;
	struct backlight_device *bl;
	struct mutex lock;	/* powered, on, adopted und DSI-Folgen */
	bool powered;		/* Referenzen auf VCI/VDDI gehalten */
	bool on;		/* Panel zeigt Bild: Befehle wie Helligkeit erlaubt */
	bool adopted;		/* vom Bootloader eingeschaltet übernommen */
	int bl_sent;		/* zuletzt gesendete Helligkeit, -1 = unbekannt */
	unsigned int hz;	/* eingestellte Bildrate (60/90), gilt auch für die nächste Init */
	unsigned int hz_sent;	/* was das Panel zuletzt bekam (Register 0x60); 0 = unbekannt/aus */
	unsigned int hz_cmds;	/* Bildraten-Befehle im Betrieb (ohne Init) */
	unsigned int hz_errors;
	unsigned int idle_lowers;	/* davon Leerlauf-Absenkungen auf 60 Hz */
	u8 id[3];		/* zuletzt gelesene Panel-ID */
	u8 power_mode;		/* zuletzt gelesener Power-Mode */
	const char *state_when;	/* wann gelesen („Übernahme“, „an“, „aus“) */

	int sonne;		/* gewünschte HBM-Stufe, 0 = aus */
	bool hbm;		/* das Panel steht im HBM */
	bool dimmen;		/* DIMMING-Bit nach einem Wechsel noch gesetzt */
	s64 dimmen_bis;
	struct {
		s64 von, bis;	/* ms seit dem Start, Schlaf zählt mit */
	} hbm_zeit[S6E3FC3_HBM_ZEITEN];	/* HBM-Zeiten; die letzte läuft, solange hbm */
	unsigned int hbm_n;
	unsigned int hbm_zahl;
	struct delayed_work hbm_work;

	bool lhbm;		/* heller Fleck an */
	bool lhbm_gamma_da;
	u8 lhbm_gamma[5];	/* Gamma des Flecks, aus Register 0xd8 des Panels */
	unsigned int lhbm_zahl;
	struct delayed_work lhbm_work;
};

/*
 * Androids s6e3fc3_modes: 60 und 90 Hz mit gleichen Timings, nur der
 * Pixeltakt unterscheidet sich; Namen wie dort. Bevorzugt ist wie bei
 * Android der erste (exynos_panel_get_modes), also 60 Hz. Der Wechsel
 * zwischen beiden ist nahtlos (s6e3fc3_is_mode_seamless =
 * drm_mode_equal_no_clocks): ein Panel-Befehl, s6e3fc3_set_refresh().
 */
#define S6E3FC3_MODE(hz, khz, extra)				\
	{							\
		.name = "1080x2400x" #hz,			\
		.clock = (khz),					\
		.hdisplay = 1080,				\
		.hsync_start = 1080 + 32,			\
		.hsync_end = 1080 + 32 + 12,			\
		.htotal = 1080 + 32 + 12 + 26,			\
		.vdisplay = 2400,				\
		.vsync_start = 2400 + 12,			\
		.vsync_end = 2400 + 12 + 4,			\
		.vtotal = 2400 + 12 + 4 + 26,			\
		.width_mm = 67,					\
		.height_mm = 148,				\
		.type = DRM_MODE_TYPE_DRIVER | (extra),		\
	}

static const struct drm_display_mode s6e3fc3_modes[] = {
	S6E3FC3_MODE(60, 168498, DRM_MODE_TYPE_PREFERRED),
	S6E3FC3_MODE(90, 252747, 0),
};

/*
 * PPS_SETTING aus dem Android-Treiber, unverändert (Rest 0). Muss zu den
 * DSC-Registern passen, die der Bootloader im DECON gesetzt hat (Dump:
 * DECON_SUB 0x20–0x74).
 */
static const union {
	u8 raw[128];
	struct drm_dsc_picture_parameter_set pps;
} s6e3fc3_pps = { .raw = {
	0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60,
	0x04, 0x38, 0x00, 0x30, 0x02, 0x1C, 0x02, 0x1C,
	0x02, 0x00, 0x02, 0x0E, 0x00, 0x20, 0x04, 0xA6,
	0x00, 0x07, 0x00, 0x0C, 0x02, 0x0B, 0x02, 0x1F,
	0x18, 0x00, 0x10, 0xF0, 0x03, 0x0C, 0x20, 0x00,
	0x06, 0x0B, 0x0B, 0x33, 0x0E, 0x1C, 0x2A, 0x38,
	0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7B,
	0x7D, 0x7E, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
	0x09, 0xBE, 0x19, 0xFC, 0x19, 0xFA, 0x19, 0xF8,
	0x1A, 0x38, 0x1A, 0x78, 0x1A, 0xB6, 0x2A, 0xF6,
	0x2B, 0x34, 0x2B, 0x74, 0x3B, 0x74, 0x6B, 0xF4,
} };
static_assert(sizeof(struct drm_dsc_picture_parameter_set) == 128);

static inline struct s6e3fc3 *to_s6e3fc3(struct drm_panel *panel)
{
	return container_of(panel, struct s6e3fc3, panel);
}

/* gespeicherter Nutzerwert (auch wenn das Backlight gerade „aus“ ist) */
static u16 s6e3fc3_user_level(struct s6e3fc3 *ctx)
{
	return clamp(ctx->bl->props.brightness, S6E3FC3_BL_MIN, S6E3FC3_BL_MAX);
}

/* wie exynos_panel_reset(): high 5 ms, low 5 ms, high 10 ms (reset-gpios aktiv low) */
static void s6e3fc3_reset(struct s6e3fc3 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);
}

static s64 s6e3fc3_jetzt(void)
{
	return ktime_to_ms(ktime_get_boottime());
}

/* wie calculateRemainingTime(): noch erlaubte HBM-Zeit in der letzten halben Stunde */
static s64 s6e3fc3_hbm_rest(struct s6e3fc3 *ctx, s64 jetzt)
{
	const s64 ab = jetzt - S6E3FC3_HBM_FENSTER_MS;
	s64 summe = 0;
	unsigned int i;

	for (i = 0; i < ctx->hbm_n; i++) {
		const bool laeuft = ctx->hbm && i == ctx->hbm_n - 1;
		const s64 bis = laeuft ? jetzt : ctx->hbm_zeit[i].bis;

		if (bis > ab)
			summe += bis - max(ctx->hbm_zeit[i].von, ab);
	}
	return max(S6E3FC3_HBM_ZEIT_MS - summe, 0);
}

/* HBM-Zeit beginnen oder beenden */
static void s6e3fc3_hbm_buchen(struct s6e3fc3 *ctx, bool an)
{
	const s64 jetzt = s6e3fc3_jetzt();

	if (an == ctx->hbm)
		return;
	if (!an) {
		ctx->hbm_zeit[ctx->hbm_n - 1].bis = jetzt;
		ctx->hbm = false;
		return;
	}
	if (ctx->hbm_n && ctx->hbm_zeit[0].bis < jetzt - S6E3FC3_HBM_FENSTER_MS) {
		ctx->hbm_n--;
		memmove(&ctx->hbm_zeit[0], &ctx->hbm_zeit[1],
			ctx->hbm_n * sizeof(ctx->hbm_zeit[0]));
	}
	if (ctx->hbm_n == S6E3FC3_HBM_ZEITEN) {
		/* kein Platz: die zwei ältesten zusammenfassen, die Pause zählt dann mit */
		ctx->hbm_zeit[0].bis = ctx->hbm_zeit[1].bis;
		ctx->hbm_n--;
		memmove(&ctx->hbm_zeit[1], &ctx->hbm_zeit[2],
			(ctx->hbm_n - 1) * sizeof(ctx->hbm_zeit[0]));
	}
	ctx->hbm_zeit[ctx->hbm_n].von = jetzt;
	ctx->hbm_n++;
	ctx->hbm_zahl++;
	ctx->hbm = true;
}

/* Register 0x53 wie Androids s6e3fc3_update_wrctrld() */
static int s6e3fc3_send_ctrl(struct s6e3fc3 *ctx, bool hbm, bool dimmen)
{
	const u8 cmd[] = {
		MIPI_DCS_WRITE_CONTROL_DISPLAY,
		S6E3FC3_WRCTRLD_BCTRL | (hbm ? S6E3FC3_WRCTRLD_HBM : 0) |
		(dimmen ? S6E3FC3_WRCTRLD_DIMMING : 0) |
		(ctx->lhbm ? S6E3FC3_WRCTRLD_LHBM : 0)
	};
	ssize_t ret = mipi_dsi_dcs_write_buffer(ctx->dsi, cmd, sizeof(cmd));

	return ret < 0 ? ret : 0;
}

/*
 * Helligkeit ans Panel, nur Geändertes. HBM gilt nur, solange die normale
 * Helligkeit ganz oben steht: Regelt der Nutzer oder der Compositor herunter,
 * endet es von selbst. Beim Wechsel blendet das Panel über (DIMMING-Bit, 5 s).
 */
static int s6e3fc3_send_level(struct s6e3fc3 *ctx, int level)
{
	const bool hbm = ctx->sonne && level >= S6E3FC3_BL_MAX && ctx->hz == 90 &&
			 (ctx->hbm ||
			  s6e3fc3_hbm_rest(ctx, s6e3fc3_jetzt()) >= S6E3FC3_HBM_REST_MS);
	int ret;

	if (hbm)
		level = ctx->sonne;
	if (hbm != ctx->hbm) {
		ret = s6e3fc3_send_ctrl(ctx, hbm, true);
		if (ret)
			return ret;
		s6e3fc3_hbm_buchen(ctx, hbm);
		ctx->dimmen = true;
		ctx->dimmen_bis = s6e3fc3_jetzt() + S6E3FC3_HBM_DIMMEN_MS;
		mod_delayed_work(system_freezable_wq, &ctx->hbm_work,
				 msecs_to_jiffies(S6E3FC3_HBM_DIMMEN_MS));
	}
	/*
	 * Gleichen Wert nicht erneut senden: drm_panel_enable() ruft direkt
	 * nach dem Einschalten backlight_enable() – da ist TE schon an, aber
	 * noch kein Bild übertragen, und der DSIM sperrt Befehle.
	 */
	if (level == ctx->bl_sent)
		return 0;
	ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, level);
	ctx->bl_sent = ret ? -1 : level;
	return ret;
}

/* Überblenden beenden, Zeitgrenze durchsetzen */
static void s6e3fc3_hbm_work(struct work_struct *work)
{
	struct s6e3fc3 *ctx = container_of(work, struct s6e3fc3, hbm_work.work);
	s64 jetzt, rest, warte = S64_MAX;

	guard(mutex)(&ctx->lock);
	if (!ctx->on)
		return;
	jetzt = s6e3fc3_jetzt();

	if (ctx->hbm) {
		rest = s6e3fc3_hbm_rest(ctx, jetzt);
		if (!rest || ctx->hz != 90) {
			dev_info(&ctx->dsi->dev, "Sonnenmodus aus: %s\n",
				 rest ? "Bildrate nicht 90 Hz" : "Zeit aufgebraucht");
			ctx->sonne = 0;
			if (s6e3fc3_send_level(ctx, s6e3fc3_user_level(ctx)))
				dev_err(&ctx->dsi->dev, "Sonnenmodus: Ausschalten gescheitert\n");
			return;	/* send_level hat die Arbeit für das Überblenden gestellt */
		}
		warte = rest;
	}
	if (ctx->dimmen) {
		if (jetzt >= ctx->dimmen_bis) {
			s6e3fc3_send_ctrl(ctx, ctx->hbm, false);
			ctx->dimmen = false;
		} else {
			warte = min(warte, ctx->dimmen_bis - jetzt);
		}
	}
	if (warte != S64_MAX)
		mod_delayed_work(system_freezable_wq, &ctx->hbm_work, msecs_to_jiffies(warte) + 1);
}

/* lesen: Stufe und Restzeit in s; schreiben: 0 oder 2048-4095 */
static ssize_t sonne_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct s6e3fc3 *ctx = dev_get_drvdata(dev);

	guard(mutex)(&ctx->lock);
	return sysfs_emit(buf, "%d %lld\n", ctx->hbm ? ctx->sonne : 0,
			  div_s64(s6e3fc3_hbm_rest(ctx, s6e3fc3_jetzt()), 1000));
}

static ssize_t sonne_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct s6e3fc3 *ctx = dev_get_drvdata(dev);
	unsigned int stufe;
	int ret;

	ret = kstrtouint(buf, 0, &stufe);
	if (ret)
		return ret;
	if (stufe && (stufe < S6E3FC3_HBM_MIN || stufe > S6E3FC3_HBM_MAX))
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	if (!stufe) {
		ctx->sonne = 0;
		if (!ctx->on)
			return count;
	} else {
		if (!ctx->on || ctx->adopted)
			return -EAGAIN;
		if (!ctx->hbm && s6e3fc3_hbm_rest(ctx, s6e3fc3_jetzt()) < S6E3FC3_HBM_REST_MS)
			return -EBUSY;
		ctx->sonne = stufe;
	}
	ret = s6e3fc3_send_level(ctx, s6e3fc3_user_level(ctx));
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(sonne);

static void s6e3fc3_send_refresh(struct mipi_dsi_multi_context *dsi, unsigned int hz);

/*
 * Heller Fleck unter dem Finger (LHBM) für den Fingerabdrucksensor, wie
 * Androids panel_update_local_hbm: Lage und Größe kennt das Panel selbst, nur
 * bei 90 Hz, spätestens nach 3 s wieder aus. Die Leerlauf-Absenkung auf 60 Hz
 * wird vorher aufgehoben und ruht, solange der Fleck an ist.
 */
static int s6e3fc3_lhbm_setzen(struct s6e3fc3 *ctx, bool an)
{
	int ret;

	lockdep_assert_held(&ctx->lock);
	if (an == ctx->lhbm) {
		if (an)
			mod_delayed_work(system_freezable_wq, &ctx->lhbm_work,
					 msecs_to_jiffies(S6E3FC3_LHBM_MS));
		return 0;
	}
	if (an) {
		if (!ctx->on || ctx->adopted || !ctx->lhbm_gamma_da || ctx->hz != 90)
			return -EAGAIN;
		if (ctx->hz_sent != 90) {
			struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };

			s6e3fc3_send_refresh(&dsi, 90);
			ctx->hz_cmds++;
			ctx->hz_sent = dsi.accum_err ? 0 : 90;
			if (dsi.accum_err)
				return dsi.accum_err;
		}
	}
	ctx->lhbm = an;
	ret = s6e3fc3_send_ctrl(ctx, ctx->hbm, ctx->dimmen);
	if (ret)
		ctx->lhbm = !an;
	else if (an)
		ctx->lhbm_zahl++;
	/* scheitert das Ausschalten, versucht es die Frist erneut */
	if (ctx->lhbm)
		mod_delayed_work(system_freezable_wq, &ctx->lhbm_work,
				 msecs_to_jiffies(S6E3FC3_LHBM_MS));
	else
		cancel_delayed_work(&ctx->lhbm_work);
	return ret;
}

static void s6e3fc3_lhbm_work(struct work_struct *work)
{
	struct s6e3fc3 *ctx = container_of(work, struct s6e3fc3, lhbm_work.work);

	guard(mutex)(&ctx->lock);
	if (!ctx->lhbm)
		return;
	dev_info(&ctx->dsi->dev, "heller Fleck aus: 3 s vorbei\n");
	if (ctx->on)
		s6e3fc3_lhbm_setzen(ctx, false);
}

static ssize_t lhbm_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct s6e3fc3 *ctx = dev_get_drvdata(dev);

	guard(mutex)(&ctx->lock);
	return sysfs_emit(buf, "%d\n", ctx->lhbm);
}

static ssize_t lhbm_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct s6e3fc3 *ctx = dev_get_drvdata(dev);
	bool an;
	int ret;

	ret = kstrtobool(buf, &an);
	if (ret)
		return ret;
	guard(mutex)(&ctx->lock);
	ret = s6e3fc3_lhbm_setzen(ctx, an);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(lhbm);

/*
 * Gamma des Flecks einmal aus 0xd8 lesen und nach jedem Einschalten nach 0x65
 * schreiben (Androids s6e3fc3_lhbm_gamma_read/_write, Byte für Byte).
 */
static void s6e3fc3_lhbm_gamma_lesen(struct s6e3fc3 *ctx)
{
	struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };
	ssize_t n = -EIO;

	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb0, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf2, 0xcc);		/* 10 Bit */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb0, 0x00, 0x22, 0xd8);
	if (!dsi.accum_err)
		n = mipi_dsi_dcs_read(ctx->dsi, 0xd8, ctx->lhbm_gamma, sizeof(ctx->lhbm_gamma));
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb0, 0x00, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf2, 0xc4);		/* 8 Bit */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf0, 0xa5, 0xa5);
	ctx->lhbm_gamma_da = !dsi.accum_err && n == sizeof(ctx->lhbm_gamma);
	if (!ctx->lhbm_gamma_da)
		dev_warn(&ctx->dsi->dev, "Gamma des hellen Flecks nicht lesbar (%zd)\n", n);
}

static void s6e3fc3_lhbm_gamma_schreiben(struct s6e3fc3 *ctx, struct mipi_dsi_multi_context *dsi)
{
	const u8 *g = ctx->lhbm_gamma;

	if (!ctx->lhbm_gamma_da)
		return;
	mipi_dsi_dcs_write_seq_multi(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi, 0xb0, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(dsi, 0xf2, 0xcc);
	mipi_dsi_dcs_write_seq_multi(dsi, 0xb0, 0x03, 0xcd, 0x65);
	mipi_dsi_dcs_write_var_seq_multi(dsi, 0x65, g[0], g[1], g[2], g[3], g[4]);
	mipi_dsi_dcs_write_seq_multi(dsi, 0xb0, 0x00, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(dsi, 0xf2, 0xc4);
	mipi_dsi_dcs_write_seq_multi(dsi, 0xf0, 0xa5, 0xa5);
}

static struct attribute *s6e3fc3_attrs[] = {
	&dev_attr_sonne.attr,
	&dev_attr_lhbm.attr,
	NULL
};
ATTRIBUTE_GROUPS(s6e3fc3);

/* Panel-ID und Power-Mode ins Log (Diagnose, Spec 4.3) */
static void s6e3fc3_log_state(struct s6e3fc3 *ctx, const char *when)
{
	u8 id[3] = { };
	u8 mode = 0;
	ssize_t r1;
	int r2;

	r1 = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_DISPLAY_ID, id, sizeof(id));
	r2 = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
	memcpy(ctx->id, id, sizeof(ctx->id));
	ctx->power_mode = mode;
	ctx->state_when = when;
	dev_info(&ctx->dsi->dev, "%s: ID %02x %02x %02x (%zd), Power-Mode 0x%02x (%d)\n",
		 when, id[0], id[1], id[2], r1, mode, r2);
}

/*
 * Bildrate wie Androids s6e3fc3_change_frequency(), Byte für Byte:
 * Testschlüssel an, 60 08 (90 Hz) bzw. 60 00 (60 Hz), LTPS-Update,
 * Testschlüssel aus. Kein Gamma-Nachladen, das Panel wählt seine Sätze
 * selbst über Register 0x60. TE2 (s6e3fc3_update_te2) entfällt: kein
 * Abnehmer im Port.
 */
static void s6e3fc3_send_refresh(struct mipi_dsi_multi_context *dsi, unsigned int hz)
{
	mipi_dsi_dcs_write_seq_multi(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_var_seq_multi(dsi, 0x60, hz == 90 ? 0x08 : 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(dsi, 0xf0, 0xa5, 0xa5);
}

/* Einschaltfolge nach s6e3fc3_init_cmds + s6e3fc3_enable (Android) */
static int s6e3fc3_init(struct s6e3fc3 *ctx)
{
	struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };
	u16 level = s6e3fc3_user_level(ctx);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi);
	mipi_dsi_msleep(&dsi, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi, MIPI_DCS_SET_COLUMN_ADDRESS,
				     0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi, MIPI_DCS_SET_PAGE_ADDRESS,
				     0x00, 0x00, 0x09, 0x5f);
	/* FQ CON (Testschlüssel F0) */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb0, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf0, 0xa5, 0xa5);
	/*
	 * Bildrate wie Androids s6e3fc3_enable(): die des laufenden Modus –
	 * im Port die eingestellte (60 Hz, solange niemand umschaltet). So
	 * hält das Panel seine Bildrate über Display aus/an, Schlaf und Rettung.
	 */
	s6e3fc3_send_refresh(&dsi, ctx->hz);
	s6e3fc3_lhbm_gamma_schreiben(ctx, &dsi);
	/* DSC */
	mipi_dsi_compression_mode_multi(&dsi, true);
	mipi_dsi_picture_parameter_set_multi(&dsi, &s6e3fc3_pps.pps);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xc2, 0x14);	/* PPS_MIC_OFF */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0x9d, 0x01);	/* PPS_DSC_EN */
	/* Helligkeit (BCTRL), dann Bild an */
	mipi_dsi_dcs_write_seq_multi(&dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     S6E3FC3_WRCTRLD_BCTRL);
	mipi_dsi_dcs_write_var_seq_multi(&dsi, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					 level >> 8, level & 0xff);
	mipi_dsi_dcs_set_display_on_multi(&dsi);
	if (dsi.accum_err)
		return dsi.accum_err;
	ctx->bl_sent = level;
	ctx->hz_sent = ctx->hz;
	s6e3fc3_log_state(ctx, "an");
	if (!ctx->lhbm_gamma_da) {
		s6e3fc3_lhbm_gamma_lesen(ctx);
		s6e3fc3_lhbm_gamma_schreiben(ctx, &dsi);
	}

	/*
	 * TE zuletzt: Sobald TE läuft, sperrt der DSIM Befehle bis zur ersten
	 * Bildübertragung (gemessen 2026-10-13 mit te-watch.py, LINK_STATUS1
	 * Bit 25). Das erste Bild kommt erst nach dem Panel-Einschalten (DRM
	 * schreibt danach die Ebene) – jeder weitere Befehl hier hinge.
	 */
	mipi_dsi_dcs_set_tear_on_multi(&dsi, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	return dsi.accum_err;
}

static int s6e3fc3_prepare(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	int ret;

	guard(mutex)(&ctx->lock);
	if (ctx->powered)
		return 0;
	ret = regulator_enable(ctx->vddi);
	if (ret)
		return ret;
	ret = regulator_enable(ctx->vci);
	if (ret) {
		regulator_disable(ctx->vddi);
		return ret;
	}
	ctx->powered = true;
	/*
	 * Nur Versorgung. Den Reset macht enable, wenn der DSIM die Lanes auf
	 * LP-11 hält (Android s6e3fc3_enable → exynos_panel_reset). Ab 5b ist
	 * der DSIM hier noch gestoppt.
	 */
	usleep_range(10000, 11000);
	return 0;
}

static int s6e3fc3_enable(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	int ret;

	mutex_lock(&ctx->lock);
	if (!ctx->powered) {
		mutex_unlock(&ctx->lock);
		dev_err(&ctx->dsi->dev, "Einschalten ohne Versorgung (prepare fehlte)\n");
		return -EINVAL;
	}
	if (ctx->adopted) {
		struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };
		u16 level = s6e3fc3_user_level(ctx);

		/* Panel läuft schon (Bootloader): nur die Helligkeitssteuerung übernehmen */
		mipi_dsi_dcs_write_seq_multi(&dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
		mipi_dsi_dcs_write_var_seq_multi(&dsi, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
						 level >> 8, level & 0xff);
		ret = dsi.accum_err;
		if (!ret)
			ctx->bl_sent = level;
		ctx->adopted = false;
		/* Bilder liefen bis eben (Bootloader): Lesen ist hier sicher */
		s6e3fc3_log_state(ctx, "an");
		if (!ctx->lhbm_gamma_da)
			s6e3fc3_lhbm_gamma_lesen(ctx);
		s6e3fc3_lhbm_gamma_schreiben(ctx, &dsi);
	} else {
		s6e3fc3_reset(ctx);
		ret = s6e3fc3_init(ctx);
	}
	ctx->on = !ret;
	mutex_unlock(&ctx->lock);

	if (ret)
		dev_err(&ctx->dsi->dev, "Einschalten fehlgeschlagen: %d\n", ret);
	return ret;
}

static int s6e3fc3_disable(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };

	mutex_lock(&ctx->lock);
	if (!ctx->on) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	ctx->on = false;
	/* der Sonnenmodus endet mit dem Display; die Init beginnt normal (0x53 = 0x20) */
	s6e3fc3_hbm_buchen(ctx, false);
	ctx->sonne = 0;
	ctx->dimmen = false;
	ctx->lhbm = false;
	/* nach dem Aus folgt immer Reset + Init; die Init sendet die Bildrate neu */
	ctx->hz_sent = 0;
	mipi_dsi_dcs_set_display_off_multi(&dsi);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi);
	mutex_unlock(&ctx->lock);

	/* Sleep-In braucht 120 ms, bevor die Versorgung fallen darf – auch nach Fehlern */
	msleep(120);
	if (dsi.accum_err)
		dev_err(&ctx->dsi->dev,
			"Ausschalten per DSI fehlgeschlagen: %d (Versorgung wird trotzdem abgeschaltet)\n",
			dsi.accum_err);
	scoped_guard(mutex, &ctx->lock)
		s6e3fc3_log_state(ctx, "aus");
	return 0;
}

static int s6e3fc3_unprepare(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);

	guard(mutex)(&ctx->lock);
	if (!ctx->powered)
		return 0;
	gpiod_set_value_cansleep(ctx->reset, 1);
	regulator_disable(ctx->vci);
	regulator_disable(ctx->vddi);
	ctx->powered = false;
	ctx->adopted = false;
	return 0;
}

static int s6e3fc3_status_show(struct seq_file *s, void *data)
{
	struct s6e3fc3 *ctx = s->private;

	guard(mutex)(&ctx->lock);
	seq_printf(s, "Zustand     %s\n", ctx->adopted ? "übernommen" :
		   ctx->on ? "an" : ctx->powered ? "versorgt" : "aus");
	seq_printf(s, "ID          %02x %02x %02x\n", ctx->id[0], ctx->id[1], ctx->id[2]);
	seq_printf(s, "Power-Mode  0x%02x (%s)\n", ctx->power_mode,
		   ctx->state_when ?: "-");
	seq_printf(s, "Helligkeit  %d gesendet, %d eingestellt\n", ctx->bl_sent,
		   ctx->bl->props.brightness);
	seq_printf(s, "Bildrate    %u Hz gesendet, %u Hz eingestellt (Befehle %u, davon Leerlauf-Absenkungen %u, Fehler %u)\n",
		   ctx->hz_sent, ctx->hz, ctx->hz_cmds, ctx->idle_lowers, ctx->hz_errors);
	seq_printf(s, "Sonnenmodus %s, Stufe %d, %u-mal, Rest %lld s%s\n", ctx->hbm ? "an" : "aus",
		   ctx->sonne, ctx->hbm_zahl,
		   div_s64(s6e3fc3_hbm_rest(ctx, s6e3fc3_jetzt()), 1000),
		   ctx->dimmen ? ", blendet über" : "");
	seq_printf(s, "Heller Fleck %s, %u-mal, Gamma %s %5ph\n", ctx->lhbm ? "an" : "aus",
		   ctx->lhbm_zahl, ctx->lhbm_gamma_da ? "gelesen" : "fehlt", ctx->lhbm_gamma);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(s6e3fc3_status);

/* liegt unter /sys/kernel/debug/dri/<n>/DSI-1/panel/ (Panel-Bridge) */
static void s6e3fc3_debugfs_init(struct drm_panel *panel, struct dentry *root)
{
	debugfs_create_file("status", 0444, root, to_s6e3fc3(panel),
			    &s6e3fc3_status_fops);
}

/*
 * Beide Modi melden. Den 90-Hz-Modus nimmt gs101-drm mit
 * gs101_drm.nur_60hz=1 wieder heraus (mode_valid des CRTC).
 */
static int s6e3fc3_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(s6e3fc3_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &s6e3fc3_modes[i]);
		if (!mode)
			break;
		drm_mode_probed_add(connector, mode);
	}
	connector->display_info.width_mm = s6e3fc3_modes[0].width_mm;
	connector->display_info.height_mm = s6e3fc3_modes[0].height_mm;
	return i;
}

static const struct drm_panel_funcs s6e3fc3_panel_funcs = {
	.prepare = s6e3fc3_prepare,
	.enable = s6e3fc3_enable,
	.disable = s6e3fc3_disable,
	.unprepare = s6e3fc3_unprepare,
	.get_modes = s6e3fc3_get_modes,
	.debugfs_init = s6e3fc3_debugfs_init,
};

/*
 * Bildrate setzen, für gs101-drm (Android: exynos_panel_bridge_mode_set →
 * s6e3fc3_mode_set → s6e3fc3_change_frequency). Wie dort: Ist das Panel
 * nicht an, wird die Bildrate nur gemerkt und beim Einschalten gesendet
 * (s6e3fc3_init). Der Aufrufer sorgt dafür, dass der DSIM Befehle annimmt
 * (nicht zwischen TE-an und erstem Bild, siehe s6e3fc3_init) und stellt
 * danach die DSIM-Register um (Androids Reihenfolge: erst Panel, dann DSIM).
 * Scheitert das Senden, ist die Bildrate des Panels unbekannt (hz_sent 0);
 * die eingestellte gilt weiter für die nächste Init.
 *
 * Rückgabe: 1 = gesendet, 0 = nur gemerkt, < 0 = Fehler beim Senden.
 */
int s6e3fc3_set_refresh(struct drm_panel *panel, unsigned int hz)
{
	struct mipi_dsi_multi_context dsi = { };
	struct s6e3fc3 *ctx;

	if (!panel || panel->funcs != &s6e3fc3_panel_funcs)
		return -ENODEV;
	if (hz != 60 && hz != 90)
		return -EINVAL;
	ctx = to_s6e3fc3(panel);
	dsi.dsi = ctx->dsi;

	guard(mutex)(&ctx->lock);
	ctx->hz = hz;
	if (!ctx->on)
		return 0;
	s6e3fc3_send_refresh(&dsi, hz);
	ctx->hz_cmds++;
	if (dsi.accum_err) {
		ctx->hz_errors++;
		ctx->hz_sent = 0;
		return dsi.accum_err;
	}
	ctx->hz_sent = hz;
	if (ctx->lhbm && hz != 90)
		s6e3fc3_lhbm_setzen(ctx, false);
	/* Android hält den Sonnenmodus auf 90 Hz: bei 60 Hz beenden */
	if (ctx->hbm && hz != 90)
		mod_delayed_work(system_freezable_wq, &ctx->hbm_work, 0);
	return 1;
}
EXPORT_SYMBOL_GPL(s6e3fc3_set_refresh);

/*
 * Bildrate nur merken, nie senden: vor dem Einschalten (Encoder-enable von
 * gs101-drm, Androids exynos_panel_bridge_mode_set bei nicht aktivem Panel).
 * Die folgende Init sendet sie. Läuft das Panel doch schon, bleibt hz_sent
 * stehen und der nächste Commit schaltet nahtlos um.
 */
int s6e3fc3_note_refresh(struct drm_panel *panel, unsigned int hz)
{
	struct s6e3fc3 *ctx;

	if (!panel || panel->funcs != &s6e3fc3_panel_funcs)
		return -ENODEV;
	if (hz != 60 && hz != 90)
		return -EINVAL;
	ctx = to_s6e3fc3(panel);
	guard(mutex)(&ctx->lock);
	ctx->hz = hz;
	return 0;
}
EXPORT_SYMBOL_GPL(s6e3fc3_note_refresh);

/*
 * Leerlauf-Absenkung (5e.1 Schritt 5): das Panel bei stehendem Bild von 90
 * auf 60 Hz, ohne die eingestellte Bildrate zu ändern – Form von Androids
 * panel_idle (exynos_panel: set_self_refresh senkt die Panel-Rate, der DRM-
 * Modus bleibt), Befehl wie s6e3fc3_change_frequency. Nur wenn das Panel an
 * ist und mit der eingestellten Bildrate 90 Hz läuft. In der unteren
 * Helligkeitszone (zuletzt gesendete Helligkeit ≤ @min_dbv) wird wie bei
 * Android nicht umgeschaltet (Flimmern beim Wechsel); *@dark meldet das.
 * Zurück geht es mit s6e3fc3_set_refresh(90) vor dem nächsten Bild; nach
 * Display aus/an sendet die Init ohnehin die eingestellte Bildrate.
 *
 * Rückgabe: 1 = abgesenkt, 0 = nichts zu tun, < 0 = Fehler beim Senden
 * (Bildrate des Panels dann unbekannt, hz_sent 0).
 */
int s6e3fc3_idle_lower(struct drm_panel *panel, int min_dbv, bool *dark)
{
	struct mipi_dsi_multi_context dsi = { };
	struct s6e3fc3 *ctx;

	*dark = false;
	if (!panel || panel->funcs != &s6e3fc3_panel_funcs)
		return -ENODEV;
	ctx = to_s6e3fc3(panel);
	dsi.dsi = ctx->dsi;

	guard(mutex)(&ctx->lock);
	if (!ctx->on || ctx->hz != 90 || ctx->hz_sent != 90 || ctx->hbm || ctx->lhbm)
		return 0;
	if (!s6e3fc3_idle_dbv_ok(ctx->bl_sent, min_dbv)) {
		*dark = true;
		return 0;
	}
	s6e3fc3_send_refresh(&dsi, 60);
	ctx->hz_cmds++;
	if (dsi.accum_err) {
		ctx->hz_errors++;
		ctx->hz_sent = 0;
		return dsi.accum_err;
	}
	ctx->hz_sent = 60;
	ctx->idle_lowers++;
	return 1;
}
EXPORT_SYMBOL_GPL(s6e3fc3_idle_lower);

/* eingestellte und zuletzt gesendete Bildrate (0 = unbekannt bzw. Panel aus) */
int s6e3fc3_get_refresh(struct drm_panel *panel, unsigned int *hz,
			unsigned int *hz_sent)
{
	struct s6e3fc3 *ctx;

	if (!panel || panel->funcs != &s6e3fc3_panel_funcs)
		return -ENODEV;
	ctx = to_s6e3fc3(panel);
	guard(mutex)(&ctx->lock);
	*hz = ctx->hz;
	*hz_sent = ctx->hz_sent;
	return 0;
}
EXPORT_SYMBOL_GPL(s6e3fc3_get_refresh);

static int s6e3fc3_bl_update_status(struct backlight_device *bl)
{
	struct s6e3fc3 *ctx = bl_get_data(bl);
	/* Werte < 4 als 4 (Spec 5a 4.3) – auch 0: das Panel kennt kein „aus“ per 0x51 */
	int level = max(backlight_get_brightness(bl), S6E3FC3_BL_MIN);

	guard(mutex)(&ctx->lock);
	if (!ctx->on)
		return 0;	/* gemerkt, wird beim Einschalten gesetzt */
	return s6e3fc3_send_level(ctx, level);
}

static const struct backlight_ops s6e3fc3_bl_ops = {
	.update_status = s6e3fc3_bl_update_status,
};

static int s6e3fc3_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = S6E3FC3_BL_MAX,
		.brightness = S6E3FC3_BL_DEFAULT,
	};
	struct device *dev = &dsi->dev;
	struct s6e3fc3 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct s6e3fc3, panel,
				   &s6e3fc3_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);
	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &ctx->hbm_work, s6e3fc3_hbm_work);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &ctx->lhbm_work, s6e3fc3_lhbm_work);
	if (ret)
		return ret;

	ctx->vci = devm_regulator_get(dev, "vci");
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci), "vci fehlt\n");
	ctx->vddi = devm_regulator_get(dev, "vddi");
	if (IS_ERR(ctx->vddi))
		return dev_err_probe(dev, PTR_ERR(ctx->vddi), "vddi fehlt\n");

	/* logisch 0 = nicht im Reset = Pin high, wie vom Bootloader gesetzt */
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "reset-gpios fehlt\n");

	/*
	 * Übernahme: Referenzen jetzt nehmen – bevor gs101-drm simpledrm
	 * verdrängt, das als letzter Nutzer sonst VCI abschalten würde. Erst
	 * nach dem Holen der Reset-GPIO: Ein Defer danach ließe VCI sonst kurz
	 * fallen.
	 */
	ret = regulator_enable(ctx->vddi);
	if (ret)
		return ret;
	ret = regulator_enable(ctx->vci);
	if (ret)
		goto err_vddi;
	ctx->powered = true;
	ctx->on = true;
	ctx->adopted = true;
	ctx->bl_sent = -1;
	/*
	 * Übernahme: Android nimmt den ersten Modus (60 Hz) als den laufenden
	 * (exynos_panel_get_modes), der Bootloader schreibt die 60-Hz-Werte in
	 * den DSIM.
	 */
	ctx->hz = 60;
	ctx->hz_sent = 60;

	ctx->bl = devm_backlight_device_register(dev, "s6e3fc3", dev, ctx,
						 &s6e3fc3_bl_ops, &props);
	if (IS_ERR(ctx->bl)) {
		ret = dev_err_probe(dev, PTR_ERR(ctx->bl), "Backlight\n");
		goto err_vci;
	}
	/*
	 * Bewusst NICHT ctx->panel.backlight setzen: drm_panel_enable() riefe
	 * sonst backlight_enable() im Commit-Ablauf, also vor dem ersten Bild.
	 * Hält gleichzeitig ein Helligkeitswechsel (sysfs, Phosh beim Aufwecken)
	 * ctx->lock und wartet auf die DSI-Sperre bis zum ersten Bild, blockieren
	 * sich beide bis zum Zeitlimit – das Panel zeigt so lange seinen leeren
	 * Bildspeicher (Streifen, 2026-10-13 r17). Die Helligkeit setzen
	 * s6e3fc3_init() bzw. der Übernahme-Zweig in s6e3fc3_enable() selbst.
	 */
	ctx->panel.prepare_prev_first = true;

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		dev_err_probe(dev, ret, "Anmelden am DSI-Host fehlgeschlagen\n");
		goto err_vci;
	}

	scoped_guard(mutex, &ctx->lock)
		s6e3fc3_log_state(ctx, "Übernahme");
	return 0;

err_vci:
	regulator_disable(ctx->vci);
err_vddi:
	regulator_disable(ctx->vddi);
	return ret;
}

static const struct of_device_id s6e3fc3_of_match[] = {
	{ .compatible = "samsung,s6e3fc3" },
	{ }
};
MODULE_DEVICE_TABLE(of, s6e3fc3_of_match);

static struct mipi_dsi_driver s6e3fc3_driver = {
	.probe = s6e3fc3_probe,
	.driver = {
		.name = "panel-samsung-s6e3fc3",
		.of_match_table = s6e3fc3_of_match,
		.dev_groups = s6e3fc3_groups,
		.suppress_bind_attrs = true,
	},
};

static int __init s6e3fc3_driver_init(void)
{
	return mipi_dsi_driver_register(&s6e3fc3_driver);
}
/* Kein module_exit: Entladen ließe das Panel ohne Treiber zurück (Spec 4.5). */
module_init(s6e3fc3_driver_init);

MODULE_DESCRIPTION("Samsung S6E3FC3 (Pixel 6)");
MODULE_LICENSE("GPL");

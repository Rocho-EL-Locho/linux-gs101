// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6E3FC3 (AMOLED, MIPI DSI command mode with DSC) in the Pixel 6.
 * Command sequences after Android kernel/google-modules/display
 * (panel/panel-samsung-s6e3fc3.c, panel/panel-samsung-drv.c), without
 * prototype/EVT commands and without LHBM (Spec 4.3).
 *
 * Handover: the bootloader has switched the panel on. The driver holds
 * VCI/VDDI from probe on and skips the power-on sequence on the first
 * enable (Spec 4.4).
 *
 * Local for the Pixel 6, not for upstream.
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

#define S6E3FC3_BL_MAX		2047	/* normal range up to 500 nits; above only "sonne" */
#define S6E3FC3_BL_MIN		4
#define S6E3FC3_BL_DEFAULT	1023

/* MIPI_DCS_WRITE_CONTROL_DISPLAY (0x53), Namen wie Android */
#define S6E3FC3_WRCTRLD_DIMMING	0x08
#define S6E3FC3_WRCTRLD_BCTRL	0x20
#define S6E3FC3_WRCTRLD_HBM	0xc0
#define S6E3FC3_WRCTRLD_LHBM	0x10

/* bright spot under the finger (LHBM): Android's LOCAL_HBM_MAX_TIMEOUT_MS */
#define S6E3FC3_LHBM_MS		3000

/*
 * Sunlight mode (HBM, 550-800 nits, level 2048-4095) as on Android: only at 90 Hz and
 * at most 5 minutes in every half hour, switched on only with at least one
 * minute remaining (displayconfig highBrightnessMode, HighBrightnessModeController).
 * The limit lives here and not in userspace because it protects the panel.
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
	bool adopted;		/* taken over switched on from the bootloader */
	int bl_sent;		/* zuletzt gesendete Helligkeit, -1 = unbekannt */
	unsigned int hz;	/* configured refresh rate (60/90), also applies to the next init */
	unsigned int hz_sent;	/* what the panel got last (register 0x60); 0 = unknown/off */
	unsigned int hz_cmds;	/* Bildraten-Befehle im Betrieb (ohne Init) */
	unsigned int hz_errors;
	unsigned int idle_lowers;	/* davon Leerlauf-Absenkungen auf 60 Hz */
	u8 id[3];		/* zuletzt gelesene Panel-ID */
	u8 power_mode;		/* zuletzt gelesener Power-Mode */
	const char *state_when;	/* when read ("Übernahme", "an", "aus") */

	int sonne;		/* requested HBM level, 0 = off */
	bool hbm;		/* das Panel steht im HBM */
	bool dimmen;		/* DIMMING bit still set after a change */
	s64 dimmen_bis;
	struct {
		s64 von, bis;	/* ms since boot, sleep included */
	} hbm_zeit[S6E3FC3_HBM_ZEITEN];	/* HBM periods; the last one runs while hbm */
	unsigned int hbm_n;
	unsigned int hbm_zahl;
	struct delayed_work hbm_work;

	bool lhbm;		/* heller Fleck an */
	bool lhbm_gamma_da;
	u8 lhbm_gamma[5];	/* gamma of the spot, from panel register 0xd8 */
	unsigned int lhbm_zahl;
	struct delayed_work lhbm_work;
};

/*
 * Android's s6e3fc3_modes: 60 and 90 Hz with identical timings, only the
 * pixel clock differs; names as there. Preferred is, as on Android, the
 * first one (exynos_panel_get_modes), i.e. 60 Hz. Switching between the two
 * is seamless (s6e3fc3_is_mode_seamless = drm_mode_equal_no_clocks): one
 * panel command, s6e3fc3_set_refresh().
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
 * PPS_SETTING from the Android driver, unchanged (rest 0). Must match the
 * DSC registers the bootloader set in the DECON (dump:
 * DECON_SUB 0x20-0x74).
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

/* stored user value (even while the backlight is "off") */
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

/* like calculateRemainingTime(): HBM time still allowed in the last half hour */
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
		/* no room: merge the two oldest, the gap in between then counts too */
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
 * Brightness to the panel, only what changed. HBM applies only while the normal
 * brightness is at the very top: if the user or the compositor turns it down,
 * it ends by itself. On a change the panel cross-fades (DIMMING bit, 5 s).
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
	 * Do not send the same value again: drm_panel_enable() calls
	 * backlight_enable() right after power-on - TE is already on then, but
	 * no frame has been transferred yet, and the DSIM blocks commands.
	 */
	if (level == ctx->bl_sent)
		return 0;
	ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, level);
	ctx->bl_sent = ret ? -1 : level;
	return ret;
}

/* end the cross-fade, enforce the time limit */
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
			return;	/* send_level has queued the work for the cross-fade */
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

/* read: level and remaining time in s; write: 0 or 2048-4095 */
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
 * Bright spot under the finger (LHBM) for the fingerprint sensor, like
 * Android's panel_update_local_hbm: the panel itself knows position and size,
 * only at 90 Hz, off again after 3 s at the latest. The idle drop to 60 Hz
 * is lifted beforehand and stays inactive while the spot is on.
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
	/* if switching off fails, the timeout retries it */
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
 * Read the gamma of the spot once from 0xd8 and write it to 0x65 after every
 * power-on (Android's s6e3fc3_lhbm_gamma_read/_write, byte for byte).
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
 * Refresh rate like Android's s6e3fc3_change_frequency(), byte for byte:
 * test key on, 60 08 (90 Hz) or 60 00 (60 Hz), LTPS update,
 * test key off. No gamma reload, the panel selects its sets itself via
 * register 0x60. TE2 (s6e3fc3_update_te2) is dropped: no consumer in
 * the port.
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
	/* FQ CON (test key F0) */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb0, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf0, 0xa5, 0xa5);
	/*
	 * Refresh rate like Android's s6e3fc3_enable(): that of the current mode -
	 * in the port the configured one (60 Hz unless someone switches). This way
	 * the panel keeps its refresh rate across display off/on, sleep and recovery.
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
	 * TE last: as soon as TE runs, the DSIM blocks commands until the first
	 * frame transfer (measured 2026-10-13 with te-watch.py, LINK_STATUS1
	 * bit 25). The first frame only comes after panel power-on (DRM writes
	 * the plane afterwards) - any further command here would hang.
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
	 * Supplies only. The reset is done by enable while the DSIM holds the lanes
	 * at LP-11 (Android s6e3fc3_enable -> exynos_panel_reset). From 5b on the
	 * DSIM is still stopped here.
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

		/* panel already running (bootloader): only take over brightness control */
		mipi_dsi_dcs_write_seq_multi(&dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
		mipi_dsi_dcs_write_var_seq_multi(&dsi, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
						 level >> 8, level & 0xff);
		ret = dsi.accum_err;
		if (!ret)
			ctx->bl_sent = level;
		ctx->adopted = false;
		/* frames were running until just now (bootloader): reading is safe here */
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
	/* sunlight mode ends with the display; init starts normally (0x53 = 0x20) */
	s6e3fc3_hbm_buchen(ctx, false);
	ctx->sonne = 0;
	ctx->dimmen = false;
	ctx->lhbm = false;
	/* off is always followed by reset + init; init resends the refresh rate */
	ctx->hz_sent = 0;
	mipi_dsi_dcs_set_display_off_multi(&dsi);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi);
	mutex_unlock(&ctx->lock);

	/* sleep-in needs 120 ms before the supplies may drop - also after errors */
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
 * Report both modes. gs101-drm removes the 90 Hz mode again with
 * gs101_drm.nur_60hz=1 (mode_valid of the CRTC).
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
 * Set the refresh rate, for gs101-drm (Android: exynos_panel_bridge_mode_set ->
 * s6e3fc3_mode_set -> s6e3fc3_change_frequency). As there: if the panel is
 * not on, the refresh rate is only remembered and sent at power-on
 * (s6e3fc3_init). The caller makes sure the DSIM accepts commands (not
 * between TE-on and the first frame, see s6e3fc3_init) and switches the
 * DSIM registers afterwards (Android's order: panel first, then DSIM).
 * If sending fails, the panel's refresh rate is unknown (hz_sent 0);
 * the configured one still applies to the next init.
 *
 * Return: 1 = sent, 0 = only remembered, < 0 = error while sending.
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
	/* Android keeps sunlight mode at 90 Hz: end it at 60 Hz */
	if (ctx->hbm && hz != 90)
		mod_delayed_work(system_freezable_wq, &ctx->hbm_work, 0);
	return 1;
}
EXPORT_SYMBOL_GPL(s6e3fc3_set_refresh);

/*
 * Only remember the refresh rate, never send: before power-on (encoder enable of
 * gs101-drm, Android's exynos_panel_bridge_mode_set with an inactive panel).
 * The following init sends it. If the panel is already running, hz_sent stays
 * as it is and the next commit switches seamlessly.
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
 * Idle drop (5e.1 step 5): the panel goes from 90 to 60 Hz while the image is
 * static, without changing the configured refresh rate - modelled on Android's
 * panel_idle (exynos_panel: set_self_refresh lowers the panel rate, the DRM
 * mode stays), command as in s6e3fc3_change_frequency. Only if the panel is on
 * and runs at 90 Hz with the configured refresh rate. In the lower
 * brightness zone (last sent brightness ≤ @min_dbv) there is, as on Android,
 * no switch (flicker on the change); *@dark reports that.
 * The way back is s6e3fc3_set_refresh(90) before the next frame; after
 * display off/on the init sends the configured refresh rate anyway.
 *
 * Return: 1 = lowered, 0 = nothing to do, < 0 = error while sending
 * (panel refresh rate then unknown, hz_sent 0).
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

/* configured and last sent refresh rate (0 = unknown or panel off) */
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
	/* values < 4 as 4 (Spec 5a 4.3) - also 0: the panel has no "off" via 0x51 */
	int level = max(backlight_get_brightness(bl), S6E3FC3_BL_MIN);

	guard(mutex)(&ctx->lock);
	if (!ctx->on)
		return 0;	/* remembered, applied at power-on */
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

	/* logical 0 = not in reset = pin high, as set by the bootloader */
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "reset-gpios fehlt\n");

	/*
	 * Handover: take the references now - before gs101-drm displaces simpledrm,
	 * which as the last user would otherwise switch VCI off. Only after
	 * getting the reset GPIO: a defer after that would otherwise let VCI
	 * drop briefly.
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
	 * Handover: Android takes the first mode (60 Hz) as the running one
	 * (exynos_panel_get_modes), the bootloader writes the 60 Hz values into
	 * the DSIM.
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
	 * Deliberately do NOT set ctx->panel.backlight: drm_panel_enable() would
	 * otherwise call backlight_enable() in the commit path, i.e. before the first
	 * frame. If at the same time a brightness change (sysfs, Phosh on wake-up)
	 * holds ctx->lock and waits for the DSI block until the first frame, both
	 * block each other until the timeout - meanwhile the panel shows its empty
	 * frame buffer (stripes, 2026-10-13 r17). The brightness is set by
	 * s6e3fc3_init() or the handover branch in s6e3fc3_enable() itself.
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
/* No module_exit: unloading would leave the panel without a driver (Spec 4.5). */
module_init(s6e3fc3_driver_init);

MODULE_DESCRIPTION("Samsung S6E3FC3 (Pixel 6)");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Streamen über einen CSIS-Link (Kamera K.2 Task 3): Domäne an, DC-PHY
 * aus der Isolation holen und konfigurieren, CSIS-Link einrichten,
 * Interrupts zählen, Sensor starten. Stopp in umgekehrter Reihenfolge.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>

#include "gs101_csis.h"
#include "gs101_csis_hw.h"

static unsigned int settle;
module_param(settle, uint, 0644);
MODULE_PARM_DESC(settle, "Settle der DC-PHY (0 = aus der Tabelle)");

static unsigned int lanes;
module_param(lanes, uint, 0644);
MODULE_PARM_DESC(lanes, "MIPI-Lanes (0 = aus dem DT, sonst 4)");

/* Versuchsschalter für die Fehlersuche (K.2), Vorgabe = Normalbetrieb */
static unsigned int pixel_mode = CSIS_PIXEL_MODE_QUAD;
module_param(pixel_mode, uint, 0644);
MODULE_PARM_DESC(pixel_mode, "ISP_CONFIG PIXEL_MODE (0 einfach, 1 dual, 2 quad)");
static unsigned int dbg_ebuf_h;
module_param(dbg_ebuf_h, uint, 0644);
MODULE_PARM_DESC(dbg_ebuf_h, "Diagnose: EBUF-Höhe statt Bildhöhe (0 = Bildhöhe)");

static unsigned int ebuf;
module_param(ebuf, uint, 0644);
MODULE_PARM_DESC(ebuf, "EBUF-Kamera-Index 0..3");
static unsigned int hresol, vresol;
module_param(hresol, uint, 0644);
MODULE_PARM_DESC(hresol, "ISP_RESOL Breite (0 = Sensorformat)");
module_param(vresol, uint, 0644);
MODULE_PARM_DESC(vresol, "ISP_RESOL Höhe (0 = Sensorformat)");

#define GS101_CSIS_STORM_IRQS	10000	/* je Sekunde */

/* Bitnamen nach Googles csi.h (gs101) */
static const char * const gs101_csis_int0_name[32] = {
	[0] = "ERR_ID", [1] = "ERR_CRC", [2] = "ERR_ECC", [3] = "ERR_WRONG_CONFIG",
	[4] = "ERR_OVER", [5] = "ERR_CRC_PH", [6] = "MAL_CRC",
	[12] = "RX_INVALID_CODE_HS_LANE0", [13] = "RX_INVALID_CODE_HS_LANE1",
	[14] = "RX_INVALID_CODE_HS_LANE2", [15] = "RX_INVALID_CODE_HS_LANE3",
	[16] = "ERR_SOT_HS_LANE0", [17] = "ERR_SOT_HS_LANE1",
	[18] = "ERR_SOT_HS_LANE2", [19] = "ERR_SOT_HS_LANE3",
	[20] = "ERR_SOT_SYNC_HS_LANE0", [21] = "ERR_SOT_SYNC_HS_LANE1",
	[22] = "ERR_SOT_SYNC_HS_LANE2", [23] = "ERR_SOT_SYNC_HS_LANE3",
};

static const char * const gs101_csis_int1_name[32] = {
	[0] = "LINE_END", [1] = "FRAME_END", [2] = "FRAME_START", [3] = "ERR_LOST_FE",
	[4] = "ERR_LOST_FS", [5] = "HRESOL_MISMATCH", [6] = "VRESOL_MISMATCH",
};

/* PHY-Fenster je Link im CSIS-PHY-Block (HAL m1_dphy_sNc_gnr_con0) */
static const u16 gs101_csis_phy_off[GS101_CSIS_LINKS] = {
	0x1300, 0x1b00, 0x2300, 0x2800, 0x2b00, 0x3000, 0x3300, 0x3800,
};
#define GS101_CSIS_BIAS_OFF	0x1000

static void gs101_csis_apply(struct gs101_csis *c, unsigned int link,
			     const struct gs101_csis_wr *w, int n)
{
	void __iomem *phy = c->phy + gs101_csis_phy_off[link];
	void __iomem *bias = c->phy + GS101_CSIS_BIAS_OFF;
	void __iomem *reg;
	int i;

	for (i = 0; i < n; i++) {
		if (w[i].region == GS101_CSIS_RG_PAUSE) {
			usleep_range(200, 201);
			continue;
		}
		reg = (w[i].region == GS101_CSIS_RG_BIAS ? bias : phy) + w[i].off;
		if (w[i].mask)
			writel((readl(reg) & ~w[i].mask) | (w[i].val & w[i].mask), reg);
		else
			writel(w[i].val, reg);
	}
}

/* Reset-Bits der benutzten PHY-Hälften: 4 Lanes auf 2/4/6 belegen das Paar */
static u32 gs101_csis_reset_bits(unsigned int link, unsigned int nlanes)
{
	u32 bits = BIT(link);

	if (nlanes > 2 && link >= 2 && !(link & 1))
		bits |= BIT(link + 1);
	return bits;
}

static irqreturn_t gs101_csis_irq(int irq, void *data)
{
	struct gs101_csis *c = data;
	void __iomem *base = c->link[c->stream_link];
	u32 src0, src1, fs, fe;
	unsigned long bits;
	unsigned int b;
	int warn = 0;

	src0 = readl(base + CSIS_INT_SRC0);
	src1 = readl(base + CSIS_INT_SRC1);
	fs = readl(base + CSIS_FS_INT_SRC);
	fe = readl(base + CSIS_FE_INT_SRC);
	if (!src0 && !src1 && !fs && !fe)
		return IRQ_NONE;
	writel(src0, base + CSIS_INT_SRC0);		/* W1C */
	writel(src1, base + CSIS_INT_SRC1);
	writel(fs, base + CSIS_FS_INT_SRC);
	writel(fe, base + CSIS_FE_INT_SRC);

	/*
	 * Bildfehler im Dauerbetrieb: Die WDMA hat keine Zeilengrenze, ein
	 * verlorenes FS/FE könnte über den Puffer hinaus schreiben – sofort
	 * anhalten (Review K.3 I1, Versuch r135: keine Hardware-Grenze). Vor
	 * dem Bildanfang auswerten: Kommen beide im selben Interrupt, gehört
	 * der Fehler zum vorigen Bild, es darf nicht als fertig gelten (M1).
	 */
	if (src1 & CSIS_INT1_ERRORS)
		gs101_csis_dma_fault(c);
	if ((fs & BIT(0)) && READ_ONCE(c->dma_stream))	/* Zeitstempel = SOE */
		gs101_csis_video_frame_start(c, ktime_get_ns());

	spin_lock(&c->cnt_lock);
	c->irqs++;
	c->fs += fs & BIT(0);				/* Kanal 0 */
	c->fe += fe & BIT(0);
	bits = src0;
	for_each_set_bit(b, &bits, 32)
		c->src0_bits[b]++;
	bits = src1;
	for_each_set_bit(b, &bits, 32)
		c->src1_bits[b]++;
	if (time_after(jiffies, c->win_start + HZ)) {
		c->win_start = jiffies;
		c->win_irqs = 0;
	}
	if (++c->win_irqs > GS101_CSIS_STORM_IRQS && !c->storm) {
		/*
		 * Fehlerflut: Fehler aus, Bildanfang/-ende bleiben. Die FS/FE-
		 * Register lösen nur mit diesen INT1-Bits einen Interrupt aus
		 * (Gerätetest r119).
		 */
		c->storm = true;
		warn = 1;
		writel(0, base + CSIS_INT_MSK0);
		writel(CSIS_INT1_FRAME_START | CSIS_INT1_FRAME_END, base + CSIS_INT_MSK1);
	} else if (c->win_irqs > 2 * GS101_CSIS_STORM_IRQS && !c->storm_all) {
		/*
		 * Zweite Stufe: trotz reduzierter Masken weiter Flut (z. B. eine
		 * klebende Quelle) – alles aus und die Leitung sperren, sonst
		 * droht ein Hardirq-Livelock. Freigabe beim Stopp (free_irq).
		 */
		c->storm_all = true;
		warn = 2;
		writel(0, base + CSIS_INT_MSK1);
		writel(0, base + CSIS_FS_INT_MSK);
		writel(0, base + CSIS_FE_INT_MSK);
		disable_irq_nosync(irq);
	}
	spin_unlock(&c->cnt_lock);

	/*
	 * Ohne Fehler-IRQs gibt es keinen Stopp bei Bildfehlern mehr, die WDMA
	 * hat keine Zeilengrenze: im Videobetrieb anhalten (Review K.4 I2).
	 */
	if (warn)
		gs101_csis_dma_fault(c);

	if (warn == 1)
		dev_warn(c->dev, "Interrupt-Sturm auf Link %u: Fehlermasken aus\n",
			 c->stream_link);
	else if (warn == 2)
		dev_err(c->dev, "Interrupt-Sturm auf Link %u hält an: Interrupt gesperrt\n",
			c->stream_link);
	return IRQ_HANDLED;
}

void gs101_csis_reset_counters(struct gs101_csis *c)
{
	unsigned long flags;

	spin_lock_irqsave(&c->cnt_lock, flags);
	c->fs = c->fe = c->irqs = 0;
	memset(c->src0_bits, 0, sizeof(c->src0_bits));
	memset(c->src1_bits, 0, sizeof(c->src1_bits));
	c->win_irqs = 0;
	c->storm = false;
	c->storm_all = false;
	spin_unlock_irqrestore(&c->cnt_lock, flags);
}

void gs101_csis_show_counters(struct gs101_csis *c, struct seq_file *s)
{
	void __iomem *base;
	unsigned long flags;
	unsigned int b;

	mutex_lock(&c->lock);
	seq_printf(s, "Stream %s, Link %u, Lanes %u, %u Mbit/s je Lane, Settle %u, Bus %u kHz, Sensor %s\n",
		   c->streaming ? "an" : "aus", c->stream_link, c->stream_lanes,
		   c->stream_mbps, c->stream_settle, c->stream_bus_khz,
		   c->sensor ? c->sensor->name : "-");
	spin_lock_irqsave(&c->cnt_lock, flags);
	seq_printf(s, "FS %llu FE %llu IRQs %llu%s\n", c->fs, c->fe, c->irqs,
		   c->storm ? " (Sturm: Fehlermasken aus)" : "");
	for (b = 0; b < 32; b++)
		if (c->src0_bits[b])
			seq_printf(s, "INT0 %-26s %llu\n", gs101_csis_int0_name[b] ?: "?", c->src0_bits[b]);
	for (b = 0; b < 32; b++)
		if (c->src1_bits[b])
			seq_printf(s, "INT1 %-26s %llu\n", gs101_csis_int1_name[b] ?: "?", c->src1_bits[b]);
	spin_unlock_irqrestore(&c->cnt_lock, flags);
	if (gs101_csis_powered(c)) {
		base = c->link[c->stream_link];
		seq_printf(s, "FRM_CNT_CH0 %u PHY_STATUS 0x%08x CMN_CTRL 0x%08x PHY_CMN_CTRL 0x%08x\n",
			   readl(base + CSIS_FRM_CNT_CH0), readl(base + CSIS_PHY_STATUS),
			   readl(base + CSIS_CMN_CTRL), readl(base + CSIS_PHY_CMN_CTRL));
		for (b = 0; b < 4; b++)
			seq_printf(s, "CH%u ISP_CONFIG 0x%08x ISP_RESOL 0x%08x\n", b,
				   readl(base + CSIS_ISP_CONFIG_CH(b)),
				   readl(base + CSIS_ISP_RESOL_CH(b)));
	} else {
		seq_puts(s, "Domäne aus – keine Registerzugriffe\n");
	}
	mutex_unlock(&c->lock);
}

static int gs101_csis_sw_reset(void __iomem *base)
{
	int i;

	writel(readl(base + CSIS_CMN_CTRL) | CSIS_CMN_CTRL_SW_RESET, base + CSIS_CMN_CTRL);
	for (i = 0; i < 10; i++) {
		udelay(10);
		if (!(readl(base + CSIS_CMN_CTRL) & CSIS_CMN_CTRL_SW_RESET))
			return 0;
	}
	return -ETIMEDOUT;
}

/*
 * Einschaltablauf wie Googles HAL (REA K.3, „CsiDriver-PowerUpLocked"):
 * alle Links und die DMA zurücksetzen, SYSREG SC_CON0..2 = 7, dann den
 * gemeinsamen DMA-Teil einrichten.
 */
static int gs101_csis_hal_power_up(struct gs101_csis *c)
{
	unsigned int n;
	u32 v;
	int ret;

	for (n = 0; n < GS101_CSIS_LINKS; n++) {
		writel(CSIS_CMN_CTRL_SW_RESET, c->link[n] + CSIS_CMN_CTRL);
		ret = readl_poll_timeout(c->link[n] + CSIS_CMN_CTRL, v,
					 !(v & CSIS_CMN_CTRL_SW_RESET), 10, 20000);
		if (ret) {
			dev_err(c->dev, "Link %u: SW-Reset hängt\n", n);
			return ret;
		}
	}
	for (n = 0; n < GS101_CSIS_LINKS; n++)
		writel(CSIS_CMN_CTRL_QCHANNEL_EN, c->link[n] + CSIS_CMN_CTRL);
	writel(BIT(0), c->dma + DMA_CMN_CTRL);
	ret = readl_poll_timeout(c->dma + DMA_CMN_CTRL, v, !(v & BIT(0)), 10, 20000);
	if (ret) {
		dev_err(c->dev, "DMA: SW-Reset hängt\n");
		return ret;
	}
	for (n = 0; n < 3; n++)
		writel(7, c->sysreg + SYSREG_CSIS_SC_CON(n));
	writel(0, c->ebuf + EBUF_CTRL);

	writel(1, c->dma + DMA_CMN_CLK_CTRL);
	writel(BIT(1), c->dma + DMA_CMN_CTRL);		/* IP_PROCESSING */
	writel(0x100, c->dma + DMA_CMN_CFG_CSIS1);
	writel(3, c->dma + DMA_CMN_QURGENT_EN);
	return 0;
}

/* Link-Register wie die HAL (csi_context.cc): alle vier Kanäle, LRTE, Debug */
static void gs101_csis_link_config(struct gs101_csis *c, void __iomem *base,
				   u32 width, u32 height)
{
	unsigned int ch;
	u32 cfg;

	writel(readl(base + CSIS_DBG_OPTION_SUITE) | CSIS_DBG_OPTION_BIT23,
	       base + CSIS_DBG_OPTION_SUITE);
	writel(0, base + CSIS_INT_SRC0);
	writel(0, base + CSIS_INT_SRC1);
	cfg = gs101_csis_isp_config(readl(base + CSIS_ISP_CONFIG_CH(0)), 0,
				    CSIS_DATAFORMAT_RAW10);
	cfg = (cfg & ~CSIS_ISP_CONFIG_PIXEL_MODE) |
	      FIELD_PREP(CSIS_ISP_CONFIG_PIXEL_MODE, pixel_mode);
	writel(cfg, base + CSIS_ISP_CONFIG_CH(0));
	for (ch = 1; ch < 4; ch++)
		writel(gs101_csis_isp_config(readl(base + CSIS_ISP_CONFIG_CH(ch)), CSIS_VC_UNUSED,
					     CSIS_DATAFORMAT_UNUSED),
		       base + CSIS_ISP_CONFIG_CH(ch));
	writel(gs101_csis_isp_resol(width, height), base + CSIS_ISP_RESOL_CH(0));
	if (c->pd_w) {
		/* PD wie die HAL: Kanal 1 wie Kanal 0, aber VC 1 (0x000120AC) */
		writel((cfg & ~CSIS_ISP_CONFIG_VC) | FIELD_PREP(CSIS_ISP_CONFIG_VC, 1),
		       base + CSIS_ISP_CONFIG_CH(1));
		writel(gs101_csis_isp_resol(c->pd_w, c->pd_h), base + CSIS_ISP_RESOL_CH(1));
	}
	writel(0x7fff7fff, base + CSIS_LRTE_CONFIG);
	writel(0xf, base + CSIS_UPD_SDW);
}

/*
 * EBUF-Kanal wie die HAL (FUN_0102fa60/FUN_01036dc0): Qactive, ein aktiver
 * Kanal (num_of_cameras = Anzahl - 1), Kanal per Modulparameter. Die
 * Zuordnung Link -> Kanal steht in SYSREG (gs101_csis_route).
 */
static void gs101_csis_ebuf_config(struct gs101_csis *c, u32 width, u32 height)
{
	unsigned int i = ebuf & 3;

	c->stream_ebuf = i;
	writel(EBUF_CTRL_QACTIVE, c->ebuf + EBUF_CTRL);
	writel(0, c->ebuf + EBUF_NUM_OF_CAMERAS);
	writel(gs101_csis_ebuf_size(width, dbg_ebuf_h ?: height), c->ebuf + EBUF_CHID0_SIZE(i));
	writel(c->pd_w ? gs101_csis_ebuf_size(c->pd_w, c->pd_h) : 0, c->ebuf + EBUF_CHID1_SIZE(i));
	writel(0x2c, c->ebuf + EBUF_OUT_SYNC_CTRL(i));
	writel(1, c->ebuf + EBUF_CTRL_EN(i));
	writel(0x42, c->ebuf + EBUF_BUF_LEVEL_THRESHOLD(i));
	writel(0, c->ebuf + EBUF_GEN_FAKE_SIGNAL(i));
}

static void gs101_csis_hw_stop(struct gs101_csis *c)
{
	void __iomem *base = c->link[c->stream_link];
	u32 rst = gs101_csis_reset_bits(c->stream_link, c->stream_lanes);

	writel(gs101_csis_cmn_ctrl(readl(base + CSIS_CMN_CTRL), c->stream_lanes,
				   c->stream_cphy, false),
	       base + CSIS_CMN_CTRL);
	writel(gs101_csis_phy_cmn_ctrl(c->stream_lanes, false), base + CSIS_PHY_CMN_CTRL);
	writel(0, base + CSIS_INT_MSK0);
	writel(0, base + CSIS_INT_MSK1);
	writel(0, base + CSIS_FS_INT_MSK);
	writel(0, base + CSIS_FE_INT_MSK);
	writel(readl(c->sysreg + SYSREG_CSIS_PHY_RESET) & ~rst,
	       c->sysreg + SYSREG_CSIS_PHY_RESET);
	regmap_update_bits(c->pmu, GS101_PMU_PHY_CTRL_MIPI_CSIS,
			   GS101_PMU_MIPI_PHY_ISO_BYPASS, 0);
}

/*
 * Abschluss wie Googles HAL („CsiDriver-Stop“, REA S.3): alle Links
 * zurücksetzen und nur QCHANNEL_EN stehen lassen, dann DMA-Takt, DMA-
 * Steuerung (IP_PROCESSING) und EBUF auf 0. Bleibt IP_PROCESSING stehen,
 * gilt der Block als beschäftigt und die Domäne CSIS schaltet nicht ab
 * (PMU STATUS bleibt 1).
 */
static void gs101_csis_hal_stop(struct gs101_csis *c)
{
	unsigned int n;
	u32 v;

	for (n = 0; n < GS101_CSIS_LINKS; n++) {
		writel(CSIS_CMN_CTRL_SW_RESET, c->link[n] + CSIS_CMN_CTRL);
		if (readl_poll_timeout(c->link[n] + CSIS_CMN_CTRL, v,
				       !(v & CSIS_CMN_CTRL_SW_RESET), 10, 20000))
			dev_warn(c->dev, "Link %u: SW-Reset beim Stopp hängt\n", n);
	}
	for (n = 0; n < GS101_CSIS_LINKS; n++)
		writel(CSIS_CMN_CTRL_QCHANNEL_EN, c->link[n] + CSIS_CMN_CTRL);
	writel(0, c->dma + DMA_CMN_CLK_CTRL);
	writel(0, c->dma + DMA_CMN_CTRL);
	writel(0, c->ebuf + EBUF_CTRL);
}

/*
 * CSIS-Bustakt auf die CAM-Stufe des Streams (Android: DVFS-Domäne CAM über
 * PM-QoS, K.6c). Ohne Stufentakte im DT bleibt der feste Takt.
 */
static int gs101_csis_set_bus(struct gs101_csis *c, s64 freq)
{
	const struct gs101_csis_bus_level *lv;
	struct v4l2_ctrl *ctrl;
	struct clk *parent;
	u64 pixel_rate = 0;
	int ret;

	c->stream_bus_khz = 0;
	if (!c->dvfs && !c->bus_mux)
		return 0;
	ctrl = v4l2_ctrl_find(c->sensor->ctrl_handler, V4L2_CID_PIXEL_RATE);
	if (ctrl)
		pixel_rate = v4l2_ctrl_g_ctrl_int64(ctrl);
	lv = gs101_csis_bus_level(gs101_csis_bus_need(pixel_rate, freq, c->stream_lanes,
						      c->stream_cphy, 10));
	if (c->dvfs) {
		/* Firmware stellt Spannung, Mux und Teiler (wie Android) */
		ret = clk_set_rate(c->dvfs, (unsigned long)lv->khz * 1000);
	} else {
		parent = c->bus_parent[lv->parent];
		ret = clk_set_parent(c->bus_mux, parent);
		if (!ret)
			ret = clk_set_rate(c->bus_div,
					   clk_get_rate(parent) / (lv->div + 1));
	}
	if (ret) {
		dev_err(c->dev, "CSIS-Bustakt %u kHz: %d\n", lv->khz, ret);
		return ret;
	}
	c->stream_bus_khz = lv->khz;
	return 0;
}

/*
 * Nach dem Stream zurück auf Androids Ruhestufe der Domäne CAM
 * (devfreq CAM: freq_info Minimum 67000 kHz). Erst nach dem Abschalten des
 * Blocks aufrufen: 67 MHz sind für den Datenweg zu langsam (K.3 r125).
 */
static void gs101_csis_bus_idle(struct gs101_csis *c)
{
	int ret;

	if (!c->dvfs)
		return;
	ret = clk_set_rate(c->dvfs, GS101_CSIS_BUS_IDLE_KHZ * 1000UL);
	if (ret)
		dev_warn(c->dev, "CAM-Ruhestufe: %d\n", ret);
}

/*
 * PD-Strom des aktiven Sensors für das Bildformat width x height (K.6e):
 * Eintrag auf VC 1 mit RAW10 im Frame-Deskriptor, Größe als Breite | Höhe
 * << 16 in length (Absprache mit s5kgn1). Nur, wenn der Sensor gerade in
 * diesem Format steht. Sonst 0.
 */
void gs101_csis_sensor_pd(struct gs101_csis *c, u32 width, u32 height, u32 *pd_w, u32 *pd_h)
{
	struct v4l2_subdev_format fmt = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	struct v4l2_mbus_frame_desc fd;
	struct media_pad *src;
	unsigned int i;

	*pd_w = *pd_h = 0;
	if (!c->sensor)
		return;
	src = media_pad_remote_pad_first(&c->pads[GS101_CSIS_PAD_SINK]);
	if (!src)
		return;
	fmt.pad = src->index;
	if (v4l2_subdev_call_state_active(c->sensor, pad, get_fmt, &fmt) ||
	    fmt.format.width != width || fmt.format.height != height)
		return;
	if (v4l2_subdev_call(c->sensor, pad, get_frame_desc, src->index, &fd) ||
	    fd.type != V4L2_MBUS_FRAME_DESC_TYPE_CSI2)
		return;
	for (i = 0; i < fd.num_entries; i++) {
		const struct v4l2_mbus_frame_desc_entry *e = &fd.entry[i];
		u32 w = e->length & 0xffff, h = e->length >> 16;

		if (e->bus.csi2.vc != 1 || e->bus.csi2.dt != MIPI_CSI2_DT_RAW10 ||
		    !w || !h || w > width || h > height)
			continue;
		*pd_w = w;
		*pd_h = h;
		return;
	}
}

/*
 * Stream starten. mf = Format des Videoknotens (Senken-Pad, per
 * link_validate gleich dem Sensor); NULL = debugfs, Format vom Sensor.
 */
static int gs101_csis_stream_on(struct gs101_csis *c, const struct v4l2_mbus_framefmt *mf)
{
	struct gs101_csis_wr seq[GS101_CSIS_DCPHY_MAX_WR];
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
	};
	void __iomem *base;
	struct media_pad *src;
	s64 freq;
	int n, ret;

	if (!c->sensor)
		return -ENODEV;

	c->stream_link = gs101_csis_link_param < GS101_CSIS_LINKS ?
			 gs101_csis_link_param : c->link_id;
	c->stream_lanes = lanes ?: (c->dt_lanes ?: 4);
	c->stream_cphy = c->dt_cphy;
	if (c->stream_cphy ? c->stream_lanes != 3 :
	    c->stream_lanes != 4 && c->stream_lanes != 2)
		return -EINVAL;

	src = media_pad_remote_pad_first(&c->pads[GS101_CSIS_PAD_SINK]);
	if (!src)
		return -ENOLINK;
	if (mf) {
		/*
		 * Die WDMA schreibt ohne Grenze, bis FRAME_END: Die Maße müssen
		 * zu den Puffern passen, und der Sensor muss genau dieses Format
		 * liefern (auch nach dem Suspend, Sicherheits-Review K.4).
		 */
		if (gs101_csis_video_fmt_check(mf, &c->vfmt))
			return -EPIPE;
		fmt.pad = src->index;
		ret = v4l2_subdev_call_state_active(c->sensor, pad, get_fmt, &fmt);
		if (ret)
			return ret;
		if (!gs101_csis_mbus_same(&fmt.format, mf)) {
			dev_err(c->dev, "Sensor liefert %ux%u/0x%x statt %ux%u/0x%x\n",
				fmt.format.width, fmt.format.height, fmt.format.code,
				mf->width, mf->height, mf->code);
			return -EPIPE;
		}
		fmt.format = *mf;
	} else {
		ret = v4l2_subdev_call_state_active(c->sensor, pad, get_fmt, &fmt);
		if (ret)
			return ret;
	}
	freq = v4l2_get_link_freq(src, 10, 2 * c->stream_lanes);
	if (freq <= 0)
		return freq ? freq : -EINVAL;
	c->stream_mbps = div_u64(2 * freq, 1000000);
	if (c->stream_cphy) {
		c->stream_settle = gs101_csis_cphy_settle(c->stream_mbps, settle);
		n = gs101_csis_cphy_seq(seq, ARRAY_SIZE(seq), c->stream_lanes,
					c->stream_mbps, c->stream_settle);
	} else {
		c->stream_settle = gs101_csis_settle(c->stream_mbps, settle);
		n = gs101_csis_dcphy_seq(seq, ARRAY_SIZE(seq), c->stream_lanes,
					 c->stream_mbps, c->stream_settle);
	}
	if (n < 0)
		return n;
	ret = gs101_csis_set_bus(c, freq);
	if (ret)
		return ret;

	ret = gs101_csis_power(c, true);
	if (ret) {
		gs101_csis_bus_idle(c);
		return ret;
	}
	base = c->link[c->stream_link];

	ret = gs101_csis_hal_power_up(c);
	if (ret)
		goto err_power;
	ret = regmap_update_bits(c->pmu, GS101_PMU_PHY_CTRL_MIPI_CSIS,
				 GS101_PMU_MIPI_PHY_ISO_BYPASS,
				 GS101_PMU_MIPI_PHY_ISO_BYPASS);
	if (ret)
		goto err_power;
	writel(readl(c->sysreg + SYSREG_CSIS_PHY_RESET) |
	       gs101_csis_reset_bits(c->stream_link, c->stream_lanes),
	       c->sysreg + SYSREG_CSIS_PHY_RESET);
	gs101_csis_apply(c, c->stream_link, seq, n);

	ret = gs101_csis_sw_reset(base);
	if (ret) {
		dev_err(c->dev, "Link %u: SW-Reset hängt\n", c->stream_link);
		goto err_hw;
	}
	/*
	 * PD (K.6e): Kanal 1 wie die HAL immer einrichten, sobald der Sensor
	 * PD sendet – ohne ch1_fmt/ch1_resol kommen Bild und PD nur mit 8 Bit
	 * an (K.6c). Mitschreiben nur, wenn der Puffer Platz dafür hat.
	 */
	gs101_csis_sensor_pd(c, fmt.format.width, fmt.format.height, &c->pd_w, &c->pd_h);
	c->pd_stride = gs101_csis_pd_stride(c->pd_w);
	c->pd_capture = c->pd_w && (mf ? c->vfmt_pd_w == c->pd_w && c->vfmt_pd_h == c->pd_h
				       : c->capture_req);
	c->pd_offset = mf ? gs101_csis_pd_offset(&c->vfmt) : 0;
	gs101_csis_link_config(c, base, hresol ?: fmt.format.width,
			       vresol ?: fmt.format.height);
	gs101_csis_ebuf_config(c, fmt.format.width, fmt.format.height);
	if (c->capture_req)
		ret = gs101_csis_dma_arm(c, fmt.format.width, fmt.format.height);
	else if (c->video_on)
		ret = gs101_csis_dma_arm_stream(c, fmt.format.width, fmt.format.height,
						gs101_csis_video_arm_addr(c));
	if (ret)
		goto err_hw;
	writel(CSIS_INT0_IRQ_ERRORS, base + CSIS_INT_MSK0);
	writel(CSIS_INT1_ERRORS | CSIS_INT1_FRAME_START | CSIS_INT1_FRAME_END,
	       base + CSIS_INT_MSK1);
	writel(BIT(0), base + CSIS_FS_INT_MSK);
	writel(BIT(0), base + CSIS_FE_INT_MSK);
	/* Bei C-PHY wie die HAL fest 0x1F */
	writel(gs101_csis_phy_cmn_ctrl(c->stream_cphy ? 4 : c->stream_lanes, true),
	       base + CSIS_PHY_CMN_CTRL);
	writel(gs101_csis_cmn_ctrl(readl(base + CSIS_CMN_CTRL), c->stream_lanes,
				   c->stream_cphy, true),
	       base + CSIS_CMN_CTRL);
	writel(0xf, base + CSIS_UPD_SDW);

	gs101_csis_reset_counters(c);
	c->win_start = jiffies;
	ret = request_irq(c->irq[c->stream_link], gs101_csis_irq, 0,
			  dev_name(c->dev), c);
	if (ret)
		goto err_hw;

	ret = v4l2_subdev_call(c->sensor, video, s_stream, 1);
	if (ret) {
		dev_err(c->dev, "Sensor startet nicht: %d\n", ret);
		goto err_irq;
	}
	c->streaming = true;
	dev_info(c->dev, "Stream an: Link %u, %u Lanes, %ux%u, %u Mbit/s je Lane, Settle %u, Bus %u kHz\n",
		 c->stream_link, c->stream_lanes, fmt.format.width, fmt.format.height,
		 c->stream_mbps, c->stream_settle, c->stream_bus_khz);
	return 0;

err_irq:
	free_irq(c->irq[c->stream_link], c);
err_hw:
	gs101_csis_dma_disarm(c);
	gs101_csis_hw_stop(c);
err_power:
	gs101_csis_hal_stop(c);
	gs101_csis_power(c, false);
	gs101_csis_bus_idle(c);
	return ret;
}

/*
 * Der Sensor beendet nach dem Stopp noch das laufende Bild und bleibt so
 * lange in HS. Startet der Empfänger in diesem Fenster neu, verpasst er
 * den LP-11 -> HS-Übergang und synchronisiert nie (Gerätetest K.2: ohne
 * Pause scheiterte fast jeder zweite Start). Daher warten, bis Takt und
 * alle benutzten Datenlanes im Stop-State sind.
 */
static void gs101_csis_wait_lp11(struct gs101_csis *c)
{
	void __iomem *base = c->link[c->stream_link];
	u32 want = CSIS_PHY_STATUS_STOP_CLK |
		   FIELD_PREP(CSIS_PHY_STATUS_STOP_DAT, (1 << c->stream_lanes) - 1);
	u32 st;

	if (readl_poll_timeout(base + CSIS_PHY_STATUS, st, (st & want) == want,
			       1000, 200000))
		dev_warn(c->dev, "Link %u: Sensor nicht in LP-11 (PHY_STATUS 0x%08x)\n",
			 c->stream_link, st);
}

static void gs101_csis_stream_off(struct gs101_csis *c)
{
	/* DMA zuerst anhalten: sie hat keine Zeilengrenze (Review K.3 I1) */
	gs101_csis_dma_disarm(c);
	if (c->sensor)
		v4l2_subdev_call(c->sensor, video, s_stream, 0);
	gs101_csis_wait_lp11(c);
	free_irq(c->irq[c->stream_link], c);
	gs101_csis_hw_stop(c);
	gs101_csis_hal_stop(c);
	gs101_csis_power(c, false);
	gs101_csis_bus_idle(c);
	c->streaming = false;
	dev_info(c->dev, "Stream aus: FS %llu FE %llu IRQs %llu\n", c->fs, c->fe, c->irqs);
}

/*
 * Versuchszugang (K.2): Register des benutzten Links schreiben, nur bei
 * eingeschalteter Domäne, ausgerichtet und innerhalb des 4-KiB-Fensters.
 */
int gs101_csis_reg_write(struct gs101_csis *c, u32 off, u32 val)
{
	int ret = 0;

	if (off >= 0x1000 || off & 3)
		return -EINVAL;
	mutex_lock(&c->lock);
	if (!gs101_csis_powered(c))
		ret = -EIO;
	else
		writel(val, c->link[c->streaming ? c->stream_link : c->link_id] + off);
	mutex_unlock(&c->lock);
	return ret;
}

/*
 * Ein Bild aufnehmen: Stream mit scharfer DMA starten, auf FRAME_END der
 * DMA warten (≤ 1 s), Stream stoppen. Das Bild liegt danach in debugfs
 * „frame" (gepacktes RAW10, Zeilen im Abstand frame_stride).
 */
int gs101_csis_capture(struct gs101_csis *c)
{
	unsigned long left;
	int ret;

	mutex_lock(&c->lock);
	if (c->streaming || c->video_on || c->sleeping) {
		ret = -EBUSY;
		goto out;
	}
	c->capture_req = true;
	ret = gs101_csis_stream_on(c, NULL);
	c->capture_req = false;
	if (ret)
		goto out;
	left = wait_for_completion_timeout(&c->dma_done, HZ);
	if (c->pd_capture)
		msleep(40);				/* PD-Kanal fertig schreiben lassen */
	gs101_csis_mmu_snapshot(c);			/* vor dem Abschalten */
	gs101_csis_stream_off(c);
	/* Auch ein abgebrochenes Bild lesbar lassen (Diagnose), DMA steht jetzt */
	c->frame_complete = left;
	c->blob.size = (size_t)c->frame_stride * c->frame_height;
	c->pdblob.size = c->pd_capture ? (size_t)c->pd_stride * c->pd_h : 0;
	gs101_csis_dma_check_canary(c);
	ret = left ? 0 : -ETIMEDOUT;
	dev_info(c->dev, "Aufnahme WDMA %u: %s\n", c->dma_inst,
		 left ? "Bild fertig" : "kein FRAME_END der DMA");
out:
	mutex_unlock(&c->lock);
	return ret;
}

static struct gs101_csis_input *gs101_csis_find_input(struct gs101_csis *c,
						      struct v4l2_subdev *sd)
{
	for (unsigned int i = 0; i < c->n_inputs; i++)
		if (c->inputs[i].sd == sd)
			return &c->inputs[i];
	return NULL;
}

static void gs101_csis_activate(struct gs101_csis *c, const struct gs101_csis_input *in)
{
	c->sensor = in->sd;
	c->link_id = in->link;
	c->dt_lanes = in->lanes;
	c->dt_cphy = in->cphy;
}

/* Sensor-Unbind: Stopp und Freigabe in einem kritischen Abschnitt */
void gs101_csis_detach_sensor(struct gs101_csis *c, struct v4l2_subdev *sd)
{
	struct gs101_csis_input *in;

	mutex_lock(&c->lock);
	if (c->sensor == sd) {
		if (c->streaming)
			gs101_csis_stream_off(c);
		c->sensor = NULL;
	}
	in = gs101_csis_find_input(c, sd);
	if (in) {
		*in = c->inputs[--c->n_inputs];
		c->inputs[c->n_inputs] = (struct gs101_csis_input){ };
	}
	mutex_unlock(&c->lock);
}

/* Der erste gebundene Sensor wird aktiv */
void gs101_csis_attach_sensor(struct gs101_csis *c, struct v4l2_subdev *sd,
			      unsigned int link, unsigned int lanes, bool cphy)
{
	mutex_lock(&c->lock);
	if (c->n_inputs < ARRAY_SIZE(c->inputs)) {
		struct gs101_csis_input *in = &c->inputs[c->n_inputs++];

		*in = (struct gs101_csis_input){ sd, link, lanes, cphy };
		if (!c->sensor)
			gs101_csis_activate(c, in);
	}
	mutex_unlock(&c->lock);
}

/*
 * Link vom Sensor zur Senke an/aus (media link_setup): der zuletzt
 * aktivierte Sensor ist der aktive. Nicht während eines Streams.
 */
int gs101_csis_select_sensor(struct gs101_csis *c, struct v4l2_subdev *sd, bool on)
{
	struct gs101_csis_input *in;
	int ret = 0;

	mutex_lock(&c->lock);
	in = gs101_csis_find_input(c, sd);
	if (!in) {
		ret = -ENODEV;
	} else if (c->streaming || c->video_on) {
		ret = c->sensor == sd && on ? 0 : -EBUSY;
	} else if (on) {
		gs101_csis_activate(c, in);
	} else if (c->sensor == sd) {
		c->sensor = NULL;
	}
	mutex_unlock(&c->lock);

	return ret;
}

int gs101_csis_stream(struct gs101_csis *c, bool on)
{
	int ret = 0;

	mutex_lock(&c->lock);
	if (on && (c->video_on || c->sleeping))
		ret = -EBUSY;
	else if (on && !c->streaming)
		ret = gs101_csis_stream_on(c, NULL);
	else if (!on && c->streaming)
		gs101_csis_stream_off(c);
	mutex_unlock(&c->lock);
	return ret;
}

/*
 * Videoknoten (vb2 start/stop_streaming). Beim Stopp steht die DMA, bevor
 * der Aufrufer die Puffer an vb2 zurückgibt (stream_off hält sie zuerst an).
 */
int gs101_csis_stream_video(struct gs101_csis *c, const struct v4l2_mbus_framefmt *mf)
{
	int ret = 0;

	mutex_lock(&c->lock);
	if (mf) {
		if (c->streaming || c->video_on) {
			ret = -EBUSY;
		} else {
			c->video_mfmt = *mf;
			c->video_on = true;
			c->dma_fault = false;
			/*
			 * STREAMON zwischen Suspend-Beginn und Einfrieren: erst
			 * nach dem Aufwachen starten (M3, gs101_csis_video_resume)
			 */
			if (!c->sleeping)
				ret = gs101_csis_stream_on(c, &c->video_mfmt);
			if (ret)
				c->video_on = false;
		}
	} else {
		c->video_on = false;
		if (c->streaming)
			gs101_csis_stream_off(c);
	}
	mutex_unlock(&c->lock);
	return ret;
}

/* Vor dem System-Suspend: Strom anhalten, bis zum Aufwachen keinen neuen starten */
void gs101_csis_sleep(struct gs101_csis *c)
{
	mutex_lock(&c->lock);
	c->sleeping = true;
	if (c->streaming)
		gs101_csis_stream_off(c);
	mutex_unlock(&c->lock);
}

/*
 * Nach dem System-Suspend: Videostrom wieder aufnehmen (PM-Notifier). Nicht
 * nach einem Bildfehler: vb2 hat ihn schon gemeldet, die Anwendung muss neu
 * starten (M6).
 */
void gs101_csis_video_resume(struct gs101_csis *c)
{
	mutex_lock(&c->lock);
	c->sleeping = false;
	if (c->video_on && !c->streaming && !c->dma_fault &&
	    gs101_csis_stream_on(c, &c->video_mfmt)) {
		dev_err(c->dev, "Videostrom nach dem Aufwachen nicht wieder gestartet\n");
		vb2_queue_error(&c->queue);		/* DQBUF meldet -EIO */
	}
	mutex_unlock(&c->lock);
}

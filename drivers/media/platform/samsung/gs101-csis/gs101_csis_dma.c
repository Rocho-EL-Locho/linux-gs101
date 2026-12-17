// SPDX-License-Identifier: GPL-2.0-only
/*
 * CSIS-WDMA (Kamera K.3): ein Bild per DMA in einen kohärenten Puffer.
 * Registerlage und Werte per REA aus Googles HAL (docs/kamera/
 * 2026-10-20-k3-rea-hal.md). Die SysMMU der CSIS ist nach dem Einschalten
 * im Reset (Bypass), deshalb ein Puffer unter 4 GiB (32-Bit-DMA-Maske).
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/string.h>

#include "gs101_csis.h"
#include "gs101_csis_hw.h"

static unsigned int wdma;
module_param(wdma, uint, 0644);
MODULE_PARM_DESC(wdma, "CSIS-WDMA-Instanz 0..3 für die Aufnahme");

static unsigned int dbg_resol_h;
module_param(dbg_resol_h, uint, 0644);
MODULE_PARM_DESC(dbg_resol_h, "Diagnose: Zeilen in RESOL[29:16] (0 = wie die HAL)");

#define GS101_CSIS_BUF_SIZE	SZ_16M
#define GS101_CSIS_DMA_STORM	10000		/* IRQs je Sekunde */
#define GS101_CSIS_CANARY	0xa5		/* hinter dem Bild, Review K.3 I1 */

static const char * const gs101_csis_dma_int_name[32] = {
	[0] = "LINE_END0", [1] = "LINE_END1", [2] = "LINE_END2", [3] = "LINE_END3",
	[4] = "FRAME_START0", [5] = "FRAME_START1", [6] = "FRAME_START2",
	[7] = "FRAME_START3", [8] = "FRAME_END0", [9] = "FRAME_END1",
	[10] = "FRAME_END2", [11] = "FRAME_END3", [12] = "FIFO_FULL", [13] = "QREQN_P",
	[14] = "LASTDATA_ERROR", [15] = "LASTADDR_ERROR", [16] = "ABORT_DONE",
	[17] = "FSTART_IN_FLUSH_CH0", [18] = "FSTART_IN_FLUSH_CH1",
	[20] = "OVERLAP0", [21] = "OVERLAP1", [22] = "OVERLAP2", [23] = "OVERLAP3",
	[24] = "FRAME_DROP0", [25] = "FRAME_DROP1", [26] = "FRAME_DROP2",
	[27] = "FRAME_DROP3", [28] = "C2COM_LOST_FLUSH_CH0",
	[29] = "C2COM_LOST_FLUSH_CH1", [30] = "C2COM_SLOW_RING",
};

/* Beim Scharfschalten gesicherte Register (Diagnose, dma_counters) */
static const u16 gs101_csis_dma_dump[] = {
	DMA_CH_CTRL, DMA_CH_FMT, DMA_DATA_CTRL, DMA_SBWC_CTRL,
	DMA_BW_LIMIT(0), DMA_BW_LIMIT(1),
};
static_assert(ARRAY_SIZE(gs101_csis_dma_dump) ==
	      ARRAY_SIZE(((struct gs101_csis *)0)->dma_reset));

/*
 * Momentaufnahme nach der Aufnahme (Domäne noch an): EBUF-Status, die
 * tatsächlich stehenden WDMA-/DMA-/SYSREG-Werte und SysMMU/S2MPU. Bei
 * SysMMU/S2MPU nur Register, die auch Androids Fehlerbehandlung liest;
 * S2MPU-STATUS (+0x68) nie – hängte bei HSI2 das Gerät auf (C.1).
 */
enum { SN_EBUF, SN_WDMA, SN_DMA, SN_SYSREG, SN_SYSMMU, SN_S2MPU };

static const struct {
	u8 region;
	u16 off;
	const char *name;
} gs101_csis_snap_regs[] = {
	{ SN_EBUF, EBUF_CTRL, "EBUF_CTRL" }, { SN_EBUF, EBUF_NUM_OF_CAMERAS, "EBUF_NUM" },
	{ SN_EBUF, EBUF_CTRL_EN(0), "EBUF0_EN" }, { SN_EBUF, EBUF_OUT_SYNC_CTRL(0), "EBUF0_SYNC" },
	{ SN_EBUF, EBUF_BUF_LEVEL_THRESHOLD(0), "EBUF0_THR" }, { SN_EBUF, EBUF_CHID0_SIZE(0), "EBUF0_SIZE" },
	{ SN_EBUF, EBUF_INT_SRC, "EBUF_INT_SRC" }, { SN_EBUF, EBUF_INT_MSK, "EBUF_INT_MSK" },
	{ SN_WDMA, DMA_CH_CTRL, "CTRL" }, { SN_WDMA, DMA_CH_FMT, "FMT" },
	{ SN_WDMA, DMA_CH_SKIP, "SKIP" }, { SN_WDMA, DMA_CH_SKIP_SEQ, "SKIP_SEQ" },
	{ SN_WDMA, DMA_CH_ADDR(0), "ADDR1" }, { SN_WDMA, DMA_CH_RESOL, "RESOL" },
	{ SN_WDMA, DMA_CH_STRIDE, "STRIDE" }, { SN_WDMA, DMA_CH_FCNTSEQ, "FCNTSEQ" },
	{ SN_WDMA, DMA_DATA_CTRL, "DATA_CTRL" }, { SN_WDMA, DMA_INT_SRC, "INT_SRC" },
	{ SN_WDMA, DMA_FRO_INT_FRAME_NUM, "FRO" },
	{ SN_DMA, DMA_CMN_CTRL, "CMN_CTRL" }, { SN_DMA, DMA_CMN_CLK_CTRL, "CMN_CLK" },
	{ SN_DMA, DMA_CMN_CFG_CSIS1, "CMN_CFG_CSIS1" }, { SN_DMA, DMA_CMN_QURGENT_EN, "CMN_QURGENT" },
	{ SN_SYSREG, SYSREG_CSIS_WDMA_IN(0), "SYS_WDMA_IN0" }, { SN_SYSREG, SYSREG_CSIS_EBUF_IN(0), "SYS_EBUF_IN0" },
	{ SN_SYSMMU, 0x0000, "MMU_CTRL" }, { SN_SYSMMU, 0x0060, "MMU_INT_STATUS" },
	{ SN_S2MPU, 0x0000, "S2MPU_CTRL0" }, { SN_S2MPU, 0x2000, "S2MPU_FAULT_STATUS" },
};
static_assert(ARRAY_SIZE(gs101_csis_snap_regs) ==
	      ARRAY_SIZE(((struct gs101_csis *)0)->mmu_snap));

/* Aufrufer hält c->lock, Domäne an */
void gs101_csis_mmu_snapshot(struct gs101_csis *c)
{
	void __iomem *base[] = {
		[SN_EBUF] = c->ebuf, [SN_WDMA] = c->dma + DMA_CSIS_WDMA(c->dma_inst),
		[SN_DMA] = c->dma, [SN_SYSREG] = c->sysreg,
		[SN_SYSMMU] = c->sysmmu, [SN_S2MPU] = c->s2mpu,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_csis_snap_regs); i++)
		c->mmu_snap[i] = readl(base[gs101_csis_snap_regs[i].region] +
				       gs101_csis_snap_regs[i].off);
}

static void __iomem *gs101_csis_wdma_base(struct gs101_csis *c)
{
	return c->dma + DMA_CSIS_WDMA(c->dma_inst);
}

/* Pufferadresse in alle Plätze und Zeiger übernehmen (UPDT_PTR_EN) */
static void gs101_csis_dma_load_ch(void __iomem *ch, dma_addr_t addr)
{
	unsigned int i;

	/* Alle Plätze auf den Puffer: ein Platzwechsel schreibt nie nach 0 */
	for (i = 0; i < DMA_CH_ADDRS; i++)
		writel(lower_32_bits(addr), ch + DMA_CH_ADDR(i));
	writel(gs101_csis_dma_ctrl(true), ch + DMA_CH_CTRL);
}

/* Bild auf Kanal 0, im Dauerbetrieb die PD-Zeilen dahinter auf Kanal 1 (K.6e) */
static void gs101_csis_dma_load(struct gs101_csis *c, void __iomem *b, dma_addr_t addr)
{
	gs101_csis_dma_load_ch(b, addr);
	if (c->pd_capture && c->dma_stream)
		gs101_csis_dma_load_ch(b + DMA_CH1, addr + c->pd_offset);
}

static void gs101_csis_dma_stop(struct gs101_csis *c, void __iomem *b)
{
	writel(gs101_csis_dma_ctrl(false), b + DMA_CH_CTRL);
	writel(gs101_csis_dma_ctrl(false), b + DMA_CH1 + DMA_CH_CTRL);
}

static irqreturn_t gs101_csis_dma_irq(int irq, void *data)
{
	struct gs101_csis *c = data;
	void __iomem *b = gs101_csis_wdma_base(c);
	bool storm = false;
	unsigned long bits;
	unsigned int n;
	u32 src;

	src = readl(b + DMA_INT_SRC);
	if (!src)
		return IRQ_NONE;
	writel(src, b + DMA_INT_SRC);			/* W1C */

	spin_lock(&c->cnt_lock);
	c->dma_irqs++;
	bits = src;
	for_each_set_bit(n, &bits, 32)
		c->dma_bits[n]++;
	if (time_after(jiffies, c->dma_win_start + HZ)) {
		c->dma_win_start = jiffies;
		c->dma_win_irqs = 0;
	}
	if (++c->dma_win_irqs > GS101_CSIS_DMA_STORM && !c->dma_storm) {
		c->dma_storm = true;
		storm = true;
		/* Ohne IRQ gäbe es kein FRAME_END-Stopp mehr: Kanäle sofort aus */
		gs101_csis_dma_stop(c, b);
		writel(0, b + DMA_INT_MSK);
		disable_irq_nosync(irq);
	}
	spin_unlock(&c->cnt_lock);

	/* Sonst lädt der nächste Bildanfang und schaltet die Kanäle wieder ein (M2) */
	if (storm)
		gs101_csis_dma_fault(c);

	/*
	 * Dauerbetrieb (Videoknoten): Die Adresse lädt der Link-IRQ beim
	 * Bildanfang (gs101_csis_video_frame_start). FRAME_START0 steht bei
	 * jedem FRAME_END mit an (r136) – offenbar übernimmt die WDMA dann die
	 * Adresse für das nächste Bild (r139); hier nur zählen.
	 */
	if (READ_ONCE(c->dma_stream))
		return IRQ_HANDLED;
	if (src & DMA_INT_FRAME_END1)
		writel(gs101_csis_dma_ctrl(false), b + DMA_CH1 + DMA_CH_CTRL);
	if (src & DMA_INT_FRAME_END0) {
		/* Einzelbild: Kanal sofort aus, sonst überschreibt das nächste Bild */
		writel(gs101_csis_dma_ctrl(false), b + DMA_CH_CTRL);
		complete(&c->dma_done);
	}
	return IRQ_HANDLED;
}

/* Fehler- und Bildgrenzen-IRQs für den Dauerbetrieb (ohne LINE_END) */
#define GS101_CSIS_DMA_STREAM_IRQS	(DMA_INT_FRAME_START0 | DMA_INT_FRAME_END0 | \
					 BIT(12) | BIT(14) | BIT(15) | BIT(20) | BIT(24))

/* Aufrufer hält c->lock, Domäne an. Kanal einrichten und scharf schalten. */
static int gs101_csis_dma_program(struct gs101_csis *c, u32 width, u32 height,
				  dma_addr_t addr)
{
	unsigned int inst = READ_ONCE(wdma);	/* einmal lesen (Review K.3 M1) */
	u32 stride = gs101_csis_dma_stride(width);
	struct gs101_csis_wr route[2];
	void __iomem *b;
	unsigned long flags;
	int i, n, ret;

	n = gs101_csis_route(route, ARRAY_SIZE(route), c->stream_link,
			     c->stream_ebuf, inst);
	if (n < 0)
		return n;

	c->dma_inst = inst;
	b = gs101_csis_wdma_base(c);
	for (i = 0; i < ARRAY_SIZE(gs101_csis_dma_dump); i++)
		c->dma_reset[i] = readl(b + gs101_csis_dma_dump[i]);
	c->frame_stride = stride;
	c->frame_width = width;
	c->frame_height = height;

	spin_lock_irqsave(&c->cnt_lock, flags);
	c->dma_irqs = 0;
	memset(c->dma_bits, 0, sizeof(c->dma_bits));
	c->dma_win_start = jiffies;
	c->dma_win_irqs = 0;
	c->dma_storm = false;
	spin_unlock_irqrestore(&c->cnt_lock, flags);
	reinit_completion(&c->dma_done);
	c->dma_fault = false;

	/* Grundzustand wie die HAL ohne Bandbreitenvorgabe (csi_wdma.cc) */
	writel(0, b + DMA_DATA_CTRL);
	writel(0, b + DMA_SBWC_CTRL);
	for (i = 0; i < 3; i++)
		writel(0, b + DMA_BW_LIMIT(i));
	writel(stride, b + DMA_CH_STRIDE);
	/* skip/skip_seq wie die HAL für einen Puffer (csi_wdma.cc) */
	writel(DMA_CH_SKIP_EN, b + DMA_CH_SKIP);
	writel(DMA_CH_SKIP_SEQ_ONE, b + DMA_CH_SKIP_SEQ);
	writel(DMA_FMT_RAW10, b + DMA_CH_FMT);
	/* Breite, nicht Zeilen (PN9-Test r133); [29:16] lässt die HAL 0 */
	writel(width | FIELD_PREP(GENMASK(29, 16), dbg_resol_h), b + DMA_CH_RESOL);
	writel(BIT(0), b + DMA_CH_FCNTSEQ);
	if (c->pd_w) {
		/* HAL-Grundzustand mit PD auf Kanal 1: Format und Breite immer (K.6e) */
		writel(DMA_FMT_RAW10, b + DMA_CH1 + DMA_CH_FMT);
		writel(c->pd_w, b + DMA_CH1 + DMA_CH_RESOL);
	}
	if (c->pd_capture) {
		writel(c->pd_stride, b + DMA_CH1 + DMA_CH_STRIDE);
		writel(DMA_CH_SKIP_EN, b + DMA_CH1 + DMA_CH_SKIP);
		writel(DMA_CH_SKIP_SEQ_ONE, b + DMA_CH1 + DMA_CH_SKIP_SEQ);
		writel(BIT(0), b + DMA_CH1 + DMA_CH_FCNTSEQ);
	}
	writel(c->dma_stream ? GS101_CSIS_DMA_STREAM_IRQS : ~0u, b + DMA_INT_MSK);
	writel(~0u, b + DMA_INT_SRC);
	for (i = 0; i < n; i++)
		writel(route[i].val, c->sysreg + route[i].off);

	ret = request_irq(c->irq_dma[c->dma_inst], gs101_csis_dma_irq, 0,
			  dev_name(c->dev), c);
	if (ret)
		return ret;
	gs101_csis_dma_load(c, b, addr);
	if (c->pd_capture && !c->dma_stream)
		gs101_csis_dma_load_ch(b + DMA_CH1, c->pdbuf_dma);
	c->dma_armed = true;
	return 0;
}

/* Einzelbild in den debugfs-Puffer. Aufrufer hält c->lock, Domäne an. */
int gs101_csis_dma_arm(struct gs101_csis *c, u32 width, u32 height)
{
	size_t fsize = (size_t)gs101_csis_dma_stride(width) * height;

	if (!c->buf) {
		c->buf = dmam_alloc_coherent(c->dev, GS101_CSIS_BUF_SIZE, &c->buf_dma,
					     GFP_KERNEL);
		if (!c->buf)
			return -ENOMEM;
		c->blob.data = c->buf;
	}
	if (fsize > GS101_CSIS_BUF_SIZE)
		return -EINVAL;
	if (c->pd_capture) {
		size_t pdsize = (size_t)c->pd_stride * c->pd_h;

		if (pdsize > SZ_4M)
			return -EINVAL;
		if (!c->pdbuf) {
			c->pdbuf = dmam_alloc_coherent(c->dev, SZ_4M, &c->pdbuf_dma, GFP_KERNEL);
			if (!c->pdbuf)
				return -ENOMEM;
			c->pdblob.data = c->pdbuf;
		}
		memset(c->pdbuf, 0, SZ_4M);
		c->pdblob.size = 0;
	}
	memset(c->buf, 0, fsize);
	memset(c->buf + fsize, GS101_CSIS_CANARY, GS101_CSIS_BUF_SIZE - fsize);
	c->blob.size = 0;
	c->dma_stream = false;
	return gs101_csis_dma_program(c, width, height, c->buf_dma);
}

/* Dauerbetrieb in vb2-Puffer ab addr. Aufrufer hält c->lock, Domäne an. */
int gs101_csis_dma_arm_stream(struct gs101_csis *c, u32 width, u32 height, dma_addr_t addr)
{
	c->dma_stream = true;
	return gs101_csis_dma_program(c, width, height, addr);
}

/*
 * Aufrufer hält c->lock, Domäne an. Kanal aus, ein Bild abwarten (ein
 * laufender Burst darf nicht in einen Puffer gehen, der danach frei ist).
 */
void gs101_csis_dma_disarm(struct gs101_csis *c)
{
	void __iomem *b;
	unsigned long flags;

	if (!c->dma_armed)
		return;
	b = gs101_csis_wdma_base(c);
	/* Unter buf_lock: Der Link-IRQ lädt danach nichts mehr (schaltet nicht wieder ein) */
	spin_lock_irqsave(&c->buf_lock, flags);
	c->dma_stream = false;
	gs101_csis_dma_stop(c, b);
	spin_unlock_irqrestore(&c->buf_lock, flags);
	writel(0, b + DMA_INT_MSK);
	msleep(50);					/* > 1 Bild bei 30 fps */
	free_irq(c->irq_dma[c->dma_inst], c);
	c->dma_armed = false;
}

/* Aus dem Link-IRQ beim Bildanfang, Aufrufer hält buf_lock: Puffer fürs nächste Bild */
void gs101_csis_dma_next(struct gs101_csis *c, dma_addr_t addr)
{
	gs101_csis_dma_load(c, gs101_csis_wdma_base(c), addr);
}

/*
 * Aus dem Link-IRQ bei einem Bildfehler oder dem DMA-IRQ bei einem Sturm:
 * Kanal sofort aus, vb2 meldet den Fehler. Bis zum Stopp schreibt die DMA
 * nichts mehr. Unter buf_lock, damit ein gleichzeitiger Bildanfang auf einem
 * anderen Kern nicht wieder einschaltet.
 */
void gs101_csis_dma_fault(struct gs101_csis *c)
{
	unsigned long flags;

	spin_lock_irqsave(&c->buf_lock, flags);
	if (!c->dma_armed || !c->dma_stream || c->dma_fault) {
		spin_unlock_irqrestore(&c->buf_lock, flags);
		return;
	}
	gs101_csis_dma_stop(c, gs101_csis_wdma_base(c));
	c->dma_fault = true;
	spin_unlock_irqrestore(&c->buf_lock, flags);

	vb2_queue_error(&c->queue);
	dev_err(c->dev, "Bildfehler oder Interrupt-Sturm: DMA angehalten\n");
}

/*
 * Nach disarm (DMA steht): hat die DMA hinter das Bild geschrieben? Ohne
 * Zeilengrenze im WDMA wäre das ein Überlauf in fremden Speicher, sobald
 * der Puffer knapp bemessen ist (Review K.3 I1).
 */
void gs101_csis_dma_check_canary(struct gs101_csis *c)
{
	size_t fsize = (size_t)c->frame_stride * c->frame_height;
	u8 *bad;

	if (!c->buf || fsize >= GS101_CSIS_BUF_SIZE)
		return;
	bad = memchr_inv(c->buf + fsize, GS101_CSIS_CANARY, GS101_CSIS_BUF_SIZE - fsize);
	c->canary_off = bad ? bad - (u8 *)c->buf : 0;
	if (bad)
		dev_err(c->dev, "WDMA schrieb hinter das Bild: ab Byte %zu (Bild %zu Byte)\n",
			c->canary_off, fsize);
}

void gs101_csis_show_dma_counters(struct gs101_csis *c, struct seq_file *s)
{
	unsigned long flags;
	unsigned int n;

	mutex_lock(&c->lock);
	seq_printf(s, "Link %u -> EBUF %u -> WDMA %u, Puffer %pad, %ux%u, Stride %u, Bild %zu Byte%s%s\n",
		   c->stream_link, c->stream_ebuf, c->dma_inst, &c->buf_dma,
		   c->frame_width, c->frame_height, c->frame_stride, c->blob.size,
		   c->blob.size && !c->frame_complete ? " (unvollständig)" : "",
		   c->dma_armed ? ", scharf" : "");
	if (c->canary_off)
		seq_printf(s, "ÜBERLAUF: Schreibzugriff hinter dem Bild ab Byte %zu\n", c->canary_off);
	else
		seq_puts(s, "Kanarienbereich hinter dem Bild unverändert\n");
	seq_puts(s, "Reset-Werte:");
	for (n = 0; n < ARRAY_SIZE(gs101_csis_dma_dump); n++)
		seq_printf(s, " +0x%03x=0x%08x", gs101_csis_dma_dump[n], c->dma_reset[n]);
	seq_putc(s, '\n');
	seq_puts(s, "Nach der Aufnahme:");
	for (n = 0; n < ARRAY_SIZE(gs101_csis_snap_regs); n++)
		seq_printf(s, " %s=0x%08x", gs101_csis_snap_regs[n].name, c->mmu_snap[n]);
	seq_putc(s, '\n');
	spin_lock_irqsave(&c->cnt_lock, flags);
	seq_printf(s, "DMA-IRQs %llu%s\n", c->dma_irqs,
		   c->dma_storm ? " (Sturm: gesperrt)" : "");
	for (n = 0; n < 32; n++)
		if (c->dma_bits[n])
			seq_printf(s, "DMA %-22s %llu\n",
				   gs101_csis_dma_int_name[n] ?: "?", c->dma_bits[n]);
	spin_unlock_irqrestore(&c->cnt_lock, flags);
	mutex_unlock(&c->lock);
}

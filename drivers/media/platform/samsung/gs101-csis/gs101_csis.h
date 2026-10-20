/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CSIS-Empfänger des gs101 (Kamera K.2): gemeinsame Struktur.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __GS101_CSIS_H__
#define __GS101_CSIS_H__

#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#include "gs101_csis_regs.h"

struct clk;
struct dentry;
struct device;
struct regmap;
struct seq_file;

enum {
	GS101_CSIS_PAD_SINK,
	GS101_CSIS_PAD_SOURCE,
	GS101_CSIS_PADS,
};

struct gs101_csis {
	struct device *dev;
	void __iomem *link[GS101_CSIS_LINKS];	/* je 0x1000 */
	void __iomem *phy;			/* CSIS-PHY-Block, 0x10000 */
	void __iomem *sysreg;			/* SYSREG_CSIS, 0x1000 */
	void __iomem *ebuf;			/* CSIS-EBUF, 0x100 (K.3) */
	void __iomem *dma;			/* CSIS-DMA, 0x10000 (K.3) */
	void __iomem *cmu;			/* CMU_CSIS, 0x2000 (K.3) */
	void __iomem *sysmmu;			/* SYSMMU_CSIS0, nur lesen */
	void __iomem *s2mpu;			/* S2MPU_CSIS0, nur lesen */
	size_t canary_off;			/* 0 = Kanarienbereich unverändert */
	u32 mmu_snap[29];			/* nach der Aufnahme gelesen */
	u32 cmu_mux_seen;			/* BUS_USER beim letzten Einschalten */
	struct regmap *pmu;			/* PHY-Isolation über SMC */
	struct clk *bus_clk;			/* CMU_TOP CSIS_BUS */
	int irq[GS101_CSIS_LINKS];
	unsigned int link_id;			/* benutzter Link */

	struct mutex lock;			/* Domäne, Stream, debugfs */
	unsigned int pwr_refs;			/* > 0: Domäne an, Register zugänglich */
	bool dbg_power;				/* Referenz von debugfs „power" */
	struct dentry *dbg;

	/* V4L2/Media (Task 3) */
	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_subdev sd;
	struct media_pad pads[GS101_CSIS_PADS];	/* Senke Sensor, Quelle Video */
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;		/* NULL: kein Sensor gebunden */
	unsigned int dt_lanes;			/* data-lanes aus dem DT, 0 = unbekannt */

	/* Stream (Task 3) */
	bool streaming;
	unsigned int stream_link;
	unsigned int stream_lanes;
	unsigned int stream_ebuf;	/* EBUF-Kanal des Streams */
	u32 stream_mbps, stream_settle;

	/* Zähler, im Interrupt geschrieben */
	spinlock_t cnt_lock;
	u64 fs, fe, irqs;
	u64 src0_bits[32], src1_bits[32];
	unsigned long win_start;		/* Sturmerkennung: Fenster 1 s */
	u32 win_irqs;
	bool storm;
	bool storm_all;			/* zweite Stufe: Interrupt gesperrt */

	struct notifier_block pm_nb;		/* Stream vor System-Suspend stoppen */

	/* CSIS-WDMA, Einzelbild (K.3) */
	int irq_dma[GS101_CSIS_WDMAS];
	void *buf;				/* kohärent, 16 MiB, < 4 GiB */
	dma_addr_t buf_dma;
	struct debugfs_blob_wrapper blob;	/* debugfs „frame" */
	struct completion dma_done;
	bool capture_req, dma_armed, dma_storm, frame_complete;
	unsigned int dma_inst;
	u32 frame_stride, frame_width, frame_height;
	u64 dma_irqs, dma_bits[32];
	u32 dma_reset[6];		/* Reset-Werte vor dem Scharfschalten */
	unsigned long dma_win_start;
	u32 dma_win_irqs;
};

int gs101_csis_power(struct gs101_csis *c, bool on);
bool gs101_csis_powered(struct gs101_csis *c);

/* Modulparameter „link“ (gs101_csis_drv.c), zur Laufzeit änderbar */
extern unsigned int gs101_csis_link_param;

/* gs101_csis_stream.c */
int gs101_csis_stream(struct gs101_csis *c, bool on);	/* nimmt c->lock */
void gs101_csis_reset_counters(struct gs101_csis *c);
void gs101_csis_show_counters(struct gs101_csis *c, struct seq_file *s);
int gs101_csis_reg_write(struct gs101_csis *c, u32 off, u32 val);
int gs101_csis_capture(struct gs101_csis *c);
void gs101_csis_attach_sensor(struct gs101_csis *c, struct v4l2_subdev *sd);
void gs101_csis_detach_sensor(struct gs101_csis *c);

/* gs101_csis_video.c */
int gs101_csis_subdev_init(struct gs101_csis *c);
void gs101_csis_subdev_cleanup(struct gs101_csis *c);

/* gs101_csis_dma.c – Aufrufer hält c->lock */
int gs101_csis_dma_arm(struct gs101_csis *c, u32 width, u32 height);
void gs101_csis_dma_disarm(struct gs101_csis *c);
void gs101_csis_mmu_snapshot(struct gs101_csis *c);
void gs101_csis_dma_check_canary(struct gs101_csis *c);
void gs101_csis_show_dma_counters(struct gs101_csis *c, struct seq_file *s);

#endif /* __GS101_CSIS_H__ */

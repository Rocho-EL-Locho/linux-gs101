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
#include <media/videobuf2-v4l2.h>

#include "gs101_csis_hw.h"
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

/*
 * Ein Sensor am CSIS (K.6): DT-Port = CSIS-Link, Lanes aus dem Endpunkt.
 * Alle Sensoren hängen an derselben Senke; der aktivierte Link wählt den
 * Sensor (Android nutzt die Kameras nacheinander).
 */
struct gs101_csis_input {
	struct v4l2_subdev *sd;
	unsigned int link;
	unsigned int lanes;	/* bei C-PHY: Trios */
	bool cphy;
};

struct gs101_csis_asc {
	struct v4l2_async_connection asc;
	unsigned int link;
	unsigned int lanes;
	bool cphy;
};

struct gs101_csis_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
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
	struct clk *bus_mux, *bus_div;		/* Stufenwahl, NULL: fester Takt */
	struct clk *bus_parent[8];		/* Mux-Eingänge der CAM-Stufen */
	struct clk *dvfs;			/* ACPM-DVFS-Domäne CAM, NULL: Mux/Teiler von Hand */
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
	struct v4l2_subdev *sensor;		/* aktiver Sensor, NULL: keiner */
	unsigned int dt_lanes;			/* data-lanes des aktiven Sensors */
	bool dt_cphy;				/* aktiver Sensor sendet C-PHY */
	struct gs101_csis_input inputs[GS101_CSIS_LINKS];
	unsigned int n_inputs;

	/* Stream (Task 3) */
	bool streaming;
	unsigned int stream_link;
	unsigned int stream_lanes;
	bool stream_cphy;
	unsigned int stream_ebuf;	/* EBUF-Kanal des Streams */
	u32 stream_mbps, stream_settle;
	u32 stream_bus_khz;		/* CAM-Stufe des CSIS-Bustakts */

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
	bool dma_stream;			/* WDMA im Dauerbetrieb (Videoknoten) */
	bool dma_fault;				/* nach Bildfehler angehalten (buf_lock) */
	bool sleeping;				/* Suspend läuft, keinen Strom starten (lock) */

	/* K.4 Videoknoten (gs101_csis_video.c) */
	struct video_device vdev;
	struct media_pad vpad;
	struct vb2_queue queue;
	struct mutex vlock;			/* vb2- und ioctl-Sperre */
	struct v4l2_pix_format vfmt;
	struct media_pipeline pipe;
	spinlock_t buf_lock;			/* buf_list, ring, Bildzähler, dma_stream */
	struct list_head buf_list;
	struct gs101_csis_ring ring;		/* struct gs101_csis_buffer * */
	u32 sequence;
	u64 frames_done, frames_dropped;
	bool video_on;				/* vb2 streamt (auch während Suspend) */
	struct v4l2_mbus_framefmt video_mfmt;
	unsigned int dma_inst;
	u32 frame_stride, frame_width, frame_height;

	/* K.6e: PD-Daten des Sensors (GN1) auf Link-/EBUF-/DMA-Kanal 1 */
	u32 vfmt_pd_w, vfmt_pd_h;		/* im Videoformat eingeplant */
	u32 pd_w, pd_h, pd_stride;		/* laufender Stream, 0 = ohne PD */
	u32 pd_offset;				/* PD im Videopuffer ab hier */
	bool pd_capture;			/* DMA-Kanal 1 schreibt mit */
	void *pdbuf;				/* debugfs-Einzelbild, kohärent */
	dma_addr_t pdbuf_dma;
	struct debugfs_blob_wrapper pdblob;	/* debugfs „pdframe" */
	u64 dma_irqs, dma_bits[32];
	u32 dma_reset[6];		/* Reset-Werte vor dem Scharfschalten */
	unsigned long dma_win_start;
	u32 dma_win_irqs;
};

int gs101_csis_power(struct gs101_csis *c, bool on);
void gs101_csis_sensor_pd(struct gs101_csis *c, u32 width, u32 height, u32 *pd_w, u32 *pd_h);
bool gs101_csis_powered(struct gs101_csis *c);

/* Modulparameter „link“ (gs101_csis_drv.c), zur Laufzeit änderbar */
extern unsigned int gs101_csis_link_param;

/* gs101_csis_stream.c */
int gs101_csis_stream(struct gs101_csis *c, bool on);	/* nimmt c->lock */
void gs101_csis_reset_counters(struct gs101_csis *c);
void gs101_csis_show_counters(struct gs101_csis *c, struct seq_file *s);
int gs101_csis_reg_write(struct gs101_csis *c, u32 off, u32 val);
int gs101_csis_capture(struct gs101_csis *c);
int gs101_csis_stream_video(struct gs101_csis *c, const struct v4l2_mbus_framefmt *mf);
void gs101_csis_sleep(struct gs101_csis *c);
void gs101_csis_video_resume(struct gs101_csis *c);
void gs101_csis_attach_sensor(struct gs101_csis *c, struct v4l2_subdev *sd,
			      unsigned int link, unsigned int lanes, bool cphy);
void gs101_csis_detach_sensor(struct gs101_csis *c, struct v4l2_subdev *sd);
int gs101_csis_select_sensor(struct gs101_csis *c, struct v4l2_subdev *sd, bool on);

/* gs101_csis_video.c */
int gs101_csis_subdev_init(struct gs101_csis *c);
void gs101_csis_subdev_cleanup(struct gs101_csis *c);
int gs101_csis_video_register(struct gs101_csis *c);
void gs101_csis_video_unregister(struct gs101_csis *c);
dma_addr_t gs101_csis_video_arm_addr(struct gs101_csis *c);
void gs101_csis_video_frame_start(struct gs101_csis *c, u64 ts);
void gs101_csis_show_video_counters(struct gs101_csis *c, struct seq_file *s);

/* gs101_csis_dma.c – Aufrufer hält c->lock */
int gs101_csis_dma_arm(struct gs101_csis *c, u32 width, u32 height);
int gs101_csis_dma_arm_stream(struct gs101_csis *c, u32 width, u32 height, dma_addr_t addr);
void gs101_csis_dma_disarm(struct gs101_csis *c);
void gs101_csis_mmu_snapshot(struct gs101_csis *c);
void gs101_csis_dma_check_canary(struct gs101_csis *c);
void gs101_csis_dma_fault(struct gs101_csis *c);
void gs101_csis_dma_next(struct gs101_csis *c, dma_addr_t addr);	/* hält buf_lock */
void gs101_csis_show_dma_counters(struct gs101_csis *c, struct seq_file *s);

#endif /* __GS101_CSIS_H__ */

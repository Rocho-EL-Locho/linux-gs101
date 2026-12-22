/* SPDX-License-Identifier: GPL-2.0-only */
/* Samsung MFC v14 video codec of the Google Tensor gs101 */
#ifndef __GS101_MFC_H
#define __GS101_MFC_H

#include <linux/completion.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#define MFC_MAX_BUFFERS		32
#define MFC_RATE_PICTURES	15
#define MFC_MIN_WIDTH		16
#define MFC_MIN_HEIGHT		16
#define MFC_MAX_WIDTH		4096
#define MFC_MAX_HEIGHT		4096

struct clk;
struct iommu_domain;
struct mfc_ctx;

struct mfc_mem {
	void *vaddr;		/* only with a kernel mapping */
	void *cookie;
	dma_addr_t daddr;
	size_t size;
	unsigned long attrs;
};

struct mfc_dev {
	struct device *dev;
	void __iomem *regs;
	struct clk *clk;
	int irq;

	struct v4l2_device v4l2_dev;
	struct video_device vdev_dec;
	struct video_device vdev_enc;
	struct v4l2_m2m_dev *m2m;
	struct mutex vlock;		/* ioctls outside of the buffer queues */
	struct workqueue_struct *wq;

	/* serialises firmware commands; protects everything below */
	struct mutex hw_lock;
	struct completion done;
	u32 reason;			/* reply of the last command */
	u32 err;

	struct iommu_domain *domain;	/* firmware is mapped at a fixed address */
	struct mfc_mem fw;
	struct mfc_mem common;
	bool running;			/* firmware runs and takes commands */
	bool asleep;			/* state saved by the SLEEP command */
	unsigned int instances;
	unsigned int epoch;		/* incremented when all instances are lost */
	u32 fw_version;

	struct list_head ctxs;		/* open files, for the clock choice */
	unsigned long rate;		/* Hz */
	unsigned long mif;		/* kHz */
};

enum mfc_state {
	MFC_ST_FREE,		/* no firmware instance */
	MFC_ST_HEADER,		/* waiting for a stream header */
	MFC_ST_PARSED,		/* header known, waiting for CAPTURE buffers */
	MFC_ST_RUNNING,
	MFC_ST_FLUSH,		/* new resolution: fetching the remaining pictures */
};

struct mfc_codec {
	u32 fourcc;
	u32 id;			/* MFC_CODEC_* */
	u32 ctx_size;
	u32 min_size;		/* of a picture, encoder only */
	unsigned int load;	/* throughput compared with H.264/HEVC, percent */
	bool mv;		/* needs motion vector buffers */
	bool not_coded;		/* pictures may be marked as not coded */
	bool ten_bit;
};

struct mfc_ops {
	const char *name;
	bool encoder;
	bool (*ready)(struct mfc_ctx *ctx);	/* under the job lock of mem2mem */
	int (*run)(struct mfc_ctx *ctx);	/* one step, under hw_lock */
	/* throughput compared with 8 bit H.264, percent */
	unsigned int (*load)(struct mfc_ctx *ctx);
};

struct mfc_ctx {
	struct v4l2_fh fh;
	struct mfc_dev *mdev;
	const struct mfc_ops *ops;
	struct list_head list;		/* mdev->ctxs */
	/*
	 * Buffer queues, and changes of what they are set up for. Taken after
	 * vlock and before hw_lock.
	 */
	struct mutex lock;
	struct work_struct work;
	struct v4l2_ctrl_handler hdl;
	struct v4l2_ctrl *ctrl_min_bufs;	/* of the raw pictures */
	struct v4l2_ctrl *ctrl_delay;
	struct v4l2_ctrl *ctrl_delay_en;

	/* firmware instance, under mdev->hw_lock */
	const struct mfc_codec *inst_codec;
	bool inst_open;
	u32 inst;
	unsigned int epoch;
	struct mfc_mem inst_mem;
	struct mfc_mem codec_mem;
	struct mfc_mem mv_mem;

	/*
	 * Changed by the running job, or by the queue operations while no job
	 * of this context can run.
	 */
	enum mfc_state state;
	u64 used;			/* pictures the firmware still refers to */
	/* number + 1 of each CAPTURE buffer towards the firmware, 0: none yet */
	u8 dpb_num[MFC_MAX_BUFFERS];
	u8 num_dpb;
	u32 consumed;			/* bytes of the current OUTPUT buffer */
	bool wait_capture;		/* CAPTURE queue has to be set up anew */
	bool last_pending;		/* owe the client an empty LAST buffer */
	bool capture_on;		/* CAPTURE queue is streaming */
	u32 buf_width;			/* the CAPTURE buffers are meant for this */
	u32 buf_size;
	bool buf_ten_bit;
	bool stopped;			/* drained, waiting for START */
	u32 sequence;
	u32 src_sequence;

	/* drain request of the client */
	spinlock_t drain_lock;
	bool drain;
	bool drain_now;			/* last buffer before STOP is decoded */
	struct vb2_v4l2_buffer *last_src;

	/* formats */
	const struct mfc_codec *codec;
	u32 src_size;
	u32 width;			/* coded size */
	u32 height;
	bool ten_bit;
	u32 stride;
	u32 plane_size[2];
	struct v4l2_rect crop;
	enum v4l2_colorspace colorspace;
	enum v4l2_xfer_func xfer;
	enum v4l2_ycbcr_encoding ycbcr;
	enum v4l2_quantization quant;

	/* needs of the stream */
	u32 min_dpb;
	u32 num_mv;
	u32 scratch_size;

	/* of the last OUTPUT time stamps and stream sizes, for the clocks */
	u64 ts[MFC_RATE_PICTURES];
	u32 bytes[MFC_RATE_PICTURES];
	unsigned int num_ts;
	unsigned int num_bytes;
	unsigned int fps;		/* 0: not known yet */
	bool active;
};

static inline struct mfc_ctx *file_to_mfc(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mfc_ctx, fh);
}

static inline u32 mfc_read(struct mfc_dev *mdev, u32 reg)
{
	return readl(mdev->regs + reg);
}

static inline void mfc_write(struct mfc_dev *mdev, u32 reg, u32 val)
{
	writel(val, mdev->regs + reg);
}

int mfc_mem_alloc(struct mfc_dev *mdev, struct mfc_mem *mem, size_t size, bool map);
void mfc_mem_free(struct mfc_dev *mdev, struct mfc_mem *mem);

int mfc_hw_get(struct mfc_dev *mdev);
void mfc_hw_put(struct mfc_dev *mdev);
void mfc_hw_lost(struct mfc_dev *mdev, const char *why);
int mfc_cmd(struct mfc_dev *mdev, u32 cmd);
void mfc_clocks_update(struct mfc_dev *mdev);

int mfc_inst_open(struct mfc_ctx *ctx);
void mfc_inst_close(struct mfc_ctx *ctx);

static inline struct vb2_queue *mfc_src_vq(struct mfc_ctx *ctx)
{
	return v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
}

static inline struct vb2_queue *mfc_dst_vq(struct mfc_ctx *ctx)
{
	return v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
}

struct vb2_v4l2_buffer *mfc_src_take(struct mfc_ctx *ctx);
void mfc_send_last(struct mfc_ctx *ctx);
void mfc_drain_start(struct mfc_ctx *ctx);
void mfc_drain_cancel(struct mfc_ctx *ctx);
void mfc_drained(struct mfc_ctx *ctx);
void mfc_restart(struct mfc_ctx *ctx);
void mfc_measure_rate(struct mfc_ctx *ctx, u64 ts);
void mfc_measure_size(struct mfc_ctx *ctx, u32 bytes);
void mfc_rate_reset(struct mfc_ctx *ctx);
void mfc_ctx_activate(struct mfc_ctx *ctx, bool active);
int mfc_ctx_init(struct mfc_ctx *ctx, struct mfc_dev *mdev, struct file *file,
		 const struct mfc_ops *ops,
		 int (*init_ctrls)(struct mfc_ctx *ctx),
		 int (*init_queues)(void *priv, struct vb2_queue *src, struct vb2_queue *dst));
void mfc_ctx_release(struct mfc_ctx *ctx, struct file *file);
int mfc_video_register(struct mfc_dev *mdev, struct video_device *vdev, const char *name,
		       const struct v4l2_file_operations *fops,
		       const struct v4l2_ioctl_ops *ioctl_ops);

int mfc_dec_register(struct mfc_dev *mdev);
int mfc_enc_register(struct mfc_dev *mdev);

#endif

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Stateful V4L2 decoder of the gs101 MFC driver
 *
 * Every OUTPUT buffer holds one access unit. The firmware parses the stream
 * itself and asks for a free picture buffer with every frame ("dynamic DPB"):
 * CAPTURE buffers stay in the ready queue until the firmware reports them for
 * display, and a flag register tells which of them it still needs as a
 * reference. A buffer may thus be given to the client while it is still a
 * reference; it is only written again once its flag is gone.
 *
 * Register programming and result handling follow the exynos MFC driver of the
 * Android kernel, Copyright (c) 2016-2020 Samsung Electronics Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-rect.h>
#include <media/videobuf2-dma-contig.h>

#include "gs101-mfc.h"
#include "gs101-mfc-regs.h"

#define MFC_STREAM_ALIGN	512
#define MFC_STUFF_BYTES		4
#define MFC_VP9_STATIC_SIZE	20480
#define MFC_CTX_SIZE_LARGE	0x200000
#define MFC_CTX_SIZE		0xf000
#define MFC_FRAME_TIMEOUT	200000000	/* codec clock cycles */
#define MFC_SRC_SIZE_MIN	SZ_64K
#define MFC_SRC_SIZE_MAX	SZ_16M

static const struct mfc_codec mfc_dec_codecs[] = {
	/*
	 * The first one is the default. GStreamer looks up the raw formats
	 * before it chooses a codec, so this has to be one with 10 bit.
	 */
	{ .fourcc = V4L2_PIX_FMT_HEVC, .id = MFC_CODEC_HEVC_DEC,
	  .ctx_size = MFC_CTX_SIZE_LARGE, .load = 100, .mv = true, .ten_bit = true },
	{ .fourcc = V4L2_PIX_FMT_H264, .id = MFC_CODEC_H264_DEC,
	  .ctx_size = MFC_CTX_SIZE_LARGE, .load = 100, .mv = true },
	{ .fourcc = V4L2_PIX_FMT_VP9, .id = MFC_CODEC_VP9_DEC,
	  .ctx_size = MFC_CTX_SIZE, .load = 100, .not_coded = true, .ten_bit = true },
	{ .fourcc = V4L2_PIX_FMT_VP8, .id = MFC_CODEC_VP8_DEC,
	  .ctx_size = MFC_CTX_SIZE, .load = 100 },
	{ .fourcc = V4L2_PIX_FMT_MPEG2, .id = MFC_CODEC_MPEG2_DEC,
	  .ctx_size = MFC_CTX_SIZE, .load = 25 },
	{ .fourcc = V4L2_PIX_FMT_MPEG4, .id = MFC_CODEC_MPEG4_DEC,
	  .ctx_size = MFC_CTX_SIZE, .load = 25, .not_coded = true },
	{ .fourcc = V4L2_PIX_FMT_H263, .id = MFC_CODEC_H263_DEC,
	  .ctx_size = MFC_CTX_SIZE, .load = 25 },
};

static const struct mfc_codec *mfc_dec_find(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mfc_dec_codecs); i++)
		if (mfc_dec_codecs[i].fourcc == fourcc)
			return &mfc_dec_codecs[i];
	return NULL;
}

/* ---- sizes ---- */

/* Like Android's NV12N/P010 layout: stride of 64 pixels, height in macroblocks */
static u32 mfc_dec_stride(u32 width, bool ten_bit)
{
	return ALIGN(width, 64) * (ten_bit ? 2 : 1);
}

static void mfc_dec_calc_format(struct mfc_ctx *ctx)
{
	ctx->stride = mfc_dec_stride(ctx->width, ctx->ten_bit);
	ctx->plane_size[0] = ctx->stride * ALIGN(ctx->height, 16);
	ctx->plane_size[1] = ctx->plane_size[0] / 2;
}

static u32 mfc_dec_image_size(struct mfc_ctx *ctx)
{
	return ctx->plane_size[0] + ctx->plane_size[1];
}

static u32 mfc_dec_mv_size(struct mfc_ctx *ctx)
{
	u32 w = ctx->width, h = ctx->height;

	if (ctx->codec->id == MFC_CODEC_H264_DEC)
		return ALIGN(DIV_ROUND_UP(w, 16) * ALIGN(DIV_ROUND_UP(h, 16), 2) * 64 +
			     1024, 32);
	return ALIGN(DIV_ROUND_UP(w, 64) * DIV_ROUND_UP(h, 64) * 256 + 512, 32);
}

/* ---- queues ---- */

static struct vb2_queue *mfc_src_vq(struct mfc_ctx *ctx)
{
	return v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
}

static struct vb2_queue *mfc_dst_vq(struct mfc_ctx *ctx)
{
	return v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
}

/* A queued buffer that is no reference picture */
static struct vb2_v4l2_buffer *mfc_dec_pick(struct mfc_ctx *ctx)
{
	struct v4l2_m2m_queue_ctx *q = &ctx->fh.m2m_ctx->cap_q_ctx;
	struct vb2_v4l2_buffer *found = NULL, *any = NULL;
	u32 size = mfc_dec_image_size(ctx);
	struct v4l2_m2m_buffer *buf;
	unsigned long flags;

	spin_lock_irqsave(&q->rdy_spinlock, flags);
	list_for_each_entry(buf, &q->rdy_queue, list) {
		/* Queued before the header was known */
		if (vb2_plane_size(&buf->vb.vb2_buf, 0) < size)
			continue;
		if (!any)
			any = &buf->vb;
		if (!(ctx->used & BIT_ULL(buf->vb.vb2_buf.index))) {
			found = &buf->vb;
			break;
		}
	}
	/*
	 * If the firmware refers to all buffers, it takes any of them and
	 * returns a picture that only has to be shown. This way the references
	 * become free again.
	 */
	if (!found && hweight64(ctx->used) >= vb2_get_num_buffers(&q->q))
		found = any;
	spin_unlock_irqrestore(&q->rdy_spinlock, flags);
	return found;
}

static struct vb2_v4l2_buffer *mfc_dec_find_addr(struct mfc_ctx *ctx, u32 addr)
{
	struct v4l2_m2m_queue_ctx *q = &ctx->fh.m2m_ctx->cap_q_ctx;
	struct vb2_v4l2_buffer *found = NULL;
	struct v4l2_m2m_buffer *buf;
	unsigned long flags;

	if (!addr)
		return NULL;
	spin_lock_irqsave(&q->rdy_spinlock, flags);
	list_for_each_entry(buf, &q->rdy_queue, list) {
		if (vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0) == addr) {
			found = &buf->vb;
			break;
		}
	}
	spin_unlock_irqrestore(&q->rdy_spinlock, flags);
	return found;
}

static void mfc_dec_src_done(struct mfc_ctx *ctx, enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *src;
	unsigned long flags;

	spin_lock_irqsave(&ctx->drain_lock, flags);
	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	if (src && ctx->drain && src == ctx->last_src) {
		ctx->last_src = NULL;
		ctx->drain_now = true;
	}
	spin_unlock_irqrestore(&ctx->drain_lock, flags);

	ctx->consumed = 0;
	if (!src)
		return;
	src->sequence = ctx->src_sequence++;
	v4l2_m2m_buf_done(src, state);
}

/* Hand an empty buffer with the LAST flag to the client */
static void mfc_dec_send_last(struct mfc_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (!dst) {
		ctx->last_pending = true;
		return;
	}
	ctx->last_pending = false;
	vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	dst->field = V4L2_FIELD_NONE;
	dst->flags = V4L2_BUF_FLAG_LAST;
	dst->sequence = ctx->sequence;
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
}

static void mfc_dec_drained(struct mfc_ctx *ctx)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	unsigned long flags;

	spin_lock_irqsave(&ctx->drain_lock, flags);
	ctx->drain = false;
	ctx->drain_now = false;
	ctx->last_src = NULL;
	ctx->stopped = true;
	spin_unlock_irqrestore(&ctx->drain_lock, flags);

	v4l2_event_queue_fh(&ctx->fh, &eos);
	mfc_dec_send_last(ctx);
}

/* Go on after a drain */
static void mfc_dec_restart(struct mfc_ctx *ctx)
{
	unsigned long flags;
	bool stopped;

	spin_lock_irqsave(&ctx->drain_lock, flags);
	stopped = ctx->stopped;
	ctx->stopped = false;
	spin_unlock_irqrestore(&ctx->drain_lock, flags);
	if (stopped)
		vb2_clear_last_buffer_dequeued(mfc_dst_vq(ctx));
}

/* ---- scheduling ---- */

/* Called by the mem2mem core under its job lock */
bool mfc_dec_ready(struct mfc_ctx *ctx)
{
	unsigned int src = v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx);
	unsigned int dst = v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx);
	bool cap = vb2_is_streaming(mfc_dst_vq(ctx));

	if (mfc_src_vq(ctx)->error || mfc_dst_vq(ctx)->error)
		return false;
	if (!cap)
		dst = 0;
	/* With a change of the size the new header comes first */
	if (ctx->last_pending && dst && ctx->state != MFC_ST_HEADER)
		return true;
	if (ctx->stopped)
		return false;

	switch (ctx->state) {
	case MFC_ST_FREE:
	case MFC_ST_HEADER:
		if (ctx->drain_now)
			return dst;	/* nothing was decoded: only report the end */
		return src;
	case MFC_ST_PARSED:
		return cap && !ctx->wait_capture;
	case MFC_ST_RUNNING:
		return (src || ctx->drain_now) && dst && mfc_dec_pick(ctx);
	case MFC_ST_FLUSH:
		return dst && mfc_dec_pick(ctx);
	}
	return false;
}

/* ---- stream header ---- */

static void mfc_dec_set_stream(struct mfc_ctx *ctx, struct vb2_v4l2_buffer *src,
			       u32 offset, u32 size)
{
	struct mfc_dev *mdev = ctx->mdev;
	dma_addr_t addr = 0;
	u32 room = 0;

	if (src) {
		addr = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
		/* The size counts from the address, not from the offset */
		room = min_t(u32, ALIGN(offset + size + MFC_STREAM_ALIGN - 1,
					MFC_STREAM_ALIGN),
			     vb2_plane_size(&src->vb2_buf, 0));
	}
	mfc_write(mdev, MFC_D_STREAM_SIZE, size);
	mfc_write(mdev, MFC_D_CPB_ADDR, addr);
	mfc_write(mdev, MFC_D_CPB_SIZE, room);
	mfc_write(mdev, MFC_D_CPB_OFFSET, offset);
}

static void mfc_dec_set_pixel_format(struct mfc_ctx *ctx)
{
	/* 10 bit pictures always as P010, never as Samsung's 8 + 2 bit planes */
	mfc_write(ctx->mdev, MFC_PIXEL_FORMAT, MFC_PIXEL_FORMAT_NV12 | MFC_PIXEL_FORMAT_P010);
}

static void mfc_dec_get_colour(struct mfc_ctx *ctx)
{
	u32 val = mfc_read(ctx->mdev, MFC_D_VIDEO_SIGNAL_TYPE);
	bool full = val & MFC_D_SIGNAL_FULL_RANGE;
	u32 matrix = 2;

	ctx->colorspace = V4L2_COLORSPACE_DEFAULT;
	ctx->xfer = V4L2_XFER_FUNC_DEFAULT;
	ctx->ycbcr = V4L2_YCBCR_ENC_DEFAULT;
	ctx->quant = V4L2_QUANTIZATION_DEFAULT;

	if (ctx->codec->id == MFC_CODEC_VP9_DEC) {
		/* color_space of the VP9 header as matrix of ISO/IEC 23091-2 */
		static const u8 vp9[] = { 2, 5, 1, 6, 7, 9, 2, 0 };

		val = mfc_read(ctx->mdev, MFC_D_CHROMA_FORMAT);
		full = val & MFC_D_VP9_FULL_RANGE;
		matrix = vp9[FIELD_GET(MFC_D_VP9_COLOR_SPACE, val) & 7];
		if (matrix == 9)
			ctx->colorspace = V4L2_COLORSPACE_BT2020;
		else if (matrix == 1)
			ctx->colorspace = V4L2_COLORSPACE_REC709;
		else if (matrix == 5 || matrix == 6)
			ctx->colorspace = V4L2_COLORSPACE_SMPTE170M;
	} else {
		if (!(val & MFC_D_SIGNAL_PRESENT))
			goto unspecified;
		if (val & MFC_D_SIGNAL_COLOUR_DESC) {
			matrix = FIELD_GET(MFC_D_SIGNAL_MATRIX, val);
			switch (FIELD_GET(MFC_D_SIGNAL_PRIMARIES, val)) {
			case 1:
				ctx->colorspace = V4L2_COLORSPACE_REC709;
				break;
			case 4:
				ctx->colorspace = V4L2_COLORSPACE_470_SYSTEM_M;
				break;
			case 5:
				ctx->colorspace = V4L2_COLORSPACE_470_SYSTEM_BG;
				break;
			case 6:
				ctx->colorspace = V4L2_COLORSPACE_SMPTE170M;
				break;
			case 7:
				ctx->colorspace = V4L2_COLORSPACE_SMPTE240M;
				break;
			case 9:
				ctx->colorspace = V4L2_COLORSPACE_BT2020;
				break;
			case 11:
			case 12:
				ctx->colorspace = V4L2_COLORSPACE_DCI_P3;
				break;
			}
			switch (FIELD_GET(MFC_D_SIGNAL_TRANSFER, val)) {
			case 1:
			case 6:
			case 14:
			case 15:
				ctx->xfer = V4L2_XFER_FUNC_709;
				break;
			case 7:
				ctx->xfer = V4L2_XFER_FUNC_SMPTE240M;
				break;
			case 8:
				ctx->xfer = V4L2_XFER_FUNC_NONE;
				break;
			case 13:
				ctx->xfer = V4L2_XFER_FUNC_SRGB;
				break;
			case 16:
				ctx->xfer = V4L2_XFER_FUNC_SMPTE2084;
				break;
			}
		}
	}

	switch (matrix) {
	case 1:
		ctx->ycbcr = V4L2_YCBCR_ENC_709;
		break;
	case 5:
	case 6:
		ctx->ycbcr = V4L2_YCBCR_ENC_601;
		break;
	case 7:
		ctx->ycbcr = V4L2_YCBCR_ENC_SMPTE240M;
		break;
	case 9:
		ctx->ycbcr = V4L2_YCBCR_ENC_BT2020;
		break;
	case 10:
		ctx->ycbcr = V4L2_YCBCR_ENC_BT2020_CONST_LUM;
		break;
	}
	ctx->quant = full ? V4L2_QUANTIZATION_FULL_RANGE : V4L2_QUANTIZATION_LIM_RANGE;

unspecified:
	if (ctx->colorspace == V4L2_COLORSPACE_DEFAULT)
		ctx->colorspace = ctx->height > 576 ? V4L2_COLORSPACE_REC709 :
						      V4L2_COLORSPACE_SMPTE170M;
}

/* The CAPTURE buffers were requested for this stream, and there are enough */
static bool mfc_dec_buffers_fit(struct mfc_ctx *ctx)
{
	return ctx->buf_width == ctx->width && ctx->buf_size == mfc_dec_image_size(ctx) &&
	       ctx->buf_ten_bit == ctx->ten_bit &&
	       vb2_get_num_buffers(mfc_dst_vq(ctx)) >= ctx->min_dpb;
}

/* The header is known: size, buffers, and the event for the client */
static int mfc_dec_parsed(struct mfc_ctx *ctx)
{
	static const struct v4l2_event change = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	struct mfc_dev *mdev = ctx->mdev;
	u32 w = mfc_read(mdev, MFC_D_DISPLAY_WIDTH);
	u32 h = mfc_read(mdev, MFC_D_DISPLAY_HEIGHT);
	u32 crop1 = mfc_read(mdev, MFC_D_DISPLAY_CROP1);
	u32 crop2 = mfc_read(mdev, MFC_D_DISPLAY_CROP2);
	u32 profile = mfc_read(mdev, MFC_D_PICTURE_PROFILE);
	u32 chroma = FIELD_GET(MFC_D_CHROMA, mfc_read(mdev, MFC_D_CHROMA_FORMAT));
	struct v4l2_rect crop = ctx->crop;

	if (w < MFC_MIN_WIDTH || h < MFC_MIN_HEIGHT || w > MFC_MAX_WIDTH ||
	    h > MFC_MAX_HEIGHT) {
		dev_err(mdev->dev, "unusable size %ux%u\n", w, h);
		return -EINVAL;
	}
	if (chroma != MFC_D_CHROMA_420 && chroma != MFC_D_CHROMA_400 &&
	    ctx->codec->ten_bit) {
		dev_err(mdev->dev, "only 4:2:0 streams are supported\n");
		return -EINVAL;
	}

	ctx->ten_bit = ctx->codec->ten_bit &&
		       (profile & (MFC_D_DEPTH_LUMA_MINUS8 | MFC_D_DEPTH_CHROMA_MINUS8));
	ctx->width = w;
	ctx->height = h;
	mfc_dec_calc_format(ctx);

	/* Left and right, top and bottom; a broken header may cut off everything */
	ctx->crop = (struct v4l2_rect) { 0, 0, w, h };
	if ((crop1 & 0xffff) + (crop1 >> 16) < w) {
		ctx->crop.left = crop1 & 0xffff;
		ctx->crop.width -= ctx->crop.left + (crop1 >> 16);
	}
	if ((crop2 & 0xffff) + (crop2 >> 16) < h) {
		ctx->crop.top = crop2 & 0xffff;
		ctx->crop.height -= ctx->crop.top + (crop2 >> 16);
	}

	ctx->min_dpb = mfc_read(mdev, MFC_D_MIN_NUM_DPB);
	/* Android: pictures in a frame of several VP9 tiles are decoded ahead */
	if (ctx->codec->id == MFC_CODEC_VP9_DEC && w * h < 4096 * 2176)
		ctx->min_dpb += 2;
	ctx->num_mv = min_t(u32, mfc_read(mdev, MFC_D_MIN_NUM_MV), 64);
	ctx->scratch_size = ALIGN(mfc_read(mdev, MFC_D_MIN_SCRATCH_SIZE), 256);
	mfc_dec_get_colour(ctx);

	dev_dbg(mdev->dev,
		"header: %ux%u crop %ux%u@%d,%d profile %#x %s dpb %u (min plane %u/%u, ours %u/%u) mv %u scratch %u\n",
		w, h, ctx->crop.width, ctx->crop.height, ctx->crop.left, ctx->crop.top,
		profile, ctx->ten_bit ? "P010" : "NV12", ctx->min_dpb,
		mfc_read(mdev, MFC_D_MIN_PLANE_DPB_SIZE(0)),
		mfc_read(mdev, MFC_D_MIN_PLANE_DPB_SIZE(1)),
		ctx->plane_size[0], ctx->plane_size[1], ctx->num_mv, ctx->scratch_size);

	ctx->state = MFC_ST_PARSED;
	ctx->used = 0;
	v4l2_ctrl_s_ctrl(ctx->ctrl_min_bufs, min(ctx->min_dpb + 1, MFC_MAX_BUFFERS));

	/*
	 * Clients that know the stream may set up the CAPTURE queue in advance.
	 * If it fits, decoding goes on without a break. They still have to know
	 * if a smaller part of the picture is visible.
	 */
	if (ctx->capture_on && !ctx->last_pending && mfc_dec_buffers_fit(ctx)) {
		ctx->wait_capture = false;
		if (!v4l2_rect_equal(&crop, &ctx->crop))
			v4l2_event_queue_fh(&ctx->fh, &change);
		return 0;
	}

	v4l2_event_queue_fh(&ctx->fh, &change);
	if (ctx->capture_on) {
		ctx->wait_capture = true;
		mfc_dec_send_last(ctx);
	}
	return 0;
}

/*
 * Clients may send the header in a buffer of its own and wait until they get
 * it back. The firmware keeps the header, it need not be sent again.
 */
static bool mfc_dec_header_only(struct mfc_ctx *ctx, struct vb2_v4l2_buffer *src, u32 size,
				u32 used)
{
	const u8 *data;
	u8 picture;
	u32 i;

	switch (ctx->codec->id) {
	case MFC_CODEC_H264_DEC:
	case MFC_CODEC_HEVC_DEC:
		return used && used + MFC_STUFF_BYTES >= size;
	case MFC_CODEC_MPEG2_DEC:
		picture = 0x00;
		break;
	case MFC_CODEC_MPEG4_DEC:
		picture = 0xb6;
		break;
	default:
		return false;	/* the header is a part of the picture */
	}

	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data)
		return false;
	data += ctx->consumed;
	for (i = 0; i + 3 < size; i++)
		if (!data[i] && !data[i + 1] && data[i + 2] == 1 && data[i + 3] == picture)
			return false;
	return true;
}

static int mfc_dec_header(struct mfc_ctx *ctx)
{
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct mfc_dev *mdev = ctx->mdev;
	u32 size, used, options;
	int ret;

	if (!src)
		return 0;
	size = vb2_get_plane_payload(&src->vb2_buf, 0) - ctx->consumed;
	if (!size) {
		mfc_dec_src_done(ctx, VB2_BUF_STATE_DONE);
		return 0;
	}

	mfc_dec_set_stream(ctx, src, ctx->consumed, size);

	options = MFC_D_DEC_OPT_CONCEAL_COLOR | MFC_D_DEC_OPT_REALLOC_CONTROL |
		  MFC_D_DEC_OPT_SPECIAL_PARSING;
	if (ctx->ctrl_delay_en->cur.val) {
		options |= MFC_D_DEC_OPT_DISPLAY_DELAY;
		mfc_write(mdev, MFC_D_DISPLAY_DELAY, ctx->ctrl_delay->cur.val);
	}
	mfc_write(mdev, MFC_D_DEC_OPTIONS, options);
	mfc_write(mdev, MFC_D_FORCE_PIXEL_VAL, MFC_D_CONCEAL_COLOR);
	mfc_dec_set_pixel_format(ctx);
	mfc_write(mdev, MFC_D_SEI_ENABLE, MFC_D_SEI_ENABLE_RECOVERY |
		  MFC_D_SEI_ENABLE_CONTENT_LIGHT | MFC_D_SEI_ENABLE_MASTERING);
	mfc_write(mdev, MFC_METADATA_ENABLE, 0);
	mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);

	ret = mfc_cmd(mdev, MFC_H2R_SEQ_HEADER);
	if (ret)
		return ret;
	if (mdev->reason != MFC_R2H_SEQ_DONE) {
		/* No header yet, for instance at the start of a live stream */
		dev_dbg(mdev->dev, "no header: reply %u, error %#x\n", mdev->reason,
			mdev->err);
		mfc_dec_src_done(ctx, VB2_BUF_STATE_DONE);
		return 0;
	}

	/*
	 * Usually the buffer also holds the first picture and stays queued. For
	 * H.264 and HEVC decoding continues behind the parameter sets.
	 */
	used = mfc_read(mdev, MFC_D_DECODED_NAL_SIZE);
	if (mfc_dec_header_only(ctx, src, size, used))
		mfc_dec_src_done(ctx, VB2_BUF_STATE_DONE);
	else if (ctx->codec->mv && used < size)
		ctx->consumed += used;
	else
		ctx->consumed = 0;

	return mfc_dec_parsed(ctx);
}

/* ---- buffers of the codec ---- */

static int mfc_dec_init_buffers(struct mfc_ctx *ctx)
{
	struct mfc_dev *mdev = ctx->mdev;
	unsigned int num = vb2_get_num_buffers(mfc_dst_vq(ctx));
	bool vp9 = ctx->codec->id == MFC_CODEC_VP9_DEC;
	u32 mv_size = 0, options = MFC_D_INIT_BUF_DYNAMIC_DPB;
	unsigned int i;
	int ret;

	if (num < ctx->min_dpb) {
		dev_err(mdev->dev, "%u buffers, the stream needs %u\n", num, ctx->min_dpb);
		return -ENOBUFS;
	}

	ret = mfc_mem_alloc(mdev, &ctx->codec_mem,
			    ctx->scratch_size + (vp9 ? MFC_VP9_STATIC_SIZE : 0), false);
	if (ret)
		return ret;
	if (ctx->codec->mv) {
		mv_size = mfc_dec_mv_size(ctx);
		ret = mfc_mem_alloc(mdev, &ctx->mv_mem, (size_t)mv_size * ctx->num_mv, false);
		if (ret)
			return ret;
	}

	mfc_dec_set_pixel_format(ctx);
	/*
	 * The addresses come with the pictures. The client may replace the
	 * buffers later on, but this command is only accepted once per header.
	 */
	mfc_write(mdev, MFC_D_NUM_DPB, MFC_MAX_BUFFERS);
	for (i = 0; i < 2; i++) {
		mfc_write(mdev, MFC_D_PLANE_SIZE(i), ctx->plane_size[i]);
		mfc_write(mdev, MFC_D_PLANE_STRIDE(i), ctx->stride);
	}
	mfc_write(mdev, MFC_D_SCRATCH_ADDR, ctx->codec_mem.daddr);
	mfc_write(mdev, MFC_D_SCRATCH_SIZE, ctx->scratch_size);
	if (vp9) {
		mfc_write(mdev, MFC_D_STATIC_ADDR, ctx->codec_mem.daddr + ctx->scratch_size);
		mfc_write(mdev, MFC_D_STATIC_SIZE, MFC_VP9_STATIC_SIZE);
		options |= MFC_D_INIT_BUF_VP9_STRIDE_64;
	}
	if (ctx->codec->not_coded)
		options |= MFC_D_INIT_BUF_COPY_NOT_CODED;
	mfc_write(mdev, MFC_D_INIT_BUFFER_OPTIONS, options);

	mfc_write(mdev, MFC_D_NUM_MV, ctx->num_mv);
	if (ctx->codec->mv) {
		mfc_write(mdev, MFC_D_MV_BUFFER_SIZE, mv_size);
		for (i = 0; i < ctx->num_mv; i++)
			mfc_write(mdev, MFC_D_MV_BUFFER(i), ctx->mv_mem.daddr + i * mv_size);
	}
	mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);

	ret = mfc_cmd(mdev, MFC_H2R_INIT_BUFFERS);
	if (ret)
		return ret;
	if (mdev->reason != MFC_R2H_INIT_BUFFERS || mdev->err) {
		dev_err(mdev->dev, "buffers rejected: reply %u, error %#x\n", mdev->reason,
			mdev->err);
		return -EINVAL;
	}

	ctx->used = 0;
	ctx->state = MFC_ST_RUNNING;
	return 0;
}

/* Let the firmware forget all pictures */
static int mfc_dec_cmd_flush(struct mfc_ctx *ctx)
{
	struct mfc_dev *mdev = ctx->mdev;
	int ret;

	mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);
	ret = mfc_cmd(mdev, MFC_H2R_DPB_FLUSH);
	if (!ret && mdev->reason != MFC_R2H_DPB_FLUSH)
		dev_warn(mdev->dev, "flush: reply %u, error %#x\n", mdev->reason, mdev->err);
	ctx->used = 0;
	return ret;
}

/* ---- pictures ---- */

static void mfc_dec_output(struct mfc_ctx *ctx, bool concealed)
{
	struct mfc_dev *mdev = ctx->mdev;
	u32 type = mfc_read(mdev, MFC_D_DISPLAY_FRAME_TYPE);
	u32 status = mfc_read(mdev, MFC_D_DISPLAY_STATUS);
	struct vb2_v4l2_buffer *dst;

	/* Same picture as before: nothing new to show */
	if (FIELD_GET(MFC_D_FRAME_TYPE, type) == MFC_D_FRAME_NOT_CODED &&
	    !ctx->codec->not_coded)
		return;

	dst = mfc_dec_find_addr(ctx, mfc_read(mdev, MFC_D_DISPLAY_ADDR));
	if (!dst) {
		dev_dbg(mdev->dev, "shown buffer %#x is not queued\n",
			mfc_read(mdev, MFC_D_DISPLAY_ADDR));
		return;
	}
	v4l2_m2m_dst_buf_remove_by_buf(ctx->fh.m2m_ctx, dst);

	vb2_set_plane_payload(&dst->vb2_buf, 0, mfc_dec_image_size(ctx));
	dst->sequence = ctx->sequence++;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	switch (FIELD_GET(MFC_D_FRAME_TYPE, type)) {
	case MFC_D_FRAME_I:
		dst->flags |= V4L2_BUF_FLAG_KEYFRAME;
		break;
	case MFC_D_FRAME_P:
		dst->flags |= V4L2_BUF_FLAG_PFRAME;
		break;
	case MFC_D_FRAME_B:
		dst->flags |= V4L2_BUF_FLAG_BFRAME;
		break;
	}
	if (status & MFC_D_STATUS_INTERLACED)
		dst->field = type & MFC_D_FRAME_TOP_FIRST ? V4L2_FIELD_INTERLACED_TB :
							    V4L2_FIELD_INTERLACED_BT;
	else if (ctx->codec->id == MFC_CODEC_H264_DEC &&
		 mfc_read(mdev, MFC_D_H264_INFO) & MFC_D_H264_MBAFF)
		dst->field = V4L2_FIELD_INTERLACED_TB;
	else
		dst->field = V4L2_FIELD_NONE;

	v4l2_m2m_buf_done(dst, concealed ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static bool mfc_dec_error_is_warning(u32 err)
{
	err &= MFC_ERROR_DECODE;
	return err >= MFC_ERR_FRAME_CONCEAL && err <= MFC_ERR_WARNINGS_END;
}

/* Take the OUTPUT buffer from the queue unless it holds more pictures */
static void mfc_dec_input(struct mfc_ctx *ctx, u32 size, u32 err)
{
	u32 used = mfc_read(ctx->mdev, MFC_D_DECODED_NAL_SIZE);
	u32 warn = FIELD_GET(MFC_ERROR_DISPLAY, err);

	/* The second field is missing: the same data has to be sent again */
	if ((err & MFC_ERROR_DECODE) == MFC_ERR_NON_PAIRED_FIELD)
		return;

	if ((!err || warn == MFC_ERR_SYNC_POINT_NOT_RECEIVED) && used && used < size &&
	    size - used > MFC_STUFF_BYTES) {
		ctx->consumed += used;
		return;
	}
	mfc_dec_src_done(ctx, mfc_dec_error_is_warning(err) ? VB2_BUF_STATE_ERROR :
							      VB2_BUF_STATE_DONE);
}

/*
 * Send one access unit, or with @last ask for the pictures the firmware still
 * holds back.
 */
static int mfc_dec_frame(struct mfc_ctx *ctx, bool last)
{
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = mfc_dec_pick(ctx), *pic;
	struct mfc_dev *mdev = ctx->mdev;
	u32 size = 0, status, shown, err, options;
	dma_addr_t addr;
	u64 flag;
	int ret;

	if (!dst || (!last && !src))
		return 0;
	if (src)
		size = vb2_get_plane_payload(&src->vb2_buf, 0) - ctx->consumed;
	if (!last) {
		if (!size) {
			mfc_dec_src_done(ctx, VB2_BUF_STATE_DONE);
			return 0;
		}
		mfc_dec_set_stream(ctx, src, ctx->consumed, size);
	} else if (ctx->state == MFC_ST_FLUSH && src) {
		/* The buffer with the new header, like Android */
		mfc_dec_set_stream(ctx, src, ctx->consumed, ctx->consumed ? size : 0);
	} else {
		mfc_dec_set_stream(ctx, NULL, 0, 0);
	}

	addr = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	flag = BIT_ULL(dst->vb2_buf.index);
	mfc_write(mdev, MFC_D_PLANE_SIZE(0), ctx->plane_size[0]);
	mfc_write(mdev, MFC_D_PLANE_SIZE(1), ctx->plane_size[1]);
	mfc_write(mdev, MFC_D_PLANE_DPB(0, dst->vb2_buf.index), addr);
	mfc_write(mdev, MFC_D_PLANE_DPB(1, dst->vb2_buf.index), addr + ctx->plane_size[0]);
	mfc_write(mdev, MFC_D_DYNAMIC_DPB_LOWER, lower_32_bits(flag));
	mfc_write(mdev, MFC_D_DYNAMIC_DPB_UPPER, upper_32_bits(flag));
	mfc_write(mdev, MFC_D_AVAILABLE_DPB_LOWER, lower_32_bits(flag));
	mfc_write(mdev, MFC_D_AVAILABLE_DPB_UPPER, upper_32_bits(flag));

	options = mfc_read(mdev, MFC_D_NAL_START_OPTIONS);
	options &= ~(MFC_D_NAL_START_NEW_DPB | MFC_D_NAL_START_NEW_SCRATCH |
		     MFC_D_NAL_START_BLACK_BAR | MFC_D_NAL_START_TWO_CORES);
	mfc_write(mdev, MFC_D_NAL_START_OPTIONS, options);
	mfc_write(mdev, MFC_D_PICTURE_TAG, 0);
	mfc_write(mdev, MFC_D_SLICE_IF_ENABLE, 0);
	mfc_write(mdev, MFC_TIMEOUT_VALUE, MFC_FRAME_TIMEOUT);
	mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);

	ret = mfc_cmd(mdev, last ? MFC_H2R_LAST_FRAME : MFC_H2R_NAL_START);
	if (ret)
		return ret;
	err = mdev->err;

	if (mdev->reason == MFC_R2H_ERR && !mfc_dec_error_is_warning(err)) {
		dev_dbg(mdev->dev, "error %#x, buffer dropped\n", err);
		if (last)
			return -EIO;
		mfc_dec_src_done(ctx, VB2_BUF_STATE_ERROR);
		return 0;
	}

	status = mfc_read(mdev, MFC_D_DISPLAY_STATUS);
	shown = FIELD_GET(MFC_D_STATUS, status);

	/*
	 * The stream continues with another size. The OUTPUT buffer stays
	 * queued; first the pictures of the old size have to be shown.
	 */
	if (status & MFC_D_STATUS_RES_CHANGE) {
		ctx->state = MFC_ST_FLUSH;
		return 0;
	}
	/*
	 * VP9 may change the size without a key frame. That would need old
	 * and new buffers at the same time, which V4L2 cannot express: start
	 * again and go on with the next key frame.
	 */
	if (status & (MFC_D_STATUS_NEED_DPB | MFC_D_STATUS_NEED_SCRATCH)) {
		ctx->last_pending = true;
		ctx->state = MFC_ST_HEADER;
		return mfc_dec_cmd_flush(ctx);
	}

	if (shown == MFC_D_STATUS_EMPTY) {
		ctx->used = 0;
		if (ctx->state == MFC_ST_FLUSH) {
			ctx->last_pending = true;
			ctx->state = MFC_ST_HEADER;
			return mfc_dec_header(ctx);
		}
		if (last)
			mfc_dec_drained(ctx);
		return 0;
	}

	if (!last && (shown == MFC_D_STATUS_DECODING_ONLY ||
		      shown == MFC_D_STATUS_DECODING_DISPLAY)) {
		pic = mfc_dec_find_addr(ctx, mfc_read(mdev, MFC_D_DECODED_ADDR));
		if (pic)
			v4l2_m2m_buf_copy_metadata(src, pic);
	}
	if (!last && shown != MFC_D_STATUS_DISPLAY_ONLY)
		mfc_dec_input(ctx, size, err);

	ctx->used = mfc_read(mdev, MFC_D_USED_DPB_LOWER) |
		    (u64)mfc_read(mdev, MFC_D_USED_DPB_UPPER) << 32;
	if (shown == MFC_D_STATUS_DECODING_DISPLAY || shown == MFC_D_STATUS_DISPLAY_ONLY)
		mfc_dec_output(ctx, FIELD_GET(MFC_ERROR_DISPLAY, err));
	return 0;
}

/* One step of a context, with the firmware running and under hw_lock */
int mfc_dec_run(struct mfc_ctx *ctx)
{
	int ret;

	if (ctx->inst_open && ctx->epoch != ctx->mdev->epoch) {
		ctx->inst_open = false;
		return -EIO;
	}

	if (ctx->last_pending && ctx->state != MFC_ST_HEADER) {
		mfc_dec_send_last(ctx);
		return 0;
	}

	switch (ctx->state) {
	case MFC_ST_FREE:
	case MFC_ST_HEADER:
		if (ctx->drain_now) {
			mfc_dec_drained(ctx);
			return 0;
		}
		if (!ctx->inst_open) {
			ret = mfc_inst_open(ctx);
			if (ret)
				return ret;
			ctx->state = MFC_ST_HEADER;
		}
		return mfc_dec_header(ctx);
	case MFC_ST_PARSED:
		return mfc_dec_init_buffers(ctx);
	case MFC_ST_RUNNING:
		return mfc_dec_frame(ctx, ctx->drain_now);
	case MFC_ST_FLUSH:
		return mfc_dec_frame(ctx, true);
	}
	return -EINVAL;
}

static void mfc_dec_work(struct work_struct *work)
{
	struct mfc_ctx *ctx = container_of(work, struct mfc_ctx, work);
	struct mfc_dev *mdev = ctx->mdev;
	int ret;

	mutex_lock(&mdev->hw_lock);
	ret = mfc_hw_get(mdev);
	if (!ret) {
		mfc_clocks_update(mdev);
		ret = mfc_dec_run(ctx);
		mfc_hw_put(mdev);
	}
	/* Do not go on with this instance */
	if (ret)
		ctx->inst_codec = NULL;
	mutex_unlock(&mdev->hw_lock);

	if (ret) {
		dev_err(mdev->dev, "decoder stopped: %d\n", ret);
		vb2_queue_error(mfc_src_vq(ctx));
		vb2_queue_error(mfc_dst_vq(ctx));
	}
	v4l2_m2m_job_finish(mdev->m2m, ctx->fh.m2m_ctx);
}

/* ---- vb2 ---- */

/* Another stream follows: forget the instance and what the old header said */
static void mfc_dec_reset(struct mfc_ctx *ctx)
{
	mfc_inst_close(ctx);
	ctx->inst_codec = NULL;
	ctx->epoch = ctx->mdev->epoch;
	ctx->state = MFC_ST_FREE;
	ctx->used = 0;
	ctx->wait_capture = false;
}

static int mfc_dec_queue_setup(struct vb2_queue *vq, unsigned int *num_bufs,
			       unsigned int *num_planes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct mfc_ctx *ctx = vb2_get_drv_priv(vq);
	u32 size = ctx->src_size;

	/* The header may be found at any time */
	mutex_lock(&ctx->mdev->hw_lock);
	if (V4L2_TYPE_IS_CAPTURE(vq->type)) {
		size = mfc_dec_image_size(ctx);
		ctx->buf_width = ctx->width;
		ctx->buf_size = size;
		ctx->buf_ten_bit = ctx->ten_bit;
		if (ctx->state >= MFC_ST_PARSED)
			*num_bufs = max(*num_bufs, ctx->min_dpb);
	} else {
		mfc_dec_reset(ctx);
	}
	mutex_unlock(&ctx->mdev->hw_lock);

	if (*num_planes)
		return *num_planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int mfc_dec_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static int mfc_dec_buf_prepare(struct vb2_buffer *vb)
{
	struct mfc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_CAPTURE(vb->type) &&
	    vb2_plane_size(vb, 0) < mfc_dec_image_size(ctx))
		return -EINVAL;
	return 0;
}

/* Pictures per second, for the choice of the clocks */
static void mfc_dec_measure_rate(struct mfc_ctx *ctx, u64 ts)
{
	u64 diff = ts > ctx->last_ts ? ts - ctx->last_ts : ctx->last_ts - ts;
	u32 us = div_u64(diff, NSEC_PER_USEC);

	/* Time stamps come in decoding order: the smallest distance counts */
	if (ctx->last_ts && us >= USEC_PER_SEC / 240 && us <= USEC_PER_SEC / 10) {
		if (!ctx->frame_us || us < ctx->frame_us)
			ctx->frame_us = us;
		else
			ctx->frame_us += (us - ctx->frame_us) / 64;
	}
	ctx->last_ts = ts;
}

static void mfc_dec_buf_queue(struct vb2_buffer *vb)
{
	struct mfc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		mfc_dec_measure_rate(ctx, vb->timestamp);
	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int mfc_dec_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mfc_ctx *ctx = vb2_get_drv_priv(vq);
	struct mfc_dev *mdev = ctx->mdev;

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		mutex_lock(&mdev->hw_lock);
		if (ctx->inst_codec != ctx->codec || ctx->epoch != mdev->epoch)
			mfc_dec_reset(ctx);
		ctx->active = true;
		mutex_unlock(&mdev->hw_lock);
		ctx->consumed = 0;
		ctx->src_sequence = 0;
	} else {
		mutex_lock(&mdev->hw_lock);
		/*
		 * The client has set up the queue for something else and does
		 * not know the header yet: do as if the header came later.
		 */
		ctx->wait_capture = ctx->state >= MFC_ST_PARSED &&
				    !mfc_dec_buffers_fit(ctx) &&
				    v4l2_event_pending(&ctx->fh);
		ctx->last_pending = ctx->wait_capture;
		ctx->capture_on = true;
		ctx->sequence = 0;
		mutex_unlock(&mdev->hw_lock);
	}
	mfc_dec_restart(ctx);
	return 0;
}

/* Forget all pictures; the CAPTURE buffers go back to the client */
static void mfc_dec_flush(struct mfc_ctx *ctx)
{
	struct mfc_dev *mdev = ctx->mdev;

	mutex_lock(&mdev->hw_lock);
	if (ctx->inst_open && ctx->epoch == mdev->epoch &&
	    (ctx->state == MFC_ST_RUNNING || ctx->state == MFC_ST_FLUSH) &&
	    !mfc_hw_get(mdev)) {
		if (ctx->epoch == mdev->epoch)
			mfc_dec_cmd_flush(ctx);
		mfc_hw_put(mdev);
	}
	mutex_unlock(&mdev->hw_lock);
	ctx->used = 0;
	/* A change of the size was under way: read the header again */
	if (ctx->state == MFC_ST_FLUSH)
		ctx->state = MFC_ST_HEADER;
}

/* The mem2mem core has waited for the running job before */
static void mfc_dec_stop_streaming(struct vb2_queue *vq)
{
	struct mfc_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *buf;
	unsigned long flags;

	/* It has seen the end of the job, but not yet of the work item */
	flush_work(&ctx->work);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		while ((buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
		spin_lock_irqsave(&ctx->drain_lock, flags);
		ctx->drain = false;
		ctx->drain_now = false;
		ctx->last_src = NULL;
		spin_unlock_irqrestore(&ctx->drain_lock, flags);
		ctx->consumed = 0;
		ctx->last_ts = 0;
		ctx->frame_us = 0;

		mutex_lock(&ctx->mdev->hw_lock);
		ctx->active = false;
		mfc_clocks_update(ctx->mdev);
		mutex_unlock(&ctx->mdev->hw_lock);
		if (ctx->state == MFC_ST_FLUSH)
			mfc_dec_flush(ctx);
	} else {
		mfc_dec_flush(ctx);
		ctx->capture_on = false;
		ctx->last_pending = false;
		while ((buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops mfc_dec_vb2_ops = {
	.queue_setup = mfc_dec_queue_setup,
	.buf_out_validate = mfc_dec_buf_out_validate,
	.buf_prepare = mfc_dec_buf_prepare,
	.buf_queue = mfc_dec_buf_queue,
	.start_streaming = mfc_dec_start_streaming,
	.stop_streaming = mfc_dec_stop_streaming,
};

static int mfc_dec_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct mfc_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &mfc_dec_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->allow_zero_bytesused = 1;
	src_vq->lock = &ctx->lock;
	src_vq->dev = ctx->mdev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	/*
	 * No import: the firmware refers to pictures while the client already
	 * has them, their memory must not change behind an index.
	 */
	dst_vq->io_modes = VB2_MMAP;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &mfc_dec_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->max_num_buffers = MFC_MAX_BUFFERS;
	dst_vq->allow_cache_hints = 1;
	dst_vq->lock = &ctx->lock;
	dst_vq->dev = ctx->mdev->dev;
	return vb2_queue_init(dst_vq);
}

/* ---- ioctls ---- */

static int mfc_dec_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "gs101-mfc", sizeof(cap->driver));
	strscpy(cap->card, "gs101 MFC decoder", sizeof(cap->card));
	return 0;
}

static int mfc_dec_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	static const u32 raw[] = { V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_P010 };
	struct mfc_ctx *ctx = file_to_mfc(file);

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (f->index >= ARRAY_SIZE(mfc_dec_codecs))
			return -EINVAL;
		f->pixelformat = mfc_dec_codecs[f->index].fourcc;
		f->flags = V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_DYN_RESOLUTION;
		return 0;
	}
	/* The stream decides on the depth */
	if (ctx->state >= MFC_ST_PARSED) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = raw[ctx->ten_bit];
		return 0;
	}
	if (f->index >= (ctx->codec->ten_bit ? 2 : 1))
		return -EINVAL;
	f->pixelformat = raw[f->index];
	return 0;
}

static int mfc_dec_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index)
		return -EINVAL;
	if (!mfc_dec_find(fsize->pixel_format) &&
	    fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
	    fsize->pixel_format != V4L2_PIX_FMT_P010)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;
	fsize->stepwise.min_width = MFC_MIN_WIDTH;
	fsize->stepwise.max_width = MFC_MAX_WIDTH;
	fsize->stepwise.step_width = 1;
	fsize->stepwise.min_height = MFC_MIN_HEIGHT;
	fsize->stepwise.max_height = MFC_MAX_HEIGHT;
	fsize->stepwise.step_height = 1;
	return 0;
}

static void mfc_dec_fill_colour(struct mfc_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	pix->colorspace = ctx->colorspace;
	pix->xfer_func = ctx->xfer;
	pix->ycbcr_enc = ctx->ycbcr;
	pix->quantization = ctx->quant;
}

static void mfc_dec_fill_capture(struct mfc_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	memset(pix->reserved, 0, sizeof(pix->reserved));
	pix->pixelformat = ctx->ten_bit ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
	pix->width = ctx->width;
	/* The chroma plane follows at stride * height */
	pix->height = ALIGN(ctx->height, 16);
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	pix->num_planes = 1;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].bytesperline = ctx->stride;
	pix->plane_fmt[0].sizeimage = mfc_dec_image_size(ctx);
	mfc_dec_fill_colour(ctx, pix);
}

static u32 mfc_dec_src_size(u32 w, u32 h, u32 wanted)
{
	/* Compressed pictures larger than half of the raw size do not occur */
	u32 size = w * h * 3 / 4;

	return PAGE_ALIGN(clamp(max(size, wanted), MFC_SRC_SIZE_MIN, MFC_SRC_SIZE_MAX));
}

static int mfc_dec_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mfc_ctx *ctx = file_to_mfc(file);

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		mfc_dec_fill_capture(ctx, pix);
		return 0;
	}
	memset(pix, 0, sizeof(*pix));
	pix->pixelformat = ctx->codec->fourcc;
	pix->width = ctx->width;
	pix->height = ctx->height;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->plane_fmt[0].sizeimage = ctx->src_size;
	mfc_dec_fill_colour(ctx, pix);
	return 0;
}

static int mfc_dec_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mfc_ctx *ctx = file_to_mfc(file);
	u32 wanted;

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		/* Size and depth are given by the stream, or by the OUTPUT format */
		bool ten_bit = ctx->ten_bit;

		if (ctx->state < MFC_ST_PARSED && ctx->codec->ten_bit)
			ten_bit = pix->pixelformat == V4L2_PIX_FMT_P010;
		mfc_dec_fill_capture(ctx, pix);
		if (ten_bit != ctx->ten_bit) {
			pix->pixelformat = ten_bit ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
			pix->plane_fmt[0].bytesperline = mfc_dec_stride(ctx->width, ten_bit);
			pix->plane_fmt[0].sizeimage =
				pix->plane_fmt[0].bytesperline * pix->height * 3 / 2;
		}
		return 0;
	}

	if (!mfc_dec_find(pix->pixelformat))
		pix->pixelformat = ctx->codec->fourcc;
	pix->width = pix->width ? clamp(pix->width, MFC_MIN_WIDTH, MFC_MAX_WIDTH) : ctx->width;
	pix->height = pix->height ? clamp(pix->height, MFC_MIN_HEIGHT, MFC_MAX_HEIGHT) :
				    ctx->height;
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	pix->num_planes = 1;
	memset(pix->reserved, 0, sizeof(pix->reserved));
	wanted = pix->plane_fmt[0].sizeimage;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].sizeimage = mfc_dec_src_size(pix->width, pix->height, wanted);
	return 0;
}

static int mfc_dec_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mfc_ctx *ctx = file_to_mfc(file);
	int ret;

	/* The queues must not change, nor a job find a header at the same time */
	guard(mutex)(&ctx->lock);
	guard(mutex)(&ctx->mdev->hw_lock);

	ret = mfc_dec_try_fmt(file, priv, f);
	if (ret)
		return ret;

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		if (vb2_is_busy(mfc_dst_vq(ctx)))
			return -EBUSY;
		ctx->ten_bit = pix->pixelformat == V4L2_PIX_FMT_P010;
		mfc_dec_calc_format(ctx);
		return 0;
	}

	if (vb2_is_busy(mfc_src_vq(ctx)))
		return -EBUSY;
	/* A preliminary size, until the header is read */
	if (!vb2_is_busy(mfc_dst_vq(ctx))) {
		ctx->width = pix->width;
		ctx->height = pix->height;
		ctx->crop.left = 0;
		ctx->crop.top = 0;
		ctx->crop.width = pix->width;
		ctx->crop.height = pix->height;
		ctx->ten_bit = false;
		mfc_dec_calc_format(ctx);
	}
	ctx->codec = mfc_dec_find(pix->pixelformat);
	ctx->src_size = pix->plane_fmt[0].sizeimage;
	ctx->colorspace = pix->colorspace;
	ctx->xfer = pix->xfer_func;
	ctx->ycbcr = pix->ycbcr_enc;
	ctx->quant = pix->quantization;
	return 0;
}

static int mfc_dec_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct mfc_ctx *ctx = file_to_mfc(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->width;
		s->r.height = ctx->height;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->width;
		s->r.height = ALIGN(ctx->height, 16);
		return 0;
	}
	return -EINVAL;
}

/* The codec always writes the whole picture: tell the client its visible part */
static int mfc_dec_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	if (s->target != V4L2_SEL_TGT_CROP && s->target != V4L2_SEL_TGT_COMPOSE)
		return -EINVAL;
	return mfc_dec_g_selection(file, priv, s);
}

static int mfc_dec_decoder_cmd(struct file *file, void *priv, struct v4l2_decoder_cmd *cmd)
{
	struct mfc_ctx *ctx = file_to_mfc(file);
	unsigned long flags;
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	guard(mutex)(&ctx->lock);
	if (cmd->cmd == V4L2_DEC_CMD_START) {
		mfc_dec_restart(ctx);
		/* The CAPTURE buffers are good enough for the new header */
		if (ctx->wait_capture) {
			ctx->wait_capture = false;
			vb2_clear_last_buffer_dequeued(mfc_dst_vq(ctx));
		}
	} else {
		/* Without streaming there is nothing to drain */
		if (!vb2_is_streaming(mfc_src_vq(ctx)))
			return 0;
		spin_lock_irqsave(&ctx->drain_lock, flags);
		if (!ctx->drain && !ctx->stopped) {
			ctx->drain = true;
			ctx->last_src = v4l2_m2m_last_src_buf(ctx->fh.m2m_ctx);
			ctx->drain_now = !ctx->last_src;
		}
		spin_unlock_irqrestore(&ctx->drain_lock, flags);
	}
	v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return 0;
}

static int mfc_dec_streamoff(struct file *file, void *priv, enum v4l2_buf_type type)
{
	struct mfc_ctx *ctx = file_to_mfc(file);
	int ret;

	ret = v4l2_m2m_ioctl_streamoff(file, priv, type);
	/* This removed the job, but a header is also read without CAPTURE buffers */
	if (!ret)
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return ret;
}

static int mfc_dec_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static const struct v4l2_ioctl_ops mfc_dec_ioctl_ops = {
	.vidioc_querycap = mfc_dec_querycap,
	.vidioc_enum_fmt_vid_cap = mfc_dec_enum_fmt,
	.vidioc_enum_fmt_vid_out = mfc_dec_enum_fmt,
	.vidioc_enum_framesizes = mfc_dec_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = mfc_dec_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = mfc_dec_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = mfc_dec_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = mfc_dec_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = mfc_dec_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = mfc_dec_s_fmt,
	.vidioc_g_selection = mfc_dec_g_selection,
	.vidioc_s_selection = mfc_dec_s_selection,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = mfc_dec_streamoff,

	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = mfc_dec_decoder_cmd,
	.vidioc_subscribe_event = mfc_dec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- open, close ---- */

static int mfc_dec_ctrls(struct mfc_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;

	v4l2_ctrl_handler_init(hdl, 8);
	ctx->ctrl_min_bufs = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
					       1, MFC_MAX_BUFFERS, 1, 1);
	if (ctx->ctrl_min_bufs)
		ctx->ctrl_min_bufs->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctx->ctrl_delay = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY,
					    0, 16, 1, 0);
	ctx->ctrl_delay_en = v4l2_ctrl_new_std(hdl, NULL,
					       V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE,
					       0, 1, 1, 0);

	/* What the hardware can do; clients read the menus */
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			       ~(BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH)),
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			       V4L2_MPEG_VIDEO_H264_LEVEL_5_2, 0,
			       V4L2_MPEG_VIDEO_H264_LEVEL_5_2);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10, 0,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1, 0,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
			       V4L2_MPEG_VIDEO_VP9_PROFILE_2,
			       ~(BIT(V4L2_MPEG_VIDEO_VP9_PROFILE_0) |
				 BIT(V4L2_MPEG_VIDEO_VP9_PROFILE_2)),
			       V4L2_MPEG_VIDEO_VP9_PROFILE_0);
	if (hdl->error)
		return hdl->error;
	ctx->fh.ctrl_handler = hdl;
	return v4l2_ctrl_handler_setup(hdl);
}

static int mfc_dec_open(struct file *file)
{
	struct mfc_dev *mdev = video_drvdata(file);
	struct mfc_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->mdev = mdev;
	mutex_init(&ctx->lock);
	spin_lock_init(&ctx->drain_lock);
	INIT_WORK(&ctx->work, mfc_dec_work);

	ctx->codec = &mfc_dec_codecs[0];
	ctx->width = 1920;
	ctx->height = 1088;
	ctx->crop.width = 1920;
	ctx->crop.height = 1080;
	ctx->src_size = mfc_dec_src_size(ctx->width, ctx->height, 0);
	ctx->colorspace = V4L2_COLORSPACE_REC709;
	mfc_dec_calc_format(ctx);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ret = mfc_dec_ctrls(ctx);
	if (ret)
		goto err_ctrls;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(mdev->m2m, ctx, mfc_dec_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}
	/* mfc_dec_ready() looks at the queues itself */
	v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, true);
	ctx->fh.m2m_ctx->ignore_cap_streaming = true;

	mutex_lock(&mdev->hw_lock);
	list_add_tail(&ctx->list, &mdev->ctxs);
	mutex_unlock(&mdev->hw_lock);
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	mutex_destroy(&ctx->lock);
	kfree(ctx);
	return ret;
}

static int mfc_dec_release(struct file *file)
{
	struct mfc_ctx *ctx = file_to_mfc(file);
	struct mfc_dev *mdev = ctx->mdev;

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);

	mutex_lock(&mdev->hw_lock);
	list_del(&ctx->list);
	mfc_inst_close(ctx);
	mutex_unlock(&mdev->hw_lock);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	mutex_destroy(&ctx->lock);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations mfc_dec_fops = {
	.owner = THIS_MODULE,
	.open = mfc_dec_open,
	.release = mfc_dec_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

int mfc_dec_register(struct mfc_dev *mdev)
{
	struct video_device *vdev = &mdev->vdev_dec;

	strscpy(vdev->name, "gs101-mfc-dec", sizeof(vdev->name));
	vdev->fops = &mfc_dec_fops;
	vdev->ioctl_ops = &mfc_dec_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &mdev->v4l2_dev;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	vdev->lock = &mdev->vlock;
	video_set_drvdata(vdev, mdev);
	return video_register_device(vdev, VFL_TYPE_VIDEO, -1);
}

void mfc_dec_unregister(struct mfc_dev *mdev)
{
	video_unregister_device(&mdev->vdev_dec);
}

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Stateful V4L2 encoder of the gs101 MFC driver
 *
 * One job encodes one picture. The first one opens the instance, passes all
 * parameters and lets the firmware write the stream header, which is joined with
 * the first picture unless the client wants it in a buffer of its own. With B
 * pictures the firmware keeps OUTPUT buffers for a while; it names the finished
 * one with every result.
 *
 * Register programming, buffer sizes and result handling follow the exynos MFC
 * driver of the Android kernel, Copyright (c) 2016-2020 Samsung Electronics Co.,
 * Ltd. The default parameters are those Android uses on the Pixel 6.
 */

#include <linux/bitfield.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "gs101-mfc.h"
#include "gs101-mfc-regs.h"

#define MFC_ENC_STREAM_ALIGN	512
#define MFC_ENC_CTX_SIZE_H264	0x19000
#define MFC_ENC_CTX_SIZE	0xd000
#define MFC_ENC_TIMEOUT		200000000	/* codec clock cycles */
#define MFC_ENC_RATE_UNIT	10000		/* frame intervals in 1/10 ms */
#define MFC_ENC_MIN_BIT_RATE	105000		/* bit/s, lower limit for CBR */
#define MFC_ENC_MAX_FPS		480
#define MFC_ENC_DEFAULT_FPS	30
#define MFC_ENC_CROP_ALIGN	16		/* the firmware ignores the lower bits */
#define MFC_ENC_DST_SIZE_MAX	SZ_64M

struct mfc_enc_fmt {
	u32 fourcc;
	u32 reg;
	u8 planes;
	u8 bytes;		/* per pixel in the first plane */
	bool ten_bit;
	bool rgb;
};

static const struct mfc_enc_fmt mfc_enc_fmts[] = {
	{ V4L2_PIX_FMT_NV12,    MFC_PIXEL_FORMAT_NV12, 2, 1 },
	{ V4L2_PIX_FMT_NV21,    MFC_PIXEL_FORMAT_NV21, 2, 1 },
	{ V4L2_PIX_FMT_YUV420,  MFC_PIXEL_FORMAT_YU12, 3, 1 },
	{ V4L2_PIX_FMT_YVU420,  MFC_PIXEL_FORMAT_YV12, 3, 1 },
	{ V4L2_PIX_FMT_RGBX32,  MFC_PIXEL_FORMAT_RGBX, 1, 4, .rgb = true },
	{ V4L2_PIX_FMT_XBGR32,  MFC_PIXEL_FORMAT_BGRX, 1, 4, .rgb = true },
	{ V4L2_PIX_FMT_P010,    MFC_PIXEL_FORMAT_NV12, 2, 2, .ten_bit = true },
};

static const struct mfc_codec mfc_enc_codecs[] = {
	/*
	 * The first one is the default. GStreamer looks up the raw formats
	 * before it chooses a codec, so this has to be one with 8 bit only.
	 */
	{ .fourcc = V4L2_PIX_FMT_H264, .id = MFC_CODEC_H264_ENC,
	  .ctx_size = MFC_ENC_CTX_SIZE_H264, .min_size = 32 },
	{ .fourcc = V4L2_PIX_FMT_HEVC, .id = MFC_CODEC_HEVC_ENC,
	  .ctx_size = MFC_ENC_CTX_SIZE, .min_size = 64,
	  .ten_bit = true },
	{ .fourcc = V4L2_PIX_FMT_VP8, .id = MFC_CODEC_VP8_ENC,
	  .ctx_size = MFC_ENC_CTX_SIZE, .min_size = 32 },
	{ .fourcc = V4L2_PIX_FMT_VP9, .id = MFC_CODEC_VP9_ENC,
	  .ctx_size = MFC_ENC_CTX_SIZE, .min_size = 64,
	  .ten_bit = true },
};

/* Android's tuning, from the device tree of the Pixel 6 */
static const struct {
	u16 reg;
	u32 val;
} mfc_enc_defaults[] = {
	{ 0xf7b4, 0x100 }, { 0xf7b8, 0x100 }, { 0xf7b0, 0 },
	{ MFC_E_RC_CONFIG, 0x4000 },
	{ MFC_E_RC_ROI_CTRL, 0x3fd00 },
	{ 0xf790, 0 },
	{ MFC_E_BIT_COUNT_ENABLE, 0 }, { 0xfa38, 0x2710 }, { MFC_E_MIN_BIT_COUNT, 0x3e8 },
	{ MFC_E_HIGH_QUALITY_MODE, 0 }, { 0xf7c8, 0 }, { 0xf7cc, 0 }, { 0xfa60, 0 },
	{ MFC_E_HEVC_OPTIONS, 0x8050f215 }, { MFC_E_HEVC_CHROMA_QP_OFFSET, 0 },
	{ MFC_E_H264_OPTIONS, 0x3011 }, { MFC_E_H264_OPTIONS_2, 0 },
	{ MFC_E_H264_CHROMA_QP_OFFSET, 0 },
	{ MFC_E_VP9_OPTION, 0x2d }, { 0xfd94, 0xa00 },
	{ 0xfd40, 0x1d }, { 0xfd48, 0xf4240 }, { 0xfd4c, 0x33003300 }, { 0xfd50, 2 },
	{ 0xfd80, 1 },
};

struct mfc_enc {
	struct mfc_ctx ctx;		/* has to be the first */

	const struct mfc_enc_fmt *fmt;
	u32 dst_size;
	struct v4l2_fract interval;	/* seconds per picture */
	bool interval_set;		/* by the client, else measured */
	u64 prev_ts;

	struct list_head held;		/* OUTPUT buffers the firmware works on */
	u32 b_frames;			/* of the running stream */
	bool ending;			/* the firmware takes no more pictures */
	bool force_key;			/* for the next queued buffer */
	unsigned long changed;		/* MFC_E_CHANGE_*, to be passed with a picture */
	bool bit_rate_set;		/* by the client, else chosen by size and rate */
};

struct mfc_enc_buf {
	struct v4l2_m2m_buffer m2m;	/* has to be the first */
	struct list_head held;
	bool key;
};

static struct mfc_enc *to_enc(struct mfc_ctx *ctx)
{
	return container_of(ctx, struct mfc_enc, ctx);
}

static struct mfc_enc_buf *to_enc_buf(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct mfc_enc_buf, m2m.vb);
}

static const struct mfc_codec *mfc_enc_find_codec(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mfc_enc_codecs); i++)
		if (mfc_enc_codecs[i].fourcc == fourcc)
			return &mfc_enc_codecs[i];
	return NULL;
}

static const struct mfc_enc_fmt *mfc_enc_find_fmt(const struct mfc_codec *codec, u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mfc_enc_fmts); i++)
		if (mfc_enc_fmts[i].fourcc == fourcc &&
		    (!mfc_enc_fmts[i].ten_bit || codec->ten_bit))
			return &mfc_enc_fmts[i];
	return NULL;
}

static s32 mfc_enc_get(struct mfc_enc *enc, u32 id)
{
	return v4l2_ctrl_g_ctrl(v4l2_ctrl_find(&enc->ctx.hdl, id));
}

static void mfc_rmw(struct mfc_dev *mdev, u32 reg, u32 mask, u32 val)
{
	mfc_write(mdev, reg, (mfc_read(mdev, reg) & ~mask) | val);
}

/* ---- sizes ---- */

/* Strides and offsets of the planes, all in one buffer. Returns the size. */
static u32 mfc_enc_layout(const struct mfc_enc_fmt *fmt, u32 stride, u32 height,
			  u32 strides[3], u32 offsets[3])
{
	u32 luma = stride * height;

	strides[0] = stride;
	offsets[0] = 0;
	switch (fmt->planes) {
	case 1:
		strides[1] = 0;
		strides[2] = 0;
		offsets[1] = 0;
		offsets[2] = 0;
		return luma;
	case 2:
		strides[1] = stride;
		strides[2] = 0;
		offsets[1] = luma;
		offsets[2] = 0;
		return luma + stride * DIV_ROUND_UP(height, 2);
	default:
		strides[1] = stride / 2;
		strides[2] = stride / 2;
		offsets[1] = luma;
		offsets[2] = luma + strides[1] * DIV_ROUND_UP(height, 2);
		return offsets[2] + strides[2] * DIV_ROUND_UP(height, 2);
	}
}

/* Android's limits for formats with all planes in one buffer */
static u32 mfc_enc_stride(const struct mfc_enc_fmt *fmt, u32 stride)
{
	return ALIGN(stride, fmt->planes == 3 || fmt->ten_bit ? 128 : 64);
}

static u32 mfc_enc_image_size(struct mfc_enc *enc)
{
	u32 strides[3], offsets[3];

	return mfc_enc_layout(enc->fmt, enc->ctx.stride, enc->ctx.height, strides, offsets);
}

/* Android's size of a stream buffer (GetOutputSizeForEnc) */
static u32 mfc_enc_dst_size(u32 width, u32 height, bool ten_bit)
{
	u32 pixels = width * height, depth = ten_bit ? 2 : 1;

	if (pixels < 3840 * 2160)
		return clamp(pixels * 3 * depth / 2, SZ_1M, 0x17bb000 / 4 * depth);
	return pixels * 3 * depth / 4;
}

/* Pictures are referred to in the compressed form SBWC, like Android does it */
static void mfc_enc_dpb_size(struct mfc_enc *enc, u32 *luma, u32 *chroma, u32 *me)
{
	u32 w = enc->ctx.crop.width, h = enc->ctx.crop.height;
	u32 rows = ALIGN(h, 32) / 4, blocks = DIV_ROUND_UP(w, 32);
	u32 head = ALIGN(DIV_ROUND_UP(w, 64), 16);
	u32 block = enc->fmt->ten_bit ? 192 : 128;
	u32 x, y;

	*luma = block * blocks * rows + 64 + head * rows + 256;
	*chroma = block * blocks * rows / 2 + 64 + head * rows / 2 + 128;

	switch (enc->ctx.codec->id) {
	case MFC_CODEC_H264_ENC:
	case MFC_CODEC_VP8_ENC:
		x = DIV_ROUND_UP(w, 16);
		y = DIV_ROUND_UP(h, 16);
		*me = (x + 3) * (y + 3) * 8 + (y * 64 + 2304) * (x + 7) / 8;
		if (enc->ctx.codec->id == MFC_CODEC_H264_ENC)
			*me += DIV_ROUND_UP(x * y, 64) * 32;
		break;
	case MFC_CODEC_HEVC_ENC:
		x = DIV_ROUND_UP(w, 32);
		y = DIV_ROUND_UP(h, 32);
		*me = (x + 3) * (y + 3) * 32 + (y * 128 + 2304) * (x + 3) / 4;
		break;
	default:
		x = DIV_ROUND_UP(w, 32);
		y = DIV_ROUND_UP(h, 32);
		*me = (x * 2 + 3) * (y * 2 + 3) * 128 + (y * 256 + 2304) * (x + 1) / 2;
		break;
	}
	*me = ALIGN(*me, 256);
}

/* ---- levels ---- */

struct mfc_enc_level {
	u8 idc;			/* for the register */
	u32 rate;		/* macroblocks or samples per second */
	u32 size;		/* macroblocks or samples per picture */
	u32 bit_rate;		/* kbit/s */
	u32 high_bit_rate;	/* the same for the High tier of HEVC */
};

/* Sorted like the V4L2 menus */
static const struct mfc_enc_level mfc_h264_levels[] = {
	[V4L2_MPEG_VIDEO_H264_LEVEL_1_0] = { 10, 1485, 99, 64 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_1B]  = { 9, 1485, 99, 128 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_1_1] = { 11, 3000, 396, 192 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_1_2] = { 12, 6000, 396, 384 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_1_3] = { 13, 11880, 396, 768 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_2_0] = { 20, 11880, 396, 2000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_2_1] = { 21, 19800, 792, 4000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_2_2] = { 22, 20250, 1620, 4000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = { 30, 40500, 1620, 10000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = { 31, 108000, 3600, 14000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = { 32, 216000, 5120, 20000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = { 40, 245760, 8192, 20000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = { 41, 245760, 8192, 50000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_4_2] = { 42, 522240, 8704, 50000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_5_0] = { 50, 589824, 22080, 135000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_5_1] = { 51, 983040, 36864, 240000 },
	[V4L2_MPEG_VIDEO_H264_LEVEL_5_2] = { 52, 2073600, 36864, 240000 },
};

static const struct mfc_enc_level mfc_hevc_levels[] = {
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_1]   = { 10, 552960, 36864, 128, 128 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_2]   = { 20, 3686400, 122880, 1500, 1500 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_2_1] = { 21, 7372800, 245760, 3000, 3000 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_3]   = { 30, 16588800, 552960, 6000, 6000 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1] = { 31, 33177600, 983040, 10000, 10000 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_4]   = { 40, 66846720, 2228224, 12000, 30000 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1] = { 41, 133693440, 2228224, 20000, 50000 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_5]   = { 50, 267386880, 8912896, 25000, 100000 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1] = { 51, 534773760, 8912896, 40000, 160000 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_5_2] = { 52, 1069547520, 8912896, 60000, 240000 },
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_6]   = { 60, 1069547520, 35651584, 60000, 240000 },
};

/* The lowest level that fits size, rate and bit rate */
static unsigned int mfc_enc_needed_level(struct mfc_enc *enc)
{
	bool hevc = enc->ctx.codec->id == MFC_CODEC_HEVC_ENC, high = false;
	const struct mfc_enc_level *levels = hevc ? mfc_hevc_levels : mfc_h264_levels;
	unsigned int i, num = hevc ? ARRAY_SIZE(mfc_hevc_levels) : ARRAY_SIZE(mfc_h264_levels);
	u32 w = enc->ctx.crop.width, h = enc->ctx.crop.height, size, kbps;
	u64 rate;

	if (hevc) {
		size = ALIGN(w, 8) * ALIGN(h, 8);
		high = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_TIER);
	} else {
		size = DIV_ROUND_UP(w, 16) * DIV_ROUND_UP(h, 16);
	}
	rate = div_u64((u64)size * enc->interval.denominator, enc->interval.numerator);
	kbps = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_BITRATE) / 1000;

	for (i = 0; i < num - 1; i++) {
		if (!hevc && i == V4L2_MPEG_VIDEO_H264_LEVEL_1B)
			continue;
		if (size <= levels[i].size && rate <= levels[i].rate &&
		    kbps <= (high ? levels[i].high_bit_rate : levels[i].bit_rate))
			break;
	}
	return i;
}

/* Show the level of the coming stream in the control */
static void mfc_enc_update_level(struct mfc_enc *enc, bool only_up)
{
	unsigned int level;
	u32 id;

	if (enc->ctx.codec->id == MFC_CODEC_H264_ENC)
		id = V4L2_CID_MPEG_VIDEO_H264_LEVEL;
	else if (enc->ctx.codec->id == MFC_CODEC_HEVC_ENC)
		id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL;
	else
		return;

	level = mfc_enc_needed_level(enc);
	if (!only_up || mfc_enc_get(enc, id) < level)
		v4l2_ctrl_s_ctrl(v4l2_ctrl_find(&enc->ctx.hdl, id), level);
}

/*
 * Camera applications tend to leave the bit rate to the encoder. As long as
 * nobody sets it, use that of Android's recording profiles for the Pixel 6.
 * They are for 30 pictures per second, twice as many take half as much again.
 */
static void mfc_enc_update_bit_rate(struct mfc_enc *enc)
{
	static const struct {
		u32 pixels, kbps;
	} p[] = {
		{ 0, 0 },
		{ 720 * 480, 6000 },
		{ 1280 * 720, 12000 },
		{ 1920 * 1080, 22000 },
		{ 3840 * 2160, 48000 },
	};
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&enc->ctx.hdl, V4L2_CID_MPEG_VIDEO_BITRATE);
	u32 pixels = enc->ctx.crop.width * enc->ctx.crop.height, fps, kbps;
	unsigned int i = 1;

	while (i < ARRAY_SIZE(p) - 1 && pixels > p[i].pixels)
		i++;
	kbps = p[i - 1].kbps + div_u64((u64)(pixels - p[i - 1].pixels) *
				       (p[i].kbps - p[i - 1].kbps),
				       p[i].pixels - p[i - 1].pixels);
	fps = clamp(enc->interval.denominator / enc->interval.numerator, 1, MFC_ENC_MAX_FPS);
	kbps = kbps * (fps + 30) / 60;

	v4l2_ctrl_lock(ctrl);
	if (!enc->bit_rate_set) {
		__v4l2_ctrl_s_ctrl(ctrl, kbps * 1000);
		enc->bit_rate_set = false;
	}
	v4l2_ctrl_unlock(ctrl);
}

/* ---- parameters of the stream ---- */

/* Time per picture in the unit of the firmware */
static u32 mfc_enc_frame_delta(struct mfc_enc *enc)
{
	u64 delta = (u64)MFC_ENC_RATE_UNIT * enc->interval.numerator;

	return clamp_t(u64, div_u64(delta, enc->interval.denominator), 1, U16_MAX);
}

static bool mfc_enc_is_cbr(struct mfc_enc *enc)
{
	return mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_BITRATE_MODE) ==
	       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
}

static void mfc_enc_set_rate(struct mfc_enc *enc)
{
	u32 bps = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_BITRATE);
	struct mfc_dev *mdev = enc->ctx.mdev;
	u32 delta = mfc_enc_frame_delta(enc);

	mfc_write(mdev, MFC_E_RC_FRAME_RATE, MFC_ENC_RATE_UNIT << 16 | delta);
	mfc_write(mdev, MFC_E_TIME_STAMP_DELTA, delta);
	mfc_write(mdev, MFC_E_RC_BIT_RATE, bps);
	if (mfc_enc_is_cbr(enc) && bps >= MFC_ENC_MIN_BIT_RATE) {
		mfc_write(mdev, MFC_E_BIT_COUNT_ENABLE, 1);
		mfc_write(mdev, MFC_E_MIN_BIT_COUNT,
			  MFC_ENC_MIN_BIT_RATE * delta / MFC_ENC_RATE_UNIT);
	}
}

static void mfc_enc_set_gop(struct mfc_enc *enc)
{
	u32 gop = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_GOP_SIZE);
	struct mfc_dev *mdev = enc->ctx.mdev;

	mfc_write(mdev, MFC_E_GOP_CONFIG, MFC_E_GOP_I_CONTROL |
		  FIELD_PREP(MFC_E_GOP_NUM_B, enc->b_frames) |
		  (gop & MFC_E_GOP_I_INTERVAL));
	mfc_write(mdev, MFC_E_GOP_CONFIG2, gop >> 16);
}

struct mfc_enc_qp {
	u8 i, p, b;
	u8 min, max;
};

static void mfc_enc_set_qp(struct mfc_enc *enc, struct mfc_enc_qp qp)
{
	s32 mode = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_BITRATE_MODE);
	struct mfc_dev *mdev = enc->ctx.mdev;
	bool frame, mb;
	u32 val;

	frame = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE);
	mb = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_MB_RC_ENABLE);
	if (mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ) {
		/* Android's way from the quality to the quantiser */
		qp.i = qp.max - mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY) *
			(qp.max - qp.min) / 100;
		qp.p = qp.i;
		qp.b = qp.i;
		frame = false;
		mb = false;
	}

	mfc_rmw(mdev, MFC_E_RC_CONFIG, MFC_E_RC_FRAME_QP | MFC_E_RC_MB | MFC_E_RC_FRAME |
		MFC_E_RC_DROP | MFC_E_RC_DYNAMIC_QP,
		qp.i | (mb ? MFC_E_RC_MB : 0) | (frame ? MFC_E_RC_FRAME : 0));
	val = qp.min | qp.max << 8;
	mfc_write(mdev, MFC_E_RC_QP_BOUND, val);
	mfc_write(mdev, MFC_E_RC_QP_BOUND_PB, val | val << 16);
	mfc_write(mdev, MFC_E_FIXED_PICTURE_QP, qp.i | qp.p << 8 | qp.b << 16);

	if (!frame)
		val = 0;
	else if (mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR)
		val = MFC_E_RC_MODE_CBR_FIX;
	else
		val = MFC_E_RC_MODE_VBR;
	mfc_write(mdev, MFC_E_RC_MODE, val);
}

/* The colours of the source in the numbers of ISO/IEC 23091-2 */
static u32 mfc_enc_colour(struct mfc_enc *enc)
{
	enum v4l2_colorspace cs = enc->ctx.colorspace;
	bool rgb = enc->fmt->rgb, full;
	enum v4l2_ycbcr_encoding ycbcr = enc->ctx.ycbcr;
	enum v4l2_quantization quant = enc->ctx.quant;
	enum v4l2_xfer_func xfer = enc->ctx.xfer;
	u32 val, primaries, transfer, matrix;

	/* The firmware needs to know how to convert RGB */
	if (cs == V4L2_COLORSPACE_DEFAULT) {
		if (!rgb)
			return 0;
		cs = V4L2_COLORSPACE_SRGB;
	}
	if (rgb && ycbcr == V4L2_YCBCR_ENC_DEFAULT && cs == V4L2_COLORSPACE_SRGB)
		ycbcr = V4L2_YCBCR_ENC_709;

	switch (cs) {
	case V4L2_COLORSPACE_REC709:
	case V4L2_COLORSPACE_SRGB:
		primaries = 1;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_M:
		primaries = 4;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_BG:
		primaries = 5;
		break;
	case V4L2_COLORSPACE_SMPTE170M:
		primaries = 6;
		break;
	case V4L2_COLORSPACE_SMPTE240M:
		primaries = 7;
		break;
	case V4L2_COLORSPACE_BT2020:
		primaries = 9;
		break;
	case V4L2_COLORSPACE_DCI_P3:
		primaries = 12;
		break;
	default:
		primaries = 2;
		break;
	}

	if (xfer == V4L2_XFER_FUNC_DEFAULT)
		xfer = V4L2_MAP_XFER_FUNC_DEFAULT(cs);
	switch (xfer) {
	case V4L2_XFER_FUNC_709:
		if (cs == V4L2_COLORSPACE_BT2020)
			transfer = enc->fmt->ten_bit ? 14 : 1;
		else
			transfer = cs == V4L2_COLORSPACE_SMPTE170M ? 6 : 1;
		break;
	case V4L2_XFER_FUNC_SRGB:
		transfer = 13;
		break;
	case V4L2_XFER_FUNC_SMPTE240M:
		transfer = 7;
		break;
	case V4L2_XFER_FUNC_NONE:
		transfer = 8;
		break;
	case V4L2_XFER_FUNC_SMPTE2084:
		transfer = 16;
		break;
	default:
		transfer = 2;
		break;
	}

	if (ycbcr == V4L2_YCBCR_ENC_DEFAULT)
		ycbcr = V4L2_MAP_YCBCR_ENC_DEFAULT(cs);
	switch (ycbcr) {
	case V4L2_YCBCR_ENC_601:
	case V4L2_YCBCR_ENC_XV601:
		matrix = cs == V4L2_COLORSPACE_470_SYSTEM_BG ? 5 : 6;
		break;
	case V4L2_YCBCR_ENC_709:
	case V4L2_YCBCR_ENC_XV709:
		matrix = 1;
		break;
	case V4L2_YCBCR_ENC_BT2020:
		matrix = 9;
		break;
	case V4L2_YCBCR_ENC_BT2020_CONST_LUM:
		matrix = 10;
		break;
	case V4L2_YCBCR_ENC_SMPTE240M:
		matrix = 7;
		break;
	default:
		matrix = 2;
		break;
	}

	/* RGB is converted to the limited range */
	if (quant == V4L2_QUANTIZATION_DEFAULT)
		quant = V4L2_MAP_QUANTIZATION_DEFAULT(false, cs, ycbcr);
	full = !rgb && quant == V4L2_QUANTIZATION_FULL_RANGE;

	val = MFC_E_SIGNAL_PRESENT | (full ? MFC_E_SIGNAL_FULL_RANGE : 0);
	if (enc->ctx.codec->id == MFC_CODEC_VP9_ENC) {
		/* color_space of the VP9 header */
		static const u8 vp9[] = { 0, 2, 0, 0, 0, 1, 3, 4, 0, 5, 5 };

		return val | FIELD_PREP(MFC_E_SIGNAL_VP9_SPACE, vp9[matrix]);
	}
	return val | MFC_E_SIGNAL_COLOUR_DESC |
	       FIELD_PREP(MFC_E_SIGNAL_PRIMARIES, primaries) |
	       FIELD_PREP(MFC_E_SIGNAL_TRANSFER, transfer) |
	       FIELD_PREP(MFC_E_SIGNAL_MATRIX, matrix);
}

static bool mfc_enc_repeat_header(struct mfc_enc *enc)
{
	return mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HEADER) ||
	       mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR);
}

static void mfc_enc_set_h264(struct mfc_enc *enc)
{
	s32 profile = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_PROFILE);
	s32 level = max_t(s32, mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_LEVEL),
			  mfc_enc_needed_level(enc));
	struct mfc_dev *mdev = enc->ctx.mdev;
	bool baseline = false;
	u32 val, reg, i;

	switch (profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
		reg = 0;
		baseline = true;
		break;
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
		reg = 3;
		baseline = true;
		break;
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		reg = 1;
		break;
	default:
		reg = 2;
		break;
	}
	mfc_write(mdev, MFC_E_PICTURE_PROFILE, reg |
		  FIELD_PREP(MFC_E_LEVEL, mfc_h264_levels[level].idc));

	val = FIELD_PREP(MFC_E_H264_LOOP_FILTER,
			 mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE));
	if (!baseline && mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE))
		val |= MFC_E_H264_CABAC;
	if (profile == V4L2_MPEG_VIDEO_H264_PROFILE_HIGH &&
	    mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_8X8_TRANSFORM))
		val |= MFC_E_H264_8X8_INTER | MFC_E_H264_8X8_INTRA;
	if (mfc_enc_repeat_header(enc))
		val |= MFC_E_H264_REPEAT_HEADER;
	mfc_rmw(mdev, MFC_E_H264_OPTIONS, MFC_E_H264_CABAC | MFC_E_H264_LOOP_FILTER |
		MFC_E_H264_INTERLACE | MFC_E_H264_OPEN_GOP | MFC_E_H264_SAR |
		MFC_E_H264_ASO | MFC_E_H264_TWO_REFS | MFC_E_H264_HIER_QP |
		MFC_E_H264_WEIGHTED | MFC_E_H264_8X8_INTER | MFC_E_H264_8X8_INTRA |
		MFC_E_H264_CONSTRAINED_INTRA | MFC_E_H264_REPEAT_HEADER,
		val | MFC_E_H264_VUI_RESTRICTION);
	mfc_write(mdev, MFC_E_H264_LF_ALPHA_OFFSET,
		  mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_ALPHA) & 0x1f);
	mfc_write(mdev, MFC_E_H264_LF_BETA_OFFSET,
		  mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_BETA) & 0x1f);
	mfc_write(mdev, MFC_E_ASPECT_RATIO, 0);
	mfc_write(mdev, MFC_E_EXTENDED_SAR, 0);
	mfc_write(mdev, MFC_E_H264_REFRESH_PERIOD, 0);
	mfc_write(mdev, MFC_E_H264_FMO_NUM_GROUPS_MINUS1, 0);
	mfc_write(mdev, MFC_E_NUM_T_LAYER, 0);
	for (i = 0; i < 7; i++) {
		mfc_write(mdev, MFC_E_HIER_QP_LAYER(i), 0);
		mfc_write(mdev, MFC_E_HIER_BIT_RATE_LAYER(i), 0);
	}

	mfc_enc_set_qp(enc, (struct mfc_enc_qp) {
		.i = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP),
		.p = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP),
		.b = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_B_FRAME_QP),
		.min = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_MIN_QP),
		.max = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_H264_MAX_QP),
	});
}

static void mfc_enc_set_hevc(struct mfc_enc *enc)
{
	s32 level = max_t(s32, mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL),
			  mfc_enc_needed_level(enc));
	struct mfc_dev *mdev = enc->ctx.mdev;
	u32 val, i;

	/* 8 bit pictures may also be in a stream of the profile Main 10 */
	val = FIELD_PREP(MFC_E_LEVEL, mfc_hevc_levels[level].idc);
	if (enc->fmt->ten_bit || mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE) ==
				 V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10)
		val |= MFC_E_PROFILE_HEVC_MAIN_10;
	if (enc->fmt->ten_bit)
		val |= FIELD_PREP(MFC_E_DEPTH_LUMA_MINUS8, 2) |
		       FIELD_PREP(MFC_E_DEPTH_CHROMA_MINUS8, 2);
	if (mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_TIER))
		val |= MFC_E_TIER_HIGH;
	mfc_write(mdev, MFC_E_PICTURE_PROFILE, val);

	val = FIELD_PREP(MFC_E_HEVC_MAX_PARTITION_DEPTH, 1) |
	      FIELD_PREP(MFC_E_HEVC_REFRESH_TYPE, 2) | MFC_E_HEVC_LF_ACROSS_SLICES |
	      MFC_E_HEVC_TEMPORAL_ID | MFC_E_HEVC_STRONG_SMOOTHING |
	      FIELD_PREP(MFC_E_HEVC_MERGE_MV, 4);
	if (mfc_enc_repeat_header(enc))
		val |= MFC_E_HEVC_REPEAT_HEADER;
	mfc_rmw(mdev, MFC_E_HEVC_OPTIONS, MFC_E_HEVC_MAX_PARTITION_DEPTH |
		MFC_E_HEVC_TWO_REFS | MFC_E_HEVC_REFRESH_TYPE | MFC_E_HEVC_CONST_INTRA |
		MFC_E_HEVC_LOSSLESS_CU | MFC_E_HEVC_WAVEFRONT | MFC_E_HEVC_NO_LOOP_FILTER |
		MFC_E_HEVC_LF_ACROSS_SLICES | MFC_E_HEVC_LTR | MFC_E_HEVC_HIER_QP |
		MFC_E_HEVC_GENERAL_PB | MFC_E_HEVC_TEMPORAL_ID | MFC_E_HEVC_STRONG_SMOOTHING |
		MFC_E_HEVC_NO_INTRA_SPLIT | MFC_E_HEVC_NO_TMV | MFC_E_HEVC_MERGE_MV |
		MFC_E_HEVC_NO_START_CODE | MFC_E_HEVC_REPEAT_HEADER | MFC_E_HEVC_WEIGHTED |
		MFC_E_HEVC_TRANSFORM_32, val);
	mfc_write(mdev, MFC_E_HEVC_REFRESH_PERIOD, 0);
	mfc_write(mdev, MFC_E_HEVC_LF_BETA_OFFSET_DIV2, 0);
	mfc_write(mdev, MFC_E_HEVC_LF_TC_OFFSET_DIV2, 0);
	mfc_write(mdev, MFC_E_HEVC_OPTIONS_2, 0);
	mfc_write(mdev, MFC_E_NUM_T_LAYER, 0);
	for (i = 0; i < 7; i++) {
		mfc_write(mdev, MFC_E_HIER_QP_LAYER(i), 0);
		mfc_write(mdev, MFC_E_HIER_BIT_RATE_LAYER(i), 0);
	}

	mfc_enc_set_qp(enc, (struct mfc_enc_qp) {
		.i = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP),
		.p = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP),
		.b = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_B_FRAME_QP),
		.min = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP),
		.max = mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP),
	});
}

static void mfc_enc_set_vp8(struct mfc_enc *enc)
{
	struct mfc_dev *mdev = enc->ctx.mdev;

	mfc_write(mdev, MFC_E_PICTURE_PROFILE, 0);
	mfc_write(mdev, MFC_E_VP8_OPTION, MFC_E_VPX_NO_IVF);
	mfc_write(mdev, MFC_E_VP8_GOLDEN_FRAME, 0);
	mfc_write(mdev, MFC_E_VP8_FILTER, 6 | 28 << 8);
	mfc_write(mdev, MFC_E_NUM_T_LAYER, 3 << 4);
	mfc_enc_set_qp(enc, (struct mfc_enc_qp) { 37, 40, 0, 2, 127 });
}

static void mfc_enc_set_vp9(struct mfc_enc *enc)
{
	struct mfc_dev *mdev = enc->ctx.mdev;
	u32 val = 0;

	if (enc->fmt->ten_bit)
		val = 2 | FIELD_PREP(MFC_E_DEPTH_LUMA_MINUS8, 2) |
		      FIELD_PREP(MFC_E_DEPTH_CHROMA_MINUS8, 2);
	mfc_write(mdev, MFC_E_PICTURE_PROFILE, val);
	mfc_rmw(mdev, MFC_E_VP9_OPTION, MFC_E_VPX_TWO_REFS | MFC_E_VP9_NO_INTRA_SPLIT |
		MFC_E_VP9_MAX_PARTITION_DEPTH | MFC_E_VPX_HIER_QP, MFC_E_VPX_NO_IVF);
	mfc_write(mdev, MFC_E_VP9_GOLDEN_FRAME, FIELD_PREP(MFC_E_GOLDEN_PERIOD, 30));
	mfc_write(mdev, MFC_E_NUM_T_LAYER, 3 << 4);
	mfc_enc_set_qp(enc, (struct mfc_enc_qp) { 90, 100, 0, 8, 255 });
}

static void mfc_enc_set_params(struct mfc_enc *enc)
{
	struct mfc_ctx *ctx = &enc->ctx;
	struct mfc_dev *mdev = ctx->mdev;
	u32 strides[3], offsets[3], val;
	unsigned int i;

	mfc_write(mdev, MFC_E_FRAME_INSERTION, 0);
	mfc_write(mdev, MFC_E_ROI_BUFFER_ADDR, 0);
	mfc_write(mdev, MFC_E_PARAM_CHANGE, 0);
	mfc_write(mdev, MFC_E_PICTURE_TAG, 0);
	mfc_write(mdev, MFC_E_METADATA_ADDR, 0);
	mfc_write(mdev, MFC_E_METADATA_SIZE, 0);
	for (i = 0; i < ARRAY_SIZE(mfc_enc_defaults); i++)
		mfc_write(mdev, mfc_enc_defaults[i].reg, mfc_enc_defaults[i].val);

	mfc_enc_layout(enc->fmt, ctx->stride, ctx->height, strides, offsets);
	for (i = 0; i < 3; i++)
		mfc_write(mdev, MFC_E_SOURCE_STRIDE(i), strides[i]);
	mfc_write(mdev, MFC_E_CROPPED_WIDTH, ctx->crop.width);
	mfc_write(mdev, MFC_E_CROPPED_HEIGHT, ctx->crop.height);
	mfc_write(mdev, MFC_E_CROP_OFFSET, ctx->crop.left | ctx->crop.top << 16);

	/* Only the reference pictures are compressed, not the source */
	val = enc->fmt->reg;
	if (enc->fmt->rgb)
		val |= MFC_PIXEL_FORMAT_CSC_BY_VUI;
	else
		val |= MFC_PIXEL_FORMAT_P010 | MFC_PIXEL_FORMAT_SBWC;
	mfc_write(mdev, MFC_PIXEL_FORMAT, val);
	val = MFC_E_ENC_OPT_HEADER_WITH_FRAME;
	if (!enc->fmt->rgb)
		val |= FIELD_PREP(MFC_E_ENC_OPT_SBWC, MFC_E_ENC_OPT_SBWC_DPB);
	mfc_write(mdev, MFC_E_ENC_OPTIONS, val);

	mfc_write(mdev, MFC_E_MSLICE_MODE, 0);
	mfc_write(mdev, MFC_E_MSLICE_SIZE_MB, 0);
	mfc_write(mdev, MFC_E_MSLICE_SIZE_BITS, 0);
	mfc_write(mdev, MFC_E_IR_SIZE, 0);
	mfc_write(mdev, MFC_E_PADDING_CTRL, 0);
	mfc_write(mdev, MFC_E_VBV_BUFFER_SIZE, 0);
	mfc_write(mdev, MFC_E_VIDEO_SIGNAL_TYPE, mfc_enc_colour(enc));
	mfc_enc_set_rate(enc);
	mfc_enc_set_gop(enc);

	switch (ctx->codec->id) {
	case MFC_CODEC_H264_ENC:
		mfc_enc_set_h264(enc);
		break;
	case MFC_CODEC_HEVC_ENC:
		mfc_enc_set_hevc(enc);
		break;
	case MFC_CODEC_VP8_ENC:
		mfc_enc_set_vp8(enc);
		break;
	case MFC_CODEC_VP9_ENC:
		mfc_enc_set_vp9(enc);
		break;
	}
}

/* ---- buffers ---- */

static void mfc_enc_set_dst(struct mfc_ctx *ctx, struct vb2_v4l2_buffer *dst)
{
	struct mfc_dev *mdev = ctx->mdev;

	mfc_write(mdev, MFC_E_STREAM_BUFFER_ADDR,
		  vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	mfc_write(mdev, MFC_E_STREAM_BUFFER_SIZE,
		  ALIGN_DOWN(vb2_plane_size(&dst->vb2_buf, 0), MFC_ENC_STREAM_ALIGN));
	mfc_write(mdev, MFC_E_STREAM_BUFFER_OFFSET, 0);
}

static void mfc_enc_dst_done(struct mfc_ctx *ctx, u32 size, u32 flags,
			     enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (!dst)
		return;
	vb2_set_plane_payload(&dst->vb2_buf, 0, size);
	mfc_measure_size(ctx, size);
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	dst->flags |= flags;
	dst->sequence = ctx->sequence++;
	v4l2_m2m_buf_done(dst, state);
}

static int mfc_enc_init_buffers(struct mfc_enc *enc)
{
	struct mfc_ctx *ctx = &enc->ctx;
	struct mfc_dev *mdev = ctx->mdev;
	u32 num = mfc_read(mdev, MFC_E_NUM_DPB);
	u32 scratch = ALIGN(mfc_read(mdev, MFC_E_MIN_SCRATCH_SIZE), 256);
	u32 luma, chroma, me, i;
	dma_addr_t addr;
	int ret;

	if (!num || num > MFC_E_MAX_DPB) {
		dev_err(mdev->dev, "the encoder wants %u pictures\n", num);
		return -EINVAL;
	}
	mfc_enc_dpb_size(enc, &luma, &chroma, &me);
	luma = max(luma, mfc_read(mdev, MFC_E_MIN_LUMA_DPB_SIZE));
	chroma = max(chroma, mfc_read(mdev, MFC_E_MIN_CHROMA_DPB_SIZE));
	luma = ALIGN(luma, 64);
	chroma = ALIGN(chroma, 64);
	dev_dbg(mdev->dev, "%u pictures of %u + %u (at least %u + %u) + %u, scratch %u\n", num,
		luma, chroma, mfc_read(mdev, MFC_E_MIN_LUMA_DPB_SIZE),
		mfc_read(mdev, MFC_E_MIN_CHROMA_DPB_SIZE), me, scratch);

	ret = mfc_mem_alloc(mdev, &ctx->codec_mem,
			    scratch + (size_t)num * (luma + chroma + me), false);
	if (ret)
		return ret;

	addr = ctx->codec_mem.daddr;
	mfc_write(mdev, MFC_E_SCRATCH_ADDR, addr);
	mfc_write(mdev, MFC_E_SCRATCH_SIZE, scratch);
	addr += scratch;
	for (i = 0; i < num; i++, addr += luma)
		mfc_write(mdev, MFC_E_LUMA_DPB(i), addr);
	for (i = 0; i < num; i++, addr += chroma)
		mfc_write(mdev, MFC_E_CHROMA_DPB(i), addr);
	for (i = 0; i < num; i++, addr += me)
		mfc_write(mdev, MFC_E_ME_BUFFER(i), addr);
	mfc_write(mdev, MFC_E_TMV_BUFFER(0), addr);
	mfc_write(mdev, MFC_E_TMV_BUFFER(1), addr);
	mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);

	ret = mfc_cmd(mdev, MFC_H2R_INIT_BUFFERS);
	if (ret)
		return ret;
	if (mdev->reason != MFC_R2H_INIT_BUFFERS || mdev->err) {
		dev_err(mdev->dev, "buffers rejected: reply %u, error %#x\n", mdev->reason,
			mdev->err);
		return -EINVAL;
	}
	return 0;
}

/* Open the instance and produce the stream header */
static int mfc_enc_start(struct mfc_enc *enc)
{
	struct mfc_ctx *ctx = &enc->ctx;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	unsigned int bufs = vb2_get_num_buffers(mfc_src_vq(ctx));
	struct mfc_dev *mdev = ctx->mdev;
	int ret;

	ret = mfc_inst_open(ctx);
	if (ret)
		return ret;

	/* All of them are passed now */
	xchg(&enc->changed, 0);
	enc->ending = false;
	/* The firmware holds back as many pictures, more have to come even so */
	enc->b_frames = min_t(u32, mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_B_FRAMES),
			      bufs > 2 ? bufs - 2 : 0);
	mfc_enc_set_params(enc);
	mfc_enc_set_dst(ctx, dst);
	mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);
	ret = mfc_cmd(mdev, MFC_H2R_SEQ_HEADER);
	if (ret)
		return ret;
	if (mdev->reason != MFC_R2H_SEQ_DONE) {
		dev_err(mdev->dev, "parameters rejected: reply %u, error %#x\n", mdev->reason,
			mdev->err);
		return -EINVAL;
	}

	ret = mfc_enc_init_buffers(enc);
	if (ret)
		return ret;
	ctx->state = MFC_ST_RUNNING;
	return 0;
}

/* ---- pictures ---- */

static void mfc_enc_src_done(struct mfc_ctx *ctx, struct mfc_enc_buf *buf,
			     enum vb2_buffer_state state)
{
	list_del(&buf->held);
	buf->m2m.vb.sequence = ctx->src_sequence++;
	v4l2_m2m_buf_done(&buf->m2m.vb, state);
}

static void mfc_enc_return_held(struct mfc_enc *enc)
{
	struct mfc_enc_buf *buf, *tmp;

	list_for_each_entry_safe(buf, tmp, &enc->held, held)
		mfc_enc_src_done(&enc->ctx, buf, VB2_BUF_STATE_ERROR);
}

static struct mfc_enc_buf *mfc_enc_find_held(struct mfc_enc *enc, u32 addr)
{
	struct mfc_enc_buf *buf;

	if (!addr)
		return NULL;
	list_for_each_entry(buf, &enc->held, held)
		if (vb2_dma_contig_plane_dma_addr(&buf->m2m.vb.vb2_buf, 0) == addr)
			return buf;
	return NULL;
}

/* Without a rate from the client take the one of the time stamps, like Android */
static void mfc_enc_follow_rate(struct mfc_enc *enc, u64 ts)
{
	u64 diff = ts - enc->prev_ts;
	u32 fps;

	if (!enc->interval_set && enc->prev_ts && ts > enc->prev_ts &&
	    diff <= NSEC_PER_SEC) {
		fps = clamp_t(u64, div64_u64(NSEC_PER_SEC + diff / 2, diff), 1,
			      MFC_ENC_MAX_FPS);
		if (enc->interval.numerator != 1 || enc->interval.denominator != fps) {
			enc->interval.numerator = 1;
			enc->interval.denominator = fps;
			set_bit(MFC_E_CHANGE_FRAME_RATE, &enc->changed);
		}
	}
	enc->prev_ts = ts;
}

static void mfc_enc_set_changes(struct mfc_enc *enc)
{
	unsigned long changed = xchg(&enc->changed, 0);

	if (changed & (BIT(MFC_E_CHANGE_BIT_RATE) | BIT(MFC_E_CHANGE_FRAME_RATE)))
		mfc_enc_set_rate(enc);
	if (changed & BIT(MFC_E_CHANGE_GOP))
		mfc_enc_set_gop(enc);
	mfc_write(enc->ctx.mdev, MFC_E_PARAM_CHANGE, changed);
}

/* A picture is lost. With B pictures it is not the one that was sent last. */
static void mfc_enc_failed(struct mfc_enc *enc, struct mfc_enc_buf *sent, u32 addr)
{
	struct mfc_enc_buf *buf = mfc_enc_find_held(enc, addr) ?: sent;

	if (buf)
		mfc_enc_src_done(&enc->ctx, buf, VB2_BUF_STATE_ERROR);
	mfc_enc_dst_done(&enc->ctx, 0, 0, VB2_BUF_STATE_ERROR);
}

/* The stream does not fit into the buffer. The firmware uses it until the abort. */
static int mfc_enc_abort(struct mfc_enc *enc, struct mfc_enc_buf *sent)
{
	struct mfc_ctx *ctx = &enc->ctx;
	struct mfc_dev *mdev = ctx->mdev;
	u32 addr = mfc_read(mdev, MFC_E_ENCODED_SOURCE_ADDR);
	int ret;

	dev_warn_ratelimited(mdev->dev, "CAPTURE buffer is too small\n");
	mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);
	ret = mfc_cmd(mdev, MFC_H2R_NAL_ABORT);
	if (ret)
		return ret;
	if (mdev->reason != MFC_R2H_NAL_ABORT)
		dev_warn(mdev->dev, "abort: reply %u, error %#x\n", mdev->reason, mdev->err);
	mfc_enc_failed(enc, sent, addr);
	return 0;
}

/* Encode a picture, or with @last fetch one the firmware still holds back */
static int mfc_enc_frame(struct mfc_enc *enc, bool last)
{
	struct mfc_ctx *ctx = &enc->ctx;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	u32 strides[3], offsets[3], size, type, flags = 0;
	struct mfc_dev *mdev = ctx->mdev;
	struct mfc_enc_buf *buf = NULL;
	dma_addr_t addr = 0;
	unsigned int i;
	int ret;

	if (!dst)
		return 0;
	if (!last) {
		struct vb2_v4l2_buffer *src = mfc_src_take(ctx);

		if (!src)
			return 0;
		buf = to_enc_buf(src);
		list_add_tail(&buf->held, &enc->held);
		addr = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
		mfc_enc_follow_rate(enc, src->vb2_buf.timestamp);
	}

	mfc_enc_layout(enc->fmt, ctx->stride, ctx->height, strides, offsets);
	for (i = 0; i < 3; i++)
		mfc_write(mdev, MFC_E_SOURCE_ADDR(i),
			  addr && i < enc->fmt->planes ? addr + offsets[i] : 0);
	mfc_enc_set_dst(ctx, dst);
	mfc_enc_set_changes(enc);
	mfc_write(mdev, MFC_E_FRAME_INSERTION, buf && buf->key ? MFC_E_INSERT_KEY_FRAME : 0);
	mfc_write(mdev, MFC_TIMEOUT_VALUE, MFC_ENC_TIMEOUT);
	mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);

	enc->ending = last;
	ret = mfc_cmd(mdev, last ? MFC_H2R_LAST_FRAME : MFC_H2R_NAL_START);
	if (ret)
		return ret;

	switch (mdev->reason) {
	case MFC_R2H_FRAME_DONE:
	case MFC_R2H_COMPLETE_SEQ:
		break;
	case MFC_R2H_ENC_BUFFER_FULL:
		return mfc_enc_abort(enc, buf);
	default:
		dev_err(mdev->dev, "picture failed: reply %u, error %#x\n", mdev->reason,
			mdev->err);
		if (!buf)
			return -EIO;
		mfc_enc_failed(enc, buf, mfc_read(mdev, MFC_E_ENCODED_SOURCE_ADDR));
		return 0;
	}

	size = mfc_read(mdev, MFC_E_STREAM_SIZE);
	type = FIELD_GET(MFC_E_SLICE, mfc_read(mdev, MFC_E_SLICE_TYPE));
	buf = mfc_enc_find_held(enc, mfc_read(mdev, MFC_E_ENCODED_SOURCE_ADDR));
	if (buf) {
		if (size)
			v4l2_m2m_buf_copy_metadata(&buf->m2m.vb, dst);
		mfc_enc_src_done(ctx, buf, VB2_BUF_STATE_DONE);
	}
	if (size) {
		if (type == MFC_E_SLICE_I)
			flags = V4L2_BUF_FLAG_KEYFRAME;
		else if (type == MFC_E_SLICE_P)
			flags = V4L2_BUF_FLAG_PFRAME;
		else if (type == MFC_E_SLICE_B)
			flags = V4L2_BUF_FLAG_BFRAME;
		mfc_enc_dst_done(ctx, size, flags, VB2_BUF_STATE_DONE);
	}

	/* Should not happen, but there is nothing more to come */
	if (last && mdev->reason == MFC_R2H_COMPLETE_SEQ)
		mfc_enc_return_held(enc);
	return 0;
}

/* ---- scheduling ---- */

static bool mfc_enc_ready(struct mfc_ctx *ctx)
{
	if (mfc_src_vq(ctx)->error || mfc_dst_vq(ctx)->error)
		return false;
	if (!v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
		return false;
	if (ctx->last_pending)
		return true;
	if (ctx->stopped)
		return false;
	return ctx->drain_now || v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx);
}

static int mfc_enc_run(struct mfc_ctx *ctx)
{
	struct mfc_enc *enc = to_enc(ctx);
	int ret;

	if (ctx->last_pending) {
		mfc_send_last(ctx);
		return 0;
	}
	if (ctx->drain_now) {
		if (list_empty(&enc->held)) {
			if (enc->ending) {
				/* The next picture needs a new instance */
				mfc_inst_close(ctx);
				ctx->state = MFC_ST_FREE;
			}
			mfc_drained(ctx);
			return 0;
		}
		return mfc_enc_frame(enc, true);
	}
	if (ctx->state != MFC_ST_RUNNING) {
		ret = mfc_enc_start(enc);
		if (ret)
			return ret;
	}
	return mfc_enc_frame(enc, false);
}

static unsigned int mfc_enc_load(struct mfc_ctx *ctx)
{
	struct mfc_enc *enc = to_enc(ctx);
	unsigned int load = 100;

	if (enc->fmt->planes == 3)
		load = 80;
	else if (enc->fmt->ten_bit)
		load = 75;
	if (mfc_enc_get(enc, V4L2_CID_MPEG_VIDEO_B_FRAMES))
		load /= 2;
	return load;
}

static const struct mfc_ops mfc_enc_ops = {
	.name = "encoder",
	.encoder = true,
	.ready = mfc_enc_ready,
	.run = mfc_enc_run,
	.load = mfc_enc_load,
};

/* ---- vb2 ---- */

static int mfc_enc_queue_setup(struct vb2_queue *vq, unsigned int *num_bufs,
			       unsigned int *num_planes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct mfc_enc *enc = to_enc(vb2_get_drv_priv(vq));
	u32 size = V4L2_TYPE_IS_OUTPUT(vq->type) ? mfc_enc_image_size(enc) : enc->dst_size;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;
	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		*num_bufs = max_t(u32, *num_bufs, v4l2_ctrl_g_ctrl(enc->ctx.ctrl_min_bufs));
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int mfc_enc_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static int mfc_enc_buf_prepare(struct vb2_buffer *vb)
{
	struct mfc_enc *enc = to_enc(vb2_get_drv_priv(vb->vb2_queue));

	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return vb2_plane_size(vb, 0) < mfc_enc_image_size(enc) ? -EINVAL : 0;
	return vb2_plane_size(vb, 0) < MFC_ENC_STREAM_ALIGN ? -EINVAL : 0;
}

static void mfc_enc_buf_queue(struct vb2_buffer *vb)
{
	struct mfc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		to_enc_buf(vbuf)->key = xchg(&to_enc(ctx)->force_key, false);
		mfc_measure_rate(ctx, vb->timestamp);
	}
	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

/* A new stream: the next picture is preceded by a header again */
static void mfc_enc_reset(struct mfc_ctx *ctx)
{
	mutex_lock(&ctx->mdev->hw_lock);
	mfc_inst_close(ctx);
	mutex_unlock(&ctx->mdev->hw_lock);
	ctx->state = MFC_ST_FREE;
}

static int mfc_enc_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mfc_ctx *ctx = vb2_get_drv_priv(vq);
	struct mfc_enc *enc = to_enc(ctx);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		mfc_enc_update_bit_rate(enc);
		mfc_enc_update_level(enc, true);
		mfc_ctx_activate(ctx, true);
		ctx->src_sequence = 0;
		enc->prev_ts = 0;
	} else {
		ctx->last_pending = false;
		ctx->sequence = 0;
	}
	mfc_restart(ctx);
	return 0;
}

/* The mem2mem core has waited for the running job before */
static void mfc_enc_stop_streaming(struct vb2_queue *vq)
{
	struct mfc_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *buf;

	/* It has seen the end of the job, but not yet of the work item */
	flush_work(&ctx->work);
	mfc_enc_reset(ctx);
	mfc_enc_return_held(to_enc(ctx));

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		while ((buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
		mfc_drain_cancel(ctx);
		mfc_ctx_activate(ctx, false);
	} else {
		ctx->last_pending = false;
		while ((buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops mfc_enc_vb2_ops = {
	.queue_setup = mfc_enc_queue_setup,
	.buf_out_validate = mfc_enc_buf_out_validate,
	.buf_prepare = mfc_enc_buf_prepare,
	.buf_queue = mfc_enc_buf_queue,
	.start_streaming = mfc_enc_start_streaming,
	.stop_streaming = mfc_enc_stop_streaming,
};

static int mfc_enc_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct mfc_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct mfc_enc_buf);
	src_vq->ops = &mfc_enc_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->allow_cache_hints = 1;
	src_vq->lock = &ctx->lock;
	src_vq->dev = ctx->mdev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &mfc_enc_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->allow_cache_hints = 1;
	dst_vq->lock = &ctx->lock;
	dst_vq->dev = ctx->mdev->dev;
	return vb2_queue_init(dst_vq);
}

/* ---- ioctls ---- */

static int mfc_enc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "gs101-mfc", sizeof(cap->driver));
	strscpy(cap->card, "gs101 MFC encoder", sizeof(cap->card));
	return 0;
}

static int mfc_enc_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct mfc_ctx *ctx = file_to_mfc(file);
	unsigned int i, index = f->index;

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		if (index >= ARRAY_SIZE(mfc_enc_codecs))
			return -EINVAL;
		f->pixelformat = mfc_enc_codecs[index].fourcc;
		f->flags = V4L2_FMT_FLAG_COMPRESSED;
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(mfc_enc_fmts); i++) {
		if (mfc_enc_fmts[i].ten_bit && !ctx->codec->ten_bit)
			continue;
		if (index--)
			continue;
		f->pixelformat = mfc_enc_fmts[i].fourcc;
		return 0;
	}
	return -EINVAL;
}

static bool mfc_enc_knows(u32 fourcc)
{
	/* the codec with all raw formats */
	return mfc_enc_find_codec(fourcc) ||
	       mfc_enc_find_fmt(mfc_enc_find_codec(V4L2_PIX_FMT_HEVC), fourcc);
}

static int mfc_enc_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	const struct mfc_codec *codec = mfc_enc_find_codec(fsize->pixel_format) ?:
					file_to_mfc(file)->codec;

	if (fsize->index || !mfc_enc_knows(fsize->pixel_format))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = codec->min_size;
	fsize->stepwise.max_width = MFC_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = codec->min_size;
	fsize->stepwise.max_height = MFC_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int mfc_enc_enum_frameintervals(struct file *file, void *priv,
				       struct v4l2_frmivalenum *fival)
{
	const struct mfc_codec *codec = mfc_enc_find_codec(fival->pixel_format) ?:
					file_to_mfc(file)->codec;

	if (fival->index || !mfc_enc_knows(fival->pixel_format))
		return -EINVAL;
	if (fival->width < codec->min_size || fival->width > MFC_MAX_WIDTH ||
	    fival->height < codec->min_size || fival->height > MFC_MAX_HEIGHT ||
	    fival->width % 2 || fival->height % 2)
		return -EINVAL;
	fival->type = V4L2_FRMIVAL_TYPE_CONTINUOUS;
	fival->stepwise.min = (struct v4l2_fract) { 1, MFC_ENC_MAX_FPS };
	fival->stepwise.max = (struct v4l2_fract) { 1, 1 };
	fival->stepwise.step = (struct v4l2_fract) { 1, 1 };
	return 0;
}

static void mfc_enc_fill_colour(struct mfc_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	pix->colorspace = ctx->colorspace;
	pix->xfer_func = ctx->xfer;
	pix->ycbcr_enc = ctx->ycbcr;
	pix->quantization = ctx->quant;
}

static int mfc_enc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mfc_ctx *ctx = file_to_mfc(file);
	struct mfc_enc *enc = to_enc(ctx);

	memset(pix, 0, sizeof(*pix));
	pix->width = ctx->width;
	pix->height = ctx->height;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		pix->pixelformat = ctx->codec->fourcc;
		pix->plane_fmt[0].sizeimage = enc->dst_size;
	} else {
		pix->pixelformat = enc->fmt->fourcc;
		pix->plane_fmt[0].bytesperline = ctx->stride;
		pix->plane_fmt[0].sizeimage = mfc_enc_image_size(enc);
	}
	mfc_enc_fill_colour(ctx, pix);
	return 0;
}

static u32 mfc_enc_clamp_size(u32 size, u32 now, u32 min, u32 max)
{
	return ALIGN(clamp(size ?: now, min, max), 2);
}

static int mfc_enc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mfc_ctx *ctx = file_to_mfc(file);
	u32 stride, wanted, size, strides[3], offsets[3];
	const struct mfc_codec *codec = ctx->codec;
	const struct mfc_enc_fmt *fmt;

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		codec = mfc_enc_find_codec(pix->pixelformat) ?: codec;
		pix->pixelformat = codec->fourcc;
	}
	pix->width = mfc_enc_clamp_size(pix->width, ctx->width, codec->min_size,
					MFC_MAX_WIDTH);
	pix->height = mfc_enc_clamp_size(pix->height, ctx->height, codec->min_size,
					 MFC_MAX_HEIGHT);
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	pix->num_planes = 1;
	memset(pix->reserved, 0, sizeof(pix->reserved));
	stride = pix->plane_fmt[0].bytesperline;
	wanted = pix->plane_fmt[0].sizeimage;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		size = mfc_enc_dst_size(pix->width, pix->height, codec->ten_bit &&
					to_enc(ctx)->fmt->ten_bit);
		pix->plane_fmt[0].sizeimage =
			PAGE_ALIGN(clamp(wanted, size, MFC_ENC_DST_SIZE_MAX));
		/* The colours are those of the source */
		mfc_enc_fill_colour(ctx, pix);
		return 0;
	}

	fmt = mfc_enc_find_fmt(ctx->codec, pix->pixelformat);
	if (!fmt) {
		fmt = &mfc_enc_fmts[0];
		pix->pixelformat = fmt->fourcc;
	}
	stride = clamp(stride, pix->width * fmt->bytes, MFC_MAX_WIDTH * 2 * fmt->bytes);
	stride = mfc_enc_stride(fmt, stride);
	pix->plane_fmt[0].bytesperline = stride;
	pix->plane_fmt[0].sizeimage = mfc_enc_layout(fmt, stride, pix->height, strides, offsets);
	return 0;
}

static void mfc_enc_set_raw(struct mfc_enc *enc, const struct mfc_enc_fmt *fmt, u32 width,
			    u32 height, u32 stride)
{
	struct mfc_ctx *ctx = &enc->ctx;

	enc->fmt = fmt;
	ctx->ten_bit = fmt->ten_bit;
	ctx->width = width;
	ctx->height = height;
	ctx->stride = stride;
	ctx->crop = (struct v4l2_rect) { 0, 0, width, height };
}

static int mfc_enc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mfc_ctx *ctx = file_to_mfc(file);
	struct mfc_enc *enc = to_enc(ctx);
	const struct mfc_enc_fmt *fmt;
	int ret;

	guard(mutex)(&ctx->lock);
	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	ret = mfc_enc_try_fmt(file, priv, f);
	if (ret)
		return ret;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		mfc_enc_set_raw(enc, mfc_enc_find_fmt(ctx->codec, pix->pixelformat), pix->width,
				pix->height, pix->plane_fmt[0].bytesperline);
		ctx->colorspace = pix->colorspace;
		ctx->xfer = pix->xfer_func;
		ctx->ycbcr = pix->ycbcr_enc;
		ctx->quant = pix->quantization;
		if (!vb2_is_busy(mfc_dst_vq(ctx)))
			enc->dst_size = max(enc->dst_size,
					    PAGE_ALIGN(mfc_enc_dst_size(ctx->width, ctx->height,
									ctx->ten_bit)));
	} else {
		const struct mfc_codec *codec = mfc_enc_find_codec(pix->pixelformat);
		bool fits = ctx->crop.width >= codec->min_size &&
			    ctx->crop.height >= codec->min_size &&
			    (codec->ten_bit || !ctx->ten_bit);

		/* A new codec or size also resets the format of the source */
		if (vb2_is_busy(mfc_src_vq(ctx))) {
			if (!fits)
				return -EBUSY;
			pix->width = ctx->width;
			pix->height = ctx->height;
		}
		ctx->codec = codec;
		enc->dst_size = pix->plane_fmt[0].sizeimage;
		if (!vb2_is_busy(mfc_src_vq(ctx))) {
			fmt = mfc_enc_find_fmt(ctx->codec, enc->fmt->fourcc) ?: &mfc_enc_fmts[0];
			if (!fits || fmt != enc->fmt || pix->width != ctx->width ||
			    pix->height != ctx->height)
				mfc_enc_set_raw(enc, fmt, pix->width, pix->height,
						mfc_enc_stride(fmt, pix->width * fmt->bytes));
		}
	}
	mfc_enc_update_bit_rate(enc);
	mfc_enc_update_level(enc, false);
	return 0;
}

static int mfc_enc_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct mfc_ctx *ctx = file_to_mfc(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect) { 0, 0, ctx->width, ctx->height };
		return 0;
	}
	return -EINVAL;
}

static int mfc_enc_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct mfc_ctx *ctx = file_to_mfc(file);
	u32 min = ctx->codec->min_size;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	guard(mutex)(&ctx->lock);
	if (vb2_is_streaming(mfc_src_vq(ctx)))
		return -EBUSY;

	s->r.width = ALIGN(clamp_t(u32, s->r.width, min, ctx->width), 2);
	s->r.height = ALIGN(clamp_t(u32, s->r.height, min, ctx->height), 2);
	s->r.left = ALIGN_DOWN(clamp_t(s32, s->r.left, 0, ctx->width - s->r.width),
			       MFC_ENC_CROP_ALIGN);
	s->r.top = ALIGN_DOWN(clamp_t(s32, s->r.top, 0, ctx->height - s->r.height),
			      MFC_ENC_CROP_ALIGN);
	ctx->crop = s->r;
	mfc_enc_update_bit_rate(to_enc(ctx));
	mfc_enc_update_level(to_enc(ctx), false);
	return 0;
}

static int mfc_enc_g_parm(struct file *file, void *priv, struct v4l2_streamparm *parm)
{
	struct mfc_enc *enc = to_enc(file_to_mfc(file));

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;
	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe = enc->interval;
	return 0;
}

static int mfc_enc_s_parm(struct file *file, void *priv, struct v4l2_streamparm *parm)
{
	struct v4l2_fract *t = &parm->parm.output.timeperframe;
	struct mfc_enc *enc = to_enc(file_to_mfc(file));

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;

	if (!t->numerator || !t->denominator)
		*t = (struct v4l2_fract) { 1, MFC_ENC_DEFAULT_FPS };
	else if ((u64)t->numerator * MFC_ENC_MAX_FPS < t->denominator)
		*t = (struct v4l2_fract) { 1, MFC_ENC_MAX_FPS };
	else if (t->numerator > t->denominator)
		*t = (struct v4l2_fract) { 1, 1 };
	guard(mutex)(&enc->ctx.lock);
	/* The running job reads it */
	mutex_lock(&enc->ctx.mdev->hw_lock);
	enc->interval = *t;
	enc->interval_set = true;
	mutex_unlock(&enc->ctx.mdev->hw_lock);
	set_bit(MFC_E_CHANGE_FRAME_RATE, &enc->changed);
	if (!vb2_is_streaming(mfc_src_vq(&enc->ctx)))
		mfc_enc_update_level(enc, false);
	return mfc_enc_g_parm(file, priv, parm);
}

static int mfc_enc_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *cmd)
{
	struct mfc_ctx *ctx = file_to_mfc(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	guard(mutex)(&ctx->lock);
	if (cmd->cmd == V4L2_ENC_CMD_START)
		mfc_restart(ctx);
	else
		mfc_drain_start(ctx);
	v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return 0;
}

static int mfc_enc_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops mfc_enc_ioctl_ops = {
	.vidioc_querycap = mfc_enc_querycap,
	.vidioc_enum_fmt_vid_cap = mfc_enc_enum_fmt,
	.vidioc_enum_fmt_vid_out = mfc_enc_enum_fmt,
	.vidioc_enum_framesizes = mfc_enc_enum_framesizes,
	.vidioc_enum_frameintervals = mfc_enc_enum_frameintervals,
	.vidioc_g_fmt_vid_cap_mplane = mfc_enc_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = mfc_enc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = mfc_enc_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = mfc_enc_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = mfc_enc_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = mfc_enc_s_fmt,
	.vidioc_g_selection = mfc_enc_g_selection,
	.vidioc_s_selection = mfc_enc_s_selection,
	.vidioc_g_parm = mfc_enc_g_parm,
	.vidioc_s_parm = mfc_enc_s_parm,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = mfc_enc_encoder_cmd,
	.vidioc_subscribe_event = mfc_enc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- controls ---- */

/* Most controls are only read when a stream starts, see mfc_enc_set_params() */
static int mfc_enc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mfc_ctx *ctx = container_of(ctrl->handler, struct mfc_ctx, hdl);
	struct mfc_enc *enc = to_enc(ctx);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		enc->force_key = true;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		enc->bit_rate_set = true;
		set_bit(MFC_E_CHANGE_BIT_RATE, &enc->changed);
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		set_bit(MFC_E_CHANGE_GOP, &enc->changed);
		break;
	case V4L2_CID_MPEG_VIDEO_B_FRAMES:
		return __v4l2_ctrl_s_ctrl(ctx->ctrl_min_bufs, ctrl->val ? ctrl->val + 2 : 1);
	}
	return 0;
}

static const struct v4l2_ctrl_ops mfc_enc_ctrl_ops = {
	.s_ctrl = mfc_enc_s_ctrl,
};

static int mfc_enc_ctrls(struct mfc_ctx *ctx)
{
	static const struct {
		u32 id;
		s32 min, max, def;
	} std[] = {
		{ V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, 4, 1 },
		{ V4L2_CID_MPEG_VIDEO_BITRATE, 10000, 240000000, 22000000 },
		{ V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY, 0, 100, 57 },
		{ V4L2_CID_MPEG_VIDEO_GOP_SIZE, 0, 0x3fffffff, 30 },
		{ V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 2, 0 },
		{ V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1 },
		{ V4L2_CID_MPEG_VIDEO_MB_RC_ENABLE, 0, 1, 1 },
		{ V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0 },
		{ V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HEADER, 0, 1, 0 },
		{ V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 0, 1, 0 },
		{ V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 0, 51, 29 },
		{ V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP, 0, 51, 30 },
		{ V4L2_CID_MPEG_VIDEO_H264_B_FRAME_QP, 0, 51, 32 },
		{ V4L2_CID_MPEG_VIDEO_H264_MIN_QP, 0, 51, 5 },
		{ V4L2_CID_MPEG_VIDEO_H264_MAX_QP, 0, 51, 50 },
		{ V4L2_CID_MPEG_VIDEO_H264_8X8_TRANSFORM, 0, 1, 1 },
		{ V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_ALPHA, -6, 6, 0 },
		{ V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_BETA, -6, 6, 0 },
		{ V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP, 0, 51, 29 },
		{ V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP, 0, 51, 30 },
		{ V4L2_CID_MPEG_VIDEO_HEVC_B_FRAME_QP, 0, 51, 32 },
		{ V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP, 0, 51, 0 },
		{ V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP, 0, 51, 50 },
	};
	static const struct {
		u32 id;
		u8 max, def;
		u64 menu;		/* 0: all up to the maximum */
	} menus[] = {
		{ V4L2_CID_MPEG_VIDEO_BITRATE_MODE, V4L2_MPEG_VIDEO_BITRATE_MODE_CQ,
		  V4L2_MPEG_VIDEO_BITRATE_MODE_VBR },
		/* FFmpeg takes a header of its own for a picture */
		{ V4L2_CID_MPEG_VIDEO_HEADER_MODE,
		  V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
		  V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
		  BIT(V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME) },
		{ V4L2_CID_MPEG_VIDEO_H264_PROFILE, V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
		  V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
		  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
		  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
		  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
		  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH) },
		{ V4L2_CID_MPEG_VIDEO_H264_LEVEL, V4L2_MPEG_VIDEO_H264_LEVEL_5_2,
		  V4L2_MPEG_VIDEO_H264_LEVEL_4_0 },
		{ V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
		  V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC,
		  V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC },
		{ V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE,
		  V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED_AT_SLICE_BOUNDARY,
		  V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_ENABLED },
		{ V4L2_CID_MPEG_VIDEO_HEVC_PROFILE, V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
		  V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
		  BIT(V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN) |
		  BIT(V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10) },
		{ V4L2_CID_MPEG_VIDEO_HEVC_LEVEL, V4L2_MPEG_VIDEO_HEVC_LEVEL_6,
		  V4L2_MPEG_VIDEO_HEVC_LEVEL_4 },
		{ V4L2_CID_MPEG_VIDEO_HEVC_TIER, V4L2_MPEG_VIDEO_HEVC_TIER_HIGH,
		  V4L2_MPEG_VIDEO_HEVC_TIER_MAIN },
		{ V4L2_CID_MPEG_VIDEO_VP8_PROFILE, V4L2_MPEG_VIDEO_VP8_PROFILE_0,
		  V4L2_MPEG_VIDEO_VP8_PROFILE_0 },
		{ V4L2_CID_MPEG_VIDEO_VP9_PROFILE, V4L2_MPEG_VIDEO_VP9_PROFILE_2,
		  V4L2_MPEG_VIDEO_VP9_PROFILE_0,
		  BIT(V4L2_MPEG_VIDEO_VP9_PROFILE_0) | BIT(V4L2_MPEG_VIDEO_VP9_PROFILE_2) },
	};
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;
	unsigned int i;

	v4l2_ctrl_handler_init(hdl, ARRAY_SIZE(std) + ARRAY_SIZE(menus));
	for (i = 0; i < ARRAY_SIZE(std); i++)
		v4l2_ctrl_new_std(hdl, &mfc_enc_ctrl_ops, std[i].id, std[i].min, std[i].max,
				  std[i].max > std[i].min, std[i].def);
	for (i = 0; i < ARRAY_SIZE(menus); i++)
		v4l2_ctrl_new_std_menu(hdl, &mfc_enc_ctrl_ops, menus[i].id, menus[i].max,
				       menus[i].menu ? ~menus[i].menu : 0, menus[i].def);
	if (hdl->error)
		return hdl->error;

	ctx->ctrl_min_bufs = v4l2_ctrl_find(hdl, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT);
	/* Setting the value it has is a choice, too */
	v4l2_ctrl_find(hdl, V4L2_CID_MPEG_VIDEO_BITRATE)->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	return 0;
}

/* ---- open, close ---- */

static int mfc_enc_open(struct file *file)
{
	struct mfc_enc *enc;
	int ret;

	enc = kzalloc_obj(*enc);
	if (!enc)
		return -ENOMEM;

	INIT_LIST_HEAD(&enc->held);
	enc->interval = (struct v4l2_fract) { 1, MFC_ENC_DEFAULT_FPS };
	enc->ctx.codec = &mfc_enc_codecs[0];
	enc->ctx.colorspace = V4L2_COLORSPACE_REC709;
	mfc_enc_set_raw(enc, &mfc_enc_fmts[0], 1920, 1080, 1920);
	enc->dst_size = PAGE_ALIGN(mfc_enc_dst_size(1920, 1080, false));

	ret = mfc_ctx_init(&enc->ctx, video_drvdata(file), file, &mfc_enc_ops, mfc_enc_ctrls,
			   mfc_enc_queue_init);
	if (ret)
		kfree(enc);
	else
		enc->bit_rate_set = false;
	return ret;
}

static int mfc_enc_release(struct file *file)
{
	struct mfc_enc *enc = to_enc(file_to_mfc(file));

	mfc_ctx_release(&enc->ctx, file);
	kfree(enc);
	return 0;
}

static const struct v4l2_file_operations mfc_enc_fops = {
	.owner = THIS_MODULE,
	.open = mfc_enc_open,
	.release = mfc_enc_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

int mfc_enc_register(struct mfc_dev *mdev)
{
	return mfc_video_register(mdev, &mdev->vdev_enc, "gs101-mfc-enc", &mfc_enc_fops,
				  &mfc_enc_ioctl_ops);
}

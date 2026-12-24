// SPDX-License-Identifier: GPL-2.0-only
/*
 * V4L2 layer of the gs101 CSIS (camera K.4): subdev with sink (sensor) and
 * source (video node), formats via the subdev state API. The source always
 * follows the sink; the receiver does not convert, it writes packed RAW10.
 * Plus the video node (MC-centric, vb2-dma-contig) in continuous mode: after
 * every DMA FRAME_END the active buffer goes to vb2 and the next one is
 * loaded; without a free buffer the active one stays (frame dropped), so that
 * a returned buffer is never written to.
 *
 * Local for the Pixel 6, not for upstream.
 */

#include <linux/media-bus-format.h>
#include <linux/seq_file.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#include "gs101_csis.h"
#include "gs101_csis_hw.h"

static const struct v4l2_mbus_framefmt gs101_csis_default_fmt = {
	.width = 3280,
	.height = 2464,
	.code = MEDIA_BUS_FMT_SRGGB10_1X10,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_RAW,
	.ycbcr_enc = V4L2_YCBCR_ENC_601,
	.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	.xfer_func = V4L2_XFER_FUNC_NONE,
};

static int gs101_csis_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	*v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SINK) = gs101_csis_default_fmt;
	*v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SOURCE) = gs101_csis_default_fmt;
	return 0;
}

static int gs101_csis_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad == GS101_CSIS_PAD_SOURCE) {
		if (code->index)
			return -EINVAL;
		code->code = v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SINK)->code;
		return 0;
	}
	code->code = gs101_csis_fmt_enum(code->index);
	return code->code ? 0 : -EINVAL;
}

static int gs101_csis_set_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct gs101_csis *c = v4l2_get_subdevdata(sd);
	struct v4l2_mbus_framefmt *f = &fmt->format;

	/* The source follows the sink */
	if (fmt->pad == GS101_CSIS_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, fmt);
	/* stream_on checks the dimensions again against buffers and sensor */
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    (READ_ONCE(c->streaming) || READ_ONCE(c->video_on)))
		return -EBUSY;

	gs101_csis_fmt_adjust(&f->code, &f->width, &f->height);
	f->field = V4L2_FIELD_NONE;
	f->colorspace = V4L2_COLORSPACE_RAW;
	f->ycbcr_enc = V4L2_YCBCR_ENC_601;
	f->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	f->xfer_func = V4L2_XFER_FUNC_NONE;
	*v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SINK) = *f;
	*v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SOURCE) = *f;
	return 0;
}

static const struct v4l2_subdev_pad_ops gs101_csis_pad_ops = {
	.enum_mbus_code = gs101_csis_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gs101_csis_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops gs101_csis_sd_ops = {
	.pad = &gs101_csis_pad_ops,
};

static const struct v4l2_subdev_internal_ops gs101_csis_internal_ops = {
	.init_state = gs101_csis_init_state,
};

/* Aktivierter Sensor-Link an der Senke = aktiver Sensor (K.6) */
static int gs101_csis_link_setup(struct media_entity *entity,
				 const struct media_pad *local,
				 const struct media_pad *remote, u32 flags)
{
	struct gs101_csis *c = v4l2_get_subdevdata(media_entity_to_v4l2_subdev(entity));

	if (local->index != GS101_CSIS_PAD_SINK ||
	    !is_media_entity_v4l2_subdev(remote->entity))
		return 0;

	return gs101_csis_select_sensor(c, media_entity_to_v4l2_subdev(remote->entity),
					flags & MEDIA_LNK_FL_ENABLED);
}

static const struct media_entity_operations gs101_csis_entity_ops = {
	.link_setup = gs101_csis_link_setup,
	.link_validate = v4l2_subdev_link_validate,
};

/* Create the subdev with both pads (before v4l2_device_register_subdev) */
int gs101_csis_subdev_init(struct gs101_csis *c)
{
	int ret;

	v4l2_subdev_init(&c->sd, &gs101_csis_sd_ops);
	c->sd.internal_ops = &gs101_csis_internal_ops;
	c->sd.owner = THIS_MODULE;
	c->sd.dev = c->dev;
	strscpy(c->sd.name, "gs101-csis", sizeof(c->sd.name));
	c->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	c->sd.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	c->sd.entity.ops = &gs101_csis_entity_ops;
	v4l2_set_subdevdata(&c->sd, c);
	c->pads[GS101_CSIS_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	c->pads[GS101_CSIS_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&c->sd.entity, GS101_CSIS_PADS, c->pads);
	if (ret)
		return ret;
	ret = v4l2_subdev_init_finalize(&c->sd);
	if (ret)
		media_entity_cleanup(&c->sd.entity);
	return ret;
}

void gs101_csis_subdev_cleanup(struct gs101_csis *c)
{
	v4l2_subdev_cleanup(&c->sd);
	media_entity_cleanup(&c->sd.entity);
}

/* ------------------------------------------------------------------ */
/* Videoknoten                                                         */


static struct gs101_csis_buffer *to_csis_buf(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct gs101_csis_buffer, vb);
}

/*
 * Adjust the pixel format to what is supported, fill bytesperline/sizeimage.
 * If the active sensor sends PD lines in this format (GN1, K.6e), they are in
 * the same buffer after the frame: sizeimage > bytesperline * height.
 */
static void gs101_csis_video_adjust(struct gs101_csis *c, struct v4l2_pix_format *pix,
				    u32 *pd_w, u32 *pd_h)
{
	u32 code = gs101_csis_fmt_code(pix->pixelformat);

	gs101_csis_fmt_adjust(&code, &pix->width, &pix->height);
	gs101_csis_fmt_info(code, &pix->pixelformat);
	pix->bytesperline = gs101_csis_video_stride(pix->width, pix->bytesperline);
	mutex_lock(&c->lock);
	gs101_csis_sensor_pd(c, pix->width, pix->height, pd_w, pd_h);
	mutex_unlock(&c->lock);
	pix->sizeimage = gs101_csis_pd_sizeimage(pix, *pd_w, *pd_h);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gs101_csis_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				  unsigned int *nplanes, unsigned int sizes[],
				  struct device *alloc_devs[])
{
	struct gs101_csis *c = vb2_get_drv_priv(q);

	/*
	 * Cached CPU mapping, vb2 maintains the cache on QBUF/DQBUF: libcamera's
	 * software ISP reads the raw frame with the CPU; from uncached memory
	 * its statistics needed 116 ms per frame (r140, GPU debayer only
	 * ~20 fps). Without an IOMMU the buffer stays one block
	 * (dma_alloc_noncontiguous). vb2 thus rejects CREATE_BUFS without the
	 * NON_COHERENT flag on top of existing buffers (libcamera uses REQBUFS).
	 */
	if (q->memory == VB2_MEMORY_MMAP)
		q->non_coherent_mem = 1;

	/* Guard zone: small overflows stay in the own buffer (review K.3 I1) */
	if (*nplanes) {
		/* CREATE_BUFS with sizeimage from G_FMT: add the guard zone ourselves (M5) */
		if (*nplanes != 1 || sizes[0] < c->vfmt.sizeimage)
			return -EINVAL;
		sizes[0] = max(sizes[0], gs101_csis_buf_size(&c->vfmt));
		return 0;
	}
	*nplanes = 1;
	sizes[0] = gs101_csis_buf_size(&c->vfmt);
	return 0;
}

static int gs101_csis_buf_prepare(struct vb2_buffer *vb)
{
	struct gs101_csis *c = vb2_get_drv_priv(vb->vb2_queue);

	/* DMABUF/CREATE_BUFS also only with guard zone (security review K.4) */
	if (vb2_plane_size(vb, 0) < gs101_csis_buf_size(&c->vfmt))
		return -EINVAL;
	/* Die WDMA adressiert 32 Bit (SysMMU im Durchlass) */
	if (upper_32_bits(vb2_dma_contig_plane_dma_addr(vb, 0)))
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, c->vfmt.sizeimage);
	return 0;
}

static void gs101_csis_buf_queue(struct vb2_buffer *vb)
{
	struct gs101_csis *c = vb2_get_drv_priv(vb->vb2_queue);
	unsigned long flags;

	spin_lock_irqsave(&c->buf_lock, flags);
	list_add_tail(&to_csis_buf(vb)->list, &c->buf_list);
	spin_unlock_irqrestore(&c->buf_lock, flags);
}

/* Return all buffers to vb2 (DMA stopped) */
static void gs101_csis_return_buffers(struct gs101_csis *c, enum vb2_buffer_state state)
{
	struct gs101_csis_buffer *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&c->buf_lock, flags);
	buf = c->ring.active;
	if (buf && buf != c->ring.next)
		list_add(&buf->list, &c->buf_list);
	buf = c->ring.next;
	if (buf)
		list_add(&buf->list, &c->buf_list);
	c->ring = (struct gs101_csis_ring){};
	list_for_each_entry_safe(buf, tmp, &c->buf_list, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&c->buf_lock, flags);
}

static int gs101_csis_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct gs101_csis *c = vb2_get_drv_priv(q);
	struct gs101_csis_buffer *buf;
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt mf;
	unsigned long flags;
	int ret;

	ret = video_device_pipeline_start(&c->vdev, &c->pipe);
	if (ret)
		goto err_return;
	state = v4l2_subdev_lock_and_get_active_state(&c->sd);
	mf = *v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SINK);
	v4l2_subdev_unlock_state(state);

	spin_lock_irqsave(&c->buf_lock, flags);
	buf = list_first_entry(&c->buf_list, struct gs101_csis_buffer, list);
	list_del(&buf->list);
	c->ring.next = buf;
	c->sequence = 0;
	c->frames_done = 0;
	c->frames_dropped = 0;
	spin_unlock_irqrestore(&c->buf_lock, flags);

	ret = gs101_csis_stream_video(c, &mf);
	if (ret)
		goto err_pipe;
	return 0;

err_pipe:
	video_device_pipeline_stop(&c->vdev);
err_return:
	gs101_csis_return_buffers(c, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void gs101_csis_stop_streaming(struct vb2_queue *q)
{
	struct gs101_csis *c = vb2_get_drv_priv(q);

	gs101_csis_stream_video(c, NULL);		/* DMA stopped afterwards */
	gs101_csis_return_buffers(c, VB2_BUF_STATE_ERROR);
	video_device_pipeline_stop(&c->vdev);
}

static const struct vb2_ops gs101_csis_vb2_ops = {
	.queue_setup = gs101_csis_queue_setup,
	.buf_prepare = gs101_csis_buf_prepare,
	.buf_queue = gs101_csis_buf_queue,
	.start_streaming = gs101_csis_start_streaming,
	.stop_streaming = gs101_csis_stop_streaming,
};

/*
 * From the link IRQ at FRAME_START, ts = timestamp of the FS. The WDMA
 * takes over the loaded address at frame end: loaded at FRAME_END it came
 * too late in 10-25 % of cases, a whole frame went into the already returned
 * buffer (r139, scripts/v4l2-luecke.py). At frame start the frame end is
 * a full frame time away, the previous frame is complete in the buffer.
 */
void gs101_csis_video_frame_start(struct gs101_csis *c, u64 ts)
{
	struct gs101_csis_buffer *free, *active;
	struct gs101_csis_ring_step s;

	spin_lock(&c->buf_lock);
	if (!c->dma_stream || c->dma_fault || !c->ring.next) {
		spin_unlock(&c->buf_lock);
		return;
	}
	free = list_first_entry_or_null(&c->buf_list, struct gs101_csis_buffer, list);
	s = gs101_csis_ring_fs(&c->ring, free);
	if (s.take) {
		list_del(&free->list);
		gs101_csis_dma_next(c, vb2_dma_contig_plane_dma_addr(&free->vb.vb2_buf, 0));
	}
	active = c->ring.active;
	active->vb.vb2_buf.timestamp = ts;
	active->vb.sequence = c->sequence++;
	c->frames_done += !!s.done;
	c->frames_dropped += s.dropped;
	spin_unlock(&c->buf_lock);

	if (s.done) {
		struct gs101_csis_buffer *done = s.done;

		done->vb.field = V4L2_FIELD_NONE;
		vb2_buffer_done(&done->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}
}

/*
 * Start address for stream_on (c->lock held, ring.next set). After
 * suspend the frame in ring.active is incomplete: back into the list.
 */
dma_addr_t gs101_csis_video_arm_addr(struct gs101_csis *c)
{
	struct gs101_csis_buffer *active, *next;
	unsigned long flags;

	spin_lock_irqsave(&c->buf_lock, flags);
	active = c->ring.active;
	next = c->ring.next;
	if (active && active != next)
		list_add(&active->list, &c->buf_list);
	c->ring.active = NULL;
	c->ring.first = true;
	spin_unlock_irqrestore(&c->buf_lock, flags);
	return vb2_dma_contig_plane_dma_addr(&next->vb.vb2_buf, 0);
}

void gs101_csis_show_video_counters(struct gs101_csis *c, struct seq_file *s)
{
	unsigned long flags;

	spin_lock_irqsave(&c->buf_lock, flags);
	seq_printf(s, "Video %s: %ux%u %p4cc, Bilder %u, fertig %llu, verworfen %llu%s\n",
		   c->video_on ? "an" : "aus", c->vfmt.width, c->vfmt.height,
		   &c->vfmt.pixelformat, c->sequence, c->frames_done,
		   c->frames_dropped, c->dma_fault ? ", DMA nach Bildfehler angehalten" : "");
	spin_unlock_irqrestore(&c->buf_lock, flags);
}

static int gs101_csis_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "gs101-csis", sizeof(cap->driver));
	strscpy(cap->card, "gs101-csis", sizeof(cap->card));
	return 0;
}

static int gs101_csis_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	u32 code = f->mbus_code;

	if (code) {
		if (f->index || gs101_csis_fmt_info(code, &f->pixelformat))
			return -EINVAL;
		return 0;
	}
	code = gs101_csis_fmt_enum(f->index);
	return code ? gs101_csis_fmt_info(code, &f->pixelformat) : -EINVAL;
}

static int gs101_csis_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct gs101_csis *c = video_drvdata(file);

	f->fmt.pix = c->vfmt;
	return 0;
}

static int gs101_csis_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct gs101_csis *c = video_drvdata(file);
	u32 pd_w, pd_h;

	gs101_csis_video_adjust(c, &f->fmt.pix, &pd_w, &pd_h);
	return 0;
}

static int gs101_csis_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct gs101_csis *c = video_drvdata(file);

	if (vb2_is_busy(&c->queue))
		return -EBUSY;
	gs101_csis_video_adjust(c, &f->fmt.pix, &c->vfmt_pd_w, &c->vfmt_pd_h);
	c->vfmt = f->fmt.pix;
	return 0;
}

static int gs101_csis_enum_framesizes(struct file *file, void *fh,
				      struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !gs101_csis_fmt_code(fsize->pixel_format))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = GS101_CSIS_MIN_SIZE;
	fsize->stepwise.max_width = GS101_CSIS_MAX_SIZE;
	fsize->stepwise.step_width = 4;
	fsize->stepwise.min_height = GS101_CSIS_MIN_SIZE;
	fsize->stepwise.max_height = GS101_CSIS_MAX_SIZE;
	fsize->stepwise.step_height = 1;
	return 0;
}

static const struct v4l2_ioctl_ops gs101_csis_ioctl_ops = {
	.vidioc_querycap = gs101_csis_querycap,
	.vidioc_enum_fmt_vid_cap = gs101_csis_enum_fmt,
	.vidioc_g_fmt_vid_cap = gs101_csis_g_fmt,
	.vidioc_try_fmt_vid_cap = gs101_csis_try_fmt,
	.vidioc_s_fmt_vid_cap = gs101_csis_s_fmt,
	.vidioc_enum_framesizes = gs101_csis_enum_framesizes,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations gs101_csis_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/* The subdev's source must match the video node's format (else -EPIPE) */
static int gs101_csis_video_link_validate(struct media_link *link)
{
	struct video_device *vdev = media_entity_to_video_device(link->sink->entity);
	struct gs101_csis *c = video_get_drvdata(vdev);
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt mf;
	u32 pix;

	state = v4l2_subdev_lock_and_get_active_state(&c->sd);
	mf = *v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SOURCE);
	v4l2_subdev_unlock_state(state);
	if (gs101_csis_fmt_info(mf.code, &pix) || pix != c->vfmt.pixelformat ||
	    mf.width != c->vfmt.width || mf.height != c->vfmt.height) {
		dev_dbg(c->dev, "Format passt nicht: Quelle %ux%u 0x%x, Video %ux%u %p4cc\n",
			mf.width, mf.height, mf.code, c->vfmt.width, c->vfmt.height,
			&c->vfmt.pixelformat);
		return -EPIPE;
	}
	return 0;
}

static const struct media_entity_operations gs101_csis_video_entity_ops = {
	.link_validate = gs101_csis_video_link_validate,
};

/* Create the video node and link it to the subdev's source */
int gs101_csis_video_register(struct gs101_csis *c)
{
	struct video_device *vdev = &c->vdev;
	struct vb2_queue *q = &c->queue;
	int ret;

	mutex_init(&c->vlock);
	spin_lock_init(&c->buf_lock);
	INIT_LIST_HEAD(&c->buf_list);
	c->vfmt.width = 3280;
	c->vfmt.height = 2464;
	c->vfmt.pixelformat = V4L2_PIX_FMT_SRGGB10P;
	c->vfmt.bytesperline = gs101_csis_dma_stride(c->vfmt.width);
	c->vfmt.sizeimage = c->vfmt.bytesperline * c->vfmt.height;
	c->vfmt.field = V4L2_FIELD_NONE;
	c->vfmt.colorspace = V4L2_COLORSPACE_RAW;
	c->vfmt.ycbcr_enc = V4L2_YCBCR_ENC_601;
	c->vfmt.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	c->vfmt.xfer_func = V4L2_XFER_FUNC_NONE;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = c;
	q->buf_struct_size = sizeof(struct gs101_csis_buffer);
	q->ops = &gs101_csis_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
	q->min_queued_buffers = 2;		/* a single buffer would never come back (M4) */
	q->lock = &c->vlock;
	q->dev = c->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	strscpy(vdev->name, "gs101-csis-video", sizeof(vdev->name));
	vdev->fops = &gs101_csis_fops;
	vdev->ioctl_ops = &gs101_csis_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &c->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &c->vlock;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	vdev->entity.ops = &gs101_csis_video_entity_ops;
	video_set_drvdata(vdev, c);
	c->vpad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	ret = media_entity_pads_init(&vdev->entity, 1, &c->vpad);
	if (ret)
		return ret;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_entity;
	ret = media_create_pad_link(&c->sd.entity, GS101_CSIS_PAD_SOURCE, &vdev->entity, 0,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		goto err_vdev;
	return 0;

err_vdev:
	video_unregister_device(vdev);
err_entity:
	media_entity_cleanup(&vdev->entity);
	return ret;
}

void gs101_csis_video_unregister(struct gs101_csis *c)
{
	/* stops a running stream and frees the buffers */
	vb2_video_unregister_device(&c->vdev);
	media_entity_cleanup(&c->vdev.entity);
}

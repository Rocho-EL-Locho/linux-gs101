// SPDX-License-Identifier: GPL-2.0-only
/*
 * V4L2-Schicht des gs101-CSIS (Kamera K.4): Subdev mit Senke (Sensor) und
 * Quelle (Videoknoten), Formate über die Subdev-State-API. Die Quelle folgt
 * immer der Senke; der Empfänger wandelt nicht, er schreibt RAW10 gepackt.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */

#include <linux/media-bus-format.h>
#include <media/v4l2-subdev.h>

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

	/* Die Quelle folgt der Senke */
	if (fmt->pad == GS101_CSIS_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, fmt);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && READ_ONCE(c->streaming))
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

static const struct media_entity_operations gs101_csis_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* Subdev mit beiden Pads anlegen (vor v4l2_device_register_subdev) */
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

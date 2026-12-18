// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX386 (Pixel 6 ultrawide, local, postmarketOS, camera K.6a).
 *
 * Structure after the imx355 driver. Register and mode values from Google's
 * camera HAL (REA, docs/kamera/k6/2026-10-25-k6-rea-sensoren.md): init without
 * phase AF, modes of the standard variant with 774.144 MHz link frequency
 * (4 lanes D-PHY), MCLK 24.576 MHz, RAW10.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>

#define IMX386_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX386_MODE_STANDBY		0x00
#define IMX386_MODE_STREAMING		0x01

#define IMX386_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX386_CHIP_ID			0x0386

/* Temperature sensor; the HAL enables it before stream start */
#define IMX386_REG_TEMP_CTRL		CCI_REG8(0x0138)

#define IMX386_REG_FLL			CCI_REG16(0x0340)
#define IMX386_FLL_MAX			0xffff

#define IMX386_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX386_EXPOSURE_MIN		1
#define IMX386_EXPOSURE_OFFSET		20
#define IMX386_EXPOSURE_DEFAULT		0x0400

/* Analog gain = 512 / (512 - code), 1..16x */
#define IMX386_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX386_ANA_GAIN_MIN		0
#define IMX386_ANA_GAIN_MAX		480
#define IMX386_ANA_GAIN_DEFAULT		0

/* Digital gain = code / 256 per colour (Gr, R, B, Gb) */
#define IMX386_REG_DIG_GAIN_GR		CCI_REG16(0x020e)
#define IMX386_REG_DIG_GAIN_R		CCI_REG16(0x0210)
#define IMX386_REG_DIG_GAIN_B		CCI_REG16(0x0212)
#define IMX386_REG_DIG_GAIN_GB		CCI_REG16(0x0214)
#define IMX386_DGTL_GAIN_MIN		256
#define IMX386_DGTL_GAIN_MAX		3404	/* 13,3x laut HAL */
#define IMX386_DGTL_GAIN_DEFAULT	256

#define IMX386_REG_TEST_PATTERN		CCI_REG8(0x0601)

#define IMX386_PIXEL_ARRAY_WIDTH	4032
#define IMX386_PIXEL_ARRAY_HEIGHT	3016

#define IMX386_LINK_FREQ		774144000ULL
#define IMX386_LANES			4
/* Generated with tools/lyric-tuning/k6_imx386_c.py from Google's HAL (REA K.6) */

static const struct cci_reg_sequence imx386_init_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x93 },
	{ CCI_REG8(0x3a7d), 0x00 },
	{ CCI_REG8(0x3a7e), 0x03 },
	{ CCI_REG8(0x3a7f), 0x05 },
	{ CCI_REG8(0x3100), 0x00 },
	{ CCI_REG8(0x3101), 0x40 },
	{ CCI_REG8(0x3102), 0x00 },
	{ CCI_REG8(0x3103), 0x10 },
	{ CCI_REG8(0x3104), 0x01 },
	{ CCI_REG8(0x3105), 0xe8 },
	{ CCI_REG8(0x3106), 0x01 },
	{ CCI_REG8(0x3107), 0xf0 },
	{ CCI_REG8(0x3150), 0x04 },
	{ CCI_REG8(0x3151), 0x03 },
	{ CCI_REG8(0x3152), 0x02 },
	{ CCI_REG8(0x3153), 0x01 },
	{ CCI_REG8(0x5a86), 0x00 },
	{ CCI_REG8(0x5a87), 0x82 },
	{ CCI_REG8(0x5d1a), 0x00 },
	{ CCI_REG8(0x5d95), 0x02 },
	{ CCI_REG8(0x5e1b), 0x00 },
	{ CCI_REG8(0x5f5a), 0x00 },
	{ CCI_REG8(0x5f5b), 0x04 },
	{ CCI_REG8(0x682c), 0x31 },
	{ CCI_REG8(0x6831), 0x31 },
	{ CCI_REG8(0x6835), 0x0e },
	{ CCI_REG8(0x6836), 0x31 },
	{ CCI_REG8(0x6838), 0x30 },
	{ CCI_REG8(0x683a), 0x06 },
	{ CCI_REG8(0x683b), 0x33 },
	{ CCI_REG8(0x683d), 0x30 },
	{ CCI_REG8(0x6842), 0x31 },
	{ CCI_REG8(0x6844), 0x31 },
	{ CCI_REG8(0x6847), 0x31 },
	{ CCI_REG8(0x6849), 0x31 },
	{ CCI_REG8(0x684d), 0x0e },
	{ CCI_REG8(0x684e), 0x32 },
	{ CCI_REG8(0x6850), 0x31 },
	{ CCI_REG8(0x6852), 0x06 },
	{ CCI_REG8(0x6853), 0x33 },
	{ CCI_REG8(0x6855), 0x31 },
	{ CCI_REG8(0x685a), 0x32 },
	{ CCI_REG8(0x685c), 0x33 },
	{ CCI_REG8(0x685f), 0x31 },
	{ CCI_REG8(0x6861), 0x33 },
	{ CCI_REG8(0x6865), 0x0d },
	{ CCI_REG8(0x6866), 0x33 },
	{ CCI_REG8(0x6868), 0x31 },
	{ CCI_REG8(0x686b), 0x34 },
	{ CCI_REG8(0x686d), 0x31 },
	{ CCI_REG8(0x6872), 0x32 },
	{ CCI_REG8(0x6877), 0x33 },
	{ CCI_REG8(0x7ff0), 0x01 },
	{ CCI_REG8(0x7ff4), 0x08 },
	{ CCI_REG8(0x7ff5), 0x3c },
	{ CCI_REG8(0x7ffa), 0x01 },
	{ CCI_REG8(0x7ffd), 0x00 },
	{ CCI_REG8(0x831e), 0x00 },
	{ CCI_REG8(0x831f), 0x00 },
	{ CCI_REG8(0x9301), 0xbd },
	{ CCI_REG8(0x9b94), 0x03 },
	{ CCI_REG8(0x9b95), 0x00 },
	{ CCI_REG8(0x9b96), 0x08 },
	{ CCI_REG8(0x9b97), 0x00 },
	{ CCI_REG8(0x9b98), 0x0a },
	{ CCI_REG8(0x9b99), 0x00 },
	{ CCI_REG8(0x9ba7), 0x18 },
	{ CCI_REG8(0x9ba8), 0x18 },
	{ CCI_REG8(0x9d04), 0x08 },
	{ CCI_REG8(0x9d50), 0x8c },
	{ CCI_REG8(0x9d51), 0x64 },
	{ CCI_REG8(0x9d52), 0x50 },
	{ CCI_REG8(0x9e31), 0x04 },
	{ CCI_REG8(0x9e32), 0x04 },
	{ CCI_REG8(0x9e33), 0x04 },
	{ CCI_REG8(0x9e34), 0x04 },
	{ CCI_REG8(0xa200), 0x00 },
	{ CCI_REG8(0xa201), 0x0a },
	{ CCI_REG8(0xa202), 0x00 },
	{ CCI_REG8(0xa203), 0x0a },
	{ CCI_REG8(0xa204), 0x00 },
	{ CCI_REG8(0xa205), 0x0a },
	{ CCI_REG8(0xa206), 0x01 },
	{ CCI_REG8(0xa207), 0xc0 },
	{ CCI_REG8(0xa208), 0x00 },
	{ CCI_REG8(0xa209), 0xc0 },
	{ CCI_REG8(0xa20c), 0x00 },
	{ CCI_REG8(0xa20d), 0x0a },
	{ CCI_REG8(0xa20e), 0x00 },
	{ CCI_REG8(0xa20f), 0x0a },
	{ CCI_REG8(0xa210), 0x00 },
	{ CCI_REG8(0xa211), 0x0a },
	{ CCI_REG8(0xa212), 0x01 },
	{ CCI_REG8(0xa213), 0xc0 },
	{ CCI_REG8(0xa214), 0x00 },
	{ CCI_REG8(0xa215), 0xc0 },
	{ CCI_REG8(0xa300), 0x00 },
	{ CCI_REG8(0xa301), 0x0a },
	{ CCI_REG8(0xa302), 0x00 },
	{ CCI_REG8(0xa303), 0x0a },
	{ CCI_REG8(0xa304), 0x00 },
	{ CCI_REG8(0xa305), 0x0a },
	{ CCI_REG8(0xa306), 0x01 },
	{ CCI_REG8(0xa307), 0xc0 },
	{ CCI_REG8(0xa308), 0x00 },
	{ CCI_REG8(0xa309), 0xc0 },
	{ CCI_REG8(0xa30c), 0x00 },
	{ CCI_REG8(0xa30d), 0x0a },
	{ CCI_REG8(0xa30e), 0x00 },
	{ CCI_REG8(0xa30f), 0x0a },
	{ CCI_REG8(0xa310), 0x00 },
	{ CCI_REG8(0xa311), 0x0a },
	{ CCI_REG8(0xa312), 0x01 },
	{ CCI_REG8(0xa313), 0xc0 },
	{ CCI_REG8(0xa314), 0x00 },
	{ CCI_REG8(0xa315), 0xc0 },
	{ CCI_REG8(0xbc19), 0x01 },
	{ CCI_REG8(0xbc1c), 0x0a },
	{ CCI_REG8(0x4041), 0x00 },
	{ CCI_REG8(0x300b), 0x01 },
	{ CCI_REG8(0x5adc), 0x00 },
	{ CCI_REG8(0x5add), 0x2c },
	{ CCI_REG8(0x5ade), 0x00 },
	{ CCI_REG8(0x5adf), 0x06 },
	{ CCI_REG8(0x4669), 0xff },
	{ CCI_REG8(0x466a), 0xfe },
	{ CCI_REG8(0x465e), 0x00 },
	{ CCI_REG8(0x4670), 0x00 },
	{ CCI_REG8(0x46d0), 0x09 },
	{ CCI_REG8(0x5c0c), 0x01 },
	{ CCI_REG8(0x5c0d), 0x00 },
	{ CCI_REG8(0x5ade), 0x00 },
	{ CCI_REG8(0x5adf), 0x06 },
	{ CCI_REG8(0x4669), 0xff },
	{ CCI_REG8(0x5c0c), 0x01 },
	{ CCI_REG8(0x5a5f), 0x00 },
	{ CCI_REG8(0x30a0), 0x01 },
	{ CCI_REG8(0x30a1), 0x00 },
};

/* 4032x3016: FLL 3098, LLP 4296, VT 399360000, OP 619320000, 30.007 fps */
static const struct cci_reg_sequence imx386_mode_4032x3016_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xc3 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0xf4 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0x1a },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xc7 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x302e), 0x00 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x0b },
	{ CCI_REG8(0x040f), 0xc8 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x0b },
	{ CCI_REG8(0x034f), 0xc8 },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3030), 0x00 },
	{ CCI_REG8(0x3031), 0x01 },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3047), 0x01 },
	{ CCI_REG8(0x3049), 0x01 },
	{ CCI_REG8(0x30e6), 0x02 },
	{ CCI_REG8(0x30e7), 0x59 },
	{ CCI_REG8(0x4e25), 0x80 },
	{ CCI_REG8(0x663a), 0x02 },
	{ CCI_REG8(0x9311), 0x00 },
	{ CCI_REG8(0xa0cd), 0x19 },
	{ CCI_REG8(0xa0ce), 0x19 },
	{ CCI_REG8(0xa0cf), 0x19 },
};

/* 2016x1508: FLL 1799, LLP 4296, VT 463870000, OP 619320000, 60.021 fps */
static const struct cci_reg_sequence imx386_mode_2016x1508_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x97 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0xf4 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0x07 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xc7 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x302e), 0x01 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0xe0 },
	{ CCI_REG8(0x040e), 0x05 },
	{ CCI_REG8(0x040f), 0xe4 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xe0 },
	{ CCI_REG8(0x034e), 0x05 },
	{ CCI_REG8(0x034f), 0xe4 },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3030), 0x00 },
	{ CCI_REG8(0x3031), 0x01 },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3047), 0x01 },
	{ CCI_REG8(0x3049), 0x01 },
	{ CCI_REG8(0x30e6), 0x00 },
	{ CCI_REG8(0x30e7), 0x00 },
	{ CCI_REG8(0x4e25), 0x80 },
	{ CCI_REG8(0x663a), 0x01 },
	{ CCI_REG8(0x9311), 0x3f },
	{ CCI_REG8(0xa0cd), 0x0a },
	{ CCI_REG8(0xa0ce), 0x0a },
	{ CCI_REG8(0xa0cf), 0x0a },
};

/* 2016x1136: FLL 1273, LLP 4296, VT 328700000, OP 619320000, 60.105 fps */
static const struct cci_reg_sequence imx386_mode_2016x1136_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x6b },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0xf4 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x04 },
	{ CCI_REG8(0x0341), 0xf9 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0x74 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0x53 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x302e), 0x01 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0xe0 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x70 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xe0 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x70 },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3030), 0x00 },
	{ CCI_REG8(0x3031), 0x01 },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3047), 0x01 },
	{ CCI_REG8(0x3049), 0x01 },
	{ CCI_REG8(0x30e6), 0x00 },
	{ CCI_REG8(0x30e7), 0x00 },
	{ CCI_REG8(0x4e25), 0x80 },
	{ CCI_REG8(0x663a), 0x01 },
	{ CCI_REG8(0x9311), 0x3f },
	{ CCI_REG8(0xa0cd), 0x0a },
	{ CCI_REG8(0xa0ce), 0x0a },
	{ CCI_REG8(0xa0cf), 0x0a },
};

struct imx386_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;
	u32 fll_def;
	u32 llp;
	u64 pixel_rate;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

#define IMX386_MODE(w, h, t, ch, f, p)					\
	{								\
		.width = w, .height = h,				\
		.crop = { .left = 0, .top = t,				\
			  .width = IMX386_PIXEL_ARRAY_WIDTH, .height = ch }, \
		.fll_def = f, .llp = 4296, .pixel_rate = p,		\
		.regs = imx386_mode_##w##x##h##_regs,			\
		.num_regs = ARRAY_SIZE(imx386_mode_##w##x##h##_regs),	\
	}

static const struct imx386_mode supported_modes[] = {
	IMX386_MODE(4032, 3016, 0, 3016, 3098, 399360000),
	IMX386_MODE(2016, 1508, 0, 3016, 1799, 463870000),
	IMX386_MODE(2016, 1136, 372, 2272, 1273, 328700000),
};

static const s64 imx386_link_freq_menu[] = { IMX386_LINK_FREQ };

static const char * const imx386_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Eight Vertical Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

static const struct regulator_bulk_data imx386_supplies[] = {
	{ .supply = "vdd1" },
	{ .supply = "vdd4" },
};

struct imx386 {
	struct device *dev;
	struct clk *clk;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
};

static inline struct imx386 *to_imx386(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx386, sd);
}

/* Without mirroring the sensor delivers RGGB (like IMX355, to be checked in the test pattern) */
#define IMX386_MBUS_CODE	MEDIA_BUS_FMT_SRGGB10_1X10

static const struct imx386_mode *imx386_find_mode(u32 width, u32 height)
{
	return v4l2_find_nearest_size(supported_modes, ARRAY_SIZE(supported_modes),
				      width, height, width, height);
}

static int imx386_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx386 *imx386 = container_of(ctrl->handler, struct imx386,
					     ctrl_handler);
	const struct v4l2_mbus_framefmt *format;
	struct v4l2_subdev_state *state;
	int ret = 0;
	s64 max;

	state = v4l2_subdev_get_locked_active_state(&imx386->sd);
	format = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		max = format->height + ctrl->val - IMX386_EXPOSURE_OFFSET;
		__v4l2_ctrl_modify_range(imx386->exposure, imx386->exposure->minimum,
					 max, imx386->exposure->step,
					 min_t(s64, imx386->exposure->val, max));
	}

	if (!pm_runtime_get_if_in_use(imx386->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx386->regmap, IMX386_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(imx386->regmap, IMX386_REG_DIG_GAIN_GR, ctrl->val, &ret);
		cci_write(imx386->regmap, IMX386_REG_DIG_GAIN_R, ctrl->val, &ret);
		cci_write(imx386->regmap, IMX386_REG_DIG_GAIN_B, ctrl->val, &ret);
		cci_write(imx386->regmap, IMX386_REG_DIG_GAIN_GB, ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(imx386->regmap, IMX386_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx386->regmap, IMX386_REG_FLL,
			  format->height + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(imx386->regmap, IMX386_REG_TEST_PATTERN, ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx386->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx386_ctrl_ops = {
	.s_ctrl = imx386_set_ctrl,
};

static int imx386_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = IMX386_MBUS_CODE;

	return 0;
}

static int imx386_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(supported_modes) ||
	    fse->code != IMX386_MBUS_CODE)
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

/*
 * Default frame rate at most max_fps (as with the Pixel 6 imx355):
 * libcamera sets VBLANK only via the IPA.
 */
static unsigned int max_fps = 30;
module_param(max_fps, uint, 0644);
MODULE_PARM_DESC(max_fps, "Standard-Bildrate höchstens (0 = Vorgabe des Modus)");

static u32 imx386_fll_default(const struct imx386_mode *mode)
{
	u64 fll;

	if (!max_fps)
		return mode->fll_def;
	fll = div_u64(mode->pixel_rate, mode->llp * max_fps);
	return clamp_t(u64, fll, mode->fll_def, IMX386_FLL_MAX);
}

static int imx386_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx386 *imx386 = to_imx386(sd);
	const struct imx386_mode *mode;
	struct v4l2_mbus_framefmt *framefmt;
	s64 hblank;
	u32 fll;

	/* Not while the pipeline is running (gs101-csis checks the format beforehand) */
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && media_pad_pipeline(&imx386->pad))
		return -EBUSY;

	mode = imx386_find_mode(fmt->format.width, fmt->format.height);

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = IMX386_MBUS_CODE;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;
	*v4l2_subdev_state_get_crop(sd_state, 0) = mode->crop;

	if (fmt->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return 0;

	fll = imx386_fll_default(mode);
	__v4l2_ctrl_s_ctrl_int64(imx386->pixel_rate, mode->pixel_rate);
	__v4l2_ctrl_modify_range(imx386->vblank, mode->fll_def - mode->height,
				 IMX386_FLL_MAX - mode->height, 1,
				 fll - mode->height);
	__v4l2_ctrl_s_ctrl(imx386->vblank, fll - mode->height);

	hblank = mode->llp - mode->width;
	__v4l2_ctrl_modify_range(imx386->hblank, hblank, hblank, 1, hblank);

	return 0;
}

static int imx386_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(sd_state, 0);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = IMX386_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX386_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx386_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = supported_modes[0].width,
			.height = supported_modes[0].height,
		},
	};

	return imx386_set_pad_format(sd, sd_state, &fmt);
}

static int imx386_start_streaming(struct imx386 *imx386)
{
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	const struct imx386_mode *mode;
	int ret = 0;

	cci_multi_reg_write(imx386->regmap, imx386_init_regs,
			    ARRAY_SIZE(imx386_init_regs), &ret);

	state = v4l2_subdev_get_locked_active_state(&imx386->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = imx386_find_mode(fmt->width, fmt->height);
	cci_multi_reg_write(imx386->regmap, mode->regs, mode->num_regs, &ret);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_handler_setup(imx386->sd.ctrl_handler);
	if (ret)
		return ret;

	cci_write(imx386->regmap, IMX386_REG_TEMP_CTRL, 1, &ret);
	cci_write(imx386->regmap, IMX386_REG_MODE_SELECT, IMX386_MODE_STREAMING, &ret);

	return ret;
}

static int imx386_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx386 *imx386 = to_imx386(sd);
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (enable) {
		ret = pm_runtime_resume_and_get(imx386->dev);
		if (ret < 0)
			goto out;

		ret = imx386_start_streaming(imx386);
		if (ret)
			pm_runtime_put_autosuspend(imx386->dev);
	} else {
		cci_write(imx386->regmap, IMX386_REG_MODE_SELECT, IMX386_MODE_STANDBY, NULL);
		cci_write(imx386->regmap, IMX386_REG_TEMP_CTRL, 0, NULL);
		pm_runtime_put_autosuspend(imx386->dev);
	}

out:
	v4l2_subdev_unlock_state(state);

	return ret;
}

static const struct v4l2_subdev_core_ops imx386_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops imx386_video_ops = {
	.s_stream = imx386_set_stream,
};

static const struct v4l2_subdev_pad_ops imx386_pad_ops = {
	.enum_mbus_code = imx386_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx386_set_pad_format,
	.enum_frame_size = imx386_enum_frame_size,
	.get_selection = imx386_get_selection,
};

static const struct v4l2_subdev_ops imx386_subdev_ops = {
	.core = &imx386_core_ops,
	.video = &imx386_video_ops,
	.pad = &imx386_pad_ops,
};

static const struct media_entity_operations imx386_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_subdev_internal_ops imx386_internal_ops = {
	.init_state = imx386_init_state,
};

static int imx386_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx386 *imx386 = to_imx386(sd);

	gpiod_set_value_cansleep(imx386->reset_gpio, 1);
	pinctrl_pm_select_sleep_state(dev);
	clk_disable_unprepare(imx386->clk);
	regulator_disable(imx386->supplies[1].consumer);
	usleep_range(3000, 4000);
	regulator_disable(imx386->supplies[0].consumer);

	return 0;
}

/* Androids Folge (LWIS): ldo1, 3 ms, ldo4, 1 ms, MCLK, 1 ms, Reset frei, 10 ms */
static int imx386_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx386 *imx386 = to_imx386(sd);
	int ret;

	ret = regulator_enable(imx386->supplies[0].consumer);
	if (ret)
		return ret;
	usleep_range(3000, 4000);

	ret = regulator_enable(imx386->supplies[1].consumer);
	if (ret)
		goto err_vdd1;
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(imx386->clk);
	if (ret)
		goto err_vdd4;
	pinctrl_pm_select_default_state(dev);
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(imx386->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;

err_vdd4:
	regulator_disable(imx386->supplies[1].consumer);
err_vdd1:
	regulator_disable(imx386->supplies[0].consumer);
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx386_pm_ops, imx386_power_off,
				 imx386_power_on, NULL);

static int imx386_identify(struct imx386 *imx386)
{
	u64 val;
	int ret;

	ret = cci_read(imx386->regmap, IMX386_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(imx386->dev, ret, "chip id read failed\n");

	if (val != IMX386_CHIP_ID)
		return dev_err_probe(imx386->dev, -ENODEV,
				     "chip id mismatch: %llx != %x\n", val,
				     IMX386_CHIP_ID);

	dev_info(imx386->dev, "IMX386 found (chip id 0x%llx)\n", val);
	return 0;
}

static int imx386_init_controls(struct imx386 *imx386)
{
	const struct imx386_mode *mode = &supported_modes[0];
	struct v4l2_ctrl_handler *hdl = &imx386->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	u32 fll = imx386_fll_default(mode);
	s64 hblank = mode->llp - mode->width;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 10);
	if (ret)
		return ret;

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
					   0, 0, imx386_link_freq_menu);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx386->pixel_rate = v4l2_ctrl_new_std(hdl, NULL,
					       V4L2_CID_PIXEL_RATE, 1, INT_MAX, 1,
					       mode->pixel_rate);
	if (imx386->pixel_rate)
		imx386->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx386->vblank = v4l2_ctrl_new_std(hdl, &imx386_ctrl_ops, V4L2_CID_VBLANK,
					   mode->fll_def - mode->height,
					   IMX386_FLL_MAX - mode->height, 1,
					   fll - mode->height);

	imx386->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (imx386->hblank)
		imx386->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx386->exposure = v4l2_ctrl_new_std(hdl, &imx386_ctrl_ops, V4L2_CID_EXPOSURE,
					     IMX386_EXPOSURE_MIN,
					     fll - IMX386_EXPOSURE_OFFSET, 1,
					     IMX386_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdl, &imx386_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX386_ANA_GAIN_MIN, IMX386_ANA_GAIN_MAX, 1,
			  IMX386_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(hdl, &imx386_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX386_DGTL_GAIN_MIN, IMX386_DGTL_GAIN_MAX, 1,
			  IMX386_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &imx386_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx386_test_pattern_menu) - 1,
				     0, 0, imx386_test_pattern_menu);

	if (hdl->error) {
		ret = hdl->error;
		goto error;
	}

	ret = v4l2_fwnode_device_parse(imx386->dev, &props);
	if (ret)
		goto error;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &imx386_ctrl_ops, &props);
	if (ret)
		goto error;

	imx386->sd.ctrl_handler = hdl;
	return 0;

error:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

/* The endpoint must offer 4 lanes and the link frequency of the modes */
static int imx386_check_endpoint(struct imx386 *imx386)
{
	struct v4l2_fwnode_endpoint bus_cfg = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	unsigned long bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(imx386->dev), NULL);
	if (!ep)
		return dev_err_probe(imx386->dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX386_LANES) {
		ret = dev_err_probe(imx386->dev, -EINVAL, "need 4 data lanes\n");
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(imx386->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx386_link_freq_menu,
				       ARRAY_SIZE(imx386_link_freq_menu), &bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int imx386_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx386 *imx386;
	int ret;

	imx386 = devm_kzalloc(dev, sizeof(*imx386), GFP_KERNEL);
	if (!imx386)
		return -ENOMEM;

	imx386->dev = dev;

	imx386->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx386->regmap))
		return dev_err_probe(dev, PTR_ERR(imx386->regmap), "regmap\n");

	imx386->clk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(imx386->clk))
		return dev_err_probe(dev, PTR_ERR(imx386->clk), "clock\n");

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(imx386_supplies),
					    imx386_supplies, &imx386->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "regulators\n");

	imx386->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(imx386->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx386->reset_gpio), "reset gpio\n");

	ret = imx386_check_endpoint(imx386);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&imx386->sd, client, &imx386_subdev_ops);

	ret = imx386_power_on(dev);
	if (ret)
		return ret;

	ret = imx386_identify(imx386);
	if (ret)
		goto err_power_off;

	ret = imx386_init_controls(imx386);
	if (ret)
		goto err_power_off;

	imx386->sd.internal_ops = &imx386_internal_ops;
	imx386->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	imx386->sd.entity.ops = &imx386_entity_ops;
	imx386->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx386->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&imx386->sd.entity, 1, &imx386->pad);
	if (ret)
		goto err_ctrls;

	imx386->sd.state_lock = imx386->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&imx386->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&imx386->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_dont_use_autosuspend(dev);
	v4l2_subdev_cleanup(&imx386->sd);
err_entity:
	media_entity_cleanup(&imx386->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&imx386->ctrl_handler);
err_power_off:
	imx386_power_off(dev);
	return ret;
}

static void imx386_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx386 *imx386 = to_imx386(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(imx386->dev);
	if (!pm_runtime_status_suspended(imx386->dev)) {
		imx386_power_off(imx386->dev);
		pm_runtime_set_suspended(imx386->dev);
	}
	pm_runtime_dont_use_autosuspend(imx386->dev);
}

static const struct of_device_id imx386_of_match[] = {
	{ .compatible = "sony,imx386" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx386_of_match);

static struct i2c_driver imx386_i2c_driver = {
	.driver = {
		.name = "imx386",
		.of_match_table = imx386_of_match,
		.pm = &imx386_pm_ops,
	},
	.probe = imx386_probe,
	.remove = imx386_remove,
};
module_i2c_driver(imx386_i2c_driver);

MODULE_DESCRIPTION("Sony IMX386 sensor driver (Pixel 6, local)");
MODULE_LICENSE("GPL");

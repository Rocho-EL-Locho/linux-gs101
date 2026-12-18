// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5KGN1 (Pixel 6 main camera, local, postmarketOS, camera K.6b).
 *
 * Structure after the imx386 driver. Boot sequence, settings v1 (with
 * firmware patch) and modes from Google's camera HAL (REA,
 * docs/kamera/k6/2026-10-25-k6-rea-sensoren.md): 16-bit values, output via
 * MIPI C-PHY with 3 trios, MCLK 24.576 MHz, RAW10.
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

#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>

/* 0x0100 = streaming, 0x0101 = 3 (H+V mirrored) as in the HAL */
#define GN1_REG_MODE_SELECT		CCI_REG16(0x0100)
#define GN1_MODE_STANDBY		0x0000
#define GN1_MODE_STREAMING		0x0103

#define GN1_REG_CHIP_ID			CCI_REG16(0x0000)
#define GN1_CHIP_ID			0x08e1

#define GN1_REG_FLL			CCI_REG16(0x0340)
#define GN1_FLL_MAX			0xffff

#define GN1_REG_EXPOSURE		CCI_REG16(0x0202)
#define GN1_EXPOSURE_MIN		6
#define GN1_EXPOSURE_STEP		2
#define GN1_EXPOSURE_DEFAULT		0x0400

/* Analog gain = code / 32, 1..16x */
#define GN1_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define GN1_ANA_GAIN_MIN		32
#define GN1_ANA_GAIN_MAX		512
#define GN1_ANA_GAIN_DEFAULT		32

/* Digital gain = code / 256, 1..16x */
#define GN1_REG_DIG_GAIN		CCI_REG16(0x020e)
#define GN1_DGTL_GAIN_MIN		256
#define GN1_DGTL_GAIN_MAX		4096
#define GN1_DGTL_GAIN_DEFAULT		256

#define GN1_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define GN1_PIXEL_ARRAY_WIDTH		4080
#define GN1_PIXEL_ARRAY_HEIGHT		3072

/* VT-Pixeltakt aller Modi der Einstellung v1 */
#define GN1_PIXEL_RATE			1307660000ULL

/*
 * C-PHY, 3 trios, ~2716 Msps per trio (HAL: 24.576 MHz / 4 x 442). As with
 * D-PHY, symbol rate = 2 x link frequency (that is how gs101-csis computes it).
 */
#define GN1_LINK_FREQ			1357824000ULL
#define GN1_LANES			3
/* Generated with tools/lyric-tuning/k6_gn1_c.py from Google's HAL (REA K.6) */

/* Boot sequence of the HAL, then 48 ms */
static const struct cci_reg_sequence gn1_boot_regs[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0000), 0x0025 },
	{ CCI_REG16(0x0000), 0x08e1 },
	{ CCI_REG16(0x6018), 0x0001 },
	{ CCI_REG16(0x7002), 0x0008 },
	{ CCI_REG16(0x6004), 0x0002 },
	{ CCI_REG16(0x7004), 0x1770 },
	{ CCI_REG16(0x70ca), 0x0ccc },
	{ CCI_REG16(0x6014), 0x0001 },
};

/* Einstellungen v1 (1565 Zugriffe, Firmware-Patch per 0x6F12) */
static const struct cci_reg_sequence gn1_init_regs[] = {
	{ CCI_REG16(0x6004), 0x0001 },
	{ CCI_REG16(0xf480), 0x0030 },
	{ CCI_REG16(0xf48c), 0x0000 },
	{ CCI_REG16(0x0a02), 0x03f4 },
	{ CCI_REG16(0x6028), 0x2001 },
	{ CCI_REG16(0x602a), 0xbbb8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0948 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0749 },
	{ CCI_REG16(0x6f12), 0x094a },
	{ CCI_REG16(0x6f12), 0xc0f8 },
	{ CCI_REG16(0x6f12), 0x0819 },
	{ CCI_REG16(0x6f12), 0x511a },
	{ CCI_REG16(0x6f12), 0xc0f8 },
	{ CCI_REG16(0x6f12), 0x0c19 },
	{ CCI_REG16(0x6f12), 0x0849 },
	{ CCI_REG16(0x6f12), 0x0648 },
	{ CCI_REG16(0x6f12), 0x4862 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x7cfc },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x1040 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xdeba },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xc30c },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x39e0 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x3900 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xbc25 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xa190 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x018c },
	{ CCI_REG16(0x6f12), 0x808b },
	{ CCI_REG16(0x6f12), 0x4843 },
	{ CCI_REG16(0x6f12), 0xff49 },
	{ CCI_REG16(0x6f12), 0x000a },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0x0602 },
	{ CCI_REG16(0x6f12), 0xfe48 },
	{ CCI_REG16(0x6f12), 0xfe49 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xfe01 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0xc204 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0xea05 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0x1207 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0xfa4b },
	{ CCI_REG16(0x6f12), 0x9942 },
	{ CCI_REG16(0x6f12), 0x01d1 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x2b01 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x13bb },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0xf648 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x4068 },
	{ CCI_REG16(0x6f12), 0x85b2 },
	{ CCI_REG16(0x6f12), 0x040c },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xb6fd },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x09fb },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xaefd },
	{ CCI_REG16(0x6f12), 0xdff8 },
	{ CCI_REG16(0x6f12), 0xbc83 },
	{ CCI_REG16(0x6f12), 0xb8f8 },
	{ CCI_REG16(0x6f12), 0x4800 },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x39d1 },
	{ CCI_REG16(0x6f12), 0xed4e },
	{ CCI_REG16(0x6f12), 0x3546 },
	{ CCI_REG16(0x6f12), 0xd6f8 },
	{ CCI_REG16(0x6f12), 0x0c07 },
	{ CCI_REG16(0x6f12), 0x06f5 },
	{ CCI_REG16(0x6f12), 0xdf66 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xfbfa },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0x6808 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x308a },
	{ CCI_REG16(0x6f12), 0x05f6 },
	{ CCI_REG16(0x6f12), 0x6405 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf3fa },
	{ CCI_REG16(0x6f12), 0x2880 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf5fa },
	{ CCI_REG16(0x6f12), 0xc740 },
	{ CCI_REG16(0x6f12), 0xe348 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x3a64 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf4fa },
	{ CCI_REG16(0x6f12), 0xb8f8 },
	{ CCI_REG16(0x6f12), 0x3e10 },
	{ CCI_REG16(0x6f12), 0x3044 },
	{ CCI_REG16(0x6f12), 0x7a1a },
	{ CCI_REG16(0x6f12), 0x2988 },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0x521a },
	{ CCI_REG16(0x6f12), 0x101a },
	{ CCI_REG16(0x6f12), 0xdd4a },
	{ CCI_REG16(0x6f12), 0x8442 },
	{ CCI_REG16(0x6f12), 0xc2f8 },
	{ CCI_REG16(0x6f12), 0xb800 },
	{ CCI_REG16(0x6f12), 0x00d3 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0xdb48 },
	{ CCI_REG16(0x6f12), 0x0480 },
	{ CCI_REG16(0x6f12), 0xda4a },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0x921e },
	{ CCI_REG16(0x6f12), 0x1080 },
	{ CCI_REG16(0x6f12), 0x901d },
	{ CCI_REG16(0x6f12), 0x0180 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x121d },
	{ CCI_REG16(0x6f12), 0x1080 },
	{ CCI_REG16(0x6f12), 0x2143 },
	{ CCI_REG16(0x6f12), 0x01d0 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xd349 },
	{ CCI_REG16(0x6f12), 0x091f },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf081 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x1146 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x8dfe },
	{ CCI_REG16(0x6f12), 0xcb4c },
	{ CCI_REG16(0x6f12), 0x4ff6 },
	{ CCI_REG16(0x6f12), 0xff72 },
	{ CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x4c10 },
	{ CCI_REG16(0x6f12), 0x02ea },
	{ CCI_REG16(0x6f12), 0x4102 },
	{ CCI_REG16(0x6f12), 0x0221 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x83fe },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x0421 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x7ffe },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x0821 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x7bfe },
	{ CCI_REG16(0x6f12), 0xc549 },
	{ CCI_REG16(0x6f12), 0x4239 },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x4b10 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x8840 },
	{ CCI_REG16(0x6f12), 0xc149 },
	{ CCI_REG16(0x6f12), 0x891f },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0xbc48 },
	{ CCI_REG16(0x6f12), 0xbc4c },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x4800 },
	{ CCI_REG16(0x6f12), 0x50b1 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xd5ff },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x2101 },
	{ CCI_REG16(0x6f12), 0x0121 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa6fa },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x1040 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa7ba },
	{ CCI_REG16(0x6f12), 0xb749 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x4239 },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x2101 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x1040 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa2ba },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf05f },
	{ CCI_REG16(0x6f12), 0x0d46 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xdfff },
	{ CCI_REG16(0x6f12), 0xaf4f },
	{ CCI_REG16(0x6f12), 0xa088 },
	{ CCI_REG16(0x6f12), 0x163f },
	{ CCI_REG16(0x6f12), 0xa7f1 },
	{ CCI_REG16(0x6f12), 0x0208 },
	{ CCI_REG16(0x6f12), 0x0026 },
	{ CCI_REG16(0x6f12), 0xa7f1 },
	{ CCI_REG16(0x6f12), 0x0409 },
	{ CCI_REG16(0x6f12), 0xa7f1 },
	{ CCI_REG16(0x6f12), 0x060a },
	{ CCI_REG16(0x6f12), 0xa8f1 },
	{ CCI_REG16(0x6f12), 0x060b },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x1dd1 },
	{ CCI_REG16(0x6f12), 0xa548 },
	{ CCI_REG16(0x6f12), 0x808f },
	{ CCI_REG16(0x6f12), 0xd0b9 },
	{ CCI_REG16(0x6f12), 0x686a },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6ffa },
	{ CCI_REG16(0x6f12), 0xa067 },
	{ CCI_REG16(0x6f12), 0x288c },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6bfa },
	{ CCI_REG16(0x6f12), 0xa4f8 },
	{ CCI_REG16(0x6f12), 0x7400 },
	{ CCI_REG16(0x6f12), 0x3880 },
	{ CCI_REG16(0x6f12), 0xa8f8 },
	{ CCI_REG16(0x6f12), 0x0060 },
	{ CCI_REG16(0x6f12), 0xa06f },
	{ CCI_REG16(0x6f12), 0xa9f8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0xaaf8 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x7410 },
	{ CCI_REG16(0x6f12), 0x0143 },
	{ CCI_REG16(0x6f12), 0x01d0 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xabf8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xe088 },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x39d1 },
	{ CCI_REG16(0x6f12), 0xe868 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x51fa },
	{ CCI_REG16(0x6f12), 0x2066 },
	{ CCI_REG16(0x6f12), 0x2889 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x4dfa },
	{ CCI_REG16(0x6f12), 0xa4f8 },
	{ CCI_REG16(0x6f12), 0x5c00 },
	{ CCI_REG16(0x6f12), 0x3880 },
	{ CCI_REG16(0x6f12), 0xa8f8 },
	{ CCI_REG16(0x6f12), 0x0060 },
	{ CCI_REG16(0x6f12), 0x206e },
	{ CCI_REG16(0x6f12), 0xa9f8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0xaaf8 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x5c10 },
	{ CCI_REG16(0x6f12), 0x0143 },
	{ CCI_REG16(0x6f12), 0x01d0 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xabf8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x6868 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x36fa },
	{ CCI_REG16(0x6f12), 0xa065 },
	{ CCI_REG16(0x6f12), 0x6888 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x32fa },
	{ CCI_REG16(0x6f12), 0x8649 },
	{ CCI_REG16(0x6f12), 0xa4f8 },
	{ CCI_REG16(0x6f12), 0x5600 },
	{ CCI_REG16(0x6f12), 0x4c39 },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x881e },
	{ CCI_REG16(0x6f12), 0x0680 },
	{ CCI_REG16(0x6f12), 0x091f },
	{ CCI_REG16(0x6f12), 0x6868 },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x814a },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x523a },
	{ CCI_REG16(0x6f12), 0x1180 },
	{ CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x5610 },
	{ CCI_REG16(0x6f12), 0x0143 },
	{ CCI_REG16(0x6f12), 0x01d0 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x7c49 },
	{ CCI_REG16(0x6f12), 0x5439 },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x7748 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x4810 },
	{ CCI_REG16(0x6f12), 0x0029 },
	{ CCI_REG16(0x6f12), 0x20d0 },
	{ CCI_REG16(0x6f12), 0x808f },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x1dd1 },
	{ CCI_REG16(0x6f12), 0x6869 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x0ffa },
	{ CCI_REG16(0x6f12), 0xa066 },
	{ CCI_REG16(0x6f12), 0x288a },
	{ CCI_REG16(0x6f12), 0x6434 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x0afa },
	{ CCI_REG16(0x6f12), 0x7249 },
	{ CCI_REG16(0x6f12), 0x2080 },
	{ CCI_REG16(0x6f12), 0x091d },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x881e },
	{ CCI_REG16(0x6f12), 0x0680 },
	{ CCI_REG16(0x6f12), 0x091f },
	{ CCI_REG16(0x6f12), 0x6068 },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x6e4a },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x921e },
	{ CCI_REG16(0x6f12), 0x1180 },
	{ CCI_REG16(0x6f12), 0x2188 },
	{ CCI_REG16(0x6f12), 0x0143 },
	{ CCI_REG16(0x6f12), 0x01d0 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x6949 },
	{ CCI_REG16(0x6f12), 0x091f },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf09f },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x6148 },
	{ CCI_REG16(0x6f12), 0x1446 },
	{ CCI_REG16(0x6f12), 0x8846 },
	{ CCI_REG16(0x6f12), 0x8069 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x86b2 },
	{ CCI_REG16(0x6f12), 0x070c },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x89fc },
	{ CCI_REG16(0x6f12), 0x2246 },
	{ CCI_REG16(0x6f12), 0x4146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xfdf9 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x7ffc },
	{ CCI_REG16(0x6f12), 0x594a },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x7400 },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x63d1 },
	{ CCI_REG16(0x6f12), 0x5148 },
	{ CCI_REG16(0x6f12), 0xd0f8 },
	{ CCI_REG16(0x6f12), 0xfc01 },
	{ CCI_REG16(0x6f12), 0xc100 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x7600 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x05d8 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x7800 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x01d3 },
	{ CCI_REG16(0x6f12), 0x0024 },
	{ CCI_REG16(0x6f12), 0x1ce0 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x7800 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x05d8 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x7a00 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x01d3 },
	{ CCI_REG16(0x6f12), 0x0124 },
	{ CCI_REG16(0x6f12), 0x12e0 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x7c00 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x05d8 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x7e00 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x01d3 },
	{ CCI_REG16(0x6f12), 0x0324 },
	{ CCI_REG16(0x6f12), 0x08e0 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x7e00 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x04d8 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0x8000 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x00d3 },
	{ CCI_REG16(0x6f12), 0x0424 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x4400 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x7830 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x7600 },
	{ CCI_REG16(0x6f12), 0x1b1a },
	{ CCI_REG16(0x6f12), 0x081a },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x90fb },
	{ CCI_REG16(0x6f12), 0xf3f0 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0xc401 },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x8a30 },
	{ CCI_REG16(0x6f12), 0x31f9 },
	{ CCI_REG16(0x6f12), 0x822f },
	{ CCI_REG16(0x6f12), 0x9b1a },
	{ CCI_REG16(0x6f12), 0x4343 },
	{ CCI_REG16(0x6f12), 0x8033 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x2322 },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x0a30 },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x0220 },
	{ CCI_REG16(0x6f12), 0x9b1a },
	{ CCI_REG16(0x6f12), 0x4343 },
	{ CCI_REG16(0x6f12), 0x8033 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x2322 },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0x0421 },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x0420 },
	{ CCI_REG16(0x6f12), 0x9b1a },
	{ CCI_REG16(0x6f12), 0x4343 },
	{ CCI_REG16(0x6f12), 0x8033 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x2322 },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0x0821 },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x0e20 },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x0610 },
	{ CCI_REG16(0x6f12), 0x521a },
	{ CCI_REG16(0x6f12), 0x4243 },
	{ CCI_REG16(0x6f12), 0x8032 },
	{ CCI_REG16(0x6f12), 0x01eb },
	{ CCI_REG16(0x6f12), 0x2220 },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0x0c01 },
	{ CCI_REG16(0x6f12), 0xa6e6 },
	{ CCI_REG16(0x6f12), 0x0b88 },
	{ CCI_REG16(0x6f12), 0xdfed },
	{ CCI_REG16(0x6f12), 0x261a },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0x103a },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x0430 },
	{ CCI_REG16(0x6f12), 0x8978 },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0x903a },
	{ CCI_REG16(0x6f12), 0xb8ee },
	{ CCI_REG16(0x6f12), 0x400a },
	{ CCI_REG16(0x6f12), 0xb8ee },
	{ CCI_REG16(0x6f12), 0xe01a },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0x901a },
	{ CCI_REG16(0x6f12), 0x01ee },
	{ CCI_REG16(0x6f12), 0x210a },
	{ CCI_REG16(0x6f12), 0x01ee },
	{ CCI_REG16(0x6f12), 0x102a },
	{ CCI_REG16(0x6f12), 0xf8ee },
	{ CCI_REG16(0x6f12), 0x600a },
	{ CCI_REG16(0x6f12), 0xb8ee },
	{ CCI_REG16(0x6f12), 0x411a },
	{ CCI_REG16(0x6f12), 0x20ee },
	{ CCI_REG16(0x6f12), 0x011a },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0x100a },
	{ CCI_REG16(0x6f12), 0xb8ee },
	{ CCI_REG16(0x6f12), 0x400a },
	{ CCI_REG16(0x6f12), 0x21ee },
	{ CCI_REG16(0x6f12), 0x000a },
	{ CCI_REG16(0x6f12), 0x80ee },
	{ CCI_REG16(0x6f12), 0x201a },
	{ CCI_REG16(0x6f12), 0xbcee },
	{ CCI_REG16(0x6f12), 0xc10a },
	{ CCI_REG16(0x6f12), 0x10ee },
	{ CCI_REG16(0x6f12), 0x100a },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x0b88 },
	{ CCI_REG16(0x6f12), 0xdfed },
	{ CCI_REG16(0x6f12), 0x121a },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0x103a },
	{ CCI_REG16(0x6f12), 0xb1f9 },
	{ CCI_REG16(0x6f12), 0x0430 },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0x903a },
	{ CCI_REG16(0x6f12), 0xb8ee },
	{ CCI_REG16(0x6f12), 0x400a },
	{ CCI_REG16(0x6f12), 0x8b78 },
	{ CCI_REG16(0x6f12), 0xf8ee },
	{ CCI_REG16(0x6f12), 0xe00a },
	{ CCI_REG16(0x6f12), 0x01ee },
	{ CCI_REG16(0x6f12), 0x103a },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0xa10a },
	{ CCI_REG16(0x6f12), 0xb8ee },
	{ CCI_REG16(0x6f12), 0x411a },
	{ CCI_REG16(0x6f12), 0x13e0 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xc000 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x3900 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x8260 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xb375 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xc2f0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x7800 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x39e0 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x3b00 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x7764 },
	{ CCI_REG16(0x6f12), 0x3780 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0x902a },
	{ CCI_REG16(0x6f12), 0xc978 },
	{ CCI_REG16(0x6f12), 0xf8ee },
	{ CCI_REG16(0x6f12), 0x600a },
	{ CCI_REG16(0x6f12), 0x60ee },
	{ CCI_REG16(0x6f12), 0x200a },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x6f12), 0x100a },
	{ CCI_REG16(0x6f12), 0xb8ee },
	{ CCI_REG16(0x6f12), 0x400a },
	{ CCI_REG16(0x6f12), 0x20ee },
	{ CCI_REG16(0x6f12), 0x800a },
	{ CCI_REG16(0x6f12), 0xc0ee },
	{ CCI_REG16(0x6f12), 0x010a },
	{ CCI_REG16(0x6f12), 0xbcee },
	{ CCI_REG16(0x6f12), 0xe00a },
	{ CCI_REG16(0x6f12), 0x10ee },
	{ CCI_REG16(0x6f12), 0x100a },
	{ CCI_REG16(0x6f12), 0xc840 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x8026 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x29f9 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x2bf9 },
	{ CCI_REG16(0x6f12), 0x0246 },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x55f8 },
	{ CCI_REG16(0x6f12), 0x2100 },
	{ CCI_REG16(0x6f12), 0xc002 },
	{ CCI_REG16(0x6f12), 0x00eb },
	{ CCI_REG16(0x6f12), 0x5400 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf4f0 },
	{ CCI_REG16(0x6f12), 0x5043 },
	{ CCI_REG16(0x6f12), 0x7043 },
	{ CCI_REG16(0x6f12), 0x001d },
	{ CCI_REG16(0x6f12), 0x000a },
	{ CCI_REG16(0x6f12), 0x45f8 },
	{ CCI_REG16(0x6f12), 0x2100 },
	{ CCI_REG16(0x6f12), 0x491c },
	{ CCI_REG16(0x6f12), 0x0429 },
	{ CCI_REG16(0x6f12), 0xefd3 },
	{ CCI_REG16(0x6f12), 0x70bd },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xfc41 },
	{ CCI_REG16(0x6f12), 0x8846 },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x0191 },
	{ CCI_REG16(0x6f12), 0x6049 },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0xa514 },
	{ CCI_REG16(0x6f12), 0x0129 },
	{ CCI_REG16(0x6f12), 0x38d0 },
	{ CCI_REG16(0x6f12), 0x0024 },
	{ CCI_REG16(0x6f12), 0x5e4d },
	{ CCI_REG16(0x6f12), 0x01ae },
	{ CCI_REG16(0x6f12), 0x0246 },
	{ CCI_REG16(0x6f12), 0x0023 },
	{ CCI_REG16(0x6f12), 0x0521 },
	{ CCI_REG16(0x6f12), 0x281d },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xb8fb },
	{ CCI_REG16(0x6f12), 0x82b2 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x05eb },
	{ CCI_REG16(0x6f12), 0x8001 },
	{ CCI_REG16(0x6f12), 0x0969 },
	{ CCI_REG16(0x6f12), 0x39b1 },
	{ CCI_REG16(0x6f12), 0x05eb },
	{ CCI_REG16(0x6f12), 0x0013 },
	{ CCI_REG16(0x6f12), 0x03eb },
	{ CCI_REG16(0x6f12), 0xc403 },
	{ CCI_REG16(0x6f12), 0x03eb },
	{ CCI_REG16(0x6f12), 0x4203 },
	{ CCI_REG16(0x6f12), 0x9b8c },
	{ CCI_REG16(0x6f12), 0x0b80 },
	{ CCI_REG16(0x6f12), 0x401c },
	{ CCI_REG16(0x6f12), 0x0528 },
	{ CCI_REG16(0x6f12), 0xf0d3 },
	{ CCI_REG16(0x6f12), 0x524f },
	{ CCI_REG16(0x6f12), 0x0024 },
	{ CCI_REG16(0x6f12), 0x07eb },
	{ CCI_REG16(0x6f12), 0x8400 },
	{ CCI_REG16(0x6f12), 0xd0f8 },
	{ CCI_REG16(0x6f12), 0x8050 },
	{ CCI_REG16(0x6f12), 0x002d },
	{ CCI_REG16(0x6f12), 0x13d0 },
	{ CCI_REG16(0x6f12), 0x0023 },
	{ CCI_REG16(0x6f12), 0x4246 },
	{ CCI_REG16(0x6f12), 0x4021 },
	{ CCI_REG16(0x6f12), 0x4c48 },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x98fb },
	{ CCI_REG16(0x6f12), 0xc4eb },
	{ CCI_REG16(0x6f12), 0x8411 },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0x07eb },
	{ CCI_REG16(0x6f12), 0x4101 },
	{ CCI_REG16(0x6f12), 0x01eb },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x8800 },
	{ CCI_REG16(0x6f12), 0x2880 },
	{ CCI_REG16(0x6f12), 0x641c },
	{ CCI_REG16(0x6f12), 0x022c },
	{ CCI_REG16(0x6f12), 0xe5d3 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xfc81 },
	{ CCI_REG16(0x6f12), 0x0124 },
	{ CCI_REG16(0x6f12), 0xc5e7 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x4148 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc168 },
	{ CCI_REG16(0x6f12), 0x0c0c },
	{ CCI_REG16(0x6f12), 0x8db2 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x44fb },
	{ CCI_REG16(0x6f12), 0x3e4f },
	{ CCI_REG16(0x6f12), 0xb7f8 },
	{ CCI_REG16(0x6f12), 0x2a02 },
	{ CCI_REG16(0x6f12), 0xc000 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xc6f8 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x39fb },
	{ CCI_REG16(0x6f12), 0xb7f8 },
	{ CCI_REG16(0x6f12), 0x2a12 },
	{ CCI_REG16(0x6f12), 0xb0b2 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x9de7 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x3448 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x8168 },
	{ CCI_REG16(0x6f12), 0x0c0c },
	{ CCI_REG16(0x6f12), 0x8db2 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x29fb },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x22fb },
	{ CCI_REG16(0x6f12), 0x2e49 },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x4800 },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x0ed1 },
	{ CCI_REG16(0x6f12), 0x2a48 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x492a },
	{ CCI_REG16(0x6f12), 0x002a },
	{ CCI_REG16(0x6f12), 0x09d0 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x482a },
	{ CCI_REG16(0x6f12), 0x2948 },
	{ CCI_REG16(0x6f12), 0x32b1 },
	{ CCI_REG16(0x6f12), 0x498f },
	{ CCI_REG16(0x6f12), 0x09b1 },
	{ CCI_REG16(0x6f12), 0x0321 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0121 },
	{ CCI_REG16(0x6f12), 0x0180 },
	{ CCI_REG16(0x6f12), 0x70bd },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0xfbe7 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x244c },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x5701 },
	{ CCI_REG16(0x6f12), 0x636a },
	{ CCI_REG16(0x6f12), 0x2248 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0x1c4d },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xa860 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xa101 },
	{ CCI_REG16(0x6f12), 0x636a },
	{ CCI_REG16(0x6f12), 0x1f48 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0xe860 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x7111 },
	{ CCI_REG16(0x6f12), 0x636a },
	{ CCI_REG16(0x6f12), 0x1d48 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xf911 },
	{ CCI_REG16(0x6f12), 0x636a },
	{ CCI_REG16(0x6f12), 0x1b48 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0x2861 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x5321 },
	{ CCI_REG16(0x6f12), 0x636a },
	{ CCI_REG16(0x6f12), 0x1848 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0x6861 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x6731 },
	{ CCI_REG16(0x6f12), 0x636a },
	{ CCI_REG16(0x6f12), 0x1648 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0xa861 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xa141 },
	{ CCI_REG16(0x6f12), 0x636a },
	{ CCI_REG16(0x6f12), 0x1348 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0x2860 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xd951 },
	{ CCI_REG16(0x6f12), 0x636a },
	{ CCI_REG16(0x6f12), 0x1148 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0x6860 },
	{ CCI_REG16(0x6f12), 0x70bd },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x8260 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x3b00 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x6660 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xc2f0 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x39e0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x7800 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x7724 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xa190 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x6cc9 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0xd051 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xcc01 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0xa287 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0xa2db },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xd349 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x6a2f },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x6bf7 },
	{ CCI_REG16(0x6f12), 0x4ef6 },
	{ CCI_REG16(0x6f12), 0xad7c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x46f6 },
	{ CCI_REG16(0x6f12), 0xf73c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f6 },
	{ CCI_REG16(0x6f12), 0x354c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x49f6 },
	{ CCI_REG16(0x6f12), 0x3b5c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x46f2 },
	{ CCI_REG16(0x6f12), 0x775c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x47f2 },
	{ CCI_REG16(0x6f12), 0xb70c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f6 },
	{ CCI_REG16(0x6f12), 0x774c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x47f2 },
	{ CCI_REG16(0x6f12), 0x910c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4df2 },
	{ CCI_REG16(0x6f12), 0x493c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x47f6 },
	{ CCI_REG16(0x6f12), 0x913c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x47f6 },
	{ CCI_REG16(0x6f12), 0x993c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4df2 },
	{ CCI_REG16(0x6f12), 0x510c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x46f6 },
	{ CCI_REG16(0x6f12), 0xc94c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x08e1 },
	{ CCI_REG16(0x6f12), 0x04fb },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0xe89f },
	{ CCI_REG16(0x6f12), 0xffff },
	{ CCI_REG16(0x6f12), 0xffff },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x3a7a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6f12), 0xff9a },
	{ CCI_REG16(0x6028), 0x2002 },
	{ CCI_REG16(0x602a), 0x6660 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x003f },
	{ CCI_REG16(0x6f12), 0x005f },
	{ CCI_REG16(0x6f12), 0x007f },
	{ CCI_REG16(0x6f12), 0x009f },
	{ CCI_REG16(0x6f12), 0x00bf },
	{ CCI_REG16(0x6f12), 0x00df },
	{ CCI_REG16(0x6f12), 0x00ff },
	{ CCI_REG16(0x6f12), 0x011f },
	{ CCI_REG16(0x6f12), 0x013f },
	{ CCI_REG16(0x6f12), 0x015f },
	{ CCI_REG16(0x6f12), 0x017f },
	{ CCI_REG16(0x6f12), 0x019f },
	{ CCI_REG16(0x6f12), 0x01bf },
	{ CCI_REG16(0x6f12), 0x01df },
	{ CCI_REG16(0x6f12), 0x01ff },
	{ CCI_REG16(0x6f12), 0x021f },
	{ CCI_REG16(0x6f12), 0x023f },
	{ CCI_REG16(0x6f12), 0x025f },
	{ CCI_REG16(0x6f12), 0x027f },
	{ CCI_REG16(0x6f12), 0x029f },
	{ CCI_REG16(0x6f12), 0x02bf },
	{ CCI_REG16(0x6f12), 0x02df },
	{ CCI_REG16(0x6f12), 0x02ff },
	{ CCI_REG16(0x6f12), 0x031f },
	{ CCI_REG16(0x6f12), 0x033f },
	{ CCI_REG16(0x6f12), 0x035f },
	{ CCI_REG16(0x6f12), 0x037f },
	{ CCI_REG16(0x6f12), 0x039f },
	{ CCI_REG16(0x6f12), 0x03bf },
	{ CCI_REG16(0x6f12), 0x03df },
	{ CCI_REG16(0x6f12), 0x03ff },
	{ CCI_REG16(0x6f12), 0x041f },
	{ CCI_REG16(0x6f12), 0x043f },
	{ CCI_REG16(0x6f12), 0x045f },
	{ CCI_REG16(0x6f12), 0x047f },
	{ CCI_REG16(0x6f12), 0x049f },
	{ CCI_REG16(0x6f12), 0x04bf },
	{ CCI_REG16(0x6f12), 0x04df },
	{ CCI_REG16(0x6f12), 0x04ff },
	{ CCI_REG16(0x6f12), 0x051f },
	{ CCI_REG16(0x6f12), 0x053f },
	{ CCI_REG16(0x6f12), 0x055f },
	{ CCI_REG16(0x6f12), 0x057f },
	{ CCI_REG16(0x6f12), 0x059f },
	{ CCI_REG16(0x6f12), 0x05bf },
	{ CCI_REG16(0x6f12), 0x05df },
	{ CCI_REG16(0x6f12), 0x05ff },
	{ CCI_REG16(0x6f12), 0x061f },
	{ CCI_REG16(0x6f12), 0x063f },
	{ CCI_REG16(0x6f12), 0x065f },
	{ CCI_REG16(0x6f12), 0x067f },
	{ CCI_REG16(0x6f12), 0x069f },
	{ CCI_REG16(0x6f12), 0x06bf },
	{ CCI_REG16(0x6f12), 0x06df },
	{ CCI_REG16(0x6f12), 0x06ff },
	{ CCI_REG16(0x6f12), 0x071f },
	{ CCI_REG16(0x6f12), 0x073f },
	{ CCI_REG16(0x6f12), 0x075f },
	{ CCI_REG16(0x6f12), 0x077f },
	{ CCI_REG16(0x6f12), 0x079f },
	{ CCI_REG16(0x6f12), 0x07bf },
	{ CCI_REG16(0x6f12), 0x07df },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x6028), 0x2002 },
	{ CCI_REG16(0x602a), 0x6766 },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6f12), 0x003d },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2eb0 },
	{ CCI_REG16(0x6f12), 0x0050 },
	{ CCI_REG16(0x6f12), 0x0051 },
	{ CCI_REG16(0x6f12), 0x0052 },
	{ CCI_REG16(0x6f12), 0x0053 },
	{ CCI_REG16(0x6f12), 0x0054 },
	{ CCI_REG16(0x6f12), 0x0055 },
	{ CCI_REG16(0x6f12), 0x0056 },
	{ CCI_REG16(0x6f12), 0x0057 },
	{ CCI_REG16(0x6f12), 0x0040 },
	{ CCI_REG16(0x6f12), 0x0041 },
	{ CCI_REG16(0x6f12), 0x0042 },
	{ CCI_REG16(0x6f12), 0x0043 },
	{ CCI_REG16(0x6f12), 0x0044 },
	{ CCI_REG16(0x6f12), 0x0045 },
	{ CCI_REG16(0x6f12), 0x0046 },
	{ CCI_REG16(0x6f12), 0x0047 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x12e4), 0x4004 },
	{ CCI_REG16(0x12e8), 0x0020 },
	{ CCI_REG16(0x12fe), 0x1401 },
	{ CCI_REG16(0x134c), 0x0300 },
	{ CCI_REG16(0x1386), 0x0003 },
	{ CCI_REG16(0x138c), 0x0002 },
	{ CCI_REG16(0x13fc), 0x03cd },
	{ CCI_REG16(0x13fe), 0x0001 },
	{ CCI_REG16(0x1402), 0x0001 },
	{ CCI_REG16(0x1404), 0x0002 },
	{ CCI_REG16(0x1406), 0xfe72 },
	{ CCI_REG16(0x1412), 0x0200 },
	{ CCI_REG16(0x142c), 0x0000 },
	{ CCI_REG16(0x2008), 0x000c },
	{ CCI_REG16(0x21fc), 0x0900 },
	{ CCI_REG16(0x226e), 0x1f40 },
	{ CCI_REG16(0x227c), 0x0000 },
	{ CCI_REG16(0x22fc), 0x0014 },
	{ CCI_REG16(0x2306), 0x0019 },
	{ CCI_REG16(0x233e), 0x0025 },
	{ CCI_REG16(0x2340), 0x001e },
	{ CCI_REG16(0x234a), 0x001a },
	{ CCI_REG16(0x23a6), 0x0010 },
	{ CCI_REG16(0x23a8), 0x002c },
	{ CCI_REG16(0x23aa), 0x0048 },
	{ CCI_REG16(0x23c4), 0x0014 },
	{ CCI_REG16(0x24e6), 0x000a },
	{ CCI_REG16(0x2634), 0x000a },
	{ CCI_REG16(0x2b3c), 0x0000 },
	{ CCI_REG16(0x2b3e), 0x0930 },
	{ CCI_REG16(0x2b4c), 0x006c },
	{ CCI_REG16(0x2b52), 0x0655 },
	{ CCI_REG16(0x2b5c), 0x0615 },
	{ CCI_REG16(0x2b60), 0x0000 },
	{ CCI_REG16(0x2b62), 0x00c0 },
	{ CCI_REG16(0x2b78), 0x10e0 },
	{ CCI_REG16(0x2f18), 0x3e94 },
	{ CCI_REG16(0x2f1c), 0x0400 },
	{ CCI_REG16(0x2f22), 0x06c0 },
	{ CCI_REG16(0x2f24), 0x0101 },
	{ CCI_REG16(0x2f9a), 0x001a },
	{ CCI_REG16(0x2f9c), 0x001a },
	{ CCI_REG16(0x2f9e), 0x0030 },
	{ CCI_REG16(0x2fa0), 0x000d },
	{ CCI_REG16(0x2fb8), 0x0000 },
	{ CCI_REG16(0x2fba), 0xe380 },
	{ CCI_REG16(0x2fc4), 0x0400 },
	{ CCI_REG16(0x2fc8), 0x0000 },
	{ CCI_REG16(0x3078), 0x013e },
	{ CCI_REG16(0x307a), 0x0000 },
	{ CCI_REG16(0x30a2), 0x0690 },
	{ CCI_REG16(0x30a4), 0x0578 },
	{ CCI_REG16(0x30a6), 0x076c },
	{ CCI_REG16(0x30a8), 0x0064 },
	{ CCI_REG16(0x30aa), 0x0794 },
	{ CCI_REG16(0x30ac), 0x06e0 },
	{ CCI_REG16(0x32a0), 0x043c },
	{ CCI_REG16(0x32aa), 0x0000 },
	{ CCI_REG16(0x32da), 0x0000 },
	{ CCI_REG16(0x3650), 0x0200 },
	{ CCI_REG16(0x365a), 0x0000 },
	{ CCI_REG16(0x3664), 0x0100 },
	{ CCI_REG16(0x3666), 0x0200 },
	{ CCI_REG16(0x36b0), 0x0200 },
	{ CCI_REG16(0x36b4), 0x0103 },
	{ CCI_REG16(0x3916), 0x0102 },
	{ CCI_REG16(0x3a5a), 0xff9a },
	{ CCI_REG16(0x3a5c), 0xff9a },
	{ CCI_REG16(0x3a5e), 0xff9a },
	{ CCI_REG16(0x3a60), 0xff9a },
	{ CCI_REG16(0x3a62), 0xff9a },
	{ CCI_REG16(0x3a64), 0xff9a },
	{ CCI_REG16(0x3a66), 0xff9a },
	{ CCI_REG16(0x3a68), 0xff9a },
	{ CCI_REG16(0x3a6a), 0xff9a },
	{ CCI_REG16(0x3a6c), 0xff9a },
	{ CCI_REG16(0x3a6e), 0xff9a },
	{ CCI_REG16(0x3a70), 0xff9a },
	{ CCI_REG16(0x3a72), 0xff9a },
	{ CCI_REG16(0x3a74), 0xff9a },
	{ CCI_REG16(0x3a76), 0xff9a },
	{ CCI_REG16(0x3a78), 0xff9a },
	{ CCI_REG16(0x5892), 0x0101 },
	{ CCI_REG16(0x5894), 0x0101 },
	{ CCI_REG16(0x78b0), 0x016c },
	{ CCI_REG16(0x78b2), 0x0300 },
	{ CCI_REG16(0x78b4), 0x0000 },
	{ CCI_REG16(0x7b88), 0x0000 },
	{ CCI_REG16(0x7b8a), 0x0801 },
	{ CCI_REG16(0x7e7e), 0x0050 },
	{ CCI_REG16(0x8e24), 0x0000 },
	{ CCI_REG16(0xa120), 0x0001 },
	{ CCI_REG16(0xa142), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2001 },
	{ CCI_REG16(0x3624), 0x0096 },
	{ CCI_REG16(0x3626), 0x0032 },
	{ CCI_REG16(0x3628), 0x0000 },
	{ CCI_REG16(0x3a78), 0x0017 },
	{ CCI_REG16(0x3a7a), 0x0e00 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0x3914), 0x0000 },
	{ CCI_REG16(0x3916), 0x0100 },
	{ CCI_REG16(0x3918), 0x0000 },
	{ CCI_REG16(0x3a12), 0x0000 },
	{ CCI_REG16(0x3a68), 0x0000 },
	{ CCI_REG16(0x3b00), 0x0000 },
	{ CCI_REG16(0x3b02), 0x001f },
	{ CCI_REG16(0x3bb2), 0x0000 },
	{ CCI_REG16(0x3bb4), 0x0000 },
	{ CCI_REG16(0x3bc8), 0x0000 },
	{ CCI_REG16(0x3bca), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x010c), 0x0100 },
	{ CCI_REG16(0x011c), 0x0101 },
	{ CCI_REG16(0x081c), 0x0017 },
	{ CCI_REG16(0x081e), 0x0e00 },
	{ CCI_REG16(0x0b04), 0x0001 },
	{ CCI_REG16(0x0b0a), 0x0101 },
	{ CCI_REG16(0x0fea), 0x0080 },
	{ CCI_REG16(0x6b3a), 0x1ff8 },
	{ CCI_REG16(0x6b44), 0xe000 },
	{ CCI_REG16(0x6b46), 0x0fff },
	{ CCI_REG16(0x6b74), 0x8000 },
	{ CCI_REG16(0x6b76), 0x0005 },
	{ CCI_REG16(0x7c3e), 0x003f },
	{ CCI_REG16(0xa406), 0x0206 },
	{ CCI_REG16(0xa412), 0x0080 },
	{ CCI_REG16(0xa41a), 0x0000 },
	{ CCI_REG16(0xa41c), 0x0020 },
	{ CCI_REG16(0xa41e), 0x0200 },
	{ CCI_REG16(0xa424), 0x0c59 },
	{ CCI_REG16(0xf474), 0x1dff },
	{ CCI_REG16(0xf476), 0x003f },
	{ CCI_REG16(0xf478), 0x003f },
	{ CCI_REG16(0xf486), 0x001a },
	{ CCI_REG16(0xf488), 0x0029 },
	{ CCI_REG16(0xf4d0), 0x001f },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x1392), 0x0108 },
	{ CCI_REG16(0x1394), 0x0808 },
	{ CCI_REG16(0x1396), 0x0808 },
	{ CCI_REG16(0x1398), 0x0808 },
	{ CCI_REG16(0x139a), 0x0800 },
	{ CCI_REG16(0x13ac), 0x0000 },
	{ CCI_REG16(0x13ae), 0x0000 },
	{ CCI_REG16(0x1436), 0x0303 },
	{ CCI_REG16(0x143c), 0x0003 },
	{ CCI_REG16(0x2030), 0x0101 },
	{ CCI_REG16(0x2034), 0x007f },
	{ CCI_REG16(0x2038), 0x0020 },
	{ CCI_REG16(0x20dc), 0x0014 },
	{ CCI_REG16(0x20de), 0x0010 },
	{ CCI_REG16(0x20e0), 0x4000 },
	{ CCI_REG16(0x20e2), 0xf494 },
	{ CCI_REG16(0x2180), 0x0101 },
	{ CCI_REG16(0x2188), 0x0000 },
	{ CCI_REG16(0x218e), 0x0a00 },
	{ CCI_REG16(0x2190), 0x1212 },
	{ CCI_REG16(0x226e), 0x1f40 },
	{ CCI_REG16(0x2278), 0x0003 },
	{ CCI_REG16(0x227a), 0x0001 },
	{ CCI_REG16(0x2280), 0x0800 },
	{ CCI_REG16(0x22bc), 0x0190 },
	{ CCI_REG16(0x22be), 0x0290 },
	{ CCI_REG16(0x22ec), 0x0008 },
	{ CCI_REG16(0x22f0), 0x0008 },
	{ CCI_REG16(0x22f2), 0x000e },
	{ CCI_REG16(0x22f6), 0x000e },
	{ CCI_REG16(0x22fe), 0x0002 },
	{ CCI_REG16(0x232e), 0x0004 },
	{ CCI_REG16(0x2330), 0x0000 },
	{ CCI_REG16(0x2332), 0x0000 },
	{ CCI_REG16(0x2334), 0x000d },
	{ CCI_REG16(0x2336), 0x0000 },
	{ CCI_REG16(0x2338), 0x0000 },
	{ CCI_REG16(0x233c), 0x0016 },
	{ CCI_REG16(0x233e), 0x0025 },
	{ CCI_REG16(0x2340), 0x001e },
	{ CCI_REG16(0x2348), 0x0016 },
	{ CCI_REG16(0x234e), 0xfff5 },
	{ CCI_REG16(0x2352), 0xfff5 },
	{ CCI_REG16(0x238c), 0x000d },
	{ CCI_REG16(0x24fe), 0x0036 },
	{ CCI_REG16(0x2500), 0x0036 },
	{ CCI_REG16(0x2502), 0x0058 },
	{ CCI_REG16(0x2504), 0x0058 },
	{ CCI_REG16(0x2506), 0x0069 },
	{ CCI_REG16(0x2508), 0x0069 },
	{ CCI_REG16(0x2b26), 0x025e },
	{ CCI_REG16(0x2b2c), 0x0000 },
	{ CCI_REG16(0x2b2e), 0x025e },
	{ CCI_REG16(0x2b34), 0x2e13 },
	{ CCI_REG16(0x2b36), 0x0206 },
	{ CCI_REG16(0x2b38), 0x1103 },
	{ CCI_REG16(0x2b4c), 0x006c },
	{ CCI_REG16(0x2b50), 0xd31d },
	{ CCI_REG16(0x2b54), 0xfff7 },
	{ CCI_REG16(0x2b64), 0x0100 },
	{ CCI_REG16(0x2f16), 0x26f2 },
	{ CCI_REG16(0x2f1a), 0x0fc1 },
	{ CCI_REG16(0x2f96), 0x0019 },
	{ CCI_REG16(0x2f98), 0x0019 },
	{ CCI_REG16(0x2fa2), 0x0100 },
	{ CCI_REG16(0x36b2), 0x0002 },
	{ CCI_REG16(0x3928), 0x0100 },
	{ CCI_REG16(0x39ae), 0x0200 },
	{ CCI_REG16(0x39b0), 0x0100 },
	{ CCI_REG16(0x39b2), 0x0400 },
	{ CCI_REG16(0x39b4), 0x1000 },
	{ CCI_REG16(0x39b6), 0x1000 },
	{ CCI_REG16(0x39b8), 0x0400 },
	{ CCI_REG16(0x39ba), 0x1000 },
	{ CCI_REG16(0x39bc), 0x1000 },
	{ CCI_REG16(0x39d8), 0x0100 },
	{ CCI_REG16(0x39da), 0x0400 },
	{ CCI_REG16(0x39dc), 0x1000 },
	{ CCI_REG16(0x39de), 0x0ff0 },
	{ CCI_REG16(0x39e0), 0x0400 },
	{ CCI_REG16(0x39e2), 0x1000 },
	{ CCI_REG16(0x39e4), 0x1000 },
	{ CCI_REG16(0x39e6), 0x1000 },
	{ CCI_REG16(0x3a00), 0x0100 },
	{ CCI_REG16(0x3a02), 0x0400 },
	{ CCI_REG16(0x3a04), 0x1000 },
	{ CCI_REG16(0x3a08), 0x0400 },
	{ CCI_REG16(0x3a0a), 0x1000 },
	{ CCI_REG16(0x3a0c), 0x1000 },
	{ CCI_REG16(0x3a28), 0x0100 },
	{ CCI_REG16(0x3a2a), 0x0400 },
	{ CCI_REG16(0x3a2c), 0x1000 },
	{ CCI_REG16(0x3a2e), 0x1000 },
	{ CCI_REG16(0x3a30), 0x0400 },
	{ CCI_REG16(0x3a32), 0x1000 },
	{ CCI_REG16(0x3a34), 0x1000 },
	{ CCI_REG16(0x504e), 0x0008 },
	{ CCI_REG16(0x5050), 0x0808 },
	{ CCI_REG16(0x5052), 0x0808 },
	{ CCI_REG16(0x5054), 0x0808 },
	{ CCI_REG16(0x5056), 0x0801 },
	{ CCI_REG16(0x5060), 0x0200 },
	{ CCI_REG16(0x51d0), 0x0001 },
	{ CCI_REG16(0x51d4), 0x3701 },
	{ CCI_REG16(0x51e6), 0x049b },
	{ CCI_REG16(0x51f4), 0x1fe0 },
	{ CCI_REG16(0x51f6), 0x1800 },
	{ CCI_REG16(0x5364), 0x0000 },
	{ CCI_REG16(0x537c), 0x00ff },
	{ CCI_REG16(0x5a20), 0x0101 },
	{ CCI_REG16(0x5a80), 0x0000 },
	{ CCI_REG16(0x5a82), 0x0100 },
	{ CCI_REG16(0x6140), 0x0000 },
	{ CCI_REG16(0x6430), 0x0100 },
	{ CCI_REG16(0x6432), 0x0100 },
	{ CCI_REG16(0x67b8), 0x0001 },
	{ CCI_REG16(0x7bc4), 0x0002 },
	{ CCI_REG16(0x7e7c), 0x0002 },
	{ CCI_REG16(0xa130), 0x5110 },
	{ CCI_REG16(0xa132), 0x0080 },
	{ CCI_REG16(0xa136), 0x0008 },
	{ CCI_REG16(0xa142), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0x389a), 0x0200 },
	{ CCI_REG16(0x3900), 0x0800 },
	{ CCI_REG16(0x3902), 0x3e3a },
	{ CCI_REG16(0x3904), 0x3f4a },
	{ CCI_REG16(0x3906), 0x3d3e },
	{ CCI_REG16(0x3a26), 0x0100 },
	{ CCI_REG16(0x3a28), 0x0020 },
	{ CCI_REG16(0x3a2a), 0x003f },
	{ CCI_REG16(0x3a2c), 0x007f },
	{ CCI_REG16(0x3a2e), 0x00ff },
	{ CCI_REG16(0x3a30), 0x01ff },
	{ CCI_REG16(0x3a32), 0x05ff },
	{ CCI_REG16(0x3a34), 0x0800 },
	{ CCI_REG16(0x3a36), 0x003b },
	{ CCI_REG16(0x3a38), 0x001f },
	{ CCI_REG16(0x3a3a), 0x003b },
	{ CCI_REG16(0x3a3c), 0x001f },
	{ CCI_REG16(0x3a3e), 0x001d },
	{ CCI_REG16(0x3a40), 0x001d },
	{ CCI_REG16(0x3a66), 0x4000 },
	{ CCI_REG16(0x3b04), 0x0100 },
	{ CCI_REG16(0x3b06), 0x01ff },
	{ CCI_REG16(0x3b08), 0x03ff },
	{ CCI_REG16(0x3b0a), 0x05ff },
	{ CCI_REG16(0x3b0c), 0x0800 },
	{ CCI_REG16(0x3b10), 0x4000 },
	{ CCI_REG16(0x3b12), 0xf4d0 },
	{ CCI_REG16(0x3b14), 0x4000 },
	{ CCI_REG16(0x3b16), 0xa406 },
	{ CCI_REG16(0x3b18), 0x4000 },
	{ CCI_REG16(0x3b1a), 0xa400 },
	{ CCI_REG16(0x3b1c), 0x4000 },
	{ CCI_REG16(0x3b1e), 0xa40c },
	{ CCI_REG16(0x3b20), 0x4000 },
	{ CCI_REG16(0x3b22), 0xa454 },
	{ CCI_REG16(0x3b24), 0x003f },
	{ CCI_REG16(0x3b26), 0x003f },
	{ CCI_REG16(0x3b28), 0x003f },
	{ CCI_REG16(0x3b2a), 0x003f },
	{ CCI_REG16(0x3b2c), 0x003f },
	{ CCI_REG16(0x3b2e), 0x003f },
	{ CCI_REG16(0x3b30), 0x003f },
	{ CCI_REG16(0x3b32), 0x003f },
	{ CCI_REG16(0x3b34), 0x0206 },
	{ CCI_REG16(0x3b36), 0x0206 },
	{ CCI_REG16(0x3b38), 0x0206 },
	{ CCI_REG16(0x3b3a), 0x0206 },
	{ CCI_REG16(0x3b3c), 0x0206 },
	{ CCI_REG16(0x3b3e), 0x0206 },
	{ CCI_REG16(0x3b40), 0x0206 },
	{ CCI_REG16(0x3b42), 0x0206 },
	{ CCI_REG16(0x3b44), 0x7110 },
	{ CCI_REG16(0x3b46), 0x7110 },
	{ CCI_REG16(0x3b48), 0x7110 },
	{ CCI_REG16(0x3b4a), 0x5110 },
	{ CCI_REG16(0x3b4c), 0x5110 },
	{ CCI_REG16(0x3b4e), 0x5110 },
	{ CCI_REG16(0x3b50), 0x5110 },
	{ CCI_REG16(0x3b52), 0x5110 },
	{ CCI_REG16(0x3b54), 0x0005 },
	{ CCI_REG16(0x3b56), 0x0002 },
	{ CCI_REG16(0x3b58), 0x0001 },
	{ CCI_REG16(0x3b5a), 0x0003 },
	{ CCI_REG16(0x3b5c), 0x0003 },
	{ CCI_REG16(0x3b5e), 0x0005 },
	{ CCI_REG16(0x3b60), 0x0005 },
	{ CCI_REG16(0x3b62), 0x0005 },
	{ CCI_REG16(0x3b64), 0x0000 },
	{ CCI_REG16(0x3b66), 0x0000 },
	{ CCI_REG16(0x3b68), 0x0000 },
	{ CCI_REG16(0x3b6a), 0x0000 },
	{ CCI_REG16(0x3b6c), 0x0000 },
	{ CCI_REG16(0x3b6e), 0x0000 },
	{ CCI_REG16(0x3b70), 0x0000 },
	{ CCI_REG16(0x3b72), 0x0000 },
	{ CCI_REG16(0x3b74), 0x0001 },
	{ CCI_REG16(0x3b76), 0x0100 },
	{ CCI_REG16(0x3b78), 0x0200 },
	{ CCI_REG16(0x3b7a), 0x03ff },
	{ CCI_REG16(0x3b7c), 0x0400 },
	{ CCI_REG16(0x3b7e), 0x1000 },
	{ CCI_REG16(0x3b80), 0x4000 },
	{ CCI_REG16(0x3b82), 0x0000 },
	{ CCI_REG16(0x3b84), 0x0000 },
	{ CCI_REG16(0x3b86), 0x0000 },
	{ CCI_REG16(0x3b88), 0x0000 },
	{ CCI_REG16(0x3b8a), 0xffac },
	{ CCI_REG16(0x3b8c), 0xffac },
	{ CCI_REG16(0x3b8e), 0xffac },
	{ CCI_REG16(0x3b90), 0xffac },
	{ CCI_REG16(0x3b92), 0xffac },
	{ CCI_REG16(0x3b94), 0xffac },
	{ CCI_REG16(0x3b96), 0xffac },
	{ CCI_REG16(0x3b98), 0xffac },
	{ CCI_REG16(0x3b9a), 0x0000 },
	{ CCI_REG16(0x3b9c), 0x0000 },
	{ CCI_REG16(0x3b9e), 0x0000 },
	{ CCI_REG16(0x3ba0), 0x0000 },
	{ CCI_REG16(0x3ba2), 0x0000 },
	{ CCI_REG16(0x3ba4), 0x0000 },
	{ CCI_REG16(0x3ba6), 0x0000 },
	{ CCI_REG16(0x3ba8), 0x0000 },
	{ CCI_REG16(0x3baa), 0x0000 },
	{ CCI_REG16(0x3bac), 0x0000 },
	{ CCI_REG16(0x3bae), 0xff59 },
	{ CCI_REG16(0x3bb0), 0xff59 },
	{ CCI_REG16(0x66e0), 0x4000 },
	{ CCI_REG16(0x66e2), 0xa40c },
	{ CCI_REG16(0x66e4), 0x4000 },
	{ CCI_REG16(0x66e6), 0xf4d0 },
	{ CCI_REG16(0x397c), 0x06cd },
	{ CCI_REG16(0x3988), 0x06cd },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0086), 0x0800 },
	{ CCI_REG16(0x010c), 0x0100 },
	{ CCI_REG16(0x0114), 0x0201 },
	{ CCI_REG16(0x0118), 0x0104 },
	{ CCI_REG16(0x011a), 0x0401 },
	{ CCI_REG16(0x0136), 0x1894 },
	{ CCI_REG16(0x013e), 0x0000 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0300), 0x000a },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0004 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0002 },
	{ CCI_REG16(0x030e), 0x0004 },
	{ CCI_REG16(0x0310), 0x01ba },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0380), 0x0002 },
	{ CCI_REG16(0x0384), 0x0002 },
	{ CCI_REG16(0x0400), 0x1010 },
	{ CCI_REG16(0x0408), 0x0100 },
	{ CCI_REG16(0x040a), 0x0100 },
	{ CCI_REG16(0x040c), 0x0000 },
	{ CCI_REG16(0x0b00), 0x0080 },
	{ CCI_REG16(0x0b02), 0x0203 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0x0b08), 0x0100 },
	{ CCI_REG16(0x0b0a), 0x0101 },
	{ CCI_REG16(0x0b30), 0x01ff },
	{ CCI_REG16(0x0b80), 0x0100 },
	{ CCI_REG16(0x0b90), 0x0011 },
	{ CCI_REG16(0x0c04), 0x0000 },
	{ CCI_REG16(0x0fe0), 0x0000 },
	{ CCI_REG16(0x0fe8), 0xe3c1 },
	{ CCI_REG16(0x1126), 0x0000 },
	{ CCI_REG16(0x1132), 0x0000 },
	{ CCI_REG16(0xa402), 0x1018 },
	{ CCI_REG16(0xa404), 0x101f },
	{ CCI_REG16(0xf400), 0x0001 },
	{ CCI_REG16(0xf490), 0x0012 },
	{ CCI_REG16(0xf494), 0x0014 },
	{ CCI_REG16(0xf4ac), 0x3f82 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x142e },
	{ CCI_REG16(0x6f12), 0x0302 },
	{ CCI_REG16(0x6f12), 0x0203 },
	{ CCI_REG16(0x602a), 0x783a },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x781c },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x7848 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x602a), 0x784c },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0a70), 0x0001 },
	{ CCI_REG16(0x0a72), 0x0100 },
};

/* 4080x3072: FLL 7546, LLP 5776, VT 1307660000, OP 1862460000, bis 30.0 fps, Reserve 32 */
static const struct cci_reg_sequence gn1_mode_4080x3072_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x132a), 0x2800 },
	{ CCI_REG16(0x132c), 0x2800 },
	{ CCI_REG16(0x21a4), 0x0030 },
	{ CCI_REG16(0x2286), 0x0101 },
	{ CCI_REG16(0x2b72), 0x001f },
	{ CCI_REG16(0x3092), 0x010c },
	{ CCI_REG16(0x39be), 0x0fe0 },
	{ CCI_REG16(0x3a06), 0x1000 },
	{ CCI_REG16(0x3a0e), 0x1000 },
	{ CCI_REG16(0x3a36), 0x0fe0 },
	{ CCI_REG16(0x5016), 0x0008 },
	{ CCI_REG16(0xa134), 0x0004 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0x3992), 0x1008 },
	{ CCI_REG16(0x3994), 0x1008 },
	{ CCI_REG16(0x3996), 0x1008 },
	{ CCI_REG16(0x3998), 0x1008 },
	{ CCI_REG16(0x399a), 0x1008 },
	{ CCI_REG16(0x399c), 0x1008 },
	{ CCI_REG16(0x399e), 0x1008 },
	{ CCI_REG16(0x39a0), 0x1008 },
	{ CCI_REG16(0x39a2), 0x1008 },
	{ CCI_REG16(0x39a4), 0x1008 },
	{ CCI_REG16(0x39a6), 0x1008 },
	{ CCI_REG16(0x39a8), 0x1008 },
	{ CCI_REG16(0x39aa), 0x1008 },
	{ CCI_REG16(0x39ac), 0x1008 },
	{ CCI_REG16(0x39ae), 0x1008 },
	{ CCI_REG16(0x39b0), 0x1008 },
	{ CCI_REG16(0x39f2), 0x1000 },
	{ CCI_REG16(0x39f4), 0x1000 },
	{ CCI_REG16(0x39f6), 0x1000 },
	{ CCI_REG16(0x39f8), 0x1000 },
	{ CCI_REG16(0x39fa), 0x1000 },
	{ CCI_REG16(0x39fc), 0x1000 },
	{ CCI_REG16(0x39fe), 0x1000 },
	{ CCI_REG16(0x3a00), 0x1000 },
	{ CCI_REG16(0x3a02), 0x1000 },
	{ CCI_REG16(0x3a04), 0x1000 },
	{ CCI_REG16(0x3a06), 0x1000 },
	{ CCI_REG16(0x3a08), 0x1000 },
	{ CCI_REG16(0x3a0a), 0x1000 },
	{ CCI_REG16(0x3a0c), 0x1000 },
	{ CCI_REG16(0x3a0e), 0x1000 },
	{ CCI_REG16(0x3a10), 0x1000 },
	{ CCI_REG16(0x3a46), 0x0000 },
	{ CCI_REG16(0x66e8), 0x0005 },
	{ CCI_REG16(0x66ea), 0x0006 },
	{ CCI_REG16(0x66ec), 0x0006 },
	{ CCI_REG16(0x66ee), 0x0003 },
	{ CCI_REG16(0x66f0), 0x0002 },
	{ CCI_REG16(0x66f2), 0x0002 },
	{ CCI_REG16(0x66f4), 0x0002 },
	{ CCI_REG16(0x66f6), 0x0001 },
	{ CCI_REG16(0x66f8), 0x0001 },
	{ CCI_REG16(0x66fa), 0x0001 },
	{ CCI_REG16(0x66fc), 0x0001 },
	{ CCI_REG16(0x66fe), 0x0001 },
	{ CCI_REG16(0x6700), 0x0001 },
	{ CCI_REG16(0x6702), 0x0001 },
	{ CCI_REG16(0x6704), 0x0001 },
	{ CCI_REG16(0x6706), 0x0001 },
	{ CCI_REG16(0x6708), 0x0001 },
	{ CCI_REG16(0x670a), 0x0001 },
	{ CCI_REG16(0x670c), 0x0001 },
	{ CCI_REG16(0x670e), 0x0001 },
	{ CCI_REG16(0x6710), 0x0001 },
	{ CCI_REG16(0x6712), 0x0001 },
	{ CCI_REG16(0x6714), 0x0001 },
	{ CCI_REG16(0x6716), 0x0001 },
	{ CCI_REG16(0x6718), 0x0001 },
	{ CCI_REG16(0x671a), 0x0002 },
	{ CCI_REG16(0x671c), 0x0002 },
	{ CCI_REG16(0x671e), 0x0002 },
	{ CCI_REG16(0x6720), 0x0002 },
	{ CCI_REG16(0x6722), 0x0002 },
	{ CCI_REG16(0x6724), 0x0002 },
	{ CCI_REG16(0x6726), 0x0002 },
	{ CCI_REG16(0x6728), 0x0002 },
	{ CCI_REG16(0x672a), 0x0002 },
	{ CCI_REG16(0x672c), 0x0002 },
	{ CCI_REG16(0x672e), 0x0002 },
	{ CCI_REG16(0x6730), 0x0002 },
	{ CCI_REG16(0x6732), 0x0002 },
	{ CCI_REG16(0x6734), 0x0002 },
	{ CCI_REG16(0x6736), 0x0002 },
	{ CCI_REG16(0x6738), 0x0002 },
	{ CCI_REG16(0x673a), 0x0002 },
	{ CCI_REG16(0x673c), 0x0002 },
	{ CCI_REG16(0x673e), 0x0002 },
	{ CCI_REG16(0x6740), 0x0002 },
	{ CCI_REG16(0x6742), 0x0002 },
	{ CCI_REG16(0x6744), 0x0002 },
	{ CCI_REG16(0x6746), 0x0002 },
	{ CCI_REG16(0x6748), 0x0002 },
	{ CCI_REG16(0x674a), 0x0002 },
	{ CCI_REG16(0x674c), 0x0002 },
	{ CCI_REG16(0x674e), 0x0002 },
	{ CCI_REG16(0x6750), 0x0002 },
	{ CCI_REG16(0x6752), 0x0002 },
	{ CCI_REG16(0x6754), 0x0002 },
	{ CCI_REG16(0x6756), 0x0002 },
	{ CCI_REG16(0x6758), 0x0002 },
	{ CCI_REG16(0x675a), 0x0002 },
	{ CCI_REG16(0x675c), 0x0002 },
	{ CCI_REG16(0x675e), 0x0002 },
	{ CCI_REG16(0x6760), 0x0002 },
	{ CCI_REG16(0x6762), 0x0002 },
	{ CCI_REG16(0x6764), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0306), 0x010a },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0340), 0x1d7a },
	{ CCI_REG16(0x0342), 0x1690 },
	{ CCI_REG16(0x0344), 0x0010 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x0348), 0x3fce },
	{ CCI_REG16(0x034a), 0x181e },
	{ CCI_REG16(0x034c), 0x0ff0 },
	{ CCI_REG16(0x034e), 0x0c00 },
	{ CCI_REG16(0x0352), 0x0008 },
	{ CCI_REG16(0x0382), 0x0002 },
	{ CCI_REG16(0x0386), 0x0002 },
	{ CCI_REG16(0x0900), 0x2222 },
	{ CCI_REG16(0x0c02), 0x0002 },
	{ CCI_REG16(0x0c06), 0x0300 },
	{ CCI_REG16(0x1124), 0x4220 },
	{ CCI_REG16(0x1130), 0x4500 },
	{ CCI_REG16(0xf49c), 0x0004 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/* 4080x2288: FLL 3773, LLP 5776, VT 1307660000, OP 1862460000, bis 60.0 fps, Reserve 32 */
static const struct cci_reg_sequence gn1_mode_4080x2288_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x132a), 0x2800 },
	{ CCI_REG16(0x132c), 0x2800 },
	{ CCI_REG16(0x21a4), 0x0030 },
	{ CCI_REG16(0x2286), 0x0101 },
	{ CCI_REG16(0x2b72), 0x001f },
	{ CCI_REG16(0x3092), 0x010c },
	{ CCI_REG16(0x39be), 0x0fe0 },
	{ CCI_REG16(0x3a06), 0x1000 },
	{ CCI_REG16(0x3a0e), 0x1000 },
	{ CCI_REG16(0x3a36), 0x0fe0 },
	{ CCI_REG16(0x5016), 0x0008 },
	{ CCI_REG16(0xa134), 0x0004 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0x3992), 0x1008 },
	{ CCI_REG16(0x3994), 0x1008 },
	{ CCI_REG16(0x3996), 0x1008 },
	{ CCI_REG16(0x3998), 0x1008 },
	{ CCI_REG16(0x399a), 0x1008 },
	{ CCI_REG16(0x399c), 0x1008 },
	{ CCI_REG16(0x399e), 0x1008 },
	{ CCI_REG16(0x39a0), 0x1008 },
	{ CCI_REG16(0x39a2), 0x1008 },
	{ CCI_REG16(0x39a4), 0x1008 },
	{ CCI_REG16(0x39a6), 0x1008 },
	{ CCI_REG16(0x39a8), 0x1008 },
	{ CCI_REG16(0x39aa), 0x1008 },
	{ CCI_REG16(0x39ac), 0x1008 },
	{ CCI_REG16(0x39ae), 0x1008 },
	{ CCI_REG16(0x39b0), 0x1008 },
	{ CCI_REG16(0x39f2), 0x1000 },
	{ CCI_REG16(0x39f4), 0x1000 },
	{ CCI_REG16(0x39f6), 0x1000 },
	{ CCI_REG16(0x39f8), 0x1000 },
	{ CCI_REG16(0x39fa), 0x1000 },
	{ CCI_REG16(0x39fc), 0x1000 },
	{ CCI_REG16(0x39fe), 0x1000 },
	{ CCI_REG16(0x3a00), 0x1000 },
	{ CCI_REG16(0x3a02), 0x1000 },
	{ CCI_REG16(0x3a04), 0x1000 },
	{ CCI_REG16(0x3a06), 0x1000 },
	{ CCI_REG16(0x3a08), 0x1000 },
	{ CCI_REG16(0x3a0a), 0x1000 },
	{ CCI_REG16(0x3a0c), 0x1000 },
	{ CCI_REG16(0x3a0e), 0x1000 },
	{ CCI_REG16(0x3a10), 0x1000 },
	{ CCI_REG16(0x3a46), 0x0000 },
	{ CCI_REG16(0x66e8), 0x0005 },
	{ CCI_REG16(0x66ea), 0x0006 },
	{ CCI_REG16(0x66ec), 0x0006 },
	{ CCI_REG16(0x66ee), 0x0003 },
	{ CCI_REG16(0x66f0), 0x0002 },
	{ CCI_REG16(0x66f2), 0x0002 },
	{ CCI_REG16(0x66f4), 0x0002 },
	{ CCI_REG16(0x66f6), 0x0001 },
	{ CCI_REG16(0x66f8), 0x0001 },
	{ CCI_REG16(0x66fa), 0x0001 },
	{ CCI_REG16(0x66fc), 0x0001 },
	{ CCI_REG16(0x66fe), 0x0001 },
	{ CCI_REG16(0x6700), 0x0001 },
	{ CCI_REG16(0x6702), 0x0001 },
	{ CCI_REG16(0x6704), 0x0001 },
	{ CCI_REG16(0x6706), 0x0001 },
	{ CCI_REG16(0x6708), 0x0001 },
	{ CCI_REG16(0x670a), 0x0001 },
	{ CCI_REG16(0x670c), 0x0001 },
	{ CCI_REG16(0x670e), 0x0001 },
	{ CCI_REG16(0x6710), 0x0001 },
	{ CCI_REG16(0x6712), 0x0001 },
	{ CCI_REG16(0x6714), 0x0001 },
	{ CCI_REG16(0x6716), 0x0001 },
	{ CCI_REG16(0x6718), 0x0001 },
	{ CCI_REG16(0x671a), 0x0002 },
	{ CCI_REG16(0x671c), 0x0002 },
	{ CCI_REG16(0x671e), 0x0002 },
	{ CCI_REG16(0x6720), 0x0002 },
	{ CCI_REG16(0x6722), 0x0002 },
	{ CCI_REG16(0x6724), 0x0002 },
	{ CCI_REG16(0x6726), 0x0002 },
	{ CCI_REG16(0x6728), 0x0002 },
	{ CCI_REG16(0x672a), 0x0002 },
	{ CCI_REG16(0x672c), 0x0002 },
	{ CCI_REG16(0x672e), 0x0002 },
	{ CCI_REG16(0x6730), 0x0002 },
	{ CCI_REG16(0x6732), 0x0002 },
	{ CCI_REG16(0x6734), 0x0002 },
	{ CCI_REG16(0x6736), 0x0002 },
	{ CCI_REG16(0x6738), 0x0002 },
	{ CCI_REG16(0x673a), 0x0002 },
	{ CCI_REG16(0x673c), 0x0002 },
	{ CCI_REG16(0x673e), 0x0002 },
	{ CCI_REG16(0x6740), 0x0002 },
	{ CCI_REG16(0x6742), 0x0002 },
	{ CCI_REG16(0x6744), 0x0002 },
	{ CCI_REG16(0x6746), 0x0002 },
	{ CCI_REG16(0x6748), 0x0002 },
	{ CCI_REG16(0x674a), 0x0002 },
	{ CCI_REG16(0x674c), 0x0002 },
	{ CCI_REG16(0x674e), 0x0002 },
	{ CCI_REG16(0x6750), 0x0002 },
	{ CCI_REG16(0x6752), 0x0002 },
	{ CCI_REG16(0x6754), 0x0002 },
	{ CCI_REG16(0x6756), 0x0002 },
	{ CCI_REG16(0x6758), 0x0002 },
	{ CCI_REG16(0x675a), 0x0002 },
	{ CCI_REG16(0x675c), 0x0002 },
	{ CCI_REG16(0x675e), 0x0002 },
	{ CCI_REG16(0x6760), 0x0002 },
	{ CCI_REG16(0x6762), 0x0002 },
	{ CCI_REG16(0x6764), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0306), 0x010a },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0340), 0x0ebd },
	{ CCI_REG16(0x0342), 0x1690 },
	{ CCI_REG16(0x0344), 0x0010 },
	{ CCI_REG16(0x0346), 0x0310 },
	{ CCI_REG16(0x0348), 0x3fce },
	{ CCI_REG16(0x034a), 0x150e },
	{ CCI_REG16(0x034c), 0x0ff0 },
	{ CCI_REG16(0x034e), 0x08f0 },
	{ CCI_REG16(0x0352), 0x0008 },
	{ CCI_REG16(0x0382), 0x0002 },
	{ CCI_REG16(0x0386), 0x0002 },
	{ CCI_REG16(0x0900), 0x2222 },
	{ CCI_REG16(0x0c02), 0x0002 },
	{ CCI_REG16(0x0c06), 0x023c },
	{ CCI_REG16(0x1124), 0x4220 },
	{ CCI_REG16(0x1130), 0x4500 },
	{ CCI_REG16(0xf49c), 0x0004 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/* 2032x1536: FLL 7264, LLP 3000, VT 1307660000, OP 1862460000, bis 60.0 fps, Reserve 14 */
static const struct cci_reg_sequence gn1_mode_2032x1536_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x132a), 0x1600 },
	{ CCI_REG16(0x132c), 0x1600 },
	{ CCI_REG16(0x21a4), 0x002e },
	{ CCI_REG16(0x2286), 0x0102 },
	{ CCI_REG16(0x2b72), 0x0005 },
	{ CCI_REG16(0x3092), 0x0086 },
	{ CCI_REG16(0x39be), 0x0fb0 },
	{ CCI_REG16(0x3a06), 0x1010 },
	{ CCI_REG16(0x3a0e), 0x1020 },
	{ CCI_REG16(0x3a36), 0x1000 },
	{ CCI_REG16(0x5016), 0x0000 },
	{ CCI_REG16(0xa134), 0x0006 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0x3992), 0x1004 },
	{ CCI_REG16(0x3994), 0x1004 },
	{ CCI_REG16(0x3996), 0x1004 },
	{ CCI_REG16(0x3998), 0x1004 },
	{ CCI_REG16(0x399a), 0x1004 },
	{ CCI_REG16(0x399c), 0x1004 },
	{ CCI_REG16(0x399e), 0x1004 },
	{ CCI_REG16(0x39a0), 0x1004 },
	{ CCI_REG16(0x39a2), 0x1004 },
	{ CCI_REG16(0x39a4), 0x1004 },
	{ CCI_REG16(0x39a6), 0x1004 },
	{ CCI_REG16(0x39a8), 0x1004 },
	{ CCI_REG16(0x39aa), 0x1004 },
	{ CCI_REG16(0x39ac), 0x1004 },
	{ CCI_REG16(0x39ae), 0x1004 },
	{ CCI_REG16(0x39b0), 0x1004 },
	{ CCI_REG16(0x39f2), 0x1004 },
	{ CCI_REG16(0x39f4), 0x1004 },
	{ CCI_REG16(0x39f6), 0x1004 },
	{ CCI_REG16(0x39f8), 0x1004 },
	{ CCI_REG16(0x39fa), 0x1004 },
	{ CCI_REG16(0x39fc), 0x1004 },
	{ CCI_REG16(0x39fe), 0x1004 },
	{ CCI_REG16(0x3a00), 0x1004 },
	{ CCI_REG16(0x3a02), 0x1004 },
	{ CCI_REG16(0x3a04), 0x1004 },
	{ CCI_REG16(0x3a06), 0x1004 },
	{ CCI_REG16(0x3a08), 0x1004 },
	{ CCI_REG16(0x3a0a), 0x1004 },
	{ CCI_REG16(0x3a0c), 0x1004 },
	{ CCI_REG16(0x3a0e), 0x1004 },
	{ CCI_REG16(0x3a10), 0x1004 },
	{ CCI_REG16(0x3a46), 0x0100 },
	{ CCI_REG16(0x66e8), 0x0002 },
	{ CCI_REG16(0x66ea), 0x0003 },
	{ CCI_REG16(0x66ec), 0x0004 },
	{ CCI_REG16(0x66ee), 0x0001 },
	{ CCI_REG16(0x66f0), 0x0001 },
	{ CCI_REG16(0x66f2), 0x0001 },
	{ CCI_REG16(0x66f4), 0x0001 },
	{ CCI_REG16(0x66f6), 0x0000 },
	{ CCI_REG16(0x66f8), 0x0000 },
	{ CCI_REG16(0x66fa), 0x0000 },
	{ CCI_REG16(0x66fc), 0x0000 },
	{ CCI_REG16(0x66fe), 0x0000 },
	{ CCI_REG16(0x6700), 0x0000 },
	{ CCI_REG16(0x6702), 0x0000 },
	{ CCI_REG16(0x6704), 0x0000 },
	{ CCI_REG16(0x6706), 0x0000 },
	{ CCI_REG16(0x6708), 0x0000 },
	{ CCI_REG16(0x670a), 0x0000 },
	{ CCI_REG16(0x670c), 0x0000 },
	{ CCI_REG16(0x670e), 0x0000 },
	{ CCI_REG16(0x6710), 0x0000 },
	{ CCI_REG16(0x6712), 0x0000 },
	{ CCI_REG16(0x6714), 0x0000 },
	{ CCI_REG16(0x6716), 0x0001 },
	{ CCI_REG16(0x6718), 0x0001 },
	{ CCI_REG16(0x671a), 0x0001 },
	{ CCI_REG16(0x671c), 0x0001 },
	{ CCI_REG16(0x671e), 0x0001 },
	{ CCI_REG16(0x6720), 0x0001 },
	{ CCI_REG16(0x6722), 0x0001 },
	{ CCI_REG16(0x6724), 0x0001 },
	{ CCI_REG16(0x6726), 0x0001 },
	{ CCI_REG16(0x6728), 0x0001 },
	{ CCI_REG16(0x672a), 0x0001 },
	{ CCI_REG16(0x672c), 0x0001 },
	{ CCI_REG16(0x672e), 0x0001 },
	{ CCI_REG16(0x6730), 0x0001 },
	{ CCI_REG16(0x6732), 0x0001 },
	{ CCI_REG16(0x6734), 0x0001 },
	{ CCI_REG16(0x6736), 0x0001 },
	{ CCI_REG16(0x6738), 0x0001 },
	{ CCI_REG16(0x673a), 0x0001 },
	{ CCI_REG16(0x673c), 0x0001 },
	{ CCI_REG16(0x673e), 0x0001 },
	{ CCI_REG16(0x6740), 0x0001 },
	{ CCI_REG16(0x6742), 0x0001 },
	{ CCI_REG16(0x6744), 0x0001 },
	{ CCI_REG16(0x6746), 0x0001 },
	{ CCI_REG16(0x6748), 0x0001 },
	{ CCI_REG16(0x674a), 0x0001 },
	{ CCI_REG16(0x674c), 0x0001 },
	{ CCI_REG16(0x674e), 0x0001 },
	{ CCI_REG16(0x6750), 0x0001 },
	{ CCI_REG16(0x6752), 0x0001 },
	{ CCI_REG16(0x6754), 0x0001 },
	{ CCI_REG16(0x6756), 0x0001 },
	{ CCI_REG16(0x6758), 0x0001 },
	{ CCI_REG16(0x675a), 0x0001 },
	{ CCI_REG16(0x675c), 0x0001 },
	{ CCI_REG16(0x675e), 0x0001 },
	{ CCI_REG16(0x6760), 0x0001 },
	{ CCI_REG16(0x6762), 0x0001 },
	{ CCI_REG16(0x6764), 0x0001 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0306), 0x010a },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0340), 0x1c60 },
	{ CCI_REG16(0x0342), 0x0bb8 },
	{ CCI_REG16(0x0344), 0x0030 },
	{ CCI_REG16(0x0346), 0x0010 },
	{ CCI_REG16(0x0348), 0x3faa },
	{ CCI_REG16(0x034a), 0x180a },
	{ CCI_REG16(0x034c), 0x07f0 },
	{ CCI_REG16(0x034e), 0x0600 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0382), 0x0006 },
	{ CCI_REG16(0x0386), 0x0006 },
	{ CCI_REG16(0x0900), 0x3344 },
	{ CCI_REG16(0x0c02), 0x0000 },
	{ CCI_REG16(0x0c06), 0x0000 },
	{ CCI_REG16(0x1124), 0x4220 },
	{ CCI_REG16(0x1130), 0x4500 },
	{ CCI_REG16(0xf49c), 0x0013 },
	{ CCI_REG16(0x6000), 0x0085 },
};

struct gn1_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;
	u32 fll_def;
	u32 llp;
	u32 margin;	/* Belichtungsreserve in Zeilen */
	u32 pd_width, pd_height;	/* Dual-Pixel-PD auf VC 1, DT 0x2B (K.6e) */
	u64 pixel_rate;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

/* Crops in the 4080x3072 field (2x2 from 8160x6144) as in the mode tables */
#define GN1_MODE(w, h, l, t, cw, ch, f, p, m, pw, ph)			\
	{								\
		.width = w, .height = h,				\
		.crop = { .left = l, .top = t, .width = cw, .height = ch }, \
		.fll_def = f, .llp = p, .margin = m,			\
		.pd_width = pw, .pd_height = ph,			\
		.pixel_rate = GN1_PIXEL_RATE,				\
		.regs = gn1_mode_##w##x##h##_regs,			\
		.num_regs = ARRAY_SIZE(gn1_mode_##w##x##h##_regs),	\
	}

static const struct gn1_mode supported_modes[] = {
	/* PD sizes as in the HAL mode tables (REA K.6, K.6e) */
	GN1_MODE(4080, 3072, 0, 0, 4080, 3072, 7546, 5776, 32, 4064, 768),
	GN1_MODE(4080, 2288, 0, 392, 4080, 2288, 3773, 5776, 32, 4064, 572),
	GN1_MODE(2032, 1536, 8, 0, 4064, 3072, 7264, 3000, 14, 2016, 384),
};

static const s64 gn1_link_freq_menu[] = { GN1_LINK_FREQ };

static const char * const gn1_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Eight Vertical Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

static const struct regulator_bulk_data gn1_supplies[] = {
	{ .supply = "vdd1" },
	{ .supply = "vdd2" },
	{ .supply = "vdd3" },
};

struct gn1 {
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

static const struct gn1_mode *gn1_find_mode(u32 width, u32 height);

static inline struct gn1 *to_gn1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gn1, sd);
}

/*
 * The HAL starts with 0x0101 = 3 (H+V mirrored); the Bayer order was
 * therefore determined from the image (K.6c): GBRG in all modes. Evidence:
 * colour bars (0x0600 = 2) in mode 4080x3072 - yellow without phase (0,1),
 * cyan without (1,0); scene images of all three modes - green on (0,0)/(1,1)
 * (correlation 0.9998). The test pattern of modes 4080x2288/2032x1536 is
 * shifted by one pixel. 0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR.
 */
static unsigned int bayer = 2;
module_param(bayer, uint, 0444);
MODULE_PARM_DESC(bayer, "Bayer-Ordnung 0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR");

static const u32 gn1_codes[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10, MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10, MEDIA_BUS_FMT_SBGGR10_1X10,
};
#define GN1_MBUS_CODE	gn1_codes[bayer & 3]

static const struct gn1_mode *gn1_find_mode(u32 width, u32 height)
{
	return v4l2_find_nearest_size(supported_modes, ARRAY_SIZE(supported_modes),
				      width, height, width, height);
}

static int gn1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gn1 *gn1 = container_of(ctrl->handler, struct gn1,
					     ctrl_handler);
	const struct v4l2_mbus_framefmt *format;
	struct v4l2_subdev_state *state;
	int ret = 0;
	s64 max;

	state = v4l2_subdev_get_locked_active_state(&gn1->sd);
	format = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		max = format->height + ctrl->val -
		      gn1_find_mode(format->width, format->height)->margin;
		__v4l2_ctrl_modify_range(gn1->exposure, gn1->exposure->minimum,
					 max, gn1->exposure->step,
					 min_t(s64, gn1->exposure->val, max));
	}

	if (!pm_runtime_get_if_in_use(gn1->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(gn1->regmap, GN1_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(gn1->regmap, GN1_REG_DIG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(gn1->regmap, GN1_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gn1->regmap, GN1_REG_FLL,
			  format->height + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(gn1->regmap, GN1_REG_TEST_PATTERN, ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(gn1->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gn1_ctrl_ops = {
	.s_ctrl = gn1_set_ctrl,
};

static int gn1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = GN1_MBUS_CODE;

	return 0;
}

static int gn1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(supported_modes) ||
	    fse->code != GN1_MBUS_CODE)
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

static u32 gn1_fll_default(const struct gn1_mode *mode)
{
	u64 fll;

	if (!max_fps)
		return mode->fll_def;
	fll = div_u64(mode->pixel_rate, mode->llp * max_fps);
	return clamp_t(u64, fll, mode->fll_def, GN1_FLL_MAX);
}

static int gn1_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct gn1 *gn1 = to_gn1(sd);
	const struct gn1_mode *mode;
	struct v4l2_mbus_framefmt *framefmt;
	s64 hblank;
	u32 fll;

	/* Not while the pipeline is running (gs101-csis checks the format beforehand) */
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && media_pad_pipeline(&gn1->pad))
		return -EBUSY;

	mode = gn1_find_mode(fmt->format.width, fmt->format.height);

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = GN1_MBUS_CODE;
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

	fll = gn1_fll_default(mode);
	__v4l2_ctrl_s_ctrl_int64(gn1->pixel_rate, mode->pixel_rate);
	__v4l2_ctrl_modify_range(gn1->vblank, mode->fll_def - mode->height,
				 GN1_FLL_MAX - mode->height, 1,
				 fll - mode->height);
	__v4l2_ctrl_s_ctrl(gn1->vblank, fll - mode->height);

	hblank = mode->llp - mode->width;
	__v4l2_ctrl_modify_range(gn1->hblank, hblank, hblank, 1, hblank);

	return 0;
}

static int gn1_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GN1_PIXEL_ARRAY_WIDTH;
		sel->r.height = GN1_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int gn1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = supported_modes[0].width,
			.height = supported_modes[0].height,
		},
	};

	return gn1_set_pad_format(sd, sd_state, &fmt);
}

static int gn1_start_streaming(struct gn1 *gn1)
{
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	const struct gn1_mode *mode;
	int ret = 0;

	/* Boot sequence and base settings (with firmware patch) as in the HAL */
	cci_multi_reg_write(gn1->regmap, gn1_boot_regs, ARRAY_SIZE(gn1_boot_regs), &ret);
	if (ret)
		return ret;
	msleep(48);
	cci_multi_reg_write(gn1->regmap, gn1_init_regs,
			    ARRAY_SIZE(gn1_init_regs), &ret);

	state = v4l2_subdev_get_locked_active_state(&gn1->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = gn1_find_mode(fmt->width, fmt->height);
	cci_multi_reg_write(gn1->regmap, mode->regs, mode->num_regs, &ret);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_handler_setup(gn1->sd.ctrl_handler);
	if (ret)
		return ret;

	cci_write(gn1->regmap, GN1_REG_MODE_SELECT, GN1_MODE_STREAMING, &ret);

	return ret;
}

static int gn1_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct gn1 *gn1 = to_gn1(sd);
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (enable) {
		ret = pm_runtime_resume_and_get(gn1->dev);
		if (ret < 0)
			goto out;

		ret = gn1_start_streaming(gn1);
		if (ret)
			pm_runtime_put_autosuspend(gn1->dev);
	} else {
		cci_write(gn1->regmap, GN1_REG_MODE_SELECT, GN1_MODE_STANDBY, NULL);
		pm_runtime_put_autosuspend(gn1->dev);
	}

out:
	v4l2_subdev_unlock_state(state);

	return ret;
}

static const struct v4l2_subdev_core_ops gn1_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops gn1_video_ops = {
	.s_stream = gn1_set_stream,
};

/*
 * Image on VC 0 and the dual-pixel PD lines (left/right alternating) on
 * VC 1, both RAW10. Entry 1 carries the PD size as width | height << 16 in
 * length (local agreement with gs101-csis, the field has no dimensions).
 */
static int gn1_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
			      struct v4l2_mbus_frame_desc *fd)
{
	struct v4l2_subdev_state *state;
	const struct v4l2_mbus_framefmt *f;
	const struct gn1_mode *mode;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	f = v4l2_subdev_state_get_format(state, 0);
	mode = gn1_find_mode(f->width, f->height);

	memset(fd, 0, sizeof(*fd));
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 2;
	fd->entry[0].stream = 0;
	fd->entry[0].pixelcode = f->code;
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;
	fd->entry[1].stream = 1;
	fd->entry[1].pixelcode = f->code;
	fd->entry[1].length = mode->pd_width | mode->pd_height << 16;
	fd->entry[1].bus.csi2.vc = 1;
	fd->entry[1].bus.csi2.dt = MIPI_CSI2_DT_RAW10;
	v4l2_subdev_unlock_state(state);

	return 0;
}

static const struct v4l2_subdev_pad_ops gn1_pad_ops = {
	.enum_mbus_code = gn1_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gn1_set_pad_format,
	.enum_frame_size = gn1_enum_frame_size,
	.get_selection = gn1_get_selection,
	.get_frame_desc = gn1_get_frame_desc,
};

static const struct v4l2_subdev_ops gn1_subdev_ops = {
	.core = &gn1_core_ops,
	.video = &gn1_video_ops,
	.pad = &gn1_pad_ops,
};

static const struct media_entity_operations gn1_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_subdev_internal_ops gn1_internal_ops = {
	.init_state = gn1_init_state,
};

static int gn1_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gn1 *gn1 = to_gn1(sd);

	/* Androids Folge (LWIS): MCLK aus, Reset, ldo3, 2 ms, ldo2, ldo1 */
	pinctrl_pm_select_sleep_state(dev);
	clk_disable_unprepare(gn1->clk);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(gn1->reset_gpio, 1);
	usleep_range(1000, 2000);
	regulator_disable(gn1->supplies[2].consumer);
	usleep_range(2000, 3000);
	regulator_disable(gn1->supplies[1].consumer);
	usleep_range(1000, 2000);
	regulator_disable(gn1->supplies[0].consumer);

	return 0;
}

/* Androids Folge (LWIS): ldo1, ldo2, ldo3 je 1 ms, Reset frei, 1 ms, MCLK, 9 ms */
static int gn1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gn1 *gn1 = to_gn1(sd);
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(gn1_supplies); i++) {
		ret = regulator_enable(gn1->supplies[i].consumer);
		if (ret)
			goto err_reg;
		usleep_range(1000, 2000);
	}

	gpiod_set_value_cansleep(gn1->reset_gpio, 0);
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(gn1->clk);
	if (ret)
		goto err_reset;
	pinctrl_pm_select_default_state(dev);
	usleep_range(9000, 10000);

	return 0;

err_reset:
	gpiod_set_value_cansleep(gn1->reset_gpio, 1);
err_reg:
	while (--i >= 0)
		regulator_disable(gn1->supplies[i].consumer);
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(gn1_pm_ops, gn1_power_off,
				 gn1_power_on, NULL);

static int gn1_identify(struct gn1 *gn1)
{
	u64 val;
	int ret;

	ret = cci_read(gn1->regmap, GN1_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(gn1->dev, ret, "chip id read failed\n");

	if (val != GN1_CHIP_ID)
		return dev_err_probe(gn1->dev, -ENODEV,
				     "chip id mismatch: %llx != %x\n", val,
				     GN1_CHIP_ID);

	dev_info(gn1->dev, "GN1 found (chip id 0x%llx)\n", val);
	return 0;
}

static int gn1_init_controls(struct gn1 *gn1)
{
	const struct gn1_mode *mode = &supported_modes[0];
	struct v4l2_ctrl_handler *hdl = &gn1->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	u32 fll = gn1_fll_default(mode);
	s64 hblank = mode->llp - mode->width;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 10);
	if (ret)
		return ret;

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
					   0, 0, gn1_link_freq_menu);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gn1->pixel_rate = v4l2_ctrl_new_std(hdl, NULL,
					       V4L2_CID_PIXEL_RATE, 1, INT_MAX, 1,
					       mode->pixel_rate);
	if (gn1->pixel_rate)
		gn1->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gn1->vblank = v4l2_ctrl_new_std(hdl, &gn1_ctrl_ops, V4L2_CID_VBLANK,
					   mode->fll_def - mode->height,
					   GN1_FLL_MAX - mode->height, 1,
					   fll - mode->height);

	gn1->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (gn1->hblank)
		gn1->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gn1->exposure = v4l2_ctrl_new_std(hdl, &gn1_ctrl_ops, V4L2_CID_EXPOSURE,
					     GN1_EXPOSURE_MIN,
					     fll - mode->margin, GN1_EXPOSURE_STEP,
					     GN1_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdl, &gn1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GN1_ANA_GAIN_MIN, GN1_ANA_GAIN_MAX, 1,
			  GN1_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(hdl, &gn1_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  GN1_DGTL_GAIN_MIN, GN1_DGTL_GAIN_MAX, 1,
			  GN1_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &gn1_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(gn1_test_pattern_menu) - 1,
				     0, 0, gn1_test_pattern_menu);

	if (hdl->error) {
		ret = hdl->error;
		goto error;
	}

	ret = v4l2_fwnode_device_parse(gn1->dev, &props);
	if (ret)
		goto error;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gn1_ctrl_ops, &props);
	if (ret)
		goto error;

	gn1->sd.ctrl_handler = hdl;
	return 0;

error:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

/* The endpoint must offer 3 C-PHY trios and the link frequency of the modes */
static int gn1_check_endpoint(struct gn1 *gn1)
{
	struct v4l2_fwnode_endpoint bus_cfg = { .bus_type = V4L2_MBUS_CSI2_CPHY };
	struct fwnode_handle *ep;
	unsigned long bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(gn1->dev), NULL);
	if (!ep)
		return dev_err_probe(gn1->dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != GN1_LANES) {
		ret = dev_err_probe(gn1->dev, -EINVAL, "need 3 C-PHY trios\n");
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(gn1->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       gn1_link_freq_menu,
				       ARRAY_SIZE(gn1_link_freq_menu), &bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int gn1_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gn1 *gn1;
	int ret;

	gn1 = devm_kzalloc(dev, sizeof(*gn1), GFP_KERNEL);
	if (!gn1)
		return -ENOMEM;

	gn1->dev = dev;

	gn1->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gn1->regmap))
		return dev_err_probe(dev, PTR_ERR(gn1->regmap), "regmap\n");

	gn1->clk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(gn1->clk))
		return dev_err_probe(dev, PTR_ERR(gn1->clk), "clock\n");

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(gn1_supplies),
					    gn1_supplies, &gn1->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "regulators\n");

	gn1->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gn1->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gn1->reset_gpio), "reset gpio\n");

	ret = gn1_check_endpoint(gn1);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&gn1->sd, client, &gn1_subdev_ops);

	ret = gn1_power_on(dev);
	if (ret)
		return ret;

	ret = gn1_identify(gn1);
	if (ret)
		goto err_power_off;

	ret = gn1_init_controls(gn1);
	if (ret)
		goto err_power_off;

	gn1->sd.internal_ops = &gn1_internal_ops;
	gn1->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	gn1->sd.entity.ops = &gn1_entity_ops;
	gn1->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gn1->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&gn1->sd.entity, 1, &gn1->pad);
	if (ret)
		goto err_ctrls;

	gn1->sd.state_lock = gn1->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&gn1->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gn1->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_dont_use_autosuspend(dev);
	v4l2_subdev_cleanup(&gn1->sd);
err_entity:
	media_entity_cleanup(&gn1->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&gn1->ctrl_handler);
err_power_off:
	gn1_power_off(dev);
	return ret;
}

static void gn1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gn1 *gn1 = to_gn1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(gn1->dev);
	if (!pm_runtime_status_suspended(gn1->dev)) {
		gn1_power_off(gn1->dev);
		pm_runtime_set_suspended(gn1->dev);
	}
	pm_runtime_dont_use_autosuspend(gn1->dev);
}

static const struct of_device_id gn1_of_match[] = {
	{ .compatible = "samsung,s5kgn1" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gn1_of_match);

static struct i2c_driver gn1_i2c_driver = {
	.driver = {
		.name = "s5kgn1",
		.of_match_table = gn1_of_match,
		.pm = &gn1_pm_ops,
	},
	.probe = gn1_probe,
	.remove = gn1_remove,
};
module_i2c_driver(gn1_i2c_driver);

MODULE_DESCRIPTION("Samsung S5KGN1 sensor driver (Pixel 6, local)");
MODULE_LICENSE("GPL");

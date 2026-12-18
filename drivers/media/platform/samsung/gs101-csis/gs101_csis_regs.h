/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Registers of the CSIS receiver and the DC-PHY in the gs101 (camera K.2).
 * Offsets from Google's camera HAL (register tables in liblyric_hwl.so,
 * docs/kamera/2026-10-20-k2-hal-csis-register.txt), bit fields from
 * Samsung's CSIS v5.2 (fimc-is-hw-csi-v5_2.h, GPL).
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_CSIS_REGS_H__
#define __GS101_CSIS_REGS_H__

#include <linux/bits.h>

#define GS101_CSIS_LINKS		8

/* CSIS-Link (je 0x1000 ab 0x1A440000 + n * 0x10000) */
#define CSIS_VERSION			0x0000
#define CSIS_CMN_CTRL			0x0004
#define  CSIS_CMN_CTRL_CSI_EN		BIT(0)
#define  CSIS_CMN_CTRL_SW_RESET		BIT(1)
#define  CSIS_CMN_CTRL_UPD_SDW_CTRL	BIT(2)
#define  CSIS_CMN_CTRL_LANE_NUMBER	GENMASK(9, 8)	/* Lanes - 1 */
#define  CSIS_CMN_CTRL_INTERLEAVE	GENMASK(11, 10)	/* HAL: 3 (VC und DT) */
#define  CSIS_CMN_CTRL_DESKEW_LEVEL	GENMASK(15, 13)	/* HAL: 2 */
#define  CSIS_CMN_CTRL_UPDATE_SHADOW	GENMASK(19, 16)
#define  CSIS_CMN_CTRL_QCHANNEL_EN	BIT(20)		/* HAL after reset */
#define  CSIS_CMN_CTRL_PHY_SEL		BIT(21)		/* 0 = D-PHY */
#define CSIS_UPD_SDW			0x000c		/* gs101, nicht in v5.2 */
/*
 * Interrupts (gs101, CSIS v5.4): Bitlage aus Androids DT (csi-event-info,
 * vendor_boot) und Googles dt-bindings/lwis/platform/gs101/csi.h – weicht
 * von v5.2 ab. Quelle W1C, Maske 1 = Interrupt an.
 */
#define CSIS_INT_MSK0			0x0010
#define CSIS_INT_SRC0			0x0014		/* Fehler: Bits siehe gs101_csis_int0_name */
#define  CSIS_INT0_ERRORS		(GENMASK(6, 0) | GENMASK(23, 12))
#define  CSIS_INT0_WRONG_CONFIG		BIT(3)
/*
 * Error interrupt mask: without WRONG_CONFIG. Packets without a matching channel
 * (embedded data DT 0x12, GN1 PD on VC 1) raise it on every line; the bit
 * latches anyway and is counted along at the next interrupt (K.6c).
 */
#define  CSIS_INT0_IRQ_ERRORS		(CSIS_INT0_ERRORS & ~CSIS_INT0_WRONG_CONFIG)
/*
 * VC of unused channels: no sensor sends VC 31. With VC = channel number
 * (HAL) channel 1 accepts the GN1's PD lines (VC 1); without a PDP behind it
 * the CSIS then delivers only 8 bits per pixel to EBUF/WDMA (K.6c).
 */
#define CSIS_VC_UNUSED			31
#define CSIS_INT_MSK1			0x0018
#define CSIS_INT_SRC1			0x001c
#define  CSIS_INT1_LINE_END		BIT(0)
#define  CSIS_INT1_FRAME_END		BIT(1)
#define  CSIS_INT1_FRAME_START		BIT(2)
#define  CSIS_INT1_ERRORS		GENMASK(6, 3)	/* LOST_FE/FS, H/VRESOL_MISMATCH */
#define CSIS_FS_INT_MSK			0x0020		/* Bit n = Frame-Start Kanal n */
#define CSIS_FS_INT_SRC			0x0024
#define CSIS_FE_INT_MSK			0x0028		/* Bit n = Frame-Ende Kanal n */
#define CSIS_FE_INT_SRC			0x002c
#define CSIS_ISP_CONFIG_CH(n)		(0x0040 + (n) * 0x10)
/* v5.4 laut HAL-Settern: VC in [20:16] (Resetwerte CH1..3 = VC 1..3) */
#define  CSIS_ISP_CONFIG_DATAFORMAT	GENMASK(7, 2)
#define  CSIS_ISP_CONFIG_DECOMP_EN	BIT(8)
#define  CSIS_ISP_CONFIG_DECOMP_PREDICT	BIT(9)
#define  CSIS_ISP_CONFIG_RGB_SWAP	BIT(10)
#define  CSIS_ISP_CONFIG_PIXEL_MODE	GENMASK(13, 12)
#define  CSIS_ISP_CONFIG_BIT15_14	GENMASK(15, 14)	/* HAL: 0, Bedeutung unbekannt */
#define  CSIS_ISP_CONFIG_VC		GENMASK(20, 16)
#define CSIS_ISP_RESOL_CH(n)		(0x0044 + (n) * 0x10)
#define  CSIS_ISP_RESOL_HRESOL		GENMASK(15, 0)
#define  CSIS_ISP_RESOL_VRESOL		GENMASK(31, 16)
#define CSIS_FRM_CNT_CH0		0x0500		/* gs101 (v5.2: 0x0100) */
#define CSIS_PHY_STATUS			0x0700		/* v5.2 */
#define  CSIS_PHY_STATUS_STOP_CLK	BIT(0)
#define  CSIS_PHY_STATUS_ULPS_CLK	BIT(1)
#define  CSIS_PHY_STATUS_STOP_DAT	GENMASK(7, 4)
#define  CSIS_PHY_STATUS_ULPS_DAT	GENMASK(11, 8)
#define CSIS_PHY_CMN_CTRL		0x0704
#define  CSIS_PHY_CMN_ENABLE_CLK	BIT(0)
#define  CSIS_PHY_CMN_ENABLE_DAT	GENMASK(4, 1)

#define CSIS_LRTE_CONFIG		0x0600		/* HAL: 0x7FFF7FFF (EPD aus) */
#define CSIS_DBG_OPTION_SUITE		0x0690		/* HAL: Bit 23 setzen */
#define  CSIS_DBG_OPTION_BIT23		BIT(23)

#define CSIS_DATAFORMAT_RAW10		0x2b
#define CSIS_DATAFORMAT_UNUSED		0x3f
#define CSIS_PIXEL_MODE_DUAL		1
#define CSIS_PIXEL_MODE_QUAD		2

/* CSIS-EBUF (0x1A4C0000), Kamera i ab i * 0x20 (REA K.3) */
#define EBUF_CTRL			0x0000
#define  EBUF_CTRL_QACTIVE		BIT(1)		/* HAL "EBUF Qactive" */
#define EBUF_NUM_OF_CAMERAS		0x0004
#define EBUF_CTRL_EN(i)			(0x0014 + (i) * 0x20)
#define EBUF_OUT_SYNC_CTRL(i)		(0x0018 + (i) * 0x20)
#define EBUF_BUF_LEVEL_THRESHOLD(i)	(0x001c + (i) * 0x20)
#define EBUF_GEN_FAKE_SIGNAL(i)		(0x0020 + (i) * 0x20)
#define EBUF_CHID0_SIZE(i)		(0x0024 + (i) * 0x20)
#define EBUF_CHID1_SIZE(i)		(0x0028 + (i) * 0x20)
#define EBUF_INT_SRC			0x00d0		/* Bit i FULL, Bit 4+i FAKE_FRAME_DONE */
#define EBUF_INT_MSK			0x00d4

/* CSIS-DMA (0x1A4D0000): gemeinsamer Teil (REA K.3) */
#define DMA_CMN_CTRL			0x0008		/* Bit 0 SW-Reset, Bit 1 IP_PROCESSING */
#define DMA_CMN_CLK_CTRL		0x0014
#define DMA_CMN_CFG_CSIS1		0x0048		/* HAL: 0x100 */
#define DMA_CMN_QURGENT_EN		0x00a0		/* HAL: 3 */

/*
 * CSIS-DMA-Instanzen: ZSL 0..2 = 0x1000..0x3000, STRP 0..2 = 0x4000..0x6000,
 * CSIS-WDMA 0..3 = 0x7000..0xA000 (HAL-Offsettabelle + DT-IRQ-Namen).
 */
#define GS101_CSIS_WDMAS		4
#define GS101_CSIS_EBUFS		4
#define DMA_CSIS_WDMA(n)		(0x7000 + (n) * 0x1000)
#define DMA_CH_CTRL			0x0000
#define  DMA_CH_CTRL_ENABLE		BIT(0)
#define  DMA_CH_CTRL_UPDT_PTR_EN	BIT(1)
#define  DMA_CH_CTRL_UPDT_FRAMEPTR	GENMASK(6, 2)
#define  DMA_CH_CTRL_UPDT_SKIPPTR	GENMASK(11, 7)	/* HAL with one buffer: 0x1f */
#define DMA_CH_FMT			0x0004		/* [4:0] Datentyp, RAW10 = 7 */
#define  DMA_FMT_RAW10			7
#define DMA_CH_SKIP			0x0008
#define  DMA_CH_SKIP_EN			BIT(31)
#define DMA_CH_SKIP_SEQ			0x000c		/* buffer mask, 16-bit halves swapped */
#define  DMA_CH_SKIP_SEQ_ONE		0x00010000	/* HAL with one buffer */
#define DMA_CH_ADDR(n)			(0x0010 + (n) * 4)	/* ADDR1..32 */
#define DMA_CH_ADDRS			32
#define DMA_CH_RESOL			0x00a4		/* [14:0] width in pixels (device test r133) */
#define DMA_CH_STRIDE			0x00a8
#define DMA_CH_FCNTSEQ			0x00b0		/* bit n = buffer n valid */
/* Logical DMA channel 1 (PD of the GN1, HAL FUN_0104e2f0): registers of channel 0 + 0x100 */
#define DMA_CH1				0x0100
#define DMA_DATA_CTRL			0x0400
#define DMA_SBWC_CTRL			0x0440
#define DMA_BW_LIMIT(n)			(0x0560 + (n) * 4)	/* HAL ConfigureDmaBwLimiter, 0 = aus */
#define DMA_INT_MSK			0x0404		/* Android-DT csi-event-info */
#define DMA_INT_SRC			0x0408
#define DMA_FRO_INT_FRAME_NUM		0x0420
#define  DMA_INT_FRAME_START0		BIT(4)
#define  DMA_INT_FRAME_END0		BIT(8)
#define  DMA_INT_FRAME_END1		BIT(9)

/*
 * CMU_CSIS (0x1A400000, in pd_csis): user mux of the bus clock. After the
 * domain powers on it is at OSCCLK (24.576 MHz); Android switches to
 * CLKCMU_CSIS_BUS from CMU_TOP (cal-if gs101 cmucal-sfr.c).
 */
#define CMU_CSIS_BUS_USER		0x0600		/* PLL_CON0_MUX_CLKCMU_CSIS_BUS_USER */
#define  CMU_CSIS_BUS_USER_MUX_SEL	BIT(4)
#define  CMU_CSIS_BUS_USER_BUSY		BIT(16)
#define CMU_CSIS_DIV_BUSP		0x1800		/* CLK_CON_DIV_DIV_CLK_CSIS_BUSP */
#define  CMU_CSIS_DIV_BUSP_RATIO	GENMASK(2, 0)	/* Android: 1 (/2) */
#define  CMU_CSIS_DIV_BUSP_BUSY		BIT(16)

/* SYSREG_CSIS (0x1A420000) */
#define SYSREG_CSIS_PHY_RESET		0x0500		/* bit n = link n, polarity see ledger */
#define SYSREG_CSIS_SC_CON(n)		(0x0408 + (n) * 4)	/* HAL "CSIS_SC_CON0..2", value 7 */
#define SYSREG_CSIS_WDMA_IN(n)		(0x0414 + (n) * 4)	/* CSIS-WDMA n <- EBUF-Kanal */
#define SYSREG_CSIS_EBUF_IN(n)		(0x0430 + (n) * 4)	/* EBUF-Kanal n <- Link */

/* PMU: Isolation der CSIS-DC-PHYs, Bit 0 = Bypass (Isolation aufgehoben) */
#define GS101_PMU_PHY_CTRL_MIPI_CSIS	0x3ebc
#define GS101_PMU_MIPI_PHY_ISO_BYPASS	BIT(0)

#endif /* __GS101_CSIS_REGS_H__ */

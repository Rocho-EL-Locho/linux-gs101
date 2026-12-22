/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Registers of the gs101 display chain - only the ones used.
 * Source: Android kernel/google-modules/display, samsung/cal_9845/regs-*.h.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_REGS_H__
#define __GS101_REGS_H__

#include <linux/bits.h>

/* DECON0 "main" (0x1C300000) */
#define DECON_VERSION			0x0000
#define DECON_FRAME_COUNT		0x0004
#define DECON_GLOBAL_CON		0x0020
#define  GLOBAL_CON_OPERATION_MODE_CMD	BIT(8)
#define  GLOBAL_CON_DECON_EN		BIT(1)
#define  GLOBAL_CON_DECON_EN_F		BIT(0)
#define DECON_TRIG_CON			0x0030
#define  TRIG_CON_HW_TRIG_MASK_DECON	BIT(4)
#define  TRIG_CON_HW_TRIG_EN		BIT(0)
#define DECON_SHD_REG_UP_REQ		0x0050
#define  SHD_REG_UP_REQ_GLOBAL		BIT(31)
#define  SHD_REG_UP_REQ_CMP		BIT(20)
#define  SHD_REG_UP_REQ_WIN(w)		BIT(w)
#define DECON_INT_EN			0x0060
#define  INT_EN_FRAME_DONE		BIT(13)
#define  INT_EN_FRAME_START		BIT(12)
#define  INT_EN_MASTER			BIT(0)
#define DECON_INT_PEND			0x0070
#define  INT_PEND_FRAME_DONE		BIT(13)
#define  INT_PEND_FRAME_START		BIT(12)
#define DECON_INT_PEND_EXTRA		0x0074
#define DECON_DATA_PATH_CON_0		0x0200

/* DECON "win" (0x1C310000) and "wincon" (0x1C330000), 0x1000 per window */
#define DECON_WIN_OFFSET(w)		(0x1000 * (w))
#define WIN_END_POSITION		0x0010
#define WINCON_CON_WIN			0x0000
#define  WIN_CHMAP_GET(v)		(((v) >> 4) & 0x7)
#define  WIN_EN				BIT(0)

/* Window used by the bootloader and its data path DSC0+DSC1 → DSIM0 */
#define GS101_BOOT_WIN			5
#define GS101_BOOT_DATA_PATH		0xB1

/* DPU_DMA, Ebene L0 (0x1C0B0000) */
#define RDMA_ENABLE			0x0000
#define RDMA_IN_CTRL_0			0x0008
#define  IDMA_IMG_FORMAT_MASK		GENMASK(13, 8)
#define  IDMA_IMG_FORMAT(v)		((v) << 8)
#define RDMA_SRC_SIZE			0x0010
#define RDMA_SRC_OFFSET			0x0014
#define RDMA_IMG_SIZE			0x0018
#define RDMA_BASEADDR_Y8		0x0040
#define DMA_SHD_OFFSET			0x0400
#define GLB_DPU_DMA_VERSION		0x0F00

/* DPP, Ebene L0 (0x1C0D0000) */
#define DPP_COM_VERSION			0x0000

/* DSIM0 (0x1C2C0000) - never read RXFIFO (0x60) "just to look": reading pops */
#define DSIM_VERSION			0x0000
#define DSIM_LINK_STATUS0		0x0008
#define DSIM_LINK_STATUS1		0x000C
#define  LINK_STATUS1_CMD_MODE		BIT(26)
#define DSIM_LINK_STATUS2		0x0010
#define DSIM_LINK_STATUS3		0x0014
#define DSIM_MIPI_STATUS		0x0018
#define DSIM_ESCMODE			0x002C
#define  ESCMODE_CMD_LPDT		BIT(7)
#define DSIM_INTSRC			0x0050
#define  INTSRC_SFR_PL_FIFO_EMPTY	BIT(29)
#define  INTSRC_SFR_PH_FIFO_EMPTY	BIT(28)
#define  INTSRC_RX_DATA_DONE		BIT(18)
#define DSIM_PKTHDR			0x0058
#define  PKTHDR_BTA			BIT(24)
#define DSIM_PAYLOAD			0x005C
#define DSIM_RXFIFO			0x0060
#define DSIM_FIFOCTRL			0x0068
#define  FIFOCTRL_EMPTY_RX		BIT(12)
#define  FIFOCTRL_FULL_PH_SFR		BIT(11)
#define  FIFOCTRL_EMPTY_PH_SFR		BIT(10)
#define  FIFOCTRL_FULL_PL_SFR		BIT(9)
#define  FIFOCTRL_EMPTY_PL_SFR		BIT(8)

/*
 * Phase 5b: additionally for init and stop of DSIM0 and D-PHY
 * (cal_9845/regs-dsim.h, dsim_reg.c). Field names with DSIM_CFG_ instead
 * of CONFIG_, so they do not look like Kconfig symbols.
 */
#define DSIM_SWRST			0x0004
#define  SWRST_RESET			BIT(0)
#define DSIM_DPHY_STATUS		0x001C
#define  DPHY_STATUS_ULPS_CLK		BIT(9)	/* Hibernation: Taktlane im ULPS */
#define  DPHY_STATUS_STOPSTATE_CLK	BIT(8)
#define  DPHY_STATUS_ULPS_DAT		GENMASK(7, 4)	/* je Datenlane: im ULPS */
#define DSIM_CLK_CTRL			0x0020
#define  CLK_CTRL_CLOCK_SEL		BIT(26)	/* 1 = Wort-Takt, 0 = OSC */
#define  CLK_CTRL_NONCONT_CLOCK_LANE	BIT(25)
#define  CLK_CTRL_TX_REQUEST_HSCLK	BIT(20)
#define  CLK_CTRL_WORDCLK_EN		BIT(17)
#define  CLK_CTRL_ESCCLK_EN		BIT(16)
#define  CLK_CTRL_LANE_ESCCLK_EN	GENMASK(12, 8)
#define  CLK_CTRL_ESC_PRESCALER		GENMASK(7, 0)
#define DSIM_DESKEW_CTRL		0x0024
#define  DESKEW_CTRL_HW_EN		BIT(15)
#define DSIM_TIMEOUT			0x0028
#define  ESCMODE_STOP_STATE_CNT		GENMASK(31, 21)
/* Hibernation (cal_9845/regs-dsim.h): ULPS anfordern bzw. verlassen */
#define  ESCMODE_TX_ULPS_DATA		BIT(3)
#define  ESCMODE_TX_ULPS_DATA_EXIT	BIT(2)
#define  ESCMODE_TX_ULPS_CLK		BIT(1)
#define  ESCMODE_TX_ULPS_CLK_EXIT	BIT(0)
#define DSIM_NUM_OF_TRANSFER		0x0030
#define DSIM_UNDERRUN_CTRL		0x0034
#define DSIM_THRESHOLD			0x0038
#define DSIM_RESOL			0x003C
#define DSIM_CONFIG			0x004C
#define  DSIM_CFG_BURST_MODE		BIT(26)	/* nur Video-Mode */
#define  DSIM_CFG_HSE_DISABLE		BIT(23)	/* nur Video-Mode */
#define  DSIM_CFG_CPRS_EN		BIT(19)
#define  DSIM_CFG_VIDEO_MODE		BIT(18)
#define  DSIM_CFG_VC_ID			GENMASK(16, 15)
#define  DSIM_CFG_PIXEL_FORMAT		GENMASK(14, 9)
#define  DSIM_CFG_PER_FRAME_READ_EN	BIT(8)
#define  DSIM_CFG_EOTP_EN		BIT(7)
#define  DSIM_CFG_NUM_OF_DATA_LANE	GENMASK(6, 5)
#define  DSIM_CFG_LANES_EN		GENMASK(4, 0)	/* Bit 0 = Taktlane */
#define  INTSRC_PLL_STABLE		BIT(31)
#define DSIM_INTMSK			0x0054
#define DSIM_SFR_CTRL			0x0064
#define  SFR_CTRL_SHADOW_REG_READ_EN	BIT(1)
#define  SFR_CTRL_SHADOW_EN		BIT(0)
#define DSIM_CPRS_CTRL			0x0074
#define  CPRS_CTRL_MULTI_SLICE		BIT(3)
#define  CPRS_CTRL_NUM_SLICE		GENMASK(2, 0)
#define DSIM_SLICE01			0x0078
#define DSIM_SLICE23			0x007C
#define DSIM_CMD_CONFIG			0x0080
#define  CMD_CONFIG_PKT_GO_EN		BIT(16)
#define DSIM_CMD_TE_CTRL0		0x0084
#define DSIM_CMD_TE_CTRL1		0x0088
#define DSIM_REGS_END			0x011C	/* letztes Register im Regdump */

/* D-PHY of DSIM0 ("dphy", 0x1C2E0100) and bias ("dphy-bias", 0x1C2E0000) */
#define DPHY_BIAS_CON(n)		(0x0000 + 4 * (n))
#define DPHY_PLL_CON(n)			(0x0000 + 4 * (n))
#define  PLL_CON0_PLL_EN		BIT(12)
#define  PLL_CON0_PMS_S			GENMASK(10, 8)
#define  PLL_CON0_PMS_P			GENMASK(5, 0)
#define  PLL_CON2_PMS_M			GENMASK(9, 0)
#define  PLL_CON6_WCLK_BUF_SFT		GENMASK(11, 8)
#define DPHY_PLL_STAT0			0x0040
#define  PLL_STAT0_LOCK			BIT(0)
#define DPHY_MC_GNR_CON0		0x0200
#define DPHY_MC_GNR_CON1		0x0204
#define  GNR_CON0_PHY_READY		BIT(1)
#define  GNR_CON0_PHY_ENABLE		BIT(0)
#define DPHY_MC_ANA_CON(n)		(0x0208 + 4 * (n))
#define DPHY_MC_TIME_CON(n)		(0x0230 + 4 * (n))
#define DPHY_MC_DESKEW_CON0		0x0250
#define DPHY_MD_GNR_CON0(l)		(0x0300 + 0x100 * (l))
#define DPHY_MD_GNR_CON1(l)		(0x0304 + 0x100 * (l))
#define DPHY_MD_ANA_CON(l, n)		(0x0308 + 0x100 * (l) + 4 * (n))
#define DPHY_MD_TIME_CON(l, n)		(0x0330 + 0x100 * (l) + 4 * (n))
#define  TIME_CON0_HSTX_CLK_SEL		BIT(12)
#define  TIME_CON0_TLPX(x)		((x) << 4)
#define  TIME_CON1_ZERO(x)		((x) << 8)	/* TCLK_ZERO bzw. THS_ZERO */
#define  TIME_CON2_THS_EXIT(x)		((x) << 8)
#define  TIME_CON3_TTA_GET(x)		((x) << 4)
#define DPHY_LANES			4
#define DPHY_REGS_SIZE			0x0700
#define DPHY_BIAS_SIZE			0x0100

/* PMU GS101_PHY_CTRL_MIPI_DCPHY_M4M4 (Android phy-exynos-mipi.c) */
#define MIPI_PHY_ISO_BYPASS		BIT(0)	/* 1 = PHY an, 0 = isoliert */

/* SYSREG_DISP (0x1C221000), DISP_DPU_MIPI_PHY_CON */
#define SYSREG_DISP_MIPI_PHY_CON	0x0008
#define  MIPI_PHY_CON_SEL_RESET_DPHY0	BIT(4)	/* 0 = reset comes from SYSREG */
#define  MIPI_PHY_CON_M_RESETN_M0	BIT(0)	/* 0 = D-PHY von DSIM0 im Reset */
#define SYSREG_DISP_SIZE		0x0010

/*
 * Phase 5c: DECON0, DSC, windows, DPU_DMA and DPP for init, stop and
 * reset (cal_9845/regs-decon.h, regs-dpp.h). What the software resets
 * clear is measured: spec 5c section 3.1.
 */
#define  GLOBAL_CON_SRESET		BIT(28)
#define  GLOBAL_CON_TEN_BPC_MODE	BIT(20)
#define  GLOBAL_CON_IDLE_STATUS		BIT(5)
#define  GLOBAL_CON_RUN_STATUS		BIT(4)
#define  INT_EN_EXTRA			BIT(4)
#define DECON_INT_EN_EXTRA		0x0064
#define  INT_EXTRA_RESOURCE_CONFLICT	BIT(4)
#define  INT_EXTRA_TIME_OUT		BIT(0)
#define  INT_PEND_DQE_DIMMING_END	BIT(21)
#define  INT_PEND_DQE_DIMMING_START	BIT(20)
#define DECON_SRAM_EN_OF_PRI_0		0x0210
#define DECON_SRAM_EN_OF_PRI_1		0x0214
#define DECON_SRAM_EN_OF_SEC_0		0x0218
#define DECON_BLD_BG_IMG_SIZE_PRI	0x0220
#define DECON_OF_SIZE_0			0x0290
#define DECON_OF_SIZE_1			0x0294
#define DECON_OF_SIZE_2			0x0298
#define DECON_OF_TH_TYPE		0x029C
#define  OF_TH_TYPE_1H			5
#define DECON_OF_PIXEL_ORDER		0x02A0
#define  OF_PIXEL_ORDER_SWAP_MASK	GENMASK(6, 4)
#define DECON_OF_URGENT_EN		0x02C0
#define DECON_OF_RD_URGENT_0		0x02C4
#define DECON_OF_RD_URGENT_1		0x02C8
#define DECON_OF_WR_URGENT_0		0x02CC
#define DECON_OF_DTA_CONTROL		0x02D0
#define DECON_OF_DTA_THRESHOLD		0x02D4
#define DECON_CLOCK_CON			0x5000
#define  CLOCK_CON_GATING_MASK		0x11011111	/* Auto-CG + QACTIVE (CAL set_clkgate_mode) */

/* DECON "win" per window (DECON_WIN_OFFSET) */
#define WIN_FUNC_CON_0			0x0004
#define WIN_FUNC_CON_1			0x0008
#define WIN_START_POSITION		0x000C
#define WIN_COLORMAP_0			0x0014
#define WIN_COLORMAP_1			0x0018
#define WIN_START_TIME_CON		0x001C
#define GS101_WINDOWS			6

/* DECON "sub" (0x1C320000): DSC encoder 0/1 and DSIM interfaces */
#define DSC_OFFSET(i)			(0x1000 * (i))
#define DSC_CONTROL_0			0x0000
#define DSC_CONTROL_1			0x0004
#define  DSC_SW_RESET			BIT(28)
#define DSC_CONTROL_3			0x000C
#define DSC_PPS(b)			(0x0020 + (b))	/* b = erstes PPS-Byte, Vielfaches von 4 */
#define GS101_DSC_COUNT			2
#define DSIMIF_OFFSET(i)		(0x8000 + 0x1000 * (i))
#define DSIMIF_SEL			0x0000

/* DPU_DMA L0 */
#define  IDMA_ASSIGNED_MO_MASK		GENMASK(31, 24)
#define  IDMA_SRESET			BIT(8)
#define  IDMA_OP_STATUS			BIT(2)
#define RDMA_IRQ			0x0004
#define  IDMA_ALL_IRQ_CLEAR		0x07FB0000	/* Status, W1C */
#define  IDMA_ALL_IRQ_MASK		0x00000FF6
#define  IDMA_ALPHA_MASK		GENMASK(31, 24)
#define  IDMA_IC_MAX_MASK		GENMASK(23, 16)
#define  IDMA_SBWC_LOSSY		BIT(14)
#define  IDMA_ROT_MASK			GENMASK(6, 4)
#define  IDMA_CSET_EN			BIT(3)	/* must stay 0 */
#define  IDMA_SBWC_EN			BIT(2)
#define  IDMA_AFBC_EN			BIT(1)
#define  IDMA_BLOCK_EN			BIT(0)
#define RDMA_BASEADDR_C8		0x0044
#define RDMA_RECOVERY_CTRL		0x0070
#define RDMA_DEADLOCK_CTRL		0x0100
#define RDMA_QOS_LUT_LOW		0x0130
#define RDMA_QOS_LUT_HIGH		0x0134
#define RDMA_DYNAMIC_GATING_EN		0x0140

/* DPP L0 */
#define DPP_COM_SWRST_CON		0x0004
#define  DPP_SRESET			BIT(0)
#define DPP_COM_IRQ_CON			0x0010
#define DPP_COM_IRQ_MASK		0x0014
#define DPP_COM_IRQ_STATUS		0x0018
#define  DPP_ALL_IRQ			GENMASK(1, 0)
#define DPP_COM_LC_CON			0x0020
#define  DPP_LC_EN			BIT(0)
#define DPP_COM_IO_CON			0x0038
#define  DPP_ALPHA_SEL_PIXEL		BIT(7)	/* Alpha je Pixel statt je Bild */
#define DPP_COM_IMG_SIZE		0x003C

/*
 * CMU_DISP (0x1C200000) and SYSREG_DISP (0x1C220000), phase 5d.2: what a
 * power-off of domain DISP clears (pre-test 3, docs/phase5/2026-10-13-vorab-5d2/).
 * Only registers that exist according to cal-if/gs101/cmucal-sfr.c - reading
 * non-existent addresses hangs the device (log 2026-10-13 12:00).
 */
#define CMU_DISP_PLL_CON0_BUS_USER	0x0600	/* MUX_SEL Bit 4: 1 = Bus-Takt, 0 = OSCCLK */
#define CMU_DISP_CONTROLLER_OPTION	0x0800	/* Auto-Gating + Energieverwaltung */
#define CMU_DISP_DIV_BUSP		0x1800
#define CMU_DISP_QCH_CON(n)		(0x3004 + 4 * (n))	/* n = 0…5 */
#define CMU_DISP_QCH_COUNT		6
#define CMU_DISP_SIZE			0x4000
#define SYSREG_DISP_DRCG_EN		0x0104
#define SYSREG_DISP_MEMCLK		0x0108
#define SYSREG_DISP_BLK_SIZE		0x1000

/*
 * Phase 5f: second window and video channel DPP L1 (cal_9845/regs-decon.h,
 * regs-dpp.h, regs-hdr.h of Android). Only L1/L3/L5 have CSC, scaler and the
 * large HDR block.
 */
#define SHD_REG_UP_REQ_WINS		GENMASK(5, 0)	/* SHD_REG_UP_REQ_FOR_DECON */
#define WIN_SECURE_CON			0x0000
/* WIN_FUNC_CON_0: alpha1[31:24] alpha0[23:16] func[11:8] mult_src_sel[1:0] */
#define  WIN_ALPHA0(v)			((u32)(v) << 16)
#define  WIN_FUNC_USER_DEFINED		(0xDU << 8)
#define  WIN_ALPHA_MULT_SRC_AF		2
/* WIN_FUNC_CON_1: factor of foreground/background colour (D) and alpha (A) */
#define  WIN_COEF(fgd, bgd, fga, bga)	((u32)(fgd) << 24 | (bgd) << 16 | (fga) << 8 | (bga))
#define  WIN_COEF_ZERO			0x0	/* enum decon_win_alpha_coef */
#define  WIN_COEF_ONE			0x1
#define  WIN_COEF_PLANE_ALPHA0		0x6
#define  WIN_COEF_ALPHA_MULT		0xA
#define  WIN_COEF_1_M_ALPHA_MULT	0xB
/* WINCON */
#define  WIN_CHMAP(ch)			(((ch) & 0x7) << 4)
#define  WIN_MAPCOLOR_EN		BIT(1)
/* WIN_COLORMAP_0: A[23:16] R[9:0]; WIN_COLORMAP_1: G[25:16] B[9:0] */
#define  WIN_COLORMAP_AR(a, r)		((u32)(a) << 16 | (r))
#define  WIN_COLORMAP_GB(g, b)		((u32)(g) << 16 | (b))

/*
 * CRC over what the DSIMIF hands to the DSIM (behind the DSC), relative to
 * DSIMIF_OFFSET (cal_9845/regs-decon.h:764-767, decon_reg.c:2293-2309)
 */
#define DSIMIF_CRC_CON			0x0080
#define  DSIMIF_CRC_START		BIT(0)
#define DSIMIF_CRC_DATA_R		0x0084
#define DSIMIF_CRC_DATA_G		0x0088
#define DSIMIF_CRC_DATA_B		0x008C

/* DPU_DMA */
#define RDMA_MST_SECURITY		0x0200
#define RDMA_SLV_SECURITY		0x0204
#define RDMA_CONFIG_ERR_STATUS		0x0740
/* RDMA_IRQ status; masks 15 bits lower, enable in bit 0 */
#define  IDMA_IRQ_AXI_ADDR_ERR		BIT(26)
#define  IDMA_IRQ_LB_CONFLICT		BIT(25)
#define  IDMA_IRQ_MO_CONFLICT		BIT(24)
#define  IDMA_IRQ_FBC_ERR		BIT(23)
#define  IDMA_IRQ_RECOVERY		BIT(22)
#define  IDMA_IRQ_CONFIG_ERR		BIT(21)
#define  IDMA_IRQ_READ_SLAVE_ERR	BIT(19)
#define  IDMA_IRQ_DEADLOCK		BIT(17)
#define  IDMA_IRQ_FRAME_DONE		BIT(16)
/* what must never happen; recovery (22) alone is only counted, as on Android */
#define  IDMA_IRQ_ERRORS		(IDMA_IRQ_AXI_ADDR_ERR | IDMA_IRQ_LB_CONFLICT | \
					 IDMA_IRQ_MO_CONFLICT | IDMA_IRQ_FBC_ERR | \
					 IDMA_IRQ_CONFIG_ERR | IDMA_IRQ_READ_SLAVE_ERR | \
					 IDMA_IRQ_DEADLOCK)
#define  IDMA_IRQ_ENABLE		BIT(0)
#define RDMA_IN_REQ_DEST		0x0308
#define  IDMA_REQ_DEST_SEL_MASK		GENMASK(1, 0)	/* 0 = memory, 3 = test pattern */
#define GLB_TEST_PATTERN0_3		0x0F20	/* only in the block of L0/L2/L4 */
#define GLB_TEST_PATTERN0_2		0x0F24
#define GLB_TEST_PATTERN0_1		0x0F28
#define GLB_TEST_PATTERN0_0		0x0F2C
#define  IDMA_IMG_FORMAT_NV21		24
#define  IDMA_IMG_FORMAT_NV12		25
#define  IDMA_IMG_FORMAT_YUV420_P010	29
#define  IDMA_ROT(v)			((v) << 4)

/* DPP: common */
#define DPP_COM_SHD_OFFSET		0x0100
#define DPP_SCL_SHD_OFFSET		0x0400
#define DPP_COM_CFG_ERROR_STATUS	0x001C
#define  DPP_IRQ_CFG_ERR		BIT(1)
#define  DPP_IRQ_FRAME_DONE		BIT(0)
#define DPP_COM_TZPC			0x0034
#define  DPP_BPC_MODE_10BPC		BIT(6)
#define  DPP_IMG_FORMAT_YUV420_8P	2
#define  DPP_IMG_FORMAT_YUV420_P010	3
#define DPP_COM_CSC_CON			0x0040
#define  DPP_CSC_TYPE(v)		((v) << 2)	/* 0 = 601, 1 = 709, 2 = 2020, 3 = P3 */
#define  DPP_CSC_RANGE_FULL		BIT(1)
#define  DPP_CSC_MODE_CUSTOMIZED	BIT(0)		/* never set: hardwired matrices */

/* DPP: scaler */
#define DPP_SCL_SCALED_IMG_SIZE		0x0200
#define DPP_SCL_MAIN_H_RATIO		0x0204
#define DPP_SCL_MAIN_V_RATIO		0x0208
/* @n phase 0-8, @s tap 0-7 (h) or 0-3 (v), @x 0 = luma, 1 = chroma */
#define DPP_H_COEF(n, s, x)		(0x2A0 + (n) * 0x4 + (s) * 0x24 + (x) * 0x1B0)
#define DPP_V_COEF(n, s, x)		(0x210 + (n) * 0x4 + (s) * 0x24 + (x) * 0x1B0)

/* HDR block of L1 (0x1C0E1000); never read 0x0 (version), Android does not either */
#define HDR_COM_CTRL			0x0004
#define  HDR_COM_CTRL_EN		BIT(0)
#define HDR_MOD_CTRL			0x0008
#define  HDR_MOD_OEN			BIT(0)
#define  HDR_MOD_EEN			BIT(1)
#define  HDR_MOD_GEN			BIT(2)
#define  HDR_MOD_TEN			BIT(5)
/* two points per register, the even one in the low half */
#define HDR_OETF_POSX(n)		(0x000C + (n) * 0x4)
#define HDR_OETF_POSY(n)		(0x0050 + (n) * 0x4)
#define HDR_EOTF_POSX(n)		(0x0094 + (n) * 0x4)
#define HDR_EOTF_POSY(n)		(0x0198 + (n) * 0x4)	/* one point each */

#endif

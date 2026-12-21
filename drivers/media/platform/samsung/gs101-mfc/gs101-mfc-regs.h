/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Registers of the MFC v14 video codec in the Google Tensor gs101
 *
 * Taken from Samsung's exynos MFC driver (mfc_regs.h),
 * Copyright (c) 2016-2020 Samsung Electronics Co., Ltd.
 */
#ifndef __GS101_MFC_REGS_H
#define __GS101_MFC_REGS_H

#include <linux/bits.h>

/* Processor control */
#define MFC_RISC_ON				0x0000
#define MFC_RISC2HOST_INT			0x003c
#define MFC_HOST2RISC_INT			0x0044
#define MFC_RISC_NONSECURE_BASE			0x0068
#define MFC_RESET				0x1070
#define MFC_RESET_ALL				0x1fff
#define MFC_HOST2RISC_CMD			0x1100
#define MFC_RISC2HOST_CMD			0x1104
#define MFC_RISC2HOST_CMD_MASK			GENMASK(16, 0)
#define MFC_BUS_STATUS				0x7018
#define MFC_RPEND				0x7028
#define MFC_WPEND				0x702c
#define MFC_OFF					0x7120
#define MFC_STATE				0x7124

/* Host to firmware commands */
#define MFC_H2R_SYS_INIT			1
#define MFC_H2R_OPEN_INSTANCE			2
#define MFC_H2R_SEQ_HEADER			3
#define MFC_H2R_INIT_BUFFERS			4
#define MFC_H2R_NAL_START			5
#define MFC_H2R_CLOSE_INSTANCE			6
#define MFC_H2R_SLEEP				7
#define MFC_H2R_WAKEUP				8
#define MFC_H2R_LAST_FRAME			9
#define MFC_H2R_DPB_FLUSH			10

/* Firmware to host replies */
#define MFC_R2H_SYS_INIT			1
#define MFC_R2H_OPEN_INSTANCE			2
#define MFC_R2H_SEQ_DONE			3
#define MFC_R2H_INIT_BUFFERS			4
#define MFC_R2H_CLOSE_INSTANCE			6
#define MFC_R2H_SLEEP				7
#define MFC_R2H_WAKEUP				8
#define MFC_R2H_COMPLETE_SEQ			9
#define MFC_R2H_DPB_FLUSH			10
#define MFC_R2H_FW_STATUS			12
#define MFC_R2H_FRAME_DONE			13
#define MFC_R2H_FIELD_DONE			14
#define MFC_R2H_SLICE_DONE			15
#define MFC_R2H_ENC_BUFFER_FULL			16
#define MFC_R2H_ERR				32

/* Shared registers, cleared before the firmware starts */
#define MFC_SHARED_BEGIN			0xf000
#define MFC_SHARED_COUNT			1024

#define MFC_FW_VERSION				0xf000
#define MFC_INSTANCE_ID				0xf008
#define MFC_CODEC_TYPE				0xf00c
#define MFC_CODEC_TYPE_CLEAR_CTX		BIT(16)
#define MFC_CONTEXT_MEM_ADDR			0xf014
#define MFC_CONTEXT_MEM_SIZE			0xf018
#define MFC_PIXEL_FORMAT			0xf020
#define MFC_PIXEL_FORMAT_NV12			0
#define MFC_PIXEL_FORMAT_P010			BIT(4)
#define MFC_METADATA_ENABLE			0xf024
#define MFC_HW_VERSION				0xf028
#define MFC_CODEC_CONTROL			0xf038
#define MFC_CODEC_CONTROL_OTF			GENMASK(3, 1)
#define MFC_CODEC_CONTROL_SECURE		BIT(4)
#define MFC_TIMEOUT_VALUE			0xf03c
#define MFC_RET_INSTANCE_ID			0xf070
#define MFC_RET_INSTANCE_ID_MASK		GENMASK(15, 0)
#define MFC_ERROR_CODE				0xf074
#define MFC_ERROR_DECODE			GENMASK(15, 0)
#define MFC_ERROR_DISPLAY			GENMASK(31, 16)
#define MFC_DBG_STAGE_COUNTER			0xf088
#define MFC_FW_STATUS_INFO			0xf0a4
#define MFC_FW_STATUS_READY			BIT(0)

/* Codec numbers of MFC_CODEC_TYPE */
#define MFC_CODEC_H264_DEC			0
#define MFC_CODEC_MPEG4_DEC			3
#define MFC_CODEC_H263_DEC			8
#define MFC_CODEC_MPEG2_DEC			13
#define MFC_CODEC_VP8_DEC			14
#define MFC_CODEC_HEVC_DEC			17
#define MFC_CODEC_VP9_DEC			18

/* Error codes */
#define MFC_ERR_NO_KEY_FRAME			34
#define MFC_ERR_UNDEFINED_EXCEPTION		145
#define MFC_ERR_FRAME_CONCEAL			150
#define MFC_ERR_BROKEN_LINK			161
#define MFC_ERR_SYNC_POINT_NOT_RECEIVED		190
#define MFC_ERR_NON_PAIRED_FIELD		191
#define MFC_ERR_WARNINGS_END			222

/* Decoder: sequence header */
#define MFC_D_CRC_CTRL				0xf0b0
#define MFC_D_DEC_OPTIONS			0xf0b4
#define MFC_D_DEC_OPT_DISPLAY_DELAY		BIT(3)
#define MFC_D_DEC_OPT_CONCEAL_COLOR		(4 << 8)
#define MFC_D_DEC_OPT_REALLOC_CONTROL		BIT(13)
#define MFC_D_DEC_OPT_SPECIAL_PARSING		BIT(15)
#define MFC_D_DISPLAY_DELAY			0xf0b8
#define MFC_D_SEI_ENABLE			0xf0c4
#define MFC_D_SEI_ENABLE_RECOVERY		BIT(2)
#define MFC_D_SEI_ENABLE_CONTENT_LIGHT		BIT(4)
#define MFC_D_SEI_ENABLE_MASTERING		BIT(5)
#define MFC_D_FORCE_PIXEL_VAL			0xf0c8
#define MFC_D_CONCEAL_COLOR			0x8020000	/* black */
#define MFC_D_MIN_NUM_DPB			0xf0f0
#define MFC_D_MIN_PLANE_DPB_SIZE(i)		(0xf0f4 + (i) * 4)
#define MFC_D_MIN_NUM_MV			0xf100
#define MFC_D_MIN_SCRATCH_SIZE			0xf108

/* Decoder: buffers */
#define MFC_D_NUM_DPB				0xf130
#define MFC_D_NUM_MV				0xf134
#define MFC_D_PLANE_STRIDE(i)			(0xf138 + (i) * 4)
#define MFC_D_PLANE_SIZE(i)			(0xf144 + (i) * 4)
#define MFC_D_MV_BUFFER_SIZE			0xf150
#define MFC_D_INIT_BUFFER_OPTIONS		0xf154
#define MFC_D_INIT_BUF_DYNAMIC_DPB		BIT(3)
#define MFC_D_INIT_BUF_COPY_NOT_CODED		BIT(4)
#define MFC_D_INIT_BUF_VP9_STRIDE_64		(2 << 7)
#define MFC_D_PLANE_DPB(i, index)		(0xf160 + (i) * 0x100 + (index) * 4)
#define MFC_D_MV_BUFFER(i)			(0xf460 + (i) * 4)
#define MFC_D_SCRATCH_ADDR			0xf560
#define MFC_D_SCRATCH_SIZE			0xf564
#define MFC_D_STATIC_ADDR			0xf570
#define MFC_D_STATIC_SIZE			0xf574

/* Decoder: frame start */
#define MFC_D_NAL_START_OPTIONS			0xf5ac
#define MFC_D_NAL_START_NEW_DPB			BIT(1)
#define MFC_D_NAL_START_NEW_SCRATCH		BIT(2)
#define MFC_D_NAL_START_BLACK_BAR		BIT(3)
#define MFC_D_NAL_START_TWO_CORES		BIT(4)
#define MFC_D_CPB_ADDR				0xf5b0
#define MFC_D_CPB_SIZE				0xf5b4
#define MFC_D_AVAILABLE_DPB_UPPER		0xf5b8
#define MFC_D_AVAILABLE_DPB_LOWER		0xf5bc
#define MFC_D_CPB_OFFSET			0xf5c0
#define MFC_D_SLICE_IF_ENABLE			0xf5c4
#define MFC_D_PICTURE_TAG			0xf5c8
#define MFC_D_STREAM_SIZE			0xf5d0
#define MFC_D_DYNAMIC_DPB_UPPER			0xf5d4
#define MFC_D_DYNAMIC_DPB_LOWER			0xf5d8

/* Decoder: results */
#define MFC_D_DISPLAY_WIDTH			0xf600
#define MFC_D_DISPLAY_HEIGHT			0xf604
#define MFC_D_DISPLAY_STATUS			0xf608
#define MFC_D_STATUS				GENMASK(2, 0)
#define MFC_D_STATUS_DECODING_ONLY		0
#define MFC_D_STATUS_DECODING_DISPLAY		1
#define MFC_D_STATUS_DISPLAY_ONLY		2
#define MFC_D_STATUS_EMPTY			3
#define MFC_D_STATUS_INTERLACED			BIT(3)
#define MFC_D_STATUS_RES_CHANGE			GENMASK(5, 4)
#define MFC_D_STATUS_NEED_DPB			BIT(9)
#define MFC_D_STATUS_NEED_SCRATCH		BIT(10)
#define MFC_D_DISPLAY_ADDR			0xf60c
#define MFC_D_DISPLAY_FRAME_TYPE		0xf618
#define MFC_D_FRAME_TYPE			GENMASK(2, 0)
#define MFC_D_FRAME_NOT_CODED			0
#define MFC_D_FRAME_I				1
#define MFC_D_FRAME_P				2
#define MFC_D_FRAME_B				3
#define MFC_D_FRAME_TOP_FIRST			BIT(7)
#define MFC_D_DISPLAY_CROP1			0xf61c	/* left | right << 16 */
#define MFC_D_DISPLAY_CROP2			0xf620	/* top | bottom << 16 */
#define MFC_D_DECODED_STATUS			0xf644
#define MFC_D_DECODED_ADDR			0xf648
#define MFC_D_PICTURE_PROFILE			0xf660
#define MFC_D_PROFILE				GENMASK(4, 0)
#define MFC_D_LEVEL				GENMASK(15, 8)
#define MFC_D_DEPTH_LUMA_MINUS8			GENMASK(18, 16)
#define MFC_D_DEPTH_CHROMA_MINUS8		GENMASK(21, 19)
#define MFC_D_DECODED_NAL_SIZE			0xf664
#define MFC_D_CHROMA_FORMAT			0xf684
#define MFC_D_CHROMA				GENMASK(1, 0)
#define MFC_D_CHROMA_400			0
#define MFC_D_CHROMA_420			1
#define MFC_D_VP9_FULL_RANGE			BIT(3)
#define MFC_D_VP9_COLOR_SPACE			GENMASK(7, 4)
#define MFC_D_H264_INFO				0xf690
#define MFC_D_H264_MBAFF			BIT(9)
#define MFC_D_VIDEO_SIGNAL_TYPE			0xf70c
#define MFC_D_SIGNAL_MATRIX			GENMASK(7, 0)
#define MFC_D_SIGNAL_TRANSFER			GENMASK(15, 8)
#define MFC_D_SIGNAL_PRIMARIES			GENMASK(23, 16)
#define MFC_D_SIGNAL_COLOUR_DESC		BIT(24)
#define MFC_D_SIGNAL_FULL_RANGE			BIT(25)
#define MFC_D_SIGNAL_PRESENT			BIT(29)
#define MFC_D_USED_DPB_UPPER			0xf720
#define MFC_D_USED_DPB_LOWER			0xf724

#endif

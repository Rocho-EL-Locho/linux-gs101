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
#define MFC_H2R_NAL_ABORT			11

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
#define MFC_R2H_NAL_ABORT			11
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
#define MFC_PIXEL_FORMAT_NV21			1
#define MFC_PIXEL_FORMAT_YV12			2
#define MFC_PIXEL_FORMAT_YU12			3
#define MFC_PIXEL_FORMAT_RGBX			12
#define MFC_PIXEL_FORMAT_BGRX			13
#define MFC_PIXEL_FORMAT_P010			BIT(4)
#define MFC_PIXEL_FORMAT_CSC_BY_VUI		(3 << 6)
#define MFC_PIXEL_FORMAT_CSC_FULL_RANGE		BIT(8)
#define MFC_PIXEL_FORMAT_SBWC			BIT(9)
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
#define MFC_CODEC_H264_ENC			20
#define MFC_CODEC_VP8_ENC			25
#define MFC_CODEC_HEVC_ENC			26
#define MFC_CODEC_VP9_ENC			27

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

/* Encoder: parameters of the stream */
#define MFC_E_CROPPED_WIDTH			0xf778
#define MFC_E_CROPPED_HEIGHT			0xf77c
#define MFC_E_CROP_OFFSET			0xf780	/* left | top << 16 */
#define MFC_E_ENC_OPTIONS			0xf784
#define MFC_E_ENC_OPT_FRAME_SKIP		GENMASK(1, 0)
#define MFC_E_ENC_OPT_HEADER_WITH_FRAME		BIT(2)
#define MFC_E_ENC_OPT_INTRA_REFRESH		BIT(4)
#define MFC_E_ENC_OPT_NO_HEADER			BIT(6)
#define MFC_E_ENC_OPT_SBWC			GENMASK(8, 7)
#define MFC_E_ENC_OPT_SBWC_DPB			2
#define MFC_E_ENC_OPT_STORE_NON_REF		BIT(9)
#define MFC_E_ENC_OPT_NO_PARALLEL		BIT(18)
#define MFC_E_ENC_OPT_MV_SEARCH			GENMASK(23, 22)
#define MFC_E_ENC_OPT_SBWC_LOSSY		GENMASK(25, 24)
#define MFC_E_ENC_OPT_VOTF			BIT(26)
#define MFC_E_PICTURE_PROFILE			0xf788
#define MFC_E_PROFILE				GENMASK(5, 0)
#define MFC_E_PROFILE_HEVC_MAIN_10		3
#define MFC_E_LEVEL				GENMASK(15, 8)
#define MFC_E_TIER_HIGH				BIT(16)
#define MFC_E_DEPTH_LUMA_MINUS8			GENMASK(19, 17)
#define MFC_E_DEPTH_CHROMA_MINUS8		GENMASK(22, 20)
#define MFC_E_VBV_BUFFER_SIZE			0xf78c
#define MFC_E_FIXED_PICTURE_QP			0xf794	/* I | P << 8 | B << 16 | dynamic << 24 */
#define MFC_E_RC_CONFIG				0xf798
#define MFC_E_RC_FRAME_QP			GENMASK(7, 0)
#define MFC_E_RC_MB				BIT(8)
#define MFC_E_RC_FRAME				BIT(9)
#define MFC_E_RC_DROP				BIT(10)
#define MFC_E_RC_DYNAMIC_QP			BIT(11)
#define MFC_E_RC_TS_DELTA			BIT(20)
#define MFC_E_RC_QP_BOUND			0xf79c	/* I: min | max << 8 */
#define MFC_E_RC_QP_BOUND_PB			0xf7a0	/* P: min | max << 8, B: << 16 */
#define MFC_E_RC_MODE				0xf7a4
#define MFC_E_RC_MODE_CBR_FIX			0
#define MFC_E_RC_MODE_VBR			2
#define MFC_E_RC_MODE_CBR_I_LIMIT		3
#define MFC_E_RC_MODE_MODE			GENMASK(1, 0)
#define MFC_E_RC_MODE_PVC			GENMASK(5, 4)
#define MFC_E_RC_MODE_MIN_QUALITY		BIT(7)
#define MFC_E_RC_MODE_INTRA_RATIO		GENMASK(15, 8)
#define MFC_E_PADDING_CTRL			0xf7ac
#define MFC_E_HIGH_QUALITY_MODE			0xf7c0
#define MFC_E_VIDEO_SIGNAL_TYPE			0xf7c4
#define MFC_E_SIGNAL_MATRIX			GENMASK(7, 0)
#define MFC_E_SIGNAL_TRANSFER			GENMASK(15, 8)
#define MFC_E_SIGNAL_PRIMARIES			GENMASK(23, 16)
#define MFC_E_SIGNAL_COLOUR_DESC		BIT(24)
#define MFC_E_SIGNAL_FULL_RANGE			BIT(25)
#define MFC_E_SIGNAL_VP9_SPACE			GENMASK(30, 26)
#define MFC_E_SIGNAL_PRESENT			BIT(31)

/* Encoder: buffers */
#define MFC_E_NUM_DPB				0xf890
#define MFC_E_MIN_SCRATCH_SIZE			0xf894
#define MFC_E_MIN_LUMA_DPB_SIZE			0xf898
#define MFC_E_MIN_CHROMA_DPB_SIZE		0xf89c
#define MFC_E_LUMA_DPB(i)			(0xf8c0 + (i) * 4)
#define MFC_E_CHROMA_DPB(i)			(0xf904 + (i) * 4)
#define MFC_E_ME_BUFFER(i)			(0xf948 + (i) * 4)
#define MFC_E_MAX_DPB				17
#define MFC_E_SCRATCH_ADDR			0xf98c
#define MFC_E_SCRATCH_SIZE			0xf990
#define MFC_E_TMV_BUFFER(i)			(0xf994 + (i) * 4)

/* Encoder: frame start */
#define MFC_E_SOURCE_ADDR(i)			(0xf9e0 + (i) * 4)
#define MFC_E_SOURCE_STRIDE(i)			(0xf9ec + (i) * 4)
#define MFC_E_STREAM_BUFFER_ADDR		0xf9f8
#define MFC_E_STREAM_BUFFER_SIZE		0xf9fc
#define MFC_E_ROI_BUFFER_ADDR			0xfa00
#define MFC_E_PARAM_CHANGE			0xfa04
#define MFC_E_CHANGE_GOP			0	/* bit numbers */
#define MFC_E_CHANGE_FRAME_RATE			1
#define MFC_E_CHANGE_BIT_RATE			2
#define MFC_E_IR_SIZE				0xfa08
#define MFC_E_GOP_CONFIG			0xfa0c
#define MFC_E_GOP_I_INTERVAL			GENMASK(15, 0)
#define MFC_E_GOP_NUM_B				GENMASK(17, 16)
#define MFC_E_GOP_I_CONTROL			BIT(19)
#define MFC_E_MSLICE_MODE			0xfa10
#define MFC_E_MSLICE_SIZE_MB			0xfa14
#define MFC_E_MSLICE_SIZE_BITS			0xfa18
#define MFC_E_FRAME_INSERTION			0xfa1c
#define MFC_E_INSERT_KEY_FRAME			1
#define MFC_E_RC_FRAME_RATE			0xfa20	/* delta | resolution << 16 */
#define MFC_E_RC_BIT_RATE			0xfa24
#define MFC_E_RC_ROI_CTRL			0xfa2c
#define MFC_E_PICTURE_TAG			0xfa30
#define MFC_E_BIT_COUNT_ENABLE			0xfa34
#define MFC_E_MIN_BIT_COUNT			0xfa3c
#define MFC_E_METADATA_ADDR			0xfa40
#define MFC_E_METADATA_SIZE			0xfa44
#define MFC_E_STREAM_BUFFER_OFFSET		0xfa58
#define MFC_E_GOP_CONFIG2			0xfa5c	/* I interval, bits 16 and up */
#define MFC_E_TIME_STAMP_DELTA			0xfa68

/* Encoder: results */
#define MFC_E_ENCODED_SOURCE_ADDR		0xfa70
#define MFC_E_STREAM_SIZE			0xfa80
#define MFC_E_SLICE_TYPE			0xfa84
#define MFC_E_SLICE				GENMASK(3, 0)
#define MFC_E_SLICE_NOT_CODED			0
#define MFC_E_SLICE_I				1
#define MFC_E_SLICE_P				2
#define MFC_E_SLICE_B				3
#define MFC_E_NAL_DONE_INFO			0xfaec
#define MFC_E_NAL_DONE_IDR			BIT(20)

/* Encoder: H.264 */
#define MFC_E_ASPECT_RATIO			0xfb4c
#define MFC_E_EXTENDED_SAR			0xfb50
#define MFC_E_H264_OPTIONS			0xfb54
#define MFC_E_H264_CABAC			BIT(0)
#define MFC_E_H264_LOOP_FILTER			GENMASK(2, 1)
#define MFC_E_H264_INTERLACE			BIT(3)
#define MFC_E_H264_OPEN_GOP			BIT(4)
#define MFC_E_H264_SAR				BIT(5)
#define MFC_E_H264_ASO				BIT(6)
#define MFC_E_H264_TWO_REFS			BIT(7)
#define MFC_E_H264_HIER_QP			BIT(8)
#define MFC_E_H264_WEIGHTED			GENMASK(10, 9)
#define MFC_E_H264_8X8_INTER			BIT(12)
#define MFC_E_H264_8X8_INTRA			BIT(13)
#define MFC_E_H264_CONSTRAINED_INTRA		BIT(14)
#define MFC_E_H264_REPEAT_HEADER		BIT(29)
#define MFC_E_H264_VUI_RESTRICTION		BIT(30)
#define MFC_E_H264_OPTIONS_2			0xfb58
#define MFC_E_H264_POC_TYPE			GENMASK(1, 0)
#define MFC_E_H264_LTR				BIT(2)
#define MFC_E_H264_NUM_LTR			GENMASK(8, 7)
#define MFC_E_H264_SUB_GOP			BIT(9)
#define MFC_E_H264_LF_ALPHA_OFFSET		0xfb5c
#define MFC_E_H264_LF_BETA_OFFSET		0xfb60
#define MFC_E_H264_REFRESH_PERIOD		0xfb64
#define MFC_E_H264_FMO_NUM_GROUPS_MINUS1	0xfb6c
#define MFC_E_H264_CHROMA_QP_OFFSET		0xfba8
#define MFC_E_CHROMA_QP_CB			GENMASK(4, 0)
#define MFC_E_CHROMA_QP_CR			GENMASK(9, 5)
#define MFC_E_NUM_T_LAYER			0xfbac
#define MFC_E_HIER_QP_LAYER(i)			(0xfbb0 + (i) * 4)
#define MFC_E_HIER_BIT_RATE_LAYER(i)		(0xfd18 + (i) * 4)

/* Encoder: VP9 and VP8 */
#define MFC_E_VP9_OPTION			0xfd90
#define MFC_E_VP9_GOLDEN_FRAME			0xfd98
#define MFC_E_VP8_OPTION			0xfdb0
#define MFC_E_VP8_FILTER			0xfdb4	/* sharpness | level << 8 */
#define MFC_E_VP8_GOLDEN_FRAME			0xfdb8
#define MFC_E_VPX_TWO_REFS			BIT(0)
#define MFC_E_VPX_HIER_QP			BIT(11)
#define MFC_E_VPX_NO_IVF			BIT(12)
#define MFC_E_VP8_PARTITIONS			GENMASK(6, 3)
#define MFC_E_VP8_NO_INTRA_4X4			BIT(10)
#define MFC_E_VP9_NO_INTRA_SPLIT		BIT(1)
#define MFC_E_VP9_MAX_PARTITION_DEPTH		BIT(3)
#define MFC_E_GOLDEN_SELECT			BIT(0)
#define MFC_E_GOLDEN_PERIOD			GENMASK(16, 1)

/* Encoder: HEVC */
#define MFC_E_HEVC_OPTIONS_2			0xfdc4
#define MFC_E_HEVC_HDR_STATIC_INFO		BIT(0)
#define MFC_E_HEVC_SUB_GOP			BIT(7)
#define MFC_E_HEVC_OPTIONS			0xfdd4
#define MFC_E_HEVC_MAX_PARTITION_DEPTH		GENMASK(1, 0)
#define MFC_E_HEVC_TWO_REFS			BIT(2)
#define MFC_E_HEVC_REFRESH_TYPE			GENMASK(4, 3)
#define MFC_E_HEVC_CONST_INTRA			BIT(5)
#define MFC_E_HEVC_LOSSLESS_CU			BIT(6)
#define MFC_E_HEVC_WAVEFRONT			BIT(7)
#define MFC_E_HEVC_NO_LOOP_FILTER		BIT(8)
#define MFC_E_HEVC_LF_ACROSS_SLICES		BIT(9)
#define MFC_E_HEVC_LTR				BIT(10)
#define MFC_E_HEVC_HIER_QP			BIT(11)
#define MFC_E_HEVC_GENERAL_PB			BIT(13)
#define MFC_E_HEVC_TEMPORAL_ID			BIT(14)
#define MFC_E_HEVC_STRONG_SMOOTHING		BIT(15)
#define MFC_E_HEVC_NO_INTRA_SPLIT		BIT(16)
#define MFC_E_HEVC_NO_TMV			BIT(17)
#define MFC_E_HEVC_MERGE_MV			GENMASK(20, 18)
#define MFC_E_HEVC_NO_START_CODE		BIT(23)
#define MFC_E_HEVC_REPEAT_HEADER		BIT(26)
#define MFC_E_HEVC_WEIGHTED			BIT(28)
#define MFC_E_HEVC_TRANSFORM_32			BIT(30)
#define MFC_E_HEVC_REFRESH_PERIOD		0xfdd8
#define MFC_E_HEVC_CHROMA_QP_OFFSET		0xfddc
#define MFC_E_HEVC_LF_BETA_OFFSET_DIV2		0xfde0
#define MFC_E_HEVC_LF_TC_OFFSET_DIV2		0xfde4

#endif

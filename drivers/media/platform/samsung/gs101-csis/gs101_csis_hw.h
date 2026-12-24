/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Pure register logic of the gs101 CSIS (camera K.2): values for CSIS registers
 * and the DC-PHY sequence as data. No MMIO, runs in KUnit.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_CSIS_HW_H__
#define __GS101_CSIS_HW_H__

#include <linux/media-bus-format.h>
#include <linux/types.h>
#include <linux/v4l2-mediabus.h>
#include <linux/videodev2.h>

#include "gs101_csis_regs.h"

enum gs101_csis_wr_region {
	GS101_CSIS_RG_PHY = 0,		/* PHY-Fenster des Links (S0 0x1300, S1 0x1B00, …) */
	GS101_CSIS_RG_BIAS = 1,		/* Bias, CSIS-PHY-Block + 0x1000 */
	GS101_CSIS_RG_SYSREG = 2,	/* SYSREG_CSIS */
	GS101_CSIS_RG_PAUSE = 0xff,	/* usleep_range(200, 201) */
};

/* One step: mask == 0 writes the whole register, else RMW with mask. */
struct gs101_csis_wr {
	u8 region;
	u16 off;
	u32 mask;
	u32 val;
};

#define GS101_CSIS_DCPHY_MAX_WR	96

u32 gs101_csis_settle(u32 mbps, u32 settle_override);

/*
 * CSIS bus clock (CMU_TOP CLKCMU_CSIS_BUS): levels of the DVFS domain CAM from
 * the bootloader's ECT (tools/ect/ect_dvfs.py), mux input and divider - 1.
 */
enum gs101_csis_bus_parent {
	GS101_CSIS_BUS_SHARED3 = 1,		/* fout_shared3_pll 663,552 MHz */
	GS101_CSIS_BUS_SHARED0_DIV4 = 3,	/* 532,992 MHz */
	GS101_CSIS_BUS_SHARED1_DIV4 = 4,	/* 464,896 MHz */
	GS101_CSIS_BUS_SHARED2_DIV2 = 5,	/* 399,36 MHz */
};

struct gs101_csis_bus_level {
	u32 khz;		/* Nennwert der Stufe */
	u8 parent;		/* enum gs101_csis_bus_parent */
	u8 div;			/* Teiler - 1 */
};

/* Idle level of the DVFS domain CAM (Android devfreq CAM: minimum) */
#define GS101_CSIS_BUS_IDLE_KHZ	67000

const struct gs101_csis_bus_level *gs101_csis_bus_level(u64 need_hz);
u64 gs101_csis_bus_need(u64 pixel_rate, u64 link_freq, unsigned int lanes, bool cphy, u32 bpp);
u32 gs101_csis_cmn_ctrl(u32 old, unsigned int lanes, bool cphy, bool enable);
u32 gs101_csis_isp_config(u32 old, u32 vc, u32 dataformat);
u32 gs101_csis_isp_resol(u32 width, u32 height);
u32 gs101_csis_ebuf_size(u32 width, u32 height);
u32 gs101_csis_dma_stride(u32 width);
u32 gs101_csis_video_stride(u32 width, u32 wanted);
u32 gs101_csis_dma_ctrl(bool enable);
u32 gs101_csis_phy_cmn_ctrl(unsigned int lanes, bool on);
u32 gs101_csis_cmu_user_mux(u32 old);
u32 gs101_csis_cmu_user_mux_osc(u32 old);
u32 gs101_csis_cmu_busp_div(u32 old);
int gs101_csis_fmt_info(u32 mbus_code, u32 *pixfmt);
u32 gs101_csis_fmt_code(u32 pixfmt);
u32 gs101_csis_fmt_enum(unsigned int index);
void gs101_csis_fmt_adjust(u32 *code, u32 *width, u32 *height);

/*
 * Buffer ring of the video node: the WDMA takes over the loaded address at
 * frame end, so we advance at frame start (far away from it).
 */
struct gs101_csis_ring {
	void *active;		/* schreibt die DMA in diesem Bild */
	void *next;		/* loaded, from the next frame on */
	bool first;		/* first FS after arming */
};

struct gs101_csis_ring_step {
	void *done;		/* complete, hand to vb2 */
	bool take;		/* free buffer taken: load address */
	bool dropped;		/* frame overwritten (no free buffer) */
};

struct gs101_csis_ring_step gs101_csis_ring_fs(struct gs101_csis_ring *r, void *free);

/*
 * The WDMA has no line limit (SysMMU in bypass): buffers carry a guard
 * zone after the frame, the DMA dimensions must match the video format.
 */
#define GS101_CSIS_GUARD_LINES	64
u32 gs101_csis_buf_size(const struct v4l2_pix_format *pix);
u32 gs101_csis_pd_stride(u32 pd_width);
u32 gs101_csis_pd_offset(const struct v4l2_pix_format *pix);
u32 gs101_csis_pd_sizeimage(const struct v4l2_pix_format *pix, u32 pd_width, u32 pd_height);
int gs101_csis_video_fmt_check(const struct v4l2_mbus_framefmt *mf,
			       const struct v4l2_pix_format *pix);
bool gs101_csis_mbus_same(const struct v4l2_mbus_framefmt *a,
			  const struct v4l2_mbus_framefmt *b);

#define GS101_CSIS_MIN_SIZE	64
#define GS101_CSIS_MAX_SIZE	8192
int gs101_csis_dcphy_seq(struct gs101_csis_wr *out, int max, unsigned int lanes,
			 u32 mbps, u32 settle);
u32 gs101_csis_cphy_settle(u32 msps, u32 settle_override);
int gs101_csis_cphy_seq(struct gs101_csis_wr *out, int max, unsigned int trios,
			u32 msps, u32 settle);
int gs101_csis_route(struct gs101_csis_wr *out, int max, unsigned int link,
		     unsigned int ebuf_ch, unsigned int wdma);

#endif /* __GS101_CSIS_HW_H__ */

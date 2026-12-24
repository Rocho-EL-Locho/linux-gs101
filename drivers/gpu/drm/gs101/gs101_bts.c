// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clock and bandwidth demand of the display (gs101_bts.h). The formulas are
 * those of Android's exynos_drm_bts.c (GPL-2.0), line numbers at the
 * functions; the constants are from gs101-drm-dpu.dtsi:235-309. Units like
 * there: kHz, KB/s, 1/1000 ns.
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/array_size.h>
#include <linux/errno.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "gs101_bts.h"
#include "gs101_hw.h"

#define BTS_PPC			2U	/* pixels per clock; two DSC encoders give the same */
#define BTS_PPC_ROTATOR		4U
#define BTS_PPC_SCALER		2U
#define BTS_DELAY_SCALER	3U	/* lines */
#define BTS_BUS_WIDTH		16U	/* bytes */
#define BTS_BUS_UTIL		65U	/* percent */
#define BTS_ROT_UTIL		60U
#define BTS_VBLANK_US		120U
#define BTS_ROT_READ_BYTE	32U
#define BTS_CHANNELS		4U	/* exynos-bts.c NUM_CHANNEL, NUM_INTERCONNECT_CH */
#define BTS_MIF_UTIL		65U
#define BTS_RT_UTIL		40U
#define BTS_AXI_PORTS		3U	/* L0/L1, L2/L3, L4/L5 */

/* devfreq_disp, gs101.dtsi:946-966 */
static const u32 bts_disp_khz[] = {
	664000, 533000, 465000, 400000, 310000, 267000, 134000,
};

/* bus1 demand -> INT level, exynos-bts.c bus1_int_tbl */
static const struct {
	u32 bus1, intr;
} bts_int_map[] = {
	{ 620000, 533000 }, { 533000, 465000 }, { 400000, 332000 }, { 310000, 267000 },
	{ 267000, 200000 }, { 200000, 155000 }, { 134000, 100000 },
};

/*
 * Memory levels with the INT level that gs101-mif.c sets along with them
 * (mif_int_map there). INT has no request of its own: a high memory clock
 * with a low INT resets the phone, so INT only follows the memory clock.
 */
static const struct {
	u32 mif, intr;
} bts_mif_map[] = {
	{  421000, 200000 }, {  546000, 200000 }, {  676000, 200000 }, {  845000, 200000 },
	{ 1014000, 200000 }, { 1352000, 200000 }, { 1539000, 267000 }, { 1716000, 332000 },
	{ 2028000, 332000 }, { 2288000, 465000 }, { 2535000, 465000 }, { 2730000, 465000 },
	{ 3172000, 465000 },
};

static u64 bts_frac(u64 x, u32 num, u32 den)
{
	return div_u64(x * num, den);
}

/* 1.1 plus 68 bubble cycles per line, in 1/1000 */
static u32 bts_margin(void)
{
	return 1100 + 68000 / GS101_MODE_W;
}

/* dpu_bts_get_resol_clock() (179-196) */
static u32 bts_resol_khz(unsigned int hz)
{
	return div_u64(div_u64((u64)GS101_MODE_W * GS101_MODE_H * hz * bts_margin(), 1000), 1000);
}

/* dpu_bts_find_nearest_high_freq() (216-234) */
static int bts_disp_idx(u32 khz)
{
	int i;

	for (i = ARRAY_SIZE(bts_disp_khz) - 1; i > 0; i--)
		if (khz <= bts_disp_khz[i])
			break;
	return i;
}

/*
 * dpu_bts_calc_rotate_aclk() (241-340): the first lines behind the rotator
 * must be there within the vertical blanking of 120 us. @src_w: width behind
 * the rotator.
 */
static u32 bts_rot_khz(u32 base, u32 src_w, u32 dst_w, bool down)
{
	int idx = bts_disp_idx(base);
	u32 clk = bts_disp_khz[idx], max_ns = BTS_VBLANK_US * 1000;
	u32 module, basic, lat_ns, allow_ns, need;
	bool retry = false;

	module = src_w * (BTS_ROT_READ_BYTE / BTS_PPC_ROTATOR);
	if (down)
		module += src_w > dst_w ?
			bts_frac(src_w * BTS_DELAY_SCALER, src_w, dst_w * BTS_PPC_SCALER) :
			DIV_ROUND_CLOSEST(src_w * BTS_DELAY_SCALER, BTS_PPC_SCALER);
	/* DSC: two slices on two encoders, 2.5 lines */
	module += dst_w * 25 / (10 * BTS_PPC);
	basic = (GS101_MODE_W * 11 / 10 + (GS101_MODE_W + 2) / 3) / BTS_PPC;

	for (;;) {
		lat_ns = bts_frac(1000000 / (clk / 1000), basic + module + clk * 2 / 1000, 1000);
		allow_ns = max_ns > lat_ns ? max_ns - lat_ns : max_ns * BTS_BUS_UTIL / 100;
		/* as on Android always for the worst case P010 (3 bytes) */
		need = div_u64(bts_frac(1000000000ULL, src_w * BTS_ROT_READ_BYTE * 3, allow_ns),
			       1000) * 100 / (BTS_BUS_WIDTH * BTS_ROT_UTIL);
		if (need <= clk)
			return clk;
		if (!idx)
			return need;
		idx--;
		if (need <= bts_disp_khz[idx] || retry)
			return need;
		clk = bts_disp_khz[idx];
		retry = true;
	}
}

/* dpu_bts_calc_aclk_disp() (342-414) */
static u32 bts_aclk_khz(const struct gs101_bts_layer *l, unsigned int hz, u32 bus_khz)
{
	u32 src_w = l->rot ? l->src_h : l->src_w;
	u32 src_h = l->rot ? l->src_w : l->src_h;
	u32 diff_w = src_w > l->dst_w ? src_w - l->dst_w : 0;
	u32 line = GS101_MODE_W + diff_w, khz;
	u64 aclk;

	if (src_h > l->dst_h) {
		u32 ratio_v = DIV_ROUND_UP(src_h, l->dst_h);
		u32 ratio_a = ratio_v * 1000 - (u32)bts_frac(src_h, 1000, l->dst_h);
		u32 line_a = max((ratio_v - 2) * src_w + max(src_w, l->dst_w), line);
		u32 line_b = max((ratio_v - 1) * src_w + max(src_w, l->dst_w), line);

		aclk = (u64)line_a * ratio_a + (u64)line_b * (1000 - ratio_a);
	} else {
		u32 ratio_v = src_h == l->dst_h ? 1000 : bts_frac(src_h, 1000, l->dst_h);

		aclk = (u64)line * ratio_v + (u64)GS101_MODE_W * (1000 - ratio_v);
	}
	aclk = bts_frac(aclk, GS101_MODE_H * hz, 1000);
	khz = div_u64(div_u64(aclk * bts_margin(), 1000), 1000) / BTS_PPC;
	khz = max(khz, bts_resol_khz(hz) / BTS_PPC);
	if (!l->rot)
		return khz;
	return bts_rot_khz(max(khz, bus_khz), src_w, l->dst_w,
			   src_w > l->dst_w || src_h > l->dst_h);
}

/* is_win_half_covered() (540-562): the first line of @a lies in @b */
static bool bts_overlap(const struct gs101_bts_layer *a, const struct gs101_bts_layer *b)
{
	return a == b || (a->dst_y >= b->dst_y && a->dst_y < b->dst_y + b->dst_h);
}

/* dpu_bts_calc_dpp_bw() (673-717) */
static u32 bts_rt_bw(const struct gs101_bts_layer *l, u32 avg)
{
	u32 rt = bts_frac(avg, GS101_MODE_H * 11, l->dst_h * 10);

	if (l->rot)
		rt = max_t(u32, rt,
			   div_u64(bts_frac(l->src_h * BTS_ROT_READ_BYTE * l->bpp / 8, 1000000,
					    BTS_VBLANK_US * BTS_ROT_UTIL / 100), 1000));
	return rt;
}

/*
 * dpu_bts_calc_bw() (743-844), dpu_bts_find_max_disp_freq() (621-671) and
 * bts_calc_bw() (exynos-bts.c:154-274) for @n layers at the frame rate @hz of
 * the display. Without a layer only the pixel rate counts.
 */
void gs101_bts_calc(const struct gs101_bts_layer *l, unsigned int n, unsigned int hz,
		    struct gs101_bts_need *need)
{
	u32 total = 0, overlap = 0, ch_bw = 0, bus, peak, bus1, i, j;
	int k;

	memset(need, 0, sizeof(*need));
	for (i = 0; i < n; i++) {
		u32 sum = 0, port[BTS_AXI_PORTS] = { 0 };

		for (j = 0; j < n; j++) {
			u32 avg = div_u64((u64)l[j].src_w * l[j].src_h * l[j].bpp / 8 * hz, 1000);

			if (i == j)
				total += avg;
			if (!bts_overlap(&l[i], &l[j]))
				continue;
			sum += bts_rt_bw(&l[j], avg);
			port[l[j].ch / 2 % BTS_AXI_PORTS] += bts_rt_bw(&l[j], avg);
		}
		overlap = max(overlap, sum);
		ch_bw = max(ch_bw, port[l[i].ch / 2 % BTS_AXI_PORTS]);
	}

	bus = div_u64((u64)ch_bw * 100, BTS_BUS_WIDTH * BTS_BUS_UTIL);
	need->disp_khz = max(bus, bts_resol_khz(hz) / BTS_PPC);
	for (i = 0; i < n; i++)
		need->disp_khz = max(need->disp_khz, bts_aclk_khz(&l[i], hz, bus));
	k = bts_disp_idx(need->disp_khz);
	need->disp_level = need->disp_khz <= bts_disp_khz[k] ? bts_disp_khz[k] : 0;

	need->mif_khz = max((u64)(total / BTS_BUS_WIDTH) * 100 / BTS_MIF_UTIL,
			    (u64)(overlap / BTS_BUS_WIDTH) * 100 / BTS_RT_UTIL);
	peak = max3(ch_bw, overlap / BTS_CHANNELS, total / BTS_CHANNELS);
	bus1 = (u64)(peak / BTS_BUS_WIDTH) * 100 / BTS_BUS_UTIL;
	for (k = ARRAY_SIZE(bts_int_map) - 1; k > 0; k--)
		if (bus1 <= bts_int_map[k].bus1)
			break;
	need->int_khz = bts_int_map[k].intr;

	for (i = 0; i < ARRAY_SIZE(bts_mif_map) - 1; i++)
		if (need->mif_khz <= bts_mif_map[i].mif && need->int_khz <= bts_mif_map[i].intr)
			break;
	need->mif_level = i ? bts_mif_map[i].mif : 0;
}

bool gs101_bts_is_disp_level(u32 khz)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(bts_disp_khz); i++)
		if (khz == bts_disp_khz[i])
			return true;
	return false;
}

/*
 * What to request for a new state. @base_khz: DISP without a request. The
 * surface alone (@video false) never asks for more than that and is never
 * rejected. A state that asks for no more than the current one (@old) passes
 * even if requests have been switched off meanwhile - the driver must be able
 * to leave the hibernation with the picture it entered with.
 */
int gs101_bts_decide(unsigned int mode, u32 base_khz, const struct gs101_bts_need *need,
		     bool video, const struct gs101_qos_req *old,
		     struct gs101_qos_req *req, const char **why)
{
	*req = (struct gs101_qos_req){ };
	*why = NULL;
	if (video && !need->disp_level) {
		*why = "more than the highest DISP clock";
		return -EINVAL;
	}
	if (video) {
		if (need->disp_level > base_khz)
			req->disp_khz = need->disp_level;
		req->mif_khz = need->mif_level;
		if (mode < GS101_BTS_REQUEST &&
		    (req->disp_khz > old->disp_khz || req->mif_khz > old->mif_khz)) {
			*why = "clock too low without bts=2";
			return -EINVAL;
		}
	}
	if (mode >= GS101_BTS_LOWER && need->disp_level && need->disp_level < base_khz)
		req->disp_khz = need->disp_level;
	return 0;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Register sequences as data (phase 5b, generalized in 5c): step
 * format, build helpers and the executor gs101_seq_run(). The sequences
 * themselves are in gs101_dsim_seq.c (DSIM, D-PHY) and gs101_decon_seq.c
 * (DECON, DSC, windows, DPP). They are pure and run in KUnit against a
 * register model.
 *
 * Local for the Pixel 6, not for upstream.
 */
#ifndef __GS101_SEQ_H__
#define __GS101_SEQ_H__

#include <linux/errno.h>
#include <linux/ratelimit.h>
#include <linux/types.h>

struct device;
struct regmap;

enum gs101_seq_region {
	GS101_RG_DSIM,		/* DSIM0 "dsi", 0x1C2C0000 */
	GS101_RG_DPHY,		/* D-PHY "dphy", 0x1C2E0100 */
	GS101_RG_BIAS,		/* D-PHY "dphy-bias", 0x1C2E0000 */
	GS101_RG_SYSREG,	/* SYSREG_DISP (Regmap), nur RMW, optional */
	GS101_RG_DECON,		/* DECON0 "main", 0x1C300000 */
	GS101_RG_WIN,		/* DECON "win", 0x1C310000 */
	GS101_RG_SUB,		/* DECON "sub" (DSC, DSIMIF), 0x1C320000 */
	GS101_RG_WINCON,	/* DECON0 "wincon", 0x1C330000 */
	GS101_RG_DMA,		/* DPU_DMA L0 "dma", 0x1C0B0000 */
	GS101_RG_DPP,		/* DPP L0 "dpp", 0x1C0D0000 */
	GS101_RG_CMUDISP,	/* CMU_DISP "cmu-disp" (DECON node), 0x1C200000 - phase 5d.2 */
	GS101_RG_SYSREGDISP,	/* SYSREG_DISP "sysreg-disp" (DECON node), 0x1C220000 */
	GS101_RG_COUNT,
};

enum gs101_seq_kind {
	GS101_OP_WRITE,		/* reg = val */
	GS101_OP_RMW,		/* reg = (reg & ~mask) | (val & mask) */
	GS101_OP_POLL,		/* warten, bis (reg & mask) == val; ≤ GS101_SEQ_POLL_US */
	GS101_OP_POLL_FRAME,	/* dito, ≤ GS101_SEQ_FRAME_US (DECON-Stopp) */
	GS101_OP_DELAY,		/* val µs warten (Hibernation: ULPS-Austritt); Bereich egal */
};

struct gs101_seq_op {
	u8 region;		/* enum gs101_seq_region */
	u8 kind;		/* enum gs101_seq_kind */
	u16 off;
	u32 mask;
	u32 val;
};

#define GS101_SEQ_POLL_US	2000	/* like the CAL: at most 2 ms per wait step */
#define GS101_SEQ_FRAME_US	25000	/* CAL decon_reg_stop: ein Bild bei 60 Hz + 50 % */
#define GS101_SEQ_MAX_OPS	160

/*
 * Target of a sequence: mapped regions (NULL = missing) and SYSREG.
 * Own message ratelimit per block: if the DECON start fails on every
 * commit, it would otherwise swallow the DSIM messages (review 5c).
 */
struct gs101_seq_ctx {
	struct device *dev;
	void __iomem *base[GS101_RG_COUNT];
	struct regmap *sysreg;		/* optional; ohne entfallen SYSREG-Schritte */
	struct ratelimit_state rs;
};

static inline void gs101_seq_ctx_init(struct gs101_seq_ctx *ctx, struct device *dev)
{
	ctx->dev = dev;
	ratelimit_state_init(&ctx->rs, DEFAULT_RATELIMIT_INTERVAL, DEFAULT_RATELIMIT_BURST);
}

/* ein beim Probe gebauter Ablauf; n = Anzahl Schritte */
struct gs101_seq_buf {
	struct gs101_seq_op ops[GS101_SEQ_MAX_OPS];
	int n;
};

int gs101_seq_run(struct gs101_seq_ctx *ctx, const struct gs101_seq_op *ops,
		  int n, const char *what, bool best_effort);

/* Take over the result of a build call: number of steps or error */
static inline int gs101_seq_fill(struct gs101_seq_buf *b, int n)
{
	if (n < 0)
		return n;
	b->n = n;
	return 0;
}

/*
 * Build helpers for gs101_*_seq.c. An overflow keeps counting without
 * writing; seq_end() then reports it as -E2BIG.
 */
struct gs101_seq {
	struct gs101_seq_op *ops;
	size_t n;
	size_t max;
};

static inline void seq_op(struct gs101_seq *s, u8 rg, u8 kind, u16 off,
			  u32 mask, u32 val)
{
	if (s->n < s->max)
		s->ops[s->n] = (struct gs101_seq_op){
			.region = rg, .kind = kind, .off = off, .mask = mask, .val = val,
		};
	s->n++;
}

static inline void seq_w(struct gs101_seq *s, u8 rg, u16 off, u32 val)
{
	seq_op(s, rg, GS101_OP_WRITE, off, ~0U, val);
}

static inline void seq_rmw(struct gs101_seq *s, u8 rg, u16 off, u32 mask, u32 val)
{
	seq_op(s, rg, GS101_OP_RMW, off, mask, val);
}

static inline void seq_poll(struct gs101_seq *s, u8 rg, u16 off, u32 mask, u32 val)
{
	seq_op(s, rg, GS101_OP_POLL, off, mask, val);
}

static inline void seq_poll_frame(struct gs101_seq *s, u8 rg, u16 off, u32 mask,
				  u32 val)
{
	seq_op(s, rg, GS101_OP_POLL_FRAME, off, mask, val);
}

static inline void seq_delay(struct gs101_seq *s, u32 us)
{
	seq_op(s, GS101_RG_DSIM, GS101_OP_DELAY, 0, 0, us);
}

static inline int seq_end(const struct gs101_seq *s)
{
	return s->n > s->max ? -E2BIG : (int)s->n;
}

#endif

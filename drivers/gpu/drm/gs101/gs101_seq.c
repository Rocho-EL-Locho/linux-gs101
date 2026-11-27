// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ausführer für Registerabläufe (gs101_seq.h). Herausgelöst aus
 * gs101_dsim.c (Phase 5b) und für DECON und DPP (Phase 5c) verallgemeinert.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/regmap.h>

#include "gs101_seq.h"

/*
 * Führt einen Ablauf aus und liefert den ersten Fehler. Ohne @best_effort
 * bricht er dort ab (Init). Mit @best_effort läuft er weiter (Stopp, wie
 * CAL dsim_reg_stop): Hängt der Link, scheitert schon das Warten auf
 * STOPSTATE – PLL und Lanes müssen trotzdem aus (Review 5b). Ein Schritt
 * auf einen fehlenden Bereich oder mit unbekannter Art ist ein
 * Programmierfehler und bricht immer ab. Meldungen sind je Kontext
 * ratelimitiert: Der DECON-Start läuft bei jedem Commit.
 */
int gs101_seq_run(struct gs101_seq_ctx *ctx, const struct gs101_seq_op *ops,
		  int n, const char *what, bool best_effort)
{
	const struct gs101_seq_op *op;
	void __iomem *base;
	unsigned long us;
	int i, err, ret = 0;
	u32 v;

	for (i = 0; i < n; i++) {
		op = &ops[i];
		err = 0;
		base = op->region < GS101_RG_COUNT ? ctx->base[op->region] : NULL;
		if (op->kind == GS101_OP_DELAY) {
			fsleep(op->val);
		} else if (op->region == GS101_RG_SYSREG) {
			if (op->kind != GS101_OP_RMW)
				err = -EINVAL;
			else if (ctx->sysreg)
				err = regmap_update_bits(ctx->sysreg, op->off,
							 op->mask, op->val);
		} else if (!base) {
			err = -EINVAL;
		} else {
			switch (op->kind) {
			case GS101_OP_WRITE:
				writel(op->val, base + op->off);
				break;
			case GS101_OP_RMW:
				writel((readl(base + op->off) & ~op->mask) |
				       (op->val & op->mask), base + op->off);
				break;
			case GS101_OP_POLL:
			case GS101_OP_POLL_FRAME:
				us = op->kind == GS101_OP_POLL ? GS101_SEQ_POLL_US :
								 GS101_SEQ_FRAME_US;
				err = readl_poll_timeout(base + op->off, v,
							 (v & op->mask) == op->val,
							 10, us);
				break;
			default:
				err = -EINVAL;
				break;
			}
		}
		if (!err)
			continue;
		/*
		 * Bei einem Warteschritt den zuletzt gelesenen Wert mitmelden: Er
		 * zeigt, welche Bits fehlen (z. B. welche D-PHY-Lane nicht in ULPS
		 * ging, Hibernation-Plan Schritt 2).
		 */
		if (__ratelimit(&ctx->rs)) {
			if (err == -ETIMEDOUT && (op->kind == GS101_OP_POLL ||
						  op->kind == GS101_OP_POLL_FRAME))
				dev_err(ctx->dev,
					"%s: Schritt %d (Bereich %u +0x%04x Maske 0x%08x Wert 0x%08x) fehlgeschlagen: %d, zuletzt gelesen 0x%08x\n",
					what, i, op->region, op->off, op->mask, op->val, err, v);
			else
				dev_err(ctx->dev,
					"%s: Schritt %d (Bereich %u +0x%04x Maske 0x%08x Wert 0x%08x) fehlgeschlagen: %d\n",
					what, i, op->region, op->off, op->mask, op->val, err);
		}
		if (!ret)
			ret = err;
		if (!best_effort || err == -EINVAL)
			break;
	}
	return ret;
}

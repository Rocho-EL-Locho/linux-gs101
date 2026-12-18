/* SPDX-License-Identifier: GPL-2.0 */
/* Shim for the gs101 AoC port: Android debug snapshot not available. */
#ifndef __SHIM_DEBUG_SNAPSHOT_H
#define __SHIM_DEBUG_SNAPSHOT_H
#include <linux/printk.h>
static inline void dbg_snapshot_emergency_reboot(const char *str)
{
	pr_err("aoc: dbg_snapshot_emergency_reboot (Shim): %s\n", str ?: "");
}
#endif

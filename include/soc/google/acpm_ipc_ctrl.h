/* SPDX-License-Identifier: GPL-2.0 */
/* Shim: ACPM-IPC (nur AoC-Reset-Callback) – auf diesem Port nicht verdrahtet. */
#ifndef __SHIM_ACPM_IPC_CTRL_H
#define __SHIM_ACPM_IPC_CTRL_H
#include <linux/of.h>
typedef void (*ipc_callback)(unsigned int *cmd, unsigned int size);
static inline int acpm_ipc_request_channel(struct device_node *np, ipc_callback cb,
					   unsigned int *id, unsigned int *size)
{ return -ENODEV; }
static inline int acpm_ipc_release_channel(struct device_node *np, unsigned int id)
{ return 0; }
#endif

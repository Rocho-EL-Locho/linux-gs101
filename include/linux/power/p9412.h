/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Interface between the Qi receiver P9412 and the charger MAX77759 of the
 * Pixel 6 (local).
 *
 * The receiver registers the power supply P9412_PSY_NAME. The charger reads
 * ONLINE and CURRENT_MAX from it and decides which input is used. With ONLINE
 * it tells the receiver whether it may stay on (1) or has to end the power
 * transfer because USB is in use (0); user space cannot write it.
 */
#ifndef _LINUX_POWER_P9412_H
#define _LINUX_POWER_P9412_H

#define P9412_PSY_NAME		"wireless"

#endif

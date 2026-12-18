/* SPDX-License-Identifier: GPL-2.0 */
/* Shim: fixed gs101/oriole values (determined from the GSA in the spike). */
#ifndef __SHIM_GS_CHIPID_H
#define __SHIM_GS_CHIPID_H
static inline u32 gs_chipid_get_revision(void)   { return 0x11; }
static inline u32 gs_chipid_get_type(void)       { return 0x01; }
static inline u32 gs_chipid_get_product_id(void) { return 0x09845000; }
#endif

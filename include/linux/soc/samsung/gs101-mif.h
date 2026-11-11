/* SPDX-License-Identifier: GPL-2.0 */
/* gs101: Speichertakt (MIF) nach Bedarf – lokal für das Pixel 6 */
#ifndef __LINUX_SOC_SAMSUNG_GS101_MIF_H
#define __LINUX_SOC_SAMSUNG_GS101_MIF_H

enum gs101_mif_quelle {
	GS101_MIF_CPU,
	GS101_MIF_GPU,
	GS101_MIF_QUELLEN,
};

#if IS_ENABLED(CONFIG_EXYNOS_PMU)
/* Mindest-Speichertakt einer Quelle in kHz (0 = keine Anforderung); darf schlafen nicht */
void gs101_mif_anfordern(enum gs101_mif_quelle quelle, unsigned long khz);
#else
static inline void gs101_mif_anfordern(enum gs101_mif_quelle quelle, unsigned long khz) { }
#endif

#endif

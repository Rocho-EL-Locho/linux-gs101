/* SPDX-License-Identifier: GPL-2.0 */
/* gs101: memory clock (MIF) on demand - local for the Pixel 6 */
#ifndef __LINUX_SOC_SAMSUNG_GS101_MIF_H
#define __LINUX_SOC_SAMSUNG_GS101_MIF_H

enum gs101_mif_quelle {
	GS101_MIF_CPU,
	GS101_MIF_GPU,
	GS101_MIF_MFC,
	GS101_MIF_DPU,
	GS101_MIF_QUELLEN,
};

#if IS_ENABLED(CONFIG_EXYNOS_PMU)
/* minimum memory clock of a source in kHz (0 = no request); must not sleep */
void gs101_mif_anfordern(enum gs101_mif_quelle quelle, unsigned long khz);
/* wait until the requests made so far have been carried out; may sleep */
void gs101_mif_flush(void);
#else
static inline void gs101_mif_anfordern(enum gs101_mif_quelle quelle, unsigned long khz) { }
static inline void gs101_mif_flush(void) { }
#endif

#endif

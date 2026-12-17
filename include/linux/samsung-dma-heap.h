/* SPDX-License-Identifier: GPL-2.0 */
/* Shim für den gs101-AoC-Port: nur der Typ, den die (gestubten) dma-heap-
 * Rückrufe referenzieren. Echte Samsung-dma-heaps sind hier nicht verdrahtet. */
#ifndef __SHIM_SAMSUNG_DMA_HEAP_H
#define __SHIM_SAMSUNG_DMA_HEAP_H
struct samsung_dma_buffer {
	void *priv;
};
#endif

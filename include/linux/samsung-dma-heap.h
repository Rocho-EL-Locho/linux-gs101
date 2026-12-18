/* SPDX-License-Identifier: GPL-2.0 */
/* Shim for the gs101 AoC port: only the type referenced by the (stubbed)
 * dma-heap callbacks. Real Samsung dma-heaps are not wired up here. */
#ifndef __SHIM_SAMSUNG_DMA_HEAP_H
#define __SHIM_SAMSUNG_DMA_HEAP_H
struct samsung_dma_buffer {
	void *priv;
};
#endif

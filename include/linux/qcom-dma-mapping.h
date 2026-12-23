/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2023, Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef _LINUX_QCOM_DMA_MAPPING_H
#define _LINUX_QCOM_DMA_MAPPING_H

#include <linux/dma-mapping.h>

/*
 * Qualcomm DMA mapping attributes.
 *
 * These attributes are private to Qualcomm drivers and are passed through
 * dma_buf_attachment::dma_map_attrs and the DMA mapping API.  They must not
 * collide with the generic DMA_ATTR_* attributes in <linux/dma-mapping.h>,
 * whose highest used bit is 14.  Bits 20..24 are free on both 32-bit and
 * 64-bit architectures.
 */

/*
 * DMA_ATTR_NO_DELAYED_UNMAP: Used by MSM specific lazy mapping to indicate
 * that the mapping can be freed on unmap, rather than when the buffer is
 * freed.
 */
#define DMA_ATTR_NO_DELAYED_UNMAP	(1UL << 20)
/*
 * When passed to a DMA map call the DMA_ATTR_FORCE_COHERENT DMA attribute can
 * be used to force a buffer to be mapped as I/O coherent.
 */
#define DMA_ATTR_FORCE_COHERENT		(1UL << 21)
/*
 * When passed to a DMA map call the DMA_ATTR_FORCE_NON_COHERENT DMA attribute
 * can be used to force a buffer to not be mapped as I/O coherent.
 */
#define DMA_ATTR_FORCE_NON_COHERENT	(1UL << 22)
/*
 * DMA_ATTR_DELAYED_UNMAP: Used by ION and DMA heaps, it ensures that mappings
 * are not removed on unmap but instead are removed when the buffer is freed.
 */
#define DMA_ATTR_DELAYED_UNMAP		(1UL << 23)
/*
 * DMA_ATTR_QTI_SMMU_PROXY_MAP: Map this buffer in the TVM SMMU if supported
 * on the target.
 */
#define DMA_ATTR_QTI_SMMU_PROXY_MAP	(1UL << 24)

#ifndef DMA_ATTR_SYS_CACHE
/* Attributes are not supported, so render them ineffective. */
#define DMA_ATTR_SYS_CACHE		(0UL)
#define DMA_ATTR_SYS_CACHE_NWA		(0UL)
#endif

#endif /* _LINUX_QCOM_DMA_MAPPING_H */

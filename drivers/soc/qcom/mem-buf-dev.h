/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef MEM_BUF_PRIVATE_H
#define MEM_BUF_PRIVATE_H

#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/mem-buf.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include <linux/types.h>

#define MEM_BUF_CAP_SUPPLIER	BIT(0)
#define MEM_BUF_CAP_CONSUMER	BIT(1)
#define MEM_BUF_CAP_DUAL (MEM_BUF_CAP_SUPPLIER | MEM_BUF_CAP_CONSUMER)
extern unsigned char mem_buf_capability;
extern struct device *mem_buf_dev;

/* Hypervisor Interface */
int mem_buf_assign_mem(u32 op, struct sg_table *sgt,
		       struct mem_buf_lend_kernel_arg *arg);
int mem_buf_unassign_mem(struct sg_table *sgt, int *src_vmids,
			 unsigned int nr_acl_entries, u32 hdl);
int mem_buf_hyp_assign_table(struct sg_table *sgt, u32 *src_vmid, int source_nelems,
			     int *dest_vmids, int *dest_perms, int dest_nelems);

/*
 * The Gunyah memory-sharing backend is not available on this target
 * (CONFIG_QCOM_MEM_BUF_DEV_GH is never set).  These no-op stubs keep
 * the mem-buf core buildable; mem_buf_assign_mem() treats a zero
 * return as "nothing to do on the Gunyah side", so the SCM (hyp_assign)
 * path remains authoritative.  Memparcel handles are never valid
 * without Gunyah, so mem_buf_unassign_mem_gunyah() is never invoked.
 */
static inline int mem_buf_assign_mem_gunyah(u32 op, struct sg_table *sgt,
					    struct mem_buf_lend_kernel_arg *arg)
{
	return 0;
}

static inline int mem_buf_unassign_mem_gunyah(u32 memparcel_hdl)
{
	return 0;
}

static inline int mem_buf_unmap_mem_s2(u32 memparcel_hdl)
{
	return -EOPNOTSUPP;
}

#endif

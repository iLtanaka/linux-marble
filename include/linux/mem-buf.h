/* SPDX-License-Identifier: GPL-2.0-only */
/*
 *  Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 *  Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef _MEM_BUF_H
#define _MEM_BUF_H

#include <linux/err.h>
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/dma-buf.h>
#include <uapi/linux/mem-buf.h>

/* For in-kernel use only, not allowed for userspace ioctl */
#define MEM_BUF_BUDDY_MEM_TYPE (MEM_BUF_ION_MEM_TYPE + 2)

/* Sentinels stored in mem_buf_lend_kernel_arg::memparcel_hdl. */
#define MEM_BUF_MEMPARCEL_INVALID U32_MAX
#define MEM_BUF_MEMPARCEL_NONE U32_MAX

struct mem_buf_vmperm;

#if IS_ENABLED(CONFIG_QCOM_MEM_BUF)

/* Used to obtain the underlying vmperm struct of a DMA-BUF. */
struct mem_buf_vmperm *to_mem_buf_vmperm(struct dma_buf *dmabuf);

/* Returns true if the local VM has exclusive access and is the owner. */
bool mem_buf_dma_buf_exclusive_owner(struct dma_buf *dmabuf);

/*
 * Returns the Virtual Machine vmids & permissions of the dmabuf. Can't be
 * modified.
 */
int mem_buf_dma_buf_get_vmperm(struct dma_buf *dmabuf, const int **vmids,
		const int **perms, int *nr_acl_entries);

/*
 * Returns a copy of the Virtual Machine vmids & permissions of the dmabuf.
 * The caller must kfree() when finished.
 */
int mem_buf_dma_buf_copy_vmperm(struct dma_buf *dmabuf, int **vmids,
		int **perms, int *nr_acl_entries);

/*
 * Returns 0 if @dmabuf has a valid memparcel handle and stores it in
 * @memparcel_hdl.  Memparcel handles are a Gunyah concept and are reported
 * as invalid while the QCOM mem-buf implementation runs on the SCM backend.
 */
int mem_buf_dma_buf_get_memparcel_hdl(struct dma_buf *dmabuf,
				      u32 *memparcel_hdl);

typedef int (*mem_buf_dma_buf_destructor)(void *dtor_data);
int mem_buf_dma_buf_set_destructor(struct dma_buf *dmabuf,
				   mem_buf_dma_buf_destructor dtor,
				   void *dtor_data);

struct mem_buf_lend_kernel_arg {
	unsigned int nr_acl_entries;
	int *vmids;
	int *perms;
	u32 memparcel_hdl;
	u32 flags;
	u64 label;
};

int mem_buf_lend(struct dma_buf *dmabuf,
		struct mem_buf_lend_kernel_arg *arg);

/*
 * mem_buf_share
 * Grant the local VM, as well as one or more remote VMs access
 * to the dmabuf. The permissions of the local VM default to RWX
 * unless otherwise specified.
 */
int mem_buf_share(struct dma_buf *dmabuf,
		struct mem_buf_lend_kernel_arg *arg);

struct mem_buf_retrieve_kernel_arg {
	int sender_vmid;
	unsigned int nr_acl_entries;
	int *vmids;
	int *perms;
	u32 memparcel_hdl;
	int fd_flags;
};

int mem_buf_reclaim(struct dma_buf *dmabuf);

struct mem_buf_allocation_data {
	size_t size;
	unsigned int nr_acl_entries;
	int *vmids;
	int *perms;
	u32 trans_type;
	void *sgl_desc;
	enum mem_buf_mem_type src_mem_type;
	void *src_data;
	enum mem_buf_mem_type dst_mem_type;
	void *dst_data;
};

void *mem_buf_alloc(struct mem_buf_allocation_data *alloc_data);
void mem_buf_free(void *membuf);
int mem_buf_current_vmid(void);

#else /* CONFIG_QCOM_MEM_BUF */

static inline int mem_buf_lend(struct dma_buf *dmabuf,
			       struct mem_buf_lend_kernel_arg *arg)
{
	return -EOPNOTSUPP;
}

static inline int mem_buf_share(struct dma_buf *dmabuf,
				struct mem_buf_lend_kernel_arg *arg)
{
	return -EOPNOTSUPP;
}

static inline int mem_buf_reclaim(struct dma_buf *dmabuf)
{
	return -EOPNOTSUPP;
}

static inline void *mem_buf_alloc(struct mem_buf_allocation_data *alloc_data)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static inline void mem_buf_free(void *membuf)
{
}

static inline int mem_buf_current_vmid(void)
{
	return -EOPNOTSUPP;
}

static inline struct mem_buf_vmperm *to_mem_buf_vmperm(struct dma_buf *dmabuf)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static inline bool mem_buf_dma_buf_exclusive_owner(struct dma_buf *dmabuf)
{
	return false;
}

static inline int mem_buf_dma_buf_get_vmperm(struct dma_buf *dmabuf,
		const int **vmids, const int **perms, int *nr_acl_entries)
{
	return -EOPNOTSUPP;
}

static inline int mem_buf_dma_buf_copy_vmperm(struct dma_buf *dmabuf,
		int **vmids, int **perms, int *nr_acl_entries)
{
	return -EOPNOTSUPP;
}

static inline int mem_buf_dma_buf_get_memparcel_hdl(struct dma_buf *dmabuf,
						    u32 *memparcel_hdl)
{
	return -EOPNOTSUPP;
}

static inline int mem_buf_dma_buf_set_destructor(struct dma_buf *dmabuf,
		mem_buf_dma_buf_destructor dtor, void *dtor_data)
{
	return -EOPNOTSUPP;
}

#endif /* CONFIG_QCOM_MEM_BUF */

#endif /* _MEM_BUF_H */

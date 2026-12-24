/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 *
 * Compat shim between the mem-buf driver and the Gunyah resource manager.
 *
 * When CONFIG_GUNYAH is enabled this header pulls in the real Gunyah
 * definitions.  Otherwise it provides minimal no-op stubs so that the
 * mem-buf sources keep their downstream structure and still compile and
 * link on targets (such as mainline marble) that have no Gunyah stack.
 * The stubs must never be hit at runtime: without Gunyah the local VM is
 * always HLOS and all memory sharing goes through the SCM hyp_assign
 * backend.
 */

#ifndef _MEM_BUF_GH_H
#define _MEM_BUF_GH_H

#if IS_ENABLED(CONFIG_GUNYAH)

#include <linux/gunyah/gh_common.h>
#include <linux/gunyah/gh_rm_drv.h>

#else /* !CONFIG_GUNYAH */

#include <linux/err.h>
#include <linux/range.h>
#include <linux/types.h>

typedef u32 gh_memparcel_handle_t;

enum gh_rm_trans_type {
	GH_RM_TRANS_TYPE_SHARE,
	GH_RM_TRANS_TYPE_LEND,
	GH_RM_TRANS_TYPE_RECLAIM,
	GH_RM_TRANS_TYPE_RELEASE,
};

#define GH_RM_IPA_RESERVE_NORMAL	0

struct gh_acl_desc;
struct gh_sgl_desc;

/*
 * Without Gunyah the hyp_assign path is always authoritative: the
 * Gunyah resource manager never needs to intervene.
 */
static inline bool gh_rm_needs_hyp_assign(u32 *source_vm_list,
					  int source_nelems,
					  int *dest_vmids,
					  int dest_nelems)
{
	return false;
}

static inline int gh_rm_ipa_reserve(u64 size, u64 block_size,
				    struct range ipa_range, u32 flags,
				    u32 flags2, u64 *ipa_base)
{
	return -EOPNOTSUPP;
}

#endif /* CONFIG_GUNYAH */

#endif /* _MEM_BUF_GH_H */

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2011 Google, Inc
 * Copyright (c) 2011-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2023-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 *
 * Adapted for the mainline Qualcomm SCM interface.  The target kernel's
 * qcom_scm_assign_mem() accepts exactly one memory region per call and
 * internally allocates the firmware payload from the qcom_tzmem pool,
 * so the downstream batching/DMA plumbing, the private
 * qcom_scm_current_perm_info / qcom_scm_mem_map_info structures and the
 * Gunyah resource-manager hooks are replaced by a loop over physically
 * contiguous, page-aligned regions with rollback of already-assigned
 * regions on failure.
 */

#include <linux/highmem.h>
#include <linux/kernel.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <soc/qcom/secure_buffer.h>

#define HYP_MAX_VMPERM		16

static bool vmid_cp_camera_preview_ro;

#define SECURE_PAGE_MAGIC 0xEEEEEEEE

static void set_each_page_of_sg(struct sg_table *table, u64 flag)
{
	struct scatterlist *sg;
	int npages;
	int i = 0;

	for_each_sg(table->sgl, sg, table->nents, i) {
		npages = sg->length / PAGE_SIZE;
		if (sg->length % PAGE_SIZE)
			npages++;
		while (npages--)
			set_page_private(sg_page(sg) + npages, flag);
	}
}

int page_accessible(unsigned long pfn)
{
	struct page *page = pfn_to_page(pfn);

	if (page->private == SECURE_PAGE_MAGIC)
		return 0;
	else
		return 1;
}

/*
 * Builds the source-VMID bitmap required by the target
 * qcom_scm_assign_mem().  Each set bit denotes a current owner VMID.
 * The bitmap must be rebuilt before every call because the SCM call
 * overwrites *srcvm with the destination VMID bitmap on success.
 */
static u64 hyp_build_src_bitmap(u32 *source_vm_list, int source_nelems)
{
	u64 srcvm = 0;
	int i;

	for (i = 0; i < source_nelems; i++)
		srcvm |= BIT(source_vm_list[i]);

	return srcvm;
}

struct hyp_region {
	phys_addr_t addr;
	size_t size;
};

/*
 * Splits the scatterlist into page-aligned physical regions, coalescing
 * physically contiguous segments so that large buffers require only a
 * handful of SCM calls (each call is a separate SMC into TrustZone).
 * Uses sg->length / sg_phys(), never the DMA fields, because
 * qcom_scm_assign_mem() operates on physical addresses.
 */
static int hyp_split_regions(struct sg_table *table, struct hyp_region **out,
			     unsigned int *out_nr)
{
	struct scatterlist *sg;
	struct hyp_region *regions;
	unsigned int nr = 0;
	int i;
	phys_addr_t addr, end;
	size_t len;

	regions = kcalloc(table->nents, sizeof(*regions), GFP_KERNEL);
	if (!regions)
		return -ENOMEM;

	for_each_sg(table->sgl, sg, table->nents, i) {
		addr = sg_phys(sg) & PAGE_MASK;
		end = PAGE_ALIGN(sg_phys(sg) + sg->length);
		len = end - addr;

		if (WARN_ON(!len))
			continue;

		if (nr && regions[nr - 1].addr + regions[nr - 1].size == addr) {
			regions[nr - 1].size += len;
			continue;
		}

		regions[nr].addr = addr;
		regions[nr].size = len;
		nr++;
	}

	*out = regions;
	*out_nr = nr;
	return 0;
}

/*
 * Assigns regions with indices [@start, @start + @nr) from @srcvm to
 * @dest.  Returns 0 on success, or the (positive) index of the first
 * region whose assignment failed; regions below that index have been
 * assigned and must be rolled back by the caller.
 */
static int hyp_assign_region_range(struct hyp_region *regions,
				   unsigned int start, unsigned int nr,
				   u64 srcvm,
				   const struct qcom_scm_vmperm *dest,
				   unsigned int dest_cnt)
{
	unsigned int i;

	for (i = start; i < start + nr; i++) {
		u64 src = srcvm;
		int ret;

		/* src is a per-call copy: qcom_scm_assign_mem() overwrites it. */
		ret = qcom_scm_assign_mem(regions[i].addr, regions[i].size,
					  &src, dest, dest_cnt);
		if (ret) {
			pr_err("%s: assign of region %u failed: %d\n",
			       __func__, i, ret);
			return i;
		}
	}

	return 0;
}

/*
 * Rolls back regions [@start, @fail) which were already assigned to the
 * destination VMIDs.  The current owner is the destination bitmap; the
 * rollback target is the original source VMIDs restored with full
 * (RWX) permissions, since the permissions the source held before the
 * assignment are not tracked by this driver.
 *
 * Rollback state is per-call (kept on the stack of hyp_assign_table()),
 * so concurrent callers on different scatterlists are isolated.
 */
static int hyp_rollback_regions(struct hyp_region *regions,
			       unsigned int fail,
			       u64 dest_bitmap,
			       struct qcom_scm_vmperm *orig,
			       unsigned int orig_cnt)
{
	unsigned int i;
	int ret;

	for (i = 0; i < fail; i++) {
		u64 src = dest_bitmap;

		ret = qcom_scm_assign_mem(regions[i].addr, regions[i].size,
					  &src, orig, orig_cnt);
		if (ret) {
			pr_err("%s: rollback of region %u failed: %d\n",
			       __func__, i, ret);
			return ret;
		}
	}

	return 0;
}

/*
 *  When -EADDRNOTAVAIL is returned the memory may no longer be in
 *  a usable state and should no longer be accessed by the HLOS.
 */
int hyp_assign_table(struct sg_table *table,
		     u32 *source_vm_list, int source_nelems,
		     int *dest_vmids, int *dest_perms,
		     int dest_nelems)
{
	struct qcom_scm_vmperm dest[HYP_MAX_VMPERM];
	struct qcom_scm_vmperm orig[HYP_MAX_VMPERM];
	struct hyp_region *regions;
	unsigned int nr_regions, fail;
	u64 srcvm, dest_bitmap = 0;
	int ret, i;

	if (!table || !table->sgl || !source_vm_list || !source_nelems ||
	    !dest_vmids || !dest_perms || !dest_nelems || !table->nents)
		return -EINVAL;

	if (dest_nelems > HYP_MAX_VMPERM ||
	    source_nelems > HYP_MAX_VMPERM ||
	    source_nelems > BITS_PER_TYPE(u64))
		return -EINVAL;

	srcvm = hyp_build_src_bitmap(source_vm_list, source_nelems);

	/* Rollback target: the original source VMIDs with full permissions. */
	for (i = 0; i < source_nelems; i++) {
		orig[i].vmid = source_vm_list[i];
		orig[i].perm = PERM_READ | PERM_WRITE | PERM_EXEC;
	}

	for (i = 0; i < dest_nelems; i++) {
		dest[i].vmid = dest_vmids[i];
		dest[i].perm = dest_perms[i];

		dest_bitmap |= BIT(dest[i].vmid);
	}

	ret = hyp_split_regions(table, &regions, &nr_regions);
	if (ret)
		return ret;

	ret = hyp_assign_region_range(regions, 0, nr_regions, srcvm,
				      dest, dest_nelems);
	if (ret > 0) {
		/*
		 * Region @ret failed; regions [0, @ret) are assigned to the
		 * destination VMIDs.  Revert them to the original source
		 * VMIDs with full permissions.
		 */
		fail = ret;
		hyp_rollback_regions(regions, fail, dest_bitmap,
				     orig, source_nelems);
		ret = -EADDRNOTAVAIL;
		goto out;
	}

	for (i = dest_nelems - 1; i >= 0; i--)
		if (dest_vmids[i] == VMID_HLOS)
			break;

	if (i < 0)
		set_each_page_of_sg(table, SECURE_PAGE_MAGIC);
	else
		set_each_page_of_sg(table, 0);

out:
	kfree(regions);
	return ret;
}
EXPORT_SYMBOL_GPL(hyp_assign_table);

const char *msm_secure_vmid_to_string(int secure_vmid)
{
	switch (secure_vmid) {
	case VMID_TZ:
		return "VMID_TZ";
	case VMID_HLOS:
		return "VMID_HLOS";
	case VMID_CP_TOUCH:
		return "VMID_CP_TOUCH";
	case VMID_CP_BITSTREAM:
		return "VMID_CP_BITSTREAM";
	case VMID_CP_PIXEL:
		return "VMID_CP_PIXEL";
	case VMID_CP_NON_PIXEL:
		return "VMID_CP_NON_PIXEL";
	case VMID_CP_CAMERA:
		return "VMID_CP_CAMERA";
	case VMID_HLOS_FREE:
		return "VMID_HLOS_FREE";
	case VMID_MSS_MSA:
		return "VMID_MSS_MSA";
	case VMID_MSS_NONMSA:
		return "VMID_MSS_NONMSA";
	case VMID_CP_SEC_DISPLAY:
		return "VMID_CP_SEC_DISPLAY";
	case VMID_CP_APP:
		return "VMID_CP_APP";
	case VMID_LPASS:
		return "VMID_LPASS";
	case VMID_WLAN:
		return "VMID_WLAN";
	case VMID_WLAN_CE:
		return "VMID_WLAN_CE";
	case VMID_CP_CAMERA_PREVIEW:
		return "VMID_CP_CAMERA_PREVIEW";
	case VMID_CP_SPSS_SP:
		return "VMID_CP_SPSS_SP";
	case VMID_CP_SPSS_SP_SHARED:
		return "VMID_CP_SPSS_SP_SHARED";
	case VMID_CP_SPSS_HLOS_SHARED:
		return "VMID_CP_SPSS_HLOS_SHARED";
	case VMID_ADSP_HEAP:
		return "VMID_ADSP_HEAP";
	case VMID_INVAL:
		return "VMID_INVAL";
	case VMID_NAV:
		return "VMID_NAV";
	default:
		return "Unknown VMID";
	}
}
EXPORT_SYMBOL_GPL(msm_secure_vmid_to_string);

u32 msm_secure_get_vmid_perms(u32 vmid)
{
	if (vmid == VMID_CP_SEC_DISPLAY || (vmid == VMID_CP_CAMERA_PREVIEW &&
					    vmid_cp_camera_preview_ro))
		return PERM_READ;
	else if (vmid == VMID_CP_CDSP)
		return PERM_READ | PERM_WRITE | PERM_EXEC;
	else
		return PERM_READ | PERM_WRITE;
}
EXPORT_SYMBOL_GPL(msm_secure_get_vmid_perms);

static int qcom_secure_buffer_probe(struct platform_device *pdev)
{
	vmid_cp_camera_preview_ro = of_property_read_bool(pdev->dev.of_node,
					"qcom,vmid-cp-camera-preview-ro");
	return 0;
}

static const struct of_device_id qcom_secure_buffer_of_match[] = {
	{.compatible = "qcom,secure-buffer"},
	{}
};
MODULE_DEVICE_TABLE(of, qcom_secure_buffer_of_match);

static struct platform_driver qcom_secure_buffer_driver = {
	.probe = qcom_secure_buffer_probe,
	.driver = {
		.name = "qcom_secure_buffer",
		.of_match_table = qcom_secure_buffer_of_match,
	},
};

static struct platform_device *qcom_secure_buffer_fallback_pdev;

static int __init qcom_secure_buffer_init(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&qcom_secure_buffer_driver);
	if (ret)
		return ret;

	/*
	 * The mainline marble DTS has no qcom,secure-buffer node; register
	 * a fallback platform device so the driver still probes and parses
	 * (optional) properties without DT changes.
	 */
	np = of_find_compatible_node(NULL, NULL, "qcom,secure-buffer");
	if (np) {
		of_node_put(np);
		return 0;
	}

	qcom_secure_buffer_fallback_pdev =
		platform_device_register_simple("qcom_secure_buffer",
			PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(qcom_secure_buffer_fallback_pdev)) {
		ret = PTR_ERR(qcom_secure_buffer_fallback_pdev);
		platform_driver_unregister(&qcom_secure_buffer_driver);
		pr_err("qcom_secure_buffer: failed to register fallback device: %d\n",
		       ret);
	}
	return ret;
}
subsys_initcall(qcom_secure_buffer_init);

static void __exit qcom_secure_buffer_exit(void)
{
	if (qcom_secure_buffer_fallback_pdev)
		platform_device_unregister(qcom_secure_buffer_fallback_pdev);
	platform_driver_unregister(&qcom_secure_buffer_driver);
}
module_exit(qcom_secure_buffer_exit);

MODULE_DESCRIPTION("Qualcomm Technologies, Inc. Secure Buffer driver");
MODULE_LICENSE("GPL");

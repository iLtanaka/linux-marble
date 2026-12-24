// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/err.h>

#include <linux/qcom_dma_heap.h>
#include "qcom_cma_heap.h"
#include "qcom_dt_parser.h"
#include "qcom_system_heap.h"
#include "qcom_carveout_heap.h"
#if IS_ENABLED(CONFIG_QCOM_DMABUF_HEAPS_SYSTEM_SECURE)
#include "qcom_secure_system_heap.h"
#endif
#include "qcom_dma_heap_priv.h"
#include "qcom_system_movable_heap.h"

#define FOPS_INIT_VAL ERR_PTR(-EINVAL)
static const struct file_operations *dma_buf_cached_fops;

static bool heap_name_in_pdata(const struct platform_data *heaps, const char *name)
{
	int i;

	for (i = 0; i < heaps->nr; i++)
		if (!strcmp(heaps->heaps[i].name, name))
			return true;
	return false;
}

static int qcom_dma_heap_probe(struct platform_device *pdev)
{
	struct platform_data *heaps;
	bool have_display = false;
	int ret = 0;
	int i;

	qcom_system_heap_create("qcom,system", "system", false);
#if IS_ENABLED(CONFIG_QCOM_DMABUF_HEAPS_SYSTEM_UNCACHED)
	qcom_system_heap_create("qcom,system-uncached", NULL, true);
#endif
#if IS_ENABLED(CONFIG_QCOM_DMABUF_HEAPS_SYSTEM_SECURE)
	qcom_secure_system_heap_create("qcom,secure-pixel", NULL,
				       QCOM_DMA_HEAP_FLAG_CP_PIXEL);
	qcom_secure_system_heap_create("qcom,secure-non-pixel", NULL,
				       QCOM_DMA_HEAP_FLAG_CP_NON_PIXEL);
#endif
#if IS_ENABLED(CONFIG_QCOM_DMABUF_HEAPS_SYSTEM_MOVABLE)
	qcom_sys_movable_heap_create();
#endif

	heaps = parse_heap_dt(pdev);
	if (IS_ERR_OR_NULL(heaps))
		return heaps ? PTR_ERR(heaps) : 0;

	for (i = 0; i < heaps->nr; i++) {
		struct platform_heap *heap_data = &heaps->heaps[i];

		if (!strcmp(heap_data->name, "qcom,display"))
			have_display = true;

		switch (heap_data->type) {
		case HEAP_TYPE_SECURE_CARVEOUT:
			ret = qcom_secure_carveout_heap_create(heap_data);
			break;
		case HEAP_TYPE_CARVEOUT:
			ret = qcom_carveout_heap_create(heap_data);
			break;
		case HEAP_TYPE_CMA:
			ret = qcom_add_cma_heap(heap_data);
			break;
		case HEAP_TYPE_TVM_CARVEOUT:
			ret = -EOPNOTSUPP;
			break;
		default:
			pr_err("%s: Unknown heap type %u\n", __func__, heap_data->type);
			ret = -EINVAL;
			break;
		}

		if (ret)
			pr_err("%s: DMA-BUF Heap: Failed to create %s, error is %d\n",
			       __func__, heap_data->name, ret);
		else
			pr_info("%s: DMA-BUF Heap: Created %s\n", __func__,
				heap_data->name);
	}

	free_pdata(heaps);

	/*
	 * The camera userspace stack requires qcom,display.  The mainline
	 * marble DTS does not describe a reserved display CMA region, so create
	 * a CMA-backed fallback from the default CMA area when the DT did not
	 * provide one.
	 */
	if (!have_display) {
		ret = qcom_add_cma_heap_fallback("qcom,display", 9);
		if (ret)
			pr_err("%s: Failed to create qcom,display fallback: %d\n",
			       __func__, ret);
		else
			pr_info("%s: DMA-BUF Heap: Created qcom,display fallback\n",
				__func__);
	}

	dma_buf_cached_fops = FOPS_INIT_VAL;
	return 0;
}

void qcom_store_dma_buf_fops(struct file *file)
{
	if (dma_buf_cached_fops == FOPS_INIT_VAL)
		dma_buf_cached_fops = file->f_op;
}
EXPORT_SYMBOL_NS_GPL(qcom_store_dma_buf_fops, "DMA_BUF_HEAP");

bool qcom_is_dma_buf_file(struct file *file)
{
	return file->f_op == dma_buf_cached_fops;
}
EXPORT_SYMBOL_NS_GPL(qcom_is_dma_buf_file, "DMA_BUF_HEAP");

static const struct of_device_id qcom_dma_heap_match_table[] = {
	{ .compatible = "qcom,dma-heaps" },
	{},
};
MODULE_DEVICE_TABLE(of, qcom_dma_heap_match_table);

static struct platform_driver qcom_dma_heap_driver = {
	.probe = qcom_dma_heap_probe,
	.driver = {
		.name = "qcom-dma-heap",
		.of_match_table = qcom_dma_heap_match_table,
	},
};

static struct platform_device *qcom_dma_heap_fallback_pdev;

static int __init init_heap_driver(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&qcom_dma_heap_driver);
	if (ret)
		return ret;

	np = of_find_compatible_node(NULL, NULL, "qcom,dma-heaps");
	if (np) {
		of_node_put(np);
		return 0;
	}

	qcom_dma_heap_fallback_pdev = platform_device_register_simple("qcom-dma-heap",
			PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(qcom_dma_heap_fallback_pdev)) {
		ret = PTR_ERR(qcom_dma_heap_fallback_pdev);
		platform_driver_unregister(&qcom_dma_heap_driver);
		pr_err("qcom_dma_heap: failed to register fallback device: %d\n",
		       ret);
	}
	return ret;
}
module_init(init_heap_driver);

MODULE_DESCRIPTION("Qualcomm DMA-BUF heaps");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF_HEAP");

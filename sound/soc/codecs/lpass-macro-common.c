// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2022, The Linux Foundation. All rights reserved.

#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/export.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

#ifdef CONFIG_PM_CLK
#include <linux/pm_clock.h>
#endif

#include "lpass-macro-common.h"

static DEFINE_MUTEX(lpass_codec_mutex);
static enum lpass_codec_version lpass_codec_version;

#ifdef CONFIG_PM_CLK
static bool lpass_macro_uses_driver_clock_order(struct device *dev)
{
	return of_property_read_bool(dev->of_node, "qcom,driver-clock-order");
}

int lpass_macro_pm_clks_init(struct device *dev)
{
	int ret;

	if (lpass_macro_uses_driver_clock_order(dev))
		return 0;

	ret = devm_pm_clk_create(dev);
	if (ret)
		return ret;
	ret = of_pm_clk_add_clks(dev);
	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(lpass_macro_pm_clks_init);

int lpass_macro_pm_clks_set(struct device *dev, struct clk * const *clks,
			    unsigned int count, bool enable)
{
	unsigned int i;
	int ret = 0;

	if (!lpass_macro_uses_driver_clock_order(dev))
		return enable ? pm_clk_resume(dev) : pm_clk_suspend(dev);

	if (enable) {
		for (i = 0; i < count; i++) {
			ret = clk_prepare_enable(clks[i]);
			if (ret)
				goto disable;
		}
		return 0;
	}

	i = count;
disable:
	while (i)
		clk_disable_unprepare(clks[--i]);
	return ret;
}
EXPORT_SYMBOL_GPL(lpass_macro_pm_clks_set);
#endif

struct lpass_macro *lpass_macro_pds_init(struct device *dev)
{
	struct lpass_macro *l_pds;
	int ret;

	if (!of_property_present(dev->of_node, "power-domains"))
		return NULL;

	l_pds = devm_kzalloc(dev, sizeof(*l_pds), GFP_KERNEL);
	if (!l_pds)
		return ERR_PTR(-ENOMEM);

	l_pds->macro_pd = dev_pm_domain_attach_by_name(dev, "macro");
	if (IS_ERR_OR_NULL(l_pds->macro_pd)) {
		ret = l_pds->macro_pd ? PTR_ERR(l_pds->macro_pd) : -ENODATA;
		goto macro_err;
	}

	ret = pm_runtime_resume_and_get(l_pds->macro_pd);
	if (ret < 0)
		goto macro_sync_err;

	l_pds->dcodec_pd = dev_pm_domain_attach_by_name(dev, "dcodec");
	if (IS_ERR_OR_NULL(l_pds->dcodec_pd)) {
		ret = l_pds->dcodec_pd ? PTR_ERR(l_pds->dcodec_pd) : -ENODATA;
		goto dcodec_err;
	}

	ret = pm_runtime_resume_and_get(l_pds->dcodec_pd);
	if (ret < 0)
		goto dcodec_sync_err;
	return l_pds;

dcodec_sync_err:
	dev_pm_domain_detach(l_pds->dcodec_pd, false);
dcodec_err:
	pm_runtime_put(l_pds->macro_pd);
macro_sync_err:
	dev_pm_domain_detach(l_pds->macro_pd, false);
macro_err:
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(lpass_macro_pds_init);

void lpass_macro_pds_exit(struct lpass_macro *pds)
{
	if (pds) {
		pm_runtime_put(pds->macro_pd);
		dev_pm_domain_detach(pds->macro_pd, false);
		pm_runtime_put(pds->dcodec_pd);
		dev_pm_domain_detach(pds->dcodec_pd, false);
	}
}
EXPORT_SYMBOL_GPL(lpass_macro_pds_exit);

void lpass_macro_set_codec_version(enum lpass_codec_version version)
{
	guard(mutex)(&lpass_codec_mutex);
	lpass_codec_version = version;
}
EXPORT_SYMBOL_GPL(lpass_macro_set_codec_version);

enum lpass_codec_version lpass_macro_get_codec_version(void)
{
	guard(mutex)(&lpass_codec_mutex);

	return lpass_codec_version;
}
EXPORT_SYMBOL_GPL(lpass_macro_get_codec_version);

MODULE_DESCRIPTION("Common macro driver");
MODULE_LICENSE("GPL");

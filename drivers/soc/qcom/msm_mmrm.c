// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal MMRM client API stub.
 *
 * The camera driver only needs the MMRM symbols to be resolvable when built
 * with CONFIG_MSM_MMRM.  Its callers query scaling support first, so report
 * that MMRM clock scaling is unavailable and let them use their normal clock
 * rate paths.
 */

#include <linux/errno.h>
#include <linux/export.h>
#include <linux/module.h>
#include <linux/soc/qcom/msm_mmrm.h>

bool mmrm_client_check_scaling_supported(enum mmrm_client_type client_type,
					 u32 client_domain)
{
	return false;
}
EXPORT_SYMBOL_GPL(mmrm_client_check_scaling_supported);

struct mmrm_client *mmrm_client_register(struct mmrm_client_desc *desc)
{
	return NULL;
}
EXPORT_SYMBOL_GPL(mmrm_client_register);

int mmrm_client_deregister(struct mmrm_client *client)
{
	return client ? -EOPNOTSUPP : -EINVAL;
}
EXPORT_SYMBOL_GPL(mmrm_client_deregister);

int mmrm_client_set_value(struct mmrm_client *client,
			  struct mmrm_client_data *client_data,
			  unsigned long val)
{
	return -EOPNOTSUPP;
}
EXPORT_SYMBOL_GPL(mmrm_client_set_value);

int mmrm_client_set_value_in_range(struct mmrm_client *client,
				   struct mmrm_client_data *client_data,
				   struct mmrm_client_res_value *val)
{
	return -EOPNOTSUPP;
}
EXPORT_SYMBOL_GPL(mmrm_client_set_value_in_range);

int mmrm_client_get_value(struct mmrm_client *client,
			  struct mmrm_client_res_value *val)
{
	return -EOPNOTSUPP;
}
EXPORT_SYMBOL_GPL(mmrm_client_get_value);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Qualcomm MMRM client API stub");

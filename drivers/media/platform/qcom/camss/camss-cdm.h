/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm CPAS CDM support for the SM7250 CAMSS VFE.
 */

#ifndef __CAMSS_CDM_H__
#define __CAMSS_CDM_H__

#include <linux/types.h>

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CPAS_CDM)

struct camss_cdm;

/*
 * Submit a register write block to the CDM. @base is the 24-bit camera-block
 * offset of the target register range (e.g. 0xaf000 for VFE0), @pairs is an
 * array of register-offset/value pairs relative to that base.
 *
 * If @commit_reg is non-zero, a second register-write command follows the
 * pairs in the same block and writes @commit_val to @commit_reg. The VFE
 * shadow registers (including the write-master image address) are latched by
 * this commit, so it must be a command of its own: a commit placed in the
 * same pair list runs before the address write has landed.
 *
 * Each block is executed synchronously: the CDM has fetched and run it
 * before the call returns, so a later block starts from a quiescent CDM.
 * Returns 0 on success.
 */
int camss_cdm_write(struct camss_cdm *cdm, u32 base, const u32 *pairs,
		    unsigned int npairs, u32 commit_reg, u32 commit_val);

/*
 * Hold the CDM clocks and power domain while CAMSS streams.
 */
int camss_cdm_clk_get(struct camss_cdm *cdm);
void camss_cdm_clk_put(struct camss_cdm *cdm);
int camss_cdm_pm_get(struct camss_cdm *cdm);
void camss_cdm_pm_put(struct camss_cdm *cdm);

/*
 * Find the CDM referenced by the CAMSS node's "qcom,cdm" phandle. Returns
 * NULL when the node has no phandle, so platforms without a CDM fall back
 * to CPU register writes.
 */
struct camss_cdm *camss_cdm_get(struct device *camss_dev);

#else /* !CONFIG_VIDEO_QCOM_CPAS_CDM */

/*
 * The CDM is only wired up on SoCs whose VFE needs it; without the driver
 * the CAMSS block programs its registers over CPU MMIO.
 */
struct camss_cdm;

static inline int camss_cdm_write(struct camss_cdm *cdm, u32 base,
				  const u32 *pairs, unsigned int npairs,
				  u32 commit_reg, u32 commit_val)
{
	return -ENODEV;
}

static inline int camss_cdm_clk_get(struct camss_cdm *cdm)
{
	return 0;
}

static inline void camss_cdm_clk_put(struct camss_cdm *cdm)
{
}

static inline int camss_cdm_pm_get(struct camss_cdm *cdm)
{
	return 0;
}

static inline void camss_cdm_pm_put(struct camss_cdm *cdm)
{
}

static inline struct camss_cdm *camss_cdm_get(struct device *camss_dev)
{
	return NULL;
}

#endif /* !CONFIG_VIDEO_QCOM_CPAS_CDM */

#endif /* __CAMSS_CDM_H__ */

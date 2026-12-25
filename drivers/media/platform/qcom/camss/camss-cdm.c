// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm CPAS CDM driver for the SM7250 CAMSS VFE.
 *
 * The lito VFE 1.7.5 does not accept CPU writes to its write-master image
 * address registers; the vendor camera stack programs them through the CPAS
 * CDM. This is a minimal CDM driver that only supports the "register random"
 * command blocks needed for the VFE output path.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>

#include "camss-cdm.h"

#define CDM_HW_VERSION		0x00
#define CDM_RST_CMD		0x10
#define CDM_CORE_EN		0x1c
#define CDM_IRQ_MASK		0x30
#define CDM_IRQ_CLEAR		0x34
#define CDM_IRQ_STATUS		0x44
#define CDM_BL_FIFO_BASE	0x50
#define CDM_BL_FIFO_LEN		0x54
#define CDM_BL_FIFO_STORE	0x58

#define CDM_RST_CMD_MASK	0x9
#define CDM_IRQ_RST_DONE	BIT(0)
#define CDM_IRQ_BL_DONE		BIT(2)
#define CDM_CORE_EN_BIT		0x1
#define CDM_IRQ_MASK_ALL	0x70003

#define CDM_CMD_REG_RANDOM	0x4
#define CDM_CMD_CHANGE_BASE	0x8

#define CDM_SLOT_SIZE		512
#define CDM_NUM_SLOTS		32

struct camss_cdm {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data clks[7];

	/* DMA-coherent command ring shared with the CDM. */
	void *ring;
	dma_addr_t ring_dma;

	/*
	 * The clocks follow CAMSS use (camss_cdm_clk_get/put), while the
	 * runtime PM hold taken at probe keeps TITAN_TOP powered.
	 */
	struct mutex clk_lock;
	unsigned int clk_users;
	bool clks_on;

	spinlock_t lock;
	unsigned int slot;
	u8 tag;

	/*
	 * Ring buffer slots whose block has been submitted but whose
	 * completion has not been observed yet, oldest first.
	 */
	u8 pending[CDM_NUM_SLOTS];
	u8 pending_head;
	u8 pending_cnt;
};

static void camss_cdm_kick(struct camss_cdm *cdm, u32 *cmd, u32 len)
{
	dma_addr_t addr;

	addr = cdm->ring_dma + (dma_addr_t)((u8 *)cmd - (u8 *)cdm->ring);

	/* Make the command block visible before the CDM reads it. */
	wmb();
	writel(lower_32_bits(addr), cdm->base + CDM_BL_FIFO_BASE);
	/* The BL FIFO length field is "number of bytes - 1". */
	writel(((len - 1) & 0xfffff) | ((cdm->tag & 0xff) << 20),
	       cdm->base + CDM_BL_FIFO_LEN);
	writel(1, cdm->base + CDM_BL_FIFO_STORE);
	cdm->tag++;

	cdm->pending[(cdm->pending_head + cdm->pending_cnt) %
		     CDM_NUM_SLOTS] = cdm->slot;
	cdm->pending_cnt++;
}

/*
 * Wait until the CDM has fetched and executed every submitted block.
 * One block-done observation retires the oldest pending block; the CDM
 * executes blocks in order, so draining this way keeps the software
 * ring state in step with the hardware.
 */
static int camss_cdm_drain(struct camss_cdm *cdm)
{
	u32 status;

	while (cdm->pending_cnt) {
		int ret;

		ret = readl_poll_timeout_atomic(cdm->base + CDM_IRQ_STATUS,
						status,
						status & CDM_IRQ_BL_DONE,
						1, 100000);
		if (ret)
			return ret;

		writel(status & CDM_IRQ_BL_DONE, cdm->base + CDM_IRQ_CLEAR);

		cdm->pending_head = (cdm->pending_head + 1) % CDM_NUM_SLOTS;
		cdm->pending_cnt--;
	}

	return 0;
}

/*
 * Submit a block and wait for the CDM to finish executing it before
 * returning. Every later block then starts from a quiescent CDM: the
 * VFE latches its shadow registers (including the write-master image
 * address) when it sees the commit command, and a commit that is
 * executed while earlier register writes are still in flight latches
 * the previous values.
 */
static int camss_cdm_submit(struct camss_cdm *cdm, u32 *cmd, u32 len)
{
	camss_cdm_kick(cdm, cmd, len);
	cdm->slot = (cdm->slot + 1) % CDM_NUM_SLOTS;

	return camss_cdm_drain(cdm);
}

int camss_cdm_write(struct camss_cdm *cdm, u32 base, const u32 *pairs,
		    unsigned int npairs, u32 commit_reg, u32 commit_val)
{
	unsigned long flags;
	u32 *cmd;
	unsigned int i;
	int ret = 0;

	if (!cdm)
		return -ENODEV;

	spin_lock_irqsave(&cdm->lock, flags);

	/* The change-base must be committed as its own BL. */
	cmd = (u32 *)((u8 *)cdm->ring + cdm->slot * CDM_SLOT_SIZE);
	*cmd = (CDM_CMD_CHANGE_BASE << 24) | (base & 0xffffff);
	ret = camss_cdm_submit(cdm, cmd, 4);
	if (ret)
		goto unlock;

	cmd = (u32 *)((u8 *)cdm->ring + cdm->slot * CDM_SLOT_SIZE);
	{
		u32 *start = cmd;

		*cmd++ = (CDM_CMD_REG_RANDOM << 24) | (npairs & 0xffff);
		for (i = 0; i < npairs; i++) {
			*cmd++ = pairs[2 * i] & 0xffffff;
			*cmd++ = pairs[2 * i + 1];
		}
		if (commit_reg) {
			/*
			 * The commit must be its own command: the VFE latches
			 * the shadowed register writes when it executes this
			 * command, and a commit inside the pair list above
			 * races the writes.
			 */
			*cmd++ = (CDM_CMD_REG_RANDOM << 24) | 1;
			*cmd++ = commit_reg & 0xffffff;
			*cmd++ = commit_val;
		}
		ret = camss_cdm_submit(cdm, start,
				       (u32)((u8 *)cmd - (u8 *)start));
	}

unlock:
	spin_unlock_irqrestore(&cdm->lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(camss_cdm_write);

static int camss_cdm_reset(struct camss_cdm *cdm)
{
	u32 status;
	int ret;

	writel(CDM_IRQ_MASK_ALL, cdm->base + CDM_IRQ_MASK);
	writel(CDM_RST_CMD_MASK, cdm->base + CDM_RST_CMD);

	ret = readl_poll_timeout(cdm->base + CDM_IRQ_STATUS, status,
				 status & CDM_IRQ_RST_DONE, 1000, 100000);
	if (ret) {
		dev_err(cdm->dev, "reset timed out, status=0x%08x\n", status);
		return ret;
	}

	writel(status, cdm->base + CDM_IRQ_CLEAR);
	/* The driver does not use CDM interrupts. */
	writel(0, cdm->base + CDM_IRQ_MASK);
	writel(CDM_CORE_EN_BIT, cdm->base + CDM_CORE_EN);

	/*
	 * The reset discards every queued block, so forget the software
	 * ring state too. Otherwise the first write of the next stream
	 * would wait for a block-done status the reset has wiped.
	 */
	cdm->slot = 0;
	cdm->tag = 0;
	cdm->pending_head = 0;
	cdm->pending_cnt = 0;

	return 0;
}

static int __maybe_unused camss_cdm_runtime_resume(struct device *dev)
{
	struct camss_cdm *cdm = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&cdm->clk_lock);
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(cdm->clks), cdm->clks);
	if (ret)
		goto unlock;

	ret = camss_cdm_reset(cdm);
	if (ret) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(cdm->clks), cdm->clks);
		goto unlock;
	}
	cdm->clks_on = true;
unlock:
	mutex_unlock(&cdm->clk_lock);

	return ret;
}

static int __maybe_unused camss_cdm_runtime_suspend(struct device *dev)
{
	struct camss_cdm *cdm = dev_get_drvdata(dev);

	mutex_lock(&cdm->clk_lock);
	if (cdm->clks_on)
		clk_bulk_disable_unprepare(ARRAY_SIZE(cdm->clks), cdm->clks);
	cdm->clks_on = false;
	mutex_unlock(&cdm->clk_lock);

	return 0;
}

static int camss_cdm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct camss_cdm *cdm;
	int ret;

	cdm = devm_kzalloc(dev, sizeof(*cdm), GFP_KERNEL);
	if (!cdm)
		return -ENOMEM;

	cdm->dev = dev;
	cdm->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cdm->base))
		return PTR_ERR(cdm->base);

	cdm->clks[0].id = "gcc_ahb";
	cdm->clks[1].id = "gcc_axi_hf";
	cdm->clks[2].id = "gcc_axi_sf";
	cdm->clks[3].id = "slow_ahb_src";
	cdm->clks[4].id = "cpas_ahb";
	cdm->clks[5].id = "camnoc_axi_src";
	cdm->clks[6].id = "camnoc_axi";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(cdm->clks), cdm->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	spin_lock_init(&cdm->lock);
	mutex_init(&cdm->clk_lock);

	/*
	 * The CDM BL base register carries only the low 24 bits of the
	 * command ring address. A 32-bit mask lets the allocator return
	 * something like 0xfffffa00, whose top bits are dropped and the
	 * CDM then fetches garbage instead of the command block.
	 */
	ret = dma_set_mask_and_coherent(dev, 0xffffff);
	if (ret)
		return ret;

	cdm->ring = dma_alloc_coherent(dev, CDM_SLOT_SIZE * CDM_NUM_SLOTS,
				       &cdm->ring_dma, GFP_KERNEL);
	if (!cdm->ring)
		return -ENOMEM;

	if (upper_32_bits(cdm->ring_dma)) {
		dev_err(dev, "CDM command ring above 4G: %pad\n",
			&cdm->ring_dma);
		dma_free_coherent(dev, CDM_SLOT_SIZE * CDM_NUM_SLOTS,
				  cdm->ring, cdm->ring_dma);
		return -ERANGE;
	}

	platform_set_drvdata(pdev, cdm);

	ret = devm_pm_runtime_enable(dev);
	if (ret) {
		dma_free_coherent(dev, CDM_SLOT_SIZE * CDM_NUM_SLOTS,
				  cdm->ring, cdm->ring_dma);
		return ret;
	}

	/*
	 * Hold the CDM, and with it the TITAN_TOP power domain, from probe
	 * on. Letting the domain power off between sessions loses state
	 * that no known register write restores: the VFE write masters
	 * then fetch from their reset address (0), fault the SMMU and
	 * stop issuing memory writes for the rest of the stream, which
	 * leaves every frame black. Verified on sm7250: with the domain
	 * held the same code streams fine, and every readable register -
	 * VFE, CSID, CSIPHY, CDM, CAMNOC and CPAS top - is identical in
	 * the working and broken states, so the lost state is not
	 * software-visible. The fixes tried without success are listed in
	 * devices/barbet/camera-domain-hold.md.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dma_free_coherent(dev, CDM_SLOT_SIZE * CDM_NUM_SLOTS,
				  cdm->ring, cdm->ring_dma);
		return ret;
	}

	/*
	 * The hold needs only the power domain. The clocks (and the XO
	 * vote under them) stay off until CAMSS powers up; gating a clock
	 * keeps the state the domain hold protects.
	 */
	mutex_lock(&cdm->clk_lock);
	if (!cdm->clk_users && cdm->clks_on) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(cdm->clks), cdm->clks);
		cdm->clks_on = false;
	}
	mutex_unlock(&cdm->clk_lock);

	dev_dbg(dev, "CDM ready\n");
	return 0;
}

static void camss_cdm_remove(struct platform_device *pdev)
{
	struct camss_cdm *cdm = platform_get_drvdata(pdev);

	/* Drop the hold taken at probe. */
	pm_runtime_put_sync(cdm->dev);
	dma_free_coherent(cdm->dev, CDM_SLOT_SIZE * CDM_NUM_SLOTS, cdm->ring,
			  cdm->ring_dma);
}

static const struct of_device_id camss_cdm_dt_match[] = {
	{ .compatible = "qcom,sm7250-cpas-cdm" },
	{ }
};
MODULE_DEVICE_TABLE(of, camss_cdm_dt_match);

static const struct dev_pm_ops camss_cdm_pm_ops = {
	SET_RUNTIME_PM_OPS(camss_cdm_runtime_suspend, camss_cdm_runtime_resume,
			   NULL)
};

static struct platform_driver camss_cdm_driver = {
	.probe = camss_cdm_probe,
	.remove = camss_cdm_remove,
	.driver = {
		.name = "camss-cdm",
		.of_match_table = camss_cdm_dt_match,
		.pm = pm_ptr(&camss_cdm_pm_ops),
	},
};
module_platform_driver(camss_cdm_driver);

/*
 * Enable the CDM's clocks (the CPAS AHB, CAMNOC and camera AXI clocks the
 * CSIPHY, CSID and VFE registers sit behind) while CAMSS is powered.
 */
int camss_cdm_clk_get(struct camss_cdm *cdm)
{
	int ret = 0;

	if (!cdm)
		return 0;

	mutex_lock(&cdm->clk_lock);
	if (!cdm->clk_users && !cdm->clks_on) {
		ret = clk_bulk_prepare_enable(ARRAY_SIZE(cdm->clks), cdm->clks);
		if (!ret)
			cdm->clks_on = true;
	}
	if (!ret)
		cdm->clk_users++;
	mutex_unlock(&cdm->clk_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(camss_cdm_clk_get);

void camss_cdm_clk_put(struct camss_cdm *cdm)
{
	if (!cdm)
		return;

	mutex_lock(&cdm->clk_lock);
	if (!WARN_ON(!cdm->clk_users) && !--cdm->clk_users && cdm->clks_on) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(cdm->clks), cdm->clks);
		cdm->clks_on = false;
	}
	mutex_unlock(&cdm->clk_lock);
}
EXPORT_SYMBOL_GPL(camss_cdm_clk_put);

/*
 * Hold the CDM (clocks and power domain) while CAMSS streams.
 */
int camss_cdm_pm_get(struct camss_cdm *cdm)
{
	if (!cdm)
		return 0;

	return pm_runtime_resume_and_get(cdm->dev);
}
EXPORT_SYMBOL_GPL(camss_cdm_pm_get);

void camss_cdm_pm_put(struct camss_cdm *cdm)
{
	if (!cdm)
		return;

	pm_runtime_put_sync(cdm->dev);
}
EXPORT_SYMBOL_GPL(camss_cdm_pm_put);

/*
 * Find the CDM referenced by the CAMSS node's "qcom,cdm" phandle.
 */
struct camss_cdm *camss_cdm_get(struct device *camss_dev)
{
	struct platform_device *pdev;
	struct device_node *np;

	np = of_parse_phandle(camss_dev->of_node, "qcom,cdm", 0);
	if (!np)
		return NULL;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	if (!pdev->dev.driver) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	put_device(&pdev->dev);
	return platform_get_drvdata(pdev);
}
EXPORT_SYMBOL_GPL(camss_cdm_get);

MODULE_DESCRIPTION("Qualcomm CPAS CDM driver for SM7250 CAMSS");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877 APMIXEDSYS, MCUSYS and GPU PLL clock drivers
 */

#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#include <dt-bindings/clock/mediatek,mt6877-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"
#include "clk-mux.h"
#include "clk-pll.h"

#define MT6877_PLL_FMAX			(3800UL * MHZ)
#define MT6877_PLL_FMIN			(1500UL * MHZ)
#define MT6877_INTEGER_BITS		8

#define PLL_B(_id, _name, _reg, _pwr_reg, _en_mask, _flags,		\
	      _rst_bar_mask, _pcwbits, _pd_reg, _pd_shift,		\
	      _tuner_reg, _tuner_en_reg, _tuner_en_bit, _pcw_reg) {	\
		.id = _id,						\
		.name = _name,						\
		.reg = _reg,						\
		.pwr_reg = _pwr_reg,					\
		.en_mask = _en_mask,					\
		.flags = _flags,					\
		.rst_bar_mask = _rst_bar_mask,				\
		.fmax = MT6877_PLL_FMAX,				\
		.fmin = MT6877_PLL_FMIN,				\
		.pcwbits = _pcwbits,					\
		.pcwibits = MT6877_INTEGER_BITS,			\
		.pd_reg = _pd_reg,					\
		.pd_shift = _pd_shift,					\
		.tuner_reg = _tuner_reg,				\
		.tuner_en_reg = _tuner_en_reg,				\
		.tuner_en_bit = _tuner_en_bit,				\
		.pcw_reg = _pcw_reg,					\
		.pcw_shift = 0,						\
		.pll_en_bit = 0,					\
	}

#define PLL(_id, _name, _reg, _pwr_reg, _en_mask, _flags,		\
	    _rst_bar_mask, _pcwbits, _pd_reg, _pd_shift, _pcw_reg)	\
	PLL_B(_id, _name, _reg, _pwr_reg, _en_mask, _flags,		\
	      _rst_bar_mask, _pcwbits, _pd_reg, _pd_shift,		\
	      0, 0, 0, _pcw_reg)

static const struct mtk_pll_data mt6877_apmixed_plls[] = {
	PLL(CLK_APMIXED_ARMPLL_LL, "armpll_ll", 0x0208, 0x0214, 0,
	    PLL_AO, 0, 22, 0x020c, 24, 0x020c),
	PLL(CLK_APMIXED_ARMPLL_BL, "armpll_bl", 0x0218, 0x0224, 0,
	    PLL_AO, 0, 22, 0x021c, 24, 0x021c),
	PLL(CLK_APMIXED_CCIPLL, "ccipll", 0x0238, 0x0244, 0,
	    PLL_AO, 0, 22, 0x023c, 24, 0x023c),
	PLL(CLK_APMIXED_MAINPLL, "mainpll", 0x0350, 0x035c, 0xff000000,
	    HAVE_RST_BAR | PLL_AO, BIT(23), 22, 0x0354, 24, 0x0354),
	PLL(CLK_APMIXED_UNIVPLL, "univpll", 0x0308, 0x0314, 0xff000000,
	    HAVE_RST_BAR | PLL_AO, BIT(23), 22, 0x030c, 24, 0x030c),
	PLL_B(CLK_APMIXED_APLL1, "apll1", 0x0328, 0x0338, 0,
	      0, 0, 32, 0x032c, 24, 0, 0x000c, 0, 0x0330),
	PLL_B(CLK_APMIXED_APLL2, "apll2", 0x033c, 0x034c, 0,
	      0, 0, 32, 0x0340, 24, 0, 0x000c, 5, 0x0344),
	PLL(CLK_APMIXED_MSDCPLL, "msdcpll", 0x0360, 0x036c, 0,
	    0, 0, 22, 0x0364, 24, 0x0364),
	PLL(CLK_APMIXED_MMPLL, "mmpll", 0x03a0, 0x03ac, 0xff000000,
	    HAVE_RST_BAR | PLL_AO, BIT(23), 22, 0x03a4, 24, 0x03a4),
	PLL(CLK_APMIXED_TVDPLL, "tvdpll", 0x0248, 0x0254, 0,
	    PLL_AO, 0, 22, 0x024c, 24, 0x024c),
};

static int clk_mt6877_apmixed_probe(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data;
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	int ret;

	clk_data = mtk_alloc_clk_data(CLK_APMIXED_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	ret = mtk_clk_register_plls(dev, mt6877_apmixed_plls,
				    ARRAY_SIZE(mt6877_apmixed_plls), clk_data);
	if (ret)
		goto err_free;

	ret = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (ret)
		goto err_unregister;

	platform_set_drvdata(pdev, clk_data);
	return 0;

err_unregister:
	mtk_clk_unregister_plls(mt6877_apmixed_plls,
				ARRAY_SIZE(mt6877_apmixed_plls), clk_data);
err_free:
	mtk_free_clk_data(clk_data);
	return ret;
}

static void clk_mt6877_apmixed_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	mtk_clk_unregister_plls(mt6877_apmixed_plls,
				ARRAY_SIZE(mt6877_apmixed_plls), clk_data);
	mtk_free_clk_data(clk_data);
}

static const char * const mcu_armpll_ll_parents[] = {
	"clk26m",
	"armpll_ll",
	"mainpll",
	"univpll",
};

static const char * const mcu_armpll_bl_parents[] = {
	"clk26m",
	"armpll_bl",
	"mainpll",
	"univpll",
};

static const char * const mcu_armpll_bus_parents[] = {
	"clk26m",
	"ccipll",
	"mainpll",
	"univpll",
};

static const struct mtk_composite mt6877_mcu_muxes[] = {
	MUX(CLK_MCU_ARMPLL_LL_SEL, "mcu_armpll_ll_sel",
	    mcu_armpll_ll_parents, 0x02a0, 9, 2),
	MUX(CLK_MCU_ARMPLL_BL_SEL, "mcu_armpll_bl_sel",
	    mcu_armpll_bl_parents, 0x02a4, 9, 2),
	MUX(CLK_MCU_ARMPLL_BUS_SEL, "mcu_armpll_bus_sel",
	    mcu_armpll_bus_parents, 0x02e0, 9, 2),
};

static const struct mtk_clk_desc mt6877_mcu_desc = {
	.composite_clks = mt6877_mcu_muxes,
	.num_composite_clks = ARRAY_SIZE(mt6877_mcu_muxes),
};

/*
 * MT6877 GPU PLL controller (0x13fa0000): MFGPLL1 drives the Mali-G68 GPU via
 * topckgen CLK_CFG_20. Reprogramming MFGPLL1 parks the mux on MFGPLL4 while
 * MFGPLL1 settles, then switches back to MFGPLL1.
 */
#define MFGPLL1_CON0			0x008
#define MFGPLL1_CON1			0x00c
#define MFGPLL1_CON3			0x014
#define MFGPLL4_CON0			0x038
#define MFGPLL4_CON1			0x03c
#define MFGPLL4_CON3			0x044

#define MFGPLL_CON0_EN			BIT(0)
#define MFGPLL_CON1_PCW_CHG		BIT(31)
#define MFGPLL_CON1_POSDIV_SHIFT	24
#define MFGPLL_CON1_POSDIV_MASK		GENMASK(26, 24)
#define MFGPLL_CON1_PCW_MASK		GENMASK(21, 0)
#define MFGPLL_CON3_PWR_ON		BIT(0)
#define MFGPLL_CON3_ISO_EN		BIT(1)
#define MFGPLL_DDS_SHIFT		14

#define TOPCKGEN_CLK_CFG_20		0x120
#define TOPCKGEN_CLK_CFG_20_SET		0x124
#define TOPCKGEN_CLK_CFG_20_CLR		0x128
#define TOPCKGEN_MFG_INTERNAL2_SEL	BIT(18)
#define TOPCKGEN_MFG_INTERNAL1_SEL	BIT(19)

#define MFGPLL_MIN_RATE			(187500UL * KILO)
#define MFGPLL_MAX_RATE			(1900000UL * KILO)
#define MFGPLL_POSDIV4_MIN		(375000UL * KILO)
#define MFGPLL_POSDIV4_MAX		(950000UL * KILO)

struct mt6877_mfg_clk {
	struct clk_hw pll_hw;
	struct clk_hw hw;
	void __iomem *base;
	struct regmap *topckgen;
	unsigned long ref_rate;
	spinlock_t lock;
};

static inline struct mt6877_mfg_clk *to_mt6877_mfg_clk(struct clk_hw *hw)
{
	return container_of(hw, struct mt6877_mfg_clk, hw);
}

static void mt6877_mfg_calc(unsigned long rate, unsigned long parent_rate,
			    u32 *pcw, u32 *posdiv_pow)
{
	u64 num;

	rate = clamp(rate, MFGPLL_MIN_RATE, MFGPLL_MAX_RATE);
	if (rate > MFGPLL_POSDIV4_MAX)
		*posdiv_pow = 1;
	else if (rate >= MFGPLL_POSDIV4_MIN)
		*posdiv_pow = 2;
	else
		*posdiv_pow = 3;

	/* Floor so determine_rate never exceeds the requested OPP rate. */
	num = ((u64)rate << (*posdiv_pow + MFGPLL_DDS_SHIFT));
	*pcw = div64_u64(num, parent_rate) & MFGPLL_CON1_PCW_MASK;
}

static unsigned long mt6877_mfg_read_rate(struct mt6877_mfg_clk *mfg)
{
	u32 con1 = readl(mfg->base + MFGPLL1_CON1);
	u32 posdiv_pow = (con1 & MFGPLL_CON1_POSDIV_MASK) >>
			 MFGPLL_CON1_POSDIV_SHIFT;
	u32 pcw = con1 & MFGPLL_CON1_PCW_MASK;

	if (posdiv_pow > 4)
		posdiv_pow = 4;

	return div64_u64((u64)mfg->ref_rate * pcw,
			 BIT(posdiv_pow + MFGPLL_DDS_SHIFT));
}

static unsigned long mt6877_mfgpll1_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	struct mt6877_mfg_clk *mfg = container_of(hw, struct mt6877_mfg_clk,
						  pll_hw);

	return mt6877_mfg_read_rate(mfg);
}

static const struct clk_ops mt6877_mfgpll1_clk_ops = {
	.recalc_rate = mt6877_mfgpll1_recalc_rate,
};

static unsigned long mt6877_mfg_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	return mt6877_mfg_read_rate(to_mt6877_mfg_clk(hw));
}

static int mt6877_mfg_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	struct mt6877_mfg_clk *mfg = to_mt6877_mfg_clk(hw);
	u32 pcw, posdiv_pow;

	mt6877_mfg_calc(req->rate, mfg->ref_rate, &pcw, &posdiv_pow);
	req->rate = div64_u64((u64)mfg->ref_rate * pcw,
			      BIT(posdiv_pow + MFGPLL_DDS_SHIFT));
	return 0;
}

static u8 mt6877_mfg_get_parent(struct clk_hw *hw)
{
	struct mt6877_mfg_clk *mfg = to_mt6877_mfg_clk(hw);
	u32 val = 0;

	regmap_read(mfg->topckgen, TOPCKGEN_CLK_CFG_20, &val);
	return (val & TOPCKGEN_MFG_INTERNAL2_SEL) ? 0 : 1;
}

static int mt6877_mfg_set_parent(struct clk_hw *hw, u8 index)
{
	struct mt6877_mfg_clk *mfg = to_mt6877_mfg_clk(hw);
	unsigned long flags;

	spin_lock_irqsave(&mfg->lock, flags);

	if (index == 0) {
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_SET,
			     TOPCKGEN_MFG_INTERNAL2_SEL);
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL1_SEL);
	} else {
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL1_SEL);
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL2_SEL);
	}

	spin_unlock_irqrestore(&mfg->lock, flags);

	return 0;
}

static int mt6877_mfg_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct mt6877_mfg_clk *mfg = to_mt6877_mfg_clk(hw);
	unsigned long flags;
	u32 pcw, posdiv_pow, con0, con3, pll, cfg20 = 0;
	bool on_main;

	mt6877_mfg_calc(rate, mfg->ref_rate, &pcw, &posdiv_pow);
	pll = MFGPLL_CON1_PCW_CHG |
	      (posdiv_pow << MFGPLL_CON1_POSDIV_SHIFT) | pcw;

	spin_lock_irqsave(&mfg->lock, flags);

	regmap_read(mfg->topckgen, TOPCKGEN_CLK_CFG_20, &cfg20);
	on_main = !!(cfg20 & TOPCKGEN_MFG_INTERNAL2_SEL);

	if (on_main) {
		/* Ensure parking PLL (MFGPLL4) is enabled before switching to it. */
		con0 = readl(mfg->base + MFGPLL4_CON0);
		if (!(con0 & MFGPLL_CON0_EN)) {
			con3 = readl(mfg->base + MFGPLL4_CON3);
			writel(con3 | MFGPLL_CON3_PWR_ON, mfg->base + MFGPLL4_CON3);
			udelay(1);
			writel((con3 | MFGPLL_CON3_PWR_ON) & ~MFGPLL_CON3_ISO_EN,
			       mfg->base + MFGPLL4_CON3);
			udelay(1);
			writel(con0 | MFGPLL_CON0_EN, mfg->base + MFGPLL4_CON0);
			udelay(20);
		}

		/* Park GPU clock on MFGPLL4 while updating MFGPLL1. */
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_SET,
			     TOPCKGEN_MFG_INTERNAL1_SEL);
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL2_SEL);
	}

	writel(pll, mfg->base + MFGPLL1_CON1);
	udelay(20);

	if (on_main) {
		/* Switch GPU clock back to MFGPLL1. */
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_SET,
			     TOPCKGEN_MFG_INTERNAL2_SEL);
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL1_SEL);
	}

	spin_unlock_irqrestore(&mfg->lock, flags);

	return 0;
}

static const struct clk_ops mt6877_mfg_clk_ops = {
	.recalc_rate = mt6877_mfg_recalc_rate,
	.determine_rate = mt6877_mfg_determine_rate,
	.get_parent = mt6877_mfg_get_parent,
	.set_parent = mt6877_mfg_set_parent,
	.set_rate = mt6877_mfg_set_rate,
};

static int clk_mt6877_gpu_pll_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clk_data;
	struct mt6877_mfg_clk *mfg;
	static const char * const pll_parent_names[] = { "clk26m" };
	static const char * const parent_names[] = { "mfgpll1", "clk26m" };
	struct clk_init_data pll_init = {
		.name = "mfgpll1",
		.ops = &mt6877_mfgpll1_clk_ops,
		.parent_names = pll_parent_names,
		.num_parents = ARRAY_SIZE(pll_parent_names),
		.flags = CLK_IS_CRITICAL,
	};
	struct clk_init_data init = {
		.name = "mfg_ck",
		.ops = &mt6877_mfg_clk_ops,
		.parent_names = parent_names,
		.num_parents = ARRAY_SIZE(parent_names),
		.flags = CLK_IS_CRITICAL,
	};
	int ret;

	mfg = devm_kzalloc(dev, sizeof(*mfg), GFP_KERNEL);
	if (!mfg)
		return -ENOMEM;

	mfg->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mfg->base))
		return PTR_ERR(mfg->base);

	mfg->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,topckgen");
	if (IS_ERR(mfg->topckgen))
		return dev_err_probe(dev, PTR_ERR(mfg->topckgen),
				     "failed to find topckgen syscon\n");

	spin_lock_init(&mfg->lock);
	mfg->ref_rate = 26000000UL;
	mfg->pll_hw.init = &pll_init;

	ret = devm_clk_hw_register(dev, &mfg->pll_hw);
	if (ret)
		return ret;

	mfg->ref_rate = clk_hw_get_rate(clk_hw_get_parent(&mfg->pll_hw)) ?: 26000000UL;
	mfg->hw.init = &init;

	ret = devm_clk_hw_register(dev, &mfg->hw);
	if (ret)
		return ret;

	clk_data = mtk_devm_alloc_clk_data(dev, CLK_GPU_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	clk_data->hws[CLK_GPU_MFG] = &mfg->hw;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					   clk_data);
}

static const struct of_device_id of_match_clk_mt6877_apmixed[] = {
	{ .compatible = "mediatek,mt6877-apmixedsys" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6877_apmixed);

static struct platform_driver clk_mt6877_apmixed_drv = {
	.probe = clk_mt6877_apmixed_probe,
	.remove = clk_mt6877_apmixed_remove,
	.driver = {
		.name = "clk-mt6877-apmixed",
		.of_match_table = of_match_clk_mt6877_apmixed,
	},
};

static DEFINE_SPINLOCK(mt6877_clk_lock);

static const struct mtk_fixed_factor mt6877_top_divs[] = {
	FACTOR(CLK_TOP_MAINPLL_D4, "mainpll_d4", "mainpll", 1, 4),
	FACTOR(CLK_TOP_MAINPLL_D4_D2, "mainpll_d4_d2", "mainpll", 1, 8),
	FACTOR(CLK_TOP_MAINPLL_D4_D4, "mainpll_d4_d4", "mainpll", 1, 16),
	FACTOR(CLK_TOP_MAINPLL_D4_D16, "mainpll_d4_d16", "mainpll", 1, 64),
	FACTOR(CLK_TOP_MAINPLL_D5_D8, "mainpll_d5_d8", "mainpll", 1, 40),
	FACTOR(CLK_TOP_MAINPLL_D6, "mainpll_d6", "mainpll", 1, 6),
	FACTOR(CLK_TOP_MAINPLL_D6_D2, "mainpll_d6_d2", "mainpll", 1, 12),
	FACTOR(CLK_TOP_MAINPLL_D7_D2, "mainpll_d7_d2", "mainpll", 1, 14),
	FACTOR(CLK_TOP_MAINPLL_D7_D4, "mainpll_d7_d4", "mainpll", 1, 28),
	FACTOR(CLK_TOP_MAINPLL_D7_D8, "mainpll_d7_d8", "mainpll", 1, 56),
	FACTOR(CLK_TOP_UNIVPLL_D4, "univpll_d4", "univpll", 1, 4),
	FACTOR(CLK_TOP_UNIVPLL_D4_D2, "univpll_d4_d2", "univpll", 1, 8),
	FACTOR(CLK_TOP_UNIVPLL_D4_D4, "univpll_d4_d4", "univpll", 1, 16),
	FACTOR(CLK_TOP_UNIVPLL_D5, "univpll_d5", "univpll", 1, 5),
	FACTOR(CLK_TOP_UNIVPLL_D6, "univpll_d6", "univpll", 1, 6),
	FACTOR(CLK_TOP_UNIVPLL_D6_D2, "univpll_d6_d2", "univpll", 1, 12),
	FACTOR(CLK_TOP_UNIVPLL_D6_D4, "univpll_d6_d4", "univpll", 1, 24),
	FACTOR(CLK_TOP_UNIVPLL_D6_D8, "univpll_d6_d8", "univpll", 1, 48),
	FACTOR(CLK_TOP_UNIVPLL_D6_D16, "univpll_d6_d16", "univpll", 1, 96),
	FACTOR(CLK_TOP_UNIVPLL_D7_D2, "univpll_d7_d2", "univpll", 1, 14),
	FACTOR(CLK_TOP_UNIVPLL_192M_D4, "univpll_192m_d4", "univpll", 1, 52),
	FACTOR(CLK_TOP_UNIVPLL_192M_D8, "univpll_192m_d8", "univpll", 1, 104),
	FACTOR(CLK_TOP_UNIVPLL_192M_D16, "univpll_192m_d16", "univpll", 1, 208),
	FACTOR(CLK_TOP_UNIVPLL_192M_D32, "univpll_192m_d32", "univpll", 1, 416),
	FACTOR(CLK_TOP_MMPLL_D5_D2, "mmpll_d5_d2", "mmpll", 1, 10),
	FACTOR(CLK_TOP_MMPLL_D6, "mmpll_d6", "mmpll", 1, 6),
	FACTOR(CLK_TOP_MMPLL_D7, "mmpll_d7", "mmpll", 1, 7),
	FACTOR(CLK_TOP_TVDPLL_D2, "tvdpll_d2", "tvdpll", 1, 2),
	FACTOR(CLK_TOP_F26M_D2, "f26m_d2", "clk26m", 1, 2),
	FACTOR(CLK_TOP_MSDCPLL_D2, "msdcpll_d2", "msdcpll", 1, 2),
	FACTOR(CLK_TOP_APLL1, "apll1_ck", "apll1", 1, 1),
	FACTOR(CLK_TOP_APLL1_D2, "apll1_d2", "apll1", 1, 2),
	FACTOR(CLK_TOP_APLL1_D4, "apll1_d4", "apll1", 1, 4),
	FACTOR(CLK_TOP_APLL1_D8, "apll1_d8", "apll1", 1, 8),
	FACTOR(CLK_TOP_APLL2, "apll2_ck", "apll2", 1, 1),
	FACTOR(CLK_TOP_APLL2_D2, "apll2_d2", "apll2", 1, 2),
	FACTOR(CLK_TOP_APLL2_D4, "apll2_d4", "apll2", 1, 4),
	FACTOR(CLK_TOP_APLL2_D8, "apll2_d8", "apll2", 1, 8),
};

static const char * const cam_parents[] = {
	"clk26m",
	"mainpll_d4",
	"mmpll_d6",
	"univpll_d4",
	"univpll_d5",
	"univpll_d6",
	"mmpll_d7",
	"univpll_d4_d2",
	"mainpll_d4_d2",
	"tvdpll_d2",
};

static const char * const ccu_parents[] = {
	"clk26m",
	"mainpll_d6",
	"tvdpll",
	"mainpll_d4",
	"univpll_d5",
	"mmpll_d7",
	"univpll_d4_d2",
	"mmpll_d5_d2",
};

static const char * const camtg_parents[] = {
	"clk26m",
	"univpll_192m_d8",
	"univpll_d6_d8",
	"univpll_192m_d4",
	"univpll_d6_d16",
	"f26m_d2",
	"univpll_192m_d16",
	"univpll_192m_d32",
};

static const char * const seninf_parents[] = {
	"clk26m",
	"univpll_d4_d4",
	"univpll_d6_d2",
	"univpll_d4_d2",
	"tvdpll_d2",
	"mmpll_d7",
	"mmpll_d6",
	"univpll_d5",
};

static const char * const camtm_parents[] = {
	"clk26m",
	"univpll_d4_d4",
	"univpll_d6_d2",
	"univpll_d6_d4",
};

static const char * const msdc30_1_parents[] = {
	"clk26m",
	"univpll_d6_d2",
	"mainpll_d6_d2",
	"mainpll_d7_d2",
	"msdcpll_d2",
};

static const char * const audio_parents[] = {
	"clk26m",
	"mainpll_d5_d8",
	"mainpll_d7_d8",
	"mainpll_d4_d16",
};

static const char * const aud_intbus_parents[] = {
	"clk26m",
	"mainpll_d4_d4",
	"mainpll_d7_d4",
};

static const char * const aud_engen1_parents[] = {
	"clk26m",
	"apll1_d2",
	"apll1_d4",
	"apll1_d8",
};

static const char * const aud_engen2_parents[] = {
	"clk26m",
	"apll2_d2",
	"apll2_d4",
	"apll2_d8",
};

static const char * const aud_1_parents[] = {
	"clk26m",
	"apll1_ck",
};

static const char * const aud_2_parents[] = {
	"clk26m",
	"apll2_ck",
};

static const char * const audio_h_parents[] = {
	"clk26m",
	"univpll_d7_d2",
	"apll1_ck",
	"apll2_ck",
};

static const char * const dpmaif_main_parents[] = {
	"clk26m",
	"univpll_d4_d4",
	"mainpll_d6",
	"mainpll_d4_d2",
	"univpll_d4_d2",
};

static const char * const apll_i2s_m_parents[] = {
	"aud_1_sel",
	"aud_2_sel",
};

static const struct mtk_mux mt6877_top_mtk_muxes[] = {
	/* CLK_CFG_2 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAM_SEL, "cam_sel",
			     cam_parents, 0x0030, 0x0034, 0x0038,
			     8, 4, 15, 0x0004, 9),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CCU_SEL, "ccu_sel",
			     ccu_parents, 0x0030, 0x0034, 0x0038,
			     16, 3, 23, 0x0004, 10),
	/* CLK_CFG_4 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG_SEL, "camtg_sel",
			     camtg_parents, 0x0050, 0x0054, 0x0058,
			     24, 3, 31, 0x0004, 19),
	/* CLK_CFG_5 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG2_SEL, "camtg2_sel",
			     camtg_parents, 0x0060, 0x0064, 0x0068,
			     0, 3, 7, 0x0004, 20),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG3_SEL, "camtg3_sel",
			     camtg_parents, 0x0060, 0x0064, 0x0068,
			     8, 3, 15, 0x0004, 21),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG4_SEL, "camtg4_sel",
			     camtg_parents, 0x0060, 0x0064, 0x0068,
			     16, 3, 23, 0x0004, 22),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG5_SEL, "camtg5_sel",
			     camtg_parents, 0x0060, 0x0064, 0x0068,
			     24, 3, 31, 0x0004, 23),
	/* CLK_CFG_7 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC30_1_SEL, "msdc30_1_sel",
			     msdc30_1_parents, 0x0080, 0x0084, 0x0088,
			     0, 3, 7, 0x0004, 28),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUDIO_SEL, "audio_sel",
			     audio_parents, 0x0080, 0x0084, 0x0088,
			     8, 2, 15, 0x0004, 29),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_INTBUS_SEL, "aud_intbus_sel",
			     aud_intbus_parents, 0x0080, 0x0084, 0x0088,
			     16, 2, 23, 0x0004, 30),
	/* CLK_CFG_10 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SENINF_SEL, "seninf_sel",
			     seninf_parents, 0x00b0, 0x00b4, 0x00b8,
			     8, 3, 15, 0x0008, 10),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SENINF1_SEL, "seninf1_sel",
			     seninf_parents, 0x00b0, 0x00b4, 0x00b8,
			     16, 3, 23, 0x0008, 11),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SENINF2_SEL, "seninf2_sel",
			     seninf_parents, 0x00b0, 0x00b4, 0x00b8,
			     24, 3, 31, 0x0008, 12),
	/* CLK_CFG_11 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SENINF3_SEL, "seninf3_sel",
			     seninf_parents, 0x00c0, 0x00c4, 0x00c8,
			     0, 3, 7, 0x0008, 13),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_ENGEN1_SEL, "aud_engen1_sel",
			     aud_engen1_parents, 0x00c0, 0x00c4, 0x00c8,
			     16, 2, 23, 0x0008, 15),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_ENGEN2_SEL, "aud_engen2_sel",
			     aud_engen2_parents, 0x00c0, 0x00c4, 0x00c8,
			     24, 2, 31, 0x0008, 16),
	/* CLK_CFG_12 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_1_SEL, "aud_1_sel",
			     aud_1_parents, 0x00d0, 0x00d4, 0x00d8,
			     16, 1, 23, 0x0008, 19),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_2_SEL, "aud_2_sel",
			     aud_2_parents, 0x00d0, 0x00d4, 0x00d8,
			     24, 1, 31, 0x0008, 20),
	/* CLK_CFG_13 */
	MUX_CLR_SET_UPD(CLK_TOP_DPMAIF_MAIN_SEL, "dpmaif_main_sel",
			dpmaif_main_parents, 0x00e0, 0x00e4, 0x00e8,
			8, 3, 0x0008, 22),
	/* CLK_CFG_14 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTM_SEL, "camtm_sel",
			     camtm_parents, 0x00f0, 0x00f4, 0x00f8,
			     0, 2, 7, 0x0008, 25),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUDIO_H_SEL, "audio_h_sel",
			     audio_h_parents, 0x00f0, 0x00f4, 0x00f8,
			     16, 2, 23, 0x0008, 27),
};

static const struct mtk_composite mt6877_top_composites[] = {
	MUX(CLK_TOP_APLL_I2S0_M_SEL, "apll_i2s0_m_sel", apll_i2s_m_parents, 0x0320, 16, 1),
	MUX(CLK_TOP_APLL_I2S1_M_SEL, "apll_i2s1_m_sel", apll_i2s_m_parents, 0x0320, 17, 1),
	MUX(CLK_TOP_APLL_I2S2_M_SEL, "apll_i2s2_m_sel", apll_i2s_m_parents, 0x0320, 18, 1),
	MUX(CLK_TOP_APLL_I2S3_M_SEL, "apll_i2s3_m_sel", apll_i2s_m_parents, 0x0320, 19, 1),
	MUX(CLK_TOP_APLL_I2S4_M_SEL, "apll_i2s4_m_sel", apll_i2s_m_parents, 0x0320, 20, 1),
	MUX(CLK_TOP_APLL_I2S5_M_SEL, "apll_i2s5_m_sel", apll_i2s_m_parents, 0x0320, 21, 1),
	MUX(CLK_TOP_APLL_I2S6_M_SEL, "apll_i2s6_m_sel", apll_i2s_m_parents, 0x0320, 22, 1),
	MUX(CLK_TOP_APLL_I2S7_M_SEL, "apll_i2s7_m_sel", apll_i2s_m_parents, 0x0320, 23, 1),
	MUX(CLK_TOP_APLL_I2S8_M_SEL, "apll_i2s8_m_sel", apll_i2s_m_parents, 0x0320, 24, 1),
	MUX(CLK_TOP_APLL_I2S9_M_SEL, "apll_i2s9_m_sel", apll_i2s_m_parents, 0x0320, 25, 1),
	DIV_GATE(CLK_TOP_APLL12_DIV0, "apll12_div0", "apll_i2s0_m_sel", 0x0320, 0, 0x0328, 8, 0),
	DIV_GATE(CLK_TOP_APLL12_DIV1, "apll12_div1", "apll_i2s1_m_sel", 0x0320, 1, 0x0328, 8, 8),
	DIV_GATE(CLK_TOP_APLL12_DIV2, "apll12_div2", "apll_i2s2_m_sel", 0x0320, 2, 0x0328, 8, 16),
	DIV_GATE(CLK_TOP_APLL12_DIV3, "apll12_div3", "apll_i2s3_m_sel", 0x0320, 3, 0x0328, 8, 24),
	DIV_GATE(CLK_TOP_APLL12_DIV4, "apll12_div4", "apll_i2s4_m_sel", 0x0320, 4, 0x0334, 8, 0),
	DIV_GATE(CLK_TOP_APLL12_DIVB, "apll12_divb", "apll12_div4", 0x0320, 5, 0x0334, 8, 8),
	DIV_GATE(CLK_TOP_APLL12_DIV5, "apll12_div5", "apll_i2s5_m_sel", 0x0320, 6, 0x0334, 8, 16),
	DIV_GATE(CLK_TOP_APLL12_DIV6, "apll12_div6", "apll_i2s6_m_sel", 0x0320, 7, 0x0334, 8, 24),
	DIV_GATE(CLK_TOP_APLL12_DIV7, "apll12_div7", "apll_i2s7_m_sel", 0x0320, 8, 0x0338, 8, 0),
	DIV_GATE(CLK_TOP_APLL12_DIV8, "apll12_div8", "apll_i2s8_m_sel", 0x0320, 9, 0x0338, 8, 8),
	DIV_GATE(CLK_TOP_APLL12_DIV9, "apll12_div9", "apll_i2s9_m_sel", 0x0320, 10, 0x0338, 8, 16),
};

static const struct mtk_clk_desc mt6877_topck_desc = {
	.factor_clks = mt6877_top_divs,
	.num_factor_clks = ARRAY_SIZE(mt6877_top_divs),
	.mux_clks = mt6877_top_mtk_muxes,
	.num_mux_clks = ARRAY_SIZE(mt6877_top_mtk_muxes),
	.composite_clks = mt6877_top_composites,
	.num_composite_clks = ARRAY_SIZE(mt6877_top_composites),
	.clk_lock = &mt6877_clk_lock,
	.shared_io = true,
};

static const struct mtk_gate_regs mt6877_infra0_cg_regs = {
	.set_ofs = 0x80,
	.clr_ofs = 0x84,
	.sta_ofs = 0x90,
};

static const struct mtk_gate_regs mt6877_infra1_cg_regs = {
	.set_ofs = 0x88,
	.clr_ofs = 0x8c,
	.sta_ofs = 0x94,
};

static const struct mtk_gate_regs mt6877_infra2_cg_regs = {
	.set_ofs = 0xa4,
	.clr_ofs = 0xa8,
	.sta_ofs = 0xac,
};

static const struct mtk_gate_regs mt6877_infra3_cg_regs = {
	.set_ofs = 0xc0,
	.clr_ofs = 0xc4,
	.sta_ofs = 0xc8,
};

static const struct mtk_gate mt6877_infra_clks[] = {
	GATE_MTK(CLK_INFRA_AUDIO, "infra_audio", "clk26m",
		 &mt6877_infra1_cg_regs, 25, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_AUDIO_26M, "infra_audio_26m", "clk26m",
		 &mt6877_infra2_cg_regs, 4, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_BTIF, "infra_btif", "clk26m",
		 &mt6877_infra0_cg_regs, 31, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_APDMA, "infra_apdma", "clk26m",
		 &mt6877_infra2_cg_regs, 18, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_THERM, "infra_therm", "clk26m",
		 &mt6877_infra0_cg_regs, 10, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_SPI5, "infra_spi5", "clk_spi",
		 &mt6877_infra2_cg_regs, 26, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_MSDC1, "infra_msdc1", "clk26m",
		 &mt6877_infra1_cg_regs, 4, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_MSDC1_SRC, "infra_msdc1_src", "msdc30_1_sel",
		 &mt6877_infra1_cg_regs, 16, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CCIF1_AP, "infra_ccif1_ap", "clk26m",
		 &mt6877_infra1_cg_regs, 12, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CCIF1_MD, "infra_ccif1_md", "clk26m",
		 &mt6877_infra1_cg_regs, 13, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CCIF_AP, "infra_ccif_ap", "clk26m",
		 &mt6877_infra1_cg_regs, 23, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CCIF_MD, "infra_ccif_md", "clk26m",
		 &mt6877_infra1_cg_regs, 26, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CLDMA_BCLK, "infra_cldma_bclk", "clk26m",
		 &mt6877_infra2_cg_regs, 3, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CCIF5_MD, "infra_ccif5_md", "clk26m",
		 &mt6877_infra3_cg_regs, 10, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CCIF2_AP, "infra_ccif2_ap", "clk26m",
		 &mt6877_infra3_cg_regs, 16, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CCIF2_MD, "infra_ccif2_md", "clk26m",
		 &mt6877_infra3_cg_regs, 17, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_DPMAIF_MAIN, "infra_dpmaif_main", "dpmaif_main_sel",
		 &mt6877_infra3_cg_regs, 26, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_CCIF4_MD, "infra_ccif4_md", "clk26m",
		 &mt6877_infra3_cg_regs, 29, &mtk_clk_gate_ops_setclr),
};

static const struct mtk_clk_desc mt6877_infra_desc = {
	.clks = mt6877_infra_clks,
	.num_clks = ARRAY_SIZE(mt6877_infra_clks),
};

static const struct mtk_gate_regs mt6877_aud0_cg_regs = {
	.set_ofs = 0x0,
	.clr_ofs = 0x0,
	.sta_ofs = 0x0,
};

static const struct mtk_gate_regs mt6877_aud1_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x4,
	.sta_ofs = 0x4,
};

#define GATE_AUD0(_id, _name, _parent, _shift)				\
	GATE_MTK(_id, _name, _parent, &mt6877_aud0_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_no_setclr)

#define GATE_AUD1(_id, _name, _parent, _shift)				\
	GATE_MTK(_id, _name, _parent, &mt6877_aud1_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_no_setclr)

static const struct mtk_gate mt6877_aud_clks[] = {
	/* AUD0 */
	GATE_AUD0(CLK_AUD_AFE, "aud_afe", "audio_sel", 2),
	GATE_AUD0(CLK_AUD_22M, "aud_22m", "aud_engen1_sel", 8),
	GATE_AUD0(CLK_AUD_24M, "aud_24m", "aud_engen2_sel", 9),
	GATE_AUD0(CLK_AUD_APLL2_TUNER, "aud_apll2_tuner", "aud_engen2_sel", 18),
	GATE_AUD0(CLK_AUD_APLL_TUNER, "aud_apll_tuner", "aud_engen1_sel", 19),
	GATE_AUD0(CLK_AUD_TDM, "aud_tdm", "aud_1_sel", 20),
	GATE_AUD0(CLK_AUD_ADC, "aud_adc", "audio_sel", 24),
	GATE_AUD0(CLK_AUD_DAC, "aud_dac", "audio_sel", 25),
	GATE_AUD0(CLK_AUD_DAC_PREDIS, "aud_dac_predis", "audio_sel", 26),
	GATE_AUD0(CLK_AUD_TML, "aud_tml", "audio_sel", 27),
	GATE_AUD0(CLK_AUD_NLE, "aud_nle", "audio_sel", 28),
	/* AUD1 */
	GATE_AUD1(CLK_AUD_CONNSYS_I2S_ASRC, "aud_connsys_i2s_asrc", "audio_sel", 12),
	GATE_AUD1(CLK_AUD_GENERAL1_ASRC, "aud_general1_asrc", "audio_sel", 13),
	GATE_AUD1(CLK_AUD_GENERAL2_ASRC, "aud_general2_asrc", "audio_sel", 14),
	GATE_AUD1(CLK_AUD_DAC_HIRES, "aud_dac_hires", "audio_h_sel", 15),
	GATE_AUD1(CLK_AUD_ADC_HIRES, "aud_adc_hires", "audio_h_sel", 16),
	GATE_AUD1(CLK_AUD_ADC_HIRES_TML, "aud_adc_hires_tml", "audio_h_sel", 17),
	GATE_AUD1(CLK_AUD_ADDA6_ADC, "aud_adda6_adc", "audio_sel", 20),
	GATE_AUD1(CLK_AUD_ADDA6_ADC_HIRES, "aud_adda6_adc_hires", "audio_h_sel", 21),
	GATE_AUD1(CLK_AUD_3RD_DAC, "aud_3rd_dac", "audio_sel", 28),
	GATE_AUD1(CLK_AUD_3RD_DAC_PREDIS, "aud_3rd_dac_predis", "audio_sel", 29),
	GATE_AUD1(CLK_AUD_3RD_DAC_TML, "aud_3rd_dac_tml", "audio_sel", 30),
	GATE_AUD1(CLK_AUD_3RD_DAC_HIRES, "aud_3rd_dac_hires", "audio_h_sel", 31),
};

static const struct mtk_clk_desc mt6877_aud_desc = {
	.clks = mt6877_aud_clks,
	.num_clks = ARRAY_SIZE(mt6877_aud_clks),
};

static int clk_mt6877_aud_probe(struct platform_device *pdev)
{
	int ret;

	ret = mtk_clk_simple_probe(pdev);
	if (ret)
		return ret;

	ret = devm_of_platform_populate(&pdev->dev);
	if (ret)
		mtk_clk_simple_remove(pdev);

	return ret;
}

static void clk_mt6877_aud_remove(struct platform_device *pdev)
{
	of_platform_depopulate(&pdev->dev);
	mtk_clk_simple_remove(pdev);
}

static const struct mtk_gate_regs mt6877_impn_cg_regs = {
	.set_ofs = 0xe08,
	.clr_ofs = 0xe04,
	.sta_ofs = 0xe00,
};

static const struct mtk_gate mt6877_impc_clks[] = {
	GATE_MTK(CLK_IMPC_I2C10, "impc_i2c10", "clk_i2c",
		 &mt6877_impn_cg_regs, 0, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_IMPC_I2C11, "impc_i2c11", "clk_i2c",
		 &mt6877_impn_cg_regs, 1, &mtk_clk_gate_ops_setclr),
};

static const struct mtk_clk_desc mt6877_impc_desc = {
	.clks = mt6877_impc_clks,
	.num_clks = ARRAY_SIZE(mt6877_impc_clks),
};

static const struct mtk_gate mt6877_impe_clks[] = {
	GATE_MTK(CLK_IMPE_I2C3, "impe_i2c3", "clk_i2c",
		 &mt6877_impn_cg_regs, 0, &mtk_clk_gate_ops_setclr),
};

static const struct mtk_clk_desc mt6877_impe_desc = {
	.clks = mt6877_impe_clks,
	.num_clks = ARRAY_SIZE(mt6877_impe_clks),
};

static const struct mtk_gate mt6877_impn_clks[] = {
	GATE_MTK(CLK_IMPN_I2C6, "impn_i2c6", "clk_i2c",
		 &mt6877_impn_cg_regs, 0, &mtk_clk_gate_ops_setclr),
};

static const struct mtk_clk_desc mt6877_impn_desc = {
	.clks = mt6877_impn_clks,
	.num_clks = ARRAY_SIZE(mt6877_impn_clks),
};

static const struct mtk_gate mt6877_imps_clks[] = {
	GATE_MTK(CLK_IMPS_I2C5, "imps_i2c5", "clk_i2c",
		 &mt6877_impn_cg_regs, 0, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_IMPS_I2C7, "imps_i2c7", "clk_i2c",
		 &mt6877_impn_cg_regs, 1, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_IMPS_I2C8, "imps_i2c8", "clk_i2c",
		 &mt6877_impn_cg_regs, 2, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_IMPS_I2C9, "imps_i2c9", "clk_i2c",
		 &mt6877_impn_cg_regs, 3, &mtk_clk_gate_ops_setclr),
};

static const struct mtk_clk_desc mt6877_imps_desc = {
	.clks = mt6877_imps_clks,
	.num_clks = ARRAY_SIZE(mt6877_imps_clks),
};

static const struct mtk_gate mt6877_impws_clks[] = {
	GATE_MTK(CLK_IMPWS_I2C1, "impws_i2c1", "clk_i2c",
		 &mt6877_impn_cg_regs, 0, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_IMPWS_I2C2, "impws_i2c2", "clk_i2c",
		 &mt6877_impn_cg_regs, 1, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_IMPWS_I2C4, "impws_i2c4", "clk_i2c",
		 &mt6877_impn_cg_regs, 2, &mtk_clk_gate_ops_setclr),
};

static const struct mtk_clk_desc mt6877_impws_desc = {
	.clks = mt6877_impws_clks,
	.num_clks = ARRAY_SIZE(mt6877_impws_clks),
};

static const struct mtk_gate_regs mt6877_cam_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define GATE_CAM(_id, _name, _shift)					\
	GATE_MTK(_id, _name, "cam_sel", &mt6877_cam_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt6877_cam_m_clks[] = {
	GATE_CAM(CLK_CAM_M_LARB13, "cam_m_larb13", 0),
	GATE_CAM(CLK_CAM_M_LARB14, "cam_m_larb14", 2),
	GATE_CAM(CLK_CAM_M_CAM, "cam_m_cam", 6),
	GATE_CAM(CLK_CAM_M_CAMTG, "cam_m_camtg", 7),
	GATE_CAM(CLK_CAM_M_SENINF, "cam_m_seninf", 8),
	GATE_CAM(CLK_CAM_M_CAMSV0, "cam_m_camsv0", 9),
	GATE_CAM(CLK_CAM_M_CAMSV1, "cam_m_camsv1", 10),
	GATE_CAM(CLK_CAM_M_CAMSV2, "cam_m_camsv2", 11),
	GATE_CAM(CLK_CAM_M_CAMSV3, "cam_m_camsv3", 12),
	GATE_CAM(CLK_CAM_M_CCU0, "cam_m_ccu0", 13),
	GATE_CAM(CLK_CAM_M_CCU1, "cam_m_ccu1", 14),
	GATE_CAM(CLK_CAM_M_MRAW0, "cam_m_mraw0", 15),
	GATE_CAM(CLK_CAM_M_CCU_GALS, "cam_m_ccu_gals", 18),
	GATE_CAM(CLK_CAM_M_CAM2MM_GALS, "cam_m_cam2mm_gals", 19),
	GATE_CAM(CLK_CAM_M_CAMSV4, "cam_m_camsv4", 20),
	GATE_CAM(CLK_CAM_M_PDA, "cam_m_pda", 21),
};

static const struct mtk_clk_desc mt6877_cam_m_desc = {
	.clks = mt6877_cam_m_clks,
	.num_clks = ARRAY_SIZE(mt6877_cam_m_clks),
	.need_runtime_pm = true,
};

static const struct mtk_gate mt6877_cam_ra_clks[] = {
	GATE_CAM(CLK_CAM_RA_LARBX, "cam_ra_larbx", 0),
	GATE_CAM(CLK_CAM_RA_CAM, "cam_ra_cam", 1),
	GATE_CAM(CLK_CAM_RA_CAMTG, "cam_ra_camtg", 2),
};

static const struct mtk_clk_desc mt6877_cam_ra_desc = {
	.clks = mt6877_cam_ra_clks,
	.num_clks = ARRAY_SIZE(mt6877_cam_ra_clks),
	.need_runtime_pm = true,
};

static const struct mtk_gate mt6877_cam_rb_clks[] = {
	GATE_CAM(CLK_CAM_RB_LARBX, "cam_rb_larbx", 0),
	GATE_CAM(CLK_CAM_RB_CAM, "cam_rb_cam", 1),
	GATE_CAM(CLK_CAM_RB_CAMTG, "cam_rb_camtg", 2),
};

static const struct mtk_clk_desc mt6877_cam_rb_desc = {
	.clks = mt6877_cam_rb_clks,
	.num_clks = ARRAY_SIZE(mt6877_cam_rb_clks),
	.need_runtime_pm = true,
};

static const struct of_device_id of_match_clk_mt6877_simple[] = {
	{ .compatible = "mediatek,mt6877-mcusys", .data = &mt6877_mcu_desc },
	{ .compatible = "mediatek,mt6877-topckgen", .data = &mt6877_topck_desc },
	{ .compatible = "mediatek,mt6877-infracfg-ao", .data = &mt6877_infra_desc },
	{ .compatible = "mediatek,mt6877-imp-iic-wrap-c", .data = &mt6877_impc_desc },
	{ .compatible = "mediatek,mt6877-imp-iic-wrap-e", .data = &mt6877_impe_desc },
	{ .compatible = "mediatek,mt6877-imp-iic-wrap-n", .data = &mt6877_impn_desc },
	{ .compatible = "mediatek,mt6877-imp-iic-wrap-s", .data = &mt6877_imps_desc },
	{ .compatible = "mediatek,mt6877-imp-iic-wrap-ws", .data = &mt6877_impws_desc },
	{ .compatible = "mediatek,mt6877-camsys-main", .data = &mt6877_cam_m_desc },
	{ .compatible = "mediatek,mt6877-camsys-rawa", .data = &mt6877_cam_ra_desc },
	{ .compatible = "mediatek,mt6877-camsys-rawb", .data = &mt6877_cam_rb_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6877_simple);

static struct platform_driver clk_mt6877_simple_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6877-simple",
		.of_match_table = of_match_clk_mt6877_simple,
	},
};

static const struct of_device_id of_match_clk_mt6877_aud[] = {
	{ .compatible = "mediatek,mt6877-audsys", .data = &mt6877_aud_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6877_aud);

static struct platform_driver clk_mt6877_aud_drv = {
	.probe = clk_mt6877_aud_probe,
	.remove = clk_mt6877_aud_remove,
	.driver = {
		.name = "clk-mt6877-aud",
		.of_match_table = of_match_clk_mt6877_aud,
	},
};

static const struct of_device_id of_match_clk_mt6877_gpu_pll[] = {
	{ .compatible = "mediatek,mt6877-gpu-pll-ctrl" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6877_gpu_pll);

static struct platform_driver clk_mt6877_gpu_pll_drv = {
	.probe = clk_mt6877_gpu_pll_probe,
	.driver = {
		.name = "clk-mt6877-gpu-pll",
		.of_match_table = of_match_clk_mt6877_gpu_pll,
	},
};

static struct platform_driver * const clk_mt6877_drivers[] = {
	&clk_mt6877_apmixed_drv,
	&clk_mt6877_simple_drv,
	&clk_mt6877_aud_drv,
	&clk_mt6877_gpu_pll_drv,
};

static int __init clk_mt6877_init(void)
{
	return platform_register_drivers(clk_mt6877_drivers,
					 ARRAY_SIZE(clk_mt6877_drivers));
}
subsys_initcall(clk_mt6877_init);

static void __exit clk_mt6877_exit(void)
{
	platform_unregister_drivers(clk_mt6877_drivers,
				    ARRAY_SIZE(clk_mt6877_drivers));
}
module_exit(clk_mt6877_exit);

MODULE_DESCRIPTION("MediaTek MT6877 clock drivers");
MODULE_LICENSE("GPL");

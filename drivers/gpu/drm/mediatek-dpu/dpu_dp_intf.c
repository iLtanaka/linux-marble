// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 DP_INTF0 timing generator and TVDPLL/MUX_DP clock control
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/regmap.h>

#include <drm/drm_modes.h>

#include "dpu.h"

/* DP_INTF0 registers (dispsys0 + 0xb000) */
#define DP_INTF_EN			0x0000
#define  DP_INTF_EN_BIT			BIT(0)
#define DP_INTF_RST			0x0004
#define  DP_INTF_RST_BIT		BIT(0)
#define DP_INTF_INTEN			0x0008
#define  DP_INTF_INT_VSYNC		BIT(0)
#define  DP_INTF_INT_VDE		BIT(1)
#define  DP_INTF_INT_UNDERFLOW		BIT(2)
#define DP_INTF_INTSTA			0x000C
#define DP_INTF_SIZE			0x0018
#define DP_INTF_TGEN_HWIDTH		0x0020
#define DP_INTF_TGEN_HPORCH		0x0024
#define DP_INTF_TGEN_VWIDTH		0x0028
#define DP_INTF_TGEN_VPORCH		0x002C
#define DP_INTF_BG_HCNTL		0x0030
#define DP_INTF_BG_VCNTL		0x0034
#define DP_INTF_BUF_CON0		0x0210
#define  DP_INTF_BUF_EN			BIT(0)
#define  DP_INTF_BUF_UF_NO_BLOCK	BIT(4)
#define DP_INTF_BUF_RW_TIMES		0x0220
#define DP_INTF_SW_NP_SEL		0x0250

/* topckgen@10000000: CLK_TOP_DP_SEL in CLK_CFG_7 */
#define TOPCK_CLK_CFG_UPDATE		0x0004
#define  TOP_MUX_DP_UPDATE		BIT(28)
#define TOPCK_CLK_CFG_7			0x0080
#define TOPCK_CLK_CFG_7_SET		0x0084
#define TOPCK_CLK_CFG_7_CLR		0x0088
#define  TOP_MUX_DP_SEL_MASK		GENMASK(1, 0)
#define  TOP_MUX_DP_PDN			BIT(7)
/* Parents: 0 = 26M, 1 = tvdpll_d4, 2 = tvdpll_d8, 3 = tvdpll_d16 */
#define  TOP_MUX_DP_TVDPLL_D4		1
#define  TOP_MUX_DP_TVDPLL_D8		2
#define  TOP_MUX_DP_TVDPLL_D16		3

/* apmixedsys@1000c000: TVDPLL */
#define APMIXED_TVDPLL_CON0		0x0248
#define  TVDPLL_CON0_EN			BIT(0)
#define APMIXED_TVDPLL_CON1		0x024C
#define  TVDPLL_CON1_PCW_CHG		BIT(31)
#define APMIXED_TVDPLL_CON3		0x0254
#define  TVDPLL_CON3_PWR_ON		BIT(0)
#define  TVDPLL_CON3_ISO_EN		BIT(1)

/* hwv@10320000: TVDPLL hardware voter (bit 3) */
#define HWV_PLL_SET			0x0190
#define HWV_PLL_CLR			0x0194
#define HWV_PLL_DONE			0x140C
#define  HWV_TVDPLL_BIT			BIT(3)

static void dpu_tvdpll_hwv_vote(struct dpu *dpu, bool enable)
{
	u32 val = 0;

	if (!dpu->hwv)
		return;

	regmap_read_poll_timeout(dpu->hwv, HWV_PLL_DONE, val,
				 val & HWV_TVDPLL_BIT, 10, 5000);
	regmap_read(dpu->hwv, enable ? HWV_PLL_SET : HWV_PLL_CLR, &val);
	regmap_write(dpu->hwv, enable ? HWV_PLL_SET : HWV_PLL_CLR,
		     HWV_TVDPLL_BIT);
	regmap_read_poll_timeout(dpu->hwv, HWV_PLL_DONE, val,
				 val & HWV_TVDPLL_BIT, 10, 5000);
}

void dpu_dp_intf_clk_enable(struct dpu *dpu, const struct drm_display_mode *mode)
{
	u64 pclk_hz = (u64)mode->clock * 1000ULL;
	u64 dp_clk_hz = pclk_hz / 4; /* DP_INTF0 runs 4 pixels per clock (1T4P) */
	u32 mux_sel, mux_div;
	u64 pll_out_hz, vco_hz, pcw;
	unsigned int postdiv_exp;
	u32 con1;

	if (dp_clk_hz < 37500000ULL) {
		mux_sel = TOP_MUX_DP_TVDPLL_D16;
		mux_div = 16;
	} else if (dp_clk_hz < 75000000ULL) {
		mux_sel = TOP_MUX_DP_TVDPLL_D8;
		mux_div = 8;
	} else {
		mux_sel = TOP_MUX_DP_TVDPLL_D4;
		mux_div = 4;
	}

	pll_out_hz = dp_clk_hz * mux_div;

	/* Place VCO inside TVDPLL lock range (1.5 - 3.0 GHz). */
	for (postdiv_exp = 0; postdiv_exp < 4; postdiv_exp++) {
		vco_hz = pll_out_hz << postdiv_exp;
		if (vco_hz >= 1500000000ULL)
			break;
	}
	vco_hz = pll_out_hz << postdiv_exp;
	pcw = div_u64(vco_hz << 14, 26000000ULL);
	con1 = TVDPLL_CON1_PCW_CHG | (postdiv_exp << 24) | (u32)(pcw & 0x3fffff);

	/* Vote TVDPLL on via HWV, then program CON1 and ensure CON0 is enabled. */
	dpu_tvdpll_hwv_vote(dpu, true);

	if (dpu->apmixedsys) {
		regmap_update_bits(dpu->apmixedsys, APMIXED_TVDPLL_CON3,
				   TVDPLL_CON3_PWR_ON, TVDPLL_CON3_PWR_ON);
		udelay(2);
		regmap_update_bits(dpu->apmixedsys, APMIXED_TVDPLL_CON3,
				   TVDPLL_CON3_ISO_EN, 0);
		udelay(2);
		regmap_write(dpu->apmixedsys, APMIXED_TVDPLL_CON1, con1);
		regmap_update_bits(dpu->apmixedsys, APMIXED_TVDPLL_CON0,
				   TVDPLL_CON0_EN, TVDPLL_CON0_EN);
		udelay(30);
	}

	if (dpu->topckgen) {
		regmap_write(dpu->topckgen, TOPCK_CLK_CFG_7_CLR,
			     TOP_MUX_DP_PDN | TOP_MUX_DP_SEL_MASK);
		regmap_write(dpu->topckgen, TOPCK_CLK_CFG_7_SET, mux_sel);
		regmap_write(dpu->topckgen, TOPCK_CLK_CFG_UPDATE,
			     TOP_MUX_DP_UPDATE);
	}

	dev_info(dpu->drm.dev,
		 "DP clock: pclk=%u kHz dp_clk=%llu Hz mux_div=%u con1=0x%08x\n",
		 mode->clock, dp_clk_hz, mux_div, con1);
}

void dpu_dp_intf_clk_disable(struct dpu *dpu)
{
	if (dpu->topckgen) {
		regmap_write(dpu->topckgen, TOPCK_CLK_CFG_7_SET, TOP_MUX_DP_PDN);
		regmap_write(dpu->topckgen, TOPCK_CLK_CFG_UPDATE,
			     TOP_MUX_DP_UPDATE);
	}

	dpu_tvdpll_hwv_vote(dpu, false);
}

void dpu_dp_intf_config(struct dpu *dpu, const struct drm_display_mode *mode)
{
	void __iomem *base = dpu->dp_intf;
	u32 hactive = mode->hdisplay;
	u32 vactive = mode->vdisplay;
	u32 hfp = (mode->hsync_start - mode->hdisplay) / 4;
	u32 hpw = (mode->hsync_end - mode->hsync_start) / 4;
	u32 hbp = (mode->htotal - mode->hsync_end) / 4;
	u32 vfp = mode->vsync_start - mode->vdisplay;
	u32 vpw = mode->vsync_end - mode->vsync_start;
	u32 vbp = mode->vtotal - mode->vsync_end;
	u32 rw_times = DIV_ROUND_UP(hactive, 4) * vactive;

	writel((vactive << 16) | hactive, base + DP_INTF_SIZE);
	writel(hpw, base + DP_INTF_TGEN_HWIDTH);
	writel((hfp << 16) | hbp, base + DP_INTF_TGEN_HPORCH);
	writel(vpw, base + DP_INTF_TGEN_VWIDTH);
	writel((vfp << 16) | vbp, base + DP_INTF_TGEN_VPORCH);
	writel(0, base + DP_INTF_BG_HCNTL);
	writel(0, base + DP_INTF_BG_VCNTL);
	writel(rw_times, base + DP_INTF_BUF_RW_TIMES);
	writel(readl(base + DP_INTF_BUF_CON0) | DP_INTF_BUF_EN |
	       DP_INTF_BUF_UF_NO_BLOCK, base + DP_INTF_BUF_CON0);
	writel(dpu->dp_dual ? 1 : 0, base + DP_INTF_SW_NP_SEL);
}

void dpu_dp_intf_start(struct dpu *dpu)
{
	void __iomem *base = dpu->dp_intf;

	writel(readl(base + DP_INTF_INTSTA) & ~0xfU, base + DP_INTF_INTSTA);
	writel(readl(base + DP_INTF_RST) | DP_INTF_RST_BIT, base + DP_INTF_RST);
	writel(readl(base + DP_INTF_RST) & ~DP_INTF_RST_BIT, base + DP_INTF_RST);
	writel(DP_INTF_INT_VSYNC | DP_INTF_INT_UNDERFLOW, base + DP_INTF_INTEN);
	writel(DP_INTF_EN_BIT, base + DP_INTF_EN);
}

void dpu_dp_intf_stop(struct dpu *dpu)
{
	void __iomem *base = dpu->dp_intf;

	writel(0, base + DP_INTF_INTEN);
	writel(0, base + DP_INTF_INTSTA);
	writel(0, base + DP_INTF_EN);
}

u32 dpu_dp_intf_irq_status(struct dpu *dpu)
{
	void __iomem *base = dpu->dp_intf;
	u32 status = readl(base + DP_INTF_INTSTA) & 0xfU;

	if (status)
		writel(readl(base + DP_INTF_INTSTA) & ~status,
		       base + DP_INTF_INTSTA);
	return status & readl(base + DP_INTF_INTEN);
}

bool dpu_dp_intf_vsync(u32 status)
{
	return !!(status & DP_INTF_INT_VSYNC);
}

bool dpu_dp_intf_underflow(u32 status)
{
	return !!(status & DP_INTF_INT_UNDERFLOW);
}

void dpu_dp_intf_mask_underflow(struct dpu *dpu)
{
	void __iomem *base = dpu->dp_intf;

	writel(readl(base + DP_INTF_INTEN) & ~DP_INTF_INT_UNDERFLOW,
	       base + DP_INTF_INTEN);
}

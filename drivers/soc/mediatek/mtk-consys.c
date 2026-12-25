// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek connectivity subsystem power control
 *
 * The connectivity subsystem holds the Wi-Fi, Bluetooth and GNSS cores
 * behind a shared infrastructure, conninfra, and talks to a separate radio
 * die. On MT6897 the secure world owns the low-level power-on through SiP
 * calls. On MT6877 Linux drives the conninfra registers, EMI remapping and
 * MT6635 A-die SPI setup directly. This driver supplies the rails, the pins
 * and the power domain around that sequence, and powers conninfra for the
 * radios' own drivers, which are its children.
 */

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#define MTK_SIP_KERNEL_CCCI_CONTROL	MTK_SIP_SMC_CMD(0x505)
#define CCCI_SMC_MD_FLIGHT_MODE_SET	7

#define MTK_SIP_KERNEL_CONNSYS_CONTROL	MTK_SIP_SMC_CMD(0x534)

enum mtk_consys_op {
	CONSYS_INIT_ATF_DATA = 0,
	CONSYS_POLLING_CHIPID = 10,
	CONSYS_D_DIE_CFG = 11,
	CONSYS_SPI_MASTER_CFG = 12,
	CONSYS_A_DIE_CFG = 13,
	CONSYS_AFE_SW_PATCH = 14,
	CONSYS_AFE_WBG_CAL = 15,
	CONSYS_SUBSYS_PLL_INITIAL = 16,
	CONSYS_LOW_POWER_SETTING = 17,
	CONSYS_CONNINFRA_WAKEUP = 18,
	CONSYS_CONNINFRA_SLEEP = 19,
	CONSYS_SUBSYS_STATUS_UPDATE = 24,
	CONSYS_EMI_SET_REMAPPING_REG = 70,
};

/* How the radio die gets its clock, as the secure world numbers it */
enum mtk_consys_clock_type {
	CONSYS_CLOCK_26M_CO = 0,
	CONSYS_CLOCK_52M_CO = 1,
	CONSYS_CLOCK_26M_TCXO = 2,
	CONSYS_CLOCK_52M_TCXO = 3,
};

/* MT6877 conninfra offsets inside 0x18000000..0x1807ffff */
#define MT6877_RGU_BASE			0x00000
#define MT6877_CFG_BASE			0x01000
#define MT6877_THERM_BASE		0x02000
#define MT6877_AFE_BASE			0x03000
#define MT6877_SPI_MST_BASE		0x04000
#define MT6877_WT_SLP_BASE		0x05000
#define MT6877_CLKGEN_ON_BASE		0x09000
#define MT6877_BUS_CR_BASE		0x0e000
#define MT6877_DBG_AO_BASE		0x0f000
#define MT6877_BCRM_ON_BASE		0x2e000
#define MT6877_SYSRAM_BASE		0x50000
#define MT6877_SYSRAM_SIZE		0x04000
#define MT6877_SYSRAM_SW_BASE		0x52800
#define MT6877_HOST_CSR_BASE		0x60000
#define MT6877_SEMA_BASE		0x70000

#define MT6877_CONSYS_HW_VER		0x02060002
#define MT6877_ADIE_CHIP_MASK		GENMASK(31, 16)
#define MT6877_ADIE_CHIP_MT6635		0x66350000
#define MT6877_ADIE_MT6635_E1		0x66358a00
#define MT6877_ADIE_MT6635_E2_MASK	0x66358a11

#define MT6877_SEMA_SPI			12
#define MT6877_SEMA_SUBSYS_STA		23
#define MT6877_SEMA_GET_OFFS(n)		(MT6877_SEMA_BASE + 0x2000 + (n) * 4)
#define MT6877_SEMA_REL_OFFS(n)		(MT6877_SEMA_BASE + 0x2200 + (n) * 4)

/* SYS_SPI_TOP (subsys 5) on CONN_RF_SPI_MST_REG */
#define MT6877_SPI_STA			(MT6877_SPI_MST_BASE + 0x00)
#define MT6877_SPI_TOP_BUSY		BIT(5)
#define MT6877_SPI_FM_CTRL		(MT6877_SPI_MST_BASE + 0x0c)
#define MT6877_SPI_TOP_ADDR		(MT6877_SPI_MST_BASE + 0x50)
#define MT6877_SPI_TOP_WDATA		(MT6877_SPI_MST_BASE + 0x54)
#define MT6877_SPI_TOP_RDATA		(MT6877_SPI_MST_BASE + 0x58)
#define MT6877_SPI_TOP_WRITE_CMD	0xa000
#define MT6877_SPI_TOP_READ_CMD		0xb000

/* SPM registers used to enable the 26 MHz DCXO RF clock (srclken_o1) */
#define MT6877_SPM_POWERON_CONFIG_EN	0x000
#define MT6877_SPM_POWERON_CONFIG_KEY	0x0b160001
#define MT6877_SPM_POWER_ON_VAL1	0x008
#define MT6877_SPM_SRCLKEN_O1		BIT(15)

static const char * const mt6897_consys_radio_supplies[] = {
	"vant18", "vcn33-1", "vcn33-2",
};

static const char * const mt6877_consys_radio_supplies[] = {
	"vcn33-1",
};

struct mtk_consys;

struct mtk_consys_soc_data {
	const char *vrf_supply;
	const char * const *radio_supplies;
	unsigned int num_radio_supplies;
	int (*probe)(struct mtk_consys *consys, struct platform_device *pdev);
	int (*conninfra_on)(struct mtk_consys *consys,
			    enum mtk_consys_radio radio);
	void (*conninfra_off)(struct mtk_consys *consys);
	int (*conninfra_update)(struct mtk_consys *consys,
				enum mtk_consys_radio radio, bool on);
};

struct mtk_consys {
	struct device *dev;
	const struct mtk_consys_soc_data *data;
	struct regulator *vrf_io18;
	struct regulator *vcn13;
	struct regulator *vcn33_2;
	struct regulator_bulk_data *radio_supplies;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_default;
	struct pinctrl_state *pins_sleep;
	struct pinctrl_state *pins_adie_strap;
	enum mtk_consys_clock_type clock_type;
	bool secure_world_ready;
	/* Direct MMIO and EMI state for platforms without SiP conninfra */
	void __iomem *base;
	void __iomem *toprgu_conn;
	void __iomem *srclken_rc;
	struct regmap *spm;
	void __iomem *emi_base;
	phys_addr_t emi_phys;
	resource_size_t emi_size;
	u32 adie_id;
	bool rc_mode;
	/* The radios that are powered, one bit per enum mtk_consys_radio */
	unsigned int status;
	/* Serialises power changes */
	struct mutex lock;
};

static struct platform_driver mtk_consys_driver;

static u32 mtk_consys_rr(struct mtk_consys *consys, u32 offs)
{
	return readl(consys->base + offs);
}

static void mtk_consys_wr(struct mtk_consys *consys, u32 offs, u32 val)
{
	writel(val, consys->base + offs);
}

static void mtk_consys_rmw(struct mtk_consys *consys, u32 offs,
			   u32 mask, u32 val)
{
	u32 v = readl(consys->base + offs);

	v = (v & ~mask) | (val & mask);
	writel(v, consys->base + offs);
}

static long mtk_consys_call(struct mtk_consys *consys, enum mtk_consys_op op,
			    unsigned long arg1, unsigned long arg2,
			    unsigned long *ret1)
{
	struct arm_smccc_res res;
	long ret;

	arm_smccc_smc(MTK_SIP_KERNEL_CONNSYS_CONTROL, op, arg1, arg2, 0, 0, 0,
		      0, &res);
	ret = (int)res.a0;
	if (ret)
		dev_err(consys->dev, "secure call %d failed: %ld\n", op, ret);
	if (ret1)
		*ret1 = res.a1;

	return ret;
}

static int mt6897_consys_conninfra_on(struct mtk_consys *consys,
				      enum mtk_consys_radio radio)
{
	unsigned int next = BIT(radio);
	unsigned long adie;
	long ret;

	/* MediaTek's driver goes on whatever this first call returns */
	if (!consys->secure_world_ready) {
		mtk_consys_call(consys, CONSYS_INIT_ATF_DATA, 0,
				consys->clock_type, NULL);
		consys->secure_world_ready = true;
	}

	ret = regulator_enable(consys->vrf_io18);
	if (ret)
		return ret;

	ret = regulator_enable(consys->vcn13);
	if (ret)
		goto err_vrf_io18;

	ret = pinctrl_select_state(consys->pinctrl, consys->pins_default);
	if (ret)
		goto err_vcn13;

	ret = pm_runtime_resume_and_get(consys->dev);
	if (ret)
		goto err_pins;

	if (mtk_consys_call(consys, CONSYS_POLLING_CHIPID, 0, 0, NULL) ||
	    mtk_consys_call(consys, CONSYS_EMI_SET_REMAPPING_REG, 0, 0, NULL) ||
	    mtk_consys_call(consys, CONSYS_D_DIE_CFG, 0, 0, NULL) ||
	    mtk_consys_call(consys, CONSYS_SPI_MASTER_CFG, 0, next, NULL) ||
	    mtk_consys_call(consys, CONSYS_A_DIE_CFG, 0, next, &adie)) {
		ret = -EIO;
		goto err_pm;
	}

	dev_dbg(consys->dev, "A-die version %#lx\n", adie);

	/* The rest of the sequence goes on after a failed step, as MediaTek's */
	mtk_consys_call(consys, CONSYS_AFE_SW_PATCH, 0, 0, NULL);
	mtk_consys_call(consys, CONSYS_AFE_WBG_CAL, 0, 0, NULL);
	mtk_consys_call(consys, CONSYS_SUBSYS_PLL_INITIAL, 0, 0, NULL);
	mtk_consys_call(consys, CONSYS_SUBSYS_STATUS_UPDATE, 1, radio, NULL);
	mtk_consys_call(consys, CONSYS_LOW_POWER_SETTING, 0, next, NULL);

	ret = regulator_bulk_enable(consys->data->num_radio_supplies,
				    consys->radio_supplies);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_put_sync(consys->dev);
err_pins:
	pinctrl_select_state(consys->pinctrl, consys->pins_sleep);
err_vcn13:
	regulator_disable(consys->vcn13);
err_vrf_io18:
	regulator_disable(consys->vrf_io18);

	return ret;
}

static void mt6897_consys_conninfra_off(struct mtk_consys *consys)
{
	regulator_bulk_disable(consys->data->num_radio_supplies,
			       consys->radio_supplies);
	pm_runtime_put_sync(consys->dev);
	pinctrl_select_state(consys->pinctrl, consys->pins_sleep);
	regulator_disable(consys->vcn13);
	regulator_disable(consys->vrf_io18);
}

/* Moves a running conninfra from one set of radios to another */
static int mt6897_consys_conninfra_update(struct mtk_consys *consys,
					  enum mtk_consys_radio radio, bool on)
{
	unsigned int curr = consys->status;
	unsigned int next = on ? curr | BIT(radio) : curr & ~BIT(radio);

	if (mtk_consys_call(consys, CONSYS_CONNINFRA_WAKEUP, 0, 0, NULL))
		return -EIO;

	if (on)
		mtk_consys_call(consys, CONSYS_A_DIE_CFG, curr, next, NULL);
	mtk_consys_call(consys, CONSYS_SUBSYS_STATUS_UPDATE, on, radio, NULL);
	mtk_consys_call(consys, CONSYS_SPI_MASTER_CFG, curr, next, NULL);
	mtk_consys_call(consys, CONSYS_LOW_POWER_SETTING, curr, next, NULL);
	mtk_consys_call(consys, CONSYS_CONNINFRA_SLEEP, 0, 0, NULL);

	return 0;
}

/* MT6877 direct-MMIO conninfra and MT6635 A-die helpers */

static int mt6877_sema_acquire(struct mtk_consys *consys, unsigned int idx)
{
	u32 val;

	return readl_poll_timeout_atomic(consys->base + MT6877_SEMA_GET_OFFS(idx),
					 val, val & BIT(0), 1, 1000);
}

static void mt6877_sema_release(struct mtk_consys *consys, unsigned int idx)
{
	mtk_consys_wr(consys, MT6877_SEMA_REL_OFFS(idx), BIT(0));
}

static int mt6877_adie_top_ck_en(struct mtk_consys *consys, bool enable)
{
	u32 val;

	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x120, BIT(0),
		       enable ? BIT(0) : 0);

	return readl_poll_timeout_atomic(consys->base + MT6877_WT_SLP_BASE + 0x120,
					 val, !(val & BIT(1)), 5, 1000);
}

static int mt6877_spi_top_read_nolock(struct mtk_consys *consys, u32 addr,
				      u32 *val)
{
	u32 sta;
	int ret;

	ret = readl_poll_timeout_atomic(consys->base + MT6877_SPI_STA, sta,
					!(sta & MT6877_SPI_TOP_BUSY), 50, 5000);
	if (ret)
		return ret;

	mtk_consys_wr(consys, MT6877_SPI_TOP_ADDR,
		      MT6877_SPI_TOP_READ_CMD | addr);
	mtk_consys_wr(consys, MT6877_SPI_TOP_WDATA, 0);

	ret = readl_poll_timeout_atomic(consys->base + MT6877_SPI_STA, sta,
					!(sta & MT6877_SPI_TOP_BUSY), 50, 5000);
	if (ret)
		return ret;

	*val = mtk_consys_rr(consys, MT6877_SPI_TOP_RDATA);
	return 0;
}

static int mt6877_spi_top_write_nolock(struct mtk_consys *consys, u32 addr,
				       u32 val)
{
	u32 sta;
	int ret;

	ret = readl_poll_timeout_atomic(consys->base + MT6877_SPI_STA, sta,
					!(sta & MT6877_SPI_TOP_BUSY), 50, 5000);
	if (ret)
		return ret;

	mtk_consys_wr(consys, MT6877_SPI_TOP_ADDR,
		      MT6877_SPI_TOP_WRITE_CMD | addr);
	mtk_consys_wr(consys, MT6877_SPI_TOP_WDATA, val);

	return readl_poll_timeout_atomic(consys->base + MT6877_SPI_STA, sta,
					 !(sta & MT6877_SPI_TOP_BUSY), 50, 5000);
}

static int mt6877_spi_top_write(struct mtk_consys *consys, u32 addr, u32 val)
{
	int ret;

	ret = mt6877_sema_acquire(consys, MT6877_SEMA_SPI);
	if (ret)
		return ret;

	ret = mt6877_spi_top_write_nolock(consys, addr, val);
	mt6877_sema_release(consys, MT6877_SEMA_SPI);
	return ret;
}

static int mt6877_polling_chipid(struct mtk_consys *consys)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(consys->base + MT6877_CFG_BASE, val,
				 val == MT6877_CONSYS_HW_VER, 1000, 10000);
	if (ret) {
		dev_err(consys->dev, "conninfra chipid mismatch: %#010x\n", val);
		return ret;
	}

	return 0;
}

static int mt6877_conninfra_wakeup(struct mtk_consys *consys)
{
	mtk_consys_wr(consys, MT6877_HOST_CSR_BASE + 0x1a0, BIT(0));
	return mt6877_polling_chipid(consys);
}

static void mt6877_conninfra_sleep(struct mtk_consys *consys)
{
	mtk_consys_wr(consys, MT6877_HOST_CSR_BASE + 0x1a0, 0);
}

static void mt6877_emi_set_remapping_reg(struct mtk_consys *consys)
{
	u32 remap = consys->emi_phys >> 16;

	mtk_consys_rmw(consys, MT6877_HOST_CSR_BASE + 0x1c4,
		       GENMASK(19, 0), remap);
	mtk_consys_rmw(consys, MT6877_HOST_CSR_BASE + 0x1d4,
		       GENMASK(19, 0), 0x1000);
	mtk_consys_rmw(consys, MT6877_HOST_CSR_BASE + 0x1d8,
		       GENMASK(19, 0), 0x1000);
	mtk_consys_rmw(consys, MT6877_HOST_CSR_BASE + 0x1dc,
		       GENMASK(19, 0), 0x1000);
}

static void mt6877_d_die_cfg(struct mtk_consys *consys)
{
	u32 ddie_efuse;

	memset_io(consys->base + MT6877_SYSRAM_BASE, 0, MT6877_SYSRAM_SIZE);

	mtk_consys_wr(consys, MT6877_BUS_CR_BASE + 0x360, 0x04000000);
	mtk_consys_wr(consys, MT6877_BUS_CR_BASE + 0x364, 0x43ffffff);

	ddie_efuse = mtk_consys_rr(consys, MT6877_CFG_BASE + 0x20);
	mtk_consys_wr(consys, MT6877_SYSRAM_SW_BASE + 0x20, ddie_efuse);

	mtk_consys_wr(consys, MT6877_RGU_BASE + 0x50, 0);
	mtk_consys_wr(consys, MT6877_RGU_BASE + 0x54, 1);
	mtk_consys_wr(consys, MT6877_RGU_BASE + 0x70, 0);
	mtk_consys_wr(consys, MT6877_RGU_BASE + 0x74, 1);

	mtk_consys_wr(consys, MT6877_SYSRAM_SW_BASE + 0x38, 3);
}

static void mt6877_spi_master_cfg(struct mtk_consys *consys, unsigned int next)
{
	bool bt_only = next <= BIT(MTK_CONSYS_BT);

	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x70, GENMASK(11, 0), 0xa04);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x70, GENMASK(27, 16), 0xaf4 << 16);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x74, GENMASK(11, 0), 0x090);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x74, GENMASK(27, 16), 0x0a0 << 16);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x78, GENMASK(11, 0), 0x08c);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x78, GENMASK(27, 16), 0x09c << 16);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x7c, GENMASK(11, 0), 0xa08);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x80, GENMASK(11, 0), 0x094);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x84, GENMASK(11, 0), 0x02c);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x88, GENMASK(11, 0), 0xa0c);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x88, GENMASK(27, 16), 0xafc << 16);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x8c, GENMASK(11, 0), 0x0f0);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x90, GENMASK(11, 0), 0x0f4);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x94, GENMASK(11, 0), 0x0fc);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x98, GENMASK(11, 0), 0x0f8);

	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x04, GENMASK(4, 0), 0x8);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x10, GENMASK(15, 0), 0xa03c);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x14, GENMASK(15, 0), 0xa03c);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x18, GENMASK(15, 0), 0xaa18);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x1c, GENMASK(15, 0), 0xaa18);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x20, GENMASK(15, 0), 0xa0c8);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x24, GENMASK(15, 0), 0xaa00);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x28, GENMASK(15, 0), 0xa0b4);
	mtk_consys_rmw(consys, MT6877_WT_SLP_BASE + 0x2c, GENMASK(15, 0), 0xa34c);

	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x30, 0);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x34, 0);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x38,
		      bt_only ? 0x74e03f75 : 0x74e0fff5);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x3c,
		      bt_only ? 0x76e83f75 : 0x76e8fff5);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x40, 0);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x44, 0xffffffff);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x48, 0x00000019);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x4c, 0x00010400);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x50, 0x57400000);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x54, 0x57400000);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x58,
		      bt_only ? 0x44e03f75 : 0x44e0fff5);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x5c,
		      bt_only ? 0x44e03f75 : 0x44e0fff5);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x60, 0x00000001);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x64, 0x00000000);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x68, 0x00040019);
	mtk_consys_wr(consys, MT6877_WT_SLP_BASE + 0x6c, 0x00410440);
}

static int mt6877_a_die_cfg(struct mtk_consys *consys)
{
	bool strap_applied = false;
	u32 adie_id = 0, val = 0, efuse[4];
	int i, ret;

	/*
	 * In co-clock mode, drive CONN_WF_CTRL2 (GPIO204) high as a strap
	 * before bringing up the MT6635 A-die SPI interface.
	 */
	if (consys->clock_type != CONSYS_CLOCK_26M_TCXO &&
	    consys->clock_type != CONSYS_CLOCK_52M_TCXO &&
	    !IS_ERR_OR_NULL(consys->pins_adie_strap)) {
		ret = pinctrl_select_state(consys->pinctrl,
					   consys->pins_adie_strap);
		if (ret)
			return ret;
		strap_applied = true;
	}

	ret = mt6877_adie_top_ck_en(consys, true);
	if (ret)
		dev_warn(consys->dev, "A-die top clock enable timed out\n");

	mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x30, BIT(0), BIT(0));

	ret = mt6877_sema_acquire(consys, MT6877_SEMA_SPI);
	if (ret) {
		mt6877_adie_top_ck_en(consys, false);
		goto err_strap;
	}

	ret = mt6877_spi_top_read_nolock(consys, 0x02c, &adie_id);
	if (ret || (adie_id & MT6877_ADIE_CHIP_MASK) != MT6877_ADIE_CHIP_MT6635) {
		dev_err(consys->dev, "MT6635 A-die ID read failed: ret=%d id=%#010x\n",
			ret, adie_id);
		mt6877_sema_release(consys, MT6877_SEMA_SPI);
		ret = ret ?: -ENODEV;
		goto err_strap;
	}

	consys->adie_id = adie_id;
	mtk_consys_wr(consys, MT6877_SYSRAM_SW_BASE + 0x00, adie_id);
	dev_info(consys->dev, "MT6635 A-die version %#010x\n", adie_id);

	mt6877_spi_top_write_nolock(consys, 0x064, 0x7700);
	mt6877_spi_top_write_nolock(consys, 0x0bc, 0x0021);

	mtk_consys_rmw(consys, MT6877_SPI_FM_CTRL, BIT(15), 0);
	mtk_consys_rmw(consys, MT6877_SPI_FM_CTRL, GENMASK(7, 0), 0);
	mtk_consys_wr(consys, MT6877_THERM_BASE + 0x18, 0x50305a00);

	/* Read A-die efuse bank and apply calibration trims */
	if (!mt6877_spi_top_read_nolock(consys, 0x108, &val)) {
		mt6877_spi_top_write_nolock(consys, 0x108, val & ~BIT(30));
		if (!mt6877_spi_top_read_nolock(consys, 0x108, &val)) {
			val = (val & 0xbc00ff3f) | BIT(30);
			mt6877_spi_top_write_nolock(consys, 0x108, val);
		}
		for (i = 0; i < 70; i++) {
			if (mt6877_spi_top_read_nolock(consys, 0x108, &val) ||
			    !(val & BIT(30)))
				break;
			udelay(30);
		}
		if (!mt6877_spi_top_read_nolock(consys, 0x108, &val) &&
		    (val & BIT(29))) {
			for (i = 0; i < 4; i++) {
				efuse[i] = 0;
				mt6877_spi_top_read_nolock(consys,
							   0x130 + i * 4,
							   &efuse[i]);
				mtk_consys_wr(consys,
					      MT6877_SYSRAM_SW_BASE + 0x04 + i * 4,
					      efuse[i]);
			}

			if (efuse[1] & BIT(7)) {
				if (!mt6877_spi_top_read_nolock(consys, 0x034, &val)) {
					val = (val & 0xffff0fff) |
					      ((efuse[1] << 9) & 0x1f000);
					mt6877_spi_top_write_nolock(consys, 0x034, val);
				}
				if (!mt6877_spi_top_read_nolock(consys, 0x038, &val)) {
					val = (val & 0xfc7fffff) |
					      ((efuse[1] & 0xf) << 23);
					mt6877_spi_top_write_nolock(consys, 0x038, val);
				}
			}

			if (efuse[1] & BIT(15)) {
				if (!mt6877_spi_top_read_nolock(consys, 0x038, &val)) {
					val = (val & 0xf3ffffff) |
					      ((efuse[1] << 13) & 0x1c000000);
					mt6877_spi_top_write_nolock(consys, 0x038, val);
				}
			}
		}
	}

	mt6877_spi_top_write_nolock(consys, 0x070, 0x80000000);
	mt6877_spi_top_write_nolock(consys, 0x380, 0x000e8002);
	mt6877_spi_top_write_nolock(consys, 0x390, 0x000e8002);
	mt6877_spi_top_write_nolock(consys, 0xa18, 0xf6e8fff5);
	mt6877_spi_top_write_nolock(consys, 0xa1c,
				    adie_id == MT6877_ADIE_MT6635_E1 ?
				    0xd5555fff : 0x55555fff);
	mt6877_spi_top_write_nolock(consys, 0x384, 0x00002008);
	mt6877_spi_top_write_nolock(consys, 0x394, 0x00002008);

	mt6877_sema_release(consys, MT6877_SEMA_SPI);

err_strap:
	if (strap_applied)
		pinctrl_select_state(consys->pinctrl, consys->pins_default);

	return ret;
}

static void mt6877_afe_wbg_cal(struct mtk_consys *consys)
{
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x00, BIT(0), BIT(0));
	udelay(60);
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x00, BIT(0), 0);

	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x58, GENMASK(25, 22), 0);
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x78, GENMASK(25, 22), 0);
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x94, GENMASK(25, 22), 0);

	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x08, BIT(21), BIT(21));
	udelay(30);
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x08, BIT(20), BIT(20));
	udelay(60);

	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x00, BIT(21), BIT(21));
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x00, BIT(20), BIT(20));
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x00, BIT(19), BIT(19));
	udelay(800);

	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x00,
		       BIT(21) | BIT(20) | BIT(19), 0);
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x08, BIT(21) | BIT(20), 0);

	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x58, GENMASK(25, 22), BIT(24));
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x78, GENMASK(25, 22), BIT(24));
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x94, GENMASK(25, 22), BIT(24));

	mt6877_spi_top_write(consys, 0x070, 0x5);
}

static void mt6877_subsys_pll_initial(struct mtk_consys *consys)
{
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0xf4, ~0x80008000U, 0x03140521);
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x04, GENMASK(7, 6), BIT(6));
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x04, GENMASK(1, 0), 0x3);
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x04, GENMASK(3, 2), BIT(2));
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x04, GENMASK(17, 16), 0x30000);
	mtk_consys_rmw(consys, MT6877_AFE_BASE + 0x0c, GENMASK(18, 15), 0xd << 15);
}

static void mt6877_subsys_status_update(struct mtk_consys *consys,
					enum mtk_consys_radio radio, bool on)
{
	if (mt6877_sema_acquire(consys, MT6877_SEMA_SUBSYS_STA))
		return;

	if (radio == MTK_CONSYS_FM) {
		if (!mt6877_sema_acquire(consys, MT6877_SEMA_SPI)) {
			mtk_consys_rmw(consys, MT6877_SPI_MST_BASE + 0x108,
				       BIT(5), on ? BIT(5) : 0);
			mt6877_sema_release(consys, MT6877_SEMA_SPI);
		}
	}

	mtk_consys_rmw(consys, MT6877_SYSRAM_SW_BASE + 0x34, BIT(radio),
		       on ? BIT(radio) : 0);
	mt6877_sema_release(consys, MT6877_SEMA_SUBSYS_STA);
}

static void mt6877_adie_clock_buffer_setting(struct mtk_consys *consys,
					     unsigned int next)
{
	bool bt_only = next <= BIT(MTK_CONSYS_BT);
	u32 val, a18_val, a1c_val;

	if (consys->adie_id == MT6877_ADIE_MT6635_E1) {
		a18_val = bt_only ? 0x00000100 : 0x0000c180;
		a1c_val = bt_only ? 0xf0ff0000 : 0xd0550080;
	} else if ((consys->adie_id | 1) == MT6877_ADIE_MT6635_E2_MASK) {
		a18_val = bt_only ? 0x00000100 : 0x0000c180;
		a1c_val = bt_only ? 0x70ff0000 : 0x50550080;
	} else {
		return;
	}

	mt6877_adie_top_ck_en(consys, true);
	if (!mt6877_sema_acquire(consys, MT6877_SEMA_SPI)) {
		if (!mt6877_spi_top_read_nolock(consys, 0xa18, &val)) {
			val = (val & ~0x0000c180U) | a18_val;
			mt6877_spi_top_write_nolock(consys, 0xa18, val);
		}
		if (!mt6877_spi_top_read_nolock(consys, 0xa1c, &val)) {
			val = (val & ~0xf0ff0080U) | a1c_val;
			mt6877_spi_top_write_nolock(consys, 0xa1c, val);
		}
		mt6877_sema_release(consys, MT6877_SEMA_SPI);
	}
	mt6877_adie_top_ck_en(consys, false);
}

static void mt6877_low_power_setting(struct mtk_consys *consys,
				     unsigned int curr, unsigned int next)
{
	mt6877_adie_clock_buffer_setting(consys, next);

	if (curr)
		return;

	mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x200, GENMASK(15, 12), BIT(12));

	if (consys->rc_mode) {
		mtk_consys_wr(consys, MT6877_CFG_BASE + 0x394, 0x02080706);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x390, BIT(15), 0);
		mtk_consys_wr(consys, MT6877_CFG_BASE + 0x3a4, 0x02080706);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x3a0, BIT(15), 0);
		mtk_consys_wr(consys, MT6877_CFG_BASE + 0x3b4, 0x02080706);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x3b0, BIT(15), 0);
		mtk_consys_wr(consys, MT6877_CFG_BASE + 0x3c4, 0x02080706);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x3c0, BIT(15), 0);

		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x388, BIT(3), BIT(3));
		udelay(30);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x388,
			       BIT(2) | BIT(1) | BIT(0),
			       BIT(2) | BIT(1) | BIT(0));
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x380,
			       BIT(6) | BIT(5) | BIT(4),
			       BIT(6) | BIT(5) | BIT(4));
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x400, BIT(0), BIT(0));
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x380,
			       BIT(31) | BIT(0), 0);

		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x300,
			       GENMASK(23, 0), 0x00080706);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x304, BIT(16), 0);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x380, BIT(30), BIT(30));
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x388,
			       GENMASK(7, 4), 0xd << 4);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x400, BIT(16), BIT(16));
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x404, BIT(1), BIT(1));
	} else {
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x380, BIT(7), 0);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x300,
			       GENMASK(23, 0), 0x00080706);
		mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x304, BIT(16), 0);
	}

	/* BT and WF RGU low-power control */
	mtk_consys_rmw(consys, MT6877_RGU_BASE + 0x20,
		       GENMASK(31, 16) | BIT(6), 0x42540000);
	mtk_consys_rmw(consys, MT6877_RGU_BASE + 0x10,
		       GENMASK(31, 16) | BIT(6), 0x57460000);

	mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x400, BIT(18), BIT(18));
	mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x400,
		       GENMASK(14, 4), 0x3ff << 4);
	mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x400, BIT(15), BIT(15));
	mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x400, BIT(15), 0);

	/* BCRM_ON low-power configuration */
	mtk_consys_rmw(consys, MT6877_BCRM_ON_BASE + 0x3c,
		       GENMASK(23, 19), BIT(19));
	mtk_consys_rmw(consys, MT6877_BCRM_ON_BASE + 0x40,
		       GENMASK(9, 5), BIT(5));
	mtk_consys_rmw(consys, MT6877_BCRM_ON_BASE + 0x3c,
		       GENMASK(1, 0), 0x3);
	mtk_consys_rmw(consys, MT6877_BCRM_ON_BASE + 0x3c,
		       GENMASK(4, 3), 0x18);

	/* BUS_CR DCM and idle timeout */
	mtk_consys_rmw(consys, MT6877_BUS_CR_BASE + 0x238,
		       BIT(4) | BIT(3) | BIT(1) | BIT(0),
		       BIT(4) | BIT(3) | BIT(1) | BIT(0));
	mtk_consys_rmw(consys, MT6877_BUS_CR_BASE + 0x300,
		       GENMASK(14, 7), 0x12 << 7);
	mtk_consys_rmw(consys, MT6877_BUS_CR_BASE + 0x300, GENMASK(2, 0), 0x7);
	mtk_consys_rmw(consys, MT6877_BUS_CR_BASE + 0x31c,
		       GENMASK(14, 7), 0x02 << 7);
	mtk_consys_rmw(consys, MT6877_BUS_CR_BASE + 0x31c, GENMASK(2, 0), 0x7);

	/* CONN_INFRA_OFF debug timeout controller */
	mtk_consys_rmw(consys, MT6877_DBG_AO_BASE + 0x00, BIT(9), BIT(9));
	mtk_consys_rmw(consys, MT6877_DBG_AO_BASE + 0x00,
		       GENMASK(31, 16), 0x07f40000);
	mtk_consys_rmw(consys, MT6877_DBG_AO_BASE + 0x00,
		       BIT(4) | BIT(3) | BIT(2), BIT(4) | BIT(3) | BIT(2));
	mtk_consys_rmw(consys, MT6877_DBG_AO_BASE + 0x00, BIT(9), 0);

	/* Release CONNSYS reset bit in TOPRGU */
	if (consys->toprgu_conn) {
		u32 rgu = readl(consys->toprgu_conn);

		rgu = (rgu & 0x00ffefffU) | 0x88000000U;
		writel(rgu, consys->toprgu_conn);
	}

	/* CLKGEN_ON clock gating and dynamic clock enable */
	mtk_consys_rmw(consys, MT6877_CLKGEN_ON_BASE + 0x00, BIT(0), BIT(0));
	mtk_consys_rmw(consys, MT6877_CLKGEN_ON_BASE + 0x04, BIT(0), BIT(0));
	mtk_consys_rmw(consys, MT6877_CLKGEN_ON_BASE + 0x08, BIT(0), BIT(0));
	mtk_consys_rmw(consys, MT6877_CLKGEN_ON_BASE + 0x0c, BIT(0), BIT(0));
	mtk_consys_rmw(consys, MT6877_CLKGEN_ON_BASE + 0x48,
		       BIT(7) | BIT(6) | BIT(4), BIT(6) | BIT(4));

	mtk_consys_rmw(consys, MT6877_HOST_CSR_BASE + 0x380,
		       BIT(31) | BIT(0), BIT(31) | BIT(0));

	mtk_consys_rmw(consys, MT6877_CLKGEN_ON_BASE + 0xa00,
		       BIT(27) | BIT(26) | BIT(25) | BIT(23) | GENMASK(5, 0),
		       BIT(27) | BIT(26) | BIT(25) | GENMASK(5, 0));

	/* Allow conninfra sleep once subsystems are idle */
	mtk_consys_rmw(consys, MT6877_CFG_BASE + 0x200, BIT(0), BIT(0));
}

static int mt6877_consys_conninfra_on(struct mtk_consys *consys,
				      enum mtk_consys_radio radio)
{
	unsigned int next = BIT(radio);
	int ret;

	ret = regulator_enable(consys->vrf_io18);
	if (ret)
		return ret;

	ret = regulator_enable(consys->vcn13);
	if (ret)
		goto err_vrf_io18;

	ret = pinctrl_select_state(consys->pinctrl, consys->pins_default);
	if (ret)
		goto err_vcn13;

	ret = pm_runtime_resume_and_get(consys->dev);
	if (ret)
		goto err_pins;

	/*
	 * Ensure the 26 MHz DCXO RF clock buffer is active for the MT6635
	 * A-die even when the cellular modem is not powered on.
	 */
	if (consys->spm) {
		struct arm_smccc_res res;

		regmap_write(consys->spm, MT6877_SPM_POWERON_CONFIG_EN,
			     MT6877_SPM_POWERON_CONFIG_KEY);
		regmap_update_bits(consys->spm, MT6877_SPM_POWER_ON_VAL1,
				   MT6877_SPM_SRCLKEN_O1,
				   MT6877_SPM_SRCLKEN_O1);
		arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL,
			      CCCI_SMC_MD_FLIGHT_MODE_SET, 0, 0, 0, 0, 0, 0,
			      &res);
	}

	ret = mt6877_polling_chipid(consys);
	if (ret)
		goto err_pm;

	mt6877_emi_set_remapping_reg(consys);
	mt6877_d_die_cfg(consys);
	mt6877_spi_master_cfg(consys, next);

	ret = mt6877_a_die_cfg(consys);
	if (ret)
		goto err_pm;

	mt6877_afe_wbg_cal(consys);
	mt6877_subsys_pll_initial(consys);
	mt6877_subsys_status_update(consys, radio, true);
	mt6877_low_power_setting(consys, 0, next);

	ret = regulator_bulk_enable(consys->data->num_radio_supplies,
				    consys->radio_supplies);
	if (ret)
		goto err_pm;

	if (consys->vcn33_2) {
		ret = regulator_enable(consys->vcn33_2);
		if (ret)
			goto err_radio;
	}

	return 0;

err_radio:
	regulator_bulk_disable(consys->data->num_radio_supplies,
			       consys->radio_supplies);
err_pm:
	pm_runtime_put_sync(consys->dev);
err_pins:
	pinctrl_select_state(consys->pinctrl, consys->pins_sleep);
err_vcn13:
	regulator_disable(consys->vcn13);
err_vrf_io18:
	regulator_disable(consys->vrf_io18);

	return ret;
}

static void mt6877_consys_conninfra_off(struct mtk_consys *consys)
{
	if (consys->vcn33_2)
		regulator_disable(consys->vcn33_2);
	regulator_bulk_disable(consys->data->num_radio_supplies,
			       consys->radio_supplies);
	pm_runtime_put_sync(consys->dev);
	pinctrl_select_state(consys->pinctrl, consys->pins_sleep);
	regulator_disable(consys->vcn13);
	regulator_disable(consys->vrf_io18);
}

static int mt6877_consys_conninfra_update(struct mtk_consys *consys,
					  enum mtk_consys_radio radio, bool on)
{
	unsigned int curr = consys->status;
	unsigned int next = on ? curr | BIT(radio) : curr & ~BIT(radio);
	int ret;

	ret = mt6877_conninfra_wakeup(consys);
	if (ret)
		return ret;

	mt6877_subsys_status_update(consys, radio, on);
	mt6877_spi_master_cfg(consys, next);
	mt6877_low_power_setting(consys, curr, next);
	mt6877_conninfra_sleep(consys);

	return 0;
}

static int mt6877_consys_probe(struct mtk_consys *consys,
			       struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mem_np;
	struct reserved_mem *rmem;
	struct resource *res;

	/*
	 * Map conninfra without claiming the region exclusively: the Wi-Fi
	 * child device maps the full 0x18000000..0x186fffff window.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;

	consys->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!consys->base)
		return -ENOMEM;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "toprgu-conn");
	if (res) {
		consys->toprgu_conn = devm_ioremap(dev, res->start,
						   resource_size(res));
		if (!consys->toprgu_conn)
			return -ENOMEM;
	}

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "srclken-rc");
	if (res) {
		consys->srclken_rc = devm_ioremap(dev, res->start,
						  resource_size(res));
		if (!consys->srclken_rc)
			return -ENOMEM;
		consys->rc_mode = !!(readl(consys->srclken_rc + 0x4) & BIT(0));
	}

	consys->spm = syscon_regmap_lookup_by_phandle_optional(dev->of_node,
							       "mediatek,spm");
	if (IS_ERR(consys->spm))
		return dev_err_probe(dev, PTR_ERR(consys->spm),
				     "Cannot get SPM syscon\n");

	consys->vcn33_2 = devm_regulator_get_optional(dev, "vcn33-2");
	if (IS_ERR(consys->vcn33_2)) {
		if (PTR_ERR(consys->vcn33_2) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(consys->vcn33_2),
					     "Cannot get the vcn33-2 supply\n");
		consys->vcn33_2 = NULL;
	}

	mem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!mem_np)
		return dev_err_probe(dev, -ENODEV,
				     "Missing consys EMI memory-region\n");

	rmem = of_reserved_mem_lookup(mem_np);
	of_node_put(mem_np);
	if (!rmem)
		return dev_err_probe(dev, -ENODEV,
				     "Cannot look up consys EMI reserved memory\n");

	consys->emi_phys = rmem->base;
	consys->emi_size = rmem->size;
	consys->emi_base = devm_ioremap_wc(dev, rmem->base, rmem->size);
	if (!consys->emi_base)
		return -ENOMEM;

	memset_io(consys->emi_base, 0, consys->emi_size);

	consys->pins_adie_strap = pinctrl_lookup_state(consys->pinctrl,
						       "adie-strap");
	if (IS_ERR(consys->pins_adie_strap))
		consys->pins_adie_strap = NULL;

	dev_info(dev, "MT6877 consys EMI %pa (%#zx), rc_mode=%u\n",
		 &consys->emi_phys, (size_t)consys->emi_size, consys->rc_mode);

	return 0;
}

/**
 * mtk_consys_get() - get the connectivity subsystem of a radio
 * @dev: the radio's device, a child of the connectivity subsystem's node
 *
 * Return: the connectivity subsystem, or an ERR_PTR() when @dev is not a
 * child of one.
 */
struct mtk_consys *mtk_consys_get(struct device *dev)
{
	struct device *parent = dev->parent;

	if (!parent || parent->driver != &mtk_consys_driver.driver)
		return ERR_PTR(-ENODEV);

	return dev_get_drvdata(parent);
}
EXPORT_SYMBOL_GPL(mtk_consys_get);

/**
 * mtk_consys_emi_write() - copy firmware or data into consys EMI memory
 * @consys: the connectivity subsystem
 * @offset: offset within the consys EMI reserved region
 * @data: source buffer
 * @len: number of bytes to write
 *
 * Return: 0 on success, or a negative error code.
 */
int mtk_consys_emi_write(struct mtk_consys *consys, u32 offset,
			 const void *data, size_t len)
{
	if (!consys->emi_base)
		return -ENODEV;

	if ((u64)offset + len > consys->emi_size)
		return -EINVAL;

	memcpy_toio(consys->emi_base + offset, data, len);
	/* Ensure firmware image writes reach EMI before releasing the MCU */
	wmb();

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_emi_write);

/**
 * mtk_consys_power_on() - power the connectivity subsystem for a radio
 * @consys: the connectivity subsystem
 * @radio: the radio that needs it
 *
 * Powers conninfra and the radio die on for the first radio, and adds
 * @radio to them for the next ones. The radio's own driver then powers
 * on its core.
 *
 * Return: 0 on success, or a negative error code.
 */
int mtk_consys_power_on(struct mtk_consys *consys, enum mtk_consys_radio radio)
{
	int ret = 0;

	mutex_lock(&consys->lock);

	if (consys->status & BIT(radio))
		goto out;

	if (consys->status)
		ret = consys->data->conninfra_update(consys, radio, true);
	else
		ret = consys->data->conninfra_on(consys, radio);
	if (!ret)
		consys->status |= BIT(radio);
out:
	mutex_unlock(&consys->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(mtk_consys_power_on);

/**
 * mtk_consys_power_off() - release the connectivity subsystem for a radio
 * @consys: the connectivity subsystem
 * @radio: the radio that no longer needs it, with its core already off
 */
void mtk_consys_power_off(struct mtk_consys *consys,
			  enum mtk_consys_radio radio)
{
	mutex_lock(&consys->lock);

	if (consys->status & BIT(radio)) {
		if (consys->status == BIT(radio))
			consys->data->conninfra_off(consys);
		else
			consys->data->conninfra_update(consys, radio, false);
		consys->status &= ~BIT(radio);
	}

	mutex_unlock(&consys->lock);
}
EXPORT_SYMBOL_GPL(mtk_consys_power_off);

static int mtk_consys_get_clock_type(struct mtk_consys *consys)
{
	struct device *dev = consys->dev;
	bool tcxo = of_property_read_bool(dev->of_node, "mediatek,tcxo");
	unsigned long rate;
	struct clk *clk;

	clk = devm_clk_get(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "Cannot get the reference clock\n");

	rate = clk_get_rate(clk);
	switch (rate) {
	case 26000000:
		consys->clock_type = tcxo ? CONSYS_CLOCK_26M_TCXO :
					    CONSYS_CLOCK_26M_CO;
		return 0;
	case 52000000:
		consys->clock_type = tcxo ? CONSYS_CLOCK_52M_TCXO :
					    CONSYS_CLOCK_52M_CO;
		return 0;
	default:
		return dev_err_probe(dev, -EINVAL,
				     "Unsupported reference clock rate %lu\n",
				     rate);
	}
}

static int mtk_consys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct mtk_consys_soc_data *data;
	struct mtk_consys *consys;
	int i, ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	consys = devm_kzalloc(dev, sizeof(*consys), GFP_KERNEL);
	if (!consys)
		return -ENOMEM;

	consys->dev = dev;
	consys->data = data;
	ret = devm_mutex_init(dev, &consys->lock);
	if (ret)
		return ret;

	ret = mtk_consys_get_clock_type(consys);
	if (ret)
		return ret;

	consys->vrf_io18 = devm_regulator_get(dev, data->vrf_supply);
	if (IS_ERR(consys->vrf_io18))
		return dev_err_probe(dev, PTR_ERR(consys->vrf_io18),
				     "Cannot get the %s supply\n",
				     data->vrf_supply);

	consys->vcn13 = devm_regulator_get(dev, "vcn13");
	if (IS_ERR(consys->vcn13))
		return dev_err_probe(dev, PTR_ERR(consys->vcn13),
				     "Cannot get the vcn13 supply\n");

	consys->radio_supplies = devm_kcalloc(dev, data->num_radio_supplies,
					      sizeof(*consys->radio_supplies),
					      GFP_KERNEL);
	if (!consys->radio_supplies)
		return -ENOMEM;

	for (i = 0; i < data->num_radio_supplies; i++)
		consys->radio_supplies[i].supply = data->radio_supplies[i];

	ret = devm_regulator_bulk_get(dev, data->num_radio_supplies,
				      consys->radio_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot get the radio supplies\n");

	consys->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(consys->pinctrl))
		return dev_err_probe(dev, PTR_ERR(consys->pinctrl),
				     "Cannot get the pins\n");

	consys->pins_default = pinctrl_lookup_state(consys->pinctrl,
						    PINCTRL_STATE_DEFAULT);
	if (IS_ERR(consys->pins_default))
		return dev_err_probe(dev, PTR_ERR(consys->pins_default),
				     "Cannot get the default pin state\n");

	consys->pins_sleep = pinctrl_lookup_state(consys->pinctrl,
						  PINCTRL_STATE_SLEEP);
	if (IS_ERR(consys->pins_sleep))
		return dev_err_probe(dev, PTR_ERR(consys->pins_sleep),
				     "Cannot get the sleep pin state\n");

	/* The interface pins stay parked until the first radio powers on */
	ret = pinctrl_select_state(consys->pinctrl, consys->pins_sleep);
	if (ret)
		return ret;

	if (data->probe) {
		ret = data->probe(consys, pdev);
		if (ret)
			return ret;
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, consys);

	return devm_of_platform_populate(dev);
}

static int mt6897_consys_probe(struct mtk_consys *consys,
			       struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mem_np;
	struct reserved_mem *rmem;

	mem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!mem_np)
		return 0;

	rmem = of_reserved_mem_lookup(mem_np);
	of_node_put(mem_np);
	if (!rmem)
		return dev_err_probe(dev, -ENODEV,
				     "Cannot look up consys EMI reserved memory\n");

	consys->emi_phys = rmem->base;
	consys->emi_size = rmem->size;
	consys->emi_base = devm_ioremap_wc(dev, rmem->base, rmem->size);
	if (!consys->emi_base)
		return -ENOMEM;

	return 0;
}

/**
 * mtk_consys_emi_iomem() - get a mapped window into consys EMI memory
 * @consys: the connectivity subsystem
 * @offset: offset within the consys EMI reserved region
 * @len: window size in bytes
 *
 * Return: __iomem pointer to the window, or an ERR_PTR() on error.
 */
void __iomem *mtk_consys_emi_iomem(struct mtk_consys *consys, u32 offset,
				   size_t len)
{
	if (!consys->emi_base)
		return ERR_PTR(-ENODEV);

	if ((u64)offset + len > consys->emi_size)
		return ERR_PTR(-EINVAL);

	return consys->emi_base + offset;
}
EXPORT_SYMBOL_GPL(mtk_consys_emi_iomem);

static const struct mtk_consys_soc_data mt6897_consys_data = {
	.vrf_supply = "vrf-io18",
	.radio_supplies = mt6897_consys_radio_supplies,
	.num_radio_supplies = ARRAY_SIZE(mt6897_consys_radio_supplies),
	.probe = mt6897_consys_probe,
	.conninfra_on = mt6897_consys_conninfra_on,
	.conninfra_off = mt6897_consys_conninfra_off,
	.conninfra_update = mt6897_consys_conninfra_update,
};

static const struct mtk_consys_soc_data mt6877_consys_data = {
	.vrf_supply = "vcn18",
	.radio_supplies = mt6877_consys_radio_supplies,
	.num_radio_supplies = ARRAY_SIZE(mt6877_consys_radio_supplies),
	.probe = mt6877_consys_probe,
	.conninfra_on = mt6877_consys_conninfra_on,
	.conninfra_off = mt6877_consys_conninfra_off,
	.conninfra_update = mt6877_consys_conninfra_update,
};

static const struct of_device_id mtk_consys_of_match[] = {
	{ .compatible = "mediatek,mt6897-consys", .data = &mt6897_consys_data },
	{ .compatible = "mediatek,mt6877-consys", .data = &mt6877_consys_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_consys_of_match);

static int mtk_consys_suspend(struct device *dev)
{
	struct mtk_consys *consys = dev_get_drvdata(dev);

	mutex_lock(&consys->lock);
	if (consys->status)
		device_set_wakeup_path(dev);
	mutex_unlock(&consys->lock);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_consys_pm_ops, mtk_consys_suspend, NULL);

static struct platform_driver mtk_consys_driver = {
	.driver = {
		.name = "mtk-consys",
		.of_match_table = mtk_consys_of_match,
		.pm = pm_sleep_ptr(&mtk_consys_pm_ops),
	},
	.probe = mtk_consys_probe,
};
module_platform_driver(mtk_consys_driver);

MODULE_DESCRIPTION("MediaTek connectivity subsystem power control");
MODULE_LICENSE("GPL");

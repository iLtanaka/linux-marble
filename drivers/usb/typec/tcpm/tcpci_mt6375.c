// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 *
 * MediaTek MT6375 USB Type-C Port Controller Interface (TCPCI) driver.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/tcpci.h>
#include <linux/usb/tcpm.h>

#define MT6375_VENDOR_ID	0x29CF
#define MT6375_PRODUCT_ID	0x6375

#define MT6375_REG_PHYCTRL1	0x80
#define MT6375_REG_PHYCTRL2	0x81
#define MT6375_REG_PHYCTRL3	0x82
#define MT6375_REG_PHYCTRL7	0x86
#define MT6375_REG_VCONCTRL3	0x8C
#define MT6375_REG_SYSCTRL1	0x8F
#define MT6375_REG_MTMASK1	0x91
#define MT6375_REG_MTINT1	0x98
#define MT6375_REG_PHYCTRL9	0xAC
#define MT6375_REG_SYSCTRL3	0xB0
#define MT6375_REG_TCPCCTRL1	0xB1
#define MT6375_REG_TCPCCTRL2	0xB2
#define MT6375_REG_TCPCCTRL3	0xB3
#define MT6375_REG_LPWRCTRL3	0xBB
#define MT6375_REG_WATCHDOGCTRL	0xBE
#define MT6375_REG_HILOCTRL9	0xC8
#define MT6375_REG_SHIELDCTRL1	0xCA

#define MT6375_VEND_INT_NUM	7

#define MT6375_MSK_AUTOIDLE_EN	BIT(3)
#define MT6375_MSK_VBUSDISCHG_OPT BIT(6)
#define MT6375_MSK_OPEN40MS_EN	BIT(4)

#define MT6375_TCPC_NORMAL_RP_DUTY 308

#define MT6375_TCPC_ALERT_MASK	(TCPC_ALERT_TX_SUCCESS | \
				 TCPC_ALERT_TX_DISCARDED | \
				 TCPC_ALERT_TX_FAILED | \
				 TCPC_ALERT_RX_HARD_RST | \
				 TCPC_ALERT_RX_STATUS | \
				 TCPC_ALERT_POWER_STATUS | \
				 TCPC_ALERT_CC_STATUS)

/* MT6375 charger OTG boost registers (same parent regmap) */
#define MT6375_REG_TM_PAS_CODE1	0x107
#define MT6375_REG_CHG_TOP1	0x120
#define MT6375_REG_CHG_TOP2	0x121
#define MT6375_REG_CHG_VSYS	0x129
#define MT6375_REG_OTG_V	0x131
#define MT6375_REG_OTG_C	0x132
#define MT6375_REG_CHG_DUMY0	0x135
#define MT6375_REG_CHG_HD_BUCK5	0x140

#define MT6375_OTG_EN_MASK	BIT(2)
#define MT6375_CLK_FREQ_MASK	GENMASK(7, 6)
#define MT6375_COMP_CLAMP_MASK	GENMASK(1, 0)
#define MT6375_BUCK_RAMPOFT_MSK	GENMASK(7, 6)
#define MT6375_BLEED_DIS_EN_MSK	BIT(7)
#define MT6375_OTG_CV_MASK	GENMASK(5, 0)
#define MT6375_OTG_CC_MASK	GENMASK(2, 0)

struct mt6375_tcpc_priv {
	struct device *dev;
	struct regulator *vbus;
	struct tcpci *tcpci;
	struct tcpci_data tdata;
	int irq;
	bool irq_enabled;
	bool vbus_sourcing;
};

static int mt6375_tcpc_write16(struct regmap *regmap, unsigned int reg, u16 val)
{
	__le16 le_val = cpu_to_le16(val);

	return regmap_raw_write(regmap, reg, &le_val, sizeof(le_val));
}

static int mt6375_tcpc_read16(struct regmap *regmap, unsigned int reg, u16 *val)
{
	__le16 le_val;
	int ret;

	ret = regmap_raw_read(regmap, reg, &le_val, sizeof(le_val));
	if (ret)
		return ret;

	*val = le16_to_cpu(le_val);
	return 0;
}

static int mt6375_tcpc_init(struct tcpci *tcpci, struct tcpci_data *tdata)
{
	struct mt6375_tcpc_priv *priv = container_of(tdata,
						     struct mt6375_tcpc_priv,
						     tdata);
	struct regmap *regmap = tdata->regmap;
	static const u8 zero_mask[MT6375_VEND_INT_NUM] = {};
	static const u8 clear_int[MT6375_VEND_INT_NUM] = {
		0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	};
	int ret;

	/* Software reset TCPC logic and wait for it to settle. */
	ret = regmap_write(regmap, MT6375_REG_SYSCTRL3, 0x01);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	/* Mask all standard and vendor alerts before clearing latched status. */
	ret = mt6375_tcpc_write16(regmap, TCPC_ALERT_MASK, 0);
	if (ret)
		return ret;

	ret = regmap_bulk_write(regmap, MT6375_REG_MTMASK1, zero_mask,
				sizeof(zero_mask));
	if (ret)
		return ret;

	/* Clear reset-to-default fault and any pending vendor/standard alerts. */
	ret = regmap_write(regmap, TCPC_FAULT_STATUS, 0xff);
	if (ret)
		return ret;

	ret = regmap_bulk_write(regmap, MT6375_REG_MTINT1, clear_int,
				sizeof(clear_int));
	if (ret)
		return ret;

	ret = mt6375_tcpc_write16(regmap, TCPC_ALERT, 0xffff);
	if (ret)
		return ret;

	/* CC filter and DRP timing. */
	ret = regmap_write(regmap, MT6375_REG_TCPCCTRL1, 0x0A);
	if (ret)
		return ret;
	ret = regmap_write(regmap, MT6375_REG_TCPCCTRL2, 0x00);
	if (ret)
		return ret;
	ret = mt6375_tcpc_write16(regmap, MT6375_REG_TCPCCTRL3,
				  MT6375_TCPC_NORMAL_RP_DUTY);
	if (ret)
		return ret;

	/* BMC PHY tuning from MT6375 reference sequence. */
	ret = regmap_write(regmap, MT6375_REG_PHYCTRL1, 0x74);
	if (ret)
		return ret;
	ret = regmap_write(regmap, MT6375_REG_PHYCTRL2, 0x3A);
	if (ret)
		return ret;
	ret = regmap_write(regmap, MT6375_REG_PHYCTRL3, 0x82);
	if (ret)
		return ret;
	ret = regmap_write(regmap, MT6375_REG_PHYCTRL7, 0x36);
	if (ret)
		return ret;
	ret = regmap_write(regmap, MT6375_REG_PHYCTRL9, 0x3C);
	if (ret)
		return ret;

	/* VCONN protection, CC hi/lo filter, open-40ms on SYSUV. */
	ret = regmap_write(regmap, MT6375_REG_VCONCTRL3, 0x11);
	if (ret)
		return ret;
	ret = regmap_write(regmap, MT6375_REG_HILOCTRL9, 0xAA);
	if (ret)
		return ret;
	ret = regmap_update_bits(regmap, MT6375_REG_SHIELDCTRL1,
				 MT6375_MSK_OPEN40MS_EN,
				 MT6375_MSK_OPEN40MS_EN);
	if (ret)
		return ret;

	/* Auto discharge timer, low-power LDO, shipping mode off + AUTOIDLE. */
	ret = regmap_update_bits(regmap, MT6375_REG_WATCHDOGCTRL,
				 MT6375_MSK_VBUSDISCHG_OPT,
				 MT6375_MSK_VBUSDISCHG_OPT);
	if (ret)
		return ret;
	ret = regmap_write(regmap, MT6375_REG_LPWRCTRL3, 0xD8);
	if (ret)
		return ret;
	ret = regmap_write(regmap, MT6375_REG_SYSCTRL1, 0xB8);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	if (priv->irq_enabled)
		return mt6375_tcpc_write16(regmap, TCPC_ALERT_MASK,
					   MT6375_TCPC_ALERT_MASK);

	return 0;
}

static int mt6375_tcpc_set_vconn(struct tcpci *tcpci, struct tcpci_data *tdata,
				 bool enable)
{
	return regmap_update_bits(tdata->regmap, MT6375_REG_SYSCTRL1,
				  MT6375_MSK_AUTOIDLE_EN,
				  enable ? 0 : MT6375_MSK_AUTOIDLE_EN);
}

static int mt6375_tcpc_set_boost_param(struct regmap *rmap, bool bst)
{
	static const u16 regs[] = {
		MT6375_REG_CHG_TOP2,
		MT6375_REG_CHG_DUMY0,
		MT6375_REG_CHG_HD_BUCK5,
		MT6375_REG_CHG_VSYS,
	};
	static const u8 masks[] = {
		MT6375_CLK_FREQ_MASK,
		MT6375_COMP_CLAMP_MASK,
		MT6375_BUCK_RAMPOFT_MSK,
		MT6375_BLEED_DIS_EN_MSK,
	};
	static const u8 buck_vals[] = { 0x01, 0x00, 0x01, 0x01 };
	static const u8 boost_vals[] = { 0x00, 0x03, 0x03, 0x00 };
	int i, ret;

	ret = regmap_write(rmap, MT6375_REG_TM_PAS_CODE1, 0x69);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u8 val = (bst ? boost_vals[i] : buck_vals[i]) << (ffs(masks[i]) - 1);

		ret = regmap_update_bits(rmap, regs[i], masks[i], val);
		if (ret)
			break;
	}

	regmap_write(rmap, MT6375_REG_TM_PAS_CODE1, 0x00);
	return ret;
}

static int mt6375_tcpc_set_vbus(struct tcpci *tcpci, struct tcpci_data *tdata,
				bool source, bool sink)
{
	struct mt6375_tcpc_priv *priv = container_of(tdata,
						     struct mt6375_tcpc_priv,
						     tdata);
	int ret;

	if (source == priv->vbus_sourcing)
		return 0;

	if (source) {
		if (!IS_ERR_OR_NULL(priv->vbus)) {
			ret = regulator_enable(priv->vbus);
			if (ret)
				return ret;
		}
		/* 5.0 V (sel 26) and 1.1 A (sel 2). */
		regmap_update_bits(tdata->regmap, MT6375_REG_OTG_V,
				   MT6375_OTG_CV_MASK, 26);
		regmap_update_bits(tdata->regmap, MT6375_REG_OTG_C,
				   MT6375_OTG_CC_MASK, 2);
		ret = mt6375_tcpc_set_boost_param(tdata->regmap, true);
		if (ret) {
			if (!IS_ERR_OR_NULL(priv->vbus))
				regulator_disable(priv->vbus);
			return ret;
		}
		ret = regmap_update_bits(tdata->regmap, MT6375_REG_CHG_TOP1,
					 MT6375_OTG_EN_MASK, MT6375_OTG_EN_MASK);
		if (ret) {
			mt6375_tcpc_set_boost_param(tdata->regmap, false);
			if (!IS_ERR_OR_NULL(priv->vbus))
				regulator_disable(priv->vbus);
			return ret;
		}
		priv->vbus_sourcing = true;
		return 0;
	}

	ret = regmap_update_bits(tdata->regmap, MT6375_REG_CHG_TOP1,
				 MT6375_OTG_EN_MASK, 0);
	mt6375_tcpc_set_boost_param(tdata->regmap, false);
	if (!IS_ERR_OR_NULL(priv->vbus))
		regulator_disable(priv->vbus);
	priv->vbus_sourcing = false;
	return ret;
}

static irqreturn_t mt6375_tcpc_irq(int irq, void *dev_id)
{
	struct mt6375_tcpc_priv *priv = dev_id;

	return tcpci_irq(priv->tcpci);
}

static int mt6375_tcpc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6375_tcpc_priv *priv;
	u16 vid, pid;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->tdata.regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->tdata.regmap)
		return dev_err_probe(dev, -ENODEV, "failed to get parent regmap\n");

	ret = mt6375_tcpc_read16(priv->tdata.regmap, TCPC_VENDOR_ID, &vid);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read vendor ID\n");
	ret = mt6375_tcpc_read16(priv->tdata.regmap, TCPC_PRODUCT_ID, &pid);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read product ID\n");

	if (vid != MT6375_VENDOR_ID || pid != MT6375_PRODUCT_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected TCPC ID %04x:%04x\n", vid, pid);

	priv->irq = platform_get_irq(pdev, 0);
	if (priv->irq < 0)
		return priv->irq;

	priv->tdata.auto_discharge_disconnect = 1;
	priv->tdata.init = mt6375_tcpc_init;
	priv->tdata.set_vconn = mt6375_tcpc_set_vconn;

	priv->vbus = devm_regulator_get_optional(dev, "otg-vbus");
	if (PTR_ERR(priv->vbus) == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (!IS_ERR(priv->vbus))
		priv->tdata.set_vbus = mt6375_tcpc_set_vbus;

	priv->tcpci = tcpci_register_port(dev, &priv->tdata);
	if (IS_ERR(priv->tcpci))
		return dev_err_probe(dev, PTR_ERR(priv->tcpci),
				     "failed to register TCPCI port\n");

	ret = devm_request_threaded_irq(dev, priv->irq, NULL, mt6375_tcpc_irq,
					IRQF_ONESHOT, dev_name(dev), priv);
	if (ret) {
		tcpci_unregister_port(priv->tcpci);
		return dev_err_probe(dev, ret, "failed to request IRQ\n");
	}

	ret = mt6375_tcpc_write16(priv->tdata.regmap, TCPC_ALERT_MASK,
				  MT6375_TCPC_ALERT_MASK);
	if (ret) {
		disable_irq(priv->irq);
		tcpci_unregister_port(priv->tcpci);
		return dev_err_probe(dev, ret, "failed to enable alerts\n");
	}
	priv->irq_enabled = true;

	device_init_wakeup(dev, true);
	dev_pm_set_wake_irq(dev, priv->irq);
	platform_set_drvdata(pdev, priv);

	return 0;
}

static void mt6375_tcpc_remove(struct platform_device *pdev)
{
	struct mt6375_tcpc_priv *priv = platform_get_drvdata(pdev);

	priv->irq_enabled = false;
	mt6375_tcpc_write16(priv->tdata.regmap, TCPC_ALERT_MASK, 0);
	dev_pm_clear_wake_irq(&pdev->dev);
	device_init_wakeup(&pdev->dev, false);
	disable_irq(priv->irq);
	tcpci_unregister_port(priv->tcpci);
}

static const struct of_device_id mt6375_tcpc_of_match[] = {
	{ .compatible = "mediatek,mt6375-tcpc" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6375_tcpc_of_match);

static struct platform_driver mt6375_tcpc_driver = {
	.driver = {
		.name = "mt6375-tcpc",
		.of_match_table = mt6375_tcpc_of_match,
	},
	.probe = mt6375_tcpc_probe,
	.remove = mt6375_tcpc_remove,
};
module_platform_driver(mt6375_tcpc_driver);

MODULE_DESCRIPTION("MediaTek MT6375 USB Type-C Port Controller Driver");
MODULE_LICENSE("GPL");

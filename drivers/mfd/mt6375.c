// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 *
 * MediaTek MT6375 SubPMIC core MFD driver.
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>

#define MT6375_SLAVEID_TCPC	0x4E
#define MT6375_SLAVEID_PMU	0x34

#define MT6375_REG_DEV_INFO	0x100
#define MT6375_REG_CHG_IRQ0	0x1D0
#define MT6375_REG_PD_EVT	0x1DF
#define MT6375_REG_CHG_MSK0	0x1F0
#define MT6375_REG_MAXADDR	0x1FF

#define MT6375_NUM_IRQREGS	(MT6375_REG_PD_EVT - MT6375_REG_CHG_IRQ0 + 1)

#define MT6375_VENID_MASK	GENMASK(7, 4)
#define MT6375_VENID_MT6375	0x7

#define MT6375_IRQ_FL_PWR_RDY	0
#define MT6375_IRQ_FL_DETACH	1
#define MT6375_IRQ_FL_RECHG	2
#define MT6375_IRQ_FL_CHG_DONE	3
#define MT6375_IRQ_FL_VBUS_OV	8
#define MT6375_IRQ_FL_CHG_TOUT	11
#define MT6375_IRQ_FL_CHG_MIVR	15
#define MT6375_IRQ_FL_WDT	23
#define MT6375_IRQ_FL_BC12_DN	31
#define MT6375_IRQ_ADC_DONEI	44
#define MT6375_IRQ_PD_EVT	120

enum {
	MT6375_BANK_TCPC = 0,
	MT6375_BANK_PMU = 1,
	MT6375_BANK_MAX,
};

struct mt6375_info {
	struct i2c_client *i2c[MT6375_BANK_MAX];
	struct regmap *regmap;
	struct regmap_irq_chip_data *irq_data;
};

static const struct regmap_irq mt6375_irqs[] = {
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_PWR_RDY, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_DETACH, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_RECHG, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_CHG_DONE, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_VBUS_OV, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_CHG_TOUT, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_CHG_MIVR, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_WDT, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_FL_BC12_DN, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_ADC_DONEI, 8),
	REGMAP_IRQ_REG_LINE(MT6375_IRQ_PD_EVT, 8),
};

static const struct regmap_irq_chip mt6375_irq_chip = {
	.name		= "mt6375-irqs",
	.status_base	= MT6375_REG_CHG_IRQ0,
	.mask_base	= MT6375_REG_CHG_MSK0,
	.ack_base	= MT6375_REG_CHG_IRQ0,
	.init_ack_masked = true,
	.num_regs	= MT6375_NUM_IRQREGS,
	.irqs		= mt6375_irqs,
	.num_irqs	= ARRAY_SIZE(mt6375_irqs),
};

static int mt6375_regmap_read(void *context, const void *reg_buf,
			      size_t reg_size, void *val_buf, size_t val_size)
{
	struct mt6375_info *info = context;
	const u8 *u8_buf = reg_buf;
	u8 bank_idx = u8_buf[0];
	u8 bank_addr = u8_buf[1];
	int ret;

	if (bank_idx >= MT6375_BANK_MAX)
		return -EINVAL;

	ret = i2c_smbus_read_i2c_block_data(info->i2c[bank_idx], bank_addr,
					    val_size, val_buf);
	if (ret < 0)
		return ret;
	if (ret != val_size)
		return -EIO;

	return 0;
}

static int mt6375_regmap_write(void *context, const void *data, size_t count)
{
	struct mt6375_info *info = context;
	const u8 *u8_buf = data;
	u8 bank_idx = u8_buf[0];
	u8 bank_addr = u8_buf[1];

	if (bank_idx >= MT6375_BANK_MAX || count < 2)
		return -EINVAL;

	return i2c_smbus_write_i2c_block_data(info->i2c[bank_idx], bank_addr,
					      count - 2, u8_buf + 2);
}

static const struct regmap_bus mt6375_regmap_bus = {
	.read	= mt6375_regmap_read,
	.write	= mt6375_regmap_write,
};

static const struct regmap_config mt6375_regmap_config = {
	.reg_bits		= 16,
	.val_bits		= 8,
	.reg_format_endian	= REGMAP_ENDIAN_BIG,
	.max_register		= MT6375_REG_MAXADDR,
};

static int mt6375_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct mt6375_info *info;
	unsigned int devinfo;
	u8 mask_all[MT6375_NUM_IRQREGS];
	int ret;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->i2c[MT6375_BANK_PMU] = i2c;
	info->i2c[MT6375_BANK_TCPC] = devm_i2c_new_dummy_device(dev,
								i2c->adapter,
								MT6375_SLAVEID_TCPC);
	if (IS_ERR(info->i2c[MT6375_BANK_TCPC]))
		return dev_err_probe(dev, PTR_ERR(info->i2c[MT6375_BANK_TCPC]),
				     "failed to register TCPC I2C client\n");

	info->regmap = devm_regmap_init(dev, &mt6375_regmap_bus, info,
					&mt6375_regmap_config);
	if (IS_ERR(info->regmap))
		return dev_err_probe(dev, PTR_ERR(info->regmap),
				     "failed to initialize regmap\n");

	ret = regmap_read(info->regmap, MT6375_REG_DEV_INFO, &devinfo);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read device info\n");

	if (FIELD_GET(MT6375_VENID_MASK, devinfo) != MT6375_VENID_MT6375)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected vendor info 0x%02x\n", devinfo);

	/*
	 * Mask and clear all IRQ banks before registering regmap-irq so
	 * unmapped sources (such as GM30) cannot hold the level IRQ active.
	 */
	memset(mask_all, 0xff, sizeof(mask_all));
	ret = regmap_bulk_write(info->regmap, MT6375_REG_CHG_MSK0,
				mask_all, sizeof(mask_all));
	if (ret)
		return dev_err_probe(dev, ret, "failed to mask all IRQs\n");

	ret = regmap_bulk_write(info->regmap, MT6375_REG_CHG_IRQ0,
				mask_all, sizeof(mask_all));
	if (ret)
		return dev_err_probe(dev, ret, "failed to clear IRQ status\n");

	ret = devm_regmap_add_irq_chip(dev, info->regmap, i2c->irq,
				       IRQF_ONESHOT, 0, &mt6375_irq_chip,
				       &info->irq_data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add IRQ chip\n");

	dev_info(dev, "MT6375 rev %lu initialized\n", devinfo & 0x0fUL);

	return devm_of_platform_populate(dev);
}

static const struct of_device_id mt6375_of_match[] = {
	{ .compatible = "mediatek,mt6375" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6375_of_match);

static struct i2c_driver mt6375_driver = {
	.driver = {
		.name = "mt6375",
		.of_match_table = mt6375_of_match,
	},
	.probe = mt6375_probe,
};
module_i2c_driver(mt6375_driver);

MODULE_DESCRIPTION("MediaTek MT6375 SubPMIC MFD Driver");
MODULE_LICENSE("GPL");

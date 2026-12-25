// SPDX-License-Identifier: GPL-2.0-only
/*
 * Motorola unit info for the modem
 *
 * Motorola builds one modem firmware for several phones (the Moto G42
 * "hawao" shares it with the G32 and G52) and the modem learns which phone
 * it runs on from SMEM item 134 (SMEM_ID_VENDOR0). Motorola's kernel fills
 * that item from what the bootloader passes: the /chosen properties and the
 * androidboot.* arguments (drivers/mmi_info/mmi_unit_info.c in their tree).
 * Here the device tree describes the unit: its node gives the device, carrier,
 * radio variant and hardware revision.
 * Without it the modem's RF layer reports "Unknown product id: 0", brings up
 * no RF hardware, and the modem stays offline with no bands.
 *
 * This writes the same structure (version 3). The serial number fields are
 * left empty: the modem does not need them to identify the product.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/qcom/smem.h>
#include <linux/string.h>

#define MMI_SMEM_ITEM		134	/* SMEM_ID_VENDOR0 */
#define MMI_SMEM_SIZE		1024
#define MMI_UNIT_INFO_VER	3

/* Layout shared with the modem firmware; natural alignment, not packed. */
struct mmi_unit_info {
	u32 version;
	u32 system_rev;
	u32 system_serial_low;
	u32 system_serial_high;
	char machine[33];
	char barcode[65];
	char carrier[65];
	char baseband[97];
	char device[33];
	u32 radio;
	u32 powerup_reason;
	char radio_str[33];
};

static_assert(offsetof(struct mmi_unit_info, radio) == 312);
static_assert(offsetof(struct mmi_unit_info, radio_str) == 320);
static_assert(sizeof(struct mmi_unit_info) <= MMI_SMEM_SIZE);

static void mmi_read_string(struct device_node *np, const char *prop,
			    char *out, size_t len)
{
	const char *s;

	if (!of_property_read_string(np, prop, &s))
		strscpy(out, s, len);
}

static int mmi_unit_info_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct mmi_unit_info *mui;
	unsigned int radio;
	size_t size;
	void *smem;
	int ret;

	if (!qcom_smem_is_available())
		return -EPROBE_DEFER;

	mui = devm_kzalloc(dev, sizeof(*mui), GFP_KERNEL);
	if (!mui)
		return -ENOMEM;

	mui->version = MMI_UNIT_INFO_VER;

	of_property_read_u32(np, "motorola,hwrev", &mui->system_rev);
	mmi_read_string(np, "motorola,device", mui->device, sizeof(mui->device));
	mmi_read_string(np, "motorola,carrier", mui->carrier,
			sizeof(mui->carrier));
	mmi_read_string(np, "motorola,radio", mui->radio_str,
			sizeof(mui->radio_str));
	/* as Motorola's driver: numeric only if the radio string is hex */
	if (!kstrtouint(mui->radio_str, 16, &radio))
		mui->radio = radio;

	ret = qcom_smem_alloc(QCOM_SMEM_HOST_ANY, MMI_SMEM_ITEM, MMI_SMEM_SIZE);
	if (ret && ret != -EEXIST)
		return dev_err_probe(dev, ret, "cannot allocate SMEM item %d\n",
				     MMI_SMEM_ITEM);

	smem = qcom_smem_get(QCOM_SMEM_HOST_ANY, MMI_SMEM_ITEM, &size);
	if (IS_ERR(smem))
		return dev_err_probe(dev, PTR_ERR(smem),
				     "cannot get SMEM item %d\n", MMI_SMEM_ITEM);
	if (size < sizeof(*mui))
		return dev_err_probe(dev, -ENOSPC, "SMEM item %d too small\n",
				     MMI_SMEM_ITEM);

	memset(smem, 0, size);
	memcpy(smem, mui, sizeof(*mui));

	dev_info(dev, "unit info for the modem: device '%s', radio '%s', carrier '%s', hwrev %#x\n",
		 mui->device, mui->radio_str, mui->carrier, mui->system_rev);
	return 0;
}

static const struct of_device_id mmi_unit_info_of_match[] = {
	{ .compatible = "motorola,mmi-unit-info" },
	{ }
};
MODULE_DEVICE_TABLE(of, mmi_unit_info_of_match);

static struct platform_driver mmi_unit_info_driver = {
	.probe = mmi_unit_info_probe,
	.driver = {
		.name = "motorola-mmi-unit-info",
		.of_match_table = mmi_unit_info_of_match,
	},
};
module_platform_driver(mmi_unit_info_driver);

MODULE_DESCRIPTION("Motorola unit info for the modem (SMEM)");
MODULE_LICENSE("GPL");

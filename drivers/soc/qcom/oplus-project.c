// SPDX-License-Identifier: GPL-2.0-only
/*
 * The project information OnePlus bootloaders leave in SMEM: the handset's
 * project number, PCB version and RF variant. The modem's storage service
 * hands them to the modem at start, as stock Android's does.
 *
 * Newer OnePlus modems also read a feature map from SMEM at start: an XML
 * <Feature> record (region, SIM configuration, IMEI SV, the SoC's serial)
 * kept in the oplusreserve1 partition. Without it the modem comes up with no
 * IMEI. Stock Android's kernel allocates the item and its userspace writes
 * the record before starting the modem; on boards whose node says
 * oneplus,modem-feature-map this driver allocates it the same way and
 * exposes it as the feature_map binary attribute.
 */

#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <linux/soc/qcom/smem.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#define SMEM_OPLUS_FEATURE_MAP	126
#define SMEM_OPLUS_FEATURE_MAP_SIZE	(3 * SZ_4K)
#define SMEM_OPLUS_PROJECT	135

/* The start of the bootloader's OCDT record */
struct oplus_ocdt {
	__le32 version;
	/* BCDT */
	__le32 project;
	__le32 dtsi;
	__le32 audio;
	u8 feature[40];
	/* SCDT */
	__le32 boot_mode;
	__le32 rf;
	__le32 pcb;
} __packed;

struct oplus_project {
	u32 project;
	u32 pcb;
	u32 rf;
	void *feature_map;
	size_t feature_map_size;
};

#define OPLUS_PROJECT_ATTR(name)					\
static ssize_t name##_show(struct device *dev,				\
			   struct device_attribute *attr, char *buf)	\
{									\
	struct oplus_project *p = dev_get_drvdata(dev);			\
									\
	return sysfs_emit(buf, "%u\n", p->name);			\
}									\
static DEVICE_ATTR_RO(name)

OPLUS_PROJECT_ATTR(project);
OPLUS_PROJECT_ATTR(pcb);
OPLUS_PROJECT_ATTR(rf);

static ssize_t feature_map_read(struct file *filp, struct kobject *kobj,
				const struct bin_attribute *attr, char *buf,
				loff_t off, size_t count)
{
	struct oplus_project *p = dev_get_drvdata(kobj_to_dev(kobj));

	return memory_read_from_buffer(buf, count, &off, p->feature_map,
				       p->feature_map_size);
}

/* A write at offset 0 replaces the whole map */
static ssize_t feature_map_write(struct file *filp, struct kobject *kobj,
				 const struct bin_attribute *attr, char *buf,
				 loff_t off, size_t count)
{
	struct oplus_project *p = dev_get_drvdata(kobj_to_dev(kobj));

	if (off >= p->feature_map_size)
		return -ENOSPC;
	count = min(count, p->feature_map_size - off);

	if (!off)
		memset(p->feature_map, 0, p->feature_map_size);
	memcpy(p->feature_map + off, buf, count);

	return count;
}

static const BIN_ATTR_ADMIN_RW(feature_map, 0);

static struct attribute *oplus_project_attrs[] = {
	&dev_attr_project.attr,
	&dev_attr_pcb.attr,
	&dev_attr_rf.attr,
	NULL
};

static const struct bin_attribute *const oplus_project_bin_attrs[] = {
	&bin_attr_feature_map,
	NULL
};

static umode_t oplus_project_bin_visible(struct kobject *kobj,
					 const struct bin_attribute *attr, int n)
{
	struct oplus_project *p = dev_get_drvdata(kobj_to_dev(kobj));

	return p->feature_map ? attr->attr.mode : 0;
}

static size_t oplus_project_bin_size(struct kobject *kobj,
				     const struct bin_attribute *attr, int n)
{
	struct oplus_project *p = dev_get_drvdata(kobj_to_dev(kobj));

	return p->feature_map_size;
}

static const struct attribute_group oplus_project_group = {
	.attrs = oplus_project_attrs,
	.bin_attrs = oplus_project_bin_attrs,
	.is_bin_visible = oplus_project_bin_visible,
	.bin_size = oplus_project_bin_size,
};
__ATTRIBUTE_GROUPS(oplus_project);

static int oplus_project_feature_map(struct oplus_project *p)
{
	void *map;
	int ret;

	ret = qcom_smem_alloc(QCOM_SMEM_HOST_ANY, SMEM_OPLUS_FEATURE_MAP,
			      SMEM_OPLUS_FEATURE_MAP_SIZE);
	if (ret && ret != -EEXIST)
		return ret;

	map = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_OPLUS_FEATURE_MAP,
			    &p->feature_map_size);
	if (IS_ERR(map))
		return PTR_ERR(map);

	/* A new item holds whatever the memory held */
	if (!ret)
		memset(map, 0, p->feature_map_size);
	p->feature_map = map;

	return 0;
}

static int oplus_project_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct oplus_ocdt *ocdt;
	struct oplus_project *p;
	size_t size;
	int ret;

	ocdt = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_OPLUS_PROJECT, &size);
	if (IS_ERR(ocdt))
		return dev_err_probe(dev, PTR_ERR(ocdt), "no project information in SMEM\n");
	if (size < sizeof(*ocdt))
		return dev_err_probe(dev, -EINVAL, "project information is %zu bytes\n", size);

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->project = le32_to_cpu(ocdt->project);
	p->pcb = le32_to_cpu(ocdt->pcb);
	p->rf = le32_to_cpu(ocdt->rf);

	/* Only where the modem reads it: the item takes 12 KiB of SMEM */
	if (device_property_read_bool(dev, "oneplus,modem-feature-map")) {
		ret = oplus_project_feature_map(p);
		if (ret == -EPROBE_DEFER)
			return ret;
		if (ret)
			dev_warn(dev, "no modem feature map in SMEM: %d\n", ret);
	}

	platform_set_drvdata(pdev, p);

	dev_info(dev, "project %u, PCB %u, RF %u\n", p->project, p->pcb, p->rf);

	return 0;
}

static const struct of_device_id oplus_project_of_match[] = {
	{ .compatible = "oneplus,project-info" },
	{}
};
MODULE_DEVICE_TABLE(of, oplus_project_of_match);

static struct platform_driver oplus_project_driver = {
	.probe = oplus_project_probe,
	.driver = {
		.name = "oplus-project",
		.of_match_table = oplus_project_of_match,
		.dev_groups = oplus_project_groups,
	},
};
module_platform_driver(oplus_project_driver);

MODULE_DESCRIPTION("OnePlus project information from SMEM");
MODULE_LICENSE("GPL");

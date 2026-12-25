// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Pixel 5a (barbet) battery gauge.
 *
 * Reads the PM7250B VADC vbat_sns channel and reports a voltage-derived
 * state of charge. This is not a coulomb-counting gauge: the mainline tree
 * has no Qualcomm QG driver, so the capacity follows the cell's open-circuit
 * voltage curve from its monitored-battery, or without one a linear window.
 * The battery current comes from the PM7250B's QGauge, which samples it
 * continuously whether or not its coulomb counting runs.
 * Status is inherited from the PM7250B charger when it is present.
 */

#include <linux/bitops.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#define QG_PERPH_SUBTYPE		0x05
#define QG_ADC_IBAT_5A			0x3
#define QG_DATA_CTL2			0x42
#define QG_BURST_AVG_HOLD_FOR_READ	BIT(0)
#define QG_LAST_BURST_AVG_I_DATA0	0xc6

struct barbet_battery {
	struct iio_channel *vbat;
	struct power_supply_battery_info *info;
	struct regmap *qg;
	u32 qg_base;
	/* nA per count of the QGauge's current ADC */
	u32 qg_na_per_lsb;
	u32 min_uv;
	u32 max_uv;
};

/*
 * The QGauge's burst average of the battery current, held for the read so
 * its two bytes belong together. The QGauge counts discharge as positive;
 * the power supply class counts it as negative.
 */
static int barbet_battery_current(struct barbet_battery *b, int *ua)
{
	__le16 raw;
	int ret, ret2;

	ret = regmap_set_bits(b->qg, b->qg_base + QG_DATA_CTL2,
			      QG_BURST_AVG_HOLD_FOR_READ);
	if (ret)
		return ret;
	ret = regmap_bulk_read(b->qg, b->qg_base + QG_LAST_BURST_AVG_I_DATA0,
			       &raw, sizeof(raw));
	ret2 = regmap_clear_bits(b->qg, b->qg_base + QG_DATA_CTL2,
				 QG_BURST_AVG_HOLD_FOR_READ);
	if (ret)
		return ret;
	if (ret2)
		return ret2;

	*ua = -div_s64((s64)(s16)le16_to_cpu(raw) * b->qg_na_per_lsb, 1000);
	return 0;
}

static int barbet_battery_get_qgauge(struct device *dev,
				     struct barbet_battery *b)
{
	struct of_phandle_args args;
	struct spmi_device *sdev;
	unsigned int subtype;
	int ret;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "google,qgauge",
					       1, 0, &args);
	if (ret)
		return ret == -ENOENT ? 0 : ret;

	sdev = spmi_find_device_by_of_node(args.np);
	of_node_put(args.np);
	if (!sdev)
		return -EPROBE_DEFER;
	b->qg = dev_get_regmap(&sdev->dev, NULL);
	put_device(&sdev->dev);
	if (!b->qg)
		return -EPROBE_DEFER;
	b->qg_base = args.args[0];

	ret = regmap_read(b->qg, b->qg_base + QG_PERPH_SUBTYPE, &subtype);
	if (ret)
		return ret;
	/* The 5 A ADC has twice the 10 A one's resolution. */
	b->qg_na_per_lsb = subtype == QG_ADC_IBAT_5A ? 152588 : 305176;
	return 0;
}

static int barbet_battery_capacity(struct barbet_battery *b, int uv)
{
	struct power_supply_battery_info *info = READ_ONCE(b->info);
	int cap, current_ua;

	/*
	 * The OCV table is open-circuit voltage, while vbat_sns is the
	 * terminal voltage. Subtract the drop across the cell's internal
	 * resistance: current is negative while discharging, so this raises
	 * the voltage, and positive while charging, so it lowers it.
	 */
	if (info && info->factory_internal_resistance_uohm && b->qg &&
	    !barbet_battery_current(b, &current_ua))
		uv -= div_s64((s64)current_ua *
			      info->factory_internal_resistance_uohm, 1000000);

	if (info && info->ocv_table_size[0] > 0) {
		cap = power_supply_batinfo_ocv2cap(info, uv, 25);
		if (cap >= 0)
			return cap;
	}
	if (uv <= (int)b->min_uv)
		return 0;
	if (uv >= (int)b->max_uv)
		return 100;
	return (uv - b->min_uv) * 100 / (b->max_uv - b->min_uv);
}

static int barbet_battery_voltage(struct barbet_battery *b, int *uv)
{
	return iio_read_channel_processed(b->vbat, uv);
}

static int barbet_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct barbet_battery *b = power_supply_get_drvdata(psy);
	struct power_supply *chg;
	int uv, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = barbet_battery_voltage(b, &uv);
		if (ret)
			return ret;
		val->intval = uv;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!b->qg)
			return -ENODATA;
		return barbet_battery_current(b, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = barbet_battery_voltage(b, &uv);
		if (ret)
			return ret;
		val->intval = barbet_battery_capacity(b, uv);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		chg = power_supply_get_by_name("pm7250b-usb");
		if (!chg) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}
		ret = power_supply_get_property(chg, POWER_SUPPLY_PROP_STATUS, val);
		power_supply_put(chg);
		return ret;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property barbet_battery_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
};

static const struct power_supply_desc barbet_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = barbet_battery_props,
	.num_properties = ARRAY_SIZE(barbet_battery_props),
	.get_property = barbet_battery_get_property,
	/* The status comes from the charger: pass its changes on */
	.external_power_changed = power_supply_changed,
};

static int barbet_battery_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = {};
	struct power_supply_battery_info *info;
	struct barbet_battery *b;
	struct power_supply *psy;
	int ret;

	b = devm_kzalloc(&pdev->dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;

	b->vbat = devm_iio_channel_get(&pdev->dev, NULL);
	if (IS_ERR(b->vbat))
		return dev_err_probe(&pdev->dev, PTR_ERR(b->vbat),
				     "cannot get vbat_sns channel\n");

	ret = barbet_battery_get_qgauge(&pdev->dev, b);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "cannot reach the QGauge\n");

	if (device_property_read_u32(&pdev->dev, "voltage-min-microvolt",
				     &b->min_uv))
		b->min_uv = 3200000;
	if (device_property_read_u32(&pdev->dev, "voltage-max-microvolt",
				     &b->max_uv))
		b->max_uv = 4350000;

	cfg.drv_data = b;
	cfg.fwnode = dev_fwnode(&pdev->dev);

	psy = devm_power_supply_register(&pdev->dev, &barbet_battery_desc, &cfg);
	if (IS_ERR(psy))
		return dev_err_probe(&pdev->dev, PTR_ERR(psy),
				     "cannot register battery supply\n");

	/* Without a monitored-battery the linear window stands in. */
	if (!power_supply_get_battery_info(psy, &info))
		WRITE_ONCE(b->info, info);
	else
		dev_info(&pdev->dev, "no battery curve, using a linear window\n");

	return 0;
}

static const struct of_device_id barbet_battery_of_match[] = {
	{ .compatible = "google,barbet-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, barbet_battery_of_match);

static struct platform_driver barbet_battery_driver = {
	.probe = barbet_battery_probe,
	.driver = {
		.name = "barbet-battery",
		.of_match_table = barbet_battery_of_match,
	},
};
module_platform_driver(barbet_battery_driver);

MODULE_DESCRIPTION("Google Pixel 5a battery gauge");
MODULE_LICENSE("GPL");

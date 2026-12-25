// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5602 fuel gauge
 *
 * The gauge keeps the battery model that Android configured as long as the
 * battery is connected (FG_OP_STATUS bit 4): we only read it out. It forgets
 * it when the battery ran flat or was replaced, then it is set up again like
 * Motorola's driver does. Register layout, conversions and that setup are from
 * Motorola's downstream sm5602_fg_mmi driver.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#define SM5602_REG_DEVICE_ID	0x00
#define SM5602_REG_CNTL		0x01
#define SM5602_REG_STATUS	0x04
#define SM5602_REG_SOC		0x05
#define SM5602_REG_OCV		0x06
#define SM5602_REG_VOLTAGE	0x07
#define SM5602_REG_CURRENT	0x08
#define SM5602_REG_TEMP_IN	0x09
#define SM5602_REG_TEMP_EX	0x0a
#define SM5602_REG_SOC_CYCLE	0x0b
#define SM5602_REG_FG_OP_STATUS	0x11
#define SM5602_REG_TOPOFF_SOC	0x12
#define SM5602_REG_PARAM_CTRL	0x13
#define SM5602_REG_CYCLE_CFG	0x15
#define SM5602_REG_VIT_PERIOD	0x1a
#define SM5602_REG_CURRENT_RATE	0x1b
#define SM5602_REG_PARAM_VER	0x1e
#define SM5602_REG_ALPHA	0x20
#define SM5602_REG_BETA		0x21
#define SM5602_REG_RS		0x24
#define SM5602_REG_RS_1		0x25
#define SM5602_REG_RS_2		0x26
#define SM5602_REG_RS_3		0x27
#define SM5602_REG_RS_0		0x29
#define SM5602_REG_BAT_CAP	0x62
#define SM5602_REG_VOLT_CAL	0x70
#define SM5602_REG_CURR_OFFSET	0x75
#define SM5602_REG_CURR_SLOPE	0x76
#define SM5602_REG_MISC		0x90
#define SM5602_REG_RESET	0x91
#define SM5602_REG_RSNS_SEL	0x95
#define SM5602_REG_AGING_CTRL	0x9c
#define SM5602_REG_TABLE0	0xa0
#define SM5602_REG_TABLE1	0xb8
#define SM5602_REG_TABLE2	0xd0

#define SM5602_SIGN		BIT(15)
#define SM5602_STATUS_PRESENT	BIT(9)
#define SM5602_OP_INITIALIZED	BIT(4)
#define SM5602_OP_UNLOCKED	GENMASK(1, 0)
#define SM5602_CYCLE_MASK	GENMASK(8, 0)
#define SM5602_CNTL_EN_TEMP_EX	BIT(10)
#define SM5602_CNTL_EN_BATT_DET	BIT(11)
#define SM5602_SOFT_RESET	0x00a6
/* table number 0, length 24 */
#define SM5602_PARAM_UNLOCK	0x3717
#define SM5602_PARAM_LOCK	0x0017

#define SM5602_TABLE_LEN	24
#define SM5602_TABLE2_LEN	8

/* After the setup, wait this long for the first readings */
#define SM5602_SETTLE_MS	3000

/* Motorola's "sm5602-nd50-atl-5000mah", its default for the Moto G42 */
static const u16 sm5602_table0[SM5602_TABLE_LEN] = {
	0x1400, 0x1b2c, 0x1c60, 0x1d12, 0x1d5e, 0x1d84, 0x1d8b, 0x1d98,
	0x1db9, 0x1e00, 0x1e45, 0x1e73, 0x1eaf, 0x1f05, 0x1f75, 0x1fb3,
	0x200b, 0x20da, 0x218a, 0x2208, 0x225f, 0x22fe, 0x234d, 0x24cc,
};

static const u16 sm5602_table1[SM5602_TABLE_LEN] = {
	0x0000, 0x0067, 0x01ed, 0x0373, 0x0477, 0x0702, 0x090a, 0x0b95,
	0x0d9d, 0x1438, 0x1bd8, 0x2377, 0x2b16, 0x32b5, 0x37ca, 0x3a55,
	0x3f69, 0x4993, 0x5132, 0x5647, 0x59d6, 0x60f3, 0x6400, 0x64e6,
};

static const u16 sm5602_table2[SM5602_TABLE2_LEN] = {
	0x1925, 0x1516, 0x1213, 0x1011, 0x0f0f, 0x0e0f, 0x0e0e, 0x0d0d,
};

static const struct reg_sequence sm5602_setup_first[] = {
	{ SM5602_REG_VIT_PERIOD, 0x315a },
	{ SM5602_REG_AGING_CTRL, 0x0121 },
	{ SM5602_REG_CYCLE_CFG, 0x7000 },
	{ SM5602_REG_RSNS_SEL, 0x0000 },
};

static const struct reg_sequence sm5602_setup_last[] = {
	{ SM5602_REG_RS, 0x005f },
	{ SM5602_REG_ALPHA, 0x00cc },
	{ SM5602_REG_BETA, 0x0025 },
	{ SM5602_REG_RS_0, 0x0050 },
	{ SM5602_REG_RS_1, 0x010a },
	{ SM5602_REG_RS_2, 0x3800 },
	{ SM5602_REG_RS_3, 0x0048 },
	{ SM5602_REG_CURRENT_RATE, 0x0003 },
	{ SM5602_REG_VOLT_CAL, 0x8000 },
	{ SM5602_REG_CURR_OFFSET, 0x0000 },
	{ SM5602_REG_CURR_SLOPE, 0x8080 },
	{ SM5602_REG_BAT_CAP, 0x275c },
	{ SM5602_REG_MISC, 0x0800 },
	{ SM5602_REG_TOPOFF_SOC, 0x0007 },
};

/* Common and battery parameter version, marks what the gauge is set up with */
#define SM5602_PARAM_VERSION	0x0405
#define SM5602_PARAM_COMMON	GENMASK(15, 8)
#define SM5602_PARAM_BATTERY	GENMASK(7, 0)

/*
 * Battery NTC readings (TEMPERATURE_EX, signed) at -20..80 degC in 1 degC
 * steps, from the "thermal_table" of Motorola's ND50 battery profiles (the
 * same for both cell vendors).
 */
#define SM5602_NTC_MIN_DEGC	-20
static const s16 sm5602_ntc_table[] = {
	17243, 15959, 14691, 13446, 12229, 11035, 9864, 8704,
	7587, 6450, 5428, 4424, 3398, 2414, 1440, 500,
	-2515, -3396, -4248, -5112, -5920, -6702, -7460, -8196,
	-8909, -9597, -10267, -10914, -11537, -12142, -12726, -13294,
	-13841, -14365, -14876, -15368, -15843, -16303, -16745, -17175,
	-17587, -17982, -18368, -18737, -19095, -19441, -19774, -20097,
	-20407, -20706, -20995, -21276, -21545, -21803, -22051, -22293,
	-22523, -22754, -22968, -23177, -23376, -23571, -23761, -23939,
	-24114, -24284, -24446, -24601, -24752, -24900, -25045, -25181,
	-25312, -25439, -25561, -25681, -25797, -25908, -26014, -26118,
	-26218, -26312, -26402, -26491, -26578, -26662, -26742, -26819,
	-26894, -26966, -27035, -27103, -27169, -27233, -27295, -27355,
	-27413, -27469, -27524, -27577, -27628,
};

struct sm5602_fg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply_battery_info *bat;
	u32 rsense_mohm;
	unsigned long settle_until;
};

static int sm5602_read(struct sm5602_fg *fg, unsigned int reg, unsigned int *val)
{
	int ret = regmap_read(fg->regmap, reg, val);

	if (ret)
		dev_err_ratelimited(fg->dev, "read of 0x%02x failed: %d\n", reg, ret);
	return ret;
}

static int sm5602_sign(unsigned int raw, int magnitude)
{
	return (raw & SM5602_SIGN) ? -magnitude : magnitude;
}

static int sm5602_get_soc_permille(struct sm5602_fg *fg, int *permille)
{
	unsigned int raw;
	int ret = sm5602_read(fg, SM5602_REG_SOC, &raw);

	if (ret)
		return ret;
	/* bits 14..8 integer percent, bits 7..0 fraction (1/256) */
	*permille = sm5602_sign(raw, ((raw >> 8) & 0x7f) * 10 + (raw & 0xff) * 10 / 256);
	return 0;
}

static int sm5602_get_voltage_uv(struct sm5602_fg *fg, unsigned int reg, int *uv)
{
	unsigned int raw;
	int ret = sm5602_read(fg, reg, &raw);

	if (ret)
		return ret;
	/* 2.7 V offset, 1800 mV per 19622 counts */
	*uv = (2700 + sm5602_sign(raw, 1800 * (raw & 0x7fff) / 19622)) * 1000;
	return 0;
}

/* The open-circuit voltage has its own format: 1/2048 V per count */
static int sm5602_get_ocv_uv(struct sm5602_fg *fg, int *uv)
{
	unsigned int raw;
	int ret = sm5602_read(fg, SM5602_REG_OCV, &raw);

	if (ret)
		return ret;
	/* As Motorola's fg_read_ocv() */
	*uv = ((raw & 0x0fff) * 1000 / 2048 + ((raw & 0xf000) >> 11) * 1000) * 1000;
	return 0;
}

/* Positive while charging, negative while discharging */
static int sm5602_get_current_ua(struct sm5602_fg *fg, int *ua)
{
	unsigned int raw;
	int ret = sm5602_read(fg, SM5602_REG_CURRENT, &raw);

	if (ret)
		return ret;
	*ua = sm5602_sign(raw, (raw & 0x7fff) * 1250 / 511 * 1000 / fg->rsense_mohm);
	return 0;
}

/*
 * Set up for this battery, with the NTC input and the battery detection on?
 * Android leaves it like that; a gauge that lost its power has none of it.
 * One set up with older parameters (the boot loader sets it up with version
 * 0x0101 after the battery ran flat, and then never reports a charge) is
 * set up again, as Motorola's fg_check_reg_init_need() does.
 */
static int sm5602_is_set_up(struct sm5602_fg *fg)
{
	const unsigned int en = SM5602_CNTL_EN_TEMP_EX | SM5602_CNTL_EN_BATT_DET;
	unsigned int op, cntl, ver;
	int ret;

	ret = sm5602_read(fg, SM5602_REG_FG_OP_STATUS, &op);
	if (ret)
		return ret;
	ret = sm5602_read(fg, SM5602_REG_CNTL, &cntl);
	if (ret)
		return ret;
	ret = sm5602_read(fg, SM5602_REG_PARAM_VER, &ver);
	if (ret)
		return ret;

	return (op & SM5602_OP_INITIALIZED) && (cntl & en) == en &&
	       FIELD_GET(SM5602_PARAM_COMMON, ver) >=
			FIELD_GET(SM5602_PARAM_COMMON, SM5602_PARAM_VERSION) &&
	       FIELD_GET(SM5602_PARAM_BATTERY, ver) >=
			FIELD_GET(SM5602_PARAM_BATTERY, SM5602_PARAM_VERSION);
}

static int sm5602_is_present(struct sm5602_fg *fg)
{
	unsigned int status;
	int ret = sm5602_read(fg, SM5602_REG_STATUS, &status);

	return ret ?: !!(status & SM5602_STATUS_PRESENT);
}

/*
 * Battery temperature in tenths of a degree Celsius, clamped to -20..80. The
 * charger relies on it: rather report none than one that may be wrong.
 */
static int sm5602_get_temp(struct sm5602_fg *fg, int *decidegc)
{
	const int n = ARRAY_SIZE(sm5602_ntc_table);
	unsigned int raw;
	int i, val, ret;

	ret = sm5602_is_set_up(fg);
	if (ret < 0)
		return ret;
	if (!ret || time_before(jiffies, fg->settle_until))
		return -ENODATA;

	ret = sm5602_is_present(fg);
	if (ret < 0)
		return ret;
	if (!ret)
		return -ENODATA;

	ret = sm5602_read(fg, SM5602_REG_TEMP_EX, &raw);
	if (ret)
		return ret;
	/*
	 * Nothing converted yet, or what downstream takes for an invalid
	 * conversion (and uses as 0)
	 */
	if (!raw || (raw >= 0x8000 && raw <= 0x823b))
		return -ENODATA;

	/* The readings fall as the temperature rises */
	val = (s16)raw;
	if (val >= sm5602_ntc_table[0]) {
		*decidegc = SM5602_NTC_MIN_DEGC * 10;
		return 0;
	}
	for (i = 1; i < n; i++)
		if (val >= sm5602_ntc_table[i])
			break;
	if (i == n) {
		*decidegc = (SM5602_NTC_MIN_DEGC + n - 1) * 10;
		return 0;
	}

	*decidegc = (SM5602_NTC_MIN_DEGC + i - 1) * 10 +
		    DIV_ROUND_CLOSEST((sm5602_ntc_table[i - 1] - val) * 10,
				      sm5602_ntc_table[i - 1] - sm5602_ntc_table[i]);
	return 0;
}

static int sm5602_get_status(struct sm5602_fg *fg, int *status)
{
	int ua, permille, ret;

	ret = sm5602_get_current_ua(fg, &ua);
	if (ret)
		return ret;
	ret = sm5602_get_soc_permille(fg, &permille);
	if (ret)
		return ret;

	if (ua > 20000)
		*status = POWER_SUPPLY_STATUS_CHARGING;
	else if (permille >= 1000)
		*status = POWER_SUPPLY_STATUS_FULL;
	else if (ua < -20000)
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	else
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	return 0;
}

static int sm5602_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct sm5602_fg *fg = power_supply_get_drvdata(psy);
	struct power_supply_battery_info *bat;
	unsigned int raw;
	int permille;
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = sm5602_get_status(fg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = sm5602_is_present(fg);
		if (ret < 0)
			return ret;
		val->intval = ret;
		ret = 0;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = sm5602_get_soc_permille(fg, &permille);
		if (ret)
			return ret;
		val->intval = clamp(DIV_ROUND_CLOSEST(permille, 10), 0, 100);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sm5602_get_voltage_uv(fg, SM5602_REG_VOLTAGE, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		ret = sm5602_get_ocv_uv(fg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sm5602_get_current_ua(fg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = sm5602_get_temp(fg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		ret = sm5602_read(fg, SM5602_REG_SOC_CYCLE, &raw);
		if (ret)
			return ret;
		val->intval = raw & SM5602_CYCLE_MASK;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		/* Registered before the battery info: pairs with sm5602_probe() */
		bat = smp_load_acquire(&fg->bat);
		if (!bat || bat->charge_full_design_uah <= 0)
			return -ENODATA;
		val->intval = bat->charge_full_design_uah;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		/* Likewise */
		bat = smp_load_acquire(&fg->bat);
		if (!bat || bat->voltage_max_design_uv <= 0)
			return -ENODATA;
		val->intval = bat->voltage_max_design_uv;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static const enum power_supply_property sm5602_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
};

static const struct power_supply_desc sm5602_desc = {
	.name = "sm5602-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm5602_properties,
	.num_properties = ARRAY_SIZE(sm5602_properties),
	.get_property = sm5602_get_property,
};

static const struct regmap_config sm5602_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_LITTLE,
	.max_register = 0xff,
};

static int sm5602_write_table(struct sm5602_fg *fg, unsigned int reg,
			      const u16 *table, int len)
{
	int i, ret;

	for (i = 0; i < len; i++) {
		ret = regmap_write(fg->regmap, reg + i, table[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int sm5602_write_setup(struct sm5602_fg *fg)
{
	const unsigned int en = SM5602_CNTL_EN_TEMP_EX | SM5602_CNTL_EN_BATT_DET;
	int ret;

	ret = regmap_multi_reg_write(fg->regmap, sm5602_setup_first,
				     ARRAY_SIZE(sm5602_setup_first));
	if (ret)
		return ret;
	ret = sm5602_write_table(fg, SM5602_REG_TABLE0, sm5602_table0,
				 SM5602_TABLE_LEN);
	if (ret)
		return ret;
	ret = sm5602_write_table(fg, SM5602_REG_TABLE1, sm5602_table1,
				 SM5602_TABLE_LEN);
	if (ret)
		return ret;
	ret = sm5602_write_table(fg, SM5602_REG_TABLE2, sm5602_table2,
				 SM5602_TABLE2_LEN);
	if (ret)
		return ret;
	ret = regmap_multi_reg_write(fg->regmap, sm5602_setup_last,
				     ARRAY_SIZE(sm5602_setup_last));
	if (ret)
		return ret;
	ret = regmap_update_bits(fg->regmap, SM5602_REG_CNTL, en, en);
	if (ret)
		return ret;
	return regmap_write(fg->regmap, SM5602_REG_PARAM_VER,
			    SM5602_PARAM_VERSION);
}

/*
 * Reset the gauge and load the battery model, in the order of Motorola's
 * fg_init(). Its interrupt and alarm settings are left out: neither driver
 * uses the interrupt.
 */
static int sm5602_setup(struct sm5602_fg *fg)
{
	unsigned int op;
	int i, ret;

	ret = regmap_write(fg->regmap, SM5602_REG_RESET, SM5602_SOFT_RESET);
	if (ret)
		return ret;
	msleep(600);

	for (i = 0; i < 4; i++) {
		ret = regmap_write(fg->regmap, SM5602_REG_PARAM_CTRL,
				   SM5602_PARAM_UNLOCK);
		if (ret)
			return ret;
		msleep(60);
		ret = regmap_read(fg->regmap, SM5602_REG_FG_OP_STATUS, &op);
		if (!ret && (op & SM5602_OP_UNLOCKED) == SM5602_OP_UNLOCKED)
			break;
	}
	if (i == 4)
		return ret ?: -ETIMEDOUT;

	ret = sm5602_write_setup(fg);
	msleep(20);
	if (ret) {
		regmap_write(fg->regmap, SM5602_REG_PARAM_CTRL,
			     SM5602_PARAM_LOCK);
		return ret;
	}
	ret = regmap_write(fg->regmap, SM5602_REG_PARAM_CTRL,
			   SM5602_PARAM_LOCK);
	if (ret)
		return ret;
	msleep(160);

	ret = sm5602_is_set_up(fg);
	if (ret < 0)
		return ret;

	return ret ? 0 : -EIO;
}

/* Only a gauge that keeps saying so is set up again: it loses its state */
static void sm5602_check_setup(struct sm5602_fg *fg)
{
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = sm5602_is_set_up(fg);
		if (ret)
			return;
		msleep(50);
	}

	dev_warn(fg->dev, "gauge lost its setup, loading the battery model\n");
	for (i = 0; i < 3; i++) {
		ret = sm5602_setup(fg);
		if (!ret)
			break;
		dev_err(fg->dev, "failed to set up the gauge: %d\n", ret);
	}
	fg->settle_until = jiffies + msecs_to_jiffies(SM5602_SETTLE_MS);
}

static int sm5602_probe(struct i2c_client *client)
{
	struct power_supply_battery_info *bat;
	struct power_supply_config cfg = {};
	struct device *dev = &client->dev;
	struct sm5602_fg *fg;
	unsigned int id;
	int i, ret;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;
	fg->dev = dev;

	fg->regmap = devm_regmap_init_i2c(client, &sm5602_regmap_config);
	if (IS_ERR(fg->regmap))
		return dev_err_probe(dev, PTR_ERR(fg->regmap), "regmap init failed\n");

	/* Without the gauge there is no charging: don't give up too early */
	for (i = 0; i < 3; i++) {
		ret = regmap_read(fg->regmap, SM5602_REG_DEVICE_ID, &id);
		if (!ret)
			break;
		msleep(100);
	}
	if (ret)
		return dev_err_probe(dev, ret, "no response from the gauge\n");

	fg->settle_until = jiffies;
	sm5602_check_setup(fg);

	/* Current divisor as downstream uses it for "sm,rsns = <0>" (Moto G42) */
	fg->rsense_mohm = 5;

	cfg.drv_data = fg;
	cfg.fwnode = dev_fwnode(dev);
	fg->psy = devm_power_supply_register(dev, &sm5602_desc, &cfg);
	if (IS_ERR(fg->psy))
		return dev_err_probe(dev, PTR_ERR(fg->psy), "failed to register power supply\n");

	ret = power_supply_get_battery_info(fg->psy, &bat);
	if (ret)
		return dev_err_probe(dev, ret, "missing monitored-battery\n");
	/* Its contents before the pointer, for sm5602_get_property() */
	smp_store_release(&fg->bat, bat);

	dev_info(dev, "SM5602 (id 0x%04x)\n", id);
	return 0;
}

static const struct of_device_id sm5602_of_match[] = {
	{ .compatible = "siliconmitus,sm5602" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5602_of_match);

static const struct i2c_device_id sm5602_id[] = {
	{ "sm5602" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5602_id);

static struct i2c_driver sm5602_driver = {
	.driver = {
		.name = "sm5602-fg",
		.of_match_table = sm5602_of_match,
	},
	.probe = sm5602_probe,
	.id_table = sm5602_id,
};
module_i2c_driver(sm5602_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5602 fuel gauge");
MODULE_LICENSE("GPL");

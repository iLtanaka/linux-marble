// SPDX-License-Identifier: GPL-2.0-only
/*
 * ROHM BU27030NUC ambient light sensor driver
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define BU27030_REG_SYSTEM_CONTROL	0x40
#define BU27030_SW_RESET		BIT(7)
#define BU27030_PART_ID_MASK		GENMASK(5, 0)
#define BU27030_PART_ID			0x12

#define BU27030_REG_MODE_CONTROL1	0x41
#define BU27030_MEAS_MODE_100MS		0x00

#define BU27030_REG_MODE_CONTROL2	0x42
#define BU27030_GAIN_1X_REG		0x22
#define BU27030_GAIN_32X_REG		0xaa
#define BU27030_GAIN_256X_REG		0xcc

#define BU27030_REG_MODE_CONTROL3	0x43
#define BU27030_MEAS_EN			BIT(0)
#define BU27030_VALID			BIT(7)

#define BU27030_REG_DATA0_LSB		0x50
#define BU27030_REG_DATA1_LSB		0x52
#define BU27030_REG_MANUFACTURER_ID	0x92
#define BU27030_MANUFACTURER_ID		0xe0

struct bu27030_gain {
	u16 factor;
	u8 regval;
};

static const struct bu27030_gain bu27030_gains[] = {
	{ 1,	BU27030_GAIN_1X_REG },
	{ 32,	BU27030_GAIN_32X_REG },
	{ 256,	BU27030_GAIN_256X_REG },
};

struct bu27030_data {
	struct regmap *regmap;
	/* Serializes sensor reads, auto-gain updates, and PM transitions. */
	struct mutex lock;
	unsigned int gain_idx;
	bool gain_settling;
};

static const struct regmap_config bu27030_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = BU27030_REG_MANUFACTURER_ID,
};

static const struct iio_chan_spec bu27030_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	},
	{
		.type = IIO_INTENSITY,
		.indexed = 1,
		.channel = 0,
		.address = BU27030_REG_DATA0_LSB,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
	{
		.type = IIO_INTENSITY,
		.indexed = 1,
		.channel = 1,
		.address = BU27030_REG_DATA1_LSB,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

static int bu27030_configure(struct bu27030_data *data)
{
	int ret;

	ret = regmap_write(data->regmap, BU27030_REG_MODE_CONTROL1,
			   BU27030_MEAS_MODE_100MS);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, BU27030_REG_MODE_CONTROL2,
			   bu27030_gains[data->gain_idx].regval);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, BU27030_REG_MODE_CONTROL3,
			   BU27030_MEAS_EN);
	if (!ret)
		data->gain_settling = true;

	return ret;
}

static int bu27030_read_light(struct bu27030_data *data, int *val)
{
	__le16 raw[2];
	u32 d0, d1, gain, peak;
	u64 d0_norm, d1_norm, d1_adj, num, ir, base_e5, ratio_e3;
	s64 factor_e3;
	unsigned int next_idx;
	int ret;

	if (data->gain_settling) {
		unsigned int ctrl3;

		ret = regmap_read_poll_timeout(data->regmap,
					       BU27030_REG_MODE_CONTROL3,
					       ctrl3, ctrl3 & BU27030_VALID,
					       10000, 150000);
		if (ret)
			return ret;
		data->gain_settling = false;
	}

	ret = regmap_bulk_read(data->regmap, BU27030_REG_DATA0_LSB,
			       raw, sizeof(raw));
	if (ret)
		return ret;

	d0 = le16_to_cpu(raw[0]);
	d1 = le16_to_cpu(raw[1]);
	gain = bu27030_gains[data->gain_idx].factor;

	/*
	 * Normalize counts to 256x gain at 100 ms integration time and apply
	 * the behind-bezel two-channel lux curve (visible+IR minus IR with
	 * piecewise ratio correction across light sources).
	 */
	if (d0 == 0) {
		*val = 0;
	} else {
		d0_norm = div_u64((u64)d0 * 256, gain);
		d1_norm = div_u64((u64)d1 * 256, gain);
		d1_adj = d1_norm + 2;

		num = d0_norm * 45640ULL;
		ir = d1_adj * 8934ULL;
		if (num <= ir) {
			*val = 0;
		} else {
			base_e5 = num - ir;
			ratio_e3 = div64_u64(d1_adj * 1000ULL, max_t(u64, d0_norm, 1));
			if (ratio_e3 < 305)
				factor_e3 = 1000LL + div_s64(((s64)ratio_e3 - 305) * 6560LL, 1000);
			else if (ratio_e3 < 330)
				factor_e3 = 1000LL;
			else if (ratio_e3 < 370)
				factor_e3 = 1000LL + div_s64(((s64)ratio_e3 - 330) * 2500LL, 1000);
			else
				factor_e3 = 1000LL - div_s64(((s64)ratio_e3 - 528) * 635LL, 1000);

			factor_e3 = clamp_t(s64, factor_e3, 350LL, 1500LL);
			*val = DIV_ROUND_CLOSEST_ULL(base_e5 * (u64)factor_e3,
						     100000000U);
		}
	}

	peak = max(d0, d1);
	next_idx = data->gain_idx;
	if (peak > 45000 && next_idx > 0)
		next_idx--;
	else if (peak < 500 && next_idx + 1 < ARRAY_SIZE(bu27030_gains))
		next_idx++;

	if (next_idx != data->gain_idx) {
		if (!regmap_write(data->regmap, BU27030_REG_MODE_CONTROL3, 0)) {
			int gret = regmap_write(data->regmap,
						BU27030_REG_MODE_CONTROL2,
						bu27030_gains[next_idx].regval);
			if (!regmap_write(data->regmap,
					  BU27030_REG_MODE_CONTROL3,
					  BU27030_MEAS_EN)) {
				if (!gret)
					data->gain_idx = next_idx;
				data->gain_settling = true;
			}
		}
	}

	return IIO_VAL_INT;
}

static int bu27030_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct bu27030_data *data = iio_priv(indio_dev);
	__le16 raw;
	int ret;

	mutex_lock(&data->lock);
	switch (chan->type) {
	case IIO_LIGHT:
		if (mask != IIO_CHAN_INFO_PROCESSED) {
			ret = -EINVAL;
			break;
		}
		ret = bu27030_read_light(data, val);
		break;
	case IIO_INTENSITY:
		if (mask != IIO_CHAN_INFO_RAW) {
			ret = -EINVAL;
			break;
		}
		ret = regmap_bulk_read(data->regmap, chan->address,
				       &raw, sizeof(raw));
		if (!ret) {
			*val = le16_to_cpu(raw);
			ret = IIO_VAL_INT;
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&data->lock);

	return ret;
}

static const struct iio_info bu27030_info = {
	.read_raw = bu27030_read_raw,
};

static void bu27030_power_off(void *arg)
{
	struct bu27030_data *data = arg;

	regmap_write(data->regmap, BU27030_REG_MODE_CONTROL3, 0);
}

static int bu27030_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct bu27030_data *data;
	unsigned int part_id, mfg_id;
	int ret;

	ret = devm_regulator_get_enable_optional(dev, "vdd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable vdd\n");

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	mutex_init(&data->lock);
	data->gain_idx = 2; /* 256x default */

	data->regmap = devm_regmap_init_i2c(client, &bu27030_regmap_config);
	if (IS_ERR(data->regmap))
		return PTR_ERR(data->regmap);

	ret = regmap_read(data->regmap, BU27030_REG_SYSTEM_CONTROL, &part_id);
	if (ret)
		return ret;
	if ((part_id & BU27030_PART_ID_MASK) != BU27030_PART_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected part id 0x%02x\n", part_id);

	ret = regmap_read(data->regmap, BU27030_REG_MANUFACTURER_ID, &mfg_id);
	if (ret)
		return ret;
	if (mfg_id != BU27030_MANUFACTURER_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected manufacturer id 0x%02x\n",
				     mfg_id);

	ret = regmap_write(data->regmap, BU27030_REG_SYSTEM_CONTROL,
			   BU27030_SW_RESET);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = bu27030_configure(data);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, bu27030_power_off, data);
	if (ret)
		return ret;

	i2c_set_clientdata(client, data);

	indio_dev->name = "bu27030";
	indio_dev->info = &bu27030_info;
	indio_dev->channels = bu27030_channels;
	indio_dev->num_channels = ARRAY_SIZE(bu27030_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static int bu27030_suspend(struct device *dev)
{
	struct bu27030_data *data = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&data->lock);
	ret = regmap_write(data->regmap, BU27030_REG_MODE_CONTROL3, 0);
	mutex_unlock(&data->lock);

	return ret;
}

static int bu27030_resume(struct device *dev)
{
	struct bu27030_data *data = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&data->lock);
	ret = bu27030_configure(data);
	mutex_unlock(&data->lock);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bu27030_pm_ops, bu27030_suspend,
				bu27030_resume);

static const struct of_device_id bu27030_of_match[] = {
	{ .compatible = "rohm,bu27030" },
	{ }
};
MODULE_DEVICE_TABLE(of, bu27030_of_match);

static const struct i2c_device_id bu27030_id[] = {
	{ "bu27030" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bu27030_id);

static struct i2c_driver bu27030_driver = {
	.driver = {
		.name = "rohm-bu27030",
		.of_match_table = bu27030_of_match,
		.pm = pm_sleep_ptr(&bu27030_pm_ops),
	},
	.probe = bu27030_probe,
	.id_table = bu27030_id,
};
module_i2c_driver(bu27030_driver);

MODULE_DESCRIPTION("ROHM BU27030NUC ambient light sensor driver");
MODULE_LICENSE("GPL");

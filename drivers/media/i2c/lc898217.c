// SPDX-License-Identifier: GPL-2.0
/*
 * ON Semiconductor LC898217 / LC898217XC closed-loop Hall voice coil motor
 * driver.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define LC898217_REG_POS_MSB		0x84
#define LC898217_REG_POS_LSB		0x85
#define LC898217_REG_STBY_96		0x96
#define LC898217_REG_STBY_98		0x98
#define LC898217_REG_WAKE_A1		0xa1
#define LC898217_REG_STATUS		0xb3
#define LC898217_REG_CAL_LOAD		0xe0
#define LC898217_REG_CHIP_ID		0xf0
#define LC898217_REG_STBY_F6		0xf6

#define LC898217_CHIP_ID		0x72
#define LC898217_FOCUS_STEPS		1

struct lc898217_chip {
	const char * const *supply_names;
	unsigned int max_focus_pos;
	unsigned int default_focus;
	unsigned int power_on_delay_us;
	bool init_sequence;
	bool autosuspend;
};

static const char * const lc898217_supply_names[] = {
	"vdd",
	"vio",
};

static const char * const lc898217xc_supply_names[] = {
	"vdd",
	"vana",
};

static const struct lc898217_chip lc898217_chip = {
	.supply_names = lc898217_supply_names,
	.max_focus_pos = 1023,
	.default_focus = 512,
	.power_on_delay_us = 12000,
	.init_sequence = true,
};

static const struct lc898217_chip lc898217xc_chip = {
	.supply_names = lc898217xc_supply_names,
	.max_focus_pos = 2047,
	.default_focus = 0,
	.power_on_delay_us = 8000,
	.autosuspend = true,
};

struct lc898217_device {
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_subdev sd;
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898217_supply_names)];
	const struct lc898217_chip *chip;
	struct v4l2_ctrl *focus;
	unsigned int num_supplies;
	bool calibrated;
	bool initialized;
};

static inline struct lc898217_device *to_lc898217(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct lc898217_device, ctrls);
}

static inline struct lc898217_device *sd_to_lc898217(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898217_device, sd);
}

static int lc898217_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	int ret;

	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret < 0)
		return ret;
	return ret == sizeof(buf) ? 0 : -EIO;
}

static int lc898217_read_reg(struct i2c_client *client, u8 reg, u8 *val)
{
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = 1,
			.buf = val,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int lc898217_set_position(struct lc898217_device *vcm, u16 pos)
{
	struct i2c_client *client = v4l2_get_subdevdata(&vcm->sd);
	int ret;

	ret = lc898217_write_reg(client, LC898217_REG_POS_MSB, (pos >> 8) & 0x07);
	if (ret)
		return ret;
	return lc898217_write_reg(client, LC898217_REG_POS_LSB, pos & 0xff);
}

/* The XC loads its Hall coefficients on the first move after power-up. */
static int lc898217xc_set_position(struct lc898217_device *vcm, u16 pos)
{
	struct i2c_client *client = v4l2_get_subdevdata(&vcm->sd);
	u8 buf[] = { LC898217_REG_POS_MSB, pos >> 8, pos };
	int ret, timeout;
	u8 status;

	if (!vcm->initialized) {
		ret = lc898217_write_reg(client, LC898217_REG_CAL_LOAD, 1);
		if (ret)
			return ret;

		fsleep(8000);
		timeout = read_poll_timeout(lc898217_read_reg, ret,
					    ret || !(status & GENMASK(7, 5)),
					    1000, 200000, false, client,
					    LC898217_REG_STATUS, &status);
		if (ret)
			return ret;
		if (timeout)
			return timeout;

		vcm->initialized = true;
	}

	/* The ten-bit target must be sent in one transfer. */
	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret < 0)
		return ret;
	return ret == sizeof(buf) ? 0 : -EIO;
}

static int lc898217_hw_init(struct lc898217_device *vcm)
{
	struct i2c_client *client = v4l2_get_subdevdata(&vcm->sd);
	u8 id = 0, status = 0;
	int ret;

	if (!vcm->calibrated) {
		ret = lc898217_write_reg(client, LC898217_REG_STBY_F6, 0x00);
		if (ret)
			return ret;
		ret = lc898217_write_reg(client, LC898217_REG_STBY_96, 0x20);
		if (ret)
			return ret;
		ret = lc898217_write_reg(client, LC898217_REG_STBY_98, 0x00);
		if (ret)
			return ret;
	}

	ret = lc898217_read_reg(client, LC898217_REG_CHIP_ID, &id);
	if (ret)
		return ret;
	if (id != LC898217_CHIP_ID) {
		dev_err(&client->dev, "unexpected chip id 0x%02x\n", id);
		return -ENODEV;
	}

	if (vcm->calibrated)
		return 0;

	ret = lc898217_write_reg(client, LC898217_REG_CAL_LOAD, 0x01);
	if (ret)
		return ret;

	ret = read_poll_timeout(lc898217_read_reg, ret,
				ret || status == 0,
				20000, 400000, true,
				client, LC898217_REG_STATUS, &status);
	if (ret)
		dev_warn(&client->dev, "calibration load poll timeout (0x%02x)\n", status);

	ret = lc898217_write_reg(client, LC898217_REG_WAKE_A1, 0x02);
	if (ret)
		return ret;
	usleep_range(2000, 3000);

	return 0;
}

static int lc898217_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898217_device *vcm = to_lc898217(ctrl);
	struct i2c_client *client = v4l2_get_subdevdata(&vcm->sd);
	int ret = 0;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	if (pm_runtime_get_if_in_use(&client->dev) <= 0)
		return vcm->calibrated ? -EHOSTDOWN : 0;

	if (vcm->calibrated)
		ret = lc898217xc_set_position(vcm, ctrl->val);
	else
		lc898217_set_position(vcm, ctrl->val);
	pm_runtime_put(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops lc898217_ctrl_ops = {
	.s_ctrl = lc898217_set_ctrl,
};

static int lc898217_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	if (!sd->ctrl_handler)
		return 0;
	return pm_runtime_resume_and_get(sd->dev);
}

static int lc898217_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	if (!sd->ctrl_handler)
		return 0;
	if (sd_to_lc898217(sd)->calibrated)
		pm_runtime_put_sync(sd->dev);
	else if (sd_to_lc898217(sd)->chip->autosuspend)
		pm_runtime_put_autosuspend(sd->dev);
	else
		pm_runtime_put(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops lc898217_int_ops = {
	.open = lc898217_open,
	.close = lc898217_close,
};

static const struct v4l2_subdev_ops lc898217_ops = { };

static int lc898217_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898217_device *vcm = sd_to_lc898217(sd);
	unsigned int delay = vcm->calibrated ? 12000 : vcm->chip->power_on_delay_us;
	int ret;

	ret = regulator_bulk_enable(vcm->num_supplies, vcm->supplies);
	if (ret)
		return ret;

	usleep_range(delay, delay + 2000);

	if (vcm->calibrated) {
		ret = regulator_get_voltage(vcm->supplies[0].consumer);
		if (ret < 2800000 || ret > 3000000) {
			ret = ret < 0 ? ret : -ERANGE;
			goto disable;
		}
	}

	if (vcm->chip->init_sequence || vcm->calibrated) {
		ret = lc898217_hw_init(vcm);
		if (ret)
			goto disable;
	}

	if (vcm->focus && !vcm->calibrated)
		lc898217_set_position(vcm, vcm->focus->val);

	return 0;

disable:
	regulator_bulk_disable(vcm->num_supplies, vcm->supplies);
	return ret;
}

static int lc898217_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898217_device *vcm = sd_to_lc898217(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);

	if (vcm->calibrated) {
		int ret = regulator_bulk_disable(vcm->num_supplies, vcm->supplies);

		if (!ret)
			vcm->initialized = false;
		return ret;
	}

	if (vcm->chip->init_sequence) {
		lc898217_write_reg(client, LC898217_REG_STBY_98, 0xc0);
		lc898217_write_reg(client, LC898217_REG_STBY_96, 0x28);
		lc898217_write_reg(client, LC898217_REG_STBY_F6, 0x80);
	}

	regulator_bulk_disable(ARRAY_SIZE(lc898217_supply_names),
			       vcm->supplies);

	return 0;
}

static int lc898217xc_limits(struct device *dev, u16 *min, u16 *max)
{
	struct device_node *supply __free(device_node) =
		of_parse_phandle(dev->of_node, "vdd-supply", 0);
	u8 *data __free(kfree) = NULL;
	struct nvmem_cell *cell;
	size_t len;

	/* The XC has no standby sequence. VDD must be switchable. */
	if (!supply || of_property_read_bool(supply, "regulator-always-on"))
		return -EINVAL;

	cell = devm_nvmem_cell_get(dev, "focus");
	if (IS_ERR(cell))
		return PTR_ERR(cell);

	data = nvmem_cell_read(cell, &len);
	if (IS_ERR(data))
		return PTR_ERR(data);
	if (len != 4)
		return -EINVAL;

	*max = get_unaligned_le16(data);
	*min = get_unaligned_le16(data + 2);
	if (!*min || *min >= *max || *max > 1023)
		return -ERANGE;

	return 0;
}

static int lc898217_probe(struct i2c_client *client)
{
	const struct lc898217_chip *chip;
	struct lc898217_device *vcm;
	u16 min = 0, max, def;
	unsigned int i;
	int ret;

	chip = i2c_get_match_data(client);
	if (!chip)
		return -EINVAL;

	vcm = devm_kzalloc(&client->dev, sizeof(*vcm), GFP_KERNEL);
	if (!vcm)
		return -ENOMEM;

	vcm->chip = chip;

	max = chip->max_focus_pos;
	def = chip->default_focus;
	vcm->calibrated = chip == &lc898217xc_chip &&
			  device_property_present(&client->dev, "nvmem-cells");
	vcm->num_supplies = vcm->calibrated ? 1 : ARRAY_SIZE(lc898217_supply_names);
	for (i = 0; i < vcm->num_supplies; i++)
		vcm->supplies[i].supply = chip->supply_names[i];

	ret = devm_regulator_bulk_get(&client->dev, vcm->num_supplies, vcm->supplies);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to get regulators\n");

	v4l2_i2c_subdev_init(&vcm->sd, client, &lc898217_ops);
	vcm->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	vcm->sd.internal_ops = &lc898217_int_ops;

	if (vcm->calibrated) {
		ret = lc898217xc_limits(&client->dev, &min, &max);
		if (ret == -EPROBE_DEFER)
			return ret;
		if (ret) {
			/* CAMSS still needs the ancillary entity for fixed focus. */
			dev_warn(&client->dev, "no focus calibration: %d\n", ret);
			goto register_lens;
		}
		def = min;
	}

	v4l2_ctrl_handler_init(&vcm->ctrls, 1);
	vcm->focus = v4l2_ctrl_new_std(&vcm->ctrls, &lc898217_ctrl_ops,
				       V4L2_CID_FOCUS_ABSOLUTE, min, max,
				       LC898217_FOCUS_STEPS, def);
	if (vcm->ctrls.error) {
		ret = vcm->ctrls.error;
		goto err_ctrl;
	}
	if (vcm->calibrated)
		vcm->focus->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	vcm->sd.ctrl_handler = &vcm->ctrls;

register_lens:
	ret = media_entity_pads_init(&vcm->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrl;

	vcm->sd.entity.function = MEDIA_ENT_F_LENS;

	if (vcm->sd.ctrl_handler) {
		ret = lc898217_runtime_resume(&client->dev);
		if (ret) {
			if (!vcm->calibrated || ret == -EPROBE_DEFER)
				goto err_entity;
			dev_warn(&client->dev, "actuator unavailable: %d\n", ret);
			vcm->sd.ctrl_handler = NULL;
		} else if (vcm->calibrated) {
			ret = lc898217_runtime_suspend(&client->dev);
			if (ret)
				goto err_entity;
		} else {
			pm_runtime_set_active(&client->dev);
			if (chip->autosuspend)
				pm_runtime_get_noresume(&client->dev);
		}
	}
	pm_runtime_enable(&client->dev);

	ret = v4l2_async_register_subdev(&vcm->sd);
	if (ret)
		goto err_pm;

	if (chip->autosuspend && !vcm->calibrated) {
		pm_runtime_set_autosuspend_delay(&client->dev, 1000);
		pm_runtime_use_autosuspend(&client->dev);
		pm_runtime_put_autosuspend(&client->dev);
	} else if (!vcm->calibrated) {
		pm_runtime_idle(&client->dev);
	}
	return 0;

err_pm:
	pm_runtime_disable(&client->dev);
	if (chip->autosuspend && !vcm->calibrated)
		pm_runtime_put_noidle(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		lc898217_runtime_suspend(&client->dev);
err_entity:
	media_entity_cleanup(&vcm->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&vcm->ctrls);
	return ret;
}

static void lc898217_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898217_device *vcm = sd_to_lc898217(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&vcm->ctrls);
	media_entity_cleanup(&sd->entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		lc898217_runtime_suspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id lc898217_of_table[] = {
	{ .compatible = "onnn,lc898217", .data = &lc898217_chip },
	{ .compatible = "onnn,lc898217xc", .data = &lc898217xc_chip },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lc898217_of_table);

static DEFINE_RUNTIME_DEV_PM_OPS(lc898217_pm_ops, lc898217_runtime_suspend,
				 lc898217_runtime_resume, NULL);

static struct i2c_driver lc898217_i2c_driver = {
	.driver = {
		.name = "lc898217",
		.pm = pm_sleep_ptr(&lc898217_pm_ops),
		.of_match_table = lc898217_of_table,
	},
	.probe = lc898217_probe,
	.remove = lc898217_remove,
};
module_i2c_driver(lc898217_i2c_driver);

MODULE_DESCRIPTION("ON Semiconductor LC898217/LC898217XC VCM driver");
MODULE_LICENSE("GPL");

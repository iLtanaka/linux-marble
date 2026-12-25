// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goodix GT9896 (Yellowstone) I2C touchscreen driver
 */

#include <linux/bits.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#define GT9896_MAX_TOUCH		10
#define GT9896_IRQ_HEAD_LEN		8
#define GT9896_COORD_LEN		8
#define GT9896_CHECKSUM_LEN		2
#define GT9896_PRE_READ_LEN		(GT9896_IRQ_HEAD_LEN + \
					 GT9896_COORD_LEN + \
					 GT9896_CHECKSUM_LEN)
#define GT9896_MAX_BUF_LEN		(GT9896_IRQ_HEAD_LEN + \
					 GT9896_MAX_TOUCH * GT9896_COORD_LEN + \
					 GT9896_CHECKSUM_LEN)

#define GT9896_REG_PID			0x4022
#define GT9896_REG_VID			0x402a
#define GT9896_REG_SENSOR_ID		0x402f
#define GT9896_REG_CMD			0x4160
#define GT9896_REG_COOR			0x4180

#define GT9896_EVENT_TOUCH		BIT(7)
#define GT9896_EVENT_REQUEST		BIT(6)
#define GT9896_EVENT_GESTURE		BIT(5)
#define GT9896_TOUCH_COUNT_MASK		GENMASK(3, 0)
#define GT9896_REQUEST_RESET		0x03

#define GT9896_CMD_SLEEP		0x05
#define GT9896_CMD_GESTURE		0x08
/* Yellowstone gesture mask: ~(0xf8 | BIT(1)) enables double-tap only. */
#define GT9896_GESTURE_DOUBLE_TAP_DATA	0x0500
#define GT9896_GESTURE_DOUBLE_TAP	0xcc

#define GT9896_DEFAULT_MAX_X		1080
#define GT9896_DEFAULT_MAX_Y		2400

struct goodix_gt9896 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *avdd;
	struct regulator *vddio;
	struct gpio_desc *reset_gpio;
	struct input_dev *input;
	struct input_dev *gesture_input;
	struct touchscreen_properties props;
	struct drm_panel_follower panel_follower;
	struct work_struct wake_work;
	/* Serializes gesture, suspend, and panel-follower state transitions. */
	struct mutex lock;
	int irq;
	bool suspended;
	bool gesture;
	bool irq_wake;
};

static bool gt9896_checksum_valid(const u8 *data, size_t len)
{
	u16 sum = 0;
	size_t i;

	if (len < GT9896_CHECKSUM_LEN)
		return false;

	for (i = 0; i < len - GT9896_CHECKSUM_LEN; i++)
		sum += data[i];

	return sum == get_unaligned_be16(&data[len - GT9896_CHECKSUM_LEN]);
}

static void gt9896_hw_reset(struct goodix_gt9896 *ts)
{
	if (!ts->reset_gpio)
		return;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(2000, 2500);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(100);
}

static int gt9896_send_cmd(struct goodix_gt9896 *ts, u8 cmd, u16 data)
{
	u8 buf[5];
	u16 sum;

	buf[0] = cmd;
	buf[1] = data >> 8;
	buf[2] = data & 0xff;
	sum = buf[0] + buf[1] + buf[2];
	buf[3] = sum >> 8;
	buf[4] = sum & 0xff;

	return regmap_raw_write(ts->regmap, GT9896_REG_CMD, buf, sizeof(buf));
}

static int gt9896_read_version(struct goodix_gt9896 *ts)
{
	u8 pid[5] = { };
	u8 vid[4] = { };
	unsigned int sensor_id = 0;
	int retry, ret;

	for (retry = 0; retry < 3; retry++) {
		ret = regmap_raw_read(ts->regmap, GT9896_REG_PID, pid, 4);
		if (!ret && isdigit(pid[0]) && isdigit(pid[1]))
			break;
		gt9896_hw_reset(ts);
	}
	if (ret || !isdigit(pid[0]) || !isdigit(pid[1]))
		return ret ? ret : -ENODEV;

	ret = regmap_raw_read(ts->regmap, GT9896_REG_VID, vid, sizeof(vid));
	if (ret)
		return ret;

	ret = regmap_read(ts->regmap, GT9896_REG_SENSOR_ID, &sensor_id);
	if (ret)
		return ret;

	dev_info(ts->dev, "Goodix GT%s firmware %*phN sensor %u\n",
		 pid, (int)sizeof(vid), vid, sensor_id & 0x0f);

	return 0;
}

static void gt9896_report_touches(struct goodix_gt9896 *ts, const u8 *buf,
				  unsigned int count)
{
	const u8 *coord = buf + GT9896_IRQ_HEAD_LEN;
	unsigned int i;

	for (i = 0; i < count; i++, coord += GT9896_COORD_LEN) {
		unsigned int id = (coord[0] >> 4) & 0x0f;
		unsigned int type = coord[0] & 0x0f;
		unsigned int x, y, w;

		if (id >= GT9896_MAX_TOUCH || type == 1 || type == 3)
			continue;

		x = get_unaligned_be16(coord + 2);
		y = get_unaligned_be16(coord + 4);
		w = get_unaligned_be16(coord + 6);

		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->props, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
				 min_t(unsigned int, w, 255));
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void gt9896_handle_gesture(struct goodix_gt9896 *ts)
{
	u8 buf[GT9896_IRQ_HEAD_LEN];
	int ret;

	ret = regmap_raw_read(ts->regmap, GT9896_REG_COOR, buf, sizeof(buf));
	if (!ret && gt9896_checksum_valid(buf, sizeof(buf)) &&
	    (buf[0] & GT9896_EVENT_GESTURE) &&
	    buf[4] == GT9896_GESTURE_DOUBLE_TAP) {
		pm_wakeup_event(ts->dev, 500);
		input_report_key(ts->gesture_input, KEY_WAKEUP, 1);
		input_sync(ts->gesture_input);
		input_report_key(ts->gesture_input, KEY_WAKEUP, 0);
		input_sync(ts->gesture_input);
	} else {
		gt9896_send_cmd(ts, GT9896_CMD_GESTURE,
				GT9896_GESTURE_DOUBLE_TAP_DATA);
	}

	regmap_write(ts->regmap, GT9896_REG_COOR, 0);
}

static irqreturn_t gt9896_irq_handler(int irq, void *data)
{
	struct goodix_gt9896 *ts = data;
	u8 buf[GT9896_MAX_BUF_LEN];
	unsigned int count;
	u8 status;
	int ret;

	if (ts->gesture) {
		gt9896_handle_gesture(ts);
		return IRQ_HANDLED;
	}

	ret = regmap_raw_read(ts->regmap, GT9896_REG_COOR, buf,
			      GT9896_PRE_READ_LEN);
	if (ret)
		return IRQ_HANDLED;

	if (!gt9896_checksum_valid(buf, GT9896_IRQ_HEAD_LEN))
		goto out_clear;

	status = buf[0];
	if (status & GT9896_EVENT_TOUCH) {
		count = buf[2] & GT9896_TOUCH_COUNT_MASK;
		if (count > GT9896_MAX_TOUCH)
			goto out_clear;

		if (count > 1) {
			ret = regmap_raw_read(ts->regmap,
					      GT9896_REG_COOR +
					      GT9896_PRE_READ_LEN,
					      buf + GT9896_PRE_READ_LEN,
					      (count - 1) * GT9896_COORD_LEN);
			if (ret)
				goto out_clear;
		}

		if (count > 0 &&
		    !gt9896_checksum_valid(buf + GT9896_IRQ_HEAD_LEN,
					   count * GT9896_COORD_LEN +
					   GT9896_CHECKSUM_LEN))
			goto out_clear;

		gt9896_report_touches(ts, buf, count);
	} else if (status & GT9896_EVENT_REQUEST) {
		if (buf[2] == GT9896_REQUEST_RESET)
			gt9896_hw_reset(ts);
	}

out_clear:
	regmap_write(ts->regmap, GT9896_REG_COOR, 0);
	return IRQ_HANDLED;
}

static void gt9896_release_touches(struct goodix_gt9896 *ts)
{
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static int gt9896_suspend_hw(struct goodix_gt9896 *ts)
{
	if (ts->suspended)
		return 0;

	disable_irq(ts->irq);
	ts->gesture = false;
	gt9896_release_touches(ts);
	gt9896_send_cmd(ts, GT9896_CMD_SLEEP, 0);
	ts->suspended = true;

	return 0;
}

static int gt9896_resume_hw(struct goodix_gt9896 *ts)
{
	if (!ts->suspended)
		return 0;

	gt9896_hw_reset(ts);
	ts->suspended = false;
	enable_irq(ts->irq);

	return 0;
}

static void gt9896_wake_work(struct work_struct *work)
{
	struct goodix_gt9896 *ts = container_of(work, struct goodix_gt9896,
						wake_work);

	mutex_lock(&ts->lock);
	if (ts->gesture) {
		disable_irq(ts->irq);
		ts->gesture = false;
		gt9896_hw_reset(ts);
		enable_irq(ts->irq);
	} else {
		gt9896_resume_hw(ts);
	}
	mutex_unlock(&ts->lock);
}

static int gt9896_panel_disabling(struct drm_panel_follower *follower)
{
	struct goodix_gt9896 *ts = container_of(follower, struct goodix_gt9896,
						panel_follower);
	int ret;

	flush_work(&ts->wake_work);
	mutex_lock(&ts->lock);
	if (ts->gesture || ts->suspended) {
		mutex_unlock(&ts->lock);
		return 0;
	}

	disable_irq(ts->irq);
	gt9896_release_touches(ts);

	ret = gt9896_send_cmd(ts, GT9896_CMD_GESTURE,
			      GT9896_GESTURE_DOUBLE_TAP_DATA);
	if (!ret) {
		ts->gesture = true;
		usleep_range(16000, 17000);
		enable_irq(ts->irq);
		mutex_unlock(&ts->lock);
		return 0;
	}

	dev_warn(ts->dev, "failed to enter gesture mode (%d), sleeping\n", ret);
	gt9896_send_cmd(ts, GT9896_CMD_SLEEP, 0);
	ts->suspended = true;
	mutex_unlock(&ts->lock);
	return 0;
}

static int gt9896_panel_enabled(struct drm_panel_follower *follower)
{
	struct goodix_gt9896 *ts = container_of(follower, struct goodix_gt9896,
						panel_follower);

	mutex_lock(&ts->lock);
	if (ts->gesture || ts->suspended)
		schedule_work(&ts->wake_work);
	mutex_unlock(&ts->lock);

	return 0;
}

static const struct drm_panel_follower_funcs gt9896_panel_follower_funcs = {
	.panel_disabling = gt9896_panel_disabling,
	.panel_enabled = gt9896_panel_enabled,
};

static int gt9896_suspend(struct device *dev)
{
	struct goodix_gt9896 *ts = dev_get_drvdata(dev);
	int ret = 0;

	flush_work(&ts->wake_work);
	mutex_lock(&ts->lock);
	if (ts->gesture && device_may_wakeup(dev)) {
		if (!enable_irq_wake(ts->irq))
			ts->irq_wake = true;
		goto out;
	}

	ret = gt9896_suspend_hw(ts);
out:
	mutex_unlock(&ts->lock);
	return ret;
}

static int gt9896_resume(struct device *dev)
{
	struct goodix_gt9896 *ts = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&ts->lock);
	if (ts->irq_wake) {
		disable_irq_wake(ts->irq);
		ts->irq_wake = false;
	}
	if (ts->gesture)
		goto out;

	ret = gt9896_resume_hw(ts);
out:
	mutex_unlock(&ts->lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gt9896_pm_ops, gt9896_suspend, gt9896_resume);

static void gt9896_power_off(void *data)
{
	struct goodix_gt9896 *ts = data;

	if (ts->vddio)
		regulator_disable(ts->vddio);
	if (ts->avdd)
		regulator_disable(ts->avdd);
}

static const struct regmap_config gt9896_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.max_raw_read = 256,
	.max_raw_write = 256,
};

static int gt9896_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct goodix_gt9896 *ts;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EIO;

	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "missing interrupt\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->dev = dev;
	ts->irq = client->irq;
	mutex_init(&ts->lock);
	i2c_set_clientdata(client, ts);

	ts->regmap = devm_regmap_init_i2c(client, &gt9896_regmap_config);
	if (IS_ERR(ts->regmap))
		return PTR_ERR(ts->regmap);

	ts->avdd = devm_regulator_get_optional(dev, "avdd");
	if (IS_ERR(ts->avdd)) {
		if (PTR_ERR(ts->avdd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ts->avdd),
					     "failed to get avdd supply\n");
		ts->avdd = NULL;
	}

	ts->vddio = devm_regulator_get_optional(dev, "vddio");
	if (IS_ERR(ts->vddio)) {
		if (PTR_ERR(ts->vddio) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ts->vddio),
					     "failed to get vddio supply\n");
		ts->vddio = NULL;
	}

	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset gpio\n");

	if (ts->avdd) {
		ret = regulator_enable(ts->avdd);
		if (ret)
			return ret;
		usleep_range(100, 500);
	}
	if (ts->vddio) {
		ret = regulator_enable(ts->vddio);
		if (ret) {
			if (ts->avdd)
				regulator_disable(ts->avdd);
			return ret;
		}
	}
	ret = devm_add_action_or_reset(dev, gt9896_power_off, ts);
	if (ret)
		return ret;

	gt9896_hw_reset(ts);

	ret = gt9896_read_version(ts);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to identify Goodix GT9896\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "Goodix GT9896 Touchscreen";
	ts->input->phys = "input/ts";
	ts->input->id.bustype = BUS_I2C;
	ts->input->id.vendor = 0x27c6;
	ts->input->id.product = 0x9896;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0,
			     GT9896_DEFAULT_MAX_X - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0,
			     GT9896_DEFAULT_MAX_Y - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);

	touchscreen_parse_properties(ts->input, true, &ts->props);

	ret = input_mt_init_slots(ts->input, GT9896_MAX_TOUCH,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ts->gesture_input = devm_input_allocate_device(dev);
	if (!ts->gesture_input)
		return -ENOMEM;

	ts->gesture_input->name = "Goodix GT9896 Gesture";
	ts->gesture_input->phys = "input/gesture";
	ts->gesture_input->id = ts->input->id;
	input_set_capability(ts->gesture_input, EV_KEY, KEY_WAKEUP);

	ret = input_register_device(ts->gesture_input);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &ts->wake_work, gt9896_wake_work);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, ts->irq, NULL, gt9896_irq_handler,
					IRQF_ONESHOT, dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	if (drm_is_panel_follower(dev)) {
		ts->panel_follower.funcs = &gt9896_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to add panel follower\n");
	}

	device_init_wakeup(dev, true);

	return 0;
}

static const struct i2c_device_id gt9896_id[] = {
	{ "gt9896" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, gt9896_id);

static const struct of_device_id gt9896_of_match[] = {
	{ .compatible = "goodix,gt9896" },
	{ }
};
MODULE_DEVICE_TABLE(of, gt9896_of_match);

static struct i2c_driver gt9896_driver = {
	.driver = {
		.name = "goodix-gt9896",
		.of_match_table = gt9896_of_match,
		.pm = pm_sleep_ptr(&gt9896_pm_ops),
	},
	.probe = gt9896_probe,
	.id_table = gt9896_id,
};
module_i2c_driver(gt9896_driver);

MODULE_DESCRIPTION("Goodix GT9896 (Yellowstone) I2C touchscreen driver");
MODULE_LICENSE("GPL");

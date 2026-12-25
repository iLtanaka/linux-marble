// SPDX-License-Identifier: GPL-2.0
/*
 * GalaxyCore GC2375 2MP macro CMOS image sensor driver.
 * Based on the Perpetua GC02M1 driver.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define GC2375_REG_PAGE_SEL		CCI_REG8(0xfe)
#define GC2375_REG_CHIP_ID_HI		CCI_REG8(0xf0)
#define GC2375_REG_CHIP_ID_LO		CCI_REG8(0xf1)
#define GC2375_CHIP_ID			0x2375

#define GC2375_REG_EXPOSURE_HI		CCI_REG8(0x03)
#define GC2375_REG_EXPOSURE_LO		CCI_REG8(0x04)
#define GC2375_REG_GAIN_STAGE		CCI_REG8(0xb6)
#define GC2375_REG_PREGAIN_LO		CCI_REG8(0xb2)
#define GC2375_REG_STREAM		CCI_REG8(0xef)
#define GC2375_STREAM_ON		0x90
#define GC2375_STREAM_OFF		0x00

#define GC2375_XCLK_FREQ		24000000
#define GC2375_LINK_FREQ		390000000LL
#define GC2375_PIXEL_RATE		78000000ULL

#define GC2375_WIDTH			1600
#define GC2375_HEIGHT			1200
#define GC2375_HTS			2080
#define GC2375_VTS_DEF			1240
#define GC2375_VTS_MAX			1240
#define GC2375_EXPOSURE_MIN		4
#define GC2375_EXPOSURE_MARGIN		16

#define GC2375_GAIN_MIN			64
#define GC2375_GAIN_MAX			512

/* Rockchip GC2375H gain stages for chip ID 0x2375, in Q6 units. */
static const struct gc2375_gain_step {
	u16 gain;
	u8 reg20;
	u8 reg22;
} gc2375_gain_steps[] = {
	{  64, 0x0b, 0x0c },
	{  88, 0x0c, 0x0e },
	{ 122, 0x0c, 0x0e },
	{ 168, 0x0c, 0x0e },
	{ 239, 0x0c, 0x0e },
	{ 330, 0x0e, 0x0e },
	{ 470, 0x0c, 0x0c },
};

static const s64 gc2375_link_freqs[] = {
	GC2375_LINK_FREQ,
};

#define GC2375_NUM_REGS			113

struct gc2375 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *avdd;

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	const struct gc2375_gain_step *gain_step;
	u8 pregain_lo;
	struct cci_reg_sequence *regs;
};

static inline struct gc2375 *to_gc2375(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc2375, sd);
}

static int gc2375_set_gain(struct gc2375 *gc2375, u32 gain)
{
	const struct gc2375_gain_step *prev = gc2375->gain_step;
	const struct gc2375_gain_step *step;
	unsigned int i;
	u8 lo;
	int ret = 0;

	if (gain < GC2375_GAIN_MIN || gain > GC2375_GAIN_MAX)
		return -ERANGE;

	for (i = ARRAY_SIZE(gc2375_gain_steps) - 1; i > 0; i--)
		if (gain >= gc2375_gain_steps[i].gain)
			break;
	step = &gc2375_gain_steps[i];

	/* 0x26 stays at 0x0e and the Q6 pregain integer (0xb1) stays 1. */
	lo = ((gain * 64 / step->gain) << 2) & 0xfc;
	if (prev == step && gc2375->pregain_lo == lo)
		return 0;

	cci_write(gc2375->regmap, GC2375_REG_PAGE_SEL, 0, &ret);
	if (!prev || prev->reg20 != step->reg20)
		cci_write(gc2375->regmap, CCI_REG8(0x20), step->reg20, &ret);
	if (!prev || prev->reg22 != step->reg22)
		cci_write(gc2375->regmap, CCI_REG8(0x22), step->reg22, &ret);
	if (prev != step)
		cci_write(gc2375->regmap, GC2375_REG_GAIN_STAGE, i, &ret);
	if (!prev || gc2375->pregain_lo != lo)
		cci_write(gc2375->regmap, GC2375_REG_PREGAIN_LO, lo, &ret);

	/* Retry every variable field after a partial transaction. */
	gc2375->gain_step = ret ? NULL : step;
	gc2375->pregain_lo = lo;
	return ret;
}

static int gc2375_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc2375 *gc2375 = container_of(ctrl->handler, struct gc2375,
					     ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK)
		return 0;

	ret = pm_runtime_get_if_in_use(gc2375->dev);
	if (ret <= 0)
		return ret;

	ret = 0;
	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc2375_set_gain(gc2375, ctrl->val);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(gc2375->regmap, GC2375_REG_PAGE_SEL, 0x00, &ret);
		cci_write(gc2375->regmap, GC2375_REG_EXPOSURE_HI, (ctrl->val >> 8) & 0x3f, &ret);
		cci_write(gc2375->regmap, GC2375_REG_EXPOSURE_LO, ctrl->val & 0xff, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(gc2375->dev);
	return ret;
}

static const struct v4l2_ctrl_ops gc2375_ctrl_ops = {
	.s_ctrl = gc2375_set_ctrl,
};

static int gc2375_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int gc2375_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;
	fse->min_width = GC2375_WIDTH;
	fse->max_width = GC2375_WIDTH;
	fse->min_height = GC2375_HEIGHT;
	fse->max_height = GC2375_HEIGHT;
	return 0;
}

static int gc2375_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	fmt->format.width = GC2375_WIDTH;
	fmt->format.height = GC2375_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	return 0;
}

static int gc2375_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = GC2375_WIDTH,
			.height = GC2375_HEIGHT,
			.code = MEDIA_BUS_FMT_SRGGB10_1X10,
			.field = V4L2_FIELD_NONE,
			.colorspace = V4L2_COLORSPACE_RAW,
		},
	};

	*v4l2_subdev_state_get_format(state, 0) = fmt.format;
	return 0;
}

static int gc2375_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct gc2375 *gc2375 = to_gc2375(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc2375->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc2375->regmap, gc2375->regs,
				  GC2375_NUM_REGS, NULL);
	if (ret)
		goto err_pm;

	/* The mode table resets both gain fields. */
	gc2375->gain_step = &gc2375_gain_steps[0];
	gc2375->pregain_lo = 0;
	ret = __v4l2_ctrl_handler_setup(&gc2375->ctrl_handler);
	if (ret)
		goto err_pm;

	cci_write(gc2375->regmap, GC2375_REG_PAGE_SEL, 0x00, &ret);
	cci_write(gc2375->regmap, GC2375_REG_STREAM, GC2375_STREAM_ON, &ret);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_put(gc2375->dev);
	return ret;
}

static int gc2375_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct gc2375 *gc2375 = to_gc2375(sd);
	int ret = 0;

	cci_write(gc2375->regmap, GC2375_REG_PAGE_SEL, 0x00, &ret);
	cci_write(gc2375->regmap, GC2375_REG_STREAM, GC2375_STREAM_OFF, &ret);
	pm_runtime_put(gc2375->dev);
	return 0;
}

static const struct v4l2_subdev_video_ops gc2375_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc2375_pad_ops = {
	.enum_mbus_code = gc2375_enum_mbus_code,
	.enum_frame_size = gc2375_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc2375_set_fmt,
	.enable_streams = gc2375_enable_streams,
	.disable_streams = gc2375_disable_streams,
};

static const struct v4l2_subdev_ops gc2375_subdev_ops = {
	.video = &gc2375_video_ops,
	.pad = &gc2375_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc2375_internal_ops = {
	.init_state = gc2375_init_state,
};

static int gc2375_power_on(struct device *dev)
{
	struct gc2375 *s = to_gc2375(dev_get_drvdata(dev));
	int ret;

	gpiod_set_value_cansleep(s->reset_gpio, 1);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(s->avdd, 1);
	usleep_range(1000, 2000);
	ret = clk_prepare_enable(s->xclk);
	if (ret) {
		gpiod_set_value_cansleep(s->avdd, 0);
		return ret;
	}
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(s->reset_gpio, 0);
	usleep_range(2000, 3000);
	return 0;
}

static int gc2375_power_off(struct device *dev)
{
	struct gc2375 *s = to_gc2375(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(s->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(s->xclk);
	gpiod_set_value_cansleep(s->avdd, 0);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(s->reset_gpio, 0);
	return 0;
}

static int gc2375_identify(struct gc2375 *gc2375)
{
	u64 hi = 0, lo = 0;
	u16 id;
	int ret = 0;

	cci_read(gc2375->regmap, GC2375_REG_CHIP_ID_HI, &hi, &ret);
	cci_read(gc2375->regmap, GC2375_REG_CHIP_ID_LO, &lo, &ret);
	if (ret)
		return dev_err_probe(gc2375->dev, ret, "failed to read chip id\n");

	id = ((hi & 0xff) << 8) | (lo & 0xff);
	if (id != GC2375_CHIP_ID)
		return dev_err_probe(gc2375->dev, -ENODEV,
				     "chip id mismatch: expected 0x%04x, got 0x%04x\n",
				     GC2375_CHIP_ID, id);

	return 0;
}

static int gc2375_init_controls(struct gc2375 *gc2375)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &gc2375->ctrl_handler;
	struct v4l2_ctrl *link_freq, *hblank;
	s64 hb = GC2375_HTS - GC2375_WIDTH;
	int ret;

	ret = v4l2_fwnode_device_parse(gc2375->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 8);
	v4l2_ctrl_new_fwnode_properties(hdl, &gc2375_ctrl_ops, &props);

	link_freq = v4l2_ctrl_new_int_menu(hdl, &gc2375_ctrl_ops,
					   V4L2_CID_LINK_FREQ,
					   ARRAY_SIZE(gc2375_link_freqs) - 1,
					   0, gc2375_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &gc2375_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  GC2375_PIXEL_RATE, GC2375_PIXEL_RATE, 1,
			  GC2375_PIXEL_RATE);

	hblank = v4l2_ctrl_new_std(hdl, &gc2375_ctrl_ops,
				   V4L2_CID_HBLANK, hb, hb, 1, hb);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc2375->vblank = v4l2_ctrl_new_std(hdl, &gc2375_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC2375_VTS_DEF - GC2375_HEIGHT,
					   GC2375_VTS_MAX - GC2375_HEIGHT,
					   1, GC2375_VTS_DEF - GC2375_HEIGHT);

	gc2375->exposure = v4l2_ctrl_new_std(hdl, &gc2375_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC2375_EXPOSURE_MIN,
					     GC2375_VTS_DEF - GC2375_EXPOSURE_MARGIN,
					     1, 600);

	v4l2_ctrl_new_std(hdl, &gc2375_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC2375_GAIN_MIN, GC2375_GAIN_MAX, 1, GC2375_GAIN_MIN);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	gc2375->sd.ctrl_handler = hdl;
	return 0;
}

static int gc2375_load_regs(struct gc2375 *gc2375)
{
	const struct firmware *fw __free(firmware) = NULL;
	struct device *dev = gc2375->dev;
	const char *name;
	unsigned int i;
	int ret;

	ret = device_property_read_string(dev, "firmware-name", &name);
	if (ret)
		return dev_err_probe(dev, ret, "missing firmware-name\n");

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load %s\n", name);

	if (fw->size != GC2375_NUM_REGS * 2)
		return dev_err_probe(dev, -EINVAL, "invalid register table size %zu\n",
				     fw->size);

	gc2375->regs = devm_kcalloc(dev, GC2375_NUM_REGS, sizeof(*gc2375->regs),
				    GFP_KERNEL);
	if (!gc2375->regs)
		return -ENOMEM;

	for (i = 0; i < GC2375_NUM_REGS; i++) {
		const u8 *data = fw->data + i * 2;
		u32 reg = CCI_REG8(data[0]);

		if (reg == GC2375_REG_STREAM && data[1] != GC2375_STREAM_OFF)
			return dev_err_probe(dev, -EINVAL, "invalid stream control in %s\n", name);

		gc2375->regs[i].reg = reg;
		gc2375->regs[i].val = data[1];
	}

	return 0;
}

static int gc2375_probe(struct i2c_client *client)
{
	struct gc2375 *gc2375;
	int ret;

	gc2375 = devm_kzalloc(&client->dev, sizeof(*gc2375), GFP_KERNEL);
	if (!gc2375)
		return -ENOMEM;

	gc2375->dev = &client->dev;

	gc2375->xclk = devm_v4l2_sensor_clk_get(gc2375->dev, NULL);
	if (IS_ERR(gc2375->xclk))
		return dev_err_probe(gc2375->dev, PTR_ERR(gc2375->xclk),
				     "failed to get xclk\n");

	ret = clk_set_rate(gc2375->xclk, GC2375_XCLK_FREQ);
	if (ret)
		return ret;
	if (clk_get_rate(gc2375->xclk) != GC2375_XCLK_FREQ)
		return dev_err_probe(gc2375->dev, -EINVAL,
				     "unsupported xclk rate %lu\n",
				     clk_get_rate(gc2375->xclk));

	gc2375->avdd = devm_gpiod_get(gc2375->dev, "avdd-enable", GPIOD_OUT_LOW);
	if (IS_ERR(gc2375->avdd))
		return PTR_ERR(gc2375->avdd);

	gc2375->reset_gpio = devm_gpiod_get(gc2375->dev, "reset",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(gc2375->reset_gpio))
		return dev_err_probe(gc2375->dev, PTR_ERR(gc2375->reset_gpio),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&gc2375->sd, client, &gc2375_subdev_ops);

	gc2375->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(gc2375->regmap))
		return dev_err_probe(gc2375->dev, PTR_ERR(gc2375->regmap),
				     "failed to init cci regmap\n");

	ret = gc2375_load_regs(gc2375);
	if (ret)
		return ret;

	ret = gc2375_power_on(gc2375->dev);
	if (ret)
		return ret;

	ret = gc2375_identify(gc2375);
	if (ret)
		goto err_power_off;

	ret = gc2375_init_controls(gc2375);
	if (ret)
		goto err_power_off;

	gc2375->sd.internal_ops = &gc2375_internal_ops;
	gc2375->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc2375->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc2375->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc2375->sd.entity, 1, &gc2375->pad);
	if (ret)
		goto err_ctrl;

	gc2375->sd.state_lock = gc2375->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&gc2375->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(gc2375->dev);
	pm_runtime_enable(gc2375->dev);

	ret = v4l2_async_register_subdev_sensor(&gc2375->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(gc2375->dev);
	return 0;

err_pm:
	pm_runtime_disable(gc2375->dev);
	pm_runtime_set_suspended(gc2375->dev);
	v4l2_subdev_cleanup(&gc2375->sd);
err_entity:
	media_entity_cleanup(&gc2375->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&gc2375->ctrl_handler);
err_power_off:
	gc2375_power_off(gc2375->dev);
	return ret;
}

static void gc2375_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc2375 *gc2375 = to_gc2375(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc2375->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc2375_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id gc2375_of_match[] = {
	{ .compatible = "galaxycore,gc2375" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc2375_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(gc2375_pm_ops, gc2375_power_off,
				 gc2375_power_on, NULL);

static struct i2c_driver gc2375_i2c_driver = {
	.driver = {
		.name = "gc2375",
		.of_match_table = gc2375_of_match,
		.pm = pm_sleep_ptr(&gc2375_pm_ops),
	},
	.probe = gc2375_probe,
	.remove = gc2375_remove,
};
module_i2c_driver(gc2375_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC2375 image sensor driver");
MODULE_LICENSE("GPL");

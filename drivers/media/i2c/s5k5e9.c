// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K5E9YX04 5 MP image sensor driver (2-lane MIPI D-PHY).
 * Register settings are from the Xiaomi 11T Pro (vili) telemacro camera.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

/* 19.2 MHz / 3 * 137 / 2 = 438.4 MHz DDR link clock (876.8 Mbps/lane) */
#define S5K5E9_LINK_FREQ_438MHZ		438400000ULL
/* Video timing pixel clock: 19.2 MHz / 3 * 89 / 3 = 189.867 MHz */
#define S5K5E9_PIXEL_RATE		189866667ULL
#define S5K5E9_MCLK_FREQ_19_2MHZ	(19200 * HZ_PER_KHZ)
#define S5K5E9_DATA_LANES		2

#define S5K5E9_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K5E9_CHIP_ID			0x559b

#define S5K5E9_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K5E9_MODE_STREAMING		0x01

#define S5K5E9_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K5E9_EXPOSURE_MIN		4
#define S5K5E9_EXPOSURE_STEP		1
#define S5K5E9_EXPOSURE_MARGIN		8
#define S5K5E9_EXPOSURE_DEFAULT		0x0200

/* 0x20 is 1x, up to 0x200 (16x) */
#define S5K5E9_REG_AGAIN		CCI_REG16(0x0204)
#define S5K5E9_AGAIN_MIN		0x20
#define S5K5E9_AGAIN_MAX		0x200
#define S5K5E9_AGAIN_STEP		1
#define S5K5E9_AGAIN_DEFAULT		0x20

#define S5K5E9_REG_VTS			CCI_REG16(0x0340)
#define S5K5E9_VTS_MAX			0xffff

#define to_s5k5e9(_sd)			container_of(_sd, struct s5k5e9, sd)

static const s64 s5k5e9_link_freq_menu[] = {
	S5K5E9_LINK_FREQ_438MHZ,
};

struct s5k5e9_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k5e9_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	const struct s5k5e9_reg_list reg_list;
};

struct s5k5e9 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator *avdd;
	struct regulator *dvdd;
	struct regulator *dovdd;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct s5k5e9_mode *mode;
};

static const struct cci_reg_sequence s5k5e9_init_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x392f), 0x01 },
	{ CCI_REG8(0x3930), 0x00 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c0a), 0x05 },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
	{ CCI_REG8(0x3290), 0x10 },
	{ CCI_REG8(0x3200), 0x01 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x2f },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x3012), 0x4e },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x16 },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x3069), 0x87 },
	{ CCI_REG8(0x3c0f), 0x00 },
	{ CCI_REG8(0x3083), 0x14 },
	{ CCI_REG8(0x3080), 0x08 },
	{ CCI_REG8(0x3c34), 0xea },
	{ CCI_REG8(0x3c35), 0x5c },
	{ CCI_REG8(0x3931), 0x02 },
};

static const struct cci_reg_sequence s5k5e9_mode_2592x1944_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x59 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x89 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x6c },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x3929), 0x0f },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x27 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x9f },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x98 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0xee },
	{ CCI_REG8(0x0342), 0x0c },
	{ CCI_REG8(0x0343), 0x28 },
	{ CCI_REG8(0x0200), 0x0b },
	{ CCI_REG8(0x0201), 0x9c },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x30b8), 0x2e },
	{ CCI_REG8(0x30ba), 0x36 },
};

static const struct s5k5e9_mode s5k5e9_supported_modes[] = {
	{
		.width = 2592,
		.height = 1944,
		.hts = 3112,
		.vts = 2030,
		.reg_list = {
			.regs = s5k5e9_mode_2592x1944_regs,
			.num_regs = ARRAY_SIZE(s5k5e9_mode_2592x1944_regs),
		},
	},
};

static int s5k5e9_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k5e9 *s5k5e9 = container_of(ctrl->handler, struct s5k5e9,
					     ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = s5k5e9->mode->height + ctrl->val -
			  S5K5E9_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k5e9->exposure,
					 s5k5e9->exposure->minimum, max,
					 s5k5e9->exposure->step,
					 min_t(s64, s5k5e9->exposure->val, max));
	}

	if (!pm_runtime_get_if_in_use(s5k5e9->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s5k5e9->regmap, S5K5E9_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s5k5e9->regmap, S5K5E9_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s5k5e9->regmap, S5K5E9_REG_VTS,
			  s5k5e9->mode->height + ctrl->val, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(s5k5e9->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k5e9_ctrl_ops = {
	.s_ctrl = s5k5e9_set_ctrl,
};

static int s5k5e9_init_controls(struct s5k5e9 *s5k5e9)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5k5e9->ctrl_handler;
	const struct s5k5e9_mode *mode = s5k5e9->mode;
	s64 hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 8);

	s5k5e9->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &s5k5e9_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(s5k5e9_link_freq_menu) - 1,
				       0, s5k5e9_link_freq_menu);
	if (s5k5e9->link_freq)
		s5k5e9->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k5e9->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       S5K5E9_PIXEL_RATE,
					       S5K5E9_PIXEL_RATE, 1,
					       S5K5E9_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	s5k5e9->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (s5k5e9->hblank)
		s5k5e9->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k5e9->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K5E9_VTS_MAX - mode->height, 1,
					   vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K5E9_AGAIN_MIN, S5K5E9_AGAIN_MAX,
			  S5K5E9_AGAIN_STEP, S5K5E9_AGAIN_DEFAULT);

	exposure_max = mode->vts - S5K5E9_EXPOSURE_MARGIN;
	s5k5e9->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K5E9_EXPOSURE_MIN,
					     exposure_max,
					     S5K5E9_EXPOSURE_STEP,
					     S5K5E9_EXPOSURE_DEFAULT);

	ret = v4l2_fwnode_device_parse(s5k5e9->dev, &props);
	if (ret)
		goto err_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5k5e9_ctrl_ops,
					      &props);
	if (ret)
		goto err_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto err_free_hdlr;
	}

	s5k5e9->sd.ctrl_handler = ctrl_hdlr;

	return 0;

err_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int s5k5e9_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	const struct s5k5e9_reg_list *reg_list = &s5k5e9->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(s5k5e9->dev);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(s5k5e9->regmap, s5k5e9_init_regs,
				  ARRAY_SIZE(s5k5e9_init_regs), NULL);
	if (ret)
		goto error;

	ret = cci_multi_reg_write(s5k5e9->regmap, reg_list->regs,
				  reg_list->num_regs, NULL);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k5e9->sd.ctrl_handler);
	cci_write(s5k5e9->regmap, S5K5E9_REG_MODE_SELECT,
		  S5K5E9_MODE_STREAMING, &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(s5k5e9->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k5e9->dev);

	return ret;
}

static int s5k5e9_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	int ret = 0;

	cci_write(s5k5e9->regmap, S5K5E9_REG_MODE_SELECT, 0, &ret);
	if (ret)
		dev_err(s5k5e9->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(s5k5e9->dev);

	return ret;
}

static void s5k5e9_update_pad_format(const struct s5k5e9_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k5e9_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	const struct s5k5e9_mode *mode;

	mode = v4l2_find_nearest_size(s5k5e9_supported_modes,
				      ARRAY_SIZE(s5k5e9_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k5e9_update_pad_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5k5e9_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;

	return 0;
}

static int s5k5e9_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5k5e9_supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = s5k5e9_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k5e9_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k5e9_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	if (sel->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = s5k5e9->mode->width;
		sel->r.height = s5k5e9->mode->height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k5e9_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k5e9->mode->width,
			.height = s5k5e9->mode->height,
		},
	};

	s5k5e9_set_pad_format(sd, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops s5k5e9_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k5e9_pad_ops = {
	.set_fmt = s5k5e9_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k5e9_get_selection,
	.enum_mbus_code = s5k5e9_enum_mbus_code,
	.enum_frame_size = s5k5e9_enum_frame_size,
	.enable_streams = s5k5e9_enable_streams,
	.disable_streams = s5k5e9_disable_streams,
};

static const struct v4l2_subdev_ops s5k5e9_subdev_ops = {
	.video = &s5k5e9_video_ops,
	.pad = &s5k5e9_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k5e9_internal_ops = {
	.init_state = s5k5e9_init_state,
};

static const struct media_entity_operations s5k5e9_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k5e9_identify_sensor(struct s5k5e9 *s5k5e9)
{
	u64 val;
	int ret;

	ret = cci_read(s5k5e9->regmap, S5K5E9_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(s5k5e9->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != S5K5E9_CHIP_ID) {
		dev_err(s5k5e9->dev, "chip id mismatch: %x!=%llx\n",
			S5K5E9_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int s5k5e9_check_hwcfg(struct s5k5e9 *s5k5e9)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k5e9->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K5E9_DATA_LANES) {
		dev_err(s5k5e9->dev, "Invalid number of lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k5e9->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k5e9_link_freq_menu,
				       ARRAY_SIZE(s5k5e9_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5k5e9_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	int ret;

	ret = regulator_enable(s5k5e9->avdd);
	if (ret)
		return ret;

	ret = regulator_enable(s5k5e9->dvdd);
	if (ret)
		goto disable_avdd;

	ret = regulator_enable(s5k5e9->dovdd);
	if (ret)
		goto disable_dvdd;

	ret = clk_prepare_enable(s5k5e9->mclk);
	if (ret)
		goto disable_dovdd;

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(s5k5e9->reset_gpio, 0);
	usleep_range(5000, 6000);

	return 0;

disable_dovdd:
	regulator_disable(s5k5e9->dovdd);
disable_dvdd:
	regulator_disable(s5k5e9->dvdd);
disable_avdd:
	regulator_disable(s5k5e9->avdd);

	return ret;
}

static int s5k5e9_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	gpiod_set_value_cansleep(s5k5e9->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(s5k5e9->mclk);
	regulator_disable(s5k5e9->dovdd);
	regulator_disable(s5k5e9->dvdd);
	regulator_disable(s5k5e9->avdd);

	return 0;
}

static int s5k5e9_probe(struct i2c_client *client)
{
	struct s5k5e9 *s5k5e9;
	unsigned long freq;
	int ret;

	s5k5e9 = devm_kzalloc(&client->dev, sizeof(*s5k5e9), GFP_KERNEL);
	if (!s5k5e9)
		return -ENOMEM;

	s5k5e9->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k5e9->sd, client, &s5k5e9_subdev_ops);

	s5k5e9->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k5e9->regmap))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->regmap),
				     "failed to init CCI\n");

	s5k5e9->mclk = devm_v4l2_sensor_clk_get(s5k5e9->dev, NULL);
	if (IS_ERR(s5k5e9->mclk))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5k5e9->mclk);
	if (freq != S5K5E9_MCLK_FREQ_19_2MHZ)
		return dev_err_probe(s5k5e9->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = s5k5e9_check_hwcfg(s5k5e9);
	if (ret)
		return dev_err_probe(s5k5e9->dev, ret,
				     "failed to check HW configuration\n");

	s5k5e9->reset_gpio = devm_gpiod_get(s5k5e9->dev, "reset",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(s5k5e9->reset_gpio))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->reset_gpio),
				     "cannot get reset GPIO\n");

	s5k5e9->avdd = devm_regulator_get(s5k5e9->dev, "avdd");
	if (IS_ERR(s5k5e9->avdd))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->avdd),
				     "failed to get avdd regulator\n");

	s5k5e9->dvdd = devm_regulator_get(s5k5e9->dev, "dvdd");
	if (IS_ERR(s5k5e9->dvdd))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->dvdd),
				     "failed to get dvdd regulator\n");

	s5k5e9->dovdd = devm_regulator_get(s5k5e9->dev, "dovdd");
	if (IS_ERR(s5k5e9->dovdd))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->dovdd),
				     "failed to get dovdd regulator\n");

	ret = s5k5e9_power_on(s5k5e9->dev);
	if (ret)
		return ret;

	ret = s5k5e9_identify_sensor(s5k5e9);
	if (ret)
		goto power_off;

	s5k5e9->mode = &s5k5e9_supported_modes[0];
	ret = s5k5e9_init_controls(s5k5e9);
	if (ret)
		goto power_off;

	s5k5e9->sd.state_lock = s5k5e9->ctrl_handler.lock;
	s5k5e9->sd.internal_ops = &s5k5e9_internal_ops;
	s5k5e9->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k5e9->sd.entity.ops = &s5k5e9_subdev_entity_ops;
	s5k5e9->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k5e9->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k5e9->sd.entity, 1, &s5k5e9->pad);
	if (ret)
		goto err_free_ctrl_handler;

	ret = v4l2_subdev_init_finalize(&s5k5e9->sd);
	if (ret < 0)
		goto err_media_cleanup;

	pm_runtime_set_active(s5k5e9->dev);
	pm_runtime_enable(s5k5e9->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k5e9->sd);
	if (ret < 0)
		goto err_subdev_cleanup;

	pm_runtime_set_autosuspend_delay(s5k5e9->dev, 1000);
	pm_runtime_use_autosuspend(s5k5e9->dev);
	pm_runtime_idle(s5k5e9->dev);

	return 0;

err_subdev_cleanup:
	v4l2_subdev_cleanup(&s5k5e9->sd);
	pm_runtime_disable(s5k5e9->dev);
	pm_runtime_set_suspended(s5k5e9->dev);
err_media_cleanup:
	media_entity_cleanup(&s5k5e9->sd.entity);
err_free_ctrl_handler:
	v4l2_ctrl_handler_free(s5k5e9->sd.ctrl_handler);
power_off:
	s5k5e9_power_off(s5k5e9->dev);

	return ret;
}

static void s5k5e9_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(s5k5e9->dev);

	if (!pm_runtime_status_suspended(s5k5e9->dev)) {
		s5k5e9_power_off(s5k5e9->dev);
		pm_runtime_set_suspended(s5k5e9->dev);
	}
}

static const struct dev_pm_ops s5k5e9_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k5e9_power_off, s5k5e9_power_on, NULL)
};

static const struct of_device_id s5k5e9_of_match[] = {
	{ .compatible = "samsung,s5k5e9" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k5e9_of_match);

static struct i2c_driver s5k5e9_i2c_driver = {
	.driver = {
		.name = "s5k5e9",
		.pm = &s5k5e9_pm_ops,
		.of_match_table = s5k5e9_of_match,
	},
	.probe = s5k5e9_probe,
	.remove = s5k5e9_remove,
};

module_i2c_driver(s5k5e9_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K5E9YX04 image sensor driver");
MODULE_LICENSE("GPL");

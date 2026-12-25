// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX586 sensor on the Semco camera module.
 * Based on the Perpetua GC02M1 and GC2375 drivers.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX586_XCLK_FREQ		19200000
/* 19.2 MHz * 1053 / 12 / 2 yields 842.4 Msymbols/s per C-PHY trio. */
#define IMX586_LINK_FREQ		421200000LL
#define IMX586_PIXEL_RATE		875520000ULL
#define IMX586_WIDTH			4000
#define IMX586_HEIGHT			3000
#define IMX586_HTS			7872
#define IMX586_VTS_DEF			3695
#define IMX586_EXPOSURE_MARGIN		37
#define IMX586_REG_STREAM		CCI_REG8(0x0100)
#define IMX586_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX586_REG_GAIN			CCI_REG16(0x0204)
#define IMX586_REG_ID			CCI_REG16(0x0016)

enum imx586_rail {
	S5A, AVDD, BOB, AVDD2, L5F, L1F, L2F, L7F, RAILS
};

static const struct {
	const char *name;
	int min_uv, max_uv;
	bool delay;
} rails[RAILS] = {
	[S5A]   = { "vana", 2040000, 2040000 },
	[AVDD]  = { "avdd", 1900000, 1900000, true },
	[BOB]   = { "bob", 3000000, 3960000 },
	[AVDD2] = { "avdd2", 2856000, 2856000 },
	[L5F]   = { "vaf", 2800000, 3000000, true },
	[L1F]   = { "vdig", 1104000, 1104000, true },
	[L2F]   = { "vcustom2", 1100000, 1104000 },
	[L7F]   = { "vio", 1800000, 1800000, true },
};

static const s64 imx586_link_freqs[] = {
	IMX586_LINK_FREQ,
};

/* Initialisation followed by the 4000x3000 mode. */
#define IMX586_NUM_REGS			(1709 + 100)

struct imx586 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct regulator *supply[RAILS];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct cci_reg_sequence *regs;
};

static inline struct imx586 *to_imx586(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx586, sd);
}

static int imx586_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx586 *imx586 = container_of(ctrl->handler, struct imx586,
					     ctrl_handler);
	int ret = 0;

	if (pm_runtime_get_if_in_use(imx586->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(imx586->regmap, IMX586_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx586->regmap, IMX586_REG_GAIN, ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx586->dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx586_ctrl_ops = {
	.s_ctrl = imx586_set_ctrl,
};

static int imx586_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int imx586_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->pad || fse->index || fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;
	fse->min_width = IMX586_WIDTH;
	fse->max_width = IMX586_WIDTH;
	fse->min_height = IMX586_HEIGHT;
	fse->max_height = IMX586_HEIGHT;
	return 0;
}

static int imx586_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	if (fmt->pad)
		return -EINVAL;

	fmt->format.width = IMX586_WIDTH;
	fmt->format.height = IMX586_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	return 0;
}

static int imx586_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = IMX586_WIDTH,
			.height = IMX586_HEIGHT,
			.code = MEDIA_BUS_FMT_SRGGB10_1X10,
			.field = V4L2_FIELD_NONE,
			.colorspace = V4L2_COLORSPACE_RAW,
		},
	};

	*v4l2_subdev_state_get_format(state, 0) = fmt.format;
	return 0;
}

static int imx586_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct imx586 *imx586 = to_imx586(sd);
	int ret;

	ret = pm_runtime_resume_and_get(imx586->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(imx586->regmap, imx586->regs,
				  IMX586_NUM_REGS, NULL);
	if (ret)
		goto err_pm;

	ret = __v4l2_ctrl_handler_setup(&imx586->ctrl_handler);
	if (ret)
		goto err_pm;

	cci_write(imx586->regmap, IMX586_REG_STREAM, 1, &ret);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_put(imx586->dev);
	return ret;
}

static int imx586_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct imx586 *imx586 = to_imx586(sd);
	int ret = 0;

	cci_write(imx586->regmap, IMX586_REG_STREAM, 0, &ret);
	pm_runtime_put(imx586->dev);
	return ret;
}

static const struct v4l2_subdev_video_ops imx586_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx586_pad_ops = {
	.enum_mbus_code = imx586_enum_mbus_code,
	.enum_frame_size = imx586_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx586_set_fmt,
	.enable_streams = imx586_enable_streams,
	.disable_streams = imx586_disable_streams,
};

static const struct v4l2_subdev_ops imx586_subdev_ops = {
	.video = &imx586_video_ops,
	.pad = &imx586_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx586_internal_ops = {
	.init_state = imx586_init_state,
};

static void imx586_release(struct imx586 *s, enum imx586_rail rail)
{
	struct regulator *r = s->supply[rail];

	if (regulator_disable(r))
		dev_warn(s->dev, "failed to disable %s\n", rails[rail].name);
	if (rail == S5A && regulator_set_voltage(r, 0, INT_MAX))
		dev_warn(s->dev, "failed to release S5A vote\n");
}

static int imx586_power_on(struct device *dev)
{
	struct imx586 *s = to_imx586(dev_get_drvdata(dev));
	int i, ret;

	/* Check fixed supplies before changing the shared S5A voltage. */
	for (i = 1; i < RAILS; ++i) {
		int uv = regulator_get_voltage(s->supply[i]);

		if (uv < rails[i].min_uv || uv > rails[i].max_uv)
			return dev_err_probe(dev, uv < 0 ? uv : -ERANGE,
					     "unexpected %s supply %d uV\n",
					     rails[i].name, uv);
	}

	ret = regulator_set_voltage(s->supply[S5A], rails[S5A].min_uv,
				    rails[S5A].max_uv);
	if (ret)
		return ret;

	for (i = 0; i < RAILS; ++i) {
		ret = regulator_enable(s->supply[i]);
		if (ret) {
			if (!i)
				regulator_set_voltage(s->supply[S5A], 0, INT_MAX);
			goto unwind;
		}
		if (rails[i].delay)
			usleep_range(1000, 1500);
	}

	if (regulator_get_voltage(s->supply[S5A]) != rails[S5A].min_uv) {
		ret = -ERANGE;
		goto unwind;
	}
	ret = clk_prepare_enable(s->xclk);
	if (ret)
		goto unwind;

	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(s->reset_gpio, 0);
	usleep_range(1000, 1500);
	return 0;
unwind:
	while (i--)
		imx586_release(s, i);
	return ret;
}

static int imx586_power_off(struct device *dev)
{
	static const enum imx586_rail down[] = {
		L7F, L1F, L2F, L5F, AVDD, S5A, AVDD2, BOB
	};
	struct imx586 *s = to_imx586(dev_get_drvdata(dev));
	unsigned int i;

	gpiod_set_value_cansleep(s->reset_gpio, 1);
	usleep_range(1000, 1500);
	clk_disable_unprepare(s->xclk);
	usleep_range(1000, 1500);
	for (i = 0; i < ARRAY_SIZE(down); ++i)
		imx586_release(s, down[i]);
	return 0;
}

static int imx586_identify(struct imx586 *s)
{
	u64 id;
	int ret = cci_read(s->regmap, IMX586_REG_ID, &id, NULL);

	if (ret)
		return dev_err_probe(s->dev, ret, "chip ID read failed\n");
	if (id != 0x0586)
		return dev_err_probe(s->dev, -ENODEV, "unexpected sensor ID\n");

	return 0;
}

static int imx586_init_controls(struct imx586 *imx586)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &imx586->ctrl_handler;
	struct v4l2_ctrl *link_freq, *hblank, *vblank;
	s64 hb = IMX586_HTS - IMX586_WIDTH;
	int ret;

	ret = v4l2_fwnode_device_parse(imx586->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 8);
	v4l2_ctrl_new_fwnode_properties(hdl, &imx586_ctrl_ops, &props);

	link_freq = v4l2_ctrl_new_int_menu(hdl, &imx586_ctrl_ops,
					   V4L2_CID_LINK_FREQ,
					   ARRAY_SIZE(imx586_link_freqs) - 1,
					   0, imx586_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
			  IMX586_PIXEL_RATE, IMX586_PIXEL_RATE, 1,
			  IMX586_PIXEL_RATE);

	hblank = v4l2_ctrl_new_std(hdl, &imx586_ctrl_ops,
				   V4L2_CID_HBLANK, hb, hb, 1, hb);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_VBLANK,
				   IMX586_VTS_DEF - IMX586_HEIGHT,
				   IMX586_VTS_DEF - IMX586_HEIGHT,
				   1, IMX586_VTS_DEF - IMX586_HEIGHT);
	if (vblank)
		vblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &imx586_ctrl_ops, V4L2_CID_EXPOSURE, 16,
			  IMX586_VTS_DEF - IMX586_EXPOSURE_MARGIN, 1, 600);
	v4l2_ctrl_new_std(hdl, &imx586_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  0, 960, 1, 0x70);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	imx586->sd.ctrl_handler = hdl;
	return 0;
}

static int imx586_load_regs(struct imx586 *imx586)
{
	const struct firmware *fw __free(firmware) = NULL;
	struct device *dev = imx586->dev;
	const char *name;
	unsigned int i;
	int ret;

	ret = device_property_read_string(dev, "firmware-name", &name);
	if (ret)
		return dev_err_probe(dev, ret, "missing firmware-name\n");

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load %s\n", name);

	if (fw->size != IMX586_NUM_REGS * 3)
		return dev_err_probe(dev, -EINVAL, "invalid register table size %zu\n",
				     fw->size);

	imx586->regs = devm_kcalloc(dev, IMX586_NUM_REGS, sizeof(*imx586->regs),
				    GFP_KERNEL);
	if (!imx586->regs)
		return -ENOMEM;

	for (i = 0; i < IMX586_NUM_REGS; i++) {
		const u8 *data = fw->data + i * 3;
		u32 reg = CCI_REG8(get_unaligned_be16(data));

		if (reg == IMX586_REG_STREAM)
			return dev_err_probe(dev, -EINVAL, "invalid stream control in %s\n", name);

		imx586->regs[i].reg = reg;
		imx586->regs[i].val = data[2];
	}

	return 0;
}

static int imx586_probe(struct i2c_client *client)
{
	struct imx586 *imx586;
	int ret, i;

	if (client->addr != 0x1a)
		return -ENODEV;

	imx586 = devm_kzalloc(&client->dev, sizeof(*imx586), GFP_KERNEL);
	if (!imx586)
		return -ENOMEM;

	imx586->dev = &client->dev;

	imx586->xclk = devm_v4l2_sensor_clk_get(imx586->dev, NULL);
	if (IS_ERR(imx586->xclk))
		return dev_err_probe(imx586->dev, PTR_ERR(imx586->xclk),
				     "failed to get xclk\n");

	ret = clk_set_rate(imx586->xclk, IMX586_XCLK_FREQ);
	if (ret)
		return ret;
	if (clk_get_rate(imx586->xclk) != IMX586_XCLK_FREQ)
		return dev_err_probe(imx586->dev, -EINVAL,
				     "unsupported xclk rate %lu\n",
				     clk_get_rate(imx586->xclk));

	for (i = 0; i < RAILS; ++i) {
		struct regulator *r = devm_regulator_get_optional(&client->dev,
								 rails[i].name);

		if (IS_ERR(r))
			return dev_err_probe(&client->dev, PTR_ERR(r),
					     "missing %s supply\n", rails[i].name);
		imx586->supply[i] = r;
	}

	imx586->reset_gpio = devm_gpiod_get(imx586->dev, "reset",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(imx586->reset_gpio))
		return dev_err_probe(imx586->dev, PTR_ERR(imx586->reset_gpio),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&imx586->sd, client, &imx586_subdev_ops);

	imx586->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx586->regmap))
		return dev_err_probe(imx586->dev, PTR_ERR(imx586->regmap),
				     "failed to init cci regmap\n");

	ret = imx586_load_regs(imx586);
	if (ret)
		return ret;

	ret = imx586_power_on(imx586->dev);
	if (ret)
		return ret;

	ret = imx586_identify(imx586);
	if (ret)
		goto err_power_off;

	ret = imx586_init_controls(imx586);
	if (ret)
		goto err_power_off;

	imx586->sd.internal_ops = &imx586_internal_ops;
	imx586->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx586->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx586->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx586->sd.entity, 1, &imx586->pad);
	if (ret)
		goto err_ctrl;

	imx586->sd.state_lock = imx586->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&imx586->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(imx586->dev);
	pm_runtime_enable(imx586->dev);

	ret = v4l2_async_register_subdev_sensor(&imx586->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(imx586->dev);
	return 0;

err_pm:
	pm_runtime_disable(imx586->dev);
	pm_runtime_set_suspended(imx586->dev);
	v4l2_subdev_cleanup(&imx586->sd);
err_entity:
	media_entity_cleanup(&imx586->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&imx586->ctrl_handler);
err_power_off:
	imx586_power_off(imx586->dev);
	return ret;
}

static void imx586_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx586 *imx586 = to_imx586(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx586->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx586_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id imx586_of_match[] = {
	{ .compatible = "sony,imx586" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx586_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(imx586_pm_ops, imx586_power_off,
				 imx586_power_on, NULL);

static struct i2c_driver imx586_i2c_driver = {
	.driver = {
		.name = "imx586",
		.of_match_table = imx586_of_match,
		.pm = pm_sleep_ptr(&imx586_pm_ops),
	},
	.probe = imx586_probe,
	.remove = imx586_remove,
};
module_i2c_driver(imx586_i2c_driver);

MODULE_DESCRIPTION("Sony IMX586 image sensor driver");
MODULE_LICENSE("GPL");

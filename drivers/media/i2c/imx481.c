// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX481 camera sensor driver
 *
 * Copyright (C) 2021 Intel Corporation
 * Copyright (C) 2026 OnePlus 7T Pro Linux contributors
 *
 * Adapted from the OnePlus 7T Pro (hotdog) mainline bring-up:
 * https://github.com/Sr-0w/hotdog-linux-bringup
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* Streaming Mode */
#define IMX481_REG_MODE_SELECT	0x0100
#define IMX481_MODE_STANDBY	0x00
#define IMX481_MODE_STREAMING	0x01

/* Lines per frame */
#define IMX481_REG_LPFR		0x0340

/* Chip ID */
#define IMX481_REG_ID		0x0016
#define IMX481_ID		0x0481

/* Exposure control */
#define IMX481_REG_EXPOSURE_CIT	0x0202
#define IMX481_EXPOSURE_MIN	1
#define IMX481_EXPOSURE_OFFSET	18
#define IMX481_EXPOSURE_STEP	1
#define IMX481_EXPOSURE_DEFAULT	0x0dcc
#define IMX481_EXPOSURE_19_2MHZ	0x0ddc

/* Analog gain control */
#define IMX481_REG_AGAIN	0x0204
#define IMX481_AGAIN_MIN	0
#define IMX481_AGAIN_MAX	960
#define IMX481_AGAIN_STEP	1
#define IMX481_AGAIN_DEFAULT	0

/* Group hold register */
#define IMX481_REG_HOLD		0x0104

/* Input clock rate */
#define IMX481_INCLK_24MHZ	24000000
#define IMX481_INCLK_19_2MHZ	19200000

/* The 19.2 MHz register table starts with the global settings. */
#define IMX481_FW_INIT_REGS	206
#define IMX481_FW_MODE_REGS	147
#define IMX481_FW_NUM_REGS	(IMX481_FW_INIT_REGS + IMX481_FW_MODE_REGS)

#define IMX481_VANA_MIN_UV	2850000
#define IMX481_VANA_MAX_UV	2850000
#define IMX481_VDIG_LOAD_UA	1100000

/* CSI2 HW configuration */
#define IMX481_LINK_FREQ_24MHZ		654000000
#define IMX481_LINK_FREQ_19_2MHZ	659200000
#define IMX481_NUM_DATA_LANES	4

#define IMX481_REG_MIN		0x00
#define IMX481_REG_MAX		0xffff

/**
 * struct imx481_reg - imx481 sensor register
 * @address: Register address
 * @val: Register value
 */
struct imx481_reg {
	u16 address;
	u8 val;
};

/**
 * struct imx481_reg_list - imx481 sensor register list
 * @num_of_regs: Number of registers in the list
 * @regs: Pointer to register list
 */
struct imx481_reg_list {
	u32 num_of_regs;
	const struct imx481_reg *regs;
};

/**
 * struct imx481_mode - imx481 sensor mode structure
 * @width: Frame width
 * @height: Frame height
 * @code: Format code
 * @hblank: Horizontal blanking in lines
 * @vblank: Vertical blanking in lines
 * @vblank_min: Minimum vertical blanking in lines
 * @vblank_max: Maximum vertical blanking in lines
 * @pclk: Sensor pixel clock
 * @link_freq_idx: Link frequency index
 * @reg_list: Register list for sensor mode
 */
struct imx481_mode {
	u32 width;
	u32 height;
	u32 code;
	u32 hblank;
	u32 vblank;
	u32 vblank_min;
	u32 vblank_max;
	u64 pclk;
	u32 link_freq_idx;
	struct imx481_reg_list reg_list;
};

/**
 * struct imx481 - imx481 sensor device structure
 * @dev: Pointer to generic device
 * @client: Pointer to i2c client
 * @sd: V4L2 sub-device
 * @pad: Media pad. Only one pad supported
 * @reset_gpio: Sensor reset gpio
 * @vana_enable_gpio: Board analogue-rail gate gpio
 * @vaf_enable_gpio: Lens power gate gpio
 * @inclk: Sensor input clock
 * @vana: Analogue regulator
 * @vdig: Digital regulator
 * @vio: I/O regulator
 * @auxiliary: Additional module regulators
 * @lens: Optional focus actuator
 * @position: Last programmed lens position
 * @far_code: Calibrated infinity position
 * @near_code: Calibrated close focus position
 * @lens_active: Actuator out of standby
 * @ctrl_handler: V4L2 control handler
 * @link_freq_ctrl: Pointer to link frequency control
 * @pclk_ctrl: Pointer to pixel clock control
 * @hblank_ctrl: Pointer to horizontal blanking control
 * @vblank_ctrl: Pointer to vertical blanking control
 * @exp_ctrl: Pointer to exposure control
 * @again_ctrl: Pointer to analog gain control
 * @vblank: Vertical blanking in lines
 * @exposure_default: Default exposure in lines
 * @link_freq: CSI-2 link frequency in Hz
 * @init_regs: Global register settings
 * @cur_mode: Sensor mode for the selected input clock
 * @mutex: Mutex for serializing sensor controls
 */
struct imx481 {
	struct device *dev;
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vana_enable_gpio;
	struct gpio_desc *vaf_enable_gpio;
	struct clk *inclk;
	struct regulator *vana;
	struct regulator *vdig;
	struct regulator *vio;
	struct regulator_bulk_data auxiliary[4];
	struct i2c_client *lens;
	u16 position;
	u16 far_code;
	u16 near_code;
	bool lens_active;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq_ctrl;
	struct v4l2_ctrl *pclk_ctrl;
	struct v4l2_ctrl *hblank_ctrl;
	struct v4l2_ctrl *vblank_ctrl;
	struct {
		struct v4l2_ctrl *exp_ctrl;
		struct v4l2_ctrl *again_ctrl;
	};
	u32 vblank;
	u32 exposure_default;
	s64 link_freq;
	struct imx481_reg_list init_regs;
	struct imx481_mode cur_mode;
	/* Serializes controls and streaming state. */
	struct mutex mutex;
};

#include "imx481-coral-tables.h"

/**
 * to_imx481() - imx481 V4L2 sub-device to imx481 device.
 * @subdev: pointer to imx481 V4L2 sub-device
 *
 * Return: pointer to imx481 device
 */
static inline struct imx481 *to_imx481(struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct imx481, sd);
}

/**
 * imx481_read_reg() - Read registers.
 * @imx481: pointer to imx481 device
 * @reg: register address
 * @len: length of bytes to read. Max supported bytes is 4
 * @val: pointer to register value to be filled.
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_read_reg(struct imx481 *imx481, u16 reg, u32 len, u32 *val)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx481->sd);
	struct i2c_msg msgs[2] = {0};
	u8 addr_buf[2] = {0};
	u8 data_buf[4] = {0};
	int ret;

	if (WARN_ON(len > 4))
		return -EINVAL;

	put_unaligned_be16(reg, addr_buf);

	/* Write register address */
	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = ARRAY_SIZE(addr_buf);
	msgs[0].buf = addr_buf;

	/* Read data from register */
	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len;
	msgs[1].buf = &data_buf[4 - len];

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;

	*val = get_unaligned_be32(data_buf);

	return 0;
}

/**
 * imx481_write_reg() - Write register
 * @imx481: pointer to imx481 device
 * @reg: register address
 * @len: length of bytes. Max supported bytes is 4
 * @val: register value
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_write_reg(struct imx481 *imx481, u16 reg, u32 len, u32 val)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx481->sd);
	u8 buf[6] = {0};

	if (WARN_ON(len > 4))
		return -EINVAL;

	put_unaligned_be16(reg, buf);
	put_unaligned_be32(val << (8 * (4 - len)), buf + 2);
	if (i2c_master_send(client, buf, len + 2) != len + 2)
		return -EIO;

	return 0;
}

/**
 * imx481_write_regs() - Write a list of registers
 * @imx481: pointer to imx481 device
 * @regs: list of registers to be written
 * @len: length of registers array
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_write_regs(struct imx481 *imx481,
			     const struct imx481_reg *regs, u32 len)
{
	unsigned int i;
	int ret;

	for (i = 0; i < len; i++) {
		ret = imx481_write_reg(imx481, regs[i].address, 1, regs[i].val);
		if (ret)
			return ret;
	}

	return 0;
}

/**
 * imx481_update_controls() - Update control ranges based on streaming mode
 * @imx481: pointer to imx481 device
 * @mode: pointer to imx481_mode sensor mode
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_update_controls(struct imx481 *imx481,
				  const struct imx481_mode *mode)
{
	int ret;

	ret = __v4l2_ctrl_s_ctrl(imx481->link_freq_ctrl, mode->link_freq_idx);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(imx481->hblank_ctrl, mode->hblank);
	if (ret)
		return ret;

	return __v4l2_ctrl_modify_range(imx481->vblank_ctrl, mode->vblank_min,
					mode->vblank_max, 1, mode->vblank);
}

/**
 * imx481_update_exp_gain() - Set updated exposure and gain
 * @imx481: pointer to imx481 device
 * @exposure: updated exposure value
 * @gain: updated analog gain value
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_update_exp_gain(struct imx481 *imx481, u32 exposure, u32 gain)
{
	u32 lpfr;
	int ret;

	lpfr = imx481->vblank + imx481->cur_mode.height;

	dev_dbg(imx481->dev, "Set exp %u, analog gain %u, lpfr %u\n",
		exposure, gain, lpfr);

	ret = imx481_write_reg(imx481, IMX481_REG_HOLD, 1, 1);
	if (ret)
		return ret;

	ret = imx481_write_reg(imx481, IMX481_REG_LPFR, 2, lpfr);
	if (ret)
		goto error_release_group_hold;

	ret = imx481_write_reg(imx481, IMX481_REG_EXPOSURE_CIT, 2, exposure);
	if (ret)
		goto error_release_group_hold;

	ret = imx481_write_reg(imx481, IMX481_REG_AGAIN, 2, gain);

error_release_group_hold:
	imx481_write_reg(imx481, IMX481_REG_HOLD, 1, 0);

	return ret;
}

static int imx481_focus(struct imx481 *imx481, u16 target)
{
	int ret;

	if (!imx481->lens_active) {
		u8 wake[] = { 2, 0 };

		ret = i2c_master_send(imx481->lens, wake, sizeof(wake));
		if (ret != sizeof(wake))
			return ret < 0 ? ret : -EIO;

		imx481->lens_active = true;
		usleep_range(5000, 6000);
	}

	while (imx481->position != target) {
		int delta = clamp((int)target - imx481->position, -32, 32);
		u16 next = imx481->position + delta;
		u8 cmd[] = { 0, next >> 2, (next & 3) << 6 };

		ret = i2c_master_send(imx481->lens, cmd, sizeof(cmd));
		if (ret != sizeof(cmd))
			return ret < 0 ? ret : -EIO;

		imx481->position = next;
		usleep_range(8000, 9000);
	}

	return 0;
}

/**
 * imx481_set_ctrl() - Set subdevice control
 * @ctrl: pointer to v4l2_ctrl structure
 *
 * Supported controls:
 * - V4L2_CID_FOCUS_ABSOLUTE
 * - V4L2_CID_VBLANK
 * - cluster controls:
 *   - V4L2_CID_ANALOGUE_GAIN
 *   - V4L2_CID_EXPOSURE
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx481 *imx481 =
		container_of(ctrl->handler, struct imx481, ctrl_handler);
	u32 analog_gain;
	u32 exposure;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_FOCUS_ABSOLUTE:
		if (pm_runtime_get_if_in_use(imx481->dev) <= 0)
			return 0;

		ret = imx481_focus(imx481, ctrl->val);
		pm_runtime_put(imx481->dev);
		break;
	case V4L2_CID_VBLANK:
		imx481->vblank = imx481->vblank_ctrl->val;

		dev_dbg(imx481->dev, "Received vblank %u, new lpfr %u\n",
			imx481->vblank,
			imx481->vblank + imx481->cur_mode.height);

		ret = __v4l2_ctrl_modify_range(imx481->exp_ctrl,
					       IMX481_EXPOSURE_MIN,
					       imx481->vblank +
					       imx481->cur_mode.height -
					       IMX481_EXPOSURE_OFFSET,
					       1, imx481->exposure_default);
		break;
	case V4L2_CID_EXPOSURE:
		/* Set controls only if sensor is in power on state */
		if (!pm_runtime_get_if_in_use(imx481->dev))
			return 0;

		exposure = ctrl->val;
		analog_gain = imx481->again_ctrl->val;

		dev_dbg(imx481->dev, "Received exp %u, analog gain %u\n",
			exposure, analog_gain);

		ret = imx481_update_exp_gain(imx481, exposure, analog_gain);

		pm_runtime_put(imx481->dev);

		break;
	default:
		dev_err(imx481->dev, "Invalid control %d\n", ctrl->id);
		ret = -EINVAL;
	}

	return ret;
}

/* V4l2 subdevice control ops*/
static const struct v4l2_ctrl_ops imx481_ctrl_ops = {
	.s_ctrl = imx481_set_ctrl,
};

/**
 * imx481_enum_mbus_code() - Enumerate V4L2 sub-device mbus codes
 * @sd: pointer to imx481 V4L2 sub-device structure
 * @sd_state: V4L2 sub-device configuration
 * @code: V4L2 sub-device code enumeration need to be filled
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = supported_mode.code;

	return 0;
}

/**
 * imx481_enum_frame_size() - Enumerate V4L2 sub-device frame sizes
 * @sd: pointer to imx481 V4L2 sub-device structure
 * @sd_state: V4L2 sub-device configuration
 * @fsize: V4L2 sub-device size enumeration need to be filled
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fsize)
{
	if (fsize->index > 0)
		return -EINVAL;

	if (fsize->code != supported_mode.code)
		return -EINVAL;

	fsize->min_width = supported_mode.width;
	fsize->max_width = fsize->min_width;
	fsize->min_height = supported_mode.height;
	fsize->max_height = fsize->min_height;

	return 0;
}

/**
 * imx481_fill_pad_format() - Fill subdevice pad format
 *                            from selected sensor mode
 * @imx481: pointer to imx481 device
 * @mode: pointer to imx481_mode sensor mode
 * @fmt: V4L2 sub-device format need to be filled
 */
static void imx481_fill_pad_format(struct imx481 *imx481,
				   const struct imx481_mode *mode,
				   struct v4l2_subdev_format *fmt)
{
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = mode->code;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->format.quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;
}

/**
 * imx481_get_pad_format() - Get subdevice pad format
 * @sd: pointer to imx481 V4L2 sub-device structure
 * @sd_state: V4L2 sub-device configuration
 * @fmt: V4L2 sub-device format need to be set
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_get_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx481 *imx481 = to_imx481(sd);

	mutex_lock(&imx481->mutex);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		struct v4l2_mbus_framefmt *framefmt;

		framefmt = v4l2_subdev_state_get_format(sd_state, fmt->pad);
		fmt->format = *framefmt;
	} else {
		imx481_fill_pad_format(imx481, &imx481->cur_mode, fmt);
	}

	mutex_unlock(&imx481->mutex);

	return 0;
}

/**
 * imx481_set_pad_format() - Set subdevice pad format
 * @sd: pointer to imx481 V4L2 sub-device structure
 * @sd_state: V4L2 sub-device configuration
 * @fmt: V4L2 sub-device format need to be set
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx481 *imx481 = to_imx481(sd);
	const struct imx481_mode *mode;
	int ret = 0;

	mutex_lock(&imx481->mutex);

	mode = &imx481->cur_mode;
	imx481_fill_pad_format(imx481, mode, fmt);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		struct v4l2_mbus_framefmt *framefmt;

		framefmt = v4l2_subdev_state_get_format(sd_state, fmt->pad);
		*framefmt = fmt->format;
	} else {
		ret = imx481_update_controls(imx481, mode);
	}

	mutex_unlock(&imx481->mutex);

	return ret;
}

static int imx481_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	if (sel->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->r = (struct v4l2_rect) { 0, 0, 4656, 3496 };
		return 0;
	default:
		return -EINVAL;
	}
}

/**
 * imx481_init_state() - Initialize sub-device state
 * @sd: pointer to imx481 V4L2 sub-device structure
 * @sd_state: V4L2 sub-device configuration
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *sd_state)
{
	struct imx481 *imx481 = to_imx481(sd);
	struct v4l2_subdev_format fmt = { 0 };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY : V4L2_SUBDEV_FORMAT_ACTIVE;
	imx481_fill_pad_format(imx481, &imx481->cur_mode, &fmt);

	return imx481_set_pad_format(sd, sd_state, &fmt);
}

/**
 * imx481_start_streaming() - Start sensor stream
 * @imx481: pointer to imx481 device
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_start_streaming(struct imx481 *imx481)
{
	const struct imx481_reg_list *reg_list;
	int ret;

	ret = imx481_write_regs(imx481, imx481->init_regs.regs,
				imx481->init_regs.num_of_regs);
	if (ret) {
		dev_err(imx481->dev, "failed to write global registers\n");
		return ret;
	}

	/* Write sensor mode registers */
	reg_list = &imx481->cur_mode.reg_list;
	ret = imx481_write_regs(imx481, reg_list->regs,
				reg_list->num_of_regs);
	if (ret) {
		dev_err(imx481->dev, "failed to write mode registers\n");
		return ret;
	}

	/* Setup handler will write actual exposure and gain */
	ret =  __v4l2_ctrl_handler_setup(imx481->sd.ctrl_handler);
	if (ret) {
		dev_err(imx481->dev, "fail to setup handler\n");
		return ret;
	}

	/* Start streaming */
	ret = imx481_write_reg(imx481, IMX481_REG_MODE_SELECT,
			       1, IMX481_MODE_STREAMING);
	if (ret) {
		dev_err(imx481->dev, "failed to start streaming\n");
		return ret;
	}

	dev_info(imx481->dev, "streaming 4656x3496 RAW10 over four-lane D-PHY\n");

	return 0;
}

/**
 * imx481_stop_streaming() - Stop sensor stream
 * @imx481: pointer to imx481 device
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_stop_streaming(struct imx481 *imx481)
{
	return imx481_write_reg(imx481, IMX481_REG_MODE_SELECT,
				1, IMX481_MODE_STANDBY);
}

/**
 * imx481_set_stream() - Enable sensor streaming
 * @sd: pointer to imx481 subdevice
 * @enable: set to enable sensor streaming
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx481 *imx481 = to_imx481(sd);
	int ret;

	mutex_lock(&imx481->mutex);

	if (enable) {
		ret = pm_runtime_resume_and_get(imx481->dev);
		if (ret)
			goto error_unlock;

		ret = imx481_start_streaming(imx481);
		if (ret)
			goto error_power_off;
	} else {
		imx481_stop_streaming(imx481);
		pm_runtime_put(imx481->dev);
	}

	mutex_unlock(&imx481->mutex);

	return 0;

error_power_off:
	pm_runtime_put(imx481->dev);
error_unlock:
	mutex_unlock(&imx481->mutex);

	return ret;
}

/**
 * imx481_detect() - Detect imx481 sensor
 * @imx481: pointer to imx481 device
 *
 * Return: 0 if successful, -EIO if sensor id does not match
 */
static int imx481_detect(struct imx481 *imx481)
{
	int ret;
	u32 val;

	ret = imx481_read_reg(imx481, IMX481_REG_ID, 2, &val);
	if (ret)
		return ret;

	if (val != IMX481_ID) {
		dev_err(imx481->dev, "chip id mismatch: %x!=%x\n",
			IMX481_ID, val);
		return -ENXIO;
	}

	return 0;
}

static int imx481_load_regs(struct imx481 *imx481)
{
	const struct firmware *fw __free(firmware) = NULL;
	struct device *dev = imx481->dev;
	struct imx481_reg *regs;
	const char *name;
	unsigned int i;
	int ret;

	ret = device_property_read_string(dev, "firmware-name", &name);
	if (ret)
		return dev_err_probe(dev, ret, "missing firmware-name\n");

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load %s\n", name);

	if (fw->size != IMX481_FW_NUM_REGS * 3)
		return dev_err_probe(dev, -EINVAL, "invalid register table size %zu\n",
				     fw->size);

	regs = devm_kcalloc(dev, IMX481_FW_NUM_REGS, sizeof(*regs), GFP_KERNEL);
	if (!regs)
		return -ENOMEM;

	for (i = 0; i < IMX481_FW_NUM_REGS; i++) {
		const u8 *data = fw->data + i * 3;
		u16 reg = get_unaligned_be16(data);

		if (reg == IMX481_REG_MODE_SELECT)
			return dev_err_probe(dev, -EINVAL, "invalid stream control in %s\n", name);

		regs[i].address = reg;
		regs[i].val = data[2];
	}

	imx481->init_regs.num_of_regs = IMX481_FW_INIT_REGS;
	imx481->init_regs.regs = regs;
	imx481->cur_mode.reg_list.num_of_regs = IMX481_FW_MODE_REGS;
	imx481->cur_mode.reg_list.regs = regs + IMX481_FW_INIT_REGS;

	return 0;
}

static int imx481_get_supplies(struct imx481 *imx481)
{
	struct device *dev = imx481->dev;
	int ret;

	imx481->vaf_enable_gpio = devm_gpiod_get_optional(dev, "vaf-enable", GPIOD_OUT_LOW);
	if (IS_ERR(imx481->vaf_enable_gpio))
		return dev_err_probe(dev, PTR_ERR(imx481->vaf_enable_gpio),
				     "failed to get VAF enable GPIO\n");

	if (imx481->vaf_enable_gpio) {
		if (!imx481->vana_enable_gpio)
			return dev_err_probe(dev, -EINVAL, "missing VANA enable GPIO\n");

		/* The digital and I/O rails stay on between streams. */
		ret = devm_regulator_get_enable(dev, "vdig");
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable VDIG\n");

		ret = devm_regulator_get_enable(dev, "vio");
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable VIO\n");

		return 0;
	}

	imx481->vana = devm_regulator_get(dev, "vana");
	if (IS_ERR(imx481->vana))
		return dev_err_probe(dev, PTR_ERR(imx481->vana),
				     "failed to get VANA\n");

	imx481->vdig = devm_regulator_get(dev, "vdig");
	if (IS_ERR(imx481->vdig))
		return dev_err_probe(dev, PTR_ERR(imx481->vdig),
				     "failed to get VDIG\n");

	imx481->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(imx481->vio))
		return dev_err_probe(dev, PTR_ERR(imx481->vio),
				     "failed to get VIO\n");

	imx481->auxiliary[0].supply = "vaf";
	imx481->auxiliary[1].supply = "vextra0";
	imx481->auxiliary[2].supply = "vextra1";
	imx481->auxiliary[3].supply = "vextra2";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx481->auxiliary),
				      imx481->auxiliary);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get module supplies\n");

	return 0;
}

/**
 * imx481_parse_hw_config() - Parse HW configuration and check if supported
 * @imx481: pointer to imx481 device
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_parse_hw_config(struct imx481 *imx481)
{
	struct fwnode_handle *fwnode = dev_fwnode(imx481->dev);
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY
	};
	struct fwnode_handle *ep;
	u32 rate;
	unsigned int i;
	int ret;

	if (!fwnode)
		return -ENXIO;

	/* The GPIO values are logical; reset is active low in the DT. */
	imx481->reset_gpio = devm_gpiod_get(imx481->dev, "reset",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(imx481->reset_gpio)) {
		dev_err(imx481->dev, "failed to get reset gpio %ld\n",
			PTR_ERR(imx481->reset_gpio));
		return PTR_ERR(imx481->reset_gpio);
	}

	imx481->vana_enable_gpio = devm_gpiod_get_optional(imx481->dev, "vana-enable",
						  GPIOD_OUT_LOW);
	if (IS_ERR(imx481->vana_enable_gpio))
		return dev_err_probe(imx481->dev,
				     PTR_ERR(imx481->vana_enable_gpio),
				     "failed to get VANA enable GPIO\n");

	/* Get sensor input clock */
	imx481->inclk = devm_clk_get(imx481->dev, NULL);
	if (IS_ERR(imx481->inclk)) {
		dev_err(imx481->dev, "could not get inclk\n");
		return PTR_ERR(imx481->inclk);
	}

	ret = device_property_read_u32(imx481->dev, "clock-frequency", &rate);
	if (ret == -EINVAL)
		rate = IMX481_INCLK_24MHZ;
	else if (ret)
		return ret;

	imx481->cur_mode = supported_mode;
	switch (rate) {
	case IMX481_INCLK_24MHZ:
		imx481->link_freq = IMX481_LINK_FREQ_24MHZ;
		imx481->exposure_default = IMX481_EXPOSURE_DEFAULT;
		imx481->init_regs.num_of_regs = ARRAY_SIZE(imx481_init_regs);
		imx481->init_regs.regs = imx481_init_regs;
		break;
	case IMX481_INCLK_19_2MHZ:
		imx481->link_freq = IMX481_LINK_FREQ_19_2MHZ;
		imx481->exposure_default = IMX481_EXPOSURE_19_2MHZ;
		imx481->cur_mode.vblank = 70;
		imx481->cur_mode.vblank_min = 70;
		imx481->cur_mode.pclk = 550400000;
		ret = imx481_load_regs(imx481);
		if (ret)
			return ret;
		break;
	default:
		return dev_err_probe(imx481->dev, -EINVAL, "unsupported input clock %u\n", rate);
	}

	ret = clk_set_rate(imx481->inclk, rate);
	if (ret)
		return dev_err_probe(imx481->dev, ret, "could not set input clock\n");

	if (clk_get_rate(imx481->inclk) != rate)
		return dev_err_probe(imx481->dev, -EINVAL, "inclk frequency mismatch\n");

	ret = imx481_get_supplies(imx481);
	if (ret)
		return ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -ENXIO;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus_type != V4L2_MBUS_CSI2_DPHY) {
		dev_err(imx481->dev, "endpoint must use D-PHY\n");
		ret = -EINVAL;
		goto done_endpoint_free;
	}

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX481_NUM_DATA_LANES) {
		dev_err(imx481->dev,
			"number of CSI2 data lanes %d is not supported\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto done_endpoint_free;
	}

	if (!bus_cfg.nr_of_link_frequencies) {
		dev_err(imx481->dev, "no link frequencies defined\n");
		ret = -EINVAL;
		goto done_endpoint_free;
	}

	for (i = 0; i < bus_cfg.nr_of_link_frequencies; i++)
		if (bus_cfg.link_frequencies[i] == imx481->link_freq)
			goto done_endpoint_free;

	ret = -EINVAL;

done_endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/* V4l2 subdevice ops */
static const struct v4l2_subdev_video_ops imx481_video_ops = {
	.s_stream = imx481_set_stream,
};

static const struct v4l2_subdev_pad_ops imx481_pad_ops = {
	.enum_mbus_code = imx481_enum_mbus_code,
	.enum_frame_size = imx481_enum_frame_size,
	.get_fmt = imx481_get_pad_format,
	.set_fmt = imx481_set_pad_format,
	.get_selection = imx481_get_selection,
};

static const struct v4l2_subdev_ops imx481_subdev_ops = {
	.video = &imx481_video_ops,
	.pad = &imx481_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx481_internal_ops = {
	.init_state = imx481_init_state,
};

static int imx481_power_on_gpios(struct imx481 *imx481)
{
	int ret;

	gpiod_set_value_cansleep(imx481->vana_enable_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(imx481->vaf_enable_gpio, 1);
	usleep_range(3000, 4000);

	ret = clk_prepare_enable(imx481->inclk);
	if (ret) {
		gpiod_set_value_cansleep(imx481->vaf_enable_gpio, 0);
		gpiod_set_value_cansleep(imx481->vana_enable_gpio, 0);
		return ret;
	}

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(imx481->reset_gpio, 0);
	usleep_range(2000, 3000);

	return 0;
}

/**
 * imx481_power_on() - Sensor power on sequence
 * @dev: pointer to i2c device
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx481 *imx481 = to_imx481(sd);
	int ret;

	if (imx481->vaf_enable_gpio)
		return imx481_power_on_gpios(imx481);

	ret = regulator_bulk_enable(ARRAY_SIZE(imx481->auxiliary), imx481->auxiliary);
	if (ret)
		return ret;

	ret = regulator_set_voltage(imx481->vana, IMX481_VANA_MIN_UV,
				    IMX481_VANA_MAX_UV);
	if (ret)
		goto error_auxiliary;

	ret = regulator_enable(imx481->vana);
	if (ret)
		goto error_vana_voltage;

	gpiod_set_value_cansleep(imx481->vana_enable_gpio, 1);
	usleep_range(1000, 2000);

	ret = regulator_set_load(imx481->vdig, IMX481_VDIG_LOAD_UA);
	if (ret)
		goto error_vana;

	ret = regulator_enable(imx481->vdig);
	if (ret)
		goto error_vdig_load;
	usleep_range(1000, 2000);

	ret = regulator_enable(imx481->vio);
	if (ret)
		goto error_vdig;
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(imx481->inclk);
	if (ret) {
		dev_err(imx481->dev, "failed to enable input clock\n");
		goto error_vio;
	}

	usleep_range(1000, 1200);
	gpiod_set_value_cansleep(imx481->reset_gpio, 0);
	usleep_range(1000, 2000);

	return 0;

error_vio:
	regulator_disable(imx481->vio);
error_vdig:
	regulator_disable(imx481->vdig);
error_vdig_load:
	regulator_set_load(imx481->vdig, 0);
error_vana:
	gpiod_set_value_cansleep(imx481->vana_enable_gpio, 0);
	regulator_disable(imx481->vana);
error_vana_voltage:
	regulator_set_voltage(imx481->vana, 0, IMX481_VANA_MAX_UV);
error_auxiliary:
	regulator_bulk_disable(ARRAY_SIZE(imx481->auxiliary), imx481->auxiliary);

	return ret;
}

/**
 * imx481_power_off() - Sensor power off sequence
 * @dev: pointer to i2c device
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx481 *imx481 = to_imx481(sd);

	if (imx481->lens_active) {
		u8 standby[] = { 2, 0x40 };

		imx481_focus(imx481, 0);
		i2c_master_send(imx481->lens, standby, sizeof(standby));
		imx481->lens_active = false;
		imx481->position = 0;
	}

	gpiod_set_value_cansleep(imx481->reset_gpio, 1);
	if (imx481->vaf_enable_gpio) {
		usleep_range(1000, 2000);
		clk_disable_unprepare(imx481->inclk);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(imx481->vaf_enable_gpio, 0);
		gpiod_set_value_cansleep(imx481->vana_enable_gpio, 0);
		return 0;
	}

	clk_disable_unprepare(imx481->inclk);
	regulator_disable(imx481->vio);
	regulator_disable(imx481->vdig);
	regulator_set_load(imx481->vdig, 0);
	gpiod_set_value_cansleep(imx481->vana_enable_gpio, 0);
	regulator_disable(imx481->vana);
	regulator_set_voltage(imx481->vana, 0, IMX481_VANA_MAX_UV);
	regulator_bulk_disable(ARRAY_SIZE(imx481->auxiliary), imx481->auxiliary);

	return 0;
}

/**
 * imx481_init_controls() - Initialize sensor subdevice controls
 * @imx481: pointer to imx481 device
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_init_controls(struct imx481 *imx481)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &imx481->ctrl_handler;
	const struct imx481_mode *mode = &imx481->cur_mode;
	struct v4l2_fwnode_device_properties props;
	u32 lpfr;
	int ret;

	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 9);
	if (ret)
		return ret;

	/* Serialize controls with sensor device */
	ctrl_hdlr->lock = &imx481->mutex;

	if (imx481->lens)
		v4l2_ctrl_new_std(ctrl_hdlr, &imx481_ctrl_ops,
				  V4L2_CID_FOCUS_ABSOLUTE, imx481->far_code,
				  imx481->near_code, 1, imx481->far_code);

	/* Initialize exposure and gain */
	lpfr = mode->vblank + mode->height;
	imx481->exp_ctrl = v4l2_ctrl_new_std(ctrl_hdlr,
					     &imx481_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX481_EXPOSURE_MIN,
					     lpfr - IMX481_EXPOSURE_OFFSET,
					     IMX481_EXPOSURE_STEP,
					     imx481->exposure_default);

	imx481->again_ctrl = v4l2_ctrl_new_std(ctrl_hdlr,
					       &imx481_ctrl_ops,
					       V4L2_CID_ANALOGUE_GAIN,
					       IMX481_AGAIN_MIN,
					       IMX481_AGAIN_MAX,
					       IMX481_AGAIN_STEP,
					       IMX481_AGAIN_DEFAULT);

	v4l2_ctrl_cluster(2, &imx481->exp_ctrl);

	imx481->vblank_ctrl = v4l2_ctrl_new_std(ctrl_hdlr,
						&imx481_ctrl_ops,
						V4L2_CID_VBLANK,
						mode->vblank_min,
						mode->vblank_max,
						1, mode->vblank);

	/* Read only controls */
	imx481->pclk_ctrl = v4l2_ctrl_new_std(ctrl_hdlr,
					      &imx481_ctrl_ops,
					      V4L2_CID_PIXEL_RATE,
					      mode->pclk, mode->pclk,
					      1, mode->pclk);

	imx481->link_freq_ctrl = v4l2_ctrl_new_int_menu(ctrl_hdlr,
							&imx481_ctrl_ops,
							V4L2_CID_LINK_FREQ,
							0, mode->link_freq_idx,
							&imx481->link_freq);
	if (imx481->link_freq_ctrl)
		imx481->link_freq_ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx481->hblank_ctrl = v4l2_ctrl_new_std(ctrl_hdlr,
						&imx481_ctrl_ops,
						V4L2_CID_HBLANK,
						IMX481_REG_MIN,
						IMX481_REG_MAX,
						1, mode->hblank);
	if (imx481->hblank_ctrl)
		imx481->hblank_ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ret = v4l2_fwnode_device_parse(imx481->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx481_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(imx481->dev, "control init failed: %d\n",
			ret);
		goto error_free_hdlr;
	}

	imx481->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

/* The AK7374 shares its power sequence with the sensor. */
static int imx481_find_lens(struct imx481 *imx481)
{
	u8 *data __free(kfree) = NULL;
	struct i2c_client *client = v4l2_get_subdevdata(&imx481->sd);
	struct device *dev = imx481->dev;
	struct nvmem_cell *cell;
	u16 near, far;
	size_t len;

	cell = devm_nvmem_cell_get(dev, "focus");
	if (IS_ERR(cell))
		return PTR_ERR(cell) == -EPROBE_DEFER ? -EPROBE_DEFER : 0;

	data = nvmem_cell_read(cell, &len);
	if (IS_ERR(data))
		return PTR_ERR(data) == -EPROBE_DEFER ? -EPROBE_DEFER : 0;
	if (len != 4)
		return 0;

	near = get_unaligned_le16(data);
	far = get_unaligned_le16(data + 2);
	if (!far || near <= far || near > 1023)
		return 0;

	imx481->lens = devm_i2c_new_dummy_device(dev, client->adapter, 0x0c);
	if (IS_ERR(imx481->lens)) {
		imx481->lens = NULL;
		return 0;
	}

	imx481->far_code = far;
	imx481->near_code = near;

	return 0;
}

/**
 * imx481_probe() - I2C client device binding
 * @client: pointer to i2c client device
 *
 * Return: 0 if successful, error code otherwise.
 */
static int imx481_probe(struct i2c_client *client)
{
	struct imx481 *imx481;
	const char *name;
	int ret;

	imx481 = devm_kzalloc(&client->dev, sizeof(*imx481), GFP_KERNEL);
	if (!imx481)
		return -ENOMEM;

	imx481->dev = &client->dev;
	name = device_get_match_data(&client->dev);
	if (!name)
		return -ENODEV;

	/* Initialize subdev */
	v4l2_i2c_subdev_init(&imx481->sd, client, &imx481_subdev_ops);
	imx481->sd.internal_ops = &imx481_internal_ops;

	ret = imx481_parse_hw_config(imx481);
	if (ret) {
		dev_err(imx481->dev, "HW configuration is not supported\n");
		return ret;
	}

	mutex_init(&imx481->mutex);

	ret = imx481_power_on(imx481->dev);
	if (ret) {
		dev_err(imx481->dev, "failed to power-on the sensor\n");
		goto error_mutex_destroy;
	}

	/* Check module identity */
	ret = imx481_detect(imx481);
	if (ret) {
		dev_err(imx481->dev, "failed to find sensor: %d\n", ret);
		goto error_power_off;
	}

	if (imx481->vaf_enable_gpio) {
		ret = imx481_find_lens(imx481);
		if (ret)
			goto error_power_off;
	}

	imx481->vblank = imx481->cur_mode.vblank;

	ret = imx481_init_controls(imx481);
	if (ret) {
		dev_err(imx481->dev, "failed to init controls: %d\n", ret);
		goto error_power_off;
	}

	/* Initialize subdev */
	imx481->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx481->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	v4l2_i2c_subdev_set_name(&imx481->sd, client, name, NULL);

	/* Initialize source pad */
	imx481->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&imx481->sd.entity, 1, &imx481->pad);
	if (ret) {
		dev_err(imx481->dev, "failed to init entity pads: %d\n", ret);
		goto error_handler_free;
	}

	ret = v4l2_async_register_subdev_sensor(&imx481->sd);
	if (ret < 0) {
		dev_err(imx481->dev,
			"failed to register async subdev: %d\n", ret);
		goto error_media_entity;
	}

	pm_runtime_set_active(imx481->dev);
	pm_runtime_enable(imx481->dev);
	pm_runtime_idle(imx481->dev);

	return 0;

error_media_entity:
	media_entity_cleanup(&imx481->sd.entity);
error_handler_free:
	v4l2_ctrl_handler_free(imx481->sd.ctrl_handler);
error_power_off:
	imx481_power_off(imx481->dev);
error_mutex_destroy:
	mutex_destroy(&imx481->mutex);

	return ret;
}

/**
 * imx481_remove() - I2C client device unbinding
 * @client: pointer to I2C client device
 *
 * Return: 0 if successful, error code otherwise.
 */
static void imx481_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx481 *imx481 = to_imx481(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx481_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);

	mutex_destroy(&imx481->mutex);
}

static const struct dev_pm_ops imx481_pm_ops = {
	SET_RUNTIME_PM_OPS(imx481_power_off, imx481_power_on, NULL)
};

static const struct of_device_id imx481_of_match[] = {
	{ .compatible = "sony,imx481", .data = "imx481" },
	{ }
};

MODULE_DEVICE_TABLE(of, imx481_of_match);

static struct i2c_driver imx481_driver = {
	.probe = imx481_probe,
	.remove = imx481_remove,
	.driver = {
		.name = "imx481",
		.pm = &imx481_pm_ops,
		.of_match_table = imx481_of_match,
	},
};

module_i2c_driver(imx481_driver);

MODULE_DESCRIPTION("Sony IMX481 sensor driver");
MODULE_LICENSE("GPL");

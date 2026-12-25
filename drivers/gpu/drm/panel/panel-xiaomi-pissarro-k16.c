// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi Redmi Note 11 Pro+ 5G (K16) 1080x2400 AMOLED video-mode DSI panel
 *
 * Supports both panel variants shipped on K16 (pissarro):
 * - k16_38_0c_0a (Samsung S6E8FC3, DCS reg 0xDA == 0x05)
 * - k16_38_0e_0b (DB7F2010, DCS reg 0xDA > 0x0a)
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#define K16_MAX_BRIGHTNESS	2047
#define K16_DEFAULT_BRIGHTNESS	1023
#define K16_DCS_RDID1		0xda

struct k16_panel {
	struct drm_panel panel;
	struct drm_connector *connector;
	struct mipi_dsi_device *dsi;
	struct regulator *vci;
	struct gpio_desc *vddi_enable;
	struct gpio_desc *reset_gpio;
	struct mutex lock;
	bool vci_enabled;
	bool splash;
	bool powered_off;
	bool enabled;
	bool id_probed;
	bool is_0e_0b;
};

static inline struct k16_panel *to_k16_panel(struct drm_panel *panel)
{
	return container_of(panel, struct k16_panel, panel);
}

static const struct drm_display_mode k16_modes[] = {
	{
		/* 120 Hz: VFP=20, VSA=2, VBP=10 (vtotal=2432) */
		.clock = 365384,
		.hdisplay = 1080,
		.hsync_start = 1080 + 98,
		.hsync_end = 1080 + 98 + 16,
		.htotal = 1080 + 98 + 16 + 58,
		.vdisplay = 2400,
		.vsync_start = 2400 + 20,
		.vsync_end = 2400 + 20 + 2,
		.vtotal = 2400 + 20 + 2 + 10,
		.width_mm = 70,
		.height_mm = 155,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	{
		/* 60 Hz: VFP=2452, VSA=2, VBP=10 (vtotal=4864) */
		.clock = 365384,
		.hdisplay = 1080,
		.hsync_start = 1080 + 98,
		.hsync_end = 1080 + 98 + 16,
		.htotal = 1080 + 98 + 16 + 58,
		.vdisplay = 2400,
		.vsync_start = 2400 + 2452,
		.vsync_end = 2400 + 2452 + 2,
		.vtotal = 2400 + 2452 + 2 + 10,
		.width_mm = 70,
		.height_mm = 155,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static const u8 k16_dsc_pps[90] = {
	0x9e, 0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60, 0x04,
	0x38, 0x00, 0x28, 0x02, 0x1c, 0x02, 0x1c, 0x02, 0x00, 0x02,
	0x0e, 0x00, 0x20, 0x03, 0xdd, 0x00, 0x07, 0x00, 0x0c, 0x02,
	0x77, 0x02, 0x8b, 0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20,
	0x00, 0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38, 0x46,
	0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b, 0x7d, 0x7e, 0x01,
	0x02, 0x01, 0x00, 0x09, 0x40, 0x09, 0xbe, 0x19, 0xfc, 0x19,
	0xfa, 0x19, 0xf8, 0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a,
	0xf6, 0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4, 0x00,
};

static unsigned int k16_get_vrefresh(struct k16_panel *ctx)
{
	struct drm_connector *connector = ctx->connector;

	if (!connector || !connector->state || !connector->state->crtc ||
	    !connector->state->crtc->state)
		return 120;

	return drm_mode_vrefresh(&connector->state->crtc->state->mode);
}

static int k16_write_brightness(struct k16_panel *ctx, u16 brightness)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	const u8 bl_cmd[3] = {
		MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
		brightness >> 8,
		brightness & 0xff,
	};

	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
	return dsi_ctx.accum_err;
}

static void k16_identify_panel(struct k16_panel *ctx)
{
	u8 id1 = 0;
	int ret;

	if (ctx->id_probed)
		return;

	ret = mipi_dsi_dcs_read(ctx->dsi, K16_DCS_RDID1, &id1, 1);
	if (ret < 0) {
		dev_warn(&ctx->dsi->dev,
			 "failed to read panel ID1 (%d), assuming 38_0c_0a\n",
			 ret);
		ctx->is_0e_0b = false;
		return;
	}

	ctx->is_0e_0b = id1 > 0x0a;
	ctx->id_probed = true;
	dev_info(&ctx->dsi->dev, "detected K16 panel ID1=0x%02x (%s)\n", id1,
		 ctx->is_0e_0b ? "38_0e_0b/db7f2010" : "38_0c_0a/s6e8fc3");
}

static void k16_write_fps(struct mipi_dsi_multi_context *dsi_ctx,
			  unsigned int vrefresh)
{
	const u8 fps_cmd[2] = { 0x60, vrefresh >= 90 ? 0x01 : 0x21 };

	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, fps_cmd, sizeof(fps_cmd));
}

static void k16_send_refresh(struct k16_panel *ctx,
			     struct mipi_dsi_multi_context *dsi_ctx,
			     unsigned int vrefresh)
{
	if (ctx->is_0e_0b) {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a);
		k16_write_fps(dsi_ctx, vrefresh);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x07);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5);
	} else {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
		k16_write_fps(dsi_ctx, vrefresh);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x0b);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
	}
}

static void k16_init_0c_0a(struct mipi_dsi_multi_context *dsi_ctx,
			   unsigned int vrefresh)
{
	mipi_dsi_dcs_exit_sleep_mode_multi(dsi_ctx);
	mipi_dsi_msleep(dsi_ctx, 20);

	/* Dimming control */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x01, 0x31);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xdf, 0x09, 0x30, 0x95, 0x46, 0xe9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Compression enable and PPS */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9d, 0x01);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, k16_dsc_pps, sizeof(k16_dsc_pps));

	/* Level 2 access enable and refresh rate */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	k16_write_fps(dsi_ctx, vrefresh);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x0b);

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x15, 0xf6);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf6, 0xf0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x28, 0xf6);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf6, 0xf0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x3b, 0xf6);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf6, 0xf0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x0a, 0xf4);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf4, 0x98);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x11, 0xf4);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf4, 0xee);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x18, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x1c);

	/* Flat gamma control */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x88, 0xb1);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb1,
				     0x27, 0x0d, 0xfb, 0x0f, 0xa4, 0x86, 0x01, 0xff, 0x10,
				     0x33, 0xff, 0x10, 0xff, 0x35, 0x34, 0x5a, 0x0a, 0x0a, 0x0a,
				     0x29, 0x29, 0x29, 0x37, 0x37, 0x37, 0x41, 0x41, 0x41, 0x45,
				     0x45, 0x45, 0x1b, 0x2f, 0xda, 0x18, 0x74, 0x80, 0x00, 0x00,
				     0x22);

	/* VINT voltage control */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x11, 0xfe);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfe, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0xa5, 0xa5);

	/* Dimming setting */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x0d, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x0c, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x0b);

	/* Level 2 access disable */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x51, 0x00, 0x00);

	mipi_dsi_msleep(dsi_ctx, 100);
	mipi_dsi_dcs_set_display_on_multi(dsi_ctx);
}

static void k16_init_0e_0b(struct mipi_dsi_multi_context *dsi_ctx,
			   unsigned int vrefresh)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a);
	k16_write_fps(dsi_ctx, vrefresh);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x07);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5);

	mipi_dsi_msleep(dsi_ctx, 10);
	mipi_dsi_dcs_exit_sleep_mode_multi(dsi_ctx);
	mipi_dsi_msleep(dsi_ctx, 20);

	/* FFC setting OSC 96.3 MHz */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x2c, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xe0,
				     0x00, 0x03, 0xc2, 0x07, 0x85, 0x03, 0x39,
				     0x05, 0x6d, 0x05, 0x51, 0x06, 0xc3, 0x12,
				     0x9e, 0x44);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x38, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xe0, 0xf3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x41, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xe0, 0x13);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5);

	/* 11-bit dimming on */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x01, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5);

	/* Compression enable and PPS */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9d, 0x01);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, k16_dsc_pps, sizeof(k16_dsc_pps));

	/* Flat gamma control */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x88, 0xb1, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb1, 0x27, 0x0d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5);

	/* Dimming setting */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x0d, 0xb2, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x0c, 0xb2, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x07);

	/* FPS setting */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x2c, 0xf2, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5);

	mipi_dsi_msleep(dsi_ctx, 100);
	mipi_dsi_dcs_set_display_on_multi(dsi_ctx);
}

static int k16_prepare(struct drm_panel *panel)
{
	struct k16_panel *ctx = to_k16_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned int vrefresh = k16_get_vrefresh(ctx);

	mutex_lock(&ctx->lock);
	if (ctx->splash) {
		ctx->splash = false;
		k16_identify_panel(ctx);
		k16_send_refresh(ctx, &dsi_ctx, vrefresh);
		mutex_unlock(&ctx->lock);
		return dsi_ctx.accum_err;
	}

	if (ctx->powered_off) {
		gpiod_set_value_cansleep(ctx->vddi_enable, 1);
		if (ctx->vci && !ctx->vci_enabled) {
			int ret = regulator_enable(ctx->vci);

			if (ret) {
				gpiod_set_value_cansleep(ctx->vddi_enable, 0);
				mutex_unlock(&ctx->lock);
				return ret;
			}
			ctx->vci_enabled = true;
		}

		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		usleep_range(12000, 13000);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		usleep_range(2000, 3000);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		usleep_range(12000, 13000);

		k16_identify_panel(ctx);
		if (ctx->is_0e_0b)
			k16_init_0e_0b(&dsi_ctx, vrefresh);
		else
			k16_init_0c_0a(&dsi_ctx, vrefresh);

		if (dsi_ctx.accum_err) {
			if (ctx->vci && ctx->vci_enabled) {
				regulator_disable(ctx->vci);
				ctx->vci_enabled = false;
			}
			gpiod_set_value_cansleep(ctx->vddi_enable, 0);
			gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		} else {
			ctx->powered_off = false;
		}
	} else {
		k16_send_refresh(ctx, &dsi_ctx, vrefresh);
	}
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static int k16_enable(struct drm_panel *panel)
{
	struct k16_panel *ctx = to_k16_panel(panel);

	mutex_lock(&ctx->lock);
	ctx->enabled = true;
	if (ctx->panel.backlight)
		k16_write_brightness(ctx,
				     backlight_get_brightness(ctx->panel.backlight));
	mutex_unlock(&ctx->lock);

	return 0;
}

static int k16_disable(struct drm_panel *panel)
{
	struct k16_panel *ctx = to_k16_panel(panel);

	mutex_lock(&ctx->lock);
	if (ctx->enabled) {
		k16_write_brightness(ctx, 0);
		msleep(20);
		ctx->enabled = false;
	}
	mutex_unlock(&ctx->lock);

	return 0;
}

static int k16_unprepare(struct drm_panel *panel)
{
	struct k16_panel *ctx = to_k16_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mutex_lock(&ctx->lock);
	if (!ctx->powered_off) {
		mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
		mipi_dsi_msleep(&dsi_ctx, 10);
		mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
		mipi_dsi_msleep(&dsi_ctx, 150);

		if (ctx->vci && ctx->vci_enabled) {
			regulator_disable(ctx->vci);
			ctx->vci_enabled = false;
		}
		gpiod_set_value_cansleep(ctx->vddi_enable, 0);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);

		ctx->powered_off = true;
		ctx->splash = false;
	}
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static int k16_get_modes(struct drm_panel *panel,
			 struct drm_connector *connector)
{
	struct k16_panel *ctx = to_k16_panel(panel);
	struct drm_display_mode *mode;
	unsigned int i;

	ctx->connector = connector;

	for (i = 0; i < ARRAY_SIZE(k16_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &k16_modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = k16_modes[0].width_mm;
	connector->display_info.height_mm = k16_modes[0].height_mm;

	return ARRAY_SIZE(k16_modes);
}

static const struct drm_panel_funcs k16_panel_funcs = {
	.prepare = k16_prepare,
	.enable = k16_enable,
	.disable = k16_disable,
	.unprepare = k16_unprepare,
	.get_modes = k16_get_modes,
};

static int k16_bl_update_status(struct backlight_device *bl)
{
	struct k16_panel *ctx = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	mutex_lock(&ctx->lock);
	if (!ctx->enabled || ctx->powered_off) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	ret = k16_write_brightness(ctx, brightness);
	mutex_unlock(&ctx->lock);

	return ret;
}

static const struct backlight_ops k16_bl_ops = {
	.update_status = k16_bl_update_status,
};

static void k16_disable_vci(void *data)
{
	struct k16_panel *ctx = data;

	if (ctx->vci && ctx->vci_enabled) {
		regulator_disable(ctx->vci);
		ctx->vci_enabled = false;
	}
}

static int k16_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties bl_props = {
		.type = BACKLIGHT_RAW,
		.brightness = K16_DEFAULT_BRIGHTNESS,
		.max_brightness = K16_MAX_BRIGHTNESS,
	};
	struct k16_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct k16_panel, panel,
				   &k16_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	ctx->splash = true;
	mutex_init(&ctx->lock);
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->vci = devm_regulator_get_optional(dev, "vci");
	if (IS_ERR(ctx->vci)) {
		ret = PTR_ERR(ctx->vci);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "failed to get vci supply\n");
		ctx->vci = NULL;
	}

	if (ctx->vci) {
		ret = regulator_enable(ctx->vci);
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable vci supply\n");
		ctx->vci_enabled = true;
		ret = devm_add_action_or_reset(dev, k16_disable_vci, ctx);
		if (ret)
			return ret;
	}

	ctx->vddi_enable = devm_gpiod_get_optional(dev, "vddi-enable",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->vddi_enable))
		return dev_err_probe(dev, PTR_ERR(ctx->vddi_enable),
				     "failed to get vddi-enable gpio\n");

	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO |
			  MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.backlight = devm_backlight_device_register(dev,
							      dev_name(dev),
							      dev, ctx,
							      &k16_bl_ops,
							      &bl_props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register backlight\n");

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	return devm_mipi_dsi_attach(dev, dsi);
}

static const struct of_device_id k16_of_match[] = {
	{ .compatible = "xiaomi,pissarro-k16" },
	{ }
};
MODULE_DEVICE_TABLE(of, k16_of_match);

static struct mipi_dsi_driver k16_driver = {
	.probe = k16_probe,
	.driver = {
		.name = "panel-xiaomi-pissarro-k16",
		.of_match_table = k16_of_match,
	},
};
module_mipi_dsi_driver(k16_driver);

MODULE_DESCRIPTION("Xiaomi Redmi Note 11 Pro+ 5G (K16) AMOLED DSI panel driver");
MODULE_LICENSE("GPL");

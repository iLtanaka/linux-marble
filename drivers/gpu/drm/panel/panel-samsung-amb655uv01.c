// SPDX-License-Identifier: GPL-2.0-only
// Generated with linux-mdss-dsi-panel-driver-generator from vendor device tree:
//   Copyright (c) 2013, The Linux Foundation. All rights reserved.

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/fp_illumination.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct samsung_amb655uv01 {
	struct drm_panel panel;
	struct drm_connector *connector;
	bool high_refresh;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[3];
	struct amb655uv01_fp *fp;
};

#include "panel-samsung-amb655uv01-fp.h"

static inline
struct samsung_amb655uv01 *to_samsung_amb655uv01(struct drm_panel *panel)
{
	return container_of(panel, struct samsung_amb655uv01, panel);
}

static void samsung_amb655uv01_reset(struct samsung_amb655uv01 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

/* These two-byte commands use long packets in the vendor panel sequence. */
static void amb655uv01_long_pair(struct mipi_dsi_multi_context *ctx, u8 cmd, u8 val)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	const u8 data[] = { cmd, val };
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = MIPI_DSI_DCS_LONG_WRITE,
		.flags = MIPI_DSI_MSG_USE_LPM,
		.tx_buf = data,
		.tx_len = sizeof(data),
	};
	ssize_t ret;

	if (ctx->accum_err)
		return;

	ret = dsi->host->ops->transfer(dsi->host, &msg);
	if (ret < 0)
		ctx->accum_err = ret;
}

static int samsung_amb655uv01_on(struct samsung_amb655uv01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;
	u8 payload[89] = { 0x9e };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	/* The panel takes its PPS via DCS 0x9e. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x01);
	/* Keep the decoder in sync with MSM's rate control parameters.
	 * This panel accepts the first 88 bytes of DSC 1.1 PPS via DCS.
	 */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	memcpy(payload + 1, &pps, sizeof(payload) - 1);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, payload, sizeof(payload));
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x00, 0x00, 0x09, 0x5f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd7, 0x07, 0x02, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe5, 0x13, 0xe8, 0xfc);
	amb655uv01_long_pair(&dsi_ctx, 0xed, 0x97);
	amb655uv01_long_pair(&dsi_ctx, 0xb0, 0x1a);
	amb655uv01_long_pair(&dsi_ctx, 0xf9, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x00, 0xff, 0xff, 0x09, 0x15, 0x00,
				     0x73, 0x18, 0x00, 0x00, 0x09, 0x15, 0x43,
				     0x92, 0x00, 0x44, 0x44, 0x00, 0x09, 0x15,
				     0x43, 0x92, 0x00, 0x22, 0x22, 0x09, 0x15,
				     0x43, 0x92, 0x00, 0x11, 0x11, 0x00, 0x09,
				     0x15, 0x43, 0x92, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8b, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x31, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x2b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0xe4, 0x05, 0x00, 0x07, 0xe0, 0x01,
				     0x0c, 0x02, 0xf0, 0x18, 0xfa, 0xe3, 0xfb,
				     0x0a, 0xdf, 0xf9, 0xf5, 0x01, 0xff, 0xff,
				     0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	amb655uv01_long_pair(&dsi_ctx, 0xb0, 0x3b);
	amb655uv01_long_pair(&dsi_ctx, 0xf5, 0x25);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x3f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x60, ctx->high_refresh ? 0x10 : 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x85);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x77);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x10, 0x40, 0x10, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
	mipi_dsi_msleep(&dsi_ctx, 110);
	mipi_dsi_compression_mode_multi(&dsi_ctx, true);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x87);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x5a, 0x5a);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0xa5, 0xa5);

	return dsi_ctx.accum_err;
}

static int samsung_amb655uv01_off(struct samsung_amb655uv01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 11000);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int samsung_amb655uv01_prepare(struct drm_panel *panel)
{
	struct samsung_amb655uv01 *ctx = to_samsung_amb655uv01(panel);
	struct drm_connector *connector = ctx->connector;
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ctx->high_refresh = connector && connector->state && connector->state->crtc &&
		drm_mode_vrefresh(&connector->state->crtc->state->mode) == 90;

	/* VDDIO must settle before VOUT and VDD are enabled. */
	ret = regulator_enable(ctx->supplies[0].consumer);
	if (ret)
		return ret;
	usleep_range(2000, 3000);
	ret = regulator_enable(ctx->supplies[1].consumer);
	if (ret)
		goto disable_io;
	ret = regulator_enable(ctx->supplies[2].consumer);
	if (ret)
		goto disable_vout;

	samsung_amb655uv01_reset(ctx);

	ret = samsung_amb655uv01_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		goto power_off;
	}

	amb655uv01_fp_panel(ctx->fp, true);
	return 0;

power_off:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->supplies[2].consumer);
disable_vout:
	regulator_disable(ctx->supplies[1].consumer);
	usleep_range(1000, 2000);
disable_io:
	regulator_disable(ctx->supplies[0].consumer);
	return ret;
}

static int samsung_amb655uv01_unprepare(struct drm_panel *panel)
{
	struct samsung_amb655uv01 *ctx = to_samsung_amb655uv01(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	amb655uv01_fp_panel(ctx->fp, false);
	ret = samsung_amb655uv01_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->supplies[2].consumer);
	regulator_disable(ctx->supplies[1].consumer);
	usleep_range(1000, 2000);
	regulator_disable(ctx->supplies[0].consumer);

	return 0;
}

static const struct drm_display_mode samsung_amb655uv01_modes[] = {
	{
		/* Command mode: MSM derives the lane rate from compressed
		 * htotal. 360 compressed pixels + 390 blank clocks gives
		 * 108.8 MHz on 24-bit RGB, or 652.8 Mbit/s per lane.
		 */
		.clock = 213248,
		.hdisplay = 1080,
		.hsync_start = 1080 + 358,
		.hsync_end = 1080 + 358 + 24,
		.htotal = 1080 + 358 + 24 + 8,
		.vdisplay = 2400,
		.vsync_start = 2400 + 8,
		.vsync_end = 2400 + 8 + 4,
		.vtotal = 2400 + 8 + 4 + 6,
		.width_mm = 70,
		.height_mm = 151,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	}, {
		/* At 90 Hz, 360 compressed pixels + 140 blank clocks keep
		 * the same 108.8 MHz DSC pixel clock as the 60 Hz mode.
		 */
		.clock = 265472,
		.hdisplay = 1080,
		.hsync_start = 1080 + 108,
		.hsync_end = 1080 + 108 + 24,
		.htotal = 1080 + 108 + 24 + 8,
		.vdisplay = 2400,
		.vsync_start = 2400 + 8,
		.vsync_end = 2400 + 8 + 4,
		.vtotal = 2400 + 8 + 4 + 6,
		.width_mm = 70,
		.height_mm = 151,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static int samsung_amb655uv01_get_modes(struct drm_panel *panel,
					struct drm_connector *connector)
{
	struct samsung_amb655uv01 *ctx = to_samsung_amb655uv01(panel);
	const struct drm_display_mode *modes = samsung_amb655uv01_modes;
	int i;

	ctx->connector = connector;
	for (i = 0; i < ARRAY_SIZE(samsung_amb655uv01_modes); i++) {
		struct drm_display_mode *mode = drm_mode_duplicate(connector->dev, &modes[i]);

		if (!mode)
			break;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}
	connector->display_info.width_mm = modes[0].width_mm;
	connector->display_info.height_mm = modes[0].height_mm;

	return i;
}

static const struct drm_panel_funcs samsung_amb655uv01_panel_funcs = {
	.prepare = samsung_amb655uv01_prepare,
	.unprepare = samsung_amb655uv01_unprepare,
	.get_modes = samsung_amb655uv01_get_modes,
};

static int samsung_amb655uv01_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct samsung_amb655uv01 *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);

	guard(mutex)(&ctx->fp->lock);
	if (ctx->fp->active)
		return brightness ? 0 : amb655uv01_fp_off_locked(ctx->fp);

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	return mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
}

static int samsung_amb655uv01_bl_get_brightness(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct samsung_amb655uv01 *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness;
	int ret;

	guard(mutex)(&ctx->fp->lock);
	if (ctx->fp->active)
		return backlight_get_brightness(bl);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_get_display_brightness_large(dsi, &brightness);

	return ret < 0 ? ret : brightness;
}

static const struct backlight_ops samsung_amb655uv01_bl_ops = {
	.update_status = samsung_amb655uv01_bl_update_status,
	.get_brightness = samsung_amb655uv01_bl_get_brightness,
};

static struct backlight_device *
samsung_amb655uv01_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 1048,
		.max_brightness = 1740,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &samsung_amb655uv01_bl_ops, &props);
}

static int samsung_amb655uv01_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct samsung_amb655uv01 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct samsung_amb655uv01, panel,
				   &samsung_amb655uv01_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio), "Failed to get reset GPIO\n");

	ctx->supplies[0].supply = "vddio";
	ctx->supplies[1].supply = "vout";
	ctx->supplies[2].supply = "vdd";
	ctx->supplies[0].init_load_uA = 62000;
	ctx->supplies[1].init_load_uA = 62000;
	ctx->supplies[2].init_load_uA = 857000;

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to get regulators\n");

	ret = regulator_set_voltage(ctx->supplies[0].consumer, 1800000, 1800000);
	if (ret)
		return dev_err_probe(dev, ret, "VDDIO voltage\n");
	/* PM8150A L2 uses an 8 mV step. */
	ret = regulator_set_voltage(ctx->supplies[1].consumer, 1300000, 1304000);
	if (ret)
		return dev_err_probe(dev, ret, "VOUT voltage\n");
	ret = regulator_set_voltage(ctx->supplies[2].consumer, 3000000, 3000000);
	if (ret)
		return dev_err_probe(dev, ret, "VDD voltage\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	ret = amb655uv01_fp_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register fingerprint illumination\n");

	ctx->panel.backlight = samsung_amb655uv01_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");
	ctx->panel.prepare_prev_first = true;

	drm_panel_add(&ctx->panel);

	/* This panel only supports DSC; unconditionally enable it */
	dsi->dsc = &ctx->dsc;

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;

	ctx->dsc.slice_height = 48;
	ctx->dsc.slice_width = 540;
	/*
	 * TODO: hdisplay should be read from the selected mode once
	 * it is passed back to drm_panel (in prepare?)
	 */
	WARN_ON(1080 % ctx->dsc.slice_width);
	ctx->dsc.slice_count = 1080 / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to attach to DSI host: %d\n", ret);
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	return 0;
}

static void samsung_amb655uv01_remove(struct mipi_dsi_device *dsi)
{
	struct samsung_amb655uv01 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	amb655uv01_fp_panel(ctx->fp, false);
	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id samsung_amb655uv01_of_match[] = {
	{ .compatible = "samsung,amb655uv01" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, samsung_amb655uv01_of_match);

static struct mipi_dsi_driver samsung_amb655uv01_driver = {
	.probe = samsung_amb655uv01_probe,
	.remove = samsung_amb655uv01_remove,
	.driver = {
		.name = "panel-samsung-amb655uv01",
		.of_match_table = samsung_amb655uv01_of_match,
	},
};
module_mipi_dsi_driver(samsung_amb655uv01_driver);

MODULE_DESCRIPTION("DRM driver for Samsung AMB655UV01 panel");
MODULE_LICENSE("GPL");

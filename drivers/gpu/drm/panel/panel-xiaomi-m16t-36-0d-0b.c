// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Omamobile marble port contributors
// Derived from stock vendor device tree (qcom,mdss_dsi_m16t_36_0d_0b_dsc_vid,
// dsi_panel_pwr_supply_0b_m16t) for Xiaomi POCO F5 (marble) Tianma/Visionox
// M16T "36 0d 0b" 1080x2400 @ 120 Hz video-mode DSC panel.

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct xiaomi_m16t_0d_0b {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	/* Stock order (dsi_panel_pwr_supply_0b_m16t): vddio -> vci -> vddd */
	struct regulator_bulk_data supplies[3];
};

static inline struct xiaomi_m16t_0d_0b *
to_xiaomi_m16t_0d_0b(struct drm_panel *panel)
{
	return container_of_const(panel, struct xiaomi_m16t_0d_0b, panel);
}

static void xiaomi_m16t_0d_0b_reset(struct xiaomi_m16t_0d_0b *ctx)
{
	/* Stock qcom,mdss-dsi-reset-sequence = <0x00 0x01 0x01 0x14>
	 * With GPIO_ACTIVE_LOW: 1 = physical LOW (1ms), 0 = physical HIGH (20ms).
	 */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(20000, 21000);
}

static int xiaomi_m16t_0d_0b_on(struct xiaomi_m16t_0d_0b *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;
	u8 pps_cmd[95];

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	pps_cmd[0] = 0x70;
	memcpy(&pps_cmd[1], &pps, 94);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0,
				     0x84, 0x35, 0x90, 0x14, 0xc0, 0x00, 0x29,
				     0x2c, 0x0b, 0x00, 0x32, 0x00, 0x2d, 0x1e,
				     0x00, 0x32, 0x00, 0x00, 0x05, 0x05, 0x0b,
				     0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x01);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x01);
	/* 0x6c = 0x02 selects 120 Hz mode (0x00 = 60 Hz, 0x01 = 90 Hz) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6c, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x00);
	/* Send 94-byte DSC PPS via vendor register 0x70 matching host ctx->dsc */
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, pps_cmd, sizeof(pps_cmd));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf9, 0xa8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf9, 0xb9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf6, 0x51, 0x44);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd6, 0x00);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	/* Also emit standard MIPI 0x0A PPS and compression enable */
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	mipi_dsi_compression_mode_multi(&dsi_ctx, true);

	return dsi_ctx.accum_err;
}

static int xiaomi_m16t_0d_0b_off(struct xiaomi_m16t_0d_0b *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int xiaomi_m16t_0d_0b_prepare(struct drm_panel *panel)
{
	struct xiaomi_m16t_0d_0b *ctx = to_xiaomi_m16t_0d_0b(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	/* Stock dsi_panel_pwr_supply_0b_m16t order/delays:
	 * vddio 1.8V (+10ms) -> vci 3.0V (+10ms) -> vddd 1.25V (+0ms)
	 */
	ret = regulator_enable(ctx->supplies[0].consumer);
	if (ret < 0)
		return ret;
	usleep_range(10000, 11000);

	ret = regulator_enable(ctx->supplies[1].consumer);
	if (ret < 0)
		goto err_vddio;
	usleep_range(10000, 11000);

	ret = regulator_enable(ctx->supplies[2].consumer);
	if (ret < 0)
		goto err_vci;

	xiaomi_m16t_0d_0b_reset(ctx);

	ret = xiaomi_m16t_0d_0b_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize m16t 36_0d_0b panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_disable(ctx->supplies[2].consumer);
		usleep_range(2000, 3000);
		regulator_disable(ctx->supplies[1].consumer);
		usleep_range(2000, 3000);
		regulator_disable(ctx->supplies[0].consumer);
		return ret;
	}

	return 0;

err_vci:
	regulator_disable(ctx->supplies[1].consumer);
err_vddio:
	regulator_disable(ctx->supplies[0].consumer);
	return ret;
}

static int xiaomi_m16t_0d_0b_unprepare(struct drm_panel *panel)
{
	struct xiaomi_m16t_0d_0b *ctx = to_xiaomi_m16t_0d_0b(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = xiaomi_m16t_0d_0b_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize m16t 36_0d_0b panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->supplies[2].consumer);
	usleep_range(2000, 3000);
	regulator_disable(ctx->supplies[1].consumer);
	usleep_range(2000, 3000);
	regulator_disable(ctx->supplies[0].consumer);
	usleep_range(2000, 3000);

	return 0;
}

static const struct drm_display_mode xiaomi_m16t_0d_0b_mode = {
	/* Stock timing@0: 1080x2400 @ 120 Hz, hfp=48 hsync=4 hbp=64, vfp=16 vsync=4 vbp=12 */
	.clock = (1080 + 48 + 4 + 64) * (2400 + 16 + 4 + 12) * 120 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 48,
	.hsync_end = 1080 + 48 + 4,
	.htotal = 1080 + 48 + 4 + 64,
	.vdisplay = 2400,
	.vsync_start = 2400 + 16,
	.vsync_end = 2400 + 16 + 4,
	.vtotal = 2400 + 16 + 4 + 12,
	.width_mm = 70,
	.height_mm = 155,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int xiaomi_m16t_0d_0b_get_modes(struct drm_panel *panel,
				       struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector,
						    &xiaomi_m16t_0d_0b_mode);
}

static const struct drm_panel_funcs xiaomi_m16t_0d_0b_panel_funcs = {
	.prepare = xiaomi_m16t_0d_0b_prepare,
	.unprepare = xiaomi_m16t_0d_0b_unprepare,
	.get_modes = xiaomi_m16t_0d_0b_get_modes,
};

static int xiaomi_m16t_0d_0b_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	if (ret < 0)
		return ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return 0;
}

static int xiaomi_m16t_0d_0b_bl_get_brightness(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness;
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_get_display_brightness_large(dsi, &brightness);
	if (ret < 0)
		return ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return brightness;
}

static const struct backlight_ops xiaomi_m16t_0d_0b_bl_ops = {
	.update_status = xiaomi_m16t_0d_0b_bl_update_status,
	.get_brightness = xiaomi_m16t_0d_0b_bl_get_brightness,
};

static struct backlight_device *
xiaomi_m16t_0d_0b_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 2048,
		.max_brightness = 4095,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &xiaomi_m16t_0d_0b_bl_ops, &props);
}

static int xiaomi_m16t_0d_0b_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct xiaomi_m16t_0d_0b *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct xiaomi_m16t_0d_0b, panel,
				   &xiaomi_m16t_0d_0b_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->supplies[0].supply = "vddio";
	ctx->supplies[1].supply = "vci";
	ctx->supplies[2].supply = "vddd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies),
				      ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = xiaomi_m16t_0d_0b_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	/* DSC 1.2, 10 bpc -> 8 bpp, 2 slices/pkt (540x20), matching stock DT.
	 * msm dsi_host populates RC parameters & computed offsets before prepare().
	 */
	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 2;
	ctx->dsc.slice_height = 20;
	ctx->dsc.slice_width = 540;
	WARN_ON(1080 % ctx->dsc.slice_width);
	ctx->dsc.slice_count = 1080 / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 10;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void xiaomi_m16t_0d_0b_remove(struct mipi_dsi_device *dsi)
{
	struct xiaomi_m16t_0d_0b *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id xiaomi_m16t_0d_0b_of_match[] = {
	{ .compatible = "xiaomi,marble-m16t-36-0d-0b" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, xiaomi_m16t_0d_0b_of_match);

static struct mipi_dsi_driver xiaomi_m16t_0d_0b_driver = {
	.probe = xiaomi_m16t_0d_0b_probe,
	.remove = xiaomi_m16t_0d_0b_remove,
	.driver = {
		.name = "panel-xiaomi-m16t-36-0d-0b",
		.of_match_table = xiaomi_m16t_0d_0b_of_match,
	},
};
module_mipi_dsi_driver(xiaomi_m16t_0d_0b_driver);

MODULE_DESCRIPTION("DRM driver for Xiaomi marble M16T 36 0d 0b video-mode DSC DSI panel");
MODULE_LICENSE("GPL");

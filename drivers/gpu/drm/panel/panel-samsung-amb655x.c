// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung AMB655X 6.55" 1080x2400 DSC command mode AMOLED panel (OnePlus 9).
 *
 * Modeled on panel-samsung-amb670yf01.c with init/off sequences, DSC 1.2
 * parameters, backlight limits, and timings extracted from the OnePlus 9
 * (LE2110) vendor device tree (qcom,mdss_dsi_samsung_amb655x_dsc_cmd).
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct amb655x {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
};

static const struct regulator_bulk_data amb655x_supplies[] = {
	{ .supply = "vddio" },	/* pm8350c_l12 1.8V */
	{ .supply = "vdd" },	/* pm8350c_l13 3.0V */
	{ .supply = "avdd" },	/* display_panel_avdd 5.5V */
};

static inline struct amb655x *to_amb655x(struct drm_panel *panel)
{
	return container_of(panel, struct amb655x, panel);
}

static void amb655x_reset(struct amb655x *ctx)
{
	/* vendor qcom,mdss-dsi-reset-sequence: high 10ms, low 1ms, high 10ms */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static void amb655x_send_pps(struct amb655x *ctx,
			     struct mipi_dsi_multi_context *dsi_ctx)
{
	u8 buf[1 + sizeof(struct drm_dsc_picture_parameter_set)];

	buf[0] = 0x9e;
	drm_dsc_pps_payload_pack((struct drm_dsc_picture_parameter_set *)&buf[1],
				 &ctx->dsc);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, buf, sizeof(buf));
}

static int amb655x_on(struct amb655x *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	amb655x_send_pps(ctx, &dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 11000, 12000);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd5, 0x24, 0x9e, 0x9e, 0x00, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd1, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd6, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x83, 0x00, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x00, 0x00, 0x09, 0x5f);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd5, 0x8d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd5, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0xa6, 0x75, 0xa3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe9, 0x11, 0x75, 0xa6, 0x75,
				     0xa3, 0x4b, 0x17, 0xac, 0x4b, 0x17, 0xac,
				     0x00, 0x19, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_msleep(&dsi_ctx, 61);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x4c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	return dsi_ctx.accum_err;
}

static int amb655x_enable(struct drm_panel *panel)
{
	struct amb655x *ctx = to_amb655x(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int amb655x_disable(struct drm_panel *panel)
{
	struct amb655x *ctx = to_amb655x(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 21);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 101);

	return dsi_ctx.accum_err;
}

static int amb655x_prepare(struct drm_panel *panel)
{
	struct amb655x *ctx = to_amb655x(panel);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(amb655x_supplies), ctx->supplies);
	if (ret < 0)
		return ret;

	amb655x_reset(ctx);

	ret = amb655x_on(ctx);
	if (ret < 0) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(amb655x_supplies), ctx->supplies);
		return ret;
	}

	return 0;
}

static int amb655x_unprepare(struct drm_panel *panel)
{
	struct amb655x *ctx = to_amb655x(panel);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(amb655x_supplies), ctx->supplies);

	return 0;
}

/*
 * msm derives the DSI bit clock from the mode clock as
 * (hdisplay / 3 + porches) * vtotal * refresh * 6 per lane for 8 bpc / 8 bpp
 * 4-lane DSC. Widen hfp for 120 Hz to match the panel clock of
 * 1102 Mbps/lane (qcom,mdss-dsi-panel-clockrate).
 */
#define AMB655X_MODE(hfp, vfp, hz) {					\
	.clock = (1080 + (hfp) + 24 + 24) *				\
		 (2400 + (vfp) + 4 + 8) * (hz) / 1000,			\
	.hdisplay = 1080,						\
	.hsync_start = 1080 + (hfp),					\
	.hsync_end = 1080 + (hfp) + 24,					\
	.htotal = 1080 + (hfp) + 24 + 24,				\
	.vdisplay = 2400,						\
	.vsync_start = 2400 + (vfp),					\
	.vsync_end = 2400 + (vfp) + 4,					\
	.vtotal = 2400 + (vfp) + 4 + 8,					\
	.width_mm = 70,							\
	.height_mm = 151,						\
	.type = DRM_MODE_TYPE_DRIVER,					\
}

static const struct drm_display_mode amb655x_modes[] = {
	AMB655X_MODE(226,    4, 120),
};

static int amb655x_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	int i;

	for (i = 0; i < ARRAY_SIZE(amb655x_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &amb655x_modes[i]);
		if (!mode)
			return i;

		drm_mode_set_name(mode);
		if (i == 0)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = amb655x_modes[0].width_mm;
	connector->display_info.height_mm = amb655x_modes[0].height_mm;

	return i;
}

static const struct drm_panel_funcs amb655x_panel_funcs = {
	.prepare = amb655x_prepare,
	.unprepare = amb655x_unprepare,
	.enable = amb655x_enable,
	.disable = amb655x_disable,
	.get_modes = amb655x_get_modes,
};

static int amb655x_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return ret < 0 ? ret : 0;
}

static const struct backlight_ops amb655x_bl_ops = {
	.update_status = amb655x_bl_update_status,
};

static struct backlight_device *amb655x_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 360,	/* vendor qcom,mdss-brightness-default-level */
		.max_brightness = 2047,	/* vendor qcom,mdss-brightness-normal-max-level */
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &amb655x_bl_ops, &props);
}

static int amb655x_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct amb655x *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct amb655x, panel,
				   &amb655x_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(amb655x_supplies),
					    amb655x_supplies, &ctx->supplies);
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
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* vendor qcom,mdss-dsi-lp11-init */
	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = amb655x_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 2;
	ctx->dsc.slice_height = 30;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void amb655x_remove(struct mipi_dsi_device *dsi)
{
	struct amb655x *ctx = mipi_dsi_get_drvdata(dsi);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id amb655x_of_match[] = {
	{ .compatible = "samsung,amb655x" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, amb655x_of_match);

static struct mipi_dsi_driver amb655x_driver = {
	.probe = amb655x_probe,
	.remove = amb655x_remove,
	.driver = {
		.name = "panel-samsung-amb655x",
		.of_match_table = amb655x_of_match,
	},
};
module_mipi_dsi_driver(amb655x_driver);

MODULE_AUTHOR("op9-port");
MODULE_DESCRIPTION("DRM driver for Samsung AMB655X DSC cmd mode panel (OnePlus 9)");
MODULE_LICENSE("GPL");

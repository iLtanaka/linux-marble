// SPDX-License-Identifier: GPL-2.0-only
/*
 * Visionox VTDR6110C 6.43" 1080x2400 AMOLED video mode DSI panel, as used
 * in the Motorola Moto G42 (hawao). Init sequence, timings and power
 * sequencing from the stock "mdss_dsi_vtdr6110c_ft3519_643_visionox_video"
 * panel node and Motorola's dsi_panel.c.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

#define VTDR6110_MAX_BRIGHTNESS	0x7ff
#define VTDR6110_DEF_BRIGHTNESS	0x3ff
/*
 * How long the 5 V boost stays off before the panel is powered again. With
 * less, the analog rails the bootloader left up have not discharged and the
 * panel ignores exit_sleep (power mode 0x0c: display on, sleep-out and
 * booster off) until it is power cycled.
 */
#define VTDR6110_OFF_MS		100

struct visionox_vtdr6110 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *vddio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *enable_gpio;	/* 5 V boost for the panel's analog rails */
	ktime_t off_since;		/* when the boost was last switched off */
};

static inline struct visionox_vtdr6110 *to_vtdr6110(struct drm_panel *panel)
{
	return container_of(panel, struct visionox_vtdr6110, panel);
}

/* Stock qcom,mdss-dsi-reset-sequence: low 3 ms, high 5 ms, twice */
static void vtdr6110_reset(struct visionox_vtdr6110 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
}

static int vtdr6110_on(struct visionox_vtdr6110 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcf, 0x0d, 0x87, 0x0b, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0, 0x84, 0x15, 0x50, 0x14, 0x14,
				     0x00, 0x29, 0x2c, 0x14, 0x19, 0x32, 0x00,
				     0x2c, 0x14, 0x19, 0x32, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xea, 0x30, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x10, 0x21);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc7, 0x8f, 0x54, 0xa5, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbe, 0x22, 0x11, 0x22, 0x22, 0x11,
				     0x11, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x84);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x00);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 1000, 2000);

	return dsi_ctx.accum_err;
}

static void vtdr6110_off(struct visionox_vtdr6110 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfe, 0x00);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 35);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
}

static void vtdr6110_power_off(struct visionox_vtdr6110 *ctx)
{
	/* Stock power-off order (qcom,disp_pre_reset): reset, boost, vddio */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(ctx->enable_gpio, 0);
	ctx->off_since = ktime_get();
	regulator_disable(ctx->vddio);
}

static int vtdr6110_power_on(struct visionox_vtdr6110 *ctx)
{
	s64 off_ms = ktime_ms_delta(ktime_get(), ctx->off_since);
	int ret;

	if (off_ms < VTDR6110_OFF_MS)
		msleep(VTDR6110_OFF_MS - off_ms);

	ret = regulator_enable(ctx->vddio);
	if (ret)
		return ret;
	/* qcom,supply-post-on-sleep */
	msleep(20);

	gpiod_set_value_cansleep(ctx->enable_gpio, 1);
	vtdr6110_reset(ctx);
	/* qcom,reset-avdd-time-interval */
	fsleep(15000);

	ret = vtdr6110_on(ctx);
	if (ret) {
		vtdr6110_power_off(ctx);
		return ret;
	}

	return 0;
}

static int vtdr6110_prepare(struct drm_panel *panel)
{
	struct visionox_vtdr6110 *ctx = to_vtdr6110(panel);
	int ret, tries = 3;
	u8 mode;

	do {
		ret = vtdr6110_power_on(ctx);
		if (ret) {
			dev_err(&ctx->dsi->dev, "failed to initialize panel: %d\n", ret);
			return ret;
		}

		/*
		 * A panel still ignoring exit_sleep (power mode 0x0c) after the
		 * boost's full off time is power cycled once more.
		 */
		ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
		if (ret || (mode & MIPI_DSI_DCS_POWER_MODE_SLEEP))
			return 0;

		dev_warn(&ctx->dsi->dev,
			 "panel stayed in sleep (power mode 0x%02x), power cycling\n",
			 mode);
		vtdr6110_power_off(ctx);
	} while (--tries);

	return vtdr6110_power_on(ctx);
}

static int vtdr6110_unprepare(struct drm_panel *panel)
{
	struct visionox_vtdr6110 *ctx = to_vtdr6110(panel);

	vtdr6110_off(ctx);
	vtdr6110_power_off(ctx);

	return 0;
}

/* 1080x2400@60, porches from the stock timing@0 node */
static const struct drm_display_mode vtdr6110_mode = {
	.clock = (1080 + 40 + 4 + 40) * (2400 + 16 + 2 + 14) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 40,
	.hsync_end = 1080 + 40 + 4,
	.htotal = 1080 + 40 + 4 + 40,
	.vdisplay = 2400,
	.vsync_start = 2400 + 16,
	.vsync_end = 2400 + 16 + 2,
	.vtotal = 2400 + 16 + 2 + 14,
	.width_mm = 67,
	.height_mm = 149,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int vtdr6110_get_modes(struct drm_panel *panel,
			      struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &vtdr6110_mode);
}

static const struct drm_panel_funcs vtdr6110_panel_funcs = {
	.prepare = vtdr6110_prepare,
	.unprepare = vtdr6110_unprepare,
	.get_modes = vtdr6110_get_modes,
};

static int vtdr6110_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);

	return mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
}

static const struct backlight_ops vtdr6110_bl_ops = {
	.update_status = vtdr6110_bl_update_status,
};

static struct backlight_device *vtdr6110_create_backlight(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = VTDR6110_DEF_BRIGHTNESS,
		.max_brightness = VTDR6110_MAX_BRIGHTNESS,
	};

	return devm_backlight_device_register(&dsi->dev, dev_name(&dsi->dev),
					      &dsi->dev, dsi, &vtdr6110_bl_ops,
					      &props);
}

static int vtdr6110_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct visionox_vtdr6110 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct visionox_vtdr6110, panel,
				   &vtdr6110_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio), "failed to get vddio\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");

	/* This switches off the boost the bootloader may have left on. */
	ctx->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enable_gpio),
				     "failed to get enable gpio\n");
	ctx->off_since = ktime_get();

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* non_burst_sync_event, EoT appended, clock lane not forced to HS */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = vtdr6110_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void vtdr6110_remove(struct mipi_dsi_device *dsi)
{
	struct visionox_vtdr6110 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id vtdr6110_of_match[] = {
	{ .compatible = "visionox,vtdr6110" },
	{ }
};
MODULE_DEVICE_TABLE(of, vtdr6110_of_match);

static struct mipi_dsi_driver vtdr6110_driver = {
	.probe = vtdr6110_probe,
	.remove = vtdr6110_remove,
	.driver = {
		.name = "panel-visionox-vtdr6110",
		.of_match_table = vtdr6110_of_match,
	},
};
module_mipi_dsi_driver(vtdr6110_driver);

MODULE_DESCRIPTION("Visionox VTDR6110C AMOLED DSI panel driver");
MODULE_LICENSE("GPL");

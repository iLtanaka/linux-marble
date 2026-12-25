// SPDX-License-Identifier: GPL-2.0-only
/* Samsung AMS592YP01 command mode OLED panel (ASUS Zenfone 9). */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct ams592yp01 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator *vdd;
	struct regulator *vddio;
	struct regulator *vci;
	struct regulator *avdd;
	struct gpio_desc *reset_gpio;
	/* Serialize backlight updates with power transitions. */
	struct mutex lock;
	bool prepared;
};

static inline struct ams592yp01 *to_ams592yp01(struct drm_panel *panel)
{
	return container_of(panel, struct ams592yp01, panel);
}

static void ams592yp01_reset(struct ams592yp01 *ctx)
{
	/* Stock physical levels: low 1 ms, low 1 ms, high 10 ms. */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 10100);
}

/* payload bytes per PPS chunk: 4 header + 1 reg + 59 = 64-byte FIFO */
#define AMS592YP01_PPS_CHUNK 59

static int ams592yp01_on(struct ams592yp01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* Stock sends the on-commands in HS; the panel answers HS reads. */
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/*
	 * Stock PPS for register 0x9e. The 6G v2.2.1+ command path uses the
	 * TPG DMA FIFO, which holds 64 bytes (header included), so the
	 * 128-byte PPS is written in chunks using the Samsung B0h
	 * parameter offset (B0 <offset> <reg>), as the panel's other offset
	 * register writes in this sequence do. It is loaded before sleep out so
	 * the first frames after display on are decoded with it.
	 */
	{
		static const u8 pps[128] = {
		0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60,
		0x04, 0x38, 0x00, 0x28, 0x02, 0x1c, 0x02, 0x1c,
		0x02, 0x00, 0x02, 0x0e, 0x00, 0x20, 0x03, 0xdd,
		0x00, 0x07, 0x00, 0x0c, 0x02, 0x77, 0x02, 0x8b,
		0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
		0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
		0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
		0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
		0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
		0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
		0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		};
		u8 buf[1 + AMS592YP01_PPS_CHUNK];
		unsigned int off, n;

		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		for (off = 0; off < sizeof(pps); off += n) {
			n = min_t(unsigned int, AMS592YP01_PPS_CHUNK, sizeof(pps) - off);
			if (off) {
				u8 b0[] = { 0xb0, off, 0x9e };

				mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, b0, sizeof(b0));
			}
			buf[0] = 0x9e;
			memcpy(buf + 1, pps + off, n);
			mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, buf, n + 1);
		}
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	}

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc2, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 10);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x00, 0x00, 0x09, 0x5f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x09, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x26, 0xf8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x2e, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x91, 0x63);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x00);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	/*
	 * Stock 120 Hz timing: end in the 0x60 0x08 (HS) mode. In the 60 Hz
	 * mode (0x60 0x00) the panel only emits TE at ~30 Hz, on stock too.
	 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	return dsi_ctx.accum_err;
}

static int ams592yp01_off(struct ams592yp01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int ams592yp01_power_on(struct ams592yp01 *ctx)
{
	int ret;

	if (ctx->vdd) {
		ret = regulator_enable(ctx->vdd);
		if (ret)
			return ret;
	}

	ret = regulator_enable(ctx->vddio);
	if (ret)
		goto disable_vdd;
	msleep(20);

	ret = regulator_enable(ctx->vci);
	if (ret)
		goto disable_vddio;
	usleep_range(10000, 11000);

	if (ctx->avdd) {
		ret = regulator_enable(ctx->avdd);
		if (ret)
			goto disable_vci;
	}

	return 0;

disable_vci:
	regulator_disable(ctx->vci);
disable_vddio:
	regulator_disable(ctx->vddio);
disable_vdd:
	if (ctx->vdd)
		regulator_disable(ctx->vdd);
	return ret;
}

static int ams592yp01_power_off(struct ams592yp01 *ctx)
{
	int ret = 0, err;

	if (ctx->avdd)
		ret = regulator_disable(ctx->avdd);
	err = regulator_disable(ctx->vci);
	ret = ret ?: err;
	err = regulator_disable(ctx->vddio);
	ret = ret ?: err;
	if (ctx->vdd) {
		err = regulator_disable(ctx->vdd);
		ret = ret ?: err;
	}

	return ret;
}

static int ams592yp01_prepare(struct drm_panel *panel)
{
	struct ams592yp01 *ctx = to_ams592yp01(panel);
	int ret;

	guard(mutex)(&ctx->lock);

	/*
	 * Stock order: the panel has no qcom,mdss-dsi-lp11-init, so it is
	 * powered and reset before the DSI link comes up; the on-commands
	 * follow in enable, once the link is running.
	 */
	ret = ams592yp01_power_on(ctx);
	if (ret)
		return ret;

	ams592yp01_reset(ctx);
	return 0;
}

static int ams592yp01_enable(struct drm_panel *panel)
{
	struct ams592yp01 *ctx = to_ams592yp01(panel);
	int ret;

	guard(mutex)(&ctx->lock);

	ret = ams592yp01_on(ctx);
	if (ret) {
		dev_err(panel->dev, "Failed to send on commands: %d\n", ret);
		return ret;
	}

	ctx->prepared = true;

	return 0;
}

static int ams592yp01_disable(struct drm_panel *panel)
{
	struct ams592yp01 *ctx = to_ams592yp01(panel);
	int ret;

	guard(mutex)(&ctx->lock);

	/* The link is still up here; unprepare runs after the host is off. */
	ctx->prepared = false;
	ret = ams592yp01_off(ctx);
	if (ret)
		dev_err(panel->dev, "Failed to send off commands: %d\n", ret);

	return 0;
}

static int ams592yp01_unprepare(struct drm_panel *panel)
{
	struct ams592yp01 *ctx = to_ams592yp01(panel);
	int ret;

	guard(mutex)(&ctx->lock);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	ret = ams592yp01_power_off(ctx);
	if (ret)
		dev_err(panel->dev, "Failed to disable supplies: %d\n", ret);

	/* The panel is held in reset even if a shutdown command failed. */
	return 0;
}

static const struct drm_display_mode ams592yp01_mode = {
	.clock = (1080 + 30 + 4 + 14) * (2400 + 2 + 1 + 12) * 120 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 30,
	.hsync_end = 1080 + 30 + 4,
	.htotal = 1080 + 30 + 4 + 14,
	.vdisplay = 2400,
	.vsync_start = 2400 + 2,
	.vsync_end = 2400 + 2 + 1,
	.vtotal = 2400 + 2 + 1 + 12,
	.width_mm = 62,
	.height_mm = 137,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int ams592yp01_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &ams592yp01_mode);
}

static const struct drm_panel_funcs ams592yp01_panel_funcs = {
	.prepare = ams592yp01_prepare,
	.enable = ams592yp01_enable,
	.disable = ams592yp01_disable,
	.unprepare = ams592yp01_unprepare,
	.get_modes = ams592yp01_get_modes,
};

static int ams592yp01_bl_update_status(struct backlight_device *bl)
{
	struct ams592yp01 *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u16 brightness = backlight_get_brightness(bl);
	unsigned long mode_flags;
	int ret;

	guard(mutex)(&ctx->lock);

	if (!ctx->prepared)
		return 0;

	mode_flags = dsi->mode_flags;
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	/* Downstream bl-inverted-dbv sends the most significant byte first. */
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	dsi->mode_flags = mode_flags;
	dev_dbg(&dsi->dev, "brightness %u -> %d\n", brightness, ret);

	return ret;
}

static const struct backlight_ops ams592yp01_bl_ops = {
	.update_status = ams592yp01_bl_update_status,
};

static int ams592yp01_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 1023,
		.max_brightness = 1023,
	};
	struct ams592yp01 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ams592yp01, panel,
				   &ams592yp01_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mutex_init(&ctx->lock);
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(ctx->vdd)) {
		ret = PTR_ERR(ctx->vdd);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "Failed to get vdd supply\n");
		ctx->vdd = NULL;
	}

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio),
				     "Failed to get vddio supply\n");

	ctx->vci = devm_regulator_get(dev, "vci");
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci),
				     "Failed to get vci supply\n");

	ctx->avdd = devm_regulator_get_optional(dev, "avdd");
	if (IS_ERR(ctx->avdd)) {
		ret = PTR_ERR(ctx->avdd);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "Failed to get avdd supply\n");
		ctx->avdd = NULL;
	}

	/* Keep the bootloader panel state until prepare resets the panel. */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset GPIO\n");

	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev),
							      dev, ctx,
							      &ams592yp01_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register backlight\n");

	dsi->lanes = 4;
	/* Stock qcom,mdss-dsi-panel-clockrate: 1.12 Gbps per lane */
	dsi->hs_rate = 1120000000;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_NO_EOT_PACKET;

	/* Command mode; the host defaults to one DSC slice per packet. */
	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_height = 40;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;

	/* Power and reset the panel before the DSI link, as stock does. */
	ctx->panel.prepare_prev_first = false;
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void ams592yp01_remove(struct mipi_dsi_device *dsi)
{
	struct ams592yp01 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ams592yp01_of_match[] = {
	{ .compatible = "samsung,ams592yp01" },
	{ }
};
MODULE_DEVICE_TABLE(of, ams592yp01_of_match);

static struct mipi_dsi_driver ams592yp01_driver = {
	.probe = ams592yp01_probe,
	.remove = ams592yp01_remove,
	.driver = {
		.name = "panel-samsung-ams592yp01",
		.of_match_table = ams592yp01_of_match,
	},
};
module_mipi_dsi_driver(ams592yp01_driver);

MODULE_DESCRIPTION("Samsung AMS592YP01 command mode OLED panel driver");
MODULE_LICENSE("GPL");

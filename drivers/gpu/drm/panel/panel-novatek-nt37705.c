// SPDX-License-Identifier: GPL-2.0-only
/*
 * Generated with linux-mdss-dsi-panel-driver-generator from vendor device tree.
 * Copyright (c) 2026 Luca Weiss <luca.weiss@fairphone.com>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/device-id/of.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct nt37705_panel;

struct nt37705_mode {
	struct drm_display_mode mode;
	/* CSOT: the frame rate command (0x2f) and page 8's 0xe0 */
	u8 frame_rate;
	u8 e0;
};

/* What differs between the panels on an NT37705. */
struct nt37705_desc {
	/* The first mode is the preferred one. */
	const struct nt37705_mode *modes;
	unsigned int num_modes;

	void (*reset)(struct nt37705_panel *ctx);
	int (*on)(struct nt37705_panel *ctx, const struct nt37705_mode *mode);
	int (*off)(struct nt37705_panel *ctx);
	int (*set_brightness)(struct mipi_dsi_device *dsi, u16 brightness);

	unsigned long mode_flags;
	/* Delay after DSC is turned on, in ms. */
	unsigned int dsc_delay_ms;
	/*
	 * How long the probe's reset holds a panel the bootloader left on
	 * before it starts again. Cut short, it takes commands but does not
	 * leave sleep, and stays dark until the next power cycle.
	 */
	unsigned int boot_reset_ms;
	u8 dsc_version_minor;
	unsigned int bits_per_component;
	unsigned int slice_width;

	u16 brightness;
	u16 max_brightness;
	enum backlight_scale brightness_scale;
};

struct nt37705_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct nt37705_desc *desc;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	/* When the probe asserted the reset; 0 after the first prepare. */
	ktime_t boot_reset;
	struct drm_connector *connector;
};

static const struct regulator_bulk_data nt37705_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "dvdd" },
	{ .supply = "vci" },
};

static inline struct nt37705_panel *to_nt37705_panel(struct drm_panel *panel)
{
	return container_of_const(panel, struct nt37705_panel, panel);
}

static void nt37705_boe_reset(struct nt37705_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static int nt37705_boe_on(struct nt37705_panel *ctx,
			  const struct nt37705_mode *mode)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x1b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x00, 0x01, 0x01, 0x01, 0x00, 0x05, 0x05,
				     0x05, 0x00, 0x05, 0x05, 0x05, 0x00, 0x00,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x3c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x0b,
				     0x0b, 0x00, 0x00, 0x0b, 0x0b, 0x00, 0x00,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x4c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
				     0x1d, 0x00, 0x00, 0x00, 0x1d, 0x00, 0x00,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x5c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
				     0x01, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x6c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x0b,
				     0x77, 0x77, 0x00, 0x00, 0x0b, 0x00, 0x1d,
				     0x00, 0x1d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x7c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x0b,
				     0x77, 0x77, 0x00, 0x00, 0x0b, 0x00, 0x1d,
				     0x00, 0x1d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x8c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x9c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x11, 0x11, 0x20, 0x02, 0x00, 0x03, 0x00,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0xa4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x00, 0xc0, 0x40, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0xa8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22,
				     0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0xb0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba,
				     0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22,
				     0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5, 0x15, 0x15, 0x15, 0xdd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x32);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0x01, 0x7f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0x01, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfe, 0x3c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf9, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x83);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfe, 0x41);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfd, 0x21);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_TEAR_ON);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x20);
	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0x0000, 0x045b);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0x0000, 0x09b3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_GAMMA_CURVE, 0x00);
	mipi_dsi_dcs_set_display_brightness_multi(&dsi_ctx, 0xbb0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x04);
	mipi_dsi_dcs_set_display_brightness_multi(&dsi_ctx, 0xfe0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x01, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x03, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91,
				     0x89, 0x28, 0x00, 0x0c, 0xd2, 0x00, 0x02,
				     0x2f, 0x01, 0x18, 0x00, 0x07, 0x09, 0x75,
				     0x08, 0x34, 0x10, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2f, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2f, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_EXIT_SLEEP_MODE, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_ON, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 22);

	return dsi_ctx.accum_err;
}

static int nt37705_boe_off(struct nt37705_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_OFF, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_ENTER_SLEEP_MODE, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

/* qcom,mdss-dsi-reset-sequence = <0 12 1 1 0 1 1 13> (level, ms) */
static void nt37705_csot_reset(struct nt37705_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(12000, 13000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(13000, 14000);
}

/*
 * The vendor's on-command of
 * qcom,mdss_dsi_mot_csot_nt37705_667_curve_1080x2400_dsc_cmd_v1. Its five
 * timings share the porches and the link rate and differ only in the frame
 * rate command and page 8's 0xe0.
 */
static int nt37705_csot_on(struct nt37705_panel *ctx,
			   const struct nt37705_mode *mode)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x00, 0x6a, 0x00, 0x10,
				     0x09, 0xb0, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x00, 0x6a, 0x00, 0x10,
				     0x00, 0x20, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x00, 0x4c, 0x00, 0x10,
				     0x00, 0x2c, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x00, 0x6a, 0x00, 0x10,
				     0x00, 0x20, 0x70);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc1, 0x00, 0x6a, 0x00, 0x6a,
				     0x00, 0x4c, 0x00, 0x6a, 0x00, 0x6a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x41, 0x73, 0x73, 0x73,
				     0x83);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe1, 0x00, 0x5c, 0xc4, 0xe8,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0xe8, 0x10, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe2, 0x41, 0x8d, 0x73, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x7c, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe3, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe5, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x08, 0x08, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc0, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xea, 0x22, 0x00, 0x00, 0x02,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x21);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xea, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x83);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfe, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x08);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, (u8[]){ 0xe0, mode->e0 }, 2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5, 0x15, 0x15, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x44);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x83);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfe, 0x41);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x31);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0x01, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0x01, 0x5e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x17, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x00, 0x00, 0x09, 0x5f);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, (u8[]){ 0x2f, mode->frame_rate }, 2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5f, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x03, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0xab, 0x28, 0x00, 0x0c,
				     0xd2, 0x00, 0x02, 0x25, 0x01, 0x14, 0x00, 0x07, 0x09, 0x75,
				     0x08, 0x7a, 0x10, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc7, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1f, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x01, 0x60);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int nt37705_csot_off(struct nt37705_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

/* qcom,mdss-dsi-reset-sequence = <0 10 1 10 0 1 1 10> (level, ms) */
static void nt37705_vili_reset(struct nt37705_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

/*
 * Vendor on-command of qcom,mdss_dsi_k3s_42_02_0a_dsc_cmd (Xiaomi 11T Pro).
 * 60 Hz and 120 Hz differ only in the 0x2f frame rate command.
 */
static int nt37705_vili_on(struct nt37705_panel *ctx,
			   const struct nt37705_mode *mode)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbe, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0xab, 0xa8, 0x00, 0x0c,
				     0xc2, 0x00, 0x03, 0x1c, 0x01, 0x7e, 0x00,
				     0x0f, 0x08, 0xbb, 0x04, 0x3d, 0x10, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2c, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc0, 0x01, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_TEAR_ON, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_COLUMN_ADDRESS,
				     0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_PAGE_ADDRESS,
				     0x00, 0x00, 0x09, 0x5f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x08, 0x08);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, (u8[]){ 0x2f, mode->frame_rate }, 2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3, 0x9b, 0x01, 0x94, 0xd0,
				     0x22, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x2b, 0x0c, 0x32);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_EXIT_SLEEP_MODE, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_ON, 0x00);

	return dsi_ctx.accum_err;
}

static int nt37705_vili_off(struct nt37705_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_OFF, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_ENTER_SLEEP_MODE, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 100);

	return dsi_ctx.accum_err;
}

/* The mode being set, found as panel-novatek-nt37706 does. */
static const struct nt37705_mode *nt37705_mode(struct nt37705_panel *ctx)
{
	const struct nt37705_desc *desc = ctx->desc;
	struct drm_connector *connector = ctx->connector;
	struct drm_crtc_state *crtc_state;
	unsigned int i;

	if (!connector || !connector->state || !connector->state->crtc)
		return &desc->modes[0];

	crtc_state = connector->state->crtc->state;
	for (i = 0; i < desc->num_modes; i++)
		if (drm_mode_match(&crtc_state->mode, &desc->modes[i].mode,
				   DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK))
			return &desc->modes[i];

	return &desc->modes[0];
}

static int nt37705_prepare(struct drm_panel *panel)
{
	struct nt37705_panel *ctx = to_nt37705_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(nt37705_supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}

	if (ctx->boot_reset) {
		s64 held = ktime_ms_delta(ktime_get(), ctx->boot_reset);

		if (held < ctx->desc->boot_reset_ms)
			msleep(ctx->desc->boot_reset_ms - held);
		ctx->boot_reset = 0;
	}
	ctx->desc->reset(ctx);

	ret = ctx->desc->on(ctx, nt37705_mode(ctx));
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(nt37705_supplies), ctx->supplies);
		return ret;
	}

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);

	ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
	if (ret < 0) {
		dev_err(panel->dev, "failed to transmit PPS: %d\n", ret);
		return ret;
	}

	ret = mipi_dsi_compression_mode(ctx->dsi, true);
	if (ret < 0) {
		dev_err(dev, "failed to enable compression mode: %d\n", ret);
		return ret;
	}

	if (ctx->desc->dsc_delay_ms)
		msleep(ctx->desc->dsc_delay_ms);

	return 0;
}

static int nt37705_unprepare(struct drm_panel *panel)
{
	struct nt37705_panel *ctx = to_nt37705_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = ctx->desc->off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(nt37705_supplies), ctx->supplies);

	return 0;
}

static const struct nt37705_mode nt37705_boe_modes[] = {
	{
		.mode = {
			.clock = (1116 + 100 + 30 + 100) * (2484 + 70 + 48 + 70) * 120 / 1000,
			.hdisplay = 1116,
			.hsync_start = 1116 + 100,
			.hsync_end = 1116 + 100 + 30,
			.htotal = 1116 + 100 + 30 + 100,
			.vdisplay = 2484,
			.vsync_start = 2484 + 70,
			.vsync_end = 2484 + 70 + 48,
			.vtotal = 2484 + 70 + 48 + 70,
			.width_mm = 66,
			.height_mm = 146,
			.type = DRM_MODE_TYPE_DRIVER,
		},
	},
};

/* timing@0..4: hfp 32, hpw 16, hbp 32; vfp 12, vpw 4, vbp 4 */
#define NT37705_CSOT_MODE(hz)							\
	.clock = (1080 + 32 + 16 + 32) * (2400 + 12 + 4 + 4) * (hz) / 1000,	\
	.hdisplay = 1080,							\
	.hsync_start = 1080 + 32,						\
	.hsync_end = 1080 + 32 + 16,						\
	.htotal = 1080 + 32 + 16 + 32,						\
	.vdisplay = 2400,							\
	.vsync_start = 2400 + 12,						\
	.vsync_end = 2400 + 12 + 4,						\
	.vtotal = 2400 + 12 + 4 + 4,						\
	.width_mm = 69,								\
	.height_mm = 154,							\
	.type = DRM_MODE_TYPE_DRIVER

static const struct nt37705_mode nt37705_csot_modes[] = {
	{ .mode = { NT37705_CSOT_MODE(120) }, .frame_rate = 0x02, .e0 = 0x41 },
	{ .mode = { NT37705_CSOT_MODE(165) }, .frame_rate = 0x03, .e0 = 0x41 },
	{ .mode = { NT37705_CSOT_MODE(90) }, .frame_rate = 0x04, .e0 = 0x00 },
	{ .mode = { NT37705_CSOT_MODE(60) }, .frame_rate = 0x01, .e0 = 0x00 },
	{ .mode = { NT37705_CSOT_MODE(48) }, .frame_rate = 0x05, .e0 = 0x00 },
};

static const struct nt37705_mode nt37705_vili_modes[] = {
	{
		.mode = {
			.clock = (1080 + 133 + 2 + 130) * (2400 + 28 + 4 + 20) * 120 / 1000,
			.hdisplay = 1080,
			.hsync_start = 1080 + 133,
			.hsync_end = 1080 + 133 + 2,
			.htotal = 1080 + 133 + 2 + 130,
			.vdisplay = 2400,
			.vsync_start = 2400 + 28,
			.vsync_end = 2400 + 28 + 4,
			.vtotal = 2400 + 28 + 4 + 20,
			.width_mm = 69,
			.height_mm = 154,
			.type = DRM_MODE_TYPE_DRIVER,
		},
		.frame_rate = 0x02,
	},
	{
		.mode = {
			.clock = (1080 + 448 + 2 + 440) * (2400 + 28 + 4 + 20) * 60 / 1000,
			.hdisplay = 1080,
			.hsync_start = 1080 + 448,
			.hsync_end = 1080 + 448 + 2,
			.htotal = 1080 + 448 + 2 + 440,
			.vdisplay = 2400,
			.vsync_start = 2400 + 28,
			.vsync_end = 2400 + 28 + 4,
			.vtotal = 2400 + 28 + 4 + 20,
			.width_mm = 69,
			.height_mm = 154,
			.type = DRM_MODE_TYPE_DRIVER,
		},
		.frame_rate = 0x01,
	},
};

static int nt37705_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct nt37705_panel *ctx = to_nt37705_panel(panel);
	const struct nt37705_desc *desc = ctx->desc;
	unsigned int i;

	for (i = 0; i < desc->num_modes; i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &desc->modes[i].mode);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = desc->modes[0].mode.width_mm;
	connector->display_info.height_mm = desc->modes[0].mode.height_mm;
	ctx->connector = connector;

	return desc->num_modes;
}

static const struct drm_panel_funcs nt37705_panel_funcs = {
	.prepare = nt37705_prepare,
	.unprepare = nt37705_unprepare,
	.get_modes = nt37705_get_modes,
};

static int nt37705_boe_set_brightness(struct mipi_dsi_device *dsi, u16 brightness)
{
	return mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
}

/*
 * Big-endian DBV (qcom,mdss-dsi-bl-inverted-dbv), written to both 0x51
 * registers as the init sequence does (qcom,mdss-dsi-bl-double-write).
 */
static int nt37705_csot_set_brightness(struct mipi_dsi_device *dsi, u16 brightness)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	u8 hi = brightness >> 8, lo = brightness & 0xff;

	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, hi, lo);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x04);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, hi, lo);

	return dsi_ctx.accum_err;
}

/*
 * Big-endian 12-bit DBV (qcom,mdss-dsi-bl-inverted-dbv).
 */
static int nt37705_vili_set_brightness(struct mipi_dsi_device *dsi, u16 brightness)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	u8 hi = brightness >> 8, lo = brightness & 0xff;

	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, hi, lo);

	return dsi_ctx.accum_err;
}

static int nt37705_bl_update_status(struct backlight_device *bl)
{
	struct nt37705_panel *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = ctx->desc->set_brightness(dsi, brightness);
	if (ret < 0)
		return ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return 0;
}

static const struct backlight_ops nt37705_bl_ops = {
	.update_status = nt37705_bl_update_status,
};

static struct backlight_device *
nt37705_create_backlight(struct nt37705_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = ctx->desc->brightness_scale,
		.brightness = ctx->desc->brightness,
		.max_brightness = ctx->desc->max_brightness,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					      &nt37705_bl_ops, &props);
}

static int nt37705_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt37705_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct nt37705_panel, panel,
				   &nt37705_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->desc = device_get_match_data(dev);

	ret = devm_regulator_bulk_get_const(dev,
					    ARRAY_SIZE(nt37705_supplies),
					    nt37705_supplies,
					    &ctx->supplies);
	if (ret < 0)
		return ret;

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");
	ctx->boot_reset = ktime_get();

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = ctx->desc->mode_flags;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = nt37705_create_backlight(ctx);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	/* This panel only supports DSC; unconditionally enable it */
	dsi->dsc = &ctx->dsc;

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = ctx->desc->dsc_version_minor ?: 1;

	/* TODO: Pass slice_per_pkt = 2 */
	ctx->dsc.slice_height = 12;
	ctx->dsc.slice_width = ctx->desc->slice_width;
	/* All modes of a panel have the same width. */
	WARN_ON(ctx->desc->modes[0].mode.hdisplay % ctx->dsc.slice_width);
	ctx->dsc.slice_count = ctx->desc->modes[0].mode.hdisplay / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = ctx->desc->bits_per_component;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;

	return devm_mipi_dsi_attach(dev, dsi);
}

static const struct nt37705_desc nt37705_boe_desc = {
	.modes = nt37705_boe_modes,
	.num_modes = ARRAY_SIZE(nt37705_boe_modes),
	.reset = nt37705_boe_reset,
	.on = nt37705_boe_on,
	.off = nt37705_boe_off,
	.set_brightness = nt37705_boe_set_brightness,
	.mode_flags = MIPI_DSI_MODE_NO_EOT_PACKET | MIPI_DSI_CLOCK_NON_CONTINUOUS,
	.dsc_delay_ms = 28, /* TODO: Is this panel-dependent? */
	.bits_per_component = 8,
	.slice_width = 558,
	.brightness = 4095,
	.max_brightness = 4095,
	.brightness_scale = BACKLIGHT_SCALE_NON_LINEAR,
};

static const struct nt37705_desc nt37705_csot_desc = {
	.modes = nt37705_csot_modes,
	.num_modes = ARRAY_SIZE(nt37705_csot_modes),
	.reset = nt37705_csot_reset,
	.on = nt37705_csot_on,
	.off = nt37705_csot_off,
	.set_brightness = nt37705_csot_set_brightness,
	.mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS,
	.bits_per_component = 10,
	.slice_width = 540,
	.brightness = 0x2ee0,
	/* qcom,mdss-dsi-bl-max-level */
	.max_brightness = 0x3ffc,
};

static const struct nt37705_desc nt37705_vili_desc = {
	.modes = nt37705_vili_modes,
	.num_modes = ARRAY_SIZE(nt37705_vili_modes),
	.reset = nt37705_vili_reset,
	.on = nt37705_vili_on,
	.off = nt37705_vili_off,
	.set_brightness = nt37705_vili_set_brightness,
	.mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS,
	.dsc_version_minor = 2,
	/* 165 ms failed, 200 ms worked. */
	.boot_reset_ms = 250,
	.bits_per_component = 10,
	.slice_width = 1080,
	.brightness = 1024,
	.max_brightness = 4095,
};

static const struct of_device_id nt37705_of_match[] = {
	{ .compatible = "boe,bj631jhm-t71-d900", .data = &nt37705_boe_desc },
	{ .compatible = "csot,nt37705-v1", .data = &nt37705_csot_desc },
	{ .compatible = "csot,nt37705-vili", .data = &nt37705_vili_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nt37705_of_match);

static struct mipi_dsi_driver nt37705_driver = {
	.probe = nt37705_probe,
	.driver = {
		.name = "panel-novatek-nt37705",
		.of_match_table = nt37705_of_match,
	},
};
module_mipi_dsi_driver(nt37705_driver);

MODULE_DESCRIPTION("DRM driver for NT37705-equipped DSI panels");
MODULE_LICENSE("GPL");

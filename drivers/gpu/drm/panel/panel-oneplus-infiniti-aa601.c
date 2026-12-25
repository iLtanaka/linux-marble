// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus AA601 P-7-A0020 AMOLED DSI command mode panel (OnePlus 15)
 *
 * Initialization sequence from the OnePlus 15 vendor device tree
 * (timing@sdc_fhd_60). Sub-pixel rendering is left to the DDIC: the vendor
 * "SPR in AP" commands and the native 4:2:2 PPS are not sent, the panel
 * takes RGB DSC.
 *
 * For an always-on display the compositor sets the ambient attribute while
 * its lock screen shows the always-on picture. A blank then keeps the panel
 * powered and puts it in the vendor's low power always-on mode, which shows
 * the last frame from the panel's memory while the host powers down.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <video/mipi_display.h>

/* Above 3515, the stock normal maximum, is the high brightness range. */
#define AA601_MAX_BRIGHTNESS	4094
#define AA601_DEFAULT_BRIGHTNESS	1638

static const struct regulator_bulk_data oneplus_aa601_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vdd" },
	{ .supply = "vddr" },
	{ .supply = "vci" },
};

enum { VDDIO, VDD, VDDR, VCI };

/*
 * The DDIC paces command mode frames by itself. All refresh rates share one
 * DSI link rate per PHY profile, so the modes differ in vtotal only.
 */
#define AA601_MODE(_fps, _vtotal) {					\
	.clock = (1272 + 26 + 2 + 26) * (_vtotal) * (_fps) / 1000,	\
	.hdisplay = 1272,						\
	.hsync_start = 1272 + 26,					\
	.hsync_end = 1272 + 26 + 2,					\
	.htotal = 1272 + 26 + 2 + 26,					\
	.vdisplay = 2772,						\
	.vsync_start = (_vtotal) - 42 - 2,				\
	.vsync_end = (_vtotal) - 42,					\
	.vtotal = (_vtotal),						\
	.width_mm = 71,							\
	.height_mm = 157,						\
	.type = DRM_MODE_TYPE_DRIVER,					\
}

struct oneplus_aa601_rate {
	struct drm_display_mode mode;
	u8 vpulse;	/* page 00 reg 0x60 */
	u8 hs;		/* page 00 reg 0x7d: high speed scan */
	u8 rate_reg;	/* page 2d */
	u8 rate_arg;
	u8 idle_skip;	/* rate_reg: frames skipped while no new frame comes */
	bool f2;	/* page 2d reg 0xf2 = rate_arg, written at 60/120 Hz only */
};

/*
 * From the timing@sdc_fhd_* nodes of the downstream panel DT. The idle skip
 * count is qcom,mdss-dsi-adfr-min-fps-5-command of the 60, 90 and 120 Hz
 * timings: without new frames the panel refreshes a static picture at 1 Hz,
 * and goes back to the full rate with the next frame. 144 and 165 Hz have
 * no refresh floor.
 */
static const struct oneplus_aa601_rate oneplus_aa601_rates[] = {
	{ AA601_MODE(60, 7844), 0x00, 0x00, 0x83, 0x01, 0x77, true },
	{ AA601_MODE(90, 5229), 0x02, 0x00, 0x85, 0x00, 0x59, false },
	{ AA601_MODE(120, 3922), 0x00, 0x00, 0x83, 0x00, 0x77, true },
	{ AA601_MODE(144, 4005), 0x04, 0x01, 0x87, 0x00, 0x00, false },
	{ AA601_MODE(165, 3495), 0x06, 0x01, 0x89, 0x00, 0x00, false },
};

struct oneplus_aa601 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *enable_gpio;

	/* Protects the always-on state below. */
	struct mutex lock;
	bool ambient;		/* set by the compositor */
	bool lit;		/* between enable and disable */
	bool powered;		/* supplies on */
	bool low_power;		/* in the always-on mode */
	bool retained;		/* kept powered through the last blank */
	bool shutting_down;
	bool dim;		/* the low always-on level */
	bool ulp;		/* the ultra low power always-on mode */
	bool dim_sent, ulp_sent;	/* what the panel has now */
	const struct oneplus_aa601_rate *rate_sent;	/* the rate the panel runs */
};

static inline struct oneplus_aa601 *to_oneplus_aa601(struct drm_panel *panel)
{
	return container_of(panel, struct oneplus_aa601, panel);
}

/*
 * The vendor DT's aod-low-mode-command or aod-high-mode-command, and its
 * ultra-low-power-aod-on-command or -off-command, for what changed since
 * the panel last got them.
 */
static int oneplus_aa601_low_power_update(struct oneplus_aa601 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (ctx->dim != ctx->dim_sent) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
		if (ctx->dim)
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
						     0x00, 0x00, 0x01, 0xca);
		else
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
						     0x00, 0x00, 0x03, 0xdd);
		if (!dsi_ctx.accum_err)
			ctx->dim_sent = ctx->dim;
	}
	if (ctx->ulp != ctx->ulp_sent) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x2d);
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x8a, ctx->ulp ? 0x1d : 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
		if (!dsi_ctx.accum_err)
			ctx->ulp_sent = ctx->ulp;
	}

	return dsi_ctx.accum_err;
}

/*
 * The vendor DT's lp1-command, which ends on the high always-on level, then
 * the chosen level and mode.
 * The levels are 0x51 codes of the panel's idle mode, not of the
 * backlight's range.
 */
static int oneplus_aa601_low_power_on(struct oneplus_aa601 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_ENTER_IDLE_MODE, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x51);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0xcc, 0xcc, 0xcc, 0xcc, 0x22, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa6, 0xcc, 0xcc, 0xcc, 0xc9, 0x22, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0xc9, 0xc9, 0x00, 0x00, 0x22, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x52);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x47, 0x47, 0x47, 0x47, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x86, 0x48, 0x48, 0x48, 0x46, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x46, 0x46, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x00, 0x00, 0x03, 0xdd);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;
	ctx->dim_sent = false;
	ctx->ulp_sent = false;

	return oneplus_aa601_low_power_update(ctx);
}

/*
 * ultra-low-power-aod-off-command, then nolp-command, then the backlight's
 * own level.
 */
static int oneplus_aa601_low_power_off(struct oneplus_aa601 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_EXIT_IDLE_MODE, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x51);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0xcc, 0xcc, 0xcc, 0xc7, 0x22, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa6, 0xc7, 0xc7, 0xc7, 0xc7, 0x22, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0xc7, 0xc7, 0x00, 0x00, 0x22, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x52);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x47, 0x47, 0x47, 0x48, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x86, 0x48, 0x48, 0x48, 0x48, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x48, 0x48, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x53);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x63);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x20, 0x20,
				     0x20, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf0, 0xf0, 0xf0,
				     0xf0, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x53);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	if (!ctx->panel.backlight)
		return 0;

	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi,
			ctx->panel.backlight->props.brightness);
}

static int oneplus_aa601_power_on(struct oneplus_aa601 *ctx)
{
	int ret;

	if (ctx->powered)
		return 0;

	ret = regulator_enable(ctx->supplies[VDDIO].consumer);
	if (ret)
		return ret;
	usleep_range(3000, 4000);

	ret = regulator_enable(ctx->supplies[VDD].consumer);
	if (ret)
		goto err_vddio;
	usleep_range(3000, 4000);

	gpiod_set_value_cansleep(ctx->enable_gpio, 1);
	usleep_range(3000, 4000);

	ret = regulator_enable(ctx->supplies[VDDR].consumer);
	if (ret)
		goto err_enable;
	usleep_range(3000, 4000);

	ret = regulator_enable(ctx->supplies[VCI].consumer);
	if (ret)
		goto err_vddr;
	usleep_range(10000, 11000);
	ctx->powered = true;

	return 0;

err_vddr:
	regulator_disable(ctx->supplies[VDDR].consumer);
err_enable:
	gpiod_set_value_cansleep(ctx->enable_gpio, 0);
	regulator_disable(ctx->supplies[VDD].consumer);
err_vddio:
	regulator_disable(ctx->supplies[VDDIO].consumer);
	return ret;
}

static void oneplus_aa601_power_off(struct oneplus_aa601 *ctx)
{
	if (!ctx->powered)
		return;

	regulator_disable(ctx->supplies[VCI].consumer);
	usleep_range(3000, 4000);
	regulator_disable(ctx->supplies[VDD].consumer);
	usleep_range(3000, 4000);
	regulator_disable(ctx->supplies[VDDIO].consumer);
	regulator_disable(ctx->supplies[VDDR].consumer);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(ctx->enable_gpio, 0);
	usleep_range(1000, 2000);
	ctx->powered = false;
	ctx->retained = false;
	ctx->low_power = false;
}

static void oneplus_aa601_reset(struct oneplus_aa601 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(25);
}

static const struct oneplus_aa601_rate *
oneplus_aa601_get_rate(struct oneplus_aa601 *ctx)
{
	const struct drm_connector_state *conn_state;
	const struct drm_display_mode *mode;
	unsigned int i;

	if (!ctx->connector)
		return &oneplus_aa601_rates[0];

	conn_state = ctx->connector->state;
	if (!conn_state || !conn_state->crtc || !conn_state->crtc->state)
		return &oneplus_aa601_rates[0];

	mode = &conn_state->crtc->state->mode;
	for (i = 0; i < ARRAY_SIZE(oneplus_aa601_rates); i++)
		if (drm_mode_match(mode, &oneplus_aa601_rates[i].mode,
				   DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK))
			return &oneplus_aa601_rates[i];

	return &oneplus_aa601_rates[0];
}

static void oneplus_aa601_rate_multi(struct mipi_dsi_multi_context *dsi_ctx,
				     const struct oneplus_aa601_rate *rate)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0x60, rate->vpulse);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0x7d, rate->hs);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x5a, 0xa5, 0x2d);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, rate->rate_reg, rate->idle_skip, 0x00);
	if (rate->f2)
		mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0xf2, rate->rate_arg);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
}

static int oneplus_aa601_on(struct oneplus_aa601 *ctx,
			    const struct oneplus_aa601_rate *rate)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x12, 0x00, 0x00,
				     0xab, 0x30, 0x80, 0x0a, 0xd4, 0x04, 0xf8, 0x00, 0x16, 0x02,
				     0x7c, 0x02, 0x7c, 0x02, 0x00, 0x02, 0x59, 0x00, 0x20, 0x02,
				     0x2e, 0x00, 0x08, 0x00, 0x0d, 0x04, 0xf4, 0x03, 0xed, 0x18,
				     0x00, 0x10, 0xf0, 0x07, 0x10, 0x20, 0x00, 0x06, 0x0f, 0x0f,
				     0x33, 0x0e, 0x1c, 0x2a, 0x38, 0x46, 0x54, 0x62, 0x69, 0x70,
				     0x77, 0x79, 0x7b, 0x7d, 0x7e, 0x02, 0x02, 0x22, 0x00, 0x2a,
				     0x40, 0x2a, 0xbe, 0x3a, 0xfc, 0x3a, 0xfa, 0x3a, 0xf8, 0x3b,
				     0x38, 0x3b, 0x78, 0x3b, 0xb6, 0x4b, 0xb6, 0x4b, 0xf4, 0x4b,
				     0xf4, 0x6c, 0x34, 0x84, 0x74, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x4f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x62);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x21);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x38);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc6, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd3, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xed, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x45,
				     0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xee, 0xff, 0xfd, 0xff, 0xfd, 0xf9, 0xfa, 0xbe,
				     0x76);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd8, 0x01, 0x00, 0x11, 0x10, 0x3c, 0x18, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9, 0x00, 0xfc, 0x11, 0x10, 0x30, 0x18, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdc, 0x84, 0x94, 0xbb, 0x00, 0x20, 0xc4, 0xa1, 0xcc,
				     0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdd, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xde, 0xf1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x02, 0x00, 0x5f, 0x21, 0x00, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7d, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_CABC_MIN_BRIGHTNESS, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_TEAR_ON);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xed, 0xf5, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x94, 0x83, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc7, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x94, 0x00, 0xd0, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x1f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x88, 0x34);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x89, 0x41, 0x00, 0xc4, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x8c, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8c, 0x80, 0x07, 0x00, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8e, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x95, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x96, 0x15, 0x35, 0x55, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x00, 0x0b, 0x0a, 0x0c, 0x02, 0x0f, 0xff, 0xff,
				     0x0c, 0x02, 0xff, 0xff, 0x00, 0xff, 0x00, 0x0b, 0x00, 0xff,
				     0xff, 0xff, 0xff, 0xff, 0xff, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8f, 0x03, 0x30, 0x8c, 0x19, 0x0f, 0x18, 0x00, 0x00,
				     0x19, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x02, 0x30, 0x02, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x00, 0x0b, 0x0a, 0xff, 0xff, 0xff, 0xff,
				     0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x03, 0x30, 0x24, 0x00, 0x00, 0x00, 0x00,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x29);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82, 0x74, 0x2c, 0x2a, 0x2a, 0x28, 0x28, 0x26,
				     0x26);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x24, 0x24, 0x22, 0x22, 0x20, 0x20, 0x1e,
				     0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x84, 0x1c, 0x1c, 0x1a, 0x1a, 0x18, 0x18, 0x18,
				     0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	oneplus_aa601_rate_multi(&dsi_ctx, rate);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x49);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x00, 0x08, 0x0c, 0x1c, 0x3c, 0x7c, 0x8c, 0xcc,
				     0x0c, 0x00, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x00, 0x00, 0x9e, 0x00, 0xe5, 0x00, 0x6c, 0x01,
				     0x41, 0x02, 0xa6, 0x03, 0x8b, 0x05, 0xdd, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82, 0x00, 0x00, 0x9e, 0x00, 0xe5, 0x00, 0x6c, 0x01,
				     0x41, 0x02, 0xa6, 0x03, 0x8b, 0x05, 0xdd, 0x06, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x84, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x80, 0x00, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x86, 0x80, 0x00, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x40, 0x40, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa1, 0x40, 0x40, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa2, 0x40, 0x40, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa6, 0x3f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xad, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xae, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaf, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xda, 0xf7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdb, 0x9c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdc, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x10, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x84, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x86, 0x48, 0xf6, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x08, 0x02, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x88, 0x08, 0x02, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x89, 0x08, 0x02, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x30, 0x00, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8b, 0x10, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8c, 0x1a, 0x1e, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8d, 0x10, 0x06, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8e, 0x0b, 0x06, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8f, 0x28, 0xf9, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x12, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x1d, 0x12, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x92, 0x10, 0x05, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x93, 0x08, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x94, 0x02, 0xff, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x95, 0x20, 0x0d, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x96, 0x0a, 0x0d, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x97, 0x0a, 0x0d, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x98, 0x12, 0x14, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x99, 0x14, 0x0e, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9a, 0x0a, 0x06, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9b, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9c, 0x15, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x12, 0x14, 0x2e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9e, 0x10, 0x26, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x1d, 0x14, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x14, 0x0a, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa1, 0x14, 0x0a, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa2, 0x12, 0x08, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa3, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0x06, 0xf6, 0xf5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa6, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0x02, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa8, 0x00, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa9, 0x00, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaa, 0x08, 0xf5, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xab, 0x06, 0x06, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xac, 0x08, 0x07, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xad, 0x02, 0x02, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xae, 0x12, 0x14, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaf, 0x18, 0x16, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x16, 0x16, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x04, 0x02, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x20, 0x1a, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb4, 0x1c, 0x16, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x12, 0x10, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb6, 0x06, 0x02, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x06, 0x02, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb8, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x06, 0x0d, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x12, 0x10, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x12, 0x16, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbc, 0x12, 0x10, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x12, 0x0e, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbe, 0x06, 0x06, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbf, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc0, 0x12, 0x12, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc1, 0x12, 0x16, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc2, 0x12, 0x16, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3, 0x12, 0x10, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc4, 0x18, 0x18, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5, 0x12, 0x0e, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc6, 0x16, 0x1a, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc7, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc9, 0x10, 0xfc, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcb, 0x10, 0xf6, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcc, 0x0a, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcd, 0x08, 0x06, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xce, 0x0d, 0x00, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcf, 0x04, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0, 0x04, 0x06, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd1, 0x02, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x16, 0x16, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd3, 0x16, 0x14, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4, 0x14, 0x14, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd5, 0x10, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd6, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd7, 0x16, 0x18, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd8, 0x16, 0x16, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9, 0x12, 0x16, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xda, 0x0d, 0x0a, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdb, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdc, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdd, 0x0d, 0x12, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xde, 0x0d, 0x10, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x0a, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x12, 0x20, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe1, 0x0d, 0x14, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe2, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe3, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0x0d, 0x16, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe5, 0x0d, 0x12, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x0d, 0x10, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe7, 0x0d, 0x10, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe8, 0x0d, 0x12, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe9, 0x0a, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xea, 0x06, 0x10, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xeb, 0x02, 0x04, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x5b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x0d, 0xfc, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82, 0x04, 0x02, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x0d, 0x00, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x84, 0x04, 0x04, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x04, 0x04, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x86, 0x03, 0x00, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x06, 0x05, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x88, 0x05, 0x03, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x89, 0x02, 0x03, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x12, 0x1a, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8b, 0x14, 0x18, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8c, 0x14, 0x18, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8d, 0x10, 0x12, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8e, 0x08, 0x0a, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8f, 0x1e, 0x34, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x1a, 0x1e, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x18, 0x1e, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x92, 0x14, 0x18, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x93, 0x0c, 0x0e, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x94, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x95, 0x06, 0x16, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x96, 0x10, 0x18, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x97, 0x12, 0x16, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x98, 0x18, 0x1e, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x99, 0x0d, 0x14, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9a, 0x06, 0x0c, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9b, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9c, 0x14, 0x18, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x16, 0x16, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9e, 0x0d, 0x16, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x0d, 0x12, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x0d, 0x16, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa1, 0x18, 0x16, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa2, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa3, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x05, 0x00, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0x08, 0x03, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa6, 0x02, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0x06, 0x03, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa8, 0x02, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa9, 0x02, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaa, 0x06, 0x06, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xab, 0x06, 0x06, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xac, 0x04, 0x06, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xad, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xae, 0x12, 0x12, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaf, 0x14, 0x16, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x12, 0x14, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x04, 0x02, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x04, 0x02, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x30, 0x32, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb4, 0x18, 0x1c, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x12, 0x14, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb6, 0x02, 0x02, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x02, 0x02, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb8, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x0d, 0x14, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x0f, 0x12, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x14, 0x16, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbc, 0x04, 0x08, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x00, 0x02, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbe, 0x01, 0x03, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbf, 0x01, 0x03, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc0, 0x10, 0x16, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc1, 0x14, 0x16, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc2, 0x16, 0x14, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3, 0x10, 0x12, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc4, 0x02, 0x0a, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5, 0x00, 0x02, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc6, 0x00, 0x0a, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc7, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x06, 0x00, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc9, 0x05, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcb, 0x04, 0x04, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcc, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcd, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xce, 0x0c, 0x0c, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcf, 0x06, 0x06, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0, 0x04, 0x06, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd1, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x12, 0x12, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd3, 0x12, 0x12, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4, 0x14, 0x16, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd5, 0x06, 0x06, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd6, 0x02, 0x02, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd7, 0x20, 0x24, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd8, 0x1a, 0x1e, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9, 0x18, 0x1a, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xda, 0x08, 0x04, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdb, 0x06, 0x02, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdc, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdd, 0x12, 0x18, 0x1d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xde, 0x14, 0x1b, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x10, 0x1a, 0x1d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x10, 0x1a, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe1, 0x0a, 0x0a, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe2, 0x02, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe3, 0x00, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0x14, 0x18, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe5, 0x10, 0x1a, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x1a, 0x14, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe7, 0x18, 0x16, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe8, 0x14, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe9, 0x0c, 0x0e, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xea, 0x14, 0x12, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xeb, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x5c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x03, 0x01, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x04, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x01, 0x03, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x84, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x86, 0x0e, 0x10, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x06, 0x06, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x88, 0x06, 0x06, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x89, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x16, 0x16, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8b, 0x16, 0x18, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8c, 0x14, 0x16, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8d, 0x0e, 0x0e, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8e, 0x06, 0x08, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8f, 0x10, 0x14, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x1a, 0x1e, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x18, 0x1a, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x92, 0x10, 0x12, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x93, 0x0a, 0x0a, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x94, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x95, 0x14, 0x24, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x96, 0x18, 0x18, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x97, 0x18, 0x24, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x98, 0x16, 0x1d, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x99, 0x14, 0x1d, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9a, 0x08, 0x10, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9b, 0x06, 0x0a, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9c, 0x12, 0x16, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x18, 0x1e, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9e, 0x14, 0x1c, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x10, 0x12, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x12, 0x12, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa1, 0x12, 0x12, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa2, 0x0e, 0x10, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa3, 0x06, 0x08, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x02, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa6, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0x01, 0x01, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa8, 0x02, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa9, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaa, 0x04, 0x06, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xab, 0x08, 0x08, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xac, 0x06, 0x06, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xad, 0x04, 0x06, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xae, 0x14, 0x16, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaf, 0x12, 0x1a, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x14, 0x16, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x04, 0x04, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x06, 0x02, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x18, 0x1a, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb4, 0x1a, 0x1e, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x18, 0x1a, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb6, 0x06, 0x04, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x06, 0x02, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb8, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x0d, 0x1d, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x12, 0x1d, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x14, 0x13, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbc, 0x04, 0x0c, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x04, 0x0c, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbe, 0x04, 0x09, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbf, 0x00, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc0, 0x12, 0x18, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc1, 0x16, 0x12, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc2, 0x1c, 0x16, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3, 0x10, 0x14, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc4, 0x14, 0x0a, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5, 0x0e, 0x08, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc6, 0x0a, 0x04, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc7, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x04, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc9, 0x0a, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca, 0x0a, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcb, 0x0a, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcc, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcd, 0x01, 0x01, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xce, 0x02, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcf, 0x02, 0x01, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	return dsi_ctx.accum_err;
}

static int oneplus_aa601_prepare(struct drm_panel *panel)
{
	struct oneplus_aa601 *ctx = to_oneplus_aa601(panel);
	struct device *dev = &ctx->dsi->dev;
	const struct oneplus_aa601_rate *rate = oneplus_aa601_get_rate(ctx);
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	/*
	 * Kept powered through an always-on blank: only a new rate to set. It
	 * goes out before the host sends frames in the new mode: sent later,
	 * the panel runs fast until it is next powered up.
	 */
	mutex_lock(&ctx->lock);
	if (ctx->retained && rate != ctx->rate_sent) {
		struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

		ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
		oneplus_aa601_rate_multi(&dsi_ctx, rate);
		ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
		if (dsi_ctx.accum_err) {
			dev_err(dev, "failed to set the refresh rate, restarting: %d\n",
				dsi_ctx.accum_err);
			gpiod_set_value_cansleep(ctx->reset_gpio, 1);
			oneplus_aa601_power_off(ctx);
		} else {
			ctx->rate_sent = rate;
		}
	}
	if (ctx->retained) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	ctx->low_power = false;
	ret = oneplus_aa601_power_on(ctx);
	mutex_unlock(&ctx->lock);
	if (ret) {
		dev_err(dev, "failed to power on panel: %d\n", ret);
		return ret;
	}

	oneplus_aa601_reset(ctx);

	/* Initialization and PPS go in LP mode, later commands in HS. */
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ret = oneplus_aa601_on(ctx, rate);
	if (ret) {
		dev_err(dev, "failed to initialize panel: %d\n", ret);
		goto err_power_off;
	}

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
	if (ret) {
		dev_err(dev, "failed to transmit PPS: %d\n", ret);
		goto err_power_off;
	}

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mutex_lock(&ctx->lock);
	ctx->rate_sent = rate;
	mutex_unlock(&ctx->lock);
	return 0;

err_power_off:
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mutex_lock(&ctx->lock);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	oneplus_aa601_power_off(ctx);
	mutex_unlock(&ctx->lock);
	return ret;
}

static int oneplus_aa601_enable(struct drm_panel *panel)
{
	struct oneplus_aa601 *ctx = to_oneplus_aa601(panel);
	int ret = 0;

	mutex_lock(&ctx->lock);
	ctx->retained = false;
	ctx->lit = true;
	/*
	 * With ambient still set the host only woke to draw the next always-on
	 * frame, and the panel stays in the always-on mode.
	 */
	if (ctx->low_power && !ctx->ambient) {
		ret = oneplus_aa601_low_power_off(ctx);
		if (ret)
			dev_err(&ctx->dsi->dev, "failed to leave the always-on mode: %d\n", ret);
		else
			ctx->low_power = false;
	} else if (ctx->low_power) {
		ret = oneplus_aa601_low_power_update(ctx);
	}
	mutex_unlock(&ctx->lock);

	return ret;
}

static int oneplus_aa601_disable(struct drm_panel *panel)
{
	struct oneplus_aa601 *ctx = to_oneplus_aa601(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	mutex_lock(&ctx->lock);
	ctx->lit = false;
	if (!ctx->powered) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	if (ctx->ambient && !ctx->shutting_down) {
		ret = ctx->low_power ? oneplus_aa601_low_power_update(ctx) :
				       oneplus_aa601_low_power_on(ctx);
		if (!ret) {
			ctx->low_power = true;
			ctx->retained = true;
			mutex_unlock(&ctx->lock);
			return 0;
		}
		dev_err(&ctx->dsi->dev, "failed to enter the always-on mode: %d\n", ret);
	}
	mutex_unlock(&ctx->lock);

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	return dsi_ctx.accum_err;
}

static int oneplus_aa601_unprepare(struct drm_panel *panel)
{
	struct oneplus_aa601 *ctx = to_oneplus_aa601(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mutex_lock(&ctx->lock);
	if (ctx->retained || !ctx->powered) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	ctx->low_power = false;
	mutex_unlock(&ctx->lock);

	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "failed to enter sleep mode: %d\n",
			dsi_ctx.accum_err);

	mutex_lock(&ctx->lock);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	oneplus_aa601_power_off(ctx);
	mutex_unlock(&ctx->lock);

	return 0;
}

static int oneplus_aa601_get_modes(struct drm_panel *panel,
				   struct drm_connector *connector)
{
	struct oneplus_aa601 *ctx = to_oneplus_aa601(panel);
	struct drm_display_mode *mode;
	unsigned int i;

	ctx->connector = connector;

	for (i = 0; i < ARRAY_SIZE(oneplus_aa601_rates); i++) {
		mode = drm_mode_duplicate(connector->dev, &oneplus_aa601_rates[i].mode);
		if (!mode)
			return -ENOMEM;

		if (i == 0)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = 71;
	connector->display_info.height_mm = 157;

	return ARRAY_SIZE(oneplus_aa601_rates);
}

static const struct drm_panel_funcs oneplus_aa601_panel_funcs = {
	.prepare = oneplus_aa601_prepare,
	.enable = oneplus_aa601_enable,
	.disable = oneplus_aa601_disable,
	.unprepare = oneplus_aa601_unprepare,
	.get_modes = oneplus_aa601_get_modes,
};

static int oneplus_aa601_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct oneplus_aa601 *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	bool hold;

	if (!ctx->panel.prepared)
		return 0;

	/*
	 * The always-on mode has a level of its own, and blanking the
	 * backlight on the way into it would show a dark frame.
	 */
	mutex_lock(&ctx->lock);
	hold = ctx->low_power || (ctx->ambient && backlight_is_blank(bl));
	mutex_unlock(&ctx->lock);
	if (hold)
		return 0;

	return mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
}

static const struct backlight_ops oneplus_aa601_bl_ops = {
	.update_status = oneplus_aa601_bl_update_status,
};

static struct backlight_device *
oneplus_aa601_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = AA601_DEFAULT_BRIGHTNESS,
		.max_brightness = AA601_MAX_BRIGHTNESS,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &oneplus_aa601_bl_ops, &props);
}

static int oneplus_aa601_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct oneplus_aa601 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct oneplus_aa601, panel,
				   &oneplus_aa601_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(oneplus_aa601_supplies),
					    oneplus_aa601_supplies, &ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	/* Leave the panel lit by the bootloader alone until the first modeset. */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(ctx->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enable_gpio),
				     "failed to get enable-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;
	ctx->ulp = true;

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB101010;
	dsi->mode_flags = MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = oneplus_aa601_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to create backlight\n");

	/* The DSI host fills in the rate control parameters. */
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 2;
	ctx->dsc.slice_height = 22;
	ctx->dsc.slice_width = 636;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 10;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");

	return 0;
}

static ssize_t ambient_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct oneplus_aa601 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool ambient;

	mutex_lock(&ctx->lock);
	ambient = ctx->ambient;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", ambient);
}

static ssize_t ambient_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct oneplus_aa601 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool ambient;
	int ret;

	ret = kstrtobool(buf, &ambient);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ctx->ambient = ambient;
	/* On a lit panel leave the always-on mode now, else at the next enable. */
	if (!ambient && ctx->low_power && ctx->lit) {
		ret = oneplus_aa601_low_power_off(ctx);
		if (!ret)
			ctx->low_power = false;
	}
	mutex_unlock(&ctx->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(ambient);

static const char * const oneplus_aa601_ambient_levels[] = { "high", "low" };

static ssize_t ambient_brightness_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct oneplus_aa601 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool dim;

	mutex_lock(&ctx->lock);
	dim = ctx->dim;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%s\n", oneplus_aa601_ambient_levels[dim]);
}

static ssize_t ambient_brightness_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct oneplus_aa601 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	int level, ret = 0;

	level = sysfs_match_string(oneplus_aa601_ambient_levels, buf);
	if (level < 0)
		return level;

	mutex_lock(&ctx->lock);
	ctx->dim = level == 1;
	if (ctx->low_power && ctx->lit)
		ret = oneplus_aa601_low_power_update(ctx);
	mutex_unlock(&ctx->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(ambient_brightness);

static ssize_t ambient_low_power_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct oneplus_aa601 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool ulp;

	mutex_lock(&ctx->lock);
	ulp = ctx->ulp;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", ulp);
}

static ssize_t ambient_low_power_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct oneplus_aa601 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool ulp;
	int ret;

	ret = kstrtobool(buf, &ulp);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ctx->ulp = ulp;
	if (ctx->low_power && ctx->lit)
		ret = oneplus_aa601_low_power_update(ctx);
	mutex_unlock(&ctx->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(ambient_low_power);

static struct attribute *oneplus_aa601_attrs[] = {
	&dev_attr_ambient.attr,
	&dev_attr_ambient_brightness.attr,
	&dev_attr_ambient_low_power.attr,
	NULL
};
ATTRIBUTE_GROUPS(oneplus_aa601);

static void oneplus_aa601_shutdown(struct mipi_dsi_device *dsi)
{
	struct oneplus_aa601 *ctx = mipi_dsi_get_drvdata(dsi);

	mutex_lock(&ctx->lock);
	ctx->shutting_down = true;
	/*
	 * Kept lit in the always-on mode with the host off, so no blank will
	 * come: cut the power.
	 */
	if (ctx->retained) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		oneplus_aa601_power_off(ctx);
	}
	mutex_unlock(&ctx->lock);
}

static void oneplus_aa601_remove(struct mipi_dsi_device *dsi)
{
	oneplus_aa601_shutdown(dsi);
}

static const struct of_device_id oneplus_aa601_of_match[] = {
	{ .compatible = "oneplus,infiniti-aa601" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, oneplus_aa601_of_match);

static struct mipi_dsi_driver oneplus_aa601_driver = {
	.probe = oneplus_aa601_probe,
	.remove = oneplus_aa601_remove,
	.shutdown = oneplus_aa601_shutdown,
	.driver = {
		.dev_groups = oneplus_aa601_groups,
		.name = "panel-oneplus-infiniti-aa601",
		.of_match_table = oneplus_aa601_of_match,
	},
};
module_mipi_dsi_driver(oneplus_aa601_driver);

MODULE_DESCRIPTION("DRM driver for the OnePlus AA601 P-7-A0020 DSC panel");
MODULE_LICENSE("GPL");

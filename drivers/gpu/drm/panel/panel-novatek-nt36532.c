// SPDX-License-Identifier: GPL-2.0-only
/*
 * Novatek NT36532 DSI panels driven over two DSI links
 *
 * The panel takes one stripe of the frame on each link. Commands go to
 * both links at once; the host takes care of that.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <video/mipi_display.h>

struct nt36532_desc {
	const struct drm_display_mode *modes;
	unsigned int num_modes;
	unsigned long hs_rate;
	unsigned long mode_flags;
	const char *vddi_supply;
	const char *avdd_supply;
	const char *avee_supply;
	int reset_assert_value;
	void (*reset)(struct gpio_desc *gpio);
	void (*init)(struct mipi_dsi_multi_context *ctx);
	/* Run init and display on from enable() instead of prepare(). */
	bool init_in_enable;
	/* The panel needs an explicit PPS and compression mode in enable. */
	bool panel_pps;
	/* The panel has a bonded second DSI link. */
	bool second_link;
};

struct nt36532 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct mipi_dsi_device *dsi_sec;
	const struct nt36532_desc *desc;
	struct regulator *vddi;
	struct regulator *avdd;
	struct regulator *avee;
	struct gpio_desc *reset_gpio;
	struct drm_dsc_config dsc;
};

static inline struct nt36532 *to_nt36532(struct drm_panel *panel)
{
	return container_of(panel, struct nt36532, panel);
}

/* Registers from 0xb0 up are manufacturer commands: generic writes. */
#define nt36532_write(ctx, cmd, seq...)					\
	do {								\
		if ((cmd) < 0xb0)					\
			mipi_dsi_dcs_write_seq_multi(ctx, cmd, seq);	\
		else							\
			mipi_dsi_generic_write_seq_multi(ctx, cmd, seq); \
	} while (0)

#define nt36532_page(ctx, page)						\
	do {								\
		nt36532_write(ctx, 0xff, page);				\
		nt36532_write(ctx, 0xfb, 0x01);				\
	} while (0)

static void tb373fu_tianma_init(struct mipi_dsi_multi_context *ctx)
{
	nt36532_page(ctx, 0x24);
	nt36532_write(ctx, 0x93, 0x1a, 0x00);
	nt36532_write(ctx, 0x94, 0xb8, 0x00);
	nt36532_write(ctx, 0xda, 0x06);
	nt36532_write(ctx, 0x5b, 0x53);
	nt36532_write(ctx, 0xdb, 0x78);
	nt36532_write(ctx, 0xde, 0x09);

	nt36532_page(ctx, 0x20);
	nt36532_write(ctx, 0x58, 0x43);
	nt36532_write(ctx, 0x01, 0x55);
	nt36532_write(ctx, 0x02, 0x55);
	nt36532_write(ctx, 0x08, 0x2d);
	nt36532_write(ctx, 0x65, 0xff);
	nt36532_write(ctx, 0x6d, 0xff);

	nt36532_page(ctx, 0x27);
	nt36532_write(ctx, 0x13, 0x06);
	nt36532_write(ctx, 0xd0, 0x71);
	nt36532_write(ctx, 0xd1, 0x84);
	nt36532_write(ctx, 0xd2, 0x38);
	nt36532_write(ctx, 0xde, 0x43);
	nt36532_write(ctx, 0xdf, 0x02);

	nt36532_page(ctx, 0x20);
	nt36532_write(ctx, 0x0d, 0x43);
	nt36532_write(ctx, 0x69, 0xdd);
	nt36532_write(ctx, 0xff, 0x2a);
	nt36532_write(ctx, 0xb1, 0x00, 0x01);

	nt36532_page(ctx, 0x2a);
	nt36532_write(ctx, 0x1a, 0x1d);

	nt36532_page(ctx, 0x25);
	nt36532_write(ctx, 0x0f, 0x20);
	nt36532_write(ctx, 0x20, 0x53);
	nt36532_write(ctx, 0x27, 0x53);
	nt36532_write(ctx, 0x49, 0x53);
	nt36532_write(ctx, 0x62, 0x53);

	nt36532_page(ctx, 0x26);
	nt36532_write(ctx, 0x52, 0x52);
	nt36532_write(ctx, 0x58, 0x52);
	nt36532_write(ctx, 0x5c, 0x52);
	nt36532_write(ctx, 0x65, 0x52);
	nt36532_write(ctx, 0x73, 0x52);
	nt36532_write(ctx, 0x84, 0x1c, 0x1c, 0x1c);

	nt36532_page(ctx, 0x10);
	nt36532_write(ctx, 0x35, 0x00);
	nt36532_write(ctx, 0x3b, 0x03, 0xb8, 0x1a, 0x0a, 0x0a, 0x00);
	nt36532_write(ctx, 0x9d, 0x01);
	/* 120/60 Hz timing table: wider H-blanking is required for active stylus decoding. */
	nt36532_write(ctx, 0xb2, 0x91);
	nt36532_write(ctx, 0xb3, 0x40);
}

static void tb373fu_tianma_reset(struct gpio_desc *gpio)
{
	gpiod_set_value_cansleep(gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(gpio, 0);
	usleep_range(10000, 11000);
}

static void xiaomi_pipa_reset(struct gpio_desc *gpio)
{
	gpiod_set_value_cansleep(gpio, 0);
	usleep_range(12000, 13000);
	gpiod_set_value_cansleep(gpio, 1);
	usleep_range(12000, 13000);
	gpiod_set_value_cansleep(gpio, 0);
	usleep_range(12000, 13000);
	gpiod_set_value_cansleep(gpio, 1);
	usleep_range(12000, 13000);
}

static void xiaomi_pipa_init(struct mipi_dsi_multi_context *ctx)
{

	nt36532_write(ctx, 0xff, 0x27);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0xd0, 0x31);
	nt36532_write(ctx, 0xd1, 0x20);
	nt36532_write(ctx, 0xd2, 0x38);
	nt36532_write(ctx, 0xde, 0x43);
	nt36532_write(ctx, 0xdf, 0x02);

	nt36532_write(ctx, 0xff, 0x23);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, MIPI_DCS_NOP, 0x80);
	nt36532_write(ctx, MIPI_DCS_SOFT_RESET, 0x84);
	nt36532_write(ctx, 0x05, 0x2d);
	nt36532_write(ctx, 0x06, 0x00);
	nt36532_write(ctx, 0x11, 0x03);
	nt36532_write(ctx, 0x12, 0x2a);
	nt36532_write(ctx, 0x15, 0xd0);
	nt36532_write(ctx, 0x16, 0x16);
	nt36532_write(ctx, MIPI_DCS_SET_DISPLAY_ON, 0x0a);
	nt36532_write(ctx, MIPI_DCS_SET_PARTIAL_ROWS, 0xff);
	nt36532_write(ctx, MIPI_DCS_SET_PARTIAL_COLUMNS, 0xfe);
	nt36532_write(ctx, 0x32, 0xfd);
	nt36532_write(ctx, MIPI_DCS_SET_SCROLL_AREA, 0xfb);
	nt36532_write(ctx, MIPI_DCS_SET_TEAR_OFF, 0xf8);
	nt36532_write(ctx, MIPI_DCS_SET_TEAR_ON, 0xf5);
	nt36532_write(ctx, MIPI_DCS_SET_ADDRESS_MODE, 0xf3);
	nt36532_write(ctx, MIPI_DCS_SET_SCROLL_START, 0xf2);
	nt36532_write(ctx, MIPI_DCS_EXIT_IDLE_MODE, 0xf2);
	nt36532_write(ctx, MIPI_DCS_ENTER_IDLE_MODE, 0xf2);
	nt36532_write(ctx, MIPI_DCS_SET_PIXEL_FORMAT, 0xef);

	nt36532_write(ctx, 0x3b, 0xec);
	nt36532_write(ctx, MIPI_DCS_SET_3D_CONTROL, 0xe9);
	nt36532_write(ctx, MIPI_DCS_GET_3D_CONTROL, 0xe5);
	nt36532_write(ctx, MIPI_DCS_SET_VSYNC_TIMING, 0xe5);
	nt36532_write(ctx, 0x41, 0xe5);
	nt36532_write(ctx, MIPI_DCS_SET_COLUMN_ADDRESS, 0x13);
	nt36532_write(ctx, MIPI_DCS_GET_SCANLINE, 0xff);
	nt36532_write(ctx, 0x46, 0xf4);
	nt36532_write(ctx, 0x47, 0xe7);
	nt36532_write(ctx, 0x48, 0xda);
	nt36532_write(ctx, 0x49, 0xcd);
	nt36532_write(ctx, 0x4a, 0xc0);
	nt36532_write(ctx, 0x4b, 0xb3);
	nt36532_write(ctx, 0x4c, 0xb1);
	nt36532_write(ctx, 0x4d, 0xb1);
	nt36532_write(ctx, 0x4e, 0xb1);
	nt36532_write(ctx, 0x4f, 0x95);
	nt36532_write(ctx, 0x50, 0x79);
	nt36532_write(ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x5c);
	nt36532_write(ctx, MIPI_DCS_GET_DISPLAY_BRIGHTNESS, 0x58);
	nt36532_write(ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x58);
	nt36532_write(ctx, MIPI_DCS_GET_CONTROL_DISPLAY, 0x58);
	nt36532_write(ctx, MIPI_DCS_SET_PAGE_ADDRESS, 0x0e);
	nt36532_write(ctx, 0x58, 0xff);
	nt36532_write(ctx, 0x59, 0xfb);
	nt36532_write(ctx, 0x5a, 0xf7);
	nt36532_write(ctx, 0x5b, 0xf3);
	nt36532_write(ctx, 0x5c, 0xef);
	nt36532_write(ctx, 0x5d, 0xe3);
	nt36532_write(ctx, 0x5e, 0xd8);
	nt36532_write(ctx, 0x5f, 0xd6);
	nt36532_write(ctx, 0x60, 0xd6);
	nt36532_write(ctx, 0x61, 0xd6);
	nt36532_write(ctx, 0x62, 0xc8);
	nt36532_write(ctx, 0x63, 0xb7);
	nt36532_write(ctx, 0x64, 0xaa);
	nt36532_write(ctx, 0x65, 0xa8);
	nt36532_write(ctx, 0x66, 0xa8);
	nt36532_write(ctx, 0x67, 0xa8);

	nt36532_write(ctx, 0xff, 0x20);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0x65, 0xcc);
	nt36532_write(ctx, 0x6d, 0xcc);
	nt36532_write(ctx, 0x32, 0x72);
	nt36532_write(ctx, 0x17, 0x11);

	nt36532_write(ctx, 0xff, 0x22);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0x9f, 0x57);
	nt36532_write(ctx, 0xb0, 0x1f, 0x1f, 0x1f, 0x1f);
	nt36532_write(ctx, 0xb1, 0x4d, 0x4d, 0x4d, 0x4d);
	nt36532_write(ctx, 0xb2, 0x1e, 0x1e, 0x1e, 0x1e);
	nt36532_write(ctx, 0xb3, 0x6c, 0x6c, 0x6c, 0x6c);
	nt36532_write(ctx, 0xb4, 0x1f, 0x1f, 0x1f, 0x1f);
	nt36532_write(ctx, 0xb5, 0x44, 0x44, 0x44, 0x44);
	nt36532_write(ctx, 0xb8, 0x00);
	nt36532_write(ctx, 0xb9, 0x6e);
	nt36532_write(ctx, 0xba, 0x6e);
	nt36532_write(ctx, 0xbb, 0x6e);
	nt36532_write(ctx, 0xbe, 0x0b);
	nt36532_write(ctx, 0xbf, 0x6e);
	nt36532_write(ctx, 0xf8, 0xcc);
	nt36532_write(ctx, 0xf9, 0xcc);
	nt36532_write(ctx, 0xc1, 0x6e);
	nt36532_write(ctx, 0xc3, 0x6e);

	nt36532_write(ctx, 0xff, 0x23);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0xba, 0x7a, 0x5d);
	nt36532_write(ctx, 0xbb, 0x77, 0x60);

	nt36532_write(ctx, 0xff, 0x24);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0x1c, 0x80);
	nt36532_write(ctx, 0x92, 0x45, 0x00, 0xc0);
	nt36532_write(ctx, 0xdb, 0x33);

	nt36532_write(ctx, 0xff, 0x25);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, MIPI_DCS_GET_ERROR_COUNT_ON_DSI, 0x00);
	nt36532_write(ctx, 0x23, 0x09);
	nt36532_write(ctx, 0x24, 0x16);
	nt36532_write(ctx, MIPI_DCS_SET_COLUMN_ADDRESS, 0x09);
	nt36532_write(ctx, MIPI_DCS_SET_PAGE_ADDRESS, 0x16);
	nt36532_write(ctx, 0x42, 0x0b);
	nt36532_write(ctx, 0xc5, 0x1e);
	nt36532_write(ctx, 0xf6, 0x02);
	nt36532_write(ctx, 0xf7, 0x48);

	nt36532_write(ctx, 0xff, 0x26);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0x04, 0x75);
	nt36532_write(ctx, 0x19, 0x10, 0x12, 0x12, 0x12);
	nt36532_write(ctx, 0x1a, 0xc5, 0xa3, 0xa3, 0xa3);
	nt36532_write(ctx, 0x1b, 0x0f, 0x11, 0x11, 0x11);
	nt36532_write(ctx, 0x1c, 0xe8, 0xc6, 0xc6, 0xc6);
	nt36532_write(ctx, 0x1e, 0x45);
	nt36532_write(ctx, 0x1f, 0x45);
	nt36532_write(ctx, 0x2a, 0x10, 0x12, 0x12, 0x12);
	nt36532_write(ctx, 0x2b, 0xc0, 0x9e, 0x9e, 0x9e);
	nt36532_write(ctx, 0x2f, 0x0b);
	nt36532_write(ctx, 0x30, 0x45);
	nt36532_write(ctx, 0x32, 0x45);
	nt36532_write(ctx, 0x33, 0x22);
	nt36532_write(ctx, 0x34, 0x92);
	nt36532_write(ctx, 0x35, 0x78);
	nt36532_write(ctx, 0x36, 0x96);
	nt36532_write(ctx, 0x37, 0x78);
	nt36532_write(ctx, 0x38, 0x06);
	nt36532_write(ctx, 0x3a, 0x45);
	nt36532_write(ctx, MIPI_DCS_SET_VSYNC_TIMING, 0x47);
	nt36532_write(ctx, 0x41, 0x47);
	nt36532_write(ctx, 0x42, 0x47);
	nt36532_write(ctx, 0x45, 0x0b);
	nt36532_write(ctx, 0x46, 0x47);
	nt36532_write(ctx, 0x48, 0x47);
	nt36532_write(ctx, 0x4a, 0x47);
	nt36532_write(ctx, 0x80, 0xcc);
	nt36532_write(ctx, 0x81, 0xcc);
	nt36532_write(ctx, 0x84, 0x16, 0x16, 0x16);
	nt36532_write(ctx, 0x85, 0x26, 0x26, 0x26);
	nt36532_write(ctx, 0x8b, 0xaa);
	nt36532_write(ctx, 0x99, 0x26, 0x26, 0x26, 0x26);
	nt36532_write(ctx, 0x9a, 0xb6, 0xb6, 0xb6, 0xb6);
	nt36532_write(ctx, 0x9b, 0x25, 0x25, 0x25, 0x25);
	nt36532_write(ctx, 0x9c, 0xd4, 0xd4, 0xd4, 0xd4);
	nt36532_write(ctx, 0x9d, 0x26, 0x26, 0x26, 0x26);
	nt36532_write(ctx, 0x9e, 0xac, 0xac, 0xac, 0xac);

	nt36532_write(ctx, 0xff, 0x27);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0x01, 0xc1);
	nt36532_write(ctx, 0x07, 0x01);
	nt36532_write(ctx, 0x08, 0x3c, 0x0d);
	nt36532_write(ctx, 0x0a, 0xeb, 0x40);
	nt36532_write(ctx, 0x0c, 0x4b, 0x00);
	nt36532_write(ctx, 0x0e, 0xeb, 0x40);
	nt36532_write(ctx, 0x10, 0x4b, 0x00);
	nt36532_write(ctx, 0x14, 0x33);
	nt36532_write(ctx, 0x76, 0xf0);
	nt36532_write(ctx, 0x77, 0x02);
	nt36532_write(ctx, 0x79, 0x29);
	nt36532_write(ctx, 0x7e, 0x4e);
	nt36532_write(ctx, 0x80, 0xc9, 0x0c);
	nt36532_write(ctx, 0x81, 0x3d, 0x00);
	nt36532_write(ctx, 0x82, 0xcb, 0xc0);
	nt36532_write(ctx, 0x84, 0x92, 0x00);
	nt36532_write(ctx, 0x85, 0x36, 0x00);
	nt36532_write(ctx, 0x86, 0xcb, 0xc0);
	nt36532_write(ctx, 0x88, 0x92, 0x00);

	nt36532_write(ctx, 0xff, 0x2a);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0x14, 0x09);
	nt36532_write(ctx, 0x1e, 0x09);
	nt36532_write(ctx, 0x1f, 0x09);
	nt36532_write(ctx, 0xa3, 0x00);
	nt36532_write(ctx, 0xc5, 0x09);
	nt36532_write(ctx, 0xc6, 0x16);

	nt36532_write(ctx, 0xff, 0x10);
	nt36532_write(ctx, 0xfb, 0x01);
	nt36532_write(ctx, 0xb3, 0x40);
	nt36532_write(ctx, 0xb2, 0x91);
	nt36532_write(ctx, 0x90, 0x03);
	nt36532_write(ctx, 0x91,
			       0x89, 0x28, 0x00, 0x14, 0xd2, 0x00, 0x01, 0xf4,
			       0x01, 0xab, 0x00, 0x06, 0x05, 0x7a, 0x06, 0x1a);
	nt36532_write(ctx, 0x92, 0x10, 0xf0);
	nt36532_write(ctx, 0x3b, 0x03, 0xd8, 0x1a, 0x0a, 0x0a, 0x00);
	nt36532_write(ctx, 0x51, 0x0f, 0xff);
	nt36532_write(ctx, 0x53, 0x24);
	nt36532_write(ctx, 0x35, 0x00);
}


static int nt36532_prepare(struct drm_panel *panel)
{
	struct nt36532 *nt = to_nt36532(panel);
	int ret;

	ret = regulator_enable(nt->vddi);
	if (ret)
		return ret;
	usleep_range(2000, 3000);

	ret = regulator_enable(nt->avdd);
	if (ret)
		goto err_vddi;
	usleep_range(2000, 3000);
	ret = regulator_enable(nt->avee);
	if (ret)
		goto err_vsp;

	nt->desc->reset(nt->reset_gpio);

	if (!nt->desc->init_in_enable) {
		struct mipi_dsi_multi_context ctx = { .dsi = nt->dsi };

		/* The legacy panel sequence runs entirely in prepare(). */
		nt->desc->init(&ctx);
		mipi_dsi_dcs_exit_sleep_mode_multi(&ctx);
		mipi_dsi_msleep(&ctx, 150);
		mipi_dsi_dcs_set_display_on_multi(&ctx);
		mipi_dsi_msleep(&ctx, 20);
		if (ctx.accum_err) {
			ret = ctx.accum_err;
			goto err_reset;
		}
	}

	return 0;

err_reset:
	gpiod_set_value_cansleep(nt->reset_gpio,
				 nt->desc->reset_assert_value);
	regulator_disable(nt->avee);
err_vsp:
	regulator_disable(nt->avdd);
err_vddi:
	regulator_disable(nt->vddi);
	return ret;
}

static int nt36532_enable(struct drm_panel *panel)
{
	struct nt36532 *nt = to_nt36532(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = nt->dsi };
	struct drm_dsc_picture_parameter_set pps;

	/* Panels with the legacy sequence already sent init in prepare(). */
	if (!nt->desc->init_in_enable)
		return 0;

	/* DSI hosts are powered by the bridge enable before this callback. */
	nt->desc->init(&ctx);

	if (nt->desc->panel_pps) {
		/* The panel needs an explicit PPS before it can decode compressed
		 * video. The DSI host only configures its compression registers and
		 * never sends the PPS itself.
		 */
		drm_dsc_pps_payload_pack(&pps, &nt->dsc);
		mipi_dsi_picture_parameter_set_multi(&ctx, &pps);
		mipi_dsi_compression_mode_multi(&ctx, true);
		mipi_dsi_msleep(&ctx, 28);
	}

	mipi_dsi_dcs_exit_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 150);
	mipi_dsi_dcs_set_display_on_multi(&ctx);
	mipi_dsi_msleep(&ctx, 20);

	return ctx.accum_err;
}

static int nt36532_disable(struct drm_panel *panel)
{
	struct nt36532 *nt = to_nt36532(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = nt->dsi };

	if (!nt->desc->init_in_enable)
		return 0;

	mipi_dsi_dcs_set_display_off_multi(&ctx);
	mipi_dsi_msleep(&ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 120);

	return ctx.accum_err;
}

static int nt36532_unprepare(struct drm_panel *panel)
{
	struct nt36532 *nt = to_nt36532(panel);

	if (!nt->desc->init_in_enable) {
		struct mipi_dsi_multi_context ctx = { .dsi = nt->dsi };

		mipi_dsi_dcs_set_display_off_multi(&ctx);
		mipi_dsi_msleep(&ctx, 20);
		mipi_dsi_dcs_enter_sleep_mode_multi(&ctx);
		mipi_dsi_msleep(&ctx, 120);
	}

	gpiod_set_value_cansleep(nt->reset_gpio,
				 nt->desc->reset_assert_value);
	usleep_range(5000, 6000);
	regulator_disable(nt->avee);
	usleep_range(2000, 3000);
	regulator_disable(nt->avdd);
	regulator_disable(nt->vddi);

	return 0;
}

static int nt36532_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct nt36532 *nt = to_nt36532(panel);
	unsigned int i;

	for (i = 0; i < nt->desc->num_modes; i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &nt->desc->modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = nt->desc->modes[0].width_mm;
	connector->display_info.height_mm = nt->desc->modes[0].height_mm;

	return nt->desc->num_modes;
}

static const struct drm_panel_funcs nt36532_funcs = {
	.prepare = nt36532_prepare,
	.enable = nt36532_enable,
	.disable = nt36532_disable,
	.unprepare = nt36532_unprepare,
	.get_modes = nt36532_get_modes,
};

/*
 * Each link carries one stripe, compressed to 8 bits per pixel in two
 * slices of 20 lines, with the DSC 1.1 rate control.
 */
static int nt36532_dsc_init(struct nt36532 *nt)
{
	struct drm_dsc_config *dsc = &nt->dsc;
	int ret;

	dsc->dsc_version_major = 1;
	dsc->dsc_version_minor = 1;
	dsc->pic_width = nt->desc->modes[0].hdisplay / 2;
	dsc->pic_height = nt->desc->modes[0].vdisplay;
	dsc->slice_count = 2;
	dsc->slice_width = dsc->pic_width / dsc->slice_count;
	dsc->slice_height = 20;
	dsc->bits_per_component = 8;
	dsc->bits_per_pixel = 8 << 4;
	dsc->line_buf_depth = 9;
	dsc->block_pred_enable = true;
	dsc->convert_rgb = true;

	drm_dsc_set_const_params(dsc);
	drm_dsc_set_rc_buf_thresh(dsc);
	ret = drm_dsc_setup_rc_params(dsc, DRM_DSC_1_1_PRE_SCR);
	if (ret)
		return ret;
	/* The panel's decoder takes the offset for 20-line slices. */
	dsc->first_line_bpg_offset = 13;
	dsc->initial_scale_value = drm_dsc_initial_scale_value(dsc);

	return drm_dsc_compute_rc_parameters(dsc);
}

static int nt36532_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt36532 *nt;
	int ret;

	nt = devm_drm_panel_alloc(dev, struct nt36532, panel, &nt36532_funcs,
				  DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(nt))
		return PTR_ERR(nt);

	nt->desc = of_device_get_match_data(dev);
	nt->dsi = dsi;

	ret = nt36532_dsc_init(nt);
	if (ret)
		return dev_err_probe(dev, ret, "invalid DSC configuration\n");

	nt->vddi = devm_regulator_get(dev, nt->desc->vddi_supply);
	if (IS_ERR(nt->vddi))
		return dev_err_probe(dev, PTR_ERR(nt->vddi), "no %s\n",
				     nt->desc->vddi_supply);
	nt->avdd = devm_regulator_get(dev, nt->desc->avdd_supply);
	if (IS_ERR(nt->avdd))
		return dev_err_probe(dev, PTR_ERR(nt->avdd), "no %s\n",
				     nt->desc->avdd_supply);
	nt->avee = devm_regulator_get(dev, nt->desc->avee_supply);
	if (IS_ERR(nt->avee))
		return dev_err_probe(dev, PTR_ERR(nt->avee), "no %s\n",
				     nt->desc->avee_supply);

	nt->reset_gpio = devm_gpiod_get(dev, "reset",
			nt->desc->reset_assert_value ? GPIOD_OUT_HIGH : GPIOD_OUT_LOW);
	if (IS_ERR(nt->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(nt->reset_gpio),
				     "no reset gpio\n");

	ret = drm_panel_of_backlight(&nt->panel);
	if (ret)
		return dev_err_probe(dev, ret, "no backlight\n");

	dsi->lanes = 4;
	dsi->hs_rate = nt->desc->hs_rate;
	dsi->dsc = &nt->dsc;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = nt->desc->mode_flags;
	mipi_dsi_set_drvdata(dsi, nt);

	/* The bonded second link has no panel child of its own: register a DSI
	 * device for it so the host registers as a DRM component too. Without
	 * this, msm's component master waits for it forever and no DRM device
	 * (hence no panel or console) ever appears.
	 */
	if (nt->desc->second_link) {
		struct device_node *dsi_sec_np =
			of_graph_get_remote_node(dsi->dev.of_node, 1, -1);

		if (dsi_sec_np) {
			struct mipi_dsi_host *sec_host =
				of_find_mipi_dsi_host_by_node(dsi_sec_np);
			const struct mipi_dsi_device_info info = {
				"nt36532", 0, dsi_sec_np
			};

			of_node_put(dsi_sec_np);
			if (!sec_host)
				return dev_err_probe(dev, -EPROBE_DEFER,
						     "no secondary DSI host\n");
			nt->dsi_sec = devm_mipi_dsi_device_register_full(
				dev, sec_host, &info);
			if (IS_ERR(nt->dsi_sec))
				return dev_err_probe(dev, PTR_ERR(nt->dsi_sec),
						     "cannot register secondary DSI\n");
			nt->dsi_sec->lanes = 4;
			nt->dsi_sec->hs_rate = nt->desc->hs_rate;
			nt->dsi_sec->dsc = &nt->dsc;
			nt->dsi_sec->format = MIPI_DSI_FMT_RGB888;
			nt->dsi_sec->mode_flags = nt->desc->mode_flags;
			mipi_dsi_set_drvdata(nt->dsi_sec, nt);
		}
	}

	drm_panel_add(&nt->panel);

	if (nt->dsi_sec) {
		ret = devm_mipi_dsi_attach(dev, nt->dsi_sec);
		if (ret) {
			drm_panel_remove(&nt->panel);
			return dev_err_probe(dev, ret,
					     "cannot attach secondary DSI\n");
		}
	}

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&nt->panel);
		return dev_err_probe(dev, ret, "cannot attach to the host\n");
	}

	return 0;
}

static void nt36532_remove(struct mipi_dsi_device *dsi)
{
	struct nt36532 *nt = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&nt->panel);
}

/*
 * 120 Hz and 60 Hz modes; the frame is 2 x 1472 pixels wide, one stripe per
 * link. The wider horizontal porches (hfp 90, hsa 10, hbp 88) give the
 * NT36532 TDDI controller the line-blanking time needed for active stylus
 * sensing, which its 144 Hz timing cannot carry.
 */
static const struct drm_display_mode tb373fu_tianma_modes[] = {
	{
		DRM_MODE("2944x1840", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
			 770472, 2944, 2944 + 90, 2944 + 90 + 10, 2944 + 90 + 10 + 88, 0,
			 1840, 1840 + 26, 1840 + 26 + 2, 1840 + 26 + 2 + 182, 0, 0),
		.width_mm = 274,
		.height_mm = 171,
	},
	{
		DRM_MODE("2944x1840", DRM_MODE_TYPE_DRIVER,
			 770472, 2944, 2944 + 90, 2944 + 90 + 10, 2944 + 90 + 10 + 88, 0,
			 1840, 1840 + 2076, 1840 + 2076 + 2, 1840 + 2076 + 2 + 182, 0, 0),
		.width_mm = 274,
		.height_mm = 171,
	},
};

static const struct nt36532_desc tb373fu_tianma = {
	.modes = tb373fu_tianma_modes,
	.num_modes = ARRAY_SIZE(tb373fu_tianma_modes),
	.hs_rate = 998137000,
	.mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
		      MIPI_DSI_MODE_LPM,
	.vddi_supply = "vddi",
	.avdd_supply = "avdd",
	.avee_supply = "avee",
	.reset_assert_value = 1,
	.reset = tb373fu_tianma_reset,
	.init = tb373fu_tianma_init,
};

static const struct drm_display_mode xiaomi_pipa_mode = {
	DRM_MODE("1800x2880", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
		 785245, 1800, 2000, 2004, 2096, 0,
		 2880, 2906, 2908, 3122, 0, 0),
	.width_mm = 148,
	.height_mm = 237,
};

static const struct nt36532_desc xiaomi_pipa = {
	.modes = &xiaomi_pipa_mode,
	.num_modes = 1,
	.hs_rate = 998137000,
	.mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_CLOCK_NON_CONTINUOUS |
		      MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT,
	.vddi_supply = "vddio",
	.avdd_supply = "dvddbuck",
	.avee_supply = "dvddldo",
	.reset_assert_value = 0,
	.reset = xiaomi_pipa_reset,
	.init = xiaomi_pipa_init,
	.panel_pps = true,
	.second_link = true,
	.init_in_enable = true,
};

static const struct of_device_id nt36532_of_match[] = {
	{ .compatible = "xiaomi,pipa-nt36532", .data = &xiaomi_pipa },
	{ .compatible = "lenovo,tb373fu-tianma-nt36532", .data = &tb373fu_tianma },
	{ }
};
MODULE_DEVICE_TABLE(of, nt36532_of_match);

static struct mipi_dsi_driver nt36532_driver = {
	.probe = nt36532_probe,
	.remove = nt36532_remove,
	.driver = {
		.name = "panel-novatek-nt36532",
		.of_match_table = nt36532_of_match,
	},
};
module_mipi_dsi_driver(nt36532_driver);

MODULE_DESCRIPTION("Novatek NT36532 DSI panel driver");
MODULE_LICENSE("GPL");

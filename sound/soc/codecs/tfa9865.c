// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for the NXP TFA9865 mono class-D speaker amplifier
 *
 * The TFA9865 has no DSP of its own, speaker protection (if any) is done by
 * the host. Register definitions and the initialization sequence are taken
 * from the NXP tfa98xx kernel driver:
 * Copyright (C) 2014-2020 NXP Semiconductors, All Rights Reserved.
 *
 * Copyright (c) 2026 Venkat Yadlapati <venkat.yadlapati@yahoo.com>
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define TFA9865_SYS_CTRL0		0x00
#define TFA9865_SYS_CTRL0_PWDN		0	/* power down */
#define TFA9865_SYS_CTRL0_I2CR		BIT(1)	/* register reset, self clearing */
#define TFA9865_SYS_CTRL0_AMPE		3	/* enable amplifier */
#define TFA9865_SYS_CTRL0_DCA		4	/* enable boost converter */
#define TFA9865_SYS_CTRL1		0x01
#define TFA9865_SYS_CTRL1_MANSCONF	BIT(2)	/* I2C configuration done */
#define TFA9865_SYS_CTRL2		0x02
#define TFA9865_SYS_CTRL2_AUDFS		GENMASK(3, 0)	/* sample rate */
#define TFA9865_SYS_CTRL2_FRACTDEL	GENMASK(11, 5)	/* V/I fractional delay */
#define TFA9865_REVISIONNUMBER		0x03
#define TFA9865_REVISIONNUMBER_REV	GENMASK(7, 0)
#define TFA9865_REVISIONNUMBER_FAM	GENMASK(15, 8)
#define TFA9865_CLK_GATING_CTRL		0x04
#define TFA9865_CLK_GATING_CTRL_MANAOOSC BIT(6)	/* oscillator off in power down */
#define TFA9865_DEVICE_INFO		0x06
#define TFA9865_DEVICE_INFO_DEVREV	GENMASK(15, 8)
#define TFA9865_HIDE_UNHIDE_KEY		0x0f
#define TFA9865_STATUS_FLAGS2		0x12
#define TFA9865_STATUS_FLAGS2_MANSTATE	GENMASK(3, 0)	/* device manager state */
#define TFA9865_TDM_CFG0		0x20
#define TFA9865_TDM_CFG0_INPLEV		BIT(3)	/* input attenuation of 6 dB */
#define TFA9865_TDM_CFG0_SLLN		GENMASK(9, 8)	/* slot length */
#define TFA9865_TDM_CFG0_SSZ		GENMASK(11, 10)	/* sample size */
#define TFA9865_TDM_CFG1		0x21
#define TFA9865_TDM_CFG1_TDMDCE		BIT(3)	/* DC input channel */
#define TFA9865_TDM_CFG1_TDMSRC0E	BIT(4)	/* sense output */
#define TFA9865_TDM_CFG1_TDMSPKS	8	/* slot for the amplifier input */
#define TFA9865_TDM_CFG1_TDMDCS		GENMASK(15, 12)	/* slot for the DC input */
#define TFA9865_TDM_CFG2		0x22
#define TFA9865_TDM_CFG2_TDMSRC0S	GENMASK(3, 0)	/* slot for the sense output */
#define TFA9865_TDM_GAIN		0x5f
#define TFA9865_TDM_GAIN_TDMSPKG	5	/* input attenuation */
#define TFA9865_TDM_GAIN_TDMSPKG_MAX	31
#define TFA9865_TDM_SRC_CFG		0x68
#define TFA9865_TDM_SRC_CFG_MAP		GENMASK(2, 0)
#define TFA9865_TDM_SRC_CFG_AS		GENMASK(6, 4)
#define TFA9865_TDM_SRC_CFG_BS		GENMASK(9, 7)
#define TFA9865_TDM_SRC_CFG_ACLIP	GENMASK(11, 10)
#define TFA9865_LOW_NOISE_CTRL		0x7c
#define TFA9865_LOW_NOISE_CTRL_LNM	GENMASK(15, 14)	/* low noise mode */
#define TFA9865_SENSE_CTRL		0x87
#define TFA9865_SENSE_CTRL_DC_FILTER	BIT(9)
#define TFA9865_KEY1			0xa0
#define TFA9865_KEY2			0xa1
#define TFA9865_KEY1_SEED		0xfb
#define TFA9865_MTP_CFG0		0xf0
#define TFA9865_MTP_CFG0_NOLPM		BIT(9)	/* no low power modes (N variant) */
#define TFA9865_MTP_CFG3		0xf3
#define TFA9865_MTP_CFG3_TYPESEL	GENMASK(12, 11)	/* zero on the TFA9866 */
#define TFA9865_MTP_CFG4		0xf4
#define TFA9865_MTP_CFG4_LIMITDCDC	BIT(15)	/* set on the TFA9864 */

#define TFA9865_FAMILY			0x98
#define TFA9865_REVISION		0x66
#define TFA9865_DEVREV_MN1		0x30
#define TFA9864_B0_DCDC			0x76	/* boost settings of the TFA9864 */

#define TFA9865_MANSTATE_POWERDOWN	0
#define TFA9865_MANSTATE_WAIT_SRC	1

/* A mask of 0 writes the whole register. */
struct tfa9865_reg_data {
	u8 reg;
	u16 mask;
	u16 val;
};

struct tfa9865_device_config {
	unsigned int reg_count;
	const struct tfa9865_reg_data *reg_data;
};

/*
 * Settings of the boards that came up before this driver, written after
 * the initialization sequence as their original driver did. They take the
 * device's index on the board from "tfa,devindex".
 */
struct tfa9865_static_config {
	unsigned int dev_count;
	const struct tfa9865_device_config *dev_config;
	/* Sample formats the board's slot setup takes, 0 for any */
	u64 formats;
};

static const struct tfa9865_reg_data tfa9865_iceland_regs_0__34_36[] = {
	{ .reg = 0x20, .val = 0x0021 },
	{ .reg = 0x21, .val = 0x100f },
	{ .reg = 0x02, .val = 0x0c28 },
	{ .reg = 0x87, .val = 0x0000 },
	{ .reg = 0x67, .val = 0x0621 },
	{ .reg = 0x7c, .val = 0x50f2 },
	{ .reg = 0x63, .val = 0x90d4 },
	{ .reg = 0x62, .val = 0x05c6 },
	{ .reg = 0x5a, .val = 0x2d8e },
	{ .reg = 0x74, .val = 0x6120 },
	{ .reg = 0x08, .val = 0x0042 },
	{ .reg = 0x5b, .val = 0x6095 },
	{ .reg = 0x5c, .val = 0x330b },
	{ .reg = 0x01, .val = 0x0084 },
	{ .reg = 0x00, .val = 0xf251 },
};

static const struct tfa9865_reg_data tfa9865_iceland_regs_0__37[] = {
	{ .reg = 0x20, .val = 0x0021 },
	{ .reg = 0x21, .val = 0x100f },
	{ .reg = 0x02, .val = 0x0c28 },
	{ .reg = 0x87, .val = 0x0000 },
	{ .reg = 0x67, .val = 0x0616 },
	{ .reg = 0x7c, .val = 0x50f2 },
	{ .reg = 0x63, .val = 0x90d4 },
	{ .reg = 0x62, .val = 0x05c6 },
	{ .reg = 0x5a, .val = 0x2d8e },
	{ .reg = 0x74, .val = 0x6120 },
	{ .reg = 0x08, .val = 0x0042 },
	{ .reg = 0x5b, .val = 0x6095 },
	{ .reg = 0x5c, .val = 0x330b },
	{ .reg = 0x01, .val = 0x0084 },
	{ .reg = 0x76, .val = 0xd700 },
	{ .reg = 0x5f, .val = 0x00e0 },
	{ .reg = 0x00, .val = 0xf251 },
};

static const struct tfa9865_reg_data tfa9865_iceland_regs_22__34_36[] = {
	{ .reg = 0x20, .val = 0x0001 },
	{ .reg = 0x21, .val = 0x100f },
	{ .reg = 0x02, .val = 0x0c28 },
	{ .reg = 0x87, .val = 0x0000 },
	{ .reg = 0x67, .val = 0x0621 },
	{ .reg = 0x7c, .val = 0x50f2 },
	{ .reg = 0x63, .val = 0x90d4 },
	{ .reg = 0x62, .val = 0x05c6 },
	{ .reg = 0x5a, .val = 0x2d8e },
	{ .reg = 0x74, .val = 0x6120 },
	{ .reg = 0x08, .val = 0x0042 },
	{ .reg = 0x5b, .val = 0x6095 },
	{ .reg = 0x5c, .val = 0x330b },
	{ .reg = 0x01, .val = 0x0084 },
	{ .reg = 0x00, .val = 0xf251 },
};

static const struct tfa9865_reg_data tfa9865_iceland_regs_22__37[] = {
	{ .reg = 0x20, .val = 0x0001 },
	{ .reg = 0x21, .val = 0x100f },
	{ .reg = 0x02, .val = 0x0c28 },
	{ .reg = 0x87, .val = 0x0000 },
	{ .reg = 0x67, .val = 0x0616 },
	{ .reg = 0x7c, .val = 0x50f2 },
	{ .reg = 0x63, .val = 0x90d4 },
	{ .reg = 0x62, .val = 0x05c6 },
	{ .reg = 0x5a, .val = 0x2d8e },
	{ .reg = 0x74, .val = 0x6120 },
	{ .reg = 0x08, .val = 0x0042 },
	{ .reg = 0x5b, .val = 0x6095 },
	{ .reg = 0x5c, .val = 0x330b },
	{ .reg = 0x01, .val = 0x0084 },
	{ .reg = 0x76, .val = 0xd700 },
	{ .reg = 0x5f, .val = 0x00e0 },
	{ .reg = 0x00, .val = 0xf251 },
};

static const struct tfa9865_device_config tfa9865_iceland_devices[] = {
	{
		.reg_count = ARRAY_SIZE(tfa9865_iceland_regs_0__34_36),
		.reg_data = tfa9865_iceland_regs_0__34_36,
	},
	{
		.reg_count = ARRAY_SIZE(tfa9865_iceland_regs_0__34_36),
		.reg_data = tfa9865_iceland_regs_0__34_36,
	},
	{
		.reg_count = ARRAY_SIZE(tfa9865_iceland_regs_0__37),
		.reg_data = tfa9865_iceland_regs_0__37,
	},
	{
		.reg_count = ARRAY_SIZE(tfa9865_iceland_regs_22__34_36),
		.reg_data = tfa9865_iceland_regs_22__34_36,
	},
	{
		.reg_count = ARRAY_SIZE(tfa9865_iceland_regs_22__34_36),
		.reg_data = tfa9865_iceland_regs_22__34_36,
	},
	{
		.reg_count = ARRAY_SIZE(tfa9865_iceland_regs_22__37),
		.reg_data = tfa9865_iceland_regs_22__37,
	},
};

static const struct tfa9865_static_config tfa9865_iceland_config = {
	.dev_count = ARRAY_SIZE(tfa9865_iceland_devices),
	.dev_config = tfa9865_iceland_devices,
};

/*
 * Motorola Edge 70: two TFA9864 on 32-bit I2S slots, 0x34 in the left slot
 * and 0x35 in the right, set up as the stock container's speaker profile.
 */
static const struct tfa9865_reg_data tfa9864_roadstr_regs_34[] = {
	{ .reg = 0x20, .mask = 0xf000, .val = 0x2000 },
	{ .reg = 0x20, .mask = 0x0300, .val = 0x0300 },
	{ .reg = 0x20, .mask = 0x0c00, .val = 0x0c00 },
	{ .reg = 0x20, .mask = 0x00c0, .val = 0x0000 },
	{ .reg = 0x21, .mask = 0x0010, .val = 0x0010 },
	{ .reg = 0x21, .mask = 0x0f00, .val = 0x0000 },
	{ .reg = 0x21, .mask = 0x0008, .val = 0x0008 },
	{ .reg = 0x21, .mask = 0xf000, .val = 0x1000 },
	{ .reg = 0x22, .mask = 0x000f, .val = 0x0000 },
	{ .reg = 0x68, .mask = 0x0007, .val = 0x0004 },
	{ .reg = 0x68, .mask = 0x0070, .val = 0x0010 },
	{ .reg = 0x68, .mask = 0x0380, .val = 0x0100 },
	{ .reg = 0x87, .mask = 0x0200, .val = 0x0000 },
	{ .reg = 0x5f, .mask = 0x03e0, .val = 0x0100 },
	{ .reg = 0x67, .mask = 0x003f, .val = 0x002e },
	{ .reg = 0x67, .mask = 0x0fc0, .val = 0x0300 },
	{ .reg = 0x61, .mask = 0x003f, .val = 0x0002 },
	{ .reg = 0x61, .mask = 0x0fc0, .val = 0x0600 },
	{ .reg = 0x7c, .mask = 0x003f, .val = 0x0032 },
	{ .reg = 0x7c, .mask = 0x0fc0, .val = 0x0300 },
	{ .reg = 0x63, .mask = 0x3000, .val = 0x0000 },
	{ .reg = 0x66, .mask = 0xc000, .val = 0x0000 },
	{ .reg = 0x62, .mask = 0x3800, .val = 0x3000 },
	{ .reg = 0x62, .mask = 0x00f0, .val = 0x0040 },
	{ .reg = 0x65, .mask = 0x0800, .val = 0x0000 },
	{ .reg = 0x68, .mask = 0x0c00, .val = 0x0800 },
	{ .reg = 0xce, .mask = 0x0008, .val = 0x0000 },
	{ .reg = 0x5a, .mask = 0x001e, .val = 0x0014 },
	{ .reg = 0x75, .mask = 0x03ff, .val = 0x01cc },
	{ .reg = 0x75, .mask = 0x7c00, .val = 0x3c00 },
	{ .reg = 0x74, .mask = 0x007c, .val = 0x0028 },
	{ .reg = 0x76, .mask = 0xff00, .val = 0xbe00 },
	{ .reg = 0x08, .mask = 0x00f8, .val = 0x0098 },
	{ .reg = 0x50, .mask = 0x8000, .val = 0x8000 },
	{ .reg = 0x5b, .mask = 0x0030, .val = 0x0010 },
	{ .reg = 0x5b, .mask = 0x01c0, .val = 0x0080 },
	{ .reg = 0x5a, .mask = 0x01e0, .val = 0x0180 },
	{ .reg = 0x5a, .mask = 0x0600, .val = 0x0400 },
	{ .reg = 0x5b, .mask = 0x000f, .val = 0x0005 },
	{ .reg = 0x5a, .mask = 0x7800, .val = 0x1000 },
	{ .reg = 0x5c, .mask = 0x0300, .val = 0x0300 },
	{ .reg = 0x5b, .mask = 0x1e00, .val = 0x0000 },
	{ .reg = 0x5c, .mask = 0x00f0, .val = 0x0000 },
	{ .reg = 0x02, .mask = 0x000f, .val = 0x0008 },
	{ .reg = 0x00, .mask = 0x0010, .val = 0x0010 },
	{ .reg = 0x7c, .mask = 0xc000, .val = 0x4000 },
	{ .reg = 0x02, .mask = 0x0fe0, .val = 0x0c20 },
	/*
	 * MANSCONF: I2C settings configured; without it the device manager
	 * stays in state 1 (wait for source settings) and never locks to BCK
	 */
	{ .reg = 0x01, .mask = 0x0004, .val = 0x0004 },
};

static const struct tfa9865_reg_data tfa9864_roadstr_regs_35[] = {
	{ .reg = 0x20, .mask = 0xf000, .val = 0x2000 },
	{ .reg = 0x20, .mask = 0x0300, .val = 0x0300 },
	{ .reg = 0x20, .mask = 0x0c00, .val = 0x0c00 },
	{ .reg = 0x20, .mask = 0x00c0, .val = 0x0000 },
	{ .reg = 0x21, .mask = 0x0010, .val = 0x0010 },
	{ .reg = 0x21, .mask = 0x0f00, .val = 0x0100 },
	{ .reg = 0x21, .mask = 0x0008, .val = 0x0008 },
	{ .reg = 0x21, .mask = 0xf000, .val = 0x0000 },
	{ .reg = 0x22, .mask = 0x000f, .val = 0x0001 },
	{ .reg = 0x68, .mask = 0x0007, .val = 0x0004 },
	{ .reg = 0x68, .mask = 0x0070, .val = 0x0010 },
	{ .reg = 0x68, .mask = 0x0380, .val = 0x0100 },
	{ .reg = 0x87, .mask = 0x0200, .val = 0x0000 },
	{ .reg = 0x5f, .mask = 0x03e0, .val = 0x0100 },
	{ .reg = 0x67, .mask = 0x003f, .val = 0x002e },
	{ .reg = 0x67, .mask = 0x0fc0, .val = 0x0300 },
	{ .reg = 0x61, .mask = 0x003f, .val = 0x0002 },
	{ .reg = 0x61, .mask = 0x0fc0, .val = 0x0600 },
	{ .reg = 0x7c, .mask = 0x003f, .val = 0x0032 },
	{ .reg = 0x7c, .mask = 0x0fc0, .val = 0x0300 },
	{ .reg = 0x63, .mask = 0x3000, .val = 0x0000 },
	{ .reg = 0x66, .mask = 0xc000, .val = 0x0000 },
	{ .reg = 0x62, .mask = 0x3800, .val = 0x3000 },
	{ .reg = 0x62, .mask = 0x00f0, .val = 0x0040 },
	{ .reg = 0x65, .mask = 0x0800, .val = 0x0000 },
	{ .reg = 0x68, .mask = 0x0c00, .val = 0x0800 },
	{ .reg = 0xce, .mask = 0x0008, .val = 0x0000 },
	{ .reg = 0x5a, .mask = 0x001e, .val = 0x0014 },
	{ .reg = 0x75, .mask = 0x03ff, .val = 0x01cc },
	{ .reg = 0x75, .mask = 0x7c00, .val = 0x3c00 },
	{ .reg = 0x74, .mask = 0x007c, .val = 0x0028 },
	{ .reg = 0x76, .mask = 0xff00, .val = 0xbe00 },
	{ .reg = 0x67, .mask = 0x003f, .val = 0x0026 },
	{ .reg = 0x08, .mask = 0x00f8, .val = 0x0098 },
	{ .reg = 0x50, .mask = 0x8000, .val = 0x8000 },
	{ .reg = 0x5b, .mask = 0x0030, .val = 0x0010 },
	{ .reg = 0x5b, .mask = 0x01c0, .val = 0x0080 },
	{ .reg = 0x5a, .mask = 0x01e0, .val = 0x0180 },
	{ .reg = 0x5a, .mask = 0x0600, .val = 0x0400 },
	{ .reg = 0x5b, .mask = 0x000f, .val = 0x0005 },
	{ .reg = 0x5a, .mask = 0x7800, .val = 0x1000 },
	{ .reg = 0x5c, .mask = 0x0300, .val = 0x0300 },
	{ .reg = 0x5b, .mask = 0x1e00, .val = 0x0000 },
	{ .reg = 0x5c, .mask = 0x00f0, .val = 0x0000 },
	{ .reg = 0x02, .mask = 0x000f, .val = 0x0008 },
	{ .reg = 0x00, .mask = 0x0010, .val = 0x0010 },
	{ .reg = 0x7c, .mask = 0xc000, .val = 0x4000 },
	{ .reg = 0x02, .mask = 0x0fe0, .val = 0x0c20 },
	/*
	 * MANSCONF: I2C settings configured; without it the device manager
	 * stays in state 1 (wait for source settings) and never locks to BCK
	 */
	{ .reg = 0x01, .mask = 0x0004, .val = 0x0004 },
};

static const struct tfa9865_device_config tfa9864_roadstr_devices[] = {
	{
		.reg_count = ARRAY_SIZE(tfa9864_roadstr_regs_34),
		.reg_data = tfa9864_roadstr_regs_34,
	},
	{
		.reg_count = ARRAY_SIZE(tfa9864_roadstr_regs_35),
		.reg_data = tfa9864_roadstr_regs_35,
	},
};

static const struct tfa9865_static_config tfa9864_roadstr_config = {
	.dev_count = ARRAY_SIZE(tfa9864_roadstr_devices),
	.dev_config = tfa9864_roadstr_devices,
	.formats = SNDRV_PCM_FMTBIT_S32_LE,
};

struct tfa9865 {
	struct regmap *regmap;
	/* Settings of the board, NULL for none */
	const struct tfa9865_device_config *board;
	struct gpio_desc *reset_gpiod;
	/* Protects powered, unmuted, boosted and receiver */
	struct mutex lock;
	bool powered;
	bool unmuted;
	bool boosted;
	/* Driving an earpiece: no boost, 6 dB less input, low noise mode */
	bool receiver;
	/* Low noise mode of the speaker setup */
	unsigned int speaker_lnm;
	/* Slot of the sense output, negative when not used */
	int sense_slot;
};

/*
 * The amplifier is enabled only while the output path is powered and the
 * stream is unmuted. Enabling it before the I2S clocks run makes it pop.
 */
static int tfa9865_update_ampe(struct tfa9865 *tfa9865)
{
	bool on = tfa9865->powered && tfa9865->unmuted;

	return regmap_update_bits(tfa9865->regmap, TFA9865_SYS_CTRL0,
				  BIT(TFA9865_SYS_CTRL0_AMPE),
				  on ? BIT(TFA9865_SYS_CTRL0_AMPE) : 0);
}

static int tfa9865_ampe_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct tfa9865 *tfa9865 = snd_soc_component_get_drvdata(component);

	guard(mutex)(&tfa9865->lock);
	tfa9865->powered = SND_SOC_DAPM_EVENT_ON(event);

	return tfa9865_update_ampe(tfa9865);
}

/* The boost converter runs only for a speaker */
static int tfa9865_update_boost(struct tfa9865 *tfa9865)
{
	bool on = tfa9865->boosted && !tfa9865->receiver;

	return regmap_update_bits(tfa9865->regmap, TFA9865_SYS_CTRL0,
				  BIT(TFA9865_SYS_CTRL0_DCA),
				  on ? BIT(TFA9865_SYS_CTRL0_DCA) : 0);
}

static int tfa9865_boost_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct tfa9865 *tfa9865 = snd_soc_component_get_drvdata(component);

	guard(mutex)(&tfa9865->lock);
	tfa9865->boosted = SND_SOC_DAPM_EVENT_ON(event);

	return tfa9865_update_boost(tfa9865);
}

static bool tfa9865_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case TFA9865_SYS_CTRL0:		/* I2CR clears itself */
	case TFA9865_HIDE_UNHIDE_KEY:
	case 0x10 ... 0x15:		/* status and interrupt flags */
	case TFA9865_KEY1:
	case TFA9865_KEY2:
	case TFA9865_KEY1_SEED:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config tfa9865_regmap = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = 0xff,

	.volatile_reg = tfa9865_volatile_reg,
	.cache_type = REGCACHE_MAPLE,
};

static const char * const tdmspks_text[] = { "Left", "Right" };
static SOC_ENUM_SINGLE_DECL(tdmspks_enum, TFA9865_TDM_CFG1, TFA9865_TDM_CFG1_TDMSPKS,
			    tdmspks_text);
static const struct snd_kcontrol_new tdmspks_mux = SOC_DAPM_ENUM("Amp Input", tdmspks_enum);
static const struct snd_kcontrol_new amp_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);

static int tfa9865_get_mode(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9865 *tfa9865 = snd_soc_component_get_drvdata(component);

	guard(mutex)(&tfa9865->lock);
	ucontrol->value.enumerated.item[0] = tfa9865->receiver;

	return 0;
}

/*
 * The vendor configuration's receiver profile, for an amplifier that drives
 * an earpiece: the boost converter off, the input 6 dB lower and the low
 * noise mode always on. The volume is set apart.
 */
static int tfa9865_put_mode(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9865 *tfa9865 = snd_soc_component_get_drvdata(component);
	bool receiver = ucontrol->value.enumerated.item[0];
	int ret;

	if (ucontrol->value.enumerated.item[0] > 1)
		return -EINVAL;

	guard(mutex)(&tfa9865->lock);
	if (receiver == tfa9865->receiver)
		return 0;
	tfa9865->receiver = receiver;

	ret = regmap_update_bits(tfa9865->regmap, TFA9865_TDM_CFG0, TFA9865_TDM_CFG0_INPLEV,
				 receiver ? TFA9865_TDM_CFG0_INPLEV : 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(tfa9865->regmap, TFA9865_LOW_NOISE_CTRL,
				 TFA9865_LOW_NOISE_CTRL_LNM,
				 receiver ? TFA9865_LOW_NOISE_CTRL_LNM : tfa9865->speaker_lnm);
	if (ret)
		return ret;

	ret = tfa9865_update_boost(tfa9865);

	return ret ?: 1;
}

static const char * const mode_text[] = { "Speaker", "Receiver" };
static SOC_ENUM_SINGLE_EXT_DECL(mode_enum, mode_text);

static const struct snd_kcontrol_new tfa9865_controls[] = {
	/* The input attenuation has no documented scale, larger is quieter */
	SOC_SINGLE("Playback Volume", TFA9865_TDM_GAIN, TFA9865_TDM_GAIN_TDMSPKG,
		   TFA9865_TDM_GAIN_TDMSPKG_MAX, 1),
	SOC_ENUM_EXT("Mode", mode_enum, tfa9865_get_mode, tfa9865_put_mode),
};

static const struct snd_soc_dapm_widget tfa9865_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("OUT"),
	SND_SOC_DAPM_SUPPLY("POWER", TFA9865_SYS_CTRL0, TFA9865_SYS_CTRL0_PWDN, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY("BOOST", SND_SOC_NOPM, 0, 0, tfa9865_boost_event,
			    SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV_E("AMPE", SND_SOC_NOPM, 0, 0, NULL, 0, tfa9865_ampe_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SWITCH("Amp", SND_SOC_NOPM, 0, 0, &amp_switch),

	SND_SOC_DAPM_MUX("Amp Input", SND_SOC_NOPM, 0, 0, &tdmspks_mux),
	SND_SOC_DAPM_AIF_IN("AIFINL", "HiFi Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("AIFINR", "HiFi Playback", 1, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_INPUT("SENSE"),
	SND_SOC_DAPM_AIF_OUT("AIFOUT", "HiFi Capture", 0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route tfa9865_dapm_routes[] = {
	{"OUT", NULL, "AMPE"},
	{"AMPE", NULL, "POWER"},
	{"AMPE", NULL, "BOOST"},
	{"AMPE", NULL, "Amp"},
	{"Amp", "Switch", "Amp Input"},
	{"Amp Input", "Left", "AIFINL"},
	{"Amp Input", "Right", "AIFINR"},
	{"AIFOUT", NULL, "SENSE"},
};

static const struct snd_soc_dapm_route tfa9865_board_routes[] = {
	{"OUT", NULL, "AMPE"},
	{"AMPE", NULL, "POWER"},
	{"AMPE", NULL, "BOOST"},
	{"AMPE", NULL, "Amp Input"},
	{"Amp Input", "Left", "AIFINL"},
	{"Amp Input", "Right", "AIFINR"},
	{"AIFOUT", NULL, "SENSE"},
};

static const struct snd_soc_component_driver tfa9865_component = {
	.controls		= tfa9865_controls,
	.num_controls		= ARRAY_SIZE(tfa9865_controls),
	.dapm_widgets		= tfa9865_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa9865_dapm_widgets),
	.dapm_routes		= tfa9865_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa9865_dapm_routes),
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static const unsigned int tfa9865_rates[] = {
	8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000
};

static int tfa9865_find_sample_rate(unsigned int rate)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(tfa9865_rates); i++)
		if (tfa9865_rates[i] == rate)
			return i;

	return -EINVAL;
}

static int tfa9865_board_hw_params(struct snd_soc_component *component,
				   struct snd_pcm_hw_params *params)
{
	unsigned int width;
	int sr;

	switch (params_width(params)) {
	case 16:
		width = 0;
		break;
	case 24:
		width = 2;
		break;
	case 32:
		width = 3;
		break;
	default:
		return -EINVAL;
	}

	sr = tfa9865_find_sample_rate(params_rate(params));
	if (sr < 0)
		return sr;

	snd_soc_component_update_bits(component, TFA9865_TDM_CFG0,
				      TFA9865_TDM_CFG0_SLLN | TFA9865_TDM_CFG0_SSZ,
				      FIELD_PREP(TFA9865_TDM_CFG0_SLLN, width) |
				      FIELD_PREP(TFA9865_TDM_CFG0_SSZ, width));

	return snd_soc_component_update_bits(component, TFA9865_SYS_CTRL2,
					     TFA9865_SYS_CTRL2_AUDFS,
					     FIELD_PREP(TFA9865_SYS_CTRL2_AUDFS, sr));
}

static int tfa9865_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct snd_soc_component *component = dai->component;
	struct tfa9865 *tfa9865 = snd_soc_component_get_drvdata(component);
	int sr;

	if (tfa9865->board)
		return tfa9865_board_hw_params(component, params);

	/* Only the 32-bit I2S slots configured at reset are supported */
	if (params_physical_width(params) != 32) {
		dev_err(component->dev, "unsupported slot width: %d\n",
			params_physical_width(params));
		return -EINVAL;
	}

	sr = tfa9865_find_sample_rate(params_rate(params));
	if (sr < 0) {
		dev_err(component->dev, "unsupported sample rate: %d\n",
			params_rate(params));
		return sr;
	}

	return snd_soc_component_update_bits(component, TFA9865_SYS_CTRL2,
					     TFA9865_SYS_CTRL2_AUDFS,
					     FIELD_PREP(TFA9865_SYS_CTRL2_AUDFS, sr));
}

static int tfa9865_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct tfa9865 *tfa9865 = snd_soc_component_get_drvdata(dai->component);

	guard(mutex)(&tfa9865->lock);
	tfa9865->unmuted = !mute;

	return tfa9865_update_ampe(tfa9865);
}

static const struct snd_soc_dai_ops tfa9865_dai_ops = {
	.hw_params = tfa9865_hw_params,
	.mute_stream = tfa9865_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver tfa9865_dai = {
	.name = "tfa9865-hifi",
	.playback = {
		.stream_name	= "HiFi Playback",
		.formats	= SNDRV_PCM_FMTBIT_S32_LE,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.capture = {
		.stream_name	= "HiFi Capture",
		.formats	= SNDRV_PCM_FMTBIT_S32_LE,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa9865_dai_ops,
};

static int tfa9865_wait_manstate(struct tfa9865 *tfa9865, unsigned int state)
{
	unsigned int val;

	return regmap_read_poll_timeout(tfa9865->regmap, TFA9865_STATUS_FLAGS2, val,
					FIELD_GET(TFA9865_STATUS_FLAGS2_MANSTATE, val) == state,
					1000, 50000);
}

static const struct reg_sequence tfa9865_b0_init[] = {
	/* "generated code" version 2 for TFA9865 B0 from the NXP driver */
	{ 0x00, 0xf241 },
	{ 0x02, 0x0c28 },
	{ 0x08, 0x009a },
	{ 0x50, 0xc000 },
	{ 0x54, 0x10e0 },
	{ 0x5a, 0x5f5e },
	{ 0x5b, 0x74e2 },
	{ 0x5c, 0xb02b },
	{ 0x5f, 0x00a0 },
	{ 0x62, 0x06c4 },
	{ 0x63, 0x80d4 },
	{ 0x65, 0x0c58 },
	{ 0x67, 0x006e },
	{ 0x68, 0x0820 },
	{ 0x69, 0x0119 },
	{ 0x74, 0x6028 },
	{ 0x75, 0x1daa },
	{ 0x78, 0x0001 },
	{ 0x7c, 0x10f2 },
	{ 0xdd, 0x01b6 },
};

/*
 * The TFA9864 is a TFA9865 with a limited boost converter. Its B0 revision
 * takes the TFA9865 B0 sequence and its own boost settings.
 */
static const struct reg_sequence tfa9864_b0_init[] = {
	{ TFA9864_B0_DCDC, 0xbe00 },
};

/* "generated code" for the TFA9864 N1 and MN1 (device revision 0x30) */
static const struct reg_sequence tfa9864_1_init[] = {
	{ 0x00, 0xf241 },
	{ 0x02, 0x0628 },
	{ 0x50, 0xc000 },
	{ 0x5a, 0x5f4c },
	{ 0x5b, 0x74e2 },
	{ 0x5c, 0x302b },
	{ 0x5f, 0x00a0 },
	{ 0x62, 0x05c6 },
	{ 0x63, 0x80d4 },
	{ 0x67, 0x0066 },
	{ 0x68, 0x0820 },
	{ 0x74, 0x60f0 },
	{ 0x75, 0x0e00 },
	{ 0x76, 0xbf00 },
	{ 0x78, 0x0001 },
	{ 0x7c, 0x10f2 },
	{ 0xcf, 0x2cd7 },
	{ 0xd7, 0x1000 },
	{ 0xdd, 0x0036 },
};

/*
 * "generated code" version 3 for TFA9865 MN1A3 (device revision 0x30), as
 * found on the OnePlus 15, from the Goodix tfa98xx driver
 */
static const struct reg_sequence tfa9865_mn1_init[] = {
	{ 0x00, 0xf241 },
	{ 0x02, 0x0628 },
	{ 0x50, 0xc000 },
	{ 0x5a, 0x5f4c },
	{ 0x5b, 0x74e2 },
	{ 0x5c, 0x302b },
	{ 0x5f, 0x00a0 },
	{ 0x62, 0x05c6 },
	{ 0x63, 0x80d4 },
	{ 0x67, 0x0066 },
	{ 0x68, 0x0820 },
	{ 0x74, 0x60f0 },
	{ 0x75, 0x0e00 },
	{ 0x78, 0x0001 },
	{ 0x7c, 0x10f2 },
	{ 0xcf, 0x2cd7 },
	{ 0xd7, 0x1000 },
	{ 0xdd, 0x0036 },
};

static int tfa9865_write_init(struct tfa9865 *tfa9865, unsigned int devrev)
{
	struct regmap *regmap = tfa9865->regmap;
	unsigned int cfg0, cfg3, cfg4;
	bool tfa9864;
	int ret;

	/*
	 * The same revision is shared by the TFA9864, TFA9865 and TFA9866 and
	 * by their N and MN variants, the MTP tells them apart. It reads as
	 * zero in power down, so check it here with the oscillator running.
	 */
	ret = regmap_read(regmap, TFA9865_MTP_CFG3, &cfg3);
	if (ret)
		return ret;
	ret = regmap_read(regmap, TFA9865_MTP_CFG4, &cfg4);
	if (ret)
		return ret;
	ret = regmap_read(regmap, TFA9865_MTP_CFG0, &cfg0);
	if (ret)
		return ret;

	tfa9864 = FIELD_GET(TFA9865_MTP_CFG3_TYPESEL, cfg3) &&
		  (cfg4 & TFA9865_MTP_CFG4_LIMITDCDC);

	if (devrev != TFA9865_DEVREV_MN1) {
		ret = regmap_multi_reg_write(regmap, tfa9865_b0_init,
					     ARRAY_SIZE(tfa9865_b0_init));
		if (ret || !tfa9864)
			return ret;

		return regmap_multi_reg_write(regmap, tfa9864_b0_init,
					      ARRAY_SIZE(tfa9864_b0_init));
	}

	/* Both TFA9864 variants take the same sequence */
	if (tfa9864)
		return regmap_multi_reg_write(regmap, tfa9864_1_init,
					      ARRAY_SIZE(tfa9864_1_init));

	/* Of the TFA9865 and TFA9866, only the TFA9865 MN sequence is known */
	if (!FIELD_GET(TFA9865_MTP_CFG3_TYPESEL, cfg3) || (cfg0 & TFA9865_MTP_CFG0_NOLPM))
		return -ENODEV;

	return regmap_multi_reg_write(regmap, tfa9865_mn1_init, ARRAY_SIZE(tfa9865_mn1_init));
}

/*
 * Send the sensed current and voltage in the given slot, one 32-bit word with
 * the current in the upper and the voltage in the lower 16 bits, set up as the
 * vendor configuration does. The amplifier senses only while it runs out of
 * its low power modes.
 */
static int tfa9865_write_sense(struct tfa9865 *tfa9865)
{
	struct regmap *regmap = tfa9865->regmap;
	unsigned int slot = tfa9865->sense_slot;
	int ret;

	if (tfa9865->sense_slot < 0)
		return 0;

	ret = regmap_update_bits(regmap, TFA9865_SYS_CTRL2, TFA9865_SYS_CTRL2_FRACTDEL,
				 FIELD_PREP(TFA9865_SYS_CTRL2_FRACTDEL, 0x61));
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, TFA9865_TDM_CFG1,
				 TFA9865_TDM_CFG1_TDMDCE | TFA9865_TDM_CFG1_TDMSRC0E |
				 TFA9865_TDM_CFG1_TDMDCS,
				 TFA9865_TDM_CFG1_TDMDCE | TFA9865_TDM_CFG1_TDMSRC0E |
				 FIELD_PREP(TFA9865_TDM_CFG1_TDMDCS, slot ^ 1));
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, TFA9865_TDM_CFG2, TFA9865_TDM_CFG2_TDMSRC0S,
				 FIELD_PREP(TFA9865_TDM_CFG2_TDMSRC0S, slot));
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, TFA9865_TDM_SRC_CFG,
				 TFA9865_TDM_SRC_CFG_MAP | TFA9865_TDM_SRC_CFG_AS |
				 TFA9865_TDM_SRC_CFG_BS | TFA9865_TDM_SRC_CFG_ACLIP,
				 FIELD_PREP(TFA9865_TDM_SRC_CFG_MAP, 4) |
				 FIELD_PREP(TFA9865_TDM_SRC_CFG_AS, 1) |
				 FIELD_PREP(TFA9865_TDM_SRC_CFG_BS, 2) |
				 FIELD_PREP(TFA9865_TDM_SRC_CFG_ACLIP, 2));
	if (ret)
		return ret;

	return regmap_clear_bits(regmap, TFA9865_SENSE_CTRL, TFA9865_SENSE_CTRL_DC_FILTER);
}

static int tfa9865_write_board(struct tfa9865 *tfa9865)
{
	const struct tfa9865_device_config *board = tfa9865->board;
	unsigned int i;
	int ret;

	if (!board)
		return 0;

	for (i = 0; i < board->reg_count; i++) {
		const struct tfa9865_reg_data *rd = &board->reg_data[i];

		if (rd->mask)
			ret = regmap_update_bits(tfa9865->regmap, rd->reg, rd->mask, rd->val);
		else
			ret = regmap_write(tfa9865->regmap, rd->reg, rd->val);
		if (ret)
			return ret;
	}

	return 0;
}

static int tfa9865_init(struct tfa9865 *tfa9865, unsigned int devrev)
{
	struct regmap *regmap = tfa9865->regmap;
	unsigned int seed, val;
	int ret;

	/*
	 * Start from the register defaults, also when the device stayed
	 * powered (no reset GPIO, driver rebind). This clears MANSCONF, so
	 * the device manager waits in WAIT_SRC below.
	 */
	ret = regmap_write(regmap, TFA9865_SYS_CTRL0, TFA9865_SYS_CTRL0_I2CR);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	/* The reset changed every register, forget what was read before */
	regcache_drop_region(regmap, 0, tfa9865_regmap.max_register);

	/* Leave power down to make the protected registers accessible */
	regmap_clear_bits(regmap, TFA9865_SYS_CTRL0, BIT(TFA9865_SYS_CTRL0_PWDN));
	regmap_clear_bits(regmap, TFA9865_CLK_GATING_CTRL, TFA9865_CLK_GATING_CTRL_MANAOOSC);
	ret = tfa9865_wait_manstate(tfa9865, TFA9865_MANSTATE_WAIT_SRC);
	if (ret)
		return ret;

	/* Unlock key 1 and key 2 */
	regmap_write(regmap, TFA9865_HIDE_UNHIDE_KEY, 0x5a6b);
	ret = regmap_read(regmap, TFA9865_KEY1_SEED, &seed);
	if (ret)
		return ret;
	regmap_write(regmap, TFA9865_KEY1, seed ^ 0x005a);
	regmap_write(regmap, TFA9865_KEY2, 0x005a);

	ret = tfa9865_write_init(tfa9865, devrev);
	if (!ret)
		ret = tfa9865_write_sense(tfa9865);
	if (!ret && tfa9865->board) {
		/* As the boards' original driver did: in power down, keys open */
		regmap_set_bits(regmap, TFA9865_SYS_CTRL0, BIT(TFA9865_SYS_CTRL0_PWDN));
		ret = tfa9865_wait_manstate(tfa9865, TFA9865_MANSTATE_POWERDOWN);
		if (!ret)
			ret = tfa9865_write_board(tfa9865);
	}

	/* Lock the keys again */
	regmap_write(regmap, TFA9865_KEY2, 0);
	regmap_write(regmap, TFA9865_KEY1, 0);
	regmap_write(regmap, TFA9865_HIDE_UNHIDE_KEY, 0);
	if (ret)
		return ret;

	/* Go back to power down with the oscillator off */
	regmap_set_bits(regmap, TFA9865_SYS_CTRL0, BIT(TFA9865_SYS_CTRL0_PWDN));
	ret = tfa9865_wait_manstate(tfa9865, TFA9865_MANSTATE_POWERDOWN);
	if (ret)
		return ret;
	regmap_set_bits(regmap, TFA9865_CLK_GATING_CTRL, TFA9865_CLK_GATING_CTRL_MANAOOSC);

	/* Input attenuation used by the vendor configuration */
	if (!tfa9865->board)
		regmap_update_bits(regmap, TFA9865_TDM_GAIN,
				   TFA9865_TDM_GAIN_TDMSPKG_MAX << TFA9865_TDM_GAIN_TDMSPKG,
				   5 << TFA9865_TDM_GAIN_TDMSPKG);

	/* The receiver mode overrides the low noise mode of this setup */
	ret = regmap_read(regmap, TFA9865_LOW_NOISE_CTRL, &val);
	if (ret)
		return ret;
	tfa9865->speaker_lnm = val & TFA9865_LOW_NOISE_CTRL_LNM;

	/* Configuration done, let the device manager start on power up */
	return regmap_set_bits(regmap, TFA9865_SYS_CTRL1, TFA9865_SYS_CTRL1_MANSCONF);
}

static int tfa9865_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	const struct tfa9865_static_config *config;
	struct snd_soc_dai_driver *dai = &tfa9865_dai;
	struct tfa9865 *tfa9865;
	unsigned int val, devrev;
	int ret;

	tfa9865 = devm_kzalloc(dev, sizeof(*tfa9865), GFP_KERNEL);
	if (!tfa9865)
		return -ENOMEM;

	tfa9865->sense_slot = -1;
	if (!device_property_read_u32(dev, "nxp,sense-slot", &val)) {
		if (val > 15)
			return dev_err_probe(dev, -EINVAL, "invalid sense slot %u\n", val);
		tfa9865->sense_slot = val;
	}

	config = device_get_match_data(dev);
	if (config) {
		u32 devindex = 0;

		device_property_read_u32(dev, "tfa,devindex", &devindex);
		if (devindex >= config->dev_count)
			return dev_err_probe(dev, -EINVAL, "devindex %u out of range\n", devindex);
		tfa9865->board = &config->dev_config[devindex];

		/* The boards' original driver required this supply */
		ret = devm_regulator_get_enable(dev, "vddio");
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable vddio supply\n");

		dai = devm_kmemdup(dev, &tfa9865_dai, sizeof(*dai), GFP_KERNEL);
		if (!dai)
			return -ENOMEM;
		dai->playback.formats = config->formats ?:
			SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE;
	}

	i2c_set_clientdata(i2c, tfa9865);

	ret = devm_mutex_init(dev, &tfa9865->lock);
	if (ret)
		return ret;

	ret = devm_regulator_get_enable_optional(dev, "vddd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable vddd supply\n");

	tfa9865->reset_gpiod = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(tfa9865->reset_gpiod))
		return dev_err_probe(dev, PTR_ERR(tfa9865->reset_gpiod),
				     "failed to get reset gpio\n");
	if (tfa9865->reset_gpiod) {
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(tfa9865->reset_gpiod, 0);
		usleep_range(1000, 2000);
	}

	tfa9865->regmap = devm_regmap_init_i2c(i2c, &tfa9865_regmap);
	if (IS_ERR(tfa9865->regmap))
		return PTR_ERR(tfa9865->regmap);

	ret = regmap_read(tfa9865->regmap, TFA9865_REVISIONNUMBER, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read revision number\n");

	if (FIELD_GET(TFA9865_REVISIONNUMBER_FAM, val) != TFA9865_FAMILY ||
	    FIELD_GET(TFA9865_REVISIONNUMBER_REV, val) != TFA9865_REVISION)
		return dev_err_probe(dev, -ENODEV, "unknown revision number %#x\n", val);

	ret = regmap_read(tfa9865->regmap, TFA9865_DEVICE_INFO, &val);
	if (ret)
		return ret;

	/* Only the B0 and MN1 init sequences are known */
	devrev = FIELD_GET(TFA9865_DEVICE_INFO_DEVREV, val);
	if ((((devrev >> 2) & 0x3) != 1 || (devrev & 0xf0)) && devrev != TFA9865_DEVREV_MN1)
		return dev_err_probe(dev, -ENODEV, "unsupported device revision %#x\n", devrev);

	ret = tfa9865_init(tfa9865, devrev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize\n");

	if (tfa9865->board) {
		struct snd_soc_component_driver *component;

		component = devm_kmemdup(dev, &tfa9865_component, sizeof(*component), GFP_KERNEL);
		if (!component)
			return -ENOMEM;
		component->dapm_routes = tfa9865_board_routes;
		component->num_dapm_routes = ARRAY_SIZE(tfa9865_board_routes);

		return devm_snd_soc_register_component(dev, component, dai, 1);
	}

	return devm_snd_soc_register_component(dev, &tfa9865_component, dai, 1);
}

static const struct of_device_id tfa9865_of_match[] = {
	{ .compatible = "nxp,tfa9865" },
	{ .compatible = "goodix,tfa9865-iceland", .data = &tfa9865_iceland_config },
	{ .compatible = "goodix,tfa9864-roadstr", .data = &tfa9864_roadstr_config },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa9865_of_match);

static struct i2c_driver tfa9865_i2c_driver = {
	.driver = {
		.name = "tfa9865",
		.of_match_table = tfa9865_of_match,
	},
	.probe = tfa9865_i2c_probe,
};
module_i2c_driver(tfa9865_i2c_driver);

MODULE_DESCRIPTION("ASoC NXP TFA9865 speaker amplifier driver");
MODULE_LICENSE("GPL");

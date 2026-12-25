// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW8697 LRA Haptic Driver
 *
 * Copyright (C) 2026 Denial OS
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define AW8697_REG_ID			0x00
#define AW8697_CHIP_ID			0x97
#define AW8697_SOFT_RESET		0xaa

#define AW8697_REG_SYSST		0x01
#define AW8697_SYSST_UVLS		BIT(5)
#define AW8697_REG_SYSINT		0x02
#define AW8697_SYSINT_BSTERRI		BIT(7)
#define AW8697_SYSINT_OVI		BIT(6)
#define AW8697_SYSINT_UVLI		BIT(5)
#define AW8697_SYSINT_OCDI		BIT(2)
#define AW8697_SYSINT_OTI		BIT(1)
#define AW8697_SYSINT_FAULT_MASK	(AW8697_SYSINT_BSTERRI | \
					 AW8697_SYSINT_OVI | \
					 AW8697_SYSINT_UVLI | \
					 AW8697_SYSINT_OCDI | \
					 AW8697_SYSINT_OTI)

#define AW8697_REG_SYSINTM		0x03
#define AW8697_SYSINTM_ALL_OFF		0xff

#define AW8697_REG_SYSCTRL		0x04
#define AW8697_SYSCTRL_RAMINIT		BIT(5)
#define AW8697_SYSCTRL_PLAY_MODE_MASK	GENMASK(3, 2)
#define AW8697_SYSCTRL_PLAY_MODE_CONT	2
#define AW8697_SYSCTRL_BST_MODE		BIT(1)
#define AW8697_SYSCTRL_STANDBY		BIT(0)

#define AW8697_REG_GO			0x05
#define AW8697_GO_ENABLE		BIT(0)

#define AW8697_REG_DBGCTRL		0x20
#define AW8697_DBGCTRL_INT_EDGE		BIT(2)
#define AW8697_DBGCTRL_INT_EDGE_POS	BIT(3)

#define AW8697_REG_DATCTRL		0x2b
#define AW8697_DATCTRL_FC_MASK		GENMASK(7, 6)
#define AW8697_DATCTRL_FC_1000HZ	3
#define AW8697_DATCTRL_LPF_EN		BIT(5)

#define AW8697_REG_PWMPRC		0x2d
#define AW8697_PWMPRC_PRC_EN		BIT(7)

#define AW8697_REG_PWMDBG		0x2e
#define AW8697_PWMDBG_PWM_MASK		GENMASK(6, 5)
#define AW8697_PWMDBG_PWM_24K		2

#define AW8697_REG_BSTDBG1		0x31
#define AW8697_REG_BSTDBG2		0x32
#define AW8697_REG_BSTDBG3		0x33
#define AW8697_REG_BSTCFG		0x34
#define AW8697_BSTCFG_PEAKCUR_MASK	GENMASK(2, 0)
#define AW8697_BSTCFG_PEAKCUR_3P25A	4

#define AW8697_REG_ANADBG		0x35
#define AW8697_ANADBG_IOC_MASK		GENMASK(3, 2)
#define AW8697_ANADBG_IOC_4P65A		3

#define AW8697_REG_ANACTRL		0x36
#define AW8697_ANACTRL_LRA_SRC_REG	BIT(5)

#define AW8697_REG_BSTDBG4		0x3a
#define AW8697_BSTDBG4_VOL_MASK		GENMASK(5, 1)
#define AW8697_BST_MIN_UV		6000000
#define AW8697_BST_MAX_UV		9875000
#define AW8697_BST_STEP_UV		125000
#define AW8697_BST_DEFAULT_UV		7750000

#define AW8697_REG_PRLVL		0x3e
#define AW8697_PRLVL_PR_EN		BIT(7)

#define AW8697_REG_GLB_STATE		0x46
#define AW8697_GLB_STATE_MASK		GENMASK(3, 0)
#define AW8697_GLB_STATE_STANDBY	0

#define AW8697_REG_BST_AUTO		0x47

#define AW8697_REG_CONT_CTRL		0x48
#define AW8697_CONT_CTRL_ZC_DETEC_EN	BIT(7)
#define AW8697_CONT_CTRL_AUTO_BRK_EN	BIT(0)

#define AW8697_REG_F_PRE_H		0x49
#define AW8697_REG_F_PRE_L		0x4a
#define AW8697_REG_TD_H			0x4b
#define AW8697_REG_TD_L			0x4c
#define AW8697_REG_TSET			0x4d
#define AW8697_REG_TRIM_LRA		0x5b
#define AW8697_REG_R_SPARE		0x5d

#define AW8697_REG_DETCTRL		0x5f
#define AW8697_DETCTRL_PROTECT_NO_ACT	BIT(5)
#define AW8697_DETCTRL_DIAG_GO		BIT(0)

#define AW8697_REG_ADCTEST		0x66
#define AW8697_ADCTEST_VBAT_HW_COMP	BIT(6)

#define AW8697_REG_ZC_THRSH_H		0x72
#define AW8697_REG_ZC_THRSH_L		0x73
#define AW8697_REG_BEMF_VTHH_H		0x74
#define AW8697_REG_BEMF_VTHH_L		0x75
#define AW8697_REG_BEMF_VTHL_H		0x76
#define AW8697_REG_BEMF_VTHL_L		0x77
#define AW8697_REG_BEMF_NUM		0x78
#define AW8697_BEMF_NUM_BRK_MASK	GENMASK(3, 0)
#define AW8697_REG_TIME_NZC		0x7a
#define AW8697_REG_DRV_LVL		0x7b
#define AW8697_REG_DRV_LVL_OV		0x7c

/* Preset resonant frequency: 1000000000 / (1700 * 260) = 2262 (170 Hz). */
#define AW8697_F_PRE_170HZ		0x08d6
#define AW8697_CONT_TD_DEFAULT		0x00ef
#define AW8697_CONT_ZC_THR_DEFAULT	0x08f8
#define AW8697_CONT_DRV_LVL_MIN		0x18
#define AW8697_CONT_DRV_LVL_MAX		0x5a
#define AW8697_CONT_DRV_LVL_OV_DEFAULT	0x3c

struct aw8697_data {
	struct work_struct play_work;
	struct device *dev;
	struct input_dev *input_dev;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	u16 level;
	u8 boost_code;
	bool motor_protection;
};

static const struct regmap_config aw8697_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.cache_type = REGCACHE_NONE,
	.max_register = 0x7f,
};

static int aw8697_wait_standby(struct aw8697_data *haptics)
{
	unsigned int val;

	return regmap_read_poll_timeout(haptics->regmap, AW8697_REG_GLB_STATE,
					val,
					FIELD_GET(AW8697_GLB_STATE_MASK, val) ==
						AW8697_GLB_STATE_STANDBY,
					2000, 200000);
}

static int aw8697_set_standby(struct aw8697_data *haptics)
{
	int err;

	err = regmap_write(haptics->regmap, AW8697_REG_SYSINTM,
			   AW8697_SYSINTM_ALL_OFF);
	if (err)
		return err;

	return regmap_update_bits(haptics->regmap, AW8697_REG_SYSCTRL,
				  AW8697_SYSCTRL_STANDBY,
				  AW8697_SYSCTRL_STANDBY);
}

static int aw8697_stop(struct aw8697_data *haptics)
{
	int err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_GO,
				 AW8697_GO_ENABLE, 0);
	if (err)
		return err;

	err = aw8697_wait_standby(haptics);
	if (err)
		dev_warn(haptics->dev, "timed out waiting for standby\n");

	return aw8697_set_standby(haptics);
}

static int aw8697_play_cont(struct aw8697_data *haptics, u32 level)
{
	unsigned int status;
	u8 drv_lvl, drv_lvl_ov;
	int err;

	err = aw8697_stop(haptics);
	if (err)
		return err;

	drv_lvl = clamp_t(unsigned int,
			  DIV_ROUND_CLOSEST(level *
					    AW8697_CONT_DRV_LVL_MAX, 0xffff),
			  AW8697_CONT_DRV_LVL_MIN, AW8697_CONT_DRV_LVL_MAX);
	drv_lvl_ov = max_t(u8, drv_lvl, AW8697_CONT_DRV_LVL_OV_DEFAULT);

	/*
	 * Drive the LRA directly with the AW8697 hardware continuous resonant
	 * oscillator (CONT mode in bypass) so playback does not depend on a
	 * vendor binary SRAM waveform table.
	 */
	err = regmap_update_bits(haptics->regmap, AW8697_REG_SYSCTRL,
				 AW8697_SYSCTRL_PLAY_MODE_MASK |
				 AW8697_SYSCTRL_BST_MODE |
				 AW8697_SYSCTRL_STANDBY,
				 FIELD_PREP(AW8697_SYSCTRL_PLAY_MODE_MASK,
					    AW8697_SYSCTRL_PLAY_MODE_CONT));
	if (err)
		return err;

	/* Wait for UVLO to clear after standby before arming protection. */
	if (haptics->motor_protection) {
		err = regmap_read_poll_timeout(haptics->regmap, AW8697_REG_SYSST,
					       status, !(status & AW8697_SYSST_UVLS),
					       200, 5000);
		if (err) {
			dev_warn_ratelimited(haptics->dev, "supply not ready: %d\n", err);
			aw8697_set_standby(haptics);
			return err;
		}
	}

	/* Clear latched interrupts and unmask fault reporting while active. */
	regmap_read(haptics->regmap, AW8697_REG_SYSINT, &status);
	err = regmap_write(haptics->regmap, AW8697_REG_SYSINTM,
			   (u8)~AW8697_SYSINT_FAULT_MASK);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_F_PRE_H,
			   AW8697_F_PRE_170HZ >> 8);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_F_PRE_L,
			   AW8697_F_PRE_170HZ & 0xff);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_DATCTRL,
				 AW8697_DATCTRL_FC_MASK | AW8697_DATCTRL_LPF_EN,
				 FIELD_PREP(AW8697_DATCTRL_FC_MASK,
					    AW8697_DATCTRL_FC_1000HZ) |
				 AW8697_DATCTRL_LPF_EN);
	if (err)
		return err;

	/* Open-loop playback at F_PRE with GO-signal gating and auto-brake. */
	err = regmap_write(haptics->regmap, AW8697_REG_CONT_CTRL,
			   AW8697_CONT_CTRL_ZC_DETEC_EN |
			   AW8697_CONT_CTRL_AUTO_BRK_EN);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_TD_H,
			   AW8697_CONT_TD_DEFAULT >> 8);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_TD_L,
			   AW8697_CONT_TD_DEFAULT & 0xff);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_TSET, 0x1a);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_ZC_THRSH_H,
			   AW8697_CONT_ZC_THR_DEFAULT >> 8);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_ZC_THRSH_L,
			   AW8697_CONT_ZC_THR_DEFAULT & 0xff);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_BEMF_NUM,
				 AW8697_BEMF_NUM_BRK_MASK, 3);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_TIME_NZC, 0x23);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_DRV_LVL, drv_lvl);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_DRV_LVL_OV, drv_lvl_ov);
	if (err)
		return err;

	return regmap_update_bits(haptics->regmap, AW8697_REG_GO,
				  AW8697_GO_ENABLE, AW8697_GO_ENABLE);
}

static void aw8697_play_work(struct work_struct *work)
{
	struct aw8697_data *haptics =
		container_of(work, struct aw8697_data, play_work);
	u32 level = READ_ONCE(haptics->level);
	int err;

	if (level)
		err = aw8697_play_cont(haptics, level);
	else
		err = aw8697_stop(haptics);

	if (err)
		dev_err(haptics->dev, "haptic update failed: %d\n", err);
}

static int aw8697_haptics_play(struct input_dev *dev, void *data,
			       struct ff_effect *effect)
{
	struct aw8697_data *haptics = input_get_drvdata(dev);
	u32 level;

	level = effect->u.rumble.strong_magnitude;
	if (!level)
		level = effect->u.rumble.weak_magnitude;

	WRITE_ONCE(haptics->level, level);
	schedule_work(&haptics->play_work);

	return 0;
}

static void aw8697_close(struct input_dev *input)
{
	struct aw8697_data *haptics = input_get_drvdata(input);

	cancel_work_sync(&haptics->play_work);
	aw8697_stop(haptics);
}

static int aw8697_offset_calibration(struct aw8697_data *haptics)
{
	unsigned int val;
	int err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_SYSCTRL,
				 AW8697_SYSCTRL_RAMINIT,
				 AW8697_SYSCTRL_RAMINIT);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_DETCTRL,
				 AW8697_DETCTRL_DIAG_GO,
				 AW8697_DETCTRL_DIAG_GO);
	if (err)
		goto out_raminit;

	err = regmap_read_poll_timeout(haptics->regmap, AW8697_REG_DETCTRL, val,
				       !(val & AW8697_DETCTRL_DIAG_GO),
				       1000, 100000);

out_raminit:
	regmap_update_bits(haptics->regmap, AW8697_REG_SYSCTRL,
			   AW8697_SYSCTRL_RAMINIT, 0);
	return err;
}

static int aw8697_hw_init(struct aw8697_data *haptics)
{
	int err;

	err = regmap_write(haptics->regmap, AW8697_REG_SYSINTM,
			   AW8697_SYSINTM_ALL_OFF);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_DBGCTRL,
				 AW8697_DBGCTRL_INT_EDGE |
				 AW8697_DBGCTRL_INT_EDGE_POS,
				 AW8697_DBGCTRL_INT_EDGE |
				 AW8697_DBGCTRL_INT_EDGE_POS);
	if (err)
		return err;

	err = aw8697_set_standby(haptics);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_PWMDBG,
				 AW8697_PWMDBG_PWM_MASK,
				 FIELD_PREP(AW8697_PWMDBG_PWM_MASK,
					    AW8697_PWMDBG_PWM_24K));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_ANACTRL,
				 AW8697_ANACTRL_LRA_SRC_REG,
				 AW8697_ANACTRL_LRA_SRC_REG);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_BSTDBG1, 0x30);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_BSTDBG2, 0xeb);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_BSTDBG3, 0xd4);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_TSET, 0x1a);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_R_SPARE, 0x68);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_ANADBG,
				 AW8697_ANADBG_IOC_MASK,
				 FIELD_PREP(AW8697_ANADBG_IOC_MASK,
					    AW8697_ANADBG_IOC_4P65A));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_BSTCFG,
				 AW8697_BSTCFG_PEAKCUR_MASK,
				 FIELD_PREP(AW8697_BSTCFG_PEAKCUR_MASK,
					    AW8697_BSTCFG_PEAKCUR_3P25A));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_BSTDBG4,
				 AW8697_BSTDBG4_VOL_MASK,
				 FIELD_PREP(AW8697_BSTDBG4_VOL_MASK,
					    haptics->boost_code));
	if (err)
		return err;

	if (!haptics->motor_protection) {
		/* Disable motor protection shutdown (enabled by default after reset). */
		err = regmap_update_bits(haptics->regmap, AW8697_REG_DETCTRL,
					 AW8697_DETCTRL_PROTECT_NO_ACT,
					 AW8697_DETCTRL_PROTECT_NO_ACT);
		if (err)
			return err;

		err = regmap_update_bits(haptics->regmap, AW8697_REG_PWMPRC,
					 AW8697_PWMPRC_PRC_EN, 0);
		if (err)
			return err;

		err = regmap_update_bits(haptics->regmap, AW8697_REG_PRLVL,
					 AW8697_PRLVL_PR_EN, 0);
		if (err)
			return err;
	}

	err = regmap_write(haptics->regmap, AW8697_REG_BST_AUTO, 0x00);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_TRIM_LRA, 0x00);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW8697_REG_ADCTEST,
				 AW8697_ADCTEST_VBAT_HW_COMP,
				 AW8697_ADCTEST_VBAT_HW_COMP);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_BEMF_VTHH_H, 0x00);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_BEMF_VTHH_L, 0x08);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_BEMF_VTHL_H, 0x03);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW8697_REG_BEMF_VTHL_L, 0xf8);
	if (err)
		return err;

	err = aw8697_offset_calibration(haptics);
	if (err)
		dev_warn(haptics->dev, "offset calibration failed: %d\n", err);

	return aw8697_set_standby(haptics);
}

static irqreturn_t aw8697_irq(int irq, void *data)
{
	struct aw8697_data *haptics = data;
	unsigned int status;

	if (regmap_read(haptics->regmap, AW8697_REG_SYSINT, &status) || !status)
		return IRQ_NONE;

	if (status & AW8697_SYSINT_BSTERRI)
		dev_warn_ratelimited(haptics->dev, "boost error\n");
	if (status & AW8697_SYSINT_OVI)
		dev_warn_ratelimited(haptics->dev, "over-voltage error\n");
	if (status & AW8697_SYSINT_UVLI)
		dev_warn_ratelimited(haptics->dev, "under-voltage error\n");
	if (status & AW8697_SYSINT_OCDI)
		dev_warn_ratelimited(haptics->dev, "over-current error\n");
	if (status & AW8697_SYSINT_OTI)
		dev_warn_ratelimited(haptics->dev, "over-temperature error\n");

	return IRQ_HANDLED;
}

static int aw8697_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw8697_data *haptics;
	unsigned int chip_id, sysst = 0;
	u32 boost_uv = AW8697_BST_DEFAULT_UV;
	int err;

	haptics = devm_kzalloc(dev, sizeof(*haptics), GFP_KERNEL);
	if (!haptics)
		return -ENOMEM;

	haptics->dev = dev;
	haptics->motor_protection = device_property_read_bool(dev, "awinic,motor-protection");

	device_property_read_u32(dev, "awinic,boost-microvolt", &boost_uv);
	boost_uv = clamp_t(u32, boost_uv, AW8697_BST_MIN_UV, AW8697_BST_MAX_UV);
	haptics->boost_code = (boost_uv - AW8697_BST_MIN_UV) /
			      AW8697_BST_STEP_UV;

	haptics->regmap = devm_regmap_init_i2c(client, &aw8697_regmap_config);
	if (IS_ERR(haptics->regmap))
		return dev_err_probe(dev, PTR_ERR(haptics->regmap),
				     "failed to allocate regmap\n");

	haptics->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(haptics->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(haptics->reset_gpio),
				     "failed to get reset GPIO\n");

	if (haptics->reset_gpio) {
		usleep_range(1000, 1500);
		gpiod_set_value_cansleep(haptics->reset_gpio, 0);
		usleep_range(3500, 4000);
	}

	err = regmap_read(haptics->regmap, AW8697_REG_ID, &chip_id);
	if (err)
		return dev_err_probe(dev, err, "failed to read chip ID\n");

	if (chip_id != AW8697_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip ID 0x%02x\n", chip_id);

	err = regmap_write(haptics->regmap, AW8697_REG_ID, AW8697_SOFT_RESET);
	if (err)
		return dev_err_probe(dev, err, "failed to soft-reset chip\n");

	usleep_range(2000, 2500);

	err = aw8697_hw_init(haptics);
	if (err)
		return dev_err_probe(dev, err, "failed to initialize chip\n");

	if (client->irq > 0) {
		err = devm_request_threaded_irq(dev, client->irq, NULL,
						aw8697_irq, IRQF_ONESHOT,
						"aw8697", haptics);
		if (err)
			return dev_err_probe(dev, err,
					     "failed to request IRQ\n");
	}

	err = devm_work_autocancel(dev, &haptics->play_work, aw8697_play_work);
	if (err)
		return err;

	i2c_set_clientdata(client, haptics);

	haptics->input_dev = devm_input_allocate_device(dev);
	if (!haptics->input_dev)
		return -ENOMEM;

	haptics->input_dev->name = "aw8697-haptics";
	haptics->input_dev->close = aw8697_close;
	input_set_drvdata(haptics->input_dev, haptics);
	input_set_capability(haptics->input_dev, EV_FF, FF_RUMBLE);

	err = input_ff_create_memless(haptics->input_dev, NULL,
				      aw8697_haptics_play);
	if (err)
		return dev_err_probe(dev, err,
				     "failed to create force-feedback device\n");

	err = input_register_device(haptics->input_dev);
	if (err)
		return dev_err_probe(dev, err,
				     "failed to register input device\n");

	regmap_read(haptics->regmap, AW8697_REG_SYSST, &sysst);
	dev_info(dev, "Awinic AW8697 haptics ready (boost %u uV, sysst 0x%02x)\n",
		 boost_uv, sysst);
	return 0;
}

static int aw8697_suspend(struct device *dev)
{
	struct aw8697_data *haptics = dev_get_drvdata(dev);

	cancel_work_sync(&haptics->play_work);
	return aw8697_stop(haptics);
}

static DEFINE_SIMPLE_DEV_PM_OPS(aw8697_pm_ops, aw8697_suspend, NULL);

static const struct i2c_device_id aw8697_id[] = {
	{ "aw8697" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, aw8697_id);

static const struct of_device_id aw8697_of_match[] = {
	{ .compatible = "awinic,aw8697" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, aw8697_of_match);

static struct i2c_driver aw8697_driver = {
	.driver = {
		.name = "aw8697-haptics",
		.of_match_table = aw8697_of_match,
		.pm = pm_sleep_ptr(&aw8697_pm_ops),
	},
	.probe = aw8697_probe,
	.id_table = aw8697_id,
};
module_i2c_driver(aw8697_driver);

MODULE_DESCRIPTION("Awinic AW8697 LRA Haptic Driver");
MODULE_LICENSE("GPL");

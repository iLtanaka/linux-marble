// SPDX-License-Identifier: GPL-2.0
/*
 * Charger driver for SGM4154x
 *
 * Copyright (c) 2026 Rockchip Electronics Co., Ltd.
 *
 * Author: Xu Shengfei <xsf@rock-chips.com>
 */

#include <linux/alarmtimer.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/extcon-provider.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/suspend.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define SGM4154X_MANUFACTURER			"SGMICRO"
#define SGM4154X_NAME				"sgm41542"

#define SGM4154X_CHRG_CTRL_0			0x00
#define SGM4154X_HIZ_EN				BIT(7)
#define SGM4154X_IINDPM_I_MASK			GENMASK(4, 0)
#define SGM4154X_IINDPM_I_MIN_UA		100000
#define SGM4154X_IINDPM_I_MAX_UA		3800000
#define SGM4154X_IINDPM_STEP_UA			100000
#define SGM4154X_IINDPM_DEF_UA			2400000

#define SGM4154X_CHRG_CTRL_1			0x01
#define SGM4154X_WDT_RST			BIT(6)
#define SGM4154X_OTG_EN				BIT(5)
#define SGM4154X_CHRG_EN			BIT(4)

#define SGM4154X_CHRG_CTRL_2			0x02
#define SGM4154X_BOOST_LIM			BIT(7)
#define SGM4154X_ICHRG_CUR_MASK			GENMASK(5, 0)
#define SGM4154X_ICHRG_I_STEP_UA		60000
#define SGM4154X_ICHRG_I_MIN_UA			0
#define SGM4154X_ICHRG_I_MAX_UA			3780000
#define SGM4154X_ICHRG_I_DEF_UA			2040000

#define SGM4154X_CHRG_CTRL_3			0x03
#define SGM4154X_PRECHRG_CUR_MASK		GENMASK(7, 4)
#define SGM4154X_PRECHRG_CURRENT_STEP_UA	60000
#define SGM4154X_PRECHRG_I_MIN_UA		60000
#define SGM4154X_PRECHRG_I_MAX_UA		780000
#define SGM4154X_PRECHRG_I_DEF_UA		180000
#define SGM4154X_TERMCHRG_CUR_MASK		GENMASK(3, 0)
#define SGM4154X_TERMCHRG_CURRENT_STEP_UA	60000
#define SGM4154X_TERMCHRG_I_MIN_UA		60000
#define SGM4154X_TERMCHRG_I_MAX_UA		960000
#define SGM4154X_TERMCHRG_I_DEF_UA		180000

#define SGM4154X_CHRG_CTRL_4			0x04
#define SGM4154X_VREG_V_MASK			GENMASK(7, 3)
#define SGM4154X_VREG_V_MAX_UV			4624000
#define SGM4154X_VREG_V_MIN_UV			3856000
#define SGM4154X_VREG_V_DEF_UV			4208000
#define SGM4154X_VREG_V_STEP_UV			32000
#define SGM4154X_VRECHARGE			BIT(0)
#define SGM4154X_VRECHRG_STEP_UV		100000
#define SGM4154X_VRECHRG_OFFSET_UV		100000

#define SGM4154X_CHRG_CTRL_5			0x05
#define SGM4154X_TERM_EN			BIT(7)
#define SGM4154X_EN_TIMER			BIT(3)
#define SGM4154X_WDT_TIMER_MASK			GENMASK(5, 4)

#define SGM4154X_CHRG_CTRL_6			0x06
#define SGM4154X_VAC_OVP_MASK			GENMASK(7, 6)
#define SGM4154X_OVP_14V			(BIT(7) | BIT(6))
#define SGM4154X_OVP_10_5V			BIT(7)
#define SGM4154X_OVP_6_5V			BIT(6)
#define SGM4154X_OVP_5_5V			0
#define SGM4154X_OVP_DEFAULT			SGM4154X_OVP_14V
#define SGM4154X_BOOSTV				GENMASK(5, 4)
#define SGM4154X_VINDPM_V_MASK			GENMASK(3, 0)
#define SGM4154X_VINDPM_V_MIN_UV		3900000
#define SGM4154X_VINDPM_V_MAX_UV		12000000
#define SGM4154X_VINDPM_STEP_UV			100000
#define SGM4154X_VINDPM_DEF_UV			4500000

#define SGM4154X_CHRG_CTRL_7			0x07
#define SGM4154X_IINDET_EN			BIT(7)

#define SGM4154X_CHRG_STAT		0x08
#define SGM4154X_VBUS_STAT_MASK		GENMASK(7, 5)
#define SGM4154X_OTG_MODE		(BIT(7) | BIT(6) | BIT(5))
#define SGM4154X_NON_STANDARD		(BIT(7) | BIT(6))
#define SGM4154X_UNKNOWN		(BIT(7) | BIT(5))
#define SGM4154X_USB_DCP		(BIT(6) | BIT(5))
#define SGM4154X_USB_CDP		BIT(6)
#define SGM4154X_USB_SDP		BIT(5)
#define SGM4154X_NO_INPUT		0
#define SGM4154X_NOT_CHRGING		0
#define SGM4154X_CHG_STAT_MASK		GENMASK(4, 3)
#define SGM4154X_TERM_CHRG		(BIT(4) | BIT(3))
#define SGM4154X_FAST_CHRG		BIT(4)
#define SGM4154X_PRECHRG		BIT(3)
#define SGM4154X_PG_STAT		BIT(2)
#define SGM4154X_THERM_STAT		BIT(1)
#define SGM4154X_VSYS_STAT		BIT(0)

#define SGM4154X_CHRG_FAULT		0x09
#define SGM4154X_TEMP_MASK		GENMASK(2, 0)
#define SGM4154X_TEMP_HOT		(BIT(2) | BIT(1))
#define SGM4154X_TEMP_COLD		(BIT(2) | BIT(0))
#define SGM4154X_TEMP_COOL		(BIT(1) | BIT(0))
#define SGM4154X_TEMP_WARM		BIT(1)
#define SGM4154X_TEMP_NORMAL		BIT(0)

#define SGM4154X_CHRG_CTRL_A		0x0a
#define SGM4154X_VBUS_GOOD		BIT(7)
#define SGM4154X_VINDPM_INT_MASK	BIT(1)
#define SGM4154X_IINDPM_INT_MASK	BIT(0)

#define SGM4154X_CHRG_CTRL_B		0x0b
#define SGM4154X_PN_ID			(BIT(6) | BIT(5) | BIT(3))
#define SGM4154X_PN_MASK		GENMASK(6, 3)

#define SGM4154X_CHRG_CTRL_C		0x0c

#define SGM4154X_CHRG_CTRL_D		0x0d
#define SGM4154X_JEITA_EN		BIT(0)

#define SGM4154X_INPUT_DET		0x0e
#define SGM4154X_DPDM_ONGOING		BIT(7)

#define SGM4154X_CHRG_CTRL_F		0x0f
#define SGM4154X_VREG_FT_MASK		GENMASK(7, 6)
#define SGM4154X_VREG_FT_DN_8MV		2
#define SGM4154X_VREG_FT_DN_16MV	3
#define SGM4154X_VINDPM_OS_MASK	 GENMASK(1, 0)

#define SGM4154X_DEFAULT_INPUT_CUR	(500 * 1000)

/* Input current limits per adapter type, as Motorola's charger policy */
#define SGM4154X_NO_INPUT_CURRENT_UA	100000
#define SGM4154X_SDP_CURRENT_UA		500000
#define SGM4154X_CDP_CURRENT_UA		1500000
#define SGM4154X_DCP_CURRENT_UA		2000000
#define SGM4154X_TYPEC_MEDIUM_UA	1500000

/* Motorola's charger heartbeat: 5 s while charging, 100 s otherwise */
#define SGM4154X_POLL_ONLINE_MS		5000
#define SGM4154X_POLL_OFFLINE_MS	100000
/* and its alarm, which wakes the system while a charger is connected */
#define SGM4154X_SLEEP_HEARTBEAT_MS	70000
#define SGM4154X_POLL_RETRY_MS		2000
#define SGM4154X_DETECT_POLL_MS		100
#define SGM4154X_DETECT_TIMEOUT_MS	3000
/* This many failed readings in a row stop charging */
#define SGM4154X_MAX_FAILURES		3
#define SGM4154X_STOP_TRIES		3

/*
 * The charging policy is Motorola's, see mmi_update_charger_status(). Its table
 * starts at -20 degC. The fuel gauge cannot report less than that, which is
 * also what a disconnected sensor reads as: other than for Motorola, that
 * already counts as too cold.
 */
#define MIN_TEMP_C			-20
#define HYSTERESIS_DEGC			2
#define HYST_STEP_MV			50
#define WARM_TEMP			45
#define COOL_TEMP			0
#define TAPER_COUNT			2
#define TAPER_DROP_MA			100
#define MMI_TEMP_ZONE_CELLS		4

#define MAX_NUM_TEMP_ZONE		10
enum mmi_temp_zones {
	ZONE_FIRST = 0,
	/* states 0-9 are reserved for zones */
	ZONE_LAST = MAX_NUM_TEMP_ZONE + ZONE_FIRST - 1,
	ZONE_HOT,
	ZONE_COLD,
	ZONE_NONE,
};

struct mmi_temp_zone {
	int temp_c;
	int norm_mv;
	int fcc_max_ma;
	int fcc_norm_ma;
};

enum mmi_chrg_step {
	STEP_MAX,
	STEP_NORM,
	STEP_FULL,
	STEP_FLOAT,
	STEP_STOP,
	STEP_NONE,
};

/**
 * struct mmi_charger - what Motorola's charging policy works with
 * @temp_zones: up to which temperature, up to which voltage (0: the maximum)
 *	with which current, and with which current above that voltage
 * @num_temp_zones: number of those
 * @max_fv_mv: maximum charge voltage
 * @max_fcc_ma: maximum charge current
 * @chrg_iterm: the battery is full when the current tapered to this
 * @batt_mv: battery voltage
 * @batt_ma: battery current, negative while charging
 * @batt_soc: battery charge in percent
 * @batt_temp: battery temperature in degrees C
 * @pres_temp_zone: index of the temperature zone, or an enum mmi_temp_zones
 * @temp_zone: that temperature zone
 * @pres_chrg_step: enum mmi_chrg_step
 * @chrg_taper_cnt: readings in a row with a tapered current
 * @fcc_ma: charge current programmed last, 0 if charging was off
 * @target_fv: charge voltage to program
 * @target_fcc: charge current to program, negative to turn charging off
 * @taper_kickoff: start over counting @chrg_taper_cnt
 * @charging_reset: turn charging off and on again
 * @full_charged: the battery is full
 */
struct mmi_charger {
	struct mmi_temp_zone temp_zones[MAX_NUM_TEMP_ZONE];
	int num_temp_zones;
	int max_fv_mv;
	int max_fcc_ma;
	int chrg_iterm;

	int batt_mv;
	int batt_ma;
	int batt_soc;
	int batt_temp;

	int pres_temp_zone;
	struct mmi_temp_zone *temp_zone;
	enum mmi_chrg_step pres_chrg_step;

	int chrg_taper_cnt;
	int fcc_ma;

	int target_fv;
	int target_fcc;
	bool taper_kickoff;
	bool charging_reset;
	bool full_charged;
};

struct sgm4154x_init_data {
	int ilim;	/* input current limit */
	int vlim;	/* minimum system voltage limit */
	int iterm;	/* termination current */
	int iprechg;	/* precharge current */
	int max_ichg;	/* maximum charge current */
	int max_vreg;	/* maximum charge voltage */
};

struct sgm4154x_state {
	bool vsys_stat;
	bool therm_stat;
	bool online;
	u8 chrg_stat;
	bool chrg_en;
	bool vbus_gd;
	u8 chrg_type;
	u8 health;
	u8 chrg_fault;
	u8 ntc_fault;
};

struct sgm4154x_device {
	struct device *dev;
	struct power_supply *charger;
	struct regmap *regmap;
	struct sgm4154x_init_data init_data;
	struct sgm4154x_state state;
	struct regulator_dev *otg_rdev;
	struct gpio_desc *ce_gpio;	/* optional charge enable pin */
	struct mutex lock;
	bool watchdog_enable;
	struct workqueue_struct *sgm_monitor_wq;
	struct delayed_work sgm_delay_work;

	/* Motorola's charging policy, with its temperature zones */
	bool supervised;		/* charging by it */
	struct fwnode_handle *battery;	/* shared with the fuel gauge */
	struct mmi_charger mmi;
	struct sgm4154x_state seen;	/* as the last update read it */
	struct delayed_work update_work;
	struct alarm heartbeat;		/* wakes the system for an update */
	struct notifier_block pm_nb;	/* refuses sleep when not safe */
	struct extcon_dev *edev;	/* tells when USB may start */
	bool usb_started;
	bool ready;			/* updates may run */
	bool quiesced;			/* no more updates */
	bool suspended;			/* asleep: charging stays as it is */
	bool off_verified;		/* found off after turning it off */
	unsigned int failures;		/* updates without a temperature */
	bool detect_boot;		/* connected before: detect again */
	bool detect_rerun;		/* the second adapter detection */
	bool detect_done;		/* it ended, or took too long */
	bool detecting;			/* it is running */
	bool sdp_seen;			/* a USB host since connected */
	unsigned long detect_timeout;
	int user_ichg;			/* limits from userspace */
	int user_vreg;
	int user_ilim;
	bool user_disabled;
};

enum SGM4154X_VINDPM_OS {
	VINDPM_OS_3900MV,
	VINDPM_OS_5900MV,
	VINDPM_OS_7500MV,
	VINDPM_OS_10500MV,
};

/* VREG_FT: what each value adds to the charge voltage */
static const int sgm4154x_vreg_ft_uv[] = { 0, 8000, -8000, -16000 };

enum sgm4154x_wdt_values {
	SGM4154X_WDT_TIMER_DISABLE = 0,
	SGM4154X_WDT_TIMER_40S = 1,
	SGM4154X_WDT_TIMER_80S = 2,
	SGM4154X_WDT_TIMER_160S = 3,
};

static int sgm4154x_set_term_curr(struct sgm4154x_device *sgm, int cur_ua)
{
	int reg_val;
	int ret;

	cur_ua = clamp(cur_ua, SGM4154X_TERMCHRG_I_MIN_UA, SGM4154X_TERMCHRG_I_MAX_UA);
	reg_val = (cur_ua - SGM4154X_TERMCHRG_I_MIN_UA) / SGM4154X_TERMCHRG_CURRENT_STEP_UA;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_3,
				 SGM4154X_TERMCHRG_CUR_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set term current error!\n");

	return ret;
}

static int sgm4154x_set_prechrg_curr(struct sgm4154x_device *sgm, int cur_ua)
{
	int reg_val;
	int ret;

	cur_ua = clamp(cur_ua, SGM4154X_PRECHRG_I_MIN_UA, SGM4154X_PRECHRG_I_MAX_UA);
	reg_val = (cur_ua - SGM4154X_PRECHRG_I_MIN_UA) / SGM4154X_PRECHRG_CURRENT_STEP_UA;

	reg_val = FIELD_PREP(SGM4154X_PRECHRG_CUR_MASK, reg_val);
	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_3,
				 SGM4154X_PRECHRG_CUR_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set precharge current error!\n");

	return ret;
}

static int sgm4154x_set_ichrg_curr(struct sgm4154x_device *sgm, int cur_ua)
{
	int reg_val;
	int ret;

	cur_ua = clamp(cur_ua, SGM4154X_ICHRG_I_MIN_UA, sgm->init_data.max_ichg);
	reg_val = cur_ua / SGM4154X_ICHRG_I_STEP_UA;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_2,
				 SGM4154X_ICHRG_CUR_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set icharge current error!\n");

	return ret;
}

static int sgm4154x_get_ichrg_curr(struct sgm4154x_device *sgm)
{
	u32 reg;
	int ret, val;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_2, &reg);
	if (ret) {
		dev_err(sgm->dev, "get charge current error!\n");
		return ret;
	}

	val = FIELD_GET(SGM4154X_ICHRG_CUR_MASK, reg);

	return val * SGM4154X_ICHRG_I_STEP_UA;
}

static int sgm4154x_set_chrg_volt(struct sgm4154x_device *sgm, int chrg_volt)
{
	unsigned int ft = 0;
	int reg_val;
	int ret;

	/*
	 * Note that the value of 0x01111 represents a "special value"
	 * corresponding to 4352000uV instead of the expected 4336000uV,
	 * per the datasheet. All other values are as expected. So not
	 * only do we need to clamp between max and min values, but
	 * also clamp anything below 4352000uv to 4304000uv to prevent
	 * overcharging.
	 */
	chrg_volt = clamp(chrg_volt, SGM4154X_VREG_V_MIN_UV, sgm->init_data.max_vreg);
	if (chrg_volt < 4352000)
		chrg_volt = clamp(chrg_volt, SGM4154X_VREG_V_MIN_UV, 4304000);
	reg_val = (chrg_volt - SGM4154X_VREG_V_MIN_UV) / SGM4154X_VREG_V_STEP_UV;

	/*
	 * As in Motorola's driver, the voltages its phones charge to are fine
	 * tuned: the next value, 16 or 8 mV lower. Others are rounded down.
	 */
	switch (chrg_volt) {
	case 4512000:
	case 4480000:
	case 4450000:
		reg_val++;
		ft = SGM4154X_VREG_FT_DN_16MV;
		break;
	case 4200000:
		reg_val++;
		ft = SGM4154X_VREG_FT_DN_8MV;
		break;
	}

	/* By way of the lowest fine tuning, so that no step overshoots */
	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_F,
				 SGM4154X_VREG_FT_MASK,
				 FIELD_PREP(SGM4154X_VREG_FT_MASK,
					    SGM4154X_VREG_FT_DN_16MV));
	if (!ret)
		ret = regmap_update_bits(sgm->regmap,
					 SGM4154X_CHRG_CTRL_4,
					 SGM4154X_VREG_V_MASK,
					 FIELD_PREP(SGM4154X_VREG_V_MASK,
						    reg_val));
	if (!ret)
		ret = regmap_update_bits(sgm->regmap,
					 SGM4154X_CHRG_CTRL_F,
					 SGM4154X_VREG_FT_MASK,
					 FIELD_PREP(SGM4154X_VREG_FT_MASK, ft));
	if (ret)
		dev_err(sgm->dev, "set charge voltage error!\n");

	return ret;
}

static int sgm4154x_get_chrg_volt(struct sgm4154x_device *sgm)
{
	u32 reg, ft;
	int ret, val;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_4, &reg);
	if (!ret)
		ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_F, &ft);
	if (ret) {
		dev_err(sgm->dev, "get charge voltage error!\n");
		return ret;
	}

	val = FIELD_GET(SGM4154X_VREG_V_MASK, reg);
	ft = FIELD_GET(SGM4154X_VREG_FT_MASK, ft);

	/*
	 * 0x01111 is a special value meaning 4352000uV, all other
	 * values are as expected based on the offset and step values.
	 */
	if (val == 0x0f)
		return 4352000 + sgm4154x_vreg_ft_uv[ft];

	return val * SGM4154X_VREG_V_STEP_UV + SGM4154X_VREG_V_MIN_UV +
	       sgm4154x_vreg_ft_uv[ft];
}

static int sgm4154x_set_input_volt_lim(struct sgm4154x_device *sgm,
				       unsigned int vindpm)
{
	enum SGM4154X_VINDPM_OS os_val;
	unsigned int offset;
	u8 reg_val;
	int ret;


	if (vindpm < SGM4154X_VINDPM_V_MIN_UV ||
	    vindpm > SGM4154X_VINDPM_V_MAX_UV) {
		dev_err(sgm->dev, "input voltage limit %u outside range\n", vindpm);
		return -EINVAL;
	}

	/*
	 * Supported ranges per the datasheet are as follows:
	 * 3.9v - 5.4v with a 3.9v offset
	 * 5.9v - 7.4v with a 5.9v offset
	 * 7.5v - 9.0v with a 7.5v offset
	 * 10.5v - 12.0v with a 10.5v offset
	 * Step size is a constant 100mv
	 */
	if (vindpm < 5900000) {
		offset = 3900000;
		vindpm = clamp(vindpm, offset, 5400000);
		os_val = VINDPM_OS_3900MV;
	} else if (vindpm < 7500000) {
		offset = 5900000;
		vindpm = clamp(vindpm, offset, 7400000);
		os_val = VINDPM_OS_5900MV;
	} else if (vindpm < 10500000) {
		offset = 7500000;
		vindpm = clamp(vindpm, offset, 9000000);
		os_val = VINDPM_OS_7500MV;
	} else {
		offset = 10500000;
		vindpm = clamp(vindpm, offset, 12000000);
		os_val = VINDPM_OS_10500MV;
	}

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_F,
				 SGM4154X_VINDPM_OS_MASK,
				 os_val);
	if (ret) {
		dev_err(sgm->dev, "set vin dpm error!\n");
		return ret;
	}

	reg_val = (vindpm - offset) / SGM4154X_VINDPM_STEP_UV;

	ret = regmap_update_bits(sgm->regmap, SGM4154X_CHRG_CTRL_6,
				 SGM4154X_VINDPM_V_MASK, reg_val);
	if (ret)
		dev_err(sgm->dev, "input voltage error!\n");

	return ret;
}

static int sgm4154x_set_input_curr_lim(struct sgm4154x_device *sgm, int iindpm)
{
	int reg_val;
	int ret;

	if (iindpm < SGM4154X_IINDPM_I_MIN_UA)
		return -EINVAL;

	/*
	 * Protect against a timing-issue edge case if a sysfs write occurs in the middle
	 * of a probe (very unlikely).
	 */
	if (sgm->init_data.ilim < SGM4154X_IINDPM_I_MIN_UA)
		return -EINVAL;

	/*
	 * Per the datasheet, values between 100000uA and 3100000uA work
	 * as expected with the register defined as having a step of
	 * 100000 and a min/max of 100000 (0x00) through 3100000 (0x1e).
	 * The register value of 0x1f however corresponds to 3800000uA not
	 * 3200000uA as one would expect.
	 */
	if ((iindpm > SGM4154X_IINDPM_I_MAX_UA) || (iindpm > sgm->init_data.ilim))
		iindpm = min(SGM4154X_IINDPM_I_MAX_UA, sgm->init_data.ilim);

	if (iindpm > 3100000 && iindpm < SGM4154X_IINDPM_I_MAX_UA)
		iindpm = 3100000;

	if (iindpm == SGM4154X_IINDPM_I_MAX_UA)
		reg_val = 0x1f;
	else
		reg_val = (iindpm - SGM4154X_IINDPM_I_MIN_UA) / SGM4154X_IINDPM_STEP_UA;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_0,
				 SGM4154X_IINDPM_I_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set input current limit error!\n");

	return ret;
}

static int sgm4154x_get_input_curr_lim(struct sgm4154x_device *sgm)
{
	int ret;
	int ilim;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_0, &ilim);
	if (ret) {
		dev_err(sgm->dev, "get input current limit error!\n");
		return ret;
	}

	ilim &= SGM4154X_IINDPM_I_MASK;

	/* Max value is not 3200000uA as expected but is 3800000uA */
	if (ilim == SGM4154X_IINDPM_I_MASK)
		return SGM4154X_IINDPM_I_MAX_UA;

	ilim = ilim * SGM4154X_IINDPM_STEP_UA + SGM4154X_IINDPM_I_MIN_UA;

	return ilim;
}

static int sgm4154x_watchdog_timer_reset(struct sgm4154x_device *sgm)
{
	int ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_1,
				 SGM4154X_WDT_RST,
				 SGM4154X_WDT_RST);

	if (ret)
		dev_err(sgm->dev, "set watchdog timer error!\n");

	return ret;
}

static int sgm4154x_set_watchdog_timer(struct sgm4154x_device *sgm, u8 time)
{
	int ret;

	if (time > SGM4154X_WDT_TIMER_160S)
		return -EINVAL;

	time = FIELD_PREP(SGM4154X_WDT_TIMER_MASK, time);
	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_5,
				 SGM4154X_WDT_TIMER_MASK,
				 time);

	if (ret) {
		dev_err(sgm->dev, "set watchdog timer error!\n");
		return ret;
	}

	if (time) {
		if (!sgm->watchdog_enable)
			queue_delayed_work(sgm->sgm_monitor_wq,
					   &sgm->sgm_delay_work,
					   msecs_to_jiffies(1000 * 5));
		sgm->watchdog_enable = true;
	} else {
		sgm->watchdog_enable = false;
		sgm4154x_watchdog_timer_reset(sgm);
	}

	return ret;
}

static int sgm4154x_enable_charger(struct sgm4154x_device *sgm)
{
	int ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_1,
				 SGM4154X_CHRG_EN,
				 SGM4154X_CHRG_EN);
	if (ret) {
		dev_err(sgm->dev, "enable charger error!\n");
		return ret;
	}

	gpiod_set_value_cansleep(sgm->ce_gpio, 1);

	return 0;
}

static int sgm4154x_disable_charger(struct sgm4154x_device *sgm)
{
	int ret;

	gpiod_set_value_cansleep(sgm->ce_gpio, 0);

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_1,
				 SGM4154X_CHRG_EN,
				 0);
	if (ret)
		dev_err(sgm->dev, "disable charger error!\n");

	return ret;
}

static int sgm4154x_set_vac_ovp(struct sgm4154x_device *sgm)
{
	int reg_val;
	int ret;

	reg_val = SGM4154X_OVP_DEFAULT & SGM4154X_VAC_OVP_MASK;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_6,
				 SGM4154X_VAC_OVP_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set vac ovp error!\n");

	return ret;
}

static int sgm4154x_set_recharge_volt_ua(struct sgm4154x_device *sgm, int recharge_volt)
{
	int reg_val;
	int ret;

	reg_val = (recharge_volt - SGM4154X_VRECHRG_OFFSET_UV) / SGM4154X_VRECHRG_STEP_UV;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_4,
				 SGM4154X_VRECHARGE,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set recharger error!\n");

	return ret;
}

static int sgm4154x_get_state(struct sgm4154x_device *sgm,
			      struct sgm4154x_state *state)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_STAT, &reg);
	if (ret) {
		dev_err(sgm->dev, "read SGM4154X_CHRG_STAT fail\n");
		return ret;
	}
	state->chrg_type = reg & SGM4154X_VBUS_STAT_MASK;
	state->chrg_stat = reg & SGM4154X_CHG_STAT_MASK;
	state->online = !!(reg & SGM4154X_PG_STAT);
	state->therm_stat = !!(reg & SGM4154X_THERM_STAT);
	state->vsys_stat = !!(reg & SGM4154X_VSYS_STAT);

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_FAULT, &reg);
	if (ret) {
		dev_err(sgm->dev, "read SGM4154X_CHRG_FAULT fail\n");
		return ret;
	}
	state->chrg_fault = reg;
	state->ntc_fault = reg & SGM4154X_TEMP_MASK;
	state->health = state->ntc_fault;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_A, &reg);
	if (ret) {
		dev_err(sgm->dev, "read SGM4154X_CHRG_CTRL_A fail\n");
		return ret;
	}
	state->vbus_gd = !!(reg & SGM4154X_VBUS_GOOD);

	return ret;
}

/* What hw_init() programs, with these charge limits, but the input current */
static int sgm4154x_set_up(struct sgm4154x_device *sgm, int ichg, int vreg)
{
	int ret;

	ret = sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_DISABLE);
	if (ret)
		return ret;

	ret = sgm4154x_set_prechrg_curr(sgm, sgm->init_data.iprechg);
	if (ret)
		return ret;

	ret = sgm4154x_set_chrg_volt(sgm, vreg);
	if (ret)
		return ret;

	ret = sgm4154x_set_term_curr(sgm, sgm->init_data.iterm);
	if (ret)
		return ret;

	ret = sgm4154x_set_ichrg_curr(sgm, ichg);
	if (ret)
		return ret;

	ret = sgm4154x_set_input_volt_lim(sgm, sgm->init_data.vlim);
	if (ret)
		return ret;

	ret = sgm4154x_set_vac_ovp(sgm);
	if (ret)
		return ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_D,
				 SGM4154X_JEITA_EN,
				 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_A,
				 SGM4154X_IINDPM_INT_MASK,
				 SGM4154X_IINDPM_INT_MASK);
	if (ret)
		return ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_A,
				 SGM4154X_VINDPM_INT_MASK,
				 SGM4154X_VINDPM_INT_MASK);
	if (ret)
		return ret;

	/*
	 * Recharge microvolt set to 200000 by BSP driver instead of hardware
	 * default value of 100000.
	 */
	ret = sgm4154x_set_recharge_volt_ua(sgm, 200000);

	return ret;
}

/*
 * Motorola's charging policy, from drivers/power/mmi_charger/mmi_charger.c and
 * drivers/power/mmi_discrete_charger/mmi_discrete_charger_core.c, without what
 * its phones with this charger do not use: fast charging profiles for more
 * than 25 W, demo mode, and the factory's charging limit.
 */
static const char * const stepchg_str[] = {
	[STEP_MAX]		= "MAX",
	[STEP_NORM]		= "NORMAL",
	[STEP_FULL]		= "FULL",
	[STEP_FLOAT]		= "FLOAT",
	[STEP_STOP]		= "STOP",
	[STEP_NONE]		= "NONE",
};

static bool mmi_discrete_has_current_tapered(struct mmi_charger *chg,
					     int taper_ma)
{
	bool change_state = false;
	int allowed_fcc, target_ma;
	int batt_ma;

	allowed_fcc = chg->fcc_ma;

	if (allowed_fcc >= taper_ma)
		target_ma = taper_ma;
	else
		target_ma = allowed_fcc - TAPER_DROP_MA;

	batt_ma = chg->batt_ma;
	if (batt_ma < 0) {
		batt_ma *= -1;
		if (batt_ma <= target_ma) {
			if (chg->chrg_taper_cnt >= TAPER_COUNT) {
				change_state = true;
				chg->chrg_taper_cnt = 0;
			} else {
				chg->chrg_taper_cnt++;
			}
		} else {
			chg->chrg_taper_cnt = 0;
		}
	} else {
		if (chg->chrg_taper_cnt >= TAPER_COUNT) {
			change_state = true;
			chg->chrg_taper_cnt = 0;
		} else {
			chg->chrg_taper_cnt++;
		}
	}

	return change_state;
}

static bool mmi_discrete_charge_halted(struct sgm4154x_device *sgm)
{
	return sgm->seen.chrg_stat == SGM4154X_NOT_CHRGING ||
	       sgm->seen.chrg_stat == SGM4154X_TERM_CHRG;
}

static int mmi_find_colder_temp_zone(int pres_zone, int vbat,
				     struct mmi_temp_zone *zones,
				     int num_zones)
{
	int i;
	int colder_zone;
	int target_zone;

	if (pres_zone == ZONE_HOT) {
		colder_zone = num_zones - 1;
	} else if (pres_zone == ZONE_COLD ||
		   zones[pres_zone].temp_c == zones[ZONE_FIRST].temp_c) {
		return ZONE_COLD;
	} else {
		for (i = pres_zone - 1; i >= ZONE_FIRST; i--) {
			if (zones[pres_zone].temp_c > zones[i].temp_c) {
				colder_zone = i;
				break;
			}
		}
		if (i < 0)
			return ZONE_COLD;
	}

	target_zone = colder_zone;
	for (i = ZONE_FIRST; i < colder_zone; i++) {
		if (zones[colder_zone].temp_c == zones[i].temp_c) {
			target_zone = i;
			if (vbat < zones[i].norm_mv)
				break;
		}
	}

	return target_zone;
}

static int mmi_find_hotter_temp_zone(int pres_zone, int vbat,
				     struct mmi_temp_zone *zones,
				     int num_zones)
{
	int i;
	int hotter_zone;
	int target_zone;

	if (pres_zone == ZONE_COLD) {
		hotter_zone = ZONE_FIRST;
	} else if (pres_zone == ZONE_HOT ||
		   zones[pres_zone].temp_c == zones[num_zones - 1].temp_c) {
		return ZONE_HOT;
	} else {
		for (i = pres_zone + 1; i < num_zones; i++) {
			if (zones[pres_zone].temp_c < zones[i].temp_c) {
				hotter_zone = i;
				break;
			}
		}
		if (i >= num_zones)
			return ZONE_HOT;
	}

	target_zone = hotter_zone;
	for (i = hotter_zone; i < num_zones; i++) {
		if (zones[hotter_zone].temp_c == zones[i].temp_c) {
			target_zone = i;
			if (vbat < zones[i].norm_mv)
				break;
		}
	}

	return target_zone;
}

static int mmi_refresh_temp_zone(int pres_zone, int vbat,
				 struct mmi_temp_zone *zones,
				 int num_zones)
{
	int i;
	int target_zone;

	if (pres_zone == ZONE_COLD || pres_zone == ZONE_HOT)
		return pres_zone;

	target_zone = pres_zone;
	for (i = ZONE_FIRST; i < num_zones; i++) {
		if (zones[pres_zone].temp_c == zones[i].temp_c) {
			target_zone = i;
			if (vbat < zones[i].norm_mv)
				break;
		}
	}

	return target_zone;
}

static void mmi_get_temp_zone(struct mmi_charger *charger)
{
	int i;
	int temp_c;
	int vbat_mv;
	int max_temp;
	int prev_zone, num_zones;
	int hotter_zone, colder_zone;
	struct mmi_temp_zone *zones;
	int hotter_t, hotter_fcc;
	int colder_t, colder_fcc;

	temp_c = charger->batt_temp;
	vbat_mv = charger->batt_mv;
	prev_zone = charger->pres_temp_zone;
	num_zones = charger->num_temp_zones;
	zones = charger->temp_zones;
	max_temp = zones[num_zones - 1].temp_c;

	if (prev_zone == ZONE_NONE) {
		for (i = num_zones - 1; i >= 0; i--) {
			if (temp_c >= zones[i].temp_c) {
				charger->pres_temp_zone =
					mmi_find_hotter_temp_zone(i, vbat_mv,
								  zones,
								  num_zones);
				goto exit;
			}
		}
		if (temp_c < MIN_TEMP_C)
			charger->pres_temp_zone = ZONE_COLD;
		else
			charger->pres_temp_zone =
				mmi_find_hotter_temp_zone(ZONE_COLD, vbat_mv,
							  zones, num_zones);
		goto exit;
	}

	if (prev_zone == ZONE_COLD) {
		if (temp_c >= MIN_TEMP_C + HYSTERESIS_DEGC)
			charger->pres_temp_zone =
				mmi_find_hotter_temp_zone(prev_zone, vbat_mv,
							  zones, num_zones);
	} else if (prev_zone == ZONE_HOT) {
		if (temp_c <= max_temp - HYSTERESIS_DEGC)
			charger->pres_temp_zone =
				mmi_find_colder_temp_zone(prev_zone, vbat_mv,
							  zones, num_zones);
	} else {
		hotter_zone = mmi_find_hotter_temp_zone(prev_zone, vbat_mv,
							zones, num_zones);
		colder_zone = mmi_find_colder_temp_zone(prev_zone, vbat_mv,
							zones, num_zones);
		if (hotter_zone == ZONE_HOT) {
			hotter_fcc = 0;
			hotter_t = zones[prev_zone].temp_c;
		} else {
			hotter_fcc = zones[hotter_zone].fcc_max_ma;
			hotter_t = zones[prev_zone].temp_c;
		}

		if (colder_zone == ZONE_COLD) {
			colder_fcc = 0;
			colder_t = MIN_TEMP_C;
		} else {
			colder_fcc = zones[colder_zone].fcc_max_ma;
			colder_t = zones[colder_zone].temp_c;
		}

		if (zones[prev_zone].fcc_max_ma < hotter_fcc)
			hotter_t += HYSTERESIS_DEGC;

		if (zones[prev_zone].fcc_max_ma < colder_fcc)
			colder_t -= HYSTERESIS_DEGC;

		if (temp_c < MIN_TEMP_C)
			charger->pres_temp_zone = ZONE_COLD;
		else if (temp_c >= max_temp)
			charger->pres_temp_zone = ZONE_HOT;
		else if (temp_c >= hotter_t)
			charger->pres_temp_zone = hotter_zone;
		else if (temp_c < colder_t)
			charger->pres_temp_zone = colder_zone;
		else
			charger->pres_temp_zone =
				mmi_refresh_temp_zone(prev_zone, vbat_mv,
						      zones, num_zones);
	}

exit:
	if (charger->pres_temp_zone == ZONE_COLD ||
	    charger->pres_temp_zone == ZONE_HOT)
		charger->temp_zone = NULL;
	else
		charger->temp_zone = &zones[charger->pres_temp_zone];
}

static void mmi_reset_charger_configure(struct mmi_charger *charger)
{
	charger->target_fv = charger->max_fv_mv;
	charger->target_fcc = -EINVAL;
	charger->taper_kickoff = false;
	charger->charging_reset = false;
	charger->full_charged = false;
}

static void mmi_update_charger_status(struct sgm4154x_device *sgm,
				      struct mmi_charger *status)
{
	int stop_recharge_hyst;
	int batt_mv = status->batt_mv;
	int max_fv_mv = status->max_fv_mv;
	int norm_mv = 0, fcc_norm_ma = 0;

	mmi_get_temp_zone(status);
	if (status->temp_zone) {
		norm_mv = status->temp_zone->norm_mv;
		fcc_norm_ma = status->temp_zone->fcc_norm_ma;
	}

	if (!sgm->seen.online) {
		status->pres_chrg_step = STEP_NONE;
	} else if (status->pres_temp_zone == ZONE_HOT ||
		   status->pres_temp_zone == ZONE_COLD) {
		status->pres_chrg_step = STEP_STOP;
	} else if (status->pres_chrg_step == STEP_NONE) {
		if (norm_mv && (batt_mv + HYST_STEP_MV) >= norm_mv) {
			if (fcc_norm_ma)
				status->pres_chrg_step = STEP_NORM;
			else
				status->pres_chrg_step = STEP_STOP;
		} else {
			status->pres_chrg_step = STEP_MAX;
		}
	} else if (status->pres_chrg_step == STEP_STOP) {
		if (status->batt_temp > COOL_TEMP)
			stop_recharge_hyst = 2 * HYST_STEP_MV;
		else
			stop_recharge_hyst = 5 * HYST_STEP_MV;
		if (norm_mv && (batt_mv + stop_recharge_hyst) >= norm_mv) {
			if (fcc_norm_ma)
				status->pres_chrg_step = STEP_NORM;
			else
				status->pres_chrg_step = STEP_STOP;
		} else {
			status->pres_chrg_step = STEP_MAX;
		}
	} else if (status->pres_chrg_step == STEP_MAX) {
		if (!norm_mv) {
			/* No Step in this Zone */
			status->taper_kickoff = true;
			if ((batt_mv + HYST_STEP_MV) >= max_fv_mv)
				status->pres_chrg_step = STEP_NORM;
			else
				status->pres_chrg_step = STEP_MAX;
		} else if ((batt_mv + HYST_STEP_MV) < norm_mv) {
			status->taper_kickoff = true;
			status->pres_chrg_step = STEP_MAX;
		} else if (!fcc_norm_ma) {
			status->pres_chrg_step = STEP_FLOAT;
		} else if (mmi_discrete_has_current_tapered(status, fcc_norm_ma)) {
			status->taper_kickoff = true;
			if (mmi_discrete_charge_halted(sgm)) {
				status->charging_reset = true;
				dev_warn_ratelimited(sgm->dev,
						     "Charge Halt..Toggle\n");
			}
			status->pres_chrg_step = STEP_NORM;
		}
	} else if (status->pres_chrg_step == STEP_NORM) {
		if (!fcc_norm_ma) {
			status->pres_chrg_step = STEP_FLOAT;
		} else if (status->batt_soc < 100 ||
			   (batt_mv + HYST_STEP_MV) < max_fv_mv) {
			status->taper_kickoff = true;
			status->pres_chrg_step = STEP_NORM;
		} else if (mmi_discrete_has_current_tapered(status,
							    status->chrg_iterm)) {
			status->pres_chrg_step = STEP_FULL;
		}
	} else if (status->pres_chrg_step == STEP_FULL) {
		/* CONFIG_MMI_RECHARGER_HAWAO_MODE */
		if (status->batt_soc <= 98 || batt_mv < (max_fv_mv - 100 * 2)) {
			status->taper_kickoff = true;
			status->pres_chrg_step = STEP_NORM;
		}
	} else if (status->pres_chrg_step == STEP_FLOAT) {
		if (fcc_norm_ma || (batt_mv + HYST_STEP_MV) < norm_mv)
			status->pres_chrg_step = STEP_MAX;
		else if (mmi_discrete_has_current_tapered(status,
							  status->chrg_iterm))
			status->pres_chrg_step = STEP_STOP;
	}
}

static void mmi_configure_charger(struct mmi_charger *status)
{
	switch (status->pres_chrg_step) {
	case STEP_FLOAT:
	case STEP_MAX:
		if (!status->temp_zone || !status->temp_zone->norm_mv)
			status->target_fv = status->max_fv_mv;
		else
			status->target_fv = status->temp_zone->norm_mv;
		if (!status->temp_zone)
			status->target_fcc = status->max_fcc_ma;
		else
			status->target_fcc = status->temp_zone->fcc_max_ma;
		break;
	case STEP_FULL:
		status->target_fv = status->max_fv_mv;
		status->target_fcc = -EINVAL;
		status->full_charged = true;
		break;
	case STEP_NORM:
		status->target_fv = status->max_fv_mv;
		if (!status->temp_zone)
			status->target_fcc = status->max_fcc_ma;
		else
			status->target_fcc = status->temp_zone->fcc_norm_ma;
		break;
	case STEP_STOP:
		status->target_fv = status->max_fv_mv;
		status->target_fcc = -EINVAL;
		break;
	case STEP_NONE:
	default:
		status->target_fv = status->max_fv_mv;
		if (!status->temp_zone)
			status->target_fcc = status->max_fcc_ma;
		else
			status->target_fcc = status->temp_zone->fcc_norm_ma;
		break;
	}

	status->target_fcc = min(status->target_fcc, status->max_fcc_ma);
}

static void sgm4154x_kick(struct sgm4154x_device *sgm)
{
	lockdep_assert_held(&sgm->lock);

	if (sgm->ready && !sgm->quiesced)
		mod_delayed_work(system_freezable_power_efficient_wq,
				 &sgm->update_work, 0);
}

/*
 * Pick the input current limit from the adapter type, like Motorola's charger
 * policy: a Type-C source advertising 1.5 A or 3 A wins; otherwise BC1.2:
 * SDP 500 mA, CDP 1.5 A, DCP 2 A. SDP, unknown and non-standard results get
 * one detection rerun first. Adapters that still are unknown or non-standard
 * ("float" chargers) get 500 mA: there may be a USB host behind them.
 *
 * Other than in Motorola's policy, what was an SDP once stays one until it is
 * disconnected: another result is not certain then, and a PC should not be
 * asked for more than it offers. A wall charger mistaken for one charges
 * slowly until it is connected again.
 *
 * Returns true while the detection is running.
 */
static bool sgm4154x_update_input_current(struct sgm4154x_device *sgm)
{
	u8 vbus_stat = sgm->seen.chrg_type;
	union power_supply_propval val;
	int ilim, typec_ua = 0;
	bool rerun = sgm->detect_boot;
	unsigned int ctrl;

	switch (vbus_stat) {
	case SGM4154X_NO_INPUT:
	case SGM4154X_OTG_MODE:
		/* Connected, and about to have a type (again) */
		if (sgm->seen.online && sgm->detect_rerun &&
		    !sgm->detect_done &&
		    time_before(jiffies, sgm->detect_timeout))
			return true;
		if (!sgm->seen.online)
			sgm->detect_boot = false;
		sgm->detect_rerun = false;
		sgm->sdp_seen = false;
		/* Until the next adapter's type is known */
		sgm4154x_set_input_curr_lim(sgm, SGM4154X_NO_INPUT_CURRENT_UA);
		return false;
	case SGM4154X_USB_SDP:
		sgm->sdp_seen = true;
		fallthrough;
	case SGM4154X_UNKNOWN:
	case SGM4154X_NON_STANDARD:
		rerun = true;
		break;
	default:
		/* Final, except for what the bootloader may have detected */
		break;
	}

	if (rerun && !sgm->detect_rerun) {
		sgm->detect_boot = false;
		sgm->detect_rerun = true;
		sgm->detect_done = false;
		sgm->detect_timeout = jiffies +
				msecs_to_jiffies(SGM4154X_DETECT_TIMEOUT_MS);
		if (!regmap_update_bits(sgm->regmap, SGM4154X_CHRG_CTRL_7,
					SGM4154X_IINDET_EN, SGM4154X_IINDET_EN))
			return true;
	}

	/* The chip sets its own limit when the detection ends: wait for it */
	if (sgm->detect_rerun && !sgm->detect_done) {
		sgm->detect_done = !time_before(jiffies, sgm->detect_timeout);
		if (!sgm->detect_done) {
			if (!regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_7,
					 &ctrl) &&
			    !(ctrl & SGM4154X_IINDET_EN))
				sgm->detect_done = true;
			/* The type may have been read before the end */
			return true;
		}
	}

	if (!power_supply_get_property_from_supplier(sgm->charger,
						     POWER_SUPPLY_PROP_CURRENT_MAX,
						     &val))
		typec_ua = val.intval;

	if (typec_ua >= SGM4154X_TYPEC_MEDIUM_UA)
		ilim = typec_ua;
	else if (sgm->sdp_seen)
		ilim = SGM4154X_SDP_CURRENT_UA;
	else if (vbus_stat == SGM4154X_USB_CDP)
		ilim = SGM4154X_CDP_CURRENT_UA;
	else if (vbus_stat == SGM4154X_USB_DCP)
		ilim = SGM4154X_DCP_CURRENT_UA;
	else
		ilim = SGM4154X_SDP_CURRENT_UA;
	ilim = min(ilim, sgm->user_ilim);

	dev_dbg(sgm->dev, "vbus_stat 0x%02x, Type-C %d uA: input limit %d uA\n",
		vbus_stat, typec_ua, ilim);
	sgm4154x_set_input_curr_lim(sgm, ilim);

	return false;
}

static const unsigned int sgm4154x_extcon_cable[] = {
	EXTCON_USB,
	EXTCON_USB_HOST,	/* never set, users expect it along with USB */
	EXTCON_NONE,
};

/*
 * USB pulls up D+, which the adapter detection does not work with: a PC is
 * detected as a CDP then, and a DCP as unknown. As with Motorola's
 * rt_pd_manager, USB starts when it ended with a type that can have a USB
 * host, and stops when the adapter is disconnected.
 */
static void sgm4154x_update_usb(struct sgm4154x_device *sgm, bool detecting)
{
	bool usb = sgm->usb_started;

	if (!sgm->edev)
		return;

	if (!sgm->seen.online) {
		usb = false;
	} else if (!detecting) {
		switch (sgm->seen.chrg_type) {
		case SGM4154X_USB_SDP:
		case SGM4154X_USB_CDP:
		case SGM4154X_UNKNOWN:
		case SGM4154X_NON_STANDARD:
			usb = true;
			break;
		default:
			break;
		}
	}

	if (usb == sgm->usb_started)
		return;

	if (!extcon_set_state_sync(sgm->edev, EXTCON_USB, usb))
		sgm->usb_started = usb;
}

struct sgm4154x_battery_info {
	struct fwnode_handle *battery;
	int ret;
	int voltage;
	int current_now;
	int capacity;
	int temp;
};

/* The fuel gauge: the battery supply that monitors the same battery node */
static int sgm4154x_read_gauge(struct power_supply *psy, void *data)
{
	struct sgm4154x_battery_info *info = data;
	union power_supply_propval val;
	struct fwnode_handle *fwnode;
	bool match;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;

	fwnode = fwnode_find_reference(dev_fwnode(&psy->dev),
				       "monitored-battery", 0);
	if (IS_ERR(fwnode))
		return 0;
	match = fwnode == info->battery;
	fwnode_handle_put(fwnode);
	if (!match)
		return 0;

	info->ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
	if (info->ret)
		return 1;
	info->temp = val.intval;

	info->ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					      &val);
	if (info->ret)
		return 1;
	info->voltage = val.intval;

	info->ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_NOW,
					      &val);
	if (info->ret)
		return 1;
	info->current_now = val.intval;

	info->ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY,
					      &val);
	if (!info->ret)
		info->capacity = val.intval;

	return 1;
}

/*
 * Nothing about the gauge is kept between two readings: it may be probed later
 * than the charger, or go away.
 */
static int sgm4154x_read_battery(struct sgm4154x_device *sgm)
{
	struct sgm4154x_battery_info info = {
		.battery = sgm->battery,
		.ret = -ENODEV,
	};
	struct mmi_charger *mmi = &sgm->mmi;

	power_supply_for_each_psy(&info, sgm4154x_read_gauge);
	if (info.ret)
		return info.ret;

	mmi->batt_mv = info.voltage / 1000;
	mmi->batt_ma = -info.current_now / 1000;
	mmi->batt_soc = info.capacity;
	mmi->batt_temp = info.temp / 10;
	if (info.temp <= MIN_TEMP_C * 10)
		mmi->batt_temp = MIN_TEMP_C - 1;

	return 0;
}

/* Until the next good reading the temperature counts as unknown: no charging */
static void sgm4154x_forget_temp(struct sgm4154x_device *sgm)
{
	sgm->failures = SGM4154X_MAX_FAILURES;
}

/*
 * One more round without a temperature. A single one may be just a glitch on
 * the bus; returns true when it has become too many.
 */
static bool sgm4154x_count_failure(struct sgm4154x_device *sgm)
{
	if (sgm->failures < SGM4154X_MAX_FAILURES)
		sgm->failures++;
	if (sgm->failures < SGM4154X_MAX_FAILURES)
		return false;

	sgm4154x_forget_temp(sgm);

	return true;
}

static bool sgm4154x_battery_known(struct sgm4154x_device *sgm)
{
	return sgm->failures < SGM4154X_MAX_FAILURES;
}

/* Returns true if it became known or unknown how the battery is */
static bool sgm4154x_update_battery(struct sgm4154x_device *sgm)
{
	bool was_known = sgm4154x_battery_known(sgm);
	int ret;

	ret = sgm4154x_read_battery(sgm);
	if (!ret) {
		sgm->failures = 0;
		return !was_known;
	}

	if (!sgm4154x_count_failure(sgm) || !was_known)
		return false;
	if (sgm->seen.online)
		dev_warn_ratelimited(sgm->dev,
				     "no battery temperature (%d): charging stopped\n",
				     ret);
	return true;
}

/*
 * As Motorola's mmi_charger_heartbeat_work(). Returns true if there is
 * something new for userspace.
 */
static bool sgm4154x_update_policy(struct sgm4154x_device *sgm)
{
	struct mmi_charger *mmi = &sgm->mmi;
	enum mmi_chrg_step old_step = mmi->pres_chrg_step;
	int old_zone = mmi->pres_temp_zone;

	mmi_reset_charger_configure(mmi);
	mmi_update_charger_status(sgm, mmi);
	mmi_configure_charger(mmi);

	if (mmi->taper_kickoff)
		mmi->chrg_taper_cnt = 0;

	/* The zone follows the temperature by one zone in each round only */
	if (mmi->batt_temp < MIN_TEMP_C ||
	    mmi->batt_temp >= mmi->temp_zones[mmi->num_temp_zones - 1].temp_c)
		mmi->target_fcc = -EINVAL;

	if (mmi->pres_chrg_step == old_step && mmi->pres_temp_zone == old_zone)
		return false;

	dev_info_ratelimited(sgm->dev,
			     "battery at %d degC, %d mV, %d%%: zone %d, step %s\n",
			     mmi->batt_temp, mmi->batt_mv, mmi->batt_soc,
			     mmi->pres_temp_zone,
			     stepchg_str[mmi->pres_chrg_step]);

	return true;
}

/* The chip setup with the policy's limits, but the input current limit */
static int sgm4154x_program(struct sgm4154x_device *sgm)
{
	struct mmi_charger *mmi = &sgm->mmi;
	int ichg, vreg, ret;

	ichg = min3(sgm->init_data.max_ichg, sgm->user_ichg,
		    max(mmi->target_fcc, 0) * 1000);
	vreg = min3(sgm->init_data.max_vreg, sgm->user_vreg,
		    mmi->target_fv * 1000);
	mmi->fcc_ma = ichg / 1000;

	/* All of it: the chip may have been reset since */
	ret = sgm4154x_set_up(sgm, ichg, vreg);
	if (ret)
		return ret;

	/* Stop when full, and after too long: both are on by default */
	return regmap_update_bits(sgm->regmap, SGM4154X_CHRG_CTRL_5,
				  SGM4154X_TERM_EN | SGM4154X_EN_TIMER,
				  SGM4154X_TERM_EN | SGM4154X_EN_TIMER);
}

static int sgm4154x_try_stop_charging(struct sgm4154x_device *sgm)
{
	unsigned int val;
	int ret;

	/* An expired watchdog would turn charging on */
	ret = regmap_update_bits(sgm->regmap, SGM4154X_CHRG_CTRL_5,
				 SGM4154X_WDT_TIMER_MASK, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(sgm->regmap, SGM4154X_CHRG_CTRL_1,
				 SGM4154X_CHRG_EN, 0);
	if (ret)
		return ret;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_1, &val);
	if (ret)
		return ret;

	return val & SGM4154X_CHRG_EN ? -EIO : 0;
}

/*
 * Turn charging off, and make sure of it. The charge enable pin comes first:
 * it works even when the registers cannot be reached.
 */
static int sgm4154x_stop_charging(struct sgm4154x_device *sgm)
{
	int i, ret;

	gpiod_set_value_cansleep(sgm->ce_gpio, 0);

	for (i = 0; i < SGM4154X_STOP_TRIES; i++) {
		ret = sgm4154x_try_stop_charging(sgm);
		if (!ret)
			break;
	}
	sgm->off_verified = !ret;
	if (ret)
		dev_err_ratelimited(sgm->dev, "failed to stop charging: %d\n",
				    ret);

	return ret;
}

static int sgm4154x_start_charging(struct sgm4154x_device *sgm)
{
	int ret;

	/* Limits first */
	ret = sgm4154x_program(sgm);
	if (ret)
		return ret;

	sgm->off_verified = false;

	return sgm4154x_enable_charger(sgm);
}

/* Charging is allowed only here, and only under these conditions */
static int sgm4154x_supervise(struct sgm4154x_device *sgm)
{
	struct mmi_charger *mmi = &sgm->mmi;
	int ret;

	if (sgm->seen.online && !sgm->user_disabled &&
	    sgm4154x_battery_known(sgm) && mmi->target_fcc > 0) {
		if (mmi->charging_reset && mmi->fcc_ma) {
			sgm4154x_stop_charging(sgm);
			msleep(50);
		}
		ret = sgm4154x_start_charging(sgm);
		if (!ret)
			return 0;
		dev_err_ratelimited(sgm->dev, "failed to set up charging: %d\n",
				    ret);
		sgm4154x_stop_charging(sgm);
		mmi->fcc_ma = 0;
		return ret;
	}

	mmi->fcc_ma = 0;

	return sgm4154x_stop_charging(sgm);
}

/* The charger can't be read: stop charging if it stays like that */
static void sgm4154x_status_failed(struct sgm4154x_device *sgm, int err)
{
	dev_err_ratelimited(sgm->dev, "failed to read the charger: %d\n", err);

	/* Perhaps a charger was plugged in: don't sleep over it */
	if (sgm->suspended)
		pm_wakeup_hard_event(sgm->dev);

	if (sgm4154x_count_failure(sgm))
		sgm4154x_stop_charging(sgm);

	mod_delayed_work(system_freezable_power_efficient_wq,
			 &sgm->update_work,
			 msecs_to_jiffies(SGM4154X_POLL_RETRY_MS));
}

/*
 * Charging goes on while the system sleeps, as the last update set it. With a
 * charger, this alarm wakes the system for the next update, as Motorola's
 * heartbeat alarm does: at the latest after SGM4154X_SLEEP_HEARTBEAT_MS, as
 * every update starts it again.
 */
static void sgm4154x_heartbeat_alarm(struct alarm *alarm, ktime_t now)
{
	struct sgm4154x_device *sgm = container_of(alarm,
						   struct sgm4154x_device,
						   heartbeat);

	/* Until the update has run */
	pm_stay_awake(sgm->dev);
	mod_delayed_work(system_freezable_power_efficient_wq,
			 &sgm->update_work, 0);
}

static void sgm4154x_update_alarm(struct sgm4154x_device *sgm)
{
	alarm_cancel(&sgm->heartbeat);
	if (sgm->seen.online)
		alarm_start_timer(&sgm->heartbeat,
				  ms_to_ktime(SGM4154X_SLEEP_HEARTBEAT_MS),
				  true);
}

/*
 * The wakeup source is held while the adapter is detected, and from the
 * heartbeat alarm to the update. Charging itself does not hold it.
 */
static void sgm4154x_update_wakeup(struct sgm4154x_device *sgm,
				   bool was_online)
{
	/* Abort a suspend that is under way: the adapter is detected first */
	if (sgm->seen.online && !was_online)
		pm_wakeup_hard_event(sgm->dev);

	if (sgm->detecting)
		pm_stay_awake(sgm->dev);
	else
		pm_relax(sgm->dev);
}

/*
 * Read the charger and the battery, and set up charging by the policy.
 * Returns true if there is something new for userspace.
 */
static bool sgm4154x_update(struct sgm4154x_device *sgm)
{
	bool was_online = sgm->seen.online;
	struct sgm4154x_state state = {};
	unsigned int delay_ms;
	bool changed;
	int ret = 0;

	lockdep_assert_held(&sgm->lock);

	if (!sgm->ready || sgm->quiesced)
		return false;

	ret = sgm4154x_get_state(sgm, &state);
	if (ret) {
		sgm4154x_status_failed(sgm, ret);
		return false;
	}

	changed = memcmp(&sgm->seen, &state, sizeof(state)) != 0;
	sgm->seen = state;

	/* Each plugging-in starts with a fresh temperature reading */
	if (state.online != was_online)
		sgm4154x_forget_temp(sgm);

	sgm->detecting = sgm4154x_update_input_current(sgm);

	if (!sgm->suspended) {
		changed |= sgm4154x_update_battery(sgm);
		if (sgm4154x_battery_known(sgm))
			changed |= sgm4154x_update_policy(sgm);
		ret = sgm4154x_supervise(sgm);
	} else if (!sgm4154x_battery_known(sgm)) {
		/* Plugged in or out during sleep: off until we are up */
		ret = sgm4154x_stop_charging(sgm);
	}

	if (sgm->detecting)
		delay_ms = SGM4154X_DETECT_POLL_MS;
	else if (ret || (state.online && sgm->failures))
		delay_ms = SGM4154X_POLL_RETRY_MS;
	else if (state.online && sgm->mmi.pres_chrg_step != STEP_FULL)
		delay_ms = SGM4154X_POLL_ONLINE_MS;
	else
		delay_ms = SGM4154X_POLL_OFFLINE_MS;

	sgm4154x_update_alarm(sgm);
	sgm4154x_update_wakeup(sgm, was_online);

	/* Charging does not wait for USB to be stopped */
	sgm4154x_update_usb(sgm, sgm->detecting);

	mod_delayed_work(system_freezable_power_efficient_wq, &sgm->update_work,
			 msecs_to_jiffies(delay_ms));

	return changed;
}

static void sgm4154x_refresh(struct sgm4154x_device *sgm)
{
	bool changed;

	scoped_guard(mutex, &sgm->lock)
		changed = sgm4154x_update(sgm);

	if (changed)
		power_supply_changed(sgm->charger);
}

static void sgm4154x_update_work(struct work_struct *work)
{
	sgm4154x_refresh(container_of(to_delayed_work(work),
				      struct sgm4154x_device, update_work));
}

/*
 * Under the policy, requests from userspace can only lower the limits or turn
 * charging off. They are kept and applied together with the battery's own.
 */
static int sgm4154x_set_supervised_property(struct sgm4154x_device *sgm,
					    enum power_supply_property prop,
					    const union power_supply_propval *val)
{
	if (val->intval < 0)
		return -EINVAL;

	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		sgm->user_disabled = !val->intval;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		sgm->user_ilim = val->intval;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		sgm->user_ichg = val->intval;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		sgm->user_vreg = val->intval;
		break;
	default:
		return -EINVAL;
	}

	sgm4154x_kick(sgm);

	return 0;
}

/* No more updates from here on, and no more charging */
static void sgm4154x_quiesce(void *data)
{
	struct sgm4154x_device *sgm = data;

	unregister_pm_notifier(&sgm->pm_nb);

	scoped_guard(mutex, &sgm->lock)
		sgm->quiesced = true;

	alarm_cancel(&sgm->heartbeat);
	cancel_delayed_work_sync(&sgm->update_work);

	guard(mutex)(&sgm->lock);
	sgm4154x_stop_charging(sgm);
	pm_relax(sgm->dev);
}

/*
 * With a charger, charging goes on during sleep as the last update set it, and
 * the heartbeat alarm wakes the system for the next update. Motorola's charger
 * driver does not let the system sleep with a charger at all: the chip cannot
 * watch the battery on its own, its TS pin is not on the battery, and its
 * watchdog would turn charging on with its defaults. Without a charger,
 * charging is turned off, so that one plugged in during sleep does not charge
 * until we are up again.
 */
static int sgm4154x_check_asleep(struct sgm4154x_device *sgm)
{
	struct sgm4154x_state state = {};
	int ret;

	ret = sgm4154x_get_state(sgm, &state);
	if (!ret && state.online) {
		if (sgm->detecting) {
			dev_dbg(sgm->dev, "detecting the adapter, not going to sleep\n");
			return -EBUSY;
		}
		if (!alarmtimer_get_rtcdev()) {
			dev_dbg(sgm->dev, "charging, and no RTC to wake up for it: not going to sleep\n");
			return -EBUSY;
		}
		return 0;
	}

	/* Not reachable, but charging is known to be off: can't do better */
	if (ret && sgm->off_verified)
		return 0;

	return sgm4154x_stop_charging(sgm);
}

/* Before anything gets frozen: a refused sleep shall not disturb anyone */
static int sgm4154x_pm_notify(struct notifier_block *nb, unsigned long action,
			      void *data)
{
	struct sgm4154x_device *sgm = container_of(nb, struct sgm4154x_device,
						   pm_nb);

	if (action != PM_SUSPEND_PREPARE && action != PM_HIBERNATION_PREPARE)
		return NOTIFY_DONE;

	guard(mutex)(&sgm->lock);

	/* No alarm wakes a hibernating system: not with a charger */
	if (action == PM_HIBERNATION_PREPARE && sgm->seen.online)
		return notifier_from_errno(-EBUSY);

	return notifier_from_errno(sgm4154x_check_asleep(sgm));
}

static void sgm4154x_put_battery(void *data)
{
	fwnode_handle_put(data);
}

/* The properties are named after those of Motorola's charger drivers */
static int mmi_get_charger_profile(struct sgm4154x_device *sgm)
{
	struct mmi_charger *mmi = &sgm->mmi;
	struct device *dev = sgm->dev;
	int cells, ret;

	cells = device_property_count_u32(dev, "motorola,mmi-temp-zones");
	if (cells <= 0 || cells % MMI_TEMP_ZONE_CELLS ||
	    cells > MMI_TEMP_ZONE_CELLS * MAX_NUM_TEMP_ZONE)
		return -EINVAL;

	ret = device_property_read_u32_array(dev, "motorola,mmi-temp-zones",
					     (u32 *)mmi->temp_zones, cells);
	if (ret)
		return ret;
	mmi->num_temp_zones = cells / MMI_TEMP_ZONE_CELLS;

	ret = device_property_read_u32(dev, "motorola,max-fv-mv",
				       (u32 *)&mmi->max_fv_mv);
	if (ret)
		return ret;

	ret = device_property_read_u32(dev, "motorola,max-fcc-ma",
				       (u32 *)&mmi->max_fcc_ma);
	if (ret)
		return ret;

	ret = device_property_read_u32(dev, "motorola,chrg-iterm-ma",
				       (u32 *)&mmi->chrg_iterm);
	if (ret)
		mmi->chrg_iterm = 300;

	mmi->pres_temp_zone = ZONE_NONE;
	mmi->pres_chrg_step = STEP_NONE;
	mmi->target_fv = mmi->max_fv_mv;
	mmi->target_fcc = -EINVAL;

	return 0;
}

/*
 * With Motorola's temperature zones, charge by its policy. From here on
 * nothing but the policy turns charging on.
 */
static int sgm4154x_init_supervision(struct sgm4154x_device *sgm)
{
	struct device *dev = sgm->dev;
	struct fwnode_handle *battery;
	int ret;

	if (!device_property_present(dev, "motorola,mmi-temp-zones"))
		return 0;

	sgm->supervised = true;
	sgm4154x_forget_temp(sgm);
	sgm->user_ichg = INT_MAX;
	sgm->user_vreg = INT_MAX;
	sgm->user_ilim = INT_MAX;
	sgm->detect_boot = true;
	INIT_DELAYED_WORK(&sgm->update_work, sgm4154x_update_work);
	alarm_init(&sgm->heartbeat, ALARM_BOOTTIME, sgm4154x_heartbeat_alarm);

	/* The charge enable pin follows in the probe, already off */
	ret = sgm4154x_stop_charging(sgm);
	if (ret)
		return ret;

	battery = fwnode_find_reference(dev_fwnode(dev), "monitored-battery", 0);
	if (IS_ERR(battery))
		return dev_err_probe(dev, PTR_ERR(battery),
				     "no monitored battery to watch\n");
	ret = devm_add_action_or_reset(dev, sgm4154x_put_battery, battery);
	if (ret)
		return ret;
	sgm->battery = battery;

	ret = mmi_get_charger_profile(sgm);
	if (ret)
		return dev_err_probe(dev, ret, "no valid charging profile\n");

	if (!IS_ENABLED(CONFIG_EXTCON))
		return 0;

	sgm->edev = devm_extcon_dev_allocate(dev, sgm4154x_extcon_cable);
	if (IS_ERR(sgm->edev))
		return PTR_ERR(sgm->edev);

	return devm_extcon_dev_register(dev, sgm->edev);
}

static int sgm4154x_property_is_writeable(struct power_supply *psy,
					  enum power_supply_property prop)
{
	switch (prop) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_ONLINE:
		return true;
	default:
		return false;
	}
}

static int sgm4154x_charger_set_property(struct power_supply *psy,
					 enum power_supply_property prop,
					 const union power_supply_propval *val)
{
	struct sgm4154x_device *sgm = power_supply_get_drvdata(psy);
	int ret = -EINVAL;

	guard(mutex)(&sgm->lock);

	if (sgm->supervised)
		return sgm4154x_set_supervised_property(sgm, prop, val);

	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		if (val->intval) {
			ret = sgm4154x_enable_charger(sgm);
			sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_40S);
		} else {
			sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_DISABLE);
			ret = sgm4154x_disable_charger(sgm);
		}
		break;

	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = sgm4154x_set_input_curr_lim(sgm, val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sgm4154x_set_ichrg_curr(sgm, val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = sgm4154x_set_chrg_volt(sgm, val->intval);
		break;

	default:
		return -EINVAL;
	}

	return ret;
}

static int sgm4154x_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct sgm4154x_device *sgm = power_supply_get_drvdata(psy);
	struct sgm4154x_state state;
	bool full;
	int ret;

	scoped_guard(mutex, &sgm->lock) {
		ret = sgm4154x_get_state(sgm, &state);
		if (ret) {
			dev_err(sgm->dev, "get state error!\n");
			return ret;
		}
		sgm->state = state;
		/* Charging stops there, it is not the chip's own end */
		full = sgm->supervised && sgm->mmi.pres_chrg_step == STEP_FULL;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (!state.chrg_type || (state.chrg_type == SGM4154X_OTG_MODE))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (full)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (!state.chrg_stat)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else if (state.chrg_stat == SGM4154X_TERM_CHRG)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		switch (state.chrg_stat) {
		case SGM4154X_PRECHRG:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case SGM4154X_FAST_CHRG:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		case SGM4154X_TERM_CHRG:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case SGM4154X_NOT_CHRGING:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
		}
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = SGM4154X_MANUFACTURER;
		break;

	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = SGM4154X_NAME;
		break;

	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = state.online;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = state.vbus_gd;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		val->intval = sgm4154x_get_chrg_volt(sgm);
		if (val->intval < 0)
			return -EINVAL;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		val->intval = sgm4154x_get_ichrg_curr(sgm);
		if (val->intval < 0)
			return -EINVAL;
		break;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		val->intval = sgm->init_data.vlim;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = sgm4154x_get_input_curr_lim(sgm);
		if (val->intval < 0)
			return  -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static irqreturn_t sgm4154x_irq_handler_thread(int irq, void *private)
{
	struct sgm4154x_device *sgm = private;
	struct sgm4154x_state oldstate, state;
	int ret;

	if (sgm->supervised) {
		sgm4154x_refresh(sgm);
		return IRQ_HANDLED;
	}

	guard(mutex)(&sgm->lock);

	oldstate = sgm->state;

	ret = sgm4154x_get_state(sgm, &state);
	if (ret) {
		dev_err(sgm->dev, "get state error!\n");
		return IRQ_NONE;
	}

	sgm->state = state;

	if (state.vbus_gd && !oldstate.vbus_gd) {
		if (sgm->init_data.ilim >= SGM4154X_DEFAULT_INPUT_CUR) {
			ret = sgm4154x_set_input_curr_lim(sgm, sgm->init_data.ilim);
			if (ret) {
				dev_err(sgm->dev, "set input current error!\n");
				/*
				 * Reading IRQ clears interrupt, so return handled
				 * even if error.
				 */
			}
		}
	}

	power_supply_changed(sgm->charger);

	return IRQ_HANDLED;
}

static int sgm4154x_hw_init(struct power_supply *psy)
{
	struct sgm4154x_device *sgm = power_supply_get_drvdata(psy);
	struct power_supply_battery_info *bat_info;
	int ret;
	u32 val;

	/*
	 * If unable to read devicetree info, use default/reset
	 * values from hardware. If the devicetree info has data out
	 * of range for any of the values, use the default value.
	 */
	sgm->init_data.iprechg = SGM4154X_PRECHRG_I_DEF_UA;
	sgm->init_data.iterm = SGM4154X_TERMCHRG_I_DEF_UA;
	sgm->init_data.max_ichg = SGM4154X_ICHRG_I_DEF_UA;
	sgm->init_data.max_vreg = SGM4154X_VREG_V_DEF_UV;
	sgm->init_data.vlim = SGM4154X_VINDPM_DEF_UV;
	sgm->init_data.ilim = SGM4154X_IINDPM_DEF_UA;

	ret = power_supply_get_battery_info(psy, &bat_info);
	if (ret && sgm->supervised)
		return dev_err_probe(sgm->dev, ret,
				     "no battery info to charge by\n");
	if (ret)
		dev_warn(sgm->dev, "sgm4154x: cannot read battery info\n");
	else {
		if ((bat_info->constant_charge_current_max_ua >= SGM4154X_ICHRG_I_MIN_UA) &&
			(bat_info->constant_charge_current_max_ua <= SGM4154X_ICHRG_I_MAX_UA))
			sgm->init_data.max_ichg = bat_info->constant_charge_current_max_ua;
		if ((bat_info->constant_charge_voltage_max_uv >= SGM4154X_VREG_V_MIN_UV) &&
			(bat_info->constant_charge_voltage_max_uv <= SGM4154X_VREG_V_MAX_UV))
			sgm->init_data.max_vreg = bat_info->constant_charge_voltage_max_uv;
		if ((bat_info->charge_term_current_ua >= SGM4154X_TERMCHRG_I_MIN_UA) &&
			(bat_info->charge_term_current_ua <= SGM4154X_TERMCHRG_I_MAX_UA))
			sgm->init_data.iterm = bat_info->charge_term_current_ua;
		if ((bat_info->precharge_current_ua >= SGM4154X_PRECHRG_I_MIN_UA) &&
			(bat_info->precharge_current_ua <= SGM4154X_PRECHRG_I_MAX_UA))
			sgm->init_data.iprechg = bat_info->precharge_current_ua;

		power_supply_put_battery_info(psy, bat_info);
	}

	ret = device_property_read_u32(sgm->dev,
				       "input-voltage-limit-microvolt",
				       &val);
	if (!ret)
		sgm->init_data.vlim = clamp(val, SGM4154X_VINDPM_V_MIN_UV,
					    SGM4154X_VINDPM_V_MAX_UV);

	ret = device_property_read_u32(sgm->dev,
				       "input-current-limit-microamp",
				       &val);
	if (!ret)
		sgm->init_data.ilim = clamp(val, SGM4154X_IINDPM_I_MIN_UA,
					    SGM4154X_IINDPM_I_MAX_UA);

	ret = sgm4154x_set_up(sgm, sgm->init_data.max_ichg,
			      sgm->init_data.max_vreg);
	if (ret)
		return ret;

	/* Under the policy, what any USB port gives until the adapter is known */
	return sgm4154x_set_input_curr_lim(sgm, sgm->supervised ?
					   SGM4154X_SDP_CURRENT_UA :
					   sgm->init_data.ilim);
}

static void sgm4154x_external_power_changed(struct power_supply *psy)
{
	struct sgm4154x_device *sgm = power_supply_get_drvdata(psy);

	/* The Type-C source current, which the policy goes by */
	if (!sgm->supervised)
		return;

	guard(mutex)(&sgm->lock);
	sgm4154x_kick(sgm);
}

static enum power_supply_property sgm4154x_power_supply_props[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_PRESENT
};

static struct power_supply_desc sgm4154x_power_supply_desc = {
	.name = "sgm4154x-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.init = sgm4154x_hw_init,
	.properties = sgm4154x_power_supply_props,
	.num_properties = ARRAY_SIZE(sgm4154x_power_supply_props),
	.get_property = sgm4154x_charger_get_property,
	.set_property = sgm4154x_charger_set_property,
	.property_is_writeable = sgm4154x_property_is_writeable,
	.external_power_changed = sgm4154x_external_power_changed,
};

static const struct regmap_config sgm4154x_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM4154X_CHRG_CTRL_F,
	.cache_type = REGCACHE_NONE,
};

static const u32 sgm4154x_chg_otg_cur_ua[] = {
	1200000, 2000000,
};

static const struct regulator_ops sgm4154x_vbus_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
};

static const struct regulator_desc sgm4154x_otg_rdesc = {
	.of_match = "otg-vbus",
	.name = "otg-vbus",
	.regulators_node = of_match_ptr("regulators"),
	.ops = &sgm4154x_vbus_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 4850000,
	.uV_step = 150000,
	.n_voltages = 4,
	.vsel_reg = SGM4154X_CHRG_CTRL_6,
	.vsel_mask = SGM4154X_BOOSTV,
	.enable_reg = SGM4154X_CHRG_CTRL_1,
	.enable_mask = SGM4154X_OTG_EN,
	.curr_table = sgm4154x_chg_otg_cur_ua,
	.n_current_limits = ARRAY_SIZE(sgm4154x_chg_otg_cur_ua),
	.csel_reg = SGM4154X_CHRG_CTRL_2,
	.csel_mask = SGM4154X_BOOST_LIM,
};

static int sgm4154x_vbus_regulator_register(struct sgm4154x_device *sgm)
{
	struct regulator_config config = {
		.dev = sgm->dev,
		.regmap = sgm->regmap,
		.driver_data = sgm,
	};

	sgm->otg_rdev = devm_regulator_register(sgm->dev,
						&sgm4154x_otg_rdesc,
						&config);

	return PTR_ERR_OR_ZERO(sgm->otg_rdev);
}

static int sgm4154x_hw_chipid_detect(struct sgm4154x_device *sgm)
{
	int ret;
	int val;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_B, &val);
	if (ret)
		return ret;

	if ((val & SGM4154X_PN_MASK) != SGM4154X_PN_ID)
		dev_warn(sgm->dev, "sgm4154x device ID mismatch\n");

	return 0;
}

static void sgm_charger_work(struct work_struct *work)
{
	struct sgm4154x_device *sgm =
		container_of(work,
			     struct sgm4154x_device,
			     sgm_delay_work.work);

	sgm4154x_watchdog_timer_reset(sgm);
	if (sgm->watchdog_enable)
		queue_delayed_work(sgm->sgm_monitor_wq,
				   &sgm->sgm_delay_work,
				   msecs_to_jiffies(1000 * 5));
}

static void sgm4154x_disable_irq_wake(void *data)
{
	struct sgm4154x_device *sgm = data;
	struct i2c_client *client = to_i2c_client(sgm->dev);

	disable_irq_wake(client->irq);
}

static int sgm4154x_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	struct sgm4154x_device *sgm;
	int ret;

	sgm = devm_kzalloc(dev, sizeof(*sgm), GFP_KERNEL);
	if (!sgm)
		return -ENOMEM;

	sgm->dev = dev;

	sgm->regmap = devm_regmap_init_i2c(client, &sgm4154x_regmap_config);
	if (IS_ERR(sgm->regmap))
		return dev_err_probe(dev, PTR_ERR(sgm->regmap),
				     "Failed to allocate register map\n");

	i2c_set_clientdata(client, sgm);

	ret = devm_mutex_init(dev, &sgm->lock);
	if (ret)
		return ret;

	ret = sgm4154x_hw_chipid_detect(sgm);
	if (ret)
		return dev_err_probe(dev, ret, "Unable to read HW ID\n");

	ret = sgm4154x_init_supervision(sgm);
	if (ret)
		return ret;

	/*
	 * Asserted as if it were tied low: CHRG_EN alone turns charging on.
	 * Under the policy, it starts off.
	 */
	sgm->ce_gpio = devm_gpiod_get_optional(dev, "ce", sgm->supervised ?
					       GPIOD_OUT_LOW : GPIOD_OUT_HIGH);
	if (IS_ERR(sgm->ce_gpio))
		return dev_err_probe(dev, PTR_ERR(sgm->ce_gpio),
				     "Failed to get the charge enable pin\n");

	devm_device_init_wakeup(dev);

	sgm->sgm_monitor_wq = devm_alloc_ordered_workqueue(dev, "sgm-monitor-wq",
			WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!sgm->sgm_monitor_wq)
		return -EINVAL;

	ret = devm_delayed_work_autocancel(dev, &sgm->sgm_delay_work,
					   sgm_charger_work);
	if (ret)
		return dev_err_probe(dev, ret, "Unable to register delayed work\n");

	psy_cfg.drv_data = sgm;
	psy_cfg.fwnode = dev_fwnode(dev);

	sgm->charger = devm_power_supply_register(sgm->dev,
						  &sgm4154x_power_supply_desc,
						  &psy_cfg);
	if (IS_ERR(sgm->charger))
		return dev_err_probe(dev, PTR_ERR(sgm->charger),
				     "Failed to register power supply\n");

	if (sgm->supervised) {
		/*
		 * Between the power supply, which the updates use, and the
		 * IRQ, which starts them: released after the IRQ and before
		 * the power supply.
		 */
		ret = devm_add_action_or_reset(dev, sgm4154x_quiesce, sgm);
		if (ret)
			return ret;

		scoped_guard(mutex, &sgm->lock)
			sgm->ready = true;
	}

	if (client->irq) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						sgm4154x_irq_handler_thread,
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						"sgm41542-irq", sgm);
		if (ret)
			return ret;

		ret = enable_irq_wake(client->irq);
		if (!ret) {
			ret = devm_add_action_or_reset(dev, sgm4154x_disable_irq_wake, sgm);
			if (ret)
				return ret;
		}
	}

	ret = sgm4154x_vbus_regulator_register(sgm);
	if (ret) {
		return dev_err_probe(dev, ret,
				     "Unable to register VBUS regulator\n");
	}

	if (sgm->supervised) {
		sgm->pm_nb.notifier_call = sgm4154x_pm_notify;
		ret = register_pm_notifier(&sgm->pm_nb);
		if (ret)
			return ret;

		/* An adapter may already be plugged in */
		sgm4154x_refresh(sgm);
	}

	return 0;
}

static int __maybe_unused sgm4154x_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sgm4154x_device *sgm = i2c_get_clientdata(client);
	bool watchdog = sgm->watchdog_enable;
	int ret;

	if (sgm->supervised) {
		guard(mutex)(&sgm->lock);
		ret = sgm4154x_check_asleep(sgm);
		if (!ret)
			sgm->suspended = true;
		return ret;
	}

	/*
	 * Disable watchdog during suspend and stop delayed work. When
	 * delayed work is restarted after resume watchdog will be
	 * re-enabled if it was previously enabled. Retain the current
	 * state of the watchdog timer though, so it can be re-enabled
	 * if necessary by the work queue once resume is triggered.
	 */
	ret = sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_DISABLE);
	if (ret)
		return ret;
	cancel_delayed_work_sync(&sgm->sgm_delay_work);
	sgm->watchdog_enable = watchdog;
	return 0;
}

static int __maybe_unused sgm4154x_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sgm4154x_device *sgm = i2c_get_clientdata(client);
	int ret;

	if (sgm->supervised) {
		guard(mutex)(&sgm->lock);
		sgm->suspended = false;
		sgm4154x_kick(sgm);
		return 0;
	}

	if (sgm->watchdog_enable) {
		ret = sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_40S);
		if (ret)
			return ret;
	}

	queue_delayed_work(sgm->sgm_monitor_wq,
			   &sgm->sgm_delay_work, 0);
	return 0;
}

static SIMPLE_DEV_PM_OPS(sgm4154x_pm_ops, sgm4154x_suspend, sgm4154x_resume);

/* Whatever follows may not watch the battery: leave with charging off */
static void sgm4154x_shutdown(struct i2c_client *client)
{
	struct sgm4154x_device *sgm = i2c_get_clientdata(client);

	if (!sgm->supervised)
		return;

	if (client->irq)
		disable_irq(client->irq);

	sgm4154x_quiesce(sgm);
}

static const struct i2c_device_id sgm4154x_i2c_ids[] = {
	{ "sgm41542" },
	{ },
};
MODULE_DEVICE_TABLE(i2c, sgm4154x_i2c_ids);

static const struct of_device_id sgm4154x_of_match[] = {
	{ .compatible = "sgmicro,sgm41542", },
	{ },
};
MODULE_DEVICE_TABLE(of, sgm4154x_of_match);

static struct i2c_driver sgm4154x_driver = {
	.driver = {
		.name = "sgm4154x-charger",
		.of_match_table = sgm4154x_of_match,
		.pm = &sgm4154x_pm_ops,
	},
	.probe = sgm4154x_probe,
	.shutdown = sgm4154x_shutdown,
	.id_table = sgm4154x_i2c_ids,
};

module_i2c_driver(sgm4154x_driver);

MODULE_AUTHOR("Xu Shengfei <xsf@rock-chips.com>");
MODULE_DESCRIPTION("sgm4154x charger driver");
MODULE_LICENSE("GPL");

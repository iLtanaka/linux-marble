// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 *
 * MediaTek MT6375 single-cell switching battery charger driver.
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#define MT6375_REG_CHG_TOP1	0x120
#define MT6375_REG_CHG_TOP2	0x121
#define MT6375_REG_CHG_AICR	0x122
#define MT6375_REG_CHG_MIVR	0x123
#define MT6375_REG_CHG_VCHG	0x125
#define MT6375_REG_CHG_ICHG	0x126
#define MT6375_REG_CHG_EOC	0x128
#define MT6375_REG_CHG_WDT	0x12A
#define MT6375_REG_CHG_STAT	0x134
#define MT6375_REG_ADC_CFG1	0x1A4
#define MT6375_REG_ADC_CFG3	0x1A6
#define MT6375_REG_ADC_CH1RPTH	0x1AA
#define MT6375_REG_CHG_STAT0	0x1E0

/* MT6375_REG_CHG_TOP1 */
#define MT6375_CHG_EN_MASK	BIT(0)
#define MT6375_BUCK_EN_MASK	BIT(1)
#define MT6375_HZ_MASK		BIT(3)

/* MT6375_REG_CHG_TOP2 */
#define MT6375_VBUS_OV_MASK	GENMASK(1, 0)
#define MT6375_VBUS_OV_14500MV	3

/* MT6375_REG_CHG_AICR */
#define MT6375_ILIM_EN_MASK	BIT(7)
#define MT6375_IAICR_MASK	GENMASK(6, 0)

/* MT6375_REG_CHG_MIVR */
#define MT6375_VMIVR_MASK	GENMASK(6, 0)

/* MT6375_REG_CHG_VCHG */
#define MT6375_VREC_MASK	BIT(7)
#define MT6375_CV_MASK		GENMASK(6, 0)

/* MT6375_REG_CHG_ICHG */
#define MT6375_CC_MASK		GENMASK(5, 0)

/* MT6375_REG_CHG_EOC */
#define MT6375_IEOC_MASK	GENMASK(7, 4)
#define MT6375_TE_MASK		BIT(1)

/* MT6375_REG_CHG_WDT */
#define MT6375_WDT_EN_MASK	BIT(3)

/* MT6375_REG_CHG_STAT */
#define MT6375_IC_STAT_MASK	GENMASK(3, 0)
#define MT6375_IC_STAT_SLEEP	0
#define MT6375_IC_STAT_VBUS_RDY	1
#define MT6375_IC_STAT_TRICKLE	2
#define MT6375_IC_STAT_PRE	3
#define MT6375_IC_STAT_FAST	4
#define MT6375_IC_STAT_EOC	5
#define MT6375_IC_STAT_BKGND	6
#define MT6375_IC_STAT_DONE	7
#define MT6375_IC_STAT_FAULT	8
#define MT6375_IC_STAT_OTG	15

/* MT6375_REG_CHG_STAT0 */
#define MT6375_ST_PWR_RDY_MASK	BIT(0)

/* MT6375_REG_ADC_CFG1 / CFG3 */
#define MT6375_ADC_EN_MASK	BIT(7)
#define MT6375_ADC_ONESHOT_MASK	GENMASK(7, 4)
#define MT6375_ADC_CH_CHGVIN	1
#define MT6375_ADC_CH_IBUS	5

/* Linear ranges (in microvolts / microamps). */
#define MT6375_IAICR_MIN_UA	100000U
#define MT6375_IAICR_MAX_UA	3225000U
#define MT6375_IAICR_STEP_UA	25000U
#define MT6375_IAICR_OFFSET	2U

#define MT6375_VMIVR_MIN_UV	3900000U
#define MT6375_VMIVR_MAX_UV	13400000U
#define MT6375_VMIVR_STEP_UV	100000U

#define MT6375_CV_MIN_UV	3900000U
#define MT6375_CV_MAX_UV	4710000U
#define MT6375_CV_STEP_UV	10000U

#define MT6375_CC_MIN_UA	300000U
#define MT6375_CC_MAX_UA	3150000U
#define MT6375_CC_STEP_UA	50000U
#define MT6375_CC_OFFSET	6U

#define MT6375_IEOC_MIN_UA	100000U
#define MT6375_IEOC_MAX_UA	800000U
#define MT6375_IEOC_STEP_UA	50000U
#define MT6375_IEOC_OFFSET	1U

#define MT6375_SDP_UA		500000U
#define MT6375_MIVR_5V_UV	4500000U

struct mt6375_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct notifier_block psy_nb;
	struct delayed_work sync_work;
	struct mutex lock;
	struct mutex adc_lock;

	u32 cv_max_uv;
	u32 ichg_max_ua;
	u32 aicr_max_ua;
	u32 ieoc_ua;

	u32 cur_mivr_uv;
	enum power_supply_usb_type usb_type;
	enum power_supply_charge_behaviour chg_behaviour;

	spinlock_t name_lock;
	char tcpm_name[64];
};

static int mt6375_set_iaicr(struct mt6375_charger *chg, u32 ua)
{
	u32 sel;

	ua = clamp(ua, MT6375_IAICR_MIN_UA, MT6375_IAICR_MAX_UA);
	sel = (ua - MT6375_IAICR_MIN_UA) / MT6375_IAICR_STEP_UA +
	      MT6375_IAICR_OFFSET;
	return regmap_update_bits(chg->regmap, MT6375_REG_CHG_AICR,
				  MT6375_IAICR_MASK,
				  FIELD_PREP(MT6375_IAICR_MASK, sel));
}

static int mt6375_get_iaicr(struct mt6375_charger *chg, u32 *ua)
{
	unsigned int val, sel;
	int ret;

	ret = regmap_read(chg->regmap, MT6375_REG_CHG_AICR, &val);
	if (ret)
		return ret;
	sel = FIELD_GET(MT6375_IAICR_MASK, val);
	if (sel <= MT6375_IAICR_OFFSET)
		*ua = MT6375_IAICR_MIN_UA;
	else
		*ua = MT6375_IAICR_MIN_UA +
		      (sel - MT6375_IAICR_OFFSET) * MT6375_IAICR_STEP_UA;
	return 0;
}

static int mt6375_set_vmivr(struct mt6375_charger *chg, u32 uv)
{
	u32 sel;
	int ret;

	uv = clamp(uv, MT6375_VMIVR_MIN_UV, MT6375_VMIVR_MAX_UV);
	sel = DIV_ROUND_UP(uv - MT6375_VMIVR_MIN_UV, MT6375_VMIVR_STEP_UV);
	ret = regmap_update_bits(chg->regmap, MT6375_REG_CHG_MIVR,
				 MT6375_VMIVR_MASK,
				 FIELD_PREP(MT6375_VMIVR_MASK, sel));
	if (!ret)
		chg->cur_mivr_uv = MT6375_VMIVR_MIN_UV +
				   sel * MT6375_VMIVR_STEP_UV;
	return ret;
}

static int mt6375_set_cv(struct mt6375_charger *chg, u32 uv)
{
	u32 sel;

	uv = clamp(uv, MT6375_CV_MIN_UV, MT6375_CV_MAX_UV);
	sel = (uv - MT6375_CV_MIN_UV) / MT6375_CV_STEP_UV;
	return regmap_update_bits(chg->regmap, MT6375_REG_CHG_VCHG,
				  MT6375_CV_MASK,
				  FIELD_PREP(MT6375_CV_MASK, sel));
}

static int mt6375_get_cv(struct mt6375_charger *chg, u32 *uv)
{
	unsigned int val;
	int ret;

	ret = regmap_read(chg->regmap, MT6375_REG_CHG_VCHG, &val);
	if (ret)
		return ret;
	*uv = MT6375_CV_MIN_UV + FIELD_GET(MT6375_CV_MASK, val) * MT6375_CV_STEP_UV;
	return 0;
}

static int mt6375_set_ichg(struct mt6375_charger *chg, u32 ua)
{
	u32 sel;

	ua = clamp(ua, MT6375_CC_MIN_UA, MT6375_CC_MAX_UA);
	sel = (ua - MT6375_CC_MIN_UA) / MT6375_CC_STEP_UA + MT6375_CC_OFFSET;
	return regmap_update_bits(chg->regmap, MT6375_REG_CHG_ICHG,
				  MT6375_CC_MASK,
				  FIELD_PREP(MT6375_CC_MASK, sel));
}

static int mt6375_get_ichg(struct mt6375_charger *chg, u32 *ua)
{
	unsigned int val, sel;
	int ret;

	ret = regmap_read(chg->regmap, MT6375_REG_CHG_ICHG, &val);
	if (ret)
		return ret;
	sel = FIELD_GET(MT6375_CC_MASK, val);
	if (sel <= MT6375_CC_OFFSET)
		*ua = MT6375_CC_MIN_UA;
	else
		*ua = MT6375_CC_MIN_UA +
		      (sel - MT6375_CC_OFFSET) * MT6375_CC_STEP_UA;
	return 0;
}

static int mt6375_set_ieoc(struct mt6375_charger *chg, u32 ua)
{
	u32 sel;

	ua = clamp(ua, MT6375_IEOC_MIN_UA, MT6375_IEOC_MAX_UA);
	sel = (ua - MT6375_IEOC_MIN_UA) / MT6375_IEOC_STEP_UA +
	      MT6375_IEOC_OFFSET;
	return regmap_update_bits(chg->regmap, MT6375_REG_CHG_EOC,
				  MT6375_IEOC_MASK,
				  FIELD_PREP(MT6375_IEOC_MASK, sel));
}

static int mt6375_read_adc(struct mt6375_charger *chg, u8 chan, u32 scale,
			   int *val)
{
	__be16 raw;
	unsigned int regval;
	int ret;

	guard(mutex)(&chg->adc_lock);

	ret = regmap_write(chg->regmap, MT6375_REG_ADC_CFG3,
			   FIELD_PREP(MT6375_ADC_ONESHOT_MASK, chan));
	if (ret)
		return ret;

	usleep_range(4400, 6600);

	ret = regmap_read_poll_timeout(chg->regmap, MT6375_REG_ADC_CFG3, regval,
				       !(regval & MT6375_ADC_ONESHOT_MASK),
				       100, 2000);
	if (ret && ret != -ETIMEDOUT)
		return ret;

	ret = regmap_raw_read(chg->regmap,
			      MT6375_REG_ADC_CH1RPTH + (chan - 1) * 2,
			      &raw, sizeof(raw));
	if (ret)
		return ret;

	*val = (int)(be16_to_cpu(raw) * scale);
	return 0;
}

static int mt6375_hw_init(struct mt6375_charger *chg)
{
	int ret;

	/* Enable ADC for VBUS/IBUS monitoring. */
	ret = regmap_update_bits(chg->regmap, MT6375_REG_ADC_CFG1,
				 MT6375_ADC_EN_MASK, MT6375_ADC_EN_MASK);
	if (ret)
		return ret;

	/* Disable charger watchdog so suspend does not reset limits. */
	ret = regmap_update_bits(chg->regmap, MT6375_REG_CHG_WDT,
				 MT6375_WDT_EN_MASK, 0);
	if (ret)
		return ret;

	/* Disable hardware ILIM pin so IAICR register controls input limit. */
	ret = regmap_update_bits(chg->regmap, MT6375_REG_CHG_AICR,
				 MT6375_ILIM_EN_MASK, 0);
	if (ret)
		return ret;

	/* Raise VBUS OVP to 14.5 V for 9 V / 12 V USB PD. */
	ret = regmap_update_bits(chg->regmap, MT6375_REG_CHG_TOP2,
				 MT6375_VBUS_OV_MASK,
				 FIELD_PREP(MT6375_VBUS_OV_MASK,
					    MT6375_VBUS_OV_14500MV));
	if (ret)
		return ret;

	ret = mt6375_set_cv(chg, chg->cv_max_uv);
	if (ret)
		return ret;

	/* 200 mV recharge hysteresis. */
	ret = regmap_update_bits(chg->regmap, MT6375_REG_CHG_VCHG,
				 MT6375_VREC_MASK, MT6375_VREC_MASK);
	if (ret)
		return ret;

	ret = mt6375_set_ieoc(chg, chg->ieoc_ua);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, MT6375_REG_CHG_EOC,
				 MT6375_TE_MASK, MT6375_TE_MASK);
	if (ret)
		return ret;

	/* Conservative defaults until TCPM reports the negotiated source. */
	ret = mt6375_set_vmivr(chg, MT6375_MIVR_5V_UV);
	if (ret)
		return ret;
	ret = mt6375_set_iaicr(chg, MT6375_SDP_UA);
	if (ret)
		return ret;
	ret = mt6375_set_ichg(chg, MT6375_SDP_UA);
	if (ret)
		return ret;

	/* Ensure buck and charging are enabled, HZ disabled. */
	return regmap_update_bits(chg->regmap, MT6375_REG_CHG_TOP1,
				  MT6375_CHG_EN_MASK | MT6375_BUCK_EN_MASK |
				  MT6375_HZ_MASK,
				  MT6375_CHG_EN_MASK | MT6375_BUCK_EN_MASK);
}

static struct power_supply *mt6375_get_tcpm_psy(struct mt6375_charger *chg)
{
	struct power_supply *psy;
	char name[64];
	unsigned long flags;

	spin_lock_irqsave(&chg->name_lock, flags);
	strscpy(name, chg->tcpm_name, sizeof(name));
	spin_unlock_irqrestore(&chg->name_lock, flags);

	if (name[0]) {
		psy = power_supply_get_by_name(name);
		if (psy)
			return psy;
	}

	psy = power_supply_get_by_reference(dev_fwnode(chg->dev),
					    "power-supplies");
	if (IS_ERR_OR_NULL(psy))
		return NULL;
	return psy;
}

static void mt6375_sync_work(struct work_struct *work)
{
	struct mt6375_charger *chg =
		container_of(work, struct mt6375_charger, sync_work.work);
	struct power_supply *tcpm_psy;
	union power_supply_propval val;
	bool tcpm_online = false;
	enum power_supply_usb_type tcpm_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	enum power_supply_usb_type new_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	u32 tcpm_vbus_uv = 0, tcpm_imax_ua = 0;
	u32 mivr_uv = MT6375_MIVR_5V_UV;
	u32 aicr_ua = MT6375_SDP_UA;
	u32 ichg_ua = MT6375_SDP_UA;
	int ret;

	tcpm_psy = mt6375_get_tcpm_psy(chg);
	if (tcpm_psy) {
		if (!power_supply_get_property(tcpm_psy,
					       POWER_SUPPLY_PROP_ONLINE, &val))
			tcpm_online = !!val.intval;
		if (!power_supply_get_property(tcpm_psy,
					       POWER_SUPPLY_PROP_USB_TYPE, &val))
			tcpm_type = val.intval;
		if (!power_supply_get_property(tcpm_psy,
					       POWER_SUPPLY_PROP_VOLTAGE_NOW,
					       &val))
			tcpm_vbus_uv = max(val.intval, 0);
		if (!power_supply_get_property(tcpm_psy,
					       POWER_SUPPLY_PROP_CURRENT_MAX,
					       &val))
			tcpm_imax_ua = max(val.intval, 0);
		power_supply_put(tcpm_psy);
	}

	if (tcpm_online &&
	    (tcpm_type == POWER_SUPPLY_USB_TYPE_PD ||
	     tcpm_type == POWER_SUPPLY_USB_TYPE_PD_PPS) &&
	    tcpm_vbus_uv >= 8000000) {
		new_type = tcpm_type;
		mivr_uv = clamp(tcpm_vbus_uv - 800000U,
				MT6375_MIVR_5V_UV, MT6375_VMIVR_MAX_UV);
		aicr_ua = clamp(tcpm_imax_ua ? tcpm_imax_ua : chg->aicr_max_ua,
				MT6375_SDP_UA, chg->aicr_max_ua);
		ichg_ua = chg->ichg_max_ua;
	} else if (tcpm_online) {
		new_type = (tcpm_type == POWER_SUPPLY_USB_TYPE_PD ||
			    tcpm_type == POWER_SUPPLY_USB_TYPE_PD_PPS) ?
			   tcpm_type : POWER_SUPPLY_USB_TYPE_C;
		mivr_uv = MT6375_MIVR_5V_UV;
		aicr_ua = clamp(tcpm_imax_ua ? tcpm_imax_ua : MT6375_SDP_UA,
				MT6375_SDP_UA, chg->aicr_max_ua);
		ichg_ua = clamp(aicr_ua, MT6375_SDP_UA, chg->ichg_max_ua);
	}

	guard(mutex)(&chg->lock);

	chg->usb_type = new_type;

	/* Raise MIVR before raising current; lower current before lowering MIVR. */
	if (mivr_uv >= chg->cur_mivr_uv) {
		ret = mt6375_set_vmivr(chg, mivr_uv);
		if (!ret)
			ret = mt6375_set_iaicr(chg, aicr_ua);
	} else {
		ret = mt6375_set_iaicr(chg, aicr_ua);
		if (!ret)
			ret = mt6375_set_vmivr(chg, mivr_uv);
	}
	if (!ret)
		ret = mt6375_set_ichg(chg, ichg_ua);

	if (ret)
		dev_err(chg->dev, "failed to apply limits: %d\n", ret);
	else
		dev_info(chg->dev,
			 "PD/Type-C sync: online=%d type=%d vbus=%u mV mivr=%u mV aicr=%u mA ichg=%u mA\n",
			 tcpm_online, new_type, tcpm_vbus_uv / 1000,
			 mivr_uv / 1000, aicr_ua / 1000, ichg_ua / 1000);

	power_supply_changed(chg->psy);
}

static int mt6375_psy_notifier(struct notifier_block *nb, unsigned long evt,
			       void *ptr)
{
	struct mt6375_charger *chg =
		container_of(nb, struct mt6375_charger, psy_nb);
	struct power_supply *psy = ptr;
	unsigned long flags;

	if (evt != PSY_EVENT_PROP_CHANGED || !psy || psy == chg->psy)
		return NOTIFY_OK;

	if (!strncmp(psy->desc->name, "tcpm-source-psy-", 16)) {
		spin_lock_irqsave(&chg->name_lock, flags);
		strscpy(chg->tcpm_name, psy->desc->name, sizeof(chg->tcpm_name));
		spin_unlock_irqrestore(&chg->name_lock, flags);
		mod_delayed_work(system_dfl_wq, &chg->sync_work,
				 msecs_to_jiffies(100));
	}

	return NOTIFY_OK;
}

static irqreturn_t mt6375_chg_irq(int irq, void *dev_id)
{
	struct mt6375_charger *chg = dev_id;

	mod_delayed_work(system_dfl_wq, &chg->sync_work, msecs_to_jiffies(100));
	return IRQ_HANDLED;
}

static int mt6375_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct mt6375_charger *chg = power_supply_get_drvdata(psy);
	unsigned int regval;
	u32 uval;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = regmap_read(chg->regmap, MT6375_REG_CHG_STAT0, &regval);
		if (ret)
			return ret;
		val->intval = !!(regval & MT6375_ST_PWR_RDY_MASK);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		ret = regmap_read(chg->regmap, MT6375_REG_CHG_STAT0, &regval);
		if (ret)
			return ret;
		if (!(regval & MT6375_ST_PWR_RDY_MASK)) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}
		ret = regmap_read(chg->regmap, MT6375_REG_CHG_STAT, &regval);
		if (ret)
			return ret;
		switch (FIELD_GET(MT6375_IC_STAT_MASK, regval)) {
		case MT6375_IC_STAT_TRICKLE:
		case MT6375_IC_STAT_PRE:
		case MT6375_IC_STAT_FAST:
		case MT6375_IC_STAT_EOC:
		case MT6375_IC_STAT_BKGND:
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case MT6375_IC_STAT_DONE:
			val->intval = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
			break;
		}
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE: {
		guard(mutex)(&chg->lock);
		val->intval = chg->usb_type;
		return 0;
	}
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6375_read_adc(chg, MT6375_ADC_CH_CHGVIN, 6250,
				       &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6375_read_adc(chg, MT6375_ADC_CH_IBUS, 2500,
				       &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = mt6375_get_iaicr(chg, &uval);
		if (!ret)
			val->intval = uval;
		return ret;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT: {
		guard(mutex)(&chg->lock);
		val->intval = chg->cur_mivr_uv;
		return 0;
	}
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = mt6375_get_ichg(chg, &uval);
		if (!ret)
			val->intval = uval;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = chg->ichg_max_ua;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = mt6375_get_cv(chg, &uval);
		if (!ret)
			val->intval = uval;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = chg->cv_max_uv;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR: {
		guard(mutex)(&chg->lock);
		val->intval = chg->chg_behaviour;
		return 0;
	}
	default:
		return -EINVAL;
	}
}

static int mt6375_set_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       const union power_supply_propval *val)
{
	struct mt6375_charger *chg = power_supply_get_drvdata(psy);
	int ret;

	guard(mutex)(&chg->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mt6375_set_iaicr(chg, clamp_t(int, val->intval,
						     MT6375_IAICR_MIN_UA,
						     chg->aicr_max_ua));
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mt6375_set_ichg(chg, clamp_t(int, val->intval,
						    MT6375_CC_MIN_UA,
						    chg->ichg_max_ua));
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
			ret = regmap_update_bits(chg->regmap,
						 MT6375_REG_CHG_TOP1,
						 MT6375_CHG_EN_MASK,
						 MT6375_CHG_EN_MASK);
			break;
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
			ret = regmap_update_bits(chg->regmap,
						 MT6375_REG_CHG_TOP1,
						 MT6375_CHG_EN_MASK, 0);
			break;
		default:
			return -EINVAL;
		}
		if (!ret)
			chg->chg_behaviour = val->intval;
		return ret;
	default:
		return -EINVAL;
	}
}

static int mt6375_property_is_writeable(struct power_supply *psy,
					enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return 1;
	default:
		return 0;
	}
}

static void mt6375_external_power_changed(struct power_supply *psy)
{
	struct mt6375_charger *chg = power_supply_get_drvdata(psy);

	mod_delayed_work(system_dfl_wq, &chg->sync_work, msecs_to_jiffies(100));
}

static enum power_supply_property mt6375_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static const struct power_supply_desc mt6375_psy_desc = {
	.name = "mt6375-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS),
	.properties = mt6375_chg_props,
	.num_properties = ARRAY_SIZE(mt6375_chg_props),
	.get_property = mt6375_get_property,
	.set_property = mt6375_set_property,
	.property_is_writeable = mt6375_property_is_writeable,
	.external_power_changed = mt6375_external_power_changed,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

static void mt6375_unreg_notifier(void *data)
{
	struct mt6375_charger *chg = data;

	power_supply_unreg_notifier(&chg->psy_nb);
	cancel_delayed_work_sync(&chg->sync_work);
}

static int mt6375_charger_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6375_charger *chg;
	struct power_supply_config psy_cfg = {};
	int i, irq, ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "failed to get parent regmap\n");

	mutex_init(&chg->lock);
	mutex_init(&chg->adc_lock);
	spin_lock_init(&chg->name_lock);
	INIT_DELAYED_WORK(&chg->sync_work, mt6375_sync_work);
	chg->chg_behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;

	chg->cv_max_uv = 4500000;
	chg->ichg_max_ua = MT6375_CC_MAX_UA;
	chg->aicr_max_ua = 3000000;
	chg->ieoc_ua = 350000;

	device_property_read_u32(dev, "constant-charge-voltage-max-microvolt",
				 &chg->cv_max_uv);
	device_property_read_u32(dev, "constant-charge-current-max-microamp",
				 &chg->ichg_max_ua);
	device_property_read_u32(dev, "input-current-limit-microamp",
				 &chg->aicr_max_ua);
	device_property_read_u32(dev, "charge-term-current-microamp",
				 &chg->ieoc_ua);

	chg->cv_max_uv = clamp(chg->cv_max_uv, MT6375_CV_MIN_UV, MT6375_CV_MAX_UV);
	chg->ichg_max_ua = clamp(chg->ichg_max_ua, MT6375_CC_MIN_UA, MT6375_CC_MAX_UA);
	chg->aicr_max_ua = clamp(chg->aicr_max_ua, MT6375_IAICR_MIN_UA, MT6375_IAICR_MAX_UA);
	chg->ieoc_ua = clamp(chg->ieoc_ua, MT6375_IEOC_MIN_UA, MT6375_IEOC_MAX_UA);

	ret = mt6375_hw_init(chg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize MT6375 charger\n");

	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.drv_data = chg;
	chg->psy = devm_power_supply_register(dev, &mt6375_psy_desc, &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	chg->psy_nb.notifier_call = mt6375_psy_notifier;
	ret = power_supply_reg_notifier(&chg->psy_nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register psy notifier\n");

	ret = devm_add_action_or_reset(dev, mt6375_unreg_notifier, chg);
	if (ret)
		return ret;

	for (i = 0; i < 4; i++) {
		irq = platform_get_irq_optional(pdev, i);
		if (irq <= 0)
			continue;
		ret = devm_request_threaded_irq(dev, irq, NULL, mt6375_chg_irq,
						IRQF_ONESHOT, dev_name(dev), chg);
		if (ret)
			dev_warn(dev, "failed to request irq %d: %d\n", irq, ret);
	}

	queue_delayed_work(system_dfl_wq, &chg->sync_work, msecs_to_jiffies(250));
	platform_set_drvdata(pdev, chg);

	return 0;
}

static const struct of_device_id mt6375_charger_of_match[] = {
	{ .compatible = "mediatek,mt6375-charger" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6375_charger_of_match);

static struct platform_driver mt6375_charger_driver = {
	.driver = {
		.name = "mt6375-charger",
		.of_match_table = mt6375_charger_of_match,
	},
	.probe = mt6375_charger_probe,
};
module_platform_driver(mt6375_charger_driver);

MODULE_DESCRIPTION("MediaTek MT6375 Battery Charger Driver");
MODULE_LICENSE("GPL");

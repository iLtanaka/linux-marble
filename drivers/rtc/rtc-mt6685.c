// SPDX-License-Identifier: GPL-2.0-only
/*
 * Real Time Clock driver for MediaTek MT6685 SPMI clock IC.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/types.h>

/* SCK_TOP clock gating and interrupt status registers (absolute addresses) */
#define MT6685_SCK_TOP_CKPDN_CON0_L_SET		0x515
#define MT6685_SCK_TOP_CKPDN_CON0_L_CLR		0x516
#define MT6685_SCK_TOP_CKPDN_RTC_MCLK		BIT(4)
#define MT6685_SCK_TOP_CKPDN_RTC_32K		BIT(5)
#define MT6685_SCK_TOP_CKPDN_RTC_MASK		(MT6685_SCK_TOP_CKPDN_RTC_MCLK | \
						 MT6685_SCK_TOP_CKPDN_RTC_32K)

#define MT6685_SCK_TOP_INT_STATUS0		0x534
#define MT6685_SCK_TOP_INT_RTC			BIT(0)

/* RTC block default base and 16-bit register offsets */
#define MT6685_RTC_BASE				0x580

#define MT6685_RTC_BBPU				0x08
#define MT6685_RTC_BBPU_KEY			0x4300
#define MT6685_RTC_BBPU_AL_STA			BIT(7)
#define MT6685_RTC_BBPU_CBUSY			BIT(6)
#define MT6685_RTC_BBPU_RELOAD			BIT(5)
#define MT6685_RTC_BBPU_RESET_AL		BIT(3)
#define MT6685_RTC_BBPU_PWREN			BIT(0)

#define MT6685_RTC_IRQ_STA			0x0a
#define MT6685_RTC_IRQ_STA_AL			BIT(0)

#define MT6685_RTC_IRQ_EN			0x0c
#define MT6685_RTC_IRQ_EN_AL			BIT(0)

#define MT6685_RTC_AL_MASK			0x10
#define MT6685_RTC_AL_MASK_DOW			BIT(4)

#define MT6685_RTC_TC_SEC			0x12
#define MT6685_RTC_TC_MIN			0x14
#define MT6685_RTC_TC_HOU			0x16
#define MT6685_RTC_TC_DOM			0x18
#define MT6685_RTC_TC_DOW			0x1a
#define MT6685_RTC_TC_MTH			0x1c
#define MT6685_RTC_TC_YEA			0x1e

#define MT6685_RTC_AL_SEC			0x20
#define MT6685_RTC_AL_MIN			0x22
#define MT6685_RTC_AL_HOU			0x24
#define MT6685_RTC_AL_DOM			0x26
#define MT6685_RTC_AL_DOW			0x28
#define MT6685_RTC_AL_MTH			0x2a
#define MT6685_RTC_AL_YEA			0x2c

#define MT6685_RTC_WRTGR			0x42

#define MT6685_RTC_SEC_MASK			GENMASK(5, 0)
#define MT6685_RTC_MIN_MASK			GENMASK(5, 0)
#define MT6685_RTC_HOU_MASK			GENMASK(4, 0)
#define MT6685_RTC_DOM_MASK			GENMASK(4, 0)
#define MT6685_RTC_DOW_MASK			GENMASK(2, 0)
#define MT6685_RTC_MTH_MASK			GENMASK(3, 0)
#define MT6685_RTC_YEA_MASK			GENMASK(6, 0)

/*
 * Hardware stores year as 7 bits (0..127) anchored at 1968 so leap years align
 * with the Gregorian calendar (2000 == year 32).
 */
#define MT6685_RTC_MIN_YEAR			1968
#define MT6685_RTC_BASE_YEAR			1900
#define MT6685_RTC_NUM_YEARS			128
#define MT6685_RTC_MIN_YEAR_OFFSET		(MT6685_RTC_MIN_YEAR - MT6685_RTC_BASE_YEAR)

#define MT6685_RTC_POLL_DELAY_US		100
#define MT6685_RTC_POLL_TIMEOUT_US		1000000

struct mt6685_rtc {
	struct device *dev;
	struct rtc_device *rtc_dev;
	struct regmap *regmap;
	struct mutex lock;
	u32 addr_base;
	int irq;
};

/*
 * MT6685 RTC registers are 16-bit little-endian pairs over an 8-bit SPMI
 * regmap whose PMIF controller limits each transaction to at most 4 bytes.
 * Issue one 2-byte transfer per 16-bit register so paired writes such as
 * RTC_BBPU (key in high byte, flags in low byte) stay atomic.
 */
static int mt6685_rtc_read16(struct mt6685_rtc *rtc, unsigned int reg, u16 *val)
{
	__le16 raw;
	int ret;

	ret = regmap_bulk_read(rtc->regmap, reg, &raw, sizeof(raw));
	if (ret)
		return ret;

	*val = le16_to_cpu(raw);
	return 0;
}

static int mt6685_rtc_write16(struct mt6685_rtc *rtc, unsigned int reg, u16 val)
{
	__le16 raw = cpu_to_le16(val);

	return regmap_bulk_write(rtc->regmap, reg, &raw, sizeof(raw));
}

static int mt6685_rtc_update_bits16(struct mt6685_rtc *rtc, unsigned int reg,
				    u16 mask, u16 val)
{
	u16 orig, tmp;
	int ret;

	ret = mt6685_rtc_read16(rtc, reg, &orig);
	if (ret)
		return ret;

	tmp = (orig & ~mask) | (val & mask);
	return mt6685_rtc_write16(rtc, reg, tmp);
}

static int mt6685_rtc_clk_enable(struct mt6685_rtc *rtc)
{
	int ret;

	ret = regmap_write(rtc->regmap, MT6685_SCK_TOP_CKPDN_CON0_L_CLR,
			   MT6685_SCK_TOP_CKPDN_RTC_MASK);
	if (ret)
		return ret;

	usleep_range(1000, 1200);
	return 0;
}

static void mt6685_rtc_clk_disable(struct mt6685_rtc *rtc)
{
	regmap_write(rtc->regmap, MT6685_SCK_TOP_CKPDN_CON0_L_SET,
		     MT6685_SCK_TOP_CKPDN_RTC_MASK);
	usleep_range(1000, 1200);
}

static int mt6685_rtc_write_trigger(struct mt6685_rtc *rtc)
{
	u16 bbpu = 0;
	int ret, err = 0;

	ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_WRTGR, 1);
	if (ret)
		return ret;

	ret = read_poll_timeout(mt6685_rtc_read16, err,
				err || !(bbpu & MT6685_RTC_BBPU_CBUSY),
				MT6685_RTC_POLL_DELAY_US,
				MT6685_RTC_POLL_TIMEOUT_US, false,
				rtc, rtc->addr_base + MT6685_RTC_BBPU, &bbpu);
	if (ret) {
		dev_err(rtc->dev, "timed out waiting for WRTGR\n");
		return ret;
	}

	return err;
}

static void mt6685_rtc_clear_top_irq(struct mt6685_rtc *rtc)
{
	unsigned int status = 0;

	if (regmap_read(rtc->regmap, MT6685_SCK_TOP_INT_STATUS0, &status))
		return;
	if (!(status & MT6685_SCK_TOP_INT_RTC))
		return;

	regmap_write(rtc->regmap, MT6685_SCK_TOP_INT_STATUS0,
		     status & MT6685_SCK_TOP_INT_RTC);
	if (regmap_read(rtc->regmap, MT6685_SCK_TOP_INT_STATUS0, &status))
		return;
	if (status & MT6685_SCK_TOP_INT_RTC) {
		/* Allow the 32 kHz RTC IRQ clear to propagate to SCK_TOP. */
		usleep_range(70, 100);
		regmap_write(rtc->regmap, MT6685_SCK_TOP_INT_STATUS0,
			     MT6685_SCK_TOP_INT_RTC);
	}
}

static irqreturn_t mt6685_rtc_irq_handler(int irq, void *data)
{
	struct mt6685_rtc *rtc = data;
	u16 irqsta = 0;
	int ret;

	mutex_lock(&rtc->lock);
	ret = mt6685_rtc_clk_enable(rtc);
	if (ret) {
		mutex_unlock(&rtc->lock);
		return IRQ_NONE;
	}

	/* Reading RTC_IRQ_STA clears latched RTC interrupt status. */
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_IRQ_STA,
				&irqsta);
	if (!ret && (irqsta & MT6685_RTC_IRQ_STA_AL)) {
		mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_BBPU,
				   MT6685_RTC_BBPU_KEY |
				   MT6685_RTC_BBPU_PWREN |
				   MT6685_RTC_BBPU_RESET_AL);
		mt6685_rtc_update_bits16(rtc, rtc->addr_base + MT6685_RTC_IRQ_EN,
					 MT6685_RTC_IRQ_EN_AL, 0);
		mt6685_rtc_write_trigger(rtc);
	}

	mt6685_rtc_clear_top_irq(rtc);
	mt6685_rtc_clk_disable(rtc);
	mutex_unlock(&rtc->lock);

	if (!ret && (irqsta & MT6685_RTC_IRQ_STA_AL)) {
		rtc_update_irq(rtc->rtc_dev, 1, RTC_IRQF | RTC_AF);
		return IRQ_HANDLED;
	}

	return IRQ_NONE;
}

static int mt6685_rtc_read_time_once(struct mt6685_rtc *rtc,
				     struct rtc_time *tm, u16 *sec_after)
{
	u16 bbpu, sec, min, hou, dom, mth, yea;
	int ret;

	/* Latch the 32 kHz counters into the bus-side shadow registers. */
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_BBPU, &bbpu);
	if (ret)
		return ret;

	ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_BBPU,
				 bbpu | MT6685_RTC_BBPU_KEY |
				 MT6685_RTC_BBPU_RELOAD);
	if (ret)
		return ret;

	ret = mt6685_rtc_write_trigger(rtc);
	if (ret)
		return ret;

	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_TC_SEC, &sec);
	if (ret)
		return ret;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_TC_MIN, &min);
	if (ret)
		return ret;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_TC_HOU, &hou);
	if (ret)
		return ret;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_TC_DOM, &dom);
	if (ret)
		return ret;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_TC_MTH, &mth);
	if (ret)
		return ret;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_TC_YEA, &yea);
	if (ret)
		return ret;

	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_TC_SEC,
				sec_after);
	if (ret)
		return ret;

	*sec_after &= MT6685_RTC_SEC_MASK;
	tm->tm_sec = sec & MT6685_RTC_SEC_MASK;
	tm->tm_min = min & MT6685_RTC_MIN_MASK;
	tm->tm_hour = hou & MT6685_RTC_HOU_MASK;
	tm->tm_mday = dom & MT6685_RTC_DOM_MASK;
	tm->tm_mon = (mth & MT6685_RTC_MTH_MASK) - 1;
	tm->tm_year = (yea & MT6685_RTC_YEA_MASK) + MT6685_RTC_MIN_YEAR_OFFSET;

	return 0;
}

static int mt6685_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	u16 sec_after = 0;
	int ret, tries = 5;
	time64_t time;
	s64 days;

	mutex_lock(&rtc->lock);
	ret = mt6685_rtc_clk_enable(rtc);
	if (ret) {
		mutex_unlock(&rtc->lock);
		return ret;
	}

	do {
		ret = mt6685_rtc_read_time_once(rtc, tm, &sec_after);
		if (ret)
			break;
	} while (sec_after < tm->tm_sec && --tries > 0);

	mt6685_rtc_clk_disable(rtc);
	mutex_unlock(&rtc->lock);
	if (ret)
		return ret;

	if (rtc_valid_tm(tm) == 0) {
		time = rtc_tm_to_time64(tm);
		days = div_s64(time, 86400);
		tm->tm_wday = (int)((days + 4) % 7);
		if (tm->tm_wday < 0)
			tm->tm_wday += 7;
	}

	return 0;
}

static int mt6685_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	u16 year;
	int ret;

	if (tm->tm_year < MT6685_RTC_MIN_YEAR_OFFSET ||
	    tm->tm_year >= MT6685_RTC_MIN_YEAR_OFFSET + MT6685_RTC_NUM_YEARS)
		return -EINVAL;

	year = tm->tm_year - MT6685_RTC_MIN_YEAR_OFFSET;

	mutex_lock(&rtc->lock);
	ret = mt6685_rtc_clk_enable(rtc);
	if (ret) {
		mutex_unlock(&rtc->lock);
		return ret;
	}

	ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_TC_SEC,
				 tm->tm_sec & MT6685_RTC_SEC_MASK);
	if (ret)
		goto out;
	ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_TC_MIN,
				 tm->tm_min & MT6685_RTC_MIN_MASK);
	if (ret)
		goto out;
	ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_TC_HOU,
				 tm->tm_hour & MT6685_RTC_HOU_MASK);
	if (ret)
		goto out;
	ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_TC_DOM,
				 tm->tm_mday & MT6685_RTC_DOM_MASK);
	if (ret)
		goto out;
	ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_TC_DOW,
				 (tm->tm_wday + 1) & MT6685_RTC_DOW_MASK);
	if (ret)
		goto out;
	ret = mt6685_rtc_update_bits16(rtc, rtc->addr_base + MT6685_RTC_TC_MTH,
				       MT6685_RTC_MTH_MASK, tm->tm_mon + 1);
	if (ret)
		goto out;
	ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_TC_YEA,
				 year & MT6685_RTC_YEA_MASK);
	if (ret)
		goto out;

	ret = mt6685_rtc_write_trigger(rtc);
out:
	mt6685_rtc_clk_disable(rtc);
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mt6685_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	struct rtc_time *tm = &alm->time;
	u16 irqen, bbpu, sec, min, hou, dom, mth, yea;
	int ret;

	mutex_lock(&rtc->lock);
	ret = mt6685_rtc_clk_enable(rtc);
	if (ret) {
		mutex_unlock(&rtc->lock);
		return ret;
	}

	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_IRQ_EN, &irqen);
	if (ret)
		goto out;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_BBPU, &bbpu);
	if (ret)
		goto out;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_AL_SEC, &sec);
	if (ret)
		goto out;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_AL_MIN, &min);
	if (ret)
		goto out;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_AL_HOU, &hou);
	if (ret)
		goto out;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_AL_DOM, &dom);
	if (ret)
		goto out;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_AL_MTH, &mth);
	if (ret)
		goto out;
	ret = mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_AL_YEA, &yea);
	if (ret)
		goto out;

	alm->enabled = !!(irqen & MT6685_RTC_IRQ_EN_AL);
	alm->pending = !!(bbpu & MT6685_RTC_BBPU_AL_STA);

	tm->tm_sec = sec & MT6685_RTC_SEC_MASK;
	tm->tm_min = min & MT6685_RTC_MIN_MASK;
	tm->tm_hour = hou & MT6685_RTC_HOU_MASK;
	tm->tm_mday = dom & MT6685_RTC_DOM_MASK;
	tm->tm_mon = (mth & MT6685_RTC_MTH_MASK) - 1;
	tm->tm_year = (yea & MT6685_RTC_YEA_MASK) + MT6685_RTC_MIN_YEAR_OFFSET;
out:
	mt6685_rtc_clk_disable(rtc);
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mt6685_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	struct rtc_time *tm = &alm->time;
	u16 year;
	int ret;

	if (tm->tm_year < MT6685_RTC_MIN_YEAR_OFFSET ||
	    tm->tm_year >= MT6685_RTC_MIN_YEAR_OFFSET + MT6685_RTC_NUM_YEARS)
		return -EINVAL;

	year = tm->tm_year - MT6685_RTC_MIN_YEAR_OFFSET;

	mutex_lock(&rtc->lock);
	ret = mt6685_rtc_clk_enable(rtc);
	if (ret) {
		mutex_unlock(&rtc->lock);
		return ret;
	}

	if (alm->enabled) {
		/*
		 * Upper bytes of AL_SEC..AL_YEA carry hardware calibration and
		 * spare bits on MT6685, so preserve all bits outside each mask.
		 */
		ret = mt6685_rtc_update_bits16(rtc,
					       rtc->addr_base + MT6685_RTC_AL_SEC,
					       MT6685_RTC_SEC_MASK, tm->tm_sec);
		if (ret)
			goto out;
		ret = mt6685_rtc_update_bits16(rtc,
					       rtc->addr_base + MT6685_RTC_AL_MIN,
					       MT6685_RTC_MIN_MASK, tm->tm_min);
		if (ret)
			goto out;
		ret = mt6685_rtc_update_bits16(rtc,
					       rtc->addr_base + MT6685_RTC_AL_HOU,
					       MT6685_RTC_HOU_MASK, tm->tm_hour);
		if (ret)
			goto out;
		ret = mt6685_rtc_update_bits16(rtc,
					       rtc->addr_base + MT6685_RTC_AL_DOM,
					       MT6685_RTC_DOM_MASK, tm->tm_mday);
		if (ret)
			goto out;
		ret = mt6685_rtc_update_bits16(rtc,
					       rtc->addr_base + MT6685_RTC_AL_MTH,
					       MT6685_RTC_MTH_MASK, tm->tm_mon + 1);
		if (ret)
			goto out;
		ret = mt6685_rtc_update_bits16(rtc,
					       rtc->addr_base + MT6685_RTC_AL_YEA,
					       MT6685_RTC_YEA_MASK, year);
		if (ret)
			goto out;
		ret = mt6685_rtc_write16(rtc, rtc->addr_base + MT6685_RTC_AL_MASK,
					 MT6685_RTC_AL_MASK_DOW);
		if (ret)
			goto out;
		ret = mt6685_rtc_update_bits16(rtc,
					       rtc->addr_base + MT6685_RTC_IRQ_EN,
					       MT6685_RTC_IRQ_EN_AL,
					       MT6685_RTC_IRQ_EN_AL);
		if (ret)
			goto out;
	} else {
		ret = mt6685_rtc_update_bits16(rtc,
					       rtc->addr_base + MT6685_RTC_IRQ_EN,
					       MT6685_RTC_IRQ_EN_AL, 0);
		if (ret)
			goto out;
	}

	ret = mt6685_rtc_write_trigger(rtc);
out:
	mt6685_rtc_clk_disable(rtc);
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mt6685_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&rtc->lock);
	ret = mt6685_rtc_clk_enable(rtc);
	if (ret) {
		mutex_unlock(&rtc->lock);
		return ret;
	}

	ret = mt6685_rtc_update_bits16(rtc, rtc->addr_base + MT6685_RTC_IRQ_EN,
				       MT6685_RTC_IRQ_EN_AL,
				       enabled ? MT6685_RTC_IRQ_EN_AL : 0);
	if (!ret)
		ret = mt6685_rtc_write_trigger(rtc);

	mt6685_rtc_clk_disable(rtc);
	mutex_unlock(&rtc->lock);
	return ret;
}

static const struct rtc_class_ops mt6685_rtc_ops = {
	.read_time = mt6685_rtc_read_time,
	.set_time = mt6685_rtc_set_time,
	.read_alarm = mt6685_rtc_read_alarm,
	.set_alarm = mt6685_rtc_set_alarm,
	.alarm_irq_enable = mt6685_rtc_alarm_irq_enable,
};

static int mt6685_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6685_rtc *rtc;
	u16 irqsta;
	int ret;

	rtc = devm_kzalloc(dev, sizeof(*rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	rtc->dev = dev;
	rtc->regmap = dev_get_regmap(dev->parent, NULL);
	if (!rtc->regmap)
		return dev_err_probe(dev, -ENODEV, "failed to get parent regmap\n");

	if (device_property_read_u32(dev, "reg", &rtc->addr_base))
		rtc->addr_base = MT6685_RTC_BASE;

	rtc->irq = platform_get_irq(pdev, 0);
	if (rtc->irq < 0)
		return rtc->irq;

	mutex_init(&rtc->lock);
	platform_set_drvdata(pdev, rtc);

	rtc->rtc_dev = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc->rtc_dev))
		return PTR_ERR(rtc->rtc_dev);

	/* Clear any stale alarm status left by the bootloader and gate MCLK. */
	ret = mt6685_rtc_clk_enable(rtc);
	if (ret)
		return ret;
	mt6685_rtc_read16(rtc, rtc->addr_base + MT6685_RTC_IRQ_STA, &irqsta);
	mt6685_rtc_clear_top_irq(rtc);
	mt6685_rtc_clk_disable(rtc);

	ret = devm_request_threaded_irq(dev, rtc->irq, NULL,
					mt6685_rtc_irq_handler, IRQF_ONESHOT,
					dev_name(dev), rtc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request alarm IRQ %d\n",
				     rtc->irq);

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	ret = devm_pm_set_wake_irq(dev, rtc->irq);
	if (ret)
		return ret;

	rtc->rtc_dev->ops = &mt6685_rtc_ops;
	rtc->rtc_dev->range_min = mktime64(MT6685_RTC_MIN_YEAR, 1, 1, 0, 0, 0);
	rtc->rtc_dev->range_max = mktime64(MT6685_RTC_MIN_YEAR +
					   MT6685_RTC_NUM_YEARS - 1,
					   12, 31, 23, 59, 59);

	return devm_rtc_register_device(rtc->rtc_dev);
}

static const struct of_device_id mt6685_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6685-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6685_rtc_of_match);

static struct platform_driver mt6685_rtc_driver = {
	.driver = {
		.name = "mt6685-rtc",
		.of_match_table = mt6685_rtc_of_match,
	},
	.probe = mt6685_rtc_probe,
};
module_platform_driver(mt6685_rtc_driver);

MODULE_DESCRIPTION("Real Time Clock driver for MediaTek MT6685 SPMI clock IC");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6368 PMIC audio codec driver (dual AMIC capture over MTKAIF)
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "mt6368.h"

/* MT6368 SPMI registers */
#define MT6368_HWCID0			0x0008
#define MT6368_GPIO_DIR1		0x008b
#define MT6368_GPIO_DIR2		0x008e
#define MT6368_GPIO_MODE4		0x00c7
#define MT6368_GPIO_MODE4_SET		0x00c8
#define MT6368_GPIO_MODE4_CLR		0x00c9
#define MT6368_GPIO_MODE5		0x00ca
#define MT6368_GPIO_MODE5_SET		0x00cb
#define MT6368_GPIO_MODE5_CLR		0x00cc
#define MT6368_GPIO_MODE6		0x00cd
#define MT6368_GPIO_MODE6_SET		0x00ce
#define MT6368_GPIO_MODE6_CLR		0x00cf
#define MT6368_GPIO_MODE8		0x00d3
#define MT6368_GPIO_MODE8_SET		0x00d4
#define MT6368_GPIO_MODE8_CLR		0x00d5
#define MT6368_GPIO_MODE9		0x00d6
#define MT6368_GPIO_MODE9_SET		0x00d7
#define MT6368_GPIO_MODE9_CLR		0x00d8

#define MT6368_AUD_TOP_CKPDN_CON0	0x230c
#define MT6368_AFE_UL_DL_CON0		0x2388
#define MT6368_AFE_UL_SRC_CON0		0x238a
#define MT6368_AFE_UL_SRC_CON1		0x238b
#define MT6368_AFE_TOP_CON0		0x238e
#define MT6368_AUDIO_TOP_CON0		0x238f
#define MT6368_AFE_ADDA_MTKAIF_CFG0	0x23bc
#define MT6368_AFE_ADDA_MTKAIF_CFG1	0x23bd
#define MT6368_AFE_DCCLK_CFG0		0x23cd
#define MT6368_AFE_DCCLK_CFG1		0x23ce
#define MT6368_AFE_DCCLK_CFG2		0x23cf
#define MT6368_AUDIO_DIG_CFG0		0x23d0
#define MT6368_AUDIO_DIG_CFG1		0x23d1
#define MT6368_AUDIO_DIG_CFG2		0x23d2
#define MT6368_AFE_AUD_PAD_TOP		0x23d3
#define MT6368_AFE_MTKAIF_MUX_CFG0	0x23de

#define MT6368_AUDENC_ANA_CON0		0x2508
#define MT6368_AUDENC_ANA_CON1		0x2509
#define MT6368_AUDENC_ANA_CON2		0x250a
#define MT6368_AUDENC_ANA_CON3		0x250b
#define MT6368_AUDENC_ANA_CON10		0x2512
#define MT6368_AUDENC_ANA_CON21		0x251d
#define MT6368_AUDENC_ANA_CON22		0x251e
#define MT6368_AUDENC_ANA_CON31		0x2527
#define MT6368_AUDENC_ANA_CON32		0x2528
#define MT6368_AUDENC_ANA_CON35		0x252b
#define MT6368_AUDENC_ANA_CON36		0x252c
#define MT6368_AUDENC_ANA_CON47		0x2537
#define MT6368_AUDDEC_ANA_CON26		0x25a2

/* MT6685 clock buffer DCXO audio clock register (SPMI slave 0x9) */
#define MT6685_DCXO_EXTBUF5_CW0		0x079e
#define MT6685_XO_BBCK5_MODE_MASK	0x03
#define MT6685_XO_BBCK5_EN_M		BIT(2)

/* Bit fields */
#define MT6368_AFE_ON			BIT(0)
#define MT6368_UL_SRC_ON		BIT(0)

#define MT6368_PDN_AFE_CTL		BIT(7)
#define MT6368_PDN_ADC_CTL		BIT(5)
#define MT6368_PWR_CLK_DIS_CTL		BIT(2)

#define MT6368_MISO_LOOPBACK		BIT(7)
#define MT6368_PHASE_MODE_MASK		0x7f

#define MT6368_PREAMP_ON		BIT(0)
#define MT6368_PREAMP_DCCEN		BIT(1)
#define MT6368_PREAMP_DCPRECHARGE	BIT(2)
#define MT6368_PREAMP_INPUTSEL_SHIFT	6
#define MT6368_PREAMP_INPUTSEL_MASK	(0x3 << 6)
#define MT6368_PREAMP_GAIN_MASK		0x7

#define MT6368_ADC_PWRUP		BIT(4)
#define MT6368_ADC_INPUTSEL_SHIFT	5
#define MT6368_ADC_INPUTSEL_MASK	(0x3 << 5)

#define MT6368_ADCCLK_RSTB		BIT(0)
#define MT6368_ADCCLK_SEL_MASK		(0x3 << 1)
#define MT6368_ADCCLK_SRC_MASK		(0x3 << 3)
#define MT6368_ADCCLK_GENMODE_SHIFT	5
#define MT6368_ADCCLK_GENMODE_MASK	(0x3 << 5)

#define MT6368_MICBIAS_PWRUP		BIT(0)
#define MT6368_MICBIAS_VREF_SHIFT	4
#define MT6368_MICBIAS_VREF_MASK	(0x7 << 4)
#define MT6368_MICBIAS_2P5V		5

#define MT6368_CLKSQ_EN			BIT(0)
#define MT6368_CLKSQ_IN_SEL_TEST	BIT(1)
#define MT6368_AUDGLB_PWRDN_VA32	BIT(4)

struct mt6368_priv {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *mt6685_regmap;
	struct regulator *vaud18;
	int mtkaif_protocol;
	unsigned int pga_gain_l;
	unsigned int pga_gain_r;
	bool vaud18_enabled;
	bool capture_active;
};

static const DECLARE_TLV_DB_SCALE(mt6368_capture_tlv, 0, 600, 0);

static void mt6368_set_dcxo(struct mt6368_priv *priv, bool enable)
{
	if (!priv->mt6685_regmap)
		return;

	if (enable) {
		regmap_update_bits(priv->mt6685_regmap, MT6685_DCXO_EXTBUF5_CW0,
				   MT6685_XO_BBCK5_MODE_MASK, 0);
		regmap_update_bits(priv->mt6685_regmap, MT6685_DCXO_EXTBUF5_CW0,
				   MT6685_XO_BBCK5_EN_M, MT6685_XO_BBCK5_EN_M);
		usleep_range(400, 450);
	} else {
		regmap_update_bits(priv->mt6685_regmap, MT6685_DCXO_EXTBUF5_CW0,
				   MT6685_XO_BBCK5_EN_M, 0);
	}
}

static void mt6368_set_playback_gpio(struct mt6368_priv *priv)
{
	unsigned int val = 0;

	regmap_read(priv->regmap, MT6368_GPIO_MODE4, &val);
	if ((val & 0x38) != 0x08) {
		regmap_write(priv->regmap, MT6368_GPIO_MODE4_CLR, 0x38);
		regmap_write(priv->regmap, MT6368_GPIO_MODE4_SET, 0x08);
	}
	regmap_write(priv->regmap, MT6368_GPIO_MODE5_CLR, 0x3f);
	regmap_write(priv->regmap, MT6368_GPIO_MODE5_SET, 0x09);
	regmap_write(priv->regmap, MT6368_GPIO_MODE6_CLR, 0x3f);
	regmap_write(priv->regmap, MT6368_GPIO_MODE6_SET, 0x09);
}

static void mt6368_reset_playback_gpio(struct mt6368_priv *priv)
{
	regmap_write(priv->regmap, MT6368_GPIO_MODE5_CLR, 0x3f);
	regmap_write(priv->regmap, MT6368_GPIO_MODE6_CLR, 0x07);
	regmap_update_bits(priv->regmap, MT6368_GPIO_DIR1, 0x7 << 1, 0);
}

static void mt6368_set_capture_gpio(struct mt6368_priv *priv)
{
	regmap_write(priv->regmap, MT6368_GPIO_MODE8_CLR, 0x3f);
	regmap_write(priv->regmap, MT6368_GPIO_MODE8_SET, 0x09);
	regmap_write(priv->regmap, MT6368_GPIO_MODE9_CLR, 0x07);
	regmap_write(priv->regmap, MT6368_GPIO_MODE9_SET, 0x01);
}

static void mt6368_reset_capture_gpio(struct mt6368_priv *priv)
{
	regmap_write(priv->regmap, MT6368_GPIO_MODE8_CLR, 0x3f);
	regmap_write(priv->regmap, MT6368_GPIO_MODE9_CLR, 0x07);
	regmap_update_bits(priv->regmap, MT6368_GPIO_DIR1, 0x7 << 5, 0);
	regmap_update_bits(priv->regmap, MT6368_GPIO_DIR2, 0x3, 0);
}

static void mt6368_set_aud_global_bias(struct mt6368_priv *priv, bool enable)
{
	regmap_update_bits(priv->regmap, MT6368_AUDDEC_ANA_CON26,
			   MT6368_AUDGLB_PWRDN_VA32,
			   enable ? 0 : MT6368_AUDGLB_PWRDN_VA32);
}

static void mt6368_set_clksq(struct mt6368_priv *priv, bool enable)
{
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON47,
			   MT6368_CLKSQ_EN, enable ? MT6368_CLKSQ_EN : 0);
}

static void mt6368_set_topck(struct mt6368_priv *priv, bool enable)
{
	regmap_update_bits(priv->regmap, MT6368_AUD_TOP_CKPDN_CON0,
			   0x66, enable ? 0x00 : 0x66);
}

static void mt6368_mtkaif_tx_enable(struct mt6368_priv *priv)
{
	switch (priv->mtkaif_protocol) {
	case MT6368_MTKAIF_PROTOCOL_2_CLK_P2:
		regmap_write(priv->regmap, MT6368_AFE_ADDA_MTKAIF_CFG0, 0x10);
		regmap_write(priv->regmap, MT6368_AFE_ADDA_MTKAIF_CFG1, 0x02);
		regmap_write(priv->regmap, MT6368_AFE_AUD_PAD_TOP, 0x12);
		regmap_write(priv->regmap, MT6368_AFE_AUD_PAD_TOP, 0x13);
		break;
	case MT6368_MTKAIF_PROTOCOL_2:
		regmap_write(priv->regmap, MT6368_AFE_ADDA_MTKAIF_CFG0, 0x10);
		regmap_write(priv->regmap, MT6368_AFE_ADDA_MTKAIF_CFG1, 0x02);
		regmap_write(priv->regmap, MT6368_AFE_AUD_PAD_TOP, 0x11);
		break;
	default:
		regmap_write(priv->regmap, MT6368_AFE_ADDA_MTKAIF_CFG0, 0x00);
		regmap_write(priv->regmap, MT6368_AFE_AUD_PAD_TOP, 0x11);
		break;
	}
}

static void mt6368_mtkaif_tx_disable(struct mt6368_priv *priv)
{
	regmap_write(priv->regmap, MT6368_AFE_AUD_PAD_TOP, 0x10);
}

int mt6368_set_mtkaif_protocol(struct snd_soc_component *cmpnt,
			       int mtkaif_protocol)
{
	struct mt6368_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	priv->mtkaif_protocol = mtkaif_protocol;
	return 0;
}
EXPORT_SYMBOL_GPL(mt6368_set_mtkaif_protocol);

void mt6368_mtkaif_calibration_enable(struct snd_soc_component *cmpnt)
{
	struct mt6368_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	mt6368_set_playback_gpio(priv);
	mt6368_set_capture_gpio(priv);
	mt6368_mtkaif_tx_enable(priv);
	mt6368_set_dcxo(priv, true);
	mt6368_set_aud_global_bias(priv, true);
	mt6368_set_clksq(priv, true);
	mt6368_set_topck(priv, true);

	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG0,
			   MT6368_MISO_LOOPBACK, MT6368_MISO_LOOPBACK);
	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG1,
			   MT6368_MISO_LOOPBACK, MT6368_MISO_LOOPBACK);
	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG2,
			   MT6368_MISO_LOOPBACK, MT6368_MISO_LOOPBACK);
}
EXPORT_SYMBOL_GPL(mt6368_mtkaif_calibration_enable);

void mt6368_mtkaif_calibration_disable(struct snd_soc_component *cmpnt)
{
	struct mt6368_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG0,
			   MT6368_MISO_LOOPBACK, 0);
	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG1,
			   MT6368_MISO_LOOPBACK, 0);
	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG2,
			   MT6368_MISO_LOOPBACK, 0);

	mt6368_set_topck(priv, false);
	mt6368_set_clksq(priv, false);
	mt6368_set_aud_global_bias(priv, false);
	mt6368_set_dcxo(priv, false);
	mt6368_mtkaif_tx_disable(priv);
	mt6368_reset_playback_gpio(priv);
	mt6368_reset_capture_gpio(priv);
}
EXPORT_SYMBOL_GPL(mt6368_mtkaif_calibration_disable);

void mt6368_set_mtkaif_calibration_phase(struct snd_soc_component *cmpnt,
					 int phase_1, int phase_2, int phase_3)
{
	struct mt6368_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG0,
			   MT6368_PHASE_MODE_MASK, phase_1);
	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG1,
			   MT6368_PHASE_MODE_MASK, phase_2);
	regmap_update_bits(priv->regmap, MT6368_AUDIO_DIG_CFG2,
			   MT6368_PHASE_MODE_MASK, phase_3);
}
EXPORT_SYMBOL_GPL(mt6368_set_mtkaif_calibration_phase);

static int mt6368_capture_power_up(struct mt6368_priv *priv)
{
	unsigned int rc_l = 0, rc_r = 0;
	int ret;

	if (priv->capture_active)
		return 0;

	if (priv->vaud18 && !priv->vaud18_enabled) {
		ret = regulator_enable(priv->vaud18);
		if (ret) {
			dev_err(priv->dev, "failed to enable vaud18: %d\n", ret);
			return ret;
		}
		priv->vaud18_enabled = true;
	}

	/* Enable PMIC audio clocks and global bias */
	mt6368_set_playback_gpio(priv);
	mt6368_set_capture_gpio(priv);
	mt6368_set_dcxo(priv, true);
	mt6368_set_aud_global_bias(priv, true);
	mt6368_set_clksq(priv, true);
	mt6368_set_topck(priv, true);

	/* Ungate digital AFE & ADC clocks */
	regmap_update_bits(priv->regmap, MT6368_AUDIO_TOP_CON0,
			   MT6368_PDN_AFE_CTL | MT6368_PDN_ADC_CTL |
			   MT6368_PWR_CLK_DIS_CTL, 0);
	usleep_range(250, 300);

	/* Enable PMIC AFE */
	regmap_update_bits(priv->regmap, MT6368_AFE_UL_DL_CON0,
			   MT6368_AFE_ON, MT6368_AFE_ON);

	/* Route UL1_CH1 -> MISO0, UL1_CH2 -> MISO1 */
	regmap_write(priv->regmap, MT6368_AFE_MTKAIF_MUX_CFG0, 0x04);

	/* Enable MTKAIF TX */
	mt6368_mtkaif_tx_enable(priv);

	/* Enable UL SRC (AMIC mode) */
	regmap_write(priv->regmap, MT6368_AFE_UL_SRC_CON0, 0x00);
	regmap_write(priv->regmap, MT6368_AFE_UL_SRC_CON1, MT6368_UL_SRC_ON);

	/* Enable DCC 50 kHz clock from 26 MHz */
	regmap_write(priv->regmap, MT6368_AFE_DCCLK_CFG1, 0x03);
	regmap_update_bits(priv->regmap, MT6368_AFE_DCCLK_CFG0, 0xf7, 0x22);
	regmap_update_bits(priv->regmap, MT6368_AFE_DCCLK_CFG0, 0xf7, 0x20);
	regmap_update_bits(priv->regmap, MT6368_AFE_DCCLK_CFG0, 0xf7, 0x21);
	regmap_write(priv->regmap, MT6368_AFE_DCCLK_CFG2, 0x10);

	/* Enable MICBIAS0 (AIN0 main mic) and MICBIAS2 (AIN2 sub mic) at 2.5V */
	regmap_write(priv->regmap, MT6368_AUDENC_ANA_CON32, 0x00);
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON31,
			   MT6368_MICBIAS_VREF_MASK | MT6368_MICBIAS_PWRUP,
			   (MT6368_MICBIAS_2P5V << MT6368_MICBIAS_VREF_SHIFT) |
			   MT6368_MICBIAS_PWRUP);

	regmap_write(priv->regmap, MT6368_AUDENC_ANA_CON36, 0x00);
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON35,
			   MT6368_MICBIAS_VREF_MASK | MT6368_MICBIAS_PWRUP,
			   (MT6368_MICBIAS_2P5V << MT6368_MICBIAS_VREF_SHIFT) |
			   MT6368_MICBIAS_PWRUP);

	/* Enable ADC clock generator: 6.5 MHz (div 4 from 26 MHz) */
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON10,
			   MT6368_ADCCLK_RSTB | MT6368_ADCCLK_SEL_MASK |
			   MT6368_ADCCLK_SRC_MASK | MT6368_ADCCLK_GENMODE_MASK,
			   MT6368_ADCCLK_RSTB |
			   (0x1 << MT6368_ADCCLK_GENMODE_SHIFT));

	/* PGA L (AIN0, DCC mode) and PGA R (AIN2, DCC mode) with precharge */
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON0,
			   MT6368_PREAMP_INPUTSEL_MASK |
			   MT6368_PREAMP_DCPRECHARGE |
			   MT6368_PREAMP_DCCEN | MT6368_PREAMP_ON,
			   (1 << MT6368_PREAMP_INPUTSEL_SHIFT) |
			   MT6368_PREAMP_DCPRECHARGE |
			   MT6368_PREAMP_DCCEN | MT6368_PREAMP_ON);
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON2,
			   MT6368_PREAMP_INPUTSEL_MASK |
			   MT6368_PREAMP_DCPRECHARGE |
			   MT6368_PREAMP_DCCEN | MT6368_PREAMP_ON,
			   (1 << MT6368_PREAMP_INPUTSEL_SHIFT) |
			   MT6368_PREAMP_DCPRECHARGE |
			   MT6368_PREAMP_DCCEN | MT6368_PREAMP_ON);

	/* Select preamplifier -> ADC L / R, apply PGA gain, and power up ADCs */
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON1,
			   MT6368_ADC_INPUTSEL_MASK | MT6368_ADC_PWRUP |
			   MT6368_PREAMP_GAIN_MASK,
			   (2 << MT6368_ADC_INPUTSEL_SHIFT) |
			   MT6368_ADC_PWRUP |
			   (priv->pga_gain_l & MT6368_PREAMP_GAIN_MASK));
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON3,
			   MT6368_ADC_INPUTSEL_MASK | MT6368_ADC_PWRUP |
			   MT6368_PREAMP_GAIN_MASK,
			   (2 << MT6368_ADC_INPUTSEL_SHIFT) |
			   MT6368_ADC_PWRUP |
			   (priv->pga_gain_r & MT6368_PREAMP_GAIN_MASK));

	usleep_range(500, 600);

	/* Reset ADCs if auto-calibration saturated */
	regmap_read(priv->regmap, MT6368_AUDENC_ANA_CON21, &rc_l);
	if (rc_l == 0x00 || rc_l == 0x1f) {
		regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON1,
				   MT6368_ADC_PWRUP, 0);
		regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON1,
				   MT6368_ADC_PWRUP, MT6368_ADC_PWRUP);
	}
	regmap_read(priv->regmap, MT6368_AUDENC_ANA_CON22, &rc_r);
	if (rc_r == 0x00 || rc_r == 0x1f) {
		regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON3,
				   MT6368_ADC_PWRUP, 0);
		regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON3,
				   MT6368_ADC_PWRUP, MT6368_ADC_PWRUP);
	}

	usleep_range(500, 600);

	/* Release DCC precharge */
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON0,
			   MT6368_PREAMP_DCPRECHARGE, 0);
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON2,
			   MT6368_PREAMP_DCPRECHARGE, 0);

	priv->capture_active = true;
	return 0;
}

static void mt6368_capture_power_down(struct mt6368_priv *priv)
{
	if (!priv->capture_active)
		return;

	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON1,
			   MT6368_ADC_PWRUP | MT6368_ADC_INPUTSEL_MASK, 0);
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON3,
			   MT6368_ADC_PWRUP | MT6368_ADC_INPUTSEL_MASK, 0);
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON0,
			   MT6368_PREAMP_ON | MT6368_PREAMP_DCCEN |
			   MT6368_PREAMP_DCPRECHARGE |
			   MT6368_PREAMP_INPUTSEL_MASK, 0);
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON2,
			   MT6368_PREAMP_ON | MT6368_PREAMP_DCCEN |
			   MT6368_PREAMP_DCPRECHARGE |
			   MT6368_PREAMP_INPUTSEL_MASK, 0);

	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON10,
			   MT6368_ADCCLK_RSTB | MT6368_ADCCLK_SEL_MASK |
			   MT6368_ADCCLK_SRC_MASK | MT6368_ADCCLK_GENMODE_MASK,
			   0);

	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON31,
			   MT6368_MICBIAS_PWRUP, 0);
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON35,
			   MT6368_MICBIAS_PWRUP, 0);

	regmap_update_bits(priv->regmap, MT6368_AFE_DCCLK_CFG0, 0xf7, 0x20);
	regmap_update_bits(priv->regmap, MT6368_AFE_DCCLK_CFG0, 0xf7, 0x22);

	regmap_write(priv->regmap, MT6368_AFE_UL_SRC_CON1, 0x00);
	mt6368_mtkaif_tx_disable(priv);

	regmap_update_bits(priv->regmap, MT6368_AFE_UL_DL_CON0,
			   MT6368_AFE_ON, 0);
	regmap_update_bits(priv->regmap, MT6368_AUDIO_TOP_CON0,
			   MT6368_PDN_AFE_CTL | MT6368_PDN_ADC_CTL |
			   MT6368_PWR_CLK_DIS_CTL,
			   MT6368_PDN_AFE_CTL | MT6368_PDN_ADC_CTL |
			   MT6368_PWR_CLK_DIS_CTL);

	mt6368_set_topck(priv, false);
	mt6368_set_clksq(priv, false);
	mt6368_set_aud_global_bias(priv, false);
	mt6368_set_dcxo(priv, false);
	mt6368_reset_capture_gpio(priv);
	mt6368_reset_playback_gpio(priv);

	if (priv->vaud18 && priv->vaud18_enabled) {
		regulator_disable(priv->vaud18);
		priv->vaud18_enabled = false;
	}

	priv->capture_active = false;
}

static int mt6368_capture_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6368_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return mt6368_capture_power_up(priv);
	case SND_SOC_DAPM_POST_PMD:
		mt6368_capture_power_down(priv);
		return 0;
	default:
		return 0;
	}
}

static int mt6368_mic_vol_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6368_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	ucontrol->value.integer.value[0] = priv->pga_gain_l;
	ucontrol->value.integer.value[1] = priv->pga_gain_r;
	return 0;
}

static int mt6368_mic_vol_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6368_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	unsigned int l = clamp_t(long, ucontrol->value.integer.value[0], 0, 4);
	unsigned int r = clamp_t(long, ucontrol->value.integer.value[1], 0, 4);

	if (priv->pga_gain_l == l && priv->pga_gain_r == r)
		return 0;

	priv->pga_gain_l = l;
	priv->pga_gain_r = r;

	if (priv->capture_active) {
		regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON1,
				   MT6368_PREAMP_GAIN_MASK, l);
		regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON3,
				   MT6368_PREAMP_GAIN_MASK, r);
	}
	return 1;
}

static const struct snd_kcontrol_new mt6368_controls[] = {
	SOC_DOUBLE_EXT_TLV("Mic Capture Volume", 0, 0, 1, 4, 0,
			   mt6368_mic_vol_get, mt6368_mic_vol_put,
			   mt6368_capture_tlv),
};

static const struct snd_soc_dapm_widget mt6368_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("AMIC"),
	SND_SOC_DAPM_AIF_OUT_E("AIF1TX", "AIF1 Capture", 0,
			       SND_SOC_NOPM, 0, 0,
			       mt6368_capture_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
};

static const struct snd_soc_dapm_route mt6368_dapm_routes[] = {
	{ "AIF1TX", NULL, "AMIC" },
};

static struct snd_soc_dai_driver mt6368_dai_driver[] = {
	{
		.name = "mt6368-snd-codec-aif1",
		.capture = {
			.stream_name = "AIF1 Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE |
				   SNDRV_PCM_FMTBIT_S24_LE |
				   SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
};

static int mt6368_codec_probe(struct snd_soc_component *cmpnt)
{
	struct mt6368_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	unsigned int hwcid = 0;

	snd_soc_component_init_regmap(cmpnt, priv->regmap);

	/* Audio clock source from internal DCXO */
	regmap_update_bits(priv->regmap, MT6368_AUDENC_ANA_CON47,
			   MT6368_CLKSQ_IN_SEL_TEST, 0);

	regmap_read(priv->regmap, MT6368_HWCID0, &hwcid);
	dev_info(priv->dev, "MT6368 audio codec probed (HWCID0=0x%02x)\n", hwcid);
	return 0;
}

static const struct snd_soc_component_driver mt6368_component_driver = {
	.name = "mtk-codec-mt6368",
	.probe = mt6368_codec_probe,
	.controls = mt6368_controls,
	.num_controls = ARRAY_SIZE(mt6368_controls),
	.dapm_widgets = mt6368_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6368_dapm_widgets),
	.dapm_routes = mt6368_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6368_dapm_routes),
};

static int mt6368_platform_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mt6685_np;
	struct mt6368_priv *priv;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "missing parent regmap\n");

	priv->vaud18 = devm_regulator_get_optional(dev, "vaud18");
	if (IS_ERR(priv->vaud18)) {
		if (PTR_ERR(priv->vaud18) == -ENODEV)
			priv->vaud18 = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(priv->vaud18),
					     "failed to get vaud18\n");
	}

	mt6685_np = of_parse_phandle(dev->of_node, "mediatek,mt6685", 0);
	if (mt6685_np) {
		struct device *mt6685_dev = bus_find_device_by_of_node(
			dev->parent->bus, mt6685_np);
		of_node_put(mt6685_np);
		if (!mt6685_dev)
			return -EPROBE_DEFER;
		priv->mt6685_regmap = dev_get_regmap(mt6685_dev, NULL);
		put_device(mt6685_dev);
		if (!priv->mt6685_regmap)
			return -EPROBE_DEFER;
	}

	priv->mtkaif_protocol = MT6368_MTKAIF_PROTOCOL_2_CLK_P2;
	priv->pga_gain_l = 3; /* +18 dB default */
	priv->pga_gain_r = 3; /* +18 dB default */

	dev_set_drvdata(dev, priv);

	return devm_snd_soc_register_component(dev, &mt6368_component_driver,
					       mt6368_dai_driver,
					       ARRAY_SIZE(mt6368_dai_driver));
}

static const struct of_device_id mt6368_of_match[] = {
	{ .compatible = "mediatek,mt6368-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6368_of_match);

static struct platform_driver mt6368_platform_driver = {
	.driver = {
		.name = "mt6368-sound",
		.of_match_table = mt6368_of_match,
	},
	.probe = mt6368_platform_probe,
};
module_platform_driver(mt6368_platform_driver);

MODULE_DESCRIPTION("MediaTek MT6368 PMIC Audio Codec Driver");
MODULE_LICENSE("GPL");

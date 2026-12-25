// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6897 AFE platform driver (DL0 -> ETDM_OUT4, ADDA_UL0 -> VUL0)
 */

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../common/mtk-afe-fe-dai.h"
#include "../common/mtk-afe-platform-driver.h"
#include "../common/mtk-base-afe.h"
#include "mt6897-afe-common.h"
#include "mt6897-reg.h"

#define MT6897_AFE_PCM_NAME "mt6897-afe-pcm"

/* IPM 2.0 sample rate codes */
enum {
	MT6897_RATE_8K = 0x0,
	MT6897_RATE_11K = 0x1,
	MT6897_RATE_12K = 0x2,
	MT6897_RATE_16K = 0x4,
	MT6897_RATE_22K = 0x5,
	MT6897_RATE_24K = 0x6,
	MT6897_RATE_32K = 0x8,
	MT6897_RATE_44K = 0x9,
	MT6897_RATE_48K = 0xa,
	MT6897_RATE_88K = 0xd,
	MT6897_RATE_96K = 0xe,
	MT6897_RATE_176K = 0x11,
	MT6897_RATE_192K = 0x12,
};

/* ETDM timing rate codes */
enum {
	ETDM_RATE_8K = 0,
	ETDM_RATE_12K = 1,
	ETDM_RATE_16K = 2,
	ETDM_RATE_24K = 3,
	ETDM_RATE_32K = 4,
	ETDM_RATE_48K = 5,
	ETDM_RATE_96K = 7,
	ETDM_RATE_192K = 9,
	ETDM_RATE_11025 = 16,
	ETDM_RATE_22050 = 17,
	ETDM_RATE_44100 = 18,
	ETDM_RATE_88200 = 19,
	ETDM_RATE_176400 = 20,
};

enum {
	ETDM_CLK_SOURCE_APLL = 1,
	ETDM_RELATCH_SEL_APLL = 1,
	ETDM_SLAVE_SEL_ETDMIN4_MASTER = 0,
	ETDM_SLAVE_SEL_ETDMOUT4_MASTER = 8,
};

static unsigned int mt6897_general_rate(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return MT6897_RATE_8K;
	case 11025:
		return MT6897_RATE_11K;
	case 12000:
		return MT6897_RATE_12K;
	case 16000:
		return MT6897_RATE_16K;
	case 22050:
		return MT6897_RATE_22K;
	case 24000:
		return MT6897_RATE_24K;
	case 32000:
		return MT6897_RATE_32K;
	case 44100:
		return MT6897_RATE_44K;
	case 48000:
		return MT6897_RATE_48K;
	case 88200:
		return MT6897_RATE_88K;
	case 96000:
		return MT6897_RATE_96K;
	case 176400:
		return MT6897_RATE_176K;
	case 192000:
		return MT6897_RATE_192K;
	default:
		return MT6897_RATE_48K;
	}
}

static unsigned int mt6897_etdm_rate(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return ETDM_RATE_8K;
	case 11025:
		return ETDM_RATE_11025;
	case 12000:
		return ETDM_RATE_12K;
	case 16000:
		return ETDM_RATE_16K;
	case 22050:
		return ETDM_RATE_22050;
	case 24000:
		return ETDM_RATE_24K;
	case 32000:
		return ETDM_RATE_32K;
	case 44100:
		return ETDM_RATE_44100;
	case 48000:
		return ETDM_RATE_48K;
	case 88200:
		return ETDM_RATE_88200;
	case 96000:
		return ETDM_RATE_96K;
	case 176400:
		return ETDM_RATE_176400;
	case 192000:
		return ETDM_RATE_192K;
	default:
		return ETDM_RATE_48K;
	}
}

static unsigned int mt6897_adda_ul_rate(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return 0;
	case 16000:
		return 1;
	case 32000:
		return 2;
	case 48000:
	default:
		return 3;
	}
}

static int mt6897_afe_apply_pinctrl_locked(struct mt6897_afe_private *priv)
{
	struct pinctrl_state *st;

	if (!priv->pinctrl)
		return 0;

	if (priv->i2s4_pinctrl_on && priv->mtkaif_pinctrl_on)
		st = priv->pinctrl_all;
	else if (priv->i2s4_pinctrl_on)
		st = priv->pinctrl_i2s4;
	else if (priv->mtkaif_pinctrl_on)
		st = priv->pinctrl_mtkaif;
	else
		st = priv->pinctrl_off;

	if (!st)
		return 0;

	return pinctrl_select_state(priv->pinctrl, st);
}

int mt6897_afe_set_mtkaif_pinctrl(struct mtk_base_afe *afe, bool on)
{
	struct mt6897_afe_private *priv = afe->platform_priv;
	int ret;

	mutex_lock(&priv->pinctrl_lock);
	priv->mtkaif_pinctrl_on = on;
	ret = mt6897_afe_apply_pinctrl_locked(priv);
	mutex_unlock(&priv->pinctrl_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6897_afe_set_mtkaif_pinctrl);

static void mt6897_afe_set_i2s4_pinctrl(struct mtk_base_afe *afe, bool on)
{
	struct mt6897_afe_private *priv = afe->platform_priv;

	mutex_lock(&priv->pinctrl_lock);
	priv->i2s4_pinctrl_on = on;
	mt6897_afe_apply_pinctrl_locked(priv);
	mutex_unlock(&priv->pinctrl_lock);
}

static void mt6897_afe_ensure_clocks(struct mtk_base_afe *afe)
{
	struct mt6897_afe_private *priv = afe->platform_priv;
	unsigned int val = 0;

	/* Ungate PERICFG_AO audio clocks (SLV, MST, INTBUS) */
	if (priv->pericfg_ao)
		regmap_write(priv->pericfg_ao, PERICFG_AO_PERAO2_CLR,
			     PERICFG_AO_AUDIO_CLKS_MASK);

	/* Ensure APLL1 (180.6336 MHz) and APLL2 (196.608 MHz) are locked */
	if (priv->apmixedsys) {
		regmap_read(priv->apmixedsys, APMIXED_APLL1_CON0, &val);
		if (!(val & BIT(0))) {
			regmap_update_bits(priv->apmixedsys, APMIXED_APLL1_CON4,
					   BIT(0), BIT(0));
			udelay(5);
			regmap_update_bits(priv->apmixedsys, APMIXED_APLL1_CON4,
					   BIT(1), 0);
			udelay(5);
			regmap_write(priv->apmixedsys, APMIXED_APLL1_CON2,
				     0x6f28bd4c);
			regmap_write(priv->apmixedsys, APMIXED_APLL1_CON3,
				     0x6f28bd4c);
			regmap_update_bits(priv->apmixedsys, APMIXED_APLL1_CON0,
					   BIT(0), BIT(0));
			udelay(25);
		}

		regmap_read(priv->apmixedsys, APMIXED_APLL2_CON0, &val);
		if (!(val & BIT(0))) {
			regmap_update_bits(priv->apmixedsys, APMIXED_APLL2_CON4,
					   BIT(0), BIT(0));
			udelay(5);
			regmap_update_bits(priv->apmixedsys, APMIXED_APLL2_CON4,
					   BIT(1), 0);
			udelay(5);
			regmap_write(priv->apmixedsys, APMIXED_APLL2_CON2,
				     0x78fd5264);
			regmap_write(priv->apmixedsys, APMIXED_APLL2_CON3,
				     0x78fd5264);
			regmap_update_bits(priv->apmixedsys, APMIXED_APLL2_CON0,
					   BIT(0), BIT(0));
			udelay(25);
		}
	}
}

static void mt6897_apll_tuner_enable(struct mtk_base_afe *afe, bool apll2)
{
	if (apll2) {
		regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG,
				   0x0000fff7, 0x00000374);
		regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG, 0x1, 0x1);
		regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
				   AUDIO_APLL2_EN_ON, AUDIO_APLL2_EN_ON);
	} else {
		regmap_update_bits(afe->regmap, AFE_APLL1_TUNER_CFG,
				   0x0000fff7, 0x00000372);
		regmap_update_bits(afe->regmap, AFE_APLL1_TUNER_CFG, 0x1, 0x1);
		regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
				   AUDIO_APLL1_EN_ON, AUDIO_APLL1_EN_ON);
	}
}

static void mt6897_apll_tuner_disable(struct mtk_base_afe *afe, bool apll2)
{
	if (apll2) {
		regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
				   AUDIO_APLL2_EN_ON, 0);
		regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG, 0x1, 0);
	} else {
		regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
				   AUDIO_APLL1_EN_ON, 0);
		regmap_update_bits(afe->regmap, AFE_APLL1_TUNER_CFG, 0x1, 0);
	}
}

static int mt6897_afe_dram_request(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6897_afe_private *priv = afe->platform_priv;
	struct arm_smccc_res res;

	mutex_lock(&priv->dram_lock);
	if (priv->dram_resource_counter == 0)
		arm_smccc_smc(MTK_SIP_AUDIO_CONTROL,
			      MTK_AUDIO_SMC_OP_DRAM_REQUEST,
			      0, 0, 0, 0, 0, 0, &res);
	priv->dram_resource_counter++;
	mutex_unlock(&priv->dram_lock);
	return 0;
}

static int mt6897_afe_dram_release(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6897_afe_private *priv = afe->platform_priv;
	struct arm_smccc_res res;

	mutex_lock(&priv->dram_lock);
	if (priv->dram_resource_counter > 0) {
		priv->dram_resource_counter--;
		if (priv->dram_resource_counter == 0)
			arm_smccc_smc(MTK_SIP_AUDIO_CONTROL,
				      MTK_AUDIO_SMC_OP_DRAM_RELEASE,
				      0, 0, 0, 0, 0, 0, &res);
	}
	mutex_unlock(&priv->dram_lock);
	return 0;
}

static const struct snd_pcm_hardware mt6897_afe_hardware = {
	.info = SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_NO_PERIOD_WAKEUP |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE |
		   SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.period_bytes_min = 256,
	.period_bytes_max = 4 * 48 * 1024,
	.periods_min = 2,
	.periods_max = 256,
	.buffer_bytes_max = 256 * 1024,
	.fifo_size = 0,
};

static int mt6897_fe_trigger(struct snd_pcm_substream *substream, int cmd,
			     struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_pcm_runtime *const runtime = substream->runtime;
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	int id = snd_soc_rtd_to_cpu(rtd, 0)->id;
	struct mtk_base_afe_memif *memif = &afe->memif[id];
	struct mtk_base_afe_irq *irqs = &afe->irqs[memif->irq_usage];
	const struct mtk_base_irq_data *irq_data = irqs->irq_data;
	unsigned int counter = runtime->period_size;
	int fs;
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		ret = mtk_memif_set_enable(afe, id);
		if (ret)
			return ret;

		if (substream->stream == SNDRV_PCM_STREAM_CAPTURE &&
		    (runtime->period_size * 1000) / runtime->rate <= 10)
			udelay(300);

		regmap_update_bits(afe->regmap, irq_data->irq_cnt_reg,
				   irq_data->irq_cnt_maskbit << irq_data->irq_cnt_shift,
				   counter << irq_data->irq_cnt_shift);

		fs = afe->irq_fs(substream, runtime->rate);
		if (fs < 0)
			return fs;

		regmap_update_bits(afe->regmap, irq_data->irq_fs_reg,
				   irq_data->irq_fs_maskbit << irq_data->irq_fs_shift,
				   fs << irq_data->irq_fs_shift);

		if (!runtime->no_period_wakeup) {
			regmap_update_bits(afe->regmap, AFE_IRQ_MCU_EN,
					   BIT(irq_data->id), BIT(irq_data->id));
			regmap_update_bits(afe->regmap, irq_data->irq_en_reg,
					   BIT(irq_data->irq_en_shift),
					   BIT(irq_data->irq_en_shift));
		}
		return 0;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		ret = mtk_memif_set_disable(afe, id);

		regmap_update_bits(afe->regmap, irq_data->irq_en_reg,
				   BIT(irq_data->irq_en_shift), 0);
		regmap_update_bits(afe->regmap, AFE_IRQ_MCU_EN,
				   BIT(irq_data->id), 0);
		regmap_write(afe->regmap, irq_data->irq_clr_reg,
			     BIT(irq_data->irq_clr_shift));
		return ret;

	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops mt6897_fe_dai_ops = {
	.startup = mtk_afe_fe_startup,
	.shutdown = mtk_afe_fe_shutdown,
	.hw_params = mtk_afe_fe_hw_params,
	.hw_free = mtk_afe_fe_hw_free,
	.prepare = mtk_afe_fe_prepare,
	.trigger = mt6897_fe_trigger,
};

/* ETDM_OUT4 / ETDM_IN4 BE DAI (quad AW88394 speakers) */
static int mt6897_i2s4_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6897_afe_private *priv = afe->platform_priv;
	unsigned int rate = params_rate(params);
	unsigned int etdm_rate = mt6897_etdm_rate(rate);
	unsigned int conn_rate = mt6897_general_rate(rate);
	unsigned int width = snd_pcm_format_physical_width(params_format(params));
	unsigned int bit_len = (width > 8) ? (width - 1) : 31;
	unsigned int word_len = (width <= 16) ? 15 : 31;
	unsigned int ch_num = priv->etdm_out4_ch_num ? priv->etdm_out4_ch_num : 4;
	unsigned int fmt = priv->etdm_out4_fmt;

	/* Configure ETDM_IN4 (cowork partner supplying pads BCK/LRCK) */
	regmap_update_bits(afe->regmap, ETDM_IN4_CON1,
			   ETDM_IN_INIT_CNT_MASK | ETDM_IN_INIT_PT_MASK |
			   ETDM_IN_LRCK_RST,
			   (0x5 << ETDM_IN_INIT_CNT_SFT) |
			   (0x3 << ETDM_IN_INIT_PT_SFT) |
			   ETDM_IN_LRCK_RST);
	regmap_update_bits(afe->regmap, ETDM_IN4_CON2,
			   ETDM_IN_CLK_SRC_MASK | ETDM_IN_CK_EN_AUTO |
			   ETDM_IN_MULTI_IP_MODE,
			   (ETDM_CLK_SOURCE_APLL << ETDM_IN_CLK_SRC_SFT) |
			   ETDM_IN_CK_EN_AUTO);
	regmap_update_bits(afe->regmap, ETDM_IN4_CON3,
			   ETDM_IN_FS_TIMING_MASK,
			   etdm_rate << ETDM_IN_FS_TIMING_SFT);
	regmap_update_bits(afe->regmap, ETDM_IN4_CON4,
			   ETDM_IN_RELATCH_1X_MASK,
			   conn_rate << ETDM_IN_RELATCH_1X_SFT);
	regmap_update_bits(afe->regmap, ETDM_IN4_CON8,
			   ETDM_IN_USE_AFIFO | ETDM_IN_AFIFO_MODE_MASK, 0);
	regmap_update_bits(afe->regmap, ETDM_IN4_CON9,
			   ETDM_IN_OUT2LATCH_MASK | 0x3ff,
			   0x6 << ETDM_IN_OUT2LATCH_SFT);
	regmap_update_bits(afe->regmap, ETDM_IN4_CON0,
			   ETDM_IN_FMT_MASK | ETDM_IN_RELATCH_DOM_MASK |
			   ETDM_IN_BIT_LEN_MASK | ETDM_IN_WORD_LEN_MASK |
			   ETDM_IN_CH_NUM_MASK | ETDM_IN_SYNC_MODE_MASK,
			   (fmt << ETDM_IN_FMT_SFT) |
			   (ETDM_RELATCH_SEL_APLL << ETDM_IN_RELATCH_DOM_SFT) |
			   (bit_len << ETDM_IN_BIT_LEN_SFT) |
			   (word_len << ETDM_IN_WORD_LEN_SFT) |
			   ((ch_num - 1) << ETDM_IN_CH_NUM_SFT) |
			   (1 << ETDM_IN_SYNC_MODE_SFT));

	/* Configure ETDM_OUT4 (master timing, 4 slots x 32-bit) */
	regmap_update_bits(afe->regmap, ETDM_OUT4_CON1,
			   ETDM_OUT_INIT_CNT_MASK | ETDM_OUT_INIT_PT_MASK |
			   ETDM_OUT_LRCK_RST,
			   (0x5 << ETDM_OUT_INIT_CNT_SFT) |
			   (0x6 << ETDM_OUT_INIT_PT_SFT) |
			   ETDM_OUT_LRCK_RST);
	regmap_update_bits(afe->regmap, ETDM_OUT4_CON4,
			   ETDM_OUT_FS_TIMING_MASK | ETDM_OUT_CLK_SRC_MASK |
			   ETDM_OUT_RELATCH_EN_MASK,
			   (etdm_rate << ETDM_OUT_FS_TIMING_SFT) |
			   (ETDM_CLK_SOURCE_APLL << ETDM_OUT_CLK_SRC_SFT) |
			   (conn_rate << ETDM_OUT_RELATCH_EN_SFT));
	regmap_update_bits(afe->regmap, ETDM_OUT4_CON0,
			   ETDM_OUT_FMT_MASK | ETDM_OUT_RELATCH_DOM_MASK |
			   ETDM_OUT_BIT_LEN_MASK | ETDM_OUT_WORD_LEN_MASK |
			   ETDM_OUT_CH_NUM_MASK | ETDM_OUT_SYNC_MODE_MASK,
			   (fmt << ETDM_OUT_FMT_SFT) |
			   (ETDM_RELATCH_SEL_APLL << ETDM_OUT_RELATCH_DOM_SFT) |
			   (bit_len << ETDM_OUT_BIT_LEN_SFT) |
			   (word_len << ETDM_OUT_WORD_LEN_SFT) |
			   ((ch_num - 1) << ETDM_OUT_CH_NUM_SFT) |
			   (0 << ETDM_OUT_SYNC_MODE_SFT));

	/* Cowork: ETDM_IN4 slaves to ETDM_OUT4 master */
	regmap_update_bits(afe->regmap, ETDM_4_7_COWORK_CON0,
			   ETDM_OUT4_SLAVE_SEL_MASK | ETDM_IN4_SLAVE_SEL_MASK,
			   (ETDM_SLAVE_SEL_ETDMIN4_MASTER << ETDM_OUT4_SLAVE_SEL_SFT) |
			   (ETDM_SLAVE_SEL_ETDMOUT4_MASTER << ETDM_IN4_SLAVE_SEL_SFT));

	/*
	 * Route stereo DL0 across all 4 TDM slots matching the AW88394 ACF map:
	 *   Slot 0 (O116, 0x35 Spk1) = Left  (DL0_CH1)
	 *   Slot 1 (O117, 0x37 Spk3) = Left  (DL0_CH1)
	 *   Slot 2 (O118, 0x34 Spk0) = Right (DL0_CH2)
	 *   Slot 3 (O119, 0x36 Spk2) = Right (DL0_CH2)
	 */
	regmap_update_bits(afe->regmap, AFE_CONN116_1,
			   BIT(I_DL0_CH1), BIT(I_DL0_CH1));
	regmap_update_bits(afe->regmap, AFE_CONN117_1,
			   BIT(I_DL0_CH1), BIT(I_DL0_CH1));
	regmap_update_bits(afe->regmap, AFE_CONN118_1,
			   BIT(I_DL0_CH2), BIT(I_DL0_CH2));
	regmap_update_bits(afe->regmap, AFE_CONN119_1,
			   BIT(I_DL0_CH2), BIT(I_DL0_CH2));

	return 0;
}

static const struct snd_soc_dai_ops mt6897_i2s4_dai_ops = {
	.hw_params = mt6897_i2s4_hw_params,
};

/* ADDA UL0 BE DAI (MT6368 dual AMIC over MTKAIF) */
static int mt6897_adda_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6897_afe_private *priv = afe->platform_priv;
	unsigned int rate = params_rate(params);
	unsigned int voice_mode = mt6897_adda_ul_rate(rate);
	unsigned int ul_src_con0 = (voice_mode << UL_VOICE_MODE_SFT) |
				   UL_IIR_ON_TMP_CTL;
	int delay_data = 0, delay_cycle = 0;

	/* 35 Hz HPF @ 48 kHz */
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_02_01, 0x00000000);
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_04_03, 0x00003fb8);
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_06_05, 0x3fb80000);
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_08_07, 0x3fb80000);
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_10_09, 0x0000c048);

	/* Configure UL0 SRC (kept off until DAPM power-up / trigger) */
	regmap_write(afe->regmap, AFE_ADDA_UL0_SRC_CON0, ul_src_con0);

	/* MTKAIF protocol 2 clk P2, AMIC mode, calibrated RX phase delay */
	regmap_write(afe->regmap, AFE_MTKAIF0_CFG0,
		     RG_MTKAIF0_RXIF_PROTOCOL2 | RG_MTKAIF0_RXIF_CLKINV);
	regmap_update_bits(afe->regmap, AFE_MTKAIF0_RX_CFG0, BIT(0), 0);

	if (priv->mtkaif_chosen_phase[0] >= 0 &&
	    priv->mtkaif_chosen_phase[1] >= 0) {
		if (priv->mtkaif_phase_cycle[0] >= priv->mtkaif_phase_cycle[1]) {
			delay_data = 0;
			delay_cycle = priv->mtkaif_phase_cycle[0] -
				      priv->mtkaif_phase_cycle[1];
		} else {
			delay_data = 1;
			delay_cycle = priv->mtkaif_phase_cycle[1] -
				      priv->mtkaif_phase_cycle[0];
		}
		regmap_update_bits(afe->regmap, AFE_MTKAIF0_RX_CFG2,
				   RG_MTKAIF0_RXIF_DELAY_DATA_MASK |
				   RG_MTKAIF0_RXIF_DELAY_CYCLE_MASK,
				   (delay_data << RG_MTKAIF0_RXIF_DELAY_DATA_SFT) |
				   ((delay_cycle & 0xf) << RG_MTKAIF0_RXIF_DELAY_CYCLE_SFT));
	}

	/* Route ADDA_UL_CH1/CH2 -> VUL0_CH1/CH2 (O018/O019) */
	regmap_update_bits(afe->regmap, AFE_CONN018_0,
			   BIT(I_ADDA_UL_CH1), BIT(I_ADDA_UL_CH1));
	regmap_update_bits(afe->regmap, AFE_CONN019_0,
			   BIT(I_ADDA_UL_CH2), BIT(I_ADDA_UL_CH2));

	return 0;
}

static const struct snd_soc_dai_ops mt6897_adda_dai_ops = {
	.hw_params = mt6897_adda_hw_params,
};

static int mt6897_i2s4_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6897_afe_set_i2s4_pinctrl(afe, true);
		mt6897_apll_tuner_enable(afe, true);
		regmap_update_bits(afe->regmap, ETDM_IN4_CON0,
				   ETDM_IN_EN, ETDM_IN_EN);
		regmap_update_bits(afe->regmap, ETDM_OUT4_CON0,
				   ETDM_OUT_EN, ETDM_OUT_EN);
		usleep_range(1000, 2000);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(afe->regmap, ETDM_OUT4_CON0, ETDM_OUT_EN, 0);
		regmap_update_bits(afe->regmap, ETDM_IN4_CON0, ETDM_IN_EN, 0);
		regmap_update_bits(afe->regmap, AFE_CONN116_1, BIT(I_DL0_CH1), 0);
		regmap_update_bits(afe->regmap, AFE_CONN117_1, BIT(I_DL0_CH1), 0);
		regmap_update_bits(afe->regmap, AFE_CONN118_1, BIT(I_DL0_CH2), 0);
		regmap_update_bits(afe->regmap, AFE_CONN119_1, BIT(I_DL0_CH2), 0);
		mt6897_apll_tuner_disable(afe, true);
		mt6897_afe_set_i2s4_pinctrl(afe, false);
		break;
	default:
		break;
	}
	return 0;
}

static int mt6897_adda_ul_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6897_afe_set_mtkaif_pinctrl(afe, true);
		regmap_write(afe->regmap, AFE_AUD_PAD_TOP_CFG0, 0xb8);
		regmap_write(afe->regmap, AFE_AUD_PAD_TOP_CFG0, 0xb9);
		regmap_update_bits(afe->regmap, AFE_ADDA_UL0_SRC_CON0,
				   UL_SRC_ON_TMP_CTL, UL_SRC_ON_TMP_CTL);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(afe->regmap, AFE_ADDA_UL0_SRC_CON0,
				   UL_SRC_ON_TMP_CTL, 0);
		udelay(125);
		regmap_write(afe->regmap, AFE_AUD_PAD_TOP_CFG0, 0xb8);
		regmap_update_bits(afe->regmap, AFE_CONN018_0,
				   BIT(I_ADDA_UL_CH1), 0);
		regmap_update_bits(afe->regmap, AFE_CONN019_0,
				   BIT(I_ADDA_UL_CH2), 0);
		mt6897_afe_set_mtkaif_pinctrl(afe, false);
		break;
	default:
		break;
	}
	return 0;
}

static const char *const mt6897_etdm_fmt_texts[] = {
	"I2S", "LJ", "RJ", "EIAJ", "DSP_A", "DSP_B",
};

static const struct soc_enum mt6897_etdm_fmt_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(mt6897_etdm_fmt_texts),
			    mt6897_etdm_fmt_texts);

static int mt6897_etdm_fmt_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6897_afe_private *priv = afe->platform_priv;

	ucontrol->value.enumerated.item[0] = priv->etdm_out4_fmt;
	return 0;
}

static int mt6897_etdm_fmt_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6897_afe_private *priv = afe->platform_priv;
	unsigned int val = ucontrol->value.enumerated.item[0];

	if (val >= ARRAY_SIZE(mt6897_etdm_fmt_texts))
		return -EINVAL;
	priv->etdm_out4_fmt = val;
	return 0;
}

static const struct snd_kcontrol_new mt6897_afe_controls[] = {
	SOC_ENUM_EXT("I2SOUT4 Format", mt6897_etdm_fmt_enum,
		     mt6897_etdm_fmt_get, mt6897_etdm_fmt_put),
};

static const struct snd_soc_dapm_widget mt6897_afe_widgets[] = {
	SND_SOC_DAPM_SUPPLY("I2SOUT4_PWR", SND_SOC_NOPM, 0, 0,
			    mt6897_i2s4_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("ADDA_UL_PWR", SND_SOC_NOPM, 0, 0,
			    mt6897_adda_ul_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
};

static const struct snd_soc_dapm_route mt6897_afe_routes[] = {
	{ "I2SOUT4", NULL, "DL0" },
	{ "I2SOUT4", NULL, "I2SOUT4_PWR" },
	{ "VUL0", NULL, "ADDA_UL" },
	{ "ADDA_UL", NULL, "ADDA_UL_PWR" },
};

#define MT6897_PCM_RATES (SNDRV_PCM_RATE_8000_48000 | \
			  SNDRV_PCM_RATE_88200 | \
			  SNDRV_PCM_RATE_96000)

#define MT6897_PCM_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | \
			    SNDRV_PCM_FMTBIT_S24_LE | \
			    SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mt6897_afe_dais[] = {
	{
		.name = "DL0",
		.id = MT6897_MEMIF_DL0,
		.playback = {
			.stream_name = "DL0",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MT6897_PCM_RATES,
			.formats = MT6897_PCM_FORMATS,
		},
		.ops = &mt6897_fe_dai_ops,
	},
	{
		.name = "VUL0",
		.id = MT6897_MEMIF_VUL0,
		.capture = {
			.stream_name = "VUL0",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000,
			.formats = MT6897_PCM_FORMATS,
		},
		.ops = &mt6897_fe_dai_ops,
	},
	{
		.name = "I2SOUT4",
		.id = MT6897_DAI_I2S_OUT4,
		.playback = {
			.stream_name = "I2SOUT4",
			.channels_min = 1,
			.channels_max = 4,
			.rates = MT6897_PCM_RATES,
			.formats = MT6897_PCM_FORMATS,
		},
		.ops = &mt6897_i2s4_dai_ops,
	},
	{
		.name = "ADDA",
		.id = MT6897_DAI_ADDA,
		.capture = {
			.stream_name = "ADDA_UL",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000,
			.formats = MT6897_PCM_FORMATS,
		},
		.ops = &mt6897_adda_dai_ops,
	},
};

static const struct mtk_base_memif_data mt6897_memif_data[MT6897_MEMIF_NUM] = {
	[MT6897_MEMIF_DL0] = {
		.name = "DL0",
		.id = MT6897_MEMIF_DL0,
		.reg_ofs_base = AFE_DL0_BASE,
		.reg_ofs_cur = AFE_DL0_CUR,
		.reg_ofs_end = AFE_DL0_END,
		.reg_ofs_base_msb = AFE_DL0_BASE_MSB,
		.reg_ofs_cur_msb = AFE_DL0_CUR_MSB,
		.reg_ofs_end_msb = AFE_DL0_END_MSB,
		.fs_reg = AFE_DL0_CON0,
		.fs_shift = DL0_SEL_FS_SFT,
		.fs_maskbit = DL0_SEL_FS_MASK,
		.mono_reg = AFE_DL0_CON0,
		.mono_shift = DL0_MONO_SFT,
		.enable_reg = AFE_DL0_CON0,
		.enable_shift = DL0_ON_SFT,
		.hd_reg = AFE_DL0_CON0,
		.hd_shift = DL0_HD_MODE_SFT,
		.hd_align_reg = AFE_DL0_CON0,
		.hd_align_mshift = DL0_HALIGN_SFT,
		.agent_disable_reg = -1,
		.agent_disable_shift = -1,
		.msb_reg = -1,
		.msb_shift = -1,
		.pbuf_reg = AFE_DL0_CON0,
		.pbuf_mask = DL0_PBUF_SIZE_MASK,
		.pbuf_shift = DL0_PBUF_SIZE_SFT,
		.minlen_reg = AFE_DL0_CON0,
		.minlen_mask = DL0_MINLEN_MASK,
		.minlen_shift = DL0_MINLEN_SFT,
	},
	[MT6897_MEMIF_VUL0] = {
		.name = "VUL0",
		.id = MT6897_MEMIF_VUL0,
		.reg_ofs_base = AFE_VUL0_BASE,
		.reg_ofs_cur = AFE_VUL0_CUR,
		.reg_ofs_end = AFE_VUL0_END,
		.reg_ofs_base_msb = AFE_VUL0_BASE_MSB,
		.reg_ofs_cur_msb = AFE_VUL0_CUR_MSB,
		.reg_ofs_end_msb = AFE_VUL0_END_MSB,
		.fs_reg = AFE_VUL0_CON0,
		.fs_shift = VUL0_SEL_FS_SFT,
		.fs_maskbit = VUL0_SEL_FS_MASK,
		.mono_reg = AFE_VUL0_CON0,
		.mono_shift = VUL0_MONO_SFT,
		.enable_reg = AFE_VUL0_CON0,
		.enable_shift = VUL0_ON_SFT,
		.hd_reg = AFE_VUL0_CON0,
		.hd_shift = VUL0_HD_MODE_SFT,
		.hd_align_reg = AFE_VUL0_CON0,
		.hd_align_mshift = VUL0_HALIGN_SFT,
		.agent_disable_reg = -1,
		.agent_disable_shift = -1,
		.msb_reg = -1,
		.msb_shift = -1,
	},
};

static const struct mtk_base_irq_data mt6897_irq_data[MT6897_IRQ_NUM] = {
	[MT6897_IRQ_0] = {
		.id = 0,
		.irq_cnt_reg = AFE_IRQ0_MCU_CFG1,
		.irq_cnt_shift = AFE_IRQ_CNT_SFT,
		.irq_cnt_maskbit = AFE_IRQ_CNT_MASK,
		.irq_fs_reg = AFE_IRQ0_MCU_CFG0,
		.irq_fs_shift = AFE_IRQ_MCU_FS_SFT,
		.irq_fs_maskbit = AFE_IRQ_MCU_FS_MASK,
		.irq_en_reg = AFE_IRQ0_MCU_CFG0,
		.irq_en_shift = AFE_IRQ_MCU_ON_SFT,
		.irq_clr_reg = AFE_IRQ_MCU_CLR,
		.irq_clr_shift = 0,
		.irq_status_shift = 0,
	},
	[MT6897_IRQ_13] = {
		.id = 13,
		.irq_cnt_reg = AFE_IRQ13_MCU_CFG1,
		.irq_cnt_shift = AFE_IRQ_CNT_SFT,
		.irq_cnt_maskbit = AFE_IRQ_CNT_MASK,
		.irq_fs_reg = AFE_IRQ13_MCU_CFG0,
		.irq_fs_shift = AFE_IRQ_MCU_FS_SFT,
		.irq_fs_maskbit = AFE_IRQ_MCU_FS_MASK,
		.irq_en_reg = AFE_IRQ13_MCU_CFG0,
		.irq_en_shift = AFE_IRQ_MCU_ON_SFT,
		.irq_clr_reg = AFE_IRQ_MCU_CLR,
		.irq_clr_shift = 13,
		.irq_status_shift = 13,
	},
};

static irqreturn_t mt6897_afe_irq_handler(int irq_id, void *dev)
{
	struct mtk_base_afe *afe = dev;
	unsigned int status = 0, mcu_en = 0, status_mcu;
	int i;

	regmap_read(afe->regmap, AFE_IRQ_MCU_EN, &mcu_en);
	regmap_read(afe->regmap, AFE_IRQ_MCU_STATUS, &status);
	status_mcu = status & mcu_en;
	if (!status_mcu)
		return IRQ_NONE;

	for (i = 0; i < MT6897_MEMIF_NUM; i++) {
		struct mtk_base_afe_memif *memif = &afe->memif[i];
		struct mtk_base_afe_irq *irq;

		if (!memif->substream || memif->irq_usage < 0)
			continue;

		irq = &afe->irqs[memif->irq_usage];
		if (status_mcu & BIT(irq->irq_data->irq_status_shift))
			snd_pcm_period_elapsed(memif->substream);
	}

	regmap_write(afe->regmap, AFE_IRQ_MCU_CLR, status_mcu);
	return IRQ_HANDLED;
}

static int mt6897_memif_fs(struct snd_pcm_substream *substream,
			   unsigned int rate)
{
	return mt6897_general_rate(rate);
}

static int mt6897_irq_fs(struct snd_pcm_substream *substream,
			 unsigned int rate)
{
	return mt6897_general_rate(rate);
}

static int mt6897_get_dai_fs(struct mtk_base_afe *afe, int dai_id,
			     unsigned int rate)
{
	return mt6897_general_rate(rate);
}

static int mt6897_get_memif_pbuf_size(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;

	if ((runtime->period_size * 1000) / runtime->rate > 10)
		return 3; /* 256 bytes */
	return 0; /* 32 bytes */
}

static int mt6897_afe_runtime_suspend(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct arm_smccc_res res;
	unsigned int val = 0;

	if (afe->regmap) {
		regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
				   AUDIO_26M_EN_ON, 0);
		regmap_read_poll_timeout(afe->regmap, AUDIO_ENGEN_CON0_MON,
					 val, val == 0, 20, 100000);
		regmap_write(afe->regmap, AFE_IRQ_MCU_CLR, 0xffffffff);
		regmap_write(afe->regmap, AFE_CUSTOM_IRQ_MCU_CLR, 0xffffffff);
	}

	arm_smccc_smc(MTK_SIP_AUDIO_CONTROL, MTK_AUDIO_SMC_OP_SRAM_RELEASE,
		      0, 0, 0, 0, 0, 0, &res);
	return 0;
}

static int mt6897_afe_runtime_resume(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct arm_smccc_res res;

	mt6897_afe_ensure_clocks(afe);

	arm_smccc_smc(MTK_SIP_AUDIO_CONTROL, MTK_AUDIO_SMC_OP_DOMAIN_SIDEBANDS,
		      0, 0, 0, 0, 0, 0, &res);
	arm_smccc_smc(MTK_SIP_AUDIO_CONTROL, MTK_AUDIO_SMC_OP_SRAM_REQUEST,
		      0, 0, 0, 0, 0, 0, &res);

	if (afe->regmap) {
		/* Ungate AP-side AFE module clocks */
		regmap_write(afe->regmap, AUDIO_TOP_CON4, 0x0);
		regmap_write(afe->regmap, AUDIO_TOP_CON0, 0x0);
		regmap_write(afe->regmap, AUDIO_TOP_CON1, 0x0);
		regmap_write(afe->regmap, AUDIO_TOP_CON2, 0x0);
		regmap_write(afe->regmap, AUDIO_TOP_CON3, 0x0);

		/* Enable CBIP interconnect and 8_24 HD alignment */
		regmap_update_bits(afe->regmap, AFE_CBIP_CFG0, BIT(0), BIT(0));
		regmap_update_bits(afe->regmap, AFE_MEMIF_CON0,
				   CPU_HD_ALIGN_MASK, 0);

		/* Enable AFE 26M engine */
		regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
				   AUDIO_26M_EN_ON, AUDIO_26M_EN_ON);
	}
	return 0;
}

static const struct regmap_config mt6897_afe_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = 0x8ffc,
	.cache_type = REGCACHE_NONE,
};

static int mt6897_afe_component_probe(struct snd_soc_component *component)
{
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);

	snd_soc_component_init_regmap(component, afe->regmap);
	return 0;
}

static const struct snd_soc_component_driver mt6897_afe_component = {
	.name = AFE_PCM_NAME,
	.probe = mt6897_afe_component_probe,
	.pointer = mtk_afe_pcm_pointer,
	.pcm_new = mtk_afe_pcm_new,
	.controls = mt6897_afe_controls,
	.num_controls = ARRAY_SIZE(mt6897_afe_controls),
	.dapm_widgets = mt6897_afe_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6897_afe_widgets),
	.dapm_routes = mt6897_afe_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6897_afe_routes),
};

static int mt6897_afe_pcm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_base_afe *afe;
	struct mt6897_afe_private *priv;
	struct arm_smccc_res res;
	int irq_id, ret, i;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		return ret;

	afe = devm_kzalloc(dev, sizeof(*afe), GFP_KERNEL);
	if (!afe)
		return -ENOMEM;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	mutex_init(&afe->irq_alloc_lock);
	mutex_init(&priv->dram_lock);
	mutex_init(&priv->pinctrl_lock);

	afe->dev = dev;
	afe->platform_priv = priv;
	priv->etdm_out4_fmt = 5; /* DSP_B (TDM mode matching AW88394 ACF) */
	priv->etdm_out4_ch_num = 4;
	priv->mtkaif_chosen_phase[0] = -1;
	priv->mtkaif_chosen_phase[1] = -1;
	priv->mtkaif_chosen_phase[2] = -1;

	afe->base_addr = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(afe->base_addr))
		return PTR_ERR(afe->base_addr);

	afe->regmap = devm_regmap_init_mmio(dev, afe->base_addr,
					    &mt6897_afe_regmap_config);
	if (IS_ERR(afe->regmap))
		return PTR_ERR(afe->regmap);

	priv->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "mediatek,topckgen");
	if (IS_ERR(priv->topckgen))
		priv->topckgen = NULL;

	priv->apmixedsys = syscon_regmap_lookup_by_phandle(dev->of_node,
							   "mediatek,apmixedsys");
	if (IS_ERR(priv->apmixedsys))
		priv->apmixedsys = NULL;

	priv->pericfg_ao = syscon_regmap_lookup_by_phandle(dev->of_node,
							   "mediatek,pericfg-ao");
	if (IS_ERR(priv->pericfg_ao))
		priv->pericfg_ao = NULL;

	priv->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(priv->pinctrl)) {
		priv->pinctrl = NULL;
	} else {
		priv->pinctrl_off = pinctrl_lookup_state(priv->pinctrl, "off");
		if (IS_ERR(priv->pinctrl_off))
			priv->pinctrl_off = NULL;
		priv->pinctrl_i2s4 = pinctrl_lookup_state(priv->pinctrl, "i2s4");
		if (IS_ERR(priv->pinctrl_i2s4))
			priv->pinctrl_i2s4 = NULL;
		priv->pinctrl_mtkaif = pinctrl_lookup_state(priv->pinctrl, "mtkaif");
		if (IS_ERR(priv->pinctrl_mtkaif))
			priv->pinctrl_mtkaif = NULL;
		priv->pinctrl_all = pinctrl_lookup_state(priv->pinctrl, "all");
		if (IS_ERR(priv->pinctrl_all))
			priv->pinctrl_all = NULL;
		mt6897_afe_apply_pinctrl_locked(priv);
	}

	/* Initialize memifs */
	afe->memif_size = MT6897_MEMIF_NUM;
	afe->memif = devm_kcalloc(dev, afe->memif_size, sizeof(*afe->memif),
				  GFP_KERNEL);
	if (!afe->memif)
		return -ENOMEM;

	for (i = 0; i < afe->memif_size; i++) {
		afe->memif[i].data = &mt6897_memif_data[i];
		afe->memif[i].irq_usage = i;
		afe->memif[i].const_irq = 1;
	}

	/* Initialize IRQs */
	afe->irqs_size = MT6897_IRQ_NUM;
	afe->irqs = devm_kcalloc(dev, afe->irqs_size, sizeof(*afe->irqs),
				 GFP_KERNEL);
	if (!afe->irqs)
		return -ENOMEM;

	for (i = 0; i < afe->irqs_size; i++) {
		afe->irqs[i].irq_data = &mt6897_irq_data[i];
		afe->irqs[i].irq_occupyed = 1;
	}

	afe->mtk_afe_hardware = &mt6897_afe_hardware;
	afe->memif_32bit_supported = 1;
	afe->memif_fs = mt6897_memif_fs;
	afe->irq_fs = mt6897_irq_fs;
	afe->get_dai_fs = mt6897_get_dai_fs;
	afe->get_memif_pbuf_size = mt6897_get_memif_pbuf_size;
	afe->request_dram_resource = mt6897_afe_dram_request;
	afe->release_dram_resource = mt6897_afe_dram_release;
	afe->runtime_suspend = mt6897_afe_runtime_suspend;
	afe->runtime_resume = mt6897_afe_runtime_resume;

	platform_set_drvdata(pdev, afe);

	irq_id = platform_get_irq(pdev, 0);
	if (irq_id < 0)
		return irq_id;

	ret = devm_request_irq(dev, irq_id, mt6897_afe_irq_handler,
			       IRQF_TRIGGER_NONE, "mt6897-afe", afe);
	if (ret)
		return ret;

	arm_smccc_smc(MTK_SIP_AUDIO_CONTROL, MTK_AUDIO_SMC_OP_INIT,
		      0, 0, 0, 0, 0, 0, &res);

	pm_runtime_enable(dev);
	if (!pm_runtime_enabled(dev)) {
		ret = mt6897_afe_runtime_resume(dev);
		if (ret)
			return ret;
	}

	ret = devm_snd_soc_register_component(dev, &mt6897_afe_component,
					      mt6897_afe_dais,
					      ARRAY_SIZE(mt6897_afe_dais));
	if (ret) {
		pm_runtime_disable(dev);
		return ret;
	}

	dev_info(dev, "MT6897 AFE audio controller probed\n");
	return 0;
}

static void mt6897_afe_pcm_remove(struct platform_device *pdev)
{
	pm_runtime_disable(&pdev->dev);
}

static const struct dev_pm_ops mt6897_afe_pm_ops = {
	SET_RUNTIME_PM_OPS(mt6897_afe_runtime_suspend,
			   mt6897_afe_runtime_resume, NULL)
};

static const struct of_device_id mt6897_afe_of_match[] = {
	{ .compatible = "mediatek,mt6897-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6897_afe_of_match);

static struct platform_driver mt6897_afe_pcm_driver = {
	.driver = {
		.name = MT6897_AFE_PCM_NAME,
		.of_match_table = mt6897_afe_of_match,
		.pm = &mt6897_afe_pm_ops,
	},
	.probe = mt6897_afe_pcm_probe,
	.remove = mt6897_afe_pcm_remove,
};
module_platform_driver(mt6897_afe_pcm_driver);

MODULE_DESCRIPTION("MediaTek MT6897 AFE Audio Platform Driver");
MODULE_LICENSE("GPL");

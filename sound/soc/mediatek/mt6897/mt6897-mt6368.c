// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6897 + MT6368 + quad AW88394/AW88395 ALSA SoC machine driver
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../common/mtk-afe-platform-driver.h"
#include "../../codecs/mt6368.h"
#include "mt6897-afe-common.h"
#include "mt6897-reg.h"

#define MT6897_MTKAIF_MAX_PHASE 42

static int mt6897_mt6368_mtkaif_calibration(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *afe_cmpnt =
		snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct snd_soc_component *codec_cmpnt =
		snd_soc_rtdcom_lookup(rtd, "mtk-codec-mt6368");
	struct mtk_base_afe *afe;
	struct mt6897_afe_private *priv;
	int phase, counter;
	int test_done_1, test_done_2;
	int cycle_1, cycle_2;
	int prev_cycle_1 = -1, prev_cycle_2 = -1;
	unsigned int monitor = 0;
	bool ok = true;

	if (!afe_cmpnt || !codec_cmpnt)
		return -ENODEV;

	afe = snd_soc_component_get_drvdata(afe_cmpnt);
	priv = afe->platform_priv;
	if (!priv->topckgen)
		return 0;

	pm_runtime_get_sync(afe->dev);
	mt6897_afe_set_mtkaif_pinctrl(afe, true);
	mt6368_mtkaif_calibration_enable(codec_cmpnt);

	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP_CFG0, 0xff, 0xb8);
	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP_CFG0, 0xff, 0xb9);
	regmap_update_bits(priv->topckgen, TOPCKGEN_CKSYS_AUD_TOP_CFG,
			   0xffff, 0x4);

	priv->mtkaif_chosen_phase[0] = -1;
	priv->mtkaif_chosen_phase[1] = -1;
	priv->mtkaif_chosen_phase[2] = -1;

	for (phase = 0; phase <= MT6897_MTKAIF_MAX_PHASE && ok; phase++) {
		mt6368_set_mtkaif_calibration_phase(codec_cmpnt,
						    phase, phase, phase);
		regmap_update_bits(priv->topckgen, TOPCKGEN_CKSYS_AUD_TOP_CFG,
				   0x1, 0x1);

		test_done_1 = 0;
		test_done_2 = 0;
		cycle_1 = -1;
		cycle_2 = -1;
		counter = 0;

		while (test_done_1 == 0 || test_done_2 == 0) {
			regmap_read(priv->topckgen, TOPCKGEN_CKSYS_AUD_TOP_MON,
				    &monitor);
			if (!test_done_1)
				test_done_1 = (monitor >> 28) & 0x1;
			if (!test_done_2)
				test_done_2 = (monitor >> 29) & 0x1;
			if (test_done_1)
				cycle_1 = monitor & 0xf;
			if (test_done_2)
				cycle_2 = (monitor >> 4) & 0xf;

			if (++counter > 10000) {
				dev_warn(afe->dev,
					 "MTKAIF calibration timeout (mon=0x%08x)\n",
					 monitor);
				ok = false;
				break;
			}
		}

		if (phase == 0) {
			prev_cycle_1 = cycle_1;
			prev_cycle_2 = cycle_2;
		}

		if (cycle_1 != prev_cycle_1 && priv->mtkaif_chosen_phase[0] < 0) {
			priv->mtkaif_chosen_phase[0] = phase - 1;
			priv->mtkaif_phase_cycle[0] = prev_cycle_1;
		}
		if (cycle_2 != prev_cycle_2 && priv->mtkaif_chosen_phase[1] < 0) {
			priv->mtkaif_chosen_phase[1] = phase - 1;
			priv->mtkaif_phase_cycle[1] = prev_cycle_2;
		}

		regmap_update_bits(priv->topckgen, TOPCKGEN_CKSYS_AUD_TOP_CFG,
				   0x1, 0x0);
	}

	mt6368_set_mtkaif_calibration_phase(codec_cmpnt,
		priv->mtkaif_chosen_phase[0] < 0 ? 0 : priv->mtkaif_chosen_phase[0],
		priv->mtkaif_chosen_phase[1] < 0 ? 0 : priv->mtkaif_chosen_phase[1],
		0);

	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP_CFG0, 0xff, 0xb8);
	mt6368_mtkaif_calibration_disable(codec_cmpnt);
	mt6897_afe_set_mtkaif_pinctrl(afe, false);
	pm_runtime_put(afe->dev);

	dev_info(afe->dev,
		 "MTKAIF calibration done: phase[0]=%d (cyc=%d) phase[1]=%d (cyc=%d)\n",
		 priv->mtkaif_chosen_phase[0], priv->mtkaif_phase_cycle[0],
		 priv->mtkaif_chosen_phase[1], priv->mtkaif_phase_cycle[1]);
	return 0;
}

static int mt6897_mt6368_adda_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *codec_cmpnt =
		snd_soc_rtdcom_lookup(rtd, "mtk-codec-mt6368");
	struct snd_soc_component *afe_cmpnt =
		snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct mtk_base_afe *afe;
	struct mt6897_afe_private *priv;

	if (!codec_cmpnt || !afe_cmpnt)
		return -ENODEV;

	afe = snd_soc_component_get_drvdata(afe_cmpnt);
	priv = afe->platform_priv;
	priv->mtkaif_protocol = MT6368_MTKAIF_PROTOCOL_2_CLK_P2;
	mt6368_set_mtkaif_protocol(codec_cmpnt, MT6368_MTKAIF_PROTOCOL_2_CLK_P2);

	return mt6897_mt6368_mtkaif_calibration(rtd);
}

static int mt6897_i2s4_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
					  struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
						      SNDRV_PCM_HW_PARAM_RATE);

	snd_mask_reset_range(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT),
			     0, SNDRV_PCM_FORMAT_LAST);
	params_set_format(params, SNDRV_PCM_FORMAT_S32_LE);

	/* Stock AW88394 ACF profiles run at 48 kHz TDM4S 32-bit */
	rate->min = 48000;
	rate->max = 48000;
	return 0;
}

SND_SOC_DAILINK_DEFS(fe_playback,
	DAILINK_COMP_ARRAY(COMP_CPU("DL0")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(fe_capture,
	DAILINK_COMP_ARRAY(COMP_CPU("VUL0")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be_i2s4,
	DAILINK_COMP_ARRAY(COMP_CPU("I2SOUT4")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be_adda,
	DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link mt6897_mt6368_dai_links[] = {
	{
		.name = "Speakers",
		.stream_name = "Speakers Playback",
		.trigger = {
			SND_SOC_DPCM_TRIGGER_PRE,
			SND_SOC_DPCM_TRIGGER_PRE,
		},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(fe_playback),
	},
	{
		.name = "Microphones",
		.stream_name = "Microphones Capture",
		.trigger = {
			SND_SOC_DPCM_TRIGGER_PRE,
			SND_SOC_DPCM_TRIGGER_PRE,
		},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(fe_capture),
	},
	{
		.name = "I2SOUT4",
		.no_pcm = 1,
		.playback_only = 1,
		.ignore_suspend = 1,
		.ignore_pmdown_time = 1,
		.be_hw_params_fixup = mt6897_i2s4_be_hw_params_fixup,
		SND_SOC_DAILINK_REG(be_i2s4),
	},
	{
		.name = "ADDA",
		.no_pcm = 1,
		.capture_only = 1,
		.ignore_suspend = 1,
		.init = mt6897_mt6368_adda_init,
		SND_SOC_DAILINK_REG(be_adda),
	},
};

static struct snd_soc_card mt6897_mt6368_card = {
	.name = "mt6897-mt6368",
	.driver_name = "mt6897_mt6368",
	.owner = THIS_MODULE,
	.dai_link = mt6897_mt6368_dai_links,
	.num_links = ARRAY_SIZE(mt6897_mt6368_dai_links),
};

static int mt6897_mt6368_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *platform_np, *pmic_np;
	struct snd_soc_dai_link_component *spk_codecs;
	struct snd_soc_dai_link *link;
	int num_spk, i, ret;

	platform_np = of_parse_phandle(np, "mediatek,platform", 0);
	if (!platform_np)
		return dev_err_probe(dev, -EINVAL, "missing mediatek,platform\n");

	pmic_np = of_parse_phandle(np, "mediatek,pmic-codec", 0);
	if (!pmic_np) {
		of_node_put(platform_np);
		return dev_err_probe(dev, -EINVAL, "missing mediatek,pmic-codec\n");
	}

	num_spk = of_count_phandle_with_args(np, "mediatek,speaker-codecs", NULL);
	if (num_spk <= 0) {
		of_node_put(pmic_np);
		of_node_put(platform_np);
		return dev_err_probe(dev, -EINVAL, "missing mediatek,speaker-codecs\n");
	}

	spk_codecs = devm_kcalloc(dev, num_spk, sizeof(*spk_codecs), GFP_KERNEL);
	if (!spk_codecs) {
		of_node_put(pmic_np);
		of_node_put(platform_np);
		return -ENOMEM;
	}

	for (i = 0; i < num_spk; i++) {
		spk_codecs[i].of_node = of_parse_phandle(np,
							 "mediatek,speaker-codecs",
							 i);
		if (!spk_codecs[i].of_node) {
			ret = -EINVAL;
			goto err_put;
		}
		spk_codecs[i].dai_name = "aw88395-aif";
	}

	mt6897_mt6368_card.dev = dev;
	ret = snd_soc_of_parse_card_name(&mt6897_mt6368_card, "model");
	if (ret)
		goto err_put;

	for_each_card_prelinks(&mt6897_mt6368_card, i, link) {
		link->cpus->of_node = platform_np;
		link->platforms->of_node = platform_np;
		if (strcmp(link->name, "I2SOUT4") == 0) {
			link->codecs = spk_codecs;
			link->num_codecs = num_spk;
		} else if (strcmp(link->name, "ADDA") == 0) {
			link->codecs->of_node = pmic_np;
			link->codecs->dai_name = "mt6368-snd-codec-aif1";
		}
	}

	ret = devm_snd_soc_register_card(dev, &mt6897_mt6368_card);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register sound card\n");
		goto err_put;
	}

	return 0;

err_put:
	for (i = 0; i < num_spk; i++)
		of_node_put(spk_codecs[i].of_node);
	of_node_put(pmic_np);
	of_node_put(platform_np);
	return ret;
}

static const struct of_device_id mt6897_mt6368_of_match[] = {
	{ .compatible = "mediatek,mt6897-mt6368-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6897_mt6368_of_match);

static struct platform_driver mt6897_mt6368_driver = {
	.driver = {
		.name = "mt6897-mt6368-sound",
		.of_match_table = mt6897_mt6368_of_match,
	},
	.probe = mt6897_mt6368_probe,
};
module_platform_driver(mt6897_mt6368_driver);

MODULE_DESCRIPTION("MediaTek MT6897 + MT6368 + AW88395 ALSA SoC Machine Driver");
MODULE_LICENSE("GPL");

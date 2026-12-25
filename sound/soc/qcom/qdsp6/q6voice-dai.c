// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold
/*
 * Front end DAIs for voice calls. No audio passes through the PCM devices:
 * opening and preparing both directions connects the call to the back ends
 * they are routed to (userspace: q6voiced).
 */

#include <linux/limits.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/soc-dpcm.h>
#include <sound/tlv.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include <dt-bindings/sound/qcom,q6voice.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice.h"
#include "q6voice-common.h"

struct q6voice_dai_data {
	struct q6voice *v;
	/* Prepared front ends, protected by the card's DPCM mutex */
	struct snd_soc_pcm_runtime *fe[Q6VOICE_PATH_COUNT][2];
};

static enum q6voice_path_type q6voice_dai_path(unsigned int dai_id)
{
	return dai_id == VOICEMMODE1 ? Q6VOICE_PATH_VOICEMMODE1 : Q6VOICE_PATH_VOICE;
}

/* The back end the front end is connected to, with its actual format */
static int q6voice_find_port(struct snd_soc_pcm_runtime *fe, int stream,
			     struct q6voice_port *port)
{
	struct snd_soc_dpcm *dpcm;

	for_each_dpcm_be(fe, stream, dpcm) {
		struct snd_soc_pcm_runtime *be = dpcm->be;
		struct snd_soc_dpcm_runtime *rt = &be->dpcm[stream];
		int id;

		if (rt->state < SND_SOC_DPCM_STATE_PREPARE ||
		    rt->state >= SND_SOC_DPCM_STATE_HW_FREE)
			continue;

		id = q6afe_get_port_id(snd_soc_rtd_to_cpu(be, 0)->id);
		if (id < 0)
			continue;

		port->port_id = id;
		port->channels = params_channels(&rt->hw_params);
		port->bits = params_width(&rt->hw_params);
		port->rate = params_rate(&rt->hw_params);
		return 0;
	}

	return -ENOENT;
}

static int q6voice_dai_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct q6voice_dai_data *data = snd_soc_dai_get_drvdata(dai);
	enum q6voice_path_type path = q6voice_dai_path(dai->driver->id);
	struct snd_soc_pcm_runtime *fe = snd_soc_substream_to_rtd(substream);
	struct q6voice_port port;
	int ret;

	ret = q6voice_find_port(fe, substream->stream, &port);
	if (ret) {
		dev_err(dai->dev, "%s: no port routed to the voice path\n", dai->name);
		return ret;
	}

	data->fe[path][substream->stream] = fe;

	return q6voice_start(data->v, path, substream->stream, &port);
}

static int q6voice_dai_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct q6voice_dai_data *data = snd_soc_dai_get_drvdata(dai);
	enum q6voice_path_type path = q6voice_dai_path(dai->driver->id);

	data->fe[path][substream->stream] = NULL;
	q6voice_stop(data->v, path, substream->stream);

	return 0;
}

static const struct snd_soc_dai_ops q6voice_dai_ops = {
	.prepare = q6voice_dai_prepare,
	.hw_free = q6voice_dai_hw_free,
};

/* The constraints don't matter, no samples are transferred */
#define Q6VOICE_STREAM(_name)				\
	{						\
		.stream_name = _name,			\
		.formats = SNDRV_PCM_FMTBIT_S16_LE,	\
		.rates = SNDRV_PCM_RATE_8000,		\
		.rate_min = 8000,			\
		.rate_max = 8000,			\
		.channels_min = 1,			\
		.channels_max = 1,			\
	}

/* Indexed by the IDs in dt-bindings/sound/qcom,q6voice.h */
static struct snd_soc_dai_driver q6voice_dais[] = {
	{
		.id = CS_VOICE,
		.name = "CS-VOICE",
		.playback = Q6VOICE_STREAM("CS-VOICE Playback"),
		.capture = Q6VOICE_STREAM("CS-VOICE Capture"),
		.ops = &q6voice_dai_ops,
	},
	{
		.id = VOICEMMODE1,
		.name = "VOICEMMODE1",
		.playback = Q6VOICE_STREAM("VOICEMMODE1 Playback"),
		.capture = Q6VOICE_STREAM("VOICEMMODE1 Capture"),
		.ops = &q6voice_dai_ops,
	},
};

static const struct snd_pcm_hardware q6voice_dai_hardware = {
	.info =			SNDRV_PCM_INFO_INTERLEAVED,
	.buffer_bytes_max =	4096 * 2,
	.period_bytes_min =	2048,
	.period_bytes_max =	4096,
	.periods_min =		2,
	.periods_max =		4,
};

static int q6voice_dai_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	substream->runtime->hw = q6voice_dai_hardware;
	return 0;
}

/* Routes changed: move running calls to the ports they are connected to now */
static void q6voice_dai_update(struct snd_soc_component *component)
{
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(component);
	struct snd_soc_card *card = component->card;
	int path, stream;

	if (!card)
		return;

	snd_soc_dpcm_mutex_lock(card);
	for (path = 0; path < Q6VOICE_PATH_COUNT; path++) {
		for (stream = 0; stream < 2; stream++) {
			struct snd_soc_pcm_runtime *fe = data->fe[path][stream];
			struct q6voice_port port;

			if (!fe)
				continue;

			if (q6voice_find_port(fe, stream, &port))
				q6voice_stop(data->v, path, stream);
			else
				q6voice_start(data->v, path, stream, &port);
		}
	}
	snd_soc_dpcm_mutex_unlock(card);
}

static int q6voice_put_mixer(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_to_dapm(kcontrol);
	int ret;

	ret = snd_soc_dapm_put_volsw(kcontrol, ucontrol);
	if (ret > 0)
		q6voice_dai_update(snd_soc_dapm_to_component(dapm));

	return ret;
}

static int q6voice_get_topology_ctl(struct snd_kcontrol *kcontrol,
				    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(c);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;

	ucontrol->value.integer.value[0] =
		q6voice_get_topology(data->v, q6voice_dai_path(mc->reg), mc->shift);

	return 0;
}

static int q6voice_put_topology_ctl(struct snd_kcontrol *kcontrol,
				    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(c);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;
	enum q6voice_path_type path = q6voice_dai_path(mc->reg);
	long val = ucontrol->value.integer.value[0];

	if (val < 0 || val > S32_MAX)
		return -EINVAL;
	if (q6voice_get_topology(data->v, path, mc->shift) == val)
		return 0;

	/* Used from the next call on */
	q6voice_set_topology(data->v, path, mc->shift, val);

	return 1;
}

static int q6voice_get_mute_ctl(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(c);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;

	ucontrol->value.integer.value[0] =
		q6voice_get_mute(data->v, q6voice_dai_path(mc->reg), mc->shift);

	return 0;
}

static int q6voice_put_mute_ctl(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(c);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;

	return q6voice_set_mute(data->v, q6voice_dai_path(mc->reg), mc->shift,
				ucontrol->value.integer.value[0]);
}

/* The same TX mute, the other way round: a capture switch, on when heard */
static int q6voice_get_capture_switch(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(c);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;

	ucontrol->value.integer.value[0] =
		!q6voice_get_mute(data->v, q6voice_dai_path(mc->reg), true);
	return 0;
}

static int q6voice_put_capture_switch(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(c);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;

	return q6voice_set_mute(data->v, q6voice_dai_path(mc->reg), true,
				!ucontrol->value.integer.value[0]);
}

static int q6voice_get_volume_ctl(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(c);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;

	ucontrol->value.integer.value[0] =
		q6voice_get_volume(data->v, q6voice_dai_path(mc->reg));
	return 0;
}

static int q6voice_put_volume_ctl(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice_dai_data *data = snd_soc_component_get_drvdata(c);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;
	long val = ucontrol->value.integer.value[0];

	if (val < 0 || val > Q6VOICE_VOLUME_MAX)
		return -EINVAL;

	return q6voice_set_volume(data->v, q6voice_dai_path(mc->reg), val);
}

static const DECLARE_TLV_DB_SCALE(q6voice_volume_tlv, -2100, 300, 0);

static const struct snd_kcontrol_new q6voice_controls[] = {
	SOC_SINGLE_EXT("VoiceMMode1 TX Mute", VOICEMMODE1, 1, 1, 0,
		       q6voice_get_mute_ctl, q6voice_put_mute_ctl),
	SOC_SINGLE_EXT("VoiceMMode1 RX Mute", VOICEMMODE1, 0, 1, 0,
		       q6voice_get_mute_ctl, q6voice_put_mute_ctl),
	/* For UCM's CaptureSwitch and PlaybackVolume */
	SOC_SINGLE_EXT("VoiceMMode1 Capture Switch", VOICEMMODE1, 1, 1, 0,
		       q6voice_get_capture_switch, q6voice_put_capture_switch),
	SOC_SINGLE_EXT_TLV("VoiceMMode1 Playback Volume", VOICEMMODE1, 0,
			   Q6VOICE_VOLUME_MAX, 0, q6voice_get_volume_ctl,
			   q6voice_put_volume_ctl, q6voice_volume_tlv),
	SOC_SINGLE_EXT("VoiceMMode1 TX Topology", VOICEMMODE1, 1, S32_MAX, 0,
		       q6voice_get_topology_ctl, q6voice_put_topology_ctl),
	SOC_SINGLE_EXT("VoiceMMode1 RX Topology", VOICEMMODE1, 0, S32_MAX, 0,
		       q6voice_get_topology_ctl, q6voice_put_topology_ctl),
};

#define Q6VOICE_SWITCH(_name) \
	SOC_SINGLE_EXT(_name, SND_SOC_NOPM, 0, 1, 0, \
		       snd_soc_dapm_get_volsw, q6voice_put_mixer)

static const struct snd_kcontrol_new cs_voice_tx_mixer[] = {
	Q6VOICE_SWITCH("PRI_MI2S_TX"),
	Q6VOICE_SWITCH("TX_CODEC_DMA_TX_3"),
	Q6VOICE_SWITCH("PRIMARY_TDM_TX_0"),
};

static const struct snd_kcontrol_new voicemmode1_tx_mixer[] = {
	Q6VOICE_SWITCH("PRI_MI2S_TX"),
	Q6VOICE_SWITCH("TX_CODEC_DMA_TX_3"),
	Q6VOICE_SWITCH("PRIMARY_TDM_TX_0"),
};

static const struct snd_kcontrol_new pri_mi2s_rx_mixer[] = {
	Q6VOICE_SWITCH("CS-Voice"),
	Q6VOICE_SWITCH("VoiceMMode1"),
};

static const struct snd_kcontrol_new rx_codec_dma_rx_0_mixer[] = {
	Q6VOICE_SWITCH("CS-Voice"),
	Q6VOICE_SWITCH("VoiceMMode1"),
};

static const struct snd_kcontrol_new tert_tdm_rx_0_mixer[] = {
	Q6VOICE_SWITCH("CS-Voice"),
	Q6VOICE_SWITCH("VoiceMMode1"),
};

static const struct snd_kcontrol_new quin_tdm_rx_0_mixer[] = {
	Q6VOICE_SWITCH("CS-Voice"),
	Q6VOICE_SWITCH("VoiceMMode1"),
};

static const struct snd_soc_dapm_widget q6voice_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("CS-VOICE_DL1", "CS-VOICE Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("CS-VOICE_UL1", "CS-VOICE Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("VOICEMMODE1_DL1", "VOICEMMODE1 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VOICEMMODE1_UL1", "VOICEMMODE1 Capture", 0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_MIXER("CS-Voice Capture Mixer", SND_SOC_NOPM, 0, 0,
			   cs_voice_tx_mixer, ARRAY_SIZE(cs_voice_tx_mixer)),
	SND_SOC_DAPM_MIXER("VoiceMMode1 Capture Mixer", SND_SOC_NOPM, 0, 0,
			   voicemmode1_tx_mixer, ARRAY_SIZE(voicemmode1_tx_mixer)),
	SND_SOC_DAPM_MIXER("PRI_MI2S_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   pri_mi2s_rx_mixer, ARRAY_SIZE(pri_mi2s_rx_mixer)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_0 Voice Mixer", SND_SOC_NOPM, 0, 0,
			   rx_codec_dma_rx_0_mixer, ARRAY_SIZE(rx_codec_dma_rx_0_mixer)),
	SND_SOC_DAPM_MIXER("TERT_TDM_RX_0 Voice Mixer", SND_SOC_NOPM, 0, 0,
			   tert_tdm_rx_0_mixer, ARRAY_SIZE(tert_tdm_rx_0_mixer)),
	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_0 Voice Mixer", SND_SOC_NOPM, 0, 0,
			   quin_tdm_rx_0_mixer, ARRAY_SIZE(quin_tdm_rx_0_mixer)),
};

static const struct snd_soc_dapm_route q6voice_dapm_routes[] = {
	{ "CS-VOICE_DL1", NULL, "CS-VOICE Playback" },
	{ "VOICEMMODE1_DL1", NULL, "VOICEMMODE1 Playback" },
	{ "CS-VOICE Capture", NULL, "CS-VOICE_UL1" },
	{ "VOICEMMODE1 Capture", NULL, "VOICEMMODE1_UL1" },

	{ "CS-VOICE_UL1", NULL, "CS-Voice Capture Mixer" },
	{ "CS-Voice Capture Mixer", "PRI_MI2S_TX", "PRI_MI2S_TX" },
	{ "CS-Voice Capture Mixer", "TX_CODEC_DMA_TX_3", "TX_CODEC_DMA_TX_3" },
	{ "CS-Voice Capture Mixer", "PRIMARY_TDM_TX_0", "PRIMARY_TDM_TX_0" },

	{ "VOICEMMODE1_UL1", NULL, "VoiceMMode1 Capture Mixer" },
	{ "VoiceMMode1 Capture Mixer", "PRI_MI2S_TX", "PRI_MI2S_TX" },
	{ "VoiceMMode1 Capture Mixer", "TX_CODEC_DMA_TX_3", "TX_CODEC_DMA_TX_3" },
	{ "VoiceMMode1 Capture Mixer", "PRIMARY_TDM_TX_0", "PRIMARY_TDM_TX_0" },

	{ "PRI_MI2S_RX Voice Mixer", "CS-Voice", "CS-VOICE_DL1" },
	{ "PRI_MI2S_RX Voice Mixer", "VoiceMMode1", "VOICEMMODE1_DL1" },
	{ "PRI_MI2S_RX", NULL, "PRI_MI2S_RX Voice Mixer" },

	{ "RX_CODEC_DMA_RX_0 Voice Mixer", "CS-Voice", "CS-VOICE_DL1" },
	{ "RX_CODEC_DMA_RX_0 Voice Mixer", "VoiceMMode1", "VOICEMMODE1_DL1" },
	{ "RX_CODEC_DMA_RX_0", NULL, "RX_CODEC_DMA_RX_0 Voice Mixer" },
	{ "TERT_TDM_RX_0 Voice Mixer", "CS-Voice", "CS-VOICE_DL1" },
	{ "TERT_TDM_RX_0 Voice Mixer", "VoiceMMode1", "VOICEMMODE1_DL1" },
	{ "TERT_TDM_RX_0", NULL, "TERT_TDM_RX_0 Voice Mixer" },
	{ "QUIN_TDM_RX_0 Voice Mixer", "CS-Voice", "CS-VOICE_DL1" },
	{ "QUIN_TDM_RX_0 Voice Mixer", "VoiceMMode1", "VOICEMMODE1_DL1" },
	{ "QUIN_TDM_RX_0", NULL, "QUIN_TDM_RX_0 Voice Mixer" },
};

static const struct snd_soc_component_driver q6voice_dai_component = {
	.name = "q6voice-dai",
	.open = q6voice_dai_open,
	.controls = q6voice_controls,
	.num_controls = ARRAY_SIZE(q6voice_controls),
	.dapm_widgets = q6voice_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(q6voice_dapm_widgets),
	.dapm_routes = q6voice_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(q6voice_dapm_routes),

	/* The routes refer to q6afe's widgets */
	.probe_order = SND_SOC_COMP_ORDER_LATE,
};

static int q6voice_dai_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct q6voice_dai_data *data;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->v = q6voice_create(dev);
	if (IS_ERR(data->v))
		return PTR_ERR(data->v);

	dev_set_drvdata(dev, data);

	return devm_snd_soc_register_component(dev, &q6voice_dai_component,
					       q6voice_dais, ARRAY_SIZE(q6voice_dais));
}

static const struct of_device_id q6voice_dai_device_id[] = {
	{ .compatible = "qcom,q6voice-dais" },
	{}
};
MODULE_DEVICE_TABLE(of, q6voice_dai_device_id);

static struct platform_driver q6voice_dai_driver = {
	.driver = {
		.name = "q6voice-dai",
		.of_match_table = q6voice_dai_device_id,
	},
	.probe = q6voice_dai_probe,
};

static int __init q6voice_init(void)
{
	int ret;

	ret = platform_driver_register(&q6voice_dai_driver);
	if (ret)
		return ret;

	ret = apr_driver_register(&q6cvp_driver);
	if (ret)
		goto err_cvp;

	ret = apr_driver_register(&q6cvs_driver);
	if (ret)
		goto err_cvs;

	ret = apr_driver_register(&q6mvm_driver);
	if (ret)
		goto err_mvm;

	return 0;

err_mvm:
	apr_driver_unregister(&q6cvs_driver);
err_cvs:
	apr_driver_unregister(&q6cvp_driver);
err_cvp:
	platform_driver_unregister(&q6voice_dai_driver);
	return ret;
}
module_init(q6voice_init);

static void __exit q6voice_exit(void)
{
	apr_driver_unregister(&q6mvm_driver);
	apr_driver_unregister(&q6cvs_driver);
	apr_driver_unregister(&q6cvp_driver);
	platform_driver_unregister(&q6voice_dai_driver);
}
module_exit(q6voice_exit);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("QDSP6 voice call driver");
MODULE_LICENSE("GPL");

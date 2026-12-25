// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020, Linaro Limited

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/clk.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <linux/soundwire/sdw.h>
#include <sound/jack.h>
#include <linux/input-event-codes.h>
#include "qdsp6/q6afe.h"
#include "common.h"
#include "usb_offload_utils.h"
#include "sdw.h"
#include "../codecs/rt5514.h"

#define MI2S_BCLK_RATE		1536000

struct sm8250_snd_data {
	bool is_barbet;
	/*
	 * Barbet's ADSP clocks: the LPASS core votes and the TDM bit clock
	 * of each port, held only while a stream runs, so the ADSP sleeps
	 * between streams.
	 */
	struct clk_bulk_data votes[2];
	struct clk *pri_tdm_clk;
	struct clk *quin_tdm_clk;
	/*
	 * Moto G42: two AW88261 amps on the primary MI2S, which run 24-bit
	 * samples in 32-bit slots (64fs bit clock) as on stock.
	 */
	bool is_hawao;
	/* Optional primary MI2S pin states, selected per stream */
	struct pinctrl *pinctrl;
	struct pinctrl_state *mi2s_active;
	struct pinctrl_state *mi2s_sleep;
	unsigned int pri_mi2s_users;
	bool stream_prepared[AFE_PORT_MAX];
	struct snd_soc_card *card;
	struct snd_soc_dai *tert_tdm_cpu_dai;
	bool tert_tdm_clk_on;
	bool tert_tdm_stream_on;
	bool tert_tdm_dapm_on;
	struct snd_soc_jack jack;
	struct snd_soc_jack usb_offload_jack;
	bool usb_offload_jack_setup;
	struct snd_soc_jack dp_jack;
	bool jack_setup;
};

/*
 * Actual TDM bit clock the codec sees: nslots * slot_width * rate. This is
 * NOT tdm_clk_rate, which is the LPASS interface clock requested from the DSP.
 */
static const int cap_bclk_rate = 12288000;
static const int tdm_slots = 8;
static const int tdm_slot_width = 32;
/*
 * Slot mask must have one bit per active channel. The capture side carries
 * one channel (stock: "PRI_TDM_TX_0 Channels" = One), in slot 0. 0xFF (all
 * eight slots with ch=2) is rejected by the ADSP:
 * AFE_PORT_CMD_DEVICE_START comes back ADSP_EFAILED (-EINVAL at
 * snd_soc_dai_prepare).
 */
static const int tdm_rx_mask = 0x1;
/*
 * The stock machine driver uses four slots, but this mainline clock path
 * rejects 6.144 MHz. Eight slots at 12.288 MHz have been verified with
 * live TAS2562 clock status and acoustic tone captures on barbet.
 */
static const int quin_tdm_slots = 8;
static const int quin_clk_id = Q6AFE_LPASS_CLK_ID_QUIN_TDM_IBIT;
static const int tdm_clk_rate = 12288000;
/* Stock sets the PRI TDM interface clock through LPAIF_DIG_CLK (clk_id 0 in
 * the vendor driver), not through the LPASS TDM IBIT clock id. */
static const int tdm_pri_clk_id = LPAIF_DIG_CLK;

static int sm8250_tert_tdm_set_clk(struct sm8250_snd_data *data, bool enable)
{
	unsigned int rate = enable ? (tdm_slots * tdm_slot_width * 48000) : 0;
	int ret;

	if (!data->tert_tdm_cpu_dai || data->tert_tdm_clk_on == enable)
		return 0;

	ret = snd_soc_dai_set_sysclk(data->tert_tdm_cpu_dai,
				     Q6AFE_LPASS_CLK_ID_TER_TDM_IBIT,
				     rate, SNDRV_PCM_STREAM_PLAYBACK);
	if (!ret)
		data->tert_tdm_clk_on = enable;

	return ret;
}

static int sm8250_tert_tdm_update_clk(struct sm8250_snd_data *data)
{
	return sm8250_tert_tdm_set_clk(data, data->tert_tdm_stream_on ||
					     data->tert_tdm_dapm_on);
}

static int sm8250_tert_tdm_clk_event(struct snd_soc_dapm_widget *w,
				     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_card *card = snd_soc_dapm_to_card(w->dapm);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(card);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		data->tert_tdm_dapm_on = true;
		return sm8250_tert_tdm_update_clk(data);
	case SND_SOC_DAPM_POST_PMD:
		data->tert_tdm_dapm_on = false;
		return sm8250_tert_tdm_update_clk(data);
	default:
		return 0;
	}
}

static const struct snd_soc_dapm_widget sm8250_tert_tdm_widgets[] = {
	SND_SOC_DAPM_SUPPLY("TERT_TDM_CLK", SND_SOC_NOPM, 0, 0,
			    sm8250_tert_tdm_clk_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
};

static const struct snd_soc_dapm_route sm8250_tert_tdm_routes[] = {
	{ "Tertiary TDM0 Playback", NULL, "TERT_TDM_CLK" },
};

static int sm8250_snd_init(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dapm_context *dapm;
	int ret;

	switch (cpu_dai->id) {
	case DISPLAY_PORT_RX:
		return qcom_snd_dp_jack_setup(rtd, &data->dp_jack, 0);
	case USB_RX:
		return qcom_snd_usb_offload_jack_setup(rtd, &data->usb_offload_jack,
						       &data->usb_offload_jack_setup);
	case TERTIARY_TDM_RX_0:
		data->tert_tdm_cpu_dai = cpu_dai;
		dapm = snd_soc_card_to_dapm(rtd->card);
		ret = snd_soc_dapm_new_controls(dapm,
						sm8250_tert_tdm_widgets,
						ARRAY_SIZE(sm8250_tert_tdm_widgets));
		if (ret)
			return ret;
		return snd_soc_dapm_add_routes(dapm,
					       sm8250_tert_tdm_routes,
					       ARRAY_SIZE(sm8250_tert_tdm_routes));
	default:
		return qcom_snd_wcd_jack_setup(rtd, &data->jack, &data->jack_setup);
	}
}

static void sm8250_snd_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	if (cpu_dai->id == USB_RX)
		qcom_snd_usb_offload_jack_remove(rtd,
						 &data->usb_offload_jack_setup);

}

static int sm8250_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int format = SNDRV_PCM_FORMAT_S16_LE;

	/*
	 * Stock barbet feeds the TAS2562 speaker on QUIN TDM RX as S24_LE
	 * (mixer_paths_bolero_snd.xml: "QUIN_TDM_RX_0 Format" = S24_LE).
	 * Forcing S16_LE there leaves the amp decoding mostly-zero words.
	 */
	if (data->is_barbet && cpu_dai && cpu_dai->id == QUINARY_TDM_RX_0)
		format = SNDRV_PCM_FORMAT_S24_LE;
	if (data->is_hawao && cpu_dai && (cpu_dai->id == PRIMARY_MI2S_RX ||
					  cpu_dai->id == PRIMARY_MI2S_TX))
		format = SNDRV_PCM_FORMAT_S24_LE;

	if (cpu_dai && cpu_dai->id == TERTIARY_TDM_RX_0) {
		rate->min = 48000;
		rate->max = 48000;
		channels->min = 2;
		channels->max = 2;
		snd_mask_none(fmt);
		snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S24_LE);
		return 0;
	}

	rate->min = rate->max = 48000;
	if (data->is_barbet && cpu_dai && cpu_dai->id == PRIMARY_TDM_TX_0)
		channels->min = channels->max = 1;
	else
		channels->min = channels->max = 2;
	/*
	 * snd_mask_set_format() only adds to the allowed set, so the FE's
	 * format would still win.  Clear the mask to actually force the BE
	 * format (stock barbet runs QUIN TDM RX as S24_LE).
	 */
	if (data->is_barbet || data->is_hawao)
		snd_mask_none(fmt);
	snd_mask_set_format(fmt, format);

	return 0;
}

static struct clk *sm8250_barbet_tdm_clk(struct sm8250_snd_data *data,
					  int id)
{
	if (!data->is_barbet)
		return NULL;
	if (id == PRIMARY_TDM_TX_0)
		return data->pri_tdm_clk;
	if (id == QUINARY_TDM_RX_0)
		return data->quin_tdm_clk;
	return NULL;
}

/*
 * Enabling a TDM bit clock through the clock framework makes q6afe issue
 * the global AFE_PARAM_ID_CLOCK_SET that starts the LPASS TDM clock
 * generator; the port's own set_sysclk does not.
 */
static int sm8250_barbet_clks_enable(struct sm8250_snd_data *data, int id)
{
	struct clk *clk = sm8250_barbet_tdm_clk(data, id);
	int ret;

	if (!clk)
		return 0;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(data->votes), data->votes);
	if (ret)
		return ret;
	clk_set_rate(clk, tdm_clk_rate);
	ret = clk_prepare_enable(clk);
	if (ret)
		clk_bulk_disable_unprepare(ARRAY_SIZE(data->votes),
					   data->votes);
	return ret;
}

static void sm8250_barbet_clks_disable(struct sm8250_snd_data *data, int id)
{
	struct clk *clk = sm8250_barbet_tdm_clk(data, id);

	if (!clk)
		return;

	clk_disable_unprepare(clk);
	clk_bulk_disable_unprepare(ARRAY_SIZE(data->votes), data->votes);
}

static int __sm8250_snd_startup(struct snd_pcm_substream *substream);

static int sm8250_snd_startup(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	int ret;

	ret = sm8250_barbet_clks_enable(data, cpu_dai->id);
	if (ret)
		return ret;
	ret = __sm8250_snd_startup(substream);
	if (ret)
		sm8250_barbet_clks_disable(data, cpu_dai->id);
	return ret;
}

static int __sm8250_snd_startup(struct snd_pcm_substream *substream)
{
	unsigned int fmt = SND_SOC_DAIFMT_BP_FP;
	unsigned int codec_dai_fmt = SND_SOC_DAIFMT_BC_FC;
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_TX:
		/* The amps' feedback shares the RX clocks */
		if (!data->is_hawao)
			break;
		fallthrough;
	case PRIMARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		/*
		 * The data pads are TLMM eGPIOs that are handed back to the
		 * TLMM after boot; select the LPASS state on every stream
		 * start, as the downstream machine driver does.
		 */
		if (data->mi2s_active && !data->pri_mi2s_users++)
			pinctrl_select_state(data->pinctrl, data->mi2s_active);
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT,
			data->is_hawao ? 2 * MI2S_BCLK_RATE : MI2S_BCLK_RATE,
			SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case SECONDARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case TERTIARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case QUINARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_QUI_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case LPI_MI2S_RX_0:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_INT0_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case LPI_MI2S_TX_3:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_INT3_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_CAPTURE);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case PRIMARY_TDM_TX_0: {
		/*
		 * Barbet's built-in microphones are DMICs on the RT5514P, read
		 * over PRIMARY_TDM_TX_0. This mirrors the vendor machine driver
		 * (kona_tdm_be_hw_params): 8 slots of 32 bits, all slots in the
		 * mask, one capture channel at byte offset 0, the LPASS
		 * interface clock at rate*width*slots, and the codec in TDM
		 * (PCM_A) mode with only slot 0 as its own TX channel.
		 */
		unsigned int tx_slots[] = { 0 };
		int ret;

		if (!data->is_barbet)
			break;

		ret = snd_soc_dai_set_sysclk(cpu_dai, tdm_pri_clk_id, tdm_clk_rate,
					     SNDRV_PCM_STREAM_CAPTURE);
		if (ret)
			return ret;
		ret = snd_soc_dai_set_tdm_slot(cpu_dai, tdm_rx_mask, 0,
					       tdm_slots, tdm_slot_width);
		if (ret)
			return ret;
		ret = snd_soc_dai_set_channel_map(cpu_dai, 1, tx_slots, 0, NULL);
		if (ret)
			return ret;

		ret = snd_soc_dai_set_tdm_slot(codec_dai, 1, 0,
					       tdm_slots, tdm_slot_width);
		if (ret)
			return ret;
		ret = snd_soc_dai_set_fmt(codec_dai,
					  SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF);
		if (ret)
			return ret;

		/*
		 * There is no MCLK wire to the RT5514 on barbet: the codec PLL
		 * runs from the TDM bit clock, and stock programs it with the
		 * bit clock as both input and output.
		 */
		ret = snd_soc_dai_set_pll(codec_dai, 0, RT5514_PLL_S_BCLK,
					  cap_bclk_rate, cap_bclk_rate);
		if (ret)
			return ret;
		ret = snd_soc_dai_set_sysclk(codec_dai, RT5514_SCLK_S_PLL,
					     cap_bclk_rate, SND_SOC_CLOCK_IN);
		if (ret)
			return ret;
		break;
	}

	case TERTIARY_TDM_RX_0: {
		unsigned int rx_slots[] = { 0, tdm_slot_width / 8 };
		unsigned int tdm_mask = (1U << 2) - 1;
		int ret;
		int i;

		data->tert_tdm_stream_on = true;
		ret = sm8250_tert_tdm_update_clk(data);
		if (ret) {
			data->tert_tdm_stream_on = false;
			return ret;
		}
		ret = snd_soc_dai_set_tdm_slot(cpu_dai, 0, tdm_mask,
					       tdm_slots, tdm_slot_width);
		if (ret)
			goto err_tert_tdm;
		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL, 2, rx_slots);
		if (ret)
			goto err_tert_tdm;

		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_DSP_A;
		for_each_rtd_codec_dais(rtd, i, codec_dai) {
			unsigned int slot = i;

			ret = snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
			if (ret)
				goto err_tert_tdm;
			ret = snd_soc_dai_set_channel_map(codec_dai, 0, NULL,
							  1, &slot);
			if (ret && ret != -ENOTSUPP)
				goto err_tert_tdm;
		}
		break;

err_tert_tdm:
		data->tert_tdm_stream_on = false;
		sm8250_tert_tdm_update_clk(data);
		return ret;
	}
	case QUINARY_TDM_RX_0: {
		unsigned int rx_slots[] = { 0, tdm_slot_width / 8 };
		unsigned int quin_slots = quin_tdm_slots;
		/* Two channels live in slots 0 and 1 (byte offsets 0 and 4). */
		unsigned int quin_mask = (1U << 2) - 1;
		unsigned int quin_rate = quin_slots * tdm_slot_width * 48000;
		int ret;
		int i;

		if (!data->is_barbet)
			break;

		/*
		 * Barbet speakers: TAS2562 on Quinary TDM RX.  Stock runs
		 * 4 slots of 32 bits at 48 kHz (6.144 MHz), both channels in
		 * slots 0 and 1, with DSP_A sync. This clock path requires
		 * eight slots at 12.288 MHz; keep slots 0 and 1 enabled for
		 * the paired amplifiers. RX offset 1 is a bit delay, not a
		 * channel-slot selection.
		 * Stock's mux/clock is re-applied at stream start in
		 * tas2562_hw_params(); the LPASS power-up otherwise wipes the
		 * LPI pad mux.
		 */
		ret = snd_soc_dai_set_sysclk(cpu_dai, quin_clk_id, quin_rate,
					     SNDRV_PCM_STREAM_PLAYBACK);
		if (ret)
			return ret;
		ret = snd_soc_dai_set_tdm_slot(cpu_dai, 0, quin_mask,
					       quin_slots, tdm_slot_width);
		if (ret)
			return ret;
		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL, 2, rx_slots);
		if (ret)
			return ret;
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_DSP_A;
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		for_each_rtd_codec_dais(rtd, i, codec_dai) {
			unsigned int mask = 1U << i;

			ret = snd_soc_dai_set_tdm_slot(codec_dai, mask, mask,
						       quin_slots, tdm_slot_width);
			if (ret)
				return ret;
			ret = snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
			if (ret)
				return ret;
		}
		break;
	}
	default:
		break;
	}

	return qcom_snd_sdw_startup(substream);
}

static int sm8250_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	return qcom_snd_sdw_prepare(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sm8250_snd_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai;
	unsigned int bclk_rate;
	int i, ret;

	if (cpu_dai->id != TERTIARY_TDM_RX_0)
		return 0;

	bclk_rate = tdm_slots * tdm_slot_width * params_rate(params);
	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		ret = snd_soc_dai_set_sysclk(codec_dai, 0, bclk_rate,
					     SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP)
			return ret;
		ret = snd_soc_component_set_sysclk(codec_dai->component, 0, 0,
						   bclk_rate, SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}

	return 0;
}

static int sm8250_snd_hw_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return qcom_snd_sdw_hw_free(substream, &data->stream_prepared[cpu_dai->id]);
}

static void sm8250_snd_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	int clk_id = 0, dir = SNDRV_PCM_STREAM_PLAYBACK;

	/* Stop the MI2S bit clock so the ADSP can sleep between streams */
	switch (cpu_dai->id) {
	case PRIMARY_MI2S_TX:
		if (!data->is_hawao)
			break;
		fallthrough;
	case PRIMARY_MI2S_RX:
		if (data->mi2s_active && !--data->pri_mi2s_users)
			pinctrl_select_state(data->pinctrl, data->mi2s_sleep);
		/* On hawao RX and TX share the bit clock: the last one stops it */
		if (!data->pri_mi2s_users)
			clk_id = Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT;
		break;
	case SECONDARY_MI2S_RX:
		clk_id = Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT;
		break;
	case TERTIARY_MI2S_RX:
		clk_id = Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT;
		break;
	case QUINARY_MI2S_RX:
		clk_id = Q6AFE_LPASS_CLK_ID_QUI_MI2S_IBIT;
		break;
	case LPI_MI2S_RX_0:
		clk_id = Q6AFE_LPASS_CLK_ID_INT0_MI2S_IBIT;
		break;
	case LPI_MI2S_TX_3:
		clk_id = Q6AFE_LPASS_CLK_ID_INT3_MI2S_IBIT;
		dir = SNDRV_PCM_STREAM_CAPTURE;
		break;
	/* Barbet's TDM clocks, set in startup: a held clock keeps the ADSP up */
	case PRIMARY_TDM_TX_0:
		if (data->is_barbet) {
			clk_id = tdm_pri_clk_id;
			dir = SNDRV_PCM_STREAM_CAPTURE;
		}
		break;
	case QUINARY_TDM_RX_0:
		if (data->is_barbet)
			clk_id = quin_clk_id;
		break;
	default:
		break;
	}

	if (clk_id)
		snd_soc_dai_set_sysclk(cpu_dai, clk_id, 0, dir);

	qcom_snd_sdw_shutdown(substream);

	if (cpu_dai->id == TERTIARY_TDM_RX_0) {
		data->tert_tdm_stream_on = false;
		sm8250_tert_tdm_update_clk(data);
	}

	sm8250_barbet_clks_disable(data, cpu_dai->id);
}

static const struct snd_soc_ops sm8250_be_ops = {
	.startup = sm8250_snd_startup,
	.shutdown = sm8250_snd_shutdown,
	.hw_params = sm8250_snd_hw_params,
	.hw_free = sm8250_snd_hw_free,
	.prepare = sm8250_snd_prepare,
};

/*
 * Barbet captures through the RT5514P, whose ADC/DSP produces 32 kHz data
 * while the primary TDM backend runs at 48 kHz. The ADSP only returns usable
 * samples for a 32 kHz front end; at 48 kHz userspace receives a fixed
 * bit pattern instead of audio, so pin the capture rate.
 */
static int sm8250_fe_startup(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	const struct snd_soc_pcm_stream *cpu_stream =
		snd_soc_dai_get_pcm_stream(snd_soc_rtd_to_cpu(rtd, 0),
					   substream->stream);

	/*
	 * Only front ends that carry samples: a voice call's (q6voice) moves
	 * none and offers 8 kHz alone, and pinned to 32 kHz it cannot open.
	 */
	if (data->is_barbet &&
	    substream->stream == SNDRV_PCM_STREAM_CAPTURE &&
	    cpu_stream->rate_max >= 32000) {
		runtime->hw.rates = SNDRV_PCM_RATE_32000;
		runtime->hw.rate_min = 32000;
		runtime->hw.rate_max = 32000;
	}

	return 0;
}

static const struct snd_soc_ops sm8250_fe_ops = {
	.startup = sm8250_fe_startup,
};

static void sm8250_add_be_ops(struct snd_soc_card *card)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(card);
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1) {
			link->init = sm8250_snd_init;
			link->exit = sm8250_snd_exit;
			link->be_hw_params_fixup = sm8250_be_hw_params_fixup;
			link->ops = &sm8250_be_ops;
		} else if (data->is_barbet && !link->ops) {
			link->ops = &sm8250_fe_ops;
		}
		/*
		 * Power a hawao playback path down as soon as its front end
		 * closes, as downstream does: the SoundWire stream stops in
		 * hw_free, and with the default 5 s delay the WCD937x
		 * headphone amp stays on without data and pops going off.
		 */
		if (data->is_hawao && link->dynamic)
			link->ignore_pmdown_time = 1;
	}
}

static int sm8250_get_barbet_clocks(struct device *dev,
				    struct sm8250_snd_data *data)
{
	int ret;

	data->votes[0].id = "lpass_audio_hw_vote";
	data->votes[1].id = "lpass_dcodec_hw_vote";
	ret = devm_clk_bulk_get_optional(dev, ARRAY_SIZE(data->votes),
					 data->votes);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get LPASS votes\n");

	data->pri_tdm_clk = devm_clk_get_optional(dev, "lpass_pri_tdm_ibit");
	if (IS_ERR(data->pri_tdm_clk))
		return dev_err_probe(dev, PTR_ERR(data->pri_tdm_clk),
				     "failed to get the PRI TDM clock\n");

	data->quin_tdm_clk = devm_clk_get_optional(dev, "lpass_quin_tdm_ibit");
	if (IS_ERR(data->quin_tdm_clk))
		return dev_err_probe(dev, PTR_ERR(data->quin_tdm_clk),
				     "failed to get the QUIN TDM clock\n");

	return 0;
}

static int sm8250_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct sm8250_snd_data *data;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;

	card->owner = THIS_MODULE;
	/* Allocate the private data */
	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->is_barbet = of_device_is_compatible(dev->of_node,
						"google,barbet-sndcard");
	data->is_hawao = of_device_is_compatible(dev->of_node,
					       "motorola,hawao-sndcard");
	card->dev = dev;
	dev_set_drvdata(dev, card);
	snd_soc_card_set_drvdata(card, data);

	if (data->is_barbet) {
		ret = sm8250_get_barbet_clocks(dev, data);
		if (ret)
			return ret;
	}

	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	data->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(data->pinctrl)) {
		data->mi2s_active = pinctrl_lookup_state(data->pinctrl,
							 "mi2s-active");
		data->mi2s_sleep = pinctrl_lookup_state(data->pinctrl,
							"mi2s-sleep");
		if (IS_ERR(data->mi2s_active) || IS_ERR(data->mi2s_sleep))
			data->mi2s_active = data->mi2s_sleep = NULL;
	}

	card->driver_name = of_device_get_match_data(dev);
	sm8250_add_be_ops(card);
	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id snd_sm8250_dt_match[] = {
	{ .compatible = "google,barbet-sndcard", .data = "sm7250" },
	{ .compatible = "fairphone,fp4-sndcard", .data = "sm7225" },
	{ .compatible = "fairphone,fp5-sndcard", .data = "qcm6490" },
	{ .compatible = "qcom,qrb2210-sndcard", .data = "qcm2290" },
	{ .compatible = "qcom,qrb4210-rb2-sndcard", .data = "sm4250" },
	{ .compatible = "qcom,qrb5165-rb5-sndcard", .data = "sm8250" },
	{ .compatible = "qcom,sdm660-sndcard", .data = "sdm660" },
	{ .compatible = "qcom,sm8250-sndcard", .data = "sm8250" },
	{}
};

MODULE_DEVICE_TABLE(of, snd_sm8250_dt_match);

static struct platform_driver snd_sm8250_driver = {
	.probe  = sm8250_platform_probe,
	.driver = {
		.name = "snd-sm8250",
		.of_match_table = snd_sm8250_dt_match,
	},
};
module_platform_driver(snd_sm8250_driver);
MODULE_AUTHOR("Srinivas Kandagatla <srinivas.kandagatla@linaro.org");
MODULE_DESCRIPTION("SM8250 ASoC Machine Driver");
MODULE_LICENSE("GPL");

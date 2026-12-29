// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include <dt-bindings/sound/qcom,q6voice.h>
#include "q6voice.h"

#define DRV_NAME	"q6voice-dai"

#define VOICEMMODE1_VSID	0x11C05000
#define VOICEMMODE2_VSID	0x11DC5000
#define VOICE_SESSION_VSID	0x10C01000
#define VOLTE_SESSION_VSID	0x10C02000

static enum q6voice_path_type q6voice_get_path(unsigned int dai_id)
{
	switch (dai_id) {
	case CS_VOICE:
		return Q6VOICE_PATH_VOICE;
	case VOICEMMODE1:
		return Q6VOICE_PATH_VOICEMMODE1;
	case VOICEMMODE2:
		return Q6VOICE_PATH_VOICEMMODE2;
	}

	return Q6VOICE_PATH_COUNT;
}

static enum q6voice_path_type q6voice_vsid_to_path(u32 vsid)
{
	switch (vsid) {
	case VOICEMMODE1_VSID:
		return Q6VOICE_PATH_VOICEMMODE1;
	case VOICEMMODE2_VSID:
		return Q6VOICE_PATH_VOICEMMODE2;
	case VOLTE_SESSION_VSID:
		return Q6VOICE_PATH_VOLTE;
	case VOICE_SESSION_VSID:
		return Q6VOICE_PATH_VOICE;
	default:
		return Q6VOICE_PATH_VOICEMMODE1;
	}
}

static int q6voice_dai_prepare(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct q6voice *v = snd_soc_dai_get_drvdata(dai);
	enum q6voice_path_type path = q6voice_get_path(dai->driver->id);
	int ret;

	if (path == Q6VOICE_PATH_COUNT) {
		dev_err(dai->dev, "Invalid DAI ID %u\n", dai->driver->id);
		return -EINVAL;
	}

	ret = q6voice_start(v, path, substream->stream);
	if (ret == -EALREADY)
		ret = 0;
	if (!ret && substream->stream == SNDRV_PCM_STREAM_PLAYBACK &&
	    substream->runtime)
		substream->runtime->stop_threshold = substream->runtime->boundary;
	return ret;
}

static void q6voice_dai_shutdown(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct q6voice *v = snd_soc_dai_get_drvdata(dai);
	enum q6voice_path_type path = q6voice_get_path(dai->driver->id);

	if (path == Q6VOICE_PATH_COUNT)
		return;

	q6voice_stop(v, path, substream->stream);
}

static const struct snd_soc_dai_ops q6voice_dai_ops = {
	.prepare = q6voice_dai_prepare,
	.shutdown = q6voice_dai_shutdown,
};

#define Q6VOICE_RATES (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_48000)

static struct snd_soc_dai_driver q6voice_dais[] = {
	{
		.id = CS_VOICE,
		.name = "CS-VOICE",
		.playback = {
			.stream_name =	"CS-VOICE Playback",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	Q6VOICE_RATES,
			.rate_min =	8000,
			.rate_max =	48000,
			.channels_min =	1,
			.channels_max =	2,
		},
		.capture = {
			.stream_name =	"CS-VOICE Capture",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	Q6VOICE_RATES,
			.rate_min =	8000,
			.rate_max =	48000,
			.channels_min =	1,
			.channels_max =	2,
		},
		.ops = &q6voice_dai_ops,
	},
	{
		.id = VOICEMMODE1,
		.name = "VOICEMMODE1",
		.playback = {
			.stream_name =	"VOICEMMODE1 Playback",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	Q6VOICE_RATES,
			.rate_min =	8000,
			.rate_max =	48000,
			.channels_min =	1,
			.channels_max =	2,
		},
		.capture = {
			.stream_name =	"VOICEMMODE1 Capture",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	Q6VOICE_RATES,
			.rate_min =	8000,
			.rate_max =	48000,
			.channels_min =	1,
			.channels_max =	2,
		},
		.ops = &q6voice_dai_ops,
	},
	{
		.id = VOICEMMODE2,
		.name = "VOICEMMODE2",
		.playback = {
			.stream_name =	"VOICEMMODE2 Playback",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	Q6VOICE_RATES,
			.rate_min =	8000,
			.rate_max =	48000,
			.channels_min =	1,
			.channels_max =	2,
		},
		.capture = {
			.stream_name =	"VOICEMMODE2 Capture",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	Q6VOICE_RATES,
			.rate_min =	8000,
			.rate_max =	48000,
			.channels_min =	1,
			.channels_max =	2,
		},
		.ops = &q6voice_dai_ops,
	},
};

static const struct snd_pcm_hardware q6voice_dai_hardware = {
	.info =			SNDRV_PCM_INFO_INTERLEAVED,
	.buffer_bytes_max =	4096 * 2,
	.period_bytes_min =	320,
	.period_bytes_max =	4096,
	.periods_min =		2,
	.periods_max =		4,
	.fifo_size =		0,
};

static int q6voice_dai_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	substream->runtime->hw = q6voice_dai_hardware;
	return 0;
}

static int q6voice_get_mixer(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol, bool capture)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *c = snd_soc_dapm_to_component(dapm);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct q6voice *v = snd_soc_component_get_drvdata(c);
	enum q6voice_path_type path = q6voice_get_path(mc->shift);

	if (path == Q6VOICE_PATH_COUNT)
		return -EINVAL;

	ucontrol->value.integer.value[0] =
		q6voice_get_port(v, path, capture) == mc->reg;
	return 0;
}

static int q6voice_put_mixer(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol, bool capture)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *c = snd_soc_dapm_to_component(dapm);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct q6voice *v = snd_soc_component_get_drvdata(c);
	bool val = !!ucontrol->value.integer.value[0];
	enum q6voice_path_type path = q6voice_get_path(mc->shift);

	if (path == Q6VOICE_PATH_COUNT)
		return -EINVAL;

	if (val)
		q6voice_set_port(v, path, capture, mc->reg);
	else if (q6voice_get_port(v, path, capture) == mc->reg)
		q6voice_set_port(v, path, capture, 0);

	snd_soc_dapm_mixer_update_power(dapm, kcontrol, val, NULL);
	return 1;
}

static int q6voice_get_mixer_capture(struct snd_kcontrol *kcontrol,
				     struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_get_mixer(kcontrol, ucontrol, true);
}

static int q6voice_get_mixer_playback(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_get_mixer(kcontrol, ucontrol, false);
}

static int q6voice_put_mixer_capture(struct snd_kcontrol *kcontrol,
				     struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_put_mixer(kcontrol, ucontrol, true);
}

static int q6voice_put_mixer_playback(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_put_mixer(kcontrol, ucontrol, false);
}

static int q6voice_get_topology_kctrl(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct q6voice *v = snd_soc_component_get_drvdata(c);
	enum q6voice_path_type path = q6voice_get_path(mc->reg);
	bool capture = !!mc->shift;

	if (path >= Q6VOICE_PATH_COUNT)
		return -EINVAL;

	ucontrol->value.integer.value[0] =
		q6voice_get_topology(v, path, capture);
	return 0;
}

static int q6voice_put_topology_kctrl(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct q6voice *v = snd_soc_component_get_drvdata(c);
	u32 val = ucontrol->value.integer.value[0];
	enum q6voice_path_type path = q6voice_get_path(mc->reg);
	bool capture = !!mc->shift;

	if (path >= Q6VOICE_PATH_COUNT)
		return -EINVAL;

	q6voice_set_topology(v, path, capture, val);
	return 1;
}

static int q6voice_multi_info(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 3;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = INT_MAX;
	return 0;
}

static int q6voice_multi_get_zero(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = 0;
	ucontrol->value.integer.value[1] = 0;
	ucontrol->value.integer.value[2] = 0;
	return 0;
}

static int q6voice_rx_gain_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = snd_soc_component_get_drvdata(c);
	u32 gain = ucontrol->value.integer.value[0];
	u32 vsid = ucontrol->value.integer.value[1];
	u16 ramp = ucontrol->value.integer.value[2];

	q6voice_set_rx_volume(v, q6voice_vsid_to_path(vsid), gain, ramp ? ramp : 20);
	return 1;
}

static int q6voice_tx_mute_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = snd_soc_component_get_drvdata(c);
	bool mute = !!ucontrol->value.integer.value[0];
	u32 vsid = ucontrol->value.integer.value[1];
	u16 ramp = ucontrol->value.integer.value[2];

	q6voice_set_mute(v, q6voice_vsid_to_path(vsid), true, mute, ramp ? ramp : 20);
	return 1;
}

static int q6voice_rx_mute_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = snd_soc_component_get_drvdata(c);
	bool mute = !!ucontrol->value.integer.value[0];
	u32 vsid = ucontrol->value.integer.value[1];
	u16 ramp = ucontrol->value.integer.value[2];

	q6voice_set_mute(v, q6voice_vsid_to_path(vsid), false, mute, ramp ? ramp : 20);
	return 1;
}

static const struct snd_kcontrol_new q6voice_kcontrols[] = {
	SOC_SINGLE_EXT("VoiceMMode1 TX Topology", VOICEMMODE1, 1, S32_MAX, 0,
		       q6voice_get_topology_kctrl, q6voice_put_topology_kctrl),
	SOC_SINGLE_EXT("VoiceMMode1 RX Topology", VOICEMMODE1, 0, S32_MAX, 0,
		       q6voice_get_topology_kctrl, q6voice_put_topology_kctrl),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Rx Gain",
		.info = q6voice_multi_info,
		.get = q6voice_multi_get_zero,
		.put = q6voice_rx_gain_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Tx Mute",
		.info = q6voice_multi_info,
		.get = q6voice_multi_get_zero,
		.put = q6voice_tx_mute_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Tx Device Mute",
		.info = q6voice_multi_info,
		.get = q6voice_multi_get_zero,
		.put = q6voice_tx_mute_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Rx Device Mute",
		.info = q6voice_multi_info,
		.get = q6voice_multi_get_zero,
		.put = q6voice_rx_mute_put,
	},
};

/* TX Mixers matching stock Realme X2 Pro /vendor/etc/mixer_paths.xml */
static const struct snd_kcontrol_new voicemmode1_tx_mixer_controls[] = {
	SOC_SINGLE_EXT("SLIM_0_TX_MMode1", SLIMBUS_0_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SLIM_1_TX_MMode1", SLIMBUS_0_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
};

static const struct snd_kcontrol_new voicemmode2_tx_mixer_controls[] = {
	SOC_SINGLE_EXT("SLIM_0_TX_MMode2", SLIMBUS_0_TX, VOICEMMODE2, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SLIM_1_TX_MMode2", SLIMBUS_0_TX, VOICEMMODE2, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
};

static const struct snd_kcontrol_new cs_voice_tx_mixer_controls[] = {
	SOC_SINGLE_EXT("SLIMBUS_0_TX", SLIMBUS_0_TX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
};

/* RX Mixers matching stock /vendor/etc/mixer_paths.xml */
static const struct snd_kcontrol_new quat_mi2s_rx_voice_mixer_controls[] = {
	SOC_SINGLE_EXT("VoiceMMode1", QUATERNARY_MI2S_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode2", QUATERNARY_MI2S_RX, VOICEMMODE2, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("CS-Voice", QUATERNARY_MI2S_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_kcontrol_new slim_0_rx_voice_mixer_controls[] = {
	SOC_SINGLE_EXT("VoiceMMode1", SLIMBUS_0_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode2", SLIMBUS_0_RX, VOICEMMODE2, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("CS-Voice", SLIMBUS_0_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_kcontrol_new slim_6_rx_voice_mixer_controls[] = {
	SOC_SINGLE_EXT("VoiceMMode1", SLIMBUS_0_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode2", SLIMBUS_0_RX, VOICEMMODE2, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("CS-Voice", SLIMBUS_0_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_soc_dapm_widget q6voice_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("CS-VOICE_DL1", "CS-VOICE Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("CS-VOICE_UL1", "CS-VOICE Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("VOICEMMODE1_DL1", "VOICEMMODE1 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VOICEMMODE1_UL1", "VOICEMMODE1 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("VOICEMMODE2_DL1", "VOICEMMODE2 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VOICEMMODE2_UL1", "VOICEMMODE2 Capture", 0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_MIXER("VoiceMMode1_Tx Mixer", SND_SOC_NOPM, 0, 0,
			   voicemmode1_tx_mixer_controls,
			   ARRAY_SIZE(voicemmode1_tx_mixer_controls)),
	SND_SOC_DAPM_MIXER("VoiceMMode2_Tx Mixer", SND_SOC_NOPM, 0, 0,
			   voicemmode2_tx_mixer_controls,
			   ARRAY_SIZE(voicemmode2_tx_mixer_controls)),
	SND_SOC_DAPM_MIXER("CS-Voice Capture Mixer", SND_SOC_NOPM, 0, 0,
			   cs_voice_tx_mixer_controls,
			   ARRAY_SIZE(cs_voice_tx_mixer_controls)),

	SND_SOC_DAPM_MIXER("QUAT_MI2S_RX_Voice Mixer", SND_SOC_NOPM, 0, 0,
			   quat_mi2s_rx_voice_mixer_controls,
			   ARRAY_SIZE(quat_mi2s_rx_voice_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIM_0_RX_Voice Mixer", SND_SOC_NOPM, 0, 0,
			   slim_0_rx_voice_mixer_controls,
			   ARRAY_SIZE(slim_0_rx_voice_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIM_6_RX_Voice Mixer", SND_SOC_NOPM, 0, 0,
			   slim_6_rx_voice_mixer_controls,
			   ARRAY_SIZE(slim_6_rx_voice_mixer_controls)),
};

static const struct snd_soc_dapm_route q6voice_dapm_routes[] = {
	{ "VoiceMMode1_Tx Mixer",	"SLIM_0_TX_MMode1",	"SLIMBUS_0_TX" },
	{ "VoiceMMode1_Tx Mixer",	"SLIM_1_TX_MMode1",	"SLIMBUS_0_TX" },
	{ "VOICEMMODE1_UL1",		NULL,			"VoiceMMode1_Tx Mixer" },

	{ "VoiceMMode2_Tx Mixer",	"SLIM_0_TX_MMode2",	"SLIMBUS_0_TX" },
	{ "VoiceMMode2_Tx Mixer",	"SLIM_1_TX_MMode2",	"SLIMBUS_0_TX" },
	{ "VOICEMMODE2_UL1",		NULL,			"VoiceMMode2_Tx Mixer" },

	{ "CS-Voice Capture Mixer",	"SLIMBUS_0_TX",		"SLIMBUS_0_TX" },
	{ "CS-VOICE_UL1",		NULL,			"CS-Voice Capture Mixer" },

	{ "QUAT_MI2S_RX_Voice Mixer",	"VoiceMMode1",		"VOICEMMODE1_DL1" },
	{ "QUAT_MI2S_RX_Voice Mixer",	"VoiceMMode2",		"VOICEMMODE2_DL1" },
	{ "QUAT_MI2S_RX_Voice Mixer",	"CS-Voice",		"CS-VOICE_DL1" },
	{ "QUAT_MI2S_RX",		NULL,			"QUAT_MI2S_RX_Voice Mixer" },

	{ "SLIM_0_RX_Voice Mixer",	"VoiceMMode1",		"VOICEMMODE1_DL1" },
	{ "SLIM_0_RX_Voice Mixer",	"VoiceMMode2",		"VOICEMMODE2_DL1" },
	{ "SLIM_0_RX_Voice Mixer",	"CS-Voice",		"CS-VOICE_DL1" },
	{ "SLIMBUS_0_RX",		NULL,			"SLIM_0_RX_Voice Mixer" },

	{ "SLIM_6_RX_Voice Mixer",	"VoiceMMode1",		"VOICEMMODE1_DL1" },
	{ "SLIM_6_RX_Voice Mixer",	"VoiceMMode2",		"VOICEMMODE2_DL1" },
	{ "SLIM_6_RX_Voice Mixer",	"CS-Voice",		"CS-VOICE_DL1" },
	{ "SLIMBUS_0_RX",		NULL,			"SLIM_6_RX_Voice Mixer" },
};

static unsigned int q6voice_reg_read(struct snd_soc_component *component,
				     unsigned int reg)
{
	return 0;
}

static int q6voice_reg_write(struct snd_soc_component *component,
			     unsigned int reg, unsigned int val)
{
	return 0;
}

static const struct snd_soc_component_driver q6voice_dai_component = {
	.name = DRV_NAME,
	.open = q6voice_dai_open,

	.controls = q6voice_kcontrols,
	.num_controls = ARRAY_SIZE(q6voice_kcontrols),
	.dapm_widgets = q6voice_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(q6voice_dapm_widgets),
	.dapm_routes = q6voice_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(q6voice_dapm_routes),
	.read = q6voice_reg_read,
	.write = q6voice_reg_write,

	/* Needs to probe after q6afe */
	.probe_order = SND_SOC_COMP_ORDER_LATE,
};

static int q6voice_dai_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct q6voice *v;
	bool cvd_v2_3 = of_property_read_bool(dev_of_node(dev), "qcom,cvd-v2.3");

	v = q6voice_create(dev, cvd_v2_3);
	if (IS_ERR(v))
		return PTR_ERR(v);

	dev_set_drvdata(dev, v);

	return devm_snd_soc_register_component(dev, &q6voice_dai_component,
					       q6voice_dais,
					       ARRAY_SIZE(q6voice_dais));
}

static const struct of_device_id q6voice_dai_device_id[] = {
	{ .compatible = "qcom,q6voice-dais" },
	{},
};
MODULE_DEVICE_TABLE(of, q6voice_dai_device_id);

static struct platform_driver q6voice_dai_platform_driver = {
	.driver = {
		.name = "q6voice-dai",
		.of_match_table = of_match_ptr(q6voice_dai_device_id),
	},
	.probe = q6voice_dai_probe,
};
module_platform_driver(q6voice_dai_platform_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice DAI driver");
MODULE_LICENSE("GPL");

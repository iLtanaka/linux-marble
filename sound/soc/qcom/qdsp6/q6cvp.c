// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include <linux/string.h>
#include "q6cvp.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_DIRECTION_RX_TX			2
#define VSS_IVOCPROC_PORT_ID_NONE			0xFFFF
#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING		0x00010F7C
#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

#define VSS_IVOCPROC_CMD_ENABLE				0x000100C6
#define VSS_IVOCPROC_CMD_DISABLE			0x000110E1
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112BF
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3	0x00013169
#define VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT		0x00013198
#define VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS	0x00013199
#define VSS_ICOMMON_CMD_SET_PARAM_V2			0x0001133D

#define VSS_MODULE_CVD_GENERIC				0x0001316E
#define VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO		0x00013253
#define VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO		0x00013254
#define VSS_PARAM_VOCPROC_TX_CHANNEL_INFO		0x0001328E
#define VSS_PARAM_VOCPROC_RX_CHANNEL_INFO		0x0001328F
#define VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO		0x00013290

#define AUDPROC_MODULE_ID_MFC				0x00010912
#define AUDPROC_PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT	0x00010913
#define AUDPROC_CHMIXER_PARAM_ID_COEFF			0x00010342

#define PCM_CHANNEL_L		1
#define PCM_CHANNEL_R		2
#define VSS_NUM_CHANNELS_MAX	32

struct vss_ivocproc_cmd_create_full_control_session {
	struct apr_hdr hdr;
	u16 direction;
	u16 tx_port_id;
	u32 tx_topology_id;
	u16 rx_port_id;
	u32 rx_topology_id;
	u32 profile_id;
	u32 vocproc_mode;
	u16 ec_ref_port_id;
	char name[20];
} __packed;

struct vss_ivocproc_cmd_topology_set_dev_channels {
	struct apr_hdr hdr;
	u16 tx_num_channels;
	u16 rx_num_channels;
} __packed;

struct vss_param_endpoint_media_format_info {
	u32 port_id;
	u16 num_channels;
	u16 bits_per_sample;
	u32 sample_rate;
	u8 channel_mapping[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_param_vocproc_dev_channel_info {
	u32 num_channels;
	u32 bits_per_sample;
	u8 channel_mapping[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_param_channel_mixer_info {
	u32 index;
	u16 num_output_channels;
	u16 num_input_channels;
	u16 out_channel_map[2];
	u16 in_channel_map[1];
	u16 channel_weight_coeff[2][1];
	u16 reserved;
} __packed;

struct vss_param_mfc_config_info {
	u32 sample_rate;
	u16 bits_per_sample;
	u16 num_channels;
	u16 channel_type[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_icommon_cmd_set_param_v2 {
	struct apr_hdr hdr;
	u32 mem_handle;			/* 0: parameters in this packet */
	u32 mem_address_lsw;
	u32 mem_address_msw;
	u32 mem_size;

	u32 module_id;
	u32 param_id;
	u16 param_size;
	u16 reserved;
	u8 data[72];
} __packed;

#define SET_PARAM_HDR_SIZE \
	(sizeof(struct vss_icommon_cmd_set_param_v2) - \
	 offsetof(struct vss_icommon_cmd_set_param_v2, module_id) - \
	 sizeof_field(struct vss_icommon_cmd_set_param_v2, data))

static_assert(sizeof(struct vss_param_mfc_config_info) <=
	      sizeof_field(struct vss_icommon_cmd_set_param_v2, data));

static int q6cvp_set_param(struct q6voice_session *cvp, u32 module_id, u32 param_id,
			   const void *data, size_t size)
{
	struct vss_icommon_cmd_set_param_v2 cmd = {};

	if (WARN_ON(size > sizeof(cmd.data)))
		return -EINVAL;

	cmd.hdr.pkt_size = offsetof(struct vss_icommon_cmd_set_param_v2, data) + size;
	cmd.hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V2;
	cmd.mem_size = SET_PARAM_HDR_SIZE + size;
	cmd.module_id = module_id;
	cmd.param_id = param_id;
	cmd.param_size = size;
	memcpy(cmd.data, data, size);

	return q6voice_common_send(cvp, &cmd.hdr);
}

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path, bool v3,
					     const struct q6voice_port *tx,
					     const struct q6voice_port *rx,
					     u32 tx_topology, u32 rx_topology)
{
	struct vss_ivocproc_cmd_create_full_control_session cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = v3 ? VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3 :
			      VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2;
	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = tx->port_id;
	cmd.tx_topology_id = tx_topology;
	cmd.rx_port_id = rx->port_id;
	cmd.rx_topology_id = rx_topology;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}

int q6cvp_set_dev_channels(struct q6voice_session *cvp, u16 tx_channels)
{
	struct vss_ivocproc_cmd_topology_set_dev_channels cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS;
	cmd.tx_num_channels = tx_channels;
	cmd.rx_num_channels = 1;

	return q6voice_common_send(cvp, &cmd.hdr);
}

static int q6cvp_send_channel_info(struct q6voice_session *cvp, u32 param_id,
				   const struct q6voice_port *port)
{
	struct vss_param_vocproc_dev_channel_info info = {
		.num_channels = port->channels,
		.bits_per_sample = port->bits,
		/* Like downstream, which only fills the first channel for voice */
		.channel_mapping = { PCM_CHANNEL_L },
	};

	return q6cvp_set_param(cvp, VSS_MODULE_CVD_GENERIC, param_id, &info, sizeof(info));
}

int q6cvp_set_channel_info(struct q6voice_session *cvp, const struct q6voice_port *tx,
			   const struct q6voice_port *rx)
{
	int ret;

	ret = q6cvp_send_channel_info(cvp, VSS_PARAM_VOCPROC_RX_CHANNEL_INFO, rx);
	if (ret)
		return ret;

	/*
	 * The info maps only the first channel, which describes a mono mic
	 * port, as downstream's. Given for a port of more channels, the uplink
	 * stays silent (WCD937x codec DMA on SM6225, CVD 2.4); left out, the
	 * call has its uplink.
	 */
	if (tx->channels == 1) {
		ret = q6cvp_send_channel_info(cvp, VSS_PARAM_VOCPROC_TX_CHANNEL_INFO, tx);
		if (ret)
			return ret;
	}

	return q6cvp_send_channel_info(cvp, VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO, rx);
}

static int q6cvp_send_media_format(struct q6voice_session *cvp, u32 param_id,
				   const struct q6voice_port *port)
{
	struct vss_param_endpoint_media_format_info info = {
		.port_id = port->port_id,
		.num_channels = port->channels,
		.bits_per_sample = port->bits,
		.sample_rate = port->rate,
		.channel_mapping = { PCM_CHANNEL_L },
	};

	return q6cvp_set_param(cvp, VSS_MODULE_CVD_GENERIC, param_id, &info, sizeof(info));
}

int q6cvp_set_media_format(struct q6voice_session *cvp, const struct q6voice_port *tx,
			   const struct q6voice_port *rx)
{
	int ret;

	ret = q6cvp_send_media_format(cvp, VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO, rx);
	if (ret)
		return ret;

	return q6cvp_send_media_format(cvp, VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO, tx);
}

/* Spread the vocproc's mono RX output over both channels, at a Q14 gain */
int q6cvp_set_rx_gain(struct q6voice_session *cvp, const struct q6voice_port *rx, u16 gain)
{
	struct vss_param_channel_mixer_info mixer = {
		.num_output_channels = rx->channels,
		.num_input_channels = 1,
		.out_channel_map = { PCM_CHANNEL_L, PCM_CHANNEL_R },
		.in_channel_map = { PCM_CHANNEL_L },
		.channel_weight_coeff = { { gain }, { gain } },
	};

	return q6cvp_set_param(cvp, AUDPROC_MODULE_ID_MFC, AUDPROC_CHMIXER_PARAM_ID_COEFF,
			       &mixer, sizeof(mixer));
}

/* The vocproc's RX output is mono: spread it over both channels of the port */
int q6cvp_set_rx_mfc(struct q6voice_session *cvp, const struct q6voice_port *rx, u16 gain)
{
	struct vss_param_mfc_config_info mfc = {
		.sample_rate = rx->rate,
		.bits_per_sample = 16,
		.num_channels = rx->channels,
		.channel_type = { PCM_CHANNEL_L },
	};
	int ret;

	ret = q6cvp_set_rx_gain(cvp, rx, gain);
	if (ret)
		return ret;

	return q6cvp_set_param(cvp, AUDPROC_MODULE_ID_MFC,
			       AUDPROC_PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT,
			       &mfc, sizeof(mfc));
}

static int q6cvp_send_simple(struct q6voice_session *cvp, u32 opcode)
{
	struct apr_pkt cmd = {};

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = opcode;

	return q6voice_common_send(cvp, &cmd.hdr);
}

int q6cvp_topology_commit(struct q6voice_session *cvp)
{
	return q6cvp_send_simple(cvp, VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT);
}

int q6cvp_enable(struct q6voice_session *cvp, bool enable)
{
	return q6cvp_send_simple(cvp, enable ? VSS_IVOCPROC_CMD_ENABLE :
					       VSS_IVOCPROC_CMD_DISABLE);
}

static int q6cvp_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVP);
}

static const struct of_device_id q6cvp_device_id[] = {
	{ .compatible = "qcom,q6cvp" },
	{}
};
MODULE_DEVICE_TABLE(of, q6cvp_device_id);

struct apr_driver q6cvp_driver = {
	.probe = q6cvp_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvp",
		.of_match_table = q6cvp_device_id,
	},
};

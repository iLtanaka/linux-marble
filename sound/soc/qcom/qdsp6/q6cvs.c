// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold
/*
 * Core voice stream (CVS): the modem owns the stream, a passive session is
 * enough to control it.
 */

#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include <linux/string.h>
#include "q6cvs.h"
#include "q6voice-common.h"

#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x00011140

struct vss_istream_cmd_create_passive_control_session {
	struct apr_hdr hdr;
	char name[20];
} __packed;

struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path)
{
	struct vss_istream_cmd_create_passive_control_session cmd = {};
	const char *name = q6voice_session_name(path);

	if (!name)
		return ERR_PTR(-EINVAL);

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION;
	strscpy(cmd.name, name, sizeof(cmd.name));

	return q6voice_session_create(Q6VOICE_SERVICE_CVS, path, &cmd.hdr);
}

static int q6cvs_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVS);
}

static const struct of_device_id q6cvs_device_id[] = {
	{ .compatible = "qcom,q6cvs" },
	{}
};
MODULE_DEVICE_TABLE(of, q6cvs_device_id);

struct apr_driver q6cvs_driver = {
	.probe = q6cvs_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvs",
		.of_match_table = q6cvs_device_id,
	},
};

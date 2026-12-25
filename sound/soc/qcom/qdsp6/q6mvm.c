// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/soc/qcom/apr.h>
#include <linux/string.h>
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x000110FF
#define VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL		0x00011327
#define VSS_IMVM_CMD_ATTACH_VOCPROC			0x0001123E
#define VSS_IMVM_CMD_DETACH_VOCPROC			0x0001123F
#define VSS_IMVM_CMD_START_VOICE			0x00011190
#define VSS_IMVM_CMD_STOP_VOICE				0x00011192

struct vss_imvm_cmd_create_control_session {
	struct apr_hdr hdr;
	char name[20];
} __packed;

struct vss_imvm_cmd_set_policy_dual_control {
	struct apr_hdr hdr;
	/* The modem's state machine also controls the session */
	u8 enable;
} __packed;

struct vss_imvm_cmd_attach_vocproc {
	struct apr_hdr hdr;
	u16 handle;
} __packed;

struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path)
{
	struct vss_imvm_cmd_create_control_session cmd = {};
	struct vss_imvm_cmd_set_policy_dual_control policy = {};
	const char *name = q6voice_session_name(path);
	struct q6voice_session *mvm;
	int ret;

	if (!name)
		return ERR_PTR(-EINVAL);

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION;
	strscpy(cmd.name, name, sizeof(cmd.name));

	mvm = q6voice_session_create(Q6VOICE_SERVICE_MVM, path, &cmd.hdr);
	if (IS_ERR(mvm))
		return mvm;

	policy.hdr.pkt_size = sizeof(policy);
	policy.hdr.opcode = VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL;
	policy.enable = 1;

	ret = q6voice_common_send(mvm, &policy.hdr);
	if (ret) {
		dev_err(mvm->dev, "failed to set dual control: %d\n", ret);
		q6voice_session_release(mvm);
		return ERR_PTR(ret);
	}

	return mvm;
}

int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp, bool attach)
{
	struct vss_imvm_cmd_attach_vocproc cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = attach ? VSS_IMVM_CMD_ATTACH_VOCPROC : VSS_IMVM_CMD_DETACH_VOCPROC;
	cmd.handle = cvp->handle;

	return q6voice_common_send(mvm, &cmd.hdr);
}

int q6mvm_start(struct q6voice_session *mvm, bool start)
{
	struct apr_pkt cmd = {};

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = start ? VSS_IMVM_CMD_START_VOICE : VSS_IMVM_CMD_STOP_VOICE;

	return q6voice_common_send(mvm, &cmd.hdr);
}

static int q6mvm_probe(struct apr_device *adev)
{
	int ret;

	ret = q6voice_common_probe(adev, Q6VOICE_SERVICE_MVM);
	if (ret)
		return ret;

	ret = of_platform_populate(adev->dev.of_node, NULL, NULL, &adev->dev);
	if (ret)
		q6voice_common_remove(adev);

	return ret;
}

static void q6mvm_remove(struct apr_device *adev)
{
	of_platform_depopulate(&adev->dev);
	q6voice_common_remove(adev);
}

static const struct of_device_id q6mvm_device_id[] = {
	{ .compatible = "qcom,q6mvm" },
	{}
};
MODULE_DEVICE_TABLE(of, q6mvm_device_id);

struct apr_driver q6mvm_driver = {
	.probe = q6mvm_probe,
	.remove = q6mvm_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6mvm",
		.of_match_table = q6mvm_device_id,
	},
};

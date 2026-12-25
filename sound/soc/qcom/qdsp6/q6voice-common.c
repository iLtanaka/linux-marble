// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020, Stephan Gerhold
/*
 * Session management shared by the QDSP6 voice services.
 */

#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include "q6voice-common.h"

#define APRV2_IBASIC_CMD_DESTROY_SESSION	0x0001003C
#define VSS_IVERSION_CMD_GET			0x00011378
#define VSS_IVERSION_RSP_GET			0x00011379
#define VSS_IVOLUME_CMD_MUTE_V2			0x0001138B

#define VSS_IVOLUME_DIRECTION_TX		0
#define VSS_IVOLUME_DIRECTION_RX		1

#define TIMEOUT_MS	500
#define MUTE_RAMP_MS	20

struct vss_ivolume_cmd_mute_v2 {
	struct apr_hdr hdr;
	u16 direction;
	u16 mute_flag;
	u16 ramp_duration_ms;
} __packed;

struct q6voice_service {
	struct kref refcount;
	struct device *dev;
	enum q6voice_service_type type;

	/* Held while sending, so that remove() waits for packets in flight */
	struct mutex send_lock;
	struct apr_device *adev;	/* NULL once the service is gone */

	/* Protects sessions */
	spinlock_t lock;
	struct q6voice_session *sessions[Q6VOICE_PATH_COUNT];
};

/* Protects q6voice_services */
static DEFINE_SPINLOCK(q6voice_services_lock);
static struct q6voice_service *q6voice_services[Q6VOICE_SERVICE_COUNT];

/* Name of the modem's session on the DSP */
const char *q6voice_session_name(enum q6voice_path_type path)
{
	switch (path) {
	case Q6VOICE_PATH_VOICE:
		return "default modem voice";
	case Q6VOICE_PATH_VOICEMMODE1:
		return "11C05000";
	default:
		return NULL;
	}
}

static void q6voice_service_free(struct kref *ref)
{
	struct q6voice_service *svc = container_of(ref, struct q6voice_service, refcount);

	put_device(svc->dev);
	mutex_destroy(&svc->send_lock);
	kfree(svc);
}

int q6voice_common_probe(struct apr_device *adev, enum q6voice_service_type type)
{
	struct q6voice_service *svc;
	unsigned long flags;

	svc = kzalloc_obj(*svc);
	if (!svc)
		return -ENOMEM;

	kref_init(&svc->refcount);
	mutex_init(&svc->send_lock);
	spin_lock_init(&svc->lock);
	svc->dev = get_device(&adev->dev);
	svc->adev = adev;
	svc->type = type;

	spin_lock_irqsave(&q6voice_services_lock, flags);
	if (q6voice_services[type]) {
		spin_unlock_irqrestore(&q6voice_services_lock, flags);
		kref_put(&svc->refcount, q6voice_service_free);
		return -EEXIST;
	}
	dev_set_drvdata(&adev->dev, svc);
	q6voice_services[type] = svc;
	spin_unlock_irqrestore(&q6voice_services_lock, flags);

	return 0;
}

void q6voice_common_remove(struct apr_device *adev)
{
	struct q6voice_service *svc = dev_get_drvdata(&adev->dev);
	unsigned long flags;

	spin_lock_irqsave(&q6voice_services_lock, flags);
	q6voice_services[svc->type] = NULL;
	spin_unlock_irqrestore(&q6voice_services_lock, flags);

	mutex_lock(&svc->send_lock);
	svc->adev = NULL;
	mutex_unlock(&svc->send_lock);

	/* Sessions still hold a reference */
	kref_put(&svc->refcount, q6voice_service_free);
}

static void q6voice_session_free(struct kref *ref)
{
	struct q6voice_session *s = container_of(ref, struct q6voice_session, refcount);

	kref_put(&s->svc->refcount, q6voice_service_free);
	mutex_destroy(&s->cmd_lock);
	kfree(s);
}

void q6voice_session_release(struct q6voice_session *s)
{
	struct q6voice_service *svc = s->svc;
	unsigned long flags;

	if (s->handle) {
		struct apr_pkt cmd = {};

		cmd.hdr.pkt_size = APR_HDR_SIZE;
		cmd.hdr.opcode = APRV2_IBASIC_CMD_DESTROY_SESSION;
		q6voice_common_send(s, &cmd.hdr);
	}

	spin_lock_irqsave(&svc->lock, flags);
	if (svc->sessions[s->port] == s)
		svc->sessions[s->port] = NULL;
	spin_unlock_irqrestore(&svc->lock, flags);

	kref_put(&s->refcount, q6voice_session_free);
}

struct q6voice_session *q6voice_session_create(enum q6voice_service_type type,
					       enum q6voice_path_type path,
					       struct apr_hdr *hdr)
{
	struct q6voice_service *svc;
	struct q6voice_session *s;
	unsigned long flags;
	int ret;

	s = kzalloc_obj(*s);
	if (!s)
		return ERR_PTR(-ENOMEM);

	spin_lock_irqsave(&q6voice_services_lock, flags);
	svc = q6voice_services[type];
	if (svc)
		kref_get(&svc->refcount);
	spin_unlock_irqrestore(&q6voice_services_lock, flags);
	if (!svc) {
		kfree(s);
		return ERR_PTR(-ENODEV);
	}

	s->dev = svc->dev;
	s->svc = svc;
	s->port = path;
	kref_init(&s->refcount);
	mutex_init(&s->cmd_lock);
	spin_lock_init(&s->lock);
	init_waitqueue_head(&s->wait);

	spin_lock_irqsave(&svc->lock, flags);
	if (svc->sessions[path]) {
		spin_unlock_irqrestore(&svc->lock, flags);
		kref_put(&s->refcount, q6voice_session_free);
		return ERR_PTR(-EBUSY);
	}
	svc->sessions[path] = s;
	spin_unlock_irqrestore(&svc->lock, flags);

	ret = q6voice_common_send(s, hdr);
	if (ret)
		goto err;

	if (!s->handle) {
		dev_err(s->dev, "DSP returned no session handle\n");
		ret = -EIO;
		goto err;
	}

	return s;

err:
	q6voice_session_release(s);
	return ERR_PTR(ret);
}

static void q6voice_session_callback(struct q6voice_session *s,
				     const struct apr_resp_pkt *data)
{
	const struct aprv2_ibasic_rsp_result_t *result = data->payload;
	unsigned long flags;

	spin_lock_irqsave(&s->lock, flags);

	if (data->hdr.opcode == VSS_IVERSION_RSP_GET) {
		if (s->expected_opcode == VSS_IVERSION_CMD_GET) {
			size_t len = min_t(size_t, data->payload_size, Q6VOICE_VERSION_LEN);

			memcpy(s->version, data->payload, len);
			s->version[len] = '\0';
			s->expected_opcode = 0;
			wake_up(&s->wait);
		}
		goto out;
	}

	if (data->hdr.opcode != APR_BASIC_RSP_RESULT ||
	    data->payload_size < sizeof(*result))
		goto out;

	dev_dbg(s->dev, "result: opcode %#x, status %#x\n", result->opcode, result->status);

	if (!s->expected_opcode || result->opcode != s->expected_opcode) {
		dev_warn(s->dev, "unexpected reply for opcode %#x (status %#x)\n",
			 result->opcode, result->status);
		goto out;
	}

	/* The first reply carries the handle of the new session */
	if (!s->handle && !result->status)
		s->handle = data->hdr.src_port;

	s->result = result->status;
	s->expected_opcode = 0;
	wake_up(&s->wait);
out:
	spin_unlock_irqrestore(&s->lock, flags);
}

int q6voice_common_callback(struct apr_device *adev, const struct apr_resp_pkt *data)
{
	struct q6voice_service *svc = dev_get_drvdata(&adev->dev);
	struct q6voice_session *s;
	unsigned long flags;

	if (data->hdr.dest_port >= Q6VOICE_PATH_COUNT) {
		dev_warn(&adev->dev, "reply for unknown path %u\n", data->hdr.dest_port);
		return 0;
	}

	spin_lock_irqsave(&svc->lock, flags);
	s = svc->sessions[data->hdr.dest_port];
	if (s)
		kref_get(&s->refcount);
	spin_unlock_irqrestore(&svc->lock, flags);

	if (!s) {
		dev_warn(&adev->dev, "reply for inactive path %u\n", data->hdr.dest_port);
		return 0;
	}

	q6voice_session_callback(s, data);
	kref_put(&s->refcount, q6voice_session_free);

	return 0;
}

static int q6voice_send_to(struct q6voice_session *s, struct apr_hdr *hdr, u16 dest_port)
{
	struct q6voice_service *svc = s->svc;
	unsigned long flags;
	u32 result;
	int ret;

	hdr->hdr_field = APR_SEQ_CMD_HDR_FIELD;
	hdr->src_port = s->port;
	hdr->dest_port = dest_port;
	hdr->token = 0;

	mutex_lock(&s->cmd_lock);

	spin_lock_irqsave(&s->lock, flags);
	s->expected_opcode = hdr->opcode;
	s->result = 0;
	spin_unlock_irqrestore(&s->lock, flags);

	mutex_lock(&svc->send_lock);
	ret = svc->adev ? apr_send_pkt(svc->adev, (struct apr_pkt *)hdr) : -ENODEV;
	mutex_unlock(&svc->send_lock);
	if (ret < 0)
		goto out;

	ret = wait_event_timeout(s->wait, !READ_ONCE(s->expected_opcode),
				 msecs_to_jiffies(TIMEOUT_MS));

	spin_lock_irqsave(&s->lock, flags);
	ret = s->expected_opcode ? -ETIMEDOUT : 0;
	result = s->result;
	s->expected_opcode = 0;
	spin_unlock_irqrestore(&s->lock, flags);

	if (ret) {
		dev_err(s->dev, "command %#x timed out\n", hdr->opcode);
	} else if (result) {
		dev_err(s->dev, "command %#x failed: %#x\n", hdr->opcode, result);
		ret = -EIO;
	}
out:
	mutex_unlock(&s->cmd_lock);
	return ret;
}

int q6voice_common_send(struct q6voice_session *s, struct apr_hdr *hdr)
{
	return q6voice_send_to(s, hdr, s->handle);
}

/* For streams (CVS) and devices (CVP) */
int q6voice_common_set_mute(struct q6voice_session *s, bool capture, bool mute)
{
	struct vss_ivolume_cmd_mute_v2 cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_MUTE_V2;
	cmd.direction = capture ? VSS_IVOLUME_DIRECTION_TX : VSS_IVOLUME_DIRECTION_RX;
	cmd.mute_flag = mute;
	cmd.ramp_duration_ms = MUTE_RAMP_MS;

	return q6voice_common_send(s, &cmd.hdr);
}

/* Version of the voice services ("CVD") on the DSP, asked from the MVM */
int q6voice_common_get_version(struct q6voice_session *s, unsigned int *major,
			       unsigned int *minor)
{
	struct apr_pkt cmd = {};
	int ret;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_IVERSION_CMD_GET;

	ret = q6voice_send_to(s, &cmd.hdr, 0);
	if (ret)
		return ret;

	dev_info(s->dev, "CVD version \"%s\"\n", s->version);

	if (sscanf(s->version, "%u.%u", major, minor) != 2)
		return -EINVAL;

	return 0;
}

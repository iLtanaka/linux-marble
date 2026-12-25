// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold
/*
 * Voice call paths of the QDSP6: connect the modem's call, handled by the
 * DSP's multimode voice manager (MVM), to AFE ports through a voice
 * processor (CVP). The command sequence follows the downstream q6voice.
 */

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/soc/qcom/apr.h>
#include "q6core.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE		0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT	0x00010F77

#define CVD_VERSION(major, minor)	((major) << 8 | (minor))

struct q6voice_path {
	struct device *dev;
	enum q6voice_path_type type;

	/* Serializes everything below */
	struct mutex lock;
	struct q6voice_port port[2];	/* indexed by capture */
	u32 topology[2];
	bool mute[2];
	unsigned int volume;		/* RX, 0 to Q6VOICE_VOLUME_MAX */
	bool rx_mixer;			/* the running call has the RX channel mixer */
	unsigned int ready;		/* directions with a running port */
	struct q6voice_session *mvm, *cvs, *cvp;
};

struct q6voice {
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
};

/* Q14 RX gains from -21 dB to 0 dB in 3 dB steps */
static const u16 q6voice_volume_q14[Q6VOICE_VOLUME_MAX + 1] = {
	1460, 2063, 2914, 4115, 5813, 8211, 11599, 16384,
};

static void q6voice_path_stop(struct q6voice_path *p)
{
	if (!p->cvp)
		return;

	q6mvm_start(p->mvm, false);
	q6mvm_attach(p->mvm, p->cvp, false);
	q6cvp_enable(p->cvp, false);

	q6voice_session_release(p->cvp);
	p->cvp = NULL;
	if (p->cvs)
		q6voice_session_release(p->cvs);
	p->cvs = NULL;
	q6voice_session_release(p->mvm);
	p->mvm = NULL;
}

/*
 * Like downstream: TX is muted in the stream, so that it stays muted when
 * the device changes, RX in the device.
 */
static int q6voice_send_mute(struct q6voice_session *cvs, struct q6voice_session *cvp,
			     bool capture, bool mute)
{
	if (!capture)
		return q6voice_common_set_mute(cvp, false, mute);

	if (!cvs)
		return mute ? -ENODEV : 0;

	return q6voice_common_set_mute(cvs, true, mute);
}

static int q6voice_path_start(struct q6voice_path *p)
{
	const struct q6voice_port *rx = &p->port[0], *tx = &p->port[1];
	struct q6core_svc_api_info cvp_api = {};
	unsigned int major = 0, minor = 0, cvd;
	struct q6voice_session *mvm, *cvs, *cvp;
	int ret, i;

	dev_dbg(p->dev, "tx port %#x %uch %u bits, rx port %#x %uch %u bits\n",
		tx->port_id, tx->channels, tx->bits, rx->port_id, rx->channels, rx->bits);

	mvm = q6mvm_session_create(p->type);
	if (IS_ERR(mvm))
		return dev_err_probe(p->dev, PTR_ERR(mvm), "failed to create MVM session\n");

	if (q6voice_common_get_version(mvm, &major, &minor))
		dev_warn(p->dev, "unknown CVD version\n");
	cvd = CVD_VERSION(major, minor);

	cvs = q6cvs_session_create(p->type);
	if (IS_ERR(cvs)) {
		/* Not needed, except to mute the call */
		dev_warn(p->dev, "failed to create CVS session: %pe\n", cvs);
		cvs = NULL;
	}

	cvp = q6cvp_session_create(p->type, cvd >= CVD_VERSION(2, 2), tx, rx,
				   p->topology[1], p->topology[0]);
	if (IS_ERR(cvp)) {
		ret = PTR_ERR(cvp);
		dev_err(p->dev, "failed to create CVP session: %d\n", ret);
		goto err_cvs;
	}

	q6core_get_svc_api_info(APR_SVC_ADSP_CVP, &cvp_api);
	dev_info(p->dev, "CVP API version %u\n", cvp_api.api_version);

	if (cvp_api.api_version >= 2)
		ret = q6cvp_set_channel_info(cvp, tx, rx);
	else if (cvd >= CVD_VERSION(2, 2))
		ret = q6cvp_set_dev_channels(cvp, tx->channels);
	else
		ret = 0;
	if (ret)
		goto err_cvp;

	if (cvd >= CVD_VERSION(2, 3)) {
		ret = q6cvp_set_media_format(cvp, tx, rx);
		if (ret)
			goto err_cvp;
	}

	if (cvd >= CVD_VERSION(2, 2)) {
		ret = q6cvp_topology_commit(cvp);
		if (ret)
			goto err_cvp;
	}

	p->rx_mixer = false;
	if (rx->channels > 1 && cvp_api.api_version >= 2) {
		if (q6cvp_set_rx_mfc(cvp, rx, q6voice_volume_q14[p->volume]))
			dev_warn(p->dev, "failed to configure the RX channel mixer\n");
		else
			p->rx_mixer = true;
	}

	ret = q6cvp_enable(cvp, true);
	if (ret)
		goto err_cvp;

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret)
		goto err_disable;

	/* Before any audio. A call that can't be muted as asked for doesn't start. */
	for (i = 0; i < ARRAY_SIZE(p->mute); i++) {
		ret = q6voice_send_mute(cvs, cvp, i, p->mute[i]);
		if (ret && p->mute[i])
			goto err_detach;
	}

	ret = q6mvm_start(mvm, true);
	if (ret)
		goto err_detach;

	p->mvm = mvm;
	p->cvs = cvs;
	p->cvp = cvp;

	return 0;

err_detach:
	q6mvm_attach(mvm, cvp, false);
err_disable:
	q6cvp_enable(cvp, false);
err_cvp:
	q6voice_session_release(cvp);
err_cvs:
	if (cvs)
		q6voice_session_release(cvs);
	q6voice_session_release(mvm);
	dev_err(p->dev, "failed to start voice path %d: %d\n", p->type, ret);
	return ret;
}

/**
 * q6voice_start() - an AFE port of a voice path is running
 * @v: voice driver
 * @path: voice path
 * @capture: direction of the port
 * @port: the port
 *
 * The call starts once there is a port in both directions. If the port is
 * not the one in use, the call moves to it.
 *
 * Return: 0 or a negative error code
 */
int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture,
		  const struct q6voice_port *port)
{
	struct q6voice_path *p = &v->paths[path];
	struct q6voice_port *cur = &p->port[capture];

	guard(mutex)(&p->lock);

	if ((p->ready & BIT(capture)) && cur->port_id == port->port_id &&
	    cur->channels == port->channels && cur->bits == port->bits &&
	    cur->rate == port->rate)
		return 0;

	q6voice_path_stop(p);
	*cur = *port;
	p->ready |= BIT(capture);

	if (p->ready != (BIT(0) | BIT(1)))
		return 0;

	return q6voice_path_start(p);
}

void q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	guard(mutex)(&p->lock);

	q6voice_path_stop(p);
	p->ready &= ~BIT(capture);
}

bool q6voice_get_mute(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	guard(mutex)(&v->paths[path].lock);
	return v->paths[path].mute[capture];
}

/**
 * q6voice_set_mute() - mute one direction of a voice path
 * @v: voice driver
 * @path: voice path
 * @capture: direction: TX (true) or RX (false)
 * @mute: mute or unmute
 *
 * Applies to the running call, if there is one, and to the next ones.
 *
 * Return: 1 if the setting changed, 0 if not or a negative error code
 */
int q6voice_set_mute(struct q6voice *v, enum q6voice_path_type path, bool capture,
		     bool mute)
{
	struct q6voice_path *p = &v->paths[path];
	int ret;

	guard(mutex)(&p->lock);

	if (p->mute[capture] == mute)
		return 0;

	if (p->cvp) {
		ret = q6voice_send_mute(p->cvs, p->cvp, capture, mute);
		if (ret)
			return ret;
	}

	p->mute[capture] = mute;

	return 1;
}

unsigned int q6voice_get_volume(struct q6voice *v, enum q6voice_path_type path)
{
	guard(mutex)(&v->paths[path].lock);
	return v->paths[path].volume;
}

/**
 * q6voice_set_volume() - set the RX volume of a voice path
 * @v: voice driver
 * @path: voice path
 * @volume: 0 to Q6VOICE_VOLUME_MAX, -21 dB to 0 dB in 3 dB steps
 *
 * The gain is that of the RX channel mixer, which runs where the vocproc's
 * mono output is spread over a stereo port; a call on a mono port keeps
 * full scale. Applies to the running call, if there is one, and to the next
 * ones.
 *
 * Return: 1 if the setting changed, 0 if not or a negative error code
 */
int q6voice_set_volume(struct q6voice *v, enum q6voice_path_type path,
		       unsigned int volume)
{
	struct q6voice_path *p = &v->paths[path];
	int ret;

	if (volume > Q6VOICE_VOLUME_MAX)
		return -EINVAL;

	guard(mutex)(&p->lock);

	if (p->volume == volume)
		return 0;

	if (p->cvp && p->rx_mixer) {
		ret = q6cvp_set_rx_gain(p->cvp, &p->port[0], q6voice_volume_q14[volume]);
		if (ret)
			return ret;
	}

	p->volume = volume;

	return 1;
}

u32 q6voice_get_topology(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	return v->paths[path].topology[capture];
}

void q6voice_set_topology(struct q6voice *v, enum q6voice_path_type path, bool capture,
			  u32 topology)
{
	guard(mutex)(&v->paths[path].lock);
	v->paths[path].topology[capture] = topology;
}

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	int i;

	for (i = 0; i < Q6VOICE_PATH_COUNT; i++) {
		q6voice_path_stop(&v->paths[i]);
		mutex_destroy(&v->paths[i].lock);
	}
}

struct q6voice *q6voice_create(struct device *dev)
{
	struct q6voice *v;
	int i, ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < Q6VOICE_PATH_COUNT; i++) {
		struct q6voice_path *p = &v->paths[i];

		p->dev = dev;
		p->type = i;
		p->topology[0] = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;
		/* Like downstream without calibration data */
		p->topology[1] = VSS_IVOCPROC_TOPOLOGY_ID_NONE;
		p->volume = Q6VOICE_VOLUME_MAX;
		mutex_init(&p->lock);
	}

	ret = devm_add_action_or_reset(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}

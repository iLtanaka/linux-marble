// SPDX-License-Identifier: GPL-2.0
/*
 * Low-Power Island (LPI) hostless graph and module event interface for q6apm.
 *
 * Exposes /dev/q6apm-lpi so userspace can run always-on LPASS Island audio
 * detection graphs (Silence Detection, HWAAD+DAM, ACD/eNPU speech gating) on
 * VA_CODEC_DMA_TX_0 and block in poll()/read() across s2idle until the ADSP
 * delivers an APM_EVENT_MODULE_TO_CLIENT wakeup notification.
 */

#include <linux/anon_inodes.h>
#include <linux/cleanup.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <sound/core.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <uapi/sound/q6apm-lpi.h>
#include "audioreach.h"
#include "q6apm-hostless.h"
#include "q6apm-lpi.h"
#include "q6apm-voice-backend.h"

#define Q6APM_LPI_EVENT_RING_SIZE	16

struct q6apm_lpi {
	struct kref refcount;
	struct snd_soc_component *component;
	struct device *dma_dev;
	struct miscdevice miscdev;
	struct mutex lock; /* Serialize LPI session lifecycle and ioctls. */
	bool opened;
	bool gone;
	bool opening_va;
	bool irq_wake_armed;
	int glink_irq;
	struct q6apm_hostless *session;
	struct audioreach_graph_info info;
	struct audioreach_sub_graph sgs[Q6APM_LPI_MAX_SUBGRAPHS];
	struct snd_pcm_substream *va_stream;
	spinlock_t ev_lock; /* Protect async module event ring buffer. */
	wait_queue_head_t ev_wait;
	struct q6apm_lpi_event ring[Q6APM_LPI_EVENT_RING_SIZE];
	unsigned int ev_head;
	unsigned int ev_tail;
};

static void q6apm_lpi_release_kref(struct kref *kref)
{
	struct q6apm_lpi *lpi = container_of(kref, struct q6apm_lpi, refcount);

	kfree(lpi);
}

static const struct file_operations q6apm_lpi_va_file_ops = {
	.owner = THIS_MODULE,
};

static void q6apm_lpi_interval(struct snd_pcm_hw_params *params, int key, unsigned int val)
{
	struct snd_interval *interval = hw_param_interval(params, key);

	*interval = (struct snd_interval) { .min = val, .max = val, .integer = 1 };
}

static void q6apm_lpi_va_close(struct q6apm_lpi *lpi)
{
	if (!lpi->va_stream)
		return;
	scoped_guard(mutex, &lpi->va_stream->pcm->open_mutex)
		snd_pcm_release_substream(lpi->va_stream);
	lpi->va_stream = NULL;
}

static int q6apm_lpi_va_open(struct q6apm_lpi *lpi, u32 sample_rate, u32 channels)
{
	struct snd_soc_pcm_runtime *rtd, *selected = NULL;
	struct file *file __free(fput) = NULL;
	struct snd_pcm_hw_params *params __free(kfree) = NULL;
	int ret;

	if (!sample_rate)
		return 0;
	if ((sample_rate != 16000 && sample_rate != 48000) ||
	    (channels != 1 && channels != 2))
		return -EINVAL;

	params = kzalloc_obj(*params);
	if (!params)
		return -ENOMEM;

	for_each_card_rtds(lpi->component->card, rtd) {
		if (!strcmp(rtd->dai_link->name, Q6APM_LPI_VA_LINK)) {
			selected = rtd;
			break;
		}
	}
	if (!selected || !selected->pcm)
		return -ENODEV;

	file = anon_inode_getfile("[q6apm-lpi]", &q6apm_lpi_va_file_ops, NULL, O_RDWR);
	if (IS_ERR(file))
		return PTR_ERR(file);

	WRITE_ONCE(lpi->opening_va, true);
	scoped_guard(mutex, &selected->pcm->open_mutex)
		ret = snd_pcm_open_substream(selected->pcm, SNDRV_PCM_STREAM_CAPTURE,
					     file, &lpi->va_stream);
	WRITE_ONCE(lpi->opening_va, false);
	if (ret)
		return ret;

	_snd_pcm_hw_params_any(params);
	snd_mask_none(hw_param_mask(params, SNDRV_PCM_HW_PARAM_ACCESS));
	snd_mask_set(hw_param_mask(params, SNDRV_PCM_HW_PARAM_ACCESS),
		     SNDRV_PCM_ACCESS_RW_INTERLEAVED);
	snd_mask_none(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT));
	snd_mask_set_format(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT),
			    SNDRV_PCM_FORMAT_S16_LE);
	snd_mask_none(hw_param_mask(params, SNDRV_PCM_HW_PARAM_SUBFORMAT));
	snd_mask_set(hw_param_mask(params, SNDRV_PCM_HW_PARAM_SUBFORMAT),
		     SNDRV_PCM_SUBFORMAT_STD);
	q6apm_lpi_interval(params, SNDRV_PCM_HW_PARAM_RATE, sample_rate);
	q6apm_lpi_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS, channels);
	q6apm_lpi_interval(params, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, 256);
	q6apm_lpi_interval(params, SNDRV_PCM_HW_PARAM_PERIODS, 2);
	q6apm_lpi_interval(params, SNDRV_PCM_HW_PARAM_BUFFER_SIZE, 512);

	ret = snd_pcm_kernel_ioctl(lpi->va_stream, SNDRV_PCM_IOCTL_HW_PARAMS, params);
	if (!ret)
		ret = snd_pcm_kernel_ioctl(lpi->va_stream, SNDRV_PCM_IOCTL_PREPARE, NULL);
	if (ret)
		q6apm_lpi_va_close(lpi);
	return ret;
}

static void q6apm_lpi_event_handler(u32 module_iid, u32 event_id,
				    const void *payload, size_t size, void *priv)
{
	struct q6apm_lpi *lpi = priv;
	struct q6apm_lpi_event *ev;
	unsigned long flags;
	unsigned int next;

	spin_lock_irqsave(&lpi->ev_lock, flags);
	next = (lpi->ev_head + 1) % Q6APM_LPI_EVENT_RING_SIZE;
	if (next == lpi->ev_tail)
		lpi->ev_tail = (lpi->ev_tail + 1) % Q6APM_LPI_EVENT_RING_SIZE;
	ev = &lpi->ring[lpi->ev_head];
	ev->module_iid = module_iid;
	ev->event_id = event_id;
	ev->payload_size = min_t(size_t, size, Q6APM_LPI_MAX_EVENT_DATA);
	ev->reserved = 0;
	ev->timestamp_ns = ktime_get_boottime_ns();
	if (ev->payload_size)
		memcpy(ev->payload, payload, ev->payload_size);
	lpi->ev_head = next;
	spin_unlock_irqrestore(&lpi->ev_lock, flags);

	wake_up_interruptible(&lpi->ev_wait);
}

static void q6apm_lpi_set_irq_wake(struct q6apm_lpi *lpi, bool arm)
{
	int ret;

	if (lpi->glink_irq <= 0 || lpi->irq_wake_armed == arm)
		return;
	ret = arm ? enable_irq_wake(lpi->glink_irq) : disable_irq_wake(lpi->glink_irq);
	if (ret) {
		dev_warn(lpi->dma_dev, "failed to %s glink IRQ %d wake: %d\n",
			 arm ? "enable" : "disable", lpi->glink_irq, ret);
		return;
	}
	lpi->irq_wake_armed = arm;
}

static int q6apm_lpi_close_locked(struct q6apm_lpi *lpi)
{
	int ret = 0;

	q6apm_lpi_set_irq_wake(lpi, false);
	if (lpi->session) {
		q6apm_hostless_set_event_cb(lpi->session, NULL, NULL);
		ret = q6apm_hostless_destroy(lpi->session);
		if (!ret)
			lpi->session = NULL;
	}
	if (!ret || lpi->gone)
		q6apm_lpi_va_close(lpi);
	return ret;
}

static int q6apm_lpi_open_graph_locked(struct q6apm_lpi *lpi,
				       const struct q6apm_lpi_open *req)
{
	void *buf __free(kvfree) = NULL;
	unsigned long flags;
	u32 i;
	int ret;

	if (lpi->session)
		return -EBUSY;
	if (!req->num_sub_graphs || req->num_sub_graphs > Q6APM_LPI_MAX_SUBGRAPHS ||
	    !req->payload_size || req->payload_size > Q6APM_LPI_MAX_BLOB_SIZE ||
	    (req->payload_size % 8))
		return -EINVAL;

	buf = kvmalloc(req->payload_size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (copy_from_user(buf, u64_to_user_ptr(req->payload_ptr), req->payload_size))
		return -EFAULT;

	ret = q6apm_lpi_va_open(lpi, req->sample_rate, req->channels);
	if (ret)
		return ret;

	memset(&lpi->info, 0, sizeof(lpi->info));
	INIT_LIST_HEAD(&lpi->info.sg_list);
	lpi->info.num_sub_graphs = req->num_sub_graphs;
	for (i = 0; i < req->num_sub_graphs; i++) {
		if (!req->sub_graph_ids[i]) {
			q6apm_lpi_va_close(lpi);
			return -EINVAL;
		}
		memset(&lpi->sgs[i], 0, sizeof(lpi->sgs[i]));
		lpi->sgs[i].sub_graph_id = req->sub_graph_ids[i];
		lpi->sgs[i].scenario_id = APM_SUB_GRAPH_SID_AUDIO_RECORD;
		list_add_tail(&lpi->sgs[i].node, &lpi->info.sg_list);
	}

	lpi->session = q6apm_hostless_create(lpi->dma_dev, &lpi->info);
	if (IS_ERR(lpi->session)) {
		ret = PTR_ERR(lpi->session);
		lpi->session = NULL;
		q6apm_lpi_va_close(lpi);
		return ret;
	}

	spin_lock_irqsave(&lpi->ev_lock, flags);
	lpi->ev_head = 0;
	lpi->ev_tail = 0;
	spin_unlock_irqrestore(&lpi->ev_lock, flags);

	q6apm_hostless_set_event_cb(lpi->session, q6apm_lpi_event_handler, lpi);
	ret = q6apm_hostless_open_payload(lpi->session, buf, req->payload_size);
	if (ret) {
		q6apm_lpi_close_locked(lpi);
		return ret;
	}
	return 0;
}

static int q6apm_lpi_fop_open(struct inode *inode, struct file *file)
{
	struct miscdevice *mdev = file->private_data;
	struct q6apm_lpi *lpi = container_of(mdev, struct q6apm_lpi, miscdev);

	guard(mutex)(&lpi->lock);
	if (lpi->gone)
		return -ENODEV;
	if (lpi->opened)
		return -EBUSY;
	kref_get(&lpi->refcount);
	lpi->opened = true;
	file->private_data = lpi;
	return 0;
}

static int q6apm_lpi_fop_release(struct inode *inode, struct file *file)
{
	struct q6apm_lpi *lpi = file->private_data;

	scoped_guard(mutex, &lpi->lock) {
		if (!lpi->gone)
			q6apm_lpi_close_locked(lpi);
		lpi->opened = false;
	}
	kref_put(&lpi->refcount, q6apm_lpi_release_kref);
	return 0;
}

static ssize_t q6apm_lpi_fop_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct q6apm_lpi *lpi = file->private_data;
	struct q6apm_lpi_event ev;
	unsigned long flags;
	bool have_ev = false;

	if (count < sizeof(ev))
		return -EINVAL;

	for (;;) {
		spin_lock_irqsave(&lpi->ev_lock, flags);
		if (lpi->ev_head != lpi->ev_tail) {
			ev = lpi->ring[lpi->ev_tail];
			lpi->ev_tail = (lpi->ev_tail + 1) % Q6APM_LPI_EVENT_RING_SIZE;
			have_ev = true;
		}
		spin_unlock_irqrestore(&lpi->ev_lock, flags);
		if (have_ev)
			break;
		if (READ_ONCE(lpi->gone))
			return -ENODEV;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		if (wait_event_interruptible(lpi->ev_wait,
					     READ_ONCE(lpi->ev_head) != READ_ONCE(lpi->ev_tail) ||
					     READ_ONCE(lpi->gone)))
			return -ERESTARTSYS;
	}

	if (copy_to_user(ubuf, &ev, sizeof(ev)))
		return -EFAULT;
	return sizeof(ev);
}

static __poll_t q6apm_lpi_fop_poll(struct file *file, poll_table *wait)
{
	struct q6apm_lpi *lpi = file->private_data;
	__poll_t mask = 0;
	unsigned long flags;

	poll_wait(file, &lpi->ev_wait, wait);
	spin_lock_irqsave(&lpi->ev_lock, flags);
	if (lpi->ev_head != lpi->ev_tail)
		mask |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&lpi->ev_lock, flags);
	if (READ_ONCE(lpi->gone))
		mask |= EPOLLHUP | EPOLLERR;
	return mask;
}

static long q6apm_lpi_fop_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct q6apm_lpi *lpi = file->private_data;
	void __user *uarg = (void __user *)arg;
	int ret;

	guard(mutex)(&lpi->lock);
	if (lpi->gone)
		return -ENODEV;
	switch (cmd) {
	case Q6APM_LPI_IOC_OPEN: {
		struct q6apm_lpi_open req;

		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;
		return q6apm_lpi_open_graph_locked(lpi, &req);
	}
	case Q6APM_LPI_IOC_SET_CFG:
	case Q6APM_LPI_IOC_REGISTER_CFG: {
		void *buf __free(kvfree) = NULL;
		struct q6apm_lpi_blob req;

		if (!lpi->session)
			return -EINVAL;
		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;
		if (!req.payload_size || req.payload_size > Q6APM_LPI_MAX_BLOB_SIZE)
			return -EINVAL;
		buf = kvmalloc(req.payload_size, GFP_KERNEL);
		if (!buf)
			return -ENOMEM;
		if (copy_from_user(buf, u64_to_user_ptr(req.payload_ptr), req.payload_size))
			return -EFAULT;
		if (cmd == Q6APM_LPI_IOC_SET_CFG)
			return q6apm_hostless_set_payload(lpi->session, req.destination,
							  buf, req.payload_size);
		return q6apm_hostless_register_cfg(lpi->session, buf, req.payload_size);
	}
	case Q6APM_LPI_IOC_REGISTER_EVENT: {
		void *buf __free(kfree) = NULL;
		struct q6apm_lpi_event_reg req;

		if (!lpi->session)
			return -EINVAL;
		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;
		if (req.cfg_size > 16384)
			return -E2BIG;
		if (req.cfg_size) {
			buf = kmalloc(req.cfg_size, GFP_KERNEL);
			if (!buf)
				return -ENOMEM;
			if (copy_from_user(buf, u64_to_user_ptr(req.cfg_ptr), req.cfg_size))
				return -EFAULT;
		}
		return q6apm_hostless_register_event(lpi->session, req.module_iid,
						     req.event_id, !!req.is_register,
						     buf, req.cfg_size);
	}
	case Q6APM_LPI_IOC_PREPARE:
		if (!lpi->session)
			return -EINVAL;
		return q6apm_hostless_prepare(lpi->session);
	case Q6APM_LPI_IOC_START:
		if (!lpi->session)
			return -EINVAL;
		ret = q6apm_hostless_start(lpi->session);
		if (!ret)
			q6apm_lpi_set_irq_wake(lpi, true);
		return ret;
	case Q6APM_LPI_IOC_STOP:
		if (!lpi->session)
			return -EINVAL;
		q6apm_lpi_set_irq_wake(lpi, false);
		return q6apm_hostless_stop(lpi->session);
	case Q6APM_LPI_IOC_CLOSE:
		ret = q6apm_lpi_close_locked(lpi);
		return ret;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations q6apm_lpi_fops = {
	.owner		= THIS_MODULE,
	.open		= q6apm_lpi_fop_open,
	.release	= q6apm_lpi_fop_release,
	.read		= q6apm_lpi_fop_read,
	.poll		= q6apm_lpi_fop_poll,
	.unlocked_ioctl	= q6apm_lpi_fop_ioctl,
};

static void q6apm_lpi_disconnect(struct q6apm_lpi *lpi)
{
	scoped_guard(mutex, &lpi->lock) {
		if (!lpi->gone) {
			WRITE_ONCE(lpi->gone, true);
			q6apm_lpi_close_locked(lpi);
			lpi->component = NULL;
		}
	}
	wake_up_interruptible_all(&lpi->ev_wait);
}

static int q6apm_lpi_dev_disconnect(struct snd_device *device)
{
	q6apm_lpi_disconnect(device->device_data);
	return 0;
}

static int q6apm_lpi_dev_free(struct snd_device *device)
{
	struct q6apm_lpi *lpi = device->device_data;

	kref_put(&lpi->refcount, q6apm_lpi_release_kref);
	return 0;
}

static const struct snd_device_ops q6apm_lpi_dev_ops = {
	.dev_disconnect = q6apm_lpi_dev_disconnect,
	.dev_free = q6apm_lpi_dev_free,
};

struct q6apm_lpi *q6apm_lpi_create(struct snd_soc_component *component)
{
	struct snd_soc_pcm_runtime *rtd;
	struct device *anc;
	struct q6apm_lpi *lpi;
	bool has_va_lpi = false;
	int ret;

	for_each_card_rtds(component->card, rtd) {
		if (!strcmp(rtd->dai_link->name, Q6APM_LPI_VA_LINK)) {
			has_va_lpi = true;
			break;
		}
	}
	if (!has_va_lpi)
		return NULL;

	lpi = kzalloc_obj(*lpi);
	if (!lpi)
		return ERR_PTR(-ENOMEM);

	kref_init(&lpi->refcount);
	lpi->component = component;
	lpi->dma_dev = component->dev;
	mutex_init(&lpi->lock);
	spin_lock_init(&lpi->ev_lock);
	init_waitqueue_head(&lpi->ev_wait);

	for (anc = lpi->dma_dev; anc; anc = anc->parent) {
		if (anc->of_node && of_node_name_eq(anc->of_node, "glink-edge")) {
			lpi->glink_irq = of_irq_get(anc->of_node, 0);
			if (lpi->glink_irq < 0)
				lpi->glink_irq = 0;
			break;
		}
	}

	device_init_wakeup(lpi->dma_dev, true);

	/*
	 * Register a card device so dev_disconnect closes lpi->va_stream
	 * during snd_card_disconnect_sync(), before soc_remove_link_dais()
	 * tears down DAI DAPM widgets on ADSP PDR/SSR.
	 */
	kref_get(&lpi->refcount);
	ret = snd_device_new(component->card->snd_card, SNDRV_DEV_LOWLEVEL,
			     lpi, &q6apm_lpi_dev_ops);
	if (ret) {
		kref_put(&lpi->refcount, q6apm_lpi_release_kref);
		kref_put(&lpi->refcount, q6apm_lpi_release_kref);
		return ERR_PTR(ret);
	}

	lpi->miscdev.minor = MISC_DYNAMIC_MINOR;
	lpi->miscdev.name = "q6apm-lpi";
	lpi->miscdev.fops = &q6apm_lpi_fops;
	lpi->miscdev.parent = lpi->dma_dev;
	ret = misc_register(&lpi->miscdev);
	if (ret) {
		snd_device_free(component->card->snd_card, lpi);
		kref_put(&lpi->refcount, q6apm_lpi_release_kref);
		return ERR_PTR(ret);
	}

	return lpi;
}

void q6apm_lpi_free(struct q6apm_lpi *lpi)
{
	if (!lpi)
		return;
	misc_deregister(&lpi->miscdev);
	q6apm_lpi_disconnect(lpi);
	kref_put(&lpi->refcount, q6apm_lpi_release_kref);
}

bool q6apm_lpi_backend_allowed(struct q6apm_lpi *lpi)
{
	return lpi && READ_ONCE(lpi->opening_va);
}

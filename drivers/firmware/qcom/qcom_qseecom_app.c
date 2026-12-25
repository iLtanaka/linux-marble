// SPDX-License-Identifier: GPL-2.0-only
/*
 * Userspace character device interface for preloaded Qualcomm QSEECOM
 * trusted applications and listener callbacks.
 */

#include <linux/capability.h>
#include <linux/errno.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <uapi/linux/qcom_qseecom.h>

#define QSEECOM_LISTENER_TIMEOUT	(10 * HZ)

struct qcom_qseecom_listener {
	struct list_head node;
	struct kref refcount;
	u32 id;
	struct qcom_tzmem_pool *pool;
	void *buf;
	size_t size;
	size_t alloc_size;

	/* Protects pending/in-flight/ready/closing state */
	spinlock_t lock;
	wait_queue_head_t req_wq;
	wait_queue_head_t rsp_wq;
	bool req_pending;
	bool in_flight;
	bool rsp_ready;
	bool closing;
	int rsp_status;
};

struct qcom_qseecom_file {
	/* Protects listener registration state for this file */
	struct mutex lock;
	struct qcom_qseecom_listener *listener;
};

static struct qcom_tzmem_pool *qseecom_pool;
static DEFINE_MUTEX(qseecom_listeners_lock);
static LIST_HEAD(qseecom_listeners);

static void qseecom_listener_free(struct kref *kref)
{
	struct qcom_qseecom_listener *l =
		container_of(kref, struct qcom_qseecom_listener, refcount);

	if (l->buf) {
		memzero_explicit(l->buf, l->alloc_size);
		qcom_tzmem_free(l->buf);
	}
	if (l->pool)
		qcom_tzmem_pool_free(l->pool);
	kfree(l);
}

static struct qcom_qseecom_listener *qseecom_listener_find_get(u32 id)
{
	struct qcom_qseecom_listener *l;

	mutex_lock(&qseecom_listeners_lock);
	list_for_each_entry(l, &qseecom_listeners, node) {
		if (l->id == id) {
			kref_get(&l->refcount);
			mutex_unlock(&qseecom_listeners_lock);
			return l;
		}
	}
	mutex_unlock(&qseecom_listeners_lock);
	return NULL;
}

static int qseecom_dispatch_listener(u32 listener_id, void *ctx)
{
	struct qcom_qseecom_listener *l;
	unsigned long flags;
	long waited;
	int ret = -ENOENT;

	(void)ctx;

	l = qseecom_listener_find_get(listener_id);
	if (!l)
		return -ENOENT;

	spin_lock_irqsave(&l->lock, flags);
	if (l->closing) {
		spin_unlock_irqrestore(&l->lock, flags);
		kref_put(&l->refcount, qseecom_listener_free);
		return -ENODEV;
	}
	l->req_pending = true;
	l->in_flight = false;
	l->rsp_ready = false;
	l->rsp_status = -EIO;
	spin_unlock_irqrestore(&l->lock, flags);

	wake_up_interruptible(&l->req_wq);

	waited = wait_event_timeout(l->rsp_wq,
				    READ_ONCE(l->rsp_ready) ||
				    READ_ONCE(l->closing),
				    QSEECOM_LISTENER_TIMEOUT);

	spin_lock_irqsave(&l->lock, flags);
	if (l->rsp_ready) {
		ret = l->rsp_status;
		l->rsp_ready = false;
	} else if (l->closing) {
		l->req_pending = false;
		l->in_flight = false;
		ret = -ENODEV;
	} else if (waited == 0) {
		l->req_pending = false;
		l->in_flight = false;
		ret = -ETIMEDOUT;
	}
	spin_unlock_irqrestore(&l->lock, flags);

	kref_put(&l->refcount, qseecom_listener_free);
	return ret;
}

static int qseecom_app_open(struct inode *inode, struct file *file)
{
	struct qcom_qseecom_file *priv;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;

	priv = kzalloc_obj(*priv);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->lock);
	file->private_data = priv;
	return 0;
}

static int qseecom_app_release(struct inode *inode, struct file *file)
{
	struct qcom_qseecom_file *priv = file->private_data;
	struct qcom_qseecom_listener *l;
	unsigned long flags;

	if (!priv)
		return 0;

	l = priv->listener;
	if (l) {
		mutex_lock(&qseecom_listeners_lock);
		list_del_init(&l->node);
		mutex_unlock(&qseecom_listeners_lock);

		spin_lock_irqsave(&l->lock, flags);
		l->closing = true;
		spin_unlock_irqrestore(&l->lock, flags);

		wake_up_interruptible_all(&l->req_wq);
		wake_up_all(&l->rsp_wq);

		/*
		 * Serialized against in-flight app_send transactions in
		 * qcom_scm, so TZ has completed using l->buf before we drop
		 * our reference.
		 */
		qcom_scm_qseecom_listener_unregister(l->id);
		kref_put(&l->refcount, qseecom_listener_free);
	}

	kfree(priv);
	return 0;
}

static long qseecom_ioc_lookup(void __user *argp)
{
	struct qcom_qseecom_lookup lk;
	size_t len;
	int ret;

	if (copy_from_user(&lk, argp, sizeof(lk)))
		return -EFAULT;
	if (lk.reserved)
		return -EINVAL;

	len = strnlen(lk.name, sizeof(lk.name));
	if (!len || len == sizeof(lk.name))
		return -EINVAL;

	ret = qcom_scm_qseecom_app_get_id(lk.name, &lk.app_id);
	if (ret)
		return ret;

	if (copy_to_user(argp, &lk, sizeof(lk)))
		return -EFAULT;

	return 0;
}

static long qseecom_ioc_send(void __user *argp)
{
	struct qcom_qseecom_send send;
	size_t req_aligned, rsp_aligned, total;
	void *buf, *rsp;
	int ret;

	if (copy_from_user(&send, argp, sizeof(send)))
		return -EFAULT;
	if (send.reserved || !send.app_id || !send.req_len || !send.rsp_len)
		return -EINVAL;
	if (send.req_len > QCOM_QSEECOM_MAX_SEND_BUF ||
	    send.rsp_len > QCOM_QSEECOM_MAX_SEND_BUF)
		return -EINVAL;

	req_aligned = ALIGN(send.req_len, 64);
	rsp_aligned = ALIGN(send.rsp_len, 64);
	if (req_aligned > QCOM_QSEECOM_MAX_SEND_BUF ||
	    rsp_aligned > QCOM_QSEECOM_MAX_SEND_BUF - req_aligned)
		return -EINVAL;

	total = req_aligned + rsp_aligned;
	buf = qcom_tzmem_alloc(qseecom_pool, total, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	memset(buf, 0, total);
	rsp = buf + req_aligned;

	if (copy_from_user(buf, u64_to_user_ptr(send.req_ptr), send.req_len)) {
		ret = -EFAULT;
		goto out;
	}

	ret = qcom_scm_qseecom_app_send_cb(send.app_id, buf, send.req_len,
					   rsp, send.rsp_len,
					   qseecom_dispatch_listener, NULL);
	if (!ret && copy_to_user(u64_to_user_ptr(send.rsp_ptr),
				 rsp, send.rsp_len))
		ret = -EFAULT;

out:
	memzero_explicit(buf, total);
	qcom_tzmem_free(buf);
	return ret;
}

static long qseecom_ioc_register_listener(struct qcom_qseecom_file *priv,
					  void __user *argp)
{
	struct qcom_qseecom_listener_reg reg;
	struct qcom_qseecom_listener *l, *iter;
	int ret;

	if (copy_from_user(&reg, argp, sizeof(reg)))
		return -EFAULT;
	if (!reg.listener_id || !reg.buf_size ||
	    reg.buf_size > QCOM_QSEECOM_MAX_LISTENER_BUF)
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (priv->listener) {
		mutex_unlock(&priv->lock);
		return -EBUSY;
	}

	l = kzalloc_obj(*l);
	if (!l) {
		mutex_unlock(&priv->lock);
		return -ENOMEM;
	}

	l->alloc_size = ALIGN(reg.buf_size, PAGE_SIZE);
	{
		struct qcom_tzmem_pool_config lcfg = {
			.initial_size	= l->alloc_size,
			.policy		= QCOM_TZMEM_POLICY_STATIC,
			.max_size	= l->alloc_size,
		};

		l->pool = qcom_tzmem_pool_new(&lcfg);
		if (IS_ERR(l->pool)) {
			ret = PTR_ERR(l->pool);
			l->pool = NULL;
			kfree(l);
			mutex_unlock(&priv->lock);
			return ret;
		}
	}
	l->buf = qcom_tzmem_alloc(l->pool, l->alloc_size, GFP_KERNEL);
	if (!l->buf) {
		qcom_tzmem_pool_free(l->pool);
		kfree(l);
		mutex_unlock(&priv->lock);
		return -ENOMEM;
	}
	memset(l->buf, 0, l->alloc_size);
	l->id = reg.listener_id;
	l->size = reg.buf_size;
	kref_init(&l->refcount);
	spin_lock_init(&l->lock);
	init_waitqueue_head(&l->req_wq);
	init_waitqueue_head(&l->rsp_wq);
	INIT_LIST_HEAD(&l->node);

	mutex_lock(&qseecom_listeners_lock);
	list_for_each_entry(iter, &qseecom_listeners, node) {
		if (iter->id == reg.listener_id) {
			mutex_unlock(&qseecom_listeners_lock);
			kref_put(&l->refcount, qseecom_listener_free);
			mutex_unlock(&priv->lock);
			return -EEXIST;
		}
	}

	ret = qcom_scm_qseecom_listener_register(l->id, l->buf, l->alloc_size);
	if (ret) {
		mutex_unlock(&qseecom_listeners_lock);
		kref_put(&l->refcount, qseecom_listener_free);
		mutex_unlock(&priv->lock);
		return ret;
	}

	list_add_tail(&l->node, &qseecom_listeners);
	mutex_unlock(&qseecom_listeners_lock);

	priv->listener = l;
	mutex_unlock(&priv->lock);
	return 0;
}

static long qseecom_ioc_listener_wait(struct qcom_qseecom_file *priv,
				      void __user *argp)
{
	struct qcom_qseecom_listener_buf io;
	struct qcom_qseecom_listener *l;
	unsigned long flags;
	int ret;

	if (copy_from_user(&io, argp, sizeof(io)))
		return -EFAULT;

	mutex_lock(&priv->lock);
	l = priv->listener;
	if (!l) {
		mutex_unlock(&priv->lock);
		return -EINVAL;
	}
	if (io.buf_size != l->size) {
		mutex_unlock(&priv->lock);
		return -EINVAL;
	}
	kref_get(&l->refcount);
	mutex_unlock(&priv->lock);

	ret = wait_event_interruptible(l->req_wq,
				       READ_ONCE(l->req_pending) ||
				       READ_ONCE(l->closing));
	if (ret) {
		kref_put(&l->refcount, qseecom_listener_free);
		return ret;
	}

	spin_lock_irqsave(&l->lock, flags);
	if (l->closing) {
		spin_unlock_irqrestore(&l->lock, flags);
		kref_put(&l->refcount, qseecom_listener_free);
		return -ENODEV;
	}
	if (!l->req_pending) {
		spin_unlock_irqrestore(&l->lock, flags);
		kref_put(&l->refcount, qseecom_listener_free);
		return -EAGAIN;
	}
	l->req_pending = false;
	l->in_flight = true;
	spin_unlock_irqrestore(&l->lock, flags);

	if (copy_to_user(u64_to_user_ptr(io.buf_ptr), l->buf, l->size)) {
		spin_lock_irqsave(&l->lock, flags);
		l->in_flight = false;
		l->rsp_status = -EFAULT;
		l->rsp_ready = true;
		spin_unlock_irqrestore(&l->lock, flags);
		wake_up(&l->rsp_wq);
		kref_put(&l->refcount, qseecom_listener_free);
		return -EFAULT;
	}

	kref_put(&l->refcount, qseecom_listener_free);
	return 0;
}

static long qseecom_ioc_listener_reply(struct qcom_qseecom_file *priv,
				       void __user *argp)
{
	struct qcom_qseecom_listener_buf io;
	struct qcom_qseecom_listener *l;
	unsigned long flags;
	int ret = 0;

	if (copy_from_user(&io, argp, sizeof(io)))
		return -EFAULT;

	mutex_lock(&priv->lock);
	l = priv->listener;
	if (!l || io.buf_size != l->size) {
		mutex_unlock(&priv->lock);
		return -EINVAL;
	}
	kref_get(&l->refcount);
	mutex_unlock(&priv->lock);

	spin_lock_irqsave(&l->lock, flags);
	if (l->closing || !l->in_flight) {
		spin_unlock_irqrestore(&l->lock, flags);
		kref_put(&l->refcount, qseecom_listener_free);
		return -EINVAL;
	}
	spin_unlock_irqrestore(&l->lock, flags);

	if (copy_from_user(l->buf, u64_to_user_ptr(io.buf_ptr), l->size))
		ret = -EFAULT;

	spin_lock_irqsave(&l->lock, flags);
	l->in_flight = false;
	l->rsp_status = ret ? ret : io.status;
	l->rsp_ready = true;
	spin_unlock_irqrestore(&l->lock, flags);

	wake_up(&l->rsp_wq);
	kref_put(&l->refcount, qseecom_listener_free);
	return ret;
}

static long qseecom_app_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	struct qcom_qseecom_file *priv = file->private_data;
	void __user *argp = (void __user *)arg;

	switch (cmd) {
	case QCOM_QSEECOM_IOC_LOOKUP:
		return qseecom_ioc_lookup(argp);
	case QCOM_QSEECOM_IOC_SEND:
		return qseecom_ioc_send(argp);
	case QCOM_QSEECOM_IOC_REGISTER_LISTENER:
		return qseecom_ioc_register_listener(priv, argp);
	case QCOM_QSEECOM_IOC_LISTENER_WAIT:
		return qseecom_ioc_listener_wait(priv, argp);
	case QCOM_QSEECOM_IOC_LISTENER_REPLY:
		return qseecom_ioc_listener_reply(priv, argp);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations qseecom_app_fops = {
	.owner		= THIS_MODULE,
	.open		= qseecom_app_open,
	.release	= qseecom_app_release,
	.unlocked_ioctl	= qseecom_app_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static struct miscdevice qseecom_app_miscdev = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "qseecom_app",
	.fops	= &qseecom_app_fops,
	.mode	= 0600,
};

static int qcom_qseecom_app_probe(struct platform_device *pdev)
{
	struct qcom_tzmem_pool_config cfg = {
		.initial_size	= SZ_128K,
		.policy		= QCOM_TZMEM_POLICY_ON_DEMAND,
		.increment	= SZ_128K,
		.max_size	= SZ_2M,
	};

	qseecom_pool = devm_qcom_tzmem_pool_new(&pdev->dev, &cfg);
	if (IS_ERR(qseecom_pool))
		return PTR_ERR(qseecom_pool);

	return misc_register(&qseecom_app_miscdev);
}

static void qcom_qseecom_app_remove(struct platform_device *pdev)
{
	misc_deregister(&qseecom_app_miscdev);
	qseecom_pool = NULL;
}

static struct platform_driver qcom_qseecom_app_driver = {
	.driver = {
		.name	= "qcom_qseecom_app",
	},
	.probe	= qcom_qseecom_app_probe,
	.remove	= qcom_qseecom_app_remove,
};
module_platform_driver(qcom_qseecom_app_driver);

MODULE_ALIAS("platform:qcom_qseecom_app");
MODULE_DESCRIPTION("Qualcomm QSEECOM userspace application and listener bridge");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * fpc-qsee - load and drive an FPC1020 fingerprint trusted application.
 *
 * TrustZone owns the sensor's SPI bus; Linux only controls its reset line,
 * watches its interrupt and carries one command page at a time to the signed
 * application named by firmware-name. The same application calls back into
 * the normal world for its template database through the file service
 * (listener 0xa), which this driver exposes on a second node.
 *
 * The transfer layout (a 64-byte request with a page size and the page's
 * physical address, and a command block at the start of that page) follows
 * the FPC TEE architecture documented by the Surface Duo mainline work.
 */
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>

#include <uapi/linux/fpc_qsee.h>

#define FPC_TA_NAME		"fpctzappfingerprint"
/*
 * The application uses two of the vendor's host services: the plain file
 * service (0xa, 20 KiB messages) for POSIX-shaped reads, and the
 * GlobalPlatform secure-file service (0x7000, 504 KiB messages) that backs
 * FPC's gpFileIO/SFS layer. Both live in the same listener node; the header
 * carries the id so the daemon can answer in the right dialect.
 */
#define FPC_FS_LISTENER_ID	0xa
#define FPC_FS_LISTENER_SIZE	FPC_QSEE_LISTENER_SIZE
#define FPC_GPFS_LISTENER_ID	0x7000
#define FPC_GPFS_LISTENER_SIZE	(504 * 1024)
#define FPC_LISTENER_SLOTS	2
#define FPC_LISTENER_MAX_SIZE	FPC_GPFS_LISTENER_SIZE
#define FPC_TRANSFER_SIZE	64
#define FPC_TIMEOUT_MS		2000

struct fpc_qsee {
	struct device *dev;
	struct miscdevice cmd_misc;
	struct miscdevice lst_misc;
	struct gpio_desc *reset;
	struct gpio_desc *irq;
	struct regulator *vdd;
	bool vdd_on;
	int irq_num;

	struct mutex cmd_lock;		/* one command page at a time */
	struct qcom_tzmem_pool *pool;
	u32 *req;
	u32 *rsp;
	u32 *sh;

	wait_queue_head_t irq_wq;
	bool irq_seen;

	/* The host-service listeners: one request at a time, served by one
	 * daemon. Slot 0 is the plain file service, slot 1 the GPFS one.
	 */
	struct mutex lst_lock;
	struct completion lst_done;
	wait_queue_head_t lst_wq;
	void *lst_buf[FPC_LISTENER_SLOTS];
	size_t lst_size[FPC_LISTENER_SLOTS];
	u32 lst_id[FPC_LISTENER_SLOTS];
	int lst_active;
	bool lst_pending;
	bool lst_taken;
	bool lst_registered[FPC_LISTENER_SLOTS];
	bool lst_open;
	int lst_status;

	atomic_t open_count;
	wait_queue_head_t open_wq;
	bool removing;

	u32 app_id;
	bool started;
};

static int fpc_cmd_open(struct inode *inode, struct file *file)
{
	struct fpc_qsee *d = container_of(file->private_data, struct fpc_qsee, cmd_misc);

	file->private_data = d;
	atomic_inc(&d->open_count);
	return 0;
}

static int fpc_cmd_release(struct inode *inode, struct file *file)
{
	struct fpc_qsee *d = file->private_data;

	/* Leave the sensor held in reset; the next operation releases it. */
	gpiod_set_value_cansleep(d->reset, 1);
	if (atomic_dec_and_test(&d->open_count))
		wake_up_all(&d->open_wq);
	return 0;
}

static int fpc_listener_serve(u32 id, void *priv);

static int fpc_transfer(struct fpc_qsee *d, const void *in, size_t in_len, void *out,
			size_t out_len)
{
	phys_addr_t phys;
	int ret;

	if (in_len > FPC_QSEE_PAGE_SIZE || out_len > FPC_QSEE_PAGE_SIZE)
		return -EINVAL;

	mutex_lock(&d->cmd_lock);
	memset(d->req, 0, FPC_TRANSFER_SIZE);
	memset(d->rsp, 0, FPC_TRANSFER_SIZE);
	memset(d->sh, 0, FPC_QSEE_PAGE_SIZE);
	memcpy(d->sh, in, in_len);
	phys = qcom_tzmem_to_phys(d->sh);
	if (phys > U32_MAX) {
		mutex_unlock(&d->cmd_lock);
		return -EINVAL;
	}
	d->req[0] = FPC_QSEE_PAGE_SIZE;
	d->req[1] = (u32)phys;
	ret = qcom_scm_qseecom_app_send_cb(d->app_id, d->req, FPC_TRANSFER_SIZE,
					   d->rsp, FPC_TRANSFER_SIZE,
					   fpc_listener_serve, d);
	if (!ret)
		memcpy(out, d->sh, out_len);
	mutex_unlock(&d->cmd_lock);
	return ret;
}

static void fpc_build_info(struct fpc_qsee *d)
{
	u32 *page = kzalloc(FPC_QSEE_PAGE_SIZE, GFP_KERNEL);

	if (!page)
		return;
	page[0] = 0x0c;
	page[1] = 0x01;
	page[4] = 1024;
	if (!fpc_transfer(d, page, FPC_QSEE_PAGE_SIZE, page, FPC_QSEE_PAGE_SIZE) &&
	    !page[2])
		dev_info(d->dev, "build info: %.*s\n", 200, (char *)page + 20);
	kfree(page);
}

static long fpc_cmd_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct fpc_qsee *d = file->private_data;
	void __user *argp = (void __user *)arg;

	switch (cmd) {
	case FPC_QSEE_IOC_CMD: {
		struct fpc_qsee_cmd *c;
		int ret;

		c = memdup_user(argp, sizeof(*c));
		if (IS_ERR(c))
			return PTR_ERR(c);
		if (c->size > FPC_QSEE_PAGE_SIZE) {
			kfree(c);
			return -EINVAL;
		}
		ret = fpc_transfer(d, c->data, c->size, c->data, FPC_QSEE_PAGE_SIZE);
		c->status = ret ? ret : (s32)((u32 *)c->data)[0];
		if (!ret && copy_to_user(argp, c, sizeof(*c)))
			ret = -EFAULT;
		kfree(c);
		return ret;
	}
	case FPC_QSEE_IOC_WAIT_IRQ: {
		struct fpc_qsee_irq q;
		long left;

		if (copy_from_user(&q, argp, sizeof(q)))
			return -EFAULT;
		if (!q.timeout_ms) {
			d->irq_seen = false;
			q.pending = 0;
			return copy_to_user(argp, &q, sizeof(q)) ? -EFAULT : 0;
		}
		/* A finger already on the sensor raises no new edge. */
		if (gpiod_get_value_cansleep(d->irq) > 0)
			d->irq_seen = true;
		left = wait_event_interruptible_timeout(d->irq_wq, d->irq_seen,
						      msecs_to_jiffies(q.timeout_ms));
		q.pending = d->irq_seen ? 1 : 0;
		if (copy_to_user(argp, &q, sizeof(q)))
			return -EFAULT;
		return left < 0 ? left : 0;
	}
	case FPC_QSEE_IOC_RESET: {
		struct fpc_qsee_reset r;

		if (copy_from_user(&r, argp, sizeof(r)))
			return -EFAULT;
		gpiod_set_value_cansleep(d->reset, r.assert ? 1 : 0);
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations fpc_cmd_fops = {
	.owner = THIS_MODULE,
	.open = fpc_cmd_open,
	.release = fpc_cmd_release,
	.unlocked_ioctl = fpc_cmd_ioctl,
	.llseek = noop_llseek,
};

static int fpc_listener_slot(u32 id)
{
	if (id == FPC_FS_LISTENER_ID)
		return 0;
	if (id == FPC_GPFS_LISTENER_ID)
		return 1;
	return -1;
}

/*
 * The trusted application's host-service callback, passed with every call
 * into the application. It runs with the QSEECOM send lock held, so it must
 * not issue a QSEECOM call; the daemon writes its answer into the registered
 * buffer and completes the request.
 */
static int fpc_listener_serve(u32 id, void *priv)
{
	struct fpc_qsee *d = priv;
	unsigned long left;
	int slot = fpc_listener_slot(id);

	if (slot < 0)
		return -EINVAL;
	if (d->removing || !READ_ONCE(d->lst_open))
		return -EIO;

	mutex_lock(&d->lst_lock);
	reinit_completion(&d->lst_done);
	d->lst_active = slot;
	d->lst_pending = true;
	d->lst_taken = false;
	d->lst_status = -EIO;
	mutex_unlock(&d->lst_lock);
	wake_up_interruptible(&d->lst_wq);

	left = wait_for_completion_timeout(&d->lst_done,
					   msecs_to_jiffies(FPC_TIMEOUT_MS));
	mutex_lock(&d->lst_lock);
	d->lst_pending = false;
	mutex_unlock(&d->lst_lock);
	if (!left) {
		dev_warn(d->dev, "listener %#x: no answer in %d ms\n", id,
			 FPC_TIMEOUT_MS);
		return -ETIMEDOUT;
	}
	return d->lst_status;
}

static int fpc_lst_open(struct inode *inode, struct file *file)
{
	struct fpc_qsee *d = container_of(file->private_data, struct fpc_qsee, lst_misc);

	mutex_lock(&d->lst_lock);
	if (d->lst_open) {
		mutex_unlock(&d->lst_lock);
		return -EBUSY;
	}
	d->lst_open = true;
	mutex_unlock(&d->lst_lock);
	file->private_data = d;
	atomic_inc(&d->open_count);
	return 0;
}

static int fpc_lst_release(struct inode *inode, struct file *file)
{
	struct fpc_qsee *d = file->private_data;

	WRITE_ONCE(d->lst_open, false);
	complete_all(&d->lst_done);
	if (atomic_dec_and_test(&d->open_count))
		wake_up_all(&d->open_wq);
	return 0;
}

static ssize_t fpc_lst_read(struct file *file, char __user *ubuf, size_t n,
			    loff_t *pos)
{
	struct fpc_qsee *d = file->private_data;
	struct fpc_qsee_listener_hdr hdr;
	int slot;

	if (wait_event_interruptible(d->lst_wq,
				     (d->lst_pending && !d->lst_taken) ||
				     d->removing))
		return -ERESTARTSYS;
	if (d->removing)
		return -ENODEV;
	if (n < sizeof(hdr))
		return -EINVAL;

	mutex_lock(&d->lst_lock);
	if (!d->lst_pending || d->lst_taken) {
		mutex_unlock(&d->lst_lock);
		return -EAGAIN;
	}
	slot = d->lst_active;
	if (n < sizeof(hdr) + d->lst_size[slot]) {
		mutex_unlock(&d->lst_lock);
		return -EINVAL;
	}
	hdr.id = d->lst_id[slot];
	hdr.size = d->lst_size[slot];
	if (copy_to_user(ubuf, &hdr, sizeof(hdr)) ||
	    copy_to_user(ubuf + sizeof(hdr), d->lst_buf[slot],
			 d->lst_size[slot])) {
		mutex_unlock(&d->lst_lock);
		return -EFAULT;
	}
	d->lst_taken = true;
	mutex_unlock(&d->lst_lock);
	return sizeof(hdr) + d->lst_size[slot];
}

static ssize_t fpc_lst_write(struct file *file, const char __user *ubuf, size_t n,
			     loff_t *pos)
{
	struct fpc_qsee *d = file->private_data;
	struct fpc_qsee_listener_reply reply;
	int slot;

	if (n < sizeof(reply) || n - sizeof(reply) > FPC_LISTENER_MAX_SIZE)
		return -EINVAL;
	if (copy_from_user(&reply, ubuf, sizeof(reply)))
		return -EFAULT;

	mutex_lock(&d->lst_lock);
	slot = d->lst_active;
	if (!d->lst_pending || !d->lst_taken || reply.id != d->lst_id[slot] ||
	    n - sizeof(reply) > d->lst_size[slot] ||
	    copy_from_user(d->lst_buf[slot], ubuf + sizeof(reply),
			   n - sizeof(reply))) {
		mutex_unlock(&d->lst_lock);
		return -EINVAL;
	}
	d->lst_status = reply.status;
	mutex_unlock(&d->lst_lock);
	complete(&d->lst_done);
	return n;
}

static __poll_t fpc_lst_poll(struct file *file, poll_table *wait)
{
	struct fpc_qsee *d = file->private_data;

	poll_wait(file, &d->lst_wq, wait);
	if (d->lst_pending && !d->lst_taken)
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

static const struct file_operations fpc_lst_fops = {
	.owner = THIS_MODULE,
	.open = fpc_lst_open,
	.release = fpc_lst_release,
	.read = fpc_lst_read,
	.write = fpc_lst_write,
	.poll = fpc_lst_poll,
	.llseek = noop_llseek,
};

static irqreturn_t fpc_irq_thread(int irq, void *data)
{
	struct fpc_qsee *d = data;

	/*
	 * The sensor also pulses the line while it is armed with no finger on
	 * it; only a line that stays high is a touch.
	 */
	if (gpiod_get_value_cansleep(d->irq) > 0) {
		d->irq_seen = true;
		wake_up_interruptible(&d->irq_wq);
	}
	return IRQ_HANDLED;
}

static void fpc_free_buffers(struct fpc_qsee *d)
{
	int i;

	for (i = 0; i < FPC_LISTENER_SLOTS; i++) {
		if (d->lst_buf[i]) {
			qcom_tzmem_free(d->lst_buf[i]);
			d->lst_buf[i] = NULL;
		}
	}
	if (d->sh) {
		qcom_tzmem_free(d->sh);
		d->sh = NULL;
	}
	if (d->rsp) {
		qcom_tzmem_free(d->rsp);
		d->rsp = NULL;
	}
	if (d->req) {
		qcom_tzmem_free(d->req);
		d->req = NULL;
	}
}

static int fpc_listener_setup(struct fpc_qsee *d)
{
	/*
	 * GPFS first: the secure world only serves the 504 KiB GPFS listener
	 * when its buffer starts at the pool base (1 MiB aligned).  Elsewhere
	 * the registration still succeeds, but the application's secure-file
	 * layer fails before it sends a request.
	 */
	static const int order[FPC_LISTENER_SLOTS] = { 1, 0 };
	int k, i, ret;

	d->lst_id[0] = FPC_FS_LISTENER_ID;
	d->lst_size[0] = FPC_FS_LISTENER_SIZE;
	d->lst_id[1] = FPC_GPFS_LISTENER_ID;
	d->lst_size[1] = FPC_GPFS_LISTENER_SIZE;

	for (k = 0; k < FPC_LISTENER_SLOTS; k++) {
		i = order[k];
		d->lst_buf[i] = qcom_tzmem_alloc(d->pool, d->lst_size[i],
						 GFP_KERNEL);
		if (!d->lst_buf[i]) {
			ret = -ENOMEM;
			goto err;
		}
		memset(d->lst_buf[i], 0, d->lst_size[i]);

		/*
		 * Clear an entry a previous load left in TZ: its unregister
		 * can be refused while the application is still running, and
		 * a stale id then makes this registration fail (-EINVAL).
		 */
		qcom_scm_qseecom_listener_unregister(d->lst_id[i]);

		ret = qcom_scm_qseecom_listener_register(d->lst_id[i],
							 d->lst_buf[i],
							 d->lst_size[i]);
		if (ret) {
			/*
			 * The plain file service is required. The GPFS one is
			 * what the application's secure-file layer uses; if
			 * the firmware refuses it, the sensor still works but
			 * its database cannot be persisted across reloads.
			 */
			if (i == 0)
				goto err;
			dev_warn(d->dev,
				 "cannot register listener %#x: %d (phys %#llx len %zu)\n",
				 d->lst_id[i], ret,
				 (unsigned long long)qcom_tzmem_to_phys(d->lst_buf[i]),
				 d->lst_size[i]);
			qcom_tzmem_free(d->lst_buf[i]);
			d->lst_buf[i] = NULL;
			continue;
		}

		d->lst_registered[i] = true;
		dev_dbg(d->dev, "listener %#x at %pa, %zu bytes\n", d->lst_id[i],
			&(phys_addr_t){ qcom_tzmem_to_phys(d->lst_buf[i]) },
			d->lst_size[i]);
	}
	return 0;

err:
	fpc_free_buffers(d);
	return ret;
}

static int fpc_probe(struct platform_device *pdev)
{
	struct fpc_qsee *d;
	const char *firmware;
	const struct firmware *fw;
	int ret;

	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = &pdev->dev;
	platform_set_drvdata(pdev, d);
	mutex_init(&d->cmd_lock);
	mutex_init(&d->lst_lock);
	init_completion(&d->lst_done);
	init_waitqueue_head(&d->irq_wq);
	init_waitqueue_head(&d->lst_wq);
	init_waitqueue_head(&d->open_wq);
	atomic_set(&d->open_count, 0);

	d->reset = devm_gpiod_get(&pdev->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(d->reset))
		return dev_err_probe(&pdev->dev, PTR_ERR(d->reset),
				     "no reset GPIO\n");
	d->irq = devm_gpiod_get(&pdev->dev, "interrupt", GPIOD_IN);
	if (IS_ERR(d->irq))
		return dev_err_probe(&pdev->dev, PTR_ERR(d->irq),
				     "no interrupt GPIO\n");
	d->irq_num = gpiod_to_irq(d->irq);
	if (d->irq_num < 0)
		return d->irq_num;
	ret = devm_request_threaded_irq(&pdev->dev, d->irq_num, NULL,
					fpc_irq_thread,
					IRQF_ONESHOT | IRQF_TRIGGER_RISING,
					"fpc-qsee", d);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "cannot request the interrupt\n");

	d->vdd = devm_regulator_get_optional(&pdev->dev, "vdd");
	if (IS_ERR(d->vdd)) {
		if (PTR_ERR(d->vdd) != -ENODEV)
			return dev_err_probe(&pdev->dev, PTR_ERR(d->vdd),
					     "cannot get vdd\n");
		d->vdd = NULL;
	} else {
		ret = regulator_enable(d->vdd);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "cannot enable vdd\n");
		d->vdd_on = true;
	}

	ret = device_property_read_string(&pdev->dev, "firmware-name", &firmware);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "no firmware-name\n");

	{
		struct qcom_tzmem_pool_config cfg = {
			.policy = QCOM_TZMEM_POLICY_STATIC,
			.initial_size = 1024 * 1024,
			.max_size = 1024 * 1024,
		};

		d->pool = devm_qcom_tzmem_pool_new(&pdev->dev, &cfg);
		if (IS_ERR(d->pool)) {
			ret = PTR_ERR(d->pool);
			goto err_pool;
		}
	}

	/*
	 * Register the host services before the application starts, the order
	 * the listener was first verified in: the TA asks for them as soon as
	 * it touches its database.  The command buffers come after them, so
	 * the GPFS buffer keeps the pool base.
	 */
	ret = fpc_listener_setup(d);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "cannot register listener %#x\n",
			      FPC_FS_LISTENER_ID);
		goto err_pool;
	}

	d->req = qcom_tzmem_alloc(d->pool, FPC_TRANSFER_SIZE, GFP_KERNEL);
	d->rsp = qcom_tzmem_alloc(d->pool, FPC_TRANSFER_SIZE, GFP_KERNEL);
	d->sh = qcom_tzmem_alloc(d->pool, FPC_QSEE_PAGE_SIZE, GFP_KERNEL);
	if (!d->req || !d->rsp || !d->sh) {
		ret = -ENOMEM;
		goto err_listener;
	}

	ret = request_firmware(&fw, firmware, &pdev->dev);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "cannot load %s\n", firmware);
		goto err_listener;
	}
	ret = qcom_scm_qseecom_app_start(fw->data, 0, fw->size, &d->app_id,
					 fpc_listener_serve, d);
	release_firmware(fw);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "cannot start %s\n", firmware);
		goto err_listener;
	}
	d->started = true;
	dev_info(&pdev->dev, "%s started, app id %u\n", firmware, d->app_id);
	fpc_build_info(d);

	d->cmd_misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fpc_qsee",
		.fops = &fpc_cmd_fops,
		.mode = 0600,
	};
	d->lst_misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fpc_qsee_listener",
		.fops = &fpc_lst_fops,
		.mode = 0600,
	};
	ret = misc_register(&d->cmd_misc);
	if (ret)
		goto err_started;
	ret = misc_register(&d->lst_misc);
	if (ret)
		goto err_cmd;
	return 0;

err_cmd:
	misc_deregister(&d->cmd_misc);
err_started:
	if (d->started)
		qcom_scm_qseecom_app_shutdown(d->app_id);
err_listener:
	for (int i = 0; i < FPC_LISTENER_SLOTS; i++)
		if (d->lst_registered[i])
			qcom_scm_qseecom_listener_unregister(d->lst_id[i]);
err_pool:
	fpc_free_buffers(d);
	if (d->vdd_on)
		regulator_disable(d->vdd);
	return ret;
}

static void fpc_remove(struct platform_device *pdev)
{
	struct fpc_qsee *d = platform_get_drvdata(pdev);

	d->removing = true;
	wake_up_interruptible(&d->lst_wq);
	complete_all(&d->lst_done);
	misc_deregister(&d->cmd_misc);
	misc_deregister(&d->lst_misc);
	wait_event(d->open_wq, atomic_read(&d->open_count) == 0);
	if (d->started)
		qcom_scm_qseecom_app_shutdown(d->app_id);
	for (int i = 0; i < FPC_LISTENER_SLOTS; i++)
		if (d->lst_registered[i])
			qcom_scm_qseecom_listener_unregister(d->lst_id[i]);
	fpc_free_buffers(d);
	if (d->vdd_on)
		regulator_disable(d->vdd);
}

static const struct of_device_id fpc_of_match[] = {
	{ .compatible = "fpc,fpc1020" },
	{}
};
MODULE_DEVICE_TABLE(of, fpc_of_match);

static struct platform_driver fpc_driver = {
	.probe = fpc_probe,
	.remove = fpc_remove,
	.driver = {
		.name = "fpc-qsee",
		.of_match_table = fpc_of_match,
	},
};
module_platform_driver(fpc_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("FPC1020 QSEECOM trusted-application loader and client");
MODULE_AUTHOR("Bronson Mathews");

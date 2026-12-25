// SPDX-License-Identifier: GPL-2.0-only
/* Power, reset and interrupt control for fingerprint sensors whose SPI bus
 * the secure world owns, QTEE or Trusty: /dev/tee_fp. The sensor's trusted
 * application does the rest. Reset timing and IRQ polarity follow each
 * sensor's stock module: the NX809J's zte_fingerprint for the Goodix
 * GUM5228, the Edge 70's anc_fps_mmi for the JIIOV JV0307, the Pixel 6's
 * goodixfp for the Goodix G6. They differ only in how long the sensor
 * settles after reset.
 *
 * Where the secure world drives an SPI controller that Linux clocks, as
 * Trusty does on the gs101, the node lists the controller's clocks, and
 * they run while the sensor is powered.
 */
#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/tee_fp.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

struct tee_fp_data {
	unsigned int settle_us;
	bool retain_in_suspend;
};

struct tee_fp {
	struct device *dev;
	struct miscdevice misc;
	unsigned int settle_us; /* After reset is released. */
	bool retain_in_suspend;
	struct mutex lock; /* Serializes control, close and removal. */
	struct kref ref;
	struct gpio_desc *reset, *interrupt;
	struct regulator *vdd;
	struct clk_bulk_data *clks;
	int num_clks;
	wait_queue_head_t wait;
	atomic_t sequence;
	u32 seen, reset_sequence;
	int irq;
	bool opened, powered, removed, suspended_powered, suspended_wakeup;
};

static void tee_fp_free(struct kref *ref)
{
	kfree(container_of(ref, struct tee_fp, ref));
}

static void tee_fp_reset(struct tee_fp *fp)
{
	/* Physical low for 10 ms, then high while the sensor settles. */
	gpiod_set_value_cansleep(fp->reset, 1);
	usleep_range(10000, 10100);
	gpiod_set_value_cansleep(fp->reset, 0);
	usleep_range(fp->settle_us, fp->settle_us + 1000);
	fp->reset_sequence++;
}

static int tee_fp_power_on(struct tee_fp *fp)
{
	int ret;

	if (fp->powered)
		return 0;
	ret = regulator_enable(fp->vdd);
	if (ret)
		return ret;
	ret = clk_bulk_prepare_enable(fp->num_clks, fp->clks);
	if (ret) {
		regulator_disable(fp->vdd);
		return ret;
	}
	tee_fp_reset(fp);
	fp->powered = true;
	enable_irq(fp->irq);
	return 0;
}

static int tee_fp_power_off(struct tee_fp *fp)
{
	int ret;

	if (!fp->powered)
		return 0;
	disable_irq(fp->irq);
	gpiod_set_value_cansleep(fp->reset, 1);
	ret = regulator_disable(fp->vdd);
	if (ret) {
		enable_irq(fp->irq);
		return ret;
	}
	clk_bulk_disable_unprepare(fp->num_clks, fp->clks);
	fp->powered = false;
	return 0;
}

static irqreturn_t tee_fp_irq(int irq, void *data)
{
	struct tee_fp *fp = data;

	if (device_may_wakeup(fp->dev))
		pm_wakeup_event(fp->dev, 3000);
	atomic_inc(&fp->sequence);
	wake_up_interruptible(&fp->wait);
	return IRQ_HANDLED;
}

static int tee_fp_open(struct inode *inode, struct file *file)
{
	struct tee_fp *fp = container_of(file->private_data,
					   struct tee_fp, misc);
	int ret = 0;

	mutex_lock(&fp->lock);
	if (fp->removed) {
		ret = -ENODEV;
	} else if (fp->opened) {
		ret = -EBUSY;
	} else {
		fp->opened = true;
		fp->seen = atomic_read(&fp->sequence);
		kref_get(&fp->ref);
		file->private_data = fp;
	}
	mutex_unlock(&fp->lock);
	return ret ? ret : nonseekable_open(inode, file);
}

static int tee_fp_release(struct inode *inode, struct file *file)
{
	struct tee_fp *fp = file->private_data;
	int ret = 0;

	mutex_lock(&fp->lock);
	if (!fp->removed)
		ret = tee_fp_power_off(fp);
	fp->opened = false;
	mutex_unlock(&fp->lock);
	kref_put(&fp->ref, tee_fp_free);
	return ret;
}

static long tee_fp_ioctl(struct file *file, unsigned int cmd,
			    unsigned long arg)
{
	struct tee_fp *fp = file->private_data;
	struct tee_fp_state state;
	int ret = 0;

	mutex_lock(&fp->lock);
	if (fp->removed) {
		ret = -ENODEV;
		goto out;
	}
	switch (cmd) {
	case TEE_FP_IOC_ENABLE_POWER:
		ret = tee_fp_power_on(fp);
		break;
	case TEE_FP_IOC_DISABLE_POWER:
		ret = tee_fp_power_off(fp);
		break;
	case TEE_FP_IOC_RESET:
		if (!fp->powered)
			ret = -EHOSTDOWN;
		else
			tee_fp_reset(fp);
		break;
	case TEE_FP_IOC_GET_STATE:
		state = (struct tee_fp_state) {
			.version = 1,
			.powered = fp->powered,
			.irq_sequence = atomic_read(&fp->sequence),
			.reset_sequence = fp->reset_sequence,
			.irq_level = gpiod_get_value_cansleep(fp->interrupt),
		};
		if (state.irq_level < 0)
			ret = state.irq_level;
		else if (copy_to_user((void __user *)arg, &state, sizeof(state)))
			ret = -EFAULT;
		break;
	default:
		ret = -ENOTTY;
	}
 out:
	mutex_unlock(&fp->lock);
	return ret;
}

static ssize_t tee_fp_read(struct file *file, char __user *buf,
			      size_t count, loff_t *offset)
{
	struct tee_fp *fp = file->private_data;
	u32 sequence;
	int ret;

	if (count < sizeof(sequence))
		return -EINVAL;
	if (READ_ONCE(fp->removed))
		return -ENODEV;
	if (atomic_read(&fp->sequence) == READ_ONCE(fp->seen)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(fp->wait,
					       READ_ONCE(fp->removed) ||
					       atomic_read(&fp->sequence) != READ_ONCE(fp->seen));
		if (ret)
			return ret;
	}
	if (READ_ONCE(fp->removed))
		return -ENODEV;
	sequence = atomic_read(&fp->sequence);
	if (copy_to_user(buf, &sequence, sizeof(sequence)))
		return -EFAULT;
	WRITE_ONCE(fp->seen, sequence);
	return sizeof(sequence);
}

static __poll_t tee_fp_poll(struct file *file, poll_table *wait)
{
	struct tee_fp *fp = file->private_data;

	poll_wait(file, &fp->wait, wait);
	if (READ_ONCE(fp->removed))
		return EPOLLHUP | EPOLLERR;
	if (atomic_read(&fp->sequence) != READ_ONCE(fp->seen))
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

static const struct file_operations tee_fp_fops = {
	.owner = THIS_MODULE,
	.open = tee_fp_open,
	.release = tee_fp_release,
	.unlocked_ioctl = tee_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.read = tee_fp_read,
	.poll = tee_fp_poll,
};

static int tee_fp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct tee_fp_data *data = device_get_match_data(dev);
	struct tee_fp *fp;
	int ret;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;
	fp->dev = dev;
	mutex_init(&fp->lock);
	kref_init(&fp->ref);
	init_waitqueue_head(&fp->wait);
	atomic_set(&fp->sequence, 0);
	fp->settle_us = data->settle_us;
	fp->retain_in_suspend = data->retain_in_suspend;
	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset)) {
		ret = PTR_ERR(fp->reset);
		goto fail;
	}
	fp->interrupt = devm_gpiod_get(dev, "interrupt", GPIOD_IN);
	if (IS_ERR(fp->interrupt)) {
		ret = PTR_ERR(fp->interrupt);
		goto fail;
	}
	fp->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(fp->vdd)) {
		ret = PTR_ERR(fp->vdd);
		goto fail;
	}
	fp->num_clks = devm_clk_bulk_get_all(dev, &fp->clks);
	if (fp->num_clks < 0) {
		ret = fp->num_clks;
		goto fail;
	}
	fp->irq = gpiod_to_irq(fp->interrupt);
	if (fp->irq < 0) {
		ret = fp->irq;
		goto fail;
	}
	/* Both stock modules request IRQF_TRIGGER_RISING | IRQF_ONESHOT. */
	ret = devm_request_irq(dev, fp->irq, tee_fp_irq,
			       IRQF_TRIGGER_RISING | IRQF_NO_AUTOEN,
			       dev_name(dev), fp);
	if (ret)
		goto fail;
	fp->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "tee_fp",
		.fops = &tee_fp_fops,
		.parent = dev,
		.mode = 0600,
	};
	ret = misc_register(&fp->misc);
	if (ret) {
		devm_free_irq(dev, fp->irq, fp);
		goto fail;
	}
	device_init_wakeup(dev, device_property_read_bool(dev, "wakeup-source"));
	platform_set_drvdata(pdev, fp);
	return 0;
 fail:
	kref_put(&fp->ref, tee_fp_free);
	return dev_err_probe(dev, ret, "fingerprint platform setup failed\n");
}

static void tee_fp_remove(struct platform_device *pdev)
{
	struct tee_fp *fp = platform_get_drvdata(pdev);

	device_init_wakeup(&pdev->dev, false);
	misc_deregister(&fp->misc);
	mutex_lock(&fp->lock);
	fp->removed = true;
	if (tee_fp_power_off(fp))
		dev_err(&pdev->dev, "Failed to disable fingerprint supply\n");
	mutex_unlock(&fp->lock);
	wake_up_interruptible(&fp->wait);
	devm_free_irq(&pdev->dev, fp->irq, fp);
	kref_put(&fp->ref, tee_fp_free);
}

static int tee_fp_suspend(struct device *dev)
{
	struct tee_fp *fp = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&fp->lock);
	if (fp->powered) {
		if (!fp->retain_in_suspend) {
			/* Retained sensor sleep and wake-on-finger need separate validation. */
			ret = -EBUSY;
		} else if (device_may_wakeup(dev)) {
			ret = enable_irq_wake(fp->irq);
			if (!ret) {
				clk_bulk_disable_unprepare(fp->num_clks, fp->clks);
				fp->suspended_wakeup = true;
			}
		} else {
			disable_irq(fp->irq);
			clk_bulk_disable_unprepare(fp->num_clks, fp->clks);
			fp->suspended_powered = true;
		}
	}
	mutex_unlock(&fp->lock);
	return ret;
}

static int tee_fp_resume(struct device *dev)
{
	struct tee_fp *fp = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&fp->lock);
	if (fp->suspended_wakeup) {
		ret = clk_bulk_prepare_enable(fp->num_clks, fp->clks);
		if (!ret) {
			disable_irq_wake(fp->irq);
			fp->suspended_wakeup = false;
		}
	} else if (fp->suspended_powered) {
		ret = clk_bulk_prepare_enable(fp->num_clks, fp->clks);
		if (!ret) {
			enable_irq(fp->irq);
			fp->suspended_powered = false;
		}
	}
	mutex_unlock(&fp->lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tee_fp_pm_ops, tee_fp_suspend, tee_fp_resume);

static const struct tee_fp_data tee_fp_5ms_retain_data = {
	.settle_us = 5000,
	.retain_in_suspend = true,
};

static const struct tee_fp_data tee_fp_10ms_data = {
	.settle_us = 10000,
};

static const struct of_device_id tee_fp_of_match[] = {
	/*
	 * Stock gf_hw_reset settles 5 ms, anc_reset 10 ms, and goodixfp
	 * 10 ms when the sensor is opened.
	 */
	{ .compatible = "fpc,fpc1542", .data = &tee_fp_5ms_retain_data },
	{ .compatible = "goodix,g3s", .data = &tee_fp_5ms_retain_data },
	{ .compatible = "goodix,gf3626", .data = &tee_fp_5ms_retain_data },
	{ .compatible = "goodix,g6", .data = &tee_fp_10ms_data },
	{ .compatible = "goodix,g7-udfps", .data = &tee_fp_10ms_data },
	{ .compatible = "goodix,gum5228", .data = &tee_fp_5ms_retain_data },
	{ .compatible = "jiiov,jv0307", .data = &tee_fp_10ms_data },
	{ }
};
MODULE_DEVICE_TABLE(of, tee_fp_of_match);

static struct platform_driver tee_fp_driver = {
	.probe = tee_fp_probe,
	.remove = tee_fp_remove,
	.driver = {
		.name = "tee-fp",
		.of_match_table = tee_fp_of_match,
		.pm = pm_sleep_ptr(&tee_fp_pm_ops),
	},
};
module_platform_driver(tee_fp_driver);

MODULE_DESCRIPTION("Fingerprint platform control for secure-world sensors");
MODULE_LICENSE("GPL");

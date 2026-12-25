/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * /dev/fp_illumination for the S6E3HC4: lights the circle above the Pixel
 * 7 Pro's optical fingerprint sensor with the panel's local high brightness
 * mode (LHBM) via s6e3hc4_set_lhbm(), keeping fp->lock outer to ctx->lock.
 */

struct s6e3hc4_fp {
	struct kref refs;
	/* Serialises open, release, ioctl and remove; ordered outside ctx->lock. */
	struct mutex lock;
	struct miscdevice misc;
	struct s6e3hc4 *ctx;
	bool opened;
	bool registered;
};

static bool s6e3hc4_is_lit(const struct s6e3hc4 *ctx)
{
	return ctx->prepared && !ctx->display_off && !ctx->pixel_off &&
	       ctx->bl && !backlight_is_blank(ctx->bl) &&
	       backlight_get_brightness(ctx->bl);
}

static void s6e3hc4_fp_free(struct kref *refs)
{
	struct s6e3hc4_fp *fp = container_of(refs, struct s6e3hc4_fp, refs);

	mutex_destroy(&fp->lock);
	kfree(fp);
}

static int s6e3hc4_fp_open(struct inode *inode, struct file *file)
{
	struct s6e3hc4_fp *fp = container_of(file->private_data,
					     struct s6e3hc4_fp, misc);
	int ret = 0;

	guard(mutex)(&fp->lock);
	if (!fp->ctx)
		return -ENODEV;

	guard(mutex)(&fp->ctx->lock);
	if (fp->opened || fp->ctx->lhbm) {
		ret = -EBUSY;
	} else {
		fp->opened = true;
		kref_get(&fp->refs);
		file->private_data = fp;
	}

	return ret ?: nonseekable_open(inode, file);
}

static int s6e3hc4_fp_release(struct inode *inode, struct file *file)
{
	struct s6e3hc4_fp *fp = file->private_data;

	mutex_lock(&fp->lock);
	if (fp->ctx) {
		guard(mutex)(&fp->ctx->lock);
		if (fp->ctx->fp_lhbm)
			s6e3hc4_lhbm_stop(fp->ctx);
	}
	fp->opened = false;
	mutex_unlock(&fp->lock);
	kref_put(&fp->refs, s6e3hc4_fp_free);

	return 0;
}

static int s6e3hc4_fp_enable_lhbm(struct s6e3hc4 *ctx)
{
	unsigned long timeout;
	int ret = 0;

	if (!s6e3hc4_is_lit(ctx))
		return -EHOSTDOWN;
	if (ctx->fp_lhbm)
		return 0; /* Repeated enable cannot extend the deadline. */
	if (ctx->lhbm)
		return -EBUSY;

	if (ctx->in_aod) {
		struct mipi_dsi_multi_context dsi_ctx = {
			.dsi = ctx->dsi,
		};

		s6e3hc4_aod_live_exit(ctx, &dsi_ctx);
		if (!dsi_ctx.accum_err) {
			ctx->in_aod = false;
			s6e3hc4_bl_update_locked(ctx->bl);
		}
		ret = dsi_ctx.accum_err;
	}

	if (!ret)
		ret = s6e3hc4_set_lhbm(ctx, true);
	if (!ret) {
		timeout = msecs_to_jiffies(S6E3HC4_LHBM_TIMEOUT_MS);
		ctx->fp_lhbm = true;
		queue_delayed_work(system_wq, &ctx->lhbm_off_work, timeout);
	}

	return ret;
}

static long s6e3hc4_fp_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	struct s6e3hc4_fp *fp = file->private_data;
	struct fp_illumination_info info = {
		.version = 1,
		.panel_width = 1440,
		.panel_height = 3120,
		.max_duration_ms = S6E3HC4_LHBM_TIMEOUT_MS,
		.compatible = "samsung,s6e3hc4",
	};
	struct s6e3hc4 *ctx;
	u32 on;
	int ret = 0;

	guard(mutex)(&fp->lock);
	ctx = fp->ctx;
	if (!ctx)
		return -ENODEV;

	guard(mutex)(&ctx->lock);
	switch (cmd) {
	case FP_ILLUMINATION_GET_INFO:
		info.enabled = ctx->fp_lhbm;
		info.panel_on = s6e3hc4_is_lit(ctx);
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	case FP_ILLUMINATION_SET:
		if (copy_from_user(&on, (void __user *)arg, sizeof(on)))
			ret = -EFAULT;
		else if (on > 1)
			ret = -EINVAL;
		else if (on)
			ret = s6e3hc4_fp_enable_lhbm(ctx);
		else if (ctx->fp_lhbm)
			s6e3hc4_lhbm_stop(ctx);
		break;
	default:
		ret = -ENOTTY;
	}

	return ret;
}

static const struct file_operations s6e3hc4_fp_fops = {
	.owner = THIS_MODULE,
	.open = s6e3hc4_fp_open,
	.release = s6e3hc4_fp_release,
	.unlocked_ioctl = s6e3hc4_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void s6e3hc4_fp_destroy(void *data)
{
	struct s6e3hc4_fp *fp = data;

	mutex_lock(&fp->lock);
	if (fp->ctx) {
		guard(mutex)(&fp->ctx->lock);
		if (fp->ctx->fp_lhbm)
			s6e3hc4_lhbm_stop(fp->ctx);
		fp->ctx->fp = NULL;
		fp->ctx = NULL;
	}
	mutex_unlock(&fp->lock);
	if (fp->registered)
		misc_deregister(&fp->misc);
	kref_put(&fp->refs, s6e3hc4_fp_free);
}

static int s6e3hc4_fp_init(struct s6e3hc4 *ctx)
{
	struct s6e3hc4_fp *fp;
	int ret;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;

	kref_init(&fp->refs);
	mutex_init(&fp->lock);
	fp->ctx = ctx;
	fp->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fp_illumination",
		.fops = &s6e3hc4_fp_fops,
		.parent = &ctx->dsi->dev,
		.mode = 0600,
	};

	ret = misc_register(&fp->misc);
	if (ret) {
		kref_put(&fp->refs, s6e3hc4_fp_free);
		return ret;
	}
	fp->registered = true;
	ctx->fp = fp;

	return devm_add_action_or_reset(&ctx->dsi->dev, s6e3hc4_fp_destroy, fp);
}

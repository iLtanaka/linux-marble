/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * /dev/fp_illumination for the Samsung AMB655UV01: drives the panel's factory
 * fingerprint HBM commands (WRCTRLD 0xe0, DBV 0x0f60) while the compositor
 * presents the optical sensor illumination spot, and restores normal mode and
 * the requested backlight level on disable, close, blank, or timeout.
 */

#define AMB655UV01_FP_TIMEOUT_MS	3000

struct amb655uv01_fp {
	struct kref refs;
	/* Serialises illumination state and backlight/HBM DSI writes. */
	struct mutex lock;
	struct miscdevice misc;
	struct delayed_work timeout;
	struct samsung_amb655uv01 *ctx;
	bool opened;
	bool panel_on;
	bool active;
	bool registered;
};

static int amb655uv01_fp_off_locked(struct amb655uv01_fp *fp)
{
	struct samsung_amb655uv01 *ctx = fp->ctx;
	struct mipi_dsi_device *dsi;
	ssize_t ret;
	u16 brightness;
	u8 bl_cmd[3];

	cancel_delayed_work(&fp->timeout);
	if (!ctx || !fp->panel_on) {
		fp->active = false;
		return 0;
	}
	if (!fp->active)
		return 0;

	brightness = min_t(u32, backlight_get_brightness(ctx->panel.backlight),
			   ctx->panel.backlight->props.max_brightness);
	bl_cmd[0] = MIPI_DCS_SET_DISPLAY_BRIGHTNESS;
	bl_cmd[1] = brightness >> 8;
	bl_cmd[2] = brightness & 0xff;

	dsi = ctx->dsi;
	/* The off command is a long HS packet, even at two bytes. */
	ret = dsi->host->ops->transfer(dsi->host, &(struct mipi_dsi_msg) {
		.channel = dsi->channel,
		.type = MIPI_DSI_DCS_LONG_WRITE,
		.tx_buf = (const u8[]){ MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20 },
		.tx_len = 2,
	});
	if (fp->ctx->high_refresh)
		usleep_range(12000, 13000);
	else
		usleep_range(16000, 17000);
	/* Restore DBV even if the panel did not acknowledge normal mode. */
	if (mipi_dsi_dcs_write_buffer(dsi, bl_cmd, sizeof(bl_cmd)) < 0 || ret < 0) {
		mod_delayed_work(system_dfl_wq, &fp->timeout,
				 msecs_to_jiffies(250));
		return ret < 0 ? ret : -EIO;
	}
	fp->active = false;

	return 0;
}

static int amb655uv01_fp_on_locked(struct amb655uv01_fp *fp)
{
	struct samsung_amb655uv01 *ctx = fp->ctx;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!fp->panel_on || !backlight_get_brightness(ctx->panel.backlight))
		return -EHOSTDOWN;
	if (fp->active)
		return 0; /* Repeated enable cannot extend the deadline. */

	fp->active = true;
	/* The compositor submits the dim layer before requesting panel HBM. */
	mod_delayed_work(system_dfl_wq, &fp->timeout,
			 msecs_to_jiffies(AMB655UV01_FP_TIMEOUT_MS));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0xe0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x0f, 0x60);
	usleep_range(34000, 35000);
	if (dsi_ctx.accum_err) {
		amb655uv01_fp_off_locked(fp);
		return dsi_ctx.accum_err;
	}

	return 0;
}

static void amb655uv01_fp_timeout(struct work_struct *work)
{
	struct amb655uv01_fp *fp = container_of(to_delayed_work(work),
						struct amb655uv01_fp, timeout);

	mutex_lock(&fp->lock);
	if (amb655uv01_fp_off_locked(fp) && fp->ctx)
		dev_err(&fp->ctx->dsi->dev,
			"failed to restore fingerprint illumination\n");
	mutex_unlock(&fp->lock);
}

/* Restore the panel before blanking or detaching the DSI host. */
static void amb655uv01_fp_panel(struct amb655uv01_fp *fp, bool on)
{
	mutex_lock(&fp->lock);
	if (!on) {
		amb655uv01_fp_off_locked(fp);
		cancel_delayed_work(&fp->timeout);
		fp->active = false;
	}
	fp->panel_on = on;
	mutex_unlock(&fp->lock);
}

static void amb655uv01_fp_free(struct kref *refs)
{
	struct amb655uv01_fp *fp = container_of(refs, struct amb655uv01_fp,
						refs);

	mutex_destroy(&fp->lock);
	kfree(fp);
}

static int amb655uv01_fp_open(struct inode *inode, struct file *file)
{
	struct amb655uv01_fp *fp = container_of(file->private_data,
						struct amb655uv01_fp, misc);
	int ret = 0;

	mutex_lock(&fp->lock);
	if (!fp->ctx) {
		ret = -ENODEV;
	} else if (fp->opened || fp->active) {
		ret = -EBUSY;
	} else {
		fp->opened = true;
		kref_get(&fp->refs);
		file->private_data = fp;
	}
	mutex_unlock(&fp->lock);

	return ret ?: nonseekable_open(inode, file);
}

static int amb655uv01_fp_release(struct inode *inode, struct file *file)
{
	struct amb655uv01_fp *fp = file->private_data;

	mutex_lock(&fp->lock);
	amb655uv01_fp_off_locked(fp);
	fp->opened = false;
	mutex_unlock(&fp->lock);
	kref_put(&fp->refs, amb655uv01_fp_free);

	return 0;
}

static long amb655uv01_fp_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct amb655uv01_fp *fp = file->private_data;
	struct fp_illumination_info info = {
		.version = 1,
		.panel_width = 1080,
		.panel_height = 2400,
		.max_duration_ms = AMB655UV01_FP_TIMEOUT_MS,
		.compatible = "samsung,amb655uv01",
	};
	u32 on;
	int ret = 0;

	mutex_lock(&fp->lock);
	if (!fp->ctx) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case FP_ILLUMINATION_GET_INFO:
		info.enabled = fp->active;
		info.panel_on = fp->panel_on;
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	case FP_ILLUMINATION_SET:
		if (copy_from_user(&on, (void __user *)arg, sizeof(on)))
			ret = -EFAULT;
		else if (on > 1)
			ret = -EINVAL;
		else
			ret = on ? amb655uv01_fp_on_locked(fp) :
				   amb655uv01_fp_off_locked(fp);
		break;
	default:
		ret = -ENOTTY;
	}
out:
	mutex_unlock(&fp->lock);

	return ret;
}

static const struct file_operations amb655uv01_fp_fops = {
	.owner = THIS_MODULE,
	.open = amb655uv01_fp_open,
	.release = amb655uv01_fp_release,
	.unlocked_ioctl = amb655uv01_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void amb655uv01_fp_destroy(void *data)
{
	struct amb655uv01_fp *fp = data;

	mutex_lock(&fp->lock);
	amb655uv01_fp_off_locked(fp);
	fp->ctx = NULL;
	mutex_unlock(&fp->lock);
	if (fp->registered)
		misc_deregister(&fp->misc);
	cancel_delayed_work_sync(&fp->timeout);
	kref_put(&fp->refs, amb655uv01_fp_free);
}

static int amb655uv01_fp_init(struct samsung_amb655uv01 *ctx)
{
	struct amb655uv01_fp *fp;
	int ret;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;

	kref_init(&fp->refs);
	mutex_init(&fp->lock);
	INIT_DELAYED_WORK(&fp->timeout, amb655uv01_fp_timeout);
	fp->ctx = ctx;
	fp->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fp_illumination",
		.fops = &amb655uv01_fp_fops,
		.parent = &ctx->dsi->dev,
		.mode = 0600,
	};

	ret = misc_register(&fp->misc);
	if (ret) {
		kref_put(&fp->refs, amb655uv01_fp_free);
		return ret;
	}
	fp->registered = true;
	ctx->fp = fp;

	return devm_add_action_or_reset(&ctx->dsi->dev, amb655uv01_fp_destroy,
					fp);
}

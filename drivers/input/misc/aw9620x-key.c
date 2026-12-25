// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW9620x capacitive sensor as a key
 *
 * The AW9620x family (AW96203, AW96205, AW96208) are capacitive proximity
 * ("SAR") sensors with a small MCU running a program from the chip's own
 * flash. Phones also use them as touch keys: the Nubia NX809J (RedMagic 11
 * Pro) has one AW96205 under each shoulder trigger. This driver reports
 * channel 0's first threshold as one key.
 *
 * Register protocol from Awinic's GPL aw_sar driver: 16-bit register
 * addresses with 32-bit values, both big endian on the wire. The chip's
 * configuration comes from the vendor's register file (firmware-name), a
 * 60-byte header, a record count and 6-byte records (address, value; little
 * endian), checksummed by the byte sum from offset 4.
 *
 * The driver never writes the chip's flash.
 */

#include <drm/drm_panel.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define AW9620X_REG_FWVER	0x1a0c
#define AW9620X_REG_STAT	0x1a18
#define AW9620X_REG_CMD		0x4408
#define AW9620X_REG_IRQSRC	0x4410
#define AW9620X_REG_MCFG	0x4444
#define AW9620X_REG_FLASH_WAKE	0x4700
#define AW9620X_REG_CHIPID	0xff00
#define AW9620X_REG_HOSTCTRL	0xff10
#define AW9620X_REG_RSTNALL	0xff18
#define AW9620X_REG_ACCESSEN	0xff20

#define AW9620X_CHIPID_MASK	GENMASK(31, 4)
#define AW9620X_CHIPID		0x20226200
#define AW9620X_ACCESSEN_OPEN	0x3c00f091
#define AW9620X_FLASH_WAKE_ON	0x110
#define AW9620X_FLASH_WAKE_OFF	0x102
#define AW9620X_RSTNALL_RESET	0x3c
#define AW9620X_HOSTCTRL_EN	BIT(0)
#define AW9620X_CMD_ACTIVE	1
#define AW9620X_CMD_SLEEP	2
#define AW9620X_IRQ_INIT_OVER	BIT(0)
/* channel 0 past its first threshold, where the vendor driver reads it */
#define AW9620X_STAT_CH0_TH0	BIT(0)

#define AW9620X_POWER_ON_MS	25
#define AW9620X_MCFG_MS		20
#define AW9620X_INIT_WAIT_MS	100

#define AW9620X_BIN_CHIP	0x18
#define AW9620X_BIN_COUNT	0x3c
#define AW9620X_BIN_RECORDS	0x40
#define AW9620X_BIN_RECORD_LEN	6

struct aw9620x_reg {
	u16 addr;
	u32 val;
};

struct aw9620x {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *vcc;
	struct input_dev *input;
	struct aw9620x_reg *regs;
	size_t num_regs;
	struct mutex lock;
	spinlock_t state_lock;
	wait_queue_head_t wait;
	struct work_struct resume_work;
	struct drm_panel_follower panel_follower;
	unsigned int code;
	int irq;
	bool has_panel;
	bool panel_prepared;
	bool suspended;
	bool removing;
	bool powered;
};

static const struct regmap_config aw9620x_regmap = {
	.reg_bits = 16,
	.val_bits = 32,
	.max_register = 0xffff,
};

static bool aw9620x_should_be_on_locked(struct aw9620x *aw)
{
	return (!aw->has_panel || aw->panel_prepared) &&
	       !aw->suspended && !aw->removing;
}

static bool aw9620x_should_be_on(struct aw9620x *aw)
{
	bool on;

	spin_lock(&aw->state_lock);
	on = aw9620x_should_be_on_locked(aw);
	spin_unlock(&aw->state_lock);

	return on;
}

static int aw9620x_wait_ms(struct aw9620x *aw, unsigned int ms)
{
	if (wait_event_timeout(aw->wait, !aw9620x_should_be_on(aw),
			       msecs_to_jiffies(ms) + 1))
		return -ECANCELED;

	return aw9620x_should_be_on(aw) ? 0 : -ECANCELED;
}

static int aw9620x_reset(struct aw9620x *aw)
{
	struct regmap *rm = aw->regmap;
	unsigned int irqsrc;
	int ret;

	ret = regmap_write(rm, AW9620X_REG_ACCESSEN, AW9620X_ACCESSEN_OPEN);
	ret = ret ?: regmap_write(rm, AW9620X_REG_FLASH_WAKE, AW9620X_FLASH_WAKE_ON);
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	if (!aw9620x_should_be_on(aw))
		return -ECANCELED;

	ret = regmap_write(rm, AW9620X_REG_MCFG, 0);
	if (ret)
		return ret;
	ret = aw9620x_wait_ms(aw, AW9620X_MCFG_MS);
	if (ret)
		return ret;

	ret = regmap_write(rm, AW9620X_REG_RSTNALL, AW9620X_RSTNALL_RESET);
	if (ret)
		return ret;
	ret = aw9620x_wait_ms(aw, AW9620X_POWER_ON_MS);
	if (ret)
		return ret;

	ret = regmap_write(rm, AW9620X_REG_FLASH_WAKE, AW9620X_FLASH_WAKE_OFF);
	if (ret)
		return ret;

	/* The program flags its start in IRQSRC */
	ret = regmap_read_poll_timeout(rm, AW9620X_REG_IRQSRC, irqsrc,
				       (irqsrc & AW9620X_IRQ_INIT_OVER) ||
				       !aw9620x_should_be_on(aw),
				       1000, AW9620X_INIT_WAIT_MS * 1000);
	if (ret)
		return ret;
	if (!aw9620x_should_be_on(aw))
		return -ECANCELED;

	return 0;
}

static int aw9620x_load_config(struct aw9620x *aw, const char *name)
{
	const struct firmware *fw;
	const u8 *rec;
	u32 count, sum = 0;
	size_t i;
	int ret;

	ret = request_firmware(&fw, name, aw->dev);
	if (ret)
		return dev_err_probe(aw->dev, ret, "loading %s\n", name);

	ret = -EINVAL;
	if (fw->size < AW9620X_BIN_RECORDS ||
	    memcmp(fw->data + AW9620X_BIN_CHIP, "AW9620", 6)) {
		dev_err(aw->dev, "%s: not an AW9620x register file\n", name);
		goto out;
	}
	count = get_unaligned_le32(fw->data + AW9620X_BIN_COUNT);
	if (count > (fw->size - AW9620X_BIN_RECORDS) / AW9620X_BIN_RECORD_LEN) {
		dev_err(aw->dev, "%s: %u records don't fit\n", name, count);
		goto out;
	}
	for (i = 4; i < fw->size; i++)
		sum += fw->data[i];
	if (sum != get_unaligned_le32(fw->data)) {
		dev_err(aw->dev, "%s: bad checksum\n", name);
		goto out;
	}

	aw->regs = devm_kcalloc(aw->dev, count, sizeof(*aw->regs), GFP_KERNEL);
	if (!aw->regs) {
		ret = -ENOMEM;
		goto out;
	}

	rec = fw->data + AW9620X_BIN_RECORDS;
	for (i = 0; i < count; i++, rec += AW9620X_BIN_RECORD_LEN) {
		aw->regs[i].addr = get_unaligned_le16(rec);
		aw->regs[i].val = get_unaligned_le32(rec + 2);
	}
	aw->num_regs = count;
	ret = 0;
out:
	release_firmware(fw);
	return ret;
}

static int aw9620x_apply_config(struct aw9620x *aw)
{
	size_t i;
	int ret;

	for (i = 0; i < aw->num_regs; i++) {
		if (!aw9620x_should_be_on(aw))
			return -ECANCELED;
		ret = regmap_write(aw->regmap, aw->regs[i].addr,
				   aw->regs[i].val);
		if (ret) {
			dev_err(aw->dev, "writing record %zu: %d\n", i, ret);
			return ret;
		}
	}
	return 0;
}

static void aw9620x_report(struct aw9620x *aw)
{
	unsigned int stat;

	if (regmap_read(aw->regmap, AW9620X_REG_STAT, &stat))
		return;
	input_report_key(aw->input, aw->code, stat & AW9620X_STAT_CH0_TH0);
	input_sync(aw->input);
}

static irqreturn_t aw9620x_irq(int irq, void *data)
{
	struct aw9620x *aw = data;
	unsigned int irqsrc;

	/* Reading IRQSRC clears it */
	if (regmap_read(aw->regmap, AW9620X_REG_IRQSRC, &irqsrc))
		return IRQ_NONE;
	aw9620x_report(aw);

	return IRQ_HANDLED;
}

static int aw9620x_start_chip(struct aw9620x *aw, unsigned int *ver)
{
	unsigned int irqsrc;
	int ret;

	ret = aw9620x_reset(aw);
	if (ret)
		return ret;

	ret = aw9620x_apply_config(aw);
	if (ret)
		return ret;

	ret = regmap_write(aw->regmap, AW9620X_REG_HOSTCTRL, AW9620X_HOSTCTRL_EN);
	ret = ret ?: regmap_write(aw->regmap, AW9620X_REG_CMD, AW9620X_CMD_ACTIVE);
	ret = ret ?: regmap_read(aw->regmap, AW9620X_REG_IRQSRC, &irqsrc);
	if (!ret && ver)
		ret = regmap_read(aw->regmap, AW9620X_REG_FWVER, ver);

	return ret;
}

static int aw9620x_power_on_locked(struct aw9620x *aw)
{
	int ret;

	if (aw->powered)
		return 0;
	if (!aw9620x_should_be_on(aw))
		return -ECANCELED;

	ret = regulator_enable(aw->vcc);
	if (ret)
		return ret;
	ret = aw9620x_wait_ms(aw, AW9620X_POWER_ON_MS);
	if (!ret)
		ret = aw9620x_start_chip(aw, NULL);
	if (!ret && !aw9620x_should_be_on(aw))
		ret = -ECANCELED;
	if (ret) {
		regulator_disable(aw->vcc);
		return ret;
	}

	aw->powered = true;
	enable_irq(aw->irq);
	aw9620x_report(aw);

	return 0;
}

static void aw9620x_power_off(struct aw9620x *aw)
{
	wake_up(&aw->wait);
	cancel_work_sync(&aw->resume_work);

	mutex_lock(&aw->lock);
	if (aw->powered) {
		disable_irq(aw->irq);
		regmap_write(aw->regmap, AW9620X_REG_CMD, AW9620X_CMD_SLEEP);
		regulator_disable(aw->vcc);
		aw->powered = false;
		input_report_key(aw->input, aw->code, 0);
		input_sync(aw->input);
	}
	mutex_unlock(&aw->lock);
}

static void aw9620x_resume_work(struct work_struct *work)
{
	struct aw9620x *aw = container_of(work, struct aw9620x, resume_work);
	int ret;

	mutex_lock(&aw->lock);
	if (aw9620x_should_be_on(aw)) {
		ret = aw9620x_power_on_locked(aw);
		if (ret && ret != -ECANCELED)
			dev_err(aw->dev, "powering on: %d\n", ret);
	}
	mutex_unlock(&aw->lock);
}

static int aw9620x_panel_prepared(struct drm_panel_follower *follower)
{
	struct aw9620x *aw = container_of(follower, struct aw9620x, panel_follower);
	bool on;

	spin_lock(&aw->state_lock);
	aw->panel_prepared = true;
	on = aw9620x_should_be_on_locked(aw);
	spin_unlock(&aw->state_lock);

	if (on)
		schedule_work(&aw->resume_work);
	return 0;
}

static int aw9620x_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct aw9620x *aw = container_of(follower, struct aw9620x, panel_follower);

	spin_lock(&aw->state_lock);
	aw->panel_prepared = false;
	spin_unlock(&aw->state_lock);

	aw9620x_power_off(aw);
	return 0;
}

static const struct drm_panel_follower_funcs aw9620x_panel_funcs = {
	.panel_prepared = aw9620x_panel_prepared,
	.panel_unpreparing = aw9620x_panel_unpreparing,
};

static void aw9620x_cleanup(void *data)
{
	struct aw9620x *aw = data;

	spin_lock(&aw->state_lock);
	aw->removing = true;
	spin_unlock(&aw->state_lock);

	aw9620x_power_off(aw);
}

static int aw9620x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const char *fw_name, *label;
	unsigned int id, ver;
	struct aw9620x *aw;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;
	aw->dev = dev;
	aw->irq = client->irq;
	mutex_init(&aw->lock);
	spin_lock_init(&aw->state_lock);
	init_waitqueue_head(&aw->wait);
	INIT_WORK(&aw->resume_work, aw9620x_resume_work);

	ret = device_property_read_u32(dev, "linux,code", &aw->code);
	if (ret)
		return dev_err_probe(dev, ret, "linux,code\n");
	if (aw->code > KEY_MAX)
		return dev_err_probe(dev, -EINVAL, "linux,code %u is not a key\n", aw->code);
	ret = device_property_read_string(dev, "firmware-name", &fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "firmware-name\n");
	if (device_property_read_string(dev, "label", &label))
		label = "AW9620x key";

	aw->regmap = devm_regmap_init_i2c(client, &aw9620x_regmap);
	if (IS_ERR(aw->regmap))
		return PTR_ERR(aw->regmap);

	aw->vcc = devm_regulator_get(dev, "vcc");
	if (IS_ERR(aw->vcc))
		return dev_err_probe(dev, PTR_ERR(aw->vcc), "vcc\n");

	ret = aw9620x_load_config(aw, fw_name);
	if (ret)
		return ret;

	ret = regulator_enable(aw->vcc);
	if (ret)
		return dev_err_probe(dev, ret, "enabling vcc\n");
	msleep(AW9620X_POWER_ON_MS);

	ret = regmap_read(aw->regmap, AW9620X_REG_CHIPID, &id);
	if (ret) {
		regulator_disable(aw->vcc);
		return dev_err_probe(dev, ret, "reading chip ID\n");
	}
	if ((id & AW9620X_CHIPID_MASK) != AW9620X_CHIPID) {
		regulator_disable(aw->vcc);
		return dev_err_probe(dev, -ENODEV, "chip ID 0x%08x, not an AW9620x\n", id);
	}

	ret = aw9620x_start_chip(aw, &ver);
	if (ret) {
		regulator_disable(aw->vcc);
		return dev_err_probe(dev, ret, "starting the chip\n");
	}

	aw->input = devm_input_allocate_device(dev);
	if (!aw->input) {
		regmap_write(aw->regmap, AW9620X_REG_CMD, AW9620X_CMD_SLEEP);
		regulator_disable(aw->vcc);
		return -ENOMEM;
	}
	aw->input->name = label;
	aw->input->id.bustype = BUS_I2C;
	input_set_capability(aw->input, EV_KEY, aw->code);

	ret = input_register_device(aw->input);
	if (ret) {
		regmap_write(aw->regmap, AW9620X_REG_CMD, AW9620X_CMD_SLEEP);
		regulator_disable(aw->vcc);
		return dev_err_probe(dev, ret, "registering input\n");
	}

	ret = devm_request_threaded_irq(dev, client->irq, NULL, aw9620x_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), aw);
	if (ret) {
		regmap_write(aw->regmap, AW9620X_REG_CMD, AW9620X_CMD_SLEEP);
		regulator_disable(aw->vcc);
		return dev_err_probe(dev, ret, "requesting IRQ\n");
	}

	aw->powered = true;
	enable_irq(aw->irq);
	ret = devm_add_action_or_reset(dev, aw9620x_cleanup, aw);
	if (ret)
		return ret;

	i2c_set_clientdata(client, aw);

	if (drm_is_panel_follower(dev)) {
		spin_lock(&aw->state_lock);
		aw->has_panel = true;
		spin_unlock(&aw->state_lock);
		aw9620x_power_off(aw);
		aw->panel_follower.funcs = &aw9620x_panel_funcs;
		ret = devm_drm_panel_add_follower(dev, &aw->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret, "following display panel\n");
	} else {
		aw9620x_report(aw);
	}

	dev_info(dev, "chip 0x%08x, program 0x%08x\n", id, ver);

	return 0;
}

static int aw9620x_suspend(struct device *dev)
{
	struct aw9620x *aw = dev_get_drvdata(dev);

	spin_lock(&aw->state_lock);
	aw->suspended = true;
	spin_unlock(&aw->state_lock);

	aw9620x_power_off(aw);
	return 0;
}

static int aw9620x_resume(struct device *dev)
{
	struct aw9620x *aw = dev_get_drvdata(dev);
	bool on;

	spin_lock(&aw->state_lock);
	aw->suspended = false;
	on = aw9620x_should_be_on_locked(aw);
	spin_unlock(&aw->state_lock);

	if (on)
		schedule_work(&aw->resume_work);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aw9620x_pm, aw9620x_suspend, aw9620x_resume);

static const struct of_device_id aw9620x_of_match[] = {
	{ .compatible = "awinic,aw96205" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw9620x_of_match);

static struct i2c_driver aw9620x_driver = {
	.driver = {
		.name = "aw9620x-key",
		.of_match_table = aw9620x_of_match,
		.pm = pm_sleep_ptr(&aw9620x_pm),
	},
	.probe = aw9620x_probe,
};
module_i2c_driver(aw9620x_driver);

MODULE_DESCRIPTION("Awinic AW9620x capacitive sensor as a key");
MODULE_LICENSE("GPL");

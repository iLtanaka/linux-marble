/*
 * FPC1020 Fingerprint sensor device driver
 *
 * This driver will control the platform resources that the FPC fingerprint
 * sensor needs to operate. The major things are probing the sensor to check
 * that it is actually connected and let the Kernel know this and with that also
 * enabling and disabling of regulators, controlling GPIOs such as sensor reset
 * line, sensor IRQ line.
 *
 * The driver will expose most of its available functionality in sysfs which
 * enables dynamic control of these features from eg. a user space process.
 *
 * The sensor's IRQ events will be pushed to Kernel's event handling system and
 * are exposed in the drivers event node.
 *
 * This driver will NOT send any commands to the sensor it only controls the
 * electrical parts.
 *
 *
 * Copyright (c) 2015 Fingerprint Cards AB <tech@fingerprints.com>
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License Version 2
 * as published by the Free Software Foundation.
 */

/*
 * The downstream panel-event notifier (linux/soc/qcom/panel_event_notifier.h)
 * does not exist in mainline, so compile out the DRM/FB notification glue.
 * The vendor HAL ABI (sysfs attributes, IRQ, pinctrl and regulator controls)
 * is kept unchanged.
 */
#define FPC_DRM_INTERFACE_WA 1
#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/pm_wakeup.h>
#include <linux/fb.h>
//#include <drm/drm_bridge.h>
#ifndef FPC_DRM_INTERFACE_WA
#include <linux/workqueue.h>
#include <linux/soc/qcom/panel_event_notifier.h>
static struct drm_panel *active_panel;
static void *cookie = NULL;
#endif
//#include <asm/hwconf_manager.h>

#define FPC_GPIO_NO_DEFAULT -1
#define FPC_GPIO_NO_DEFINED -2
#define FPC_GPIO_REQUEST_FAIL -3
#define FPC_TTW_HOLD_TIME 2000
#define FP_UNLOCK_REJECTION_TIMEOUT (FPC_TTW_HOLD_TIME - 500)

#define RESET_LOW_SLEEP_MIN_US 5000
#define RESET_LOW_SLEEP_MAX_US (RESET_LOW_SLEEP_MIN_US + 100)
#define RESET_HIGH_SLEEP1_MIN_US 100
#define RESET_HIGH_SLEEP1_MAX_US (RESET_HIGH_SLEEP1_MIN_US + 100)
#define RESET_HIGH_SLEEP2_MIN_US 5000
#define RESET_HIGH_SLEEP2_MAX_US (RESET_HIGH_SLEEP2_MIN_US + 100)
#define PWR_ON_SLEEP_MIN_US 100
#define PWR_ON_SLEEP_MAX_US (PWR_ON_SLEEP_MIN_US + 900)

#define NUM_PARAMS_REG_ENABLE_SET 2

#define RELEASE_WAKELOCK_W_V "release_wakelock_with_verification"
#define RELEASE_WAKELOCK "release_wakelock"
#define START_IRQS_RECEIVED_CNT "start_irqs_received_counter"

#define HWMON_CONPONENT_NAME "fingerprint"

static const char *const pctl_names[] = {
	"fpc1020_reset_reset",
	"fpc1020_reset_active",
};

struct vreg_config {
	char *name;
	unsigned long vmin;
	unsigned long vmax;
	int ua_load;
};

static struct vreg_config vreg_conf[] = {
	{"vdd_ana", 1800000UL, 1800000UL, 6000},
	/*{ "vcc_spi", 1800000UL, 1800000UL, 10, }, */
	/*{ "vdd_io", 1800000UL, 1800000UL, 6000, }, */
};

struct fpc1020_data {
	struct device *dev;

	struct pinctrl *fingerprint_pinctrl;
	struct pinctrl_state *pinctrl_state[ARRAY_SIZE(pctl_names)];
	struct regulator *vreg;
	bool rail_enabled;
	bool use_vdd_gpio;

	struct wakeup_source *ttw_wl;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *rst_gpio;
	int irq;

	/*GPIO for voltage control */
	struct gpio_desc *vdd1v8_gpio;

	int nbr_irqs_received;
	int nbr_irqs_received_counter_start;

	struct mutex lock;	/* To set/get exported values in sysfs */
	bool prepared;
	bool irq_requested;
	bool irq_enabled;
	bool irq_wake;
	bool gpios_requested;

	atomic_t wakeup_enabled;	/* Used both in ISR and non-ISR */
	int irqf;
	//struct notifier_block fb_notifier;
	struct workqueue_struct *screen_state_wq;
	struct delayed_work screen_state_dw;
	bool fb_black;
	struct mutex fb_lock;
	bool wait_finger_down;
	struct work_struct work;
};

/*
 * request/release GPIO for voltage control.
 *
 */
static int request_vreg_gpio(struct fpc1020_data *fpc1020, bool enable);
static int irq_setup(struct fpc1020_data *fpc1020, bool enable);
static int vreg_setup(struct fpc1020_data *fpc1020, const char *name,
		      bool enable);
static int device_prepare(struct fpc1020_data *fpc1020, bool enable);
static irqreturn_t fpc1020_irq_handler(int irq, void *handle);
static int hw_reset(struct fpc1020_data *fpc1020);
static int request_vreg_gpio(struct fpc1020_data *fpc1020, bool enable)
{
	int rc = 0;
	struct device *dev = fpc1020->dev;

	dev_info(dev, "fpc %s --->: enter!\n", __func__);

	lockdep_assert_held(&fpc1020->lock);

	if (enable && !fpc1020->gpios_requested) {
		if (!fpc1020->irq_gpio) {
			fpc1020->irq_gpio = gpiod_get(dev, "irq", GPIOD_IN);
			if (IS_ERR(fpc1020->irq_gpio)) {
				rc = PTR_ERR(fpc1020->irq_gpio);
				fpc1020->irq_gpio = NULL;
				dev_err(dev, "fpc irq gpio is not available: %d\n",
					rc);
				goto out;
			}
			if (gpiod_to_irq(fpc1020->irq_gpio) > 0)
				fpc1020->irq = gpiod_to_irq(fpc1020->irq_gpio);
		}

		if (fpc1020->irq_requested) {
			devm_free_irq(dev, fpc1020->irq, fpc1020);
			fpc1020->irq_requested = false;
			dev_info(dev,
				 "fpc irq has been requested already, free firstly!\n");
		}

		rc = devm_request_threaded_irq(dev, fpc1020->irq,
					       NULL, fpc1020_irq_handler,
					       fpc1020->irqf, dev_name(dev),
					       fpc1020);
		if (rc) {
			dev_err(dev, "fpc could not request irq %d\n",
				fpc1020->irq);
			gpiod_put(fpc1020->irq_gpio);
			fpc1020->irq_gpio = NULL;
			goto out;
		}

		fpc1020->irq_requested = true;
		fpc1020->irq_enabled = true;
		fpc1020->gpios_requested = true;
		dev_info(dev, "fpc requested irq %d\n", fpc1020->irq);
	} else if (!enable && fpc1020->gpios_requested) {
		if (fpc1020->irq_wake) {
			disable_irq_wake(fpc1020->irq);
			fpc1020->irq_wake = false;
		}
		if (fpc1020->irq_requested) {
			devm_free_irq(dev, fpc1020->irq, fpc1020);
			dev_info(dev, "fpc irq free successfully!\n");
			fpc1020->irq_requested = false;
		}

		if (fpc1020->irq_gpio) {
			gpiod_put(fpc1020->irq_gpio);
			fpc1020->irq_gpio = NULL;
			dev_info(dev, "fpc irq gpio released successfully!\n");
		}

		fpc1020->gpios_requested = false;
	} else {
		dev_info(dev, "%s: enable: %d, gpios_requested: %d ???\n",
			 __func__, enable, fpc1020->gpios_requested);
	}

out:
	dev_info(dev, "fpc %s <---: exit!\n", __func__);
	return rc;
}

static int set_irq_enabled(struct fpc1020_data *fpc1020, bool enable)
{
	if (!fpc1020->irq_requested)
		return -ENODEV;

	if (enable != fpc1020->irq_enabled) {
		if (enable)
			enable_irq(fpc1020->irq);
		else
			disable_irq(fpc1020->irq);
		fpc1020->irq_enabled = enable;
	}
	return 0;
}

static int irq_setup(struct fpc1020_data *fpc1020, bool enable)
{
	int ret;

	ret = set_irq_enabled(fpc1020, enable);
	if (ret)
		return ret;

	if (fpc1020->irq_wake == enable)
		return 0;

	ret = irq_set_irq_wake(fpc1020->irq, enable);
	if (!ret)
		fpc1020->irq_wake = enable;
	return ret;
}

static int vreg_setup(struct fpc1020_data *fpc1020, const char *name,
		      bool enable)
{
	size_t i;
	struct device *dev = fpc1020->dev;

	if (enable) {
		dev_info(dev, "fpc %s --->: enter, for power on at %s.\n",
			 __func__, name);
	} else {
		dev_info(dev, "fpc %s --->: enter, for power off at %s.\n",
			 __func__, name);
	}

	for (i = 0; i < ARRAY_SIZE(vreg_conf); i++) {
		const char *n = vreg_conf[i].name;

		if (!memcmp(n, name, strlen(n)))
			goto found;
	}

	dev_err(dev, "fpc %s: Regulator %s not found\n", __func__, name);

	return -EINVAL;

found:
	/*
	 * The downstream driver exposed vdd_ana through a GPIO in vreg_conf[].
	 * The mainline DT has no such property for marble, so this path is
	 * only usable when a board provides "vdd1v8-gpios".
	 */
	if (!fpc1020->vdd1v8_gpio) {
		dev_err(dev, "fpc %s: no vdd1v8 gpio described\n", __func__);
		return -ENODEV;
	}

	return gpiod_direction_output(fpc1020->vdd1v8_gpio, enable);
}

/*
 * sysfs node for release GPIO.
 *
 */

static ssize_t request_vreg_gpio_set(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int rc;
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	guard(mutex)(&fpc1020->lock);
	if (sysfs_streq(buf, "enable"))
		rc = request_vreg_gpio(fpc1020, true);
	else if (sysfs_streq(buf, "disable")) {
		rc = device_prepare(fpc1020, false);
		if (!rc)
			rc = request_vreg_gpio(fpc1020, false);
	} else {
		return -EINVAL;
	}

	return rc ? rc : count;
}

static DEVICE_ATTR(request_vreg, S_IWUSR, NULL, request_vreg_gpio_set);

/*
 * sysfs node for controlling clocks.
 *
 * This is disabled in platform variant of this driver but kept for
 * backwards compatibility. Only prints a debug print that it is
 * disabled.
 */
static ssize_t clk_enable_set(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	dev_dbg(dev, "clk_enable sysfs node not enabled in platform driver\n");

	return count;
}

static DEVICE_ATTR(clk_enable, S_IWUSR, NULL, clk_enable_set);

/**
 * Will try to select the set of pins (GPIOS) defined in a pin control node of
 * the device tree named @p name.
 *
 * The node can contain several eg. GPIOs that is controlled when selecting it.
 * The node may activate or deactivate the pins it contains, the action is
 * defined in the device tree node itself and not here. The states used
 * internally is fetched at probe time.
 *
 * @see pctl_names
 * @see fpc1020_probe
 */
static int select_pin_ctl(struct fpc1020_data *fpc1020, const char *name)
{
	size_t i;
	int rc;
	struct device *dev = fpc1020->dev;
	dev_dbg(dev, "fpc %s --->: enter! \n", __func__);

	if (!fpc1020->gpios_requested)
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(pctl_names); i++) {
		const char *n = pctl_names[i];

		if (!memcmp(n, name, strlen(n))) {
			rc = pinctrl_select_state(fpc1020->fingerprint_pinctrl,
						  fpc1020->pinctrl_state[i]);
			if (rc)
				dev_err(dev, "fpc %s: cannot select '%s'\n",
					__func__, name);
			else
				dev_dbg(dev, "fpc %s: selected '%s'\n",
					__func__, name);
			goto exit;
		}
	}

	rc = -EINVAL;
	dev_err(dev, "%s:'%s' not found gpio\n", __func__, name);

exit:
	return rc;
}

static ssize_t pinctl_set(struct device *dev,
			  struct device_attribute *attr, const char *buf,
			  size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int rc;

	mutex_lock(&fpc1020->lock);
	rc = select_pin_ctl(fpc1020, buf);
	mutex_unlock(&fpc1020->lock);

	return rc ? rc : count;
}

static DEVICE_ATTR(pinctl_set, S_IWUSR, NULL, pinctl_set);

static ssize_t regulator_enable_set(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	char op;
	char name[16];
	int rc;
	bool enable;

	if (NUM_PARAMS_REG_ENABLE_SET != sscanf(buf, "%15[^,],%c", name, &op))
		return -EINVAL;
	if (op == 'e')
		enable = true;
	else if (op == 'd')
		enable = false;
	else
		return -EINVAL;

	mutex_lock(&fpc1020->lock);
	rc = vreg_setup(fpc1020, name, enable);
	mutex_unlock(&fpc1020->lock);

	return rc ? rc : count;
}

static DEVICE_ATTR(regulator_enable, S_IWUSR, NULL, regulator_enable_set);

static int hw_reset(struct fpc1020_data *fpc1020)
{
	int irq_state;
	int rc;
	struct device *dev = fpc1020->dev;

	dev_dbg(dev, "fpc %s --->: enter! \n", __func__);

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_active");
	if (rc)
		goto exit;
	usleep_range(RESET_HIGH_SLEEP1_MIN_US, RESET_HIGH_SLEEP1_MAX_US);

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_reset");
	if (rc)
		goto exit;
	usleep_range(RESET_LOW_SLEEP_MIN_US, RESET_LOW_SLEEP_MAX_US);

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_active");
	if (rc)
		goto exit;
	usleep_range(RESET_HIGH_SLEEP2_MIN_US, RESET_HIGH_SLEEP2_MAX_US);

	irq_state = fpc1020->irq_gpio ?
			gpiod_get_value_cansleep(fpc1020->irq_gpio) : -1;
	dev_info(dev, "IRQ after reset %d\n", irq_state);

exit:
	dev_dbg(dev, "fpc %s <---: exit! \n", __func__);
	return rc;
}

/* Track this consumer's vote even when another device keeps the rail on. */
static int set_power(struct fpc1020_data *fpc1020, bool enable)
{
	int rc;

	if (enable == fpc1020->rail_enabled)
		return 0;

	if (fpc1020->use_vdd_gpio) {
		rc = vreg_setup(fpc1020, "vdd_ana", enable);
	} else {
		if (!fpc1020->vreg) {
			struct regulator *vreg;

			vreg = devm_regulator_get_optional(fpc1020->dev, "fp_vdd_vreg");
			if (IS_ERR(vreg))
				return PTR_ERR(vreg);

			rc = regulator_set_load(vreg, 100000);
			if (rc) {
				devm_regulator_put(vreg);
				return rc;
			}
			fpc1020->vreg = vreg;
		}

		if (enable)
			rc = regulator_enable(fpc1020->vreg);
		else
			rc = regulator_disable(fpc1020->vreg);
	}
	if (!rc)
		fpc1020->rail_enabled = enable;
	return rc;
}

static int power_reset(struct fpc1020_data *fpc1020)
{
	int rc;

	if (!fpc1020->gpios_requested || !fpc1020->rail_enabled)
		return -ENODEV;

	rc = set_power(fpc1020, false);
	if (rc)
		return rc;
	usleep_range(100000, 200000);

	rc = set_power(fpc1020, true);
	if (!rc)
		usleep_range(100000, 200000);
	return rc;
}

static ssize_t power_ctrl_get(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	guard(mutex)(&fpc1020->lock);
	return sysfs_emit(buf, "%d\n", fpc1020->rail_enabled);
}

static ssize_t power_ctrl_set(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	bool was_on;
	int rc;

	guard(mutex)(&fpc1020->lock);
	if (!fpc1020->gpios_requested)
		return -ENODEV;
	was_on = fpc1020->rail_enabled;
	if (sysfs_streq(buf, "enable") || sysfs_streq(buf, "power_on_reset")) {
		rc = set_power(fpc1020, true);
		if (!rc && !was_on)
			usleep_range(100000, 200000);
		if (!rc && sysfs_streq(buf, "power_on_reset")) {
			rc = hw_reset(fpc1020);
			if (rc && !was_on)
				set_power(fpc1020, false);
		}
	} else if (sysfs_streq(buf, "disable") || sysfs_streq(buf, "force_disable")) {
		rc = set_power(fpc1020, false);
	} else {
		rc = -EINVAL;
	}

	return rc ? rc : count;
}

static DEVICE_ATTR(power_ctrl, S_IWUSR, power_ctrl_get, power_ctrl_set);

static ssize_t screen_get(struct device *device,
        struct device_attribute *attribute,
        char *buffer)
{
    int value;
    struct fpc1020_data *fpc1020 = dev_get_drvdata(device);

    mutex_lock(&fpc1020->fb_lock);
    value = fpc1020->fb_black ? 1 : 0;
    mutex_unlock(&fpc1020->fb_lock);

    return scnprintf(buffer, PAGE_SIZE, "%i\n", value);
}

static DEVICE_ATTR(screen, S_IRUSR | S_IWUSR, screen_get, NULL);

static ssize_t hw_reset_set(struct device *dev,
			    struct device_attribute *attr, const char *buf,
			    size_t count)
{
	int rc;
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	if (!strncmp(buf, "reset", strlen("reset"))) {
		mutex_lock(&fpc1020->lock);
		rc = power_reset(fpc1020);
		if (!rc)
			rc = hw_reset(fpc1020);
		mutex_unlock(&fpc1020->lock);
	} else {
		return -EINVAL;
	}

	return rc ? rc : count;
}

static DEVICE_ATTR(hw_reset, S_IWUSR, NULL, hw_reset_set);

/**
 * Will setup GPIOs, and regulators to correctly initialize the touch sensor to
 * be ready for work.
 *
 * In the correct order according to the sensor spec this function will
 * enable/disable regulators, and reset line, all to set the sensor in a
 * correct power on or off state "electrical" wise.
 *
 * @see  device_prepare_set
 * @note This function will not send any commands to the sensor it will only
 *       control it "electrically".
 */
static int device_prepare(struct fpc1020_data *fpc1020, bool enable)
{
	bool had_gpios = fpc1020->gpios_requested;
	bool was_on = fpc1020->rail_enabled;
	int rc;

	lockdep_assert_held(&fpc1020->lock);
	if (enable && fpc1020->prepared && was_on)
		return 0;
	if (!enable && !fpc1020->prepared && !was_on)
		return 0;

	if (enable) {
		if (!had_gpios) {
			rc = request_vreg_gpio(fpc1020, true);
			if (rc)
				return rc;
		}
		rc = irq_setup(fpc1020, true);
		if (rc)
			goto disable_irq;
		rc = select_pin_ctl(fpc1020, "fpc1020_reset_reset");
		if (rc)
			goto disable_irq;
		rc = set_power(fpc1020, true);
		if (rc)
			goto disable_irq;
		usleep_range(PWR_ON_SLEEP_MIN_US, PWR_ON_SLEEP_MAX_US);

		rc = hw_reset(fpc1020);
		if (rc) {
			if (!was_on && set_power(fpc1020, false)) {
				dev_err(fpc1020->dev, "could not disable power after reset failure\n");
				return rc;
			}
			goto disable_irq;
		}
	} else {
		rc = select_pin_ctl(fpc1020, "fpc1020_reset_reset");
		if (rc)
			return rc;
		usleep_range(PWR_ON_SLEEP_MIN_US, PWR_ON_SLEEP_MAX_US);
		rc = set_power(fpc1020, false);
		if (rc)
			return rc;
		rc = irq_setup(fpc1020, false);
		if (rc)
			return rc;
	}
	fpc1020->prepared = enable;
#ifndef FPC_DRM_INTERFACE_WA
	if (fpc1020->screen_state_wq) {
		if (enable)
			queue_delayed_work(fpc1020->screen_state_wq,
					   &fpc1020->screen_state_dw, 5 * HZ);
		else
			cancel_delayed_work_sync(&fpc1020->screen_state_dw);
	}
#endif
	return 0;

disable_irq:
	irq_setup(fpc1020, false);
	if (!had_gpios)
		request_vreg_gpio(fpc1020, false);
	return rc;
}

/**
 * sysfs node to enable/disable (power up/power down) the touch sensor
 *
 * @see device_prepare
 */
static ssize_t device_prepare_set(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	int rc;
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	guard(mutex)(&fpc1020->lock);
	if (!strncmp(buf, "enable", strlen("enable")))
		rc = device_prepare(fpc1020, true);
	else if (!strncmp(buf, "disable", strlen("disable")))
		rc = device_prepare(fpc1020, false);
	else
		return -EINVAL;

	return rc ? rc : count;
}

static DEVICE_ATTR(device_prepare, S_IWUSR, NULL, device_prepare_set);

static ssize_t power_cfg_set(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	bool use_gpio;

	if (sysfs_streq(buf, "1V8"))
		use_gpio = false;
	else if (sysfs_streq(buf, "3V3"))
		use_gpio = true;
	else
		return -EINVAL;

	guard(mutex)(&fpc1020->lock);
	if (fpc1020->rail_enabled && use_gpio != fpc1020->use_vdd_gpio)
		return -EBUSY;
	fpc1020->use_vdd_gpio = use_gpio;
	return count;
}

static DEVICE_ATTR(power_cfg, S_IWUSR, NULL, power_cfg_set);

/**
 * sysfs node for controlling whether the driver is allowed
 * to wake up the platform on interrupt.
 */
static ssize_t wakeup_enable_set(struct device *dev,
				 struct device_attribute *attr, const char *buf,
				 size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	ssize_t ret = count;

	mutex_lock(&fpc1020->lock);
/*
	if (!strncmp(buf, "enable", strlen("enable")))
		atomic_set(&fpc1020->wakeup_enabled, 1);
	else if (!strncmp(buf, "disable", strlen("disable")))
		atomic_set(&fpc1020->wakeup_enabled, 0);
	else
		ret = -EINVAL;
*/
	mutex_unlock(&fpc1020->lock);

	return ret;
}

static DEVICE_ATTR(wakeup_enable, S_IWUSR, NULL, wakeup_enable_set);

/**
 * sysfs node for controlling the wakelock.
 */
static ssize_t handle_wakelock_cmd(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	ssize_t ret = count;

	mutex_lock(&fpc1020->lock);
	if (!strncmp(buf, RELEASE_WAKELOCK_W_V,
		     min(count, strlen(RELEASE_WAKELOCK_W_V)))) {
		if (fpc1020->nbr_irqs_received_counter_start ==
		    fpc1020->nbr_irqs_received) {
			__pm_relax(fpc1020->ttw_wl);
		} else {
			dev_dbg(dev, "Ignore releasing of wakelock %d != %d",
				fpc1020->nbr_irqs_received_counter_start,
				fpc1020->nbr_irqs_received);
		}
	} else if (!strncmp(buf, RELEASE_WAKELOCK, min(count,
						       strlen
						       (RELEASE_WAKELOCK)))) {
		__pm_relax(fpc1020->ttw_wl);
	} else if (!strncmp(buf, START_IRQS_RECEIVED_CNT,
			    min(count, strlen(START_IRQS_RECEIVED_CNT)))) {
		fpc1020->nbr_irqs_received_counter_start =
		    fpc1020->nbr_irqs_received;
	} else
		ret = -EINVAL;
	mutex_unlock(&fpc1020->lock);

	return ret;
}

static DEVICE_ATTR(handle_wakelock, S_IWUSR, NULL, handle_wakelock_cmd);

/**
 * sysf node to check the interrupt status of the sensor, the interrupt
 * handler should perform sysf_notify to allow userland to poll the node.
 */
static ssize_t irq_get(struct device *dev,
		       struct device_attribute *attr, char *buf)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int irq;

	guard(mutex)(&fpc1020->lock);
	irq = fpc1020->irq_gpio ?
		gpiod_get_value_cansleep(fpc1020->irq_gpio) : -1;
	return sysfs_emit(buf, "%d\n", irq);
}

/**
 * writing to the irq node will just drop a printk message
 * and return success, used for latency measurement.
 */
static ssize_t irq_ack(struct device *dev,
		       struct device_attribute *attr,
		       const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	dev_dbg(fpc1020->dev, "%s\n", __func__);

	return count;
}

static DEVICE_ATTR(irq, S_IRUSR | S_IWUSR, irq_get, irq_ack);

static ssize_t fingerdown_wait_set(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	dev_info(fpc1020->dev, "%s -> %s\n", __func__, buf);
	if (!strncmp(buf, "enable", strlen("enable")) && fpc1020->prepared)
		fpc1020->wait_finger_down = true;
	else if (!strncmp(buf, "disable", strlen("disable"))
		 && fpc1020->prepared)
		fpc1020->wait_finger_down = false;
	else
		return -EINVAL;

	return count;
}

static DEVICE_ATTR(fingerdown_wait, S_IWUSR, NULL, fingerdown_wait_set);

static ssize_t vendor_update(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	//int rc;
	//rc = add_hw_component_info(HWMON_CONPONENT_NAME, "ic_vendor", (char *)buf);
	//rc = add_hw_component_info(HWMON_CONPONENT_NAME, "reserve", "0xFFFF");
	return count;
}

static DEVICE_ATTR(vendor, S_IWUSR, NULL, vendor_update);

static ssize_t irq_enable_set(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	int rc = 0;
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	mutex_lock(&fpc1020->lock);
	if (sysfs_streq(buf, "1"))
		rc = set_irq_enabled(fpc1020, true);
	else if (sysfs_streq(buf, "0"))
		rc = set_irq_enabled(fpc1020, false);
	else
		rc = -EINVAL;
	mutex_unlock(&fpc1020->lock);

	return rc ? rc : count;
}

static DEVICE_ATTR(irq_enable, S_IWUSR | S_IRUSR | S_IRGRP | S_IWGRP, NULL,
		   irq_enable_set);

static struct attribute *attributes[] = {
	&dev_attr_screen.attr,
	&dev_attr_power_ctrl.attr,
	&dev_attr_request_vreg.attr,
	&dev_attr_pinctl_set.attr,
	&dev_attr_device_prepare.attr,
	&dev_attr_power_cfg.attr,
	&dev_attr_regulator_enable.attr,
	&dev_attr_hw_reset.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_handle_wakelock.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_irq_enable.attr,
	&dev_attr_irq.attr,
	&dev_attr_vendor.attr,
	&dev_attr_fingerdown_wait.attr,
	NULL
};

static const struct attribute_group attribute_group = {
	.attrs = attributes,
};

static irqreturn_t fpc1020_irq_handler(int irq, void *handle)
{
	struct fpc1020_data *fpc1020 = handle;

	dev_dbg(fpc1020->dev, "%s\n", __func__);
	/*mutex_lock(&fpc1020->lock); */
	if (atomic_read(&fpc1020->wakeup_enabled)) {
		fpc1020->nbr_irqs_received++;
		__pm_wakeup_event(fpc1020->ttw_wl, FPC_TTW_HOLD_TIME);
	}
	/*mutex_unlock(&fpc1020->lock); */

	sysfs_notify(&fpc1020->dev->kobj, NULL, dev_attr_irq.attr.name);
	if (fpc1020->wait_finger_down && fpc1020->fb_black && fpc1020->prepared) {
		pr_info("%s enter fingerdown & fb_black then schedule_work\n", __func__);
		fpc1020->wait_finger_down = false;
	}

	return IRQ_HANDLED;
}

#ifndef FPC_DRM_INTERFACE_WA
static int fpc_check_panel(struct device_node *np)
{
	int i;
	int count;
	struct device_node *node;
	struct drm_panel *panel;

	if(!np) {
		pr_err("device is null,failed to find active panel\n");
		return -ENODEV;
	}
	count = of_count_phandle_with_args(np, "panel", NULL);
	pr_info("%s:of_count_phandle_with_args:count=%d\n", __func__,count);
	if (count <= 0)
		return -ENODEV;
	for (i = 0; i < count; i++) {
		node = of_parse_phandle(np, "panel", i);
		panel = of_drm_find_panel(node);
		of_node_put(node);
		if (!IS_ERR(panel)) {
			active_panel = panel;
			pr_info("%s:active_panel = panel\n", __func__);
			return 0;
		} else {
			active_panel = NULL;
			pr_info("%s:active_panel = NULL\n", __func__);
		}
	}
	return PTR_ERR(panel);
}

static void fpc_screen_state_for_fingerprint_callback(enum panel_event_notifier_tag notifier_tag,
		struct panel_event_notification *notification, void *client_data)
{

	struct fpc1020_data *fpc1020 = client_data;
	if (!fpc1020)
		return;

	if (!notification) {
		pr_err("%s:Invalid notification\n", __func__);
		return;
	}

	if(notification->notif_data.early_trigger || fpc1020->prepared == false) {
		return;
	}
	if(notifier_tag == PANEL_EVENT_NOTIFICATION_PRIMARY){
		switch (notification->notif_type) {
			case DRM_PANEL_EVENT_UNBLANK:
				pr_info("%s:DRM_PANEL_EVENT_UNBLANK\n", __func__);
				mutex_lock(&fpc1020->fb_lock);
				fpc1020->fb_black = false;
				mutex_unlock(&fpc1020->fb_lock);
				pr_info("%s:exit\n", __func__);
				break;
			case DRM_PANEL_EVENT_BLANK:
				pr_info("%s:DRM_PANEL_EVENT_BLANK\n", __func__);
				mutex_lock(&fpc1020->fb_lock);
				fpc1020->fb_black = true;
				mutex_unlock(&fpc1020->fb_lock);
				sysfs_notify(&fpc1020->dev->kobj, NULL, dev_attr_screen.attr.name);
				pr_info("%s:exit\n", __func__);
				break;
			default:
				break;
		}
	}

}

static void fpc_register_panel_notifier_work(struct work_struct *work)
{
	struct fpc1020_data *fpc1020 = container_of(work, struct fpc1020_data,screen_state_dw.work);
	int error = 0;
	static retry_count = 0;
	struct device_node *node;
	node = of_find_node_by_name(NULL, "fingerprint-screen");
	if (!node) {
		pr_err("%s ERROR: Cannot find node with panel!", __func__);
		return;
	}

	error = fpc_check_panel(node);
	if (active_panel) {
		pr_info("success to get active panel, retry times = %d",retry_count);
		if (!cookie) {
			cookie = panel_event_notifier_register(PANEL_EVENT_NOTIFICATION_PRIMARY,
					PANEL_EVENT_NOTIFIER_CLIENT_FINGERPRINT, active_panel,
					fpc_screen_state_for_fingerprint_callback, (void*)fpc1020);
			if (IS_ERR(cookie))
				pr_err("%s:Failed to register for active_panel events\n", __func__);
			else
				pr_info("%s:active_panel_event_notifier_register register succeed\n", __func__);
		}
	} else {
		pr_err("Failed to register panel notifier, try again\n");
		if (retry_count++ < 5) {
			queue_delayed_work(fpc1020->screen_state_wq, &fpc1020->screen_state_dw, 5 * HZ);
		} else {
			pr_err("Failed to register panel notifier, not try\n");
		}
		return;
	}
}


///////////////////////
/*
static int fpc_fb_notif_callback(struct notifier_block *nb,
				 unsigned long val, void *data)
{
	struct fpc1020_data *fpc1020 = container_of(nb, struct fpc1020_data,
						    fb_notifier);
	struct fb_event *evdata = data;
	unsigned int blank;

	if (!fpc1020)
		return 0;

	if (val != MI_DISP_DPMS_EVENT || fpc1020->prepared == false)
		return 0;

	pr_debug("[info] %s value = %d\n", __func__, (int)val);

	if (evdata && evdata->data && val == MI_DISP_DPMS_EVENT) {
		blank = *(int *)(evdata->data);
		switch (blank) {
		case MI_DISP_DPMS_POWERDOWN:
            mutex_lock(&fpc1020->fb_lock);
			fpc1020->fb_black = true;
            mutex_unlock(&fpc1020->fb_lock);
            sysfs_notify(&fpc1020->dev->kobj, NULL, dev_attr_screen.attr.name);
			break;
		case MI_DISP_DPMS_ON:
            mutex_lock(&fpc1020->fb_lock);
			fpc1020->fb_black = false;
            mutex_unlock(&fpc1020->fb_lock);
			break;
		default:
			pr_debug("%s defalut\n", __func__);
			break;
		}
	}
	return NOTIFY_OK;
}

static struct notifier_block fpc_notif_block = {
	.notifier_call = fpc_fb_notif_callback,
};
*/
#endif
static int fpc1020_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int rc = 0;
	size_t i;

	struct device_node *np = dev->of_node;
	struct fpc1020_data *fpc1020 = devm_kzalloc(dev, sizeof(*fpc1020),
						    GFP_KERNEL);

	dev_info(dev, "fpc %s --->: enter! \n", __func__);

	if (!fpc1020) {
		dev_err(dev,
			"failed to allocate memory for struct fpc1020_data\n");
		rc = -ENOMEM;
		goto exit;
	}

	fpc1020->dev = dev;
	platform_set_drvdata(pdev, fpc1020);
	//register_hw_component_info(HWMON_CONPONENT_NAME);

	if (!np) {
		dev_err(dev, "no of node found\n");
		rc = -EINVAL;
		goto exit;
	}

	fpc1020->fingerprint_pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(fpc1020->fingerprint_pinctrl)) {
		if (PTR_ERR(fpc1020->fingerprint_pinctrl) == -EPROBE_DEFER) {
			dev_info(dev, "pinctrl not ready\n");
			rc = -EPROBE_DEFER;
			goto exit;
		}
		dev_err(dev, "Target does not use pinctrl\n");
		fpc1020->fingerprint_pinctrl = NULL;
		rc = -EINVAL;
		goto exit;
	}

	for (i = 0; i < ARRAY_SIZE(fpc1020->pinctrl_state); i++) {
		const char *n = pctl_names[i];
		struct pinctrl_state *state =
		    pinctrl_lookup_state(fpc1020->fingerprint_pinctrl, n);
		if (IS_ERR(state)) {
			dev_err(dev, "cannot find '%s'\n", n);
			rc = -EINVAL;
			goto exit;
		}
		dev_info(dev, "found pin control %s\n", n);
		fpc1020->pinctrl_state[i] = state;
	}

	atomic_set(&fpc1020->wakeup_enabled, 1);

	fpc1020->irqf = IRQF_TRIGGER_RISING | IRQF_ONESHOT;
	fpc1020->irq_requested = false;
	fpc1020->gpios_requested = false;

	/*
	 * Do not claim the shared gpio40/41 at probe: stock marble enables
	 * both the FPC and Goodix nodes, so ownership is taken only when the
	 * FPC HAL writes "request_vreg" (the first step of its open sequence)
	 * or device_prepare().  The interrupt number itself comes from the
	 * standard "interrupts" property and is free to read.
	 */
	fpc1020->irq_gpio = NULL;
	fpc1020->irq = platform_get_irq(pdev, 0);
	if (fpc1020->irq <= 0) {
		dev_err(dev, "no valid fingerprint IRQ (%d)\n", fpc1020->irq);
		rc = fpc1020->irq ? fpc1020->irq : -EINVAL;
		goto exit;
	}

	fpc1020->rst_gpio = NULL;
	fpc1020->vdd1v8_gpio = devm_gpiod_get_optional(dev, "vdd1v8",
						       GPIOD_OUT_LOW);
	if (IS_ERR(fpc1020->vdd1v8_gpio)) {
		rc = PTR_ERR(fpc1020->vdd1v8_gpio);
		dev_err(dev, "failed to get vdd1v8-gpios: %d\n", rc);
		fpc1020->vdd1v8_gpio = NULL;
		goto exit;
	}

/*
	if (of_property_read_bool(dev->of_node, "fpc,enable-wakeup")) {
		irqf |= IRQF_NO_SUSPEND;
		device_init_wakeup(dev, 1);
	}
*/
	mutex_init(&fpc1020->lock);
	mutex_init(&fpc1020->fb_lock);

	rc = device_init_wakeup(dev, true);
	if (rc)
		goto exit;
	fpc1020->ttw_wl = wakeup_source_register(dev, "fpc_ttw_wl");
	if (IS_ENABLED(CONFIG_PM_SLEEP) && !fpc1020->ttw_wl) {
		rc = -ENOMEM;
		goto disable_wakeup;
	}

	rc = sysfs_create_group(&dev->kobj, &attribute_group);
	if (rc) {
		dev_err(dev, "fpc could not create sysfs\n");
		goto unregister_wakeup;
	}

	if (of_property_read_bool(dev->of_node, "fpc,enable-on-boot")) {
		dev_info(dev, "Enabling hardware\n");
		mutex_lock(&fpc1020->lock);
		rc = device_prepare(fpc1020, true);
		mutex_unlock(&fpc1020->lock);
		if (rc) {
			sysfs_remove_group(&dev->kobj, &attribute_group);
			mutex_lock(&fpc1020->lock);
			set_power(fpc1020, false);
			if (fpc1020->gpios_requested)
				request_vreg_gpio(fpc1020, false);
			mutex_unlock(&fpc1020->lock);
			goto unregister_wakeup;
		}
	}
	fpc1020->fb_black = false;
	fpc1020->wait_finger_down = false;
	//rc = hw_reset(fpc1020);

	dev_info(dev, "%s: ok\n", __func__);
#ifndef FPC_DRM_INTERFACE_WA
	fpc1020->screen_state_wq = create_singlethread_workqueue("screen_state_wq");
	if (fpc1020->screen_state_wq) {
		INIT_DELAYED_WORK(&fpc1020->screen_state_dw,fpc_register_panel_notifier_work);
	}
#endif
	return 0;

unregister_wakeup:
	wakeup_source_unregister(fpc1020->ttw_wl);
disable_wakeup:
	device_init_wakeup(dev, false);
exit:
	return rc;
}

static void fpc1020_remove(struct platform_device *pdev)
{
	struct fpc1020_data *fpc1020 = platform_get_drvdata(pdev);

#ifndef FPC_DRM_INTERFACE_WA
	if (fpc1020->screen_state_wq) {
		destroy_workqueue(fpc1020->screen_state_wq);
	}

	if (active_panel && !IS_ERR(cookie)) {
		panel_event_notifier_unregister(cookie);
		pr_info("%s:panel_event_notifier_unregister\n", __func__);
	} else {
		pr_err("%s:active_panel_event_notifier_unregister falt\n", __func__);
	}
#endif
	sysfs_remove_group(&pdev->dev.kobj, &attribute_group);
	mutex_lock(&fpc1020->lock);
	if (set_power(fpc1020, false))
		dev_err(&pdev->dev, "could not disable fingerprint supply\n");
	if (fpc1020->gpios_requested)
		request_vreg_gpio(fpc1020, false);
	mutex_unlock(&fpc1020->lock);

	mutex_destroy(&fpc1020->lock);
	mutex_destroy(&fpc1020->fb_lock);
	wakeup_source_unregister(fpc1020->ttw_wl);
	device_init_wakeup(&pdev->dev, false);
	//unregister_hw_component_info(HWMON_CONPONENT_NAME);
	/*
	   (void)vreg_setup(fpc1020, "vdd_io", false);
	   (void)vreg_setup(fpc1020, "vcc_spi", false);
	 */
	dev_info(&pdev->dev, "%s\n", __func__);
}

static struct of_device_id fpc1020_of_match[] = {
	{.compatible = "fpc,fpc1020",},
	{}
};

MODULE_DEVICE_TABLE(of, fpc1020_of_match);

static struct platform_driver fpc1020_driver = {
	.driver = {
		   .name = "fpc1020",
		   .owner = THIS_MODULE,
		   .of_match_table = fpc1020_of_match,
		   },
	.probe = fpc1020_probe,
	.remove = fpc1020_remove,
};

static int __init fpc1020_init(void)
{
	int rc;

	rc = platform_driver_register(&fpc1020_driver);
	if (!rc)
		pr_info("%s OK\n", __func__);
	else
		pr_err("%s %d\n", __func__, rc);

	return rc;
}

static void __exit fpc1020_exit(void)
{
	pr_info("%s\n", __func__);
	platform_driver_unregister(&fpc1020_driver);
}

module_init(fpc1020_init);
module_exit(fpc1020_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Aleksej Makarov");
MODULE_AUTHOR("Henrik Tillman <henrik.tillman@fingerprints.com>");
MODULE_DESCRIPTION("FPC1020 Fingerprint sensor device driver.");

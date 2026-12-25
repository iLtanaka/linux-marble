// SPDX-License-Identifier: GPL-2.0-only
/*
 * Torch driver for the Orient-Chip OCP81373 and Awinic AW36514 LED flash
 * drivers. Both use the TI LM3644 register layout; only LED1 is used.
 *
 * The flash function is left to a camera stack: this exposes the torch
 * as a plain LED class device. The chip is only powered while the torch
 * is on.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define OCP81373_REG_ENABLE		0x01
#define OCP81373_ENABLE_LED1		BIT(0)
#define OCP81373_ENABLE_MODE		GENMASK(3, 2)
#define OCP81373_MODE_TORCH		2
#define OCP81373_REG_TORCH_LED1		0x05
#define OCP81373_TORCH_CODE		GENMASK(6, 0)
#define OCP81373_REG_FLAGS1		0x0a
#define OCP81373_REG_FLAGS2		0x0b
#define OCP81373_REG_DEVICE_ID		0x0c

#define OCP81373_DEVICE_ID		0x3a
#define AW36514_DEVICE_ID		0x0a

/* Torch current: about 2.92 mA per step, code 0 included */
#define OCP81373_TORCH_STEP_UA		2920
#define OCP81373_TORCH_STEPS		128

struct ocp81373 {
	struct led_classdev cdev;
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *torch_gpio;
	struct regulator *vio;
	struct mutex lock;
	bool powered;
};

static const struct regmap_config ocp81373_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = OCP81373_REG_DEVICE_ID,
	.cache_type = REGCACHE_NONE,
};

/*
 * The power sequences of the vendor's flash data (Moto G42, in the main
 * camera's module data, the same for both chips), with the enable and
 * torch GPIOs as its custom GPIO1 and GPIO2:
 * up: VIO, 1 ms, GPIO2, 1 ms, GPIO1, 1 ms;
 * down: GPIO2, 1 ms, GPIO1, 1 ms, VIO, 1 ms.
 * On the Moto G42 the I2C bus's pull-ups are on VIO.
 */
static void ocp81373_set_pin(struct gpio_desc *pin, bool on)
{
	if (!pin)
		return;

	gpiod_set_value_cansleep(pin, on);
	usleep_range(1000, 2000);
}

static int ocp81373_set_power(struct ocp81373 *led, bool on)
{
	int ret;

	if (led->powered == on)
		return 0;

	if (on) {
		ret = regulator_enable(led->vio);
		if (ret)
			return ret;
		usleep_range(1000, 2000);
	}

	ocp81373_set_pin(led->torch_gpio, on);
	ocp81373_set_pin(led->enable_gpio, on);

	if (!on) {
		regulator_disable(led->vio);
		usleep_range(1000, 2000);
	}

	led->powered = on;
	return 0;
}

static int ocp81373_brightness_set(struct led_classdev *cdev,
				   enum led_brightness brightness)
{
	struct ocp81373 *led = container_of(cdev, struct ocp81373, cdev);
	unsigned int flags;
	int ret;

	mutex_lock(&led->lock);

	if (!brightness) {
		ret = 0;
		if (led->powered)
			ret = regmap_update_bits(led->regmap, OCP81373_REG_ENABLE,
						 OCP81373_ENABLE_LED1 |
						 OCP81373_ENABLE_MODE, 0);
		ocp81373_set_power(led, false);
		goto unlock;
	}

	ret = ocp81373_set_power(led, true);
	if (ret)
		goto unlock;

	/* Reading the flags clears latched faults */
	regmap_read(led->regmap, OCP81373_REG_FLAGS1, &flags);
	regmap_read(led->regmap, OCP81373_REG_FLAGS2, &flags);

	ret = regmap_update_bits(led->regmap, OCP81373_REG_TORCH_LED1,
				 OCP81373_TORCH_CODE, brightness - 1);
	if (ret)
		goto unlock;

	ret = regmap_update_bits(led->regmap, OCP81373_REG_ENABLE,
				 OCP81373_ENABLE_LED1 | OCP81373_ENABLE_MODE,
				 OCP81373_ENABLE_LED1 |
				 FIELD_PREP(OCP81373_ENABLE_MODE,
					    OCP81373_MODE_TORCH));
unlock:
	mutex_unlock(&led->lock);
	return ret;
}

static int ocp81373_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct led_init_data init_data = {};
	struct fwnode_handle *child;
	struct ocp81373 *led;
	unsigned int id;
	u32 max_ua;
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;
	i2c_set_clientdata(client, led);

	ret = devm_mutex_init(dev, &led->lock);
	if (ret)
		return ret;

	led->regmap = devm_regmap_init_i2c(client, &ocp81373_regmap_config);
	if (IS_ERR(led->regmap))
		return PTR_ERR(led->regmap);

	led->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(led->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(led->enable_gpio),
				     "failed to get the enable gpio\n");

	led->torch_gpio = devm_gpiod_get_optional(dev, "torch", GPIOD_OUT_LOW);
	if (IS_ERR(led->torch_gpio))
		return dev_err_probe(dev, PTR_ERR(led->torch_gpio),
				     "failed to get the torch gpio\n");

	led->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(led->vio))
		return dev_err_probe(dev, PTR_ERR(led->vio),
				     "failed to get the vio supply\n");

	ret = ocp81373_set_power(led, true);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power up\n");
	ret = regmap_read(led->regmap, OCP81373_REG_DEVICE_ID, &id);
	ocp81373_set_power(led, false);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the device ID\n");
	if (id != OCP81373_DEVICE_ID && id != AW36514_DEVICE_ID)
		return dev_err_probe(dev, -ENODEV, "unknown device ID 0x%02x\n",
				     id);

	child = device_get_next_child_node(dev, NULL);
	if (!child)
		return dev_err_probe(dev, -EINVAL, "missing LED node\n");

	max_ua = OCP81373_TORCH_STEP_UA * OCP81373_TORCH_STEPS;
	fwnode_property_read_u32(child, "led-max-microamp", &max_ua);

	led->cdev.max_brightness = clamp(max_ua / OCP81373_TORCH_STEP_UA,
					 1U, (u32)OCP81373_TORCH_STEPS);
	led->cdev.brightness_set_blocking = ocp81373_brightness_set;
	led->cdev.flags = LED_CORE_SUSPENDRESUME;

	init_data.fwnode = child;
	init_data.devicename = client->name;
	init_data.default_label = ":torch";

	ret = devm_led_classdev_register_ext(dev, &led->cdev, &init_data);
	fwnode_handle_put(child);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register LED\n");

	dev_info(dev, "%s, torch up to %u uA\n",
		 id == OCP81373_DEVICE_ID ? "OCP81373" : "AW36514",
		 led->cdev.max_brightness * OCP81373_TORCH_STEP_UA);

	return 0;
}

static void ocp81373_remove(struct i2c_client *client)
{
	struct ocp81373 *led = i2c_get_clientdata(client);

	if (led)
		ocp81373_brightness_set(&led->cdev, LED_OFF);
}

static const struct of_device_id ocp81373_of_match[] = {
	{ .compatible = "ocs,ocp81373" },
	{ .compatible = "awinic,aw36514" },
	{ }
};
MODULE_DEVICE_TABLE(of, ocp81373_of_match);

static struct i2c_driver ocp81373_driver = {
	.driver = {
		.name = "leds-ocp81373",
		.of_match_table = ocp81373_of_match,
	},
	.probe = ocp81373_probe,
	.remove = ocp81373_remove,
};
module_i2c_driver(ocp81373_driver);

MODULE_DESCRIPTION("OCP81373/AW36514 LED torch driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0
/*
 * A thermal sensor that reports a weighted average of other thermal zones.
 *
 * Phones estimate the temperature of surfaces that carry no thermistor,
 * such as the back cover, from fixed weights of board and battery sensors,
 * and throttle charging and performance on that estimate.
 *
 * The inputs are looked up by zone name on each read, so a zone that its
 * driver registers again, for example after a module reload, is followed.
 *
 * The input zones are not read from inside this zone's read: the core calls
 * it with this zone's lock held, and the lookup takes the zone list lock,
 * the reverse of cooling device registration, which takes the list lock and
 * then each zone's lock. A work item reads them instead, with no zone lock
 * held, and each read of this zone uses the zones as the work item last
 * read them and asks it for a new reading. The zones' part of the estimate
 * therefore lags by one poll of this zone; a surface estimate changes far
 * more slowly than that.
 *
 * Inputs can also be IIO temperature channels. A channel read takes no
 * thermal lock, so channels are read in this zone's read itself.
 */

#include <linux/iio/consumer.h>

#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

struct weighted_thermal_input {
	const char *zone;
	u32 weight;
};

struct weighted_thermal_channel {
	struct iio_channel *channel;
	u32 weight;
};

struct weighted_thermal_sensor {
	struct weighted_thermal_input *inputs;
	unsigned int num_inputs;
	struct weighted_thermal_channel *channels;
	unsigned int num_channels;
	u32 total_weight;

	/* Reads the input zones with no zone lock held. */
	struct work_struct zones_work;
	/* The weighted sum of the zones as last read, or why it failed. */
	spinlock_t zones_lock;
	s64 zones_sum;
	int zones_err;
};

/* The weighted sum of the input zones; fails when any of them fails. */
static int weighted_thermal_read_zones(struct weighted_thermal_sensor *sensor, s64 *sum)
{
	unsigned int i;

	*sum = 0;
	for (i = 0; i < sensor->num_inputs; i++) {
		const struct weighted_thermal_input *input = &sensor->inputs[i];
		struct thermal_zone_device *zone;
		int input_temp, ret;

		zone = thermal_zone_get_zone_by_name(input->zone);
		if (IS_ERR(zone))
			return PTR_ERR(zone);

		/* A missing input must not lower the estimate. */
		ret = thermal_zone_get_temp(zone, &input_temp);
		if (ret)
			return ret;

		*sum += (s64)input_temp * input->weight;
	}

	return 0;
}

static void weighted_thermal_update_zones(struct weighted_thermal_sensor *sensor)
{
	s64 sum;
	int err;

	err = weighted_thermal_read_zones(sensor, &sum);

	spin_lock(&sensor->zones_lock);
	sensor->zones_sum = sum;
	sensor->zones_err = err;
	spin_unlock(&sensor->zones_lock);
}

static void weighted_thermal_zones_work(struct work_struct *work)
{
	weighted_thermal_update_zones(container_of(work, struct weighted_thermal_sensor,
						   zones_work));
}

static int weighted_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct weighted_thermal_sensor *sensor = thermal_zone_device_priv(tz);
	unsigned int i;
	s64 sum;
	int ret;

	if (sensor->num_inputs) {
		spin_lock(&sensor->zones_lock);
		sum = sensor->zones_sum;
		ret = sensor->zones_err;
		spin_unlock(&sensor->zones_lock);

		/* Called with this zone's lock held: the zones are read later. */
		queue_work(system_freezable_power_efficient_wq, &sensor->zones_work);
		if (ret)
			return ret;
	} else {
		sum = 0;
	}

	for (i = 0; i < sensor->num_channels; i++) {
		const struct weighted_thermal_channel *channel = &sensor->channels[i];
		int channel_temp;

		ret = iio_read_channel_processed(channel->channel, &channel_temp);
		if (ret < 0)
			return ret;

		sum += (s64)channel_temp * channel->weight;
	}

	*temp = div_s64(sum, sensor->total_weight);

	return 0;
}

static const struct thermal_zone_device_ops weighted_thermal_ops = {
	.get_temp = weighted_thermal_get_temp,
};

static int weighted_thermal_get_channels(struct device *dev,
					 struct weighted_thermal_sensor *sensor)
{
	struct device_node *np = dev->of_node;
	struct iio_channel *channels;
	int count, i, ret;

	count = of_property_count_u32_elems(np, "io-channel-weights");
	if (count <= 0)
		return 0;

	channels = devm_iio_channel_get_all(dev);
	if (IS_ERR(channels))
		return dev_err_probe(dev, PTR_ERR(channels), "no IIO channels\n");

	for (i = 0; channels[i].indio_dev; i++)
		;
	if (i != count)
		return dev_err_probe(dev, -EINVAL,
				     "need one weight for each IIO channel\n");

	sensor->channels = devm_kcalloc(dev, count, sizeof(*sensor->channels), GFP_KERNEL);
	if (!sensor->channels)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		struct weighted_thermal_channel *channel = &sensor->channels[i];

		channel->channel = &channels[i];
		ret = of_property_read_u32_index(np, "io-channel-weights", i,
						 &channel->weight);
		if (ret)
			return dev_err_probe(dev, ret, "failed to read channel weight %d\n", i);

		sensor->total_weight += channel->weight;
	}

	sensor->num_channels = count;

	return 0;
}

static int weighted_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct weighted_thermal_sensor *sensor;
	struct thermal_zone_device *tzd;
	int count, i, ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	ret = weighted_thermal_get_channels(dev, sensor);
	if (ret)
		return ret;

	count = of_property_count_strings(np, "zone-names");
	if (count <= 0 && !sensor->num_channels)
		return dev_err_probe(dev, -EINVAL, "no input zones or channels\n");
	count = max(count, 0);

	if (count && of_property_count_u32_elems(np, "weights") != count)
		return dev_err_probe(dev, -EINVAL,
				     "need one weight for each input zone\n");

	sensor->inputs = devm_kcalloc(dev, count, sizeof(*sensor->inputs), GFP_KERNEL);
	if (!sensor->inputs)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		struct weighted_thermal_input *input = &sensor->inputs[i];
		struct thermal_zone_device *zone;

		ret = of_property_read_string_index(np, "zone-names", i, &input->zone);
		if (ret)
			return dev_err_probe(dev, ret, "failed to read zone %d\n", i);

		ret = of_property_read_u32_index(np, "weights", i, &input->weight);
		if (ret)
			return dev_err_probe(dev, ret, "failed to read weight %d\n", i);

		/* Report nothing until every input can be read. */
		zone = thermal_zone_get_zone_by_name(input->zone);
		if (PTR_ERR_OR_ZERO(zone) == -ENODEV)
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "waiting for zone %s\n", input->zone);
		if (IS_ERR(zone))
			return dev_err_probe(dev, PTR_ERR(zone),
					     "cannot use zone %s\n", input->zone);

		sensor->total_weight += input->weight;
	}

	if (!sensor->total_weight)
		return dev_err_probe(dev, -EINVAL, "weights add up to zero\n");

	sensor->num_inputs = count;

	/*
	 * Before the zone, so the work is cancelled after the zone is gone and
	 * no read can queue it again. The first read of the zone has the
	 * zones as read here.
	 */
	spin_lock_init(&sensor->zones_lock);
	ret = devm_work_autocancel(dev, &sensor->zones_work, weighted_thermal_zones_work);
	if (ret)
		return ret;
	weighted_thermal_update_zones(sensor);

	tzd = devm_thermal_of_zone_register(dev, 0, sensor, &weighted_thermal_ops);
	if (IS_ERR(tzd))
		return dev_err_probe(dev, PTR_ERR(tzd), "failed to register the zone\n");

	return 0;
}

static const struct of_device_id weighted_thermal_of_match[] = {
	{ .compatible = "weighted-thermal-sensor" },
	{ }
};
MODULE_DEVICE_TABLE(of, weighted_thermal_of_match);

static struct platform_driver weighted_thermal_driver = {
	.probe = weighted_thermal_probe,
	.driver = {
		.name = "weighted-thermal-sensor",
		.of_match_table = weighted_thermal_of_match,
	},
};
module_platform_driver(weighted_thermal_driver);

MODULE_DESCRIPTION("Weighted average of thermal zones as a thermal sensor");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");

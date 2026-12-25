// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2019 Samsung Electronics Co., Ltd.
 * Copyright 2025 Google LLC.
 * Copyright 2026 Linaro Ltd.
 */

#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/device/devres.h>
#include <linux/err.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/units.h>
#include <linux/workqueue.h>

#include "../thermal_hwmon.h"

#define EXYNOS_TMU_SENSOR(i)		BIT(i)
#define EXYNOS_TMU_SENSORS_MAX_COUNT	16

#define GS101_CPUCL2_SENSOR_MASK (EXYNOS_TMU_SENSOR(0) |	\
				  EXYNOS_TMU_SENSOR(6) |	\
				  EXYNOS_TMU_SENSOR(7) |	\
				  EXYNOS_TMU_SENSOR(8) |	\
				  EXYNOS_TMU_SENSOR(9))
#define GS101_CPUCL1_SENSOR_MASK (EXYNOS_TMU_SENSOR(4) |	\
				  EXYNOS_TMU_SENSOR(5))
#define GS101_CPUCL0_SENSOR_MASK (EXYNOS_TMU_SENSOR(1) |	\
				  EXYNOS_TMU_SENSOR(2))
#define GS101_G3D_SENSOR_MASK	 GENMASK(7, 1)

#define GS101_REG_INTPEND(i)		((i) * 0x50 + 0xf8)

enum {
	P0_INTPEND,
	P1_INTPEND,
	P2_INTPEND,
	P3_INTPEND,
	P4_INTPEND,
	P5_INTPEND,
	P6_INTPEND,
	P7_INTPEND,
	P8_INTPEND,
	P9_INTPEND,
	P10_INTPEND,
	P11_INTPEND,
	P12_INTPEND,
	P13_INTPEND,
	P14_INTPEND,
	P15_INTPEND,
	REG_INTPEND_COUNT,
};

/*
 * A hard limit holds a cluster at its lowest frequency from @hot until the
 * temperature is below @clear (millicelsius). It acts on the threshold
 * interrupt, where the zone's governor would act only at its next poll: the
 * X1 cores heat by tens of degrees in a fraction of a second.
 *
 * At their lowest frequency the X1 cores' sensors read 15 °C less within a
 * few milliseconds, so the limit holds for at least
 * ACPM_TMU_HARD_LIMIT_HOLD_MS, as long as stock's polls, before it lets go:
 * shorter, schedutil can miss the limit altogether and keep the cluster at
 * the lowest frequency after it.
 */
#define ACPM_TMU_HARD_LIMIT_HOLD_MS	50

struct acpm_tmu_hard_limit {
	int cpu;
	int hot;
	int clear;
};

struct acpm_tmu_sensor_group {
	const struct acpm_tmu_hard_limit *hard_limit;
	u16 mask;
	u8 id;
};

struct acpm_tmu_sensor {
	const struct acpm_tmu_sensor_group *group;
	struct thermal_zone_device *tzd;
	struct acpm_tmu_priv *priv;
	struct mutex lock; /* protects sensor state */
	bool enabled;
	/* the window the thermal core asked for, before the hard limit */
	int low;
	int high;
	/* protects the hard limit state and its frequency request */
	struct mutex limit_lock;
	struct freq_qos_request qos;
	struct cpufreq_policy *policy;
	unsigned int min_freq;
	ktime_t limited_since;
	struct delayed_work release_work;
	bool limited;
	/* the zone is switched off: no hard limit */
	bool zone_disabled;
};

struct acpm_tmu_priv {
	struct regmap_field *regmap_fields[REG_INTPEND_COUNT];
	struct acpm_handle *handle;
	struct device *dev;
	struct clk *clk;
	unsigned int mbox_chan_id;
	unsigned int num_sensors;
	bool secondary;
	bool poll_only;
	struct notifier_block policy_nb;
	int irq;
	struct acpm_tmu_sensor sensors[] __counted_by(num_sensors);
};

struct acpm_tmu_driver_data {
	const struct reg_field *reg_fields;
	const struct acpm_tmu_sensor_group *sensor_groups;
	unsigned int num_sensor_groups;
	unsigned int mbox_chan_id;
	bool poll_only;
	/*
	 * The TMU that owns the firmware's TMU state, for a TMU that shares
	 * it: the firmware-wide init, suspend and resume messages are the
	 * primary's, and this TMU probes after it and suspends before it.
	 */
	const char *primary;
};

#define ACPM_TMU_SENSOR_GROUP(_mask, _id, _hard_limit)	\
	{						\
		.hard_limit	= _hard_limit,		\
		.mask		= _mask,		\
		.id		= _id,			\
	}

/* The stock Pixel 6 hard limits, of the X1 and A76 clusters. */
static const struct acpm_tmu_hard_limit gs101_cpucl2_hard_limit = {
	.cpu = 6, .hot = 103000, .clear = 98000,
};

static const struct acpm_tmu_hard_limit gs101_cpucl1_hard_limit = {
	.cpu = 4, .hot = 98000, .clear = 93000,
};

static const struct acpm_tmu_sensor_group gs101_sensor_groups[] = {
	ACPM_TMU_SENSOR_GROUP(GS101_CPUCL2_SENSOR_MASK, 0,
			      &gs101_cpucl2_hard_limit),
	ACPM_TMU_SENSOR_GROUP(GS101_CPUCL1_SENSOR_MASK, 1,
			      &gs101_cpucl1_hard_limit),
	ACPM_TMU_SENSOR_GROUP(GS101_CPUCL0_SENSOR_MASK, 2, NULL),
};

static const struct acpm_tmu_sensor_group gs101_sub_sensor_groups[] = {
	ACPM_TMU_SENSOR_GROUP(GS101_G3D_SENSOR_MASK, 3, NULL),
};

static const struct reg_field gs101_reg_fields[REG_INTPEND_COUNT] = {
	[P0_INTPEND] = REG_FIELD(GS101_REG_INTPEND(0), 0, 31),
	[P1_INTPEND] = REG_FIELD(GS101_REG_INTPEND(1), 0, 31),
	[P2_INTPEND] = REG_FIELD(GS101_REG_INTPEND(2), 0, 31),
	[P3_INTPEND] = REG_FIELD(GS101_REG_INTPEND(3), 0, 31),
	[P4_INTPEND] = REG_FIELD(GS101_REG_INTPEND(4), 0, 31),
	[P5_INTPEND] = REG_FIELD(GS101_REG_INTPEND(5), 0, 31),
	[P6_INTPEND] = REG_FIELD(GS101_REG_INTPEND(6), 0, 31),
	[P7_INTPEND] = REG_FIELD(GS101_REG_INTPEND(7), 0, 31),
	[P8_INTPEND] = REG_FIELD(GS101_REG_INTPEND(8), 0, 31),
	[P9_INTPEND] = REG_FIELD(GS101_REG_INTPEND(9), 0, 31),
	[P10_INTPEND] = REG_FIELD(GS101_REG_INTPEND(10), 0, 31),
	[P11_INTPEND] = REG_FIELD(GS101_REG_INTPEND(11), 0, 31),
	[P12_INTPEND] = REG_FIELD(GS101_REG_INTPEND(12), 0, 31),
	[P13_INTPEND] = REG_FIELD(GS101_REG_INTPEND(13), 0, 31),
	[P14_INTPEND] = REG_FIELD(GS101_REG_INTPEND(14), 0, 31),
	[P15_INTPEND] = REG_FIELD(GS101_REG_INTPEND(15), 0, 31),
};

static const struct regmap_config gs101_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.use_relaxed_mmio = true,
	.max_register = GS101_REG_INTPEND(15),
};

static const struct acpm_tmu_driver_data acpm_tmu_gs101 = {
	.reg_fields = gs101_reg_fields,
	.sensor_groups = gs101_sensor_groups,
	.num_sensor_groups = ARRAY_SIZE(gs101_sensor_groups),
	.mbox_chan_id = 9,
};

static const struct acpm_tmu_driver_data acpm_tmu_gs101_sub = {
	.reg_fields = gs101_reg_fields,
	.sensor_groups = gs101_sub_sensor_groups,
	.num_sensor_groups = ARRAY_SIZE(gs101_sub_sensor_groups),
	.mbox_chan_id = 9,
	.primary = "google,gs101-tmu-top",
};

static const struct acpm_tmu_sensor_group gs201_sensor_groups[] = {
	ACPM_TMU_SENSOR_GROUP(0, 0, NULL),
	ACPM_TMU_SENSOR_GROUP(0, 1, NULL),
	ACPM_TMU_SENSOR_GROUP(0, 2, NULL),
	ACPM_TMU_SENSOR_GROUP(0, 3, NULL),
	ACPM_TMU_SENSOR_GROUP(0, 4, NULL),
	ACPM_TMU_SENSOR_GROUP(0, 5, NULL),
	ACPM_TMU_SENSOR_GROUP(0, 6, NULL),
};

static const struct acpm_tmu_driver_data acpm_tmu_gs201 = {
	.sensor_groups = gs201_sensor_groups,
	.num_sensor_groups = ARRAY_SIZE(gs201_sensor_groups),
	.mbox_chan_id = 9,
	.poll_only = true,
};

static int acpm_tmu_op_tz_control(struct acpm_tmu_sensor *sensor, bool on)
{
	struct acpm_tmu_priv *priv = sensor->priv;
	struct acpm_handle *handle = priv->handle;
	const struct acpm_tmu_ops *ops = &handle->ops->tmu;
	int ret;

	ret = ops->tz_control(handle, priv->mbox_chan_id, sensor->group->id,
			      on);
	if (ret)
		return ret;

	sensor->enabled = on;

	return 0;
}

static void acpm_tmu_control_rollback(struct acpm_tmu_priv *priv, int start_idx)
{
	int i;

	for (i = start_idx; i >= 0; i--) {
		struct acpm_tmu_sensor *sensor = &priv->sensors[i];
		int ret;

		if (!sensor->tzd)
			continue;

		mutex_lock(&sensor->lock);
		ret = acpm_tmu_op_tz_control(sensor, false);
		mutex_unlock(&sensor->lock);
		if (ret)
			dev_err(priv->dev, "Rollback: Failed to disable sensor %d: %d\n",
				i, ret);
	}
}

static int acpm_tmu_control(struct acpm_tmu_priv *priv, bool on, bool rollback)
{
	struct device *dev = priv->dev;
	int i, ret, err = 0;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	for (i = 0; i < priv->num_sensors; i++) {
		struct acpm_tmu_sensor *sensor = &priv->sensors[i];

		/* Skip sensors that weren't found in DT */
		if (!sensor->tzd)
			continue;

		mutex_lock(&sensor->lock);
		ret = acpm_tmu_op_tz_control(sensor, on);
		mutex_unlock(&sensor->lock);
		if (ret) {
			if (!err)
				err = ret;

			/* On enable, stop on first error if rollback is requested */
			if (on && rollback) {
				acpm_tmu_control_rollback(priv, i - 1);
				break;
			}
		}
	}

	pm_runtime_put_sync(dev);

	return err;
}

static int acpm_tmu_program_window(struct acpm_tmu_sensor *sensor, int low,
				   int high);

/* Called with sensor->limit_lock held. */
static void acpm_tmu_hard_limit_set(struct acpm_tmu_sensor *sensor,
				    bool limited, int temp)
{
	const struct acpm_tmu_hard_limit *limit = sensor->group->hard_limit;
	struct device *dev = sensor->priv->dev;
	int ret;

	sensor->limited = limited;

	if (sensor->policy) {
		ret = freq_qos_update_request(&sensor->qos, limited ?
					      sensor->min_freq :
					      FREQ_QOS_MAX_DEFAULT_VALUE);
		if (ret < 0)
			dev_err(dev, "CPU%d: failed to update the hard limit: %d\n",
				limit->cpu, ret);
	}

	dev_dbg(dev, "CPU%d: hard limit %s at %d mC\n", limit->cpu,
		limited ? "on" : "off", temp);

	/* Move the interrupt to the other edge of the hard limit. */
	if (sensor->tzd) {
		ret = acpm_tmu_program_window(sensor, sensor->low, sensor->high);
		if (ret)
			dev_err(dev, "CPU%d: failed to move the threshold: %d\n",
				limit->cpu, ret);
	}
}

static void acpm_tmu_hard_limit_check(struct acpm_tmu_sensor *sensor, int temp)
{
	const struct acpm_tmu_hard_limit *limit = sensor->group->hard_limit;
	bool limited;

	if (!limit)
		return;

	guard(mutex)(&sensor->limit_lock);

	if (sensor->zone_disabled)
		return;

	if (sensor->limited)
		limited = temp >= limit->clear;
	else
		limited = temp >= limit->hot;

	if (limited == sensor->limited)
		return;

	if (!limited) {
		s64 left = ACPM_TMU_HARD_LIMIT_HOLD_MS -
			   ktime_ms_delta(ktime_get(), sensor->limited_since);

		/* Too soon: look again once the hold is over. */
		if (left > 0) {
			if (sensor->tzd)
				mod_delayed_work(system_dfl_wq, &sensor->release_work,
						 msecs_to_jiffies(left) + 1);
			return;
		}
	} else {
		sensor->limited_since = ktime_get();
	}

	acpm_tmu_hard_limit_set(sensor, limited, temp);
}

static void acpm_tmu_release_work(struct work_struct *work)
{
	struct acpm_tmu_sensor *sensor =
		container_of(to_delayed_work(work), struct acpm_tmu_sensor,
			     release_work);

	/* Reads the temperature, which lets the hard limit go if it may. */
	thermal_zone_device_update(sensor->tzd, THERMAL_EVENT_UNSPECIFIED);
}

static void acpm_tmu_cancel_release_work(void *data)
{
	struct acpm_tmu_sensor *sensor = data;

	cancel_delayed_work_sync(&sensor->release_work);
}

static const struct acpm_tmu_hard_limit *
acpm_tmu_hard_limit(struct acpm_tmu_sensor *sensor)
{
	/* A sensor without a zone in DT has nothing to limit. */
	return sensor->tzd ? sensor->group->hard_limit : NULL;
}

/* Called with sensor->limit_lock held. */
static void acpm_tmu_hard_limit_attach(struct acpm_tmu_sensor *sensor,
				       struct cpufreq_policy *policy)
{
	struct device *dev = sensor->priv->dev;
	int ret;

	if (sensor->policy)
		return;

	sensor->min_freq = policy->cpuinfo.min_freq;
	ret = freq_qos_add_request(&policy->constraints, &sensor->qos,
				   FREQ_QOS_MAX, sensor->limited ?
				   sensor->min_freq :
				   FREQ_QOS_MAX_DEFAULT_VALUE);
	if (ret < 0) {
		dev_err(dev, "CPU%d: failed to add the hard limit: %d\n",
			sensor->group->hard_limit->cpu, ret);
		return;
	}

	sensor->policy = policy;
}

/* Called with sensor->limit_lock held. */
static void acpm_tmu_hard_limit_detach(struct acpm_tmu_sensor *sensor,
				       struct cpufreq_policy *policy)
{
	if (!sensor->policy || sensor->policy != policy)
		return;

	freq_qos_remove_request(&sensor->qos);
	sensor->policy = NULL;
}

static int acpm_tmu_policy_notifier(struct notifier_block *nb,
				    unsigned long event, void *data)
{
	struct acpm_tmu_priv *priv = container_of(nb, struct acpm_tmu_priv,
						  policy_nb);
	struct cpufreq_policy *policy = data;
	int i;

	for (i = 0; i < priv->num_sensors; i++) {
		struct acpm_tmu_sensor *sensor = &priv->sensors[i];
		const struct acpm_tmu_hard_limit *limit = acpm_tmu_hard_limit(sensor);

		if (!limit || !cpumask_test_cpu(limit->cpu, policy->related_cpus))
			continue;

		guard(mutex)(&sensor->limit_lock);

		if (event == CPUFREQ_CREATE_POLICY)
			acpm_tmu_hard_limit_attach(sensor, policy);
		else if (event == CPUFREQ_REMOVE_POLICY)
			acpm_tmu_hard_limit_detach(sensor, policy);
	}

	return NOTIFY_OK;
}

static void acpm_tmu_hard_limits_exit(void *data)
{
	struct acpm_tmu_priv *priv = data;
	int i;

	/*
	 * Drop the requests while the notifier is still registered: a policy
	 * on its way out is no longer found here, and its remove event then
	 * drops the request instead.
	 */
	for (i = 0; i < priv->num_sensors; i++) {
		struct acpm_tmu_sensor *sensor = &priv->sensors[i];
		const struct acpm_tmu_hard_limit *limit = acpm_tmu_hard_limit(sensor);
		struct cpufreq_policy *policy;

		if (!limit)
			continue;

		policy = cpufreq_cpu_get(limit->cpu);
		if (!policy)
			continue;

		scoped_guard(mutex, &sensor->limit_lock)
			acpm_tmu_hard_limit_detach(sensor, policy);

		cpufreq_cpu_put(policy);
	}

	cpufreq_unregister_notifier(&priv->policy_nb, CPUFREQ_POLICY_NOTIFIER);
}

/*
 * The frequency requests follow the cpufreq policies, which may come and go
 * after this driver: attach to those that exist, and through the notifier to
 * those created later.
 */
static int acpm_tmu_hard_limits_init(struct acpm_tmu_priv *priv)
{
	struct device *dev = priv->dev;
	bool any = false;
	int i, ret;

	for (i = 0; i < priv->num_sensors; i++)
		any |= !!acpm_tmu_hard_limit(&priv->sensors[i]);
	if (!any)
		return 0;

	priv->policy_nb.notifier_call = acpm_tmu_policy_notifier;
	ret = cpufreq_register_notifier(&priv->policy_nb,
					CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return ret;

	for (i = 0; i < priv->num_sensors; i++) {
		struct acpm_tmu_sensor *sensor = &priv->sensors[i];
		const struct acpm_tmu_hard_limit *limit = acpm_tmu_hard_limit(sensor);
		struct cpufreq_policy *policy;

		if (!limit)
			continue;

		policy = cpufreq_cpu_get(limit->cpu);
		if (!policy)
			continue;

		scoped_guard(mutex, &sensor->limit_lock)
			acpm_tmu_hard_limit_attach(sensor, policy);

		cpufreq_cpu_put(policy);
	}

	return devm_add_action_or_reset(dev, acpm_tmu_hard_limits_exit, priv);
}

static int acpm_tmu_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct acpm_tmu_sensor *sensor = thermal_zone_device_priv(tz);
	struct acpm_tmu_priv *priv = sensor->priv;
	struct acpm_handle *handle = priv->handle;
	const struct acpm_tmu_ops *ops = &handle->ops->tmu;
	struct device *dev = priv->dev;
	int acpm_temp = 0, ret;

	/*
	 * Fast path: check locklessly if the sensor is enabled to avoid
	 * expensive runtime PM operations when it is disabled. Any race with
	 * concurrent disabling is caught by the second check under the lock
	 * after PM resume.
	 */
	if (!sensor->enabled)
		return -EAGAIN;

	if (!priv->poll_only) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			return ret;
	}

	scoped_guard(mutex, &sensor->lock) {
		if (!sensor->enabled) {
			ret = -EAGAIN;
		} else {
			ret = ops->read_temp(handle, priv->mbox_chan_id,
					     sensor->group->id, &acpm_temp);
		}
	}

	if (!priv->poll_only)
		pm_runtime_put_autosuspend(dev);

	if (ret)
		return ret;

	*temp = acpm_temp * MILLIDEGREE_PER_DEGREE;

	acpm_tmu_hard_limit_check(sensor, *temp);

	return 0;
}

static int acpm_tmu_update_thresholds(struct acpm_tmu_sensor *sensor,
				      u8 thresholds[2], u8 inten)
{
	struct acpm_tmu_priv *priv = sensor->priv;
	struct acpm_handle *handle = priv->handle;
	const struct acpm_tmu_ops *ops = &handle->ops->tmu;
	unsigned int mbox_chan_id = priv->mbox_chan_id;
	u8 acpm_sensor_id = sensor->group->id;
	u8 levels[8];
	bool was_enabled;
	int ret, restore_ret;

	guard(mutex)(&sensor->lock);

	was_enabled = sensor->enabled;

	if (was_enabled) {
		ret = acpm_tmu_op_tz_control(sensor, false);
		if (ret)
			return ret;
	}

	/*
	 * The firmware takes 8 rising levels; only the first two are used.
	 * Park the others above any reachable temperature: on gs101, the
	 * last level of a CPU sensor written at or below the current
	 * temperature makes the firmware hold every CPU at about 190 MHz
	 * until it is written again, and with that level's interrupt enabled
	 * the SoC resets within seconds. Levels 2-6 written that low did
	 * neither.
	 */
	memset(levels, U8_MAX, sizeof(levels));
	memcpy(levels, thresholds, 2);

	ret = ops->set_threshold(handle, mbox_chan_id, acpm_sensor_id,
				 levels, sizeof(levels));
	if (!ret) {
		ret = ops->set_interrupt_enable(handle, mbox_chan_id,
						acpm_sensor_id, inten);
	}

	if (was_enabled) {
		restore_ret = acpm_tmu_op_tz_control(sensor, true);
		if (restore_ret)
			dev_err(priv->dev, "Failed to restore sensor state: %d\n",
				restore_ret);
		if (!ret)
			ret = restore_ret;
	}

	return ret;
}

static int acpm_tmu_program_window(struct acpm_tmu_sensor *sensor, int low,
				   int high)
{
	const struct acpm_tmu_hard_limit *limit = sensor->group->hard_limit;
	struct acpm_tmu_priv *priv = sensor->priv;
	struct device *dev = priv->dev;
	u8 thresholds[2] = {};
	u8 inten = 0;
	int ret;

	/*
	 * Interrupt at the hard limit's edges too: on the way up at its hot
	 * temperature, and once it holds, on the way down at its clear one.
	 */
	if (limit) {
		if (sensor->limited)
			low = max(low, limit->clear);
		else
			high = min(high, limit->hot);
	}

	/* If a valid lower bound exists, set the threshold and enable its interrupt */
	if (low > -INT_MAX) {
		thresholds[0] = clamp_val(low / MILLIDEGREE_PER_DEGREE, 0, 255);
		inten |= BIT(0);
	}

	/* If a valid upper bound exists, set the threshold and enable its interrupt */
	if (high < INT_MAX) {
		thresholds[1] = clamp_val(high / MILLIDEGREE_PER_DEGREE, 0, 255);
		inten |= BIT(1);
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = acpm_tmu_update_thresholds(sensor, thresholds, inten);

	pm_runtime_put_autosuspend(dev);

	return ret;
}

static int acpm_tmu_set_trips(struct thermal_zone_device *tz, int low, int high)
{
	struct acpm_tmu_sensor *sensor = thermal_zone_device_priv(tz);

	guard(mutex)(&sensor->limit_lock);

	sensor->low = low;
	sensor->high = high;

	return acpm_tmu_program_window(sensor, low, high);
}

/* A zone switched off lets go of its hard limit, and takes none. */
static int acpm_tmu_change_mode(struct thermal_zone_device *tz,
				enum thermal_device_mode mode)
{
	struct acpm_tmu_sensor *sensor = thermal_zone_device_priv(tz);

	guard(mutex)(&sensor->limit_lock);

	sensor->zone_disabled = mode == THERMAL_DEVICE_DISABLED;
	if (sensor->zone_disabled && sensor->limited)
		acpm_tmu_hard_limit_set(sensor, false, 0);

	return 0;
}

static const struct thermal_zone_device_ops acpm_tmu_sensor_ops = {
	.change_mode = acpm_tmu_change_mode,
	.get_temp = acpm_tmu_get_temp,
	.set_trips = acpm_tmu_set_trips,
};

static const struct thermal_zone_device_ops acpm_tmu_poll_sensor_ops = {
	.get_temp = acpm_tmu_get_temp,
};

static int acpm_tmu_has_pending_irq(struct acpm_tmu_sensor *sensor,
				    bool *pending_irq)
{
	struct acpm_tmu_priv *priv = sensor->priv;
	unsigned long mask = sensor->group->mask;
	int i, ret;
	u32 val;

	guard(mutex)(&sensor->lock);

	for_each_set_bit(i, &mask, EXYNOS_TMU_SENSORS_MAX_COUNT) {
		ret = regmap_field_read(priv->regmap_fields[i], &val);
		if (ret)
			return ret;

		if (val) {
			*pending_irq = true;
			break;
		}
	}

	return 0;
}

static irqreturn_t acpm_tmu_thread_fn(int irq, void *id)
{
	struct acpm_tmu_priv *priv = id;
	struct acpm_handle *handle = priv->handle;
	const struct acpm_tmu_ops *ops = &handle->ops->tmu;
	struct device *dev = priv->dev;
	bool handled = false;
	int i, ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "Failed to resume: %d\n", ret);
		return IRQ_NONE;
	}

	for (i = 0; i < priv->num_sensors; i++) {
		struct acpm_tmu_sensor *sensor = &priv->sensors[i];
		bool pending_irq = false;

		if (!sensor->tzd)
			continue;

		ret = acpm_tmu_has_pending_irq(sensor, &pending_irq);
		if (ret || !pending_irq)
			continue;

		handled = true;

		scoped_guard(mutex, &sensor->lock) {
			ret = ops->clear_tz_irq(handle, priv->mbox_chan_id,
						sensor->group->id);
			if (ret)
				dev_err(priv->dev, "Sensor %d: failed to clear IRQ (%d)\n",
					i, ret);
		}

		thermal_zone_device_update(sensor->tzd,
					   THERMAL_EVENT_UNSPECIFIED);
	}

	pm_runtime_put_autosuspend(dev);

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static const struct of_device_id acpm_tmu_match[] = {
	{ .compatible = "google,gs101-tmu-top", .data = &acpm_tmu_gs101 },
	{ .compatible = "google,gs101-tmu-sub", .data = &acpm_tmu_gs101_sub },
	{ .compatible = "google,gs201-acpm-tmu", .data = &acpm_tmu_gs201 },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, acpm_tmu_match);

/* Order this TMU after the one that owns the firmware's TMU state. */
static int acpm_tmu_link_primary(struct device *dev, const char *compatible)
{
	struct platform_device *primary;
	struct device_node *np;
	struct device_link *link;

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np)
		return dev_err_probe(dev, -ENODEV, "No %s TMU\n", compatible);

	primary = of_find_device_by_node(np);
	of_node_put(np);
	if (!primary || !primary->dev.driver) {
		if (primary)
			put_device(&primary->dev);
		return dev_err_probe(dev, -EPROBE_DEFER, "Waiting for %s\n",
				     compatible);
	}

	link = device_link_add(dev, &primary->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	put_device(&primary->dev);
	if (!link)
		return dev_err_probe(dev, -EINVAL, "Failed to link to %s\n",
				     compatible);

	return 0;
}

static int acpm_tmu_probe(struct platform_device *pdev)
{
	const struct acpm_tmu_driver_data *data;
	struct acpm_handle *acpm_handle;
	struct device *dev = &pdev->dev;
	struct acpm_tmu_priv *priv;
	struct regmap *regmap;
	void __iomem *base;
	int i, ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;

	if (data->primary) {
		ret = acpm_tmu_link_primary(dev, data->primary);
		if (ret)
			return ret;
	}

	acpm_handle = devm_acpm_get_by_phandle(dev);
	if ((PTR_ERR(acpm_handle) == -ENODEV || PTR_ERR(acpm_handle) == -ENOENT) &&
	    dev->parent)
		acpm_handle = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(acpm_handle))
		return dev_err_probe(dev, PTR_ERR(acpm_handle),
				     "Failed to get ACPM handle\n");

	priv = devm_kzalloc(dev,
			    struct_size(priv, sensors, data->num_sensor_groups),
			    GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->handle = acpm_handle;
	priv->mbox_chan_id = data->mbox_chan_id;
	priv->num_sensors = data->num_sensor_groups;
	priv->secondary = data->primary;
	priv->poll_only = data->poll_only;

	platform_set_drvdata(pdev, priv);

	if (!priv->poll_only) {
		base = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(base))
			return dev_err_probe(dev, PTR_ERR(base),
					     "Failed to ioremap resource\n");

		regmap = devm_regmap_init_mmio(dev, base, &gs101_regmap_config);
		if (IS_ERR(regmap))
			return dev_err_probe(dev, PTR_ERR(regmap),
					     "Failed to init regmap\n");

		ret = devm_regmap_field_bulk_alloc(dev, regmap,
						   priv->regmap_fields,
						   data->reg_fields,
						   REG_INTPEND_COUNT);
		if (ret)
			return dev_err_probe(dev, ret,
					     "Unable to map syscon registers\n");

		priv->clk = devm_clk_get(dev, NULL);
		if (IS_ERR(priv->clk))
			return dev_err_probe(dev, PTR_ERR(priv->clk),
					     "Failed to get the clock\n");

		priv->irq = platform_get_irq(pdev, 0);
		if (priv->irq < 0)
			return dev_err_probe(dev, priv->irq,
					     "Failed to get irq\n");

		pm_runtime_set_autosuspend_delay(dev, 100);
		pm_runtime_use_autosuspend(dev);

		ret = devm_pm_runtime_enable(dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "Failed to enable runtime PM\n");

		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "Failed to resume device\n");
	}

	if (!priv->secondary) {
		ret = acpm_handle->ops->tmu.init(acpm_handle, priv->mbox_chan_id);
		if (ret) {
			ret = dev_err_probe(dev, ret, "Failed to init TMU\n");
			goto err_pm_put;
		}
	}

	for (i = 0; i < priv->num_sensors; i++) {
		struct acpm_tmu_sensor *sensor = &priv->sensors[i];
		const struct thermal_zone_device_ops *ops = priv->poll_only ?
			&acpm_tmu_poll_sensor_ops : &acpm_tmu_sensor_ops;

		mutex_init(&sensor->lock);
		mutex_init(&sensor->limit_lock);
		sensor->group = &data->sensor_groups[i];
		sensor->priv = priv;
		sensor->low = -INT_MAX;
		sensor->high = INT_MAX;
		INIT_DELAYED_WORK(&sensor->release_work, acpm_tmu_release_work);

		sensor->tzd = devm_thermal_of_zone_register(dev, i, sensor, ops);
		if (IS_ERR(sensor->tzd)) {
			ret = PTR_ERR(sensor->tzd);
			if (ret == -ENODEV) {
				sensor->tzd = NULL;
				dev_dbg(dev, "Sensor %d not used in DT, skipping\n", i);
				continue;
			}

			ret = dev_err_probe(dev, ret, "Failed to register sensor %d\n", i);
			goto err_rollback;
		}

		if (priv->poll_only) {
			sensor->enabled = true;
			thermal_zone_device_update(sensor->tzd,
						   THERMAL_EVENT_UNSPECIFIED);
			continue;
		}

		/* Before the zone goes away: the work updates it. */
		ret = devm_add_action_or_reset(dev, acpm_tmu_cancel_release_work,
					       sensor);
		if (ret)
			goto err_rollback;

		mutex_lock(&sensor->lock);
		ret = acpm_tmu_op_tz_control(sensor, true);
		mutex_unlock(&sensor->lock);
		if (ret) {
			ret = dev_err_probe(dev, ret, "Failed to enable sensor %d\n", i);
			goto err_rollback;
		}

		thermal_zone_device_update(sensor->tzd,
					   THERMAL_EVENT_UNSPECIFIED);

		ret = devm_thermal_add_hwmon_sysfs(dev, sensor->tzd);
		if (ret)
			dev_warn(dev, "Failed to add hwmon sysfs!\n");
	}

	if (priv->poll_only)
		return 0;

	ret = acpm_tmu_hard_limits_init(priv);
	if (ret) {
		ret = dev_err_probe(dev, ret, "Failed to set up the hard limits\n");
		goto err_rollback;
	}

	ret = devm_request_threaded_irq(dev, priv->irq, NULL,
					acpm_tmu_thread_fn, IRQF_ONESHOT,
					dev_name(dev), priv);
	if (ret) {
		ret = dev_err_probe(dev, ret, "Failed to request irq\n");
		goto err_rollback;
	}

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rollback:
	if (!priv->poll_only)
		acpm_tmu_control_rollback(priv, i - 1);
err_pm_put:
	if (!priv->poll_only) {
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_put_sync(dev);
	}
	return ret;
}

static void acpm_tmu_remove(struct platform_device *pdev)
{
	struct acpm_tmu_priv *priv = platform_get_drvdata(pdev);

	if (priv->poll_only)
		return;

	/* Stop IRQ first to prevent race with thread_fn */
	disable_irq(priv->irq);

	/*
	 * Disable autosuspend to force the subsequent pm_runtime_put_sync()
	 * inside acpm_tmu_control() to synchronously suspend the device
	 * immediately, preventing clock leaks when the driver is removed.
	 */
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	acpm_tmu_control(priv, false, false);
}

/* The firmware-wide suspend and resume messages are the primary TMU's. */
static int acpm_tmu_fw_suspend(struct acpm_tmu_priv *priv)
{
	if (priv->secondary)
		return 0;

	return priv->handle->ops->tmu.suspend(priv->handle, priv->mbox_chan_id);
}

static int acpm_tmu_fw_resume(struct acpm_tmu_priv *priv)
{
	if (priv->secondary)
		return 0;

	return priv->handle->ops->tmu.resume(priv->handle, priv->mbox_chan_id);
}

static int acpm_tmu_suspend(struct device *dev)
{
	struct acpm_tmu_priv *priv = dev_get_drvdata(dev);
	int ret, restore_ret;

	if (priv->poll_only)
		return 0;

	ret = acpm_tmu_control(priv, false, false);
	if (ret)
		goto err_restore_sensors;

	/* APB clock not required for this specific msg */
	ret = acpm_tmu_fw_suspend(priv);
	if (ret)
		goto err_restore_sensors;

	ret = pm_runtime_force_suspend(dev);
	if (ret)
		goto err_resume_acpm;

	return 0;

err_resume_acpm:
	restore_ret = acpm_tmu_fw_resume(priv);
	if (restore_ret)
		dev_err(dev, "Failed to resume ACPM after force suspend failure: %d\n",
			restore_ret);

err_restore_sensors:
	restore_ret = acpm_tmu_control(priv, true, false);
	if (restore_ret)
		dev_err(dev, "Failed to re-enable TMU after suspend failure: %d\n",
			restore_ret);

	return ret;
}

static int acpm_tmu_resume(struct device *dev)
{
	struct acpm_tmu_priv *priv = dev_get_drvdata(dev);
	int ret, restore_ret;

	if (priv->poll_only)
		return 0;

	/* APB clock not required for this specific msg */
	ret = acpm_tmu_fw_resume(priv);
	if (ret)
		return ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		goto err_suspend_acpm;

	ret = acpm_tmu_control(priv, true, true);
	if (ret)
		goto err_suspend_pm;

	return 0;

err_suspend_pm:
	restore_ret = pm_runtime_force_suspend(dev);
	if (restore_ret)
		dev_err(dev, "Failed to force suspend during resume rollback: %d\n",
			restore_ret);
err_suspend_acpm:
	restore_ret = acpm_tmu_fw_suspend(priv);
	if (restore_ret)
		dev_err(dev, "Failed to suspend ACPM during resume rollback: %d\n",
			restore_ret);
	return ret;
}

static int acpm_tmu_runtime_suspend(struct device *dev)
{
	struct acpm_tmu_priv *priv = dev_get_drvdata(dev);

	clk_disable_unprepare(priv->clk);

	return 0;
}

static int acpm_tmu_runtime_resume(struct device *dev)
{
	struct acpm_tmu_priv *priv = dev_get_drvdata(dev);

	return clk_prepare_enable(priv->clk);
}

static const struct dev_pm_ops acpm_tmu_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(acpm_tmu_suspend, acpm_tmu_resume)
	RUNTIME_PM_OPS(acpm_tmu_runtime_suspend, acpm_tmu_runtime_resume, NULL)
};

static struct platform_driver acpm_tmu_driver = {
	.driver = {
		.name   = "gs-tmu",
		.pm     = pm_ptr(&acpm_tmu_pm_ops),
		.of_match_table = acpm_tmu_match,
	},
	.probe = acpm_tmu_probe,
	.remove = acpm_tmu_remove,
};
module_platform_driver(acpm_tmu_driver);

MODULE_AUTHOR("Tudor Ambarus <tudor.ambarus@linaro.org>");
MODULE_DESCRIPTION("Samsung Exynos ACPM TMU Driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include "msm_gpu.h"
#include "msm_gpu_trace.h"

#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/math64.h>
#include <linux/units.h>

/*
 * Power Management:
 */

static int msm_devfreq_target(struct device *dev, unsigned long *freq,
		u32 flags)
{
	struct msm_gpu *gpu = dev_to_gpu(dev);
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	struct dev_pm_opp *opp;

	/*
	 * Note that devfreq_recommended_opp() can modify the freq
	 * to something that actually is in the opp table:
	 */
	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	trace_msm_gpu_freq_change(dev_pm_opp_get_freq(opp));

	/*
	 * If the GPU is idle, devfreq is not aware, so just stash
	 * the new target freq (to use when we return to active)
	 */
	if (df->idle_freq) {
		df->idle_freq = *freq;
		dev_pm_opp_put(opp);
		return 0;
	}

	if (gpu->funcs->gpu_set_freq) {
		mutex_lock(&df->lock);
		gpu->funcs->gpu_set_freq(gpu, opp, df->suspended);
		mutex_unlock(&df->lock);
	} else {
		dev_pm_opp_set_rate(dev, *freq);
	}

	dev_pm_opp_put(opp);

	return 0;
}

static unsigned long get_freq(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;

	/*
	 * If the GPU is idle, use the shadow/saved freq to avoid
	 * confusing devfreq (which is unaware that we are switching
	 * to lowest freq until the device is active again)
	 */
	if (df->idle_freq)
		return df->idle_freq;

	if (gpu->funcs->gpu_get_freq)
		return gpu->funcs->gpu_get_freq(gpu);

	return clk_get_rate(gpu->core_clk);
}

static unsigned long msm_devfreq_downstep(struct devfreq *devfreq,
		unsigned long now, unsigned long target)
{
	unsigned int i;

	/* A newly lowered cooling or QoS ceiling takes effect at once. */
	if (now > devfreq->scaling_max_freq ||
	    DIV_ROUND_UP(now, HZ_PER_KHZ) >
	    dev_pm_qos_read_value(devfreq->dev.parent, DEV_PM_QOS_MAX_FREQUENCY))
		return target;

	/* Devfreq built this table from the GPU OPPs in ascending order. */
	for (i = devfreq->max_state; i > 0; i--) {
		unsigned long rate = devfreq->freq_table[i - 1];

		if (rate < now)
			return max(rate, target);
	}

	return target;
}

/*
 * simple_ondemand sends a GPU that was more than upthreshold busy for one
 * polling window straight to its top OPP, and then steps it back down: a
 * game near the threshold swings between its working clock and the top
 * several times a second. A busy GPU rises instead to what the governor's
 * own rule sets at full load, the current clock * 100 / (upthreshold -
 * downdifferential / 2), at least one OPP. A GPU busy for the whole window
 * is already behind: its frames are late, and it still goes to the top at
 * once. A boost (the QoS minimum) is kept.
 */
#define MSM_DEVFREQ_SATURATED	95

/*
 * simple_ondemand sets the clock that would bring the load to (upthreshold
 * - downdifferential / 2) if busy time fell with the clock, and the OPP table
 * rounds it up. With OPPs 10-12 % apart, a GPU 69-80 % busy keeps any OPP it
 * reaches: Endfield held 72 % busy at 670 MHz under one CPU scheduler and at
 * 750 MHz under another, for the same frames: its busy time does not fall
 * with the clock there, and the extra clock buys nothing. So a GPU that
 * stays below the keep band for MSM_DEVFREQ_PROBE_MIN windows tries the OPP
 * below. If the load then crosses upthreshold within
 * MSM_DEVFREQ_PROBE_SETTLE windows, the rise takes it back, and the next try
 * waits twice as long, up to MSM_DEVFREQ_PROBE_MAX windows (3.2 s at 50 ms).
 */
#define MSM_DEVFREQ_PROBE_MIN		4
#define MSM_DEVFREQ_PROBE_MAX		64
#define MSM_DEVFREQ_PROBE_SETTLE	3

static int msm_devfreq_governor_target(struct device *dev, unsigned long *freq,
		u32 flags)
{
	struct msm_gpu *gpu = dev_to_gpu(dev);
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	struct msm_drm_private *priv = gpu->dev->dev_private;
	struct devfreq_simple_ondemand_data *tuning = &priv->gpu_devfreq_config;
	struct devfreq_dev_status *window = &df->devfreq->last_status;
	unsigned long now = get_freq(gpu);
	bool light = df->active_sample && *freq < now &&
		     !(flags & DEVFREQ_FLAG_LEAST_UPPER_BOUND);
	unsigned long cap, boost;
	struct dev_pm_opp *opp;
	bool probed = false;

	/*
	 * A QoS change between polls (msm_devfreq_get_dev_status): keep the
	 * clock the last full window chose, within the QoS bounds. A boost
	 * raises it to its floor and, once it ends, drops back.
	 */
	if (df->repeated_window) {
		unsigned long lo, hi;

		df->repeated_window = false;
		lo = (unsigned long)dev_pm_qos_read_value(dev,
				DEV_PM_QOS_MIN_FREQUENCY) * HZ_PER_KHZ;
		hi = (unsigned long)dev_pm_qos_read_value(dev,
				DEV_PM_QOS_MAX_FREQUENCY) * HZ_PER_KHZ;
		lo = max(lo, df->devfreq->scaling_min_freq);
		hi = min(hi, df->devfreq->scaling_max_freq);
		*freq = min(max(df->governor_freq, lo), hi);
		return msm_devfreq_target(dev, freq, flags);
	}

	if (now && *freq > now && window->total_time &&
	    window->busy_time * 100 < window->total_time * MSM_DEVFREQ_SATURATED) {
		cap = mult_frac(now, 100, tuning->upthreshold -
				tuning->downdifferential / 2);
		cap = max(cap, now + 1);
		opp = dev_pm_opp_find_freq_ceil(dev, &cap);
		if (!IS_ERR(opp)) {
			dev_pm_opp_put(opp);
			boost = (unsigned long)dev_pm_qos_read_value(dev,
					DEV_PM_QOS_MIN_FREQUENCY) * HZ_PER_KHZ;
			*freq = min(*freq, max(cap, boost));
		}
		df->calm = 0;
	} else {
		unsigned long held;

		if (light && !df->was_light) {
			/* Give the next frame one window before a multi-OPP drop. */
			*freq = msm_devfreq_downstep(df->devfreq, now, *freq);
		}

		/* The governor's rate is exact; the OPP table rounds it up. */
		held = *freq;
		opp = dev_pm_opp_find_freq_ceil(dev, &held);
		if (IS_ERR(opp))
			held = now;
		else
			dev_pm_opp_put(opp);

		if (df->active_sample && now && held == now && window->total_time &&
		    (u64)window->busy_time * 100 < (u64)window->total_time *
		    (tuning->upthreshold - tuning->downdifferential)) {
			if (++df->calm >= max(df->probe_wait, MSM_DEVFREQ_PROBE_MIN)) {
				*freq = msm_devfreq_downstep(df->devfreq, now, 0);
				df->calm = 0;
				if (*freq < now)
					probed = true;
			}
		} else {
			df->calm = 0;
		}
	}

	if (probed) {
		df->probe_age = 1;
	} else if (df->probe_age) {
		if (*freq > now) {
			df->probe_wait = min(max(df->probe_wait, MSM_DEVFREQ_PROBE_MIN) * 2,
					     MSM_DEVFREQ_PROBE_MAX);
			df->probe_age = 0;
		} else if (++df->probe_age > MSM_DEVFREQ_PROBE_SETTLE) {
			df->probe_wait = MSM_DEVFREQ_PROBE_MIN;
			df->probe_age = 0;
		}
	}
	df->was_light = light;
	df->active_sample = false;

	/*
	 * A boost floor hides how far below it the governor went: keep the
	 * earlier choice when it was no higher.
	 */
	boost = (unsigned long)dev_pm_qos_read_value(dev,
			DEV_PM_QOS_MIN_FREQUENCY) * HZ_PER_KHZ;
	df->governor_freq = *freq > boost ? *freq :
			    min(df->governor_freq, *freq);

	return msm_devfreq_target(dev, freq, flags);
}

static struct devfreq_dev_profile msm_devfreq_profile;

static int msm_devfreq_get_dev_status(struct device *dev,
		struct devfreq_dev_status *status)
{
	struct msm_gpu *gpu = dev_to_gpu(dev);
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	u64 busy_cycles, busy_time;
	unsigned long sample_rate;
	ktime_t time;
	s64 elapsed;

	mutex_lock(&df->lock);

	status->current_frequency = get_freq(gpu);
	time = ktime_get();
	elapsed = ktime_us_delta(time, df->time);

	/*
	 * A PM QoS change, a deadline boost starting or ending, runs the
	 * governor between polls. Judged on the few milliseconds since the
	 * last sample, a GPU in the middle of a frame looks saturated and goes
	 * to its top OPP, and the next poll sees only the rest of its window:
	 * at 120 Hz with deadline boosts, roadstr's Adreno spent 7-11 % of the
	 * time at its top for work that needs a third of it. Repeat the last
	 * full window and leave the counters running. The QoS bounds still
	 * apply at once.
	 */
	if (!df->suspended && df->window_total &&
	    elapsed < msm_devfreq_profile.polling_ms * USEC_PER_MSEC / 2) {
		status->total_time = df->window_total;
		status->busy_time = df->window_busy;
		df->active_sample = false;
		df->repeated_window = true;
		mutex_unlock(&df->lock);
		return 0;
	}

	status->total_time = elapsed;
	df->time = time;
	df->active_sample = status->total_time && !df->suspended &&
			    !df->idle_freq && READ_ONCE(gpu->active_submits);

	if (df->suspended) {
		mutex_unlock(&df->lock);
		status->busy_time = 0;
		return 0;
	}

	busy_cycles = gpu->funcs->gpu_busy(gpu, &sample_rate);
	busy_time = busy_cycles - df->busy_cycles;
	df->busy_cycles = busy_cycles;

	busy_time *= USEC_PER_SEC;
	busy_time = div64_ul(busy_time, sample_rate);
	if (WARN_ON(busy_time > ~0LU))
		busy_time = ~0LU;

	status->busy_time = busy_time;
	df->window_total = status->total_time;
	df->window_busy = status->busy_time;

	mutex_unlock(&df->lock);

	return 0;
}

static int msm_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	*freq = get_freq(dev_to_gpu(dev));

	return 0;
}

#define MSM_DEVFREQ_POLLING_MS 50

static struct devfreq_dev_profile msm_devfreq_profile = {
	.timer = DEVFREQ_TIMER_DELAYED,
	.polling_ms = MSM_DEVFREQ_POLLING_MS,
	.target = msm_devfreq_governor_target,
	.get_dev_status = msm_devfreq_get_dev_status,
	.get_cur_freq = msm_devfreq_get_cur_freq,
};

static void msm_devfreq_boost_work(struct kthread_work *work);
static void msm_devfreq_idle_work(struct kthread_work *work);

static bool has_devfreq(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	return !!df->devfreq;
}

void msm_devfreq_init(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	struct msm_drm_private *priv = gpu->dev->dev_private;
	int ret;

	/* We need target support to do devfreq */
	if (!gpu->funcs->gpu_busy)
		return;

	/*
	 * Setup default values for simple_ondemand governor tuning.
	 * Upstream throttles up at 50% load for the double-buffer case,
	 * where a client stalled on vblank looks half busy. That holds the
	 * GPU near its top clock whenever it is about half busy: a game at
	 * 60 fps on a Kaanapali Adreno ran at 1.15 GHz and 44% busy where
	 * 584 MHz and 76% busy kept every frame, and the phone drew 1.8 W
	 * more. A frame late for its deadline still raises the clock
	 * (msm_fence_set_deadline), so aim for 75-80% busy instead. At
	 * 80-85% the same game ran at 554 MHz, its rise capped
	 * (msm_devfreq_governor_target), and missed more than twice the
	 * frames: a heavier frame found no room.
	 */
	priv->gpu_devfreq_config.upthreshold = 80;
	priv->gpu_devfreq_config.downdifferential = 5;

	mutex_init(&df->lock);
	df->suspended = true;

	ret = dev_pm_qos_add_request(&gpu->pdev->dev, &df->boost_freq,
				     DEV_PM_QOS_MIN_FREQUENCY, 0);
	if (ret < 0) {
		DRM_DEV_ERROR(&gpu->pdev->dev, "Couldn't initialize QoS\n");
		return;
	}

	msm_devfreq_profile.initial_freq = gpu->fast_rate;
	msm_devfreq_profile.polling_ms = df->polling_ms ?: MSM_DEVFREQ_POLLING_MS;

	/*
	 * Don't set the freq_table or max_state and let devfreq build the table
	 * from OPP
	 * After a deferred probe, these may have be left to non-zero values,
	 * so set them back to zero before creating the devfreq device
	 */
	msm_devfreq_profile.freq_table = NULL;
	msm_devfreq_profile.max_state = 0;

	df->devfreq = devm_devfreq_add_device(&gpu->pdev->dev,
			&msm_devfreq_profile, DEVFREQ_GOV_SIMPLE_ONDEMAND,
			&priv->gpu_devfreq_config);

	if (IS_ERR(df->devfreq)) {
		DRM_DEV_ERROR(&gpu->pdev->dev, "Couldn't initialize GPU devfreq\n");
		dev_pm_qos_remove_request(&df->boost_freq);
		df->devfreq = NULL;
		return;
	}

	devfreq_suspend_device(df->devfreq);

	/*
	 * With opp-microwatt in the GPU's OPP table the cooling device gets an
	 * energy model, which lets the power allocator governor budget it.
	 */
	gpu->cooling = devfreq_cooling_em_register(df->devfreq, NULL);
	if (IS_ERR(gpu->cooling)) {
		DRM_DEV_ERROR(&gpu->pdev->dev,
				"Couldn't register GPU cooling device\n");
		gpu->cooling = NULL;
	}

	msm_hrtimer_work_init(&df->boost_work, gpu->worker, msm_devfreq_boost_work,
			      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	msm_hrtimer_work_init(&df->idle_work, gpu->worker, msm_devfreq_idle_work,
			      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
}

static void cancel_idle_work(struct msm_gpu_devfreq *df)
{
	hrtimer_cancel(&df->idle_work.timer);
	kthread_cancel_work_sync(&df->idle_work.work);
}

static void cancel_boost_work(struct msm_gpu_devfreq *df)
{
	hrtimer_cancel(&df->boost_work.timer);
	kthread_cancel_work_sync(&df->boost_work.work);
}

void msm_devfreq_cleanup(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;

	if (!has_devfreq(gpu))
		return;

	cancel_idle_work(df);
	cancel_boost_work(df);

	devfreq_cooling_unregister(gpu->cooling);
	dev_pm_qos_remove_request(&df->boost_freq);
	devm_devfreq_remove_device(&gpu->pdev->dev, df->devfreq);
	df->devfreq = NULL;
}

void msm_devfreq_resume(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	unsigned long sample_rate;

	if (!has_devfreq(gpu))
		return;

	mutex_lock(&df->lock);
	df->busy_cycles = gpu->funcs->gpu_busy(gpu, &sample_rate);
	df->time = ktime_get();
	df->suspended = false;
	mutex_unlock(&df->lock);

	mutex_lock(&df->devfreq->lock);
	df->was_light = false;
	mutex_unlock(&df->devfreq->lock);

	devfreq_resume_device(df->devfreq);
}

void msm_devfreq_suspend(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;

	if (!has_devfreq(gpu))
		return;

	mutex_lock(&df->lock);
	df->suspended = true;
	mutex_unlock(&df->lock);

	devfreq_suspend_device(df->devfreq);

	cancel_idle_work(df);
	cancel_boost_work(df);
}

static void msm_devfreq_boost_work(struct kthread_work *work)
{
	struct msm_gpu_devfreq *df = container_of(work,
			struct msm_gpu_devfreq, boost_work.work);

	dev_pm_qos_update_request(&df->boost_freq, 0);
}

void msm_devfreq_boost(struct msm_gpu *gpu, unsigned factor)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	uint64_t freq;

	if (!has_devfreq(gpu))
		return;

	freq = get_freq(gpu);
	freq *= factor;

	/*
	 * A nice little trap is that PM QoS operates in terms of KHz,
	 * while devfreq operates in terms of Hz:
	 */
	do_div(freq, HZ_PER_KHZ);

	dev_pm_qos_update_request(&df->boost_freq, freq);

	msm_hrtimer_queue_work(&df->boost_work,
			       ms_to_ktime(msm_devfreq_profile.polling_ms),
			       HRTIMER_MODE_REL);
}

/*
 * A fence still pending 3ms before its deadline: the clock running its work
 * was not enough. Raise the floor one OPP above that clock for a polling
 * window. Doubling it sent a 645 MHz Adreno to its 1150 MHz top whenever a
 * frame ran late, and a boost doubled an already boosted clock. A frame still
 * late one step up raises it again at its own deadline.
 */
void msm_devfreq_boost_step(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	struct dev_pm_opp *opp;
	unsigned long now, freq;

	if (!has_devfreq(gpu))
		return;

	now = get_freq(gpu);
	freq = now + 1;
	opp = dev_pm_opp_find_freq_ceil(&gpu->pdev->dev, &freq);
	if (IS_ERR(opp))
		freq = now;
	else
		dev_pm_opp_put(opp);

	dev_pm_qos_update_request(&df->boost_freq, DIV_ROUND_UP(freq, HZ_PER_KHZ));

	msm_hrtimer_queue_work(&df->boost_work,
			       ms_to_ktime(msm_devfreq_profile.polling_ms),
			       HRTIMER_MODE_REL);
}

void msm_devfreq_active(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;
	unsigned int idle_time;
	unsigned long target_freq;

	if (!has_devfreq(gpu))
		return;

	/*
	 * Cancel any pending transition to idle frequency:
	 */
	cancel_idle_work(df);

	/*
	 * Hold devfreq lock to synchronize with get_dev_status()/
	 * target() callbacks
	 */
	mutex_lock(&df->devfreq->lock);

	target_freq = df->idle_freq;

	idle_time = ktime_to_ms(ktime_sub(ktime_get(), df->idle_time));

	df->idle_freq = 0;

	/*
	 * We could have become active again before the idle work had a
	 * chance to run, in which case the df->idle_freq would have
	 * still been zero.  In this case, no need to change freq.
	 */
	if (target_freq)
		msm_devfreq_target(&gpu->pdev->dev, &target_freq, 0);

	mutex_unlock(&df->devfreq->lock);

	/*
	 * If we've been idle for a significant fraction of a polling
	 * interval, then we won't meet the threshold of busyness for
	 * the governor to ramp up the freq.. so give some boost
	 */
	if (idle_time > msm_devfreq_profile.polling_ms) {
		msm_devfreq_boost(gpu, 2);
	}
}


static void msm_devfreq_idle_work(struct kthread_work *work)
{
	struct msm_gpu_devfreq *df = container_of(work,
			struct msm_gpu_devfreq, idle_work.work);
	struct msm_gpu *gpu = container_of(df, struct msm_gpu, devfreq);
	struct msm_drm_private *priv = gpu->dev->dev_private;
	unsigned long idle_freq, target_freq = 0;

	/*
	 * Hold devfreq lock to synchronize with get_dev_status()/
	 * target() callbacks
	 */
	mutex_lock(&df->devfreq->lock);

	idle_freq = get_freq(gpu);

	if (priv->gpu_clamp_to_idle)
		msm_devfreq_target(&gpu->pdev->dev, &target_freq, 0);

	df->idle_freq = idle_freq;

	mutex_unlock(&df->devfreq->lock);
}

void msm_devfreq_idle(struct msm_gpu *gpu)
{
	struct msm_gpu_devfreq *df = &gpu->devfreq;

	if (!has_devfreq(gpu))
		return;

	df->idle_time = ktime_get();

	msm_hrtimer_queue_work(&df->idle_work, ms_to_ktime(1),
			       HRTIMER_MODE_REL);
}

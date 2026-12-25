/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright 2019 Collabora ltd. */

#ifndef __PANFROST_DEVFREQ_H__
#define __PANFROST_DEVFREQ_H__

#include <linux/devfreq.h>
#include <linux/pm_qos.h>
#include <linux/spinlock.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>

struct devfreq;
struct thermal_cooling_device;

struct panfrost_device;

struct panfrost_devfreq {
	struct devfreq *devfreq;
	struct thermal_cooling_device *cooling;
	struct devfreq_simple_ondemand_data gov_data;
	bool opp_of_table_added;

	unsigned long current_frequency;
	unsigned long fast_rate;

	ktime_t busy_time;
	ktime_t idle_time;
	ktime_t time_last_update;
	int busy_count;
	/*
	 * Protect busy_time, idle_time, time_last_update and busy_count
	 * because these can be updated concurrently between multiple jobs.
	 */
	spinlock_t lock;

	/** @window_busy, @window_total: the last full polling window, in ns */
	unsigned long window_busy, window_total;
	/** @repeated_window: the pending target was given the last window again */
	bool repeated_window;
	/** @governor_freq: the clock the last full window chose, without boosts */
	unsigned long governor_freq;

	/** @boost_freq: floor a late fence raises (panfrost_devfreq_boost_step) */
	struct dev_pm_qos_request boost_freq;
	/** @boost_end: drops @boost_freq one polling window later */
	struct delayed_work boost_end;
};

int panfrost_devfreq_init(struct panfrost_device *pfdev);
void panfrost_devfreq_fini(struct panfrost_device *pfdev);

void panfrost_devfreq_resume(struct panfrost_device *pfdev);
void panfrost_devfreq_suspend(struct panfrost_device *pfdev);

void panfrost_devfreq_record_busy(struct panfrost_devfreq *devfreq);
void panfrost_devfreq_record_idle(struct panfrost_devfreq *devfreq);

void panfrost_devfreq_boost_step(struct panfrost_devfreq *pfdevfreq);

#endif /* __PANFROST_DEVFREQ_H__ */

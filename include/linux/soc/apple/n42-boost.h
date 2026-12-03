/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_APPLE_N42_BOOST_H
#define _LINUX_SOC_APPLE_N42_BOOST_H

#include <linux/ktime.h>

enum n42_thermometer {
	N42_DIE,
	N42_BATTERY,
	N42_PMU,
	N42_SENSOR_COUNT,
};

/* 'until' is a CLOCK_BOOTTIME deadline. Zero invalidates a sample. */
#if IS_ENABLED(CONFIG_ARM_APPLE_S5L_CPUFREQ)
void n42_boost_sample(enum n42_thermometer sensor, int mc, ktime_t until);
int n42_boost_camera_start(void);
void n42_boost_camera_stop(void);
#else
static inline void n42_boost_sample(enum n42_thermometer sensor, int mc, ktime_t until) {}
static inline int n42_boost_camera_start(void) { return 0; }
static inline void n42_boost_camera_stop(void) {}
#endif

#endif

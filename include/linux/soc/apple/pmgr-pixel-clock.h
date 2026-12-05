/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple A9 (S8000/S8003) display pixel clock, moved through the SoC state
 * record. Unsupported tuning: see APPLE_PMGR_PIXEL_CLOCK_TUNING.
 */
#ifndef __LINUX_SOC_APPLE_PMGR_PIXEL_CLOCK_H
#define __LINUX_SOC_APPLE_PMGR_PIXEL_CLOCK_H

#include <linux/errno.h>
#include <linux/kconfig.h>

/* The stock source and at most four others. */
#define APPLE_PMGR_PIXEL_RATES	4

#if IS_ENABLED(CONFIG_APPLE_PMGR_PIXEL_CLOCK_TUNING)
int apple_pmgr_pixel_clock_rates(unsigned long *stock_hz, unsigned long *hz,
				 unsigned int max);
int apple_pmgr_pixel_clock_set(unsigned long hz);
int apple_pmgr_pixel_clock_stock(void);
#else
static inline int apple_pmgr_pixel_clock_rates(unsigned long *stock_hz,
						unsigned long *hz,
						unsigned int max)
{
	return -ENODEV;
}

static inline int apple_pmgr_pixel_clock_set(unsigned long hz)
{
	return -ENODEV;
}

static inline int apple_pmgr_pixel_clock_stock(void)
{
	return -ENODEV;
}
#endif

#endif

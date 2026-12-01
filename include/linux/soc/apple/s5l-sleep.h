/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple 32-bit S5L SoCs: the pieces of a system sleep that live in
 * arch/arm/mach-apple (reset page, PMGR core stop, watchdog), for the PMU
 * driver that requests the sleep.
 */
#ifndef __LINUX_SOC_APPLE_S5L_SLEEP_H
#define __LINUX_SOC_APPLE_S5L_SLEEP_H

#include <linux/errno.h>
#include <linux/types.h>

#define APPLE_S5L_SLEEP_VALID_LEN	16

#if IS_ENABLED(CONFIG_ARCH_APPLE_S5L) && IS_ENABLED(CONFIG_SMP)
bool apple_s5l_idle_ready(void);
int apple_s5l_idle_powerdown(void);
int apple_s5l_sleep_valid(u8 valid[APPLE_S5L_SLEEP_VALID_LEN]);
int apple_s5l_prepare_sleep_reset(phys_addr_t target);
#else
static inline int apple_s5l_sleep_valid(u8 valid[APPLE_S5L_SLEEP_VALID_LEN])
{
	return -ENODEV;
}
static inline int apple_s5l_prepare_sleep_reset(phys_addr_t target)
{
	return -ENODEV;
}
#endif

#if IS_ENABLED(CONFIG_ARCH_APPLE_S5L)
void apple_wdt_rearm(unsigned int secs);
#else
static inline void apple_wdt_rearm(unsigned int secs) { }
#endif

#endif

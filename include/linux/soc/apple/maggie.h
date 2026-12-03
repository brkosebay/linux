/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple Maggie FPGA: what the iPhone 7's Home button driver needs from it
 *
 * The Always-On Processor plays the Home button's click on Maggie. Its
 * button service wants to hear that Maggie is ready (iOS's button driver
 * sends it once Maggie is configured), and plays nothing before its click
 * table names a waveform slot, which only makes sense once the slots hold
 * waveforms. Maggie's driver reports both steps on a notifier chain.
 */
#ifndef _LINUX_SOC_APPLE_MAGGIE_H_
#define _LINUX_SOC_APPLE_MAGGIE_H_

#include <linux/errno.h>
#include <linux/types.h>

struct device_node;
struct notifier_block;

/* Notifier events; the data is the FPGA's struct device */
#define APPLE_MAGGIE_CALIBRATED		1	/* control loop calibrated */
#define APPLE_MAGGIE_WAVEFORMS		2	/* the click's slots hold waveforms */
#define APPLE_MAGGIE_STOPPED		3	/* neither holds any more */

#if IS_ENABLED(CONFIG_SND_SOC_APPLE_MAGGIE)
/*
 * Register @nb with the Maggie FPGA behind @np. The events that already
 * happened are sent to @nb before this returns, in their order. A negative
 * errno from APPLE_MAGGIE_CALIBRATED (notifier_from_errno()) makes Maggie
 * skip the waveforms: the click cannot play then.
 * @nb may be registered before the FPGA's driver binds; -ENODEV if a bound
 * FPGA is not the one behind @np.
 */
int apple_maggie_register_notifier(const struct device_node *np,
				   struct notifier_block *nb);
void apple_maggie_unregister_notifier(const struct device_node *np,
				      struct notifier_block *nb);
#else
static inline int apple_maggie_register_notifier(const struct device_node *np,
						 struct notifier_block *nb)
{
	return -ENODEV;
}

static inline void apple_maggie_unregister_notifier(const struct device_node *np,
						    struct notifier_block *nb)
{
}
#endif

#endif /* _LINUX_SOC_APPLE_MAGGIE_H_ */

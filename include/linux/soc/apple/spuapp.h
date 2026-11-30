/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple AOP "SPUApp" service of the iPhone 7: the AP's handle on the Home
 * button haptics (Maggie's enable and clock, the amplifier descriptions,
 * "Maggie is configured").
 */
#ifndef _LINUX_SOC_APPLE_SPUAPP_H_
#define _LINUX_SOC_APPLE_SPUAPP_H_

#include <linux/types.h>

struct device;
struct device_node;

/*
 * The SPUApp device behind a "apple,spuapp" phandle of @np. Returns
 * ERR_PTR(-EPROBE_DEFER) until the AOP announced the service and the driver
 * bound. Drop the reference with put_device().
 */
struct device *apple_spuapp_get(struct device_node *np);

/* iOS function "mckE": the AOP's count of AP users of Maggie's master clock. */
int apple_spuapp_mclk(struct device *dev, bool on);
/* iOS function "magE": the AOP's count of AP users of Maggie's enable. */
int apple_spuapp_maggie_enable(struct device *dev, bool on);
/*
 * What iOS sends once the AP has loaded and configured Maggie. The AOP's
 * haptics manager plays nothing before.
 */
int apple_spuapp_maggie_ready(struct device *dev);

#endif /* _LINUX_SOC_APPLE_SPUAPP_H_ */

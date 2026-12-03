/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple "Homer", the iPhone 7's Taptic Engine position sensor controller
 */
#ifndef _LINUX_SOC_APPLE_HOMER_H_
#define _LINUX_SOC_APPLE_HOMER_H_

#include <linux/types.h>

struct device_node;

#if IS_ENABLED(CONFIG_APPLE_HOMER)
bool apple_homer_running(const struct device_node *np);
#else
static inline bool apple_homer_running(const struct device_node *np)
{
	return false;
}
#endif

#endif /* _LINUX_SOC_APPLE_HOMER_H_ */

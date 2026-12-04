/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Announced power cycle of an Apple Mesa (Touch ID) sensor whose supplies
 * belong to another driver.
 *
 * On the iPhone 7 the AOP reads the sensor for the Home button and has to be
 * told before the supplies go off and after they are back. The driver of the
 * AOP's Mesa service owns the supplies and registers the cycle here under
 * its device tree node; the sensor driver names that node with
 * "apple,aop-mesa" and asks for the cycle in place of switching supplies.
 *
 * The owner may also give a ready callback. It sleeps until a cycle that a
 * session follows can be asked for, and returns 0 then or a negative error
 * (-ERESTARTSYS for a signal). The sensor driver calls it once before a
 * session, before anything else is started for it.
 */
#ifndef _LINUX_APPLE_MESA_RESET_H
#define _LINUX_APPLE_MESA_RESET_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct device_node;

#if IS_ENABLED(CONFIG_APPLE_MESA_A9)
int apple_mesa_reset_register(struct device_node *np,
			      int (*reset)(void *priv),
			      int (*ready)(void *priv), void *priv);
void apple_mesa_reset_unregister(struct device_node *np);
#else
static inline int apple_mesa_reset_register(struct device_node *np,
					    int (*reset)(void *priv),
					    int (*ready)(void *priv),
					    void *priv)
{
	return -ENODEV;
}

static inline void apple_mesa_reset_unregister(struct device_node *np)
{
}
#endif

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_APPLE_S5L_IDLE_H
#define __LINUX_SOC_APPLE_S5L_IDLE_H

#include <linux/init.h>
#include <linux/types.h>

int apple_s5l_idle_powerdown(void);
bool __init apple_s5l_idle_ready(void);

#endif

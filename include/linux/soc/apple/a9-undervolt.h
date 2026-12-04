/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_APPLE_A9_UNDERVOLT_H
#define _LINUX_SOC_APPLE_A9_UNDERVOLT_H

#include <linux/kernel.h>
#include <linux/moduleparam.h>

#define A9_DAC_STEP_UV	3125
#define A9_UV_LIMIT	100000

static int a9_set_uv_offset(const char *val, const struct kernel_param *kp)
{
	int offset, ret;

	ret = kstrtoint(val, 0, &offset);
	if (ret)
		return ret;
	if (offset > 0 || offset < -A9_UV_LIMIT)
		return -ERANGE;

	offset = -DIV_ROUND_CLOSEST(-offset, A9_DAC_STEP_UV) * A9_DAC_STEP_UV;
	WRITE_ONCE(*(int *)kp->arg, offset);
	return 0;
}

static const struct kernel_param_ops a9_uv_offset_ops = {
	.set = a9_set_uv_offset,
	.get = param_get_int,
};

#endif

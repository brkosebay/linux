/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_APPLE_A9_UNDERVOLT_H
#define _LINUX_SOC_APPLE_A9_UNDERVOLT_H

#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/panic.h>

#define A9_DAC_STEP_UV	3125
#define A9_UV_LIMIT	250000

struct a9_tuning_thermal {
	const char *sensor;
	const char *zones[3];
	int resume_mc, cap_mc, stop_mc;
};

static const struct a9_tuning_thermal j71t_tuning_thermal = {
	.sensor = "apple,s8003-thermal",
	.zones = { "soc0-thermal", "soc1-thermal", "tcc2-thermal" },
	.resume_mc = 85000,
	.cap_mc = 90000,
	.stop_mc = 105000,
};

static int a9_set_uv_offset(const char *val, const struct kernel_param *kp)
{
	int offset, ret;

	ret = kstrtoint(val, 0, &offset);
	if (ret)
		return ret;
	if (offset > 0 || offset < -A9_UV_LIMIT)
		return -ERANGE;

	offset = -DIV_ROUND_CLOSEST(-offset, A9_DAC_STEP_UV) * A9_DAC_STEP_UV;
	if (offset) {
		pr_warn("%s=%d uV: EXPERIMENTAL undervolt, unsupported, may damage hardware or corrupt data, use at your own risk\n",
			kp->name, offset);
		add_taint(TAINT_USER, LOCKDEP_STILL_OK);
	}
	WRITE_ONCE(*(int *)kp->arg, offset);
	return 0;
}

static const struct kernel_param_ops a9_uv_offset_ops = {
	.set = a9_set_uv_offset,
	.get = param_get_int,
};

static int a9_set_oc_mhz(const char *val, const struct kernel_param *kp)
{
	unsigned int mhz;
	int ret = kstrtouint(val, 0, &mhz);

	if (ret)
		return ret;
	if (mhz) {
		pr_warn("%s=%u MHz: EXPERIMENTAL overclock, unsupported, may damage hardware or corrupt data, use at your own risk\n",
			kp->name, mhz);
		add_taint(TAINT_USER, LOCKDEP_STILL_OK);
	}
	*(unsigned int *)kp->arg = mhz;
	return 0;
}

static const struct kernel_param_ops a9_oc_mhz_ops = {
	.set = a9_set_oc_mhz,
	.get = param_get_uint,
};

#endif

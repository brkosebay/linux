/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_APPLE_A9_UNDERVOLT_H
#define _LINUX_SOC_APPLE_A9_UNDERVOLT_H

#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/panic.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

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

static const struct a9_tuning_thermal d101_tuning_thermal = {
	.sensor = "apple,t8010-thermal",
	.resume_mc = 85000,
	.cap_mc = 90000,
	.stop_mc = 105000,
};

/* Resolve SOC0 and the two CPU channels by provider and channel number.
 * Keep names, not thermal-zone pointers, across sensor driver unbind.
 */
static inline int d101_boost_zones(struct platform_device *sensor,
				   char names[3][THERMAL_NAME_LENGTH])
{
	static const u32 channels[] = { 0, 3, 4 };
	struct device_node *zones __free(device_node) = of_find_node_by_path("/thermal-zones");
	unsigned int found = 0;

	if (!zones || !device_trylock(&sensor->dev))
		return -ENODEV;

	if (sensor->dev.driver) {
		for_each_available_child_of_node_scoped(zones, zone) {
			struct of_phandle_args args;
			unsigned int i;

			if (of_parse_phandle_with_args(zone, "thermal-sensors",
						       "#thermal-sensor-cells", 0, &args))
				continue;
			if (args.np != sensor->dev.of_node || args.args_count != 1) {
				of_node_put(args.np);
				continue;
			}
			of_node_put(args.np);
			if (IS_ERR(thermal_zone_get_zone_by_name(zone->name))) {
				found = 0;
				break;
			}
			for (i = 0; i < ARRAY_SIZE(channels); i++) {
				if (args.args[0] == channels[i] &&
				    strscpy(names[i], zone->name, THERMAL_NAME_LENGTH) >= 0)
					found |= BIT(i);
			}
		}
	}
	device_unlock(&sensor->dev);
	return found == GENMASK(2, 0) ? 0 : -ENODEV;
}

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

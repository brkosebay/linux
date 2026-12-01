// SPDX-License-Identifier: GPL-2.0-only
/* CPU0 retains its state in WFI. On CPU1, WFI can restart the core. */
#include <linux/cpuidle.h>
#include <linux/init.h>
#include <linux/ktime.h>
#include <linux/of.h>
#include <linux/sched.h>
#include <linux/soc/apple/s5l-sleep.h>

#include <asm/cpuidle.h>
#include <asm/smp_plat.h>

static int __cpuidle swift_poll(struct cpuidle_device *dev,
				struct cpuidle_driver *drv, int index)
{
	ktime_t end = ktime_add_us(ktime_get(), 50);

	dev->poll_time_limit = false;
	raw_local_irq_enable();
	while (!need_resched()) {
		if (ktime_compare(ktime_get(), end) >= 0) {
			dev->poll_time_limit = true;
			break;
		}
		cpu_relax();
	}
	raw_local_irq_disable();
	return index;
}

static int __cpuidle swift_powerdown(struct cpuidle_device *dev,
				     struct cpuidle_driver *drv, int index)
{
	int ret = apple_s5l_idle_powerdown();

	return ret ? ret : index;
}

static struct cpuidle_driver swift_primary = {
	.name = "apple-swift-primary",
	.states[0] = ARM_CPUIDLE_WFI_STATE,
	.state_count = 1,
};

static struct cpuidle_driver swift_secondary = {
	.name = "apple-swift-secondary",
	.states[0] = {
		.name = "POLL",
		.desc = "Poll with L1 retained",
		.flags = CPUIDLE_FLAG_POLLING,
		.enter = swift_poll,
	},
	.states[1] = {
		.name = "Power-down",
		.desc = "Save context and power down",
		.enter = swift_powerdown,
		.exit_latency_ns = 110500,
		.target_residency = 1000,
	},
	.state_count = 2,
};

static int __init swift_cpuidle_init(void)
{
	int ret;

	if (!of_machine_is_compatible("apple,n42ap") || !apple_s5l_idle_ready() ||
	    !cpu_possible(1) || cpu_logical_map(0) != 0 || cpu_logical_map(1) != 1)
		return -ENODEV;

	swift_primary.cpumask = (struct cpumask *)cpumask_of(0);
	swift_secondary.cpumask = (struct cpumask *)cpumask_of(1);
	ret = cpuidle_register(&swift_primary, NULL);
	if (ret)
		return ret;
	ret = cpuidle_register(&swift_secondary, NULL);
	if (ret)
		cpuidle_unregister(&swift_primary);
	return ret;
}
device_initcall(swift_cpuidle_init);

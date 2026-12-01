// SPDX-License-Identifier: GPL-2.0-only
/* CPU performance domain shared by the Apple A6 Swift cores. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/hrtimer.h>
#include <linux/spinlock.h>
#include <linux/soc/apple/n42-boost.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define PMGR_PLL(slot)		(0x1400 + (slot) * 0x20)
#define PMGR_PERF_CTL		0x1700
#define PERF_BUSY		BIT(31)
#define PERF_CPU_REQUEST	BIT(25)
#define PERF_CPU_A		GENMASK(14, 12)
#define PERF_CPU_B		GENMASK(18, 16)
#define PERF_CPU_C		GENMASK(22, 20)
#define PERF_CPU_FIELDS		(PERF_CPU_A | PERF_CPU_B | PERF_CPU_C)
#define AMC_FIRST		0x20c
#define AMC_SECOND		0x438

#define BOOT_SLOT		2
#define NOMINAL_SLOT		4
#define BOOST_SLOT		5
#define PD0_FIELDS		GENMASK(11, 0)
#define PD0_VOTE		0x222
#define GRANT_US		4000
#define RELAX_US		12000
/* Software polling bound. The transition latency has not been measured. */
#define IDLE_RETRIES		1000
#define TIMING_SAMPLES		100

static unsigned int max_slot = BOOST_SLOT;
module_param(max_slot, uint, 0444);
MODULE_PARM_DESC(max_slot, "Highest CPU slot to expose at boot (2-5)");

struct s5l_cpufreq {
	struct cpufreq_driver driver;
	struct regmap *pmgr;
	void __iomem *amc;
	u32 low[2], high[2];
	u32 boot_fields;
	unsigned int last_slot;
	bool uncertain;
	unsigned int timed_switches;
	u64 switch_ns;
	struct delayed_work readback;
	struct hrtimer timer;
	struct work_struct update;
	void __iomem *chipid;
	bool qualified, voted, boost_possible, suspended, admin, ready;
	bool was_allowed;
	ktime_t grant_end, relax_end, period_end, budget;
	u64 grants;
	cpumask_t cpus;
	unsigned int khz[BOOST_SLOT + 1];
	struct cpufreq_frequency_table *table;
};

/* PMGR and AMC are clocked MMIO. The IRQ-safe lock serializes the shared
 * selector, including the grant timer, provider withdrawal and camera start.
 */
static DEFINE_SPINLOCK(s5l_lock);
static struct s5l_cpufreq *controller;
static struct {
	ktime_t until;
	bool hot;
} sensors[N42_SENSOR_COUNT];
static unsigned int cameras;

static const char *s5l_reason(struct s5l_cpufreq *s, ktime_t now)
{
	if (!s->qualified)
		return "firmware-or-slot-limit";
	if (!s->ready)
		return "initializing";
	if (s->suspended)
		return "suspended";
	if (s->uncertain || (s->boost_possible && !s->grant_end))
		return "selector-unconfirmed";
	if (!s->admin)
		return "boost-disabled";
	if (cameras)
		return "camera-streaming";
	if (sensors[N42_DIE].until <= now)
		return "die-invalid-or-stale";
	if (sensors[N42_DIE].hot)
		return "die-hot";
	if (sensors[N42_BATTERY].until <= now)
		return "battery-invalid-or-stale";
	if (sensors[N42_BATTERY].hot)
		return "battery-hot";
	if (sensors[N42_PMU].until <= now)
		return "pmu-invalid-or-stale";
	if (hrtimer_resolution > NSEC_PER_USEC)
		return "timer-resolution";
	if (s->relax_end > now)
		return "relax";
	if (!s->grant_end && s->period_end > now && !s->budget)
		return "budget-exhausted";
	return NULL;
}

static unsigned int s5l_fields(unsigned int slot)
{
	return FIELD_PREP(PERF_CPU_A, slot) | FIELD_PREP(PERF_CPU_B, slot) |
	       FIELD_PREP(PERF_CPU_C, slot);
}

static int s5l_wait_idle(struct s5l_cpufreq *s, unsigned int *ctl)
{
	unsigned int first, i;
	int ret;

	for (i = 0; i <= IDLE_RETRIES; i++) {
		ret = regmap_read(s->pmgr, PMGR_PERF_CTL, &first);
		if (ret)
			return ret;
		ret = regmap_read(s->pmgr, PMGR_PERF_CTL, ctl);
		if (ret)
			return ret;
		if (!((first | *ctl) & PERF_BUSY))
			return 0;
		if (i < IDLE_RETRIES)
			udelay(1);
	}
	return -ETIMEDOUT;
}

static void s5l_set_amc(struct s5l_cpufreq *s, unsigned int slot)
{
	const u32 *pair = slot == BOOT_SLOT ? s->low : s->high;

	writel(pair[0], s->amc + AMC_FIRST);
	writel(pair[1], s->amc + AMC_SECOND);
}

/* Never send another command while a previous command's outcome is unknown. */
static int s5l_read_slot(struct s5l_cpufreq *s, unsigned int *slot)
{
	unsigned int ctl, fields;
	int ret;

	ret = s5l_wait_idle(s, &ctl);
	if (ret)
		return ret;

	*slot = FIELD_GET(PERF_CPU_C, ctl);
	if (*slot > BOOST_SLOT || !s->khz[*slot])
		return -EIO;
	if (s->uncertain) {
		fields = ctl & PERF_CPU_FIELDS;
		if (fields != s5l_fields(*slot) && fields != s->boot_fields)
			return -EIO;
		/* A lost fabric vote rules out more boost. A confirmed CPU
		 * selector still lets us take it back to a nominal slot.
		 */
		if (s->voted && (ctl & PD0_FIELDS) != PD0_VOTE) {
			s->qualified = false;
			s->voted = false;
		}
		s5l_set_amc(s, *slot);
		s->last_slot = *slot;
		s->uncertain = false;
	}
	return 0;
}

static unsigned int s5l_get(unsigned int cpu)
{
	struct s5l_cpufreq *s = cpufreq_get_driver_data();
	unsigned int slot;
	int ret;

	guard(spinlock_irqsave)(&s5l_lock);
	ret = s5l_read_slot(s, &slot);
	return ret ? 0 : s->khz[slot];
}

/* PMGR is a fast-I/O MMIO syscon. The caller serializes the whole
 * transaction, including recovery of the previous selector.
 */
static int s5l_switch_slot(struct s5l_cpufreq *s, unsigned int slot)
{
	unsigned int fields = s5l_fields(slot), ctl;
	int ret;

	if (s->uncertain) {
		unsigned int actual;

		ret = s5l_read_slot(s, &actual);
		if (ret)
			return ret;
	}

	s5l_set_amc(s, slot);
	ret = s5l_wait_idle(s, &ctl);
	if (ret) {
		/* No command issued: restore the settings for the old slot. */
		s5l_set_amc(s, s->last_slot);
		goto fault;
	}
	if (slot == BOOST_SLOT) {
		ktime_t now = ktime_get_boottime();

		if ((ctl & PD0_FIELDS) != PD0_VOTE)
			goto fabric_fault;
		if (s5l_reason(s, now) || s->grant_end <= now) {
			s5l_set_amc(s, s->last_slot);
			return -EAGAIN;
		}
	}
	ret = regmap_write_bits(s->pmgr, PMGR_PERF_CTL,
				PERF_CPU_REQUEST | PERF_CPU_FIELDS,
				PERF_CPU_REQUEST | fields);
	if (ret)
		goto fault;
	ret = s5l_wait_idle(s, &ctl);
	if (!ret && ((ctl & PERF_CPU_FIELDS) != fields ||
		     (s->voted && (ctl & PD0_FIELDS) != PD0_VOTE)))
		ret = -EIO;
	if (ret)
		goto fault;

	s->last_slot = slot;
	return 0;

fabric_fault:
	ret = -EIO;
fault:
	/* A timed-out command can still land. Do not write a rollback. */
	s->uncertain = true;
	return ret;
}

/* LLB 0x1001409c/0x10014020, followed by its DAC encoder 0x1000ae9c. */
static bool s5l_stock_rows(struct s5l_cpufreq *s)
{
	static const u32 fabric[] = { 0x21444402, 0x02012101, 0x21426061, 0x41010121 };
	static const u32 mask[] = { 0x7f7f7f7f, 0x7f7f7f7f, 0x7f7f0000, 0x7f7f7f7f };
	unsigned int cpu_mv = 1145, fabric_mv = 1000, base, fuse, val, nominal;
	unsigned int i, cpu_code, fabric_code;

	if (!s->chipid)
		return false;
	fuse = readl(s->chipid + 0x44);
	if (fuse >> 29) {
		base = 25 * (1 + (readl(s->chipid + 0x40) & 31));
		cpu_mv = base + 5 * ((fuse >> 8) & 127);
		fabric_mv = base + 5 * (readl(s->chipid + 4) & 127);
	}
	if (cpu_mv < 600 || fabric_mv < 600)
		return false;
	cpu_code = (1000 * cpu_mv - 596876) / 3125;
	fabric_code = (1000 * fabric_mv - 596876) / 3125;
	if (cpu_code > 255 || fabric_code > 255)
		return false;
	if (regmap_read(s->pmgr, 0x6004, &val) || (val & 0xfffff0ff) != 0x54325032)
		return false;
	for (i = 0; i < ARRAY_SIZE(fabric); i++)
		if (regmap_read(s->pmgr, 0x440 + 4 * i, &val) ||
		    ((val ^ fabric[i]) & mask[i]))
			return false;
	return !regmap_read(s->pmgr, 0x450, &val) && (val & 0x1ff) == fabric_code &&
	       !regmap_read(s->pmgr, PMGR_PLL(BOOST_SLOT), &val) && val == 0x00d40000 &&
	       !regmap_read(s->pmgr, PMGR_PLL(BOOST_SLOT) + 4, &val) &&
	       val == (BIT(18) | cpu_code) &&
	       !regmap_read(s->pmgr, PMGR_PLL(NOMINAL_SLOT) + 8, &nominal) &&
	       !regmap_read(s->pmgr, PMGR_PLL(BOOST_SLOT) + 8, &val) &&
	       val == nominal && (val & 0xffffff) == 0xa140;
}

static int s5l_vote_fabric(struct s5l_cpufreq *s)
{
	unsigned int ctl;
	int ret;

	ret = s5l_wait_idle(s, &ctl);
	if (ret)
		goto fault;
	if (s->voted && (ctl & PD0_FIELDS) == PD0_VOTE)
		return 0;
	ret = regmap_write_bits(s->pmgr, PMGR_PERF_CTL, BIT(24) | PD0_FIELDS,
				BIT(24) | PD0_VOTE);
	if (ret)
		goto fault;
	ret = s5l_wait_idle(s, &ctl);
	if (!ret && (ctl & PD0_FIELDS) == PD0_VOTE) {
		s->voted = true;
		return 0;
	}
fault:
	s->uncertain = true;
	return ret ?: -EIO;
}

static void s5l_end_grant(struct s5l_cpufreq *s)
{
	s->boost_possible = false;
	s->grant_end = 0;
	s->relax_end = ktime_add_us(ktime_get_boottime(), RELAX_US);
	/* There is no shared PD0 arbiter. Leave the verified F2 vote in place. */
}

static int s5l_recheck(struct s5l_cpufreq *s)
{
	ktime_t now = ktime_get_boottime(), next = KTIME_MAX;
	bool allowed = !s5l_reason(s, now);
	int i, ret = 0;

	if (s->boost_possible && (!allowed || s->grant_end <= now)) {
		s->grant_end = 0;
		ret = s5l_switch_slot(s, NOMINAL_SLOT);
		if (!ret)
			s5l_end_grant(s);
		else
			mod_delayed_work(system_wq, &s->readback, 1);
		allowed = false;
	}
	if (s->grant_end > now)
		next = s->grant_end;
	if (s->relax_end > now)
		next = min(next, s->relax_end);
	if (!s->budget && s->period_end > now)
		next = min(next, s->period_end);
	if (allowed)
		for (i = 0; i < N42_SENSOR_COUNT; i++)
			next = min(next, sensors[i].until);
	if (next != KTIME_MAX)
		hrtimer_start(&s->timer, next, HRTIMER_MODE_ABS);
	if (s->ready && allowed != s->was_allowed) {
		s->was_allowed = allowed;
		schedule_work(&s->update);
	}
	return ret;
}

static enum hrtimer_restart s5l_timer(struct hrtimer *timer)
{
	struct s5l_cpufreq *s = container_of(timer, struct s5l_cpufreq, timer);

	guard(spinlock_irqsave)(&s5l_lock);
	s5l_recheck(s);
	return HRTIMER_NORESTART;
}

static void s5l_update(struct work_struct *work)
{
	struct s5l_cpufreq *s = container_of(work, struct s5l_cpufreq, update);
	unsigned int cpu = cpumask_any_and(&s->cpus, cpu_online_mask);

	if (cpu < nr_cpu_ids)
		cpufreq_update_policy(cpu);
}

static void s5l_readback(struct work_struct *work)
{
	struct s5l_cpufreq *s = container_of(to_delayed_work(work), struct s5l_cpufreq, readback);
	unsigned int actual;

	guard(spinlock_irqsave)(&s5l_lock);
	if (s5l_read_slot(s, &actual)) {
		mod_delayed_work(system_wq, &s->readback, 1);
		return;
	}
	if (actual == BOOST_SLOT && !s->grant_end)
		s->boost_possible = true;
	s5l_recheck(s);
	if (s->ready && !s->uncertain)
		schedule_work(&s->update);
}

void n42_boost_sample(enum n42_thermometer id, int mc, ktime_t until)
{
	guard(spinlock_irqsave)(&s5l_lock);
	sensors[id].until = until;
	if (until && id == N42_DIE)
		sensors[id].hot = mc >= (sensors[id].hot ? 72000 : 75000);
	if (until && id == N42_BATTERY)
		sensors[id].hot = mc >= (sensors[id].hot ? 42000 : 45000);
	if (controller)
		s5l_recheck(controller);
}
EXPORT_SYMBOL_GPL(n42_boost_sample);

int n42_boost_camera_start(void)
{
	int ret;

	guard(spinlock_irqsave)(&s5l_lock);
	cameras++;
	ret = controller ? s5l_recheck(controller) : 0;
	if (ret)
		cameras--;
	return ret;
}
EXPORT_SYMBOL_GPL(n42_boost_camera_start);

void n42_boost_camera_stop(void)
{
	guard(spinlock_irqsave)(&s5l_lock);
	if (WARN_ON_ONCE(!cameras))
		return;
	cameras--;
	if (controller)
		s5l_recheck(controller);
}
EXPORT_SYMBOL_GPL(n42_boost_camera_stop);

static int s5l_grant(struct s5l_cpufreq *s)
{
	ktime_t now = ktime_get_boottime(), duration;
	int ret;

	if (s5l_reason(s, now))
		return -EAGAIN;
	if (s->grant_end)
		return now < s->grant_end ? 0 : -EAGAIN;
	ret = s5l_vote_fabric(s);
	if (ret)
		return ret;
	now = ktime_get_boottime();
	if (s5l_reason(s, now))
		return -EAGAIN;
	if (s->period_end <= now) {
		s->period_end = ktime_add_ns(now, NSEC_PER_SEC);
		s->budget = NSEC_PER_SEC;
	}
	duration = min3(s->budget, s->period_end - now, (ktime_t)GRANT_US * NSEC_PER_USEC);
	s->grant_end = now + duration;
	s->budget -= duration;
	s->boost_possible = true;
	ret = s5l_switch_slot(s, BOOST_SLOT);
	if (ret)
		s->grant_end = 0;
	else
		s->grants++;
	return ret;
}

static int s5l_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	struct s5l_cpufreq *s = policy->driver_data;
	unsigned int slot = s->table[index].driver_data;
	bool sample;
	u64 start = 0;
	int ret;

	guard(spinlock_irqsave)(&s5l_lock);
	sample = s->timed_switches < TIMING_SAMPLES && slot != s->last_slot;
	if (sample)
		start = ktime_get_ns();
	ret = slot == BOOST_SLOT ? s5l_grant(s) : s5l_switch_slot(s, slot);
	if (!ret && slot < BOOST_SLOT && s->boost_possible)
		s5l_end_grant(s);
	if (!ret)
		ret = s5l_recheck(s);
	if (ret && s->boost_possible) {
		s->grant_end = 0;
		s5l_recheck(s);
	}
	if (ret == -EAGAIN) {
		s5l_recheck(s);
		return ret;
	}
	if (ret) {
		schedule_delayed_work(&s->readback, 1);
		pr_err_ratelimited("apple-s5l-cpufreq: request for slot %u failed (%d), awaiting idle selector\n",
				   slot, ret);
	} else if (sample) {
		s->switch_ns += ktime_get_ns() - start;
		if (++s->timed_switches == TIMING_SAMPLES)
			pr_info("apple-s5l-cpufreq: %u switches averaged %llu ns\n",
				TIMING_SAMPLES, div_u64(s->switch_ns, TIMING_SAMPLES));
	}
	return ret;
}

static int s5l_policy_init(struct cpufreq_policy *policy)
{
	struct s5l_cpufreq *s = cpufreq_get_driver_data();

	if (!cpumask_test_cpu(policy->cpu, &s->cpus))
		return -ENODEV;

	cpumask_copy(policy->cpus, &s->cpus);
	policy->driver_data = s;
	policy->freq_table = s->table;
	policy->dvfs_possible_from_any_cpu = true;
	policy->cpuinfo.transition_latency = CPUFREQ_ETERNAL;
	/* Use the core's normal governor interval for an unmeasured latency. */
	policy->transition_delay_us = USEC_PER_MSEC;
	return 0;
}

static int s5l_verify(struct cpufreq_policy_data *policy)
{
	struct s5l_cpufreq *s = cpufreq_get_driver_data();
	int ret = cpufreq_generic_frequency_table_verify(policy);

	guard(spinlock_irqsave)(&s5l_lock);
	if (s5l_reason(s, ktime_get_boottime()))
		cpufreq_verify_within_limits(policy, 0, 1104000);
	return ret;
}

static int s5l_set_boost(struct cpufreq_policy *policy, int state)
{
	struct s5l_cpufreq *s = policy->driver_data;

	guard(spinlock_irqsave)(&s5l_lock);
	s->admin = state;
	return s5l_recheck(s);
}

static int s5l_suspend(struct cpufreq_policy *policy)
{
	struct s5l_cpufreq *s = policy->driver_data;

	guard(spinlock_irqsave)(&s5l_lock);
	s->suspended = true;
	return s5l_recheck(s);
}

static int s5l_resume(struct cpufreq_policy *policy)
{
	struct s5l_cpufreq *s = policy->driver_data;
	int i;

	guard(spinlock_irqsave)(&s5l_lock);
	for (i = 0; i < N42_SENSOR_COUNT; i++)
		sensors[i].until = 0;
	s->qualified = s->khz[BOOST_SLOT] && max_slot == BOOST_SLOT && s5l_stock_rows(s);
	s->voted = false;
	if (s->khz[BOOST_SLOT]) {
		unsigned int actual;

		s->uncertain = true;
		if (s5l_read_slot(s, &actual) || actual == BOOST_SLOT) {
			s->boost_possible = true;
			s->grant_end = 0;
		}
	}
	s->suspended = false;
	s5l_recheck(s);
	return 0;
}

static struct freq_attr *s5l_boost_attrs[] = {
	&cpufreq_freq_attr_scaling_available_freqs,
	&cpufreq_freq_attr_scaling_boost_freqs,
	NULL
};

static const struct cpufreq_driver s5l_driver = {
	.name = "apple-s5l",
	.flags = CPUFREQ_IS_COOLING_DEV,
	.init = s5l_policy_init,
	.verify = s5l_verify,
	.suspend = s5l_suspend,
	.resume = s5l_resume,
	.get = s5l_get,
	.target_index = s5l_target_index,
	.attr = cpufreq_generic_attr,
};

static int s5l_validate_table(struct s5l_cpufreq *s, struct device *cpu,
			      unsigned long ref_hz)
{
	struct cpufreq_frequency_table *entry;

	cpufreq_for_each_valid_entry(entry, s->table) {
		unsigned long hz = entry->frequency * 1000UL;
		struct dev_pm_opp *opp;
		unsigned int slot, pll, valid, mul, div;
		int ret;

		opp = dev_pm_opp_find_freq_exact(cpu, hz, true);
		if (IS_ERR(opp))
			return PTR_ERR(opp);
		slot = dev_pm_opp_get_level(opp);
		dev_pm_opp_put(opp);
		if (slot < BOOT_SLOT || slot > BOOST_SLOT || s->khz[slot])
			return -EINVAL;

		if (slot == BOOST_SLOT) {
			if (max_slot != BOOST_SLOT || hz != 1296000000 ||
			    !(entry->flags & CPUFREQ_BOOST_FREQ) || !s5l_stock_rows(s)) {
				entry->frequency = CPUFREQ_ENTRY_INVALID;
				continue;
			}
			s->qualified = true;
		}

		ret = regmap_read(s->pmgr, PMGR_PLL(slot), &pll);
		if (ret)
			return ret;
		ret = regmap_read(s->pmgr, PMGR_PLL(slot) + 4, &valid);
		if (ret)
			return ret;
		mul = FIELD_GET(GENMASK(26, 18), pll) + 1;
		div = (FIELD_GET(GENMASK(17, 9), pll) + 1) *
		      (FIELD_GET(GENMASK(8, 0), pll) + 1);
		if (!(valid & 0xff) || (u64)ref_hz * mul != (u64)hz * div)
			return dev_err_probe(cpu, -EINVAL,
					     "PMGR slot %u does not validate at %lu Hz\n",
					     slot, hz);

		s->khz[slot] = entry->frequency;
		entry->driver_data = slot;
		if (slot > max_slot)
			entry->frequency = CPUFREQ_ENTRY_INVALID;
	}

	return s->khz[BOOT_SLOT] == 600000 ? 0 : -EINVAL;
}

static int s5l_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *cpu = get_cpu_device(0);
	struct s5l_cpufreq *s;
	struct clk *ref;
	unsigned int ctl;
	int ret;

	if (!cpu)
		return -EPROBE_DEFER;
	if (max_slot < BOOT_SLOT || max_slot > BOOST_SLOT)
		return dev_err_probe(dev, -EINVAL, "max_slot must be between 2 and 5\n");

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	hrtimer_init(&s->timer, CLOCK_BOOTTIME, HRTIMER_MODE_ABS);
	s->timer.function = s5l_timer;
	INIT_WORK(&s->update, s5l_update);
	INIT_DELAYED_WORK(&s->readback, s5l_readback);
	s->pmgr = syscon_regmap_lookup_by_phandle(dev->of_node, "apple,pmgr");
	if (IS_ERR(s->pmgr))
		return dev_err_probe(dev, PTR_ERR(s->pmgr), "PMGR syscon\n");
	s->amc = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s->amc))
		return PTR_ERR(s->amc);
	if (platform_get_resource(pdev, IORESOURCE_MEM, 1)) {
		s->chipid = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(s->chipid)) {
			dev_warn(dev, "chip ID unavailable, using nominal slots\n");
			s->chipid = NULL;
		}
	}
	ref = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(ref))
		return dev_err_probe(dev, PTR_ERR(ref), "PLL reference clock\n");
	ret = of_property_read_u32_array(dev->of_node, "apple,amc-high-values",
					 s->high, ARRAY_SIZE(s->high));
	if (ret)
		return ret;

	ret = s5l_wait_idle(s, &ctl);
	if (ret)
		return dev_err_probe(dev, ret, "PMGR busy at handoff\n");
	s->last_slot = FIELD_GET(PERF_CPU_C, ctl);
	if (s->last_slot != BOOT_SLOT)
		return dev_err_probe(dev, -EINVAL, "unexpected handoff slot %u\n",
				     s->last_slot);
	/* iBEC handoff only populates slot C. Save the actual AMC pair. */
	s->boot_fields = ctl & PERF_CPU_FIELDS;
	s->low[0] = readl(s->amc + AMC_FIRST);
	s->low[1] = readl(s->amc + AMC_SECOND);

	ret = dev_pm_opp_of_get_sharing_cpus(cpu, &s->cpus);
	if (ret || !cpumask_equal(&s->cpus, cpu_possible_mask))
		return dev_err_probe(dev, ret ?: -EINVAL, "expected shared CPU OPP table\n");
	ret = dev_pm_opp_of_cpumask_add_table(&s->cpus);
	if (ret)
		return ret;
	ret = dev_pm_opp_init_cpufreq_table(cpu, &s->table);
	if (ret)
		goto remove_opps;
	ret = s5l_validate_table(s, cpu, clk_get_rate(ref));
	if (ret)
		goto free_table;

	s->driver = s5l_driver;
	s->driver.driver_data = s;
	if (s->qualified) {
		s->driver.attr = s5l_boost_attrs;
		s->driver.set_boost = s5l_set_boost;
		s->driver.boost_enabled = true;
		s->admin = true;
	}
	platform_set_drvdata(pdev, s);
	ret = cpufreq_register_driver(&s->driver);
	if (!ret) {
		guard(spinlock_irqsave)(&s5l_lock);
		controller = s;
		s->ready = true;
		s5l_recheck(s);
		return 0;
	}
	hrtimer_cancel(&s->timer);
	disable_work_sync(&s->update);
	disable_delayed_work_sync(&s->readback);

free_table:
	dev_pm_opp_free_cpufreq_table(cpu, &s->table);
remove_opps:
	dev_pm_opp_of_cpumask_remove_table(&s->cpus);
	return ret;
}

static void s5l_remove(struct platform_device *pdev)
{
	struct s5l_cpufreq *s = platform_get_drvdata(pdev);

	scoped_guard(spinlock_irqsave, &s5l_lock) {
		s->suspended = true;
		s->ready = false;
		controller = NULL;
		s5l_recheck(s);
	}
	hrtimer_cancel(&s->timer);
	disable_work_sync(&s->update);
	disable_delayed_work_sync(&s->readback);
	cpufreq_unregister_driver(&s->driver);
	dev_pm_opp_free_cpufreq_table(get_cpu_device(0), &s->table);
	dev_pm_opp_of_cpumask_remove_table(&s->cpus);
}

static ssize_t boost_allowed_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	guard(spinlock_irqsave)(&s5l_lock);
	return sysfs_emit(buf, "%u\n", !s5l_reason(dev_get_drvdata(dev), ktime_get_boottime()));
}
static DEVICE_ATTR_RO(boost_allowed);

static ssize_t boost_reason_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	guard(spinlock_irqsave)(&s5l_lock);
	return sysfs_emit(buf, "%s\n",
			  s5l_reason(dev_get_drvdata(dev), ktime_get_boottime()) ?: "allowed");
}
static DEVICE_ATTR_RO(boost_reason);

static ssize_t boost_grants_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct s5l_cpufreq *s = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&s5l_lock);
	return sysfs_emit(buf, "%llu\n", s->grants);
}
static DEVICE_ATTR_RO(boost_grants);

static struct attribute *s5l_attrs[] = {
	&dev_attr_boost_allowed.attr,
	&dev_attr_boost_reason.attr,
	&dev_attr_boost_grants.attr,
	NULL
};
ATTRIBUTE_GROUPS(s5l);

static const struct of_device_id s5l_of_match[] = {
	{ .compatible = "apple,s5l8950x-cpufreq" },
	{}
};
MODULE_DEVICE_TABLE(of, s5l_of_match);

static struct platform_driver s5l_cpufreq_driver = {
	.probe = s5l_probe,
	.remove = s5l_remove,
	.driver = {
		.name = "apple-s5l-cpufreq",
		.of_match_table = s5l_of_match,
		.dev_groups = s5l_groups,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(s5l_cpufreq_driver);

MODULE_DESCRIPTION("Apple S5L8950X shared CPU frequency scaling");
MODULE_LICENSE("GPL");

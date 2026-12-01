// SPDX-License-Identifier: GPL-2.0-only
/* Apple A6 PMGR die windows and DVFM SCC thermometers. */
#include <linux/debugfs.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/soc/apple/n42-boost.h>
#include <linux/workqueue.h>

#define BANK_STRIDE	0x40
#define CTL0		0x00
#define CTL1		0x04
#define CTL2		0x08
#define ENABLE		BIT(0)
#define STATS		BIT(4)
#define BK		0x10
#define BK1		0x14
#define SUM		0x18
#define CNT		0x1c
#define SCC_CAL		0x1600
#define SCC_RESULT(n)	(0x1684 + 4 * (n))
#define WINDOW_MS	4000

struct die_bank {
	u32 initial[3];
	u32 control, bk, bk1;
	s32 sum, count;
	ktime_t sampled;
};

struct apple_die {
	void __iomem *base;
	struct regmap *pmgr;
	struct mutex lock;
	struct delayed_work work;
	struct die_bank banks[2];
	bool running;
};

static const char * const labels[] = {
	"TH0h", "TH1h", "TH2h", "TH3h", "TH4h", "TH5h", "TH6h", "TH7h",
};

static int apple_die_average(struct die_bank *b, long *val)
{
	s64 mc;

	if (!b->sampled || !(b->control & STATS) || b->count <= 0)
		return -ENODATA;
	mc = div_s64((s64)(b->sum / b->count) * 1000, 64);
	if (mc < INT_MIN || mc > INT_MAX)
		return -ERANGE;
	*val = mc;
	return 0;
}

static void apple_die_sample(struct work_struct *work)
{
	struct apple_die *die = container_of(to_delayed_work(work), struct apple_die, work);
	struct die_bank *avg = &die->banks[0];
	long mc;
	int i;

	mutex_lock(&die->lock);
	for (i = 0; i < ARRAY_SIZE(die->banks); i++) {
		void __iomem *base = die->base + i * BANK_STRIDE;
		struct die_bank *b = &die->banks[i];

		b->sampled = 0;
		b->count = 0;
		b->control = readl(base + CTL0);
		if (!(b->control & ENABLE)) {
			u32 ctl = b->initial[0] | ENABLE;

			/* iOS rearms a disabled bank and skips this sample. */
			writel(ctl & ~STATS, base + CTL0);
			writel(ctl, base + CTL0);
			continue;
		}

		/* Freeze the counters for one coherent sample (KC 0x80cf9a88). */
		writel(b->control & ~STATS, base + CTL0);
		b->bk = readl(base + BK);
		b->bk1 = readl(base + BK1);
		b->sum = readl(base + SUM);
		b->count = readl(base + CNT);
		writel(b->control, base + CTL0);
		b->sampled = ktime_get_boottime();
	}
	if (apple_die_average(avg, &mc))
		n42_boost_sample(N42_DIE, 0, 0);
	else
		n42_boost_sample(N42_DIE, mc, ktime_add_ms(avg->sampled, WINDOW_MS));
	schedule_delayed_work(&die->work, msecs_to_jiffies(WINDOW_MS));
	mutex_unlock(&die->lock);
}

static int apple_die_scc(struct apple_die *die, unsigned int index, long *val)
{
	unsigned int cal, result;
	int k, ret;

	ret = regmap_read(die->pmgr, SCC_CAL, &cal);
	if (ret)
		return ret;
	ret = regmap_read(die->pmgr, SCC_RESULT(index), &result);
	if (ret)
		return ret;
	if (!(result & BIT(31)))
		return -ENODATA;

	k = (cal >> (14 + 7 * index)) & 127;
	k = 59 - ((59 - k) & 127);
	*val = (11801 * ((int)(result & 255) + k) - 441580) / 10;
	return 0;
}

static int apple_die_read(struct device *dev, enum hwmon_sensor_types type,
			  u32 attr, int channel, long *val)
{
	struct apple_die *die = dev_get_drvdata(dev);
	struct die_bank *b;
	s64 raw, mc;

	guard(mutex)(&die->lock);
	if (!die->running)
		return -ENODATA;
	if (channel >= 6)
		return apple_die_scc(die, channel - 6, val);

	b = &die->banks[channel / 3];
	if (!b->sampled || ktime_ms_delta(ktime_get_boottime(), b->sampled) > WINDOW_MS)
		return -ENODATA;

	/* BK is the independent latest result. A window statistic also
	 * requires a running accumulator and at least one observation.
	 */
	if (channel % 3 && (!(b->control & STATS) || b->count <= 0))
		return -ENODATA;

	switch (channel % 3) {
	case 0:
		raw = b->bk & 0xffff;
		break;
	case 1:
		return apple_die_average(b, val);
	default:
		raw = (s32)b->bk1 >> 16;
		break;
	}
	mc = div_s64(raw * 1000, 64);
	if (mc < INT_MIN || mc > INT_MAX)
		return -ERANGE;
	*val = mc;
	return 0;
}

static umode_t apple_die_visible(const void *data, enum hwmon_sensor_types type,
				  u32 attr, int channel)
{
	return type == hwmon_temp ? 0444 : 0;
}

static int apple_die_label(struct device *dev, enum hwmon_sensor_types type,
			   u32 attr, int channel, const char **str)
{
	*str = labels[channel];
	return 0;
}

#define TEMP_ATTRS (HWMON_T_INPUT | HWMON_T_LABEL)
static const struct hwmon_channel_info * const apple_die_channels[] = {
	HWMON_CHANNEL_INFO(chip, HWMON_C_REGISTER_TZ),
	HWMON_CHANNEL_INFO(temp, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS,
			   TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS),
	NULL
};

static const struct hwmon_ops apple_die_ops = {
	.is_visible = apple_die_visible,
	.read = apple_die_read,
	.read_string = apple_die_label,
};

static const struct hwmon_chip_info apple_die_chip = {
	.ops = &apple_die_ops,
	.info = apple_die_channels,
};

static int apple_die_snapshot_show(struct seq_file *s, void *unused)
{
	struct apple_die *die = s->private;
	int i;

	guard(mutex)(&die->lock);
	seq_puts(s, "bank initial_ctl0/1/2 ctl0 bk bk1 sum count sample_boottime_ns\n");
	for (i = 0; i < ARRAY_SIZE(die->banks); i++) {
		struct die_bank *b = &die->banks[i];

		seq_printf(s, "%d %08x/%08x/%08x %08x %08x %08x %d %d %lld\n",
			   i, b->initial[0], b->initial[1], b->initial[2], b->control,
			   b->bk, b->bk1, b->sum, b->count, b->sampled);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_die_snapshot);

static void apple_die_debug_remove(void *root)
{
	debugfs_remove_recursive(root);
}

static int apple_die_start(struct device *dev)
{
	struct apple_die *die = dev_get_drvdata(dev);
	int i;

	guard(mutex)(&die->lock);
	for (i = 0; i < ARRAY_SIZE(die->banks); i++) {
		void __iomem *base = die->base + i * BANK_STRIDE;
		struct die_bank *b = &die->banks[i];
		u32 ctl;

		b->initial[0] = readl(base + CTL0);
		b->initial[1] = readl(base + CTL1);
		b->initial[2] = readl(base + CTL2);
		ctl = b->initial[0] | ENABLE;
		/* Discard the inherited window. Keep firmware's statistics setup. */
		writel(ctl & ~STATS, base + CTL0);
		writel(ctl, base + CTL0);
		b->sampled = 0;
		b->count = 0;
	}
	die->running = true;
	schedule_delayed_work(&die->work, msecs_to_jiffies(WINDOW_MS));
	return 0;
}

static int apple_die_stop(struct device *dev)
{
	struct apple_die *die = dev_get_drvdata(dev);
	int i;

	cancel_delayed_work_sync(&die->work);
	guard(mutex)(&die->lock);
	if (!die->running)
		return 0;
	die->running = false;
	n42_boost_sample(N42_DIE, 0, 0);
	for (i = 0; i < ARRAY_SIZE(die->banks); i++) {
		writel(die->banks[i].initial[0], die->base + i * BANK_STRIDE + CTL0);
		die->banks[i].sampled = 0;
	}
	return 0;
}

static void apple_die_cleanup(void *dev)
{
	apple_die_stop(dev);
}

static int apple_die_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *hwmon;
	struct apple_die *die;
	struct dentry *root;
	int ret;

	die = devm_kzalloc(dev, sizeof(*die), GFP_KERNEL);
	if (!die)
		return -ENOMEM;
	die->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(die->base))
		return PTR_ERR(die->base);
	die->pmgr = syscon_regmap_lookup_by_phandle(dev->of_node, "apple,pmgr");
	if (IS_ERR(die->pmgr))
		return dev_err_probe(dev, PTR_ERR(die->pmgr), "PMGR syscon\n");

	mutex_init(&die->lock);
	INIT_DELAYED_WORK(&die->work, apple_die_sample);
	platform_set_drvdata(pdev, die);
	apple_die_start(dev);
	ret = devm_add_action_or_reset(dev, apple_die_cleanup, dev);
	if (ret)
		return ret;
	hwmon = devm_hwmon_device_register_with_info(dev, "s5l8950x_die", die,
						     &apple_die_chip, NULL);
	if (IS_ERR(hwmon))
		return PTR_ERR(hwmon);

	root = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("window", 0444, root, die, &apple_die_snapshot_fops);
	return devm_add_action_or_reset(dev, apple_die_debug_remove, root);
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_die_pm, apple_die_stop, apple_die_start);
static const struct of_device_id apple_die_match[] = {
	{ .compatible = "apple,s5l8950x-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_die_match);

static struct platform_driver apple_die_driver = {
	.probe = apple_die_probe,
	.driver = {
		.name = "apple-s5l8950x-thermal",
		.of_match_table = apple_die_match,
		.pm = pm_sleep_ptr(&apple_die_pm),
	},
};
module_platform_driver(apple_die_driver);

MODULE_DESCRIPTION("Apple S5L8950X PMGR thermal sensors");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S8000/S8003 (A9) and T8010 (A10) on-die temperature sensors.
 *
 * The register interface follows iOS's AppleT700XTempSensor ("tempsensor,
 * s8000"): AppleT700XTempSensor_start at 0xfffffff005f1a424 and
 * AppleT700XTempSensor_readQ6 at 0xfffffff005f1b938 in the J71t 20H350
 * kernelcache. The hardware converts with the calibration the boot chain
 * programs; this driver never writes the trim parameters, CTL1/CTL2, the
 * alarm registers or the SoCHOT thresholds.
 *
 * Each sensor accumulates samples between a "start" (CTL0 set, bit 3) and a
 * "freeze" (CTL0 clear, bit 3). A read freezes the accumulator, reads the
 * result word (BK: bit 31 valid, signed Q6 degrees Celsius in the low bits)
 * and the sample count, and starts the next interval, as iOS's timer
 * callback does.
 *
 * The A10 (T8010, "tempsensor,t8010" in the Apple device tree) has the same
 * sensor blocks, matched to the same iOS class, at other offsets: the result
 * registers sit at 0x4000 in each page, and the CPU complex page has 64-bit
 * registers ("reg-64-bit"), which this driver accesses 64 bits wide as iOS
 * does.
 */

#include <linux/bits.h>
#include <linux/hwmon.h>
#include <linux/hwmon-sysfs.h>
#include <linux/io.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "apple_s8003_thermal.h"
#include "thermal_hwmon.h"

#define S8003_CTL0_ENABLE	BIT(0)
#define S8003_CTL0_ACCUMULATE	BIT(3)
#define S8003_BK_VALID		BIT(31)
#define S8003_COUNT_OVERFLOW	BIT(31)
/* Shorter intervals may not have accumulated a sample yet. */
#define S8003_MIN_INTERVAL_MS	100
/* SOC0..SOC2, then TCC0..TCC2 */
#define S8003_SENSORS		6

enum s8003_page {
	S8003_PAGE_SOC,		/* PMGR sensors */
	S8003_PAGE_TCC,		/* ACC sensors */
	S8003_PAGES,
};

/**
 * struct s8003_sensor_desc - one sensor channel
 * @page: register page
 * @ctl_set: CTL0 set register
 * @ctl_clear: CTL0 clear register
 * @bk: result register
 * @sum: signed sum of the Q6 samples
 * @count: accumulated sample count
 * @sign_bit: sign bit of the Q6 value (14 for sensor-accuracy 2, else 15)
 */
struct s8003_sensor_desc {
	enum s8003_page page;
	u16 ctl_set;
	u16 ctl_clear;
	u16 bk;
	u16 sum;
	u16 count;
	u8 sign_bit;
};

/*
 * Sensor IDs are the hardware channels: SOC0..SOC2, then TCC0..TCC2.
 * SOC0, SOC1 and TCC2 have been checked against live readings on J71t,
 * TCC0 and TCC1 on an iPhone 6s Plus (N66), where TCC1 is the hottest of
 * the CPU complex sensors under load. SOC2 never reads valid on the N66
 * and is not exposed.
 */
static const struct s8003_sensor_desc s8003_sensors[S8003_SENSORS] = {
	[0] = { S8003_PAGE_SOC, 0x000, 0x004, 0x018, 0x020, 0x024, 14 },
	[1] = { S8003_PAGE_SOC, 0x100, 0x104, 0x118, 0x120, 0x124, 14 },
	[3] = { S8003_PAGE_TCC, 0x000, 0x408, 0x020, 0x030, 0x038, 15 },
	[4] = { S8003_PAGE_TCC, 0x040, 0x438, 0x060, 0x070, 0x078, 15 },
	[5] = { S8003_PAGE_TCC, 0x200, 0x468, 0x220, 0x230, 0x238, 15 },
};

/*
 * The T8010 offsets are the J171 (iPad 7) and D101 (iPhone 7) device trees'
 * sensor-offset-* properties: CTL0 set and clear and the sample count as on
 * the A9, the result (readBK) at 0x4000 + 0x10 per sensor. iOS registers
 * SOC2 with its die temperature controller on the A10, so it is exposed
 * here for that controller; no device tree gives it a thermal zone.
 */
static const struct s8003_sensor_desc t8010_sensors[S8003_SENSORS] = {
	[0] = { S8003_PAGE_SOC, 0x000, 0x004, 0x4000, 0x018, 0x01c, 14 },
	[1] = { S8003_PAGE_SOC, 0x100, 0x104, 0x4010, 0x118, 0x11c, 14 },
	[2] = { S8003_PAGE_SOC, 0x200, 0x204, 0x4020, 0x218, 0x21c, 14 },
	[3] = { S8003_PAGE_TCC, 0x000, 0x408, 0x4000, 0x030, 0x038, 15 },
	[4] = { S8003_PAGE_TCC, 0x040, 0x438, 0x4010, 0x070, 0x078, 15 },
	[5] = { S8003_PAGE_TCC, 0x200, 0x468, 0x4020, 0x230, 0x238, 15 },
};

/**
 * struct s8003_thermal_data - one SoC's sensor blocks
 * @sensors: sensor channels, indexed by sensor ID; unused IDs have no @bk
 * @tcc_64bit: the CPU complex page has 64-bit registers
 */
struct s8003_thermal_data {
	const struct s8003_sensor_desc *sensors;
	bool tcc_64bit;
};

static const struct s8003_thermal_data s8003_data = {
	.sensors = s8003_sensors,
};

static const struct s8003_thermal_data t8010_data = {
	.sensors = t8010_sensors,
	.tcc_64bit = true,
};

struct s8003_thermal;

struct s8003_sensor {
	struct s8003_thermal *priv;
	const struct s8003_sensor_desc *desc;
	struct mutex lock;	/* serializes freeze, read and restart */
	unsigned long sampled;	/* jiffies of the last valid sample */
	int temp;		/* millidegrees Celsius */
	bool valid;
	/* Frozen intervals since the last hwmon average read, under lock. */
	s64 sum_q6;
	s64 conversions;
	bool count_overflow;
};

struct s8003_thermal {
	void __iomem *page[S8003_PAGES];
	bool wide[S8003_PAGES];
	struct s8003_sensor sensor[S8003_SENSORS];
};

/* The registers' bits are all in the low 32 bits, also on a 64-bit page. */
static u32 s8003_read(struct s8003_thermal *priv, enum s8003_page page,
		      u16 reg)
{
	if (priv->wide[page])
		return lower_32_bits(readq(priv->page[page] + reg));
	return readl(priv->page[page] + reg);
}

static void s8003_write(struct s8003_thermal *priv, enum s8003_page page,
			u16 reg, u32 val)
{
	if (priv->wide[page])
		writeq(val, priv->page[page] + reg);
	else
		writel(val, priv->page[page] + reg);
}

static int s8003_sample(struct s8003_sensor *s)
{
	const struct s8003_sensor_desc *d = s->desc;
	struct s8003_thermal *priv = s->priv;
	u32 ctl, bk, count;
	s32 sum;
	int temp;

	s8003_write(priv, d->page, d->ctl_clear, S8003_CTL0_ACCUMULATE);
	ctl = s8003_read(priv, d->page, d->ctl_set);
	bk = s8003_read(priv, d->page, d->bk);
	sum = s8003_read(priv, d->page, d->sum);
	count = s8003_read(priv, d->page, d->count);
	s8003_write(priv, d->page, d->ctl_set, S8003_CTL0_ACCUMULATE);

	/*
	 * Thermal polling and dietempctl both restart the accumulator.
	 * Preserve their intervals, weighted by the number of conversions.
	 * An overflowing hardware count invalidates this averaging window.
	 */
	if (ctl & S8003_CTL0_ENABLE) {
		if (count & S8003_COUNT_OVERFLOW)
			s->count_overflow = true;
		else if (count) {
			s->sum_q6 += sum;
			s->conversions += count;
		}
	}

	if (!(ctl & S8003_CTL0_ENABLE) || !(bk & S8003_BK_VALID) ||
	    !count || (count & S8003_COUNT_OVERFLOW))
		return -EAGAIN;

	temp = sign_extend32(bk, d->sign_bit) * 1000 / 64;
	/*
	 * The last code, as iOS reports it: AppleT700XTempSensor_readQ6 reads
	 * only sensor-offset-readBK. iOS publishes the interval maximum (BK1)
	 * and average as separate "Max:"/"Avg:" sensors, not as the reading.
	 */
	/*
	 * Reject impossible codes; iOS substitutes 30 C instead. Except a
	 * code above 150 C right after a reading of 100 C or more: that is
	 * a sensor at the end of its range (the TCC sensors read 160.8 C
	 * just before an N66 reset itself), so report 150 C and keep the
	 * zone hot instead of failing its reads. A lone high code from a
	 * cool sensor stays an error, so it cannot trip the critical trip.
	 */
	if (temp < -40000)
		return -ERANGE;
	if (temp > 150000) {
		if (!s->valid || s->temp < 100000)
			return -ERANGE;
		temp = 150000;
	}

	s->temp = temp;
	s->sampled = jiffies;
	s->valid = true;
	return 0;
}

/*
 * Sample at most every S8003_MIN_INTERVAL_MS, or, for @fresh, also as soon
 * as the sensor has converted since the last sample: the count register
 * counts the conversions since the accumulator started, so a non-zero
 * count means a newer code. A zero count leaves the accumulator alone, so a
 * fast reader cannot keep restarting it before a conversion completes.
 */
static int s8003_read_temp(struct s8003_sensor *s, int *temp, bool fresh)
{
	const struct s8003_sensor_desc *d = s->desc;
	unsigned long interval = msecs_to_jiffies(S8003_MIN_INTERVAL_MS);
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->valid || time_after_eq(jiffies, s->sampled + interval) ||
	    (fresh && s8003_read(s->priv, d->page, d->count)))
		ret = s8003_sample(s);
	/* A too-short interval keeps the previous sample if there is one. */
	if (ret == -EAGAIN && s->valid &&
	    time_before(jiffies, s->sampled + 2 * interval))
		ret = 0;
	if (!ret)
		*temp = s->temp;
	mutex_unlock(&s->lock);

	return ret;
}

static int s8003_get_temp(struct thermal_zone_device *tz, int *temp)
{
	return s8003_read_temp(thermal_zone_device_priv(tz), temp, false);
}

/**
 * apple_s8003_thermal_get() - look up a sensor for the die temperature controller
 * @consumer: the controller's device
 * @spec: the sensor's thermal-sensors specifier
 *
 * Links @consumer to the sensor driver, so that it is unbound first.
 *
 * Return: the sensor, or an ERR_PTR(); -EPROBE_DEFER until the sensor
 * driver has bound.
 */
struct s8003_sensor *apple_s8003_thermal_get(struct device *consumer,
					     const struct of_phandle_args *spec)
{
	struct platform_device *pdev;
	struct s8003_thermal *priv;
	struct s8003_sensor *s;

	if (spec->args_count != 1 || spec->args[0] >= S8003_SENSORS)
		return ERR_PTR(-EINVAL);

	pdev = of_find_device_by_node(spec->np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	if (!device_link_add(consumer, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&pdev->dev);
		return ERR_PTR(-EINVAL);
	}
	priv = platform_get_drvdata(pdev);
	put_device(&pdev->dev);
	if (!priv)
		return ERR_PTR(-EPROBE_DEFER);

	s = &priv->sensor[spec->args[0]];
	if (!s->desc)
		return ERR_PTR(-ENODEV);
	return s;
}
EXPORT_SYMBOL_GPL(apple_s8003_thermal_get);

/**
 * apple_s8003_thermal_read() - read a sensor's latest temperature
 * @s: the sensor
 * @temp: the temperature in millidegrees Celsius
 *
 * Samples the sensor again whenever it has converted since the last sample,
 * else returns the last sample.
 *
 * Return: 0, or a negative error code if the sensor has no valid sample.
 */
int apple_s8003_thermal_read(struct s8003_sensor *s, int *temp)
{
	return s8003_read_temp(s, temp, true);
}
EXPORT_SYMBOL_GPL(apple_s8003_thermal_read);

static ssize_t average_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct s8003_thermal *priv = dev_get_drvdata(dev);
	struct s8003_sensor *s = &priv->sensor[to_sensor_dev_attr(attr)->index];
	const struct s8003_sensor_desc *d = s->desc;
	s64 q6;
	int ret = 0;

	mutex_lock(&s->lock);
	/* Close the current interval only if a conversion has completed. */
	if (s8003_read(priv, d->page, d->count))
		s8003_sample(s);
	if (s->count_overflow)
		ret = -EOVERFLOW;
	else if (!s->conversions)
		ret = -EAGAIN;
	else
		q6 = div64_s64(s->sum_q6, s->conversions);

	s->sum_q6 = 0;
	s->conversions = 0;
	s->count_overflow = false;
	mutex_unlock(&s->lock);

	if (ret)
		return ret;

	return sysfs_emit(buf, "%lld\n", q6 * 1000 / 64);
}

static ssize_t label_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	static const char * const labels[] = {
		"soc0", "soc1", "soc2", "tcc0", "tcc1", "tcc2",
	};

	return sysfs_emit(buf, "%s\n", labels[to_sensor_dev_attr(attr)->index]);
}

#define S8003_AVERAGE_CHANNEL(n)						\
	static SENSOR_DEVICE_ATTR_RO(temp##n##_average, average, (n) - 1);	\
	static SENSOR_DEVICE_ATTR_RO(temp##n##_label, label, (n) - 1)

S8003_AVERAGE_CHANNEL(1);
S8003_AVERAGE_CHANNEL(2);
S8003_AVERAGE_CHANNEL(3);
S8003_AVERAGE_CHANNEL(4);
S8003_AVERAGE_CHANNEL(5);
S8003_AVERAGE_CHANNEL(6);

#define S8003_AVERAGE_ATTRS(n)					\
	&sensor_dev_attr_temp##n##_average.dev_attr.attr,	\
	&sensor_dev_attr_temp##n##_label.dev_attr.attr

static struct attribute *s8003_average_attrs[] = {
	S8003_AVERAGE_ATTRS(1),
	S8003_AVERAGE_ATTRS(2),
	S8003_AVERAGE_ATTRS(3),
	S8003_AVERAGE_ATTRS(4),
	S8003_AVERAGE_ATTRS(5),
	S8003_AVERAGE_ATTRS(6),
	NULL
};

static umode_t s8003_average_visible(struct kobject *kobj,
				     struct attribute *attr, int unused)
{
	struct s8003_thermal *priv = dev_get_drvdata(kobj_to_dev(kobj));
	struct device_attribute *dattr = container_of(attr, struct device_attribute, attr);
	int index = to_sensor_dev_attr(dattr)->index;

	return priv->sensor[index].desc ? attr->mode : 0;
}

static const struct attribute_group s8003_average_group = {
	.attrs = s8003_average_attrs,
	.is_visible = s8003_average_visible,
};
__ATTRIBUTE_GROUPS(s8003_average);

static const struct thermal_zone_device_ops s8003_thermal_ops = {
	.get_temp = s8003_get_temp,
};

static int s8003_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct s8003_thermal_data *data;
	struct s8003_thermal *priv;
	unsigned int i;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->wide[S8003_PAGE_TCC] = data->tcc_64bit;

	priv->page[S8003_PAGE_SOC] = devm_platform_ioremap_resource_byname(pdev, "soc");
	if (IS_ERR(priv->page[S8003_PAGE_SOC]))
		return PTR_ERR(priv->page[S8003_PAGE_SOC]);
	priv->page[S8003_PAGE_TCC] = devm_platform_ioremap_resource_byname(pdev, "tcc");
	if (IS_ERR(priv->page[S8003_PAGE_TCC]))
		return PTR_ERR(priv->page[S8003_PAGE_TCC]);

	for (i = 0; i < S8003_SENSORS; i++) {
		const struct s8003_sensor_desc *d = &data->sensors[i];
		struct s8003_sensor *s = &priv->sensor[i];
		struct thermal_zone_device *tz;

		if (!d->bk)
			continue;

		s->priv = priv;
		s->desc = d;
		ret = devm_mutex_init(dev, &s->lock);
		if (ret)
			return ret;

		/* Enable conversion and start accumulating, as iOS does. */
		s8003_write(priv, d->page, d->ctl_set,
			    S8003_CTL0_ENABLE | S8003_CTL0_ACCUMULATE);

		tz = devm_thermal_of_zone_register(dev, i, s, &s8003_thermal_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tz),
					     "failed to register sensor %u\n", i);
		}

		ret = devm_thermal_add_hwmon_sysfs(dev, tz);
		if (ret)
			dev_warn(dev, "failed to add hwmon for sensor %u: %d\n",
				 i, ret);
	}

	if (IS_ENABLED(CONFIG_THERMAL_HWMON)) {
		struct device *hwmon;

		hwmon = devm_hwmon_device_register_with_groups(dev, "apple_die", priv,
							       s8003_average_groups);
		if (IS_ERR(hwmon))
			return dev_err_probe(dev, PTR_ERR(hwmon),
					     "failed to register die averages\n");
	}

	platform_set_drvdata(pdev, priv);
	return 0;
}

static const struct of_device_id s8003_thermal_of_match[] = {
	{ .compatible = "apple,s8003-thermal", .data = &s8003_data },
	{ .compatible = "apple,t8010-thermal", .data = &t8010_data },
	{ }
};
MODULE_DEVICE_TABLE(of, s8003_thermal_of_match);

static struct platform_driver s8003_thermal_driver = {
	.probe = s8003_thermal_probe,
	.driver = {
		.name = "apple-s8003-thermal",
		.of_match_table = s8003_thermal_of_match,
	},
};
module_platform_driver(s8003_thermal_driver);

MODULE_DESCRIPTION("Apple A9 and A10 on-die temperature sensors");
MODULE_AUTHOR("Berkay Kösebay <brkosebay@users.noreply.github.com>");
MODULE_LICENSE("GPL");

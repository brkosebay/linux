// SPDX-License-Identifier: GPL-2.0-only
/* Dialog D1972 temperature channels used on Apple's N42. */
#include <linux/completion.h>
#include <linux/hwmon.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/apple/n42-boost.h>

#define ADC_CTL			0x48
#define ADC_START		BIT(5)
#define ADC_RESULT		0x49
#define ADC_TIMEOUT_MS		1000

struct d1972_temp {
	struct regmap *map;
	struct mutex lock;
	struct completion done;
	u8 flags;
	bool uncertain;
	unsigned long last_junction_log;
	bool logged_junction;
};

static const struct {
	const char *label;
	u8 channel;
} d1972_channels[] = {
	{ "TP0B", 0x02 }, { "TP0Z", 0x0a }, { "TP1A", 0x0b },
	{ "TP2C", 0x0c }, { "TP3R", 0x0d }, { "TP4H", 0x0e },
	{ "TP0j", 0x08 }, { "LDO5", 0x12 }, { "LDO16", 0x13 },
	{ "Vcenter", 0x14 }, { "charger", 0x15 }, { "buck0", 0x16 },
	{ "buck2", 0x17 }, { "buck3", 0x18 }, { "buck4", 0x19 },
};

/* KC 0x80d17db0: -40..125 deg C in 5 degree increments. */
static const int ntc_ohms[] = {
	188500, 144290, 111330, 86560, 67790, 53460, 42450, 33930,
	27280, 22070, 17960, 14700, 12090, 10000, 8310, 6940, 5830,
	4910, 4160, 3540, 3020, 2590, 2230, 1920, 1670, 1450, 1270,
	1110, 980, 860, 760, 670, 600, 530,
};

static irqreturn_t d1972_adc_done(int irq, void *data)
{
	struct d1972_temp *sensor = data;

	complete(&sensor->done);
	return IRQ_HANDLED;
}

static int d1972_adc_read(struct d1972_temp *sensor, unsigned int ch, int *raw)
{
	u8 result[2];
	int ret, finish;

	/* A timed-out start may complete later. Its IRQ cannot be associated
	 * with a subsequent request. Keep the ADC offline on an ambiguous I/O.
	 */
	if (sensor->uncertain)
		return -EIO;
	reinit_completion(&sensor->done);
	ret = regmap_write(sensor->map, ADC_CTL, sensor->flags | ch | ADC_START);
	if (!ret && !wait_for_completion_timeout(&sensor->done,
						 msecs_to_jiffies(ADC_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	if (ret)
		sensor->uncertain = true;
	else
		ret = regmap_bulk_read(sensor->map, ADC_RESULT, result, sizeof(result));
	finish = regmap_write(sensor->map, ADC_CTL, ch);
	if (finish)
		sensor->uncertain = true;
	if (ret || finish)
		return ret ?: finish;
	*raw = (result[1] << 4) | (result[0] & 15);
	return 0;
}

static int d1972_ntc(int raw, long *val)
{
	int r = (raw * 800000ULL) >> 16;
	int i;

	if (!raw || raw == 4095 || r > ntc_ohms[0] ||
	    r < ntc_ohms[ARRAY_SIZE(ntc_ohms) - 1])
		return -ERANGE;
	for (i = 1; i < ARRAY_SIZE(ntc_ohms); i++) {
		if (r >= ntc_ohms[i]) {
			*val = -40000 + 5000 * (i - 1) +
				5000 * (ntc_ohms[i - 1] - r) /
				(ntc_ohms[i - 1] - ntc_ohms[i]);
			return 0;
		}
	}
	return -ERANGE;
}

static int d1972_temp_read(struct device *dev, enum hwmon_sensor_types type,
			   u32 attr, int channel, long *val)
{
	struct d1972_temp *sensor = dev_get_drvdata(dev);
	unsigned int ch = d1972_channels[channel].channel, trim;
	u8 buf[2];
	ktime_t sampled;
	int raw, ret;

	guard(mutex)(&sensor->lock);
	sampled = ktime_get_boottime();
	ret = d1972_adc_read(sensor, ch, &raw);
	if (ret) {
		if (ch == 0x08 || sensor->uncertain)
			n42_boost_sample(N42_PMU, 0, 0);
		return ret;
	}
	if (ch == 0x08) {
		ret = regmap_bulk_read(sensor->map, 0x5a, buf, sizeof(buf));
		if (ret) {
			n42_boost_sample(N42_PMU, 0, 0);
			return ret;
		}
		trim = (buf[0] << 4) | (buf[1] & 15);
		if (trim < 1000 || trim > 1100)
			trim = 1048;
		*val = 26000 - 330 * (raw - (int)trim);
		if (!sensor->logged_junction ||
		    time_after_eq(jiffies, sensor->last_junction_log + 60 * HZ)) {
			dev_info(dev, "TP0p (TP0j) %ld mC, ADC %d\n", *val, raw);
			sensor->last_junction_log = jiffies;
			sensor->logged_junction = true;
		}
		/* A conversion pinned to either ADC rail has no usable junction reading. */
		n42_boost_sample(N42_PMU, *val, raw && raw != 4095 ?
				 ktime_add_ms(sampled, 5000) : 0);
		return 0;
	}
	if (ch >= 0x12) {
		ret = regmap_read(sensor->map, 0x8d + ch - 0x12, &trim);
		if (ret)
			return ret;
		*val = 100000 - (raw - 16 * (int)trim) * 1736 / 10;
		return 0;
	}
	return d1972_ntc(raw, val);
}

static umode_t d1972_temp_visible(const void *data, enum hwmon_sensor_types type,
				  u32 attr, int channel)
{
	return type == hwmon_temp ? 0444 : 0;
}

static int d1972_temp_label(struct device *dev, enum hwmon_sensor_types type,
			    u32 attr, int channel, const char **str)
{
	*str = d1972_channels[channel].label;
	return 0;
}

#define TEMP_ATTRS (HWMON_T_INPUT | HWMON_T_LABEL)
static const struct hwmon_channel_info * const d1972_info[] = {
	HWMON_CHANNEL_INFO(chip, HWMON_C_REGISTER_TZ),
	HWMON_CHANNEL_INFO(temp, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS,
			   TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS,
			   TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS,
			   TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS),
	NULL
};

static const struct hwmon_ops d1972_ops = {
	.is_visible = d1972_temp_visible,
	.read = d1972_temp_read,
	.read_string = d1972_temp_label,
};

static const struct hwmon_chip_info d1972_chip = {
	.ops = &d1972_ops,
	.info = d1972_info,
};

static void d1972_invalidate(void *unused)
{
	n42_boost_sample(N42_PMU, 0, 0);
}

static int d1972_temp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *hwmon;
	struct d1972_temp *sensor;
	unsigned int control;
	int irq, ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->map = dev_get_regmap(dev->parent, NULL);
	if (!sensor->map)
		return -ENODEV;
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = regmap_read(sensor->map, ADC_CTL, &control);
	if (ret)
		return ret;
	if (control & ADC_START)
		return dev_err_probe(dev, -EBUSY, "ADC already active\n");
	sensor->flags = control & GENMASK(7, 6);
	mutex_init(&sensor->lock);
	init_completion(&sensor->done);
	ret = devm_request_threaded_irq(dev, irq, NULL, d1972_adc_done,
					IRQF_ONESHOT, "d1972-adc", sensor);
	if (ret)
		return dev_err_probe(dev, ret, "ADC completion IRQ\n");
	ret = devm_add_action_or_reset(dev, d1972_invalidate, NULL);
	if (ret)
		return ret;
	hwmon = devm_hwmon_device_register_with_info(dev, "d1972_temp", sensor,
						     &d1972_chip, NULL);
	return PTR_ERR_OR_ZERO(hwmon);
}

static const struct of_device_id d1972_temp_match[] = {
	{ .compatible = "apple,d1972-temperature" },
	{ }
};
MODULE_DEVICE_TABLE(of, d1972_temp_match);

static struct platform_driver d1972_temp_driver = {
	.probe = d1972_temp_probe,
	.driver = {
		.name = "apple-d1972-temp",
		.of_match_table = d1972_temp_match,
	},
};
module_platform_driver(d1972_temp_driver);

MODULE_DESCRIPTION("Dialog D1972 ADC temperature sensors");
MODULE_LICENSE("GPL");

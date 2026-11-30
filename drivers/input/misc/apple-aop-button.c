// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Home button of the iPhone 7 and 7 Plus, served by the Always-On Processor
 *
 * The button has no switch. The AOP firmware reads its force and touch
 * sensor itself, decides the click (press, release, multi-click, long press)
 * and sends the result to the application processor as reports of its
 * "aop-button" service, as it does for iOS's AppleSPUButtonDriver. Each
 * report is a HID input report (EPIC report subtype 0xc4) described by the
 * firmware's own report descriptor:
 *
 *   0      report ID 0x80
 *   1      Consumer Menu: the button is down
 *   2      Sensor Human Touch State: a finger is on the button
 *   3      Sensor Custom 0x550 (not used by iOS)
 *   4      press count (multi-click)
 *   5      long press
 *   6      terminal (the click sequence is over)
 *   7      click speed class, 0 to 2
 *   8      force stage (0 up, 1 down)
 *   9-12   le32 force progress, 16.16 (1.0 = the click threshold)
 *   13-16  le32 Sensor Force, grams by the descriptor (a signed 16-bit value)
 *   17-117 padding
 *
 * The firmware sends a report only for click states whose entry in its
 * click-state table (property 0xd8, one entry per state and speed) is
 * enabled, and the table starts out empty; on iOS user space fills it. The
 * slot of an entry is the haptic asset the AOP plays for that state; this
 * driver leaves it at -1, no click. The button's touch path and its sensor
 * setup only run once the service is enabled (command 0x24), which the
 * firmware's own "service active" event also does, and the sensor is only
 * sampled periodically with a report interval (property 0) set.
 *
 * Writing 1 or 0 to the "simulate" attribute hands the firmware a click
 * result of its own format (command 0x25): a report without the sensor.
 */

#include <linux/array_size.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/input.h>
#include <linux/kstrtox.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/seq_file.h>
#include <linux/soc/apple/aop.h>
#include <linux/sysfs.h>
#include <linux/types.h>
#include <linux/unaligned.h>

/* EPIC commands of the service (the subtype; data follows a le32 0) */
#define AOP_BUTTON_CMD_ENABLE		0x24	/* u8: button sensor on or off */
#define AOP_BUTTON_CMD_INJECT		0x25	/* one click-algorithm result */
#define AOP_BUTTON_INJECT_LEN		0x78

/* Offsets in a click-algorithm result (the firmware's copy at Button+0x528) */
#define AOP_BUTTON_INJ_TOUCH		0x08
#define AOP_BUTTON_INJ_STATE		0x09
#define AOP_BUTTON_INJ_PROGRESS		0x0a
#define AOP_BUTTON_INJ_COUNT		0x0f
#define AOP_BUTTON_INJ_TERMINAL		0x10

/* Generic service commands (firmware dispatcher 0x0101ded0) */
#define AOP_CMD_GET_PROPERTY		0x0a	/* le32 key; reply: the value */

/* Service properties */
#define AOP_BUTTON_PROP_REPORT_INTERVAL	0x00	/* le32 us: the sampling timer */
#define AOP_BUTTON_PROP_CLICK_STATE	0xd8	/* struct aop_button_click_state */
#define AOP_BUTTON_PROP_VERBOSE		0x28	/* u8: log click events to syslog */

#define AOP_BUTTON_REPORT		0xc4
#define AOP_BUTTON_REPORT_ID		0x80
#define AOP_BUTTON_REPORT_LEN		118
#define AOP_BUTTON_REPORT_MIN		17	/* through the force field */

#define AOP_BUTTON_OFF_MENU		1
#define AOP_BUTTON_OFF_TOUCH		2
#define AOP_BUTTON_OFF_COUNT		4
#define AOP_BUTTON_OFF_LONG		5
#define AOP_BUTTON_OFF_TERMINAL		6
#define AOP_BUTTON_OFF_SPEED		7
#define AOP_BUTTON_OFF_STAGE		8
#define AOP_BUTTON_OFF_PROGRESS		9
#define AOP_BUTTON_OFF_FORCE		13

/*
 * Click states of the firmware's table: single, double and triple click
 * (down, up) are 0 to 5, a long press 14 (down) and 15 (up).
 */
#define AOP_BUTTON_STATE_SINGLE_DOWN	0
#define AOP_BUTTON_STATE_SINGLE_UP	1
#define AOP_BUTTON_STATE_LONG_DOWN	14
#define AOP_BUTTON_STATE_LONG_UP	15
#define AOP_BUTTON_SPEEDS		3
#define AOP_BUTTON_NO_HAPTIC		(-1)

/*
 * How long a press lasts before it is a long press. The firmware takes it
 * from the long-press entry of speed 1 and counts in its timestamp unit,
 * microseconds as far as its click algorithm shows.
 */
#define AOP_BUTTON_LONG_PRESS		1000000ULL

/* One entry of the click-state table, as the firmware takes it (37 bytes) */
struct aop_button_click_state {
	__le32 state;
	__le32 speed;
	u8 enable;
	__le32 gain;
	__le64 min_time;
	__le64 max_time;
	__le32 slot;
	__le32 haptic_type;
} __packed;

static bool activate = true;
module_param(activate, bool, 0444);
MODULE_PARM_DESC(activate, "Send the service's enable command (0x24) at probe");

/*
 * The firmware samples the button sensor on a timer whose period is the
 * service's report interval (property 0); with 0 it only samples once per
 * finger-detect event. iOS sends the interval its user space asks for.
 */
static unsigned int report_interval_us = 10000;
module_param(report_interval_us, uint, 0444);
MODULE_PARM_DESC(report_interval_us, "Sampling period sent to the AOP (property 0), in microseconds");

static bool verbose;
module_param(verbose, bool, 0444);
MODULE_PARM_DESC(verbose, "Make the AOP firmware log every click event to its syslog");

struct apple_aop_button {
	struct device *dev;
	const struct apple_aop_service *service;
	struct input_dev *keys;
	struct input_dev *force;
	unsigned long reports;
	bool dumped;
	bool warned_id;
};

static void apple_aop_button_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct apple_aop_button *button = cookie;
	const u8 *report = data;
	s32 force;

	if (subtype != AOP_BUTTON_REPORT)
		return;
	button->reports++;

	if (!button->dumped) {
		button->dumped = true;
		dev_info(button->dev, "first report, %zu bytes\n", len);
		print_hex_dump(KERN_INFO, "apple-aop-button: ", DUMP_PREFIX_OFFSET, 16, 1,
			       data, min_t(size_t, len, 32), false);
	}

	if (len < AOP_BUTTON_REPORT_MIN)
		return;
	if (report[0] != AOP_BUTTON_REPORT_ID) {
		if (len != AOP_BUTTON_REPORT_LEN)
			return;
		/* The length fits, so take it: the ID is the only doubt */
		if (!button->warned_id) {
			button->warned_id = true;
			dev_warn(button->dev, "report ID %#04x, expected %#04x\n",
				 report[0], AOP_BUTTON_REPORT_ID);
		}
	}

	dev_dbg(button->dev,
		"menu %u touch %u count %u long %u terminal %u speed %u stage %u progress %#x force %d\n",
		report[AOP_BUTTON_OFF_MENU], report[AOP_BUTTON_OFF_TOUCH],
		report[AOP_BUTTON_OFF_COUNT], report[AOP_BUTTON_OFF_LONG],
		report[AOP_BUTTON_OFF_TERMINAL], report[AOP_BUTTON_OFF_SPEED],
		report[AOP_BUTTON_OFF_STAGE],
		get_unaligned_le32(report + AOP_BUTTON_OFF_PROGRESS),
		(s32)get_unaligned_le32(report + AOP_BUTTON_OFF_FORCE));

	input_report_key(button->keys, KEY_HOMEPAGE, report[AOP_BUTTON_OFF_MENU] != 0);
	input_sync(button->keys);

	force = (s32)get_unaligned_le32(report + AOP_BUTTON_OFF_FORCE);
	input_report_abs(button->force, ABS_PRESSURE, clamp(force, 0, S16_MAX));
	input_report_abs(button->force, ABS_MISC,
			 min_t(u32, get_unaligned_le32(report + AOP_BUTTON_OFF_PROGRESS),
			       S32_MAX));
	input_sync(button->force);
}

static int apple_aop_button_command(struct apple_aop_button *button, u16 command, u8 value)
{
	u8 buf[5] = { 0, 0, 0, 0, value };	/* le32 0, then the data */

	/* Negative: no answer; positive: the firmware's return code */
	return apple_aop_call(button->service, command, buf, sizeof(buf), NULL, 0);
}

static int apple_aop_button_set_state(struct apple_aop_button *button, u32 state,
				      u32 speed, u64 max_time)
{
	struct aop_button_click_state entry = {
		.state = cpu_to_le32(state),
		.speed = cpu_to_le32(speed),
		.enable = 1,
		.max_time = cpu_to_le64(max_time),
		.slot = cpu_to_le32((u32)AOP_BUTTON_NO_HAPTIC),
	};

	return apple_aop_set_property(button->service, AOP_BUTTON_PROP_CLICK_STATE,
				      &entry, sizeof(entry));
}

/*
 * Enable single clicks and long presses at every speed. Double and triple
 * clicks stay off: the firmware then ends every click sequence after one
 * press, so every press and release is a report of state 0, 1, 14 or 15.
 */
static int apple_aop_button_configure(struct apple_aop_button *button)
{
	static const u32 states[] = {
		AOP_BUTTON_STATE_SINGLE_DOWN, AOP_BUTTON_STATE_SINGLE_UP,
		AOP_BUTTON_STATE_LONG_DOWN, AOP_BUTTON_STATE_LONG_UP,
	};
	unsigned int i, speed;
	int ret;

	for (speed = 0; speed < AOP_BUTTON_SPEEDS; speed++) {
		for (i = 0; i < ARRAY_SIZE(states); i++) {
			u64 max_time = 0;

			if (states[i] == AOP_BUTTON_STATE_LONG_DOWN ||
			    states[i] == AOP_BUTTON_STATE_LONG_UP)
				max_time = AOP_BUTTON_LONG_PRESS;
			ret = apple_aop_button_set_state(button, states[i], speed, max_time);
			if (ret)
				return dev_err_probe(button->dev, ret,
						     "click state %u speed %u\n", states[i], speed);
		}
	}

	return 0;
}

static int apple_aop_button_set_u32(struct apple_aop_button *button, u32 key, u32 value)
{
	__le32 le = cpu_to_le32(value);

	return apple_aop_set_property(button->service, key, &le, sizeof(le));
}

/*
 * Hand the firmware one click-algorithm result, as its click algorithm does:
 * a single click, down (1) or up (0). It goes through the firmware's click
 * table and report path, without the sensor.
 */
static ssize_t simulate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct apple_aop_button *button = dev_get_drvdata(dev);
	u8 msg[4 + AOP_BUTTON_INJECT_LEN] = { };	/* le32 0, then the result */
	u8 *res = msg + 4;
	bool down;
	int ret;

	ret = kstrtobool(buf, &down);
	if (ret)
		return ret;

	/* Timestamp 0: the firmware takes the current time */
	res[AOP_BUTTON_INJ_TOUCH] = down;
	res[AOP_BUTTON_INJ_STATE] = down;
	put_unaligned_le32(down ? 0x10000 : 0, res + AOP_BUTTON_INJ_PROGRESS);
	res[AOP_BUTTON_INJ_COUNT] = 1;
	res[AOP_BUTTON_INJ_TERMINAL] = !down;

	ret = apple_aop_call(button->service, AOP_BUTTON_CMD_INJECT, msg, sizeof(msg), NULL, 0);
	if (ret) {
		dev_warn(dev, "inject command returned %#x\n", ret);
		return ret < 0 ? ret : -EIO;
	}
	return count;
}
static DEVICE_ATTR_WO(simulate);

static struct attribute *apple_aop_button_attrs[] = {
	&dev_attr_simulate.attr,
	NULL
};
ATTRIBUTE_GROUPS(apple_aop_button);

static int apple_aop_get_property(const struct apple_aop_service *service, u32 key,
				  void *value, size_t len)
{
	u8 req[8] = { };	/* le32 0, then the key */

	put_unaligned_le32(key, req + 4);
	return apple_aop_call(service, AOP_CMD_GET_PROPERTY, req, sizeof(req), value, len);
}

/* Read back properties of a service: return code and the first bytes */
static void apple_aop_show_properties(struct seq_file *s,
				      const struct apple_aop_service *service,
				      const u32 *keys, unsigned int count, size_t len)
{
	u8 value[32];
	unsigned int i;
	int ret;

	for (i = 0; i < count; i++) {
		memset(value, 0, sizeof(value));
		ret = apple_aop_get_property(service, keys[i], value, min(len, sizeof(value)));
		seq_printf(s, "%#04x: %d %*phN\n", keys[i], ret, (int)min(len, sizeof(value)), value);
	}
}

static void apple_aop_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

/* A debugfs directory per child, named after the device */
static struct dentry *apple_aop_debugfs_dir(struct device *dev)
{
	struct dentry *dir = debugfs_create_dir(dev_name(dev), NULL);

	if (IS_ERR(dir) || devm_add_action_or_reset(dev, apple_aop_debugfs_remove, dir))
		return NULL;
	return dir;
}

/*
 * Button properties worth reading back (getProperty 0x0100b800): 0 report
 * interval (+0xe54), 0xd4 button down (+0x60d), 0xd5 (+0x600), 0xd9 disabled
 * by property 0xd9 (+0xe58), 0xdd asset timer, 0xd0 and 0xd1 two counters.
 */
static int apple_aop_button_props_show(struct seq_file *s, void *unused)
{
	static const u32 keys[] = { 0x00, 0xd4, 0xd5, 0xd9, 0xdd, 0xd0, 0xd1 };
	struct apple_aop_button *button = dev_get_drvdata(s->private);

	apple_aop_show_properties(s, button->service, keys, ARRAY_SIZE(keys), 9);
	seq_printf(s, "reports %lu\n", button->reports);
	return 0;
}

static void apple_aop_button_stop(void *data)
{
	struct apple_aop_button *button = data;

	/* As iOS does when the service powers down: stop the sampling timer */
	apple_aop_button_set_u32(button, AOP_BUTTON_PROP_REPORT_INTERVAL, 0);

	/*
	 * The service stays enabled and the table stays filled: the firmware
	 * keeps both until the AOP restarts, and a later probe sets them again.
	 */
	apple_aop_unlisten(button->service);
	dev_info(button->dev, "%lu reports\n", button->reports);
}

static int apple_aop_button_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_aop_service *service = dev_get_platdata(dev);
	struct apple_aop_button *button;
	struct dentry *dir;
	u8 on = 1;
	int ret;

	if (!service)
		return -ENODEV;

	button = devm_kzalloc(dev, sizeof(*button), GFP_KERNEL);
	if (!button)
		return -ENOMEM;
	button->dev = dev;
	button->service = service;
	platform_set_drvdata(pdev, button);

	button->keys = devm_input_allocate_device(dev);
	if (!button->keys)
		return -ENOMEM;
	button->keys->name = "Apple Home Button";
	button->keys->phys = "apple-aop-button/input0";
	button->keys->id.bustype = BUS_HOST;
	input_set_capability(button->keys, EV_KEY, KEY_HOMEPAGE);

	/*
	 * The force (grams by the firmware's report descriptor, unchecked) and
	 * the progress towards the click (16.16), on a device of their
	 * own so that the key device stays a plain keyboard for user space.
	 */
	button->force = devm_input_allocate_device(dev);
	if (!button->force)
		return -ENOMEM;
	button->force->name = "Apple Home Button Force";
	button->force->phys = "apple-aop-button/input1";
	button->force->id.bustype = BUS_HOST;
	input_set_abs_params(button->force, ABS_PRESSURE, 0, S16_MAX, 0, 0);
	input_set_abs_params(button->force, ABS_MISC, 0, S32_MAX, 0, 0);

	ret = input_register_device(button->keys);
	if (ret)
		return ret;
	ret = input_register_device(button->force);
	if (ret)
		return ret;

	ret = apple_aop_listen(service, apple_aop_button_report, button);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apple_aop_button_stop, button);
	if (ret)
		return ret;

	if (verbose) {
		ret = apple_aop_set_property(service, AOP_BUTTON_PROP_VERBOSE, &on, sizeof(on));
		if (ret)
			dev_warn(dev, "verbose logging not enabled: %d\n", ret);
	}

	ret = apple_aop_button_configure(button);
	if (ret)
		return ret;

	ret = apple_aop_button_set_u32(button, AOP_BUTTON_PROP_REPORT_INTERVAL,
				       report_interval_us);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the report interval\n");

	if (activate) {
		ret = apple_aop_button_command(button, AOP_BUTTON_CMD_ENABLE, 1);
		if (ret)
			dev_warn(dev, "enable command returned %#x\n", ret);
	}

	dir = apple_aop_debugfs_dir(dev);
	if (dir)
		debugfs_create_devm_seqfile(dev, "properties", dir, apple_aop_button_props_show);

	dev_info(dev, "Home button ready on endpoint %#x channel %u%s\n",
		 service->endpoint, service->channel, activate ? ", enabled" : "");
	return 0;
}

/*
 * "turtle": the AOP's AD7149 service (AD7149.cpp), which samples the button's
 * capacitance sensor for the button service. iOS hands it the unit's factory
 * calibration from syscfg (AppleSPU table fffffff006d8e668), then the
 * calibration state (property 0x3d). The firmware takes 0x0b (48 bytes),
 * 0xd0 (16), 0xd1 (28) and 0xd6 (56), each with its own magic and checksum,
 * and rejects 0xd5. Property 0x3d, any value, marks its calibration complete
 * and stops its 60 s fallback timer (0x01056788); without it the fallback
 * marks it complete uncalibrated. It samples nothing before either.
 */
static const struct apple_aop_calibration apple_aop_turtle_calibration[] = {
	{ "apple,bt-pico-cal", 0x0b, 1 },
	{ "apple,orb-offset-cal", 0xd0, 1 },
	{ "apple,bt-inverse-filter-cal", 0xd1, 1 },
	{ "apple,turtle-temperature-cal", 0xd5, 0 },
	{ "apple,turtle-hot-probe-cal", 0xd6, 1 },
};

struct apple_aop_svc {
	const struct apple_aop_service *service;
	struct mutex lock; /* mesa: one reset notice pair at a time */
};

/* AD7149 properties (getProperty, firmware vtable 0x01072914 slot 7) */
static int apple_aop_turtle_props_show(struct seq_file *s, void *unused)
{
	static const u32 keys[] = { 0x00, 0x0f, 0x10, 0x11, 0xd2 };
	struct apple_aop_svc *child = dev_get_drvdata(s->private);

	apple_aop_show_properties(s, child->service, keys, ARRAY_SIZE(keys), 4);
	return 0;
}

static int apple_aop_turtle_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_aop_service *service = dev_get_platdata(dev);
	struct apple_aop_svc *child;
	struct dentry *dir;
	int ret;

	if (!service)
		return -ENODEV;
	child = devm_kzalloc(dev, sizeof(*child), GFP_KERNEL);
	if (!child)
		return -ENOMEM;
	child->service = service;
	mutex_init(&child->lock);
	platform_set_drvdata(pdev, child);

	ret = apple_aop_calibrate(service, dev, apple_aop_turtle_calibration,
				  ARRAY_SIZE(apple_aop_turtle_calibration));
	if (ret)
		dev_warn(dev, "calibration state not sent: %d\n", ret);

	dir = apple_aop_debugfs_dir(dev);
	if (dir)
		debugfs_create_devm_seqfile(dev, "properties", dir, apple_aop_turtle_props_show);
	return 0;
}

static const struct of_device_id apple_aop_turtle_of_match[] = {
	{ .compatible = "apple,t8010-aop-turtle" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_turtle_of_match);

static struct platform_driver apple_aop_turtle_driver = {
	.driver = {
		.name = "apple-aop-turtle",
		.of_match_table = apple_aop_turtle_of_match,
	},
	.probe = apple_aop_turtle_probe,
};

/*
 * "mesa": the AOP's side of the Touch ID sensor (Mesa.cpp). The button
 * service samples nothing until this service has read "reset complete"
 * (bit 3 of the sensor's status) and broadcast it (event 6, 0x01016d80).
 * It only reads the sensor after the AP's reset notices: command 0x20
 * ("reset begin", before the AP turns the sensor's rails off) and 0x21
 * ("reset end", 10 ms after they are back on), as iOS's AppleSPUMesaDriver
 * sends them around every power cycle. 0x21 without 0x20 stops the AOP
 * firmware (assert in 0x0101715c), so they only go out as a pair.
 *
 * Writing 1 to "reset_notify" sends the pair, without a power cycle: the
 * Touch ID sensor's rails are not under this driver's control.
 */
#define AOP_MESA_CMD_RESET_BEGIN	0x20
#define AOP_MESA_CMD_RESET_END		0x21

static int apple_aop_mesa_command(struct apple_aop_svc *child, u16 command)
{
	u8 buf[4] = { };	/* le32 0, no data */

	return apple_aop_call(child->service, command, buf, sizeof(buf), NULL, 0);
}

static ssize_t reset_notify_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct apple_aop_svc *child = dev_get_drvdata(dev);
	bool go;
	int ret;

	ret = kstrtobool(buf, &go);
	if (ret)
		return ret;
	if (!go)
		return count;

	mutex_lock(&child->lock);
	ret = apple_aop_mesa_command(child, AOP_MESA_CMD_RESET_BEGIN);
	/*
	 * A command whose answer is late still took effect (seen with 0x24 and
	 * 0x25), so a timeout still needs the end notice; any other failure
	 * means the begin notice was not taken, and an end notice alone
	 * would stop the firmware.
	 */
	if (ret && ret != -ETIMEDOUT) {
		mutex_unlock(&child->lock);
		dev_warn(dev, "reset begin returned %#x, no reset end sent\n", ret);
		return ret < 0 ? ret : -EIO;
	}
	if (ret)
		dev_warn(dev, "reset begin timed out, sending reset end anyway\n");
	msleep(10);
	ret = apple_aop_mesa_command(child, AOP_MESA_CMD_RESET_END);
	mutex_unlock(&child->lock);
	if (ret) {
		dev_warn(dev, "reset end returned %#x\n", ret);
		return ret < 0 ? ret : -EIO;
	}
	return count;
}
static DEVICE_ATTR_WO(reset_notify);

static struct attribute *apple_aop_mesa_attrs[] = {
	&dev_attr_reset_notify.attr,
	NULL
};
ATTRIBUTE_GROUPS(apple_aop_mesa);

static int apple_aop_mesa_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_aop_service *service = dev_get_platdata(dev);
	struct apple_aop_svc *child;

	if (!service)
		return -ENODEV;
	child = devm_kzalloc(dev, sizeof(*child), GFP_KERNEL);
	if (!child)
		return -ENOMEM;
	child->service = service;
	mutex_init(&child->lock);
	platform_set_drvdata(pdev, child);
	return 0;
}

static const struct of_device_id apple_aop_mesa_of_match[] = {
	{ .compatible = "apple,t8010-aop-mesa" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_mesa_of_match);

static struct platform_driver apple_aop_mesa_driver = {
	.driver = {
		.name = "apple-aop-mesa",
		.of_match_table = apple_aop_mesa_of_match,
		.dev_groups = apple_aop_mesa_groups,
	},
	.probe = apple_aop_mesa_probe,
};

static const struct of_device_id apple_aop_button_of_match[] = {
	{ .compatible = "apple,t8010-aop-button" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_button_of_match);

static struct platform_driver apple_aop_button_driver = {
	.driver = {
		.name = "apple-aop-button",
		.of_match_table = apple_aop_button_of_match,
		.dev_groups = apple_aop_button_groups,
	},
	.probe = apple_aop_button_probe,
};
static struct platform_driver *const apple_aop_button_drivers[] = {
	&apple_aop_button_driver,
	&apple_aop_turtle_driver,
	&apple_aop_mesa_driver,
};

static int __init apple_aop_button_init(void)
{
	return platform_register_drivers(apple_aop_button_drivers,
					 ARRAY_SIZE(apple_aop_button_drivers));
}
module_init(apple_aop_button_init);

static void __exit apple_aop_button_exit(void)
{
	platform_unregister_drivers(apple_aop_button_drivers,
				    ARRAY_SIZE(apple_aop_button_drivers));
}
module_exit(apple_aop_button_exit);

MODULE_DESCRIPTION("Apple AOP Home button, AD7149 and Mesa services (iPhone 7)");
MODULE_LICENSE("Dual MIT/GPL");

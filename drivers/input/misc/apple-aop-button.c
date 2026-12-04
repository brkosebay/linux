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
 * enabled, and the table starts out empty; on iOS user space fills it, and
 * this driver sends the table iOS uses. The slot of an entry is the haptic
 * asset the AOP plays for that state: one of the four waveforms the haptics
 * FPGA ("Maggie") holds. This driver writes it with -1, no click, until
 * Maggie's driver reports the waveforms loaded (<linux/soc/apple/maggie.h>),
 * and then with iOS's slots; before that it tells the AOP that Maggie is
 * ready (command 0x26), as iOS's button driver does. The "haptics" attribute
 * turns the click off (0) and on again (1).
 * The button's touch path and its sensor setup only run once the service is
 * enabled (command 0x24), the sensor is only sampled periodically with a
 * report interval (property 0) set, and not at all before the AOP has seen
 * the Touch ID sensor come out of an announced reset (the "mesa" service
 * below).
 *
 * Writing 1 or 0 to the "simulate" attribute hands the firmware a click
 * result of its own format (command 0x25): a report without the sensor.
 * It shares the firmware's one result buffer with the sensor, which plays no
 * click here; "simulate_press" asks for Apple's simulated press (0x2a), which
 * goes through the click algorithm and plays the click like a real press.
 *
 * The AOP runs on while the system sleeps (suspend-to-idle), and so do its
 * mailbox interrupts, so a report reaches this driver in sleep as it does
 * awake. A press wakes the system. iOS instead sets the report interval to 0
 * for sleep (AppleSPUHIDDriver's power state 0), so that the firmware only
 * samples after a finger-detect event, and restores it on wake; with
 * sleep_sampling=0 this driver does the same, wakes the system on the first
 * report that sees the finger and restores the interval at once, so that the
 * press that follows is sampled and clicks.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/kstrtox.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/apple-mesa-reset.h>
#include <linux/regulator/consumer.h>
#include <linux/printk.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/sprintf.h>
#include <linux/soc/apple/aop.h>
#include <linux/soc/apple/maggie.h>
#include <linux/sysfs.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* EPIC commands of the service (the subtype; data follows a le32 0) */
#define AOP_BUTTON_CMD_ENABLE		0x24	/* u8: button sensor on or off */
#define AOP_BUTTON_CMD_INJECT		0x25	/* one click-algorithm result */
#define AOP_BUTTON_CMD_MAGGIE_READY	0x26	/* u8 1: the haptics FPGA is configured */
#define AOP_BUTTON_CMD_SIMULATE_PRESS	0x2a	/* none, or le32 delay s, le32 duration ms */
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

/*
 * Error status: six le32 masks, one per component (general, Mesa, AD7149,
 * Arc, speaker, Maggie), and a le64 time stamp. Sent whenever a component
 * reports an error bit to the service, set or cleared.
 */
#define AOP_BUTTON_REPORT_ERRORS	0xe1
#define AOP_BUTTON_ERRORS_MESA		4	/* offset of Mesa's mask */
#define AOP_BUTTON_ERRORS_LEN		24	/* the masks */

#define AOP_BUTTON_OFF_MENU		1
#define AOP_BUTTON_OFF_TOUCH		2
#define AOP_BUTTON_OFF_COUNT		4
#define AOP_BUTTON_OFF_LONG		5
#define AOP_BUTTON_OFF_TERMINAL		6
#define AOP_BUTTON_OFF_SPEED		7
#define AOP_BUTTON_OFF_STAGE		8
#define AOP_BUTTON_OFF_PROGRESS		9
#define AOP_BUTTON_OFF_FORCE		13

/* Click speeds of the firmware's table: each state has an entry per speed */
#define AOP_BUTTON_SPEEDS		3
#define AOP_BUTTON_NO_HAPTIC		(-1)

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

/*
 * The table iOS 14.1 leaves in the firmware once SpringBoard is up (its
 * second batch, logged by AppleSPUButtonDriver as "SSHB_ASSET CONFIG/UPDATE").
 * States: 0/1 first press down/up, 2/3 second press down/up, 14/15 long
 * press down/up; 6 to 9 are enabled by iOS without an asset. Times are in
 * microseconds, gains 16.16. Every entry holds at all three speeds. The
 * firmware takes the double-click window from state 2, the long-press time
 * from state 14's maximum and the maximum click count (2) from states 2 and
 * 4 (disabled). iOS gives the press states haptic assets 0 to 3 (the click),
 * per speed: 0 and 1 the first click (slow press, faster press), 2 and 3 the
 * second click of a double click. They stay at -1 until the haptics driver
 * has loaded the waveforms and the "haptics" attribute asks for them.
 */
static const struct {
	u8 state;
	u32 gain;
	u32 min_time;
	u32 max_time;
	s8 slot[AOP_BUTTON_SPEEDS];
} apple_aop_button_click_table[] = {
	{  0, 0x10000,      0,      0, {  0,  1,  1 } },
	{  1, 0x08000,      0,      0, {  0,  1,  1 } },
	{  2, 0x10000, 250000, 349999, {  2,  3,  3 } },
	{  3, 0x08000,      0,      0, {  2,  3,  3 } },
	{  6,       0,      0,      0, { -1, -1, -1 } },
	{  7,       0,      0,      0, { -1, -1, -1 } },
	{  8,       0, 250000, 349999, { -1, -1, -1 } },
	{  9,       0,      0,      0, { -1, -1, -1 } },
	{ 14,       0, 200000, 400000, { -1, -1, -1 } },
	{ 15, 0x08000,      0,      0, {  0,  1,  1 } },
};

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

static bool sleep_sampling = true;
module_param(sleep_sampling, bool, 0644);
MODULE_PARM_DESC(sleep_sampling,
		 "Keep sampling the button while the system sleeps; 0: iOS's way, sampling stops and a finger on the button wakes the system");

struct apple_aop_button {
	struct device *dev;
	const struct apple_aop_service *service;
	struct input_dev *keys;
	struct input_dev *force;
	unsigned long reports;
	unsigned long wakes;
	bool dumped;

	/* The click, from Maggie's notifier */
	struct device_node *maggie;
	struct notifier_block maggie_nb;
	struct mutex haptics_lock;	/* the click table and the flags below */
	bool maggie_ready;
	bool waveforms;
	bool haptics;
	bool warned_id;
	bool down;		/* the last report's button state */
	bool asleep;		/* between suspend and resume */
	bool woke;		/* this sleep's wake was asked for */
	struct mutex interval_lock; /* the report interval and "stopped" */
	bool stopped;		/* report interval 0 for sleep */
	struct work_struct resample;
};

static void apple_aop_mesa_error_status(u32 errors);

/* Wake the system, once per sleep in the log */
static void apple_aop_button_wake(struct apple_aop_button *button, const char *why)
{
	pm_wakeup_hard_event(button->dev);
	if (READ_ONCE(button->asleep) && !button->woke) {
		button->woke = true;
		button->wakes++;
		dev_info(button->dev, "%s woke the system\n", why);
	}
}

static void apple_aop_button_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct apple_aop_button *button = cookie;
	const u8 *report = data;
	bool down, finger;
	s32 force;

	if (subtype == AOP_BUTTON_REPORT_ERRORS && len >= AOP_BUTTON_ERRORS_LEN) {
		dev_dbg(button->dev, "error status %*ph\n", AOP_BUTTON_ERRORS_LEN, report);
		apple_aop_mesa_error_status(get_unaligned_le32(report + AOP_BUTTON_ERRORS_MESA));
		return;
	}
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

	/*
	 * A press wakes the system, also a press that comes while it is going
	 * to sleep. With sampling stopped for sleep, the firmware only reports
	 * after a finger-detect event: the finger wakes the system, and
	 * sampling starts again for the press that follows; not in a sleep
	 * the button may not wake. Neither waits for the AOP here: its
	 * replies come through this same path.
	 */
	down = report[AOP_BUTTON_OFF_MENU] != 0;
	finger = report[AOP_BUTTON_OFF_TOUCH] != 0;
	if (READ_ONCE(button->stopped) && (finger || down) &&
	    (!READ_ONCE(button->asleep) || device_may_wakeup(button->dev))) {
		queue_work(system_highpri_wq, &button->resample);
		apple_aop_button_wake(button, down ? "press" : "finger");
	} else if (down && !button->down) {
		apple_aop_button_wake(button, "press");
	}
	button->down = down;

	input_report_key(button->keys, KEY_HOMEPAGE, down);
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

/* Write the click table; with @slots, iOS's haptic slots, else -1 (no click) */
static int apple_aop_button_configure(struct apple_aop_button *button, bool slots)
{
	struct aop_button_click_state entry = {
		.enable = 1,
		.slot = cpu_to_le32((u32)AOP_BUTTON_NO_HAPTIC),
	};
	unsigned int i, speed;
	int ret;

	for (i = 0; i < ARRAY_SIZE(apple_aop_button_click_table); i++) {
		entry.state = cpu_to_le32(apple_aop_button_click_table[i].state);
		entry.gain = cpu_to_le32(apple_aop_button_click_table[i].gain);
		entry.min_time = cpu_to_le64(apple_aop_button_click_table[i].min_time);
		entry.max_time = cpu_to_le64(apple_aop_button_click_table[i].max_time);

		for (speed = 0; speed < AOP_BUTTON_SPEEDS; speed++) {
			entry.speed = cpu_to_le32(speed);
			entry.slot = cpu_to_le32((u32)(slots ?
					apple_aop_button_click_table[i].slot[speed] :
					AOP_BUTTON_NO_HAPTIC));
			ret = apple_aop_set_property(button->service, AOP_BUTTON_PROP_CLICK_STATE,
						     &entry, sizeof(entry));
			if (ret)
				return dev_err_probe(button->dev, ret, "click state %u speed %u\n",
						     apple_aop_button_click_table[i].state, speed);
		}
	}

	return 0;
}

/*
 * Maggie's steps: once it is calibrated, tell the AOP that it is ready, as
 * iOS's button driver does; once its slots hold the waveforms, write the
 * click table with iOS's slots, unless the click was turned off.
 */
static int apple_aop_button_maggie_event(struct notifier_block *nb, unsigned long event,
					 void *data)
{
	struct apple_aop_button *button = container_of(nb, struct apple_aop_button, maggie_nb);
	int ret = 0;

	mutex_lock(&button->haptics_lock);
	switch (event) {
	case APPLE_MAGGIE_CALIBRATED:
		ret = apple_aop_button_command(button, AOP_BUTTON_CMD_MAGGIE_READY, 1);
		if (ret) {
			dev_err(button->dev, "Maggie ready returned %#x\n", ret);
			ret = ret < 0 ? ret : -EIO;
			break;
		}
		button->maggie_ready = true;
		dev_info(button->dev, "told the AOP that Maggie is ready\n");
		break;
	case APPLE_MAGGIE_WAVEFORMS:
		button->waveforms = true;
		if (!button->haptics)
			break;
		ret = apple_aop_button_configure(button, true);
		if (ret)
			ret = ret < 0 ? ret : -EIO;
		else
			dev_info(button->dev, "click table written with iOS's slots\n");
		break;
	case APPLE_MAGGIE_STOPPED:
		button->waveforms = false;
		button->maggie_ready = false;
		apple_aop_button_configure(button, false);
		break;
	}
	mutex_unlock(&button->haptics_lock);
	return notifier_from_errno(ret);
}

/*
 * 1: the click (iOS's slots, once Maggie holds the waveforms), the default;
 * 0: no click, every slot -1.
 */
static ssize_t haptics_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct apple_aop_button *button = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(button->haptics));
}

static ssize_t haptics_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct apple_aop_button *button = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	mutex_lock(&button->haptics_lock);
	ret = 0;
	if (button->waveforms || !on)
		ret = apple_aop_button_configure(button, on && button->waveforms);
	if (!ret)
		WRITE_ONCE(button->haptics, on);
	mutex_unlock(&button->haptics_lock);
	if (ret)
		return ret < 0 ? ret : -EIO;
	return count;
}
static DEVICE_ATTR_RW(haptics);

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

/*
 * Apple's own simulated press (command 0x2a, logged by the firmware as
 * "Simulate Button Press after %d seconds"): the firmware queues a touch, the
 * press 25 ms later, the release after the duration (at least 30 ms) and the
 * lift 25 ms later, and runs them through its click algorithm as it does a
 * real press, haptic click included. Write "<delay s> <duration ms>", or
 * nothing for no delay and the shortest press. Refused until Maggie holds
 * the waveforms, as there is nothing to play before.
 */
static ssize_t simulate_press_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct apple_aop_button *button = dev_get_drvdata(dev);
	u32 delay_s = 0, duration_ms = 0;
	u8 msg[12] = { };	/* le32 0, then the two values */
	int n, ret;

	n = sscanf(buf, "%u %u", &delay_s, &duration_ms);
	if (n == 1 || delay_s > 60 || duration_ms > 10000)
		return -EINVAL;
	if (!READ_ONCE(button->maggie_ready) || !READ_ONCE(button->waveforms)) {
		dev_warn(dev, "simulated press refused: Maggie holds no waveforms\n");
		return -EPERM;
	}

	put_unaligned_le32(delay_s, msg + 4);
	put_unaligned_le32(duration_ms, msg + 8);
	ret = apple_aop_call(button->service, AOP_BUTTON_CMD_SIMULATE_PRESS, msg, sizeof(msg),
			     NULL, 0);
	if (ret) {
		dev_warn(dev, "simulated press returned %#x\n", ret);
		return ret < 0 ? ret : -EIO;
	}
	dev_info(dev, "simulated press: after %u s, %u ms\n", delay_s, duration_ms);
	return count;
}
static DEVICE_ATTR_WO(simulate_press);

static struct attribute *apple_aop_button_attrs[] = {
	&dev_attr_simulate.attr,
	&dev_attr_simulate_press.attr,
	&dev_attr_haptics.attr,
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
	seq_printf(s, "reports %lu\nwakes %lu\nsampling %s\n", button->reports, button->wakes,
		   READ_ONCE(button->stopped) ? "stopped" : "on");
	return 0;
}

static void apple_aop_button_unfollow(void *data)
{
	struct apple_aop_button *button = data;

	apple_maggie_unregister_notifier(button->maggie, &button->maggie_nb);
}

static void apple_aop_button_put_maggie(void *data)
{
	of_node_put(data);
}

/* Sampling back on, after a sleep that stopped it */
static void apple_aop_button_resample(struct work_struct *work)
{
	struct apple_aop_button *button = container_of(work, struct apple_aop_button, resample);
	int ret;

	mutex_lock(&button->interval_lock);
	if (button->stopped) {
		ret = apple_aop_button_set_u32(button, AOP_BUTTON_PROP_REPORT_INTERVAL,
					       report_interval_us);
		if (ret)
			dev_err(button->dev, "sampling not restarted: %d\n", ret);
		else
			WRITE_ONCE(button->stopped, false);
	}
	mutex_unlock(&button->interval_lock);
}

static int apple_aop_button_suspend(struct device *dev)
{
	struct apple_aop_button *button = dev_get_drvdata(dev);
	int ret;

	button->woke = false;
	WRITE_ONCE(button->asleep, true);
	if (sleep_sampling && device_may_wakeup(dev))
		return 0;

	/*
	 * iOS's power state 0. Without wake, nothing needs the samples. A
	 * failure only costs power: sampling goes on as awake.
	 */
	mutex_lock(&button->interval_lock);
	ret = apple_aop_button_set_u32(button, AOP_BUTTON_PROP_REPORT_INTERVAL, 0);
	if (ret)
		dev_warn(dev, "sampling not stopped for sleep: %d\n", ret);
	else
		WRITE_ONCE(button->stopped, true);
	mutex_unlock(&button->interval_lock);
	return 0;
}

static int apple_aop_button_resume(struct device *dev)
{
	struct apple_aop_button *button = dev_get_drvdata(dev);

	WRITE_ONCE(button->asleep, false);
	/* Not inline: resume does not wait for the AOP */
	if (READ_ONCE(button->stopped))
		queue_work(system_highpri_wq, &button->resample);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_aop_button_pm, apple_aop_button_suspend,
				apple_aop_button_resume);

static void apple_aop_button_stop(void *data)
{
	struct apple_aop_button *button = data;

	apple_aop_unlisten(button->service);
	cancel_work_sync(&button->resample);
	/* As iOS does when the service powers down: stop the sampling timer */
	apple_aop_button_set_u32(button, AOP_BUTTON_PROP_REPORT_INTERVAL, 0);

	/*
	 * The service stays enabled and the table stays filled: the firmware
	 * keeps both until the AOP restarts, and a later probe sets them again.
	 */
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
	INIT_WORK(&button->resample, apple_aop_button_resample);
	ret = devm_mutex_init(dev, &button->interval_lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, button);
	mutex_init(&button->haptics_lock);
	button->haptics = true;

	/* The haptics FPGA whose waveforms the AOP plays for the click */
	button->maggie = of_parse_phandle(dev->of_node, "apple,haptics", 0);
	if (button->maggie) {
		ret = devm_add_action_or_reset(dev, apple_aop_button_put_maggie, button->maggie);
		if (ret)
			return ret;
	}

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

	/* Home wakes the phone; power/wakeup in sysfs turns that off */
	ret = devm_device_init_wakeup(dev);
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

	ret = apple_aop_button_configure(button, false);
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

	if (button->maggie) {
		button->maggie_nb.notifier_call = apple_aop_button_maggie_event;
		ret = apple_maggie_register_notifier(button->maggie, &button->maggie_nb);
		if (ret) {
			/* The button works without its click */
			dev_warn(dev, "no click: cannot follow Maggie: %d\n", ret);
		} else {
			ret = devm_add_action_or_reset(dev, apple_aop_button_unfollow, button);
			if (ret)
				return ret;
		}
	}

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
 * service samples nothing until this service has seen "reset complete"
 * (bit 3 of the one status byte the AOP reads from the sensor) and
 * broadcast it (event 6); a reset begin clears it again (event 3). The AOP
 * only reads the sensor after a reset begin (command 0x20) and end (0x21)
 * from the AP: the end, once the count of begins is back to zero, turns the
 * sensor's lines back on ("isolator" service 0x23) and marks the sensor
 * present. 0x21 without 0x20 stops the AOP firmware (assert in 0x0101715c),
 * so the two only go out as a pair.
 *
 * iOS sends them around every power cycle of the sensor: AppleMesa's
 * powerOnReset (fffffff005e7f384, fffffff005e7f7d4) is reset begin, 3.0 V
 * off, 1.8 V off, 1.8 V on, 3.0 V on, then 10 ms and reset end
 * (AppleSPUMesaDriver fffffff005c4bf34, which holds a power assertion from
 * begin to end), with the delays of the sensor's node in Apple's device
 * tree. With a 3.0 V supply nothing goes over SPI in between. Linux has no
 * driver for the sensor itself, so this service owns its two supplies and
 * runs that sequence at probe, as iOS does at boot.
 *
 * The AOP reads the status when the button service asks it with command
 * 0x25 {0} before each sampling cycle. The same command from the AP takes
 * the same path (Mesa's command handler 0x01016bfc), so after the reset the
 * driver asks for a few reads itself rather than waiting for a cycle. Once a
 * read saw bit 3, later ones do nothing. The AOP logs "reset complete" to
 * its syslog; nothing returns it to the AP.
 *
 * A reset begin also starts a watchdog in the AOP (Mesa's timer at +0x1b8,
 * 10 s measured). Only a status read that sees "reset complete" stops it.
 * When it runs out (0x01017928), Mesa sets bit 2 of its mask in the button
 * service's error status, and the button service sends the masks to the AP
 * (report 0xe1, also on every later change). Once the sensor's heartbeat has
 * changed twice after a "reset complete", Mesa clears the bit again
 * ("Heartbeat has recovered" in the AOP's log).
 *
 * The sensor sets bit 3 only when it runs the patch that the Secure Enclave
 * hands out, so the reset at probe never completes and its watchdog always
 * runs out. A session that the sensor's driver started while that watchdog
 * was still running (0.5 s before its end) lost its patch load; sessions
 * started after it had run out loaded the patch. What the AOP does
 * differently in between is not known. So the sensor's driver is made to
 * wait until the AOP has given up on the last reset: for the error report,
 * or for the watchdog's time and a margin if the report does not come.
 */
#define AOP_MESA_CMD_RESET_BEGIN	0x20
#define AOP_MESA_CMD_RESET_END		0x21
#define AOP_MESA_CMD_STATUS		0x25	/* u8 0: read the sensor's status */
#define AOP_MESA_NOTICE_DELAY_MS	10	/* AppleSPUMesaDriver, before reset end */
#define AOP_MESA_STATUS_READS		10
#define AOP_MESA_STATUS_PERIOD_MS	100
#define AOP_MESA_ERR_WATCHDOG		BIT(2)	/* no "reset complete" in time */
#define AOP_MESA_WATCHDOG_MS		10000
#define AOP_MESA_WATCHDOG_MARGIN_MS	500

struct apple_aop_mesa_timing {
	unsigned int on_1v8_3v0_ms;
	unsigned int on_ms;
	unsigned int off_3v0_1v8_ms;
	unsigned int off_ms;
};

/*
 * iPhone 7 (D101 /arm-io/spi3/mesa): power-on-1v8-3v0-delay 3,
 * power-on-delay 7, power-off-3v0-1v8-delay 4, power-off-delay 6.
 */
static const struct apple_aop_mesa_timing apple_aop_mesa_t8010_timing = {
	.on_1v8_3v0_ms = 3,
	.on_ms = 7,
	.off_3v0_1v8_ms = 4,
	.off_ms = 6,
};

static bool mesa_reset = true;
module_param(mesa_reset, bool, 0444);
MODULE_PARM_DESC(mesa_reset, "Power-cycle the Touch ID sensor with the AOP's reset notices at probe");

struct apple_aop_mesa {
	struct device *dev;
	const struct apple_aop_service *service;
	const struct apple_aop_mesa_timing *timing;
	struct regulator *vdd18;
	struct regulator *vdd30;
	struct wakeup_source *ws;
	struct mutex lock; /* one reset at a time */

	/* The AOP's watchdog of the last reset begin, under the watch lock */
	wait_queue_head_t settled;
	unsigned long begin;	/* jiffies when the begin was answered */
	bool pending;		/* neither run out nor stopped yet */
	u32 errors;		/* Mesa's mask of the last error report */
};

/* The one Mesa service, for the button service's error reports */
static DEFINE_SPINLOCK(apple_aop_mesa_watch_lock);
static struct apple_aop_mesa *apple_aop_mesa_watch;

static void apple_aop_mesa_settle(struct apple_aop_mesa *mesa)
{
	mesa->pending = false;
	wake_up_all(&mesa->settled);
}

/*
 * Mesa's mask from the button service. The report comes for every change of
 * any component, so the bit alone says nothing while it is still set from
 * an earlier reset: then only a report near the watchdog's end is taken for
 * this reset's.
 */
static void apple_aop_mesa_error_status(u32 errors)
{
	bool is = errors & AOP_MESA_ERR_WATCHDOG;
	struct apple_aop_mesa *mesa;
	unsigned long late;
	bool was;

	spin_lock(&apple_aop_mesa_watch_lock);
	mesa = apple_aop_mesa_watch;
	if (mesa) {
		was = mesa->errors & AOP_MESA_ERR_WATCHDOG;
		mesa->errors = errors;
		late = mesa->begin + msecs_to_jiffies(AOP_MESA_WATCHDOG_MS -
						      AOP_MESA_WATCHDOG_MARGIN_MS);
		if (mesa->pending && (was != is || (is && time_after_eq(jiffies, late))))
			apple_aop_mesa_settle(mesa);
	}
	spin_unlock(&apple_aop_mesa_watch_lock);
}

static void apple_aop_mesa_unwatch(void *data)
{
	struct apple_aop_mesa *mesa = data;

	spin_lock(&apple_aop_mesa_watch_lock);
	if (apple_aop_mesa_watch == mesa)
		apple_aop_mesa_watch = NULL;
	spin_unlock(&apple_aop_mesa_watch_lock);
}

static int apple_aop_mesa_command(struct apple_aop_mesa *mesa, u16 command)
{
	u8 buf[4] = { };	/* le32 0, no data */

	return apple_aop_call(mesa->service, command, buf, sizeof(buf), NULL, 0);
}

static int apple_aop_mesa_read_status(struct apple_aop_mesa *mesa)
{
	u8 buf[5] = { };	/* le32 0, u8 0: a status read only */
	u8 reply[2];

	return apple_aop_call(mesa->service, AOP_MESA_CMD_STATUS, buf, sizeof(buf),
			      reply, sizeof(reply));
}

static int apple_aop_mesa_power_on(struct apple_aop_mesa *mesa)
{
	int ret;

	ret = regulator_enable(mesa->vdd18);
	if (ret)
		return ret;
	msleep(mesa->timing->on_1v8_3v0_ms);
	ret = regulator_enable(mesa->vdd30);
	if (ret) {
		regulator_disable(mesa->vdd18);
		return ret;
	}
	msleep(mesa->timing->on_ms);
	return 0;
}

static int apple_aop_mesa_power_off(struct apple_aop_mesa *mesa)
{
	int ret;

	ret = regulator_disable(mesa->vdd30);
	if (ret)
		return ret;
	msleep(mesa->timing->off_3v0_1v8_ms);
	ret = regulator_disable(mesa->vdd18);
	if (ret) {
		if (regulator_enable(mesa->vdd30))
			dev_err(mesa->dev, "3.0 V supply left off\n");
		return ret;
	}
	msleep(mesa->timing->off_ms);
	return 0;
}

/* AppleMesa's powerOnReset with AppleSPUMesaDriver's notices around it */
static int apple_aop_mesa_reset(struct apple_aop_mesa *mesa)
{
	struct device *dev = mesa->dev;
	int ret, pret;

	mutex_lock(&mesa->lock);
	__pm_stay_awake(mesa->ws);

	ret = apple_aop_mesa_command(mesa, AOP_MESA_CMD_RESET_BEGIN);
	if (ret) {
		/* Not taken: an end notice alone would stop the firmware */
		dev_err(dev, "reset begin returned %d, sensor left on\n", ret);
		goto out;
	}
	spin_lock(&apple_aop_mesa_watch_lock);
	mesa->begin = jiffies;
	mesa->pending = true;
	spin_unlock(&apple_aop_mesa_watch_lock);

	pret = apple_aop_mesa_power_off(mesa);
	if (!pret)
		pret = apple_aop_mesa_power_on(mesa);
	if (pret)
		dev_err(dev, "sensor power cycle failed: %d\n", pret);

	msleep(AOP_MESA_NOTICE_DELAY_MS);
	ret = apple_aop_mesa_command(mesa, AOP_MESA_CMD_RESET_END);
	if (ret)
		dev_err(dev, "reset end returned %d\n", ret);
	else
		ret = pret;
out:
	__pm_relax(mesa->ws);
	mutex_unlock(&mesa->lock);
	return ret;
}

/* For the sensor's own driver: the cycle alone, it reads the sensor itself */
static int apple_aop_mesa_sensor_reset(void *data)
{
	return apple_aop_mesa_reset(data);
}

/*
 * For the sensor's own driver, before a session: sleep until the AOP no
 * longer waits for the last reset to complete. Without the error report
 * (no driver on the button service) the watchdog's time has to do.
 */
static int apple_aop_mesa_sensor_ready(void *data)
{
	struct apple_aop_mesa *mesa = data;
	unsigned long end;
	bool pending;
	long left;

	spin_lock(&apple_aop_mesa_watch_lock);
	pending = mesa->pending;
	end = mesa->begin + msecs_to_jiffies(AOP_MESA_WATCHDOG_MS +
					     AOP_MESA_WATCHDOG_MARGIN_MS);
	spin_unlock(&apple_aop_mesa_watch_lock);
	if (!pending || time_after_eq(jiffies, end))
		return 0;

	left = end - jiffies;
	dev_info(mesa->dev, "the AOP still waits for the last reset, up to %u ms\n",
		 jiffies_to_msecs(left));
	left = wait_event_interruptible_timeout(mesa->settled, !READ_ONCE(mesa->pending),
						left);
	if (left < 0)
		return left;
	if (left)
		dev_info(mesa->dev, "the AOP gave up on the last reset\n");
	else
		dev_warn(mesa->dev, "no error report from the AOP, its watchdog time has passed\n");
	return 0;
}

static void apple_aop_mesa_reset_unregister(void *data)
{
	struct apple_aop_mesa *mesa = data;

	apple_mesa_reset_unregister(mesa->dev->of_node);
}

static int apple_aop_mesa_reset_and_read(struct apple_aop_mesa *mesa)
{
	unsigned int i, failed = 0;
	int ret;

	ret = apple_aop_mesa_reset(mesa);
	if (ret)
		return ret;

	/*
	 * Each read is what the button service's cycle would ask for; a failed
	 * one is logged and the next still goes out, so that a sensor that
	 * comes up late is still seen.
	 */
	for (i = 0; i < AOP_MESA_STATUS_READS; i++) {
		if (i)
			msleep(AOP_MESA_STATUS_PERIOD_MS);
		ret = apple_aop_mesa_read_status(mesa);
		if (ret) {
			failed++;
			dev_warn(mesa->dev, "status read %u returned %d\n", i, ret);
		}
	}
	/* A read that saw "reset complete" has stopped the AOP's watchdog */
	if (failed < AOP_MESA_STATUS_READS) {
		spin_lock(&apple_aop_mesa_watch_lock);
		apple_aop_mesa_settle(mesa);
		spin_unlock(&apple_aop_mesa_watch_lock);
	}
	dev_info(mesa->dev, "sensor reset, %u status reads, %u failed\n",
		 AOP_MESA_STATUS_READS, failed);
	return failed == AOP_MESA_STATUS_READS ? ret : 0;
}

static ssize_t reset_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct apple_aop_mesa *mesa = dev_get_drvdata(dev);
	bool go;
	int ret;

	ret = kstrtobool(buf, &go);
	if (ret)
		return ret;
	if (!go)
		return count;

	ret = apple_aop_mesa_reset_and_read(mesa);
	if (ret)
		return ret < 0 ? ret : -EIO;
	return count;
}
static DEVICE_ATTR_WO(reset);

static ssize_t status_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct apple_aop_mesa *mesa = dev_get_drvdata(dev);
	int ret;

	ret = apple_aop_mesa_read_status(mesa);
	if (ret)
		return ret < 0 ? ret : -EIO;
	spin_lock(&apple_aop_mesa_watch_lock);
	apple_aop_mesa_settle(mesa);
	spin_unlock(&apple_aop_mesa_watch_lock);
	return count;
}
static DEVICE_ATTR_WO(status);

static struct attribute *apple_aop_mesa_attrs[] = {
	&dev_attr_reset.attr,
	&dev_attr_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(apple_aop_mesa);

static void apple_aop_mesa_ws_unregister(void *data)
{
	wakeup_source_unregister(data);
}

/*
 * Unbind: iOS's power-off half (begin, 3.0 V off, 1.8 V off), so the
 * supplies go off in Apple's order with the AOP told. The end notice
 * follows at once, so that the AOP's count of begins is back to zero
 * and the next probe's announced reset is taken; the AOP then finds no
 * reset flag on the unpowered sensor and keeps the button idle.
 */
static void apple_aop_mesa_off(void *data)
{
	struct apple_aop_mesa *mesa = data;
	int begin, ret;

	mutex_lock(&mesa->lock);
	__pm_stay_awake(mesa->ws);
	begin = apple_aop_mesa_command(mesa, AOP_MESA_CMD_RESET_BEGIN);
	if (begin)
		dev_err(mesa->dev, "reset begin returned %d\n", begin);
	ret = apple_aop_mesa_power_off(mesa);
	if (ret)
		dev_err(mesa->dev, "sensor power off failed: %d\n", ret);
	if (!begin) {
		ret = apple_aop_mesa_command(mesa, AOP_MESA_CMD_RESET_END);
		if (ret)
			dev_err(mesa->dev, "reset end returned %d\n", ret);
	}
	__pm_relax(mesa->ws);
	mutex_unlock(&mesa->lock);
}

static int apple_aop_mesa_get_supply(struct apple_aop_mesa *mesa, const char *name,
				     struct regulator **supply)
{
	struct regulator *reg;

	reg = devm_regulator_get(mesa->dev, name);
	if (IS_ERR(reg))
		return dev_err_probe(mesa->dev, PTR_ERR(reg), "no %s supply\n", name);
	*supply = reg;
	return 0;
}

static int apple_aop_mesa_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_aop_service *service = dev_get_platdata(dev);
	struct apple_aop_mesa *mesa;
	int ret;

	if (!service)
		return -ENODEV;
	mesa = devm_kzalloc(dev, sizeof(*mesa), GFP_KERNEL);
	if (!mesa)
		return -ENOMEM;
	mesa->dev = dev;
	mesa->service = service;
	mesa->timing = device_get_match_data(dev);
	if (!mesa->timing)
		return -EINVAL;
	ret = devm_mutex_init(dev, &mesa->lock);
	if (ret)
		return ret;
	init_waitqueue_head(&mesa->settled);
	platform_set_drvdata(pdev, mesa);

	spin_lock(&apple_aop_mesa_watch_lock);
	apple_aop_mesa_watch = mesa;
	spin_unlock(&apple_aop_mesa_watch_lock);
	ret = devm_add_action_or_reset(dev, apple_aop_mesa_unwatch, mesa);
	if (ret)
		return ret;

	ret = apple_aop_mesa_get_supply(mesa, "vdd18", &mesa->vdd18);
	if (ret)
		return ret;
	ret = apple_aop_mesa_get_supply(mesa, "vdd30", &mesa->vdd30);
	if (ret)
		return ret;

	mesa->ws = wakeup_source_register(dev, dev_name(dev));
	if (!mesa->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, apple_aop_mesa_ws_unregister, mesa->ws);
	if (ret)
		return ret;

	/*
	 * The bootloader leaves both supplies on and iOS's PMU driver turns
	 * them on once at start, so this normally changes nothing. If they
	 * were off (an earlier unbind), the announced reset below brings the
	 * AOP back in step. They stay on: the AOP reads the sensor for the
	 * button whenever it samples.
	 */
	ret = apple_aop_mesa_power_on(mesa);
	if (ret)
		return dev_err_probe(dev, ret, "cannot turn the sensor on\n");
	ret = devm_add_action_or_reset(dev, apple_aop_mesa_off, mesa);
	if (ret)
		return ret;

	if (mesa_reset)
		apple_aop_mesa_reset_and_read(mesa);

	/*
	 * A sensor driver that names this node asks here for every power
	 * cycle. Without one (or without that driver in the kernel) nothing
	 * else changes.
	 */
	if (IS_REACHABLE(CONFIG_APPLE_MESA_A9) && dev->of_node &&
	    !apple_mesa_reset_register(dev->of_node, apple_aop_mesa_sensor_reset,
				       apple_aop_mesa_sensor_ready, mesa)) {
		ret = devm_add_action_or_reset(dev, apple_aop_mesa_reset_unregister, mesa);
		if (ret)
			return ret;
	}
	return 0;
}

static const struct of_device_id apple_aop_mesa_of_match[] = {
	{ .compatible = "apple,t8010-aop-mesa", .data = &apple_aop_mesa_t8010_timing },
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
		.pm = pm_sleep_ptr(&apple_aop_button_pm),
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

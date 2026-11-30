// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple "Homer" solid-state Home button controller (iPhone 7 / 7 Plus)
 *
 * Homer is a small STM32 microcontroller behind UART7. It samples the
 * button's force sensor and decides press and release itself, against two
 * thresholds the host gives it. Its firmware and calibration live in its own
 * flash and are written by Apple's restore, never at boot. After reset it
 * sits in a loader that speaks the STM32 serial bootloader protocol and has
 * to be told to jump to the firmware.
 *
 * The firmware talks Apple's "HID transport over UART": framed packets with
 * get and set report requests from the host, and input reports from the
 * controller. Report 0x23 on interface 2 carries the force value of every
 * scan; this driver turns it into KEY_HOMEPAGE with the same hysteresis the
 * controller applies.
 *
 * The click is not made here: the controller reports the button state to
 * the haptics FPGA on its own, and that path needs the AOP.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/math.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* Values of the "Config" entry of Apple's firmware image for this controller */
#define HOMER_BL_BAUD			1000000
#define HOMER_APP_BAUD			2000000
#define HOMER_CHIP_BOOT_MS		50
#define HOMER_FW_BOOT_MS		50
#define HOMER_BREAK_US			300
#define HOMER_WAKE_DELAY_US		800
/* Its "Jump" entry: where the firmware starts in the controller's flash */
#define HOMER_FW_ADDRESS		0x08001000

/* Apple holds reset for this long, and gives each reply a second */
#define HOMER_RESET_MS			100
#define HOMER_TIMEOUT_MS		1000
#define HOMER_BOOT_TRIES		5
#define HOMER_XFER_TRIES		3

/* STM32 serial bootloader protocol */
#define STMB_SYNC			0x7f
#define STMB_ACK			0x79
#define STMB_CMD_GET			0x00
#define STMB_CMD_GO			0x21

/* HID transport framing */
#define HOMER_SYNC			0x0f
#define HOMER_HDR_LEN			6
#define HOMER_MAX_PAYLOAD		0x15e
#define HOMER_XFER_HOST			0x80
#define HOMER_TYPE_SET			1
#define HOMER_TYPE_GET			2

/* Interface 2 is the button */
#define HOMER_IFACE_BUTTON		2
#define HOMER_REPORT_FORCE		0x23	/* s8 force, u8 scan counter */
#define HOMER_REPORT_RELEASE_THRESHOLD	0x24	/* s8 */
#define HOMER_REPORT_PRESS_THRESHOLD	0x25	/* s8 */
#define HOMER_REPORT_BUTTON_ENABLE	0x26	/* bool */
#define HOMER_REPORT_FORCE_STREAM	0x27	/* bool */

/*
 * Thresholds used when the controller holds none. iOS sets them from user
 * space; these are placeholders until the values are read on iOS.
 */
static int press_threshold = 30;
module_param(press_threshold, int, 0444);
MODULE_PARM_DESC(press_threshold, "Force that presses the button when the controller has no threshold");

static int release_threshold = 15;
module_param(release_threshold, int, 0444);
MODULE_PARM_DESC(release_threshold, "Force that releases the button when the controller has no threshold");

struct apple_homer {
	struct serdev_device *serdev;
	struct input_dev *input;
	struct gpio_desc *reset;
	struct gpio_desc *bootstrap;
	struct work_struct reboot_work;
	int irq;

	/* Serialises control transfers and controller restarts */
	struct mutex lock;

	/* Protects everything below, shared with the receive path */
	spinlock_t rx_lock;
	bool app_mode;

	/* Bootloader replies */
	u8 bl_buf[32];
	unsigned int bl_len;
	wait_queue_head_t bl_wait;

	/* Frame parser, only touched by the receive path */
	u8 hdr[HOMER_HDR_LEN];
	u8 payload[HOMER_MAX_PAYLOAD + 1];
	unsigned int pos;
	unsigned int len;

	/* Control transfer in flight */
	bool waiting;
	u8 xfer_id;
	u8 xfer_iface;
	u8 resp[16];
	unsigned int resp_len;
	struct completion resp_done;

	s8 press;
	s8 release;
	s8 force;
	bool pressed;
};

static u8 homer_sum(const u8 *buf, size_t len)
{
	u8 sum = 0;

	while (len--)
		sum += *buf++;

	return sum;
}

static void homer_set_mode(struct apple_homer *homer, bool app_mode)
{
	unsigned long flags;

	spin_lock_irqsave(&homer->rx_lock, flags);
	homer->app_mode = app_mode;
	homer->bl_len = 0;
	homer->pos = 0;
	spin_unlock_irqrestore(&homer->rx_lock, flags);
}

static int homer_write(struct apple_homer *homer, const u8 *buf, size_t len)
{
	ssize_t ret;

	ret = serdev_device_write(homer->serdev, buf, len,
				  msecs_to_jiffies(HOMER_TIMEOUT_MS));
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EIO;

	serdev_device_wait_until_sent(homer->serdev,
				      msecs_to_jiffies(HOMER_TIMEOUT_MS));
	return 0;
}

/* The controller tolerates no baud rate error worth the name */
static int homer_set_baud(struct apple_homer *homer, unsigned int baud)
{
	unsigned int actual = serdev_device_set_baudrate(homer->serdev, baud);

	if (abs_diff(actual, baud) > baud / 50)
		return dev_err_probe(&homer->serdev->dev, -EINVAL,
				     "UART gives %u baud instead of %u\n",
				     actual, baud);
	return 0;
}

/* Bootloader */

static int homer_bl_read(struct apple_homer *homer, u8 *buf, unsigned int len)
{
	unsigned long flags;

	if (!wait_event_timeout(homer->bl_wait,
				READ_ONCE(homer->bl_len) >= len,
				msecs_to_jiffies(HOMER_TIMEOUT_MS)))
		return -ETIMEDOUT;

	spin_lock_irqsave(&homer->rx_lock, flags);
	memcpy(buf, homer->bl_buf, len);
	homer->bl_len -= len;
	memmove(homer->bl_buf, homer->bl_buf + len, homer->bl_len);
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	return 0;
}

static int homer_bl_ack(struct apple_homer *homer)
{
	u8 ack;
	int ret;

	ret = homer_bl_read(homer, &ack, 1);
	if (ret)
		return ret;

	return ack == STMB_ACK ? 0 : -EIO;
}

static int homer_bl_command(struct apple_homer *homer, u8 command)
{
	u8 buf[2] = { command, ~command };
	int ret;

	ret = homer_write(homer, buf, sizeof(buf));
	if (ret)
		return ret;

	return homer_bl_ack(homer);
}

static int homer_bl_sync(struct apple_homer *homer)
{
	u8 sync = STMB_SYNC;
	int ret;

	ret = homer_write(homer, &sync, 1);
	if (ret)
		return ret;

	return homer_bl_ack(homer);
}

static int homer_bl_get_version(struct apple_homer *homer, u8 *version)
{
	u8 count, discard;
	int ret;

	ret = homer_bl_command(homer, STMB_CMD_GET);
	if (ret)
		return ret;

	/* Count of command bytes that follow the version, then the version */
	ret = homer_bl_read(homer, &count, 1);
	if (ret)
		return ret;
	ret = homer_bl_read(homer, version, 1);
	if (ret)
		return ret;

	while (count--) {
		ret = homer_bl_read(homer, &discard, 1);
		if (ret)
			return ret;
	}

	return homer_bl_ack(homer);
}

static int homer_bl_go(struct apple_homer *homer, u32 address)
{
	u8 buf[5];
	int ret;

	ret = homer_bl_command(homer, STMB_CMD_GO);
	if (ret)
		return ret;

	buf[0] = address >> 24;
	buf[1] = address >> 16;
	buf[2] = address >> 8;
	buf[3] = address;
	buf[4] = buf[0] ^ buf[1] ^ buf[2] ^ buf[3];

	ret = homer_write(homer, buf, sizeof(buf));
	if (ret)
		return ret;

	return homer_bl_ack(homer);
}

/* HID transport */

static void homer_report_force(struct apple_homer *homer, s8 force)
{
	bool pressed = homer->pressed;

	homer->force = force;

	if (!pressed && force > homer->press)
		pressed = true;
	else if (pressed && force < homer->release)
		pressed = false;

	if (pressed == homer->pressed)
		return;

	homer->pressed = pressed;
	input_report_key(homer->input, KEY_HOMEPAGE, pressed);
	input_sync(homer->input);
}

/* Called with rx_lock held; payload is type, status, report, data */
static void homer_handle_frame(struct apple_homer *homer)
{
	const u8 *payload = homer->payload;
	unsigned int len = homer->len;
	u8 iface = homer->hdr[1];
	u8 xfer_id = homer->hdr[2];

	if (len < 3)
		return;

	/* A reply repeats the request's type; an input report has none */
	if (payload[0]) {
		if (!homer->waiting || iface != homer->xfer_iface ||
		    (xfer_id ^ homer->xfer_id) & ~HOMER_XFER_HOST)
			return;

		homer->resp_len = min_t(unsigned int, len, sizeof(homer->resp));
		memcpy(homer->resp, payload, homer->resp_len);
		homer->waiting = false;
		complete(&homer->resp_done);
		return;
	}

	if (iface == HOMER_IFACE_BUTTON && payload[1] == 0 &&
	    payload[2] == HOMER_REPORT_FORCE && len >= 5)
		homer_report_force(homer, payload[3]);
}

/* Called with rx_lock held */
static void homer_parse(struct apple_homer *homer, u8 byte)
{
	if (homer->pos == 0 && byte != HOMER_SYNC)
		return;

	if (homer->pos < HOMER_HDR_LEN) {
		homer->hdr[homer->pos++] = byte;
		if (homer->pos < HOMER_HDR_LEN)
			return;

		homer->len = homer->hdr[3] << 8 | homer->hdr[4];
		if (homer_sum(homer->hdr, HOMER_HDR_LEN) ||
		    homer->len > HOMER_MAX_PAYLOAD)
			homer->pos = 0;
		return;
	}

	/* The payload is followed by one byte that brings its sum to zero */
	homer->payload[homer->pos++ - HOMER_HDR_LEN] = byte;
	if (homer->pos <= HOMER_HDR_LEN + homer->len)
		return;

	if (!homer_sum(homer->payload, homer->len + 1))
		homer_handle_frame(homer);
	homer->pos = 0;
}

static size_t homer_receive_buf(struct serdev_device *serdev, const u8 *data,
				size_t count)
{
	struct apple_homer *homer = serdev_device_get_drvdata(serdev);
	unsigned long flags;
	size_t i;

	spin_lock_irqsave(&homer->rx_lock, flags);
	if (homer->app_mode) {
		for (i = 0; i < count; i++)
			homer_parse(homer, data[i]);
	} else {
		size_t room = sizeof(homer->bl_buf) - homer->bl_len;
		size_t n = min(count, room);

		memcpy(homer->bl_buf + homer->bl_len, data, n);
		homer->bl_len += n;
	}
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	if (!homer->app_mode)
		wake_up(&homer->bl_wait);

	return count;
}

static const struct serdev_device_ops homer_serdev_ops = {
	.receive_buf = homer_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

/* A break wakes the controller's UART; Apple sends one before every packet */
static void homer_wake(struct apple_homer *homer)
{
	serdev_device_break_ctl(homer->serdev, -1);
	usleep_range(HOMER_BREAK_US, HOMER_BREAK_US + 100);
	serdev_device_break_ctl(homer->serdev, 0);
	usleep_range(HOMER_WAKE_DELAY_US, HOMER_WAKE_DELAY_US + 200);
}

/*
 * One get or set report. The reply's data, after the report number, is copied
 * to @data for a get. Called with the lock held.
 */
static int homer_xfer(struct apple_homer *homer, u8 iface, u8 type, u8 report,
		      u8 *data, unsigned int len)
{
	unsigned int out_len = type == HOMER_TYPE_SET ? len : 0;
	unsigned int payload_len = out_len + 3;
	u8 frame[HOMER_HDR_LEN + 3 + 8 + 1];
	unsigned long flags;
	unsigned int try;
	int ret;

	if (out_len > 8 || len > sizeof(homer->resp) - 3)
		return -EINVAL;

	homer->xfer_id = (homer->xfer_id + 1) | HOMER_XFER_HOST;

	frame[0] = HOMER_SYNC;
	frame[1] = iface;
	frame[2] = homer->xfer_id;
	frame[3] = payload_len >> 8;
	frame[4] = payload_len;
	frame[5] = -homer_sum(frame, 5);
	frame[6] = type;
	frame[7] = 0;
	frame[8] = report;
	memcpy(frame + 9, data, out_len);
	frame[HOMER_HDR_LEN + payload_len] =
		-homer_sum(frame + HOMER_HDR_LEN, payload_len);

	for (try = 0; try < HOMER_XFER_TRIES; try++) {
		spin_lock_irqsave(&homer->rx_lock, flags);
		homer->xfer_iface = iface;
		homer->waiting = true;
		reinit_completion(&homer->resp_done);
		spin_unlock_irqrestore(&homer->rx_lock, flags);

		homer_wake(homer);
		ret = homer_write(homer, frame, HOMER_HDR_LEN + payload_len + 1);
		if (ret)
			break;

		if (wait_for_completion_timeout(&homer->resp_done,
				msecs_to_jiffies(HOMER_TIMEOUT_MS)))
			break;
		ret = -ETIMEDOUT;
	}

	spin_lock_irqsave(&homer->rx_lock, flags);
	homer->waiting = false;
	if (!ret) {
		if (homer->resp_len < 3 || homer->resp[2] != report)
			ret = -EPROTO;
		else if (homer->resp[1])
			ret = -EIO;
		else if (type == HOMER_TYPE_GET && homer->resp_len < 3 + len)
			ret = -EPROTO;
		else if (type == HOMER_TYPE_GET)
			memcpy(data, homer->resp + 3, len);
	}
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	return ret;
}

static int homer_get_u8(struct apple_homer *homer, u8 report, u8 *value)
{
	return homer_xfer(homer, HOMER_IFACE_BUTTON, HOMER_TYPE_GET, report,
			  value, 1);
}

static int homer_set_u8(struct apple_homer *homer, u8 report, u8 value)
{
	return homer_xfer(homer, HOMER_IFACE_BUTTON, HOMER_TYPE_SET, report,
			  &value, 1);
}

static int homer_configure(struct apple_homer *homer)
{
	u8 press, release;
	int ret;

	ret = homer_get_u8(homer, HOMER_REPORT_PRESS_THRESHOLD, &press);
	if (ret)
		return ret;
	ret = homer_get_u8(homer, HOMER_REPORT_RELEASE_THRESHOLD, &release);
	if (ret)
		return ret;

	/* Fresh out of reset the controller has no thresholds */
	if (!press && !release) {
		press = clamp(press_threshold, 1, 127);
		release = clamp(release_threshold, 0, press - 1);

		ret = homer_set_u8(homer, HOMER_REPORT_RELEASE_THRESHOLD, release);
		if (ret)
			return ret;
		ret = homer_set_u8(homer, HOMER_REPORT_PRESS_THRESHOLD, press);
		if (ret)
			return ret;
	}

	homer->press = press;
	homer->release = release;

	ret = homer_set_u8(homer, HOMER_REPORT_BUTTON_ENABLE, 1);
	if (ret)
		return ret;

	return homer_set_u8(homer, HOMER_REPORT_FORCE_STREAM, 1);
}

/* Reset the controller and start its firmware. Called with the lock held. */
static int homer_boot_once(struct apple_homer *homer)
{
	struct device *dev = &homer->serdev->dev;
	u8 version;
	int ret;

	homer_set_mode(homer, false);
	ret = homer_set_baud(homer, HOMER_BL_BAUD);
	if (ret)
		return ret;
	ret = serdev_device_set_parity(homer->serdev, SERDEV_PARITY_EVEN);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(homer->reset, 1);
	msleep(HOMER_RESET_MS);
	gpiod_set_value_cansleep(homer->reset, 0);
	msleep(HOMER_CHIP_BOOT_MS);

	/* Drop whatever the line picked up while the controller was in reset */
	homer_set_mode(homer, false);

	ret = homer_bl_sync(homer);
	if (ret)
		return dev_err_probe(dev, ret, "bootloader does not answer\n");

	ret = homer_bl_get_version(homer, &version);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the bootloader version\n");
	dev_dbg(dev, "bootloader version %#x\n", version);

	ret = homer_bl_go(homer, HOMER_FW_ADDRESS);
	if (ret)
		return dev_err_probe(dev, ret, "bootloader refused to start the firmware\n");

	ret = homer_set_baud(homer, HOMER_APP_BAUD);
	if (ret)
		return ret;
	ret = serdev_device_set_parity(homer->serdev, SERDEV_PARITY_NONE);
	if (ret)
		return ret;
	homer_set_mode(homer, true);
	msleep(HOMER_FW_BOOT_MS);

	ret = homer_configure(homer);
	if (ret)
		return dev_err_probe(dev, ret, "firmware does not answer\n");

	return 0;
}

static int homer_boot(struct apple_homer *homer)
{
	unsigned int try;
	int ret;

	mutex_lock(&homer->lock);
	for (try = 0; try < HOMER_BOOT_TRIES; try++) {
		ret = homer_boot_once(homer);
		if (!ret)
			break;
	}
	if (ret)
		gpiod_set_value_cansleep(homer->reset, 1);
	mutex_unlock(&homer->lock);

	return ret;
}

static void homer_reboot_work(struct work_struct *work)
{
	struct apple_homer *homer =
		container_of(work, struct apple_homer, reboot_work);

	if (homer->pressed) {
		homer->pressed = false;
		input_report_key(homer->input, KEY_HOMEPAGE, 0);
		input_sync(homer->input);
	}

	/* Our own reset must not count as another one */
	if (homer->irq > 0)
		disable_irq(homer->irq);
	if (homer_boot(homer))
		dev_err(&homer->serdev->dev, "controller did not come back\n");
	if (homer->irq > 0)
		enable_irq(homer->irq);
}

/* The controller raises this line when it reset on its own */
static irqreturn_t homer_reset_irq(int irq, void *data)
{
	struct apple_homer *homer = data;

	dev_warn(&homer->serdev->dev, "controller reset itself\n");
	schedule_work(&homer->reboot_work);

	return IRQ_HANDLED;
}

static ssize_t force_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct apple_homer *homer = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(homer->force));
}
static DEVICE_ATTR_RO(force);

static ssize_t thresholds_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct apple_homer *homer = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d %d\n", homer->press, homer->release);
}

/* "<press> <release>", in the controller's force units */
static ssize_t thresholds_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct apple_homer *homer = dev_get_drvdata(dev);
	int press, release, ret;

	if (sscanf(buf, "%d %d", &press, &release) != 2)
		return -EINVAL;
	if (press < 1 || press > 127 || release < 0 || release >= press)
		return -EINVAL;

	mutex_lock(&homer->lock);
	ret = homer_set_u8(homer, HOMER_REPORT_RELEASE_THRESHOLD, release);
	if (!ret)
		ret = homer_set_u8(homer, HOMER_REPORT_PRESS_THRESHOLD, press);
	if (!ret) {
		homer->press = press;
		homer->release = release;
	}
	mutex_unlock(&homer->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(thresholds);

static struct attribute *homer_attrs[] = {
	&dev_attr_force.attr,
	&dev_attr_thresholds.attr,
	NULL
};
ATTRIBUTE_GROUPS(homer);

static void homer_power_off(void *data)
{
	struct apple_homer *homer = data;

	cancel_work_sync(&homer->reboot_work);
	gpiod_set_value_cansleep(homer->reset, 1);
}

static int homer_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct apple_homer *homer;
	int ret;

	homer = devm_kzalloc(dev, sizeof(*homer), GFP_KERNEL);
	if (!homer)
		return -ENOMEM;

	homer->serdev = serdev;
	mutex_init(&homer->lock);
	spin_lock_init(&homer->rx_lock);
	init_waitqueue_head(&homer->bl_wait);
	init_completion(&homer->resp_done);
	INIT_WORK(&homer->reboot_work, homer_reboot_work);
	serdev_device_set_drvdata(serdev, homer);

	homer->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(homer->reset))
		return dev_err_probe(dev, PTR_ERR(homer->reset),
				     "cannot get the reset GPIO\n");

	/*
	 * High at reset, this line sends the chip into ST's ROM loader, which
	 * Apple only uses to rewrite the flash. Keep it low.
	 */
	homer->bootstrap = devm_gpiod_get_optional(dev, "bootstrap",
						   GPIOD_OUT_LOW);
	if (IS_ERR(homer->bootstrap))
		return dev_err_probe(dev, PTR_ERR(homer->bootstrap),
				     "cannot get the bootstrap GPIO\n");

	homer->input = devm_input_allocate_device(dev);
	if (!homer->input)
		return -ENOMEM;

	homer->input->name = "Apple Home Button";
	homer->input->phys = "apple-homer/input0";
	homer->input->id.bustype = BUS_RS232;
	input_set_capability(homer->input, EV_KEY, KEY_HOMEPAGE);

	serdev_device_set_client_ops(serdev, &homer_serdev_ops);
	ret = devm_serdev_device_open(dev, serdev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot open the UART\n");
	serdev_device_set_flow_control(serdev, false);

	ret = devm_add_action_or_reset(dev, homer_power_off, homer);
	if (ret)
		return ret;

	ret = input_register_device(homer->input);
	if (ret)
		return ret;

	ret = homer_boot(homer);
	if (ret)
		return ret;

	homer->irq = of_irq_get(dev->of_node, 0);
	if (homer->irq == -EPROBE_DEFER)
		return homer->irq;
	if (homer->irq > 0) {
		ret = devm_request_threaded_irq(dev, homer->irq, NULL,
						homer_reset_irq,
						IRQF_ONESHOT, "apple-homer",
						homer);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot request the reset interrupt\n");
	}

	dev_info(dev, "Home button ready, press %d release %d\n",
		 homer->press, homer->release);

	return 0;
}

static const struct of_device_id homer_of_match[] = {
	{ .compatible = "apple,homer" },
	{ }
};
MODULE_DEVICE_TABLE(of, homer_of_match);

static struct serdev_device_driver homer_driver = {
	.probe = homer_probe,
	.driver = {
		.name = "apple-homer",
		.of_match_table = homer_of_match,
		.dev_groups = homer_groups,
	},
};
module_serdev_device_driver(homer_driver);

MODULE_DESCRIPTION("Apple Homer solid-state Home button controller");
MODULE_LICENSE("Dual MIT/GPL");

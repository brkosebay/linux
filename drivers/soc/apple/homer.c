// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple "Homer": the Taptic Engine's position sensor controller of the
 * iPhone 7 and 7 Plus
 *
 * Homer is a small STM32 microcontroller behind UART7. It samples a sensor
 * that follows the Taptic Engine's moving mass (two channels that react to a
 * magnet) and feeds the samples over SPI to the haptics FPGA ("Maggie"),
 * whose control loop regulates the actuator on them. Its firmware and
 * calibration live in its own flash and are written by Apple's restore,
 * never at boot. After reset the chip sits in a loader that speaks the STM32
 * serial bootloader protocol and has to be told to start the firmware.
 *
 * The firmware talks Apple's "HID transport over UART": framed packets with
 * get and set report requests from the host, and input reports from the
 * controller. It starts with the sensor asleep and no sample clock; iOS's
 * FPGA side wakes it through a wake line, here the host starts the sampling
 * itself: sensor on (report 0x15), samples per temperature reading (0x44),
 * sample period (0x43).
 *
 * Report 0x23 on interface 2 is the sensor's temperature in degrees Celsius,
 * with a trip and a release limit the controller checks itself (72 and 57 by
 * default). It is offered through hwmon; the limits are never changed.
 *
 * Homer does not detect the Home button's press (the Always-On Processor's
 * button service does) and makes no click. Maggie's driver asks
 * apple_homer_running() before it lets the control loop drive: iOS does not
 * calibrate Maggie without Homer either.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/hwmon.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/serdev.h>
#include <linux/soc/apple/homer.h>
#include <linux/spinlock.h>
#include <linux/string.h>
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
#define HOMER_MAX_DATA			60	/* largest report this driver moves */
#define HOMER_XFER_HOST			0x80
#define HOMER_TYPE_SET			1
#define HOMER_TYPE_GET			2

/*
 * Interface 1 is diagnostics and sampling control. The firmware boots with
 * the sensor's front end asleep (mode 0) and its sample timer stopped.
 */
#define HOMER_IFACE_CONTROL		1
#define HOMER_REPORT_AFE_MODE		0x15	/* u8: 1 on, 2 off */
#define HOMER_REPORT_SCAN_PERIOD	0x43	/* le16 us: 0 stops, else >= 125, needs mode 1 */
/* le16, 0 or >= 4: a temperature reading every (n - 1) samples */
#define HOMER_REPORT_SCAN_DIVIDER	0x44
#define HOMER_AFE_ON			1
#define HOMER_SCAN_PERIOD_US		2000
#define HOMER_SCAN_DIVIDER		500

/* Interface 2 is the temperature monitor */
#define HOMER_IFACE_TEMP		2
#define HOMER_REPORT_TEMP		0x23	/* input: s8 degrees Celsius, u8 reading counter */
#define HOMER_REPORT_TEMP_RELEASE	0x24	/* s8: over-temperature ends below this */
#define HOMER_REPORT_TEMP_TRIP		0x25	/* s8: over-temperature starts above this */
#define HOMER_REPORT_TEMP_ENABLE	0x26	/* bool: check the limits */
#define HOMER_REPORT_TEMP_STREAM	0x27	/* bool: send 0x23 with every reading */

struct apple_homer {
	struct serdev_device *serdev;
	struct gpio_desc *reset;
	struct gpio_desc *bootstrap;
	struct work_struct reboot_work;
	int irq;

	/* Serialises control transfers and controller restarts */
	struct mutex lock;
	u8 last_status;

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
	u8 resp[HOMER_MAX_DATA + 4];
	unsigned int resp_len;
	struct completion resp_done;

	s8 temp;
	s8 temp_trip;
	s8 temp_release;
	bool have_temp;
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

	if (iface == HOMER_IFACE_TEMP && payload[1] == 0 &&
	    payload[2] == HOMER_REPORT_TEMP && len >= 5) {
		homer->temp = payload[3];
		homer->have_temp = true;
	}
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
	bool app_mode;
	size_t i;

	spin_lock_irqsave(&homer->rx_lock, flags);
	app_mode = homer->app_mode;
	if (app_mode) {
		for (i = 0; i < count; i++)
			homer_parse(homer, data[i]);
	} else {
		size_t room = sizeof(homer->bl_buf) - homer->bl_len;
		size_t n = min(count, room);

		memcpy(homer->bl_buf + homer->bl_len, data, n);
		homer->bl_len += n;
	}
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	if (!app_mode)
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
 * One get or set report. For a set, @len bytes of @data are sent. For a get,
 * the reply must carry @len bytes after the report number, which are copied
 * to @data. The controller's status byte is left in last_status; a nonzero
 * status gives -EIO. Called with the lock held.
 */
static int homer_xfer(struct apple_homer *homer, u8 iface, u8 type, u8 report,
		      u8 *data, unsigned int len)
{
	unsigned int out_len = type == HOMER_TYPE_SET ? len : 0;
	unsigned int payload_len = out_len + 3;
	u8 frame[HOMER_HDR_LEN + 3 + HOMER_MAX_DATA + 1];
	unsigned int got = 0;
	unsigned long flags;
	unsigned int try;
	int ret = 0;

	if (len > HOMER_MAX_DATA)
		return -EINVAL;

	homer->xfer_id = (homer->xfer_id + 1) | HOMER_XFER_HOST;
	homer->last_status = 0xff;

	frame[0] = HOMER_SYNC;
	frame[1] = iface;
	frame[2] = homer->xfer_id;
	frame[3] = payload_len >> 8;
	frame[4] = payload_len;
	frame[5] = -homer_sum(frame, 5);
	frame[6] = type;
	frame[7] = 0;
	frame[8] = report;
	if (out_len)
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
						msecs_to_jiffies(HOMER_TIMEOUT_MS))) {
			ret = 0;
			break;
		}
		ret = -ETIMEDOUT;
	}

	spin_lock_irqsave(&homer->rx_lock, flags);
	homer->waiting = false;
	if (!ret) {
		if (homer->resp_len < 3 || homer->resp[2] != report) {
			ret = -EPROTO;
		} else {
			homer->last_status = homer->resp[1];
			got = homer->resp_len - 3;
			if (homer->resp[1])
				ret = -EIO;
		}
	}
	if (!ret && type == HOMER_TYPE_GET) {
		if (got < len)
			ret = -EPROTO;
		else
			memcpy(data, homer->resp + 3, len);
	}
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	return ret;
}

static int homer_get_u8(struct apple_homer *homer, u8 iface, u8 report,
			u8 *value)
{
	return homer_xfer(homer, iface, HOMER_TYPE_GET, report, value, 1);
}

static int homer_set_u8(struct apple_homer *homer, u8 iface, u8 report,
			u8 value)
{
	return homer_xfer(homer, iface, HOMER_TYPE_SET, report, &value, 1);
}

static int homer_set_u16(struct apple_homer *homer, u8 iface, u8 report,
			 u16 value)
{
	u8 buf[2] = { value, value >> 8 };	/* little-endian */

	return homer_xfer(homer, iface, HOMER_TYPE_SET, report, buf,
			  sizeof(buf));
}

/*
 * Start the controller's sampling from the host: sensor front end on, then
 * samples per temperature reading, then the sample period, which the firmware
 * refuses unless the front end is on. Called with the lock held.
 *
 * Status 3 on 0x15 means the sensor did not answer its power-on write (the
 * firmware still records mode 1); on 0x43 it means mode is not 1 or the
 * period is too short.
 */
static int homer_start_scan(struct apple_homer *homer)
{
	u8 report;
	int ret;

	report = HOMER_REPORT_AFE_MODE;
	ret = homer_set_u8(homer, HOMER_IFACE_CONTROL, report, HOMER_AFE_ON);
	if (ret)
		goto err;
	report = HOMER_REPORT_SCAN_DIVIDER;
	ret = homer_set_u16(homer, HOMER_IFACE_CONTROL, report, HOMER_SCAN_DIVIDER);
	if (ret)
		goto err;
	report = HOMER_REPORT_SCAN_PERIOD;
	ret = homer_set_u16(homer, HOMER_IFACE_CONTROL, report, HOMER_SCAN_PERIOD_US);
	if (ret)
		goto err;
	return 0;

err:
	dev_warn(&homer->serdev->dev,
		 "cannot start sampling: report %#04x: %d, controller status %u\n",
		 report, ret, homer->last_status);
	return ret;
}

static int homer_configure(struct apple_homer *homer)
{
	u8 trip, release;
	int ret;

	/* The firmware's own temperature limits (72 and 57 degrees Celsius) */
	ret = homer_get_u8(homer, HOMER_IFACE_TEMP, HOMER_REPORT_TEMP_TRIP, &trip);
	if (ret)
		return ret;
	ret = homer_get_u8(homer, HOMER_IFACE_TEMP, HOMER_REPORT_TEMP_RELEASE, &release);
	if (ret)
		return ret;

	homer->temp_trip = trip;
	homer->temp_release = release;

	ret = homer_set_u8(homer, HOMER_IFACE_TEMP, HOMER_REPORT_TEMP_ENABLE, 1);
	if (ret)
		return ret;
	ret = homer_set_u8(homer, HOMER_IFACE_TEMP, HOMER_REPORT_TEMP_STREAM, 1);
	if (ret)
		return ret;

	/* Without sampling Maggie has no position, but the link is fine */
	homer_start_scan(homer);
	return 0;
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
		return dev_err_probe(dev, ret, "firmware does not answer (status %u)\n",
				     homer->last_status);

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
	if (ret) {
		homer_set_mode(homer, false);
		gpiod_set_value_cansleep(homer->reset, 1);
	}
	mutex_unlock(&homer->lock);

	return ret;
}

static void homer_reboot_work(struct work_struct *work)
{
	struct apple_homer *homer =
		container_of(work, struct apple_homer, reboot_work);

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

/* hwmon: the sensor's temperature and the controller's own limits */
static umode_t homer_hwmon_is_visible(const void *data, enum hwmon_sensor_types type,
				      u32 attr, int channel)
{
	switch (attr) {
	case hwmon_temp_input:
	case hwmon_temp_crit:
	case hwmon_temp_crit_hyst:
		return 0444;
	default:
		return 0;
	}
}

static int homer_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			    u32 attr, int channel, long *val)
{
	struct apple_homer *homer = dev_get_drvdata(dev);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&homer->rx_lock, flags);
	switch (attr) {
	case hwmon_temp_input:
		if (homer->app_mode && homer->have_temp)
			*val = homer->temp * 1000L;
		else
			ret = -ENODATA;
		break;
	case hwmon_temp_crit:
		*val = homer->temp_trip * 1000L;
		break;
	case hwmon_temp_crit_hyst:
		*val = homer->temp_release * 1000L;
		break;
	default:
		ret = -EOPNOTSUPP;
	}
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	return ret;
}

static const struct hwmon_ops homer_hwmon_ops = {
	.is_visible = homer_hwmon_is_visible,
	.read = homer_hwmon_read,
};

static const struct hwmon_channel_info * const homer_hwmon_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT | HWMON_T_CRIT | HWMON_T_CRIT_HYST),
	NULL
};

static const struct hwmon_chip_info homer_hwmon_chip = {
	.ops = &homer_hwmon_ops,
	.info = homer_hwmon_info,
};

/* One controller per phone; set while it runs, for apple_homer_running() */
static struct apple_homer *homer_running;

/**
 * apple_homer_running() - Whether a Homer controller runs its firmware
 * @np: the controller's device tree node
 *
 * Return: true once the controller behind @np runs its application and has
 * been told to sample, false before, after a failed restart, or when @np is
 * not a running controller.
 */
bool apple_homer_running(const struct device_node *np)
{
	struct apple_homer *homer = READ_ONCE(homer_running);

	return homer && np && homer->serdev->dev.of_node == np &&
	       READ_ONCE(homer->app_mode);
}
EXPORT_SYMBOL_GPL(apple_homer_running);

static void homer_power_off(void *data)
{
	struct apple_homer *homer = data;

	WRITE_ONCE(homer_running, NULL);
	cancel_work_sync(&homer->reboot_work);
	gpiod_set_value_cansleep(homer->reset, 1);
}

static int homer_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct apple_homer *homer;
	struct device *hwmon;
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

	serdev_device_set_client_ops(serdev, &homer_serdev_ops);
	ret = devm_serdev_device_open(dev, serdev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot open the UART\n");
	serdev_device_set_flow_control(serdev, false);

	ret = devm_add_action_or_reset(dev, homer_power_off, homer);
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

	hwmon = devm_hwmon_device_register_with_info(dev, "apple_homer", homer,
						     &homer_hwmon_chip, NULL);
	if (IS_ERR(hwmon))
		return dev_err_probe(dev, PTR_ERR(hwmon), "cannot register hwmon\n");

	WRITE_ONCE(homer_running, homer);
	dev_info(dev, "controller ready, temperature limits %d/%d\n",
		 homer->temp_trip, homer->temp_release);

	return 0;
}

static const struct of_device_id homer_of_match[] = {
	{ .compatible = "apple,t8010-homer" },
	{ }
};
MODULE_DEVICE_TABLE(of, homer_of_match);

static struct serdev_device_driver homer_driver = {
	.probe = homer_probe,
	.driver = {
		.name = "apple-homer",
		.of_match_table = homer_of_match,
	},
};
module_serdev_device_driver(homer_driver);

MODULE_DESCRIPTION("Apple Homer, the iPhone 7 Taptic Engine position sensor controller");
MODULE_LICENSE("Dual MIT/GPL");

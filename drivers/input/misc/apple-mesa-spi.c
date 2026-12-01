// SPDX-License-Identifier: GPL-2.0-only
/* Status and serial access for the iPhone 7 Mesa sensor. */
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/spi/spi.h>

#define MESA_A9_STATUS_XFER_LEN	23
#define MESA_A9_STATUS_ECHO_LEN	7
#define MESA_A9_STATUS_DATA_LEN	16

/* Response header at rx[7..10]; rx[9] is the one "??" byte. */
#define MESA_A9_STATUS_HDR0	0x80
#define MESA_A9_STATUS_HDR1	0x20
#define MESA_A9_STATUS_HDR3	0x10

#define MESA_A9_STATUS_ST_STATE		7
#define MESA_A9_STATUS_ST_STATUS	8
#define MESA_A9_STATUS_ST_FLAGS9	9
#define MESA_A9_STATUS_ST_FLAGS11	11
#define MESA_A9_STATUS_ST_CONTEXT	12

/*
 * The whole request: tx[0..6] = 80 10 00 07 00 00 00 (opcode 0x10, total
 * length 7 as a little-endian u32, then three zero bytes). Bytes 7..22 are
 * 0xff, as in AppleSamsungSPI PIO: the sensor answers with 16 status bytes
 * after seven echo/dummy bytes.
 */
static const u8 mesa_a9_status_tx[MESA_A9_STATUS_XFER_LEN] = {
	0x80, 0x10, 0x00, 0x07, 0x00, 0x00, 0x00,
	/* AppleSamsungSPI PIO pads the 7-byte TX to 23 clocks with 0xff. */
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
};

struct mesa_a9_status {
	u8 raw[MESA_A9_STATUS_DATA_LEN];	/* rx[7..22], untouched */
	u8 state;				/* raw[7] */
	u8 status;				/* raw[8], state-machine status */
	u8 flags9;				/* raw[9] */
	u8 flags11;				/* raw[11] */
	u32 context;				/* raw[12..15], LE */
};
static inline bool mesa_a9_status_valid(const u8 *rx, size_t len)
{
	if (len != MESA_A9_STATUS_XFER_LEN)
		return false;

	return rx[MESA_A9_STATUS_ECHO_LEN + 0] == MESA_A9_STATUS_HDR0 &&
	       (rx[MESA_A9_STATUS_ECHO_LEN + 1] & 0x3f) == MESA_A9_STATUS_HDR1 &&
	       rx[MESA_A9_STATUS_ECHO_LEN + 3] == MESA_A9_STATUS_HDR3;
}

/*
 * Validate first, then copy. On failure the caller's structure is not touched,
 * so a stale status can never be mistaken for a fresh one.
 */
static inline int mesa_a9_status_parse(const u8 *rx, size_t len,
				       struct mesa_a9_status *st)
{
	const u8 *raw;

	if (!mesa_a9_status_valid(rx, len))
		return -EPROTO;

	raw = rx + MESA_A9_STATUS_ECHO_LEN;
	memcpy(st->raw, raw, MESA_A9_STATUS_DATA_LEN);
	st->state = raw[MESA_A9_STATUS_ST_STATE];
	st->status = raw[MESA_A9_STATUS_ST_STATUS];
	st->flags9 = raw[MESA_A9_STATUS_ST_FLAGS9];
	st->flags11 = raw[MESA_A9_STATUS_ST_FLAGS11];
	st->context = (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 0] |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 1] << 8 |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 2] << 16 |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 3] << 24;

	return 0;
}

#define MESA_SERIAL_REPLY_LEN	27
#define MESA_IRQ_LIMIT		20
#define MESA_POLL_MS		10
#define MESA_WAIT_MS		1000

struct mesa_spi {
	struct spi_device *spi;
	struct mutex lock;
	u8 *tx;
	u8 *rx;
	u8 status[MESA_A9_STATUS_XFER_LEN];
	u8 serial[MESA_SERIAL_REPLY_LEN];
	unsigned int status_len;
	unsigned int serial_len;
	unsigned long edges[MESA_IRQ_LIMIT];
	unsigned int next_edge;
	u64 irq_count;
	bool id_logged;
};

static int mesa_a9_spi_locked(struct mesa_spi *mesa, const u8 *tx,
			      size_t len, bool rx, bool trace)
{
	struct spi_transfer xfer = {
		.tx_buf = mesa->tx,
		.rx_buf = rx ? mesa->rx : NULL,
		.len = len,
		.speed_hz = mesa->spi->max_speed_hz,
		.bits_per_word = 8,
	};
	int ret;

	if (!len || len > spi_max_transfer_size(mesa->spi))
		return -EMSGSIZE;

	memcpy(mesa->tx, tx, len);
	ret = spi_sync_transfer(mesa->spi, &xfer, 1);
	if (trace) {
		if (ret)
			dev_info(&mesa->spi->dev, "tx=%*ph err=%d\n",
				 (int)len, tx, ret);
		else if (rx)
			dev_info(&mesa->spi->dev, "tx=%*ph rx=%*ph\n",
				 (int)len, tx, (int)len, mesa->rx);
		else
			dev_info(&mesa->spi->dev, "tx=%*ph\n", (int)len, tx);
	}
	return ret;
}

enum mesa_status_source {
	MESA_STATUS_IRQ,
	MESA_STATUS_SYSFS,
	MESA_STATUS_SERIAL,
};

static int mesa_read_status(struct mesa_spi *mesa, struct mesa_a9_status *st,
			    enum mesa_status_source source, bool *bad_record)
{
	bool serial = source == MESA_STATUS_SERIAL;
	int ret;

	if (bad_record)
		*bad_record = false;
	ret = mesa_a9_spi_locked(mesa, mesa_a9_status_tx,
				 MESA_A9_STATUS_XFER_LEN, true, serial);
	if (ret) {
		if (!serial)
			dev_info_ratelimited(&mesa->spi->dev, "status transfer failed %d\n", ret);
		return ret;
	}

	if (source == MESA_STATUS_IRQ &&
	    !memchr_inv(mesa->rx, 0, MESA_A9_STATUS_XFER_LEN))
		return 0;

	memcpy(mesa->status, mesa->rx, sizeof(mesa->status));
	mesa->status_len = sizeof(mesa->status);
	ret = mesa_a9_status_parse(mesa->status, mesa->status_len, st);
	if (ret && bad_record)
		*bad_record = true;
	if (!ret) {
		/* Reset-done is a clear-on-read event in flags11. */
		if ((st->flags11 & 0x70) == 0x10 || (st->flags11 & 0x70) == 0x30)
			mesa->id_logged = false;
		if (!st->state && !mesa->id_logged) {
			dev_info(&mesa->spi->dev, "id=%04x\n", st->context & 0xffff);
			mesa->id_logged = true;
		}
	}
	if (!serial)
		dev_info_ratelimited(&mesa->spi->dev,
				     "rx=%*ph parse=%d state=%02x byte8=%02x flags9=%02x flags11=%02x context=%08x\n",
				     MESA_A9_STATUS_XFER_LEN, mesa->status, ret,
				     st->state, mesa->status[MESA_A9_STATUS_ECHO_LEN +
							     MESA_A9_STATUS_ST_STATUS],
				     st->flags9, st->flags11, st->context);
	return ret;
}

static irqreturn_t mesa_irq_thread(int irq, void *data)
{
	struct mesa_spi *mesa = data;
	struct mesa_a9_status st = {};
	unsigned long now = jiffies;

	mutex_lock(&mesa->lock);
	if (mesa->irq_count >= MESA_IRQ_LIMIT &&
	    time_before(now, mesa->edges[mesa->next_edge] + HZ)) {
		disable_irq_nosync(irq);
		dev_warn(&mesa->spi->dev, "disabled IRQ after more than %u interrupts in one second\n",
			 MESA_IRQ_LIMIT);
	}
	mesa->edges[mesa->next_edge] = now;
	mesa->next_edge = (mesa->next_edge + 1) % MESA_IRQ_LIMIT;
	mesa->irq_count++;
	mesa_read_status(mesa, &st, MESA_STATUS_IRQ, NULL);
	mutex_unlock(&mesa->lock);
	return IRQ_HANDLED;
}

static ssize_t status_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct mesa_spi *mesa = dev_get_drvdata(dev);
	struct mesa_a9_status st = {};
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	mutex_lock(&mesa->lock);
	ret = mesa_read_status(mesa, &st, MESA_STATUS_SYSFS, NULL);
	mutex_unlock(&mesa->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(status);

static int mesa_read_serial(struct mesa_spi *mesa)
{
	static const u8 command[] = { 0x80, 0x70, 0, 7, 0, 0, 0 };
	static const u8 read_cmd[] = { 0x80, 0x13, 0, 11, 0, 0, 0,
				       MESA_SERIAL_REPLY_LEN, 0, 0, 0 };
	static const u8 zeros[MESA_SERIAL_REPLY_LEN];
	struct mesa_a9_status st;
	unsigned int poll;
	bool bad_record;
	int ret;

	ret = mesa_a9_spi_locked(mesa, command, sizeof(command), false, true);
	if (ret)
		return ret;
	for (poll = 0; poll < DIV_ROUND_UP(MESA_WAIT_MS, MESA_POLL_MS); poll++) {
		ret = mesa_read_status(mesa, &st, MESA_STATUS_SERIAL, &bad_record);
		if (bad_record) {
			dev_info(&mesa->spi->dev, "serial status parse failed %d\n", ret);
			msleep(MESA_POLL_MS);
			continue;
		}
		if (ret)
			return ret;
		if (st.state == 7) {
			if (st.context != MESA_SERIAL_REPLY_LEN)
				return -EPROTO;
			break;
		}
		msleep(MESA_POLL_MS);
	}
	if (poll == DIV_ROUND_UP(MESA_WAIT_MS, MESA_POLL_MS))
		return -ETIMEDOUT;

	ret = mesa_a9_spi_locked(mesa, read_cmd, sizeof(read_cmd), false, true);
	if (ret)
		return ret;
	ret = mesa_a9_spi_locked(mesa, zeros, sizeof(zeros), true, true);
	if (ret)
		return ret;
	memcpy(mesa->serial, mesa->rx, sizeof(mesa->serial));
	mesa->serial_len = sizeof(mesa->serial);
	return mesa_read_status(mesa, &st, MESA_STATUS_SERIAL, NULL);
}

static ssize_t serial_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct mesa_spi *mesa = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	mutex_lock(&mesa->lock);
	ret = mesa_read_serial(mesa);
	if (ret)
		dev_info(dev, "serial failed %d\n", ret);
	mutex_unlock(&mesa->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(serial);

static ssize_t last_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct mesa_spi *mesa = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&mesa->lock);
	len = sysfs_emit(buf, "irq_count=%llu\nstatus=%*ph\nserial=%*ph\n",
			 mesa->irq_count, mesa->status_len, mesa->status,
			 mesa->serial_len, mesa->serial);
	mutex_unlock(&mesa->lock);
	return len;
}
static DEVICE_ATTR_ADMIN_RO(last);

static struct attribute *mesa_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_serial.attr,
	&dev_attr_last.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mesa);

static int mesa_spi_probe(struct spi_device *spi)
{
	struct mesa_spi *mesa;
	int ret;

	mesa = devm_kzalloc(&spi->dev, sizeof(*mesa), GFP_KERNEL);
	if (!mesa)
		return -ENOMEM;
	mesa->tx = devm_kmalloc(&spi->dev, MESA_SERIAL_REPLY_LEN, GFP_KERNEL);
	mesa->rx = devm_kmalloc(&spi->dev, MESA_SERIAL_REPLY_LEN, GFP_KERNEL);
	if (!mesa->tx || !mesa->rx)
		return -ENOMEM;
	mutex_init(&mesa->lock);
	mesa->spi = spi;
	spi_set_drvdata(spi, mesa);
	spi->mode = SPI_CPHA;
	spi->bits_per_word = 8;
	spi->max_speed_hz = 8000000;
	ret = spi_setup(spi);
	if (ret)
		return ret;
	if (spi->irq <= 0)
		return spi->irq ?: -EINVAL;
	return devm_request_threaded_irq(&spi->dev, spi->irq, NULL,
					 mesa_irq_thread, IRQF_ONESHOT,
					 dev_name(&spi->dev), mesa);
}

static const struct of_device_id mesa_spi_of_match[] = {
	{ .compatible = "apple,d101-mesa-spi" },
	{}
};
MODULE_DEVICE_TABLE(of, mesa_spi_of_match);

static const struct spi_device_id mesa_spi_ids[] = {
	{ "d101-mesa-spi" },
	{}
};
MODULE_DEVICE_TABLE(spi, mesa_spi_ids);

static struct spi_driver mesa_spi_driver = {
	.driver = {
		.name = "apple-mesa-spi",
		.of_match_table = mesa_spi_of_match,
		.dev_groups = mesa_groups,
	},
	.id_table = mesa_spi_ids,
	.probe = mesa_spi_probe,
};
module_spi_driver(mesa_spi_driver);

MODULE_DESCRIPTION("Apple iPhone 7 Mesa SPI status and serial driver");
MODULE_LICENSE("GPL");

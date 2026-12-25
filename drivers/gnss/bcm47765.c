// SPDX-License-Identifier: GPL-2.0
/*
 * Broadcom BCM47765 GNSS receiver, SPI transport
 *
 * The receiver exchanges a byte stream with the host over SPI in a framed
 * "stream mode". Every transfer starts with one control byte from the host
 * and one status byte from the receiver, followed by a 16-bit little-endian
 * length in each direction and the payload:
 *
 *   MOSI: ctrl | tx len lo | tx len hi | tx payload ...
 *   MISO: stat | rx len lo | rx len hi | rx payload ...
 *
 * In full-duplex mode the receiver returns as much of its pending data as
 * fits in the transfer. The status byte reports the free space in its
 * receive ring, which the host must not exceed.
 *
 * The receiver raises host-req while it has data for the host. Before a
 * transfer the host raises mcu-req and waits for mcu-resp, which tells it
 * that the receiver's MCU is awake.
 *
 * Everything above the byte stream (framing, firmware download, sessions)
 * is left to user space.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define BCM_CTRL_FULL_DUPLEX	0x40
#define BCM_CTRL_LEN_2B		0x10
#define BCM_CTRL		(BCM_CTRL_FULL_DUPLEX | BCM_CTRL_LEN_2B)

#define BCM_STAT_CNT		GENMASK(2, 0)
#define BCM_STAT_SZE		GENMASK(4, 3)

#define BCM_HDR_LEN		3
#define BCM_MAX_PAYLOAD		2048
#define BCM_MAX_XFER		(BCM_HDR_LEN + BCM_MAX_PAYLOAD)

/* Free space in the receiver's ring before the first status byte. */
#define BCM_RX_RING_SIZE	6144

#define BCM_WAKE_TIMEOUT_US	100000
#define BCM_ROOM_TIMEOUT_MS	1000
#define BCM_STANDBY_MS		25

static const unsigned int bcm47765_block_size[] = { 32, 256, 2048, 16384 };

static const char * const bcm47765_supplies[] = { "vdd", "vdd-rf", "vdd-aux" };

struct bcm47765_data {
	struct spi_device *spi;
	struct gnss_device *gdev;

	struct gpio_desc *enable_gpio;
	struct gpio_desc *host_req_gpio;
	struct gpio_desc *mcu_req_gpio;
	struct gpio_desc *mcu_resp_gpio;
	int irq;

	/* Serialises transfers and the state below. */
	struct mutex lock;
	bool open;
	unsigned int room;

	u8 *tx;
	u8 *rx;
};

static unsigned int bcm47765_room(u8 stat)
{
	return bcm47765_block_size[FIELD_GET(BCM_STAT_SZE, stat)] *
	       FIELD_GET(BCM_STAT_CNT, stat);
}

static int bcm47765_wake(struct bcm47765_data *data)
{
	int val, ret;

	gpiod_set_value_cansleep(data->mcu_req_gpio, 1);

	ret = read_poll_timeout(gpiod_get_value_cansleep, val, val, 1000,
				BCM_WAKE_TIMEOUT_US, false,
				data->mcu_resp_gpio);
	if (ret) {
		gpiod_set_value_cansleep(data->mcu_req_gpio, 0);
		dev_err_ratelimited(&data->spi->dev, "receiver does not wake\n");
	}

	return ret;
}

static void bcm47765_sleep(struct bcm47765_data *data)
{
	gpiod_set_value_cansleep(data->mcu_req_gpio, 0);
}

static void bcm47765_receive(struct bcm47765_data *data, size_t len)
{
	int ret;

	if (!len)
		return;

	ret = gnss_insert_raw(data->gdev, data->rx + BCM_HDR_LEN, len);
	if (ret < len)
		dev_warn_ratelimited(&data->spi->dev,
				     "dropped %zu received bytes\n", len - ret);
}

/*
 * One full-duplex transfer: send @len bytes already placed after the
 * header, take what the receiver returned in the same transfer, and update
 * the free space. Returns the receiver's pending length from the header.
 */
static int bcm47765_xfer(struct bcm47765_data *data, size_t len,
			 size_t rx_len)
{
	struct spi_transfer t = {
		.tx_buf = data->tx,
		.rx_buf = data->rx,
		.len = BCM_HDR_LEN + max(len, rx_len),
		.bits_per_word = 8,
	};
	unsigned int pending;
	int ret;

	data->tx[0] = BCM_CTRL;
	put_unaligned_le16(len, &data->tx[1]);
	if (rx_len > len)
		memset(data->tx + BCM_HDR_LEN + len, 0, rx_len - len);

	ret = spi_sync_transfer(data->spi, &t, 1);
	if (ret)
		return ret;

	data->room = bcm47765_room(data->rx[0]);
	pending = get_unaligned_le16(&data->rx[1]);

	bcm47765_receive(data, min3((size_t)pending, max(len, rx_len),
				    (size_t)BCM_MAX_PAYLOAD));

	return pending;
}

/* Read what the receiver has pending, if anything. */
static int bcm47765_read(struct bcm47765_data *data)
{
	int pending;

	/* A header-only transfer reports the pending length. */
	pending = bcm47765_xfer(data, 0, 0);
	if (pending <= 0)
		return pending;

	return bcm47765_xfer(data, 0, min(pending, BCM_MAX_PAYLOAD));
}

static irqreturn_t bcm47765_irq(int irq, void *dev_id)
{
	struct bcm47765_data *data = dev_id;
	int ret = 0;

	mutex_lock(&data->lock);

	if (!data->open)
		goto out_unlock;

	ret = bcm47765_wake(data);
	if (ret)
		goto out_unlock;

	while (gpiod_get_value_cansleep(data->host_req_gpio)) {
		ret = bcm47765_read(data);
		if (ret < 0)
			break;
		/* host-req high with nothing pending: let it settle. */
		if (ret == 0) {
			ret = -EAGAIN;
			break;
		}
	}

	bcm47765_sleep(data);

out_unlock:
	mutex_unlock(&data->lock);

	/* The interrupt is level triggered: do not spin on a stuck line. */
	if (ret < 0)
		usleep_range(1000, 2000);

	return IRQ_HANDLED;
}

static int bcm47765_write_raw(struct gnss_device *gdev,
			      const unsigned char *buf, size_t count)
{
	struct bcm47765_data *data = gnss_get_drvdata(gdev);
	unsigned long timeout;
	size_t sent = 0;
	int ret;

	mutex_lock(&data->lock);

	ret = bcm47765_wake(data);
	if (ret)
		goto out_unlock;

	timeout = jiffies + msecs_to_jiffies(BCM_ROOM_TIMEOUT_MS);

	while (sent < count) {
		size_t len = min3(count - sent, (size_t)BCM_MAX_PAYLOAD,
				  (size_t)data->room);

		if (!len) {
			/*
			 * The receiver's ring is full. Reading lets it run
			 * and refreshes the free space.
			 */
			if (time_after(jiffies, timeout)) {
				ret = -ETIMEDOUT;
				break;
			}
			ret = bcm47765_read(data);
			if (ret < 0)
				break;
			if (!data->room)
				usleep_range(1000, 2000);
			continue;
		}

		memcpy(data->tx + BCM_HDR_LEN, buf + sent, len);
		ret = bcm47765_xfer(data, len, 0);
		if (ret < 0)
			break;

		sent += len;
		timeout = jiffies + msecs_to_jiffies(BCM_ROOM_TIMEOUT_MS);
	}

	bcm47765_sleep(data);

out_unlock:
	mutex_unlock(&data->lock);

	if (sent)
		return sent;

	return ret < 0 ? ret : 0;
}

static int bcm47765_open(struct gnss_device *gdev)
{
	struct bcm47765_data *data = gnss_get_drvdata(gdev);

	/* Every open starts the receiver from reset. */
	gpiod_set_value_cansleep(data->enable_gpio, 0);
	msleep(BCM_STANDBY_MS);
	gpiod_set_value_cansleep(data->enable_gpio, 1);
	msleep(BCM_STANDBY_MS);

	mutex_lock(&data->lock);
	data->open = true;
	data->room = BCM_RX_RING_SIZE;
	mutex_unlock(&data->lock);

	enable_irq(data->irq);

	return 0;
}

static void bcm47765_close(struct gnss_device *gdev)
{
	struct bcm47765_data *data = gnss_get_drvdata(gdev);

	disable_irq(data->irq);

	mutex_lock(&data->lock);
	data->open = false;
	mutex_unlock(&data->lock);

	gpiod_set_value_cansleep(data->mcu_req_gpio, 0);
	gpiod_set_value_cansleep(data->enable_gpio, 0);
}

static const struct gnss_operations bcm47765_gnss_ops = {
	.open		= bcm47765_open,
	.close		= bcm47765_close,
	.write_raw	= bcm47765_write_raw,
};

static int bcm47765_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct bcm47765_data *data;
	struct gnss_device *gdev;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->spi = spi;
	mutex_init(&data->lock);

	data->tx = devm_kmalloc(dev, BCM_MAX_XFER, GFP_KERNEL);
	data->rx = devm_kmalloc(dev, BCM_MAX_XFER, GFP_KERNEL);
	if (!data->tx || !data->rx)
		return -ENOMEM;

	/* In standby until opened. */
	data->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(data->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(data->enable_gpio),
				     "failed to get enable GPIO\n");

	data->host_req_gpio = devm_gpiod_get(dev, "host-req", GPIOD_IN);
	if (IS_ERR(data->host_req_gpio))
		return dev_err_probe(dev, PTR_ERR(data->host_req_gpio),
				     "failed to get host-req GPIO\n");

	data->mcu_req_gpio = devm_gpiod_get(dev, "mcu-req", GPIOD_OUT_LOW);
	if (IS_ERR(data->mcu_req_gpio))
		return dev_err_probe(dev, PTR_ERR(data->mcu_req_gpio),
				     "failed to get mcu-req GPIO\n");

	data->mcu_resp_gpio = devm_gpiod_get(dev, "mcu-resp", GPIOD_IN);
	if (IS_ERR(data->mcu_resp_gpio))
		return dev_err_probe(dev, PTR_ERR(data->mcu_resp_gpio),
				     "failed to get mcu-resp GPIO\n");

	/*
	 * The supplies stay on while the driver is bound; standby keeps the
	 * receiver idle while nobody has it open.
	 */
	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(bcm47765_supplies),
					     bcm47765_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	if (spi->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "no host-req interrupt\n");
	data->irq = spi->irq;

	ret = devm_request_threaded_irq(dev, data->irq, NULL, bcm47765_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request interrupt\n");

	gdev = gnss_allocate_device(dev);
	if (!gdev)
		return -ENOMEM;

	gdev->type = GNSS_TYPE_BRCM;
	gdev->ops = &bcm47765_gnss_ops;
	gnss_set_drvdata(gdev, data);
	data->gdev = gdev;

	ret = gnss_register_device(gdev);
	if (ret) {
		gnss_put_device(gdev);
		return ret;
	}

	spi_set_drvdata(spi, data);

	return 0;
}

static void bcm47765_remove(struct spi_device *spi)
{
	struct bcm47765_data *data = spi_get_drvdata(spi);

	gnss_deregister_device(data->gdev);
	gnss_put_device(data->gdev);
}

static const struct of_device_id bcm47765_of_match[] = {
	{ .compatible = "brcm,bcm47765" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm47765_of_match);

static const struct spi_device_id bcm47765_spi_ids[] = {
	{ "bcm47765" },
	{ }
};
MODULE_DEVICE_TABLE(spi, bcm47765_spi_ids);

static struct spi_driver bcm47765_driver = {
	.driver = {
		.name		= "gnss-bcm47765",
		.of_match_table	= bcm47765_of_match,
	},
	.probe		= bcm47765_probe,
	.remove		= bcm47765_remove,
	.id_table	= bcm47765_spi_ids,
};
module_spi_driver(bcm47765_driver);

MODULE_DESCRIPTION("Broadcom BCM47765 GNSS receiver SPI driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal SPI driver for Focaltech FT8006S touch controllers.
 *
 * [CODE] Protocol, register offsets and report layout are taken from
 * 99-blossom/kernel_xiaomi_blossom_linux:
 *   drivers/input/touchscreen/ft8006s_spi/focaltech_spi.c
 *   drivers/input/touchscreen/ft8006s_spi/focaltech_core.c
 *
 * Only the standard report path is implemented: chip detection, threaded IRQ,
 * MT Type B reporting and suspend/resume.  FW upgrade, gestures, ESD check,
 * MP/procfs and vendor FB notifier glue are deliberately omitted.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>

#define FTS_SPI_RETRIES		3
#define FTS_SPI_BUF_LEN		256
#define FTS_SPI_HEADER_LEN	6
#define FTS_SPI_DUMMY_BYTES	3
#define FTS_CS_HIGH_DELAY_US	150

#define FTS_WRITE_CMD		0x00
#define FTS_READ_CMD		0xA0	/* 0x80 | CRC16 enable (0x20) */

#define FTS_CMD_START1		0x55
#define FTS_CMD_START2		0xAA
#define FTS_CMD_READ_ID		0x90
#define FTS_REG_FW_VER		0xA6
#define FTS_REG_POWER_MODE	0xA5
#define FTS_POWER_MODE_SLEEP	0x03

#define FTS_REPORT_REG		0x01
#define FTS_MAX_POINTS		10
#define FTS_POINT_LEN		6
#define FTS_REPORT_LEN		(FTS_MAX_POINTS * FTS_POINT_LEN + 3)

#define FTS_X_H_POS		3
#define FTS_X_L_POS		4
#define FTS_Y_H_POS		5
#define FTS_Y_L_POS		6
#define FTS_PRE_POS		7
#define FTS_AREA_POS		8
#define FTS_POINT_NUM_POS	2
#define FTS_EVENT_POS		3
#define FTS_ID_POS		5

#define FTS_TOUCH_DOWN		0
#define FTS_TOUCH_CONTACT	2

struct fts8006s {
	struct spi_device *spi;
	struct input_dev *input;
	struct mutex bus_lock;
	u8 *tx;
	u8 *rx;
	u8 report[FTS_REPORT_LEN];
	unsigned int max_touch_num;
	unsigned int x_max;
	unsigned int y_max;
	unsigned long active_slots;
	int irq;
};

static void fts8006s_crc16(const u8 *data, size_t len, u16 *crc_out)
{
	u16 crc = 0xffff;
	size_t i;
	int j;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (j = 0; j < 8; j++) {
			if (crc & BIT(0))
				crc = (crc >> 1) ^ 0x8408;
			else
				crc >>= 1;
		}
	}

	*crc_out = crc;
}

static int fts8006s_xfer(struct fts8006s *fts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = fts->tx,
		.rx_buf = fts->rx,
		.len = len,
	};
	struct spi_message msg;
	int ret;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(fts->spi, &msg);
	if (ret)
		return ret;

	/* [CODE] vendor status byte: (rx[3] & 0xa0) == 0 means OK. */
	return (fts->rx[3] & 0xa0) ? -EIO : 0;
}

static int fts8006s_write(struct fts8006s *fts, const u8 *cmd, size_t len)
{
	size_t payload = len ? len - 1 : 0;
	size_t total = 4 + FTS_SPI_DUMMY_BYTES + payload;
	int ret, i;

	if (!len || total > FTS_SPI_BUF_LEN)
		return -EINVAL;

	mutex_lock(&fts->bus_lock);
	memset(fts->tx, 0, FTS_SPI_BUF_LEN);
	memset(fts->rx, 0, FTS_SPI_BUF_LEN);

	fts->tx[0] = cmd[0];
	fts->tx[1] = FTS_WRITE_CMD;
	fts->tx[2] = (payload >> 8) & 0xff;
	fts->tx[3] = payload & 0xff;
	if (payload)
		memcpy(&fts->tx[4 + FTS_SPI_DUMMY_BYTES], &cmd[1], payload);

	for (i = 0; i < FTS_SPI_RETRIES; i++) {
		ret = fts8006s_xfer(fts, total);
		if (!ret)
			break;
		udelay(FTS_CS_HIGH_DELAY_US);
	}

	udelay(FTS_CS_HIGH_DELAY_US);
	mutex_unlock(&fts->bus_lock);
	return ret;
}

static int fts8006s_read(struct fts8006s *fts, const u8 *cmd, size_t cmd_len,
			 u8 *data, size_t len)
{
	size_t data_off = 4 + FTS_SPI_DUMMY_BYTES;
	size_t total = data_off + len + 2;	/* 2 CRC bytes */
	int ret, i;

	if ((!cmd && cmd_len) || !data || !len || total > FTS_SPI_BUF_LEN)
		return -EINVAL;

	mutex_lock(&fts->bus_lock);
	memset(fts->tx, 0, FTS_SPI_BUF_LEN);
	memset(fts->rx, 0, FTS_SPI_BUF_LEN);

	if (cmd_len)
		fts->tx[0] = cmd[0];
	fts->tx[1] = FTS_READ_CMD;
	fts->tx[2] = (len >> 8) & 0xff;
	fts->tx[3] = len & 0xff;

	for (i = 0; i < FTS_SPI_RETRIES; i++) {
		u16 crc_calc, crc_read;

		ret = fts8006s_xfer(fts, total);
		if (ret)
			goto retry;

		memcpy(data, &fts->rx[data_off], len);
		fts8006s_crc16(&fts->rx[data_off], len + 2, &crc_calc);
		crc_read = fts->rx[data_off + len] |
			   (fts->rx[data_off + len + 1] << 8);
		if (crc_calc == crc_read)
			break;
		ret = -EIO;
retry:
		udelay(FTS_CS_HIGH_DELAY_US);
	}

	udelay(FTS_CS_HIGH_DELAY_US);
	mutex_unlock(&fts->bus_lock);
	return ret;
}

static int fts8006s_read_reg(struct fts8006s *fts, u8 reg, u8 *val)
{
	return fts8006s_read(fts, &reg, 1, val, 1);
}

static int fts8006s_detect(struct fts8006s *fts)
{
	u8 start[2] = { FTS_CMD_START1, FTS_CMD_START2 };
	u8 id_cmd[4] = { FTS_CMD_READ_ID, 0, 0, 0 };
	u8 id[2] = { 0 };
	u8 fw_ver = 0;
	int ret, i;

	for (i = 0; i < 3; i++) {
		ret = fts8006s_write(fts, start, ARRAY_SIZE(start));
		if (ret)
			continue;

		msleep(50);
		ret = fts8006s_read(fts, id_cmd, ARRAY_SIZE(id_cmd), id,
				    ARRAY_SIZE(id));
		if (ret)
			continue;

		/* [CODE] FT8006S boot IDs: 0x19 0x86 or 0x19 0x42. */
		if (id[0] == 0x19 && (id[1] == 0x86 || id[1] == 0x42))
			break;
	}

	if (i == 3) {
		dev_err(&fts->spi->dev, "no Focaltech touch controller (id %02x %02x)\n",
			id[0], id[1]);
		return -ENODEV;
	}

	if (!fts8006s_read_reg(fts, FTS_REG_FW_VER, &fw_ver))
		dev_info(&fts->spi->dev, "FT8006S boot id %02x%02x, fw 0x%02x\n",
			 id[0], id[1], fw_ver);

	return 0;
}

static void fts8006s_release_slots(struct fts8006s *fts)
{
	unsigned int i;

	if (!fts->input)
		return;

	for (i = 0; i < fts->max_touch_num; i++) {
		if (fts->active_slots & BIT(i)) {
			input_mt_slot(fts->input, i);
			input_mt_report_slot_state(fts->input, MT_TOOL_FINGER,
						   false);
		}
	}

	fts->active_slots = 0;
	input_report_key(fts->input, BTN_TOUCH, 0);
	input_mt_sync_frame(fts->input);
	input_sync(fts->input);
}

static int fts8006s_report(struct fts8006s *fts)
{
	u8 *buf = fts->report;
	unsigned long slots = 0;
	unsigned int count, i;
	int ret;

	memset(buf, 0xff, sizeof(fts->report));
	buf[0] = FTS_REPORT_REG;
	ret = fts8006s_read(fts, buf, 1, buf + 1, sizeof(fts->report) - 1);
	if (ret || (buf[1] & 0xf0) != 0x90)
		return ret ? ret : -EIO;

	count = buf[FTS_POINT_NUM_POS] & 0x0f;
	if (!count)
		return fts8006s_release_slots(fts), 0;
	if (count > fts->max_touch_num)
		return -EINVAL;

	for (i = 0; i < fts->max_touch_num; i++) {
		unsigned int base = i * FTS_POINT_LEN;
		unsigned int id = buf[FTS_ID_POS + base] >> 4;
		unsigned int flag = buf[FTS_EVENT_POS + base] >> 6;
		unsigned int x, y, area;

		if (id >= 0x0f)
			break;
		if (id >= fts->max_touch_num)
			return -EINVAL;

		input_mt_slot(fts->input, id);
		if (flag != FTS_TOUCH_DOWN && flag != FTS_TOUCH_CONTACT) {
			input_mt_report_slot_state(fts->input, MT_TOOL_FINGER,
						   false);
			continue;
		}

		x = ((buf[FTS_X_H_POS + base] & 0x0f) << 8) |
		    buf[FTS_X_L_POS + base];
		y = ((buf[FTS_Y_H_POS + base] & 0x0f) << 8) |
		    buf[FTS_Y_L_POS + base];
		area = buf[FTS_AREA_POS + base] >> 4;

		input_mt_report_slot_state(fts->input, MT_TOOL_FINGER, true);
		input_report_abs(fts->input, ABS_MT_POSITION_X, x);
		input_report_abs(fts->input, ABS_MT_POSITION_Y, y);
		input_report_abs(fts->input, ABS_MT_TOUCH_MAJOR,
				 area ? area : 9);
		slots |= BIT(id);
	}

	for (i = 0; i < fts->max_touch_num; i++) {
		if ((fts->active_slots & ~slots) & BIT(i)) {
			input_mt_slot(fts->input, i);
			input_mt_report_slot_state(fts->input, MT_TOOL_FINGER,
						   false);
		}
	}

	fts->active_slots = slots;
	input_report_key(fts->input, BTN_TOUCH, !!slots);
	input_mt_sync_frame(fts->input);
	input_sync(fts->input);
	return 0;
}

static irqreturn_t fts8006s_irq(int irq, void *dev_id)
{
	struct fts8006s *fts = dev_id;

	fts8006s_report(fts);
	return IRQ_HANDLED;
}

static int fts8006s_parse_dt(struct fts8006s *fts)
{
	struct device *dev = &fts->spi->dev;
	u32 coords[4];
	int ret;

	ret = of_property_read_u32_array(dev->of_node, "focaltech,display-coords",
					 coords, ARRAY_SIZE(coords));
	if (!ret) {
		fts->x_max = coords[2];
		fts->y_max = coords[3];
	}
	of_property_read_u32(dev->of_node, "focaltech,max-touch-number",
			     &fts->max_touch_num);

	if (!fts->x_max)
		fts->x_max = 720;
	if (!fts->y_max)
		fts->y_max = 1600;
	if (!fts->max_touch_num || fts->max_touch_num > FTS_MAX_POINTS)
		fts->max_touch_num = FTS_MAX_POINTS;

	return 0;
}

static int fts8006s_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fts8006s *fts;
	struct gpio_desc *reset;
	int irq, ret;

	fts = devm_kzalloc(dev, sizeof(*fts), GFP_KERNEL);
	if (!fts)
		return -ENOMEM;

	fts->spi = spi;
	spi_set_drvdata(spi, fts);
	mutex_init(&fts->bus_lock);
	fts->max_touch_num = FTS_MAX_POINTS;

	fts->tx = devm_kzalloc(dev, FTS_SPI_BUF_LEN, GFP_KERNEL);
	fts->rx = devm_kzalloc(dev, FTS_SPI_BUF_LEN, GFP_KERNEL);
	if (!fts->tx || !fts->rx)
		return -ENOMEM;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ret = fts8006s_parse_dt(fts);
	if (ret)
		return ret;

	/* [CODE] vendor: focaltech,reset-gpio (active low in board DTS). */
	reset = devm_gpiod_get_optional(dev, "focaltech,reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "reset GPIO\n");
	if (reset) {
		gpiod_set_value_cansleep(reset, 1);
		msleep(20);
		gpiod_set_value_cansleep(reset, 0);
		msleep(300);
	}

	ret = fts8006s_detect(fts);
	if (ret)
		return ret;

	fts->input = devm_input_allocate_device(dev);
	if (!fts->input)
		return -ENOMEM;

	fts->input->name = "FT8006S touchscreen";
	fts->input->phys = "spi-fts8006s/input0";
	fts->input->id.bustype = BUS_SPI;
	input_set_capability(fts->input, EV_KEY, BTN_TOUCH);
	input_set_abs_params(fts->input, ABS_MT_POSITION_X, 0, fts->x_max, 0, 0);
	input_set_abs_params(fts->input, ABS_MT_POSITION_Y, 0, fts->y_max, 0, 0);
	input_set_abs_params(fts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	ret = input_mt_init_slots(fts->input, fts->max_touch_num, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	ret = input_register_device(fts->input);
	if (ret)
		return ret;

	/* Prefer the standard DT "interrupts" property; fall back to the
	 * vendor-specific focaltech,irq-gpio property.
	 */
	irq = spi->irq;
	if (irq <= 0) {
		struct gpio_desc *irq_gpio;

		irq_gpio = devm_gpiod_get_optional(dev, "focaltech,irq",
						  GPIOD_IN);
		if (IS_ERR(irq_gpio))
			return dev_err_probe(dev, PTR_ERR(irq_gpio),
					     "IRQ GPIO\n");
		if (irq_gpio)
			irq = gpiod_to_irq(irq_gpio);
	}
	if (irq <= 0)
		return dev_err_probe(dev, -ENODEV, "no IRQ for touchscreen\n");

	fts->irq = irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, fts8006s_irq,
					IRQF_ONESHOT | IRQ_TYPE_EDGE_FALLING,
					"fts8006s", fts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ %d\n", irq);

	fts8006s_release_slots(fts);
	dev_info(dev, "FT8006S: %dx%d, %d slots, IRQ %d\n", fts->x_max,
		 fts->y_max, fts->max_touch_num, irq);
	return 0;
}

static void fts8006s_remove(struct spi_device *spi)
{
	struct fts8006s *fts = spi_get_drvdata(spi);

	fts8006s_release_slots(fts);
}

static int fts8006s_suspend(struct device *dev)
{
	struct fts8006s *fts = dev_get_drvdata(dev);
	u8 sleep = FTS_POWER_MODE_SLEEP;

	disable_irq(fts->irq);
	fts8006s_release_slots(fts);
	fts8006s_write(fts, (u8[]){ FTS_REG_POWER_MODE, sleep }, 2);
	return 0;
}

static int fts8006s_resume(struct device *dev)
{
	struct fts8006s *fts = dev_get_drvdata(dev);

	enable_irq(fts->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fts8006s_pm_ops, fts8006s_suspend,
				fts8006s_resume);

static const struct of_device_id fts8006s_of_match[] = {
	{ .compatible = "focaltech,fts8006s" },
	{ .compatible = "focaltech,fts" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, fts8006s_of_match);

static const struct spi_device_id fts8006s_id[] = {
	{ "fts8006s", 0 },
	{ "fts", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, fts8006s_id);

static struct spi_driver fts8006s_driver = {
	.id_table = fts8006s_id,
	.driver = {
		.name = "fts8006s-spi",
		.of_match_table = fts8006s_of_match,
		.pm = pm_sleep_ptr(&fts8006s_pm_ops),
	},
	.probe = fts8006s_probe,
	.remove = fts8006s_remove,
};
module_spi_driver(fts8006s_driver);

MODULE_DESCRIPTION("Focaltech FT8006S SPI touchscreen driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal SPI driver for Novatek NT36xxx touch controllers.
 *
 * [CODE] Protocol, boot sequence and report layout are taken from
 * 99-blossom/kernel_xiaomi_blossom_linux/drivers/input/touchscreen/nt36xxx_spi:
 *   nt36xxx.c, nt36xxx_mem_map.h
 *
 * This is intentionally a separate driver from the Focaltech one: it has its
 * own compatible strings, Kconfig symbol, SPI protocol, IRQ polarity and
 * firmware path.  Only the "firmware already running" path is implemented;
 * host-download of novatek_ts_fw.bin is NOT ported yet [UNIMPLEMENTED].
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>

#define NVT_SPI_BUF_LEN		256
#define NVT_DUMMY_BYTES		1
#define NVT_PAGE_CMD		0xff
#define NVT_SPI_WRITE_MASK	0x80
#define NVT_SPI_READ_MASK	0x7f

#define NVT_ENG_RST_ADDR	0x7fff80
#define NVT_TRIM_ID_ADDR	0x1f64e
#define NVT_MAX_POINTS		10
#define NVT_POINT_LEN		66
#define NVT_PRESSURE_MAX	1000

/* [CODE] board DTS from 99-blossom touchscreen.dtsi */
#define NVT_DEFAULT_SWRST_N8_ADDR	0x03f0fe
#define NVT_DEFAULT_SPI_RD_FAST_ADDR	0x03f310

struct nvt36xxx {
	struct spi_device *spi;
	struct input_dev *input;
	struct mutex bus_lock;
	unsigned int swrst_n8_addr;
	unsigned int spi_rd_fast_addr;
	u32 event_addr;
	u32 boot_rdy_addr;
	unsigned int max_touch_num;
	unsigned int x_max;
	unsigned int y_max;
	unsigned long active_slots;
	int irq;
};

/*
 * [CODE] trim ID table from nt36xxx_mem_map.h.  Only the fields the minimal
 * driver needs are kept: ID/mask, event buffer and boot-ready addresses.
 */
struct nvt_id_entry {
	u8 id[6];
	u8 mask[6];
	u32 event_addr;
	u32 boot_rdy_addr;
};

static const struct nvt_id_entry nvt_ids[] = {
	{{0xff, 0xff, 0xff, 0x75, 0x66, 0x03}, {0, 0, 0, 1, 1, 1},
	 0x22d00, 0x3f10d},
	{{0x0b, 0xff, 0xff, 0x72, 0x66, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x0b, 0xff, 0xff, 0x82, 0x66, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x0b, 0xff, 0xff, 0x25, 0x65, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x0a, 0xff, 0xff, 0x72, 0x65, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x0a, 0xff, 0xff, 0x72, 0x66, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x0a, 0xff, 0xff, 0x82, 0x66, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x0a, 0xff, 0xff, 0x70, 0x66, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x0b, 0xff, 0xff, 0x70, 0x66, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x0a, 0xff, 0xff, 0x72, 0x67, 0x03}, {1, 0, 0, 1, 1, 1},
	 0x21c00, 0x3f10d},
	{{0x55, 0x00, 0xff, 0x00, 0x00, 0x00}, {1, 1, 0, 1, 1, 1},
	 0x11e00, 0x1f141},
	{{0x55, 0x72, 0xff, 0x00, 0x00, 0x00}, {1, 1, 0, 1, 1, 1},
	 0x11e00, 0x1f141},
	{{0xaa, 0x00, 0xff, 0x00, 0x00, 0x00}, {1, 1, 0, 1, 1, 1},
	 0x11e00, 0x1f141},
	{{0xaa, 0x72, 0xff, 0x00, 0x00, 0x00}, {1, 1, 0, 1, 1, 1},
	 0x11e00, 0x1f141},
	{{0xff, 0xff, 0xff, 0x72, 0x67, 0x03}, {0, 0, 0, 1, 1, 1},
	 0x11e00, 0x1f141},
	{{0xff, 0xff, 0xff, 0x70, 0x66, 0x03}, {0, 0, 0, 1, 1, 1},
	 0x11e00, 0x1f141},
	{{0xff, 0xff, 0xff, 0x70, 0x67, 0x03}, {0, 0, 0, 1, 1, 1},
	 0x11e00, 0x1f141},
	{{0xff, 0xff, 0xff, 0x72, 0x66, 0x03}, {0, 0, 0, 1, 1, 1},
	 0x11e00, 0x1f141},
	{{0xff, 0xff, 0xff, 0x25, 0x65, 0x03}, {0, 0, 0, 1, 1, 1},
	 0x11a00, 0x1f141},
	{{0xff, 0xff, 0xff, 0x76, 0x66, 0x03}, {0, 0, 0, 1, 1, 1},
	 0x11a00, 0},
};

/* [CODE] CTP_SPI_READ()/CTP_SPI_WRITE() from nt36xxx.c:
 * - bit 7 of the first byte is R/W (1 = write, 0 = read);
 * - reads transfer len + 1 dummy byte and copy rx[2..] into buf[1..].
 */
static int nvt_spi_xfer(struct nvt36xxx *nvt, u8 *buf, size_t len, bool read)
{
	u8 tx[NVT_SPI_BUF_LEN] = { 0 };
	u8 rx[NVT_SPI_BUF_LEN] = { 0 };
	struct spi_transfer xfer = {
		.tx_buf = tx,
		.rx_buf = read ? rx : NULL,
	};
	struct spi_message msg;
	int ret, i;

	if (!len || len + 1 > NVT_SPI_BUF_LEN)
		return -EINVAL;

	mutex_lock(&nvt->bus_lock);
	memcpy(tx, buf, len);
	xfer.len = read ? len + NVT_DUMMY_BYTES : len;

	for (i = 0; i < 5; i++) {
		spi_message_init(&msg);
		spi_message_add_tail(&xfer, &msg);
		ret = spi_sync(nvt->spi, &msg);
		if (!ret)
			break;
	}

	if (!ret && read && len > 1)
		memcpy(&buf[1], &rx[1 + NVT_DUMMY_BYTES], len - 1);

	mutex_unlock(&nvt->bus_lock);
	return ret;
}

static int nvt_set_page(struct nvt36xxx *nvt, u32 addr)
{
	u8 buf[3] = {
		NVT_PAGE_CMD,
		(addr >> 15) & 0xff,
		(addr >> 7) & 0xff,
	};

	buf[0] |= NVT_SPI_WRITE_MASK;
	return nvt_spi_xfer(nvt, buf, sizeof(buf), false);
}

static int nvt_write_addr(struct nvt36xxx *nvt, u32 addr, u8 data)
{
	u8 buf[2];
	int ret;

	ret = nvt_set_page(nvt, addr);
	if (ret)
		return ret;

	buf[0] = (addr & NVT_SPI_READ_MASK) | NVT_SPI_WRITE_MASK;
	buf[1] = data;
	return nvt_spi_xfer(nvt, buf, sizeof(buf), false);
}

static int nvt_read_addr(struct nvt36xxx *nvt, u32 addr, u8 *buf, size_t len)
{
	int ret;

	ret = nvt_set_page(nvt, addr);
	if (ret)
		return ret;

	buf[0] = addr & NVT_SPI_READ_MASK;
	return nvt_spi_xfer(nvt, buf, len, true);
}

static int nvt_bootloader_reset(struct nvt36xxx *nvt)
{
	int ret;

	ret = nvt_write_addr(nvt, nvt->swrst_n8_addr, 0x69);
	if (ret)
		return ret;
	mdelay(5);

	if (nvt->spi_rd_fast_addr)
		return nvt_write_addr(nvt, nvt->spi_rd_fast_addr, 0x00);

	return 0;
}

static int nvt_detect(struct nvt36xxx *nvt)
{
	u8 id[7] = { 0 };
	int ret, retry, i, j;

	/* [CODE] nvt_eng_reset(): 0x5a at 0x7fff80. */
	ret = nvt_write_addr(nvt, NVT_ENG_RST_ADDR, 0x5a);
	if (ret)
		return ret;
	mdelay(1);
	msleep(10);

	for (retry = 5; retry > 0; retry--) {
		ret = nvt_bootloader_reset(nvt);
		if (ret)
			continue;

		ret = nvt_read_addr(nvt, NVT_TRIM_ID_ADDR, id, sizeof(id));
		if (ret)
			continue;

		for (i = 0; i < ARRAY_SIZE(nvt_ids); i++) {
			const struct nvt_id_entry *e = &nvt_ids[i];

			for (j = 0; j < ARRAY_SIZE(e->id); j++) {
				if (e->mask[j] && id[j + 1] != e->id[j])
					break;
			}
			if (j == ARRAY_SIZE(e->id)) {
				nvt->event_addr = e->event_addr;
				nvt->boot_rdy_addr = e->boot_rdy_addr;
				dev_info(&nvt->spi->dev,
					 "NT36xxx detected, event buffer 0x%06x\n",
					 nvt->event_addr);
				return 0;
			}
		}
		msleep(10);
	}

	return dev_err_probe(&nvt->spi->dev, -ENODEV,
			     "no Novatek touch controller found\n");
}

static void nvt_release_slots(struct nvt36xxx *nvt)
{
	unsigned int i;

	if (!nvt->input)
		return;

	for (i = 0; i < nvt->max_touch_num; i++) {
		if (nvt->active_slots & BIT(i)) {
			input_mt_slot(nvt->input, i);
			input_mt_report_slot_state(nvt->input, MT_TOOL_FINGER,
						   false);
		}
	}

	nvt->active_slots = 0;
	input_report_key(nvt->input, BTN_TOUCH, 0);
	input_mt_sync_frame(nvt->input);
	input_sync(nvt->input);
}

static int nvt_report(struct nvt36xxx *nvt)
{
	u8 buf[NVT_POINT_LEN + 1] = { 0 };
	unsigned long slots = 0;
	unsigned int i, count = 0;
	int ret;

	/* [CODE] the report buffer lives at EVENT_BUF_ADDR; the IRQ handler
	 * reads it from offset 0 after nvt_get_fw_info() set the page.  Set the
	 * page explicitly so other register accesses cannot disturb it.
	 */
	ret = nvt_set_page(nvt, nvt->event_addr);
	if (ret)
		return ret;

	ret = nvt_spi_xfer(nvt, buf, sizeof(buf), true);
	if (ret)
		return ret;

	for (i = 0; i < nvt->max_touch_num; i++) {
		unsigned int pos = 1 + 6 * i;
		unsigned int id, status, x, y, width, pressure;

		id = buf[pos] >> 3;
		if (!id || id > nvt->max_touch_num)
			continue;

		status = buf[pos] & 0x07;
		if (status != 0x01 && status != 0x02)
			continue;

		x = ((unsigned int)buf[pos + 1] << 4) | (buf[pos + 3] >> 4);
		y = ((unsigned int)buf[pos + 2] << 4) | (buf[pos + 3] & 0x0f);
		if (x > nvt->x_max || y > nvt->y_max)
			continue;

		width = buf[pos + 4] ?: 1;
		pressure = buf[pos + 5];
		if (i < 2)
			pressure |= (unsigned int)buf[63 + i] << 8;
		if (pressure > NVT_PRESSURE_MAX)
			pressure = NVT_PRESSURE_MAX;

		input_mt_slot(nvt->input, id - 1);
		input_mt_report_slot_state(nvt->input, MT_TOOL_FINGER, true);
		input_report_abs(nvt->input, ABS_MT_POSITION_X, x);
		input_report_abs(nvt->input, ABS_MT_POSITION_Y, y);
		input_report_abs(nvt->input, ABS_MT_TOUCH_MAJOR, width);
		input_report_abs(nvt->input, ABS_MT_PRESSURE, pressure);
		slots |= BIT(id - 1);
		count++;
	}

	for (i = 0; i < nvt->max_touch_num; i++) {
		if ((nvt->active_slots & ~slots) & BIT(i)) {
			input_mt_slot(nvt->input, i);
			input_mt_report_slot_state(nvt->input, MT_TOOL_FINGER,
						   false);
		}
	}

	nvt->active_slots = slots;
	input_report_key(nvt->input, BTN_TOUCH, !!count);
	input_mt_sync_frame(nvt->input);
	input_sync(nvt->input);
	return 0;
}

static irqreturn_t nvt36xxx_irq(int irq, void *dev_id)
{
	struct nvt36xxx *nvt = dev_id;

	nvt_report(nvt);
	return IRQ_HANDLED;
}

static int nvt36xxx_parse_dt(struct nvt36xxx *nvt)
{
	struct device *dev = &nvt->spi->dev;

	nvt->swrst_n8_addr = NVT_DEFAULT_SWRST_N8_ADDR;
	nvt->spi_rd_fast_addr = NVT_DEFAULT_SPI_RD_FAST_ADDR;
	of_property_read_u32(dev->of_node, "novatek,swrst-n8-addr",
			     &nvt->swrst_n8_addr);
	of_property_read_u32(dev->of_node, "novatek,spi-rd-fast-addr",
			     &nvt->spi_rd_fast_addr);

	of_property_read_u32(dev->of_node, "touchscreen-size-x", &nvt->x_max);
	of_property_read_u32(dev->of_node, "touchscreen-size-y", &nvt->y_max);
	if (!nvt->x_max)
		nvt->x_max = 720;
	if (!nvt->y_max)
		nvt->y_max = 1600;

	nvt->max_touch_num = NVT_MAX_POINTS;
	return 0;
}

static int nvt36xxx_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct nvt36xxx *nvt;
	struct gpio_desc *reset, *irq_gpio;
	int irq, ret;

	nvt = devm_kzalloc(dev, sizeof(*nvt), GFP_KERNEL);
	if (!nvt)
		return -ENOMEM;

	nvt->spi = spi;
	spi_set_drvdata(spi, nvt);
	mutex_init(&nvt->bus_lock);

	if (spi->controller->flags & SPI_CONTROLLER_HALF_DUPLEX)
		return dev_err_probe(dev, -EIO,
				     "full-duplex SPI master required\n");

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ret = nvt36xxx_parse_dt(nvt);
	if (ret)
		return ret;

	/* [CODE] board DTS: novatek,reset-gpio, novatek,irq-gpio.  The IRQ is
	 * edge rising on NT36xxx, unlike the falling-edge Focaltech device.
	 */
	reset = devm_gpiod_get_optional(dev, "novatek,reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "reset GPIO\n");
	if (reset) {
		gpiod_set_value_cansleep(reset, 1);
		msleep(20);
		gpiod_set_value_cansleep(reset, 0);
		msleep(300);
	}

	irq_gpio = devm_gpiod_get_optional(dev, "novatek,irq", GPIOD_IN);
	if (IS_ERR(irq_gpio))
		return dev_err_probe(dev, PTR_ERR(irq_gpio), "IRQ GPIO\n");
	irq = irq_gpio ? gpiod_to_irq(irq_gpio) : spi->irq;
	if (irq <= 0)
		return dev_err_probe(dev, -ENODEV, "no IRQ for touchscreen\n");

	ret = nvt_detect(nvt);
	if (ret)
		return ret;

	nvt->input = devm_input_allocate_device(dev);
	if (!nvt->input)
		return -ENOMEM;

	nvt->input->name = "NT36xxx touchscreen";
	nvt->input->phys = "spi-nt36xxx/input0";
	nvt->input->id.bustype = BUS_SPI;
	input_set_capability(nvt->input, EV_KEY, BTN_TOUCH);
	input_set_abs_params(nvt->input, ABS_MT_POSITION_X, 0, nvt->x_max, 0, 0);
	input_set_abs_params(nvt->input, ABS_MT_POSITION_Y, 0, nvt->y_max, 0, 0);
	input_set_abs_params(nvt->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(nvt->input, ABS_MT_PRESSURE, 0, NVT_PRESSURE_MAX,
			     0, 0);
	ret = input_mt_init_slots(nvt->input, nvt->max_touch_num, 0);
	if (ret)
		return ret;

	ret = input_register_device(nvt->input);
	if (ret)
		return ret;

	nvt->irq = irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, nvt36xxx_irq,
					IRQF_ONESHOT | IRQ_TYPE_EDGE_RISING,
					"nt36xxx", nvt);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ %d\n", irq);

	/* [CODE] nvt_boot_ready(): 1 at BOOT_RDY_ADDR.  Skipped for chips whose
	 * memory map has no BOOT_RDY_ADDR (e.g. NT36676F in the vendor table).
	 */
	if (nvt->boot_rdy_addr)
		nvt_write_addr(nvt, nvt->boot_rdy_addr, 1);

	nvt_release_slots(nvt);
	dev_info(dev, "NT36xxx: %dx%d, %d slots, IRQ %d\n", nvt->x_max,
		 nvt->y_max, nvt->max_touch_num, irq);
	return 0;
}

static void nvt36xxx_remove(struct spi_device *spi)
{
	struct nvt36xxx *nvt = spi_get_drvdata(spi);

	nvt_release_slots(nvt);
}

static int nvt36xxx_suspend(struct device *dev)
{
	struct nvt36xxx *nvt = dev_get_drvdata(dev);
	u8 sleep_cmd[2] = { 0x50, 0x11 };

	disable_irq(nvt->irq);
	nvt_release_slots(nvt);
	/* [CODE] HOST_CMD (event map 0x50) with payload 0x11 = deep sleep. */
	nvt_set_page(nvt, nvt->event_addr | 0x50);
	nvt_spi_xfer(nvt, sleep_cmd, sizeof(sleep_cmd), false);
	return 0;
}

static int nvt36xxx_resume(struct device *dev)
{
	struct nvt36xxx *nvt = dev_get_drvdata(dev);

	enable_irq(nvt->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(nvt36xxx_pm_ops, nvt36xxx_suspend,
				nvt36xxx_resume);

static const struct of_device_id nvt36xxx_of_match[] = {
	{ .compatible = "novatek,nt36xxx-spi" },
	{ .compatible = "novatek,NVT-ts-spi" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nvt36xxx_of_match);

static const struct spi_device_id nvt36xxx_id[] = {
	{ "nt36xxx-spi", 0 },
	{ "NVT-ts-spi", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, nvt36xxx_id);

static struct spi_driver nvt36xxx_driver = {
	.id_table = nvt36xxx_id,
	.driver = {
		.name = "nt36xxx-spi",
		.of_match_table = nvt36xxx_of_match,
		.pm = pm_sleep_ptr(&nvt36xxx_pm_ops),
	},
	.probe = nvt36xxx_probe,
	.remove = nvt36xxx_remove,
};
module_spi_driver(nvt36xxx_driver);

MODULE_DESCRIPTION("Novatek NT36xxx SPI touchscreen driver");
MODULE_LICENSE("GPL");

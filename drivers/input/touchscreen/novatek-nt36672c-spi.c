// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/*
 * Novatek NT36672C SPI no-flash touchscreen.
 * Protocol and register map derived from the Oplus driver:
 * Copyright (C) 2018-2020 Oplus. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <drm/drm_panel.h>

#define NT36672C_MAX_TOUCHES	10
#define NT36672C_FRAME_SIZE	65
#define NT36672C_POINT_DATA_LEN	78
#define NT36672C_MAX_PARTITIONS	64
#define NT36672C_FW_SECTOR_SIZE	4096
#define NT36672C_FW_MAX_SIZE	(148 * 1024)
#define NT36672C_SRAM_END		0x3f000
#define NT36672C_TRANSFER_SIZE	256
#define NT36672C_MAX_SPEED_HZ	9600000

#define NT36672C_CHIP_ID		0x1f64e
#define NT36672C_EVENT_BUF	0x22d00
#define NT36672C_HOST_CMD		(NT36672C_EVENT_BUF + 0x50)
#define NT36672C_RESET_STATE	(NT36672C_EVENT_BUF + 0x60)
#define NT36672C_FW_INFO		(NT36672C_EVENT_BUF + 0x78)
#define NT36672C_BOOT_READY	0x3f10d
#define NT36672C_ILM_LENGTH	0x3f118
#define NT36672C_DLM_LENGTH	0x3f130
#define NT36672C_ILM_DEST		0x3f128
#define NT36672C_DLM_DEST		0x3f12c
#define NT36672C_ILM_GOLDEN_CRC	0x3f100
#define NT36672C_DLM_GOLDEN_CRC	0x3f104
#define NT36672C_ILM_RESULT_CRC	0x3f120
#define NT36672C_DLM_RESULT_CRC	0x3f124
#define NT36672C_CRC_STATUS	0x3f133
#define NT36672C_CRC_ENABLE	0x3f30e
#define NT36672C_SW_RESET		0x3f0fe
#define NT36672C_ENG_RESET	0x7fff80

struct nt36672c_partition {
	u32 bin_addr;
	u32 sram_addr;
	u32 size;
	u32 crc;
};

struct nt36672c_fw_layout {
	unsigned int count;
	u8 version;
	struct nt36672c_partition parts[NT36672C_MAX_PARTITIONS];
};

struct nt36672c_point {
	u16 x, y, pressure;
	u8 width;
	bool active;
};

struct nt36672c_frame {
	struct nt36672c_point points[NT36672C_MAX_TOUCHES];
};

struct nt36672c_ts {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[2];
	unsigned int num_supplies;
	struct drm_panel_follower follower;
	struct touchscreen_properties prop;
	const struct firmware *firmware;
	struct nt36672c_fw_layout layout;
	u8 *tx_buf;
	u8 *rx_buf;
	size_t write_size;
	size_t read_size;
	unsigned int recovery_count;
	unsigned int bad_pkt_count;
	bool opened;
	bool panel_prepared;
	bool suspended;
	bool running;
};

/* The binary encodes the last byte index, not the number of bytes. */
static int nt36672c_parse_partition(struct nt36672c_partition *part,
				  size_t image_size)
{
	if (!part->size)
		return 0;

	if (part->bin_addr >= image_size ||
	    part->size >= image_size - part->bin_addr)
		return -EINVAL;

	/* Do not allow firmware partitions to overwrite control registers. */
	if (part->sram_addr >= NT36672C_SRAM_END ||
	    part->size >= NT36672C_SRAM_END - part->sram_addr ||
	    (part->sram_addr & 0x7f) == 0x7f)
		return -EINVAL;

	return 0;
}

static int nt36672c_parse_firmware(const u8 *data, size_t size,
				 struct nt36672c_fw_layout *layout)
{
	size_t image_size, pos;
	u32 checksum, header_end;
	unsigned int info_count, overlay_count, i;
	int error;

	if (size < NT36672C_FW_SECTOR_SIZE + 4 || size > NT36672C_FW_MAX_SIZE)
		return -EINVAL;

	checksum = size - 5;
	for (pos = 0; pos < size - 4; pos++)
		checksum += data[pos];
	if (-checksum != get_unaligned_le32(data + size - 4))
		return -EBADMSG;

	for (image_size = round_down(size - 4, NT36672C_FW_SECTOR_SIZE);
	     image_size; image_size -= NT36672C_FW_SECTOR_SIZE) {
		if (!memcmp(data + image_size - 3, "NVT", 3) ||
		    !memcmp(data + image_size - 3, "MOD", 3))
			break;
	}
	if (!image_size)
		return -EINVAL;

	pos = image_size - NT36672C_FW_SECTOR_SIZE;
	if (data[pos] + data[pos + 1] != 0xff)
		return -EBADMSG;

	header_end = get_unaligned_le32(data);
	if (header_end < 0x30 || header_end > image_size || (header_end & 0xf))
		return -EINVAL;

	info_count = (header_end - 0x30) / 0x10;
	overlay_count = (data[0x28] & BIT(4)) ? data[0x28] & 0xf : 0;
	if (info_count + overlay_count > NT36672C_MAX_PARTITIONS - 2)
		return -EINVAL;

	memset(layout, 0, sizeof(*layout));
	layout->version = data[pos];
	layout->count = 2 + info_count + overlay_count;
	for (i = 0; i < layout->count; i++) {
		struct nt36672c_partition *part = &layout->parts[i];

		if (i < 2) {
			pos = i * 12;
			part->bin_addr = get_unaligned_le32(data + pos);
			part->sram_addr = get_unaligned_le32(data + pos + 4);
			part->size = get_unaligned_le32(data + pos + 8);
			part->crc = get_unaligned_le32(data + 0x18 + i * 4);
			/* These two banks have a 17-bit CRC length register. */
			if (!part->size || part->size > 0x1ffff)
				return -EINVAL;
		} else {
			if (i < 2 + info_count) {
				pos = 0x30 + (i - 2) * 16;
			} else {
				unsigned int overlay = i - 2 - info_count;

				if ((overlay + 1) * 16 > layout->parts[1].size + 1)
					return -EINVAL;
				pos = layout->parts[1].bin_addr + overlay * 16;
			}
			if (pos > image_size - 16)
				return -EINVAL;
			part->sram_addr = get_unaligned_le32(data + pos);
			part->size = get_unaligned_le32(data + pos + 4);
			part->bin_addr = get_unaligned_le32(data + pos + 8);
			part->crc = get_unaligned_le32(data + pos + 12);
		}
		error = nt36672c_parse_partition(part, image_size);
		if (error)
			return error;
	}

	return 0;
}

static int nt36672c_decode_frame(const u8 *data, size_t size,
				unsigned int max_x, unsigned int max_y,
				struct nt36672c_frame *frame)
{
	u8 checksum = 0;
	bool recovery = true, watchdog = true;
	unsigned int i;

	if (size != NT36672C_FRAME_SIZE)
		return -EINVAL;

	for (i = 0; i < 6; i++) {
		recovery &= data[i] == 0x77;
		watchdog &= data[i] == 0xfd || data[i] == 0xfe;
	}
	if (recovery || watchdog)
		return -EHOSTDOWN;

	for (i = 0; i < size; i++)
		checksum += data[i];
	if (checksum)
		return -EBADMSG;

	memset(frame, 0, sizeof(*frame));
	for (i = 0; i < NT36672C_MAX_TOUCHES; i++) {
		const u8 *record = data + i * 6;
		unsigned int id = record[0] >> 3;
		unsigned int state = record[0] & 7;
		struct nt36672c_point *point;
		u16 x, y, pressure;

		if (!id || id > NT36672C_MAX_TOUCHES || (state != 1 && state != 2))
			continue;
		x = (record[1] << 4) | (record[3] >> 4);
		y = (record[2] << 4) | (record[3] & 0xf);
		if (x > max_x || y > max_y)
			continue;
		point = &frame->points[id - 1];
		if (point->active)
			return -EBADMSG;
		pressure = record[5];
		if (i < 2)
			pressure |= data[62 + i] << 8;
		point->x = x;
		point->y = y;
		point->width = max_t(u8, record[4], 1);
		point->pressure = clamp_val(pressure, 1, 1000);
		point->active = true;
	}

	return 0;
}

/*
 * input->mutex serializes open/close, panel and system PM callbacks.
 * The IRQ is drained before any of those callbacks change hardware state.
 * The threaded IRQ therefore owns these DMA-safe buffers while running.
 */
static int nt36672c_set_page(struct nt36672c_ts *ts, u32 address)
{
	ts->tx_buf[0] = 0xff;
	ts->tx_buf[1] = address >> 15;
	ts->tx_buf[2] = address >> 7;

	return spi_write(ts->spi, ts->tx_buf, 3);
}

static int nt36672c_write(struct nt36672c_ts *ts, u32 address,
			 const u8 *data, size_t size)
{
	int error;

	/* 0xff is the page command, not a writable register offset. */
	if ((address & 0x7f) == 0x7f)
		return -EINVAL;

	while (size) {
		size_t count = min(size, ts->write_size);

		/* Keep the following chunk away from the reserved offset. */
		if (size > count && ((address + count) & 0x7f) == 0x7f)
			count--;
		error = nt36672c_set_page(ts, address);
		if (error)
			return error;
		ts->tx_buf[0] = (address & 0x7f) | 0x80;
		memcpy(ts->tx_buf + 1, data, count);
		error = spi_write(ts->spi, ts->tx_buf, count + 1);
		if (error)
			return error;
		address += count;
		data += count;
		size -= count;
	}

	return 0;
}

static int nt36672c_write_u8(struct nt36672c_ts *ts, u32 address, u8 value)
{
	return nt36672c_write(ts, address, &value, 1);
}

static int nt36672c_read(struct nt36672c_ts *ts, u32 address,
			u8 *data, size_t size)
{
	struct spi_transfer transfer = {
		.tx_buf = ts->tx_buf,
		.rx_buf = ts->rx_buf,
		.len = size + 2,
	};
	int error;

	if (size > ts->read_size)
		return -EINVAL;
	error = nt36672c_set_page(ts, address);
	if (error)
		return error;
	memset(ts->tx_buf, 0, transfer.len);
	ts->tx_buf[0] = address & 0x7f;
	error = spi_sync_transfer(ts->spi, &transfer, 1);
	if (error)
		return error;
	/* One address byte and one dummy byte precede the response. */
	memcpy(data, ts->rx_buf + 2, size);

	return 0;
}

static int nt36672c_read_event_buf(struct nt36672c_ts *ts, u8 *data, size_t size)
{
	struct spi_transfer transfer = {
		.tx_buf = ts->tx_buf,
		.rx_buf = ts->rx_buf,
		.len = size + 2,
	};
	int error;

	if (size > ts->read_size)
		return -EINVAL;
	memset(ts->tx_buf, 0, transfer.len);
	ts->tx_buf[0] = NT36672C_EVENT_BUF & 0x7f;
	error = spi_sync_transfer(ts->spi, &transfer, 1);
	if (error)
		return error;
	/* One address byte and one dummy byte precede the response. */
	memcpy(data, ts->rx_buf + 2, size);

	return 0;
}

static int nt36672c_bootloader_reset(struct nt36672c_ts *ts)
{
	int error;

	error = nt36672c_write_u8(ts, NT36672C_SW_RESET, 0x69);
	if (error)
		return error;
	usleep_range(5000, 6000);

	return 0;
}

static int nt36672c_identify(struct nt36672c_ts *ts)
{
	u8 id[6];
	int error, i;

	for (i = 0; i < 5; i++) {
		error = nt36672c_bootloader_reset(ts);
		if (error)
			return error;
		error = nt36672c_read(ts, NT36672C_CHIP_ID, id, sizeof(id));
		if (error)
			return error;
		if (id[0] == 0x0c && id[3] == 0x72 && id[4] == 0x66 && id[5] == 0x03)
			return 0;
		usleep_range(10000, 11000);
	}

	dev_err(&ts->spi->dev, "Unsupported chip ID: %*ph\n", (int)sizeof(id), id);
	return -ENODEV;
}

static int nt36672c_set_crc_bank(struct nt36672c_ts *ts, unsigned int bank)
{
	const struct nt36672c_partition *part = &ts->layout.parts[bank];
	u8 data[4];
	int error;

	put_unaligned_le32(part->sram_addr, data);
	error = nt36672c_write(ts, bank ? NT36672C_DLM_DEST : NT36672C_ILM_DEST,
				data, 3);
	if (error)
		return error;
	put_unaligned_le32(part->size, data);
	error = nt36672c_write(ts, bank ? NT36672C_DLM_LENGTH : NT36672C_ILM_LENGTH,
				data, 3);
	if (error)
		return error;
	put_unaligned_le32(part->crc, data);
	return nt36672c_write(ts, bank ? NT36672C_DLM_GOLDEN_CRC : NT36672C_ILM_GOLDEN_CRC,
				data, 4);
}

static int nt36672c_check_boot(struct nt36672c_ts *ts)
{
	u8 data[16];
	u8 reset_state = 0;
	u8 crc_status = 0;
	int error, i;

	for (i = 0; i < 100; i++) {
		usleep_range(10000, 11000);
		error = nt36672c_read(ts, NT36672C_RESET_STATE, data, 1);
		if (error)
			return error;
		reset_state = data[0];
		if (reset_state >= 0xa0 && reset_state <= 0xaf)
			break;
	}
	if (i == 100) {
		u32 ilm_crc = 0, dlm_crc = 0;

		if (!nt36672c_read(ts, NT36672C_CRC_STATUS, data, 1))
			crc_status = data[0];
		if (!nt36672c_read(ts, NT36672C_ILM_RESULT_CRC, data, 4))
			ilm_crc = get_unaligned_le32(data);
		if (!nt36672c_read(ts, NT36672C_DLM_RESULT_CRC, data, 4))
			dlm_crc = get_unaligned_le32(data);
		dev_err(&ts->spi->dev,
			"Boot timeout: reset_state=0x%02x crc_status=0x%02x ilm=0x%08x(exp 0x%08x) dlm=0x%08x(exp 0x%08x)\n",
			reset_state, crc_status, ilm_crc, ts->layout.parts[0].crc,
			dlm_crc, ts->layout.parts[1].crc);
		return -ETIMEDOUT;
	}

	error = nt36672c_read(ts, NT36672C_CRC_STATUS, data, 1);
	if (error)
		return error;
	crc_status = data[0];
	if (crc_status & 3) {
		dev_err(&ts->spi->dev, "CRC error status: 0x%02x\n", crc_status);
		return -EBADMSG;
	}
	if (crc_status & BIT(2)) {
		for (i = 0; i < 2; i++) {
			u32 crc;

			error = nt36672c_read(ts, i ? NT36672C_DLM_RESULT_CRC : NT36672C_ILM_RESULT_CRC,
						data, 4);
			if (error)
				return error;
			crc = get_unaligned_le32(data);
			if (crc != ts->layout.parts[i].crc) {
				dev_err(&ts->spi->dev, "%s CRC mismatch: 0x%08x (exp 0x%08x)\n",
					i ? "DLM" : "ILM", crc, ts->layout.parts[i].crc);
				return -EBADMSG;
			}
		}
	}

	for (i = 0; i < 10; i++) {
		error = nt36672c_read(ts, NT36672C_FW_INFO, data, sizeof(data));
		if (error)
			return error;
		if (data[0] + data[1] == 0xff)
			break;
		usleep_range(10000, 11000);
	}
	if (i == 10) {
		dev_err(&ts->spi->dev,
			"FW version mismatch: reset_state=0x%02x crc_status=0x%02x info=0x%02x/0x%02x (exp 0x%02x)\n",
			reset_state, crc_status, data[0], data[1], ts->layout.version);
		return -EBADMSG;
	}

	dev_info(&ts->spi->dev,
		 "NT36672C ready: fw_ver=0x%02x reset_state=0x%02x crc_status=0x%02x\n",
		 data[0], reset_state, crc_status);

	/* Lock the SPI page back to EVENT_BUF and drain any stale post-boot event. */
	error = nt36672c_set_page(ts, NT36672C_EVENT_BUF);
	if (error)
		return error;
	{
		u8 dummy[NT36672C_POINT_DATA_LEN];

		error = nt36672c_read_event_buf(ts, dummy, sizeof(dummy));
		if (error)
			return error;
	}

	return 0;
}

static int nt36672c_upload_once(struct nt36672c_ts *ts)
{
	u8 value;
	unsigned int i;
	int error;

	error = nt36672c_bootloader_reset(ts);
	if (error)
		return error;
	for (i = 0; i < ts->layout.count; i++) {
		const struct nt36672c_partition *part = &ts->layout.parts[i];

		if (!part->size)
			continue;
		error = nt36672c_write(ts, part->sram_addr,
					ts->firmware->data + part->bin_addr, part->size + 1);
		if (error)
			return error;
	}
	for (i = 0; i < 2; i++) {
		error = nt36672c_set_crc_bank(ts, i);
		if (error)
			return error;
	}
	error = nt36672c_read(ts, NT36672C_CRC_ENABLE, &value, 1);
	if (error)
		return error;
	error = nt36672c_write_u8(ts, NT36672C_CRC_ENABLE, value | BIT(7));
	if (error)
		return error;
	error = nt36672c_write_u8(ts, NT36672C_RESET_STATE, 0);
	if (error)
		return error;
	error = nt36672c_write_u8(ts, NT36672C_HOST_CMD, 0xae);
	if (error)
		return error;
	error = nt36672c_write_u8(ts, NT36672C_BOOT_READY, 1);
	if (error)
		return error;
	usleep_range(5000, 6000);

	return nt36672c_check_boot(ts);
}

static int nt36672c_upload(struct nt36672c_ts *ts)
{
	int error, i;

	for (i = 0; i < 3; i++) {
		error = nt36672c_upload_once(ts);
		if (!error)
			return 0;
	}

	return error;
}

static void nt36672c_report_frame(struct nt36672c_ts *ts,
				 const struct nt36672c_frame *frame)
{
	unsigned int i;

	for (i = 0; i < NT36672C_MAX_TOUCHES; i++) {
		const struct nt36672c_point *point = &frame->points[i];

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, point->active);
		if (!point->active)
			continue;
		touchscreen_report_pos(ts->input, &ts->prop, point->x, point->y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, point->width);
		input_report_abs(ts->input, ABS_MT_PRESSURE, point->pressure);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void nt36672c_release_touches(struct nt36672c_ts *ts)
{
	struct nt36672c_frame empty = {};

	nt36672c_report_frame(ts, &empty);
}

static irqreturn_t nt36672c_irq(int irq, void *data)
{
	struct nt36672c_ts *ts = data;
	struct nt36672c_frame frame;
	u8 packet[NT36672C_POINT_DATA_LEN];
	int error;

	error = nt36672c_read_event_buf(ts, packet, sizeof(packet));
	if (!error)
		error = nt36672c_decode_frame(packet, NT36672C_FRAME_SIZE,
					     ts->prop.max_x, ts->prop.max_y, &frame);
	if (!error) {
		ts->recovery_count = 0;
		ts->bad_pkt_count = 0;
		nt36672c_report_frame(ts, &frame);
		return IRQ_HANDLED;
	}

	if (error == -EHOSTDOWN) {
		ts->bad_pkt_count = 0;
		nt36672c_release_touches(ts);
		/* Bound reload attempts if the controller keeps returning a reset pattern. */
		if (++ts->recovery_count == 4) {
			error = nt36672c_upload(ts);
			if (error)
				dev_err(&ts->spi->dev, "Firmware recovery failed: %d\n", error);
		}
		if (ts->recovery_count > 4)
			ts->recovery_count = 5;
	} else {
		ts->recovery_count = 0;
		dev_err_ratelimited(&ts->spi->dev, "Touch packet failed: %d\n", error);
		if (error == -EBADMSG && ++ts->bad_pkt_count == 4) {
			if (nt36672c_set_page(ts, NT36672C_EVENT_BUF))
				dev_warn_ratelimited(&ts->spi->dev, "Failed to re-sync EVENT_BUF page\n");
		} else if (ts->bad_pkt_count > 4) {
			ts->bad_pkt_count = 5;
		}
	}

	return IRQ_HANDLED;
}

static int nt36672c_start(struct nt36672c_ts *ts)
{
	int error;

	if (ts->running)
		return 0;
	/* The stock active state releases TP_RST before the SPI engineering reset. */
	error = gpiod_direction_output(ts->reset, 0);
	if (error)
		return error;
	error = regulator_bulk_enable(ts->num_supplies, ts->supplies);
	if (error) {
		gpiod_set_value_cansleep(ts->reset, 1);
		return error;
	}
	usleep_range(5000, 6000);
	error = nt36672c_write_u8(ts, NT36672C_ENG_RESET, 0x5a);
	if (error)
		goto power_off;
	usleep_range(1000, 2000);
	usleep_range(5000, 6000);
	error = nt36672c_identify(ts);
	if (error)
		goto power_off;
	error = nt36672c_upload(ts);
	if (error)
		goto power_off;

	ts->recovery_count = 0;
	ts->bad_pkt_count = 0;
	ts->running = true;
	enable_irq(ts->spi->irq);
	return 0;

power_off:
	gpiod_set_value_cansleep(ts->reset, 1);
	regulator_bulk_disable(ts->num_supplies, ts->supplies);
	return error;
}

static void nt36672c_stop(struct nt36672c_ts *ts)
{
	int error;

	if (!ts->running)
		return;
	disable_irq(ts->spi->irq);
	ts->running = false;
	error = nt36672c_write_u8(ts, NT36672C_HOST_CMD, 0x11);
	if (error)
		dev_warn(&ts->spi->dev, "Sleep command failed: %d\n", error);
	gpiod_set_value_cansleep(ts->reset, 1);
	regulator_bulk_disable(ts->num_supplies, ts->supplies);
	nt36672c_release_touches(ts);
}

static int nt36672c_open(struct input_dev *input)
{
	struct nt36672c_ts *ts = input_get_drvdata(input);
	int error = 0;

	ts->opened = true;
	if (ts->panel_prepared && !ts->suspended)
		error = nt36672c_start(ts);
	if (error)
		ts->opened = false;
	return error;
}

static void nt36672c_close(struct input_dev *input)
{
	struct nt36672c_ts *ts = input_get_drvdata(input);

	ts->opened = false;
	nt36672c_stop(ts);
}

static int nt36672c_panel_prepared(struct drm_panel_follower *follower)
{
	struct nt36672c_ts *ts = container_of(follower, struct nt36672c_ts, follower);

	guard(mutex)(&ts->input->mutex);
	ts->panel_prepared = true;
	if (ts->opened && !ts->suspended)
		return nt36672c_start(ts);
	return 0;
}

static int nt36672c_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct nt36672c_ts *ts = container_of(follower, struct nt36672c_ts, follower);

	guard(mutex)(&ts->input->mutex);
	ts->panel_prepared = false;
	nt36672c_stop(ts);
	return 0;
}

static const struct drm_panel_follower_funcs nt36672c_panel_funcs = {
	.panel_prepared = nt36672c_panel_prepared,
	.panel_unpreparing = nt36672c_panel_unpreparing,
};

static int nt36672c_suspend(struct device *dev)
{
	struct nt36672c_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);
	ts->suspended = true;
	nt36672c_stop(ts);
	return 0;
}

static int nt36672c_resume(struct device *dev)
{
	struct nt36672c_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);
	ts->suspended = false;
	if (ts->opened && ts->panel_prepared)
		return nt36672c_start(ts);
	return 0;
}

static void nt36672c_shutdown(struct spi_device *spi)
{
	struct nt36672c_ts *ts = spi_get_drvdata(spi);

	guard(mutex)(&ts->input->mutex);
	ts->suspended = true;
	nt36672c_stop(ts);
}

static DEFINE_SIMPLE_DEV_PM_OPS(nt36672c_pm_ops, nt36672c_suspend, nt36672c_resume);

static void nt36672c_release_firmware(void *firmware)
{
	release_firmware(firmware);
}

static int nt36672c_probe(struct spi_device *spi)
{
	static const char * const supply_names[] = { "vcc", "iovcc" };
	struct device *dev = &spi->dev;
	struct nt36672c_ts *ts;
	struct input_dev *input;
	const char *firmware_name;
	size_t max_transfer;
	u32 size_x, size_y;
	unsigned int i;
	int error;

	if (spi->irq <= 0 || !spi->max_speed_hz ||
	    spi->max_speed_hz > NT36672C_MAX_SPEED_HZ ||
	    spi->mode != SPI_MODE_0)
		return -EINVAL;
	if (spi->controller->flags & SPI_CONTROLLER_HALF_DUPLEX)
		return -EOPNOTSUPP;
	if (!drm_is_panel_follower(dev))
		return dev_err_probe(dev, -EINVAL, "A panel reference is required\n");
	if (device_property_read_u32(dev, "touchscreen-size-x", &size_x) ||
	    device_property_read_u32(dev, "touchscreen-size-y", &size_y) ||
	    !size_x || size_x > 4096 || !size_y || size_y > 4096)
		return -EINVAL;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	spi_set_drvdata(spi, ts);

	error = device_property_read_string(dev, "firmware-name", &firmware_name);
	if (error)
		return dev_err_probe(dev, error, "Missing firmware-name\n");
	error = request_firmware(&ts->firmware, firmware_name, dev);
	if (error)
		return dev_err_probe(dev, error, "Cannot load %s\n", firmware_name);
	error = devm_add_action_or_reset(dev, nt36672c_release_firmware,
					(void *)ts->firmware);
	if (error)
		return error;
	error = nt36672c_parse_firmware(ts->firmware->data, ts->firmware->size, &ts->layout);
	if (error)
		return dev_err_probe(dev, error, "Invalid firmware image\n");

	spi->bits_per_word = 8;
	error = spi_setup(spi);
	if (error)
		return error;
	max_transfer = min(spi_max_transfer_size(spi), spi_max_message_size(spi));
	if (max_transfer < NT36672C_POINT_DATA_LEN + 2)
		return -EOPNOTSUPP;
	ts->write_size = min_t(size_t, NT36672C_TRANSFER_SIZE, max_transfer - 1);
	ts->read_size = min_t(size_t, NT36672C_TRANSFER_SIZE, max_transfer - 2);
	ts->tx_buf = devm_kmalloc(dev, NT36672C_TRANSFER_SIZE + 2, GFP_KERNEL | GFP_DMA);
	ts->rx_buf = devm_kmalloc(dev, NT36672C_TRANSFER_SIZE + 2, GFP_KERNEL | GFP_DMA);
	if (!ts->tx_buf || !ts->rx_buf)
		return -ENOMEM;

	/* Unspecified rails are externally managed, never replaced by dummy regulators. */
	for (i = 0; i < ARRAY_SIZE(supply_names); i++) {
		struct regulator *supply = devm_regulator_get_optional(dev, supply_names[i]);

		if (IS_ERR(supply)) {
			if (PTR_ERR(supply) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(supply), "Cannot get %s supply\n",
					     supply_names[i]);
		}
		ts->supplies[ts->num_supplies].supply = supply_names[i];
		ts->supplies[ts->num_supplies++].consumer = supply;
	}
	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "Cannot get reset GPIO\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;
	input->name = "Novatek NT36672C touchscreen";
	input->id.bustype = BUS_SPI;
	input->open = nt36672c_open;
	input->close = nt36672c_close;
	input_set_drvdata(input, ts);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, size_x - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, size_y - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 1000, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);
	error = input_mt_init_slots(input, NT36672C_MAX_TOUCHES, INPUT_MT_DIRECT);
	if (error)
		return error;
	error = devm_request_threaded_irq(dev, spi->irq, NULL, nt36672c_irq,
					  IRQF_ONESHOT | IRQF_NO_AUTOEN, dev_name(dev), ts);
	if (error)
		return dev_err_probe(dev, error, "Cannot request IRQ\n");
	error = input_register_device(input);
	if (error)
		return error;

	ts->follower.funcs = &nt36672c_panel_funcs;
	return devm_drm_panel_add_follower(dev, &ts->follower);
}

static const struct of_device_id nt36672c_of_match[] = {
	{ .compatible = "novatek,nt36672c-ts" },
	{ }
};
MODULE_DEVICE_TABLE(of, nt36672c_of_match);

static const struct spi_device_id nt36672c_ids[] = {
	{ "nt36672c-ts" },
	{ }
};
MODULE_DEVICE_TABLE(spi, nt36672c_ids);

static struct spi_driver nt36672c_driver = {
	.driver = {
		.name = "novatek-nt36672c-spi",
		.of_match_table = nt36672c_of_match,
		.pm = pm_sleep_ptr(&nt36672c_pm_ops),
	},
	.probe = nt36672c_probe,
	.shutdown = nt36672c_shutdown,
	.id_table = nt36672c_ids,
};
module_spi_driver(nt36672c_driver);

MODULE_DESCRIPTION("Novatek NT36672C SPI no-flash touchscreen driver");
MODULE_AUTHOR("Osilvfe <osilvfe@gmail.com>");
MODULE_LICENSE("GPL");

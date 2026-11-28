// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synaptics / OmniVision TouchComm (TCM v1) SPI touchscreen driver for
 * flashless TDDI controllers such as the TD4375.
 *
 * These controllers have no flash: after every power-on they come up in
 * the ROM bootloader and the host has to download the touch firmware
 * ("host download", HDL) before any touch report is produced.
 *
 * The protocol and the zeroflash image format follow the GPL-2.0 Synaptics
 * TCM reference driver as shipped by Samsung (drivers/input/touchscreen/ovt/
 * in the SM-A236 kernel). Firmware update, production test, gestures and
 * Samsung specific features are intentionally left out.
 */

#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define TCM_MARKER			0xa5
#define TCM_PADDING			0x5a
#define TCM_HEADER_SIZE			4
#define TCM_MIN_READ_LEN		9
#define TCM_MAX_READ_LEN		4096
#define TCM_WR_CHUNK_MAX		512

/* Commands */
#define TCM_CMD_CONTINUE_WRITE		0x01
#define TCM_CMD_IDENTIFY		0x02
#define TCM_CMD_RESET			0x04
#define TCM_CMD_RUN_APP_FW		0x14
#define TCM_CMD_RUN_BL_FW		0x1f
#define TCM_CMD_GET_APP_INFO		0x20
#define TCM_CMD_GET_TOUCH_REPORT_CFG	0x25
#define TCM_CMD_DOWNLOAD_CONFIG		0x30
#define TCM_CMD_ENTER_PROD_TEST		0x31
#define TCM_CMD_ROMBOOT_RUN_BL_FW	0x42
#define TCM_CMD_ROMBOOT_DOWNLOAD	0x45

/* Status codes (responses) */
#define TCM_STATUS_IDLE			0x00
#define TCM_STATUS_OK			0x01
#define TCM_STATUS_BUSY			0x02
#define TCM_STATUS_CONTINUED_READ	0x03
#define TCM_STATUS_INVALID		0xff

/* Report codes */
#define TCM_REPORT_IDENTIFY		0x10
#define TCM_REPORT_TOUCH		0x11
#define TCM_REPORT_STATUS		0x1b
#define TCM_REPORT_HDL_ROMBOOT		0xfd

/* Firmware modes in the identify packet */
#define TCM_MODE_APPLICATION		0x01
#define TCM_MODE_HOSTDOWNLOAD		0x02
#define TCM_MODE_ROMBOOTLOADER		0x04

#define TCM_APP_STATUS_OK		0x00
#define TCM_APP_STATUS_BOOTING		0x01
#define TCM_APP_STATUS_UPDATING		0x02

/* Firmware status word sent in the 0x1b report after host download */
#define TCM_FWST_NEED_DISP_CONFIG	BIT(1)
#define TCM_FWST_NEED_APP_CONFIG	BIT(2)
#define TCM_FWST_HDL_VERSION(x)		(((x) >> 3) & 0xf)

#define TCM_HDL_TOUCH_CONFIG		1
#define TCM_HDL_DISPLAY_CONFIG		2

/* Zeroflash image */
#define TCM_IMAGE_MAGIC			0x4818472b
#define TCM_AREA_MAGIC			0x7c05e516
#define TCM_ROMBOOT_RESERVED_BYTES	14

/* Touch report configuration codes */
#define TCM_TOUCH_END			0x00
#define TCM_TOUCH_FOREACH_ACTIVE_OBJECT	0x01
#define TCM_TOUCH_FOREACH_OBJECT	0x02
#define TCM_TOUCH_FOREACH_END		0x03
#define TCM_TOUCH_PAD_TO_NEXT_BYTE	0x04
#define TCM_TOUCH_OBJECT_N_INDEX	0x06
#define TCM_TOUCH_OBJECT_N_CLASS	0x07
#define TCM_TOUCH_OBJECT_N_X		0x08
#define TCM_TOUCH_OBJECT_N_Y		0x09
#define TCM_TOUCH_NUM_ACTIVE_OBJECTS	0x18

#define TCM_OBJECT_FINGER		1
#define TCM_OBJECT_GLOVED_FINGER	2

#define TCM_MAX_OBJECTS			32
#define TCM_MAX_FOREACH_LOOPS		256

#define TCM_RESPONSE_TIMEOUT_MS		1000
#define TCM_DOWNLOAD_TIMEOUT_MS		2000
#define TCM_FW_RETRIES			60

struct tcm_identify {
	u8 version;
	u8 mode;
	char part_number[16];
	__le32 build_id;
	__le16 max_write_size;
} __packed;

struct tcm_app_info {
	__le16 version;
	__le16 status;
	__le16 static_config_size;
	__le16 dynamic_config_size;
	__le16 app_config_start_write_block;
	__le16 app_config_size;
	__le16 max_touch_report_config_size;
	__le16 max_touch_report_payload_size;
	u8 customer_config_id[16];
	__le16 max_x;
	__le16 max_y;
	__le16 max_objects;
	__le16 num_of_buttons;
	__le16 num_of_image_rows;
	__le16 num_of_image_cols;
	__le16 has_hybrid_data;
	__le16 num_of_force_elecs;
} __packed;

struct tcm_area_descriptor {
	__le32 magic;
	char id[16];
	__le32 flags;
	__le32 flash_addr_words;
	__le32 length;
	__le32 checksum;
} __packed;

struct tcm_blob {
	const u8 *data;
	u32 size;
};

struct tcm_image {
	struct tcm_blob app_code;
	struct tcm_blob app_config;
	struct tcm_blob disp_config;
};

struct tcm_object {
	u8 status;
	u32 x;
	u32 y;
};

struct tcm_ts {
	struct spi_device *spi;
	struct device *dev;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset_gpio;
	const char *fw_name;
	struct work_struct init_work;
	unsigned int init_failures;
	bool shutdown;

	/* read side, only used from the IRQ thread */
	u8 *rx;
	u8 *rx_tmp;
	u8 *tx_ff;
	unsigned int rx_size;
	unsigned int read_len;

	/* one message read or one command write at a time */
	struct mutex xfer_lock;
	/* one command in flight */
	struct mutex cmd_lock;
	/* pending command state, shared between the sender and the IRQ thread */
	struct mutex state_lock;
	u8 cmd;
	bool cmd_busy;
	int cmd_err;
	u8 *cmd_resp;
	unsigned int cmd_resp_size;
	unsigned int cmd_resp_len;
	struct completion resp_done;

	struct tcm_identify id;
	struct completion id_done;
	u16 fw_status;
	struct completion status_done;
	unsigned int wr_chunk;
	bool in_init;

	/* touch report decoding, protected by report_lock */
	struct mutex report_lock;
	u8 *report_cfg;
	unsigned int report_cfg_len;
	unsigned int foreach_end;
	unsigned int max_objects;
	struct tcm_object *objs;
	u16 max_x;
	u16 max_y;
};

static int tcm_grow_rx(struct tcm_ts *ts, unsigned int size)
{
	u8 *rx, *tmp, *ff;

	if (size <= ts->rx_size)
		return 0;

	size = roundup_pow_of_two(size);
	rx = krealloc(ts->rx, size, GFP_KERNEL);
	if (!rx)
		return -ENOMEM;
	ts->rx = rx;

	tmp = krealloc(ts->rx_tmp, size, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	ts->rx_tmp = tmp;

	ff = krealloc(ts->tx_ff, size, GFP_KERNEL);
	if (!ff)
		return -ENOMEM;
	memset(ff, 0xff, size);
	ts->tx_ff = ff;

	ts->rx_size = size;
	return 0;
}

static int tcm_spi_read(struct tcm_ts *ts, u8 *buf, unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx_ff,
		.rx_buf = buf,
		.len = len,
	};

	return spi_sync_transfer(ts->spi, &xfer, 1);
}

/*
 * Write a buffer of any length as one SPI message (CS held throughout).
 * GPI DMA (QUP in GSI mode) takes a single scatterlist entry per transfer, so
 * long buffers (the >100k ROMBOOT download, possibly vmalloc'ed) are split
 * into transfers that never cross a page boundary.
 */
static int tcm_spi_write(struct tcm_ts *ts, const u8 *buf, unsigned int len)
{
	struct spi_transfer *xfers;
	struct spi_message msg;
	unsigned int i, n, nr = 0, off = 0;
	int ret;

	/* physically contiguous: one transfer, one DMA segment */
	if (!is_vmalloc_addr(buf) || len <= PAGE_SIZE - offset_in_page(buf))
		return spi_write(ts->spi, buf, len);

	nr = DIV_ROUND_UP(offset_in_page(buf) + len, PAGE_SIZE);
	xfers = kcalloc(nr, sizeof(*xfers), GFP_KERNEL);
	if (!xfers)
		return -ENOMEM;

	spi_message_init(&msg);
	for (i = 0; off < len; i++) {
		n = min_t(unsigned int, len - off,
			  PAGE_SIZE - offset_in_page(buf + off));
		xfers[i].tx_buf = buf + off;
		xfers[i].len = n;
		spi_message_add_tail(&xfers[i], &msg);
		off += n;
	}

	ret = spi_sync(ts->spi, &msg);
	kfree(xfers);
	return ret;
}

static bool tcm_cmd_completed_by_identify(u8 cmd)
{
	switch (cmd) {
	case TCM_CMD_IDENTIFY:
	case TCM_CMD_RESET:
	case TCM_CMD_RUN_APP_FW:
	case TCM_CMD_RUN_BL_FW:
	case TCM_CMD_ENTER_PROD_TEST:
	case TCM_CMD_ROMBOOT_RUN_BL_FW:
		return true;
	default:
		return false;
	}
}

static void tcm_complete_cmd(struct tcm_ts *ts, int err, const u8 *payload,
			     unsigned int len)
{
	if (!ts->cmd_busy)
		return;

	if (ts->cmd_resp && payload)
		memcpy(ts->cmd_resp, payload, min(len, ts->cmd_resp_size));
	ts->cmd_resp_len = payload ? len : 0;
	ts->cmd_err = err;
	ts->cmd_busy = false;
	complete(&ts->resp_done);
}

static void tcm_handle_identify(struct tcm_ts *ts, const u8 *payload,
				unsigned int len)
{
	unsigned int max_write;
	bool requeue;

	memset(&ts->id, 0, sizeof(ts->id));
	memcpy(&ts->id, payload, min_t(unsigned int, len, sizeof(ts->id)));

	max_write = le16_to_cpu(ts->id.max_write_size);
	ts->wr_chunk = max_write ? min(max_write, TCM_WR_CHUNK_MAX) : 0;

	dev_info(ts->dev, "identify report: mode 0x%02x, part %.16s, build %u\n",
		 ts->id.mode, ts->id.part_number,
		 le32_to_cpu(ts->id.build_id));

	mutex_lock(&ts->state_lock);
	if (ts->cmd_busy) {
		if (tcm_cmd_completed_by_identify(ts->cmd)) {
			tcm_complete_cmd(ts, 0, payload, len);
		} else {
			dev_warn(ts->dev, "device reset during command 0x%02x\n",
				 ts->cmd);
			tcm_complete_cmd(ts, -EIO, NULL, 0);
		}
	}
	complete(&ts->id_done);
	requeue = !ts->in_init && ts->init_failures < 5;
	mutex_unlock(&ts->state_lock);

	/* Spontaneous identify: the controller was reset, bring it up again */
	if (requeue && !ts->shutdown)
		queue_work(system_long_wq, &ts->init_work);
}

static int tcm_get_bits(const u8 *rep, unsigned int rep_len,
			unsigned int offset, unsigned int bits, u32 *out)
{
	unsigned int bit_off, byte_off, remaining, avail, n;
	u32 val = 0;
	u8 b;

	if (!bits || bits > 32)
		return -EINVAL;

	if (offset + bits > rep_len * 8) {
		*out = 0;
		return 0;
	}

	bit_off = offset % 8;
	byte_off = offset / 8;
	remaining = bits;

	while (remaining) {
		b = rep[byte_off] >> bit_off;
		avail = 8 - bit_off;
		n = min(avail, remaining);
		b &= 0xff >> (8 - n);
		val |= (u32)b << (bits - remaining);
		bit_off = 0;
		byte_off++;
		remaining -= n;
	}

	*out = val;
	return 0;
}

/* Walk the controller's touch report config to decode one touch report */
static int tcm_parse_touch(struct tcm_ts *ts, const u8 *rep, unsigned int len)
{
	const u8 *cfg = ts->report_cfg;
	unsigned int cfg_len = ts->report_cfg_len;
	unsigned int idx = 0, next = 0, offset = 0, loops = 0;
	unsigned int objects = 0, active = 0;
	bool active_only = false, have_count = false;
	u32 obj = 0, data;
	u8 code, bits;
	int ret;

	memset(ts->objs, 0, sizeof(*ts->objs) * ts->max_objects);

	while (idx < cfg_len) {
		code = cfg[idx++];

		switch (code) {
		case TCM_TOUCH_END:
			return 0;
		case TCM_TOUCH_FOREACH_ACTIVE_OBJECT:
		case TCM_TOUCH_FOREACH_OBJECT:
			obj = 0;
			next = idx;
			active_only = code == TCM_TOUCH_FOREACH_ACTIVE_OBJECT;
			continue;
		case TCM_TOUCH_FOREACH_END:
			if (++loops > TCM_MAX_FOREACH_LOOPS)
				return 0;
			if (active_only) {
				if (have_count) {
					if (++objects < active)
						idx = next;
				} else if (offset < len * 8) {
					idx = next;
				}
			} else if (++obj < ts->max_objects) {
				idx = next;
			}
			continue;
		case TCM_TOUCH_PAD_TO_NEXT_BYTE:
			offset = round_up(offset, 8);
			continue;
		}

		/* every other code is followed by its field width in bits */
		if (idx >= cfg_len)
			return 0;
		bits = cfg[idx++];

		switch (code) {
		case TCM_TOUCH_OBJECT_N_INDEX:
			ret = tcm_get_bits(rep, len, offset, bits, &obj);
			break;
		case TCM_TOUCH_OBJECT_N_CLASS:
			ret = tcm_get_bits(rep, len, offset, bits, &data);
			if (!ret && obj < ts->max_objects)
				ts->objs[obj].status = data;
			break;
		case TCM_TOUCH_OBJECT_N_X:
			ret = tcm_get_bits(rep, len, offset, bits, &data);
			if (!ret && obj < ts->max_objects)
				ts->objs[obj].x = data;
			break;
		case TCM_TOUCH_OBJECT_N_Y:
			ret = tcm_get_bits(rep, len, offset, bits, &data);
			if (!ret && obj < ts->max_objects)
				ts->objs[obj].y = data;
			break;
		case TCM_TOUCH_NUM_ACTIVE_OBJECTS:
			ret = tcm_get_bits(rep, len, offset, bits, &data);
			if (ret)
				break;
			active = data;
			have_count = true;
			if (!active) {
				if (!ts->foreach_end)
					return 0;
				/* skip the per-object block entirely */
				offset += bits;
				idx = ts->foreach_end;
				continue;
			}
			break;
		default:
			ret = 0;
			break;
		}
		if (ret)
			return ret;

		offset += bits;
	}

	return 0;
}

static void tcm_report_touch(struct tcm_ts *ts, const u8 *rep, unsigned int len)
{
	struct tcm_object *o;
	unsigned int i;

	mutex_lock(&ts->report_lock);

	if (!ts->input || !ts->report_cfg)
		goto out;

	if (tcm_parse_touch(ts, rep, len)) {
		dev_err_ratelimited(ts->dev, "failed to parse touch report\n");
		goto out;
	}

	for (i = 0; i < ts->max_objects; i++) {
		o = &ts->objs[i];
		if (o->status != TCM_OBJECT_FINGER &&
		    o->status != TCM_OBJECT_GLOVED_FINGER)
			continue;

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, o->x, o->y, true);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
out:
	mutex_unlock(&ts->report_lock);
}

static void tcm_dispatch(struct tcm_ts *ts, u8 code, const u8 *payload,
			 unsigned int len)
{
	bool requeue;

	if (code < TCM_REPORT_IDENTIFY || code == TCM_STATUS_INVALID) {
		/* response to the pending command */
		mutex_lock(&ts->state_lock);
		if (ts->cmd_busy) {
			if (code != TCM_STATUS_OK)
				dev_err(ts->dev, "command 0x%02x failed: status 0x%02x\n",
					ts->cmd, code);
			tcm_complete_cmd(ts, code == TCM_STATUS_OK ? 0 : -EIO,
					 payload, len);
		}
		mutex_unlock(&ts->state_lock);
		return;
	}

	switch (code) {
	case TCM_REPORT_IDENTIFY:
		tcm_handle_identify(ts, payload, len);
		break;
	case TCM_REPORT_TOUCH:
		tcm_report_touch(ts, payload, len);
		break;
	case TCM_REPORT_STATUS:
		if (len >= 2)
			ts->fw_status = get_unaligned_le16(payload);
		dev_dbg(ts->dev, "firmware status 0x%04x\n", ts->fw_status);
		complete(&ts->status_done);
		break;
	case TCM_REPORT_HDL_ROMBOOT:
		mutex_lock(&ts->state_lock);
		requeue = !ts->in_init && ts->init_failures < 5;
		mutex_unlock(&ts->state_lock);
		if (requeue && !ts->shutdown)
			queue_work(system_long_wq, &ts->init_work);
		break;
	default:
		dev_dbg(ts->dev, "unhandled report 0x%02x (%u bytes)\n", code, len);
		break;
	}
}

static int tcm_read_message(struct tcm_ts *ts)
{
	unsigned int len, total, rem;
	bool retry = true;
	u16 plen;
	u8 code;
	int ret;

	mutex_lock(&ts->xfer_lock);

again:
	len = ts->read_len;
	ret = tcm_spi_read(ts, ts->rx, len);
	if (ret)
		goto out;

	if (ts->rx[0] != TCM_MARKER) {
		if (retry) {
			retry = false;
			usleep_range(5000, 10000);
			goto again;
		}
		dev_err_ratelimited(ts->dev, "bad message marker 0x%02x\n",
				    ts->rx[0]);
		ret = -ENXIO;
		goto out;
	}

	code = ts->rx[1];
	plen = get_unaligned_le16(&ts->rx[2]);

	switch (code) {
	case TCM_STATUS_IDLE:
	case TCM_STATUS_BUSY:
	case TCM_STATUS_CONTINUED_READ:
		goto out;
	case TCM_STATUS_INVALID:
		if (retry) {
			retry = false;
			usleep_range(5000, 10000);
			goto again;
		}
		plen = 0;
		break;
	}

	total = TCM_HEADER_SIZE + plen + 1;
	ret = tcm_grow_rx(ts, total + 2);
	if (ret)
		goto out;

	if (total == len + 1) {
		ts->rx[total - 1] = TCM_PADDING;
	} else if (total > len) {
		/* the rest of the message comes with an [a5 03] header */
		rem = total - len;
		ret = tcm_spi_read(ts, ts->rx_tmp, rem + 2);
		if (ret)
			goto out;
		if (ts->rx_tmp[0] != TCM_MARKER ||
		    ts->rx_tmp[1] != TCM_STATUS_CONTINUED_READ) {
			dev_err(ts->dev, "bad continued read header %02x %02x\n",
				ts->rx_tmp[0], ts->rx_tmp[1]);
			ret = -EIO;
			goto out;
		}
		memcpy(&ts->rx[len], &ts->rx_tmp[2], rem);
	}

	if (ts->rx[total - 1] != TCM_PADDING) {
		dev_err(ts->dev, "bad message padding 0x%02x\n",
			ts->rx[total - 1]);
		ret = -EIO;
		goto out;
	}

	/* predictive reading: the next message is likely the same size */
	ts->read_len = clamp(total, TCM_MIN_READ_LEN, TCM_MAX_READ_LEN);

	tcm_dispatch(ts, code, &ts->rx[TCM_HEADER_SIZE], plen);
out:
	mutex_unlock(&ts->xfer_lock);
	return ret;
}

static irqreturn_t tcm_irq(int irq, void *dev_id)
{
	struct tcm_ts *ts = dev_id;

	tcm_read_message(ts);

	return IRQ_HANDLED;
}

static int tcm_command(struct tcm_ts *ts, u8 cmd, const u8 *payload,
		       unsigned int len, u8 *resp, unsigned int resp_size,
		       unsigned int *resp_len, unsigned int timeout_ms,
		       bool single_chunk)
{
	unsigned int total = len + 2, chunk, done = 0, n;
	u8 *wbuf;
	int ret;

	if (ts->shutdown)
		return -ESHUTDOWN;

	mutex_lock(&ts->cmd_lock);

	chunk = (single_chunk || !ts->wr_chunk) ? total : ts->wr_chunk - 1;
	wbuf = kmalloc(min(chunk, total) + 1, GFP_KERNEL);
	if (!wbuf) {
		ret = -ENOMEM;
		goto out_unlock;
	}

	mutex_lock(&ts->state_lock);
	ts->cmd = cmd;
	ts->cmd_busy = true;
	ts->cmd_err = -ETIMEDOUT;
	ts->cmd_resp = resp;
	ts->cmd_resp_size = resp ? resp_size : 0;
	ts->cmd_resp_len = 0;
	reinit_completion(&ts->resp_done);
	mutex_unlock(&ts->state_lock);

	dev_dbg(ts->dev, "command 0x%02x, %u bytes\n", cmd, len);

	mutex_lock(&ts->xfer_lock);
	while (done < total) {
		n = min(chunk, total - done);
		if (!done) {
			/*
			 * [cmd] [len lo] [len hi] [payload ...]; the ROMBOOT
			 * download is longer than 64k, its length field is
			 * truncated like the vendor driver does and bits 23:16
			 * of the code size are in the first payload byte.
			 */
			wbuf[0] = cmd;
			put_unaligned_le16(len, &wbuf[1]);
			if (n > 2)
				memcpy(&wbuf[3], payload, n - 2);
		} else {
			wbuf[0] = TCM_CMD_CONTINUE_WRITE;
			memcpy(&wbuf[1], &payload[done - 2], n);
		}

		ret = tcm_spi_write(ts, wbuf, n + 1);
		if (ret)
			break;

		done += n;
		if (done < total)
			usleep_range(500, 1000);
	}
	mutex_unlock(&ts->xfer_lock);
	kfree(wbuf);

	if (!ret && !wait_for_completion_timeout(&ts->resp_done,
						 msecs_to_jiffies(timeout_ms))) {
		u8 dbg[16];

		dev_err(ts->dev, "timed out waiting for response to 0x%02x\n",
			cmd);
		ret = -ETIMEDOUT;
		mutex_lock(&ts->xfer_lock);
		if (!tcm_spi_read(ts, dbg, sizeof(dbg)))
			dev_info(ts->dev, "raw after timeout: %16ph\n", dbg);
		mutex_unlock(&ts->xfer_lock);
	}

	mutex_lock(&ts->state_lock);
	if (!ret)
		ret = ts->cmd_err;
	if (resp_len)
		*resp_len = ts->cmd_resp_len;
	ts->cmd_busy = false;
	ts->cmd_resp = NULL;
	mutex_unlock(&ts->state_lock);

out_unlock:
	mutex_unlock(&ts->cmd_lock);
	return ret;
}

static int tcm_identify(struct tcm_ts *ts)
{
	struct tcm_identify id;
	unsigned int len, max_write;
	int ret;

	ret = tcm_command(ts, TCM_CMD_IDENTIFY, NULL, 0, (u8 *)&id, sizeof(id),
			  &len, TCM_RESPONSE_TIMEOUT_MS, false);
	if (ret)
		return ret;

	/* the response payload has the same layout as an identify report */
	if (len >= 2) {
		memset(&ts->id, 0, sizeof(ts->id));
		memcpy(&ts->id, &id, min_t(unsigned int, len, sizeof(id)));
		max_write = le16_to_cpu(ts->id.max_write_size);
		ts->wr_chunk = max_write ? min(max_write, TCM_WR_CHUNK_MAX) : 0;
	}

	dev_dbg(ts->dev, "identify: mode 0x%02x\n", ts->id.mode);
	return 0;
}

static int tcm_reset(struct tcm_ts *ts)
{
	int ret;

	reinit_completion(&ts->id_done);

	if (ts->reset_gpio) {
		gpiod_set_value_cansleep(ts->reset_gpio, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(ts->reset_gpio, 0);
	} else {
		/* completed by the identify report sent after the reset */
		ret = tcm_command(ts, TCM_CMD_RESET, NULL, 0, NULL, 0, NULL,
				  TCM_RESPONSE_TIMEOUT_MS, false);
		if (!ret)
			return 0;
	}

	if (!wait_for_completion_timeout(&ts->id_done, msecs_to_jiffies(500)))
		return -ETIMEDOUT;

	return 0;
}

static int tcm_parse_image(struct tcm_ts *ts, const struct firmware *fw,
			   struct tcm_image *img)
{
	const struct tcm_area_descriptor *desc;
	u32 areas, i, addr, length;
	const u8 *content;
	struct tcm_blob *blob;

	memset(img, 0, sizeof(*img));

	if (fw->size < 8 || get_unaligned_le32(fw->data) != TCM_IMAGE_MAGIC) {
		dev_err(ts->dev, "%s: bad image magic\n", ts->fw_name);
		return -EINVAL;
	}

	areas = get_unaligned_le32(fw->data + 4);
	if (areas > (fw->size - 8) / 4)
		return -EINVAL;

	for (i = 0; i < areas; i++) {
		addr = get_unaligned_le32(fw->data + 8 + i * 4);
		if (addr > fw->size || fw->size - addr < sizeof(*desc))
			return -EINVAL;

		desc = (const void *)(fw->data + addr);
		if (le32_to_cpu(desc->magic) != TCM_AREA_MAGIC)
			continue;

		length = le32_to_cpu(desc->length);
		content = (const u8 *)(desc + 1);
		if (length > fw->size - addr - sizeof(*desc))
			return -EINVAL;

		if (!strncmp(desc->id, "ROMBOOT_APP_CODE", 16))
			blob = &img->app_code;
		else if (!strncmp(desc->id, "APP_CONFIG", 10))
			blob = &img->app_config;
		else if (!strncmp(desc->id, "DISPLAY", 7))
			blob = &img->disp_config;
		else
			continue;

		if (le32_to_cpu(desc->checksum) != ~crc32_le(~0, content, length)) {
			dev_err(ts->dev, "%.16s: checksum mismatch\n", desc->id);
			return -EINVAL;
		}

		blob->data = content;
		blob->size = length;
		dev_dbg(ts->dev, "%.16s: %u bytes\n", desc->id, length);
	}

	if (!img->app_code.size) {
		dev_err(ts->dev, "%s: no ROMBOOT_APP_CODE area\n", ts->fw_name);
		return -EINVAL;
	}

	return 0;
}

static int tcm_request_fw(struct tcm_ts *ts, const struct firmware **fw)
{
	int i, ret;

	/*
	 * The controller is useless without its firmware, and a built-in
	 * driver may probe before the root filesystem is mounted: keep
	 * trying for a while.
	 */
	for (i = 0; i < TCM_FW_RETRIES && !ts->shutdown; i++) {
		ret = firmware_request_nowarn(fw, ts->fw_name, ts->dev);
		if (ret != -ENOENT)
			return ret;
		msleep(1000);
	}

	dev_err(ts->dev, "firmware %s not found\n", ts->fw_name);
	return -ENOENT;
}

static int tcm_download_config(struct tcm_ts *ts, const struct tcm_blob *blob,
			       u8 type)
{
	unsigned int len = blob->size + 2;
	__le16 status;
	unsigned int rlen;
	u8 *buf;
	int ret;

	if (!blob->size) {
		dev_err(ts->dev, "config type %u requested but not in image\n",
			type);
		return -EINVAL;
	}

	/* the touch config is padded to a multiple of 8 bytes */
	if (type == TCM_HDL_TOUCH_CONFIG)
		len = 2 + round_up(blob->size, 8);

	buf = kzalloc(len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	buf[0] = TCM_FWST_HDL_VERSION(ts->fw_status) == 2 ? 2 : 1;
	buf[1] = type;
	memcpy(&buf[2], blob->data, blob->size);

	ret = tcm_command(ts, TCM_CMD_DOWNLOAD_CONFIG, buf, len, (u8 *)&status,
			  sizeof(status), &rlen, TCM_RESPONSE_TIMEOUT_MS, false);
	kfree(buf);
	if (ret)
		return ret;

	if (rlen >= 2)
		ts->fw_status = le16_to_cpu(status);
	else
		ts->fw_status = 0;

	return 0;
}

static int tcm_host_download(struct tcm_ts *ts)
{
	const struct firmware *fw;
	struct tcm_image img;
	unsigned int len, i;
	u8 *buf;
	int ret;

	ret = tcm_request_fw(ts, &fw);
	if (ret)
		return ret;

	ret = tcm_parse_image(ts, fw, &img);
	if (ret)
		goto out_release;

	dev_info(ts->dev, "downloading %s (%u bytes of firmware)\n",
		 ts->fw_name, img.app_code.size);

	/* 14 reserved bytes, byte 0 = size >> 16, then the application code */
	len = TCM_ROMBOOT_RESERVED_BYTES + img.app_code.size;
	buf = kzalloc(len, GFP_KERNEL);
	if (!buf) {
		ret = -ENOMEM;
		goto out_release;
	}
	buf[0] = img.app_code.size >> 16;
	memcpy(&buf[TCM_ROMBOOT_RESERVED_BYTES], img.app_code.data,
	       img.app_code.size);

	ret = tcm_command(ts, TCM_CMD_ROMBOOT_DOWNLOAD, buf, len, NULL, 0, NULL,
			  TCM_DOWNLOAD_TIMEOUT_MS, true);
	kfree(buf);
	if (ret) {
		dev_err(ts->dev, "ROMBOOT download failed: %d\n", ret);
		goto out_release;
	}

	/* the answer to this is an identify report from the new firmware */
	reinit_completion(&ts->status_done);
	ts->fw_status = 0;
	ret = tcm_command(ts, TCM_CMD_ROMBOOT_RUN_BL_FW, NULL, 0, NULL, 0, NULL,
			  TCM_RESPONSE_TIMEOUT_MS, false);
	if (ret) {
		dev_err(ts->dev, "failed to start downloaded firmware: %d\n", ret);
		goto out_release;
	}

	if (ts->id.mode != TCM_MODE_HOSTDOWNLOAD &&
	    ts->id.mode != TCM_MODE_APPLICATION) {
		dev_err(ts->dev, "firmware did not start (mode 0x%02x)\n",
			ts->id.mode);
		ret = -EIO;
		goto out_release;
	}

	/* the firmware then tells which configs it still needs */
	if (!wait_for_completion_timeout(&ts->status_done,
					 msecs_to_jiffies(200)))
		dev_dbg(ts->dev, "no firmware status report\n");

	for (i = 0; i < 4; i++) {
		if (ts->fw_status & TCM_FWST_NEED_APP_CONFIG)
			ret = tcm_download_config(ts, &img.app_config,
						  TCM_HDL_TOUCH_CONFIG);
		else if (ts->fw_status & TCM_FWST_NEED_DISP_CONFIG)
			ret = tcm_download_config(ts, &img.disp_config,
						  TCM_HDL_DISPLAY_CONFIG);
		else
			break;
		if (ret) {
			dev_err(ts->dev, "config download failed: %d\n", ret);
			goto out_release;
		}
	}

	dev_info(ts->dev, "host download done\n");
out_release:
	release_firmware(fw);
	return ret;
}

static int tcm_get_app_info(struct tcm_ts *ts, struct tcm_app_info *info)
{
	unsigned int len, tries = 10;
	u16 status;
	int ret;

	do {
		memset(info, 0, sizeof(*info));
		ret = tcm_command(ts, TCM_CMD_GET_APP_INFO, NULL, 0, (u8 *)info,
				  sizeof(*info), &len, TCM_RESPONSE_TIMEOUT_MS,
				  false);
		if (ret)
			return ret;

		status = le16_to_cpu(info->status);
		if (status != TCM_APP_STATUS_BOOTING &&
		    status != TCM_APP_STATUS_UPDATING)
			break;
		msleep(100);
	} while (--tries);

	if (status != TCM_APP_STATUS_OK)
		dev_warn(ts->dev, "application status 0x%02x\n", status);

	return 0;
}

static unsigned int tcm_find_foreach_end(const u8 *cfg, unsigned int len)
{
	unsigned int idx = 0;
	u8 code;

	while (idx < len) {
		code = cfg[idx++];
		switch (code) {
		case TCM_TOUCH_END:
			return 0;
		case TCM_TOUCH_FOREACH_END:
			return idx;
		case TCM_TOUCH_FOREACH_ACTIVE_OBJECT:
		case TCM_TOUCH_FOREACH_OBJECT:
		case TCM_TOUCH_PAD_TO_NEXT_BYTE:
			break;
		default:
			idx++;	/* bits */
			break;
		}
	}

	return 0;
}

static int tcm_setup_input(struct tcm_ts *ts)
{
	struct input_dev *input;
	int ret;

	input = input_allocate_device();
	if (!input)
		return -ENOMEM;

	input->name = "Synaptics TCM touchscreen";
	input->phys = "input/ts";
	input->id.bustype = BUS_SPI;
	input->dev.parent = ts->dev;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);

	ret = input_mt_init_slots(input, ts->max_objects,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		goto err_free;

	ret = input_register_device(input);
	if (ret)
		goto err_free;

	ts->input = input;
	return 0;

err_free:
	input_free_device(input);
	return ret;
}

static int tcm_bringup(struct tcm_ts *ts)
{
	struct tcm_app_info info;
	unsigned int cfg_size, len, max_objects;
	u8 *cfg;
	int ret;

	/*
	 * After power-on the controller announces itself with an identify
	 * report; if that already went by, ask for it.
	 */
	if (!wait_for_completion_timeout(&ts->id_done, msecs_to_jiffies(100))) {
		ret = tcm_identify(ts);
		if (ret) {
			dev_warn(ts->dev, "no identify response (%d), resetting\n",
				 ret);
			ret = tcm_reset(ts);
			if (ret) {
				dev_err(ts->dev, "controller not responding\n");
				return ret;
			}
		}
	}
	reinit_completion(&ts->id_done);

	switch (ts->id.mode) {
	case TCM_MODE_ROMBOOTLOADER:
		ret = tcm_host_download(ts);
		if (ret)
			return ret;
		break;
	case TCM_MODE_APPLICATION:
	case TCM_MODE_HOSTDOWNLOAD:
		break;
	default:
		dev_err(ts->dev, "unsupported firmware mode 0x%02x\n",
			ts->id.mode);
		return -ENODEV;
	}

	ret = tcm_identify(ts);
	if (ret)
		return ret;
	reinit_completion(&ts->id_done);

	ret = tcm_get_app_info(ts, &info);
	if (ret)
		return ret;

	cfg_size = le16_to_cpu(info.max_touch_report_config_size);
	if (!cfg_size || cfg_size > 1024)
		cfg_size = 1024;
	cfg = kzalloc(cfg_size, GFP_KERNEL);
	if (!cfg)
		return -ENOMEM;

	ret = tcm_command(ts, TCM_CMD_GET_TOUCH_REPORT_CFG, NULL, 0, cfg,
			  cfg_size, &len, TCM_RESPONSE_TIMEOUT_MS, false);
	if (ret) {
		kfree(cfg);
		return ret;
	}

	max_objects = clamp_t(unsigned int, le16_to_cpu(info.max_objects),
			      1, TCM_MAX_OBJECTS);

	mutex_lock(&ts->report_lock);

	if (!ts->input) {
		ts->max_x = le16_to_cpu(info.max_x);
		ts->max_y = le16_to_cpu(info.max_y);
		ts->max_objects = max_objects;
		kfree(ts->objs);
		ts->objs = kcalloc(max_objects, sizeof(*ts->objs), GFP_KERNEL);
		if (!ts->objs) {
			ret = -ENOMEM;
			goto out_unlock;
		}
		dev_info(ts->dev, "config %*phN, %ux%u, %u objects\n",
			 4, info.customer_config_id, ts->max_x, ts->max_y,
			 ts->max_objects);
	} else if (ts->max_x != le16_to_cpu(info.max_x) ||
		   ts->max_y != le16_to_cpu(info.max_y) ||
		   ts->max_objects != max_objects) {
		dev_warn(ts->dev, "touch parameters changed, keeping old ones\n");
	}

	kfree(ts->report_cfg);
	ts->report_cfg = cfg;
	ts->report_cfg_len = min(len, cfg_size);
	ts->foreach_end = tcm_find_foreach_end(cfg, ts->report_cfg_len);
	dev_dbg(ts->dev, "touch report config: %*ph\n",
		(int)min(ts->report_cfg_len, 64u), cfg);

	if (!ts->input)
		ret = tcm_setup_input(ts);

out_unlock:
	mutex_unlock(&ts->report_lock);
	return ret;
}

static void tcm_init_work(struct work_struct *work)
{
	struct tcm_ts *ts = container_of(work, struct tcm_ts, init_work);
	int ret;

	mutex_lock(&ts->state_lock);
	ts->in_init = true;
	mutex_unlock(&ts->state_lock);

	ret = tcm_bringup(ts);
	if (ret && !ts->shutdown)
		dev_err(ts->dev, "failed to bring up controller: %d\n", ret);
	ts->init_failures = ret ? ts->init_failures + 1 : 0;

	mutex_lock(&ts->state_lock);
	ts->in_init = false;
	mutex_unlock(&ts->state_lock);

	/*
	 * TDDI: the panel driver resets the chip while powering the display
	 * on, possibly in the middle of a bring-up. Retry a few times, the
	 * chip is back in ROM boot mode once the panel sequence is done.
	 */
	if (ret && !ts->shutdown && ts->init_failures < 5) {
		msleep(500);
		queue_work(system_long_wq, &ts->init_work);
	}
}

static void tcm_cleanup(void *data)
{
	struct tcm_ts *ts = data;

	if (ts->input)
		input_unregister_device(ts->input);
	kfree(ts->objs);
	kfree(ts->report_cfg);
	kfree(ts->rx);
	kfree(ts->rx_tmp);
	kfree(ts->tx_ff);
}

static void tcm_cancel_work(void *data)
{
	struct tcm_ts *ts = data;

	cancel_work_sync(&ts->init_work);
}

static void tcm_set_shutdown(void *data)
{
	struct tcm_ts *ts = data;

	ts->shutdown = true;
}

static int tcm_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct tcm_ts *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->dev = dev;
	ts->read_len = TCM_MIN_READ_LEN;
	mutex_init(&ts->xfer_lock);
	mutex_init(&ts->cmd_lock);
	mutex_init(&ts->state_lock);
	mutex_init(&ts->report_lock);
	init_completion(&ts->resp_done);
	init_completion(&ts->id_done);
	init_completion(&ts->status_done);
	INIT_WORK(&ts->init_work, tcm_init_work);
	spi_set_drvdata(spi, ts);

	/* registered first, so it runs last on unbind */
	ret = devm_add_action_or_reset(dev, tcm_cleanup, ts);
	if (ret)
		return ret;

	ret = tcm_grow_rx(ts, 256);
	if (ret)
		return ret;

	ret = device_property_read_string(dev, "firmware-name", &ts->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "firmware-name missing\n");

	ret = devm_regulator_get_enable_optional(dev, "vddio");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable vddio\n");

	/* requested deasserted: keep the state the bootloader left */
	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset GPIO\n");

	if (spi->controller->flags & SPI_CONTROLLER_HALF_DUPLEX)
		return dev_err_probe(dev, -EINVAL, "full duplex SPI required\n");

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, tcm_cancel_work, ts);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, tcm_irq,
					IRQF_ONESHOT, dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	/* released before the IRQ is freed: stops pending commands early */
	ret = devm_add_action_or_reset(dev, tcm_set_shutdown, ts);
	if (ret)
		return ret;

	/* Host download can take a while (and wait for the rootfs) */
	queue_work(system_long_wq, &ts->init_work);

	return 0;
}

static int tcm_suspend(struct device *dev)
{
	struct tcm_ts *ts = dev_get_drvdata(dev);

	disable_irq(ts->spi->irq);
	return 0;
}

static int tcm_resume(struct device *dev)
{
	struct tcm_ts *ts = dev_get_drvdata(dev);

	enable_irq(ts->spi->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tcm_pm_ops, tcm_suspend, tcm_resume);

static const struct of_device_id tcm_of_match[] = {
	{ .compatible = "syna,td4375" },
	{ }
};
MODULE_DEVICE_TABLE(of, tcm_of_match);

static const struct spi_device_id tcm_spi_ids[] = {
	{ "td4375" },
	{ }
};
MODULE_DEVICE_TABLE(spi, tcm_spi_ids);

static struct spi_driver tcm_driver = {
	.driver = {
		.name = "synaptics-tcm-spi",
		.of_match_table = tcm_of_match,
		.pm = pm_sleep_ptr(&tcm_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = tcm_probe,
	.id_table = tcm_spi_ids,
};
module_spi_driver(tcm_driver);

MODULE_DESCRIPTION("Synaptics TouchComm SPI touchscreen driver for flashless TDDI");
MODULE_LICENSE("GPL");

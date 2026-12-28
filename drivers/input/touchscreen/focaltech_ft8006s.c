// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT8006S in-cell touch controller (SPI, no flash)
 *
 * The touch half of the FT8006S TDDI has no flash: after every reset it
 * waits in ROM boot until the host downloads its program into PRAM. This
 * driver downloads the firmware at probe (and again if the controller is
 * found back in ROM boot), then reports up to ten contacts. The program is
 * also lost whenever the panel powers down, so with a "panel" property the
 * driver follows the panel: it downloads after each enable and stops before
 * each disable.
 *
 * The bus protocol and the download sequence follow FocalTech's GPL driver
 * (focaltech_spi.c, focaltech_flash.c, "Focaltech V3.1 20190807"):
 *   read:  addr, 0xA0 (read | CRC), len[15:8], len[7:0], 3 dummy bytes,
 *          data, CRC-16 (poly 0x8408 reflected, init 0xFFFF, little endian)
 *   write: cmd, 0x00, len[15:8], len[7:0], [3 dummy bytes, data]
 *   the controller's status is the 4th byte clocked back; bits 0xA0 = error.
 * Download: reset, 0x55, boot id 0x90 = 86 32, PRAM address 0xAD + data
 * 0xAE in 32752-byte packets, ECC over the program (0xCC, poll 0xCE = 0xA5,
 * read 0xCD) compared with the host's, start 0x08.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#define FT8006S_CTRL_READ_CRC		0xA0
#define FT8006S_CTRL_WRITE		0x00
#define FT8006S_STATUS_ERROR		0xA0
#define FT8006S_HDR_LEN			4
#define FT8006S_DUMMY_LEN		3
#define FT8006S_CRC_LEN			2

#define FT8006S_CMD_START1		0x55
#define FT8006S_CMD_READ_ID		0x90
#define FT8006S_CMD_SET_PRAM_ADDR	0xAD
#define FT8006S_CMD_WRITE_PRAM		0xAE
#define FT8006S_CMD_ECC			0xCC
#define FT8006S_CMD_ECC_FINISH		0xCE
#define FT8006S_CMD_ECC_READ		0xCD
#define FT8006S_CMD_START_APP		0x08
#define FT8006S_ECC_OK			0xA5

#define FT8006S_REG_TOUCH		0x01
#define FT8006S_REG_CHIP_ID		0xA3
#define FT8006S_REG_FW_VER		0xA6
#define FT8006S_REG_VENDOR_ID		0xA8

#define FT8006S_BOOT_ID_H		0x86
#define FT8006S_BOOT_ID_L		0x32
#define FT8006S_DELAY_INIT_MS		12
#define FT8006S_BOOT_TRIES		10
#define FT8006S_DOWNLOAD_TRIES		3

#define FT8006S_PACKET_LEN		(32 * 1024 - 16)
#define FT8006S_APP_INFO		0x100
#define FT8006S_APP_MAX			(64 * 1024)
#define FT8006S_FW_MIN			0x120
#define FT8006S_FW_VER_OFFSET		0x10E

#define FT8006S_MAX_CONTACTS		10
#define FT8006S_POINT_LEN		6
/* header, point count, then the contacts */
#define FT8006S_TOUCH_LEN		(2 + FT8006S_MAX_CONTACTS * FT8006S_POINT_LEN)
#define FT8006S_BUF_LEN			(FT8006S_HDR_LEN + FT8006S_DUMMY_LEN + \
					 FT8006S_PACKET_LEN + 1 + FT8006S_CRC_LEN)

#define FT8006S_EVENT_UP		1
#define FT8006S_ID_NONE			0x0F

struct ft8006s {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset;
	struct touchscreen_properties prop;
	struct mutex bus_lock;		/* tx/rx buffers and the bus sequence */
	struct work_struct recover_work;
	struct drm_panel_follower follower;
	struct work_struct start_work;	/* download after the panel came up */
	bool running;			/* follower only: interrupt enabled */
	unsigned long last_recover;
	u8 *tx;
	u8 *rx;
	u8 *app;			/* PRAM program, kept for recovery */
	u32 app_len;
	u8 fw_ver;
	u8 touch[FT8006S_TOUCH_LEN];
};

static u16 ft8006s_crc16(const u8 *data, size_t len)
{
	u16 crc = 0xFFFF;
	int i;

	while (len--) {
		crc ^= *data++;
		for (i = 0; i < 8; i++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}
	return crc;
}

/* fts_ecc_cal_host: 16-bit big-endian words, 16 reflected shifts each */
static u16 ft8006s_ecc(const u8 *data, size_t len)
{
	u16 ecc = 0;
	size_t i;
	int j;

	for (i = 0; i + 1 < len; i += 2) {
		ecc ^= (data[i] << 8) | data[i + 1];
		for (j = 0; j < 16; j++)
			ecc = (ecc & 1) ? (ecc >> 1) ^ 0x8408 : ecc >> 1;
	}
	return ecc;
}

static int ft8006s_xfer(struct ft8006s *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = len,
	};
	int error;

	error = spi_sync_transfer(ts->spi, &xfer, 1);
	usleep_range(150, 200);		/* CS high time the controller needs */
	return error;
}

static int ft8006s_write(struct ft8006s *ts, u8 cmd, const u8 *data, u16 len)
{
	size_t txlen = FT8006S_HDR_LEN;
	int error = 0, i;

	if (len > FT8006S_PACKET_LEN)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);
	memset(ts->tx, 0, FT8006S_HDR_LEN + FT8006S_DUMMY_LEN);
	ts->tx[0] = cmd;
	ts->tx[1] = FT8006S_CTRL_WRITE;
	ts->tx[2] = len >> 8;
	ts->tx[3] = len & 0xFF;
	if (len) {
		txlen += FT8006S_DUMMY_LEN;
		memcpy(ts->tx + txlen, data, len);
		txlen += len;
	}

	for (i = 0; i < 3; i++) {
		error = ft8006s_xfer(ts, txlen);
		if (!error && !(ts->rx[3] & FT8006S_STATUS_ERROR))
			break;
		if (!error)
			error = -EIO;
	}
	mutex_unlock(&ts->bus_lock);
	return error;
}

static int ft8006s_read(struct ft8006s *ts, u8 cmd, u8 *data, u16 len)
{
	size_t dp = FT8006S_HDR_LEN + FT8006S_DUMMY_LEN;
	size_t txlen = dp + len + FT8006S_CRC_LEN;
	int error = 0, i;
	u16 crc;

	if (txlen > FT8006S_BUF_LEN)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);
	memset(ts->tx, 0, txlen);
	ts->tx[0] = cmd;
	ts->tx[1] = FT8006S_CTRL_READ_CRC;
	ts->tx[2] = len >> 8;
	ts->tx[3] = len & 0xFF;

	for (i = 0; i < 3; i++) {
		error = ft8006s_xfer(ts, txlen);
		if (error)
			continue;
		if (ts->rx[3] & FT8006S_STATUS_ERROR) {
			error = -EIO;
			continue;
		}
		crc = ts->rx[dp + len] | (ts->rx[dp + len + 1] << 8);
		if (ft8006s_crc16(ts->rx + dp, len) != crc) {
			error = -EBADMSG;
			continue;
		}
		memcpy(data, ts->rx + dp, len);
		break;
	}
	mutex_unlock(&ts->bus_lock);
	return error;
}

static void ft8006s_reset(struct ft8006s *ts)
{
	gpiod_set_value_cansleep(ts->reset, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ts->reset, 0);
}

static int ft8006s_enter_boot(struct ft8006s *ts)
{
	u8 id[2];
	int i;

	for (i = 0; i < FT8006S_BOOT_TRIES; i++) {
		ft8006s_reset(ts);
		msleep(FT8006S_DELAY_INIT_MS);
		if (ft8006s_write(ts, FT8006S_CMD_START1, NULL, 0))
			continue;
		msleep(FT8006S_DELAY_INIT_MS);
		if (ft8006s_read(ts, FT8006S_CMD_READ_ID, id, 2))
			continue;
		if (id[0] == FT8006S_BOOT_ID_H && id[1] == FT8006S_BOOT_ID_L)
			return 0;
		dev_dbg(&ts->spi->dev, "boot id %02x %02x\n", id[0], id[1]);
	}
	return -ENODEV;
}

static int ft8006s_download_once(struct ft8006s *ts)
{
	struct device *dev = &ts->spi->dev;
	u32 off, n = ts->app_len;
	u8 cmd[6], val[2] = { 0 };
	u16 ecc_host, ecc_tp;
	int error, i;

	error = ft8006s_enter_boot(ts);
	if (error) {
		dev_err(dev, "no boot id after reset\n");
		return error;
	}

	for (off = 0; off < n; off += FT8006S_PACKET_LEN) {
		u16 chunk = min_t(u32, FT8006S_PACKET_LEN, n - off);

		cmd[0] = off >> 16;
		cmd[1] = off >> 8;
		cmd[2] = off;
		error = ft8006s_write(ts, FT8006S_CMD_SET_PRAM_ADDR, cmd, 3);
		if (!error)
			error = ft8006s_write(ts, FT8006S_CMD_WRITE_PRAM,
					      ts->app + off, chunk);
		if (error) {
			dev_err(dev, "PRAM write at %#x failed: %d\n", off, error);
			return error;
		}
	}

	cmd[0] = 0;
	cmd[1] = 0;
	cmd[2] = 0;
	cmd[3] = n >> 16;
	cmd[4] = n >> 8;
	cmd[5] = n;
	error = ft8006s_write(ts, FT8006S_CMD_ECC, cmd, 6);
	if (error)
		return error;
	usleep_range(2000, 2500);
	for (i = 0; i < 100; i++) {
		if (!ft8006s_read(ts, FT8006S_CMD_ECC_FINISH, val, 1) &&
		    val[0] == FT8006S_ECC_OK)
			break;
		usleep_range(1000, 1500);
	}
	if (i == 100) {
		dev_err(dev, "ECC calculation did not finish\n");
		return -ETIMEDOUT;
	}
	error = ft8006s_read(ts, FT8006S_CMD_ECC_READ, val, 2);
	if (error)
		return error;
	ecc_tp = (val[0] << 8) | val[1];
	ecc_host = ft8006s_ecc(ts->app, n);
	if (ecc_tp != ecc_host) {
		dev_err(dev, "ECC mismatch: controller %04x, host %04x\n",
			ecc_tp, ecc_host);
		return -EIO;
	}

	error = ft8006s_write(ts, FT8006S_CMD_START_APP, NULL, 0);
	if (error)
		return error;
	msleep(50);

	error = ft8006s_read(ts, FT8006S_REG_CHIP_ID, val, 1);
	if (error || val[0] != FT8006S_BOOT_ID_H) {
		dev_err(dev, "firmware did not start (chip id %02x, %d)\n",
			val[0], error);
		return error ?: -EIO;
	}
	if (!ft8006s_read(ts, FT8006S_REG_FW_VER, val, 1))
		ts->fw_ver = val[0];
	return 0;
}

static int ft8006s_download(struct ft8006s *ts)
{
	int error = -EIO, i;

	for (i = 0; i < FT8006S_DOWNLOAD_TRIES; i++) {
		error = ft8006s_download_once(ts);
		if (!error) {
			dev_info(&ts->spi->dev,
				 "firmware running, version %#04x (%u bytes)\n",
				 ts->fw_ver, ts->app_len);
			return 0;
		}
	}
	return error;
}

static int ft8006s_load_firmware(struct ft8006s *ts, const char *name)
{
	struct device *dev = &ts->spi->dev;
	const struct firmware *fw;
	u16 len, len_n;
	int error;

	error = request_firmware(&fw, name, dev);
	if (error) {
		dev_err(dev, "firmware %s not found: %d\n", name, error);
		return error;
	}

	error = -EINVAL;
	if (fw->size < FT8006S_FW_MIN) {
		dev_err(dev, "firmware too short (%zu)\n", fw->size);
		goto out;
	}
	len = (fw->data[FT8006S_APP_INFO] << 8) | fw->data[FT8006S_APP_INFO + 1];
	len_n = (fw->data[FT8006S_APP_INFO + 2] << 8) | fw->data[FT8006S_APP_INFO + 3];
	if ((u16)(len + len_n) != 0xFFFF || len < FT8006S_FW_MIN ||
	    len > FT8006S_APP_MAX || len > fw->size || (len & 1)) {
		dev_err(dev, "bad program length %#x/%#x\n", len, len_n);
		goto out;
	}

	ts->app = devm_kmemdup(dev, fw->data, len, GFP_KERNEL);
	if (!ts->app) {
		error = -ENOMEM;
		goto out;
	}
	ts->app_len = len;
	dev_dbg(dev, "%s: program %u bytes, version byte %#04x\n",
		name, len, fw->data[FT8006S_FW_VER_OFFSET]);
	error = 0;
out:
	release_firmware(fw);
	return error;
}

static void ft8006s_recover_work(struct work_struct *work)
{
	struct ft8006s *ts = container_of(work, struct ft8006s, recover_work);

	disable_irq(ts->spi->irq);
	if (ft8006s_download(ts))
		dev_err(&ts->spi->dev, "firmware reload failed\n");
	enable_irq(ts->spi->irq);
}

static irqreturn_t ft8006s_irq(int irq, void *dev_id)
{
	struct ft8006s *ts = dev_id;
	struct input_dev *input = ts->input;
	u8 *d = ts->touch;
	int i, error;

	error = ft8006s_read(ts, FT8006S_REG_TOUCH, d, FT8006S_TOUCH_LEN);
	if (error) {
		dev_warn_ratelimited(&ts->spi->dev, "touch read failed: %d\n", error);
		return IRQ_HANDLED;
	}

	/* Back in ROM boot (0xEF everywhere): the program was lost. */
	if (d[1] == 0xEF && d[2] == 0xEF && d[3] == 0xEF) {
		if (time_after(jiffies, ts->last_recover + HZ)) {
			ts->last_recover = jiffies;
			dev_warn(&ts->spi->dev, "controller in ROM boot, reloading firmware\n");
			schedule_work(&ts->recover_work);
		}
		return IRQ_HANDLED;
	}
	if ((d[0] & 0xF0) != 0x90)
		return IRQ_HANDLED;

	for (i = 0; i < FT8006S_MAX_CONTACTS; i++) {
		const u8 *p = d + 2 + i * FT8006S_POINT_LEN;
		unsigned int id = p[2] >> 4;
		unsigned int x = ((p[0] & 0x0F) << 8) | p[1];
		unsigned int y = ((p[2] & 0x0F) << 8) | p[3];
		bool down = (p[0] >> 6) != FT8006S_EVENT_UP;

		if (id >= FT8006S_MAX_CONTACTS)
			break;
		input_mt_slot(input, id);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, down);
		if (down)
			touchscreen_report_pos(input, &ts->prop, x, y, true);
	}
	input_mt_sync_frame(input);
	input_sync(input);
	return IRQ_HANDLED;
}

/* The download takes most of a second: don't make the panel wait for it. */
static void ft8006s_start_work(struct work_struct *work)
{
	struct ft8006s *ts = container_of(work, struct ft8006s, start_work);

	if (ft8006s_download(ts)) {
		dev_err(&ts->spi->dev, "firmware download failed\n");
		return;
	}
	ts->running = true;
	enable_irq(ts->spi->irq);
}

static int ft8006s_panel_enabled(struct drm_panel_follower *follower)
{
	struct ft8006s *ts = container_of(follower, struct ft8006s, follower);

	schedule_work(&ts->start_work);
	return 0;
}

static int ft8006s_panel_disabling(struct drm_panel_follower *follower)
{
	struct ft8006s *ts = container_of(follower, struct ft8006s, follower);
	int i;

	cancel_work_sync(&ts->start_work);
	if (!ts->running)
		return 0;

	/* In this order: the interrupt handler can queue recover_work. */
	disable_irq(ts->spi->irq);
	cancel_work_sync(&ts->recover_work);
	ts->running = false;

	/* Nothing will report the release of a finger that is still down. */
	for (i = 0; i < FT8006S_MAX_CONTACTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	return 0;
}

static const struct drm_panel_follower_funcs ft8006s_follower_funcs = {
	.panel_enabled = ft8006s_panel_enabled,
	.panel_disabling = ft8006s_panel_disabling,
};

static void ft8006s_cancel_work(void *data)
{
	struct ft8006s *ts = data;

	cancel_work_sync(&ts->recover_work);
}

static int ft8006s_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	const char *fw_name = "focaltech_ft8006s.bin";
	bool follower = drm_is_panel_follower(dev);
	struct ft8006s *ts;
	int error;

	if (!spi->irq)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	error = spi_setup(spi);
	if (error)
		return error;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	mutex_init(&ts->bus_lock);
	INIT_WORK(&ts->recover_work, ft8006s_recover_work);
	INIT_WORK(&ts->start_work, ft8006s_start_work);
	spi_set_drvdata(spi, ts);

	ts->tx = devm_kzalloc(dev, FT8006S_BUF_LEN, GFP_KERNEL);
	ts->rx = devm_kzalloc(dev, FT8006S_BUF_LEN, GFP_KERNEL);
	if (!ts->tx || !ts->rx)
		return -ENOMEM;

	/* Requested deasserted: LK leaves the reset released, so no pulse here. */
	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "reset gpio\n");

	device_property_read_string(dev, "firmware-name", &fw_name);
	error = ft8006s_load_firmware(ts, fw_name);
	if (error)
		return error;

	if (!follower) {
		error = ft8006s_download(ts);
		if (error)
			return dev_err_probe(dev, error, "firmware download failed\n");
	}

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "FocalTech FT8006S Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 719, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 1599, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	error = input_mt_init_slots(ts->input, FT8006S_MAX_CONTACTS,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;
	error = input_register_device(ts->input);
	if (error)
		return error;

	error = devm_add_action_or_reset(dev, ft8006s_cancel_work, ts);
	if (error)
		return error;

	/* The trigger type (falling edge) comes from the device tree. */
	error = devm_request_threaded_irq(dev, spi->irq, NULL, ft8006s_irq,
					  IRQF_ONESHOT | (follower ? IRQF_NO_AUTOEN : 0),
					  "ft8006s", ts);
	if (error)
		return dev_err_probe(dev, error, "request irq\n");

	if (follower) {
		/* Calls panel_enabled at once if the panel is already on. */
		ts->follower.funcs = &ft8006s_follower_funcs;
		error = devm_drm_panel_add_follower(dev, &ts->follower);
		if (error)
			return dev_err_probe(dev, error, "follow panel\n");
	}

	return 0;
}

static const struct of_device_id ft8006s_of_match[] = {
	{ .compatible = "focaltech,ft8006s" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8006s_of_match);

static const struct spi_device_id ft8006s_spi_ids[] = {
	{ "ft8006s" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft8006s_spi_ids);

static struct spi_driver ft8006s_driver = {
	.driver = {
		.name = "ft8006s",
		.of_match_table = ft8006s_of_match,
	},
	.probe = ft8006s_probe,
	.id_table = ft8006s_spi_ids,
};
module_spi_driver(ft8006s_driver);

MODULE_DESCRIPTION("FocalTech FT8006S in-cell SPI touchscreen");
MODULE_LICENSE("GPL");

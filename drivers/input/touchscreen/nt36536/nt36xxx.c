/*
 * Copyright (C) 2010 - 2022 Novatek, Inc.
 *
 * $Revision: 102158 $
 * $Date: 2022-07-07 11:10:06 +0800 (週四, 07 七月 2022) $
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/gpio.h>
#include <linux/proc_fs.h>
#include <linux/input/mt.h>
#include <linux/of_irq.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <uapi/linux/sched/types.h>
#include "nt36xxx.h"

#if defined(CONFIG_DRM_PANEL)
#include <drm/drm_panel.h>
#endif

static int32_t nvt_ts_suspend(struct device *dev);
static int32_t nvt_ts_resume(struct device *dev);
struct nvt_ts_data *ts;

#if BOOT_UPDATE_FIRMWARE
static struct workqueue_struct *nvt_fwu_wq;
extern void Boot_Update_Firmware(struct work_struct *work);
#endif

#if defined(CONFIG_DRM_PANEL)
static struct drm_panel_follower_funcs nt36xxx_panel_follower_funcs;
static struct drm_panel_follower_funcs nt36xxx_nt36532_panel_follower_funcs;
#endif
static void release_touch_event(void);
static void release_pen_event(void);

uint32_t ENG_RST_ADDR  = 0x7FFF80;
uint32_t SPI_RD_FAST_ADDR = 0;	//read from dtsi

/* Host commands and gesture ids as the stock driver uses them. */
#define NVT_CMD_GESTURE		0x13
#define NVT_CMD_EXT		0x7F
#define NVT_GESTURE_DOUBLE_TAP	15

/*
 * OPP stylus handshake (novatek,pen-opp), after the stock driver and John
 * Stockdale's port for the OnePlus Pad 4. Such a pen transmits only once it
 * knows the panel's scan timing. The enable, extended command 0x10, carries
 * a third byte naming the uplink timing (1 with the screen on); the firmware
 * then emits an "uplink" frame, input id 30 in the first slot, function page
 * 6, then type, length and payload, which userspace writes to the pen over
 * Bluetooth. The pen's answers come back as "downlink" commands, extended
 * command 0x40 with a value in bits 7..5 and an opcode in bits 4..0. As on
 * stock, downlinks wait for a fresh uplink frame after the last enable.
 */
#define NVT_PEN_UPLINK_AWAKE	1
#define NVT_PEN_PROTO_ID	30
#define NVT_PEN_PAGE_TIMING	6
#define NVT_EXT_OPP		0x40
#define NVT_PEN_OUT_HOLD_MS	80	/* see nvt_pen_out_work() */

/*******************************************************
Description:
	Novatek touchscreen irq enable/disable function.

return:
	n.a.
*******************************************************/
static void nvt_irq_enable(bool enable)
{
	if (!ts || !ts->irq_requested)
		return;

	if (enable) {
		if (!ts->irq_enabled) {
			enable_irq(ts->client->irq);
			ts->irq_enabled = true;
		}
	} else {
		if (ts->irq_enabled) {
			disable_irq(ts->client->irq);
			ts->irq_enabled = false;
		}
	}
}

/*******************************************************
Description:
	Novatek touchscreen spi read/write core function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static inline int32_t spi_read_write(struct spi_device *client, uint8_t *buf, size_t len , NVT_SPI_RW rw)
{
	struct spi_message m;
	struct spi_transfer t = {
		.len    = len,
	};

	memset(ts->xbuf, 0, len + DUMMY_BYTES);
	memcpy(ts->xbuf, buf, len);

	switch (rw) {
		case NVTREAD:
			t.tx_buf = ts->xbuf;
			t.rx_buf = ts->rbuf;
			t.len    = (len + DUMMY_BYTES);
			break;

		case NVTWRITE:
			t.tx_buf = ts->xbuf;
			break;
	}

	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	return spi_sync(client, &m);
}

/*******************************************************
Description:
	Novatek touchscreen spi read function.

return:
	Executive outcomes. 2---succeed. -5---I/O error
*******************************************************/
int32_t CTP_SPI_READ(struct spi_device *client, uint8_t *buf, uint16_t len)
{
	int32_t ret = -1;
	int32_t retries = 0;

	mutex_lock(&ts->xbuf_lock);

	buf[0] = SPI_READ_MASK(buf[0]);

	while (retries < 5) {
		ret = spi_read_write(client, buf, len, NVTREAD);
		if (ret == 0) break;
		retries++;
	}

	if (unlikely(retries == 5)) {
		NVT_ERR("read error, ret=%d\n", ret);
		ret = -EIO;
	} else {
		memcpy((buf+1), (ts->rbuf+2), (len-1));
	}

	mutex_unlock(&ts->xbuf_lock);

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen spi write function.

return:
	Executive outcomes. 1---succeed. -5---I/O error
*******************************************************/
int32_t CTP_SPI_WRITE(struct spi_device *client, uint8_t *buf, uint16_t len)
{
	int32_t ret = -1;
	int32_t retries = 0;

	mutex_lock(&ts->xbuf_lock);

	buf[0] = SPI_WRITE_MASK(buf[0]);

	while (retries < 5) {
		ret = spi_read_write(client, buf, len, NVTWRITE);
		if (ret == 0)	break;
		retries++;
	}

	if (unlikely(retries == 5)) {
		NVT_ERR("error, ret=%d\n", ret);
		ret = -EIO;
	}

	mutex_unlock(&ts->xbuf_lock);

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen set index/page/addr address.

return:
	Executive outcomes. 0---succeed. -5---access fail.
*******************************************************/
int32_t nvt_set_page(uint32_t addr)
{
	uint8_t buf[4] = {0};

	buf[0] = 0xFF;	//set index/page/addr command
	buf[1] = (addr >> 15) & 0xFF;
	buf[2] = (addr >> 7) & 0xFF;

	return CTP_SPI_WRITE(ts->client, buf, 3);
}

/*******************************************************
Description:
	Novatek touchscreen write data to specify address.

return:
	Executive outcomes. 0---succeed. -5---access fail.
*******************************************************/
int32_t nvt_write_addr(uint32_t addr, uint8_t data)
{
	int32_t ret = 0;
	uint8_t buf[4] = {0};

	//---set xdata index---
	buf[0] = 0xFF;	//set index/page/addr command
	buf[1] = (addr >> 15) & 0xFF;
	buf[2] = (addr >> 7) & 0xFF;
	ret = CTP_SPI_WRITE(ts->client, buf, 3);
	if (ret) {
		NVT_ERR("set page 0x%06X failed, ret = %d\n", addr, ret);
		return ret;
	}

	//---write data to index---
	buf[0] = addr & (0x7F);
	buf[1] = data;
	ret = CTP_SPI_WRITE(ts->client, buf, 2);
	if (ret) {
		NVT_ERR("write data to 0x%06X failed, ret = %d\n", addr, ret);
		return ret;
	}

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen read value to specific register.

return:
	Executive outcomes. 0---succeed. -5---access fail.
*******************************************************/
int32_t nvt_read_reg(nvt_ts_reg_t reg, uint8_t *val)
{
	int32_t ret = 0;
	uint32_t addr = 0;
	uint8_t mask = 0;
	uint8_t shift = 0;
	uint8_t buf[8] = {0};
	uint8_t temp = 0;

	addr = reg.addr;
	mask = reg.mask;
	/* get shift */
	temp = reg.mask;
	shift = 0;
	while (1) {
		if ((temp >> shift) & 0x01)
			break;
		if (shift == 8) {
			NVT_ERR("mask all bits zero!\n");
			ret = -1;
			break;
		}
		shift++;
	}
	/* read the byte of the register is in */
	nvt_set_page(addr);
	buf[0] = addr & 0xFF;
	buf[1] = 0x00;
	ret = CTP_SPI_READ(ts->client, buf, 2);
	if (ret < 0) {
		NVT_ERR("CTP_SPI_READ failed!(%d)\n", ret);
		goto nvt_read_register_exit;
	}
	/* get register's value in its field of the byte */
	*val = (buf[1] & mask) >> shift;

nvt_read_register_exit:
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen clear status & enable fw crc function.

return:
	N/A.
*******************************************************/
void nvt_fw_crc_enable(void)
{
	uint8_t buf[8] = {0};

	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

	//---clear fw reset status---
	buf[0] = EVENT_MAP_RESET_COMPLETE & (0x7F);
	buf[1] = 0x00;
	buf[2] = 0x00;
	buf[3] = 0x00;
	buf[4] = 0x00;
	buf[5] = 0x00;
	buf[6] = 0x00;
	CTP_SPI_WRITE(ts->client, buf, 7);

	//---enable fw crc---
	buf[0] = EVENT_MAP_HOST_CMD & (0x7F);
	buf[1] = 0xAE;	//enable fw crc command
	buf[2] = 0x00;
	CTP_SPI_WRITE(ts->client, buf, 3);
}

/*
 * Send a host command with its argument bytes (the extended ones take up to
 * eight) and wait until the firmware has taken it: it clears the command
 * byte to 0x00. The command is written again only when the firmware has
 * neither taken it nor still holds it.
 */
static int32_t nvt_cmd_write(const uint8_t *cmd, int len)
{
	uint8_t buf[16] = { 0 };
	int32_t i;

	if (len < 1 || len >= sizeof(buf))
		return -EINVAL;

	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

	for (i = 0; i < 20; i++) {
		if (i == 0 || buf[1] != cmd[0]) {
			buf[0] = EVENT_MAP_HOST_CMD;
			memcpy(&buf[1], cmd, len);
			CTP_SPI_WRITE(ts->client, buf, len + 1);
		}

		msleep(20);

		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = 0xFF;
		CTP_SPI_READ(ts->client, buf, 2);
		if (buf[1] == 0x00)
			return 0;
	}

	NVT_ERR("command %*ph not taken, status 0x%02X\n", len, cmd, buf[1]);
	return -EIO;
}

static int32_t nvt_cmd_store(uint8_t cmd)
{
	return nvt_cmd_write(&cmd, 1);
}

/*
 * The extended commands that tell the firmware which active stylus to sense,
 * by the stock driver's stylus type (nvt_enable_pen_mode()); 0 is none.
 */
static const uint8_t nvt_pen_type_cmds[] = { 0x11, 0x10, 0x12, 0x13, 0x15, 0x18 };

/*
 * With ts->lock held and the firmware running: tell it the stylus in use, or
 * that there is none while it only waits for gestures (stock does the same
 * before it turns gesture mode on). A no-op on firmware that does not take
 * these commands.
 */
static int32_t nvt_set_pen_type(bool awake)
{
	uint8_t cmd[3] = { NVT_CMD_EXT, 0, NVT_PEN_UPLINK_AWAKE };
	uint8_t type = awake ? ts->pen_type : 0;

	/* A raw host enable/disable command, as stock does with 0x7b <1|0>. */
	if (ts->pen_enable_cmd_len) {
		uint8_t pcmd[4];

		memcpy(pcmd, ts->pen_enable_cmd, ts->pen_enable_cmd_len);
		if (!awake)
			pcmd[ts->pen_enable_cmd_len - 1] = 0;
		return nvt_cmd_write(pcmd, ts->pen_enable_cmd_len);
	}

	if (!ts->pen_type_dt)
		return 0;

	cmd[1] = nvt_pen_type_cmds[type];
	if (!ts->pen_opp)
		return nvt_cmd_write(cmd, 2);

	/* Every enable or disable restarts the OPP handshake, as on stock. */
	mutex_lock(&ts->pen_uplink_lock);
	ts->pen_uplink_fresh = false;
	mutex_unlock(&ts->pen_uplink_lock);
	ts->pen_press = false;
	return nvt_cmd_write(cmd, type == 1 ? 3 : 2);
}

int32_t nvt_apply_pen_type(void)
{
	return nvt_set_pen_type(true);
}

/*******************************************************
Description:
	Novatek touchscreen set boot ready function.

return:
	N/A.
*******************************************************/
void nvt_boot_ready(void)
{
	//---write BOOT_RDY status cmds---
	nvt_write_addr(ts->mmap->BOOT_RDY_ADDR, 1);

	mdelay(5);

	if (ts->hw_crc == HWCRC_NOSUPPORT) {
		//---write BOOT_RDY status cmds---
		nvt_write_addr(ts->mmap->BOOT_RDY_ADDR, 0);

		//---write POR_CD cmds---
		nvt_write_addr(ts->mmap->POR_CD_ADDR, 0xA0);
	}
}

/*******************************************************
Description:
	Novatek touchscreen enable auto copy mode function.

return:
	N/A.
*******************************************************/
void nvt_tx_auto_copy_mode(void)
{
	if (ts->auto_copy == CHECK_SPI_DMA_TX_INFO) {
		//---write TX_AUTO_COPY_EN cmds---
		nvt_write_addr(ts->mmap->TX_AUTO_COPY_EN, 0x69);
	} else if (ts->auto_copy == CHECK_TX_AUTO_COPY_EN) {
		//---write SPI_MST_AUTO_COPY cmds---
		nvt_write_addr(ts->mmap->TX_AUTO_COPY_EN, 0x56);
	}

	NVT_LOG("tx auto copy mode %d enable\n", ts->auto_copy);
}

/*******************************************************
Description:
	Novatek touchscreen check spi dma tx info function.

return:
	Executive outcomes. 0---succeed. -1---fail.
*******************************************************/
int32_t nvt_check_spi_dma_tx_info(void)
{
	uint8_t buf[8] = {0};
	int32_t i = 0;
	const int32_t retry = 200;

	if (ts->mmap->SPI_DMA_TX_INFO == 0) {
		NVT_ERR("error, SPI_DMA_TX_INFO = 0\n");
		return -1;
	}

	for (i = 0; i < retry; i++) {
		//---set xdata index to SPI_DMA_TX_INFO---
		nvt_set_page(ts->mmap->SPI_DMA_TX_INFO);

		//---read spi dma status---
		buf[0] = ts->mmap->SPI_DMA_TX_INFO & 0x7F;
		buf[1] = 0xFF;
		CTP_SPI_READ(ts->client, buf, 2);

		if (buf[1] == 0x00)
			break;

		usleep_range(1000, 1000);
	}

	if (i >= retry) {
		NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
		return -1;
	} else {
		return 0;
	}
}

/*******************************************************
Description:
	Novatek touchscreen check tx auto copy state function.

return:
	Executive outcomes. 0---succeed. -1---fail.
*******************************************************/
int32_t nvt_check_tx_auto_copy(void)
{
	uint8_t buf[8] = {0};
	int32_t i = 0;
	const int32_t retry = 200;

	if (ts->mmap->TX_AUTO_COPY_EN == 0) {
		NVT_ERR("error, TX_AUTO_COPY_EN = 0\n");
		return -1;
	}

	for (i = 0; i < retry; i++) {
		//---set xdata index to SPI_MST_AUTO_COPY---
		nvt_set_page(ts->mmap->TX_AUTO_COPY_EN);

		//---read auto copy status---
		buf[0] = ts->mmap->TX_AUTO_COPY_EN & 0x7F;
		buf[1] = 0xFF;
		CTP_SPI_READ(ts->client, buf, 2);

		if (buf[1] == 0x00)
			break;

		usleep_range(1000, 1000);
	}

	if (i >= retry) {
		NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
		return -1;
	} else {
		return 0;
	}
}

/*******************************************************
Description:
	Novatek touchscreen wait auto copy finished function.

return:
	Executive outcomes. 0---succeed. -1---fail.
*******************************************************/
int32_t nvt_wait_auto_copy(void)
{
	if (ts->auto_copy == CHECK_SPI_DMA_TX_INFO) {
		return nvt_check_spi_dma_tx_info();
	} else if (ts->auto_copy == CHECK_TX_AUTO_COPY_EN) {
		return nvt_check_tx_auto_copy();
	} else {
		NVT_ERR("failed, not support mode %d!\n", ts->auto_copy);
		return -1;
	}
}

/*******************************************************
Description:
	Novatek touchscreen eng reset cmd
    function.

return:
	n.a.
*******************************************************/
void nvt_eng_reset(void)
{
	//---eng reset cmds to ENG_RST_ADDR---
	nvt_write_addr(ENG_RST_ADDR, 0x5A);

	mdelay(1);	//wait tMCU_Idle2TP_REX_Hi after TP_RST
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU
    function.

return:
	n.a.
*******************************************************/
void nvt_sw_reset(void)
{
	//---software reset cmds to SWRST_SIF_ADDR---
	nvt_write_addr(ts->swrst_sif_addr, 0x55);

	msleep(10);
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU then into idle mode
    function.

return:
	n.a.
*******************************************************/
void nvt_sw_reset_idle(void)
{
	//---MCU idle cmds to SWRST_SIF_ADDR---
	nvt_write_addr(ts->swrst_sif_addr, 0xAA);

	msleep(15);
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU (boot) function.

return:
	n.a.
*******************************************************/
void nvt_bootloader_reset(void)
{
	//---reset cmds to SWRST_SIF_ADDR---
	nvt_write_addr(ts->swrst_sif_addr, 0x69);

	mdelay(5);	//wait tBRST2FR after Bootload RST

	if (SPI_RD_FAST_ADDR) {
		/* disable SPI_RD_FAST */
		nvt_write_addr(SPI_RD_FAST_ADDR, 0x00);
	}

	NVT_LOG("end\n");
}

/*******************************************************
Description:
	Novatek touchscreen clear FW status function.

return:
	Executive outcomes. 0---succeed. -1---fail.
*******************************************************/
int32_t nvt_clear_fw_status(void)
{
	uint8_t buf[8] = {0};
	int32_t i = 0;
	const int32_t retry = 20;

	for (i = 0; i < retry; i++) {
		//---set xdata index to EVENT BUF ADDR---
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

		//---clear fw status---
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0x00;
		CTP_SPI_WRITE(ts->client, buf, 2);

		//---read fw status---
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0xFF;
		CTP_SPI_READ(ts->client, buf, 2);

		if (buf[1] == 0x00)
			break;

		usleep_range(10000, 10000);
	}

	if (i >= retry) {
		NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
		return -1;
	} else {
		return 0;
	}
}

/*******************************************************
Description:
	Novatek touchscreen check FW status function.

return:
	Executive outcomes. 0---succeed. -1---failed.
*******************************************************/
int32_t nvt_check_fw_status(void)
{
	uint8_t buf[8] = {0};
	int32_t i = 0;
	const int32_t retry = 50;

	usleep_range(20000, 20000);

	for (i = 0; i < retry; i++) {
		//---set xdata index to EVENT BUF ADDR---
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

		//---read fw status---
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0x00;
		CTP_SPI_READ(ts->client, buf, 2);

		if ((buf[1] & 0xF0) == 0xA0)
			break;

		usleep_range(10000, 10000);
	}

	if (i >= retry) {
		NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
		return -1;
	} else {
		return 0;
	}
}

/*******************************************************
Description:
	Novatek touchscreen check FW reset state function.

return:
	Executive outcomes. 0---succeed. -1---failed.
*******************************************************/
int32_t nvt_check_fw_reset_state(RST_COMPLETE_STATE check_reset_state)
{
	uint8_t buf[8] = {0};
	int32_t ret = 0;
	int32_t retry = 0;
	int32_t retry_max = (check_reset_state == RESET_STATE_INIT) ? 10 : 50;

	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

	while (1) {
		//---read reset state---
		buf[0] = EVENT_MAP_RESET_COMPLETE;
		buf[1] = 0x00;
		CTP_SPI_READ(ts->client, buf, 6);

		if ((buf[1] >= check_reset_state) && (buf[1] <= RESET_STATE_MAX)) {
			ret = 0;
			break;
		}

		retry++;
		if(unlikely(retry > retry_max)) {
			NVT_ERR("error, retry=%d, buf[1]=0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X\n",
				retry, buf[1], buf[2], buf[3], buf[4], buf[5]);
			ret = -1;
			break;
		}

		usleep_range(10000, 10000);
	}

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen get firmware related information
	function.

return:
	Executive outcomes. 0---success. -1---fail.
*******************************************************/
int32_t nvt_get_fw_info(void)
{
	uint8_t buf[64] = {0};
	uint32_t retry_count = 0;
	int32_t ret = 0;

info_retry:
	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

	//---read fw info---
	buf[0] = EVENT_MAP_FWINFO;
	CTP_SPI_READ(ts->client, buf, 39);
	if ((buf[1] + buf[2]) != 0xFF) {
		NVT_ERR("FW info is broken! fw_ver=0x%02X, ~fw_ver=0x%02X\n", buf[1], buf[2]);
		if (retry_count < 3) {
			retry_count++;
			NVT_ERR("retry_count=%d\n", retry_count);
			goto info_retry;
		} else {
			ts->fw_ver = 0;
			ts->x_num = TOUCH_DEFAULT_NUM_X;
			ts->y_num = TOUCH_DEFAULT_NUM_Y;
			ts->abs_x_max = TOUCH_DEFAULT_MAX_WIDTH;
			ts->abs_y_max = TOUCH_DEFAULT_MAX_HEIGHT;
			NVT_ERR("Set default fw_ver=%d, abs_x_max=%d, abs_y_max=%d!\n",
					ts->fw_ver, ts->abs_x_max, ts->abs_y_max);
			ret = -1;
			goto out;
		}
	}
	ts->fw_ver = buf[1];
	ts->x_num = buf[3];
	ts->y_num = buf[4];
	ts->abs_x_max = (uint16_t)((buf[5] << 8) | buf[6]);
	ts->abs_y_max = (uint16_t)((buf[7] << 8) | buf[8]);
	ts->nvt_pid = (uint16_t)((buf[36] << 8) | buf[35]);
	if (ts->pen_support) {
		ts->x_gang_num = buf[37];
		ts->y_gang_num = buf[38];
	}
	NVT_LOG("fw_ver=0x%02X, fw_type=0x%02X, PID=0x%04X\n", ts->fw_ver, buf[14], ts->nvt_pid);
	NVT_LOG("abs_x_max=%d, abs_y_max=%d, x_num=%d, y_num=%d\n",
		ts->abs_x_max, ts->abs_y_max, ts->x_num, ts->y_num);
	if (ts->pen_support) {
		NVT_LOG("x_gang_num=%d, y_gang_num=%d\n", ts->x_gang_num, ts->y_gang_num);
	}

	ret = 0;
out:

	return ret;
}

static void release_touch_event(void) {
	int i = 0;

	if (ts) {
		/* release all touches */
		for (i = 0; i < ts->max_touch_num; i++) {
			input_mt_slot(ts->input_dev, i);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, 0);
		}
		input_report_key(ts->input_dev, BTN_TOUCH, 0);
		input_sync(ts->input_dev);
	}
}

/* With ts->lock held. The position stays where the pen was. */
static void release_pen_event(void) {
	if (ts && ts->pen_input_dev) {
		ts->pen_inject_valid = false;
		ts->pen_inject_btn[0] = false;
		ts->pen_inject_btn[1] = false;
		cancel_delayed_work(&ts->pen_out_work);
		ts->pen_out_pending = false;
		ts->pen_in_prox = false;
		input_report_abs(ts->pen_input_dev, ABS_PRESSURE, 0);
		input_report_abs(ts->pen_input_dev, ABS_TILT_X, 0);
		input_report_abs(ts->pen_input_dev, ABS_TILT_Y, 0);
		input_report_abs(ts->pen_input_dev, ABS_DISTANCE, 0);
		input_report_key(ts->pen_input_dev, BTN_TOUCH, 0);
		input_report_key(ts->pen_input_dev, BTN_TOOL_PEN, 0);
		input_report_key(ts->pen_input_dev, BTN_STYLUS, 0);
		input_report_key(ts->pen_input_dev, BTN_STYLUS2, 0);
		input_sync(ts->pen_input_dev);
	}
}

/*******************************************************
Description:
	Novatek touchscreen parse device tree function.

return:
	n.a.
*******************************************************/
#ifdef CONFIG_OF
static int32_t nvt_parse_dt(struct device *dev)
{
	struct device_node *np = dev->of_node;
	struct gpio_desc *gpiod;
	int32_t ret = 0;
	u32 val;

	gpiod = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(gpiod)) {
		NVT_ERR("devm_gpiod_get failed %ld\n", PTR_ERR(gpiod));
		return PTR_ERR(gpiod);
	}

	ts->irq_gpio = desc_to_gpio(gpiod);
	NVT_LOG("novatek,irq-gpio=%d\n", ts->irq_gpio);

	/* A controller with its own reset line is held in reset until probe. */
	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio)) {
		NVT_ERR("devm_gpiod_get reset failed %ld\n", PTR_ERR(ts->reset_gpio));
		return PTR_ERR(ts->reset_gpio);
	}

	ts->pen_support = of_property_read_bool(np, "novatek,pen-support");
	NVT_LOG("novatek,pen-support=%d\n", ts->pen_support);

	ts->nt36532 = of_property_read_bool(np, "novatek,nt36532");
	NVT_LOG("novatek,nt36532=%d\n", ts->nt36532);

	ts->pen_max_pressure = PEN_PRESSURE_MAX;
	of_property_read_u32(np, "novatek,pen-max-pressure",
			     &ts->pen_max_pressure);

	if (ts->pen_support &&
	    !of_property_read_u32(np, "novatek,pen-type", &val)) {
		if (val && val < ARRAY_SIZE(nvt_pen_type_cmds))
			ts->pen_type_dt = val;
		else
			NVT_ERR("novatek,pen-type %u is not known\n", val);
	}
	ts->pen_type = ts->pen_type_dt;

	ts->pen_opp = ts->pen_type_dt &&
		      of_property_read_bool(np, "novatek,pen-opp");
	NVT_LOG("novatek,pen-opp=%d\n", ts->pen_opp);

	if (ts->pen_support) {
		int len = of_property_count_u8_elems(np, "novatek,pen-enable-cmd");

		if (len > 0 && len <= (int)sizeof(ts->pen_enable_cmd)) {
			if (!of_property_read_u8_array(np, "novatek,pen-enable-cmd",
						       ts->pen_enable_cmd, len))
				ts->pen_enable_cmd_len = len;
		} else if (len > (int)sizeof(ts->pen_enable_cmd)) {
			NVT_ERR("novatek,pen-enable-cmd length %d is invalid\n", len);
		}
	}

	ret = of_property_read_u32(np, "novatek,spi-rd-fast-addr", &SPI_RD_FAST_ADDR);
	if (ret) {
		NVT_LOG("not support novatek,spi-rd-fast-addr\n");
		SPI_RD_FAST_ADDR = 0;
		ret = 0;
	} else {
		NVT_LOG("SPI_RD_FAST_ADDR=0x%06X\n", SPI_RD_FAST_ADDR);
	}

	ret = of_property_read_string(np, "firmware-name", &ts->fw_name);
	if (ret) {
		NVT_LOG("Unable to get touchscreen firmware name\n");
		ts->fw_name = BOOT_UPDATE_FIRMWARE_NAME;
	}

	return ret;
}
#else
static int32_t nvt_parse_dt(struct device *dev)
{
	ts->irq_gpio = NVTTOUCH_INT_PIN;
	ts->pen_support = false;
	return 0;
}
#endif

/*******************************************************
Description:
	Novatek touchscreen deconfig gpio

return:
	n.a.
*******************************************************/
static uint8_t nvt_fw_recovery(uint8_t *point_data)
{
	uint8_t i = 0;
	uint8_t detected = true;

	/* check pattern */
	for (i=1 ; i<7 ; i++) {
		if (point_data[i] != 0x77) {
			detected = false;
			break;
		}
	}

	return detected;
}

#define PEN_DATA_LEN 14

#if NVT_TOUCH_WDT_RECOVERY
static uint8_t recovery_cnt = 0;
static uint8_t nvt_wdt_fw_recovery(uint8_t *point_data)
{
   uint32_t recovery_cnt_max = 10;
   uint8_t recovery_enable = false;
   uint8_t i = 0;

   recovery_cnt++;

   /* check pattern */
   for (i=1 ; i<7 ; i++) {
       if ((point_data[i] != 0xFD) && (point_data[i] != 0xFE)) {
           recovery_cnt = 0;
           break;
       }
   }

   if (recovery_cnt > recovery_cnt_max){
       recovery_enable = true;
       recovery_cnt = 0;
   }

   return recovery_enable;
}

void nvt_read_fw_history(uint32_t fw_history_addr)
{
	uint8_t i = 0;
	uint8_t buf[65];
	char str[128];

	if (fw_history_addr == 0)
		return;

    nvt_set_page(fw_history_addr);

    buf[0] = (uint8_t) (fw_history_addr & 0x7F);
    CTP_SPI_READ(ts->client, buf, 64+1);	//read 64bytes history

	//print all data
	NVT_LOG("fw history 0x%X: \n", fw_history_addr);
	for (i = 0; i < 4; i++) {
		snprintf(str, sizeof(str),
				"%02X %02X %02X %02X %02X %02X %02X %02X  "
				"%02X %02X %02X %02X %02X %02X %02X %02X\n",
				buf[1+i*16], buf[2+i*16], buf[3+i*16], buf[4+i*16],
				buf[5+i*16], buf[6+i*16], buf[7+i*16], buf[8+i*16],
				buf[9+i*16], buf[10+i*16], buf[11+i*16], buf[12+i*16],
				buf[13+i*16], buf[14+i*16], buf[15+i*16], buf[16+i*16]);
		NVT_LOG("%s", str);
	}

	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
}
#endif	/* #if NVT_TOUCH_WDT_RECOVERY */

/*
 * The controller reports the pen out of range once between hovering and the
 * first contact (on the OnePlus Pad 4 37 ms before the touch frame, nothing
 * in between) and again when the pen really leaves. Hold the tool in
 * proximity for NVT_PEN_OUT_HOLD_MS and let the next pen frame cancel the
 * hold, so that the blink before a touch is never reported: a compositor
 * that starts a grab from the tool's last position at proximity-in would
 * otherwise start it from a stale one.
 */
static void nvt_pen_out_work(struct work_struct *work)
{
	struct nvt_ts_data *data = container_of(to_delayed_work(work),
						 struct nvt_ts_data, pen_out_work);

	mutex_lock(&data->lock);
	if (data->pen_out_pending) {
		data->pen_out_pending = false;
		data->pen_in_prox = false;
		/*
		 * The buttons go with the tool, in the input state and in the
		 * injected one: the pen's Bluetooth link drops a release now
		 * and then, and a press that outlived a lift would come back
		 * at every approach.
		 */
		data->pen_inject_btn[0] = false;
		data->pen_inject_btn[1] = false;
		input_report_abs(data->pen_input_dev, ABS_DISTANCE, 0);
		input_report_key(data->pen_input_dev, BTN_STYLUS, 0);
		input_report_key(data->pen_input_dev, BTN_STYLUS2, 0);
		input_report_key(data->pen_input_dev, BTN_TOOL_PEN, 0);
		input_sync(data->pen_input_dev);
	}
	mutex_unlock(&data->lock);
}

/* Schedule the deferred proximity-out once while the tool is in; ts->lock held. */
static void nvt_pen_out_hold(void)
{
	if (ts->pen_in_prox && !ts->pen_out_pending) {
		ts->pen_out_pending = true;
		schedule_delayed_work(&ts->pen_out_work,
				      msecs_to_jiffies(NVT_PEN_OUT_HOLD_MS));
	}
}

/* An OPP uplink frame, from the interrupt thread; d is point_data. */
static void nvt_pen_uplink_frame(const uint8_t *d)
{
	const uint8_t page = d[2], type = d[3], len = d[4];

	if (page != NVT_PEN_PAGE_TIMING) {
		dev_dbg(&ts->client->dev, "pen frame page %u type %u len %u ignored\n",
			page, type, len);
		return;
	}
	if (len > NVT_PEN_UPLINK_MAX) {
		NVT_ERR("pen uplink frame type %u claims %u bytes, dropped\n", type, len);
		return;
	}

	mutex_lock(&ts->pen_uplink_lock);
	ts->pen_uplink_type = type;
	ts->pen_uplink_len = len;
	memcpy(ts->pen_uplink_data, d + 5, len);
	ts->pen_uplink_fresh = true;
	ts->pen_uplink_seq++;
	mutex_unlock(&ts->pen_uplink_lock);

	NVT_LOG("pen uplink frame type %u, %u bytes\n", type, len);
	sysfs_notify(&ts->client->dev.kobj, NULL, "pen_uplink");
	kobject_uevent(&ts->client->dev.kobj, KOBJ_CHANGE);
}

/*******************************************************
Description:
	Novatek touchscreen work function.

return:
	n.a.
*******************************************************/
static irqreturn_t nvt_ts_work_func(int irq, void *data)
{
	int32_t ret = -1;
	uint8_t point_data[POINT_DATA_LEN + 1 + DUMMY_BYTES];
	uint8_t fw_state[7];
	uint8_t *state;
	uint32_t position = 0;
	uint32_t input_x = 0;
	uint32_t input_y = 0;
	uint32_t input_w = 0;
	uint32_t input_p = 0;
	uint8_t input_id = 0;
	uint8_t press_id[TOUCH_MAX_FINGER_NUM] = {0};
	int32_t i = 0;
	int32_t finger_cnt = 0;
	uint8_t pen_format_id = 0;
	uint32_t pen_x = 0;
	uint32_t pen_y = 0;
	uint32_t pen_pressure = 0;
	uint32_t pen_distance = 0;
	int8_t pen_tilt_x = 0;
	int8_t pen_tilt_y = 0;
	uint32_t pen_btn1 = 0;
	uint32_t pen_btn2 = 0;
	uint32_t pen_battery = 0;

	mutex_lock(&ts->lock);

	/*
	 * A double tap that wakes the system arrives before the SPI bus is
	 * back: about 660 ms on the Pad 4 from s2idle.
	 */
	if (ts->dev_pm_suspend) {
		ret = wait_for_completion_timeout(&ts->dev_pm_suspend_completion, msecs_to_jiffies(2000));
		if (!ret) {
			NVT_ERR("system(spi) can't finished resuming procedure, skip it\n");
			goto XFER_ERROR;
		}
	}

	if (ts->nt36532) {
		/* Leave the page register at the event buffer; other helpers change it. */
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
	}

	point_data[0] = 0x00;
	ret = CTP_SPI_READ(ts->client, point_data, POINT_DATA_LEN + 1);
	if (ret < 0) {
		NVT_ERR("CTP_SPI_READ failed.(%d)\n", ret);
		goto XFER_ERROR;
	}

	if (ts->nt36532) {
		state = point_data;
	} else {
		fw_state[0] = 0x00;
		ret = CTP_SPI_READ(ts->client, fw_state, 7);
		if (ret < 0) {
			NVT_ERR("CTP_SPI_READ failed.(%d)\n", ret);
			goto XFER_ERROR;
		}
		state = fw_state;
	}

#if NVT_TOUCH_WDT_RECOVERY
	/* ESD protect by WDT */
	if (nvt_wdt_fw_recovery(state)) {
		NVT_ERR("Recover for fw reset, %02X\n", state[1]);
		if (state[1] == 0xFE) {
			nvt_sw_reset_idle();
		}
		nvt_read_fw_history(ts->mmap->MMAP_HISTORY_EVENT0);
		nvt_read_fw_history(ts->mmap->MMAP_HISTORY_EVENT1);
		release_touch_event();
		release_pen_event();
		if (ts->is_panel_follower && ts->nt36532) {
			ret = nvt_update_firmware_no_eng_reset(ts->fw_name);
			if (!ret)
				ret = nvt_check_fw_reset_state(RESET_STATE_REK);
			if (ret)
				NVT_ERR("firmware recovery failed: %d\n", ret);
		} else {
			ret = nvt_update_firmware(ts->fw_name);
		}
		if (!ret) {
			/* The new firmware starts in touch mode. */
			nvt_set_pen_type(!ts->gesture);
			if (ts->gesture && nvt_cmd_store(NVT_CMD_GESTURE))
				ts->gesture = false;
		}
		goto XFER_ERROR;
	}
#endif /* #if NVT_TOUCH_WDT_RECOVERY */

	/* ESD protect by FW handshake */
	if (nvt_fw_recovery(state))
		goto XFER_ERROR;

	if (ts->gesture) {
		if ((point_data[1] >> 3) == NVT_GESTURE_DOUBLE_TAP) {
			pm_wakeup_event(&ts->client->dev, 500);
			input_report_key(ts->gesture_input, KEY_WAKEUP, 1);
			input_sync(ts->gesture_input);
			input_report_key(ts->gesture_input, KEY_WAKEUP, 0);
			input_sync(ts->gesture_input);
		}
		goto XFER_ERROR;
	}

	/*
	 * A DATA_PROTOCOL frame (input id 30) carries no touch data: its
	 * payload would otherwise be parsed as contacts. It is the OPP uplink
	 * only when that handshake is enabled.
	 */
	if ((point_data[1] >> 3) == NVT_PEN_PROTO_ID) {
		if (ts->pen_opp)
			nvt_pen_uplink_frame(point_data);
		goto XFER_ERROR;
	}

	for (i = 0; i < ts->max_touch_num; i++) {
		position = 1 + 6 * i;
		input_id = (uint8_t)(point_data[position + 0] >> 3);
		if (!input_id || input_id > ts->max_touch_num)
			continue;

		if (((point_data[position] & 0x07) == 0x01) ||
		    ((point_data[position] & 0x07) == 0x02)) {
			input_x = (uint32_t)(point_data[position + 1] << 8) + (uint32_t) (point_data[position + 2]);
			input_y = (uint32_t)(point_data[position + 3] << 8) + (uint32_t) (point_data[position + 4]);
			if ((input_x > ts->prop.max_x) || (input_y > ts->prop.max_y))
				continue;
			input_w = (uint32_t)(point_data[position + 5]);
			if (input_w == 0)
				input_w = 1;
			input_p = 1;

			press_id[input_id - 1] = 1;
			input_mt_slot(ts->input_dev, input_id - 1);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, true);

			touchscreen_report_pos(ts->input_dev, &ts->prop,
					       input_x, input_y, true);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, input_w);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, input_p);

			finger_cnt++;
		}
	}

	for (i = 0; i < ts->max_touch_num; i++) {
		if (press_id[i] != 1) {
			input_mt_slot(ts->input_dev, i);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, false);
		}
	}

	input_report_key(ts->input_dev, BTN_TOUCH, (finger_cnt > 0));

	input_sync(ts->input_dev);

	if (ts->pen_support) {
/*
		//--- dump pen buf ---
		printk("%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X\n",
			point_data[66], point_data[67], point_data[68], point_data[69], point_data[70],
			point_data[71], point_data[72], point_data[73], point_data[74], point_data[75],
			point_data[76], point_data[77], point_data[78], point_data[79]);
*/

		// parse and handle pen report
		pen_format_id = point_data[66];
		if (pen_format_id != 0xFF) {
			if (pen_format_id == 0x01) {
				// report pen data
				pen_x = (uint32_t)(point_data[67] << 8) + (uint32_t)(point_data[68]);
				pen_y = (uint32_t)(point_data[69] << 8) + (uint32_t)(point_data[70]);
				pen_pressure = (uint32_t)(point_data[71] << 8) + (uint32_t)(point_data[72]);
				pen_tilt_x = (int32_t)point_data[73];
				pen_tilt_y = (int32_t)point_data[74];
				pen_distance = (uint32_t)(point_data[75] << 8) + (uint32_t)(point_data[76]);
				pen_btn1 = (uint32_t)(point_data[77] & 0x01);
				pen_btn2 = (uint32_t)((point_data[77] >> 1) & 0x01);
				pen_battery = (uint32_t)point_data[78];
//				printk("x=%d,y=%d,p=%d,tx=%d,ty=%d,d=%d,b1=%d,b2=%d,bat=%d\n", pen_x, pen_y, pen_pressure,
//						pen_tilt_x, pen_tilt_y, pen_distance, pen_btn1, pen_btn2, pen_battery);

				/*
				 * Same orientation as the touch device; the
				 * clamp keeps the invert from underflowing on
				 * a bad coordinate.
				 */
				pen_x = min(pen_x, ts->pen_prop.max_x);
				pen_y = min(pen_y, ts->pen_prop.max_y);
				touchscreen_report_pos(ts->pen_input_dev,
						       &ts->pen_prop,
						       pen_x, pen_y, false);
				/*
				 * The pen's own pressure and buttons, when its
				 * Bluetooth link supplies them (OPP: the
				 * controller's pressure only steps 0/16/32).
				 * Contact stays the controller's call: it
				 * leads the Bluetooth stream by tens of
				 * milliseconds, and a stale value after a lift
				 * would end every tap in a second tip-down.
				 */
				if (ts->pen_inject_valid)
					pen_pressure = pen_pressure ? ts->pen_inject_pressure : 0;
				pen_btn1 |= ts->pen_inject_btn[0];
				pen_btn2 |= ts->pen_inject_btn[1];
				input_report_abs(ts->pen_input_dev, ABS_PRESSURE, pen_pressure);
				input_report_key(ts->pen_input_dev, BTN_TOUCH, !!pen_pressure);
				{
					int tilt_x = pen_tilt_x;
					int tilt_y = pen_tilt_y;

					if (ts->pen_prop.invert_x)
						tilt_x = -tilt_x;
					if (ts->pen_prop.invert_y)
						tilt_y = -tilt_y;
					if (ts->pen_prop.swap_x_y)
						swap(tilt_x, tilt_y);
					input_report_abs(ts->pen_input_dev, ABS_TILT_X, tilt_x);
					input_report_abs(ts->pen_input_dev, ABS_TILT_Y, tilt_y);
				}
				input_report_abs(ts->pen_input_dev, ABS_DISTANCE, pen_distance);
				if (pen_distance || pen_pressure) {
					cancel_delayed_work(&ts->pen_out_work);
					ts->pen_out_pending = false;
					ts->pen_in_prox = true;
					input_report_key(ts->pen_input_dev, BTN_TOOL_PEN, 1);
				} else {
					nvt_pen_out_hold();
				}
				input_report_key(ts->pen_input_dev, BTN_STYLUS, pen_btn1);
				input_report_key(ts->pen_input_dev, BTN_STYLUS2, pen_btn2);
				// TBD: pen battery event report
				// NVT_LOG("pen_battery=%d\n", pen_battery);
			} else if (pen_format_id == 0xF0 || pen_format_id == 0xF1) {
				// Pen MAC address (0xF0) or Pen ID (0xF1) packet
			} else if (pen_format_id == 0x00) {
				// idle report, ignored
			} else {
				dev_warn_ratelimited(&ts->client->dev,
						     "unknown pen format id 0x%02x\n",
						     pen_format_id);
			}
		} else { // pen_format_id = 0xFF, i.e. no pen present
			/*
			 * The tip, pressure and buttons go at once; the position
			 * stays where the pen was (0,0 would move the cursor to
			 * the corner) and the tool leaves after the hold.
			 */
			input_report_abs(ts->pen_input_dev, ABS_PRESSURE, 0);
			input_report_abs(ts->pen_input_dev, ABS_TILT_X, 0);
			input_report_abs(ts->pen_input_dev, ABS_TILT_Y, 0);
			input_report_key(ts->pen_input_dev, BTN_TOUCH, 0);
			input_report_key(ts->pen_input_dev, BTN_STYLUS, 0);
			input_report_key(ts->pen_input_dev, BTN_STYLUS2, 0);
			nvt_pen_out_hold();
		}

		input_sync(ts->pen_input_dev);
	} /* if (ts->pen_support) */

XFER_ERROR:

	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}


/*******************************************************
Description:
	Novatek touchscreen check chip version trim function.

return:
	Executive outcomes. 0---NVT IC. -1---not NVT IC.
*******************************************************/
static int32_t nvt_ts_check_chip_ver_trim(struct nvt_ts_hw_reg_addr_info hw_regs)
{
	uint8_t buf[8] = {0};
	int32_t retry = 0;
	int32_t list = 0;
	int32_t i = 0;
	int32_t found_nvt_chip = 0;
	int32_t ret = -1;
	uint8_t enb_casc = 0;

	/* hw reg mapping */
	ts->chip_ver_trim_addr = hw_regs.chip_ver_trim_addr;
	ts->swrst_sif_addr = hw_regs.swrst_sif_addr;
	ts->crc_err_flag_addr = hw_regs.crc_err_flag_addr;

	NVT_LOG("check chip ver trim with chip_ver_trim_addr=0x%06x, "
			"swrst_sif_addr=0x%06x, crc_err_flag_addr=0x%06x\n",
			ts->chip_ver_trim_addr, ts->swrst_sif_addr, ts->crc_err_flag_addr);

	//---Check for 5 times---
	for (retry = 5; retry > 0; retry--) {

		nvt_bootloader_reset();

		nvt_set_page(ts->chip_ver_trim_addr);

		buf[0] = ts->chip_ver_trim_addr & 0x7F;
		buf[1] = 0x00;
		buf[2] = 0x00;
		buf[3] = 0x00;
		buf[4] = 0x00;
		buf[5] = 0x00;
		buf[6] = 0x00;
		CTP_SPI_WRITE(ts->client, buf, 7);

		buf[0] = ts->chip_ver_trim_addr & 0x7F;
		buf[1] = 0x00;
		buf[2] = 0x00;
		buf[3] = 0x00;
		buf[4] = 0x00;
		buf[5] = 0x00;
		buf[6] = 0x00;
		CTP_SPI_READ(ts->client, buf, 7);
		NVT_LOG("buf[1]=0x%02X, buf[2]=0x%02X, buf[3]=0x%02X, buf[4]=0x%02X, buf[5]=0x%02X, buf[6]=0x%02X\n",
			buf[1], buf[2], buf[3], buf[4], buf[5], buf[6]);

		// compare read chip id on supported list
		for (list = 0; list < (sizeof(trim_id_table) / sizeof(struct nvt_ts_trim_id_table)); list++) {
			found_nvt_chip = 0;

			// compare each byte
			for (i = 0; i < NVT_ID_BYTE_MAX; i++) {
				if (trim_id_table[list].mask[i]) {
					if (buf[i + 1] != trim_id_table[list].id[i])
						break;
				}
			}

			if (i == NVT_ID_BYTE_MAX) {
				found_nvt_chip = 1;
			}

			if (found_nvt_chip) {
				NVT_LOG("This is NVT touch IC\n");
				if (trim_id_table[list].mmap->ENB_CASC_REG.addr) {
					/* check single or cascade */
					nvt_read_reg(trim_id_table[list].mmap->ENB_CASC_REG, &enb_casc);
					/* NVT_LOG("ENB_CASC=0x%02X\n", enb_casc); */
					if (enb_casc & 0x01) {
						NVT_LOG("Single Chip\n");
						ts->mmap = trim_id_table[list].mmap;
					} else {
						NVT_LOG("Cascade Chip\n");
						ts->mmap = trim_id_table[list].mmap_casc;
					}
				} else {
					/* for chip that do not have ENB_CASC */
					ts->mmap = trim_id_table[list].mmap;
				}
				ts->hw_crc = trim_id_table[list].hwinfo->hw_crc;
				ts->auto_copy = trim_id_table[list].hwinfo->auto_copy;

				/* hw reg re-mapping */
				ts->chip_ver_trim_addr = trim_id_table[list].hwinfo->hw_regs->chip_ver_trim_addr;
				ts->swrst_sif_addr = trim_id_table[list].hwinfo->hw_regs->swrst_sif_addr;
				ts->crc_err_flag_addr = trim_id_table[list].hwinfo->hw_regs->crc_err_flag_addr;

				NVT_LOG("set reg chip_ver_trim_addr=0x%06x, "
						"swrst_sif_addr=0x%06x, crc_err_flag_addr=0x%06x\n",
						ts->chip_ver_trim_addr, ts->swrst_sif_addr, ts->crc_err_flag_addr);

				ret = 0;
				goto out;
			} else {
				ts->mmap = NULL;
				ret = -1;
			}
		}

		msleep(10);
	}

out:
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen check chip version trim loop
	function. Check chip version trim via hw regs table.

return:
	Executive outcomes. 0---NVT IC. -1---not NVT IC.
*******************************************************/
static int32_t nvt_ts_check_chip_ver_trim_loop(void) {
    uint8_t i = 0;
	int32_t ret = 0;

	struct nvt_ts_hw_reg_addr_info hw_regs_table[] = {
		hw_reg_addr_info,
		hw_reg_addr_info_old_w_isp,
		hw_reg_addr_info_legacy_w_isp
	};

    for (i = 0; i < (sizeof(hw_regs_table) / sizeof(struct nvt_ts_hw_reg_addr_info)); i++) {
        //---check chip version trim---
        ret = nvt_ts_check_chip_ver_trim(hw_regs_table[i]);
		if (!ret) {
			break;
		}
    }

	return ret;
}

static void nvt_ts_set_default_chip_id(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(trim_id_table); i++) {
		if (trim_id_table[i].mmap != &NT36532_single_memory_map)
			continue;
		ts->mmap = trim_id_table[i].mmap_casc;
		ts->hw_crc = trim_id_table[i].hwinfo->hw_crc;
		ts->auto_copy = trim_id_table[i].hwinfo->auto_copy;
		ts->chip_ver_trim_addr =
			trim_id_table[i].hwinfo->hw_regs->chip_ver_trim_addr;
		ts->swrst_sif_addr =
			trim_id_table[i].hwinfo->hw_regs->swrst_sif_addr;
		ts->crc_err_flag_addr =
			trim_id_table[i].hwinfo->hw_regs->crc_err_flag_addr;
		return;
	}
}

static bool nvt_nt36532_follower(struct nvt_ts_data *ts_core)
{
	return ts_core->is_panel_follower && ts_core->nt36532;
}

static bool nvt_panel_resume_allowed(struct nvt_ts_data *ts_core)
{
	unsigned long flags;
	bool allowed;

	spin_lock_irqsave(&ts_core->lifecycle_lock, flags);
	allowed = ts_core->is_panel_follower && ts_core->resources_ready &&
		  ts_core->panel_on && !ts_core->stopping &&
		  !ts_core->touch_awake;
	spin_unlock_irqrestore(&ts_core->lifecycle_lock, flags);

	return allowed;
}

static bool nvt_panel_is_on(struct nvt_ts_data *ts_core)
{
	unsigned long flags;
	bool panel_on;

	spin_lock_irqsave(&ts_core->lifecycle_lock, flags);
	panel_on = ts_core->panel_on && !ts_core->stopping;
	spin_unlock_irqrestore(&ts_core->lifecycle_lock, flags);

	return panel_on;
}

static void nvt_set_touch_awake_state(struct nvt_ts_data *ts_core, bool awake)
{
	unsigned long flags;

	spin_lock_irqsave(&ts_core->lifecycle_lock, flags);
	ts_core->touch_awake = awake;
	spin_unlock_irqrestore(&ts_core->lifecycle_lock, flags);
}

static bool nvt_commit_follower_awake(struct nvt_ts_data *ts_core)
{
	unsigned long flags;
	bool committed = false;

	spin_lock_irqsave(&ts_core->lifecycle_lock, flags);
	if (ts_core->resources_ready && ts_core->panel_on &&
	    !ts_core->stopping) {
		ts_core->touch_awake = true;
		committed = true;
	}
	spin_unlock_irqrestore(&ts_core->lifecycle_lock, flags);

	return committed;
}

#if defined(CONFIG_DRM_PANEL)
static void nvt_unregister_panel_follower(struct nvt_ts_data *ts_core)
{
	unsigned long flags;

	spin_lock_irqsave(&ts_core->lifecycle_lock, flags);
	ts_core->stopping = true;
	ts_core->resources_ready = false;
	spin_unlock_irqrestore(&ts_core->lifecycle_lock, flags);

	if (!ts_core->panel_follower_registered)
		return;

	drm_panel_remove_follower(&ts_core->panel_follower);
	ts_core->panel_follower_registered = false;
}
#else
static void nvt_unregister_panel_follower(struct nvt_ts_data *ts_core) { }
#endif

static void nvt_destroy_workqueues(struct nvt_ts_data *ts_core)
{
	if (ts_core->event_wq) {
		cancel_work_sync(&ts_core->resume_work);
		destroy_workqueue(ts_core->event_wq);
		ts_core->event_wq = NULL;
	}

#if BOOT_UPDATE_FIRMWARE
	if (nvt_fwu_wq) {
		cancel_delayed_work_sync(&ts_core->nvt_fwu_work);
		destroy_workqueue(nvt_fwu_wq);
		nvt_fwu_wq = NULL;
	}
#endif
}

static void nvt_resume_work(struct work_struct *work)
{
	struct nvt_ts_data *ts_core = container_of(work, struct nvt_ts_data, resume_work);
	nvt_ts_resume(&ts_core->client->dev);
}

/*******************************************************
Description:
	Novatek touchscreen driver probe function.

return:
	Executive outcomes. 0---succeed. negative---failed
*******************************************************/
static int32_t nvt_ts_probe(struct spi_device *client)
{
	int32_t ret = 0;
	u32 val;
	unsigned long flags;
	int32_t retry_count = 0;

	NVT_LOG("start\n");

	ts = (struct nvt_ts_data *)kzalloc(sizeof(struct nvt_ts_data), GFP_KERNEL);
	if (ts == NULL) {
		NVT_ERR("failed to allocated memory for nvt ts data\n");
		return -ENOMEM;
	}

	ts->xbuf = (uint8_t *)kzalloc(NVT_XBUF_LEN, GFP_KERNEL);
	if (ts->xbuf == NULL) {
		NVT_ERR("kzalloc for xbuf failed!\n");
		ret = -ENOMEM;
		goto err_malloc_xbuf;
	}

	ts->rbuf = (uint8_t *)kzalloc(NVT_READ_LEN, GFP_KERNEL);
	if(ts->rbuf == NULL) {
		NVT_ERR("kzalloc for rbuf failed!\n");
		ret = -ENOMEM;
		goto err_malloc_rbuf;
	}

	ts->client = client;
	spi_set_drvdata(client, ts);

	//---prepare for spi parameter---
	if (ts->client->controller->flags & SPI_CONTROLLER_HALF_DUPLEX) {
		NVT_ERR("Full duplex not supported by master\n");
		ret = -EIO;
		goto err_ckeck_full_duplex;
	}
	ts->client->bits_per_word = 8;
	ts->client->mode = SPI_MODE_0;

	ret = spi_setup(ts->client);
	if (ret < 0) {
		NVT_ERR("Failed to perform SPI setup\n");
		goto err_spi_setup;
	}

	NVT_LOG("mode=%d, max_speed_hz=%d\n", ts->client->mode, ts->client->max_speed_hz);

	//---parse dts---
	ret = nvt_parse_dt(&client->dev);
	if (ret) {
		NVT_ERR("parse dt error\n");
		goto err_spi_setup;
	}

	mutex_init(&ts->lock);
	mutex_init(&ts->xbuf_lock);
	mutex_init(&ts->pen_uplink_lock);
	spin_lock_init(&ts->lifecycle_lock);
	INIT_DELAYED_WORK(&ts->pen_out_work, nvt_pen_out_work);

	ts->is_panel_follower = drm_is_panel_follower(&client->dev);

#if defined(CONFIG_DRM_PANEL)
	/*
	 * Generic followers register early so panel callbacks can observe the
	 * panel while probe waits for it, as before.
	 */
	if (ts->is_panel_follower && !ts->nt36532) {
		ts->panel_follower.funcs = &nt36xxx_panel_follower_funcs;
		ts->panel_follower_registered =
			!drm_panel_add_follower(&client->dev, &ts->panel_follower);
	}
#endif

	if (!nvt_nt36532_follower(ts)) {
		//---eng reset before TP_RESX high
		nvt_eng_reset();
		gpiod_set_value_cansleep(ts->reset_gpio, 0);

		// need 10ms delay after POR(power on reset)
		msleep(10);

		while (!ts->panel_on) {
			if (retry_count > 5) {
				ret = -EPROBE_DEFER;
				NVT_ERR("panel wait failed, ret=%d\n", ret);
				goto err_panelwait_failed;
			}
			NVT_LOG("panel is off, retry=%d\n", retry_count);
			retry_count++;
			msleep(200);
		}
	}

	/*
	 * A liuqin NT36532 follower shares the TDDI die with the display.  It
	 * must not issue an engineering reset or touch SPI before the panel has
	 * reset and re-initialised it, so use the known NT36532 memory map
	 * instead of probing the chip.
	 */
	if (nvt_nt36532_follower(ts)) {
		nvt_ts_set_default_chip_id();
	} else {
		//---check chip version trim---
		ret = nvt_ts_check_chip_ver_trim_loop();
		if (ret) {
			NVT_ERR("chip is not identified\n");
			ret = -EINVAL;
			goto err_chipvertrim_failed;
		}
	}

	ts->x_num = TOUCH_DEFAULT_NUM_X;
	ts->y_num = TOUCH_DEFAULT_NUM_Y;
	ts->abs_x_max = TOUCH_DEFAULT_MAX_WIDTH;
	ts->abs_y_max = TOUCH_DEFAULT_MAX_HEIGHT;

	//---allocate input device---
	ts->input_dev = input_allocate_device();
	if (ts->input_dev == NULL) {
		NVT_ERR("allocate input device failed\n");
		ret = -ENOMEM;
		goto err_input_dev_alloc_failed;
	}
	ts->input_dev->dev.parent = &client->dev;

	ts->max_touch_num = TOUCH_MAX_FINGER_NUM;

	ts->int_trigger_type = INT_TRIGGER_TYPE;


	//---set input device info.---
	ts->input_dev->evbit[0] = BIT_MASK(EV_SYN) | BIT_MASK(EV_KEY) | BIT_MASK(EV_ABS);
	ts->input_dev->keybit[BIT_WORD(BTN_TOUCH)] = BIT_MASK(BTN_TOUCH);
	ts->input_dev->propbit[0] = BIT(INPUT_PROP_DIRECT);

	input_mt_init_slots(ts->input_dev, ts->max_touch_num, 0);

	input_set_abs_params(ts->input_dev, ABS_MT_PRESSURE, 0, TOUCH_FORCE_NUM, 0, 0);    //pressure = TOUCH_FORCE_NUM

#if TOUCH_MAX_FINGER_NUM > 1
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);    //area = 255
#endif //TOUCH_MAX_FINGER_NUM > 1
	input_set_capability(ts->input_dev, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(ts->input_dev, EV_ABS, ABS_MT_POSITION_Y);
	touchscreen_parse_properties(ts->input_dev, true, &ts->prop);
	if (!ts->prop.max_x || !ts->prop.max_y) {
		NVT_ERR("touchscreen-size-x and touchscreen-size-y are required\n");
		ret = -EINVAL;
		goto err_input_register_device_failed;
	}

	sprintf(ts->phys, "input/ts");
	ts->input_dev->name = NVT_TS_NAME;
	ts->input_dev->phys = ts->phys;
	ts->input_dev->id.bustype = BUS_SPI;

	//---register input device---
	ret = input_register_device(ts->input_dev);
	if (ret) {
		NVT_ERR("register input device (%s) failed. ret=%d\n", ts->input_dev->name, ret);
		goto err_input_register_device_failed;
	}

	if (ts->pen_support) {
		//---allocate pen input device---
		ts->pen_input_dev = input_allocate_device();
		if (ts->pen_input_dev == NULL) {
			NVT_ERR("allocate pen input device failed\n");
			ret = -ENOMEM;
			goto err_pen_input_dev_alloc_failed;
		}

		//---set pen input device info.---
		ts->pen_input_dev->evbit[0] = BIT_MASK(EV_SYN) | BIT_MASK(EV_KEY) | BIT_MASK(EV_ABS);
		ts->pen_input_dev->keybit[BIT_WORD(BTN_TOUCH)] = BIT_MASK(BTN_TOUCH);
		ts->pen_input_dev->keybit[BIT_WORD(BTN_TOOL_PEN)] |= BIT_MASK(BTN_TOOL_PEN);
		//ts->pen_input_dev->keybit[BIT_WORD(BTN_TOOL_RUBBER)] |= BIT_MASK(BTN_TOOL_RUBBER);
		input_set_capability(ts->pen_input_dev, EV_KEY, BTN_STYLUS);
		input_set_capability(ts->pen_input_dev, EV_KEY, BTN_STYLUS2);
		ts->pen_input_dev->propbit[0] = BIT(INPUT_PROP_DIRECT);

		input_set_abs_params(ts->pen_input_dev, ABS_X, 0, ts->abs_x_max - 1, 0, 0);
		input_set_abs_params(ts->pen_input_dev, ABS_Y, 0, ts->abs_y_max - 1, 0, 0);
		input_set_abs_params(ts->pen_input_dev, ABS_PRESSURE, 0,
				     ts->pen_max_pressure, 0, 0);
		input_set_abs_params(ts->pen_input_dev, ABS_DISTANCE, 0, PEN_DISTANCE_MAX, 0, 0);
		input_set_abs_params(ts->pen_input_dev, ABS_TILT_X, PEN_TILT_MIN, PEN_TILT_MAX, 0, 0);
		input_set_abs_params(ts->pen_input_dev, ABS_TILT_Y, PEN_TILT_MIN, PEN_TILT_MAX, 0, 0);

		/*
		 * The pen is a second direct device on the same surface:
		 * give it the same axis orientation as the touch device.
		 */
		ts->pen_input_dev->dev.parent = &client->dev;
		touchscreen_parse_properties(ts->pen_input_dev, false,
					     &ts->pen_prop);

		/*
		 * Tablet users (libinput) need the size of the surface. Take
		 * it in the controller's axes, as touchscreen-size-x/y; a
		 * swapped axis spans the other physical dimension.
		 */
		if (ts->pen_prop.swap_x_y) {
			if (!device_property_read_u32(&client->dev,
						      "touchscreen-y-mm", &val) && val)
				input_abs_set_res(ts->pen_input_dev, ABS_X,
						  (ts->prop.max_y + 1) / val);
			if (!device_property_read_u32(&client->dev,
						      "touchscreen-x-mm", &val) && val)
				input_abs_set_res(ts->pen_input_dev, ABS_Y,
						  (ts->prop.max_x + 1) / val);
		} else {
			if (!device_property_read_u32(&client->dev,
						      "touchscreen-x-mm", &val) && val)
				input_abs_set_res(ts->pen_input_dev, ABS_X,
						  (ts->prop.max_x + 1) / val);
			if (!device_property_read_u32(&client->dev,
						      "touchscreen-y-mm", &val) && val)
				input_abs_set_res(ts->pen_input_dev, ABS_Y,
						  (ts->prop.max_y + 1) / val);
		}

		sprintf(ts->pen_phys, "input/pen");
		ts->pen_input_dev->name = NVT_PEN_NAME;
		ts->pen_input_dev->phys = ts->pen_phys;
		ts->pen_input_dev->id.bustype = BUS_SPI;

		//---register pen input device---
		ret = input_register_device(ts->pen_input_dev);
		if (ret) {
			NVT_ERR("register pen input device (%s) failed. ret=%d\n", ts->pen_input_dev->name, ret);
			goto err_pen_input_register_device_failed;
		}
	} /* if (ts->pen_support) */

	ts->gesture_input = devm_input_allocate_device(&client->dev);
	if (ts->gesture_input == NULL) {
		ret = -ENOMEM;
		goto err_gesture_input_failed;
	}
	ts->gesture_input->name = NVT_GESTURE_NAME;
	ts->gesture_input->id.bustype = BUS_SPI;
	input_set_capability(ts->gesture_input, EV_KEY, KEY_WAKEUP);
	ret = input_register_device(ts->gesture_input);
	if (ret) {
		NVT_ERR("register gesture input device failed. ret=%d\n", ret);
		goto err_gesture_input_failed;
	}
	device_init_wakeup(&client->dev,
			   device_property_read_bool(&client->dev, "wakeup-source"));

	//---set int-pin & request irq---
	client->irq = gpio_to_irq(ts->irq_gpio);
	if (nvt_nt36532_follower(ts) && client->irq < 0) {
		ret = client->irq;
		NVT_ERR("gpio_to_irq failed. ret=%d\n", ret);
		goto err_int_request_failed;
	}
	if (client->irq) {
		NVT_LOG("int_trigger_type=%d\n", ts->int_trigger_type);
		ts->irq_enabled = !nvt_nt36532_follower(ts);
		ret = request_threaded_irq(client->irq, NULL, nvt_ts_work_func,
				ts->int_trigger_type | IRQF_ONESHOT |
				(nvt_nt36532_follower(ts) ? IRQF_NO_AUTOEN : 0),
				NVT_SPI_NAME, ts);
		if (ret != 0) {
			NVT_ERR("request irq failed. ret=%d\n", ret);
			goto err_int_request_failed;
		}
		ts->irq_requested = true;
		if (!nvt_nt36532_follower(ts))
			nvt_irq_enable(false);
		NVT_LOG("request irq %d %s\n", client->irq,
			nvt_nt36532_follower(ts) ?
			"disabled until firmware is ready" :
			"using legacy cold-boot sequencing");
	}

	ts->ic_state = NVT_IC_INIT;
	ts->dev_pm_suspend = false;
	init_completion(&ts->dev_pm_suspend_completion);
	ts->pen_input_dev_enable = 0;

#if BOOT_UPDATE_FIRMWARE
	nvt_fwu_wq = alloc_workqueue("nvt_fwu_wq", WQ_UNBOUND | WQ_MEM_RECLAIM, 1);
	if (!nvt_fwu_wq) {
		NVT_ERR("nvt_fwu_wq create workqueue failed\n");
		ret = -ENOMEM;
		goto err_create_nvt_fwu_wq_failed;
	}
	INIT_DELAYED_WORK(&ts->nvt_fwu_work, Boot_Update_Firmware);
	// please make sure boot update start after display reset(RESX) sequence
	if (!nvt_nt36532_follower(ts))
		queue_delayed_work(nvt_fwu_wq, &ts->nvt_fwu_work, 0);
#endif

	ts->event_wq = alloc_workqueue("nvt-event-queue",
		WQ_UNBOUND | WQ_HIGHPRI | WQ_CPU_INTENSIVE, 1);
	if (!ts->event_wq) {
		NVT_ERR("Can not create work thread for suspend/resume!!");
		ret = -ENOMEM;
		goto err_alloc_work_thread_failed;
	}

	INIT_WORK(&ts->resume_work, nvt_resume_work);

	if (nvt_nt36532_follower(ts)) {
		/*
		 * Register only after every callback-visible resource exists.
		 * If the panel object is not registered yet, this is the sole
		 * allowed probe defer and it occurs before any follower SPI
		 * write or reset.
		 */
#if defined(CONFIG_DRM_PANEL)
		ts->panel_follower.funcs = &nt36xxx_nt36532_panel_follower_funcs;
		ret = drm_panel_add_follower(&client->dev,
					     &ts->panel_follower);
		if (ret) {
			NVT_ERR("failed to add panel follower: %d\n", ret);
			goto err_register_panel_follower_failed;
		}
		ts->panel_follower_registered = true;
#endif

		{
			bool queue_resume;

			spin_lock_irqsave(&ts->lifecycle_lock, flags);
			ts->resources_ready = true;
			queue_resume = ts->panel_on && !ts->stopping;
			spin_unlock_irqrestore(&ts->lifecycle_lock, flags);

			if (queue_resume)
				queue_work(ts->event_wq, &ts->resume_work);
		}
	} else {
		ts->touch_awake = true;
		nvt_irq_enable(true);
	}

	NVT_LOG("probe complete: follower=%u nt36532=%u panel_on=%u\n",
		ts->is_panel_follower, ts->nt36532, ts->panel_on);

	return 0;

err_register_panel_follower_failed:
err_alloc_work_thread_failed:
#if BOOT_UPDATE_FIRMWARE
	if (nvt_fwu_wq) {
		cancel_delayed_work_sync(&ts->nvt_fwu_work);
		destroy_workqueue(nvt_fwu_wq);
		nvt_fwu_wq = NULL;
	}
err_create_nvt_fwu_wq_failed:
#endif
	nvt_irq_enable(false);
	if (ts->irq_requested) {
		free_irq(client->irq, ts);
		ts->irq_requested = false;
	}
err_int_request_failed:
	device_init_wakeup(&client->dev, false);
err_gesture_input_failed:
	if (ts->pen_support) {
		input_unregister_device(ts->pen_input_dev);
		ts->pen_input_dev = NULL;
	}
err_pen_input_register_device_failed:
	if (ts->pen_support) {
		if (ts->pen_input_dev) {
			input_free_device(ts->pen_input_dev);
			ts->pen_input_dev = NULL;
		}
	}
err_pen_input_dev_alloc_failed:
	input_unregister_device(ts->input_dev);
	ts->input_dev = NULL;
err_input_register_device_failed:
	if (ts->input_dev) {
		input_free_device(ts->input_dev);
		ts->input_dev = NULL;
	}
err_input_dev_alloc_failed:
err_panelwait_failed:
err_chipvertrim_failed:
#if defined(CONFIG_DRM_PANEL)
	if (ts->panel_follower.panel) {
		drm_panel_remove_follower(&ts->panel_follower);
		ts->panel_follower.panel = NULL;
	}
#endif
	mutex_destroy(&ts->xbuf_lock);
	mutex_destroy(&ts->lock);
err_spi_setup:
err_ckeck_full_duplex:
	if (ts->rbuf) {
		kfree(ts->rbuf);
		ts->rbuf = NULL;
	}
err_malloc_rbuf:
	if (ts->xbuf) {
		kfree(ts->xbuf);
		ts->xbuf = NULL;
	}
err_malloc_xbuf:
	if (ts) {
		kfree(ts);
		ts = NULL;
	}
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen driver release function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static void nvt_ts_remove(struct spi_device *client)
{
	NVT_LOG("Removing driver...\n");

	nvt_unregister_panel_follower(ts);
	nvt_irq_enable(false);
	cancel_delayed_work_sync(&ts->pen_out_work);
	nvt_destroy_workqueues(ts);
	if (ts->irq_requested) {
		free_irq(client->irq, ts);
		ts->irq_requested = false;
	}
	mutex_destroy(&ts->pen_switch_lock);
	mutex_destroy(&ts->xbuf_lock);
	mutex_destroy(&ts->lock);

	if (ts->pen_support) {
		if (ts->pen_input_dev) {
			input_unregister_device(ts->pen_input_dev);
			ts->pen_input_dev = NULL;
		}
	}

	if (ts->input_dev) {
		input_unregister_device(ts->input_dev);
		ts->input_dev = NULL;
	}

	spi_set_drvdata(client, NULL);

	if (ts->rbuf) {
		kfree(ts->rbuf);
		ts->rbuf = NULL;
	}

	if (ts->xbuf) {
		kfree(ts->xbuf);
		ts->xbuf = NULL;
	}

	if (ts) {
		kfree(ts);
		ts = NULL;
	}

	return;
}

static void nvt_ts_shutdown(struct spi_device *client)
{
	NVT_LOG("Shutdown driver...\n");

	nvt_unregister_panel_follower(ts);
	nvt_irq_enable(false);
	cancel_delayed_work_sync(&ts->pen_out_work);
	nvt_destroy_workqueues(ts);
	mutex_destroy(&ts->pen_switch_lock);
}

/*******************************************************
Description:
	Novatek touchscreen driver suspend function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_suspend(struct device *dev)
{
	uint32_t i = 0;
	bool was_awake;

	was_awake = READ_ONCE(ts->touch_awake);
	if (!was_awake) {
		NVT_LOG("Touch is already suspend\n");
		return 0;
	}

	pm_stay_awake(dev);
	ts->ic_state = NVT_IC_SUSPEND_IN;

	nvt_irq_enable(false);

	mutex_lock(&ts->lock);

	NVT_LOG("start\n");

	nvt_set_touch_awake_state(ts, false);

	/*
	 * Enter gesture mode and keep the IRQ enabled only when wake-on-touch
	 * is enabled (the panel stays powered while blanked). Otherwise the
	 * panel rails are about to turn off and the IRQ must stay disabled.
	 */
	nvt_set_pen_type(false);
	if (device_may_wakeup(dev)) {
		ts->gesture = !nvt_cmd_store(NVT_CMD_GESTURE);
		NVT_LOG("gesture mode %s\n", ts->gesture ? "on" : "failed");
	} else {
		ts->gesture = false;
	}
	mutex_unlock(&ts->lock);

	/* release all touches */
	for (i = 0; i < ts->max_touch_num; i++) {
		input_mt_slot(ts->input_dev, i);
		input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0);
		input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
		input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, 0);
	}
	input_report_key(ts->input_dev, BTN_TOUCH, 0);
	input_sync(ts->input_dev);

	/* release pen event */
	mutex_lock(&ts->lock);
	release_pen_event();
	mutex_unlock(&ts->lock);

	msleep(50);

	if (ts->gesture)
		nvt_irq_enable(true);

	if (likely(ts->ic_state == NVT_IC_SUSPEND_IN))
		ts->ic_state = NVT_IC_SUSPEND_OUT;
	else
		NVT_ERR("IC state may error,caused by suspend/resume flow, please CHECK!!");

	NVT_LOG("end\n");
	pm_relax(dev);

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen driver resume function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_resume(struct device *dev)
{
	bool nt36532 = nvt_nt36532_follower(ts);
	bool hold_wake = ts->dev_pm_suspend;
	int32_t ret = 0;

	if (READ_ONCE(ts->touch_awake)) {
		NVT_LOG("Touch is already resume\n");
		return 0;
	}

	if (ts->fw_name == NULL) {
		NVT_ERR("fw has not been loaded and cannot be resume!\n");
		return 0;
	}

	if (nt36532 && !nvt_panel_resume_allowed(ts)) {
		NVT_LOG("panel is not ready for touch resume\n");
		return -EHOSTDOWN;
	}

	/* Keep every failure path quiescent before taking the SPI mutex. */
	nvt_irq_enable(false);

	if (hold_wake)
		pm_stay_awake(dev);

	mutex_lock(&ts->lock);
	if (nt36532 && !nvt_panel_is_on(ts)) {
		ret = -EHOSTDOWN;
		goto resume_fail;
	}

	ts->gesture = false;
	ts->ic_state = NVT_IC_RESUME_IN;
	ts->resume_count++;
	NVT_LOG("resume #%u start\n", ts->resume_count);

	if (nt36532) {
		/*
		 * The panel has already reset and initialized the shared TDDI.
		 * The follower may only use the HW-CRC download path, which is
		 * explicitly guaranteed not to issue a standalone engineering
		 * reset, and must fail closed for a later retry.
		 */
		ret = nvt_update_firmware_no_eng_reset(ts->fw_name);
		if (ret) {
			NVT_ERR("download firmware failed: %d\n", ret);
			goto resume_fail;
		}
		ret = nvt_check_fw_reset_state(RESET_STATE_REK);
		if (ret) {
			NVT_ERR("firmware did not reach ReK: %d\n", ret);
			goto resume_fail;
		}
		if (!nvt_panel_is_on(ts)) {
			ret = -EHOSTDOWN;
			goto resume_fail;
		}
		nvt_apply_pen_type();
		if (!nvt_commit_follower_awake(ts)) {
			ret = -EHOSTDOWN;
			goto resume_fail;
		}
	} else {
		// please make sure display reset(RESX) sequence and mipi dsi cmds sent before this
		if (nvt_update_firmware(ts->fw_name))
			NVT_ERR("download firmware failed, ignore check fw state\n");
		else {
			nvt_check_fw_reset_state(RESET_STATE_REK);
			nvt_apply_pen_type();
		}
		nvt_set_touch_awake_state(ts, true);
	}

	if (likely(ts->ic_state == NVT_IC_RESUME_IN)) {
		ts->ic_state = NVT_IC_RESUME_OUT;
	} else {
		NVT_ERR("IC state may error,caused by suspend/resume flow, please CHECK!!");
	}

	mutex_unlock(&ts->lock);

	if (!nt36532)
		nvt_irq_enable(true);

	NVT_LOG("resume #%u complete\n", ts->resume_count);

	if (hold_wake)
		pm_relax(dev);
	return 0;

resume_fail:
	ts->ic_state = NVT_IC_SUSPEND_OUT;
	mutex_unlock(&ts->lock);
	if (hold_wake)
		pm_relax(dev);
	NVT_ERR("resume failed closed: %d (IRQ off, touch stays suspended)\n", ret);
	return ret;
}


#if defined(CONFIG_DRM_PANEL)
static int nt36532_panel_prepared(struct drm_panel_follower *follower)
{
	struct nvt_ts_data *ts = container_of(follower, struct nvt_ts_data, panel_follower);
	unsigned long flags;

	spin_lock_irqsave(&ts->lifecycle_lock, flags);
	ts->panel_on = true;
	spin_unlock_irqrestore(&ts->lifecycle_lock, flags);

	NVT_LOG("nt36532 panel prepared\n");

	return 0;
}

/*
 * Run after the panel enable sequence (the DSI init writes reset the shared
 * TDDI MCU), so the firmware download must not overlap it.
 */
static int nt36532_panel_enabled(struct drm_panel_follower *follower)
{
	struct nvt_ts_data *ts = container_of(follower, struct nvt_ts_data, panel_follower);
	unsigned long flags;
	bool queue_resume;

	spin_lock_irqsave(&ts->lifecycle_lock, flags);
	ts->panel_on = true;
	queue_resume = ts->resources_ready && !ts->stopping;
	spin_unlock_irqrestore(&ts->lifecycle_lock, flags);

	NVT_LOG("nt36532 panel enabled\n");

	if (queue_resume)
		queue_work(ts->event_wq, &ts->resume_work);

	return 0;
}

/*
 * The display disable path sends display off and enter sleep to the shared
 * TDDI, resetting the touch MCU. Suspend touch first, as stock does, so no
 * frame (0xFD) or pen command reaches the MCU after it has stopped.
 */
static int nt36532_panel_disabling(struct drm_panel_follower *follower)
{
	struct nvt_ts_data *ts = container_of(follower, struct nvt_ts_data, panel_follower);
	unsigned long flags;
	bool resources_ready;

	spin_lock_irqsave(&ts->lifecycle_lock, flags);
	ts->panel_on = false;
	resources_ready = ts->resources_ready;
	spin_unlock_irqrestore(&ts->lifecycle_lock, flags);

	NVT_LOG("nt36532 panel disabling\n");

	if (ts->event_wq)
		cancel_work_sync(&ts->resume_work);

	if (!resources_ready)
		return 0;
	return nvt_ts_suspend(&ts->client->dev);
}

static int nt36532_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct nvt_ts_data *ts = container_of(follower, struct nvt_ts_data, panel_follower);
	unsigned long flags;
	bool resources_ready;

	spin_lock_irqsave(&ts->lifecycle_lock, flags);
	ts->panel_on = false;
	resources_ready = ts->resources_ready;
	spin_unlock_irqrestore(&ts->lifecycle_lock, flags);

	NVT_LOG("nt36532 panel unpreparing\n");

	/* The callback is the barrier before the panel's physical reset. */
	if (ts->event_wq)
		cancel_work_sync(&ts->resume_work);

	if (!resources_ready)
		return 0;
	return nvt_ts_suspend(&ts->client->dev);
}

static struct drm_panel_follower_funcs nt36xxx_nt36532_panel_follower_funcs = {
	.panel_prepared = nt36532_panel_prepared,
	.panel_enabled = nt36532_panel_enabled,
	.panel_disabling = nt36532_panel_disabling,
	.panel_unpreparing = nt36532_panel_unpreparing,
};

static int panel_prepared(struct drm_panel_follower *follower)
{
	struct nvt_ts_data *ts = container_of(follower, struct nvt_ts_data, panel_follower);

	ts->panel_on = true;

	if (!ts->event_wq)
		return 0;

	flush_workqueue(ts->event_wq);
	queue_work(ts->event_wq, &ts->resume_work);

	return 0;
}

static int panel_unpreparing(struct drm_panel_follower *follower)
{
	struct nvt_ts_data *ts = container_of(follower, struct nvt_ts_data, panel_follower);

	ts->panel_on = false;

	if (ts->event_wq)
		flush_workqueue(ts->event_wq);
	return nvt_ts_suspend(&ts->client->dev);
}

/*
 * The firmware takes the gesture command only while the display still runs:
 * after sleep-in it may leave it pending. Stock suspends touch before the LCD
 * for the same reason.
 */
static int panel_disabling(struct drm_panel_follower *follower)
{
	return panel_unpreparing(follower);
}

static struct drm_panel_follower_funcs nt36xxx_panel_follower_funcs = {
	.panel_prepared = panel_prepared,
	.panel_unpreparing = panel_unpreparing,
	.panel_disabling = panel_disabling,
};
#endif

static ssize_t pen_type_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	return sysfs_emit(buf, "%u\n", ts->pen_type);
}

static ssize_t pen_type_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	unsigned int type;
	int ret;

	ret = kstrtouint(buf, 0, &type);
	if (ret)
		return ret;
	if (type >= ARRAY_SIZE(nvt_pen_type_cmds))
		return -EINVAL;

	mutex_lock(&ts->lock);
	ts->pen_type = type;
	/* Otherwise the firmware is told when it runs again, at resume. */
	if (READ_ONCE(ts->touch_awake))
		ret = nvt_apply_pen_type();
	mutex_unlock(&ts->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(pen_type);

/* "<seq> <type> <len> <payload hex>": the last OPP uplink frame. */
static ssize_t pen_uplink_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	ssize_t n;
	int i;

	mutex_lock(&ts->pen_uplink_lock);
	n = sysfs_emit(buf, "%u %u %u", ts->pen_uplink_seq,
		       ts->pen_uplink_type, ts->pen_uplink_len);
	for (i = 0; i < ts->pen_uplink_len; i++)
		n += sysfs_emit_at(buf, n, "%s%02x", i ? "" : " ",
				   ts->pen_uplink_data[i]);
	n += sysfs_emit_at(buf, n, "\n");
	mutex_unlock(&ts->pen_uplink_lock);

	return n;
}
static DEVICE_ATTR_RO(pen_uplink);

/* With ts->lock held: extended command 0x40, value in bits 7..5. */
static int32_t nvt_pen_opp_cmd(unsigned int value, uint8_t opcode)
{
	const uint8_t cmd[3] = { NVT_CMD_EXT, NVT_EXT_OPP,
				 ((value & 0x07) << 5) | (opcode & 0x1f) };

	return nvt_cmd_write(cmd, 3);
}

static const struct {
	const char *word;
	uint8_t opcode;
} nvt_pen_downlinks[] = {
	{ "con_sta", 0x00 },
	{ "cfg_id", 0x01 },
	{ "timing_ack", 0x02 },
	{ "hopfrq_ack", 0x03 },
	{ "pen_info", 0x08 },
};

/*
 * OPP downlink commands, one per write: "req_cfg" (the enable again, which
 * restarts the handshake), "con_sta|cfg_id|timing_ack|hopfrq_ack|pen_info
 * <0..7>", "size_info <six bytes>" and "press <0|1>" (sent on change).
 */
static ssize_t pen_downlink_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	unsigned int a[6] = { 0 };
	char word[16];
	bool fresh;
	int32_t ret = -EINVAL;
	int n, i;

	n = sscanf(buf, "%15s %u %u %u %u %u %u", word,
		   &a[0], &a[1], &a[2], &a[3], &a[4], &a[5]);
	if (n < 1)
		return -EINVAL;

	mutex_lock(&ts->lock);
	if (!READ_ONCE(ts->touch_awake) || ts->gesture) {
		ret = -EAGAIN;
		goto out;
	}

	if (!strcmp(word, "req_cfg")) {
		ret = nvt_set_pen_type(true);
		goto out;
	}

	mutex_lock(&ts->pen_uplink_lock);
	fresh = ts->pen_uplink_fresh;
	mutex_unlock(&ts->pen_uplink_lock);
	if (!fresh) {
		dev_dbg(dev, "pen downlink %s refused: no uplink frame since the enable\n",
			word);
		ret = -ENODATA;
		goto out;
	}

	for (i = 0; i < ARRAY_SIZE(nvt_pen_downlinks); i++) {
		if (!strcmp(word, nvt_pen_downlinks[i].word)) {
			if (n >= 2)
				ret = nvt_pen_opp_cmd(a[0], nvt_pen_downlinks[i].opcode);
			goto out;
		}
	}

	if (!strcmp(word, "size_info") && n == 7) {
		const uint8_t cmd[9] = { NVT_CMD_EXT, NVT_EXT_OPP, (1 << 5) | 0x04,
					 a[0], a[1], a[2], a[3], a[4], a[5] };

		ret = nvt_cmd_write(cmd, sizeof(cmd));
	} else if (!strcmp(word, "press") && n >= 2) {
		bool press = a[0] != 0;

		ret = 0;
		if (ts->pen_press != press) {
			ret = nvt_pen_opp_cmd(press, 0x07);
			if (!ret)
				ts->pen_press = press;
		}
	}
out:
	mutex_unlock(&ts->lock);
	if (!ret)
		dev_dbg(dev, "pen downlink %s %u\n", word, a[0]);
	return ret ?: count;
}
static DEVICE_ATTR_WO(pen_downlink);

/*
 * Pen state from the pen's Bluetooth link: "pressure <0..max>" replaces the
 * controller's pressure while the tip touches, "button <1|2> <0|1>" is
 * reported at once while the pen is in range and kept in every frame until
 * released. Both are cleared when the pen leaves.
 */
static ssize_t pen_input_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	unsigned int a = 0, b = 0;
	char word[16];
	int n;

	n = sscanf(buf, "%15s %u %u", word, &a, &b);
	if (n < 2)
		return -EINVAL;

	mutex_lock(&ts->lock);
	if (!strcmp(word, "pressure")) {
		ts->pen_inject_pressure = min(a, ts->pen_max_pressure);
		ts->pen_inject_valid = true;
	} else if (!strcmp(word, "button") && n == 3 && (a == 1 || a == 2)) {
		ts->pen_inject_btn[a - 1] = !!b;
		/*
		 * Out of range the change waits for the frame that brings the
		 * pen back: libinput releases a tool's buttons when it leaves
		 * proximity and takes no button event while it is out.
		 */
		if (ts->pen_in_prox) {
			input_report_key(ts->pen_input_dev,
					 a == 1 ? BTN_STYLUS : BTN_STYLUS2, !!b);
			input_sync(ts->pen_input_dev);
		}
	} else {
		count = -EINVAL;
	}
	mutex_unlock(&ts->lock);

	return count;
}
static DEVICE_ATTR_WO(pen_input);

static struct attribute *nvt_attrs[] = {
	&dev_attr_pen_type.attr,
	&dev_attr_pen_uplink.attr,
	&dev_attr_pen_downlink.attr,
	&dev_attr_pen_input.attr,
	NULL
};

static umode_t nvt_attr_visible(struct kobject *kobj, struct attribute *attr,
				int n)
{
	if (!ts || !ts->pen_type_dt)
		return 0;
	if (attr != &dev_attr_pen_type.attr && !ts->pen_opp)
		return 0;
	return attr->mode;
}

static const struct attribute_group nvt_group = {
	.attrs = nvt_attrs,
	.is_visible = nvt_attr_visible,
};
__ATTRIBUTE_GROUPS(nvt);

static const struct spi_device_id nvt_ts_id[] = {
	{ NVT_SPI_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, nvt_ts_id);

#ifdef CONFIG_OF
static struct of_device_id nvt_match_table[] = {
	{ .compatible = "novatek,NVT-ts-spi",},
	{ },
};
MODULE_DEVICE_TABLE(of, nvt_match_table);
#endif

#ifdef CONFIG_PM
static int nvt_pm_suspend(struct device *dev)
{
	NVT_LOG("system enters into pm_suspend");
	if (ts->event_wq)
		flush_workqueue(ts->event_wq);
	ts->dev_pm_suspend = true;
	reinit_completion(&ts->dev_pm_suspend_completion);
	ts->irq_wake = ts->gesture && device_may_wakeup(dev) &&
		       !enable_irq_wake(ts->client->irq);
	NVT_LOG("system enters into pm_suspend2");
	return 0;
}

static int nvt_pm_resume(struct device *dev)
{
	NVT_LOG("system resume from pm_suspend");
	if (ts->irq_wake) {
		disable_irq_wake(ts->client->irq);
		ts->irq_wake = false;
	}
	ts->dev_pm_suspend = false;
	complete(&ts->dev_pm_suspend_completion);
	NVT_LOG("system resume from pm_suspend2");
	return 0;
}

static const struct dev_pm_ops nvt_dev_pm_ops = {
	.suspend = nvt_pm_suspend,
	.resume = nvt_pm_resume,
};
#endif

static struct spi_driver nvt_spi_driver = {
	.probe		= nvt_ts_probe,
	.remove		= nvt_ts_remove,
	.shutdown	= nvt_ts_shutdown,
	.id_table	= nvt_ts_id,
	.driver = {
		.name	= NVT_SPI_NAME,
		.owner	= THIS_MODULE,
		.dev_groups = nvt_groups,
#ifdef CONFIG_OF
		.of_match_table = nvt_match_table,
#endif
#ifdef CONFIG_PM
		.pm = &nvt_dev_pm_ops,
#endif
	},
};

module_spi_driver(nvt_spi_driver);

MODULE_DESCRIPTION("Novatek Touchscreen Driver");
MODULE_LICENSE("GPL");

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef __ESE_COLD_RESET_H
#define __ESE_COLD_RESET_H

#include <linux/nfc/sn_uapi.h>

#define MAX_BUFF_SIZE 264

/* ESE_COLD_RESET MACROS */
#define COLD_RESET_CMD_LEN		3
#define COLD_RESET_RSP_LEN		4
#define COLD_RESET_PROT_CMD_LEN		4
#define COLD_RESET_PROT_RSP_LEN		4
#define PROP_NCI_CMD_GID		0x2F
#define COLD_RESET_CMD_PL_LEN		0x00
#define COLD_RESET_PROT_CMD_PL_LEN	0x01
#define PROP_NCI_RSP_GID		0x4F
#define COLD_RESET_OID			0x1E
#define COLD_RESET_PROT_OID		0x1F


/* Features specific Parameters */
struct cold_reset {
	wait_queue_head_t read_wq;
	char *cmd_buf;
	uint16_t cmd_len;
	uint16_t rsp_len;
	/* Source of last ese protection command */
	uint8_t last_src_ese_prot;
	uint8_t status;
	/* Is cold reset protection enabled */
	bool is_crp_en;
	bool rsp_pending;
	/* Is NFC enabled from UI */
	bool is_nfc_enabled;
	bool is_nfc_read_pending;
};

struct nfc_dev;
int ese_cold_reset_ioctl(struct nfc_dev *nfc_dev, unsigned long arg);
int read_cold_reset_rsp(struct nfc_dev *nfc_dev, char *header);

#endif

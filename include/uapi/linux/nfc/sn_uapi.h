/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/******************************************************************************
 * Copyright (C) 2015, The Linux Foundation. All rights reserved.
 * Copyright (C) 2019-2022 NXP
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 ******************************************************************************/

#ifndef _UAPI_LINUX_NFC_SN_UAPI_H
#define _UAPI_LINUX_NFC_SN_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>
#include <linux/nfc/nfcinfo.h>

/*
 * Legacy Android HAL ioctls. NFC_MAGIC is an alias of NFCC_MAGIC.
 *
 * The command numbers and their encodings are kept for compatibility with
 * the Android HAL. Except for NFC_GET_GPIO_STATUS, the legacy commands that
 * use _IOW/_IOR take an immediate 32-bit integer in the ioctl() third
 * argument, not a userspace pointer. NFC_GET_GPIO_STATUS copies a __u32 to
 * the userspace pointer passed as the third argument.
 */
#define NFC_MAGIC			NFCC_MAGIC

#define NFC_SET_PWR			_IOW(NFC_MAGIC, 0x01, __u32)
#define ESE_SET_PWR			_IOW(NFC_MAGIC, 0x02, __u32)
#define ESE_GET_PWR			_IOR(NFC_MAGIC, 0x03, __u32)
#define NFC_SET_RESET_READ_PENDING	_IOW(NFC_MAGIC, 0x04, __u32)
#define NFC_GET_GPIO_STATUS		_IOR(NFC_MAGIC, 0x05, __u32)
/*
 * Reserved for the vendor secure-peripheral feature. It is only handled when
 * the driver is built with NFC_SECURE_PERIPHERAL_ENABLED and returns
 * -ENOIOCTLCMD otherwise.
 */
#define NFC_SECURE_ZONE			_IOW(NFC_MAGIC, 0x0A, __u32)

/* Argument types for struct ese_ioctl_arg::type */
enum ese_ioctl_arg_type {
	ESE_ARG_TYPE_COLD_RESET = 0,
};

/* ESE_COLD_RESET ioctl origin, max 4 are supported */
enum ese_cold_reset_origin {
	ESE_COLD_RESET_ORIGIN_ESE = 0,
	ESE_COLD_RESET_ORIGIN_NFC,
	ESE_COLD_RESET_ORIGIN_OTHER = 0x20,
	ESE_COLD_RESET_ORIGIN_NONE = 0xFF,
};

/* ESE_COLD_RESET ioctl sub commands, max 8 are supported */
enum ese_cold_reset_sub_cmd {
	ESE_COLD_RESET_DO = 0,
	ESE_COLD_RESET_PROTECT_EN,
	ESE_COLD_RESET_PROTECT_DIS,
};

/* Data passed in the buffer described by struct ese_ioctl_arg::buf */
struct ese_cold_reset_arg {
	__u8 src;
	__u8 sub_cmd;
	__u16 rfu;
};

/*
 * Argument buffer passed to ESE_COLD_RESET.
 *
 * buf points to a struct ese_cold_reset_arg in userspace and buf_size must
 * be its size. reserved must be zero. The historical _IOWR encoding is kept
 * for Android HAL compatibility even though the driver returns the result
 * directly from ioctl() and does not copy data back.
 */
struct ese_ioctl_arg {
	__aligned_u64 buf;
	__u32 buf_size;
	__u8 type;
	__u8 reserved[3];
};

#define ESE_COLD_RESET _IOWR(NFCC_MAGIC, 0x08, struct ese_ioctl_arg)

#endif

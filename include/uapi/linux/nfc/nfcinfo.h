/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Copyright (c) 2018-2020 The Linux Foundation. All rights reserved.
 */

#ifndef _UAPI_LINUX_NFC_NFCINFO_H
#define _UAPI_LINUX_NFC_NFCINFO_H

#include <linux/ioctl.h>
#include <linux/types.h>

/*
 * NXP SNxxx NCI driver ioctl magic. This number is inherited from the
 * Android vendor driver and is reserved in
 * Documentation/userspace-api/ioctl/ioctl-number.rst.
 */
#define NFCC_MAGIC 0xE9

/*
 * NFC controller firmware and hardware information.
 *
 * The fields of nqx_uinfo are CPU-endian. Userspace that needs a stable
 * byte layout should use a struct nqx_devinfo buffer.
 */
struct nqx_devinfo {
	__u8 chip_type;
	__u8 rom_version;
	__u8 fw_major;
	__u8 fw_minor;
};

union nqx_uinfo {
	__u32 i;
	struct nqx_devinfo info;
};

/*
 * Legacy Android HAL ioctl. The command uses the historical _IOW encoding
 * and returns the controller information word directly as the ioctl()
 * return value; arg is ignored. New interfaces must not use this convention.
 */
#define NFCC_GET_INFO _IOW(NFCC_MAGIC, 0x09, __u32)

#endif

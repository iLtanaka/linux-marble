/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_FPC_QSEE_H
#define _UAPI_LINUX_FPC_QSEE_H

#include <linux/ioctl.h>
#include <linux/types.h>

/*
 * /dev/fpc_qsee: one command page to the FPC1020 trusted application this
 * driver loaded, its reset line, and its interrupt. The command block starts
 * with {u32 group, u32 cmd, i32 status}; the rest is the command's own.
 *
 * /dev/fpc_qsee_listener: the file-service callbacks the same application
 * makes while it loads or stores its template database. read() returns
 * struct fpc_qsee_listener_hdr followed by the request, write() returns
 * struct fpc_qsee_listener_reply followed by the answer. Both nodes are
 * root-only and exist only while the driver is bound.
 */
#define FPC_QSEE_PAGE_SIZE 4096
#define FPC_QSEE_LISTENER_SIZE 20480

struct fpc_qsee_cmd {
	__u32 size;
	__s32 status;
	__u8 data[FPC_QSEE_PAGE_SIZE];
};

struct fpc_qsee_irq {
	__u32 timeout_ms;
	__s32 pending;
};

struct fpc_qsee_reset {
	__u32 assert;
};

struct fpc_qsee_listener_hdr {
	__u32 id;
	__u32 size;
};

struct fpc_qsee_listener_reply {
	__u32 id;
	__s32 status;
};

#define FPC_QSEE_IOC_MAGIC	0xBB
#define FPC_QSEE_IOC_CMD	_IOWR(FPC_QSEE_IOC_MAGIC, 0x01, struct fpc_qsee_cmd)
#define FPC_QSEE_IOC_WAIT_IRQ	_IOWR(FPC_QSEE_IOC_MAGIC, 0x02, struct fpc_qsee_irq)
#define FPC_QSEE_IOC_RESET	_IOW(FPC_QSEE_IOC_MAGIC, 0x03, struct fpc_qsee_reset)

#endif /* _UAPI_LINUX_FPC_QSEE_H */

/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_QSEECOM_H
#define _UAPI_LINUX_QCOM_QSEECOM_H

#include <linux/ioctl.h>
#include <linux/types.h>

/*
 * /dev/qseecom_app: root-only userspace bridge to preloaded Qualcomm QSEECOM
 * trusted applications and QSEECOM listener callbacks (e.g. RPMB / GPFS).
 */
#define QCOM_QSEECOM_IOC_MAGIC		0x97
#define QCOM_QSEECOM_APP_NAME_MAX	64
#define QCOM_QSEECOM_MAX_SEND_BUF	(64 * 1024)
#define QCOM_QSEECOM_MAX_LISTENER_BUF	(1024 * 1024)

struct qcom_qseecom_lookup {
	char name[QCOM_QSEECOM_APP_NAME_MAX];
	__u32 app_id;
	__u32 reserved;
};

struct qcom_qseecom_send {
	__u32 app_id;
	__u32 req_len;
	__u32 rsp_len;
	__u32 reserved;
	__u64 req_ptr;
	__u64 rsp_ptr;
};

struct qcom_qseecom_listener_reg {
	__u32 listener_id;
	__u32 buf_size;
};

struct qcom_qseecom_listener_buf {
	__u64 buf_ptr;
	__u32 buf_size;
	__s32 status;
};

#define QCOM_QSEECOM_IOC_LOOKUP \
	_IOWR(QCOM_QSEECOM_IOC_MAGIC, 1, struct qcom_qseecom_lookup)
#define QCOM_QSEECOM_IOC_SEND \
	_IOWR(QCOM_QSEECOM_IOC_MAGIC, 2, struct qcom_qseecom_send)
#define QCOM_QSEECOM_IOC_REGISTER_LISTENER \
	_IOW(QCOM_QSEECOM_IOC_MAGIC, 3, struct qcom_qseecom_listener_reg)
#define QCOM_QSEECOM_IOC_LISTENER_WAIT \
	_IOWR(QCOM_QSEECOM_IOC_MAGIC, 4, struct qcom_qseecom_listener_buf)
#define QCOM_QSEECOM_IOC_LISTENER_REPLY \
	_IOW(QCOM_QSEECOM_IOC_MAGIC, 5, struct qcom_qseecom_listener_buf)

#endif /* _UAPI_LINUX_QCOM_QSEECOM_H */

/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Low-Power Island (LPI) hostless graph and module event UAPI for q6apm.
 */
#ifndef _UAPI_SOUND_Q6APM_LPI_H
#define _UAPI_SOUND_Q6APM_LPI_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define Q6APM_LPI_MAX_SUBGRAPHS		16
#define Q6APM_LPI_MAX_EVENT_DATA	512
#define Q6APM_LPI_MAX_BLOB_SIZE		(512 * 1024)

struct q6apm_lpi_open {
	__u32 sample_rate;
	__u32 channels;
	__u32 num_sub_graphs;
	__u32 sub_graph_ids[Q6APM_LPI_MAX_SUBGRAPHS];
	__u64 payload_ptr;
	__u32 payload_size;
	__u32 reserved;
};

struct q6apm_lpi_blob {
	__u32 destination;
	__u32 payload_size;
	__u64 payload_ptr;
};

struct q6apm_lpi_event_reg {
	__u32 module_iid;
	__u32 event_id;
	__u32 is_register;
	__u32 cfg_size;
	__u64 cfg_ptr;
};

struct q6apm_lpi_event {
	__u32 module_iid;
	__u32 event_id;
	__u32 payload_size;
	__u32 reserved;
	__u64 timestamp_ns;
	__u8 payload[Q6APM_LPI_MAX_EVENT_DATA];
};

#define Q6APM_LPI_IOC_OPEN		_IOW('L', 1, struct q6apm_lpi_open)
#define Q6APM_LPI_IOC_SET_CFG		_IOW('L', 2, struct q6apm_lpi_blob)
#define Q6APM_LPI_IOC_REGISTER_CFG	_IOW('L', 3, struct q6apm_lpi_blob)
#define Q6APM_LPI_IOC_REGISTER_EVENT	_IOW('L', 4, struct q6apm_lpi_event_reg)
#define Q6APM_LPI_IOC_PREPARE		_IO('L', 5)
#define Q6APM_LPI_IOC_START		_IO('L', 6)
#define Q6APM_LPI_IOC_STOP		_IO('L', 7)
#define Q6APM_LPI_IOC_CLOSE		_IO('L', 8)

#endif /* _UAPI_SOUND_Q6APM_LPI_H */

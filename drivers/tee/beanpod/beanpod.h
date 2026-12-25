/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Microtrust Beanpod iSEE TEE driver internal definitions.
 *
 * Based on the Microtrust teei/300 kernel driver for MT6877.
 */
#ifndef _BEANPOD_TEE_H_
#define _BEANPOD_TEE_H_

#include <linux/arm_ffa.h>
#include <linux/arm-smccc.h>
#include <linux/completion.h>
#include <linux/cpuhotplug.h>
#include <linux/ioctl.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/tee_core.h>
#include <linux/types.h>

/* SMC ID construction (matching Microtrust teei/400 signed 32-bit sign-ext) */
#define BEANPOD_SMC_ID(f, w, t, fn) \
	((u64)(s64)(s32)(((u32)(f) << 31) | ((u32)(w) << 30) | \
			 ((u32)(t) << 24) | (u32)(fn)))

#define SMC_CALL_INTERRUPTED_IRQ	0x54

/* Non-secure fast calls (TOS service 2 = 52) */
#define N_INIT_T_FC_BUF			BEANPOD_SMC_ID(1, 0, 52, 2)
#define N_INIT_T_BOOT_STAGE1		BEANPOD_SMC_ID(1, 0, 52, 7)
#define N_SWITCH_CORE			BEANPOD_SMC_ID(1, 0, 52, 8)
#define N_GET_NON_IRQ_NUM		BEANPOD_SMC_ID(1, 0, 52, 9)
#define N_GET_SE_OS_STATE		BEANPOD_SMC_ID(1, 0, 52, 10)
#define N_ADD_TRIGGER_IRQ_COUNT		BEANPOD_SMC_ID(1, 0, 52, 12)
#define N_GET_RESERVED_MEM_SIZE		BEANPOD_SMC_ID(1, 0, 52, 13)
#define N_GET_RESERVED_MEM_PADDR	BEANPOD_SMC_ID(1, 0, 52, 14)

/* Non-secure standard calls (TOS service 3 = 53) */
#define NT_SCHED_T			BEANPOD_SMC_ID(0, 0, 53, 0)
#define N_INVOKE_T_NQ			BEANPOD_SMC_ID(0, 0, 53, 2)
#define N_ACK_T_LOAD_IMG		BEANPOD_SMC_ID(0, 0, 53, 7)

/* Virtual IRQ numbers returned by N_GET_NON_IRQ_NUM */
#define BEANPOD_SOTER_ERROR_IRQ		276
#define BEANPOD_LOAD_IMG_IRQ		281
#define BEANPOD_SWITCH_IRQ		282
#define BEANPOD_BOOT_IRQ		283
#define BEANPOD_SCHED_IRQ		284

/* Notify queue commands */
#define TEEI_CREAT_FDRV			0x40
#define TEEI_CREAT_BDRV			0x41
#define TEEI_LOAD_TEE			0x42
#define NEW_CAPI_CALL			0x43
#define TEEI_BDRV_CALL			0x44
#define TEEI_FDRV_CALL			0x45
#define TEEI_SCHED_CALL			0x46

/* Backward driver service IDs */
#define REETIME_SYS_NO			0x07
#define VFS_SYS_NO			0x08

/* Soter CAPI sub-commands in NQ entry */
#define NQ_CMD_CLIENT_API_REQUEST	0
#define NQ_CMD_REGISTER_SHM_POOL	2

/* Buffer sizes */
#define BEANPOD_VFS_SIZE		0x80000
#define BEANPOD_NQ_SIZE			0x1000
#define BEANPOD_NQ_BLOCK_SIZE		64
#define BEANPOD_NQ_MAX_COUNT		(BEANPOD_NQ_SIZE / BEANPOD_NQ_BLOCK_SIZE - 1)
#define BEANPOD_TZ_LOG_SIZE		(PAGE_SIZE * 64)
#define BEANPOD_TZ_LINE_SIZE		256

/* Control device ioctls (/dev/beanpod_ctl) */
#define BEANPOD_IOC_MAGIC		'T'
#define BEANPOD_IOC_INIT		_IO(BEANPOD_IOC_MAGIC, 0x10)

/* OP-TEE style message format used by Beanpod Soter CAPI */
#define SOTER_MSG_ATTR_TYPE_NONE		0x0
#define SOTER_MSG_ATTR_TYPE_VALUE_INPUT		0x1
#define SOTER_MSG_ATTR_TYPE_VALUE_OUTPUT	0x2
#define SOTER_MSG_ATTR_TYPE_VALUE_INOUT		0x3
#define SOTER_MSG_ATTR_TYPE_TMEM_INPUT		0x9
#define SOTER_MSG_ATTR_TYPE_TMEM_OUTPUT		0xa
#define SOTER_MSG_ATTR_TYPE_TMEM_INOUT		0xb
#define SOTER_MSG_ATTR_TYPE_MASK		GENMASK(7, 0)
#define SOTER_MSG_ATTR_META			BIT(8)
#define SOTER_MSG_ATTR_CACHE_SHIFT		16
#define SOTER_MSG_ATTR_CACHE_PREDEFINED		0

#define SOTER_MSG_CMD_OPEN_SESSION		0
#define SOTER_MSG_CMD_INVOKE_COMMAND		1
#define SOTER_MSG_CMD_CLOSE_SESSION		2

#define SOTER_TEEC_SUCCESS			0x00000000
#define SOTER_TEEC_ERROR_COMMUNICATION		0xFFFF000E
#define SOTER_TEEC_ORIGIN_COMMS			0x00000002

struct soter_msg_param_tmem {
	u64 buf_ptr;
	u64 size;
	u64 shm_ref;
};

struct soter_msg_param_value {
	u64 a;
	u64 b;
	u64 c;
};

struct soter_msg_param {
	u64 attr;
	union {
		struct soter_msg_param_tmem tmem;
		struct soter_msg_param_value value;
	} u;
};

struct soter_msg_arg {
	u32 cmd;
	u32 func;
	u32 session;
	u32 cancel_id;
	u32 pad;
	u32 ret;
	u32 ret_origin;
	u32 num_params;
	struct soter_msg_param params[];
};

#define SOTER_MSG_GET_ARG_SIZE(num_params) \
	(sizeof(struct soter_msg_arg) + \
	 sizeof(struct soter_msg_param) * (num_params))

struct beanpod_nq_head {
	u64 nq_type;
	u64 max_count;
	u64 put_index;
	u64 reserve[5];
};

struct beanpod_nq_entry {
	u64 cmd_id;
	u64 sub_cmd_id;
	u64 block_p;
	u64 param[5];
};

struct beanpod_log_rb {
	u32 alloc;
	u32 put;
	u32 sz;
	char data[];
} __packed;

struct beanpod_priv {
	struct device *dev;
	struct ffa_device *ffa_dev;
	int ut_irq;
	atomic_t ffa_irq_in;
	atomic_t ffa_irq_out;

	/* Reserved shared memory pool for Soter CAPI */
	phys_addr_t shm_pa;
	size_t shm_size;
	u64 shm_handle;
	void *shm_va;
	struct tee_shm_pool *pool;
	struct tee_device *teedev;

	/* Notify queue buffers (3 x 4 KiB contiguous in ZONE_DMA) */
	void *nq_base;
	void *nt_t_buf;
	void *t_nt_buf;
	void *nt_t_bdrv_buf;
	u64 nq_get;
	u64 nq_check_idx;
	u64 bdrv_check_idx;
	struct mutex nq_lock;

	/* Backward VFS shared buffer (512 KiB in ZONE_DMA) */
	void *vfs_buf;
	void *cur_vfs_buf;
	struct completion vfs_rd_comp;
	struct completion vfs_wr_comp;
	struct mutex vfs_lock;
	atomic_t vfs_opened;
	bool vfs_waiting;

	/* TZ log ring buffer (256 KiB in ZONE_DMA) */
	struct page *log_pages;
	struct beanpod_log_rb *log_rb;
	u32 log_get;
	u32 log_read_get;
	struct mutex log_read_lock;
	spinlock_t log_lock;
	char log_line[BEANPOD_TZ_LINE_SIZE];
	struct completion log_comp;

	/* Boot and CAPI state */
	struct mutex init_lock;
	struct completion boot_comp;
	struct completion pm_comp;
	struct completion shm_ready;
	atomic_t capi_ready;
	bool teei_ready;
	bool stage1_done;
	bool soter_error;

	/* Switch and backward-driver worker threads */
	struct task_struct *switch_task;
	struct task_struct *bdrv_task;
	struct task_struct *log_task;
	struct completion switch_comp;
	struct completion bdrv_comp;
	struct list_head switch_queue;
	struct list_head bdrv_queue;
	struct mutex switch_queue_lock;
	struct mutex bdrv_queue_lock;

	/* CPU affinity tracking */
	bool is_arm82;
	int current_cpu;
	enum cpuhp_state cpuhp_state;

	/* Userspace control and VFS misc devices */
	struct miscdevice ctl_misc;
	struct miscdevice vfs_misc;
};

static inline long beanpod_smc_raw(struct beanpod_priv *bp, u64 fid,
				   u64 a0, u64 a1, u64 a2)
{
	if (IS_ENABLED(CONFIG_ARM_FFA_TRANSPORT) && bp && bp->ffa_dev) {
		struct ffa_send_direct_data data = {
			.data0 = (u32)fid,
			.data1 = a0,
			.data2 = a1,
			.data3 = a2,
		};
		int rc;

		rc = bp->ffa_dev->ops->msg_ops->sync_send_receive(bp->ffa_dev,
								  &data);
		return rc ? rc : (long)data.data0;
	}

	{
		struct arm_smccc_res res;

		arm_smccc_smc(fid, a0, a1, a2, 0, 0, 0, 0, &res);
		return res.a0;
	}
}

int beanpod_ffa_share(struct beanpod_priv *bp, struct page *page,
		      size_t size, u64 *handle);
int beanpod_forward_call(struct beanpod_priv *bp, u64 cmd,
			 u64 cmd_addr, u64 size);
int beanpod_soter_init(struct beanpod_priv *bp);
void beanpod_soter_exit(struct beanpod_priv *bp);
int beanpod_soter_register_shm(struct beanpod_priv *bp);

#endif /* _BEANPOD_TEE_H_ */

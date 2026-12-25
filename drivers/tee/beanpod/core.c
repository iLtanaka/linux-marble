// SPDX-License-Identifier: GPL-2.0-only
/*
 * Microtrust Beanpod iSEE TEE core transport, VFS relay, and boot control.
 *
 * Adapted for mainline Linux 7.3 from Microtrust's teei/300 kernel driver.
 */
#include <linux/atomic.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/log2.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <asm/cputype.h>

#include "beanpod.h"

#define BEANPOD_PREFER_CPU	7

#define WORK_TYPE_SMC		0x10
#define WORK_TYPE_SWITCH_CORE	0x11

#define BDRV_TYPE_NQ		0x01
#define BDRV_TYPE_LOAD_IMG	0x02

#define TEEI_BACK_SW		0x01
#define TEEI_WORK_DONE		0x02
#define TEEI_UNKNOWN_WORK	0x03

struct beanpod_switch_work {
	struct list_head node;
	u64 work_type;
	u64 x0;
	u64 x1;
	u64 x2;
	u64 x3;
};

struct beanpod_bdrv_work {
	struct list_head node;
	u32 type;
	struct beanpod_nq_entry entry;
};

static struct beanpod_priv *g_bp;

static u64 beanpod_cpu_mpidr(struct beanpod_priv *bp, int cpu)
{
	if (bp->is_arm82)
		return (u64)(s64)(s32)(0x81000000U | ((u32)cpu << 8));
	return (u64)(((u32)(cpu / 4) << 8) | (u32)(cpu % 4));
}

static void beanpod_dcache_clean_inval(void *addr, size_t len)
{
	unsigned long start = (unsigned long)addr;
	unsigned long end = start + len;
	unsigned long ctr, line_sz, cur;

	asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
	line_sz = 4UL << ((ctr >> 16) & 0xf);
	cur = start & ~(line_sz - 1);

	dsb(sy);
	while (cur < end) {
		asm volatile("dc civac, %0" : : "r"(cur) : "memory");
		cur += line_sz;
	}
	dsb(sy);
}

static int beanpod_queue_switch(struct beanpod_priv *bp, u64 work_type,
				u64 x0, u64 x1, u64 x2, u64 x3)
{
	struct beanpod_switch_work *w;

	w = kzalloc(sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;

	w->work_type = work_type;
	w->x0 = x0;
	w->x1 = x1;
	w->x2 = x2;
	w->x3 = x3;

	mutex_lock(&bp->switch_queue_lock);
	list_add_tail(&w->node, &bp->switch_queue);
	mutex_unlock(&bp->switch_queue_lock);

	complete(&bp->switch_comp);
	return 0;
}

static struct beanpod_switch_work *beanpod_pop_switch(struct beanpod_priv *bp)
{
	struct beanpod_switch_work *w = NULL;

	mutex_lock(&bp->switch_queue_lock);
	if (!list_empty(&bp->switch_queue)) {
		w = list_first_entry(&bp->switch_queue,
				     struct beanpod_switch_work, node);
		list_del(&w->node);
	}
	mutex_unlock(&bp->switch_queue_lock);
	return w;
}

static int beanpod_queue_bdrv(struct beanpod_priv *bp, u32 type,
			      const struct beanpod_nq_entry *entry)
{
	struct beanpod_bdrv_work *w;

	w = kzalloc(sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;

	w->type = type;
	if (entry)
		w->entry = *entry;

	mutex_lock(&bp->bdrv_queue_lock);
	list_add_tail(&w->node, &bp->bdrv_queue);
	mutex_unlock(&bp->bdrv_queue_lock);

	complete(&bp->bdrv_comp);
	return 0;
}

static struct beanpod_bdrv_work *beanpod_pop_bdrv(struct beanpod_priv *bp)
{
	struct beanpod_bdrv_work *w = NULL;

	mutex_lock(&bp->bdrv_queue_lock);
	if (!list_empty(&bp->bdrv_queue)) {
		w = list_first_entry(&bp->bdrv_queue,
				     struct beanpod_bdrv_work, node);
		list_del(&w->node);
	}
	mutex_unlock(&bp->bdrv_queue_lock);
	return w;
}

static void beanpod_init_nq_head(void *buf, u64 type)
{
	struct beanpod_nq_head *head = buf;

	memset(buf, 0, BEANPOD_NQ_SIZE);
	head->nq_type = type;
	head->max_count = BEANPOD_NQ_MAX_COUNT;
	head->put_index = 0;
}

static void beanpod_noop_ipi(void *info)
{
}

int beanpod_ffa_share(struct beanpod_priv *bp, struct page *page,
		      size_t size, u64 *handle)
{
	if (!IS_ENABLED(CONFIG_ARM_FFA_TRANSPORT) || !bp->ffa_dev)
		return -EOPNOTSUPP;

	{
		struct ffa_mem_region_attributes mem_attr = {
			.receiver = bp->ffa_dev->vm_id,
			.attrs = FFA_MEM_RW,
		};
		struct ffa_mem_ops_args args = {
			.use_txbuf = true,
			.attrs = &mem_attr,
			.nattrs = 1,
		};
		struct scatterlist sg;
		int ret;

		sg_init_table(&sg, 1);
		sg_set_page(&sg, page, size, 0);
		args.sg = &sg;

		ret = bp->ffa_dev->ops->mem_ops->memory_share(&args);
		if (ret)
			return ret;

		*handle = args.g_handle;
		return 0;
	}
}

static u64 beanpod_ffa_need_notify(struct beanpod_priv *bp)
{
	int in = atomic_read(&bp->ffa_irq_in);
	int out = atomic_read(&bp->ffa_irq_out);

	if (in != out) {
		atomic_inc(&bp->ffa_irq_out);
		return 1;
	}
	return 0;
}

static void beanpod_add_nq_entry(struct beanpod_priv *bp, bool is_bdrv,
				 u64 cmd_id, u64 sub_cmd_id, u64 block_p,
				 u64 p0, u64 p1, u64 p2)
{
	void *buf = is_bdrv ? bp->nt_t_bdrv_buf : bp->nt_t_buf;
	struct beanpod_nq_head *head = buf;
	struct beanpod_nq_entry *entry;
	u64 *check_idx = is_bdrv ? &bp->bdrv_check_idx : &bp->nq_check_idx;

	mutex_lock(&bp->nq_lock);

	entry = (struct beanpod_nq_entry *)((u8 *)buf + BEANPOD_NQ_BLOCK_SIZE +
					    head->put_index * BEANPOD_NQ_BLOCK_SIZE);
	entry->cmd_id = cmd_id;
	entry->sub_cmd_id = sub_cmd_id;
	entry->block_p = block_p;
	entry->param[0] = p0;
	entry->param[1] = p1;
	entry->param[2] = p2;
	entry->param[3] = block_p;
	entry->param[4] = *check_idx;

	*check_idx = (*check_idx + 1) % 10000;

	/* Order NQ entry payload writes before publishing put_index to the TEE. */
	smp_mb();
	WRITE_ONCE(head->put_index, (head->put_index + 1) % BEANPOD_NQ_MAX_COUNT);
	/* Ensure put_index update is visible before triggering the secure IRQ. */
	smp_mb();

	if (bp->ffa_dev) {
		atomic_inc(&bp->ffa_irq_in);
		if (raw_smp_processor_id() != bp->current_cpu)
			smp_call_function_single(bp->current_cpu,
						 beanpod_noop_ipi, NULL, false);
	} else {
		beanpod_smc_raw(bp, N_ADD_TRIGGER_IRQ_COUNT, 0, 0, 0);
	}

	mutex_unlock(&bp->nq_lock);
}

static struct beanpod_nq_entry *beanpod_get_nq_entry(struct beanpod_priv *bp)
{
	struct beanpod_nq_head *head = bp->t_nt_buf;
	struct beanpod_nq_entry *entry = NULL;
	u64 put = READ_ONCE(head->put_index);

	if (put != bp->nq_get) {
		/* Order reading put_index before reading the NQ entry payload. */
		rmb();
		entry = (struct beanpod_nq_entry *)((u8 *)bp->t_nt_buf +
						    BEANPOD_NQ_BLOCK_SIZE +
						    bp->nq_get * BEANPOD_NQ_BLOCK_SIZE);
		bp->nq_get = (bp->nq_get + 1) % BEANPOD_NQ_MAX_COUNT;
	}
	return entry;
}

static int beanpod_handle_switch_irq(struct beanpod_priv *bp)
{
	struct beanpod_nq_entry *entry;
	struct completion *comp;

	entry = beanpod_get_nq_entry(bp);
	if (!entry) {
		dev_err(bp->dev, "empty t_nt notify queue on switch IRQ\n");
		return TEEI_UNKNOWN_WORK;
	}

	switch (entry->cmd_id) {
	case TEEI_CREAT_FDRV:
	case TEEI_CREAT_BDRV:
	case TEEI_LOAD_TEE:
		complete(&bp->boot_comp);
		return TEEI_WORK_DONE;
	case TEEI_FDRV_CALL:
	case NEW_CAPI_CALL:
		comp = (struct completion *)(uintptr_t)entry->block_p;
		if (comp)
			complete(comp);
		else
			dev_err(bp->dev, "NULL completion in NQ cmd 0x%llx\n",
				entry->cmd_id);
		return TEEI_WORK_DONE;
	case TEEI_BDRV_CALL:
		if (beanpod_queue_bdrv(bp, BDRV_TYPE_NQ, entry))
			dev_err(bp->dev, "failed to queue bdrv work\n");
		return TEEI_WORK_DONE;
	case TEEI_SCHED_CALL:
		return TEEI_BACK_SW;
	default:
		dev_err(bp->dev, "unknown NQ command 0x%llx\n", entry->cmd_id);
		return TEEI_UNKNOWN_WORK;
	}
}

static int beanpod_smc_dispatch_irq(struct beanpod_priv *bp, long irq_id)
{
	switch (irq_id) {
	case BEANPOD_SCHED_IRQ:
		schedule();
		return TEEI_BACK_SW;
	case BEANPOD_LOAD_IMG_IRQ:
		if (beanpod_queue_bdrv(bp, BDRV_TYPE_LOAD_IMG, NULL))
			dev_err(bp->dev, "failed to queue load_img work\n");
		return TEEI_WORK_DONE;
	case BEANPOD_SWITCH_IRQ:
		return beanpod_handle_switch_irq(bp);
	case BEANPOD_SOTER_ERROR_IRQ: {
		long err = beanpod_smc_raw(bp, N_GET_SE_OS_STATE, 0, 0, 0);

		dev_err(bp->dev, "secure OS error: state=%ld\n", err);
		bp->soter_error = true;
		complete(&bp->boot_comp);
		return TEEI_WORK_DONE;
	}
	case BEANPOD_BOOT_IRQ:
		bp->stage1_done = true;
		complete(&bp->boot_comp);
		return TEEI_WORK_DONE;
	default:
		dev_err(bp->dev, "unexpected secure IRQ id=%ld\n", irq_id);
		return TEEI_UNKNOWN_WORK;
	}
}

static void beanpod_run_smc(struct beanpod_priv *bp, u64 smc_id,
			    u64 p1, u64 p2, u64 p3)
{
	long smc_type;
	unsigned int loops = 0;
	int ret;

	if (bp->ffa_dev) {
		u64 d0 = smc_id, d1 = p1, d2 = p2;

		while (true) {
			u64 d3 = beanpod_ffa_need_notify(bp);

			smc_type = beanpod_smc_raw(bp, d0, d1, d2, d3);
			if (smc_type < 0) {
				dev_err(bp->dev, "FF-A call 0x%llx failed: %ld\n",
					d0, smc_type);
				break;
			}
			if (smc_type == SMC_CALL_INTERRUPTED_IRQ) {
				cond_resched();
				d0 = NT_SCHED_T;
				d1 = 0;
				d2 = 0;
				if (++loops == 100000)
					dev_warn(bp->dev, "ffa 0x%llx still looping (0x54)\n",
						 smc_id);
				continue;
			}
			ret = beanpod_smc_dispatch_irq(bp, smc_type);
			if (ret == TEEI_BACK_SW) {
				d0 = NT_SCHED_T;
				d1 = 0;
				d2 = 0;
				if (++loops == 100000)
					dev_warn(bp->dev, "ffa 0x%llx still looping (BACK_SW)\n",
						 smc_id);
				continue;
			}
			break;
		}
		return;
	}

	smc_type = beanpod_smc_raw(bp, smc_id, p1, p2, p3);
	while (true) {
		if (smc_type == SMC_CALL_INTERRUPTED_IRQ) {
			cond_resched();
			smc_type = beanpod_smc_raw(bp, NT_SCHED_T, 0, 0, 0);
			if (++loops == 100000)
				dev_warn(bp->dev, "smc 0x%llx still looping (0x54)\n",
					 smc_id);
			continue;
		}
		ret = beanpod_smc_dispatch_irq(bp,
					       beanpod_smc_raw(bp, N_GET_NON_IRQ_NUM, 0, 0, 0));
		if (ret == TEEI_BACK_SW) {
			smc_type = beanpod_smc_raw(bp, NT_SCHED_T, 0, 0, 0);
			if (++loops == 100000)
				dev_warn(bp->dev, "smc 0x%llx still looping (BACK_SW)\n",
					 smc_id);
			continue;
		}
		break;
	}
}

static int beanpod_find_prefer_cpu(int excluded)
{
	int cpu;

	if (excluded != BEANPOD_PREFER_CPU && cpu_online(BEANPOD_PREFER_CPU))
		return BEANPOD_PREFER_CPU;

	for_each_online_cpu(cpu) {
		if (cpu != excluded)
			return cpu;
	}
	return 0;
}

static void beanpod_handle_switch_core(struct beanpod_priv *bp, int from_cpu)
{
	int target = beanpod_find_prefer_cpu(from_cpu);

	set_cpus_allowed_ptr(bp->switch_task, cpumask_of(target));
	beanpod_smc_raw(bp, N_SWITCH_CORE,
			beanpod_cpu_mpidr(bp, target),
			beanpod_cpu_mpidr(bp, from_cpu), 0);
	bp->current_cpu = target;
	complete(&bp->pm_comp);
}

static int beanpod_switch_fn(void *data)
{
	struct beanpod_priv *bp = data;
	struct beanpod_switch_work *w;

	while (!kthread_should_stop()) {
		if (wait_for_completion_interruptible(&bp->switch_comp))
			continue;
		if (kthread_should_stop())
			break;

		while ((w = beanpod_pop_switch(bp)) != NULL) {
			if (w->work_type == WORK_TYPE_SMC)
				beanpod_run_smc(bp, w->x0, w->x1, w->x2, w->x3);
			else if (w->work_type == WORK_TYPE_SWITCH_CORE)
				beanpod_handle_switch_core(bp, (int)w->x0);
			kfree(w);
			complete(&bp->log_comp);
		}
	}
	return 0;
}

static void beanpod_vfs_fail_buf(void *buf)
{
	s32 err = -EIO;

	if (!buf)
		return;
	memset(buf, 0, PAGE_SIZE);
	memcpy(buf, &err, sizeof(err));
	beanpod_dcache_clean_inval(buf, PAGE_SIZE);
}

static void beanpod_vfs_relay(struct beanpod_priv *bp, void *buf)
{
	mutex_lock(&bp->vfs_lock);
	if (!atomic_read(&bp->vfs_opened)) {
		beanpod_vfs_fail_buf(buf);
		mutex_unlock(&bp->vfs_lock);
		return;
	}
	WRITE_ONCE(bp->cur_vfs_buf, buf);
	bp->vfs_waiting = true;
	reinit_completion(&bp->vfs_wr_comp);
	complete(&bp->vfs_rd_comp);
	mutex_unlock(&bp->vfs_lock);

	while (wait_for_completion_interruptible(&bp->vfs_wr_comp)) {
		if (kthread_should_stop())
			break;
	}

	mutex_lock(&bp->vfs_lock);
	bp->vfs_waiting = false;
	mutex_unlock(&bp->vfs_lock);
}

static void beanpod_reetime_handle(struct beanpod_priv *bp,
				   const struct beanpod_nq_entry *entry)
{
	struct timespec64 ts;
	u64 time_type = entry->param[0];

	if (time_type == 1)
		ktime_get_boottime_ts64(&ts);
	else
		ktime_get_real_ts64(&ts);

	beanpod_add_nq_entry(bp, true, TEEI_BDRV_CALL, REETIME_SYS_NO,
			     entry->block_p, time_type,
			     (u64)ts.tv_sec,
			     (u64)(ts.tv_nsec / NSEC_PER_USEC));
	beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INVOKE_T_NQ, 0, 0, 0);
}

static void beanpod_vfs_handle(struct beanpod_priv *bp,
			       const struct beanpod_nq_entry *entry)
{
	beanpod_vfs_relay(bp, bp->vfs_buf);
	beanpod_add_nq_entry(bp, true, TEEI_BDRV_CALL, VFS_SYS_NO,
			     entry->block_p, 0, 0, 0);
	beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INVOKE_T_NQ, 0, 0, 0);
}

static int beanpod_bdrv_fn(void *data)
{
	struct beanpod_priv *bp = data;
	struct beanpod_bdrv_work *w;

	while (!kthread_should_stop()) {
		if (wait_for_completion_interruptible(&bp->bdrv_comp))
			continue;
		if (kthread_should_stop())
			break;

		while ((w = beanpod_pop_bdrv(bp)) != NULL) {
			if (w->type == BDRV_TYPE_LOAD_IMG) {
				beanpod_vfs_relay(bp, bp->cur_vfs_buf);
				beanpod_queue_switch(bp, WORK_TYPE_SMC,
						     N_ACK_T_LOAD_IMG,
						     0, 0, 0);
			} else if (w->type == BDRV_TYPE_NQ) {
				if (w->entry.sub_cmd_id == REETIME_SYS_NO)
					beanpod_reetime_handle(bp, &w->entry);
				else if (w->entry.sub_cmd_id == VFS_SYS_NO)
					beanpod_vfs_handle(bp, &w->entry);
			}
			kfree(w);
		}
	}
	return 0;
}

static void beanpod_dump_tz_logs(struct beanpod_priv *bp)
{
	struct beanpod_log_rb *log = bp->log_rb;
	u32 sz, get, put, alloc, mask;

	if (!log)
		return;
	sz = READ_ONCE(log->sz);
	if (!sz || sz > BEANPOD_TZ_LOG_SIZE - sizeof(*log) ||
	    !is_power_of_2(sz) || READ_ONCE(log->put) == 0)
		return;

	mask = sz - 1;
	get = bp->log_get;
	while ((put = READ_ONCE(log->put)) != get) {
		size_t max_len = min_t(size_t, put - get,
				       sizeof(bp->log_line) - 1);
		size_t i;
		char c = '\0';

		/* Pair with TEE ring-buffer writes before reading log bytes. */
		rmb();
		for (i = 0; i < max_len && c != '\n'; i++)
			bp->log_line[i] = c = READ_ONCE(log->data[(get + i) & mask]);
		bp->log_line[i] = '\0';

		/* Order payload reads before checking whether TEE overwrote them. */
		rmb();
		alloc = READ_ONCE(log->alloc);
		if (alloc - get > sz) {
			get = alloc - sz;
			continue;
		}
		dev_dbg(bp->dev, "[TZ_LOG] %s%s", bp->log_line,
			(i > 0 && bp->log_line[i - 1] == '\n') ? "" : "\n");
		get += i;
	}
	bp->log_get = get;
}

static int beanpod_log_fn(void *data)
{
	struct beanpod_priv *bp = data;
	unsigned long flags;

	while (!kthread_should_stop()) {
		if (wait_for_completion_interruptible(&bp->log_comp))
			continue;
		if (kthread_should_stop())
			break;
		spin_lock_irqsave(&bp->log_lock, flags);
		beanpod_dump_tz_logs(bp);
		spin_unlock_irqrestore(&bp->log_lock, flags);
	}
	return 0;
}

int beanpod_forward_call(struct beanpod_priv *bp, u64 cmd,
			 u64 cmd_addr, u64 size)
{
	struct completion done;
	int ret;

	init_completion(&done);
	beanpod_add_nq_entry(bp, false, NEW_CAPI_CALL, cmd,
			     (u64)(uintptr_t)&done, cmd_addr, size, 0);
	ret = beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INVOKE_T_NQ, 0, 0, 0);
	if (ret)
		return ret;

	wait_for_completion(&done);
	return 0;
}

static int beanpod_boot_tee(struct beanpod_priv *bp)
{
	unsigned int vfs_order = get_order(BEANPOD_VFS_SIZE);
	unsigned int nq_order = get_order(BEANPOD_NQ_SIZE * 3);
	phys_addr_t boot_vfs_pa = 0, log_pa;
	u64 log_handle = 0, nq_handle = 0, vfs_handle = 0;
	void *boot_vfs = NULL;
	u32 ver_len;
	int ret;

	log_pa = page_to_phys(bp->log_pages);
	bp->stage1_done = false;
	bp->soter_error = false;

	if (bp->ffa_dev) {
		ret = beanpod_ffa_share(bp, bp->log_pages, BEANPOD_TZ_LOG_SIZE,
					&log_handle);
		if (ret) {
			dev_err(bp->dev, "FF-A share tlog failed: %d\n", ret);
			return ret;
		}
		dev_dbg(bp->dev, "starting Beanpod FF-A stage1 boot (log_handle=0x%llx)\n",
			log_handle);
		reinit_completion(&bp->boot_comp);
		ret = beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INIT_T_BOOT_STAGE1,
					   log_handle, log_handle >> 32, 0);
		if (!ret)
			wait_for_completion(&bp->boot_comp);
	} else {
		boot_vfs = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO | GFP_DMA,
						    vfs_order);
		if (!boot_vfs)
			return -ENOMEM;

		boot_vfs_pa = virt_to_phys(boot_vfs);
		mutex_lock(&bp->vfs_lock);
		WRITE_ONCE(bp->cur_vfs_buf, boot_vfs);
		mutex_unlock(&bp->vfs_lock);
		beanpod_dcache_clean_inval(boot_vfs, BEANPOD_VFS_SIZE);

		dev_dbg(bp->dev, "starting Beanpod stage1 boot (vfs=%pa log=%pa)\n",
			&boot_vfs_pa, &log_pa);

		reinit_completion(&bp->boot_comp);
		ret = beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INIT_T_BOOT_STAGE1,
					   boot_vfs_pa, log_pa, 0);
		if (!ret)
			wait_for_completion(&bp->boot_comp);

		mutex_lock(&bp->vfs_lock);
		WRITE_ONCE(bp->cur_vfs_buf, NULL);
		mutex_unlock(&bp->vfs_lock);
		free_pages((unsigned long)boot_vfs, vfs_order);
	}
	bp->stage1_done = true;

	if (ret || bp->soter_error) {
		dev_err(bp->dev, "stage1 boot failed (ret=%d soter_err=%d)\n",
			ret, bp->soter_error);
		return ret ? ret : -EIO;
	}

	/* Allocate and register notify queue (3 x 4 KiB) */
	bp->nq_base = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO | GFP_DMA,
					       nq_order);
	if (!bp->nq_base)
		return -ENOMEM;

	reinit_completion(&bp->boot_comp);
	if (bp->ffa_dev) {
		ret = beanpod_ffa_share(bp, virt_to_page(bp->nq_base),
					BEANPOD_NQ_SIZE * 3, &nq_handle);
		if (ret)
			goto err_free_nq;
		ret = beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INIT_T_FC_BUF,
					   nq_handle, nq_handle >> 32, 0);
	} else {
		ret = beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INIT_T_FC_BUF,
					   virt_to_phys(bp->nq_base),
					   BEANPOD_NQ_SIZE * 3, 0);
	}
	if (!ret)
		wait_for_completion(&bp->boot_comp);
	if (ret || bp->soter_error) {
		ret = ret ? ret : -EIO;
		goto err_free_nq;
	}

	bp->nt_t_buf = bp->nq_base;
	bp->t_nt_buf = (u8 *)bp->nq_base + BEANPOD_NQ_SIZE;
	bp->nt_t_bdrv_buf = (u8 *)bp->nq_base + BEANPOD_NQ_SIZE * 2;

	memcpy(&ver_len, bp->nt_t_buf, sizeof(ver_len));
	if (ver_len > 0 && ver_len < 100) {
		char ver[104] = { 0 };

		memcpy(ver, (u8 *)bp->nt_t_buf + sizeof(ver_len), ver_len);
		dev_info(bp->dev, "Soter version: %s\n", ver);
	}

	beanpod_init_nq_head(bp->nt_t_buf, 0x00);
	beanpod_init_nq_head(bp->t_nt_buf, 0x01);
	beanpod_init_nq_head(bp->nt_t_bdrv_buf, 0x03);
	bp->nq_get = 0;

	/* Register backward VFS shared buffer (512 KiB) */
	bp->vfs_buf = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO | GFP_DMA,
					       vfs_order);
	if (!bp->vfs_buf) {
		ret = -ENOMEM;
		goto err_free_nq;
	}

	reinit_completion(&bp->boot_comp);
	if (bp->ffa_dev) {
		ret = beanpod_ffa_share(bp, virt_to_page(bp->vfs_buf),
					BEANPOD_VFS_SIZE, &vfs_handle);
		if (ret)
			goto err_free_vfs;
		beanpod_add_nq_entry(bp, false, TEEI_CREAT_BDRV, VFS_SYS_NO,
				     (u64)(uintptr_t)&bp->boot_comp,
				     vfs_handle, vfs_handle >> 32, 0);
	} else {
		beanpod_add_nq_entry(bp, false, TEEI_CREAT_BDRV, VFS_SYS_NO,
				     (u64)(uintptr_t)&bp->boot_comp,
				     virt_to_phys(bp->vfs_buf), BEANPOD_VFS_SIZE, 0);
	}
	ret = beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INVOKE_T_NQ, 0, 0, 0);
	if (!ret)
		wait_for_completion(&bp->boot_comp);
	if (ret || bp->soter_error) {
		ret = ret ? ret : -EIO;
		goto err_free_vfs;
	}

	/* Register Soter CAPI reserved shared memory pool */
	ret = beanpod_soter_register_shm(bp);
	if (ret) {
		dev_err(bp->dev, "Soter SHM pool registration failed: %d\n", ret);
		goto err_free_vfs;
	}

	/* Trigger TEE TA/image loader */
	reinit_completion(&bp->boot_comp);
	beanpod_add_nq_entry(bp, false, TEEI_LOAD_TEE, 0,
			     (u64)(uintptr_t)&bp->boot_comp, 0, 0, 0);
	ret = beanpod_queue_switch(bp, WORK_TYPE_SMC, N_INVOKE_T_NQ, 0, 0, 0);
	if (!ret)
		wait_for_completion(&bp->boot_comp);
	if (ret || bp->soter_error) {
		ret = ret ? ret : -EIO;
		goto err_free_vfs;
	}

	bp->teei_ready = true;
	dev_info(bp->dev, "Beanpod iSEE TEE ready\n");
	return 0;

err_free_vfs:
	mutex_lock(&bp->vfs_lock);
	WRITE_ONCE(bp->cur_vfs_buf, NULL);
	mutex_unlock(&bp->vfs_lock);
	free_pages((unsigned long)bp->vfs_buf, vfs_order);
	bp->vfs_buf = NULL;
err_free_nq:
	free_pages((unsigned long)bp->nq_base, nq_order);
	bp->nq_base = NULL;
	bp->nt_t_buf = NULL;
	bp->t_nt_buf = NULL;
	bp->nt_t_bdrv_buf = NULL;
	return ret;
}

/* /dev/beanpod_ctl */
static long beanpod_ctl_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	struct beanpod_priv *bp = container_of(file->private_data,
					       struct beanpod_priv, ctl_misc);
	int ret = 0;

	if (cmd != BEANPOD_IOC_INIT)
		return -ENOTTY;

	mutex_lock(&bp->init_lock);
	if (!bp->teei_ready)
		ret = beanpod_boot_tee(bp);
	mutex_unlock(&bp->init_lock);
	return ret;
}

static ssize_t beanpod_ctl_read(struct file *file, char __user *buf,
				size_t size, loff_t *ppos)
{
	struct beanpod_priv *bp = container_of(file->private_data,
					       struct beanpod_priv, ctl_misc);
	struct beanpod_log_rb *log = bp->log_rb;
	u32 sz, get, put, alloc, mask, cnt;
	char *kbuf;
	size_t i;

	if (!log || !size)
		return 0;
	sz = READ_ONCE(log->sz);
	if (!sz || sz > BEANPOD_TZ_LOG_SIZE - sizeof(*log) || !is_power_of_2(sz))
		return 0;

	mutex_lock(&bp->log_read_lock);
	put = READ_ONCE(log->put);
	get = bp->log_read_get;
	if (put == get) {
		mutex_unlock(&bp->log_read_lock);
		return 0;
	}

	alloc = READ_ONCE(log->alloc);
	if (alloc - get > sz)
		get = alloc - sz;

	cnt = min_t(u32, put - get, min_t(size_t, size, PAGE_SIZE));
	kbuf = kmalloc(cnt, GFP_KERNEL);
	if (!kbuf) {
		mutex_unlock(&bp->log_read_lock);
		return -ENOMEM;
	}

	mask = sz - 1;
	/* Pair with TEE ring-buffer writes before reading log bytes. */
	rmb();
	for (i = 0; i < cnt; i++)
		kbuf[i] = READ_ONCE(log->data[(get + i) & mask]);

	if (copy_to_user(buf, kbuf, cnt)) {
		kfree(kbuf);
		mutex_unlock(&bp->log_read_lock);
		return -EFAULT;
	}
	kfree(kbuf);
	bp->log_read_get = get + cnt;
	mutex_unlock(&bp->log_read_lock);
	return cnt;
}

static const struct file_operations beanpod_ctl_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = beanpod_ctl_ioctl,
	.read = beanpod_ctl_read,
};

/* /dev/beanpod_vfs */
static int beanpod_vfs_open(struct inode *inode, struct file *file)
{
	struct beanpod_priv *bp = container_of(file->private_data,
					       struct beanpod_priv, vfs_misc);

	if (atomic_cmpxchg(&bp->vfs_opened, 0, 1) != 0)
		return -EBUSY;

	file->private_data = bp;
	return nonseekable_open(inode, file);
}

static int beanpod_vfs_release(struct inode *inode, struct file *file)
{
	struct beanpod_priv *bp = file->private_data;

	mutex_lock(&bp->vfs_lock);
	atomic_set(&bp->vfs_opened, 0);
	reinit_completion(&bp->vfs_rd_comp);
	if (bp->vfs_waiting) {
		beanpod_vfs_fail_buf(READ_ONCE(bp->cur_vfs_buf));
		bp->vfs_waiting = false;
		complete(&bp->vfs_wr_comp);
	}
	mutex_unlock(&bp->vfs_lock);
	return 0;
}

static ssize_t beanpod_vfs_read(struct file *file, char __user *buf,
				size_t size, loff_t *ppos)
{
	struct beanpod_priv *bp = file->private_data;
	void *vbuf;
	ssize_t ret;

	if (!size || size > BEANPOD_VFS_SIZE)
		return -EINVAL;

	ret = wait_for_completion_interruptible(&bp->vfs_rd_comp);
	if (ret)
		return ret;

	mutex_lock(&bp->vfs_lock);
	vbuf = READ_ONCE(bp->cur_vfs_buf);
	if (!vbuf) {
		mutex_unlock(&bp->vfs_lock);
		return -EINVAL;
	}

	beanpod_dcache_clean_inval(vbuf, size);

	if (copy_to_user(buf, vbuf, size))
		ret = -EFAULT;
	else
		ret = size;
	mutex_unlock(&bp->vfs_lock);

	return ret;
}

static ssize_t beanpod_vfs_write(struct file *file, const char __user *buf,
				 size_t size, loff_t *ppos)
{
	struct beanpod_priv *bp = file->private_data;
	void *vbuf;

	if (!size || size > BEANPOD_VFS_SIZE)
		return -EINVAL;

	mutex_lock(&bp->vfs_lock);
	if (!bp->vfs_waiting) {
		mutex_unlock(&bp->vfs_lock);
		return -EINVAL;
	}

	vbuf = READ_ONCE(bp->cur_vfs_buf);
	if (!vbuf) {
		mutex_unlock(&bp->vfs_lock);
		return -EINVAL;
	}

	if (copy_from_user(vbuf, buf, size)) {
		mutex_unlock(&bp->vfs_lock);
		return -EFAULT;
	}

	beanpod_dcache_clean_inval(vbuf, size);
	bp->vfs_waiting = false;
	complete(&bp->vfs_wr_comp);
	mutex_unlock(&bp->vfs_lock);
	return size;
}

static const struct file_operations beanpod_vfs_fops = {
	.owner = THIS_MODULE,
	.open = beanpod_vfs_open,
	.release = beanpod_vfs_release,
	.read = beanpod_vfs_read,
	.write = beanpod_vfs_write,
};

static int beanpod_cpu_online(unsigned int cpu)
{
	struct beanpod_priv *bp = g_bp;

	if (!bp || cpu != BEANPOD_PREFER_CPU || bp->current_cpu == (int)cpu)
		return 0;

	reinit_completion(&bp->pm_comp);
	if (!beanpod_queue_switch(bp, WORK_TYPE_SWITCH_CORE,
				  bp->current_cpu, 0, 0, 0))
		wait_for_completion(&bp->pm_comp);
	return 0;
}

static int beanpod_cpu_down_prep(unsigned int cpu)
{
	struct beanpod_priv *bp = g_bp;

	if (!bp || (int)cpu != bp->current_cpu)
		return 0;

	reinit_completion(&bp->pm_comp);
	if (!beanpod_queue_switch(bp, WORK_TYPE_SWITCH_CORE,
				  cpu, 0, 0, 0))
		wait_for_completion(&bp->pm_comp);
	return 0;
}

static irqreturn_t beanpod_ut_irq_handler(int irq, void *dev_id)
{
	return IRQ_HANDLED;
}

static int beanpod_common_init(struct device *dev, struct beanpod_priv *bp)
{
	int ret;

	bp->dev = dev;
	bp->is_arm82 = !!(read_cpuid_mpidr() & MPIDR_MT_BITMASK);

	mutex_init(&bp->nq_lock);
	mutex_init(&bp->init_lock);
	mutex_init(&bp->switch_queue_lock);
	mutex_init(&bp->bdrv_queue_lock);
	mutex_init(&bp->vfs_lock);
	mutex_init(&bp->log_read_lock);
	spin_lock_init(&bp->log_lock);
	INIT_LIST_HEAD(&bp->switch_queue);
	INIT_LIST_HEAD(&bp->bdrv_queue);
	init_completion(&bp->boot_comp);
	init_completion(&bp->pm_comp);
	init_completion(&bp->shm_ready);
	init_completion(&bp->vfs_rd_comp);
	init_completion(&bp->vfs_wr_comp);
	init_completion(&bp->switch_comp);
	init_completion(&bp->bdrv_comp);
	init_completion(&bp->log_comp);

	bp->log_pages = alloc_pages(GFP_KERNEL | __GFP_ZERO | GFP_DMA,
				    get_order(BEANPOD_TZ_LOG_SIZE));
	if (!bp->log_pages)
		return -ENOMEM;
	bp->log_rb = page_address(bp->log_pages);

	ret = beanpod_soter_init(bp);
	if (ret)
		goto err_free_log;

	bp->switch_task = kthread_create(beanpod_switch_fn, bp,
					 "beanpod_switch");
	if (IS_ERR(bp->switch_task)) {
		ret = PTR_ERR(bp->switch_task);
		goto err_soter_exit;
	}

	cpus_read_lock();
	if (!bp->ffa_dev && cpu_online(BEANPOD_PREFER_CPU)) {
		long sw_ret;

		bp->current_cpu = BEANPOD_PREFER_CPU;
		sw_ret = beanpod_smc_raw(bp, N_SWITCH_CORE,
					 beanpod_cpu_mpidr(bp, bp->current_cpu),
					 beanpod_cpu_mpidr(bp, 0), 0);
		dev_dbg(dev, "N_SWITCH_CORE 0->%d ret=0x%lx\n",
			bp->current_cpu, (unsigned long)sw_ret);
	} else {
		bp->current_cpu = 0;
	}
	kthread_bind(bp->switch_task, bp->current_cpu);
	cpus_read_unlock();
	wake_up_process(bp->switch_task);

	bp->bdrv_task = kthread_run(beanpod_bdrv_fn, bp, "beanpod_bdrv");
	if (IS_ERR(bp->bdrv_task)) {
		ret = PTR_ERR(bp->bdrv_task);
		goto err_stop_switch;
	}
	sched_set_fifo(bp->bdrv_task);

	bp->log_task = kthread_run(beanpod_log_fn, bp, "beanpod_log");
	if (IS_ERR(bp->log_task)) {
		ret = PTR_ERR(bp->log_task);
		goto err_stop_bdrv;
	}

	g_bp = bp;
	ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					"tee/beanpod:online",
					beanpod_cpu_online,
					beanpod_cpu_down_prep);
	if (ret < 0)
		goto err_stop_log;
	bp->cpuhp_state = ret;

	bp->ctl_misc.minor = MISC_DYNAMIC_MINOR;
	bp->ctl_misc.name = "beanpod_ctl";
	bp->ctl_misc.fops = &beanpod_ctl_fops;
	bp->ctl_misc.parent = dev;
	bp->ctl_misc.mode = 0600;
	ret = misc_register(&bp->ctl_misc);
	if (ret)
		goto err_cpuhp;

	bp->vfs_misc.minor = MISC_DYNAMIC_MINOR;
	bp->vfs_misc.name = "beanpod_vfs";
	bp->vfs_misc.fops = &beanpod_vfs_fops;
	bp->vfs_misc.parent = dev;
	bp->vfs_misc.mode = 0600;
	ret = misc_register(&bp->vfs_misc);
	if (ret)
		goto err_dereg_ctl;

	dev_info(dev, "Microtrust Beanpod TEE probed (%s, shm=%pa size=0x%zx cpu=%d)\n",
		 bp->ffa_dev ? "FF-A" : "SMC", &bp->shm_pa, bp->shm_size,
		 bp->current_cpu);
	return 0;

err_dereg_ctl:
	misc_deregister(&bp->ctl_misc);
err_cpuhp:
	cpuhp_remove_state_nocalls(bp->cpuhp_state);
err_stop_log:
	g_bp = NULL;
	complete_all(&bp->log_comp);
	kthread_stop(bp->log_task);
err_stop_bdrv:
	complete_all(&bp->vfs_wr_comp);
	complete_all(&bp->bdrv_comp);
	kthread_stop(bp->bdrv_task);
err_stop_switch:
	complete_all(&bp->switch_comp);
	kthread_stop(bp->switch_task);
err_soter_exit:
	beanpod_soter_exit(bp);
err_free_log:
	__free_pages(bp->log_pages, get_order(BEANPOD_TZ_LOG_SIZE));
	return ret;
}

static void beanpod_common_remove(struct beanpod_priv *bp)
{
	struct beanpod_switch_work *sw;
	struct beanpod_bdrv_work *bw;

	misc_deregister(&bp->vfs_misc);
	misc_deregister(&bp->ctl_misc);
	complete_all(&bp->shm_ready);
	beanpod_soter_exit(bp);

	cpuhp_remove_state_nocalls(bp->cpuhp_state);
	g_bp = NULL;

	complete_all(&bp->log_comp);
	kthread_stop(bp->log_task);
	complete_all(&bp->vfs_wr_comp);
	complete_all(&bp->bdrv_comp);
	kthread_stop(bp->bdrv_task);
	complete_all(&bp->switch_comp);
	kthread_stop(bp->switch_task);

	while ((sw = beanpod_pop_switch(bp)) != NULL)
		kfree(sw);
	while ((bw = beanpod_pop_bdrv(bp)) != NULL)
		kfree(bw);

	if (bp->vfs_buf)
		free_pages((unsigned long)bp->vfs_buf,
			   get_order(BEANPOD_VFS_SIZE));
	if (bp->nq_base)
		free_pages((unsigned long)bp->nq_base,
			   get_order(BEANPOD_NQ_SIZE * 3));
	__free_pages(bp->log_pages, get_order(BEANPOD_TZ_LOG_SIZE));
}

static int beanpod_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *rmem_np;
	struct reserved_mem *rmem = NULL;
	struct beanpod_priv *bp;
	unsigned long smc_size, smc_pa;
	int ret;

	if (g_bp)
		return -EBUSY;

	smc_size = (unsigned long)beanpod_smc_raw(NULL, N_GET_RESERVED_MEM_SIZE, 0, 0, 0);
	smc_pa = (unsigned long)beanpod_smc_raw(NULL, N_GET_RESERVED_MEM_PADDR, 0, 0, 0);

	bp = devm_kzalloc(dev, sizeof(*bp), GFP_KERNEL);
	if (!bp)
		return -ENOMEM;

	if (smc_size >= 2 * PAGE_SIZE && smc_pa && smc_size != ~0UL && smc_pa != ~0UL) {
		bp->shm_pa = smc_pa;
		bp->shm_size = smc_size;
		dev_dbg(dev, "Soter SHM from ATF: pa=%pa size=0x%zx\n",
			&bp->shm_pa, bp->shm_size);
	} else {
		rmem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
		if (!rmem_np)
			return dev_err_probe(dev, -ENODEV, "missing memory-region\n");

		rmem = of_reserved_mem_lookup(rmem_np);
		of_node_put(rmem_np);
		if (!rmem)
			return dev_err_probe(dev, -ENODEV,
					     "failed to resolve reserved memory\n");
		bp->shm_pa = rmem->base;
		bp->shm_size = rmem->size;
	}

	bp->ut_irq = platform_get_irq(pdev, 0);
	if (bp->ut_irq < 0)
		return bp->ut_irq;

	ret = devm_request_irq(dev, bp->ut_irq, beanpod_ut_irq_handler,
			       0, "beanpod-tee", bp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request ut_irq %d\n",
				     bp->ut_irq);

	ret = beanpod_common_init(dev, bp);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, bp);
	return 0;
}

static void beanpod_remove(struct platform_device *pdev)
{
	beanpod_common_remove(platform_get_drvdata(pdev));
}

static const struct of_device_id beanpod_of_match[] = {
	{ .compatible = "microtrust,utos" },
	{ }
};
MODULE_DEVICE_TABLE(of, beanpod_of_match);

static struct platform_driver beanpod_driver = {
	.probe = beanpod_probe,
	.remove = beanpod_remove,
	.driver = {
		.name = "beanpod-tee",
		.of_match_table = beanpod_of_match,
	},
};

#if IS_ENABLED(CONFIG_ARM_FFA_TRANSPORT)
static int beanpod_ffa_probe(struct ffa_device *ffa_dev)
{
	struct device *dev = &ffa_dev->dev;
	struct device_node *rmem_np;
	struct reserved_mem *rmem;
	struct beanpod_priv *bp;
	int ret;

	if (g_bp)
		return -EBUSY;

	if (!ffa_dev->ops)
		return -ENOENT;

	rmem_np = of_find_compatible_node(NULL, NULL, "mediatek,security_tee_ree");
	if (!rmem_np)
		return dev_err_probe(dev, -ENODEV,
				     "missing mediatek,security_tee_ree reserved-memory\n");

	rmem = of_reserved_mem_lookup(rmem_np);
	of_node_put(rmem_np);
	if (!rmem)
		return dev_err_probe(dev, -ENODEV,
				     "failed to resolve security_tee_ree reserved memory\n");

	bp = devm_kzalloc(dev, sizeof(*bp), GFP_KERNEL);
	if (!bp)
		return -ENOMEM;

	bp->ffa_dev = ffa_dev;
	bp->ut_irq = -1;
	bp->shm_pa = rmem->base;
	bp->shm_size = rmem->size;

	ret = beanpod_common_init(dev, bp);
	if (ret)
		return ret;

	ffa_dev_set_drvdata(ffa_dev, bp);
	return 0;
}

static void beanpod_ffa_remove(struct ffa_device *ffa_dev)
{
	beanpod_common_remove(ffa_dev_get_drvdata(ffa_dev));
}

static const struct ffa_device_id beanpod_ffa_ids[] = {
	/* Microtrust Beanpod iSEE 5.10 SP UUID */
	{ UUID_INIT(0x8bf0ccc3, 0x42a3, 0x5271,
		    0x86, 0x0d, 0x66, 0x58, 0x04, 0x69, 0x47, 0x90) },
	{}
};
MODULE_DEVICE_TABLE(ffa, beanpod_ffa_ids);

static struct ffa_driver beanpod_ffa_driver = {
	.name = "beanpod-tee-ffa",
	.probe = beanpod_ffa_probe,
	.remove = beanpod_ffa_remove,
	.id_table = beanpod_ffa_ids,
};
#endif

static int __init beanpod_driver_init(void)
{
	int ret;

	ret = platform_driver_register(&beanpod_driver);
	if (ret)
		return ret;

#if IS_ENABLED(CONFIG_ARM_FFA_TRANSPORT)
	ret = ffa_register(&beanpod_ffa_driver);
	if (ret) {
		platform_driver_unregister(&beanpod_driver);
		return ret;
	}
#endif
	return 0;
}

static void __exit beanpod_driver_exit(void)
{
#if IS_ENABLED(CONFIG_ARM_FFA_TRANSPORT)
	ffa_unregister(&beanpod_ffa_driver);
#endif
	platform_driver_unregister(&beanpod_driver);
}

module_init(beanpod_driver_init);
module_exit(beanpod_driver_exit);

MODULE_DESCRIPTION("Microtrust Beanpod iSEE TEE driver");
MODULE_LICENSE("GPL");

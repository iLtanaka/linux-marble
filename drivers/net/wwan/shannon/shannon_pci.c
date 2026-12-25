// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon modem (s5123): the PCIe endpoint.
 *
 * The modem reaches a fixed region of host memory (the "ipc" region) over
 * PCIe. Its start holds the ring pointers and the control words, then come
 * the FMT and RAW rings. While the CP boot loader runs, the boot protocol
 * goes over the RAW rings: requests as plain words into the TX ring (the boot
 * loader polls it), answers as framed messages in the RX ring, announced by
 * an MSI. The host rings the modem through a doorbell register in BAR 0.
 *
 * The layout below is from the Pixel 6 stock device tree; Samsung's cpif
 * driver (GPL-2.0) was read for its meaning. No code is taken from it.
 *
 * The control driver (shannon_ctrl.c) powers the modem and brings it onto
 * the link; it then has this side run the second boot stage
 * (shannon_pci_boot()), and the modem comes online.
 */

#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "shannon.h"
#include "shannon_pci.h"

/*
 * Lay the shared memory out for the boot loader. This happens before the
 * link comes up: the boot loader looks at it as soon as it is on the link.
 */
void shannon_shm_boot_init(void __iomem *shm, const struct shannon_handover *hb,
			   bool pcie_boot)
{
	int i;

	writel(0, shm + SHM_MAGIC);
	writel(0, shm + SHM_ACCESS);
	for (i = 0; i < 4; i++) {
		writel(0, shm + SHM_FMT_PTR + 4 * i);
		writel(0, shm + SHM_RAW_PTR + 4 * i);
	}

	writel(pcie_boot ? SZ_4M : SHM_SRINFO, shm + SHM_SRINFO_OFF);
	writel(SHM_CAP, shm + SHM_CAP_OFF);
	for (i = 0; i < SHM_CAP_LEN; i += 4)
		writel(0, shm + SHM_CAP + i);
	writel(FIELD_PREP(SHM_STATUS_DS_DET, 1), shm + SHM_AP2CP_STATUS);
	writel(0, shm + SHM_CP2AP_STATUS);
	writel(0, shm + SHM_AP2CP_MSG);
	writel(0, shm + SHM_CP2AP_MSG);
	/* no stale data where the boot loader starts reading (test) */
	memset_io(shm + SHM_RAW_BUF, 0, SZ_4K);
	memset_io(shm + SHM_RAW_BUF + SHM_RAW_TXQ, 0, SZ_4K);

	/* without it the CP stops soon after it has started */
	memcpy_toio(shm + SHM_HANDOVER, hb, sizeof(*hb));

	writel(1, shm + SHM_ACCESS);
	writel(SHM_BOOT_MAGIC, shm + SHM_MAGIC);
}

/* the interrupt that tells the CP its link is back */
#define SHANNON_INT_LINK_ACK	0x0e

static void shannon_ring_db(struct shannon_pci *sp, u32 val)
{
	writel(SHANNON_DB_VALID | val, sp->bar0 + SHANNON_DB_OFFSET);
	readl(sp->bar0 + SHANNON_DB_OFFSET);
}

/*
 * Ring the CP: the word in ap2cp_msg, then the doorbell. While the link is
 * off, the word waits in memory and the doorbell until the link is back,
 * which the waker brings it. The waker is called under msg_lock, so that
 * once shannon_pci_set_waker() has cleared it, it is not called again.
 */
void shannon_send_msg(struct shannon_pci *sp, u32 msg)
{
	unsigned long flags;

	spin_lock_irqsave(&sp->msg_lock, flags);
	if (sp->link_off) {
		u32 old = readl(sp->shm + SHM_AP2CP_MSG);

		/* the ring bits of a held word add up; a command replaces it */
		if (sp->db_held && !(old & MSG_CMD) && !(msg & MSG_CMD))
			msg |= old;
		writel(msg, sp->shm + SHM_AP2CP_MSG);
		sp->db_held = true;
		if (sp->wake)
			sp->wake(sp->wake_ctx);
	} else {
		writel(msg, sp->shm + SHM_AP2CP_MSG);
		/* the word in memory before the doorbell that announces it */
		wmb();
		shannon_ring_db(sp, 0);
	}
	spin_unlock_irqrestore(&sp->msg_lock, flags);
}

/*
 * The control driver powers the link off while the CP leaves it idle, and
 * on again when the CP asks, or when the AP has something to send: WAKE
 * is called then, in atomic context, with a spinlock held. A link that does not come back stays
 * off here: nothing reaches BAR 0 any more.
 */
void shannon_pci_set_waker(struct pci_dev *pdev, void (*wake)(void *ctx),
			   void *ctx)
{
	struct shannon_pci *sp = pci_get_drvdata(pdev);
	unsigned long flags;

	spin_lock_irqsave(&sp->msg_lock, flags);
	sp->wake = wake;
	sp->wake_ctx = ctx;
	spin_unlock_irqrestore(&sp->msg_lock, flags);
}

static bool shannon_ring_busy(struct shannon_ring *r)
{
	return shannon_ring_head(r) != shannon_ring_tail(r);
}

/*
 * The CP has let the link go. Allow it to be powered off, unless the AP
 * still has something for the CP: -EBUSY then. From here on, doorbells are
 * held.
 */
int shannon_pci_link_release(struct pci_dev *pdev)
{
	struct shannon_pci *sp = pci_get_drvdata(pdev);
	int i;

	guard(spinlock_irqsave)(&sp->msg_lock);
	if (sp->db_held || shannon_net_ul_busy(sp))
		return -EBUSY;
	for (i = 0; i < SHANNON_NUM_LINKS; i++)
		if (shannon_ring_busy(&sp->link[i].tx) ||
		    skb_queue_len(&sp->link[i].txq))
			return -EBUSY;
	sp->link_off = true;
	return 0;
}

/* The link is back: tell the CP, ring what was held and read the rings */
void shannon_pci_link_restored(struct pci_dev *pdev)
{
	struct shannon_pci *sp = pci_get_drvdata(pdev);

	scoped_guard(spinlock_irqsave, &sp->msg_lock) {
		sp->link_off = false;
		shannon_ring_db(sp, SHANNON_INT_LINK_ACK);
		if (sp->db_held) {
			sp->db_held = false;
			shannon_ring_db(sp, 0);
		}
	}
	schedule_work(&sp->cmd_work);
	local_bh_disable();
	shannon_net_kick(sp);
	local_bh_enable();
}

void shannon_rom_start(struct pci_dev *pdev)
{
	struct shannon_pci *sp = pci_get_drvdata(pdev);

	shannon_net_s5300(sp);
	shannon_ring_db(sp, 0);
}

static void shannon_send_cmd(struct shannon_pci *sp, u32 cmd)
{
	shannon_send_msg(sp, cmd2msg(cmd));
}

/* The rings for IPC, once the CP has started */
static void shannon_shm_ipc_init(struct shannon_pci *sp)
{
	void __iomem *shm = sp->shm;
	int i;

	writel(0, shm + SHM_MAGIC);
	writel(0, shm + SHM_ACCESS);
	for (i = 0; i < 4; i++) {
		writel(0, shm + SHM_FMT_PTR + 4 * i);
		writel(0, shm + SHM_RAW_PTR + 4 * i);
	}
	shannon_ipc_init(sp);
	writel(SHM_IPC_MAGIC, shm + SHM_MAGIC);
	writel(1, shm + SHM_ACCESS);
}

static void shannon_cmd_work(struct work_struct *work)
{
	struct shannon_pci *sp = container_of(work, struct shannon_pci, cmd_work);
	u32 msg = readl(sp->shm + SHM_CP2AP_MSG);
	u32 cmd = FIELD_GET(MSG_CMD_FIELD, msg);

	/* the rings, whatever the word: a command may hide a ring message */
	shannon_ipc_rx(sp, msg);

	if (!(msg & MSG_VALID) || !(msg & MSG_CMD))
		return;

	switch (cmd) {
	case CMD_INIT_START:
		if (sp->last_msg == msg)
			return;
		shannon_net_init_start(sp);
		shannon_send_cmd(sp, CMD_PIF_INIT_DONE);
		pci_info(sp->pdev, "INIT_START <- CP, PIF_INIT_DONE -> CP\n");
		break;
	case CMD_PHONE_START:
		if (!sp->online) {
			pci_info(sp->pdev, "PHONE_START <- CP, capabilities AP %#x %#x CP %#x %#x\n",
				 readl(sp->shm + SHM_CAP), readl(sp->shm + SHM_CAP + 8),
				 readl(sp->shm + SHM_CAP + 4), readl(sp->shm + SHM_CAP + 12));
			shannon_shm_ipc_init(sp);
			shannon_net_phone_start(sp);
		}
		shannon_send_cmd(sp, CMD_INIT_END);
		if (!sp->online)
			pci_info(sp->pdev, "online\n");
		sp->online = true;
		complete_all(&sp->online_done);
		break;
	case CMD_CRASH_RESET:
	case CMD_CRASH_EXIT:
		if (sp->last_msg != msg)
			pci_err(sp->pdev, "CP crash (cmd %#x)\n", cmd);
		sp->online = false;
		shannon_net_stop(sp);
		mutex_lock(&sp->ipc_lock);
		sp->ipc_up = false;
		mutex_unlock(&sp->ipc_lock);
		break;
	default:
		if (sp->last_msg != msg)
			pci_info(sp->pdev, "command %#x <- CP\n", cmd);
		break;
	}
	sp->last_msg = msg;
}

static irqreturn_t shannon_msi(int irq, void *data)
{
	struct shannon_pci *sp = data;
	int vec = irq - pci_irq_vector(sp->pdev, 0);

	if (vec >= 0 && vec < SHANNON_NUM_MSI)
		atomic_inc(&sp->msi_count[vec]);
	wake_up(&sp->rx_wait);
	schedule_work(&sp->cmd_work);
	/* the downlink has no interrupt of its own */
	shannon_net_kick(sp);
	return IRQ_HANDLED;
}

static void shannon_dump_state(struct shannon_pci *sp, const char *where)
{
	struct shannon_link *raw = &sp->link[SHANNON_RAW];

	pci_dbg(sp->pdev,
		"%s: magic %#x FMT TX %u/%u RX %u/%u RAW TX %u/%u RX %u/%u cp2ap_msg %#x cp2ap_status %#x msi %d %d %d %d\n",
		where, readl(sp->shm + SHM_MAGIC),
		readl(sp->shm + SHM_FMT_PTR), readl(sp->shm + SHM_FMT_PTR + 4),
		readl(sp->shm + SHM_FMT_PTR + 8), readl(sp->shm + SHM_FMT_PTR + 12),
		shannon_ring_head(&raw->tx), shannon_ring_tail(&raw->tx),
		shannon_ring_head(&raw->rx), shannon_ring_tail(&raw->rx),
		readl(sp->shm + SHM_CP2AP_MSG), readl(sp->shm + SHM_CP2AP_STATUS),
		atomic_read(&sp->msi_count[0]), atomic_read(&sp->msi_count[1]),
		atomic_read(&sp->msi_count[2]), atomic_read(&sp->msi_count[3]));
}

/*
 * The second boot stage: the boot loader takes the rest of the image over
 * the boot channel, section by section ("std_udl"). Each request is a frame
 * of its own and the boot loader answers each one with a 32-bit code. With
 * s = the section's index in the table of contents << 4:
 *
 *   start   0xa100 | s                         -> 0xc100 | s
 *   data    0xa10b | s, len + 8, total, offset -> 0xc10b | s
 *   crc     0xa301 | s, crc                    -> 0xc300 | s
 *   done    0xa00b / 0xa10d | s (see below)    -> 0xc00b / 0xc10d | s
 *   finish  0xa400                             -> 0xc400
 *
 * The table of contents goes first, as stage 1; the boot loader keeps it
 * and takes each later section's load address and size from it. Then come
 * the sections up to index 7 (the boot loader takes no later stage). NV_NORM,
 * NV_PROT and REPLAY carry no data in the image: theirs come from files of
 * the device's own.
 *
 * These are facts of the protocol, as stock cbd speaks it; no code is taken.
 */
#define UDL_CHUNK		0xc000
#define UDL_TIMEOUT_MS		3000
#define UDL_MAX_STAGE		7
#define SHANNON_TOC_ENTRIES	64

struct shannon_toc_entry {
	char name[12];
	__le32 offset;
	__le32 load_addr;
	__le32 size;
	__le32 crc;
	__le32 id;
} __packed;

static const struct {
	const char *section;
	const char *file;
} shannon_nv_files[] = {
	{ "NV_NORM", "nv_normal.bin" },
	{ "NV_PROT", "nv_protected.bin" },
	{ "REPLAY", "replay_region.bin" },
};

/* Send one request on the boot channel and check the answer */
static int shannon_udl_xfer(struct shannon_pci *sp, const void *req, u32 len,
			    const void *data, u32 data_len, u32 exp)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(UDL_TIMEOUT_MS);
	struct shannon_link *raw = &sp->link[SHANNON_RAW];
	u32 resp;
	u8 ch;
	int ret;

	while ((ret = shannon_ring_write_frame(sp, &raw->tx, SIT_CH_BOOT,
					       SIT_CFG_SINGLE, req, len,
				       data, data_len)) == -ENOSPC) {
		if (time_after(jiffies, timeout))
			return -ETIMEDOUT;
		usleep_range(100, 200);
	}
	if (ret)
		return ret;

	if (!wait_event_timeout(sp->rx_wait,
				shannon_ring_head(&raw->rx) != shannon_ring_tail(&raw->rx),
				msecs_to_jiffies(UDL_TIMEOUT_MS)))
		return -ETIMEDOUT;
	ret = shannon_ring_read_frame(sp, &raw->rx, &ch, &resp, sizeof(resp));
	if (ret != sizeof(resp))
		return ret < 0 ? ret : -EPROTO;
	if (ch != SIT_CH_BOOT || resp != exp) {
		pci_err(sp->pdev, "boot: answer %#x on channel %#x to %#x, expected %#x\n",
			resp, ch, get_unaligned_le32(req), exp);
		return -EPROTO;
	}
	return 0;
}

static int shannon_udl_cmd(struct shannon_pci *sp, u32 req, u32 exp)
{
	return shannon_udl_xfer(sp, &req, sizeof(req), NULL, 0, exp);
}

static int shannon_udl_section(struct shannon_pci *sp, const char *name,
			       const u8 *data, u32 size, u32 crc,
			       unsigned int stage, bool first)
{
	u32 s = (stage << 4) & 0xfff0, sent;
	struct {
		__le16 cmd;
		__le16 len;
		__le32 total;
		__le32 offset;
	} __packed frm;
	__le32 crcreq[2];
	int ret, try;

	/* the boot loader may need a few seconds before its first answer */
	for (try = 0; try < (first ? 15 : 1); try++) {
		ret = shannon_udl_cmd(sp, 0xa100 | s, 0xc100 | s);
		if (ret != -ETIMEDOUT)
			break;
	}
	if (ret) {
		pci_err(sp->pdev, "boot: %s stage %u start: %d\n", name, stage, ret);
		return ret;
	}

	for (sent = 0; sent < size; sent += UDL_CHUNK) {
		u32 chunk = min(size - sent, UDL_CHUNK);

		frm.cmd = cpu_to_le16(0xa10b | s);
		frm.len = cpu_to_le16(chunk + 8);
		frm.total = cpu_to_le32(size);
		frm.offset = cpu_to_le32(sent);
		ret = shannon_udl_xfer(sp, &frm, sizeof(frm), data + sent, chunk,
				       0xc10b | s);
		if (ret) {
			pci_err(sp->pdev, "boot: %s at %u of %u: %d\n", name, sent, size, ret);
			return ret;
		}
	}

	if (crc) {
		crcreq[0] = cpu_to_le32(0xa301 | s);
		crcreq[1] = cpu_to_le32(crc);
		ret = shannon_udl_xfer(sp, crcreq, sizeof(crcreq), NULL, 0, 0xc300 | s);
		if (ret) {
			pci_err(sp->pdev, "boot: %s crc: %d\n", name, ret);
			return ret;
		}
	}

	/* the first stage ends in a code of its own */
	if (first)
		ret = shannon_udl_cmd(sp, 0xa00b | (s & 0x5ff0), 0xc00b | (s & 0x3ff0));
	else
		ret = shannon_udl_cmd(sp, 0xa10d | (s & 0x5ef0), 0xc10d | (s & 0x3ef0));
	if (ret)
		pci_err(sp->pdev, "boot: %s stage %u done: %d\n", name, stage, ret);
	return ret;
}

static int shannon_boot_stage2(struct shannon_pci *sp, const char *fw_name)
{
	struct device *dev = &sp->pdev->dev;
	const struct shannon_toc_entry *toc;
	const struct firmware *fw;
	unsigned int i, j, n;
	ktime_t t0 = ktime_get();
	int ret;

	ret = request_firmware(&fw, fw_name, dev);
	if (ret)
		return ret;

	toc = (const void *)fw->data;
	if (fw->size < sizeof(*toc) * SHANNON_TOC_ENTRIES ||
	    strncmp(toc[0].name, "TOC", sizeof(toc[0].name))) {
		dev_err(dev, "boot: no table of contents in %s\n", fw_name);
		ret = -EINVAL;
		goto out;
	}
	for (n = 0; n < SHANNON_TOC_ENTRIES && toc[n].name[0]; n++) {
		u32 off = le32_to_cpu(toc[n].offset), size = le32_to_cpu(toc[n].size);

		if (off > fw->size || size > fw->size - off) {
			dev_err(dev, "boot: %.12s outside %s\n", toc[n].name, fw_name);
			ret = -EINVAL;
			goto out;
		}
	}

	ret = shannon_udl_section(sp, "TOC", fw->data, le32_to_cpu(toc[0].size),
				  le32_to_cpu(toc[0].crc), 1, true);
	if (ret)
		goto out;

	for (i = 1; i < n; i++) {
		const struct shannon_toc_entry *e = &toc[i];
		u32 size = le32_to_cpu(e->size);
		const struct firmware *nv = NULL;
		const u8 *data = fw->data + le32_to_cpu(e->offset);
		char name[sizeof(e->name) + 1];

		strscpy(name, e->name, sizeof(name));
		if (!strcmp(name, "BOOT") || !size)
			continue;
		if (i > UDL_MAX_STAGE) {
			dev_dbg(dev, "boot: %s, stage %u, not taken\n", name, i);
			continue;
		}

		for (j = 0; j < ARRAY_SIZE(shannon_nv_files); j++)
			if (!strcmp(name, shannon_nv_files[j].section))
				break;
		if (j < ARRAY_SIZE(shannon_nv_files)) {
			char *path = shannon_fw_path(fw_name, shannon_nv_files[j].file);

			if (!path) {
				ret = -ENOMEM;
				goto out;
			}
			ret = request_firmware(&nv, path, dev);
			kfree(path);
			if (ret)
				goto out;
			if (nv->size != size) {
				dev_err(dev, "boot: %s is %zu bytes, %s takes %u\n",
					shannon_nv_files[j].file, nv->size, name, size);
				release_firmware(nv);
				ret = -EINVAL;
				goto out;
			}
			data = nv->data;
		} else if (!le32_to_cpu(e->offset)) {
			dev_err(dev, "boot: %s has no data\n", name);
			ret = -EINVAL;
			goto out;
		}

		ret = shannon_udl_section(sp, name, data, size, le32_to_cpu(e->crc), i, false);
		release_firmware(nv);
		if (ret)
			goto out;
		dev_info(dev, "boot: %s, %u bytes\n", name, size);
	}

	ret = shannon_udl_cmd(sp, 0xa400, 0xc400);
	if (ret)
		dev_err(dev, "boot: finish: %d\n", ret);
	else
		dev_info(dev, "boot: image loaded in %lld ms\n",
			 ktime_ms_delta(ktime_get(), t0));
out:
	release_firmware(fw);
	return ret;
}

#define SHANNON_ONLINE_TIMEOUT_MS	10000

/*
 * The second boot stage, then the wait for the CP to come online. Called by
 * the control driver once the modem is on the link, with FW_NAME the image.
 */
int shannon_pci_boot(struct pci_dev *pdev, const char *fw_name)
{
	struct shannon_pci *sp;
	int ret;

	if (pdev->driver != &shannon_pci_driver)
		return -ENODEV;
	sp = pci_get_drvdata(pdev);

	reinit_completion(&sp->online_done);
	sp->online = false;
	sp->last_msg = 0;
	ret = shannon_boot_stage2(sp, fw_name);
	shannon_dump_state(sp, "after stage 2");
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&sp->online_done,
					 msecs_to_jiffies(SHANNON_ONLINE_TIMEOUT_MS))) {
		pci_err(pdev, "the CP did not come online\n");
		return -ETIMEDOUT;
	}
	return shannon_ipc_start(sp);
}

static int shannon_pci_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct shannon_pci *sp;
	struct resource res;
	int i, ret, nvec;

	/* 144d:a5a5 is also the ID of Samsung's own root ports */
	if (!of_device_is_compatible(dev->of_node, "pci144d,a5a5"))
		return -ENODEV;

	sp = devm_kzalloc(dev, sizeof(*sp), GFP_KERNEL);
	if (!sp)
		return -ENOMEM;
	sp->pdev = pdev;
	init_waitqueue_head(&sp->rx_wait);
	init_completion(&sp->online_done);
	spin_lock_init(&sp->msg_lock);
	mutex_init(&sp->ipc_lock);
	shannon_ipc_setup(sp);

	ret = of_reserved_mem_region_to_resource_byname(dev->of_node, "ipc", &res);
	if (ret)
		return dev_err_probe(dev, ret, "no ipc memory region\n");
	sp->shm_size = resource_size(&res);
	sp->shm = devm_ioremap_wc(dev, res.start, sp->shm_size);
	if (!sp->shm)
		return -ENOMEM;
	ret = shannon_net_map(sp);
	if (ret)
		return ret;
	shannon_ring_init(&sp->link[SHANNON_FMT].tx, sp->shm, SHM_FMT_PTR,
			  SHM_FMT_BUF, SHM_FMT_TXQ);
	shannon_ring_init(&sp->link[SHANNON_FMT].rx, sp->shm, SHM_FMT_PTR + 8,
			  SHM_FMT_BUF + SHM_FMT_TXQ, SHM_FMT_RXQ);
	shannon_ring_init(&sp->link[SHANNON_RAW].tx, sp->shm, SHM_RAW_PTR,
			  SHM_RAW_BUF, SHM_RAW_TXQ);
	shannon_ring_init(&sp->link[SHANNON_RAW].rx, sp->shm, SHM_RAW_PTR + 8,
			  SHM_RAW_BUF + SHM_RAW_TXQ, SHM_RAW_RXQ);

	ret = pcim_enable_device(pdev);
	if (ret)
		return dev_err_probe(dev, ret, "enable\n");
	pci_set_master(pdev);

	sp->bar0 = pcim_iomap_region(pdev, 0, "shannon");
	if (IS_ERR(sp->bar0))
		return dev_err_probe(dev, PTR_ERR(sp->bar0), "BAR 0\n");

	/* before the interrupts that queue it, so it is cancelled after them */
	ret = devm_work_autocancel(dev, &sp->cmd_work, shannon_cmd_work);
	if (ret)
		return ret;

	nvec = pci_alloc_irq_vectors(pdev, SHANNON_NUM_MSI, SHANNON_NUM_MSI, PCI_IRQ_MSI);
	if (nvec < 0)
		return dev_err_probe(dev, nvec, "%d MSI vectors\n", SHANNON_NUM_MSI);
	for (i = 0; i < nvec; i++) {
		ret = devm_request_irq(dev, pci_irq_vector(pdev, i), shannon_msi, 0,
				       "shannon", sp);
		if (ret)
			return dev_err_probe(dev, ret, "MSI %d\n", i);
	}

	pci_set_drvdata(pdev, sp);
	pci_info(pdev, "BAR 0 %pR, ipc %pR, %d MSI\n", &pdev->resource[0], &res, nvec);
	return 0;
}

static const struct pci_device_id shannon_pci_ids[] = {
	/* the class comes from a PCI quirk: the modem reports none */
	{ PCI_DEVICE(PCI_VENDOR_ID_SAMSUNG, 0xa5a5),
	  .class = PCI_CLASS_COMMUNICATION_OTHER << 8, .class_mask = 0xffff00 },
	{ }
};
MODULE_DEVICE_TABLE(pci, shannon_pci_ids);

/*
 * The control driver holds the modem's pci_dev and calls into this side
 * while the modem is on: only it takes the modem off the bus, so this
 * driver is not unbound from sysfs.
 */
struct pci_driver shannon_pci_driver = {
	.name = "shannon",
	.id_table = shannon_pci_ids,
	.probe = shannon_pci_probe,
	.driver.suppress_bind_attrs = true,
};

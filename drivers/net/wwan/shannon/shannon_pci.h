/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung Shannon modem (s5123): the PCI side's shared memory, rings and
 * state, shared by the boot (shannon_pci.c) and IPC (shannon_ipc.c) parts.
 */
#ifndef _SHANNON_PCI_H_
#define _SHANNON_PCI_H_

#include <linux/completion.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/pci.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define SHANNON_DB_OFFSET	0x60000
/* the doorbell value: the interrupt number, with bit 16 set */
#define SHANNON_DB_VALID	BIT(16)

/* the ipc region */
#define SHM_MAGIC		0x000
#define SHM_ACCESS		0x004
#define SHM_FMT_PTR		0x008	/* TX head, TX tail, RX head, RX tail */
#define SHM_RAW_PTR		0x018
#define SHM_SRINFO_OFF		0x064
#define SHM_CAP_OFF		0x070
#define SHM_AP2CP_MSG		0x800
#define SHM_CP2AP_MSG		0x804
#define SHM_AP2CP_STATUS	0x808
#define SHM_CP2AP_STATUS	0x80c
#define SHM_FMT_BUF		0x1000
#define SHM_FMT_TXQ		0x1000
#define SHM_FMT_RXQ		0x1000
#define SHM_RAW_BUF		0x3000
#define SHM_RAW_TXQ		0x1fd000
#define SHM_RAW_RXQ		0x200000
#define SHM_HANDOVER		0x82c
#define SHM_SRINFO		0x300
#define SHM_CAP			0x0a0
#define SHM_CAP_LEN		0x10	/* two parts, AP and CP word each */

#define SHM_BOOT_MAGIC		0xbdbd
#define SHM_IPC_MAGIC		0xaa

/* ap2cp_msg / cp2ap_msg: a valid word, either ring bits or a command */
#define MSG_VALID		BIT(7)
#define MSG_CMD			BIT(6)
#define MSG_CMD_FIELD		GENMASK(5, 0)
#define CMD_INIT_START		0x01
#define CMD_INIT_END		0x02
#define CMD_CRASH_RESET		0x07
#define CMD_PHONE_START		0x08
#define CMD_CRASH_EXIT		0x09
#define CMD_PIF_INIT_DONE	0x0d
#define cmd2msg(c)		(MSG_VALID | MSG_CMD | (c))

/* ap2cp_status: dual SIM detect */
#define SHM_STATUS_DS_DET	GENMASK(15, 14)

/* SIT frame header */
#define SIT_SYNC		0xabcd
#define SIT_HDR_LEN		12
#define SIT_CFG_SINGLE		0xc000
#define SIT_CH_BOOT		0xf1

#define SHANNON_NUM_MSI		4

struct shannon_ring {
	void __iomem *ptr;	/* head, tail */
	void __iomem *buf;
	u32 size;
};

/* The two IPC links: FMT (control) and RAW, each a TX and a RX ring */
enum shannon_link_id {
	SHANNON_FMT,
	SHANNON_RAW,
	SHANNON_NUM_LINKS,
};

struct shannon_link {
	struct shannon_ring tx, rx;
	u32 send;		/* the ap2cp_msg / cp2ap_msg bits of this link */
	u32 req_ack;
	u32 res_ack;
	struct sk_buff_head txq;
	bool tx_req_ack;	/* asked the CP to tell when it has read TX */
};

#define SHANNON_NUM_PORTS	4

/* the PDP contexts that can carry data: SIT cid 1..30 */
#define SHANNON_MAX_CID		30

struct shannon_port;

struct shannon_pci {
	struct pci_dev *pdev;
	void __iomem *bar0;
	void __iomem *shm;
	resource_size_t shm_size;
	struct shannon_link link[SHANNON_NUM_LINKS];
	struct work_struct cmd_work;
	u32 last_msg;
	bool online;
	struct completion online_done;
	u16 tx_seq;
	u8 tx_ch_seq[256];
	atomic_t msi_count[SHANNON_NUM_MSI];
	wait_queue_head_t rx_wait;
	spinlock_t msg_lock;	/* ap2cp_msg, the doorbell and the fields below */
	/* the link is powered off: doorbells wait until it is back */
	bool link_off;
	bool db_held;
	void (*wake)(void *ctx);
	void *wake_ctx;

	/* IPC, once the CP is online */
	struct mutex ipc_lock;	/* ipc_up and the ports, against RX */
	bool ipc_up;
	struct delayed_work tx_work;
	struct shannon_port *ports[SHANNON_NUM_PORTS];

	/* the packet processors (shannon_net.c) */
	void __iomem *pp_dl;
	void __iomem *pp_ul;
	struct net_device *pp_napi_dev;
	struct napi_struct pp_napi;
	bool pp_napi_on;
	const struct shannon_layout *layout;
	u32 pp_next_queue;
	u32 pp_dl_done[4];		/* the next downlink descriptor to read */
	struct dentry *pp_debugfs;	/* the WWAN device's directory */
	/* for debugfs: the downlink's in NAPI, the uplink's under pp_ul_lock */
	unsigned long pp_dl_nolink;	/* packets for a channel with no running link */
	unsigned long pp_dl_bad;	/* descriptors that failed the checks */
	unsigned long pp_dl_bad_rear;
	unsigned long pp_ul_stops;	/* the normal queue full, a link stopped */
	unsigned long pp_ul_bad_rear;
	spinlock_t pp_ul_lock;	/* the uplink queues and the fields below */
	struct hrtimer pp_ul_timer;
	u32 pp_ul_done[2];	/* the next uplink descriptor to write, per queue */
	u32 pp_ul_fore[2];	/* the last fore_ptr given to the CP, per queue */
	u32 pp_ul_quota;
	bool pp_ul_end_by_cp;
	bool pp_ul_active;
	bool pp_ul_full;	/* a link stopped its queue for want of room */
	/* the data links by SIT cid, set under RTNL */
	struct net_device __rcu *pp_links[SHANNON_MAX_CID + 1];
};

static inline u32 shannon_ring_head(struct shannon_ring *r)
{
	return readl(r->ptr);
}

static inline u32 shannon_ring_tail(struct shannon_ring *r)
{
	return readl(r->ptr + 4);
}

void shannon_ring_init(struct shannon_ring *r, void __iomem *shm,
		       u32 ptr, u32 buf, u32 size);
int shannon_ring_write_frame(struct shannon_pci *sp, struct shannon_ring *r,
			     u8 ch, u16 cfg, const void *d1, u32 len1,
			     const void *d2, u32 len2);
int shannon_ring_read_frame(struct shannon_pci *sp, struct shannon_ring *r,
			    u8 *ch, void *data, u32 max);
void shannon_send_msg(struct shannon_pci *sp, u32 msg);

void shannon_ipc_setup(struct shannon_pci *sp);
void shannon_ipc_init(struct shannon_pci *sp);
int shannon_ipc_start(struct shannon_pci *sp);
void shannon_ipc_stop(struct shannon_pci *sp);
void shannon_ipc_rx(struct shannon_pci *sp, u32 msg);

bool shannon_net_raw_channel(struct shannon_pci *sp, u8 ch);
void shannon_net_raw_rx(struct shannon_pci *sp, u8 ch, struct sk_buff *skb);
void shannon_net_s5300(struct shannon_pci *sp);
int shannon_net_map(struct shannon_pci *sp);
void shannon_net_init_start(struct shannon_pci *sp);
void shannon_net_phone_start(struct shannon_pci *sp);
void shannon_net_stop(struct shannon_pci *sp);
void shannon_net_kick(struct shannon_pci *sp);
bool shannon_net_ul_busy(struct shannon_pci *sp);

#endif /* _SHANNON_PCI_H_ */

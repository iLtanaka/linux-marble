// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon modem (s5123): the packet processors that carry IP data.
 *
 * Data does not go through the SIT rings: each direction has a packet
 * processor in its own reserved region of host memory, which the CP reaches
 * at a fixed address of its own (the AP never tells it where they are).
 * Each region starts with an info block, then a table of descriptors, then
 * the packet buffers.
 *
 * Downlink (CP to AP): one queue of 16-byte descriptors, descriptor i always
 * pointing at buffer i. The CP fills descriptors and moves rear_ptr; the AP
 * reads them from where it stopped, then gives the slots back by moving
 * fore_ptr. The AP lays the queue out on every INIT_START, before
 * PIF_INIT_DONE.
 *
 * Uplink (AP to CP): two queues (high priority, normal) of 32-byte
 * descriptors. The AP advertises the uplink processor in its capabilities
 * at INIT_START; the CP then writes its quota and whether it or the AP marks
 * the end of a batch, and at PHONE_START the AP lays the queues out.
 *
 * With the channel-extension capability, the data channel of PDP context n
 * is 180 + n.
 *
 * Each PDP context that carries data is a WWAN link of its own, with the
 * SIT cid as its link id, made by userspace once the data call is up. All
 * links share the downlink queue, which one NAPI instance reads on every
 * interrupt from the CP, and the normal uplink queue: a packet is copied
 * into the next slot, and a short timer gives the CP what was written since
 * it last ran, with one doorbell for the batch.
 *
 * The layout and the meaning of the words are facts of the CP's IPC, from
 * the Pixel 6 stock device tree and Samsung's cpif driver (GPL-2.0), read
 * for them; no code is taken from it.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/if_arp.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/of_reserved_mem.h>
#include <linux/rtnetlink.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/wwan.h>

#include "shannon_pci.h"

/* The CP's address of the downlink region; the uplink region follows it. */
#define PP_CP_BASE		0x20000000
#define PP_UL_CP_OFFSET		0x06000000

#define PP_PKT			2048

/* downlink region */
#define PP_DL_DESC_OFF		0x1000
#define PP_DL_DESC_SIZE		0xff000
#define PP_DL_BUFF_OFF		0x100000
#define PP_DL_BUFF_SIZE		0x1b00000
#define PP_DL_DESC_LEN		16
#define PP_DL_NUM_DESC		(PP_DL_BUFF_SIZE / PP_PKT)

/* info v2: the first word, then one queue's 5 words */
#define PP_DL_NUM_QUEUES	GENMASK(3, 0)
#define PP_DL_DESC_MODE		GENMASK(5, 4)
#define PP_DL_MODE_SKTBUF	1
#define PP_DL_MAX_PKT		GENMASK(23, 8)
#define PP_Q_DESC		0x0	/* in each queue's info: CP address of the descriptors */
#define PP_Q_NUM		0x4	/* the number of descriptors */
#define PP_Q_BUFF		0x8	/* CP address of the buffers */
#define PP_Q_FORE		0xc
#define PP_Q_REAR		0x10
#define PP_Q_INFO_LEN		0x14
#define PP_DL_Q0		0x4

/* a downlink descriptor's first 8 bytes: the buffer, control and status */
#define PP_DL_ADDR		GENMASK_ULL(35, 0)
#define PP_DL_CTRL		GENMASK_ULL(47, 40)
#define PP_DL_CTRL_HEAD		BIT(7)
#define PP_DL_CTRL_RINGEND	BIT(3)
#define PP_DL_STATUS		GENMASK_ULL(55, 48)
#define PP_DL_ST_TCPCF		BIT(2)	/* TCP/UDP checksum failed */
#define PP_DL_ST_IPCSF		BIT(3)	/* IP header checksum failed */
#define PP_DL_ST_IGNR		BIT(4)	/* the checksums were not checked */
#define PP_DL_ST_TCPC		BIT(5)	/* TCP/UDP checksum checked */
#define PP_DL_ST_IPCS		BIT(6)	/* IP header checksum checked */
/* its second 8 bytes: length, filter result, information, channel, flags */
#define PP_DL_LEN		GENMASK_ULL(15, 0)
#define PP_DL_CH		GENMASK_ULL(55, 48)

/* uplink region */
#define PP_UL_DESC_OFF		0x1000
#define PP_UL_DESC_SIZE		0x20000
#define PP_UL_BUFF_OFF		0x21000
#define PP_UL_BUFF_SIZE		0x3df000
#define PP_UL_NUM_QUEUES	2
#define PP_UL_DESC_LEN		32
#define PP_UL_Q_BUFF_SIZE	(PP_UL_BUFF_SIZE / PP_UL_NUM_QUEUES)
#define PP_UL_NUM_DESC		(PP_UL_Q_BUFF_SIZE / PP_PKT)

/*
 * An uplink descriptor: data size, total size (both 20 bits), the CP's
 * address of the slot (36 bits), the end-of-batch bit, and the channel.
 */
#define PP_UL_D_DATA		0x00
#define PP_UL_D_TOTAL		0x04
#define PP_UL_D_ADDR		0x08
#define PP_UL_D_LAST		0x10
#define PP_UL_D_CTRL		0x14
#define PP_UL_D_RSVD		0x18
#define PP_UL_SIZE		GENMASK(19, 0)
#define PP_UL_LAST		BIT(0)
#define PP_UL_LCID		GENMASK(15, 8)
/* the CP wants this much more in data_size than the packet holds */
#define PP_UL_PAD		76
#define PP_UL_MAX_PKT		(PP_PKT - PP_UL_PAD)
#define PP_UL_Q_HIPRIO		0
#define PP_UL_Q_NORM		1
/* how long uplink packets wait for others before the doorbell, as stock */
#define PP_UL_PERIOD_NS		NSEC_PER_MSEC

#define SHANNON_CH_DATA0	180
/* the doorbell word for new uplink data: the RAW link's send bit */
#define MSG_SEND_DATA		BIT(0)

/* the uplink info's first two words: the AP's, then the CP's */
#define PP_UL_INFO_NUM_QUEUES	GENMASK(3, 0)
#define PP_UL_INFO_END_BY_CP	BIT(24)
#define PP_UL_INFO_QUOTA	GENMASK(15, 0)	/* second word */
#define PP_UL_Q0		0x8

/* capabilities, part 0 */
#define CAP_PKTPROC_UL		BIT_U32(0)
#define CAP_CH_EXTENSION	BIT_U32(1)
#define SHANNON_AP_CAPS		(CAP_PKTPROC_UL | CAP_CH_EXTENSION)

static_assert(PP_DL_NUM_DESC * PP_DL_DESC_LEN <= PP_DL_DESC_SIZE);
static_assert(PP_DL_DESC_OFF + PP_DL_DESC_SIZE == PP_DL_BUFF_OFF);
static_assert(PP_UL_NUM_QUEUES * PP_UL_NUM_DESC * PP_UL_DESC_LEN <= PP_UL_DESC_SIZE);
static_assert(PP_UL_DESC_OFF + PP_UL_DESC_SIZE == PP_UL_BUFF_OFF);
static_assert(PP_UL_D_RSVD + 8 == PP_UL_DESC_LEN);

/* Offsets within the CP's packet window. Only the normal TX queue is
 * used, but both queues must be described to firmware at PHONE_START.
 */
struct shannon_layout {
	u32 queues;
	u32 rx_size;
	u32 rx_count;
	u32 tx_base;
	u32 tx_buffer;
	u32 tx_stride;
	u32 tx_count[PP_UL_NUM_QUEUES];
};

static const struct shannon_layout s5123_layout = {
	.queues = 1,
	.rx_size = PP_PKT,
	.rx_count = PP_DL_NUM_DESC,
	.tx_base = PP_CP_BASE + PP_UL_CP_OFFSET,
	.tx_buffer = PP_UL_BUFF_OFF,
	.tx_stride = PP_UL_Q_BUFF_SIZE,
	.tx_count = { PP_UL_NUM_DESC, PP_UL_NUM_DESC },
};

/* S5300 splits the 28 MiB DL window into four queues and follows
 * it immediately with the 4 MiB UL window. Priority slots are 1 KiB.
 */
static const struct shannon_layout s5300_layout = {
	.queues = 4,
	.rx_size = 1584,
	.rx_count = PP_DL_BUFF_SIZE / 4 / 1584,
	.tx_base = PP_CP_BASE + 0x1c00000,
	.tx_buffer = 0x90000,
	.tx_stride = 0x1b8000,
	.tx_count = { 0x1b8000 / SZ_1K, 0x1b8000 / PP_PKT },
};

void shannon_net_s5300(struct shannon_pci *sp)
{
	sp->layout = &s5300_layout;
}

struct shannon_net_link {
	struct shannon_pci *sp;
	u32 cid;
};

static u32 pp_next(u32 i, u32 n, u32 num)
{
	i += n;
	return i >= num ? i - num : i;
}

/* ---- downlink ---- */

static bool shannon_net_csum_ok(u8 status)
{
	if (status & (PP_DL_ST_IGNR | PP_DL_ST_IPCSF | PP_DL_ST_TCPCF))
		return false;
	return (status & (PP_DL_ST_IPCS | PP_DL_ST_TCPC)) == (PP_DL_ST_IPCS | PP_DL_ST_TCPC);
}

/* The S5300 also delivers IP packets (including DNS replies) on RAW. */
bool shannon_net_raw_channel(struct shannon_pci *sp, u8 ch)
{
	return sp->layout == &s5300_layout && ch > SHANNON_CH_DATA0 &&
	       ch <= SHANNON_CH_DATA0 + SHANNON_MAX_CID;
}

/* Called from the IPC worker for a complete frame on a data channel. */
void shannon_net_raw_rx(struct shannon_pci *sp, u8 ch, struct sk_buff *skb)
{
	struct net_device *ndev;

	rcu_read_lock_bh();
	ndev = rcu_dereference_bh(sp->pp_links[ch - SHANNON_CH_DATA0]);
	if (!ndev || !netif_running(ndev))
		goto drop;

	if (!skb->len || skb->len > READ_ONCE(ndev->mtu))
		goto error;
	switch (skb->data[0] >> 4) {
	case 4:
		skb->protocol = htons(ETH_P_IP);
		break;
	case 6:
		skb->protocol = htons(ETH_P_IPV6);
		break;
	default:
		goto error;
	}

	/* RAW has no checksum metadata. Leave validation to the stack. */
	skb->dev = ndev;
	skb_reset_mac_header(skb);
	skb_reset_network_header(skb);
	dev_sw_netstats_rx_add(ndev, skb->len);
	netif_rx(skb);
	rcu_read_unlock_bh();
	return;

error:
	DEV_STATS_INC(ndev, rx_errors);
drop:
	rcu_read_unlock_bh();
	kfree_skb(skb);
}

/* One downlink descriptor: its packet goes to the link of its channel. */
static void shannon_net_rx_one(struct shannon_pci *sp, void __iomem *desc)
{
	u64 w0 = readq_relaxed(desc);
	u64 w1 = readq_relaxed(desc + 8);
	u64 off = FIELD_GET(PP_DL_ADDR, w0) - (PP_CP_BASE + PP_DL_BUFF_OFF);
	u32 len = FIELD_GET(PP_DL_LEN, w1);
	u32 ch = FIELD_GET(PP_DL_CH, w1);
	struct net_device *ndev = NULL;
	struct sk_buff *skb;
	u8 ver;

	/* the CP's words are checked before they are used */
	if (ch > SHANNON_CH_DATA0 && ch <= SHANNON_CH_DATA0 + SHANNON_MAX_CID)
		ndev = rcu_dereference(sp->pp_links[ch - SHANNON_CH_DATA0]);
	if (!ndev || !netif_running(ndev)) {
		sp->pp_dl_nolink++;
		return;
	}
	if (!len || len > sp->layout->rx_size || off >= PP_DL_BUFF_SIZE ||
	    off + len > PP_DL_BUFF_SIZE) {
		dev_err_ratelimited(&sp->pdev->dev, "downlink: bad descriptor %#llx %#llx\n",
				    w0, w1);
		sp->pp_dl_bad++;
		DEV_STATS_INC(ndev, rx_errors);
		return;
	}

	skb = napi_alloc_skb(&sp->pp_napi, len);
	if (!skb) {
		DEV_STATS_INC(ndev, rx_dropped);
		return;
	}
	memcpy_fromio(skb_put(skb, len), sp->pp_dl + PP_DL_BUFF_OFF + off, len);

	ver = skb->data[0] >> 4;
	if (ver == 4) {
		skb->protocol = htons(ETH_P_IP);
	} else if (ver == 6) {
		skb->protocol = htons(ETH_P_IPV6);
	} else {
		sp->pp_dl_bad++;
		DEV_STATS_INC(ndev, rx_errors);
		dev_kfree_skb_any(skb);
		return;
	}
	if (shannon_net_csum_ok(FIELD_GET(PP_DL_STATUS, w0)))
		skb->ip_summed = CHECKSUM_UNNECESSARY;
	skb->dev = ndev;
	skb_reset_mac_header(skb);
	skb_reset_network_header(skb);
	dev_sw_netstats_rx_add(ndev, len);
	napi_gro_receive(&sp->pp_napi, skb);
}

/*
 * Read the downlink queue from where the AP stopped to the CP's rear_ptr,
 * then give the slots back.
 */
static int shannon_net_poll(struct napi_struct *napi, int budget)
{
	struct shannon_pci *sp = container_of(napi, struct shannon_pci, pp_napi);
	const struct shannon_layout *layout = sp->layout;
	u32 count = layout->rx_count;
	u32 pass;
	int n = 0;

	rcu_read_lock();
	for (pass = 0; pass < layout->queues && n < budget; pass++) {
		u32 qi = sp->pp_next_queue;
		void __iomem *q = sp->pp_dl + PP_DL_Q0 + qi * PP_Q_INFO_LEN;
		void __iomem *desc = sp->pp_dl + PP_DL_DESC_OFF;
		u32 done = sp->pp_dl_done[qi];
		u32 rear = readl(q + PP_Q_REAR);

		sp->pp_next_queue = (qi + 1) % layout->queues;
		if (rear >= count) {
			sp->pp_dl_bad_rear++;
			continue;
		}
		if (done == rear)
			continue;
		while (n < budget && done != rear) {
			shannon_net_rx_one(sp, desc + (qi * count + done) * PP_DL_DESC_LEN);
			done = pp_next(done, 1, count);
			n++;
		}
		sp->pp_dl_done[qi] = done;
		writel(pp_next(done, count - 1, count), q + PP_Q_FORE);
	}
	rcu_read_unlock();

	if (n < budget)
		napi_complete_done(napi, n);
	return n;
}

/* An interrupt from the CP: there may be downlink packets */
void shannon_net_kick(struct shannon_pci *sp)
{
	napi_schedule(&sp->pp_napi);
}

/* ---- uplink ---- */

static void __iomem *pp_ul_desc(struct shannon_pci *sp, u32 qi, u32 i)
{
	return sp->pp_ul + PP_UL_DESC_OFF + (qi * sp->layout->tx_count[0] + i) * PP_UL_DESC_LEN;
}

/* The free slots of uplink queue QI, with pp_ul_lock held; -1: CP gone bad */
static int shannon_net_ul_space(struct shannon_pci *sp, u32 qi)
{
	void __iomem *q = sp->pp_ul + PP_UL_Q0 + qi * PP_Q_INFO_LEN;
	u32 rear = readl(q + PP_Q_REAR);
	u32 done = sp->pp_ul_done[qi];

	if (rear >= sp->layout->tx_count[qi])
		return -1;
	return pp_next(rear, sp->layout->tx_count[qi] - 1 - done, sp->layout->tx_count[qi]);
}

static void shannon_net_wake_links(struct shannon_pci *sp, bool carrier)
{
	struct net_device *ndev;
	int i;

	rcu_read_lock();
	for (i = 1; i <= SHANNON_MAX_CID; i++) {
		ndev = rcu_dereference(sp->pp_links[i]);
		if (!ndev)
			continue;
		if (carrier)
			netif_carrier_on(ndev);
		netif_wake_queue(ndev);
	}
	rcu_read_unlock();
}

/*
 * The CP has the AP mark batch ends: the last descriptor of every QUOTA,
 * and of the batch.
 */
static void shannon_net_ul_mark_end(struct shannon_pci *sp, u32 qi, u32 i)
{
	writel_relaxed(PP_UL_LAST,
		       pp_ul_desc(sp, qi, i % sp->layout->tx_count[qi]) + PP_UL_D_LAST);
}

static void shannon_net_ul_mark_ends(struct shannon_pci *sp, u32 qi, u32 fore, u32 done)
{
	u32 count = pp_next(done, sp->layout->tx_count[qi] - fore, sp->layout->tx_count[qi]);
	u32 k;

	for (k = sp->pp_ul_quota; k < count; k += sp->pp_ul_quota)
		shannon_net_ul_mark_end(sp, qi, fore + k - 1);
	shannon_net_ul_mark_end(sp, qi, fore + count - 1);
}

/* Give the CP what was written since the last run, with one doorbell */
static enum hrtimer_restart shannon_net_ul_timer(struct hrtimer *t)
{
	struct shannon_pci *sp = container_of(t, struct shannon_pci, pp_ul_timer);
	bool ring = false, wake = false, again = false;
	u32 qi;

	spin_lock(&sp->pp_ul_lock);
	if (!sp->pp_ul_active) {
		spin_unlock(&sp->pp_ul_lock);
		return HRTIMER_NORESTART;
	}
	for (qi = 0; qi < PP_UL_NUM_QUEUES; qi++) {
		u32 fore = sp->pp_ul_fore[qi];
		u32 done = sp->pp_ul_done[qi];

		if (fore == done)
			continue;
		if (!sp->pp_ul_end_by_cp)
			shannon_net_ul_mark_ends(sp, qi, fore, done);
		/* the descriptors and the packets before the pointer that hands them over */
		writel(done, sp->pp_ul + PP_UL_Q0 + qi * PP_Q_INFO_LEN + PP_Q_FORE);
		sp->pp_ul_fore[qi] = done;
		ring = true;
	}
	if (sp->pp_ul_full) {
		if (shannon_net_ul_space(sp, PP_UL_Q_NORM) > 0) {
			sp->pp_ul_full = false;
			wake = true;
		} else {
			again = true;
		}
	}
	spin_unlock(&sp->pp_ul_lock);

	if (ring)
		shannon_send_msg(sp, MSG_VALID | MSG_SEND_DATA);
	if (wake)
		shannon_net_wake_links(sp, false);
	if (!again)
		return HRTIMER_NORESTART;
	hrtimer_forward_now(t, ns_to_ktime(PP_UL_PERIOD_NS));
	return HRTIMER_RESTART;
}

/* Called with pp_ul_lock held */
static void shannon_net_ul_arm(struct shannon_pci *sp)
{
	if (!hrtimer_is_queued(&sp->pp_ul_timer))
		hrtimer_start(&sp->pp_ul_timer, ns_to_ktime(PP_UL_PERIOD_NS),
			      HRTIMER_MODE_REL_SOFT);
}

/* Written to the uplink but not yet given to the CP: the link must stay on */
bool shannon_net_ul_busy(struct shannon_pci *sp)
{
	u32 qi;

	guard(spinlock_irqsave)(&sp->pp_ul_lock);
	if (!sp->pp_ul_active)
		return false;
	for (qi = 0; qi < PP_UL_NUM_QUEUES; qi++)
		if (sp->pp_ul_fore[qi] != sp->pp_ul_done[qi])
			return true;
	return false;
}

static netdev_tx_t shannon_net_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct shannon_net_link *link = wwan_netdev_drvpriv(ndev);
	struct shannon_pci *sp = link->sp;
	const u32 qi = PP_UL_Q_NORM;
	void __iomem *desc;
	u32 len = skb->len;
	u32 done;
	int space;

	if (len > PP_UL_MAX_PKT || skb_linearize(skb))
		goto drop;

	spin_lock_bh(&sp->pp_ul_lock);
	if (!sp->pp_ul_active) {
		spin_unlock_bh(&sp->pp_ul_lock);
		goto drop;
	}
	space = shannon_net_ul_space(sp, qi);
	if (space < 0) {
		sp->pp_ul_bad_rear++;
		spin_unlock_bh(&sp->pp_ul_lock);
		dev_err_ratelimited(&sp->pdev->dev, "uplink: rear_ptr out of range\n");
		goto drop;
	}
	if (!space) {
		netif_stop_queue(ndev);
		sp->pp_ul_stops++;
		sp->pp_ul_full = true;
		shannon_net_ul_arm(sp);
		spin_unlock_bh(&sp->pp_ul_lock);
		return NETDEV_TX_BUSY;
	}

	done = sp->pp_ul_done[qi];
	memcpy_toio(sp->pp_ul + sp->layout->tx_buffer + qi * sp->layout->tx_stride + done * PP_PKT,
		    skb->data, len);
	desc = pp_ul_desc(sp, qi, done);
	writel_relaxed(FIELD_PREP(PP_UL_SIZE, len + PP_UL_PAD), desc + PP_UL_D_DATA);
	writel_relaxed(FIELD_PREP(PP_UL_SIZE, len + PP_UL_PAD), desc + PP_UL_D_TOTAL);
	writeq_relaxed(sp->layout->tx_base + sp->layout->tx_buffer +
		       qi * sp->layout->tx_stride + (u64)done * PP_PKT, desc + PP_UL_D_ADDR);
	writel_relaxed(0, desc + PP_UL_D_LAST);
	writel_relaxed(FIELD_PREP(PP_UL_LCID, SHANNON_CH_DATA0 + link->cid),
		       desc + PP_UL_D_CTRL);
	writeq_relaxed(0, desc + PP_UL_D_RSVD);
	sp->pp_ul_done[qi] = pp_next(done, 1, sp->layout->tx_count[qi]);
	if (space == 1) {
		netif_stop_queue(ndev);
		sp->pp_ul_stops++;
		sp->pp_ul_full = true;
	}
	shannon_net_ul_arm(sp);
	spin_unlock_bh(&sp->pp_ul_lock);

	dev_sw_netstats_tx_add(ndev, 1, len);
	dev_consume_skb_any(skb);
	return NETDEV_TX_OK;

drop:
	DEV_STATS_INC(ndev, tx_dropped);
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

/* ---- links ---- */

static int shannon_net_open(struct net_device *ndev)
{
	struct shannon_net_link *link = wwan_netdev_drvpriv(ndev);

	if (READ_ONCE(link->sp->pp_ul_active))
		netif_carrier_on(ndev);
	netif_start_queue(ndev);
	return 0;
}

static int shannon_net_close(struct net_device *ndev)
{
	netif_stop_queue(ndev);
	return 0;
}

static const struct net_device_ops shannon_net_ops = {
	.ndo_open = shannon_net_open,
	.ndo_stop = shannon_net_close,
	.ndo_start_xmit = shannon_net_xmit,
};

static void shannon_net_setup(struct net_device *ndev)
{
	ndev->header_ops = NULL;
	ndev->type = ARPHRD_RAWIP;
	ndev->hard_header_len = 0;
	ndev->addr_len = 0;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->netdev_ops = &shannon_net_ops;
	ndev->mtu = ETH_DATA_LEN;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = PP_UL_MAX_PKT;
	ndev->tx_queue_len = 1000;
	ndev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	ndev->needs_free_netdev = true;
}

/* A link for the data call of PDP context IF_ID, under RTNL */
static int shannon_net_newlink(void *ctx, struct net_device *ndev, u32 if_id,
			       struct netlink_ext_ack *extack)
{
	struct shannon_net_link *link = wwan_netdev_drvpriv(ndev);
	struct shannon_pci *sp = ctx;
	int ret;

	if (if_id < 1 || if_id > SHANNON_MAX_CID) {
		NL_SET_ERR_MSG_MOD(extack, "the link id is the PDP context, 1 to 30");
		return -EINVAL;
	}
	if (rtnl_dereference(sp->pp_links[if_id]))
		return -EEXIST;

	link->sp = sp;
	link->cid = if_id;
	netif_carrier_off(ndev);
	ret = register_netdevice(ndev);
	if (ret)
		return ret;
	rcu_assign_pointer(sp->pp_links[if_id], ndev);
	return 0;
}

static void shannon_net_dellink(void *ctx, struct net_device *ndev,
				struct list_head *head)
{
	struct shannon_net_link *link = wwan_netdev_drvpriv(ndev);
	struct shannon_pci *sp = ctx;

	RCU_INIT_POINTER(sp->pp_links[link->cid], NULL);
	/* no downlink packet is on its way to it any more */
	synchronize_net();
	unregister_netdevice_queue(ndev, head);
}

static const struct wwan_ops shannon_wwan_ops = {
	.priv_size = sizeof(struct shannon_net_link),
	.setup = shannon_net_setup,
	.newlink = shannon_net_newlink,
	.dellink = shannon_net_dellink,
};

/* ---- debugfs ---- */

static void shannon_net_show_queue(struct seq_file *s, const char *name,
				   void __iomem *q, u32 done)
{
	seq_printf(s, "%s: fore %u rear %u done %u of %u\n", name,
		   readl(q + PP_Q_FORE), readl(q + PP_Q_REAR), done, readl(q + PP_Q_NUM));
}

/* The queues' indexes and the counts of what went wrong, as stock's status */
static int shannon_net_pktproc_show(struct seq_file *s, void *unused)
{
	struct shannon_pci *sp = s->private;
	static const char * const ul_names[PP_UL_NUM_QUEUES] = {
		"uplink 0 (high priority)", "uplink 1",
	};
	u32 ul_done[PP_UL_NUM_QUEUES], qi;
	bool active, end_by_cp;
	unsigned long stops, bad_rear;
	u32 quota;

	for (qi = 0; qi < sp->layout->queues; qi++)
		shannon_net_show_queue(s, "downlink", sp->pp_dl + PP_DL_Q0 + qi * PP_Q_INFO_LEN,
				       READ_ONCE(sp->pp_dl_done[qi]));
	seq_printf(s, "  no link %lu, bad descriptors %lu, bad rear %lu\n",
		   READ_ONCE(sp->pp_dl_nolink), READ_ONCE(sp->pp_dl_bad),
		   READ_ONCE(sp->pp_dl_bad_rear));

	spin_lock_bh(&sp->pp_ul_lock);
	memcpy(ul_done, sp->pp_ul_done, sizeof(ul_done));
	active = sp->pp_ul_active;
	end_by_cp = sp->pp_ul_end_by_cp;
	quota = sp->pp_ul_quota;
	stops = sp->pp_ul_stops;
	bad_rear = sp->pp_ul_bad_rear;
	spin_unlock_bh(&sp->pp_ul_lock);

	for (qi = 0; qi < PP_UL_NUM_QUEUES; qi++)
		shannon_net_show_queue(s, ul_names[qi],
				       sp->pp_ul + PP_UL_Q0 + qi * PP_Q_INFO_LEN, ul_done[qi]);
	seq_printf(s, "  %s, %s ends batches, quota %u, queue full %lu, bad rear %lu\n",
		   active ? "active" : "inactive", end_by_cp ? "CP" : "AP", quota,
		   stops, bad_rear);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(shannon_net_pktproc);

static void shannon_net_debugfs_init(struct shannon_pci *sp)
{
	struct dentry *dir = wwan_get_debugfs_dir(&sp->pdev->dev);

	if (IS_ERR_OR_NULL(dir))
		return;
	sp->pp_debugfs = dir;
	debugfs_create_file("pktproc", 0400, dir, sp, &shannon_net_pktproc_fops);
}

static void shannon_net_debugfs_exit(struct shannon_pci *sp)
{
	if (!sp->pp_debugfs)
		return;
	debugfs_lookup_and_remove("pktproc", sp->pp_debugfs);
	wwan_put_debugfs_dir(sp->pp_debugfs);
	sp->pp_debugfs = NULL;
}

static void shannon_net_release(void *data)
{
	struct shannon_pci *sp = data;

	shannon_net_debugfs_exit(sp);
	wwan_unregister_ops(&sp->pdev->dev);
	shannon_net_stop(sp);
	netif_napi_del(&sp->pp_napi);
	free_netdev(sp->pp_napi_dev);
}

static int shannon_net_setup_links(struct shannon_pci *sp)
{
	struct device *dev = &sp->pdev->dev;
	int ret;

	spin_lock_init(&sp->pp_ul_lock);
	hrtimer_setup(&sp->pp_ul_timer, shannon_net_ul_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	sp->pp_napi_dev = alloc_netdev_dummy(0);
	if (!sp->pp_napi_dev)
		return -ENOMEM;
	netif_napi_add(sp->pp_napi_dev, &sp->pp_napi, shannon_net_poll);

	ret = wwan_register_ops(dev, &shannon_wwan_ops, sp, WWAN_NO_DEFAULT_LINK);
	if (ret) {
		netif_napi_del(&sp->pp_napi);
		free_netdev(sp->pp_napi_dev);
		return dev_err_probe(dev, ret, "WWAN links\n");
	}
	shannon_net_debugfs_init(sp);
	return devm_add_action_or_reset(dev, shannon_net_release, sp);
}

int shannon_net_map(struct shannon_pci *sp)
{
	struct device *dev = &sp->pdev->dev;
	struct resource res;
	int ret;

	ret = of_reserved_mem_region_to_resource_byname(dev->of_node, "pktproc-dl", &res);
	if (ret)
		return dev_err_probe(dev, ret, "no pktproc-dl memory region\n");
	if (resource_size(&res) < PP_DL_BUFF_OFF + PP_DL_BUFF_SIZE)
		return dev_err_probe(dev, -EINVAL, "pktproc-dl %pR is too small\n", &res);
	sp->pp_dl = devm_ioremap_wc(dev, res.start, PP_DL_BUFF_OFF + PP_DL_BUFF_SIZE);
	if (!sp->pp_dl)
		return -ENOMEM;

	ret = of_reserved_mem_region_to_resource_byname(dev->of_node, "pktproc-ul", &res);
	if (ret)
		return dev_err_probe(dev, ret, "no pktproc-ul memory region\n");
	if (resource_size(&res) < PP_UL_BUFF_OFF + PP_UL_BUFF_SIZE)
		return dev_err_probe(dev, -EINVAL, "pktproc-ul %pR is too small\n", &res);
	sp->pp_ul = devm_ioremap_wc(dev, res.start, PP_UL_BUFF_OFF + PP_UL_BUFF_SIZE);
	if (!sp->pp_ul)
		return -ENOMEM;
	sp->layout = &s5123_layout;
	return shannon_net_setup_links(sp);
}

/* At INIT_START: the downlink queue, then the AP's capabilities. */
void shannon_net_init_start(struct shannon_pci *sp)
{
	void __iomem *dl = sp->pp_dl;
	const struct shannon_layout *layout = sp->layout;
	u32 count = layout->rx_count;
	u32 qi, i;

	shannon_net_stop(sp);
	memset_io(dl, 0, PP_DL_DESC_OFF);
	sp->pp_next_queue = 0;
	for (qi = 0; qi < layout->queues; qi++) {
		void __iomem *q = dl + PP_DL_Q0 + qi * PP_Q_INFO_LEN;
		u32 desc = PP_DL_DESC_OFF + qi * count * PP_DL_DESC_LEN;
		u32 base = PP_CP_BASE + PP_DL_BUFF_OFF + qi * (PP_DL_BUFF_SIZE / layout->queues);

		for (i = 0; i < count; i++) {
			void __iomem *slot = dl + desc + i * PP_DL_DESC_LEN;
			u64 ctrl = 0;

			if (!i)
				ctrl |= PP_DL_CTRL_HEAD;
			if (i == count - 1)
				ctrl |= PP_DL_CTRL_RINGEND;
			writeq(FIELD_PREP(PP_DL_ADDR, base + i * layout->rx_size) |
			       FIELD_PREP(PP_DL_CTRL, ctrl), slot);
			writeq(0, slot + 8);
		}
		writel(PP_CP_BASE + desc, q + PP_Q_DESC);
		writel(count, q + PP_Q_NUM);
		writel(base, q + PP_Q_BUFF);
		writel(count - 1, q + PP_Q_FORE);
		writel(0, q + PP_Q_REAR);
		sp->pp_dl_done[qi] = 0;
	}
	wmb();
	writel(FIELD_PREP(PP_DL_NUM_QUEUES, layout->queues) |
	       FIELD_PREP(PP_DL_DESC_MODE, PP_DL_MODE_SKTBUF) |
	       FIELD_PREP(PP_DL_MAX_PKT, layout->rx_size), dl);

	/* the uplink info: the AP's word; the CP writes the rest */
	memset_io(sp->pp_ul, 0, PP_UL_DESC_OFF);
	writel(FIELD_PREP(PP_UL_INFO_NUM_QUEUES, PP_UL_NUM_QUEUES), sp->pp_ul);

	writel(SHANNON_AP_CAPS, sp->shm + SHM_CAP);
	writel(0, sp->shm + SHM_CAP + 8);
}

/*
 * At PHONE_START: check the CP took the capabilities, then lay out the
 * uplink queues for it.
 */
void shannon_net_phone_start(struct shannon_pci *sp)
{
	void __iomem *ul = sp->pp_ul;
	const struct shannon_layout *layout = sp->layout;
	u32 cp_caps = readl(sp->shm + SHM_CAP + 4);
	u32 word0, quota, i;

	if ((SHANNON_AP_CAPS & cp_caps) != SHANNON_AP_CAPS) {
		pci_err(sp->pdev, "CP capabilities %#x lack the AP's %#x: no data\n",
			cp_caps, SHANNON_AP_CAPS);
		return;
	}

	word0 = readl(ul);
	quota = FIELD_GET(PP_UL_INFO_QUOTA, readl(ul + 4));
	sp->pp_ul_end_by_cp = word0 & PP_UL_INFO_END_BY_CP;
	if (!sp->pp_ul_end_by_cp && !quota) {
		pci_err(sp->pdev, "uplink: the AP marks batch ends, but the CP gave no quota\n");
		return;
	}
	sp->pp_ul_quota = quota;

	memset_io(ul + PP_UL_DESC_OFF, 0, layout->tx_buffer - PP_UL_DESC_OFF);
	for (i = 0; i < PP_UL_NUM_QUEUES; i++) {
		void __iomem *q = ul + PP_UL_Q0 + i * PP_Q_INFO_LEN;

		writel(layout->tx_base + PP_UL_DESC_OFF +
		       i * layout->tx_count[0] * PP_UL_DESC_LEN, q + PP_Q_DESC);
		writel(layout->tx_count[i], q + PP_Q_NUM);
		writel(layout->tx_base + layout->tx_buffer + i * layout->tx_stride,
		       q + PP_Q_BUFF);
		writel(0, q + PP_Q_FORE);
		writel(0, q + PP_Q_REAR);
		sp->pp_ul_done[i] = 0;
		sp->pp_ul_fore[i] = 0;
	}
	/* the queues are in place before anything is sent on them */
	wmb();
	spin_lock_bh(&sp->pp_ul_lock);
	sp->pp_ul_active = true;
	sp->pp_ul_full = false;
	spin_unlock_bh(&sp->pp_ul_lock);

	/* a second PHONE_START without INIT_START or a crash before it */
	if (!sp->pp_napi_on) {
		napi_enable(&sp->pp_napi);
		sp->pp_napi_on = true;
	}
	local_bh_disable();
	napi_schedule(&sp->pp_napi);
	local_bh_enable();
	shannon_net_wake_links(sp, true);

	pci_info(sp->pdev, "data: caps AP %#x CP %#x, downlink %u per queue, uplink %u/%u, %s ends batches, quota %u\n",
		 SHANNON_AP_CAPS, cp_caps, layout->rx_count,
		 layout->tx_count[0], layout->tx_count[1],
		 sp->pp_ul_end_by_cp ? "CP" : "AP", quota);
}

/*
 * The CP crashed or stopped: nothing may go to the uplink, and the downlink
 * is not read, until it restarts. The links stay, without carrier.
 */
void shannon_net_stop(struct shannon_pci *sp)
{
	struct net_device *ndev;
	int i;

	spin_lock_bh(&sp->pp_ul_lock);
	sp->pp_ul_active = false;
	sp->pp_ul_full = false;
	spin_unlock_bh(&sp->pp_ul_lock);
	hrtimer_cancel(&sp->pp_ul_timer);

	if (sp->pp_napi_on) {
		napi_disable(&sp->pp_napi);
		sp->pp_napi_on = false;
	}

	rcu_read_lock();
	for (i = 1; i <= SHANNON_MAX_CID; i++) {
		ndev = rcu_dereference(sp->pp_links[i]);
		if (ndev)
			netif_carrier_off(ndev);
	}
	rcu_read_unlock();
}

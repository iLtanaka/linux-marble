// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon modem (s5123): IPC over the rings in shared memory.
 *
 * There are two links, FMT (control) and RAW, each a TX and a RX ring of
 * SIT frames: a 12-byte header (sync 0xabcd, frame sequence, fragment
 * configuration, length with the header, channel, channel sequence), the
 * payload, then padding to 8 bytes. A message longer than a frame goes in
 * several, which the configuration marks first, middle and last.
 *
 * The sender rings the other side with a word in its message register:
 * SEND for "a ring has new frames", REQ_ACK for "tell me when you have read
 * them", RES_ACK for the answer. The AP's word goes in ap2cp_msg, then the
 * doorbell; the CP's comes in cp2ap_msg with an MSI.
 *
 * Each channel the AP uses is a WWAN port: the SIT control channels of the
 * two SIM slots, the CP's remote file system and its AT channel. One frame
 * or message is one read or write on the port.
 *
 * The layout and the meaning of the words are facts of the CP's IPC, from
 * Samsung's cpif driver (GPL-2.0), read for them; no code is taken from it.
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/wwan.h>

#include "shannon_pci.h"

/* ap2cp_msg / cp2ap_msg bits that are not a command */
#define MSG_REQ_ACK_FMT		BIT(5)
#define MSG_REQ_ACK_RAW		BIT(4)
#define MSG_RES_ACK_FMT		BIT(3)
#define MSG_RES_ACK_RAW		BIT(2)
#define MSG_SEND_FMT		BIT(1)
#define MSG_SEND_RAW		BIT(0)

/* the high byte of the fragment configuration */
#define SIT_CFG_START		BIT(15)
#define SIT_CFG_LAST		BIT(14)
#define SIT_CFG_ID		GENMASK(13, 8)
#define SIT_CFG_LEFT		GENMASK(7, 0)	/* frames after this one */

#define SIT_FRAME_MAX		SZ_2K
#define SIT_PAYLOAD_MAX		(SIT_FRAME_MAX - SIT_HDR_LEN)

/* frames queued per link before the ports stop taking writes */
#define SHANNON_TXQ_MAX		32
#define SHANNON_TX_RETRY_MS	2
/* frames kept for a port that has not been opened yet */
#define SHANNON_RX_BACKLOG	64
/* the frames of one message, at most (stock's largest are a few) */
#define SHANNON_RX_MULTI_MAX	64

struct shannon_port {
	struct shannon_pci *sp;
	struct wwan_port *wwan;
	const char *name;
	enum shannon_link_id link;
	u8 ch;
	bool open;
	bool opened;			/* once; frames wait for the first open */
	unsigned int backlog;
	u8 tx_id;			/* of the last multi-frame message */
	struct sk_buff_head multi;	/* a message coming in several frames */
};

static const struct {
	const char *name;
	u8 ch;
	enum shannon_link_id link;
	enum wwan_port_type type;
} shannon_ports[SHANNON_NUM_PORTS] = {
	{ "sit0", 0xf5, SHANNON_FMT, WWAN_PORT_SIT },	/* SIM slot 1 */
	{ "sit1", 0xf6, SHANNON_FMT, WWAN_PORT_SIT },	/* SIM slot 2 */
	{ "rfs", 0x29, SHANNON_RAW, WWAN_PORT_RFS },
	{ "at", 0x15, SHANNON_RAW, WWAN_PORT_AT },
};

/* ---- rings ---- */

void shannon_ring_init(struct shannon_ring *r, void __iomem *shm,
		       u32 ptr, u32 buf, u32 size)
{
	r->ptr = shm + ptr;
	r->buf = shm + buf;
	r->size = size;
}

/* Copy into a ring at pos, wrapping; returns the position after it */
static u32 ring_put(struct shannon_ring *r, u32 pos, const void *data, u32 len)
{
	u32 first = min(len, r->size - pos);

	if (data) {
		memcpy_toio(r->buf + pos, data, first);
		memcpy_toio(r->buf, data + first, len - first);
	} else {
		memset_io(r->buf + pos, 0, first);
		memset_io(r->buf, 0, len - first);
	}
	return (pos + len) % r->size;
}

static void ring_get(struct shannon_ring *r, u32 pos, void *data, u32 len)
{
	u32 first = min(len, r->size - pos);

	memcpy_fromio(data, r->buf + pos, first);
	memcpy_fromio(data + first, r->buf, len - first);
}

/* The room a frame of LEN payload bytes takes in a ring */
static u32 frame_room(u32 len)
{
	return ALIGN(SIT_HDR_LEN + len, 8);
}

/* The free room between IN and OUT, both already checked against the size */
static u32 ring_room(struct shannon_ring *r, u32 in, u32 out)
{
	return in < out ? out - in - 1 : r->size + out - in - 1;
}

static u32 ring_space(struct shannon_ring *r)
{
	u32 in = shannon_ring_head(r), out = shannon_ring_tail(r);

	if (in >= r->size || out >= r->size)
		return 0;
	return ring_room(r, in, out);
}

/*
 * Put one SIT frame on a TX ring: the header, then two pieces of data
 * (either may be empty), then padding to 8 bytes.
 */
int shannon_ring_write_frame(struct shannon_pci *sp, struct shannon_ring *r,
			     u8 ch, u16 cfg, const void *d1, u32 len1,
			     const void *d2, u32 len2)
{
	u32 len = SIT_HDR_LEN + len1 + len2, total = ALIGN(len, 8);
	u32 in = shannon_ring_head(r), out = shannon_ring_tail(r);
	u8 hdr[SIT_HDR_LEN];

	if (len > U16_MAX)
		return -EMSGSIZE;
	/* the CP can write the pointers too: use only the values checked */
	if (in >= r->size || out >= r->size)
		return -EIO;
	if (ring_room(r, in, out) < total)
		return -ENOSPC;

	put_unaligned_le16(SIT_SYNC, hdr);
	put_unaligned_le16(++sp->tx_seq, hdr + 2);
	put_unaligned_le16(cfg, hdr + 4);
	put_unaligned_le16(len, hdr + 6);
	hdr[8] = ch;
	hdr[9] = ++sp->tx_ch_seq[ch];
	hdr[10] = 0;
	hdr[11] = 0;

	in = ring_put(r, in, hdr, SIT_HDR_LEN);
	in = ring_put(r, in, d1, len1);
	in = ring_put(r, in, d2, len2);
	in = ring_put(r, in, NULL, total - len);
	/* the frame before the head that publishes it */
	wmb();
	writel(in, r->ptr);
	return 0;
}

/*
 * Look at the next frame of a RX ring: its header into HDR and where it
 * starts into *OUT; returns its payload length, 0 for an empty ring
 * (*TOTAL 0), or an error for a ring that does not hold frames. The ring's
 * pointers are read once, and only the values checked here are used.
 */
static int ring_next(struct shannon_pci *sp, struct shannon_ring *r,
		     u8 *hdr, u32 *out_pos, u32 *total)
{
	u32 in = shannon_ring_head(r), out = shannon_ring_tail(r), used, len;

	*total = 0;
	if (in >= r->size || out >= r->size)
		return -EIO;
	used = in >= out ? in - out : r->size - out + in;
	if (!used)
		return 0;
	if (used < SIT_HDR_LEN)
		return -EIO;

	/* the head before the data it publishes */
	rmb();
	ring_get(r, out, hdr, SIT_HDR_LEN);
	if (get_unaligned_le16(hdr) != SIT_SYNC) {
		dev_err_ratelimited(&sp->pdev->dev, "RX frame at %u: %*ph\n",
				    out, SIT_HDR_LEN, hdr);
		return -EIO;
	}
	len = get_unaligned_le16(hdr + 6);
	if (len < SIT_HDR_LEN || ALIGN(len, 8) > used) {
		dev_err_ratelimited(&sp->pdev->dev, "RX frame at %u: len %u, %u in the ring\n",
				    out, len, used);
		return -EIO;
	}
	*out_pos = out;
	*total = ALIGN(len, 8);
	return len - SIT_HDR_LEN;
}

/* Copy the payload of the frame ring_next() found at OUT, then drop it */
static void ring_take(struct shannon_ring *r, u32 out, void *data, u32 len,
		      u32 total)
{
	if (len)
		ring_get(r, (out + SIT_HDR_LEN) % r->size, data, len);
	/* the data read before the tail that frees it */
	mb();
	writel((out + total) % r->size, r->ptr + 4);
}

/* Take one SIT frame off a RX ring; returns its payload length */
int shannon_ring_read_frame(struct shannon_pci *sp, struct shannon_ring *r,
			    u8 *ch, void *data, u32 max)
{
	u8 hdr[SIT_HDR_LEN];
	u32 out, total;
	int len;

	len = ring_next(sp, r, hdr, &out, &total);
	if (len < 0 || !total)
		return len;
	*ch = hdr[8];
	if (len > max)
		return -EMSGSIZE;
	ring_take(r, out, data, len, total);
	return len;
}

/* ---- TX ---- */

/* The frames of a message of LEN bytes */
static u32 msg_frames(u32 len)
{
	return len ? DIV_ROUND_UP(len, SIT_PAYLOAD_MAX) : 1;
}

static u32 msg_room(u32 len)
{
	u32 n = msg_frames(len);

	return (n - 1) * frame_room(SIT_PAYLOAD_MAX) +
	       frame_room(len - (n - 1) * SIT_PAYLOAD_MAX);
}

/* Put a whole message on its link's TX ring, in as many frames as it takes */
static int shannon_tx_msg(struct shannon_pci *sp, struct shannon_port *port,
			  struct sk_buff *skb)
{
	struct shannon_ring *r = &sp->link[port->link].tx;
	u32 n = msg_frames(skb->len), i, off = 0;
	u16 cfg;
	int ret;

	if (ring_space(r) < msg_room(skb->len))
		return -ENOSPC;

	if (n > 1)
		port->tx_id = (port->tx_id + 1) & 0x3f;
	for (i = 0; i < n; i++) {
		u32 len = min_t(u32, skb->len - off, SIT_PAYLOAD_MAX);

		if (n == 1)
			cfg = SIT_CFG_SINGLE;
		else
			cfg = (i == 0 ? SIT_CFG_START : 0) |
			      (i == n - 1 ? SIT_CFG_LAST : 0) |
			      FIELD_PREP(SIT_CFG_ID, port->tx_id) |
			      FIELD_PREP(SIT_CFG_LEFT, n - 1 - i);
		ret = shannon_ring_write_frame(sp, r, port->ch, cfg,
					       skb->data + off, len, NULL, 0);
		if (ret)
			return ret;
		off += len;
	}
	return 0;
}

static void shannon_ports_txon(struct shannon_pci *sp, enum shannon_link_id id)
{
	int i;

	for (i = 0; i < SHANNON_NUM_PORTS; i++)
		if (sp->ports[i] && sp->ports[i]->link == id)
			wwan_port_txon(sp->ports[i]->wwan);
}

static void shannon_tx_work(struct work_struct *work)
{
	struct shannon_pci *sp = container_of(to_delayed_work(work),
					      struct shannon_pci, tx_work);
	bool retry = false;
	u32 msg = 0;
	int i, ret;

	mutex_lock(&sp->ipc_lock);
	if (!sp->ipc_up)
		goto out;

	for (i = 0; i < SHANNON_NUM_LINKS; i++) {
		struct shannon_link *l = &sp->link[i];
		struct sk_buff *skb;
		bool sent = false;

		while ((skb = skb_dequeue(&l->txq))) {
			struct shannon_port *port = *(struct shannon_port **)skb->cb;

			ret = shannon_tx_msg(sp, port, skb);
			if (ret == -ENOSPC) {
				/* full: have the CP say when it has read some */
				skb_queue_head(&l->txq, skb);
				if (!l->tx_req_ack)
					msg |= l->req_ack;
				l->tx_req_ack = true;
				retry = true;
				break;
			}
			if (ret)
				dev_err_ratelimited(&sp->pdev->dev, "%s: TX %u bytes: %d\n",
						    port->name, skb->len, ret);
			consume_skb(skb);
			sent = true;
		}
		if (sent)
			msg |= l->send;
		if (skb_queue_len(&l->txq) < SHANNON_TXQ_MAX / 2)
			shannon_ports_txon(sp, i);
	}
	if (msg)
		shannon_send_msg(sp, MSG_VALID | msg);
	if (retry)
		schedule_delayed_work(&sp->tx_work,
				      msecs_to_jiffies(SHANNON_TX_RETRY_MS));
out:
	mutex_unlock(&sp->ipc_lock);
}

/* ---- RX ---- */

/*
 * The CP talks as soon as it is online, before userspace can have opened
 * the ports: keep what comes before the first open, up to a limit.
 */
static void shannon_port_deliver(struct shannon_port *port, struct sk_buff *skb)
{
	/* open and opened change under the WWAN port's lock, not ipc_lock */
	if (READ_ONCE(port->open) ||
	    (!READ_ONCE(port->opened) && port->backlog++ < SHANNON_RX_BACKLOG))
		wwan_port_rx(port->wwan, skb);
	else
		consume_skb(skb);
}

/* A frame for PORT, with the fragment configuration CFG */
static void shannon_port_rx(struct shannon_port *port, u16 cfg,
			    struct sk_buff *skb)
{
	struct sk_buff *msg, *frag;
	u32 total = 0;

	/* only FMT messages come in several frames; RAW frames are whole */
	if (port->link != SHANNON_FMT ||
	    (cfg & SIT_CFG_SINGLE) == SIT_CFG_SINGLE) {
		shannon_port_deliver(port, skb);
		return;
	}

	if (cfg & SIT_CFG_START) {
		skb_queue_purge(&port->multi);
	} else if (skb_queue_empty(&port->multi)) {
		dev_dbg_ratelimited(&port->sp->pdev->dev,
				    "%s: frame %#x without a start\n", port->name, cfg);
		consume_skb(skb);
		return;
	} else if (skb_queue_len(&port->multi) >= SHANNON_RX_MULTI_MAX) {
		dev_err_ratelimited(&port->sp->pdev->dev,
				    "%s: a message of more than %u frames, dropped\n",
				    port->name, SHANNON_RX_MULTI_MAX);
		skb_queue_purge(&port->multi);
		consume_skb(skb);
		return;
	}
	skb_queue_tail(&port->multi, skb);
	if (!(cfg & SIT_CFG_LAST))
		return;

	skb_queue_walk(&port->multi, frag)
		total += frag->len;
	msg = alloc_skb(total, GFP_KERNEL);
	if (msg)
		while ((frag = skb_dequeue(&port->multi))) {
			skb_put_data(msg, frag->data, frag->len);
			consume_skb(frag);
		}
	skb_queue_purge(&port->multi);
	if (msg)
		shannon_port_deliver(port, msg);
}

static struct shannon_port *shannon_ch_port(struct shannon_pci *sp,
					    enum shannon_link_id id, u8 ch)
{
	int i;

	for (i = 0; i < SHANNON_NUM_PORTS; i++)
		if (sp->ports[i] && sp->ports[i]->ch == ch &&
		    sp->ports[i]->link == id)
			return sp->ports[i];
	return NULL;
}

/* Take every frame off a RX ring */
static void shannon_link_rx(struct shannon_pci *sp, enum shannon_link_id id)
{
	struct shannon_ring *r = &sp->link[id].rx;
	struct shannon_port *port;
	u8 hdr[SIT_HDR_LEN];
	struct sk_buff *skb;
	u32 out, total, in;
	int len;

	for (;;) {
		len = ring_next(sp, r, hdr, &out, &total);
		if (len < 0) {
			/* nothing in it can be trusted: drop it all */
			in = shannon_ring_head(r);
			writel(in < r->size ? in : 0, r->ptr + 4);
			return;
		}
		if (!total)
			return;

		if (id == SHANNON_RAW && shannon_net_raw_channel(sp, hdr[8])) {
			skb = alloc_skb(len, GFP_KERNEL);
			ring_take(r, out, skb ? skb_put(skb, len) : NULL,
				  skb ? len : 0, total);
			if (skb)
				shannon_net_raw_rx(sp, hdr[8], skb);
			continue;
		}

		port = shannon_ch_port(sp, id, hdr[8]);
		skb = port ? alloc_skb(len, GFP_KERNEL) : NULL;
		ring_take(r, out, skb ? skb_put(skb, len) : NULL, skb ? len : 0, total);
		if (!port) {
			dev_dbg_ratelimited(&sp->pdev->dev, "RX %d bytes on channel %#x, cfg %#x\n",
					    len, hdr[8], get_unaligned_le16(hdr + 4));
			continue;
		}
		if (skb)
			shannon_port_rx(port, get_unaligned_le16(hdr + 4), skb);
	}
}

/*
 * Called for each word the CP sends: take what is on the RX rings, answer
 * the CP's requests for an acknowledgment, and send what waited for one.
 */
void shannon_ipc_rx(struct shannon_pci *sp, u32 msg)
{
	bool cmd = msg & MSG_CMD;
	u32 ack = 0;
	int i;

	mutex_lock(&sp->ipc_lock);
	if (!sp->ipc_up)
		goto out;

	for (i = 0; i < SHANNON_NUM_LINKS; i++) {
		struct shannon_link *l = &sp->link[i];

		shannon_link_rx(sp, i);
		if (!(msg & MSG_VALID) || cmd)
			continue;
		if (msg & l->req_ack)
			ack |= l->res_ack;
		if ((msg & l->res_ack) && l->tx_req_ack) {
			l->tx_req_ack = false;
			mod_delayed_work(system_percpu_wq, &sp->tx_work, 0);
		}
	}
	if (ack)
		shannon_send_msg(sp, MSG_VALID | ack);
out:
	mutex_unlock(&sp->ipc_lock);
}

/* ---- ports ---- */

static int shannon_port_start(struct wwan_port *wwan)
{
	struct shannon_port *port = wwan_port_get_drvdata(wwan);

	WRITE_ONCE(port->open, true);
	WRITE_ONCE(port->opened, true);
	return 0;
}

static void shannon_port_stop(struct wwan_port *wwan)
{
	struct shannon_port *port = wwan_port_get_drvdata(wwan);

	WRITE_ONCE(port->open, false);
}

static int shannon_port_tx(struct wwan_port *wwan, struct sk_buff *skb)
{
	struct shannon_port *port = wwan_port_get_drvdata(wwan);
	struct shannon_pci *sp = port->sp;
	struct shannon_link *l = &sp->link[port->link];

	if (!READ_ONCE(sp->ipc_up))
		return -ENODEV;
	if (msg_room(skb->len) >= l->tx.size)
		return -EMSGSIZE;
	if (skb_linearize(skb))
		return -ENOMEM;

	*(struct shannon_port **)skb->cb = port;
	skb_queue_tail(&l->txq, skb);
	if (skb_queue_len(&l->txq) >= SHANNON_TXQ_MAX)
		wwan_port_txoff(wwan);
	mod_delayed_work(system_percpu_wq, &sp->tx_work, 0);
	return 0;
}

static const struct wwan_port_ops shannon_port_ops = {
	.start = shannon_port_start,
	.stop = shannon_port_stop,
	.tx = shannon_port_tx,
};

/* At probe */
void shannon_ipc_setup(struct shannon_pci *sp)
{
	int i;

	for (i = 0; i < SHANNON_NUM_LINKS; i++)
		skb_queue_head_init(&sp->link[i].txq);
	INIT_DELAYED_WORK(&sp->tx_work, shannon_tx_work);
	shannon_ipc_init(sp);
}

/* The links' state for a fresh start of IPC, as the rings are reset */
void shannon_ipc_init(struct shannon_pci *sp)
{
	static const u32 bits[SHANNON_NUM_LINKS][3] = {
		[SHANNON_FMT] = { MSG_SEND_FMT, MSG_REQ_ACK_FMT, MSG_RES_ACK_FMT },
		[SHANNON_RAW] = { MSG_SEND_RAW, MSG_REQ_ACK_RAW, MSG_RES_ACK_RAW },
	};
	int i;

	for (i = 0; i < SHANNON_NUM_LINKS; i++) {
		struct shannon_link *l = &sp->link[i];

		l->send = bits[i][0];
		l->req_ack = bits[i][1];
		l->res_ack = bits[i][2];
		l->tx_req_ack = false;
		skb_queue_purge(&l->txq);
	}
}

void shannon_ipc_stop(struct shannon_pci *sp)
{
	int i;

	mutex_lock(&sp->ipc_lock);
	sp->ipc_up = false;
	mutex_unlock(&sp->ipc_lock);
	cancel_delayed_work_sync(&sp->tx_work);

	for (i = 0; i < SHANNON_NUM_PORTS; i++) {
		struct shannon_port *port = sp->ports[i];

		if (!port)
			continue;
		wwan_remove_port(port->wwan);
		mutex_lock(&sp->ipc_lock);
		sp->ports[i] = NULL;
		mutex_unlock(&sp->ipc_lock);
		skb_queue_purge(&port->multi);
		kfree(port);
	}
	for (i = 0; i < SHANNON_NUM_LINKS; i++)
		skb_queue_purge(&sp->link[i].txq);
}

static void shannon_ipc_stop_action(void *data)
{
	shannon_ipc_stop(data);
}

/* The ports, once the CP is online */
int shannon_ipc_start(struct shannon_pci *sp)
{
	struct device *dev = &sp->pdev->dev;
	int i, ret;

	if (sp->ports[0])
		goto up;

	for (i = 0; i < SHANNON_NUM_PORTS; i++) {
		struct shannon_port *port = kzalloc(sizeof(*port), GFP_KERNEL);
		struct wwan_port *wwan;

		if (!port) {
			ret = -ENOMEM;
			goto err;
		}
		port->sp = sp;
		port->name = shannon_ports[i].name;
		port->ch = shannon_ports[i].ch;
		port->link = shannon_ports[i].link;
		skb_queue_head_init(&port->multi);

		wwan = wwan_create_port(dev, shannon_ports[i].type,
					&shannon_port_ops, NULL, port);
		if (IS_ERR(wwan)) {
			kfree(port);
			ret = PTR_ERR(wwan);
			goto err;
		}
		port->wwan = wwan;
		mutex_lock(&sp->ipc_lock);
		sp->ports[i] = port;
		mutex_unlock(&sp->ipc_lock);
	}

	ret = devm_add_action_or_reset(dev, shannon_ipc_stop_action, sp);
	if (ret)
		return ret;
up:
	mutex_lock(&sp->ipc_lock);
	sp->ipc_up = true;
	mutex_unlock(&sp->ipc_lock);
	/* what the CP sent before the ports were there */
	schedule_work(&sp->cmd_work);
	return 0;

err:
	dev_err(dev, "port %s: %d\n", shannon_ports[i].name, ret);
	shannon_ipc_stop(sp);
	return ret;
}

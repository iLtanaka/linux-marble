// SPDX-License-Identifier: GPL-2.0-only
/*
 * The message queues of the gs101 Always-on Compute (AoC) subsystem, as
 * rpmsg devices.
 *
 * Once up, the AoC's firmware lists its services in its control block. A
 * queue service has two regions, one in each direction, each a number of
 * equal slots: a slot is a header carrying the message's length, then the
 * message. The writer fills the slot its counter points to and advances the
 * counter; the reader takes the slot its own counter points to and advances
 * that. Each service names a doorbell, rung after a write in either
 * direction.
 *
 * Each queue service becomes an rpmsg device named after it, whose address
 * is the service's index. A child of the AoC's node whose google,aoc-service
 * names the service describes its device.
 *
 * A ring service carries a byte stream instead, such as audio: one region,
 * a single buffer the writer fills at its offset (wp) and the reader empties
 * at its own (rp), and the counters (tx, rx) count bytes. The drivers of the
 * queue devices reach the rings with gs101_aoc_ring_get().
 */

#include <linux/bitmap.h>
#include <linux/uio.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/remoteproc.h>
#include <linux/seq_file.h>
#include <linux/rpmsg.h>
#include <linux/rpmsg/gs101_aoc.h>
#include <linux/slab.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "rpmsg_internal.h"

#define AOC_SERVICE_NAME_LEN		32
#define AOC_SERVICE_TYPE(f)		(((f) >> 16) & 0x7)
#define AOC_SERVICE_TYPE_QUEUE		0
#define AOC_SERVICE_TYPE_RING		1
#define AOC_SERVICE_DOORBELL(f)		(((f) >> 19) & 0x1f)
#define AOC_NUM_DOORBELLS		32

/* Region 0 carries messages from the AoC, region 1 messages to it. */
#define AOC_UP				0
#define AOC_DOWN			1

#define AOC_MSG_HDR_SIZE		8
#define AOC_SEND_TIMEOUT		(5 * HZ)

struct aoc_region {
	u32 offset;
	u32 size;
	u32 slots;
	u32 tx;
	u32 rx;
	u32 wp;
	u32 rp;
} __packed __aligned(4);

struct aoc_service_hdr {
	char name[AOC_SERVICE_NAME_LEN];
	u32 flags;
	struct aoc_region regions[2];
} __packed __aligned(4);

struct aoc_msg_hdr {
	u16 length;
	u16 reserved[3];
} __packed;

struct gs101_aoc_edge;

/* A queue's geometry, as checked when the AoC came up */
struct aoc_queue {
	u32 offset;
	u32 size;
	u32 slots;
};

/**
 * struct aoc_service - a queue service.
 * @edge:	its edge.
 * @hdr:	its header in the control block, for the counters.
 * @name:	its name.
 * @q:		its queues' geometry, by direction.
 * @index:	its index, which is its rpmsg address.
 * @doorbell:	its doorbell.
 * @rpdev:	its rpmsg device, while registered.
 * @ept:	its endpoint, if one is open.
 * @tx_lock:	one sender at a time.
 * @registered:	its rpmsg device is registered.
 */
struct aoc_service {
	struct gs101_aoc_edge *edge;
	struct aoc_service_hdr *hdr;
	char name[AOC_SERVICE_NAME_LEN];
	struct aoc_queue q[2];
	unsigned int index;
	unsigned int doorbell;
	struct rpmsg_device *rpdev;
	struct rpmsg_endpoint *ept;
	struct mutex tx_lock; /* one sender at a time */
	bool registered;
};

/**
 * struct gs101_aoc_edge - the AoC's services.
 * @subdev:	the remote processor's subdevice.
 * @dev:	the AoC's device.
 * @ops:	what the AoC's driver provides.
 * @ipc:	the IPC area.
 * @ipc_size:	its size.
 * @services:	the queue services.
 * @num_services: how many.
 * @rings:	the ring services.
 * @num_rings:	how many.
 * @up:		the services may be used.
 * @epts_lock:	protects the services' endpoints.
 * @pending:	the doorbells rung since the work last ran.
 * @rx_work:	reads the messages of the rung doorbells.
 * @rx_buf:	a message being delivered.
 * @tx_wq:	senders waiting for a free slot.
 * @rung:	how often the AoC rang each doorbell since it came up.
 * @debugfs:	the services' state, for debugging.
 */
struct gs101_aoc_edge {
	struct rproc_subdev subdev;
	struct device *dev;
	const struct gs101_aoc_rpmsg_ops *ops;
	void *ipc;
	size_t ipc_size;
	struct aoc_service *services;
	unsigned int num_services;
	struct gs101_aoc_ring *rings;
	unsigned int num_rings;
	bool up;
	struct mutex epts_lock; /* protects the services' endpoints */
	DECLARE_BITMAP(pending, AOC_NUM_DOORBELLS);
	struct work_struct rx_work;
	void *rx_buf;
	wait_queue_head_t tx_wq;
	atomic_t rung[AOC_NUM_DOORBELLS];
	struct dentry *debugfs;
};

/**
 * struct gs101_aoc_ring - a ring service.
 * @edge:	its edge.
 * @hdr:	its header in the control block, for the counters.
 * @name:	its name.
 * @q:		its buffers' geometry, by direction; size 0 where it has none.
 */
struct gs101_aoc_ring {
	struct gs101_aoc_edge *edge;
	struct aoc_service_hdr *hdr;
	char name[AOC_SERVICE_NAME_LEN];
	struct aoc_queue q[2];
};

struct aoc_rpmsg_device {
	struct rpmsg_device rpdev;
	struct aoc_service *service;
};

#define to_aoc_edge(s) container_of(s, struct gs101_aoc_edge, subdev)
#define to_aoc_rpdev(r) container_of(r, struct aoc_rpmsg_device, rpdev)

static u32 aoc_queue_used(struct aoc_region *r)
{
	return READ_ONCE(r->tx) - READ_ONCE(r->rx);
}

static void *aoc_slot(struct gs101_aoc_edge *edge, const struct aoc_queue *q,
		      u32 counter)
{
	return edge->ipc + q->offset + q->size * (counter % q->slots);
}

static int aoc_service_write(struct aoc_service *svc, const void *data,
			     int len, bool wait)
{
	struct gs101_aoc_edge *edge = svc->edge;
	struct aoc_region *r = &svc->hdr->regions[AOC_DOWN];
	const struct aoc_queue *q = &svc->q[AOC_DOWN];
	struct aoc_msg_hdr hdr = { .length = len };
	void *slot;
	u32 tx;
	int ret;

	if (!q->slots)
		return -EOPNOTSUPP;
	if (len < 0 || len > q->size - AOC_MSG_HDR_SIZE)
		return -EMSGSIZE;

	mutex_lock(&svc->tx_lock);

	/* Once the AoC stops, its answers are not read: send nothing. */
	if (!READ_ONCE(edge->up)) {
		ret = -ENODEV;
		goto out;
	}

	while (aoc_queue_used(r) >= q->slots) {
		if (!wait) {
			ret = -EAGAIN;
			goto out;
		}
		ret = wait_event_interruptible_timeout(edge->tx_wq,
						       !READ_ONCE(edge->up) ||
						       aoc_queue_used(r) < q->slots,
						       AOC_SEND_TIMEOUT);
		if (ret < 0)
			goto out;
		if (!ret) {
			ret = -ETIMEDOUT;
			goto out;
		}
		if (!READ_ONCE(edge->up)) {
			ret = -ENODEV;
			goto out;
		}
	}

	tx = READ_ONCE(r->tx);
	slot = aoc_slot(edge, q, tx);
	memcpy(slot, &hdr, sizeof(hdr));
	memcpy(slot + AOC_MSG_HDR_SIZE, data, len);
	/* The message is in place before the AoC can see it. */
	wmb();
	WRITE_ONCE(r->tx, tx + 1);
	WRITE_ONCE(r->wp, (READ_ONCE(r->wp) + 1) % q->size);

	ret = edge->ops->ring(edge->dev, svc->doorbell);
out:
	mutex_unlock(&svc->tx_lock);
	return ret;
}

static struct rpmsg_endpoint *aoc_get_ept(struct aoc_service *svc)
{
	struct gs101_aoc_edge *edge = svc->edge;
	struct rpmsg_endpoint *ept;

	mutex_lock(&edge->epts_lock);
	ept = svc->ept;
	if (ept)
		kref_get(&ept->refcount);
	mutex_unlock(&edge->epts_lock);

	return ept;
}

static void aoc_ept_release(struct kref *kref)
{
	kfree(container_of(kref, struct rpmsg_endpoint, refcount));
}

static void aoc_service_read(struct aoc_service *svc)
{
	struct gs101_aoc_edge *edge = svc->edge;
	struct aoc_region *r = &svc->hdr->regions[AOC_UP];
	const struct aoc_queue *q = &svc->q[AOC_UP];
	struct rpmsg_endpoint *ept;
	u32 n;

	if (!q->slots)
		return;

	/* Messages wait in the queue until there is an endpoint to take them. */
	ept = aoc_get_ept(svc);
	if (!ept)
		return;

	/* At most one pass: the counters are the AoC's to get wrong. */
	for (n = 0; n < q->slots && READ_ONCE(r->tx) != READ_ONCE(r->rx); n++) {
		u32 rx = READ_ONCE(r->rx);
		void *slot;
		u16 len;

		/* Read the message only after seeing it was written. */
		rmb();
		slot = aoc_slot(edge, q, rx);
		len = READ_ONCE(((struct aoc_msg_hdr *)slot)->length);
		if (len > q->size - AOC_MSG_HDR_SIZE) {
			dev_warn_ratelimited(edge->dev,
					     "%s: message of %u bytes\n",
					     svc->name, len);
			len = 0;
		}
		memcpy(edge->rx_buf, slot + AOC_MSG_HDR_SIZE, len);
		/* The slot is copied before the AoC may reuse it. */
		mb();
		WRITE_ONCE(r->rx, rx + 1);
		WRITE_ONCE(r->rp, (READ_ONCE(r->rp) + 1) % q->size);

		/* Its owner may be closing it: no callback once it closed. */
		mutex_lock(&ept->cb_lock);
		if (len && ept->cb)
			ept->cb(ept->rpdev, edge->rx_buf, len, ept->priv,
				svc->index);
		mutex_unlock(&ept->cb_lock);
	}

	kref_put(&ept->refcount, aoc_ept_release);

	/* More than a pass waiting: come back for the rest. */
	if (READ_ONCE(r->tx) != READ_ONCE(r->rx))
		gs101_aoc_rpmsg_doorbell(&edge->subdev, svc->doorbell);
}

static void aoc_rx_work(struct work_struct *work)
{
	struct gs101_aoc_edge *edge = container_of(work, struct gs101_aoc_edge,
						   rx_work);
	unsigned int i, db;

	for (db = 0; db < AOC_NUM_DOORBELLS; db++) {
		if (!test_and_clear_bit(db, edge->pending))
			continue;

		for (i = 0; i < edge->num_services; i++)
			if (edge->services[i].doorbell == db)
				aoc_service_read(&edge->services[i]);
	}

	/* The AoC may have taken messages too. */
	wake_up_interruptible_all(&edge->tx_wq);
}

/**
 * gs101_aoc_rpmsg_doorbell() - the AoC rang a doorbell.
 * @subdev:	the AoC's services.
 * @doorbell:	which.
 *
 * May be called from interrupt context.
 */
void gs101_aoc_rpmsg_doorbell(struct rproc_subdev *subdev,
			      unsigned int doorbell)
{
	struct gs101_aoc_edge *edge = to_aoc_edge(subdev);

	if (doorbell >= AOC_NUM_DOORBELLS || !READ_ONCE(edge->up))
		return;

	atomic_inc(&edge->rung[doorbell]);
	set_bit(doorbell, edge->pending);
	schedule_work(&edge->rx_work);
}
EXPORT_SYMBOL_GPL(gs101_aoc_rpmsg_doorbell);

static const struct rpmsg_endpoint_ops aoc_ept_ops;

static struct rpmsg_endpoint *aoc_create_ept(struct rpmsg_device *rpdev,
					     rpmsg_rx_cb_t cb, void *priv,
					     struct rpmsg_channel_info chinfo)
{
	struct aoc_service *svc = to_aoc_rpdev(rpdev)->service;
	struct gs101_aoc_edge *edge = svc->edge;
	struct rpmsg_endpoint *ept;

	ept = kzalloc_obj(*ept);
	if (!ept)
		return NULL;

	kref_init(&ept->refcount);
	mutex_init(&ept->cb_lock);
	ept->rpdev = rpdev;
	ept->cb = cb;
	ept->priv = priv;
	ept->ops = &aoc_ept_ops;
	ept->addr = svc->index;

	mutex_lock(&edge->epts_lock);
	if (svc->ept) {
		mutex_unlock(&edge->epts_lock);
		kfree(ept);
		return NULL;
	}
	svc->ept = ept;
	mutex_unlock(&edge->epts_lock);

	/*
	 * Messages that came before the endpoint are read once its owner is
	 * ready for them: now if it gave its context, else when its driver
	 * has probed (announce_create).
	 */
	if (priv)
		gs101_aoc_rpmsg_doorbell(&edge->subdev, svc->doorbell);

	return ept;
}

static struct aoc_service *aoc_ept_service(struct rpmsg_endpoint *ept)
{
	return to_aoc_rpdev(ept->rpdev)->service;
}

static void aoc_destroy_ept(struct rpmsg_endpoint *ept)
{
	struct aoc_service *svc = aoc_ept_service(ept);

	mutex_lock(&svc->edge->epts_lock);
	svc->ept = NULL;
	mutex_unlock(&svc->edge->epts_lock);

	/*
	 * A message being delivered holds its own reference: wait for its
	 * callback, so that none runs once the owner may free its context.
	 */
	mutex_lock(&ept->cb_lock);
	ept->cb = NULL;
	mutex_unlock(&ept->cb_lock);

	kref_put(&ept->refcount, aoc_ept_release);
}

static int aoc_send(struct rpmsg_endpoint *ept, const void *data, int len)
{
	return aoc_service_write(aoc_ept_service(ept), data, len, true);
}

static int aoc_trysend(struct rpmsg_endpoint *ept, const void *data, int len)
{
	return aoc_service_write(aoc_ept_service(ept), data, len, false);
}

/* A service has one peer: its address is the only destination. */
static int aoc_sendto(struct rpmsg_endpoint *ept, const void *data, int len,
		      u32 dst)
{
	struct aoc_service *svc = aoc_ept_service(ept);

	if (dst != RPMSG_ADDR_ANY && dst != svc->index)
		return -EINVAL;

	return aoc_service_write(svc, data, len, true);
}

static int aoc_trysendto(struct rpmsg_endpoint *ept, const void *data, int len,
			 u32 dst)
{
	struct aoc_service *svc = aoc_ept_service(ept);

	if (dst != RPMSG_ADDR_ANY && dst != svc->index)
		return -EINVAL;

	return aoc_service_write(svc, data, len, false);
}

static __poll_t aoc_poll(struct rpmsg_endpoint *ept, struct file *filp,
			 poll_table *wait)
{
	struct aoc_service *svc = aoc_ept_service(ept);
	struct aoc_region *r = &svc->hdr->regions[AOC_DOWN];
	const struct aoc_queue *q = &svc->q[AOC_DOWN];

	poll_wait(filp, &svc->edge->tx_wq, wait);

	return q->slots && aoc_queue_used(r) < q->slots ? EPOLLOUT : 0;
}

static ssize_t aoc_get_mtu(struct rpmsg_endpoint *ept)
{
	const struct aoc_queue *q = &aoc_ept_service(ept)->q[AOC_DOWN];

	return q->slots ? q->size - AOC_MSG_HDR_SIZE : 0;
}

static const struct rpmsg_endpoint_ops aoc_ept_ops = {
	.destroy_ept = aoc_destroy_ept,
	.send = aoc_send,
	.sendto = aoc_sendto,
	.trysend = aoc_trysend,
	.trysendto = aoc_trysendto,
	.poll = aoc_poll,
	.get_mtu = aoc_get_mtu,
};

static int aoc_announce_create(struct rpmsg_device *rpdev)
{
	struct aoc_service *svc = to_aoc_rpdev(rpdev)->service;

	gs101_aoc_rpmsg_doorbell(&svc->edge->subdev, svc->doorbell);
	return 0;
}

static const struct rpmsg_device_ops aoc_rpdev_ops = {
	.create_ept = aoc_create_ept,
	.announce_create = aoc_announce_create,
};

static void aoc_rpdev_release(struct device *dev)
{
	of_node_put(dev->of_node);
	kfree(to_aoc_rpdev(to_rpmsg_device(dev)));
}

/* The child of the AoC's node that describes a service, if any. */
static struct device_node *aoc_service_node(struct gs101_aoc_edge *edge,
					    const char *name)
{
	const char *service;

	for_each_available_child_of_node_scoped(edge->dev->of_node, child) {
		if (of_property_read_string(child, "google,aoc-service",
					    &service))
			continue;
		if (!strcmp(service, name))
			return of_node_get(child);
	}

	return NULL;
}

static bool aoc_service_described(struct gs101_aoc_edge *edge,
				  struct aoc_service *svc)
{
	struct device_node *np = aoc_service_node(edge, svc->name);

	of_node_put(np);
	return np;
}

/* Take a queue's geometry from its region, if it is sound. */
static bool aoc_queue_take(struct gs101_aoc_edge *edge,
			   const struct aoc_region *r, struct aoc_queue *q)
{
	q->offset = READ_ONCE(r->offset);
	q->size = READ_ONCE(r->size);
	q->slots = READ_ONCE(r->slots);

	if (!q->slots)
		return true;

	return q->size > AOC_MSG_HDR_SIZE && q->size <= SZ_64K &&
	       q->slots <= SZ_64K &&
	       (u64)q->offset + (u64)q->size * q->slots <= edge->ipc_size;
}

/* Take a ring's buffer from its region, if it is sound. */
static bool aoc_ring_take(struct gs101_aoc_edge *edge,
			  const struct aoc_region *r, struct aoc_queue *q)
{
	q->offset = READ_ONCE(r->offset);
	q->size = READ_ONCE(r->size);
	q->slots = READ_ONCE(r->slots);

	if (!q->size)
		return true;

	return q->slots == 1 &&
	       (u64)q->offset + q->size <= edge->ipc_size;
}

/**
 * gs101_aoc_ring_get() - look up one of the AoC's ring services.
 * @rpdev:	one of the AoC's queue devices.
 * @name:	the ring service's name.
 *
 * The ring is valid while @rpdev's driver is bound to it: the AoC's rings
 * go away with its queue devices.
 *
 * Return: the ring, or an error pointer.
 */
struct gs101_aoc_ring *gs101_aoc_ring_get(struct rpmsg_device *rpdev,
					  const char *name)
{
	struct gs101_aoc_edge *edge;
	unsigned int i;

	if (rpdev->ops != &aoc_rpdev_ops)
		return ERR_PTR(-EINVAL);

	edge = to_aoc_rpdev(rpdev)->service->edge;
	for (i = 0; i < edge->num_rings; i++)
		if (!strcmp(edge->rings[i].name, name))
			return &edge->rings[i];

	return ERR_PTR(-ENOENT);
}
EXPORT_SYMBOL_GPL(gs101_aoc_ring_get);

/**
 * gs101_aoc_ring_size() - the size of a ring's buffer.
 * @ring:	the ring.
 * @dir:	%GS101_AOC_RING_UP (from the AoC) or %GS101_AOC_RING_DOWN.
 *
 * Return: its size in bytes, 0 where the ring has no buffer that way.
 */
size_t gs101_aoc_ring_size(struct gs101_aoc_ring *ring, unsigned int dir)
{
	return dir <= AOC_DOWN ? ring->q[dir].size : 0;
}
EXPORT_SYMBOL_GPL(gs101_aoc_ring_size);

/**
 * gs101_aoc_ring_written() - the bytes ever written into a ring.
 * @ring:	the ring.
 * @dir:	which of its buffers.
 *
 * Return: the writer's counter, which wraps at 2^32.
 */
u32 gs101_aoc_ring_written(struct gs101_aoc_ring *ring, unsigned int dir)
{
	return dir <= AOC_DOWN ? READ_ONCE(ring->hdr->regions[dir].tx) : 0;
}
EXPORT_SYMBOL_GPL(gs101_aoc_ring_written);

/**
 * gs101_aoc_ring_taken() - the bytes ever taken out of a ring.
 * @ring:	the ring.
 * @dir:	which of its buffers.
 *
 * Return: the reader's counter, which wraps at 2^32.
 */
u32 gs101_aoc_ring_taken(struct gs101_aoc_ring *ring, unsigned int dir)
{
	return dir <= AOC_DOWN ? READ_ONCE(ring->hdr->regions[dir].rx) : 0;
}
EXPORT_SYMBOL_GPL(gs101_aoc_ring_taken);

/* What the writer has written and the reader not taken yet. */
static u32 aoc_ring_used(struct gs101_aoc_ring *ring, unsigned int dir)
{
	struct aoc_region *r = &ring->hdr->regions[dir];

	return min(READ_ONCE(r->tx) - READ_ONCE(r->rx), ring->q[dir].size);
}

/**
 * gs101_aoc_ring_write() - write into the ring the AoC reads.
 * @ring:	the ring.
 * @from:	what to write.
 * @len:	how much, at most.
 *
 * Writes what fits into the ring's free space.
 *
 * Return: the bytes written, or a negative error.
 */
ssize_t gs101_aoc_ring_write(struct gs101_aoc_ring *ring,
			     struct iov_iter *from, size_t len)
{
	struct aoc_region *r = &ring->hdr->regions[AOC_DOWN];
	const struct aoc_queue *q = &ring->q[AOC_DOWN];
	void *buf = ring->edge->ipc + q->offset;
	u32 wp, first;
	size_t n;

	if (!q->size)
		return -EOPNOTSUPP;
	if (!READ_ONCE(ring->edge->up))
		return -ENODEV;

	len = min_t(size_t, len, q->size - aoc_ring_used(ring, AOC_DOWN));
	wp = READ_ONCE(r->wp);
	if (wp >= q->size)
		return -EIO;

	first = min_t(size_t, len, q->size - wp);
	n = copy_from_iter(buf + wp, first, from);
	if (n == first && len > first)
		n += copy_from_iter(buf, len - first, from);
	if (!n)
		return len ? -EFAULT : 0;

	/* The bytes are in place before the AoC can see them. */
	wmb();
	WRITE_ONCE(r->wp, (wp + n) % q->size);
	WRITE_ONCE(r->tx, READ_ONCE(r->tx) + n);

	return n;
}
EXPORT_SYMBOL_GPL(gs101_aoc_ring_write);

/**
 * gs101_aoc_ring_put() - write a buffer over what the AoC read before.
 * @ring:	the ring.
 * @data:	what to write.
 * @len:	how much; at most the ring's size.
 *
 * Some rings carry one buffer at a time, which the AoC reads where a
 * command tells it to and never takes (audio_bulk_tx): the AP writes on
 * from its write pointer whatever the ring holds, as the AoC's own driver
 * does with every ring.
 *
 * Return: the bytes written, or a negative error.
 */
ssize_t gs101_aoc_ring_put(struct gs101_aoc_ring *ring, const void *data,
			   size_t len)
{
	struct aoc_region *r = &ring->hdr->regions[AOC_DOWN];
	const struct aoc_queue *q = &ring->q[AOC_DOWN];
	void *buf = ring->edge->ipc + q->offset;
	u32 wp, first;

	if (!q->size)
		return -EOPNOTSUPP;
	if (!READ_ONCE(ring->edge->up))
		return -ENODEV;
	if (len > q->size)
		return -E2BIG;

	wp = READ_ONCE(r->wp);
	if (wp >= q->size)
		return -EIO;

	first = min_t(size_t, len, q->size - wp);
	memcpy(buf + wp, data, first);
	memcpy(buf, data + first, len - first);

	/* The bytes are in place before the AoC can see them. */
	wmb();
	WRITE_ONCE(r->wp, (wp + len) % q->size);
	WRITE_ONCE(r->tx, READ_ONCE(r->tx) + len);

	return len;
}
EXPORT_SYMBOL_GPL(gs101_aoc_ring_put);

/**
 * gs101_aoc_ring_read() - read from the ring the AoC writes.
 * @ring:	the ring.
 * @to:		where to.
 * @len:	how much, at most.
 *
 * Return: the bytes read, or a negative error.
 */
ssize_t gs101_aoc_ring_read(struct gs101_aoc_ring *ring, struct iov_iter *to,
			    size_t len)
{
	struct aoc_region *r = &ring->hdr->regions[AOC_UP];
	const struct aoc_queue *q = &ring->q[AOC_UP];
	void *buf = ring->edge->ipc + q->offset;
	u32 rp, first;
	size_t n;

	if (!q->size)
		return -EOPNOTSUPP;
	if (!READ_ONCE(ring->edge->up))
		return -ENODEV;

	len = min_t(size_t, len, aoc_ring_used(ring, AOC_UP));
	rp = READ_ONCE(r->rp);
	if (rp >= q->size)
		return -EIO;

	/* Read the bytes only after seeing they were written. */
	rmb();
	first = min_t(size_t, len, q->size - rp);
	n = copy_to_iter(buf + rp, first, to);
	if (n == first && len > first)
		n += copy_to_iter(buf, len - first, to);
	if (!n)
		return len ? -EFAULT : 0;

	/* The bytes are copied before the AoC may write over them. */
	mb();
	WRITE_ONCE(r->rp, (rp + n) % q->size);
	WRITE_ONCE(r->rx, READ_ONCE(r->rx) + n);

	return n;
}
EXPORT_SYMBOL_GPL(gs101_aoc_ring_read);

/**
 * gs101_aoc_ring_discard() - drop what the AoC wrote and nobody read.
 * @ring:	the ring.
 */
void gs101_aoc_ring_discard(struct gs101_aoc_ring *ring)
{
	struct aoc_region *r = &ring->hdr->regions[AOC_UP];
	const struct aoc_queue *q = &ring->q[AOC_UP];
	u32 n;

	if (!q->size || !READ_ONCE(ring->edge->up))
		return;

	n = aoc_ring_used(ring, AOC_UP);
	WRITE_ONCE(r->rp, (READ_ONCE(r->rp) + n) % q->size);
	WRITE_ONCE(r->rx, READ_ONCE(r->rx) + n);
}
EXPORT_SYMBOL_GPL(gs101_aoc_ring_discard);

/**
 * gs101_aoc_queue_open() - open an endpoint on another of the AoC's queues.
 * @rpdev:	one of the AoC's queue devices, whose driver is bound.
 * @name:	the other queue service's name.
 * @cb:		called with each message from the AoC.
 * @priv:	passed to @cb.
 *
 * For a driver that speaks to the AoC on more than its own queue. The
 * endpoint must be closed with gs101_aoc_queue_close() before @rpdev's
 * driver unbinds.
 *
 * Return: the endpoint, or an error pointer: -EPROBE_DEFER while the
 * firmware's service has no device yet, -ENOENT when it offers none.
 */
struct rpmsg_endpoint *gs101_aoc_queue_open(struct rpmsg_device *rpdev,
					    const char *name,
					    rpmsg_rx_cb_t cb, void *priv)
{
	struct rpmsg_channel_info chinfo = {
		.src = RPMSG_ADDR_ANY,
		.dst = RPMSG_ADDR_ANY,
	};
	struct gs101_aoc_edge *edge;
	struct rpmsg_endpoint *ept;
	struct rpmsg_device *other = NULL;
	bool offered = false;
	unsigned int i;

	if (rpdev->ops != &aoc_rpdev_ops)
		return ERR_PTR(-EINVAL);

	edge = to_aoc_rpdev(rpdev)->service->edge;
	for (i = 0; i < edge->num_services; i++) {
		struct aoc_service *svc = &edge->services[i];

		if (strcmp(svc->name, name))
			continue;
		offered = true;
		if (svc->registered) {
			other = svc->rpdev;
			break;
		}
	}
	if (!other)
		return ERR_PTR(offered ? -EPROBE_DEFER : -ENOENT);

	get_device(&other->dev);
	strscpy(chinfo.name, name, sizeof(chinfo.name));
	ept = rpmsg_create_ept(other, cb, priv, chinfo);
	if (!ept) {
		put_device(&other->dev);
		return ERR_PTR(-EBUSY);
	}

	return ept;
}
EXPORT_SYMBOL_GPL(gs101_aoc_queue_open);

/**
 * gs101_aoc_queue_close() - close an endpoint from gs101_aoc_queue_open().
 * @ept:	the endpoint.
 */
void gs101_aoc_queue_close(struct rpmsg_endpoint *ept)
{
	struct rpmsg_device *other = ept->rpdev;

	rpmsg_destroy_ept(ept);
	put_device(&other->dev);
}
EXPORT_SYMBOL_GPL(gs101_aoc_queue_close);

static int aoc_register_service(struct gs101_aoc_edge *edge,
				struct aoc_service *svc)
{
	struct aoc_rpmsg_device *adev;
	struct rpmsg_device *rpdev;
	int ret;

	adev = kzalloc_obj(*adev);
	if (!adev)
		return -ENOMEM;

	adev->service = svc;
	rpdev = &adev->rpdev;
	rpdev->ops = &aoc_rpdev_ops;
	rpdev->src = svc->index;
	rpdev->dst = svc->index;
	rpdev->little_endian = true;
	strscpy(rpdev->id.name, svc->name, RPMSG_NAME_SIZE);
	rpdev->dev.parent = edge->dev;
	rpdev->dev.of_node = aoc_service_node(edge, svc->name);
	rpdev->dev.release = aoc_rpdev_release;

	ret = rpmsg_register_device(rpdev);
	if (ret)
		return ret;

	svc->rpdev = rpdev;
	svc->registered = true;
	return 0;
}

/* In the reverse of their registration's order: the described ones first. */
static void aoc_unregister_services(struct gs101_aoc_edge *edge)
{
	unsigned int i, pass;

	for (pass = 0; pass < 2; pass++)
		for (i = 0; i < edge->num_services; i++) {
			struct aoc_service *svc = &edge->services[i];
			struct rpmsg_channel_info chinfo = {
				.src = svc->index,
				.dst = svc->index,
			};

			if (!svc->registered || !!svc->rpdev->dev.of_node == pass)
				continue;
			strscpy(chinfo.name, svc->name, sizeof(chinfo.name));
			rpmsg_unregister_device(edge->dev, &chinfo);
			svc->rpdev = NULL;
			svc->registered = false;
		}
}

static int aoc_services_show(struct seq_file *s, void *unused)
{
	struct gs101_aoc_edge *edge = s->private;
	unsigned int i;

	seq_puts(s, "doorbells rung:");
	for (i = 0; i < AOC_NUM_DOORBELLS; i++)
		seq_printf(s, " %d", atomic_read(&edge->rung[i]));
	seq_puts(s, "\n");

	for (i = 0; i < edge->num_services; i++) {
		struct aoc_service *svc = &edge->services[i];
		struct aoc_region *up = &svc->hdr->regions[AOC_UP];
		struct aoc_region *down = &svc->hdr->regions[AOC_DOWN];

		seq_printf(s, "%2u %-32s db %2u up %u/%u of %u down %u/%u of %u%s\n",
			   svc->index, svc->name, svc->doorbell,
			   READ_ONCE(up->tx), READ_ONCE(up->rx), svc->q[AOC_UP].slots,
			   READ_ONCE(down->tx), READ_ONCE(down->rx),
			   svc->q[AOC_DOWN].slots, svc->ept ? " open" : "");
	}

	for (i = 0; i < edge->num_rings; i++) {
		struct gs101_aoc_ring *ring = &edge->rings[i];
		struct aoc_region *up = &ring->hdr->regions[AOC_UP];
		struct aoc_region *down = &ring->hdr->regions[AOC_DOWN];

		seq_printf(s, "ring %-32s up %u/%u of %u down %u/%u of %u\n",
			   ring->name,
			   READ_ONCE(up->tx), READ_ONCE(up->rx), ring->q[AOC_UP].size,
			   READ_ONCE(down->tx), READ_ONCE(down->rx),
			   ring->q[AOC_DOWN].size);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(aoc_services);

static int aoc_subdev_start(struct rproc_subdev *subdev)
{
	struct gs101_aoc_edge *edge = to_aoc_edge(subdev);
	struct gs101_aoc_control_block *cb;
	u32 services, service_size, services_offset;
	size_t max_msg = 0;
	unsigned int i, n = 0, pass;

	edge->ipc = edge->ops->ipc(edge->dev, &edge->ipc_size);
	cb = edge->ipc;
	if (!cb || edge->ipc_size < sizeof(*cb)) {
		dev_err(edge->dev, "bad service table\n");
		return -EINVAL;
	}

	/* The AoC may change the table: check and use one reading of it. */
	services = READ_ONCE(cb->services);
	service_size = READ_ONCE(cb->service_size);
	services_offset = READ_ONCE(cb->services_offset);
	if (service_size < sizeof(struct aoc_service_hdr) ||
	    (u64)services_offset + (u64)services * service_size >
	    edge->ipc_size) {
		dev_err(edge->dev, "bad service table\n");
		return -EINVAL;
	}

	edge->services = kcalloc(services, sizeof(*edge->services),
				 GFP_KERNEL);
	edge->rings = kcalloc(services, sizeof(*edge->rings), GFP_KERNEL);
	if (!edge->services || !edge->rings) {
		kfree(edge->services);
		kfree(edge->rings);
		edge->services = NULL;
		edge->rings = NULL;
		return -ENOMEM;
	}

	for (i = 0; i < services; i++) {
		struct aoc_service_hdr *hdr = edge->ipc + services_offset +
					      i * service_size;
		struct aoc_service *svc = &edge->services[n];
		u32 flags = READ_ONCE(hdr->flags);

		if (AOC_SERVICE_TYPE(flags) == AOC_SERVICE_TYPE_RING) {
			struct gs101_aoc_ring *ring = &edge->rings[edge->num_rings];

			if (!aoc_ring_take(edge, &hdr->regions[AOC_UP],
					   &ring->q[AOC_UP]) ||
			    !aoc_ring_take(edge, &hdr->regions[AOC_DOWN],
					   &ring->q[AOC_DOWN])) {
				dev_warn(edge->dev, "skipping ring %u: bad header\n",
					 i);
				continue;
			}
			ring->edge = edge;
			ring->hdr = hdr;
			memcpy(ring->name, hdr->name, sizeof(ring->name));
			ring->name[sizeof(ring->name) - 1] = '\0';
			edge->num_rings++;
			continue;
		}

		if (AOC_SERVICE_TYPE(flags) != AOC_SERVICE_TYPE_QUEUE)
			continue;

		if (!aoc_queue_take(edge, &hdr->regions[AOC_UP],
				    &svc->q[AOC_UP]) ||
		    !aoc_queue_take(edge, &hdr->regions[AOC_DOWN],
				    &svc->q[AOC_DOWN]) ||
		    AOC_SERVICE_DOORBELL(flags) >= AOC_NUM_DOORBELLS) {
			dev_warn(edge->dev, "skipping service %u: bad header\n",
				 i);
			continue;
		}

		svc->edge = edge;
		svc->hdr = hdr;
		memcpy(svc->name, hdr->name, sizeof(svc->name));
		svc->name[sizeof(svc->name) - 1] = '\0';
		svc->index = i;
		svc->doorbell = AOC_SERVICE_DOORBELL(flags);
		mutex_init(&svc->tx_lock);
		max_msg = max_t(size_t, max_msg, svc->q[AOC_UP].size);
		n++;
	}
	edge->num_services = n;

	edge->rx_buf = kmalloc(max_t(size_t, max_msg, AOC_MSG_HDR_SIZE),
			       GFP_KERNEL);
	if (!edge->rx_buf) {
		kfree(edge->services);
		edge->services = NULL;
		kfree(edge->rings);
		edge->rings = NULL;
		edge->num_rings = 0;
		return -ENOMEM;
	}

	for (i = 0; i < AOC_NUM_DOORBELLS; i++)
		atomic_set(&edge->rung[i], 0);
	WRITE_ONCE(edge->up, true);
	edge->debugfs = debugfs_create_file("gs101-aoc-services", 0400, NULL,
					    edge, &aoc_services_fops);

	/*
	 * A service the device tree describes may have a driver that opens
	 * other services' queues as it probes: register those last.
	 */
	for (pass = 0; pass < 2; pass++)
		for (i = 0; i < edge->num_services; i++) {
			struct aoc_service *svc = &edge->services[i];

			if (aoc_service_described(edge, svc) != pass)
				continue;
			if (aoc_register_service(edge, svc))
				dev_warn(edge->dev, "no device for %s\n",
					 svc->name);
		}

	dev_info(edge->dev, "%u message queues, %u rings\n",
		 edge->num_services, edge->num_rings);
	return 0;
}

static void aoc_subdev_stop(struct rproc_subdev *subdev, bool crashed)
{
	struct gs101_aoc_edge *edge = to_aoc_edge(subdev);

	WRITE_ONCE(edge->up, false);
	wake_up_interruptible_all(&edge->tx_wq);

	debugfs_remove(edge->debugfs);
	edge->debugfs = NULL;

	aoc_unregister_services(edge);
	cancel_work_sync(&edge->rx_work);
	bitmap_zero(edge->pending, AOC_NUM_DOORBELLS);

	kfree(edge->rx_buf);
	edge->rx_buf = NULL;
	kfree(edge->services);
	edge->services = NULL;
	edge->num_services = 0;
	kfree(edge->rings);
	edge->rings = NULL;
	edge->num_rings = 0;
	edge->ipc = NULL;
}

/**
 * gs101_aoc_rpmsg_create_subdev() - the AoC's services, for its driver.
 * @dev:	the AoC's device, the parent of the services' devices.
 * @ops:	what the AoC's driver provides.
 *
 * Return: the subdevice to add to the AoC's remote processor, or an error.
 */
struct rproc_subdev *
gs101_aoc_rpmsg_create_subdev(struct device *dev,
			      const struct gs101_aoc_rpmsg_ops *ops)
{
	struct gs101_aoc_edge *edge;

	edge = kzalloc_obj(*edge);
	if (!edge)
		return ERR_PTR(-ENOMEM);

	edge->dev = dev;
	edge->ops = ops;
	mutex_init(&edge->epts_lock);
	INIT_WORK(&edge->rx_work, aoc_rx_work);
	init_waitqueue_head(&edge->tx_wq);
	edge->subdev.start = aoc_subdev_start;
	edge->subdev.stop = aoc_subdev_stop;

	return &edge->subdev;
}
EXPORT_SYMBOL_GPL(gs101_aoc_rpmsg_create_subdev);

/**
 * gs101_aoc_rpmsg_destroy_subdev() - free the AoC's services.
 * @subdev:	the subdevice, removed from the remote processor.
 */
void gs101_aoc_rpmsg_destroy_subdev(struct rproc_subdev *subdev)
{
	struct gs101_aoc_edge *edge = to_aoc_edge(subdev);

	cancel_work_sync(&edge->rx_work);
	kfree(edge);
}
EXPORT_SYMBOL_GPL(gs101_aoc_rpmsg_destroy_subdev);

MODULE_DESCRIPTION("gs101 Always-on Compute (AoC) message queues as rpmsg devices, and its rings");
MODULE_LICENSE("GPL");

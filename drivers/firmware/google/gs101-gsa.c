// SPDX-License-Identifier: GPL-2.0-only
/*
 * The gs101 Google Security Anchor (GSA), a security core that
 * authenticates and starts the firmware of other subsystems. The
 * application processor sends it one request at a time over a mailbox and
 * waits for the reply.
 *
 * Only the requests for the Always-on Compute (AoC) subsystem are here. Its
 * images are loaded over the mailbox. Its state commands and unloading go
 * through Trusty's hardware manager, which also sets up the AoC's secure
 * side (its stream security, SSMT) before passing them on to the GSA.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/google/gs101-gsa.h>
#include <linux/io.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox/exynos-message.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/trusty/trusty_ipc.h>

/* Requests */
#define GSA_CMD_LOAD_AOC_FW_IMG		90
#define GSA_CMD_AOC_CMD			91
#define GSA_CMD_UNLOAD_AOC_FW_IMG	92
#define GSA_CMD_WAKELOCK_ACQUIRE	150
#define GSA_CMD_WAKELOCK_RELEASE	151

/* GSA stage-2 MPU, in its power domain */
#define S2MPU_CTRL0			0x0000

/* A reply carries its request's command with this bit set. */
#define GSA_CMD_RSP			BIT(31)

/* Request: command, argument count, arguments. */
#define GSA_REQ_HDR_WORDS		2
/* Reply: command, error, argument count, arguments. */
#define GSA_RSP_CMD			0
#define GSA_RSP_ERR			1
#define GSA_RSP_ARGC			2
#define GSA_RSP_ARGS			3

/* Errors in a reply, as the GSA's ROM and firmware define them */
#define GSA_ERR_OK			0
#define GSA_ERR_INVALID_ARGS		1
#define GSA_ERR_AUTH_FAILED		2
#define GSA_ERR_BUSY			3
#define GSA_ERR_ALREADY_RUNNING		4
#define GSA_ERR_OUT_OF_RESOURCES	5
#define GSA_ERR_BAD_HANDLE		6
#define GSA_ERR_TIMED_OUT		130

/* Authenticating an image takes the longest. */
#define GSA_TIMEOUT_MS			10000

/* Trusty's hardware manager for the AoC */
#define HWMGR_AOC_PORT			"com.android.trusty.gsa.hwmgr.aoc"
#define HWMGR_CMD_STATE_CMD		1
#define HWMGR_CMD_UNLOAD_IMG		2
#define HWMGR_CMD_RESP			BIT(31)
/* Trusty IPC comes up after Trusty itself; wait for it this long. */
#define HWMGR_ONLINE_TIMEOUT_MS		5000
#define HWMGR_TIMEOUT_MS		5000

/**
 * struct gs101_gsa - the GSA's driver data.
 * @dev:	the GSA's device.
 * @s2mpu:	optional stage-2 MPU registers, opened around image loads.
 * @cl:		the mailbox client.
 * @chan:	the mailbox channel.
 * @lock:	one request at a time.
 * @done:	completed by the reply.
 * @rsp:	the reply.
 */
struct gs101_gsa {
	struct device *dev;
	void __iomem *s2mpu;
	struct mbox_client cl;
	struct mbox_chan *chan;
	struct mutex lock; /* one request at a time */
	struct completion done;
	u32 rsp[EXYNOS_MBOX_MSG_WORDS];
};

static void gs101_gsa_rx(struct mbox_client *cl, void *msg)
{
	struct gs101_gsa *gsa = container_of(cl, struct gs101_gsa, cl);

	memcpy(gsa->rsp, msg, sizeof(gsa->rsp));
	complete(&gsa->done);
}

static int gs101_gsa_errno(struct gs101_gsa *gsa, u32 cmd, u32 err)
{
	if (err == GSA_ERR_OK)
		return 0;

	dev_err(gsa->dev, "request %u failed: error %u\n", cmd, err);

	switch (err) {
	case GSA_ERR_INVALID_ARGS:
	case GSA_ERR_BAD_HANDLE:
		return -EINVAL;
	case GSA_ERR_AUTH_FAILED:
		return -EACCES;
	case GSA_ERR_BUSY:
		return -EBUSY;
	case GSA_ERR_ALREADY_RUNNING:
		return -EEXIST;
	case GSA_ERR_OUT_OF_RESOURCES:
		return -ENOMEM;
	case GSA_ERR_TIMED_OUT:
		return -ETIMEDOUT;
	default:
		return -EIO;
	}
}

/*
 * Send @cmd with @argc arguments and wait for the reply, whose first
 * @rsp_max arguments go to @rsp. Returns how many arguments the reply had,
 * or an error.
 */
static int gs101_gsa_send(struct gs101_gsa *gsa, u32 cmd, const u32 *args,
			  unsigned int argc, u32 *rsp, unsigned int rsp_max)
{
	u32 words[EXYNOS_MBOX_MSG_WORDS];
	struct exynos_mbox_data_msg msg = {
		.words = words,
		.count = GSA_REQ_HDR_WORDS + argc,
	};
	unsigned int rsp_argc;
	int ret;

	if (msg.count > EXYNOS_MBOX_MSG_WORDS)
		return -EINVAL;

	words[0] = cmd;
	words[1] = argc;
	memcpy(&words[GSA_REQ_HDR_WORDS], args, argc * sizeof(*args));

	mutex_lock(&gsa->lock);
	reinit_completion(&gsa->done);

	ret = mbox_send_message(gsa->chan, &msg);
	if (ret < 0)
		goto out;

	if (!wait_for_completion_timeout(&gsa->done,
					 msecs_to_jiffies(GSA_TIMEOUT_MS))) {
		dev_err(gsa->dev, "request %u: no reply\n", cmd);
		ret = -ETIMEDOUT;
		mbox_client_txdone(gsa->chan, ret);
		goto out;
	}
	mbox_client_txdone(gsa->chan, 0);

	if (gsa->rsp[GSA_RSP_CMD] != (cmd | GSA_CMD_RSP)) {
		dev_err(gsa->dev, "request %u: reply to %#x\n", cmd,
			gsa->rsp[GSA_RSP_CMD]);
		ret = -EIO;
		goto out;
	}

	ret = gs101_gsa_errno(gsa, cmd, gsa->rsp[GSA_RSP_ERR]);
	if (ret)
		goto out;

	rsp_argc = gsa->rsp[GSA_RSP_ARGC];
	if (rsp_argc > EXYNOS_MBOX_MSG_WORDS - GSA_RSP_ARGS) {
		ret = -EIO;
		goto out;
	}
	memcpy(rsp, &gsa->rsp[GSA_RSP_ARGS],
	       min(rsp_argc, rsp_max) * sizeof(*rsp));
	ret = rsp_argc;
out:
	mutex_unlock(&gsa->lock);
	return ret;
}

/**
 * gs101_gsa_aoc_load() - have the GSA authenticate and load an AoC image.
 * @gsa:	the GSA.
 * @header:	the image's signed header.
 * @header_len:	its length.
 * @body:	where the image's body is, in the AoC's carveout.
 *
 * The GSA keeps a loaded image until gs101_gsa_aoc_unload().
 *
 * Return: 0, or an error.
 */
int gs101_gsa_aoc_load(struct gs101_gsa *gsa, const void *header,
		       size_t header_len, phys_addr_t body)
{
	dma_addr_t hdr_dma;
	void *hdr;
	u32 args[4], ctrl0 = 0;
	bool s2mpu_locked = false;
	int ret;

	hdr = dma_alloc_coherent(gsa->dev, header_len, &hdr_dma, GFP_KERNEL);
	if (!hdr)
		return -ENOMEM;
	memcpy(hdr, header, header_len);

	args[0] = lower_32_bits(hdr_dma);
	args[1] = upper_32_bits(hdr_dma);
	args[2] = lower_32_bits(body);
	args[3] = upper_32_bits(body);

	/*
	 * Without a hypervisor managing the GSA's S2MPU, open CTRL0 under a
	 * GSA wakelock so the GSA core can DMA the signed header.
	 */
	if (gsa->s2mpu) {
		ret = gs101_gsa_send(gsa, GSA_CMD_WAKELOCK_ACQUIRE, NULL, 0,
				     NULL, 0);
		if (ret < 0)
			goto out_free;
		s2mpu_locked = true;
		ctrl0 = readl(gsa->s2mpu + S2MPU_CTRL0);
		if (ctrl0)
			writel(0, gsa->s2mpu + S2MPU_CTRL0);
	}

	ret = gs101_gsa_send(gsa, GSA_CMD_LOAD_AOC_FW_IMG, args,
			     ARRAY_SIZE(args), NULL, 0);

	if (s2mpu_locked) {
		if (ctrl0)
			writel(ctrl0, gsa->s2mpu + S2MPU_CTRL0);
		gs101_gsa_send(gsa, GSA_CMD_WAKELOCK_RELEASE, NULL, 0,
			       NULL, 0);
	}

out_free:
	dma_free_coherent(gsa->dev, header_len, hdr, hdr_dma);
	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(gs101_gsa_aoc_load);

/**
 * gs101_gsa_aoc_unload() - have the GSA drop the AoC image it loaded.
 * @gsa:	the GSA.
 *
 * Return: 0, or an error.
 */
int gs101_gsa_aoc_unload(struct gs101_gsa *gsa)
{
	int ret = gs101_gsa_send(gsa, GSA_CMD_UNLOAD_AOC_FW_IMG, NULL, 0,
				 NULL, 0);

	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(gs101_gsa_aoc_unload);

/**
 * gs101_gsa_aoc_cmd() - have the GSA act on the AoC.
 * @gsa:	the GSA.
 * @cmd:	what to do.
 * @reply:	if not NULL, the GSA's answer: for %GS101_GSA_AOC_GET_STATE,
 *		the AoC's state.
 *
 * Return: 0, or an error.
 */
int gs101_gsa_aoc_cmd(struct gs101_gsa *gsa, enum gs101_gsa_aoc_cmd cmd,
		      u32 *reply)
{
	u32 arg = cmd, rsp = 0;
	int ret;

	ret = gs101_gsa_send(gsa, GSA_CMD_AOC_CMD, &arg, 1, &rsp, 1);
	if (ret < 0)
		return ret;

	if (reply)
		*reply = rsp;
	return 0;
}
EXPORT_SYMBOL_GPL(gs101_gsa_aoc_cmd);

struct gs101_gsa_hwmgr_xchg {
	struct completion connected;
	struct completion replied;
	u32 rsp[4];
	size_t rsp_len;
};

static void gs101_gsa_hwmgr_event(void *arg, int event)
{
	struct gs101_gsa_hwmgr_xchg *x = arg;

	if (event == TIPC_CHANNEL_CONNECTED)
		complete(&x->connected);
}

static struct tipc_msg_buf *gs101_gsa_hwmgr_msg(void *arg,
						struct tipc_msg_buf *mb)
{
	struct gs101_gsa_hwmgr_xchg *x = arg;
	size_t len = min(mb_avail_data(mb), sizeof(x->rsp));

	memcpy(x->rsp, mb_get_data(mb, len), len);
	x->rsp_len = len;
	complete(&x->replied);

	return mb;
}

/* The channel's last reference is gone: no handler can run any more. */
static void gs101_gsa_hwmgr_release(void *arg)
{
	kfree(arg);
}

static const struct tipc_chan_ops gs101_gsa_hwmgr_ops = {
	.handle_event = gs101_gsa_hwmgr_event,
	.handle_msg = gs101_gsa_hwmgr_msg,
	.handle_release = gs101_gsa_hwmgr_release,
};

/*
 * Send @req to Trusty's hardware manager for the AoC and return the reply's
 * first word after its header (the state, for a state command), 0 if it
 * has none, or an error.
 */
static int gs101_gsa_hwmgr(struct gs101_gsa *gsa, const u32 *req,
			   size_t req_len)
{
	struct gs101_gsa_hwmgr_xchg *x;
	unsigned long timeout = jiffies +
				msecs_to_jiffies(HWMGR_ONLINE_TIMEOUT_MS);
	struct tipc_msg_buf *txbuf;
	struct tipc_chan *chan;
	int ret;

	/*
	 * Not on the stack: after a timeout, Trusty IPC may still call the
	 * channel's handlers with it until the channel's release frees it.
	 */
	x = kzalloc(sizeof(*x), GFP_KERNEL);
	if (!x)
		return -ENOMEM;
	init_completion(&x->connected);
	init_completion(&x->replied);

	mutex_lock(&gsa->lock);

	/* Trusty IPC has no channel to give out until it is online. */
	for (;;) {
		chan = tipc_create_channel(NULL, &gs101_gsa_hwmgr_ops, x);
		if (!IS_ERR(chan) || PTR_ERR(chan) != -ENOENT ||
		    time_after(jiffies, timeout))
			break;
		msleep(20);
	}
	if (IS_ERR(chan)) {
		kfree(x);
		ret = PTR_ERR(chan);
		dev_err(gsa->dev, "no Trusty IPC channel: %d\n", ret);
		goto out_unlock;
	}

	ret = tipc_chan_connect(chan, HWMGR_AOC_PORT);
	if (ret)
		goto out_destroy;
	if (!wait_for_completion_timeout(&x->connected,
					 msecs_to_jiffies(HWMGR_TIMEOUT_MS))) {
		ret = -ETIMEDOUT;
		goto out_shutdown;
	}

	txbuf = tipc_chan_get_txbuf_timeout(chan,
					    msecs_to_jiffies(HWMGR_TIMEOUT_MS));
	if (IS_ERR(txbuf)) {
		ret = PTR_ERR(txbuf);
		goto out_shutdown;
	}
	memcpy(mb_put_data(txbuf, req_len), req, req_len);
	ret = tipc_chan_queue_msg(chan, txbuf);
	if (ret) {
		tipc_chan_put_txbuf(chan, txbuf);
		goto out_shutdown;
	}

	if (!wait_for_completion_timeout(&x->replied,
					 msecs_to_jiffies(HWMGR_TIMEOUT_MS))) {
		ret = -ETIMEDOUT;
		goto out_shutdown;
	}

	/* Reply: the request's command with HWMGR_CMD_RESP, an error, data. */
	if (x->rsp_len < 2 * sizeof(u32) ||
	    x->rsp[0] != (req[0] | HWMGR_CMD_RESP)) {
		ret = -EIO;
	} else if (x->rsp[1]) {
		dev_err(gsa->dev, "hardware manager request %u: error %d\n",
			req[0], (int)x->rsp[1]);
		ret = -EIO;
	} else {
		ret = x->rsp_len >= 3 * sizeof(u32) ? x->rsp[2] : 0;
	}

out_shutdown:
	tipc_chan_shutdown(chan);
out_destroy:
	/* May free x: nothing reads it after this. */
	tipc_chan_destroy(chan);
out_unlock:
	mutex_unlock(&gsa->lock);
	if (ret < 0)
		dev_err(gsa->dev, "hardware manager request %u failed: %d\n",
			req[0], ret);
	return ret;
}

/**
 * gs101_gsa_aoc_hwmgr_cmd() - have the GSA act on the AoC, through Trusty.
 * @gsa:	the GSA.
 * @cmd:	what to do.
 * @state:	if not NULL, the AoC's state after it.
 *
 * Trusty's hardware manager sets up the AoC's secure side as the command
 * needs, then passes it on to the GSA. Starting the AoC goes this way.
 *
 * Return: 0, or an error.
 */
int gs101_gsa_aoc_hwmgr_cmd(struct gs101_gsa *gsa, enum gs101_gsa_aoc_cmd cmd,
			    u32 *state)
{
	u32 req[2] = { HWMGR_CMD_STATE_CMD, cmd };
	int ret = gs101_gsa_hwmgr(gsa, req, sizeof(req));

	if (ret < 0)
		return ret;

	if (state)
		*state = ret;
	return 0;
}
EXPORT_SYMBOL_GPL(gs101_gsa_aoc_hwmgr_cmd);

/**
 * gs101_gsa_aoc_hwmgr_unload() - have the GSA drop the AoC image, through
 * Trusty.
 * @gsa:	the GSA.
 *
 * Return: 0, or an error.
 */
int gs101_gsa_aoc_hwmgr_unload(struct gs101_gsa *gsa)
{
	u32 req[1] = { HWMGR_CMD_UNLOAD_IMG };
	int ret = gs101_gsa_hwmgr(gsa, req, sizeof(req));

	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(gs101_gsa_aoc_hwmgr_unload);

static void gs101_gsa_put_device(void *data)
{
	put_device(data);
}

/**
 * devm_gs101_gsa_get_by_phandle() - the GSA that a device's property names.
 * @dev:	the client device.
 * @prop:	the name of the property holding the GSA's phandle.
 *
 * Return: the GSA, ERR_PTR(-EPROBE_DEFER) while it has not probed, or
 * another error.
 */
struct gs101_gsa *devm_gs101_gsa_get_by_phandle(struct device *dev,
						const char *prop)
{
	struct platform_device *pdev;
	struct device_node *np;
	struct gs101_gsa *gsa;
	int ret;

	np = of_parse_phandle(dev->of_node, prop, 0);
	if (!np)
		return ERR_PTR(-ENODEV);

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	ret = devm_add_action_or_reset(dev, gs101_gsa_put_device, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	gsa = platform_get_drvdata(pdev);
	if (!gsa)
		return ERR_PTR(-EPROBE_DEFER);

	return gsa;
}
EXPORT_SYMBOL_GPL(devm_gs101_gsa_get_by_phandle);

static int gs101_gsa_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_gsa *gsa;

	gsa = devm_kzalloc(dev, sizeof(*gsa), GFP_KERNEL);
	if (!gsa)
		return -ENOMEM;

	gsa->dev = dev;
	mutex_init(&gsa->lock);
	init_completion(&gsa->done);

	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "s2mpu")) {
		gsa->s2mpu = devm_platform_ioremap_resource_byname(pdev, "s2mpu");
		if (IS_ERR(gsa->s2mpu))
			return PTR_ERR(gsa->s2mpu);
	}

	gsa->cl.dev = dev;
	gsa->cl.rx_callback = gs101_gsa_rx;
	gsa->cl.knows_txdone = true;

	gsa->chan = mbox_request_channel(&gsa->cl, 0);
	if (IS_ERR(gsa->chan))
		return dev_err_probe(dev, PTR_ERR(gsa->chan),
				     "Failed to get the mailbox\n");

	platform_set_drvdata(pdev, gsa);
	return 0;
}

static void gs101_gsa_remove(struct platform_device *pdev)
{
	struct gs101_gsa *gsa = platform_get_drvdata(pdev);

	mbox_free_channel(gsa->chan);
}

static const struct of_device_id gs101_gsa_match[] = {
	{ .compatible = "google,gs101-gsa" },
	{ .compatible = "google,gs201-gsa" },
	{}
};
MODULE_DEVICE_TABLE(of, gs101_gsa_match);

static struct platform_driver gs101_gsa_driver = {
	.probe = gs101_gsa_probe,
	.remove = gs101_gsa_remove,
	.driver = {
		.name = "gs101-gsa",
		.of_match_table = gs101_gsa_match,
	},
};
module_platform_driver(gs101_gsa_driver);

MODULE_DESCRIPTION("gs101 Google Security Anchor (GSA) client");
MODULE_LICENSE("GPL");

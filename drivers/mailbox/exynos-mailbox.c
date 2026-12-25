// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2020 Samsung Electronics Co., Ltd.
 * Copyright 2020 Google LLC.
 * Copyright 2024 Linaro Ltd.
 */

#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_controller.h>
#include <linux/mailbox/exynos-message.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define EXYNOS_MBOX_INTGR0		0x20	/* Interrupt Generation Register 0 */
#define EXYNOS_MBOX_INTCR0		0x24	/* Interrupt Clear Register 0 */
#define EXYNOS_MBOX_INTMR0		0x28	/* Interrupt Mask Register 0 */
#define EXYNOS_MBOX_INTSR0		0x2c	/* Interrupt Status Register 0 */
#define EXYNOS_MBOX_INTMSR0		0x30	/* Interrupt Masked Status Register 0 */
#define EXYNOS_MBOX_INTGR1		0x40	/* Interrupt Generation Register 1 */
#define EXYNOS_MBOX_INTCR1		0x44	/* Interrupt Clear Register 1 */
#define EXYNOS_MBOX_INTMR1		0x48	/* Interrupt Mask Register 1 */
#define EXYNOS_MBOX_INTMSR1		0x50	/* Interrupt Masked Status Register 1 */
#define EXYNOS_MBOX_SR(n)		(0x80 + 4 * (n)) /* Shared Register n */

#define EXYNOS_MBOX_INTMR0_MASK		GENMASK(15, 0)
#define EXYNOS_MBOX_INTGR1_MASK		GENMASK(15, 0)

#define EXYNOS_MBOX_CHAN_COUNT		HWEIGHT32(EXYNOS_MBOX_INTGR1_MASK)

#define EXYNOS850_MBOX_INTGR0		0x8	/* Interrupt Generation Register 0	*/
#define EXYNOS850_MBOX_INTMR1		0x24	/* Interrupt Mask Register 1		*/

#define EXYNOS850_MBOX_INTMR1_MASK	GENMASK(15, 0)
#define EXYNOS850_MBOX_INTGR0_MASK	GENMASK(31, 16)

#define EXYNOS850_MBOX_CHAN_COUNT	HWEIGHT32(EXYNOS850_MBOX_INTGR0_MASK)

/**
 * enum exynos_mbox_mode - what the mailbox's channels are.
 * @EXYNOS_MBOX_VIRTUAL:	software channels, which pass the doorbell to
 *				ring in each message, polled by the client.
 * @EXYNOS_MBOX_DOORBELL:	each channel is the doorbell of its number, in
 *				both directions: the remote's doorbells
 *				interrupt us.
 * @EXYNOS_MBOX_MESSAGE:	as doorbells, carrying a message in the shared
 *				registers each way; the client acknowledges
 *				that a message was sent once it has the reply.
 */
enum exynos_mbox_mode {
	EXYNOS_MBOX_VIRTUAL,
	EXYNOS_MBOX_DOORBELL,
	EXYNOS_MBOX_MESSAGE,
};

/**
 * struct exynos_mbox_driver_data - platform-specific mailbox configuration.
 * @intgr:		offset to the IRQ generation register, doorbell
 *			to APM co-processor.
 * @intgr_shift:	shift to apply to the value written to IRQ generation
 *			register.
 * @intmr:		offset to the IRQ mask register.
 * @intmr_mask:		value to write to the mask register to mask out all
 *			interrupts.
 * @num_chans:		number of channels the mailbox can support (hardware
 *			capability).
 * @mode:		what the channels are.
 * @intsr_remote:	offset to the status register of the remote's
 *			interrupts, whose bits clear when it takes a doorbell.
 * @intcr:		offset to the clear register of our interrupts.
 * @intmsr:		offset to the masked status register of our
 *			interrupts.
 * @pclk_optional:	the application processor may have no clock for the
 *			mailbox.
 */
struct exynos_mbox_driver_data {
	u32 intgr;
	u32 intgr_shift;
	u32 intmr;
	u32 intmr_mask;
	int num_chans;
	enum exynos_mbox_mode mode;
	u32 intsr_remote;
	u32 intcr;
	u32 intmsr;
	bool pclk_optional;
};

/**
 * struct exynos_mbox - driver's private data.
 * @regs:	mailbox registers base address.
 * @mbox:	pointer to the mailbox controller.
 * @data:	pointer to driver platform-specific data.
 * @lock:	serializes the read-modify-write of the mask register.
 * @rx:		the shared registers of a received message.
 */
struct exynos_mbox {
	void __iomem *regs;
	struct mbox_controller *mbox;
	const struct exynos_mbox_driver_data *data;
	spinlock_t lock; /* protects the mask register */
	u32 rx[EXYNOS_MBOX_MSG_WORDS];
};

static const struct exynos_mbox_driver_data exynos850_mbox_data = {
	.intgr = EXYNOS850_MBOX_INTGR0,
	.intgr_shift = 16,
	.intmr = EXYNOS850_MBOX_INTMR1,
	.intmr_mask = EXYNOS850_MBOX_INTMR1_MASK,
	.num_chans = EXYNOS850_MBOX_CHAN_COUNT,
};

static const struct exynos_mbox_driver_data exynos_gs101_mbox_data = {
	.intgr = EXYNOS_MBOX_INTGR1,
	.intgr_shift = 0,
	.intmr = EXYNOS_MBOX_INTMR0,
	.intmr_mask = EXYNOS_MBOX_INTMR0_MASK,
	.num_chans = EXYNOS_MBOX_CHAN_COUNT,
};

/*
 * The mailbox in front of gs101's Always-on Compute (AoC) subsystem: the AP
 * rings the AoC through interrupt 0 and is rung through interrupt 1.
 */
static const struct exynos_mbox_driver_data exynos_gs101_aoc_mbox_data = {
	.intgr = EXYNOS_MBOX_INTGR0,
	.intgr_shift = 0,
	.intmr = EXYNOS_MBOX_INTMR1,
	.intmr_mask = GENMASK(15, 0),
	.num_chans = 16,
	.mode = EXYNOS_MBOX_DOORBELL,
	.intsr_remote = EXYNOS_MBOX_INTSR0,
	.intcr = EXYNOS_MBOX_INTCR1,
	.intmsr = EXYNOS_MBOX_INTMSR1,
};

/*
 * gs201 AoC mailboxes share the same register layout, but their APB clock is
 * not exposed as an independent gate to the application processor.
 */
static const struct exynos_mbox_driver_data exynos_gs201_aoc_mbox_data = {
	.intgr = EXYNOS_MBOX_INTGR0,
	.intgr_shift = 0,
	.intmr = EXYNOS_MBOX_INTMR1,
	.intmr_mask = GENMASK(15, 0),
	.num_chans = 16,
	.mode = EXYNOS_MBOX_DOORBELL,
	.intsr_remote = EXYNOS_MBOX_INTSR0,
	.intcr = EXYNOS_MBOX_INTCR1,
	.intmsr = EXYNOS_MBOX_INTMSR1,
	.pclk_optional = true,
};

/*
 * The mailbox to gs101's Google Security Anchor (GSA): one channel, a request
 * and its reply in the shared registers. The GSA side clocks it.
 */
static const struct exynos_mbox_driver_data exynos_gs101_gsa_mbox_data = {
	.intgr = EXYNOS_MBOX_INTGR1,
	.intgr_shift = 0,
	.intmr = EXYNOS_MBOX_INTMR0,
	.intmr_mask = GENMASK(15, 0),
	.num_chans = 1,
	.mode = EXYNOS_MBOX_MESSAGE,
	.intcr = EXYNOS_MBOX_INTCR0,
	.intmsr = EXYNOS_MBOX_INTMSR0,
	.pclk_optional = true,
};

static int exynos_mbox_send_data(struct mbox_chan *chan, void *data)
{
	struct device *dev = chan->mbox->dev;
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(dev);
	struct exynos_mbox_msg *msg = data;

	if (msg->chan_id >= exynos_mbox->mbox->num_chans) {
		dev_err(dev, "Invalid channel ID %d\n", msg->chan_id);
		return -EINVAL;
	}

	if (msg->chan_type != EXYNOS_MBOX_CHAN_TYPE_DOORBELL) {
		dev_err(dev, "Unsupported channel type [%d]\n", msg->chan_type);
		return -EINVAL;
	}

	/* Ring the doorbell */
	writel(BIT(msg->chan_id) << exynos_mbox->data->intgr_shift,
	       exynos_mbox->regs + exynos_mbox->data->intgr);

	return 0;
}

static const struct mbox_chan_ops exynos_mbox_chan_ops = {
	.send_data = exynos_mbox_send_data,
};

static unsigned int exynos_mbox_chan_index(struct mbox_chan *chan)
{
	return chan - chan->mbox->chans;
}

static int exynos_mbox_doorbell_send(struct mbox_chan *chan, void *data)
{
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(chan->mbox->dev);
	const struct exynos_mbox_driver_data *d = exynos_mbox->data;

	writel(BIT(exynos_mbox_chan_index(chan)) << d->intgr_shift,
	       exynos_mbox->regs + d->intgr);

	return 0;
}

static bool exynos_mbox_doorbell_last_tx_done(struct mbox_chan *chan)
{
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(chan->mbox->dev);

	return !(readl(exynos_mbox->regs + exynos_mbox->data->intsr_remote) &
		 BIT(exynos_mbox_chan_index(chan)));
}

static void exynos_mbox_doorbell_mask(struct mbox_chan *chan, bool mask)
{
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(chan->mbox->dev);
	void __iomem *intmr = exynos_mbox->regs + exynos_mbox->data->intmr;
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&exynos_mbox->lock, flags);
	val = readl(intmr);
	if (mask)
		val |= BIT(exynos_mbox_chan_index(chan));
	else
		val &= ~BIT(exynos_mbox_chan_index(chan));
	writel(val, intmr);
	spin_unlock_irqrestore(&exynos_mbox->lock, flags);
}

static int exynos_mbox_doorbell_startup(struct mbox_chan *chan)
{
	exynos_mbox_doorbell_mask(chan, false);

	return 0;
}

static void exynos_mbox_doorbell_shutdown(struct mbox_chan *chan)
{
	exynos_mbox_doorbell_mask(chan, true);
}

static const struct mbox_chan_ops exynos_mbox_doorbell_ops = {
	.send_data = exynos_mbox_doorbell_send,
	.startup = exynos_mbox_doorbell_startup,
	.shutdown = exynos_mbox_doorbell_shutdown,
	.last_tx_done = exynos_mbox_doorbell_last_tx_done,
};

static int exynos_mbox_message_send(struct mbox_chan *chan, void *data)
{
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(chan->mbox->dev);
	const struct exynos_mbox_data_msg *msg = data;
	unsigned int i;

	if (!msg || msg->count > EXYNOS_MBOX_MSG_WORDS)
		return -EINVAL;

	for (i = 0; i < msg->count; i++)
		writel(msg->words[i], exynos_mbox->regs + EXYNOS_MBOX_SR(i));

	/* Drop a stale reply, so that only this request's can complete. */
	writel(BIT(exynos_mbox_chan_index(chan)),
	       exynos_mbox->regs + exynos_mbox->data->intcr);

	return exynos_mbox_doorbell_send(chan, NULL);
}

static const struct mbox_chan_ops exynos_mbox_message_ops = {
	.send_data = exynos_mbox_message_send,
	.startup = exynos_mbox_doorbell_startup,
	.shutdown = exynos_mbox_doorbell_shutdown,
};

static irqreturn_t exynos_mbox_doorbell_irq(int irq, void *dev_id)
{
	struct exynos_mbox *exynos_mbox = dev_id;
	const struct exynos_mbox_driver_data *d = exynos_mbox->data;
	void *msg = NULL;
	unsigned long status;
	unsigned int i;

	status = readl(exynos_mbox->regs + d->intmsr) & d->intmr_mask;
	if (!status)
		return IRQ_NONE;

	if (d->mode == EXYNOS_MBOX_MESSAGE) {
		for (i = 0; i < EXYNOS_MBOX_MSG_WORDS; i++)
			exynos_mbox->rx[i] = readl(exynos_mbox->regs +
						   EXYNOS_MBOX_SR(i));
		msg = exynos_mbox->rx;
	}

	writel(status, exynos_mbox->regs + d->intcr);

	for_each_set_bit(i, &status, exynos_mbox->mbox->num_chans)
		mbox_chan_received_data(&exynos_mbox->mbox->chans[i], msg);

	return IRQ_HANDLED;
}

static struct mbox_chan *exynos_mbox_of_xlate(struct mbox_controller *mbox,
					      const struct of_phandle_args *sp)
{
	int i;

	if (sp->args_count != 0)
		return ERR_PTR(-EINVAL);

	/*
	 * Return the first available channel. When we don't pass the
	 * channel ID from device tree, each channel populated by the driver is
	 * just a software construct or a virtual channel. We use 'void *data'
	 * in send_data() to pass the channel identifiers.
	 */
	for (i = 0; i < mbox->num_chans; i++)
		if (mbox->chans[i].cl == NULL)
			return &mbox->chans[i];
	return ERR_PTR(-EINVAL);
}

static const struct of_device_id exynos_mbox_match[] = {
	{
		.compatible = "google,gs201-aoc-mbox",
		.data = &exynos_gs201_aoc_mbox_data
	},
	{
		.compatible = "google,gs101-aoc-mbox",
		.data = &exynos_gs101_aoc_mbox_data
	},
	{
		.compatible = "google,gs101-gsa-mbox",
		.data = &exynos_gs101_gsa_mbox_data
	},
	{
		.compatible = "google,gs101-mbox",
		.data = &exynos_gs101_mbox_data
	},
	{
		.compatible = "samsung,exynos850-mbox",
		.data = &exynos850_mbox_data
	},
	{},
};
MODULE_DEVICE_TABLE(of, exynos_mbox_match);

static int exynos_mbox_probe(struct platform_device *pdev)
{
	const struct exynos_mbox_driver_data *data;
	struct device *dev = &pdev->dev;
	struct exynos_mbox *exynos_mbox;
	struct mbox_controller *mbox;
	struct mbox_chan *chans;
	struct clk *pclk;

	data = device_get_match_data(&pdev->dev);
	if (!data)
		return -ENODEV;

	exynos_mbox = devm_kzalloc(dev, sizeof(*exynos_mbox), GFP_KERNEL);
	if (!exynos_mbox)
		return -ENOMEM;

	mbox = devm_kzalloc(dev, sizeof(*mbox), GFP_KERNEL);
	if (!mbox)
		return -ENOMEM;

	chans = devm_kcalloc(dev, data->num_chans, sizeof(*chans), GFP_KERNEL);
	if (!chans)
		return -ENOMEM;

	exynos_mbox->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(exynos_mbox->regs))
		return PTR_ERR(exynos_mbox->regs);

	if (data->pclk_optional)
		pclk = devm_clk_get_optional_enabled(dev, "pclk");
	else
		pclk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(pclk))
		return dev_err_probe(dev, PTR_ERR(pclk),
				     "Failed to enable clock.\n");

	exynos_mbox->data = data;
	spin_lock_init(&exynos_mbox->lock);
	mbox->num_chans = data->num_chans;
	mbox->chans = chans;
	mbox->dev = dev;

	exynos_mbox->mbox = mbox;

	platform_set_drvdata(pdev, exynos_mbox);

	/* Mask out all interrupts; doorbell channels unmask theirs. */
	writel(data->intmr_mask, exynos_mbox->regs + data->intmr);

	if (data->mode != EXYNOS_MBOX_VIRTUAL) {
		int irq, ret;

		if (data->mode == EXYNOS_MBOX_DOORBELL) {
			/* Taken doorbells clear the remote's status bit. */
			mbox->ops = &exynos_mbox_doorbell_ops;
			mbox->txdone_poll = true;
			mbox->txpoll_period = 1;
		} else {
			/* One channel, which the client asks for by phandle. */
			mbox->ops = &exynos_mbox_message_ops;
			mbox->of_xlate = exynos_mbox_of_xlate;
		}

		irq = platform_get_irq(pdev, 0);
		if (irq < 0)
			return irq;

		ret = devm_request_irq(dev, irq, exynos_mbox_doorbell_irq, 0,
				       dev_name(dev), exynos_mbox);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to request IRQ\n");
	} else {
		mbox->ops = &exynos_mbox_chan_ops;
		mbox->of_xlate = exynos_mbox_of_xlate;
	}

	return devm_mbox_controller_register(dev, mbox);
}

static struct platform_driver exynos_mbox_driver = {
	.probe	= exynos_mbox_probe,
	.driver	= {
		.name = "exynos-acpm-mbox",
		.of_match_table	= exynos_mbox_match,
	},
};
module_platform_driver(exynos_mbox_driver);

MODULE_AUTHOR("Tudor Ambarus <tudor.ambarus@linaro.org>");
MODULE_DESCRIPTION("Samsung Exynos mailbox driver");
MODULE_LICENSE("GPL");

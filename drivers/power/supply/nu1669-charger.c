// SPDX-License-Identifier: GPL-2.0-only
/*
 * Nuvolta NU1669 wireless power receiver and transmitter.
 *
 * The NU1669 runs its own firmware: once a transmitter powers it, it
 * negotiates with the pad (BPP or EPP) and feeds its output to the PMIC
 * charger, which takes it as an input. The host owns the two control lines,
 * keeps the receiver enabled and reports the input as a wireless power
 * supply: present while the power-good line is high, with the output voltage
 * and current the firmware measures.
 *
 * Where the board supplies its coil, the chip also transmits power to
 * another device. The host cuts the receiver input, switches the supply on,
 * enables the transmitter and lets it ping; the firmware finds a receiver
 * and runs the transfer, and raises an event for each step and fault.
 *
 * The firmware mirrors its state in an SRAM window at 0x2100; the host reads
 * it directly and writes it through a command mailbox. The register layout
 * follows OnePlus' downstream driver.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kstrtox.h>
#include <linux/lockdep.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define NU1669_CHIP_ID			0x1669

/* Command mailbox: the length, the data, then the window offset to write */
#define NU1669_REG_MBOX_LEN		0x0000
#define NU1669_REG_MBOX_DATA		0x0001
#define NU1669_MBOX_MAX			15
#define NU1669_REG_MBOX_OFFSET		0x0060
#define NU1669_REG_SP_CTRL0		0x0090
#define NU1669_SP_CTRL0_NO_STANDBY	0x80

/* SRAM window, 16-bit addresses, little-endian fields */
#define NU1669_REG_CHIP_ID		0x2100
#define NU1669_REG_FW_VER		0x2104
#define NU1669_REG_RPP_TYPE		0x2111
#define NU1669_REG_TX_POWER_CAP		0x2112
#define NU1669_REG_INT_FLAG		0x2120
#define NU1669_REG_MBOX_BUSY		0x212c
#define NU1669_REG_VOUT			0x2134
#define NU1669_REG_IOUT			0x2136
#define NU1669_REG_TJ			0x213e
#define NU1669_REG_LAST			0x21cf

/* Window offsets that the mailbox writes */
#define NU1669_OFF_CMD			0x16
#define NU1669_OFF_INT_CLEAR		0x28

#define NU1669_CMD_TX_ENABLE		BIT(0)
#define NU1669_CMD_TX_PING		BIT(1)

/* Transmitter events; each stays set until the host clears it. */
#define NU1669_TX_VRECT_OVP		BIT(1)
#define NU1669_TX_TRANSFER		BIT(21)
#define NU1669_TX_PING			BIT(22)
#define NU1669_TX_READY			BIT(23)
#define NU1669_TX_RX_AC			BIT(24)	/* another transmitter's field */
#define NU1669_TX_OCP			BIT(25)
#define NU1669_TX_OVP			BIT(26)
#define NU1669_TX_LVP			BIT(27)
#define NU1669_TX_FOD			BIT(28)
#define NU1669_TX_OTP			BIT(29)
#define NU1669_TX_CEP_TIMEOUT		BIT(30)	/* the receiver went quiet or left */
#define NU1669_TX_EPT			BIT(31)	/* the receiver ended the transfer */
#define NU1669_TX_FAULTS		(NU1669_TX_VRECT_OVP | NU1669_TX_RX_AC | \
					 NU1669_TX_OCP | NU1669_TX_OVP | NU1669_TX_LVP | \
					 NU1669_TX_FOD | NU1669_TX_OTP)

/* The coil supply as OnePlus' driver sets it, and the firmware's start */
#define NU1669_TX_SUPPLY_UV		7000000
#define NU1669_TX_READY_US		(2 * USEC_PER_SEC)
#define NU1669_TX_POLL			HZ
/* Chip temperature to stop at, below the chip's own limit */
#define NU1669_TX_TJ_MAX		75
#define NU1669_TX_IDLE_TIMEOUT		90
#define NU1669_TX_IDLE_TIMEOUT_MAX	3600

#define NU1669_RPP_BPP			0x04
#define NU1669_RPP_EPP			0x31

enum nu1669_tx_state {
	NU1669_TX_OFF,
	NU1669_TX_PINGING,
	NU1669_TX_TRANSFERRING,
};

static const char * const nu1669_tx_states[] = {
	[NU1669_TX_OFF] = "off",
	[NU1669_TX_PINGING] = "ping",
	[NU1669_TX_TRANSFERRING] = "transfer",
};

enum nu1669_tx_stop {
	NU1669_TX_STOP_NONE,
	NU1669_TX_STOP_USER,
	NU1669_TX_STOP_IDLE,
	NU1669_TX_STOP_RECEIVER,
	NU1669_TX_STOP_SUPPLY,
	NU1669_TX_STOP_THERMAL,
	NU1669_TX_STOP_FAULT,
};

static const char * const nu1669_tx_stops[] = {
	[NU1669_TX_STOP_NONE] = "none",
	[NU1669_TX_STOP_USER] = "user",
	[NU1669_TX_STOP_IDLE] = "idle",
	[NU1669_TX_STOP_RECEIVER] = "receiver",
	[NU1669_TX_STOP_SUPPLY] = "supply",
	[NU1669_TX_STOP_THERMAL] = "thermal",
	[NU1669_TX_STOP_FAULT] = "fault",
};

struct nu1669 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *pg_gpio;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *force_pd_gpio;
	struct power_supply *psy;

	/* The transmitter, where the board supplies the coil */
	struct regulator *tx_supply;
	struct notifier_block tx_nb;
	struct delayed_work tx_poll;
	struct work_struct tx_lost;
	int irq;
	/* Serialises the transmitter state and the command mailbox. */
	struct mutex tx_lock;
	enum nu1669_tx_state tx_state;
	enum nu1669_tx_stop tx_stop;
	bool tx_irq;
	bool tx_gone;
	/* Counts transmitter starts; a supply event belongs to one of them. */
	unsigned int tx_session;
	unsigned int tx_lost_session;
	unsigned long tx_idle_since;
	unsigned int tx_idle_timeout;	/* s, 0 for none */
	unsigned int tx_power;		/* uW */
};

static const struct regmap_range nu1669_rd_ranges[] = {
	regmap_reg_range(NU1669_REG_CHIP_ID, NU1669_REG_LAST),
};

static const struct regmap_access_table nu1669_rd_table = {
	.yes_ranges = nu1669_rd_ranges,
	.n_yes_ranges = ARRAY_SIZE(nu1669_rd_ranges),
};

/* The mailbox, standby control and the mailbox busy flag only. */
static const struct regmap_range nu1669_wr_ranges[] = {
	regmap_reg_range(NU1669_REG_MBOX_LEN, NU1669_REG_MBOX_DATA + NU1669_MBOX_MAX - 1),
	regmap_reg_range(NU1669_REG_MBOX_OFFSET, NU1669_REG_MBOX_OFFSET),
	regmap_reg_range(NU1669_REG_SP_CTRL0, NU1669_REG_SP_CTRL0),
	regmap_reg_range(NU1669_REG_MBOX_BUSY, NU1669_REG_MBOX_BUSY),
};

static const struct regmap_access_table nu1669_wr_table = {
	.yes_ranges = nu1669_wr_ranges,
	.n_yes_ranges = ARRAY_SIZE(nu1669_wr_ranges),
};

static const struct regmap_config nu1669_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = NU1669_REG_LAST,
	.rd_table = &nu1669_rd_table,
	.wr_table = &nu1669_wr_table,
};

static bool nu1669_online(struct nu1669 *nu)
{
	return gpiod_get_value_cansleep(nu->pg_gpio) > 0;
}

static int nu1669_read_u16(struct nu1669 *nu, unsigned int reg, u16 *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(nu->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = get_unaligned_le16(buf);

	return 0;
}

static int nu1669_read_u32(struct nu1669 *nu, unsigned int reg, u32 *val)
{
	u8 buf[4];
	int ret;

	ret = regmap_bulk_read(nu->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = get_unaligned_le32(buf);

	return 0;
}

/* Write @len bytes at @offset of the window. */
static int nu1669_mbox_write(struct nu1669 *nu, u8 offset, const void *buf, u8 len)
{
	unsigned int busy;
	int ret;

	lockdep_assert_held(&nu->tx_lock);

	ret = regmap_read_poll_timeout(nu->regmap, NU1669_REG_MBOX_BUSY, busy,
				       !busy, 1000, 30000);
	if (ret)
		return ret;

	ret = regmap_write(nu->regmap, NU1669_REG_MBOX_BUSY, 1);
	if (!ret)
		ret = regmap_write(nu->regmap, NU1669_REG_MBOX_LEN, len);
	if (!ret)
		ret = regmap_bulk_write(nu->regmap, NU1669_REG_MBOX_DATA, buf, len);
	if (!ret)
		ret = regmap_write(nu->regmap, NU1669_REG_MBOX_OFFSET, offset);

	return ret;
}

static int nu1669_tx_cmd(struct nu1669 *nu, u8 cmd)
{
	return nu1669_mbox_write(nu, NU1669_OFF_CMD, &cmd, sizeof(cmd));
}

static int nu1669_clear_events(struct nu1669 *nu, u32 events)
{
	__le32 val = cpu_to_le32(events);

	return nu1669_mbox_write(nu, NU1669_OFF_INT_CLEAR, &val, sizeof(val));
}

/* Stop the transmitter, then its supply, then release the receiver input. */
static void nu1669_tx_stop(struct nu1669 *nu, enum nu1669_tx_stop why)
{
	lockdep_assert_held(&nu->tx_lock);

	if (nu->tx_state == NU1669_TX_OFF)
		return;

	if (nu->tx_irq) {
		disable_irq_nosync(nu->irq);
		nu->tx_irq = false;
	}
	nu1669_tx_cmd(nu, 0);
	regulator_disable(nu->tx_supply);
	msleep(100);
	gpiod_set_value_cansleep(nu->force_pd_gpio, 0);

	nu->tx_state = NU1669_TX_OFF;
	nu->tx_stop = why;
	nu->tx_power = 0;
	cancel_delayed_work(&nu->tx_poll);
	pm_relax(nu->dev);

	dev_info(nu->dev, "transmitter off: %s\n", nu1669_tx_stops[why]);
	power_supply_changed(nu->psy);
}

static int nu1669_tx_start(struct nu1669 *nu)
{
	u32 events = 0;
	u16 chip_id;
	int ret, err;

	lockdep_assert_held(&nu->tx_lock);

	if (nu->tx_gone)
		return -ENODEV;
	if (nu->tx_state != NU1669_TX_OFF)
		return 0;
	/* The phone lies on a pad itself. */
	if (nu1669_online(nu))
		return -EBUSY;

	nu->tx_session++;
	pm_stay_awake(nu->dev);

	/* Cut the receiver input before the coil is driven. */
	gpiod_set_value_cansleep(nu->force_pd_gpio, 1);
	msleep(20);

	ret = regulator_set_voltage(nu->tx_supply, NU1669_TX_SUPPLY_UV,
				    NU1669_TX_SUPPLY_UV);
	if (!ret)
		ret = regulator_enable(nu->tx_supply);
	if (ret) {
		gpiod_set_value_cansleep(nu->force_pd_gpio, 0);
		pm_relax(nu->dev);
		return ret;
	}
	nu->tx_state = NU1669_TX_PINGING;
	msleep(500);

	ret = regmap_write(nu->regmap, NU1669_REG_SP_CTRL0, NU1669_SP_CTRL0_NO_STANDBY);
	fsleep(10 * USEC_PER_MSEC);
	if (!ret)
		ret = nu1669_read_u16(nu, NU1669_REG_CHIP_ID, &chip_id);
	if (!ret && chip_id != NU1669_CHIP_ID)
		ret = -ENODEV;
	if (!ret)
		ret = nu1669_tx_cmd(nu, NU1669_CMD_TX_ENABLE);
	if (!ret)
		ret = read_poll_timeout(nu1669_read_u32, err,
					!err && (events & NU1669_TX_READY),
					20 * USEC_PER_MSEC, NU1669_TX_READY_US, false,
					nu, NU1669_REG_INT_FLAG, &events);
	if (!ret)
		ret = nu1669_clear_events(nu, events);
	if (!ret && (events & NU1669_TX_FAULTS))
		ret = -EIO;
	if (!ret)
		ret = nu1669_tx_cmd(nu, NU1669_CMD_TX_ENABLE | NU1669_CMD_TX_PING);
	if (ret) {
		dev_err(nu->dev, "failed to start the transmitter: %d, events %#010x\n",
			ret, events);
		nu1669_tx_stop(nu, NU1669_TX_STOP_FAULT);
		return ret;
	}

	nu->tx_stop = NU1669_TX_STOP_NONE;
	nu->tx_idle_since = jiffies;
	if (nu->irq > 0) {
		enable_irq(nu->irq);
		nu->tx_irq = true;
	}
	schedule_delayed_work(&nu->tx_poll, NU1669_TX_POLL);

	dev_info(nu->dev, "transmitter on\n");
	power_supply_changed(nu->psy);

	return 0;
}

/* Called while the transmitter runs. */
static void nu1669_tx_events(struct nu1669 *nu)
{
	enum nu1669_tx_state state = nu->tx_state;
	u32 events;

	lockdep_assert_held(&nu->tx_lock);

	if (nu1669_read_u32(nu, NU1669_REG_INT_FLAG, &events) || !events)
		return;
	nu1669_clear_events(nu, events);

	if (events & NU1669_TX_FAULTS) {
		dev_warn(nu->dev, "transmitter fault: events %#010x\n", events);
		nu1669_tx_stop(nu, NU1669_TX_STOP_FAULT);
		return;
	}
	if (events & NU1669_TX_EPT) {
		nu1669_tx_stop(nu, NU1669_TX_STOP_RECEIVER);
		return;
	}

	/*
	 * A receiver that leaves goes quiet and the transmitter pings again;
	 * one that comes is pinged first and then powered. A receiver can also
	 * go quiet for a moment and carry on, so a transfer read together with
	 * a timeout is still a transfer.
	 */
	if (events & NU1669_TX_TRANSFER)
		state = NU1669_TX_TRANSFERRING;
	else if (events & (NU1669_TX_CEP_TIMEOUT | NU1669_TX_PING))
		state = NU1669_TX_PINGING;

	if (state == nu->tx_state)
		return;

	if (state == NU1669_TX_PINGING)
		nu->tx_idle_since = jiffies;
	nu->tx_state = state;
	dev_dbg(nu->dev, "transmitter: %s\n", nu1669_tx_states[state]);
	power_supply_changed(nu->psy);
}

static irqreturn_t nu1669_event_irq(int irq, void *data)
{
	struct nu1669 *nu = data;

	guard(mutex)(&nu->tx_lock);
	if (nu->tx_state != NU1669_TX_OFF)
		nu1669_tx_events(nu);

	return IRQ_HANDLED;
}

static void nu1669_tx_poll(struct work_struct *work)
{
	struct nu1669 *nu = container_of(to_delayed_work(work), struct nu1669, tx_poll);
	u16 vout, iout, tj;

	guard(mutex)(&nu->tx_lock);
	if (nu->tx_state == NU1669_TX_OFF)
		return;

	/* Catches an event whose interrupt went missing as well. */
	nu1669_tx_events(nu);
	if (nu->tx_state == NU1669_TX_OFF)
		return;

	if (!nu1669_read_u16(nu, NU1669_REG_TJ, &tj) && tj >= NU1669_TX_TJ_MAX) {
		dev_warn(nu->dev, "transmitter at %u degC\n", tj);
		nu1669_tx_stop(nu, NU1669_TX_STOP_THERMAL);
		return;
	}

	if (nu->tx_state == NU1669_TX_PINGING && nu->tx_idle_timeout &&
	    time_after(jiffies, nu->tx_idle_since + nu->tx_idle_timeout * HZ)) {
		nu1669_tx_stop(nu, NU1669_TX_STOP_IDLE);
		return;
	}

	/* What the coil driver takes from its supply, in mV and mA */
	if (!nu1669_read_u16(nu, NU1669_REG_VOUT, &vout) &&
	    !nu1669_read_u16(nu, NU1669_REG_IOUT, &iout))
		nu->tx_power = (u32)vout * iout;

	schedule_delayed_work(&nu->tx_poll, NU1669_TX_POLL);
}

static void nu1669_tx_lost(struct work_struct *work)
{
	struct nu1669 *nu = container_of(work, struct nu1669, tx_lost);

	guard(mutex)(&nu->tx_lock);
	if (READ_ONCE(nu->tx_lost_session) == nu->tx_session)
		nu1669_tx_stop(nu, NU1669_TX_STOP_SUPPLY);
}

/* The supply stopped for a USB source, OTG, the battery or its firmware. */
static int nu1669_tx_supply_event(struct notifier_block *nb, unsigned long event,
				  void *data)
{
	struct nu1669 *nu = container_of(nb, struct nu1669, tx_nb);

	if (event & (REGULATOR_EVENT_FORCE_DISABLE | REGULATOR_EVENT_FAIL)) {
		WRITE_ONCE(nu->tx_lost_session, READ_ONCE(nu->tx_session));
		schedule_work(&nu->tx_lost);
	}

	return NOTIFY_OK;
}

static struct nu1669 *nu1669_from_dev(struct device *dev)
{
	return power_supply_get_drvdata(to_power_supply(dev));
}

static ssize_t tx_enable_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct nu1669 *nu = nu1669_from_dev(dev);

	guard(mutex)(&nu->tx_lock);
	return sysfs_emit(buf, "%d\n", nu->tx_state != NU1669_TX_OFF);
}

static ssize_t tx_enable_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct nu1669 *nu = nu1669_from_dev(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	scoped_guard(mutex, &nu->tx_lock) {
		if (enable)
			ret = nu1669_tx_start(nu);
		else
			nu1669_tx_stop(nu, NU1669_TX_STOP_USER);
	}

	return ret ?: count;
}
static DEVICE_ATTR_RW(tx_enable);

static ssize_t tx_state_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct nu1669 *nu = nu1669_from_dev(dev);

	guard(mutex)(&nu->tx_lock);
	return sysfs_emit(buf, "%s\n", nu1669_tx_states[nu->tx_state]);
}
static DEVICE_ATTR_RO(tx_state);

static ssize_t tx_stop_reason_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct nu1669 *nu = nu1669_from_dev(dev);

	guard(mutex)(&nu->tx_lock);
	return sysfs_emit(buf, "%s\n", nu1669_tx_stops[nu->tx_stop]);
}
static DEVICE_ATTR_RO(tx_stop_reason);

static ssize_t tx_idle_timeout_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	struct nu1669 *nu = nu1669_from_dev(dev);

	guard(mutex)(&nu->tx_lock);
	return sysfs_emit(buf, "%u\n", nu->tx_idle_timeout);
}

static ssize_t tx_idle_timeout_store(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct nu1669 *nu = nu1669_from_dev(dev);
	unsigned int timeout;
	int ret;

	ret = kstrtouint(buf, 0, &timeout);
	if (ret)
		return ret;
	if (timeout > NU1669_TX_IDLE_TIMEOUT_MAX)
		return -EINVAL;

	guard(mutex)(&nu->tx_lock);
	nu->tx_idle_timeout = timeout;

	return count;
}
static DEVICE_ATTR_RW(tx_idle_timeout);

static ssize_t tx_power_now_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct nu1669 *nu = nu1669_from_dev(dev);

	guard(mutex)(&nu->tx_lock);
	return sysfs_emit(buf, "%u\n", nu->tx_power);
}
static DEVICE_ATTR_RO(tx_power_now);

static struct attribute *nu1669_tx_attrs[] = {
	&dev_attr_tx_enable.attr,
	&dev_attr_tx_state.attr,
	&dev_attr_tx_stop_reason.attr,
	&dev_attr_tx_idle_timeout.attr,
	&dev_attr_tx_power_now.attr,
	NULL
};

static umode_t nu1669_tx_attr_visible(struct kobject *kobj, struct attribute *attr,
				      int n)
{
	struct nu1669 *nu = nu1669_from_dev(kobj_to_dev(kobj));

	return nu->tx_supply ? attr->mode : 0;
}

static const struct attribute_group nu1669_tx_group = {
	.attrs = nu1669_tx_attrs,
	.is_visible = nu1669_tx_attr_visible,
};

static const struct attribute_group *nu1669_groups[] = {
	&nu1669_tx_group,
	NULL
};

static int nu1669_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct nu1669 *nu = power_supply_get_drvdata(psy);
	bool online;
	u16 raw;
	int ret;

	/* While the phone transmits, its coil is no input. */
	online = READ_ONCE(nu->tx_state) == NU1669_TX_OFF && nu1669_online(nu);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* The chip is powered by the pad only. */
		if (!online) {
			val->intval = 0;
			return 0;
		}
		ret = nu1669_read_u16(nu, psp == POWER_SUPPLY_PROP_VOLTAGE_NOW ?
				      NU1669_REG_VOUT : NU1669_REG_IOUT, &raw);
		if (ret)
			return ret;
		/* mV and mA */
		val->intval = raw * 1000;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property nu1669_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static const struct power_supply_desc nu1669_psy_desc = {
	.name = "nu1669-wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = nu1669_props,
	.num_properties = ARRAY_SIZE(nu1669_props),
	.get_property = nu1669_get_property,
};

static void nu1669_log_link(struct nu1669 *nu)
{
	u16 chip_id;
	unsigned int fw, rpp, cap;
	const char *mode;

	if (nu1669_read_u16(nu, NU1669_REG_CHIP_ID, &chip_id) ||
	    regmap_read(nu->regmap, NU1669_REG_FW_VER, &fw) ||
	    regmap_read(nu->regmap, NU1669_REG_RPP_TYPE, &rpp) ||
	    regmap_read(nu->regmap, NU1669_REG_TX_POWER_CAP, &cap))
		return;

	if (chip_id != NU1669_CHIP_ID) {
		dev_warn(nu->dev, "unexpected chip id %#06x\n", chip_id);
		return;
	}

	mode = rpp == NU1669_RPP_EPP ? "EPP" :
	       rpp == NU1669_RPP_BPP ? "BPP" : "unknown";

	/* In half watts; a pad that does not state its power leaves 0. */
	if (cap)
		dev_info(nu->dev, "on a %s pad, %u.%u W, firmware %#04x\n",
			 mode, cap / 2, cap % 2 ? 5 : 0, fw);
	else
		dev_info(nu->dev, "on a %s pad, firmware %#04x\n", mode, fw);
}

static irqreturn_t nu1669_pg_irq(int irq, void *data)
{
	struct nu1669 *nu = data;

	if (nu1669_online(nu))
		nu1669_log_link(nu);

	power_supply_changed(nu->psy);

	return IRQ_HANDLED;
}

static void nu1669_tx_release(void *data)
{
	struct nu1669 *nu = data;

	/* The attributes stay until the supply goes, after this. */
	scoped_guard(mutex, &nu->tx_lock) {
		nu1669_tx_stop(nu, NU1669_TX_STOP_USER);
		nu->tx_gone = true;
	}
	cancel_delayed_work_sync(&nu->tx_poll);
	cancel_work_sync(&nu->tx_lost);
}

/* Before the power supply, whose attributes start the transmitter. */
static int nu1669_tx_init(struct nu1669 *nu, int irq)
{
	struct device *dev = nu->dev;
	int ret;

	nu->tx_idle_timeout = NU1669_TX_IDLE_TIMEOUT;
	INIT_DELAYED_WORK(&nu->tx_poll, nu1669_tx_poll);
	INIT_WORK(&nu->tx_lost, nu1669_tx_lost);

	/* The system stays up while the phone transmits. */
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	/* Optional: the poll reads the events too, once a second. */
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL, nu1669_event_irq,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						"nu1669-event", nu);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request the event interrupt\n");
		nu->irq = irq;
	}

	return 0;
}

/*
 * After the power supply: the transmitter stops before the supply goes, and
 * no supply event comes after that.
 */
static int nu1669_tx_register(struct nu1669 *nu)
{
	int ret;

	ret = devm_add_action_or_reset(nu->dev, nu1669_tx_release, nu);
	if (ret)
		return ret;

	nu->tx_nb.notifier_call = nu1669_tx_supply_event;
	return devm_regulator_register_notifier(nu->tx_supply, &nu->tx_nb);
}

static int nu1669_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct nu1669 *nu;
	int irq, ret;

	nu = devm_kzalloc(dev, sizeof(*nu), GFP_KERNEL);
	if (!nu)
		return -ENOMEM;

	nu->dev = dev;
	i2c_set_clientdata(client, nu);

	ret = devm_mutex_init(dev, &nu->tx_lock);
	if (ret)
		return ret;

	nu->regmap = devm_regmap_init_i2c(client, &nu1669_regmap_config);
	if (IS_ERR(nu->regmap))
		return dev_err_probe(dev, PTR_ERR(nu->regmap),
				     "failed to init regmap\n");

	nu->pg_gpio = devm_gpiod_get(dev, "pg", GPIOD_IN);
	if (IS_ERR(nu->pg_gpio))
		return dev_err_probe(dev, PTR_ERR(nu->pg_gpio),
				     "failed to get the power-good GPIO\n");

	/* Receive: the receiver enabled, the input not forced off. */
	nu->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(nu->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(nu->enable_gpio),
				     "failed to get the enable GPIO\n");

	nu->force_pd_gpio = devm_gpiod_get_optional(dev, "force-pd",
						    GPIOD_OUT_LOW);
	if (IS_ERR(nu->force_pd_gpio))
		return dev_err_probe(dev, PTR_ERR(nu->force_pd_gpio),
				     "failed to get the force power-down GPIO\n");

	/* Transmitting needs the line that cuts the receiver input. */
	if (nu->force_pd_gpio) {
		nu->tx_supply = devm_regulator_get_optional(dev, "tx");
		if (IS_ERR(nu->tx_supply)) {
			if (PTR_ERR(nu->tx_supply) != -ENODEV)
				return dev_err_probe(dev, PTR_ERR(nu->tx_supply),
						     "failed to get the transmitter supply\n");
			nu->tx_supply = NULL;
		}
	}

	if (nu->tx_supply) {
		ret = nu1669_tx_init(nu, client->irq);
		if (ret)
			return ret;
	}

	psy_cfg.drv_data = nu;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.attr_grp = nu1669_groups;
	nu->psy = devm_power_supply_register(dev, &nu1669_psy_desc, &psy_cfg);
	if (IS_ERR(nu->psy))
		return dev_err_probe(dev, PTR_ERR(nu->psy),
				     "failed to register the power supply\n");

	if (nu->tx_supply) {
		ret = nu1669_tx_register(nu);
		if (ret)
			return ret;
	}

	irq = gpiod_to_irq(nu->pg_gpio);
	if (irq < 0)
		return dev_err_probe(dev, irq, "no interrupt for power-good\n");

	ret = devm_request_threaded_irq(dev, irq, NULL, nu1669_pg_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"nu1669-pg", nu);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to request the power-good interrupt\n");

	if (nu1669_online(nu))
		nu1669_log_link(nu);

	return 0;
}

/* Nothing would watch the transmitter while the system sleeps. */
static int nu1669_suspend(struct device *dev)
{
	struct nu1669 *nu = dev_get_drvdata(dev);

	if (READ_ONCE(nu->tx_state) != NU1669_TX_OFF)
		return -EBUSY;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(nu1669_pm_ops, nu1669_suspend, NULL);

/* Nothing in the chip or its supply stops the transmitter: stop it. */
static void nu1669_shutdown(struct i2c_client *client)
{
	struct nu1669 *nu = i2c_get_clientdata(client);

	if (!nu->tx_supply)
		return;

	guard(mutex)(&nu->tx_lock);
	nu1669_tx_stop(nu, NU1669_TX_STOP_USER);
	nu->tx_gone = true;
}

static const struct of_device_id nu1669_of_match[] = {
	{ .compatible = "nuvolta,nu1669" },
	{ }
};
MODULE_DEVICE_TABLE(of, nu1669_of_match);

static struct i2c_driver nu1669_driver = {
	.driver = {
		.name = "nu1669-charger",
		.of_match_table = nu1669_of_match,
		.pm = pm_sleep_ptr(&nu1669_pm_ops),
	},
	.probe = nu1669_probe,
	.shutdown = nu1669_shutdown,
};
module_i2c_driver(nu1669_driver);

MODULE_DESCRIPTION("Nuvolta NU1669 wireless power receiver and transmitter");
MODULE_LICENSE("GPL");

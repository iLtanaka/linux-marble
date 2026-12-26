// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022, Linaro Ltd
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c-of-prober.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/overflow.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/reboot.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/spinlock.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/thermal.h>
#include <linux/units.h>

#define BATTMGR_CHEMISTRY_LEN	4
#define BATTMGR_STRING_LEN	128

enum qcom_battmgr_variant {
	QCOM_BATTMGR_SC8280XP,
	QCOM_BATTMGR_SM8350,
	QCOM_BATTMGR_SM8550,
	QCOM_BATTMGR_X1E80100,
	ASUS_BATTMGR_AI2202,
	OPLUS_BATTMGR_KAANAPALI,
	OPLUS_BATTMGR_SM8350,
	OPLUS_BATTMGR_SM8550,
	OPLUS_BATTMGR_SM8750,
	XIAOMI_BATTMGR_SM8350,
	XIAOMI_BATTMGR_SM8475,
};

#define BATTMGR_BAT_STATUS		0x1

#define BATTMGR_REQUEST_NOTIFICATION	0x4

#define BATTMGR_NOTIFICATION		0x7
#define NOTIF_BAT_PROPERTY		0x30
#define NOTIF_USB_PROPERTY		0x32
#define NOTIF_WLS_PROPERTY		0x34
#define NOTIF_XM_STATUS			0x50
#define NOTIF_BAT_STATUS		0x80
#define NOTIF_BAT_INFO			0x81
#define NOTIF_BAT_CHARGING_STATE	0x83

#define BATTMGR_BAT_INFO		0x9

#define BATTMGR_BAT_DISCHARGE_TIME	0xc

#define BATTMGR_BAT_CHARGE_TIME		0xd

#define BATTMGR_BAT_PROPERTY_GET	0x30
#define BATTMGR_BAT_PROPERTY_SET	0x31
#define BATT_STATUS			0
#define BATT_HEALTH			1
#define BATT_PRESENT			2
#define BATT_CHG_TYPE			3
#define BATT_CAPACITY			4
#define BATT_SOH			5
#define BATT_VOLT_OCV			6
#define BATT_VOLT_NOW			7
#define BATT_VOLT_MAX			8
#define BATT_CURR_NOW			9
#define BATT_CHG_CTRL_LIM		10
#define BATT_CHG_CTRL_LIM_MAX		11
#define BATT_TEMP			12
#define BATT_TECHNOLOGY			13
#define BATT_CHG_COUNTER		14
#define BATT_CYCLE_COUNT		15
#define BATT_CHG_FULL_DESIGN		16
#define BATT_CHG_FULL			17
#define BATT_MODEL_NAME			18
#define BATT_TTF_AVG			19
#define BATT_TTE_AVG			20
#define BATT_RESISTANCE			21
#define BATT_POWER_NOW			22
#define BATT_POWER_AVG			23
#define BATT_CHG_CTRL_EN		24
#define BATT_CHG_CTRL_START_THR		25
#define BATT_CHG_CTRL_END_THR		26
/* The OnePlus SM8750 firmware numbers its own properties from slot 24. */
#define BATT_OPLUS_CHG_EN		24
#define BATT_OPLUS_SET_PDO		25
/*
 * The OnePlus Kaanapali firmware reports from slot 67 whether it keeps a
 * charge limit of BATTMGR_CHG_CTRL_LIMIT_EN; 25 and 26 are empty there.
 */
#define BATT_KAANAPALI_CHG_LIMIT_EN	67

#define BATTMGR_USB_PROPERTY_GET	0x32
#define BATTMGR_USB_PROPERTY_SET	0x33
#define USB_ONLINE			0
#define USB_VOLT_NOW			1
#define USB_VOLT_MAX			2
#define USB_CURR_NOW			3
#define USB_CURR_MAX			4
#define USB_INPUT_CURR_LIMIT		5
#define USB_TYPE			6
#define USB_ADAP_TYPE			7
#define USB_MOISTURE_DET_EN		8
#define USB_MOISTURE_DET_STS		9
#define USB_VBUS_COLLAPSE_STATUS	14
#define USB_OTG_AP_ENABLE		17
#define USB_CID_STATUS			21
#define USB_TYPEC_MODE			22
#define USB_OTG_VBUS_REGULATOR_ENABLE	24
#define USB_OTG_BOOST_CURRENT		64

#define BATTMGR_WLS_PROPERTY_GET	0x34
#define BATTMGR_WLS_PROPERTY_SET	0x35
#define WLS_ONLINE			0
#define WLS_VOLT_NOW			1
#define WLS_VOLT_MAX			2
#define WLS_CURR_NOW			3
#define WLS_CURR_MAX			4
#define WLS_TYPE			5
#define WLS_BOOST_EN			6

#define BATTMGR_CHG_CTRL_LIMIT_EN	0x48
#define CHARGE_CTRL_START_THR_MIN	50
#define CHARGE_CTRL_START_THR_MAX	95
#define CHARGE_CTRL_END_THR_MIN		55
#define CHARGE_CTRL_END_THR_MAX		100
#define CHARGE_CTRL_DELTA_SOC		5
#define HOST_CTRL_START_THR_MIN		5
#define HOST_CTRL_END_THR_MIN		10

#define PMIC_GLINK_OWNER_ASUS_OEM	0x800e
#define ASUS_OEM_WRITE_BUFFER		0x10001
#define ASUS_OEM_USBIN_SUSPEND_EN	4
#define ASUS_OEM_DATA_WORDS		16

#define BATTMGR_XM_PROPERTY_GET		0x50
#define BATTMGR_XM_PROPERTY_SET		0x51

#define XM_PROP_AUTHENTIC		3

/* Firmware value for "time to full/empty unknown" */
#define BATT_TIME_UNKNOWN		0xffff

/*
 * A held charge carries the system only while the source covers the load:
 * a game on a weak charger still drains the battery. Below the floor a hold
 * charges again, and it holds again once the level is this far above it,
 * so that a level moving around the floor does not make the charge flap.
 */
#define CHARGE_HOLD_FLOOR_MARGIN	5

/* How often the hold work sends a held or limited charge again; see there. */
#define CHARGE_LIMIT_RESEND		(5 * HZ)
/* The other limit it sends before a hold of 0. */
#define CHARGE_LIMIT_OTHER_UA		100000

static unsigned int charge_hold_floor = 15;
module_param(charge_hold_floor, uint, 0444);
MODULE_PARM_DESC(charge_hold_floor,
		 "Charge level in percent below which a held charge charges again");


#define NOTIF_OPLUS_OTG_ENABLE				0x50
#define NOTIF_OPLUS_OTG_DISABLE				0x51
#define NOTIF_OPLUS_CID_DETECT				0x53
#define NOTIF_OPLUS_TYPEC_STATE_CHANGE			0x55
#define NOTIF_OPLUS_PLUGIN_IRQ				0x57
#define NOTIF_OPLUS_APSD_DONE				0x58
#define NOTIF_OPLUS_UFCS_DISABLE_MOS			0x73
#define NOTIF_OPLUS_PD_SOURCECAP_DONE			0x79
#define NOTIF_OPLUS_POWER_ROLE_STATUS			0x7d

#define BATTMGR_OPLUS_PROPERTY_SET			0x300
#define BATTMGR_OPLUS_PROPERTY_GET			0x301
#define OPLUS_USB_INPUT_CURRENT_LIMIT			5
#define OPLUS_USB_TYPE					7
#define OPLUS_USB_VBUS_COLLAPSE_STATUS			9
#define OPLUS_USB_OTG_AP_ENABLE				12
#define OPLUS_USB_CID_STATUS				16
#define OPLUS_USB_OTG_VBUS_REGULATOR_ENABLE		19
#define OPLUS_USB_IN_STATUS				45
#define OPLUS_USB_OTG_BOOST_CURRENT			59
#define OPLUS_CHG_EN					70
#define OPLUS_SET_PDO					71

/*
 * Kaanapali: the boost converter for the wireless charging coil. The
 * firmware has no interlock and no timeout for it: it boosts until the host
 * stops it. The current limit is the one USB OTG sets.
 */
#define OPLUS_DC_BOOST_EN				114
#define OPLUS_DC_BOOST_VOLTAGE				117
#define OPLUS_DC_BOOST_CURRENT				120

/*
 * The battery the wireless boost may draw on: no cell below 3.5 V, as the
 * stock charger stops OTG near it, and no warmer than 45 degC, the upper
 * end of the battery's discharge-time charge range. Our choice; stock
 * transmits regardless of either.
 */
#define WLS_BOOST_MIN_CELL_MV			3500
#define WLS_BOOST_MAX_DECIDEGC			450

#define WLS_BOOST_MIN_UV				5000000
#define WLS_BOOST_STEP_UV				50000
#define WLS_BOOST_N_VOLTAGES				101

/* Kaanapali: the source capabilities of the PD contract, in a fixed buffer. */
#define BATTMGR_OPLUS_READ_BUFFER			0x10004
#define OPLUS_SOURCE_PDOS				7

/*
 * Kaanapali: the stock charger's own gauge readings, in the same kind of
 * buffer. The standard battery properties measure one cell of a pack of
 * cells in series; this buffer has both cells.
 */
#define BATTMGR_OPLUS_GAUGE_BUFFER			0x10000
#define OPLUS_GAUGE_TEMP				0	/* 0.1 degC */
#define OPLUS_GAUGE_CURRENT				1	/* uA, discharge positive */
#define OPLUS_GAUGE_CELL_MAX_UV				2
#define OPLUS_GAUGE_SOC					3	/* 0.01 % */
#define OPLUS_GAUGE_REMAINING				4	/* mAh */
#define OPLUS_GAUGE_FULL				6	/* mAh */
#define OPLUS_GAUGE_CYCLES				7
#define OPLUS_GAUGE_SOH					8	/* % */
#define OPLUS_GAUGE_CELL_MIN_MV				13
#define OPLUS_GAUGE_WORDS				14
/* The gauge reports this temperature until it has measured. */
#define OPLUS_GAUGE_NO_TEMP				-400

struct qcom_battmgr_oplus_buffer_request {
	struct pmic_glink_hdr hdr;
	__le32 data_size;
};

/* The size follows the buffer. The PDOs start at its third word. */
struct qcom_battmgr_oplus_buffer_response {
	struct pmic_glink_hdr hdr;
	__le32 data[128];
	__le32 data_size;
};

struct qcom_battmgr_asus_oem_write {
	struct pmic_glink_hdr hdr;
	__le32 property;
	__le32 data[ASUS_OEM_DATA_WORDS];
	__le32 data_size;
};

struct qcom_battmgr_enable_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 power_state;
	__le32 low_capacity;
	__le32 high_capacity;
};

struct qcom_battmgr_property_request {
	struct pmic_glink_hdr hdr;
	__le32 battery;
	__le32 property;
	__le32 value;
};

struct qcom_battmgr_update_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
};

struct qcom_battmgr_charge_time_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 percent;
	__le32 reserved;
};

struct qcom_battmgr_discharge_time_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 rate; /* 0 for current rate */
	__le32 reserved;
};

struct qcom_battmgr_charge_ctrl_request {
	struct pmic_glink_hdr hdr;
	__le32 enable;
	__le32 target_soc;
	__le32 delta_soc;
};

struct qcom_battmgr_message {
	struct pmic_glink_hdr hdr;
	union {
		struct {
			__le32 property;
			__le32 value;
			__le32 result;
		} intval;
		struct {
			__le32 property;
			char model[BATTMGR_STRING_LEN];
		} strval;
		struct {
			/*
			 * 0: mWh
			 * 1: mAh
			 */
			__le32 power_unit;
			__le32 design_capacity;
			__le32 last_full_capacity;
			/*
			 * 0 nonrechargable
			 * 1 rechargable
			 */
			__le32 battery_tech;
			__le32 design_voltage; /* mV */
			__le32 capacity_low;
			__le32 capacity_warning;
			__le32 cycle_count;
			/* thousandth of percent */
			__le32 accuracy;
			__le32 max_sample_time_ms;
			__le32 min_sample_time_ms;
			__le32 max_average_interval_ms;
			__le32 min_average_interval_ms;
			/* granularity between low and warning */
			__le32 capacity_granularity1;
			/* granularity between warning and full */
			__le32 capacity_granularity2;
			/*
			 * 0: no
			 * 1: cold
			 * 2: hot
			 */
			__le32 swappable;
			__le32 capabilities;
			char model_number[BATTMGR_STRING_LEN];
			char serial_number[BATTMGR_STRING_LEN];
			char battery_type[BATTMGR_STRING_LEN];
			char oem_info[BATTMGR_STRING_LEN];
			char battery_chemistry[BATTMGR_CHEMISTRY_LEN];
			char uid[BATTMGR_STRING_LEN];
			__le32 critical_bias;
			u8 day;
			u8 month;
			__le16 year;
			__le32 battery_id;
		} info;
		struct {
			/*
			 * BIT(0) discharging
			 * BIT(1) charging
			 * BIT(2) critical low
			 */
			__le32 battery_state;
			/* mWh or mAh, based on info->power_unit */
			__le32 capacity;
			__le32 rate;
			/* mv */
			__le32 battery_voltage;
			/*
			 * BIT(0) power online
			 * BIT(1) discharging
			 * BIT(2) charging
			 * BIT(3) battery critical
			 */
			__le32 power_state;
			/*
			 * 1: AC
			 * 2: USB
			 * 3: Wireless
			 */
			__le32 charging_source;
			__le32 temperature;
		} status;
		__le32 time;
		__le32 notification;
	};
};

#define BATTMGR_CHARGING_SOURCE_AC	1
#define BATTMGR_CHARGING_SOURCE_USB	2
#define BATTMGR_CHARGING_SOURCE_WIRELESS 3

enum qcom_battmgr_unit {
	QCOM_BATTMGR_UNIT_mWh = 0,
	QCOM_BATTMGR_UNIT_mAh = 1
};

struct qcom_battmgr_info {
	bool valid;

	bool present;
	unsigned int charge_type;
	unsigned int design_capacity;
	unsigned int last_full_capacity;
	unsigned int voltage_max_design;
	unsigned int voltage_max;
	unsigned int capacity_low;
	unsigned int capacity_warning;
	unsigned int cycle_count;
	unsigned int charge_count;
	unsigned int charge_ctrl_start;
	unsigned int charge_ctrl_end;
	char model_number[BATTMGR_STRING_LEN];
	char serial_number[BATTMGR_STRING_LEN];
	char oem_info[BATTMGR_STRING_LEN];
	unsigned char technology;
	unsigned char day;
	unsigned char month;
	unsigned short year;
};

struct qcom_battmgr_status {
	unsigned int status;
	unsigned int health;
	unsigned int capacity;
	unsigned int percent;
	int current_now;
	int power_now;
	unsigned int voltage_now;
	unsigned int voltage_ocv;
	int temperature;
	unsigned int resistance;
	unsigned int soh_percent;

	unsigned int discharge_time;
	unsigned int charge_time;
};

struct qcom_battmgr_ac {
	bool online;
};

struct qcom_battmgr_usb {
	bool online;
	unsigned int voltage_now;
	unsigned int voltage_max;
	unsigned int current_now;
	unsigned int current_max;
	unsigned int current_limit;
	unsigned int usb_type;
};

struct qcom_battmgr_wireless {
	bool online;
	unsigned int voltage_now;
	unsigned int voltage_max;
	unsigned int current_now;
	unsigned int current_max;
};

struct qcom_battmgr_oplus {
	bool otg_state;
	bool boot_reattached;
	bool src_probed;
	bool reattaching;
	/*
	 * Kaanapali: the boost the host last sent, and a fault that keeps it
	 * off until the sink goes away.
	 */
	bool otg_on;
	bool otg_fault;
	bool input_suspended;
	u32 value;
	/* The host's charge voltage limit in mV, 0 for the firmware's own. */
	u32 voltage_mv;
	/*
	 * The host's charge policy, which the OnePlus SM8750 and Kaanapali
	 * firmwares do not keep: the charge behaviour and the charge level
	 * thresholds.
	 * @threshold_hold is set once the level reached the end threshold
	 * and until it falls below the start one; @charging is what the
	 * host last told the firmware.
	 */
	enum power_supply_charge_behaviour behaviour;
	unsigned int start_threshold;
	unsigned int end_threshold;
	bool threshold_hold;
	bool charging;
	/* The source PDOs of the last READ_BUFFER reply, 0 past the last. */
	u32 source_pdos[OPLUS_SOURCE_PDOS];
	/*
	 * Kaanapali boards that describe their cells in series take the
	 * battery from the gauge buffer, read at most every OPLUS_GAUGE_AGE.
	 */
	unsigned int series_cells;
	u32 gauge[OPLUS_GAUGE_WORDS];
	unsigned long gauge_read;
	bool gauge_valid;
	/*
	 * The board's input limits for its connector's thermal zones: state N
	 * caps the input at the Nth entry, and an entry of 0 suspends the input
	 * and holds the charge. @input_cut is set while the host's vote
	 * suspends the input for it.
	 */
	u32 *input_levels_ua;
	unsigned int input_num_levels;
	unsigned long input_state;
	bool input_cut;
	/* The board's input limits for a 9 V PD source and a wall charger. */
	u32 pd_9v_max_ma;
	u32 wall_max_ma;
};

/*
 * Thermal limit on the battery charge current. State 0 is the firmware's
 * own maximum; state N applies the Nth entry of the board's table.
 */
struct qcom_battmgr_charge_limit {
	u32 *levels_ua;
	unsigned int num_levels;
	unsigned long state;
	/* Read from the firmware once its service is up; 0 until then. */
	u32 max_ua;
	/* What the firmware holds; 0 for its default after a (re)start. */
	u32 applied_ua;
	/* A charger driver's own limit, as for a top-up charge; 0 for none. */
	u32 host_ua;
	/* The firmware charges at 0 uA for a held charge. */
	bool held;
};

struct qcom_battmgr {
	struct device *dev;
	struct pmic_glink_client *client;
	/*
	 * Held across a request; @detached is set before the client is
	 * released, while the power supplies may still be read.
	 */
	struct mutex send_lock;
	bool detached;

	enum qcom_battmgr_variant variant;

	/* Optional monitored-battery node, for the design voltage. */
	struct power_supply_battery_info *bat_info;

	/*
	 * Xiaomi ADSP firmware limits charging to 5 V until the HLOS reports
	 * the battery as authentic (XM_PROP_AUTHENTIC), which the stock
	 * batterysecret daemon does on every plug-in.
	 */
	struct work_struct xm_auth_work;
	bool xm_auth;
	bool xm_authenticated;

	struct power_supply *ac_psy;
	struct power_supply *bat_psy;
	struct power_supply *usb_psy;
	struct power_supply *wls_psy;
	/*
	 * The wireless receiver a Kaanapali board names, whose input its
	 * firmware does not report, and the notifier that follows it.
	 */
	struct fwnode_handle *wls_rx;
	struct notifier_block wls_nb;
	/*
	 * Kaanapali: the wireless charging boost, where the board describes
	 * it: the voltage selector and current limit the consumer set, an
	 * event for it, and whether the host left the boost on.
	 */
	struct regulator_dev *wls_boost;
	struct work_struct wls_boost_work;
	unsigned long wls_boost_event;
	int wls_boost_sel;
	u32 wls_boost_ma;
	bool wls_boost_on;
	/*
	 * The pack fuel gauge measuring the battery, if the board has one:
	 * then it is the battery, @bat_psy, and the firmware's is not shown.
	 */
	struct power_supply *gauge;
	char *gauge_supplicant[1];

	enum qcom_battmgr_unit unit;

	int error;
	struct completion ack;

	/*
	 * @rx_lock protects the outstanding request below, so that a reply
	 * to another request or an unsolicited message cannot complete it.
	 */
	spinlock_t rx_lock;
	bool pending;
	u32 pending_opcode;
	u32 pending_property;

	bool service_up;
	/* Readers wait for the first service up until @service_deadline. */
	struct completion service_ready;
	unsigned long service_deadline;
	bool service_waitable;

	struct qcom_battmgr_info info;
	struct qcom_battmgr_status status;
	struct qcom_battmgr_ac ac;
	struct qcom_battmgr_usb usb;
	struct qcom_battmgr_wireless wireless;
	struct qcom_battmgr_oplus oplus;
	struct qcom_battmgr_charge_limit charge_limit;
	/*
	 * Charging held off while the charger stays connected: the system
	 * runs from the charger and the battery neither charges nor drains.
	 * Applied as a charge current limit of 0.
	 */
	bool charge_inhibited;
	bool force_discharge;
	/*
	 * The battery fell below charge_hold_floor and has not yet climbed
	 * CHARGE_HOLD_FLOOR_MARGIN above it: a held charge charges again.
	 */
	bool hold_floor_low;
	/*
	 * The battery reached the end threshold and has not yet fallen below
	 * the start one: the host holds the charge, as for one asked for.
	 */
	bool threshold_hold;
	/*
	 * The hold work sends the limit every CHARGE_LIMIT_RESEND: a source is
	 * attached and there is something to keep. The firmware answers each
	 * limit sent with battery notifications, which then must not run the
	 * work again.
	 */
	bool hold_resending;

	/* The design capacity of the board's battery, 0 for the firmware's. */
	int design_uah;

	struct work_struct enable_work;
	struct delayed_work hold_work;
	struct work_struct oplus_otg_work;
	struct work_struct oplus_charging_work;
	struct work_struct oplus_cid_work;
	struct delayed_work oplus_poll_work;
	struct delayed_work oplus_reattach_work;

	/* What the last poll of the OnePlus SM8750 firmware saw. */
	int poll_status;
	int poll_percent;
	bool poll_online;
	bool poll_wls;
	unsigned int poll_usb_type;
	/* Polls in a row that found the battery below its voltage floor. */
	unsigned int vbat_low;
	bool vbat_poweroff;

	/*
	 * @lock is used to prevent concurrent power supply requests to the
	 * firmware, as it then stops responding.
	 */
	struct mutex lock;
};

/*
 * Firmware loaded from the root filesystem brings the service up seconds
 * after the supplies register, and userspace that enumerates them at boot
 * may read their fixed values only once: UPower then keeps a battery
 * without energy and a USB supply without a type. Let a read in that
 * window wait for the service rather than fail. Reads during probe, such
 * as the uevent of the registration, and reads after a firmware crash
 * still fail at once.
 */
#define QCOM_BATTMGR_SERVICE_WAIT	(15 * HZ)

static bool qcom_battmgr_service_wait(struct qcom_battmgr *battmgr)
{
	unsigned long deadline;

	if (READ_ONCE(battmgr->service_up))
		return true;
	/* Pairs with the release in probe, which sets the deadline first. */
	if (!smp_load_acquire(&battmgr->service_waitable))
		return false;
	deadline = battmgr->service_deadline;
	if (time_after_eq(jiffies, deadline))
		return false;

	wait_for_completion_killable_timeout(&battmgr->service_ready, deadline - jiffies);

	return READ_ONCE(battmgr->service_up);
}

static bool qcom_battmgr_property_opcode(u32 opcode)
{
	switch (opcode) {
	case BATTMGR_BAT_PROPERTY_GET:
	case BATTMGR_BAT_PROPERTY_SET:
	case BATTMGR_USB_PROPERTY_GET:
	case BATTMGR_USB_PROPERTY_SET:
	case BATTMGR_WLS_PROPERTY_GET:
	case BATTMGR_WLS_PROPERTY_SET:
	case BATTMGR_OPLUS_PROPERTY_GET:
	case BATTMGR_OPLUS_PROPERTY_SET:
		return true;
	default:
		return false;
	}
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_request(struct qcom_battmgr *battmgr, void *data, size_t len)
{
	const struct qcom_battmgr_property_request *request = data;
	unsigned long flags;
	unsigned long left;
	u32 opcode = le32_to_cpu(request->hdr.opcode);
	int ret;

	guard(mutex)(&battmgr->send_lock);
	if (battmgr->detached)
		return -ENODEV;

	spin_lock_irqsave(&battmgr->rx_lock, flags);
	reinit_completion(&battmgr->ack);
	battmgr->error = 0;
	battmgr->pending_opcode = opcode;
	if (qcom_battmgr_property_opcode(opcode))
		battmgr->pending_property = le32_to_cpu(request->property);
	battmgr->pending = true;
	spin_unlock_irqrestore(&battmgr->rx_lock, flags);

	ret = pmic_glink_send(battmgr->client, data, len);
	if (!ret) {
		left = wait_for_completion_timeout(&battmgr->ack, HZ);
		ret = left ? battmgr->error : -ETIMEDOUT;
	}

	spin_lock_irqsave(&battmgr->rx_lock, flags);
	battmgr->pending = false;
	spin_unlock_irqrestore(&battmgr->rx_lock, flags);

	/* A firmware result code is not an errno. */
	return ret > 0 ? -EREMOTEIO : ret;
}

/*
 * The battery properties that a pack fuel gauge measures, for a firmware
 * that then has no gauge of its own: the gauge answers them, in the units
 * of the firmware's answers.
 */
static const struct {
	u8 property;
	enum power_supply_property psp;
} qcom_battmgr_gauge_props[] = {
	{ BATT_STATUS, POWER_SUPPLY_PROP_STATUS },
	{ BATT_HEALTH, POWER_SUPPLY_PROP_HEALTH },
	{ BATT_PRESENT, POWER_SUPPLY_PROP_PRESENT },
	{ BATT_CAPACITY, POWER_SUPPLY_PROP_CAPACITY },
	{ BATT_VOLT_NOW, POWER_SUPPLY_PROP_VOLTAGE_NOW },
	{ BATT_CURR_NOW, POWER_SUPPLY_PROP_CURRENT_NOW },
	{ BATT_TEMP, POWER_SUPPLY_PROP_TEMP },
	{ BATT_CHG_COUNTER, POWER_SUPPLY_PROP_CHARGE_NOW },
	{ BATT_CYCLE_COUNT, POWER_SUPPLY_PROP_CYCLE_COUNT },
	{ BATT_CHG_FULL_DESIGN, POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN },
	{ BATT_CHG_FULL, POWER_SUPPLY_PROP_CHARGE_FULL },
	{ BATT_TTF_AVG, POWER_SUPPLY_PROP_TIME_TO_FULL_NOW },
	{ BATT_TTE_AVG, POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW },
};

/* Called with @battmgr->lock held. Returns 1 for a property it does not measure. */
static int qcom_battmgr_gauge_property(struct qcom_battmgr *battmgr, int property)
{
	union power_supply_propval val;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(qcom_battmgr_gauge_props); i++)
		if (qcom_battmgr_gauge_props[i].property == property)
			break;
	if (i == ARRAY_SIZE(qcom_battmgr_gauge_props))
		return 1;

	/* Directly: the charge controls on the gauge read it as well. */
	ret = power_supply_get_property_direct(battmgr->gauge,
					qcom_battmgr_gauge_props[i].psp, &val);
	if (ret)
		return ret;

	switch (property) {
	case BATT_STATUS:
		battmgr->status.status = val.intval;
		break;
	case BATT_HEALTH:
		battmgr->status.health = val.intval;
		break;
	case BATT_PRESENT:
		battmgr->info.present = val.intval;
		break;
	case BATT_CAPACITY:
		battmgr->status.percent = val.intval;
		break;
	case BATT_VOLT_NOW:
		battmgr->status.voltage_now = val.intval;
		break;
	case BATT_CURR_NOW:
		battmgr->status.current_now = val.intval;
		break;
	case BATT_TEMP:
		battmgr->status.temperature = val.intval;
		break;
	case BATT_CHG_COUNTER:
		battmgr->info.charge_count = val.intval;
		break;
	case BATT_CYCLE_COUNT:
		battmgr->info.cycle_count = val.intval;
		break;
	case BATT_CHG_FULL_DESIGN:
		battmgr->info.design_capacity = val.intval;
		break;
	case BATT_CHG_FULL:
		battmgr->info.last_full_capacity = val.intval;
		break;
	case BATT_TTF_AVG:
		battmgr->status.charge_time = val.intval;
		break;
	case BATT_TTE_AVG:
		battmgr->status.discharge_time = val.intval;
		break;
	}

	return 0;
}

#define OPLUS_GAUGE_AGE		(HZ / 2)

/*
 * Called with @battmgr->lock held. Answers a battery property from the
 * Kaanapali gauge buffer; returns 1 for one it does not carry. Cells in
 * series carry the same charge, so the pack holds what a cell does. The
 * buffer has the highest and the lowest cell voltage: the pack's is their
 * mean times the cells, which for two is their sum.
 */
static int qcom_battmgr_oplus_gauge_property(struct qcom_battmgr *battmgr, int property)
{
	struct qcom_battmgr_oplus_buffer_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_OPLUS_GAUGE_BUFFER),
		.data_size = cpu_to_le32(512),
	};
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;
	const u32 *gauge = oplus->gauge;
	int ret;

	switch (property) {
	case BATT_CAPACITY:
	case BATT_SOH:
	case BATT_VOLT_NOW:
	case BATT_CURR_NOW:
	case BATT_TEMP:
	case BATT_CHG_COUNTER:
	case BATT_CYCLE_COUNT:
	case BATT_CHG_FULL:
		break;
	default:
		return 1;
	}

	if (!oplus->gauge_valid || time_after(jiffies, oplus->gauge_read + OPLUS_GAUGE_AGE)) {
		oplus->gauge_valid = false;
		ret = qcom_battmgr_request(battmgr, &request, sizeof(request));
		if (ret)
			return ret;
		if ((s32)gauge[OPLUS_GAUGE_TEMP] == OPLUS_GAUGE_NO_TEMP)
			return -ENODATA;
		oplus->gauge_read = jiffies;
		oplus->gauge_valid = true;
	}

	switch (property) {
	case BATT_CAPACITY:
		battmgr->status.percent = DIV_ROUND_CLOSEST(gauge[OPLUS_GAUGE_SOC], 100);
		break;
	case BATT_SOH:
		battmgr->status.soh_percent = gauge[OPLUS_GAUGE_SOH];
		break;
	case BATT_VOLT_NOW:
		battmgr->status.voltage_now = (gauge[OPLUS_GAUGE_CELL_MAX_UV] +
					       gauge[OPLUS_GAUGE_CELL_MIN_MV] * 1000) *
					      oplus->series_cells / 2;
		break;
	case BATT_CURR_NOW:
		battmgr->status.current_now = -(s32)gauge[OPLUS_GAUGE_CURRENT];
		break;
	case BATT_TEMP:
		battmgr->status.temperature = (s32)gauge[OPLUS_GAUGE_TEMP];
		break;
	case BATT_CHG_COUNTER:
		battmgr->info.charge_count = gauge[OPLUS_GAUGE_REMAINING] * 1000;
		break;
	case BATT_CYCLE_COUNT:
		battmgr->info.cycle_count = gauge[OPLUS_GAUGE_CYCLES];
		break;
	case BATT_CHG_FULL:
		battmgr->info.last_full_capacity = gauge[OPLUS_GAUGE_FULL] * 1000;
		break;
	}

	return 0;
}

static int qcom_battmgr_request_property(struct qcom_battmgr *battmgr, int opcode,
					 int property, u32 value)
{
	struct qcom_battmgr_property_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(opcode),
		.battery = cpu_to_le32(0),
		.property = cpu_to_le32(property),
		.value = cpu_to_le32(value),
	};
	int ret;

	/*
	 * Xiaomi SM8350 and SM8475 ADSP firmware insert BATT_CONSTANT_CURRENT
	 * at slot 12, shifting BATT_TEMP (12) through BATT_POWER_AVG (23) up
	 * by one.
	 */
	if ((battmgr->variant == XIAOMI_BATTMGR_SM8350 ||
	     battmgr->variant == XIAOMI_BATTMGR_SM8475) &&
	    (opcode == BATTMGR_BAT_PROPERTY_GET ||
	     opcode == BATTMGR_BAT_PROPERTY_SET) &&
	    property >= BATT_TEMP && property <= BATT_POWER_AVG)
		request.property = cpu_to_le32(property + 1);

	if (battmgr->gauge && opcode == BATTMGR_BAT_PROPERTY_GET) {
		ret = qcom_battmgr_gauge_property(battmgr, property);
		if (ret <= 0)
			return ret;
	}
	if (battmgr->oplus.series_cells && opcode == BATTMGR_BAT_PROPERTY_GET) {
		ret = qcom_battmgr_oplus_gauge_property(battmgr, property);
		if (ret <= 0)
			return ret;
	}

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_status(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_update_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_STATUS),
		.battery_id = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_info(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_update_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_INFO),
		.battery_id = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_charge_time(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_charge_time_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_CHARGE_TIME),
		.battery_id = cpu_to_le32(0),
		.percent = cpu_to_le32(100),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_discharge_time(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_discharge_time_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_DISCHARGE_TIME),
		.battery_id = cpu_to_le32(0),
		.rate = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static const u8 sm8350_bat_prop_map[] = {
	[POWER_SUPPLY_PROP_STATUS] = BATT_STATUS,
	[POWER_SUPPLY_PROP_HEALTH] = BATT_HEALTH,
	[POWER_SUPPLY_PROP_PRESENT] = BATT_PRESENT,
	[POWER_SUPPLY_PROP_CHARGE_TYPE] = BATT_CHG_TYPE,
	[POWER_SUPPLY_PROP_CAPACITY] = BATT_CAPACITY,
	[POWER_SUPPLY_PROP_VOLTAGE_OCV] = BATT_VOLT_OCV,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = BATT_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = BATT_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = BATT_CURR_NOW,
	[POWER_SUPPLY_PROP_TEMP] = BATT_TEMP,
	[POWER_SUPPLY_PROP_TECHNOLOGY] = BATT_TECHNOLOGY,
	[POWER_SUPPLY_PROP_CHARGE_COUNTER] =  BATT_CHG_COUNTER,
	[POWER_SUPPLY_PROP_CYCLE_COUNT] = BATT_CYCLE_COUNT,
	[POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN] =  BATT_CHG_FULL_DESIGN,
	[POWER_SUPPLY_PROP_CHARGE_FULL] = BATT_CHG_FULL,
	[POWER_SUPPLY_PROP_MODEL_NAME] = BATT_MODEL_NAME,
	[POWER_SUPPLY_PROP_TIME_TO_FULL_AVG] = BATT_TTF_AVG,
	[POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG] = BATT_TTE_AVG,
	[POWER_SUPPLY_PROP_INTERNAL_RESISTANCE] = BATT_RESISTANCE,
	[POWER_SUPPLY_PROP_STATE_OF_HEALTH] = BATT_SOH,
	[POWER_SUPPLY_PROP_POWER_NOW] = BATT_POWER_NOW,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD] = BATT_CHG_CTRL_START_THR,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD] = BATT_CHG_CTRL_END_THR,
};

static int qcom_battmgr_bat_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_bat_prop_map))
		return -EINVAL;

	/*
	 * The SM8475 firmware answers BATT_POWER_NOW with a constant 10 W
	 * placeholder, so derive it from voltage and current instead.
	 * Xiaomi firmware reports charging current negative, so invert it the
	 * same way POWER_SUPPLY_PROP_CURRENT_NOW does.
	 */
	if (battmgr->variant == XIAOMI_BATTMGR_SM8475 &&
	    psp == POWER_SUPPLY_PROP_POWER_NOW) {
		mutex_lock(&battmgr->lock);
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
						    BATT_VOLT_NOW, 0);
		if (!ret)
			ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
							    BATT_CURR_NOW, 0);
		if (!ret)
			battmgr->status.power_now =
				div_s64((s64)battmgr->status.voltage_now *
					-battmgr->status.current_now, MICRO);
		mutex_unlock(&battmgr->lock);
		return ret;
	}

	prop = sm8350_bat_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	return ret;
}

#define OPLUS_SM8750_BEHAVIOURS	(BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |		\
				 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |	\
				 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE))

/*
 * Called with @battmgr->lock held. Follows the battery level against
 * charge_hold_floor; returns whether that changed what a hold does.
 */
static bool qcom_battmgr_hold_floor_follow(struct qcom_battmgr *battmgr,
					   unsigned int percent)
{
	unsigned int floor = READ_ONCE(charge_hold_floor);
	bool low = battmgr->hold_floor_low;

	if (percent == (unsigned int)-1)
		return false;
	if (percent < floor)
		low = true;
	else if (percent >= floor + CHARGE_HOLD_FLOOR_MARGIN)
		low = false;
	if (low == battmgr->hold_floor_low)
		return false;

	WRITE_ONCE(battmgr->hold_floor_low, low);
	if (low)
		dev_warn(battmgr->dev, "battery at %u%%, below %u%%: a held charge charges\n",
			 percent, floor);
	else
		dev_info(battmgr->dev, "battery at %u%%: a held charge holds again\n", percent);
	return true;
}

/*
 * Whether the host keeps the charge level thresholds: an end threshold
 * below 100. Some firmware takes the thresholds and ignores them, the
 * RedMagic 11 Pro's among them, so on Qualcomm's own firmware the host
 * holds the charge at the end threshold itself, as it holds a charge asked
 * for. Where the firmware keeps them too, both stop at the same level.
 */
static bool qcom_battmgr_thresholds_kept(struct qcom_battmgr *battmgr)
{
	unsigned int end = READ_ONCE(battmgr->info.charge_ctrl_end);

	return end && end < 100;
}

static bool qcom_battmgr_has_charge_hold(struct qcom_battmgr *battmgr)
{
	return battmgr->variant == QCOM_BATTMGR_SM8550 ||
	       battmgr->variant == ASUS_BATTMGR_AI2202;
}

/*
 * Called with @battmgr->lock held. Follows the battery level against the
 * thresholds: held from the end threshold, charging again below the start
 * one, or CHARGE_CTRL_DELTA_SOC below the end one without a start threshold
 * under it. Returns whether that changed what a hold does.
 */
static bool qcom_battmgr_threshold_follow(struct qcom_battmgr *battmgr,
					  unsigned int percent)
{
	unsigned int start = battmgr->info.charge_ctrl_start;
	unsigned int end = battmgr->info.charge_ctrl_end;
	bool hold = battmgr->threshold_hold;
	unsigned int resume;

	if (!qcom_battmgr_thresholds_kept(battmgr)) {
		hold = false;
	} else if (percent != (unsigned int)-1) {
		if (start && start < end)
			resume = start;
		else
			resume = end - min(end, CHARGE_CTRL_DELTA_SOC);
		if (percent >= end)
			hold = true;
		else if (percent < resume)
			hold = false;
	}
	if (hold == battmgr->threshold_hold)
		return false;

	WRITE_ONCE(battmgr->threshold_hold, hold);
	if (hold)
		dev_info(battmgr->dev, "battery at %u%%, the end threshold: the charge holds\n",
			 percent);
	else
		dev_info(battmgr->dev, "battery at %u%%: charging past the threshold hold\n",
			 percent);
	return true;
}

/*
 * Called with @battmgr->lock held. Whether the charge is held now: asked
 * for with the battery not below the floor, or at the end threshold.
 */
static bool qcom_battmgr_charge_held(struct qcom_battmgr *battmgr)
{
	return (battmgr->charge_inhibited && !battmgr->hold_floor_low) ||
	       battmgr->threshold_hold;
}

/*
 * Called with @battmgr->lock held. Whether the host holds charging: by the
 * charge behaviour, or by the charge level thresholds in automatic mode.
 * Only the OnePlus SM8750 and Kaanapali batteries offer either, so the
 * others never hold.
 * A held charge charges below the floor; a forced discharge was asked for
 * as such and stays.
 */
static bool qcom_battmgr_oplus_charge_held(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;

	/* A connector too hot for any input holds the charge as well. */
	if (oplus->input_state && !oplus->input_levels_ua[oplus->input_state - 1])
		return true;

	switch (battmgr->oplus.behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		return battmgr->oplus.threshold_hold;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		return !battmgr->hold_floor_low || battmgr->oplus.threshold_hold;
	default:
		return true;
	}
}

/* Whether the wireless receiver the board names feeds the charger now. */
static bool qcom_battmgr_oplus_wls_online(struct qcom_battmgr *battmgr)
{
	union power_supply_propval val;
	struct power_supply *psy;
	bool online = false;

	if (!battmgr->wls_rx)
		return false;

	psy = power_supply_get_by_reference(dev_fwnode(battmgr->dev),
					    "oneplus,wireless-receiver");
	if (IS_ERR_OR_NULL(psy))
		return false;

	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &val))
		online = val.intval;
	power_supply_put(psy);

	return online;
}

/* Called with @battmgr->lock held. Whether a source is attached now. */
static bool qcom_battmgr_oplus_source_online(struct qcom_battmgr *battmgr)
{
	/* A failed read keeps the state read before. */
	qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);

	return battmgr->usb.online || qcom_battmgr_oplus_wls_online(battmgr);
}

/*
 * The Kaanapali Oplus firmware describes only its own buck. While the host
 * holds the buck input at zero an external charger owns charging, and the
 * direction of the battery current tells the status. Its power reading is
 * not voltage times current at all, so compute that.
 *
 * The SM8750 Oplus firmware reports Charging whenever its buck has input,
 * also while the load takes more than a weak source gives. The battery
 * then discharges, and the direction of its current says so. While the
 * host holds charging with a source attached, the battery is not charging
 * whatever the firmware says, which is Discharging for disabled charging
 * even with no load on the battery; also while a direct charger has the
 * buck input, until it gives the input back. A forced discharge suspends the
 * input, and the current tells the status as for any suspended input.
 */
static int qcom_battmgr_bat_oplus_update(struct qcom_battmgr *battmgr,
					 enum power_supply_property psp)
{
	struct qcom_battmgr_status *status = &battmgr->status;
	int ret;

	if (psp != POWER_SUPPLY_PROP_STATUS && psp != POWER_SUPPLY_PROP_POWER_NOW)
		return qcom_battmgr_bat_sm8350_update(battmgr, psp);

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CURR_NOW, 0);
	if (ret)
		goto out_unlock;

	if (psp == POWER_SUPPLY_PROP_POWER_NOW) {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
						    BATT_VOLT_NOW, 0);
		if (!ret)
			status->power_now = div_s64((s64)status->voltage_now *
						    status->current_now, 1000000);
		goto out_unlock;
	}

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_STATUS, 0);
	if (ret)
		goto out_unlock;

	if (qcom_battmgr_oplus_charge_held(battmgr) &&
	    battmgr->oplus.behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE &&
	    (battmgr->oplus.input_suspended || qcom_battmgr_oplus_source_online(battmgr)))
		status->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else if (battmgr->oplus.input_suspended)
		status->status = status->current_now > 0 ? POWER_SUPPLY_STATUS_CHARGING :
							   POWER_SUPPLY_STATUS_DISCHARGING;
	else if (battmgr->variant == OPLUS_BATTMGR_SM8750 &&
		 status->status == POWER_SUPPLY_STATUS_CHARGING &&
		 status->current_now < 0)
		status->status = POWER_SUPPLY_STATUS_DISCHARGING;

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static int qcom_battmgr_bat_sc8280xp_update(struct qcom_battmgr *battmgr,
					    enum power_supply_property psp)
{
	int ret;

	mutex_lock(&battmgr->lock);

	if (!battmgr->info.valid) {
		ret = qcom_battmgr_update_info(battmgr);
		if (ret < 0)
			goto out_unlock;
		battmgr->info.valid = true;
	}

	ret = qcom_battmgr_update_status(battmgr);
	if (ret < 0)
		goto out_unlock;

	if (psp == POWER_SUPPLY_PROP_TIME_TO_FULL_AVG) {
		ret = qcom_battmgr_update_charge_time(battmgr);
		if (ret < 0) {
			ret = -ENODATA;
			goto out_unlock;
		}
	}

	if (psp == POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG) {
		ret = qcom_battmgr_update_discharge_time(battmgr);
		if (ret < 0) {
			ret = -ENODATA;
			goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

/*
 * Some phone firmware (SM8475) counts charge in mAh, while the power supply
 * API wants µAh. Other firmware revisions already report µAh, which is far
 * above the mAh range of any handset cell, so scale only the small values.
 */
static int qcom_battmgr_capacity(struct qcom_battmgr *battmgr, unsigned int value)
{
	if (battmgr->variant == XIAOMI_BATTMGR_SM8475 && value < 100000)
		return value * 1000;

	return value;
}

static int qcom_battmgr_bat_get(struct qcom_battmgr *battmgr,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	enum qcom_battmgr_unit unit = battmgr->unit;
	int ret;

	if (psp == POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN) {
		if (!battmgr->bat_info)
			return -ENODATA;
		return power_supply_battery_info_get_prop(battmgr->bat_info, psp, val);
	}

	if (battmgr->variant == ASUS_BATTMGR_AI2202) {
		switch (psp) {
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
			val->intval = READ_ONCE(battmgr->info.charge_ctrl_start);
			return 0;
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
			val->intval = READ_ONCE(battmgr->info.charge_ctrl_end);
			return 0;
		default:
			break;
		}
	}

	/* The host's charge policy, which needs no firmware to read. */
	if (battmgr->variant == OPLUS_BATTMGR_SM8750 ||
	    battmgr->variant == OPLUS_BATTMGR_KAANAPALI) {
		switch (psp) {
		case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
			val->intval = READ_ONCE(battmgr->oplus.behaviour);
			return 0;
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
			val->intval = READ_ONCE(battmgr->oplus.start_threshold);
			return 0;
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
			val->intval = READ_ONCE(battmgr->oplus.end_threshold);
			return 0;
		default:
			break;
		}
	}

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	/* The host's charge hold, which the firmware does not report back. */
	if (psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR) {
		if (READ_ONCE(battmgr->force_discharge))
			val->intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
		else if (READ_ONCE(battmgr->charge_inhibited))
			val->intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		else
			val->intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	}

	/* The host's own limits, which the firmware does not report back. */
	if (psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT ||
	    psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE) {
		mutex_lock(&battmgr->lock);
		if (psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT)
			val->intval = battmgr->charge_limit.applied_ua;
		else
			val->intval = battmgr->oplus.voltage_mv * 1000;
		mutex_unlock(&battmgr->lock);
		return val->intval ? 0 : -ENODATA;
	}

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
		 battmgr->variant == OPLUS_BATTMGR_SM8750)
		ret = qcom_battmgr_bat_oplus_update(battmgr, psp);
	else
		ret = qcom_battmgr_bat_sm8350_update(battmgr, psp);

	/*
	 * Some firmware, such as Motorola's on SM8550, cannot report the charge
	 * control thresholds. They are the host's own: answer from its copy, or
	 * with no data, so that the battery's other properties still read.
	 */
	if (ret < 0 && (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
			psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD)) {
		if (!battmgr->info.charge_ctrl_end) {
			/* No thresholds: charging runs from 0 to 100 %. */
			val->intval = psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD ?
				      CHARGE_CTRL_END_THR_MAX : 0;
			return 0;
		}
		ret = 0;
	}
	if (ret < 0)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = battmgr->status.status;
		/* The firmware still counts a held charge as charging. */
		if (((READ_ONCE(battmgr->charge_inhibited) &&
		      !READ_ONCE(battmgr->hold_floor_low)) ||
		     READ_ONCE(battmgr->threshold_hold)) &&
		    val->intval == POWER_SUPPLY_STATUS_CHARGING)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = battmgr->info.charge_type;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = battmgr->status.health;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = battmgr->info.present;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = battmgr->info.technology;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = battmgr->info.cycle_count;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = battmgr->info.voltage_max_design;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->info.voltage_max;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->status.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = battmgr->status.voltage_ocv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->status.current_now;
		/* Xiaomi SM8475 charger firmware uses positive current for discharge. */
		if (battmgr->variant == XIAOMI_BATTMGR_SM8475)
			val->intval = -val->intval;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		val->intval = battmgr->status.power_now;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		if (battmgr->design_uah) {
			val->intval = battmgr->design_uah;
			break;
		}
		val->intval = qcom_battmgr_capacity(battmgr, battmgr->info.design_capacity);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = qcom_battmgr_capacity(battmgr, battmgr->info.last_full_capacity);
		break;
	case POWER_SUPPLY_PROP_CHARGE_EMPTY:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = qcom_battmgr_capacity(battmgr, battmgr->info.capacity_low);
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = qcom_battmgr_capacity(battmgr, battmgr->status.capacity);
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = qcom_battmgr_capacity(battmgr, battmgr->info.charge_count);
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.design_capacity;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.last_full_capacity;
		break;
	case POWER_SUPPLY_PROP_ENERGY_EMPTY:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.capacity_low;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->status.capacity;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (battmgr->status.percent == (unsigned int)-1)
			return -ENODATA;
		val->intval = battmgr->status.percent;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		/* The firmware answers near absolute zero until it has measured */
		if (battmgr->status.temperature < -2000)
			return -ENODATA;
		val->intval = battmgr->status.temperature;
		break;
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:
		val->intval = battmgr->status.resistance;
		break;
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH:
		val->intval = battmgr->status.soh_percent;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG:
		if (battmgr->status.discharge_time == BATT_TIME_UNKNOWN)
			return -ENODATA;
		val->intval = battmgr->status.discharge_time;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_AVG:
		if (battmgr->status.charge_time == BATT_TIME_UNKNOWN)
			return -ENODATA;
		val->intval = battmgr->status.charge_time;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = battmgr->info.charge_ctrl_start;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = battmgr->info.charge_ctrl_end;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_YEAR:
		val->intval = battmgr->info.year;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_MONTH:
		val->intval = battmgr->info.month;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_DAY:
		val->intval = battmgr->info.day;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = battmgr->info.model_number;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = battmgr->info.oem_info;
		break;
	case POWER_SUPPLY_PROP_SERIAL_NUMBER:
		val->strval = battmgr->info.serial_number;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int qcom_battmgr_bat_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	return qcom_battmgr_bat_get(power_supply_get_drvdata(psy), psp, val);
}

static int qcom_battmgr_set_charge_control(struct qcom_battmgr *battmgr,
					   u32 target_soc, u32 delta_soc)
{
	struct qcom_battmgr_charge_ctrl_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_CHG_CTRL_LIMIT_EN),
		.enable = cpu_to_le32(1),
		.target_soc = cpu_to_le32(target_soc),
		.delta_soc = cpu_to_le32(delta_soc),
	};

	if (battmgr->variant == ASUS_BATTMGR_AI2202)
		return 0;

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_set_charge_start_threshold(struct qcom_battmgr *battmgr, int start_soc)
{
	int min_soc = battmgr->variant == ASUS_BATTMGR_AI2202 ? HOST_CTRL_START_THR_MIN :
		      CHARGE_CTRL_START_THR_MIN;
	u32 target_soc, delta_soc;
	int ret;

	start_soc = clamp(start_soc, min_soc, CHARGE_CTRL_START_THR_MAX);

	mutex_lock(&battmgr->lock);
	/*
	 * If the new start threshold is larger than the old end threshold,
	 * move the end threshold one step (DELTA_SOC) after the new start
	 * threshold.
	 */
	if (start_soc > battmgr->info.charge_ctrl_end) {
		target_soc = start_soc + CHARGE_CTRL_DELTA_SOC;
		target_soc = min_t(u32, target_soc, CHARGE_CTRL_END_THR_MAX);
		delta_soc = target_soc - start_soc;
		delta_soc = min_t(u32, delta_soc, CHARGE_CTRL_DELTA_SOC);
	} else {
		target_soc = battmgr->info.charge_ctrl_end;
		delta_soc = battmgr->info.charge_ctrl_end - start_soc;
	}

	ret = qcom_battmgr_set_charge_control(battmgr, target_soc, delta_soc);
	if (!ret || qcom_battmgr_has_charge_hold(battmgr)) {
		WRITE_ONCE(battmgr->info.charge_ctrl_start, start_soc);
		WRITE_ONCE(battmgr->info.charge_ctrl_end, target_soc);
	}
	mutex_unlock(&battmgr->lock);
	if (qcom_battmgr_has_charge_hold(battmgr))
		mod_delayed_work(system_dfl_wq, &battmgr->hold_work, 0);

	return 0;
}

static int qcom_battmgr_set_charge_end_threshold(struct qcom_battmgr *battmgr, int end_soc)
{
	int min_soc = battmgr->variant == ASUS_BATTMGR_AI2202 ? HOST_CTRL_END_THR_MIN :
		      CHARGE_CTRL_END_THR_MIN;
	u32 delta_soc = CHARGE_CTRL_DELTA_SOC;
	int ret;

	end_soc = clamp(end_soc, min_soc, CHARGE_CTRL_END_THR_MAX);

	mutex_lock(&battmgr->lock);
	if (battmgr->info.charge_ctrl_start && end_soc > battmgr->info.charge_ctrl_start)
		delta_soc = end_soc - battmgr->info.charge_ctrl_start;

	ret = qcom_battmgr_set_charge_control(battmgr, end_soc, delta_soc);
	/*
	 * On SM8550 the host holds the charge at the end threshold itself, so
	 * it keeps the thresholds even where the firmware refuses them, as
	 * Motorola's does.
	 */
	if (!ret || qcom_battmgr_has_charge_hold(battmgr)) {
		WRITE_ONCE(battmgr->info.charge_ctrl_start, end_soc - delta_soc);
		WRITE_ONCE(battmgr->info.charge_ctrl_end, end_soc);
	}
	mutex_unlock(&battmgr->lock);
	if (qcom_battmgr_has_charge_hold(battmgr))
		mod_delayed_work(system_dfl_wq, &battmgr->hold_work, 0);

	return 0;
}

static int qcom_battmgr_charge_control_thresholds_init(struct qcom_battmgr *battmgr)
{
	int ret;
	u8 en, end_soc, start_soc, delta_soc;

	if (battmgr->variant == ASUS_BATTMGR_AI2202) {
		battmgr->info.charge_ctrl_end = CHARGE_CTRL_END_THR_MAX;
		return 0;
	}

	ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_en", &en);
	if (!ret && en != 0) {
		ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_end", &end_soc);
		if (ret < 0)
			return ret;

		ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_delta", &delta_soc);
		if (ret < 0)
			return ret;

		if (delta_soc >= end_soc)
			return -EINVAL;

		start_soc = end_soc - delta_soc;
		end_soc = clamp(end_soc, CHARGE_CTRL_END_THR_MIN, CHARGE_CTRL_END_THR_MAX);
		start_soc = clamp(start_soc, CHARGE_CTRL_START_THR_MIN, CHARGE_CTRL_START_THR_MAX);

		battmgr->info.charge_ctrl_start = start_soc;
		battmgr->info.charge_ctrl_end = end_soc;
	}

	return 0;
}

static int qcom_battmgr_apply_charge_limit(struct qcom_battmgr *battmgr);

/* The OEM reply has its own owner and does not complete a battmgr request. */
static int qcom_battmgr_asus_set_usbin_suspend(struct qcom_battmgr *battmgr, bool suspend)
{
	struct qcom_battmgr_asus_oem_write msg = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_ASUS_OEM),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(ASUS_OEM_WRITE_BUFFER),
		.property = cpu_to_le32(ASUS_OEM_USBIN_SUSPEND_EN),
		.data[0] = cpu_to_le32(suspend),
		.data_size = cpu_to_le32(1),
	};

	static_assert(sizeof(msg) == 84);

	guard(mutex)(&battmgr->send_lock);
	if (battmgr->detached)
		return -ENODEV;

	return pmic_glink_send(battmgr->client, &msg, sizeof(msg));
}

static void qcom_battmgr_asus_resume_usb_input(void *data)
{
	struct qcom_battmgr *battmgr = data;

	guard(mutex)(&battmgr->lock);
	if (!battmgr->force_discharge)
		return;

	WRITE_ONCE(battmgr->force_discharge, false);
	if (qcom_battmgr_asus_set_usbin_suspend(battmgr, false))
		dev_warn(battmgr->dev, "failed to resume the USB input\n");
}

static int qcom_battmgr_set_charge_behaviour(struct qcom_battmgr *battmgr, int behaviour)
{
	bool force = behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	bool inhibited = behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	bool was;
	int ret = 0;

	switch (behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		if (battmgr->variant != ASUS_BATTMGR_AI2202)
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&battmgr->lock);
	/* The hold work follows the level only while a hold is asked for. */
	if (inhibited && battmgr->service_up &&
	    !qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CAPACITY, 0))
		qcom_battmgr_hold_floor_follow(battmgr, battmgr->status.percent);
	was = battmgr->charge_inhibited;
	WRITE_ONCE(battmgr->charge_inhibited, inhibited);
	if (inhibited != was || (!force && !battmgr->force_discharge))
		ret = qcom_battmgr_apply_charge_limit(battmgr);
	if (ret) {
		WRITE_ONCE(battmgr->charge_inhibited, was);
		goto out_unlock;
	}

	if (force != battmgr->force_discharge) {
		ret = qcom_battmgr_asus_set_usbin_suspend(battmgr, force);
		if (ret) {
			WRITE_ONCE(battmgr->charge_inhibited, was);
			if (inhibited != was)
				qcom_battmgr_apply_charge_limit(battmgr);
			goto out_unlock;
		}
		WRITE_ONCE(battmgr->force_discharge, force);
	}

out_unlock:
	mutex_unlock(&battmgr->lock);

	if (!ret) {
		/* While a source is attached, the hold work keeps it. */
		if ((inhibited || force) && qcom_battmgr_has_charge_hold(battmgr))
			mod_delayed_work(system_dfl_wq, &battmgr->hold_work, CHARGE_LIMIT_RESEND);
		power_supply_changed(battmgr->bat_psy);
	}

	return ret;
}

static int qcom_battmgr_bat_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return 1;
	default:
		return 0;
	}

	return 0;
}

static int qcom_battmgr_bat_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		return qcom_battmgr_set_charge_start_threshold(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return qcom_battmgr_set_charge_end_threshold(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return qcom_battmgr_set_charge_behaviour(battmgr, pval->intval);
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_EMPTY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_EMPTY,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURE_YEAR,
	POWER_SUPPLY_PROP_MANUFACTURE_MONTH,
	POWER_SUPPLY_PROP_MANUFACTURE_DAY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_SERIAL_NUMBER,
};

static const struct power_supply_desc sc8280xp_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sc8280xp_bat_props,
	.num_properties = ARRAY_SIZE(sc8280xp_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

static const enum power_supply_property x1e80100_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_EMPTY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_EMPTY,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURE_YEAR,
	POWER_SUPPLY_PROP_MANUFACTURE_MONTH,
	POWER_SUPPLY_PROP_MANUFACTURE_DAY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_SERIAL_NUMBER,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc x1e80100_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = x1e80100_bat_props,
	.num_properties = ARRAY_SIZE(x1e80100_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

static const enum power_supply_property sm8350_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
};

static const struct power_supply_desc sm8350_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8350_bat_props,
	.num_properties = ARRAY_SIZE(sm8350_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

/* The SM8475 board exposes its design voltage from the monitored battery. */
static const enum power_supply_property sm8475_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
};

static const struct power_supply_desc sm8475_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8475_bat_props,
	.num_properties = ARRAY_SIZE(sm8475_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

static const enum power_supply_property sm8550_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc sm8550_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8550_bat_props,
	.num_properties = ARRAY_SIZE(sm8550_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

/*
 * Qualcomm's own firmware also holds the charge at a charge current of 0, so
 * it offers the charge behaviour.
 */
static const enum power_supply_property qcom_sm8550_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static const struct power_supply_desc qcom_sm8550_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = qcom_sm8550_bat_props,
	.num_properties = ARRAY_SIZE(qcom_sm8550_bat_props),
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

static const struct power_supply_desc asus_ai2202_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = qcom_sm8550_bat_props,
	.num_properties = ARRAY_SIZE(qcom_sm8550_bat_props),
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

/*
 * The OnePlus SM8750 firmware puts its own properties where the charge
 * control thresholds are (battery properties 25 and 26 set the PD voltage
 * and QC), and keeps no charge policy of its own: the host keeps the charge
 * behaviour and thresholds and only enables or disables charging.
 */
static const enum power_supply_property oplus_sm8750_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int qcom_battmgr_apply_charge_limit(struct qcom_battmgr *battmgr);
static int qcom_battmgr_oplus_set_input_limit(struct qcom_battmgr *battmgr, u32 limit_ua);
static int qcom_battmgr_oplus_set_charging(struct qcom_battmgr *battmgr);

static int qcom_battmgr_bat_oplus_is_writeable(struct power_supply *psy,
					       enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return 1;
	default:
		return 0;
	}
}

/*
 * Called with @battmgr->lock held. Follow the charge level with the
 * threshold hold: set at the end threshold, cleared below the start one.
 * A start threshold of 0, or at or above the end one, resumes charging
 * CHARGE_CTRL_DELTA_SOC below the end threshold. An end threshold of 100
 * leaves the end of charge to the firmware.
 */
static int qcom_battmgr_oplus_update_hold(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;
	bool inhibit = oplus->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	unsigned int percent, resume;
	int ret;

	if (oplus->end_threshold >= 100)
		oplus->threshold_hold = false;
	if (oplus->end_threshold >= 100 && !inhibit)
		return 0;

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CAPACITY, 0);
	if (ret)
		return ret;
	percent = battmgr->status.percent;
	if (percent == (unsigned int)-1)
		return -ENODATA;

	if (inhibit)
		qcom_battmgr_hold_floor_follow(battmgr, percent);
	if (oplus->end_threshold >= 100)
		return 0;

	if (oplus->start_threshold && oplus->start_threshold < oplus->end_threshold)
		resume = oplus->start_threshold;
	else
		resume = oplus->end_threshold - min(oplus->end_threshold, CHARGE_CTRL_DELTA_SOC);

	if (percent >= oplus->end_threshold)
		oplus->threshold_hold = true;
	else if (percent < resume)
		oplus->threshold_hold = false;

	return 0;
}

/*
 * Called with @battmgr->lock held. Tell the firmware whether to charge
 * when the host's decision changed. Returns whether it did.
 */
static bool qcom_battmgr_oplus_follow_policy(struct qcom_battmgr *battmgr)
{
	bool charging;

	qcom_battmgr_oplus_update_hold(battmgr);
	charging = !qcom_battmgr_oplus_charge_held(battmgr);
	if (charging == battmgr->oplus.charging)
		return false;

	return !qcom_battmgr_oplus_set_charging(battmgr);
}

/*
 * Inhibiting the charge disables only the charging of the battery: the buck
 * keeps its input and its limit and powers the system, as the stock kernel
 * holds a charge (oplus_chg_plc.c, the buck mode: charging disabled, input
 * kept). Forcing a discharge suspends the input as well. A direct charger
 * finds the charge held through the battery status and stops.
 */
static int qcom_battmgr_oplus_set_behaviour(struct qcom_battmgr *battmgr, int behaviour)
{
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;
	enum power_supply_charge_behaviour old;
	bool resume = false;
	int ret = 0;

	if (behaviour < 0 || behaviour >= BITS_PER_TYPE(u8) ||
	    !(OPLUS_SM8750_BEHAVIOURS & BIT(behaviour)))
		return -EINVAL;

	mutex_lock(&battmgr->lock);
	old = oplus->behaviour;
	oplus->behaviour = behaviour;
	if (behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE &&
	    old != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
		ret = qcom_battmgr_oplus_set_input_limit(battmgr, 0);
		if (!ret)
			oplus->input_suspended = true;
	} else if (old == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE &&
		   behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
		/*
		 * A limit alone keeps a suspended input suspended: lift the
		 * vote first, as the stock kernel resumes it; the charging
		 * worker then ramps the input.
		 */
		ret = qcom_battmgr_oplus_set_input_limit(battmgr, U32_MAX);
		if (!ret) {
			oplus->input_suspended = false;
			resume = true;
		}
	}
	if (!ret)
		ret = qcom_battmgr_oplus_set_charging(battmgr);
	if (ret && !resume)
		oplus->behaviour = old;
	mutex_unlock(&battmgr->lock);

	if (resume)
		schedule_work(&battmgr->oplus_charging_work);
	power_supply_changed(battmgr->bat_psy);

	return ret;
}

static int qcom_battmgr_oplus_set_threshold(struct qcom_battmgr *battmgr,
					    enum power_supply_property psp, int value)
{
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;

	if (value < 0 || value > 100)
		return -EINVAL;
	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD && !value)
		return -EINVAL;

	mutex_lock(&battmgr->lock);
	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD)
		WRITE_ONCE(oplus->start_threshold, value);
	else
		WRITE_ONCE(oplus->end_threshold, value);
	qcom_battmgr_oplus_follow_policy(battmgr);
	mutex_unlock(&battmgr->lock);

	power_supply_changed(battmgr->bat_psy);

	return 0;
}

/*
 * A charger driver's own charge current and voltage limits, as the stock
 * HAL sets them for a firmware without SOCCP: the current through the
 * charge control limit, in uA, and the voltage through the maximum battery
 * voltage, in mV. A current of 0 or less lifts the driver's limit.
 */
static int qcom_battmgr_bat_oplus_set(struct qcom_battmgr *battmgr,
				      enum power_supply_property psp,
				      const union power_supply_propval *pval)
{
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		mutex_lock(&battmgr->lock);
		battmgr->charge_limit.host_ua = max(pval->intval, 0);
		ret = qcom_battmgr_apply_charge_limit(battmgr);
		mutex_unlock(&battmgr->lock);
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		if (pval->intval < 3500000 || pval->intval > 4700000)
			return -EINVAL;
		mutex_lock(&battmgr->lock);
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
						    BATT_VOLT_MAX, pval->intval / 1000);
		if (!ret)
			battmgr->oplus.voltage_mv = pval->intval / 1000;
		mutex_unlock(&battmgr->lock);
		return ret;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return qcom_battmgr_oplus_set_behaviour(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return qcom_battmgr_oplus_set_threshold(battmgr, psp, pval->intval);
	default:
		return -EINVAL;
	}
}

static int qcom_battmgr_bat_oplus_set_property(struct power_supply *psy,
					       enum power_supply_property psp,
					       const union power_supply_propval *pval)
{
	return qcom_battmgr_bat_oplus_set(power_supply_get_drvdata(psy), psp, pval);
}

static const struct power_supply_desc oplus_sm8750_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = oplus_sm8750_bat_props,
	.num_properties = ARRAY_SIZE(oplus_sm8750_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_oplus_set_property,
	.property_is_writeable = qcom_battmgr_bat_oplus_is_writeable,
	.charge_behaviours = OPLUS_SM8750_BEHAVIOURS,
};

/*
 * The OnePlus Kaanapali firmware stores a charge limit sent with
 * BATTMGR_CHG_CTRL_LIMIT_EN in PMIC SDAM and loads it again at every boot,
 * where it stops the stock OS charging too, which never clears it. The
 * host keeps the thresholds and the charge behaviour instead, as on SM8750,
 * and holds the charge through the Oplus charging enable.
 */
static const enum power_supply_property oplus_kaanapali_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int qcom_battmgr_bat_kaanapali_is_writeable(struct power_supply *psy,
						   enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return 1;
	default:
		return 0;
	}
}

static int qcom_battmgr_bat_kaanapali_set_property(struct power_supply *psy,
						   enum power_supply_property psp,
						   const union power_supply_propval *pval)
{
	if (!qcom_battmgr_bat_kaanapali_is_writeable(psy, psp))
		return -EINVAL;

	return qcom_battmgr_bat_oplus_set(power_supply_get_drvdata(psy), psp, pval);
}

static const struct power_supply_desc oplus_kaanapali_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = oplus_kaanapali_bat_props,
	.num_properties = ARRAY_SIZE(oplus_kaanapali_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_kaanapali_set_property,
	.property_is_writeable = qcom_battmgr_bat_kaanapali_is_writeable,
	.charge_behaviours = OPLUS_SM8750_BEHAVIOURS,
};

/*
 * With a pack gauge the gauge's power supply is the battery, and the
 * firmware's own battery, which only forwards the gauge's measurements, is
 * not registered: the charger's state and controls go onto the gauge's
 * battery, as other charge controls go onto a battery they do not measure.
 */
static const enum power_supply_property oplus_sm8750_gauge_ext_props[] = {
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int qcom_battmgr_gauge_ext_get(struct power_supply *psy,
				      const struct power_supply_ext *ext, void *data,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	return qcom_battmgr_bat_get(data, psp, val);
}

static int qcom_battmgr_gauge_ext_set(struct power_supply *psy,
				      const struct power_supply_ext *ext, void *data,
				      enum power_supply_property psp,
				      const union power_supply_propval *val)
{
	return qcom_battmgr_bat_oplus_set(data, psp, val);
}

static int qcom_battmgr_gauge_ext_is_writeable(struct power_supply *psy,
					       const struct power_supply_ext *ext,
					       void *data,
					       enum power_supply_property psp)
{
	return qcom_battmgr_bat_oplus_is_writeable(psy, psp);
}

static const struct power_supply_ext oplus_sm8750_gauge_ext = {
	.name = "qcom-battmgr",
	.charge_behaviours = OPLUS_SM8750_BEHAVIOURS,
	.properties = oplus_sm8750_gauge_ext_props,
	.num_properties = ARRAY_SIZE(oplus_sm8750_gauge_ext_props),
	.get_property = qcom_battmgr_gauge_ext_get,
	.set_property = qcom_battmgr_gauge_ext_set,
	.property_is_writeable = qcom_battmgr_gauge_ext_is_writeable,
};

static int qcom_battmgr_ac_get_property(struct power_supply *psy,
					enum power_supply_property psp,
					union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->ac.online;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_ac_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_ac_psy_desc = {
	.name = "qcom-battmgr-ac",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = sc8280xp_ac_props,
	.num_properties = ARRAY_SIZE(sc8280xp_ac_props),
	.get_property = qcom_battmgr_ac_get_property,
};

static enum power_supply_usb_type qcom_battmgr_oplus_usb_type(u32 type)
{
	/* Oplus firmware uses the USB type numbers of its Android kernel. */
	if (type <= POWER_SUPPLY_USB_TYPE_PD_PPS)
		return type;
	switch (type) {
	case 9:
		return POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID;
	case 17: /* PD SDP */
		return POWER_SUPPLY_USB_TYPE_PD;
	case 0x80: /* HVDCP */
	case 0x81: /* HVDCP 3 */
	case 0x82: /* HVDCP 3.5 */
		return POWER_SUPPLY_USB_TYPE_DCP;
	default:
		return POWER_SUPPLY_USB_TYPE_UNKNOWN;
	}
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_oplus_get(struct qcom_battmgr *battmgr, int property, u32 *value)
{
	int ret;

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_GET, property, 0);
	if (!ret)
		*value = battmgr->oplus.value;

	return ret;
}

/*
 * The Kaanapali and SM8750 Oplus firmwares charge only as the host tells
 * them to: the host enables charging and sets the input limit. Kaanapali
 * takes these through the Oplus properties; SM8750, which runs the charger
 * on the ADSP rather than the SOCCP, through the battery and USB ones, as
 * the stock HAL does for a firmware without SOCCP.
 */
static bool qcom_battmgr_oplus_host_charging(struct qcom_battmgr *battmgr)
{
	return battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
	       battmgr->variant == OPLUS_BATTMGR_SM8750;
}

/* Called with @battmgr->lock held. Enable charging unless the host holds it. */
static int qcom_battmgr_oplus_set_charging(struct qcom_battmgr *battmgr)
{
	bool charging = !qcom_battmgr_oplus_charge_held(battmgr);
	int ret;

	if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
						    BATT_OPLUS_CHG_EN, charging);
	else
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
						    OPLUS_CHG_EN, charging);
	if (!ret)
		battmgr->oplus.charging = charging;

	return ret;
}

/*
 * Called with @battmgr->lock held. 0 suspends the input and U32_MAX lifts the
 * vote; other limits leave a suspended input suspended.
 */
static int qcom_battmgr_oplus_set_input_limit(struct qcom_battmgr *battmgr, u32 limit_ua)
{
	if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		return qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
						     USB_INPUT_CURR_LIMIT, limit_ua);

	return qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
					     OPLUS_USB_INPUT_CURRENT_LIMIT, limit_ua);
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_oplus_set_pdo(struct qcom_battmgr *battmgr, u32 mv)
{
	if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		return qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
						     BATT_OPLUS_SET_PDO, mv);

	return qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
					     OPLUS_SET_PDO, mv);
}

/* Called with @battmgr->lock held. The firmware's own charger type number. */
static int qcom_battmgr_oplus_charger_type(struct qcom_battmgr *battmgr, u32 *type)
{
	int ret;

	if (battmgr->variant != OPLUS_BATTMGR_SM8750)
		return qcom_battmgr_oplus_get(battmgr, OPLUS_USB_TYPE, type);

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ADAP_TYPE, 0);
	if (!ret)
		*type = battmgr->oplus.value;

	return ret;
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_oplus_vbus_collapsed(struct qcom_battmgr *battmgr, u32 *collapsed)
{
	int ret;

	if (battmgr->variant != OPLUS_BATTMGR_SM8750)
		return qcom_battmgr_oplus_get(battmgr, OPLUS_USB_VBUS_COLLAPSE_STATUS, collapsed);

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					    USB_VBUS_COLLAPSE_STATUS, 0);
	if (!ret)
		*collapsed = battmgr->oplus.value;

	return ret;
}

static const u8 sm8350_usb_prop_map[] = {
	[POWER_SUPPLY_PROP_ONLINE] = USB_ONLINE,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = USB_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = USB_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = USB_CURR_NOW,
	[POWER_SUPPLY_PROP_CURRENT_MAX] = USB_CURR_MAX,
	[POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT] = USB_INPUT_CURR_LIMIT,
	[POWER_SUPPLY_PROP_USB_TYPE] = USB_ADAP_TYPE,
};

static int qcom_battmgr_usb_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_usb_prop_map))
		return -EINVAL;

	prop = sm8350_usb_prop_map[psp];
	/* Oplus firmware reports the actual cable classification separately. */
	if ((battmgr->variant == OPLUS_BATTMGR_SM8550 ||
	     battmgr->variant == OPLUS_BATTMGR_SM8750) &&
	    psp == POWER_SUPPLY_PROP_USB_TYPE)
		prop = USB_ADAP_TYPE;

	mutex_lock(&battmgr->lock);
	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI &&
	    psp == POWER_SUPPLY_PROP_USB_TYPE) {
		u32 type;

		ret = qcom_battmgr_oplus_get(battmgr, OPLUS_USB_TYPE, &type);
		if (!ret)
			battmgr->usb.usb_type = qcom_battmgr_oplus_usb_type(type);
	} else {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, prop, 0);
	}
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_usb_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	/* Only with a pack gauge, which measures the battery's status. */
	if (psp == POWER_SUPPLY_PROP_STATUS) {
		ret = qcom_battmgr_bat_oplus_update(battmgr, psp);
		if (!ret)
			val->intval = battmgr->status.status;
		return ret;
	}

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_usb_sm8350_update(battmgr, psp);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->usb.online;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->usb.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->usb.voltage_max;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->usb.current_now;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = battmgr->usb.current_max;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = battmgr->usb.current_limit;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = battmgr->usb.usb_type;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int qcom_battmgr_usb_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	return (battmgr->variant == QCOM_BATTMGR_SM8550 ||
		battmgr->variant == OPLUS_BATTMGR_SM8550 ||
		battmgr->variant == OPLUS_BATTMGR_SM8750 ||
		battmgr->variant == OPLUS_BATTMGR_KAANAPALI) &&
	       psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

/*
 * The charger firmware applies a host input limit only to SDP, CDP and PD
 * sources; it starts an SDP at 100 mA until the gadget is configured.
 * Zero suspends the buck input and -1 restores its automatic limit for
 * any source, including DCP when an external direct charger owns charging.
 *
 * The Kaanapali Oplus firmware takes the host's vote through its own
 * property, for every charger type. Zero suspends the buck input there
 * too. The firmware has no automatic limit of its own, so the driver keeps
 * one: -1 resumes the input and ramps it back to the limit of the attached
 * charger type. A positive limit holds until the next plug event.
 */
static int qcom_battmgr_usb_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	u32 limit = pval->intval < 0 ? UINT_MAX : pval->intval;
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	if (!qcom_battmgr_usb_is_writeable(psy, psp))
		return -EINVAL;

	if (qcom_battmgr_oplus_host_charging(battmgr)) {
		mutex_lock(&battmgr->lock);
		/* A forced discharge keeps the input suspended until it ends. */
		if (battmgr->oplus.behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
			mutex_unlock(&battmgr->lock);
			return 0;
		}
		/* So does a connector too hot for any input. */
		if (battmgr->oplus.input_cut) {
			mutex_unlock(&battmgr->lock);
			return -EBUSY;
		}
		ret = 0;
		/* A limit alone keeps a suspended input suspended. */
		if (battmgr->oplus.input_suspended && limit && limit != U32_MAX)
			ret = qcom_battmgr_oplus_set_input_limit(battmgr, U32_MAX);
		if (!ret)
			ret = qcom_battmgr_oplus_set_input_limit(battmgr, limit);
		if (!ret)
			battmgr->oplus.input_suspended = !limit;
		mutex_unlock(&battmgr->lock);

		if (!ret && pval->intval < 0)
			schedule_work(&battmgr->oplus_charging_work);

		return ret;
	}

	if (pval->intval > 0) {
		ret = qcom_battmgr_usb_sm8350_update(battmgr, POWER_SUPPLY_PROP_USB_TYPE);
		if (ret)
			return ret;

		switch (battmgr->usb.usb_type) {
		case POWER_SUPPLY_USB_TYPE_SDP:
		case POWER_SUPPLY_USB_TYPE_CDP:
		case POWER_SUPPLY_USB_TYPE_PD:
			break;
		default:
			return -EINVAL;
		}
	}

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
					    USB_INPUT_CURR_LIMIT, limit);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static const enum power_supply_property sc8280xp_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sc8280xp_usb_props,
	.num_properties = ARRAY_SIZE(sc8280xp_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const enum power_supply_property sm8350_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

/*
 * With a pack gauge the battery reports what the gauge measures. The
 * charger reports whether it charges, Not charging while the host holds the
 * charge, as the firmware's battery would have.
 */
static const enum power_supply_property oplus_sm8750_gauge_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc sm8350_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm8350_usb_props,
	.num_properties = ARRAY_SIZE(sm8350_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.set_property = qcom_battmgr_usb_set_property,
	.property_is_writeable = qcom_battmgr_usb_is_writeable,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const struct power_supply_desc oplus_sm8750_gauge_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = oplus_sm8750_gauge_usb_props,
	.num_properties = ARRAY_SIZE(oplus_sm8750_gauge_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.set_property = qcom_battmgr_usb_set_property,
	.property_is_writeable = qcom_battmgr_usb_is_writeable,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const u8 sm8350_wls_prop_map[] = {
	[POWER_SUPPLY_PROP_ONLINE] = WLS_ONLINE,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = WLS_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = WLS_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = WLS_CURR_NOW,
	[POWER_SUPPLY_PROP_CURRENT_MAX] = WLS_CURR_MAX,
};

static int qcom_battmgr_wls_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_wls_prop_map))
		return -EINVAL;

	prop = sm8350_wls_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_WLS_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_wls_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_wls_sm8350_update(battmgr, psp);
	if (ret < 0)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->wireless.online;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->wireless.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->wireless.voltage_max;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->wireless.current_now;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = battmgr->wireless.current_max;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_wls_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_wls_psy_desc = {
	.name = "qcom-battmgr-wls",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = sc8280xp_wls_props,
	.num_properties = ARRAY_SIZE(sc8280xp_wls_props),
	.get_property = qcom_battmgr_wls_get_property,
};

static const enum power_supply_property sm8350_wls_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc sm8350_wls_psy_desc = {
	.name = "qcom-battmgr-wls",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = sm8350_wls_props,
	.num_properties = ARRAY_SIZE(sm8350_wls_props),
	.get_property = qcom_battmgr_wls_get_property,
};

static void qcom_battmgr_supplies_changed(struct qcom_battmgr *battmgr)
{
	struct power_supply *supplies[] = {
		battmgr->bat_psy, battmgr->ac_psy, battmgr->usb_psy, battmgr->wls_psy,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(supplies); i++)
		if (supplies[i])
			power_supply_changed(supplies[i]);
}

static void qcom_battmgr_notification(struct qcom_battmgr *battmgr,
				      const struct qcom_battmgr_message *msg,
				      int len)
{
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);
	unsigned int notification;

	if (payload_len != sizeof(msg->notification)) {
		dev_warn(battmgr->dev, "ignoring notification with invalid length\n");
		return;
	}

	notification = le32_to_cpu(msg->notification);
	notification &= 0xff;

	/* Any event may be a source or OTG the boost must give way to. */
	if (READ_ONCE(battmgr->wls_boost_on))
		schedule_work(&battmgr->wls_boost_work);

	/* The Oplus events describe the USB input; supplies of it reread it. */
	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
	    battmgr->variant == OPLUS_BATTMGR_SM8750) {
		switch (notification) {
		case NOTIF_OPLUS_OTG_ENABLE:
		case NOTIF_OPLUS_OTG_DISABLE:
			battmgr->oplus.otg_state =
				notification == NOTIF_OPLUS_OTG_ENABLE;
			schedule_work(&battmgr->oplus_otg_work);
			if (battmgr->variant == OPLUS_BATTMGR_SM8750 &&
			    !battmgr->oplus.otg_state)
				schedule_work(&battmgr->oplus_cid_work);
			power_supply_changed(battmgr->usb_psy);
			return;
		case NOTIF_OPLUS_PLUGIN_IRQ:
			if (battmgr->variant == OPLUS_BATTMGR_SM8750)
				schedule_work(&battmgr->oplus_cid_work);
			fallthrough;
		case NOTIF_OPLUS_APSD_DONE:
		case NOTIF_OPLUS_PD_SOURCECAP_DONE:
			if (qcom_battmgr_oplus_host_charging(battmgr))
				schedule_work(&battmgr->oplus_charging_work);
			power_supply_changed(battmgr->usb_psy);
			return;
		case NOTIF_OPLUS_TYPEC_STATE_CHANGE:
		case NOTIF_OPLUS_POWER_ROLE_STATUS:
			if (battmgr->variant == OPLUS_BATTMGR_SM8750)
				schedule_work(&battmgr->oplus_cid_work);
			power_supply_changed(battmgr->usb_psy);
			return;
		case NOTIF_OPLUS_CID_DETECT:
			if (battmgr->variant == OPLUS_BATTMGR_SM8750)
				schedule_work(&battmgr->oplus_cid_work);
			return;
		case NOTIF_OPLUS_UFCS_DISABLE_MOS:
			return;
		}
	}

	if (qcom_battmgr_has_charge_hold(battmgr) && battmgr->bat_psy) {
		switch (notification) {
		case NOTIF_BAT_STATUS:
		case NOTIF_BAT_PROPERTY:
		case NOTIF_BAT_CHARGING_STATE:
			if (READ_ONCE(battmgr->hold_resending) ||
			    (!READ_ONCE(battmgr->charge_inhibited) &&
			     !READ_ONCE(battmgr->threshold_hold) &&
			     !qcom_battmgr_thresholds_kept(battmgr)))
				break;
			fallthrough;
		case NOTIF_USB_PROPERTY:
		case NOTIF_WLS_PROPERTY:
			/* USBIN suspend can generate its own USB notification. */
			if (!READ_ONCE(battmgr->force_discharge))
				mod_delayed_work(system_dfl_wq, &battmgr->hold_work, 0);
			break;
		}
	}

	switch (notification) {
	case NOTIF_BAT_INFO:
		battmgr->info.valid = false;
		fallthrough;
	case NOTIF_BAT_STATUS:
	case NOTIF_BAT_PROPERTY:
	case NOTIF_BAT_CHARGING_STATE:
		power_supply_changed(battmgr->bat_psy);
		break;
	case NOTIF_USB_PROPERTY:
		if (battmgr->variant == OPLUS_BATTMGR_SM8750)
			schedule_work(&battmgr->oplus_cid_work);
		power_supply_changed(battmgr->usb_psy);
		break;
	case NOTIF_WLS_PROPERTY:
		if (battmgr->wls_psy)
			power_supply_changed(battmgr->wls_psy);
		break;
	case NOTIF_XM_STATUS:
		if (battmgr->xm_auth && !battmgr->xm_authenticated)
			schedule_work(&battmgr->xm_auth_work);
		break;
	default:
		dev_err(battmgr->dev, "unknown notification: %#x\n", notification);
		break;
	}
}

static void qcom_battmgr_sc8280xp_strcpy(char *dest, const char *src)
{
	size_t len = src[0];

	/* Some firmware versions return Pascal-style strings */
	if (len < BATTMGR_STRING_LEN && len == strnlen(src + 1, BATTMGR_STRING_LEN - 1)) {
		memcpy(dest, src + 1, len);
		dest[len] = '\0';
	} else {
		strscpy(dest, src, BATTMGR_STRING_LEN);
	}
}

static unsigned int qcom_battmgr_sc8280xp_parse_technology(const char *chemistry)
{
	if ((!strncmp(chemistry, "LIO", 3)) ||
	    (!strncmp(chemistry, "OOI", 3)))
		return POWER_SUPPLY_TECHNOLOGY_LION;
	if (!strncmp(chemistry, "LIP", 3) ||
	    !strncmp(chemistry, "LiP", 3))
		return POWER_SUPPLY_TECHNOLOGY_LIPO;

	pr_err("Unknown battery technology '%s'\n", chemistry);
	return POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
}

static int qcom_battmgr_sc8280xp_convert_temp(int temperature)
{
	return DIV_ROUND_CLOSEST(temperature, 10);
}

/*
 * The charger supplies' online state comes from the battery status response,
 * and the firmware sends no notification of its own when it changes, so
 * announce the change here. A supply that is not registered yet announces its
 * state when it is.
 */
static void qcom_battmgr_sc8280xp_set_online(struct power_supply *psy,
					     bool *online, bool value)
{
	if (*online == value)
		return;

	*online = value;
	if (psy)
		power_supply_changed(psy);
}

static void qcom_battmgr_sc8280xp_callback(struct qcom_battmgr *battmgr,
					   const struct qcom_battmgr_message *resp,
					   size_t len)
{
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	unsigned int power_state;
	unsigned int source;
	unsigned int state;
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);

	if (payload_len < sizeof(__le32)) {
		dev_warn(battmgr->dev, "invalid payload length for %#x: %zd\n",
			 opcode, len);
		return;
	}

	switch (opcode) {
	case BATTMGR_REQUEST_NOTIFICATION:
		battmgr->error = 0;
		break;
	case BATTMGR_BAT_INFO:
		/* some firmware versions report an extra __le32 at the end of the payload */
		if (payload_len != sizeof(resp->info) &&
		    payload_len != (sizeof(resp->info) + sizeof(__le32))) {
			dev_warn(battmgr->dev,
				 "invalid payload length for battery information request: %zd\n",
				 payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->unit = le32_to_cpu(resp->info.power_unit);

		battmgr->info.present = true;
		battmgr->info.design_capacity = le32_to_cpu(resp->info.design_capacity) * 1000;
		battmgr->info.last_full_capacity = le32_to_cpu(resp->info.last_full_capacity) * 1000;
		battmgr->info.voltage_max_design = le32_to_cpu(resp->info.design_voltage) * 1000;
		battmgr->info.capacity_low = le32_to_cpu(resp->info.capacity_low) * 1000;
		battmgr->info.cycle_count = le32_to_cpu(resp->info.cycle_count);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.model_number, resp->info.model_number);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.serial_number, resp->info.serial_number);
		battmgr->info.technology = qcom_battmgr_sc8280xp_parse_technology(resp->info.battery_chemistry);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.oem_info, resp->info.oem_info);
		battmgr->info.day = resp->info.day;
		battmgr->info.month = resp->info.month;
		battmgr->info.year = le16_to_cpu(resp->info.year);
		break;
	case BATTMGR_BAT_STATUS:
		if (payload_len != sizeof(resp->status)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for battery status request: %zd\n",
				 payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->status.capacity = le32_to_cpu(resp->status.capacity) * 1000;
		battmgr->status.power_now = le32_to_cpu(resp->status.rate) * 1000;
		battmgr->status.voltage_now = le32_to_cpu(resp->status.battery_voltage) * 1000;
		battmgr->status.temperature = qcom_battmgr_sc8280xp_convert_temp(le32_to_cpu(resp->status.temperature));

		state = le32_to_cpu(resp->status.battery_state);
		power_state = le32_to_cpu(resp->status.power_state);
		if (state & BIT(0))
			battmgr->status.status = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (state & BIT(1))
			battmgr->status.status = POWER_SUPPLY_STATUS_CHARGING;
		else if ((power_state & BIT(0)) &&
			 battmgr->info.last_full_capacity &&
			 battmgr->status.capacity >= battmgr->info.last_full_capacity)
			battmgr->status.status = POWER_SUPPLY_STATUS_FULL;
		else
			battmgr->status.status = POWER_SUPPLY_STATUS_NOT_CHARGING;

		source = le32_to_cpu(resp->status.charging_source);
		qcom_battmgr_sc8280xp_set_online(battmgr->ac_psy, &battmgr->ac.online,
						 source == BATTMGR_CHARGING_SOURCE_AC);
		qcom_battmgr_sc8280xp_set_online(battmgr->usb_psy, &battmgr->usb.online,
						 source == BATTMGR_CHARGING_SOURCE_USB);
		qcom_battmgr_sc8280xp_set_online(battmgr->wls_psy, &battmgr->wireless.online,
						 source == BATTMGR_CHARGING_SOURCE_WIRELESS);
		if (battmgr->info.last_full_capacity != 0) {
			/*
			 * 100 * battmgr->status.capacity can overflow a 32bit
			 * unsigned integer. FW readings are in m{W/A}h, which
			 * are multiplied by 1000 converting them to u{W/A}h,
			 * the format the power_supply API expects.
			 * To avoid overflow use the original value for dividend
			 * and convert the divider back to m{W/A}h, which can be
			 * done without any loss of precision.
			 */
			battmgr->status.percent =
				(100 * le32_to_cpu(resp->status.capacity)) /
				(battmgr->info.last_full_capacity / 1000);
		} else {
			/*
			 * Let the sysfs handler know no data is available at
			 * this time.
			 */
			battmgr->status.percent = (unsigned int)-1;
		}
		break;
	case BATTMGR_BAT_DISCHARGE_TIME:
		battmgr->status.discharge_time = le32_to_cpu(resp->time);
		break;
	case BATTMGR_BAT_CHARGE_TIME:
		battmgr->status.charge_time = le32_to_cpu(resp->time);
		break;
	case BATTMGR_CHG_CTRL_LIMIT_EN:
		battmgr->error = 0;
		break;
	default:
		dev_warn(battmgr->dev, "unknown message %#x\n", opcode);
		break;
	}

	complete(&battmgr->ack);
}

static void qcom_battmgr_sm8350_callback(struct qcom_battmgr *battmgr,
					 const struct qcom_battmgr_message *resp,
					 size_t len)
{
	unsigned int property;
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);
	unsigned int val;

	if (payload_len < sizeof(__le32)) {
		dev_warn(battmgr->dev, "invalid payload length for %#x: %zd\n",
			 opcode, len);
		return;
	}

	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI &&
	    opcode == BATTMGR_OPLUS_GAUGE_BUFFER) {
		const struct qcom_battmgr_oplus_buffer_response *buffer = (const void *)resp;
		unsigned int i;
		u32 size;

		size = len == sizeof(*buffer) ? le32_to_cpu(buffer->data_size) : 0;
		if (size < sizeof(battmgr->oplus.gauge) || size > sizeof(buffer->data)) {
			battmgr->error = -ENODATA;
			goto out_complete;
		}
		for (i = 0; i < OPLUS_GAUGE_WORDS; i++)
			battmgr->oplus.gauge[i] = le32_to_cpu(buffer->data[i]);
		battmgr->error = 0;
		goto out_complete;
	}

	if ((battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
	     battmgr->variant == OPLUS_BATTMGR_SM8750) &&
	    opcode == BATTMGR_OPLUS_READ_BUFFER) {
		const struct qcom_battmgr_oplus_buffer_response *buffer = (const void *)resp;
		unsigned int i;
		u32 size;

		if (len != sizeof(*buffer)) {
			battmgr->error = -ENODATA;
			goto out_complete;
		}
		size = le32_to_cpu(buffer->data_size);
		if (size < (2 + OPLUS_SOURCE_PDOS) * sizeof(__le32) ||
		    size > sizeof(buffer->data)) {
			battmgr->error = -ENODATA;
			goto out_complete;
		}
		for (i = 0; i < OPLUS_SOURCE_PDOS; i++)
			battmgr->oplus.source_pdos[i] = le32_to_cpu(buffer->data[i + 2]);
		battmgr->error = 0;
		goto out_complete;
	}

	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI) {
		switch (opcode) {
		case BATTMGR_OPLUS_PROPERTY_SET:
		case BATTMGR_OPLUS_PROPERTY_GET:
			property = le32_to_cpu(resp->intval.property);
			if (payload_len != sizeof(resp->intval)) {
				dev_warn(battmgr->dev,
					"invalid payload length for %#x request: %zd\n",
					property, payload_len);
				battmgr->error = -ENODATA;
				return;
			}

			battmgr->error = le32_to_cpu(resp->intval.result);
			if (battmgr->error)
				goto out_complete;

			if (opcode == BATTMGR_OPLUS_PROPERTY_GET)
				battmgr->oplus.value = le32_to_cpu(resp->intval.value);

			goto out_complete;
		}
	}

	switch (opcode) {
	case BATTMGR_BAT_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if ((battmgr->variant == XIAOMI_BATTMGR_SM8350 ||
		     battmgr->variant == XIAOMI_BATTMGR_SM8475) &&
		    property > BATT_TEMP && property <= BATT_POWER_AVG + 1)
			property -= 1;
		if (property == BATT_MODEL_NAME) {
			if (payload_len != sizeof(resp->strval)) {
				dev_warn(battmgr->dev,
					 "invalid payload length for BATT_MODEL_NAME request: %zd\n",
					 payload_len);
				battmgr->error = -ENODATA;
				return;
			}
		} else {
			if (payload_len != sizeof(resp->intval)) {
				dev_warn(battmgr->dev,
					 "invalid payload length for %#x request: %zd\n",
					 property, payload_len);
				battmgr->error = -ENODATA;
				return;
			}

			battmgr->error = le32_to_cpu(resp->intval.result);
			if (battmgr->error)
				goto out_complete;
		}

		switch (property) {
		case BATT_STATUS:
			battmgr->status.status = le32_to_cpu(resp->intval.value);
			break;
		case BATT_HEALTH:
			battmgr->status.health = le32_to_cpu(resp->intval.value);
			break;
		case BATT_PRESENT:
			battmgr->info.present = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_TYPE:
			battmgr->info.charge_type = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CAPACITY:
			battmgr->status.percent = le32_to_cpu(resp->intval.value) / 100;
			break;
		case BATT_SOH:
			battmgr->status.soh_percent = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_OCV:
			battmgr->status.voltage_ocv = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_NOW:
			battmgr->status.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_MAX:
			battmgr->info.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CURR_NOW:
			/* Oplus firmware counts discharge as positive. */
			if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
			    battmgr->variant == OPLUS_BATTMGR_SM8750)
				battmgr->status.current_now = -le32_to_cpu(resp->intval.value); /* FG1 + FG2 */
			else
				battmgr->status.current_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_TEMP:
			val = le32_to_cpu(resp->intval.value);
			battmgr->status.temperature = DIV_ROUND_CLOSEST((int)val, 10);
			break;
		case BATT_TECHNOLOGY:
			battmgr->info.technology = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_COUNTER:
			battmgr->info.charge_count = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CYCLE_COUNT:
			battmgr->info.cycle_count = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_FULL_DESIGN:
			battmgr->info.design_capacity = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_FULL:
			battmgr->info.last_full_capacity = le32_to_cpu(resp->intval.value);
			break;
		case BATT_MODEL_NAME:
			strscpy(battmgr->info.model_number, resp->strval.model, BATTMGR_STRING_LEN);
			break;
		case BATT_TTF_AVG:
			battmgr->status.charge_time = le32_to_cpu(resp->intval.value);
			break;
		case BATT_TTE_AVG:
			battmgr->status.discharge_time = le32_to_cpu(resp->intval.value);
			break;
		case BATT_RESISTANCE:
			battmgr->status.resistance = le32_to_cpu(resp->intval.value);
			break;
		case BATT_POWER_NOW:
			battmgr->status.power_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_START_THR:
			battmgr->info.charge_ctrl_start = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_END_THR:
			battmgr->info.charge_ctrl_end = le32_to_cpu(resp->intval.value);
			break;
		case BATT_KAANAPALI_CHG_LIMIT_EN:
			battmgr->oplus.value = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_LIM_MAX:
			battmgr->charge_limit.max_ua = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_BAT_PROPERTY_SET:
	case BATTMGR_USB_PROPERTY_SET:
	case BATTMGR_WLS_PROPERTY_SET:
	case BATTMGR_XM_PROPERTY_SET:
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x: %zd\n",
				 opcode, payload_len);
			battmgr->error = -ENODATA;
			break;
		}

		/* The firmware acknowledges a write with a nonzero code on failure. */
		battmgr->error = le32_to_cpu(resp->intval.result);
		break;
	case BATTMGR_USB_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 property, payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			goto out_complete;

		switch (property) {
		case USB_ONLINE:
			val = le32_to_cpu(resp->intval.value);
			if (val && !battmgr->usb.online && battmgr->xm_auth)
				schedule_work(&battmgr->xm_auth_work);
			else if (!val)
				WRITE_ONCE(battmgr->xm_authenticated, false);
			battmgr->usb.online = val;
			break;
		case USB_VOLT_NOW:
			battmgr->usb.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case USB_VOLT_MAX:
			battmgr->usb.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case USB_CURR_NOW:
			battmgr->usb.current_now = le32_to_cpu(resp->intval.value);
			break;
		case USB_CURR_MAX:
			battmgr->usb.current_max = le32_to_cpu(resp->intval.value);
			break;
		case USB_INPUT_CURR_LIMIT:
			battmgr->usb.current_limit = le32_to_cpu(resp->intval.value);
			break;
		case USB_ADAP_TYPE:
			battmgr->oplus.value = le32_to_cpu(resp->intval.value);
			battmgr->usb.usb_type = qcom_battmgr_oplus_usb_type(battmgr->oplus.value);
			break;
		case USB_VBUS_COLLAPSE_STATUS:
		case USB_CID_STATUS:
			battmgr->oplus.value = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_WLS_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 property, payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			goto out_complete;

		switch (property) {
		case WLS_ONLINE:
			battmgr->wireless.online = le32_to_cpu(resp->intval.value);
			break;
		case WLS_VOLT_NOW:
			battmgr->wireless.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case WLS_VOLT_MAX:
			battmgr->wireless.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case WLS_CURR_NOW:
			battmgr->wireless.current_now = le32_to_cpu(resp->intval.value);
			break;
		case WLS_CURR_MAX:
			battmgr->wireless.current_max = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_REQUEST_NOTIFICATION:
	case BATTMGR_CHG_CTRL_LIMIT_EN:
		battmgr->error = 0;
		break;
	default:
		dev_warn(battmgr->dev, "unknown message %#x\n", opcode);
		break;
	}

out_complete:
	complete(&battmgr->ack);
}

/* Called with @battmgr->rx_lock held. */
static bool qcom_battmgr_expected(struct qcom_battmgr *battmgr,
				  const struct qcom_battmgr_message *resp, size_t len)
{
	u32 opcode = le32_to_cpu(resp->hdr.opcode);

	if (!battmgr->pending || opcode != battmgr->pending_opcode)
		return false;
	if (!qcom_battmgr_property_opcode(opcode))
		return true;

	return len >= sizeof(resp->hdr) + sizeof(resp->intval.property) &&
	       le32_to_cpu(resp->intval.property) == battmgr->pending_property;
}

static void qcom_battmgr_callback(const void *data, size_t len, void *priv)
{
	const struct pmic_glink_hdr *hdr = data;
	struct qcom_battmgr *battmgr = priv;
	unsigned int opcode = le32_to_cpu(hdr->opcode);
	unsigned long flags;

	if (opcode == BATTMGR_NOTIFICATION) {
		qcom_battmgr_notification(battmgr, data, len);
		return;
	}

	/* Drop a late reply to a timed-out request and unsolicited messages. */
	spin_lock_irqsave(&battmgr->rx_lock, flags);
	if (qcom_battmgr_expected(battmgr, data, len)) {
		if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
		    battmgr->variant == QCOM_BATTMGR_X1E80100)
			qcom_battmgr_sc8280xp_callback(battmgr, data, len);
		else
			qcom_battmgr_sm8350_callback(battmgr, data, len);
		battmgr->pending = false;
	}
	spin_unlock_irqrestore(&battmgr->rx_lock, flags);
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_apply_charge_limit(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_charge_limit *limit = &battmgr->charge_limit;
	bool held = qcom_battmgr_charge_held(battmgr);
	u32 limit_ua;
	int ret;

	/* The enable worker applies the state once the service is up. */
	if (!battmgr->service_up)
		return 0;

	/*
	 * A charge current of 0 holds the charge: the input stays on and
	 * carries the system, and the battery is neither charged nor used
	 * while the charger covers the load.
	 */
	if (held) {
		if (limit->held)
			return 0;
		limit_ua = 0;
		goto apply;
	}

	if (!limit->max_ua) {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
						    BATT_CHG_CTRL_LIM_MAX, 0);
		if (ret)
			return ret;
		if (!limit->max_ua)
			return -ENODATA;
	}

	limit_ua = limit->max_ua;
	if (limit->state)
		limit_ua = min(limit_ua, limit->levels_ua[limit->state - 1]);
	if (limit->host_ua)
		limit_ua = min(limit_ua, limit->host_ua);
	if (!limit->held && limit_ua == limit->applied_ua)
		return 0;

apply:
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
					    BATT_CHG_CTRL_LIM, limit_ua);
	if (ret) {
		dev_err(battmgr->dev, "failed to limit the charge current to %u uA: %d\n",
			limit_ua, ret);
		return ret;
	}

	limit->held = held;
	limit->applied_ua = limit_ua;

	return 0;
}

/*
 * Qualcomm's firmware stops applying the charge current limit when a source
 * is plugged in, once it has identified the source: a held charge then
 * charges while the host still reports it held. That happens after the
 * notifications of the plug, and nothing tells of it. The firmware still
 * holds the old limit and ignores the same limit sent again; a different
 * one makes it apply the limit. So while a source is attached and the host
 * holds the charge or limits its current, this work sends another limit and
 * then its own every CHARGE_LIMIT_RESEND: 0 before a limit, a small current
 * before a hold, for the fraction of a millisecond between the two. It runs
 * on each USB and wireless notification, on the battery's while a hold is
 * asked for or the thresholds are kept and it is not sending the limit every
 * CHARGE_LIMIT_RESEND already (each limit sent brings battery notifications,
 * which would run it again at once), and when the hold, the thresholds or
 * the limit change; it also follows the level against the floor while a hold
 * is asked for, and against the thresholds. Without a source, or with
 * nothing to keep, it does not run again by itself.
 */

static void qcom_battmgr_hold_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr, hold_work);
	struct qcom_battmgr_charge_limit *limit = &battmgr->charge_limit;
	bool online, resend = false, changed = false, keep, thresholds;

	mutex_lock(&battmgr->lock);
	/* The enable worker sends the limits when the service is back. */
	if (!battmgr->service_up) {
		WRITE_ONCE(battmgr->hold_resending, false);
		goto out_unlock;
	}

	/* A failed read keeps the state read before. */
	qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);
	if (battmgr->wls_psy)
		qcom_battmgr_request_property(battmgr, BATTMGR_WLS_PROPERTY_GET, WLS_ONLINE, 0);
	online = battmgr->usb.online || (battmgr->wls_psy && battmgr->wireless.online);

	thresholds = qcom_battmgr_thresholds_kept(battmgr);
	if ((battmgr->charge_inhibited || thresholds) &&
	    !qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CAPACITY, 0)) {
		if (battmgr->charge_inhibited)
			changed = qcom_battmgr_hold_floor_follow(battmgr, battmgr->status.percent);
		if (qcom_battmgr_threshold_follow(battmgr, battmgr->status.percent))
			changed = true;
	} else if (!thresholds && battmgr->threshold_hold) {
		changed = qcom_battmgr_threshold_follow(battmgr, battmgr->status.percent);
	}

	keep = online && (battmgr->charge_inhibited || battmgr->threshold_hold ||
			  limit->state || limit->host_ua);
	/* USB may report offline while the input is suspended. */
	resend = keep || battmgr->force_discharge;
	WRITE_ONCE(battmgr->hold_resending, resend);
	if (battmgr->force_discharge && qcom_battmgr_asus_set_usbin_suspend(battmgr, true))
		dev_err_ratelimited(battmgr->dev, "failed to suspend the USB input\n");
	if (keep) {
		u32 other = qcom_battmgr_charge_held(battmgr) ? CHARGE_LIMIT_OTHER_UA : 0;

		qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
					      BATT_CHG_CTRL_LIM, other);
		limit->applied_ua = 0;
		limit->held = false;
	}
	if ((keep || changed || (limit->held && !qcom_battmgr_charge_held(battmgr))) &&
	    qcom_battmgr_apply_charge_limit(battmgr)) {
		dev_err_ratelimited(battmgr->dev, "failed to send the charge limit again\n");
		resend |= limit->held;
	}

out_unlock:
	mutex_unlock(&battmgr->lock);

	if (resend)
		queue_delayed_work(system_dfl_wq, &battmgr->hold_work, CHARGE_LIMIT_RESEND);
	if (changed)
		power_supply_changed(battmgr->bat_psy);
}

static int qcom_battmgr_charge_get_max_state(struct thermal_cooling_device *cdev,
					     unsigned long *state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;

	*state = battmgr->charge_limit.num_levels;

	return 0;
}

static int qcom_battmgr_charge_get_cur_state(struct thermal_cooling_device *cdev,
					     unsigned long *state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;

	*state = battmgr->charge_limit.state;

	return 0;
}

static int qcom_battmgr_charge_set_cur_state(struct thermal_cooling_device *cdev,
					     unsigned long state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;
	int ret;

	if (state > battmgr->charge_limit.num_levels)
		return -EINVAL;

	mutex_lock(&battmgr->lock);
	battmgr->charge_limit.state = state;
	ret = qcom_battmgr_apply_charge_limit(battmgr);
	mutex_unlock(&battmgr->lock);
	if (!ret && state && qcom_battmgr_has_charge_hold(battmgr))
		mod_delayed_work(system_dfl_wq, &battmgr->hold_work, CHARGE_LIMIT_RESEND);

	return ret;
}

static const struct thermal_cooling_device_ops qcom_battmgr_charge_cooling_ops = {
	.get_max_state = qcom_battmgr_charge_get_max_state,
	.get_cur_state = qcom_battmgr_charge_get_cur_state,
	.set_cur_state = qcom_battmgr_charge_set_cur_state,
};

/*
 * A board that lists charge current limits gets a cooling device on the
 * pmic-glink node, so its thermal zones can throttle charging.
 */
static int qcom_battmgr_charge_limit_init(struct qcom_battmgr *battmgr)
{
	const char *prop = "qcom,charge-current-limits-microamp";
	struct qcom_battmgr_charge_limit *limit = &battmgr->charge_limit;
	struct thermal_cooling_device *cdev;
	struct device *dev = battmgr->dev;
	int count, i, ret;

	if (!device_property_present(dev, prop))
		return 0;

	count = device_property_count_u32(dev, prop);
	if (count <= 0)
		return dev_err_probe(dev, count ?: -EINVAL, "invalid %s\n", prop);

	limit->levels_ua = devm_kcalloc(dev, count, sizeof(*limit->levels_ua), GFP_KERNEL);
	if (!limit->levels_ua)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, prop, limit->levels_ua, count);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read %s\n", prop);

	for (i = 0; i < count; i++) {
		if (!limit->levels_ua[i] ||
		    (i && limit->levels_ua[i] >= limit->levels_ua[i - 1]))
			return dev_err_probe(dev, -EINVAL,
					     "%s must be positive and descending\n", prop);
	}

	limit->num_levels = count;

	cdev = devm_thermal_of_cooling_device_register(dev, 0, "qcom-battmgr-charge",
						       battmgr, &qcom_battmgr_charge_cooling_ops);
	if (IS_ERR(cdev))
		return dev_err_probe(dev, PTR_ERR(cdev),
				     "failed to register the charge cooling device\n");

	return 0;
}

static void qcom_battmgr_xm_auth_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, xm_auth_work);
	int ret;

	if (!battmgr->service_up)
		return;

	mutex_lock(&battmgr->lock);
	if (battmgr->xm_authenticated) {
		mutex_unlock(&battmgr->lock);
		return;
	}

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_XM_PROPERTY_SET,
					    XM_PROP_AUTHENTIC, 1);
	if (!ret)
		battmgr->xm_authenticated = true;
	mutex_unlock(&battmgr->lock);

	if (ret)
		dev_warn(battmgr->dev, "failed to report battery as authentic: %d\n", ret);
	else
		dev_dbg(battmgr->dev, "battery reported as authentic\n");
}

/*
 * Called with @battmgr->lock held. A charge limit that an earlier kernel
 * left in the Kaanapali firmware's SDAM holds the charge in every OS until
 * it is cleared: tell the user.
 */
static void qcom_battmgr_kaanapali_check_limit(struct qcom_battmgr *battmgr)
{
	int ret;

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
					    BATT_KAANAPALI_CHG_LIMIT_EN, 0);
	if (ret) {
		dev_dbg(battmgr->dev, "failed to read the firmware charge limit: %d\n", ret);
		return;
	}

	if (battmgr->oplus.value)
		dev_warn(battmgr->dev,
			 "the firmware keeps a charge limit in SDAM, which stops charging in any OS until cleared\n");
}

/*
 * Called with @battmgr->lock held. Whether the wireless boost may run now;
 * a read that fails counts as a no.
 */
static int qcom_battmgr_wls_boost_allowed(struct qcom_battmgr *battmgr)
{
	u32 in_status;

	if (!battmgr->service_up)
		return -ENODEV;
	/* OTG takes the same converter's current limit. */
	if (battmgr->oplus.otg_state || battmgr->oplus.otg_on)
		return -EBUSY;
	if (qcom_battmgr_oplus_get(battmgr, OPLUS_USB_IN_STATUS, &in_status))
		return -EIO;
	if (in_status)
		return -EBUSY;

	if (qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_TEMP, 0))
		return -EIO;
	if (battmgr->status.temperature >= WLS_BOOST_MAX_DECIDEGC) {
		dev_warn(battmgr->dev, "no wireless boost: battery at %d.%d degC\n",
			 battmgr->status.temperature / 10, battmgr->status.temperature % 10);
		return -ERANGE;
	}
	/* The gauge buffer read for the temperature has the cells too. */
	if (battmgr->oplus.series_cells &&
	    battmgr->oplus.gauge[OPLUS_GAUGE_CELL_MIN_MV] < WLS_BOOST_MIN_CELL_MV) {
		dev_warn(battmgr->dev, "no wireless boost: a cell at %u mV\n",
			 battmgr->oplus.gauge[OPLUS_GAUGE_CELL_MIN_MV]);
		return -ERANGE;
	}

	return 0;
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_wls_boost_off(struct qcom_battmgr *battmgr)
{
	battmgr->wls_boost_on = false;

	return qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
					     OPLUS_DC_BOOST_EN, 0);
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_wls_boost_set_voltage(struct qcom_battmgr *battmgr)
{
	u32 mv = (WLS_BOOST_MIN_UV + battmgr->wls_boost_sel * WLS_BOOST_STEP_UV) / 1000;

	return qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
					     OPLUS_DC_BOOST_VOLTAGE, mv);
}

static int qcom_battmgr_wls_boost_enable(struct regulator_dev *rdev)
{
	struct qcom_battmgr *battmgr = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&battmgr->lock);
	if (battmgr->wls_boost_sel < 0) {
		ret = -EINVAL;
		goto out;
	}

	ret = qcom_battmgr_wls_boost_allowed(battmgr);
	if (ret)
		goto out;

	ret = qcom_battmgr_wls_boost_set_voltage(battmgr);
	if (!ret && battmgr->wls_boost_ma)
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
						    OPLUS_DC_BOOST_CURRENT,
						    battmgr->wls_boost_ma);
	if (!ret) {
		/* On before the request: one that times out may have landed. */
		battmgr->wls_boost_on = true;
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
						    OPLUS_DC_BOOST_EN, 1);
	}
	if (ret)
		qcom_battmgr_wls_boost_off(battmgr);
out:
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_wls_boost_disable(struct regulator_dev *rdev)
{
	struct qcom_battmgr *battmgr = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_wls_boost_off(battmgr);
	/* A stopped firmware is turned off again when it is back. */
	if (!battmgr->service_up)
		ret = 0;
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_wls_boost_is_enabled(struct regulator_dev *rdev)
{
	struct qcom_battmgr *battmgr = rdev_get_drvdata(rdev);

	return READ_ONCE(battmgr->wls_boost_on);
}

static int qcom_battmgr_wls_boost_set_voltage_sel(struct regulator_dev *rdev,
						  unsigned int sel)
{
	struct qcom_battmgr *battmgr = rdev_get_drvdata(rdev);
	int ret = 0;

	mutex_lock(&battmgr->lock);
	battmgr->wls_boost_sel = sel;
	if (battmgr->wls_boost_on)
		ret = qcom_battmgr_wls_boost_set_voltage(battmgr);
	mutex_unlock(&battmgr->lock);

	return ret;
}

/* The firmware does not report the voltage: this is what the host set. */
static int qcom_battmgr_wls_boost_get_voltage_sel(struct regulator_dev *rdev)
{
	struct qcom_battmgr *battmgr = rdev_get_drvdata(rdev);

	return READ_ONCE(battmgr->wls_boost_sel);
}

static int qcom_battmgr_wls_boost_set_current_limit(struct regulator_dev *rdev,
						    int min_ua, int max_ua)
{
	struct qcom_battmgr *battmgr = rdev_get_drvdata(rdev);
	int ret = 0;

	mutex_lock(&battmgr->lock);
	battmgr->wls_boost_ma = max_ua / 1000;
	if (battmgr->wls_boost_on)
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
						    OPLUS_DC_BOOST_CURRENT,
						    battmgr->wls_boost_ma);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_wls_boost_get_current_limit(struct regulator_dev *rdev)
{
	struct qcom_battmgr *battmgr = rdev_get_drvdata(rdev);
	u32 ma = READ_ONCE(battmgr->wls_boost_ma);

	return ma ? ma * 1000 : -ENODATA;
}

static const struct regulator_ops qcom_battmgr_wls_boost_ops = {
	.enable = qcom_battmgr_wls_boost_enable,
	.disable = qcom_battmgr_wls_boost_disable,
	.is_enabled = qcom_battmgr_wls_boost_is_enabled,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_sel = qcom_battmgr_wls_boost_set_voltage_sel,
	.get_voltage_sel = qcom_battmgr_wls_boost_get_voltage_sel,
	.set_current_limit = qcom_battmgr_wls_boost_set_current_limit,
	.get_current_limit = qcom_battmgr_wls_boost_get_current_limit,
};

static const struct regulator_desc qcom_battmgr_wls_boost_desc = {
	.name = "wls-boost",
	.ops = &qcom_battmgr_wls_boost_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.min_uV = WLS_BOOST_MIN_UV,
	.uV_step = WLS_BOOST_STEP_UV,
	.n_voltages = WLS_BOOST_N_VOLTAGES,
};

/*
 * Stop the boost for a source or OTG, or take it as off once the firmware
 * stopped, and tell its consumer.
 */
static void qcom_battmgr_wls_boost_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr,
						    wls_boost_work);
	unsigned long event;

	mutex_lock(&battmgr->lock);
	event = battmgr->wls_boost_event;
	battmgr->wls_boost_event = 0;
	if (battmgr->wls_boost_on) {
		if (!battmgr->service_up) {
			battmgr->wls_boost_on = false;
			event = REGULATOR_EVENT_FAIL;
		} else if (qcom_battmgr_wls_boost_allowed(battmgr)) {
			qcom_battmgr_wls_boost_off(battmgr);
			event = REGULATOR_EVENT_FORCE_DISABLE;
		}
	}
	mutex_unlock(&battmgr->lock);

	if (!event)
		return;

	dev_warn(battmgr->dev, "wireless boost %s\n",
		 event == REGULATOR_EVENT_FAIL ?
		 "on as the charger firmware stopped" : "stopped");
	regulator_notifier_call_chain(battmgr->wls_boost, event, NULL);
}

static void qcom_battmgr_enable_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, enable_work);
	struct qcom_battmgr_enable_request req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_NOTIFY),
		.hdr.opcode = cpu_to_le32(BATTMGR_REQUEST_NOTIFICATION),
	};
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request(battmgr, &req, sizeof(req));
	if (ret)
		dev_err(battmgr->dev, "failed to request power notifications\n");

	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI) {
		u32 cid, in_status;

		ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET, OPLUS_USB_OTG_AP_ENABLE, 1);
		if (ret)
			dev_err(battmgr->dev, "failed to enable OTG control from AP\n");

		/*
		 * A sink attached before the service came up sent its OTG
		 * notification to nobody; a boost left by an earlier kernel
		 * stays on without one. Ask the port, and set the boost again:
		 * taken as on for a sink only, a stale one goes off unreported.
		 */
		battmgr->oplus.otg_state =
			!qcom_battmgr_oplus_get(battmgr, OPLUS_USB_CID_STATUS, &cid) &&
			cid == 1 &&
			!qcom_battmgr_oplus_get(battmgr, OPLUS_USB_IN_STATUS, &in_status) &&
			!in_status;
		battmgr->oplus.otg_on = battmgr->oplus.otg_state;
		schedule_work(&battmgr->oplus_otg_work);

		/*
		 * A boost left by an earlier kernel, or on over a firmware
		 * restart, which its consumer is told about.
		 */
		if (battmgr->wls_boost) {
			if (battmgr->wls_boost_on) {
				battmgr->wls_boost_event = REGULATOR_EVENT_FAIL;
				schedule_work(&battmgr->wls_boost_work);
			}
			if (qcom_battmgr_wls_boost_off(battmgr))
				dev_err(battmgr->dev, "failed to turn the wireless boost off\n");
		}

		qcom_battmgr_kaanapali_check_limit(battmgr);
	} else if (battmgr->variant == OPLUS_BATTMGR_SM8750) {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
						    USB_OTG_AP_ENABLE, 1);
		if (ret)
			dev_err(battmgr->dev, "failed to enable OTG control from AP\n");
		/*
		 * If a plug was already inserted before boot (CID asserted),
		 * wait for UCSI and pmic_glink_altmode PAN Enable to finish,
		 * then briefly cycle Type-C DISABLE -> DRP so any dock
		 * attached during early boot re-attaches cleanly with Linux
		 * listening and DP SVID armed.
		 */
		battmgr->oplus.value = 0;
		if (!battmgr->oplus.boot_reattached &&
		    !qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
						   USB_CID_STATUS, 0) &&
		    battmgr->oplus.value) {
			battmgr->oplus.boot_reattached = true;
			battmgr->oplus.src_probed = true;
			mod_delayed_work(system_dfl_wq, &battmgr->oplus_reattach_work,
					 2 * HZ);
		}
	}

	if (qcom_battmgr_oplus_host_charging(battmgr)) {
		/* A restarted firmware dropped the host's suspend votes. */
		battmgr->oplus.input_suspended = false;
		battmgr->oplus.input_cut = false;

		/*
		 * A charger plugged in before the service came up sent its
		 * PlugIn notification to nobody, so enable charging now.
		 */
		schedule_work(&battmgr->oplus_charging_work);
	}

	if (battmgr->charge_limit.num_levels || battmgr->charge_limit.host_ua ||
	    battmgr->charge_inhibited || battmgr->variant == ASUS_BATTMGR_AI2202) {
		/* A restarted firmware holds its defaults again. */
		battmgr->charge_limit.max_ua = 0;
		battmgr->charge_limit.applied_ua = 0;
		battmgr->charge_limit.held = false;
		if (battmgr->charge_limit.state || battmgr->charge_limit.host_ua ||
		    battmgr->charge_inhibited)
			qcom_battmgr_apply_charge_limit(battmgr);
	}
	/* And its own voltage limit. */
	battmgr->oplus.voltage_mv = 0;
	mutex_unlock(&battmgr->lock);

	if (battmgr->xm_auth)
		schedule_work(&battmgr->xm_auth_work);

	if (qcom_battmgr_oplus_host_charging(battmgr))
		mod_delayed_work(system_dfl_wq, &battmgr->oplus_poll_work, 0);
	if (battmgr->variant == ASUS_BATTMGR_AI2202)
		mod_delayed_work(system_dfl_wq, &battmgr->hold_work, 0);

	/*
	 * Until now every property read failed with -EAGAIN. Tell userspace
	 * that read the supplies before the firmware came up to read again.
	 */
	qcom_battmgr_supplies_changed(battmgr);
}

/*
 * Fixed Supply PDO flags (USB PD 3.x Table 6-9):
 *   bit 29: Dual-Role Power (partner accepts attaching to our SRC mode)
 *   bit 27: Unconstrained Power (wall-powered dock / monitor)
 *   bit 26: USB Communications Capable (hub/dock/monitor, not a wall charger)
 *   bit 25: Dual-Role Data
 *
 * Also require a >5 V fixed supply PDO (9 V / 15 V / 20 V PD pass-through)
 * so a 5 V USB-C PD laptop on AC power does not match and drop USB gadget
 * sessions.
 */
#define OPLUS_PDO_FIXED_DRP_USB	(BIT(29) | BIT(27) | BIT(26) | BIT(25))

static bool qcom_battmgr_oplus_is_drp_pd_dock(const u32 *pdos)
{
	unsigned int i;

	if ((pdos[0] >> 30) != 0 ||
	    (pdos[0] & OPLUS_PDO_FIXED_DRP_USB) != OPLUS_PDO_FIXED_DRP_USB)
		return false;

	for (i = 1; i < OPLUS_SOURCE_PDOS && pdos[i]; i++) {
		if ((pdos[i] >> 30) == 0 &&
		    ((pdos[i] >> 10) & 0x3ff) * 50 > 5000)
			return true;
	}

	return false;
}

#define OPLUS_TYPEC_REATTACH_DELAY_MS	30

/*
 * On OnePlus SM8750, the ADSP PD policy engine runs a 70 ms SNK-only SVID
 * probe on every PD 3.0 Sink attach, which beats any OPM DR_SWAP (deferred
 * by LPM's 125 ms idle timer) and latches VDMContractState = 2 (failed),
 * permanently blocking DisplayPort AltMode on wall-powered DRP docks/monitors.
 *
 * Briefly cycling Type-C DISABLE -> 30 ms -> SRC (right after ADSP's detach
 * handler finishes resetting PortRole to DRP at ~3 ms, and before the partner
 * re-attaches at ~125 ms) lets the dock attach with the tablet as SRC/DFP so
 * DP AltMode negotiates cleanly before the dock PR_SWAPs back to Sink for PD
 * charging. Restoring DRP afterward keeps future plugs working normally.
 */
static u32 qcom_battmgr_oplus_pd_9v_limit_ma(struct qcom_battmgr *battmgr);

static void qcom_battmgr_oplus_reattach_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr =
		container_of(work, struct qcom_battmgr, oplus_reattach_work.work);
	int ret;

	mutex_lock(&battmgr->lock);
	if (qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					  USB_CID_STATUS, 0) ||
	    !battmgr->oplus.value) {
		mutex_unlock(&battmgr->lock);
		return;
	}
	/*
	 * If a non-PD source (SuperVOOC/DCP wall charger or USB host PC) is
	 * already online at boot, leave it untouched so charging or USB gadget
	 * sessions are not interrupted. For PD sources, only cycle wall-powered
	 * DRP USB docks/monitors with >5 V PDOs (skip pure PD wall chargers and
	 * 5 V USB-C PD laptops on AC power). If nothing is online yet despite
	 * CID being asserted, a bus-powered OTG sink/hub is waiting for
	 * SRC/DRP after boot.
	 */
	if (!qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_ONLINE, 0) &&
	    battmgr->usb.online) {
		u32 type;

		if (!qcom_battmgr_oplus_charger_type(battmgr, &type)) {
			switch (qcom_battmgr_oplus_usb_type(type)) {
			case POWER_SUPPLY_USB_TYPE_PD:
			case POWER_SUPPLY_USB_TYPE_PD_DRP:
			case POWER_SUPPLY_USB_TYPE_PD_PPS: {
				const u32 *pdos = battmgr->oplus.source_pdos;

				if (!pdos[0])
					qcom_battmgr_oplus_pd_9v_limit_ma(battmgr);
				if (!qcom_battmgr_oplus_is_drp_pd_dock(pdos)) {
					mutex_unlock(&battmgr->lock);
					return;
				}
				break;
			}
			default:
				mutex_unlock(&battmgr->lock);
				return;
			}
		}
	}

	dev_dbg(battmgr->dev, "cycling Type-C DISABLE -> SRC -> DRP\n");
	battmgr->oplus.reattaching = true;
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
					    USB_TYPEC_MODE, 3);
	if (ret) {
		battmgr->oplus.reattaching = false;
		mutex_unlock(&battmgr->lock);
		dev_warn(battmgr->dev, "failed to disable Type-C for reattach: %d\n", ret);
		return;
	}
	mutex_unlock(&battmgr->lock);

	msleep(OPLUS_TYPEC_REATTACH_DELAY_MS);

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
					    USB_TYPEC_MODE, 2);
	mutex_unlock(&battmgr->lock);
	if (ret)
		dev_warn(battmgr->dev, "failed to set Type-C SRC mode: %d\n", ret);

	msleep(3500);

	mutex_lock(&battmgr->lock);
	qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
				      USB_TYPEC_MODE, 0);
	mutex_unlock(&battmgr->lock);

	/*
	 * If a SRC-only dumb wall charger was plugged in at boot, it ignored
	 * our SRC window; nudge DISABLE -> DRP once so Look4Connection re-arms.
	 */
	msleep(250);
	mutex_lock(&battmgr->lock);
	if (!battmgr->oplus.otg_state &&
	    !qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_CID_STATUS, 0) &&
	    battmgr->oplus.value &&
	    !qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_ONLINE, 0) &&
	    !battmgr->usb.online) {
		qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
					      USB_TYPEC_MODE, 3);
		mutex_unlock(&battmgr->lock);
		msleep(30);
		mutex_lock(&battmgr->lock);
		qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
					      USB_TYPEC_MODE, 0);
	}
	battmgr->oplus.reattaching = false;
	mutex_unlock(&battmgr->lock);
}

static void qcom_battmgr_oplus_cid_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr =
		container_of(work, struct qcom_battmgr, oplus_cid_work);

	mutex_lock(&battmgr->lock);
	if (!battmgr->oplus.reattaching &&
	    !qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_CID_STATUS, 0) &&
	    !battmgr->oplus.value) {
		if (battmgr->oplus.src_probed)
			dev_dbg(battmgr->dev, "Type-C unplugged, re-arming SRC probe\n");
		battmgr->oplus.src_probed = false;
		memset(battmgr->oplus.source_pdos, 0,
		       sizeof(battmgr->oplus.source_pdos));
	}
	mutex_unlock(&battmgr->lock);
}

/*
 * The stock charger stops the boost on a heavy discharge or a low cell
 * (oplus_chg_comm.c, the OTG checks); it reads them from its gauge.
 */
#define OPLUS_OTG_MAX_DISCHARGE_UA	3000000
#define OPLUS_OTG_MIN_CELL_MV		3400

/*
 * Called with @battmgr->lock held. Whether the boost may stay on: the
 * firmware asked for it, a sink and no source is attached, and the
 * battery, where its gauge reads, carries the load.
 */
static bool qcom_battmgr_oplus_otg_wanted(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;
	u32 cid, in_status;
	int ret;

	if (!oplus->otg_state) {
		oplus->otg_fault = false;
		return false;
	}

	/* Boosting against a source would drive into it. */
	if (qcom_battmgr_oplus_get(battmgr, OPLUS_USB_IN_STATUS, &in_status) || in_status)
		return false;
	if (qcom_battmgr_oplus_get(battmgr, OPLUS_USB_CID_STATUS, &cid) || cid != 1)
		return false;

	if (oplus->otg_fault)
		return false;
	if (!oplus->series_cells)
		return true;

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CURR_NOW, 0);
	if (ret)
		return oplus->otg_on;
	if (-battmgr->status.current_now > OPLUS_OTG_MAX_DISCHARGE_UA ||
	    oplus->gauge[OPLUS_GAUGE_CELL_MIN_MV] < OPLUS_OTG_MIN_CELL_MV) {
		dev_warn(battmgr->dev, "OTG stopped: %d uA from the battery, cell at %u mV\n",
			 -battmgr->status.current_now, oplus->gauge[OPLUS_GAUGE_CELL_MIN_MV]);
		oplus->otg_fault = true;
		return false;
	}

	return true;
}

/*
 * The firmware switches the port to source on its own when a sink comes,
 * but leaves VBUS off until the host enables the boost, and keeps it on
 * across a restarted kernel. Enable it only for a sink, never against a
 * source on the input, and turn it off for anything else.
 */
static void qcom_battmgr_oplus_otg_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, oplus_otg_work);
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;
	unsigned int set_op, boost_prop, vbus_prop;
	bool want;
	int ret;

	if (battmgr->variant == OPLUS_BATTMGR_SM8750) {
		set_op = BATTMGR_USB_PROPERTY_SET;
		boost_prop = USB_OTG_BOOST_CURRENT;
		vbus_prop = USB_OTG_VBUS_REGULATOR_ENABLE;
	} else {
		set_op = BATTMGR_OPLUS_PROPERTY_SET;
		boost_prop = OPLUS_USB_OTG_BOOST_CURRENT;
		vbus_prop = OPLUS_USB_OTG_VBUS_REGULATOR_ENABLE;
	}

	mutex_lock(&battmgr->lock);
	/* SM8750 follows the firmware's OTG notifications as they come. */
	if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		want = oplus->otg_state;
	else
		want = qcom_battmgr_oplus_otg_wanted(battmgr);
	/* OTG takes the converter from the wireless coil. */
	if (want && battmgr->wls_boost_on) {
		qcom_battmgr_wls_boost_off(battmgr);
		battmgr->wls_boost_event = REGULATOR_EVENT_FORCE_DISABLE;
		schedule_work(&battmgr->wls_boost_work);
	}

	if (want && !oplus->otg_on) {
		ret = qcom_battmgr_request_property(battmgr, set_op, boost_prop, 2000);
		if (ret)
			dev_warn(battmgr->dev, "failed to set OTG boost current: %d\n", ret);
	}

	ret = qcom_battmgr_request_property(battmgr, set_op, vbus_prop, want);
	if (ret) {
		dev_err(battmgr->dev, "failed to %s OTG VBUS: %d\n",
			want ? "enable" : "disable", ret);
		goto out;
	}
	if (want != oplus->otg_on)
		dev_info(battmgr->dev, "OTG boost %s\n", want ? "enabled" : "disabled");
	oplus->otg_on = want;

out:
	mutex_unlock(&battmgr->lock);
}

/*
 * The stock OnePlus SM8750 tablet budgets 10 W for a wall charger at 5 V
 * (oplus-chg-erhai-common.dtsi, input-power-mw), so 2 A, not the 3 A that
 * Kaanapali takes.
 */
#define OPLUS_SM8750_DCP_LIMIT_MA	2000

static u32 qcom_battmgr_oplus_input_limit_ma(struct qcom_battmgr *battmgr, u32 type)
{
	enum power_supply_usb_type usb_type = qcom_battmgr_oplus_usb_type(type);

	if (battmgr->variant == OPLUS_BATTMGR_SM8750) {
		switch (usb_type) {
		case POWER_SUPPLY_USB_TYPE_DCP:
		case POWER_SUPPLY_USB_TYPE_ACA:
		case POWER_SUPPLY_USB_TYPE_C:
		case POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID:
			return OPLUS_SM8750_DCP_LIMIT_MA;
		default:
			break;
		}
	}

	switch (usb_type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		return 1500;
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
		return 2000;
	case POWER_SUPPLY_USB_TYPE_DCP:
	case POWER_SUPPLY_USB_TYPE_ACA:
	case POWER_SUPPLY_USB_TYPE_C:
	case POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID:
		return battmgr->oplus.wall_max_ma;
	default:
		return 500;
	}
}

static const u32 qcom_battmgr_oplus_input_steps_ma[] = {
	500, 900, 1200, 1350, 1500, 1750, 2000, 2500, 3000,
};

/*
 * Stock limits a PD source to 9 V at 1.5 A, 13.5 W, less than the 5 V ramp
 * takes from a plain wall charger. Kaanapali draws what the source offers
 * at 9 V, up to the 3 A its buck takes at 5 V, and the stock 1.5 A when the
 * offer cannot be read. VBUS above 7.5 V counts as raised.
 */
#define OPLUS_PD_9V_LIMIT_MA		1500
#define OPLUS_PD_9V_MAX_MA		3000
#define OPLUS_PD_9V_MIN_UV		7500000

/* Called with @battmgr->lock held. */
static u32 qcom_battmgr_oplus_pd_9v_limit_ma(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oplus_buffer_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_OPLUS_READ_BUFFER),
		.data_size = cpu_to_le32(512),
	};
	u32 *pdos = battmgr->oplus.source_pdos;
	u32 pdo, offer_ma = 0;
	unsigned int i;
	int ret;

	if (battmgr->variant != OPLUS_BATTMGR_KAANAPALI &&
	    battmgr->variant != OPLUS_BATTMGR_SM8750)
		return OPLUS_PD_9V_LIMIT_MA;

	memset(pdos, 0, sizeof(battmgr->oplus.source_pdos));
	ret = qcom_battmgr_request(battmgr, &request, sizeof(request));
	if (ret) {
		dev_info(battmgr->dev, "PD source offer unreadable (%d), 9 V at %u mA\n",
			 ret, OPLUS_PD_9V_LIMIT_MA);
		return OPLUS_PD_9V_LIMIT_MA;
	}

	/* Fixed supply PDOs: type 0, voltage in 50 mV units, current in 10 mA. */
	for (i = 0; i < OPLUS_SOURCE_PDOS && pdos[i]; i++) {
		pdo = pdos[i];
		if (pdo >> 30 || ((pdo >> 10) & 0x3ff) * 50 != 9000)
			continue;
		offer_ma = (pdo & 0x3ff) * 10;
		break;
	}
	dev_info(battmgr->dev, "PD source PDOs %08x %08x %08x %08x %08x %08x %08x\n",
		 pdos[0], pdos[1], pdos[2], pdos[3], pdos[4], pdos[5], pdos[6]);
	if (offer_ma <= 500)
		return OPLUS_PD_9V_LIMIT_MA;

	return min(offer_ma, battmgr->oplus.pd_9v_max_ma);
}

/* A valid 5 V source reads above this even at no load. */
#define OPLUS_VBUS_VALID_UV		4500000

/*
 * A PD source stays at 5 V until the host asks for more, and the firmware
 * then holds the input near 0.9 A. Ask for the fixed 9 V PDO as the stock
 * kernel does: input at 500 mA, request 9 V, wait for VBUS to rise. A source
 * without 9 V stays at 5 V. Returns whether VBUS is at 9 V.
 *
 * Plug and unplug notifications can fire while VBUS is still down, so first
 * wait for the source; with the bus collapsed there is nothing to ask.
 */
/*
 * A connector being cooled needs no more than 5 V: as the stock charger does,
 * take the input down to 500 mA and ask the source for 5 V again. The input
 * then ramps at 5 V.
 */
static void qcom_battmgr_oplus_pd_5v(struct qcom_battmgr *battmgr)
{
	mutex_lock(&battmgr->lock);
	if (!qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_VOLT_NOW, 0) &&
	    battmgr->usb.voltage_now >= OPLUS_PD_9V_MIN_UV &&
	    !qcom_battmgr_oplus_set_input_limit(battmgr, 500000) &&
	    !qcom_battmgr_oplus_set_pdo(battmgr, 5000))
		dev_info(battmgr->dev, "connector cooled: PD source back at 5 V\n");
	mutex_unlock(&battmgr->lock);
}

static bool qcom_battmgr_oplus_pd_9v(struct qcom_battmgr *battmgr)
{
	bool raised = false, vbus = false;
	unsigned int i;
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_VOLT_NOW, 0);
	if (ret || battmgr->oplus.input_suspended)
		goto out;
	/* A repeated plug event finds the contract already raised. */
	raised = battmgr->usb.voltage_now >= OPLUS_PD_9V_MIN_UV;
	vbus = battmgr->usb.voltage_now >= OPLUS_VBUS_VALID_UV;
	if (raised)
		goto out;
	for (i = 0; i < 20 && !vbus; i++) {
		mutex_unlock(&battmgr->lock);
		msleep(100);
		mutex_lock(&battmgr->lock);
		if (battmgr->oplus.input_suspended)
			goto out;
		if (qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
						  USB_VOLT_NOW, 0))
			goto out;
		raised = battmgr->usb.voltage_now >= OPLUS_PD_9V_MIN_UV;
		vbus = raised || battmgr->usb.voltage_now >= OPLUS_VBUS_VALID_UV;
	}
	if (!vbus)
		goto out;
	if (raised)
		goto out;
	ret = qcom_battmgr_oplus_set_input_limit(battmgr, 500000);
	if (!ret)
		ret = qcom_battmgr_oplus_set_pdo(battmgr, 9000);
	mutex_unlock(&battmgr->lock);
	if (ret)
		return false;

	for (i = 0; i < 30 && !raised; i++) {
		msleep(100);
		mutex_lock(&battmgr->lock);
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
						    USB_VOLT_NOW, 0);
		raised = !ret && battmgr->usb.voltage_now >= OPLUS_PD_9V_MIN_UV;
		mutex_unlock(&battmgr->lock);
	}
	if (raised)
		return true;

	dev_info(battmgr->dev, "PD source stayed at %u uV, keeping 5 V\n",
		 battmgr->usb.voltage_now);
	mutex_lock(&battmgr->lock);
	/* A collapsed bus holds no contract to drop. */
	if (battmgr->usb.voltage_now >= OPLUS_VBUS_VALID_UV)
		qcom_battmgr_oplus_set_pdo(battmgr, 5000);
out:
	mutex_unlock(&battmgr->lock);
	return raised;
}

/*
 * Called with @battmgr->lock held. Caps @limit_ma, in mA, by the
 * connector's cooling state; 0 for no input. A state of no input suspends it, and the state below
 * lifts that vote again before the input ramps, as a limit alone keeps a
 * suspended input suspended.
 */
static int qcom_battmgr_oplus_cool_input(struct qcom_battmgr *battmgr, u32 *limit_ma)
{
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;
	u32 cap_ua;
	int ret;

	if (!oplus->input_state) {
		cap_ua = U32_MAX;
	} else {
		cap_ua = oplus->input_levels_ua[oplus->input_state - 1];
		*limit_ma = min(*limit_ma, cap_ua / 1000);
	}

	if (!cap_ua) {
		*limit_ma = 0;
		if (oplus->input_cut)
			return 0;
		ret = qcom_battmgr_oplus_set_input_limit(battmgr, 0);
		if (ret)
			return ret;
		oplus->input_cut = true;
		dev_warn(battmgr->dev, "connector too hot: input suspended\n");
		return 0;
	}

	if (oplus->input_cut) {
		ret = qcom_battmgr_oplus_set_input_limit(battmgr, U32_MAX);
		if (ret)
			return ret;
		oplus->input_cut = false;
		dev_info(battmgr->dev, "connector cooled: input resumed\n");
	}

	return 0;
}

static int qcom_battmgr_input_get_max_state(struct thermal_cooling_device *cdev,
					    unsigned long *state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;

	*state = battmgr->oplus.input_num_levels;

	return 0;
}

static int qcom_battmgr_input_get_cur_state(struct thermal_cooling_device *cdev,
					    unsigned long *state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;

	*state = READ_ONCE(battmgr->oplus.input_state);

	return 0;
}

/*
 * The charging work applies a new state: it tells the firmware whether to
 * charge, then caps or suspends the input and ramps it again.
 */
static int qcom_battmgr_input_set_cur_state(struct thermal_cooling_device *cdev,
					    unsigned long state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;
	bool changed;

	if (state > battmgr->oplus.input_num_levels)
		return -EINVAL;

	mutex_lock(&battmgr->lock);
	changed = state != battmgr->oplus.input_state;
	WRITE_ONCE(battmgr->oplus.input_state, state);
	mutex_unlock(&battmgr->lock);

	if (changed) {
		schedule_work(&battmgr->oplus_charging_work);
		power_supply_changed(battmgr->bat_psy);
	}

	return 0;
}

static const struct thermal_cooling_device_ops qcom_battmgr_input_cooling_ops = {
	.get_max_state = qcom_battmgr_input_get_max_state,
	.get_cur_state = qcom_battmgr_input_get_cur_state,
	.set_cur_state = qcom_battmgr_input_set_cur_state,
};

/*
 * The heat at the USB connector comes from the current through it, which
 * the input limit bounds and the charge current does not: on the Oplus
 * firmwares the host charges with, a board that lists input current limits
 * gets a cooling device that caps the input, down to suspending it.
 */
static int qcom_battmgr_input_limit_init(struct qcom_battmgr *battmgr)
{
	const char *prop = "oneplus,input-current-limits-microamp";
	struct qcom_battmgr_oplus *oplus = &battmgr->oplus;
	struct thermal_cooling_device *cdev;
	struct device *dev = battmgr->dev;
	int count, i, ret;

	if (!device_property_present(dev, prop))
		return 0;

	if (!qcom_battmgr_oplus_host_charging(battmgr) || battmgr->charge_limit.num_levels)
		return dev_err_probe(dev, -EINVAL, "unexpected %s\n", prop);

	count = device_property_count_u32(dev, prop);
	if (count <= 0)
		return dev_err_probe(dev, count ?: -EINVAL, "invalid %s\n", prop);

	oplus->input_levels_ua = devm_kcalloc(dev, count, sizeof(*oplus->input_levels_ua),
					      GFP_KERNEL);
	if (!oplus->input_levels_ua)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, prop, oplus->input_levels_ua, count);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read %s\n", prop);

	/* Descending; only the last may suspend the input. */
	for (i = 0; i < count; i++) {
		if ((!oplus->input_levels_ua[i] && i != count - 1) ||
		    (i && oplus->input_levels_ua[i] >= oplus->input_levels_ua[i - 1]))
			return dev_err_probe(dev, -EINVAL,
					     "%s must be descending, with 0 only last\n", prop);
	}

	oplus->input_num_levels = count;

	cdev = devm_thermal_of_cooling_device_register(dev, 0, "qcom-battmgr-input",
						       battmgr, &qcom_battmgr_input_cooling_ops);
	if (IS_ERR(cdev))
		return dev_err_probe(dev, PTR_ERR(cdev),
				     "failed to register the input cooling device\n");

	return 0;
}

/*
 * The firmware holds every source at 500 mA until the host raises the
 * limit. Ramp to the limit of the charger type as the stock kernel does:
 * one step at a time, stepping back once VBUS collapses or sags below
 * what the battery needs. A wall charger tells nothing of its capacity,
 * so it gets the top step and the ramp stops where it gives out.
 */
static int qcom_battmgr_oplus_ramp_input(struct qcom_battmgr *battmgr)
{
	const u32 *steps = qcom_battmgr_oplus_input_steps_ma;
	unsigned int min_uv, i;
	u32 cap_ma = U32_MAX;
	u32 type, collapsed;
	bool sagged = false;
	bool low;
	u32 limit_ma;
	int ret;

	mutex_lock(&battmgr->lock);
	/* The connector's state first: a suspended input may read offline. */
	ret = qcom_battmgr_oplus_cool_input(battmgr, &cap_ma);
	if (ret)
		goto out;
	if (!cap_ma) {
		/* No input: no 9 V on a connector too hot for it either. */
		mutex_unlock(&battmgr->lock);
		qcom_battmgr_oplus_pd_5v(battmgr);
		return 0;
	}
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);
	if (ret || !battmgr->usb.online)
		goto out;
	ret = qcom_battmgr_oplus_charger_type(battmgr, &type);
	if (ret)
		goto out;
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	if (ret)
		goto out;
	/* The stock AICL point follows the highest cell. */
	min_uv = (battmgr->oplus.series_cells ? battmgr->oplus.gauge[OPLUS_GAUGE_CELL_MAX_UV] :
		  battmgr->status.voltage_now) > 4100000 ? 4550000 : 4500000;
	mutex_unlock(&battmgr->lock);

	limit_ma = qcom_battmgr_oplus_input_limit_ma(battmgr, type);
	switch (qcom_battmgr_oplus_usb_type(type)) {
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
		mutex_lock(&battmgr->lock);
		low = battmgr->oplus.input_state;
		mutex_unlock(&battmgr->lock);
		if (low) {
			qcom_battmgr_oplus_pd_5v(battmgr);
			break;
		}
		if (qcom_battmgr_oplus_pd_9v(battmgr)) {
			bool need_src_probe = false;

			mutex_lock(&battmgr->lock);
			limit_ma = qcom_battmgr_oplus_pd_9v_limit_ma(battmgr);
			if (battmgr->variant == OPLUS_BATTMGR_SM8750 &&
			    !battmgr->oplus.src_probed &&
			    qcom_battmgr_oplus_is_drp_pd_dock(battmgr->oplus.source_pdos)) {
				battmgr->oplus.src_probed = true;
				need_src_probe = true;
			}
			mutex_unlock(&battmgr->lock);
			if (need_src_probe) {
				mod_delayed_work(system_dfl_wq,
						 &battmgr->oplus_reattach_work,
						 msecs_to_jiffies(200));
				return 0;
			}
			min_uv = OPLUS_PD_9V_MIN_UV;
			dev_info(battmgr->dev, "PD source at 9 V, input up to %u mA\n", limit_ma);
		}
		break;
	default:
		break;
	}
	limit_ma = min(limit_ma, cap_ma);
	/* The steps up to the limit, then the limit itself if it falls between. */
	for (i = 0; i < ARRAY_SIZE(qcom_battmgr_oplus_input_steps_ma) &&
		    (i == 0 || steps[i - 1] < limit_ma); i++) {
		mutex_lock(&battmgr->lock);
		if (battmgr->oplus.input_suspended)
			goto out;
		ret = qcom_battmgr_oplus_set_input_limit(battmgr,
							 min(steps[i], limit_ma) * 1000);
		mutex_unlock(&battmgr->lock);
		if (ret)
			return ret;

		msleep(50);

		mutex_lock(&battmgr->lock);
		ret = qcom_battmgr_oplus_vbus_collapsed(battmgr, &collapsed);
		if (!ret)
			ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
							    USB_VOLT_NOW, 0);
		if (ret)
			goto out;
		sagged = collapsed || battmgr->usb.voltage_now < min_uv;
		mutex_unlock(&battmgr->lock);
		if (sagged)
			break;
	}

	if (!sagged || i == 0)
		return 0;

	mutex_lock(&battmgr->lock);
	if (!battmgr->oplus.input_suspended)
		ret = qcom_battmgr_oplus_set_input_limit(battmgr, steps[i - 1] * 1000);
out:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static void qcom_battmgr_oplus_charging_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, oplus_charging_work);
	int ret;

	mutex_lock(&battmgr->lock);
	/* Shouldn't happen, PlugIn notification isn't sent when OTG Enable is sent. */
	if (battmgr->oplus.otg_state) {
		mutex_unlock(&battmgr->lock);
		return;
	}

	qcom_battmgr_oplus_update_hold(battmgr);
	ret = qcom_battmgr_oplus_set_charging(battmgr);
	if (!ret && battmgr->oplus.behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
		/* A plug event or a restarted firmware may have resumed it. */
		ret = qcom_battmgr_oplus_set_input_limit(battmgr, 0);
		if (!ret)
			battmgr->oplus.input_suspended = true;
		mutex_unlock(&battmgr->lock);
		if (ret)
			dev_err(battmgr->dev, "failed to suspend the input: %d\n", ret);
		return;
	}
	mutex_unlock(&battmgr->lock);
	if (ret) {
		dev_err(battmgr->dev, "failed to enable charging\n");
		return;
	}

	ret = qcom_battmgr_oplus_ramp_input(battmgr);
	if (ret)
		dev_err(battmgr->dev, "failed to set the input limit: %d\n", ret);
}

/*
 * The OnePlus SM8750 firmware sends no battery notification at all, not
 * even when the charge level or the status changes, so userspace learns of
 * a change only when it polls by itself. The stock kernel polls its gauge
 * every 5 s while charging (oplus_mms_gauge.c, CHARGE_UPDATE_INTERVAL):
 * do the same and report a change of the status, the level or the input.
 * The Kaanapali firmware does notify, but the host follows the charge
 * level against its thresholds there too.
 */
#define OPLUS_SM8750_POLL_ONLINE	(5 * HZ)
#define OPLUS_SM8750_POLL_OFFLINE	(30 * HZ)

/*
 * The battery voltage floor of the stock charger, oplus_spec,vbat_uv_thr_mv
 * and the lower vbat_charging_uv_thr_mv with a source attached: below it
 * the stock kernel runs the reported level down to 0 within minutes, for
 * Android to shut down. Shut down here at the floor, whatever the level: a
 * level that never falls, as a firmware without a gauge of its own
 * reports, would otherwise leave the battery to sag until the system
 * browns out. A few polls in a row keep a load step from tripping it, and
 * a reading below any working battery voltage is no measurement.
 */
#define OPLUS_SM8750_VBAT_FLOOR_UV		3300000
#define OPLUS_SM8750_VBAT_FLOOR_ONLINE_UV	3200000
#define OPLUS_SM8750_VBAT_VALID_UV		2500000
#define OPLUS_SM8750_VBAT_LOW_POLLS		3
#define OPLUS_SM8750_POLL_LOW			(5 * HZ)

static void qcom_battmgr_oplus_check_floor(struct qcom_battmgr *battmgr, bool online)
{
	unsigned int floor_uv, uv;
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	uv = battmgr->status.voltage_now;
	mutex_unlock(&battmgr->lock);
	if (ret)
		return;

	floor_uv = online ? OPLUS_SM8750_VBAT_FLOOR_ONLINE_UV : OPLUS_SM8750_VBAT_FLOOR_UV;
	if (uv < OPLUS_SM8750_VBAT_VALID_UV || uv >= floor_uv) {
		battmgr->vbat_low = 0;
		return;
	}

	if (++battmgr->vbat_low < OPLUS_SM8750_VBAT_LOW_POLLS) {
		dev_warn(battmgr->dev, "battery at %u mV, under the %u mV floor\n",
			 uv / 1000, floor_uv / 1000);
		return;
	}

	if (battmgr->vbat_poweroff)
		return;
	battmgr->vbat_poweroff = true;
	dev_crit(battmgr->dev, "battery at %u mV, under the %u mV floor: powering off\n",
		 uv / 1000, floor_uv / 1000);
	orderly_poweroff(true);
}

static void qcom_battmgr_oplus_poll_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr, oplus_poll_work);
	bool bat_changed, usb_changed, policy_changed;
	unsigned int usb_type;
	int status, percent;
	bool online, wls;

	/* The enable worker starts polling again when the service is back. */
	if (!battmgr->service_up)
		return;

	wls = qcom_battmgr_oplus_wls_online(battmgr);

	/* The battery under a running wireless boost, checked as it polls. */
	if (READ_ONCE(battmgr->wls_boost_on))
		schedule_work(&battmgr->wls_boost_work);

	if (qcom_battmgr_bat_oplus_update(battmgr, POWER_SUPPLY_PROP_STATUS) ||
	    qcom_battmgr_bat_sm8350_update(battmgr, POWER_SUPPLY_PROP_CAPACITY) ||
	    qcom_battmgr_usb_sm8350_update(battmgr, POWER_SUPPLY_PROP_ONLINE))
		goto out;

	/*
	 * The firmware may settle on a different adapter class after the
	 * notification that made us read it (BrickID first, SDP later on
	 * the same cable): read it again so the change reaches userspace.
	 * A failed read keeps the class read before.
	 */
	if (battmgr->usb.online)
		qcom_battmgr_usb_sm8350_update(battmgr, POWER_SUPPLY_PROP_USB_TYPE);

	mutex_lock(&battmgr->lock);
	/* The host keeps the charge thresholds: follow the charge level. */
	policy_changed = qcom_battmgr_oplus_follow_policy(battmgr);
	status = battmgr->status.status;
	percent = battmgr->status.percent;
	online = battmgr->usb.online;
	usb_type = battmgr->usb.usb_type;
	mutex_unlock(&battmgr->lock);

	usb_changed = online != battmgr->poll_online ||
		      usb_type != battmgr->poll_usb_type;
	bat_changed = usb_changed || policy_changed || status != battmgr->poll_status ||
		      percent != battmgr->poll_percent || wls != battmgr->poll_wls;
	battmgr->poll_status = status;
	battmgr->poll_percent = percent;
	battmgr->poll_online = online;
	battmgr->poll_wls = wls;
	battmgr->poll_usb_type = usb_type;

	if (usb_changed)
		power_supply_changed(battmgr->usb_psy);
	if (bat_changed)
		power_supply_changed(battmgr->bat_psy);

	/* The floor is the SM8750 stock charger's. */
	if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		qcom_battmgr_oplus_check_floor(battmgr, online);

	/* A Kaanapali boost follows a source that comes and a sink that goes. */
	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI &&
	    READ_ONCE(battmgr->oplus.otg_on))
		schedule_work(&battmgr->oplus_otg_work);

out:
	schedule_delayed_work(&battmgr->oplus_poll_work,
			      battmgr->vbat_low ? OPLUS_SM8750_POLL_LOW :
			      battmgr->poll_online || battmgr->poll_wls ||
			      READ_ONCE(battmgr->wls_boost_on) ||
			      (battmgr->variant == OPLUS_BATTMGR_KAANAPALI &&
			       READ_ONCE(battmgr->oplus.otg_on)) ?
			      OPLUS_SM8750_POLL_ONLINE :
						     OPLUS_SM8750_POLL_OFFLINE);
}

static void qcom_battmgr_pdr_notify(void *priv, int state)
{
	struct qcom_battmgr *battmgr = priv;
	unsigned long flags;

	if (state == SERVREG_SERVICE_STATE_UP) {
		battmgr->service_up = true;
		complete_all(&battmgr->service_ready);
		schedule_work(&battmgr->enable_work);
		return;
	}

	battmgr->service_up = false;
	if (READ_ONCE(battmgr->wls_boost_on))
		schedule_work(&battmgr->wls_boost_work);

	/* A restarted firmware has to be told again that the battery is genuine. */
	WRITE_ONCE(battmgr->xm_authenticated, false);

	/* A stopped firmware never answers: fail the waiter now. */
	spin_lock_irqsave(&battmgr->rx_lock, flags);
	if (battmgr->pending) {
		battmgr->error = -ENOTCONN;
		battmgr->pending = false;
		complete(&battmgr->ack);
	}
	spin_unlock_irqrestore(&battmgr->rx_lock, flags);
}

static const struct of_device_id qcom_battmgr_of_variants[] = {
	{ .compatible = "asus,ai2202-pmic-glink", .data = (void *)ASUS_BATTMGR_AI2202 },
	{ .compatible = "oneplus,sm8350-pmic-glink", .data = (void *)OPLUS_BATTMGR_SM8350 },
	{ .compatible = "oneplus,sm8550-pmic-glink", .data = (void *)OPLUS_BATTMGR_SM8550 },
	{ .compatible = "oneplus,sm8750-pmic-glink", .data = (void *)OPLUS_BATTMGR_SM8750 },
	{ .compatible = "qcom,glymur-pmic-glink", .data = (void *)QCOM_BATTMGR_X1E80100 },
	{ .compatible = "qcom,kaanapali-pmic-glink", .data = (void *)QCOM_BATTMGR_SM8550 },
	{ .compatible = "qcom,sc8180x-pmic-glink", .data = (void *)QCOM_BATTMGR_SC8280XP },
	{ .compatible = "qcom,sc8280xp-pmic-glink", .data = (void *)QCOM_BATTMGR_SC8280XP },
	{ .compatible = "qcom,sm8475-pmic-glink", .data = (void *)XIAOMI_BATTMGR_SM8475 },
	{ .compatible = "qcom,sm8550-pmic-glink", .data = (void *)QCOM_BATTMGR_SM8550 },
	{ .compatible = "qcom,x1e80100-pmic-glink", .data = (void *)QCOM_BATTMGR_X1E80100 },
	{ .compatible = "oneplus,kaanapali-pmic-glink", .data = (void *)OPLUS_BATTMGR_KAANAPALI },
	{ .compatible = "xiaomi,sm8350-pmic-glink", .data = (void *)XIAOMI_BATTMGR_SM8350 },
	{ .compatible = "xiaomi,sm8475-pmic-glink", .data = (void *)XIAOMI_BATTMGR_SM8475 },
	/* Unmatched devices falls back to QCOM_BATTMGR_SM8350 */
	{}
};

static char *qcom_battmgr_battery[] = { "battery" };

static void qcom_battmgr_cancel_work(void *data)
{
	cancel_work_sync(data);
}

static int qcom_battmgr_wls_boost_init(struct qcom_battmgr *battmgr)
{
	struct regulator_config config = {};
	struct regulator_init_data *init_data;
	struct device *dev = battmgr->dev;
	struct regulator_dev *rdev;
	struct device_node *np;
	int ret = 0;

	np = of_get_child_by_name(dev->of_node, "regulator-wls-boost");
	if (!np)
		return 0;

	battmgr->wls_boost_sel = -ENOTRECOVERABLE;

	init_data = of_get_regulator_init_data(dev, np, &qcom_battmgr_wls_boost_desc);
	if (!init_data) {
		ret = -ENOMEM;
		goto out;
	}
	/* Nothing goes to the firmware before the consumer asks. */
	init_data->constraints.apply_uV = false;

	config.dev = dev;
	config.driver_data = battmgr;
	config.init_data = init_data;
	config.of_node = np;

	INIT_WORK(&battmgr->wls_boost_work, qcom_battmgr_wls_boost_worker);

	rdev = devm_regulator_register(dev, &qcom_battmgr_wls_boost_desc, &config);
	if (IS_ERR(rdev)) {
		ret = dev_err_probe(dev, PTR_ERR(rdev),
				    "failed to register the wireless boost\n");
		goto out;
	}
	battmgr->wls_boost = rdev;

	/* After the regulator, so the work is gone before it. */
	ret = devm_add_action_or_reset(dev, qcom_battmgr_cancel_work,
				       &battmgr->wls_boost_work);
out:
	of_node_put(np);

	return ret;
}

/* Fail the requests to come: the client goes away right after this. */
static void qcom_battmgr_detach(void *data)
{
	struct qcom_battmgr *battmgr = data;

	guard(mutex)(&battmgr->send_lock);
	battmgr->detached = true;
}

static void qcom_battmgr_put_gauge(void *data)
{
	power_supply_put(data);
}

static void qcom_battmgr_put_fwnode(void *data)
{
	fwnode_handle_put(data);
}

static void qcom_battmgr_unreg_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

/* Poll at once when the wireless receiver comes or goes. */
static int qcom_battmgr_wls_notifier(struct notifier_block *nb,
				     unsigned long event, void *data)
{
	struct qcom_battmgr *battmgr = container_of(nb, struct qcom_battmgr, wls_nb);
	struct power_supply *psy = data;

	if (event == PSY_EVENT_PROP_CHANGED && dev_fwnode(&psy->dev) == battmgr->wls_rx)
		mod_delayed_work(system_dfl_wq, &battmgr->oplus_poll_work, 0);

	return NOTIFY_OK;
}

#if IS_ENABLED(CONFIG_I2C) && IS_ENABLED(CONFIG_OF_DYNAMIC)
static int qcom_battmgr_probe_gauge(struct device *dev)
{
	struct i2c_of_probe_cfg cfg = { .type = "fuel-gauge" };

	return i2c_of_probe_component(dev, &cfg, NULL);
}
#else
static int qcom_battmgr_probe_gauge(struct device *dev)
{
	return -ENODEV;
}
#endif

/*
 * Some boards carry a pack fuel gauge in place of the PMIC's, and their
 * firmware then reports a fixed battery state. One description serves
 * both, with the gauge marked to be probed: enable it if it answers, and
 * take the battery state from it.
 */
static int qcom_battmgr_get_gauge(struct qcom_battmgr *battmgr)
{
	struct device *dev = battmgr->dev;
	struct fwnode_handle *fwnode = dev_fwnode(dev->parent);
	struct device_node *np;
	struct power_supply *psy;
	bool fitted;
	int ret;

	if (!IS_ENABLED(CONFIG_I2C) || !IS_ENABLED(CONFIG_OF_DYNAMIC))
		return 0;

	np = of_parse_phandle(to_of_node(fwnode), "oneplus,fuel-gauge", 0);
	if (!np)
		return 0;

	/*
	 * A bus or a gauge driver that never comes must not keep the
	 * charger away: past the deferred probe timeout, go without.
	 */
	ret = qcom_battmgr_probe_gauge(dev);
	fitted = of_device_is_available(np);
	of_node_put(np);
	if (ret == -EPROBE_DEFER) {
		ret = driver_deferred_probe_check_state(dev);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(dev, "fuel gauge bus not available, not probed\n");
	}
	if (!fitted)
		return 0;

	psy = power_supply_get_by_reference(fwnode, "oneplus,fuel-gauge");
	if (IS_ERR_OR_NULL(psy)) {
		ret = psy ? PTR_ERR(psy) : driver_deferred_probe_check_state(dev);
		if (ret == -EPROBE_DEFER)
			return dev_err_probe(dev, ret, "fuel gauge not registered\n");
		dev_warn(dev, "fuel gauge fitted but not available: %d\n", ret);
		return 0;
	}

	ret = devm_add_action_or_reset(dev, qcom_battmgr_put_gauge, psy);
	if (ret)
		return ret;

	battmgr->gauge = psy;
	dev_info(dev, "battery measured by %s\n", psy->desc->name);

	return 0;
}

static void qcom_battmgr_gauge_unregister_ext(void *data)
{
	power_supply_unregister_extension(data, &oplus_sm8750_gauge_ext);
}

/* Make the pack gauge the battery that the charger supplies and controls. */
static int qcom_battmgr_gauge_battery(struct qcom_battmgr *battmgr,
				      struct power_supply_config *psy_cfg_supply)
{
	struct device *dev = battmgr->dev;
	int ret;

	ret = power_supply_register_extension(battmgr->gauge, &oplus_sm8750_gauge_ext,
					      dev, battmgr);
	if (ret)
		return dev_err_probe(dev, ret, "failed to extend the fuel gauge battery\n");

	ret = devm_add_action_or_reset(dev, qcom_battmgr_gauge_unregister_ext, battmgr->gauge);
	if (ret)
		return ret;

	battmgr->bat_psy = battmgr->gauge;
	battmgr->gauge_supplicant[0] = (char *)battmgr->gauge->desc->name;
	psy_cfg_supply->supplied_to = battmgr->gauge_supplicant;

	return 0;
}

static int qcom_battmgr_probe(struct auxiliary_device *adev,
			      const struct auxiliary_device_id *id)
{
	const struct power_supply_desc *psy_desc;
	struct power_supply_config psy_cfg_supply = {};
	struct power_supply_config psy_cfg = {};
	const struct of_device_id *match;
	struct qcom_battmgr *battmgr;
	struct device *dev = &adev->dev;
	int ret;

	battmgr = devm_kzalloc(dev, sizeof(*battmgr), GFP_KERNEL);
	if (!battmgr)
		return -ENOMEM;

	battmgr->dev = dev;
	auxiliary_set_drvdata(adev, battmgr);

	psy_cfg.drv_data = battmgr;
	psy_cfg.fwnode = dev_fwnode(&adev->dev);

	psy_cfg_supply.drv_data = battmgr;
	psy_cfg_supply.fwnode = dev_fwnode(&adev->dev);
	psy_cfg_supply.supplied_to = qcom_battmgr_battery;
	psy_cfg_supply.num_supplicants = 1;

	mutex_init(&battmgr->lock);
	ret = devm_mutex_init(dev, &battmgr->send_lock);
	if (ret)
		return ret;
	spin_lock_init(&battmgr->rx_lock);
	init_completion(&battmgr->ack);
	init_completion(&battmgr->service_ready);

	match = of_match_device(qcom_battmgr_of_variants, dev->parent);
	if (match)
		battmgr->variant = (unsigned long)match->data;
	else
		battmgr->variant = QCOM_BATTMGR_SM8350;

	/* No end threshold: the firmware ends the charge. */
	battmgr->oplus.end_threshold = 100;

	battmgr->xm_auth = of_machine_is_compatible("xiaomi,marble");


	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI &&
	    !device_property_read_u32(dev, "oneplus,series-cells", &battmgr->oplus.series_cells) &&
	    !battmgr->oplus.series_cells)
		return dev_err_probe(dev, -EINVAL, "invalid oneplus,series-cells\n");

	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI) {
		struct fwnode_handle *rx;

		rx = fwnode_find_reference(dev_fwnode(dev), "oneplus,wireless-receiver", 0);
		if (!IS_ERR(rx)) {
			battmgr->wls_rx = rx;
			ret = devm_add_action_or_reset(dev, qcom_battmgr_put_fwnode, rx);
			if (ret)
				return ret;
		}
	}

	if (battmgr->variant == OPLUS_BATTMGR_SM8350 ||
	    battmgr->variant == OPLUS_BATTMGR_SM8750) {
		ret = qcom_battmgr_get_gauge(battmgr);
		if (ret)
			return ret;
	}

	ret = qcom_battmgr_charge_control_thresholds_init(battmgr);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "failed to init battery charge control thresholds\n");

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100) {
		if (battmgr->variant == QCOM_BATTMGR_X1E80100)
			psy_desc = &x1e80100_bat_psy_desc;
		else
			psy_desc = &sc8280xp_bat_psy_desc;

		battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
		if (IS_ERR(battmgr->bat_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
					     "failed to register battery power supply\n");

		battmgr->ac_psy = devm_power_supply_register(dev, &sc8280xp_ac_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->ac_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->ac_psy),
					     "failed to register AC power supply\n");

		battmgr->usb_psy = devm_power_supply_register(dev, &sc8280xp_usb_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		battmgr->wls_psy = devm_power_supply_register(dev, &sc8280xp_wls_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->wls_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->wls_psy),
					     "failed to register wireless charing power supply\n");
	} else {
		/* The property firmware has no unit to ask for: it counts charge. */
		battmgr->unit = QCOM_BATTMGR_UNIT_mAh;

		if (battmgr->gauge)
			psy_desc = NULL;
		else if (battmgr->variant == ASUS_BATTMGR_AI2202)
			psy_desc = &asus_ai2202_bat_psy_desc;
		else if (battmgr->variant == XIAOMI_BATTMGR_SM8475)
			psy_desc = &sm8475_bat_psy_desc;
		else if (battmgr->variant == OPLUS_BATTMGR_SM8750)
			psy_desc = &oplus_sm8750_bat_psy_desc;
		else if (battmgr->variant == QCOM_BATTMGR_SM8550)
			psy_desc = &qcom_sm8550_bat_psy_desc;
		else if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI)
			psy_desc = &oplus_kaanapali_bat_psy_desc;
		else if (battmgr->variant == OPLUS_BATTMGR_SM8550)
			psy_desc = &sm8550_bat_psy_desc;
		else
			psy_desc = &sm8350_bat_psy_desc;

		if (psy_desc) {
			battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
			if (IS_ERR(battmgr->bat_psy))
				return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
						     "failed to register battery power supply\n");
			if (battmgr->variant == XIAOMI_BATTMGR_SM8475) {
				if (power_supply_get_battery_info(battmgr->bat_psy,
								  &battmgr->bat_info)) {
					battmgr->bat_info = NULL;
				} else if (battmgr->bat_info->charge_full_design_uah > 0) {
					battmgr->design_uah =
						battmgr->bat_info->charge_full_design_uah;
				}
			} else if (battmgr->oplus.series_cells) {
				struct power_supply_battery_info *info;

				if (!power_supply_get_battery_info(battmgr->bat_psy, &info) &&
				    info->charge_full_design_uah > 0)
					battmgr->design_uah = info->charge_full_design_uah;
			}
			psy_desc = &sm8350_usb_psy_desc;
		} else if (battmgr->variant == OPLUS_BATTMGR_SM8750) {
			ret = qcom_battmgr_gauge_battery(battmgr, &psy_cfg_supply);
			if (ret)
				return ret;
			psy_desc = &oplus_sm8750_gauge_usb_psy_desc;
		} else {
			battmgr->bat_psy = battmgr->gauge;
			battmgr->gauge_supplicant[0] = (char *)battmgr->gauge->desc->name;
			psy_cfg_supply.supplied_to = battmgr->gauge_supplicant;
			psy_desc = &sm8350_usb_psy_desc;
		}

		battmgr->usb_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		/* A named receiver reports the wireless input, not the firmware. */
		if (!battmgr->wls_rx) {
			battmgr->wls_psy = devm_power_supply_register(dev, &sm8350_wls_psy_desc,
								      &psy_cfg_supply);
			if (IS_ERR(battmgr->wls_psy))
				return dev_err_probe(dev, PTR_ERR(battmgr->wls_psy),
						     "failed to register wireless charing power supply\n");
		}
	}

	ret = devm_work_autocancel(dev, &battmgr->enable_work,
				   qcom_battmgr_enable_worker);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &battmgr->hold_work, qcom_battmgr_hold_worker);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &battmgr->xm_auth_work,
				   qcom_battmgr_xm_auth_worker);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &battmgr->oplus_otg_work,
				   qcom_battmgr_oplus_otg_worker);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &battmgr->oplus_charging_work,
				   qcom_battmgr_oplus_charging_worker);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &battmgr->oplus_poll_work,
					   qcom_battmgr_oplus_poll_worker);
	if (ret)
		return ret;

	/* After the poll work, so the notifier goes away before it. */
	if (battmgr->wls_rx) {
		battmgr->wls_nb.notifier_call = qcom_battmgr_wls_notifier;
		ret = power_supply_reg_notifier(&battmgr->wls_nb);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, qcom_battmgr_unreg_notifier,
					       &battmgr->wls_nb);
		if (ret)
			return ret;
	}

	ret = devm_work_autocancel(dev, &battmgr->oplus_cid_work,
				   qcom_battmgr_oplus_cid_worker);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &battmgr->oplus_reattach_work,
					   qcom_battmgr_oplus_reattach_worker);
	if (ret)
		return ret;

	battmgr->client = devm_pmic_glink_client_alloc(dev, PMIC_GLINK_OWNER_BATTMGR,
						       qcom_battmgr_callback,
						       qcom_battmgr_pdr_notify,
						       battmgr);
	if (IS_ERR(battmgr->client))
		return PTR_ERR(battmgr->client);

	/*
	 * The power supplies are registered before the client and go away
	 * after it: a read in between must not reach the released client.
	 */
	ret = devm_add_action_or_reset(dev, qcom_battmgr_detach, battmgr);
	if (ret)
		return ret;

	/* After the client, so the cooling device goes away before it. */
	ret = qcom_battmgr_charge_limit_init(battmgr);
	if (ret)
		return ret;

	/*
	 * The Kaanapali tablet takes 3 A from a wall charger and from a 9 V PD
	 * source; a board may take less, as its stock charger does.
	 */
	battmgr->oplus.pd_9v_max_ma = OPLUS_PD_9V_MAX_MA;
	battmgr->oplus.wall_max_ma = 3000;
	if (qcom_battmgr_oplus_host_charging(battmgr)) {
		u32 ua;

		if (!device_property_read_u32(dev, "oneplus,pd-9v-input-limit-microamp", &ua))
			battmgr->oplus.pd_9v_max_ma = clamp(ua / 1000, 500U, OPLUS_PD_9V_MAX_MA);
		if (!device_property_read_u32(dev, "oneplus,wall-input-limit-microamp", &ua))
			battmgr->oplus.wall_max_ma = clamp(ua / 1000, 500U, 3000U);
	}

	ret = qcom_battmgr_input_limit_init(battmgr);
	if (ret)
		return ret;

	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI && IS_ENABLED(CONFIG_REGULATOR)) {
		ret = qcom_battmgr_wls_boost_init(battmgr);
		if (ret)
			return ret;
	}

	if (battmgr->variant == ASUS_BATTMGR_AI2202) {
		ret = devm_add_action(dev, qcom_battmgr_asus_resume_usb_input, battmgr);
		if (ret)
			return ret;
	}

	pmic_glink_client_register(battmgr->client);

	battmgr->service_deadline = jiffies + QCOM_BATTMGR_SERVICE_WAIT;
	smp_store_release(&battmgr->service_waitable, true);

	return 0;
}

static const struct auxiliary_device_id qcom_battmgr_id_table[] = {
	{ .name = "pmic_glink.power-supply", },
	{},
};
MODULE_DEVICE_TABLE(auxiliary, qcom_battmgr_id_table);

/*
 * Nothing in the firmware stops the wireless boost or resumes an ASUS USB
 * input suspended for force-discharge: do both before power-off.
 */
static void qcom_battmgr_shutdown(struct auxiliary_device *adev)
{
	struct qcom_battmgr *battmgr = auxiliary_get_drvdata(adev);

	if (!battmgr)
		return;

	if (battmgr->variant == ASUS_BATTMGR_AI2202)
		qcom_battmgr_asus_resume_usb_input(battmgr);

	if (!battmgr->wls_boost)
		return;

	mutex_lock(&battmgr->lock);
	if (battmgr->service_up)
		qcom_battmgr_wls_boost_off(battmgr);
	mutex_unlock(&battmgr->lock);
}

static struct auxiliary_driver qcom_battmgr_driver = {
	.name = "pmic_glink_power_supply",
	.probe = qcom_battmgr_probe,
	.shutdown = qcom_battmgr_shutdown,
	.id_table = qcom_battmgr_id_table,
};

module_auxiliary_driver(qcom_battmgr_driver);

MODULE_DESCRIPTION("Qualcomm PMIC GLINK battery manager driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("I2C_OF_PROBER");

// SPDX-License-Identifier: GPL-2.0
/*
 * Summit Microelectronics SMB347 Battery Charger Driver
 *
 * Copyright (C) 2011, Intel Corporation
 *
 * Authors: Bruce E. Robertson <bruce.e.robertson@intel.com>
 *          Mika Westerberg <mika.westerberg@linux.intel.com>
 */

#include <linux/alarmtimer.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/extcon.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>

#include <dt-bindings/power/summit,smb347-charger.h>

/* Use the default compensation method */
#define SMB3XX_SOFT_TEMP_COMPENSATE_DEFAULT	-1

/* Use default factory programmed value for hard/soft temperature limit */
#define SMB3XX_TEMP_USE_DEFAULT			-273

/*
 * Configuration registers. These are mirrored to volatile RAM and can be
 * written once %CMD_A_ALLOW_WRITE is set in %CMD_A register. They will be
 * reloaded from non-volatile registers after POR.
 */
#define CFG_CHARGE_CURRENT			0x00
#define CFG_CHARGE_CURRENT_FCC_MASK		0xe0
#define CFG_CHARGE_CURRENT_FCC_SHIFT		5
#define CFG_CHARGE_CURRENT_PCC_MASK		0x18
#define CFG_CHARGE_CURRENT_PCC_SHIFT		3
#define CFG_CHARGE_CURRENT_TC_MASK		0x07
#define CFG_CURRENT_LIMIT			0x01
#define CFG_CURRENT_LIMIT_DC_MASK		0xf0
#define CFG_CURRENT_LIMIT_DC_SHIFT		4
#define CFG_CURRENT_LIMIT_USB_MASK		0x0f
#define CFG_FLOAT_VOLTAGE			0x03
#define CFG_FLOAT_VOLTAGE_FLOAT_MASK		0x3f
#define CFG_FLOAT_VOLTAGE_THRESHOLD_MASK	0xc0
#define CFG_FLOAT_VOLTAGE_THRESHOLD_SHIFT	6
#define CFG_STAT				0x05
#define CFG_STAT_DISABLED			BIT(5)
#define CFG_STAT_ACTIVE_HIGH			BIT(7)
#define CFG_PIN					0x06
#define CFG_PIN_EN_CTRL_MASK			0x60
#define CFG_PIN_EN_CTRL_ACTIVE_HIGH		0x40
#define CFG_PIN_EN_CTRL_ACTIVE_LOW		0x60
#define CFG_PIN_EN_APSD_IRQ			BIT(1)
#define CFG_PIN_EN_CHARGER_ERROR		BIT(2)
#define CFG_PIN_USB_HC_PIN_CTRL			BIT(4)
#define CFG_THERM				0x07
#define CFG_THERM_SOFT_HOT_COMPENSATION_MASK	0x03
#define CFG_THERM_SOFT_HOT_COMPENSATION_SHIFT	0
#define CFG_THERM_SOFT_COLD_COMPENSATION_MASK	0x0c
#define CFG_THERM_SOFT_COLD_COMPENSATION_SHIFT	2
#define CFG_THERM_MONITOR_DISABLED		BIT(4)
#define CFG_SYSOK				0x08
#define CFG_SYSOK_SUSPEND_HARD_LIMIT_DISABLED	BIT(2)
#define CFG_OTHER				0x09
#define CFG_OTHER_RID_MASK			0xc0
#define CFG_OTHER_RID_ENABLED_AUTO_OTG		0xc0
#define CFG_OTG					0x0a
#define CFG_OTG_TEMP_THRESHOLD_MASK		0x30
#define CFG_OTG_TEMP_THRESHOLD_SHIFT		4
#define CFG_OTG_CC_COMPENSATION_MASK		0xc0
#define CFG_OTG_CC_COMPENSATION_SHIFT		6
#define CFG_TEMP_LIMIT				0x0b
#define CFG_TEMP_LIMIT_SOFT_HOT_MASK		0x03
#define CFG_TEMP_LIMIT_SOFT_HOT_SHIFT		0
#define CFG_TEMP_LIMIT_SOFT_COLD_MASK		0x0c
#define CFG_TEMP_LIMIT_SOFT_COLD_SHIFT		2
#define CFG_TEMP_LIMIT_HARD_HOT_MASK		0x30
#define CFG_TEMP_LIMIT_HARD_HOT_SHIFT		4
#define CFG_TEMP_LIMIT_HARD_COLD_MASK		0xc0
#define CFG_TEMP_LIMIT_HARD_COLD_SHIFT		6
#define CFG_FAULT_IRQ				0x0c
#define CFG_FAULT_IRQ_DCIN_UV			BIT(2)
#define CFG_STATUS_IRQ				0x0d
#define CFG_STATUS_IRQ_TERMINATION_OR_TAPER	BIT(4)
#define CFG_STATUS_IRQ_CHARGE_TIMEOUT		BIT(7)
#define CFG_ADDRESS				0x0e

/* Command registers */
#define CMD_A					0x30
#define CMD_A_CHG_ENABLED			BIT(1)
#define CMD_A_SUSPEND_ENABLED			BIT(2)
#define CMD_A_ALLOW_WRITE			BIT(7)
#define CMD_B					0x31
#define CMD_B_HC_MODE				BIT(0)
#define CMD_B_USB5_MODE				BIT(1)
#define CMD_C					0x33

/* Interrupt Status registers */
#define IRQSTAT_A				0x35
#define IRQSTAT_C				0x37
#define IRQSTAT_C_TERMINATION_STAT		BIT(0)
#define IRQSTAT_C_TERMINATION_IRQ		BIT(1)
#define IRQSTAT_C_TAPER_IRQ			BIT(3)
#define IRQSTAT_D				0x38
#define IRQSTAT_D_CHARGE_TIMEOUT_STAT		BIT(2)
#define IRQSTAT_D_CHARGE_TIMEOUT_IRQ		BIT(3)
#define IRQSTAT_E				0x39
#define IRQSTAT_E_USBIN_UV_STAT			BIT(0)
#define IRQSTAT_E_USBIN_UV_IRQ			BIT(1)
#define IRQSTAT_E_DCIN_UV_STAT			BIT(4)
#define IRQSTAT_E_DCIN_UV_IRQ			BIT(5)
#define IRQSTAT_F				0x3a

/* Status registers */
#define STAT_A					0x3b
#define STAT_A_FLOAT_VOLTAGE_MASK		0x3f
#define STAT_B					0x3c
#define STAT_C					0x3d
#define STAT_C_CHG_ENABLED			BIT(0)
#define STAT_C_HOLDOFF_STAT			BIT(3)
#define STAT_C_CHG_MASK				0x06
#define STAT_C_CHG_SHIFT			1
#define STAT_C_CHG_TERM				BIT(5)
#define STAT_C_CHARGER_ERROR			BIT(6)
#define STAT_E					0x3f

#define SMB347_MAX_REGISTER			0x3f

/**
 * struct smb347_charger - smb347 charger instance
 * @lock: protects concurrent access to online variables
 * @dev: pointer to device
 * @regmap: pointer to driver regmap
 * @mains: power_supply instance for AC/DC power
 * @usb: power_supply instance for USB power
 * @id: SMB charger ID
 * @mains_online: is AC/DC input connected
 * @usb_online: is USB input connected
 * @charging_enabled: is charging enabled
 * @max_charge_current: maximum current (in uA) the battery can be charged
 * @max_charge_voltage: maximum voltage (in uV) the battery can be charged
 * @pre_charge_current: current (in uA) to use in pre-charging phase
 * @termination_current: current (in uA) used to determine when the
 *			 charging cycle terminates
 * @pre_to_fast_voltage: voltage (in uV) threshold used for transitioning to
 *			 pre-charge to fast charge mode
 * @mains_current_limit: maximum input current drawn from AC/DC input (in uA)
 * @usb_hc_current_limit: maximum input high current (in uA) drawn from USB
 *			  input
 * @chip_temp_threshold: die temperature where device starts limiting charge
 *			 current [%100 - %130] (in degree C)
 * @soft_cold_temp_limit: soft cold temperature limit [%0 - %15] (in degree C),
 *			  granularity is 5 deg C.
 * @soft_hot_temp_limit: soft hot temperature limit [%40 - %55] (in degree  C),
 *			 granularity is 5 deg C.
 * @hard_cold_temp_limit: hard cold temperature limit [%-5 - %10] (in degree C),
 *			  granularity is 5 deg C.
 * @hard_hot_temp_limit: hard hot temperature limit [%50 - %65] (in degree C),
 *			 granularity is 5 deg C.
 * @suspend_on_hard_temp_limit: suspend charging when hard limit is hit
 * @soft_temp_limit_compensation: compensation method when soft temperature
 *				  limit is hit
 * @charge_current_compensation: current (in uA) for charging compensation
 *				 current when temperature hits soft limits
 * @use_mains: AC/DC input can be used
 * @use_usb: USB input can be used
 * @use_usb_otg: USB OTG output can be used (not implemented yet)
 * @enable_control: how charging enable/disable is controlled
 *		    (driver/pin controls)
 * @disable_therm_monitor: disable the battery thermistor monitor, for boards
 *			   whose battery NTC is not wired to the charger
 * @edev: extcon device reporting the charger type on the USB input
 * @extcon_nb: notifier for @edev
 * @extcon_work: applies the USB input mode selected from @edev
 * @charge_start_threshold: battery capacity (%) below which charging
 *			    resumes when the charge limit is active
 * @charge_end_threshold: battery capacity (%) at which charging stops,
 *			  100 disables the charge limit
 * @charge_limited: charging is held off by the charge limit
 * @battery_capacity: last capacity reported by a battery supply, or -1
 * @psy_nb: power supply notifier used to follow the battery capacity
 * @limit_work: re-evaluates the charge limit
 * @temp_monitor: the battery temperature cut-off is running
 * @temp_blocked: charging is held off by the battery temperature
 * @temp_unverified: charging is held off until the next good reading
 * @temp_fails: consecutive failed temperature readings
 * @temp_last: last good battery temperature (0.1 C)
 * @temp_stamp: boottime of @temp_last, 0 before the first reading
 * @temp_chan: battery NTC IIO channel, or NULL to use the fuel gauge
 * @temp_table: NTC lookup table, pairs of <milli-C mV>
 * @temp_table_len: number of pairs in @temp_table
 * @temp_work: reads the temperature and applies the cut-off
 * @temp_alarm: wake alarm that schedules @temp_work, also in suspend
 * @temp_ws: keeps the system awake until @temp_work has run
 *
 * @use_main, @use_usb, and @use_usb_otg are means to enable/disable
 * hardware support for these. This is useful when we want to have for
 * example OTG charging controlled via OTG transceiver driver and not by
 * the SMB347 hardware.
 *
 * Hard and soft temperature limit values are given as described in the
 * device data sheet and assuming NTC beta value is %3750. Even if this is
 * not the case, these values should be used. They can be mapped to the
 * corresponding NTC beta values with the help of table %2 in the data
 * sheet. So for example if NTC beta is %3375 and we want to program hard
 * hot limit to be %53 deg C, @hard_hot_temp_limit should be set to %50.
 *
 * If zero value is given in any of the current and voltage values, the
 * factory programmed default will be used. For soft/hard temperature
 * values, pass in %SMB3XX_TEMP_USE_DEFAULT instead.
 */
struct smb347_charger {
	struct mutex		lock;
	struct device		*dev;
	struct regmap		*regmap;
	struct power_supply	*mains;
	struct power_supply	*usb;
	unsigned int		id;
	bool			mains_online;
	bool			usb_online;
	bool			charging_enabled;

	unsigned int		max_charge_current;
	unsigned int		max_charge_voltage;
	unsigned int		pre_charge_current;
	unsigned int		termination_current;
	unsigned int		pre_to_fast_voltage;
	unsigned int		mains_current_limit;
	unsigned int		usb_hc_current_limit;
	unsigned int		chip_temp_threshold;
	int			soft_cold_temp_limit;
	int			soft_hot_temp_limit;
	int			hard_cold_temp_limit;
	int			hard_hot_temp_limit;
	bool			suspend_on_hard_temp_limit;
	unsigned int		soft_temp_limit_compensation;
	unsigned int		charge_current_compensation;
	bool			use_mains;
	bool			use_usb;
	bool			use_usb_otg;
	unsigned int		enable_control;
	bool			disable_therm_monitor;

	struct extcon_dev	*edev;
	struct notifier_block	extcon_nb;
	struct work_struct	extcon_work;

	unsigned int		charge_start_threshold;
	unsigned int		charge_end_threshold;
	bool			charge_limited;
	int			battery_capacity;
	struct notifier_block	psy_nb;
	struct work_struct	limit_work;

	bool			temp_monitor;
	bool			temp_blocked;
	bool			temp_unverified;
	unsigned int		temp_fails;
	int			temp_last;
	ktime_t			temp_stamp;
	struct iio_channel	*temp_chan;
	int			*temp_table;
	int			temp_table_len;
	struct work_struct	temp_work;
	struct alarm		temp_alarm;
	struct wakeup_source	*temp_ws;
};

/*
 * Battery temperature window in 0.1 C, used when the charger's own thermistor
 * monitor is disabled. Charging stops outside STOP and resumes inside RESUME.
 * The Samsung kernel (board-lt02-battery.c) stops at 60 C / -5 C and resumes
 * at 42 C / 0 C; these limits are tighter on purpose.
 */
#define SMB347_TEMP_STOP_HIGH		450
#define SMB347_TEMP_RESUME_HIGH		420
#define SMB347_TEMP_STOP_LOW		0
#define SMB347_TEMP_RESUME_LOW		20
/*
 * Poll period while an input is online, also while suspended (RTC wake
 * alarm). The Samsung kernel polls every 30 s while charging, in sleep too.
 */
#define SMB347_TEMP_POLL_MS		30000
/* Pause charging after this many consecutive failed readings. */
#define SMB347_TEMP_MAX_FAILS		3
/* NTC samples per reading; min and max are dropped, like Samsung's driver. */
#define SMB347_TEMP_SAMPLES		5

static void smb347_temp_kick(struct smb347_charger *smb);

/*
 * Hold charging off until the next good temperature reading: at probe, on
 * an input change (the last reading may be old) and when suspending with a
 * stale or marginal reading.
 */
static void smb347_temp_invalidate(struct smb347_charger *smb)
{
	if (!smb->temp_monitor)
		return;

	mutex_lock(&smb->lock);
	smb->temp_unverified = true;
	mutex_unlock(&smb->lock);
}

enum smb_charger_chipid {
	SMB345,
	SMB347,
	SMB358,
	NUM_CHIP_TYPES,
};

/* Fast charge current in uA */
static const unsigned int fcc_tbl[NUM_CHIP_TYPES][8] = {
	[SMB345] = {  200000,  450000,  600000,  900000,
		     1300000, 1500000, 1800000, 2000000 },
	[SMB347] = {  700000,  900000, 1200000, 1500000,
		     1800000, 2000000, 2200000, 2500000 },
	[SMB358] = {  200000,  450000,  600000,  900000,
		     1300000, 1500000, 1800000, 2000000 },
};

/* Pre-charge current in uA */
static const unsigned int pcc_tbl[NUM_CHIP_TYPES][4] = {
	[SMB345] = { 150000, 250000, 350000, 450000 },
	[SMB347] = { 100000, 150000, 200000, 250000 },
	[SMB358] = { 150000, 250000, 350000, 450000 },
};

/* Termination current in uA */
static const unsigned int tc_tbl[NUM_CHIP_TYPES][8] = {
	[SMB345] = {  30000,  40000,  60000,  80000,
		     100000, 125000, 150000, 200000 },
	[SMB347] = {  37500,  50000, 100000, 150000,
		     200000, 250000, 500000, 600000 },
	[SMB358] = {  30000,  40000,  60000,  80000,
		     100000, 125000, 150000, 200000 },
};

/*
 * Input current limit in uA. Repeated trailing values mark the end of the
 * valid settings of a chip, see current_to_hw().
 */
static const unsigned int icl_tbl[NUM_CHIP_TYPES][10] = {
	[SMB345] = {  300000,  500000,  700000, 1000000, 1500000,
		     1800000, 2000000, 2000000, 2000000, 2000000 },
	[SMB347] = {  300000,  500000,  700000,  900000, 1200000,
		     1500000, 1800000, 2000000, 2200000, 2500000 },
	[SMB358] = {  300000,  500000,  700000, 1000000, 1200000,
		     1500000, 1800000, 2000000, 2000000, 2000000 },
};

/* Charge current compensation in uA */
static const unsigned int ccc_tbl[NUM_CHIP_TYPES][4] = {
	[SMB345] = {  200000,  450000,  600000,  900000 },
	[SMB347] = {  250000,  700000,  900000, 1200000 },
	[SMB358] = {  200000,  450000,  600000,  900000 },
};

/* Convert register value to current using lookup table */
static int hw_to_current(const unsigned int *tbl, size_t size, unsigned int val)
{
	if (val >= size)
		return -EINVAL;
	return tbl[val];
}

/*
 * Convert current to register value using lookup table. The table must be
 * increasing; an entry that does not increase ends the table, so a padded
 * table never selects a register value past the last valid setting.
 */
static int current_to_hw(const unsigned int *tbl, size_t size, unsigned int val)
{
	size_t i;

	for (i = 0; i < size; i++) {
		if (val < tbl[i])
			break;
		if (i > 0 && tbl[i] <= tbl[i - 1])
			break;
	}
	return i > 0 ? i - 1 : -EINVAL;
}

/*
 * Float voltage register encoding. 3.50 V to 4.34 V are 20 mV steps from
 * 0x00. The SMB358 inserts 4.35 V at 0x2b and continues in 20 mV steps from
 * 4.36 V at 0x2c (SMB358 register map as used by the Samsung SM-T210 vendor
 * kernel, smb358_get_float_voltage_data()).
 */
static unsigned int smb347_float_voltage_to_hw(struct smb347_charger *smb,
					       unsigned int uv)
{
	uv = clamp_val(uv, 3500000, 4500000);

	if (smb->id == SMB358 && uv >= 4350000) {
		if (uv < 4360000)
			return 0x2b;
		return (uv - 3500000) / 20000 + 1;
	}

	return (uv - 3500000) / 20000;
}

static unsigned int smb347_float_voltage_from_hw(struct smb347_charger *smb,
						 unsigned int val)
{
	if (smb->id == SMB358) {
		if (val > 0x33)
			val = 0x33;
		if (val == 0x2b)
			return 4350000;
		if (val > 0x2b)
			return 3500000 + (val - 1) * 20000;
	} else if (val > 0x3d) {
		val = 0x3d;
	}

	return 3500000 + val * 20000;
}

/**
 * smb347_update_ps_status - refreshes the power source status
 * @smb: pointer to smb347 charger instance
 *
 * Function checks whether any power source is connected to the charger and
 * updates internal state accordingly. If there is a change to previous state
 * function returns %1, otherwise %0 and negative errno in case of errror.
 */
static int smb347_update_ps_status(struct smb347_charger *smb)
{
	bool usb = false;
	bool dc = false;
	unsigned int val;
	int ret;

	ret = regmap_read(smb->regmap, IRQSTAT_E, &val);
	if (ret < 0)
		return ret;

	/*
	 * Dc and usb are set depending on whether they are enabled in
	 * device tree _and_ whether corresponding undervoltage is set.
	 */
	if (smb->use_mains)
		dc = !(val & IRQSTAT_E_DCIN_UV_STAT);
	if (smb->use_usb)
		usb = !(val & IRQSTAT_E_USBIN_UV_STAT);

	mutex_lock(&smb->lock);
	ret = smb->mains_online != dc || smb->usb_online != usb;
	smb->mains_online = dc;
	smb->usb_online = usb;
	mutex_unlock(&smb->lock);

	return ret;
}

/*
 * smb347_is_ps_online - returns whether input power source is connected
 * @smb: pointer to smb347 charger instance
 *
 * Returns %true if input power source is connected. Note that this is
 * dependent on what platform has configured for usable power sources. For
 * example if USB is disabled, this will return %false even if the USB cable
 * is connected.
 */
static bool smb347_is_ps_online(struct smb347_charger *smb)
{
	bool ret;

	mutex_lock(&smb->lock);
	ret = smb->usb_online || smb->mains_online;
	mutex_unlock(&smb->lock);

	return ret;
}

/**
 * smb347_charging_status - returns status of charging
 * @smb: pointer to smb347 charger instance
 *
 * Function returns charging status. %0 means no charging is in progress,
 * %1 means pre-charging, %2 fast-charging and %3 taper-charging.
 */
static int smb347_charging_status(struct smb347_charger *smb)
{
	unsigned int val;
	int ret;

	if (!smb347_is_ps_online(smb))
		return 0;

	ret = regmap_read(smb->regmap, STAT_C, &val);
	if (ret < 0)
		return 0;

	return (val & STAT_C_CHG_MASK) >> STAT_C_CHG_SHIFT;
}

static int smb347_charging_set(struct smb347_charger *smb, bool enable)
{
	int ret = 0;

	if (smb->enable_control != SMB3XX_CHG_ENABLE_SW) {
		dev_dbg(smb->dev, "charging enable/disable in SW disabled\n");
		return 0;
	}

	mutex_lock(&smb->lock);
	if (smb->charging_enabled != enable) {
		ret = regmap_update_bits(smb->regmap, CMD_A, CMD_A_CHG_ENABLED,
					 enable ? CMD_A_CHG_ENABLED : 0);
		if (!ret)
			smb->charging_enabled = enable;
	}
	mutex_unlock(&smb->lock);
	return ret;
}

static inline int smb347_charging_enable(struct smb347_charger *smb)
{
	return smb347_charging_set(smb, true);
}

static inline int smb347_charging_disable(struct smb347_charger *smb)
{
	return smb347_charging_set(smb, false);
}

static int smb347_start_stop_charging(struct smb347_charger *smb)
{
	int ret;

	/*
	 * Depending on whether valid power source is connected or not, we
	 * disable or enable the charging. We do it manually because it
	 * depends on how the platform has configured the valid inputs.
	 */
	bool limited;

	mutex_lock(&smb->lock);
	limited = smb->charge_limited || smb->temp_blocked ||
		  smb->temp_unverified;
	mutex_unlock(&smb->lock);

	if (smb347_is_ps_online(smb) && !limited) {
		ret = smb347_charging_enable(smb);
		if (ret < 0)
			dev_err(smb->dev, "failed to enable charging\n");
	} else {
		ret = smb347_charging_disable(smb);
		if (ret < 0)
			dev_err(smb->dev, "failed to disable charging\n");
	}

	return ret;
}

static int smb347_set_charge_current(struct smb347_charger *smb)
{
	unsigned int id = smb->id;
	int ret;

	if (smb->max_charge_current) {
		ret = current_to_hw(fcc_tbl[id], ARRAY_SIZE(fcc_tbl[id]),
				    smb->max_charge_current);
		if (ret < 0)
			return ret;

		ret = regmap_update_bits(smb->regmap, CFG_CHARGE_CURRENT,
					 CFG_CHARGE_CURRENT_FCC_MASK,
					 ret << CFG_CHARGE_CURRENT_FCC_SHIFT);
		if (ret < 0)
			return ret;
	}

	if (smb->pre_charge_current) {
		ret = current_to_hw(pcc_tbl[id], ARRAY_SIZE(pcc_tbl[id]),
				    smb->pre_charge_current);
		if (ret < 0)
			return ret;

		ret = regmap_update_bits(smb->regmap, CFG_CHARGE_CURRENT,
					 CFG_CHARGE_CURRENT_PCC_MASK,
					 ret << CFG_CHARGE_CURRENT_PCC_SHIFT);
		if (ret < 0)
			return ret;
	}

	if (smb->termination_current) {
		ret = current_to_hw(tc_tbl[id], ARRAY_SIZE(tc_tbl[id]),
				    smb->termination_current);
		if (ret < 0)
			return ret;

		ret = regmap_update_bits(smb->regmap, CFG_CHARGE_CURRENT,
					 CFG_CHARGE_CURRENT_TC_MASK, ret);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int smb347_set_current_limits(struct smb347_charger *smb)
{
	unsigned int id = smb->id;
	int ret;

	/*
	 * The SMB358 has a single input whose current limit lives in the
	 * upper nibble (the SMB347 DC field); the lower nibble holds the
	 * charge inhibit settings and must not be touched.
	 */
	if (id == SMB358) {
		unsigned int limit = smb->usb_hc_current_limit;

		/*
		 * With an extcon device, HC mode (which uses this register)
		 * is only selected for a dedicated charger; other sources
		 * stay in USB5 mode, so program the wall charger limit.
		 */
		if (!limit || (smb->edev && smb->mains_current_limit))
			limit = smb->mains_current_limit;
		if (!limit)
			return 0;

		ret = current_to_hw(icl_tbl[id], ARRAY_SIZE(icl_tbl[id]),
				    limit);
		if (ret < 0)
			return ret;

		return regmap_update_bits(smb->regmap, CFG_CURRENT_LIMIT,
					  CFG_CURRENT_LIMIT_DC_MASK,
					  ret << CFG_CURRENT_LIMIT_DC_SHIFT);
	}

	if (smb->mains_current_limit) {
		ret = current_to_hw(icl_tbl[id], ARRAY_SIZE(icl_tbl[id]),
				    smb->mains_current_limit);
		if (ret < 0)
			return ret;

		ret = regmap_update_bits(smb->regmap, CFG_CURRENT_LIMIT,
					 CFG_CURRENT_LIMIT_DC_MASK,
					 ret << CFG_CURRENT_LIMIT_DC_SHIFT);
		if (ret < 0)
			return ret;
	}

	if (smb->usb_hc_current_limit) {
		ret = current_to_hw(icl_tbl[id], ARRAY_SIZE(icl_tbl[id]),
				    smb->usb_hc_current_limit);
		if (ret < 0)
			return ret;

		ret = regmap_update_bits(smb->regmap, CFG_CURRENT_LIMIT,
					 CFG_CURRENT_LIMIT_USB_MASK, ret);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int smb347_set_voltage_limits(struct smb347_charger *smb)
{
	int ret;

	if (smb->pre_to_fast_voltage) {
		ret = smb->pre_to_fast_voltage;

		/* uV */
		ret = clamp_val(ret, 2400000, 3000000) - 2400000;
		ret /= 200000;

		ret = regmap_update_bits(smb->regmap, CFG_FLOAT_VOLTAGE,
				CFG_FLOAT_VOLTAGE_THRESHOLD_MASK,
				ret << CFG_FLOAT_VOLTAGE_THRESHOLD_SHIFT);
		if (ret < 0)
			return ret;
	}

	if (smb->max_charge_voltage) {
		ret = smb347_float_voltage_to_hw(smb, smb->max_charge_voltage);

		ret = regmap_update_bits(smb->regmap, CFG_FLOAT_VOLTAGE,
					 CFG_FLOAT_VOLTAGE_FLOAT_MASK, ret);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int smb347_set_temp_limits(struct smb347_charger *smb)
{
	unsigned int id = smb->id;
	bool enable_therm_monitor = false;
	int ret = 0;
	int val;

	if (smb->chip_temp_threshold) {
		val = smb->chip_temp_threshold;

		/* degree C */
		val = clamp_val(val, 100, 130) - 100;
		val /= 10;

		ret = regmap_update_bits(smb->regmap, CFG_OTG,
					 CFG_OTG_TEMP_THRESHOLD_MASK,
					 val << CFG_OTG_TEMP_THRESHOLD_SHIFT);
		if (ret < 0)
			return ret;
	}

	if (smb->soft_cold_temp_limit != SMB3XX_TEMP_USE_DEFAULT) {
		val = smb->soft_cold_temp_limit;

		val = clamp_val(val, 0, 15);
		val /= 5;
		/* this goes from higher to lower so invert the value */
		val = ~val & 0x3;

		ret = regmap_update_bits(smb->regmap, CFG_TEMP_LIMIT,
					 CFG_TEMP_LIMIT_SOFT_COLD_MASK,
					 val << CFG_TEMP_LIMIT_SOFT_COLD_SHIFT);
		if (ret < 0)
			return ret;

		enable_therm_monitor = true;
	}

	if (smb->soft_hot_temp_limit != SMB3XX_TEMP_USE_DEFAULT) {
		val = smb->soft_hot_temp_limit;

		val = clamp_val(val, 40, 55) - 40;
		val /= 5;

		ret = regmap_update_bits(smb->regmap, CFG_TEMP_LIMIT,
					 CFG_TEMP_LIMIT_SOFT_HOT_MASK,
					 val << CFG_TEMP_LIMIT_SOFT_HOT_SHIFT);
		if (ret < 0)
			return ret;

		enable_therm_monitor = true;
	}

	if (smb->hard_cold_temp_limit != SMB3XX_TEMP_USE_DEFAULT) {
		val = smb->hard_cold_temp_limit;

		val = clamp_val(val, -5, 10) + 5;
		val /= 5;
		/* this goes from higher to lower so invert the value */
		val = ~val & 0x3;

		ret = regmap_update_bits(smb->regmap, CFG_TEMP_LIMIT,
					 CFG_TEMP_LIMIT_HARD_COLD_MASK,
					 val << CFG_TEMP_LIMIT_HARD_COLD_SHIFT);
		if (ret < 0)
			return ret;

		enable_therm_monitor = true;
	}

	if (smb->hard_hot_temp_limit != SMB3XX_TEMP_USE_DEFAULT) {
		val = smb->hard_hot_temp_limit;

		val = clamp_val(val, 50, 65) - 50;
		val /= 5;

		ret = regmap_update_bits(smb->regmap, CFG_TEMP_LIMIT,
					 CFG_TEMP_LIMIT_HARD_HOT_MASK,
					 val << CFG_TEMP_LIMIT_HARD_HOT_SHIFT);
		if (ret < 0)
			return ret;

		enable_therm_monitor = true;
	}

	/*
	 * If any of the temperature limits are set, we also enable the
	 * thermistor monitoring.
	 *
	 * When soft limits are hit, the device will start to compensate
	 * current and/or voltage depending on the configuration.
	 *
	 * When hard limit is hit, the device will suspend charging
	 * depending on the configuration.
	 */
	if (smb->disable_therm_monitor) {
		if (enable_therm_monitor)
			dev_warn(smb->dev,
				 "temperature limits ignored, thermistor monitor disabled\n");

		ret = regmap_update_bits(smb->regmap, CFG_THERM,
					 CFG_THERM_MONITOR_DISABLED,
					 CFG_THERM_MONITOR_DISABLED);
		if (ret < 0)
			return ret;
	} else if (enable_therm_monitor) {
		ret = regmap_update_bits(smb->regmap, CFG_THERM,
					 CFG_THERM_MONITOR_DISABLED, 0);
		if (ret < 0)
			return ret;
	}

	if (smb->suspend_on_hard_temp_limit) {
		ret = regmap_update_bits(smb->regmap, CFG_SYSOK,
				 CFG_SYSOK_SUSPEND_HARD_LIMIT_DISABLED, 0);
		if (ret < 0)
			return ret;
	}

	if (smb->soft_temp_limit_compensation !=
	    SMB3XX_SOFT_TEMP_COMPENSATE_DEFAULT) {
		val = smb->soft_temp_limit_compensation & 0x3;

		ret = regmap_update_bits(smb->regmap, CFG_THERM,
				 CFG_THERM_SOFT_HOT_COMPENSATION_MASK,
				 val << CFG_THERM_SOFT_HOT_COMPENSATION_SHIFT);
		if (ret < 0)
			return ret;

		ret = regmap_update_bits(smb->regmap, CFG_THERM,
				 CFG_THERM_SOFT_COLD_COMPENSATION_MASK,
				 val << CFG_THERM_SOFT_COLD_COMPENSATION_SHIFT);
		if (ret < 0)
			return ret;
	}

	if (smb->charge_current_compensation) {
		val = current_to_hw(ccc_tbl[id], ARRAY_SIZE(ccc_tbl[id]),
				    smb->charge_current_compensation);
		if (val < 0)
			return val;

		ret = regmap_update_bits(smb->regmap, CFG_OTG,
				CFG_OTG_CC_COMPENSATION_MASK,
				(val & 0x3) << CFG_OTG_CC_COMPENSATION_SHIFT);
		if (ret < 0)
			return ret;
	}

	return ret;
}

/*
 * smb347_set_writable - enables/disables writing to non-volatile registers
 * @smb: pointer to smb347 charger instance
 *
 * You can enable/disable writing to the non-volatile configuration
 * registers by calling this function.
 *
 * Returns %0 on success and negative errno in case of failure.
 */
static int smb347_set_writable(struct smb347_charger *smb, bool writable)
{
	return regmap_update_bits(smb->regmap, CMD_A, CMD_A_ALLOW_WRITE,
				  writable ? CMD_A_ALLOW_WRITE : 0);
}

static int smb347_hw_init(struct smb347_charger *smb)
{
	unsigned int val;
	int ret;

	ret = smb347_set_writable(smb, true);
	if (ret < 0)
		return ret;

	/*
	 * Program the platform specific configuration values to the device
	 * first.
	 */
	ret = smb347_set_charge_current(smb);
	if (ret < 0)
		goto fail;

	ret = smb347_set_current_limits(smb);
	if (ret < 0)
		goto fail;

	ret = smb347_set_voltage_limits(smb);
	if (ret < 0)
		goto fail;

	ret = smb347_set_temp_limits(smb);
	if (ret < 0)
		goto fail;

	/* If USB charging is disabled we put the USB in suspend mode */
	if (!smb->use_usb) {
		ret = regmap_update_bits(smb->regmap, CMD_A,
					 CMD_A_SUSPEND_ENABLED,
					 CMD_A_SUSPEND_ENABLED);
		if (ret < 0)
			goto fail;
	}

	/*
	 * If configured by device tree, we enable hardware Auto-OTG
	 * support for driving VBUS. Otherwise we disable it.
	 */
	ret = regmap_update_bits(smb->regmap, CFG_OTHER, CFG_OTHER_RID_MASK,
		smb->use_usb_otg ? CFG_OTHER_RID_ENABLED_AUTO_OTG : 0);
	if (ret < 0)
		goto fail;

	/*
	 * Make the charging functionality controllable by a write to the
	 * command register unless pin control is specified in the device
	 * tree.
	 */
	switch (smb->enable_control) {
	case SMB3XX_CHG_ENABLE_PIN_ACTIVE_LOW:
		val = CFG_PIN_EN_CTRL_ACTIVE_LOW;
		break;
	case SMB3XX_CHG_ENABLE_PIN_ACTIVE_HIGH:
		val = CFG_PIN_EN_CTRL_ACTIVE_HIGH;
		break;
	default:
		val = 0;
		break;
	}

	ret = regmap_update_bits(smb->regmap, CFG_PIN, CFG_PIN_EN_CTRL_MASK,
				 val);
	if (ret < 0)
		goto fail;

	/* Disable Automatic Power Source Detection (APSD) interrupt. */
	ret = regmap_update_bits(smb->regmap, CFG_PIN, CFG_PIN_EN_APSD_IRQ, 0);
	if (ret < 0)
		goto fail;

	/*
	 * When an extcon device tells the charger type, select USB5/USB1/HC
	 * mode through CMD_B instead of the USB5/1 and HC pins.
	 */
	if (smb->edev) {
		ret = regmap_update_bits(smb->regmap, CFG_PIN,
					 CFG_PIN_USB_HC_PIN_CTRL, 0);
		if (ret < 0)
			goto fail;
	}

	ret = smb347_update_ps_status(smb);
	if (ret < 0)
		goto fail;

	ret = smb347_start_stop_charging(smb);

fail:
	smb347_set_writable(smb, false);
	return ret;
}

static void smb347_supplies_changed(struct smb347_charger *smb)
{
	if (smb->use_mains)
		power_supply_changed(smb->mains);
	if (smb->use_usb)
		power_supply_changed(smb->usb);
}

static irqreturn_t smb347_interrupt(int irq, void *data)
{
	struct smb347_charger *smb = data;
	unsigned int stat_c, irqstat_c, irqstat_d, irqstat_e;
	bool handled = false;
	int ret;

	/* SMB347 it needs at least 20ms for setting IRQSTAT_E_*IN_UV_IRQ */
	usleep_range(25000, 35000);

	ret = regmap_read(smb->regmap, STAT_C, &stat_c);
	if (ret < 0) {
		dev_warn(smb->dev, "reading STAT_C failed\n");
		return IRQ_NONE;
	}

	ret = regmap_read(smb->regmap, IRQSTAT_C, &irqstat_c);
	if (ret < 0) {
		dev_warn(smb->dev, "reading IRQSTAT_C failed\n");
		return IRQ_NONE;
	}

	ret = regmap_read(smb->regmap, IRQSTAT_D, &irqstat_d);
	if (ret < 0) {
		dev_warn(smb->dev, "reading IRQSTAT_D failed\n");
		return IRQ_NONE;
	}

	ret = regmap_read(smb->regmap, IRQSTAT_E, &irqstat_e);
	if (ret < 0) {
		dev_warn(smb->dev, "reading IRQSTAT_E failed\n");
		return IRQ_NONE;
	}

	/*
	 * If we get charger error we report the error back to user.
	 * If the error is recovered charging will resume again.
	 */
	if (stat_c & STAT_C_CHARGER_ERROR) {
		dev_err(smb->dev, "charging stopped due to charger error\n");
		smb347_supplies_changed(smb);
		handled = true;
	}

	/*
	 * If we reached the termination current the battery is charged and
	 * we can update the status now. Charging is automatically
	 * disabled by the hardware.
	 */
	if (irqstat_c & (IRQSTAT_C_TERMINATION_IRQ | IRQSTAT_C_TAPER_IRQ)) {
		if (irqstat_c & IRQSTAT_C_TERMINATION_STAT)
			smb347_supplies_changed(smb);
		dev_dbg(smb->dev, "going to HW maintenance mode\n");
		handled = true;
	}

	/*
	 * If we got a charger timeout INT that means the charge
	 * full is not detected with in charge timeout value.
	 */
	if (irqstat_d & IRQSTAT_D_CHARGE_TIMEOUT_IRQ) {
		dev_dbg(smb->dev, "total Charge Timeout INT received\n");

		if (irqstat_d & IRQSTAT_D_CHARGE_TIMEOUT_STAT)
			dev_warn(smb->dev, "charging stopped due to timeout\n");
		smb347_supplies_changed(smb);
		handled = true;
	}

	/*
	 * If we got an under voltage interrupt it means that AC/USB input
	 * was connected or disconnected.
	 */
	if (irqstat_e & (IRQSTAT_E_USBIN_UV_IRQ | IRQSTAT_E_DCIN_UV_IRQ)) {
		if (smb347_update_ps_status(smb) > 0) {
			smb347_temp_invalidate(smb);
			smb347_start_stop_charging(smb);
			smb347_supplies_changed(smb);
			smb347_temp_kick(smb);
		}
		handled = true;
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

/*
 * Battery charge limit: stop charging once the battery capacity reaches
 * @charge_end_threshold and resume below @charge_start_threshold. The input
 * stays enabled, so the system keeps running from the charger.
 */
static void smb347_limit_work(struct work_struct *work)
{
	struct smb347_charger *smb = container_of(work, struct smb347_charger,
						  limit_work);
	unsigned int start, end;
	bool limited, changed;
	int capacity;

	mutex_lock(&smb->lock);
	end = smb->charge_end_threshold;
	start = min(smb->charge_start_threshold, end);
	capacity = smb->battery_capacity;
	limited = smb->charge_limited;

	if (end >= 100 || capacity < 0)
		limited = false;
	else if (capacity >= end)
		limited = true;
	else if (capacity < start)
		limited = false;

	changed = limited != smb->charge_limited;
	smb->charge_limited = limited;
	mutex_unlock(&smb->lock);

	if (!changed)
		return;

	dev_info(smb->dev, "charge limit %s at %d%%\n",
		 limited ? "reached, charging paused" : "released", capacity);
	smb347_start_stop_charging(smb);
	smb347_supplies_changed(smb);
}

static int smb347_psy_notifier(struct notifier_block *nb,
			       unsigned long event, void *data)
{
	struct smb347_charger *smb = container_of(nb, struct smb347_charger,
						  psy_nb);
	struct power_supply *psy = data;
	union power_supply_propval val;
	bool active;

	if (event != PSY_EVENT_PROP_CHANGED ||
	    psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return NOTIFY_DONE;

	mutex_lock(&smb->lock);
	active = smb->charge_end_threshold < 100 || smb->charge_limited;
	mutex_unlock(&smb->lock);
	if (!active)
		return NOTIFY_DONE;

	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY, &val))
		return NOTIFY_DONE;

	mutex_lock(&smb->lock);
	smb->battery_capacity = val.intval;
	mutex_unlock(&smb->lock);

	schedule_work(&smb->limit_work);
	return NOTIFY_OK;
}

static void smb347_limit_cleanup(void *data)
{
	struct smb347_charger *smb = data;

	power_supply_unreg_notifier(&smb->psy_nb);
	cancel_work_sync(&smb->limit_work);
}

static int smb347_limit_init(struct smb347_charger *smb)
{
	INIT_WORK(&smb->limit_work, smb347_limit_work);
	smb->psy_nb.notifier_call = smb347_psy_notifier;
	smb->battery_capacity = -1;

	return devm_add_action_or_reset(smb->dev, smb347_limit_cleanup, smb) ?:
	       power_supply_reg_notifier(&smb->psy_nb);
}

/*
 * Convert an NTC voltage (mV) to milli-C with the DT lookup table: pairs of
 * <milli-C mV>, mV strictly ascending. Linear interpolation, clamped to the
 * table ends like the Samsung driver, so an open NTC (full scale) reads as
 * the coldest entry and a shorted one as the hottest; both pause charging.
 */
static int smb347_ntc_to_temp(const int *t, int n, int mv)
{
	int i;

	if (mv <= t[1])
		return t[0];

	for (i = 1; i < n; i++) {
		int t0 = t[2 * i - 2], mv0 = t[2 * i - 1];
		int t1 = t[2 * i], mv1 = t[2 * i + 1];

		if (mv < mv1)
			return t0 + (t1 - t0) * (mv - mv0) / (mv1 - mv0);
	}

	return t[2 * n - 2];
}

/* Battery NTC on the PMIC GPADC, in 0.1 C */
static int smb347_read_ntc(struct smb347_charger *smb, int *temp, int *mv)
{
	int i, ret, val, sum = 0, lo = INT_MAX, hi = INT_MIN;

	for (i = 0; i < SMB347_TEMP_SAMPLES; i++) {
		ret = iio_read_channel_processed(smb->temp_chan, &val);
		if (ret < 0)
			return ret;
		/* 0 mV: no conversion yet (or a shorted NTC); not trusted */
		if (val <= 0)
			return -ERANGE;
		sum += val;
		lo = min(lo, val);
		hi = max(hi, val);
	}

	*mv = (sum - lo - hi) / (SMB347_TEMP_SAMPLES - 2);
	*temp = smb347_ntc_to_temp(smb->temp_table, smb->temp_table_len,
				   *mv) / 100;
	return 0;
}

/* Fallback without an NTC channel: the fuel gauge temperature, in 0.1 C */
static int smb347_read_gauge_temp(int *temp)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name("battery");
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
	power_supply_put(psy);
	if (ret)
		return ret;

	*temp = val.intval;
	return 0;
}

static void smb347_temp_kick(struct smb347_charger *smb)
{
	if (!smb->temp_monitor)
		return;

	/* Hold off suspend until the reading is done and the alarm re-armed */
	__pm_stay_awake(smb->temp_ws);
	queue_work(system_freezable_wq, &smb->temp_work);
}

static enum alarmtimer_restart smb347_temp_alarm_fn(struct alarm *alarm,
						    ktime_t now)
{
	struct smb347_charger *smb = container_of(alarm, struct smb347_charger,
						  temp_alarm);

	smb347_temp_kick(smb);
	return ALARMTIMER_NORESTART;
}

/*
 * Stop charging while the battery is too hot or too cold. While an input is
 * online this runs every SMB347_TEMP_POLL_MS from a boottime alarm, which
 * wakes the system from suspend through the RTC. Charging is paused after
 * SMB347_TEMP_MAX_FAILS consecutive failed readings and stays paused until
 * a reading is inside the resume window again.
 */
static void smb347_temp_work(struct work_struct *work)
{
	struct smb347_charger *smb = container_of(work, struct smb347_charger,
						  temp_work);
	bool blocked, changed, state_changed, online, first;
	int ret, temp = 0, mv = -1;

	if (smb->temp_chan)
		ret = smb347_read_ntc(smb, &temp, &mv);
	else
		ret = smb347_read_gauge_temp(&temp);

	mutex_lock(&smb->lock);
	blocked = smb->temp_blocked;
	changed = false;
	first = false;
	if (ret) {
		if (smb->temp_fails < SMB347_TEMP_MAX_FAILS &&
		    ++smb->temp_fails == SMB347_TEMP_MAX_FAILS)
			blocked = true;
	} else {
		first = !smb->temp_stamp;
		smb->temp_fails = 0;
		smb->temp_last = temp;
		smb->temp_stamp = ktime_get_boottime();
		if (temp >= SMB347_TEMP_STOP_HIGH ||
		    temp <= SMB347_TEMP_STOP_LOW)
			blocked = true;
		else if (temp <= SMB347_TEMP_RESUME_HIGH &&
			 temp >= SMB347_TEMP_RESUME_LOW)
			blocked = false;
		/* A good reading lifts the hold of smb347_temp_invalidate() */
		changed = smb->temp_unverified;
		smb->temp_unverified = false;
	}
	state_changed = blocked != smb->temp_blocked;
	changed |= state_changed;
	smb->temp_blocked = blocked;
	online = smb->usb_online || smb->mains_online;
	mutex_unlock(&smb->lock);

	if (ret)
		dev_warn_ratelimited(smb->dev,
				     "no battery temperature (%u): %d\n",
				     smb->temp_fails, ret);
	else if (first)
		dev_info(smb->dev, "battery %s%d.%d C from %s (%d mV)\n",
			 temp < 0 ? "-" : "", abs(temp) / 10, abs(temp) % 10,
			 smb->temp_chan ? "NTC" : "fuel gauge", mv);

	if (state_changed && ret)
		dev_err(smb->dev,
			"battery temperature unreadable: charging paused\n");
	else if (state_changed)
		dev_warn(smb->dev, "battery %s%d.%d C: charging %s\n",
			 temp < 0 ? "-" : "", abs(temp) / 10, abs(temp) % 10,
			 blocked ? "paused" : "allowed");

	if (changed) {
		smb347_start_stop_charging(smb);
		smb347_supplies_changed(smb);
	}

	/* Unplugged: nothing charges, so stop waking up until the next plug */
	if (online && smb->temp_monitor)
		alarm_start_relative(&smb->temp_alarm,
				     ms_to_ktime(SMB347_TEMP_POLL_MS));

	__pm_relax(smb->temp_ws);
}

static void smb347_temp_cleanup(void *data)
{
	struct smb347_charger *smb = data;

	smb->temp_monitor = false;
	alarm_cancel(&smb->temp_alarm);
	cancel_work_sync(&smb->temp_work);
	alarm_cancel(&smb->temp_alarm);
	__pm_relax(smb->temp_ws);
}

static void smb347_temp_ws_release(void *data)
{
	struct smb347_charger *smb = data;

	wakeup_source_unregister(smb->temp_ws);
}

/* Start monitoring; called last in probe so cleanup runs before teardown */
static int smb347_temp_start(struct smb347_charger *smb)
{
	int ret;

	if (!smb->temp_ws)
		return 0;

	INIT_WORK(&smb->temp_work, smb347_temp_work);
	alarm_init(&smb->temp_alarm, ALARM_BOOTTIME, smb347_temp_alarm_fn);
	ret = devm_add_action_or_reset(smb->dev, smb347_temp_cleanup, smb);
	if (ret)
		return ret;

	smb->temp_monitor = true;
	smb347_temp_kick(smb);
	return 0;
}

static int smb347_temp_init(struct smb347_charger *smb)
{
	struct device *dev = smb->dev;
	int n, i, ret;

	if (!smb->disable_therm_monitor)
		return 0;

	/* Battery NTC through IIO, else the fuel gauge temperature */
	if (device_property_present(dev, "io-channels")) {
		smb->temp_chan = devm_iio_channel_get(dev, "battery-ntc");
		if (IS_ERR(smb->temp_chan)) {
			ret = PTR_ERR(smb->temp_chan);
			if (ret != -EPROBE_DEFER)
				dev_err(dev, "no battery NTC channel: %d\n", ret);
			return ret;
		}

		n = device_property_read_u32_array(dev,
						   "temperature-lookup-table",
						   NULL, 0);
		if (n < 4 || n % 2) {
			dev_err(dev, "invalid temperature-lookup-table\n");
			return -EINVAL;
		}
		smb->temp_table = devm_kcalloc(dev, n, sizeof(int), GFP_KERNEL);
		if (!smb->temp_table)
			return -ENOMEM;
		ret = device_property_read_u32_array(dev,
						     "temperature-lookup-table",
						     (u32 *)smb->temp_table, n);
		if (ret)
			return ret;
		smb->temp_table_len = n / 2;
		for (i = 1; i < smb->temp_table_len; i++) {
			if (smb->temp_table[2 * i + 1] <=
			    smb->temp_table[2 * i - 1]) {
				dev_err(dev, "temperature-lookup-table: mV not ascending\n");
				return -EINVAL;
			}
		}
	}

	smb->temp_ws = wakeup_source_register(dev, "smb347-temp");
	if (!smb->temp_ws)
		return -ENOMEM;

	/* No charging before the first good reading */
	smb->temp_unverified = true;

	return devm_add_action_or_reset(dev, smb347_temp_ws_release, smb);
}

/*
 * Suspend keeps charging only with a fresh reading inside the resume window;
 * otherwise charging is held off until the first reading after wake-up.
 * The wake alarm armed by smb347_temp_work() brings the system back.
 */
static int __maybe_unused smb347_suspend(struct device *dev)
{
	struct smb347_charger *smb = dev_get_drvdata(dev);
	bool hold;
	s64 age;
	int ret;

	if (!smb->temp_monitor)
		return 0;

	mutex_lock(&smb->lock);
	age = ktime_ms_delta(ktime_get_boottime(), smb->temp_stamp);
	hold = (smb->usb_online || smb->mains_online) &&
	       !smb->temp_blocked && !smb->temp_unverified &&
	       (smb->temp_fails || !smb->temp_stamp ||
		age > 2 * SMB347_TEMP_POLL_MS ||
		smb->temp_last > SMB347_TEMP_RESUME_HIGH ||
		smb->temp_last < SMB347_TEMP_RESUME_LOW);
	if (hold)
		smb->temp_unverified = true;
	mutex_unlock(&smb->lock);

	if (!hold)
		return 0;

	dev_info(dev, "battery temperature not confirmed safe: charging held during suspend\n");
	ret = smb347_start_stop_charging(smb);
	/* Do not sleep with charging in an unknown state */
	return ret < 0 ? ret : 0;
}

static int __maybe_unused smb347_resume(struct device *dev)
{
	struct smb347_charger *smb = dev_get_drvdata(dev);
	bool held;

	if (!smb->temp_monitor)
		return 0;

	mutex_lock(&smb->lock);
	held = smb->temp_unverified;
	mutex_unlock(&smb->lock);

	/* Runs after thaw (freezable workqueue) */
	if (held)
		smb347_temp_kick(smb);

	return 0;
}

static SIMPLE_DEV_PM_OPS(smb347_pm_ops, smb347_suspend, smb347_resume);

static void smb347_extcon_work(struct work_struct *work)
{
	struct smb347_charger *smb = container_of(work, struct smb347_charger,
						  extcon_work);
	unsigned int mode;
	int ret;

	/*
	 * A dedicated charger may use the high-current input limit, any
	 * other source is limited to 500 mA (USB5 mode).
	 */
	if (extcon_get_state(smb->edev, EXTCON_CHG_USB_DCP) > 0)
		mode = CMD_B_USB5_MODE | CMD_B_HC_MODE;
	else
		mode = CMD_B_USB5_MODE;

	ret = regmap_update_bits(smb->regmap, CMD_B,
				 CMD_B_USB5_MODE | CMD_B_HC_MODE, mode);
	if (ret < 0) {
		dev_err(smb->dev, "failed to set USB input mode: %d\n", ret);
		return;
	}

	dev_dbg(smb->dev, "USB input mode %s\n",
		mode & CMD_B_HC_MODE ? "HC" : "USB5");

	/* The cable event may arrive before the charger interrupt. */
	if (smb347_update_ps_status(smb) > 0) {
		smb347_temp_invalidate(smb);
		smb347_start_stop_charging(smb);
		smb347_supplies_changed(smb);
		smb347_temp_kick(smb);
	}
}

static int smb347_extcon_notifier(struct notifier_block *nb,
				  unsigned long event, void *ptr)
{
	struct smb347_charger *smb = container_of(nb, struct smb347_charger,
						  extcon_nb);

	schedule_work(&smb->extcon_work);
	return NOTIFY_OK;
}

static void smb347_extcon_cancel_work(void *data)
{
	struct smb347_charger *smb = data;

	cancel_work_sync(&smb->extcon_work);
}

static int smb347_extcon_init(struct smb347_charger *smb)
{
	struct device *dev = smb->dev;
	int ret;

	if (!of_property_read_bool(dev->of_node, "extcon"))
		return 0;

	smb->edev = extcon_get_edev_by_phandle(dev, 0);
	if (IS_ERR(smb->edev)) {
		ret = PTR_ERR(smb->edev);
		smb->edev = NULL;
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "failed to get extcon device: %d\n", ret);
		return ret;
	}

	INIT_WORK(&smb->extcon_work, smb347_extcon_work);
	ret = devm_add_action(dev, smb347_extcon_cancel_work, smb);
	if (ret)
		return ret;

	smb->extcon_nb.notifier_call = smb347_extcon_notifier;
	ret = devm_extcon_register_notifier_all(dev, smb->edev,
						&smb->extcon_nb);
	if (ret)
		dev_err(dev, "failed to register extcon notifier: %d\n", ret);

	return ret;
}

static int smb347_irq_set(struct smb347_charger *smb, bool enable)
{
	int ret;

	ret = smb347_set_writable(smb, true);
	if (ret < 0)
		return ret;

	/*
	 * Enable/disable interrupts for:
	 *	- under voltage
	 *	- termination current reached
	 *	- charger timeout
	 *	- charger error
	 */
	ret = regmap_update_bits(smb->regmap, CFG_FAULT_IRQ, 0xff,
				 enable ? CFG_FAULT_IRQ_DCIN_UV : 0);
	if (ret < 0)
		goto fail;

	ret = regmap_update_bits(smb->regmap, CFG_STATUS_IRQ, 0xff,
			enable ? (CFG_STATUS_IRQ_TERMINATION_OR_TAPER |
					CFG_STATUS_IRQ_CHARGE_TIMEOUT) : 0);
	if (ret < 0)
		goto fail;

	ret = regmap_update_bits(smb->regmap, CFG_PIN, CFG_PIN_EN_CHARGER_ERROR,
				 enable ? CFG_PIN_EN_CHARGER_ERROR : 0);
fail:
	smb347_set_writable(smb, false);
	return ret;
}

static inline int smb347_irq_enable(struct smb347_charger *smb)
{
	return smb347_irq_set(smb, true);
}

static inline int smb347_irq_disable(struct smb347_charger *smb)
{
	return smb347_irq_set(smb, false);
}

static int smb347_irq_init(struct smb347_charger *smb,
			   struct i2c_client *client)
{
	int ret;

	ret = devm_request_threaded_irq(smb->dev, client->irq, NULL,
					smb347_interrupt, IRQF_ONESHOT,
					client->name, smb);
	if (ret < 0)
		return ret;

	ret = smb347_set_writable(smb, true);
	if (ret < 0)
		return ret;

	/*
	 * Configure the STAT output to be suitable for interrupts: disable
	 * all other output (except interrupts) and make it active low.
	 */
	ret = regmap_update_bits(smb->regmap, CFG_STAT,
				 CFG_STAT_ACTIVE_HIGH | CFG_STAT_DISABLED,
				 CFG_STAT_DISABLED);

	smb347_set_writable(smb, false);

	return ret;
}

/*
 * Returns the constant charge current programmed
 * into the charger in uA.
 */
static int get_const_charge_current(struct smb347_charger *smb)
{
	unsigned int id = smb->id;
	int ret, intval;
	unsigned int v;

	if (!smb347_is_ps_online(smb))
		return -ENODATA;

	ret = regmap_read(smb->regmap, STAT_B, &v);
	if (ret < 0)
		return ret;

	/*
	 * The current value is composition of FCC and PCC values
	 * and we can detect which table to use from bit 5.
	 */
	if (v & 0x20) {
		intval = hw_to_current(fcc_tbl[id],
				       ARRAY_SIZE(fcc_tbl[id]), v & 7);
	} else {
		v >>= 3;
		intval = hw_to_current(pcc_tbl[id],
				       ARRAY_SIZE(pcc_tbl[id]), v & 7);
	}

	return intval;
}

/*
 * Returns the constant charge voltage programmed
 * into the charger in uV.
 */
static int get_const_charge_voltage(struct smb347_charger *smb)
{
	unsigned int v;
	int ret;

	if (!smb347_is_ps_online(smb))
		return -ENODATA;

	ret = regmap_read(smb->regmap, STAT_A, &v);
	if (ret < 0)
		return ret;

	return smb347_float_voltage_from_hw(smb,
					    v & STAT_A_FLOAT_VOLTAGE_MASK);
}

static bool smb347_psy_online(struct smb347_charger *smb,
			      struct power_supply *psy)
{
	bool online;

	mutex_lock(&smb->lock);
	if (psy->desc->type == POWER_SUPPLY_TYPE_USB)
		online = smb->usb_online;
	else
		online = smb->mains_online;
	mutex_unlock(&smb->lock);

	return online;
}

static int smb347_get_charging_status(struct smb347_charger *smb,
				      struct power_supply *psy)
{
	int ret, status;
	unsigned int val;

	if (!smb347_psy_online(smb, psy))
		return POWER_SUPPLY_STATUS_DISCHARGING;

	ret = regmap_read(smb->regmap, STAT_C, &val);
	if (ret < 0)
		return ret;

	if ((val & STAT_C_CHARGER_ERROR) ||
			(val & STAT_C_HOLDOFF_STAT)) {
		/*
		 * set to NOT CHARGING upon charger error
		 * or charging has stopped.
		 */
		status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	} else {
		if ((val & STAT_C_CHG_MASK) >> STAT_C_CHG_SHIFT) {
			/*
			 * set to charging if battery is in pre-charge,
			 * fast charge or taper charging mode.
			 */
			status = POWER_SUPPLY_STATUS_CHARGING;
		} else if (val & STAT_C_CHG_TERM) {
			/*
			 * set the status to FULL if battery is not in pre
			 * charge, fast charge or taper charging mode AND
			 * charging is terminated at least once.
			 */
			status = POWER_SUPPLY_STATUS_FULL;
		} else {
			/*
			 * in this case no charger error or termination
			 * occurred but charging is not in progress!!!
			 */
			status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}
	}

	return status;
}

static int smb347_get_property(struct power_supply *psy,
			       enum power_supply_property prop,
			       union power_supply_propval *val)
{
	struct smb347_charger *smb = power_supply_get_drvdata(psy);
	int ret;

	switch (prop) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = smb347_get_charging_status(smb, psy);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		if (!smb347_psy_online(smb, psy))
			return -ENODATA;

		/*
		 * We handle trickle and pre-charging the same, and taper
		 * and none the same.
		 */
		switch (smb347_charging_status(smb)) {
		case 1:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case 2:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		}
		break;

	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = smb347_psy_online(smb, psy);
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = get_const_charge_voltage(smb);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = get_const_charge_current(smb);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		mutex_lock(&smb->lock);
		val->intval = smb->charge_start_threshold;
		mutex_unlock(&smb->lock);
		break;

	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		mutex_lock(&smb->lock);
		val->intval = smb->charge_end_threshold;
		mutex_unlock(&smb->lock);
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

static int smb347_set_property(struct power_supply *psy,
			       enum power_supply_property prop,
			       const union power_supply_propval *val)
{
	struct smb347_charger *smb = power_supply_get_drvdata(psy);

	if (val->intval < 0 || val->intval > 100)
		return -EINVAL;

	/* The limit needs software control of the charge enable. */
	if (smb->enable_control != SMB3XX_CHG_ENABLE_SW)
		return -EOPNOTSUPP;

	mutex_lock(&smb->lock);
	switch (prop) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		smb->charge_start_threshold = val->intval;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		smb->charge_end_threshold = val->intval;
		break;
	default:
		mutex_unlock(&smb->lock);
		return -EINVAL;
	}
	mutex_unlock(&smb->lock);

	schedule_work(&smb->limit_work);
	return 0;
}

static int smb347_property_is_writeable(struct power_supply *psy,
					enum power_supply_property prop)
{
	return prop == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       prop == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static enum power_supply_property smb347_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static bool smb347_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case IRQSTAT_A:
	case IRQSTAT_C:
	case IRQSTAT_D:
	case IRQSTAT_E:
	case IRQSTAT_F:
	case STAT_A:
	case STAT_B:
	case STAT_C:
	case STAT_E:
		return true;
	}

	return false;
}

static bool smb347_readable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case CFG_CHARGE_CURRENT:
	case CFG_CURRENT_LIMIT:
	case CFG_FLOAT_VOLTAGE:
	case CFG_STAT:
	case CFG_PIN:
	case CFG_THERM:
	case CFG_SYSOK:
	case CFG_OTHER:
	case CFG_OTG:
	case CFG_TEMP_LIMIT:
	case CFG_FAULT_IRQ:
	case CFG_STATUS_IRQ:
	case CFG_ADDRESS:
	case CMD_A:
	case CMD_B:
	case CMD_C:
		return true;
	}

	return smb347_volatile_reg(dev, reg);
}

static void smb347_dt_parse_dev_info(struct smb347_charger *smb)
{
	struct device *dev = smb->dev;

	smb->soft_temp_limit_compensation =
					SMB3XX_SOFT_TEMP_COMPENSATE_DEFAULT;
	/*
	 * The battery temperature limits come from the battery info in
	 * mainline. The 4.19 struct power_supply_battery_info has no
	 * temperature fields, so they stay at the factory defaults here.
	 */
	smb->soft_cold_temp_limit = SMB3XX_TEMP_USE_DEFAULT;
	smb->hard_cold_temp_limit = SMB3XX_TEMP_USE_DEFAULT;
	smb->soft_hot_temp_limit  = SMB3XX_TEMP_USE_DEFAULT;
	smb->hard_hot_temp_limit  = SMB3XX_TEMP_USE_DEFAULT;

	/* Charging constraints */
	device_property_read_u32(dev, "summit,fast-voltage-threshold-microvolt",
				 &smb->pre_to_fast_voltage);
	device_property_read_u32(dev, "summit,mains-current-limit-microamp",
				 &smb->mains_current_limit);
	device_property_read_u32(dev, "summit,usb-current-limit-microamp",
				 &smb->usb_hc_current_limit);

	/* For thermometer monitoring */
	device_property_read_u32(dev, "summit,chip-temperature-threshold-celsius",
				 &smb->chip_temp_threshold);
	device_property_read_u32(dev, "summit,soft-compensation-method",
				 &smb->soft_temp_limit_compensation);
	device_property_read_u32(dev, "summit,charge-current-compensation-microamp",
				 &smb->charge_current_compensation);

	/* Supported charging mode */
	smb->use_mains = device_property_read_bool(dev, "summit,enable-mains-charging");
	smb->use_usb = device_property_read_bool(dev, "summit,enable-usb-charging");
	smb->use_usb_otg = device_property_read_bool(dev, "summit,enable-otg-charging");

	/* Select charging control */
	device_property_read_u32(dev, "summit,enable-charge-control",
				 &smb->enable_control);

	smb->disable_therm_monitor =
		device_property_read_bool(dev, "summit,disable-thermistor-monitor");

	/* Battery charge limit, disabled (100%) unless given */
	smb->charge_end_threshold = 100;
	device_property_read_u32(dev, "summit,charge-end-threshold-percent",
				 &smb->charge_end_threshold);
	smb->charge_end_threshold = min(smb->charge_end_threshold, 100U);
	smb->charge_start_threshold = smb->charge_end_threshold;
	device_property_read_u32(dev, "summit,charge-start-threshold-percent",
				 &smb->charge_start_threshold);
	smb->charge_start_threshold = min(smb->charge_start_threshold, 100U);
}

static int smb347_get_battery_info(struct smb347_charger *smb)
{
	struct power_supply_battery_info info = {};
	struct power_supply *supply;
	int err;

	if (smb->mains)
		supply = smb->mains;
	else
		supply = smb->usb;

	err = power_supply_get_battery_info(supply, &info);
	if (err == -ENXIO || err == -ENODEV)
		return 0;
	if (err)
		return err;

	if (info.constant_charge_current_max_ua != -EINVAL)
		smb->max_charge_current = info.constant_charge_current_max_ua;

	if (info.constant_charge_voltage_max_uv != -EINVAL)
		smb->max_charge_voltage = info.constant_charge_voltage_max_uv;

	if (info.precharge_current_ua != -EINVAL)
		smb->pre_charge_current = info.precharge_current_ua;

	if (info.charge_term_current_ua != -EINVAL)
		smb->termination_current = info.charge_term_current_ua;

	return 0;
}

static const struct regmap_config smb347_regmap = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= SMB347_MAX_REGISTER,
	.volatile_reg	= smb347_volatile_reg,
	.readable_reg	= smb347_readable_reg,
};

static const struct power_supply_desc smb347_mains_desc = {
	.name		= "smb347-mains",
	.type		= POWER_SUPPLY_TYPE_MAINS,
	.get_property	= smb347_get_property,
	.set_property	= smb347_set_property,
	.property_is_writeable = smb347_property_is_writeable,
	.properties	= smb347_properties,
	.num_properties	= ARRAY_SIZE(smb347_properties),
};

static const struct power_supply_desc smb347_usb_desc = {
	.name		= "smb347-usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.get_property	= smb347_get_property,
	.set_property	= smb347_set_property,
	.property_is_writeable = smb347_property_is_writeable,
	.properties	= smb347_properties,
	.num_properties	= ARRAY_SIZE(smb347_properties),
};

static int smb347_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct power_supply_config mains_usb_cfg = {};
	struct device *dev = &client->dev;
	struct smb347_charger *smb;
	int ret;

	smb = devm_kzalloc(dev, sizeof(*smb), GFP_KERNEL);
	if (!smb)
		return -ENOMEM;
	smb->dev = &client->dev;
	smb->id = id->driver_data;
	mutex_init(&smb->lock);
	i2c_set_clientdata(client, smb);

	smb347_dt_parse_dev_info(smb);
	if (!smb->use_mains && !smb->use_usb)
		return -EINVAL;

	smb->regmap = devm_regmap_init_i2c(client, &smb347_regmap);
	if (IS_ERR(smb->regmap))
		return PTR_ERR(smb->regmap);

	/* Before the supplies register, so an NTC deferral stays quiet */
	ret = smb347_temp_init(smb);
	if (ret)
		return ret;

	mains_usb_cfg.drv_data = smb;
	mains_usb_cfg.of_node = dev->of_node;
	if (smb->use_mains) {
		smb->mains = devm_power_supply_register(dev, &smb347_mains_desc,
							&mains_usb_cfg);
		if (IS_ERR(smb->mains))
			return PTR_ERR(smb->mains);
	}

	if (smb->use_usb) {
		smb->usb = devm_power_supply_register(dev, &smb347_usb_desc,
						      &mains_usb_cfg);
		if (IS_ERR(smb->usb))
			return PTR_ERR(smb->usb);
	}

	ret = smb347_get_battery_info(smb);
	if (ret)
		return ret;

	ret = smb347_extcon_init(smb);
	if (ret)
		return ret;

	ret = smb347_limit_init(smb);
	if (ret)
		return ret;

	ret = smb347_hw_init(smb);
	if (ret < 0)
		return ret;

	/*
	 * Interrupt pin is optional. If it is connected, we setup the
	 * interrupt support here.
	 */
	if (client->irq > 0) {
		ret = smb347_irq_init(smb, client);
		if (ret < 0) {
			dev_warn(dev, "failed to initialize IRQ: %d\n", ret);
			dev_warn(dev, "disabling IRQ support\n");
			client->irq = 0;
		} else {
			smb347_irq_enable(smb);
		}
	}

	ret = smb347_temp_start(smb);
	if (ret)
		return ret;

	/* Apply the input mode for a cable that is already attached. */
	if (smb->edev)
		schedule_work(&smb->extcon_work);

	return 0;
}

static int smb347_remove(struct i2c_client *client)
{
	struct smb347_charger *smb = i2c_get_clientdata(client);

	if (client->irq > 0)
		smb347_irq_disable(smb);
	return 0;
}

static const struct i2c_device_id smb347_id[] = {
	{ "smb345", SMB345 },
	{ "smb347", SMB347 },
	{ "smb358", SMB358 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, smb347_id);

static const struct of_device_id smb3xx_of_match[] = {
	{ .compatible = "summit,smb345" },
	{ .compatible = "summit,smb347" },
	{ .compatible = "summit,smb358" },
	{ }
};
MODULE_DEVICE_TABLE(of, smb3xx_of_match);

static struct i2c_driver smb347_driver = {
	.driver = {
		.name = "smb347",
		.of_match_table = smb3xx_of_match,
		.pm = &smb347_pm_ops,
	},
	.probe        = smb347_probe,
	.remove       = smb347_remove,
	.id_table     = smb347_id,
};

module_i2c_driver(smb347_driver);

MODULE_AUTHOR("Bruce E. Robertson <bruce.e.robertson@intel.com>");
MODULE_AUTHOR("Mika Westerberg <mika.westerberg@linux.intel.com>");
MODULE_DESCRIPTION("SMB347 battery charger driver");
MODULE_LICENSE("GPL");

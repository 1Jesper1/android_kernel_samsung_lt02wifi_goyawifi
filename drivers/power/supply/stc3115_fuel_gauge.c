// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics STC3115 fuel gauge driver
 *
 * The STC3115 combines a coulomb counter with a voltage-mode (OCV based)
 * gas gauge ("OptimGauge" mixed mode). The chip runs its own algorithm;
 * the host programs the battery parameters, keeps a small state block in
 * the chip's battery-backed RAM so that the state of charge survives a
 * reboot, and applies the temperature/low-voltage corrections of the
 * ST reference driver on top of the raw SOC.
 *
 * Based on the STMicroelectronics reference gas gauge driver (v2.00a) as
 * shipped in vendor kernels.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <asm/unaligned.h>

#define STC3115_REG_MODE		0x00
#define STC3115_REG_CTRL		0x01
#define STC3115_REG_SOC			0x02
#define STC3115_REG_COUNTER		0x04
#define STC3115_REG_CURRENT		0x06
#define STC3115_REG_VOLTAGE		0x08
#define STC3115_REG_TEMPERATURE		0x0a
#define STC3115_REG_CC_ADJ_HIGH		0x0b
#define STC3115_REG_VM_ADJ_HIGH		0x0c
#define STC3115_REG_OCV			0x0d
#define STC3115_REG_CC_CNF		0x0f
#define STC3115_REG_VM_CNF		0x11
#define STC3115_REG_ALARM_SOC		0x13
#define STC3115_REG_ALARM_VOLTAGE	0x14
#define STC3115_REG_CURRENT_THRES	0x15
#define STC3115_REG_ID			0x18
#define STC3115_REG_RAM			0x20
#define STC3115_REG_OCVTAB		0x30
#define STC3115_REG_MAX			0x3f

/* REG_MODE */
#define STC3115_MODE_VMODE		BIT(0)
#define STC3115_MODE_CLR_VM_ADJ		BIT(1)
#define STC3115_MODE_CLR_CC_ADJ		BIT(2)
#define STC3115_MODE_ALM_ENA		BIT(3)
#define STC3115_MODE_GG_RUN		BIT(4)
#define STC3115_MODE_FORCE_CC		BIT(5)
#define STC3115_MODE_FORCE_VM		BIT(6)

/* REG_CTRL */
#define STC3115_CTRL_IO0DATA		BIT(0)
#define STC3115_CTRL_GG_RST		BIT(1)
#define STC3115_CTRL_GG_VM		BIT(2)
#define STC3115_CTRL_BATFAIL		BIT(3)
#define STC3115_CTRL_PORDET		BIT(4)
#define STC3115_CTRL_ALM_SOC		BIT(5)
#define STC3115_CTRL_ALM_VOLT		BIT(6)

/* status word: REG_MODE | REG_CTRL << 8 */
#define STC3115_ST_RUN			STC3115_MODE_GG_RUN
#define STC3115_ST_GGVM			(STC3115_CTRL_GG_VM << 8)
#define STC3115_ST_BATFAIL		(STC3115_CTRL_BATFAIL << 8)
#define STC3115_ST_PORDET		(STC3115_CTRL_PORDET << 8)

#define STC3115_ID_CUT1			0x13
#define STC3115_ID			0x14

#define STC3115_OCVTAB_SIZE		16

/*
 * Battery-backed RAM layout, kept identical to the ST reference driver so
 * that the state is carried over from (and back to) the vendor firmware.
 */
#define STC3115_RAM_SIZE		16
#define STC3115_RAM_TSTWORD		0	/* le16 */
#define STC3115_RAM_HRSOC		2	/* le16 */
#define STC3115_RAM_CC_CNF		4	/* le16 */
#define STC3115_RAM_VM_CNF		6	/* le16 */
#define STC3115_RAM_SOC			8	/* % */
#define STC3115_RAM_GG_STATUS		9
#define STC3115_RAM_CRC			(STC3115_RAM_SIZE - 1)

#define STC3115_RAM_TSTWORD_VAL		0x53a9
#define STC3115_GG_INIT			'I'
#define STC3115_GG_RUNNING		'R'

/* conversion factors, value * factor / 4096 */
#define STC3115_VOLTAGE_FACTOR		9011	/* 2.20 mV */
#define STC3115_CURRENT_FACTOR_MOHM	24084	/* 5.88 uV / Rsense */

#define STC3115_MAX_HRSOC		51200	/* 100 % in 1/512 % */
#define STC3115_MAX_SOC			1000	/* 100 % in 0.1 % */

/* ST reference algorithm parameters */
#define STC3115_BATT_CHG_VOLTAGE	4100	/* mV, end-of-charge level */
#define STC3115_BATT_MIN_VOLTAGE	3300	/* mV, nearly empty */
#define STC3115_CHG_MIN_CURRENT		200	/* mA */
#define STC3115_CHG_END_CURRENT		20	/* mA */
#define STC3115_APP_MIN_CURRENT		(-5)	/* mA */
#define STC3115_APP_MIN_VOLTAGE		3350	/* mV, default cut-off */
#define STC3115_TEMP_MIN_ADJ		(-5)	/* C */
#define STC3115_VCOUNT			4	/* conversions before 1st use */
#define STC3115_AVGFILTER		4
#define STC3115_DELTA_TEMP		30	/* 0.1 C */

#define STC3115_DEF_RSENSE_UOHM		10000
#define STC3115_DEF_VM_CNF		321

/* pack plus path resistance, estimated from the voltage sag on lt02wifi */
#define STC3115_RINT_MOHM		300

#define STC3115_POLL_MS			5000

#define STC3115_NTEMP			7

enum stc3115_batt_state {
	STC3115_BATT_LOWBATT = -2,
	STC3115_BATT_DISCHARG = -1,
	STC3115_BATT_IDLE = 0,
	STC3115_BATT_FULCHARG = 1,
	STC3115_BATT_ENDCHARG = 2,
	STC3115_BATT_CHARGING = 3,
};

/* descending, matches the derating and VM gain tables */
static const int stc3115_temp_table[STC3115_NTEMP] = {
	60, 40, 25, 10, 0, -10, -20
};

/* normalised VM_CNF gain (%) at the temperatures above */
static const int stc3115_vm_temp_table[STC3115_NTEMP] = {
	85, 90, 100, 160, 320, 440, 840
};

struct stc3115 {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;		/* chip access and state below */

	/* configuration */
	u32 rsense_uohm;
	int current_factor;
	int cc_cnf;
	int vm_cnf;
	int alarm_soc;			/* % */
	int alarm_mv;
	int relax_ma;
	int app_min_mv;
	int peak_ma;			/* load peak the pack must survive, 0 = off */
	int last_capacity;		/* last value logged */
	bool vmode;
	bool adaptive;
	int cap_derating[STC3115_NTEMP];	/* 0.1 % */
	u8 ocv_offsets[STC3115_OCVTAB_SIZE];
	u8 ocv_offsets_cut1[STC3115_OCVTAB_SIZE];
	int charge_full_design_uah;
	int voltage_min_design_uv;
	int cnom_mah;

	u8 id;
	u8 ram[STC3115_RAM_SIZE];

	/* last raw sample */
	int status;
	int hrsoc;
	int conv_counter;
	int current_ma;
	int voltage_mv;
	int temp;			/* 0.1 C */
	int ocv_mv;
	int cc_adj;
	int vm_adj;

	/* algorithm state */
	int soc;			/* 0.1 % */
	int avg_soc;
	int avg_voltage;
	int avg_current;
	int avg_temp;
	int acc_soc;
	int acc_voltage;
	int acc_current;
	int acc_temp;
	int batt_state;
	bool gg_vm;
	bool last_vm;
	int last_hrsoc;
	int last_temp;

	/* reported values */
	bool valid;
	bool present;
	int rep_soc;			/* 0.1 % */
	int rep_voltage_mv;
	int rep_avg_voltage_mv;
	int rep_ocv_mv;
	int rep_current_ma;
	int rep_avg_current_ma;
	int rep_temp;			/* 0.1 C */
};

static int stc3115_capacity(struct stc3115 *gg);
static int stc3115_read16(struct stc3115 *gg, unsigned int reg, int *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(gg->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = get_unaligned_le16(buf);
	return 0;
}

static int stc3115_write16(struct stc3115 *gg, unsigned int reg, int val)
{
	u8 buf[2];

	put_unaligned_le16(val, buf);
	return regmap_bulk_write(gg->regmap, reg, buf, sizeof(buf));
}

/* value * factor / 4096 with rounding, as done by the reference code */
static int stc3115_conv(int value, int factor)
{
	int v = (value * factor) >> 11;

	return (v + 1) / 2;
}

static int stc3115_interpolate(int x, const int *tabx, const int *taby)
{
	int n = STC3115_NTEMP;
	int i, y;

	if (x >= tabx[0])
		return taby[0];
	if (x <= tabx[n - 1])
		return taby[n - 1];

	for (i = 1; i < n; i++)
		if (x > tabx[i])
			break;

	y = (taby[i - 1] - taby[i]) * (x - tabx[i]) * 2 /
	    (tabx[i - 1] - tabx[i]);
	y = (y + 1) / 2;

	return y + taby[i];
}

/* CRC-8, polynomial x^8 + x^2 + x + 1, initial value 0 */
static u8 stc3115_crc8(const u8 *data, int len)
{
	unsigned int crc = 0;
	int i, j;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (j = 0; j < 8; j++) {
			crc <<= 1;
			if (crc & 0x100)
				crc ^= 0x07;
		}
	}

	return crc & 0xff;
}

static int stc3115_ram_get16(struct stc3115 *gg, int off)
{
	return get_unaligned_le16(&gg->ram[off]);
}

static void stc3115_ram_put16(struct stc3115 *gg, int off, int val)
{
	put_unaligned_le16(val, &gg->ram[off]);
}

static bool stc3115_ram_valid(struct stc3115 *gg)
{
	return stc3115_ram_get16(gg, STC3115_RAM_TSTWORD) ==
		STC3115_RAM_TSTWORD_VAL &&
	       stc3115_crc8(gg->ram, STC3115_RAM_SIZE) == 0;
}

static void stc3115_ram_init(struct stc3115 *gg)
{
	memset(gg->ram, 0, sizeof(gg->ram));
	stc3115_ram_put16(gg, STC3115_RAM_TSTWORD, STC3115_RAM_TSTWORD_VAL);
	stc3115_ram_put16(gg, STC3115_RAM_CC_CNF, gg->cc_cnf);
	stc3115_ram_put16(gg, STC3115_RAM_VM_CNF, gg->vm_cnf);
}

static int stc3115_ram_read(struct stc3115 *gg)
{
	return regmap_bulk_read(gg->regmap, STC3115_REG_RAM, gg->ram,
				STC3115_RAM_SIZE);
}

static int stc3115_ram_write(struct stc3115 *gg)
{
	gg->ram[STC3115_RAM_CRC] = stc3115_crc8(gg->ram, STC3115_RAM_CRC);

	return regmap_bulk_write(gg->regmap, STC3115_REG_RAM, gg->ram,
				 STC3115_RAM_SIZE);
}

static int stc3115_check_id(struct stc3115 *gg)
{
	unsigned int id;
	int ret;

	ret = regmap_read(gg->regmap, STC3115_REG_ID, &id);
	if (ret)
		return ret;

	if (id != STC3115_ID && id != STC3115_ID_CUT1)
		return -ENODEV;

	gg->id = id;
	return 0;
}

/* returns the status word (REG_MODE | REG_CTRL << 8) or a negative errno */
static int stc3115_read_status(struct stc3115 *gg)
{
	int ret, val;

	ret = stc3115_check_id(gg);
	if (ret)
		return ret;

	ret = stc3115_read16(gg, STC3115_REG_MODE, &val);
	if (ret)
		return ret;

	return val & 0x7fff;
}

static int stc3115_run_mode(struct stc3115 *gg)
{
	unsigned int mode = STC3115_MODE_GG_RUN | STC3115_MODE_ALM_ENA;

	if (gg->vmode)
		mode |= STC3115_MODE_VMODE;

	return regmap_write(gg->regmap, STC3115_REG_MODE, mode);
}

static int stc3115_clear_adj(struct stc3115 *gg, bool vm)
{
	if (gg->id == STC3115_ID_CUT1)
		return regmap_write(gg->regmap, vm ? STC3115_REG_VM_ADJ_HIGH :
				    STC3115_REG_CC_ADJ_HIGH, 0);

	return regmap_update_bits(gg->regmap, STC3115_REG_MODE,
				  vm ? STC3115_MODE_CLR_VM_ADJ :
				  STC3115_MODE_CLR_CC_ADJ,
				  vm ? STC3115_MODE_CLR_VM_ADJ :
				  STC3115_MODE_CLR_CC_ADJ);
}

/* program the algorithm parameters and (re)start the gauge */
static int stc3115_set_param(struct stc3115 *gg)
{
	const u8 *ocvtab;
	int ret, val;

	/* GG_RUN = 0 while changing the algorithm parameters */
	ret = regmap_write(gg->regmap, STC3115_REG_MODE, STC3115_MODE_VMODE);
	if (ret)
		return ret;

	ocvtab = gg->id == STC3115_ID_CUT1 ? gg->ocv_offsets_cut1 :
					     gg->ocv_offsets;
	ret = regmap_bulk_write(gg->regmap, STC3115_REG_OCVTAB, ocvtab,
				STC3115_OCVTAB_SIZE);
	if (ret)
		return ret;

	if (gg->alarm_soc) {
		ret = regmap_write(gg->regmap, STC3115_REG_ALARM_SOC,
				   gg->alarm_soc * 2);
		if (ret)
			return ret;
	}

	if (gg->alarm_mv) {
		val = (gg->alarm_mv << 9) / STC3115_VOLTAGE_FACTOR;
		ret = regmap_write(gg->regmap, STC3115_REG_ALARM_VOLTAGE, val);
		if (ret)
			return ret;
	}

	if (gg->relax_ma) {
		val = (gg->relax_ma << 9) / gg->current_factor;
		ret = regmap_write(gg->regmap, STC3115_REG_CURRENT_THRES, val);
		if (ret)
			return ret;
	}

	val = stc3115_ram_get16(gg, STC3115_RAM_CC_CNF);
	if (val) {
		ret = stc3115_write16(gg, STC3115_REG_CC_CNF, val);
		if (ret)
			return ret;
	}

	val = stc3115_ram_get16(gg, STC3115_RAM_VM_CNF);
	if (val) {
		ret = stc3115_write16(gg, STC3115_REG_VM_CNF, val);
		if (ret)
			return ret;
	}

	/* clear PORDET and BATFAIL, release ALM pin, reset conv counter */
	ret = regmap_write(gg->regmap, STC3115_REG_CTRL,
			   STC3115_CTRL_IO0DATA | STC3115_CTRL_GG_RST);
	if (ret)
		return ret;

	return stc3115_run_mode(gg);
}

/* fresh start: estimate SOC from the OCV with the new OCV curve */
static int stc3115_startup(struct stc3115 *gg)
{
	int ret, ocv;

	ret = stc3115_read_status(gg);
	if (ret < 0)
		return ret;

	ret = stc3115_read16(gg, STC3115_REG_OCV, &ocv);
	if (ret)
		return ret;

	ret = stc3115_set_param(gg);
	if (ret)
		return ret;

	return stc3115_write16(gg, STC3115_REG_OCV, ocv);
}

/* warm start: keep counting from the SOC saved in RAM */
static int stc3115_restore(struct stc3115 *gg)
{
	int ret;

	ret = stc3115_read_status(gg);
	if (ret < 0)
		return ret;

	ret = stc3115_set_param(gg);
	if (ret)
		return ret;

	if (gg->ram[STC3115_RAM_GG_STATUS] == STC3115_GG_RUNNING)
		ret = stc3115_write16(gg, STC3115_REG_SOC,
				      gg->ram[STC3115_RAM_SOC] * 512);

	return ret;
}

static int stc3115_init_chip(struct stc3115 *gg)
{
	int ret, status;

	ret = stc3115_ram_read(gg);
	if (ret)
		return ret;

	if (!stc3115_ram_valid(gg)) {
		dev_dbg(gg->dev, "RAM invalid, starting from OCV\n");
		stc3115_ram_init(gg);
		ret = stc3115_startup(gg);
	} else {
		status = stc3115_read_status(gg);
		if (status < 0)
			return status;

		if (status & (STC3115_ST_BATFAIL | STC3115_ST_PORDET)) {
			dev_dbg(gg->dev, "reset detected, starting from OCV\n");
			ret = stc3115_startup(gg);
		} else {
			dev_dbg(gg->dev, "restoring saved state\n");
			ret = stc3115_restore(gg);
		}
	}
	if (ret)
		return ret;

	gg->ram[STC3115_RAM_GG_STATUS] = STC3115_GG_INIT;
	gg->batt_state = STC3115_BATT_IDLE;

	return stc3115_ram_write(gg);
}

static int stc3115_read_data(struct stc3115 *gg)
{
	u8 data[15];
	int ret, val;

	ret = stc3115_check_id(gg);
	if (ret)
		return ret;

	ret = regmap_bulk_read(gg->regmap, STC3115_REG_MODE, data,
			       sizeof(data));
	if (ret)
		return ret;

	gg->status = (data[0] | data[1] << 8) & 0x7fff;
	gg->gg_vm = !!(gg->status & STC3115_ST_GGVM);

	gg->hrsoc = get_unaligned_le16(&data[STC3115_REG_SOC]);
	gg->conv_counter = get_unaligned_le16(&data[STC3115_REG_COUNTER]);

	val = get_unaligned_le16(&data[STC3115_REG_CURRENT]) & 0x3fff;
	val = sign_extend32(val, 13);
	gg->current_ma = stc3115_conv(val, gg->current_factor);

	val = get_unaligned_le16(&data[STC3115_REG_VOLTAGE]) & 0x0fff;
	val = sign_extend32(val, 11);
	gg->voltage_mv = stc3115_conv(val, STC3115_VOLTAGE_FACTOR);

	gg->temp = (s8)data[STC3115_REG_TEMPERATURE] * 10;

	gg->cc_adj = (s8)data[STC3115_REG_CC_ADJ_HIGH];	/* 0.5 % */
	gg->vm_adj = (s8)data[STC3115_REG_VM_ADJ_HIGH];

	val = get_unaligned_le16(&data[STC3115_REG_OCV]) & 0x3fff;
	val = sign_extend32(val, 13);
	gg->ocv_mv = (stc3115_conv(val, STC3115_VOLTAGE_FACTOR) + 2) / 4;

	return 0;
}

/* apply the capacity derating at the given temperature (0.1 C) */
static int stc3115_compensate_soc(struct stc3115 *gg, int soc, int temp)
{
	int r, v;

	r = stc3115_interpolate(temp / 10, stc3115_temp_table,
				gg->cap_derating);
	v = (soc - r) * STC3115_MAX_SOC * 2 / (STC3115_MAX_SOC - r);
	v = (v + 1) / 2;

	return clamp(v, 0, STC3115_MAX_SOC);
}

/* scale the voltage-mode gain with temperature (0.1 C) */
static int stc3115_compensate_vm(struct stc3115 *gg, int temp)
{
	unsigned int mode;
	int ret, r, vm_cnf;

	r = stc3115_interpolate(temp / 10, stc3115_temp_table,
				stc3115_vm_temp_table);
	vm_cnf = gg->vm_cnf * r / 100;
	stc3115_ram_put16(gg, STC3115_RAM_VM_CNF, vm_cnf);

	ret = regmap_write(gg->regmap, STC3115_REG_MODE,
			   (gg->status & 0xff) & ~STC3115_MODE_GG_RUN);
	if (ret)
		return ret;

	ret = stc3115_write16(gg, STC3115_REG_VM_CNF, vm_cnf);
	if (ret)
		return ret;

	ret = stc3115_run_mode(gg);
	if (ret || gg->vmode)
		return ret;

	/* stay in the mode the gauge was running in */
	mode = STC3115_MODE_GG_RUN | STC3115_MODE_ALM_ENA;
	mode |= gg->gg_vm ? STC3115_MODE_FORCE_VM : STC3115_MODE_FORCE_CC;

	return regmap_write(gg->regmap, STC3115_REG_MODE, mode);
}

/* adaptive gain update on a VM -> CC transition */
static void stc3115_update_param(struct stc3115 *gg)
{
	int cc_cnf, vm_cnf, adj;

	if (gg->gg_vm == gg->last_vm)
		return;

	gg->last_vm = gg->gg_vm;
	if (gg->gg_vm)
		return;

	adj = clamp(gg->cc_adj, -20, 20);
	if (adj >= -2 && adj <= 2)
		return;

	if (gg->avg_temp / 10 > STC3115_TEMP_MIN_ADJ) {
		cc_cnf = stc3115_ram_get16(gg, STC3115_RAM_CC_CNF);
		vm_cnf = stc3115_ram_get16(gg, STC3115_RAM_VM_CNF);

		if (gg->last_hrsoc < gg->hrsoc)
			adj = -adj;

		vm_cnf += vm_cnf * adj / 200;
		cc_cnf += cc_cnf * adj / 200;
		gg->cnom_mah += gg->cnom_mah * adj / 200;

		stc3115_ram_put16(gg, STC3115_RAM_CC_CNF, cc_cnf);
		stc3115_ram_put16(gg, STC3115_RAM_VM_CNF, vm_cnf);
	}

	stc3115_clear_adj(gg, false);
	stc3115_clear_adj(gg, true);
	gg->last_hrsoc = gg->hrsoc;
}

/* mixed mode state machine: detects the end of charge */
static void stc3115_mm_fsm(struct stc3115 *gg)
{
	switch (gg->batt_state) {
	case STC3115_BATT_CHARGING:
		if (gg->avg_current < STC3115_CHG_MIN_CURRENT)
			gg->batt_state = STC3115_BATT_ENDCHARG;
		break;
	case STC3115_BATT_ENDCHARG:
		if (gg->current_ma > STC3115_CHG_MIN_CURRENT)
			gg->batt_state = STC3115_BATT_CHARGING;
		else if (gg->avg_current < STC3115_CHG_END_CURRENT)
			gg->batt_state = STC3115_BATT_IDLE;
		else if (gg->current_ma > STC3115_CHG_END_CURRENT &&
			 gg->voltage_mv > STC3115_BATT_CHG_VOLTAGE)
			gg->batt_state = STC3115_BATT_FULCHARG;
		break;
	case STC3115_BATT_FULCHARG:
		if (gg->current_ma > STC3115_CHG_MIN_CURRENT) {
			gg->batt_state = STC3115_BATT_CHARGING;
		} else if (gg->avg_current < STC3115_CHG_END_CURRENT) {
			if (gg->avg_voltage > STC3115_BATT_CHG_VOLTAGE) {
				/* end of charge: force 100 % */
				stc3115_write16(gg, STC3115_REG_SOC,
						STC3115_MAX_HRSOC);
				stc3115_clear_adj(gg, true);
				stc3115_clear_adj(gg, false);
				gg->soc = STC3115_MAX_SOC;
				gg->last_hrsoc = STC3115_MAX_HRSOC;
			}
			gg->batt_state = STC3115_BATT_IDLE;
		}
		break;
	case STC3115_BATT_IDLE:
		if (gg->current_ma > STC3115_CHG_END_CURRENT)
			gg->batt_state = STC3115_BATT_CHARGING;
		else if (gg->current_ma < STC3115_APP_MIN_CURRENT)
			gg->batt_state = STC3115_BATT_DISCHARG;
		break;
	case STC3115_BATT_DISCHARG:
		if (gg->current_ma > STC3115_APP_MIN_CURRENT)
			gg->batt_state = STC3115_BATT_IDLE;
		else if (gg->avg_voltage < STC3115_BATT_MIN_VOLTAGE)
			gg->batt_state = STC3115_BATT_LOWBATT;
		break;
	case STC3115_BATT_LOWBATT:
		if (gg->avg_voltage > STC3115_BATT_MIN_VOLTAGE + 50)
			gg->batt_state = STC3115_BATT_IDLE;
		break;
	default:
		gg->batt_state = STC3115_BATT_IDLE;
		break;
	}

	if (gg->adaptive)
		stc3115_update_param(gg);
}

static int stc3115_update(struct stc3115 *gg)
{
	int ret, v;

	ret = stc3115_read_data(gg);
	if (ret)
		return ret;

	ret = stc3115_ram_read(gg);
	if (ret)
		return ret;

	if (!stc3115_ram_valid(gg)) {
		stc3115_ram_init(gg);
		gg->ram[STC3115_RAM_GG_STATUS] = STC3115_GG_INIT;
	}

	if (gg->status & STC3115_ST_BATFAIL) {
		gg->present = false;
		if (gg->conv_counter > 0) {
			gg->rep_voltage_mv = gg->voltage_mv;
			gg->rep_soc = (gg->hrsoc * 10 + 256) / 512;
		}
		gg->valid = true;
		return 0;
	}
	gg->present = true;

	if (!(gg->status & STC3115_ST_RUN)) {
		dev_dbg(gg->dev, "gauge stopped, restoring\n");
		ret = stc3115_restore(gg);
		if (ret)
			return ret;
		gg->ram[STC3115_RAM_GG_STATUS] = STC3115_GG_INIT;
	}

	gg->soc = (gg->hrsoc * 10 + 256) / 512;
	if (gg->soc < 5)
		gg->soc = 0;
	else if (gg->soc < 30)
		gg->soc = (gg->soc - 5) * 30 / 25;

	if (gg->ram[STC3115_RAM_GG_STATUS] == STC3115_GG_INIT &&
	    gg->conv_counter > STC3115_VCOUNT) {
		ret = stc3115_compensate_vm(gg, gg->temp);
		if (ret)
			return ret;
		gg->last_temp = gg->temp;

		gg->avg_voltage = gg->voltage_mv;
		gg->avg_current = gg->current_ma;
		gg->avg_temp = gg->temp;
		gg->avg_soc = stc3115_compensate_soc(gg, gg->soc, gg->temp);
		gg->acc_voltage = gg->avg_voltage * STC3115_AVGFILTER;
		gg->acc_current = gg->avg_current * STC3115_AVGFILTER;
		gg->acc_temp = gg->avg_temp * STC3115_AVGFILTER;
		gg->acc_soc = gg->avg_soc * STC3115_AVGFILTER;

		gg->last_hrsoc = gg->hrsoc;
		gg->last_vm = gg->gg_vm;

		gg->ram[STC3115_RAM_GG_STATUS] = STC3115_GG_RUNNING;
	}

	if (gg->ram[STC3115_RAM_GG_STATUS] != STC3115_GG_RUNNING) {
		/* not enough conversions yet, assume 25 C */
		gg->rep_soc = stc3115_compensate_soc(gg, gg->soc, 250);
		gg->rep_voltage_mv = gg->voltage_mv;
		gg->rep_avg_voltage_mv = gg->voltage_mv;
		gg->rep_ocv_mv = gg->ocv_mv;
		gg->rep_current_ma = 0;
		gg->rep_avg_current_ma = 0;
		gg->rep_temp = 250;
	} else {
		gg->soc = stc3115_compensate_soc(gg, gg->soc, gg->temp);

		/*
		 * Fade out the last 200 mV above the cut-off voltage. Add back
		 * the drop caused by the discharge current first: otherwise a
		 * short load takes the reported capacity close to zero.
		 */
		v = gg->avg_voltage;
		if (!gg->vmode && gg->avg_current < 0)
			v -= gg->avg_current * STC3115_RINT_MOHM / 1000;

		if (v < gg->app_min_mv && gg->soc < 100) {
			gg->soc = 0;
		} else if (v < gg->app_min_mv + 200) {
			gg->soc = gg->soc * (v - gg->app_min_mv) / 200;
			if (gg->soc < 0)
				gg->soc = 0;
		}

		gg->acc_voltage += gg->voltage_mv - gg->avg_voltage;
		gg->acc_current += gg->current_ma - gg->avg_current;
		gg->acc_temp += gg->temp - gg->avg_temp;
		gg->acc_soc += gg->soc - gg->avg_soc;

		gg->avg_voltage = (gg->acc_voltage + STC3115_AVGFILTER / 2) /
				  STC3115_AVGFILTER;
		gg->avg_current = (gg->acc_current + STC3115_AVGFILTER / 2) /
				  STC3115_AVGFILTER;
		gg->avg_temp = (gg->acc_temp + STC3115_AVGFILTER / 2) /
			       STC3115_AVGFILTER;
		gg->avg_soc = (gg->acc_soc + STC3115_AVGFILTER / 2) /
			      STC3115_AVGFILTER;

		if (gg->vmode) {
			if (gg->avg_temp > gg->last_temp + STC3115_DELTA_TEMP ||
			    gg->avg_temp < gg->last_temp - STC3115_DELTA_TEMP) {
				gg->last_temp = gg->avg_temp;
				stc3115_compensate_vm(gg, gg->avg_temp);
			}
		} else {
			stc3115_mm_fsm(gg);
		}

		gg->rep_soc = gg->soc;
		gg->rep_voltage_mv = gg->voltage_mv;
		gg->rep_avg_voltage_mv = gg->avg_voltage;
		gg->rep_ocv_mv = gg->ocv_mv;
		gg->rep_temp = gg->temp;
		if (gg->vmode) {
			/* no current measurement in voltage mode */
			gg->rep_current_ma = 0;
			gg->rep_avg_current_ma = 0;
		} else {
			gg->rep_current_ma = gg->current_ma;
			gg->rep_avg_current_ma = gg->avg_current;
		}
	}

	gg->valid = true;

	if (gg->peak_ma > 0 && stc3115_capacity(gg) != gg->last_capacity) {
		gg->last_capacity = stc3115_capacity(gg);
		dev_info(gg->dev, "capacity %d%% (chip %d.%d%%, %d mV, %d mA)\n",
			 gg->last_capacity, gg->rep_soc / 10, gg->rep_soc % 10,
			 gg->rep_voltage_mv, gg->rep_current_ma);
	}

	stc3115_ram_put16(gg, STC3115_RAM_HRSOC, gg->hrsoc);
	/*
	 * Save the gauge's own SOC: it is written back into the gauge on the
	 * next boot, so it must not carry the corrections made above.
	 */
	gg->ram[STC3115_RAM_SOC] = min((gg->hrsoc + 256) / 512, 100);

	return stc3115_ram_write(gg);
}

/* typical Li-ion open-circuit voltage (mV) -> SOC (0.1 %) */
static const int stc3115_ocv_mv[] = { 3300, 3500, 3600, 3700, 3750, 3800, 3900, 4000, 4100, 4200 };
static const int stc3115_ocv_soc[] = { 0, 80, 150, 300, 400, 500, 620, 750, 880, 1000 };

static int stc3115_ocv_to_soc(int mv)
{
	int i, n = ARRAY_SIZE(stc3115_ocv_mv);

	if (mv <= stc3115_ocv_mv[0])
		return 0;
	for (i = 1; i < n; i++)
		if (mv < stc3115_ocv_mv[i])
			return stc3115_ocv_soc[i - 1] +
			       (stc3115_ocv_soc[i] - stc3115_ocv_soc[i - 1]) *
			       (mv - stc3115_ocv_mv[i - 1]) /
			       (stc3115_ocv_mv[i] - stc3115_ocv_mv[i - 1]);
	return STC3115_MAX_SOC;
}

/*
 * Rescale the reported SOC so that 0 % is where the pack can no longer carry a
 * load peak: UVLO + peak_ma * R. R is fixed: a value learned from the boot load
 * pushed the reading to 0 % and shut the tablet down.
 */
#define STC3115_PACK_R_MOHM	300

static int stc3115_usable_soc(struct stc3115 *gg, int soc)
{
	int empty_mv, floor;

	if (gg->peak_ma <= 0 || gg->vmode)
		return soc;

	empty_mv = clamp(gg->app_min_mv + gg->peak_ma * STC3115_PACK_R_MOHM / 1000,
			 3500, 3650);
	floor = stc3115_ocv_to_soc(empty_mv);
	/* at least 1 % until the chip itself reads empty */
	return max((soc - floor) * STC3115_MAX_SOC / (STC3115_MAX_SOC - floor),
		   min(soc, 10));
}

static int stc3115_capacity(struct stc3115 *gg)
{
	return min((stc3115_usable_soc(gg, gg->rep_soc) + 5) / 10, 100);
}

static int stc3115_get_status(struct stc3115 *gg)
{
	union power_supply_propval val;
	int current_ma, capacity, supplied;
	bool present;

	if (!power_supply_get_property_from_supplier(gg->psy,
						     POWER_SUPPLY_PROP_STATUS,
						     &val))
		return val.intval;

	mutex_lock(&gg->lock);
	present = gg->present;
	current_ma = gg->rep_current_ma;
	capacity = stc3115_capacity(gg);
	mutex_unlock(&gg->lock);

	if (!present)
		return POWER_SUPPLY_STATUS_UNKNOWN;

	if (current_ma > STC3115_CHG_END_CURRENT)
		return POWER_SUPPLY_STATUS_CHARGING;
	if (current_ma < STC3115_APP_MIN_CURRENT)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	supplied = power_supply_am_i_supplied(gg->psy);
	if (supplied == 0)
		return POWER_SUPPLY_STATUS_DISCHARGING;
	if (capacity >= 100)
		return POWER_SUPPLY_STATUS_FULL;

	return POWER_SUPPLY_STATUS_NOT_CHARGING;
}

static enum power_supply_property stc3115_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
};

static int stc3115_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct stc3115 *gg = power_supply_get_drvdata(psy);
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = stc3115_get_status(gg);
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		if (gg->voltage_min_design_uv <= 0)
			return -ENODATA;
		val->intval = gg->voltage_min_design_uv;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (gg->charge_full_design_uah <= 0)
			return -ENODATA;
		val->intval = gg->charge_full_design_uah;
		return 0;
	default:
		break;
	}

	mutex_lock(&gg->lock);

	if (!gg->valid) {
		ret = -ENODATA;
		goto out;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = gg->present;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = gg->rep_voltage_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		val->intval = gg->rep_avg_voltage_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = gg->rep_ocv_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = gg->rep_current_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		val->intval = gg->rep_avg_current_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (gg->cnom_mah <= 0) {
			ret = -ENODATA;
			break;
		}
		val->intval = gg->cnom_mah * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		if (gg->cnom_mah <= 0) {
			ret = -ENODATA;
			break;
		}
		val->intval = gg->cnom_mah * gg->rep_soc;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = stc3115_capacity(gg);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = gg->rep_temp;
		break;
	default:
		ret = -EINVAL;
		break;
	}

out:
	mutex_unlock(&gg->lock);
	return ret;
}

static void stc3115_work(struct work_struct *work)
{
	struct stc3115 *gg = container_of(work, struct stc3115, work.work);
	int old_cap, old_dir, dir, ret;
	bool old_present, changed;

	mutex_lock(&gg->lock);

	old_cap = stc3115_capacity(gg);
	old_present = gg->present;
	old_dir = gg->rep_current_ma > STC3115_CHG_END_CURRENT ? 1 :
		  gg->rep_current_ma < STC3115_APP_MIN_CURRENT ? -1 : 0;

	ret = stc3115_update(gg);
	if (ret)
		dev_err_ratelimited(gg->dev, "update failed: %d\n", ret);

	dir = gg->rep_current_ma > STC3115_CHG_END_CURRENT ? 1 :
	      gg->rep_current_ma < STC3115_APP_MIN_CURRENT ? -1 : 0;
	changed = !ret && (old_cap != stc3115_capacity(gg) ||
			   old_present != gg->present || old_dir != dir);

	mutex_unlock(&gg->lock);

	if (changed)
		power_supply_changed(gg->psy);

	queue_delayed_work(system_freezable_wq, &gg->work,
			   msecs_to_jiffies(STC3115_POLL_MS));
}

static irqreturn_t stc3115_irq(int irq, void *data)
{
	struct stc3115 *gg = data;
	unsigned int ctrl;
	int ret;

	mutex_lock(&gg->lock);
	ret = regmap_read(gg->regmap, STC3115_REG_CTRL, &ctrl);
	if (!ret) {
		dev_dbg(gg->dev, "alarm, CTRL=%#x\n", ctrl);
		/* clear the alarm flags, keep the ALM pin released */
		ctrl &= ~(STC3115_CTRL_ALM_SOC | STC3115_CTRL_ALM_VOLT |
			  STC3115_CTRL_GG_RST);
		ctrl |= STC3115_CTRL_IO0DATA;
		ret = regmap_write(gg->regmap, STC3115_REG_CTRL, ctrl);
	}
	mutex_unlock(&gg->lock);

	if (ret)
		return IRQ_NONE;

	mod_delayed_work(system_freezable_wq, &gg->work, 0);

	return IRQ_HANDLED;
}

static const struct power_supply_desc stc3115_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= stc3115_props,
	.num_properties	= ARRAY_SIZE(stc3115_props),
	.get_property	= stc3115_get_property,
};

static int stc3115_read_ocv_table(struct stc3115 *gg, const char *name,
				  u8 *tab)
{
	struct device_node *np = gg->dev->of_node;
	int ret;

	ret = of_property_count_u8_elems(np, name);
	if (ret == -EINVAL)
		return -ENOENT;		/* absent */
	if (ret != STC3115_OCVTAB_SIZE) {
		dev_err(gg->dev, "%s must have %d entries\n", name,
			STC3115_OCVTAB_SIZE);
		return -EINVAL;
	}

	return of_property_read_u8_array(np, name, tab, STC3115_OCVTAB_SIZE);
}

static int stc3115_parse_dt(struct stc3115 *gg)
{
	struct device_node *np = gg->dev->of_node;
	struct power_supply_battery_info info;
	u32 val;
	int ret;

	if (!of_property_read_u32(np, "shunt-resistor-micro-ohms", &val) &&
	    val)
		gg->rsense_uohm = val;
	else
		gg->rsense_uohm = STC3115_DEF_RSENSE_UOHM;
	gg->current_factor = STC3115_CURRENT_FACTOR_MOHM * 1000 /
			     gg->rsense_uohm;
	if (!gg->current_factor) {
		dev_err(gg->dev, "invalid shunt resistor value\n");
		return -EINVAL;
	}

	ret = power_supply_get_battery_info(gg->psy, &info);
	if (ret) {
		dev_warn(gg->dev, "no monitored-battery: %d\n", ret);
	} else {
		if (info.charge_full_design_uah > 0)
			gg->charge_full_design_uah =
				info.charge_full_design_uah;
		if (info.voltage_min_design_uv > 0)
			gg->voltage_min_design_uv = info.voltage_min_design_uv;
	}
	if (!of_property_read_u32(np, "st,peak-current-microamp", &val))
		gg->peak_ma = val / 1000;
	gg->cnom_mah = gg->charge_full_design_uah / 1000;
	gg->app_min_mv = gg->voltage_min_design_uv > 0 ?
			 gg->voltage_min_design_uv / 1000 :
			 STC3115_APP_MIN_VOLTAGE;

	if (!of_property_read_u32(np, "st,cc-config", &val) && val)
		gg->cc_cnf = val;
	else if (gg->cnom_mah > 0)
		/* datasheet: CC_cnf = Rsense[mOhm] * Cnom[mAh] / 49.556 */
		gg->cc_cnf = DIV_ROUND_CLOSEST(gg->rsense_uohm * gg->cnom_mah,
					       49556);
	else
		gg->cc_cnf = 0;		/* keep the chip default */

	if (!of_property_read_u32(np, "st,vm-config", &val) && val)
		gg->vm_cnf = val;
	else
		gg->vm_cnf = STC3115_DEF_VM_CNF;

	if (gg->cc_cnf > 0xffff || gg->vm_cnf > 0xffff) {
		dev_err(gg->dev, "CC/VM config out of range\n");
		return -EINVAL;
	}

	if (!of_property_read_u32(np, "st,alarm-capacity-percent", &val))
		gg->alarm_soc = min_t(u32, val, 100);
	if (!of_property_read_u32(np, "st,alarm-voltage-microvolt", &val))
		gg->alarm_mv = min_t(u32, val / 1000, 4500);
	if (!of_property_read_u32(np, "st,relax-current-microamp", &val))
		gg->relax_ma = min_t(u32, val / 1000, 5000);

	gg->vmode = of_property_read_bool(np, "st,voltage-mode");
	gg->adaptive = of_property_read_bool(np, "st,adaptive");

	ret = of_property_read_u32_array(np, "st,capacity-derating",
					 (u32 *)gg->cap_derating,
					 STC3115_NTEMP);
	if (ret && ret != -EINVAL) {
		dev_err(gg->dev, "invalid st,capacity-derating\n");
		return ret;
	}

	ret = stc3115_read_ocv_table(gg, "st,ocv-offsets", gg->ocv_offsets);
	if (ret && ret != -ENOENT)
		return ret;

	ret = stc3115_read_ocv_table(gg, "st,ocv-offsets-cut1",
				     gg->ocv_offsets_cut1);
	if (ret == -ENOENT)
		memcpy(gg->ocv_offsets_cut1, gg->ocv_offsets,
		       STC3115_OCVTAB_SIZE);
	else if (ret)
		return ret;

	return 0;
}

static const struct regmap_config stc3115_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= STC3115_REG_MAX,
};

static void stc3115_cancel_work(void *data)
{
	struct stc3115 *gg = data;

	cancel_delayed_work_sync(&gg->work);
}

static int stc3115_probe(struct i2c_client *client,
			 const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct stc3115 *gg;
	int ret;

	gg = devm_kzalloc(dev, sizeof(*gg), GFP_KERNEL);
	if (!gg)
		return -ENOMEM;

	gg->dev = dev;
	mutex_init(&gg->lock);
	INIT_DELAYED_WORK(&gg->work, stc3115_work);
	i2c_set_clientdata(client, gg);

	gg->regmap = devm_regmap_init_i2c(client, &stc3115_regmap_config);
	if (IS_ERR(gg->regmap))
		return PTR_ERR(gg->regmap);

	ret = stc3115_check_id(gg);
	if (ret) {
		dev_err(dev, "STC3115 not found: %d\n", ret);
		return ret;
	}

	psy_cfg.drv_data = gg;
	psy_cfg.of_node = dev->of_node;
	gg->psy = devm_power_supply_register(dev, &stc3115_desc, &psy_cfg);
	if (IS_ERR(gg->psy)) {
		ret = PTR_ERR(gg->psy);
		dev_err(dev, "failed to register power supply: %d\n", ret);
		return ret;
	}

	ret = stc3115_parse_dt(gg);
	if (ret)
		return ret;

	mutex_lock(&gg->lock);
	ret = stc3115_init_chip(gg);
	if (!ret)
		ret = stc3115_update(gg);
	mutex_unlock(&gg->lock);
	if (ret) {
		dev_err(dev, "failed to initialise the gauge: %d\n", ret);
		return ret;
	}

	ret = devm_add_action_or_reset(dev, stc3115_cancel_work, gg);
	if (ret)
		return ret;

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						stc3115_irq, IRQF_ONESHOT,
						dev_name(dev), gg);
		if (ret) {
			dev_err(dev, "failed to request irq %d: %d\n",
				client->irq, ret);
			return ret;
		}
	}

	queue_delayed_work(system_freezable_wq, &gg->work,
			   msecs_to_jiffies(STC3115_POLL_MS));
	power_supply_changed(gg->psy);

	dev_info(dev, "STC3115 (id %#x) CC_cnf=%d VM_cnf=%d Rsense=%u uOhm\n",
		 gg->id, gg->cc_cnf, gg->vm_cnf, gg->rsense_uohm);

	return 0;
}

static int __maybe_unused stc3115_suspend(struct device *dev)
{
	struct stc3115 *gg = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&gg->work);

	return 0;
}

static int __maybe_unused stc3115_resume(struct device *dev)
{
	struct stc3115 *gg = dev_get_drvdata(dev);

	mod_delayed_work(system_freezable_wq, &gg->work, 0);

	return 0;
}

static SIMPLE_DEV_PM_OPS(stc3115_pm_ops, stc3115_suspend, stc3115_resume);

static const struct i2c_device_id stc3115_id[] = {
	{ "stc3115", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, stc3115_id);

static const struct of_device_id stc3115_of_match[] = {
	{ .compatible = "st,stc3115" },
	{ }
};
MODULE_DEVICE_TABLE(of, stc3115_of_match);

static struct i2c_driver stc3115_driver = {
	.driver = {
		.name		= "stc3115",
		.of_match_table	= stc3115_of_match,
		.pm		= &stc3115_pm_ops,
	},
	.probe		= stc3115_probe,
	.id_table	= stc3115_id,
};
module_i2c_driver(stc3115_driver);

MODULE_DESCRIPTION("STMicroelectronics STC3115 fuel gauge driver");
MODULE_LICENSE("GPL v2");

// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/init.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/timekeeping.h>
#include <linux/linear_range.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/power/mt6360_vooc.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/spinlock.h>

#define MT6360_PMU_CORE_CTRL2	0x306
#define MT6360_PMU_CHG_CTRL1	0x311
#define MT6360_PMU_CHG_CTRL2	0x312
#define MT6360_PMU_CHG_CTRL3	0x313
#define MT6360_PMU_CHG_CTRL4	0x314
#define MT6360_PMU_CHG_CTRL5	0x315
#define MT6360_PMU_CHG_CTRL6	0x316
#define MT6360_PMU_CHG_CTRL7	0x317
#define MT6360_PMU_CHG_CTRL8	0x318
#define MT6360_PMU_CHG_CTRL9	0x319
#define MT6360_PMU_CHG_CTRL10	0x31A
#define MT6360_PMU_CHG_CTRL13	0x31D
#define MT6360_PMU_DEVICE_TYPE	0x322
#define MT6360_PMU_HVDCP_DEVICE_TYPE	0x323
#define MT6360_PMU_USB_STATUS1	0x327
#define MT6360_PMU_DPDM_CTRL	0x328
#define MT6360_PMU_CHG_STAT	0x34A
#define MT6360_PMU_CHG_CTRL19	0x361
#define MT6360_PMU_FOD_STAT	0x3E7

/* MT6360_PMU_CHG_CTRL1 */
#define MT6360_FSLP_SHFT	(3)
#define MT6360_FSLP_MASK	BIT(MT6360_FSLP_SHFT)
#define MT6360_OPA_MODE_SHFT	(0)
#define MT6360_OPA_MODE_MASK	BIT(MT6360_OPA_MODE_SHFT)
/* MT6360_PMU_CHG_CTRL2 */
#define MT6360_IINLMTSEL_SHFT	(2)
#define MT6360_IINLMTSEL_MASK	GENMASK(3, 2)
#define MT6360_TE_EN_SHFT	(4)
#define MT6360_TE_EN_MASK	BIT(MT6360_TE_EN_SHFT)
#define MT6360_CHG_EN_SHFT	(0)
#define MT6360_CHG_EN_MASK	BIT(MT6360_CHG_EN_SHFT)
/* MT6360_PMU_CHG_CTRL3 */
#define MT6360_IAICR_SHFT	(2)
#define MT6360_IAICR_MASK	GENMASK(7, 2)
#define MT6360_ILIM_EN_MASK	BIT(0)
/* MT6360_PMU_CHG_CTRL4 */
#define MT6360_VOREG_SHFT	(1)
#define MT6360_VOREG_MASK	GENMASK(7, 1)
/* MT6360_PMU_CHG_CTRL5 */
#define MT6360_VOBST_MASK	GENMASK(7, 2)
/* MT6360_PMU_CHG_CTRL6 */
#define MT6360_VMIVR_SHFT      (1)
#define MT6360_VMIVR_MASK      GENMASK(7, 1)
/* MT6360_PMU_CHG_CTRL7 */
#define MT6360_ICHG_SHFT	(2)
#define MT6360_ICHG_MASK	GENMASK(7, 2)
/* MT6360_PMU_CHG_CTRL8 */
#define MT6360_IPREC_SHFT	(0)
#define MT6360_IPREC_MASK	GENMASK(3, 0)
/* MT6360_PMU_CHG_CTRL9 */
#define MT6360_IEOC_SHFT	(4)
#define MT6360_IEOC_MASK	GENMASK(7, 4)
/* MT6360_PMU_CHG_CTRL10 */
#define MT6360_OTG_OC_MASK	GENMASK(3, 0)
/* MT6360_PMU_CORE_CTRL2 */
#define MT6360_APWDTRST_EN_MASK	BIT(7)
/* MT6360_PMU_CHG_CTRL13 */
#define MT6360_CHG_WDT_EN_MASK	BIT(7)
/* MT6360_PMU_DEVICE_TYPE */
#define MT6360_USBCHGEN_MASK	BIT(7)
/* MT6360_PMU_USB_STATUS1 */
#define MT6360_USB_STATUS_SHFT	(4)
#define MT6360_USB_STATUS_MASK	GENMASK(6, 4)
/* MT6360_PMU_CHG_STAT */
#define MT6360_CHG_STAT_SHFT	(6)
#define MT6360_CHG_STAT_MASK	GENMASK(7, 6)
#define MT6360_VBAT_LVL_MASK	BIT(5)
/* MT6360_PMU_CHG_CTRL19 */
#define MT6360_VINOVP_SHFT	(5)
#define MT6360_VINOVP_MASK	GENMASK(6, 5)
/* MT6360_PMU_FOD_STAT */
#define MT6360_CHRDET_EXT_MASK	BIT(4)

/* uV */
#define MT6360_VMIVR_MIN	3900000
#define MT6360_VMIVR_MAX	13400000
#define MT6360_VMIVR_STEP	100000
/* uA */
#define MT6360_ICHG_MIN		100000
#define MT6360_ICHG_MAX		5000000
#define MT6360_ICHG_STEP	100000
/* uV */
#define MT6360_VOREG_MIN	3900000
#define MT6360_VOREG_MAX	4710000
#define MT6360_VOREG_STEP	10000
/* uA */
#define MT6360_AICR_MIN		100000
#define MT6360_AICR_MAX		3250000
#define MT6360_AICR_STEP	50000
/* uA */
#define MT6360_IPREC_MIN	100000
#define MT6360_IPREC_MAX	850000
#define MT6360_IPREC_STEP	50000
/* uA */
#define MT6360_IEOC_MIN		100000
#define MT6360_IEOC_MAX		850000
#define MT6360_IEOC_STEP	50000

enum {
	MT6360_RANGE_VMIVR,
	MT6360_RANGE_ICHG,
	MT6360_RANGE_VOREG,
	MT6360_RANGE_AICR,
	MT6360_RANGE_IPREC,
	MT6360_RANGE_IEOC,
	MT6360_RANGE_MAX,
};

static const struct linear_range mt6360_chg_range[MT6360_RANGE_MAX] = {
	LINEAR_RANGE_IDX(MT6360_RANGE_VMIVR, 3900000, 0, 0x5F, 100000),
	LINEAR_RANGE_IDX(MT6360_RANGE_ICHG, 100000, 0, 0x31, 100000),
	LINEAR_RANGE_IDX(MT6360_RANGE_VOREG, 3900000, 0, 0x51, 10000),
	LINEAR_RANGE_IDX(MT6360_RANGE_AICR, 100000, 0, 0x3F, 50000),
	LINEAR_RANGE_IDX(MT6360_RANGE_IPREC, 100000, 0, 0x0F, 50000),
	LINEAR_RANGE_IDX(MT6360_RANGE_IEOC, 100000, 0, 0x0F, 50000),
};

struct mt6360_chg_info {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply_desc psy_desc;
	struct power_supply *psy;
	struct power_supply_desc psy_bat_desc;
	struct power_supply *psy_bat;
	struct power_supply_battery_info *bat_info;
	struct iio_channel *chan_vbat;
	struct iio_channel *chan_ibat;
	struct iio_channel *chan_temp;
	struct regulator_dev *otg_rdev;
	struct mutex chgdet_lock;
	u32 vinovp;
	u32 ichg;
	u32 aicr_sdp;
	u32 aicr_cdp;
	u32 aicr_dcp;
	u32 aicr_pd;
	u32 pd_volt;
	u32 default_mivr;
	u32 mivr;
	u32 ieoc;
	u32 iprec;
	bool pwr_rdy;
	bool bc12_en;
	bool vooc_suspended;
	int psy_usb_type;
	int pd_usb_type;
	int ui_soc;
	ktime_t last_soc_update;
	ktime_t last_coulomb_sample;
	s64 coulomb_charge_uas;
	struct mutex soc_lock;
	struct work_struct chrdet_work;
	struct work_struct pd_work;
	struct delayed_work bc12_timeout_work;
	struct notifier_block psy_nb;
	spinlock_t tcpm_lock;
	char tcpm_psy_name[64];
};

enum mt6360_iinlmtsel {
	MT6360_IINLMTSEL_AICR_3250 = 0,
	MT6360_IINLMTSEL_CHG_TYPE,
	MT6360_IINLMTSEL_AICR,
	MT6360_IINLMTSEL_LOWER_LEVEL,
};

enum mt6360_pmu_chg_type {
	MT6360_CHG_TYPE_NOVBUS = 0,
	MT6360_CHG_TYPE_UNDER_GOING,
	MT6360_CHG_TYPE_SDP,
	MT6360_CHG_TYPE_SDPNSTD,
	MT6360_CHG_TYPE_DCP,
	MT6360_CHG_TYPE_CDP,
	MT6360_CHG_TYPE_DISABLE_BC12,
	MT6360_CHG_TYPE_MAX,
};

static int mt6360_get_chrdet_ext_stat(struct mt6360_chg_info *mci,
					     bool *pwr_rdy)
{
	int ret;
	unsigned int regval;

	ret = regmap_read(mci->regmap, MT6360_PMU_FOD_STAT, &regval);
	if (ret < 0)
		return ret;
	*pwr_rdy = (regval & MT6360_CHRDET_EXT_MASK) ? true : false;
	return 0;
}

static int mt6360_charger_get_online(struct mt6360_chg_info *mci,
				     union power_supply_propval *val)
{
	int ret;
	bool pwr_rdy;

	ret = mt6360_get_chrdet_ext_stat(mci, &pwr_rdy);
	if (ret < 0)
		return ret;
	val->intval = pwr_rdy ? true : false;
	return 0;
}

static int mt6360_charger_get_status(struct mt6360_chg_info *mci,
				     union power_supply_propval *val)
{
	int status, ret;
	unsigned int regval;
	bool pwr_rdy;

	ret = mt6360_get_chrdet_ext_stat(mci, &pwr_rdy);
	if (ret < 0)
		return ret;
	if (!pwr_rdy) {
		status = POWER_SUPPLY_STATUS_DISCHARGING;
		goto out;
	}
	if (mci->vooc_suspended) {
		status = POWER_SUPPLY_STATUS_CHARGING;
		goto out;
	}

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_STAT, &regval);
	if (ret < 0)
		return ret;
	regval &= MT6360_CHG_STAT_MASK;
	regval >>= MT6360_CHG_STAT_SHFT;
	switch (regval) {
	case 0x0:
		status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case 0x1:
		status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case 0x2:
		status = POWER_SUPPLY_STATUS_FULL;
		break;
	default:
		/*
		 * 0x3 is the vendor-defined charge-fault state, not an invalid
		 * register value.  The vendor driver reports it as discharging;
		 * returning -EIO here makes every battery status poll fail and
		 * floods userspace with "failed to report `status'" errors.
		 */
		dev_dbg_ratelimited(mci->dev, "charger reports fault status\n");
		status = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	}
out:
	if (!ret)
		val->intval = status;
	return ret;
}

static int mt6360_charger_get_charge_type(struct mt6360_chg_info *mci,
					  union power_supply_propval *val)
{
	int type, ret;
	unsigned int regval;
	u8 chg_stat;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_STAT, &regval);
	if (ret < 0)
		return ret;

	chg_stat = (regval & MT6360_CHG_STAT_MASK) >> MT6360_CHG_STAT_SHFT;
	switch (chg_stat) {
	case 0x01: /* Charge in Progress */
		if (regval & MT6360_VBAT_LVL_MASK)
			type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		else
			type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case 0x00: /* Not Charging */
	case 0x02: /* Charge Done */
	case 0x03: /* Charge Fault */
	default:
		type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	val->intval = type;
	return 0;
}

static int mt6360_charger_get_ichg(struct mt6360_chg_info *mci,
				   union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL7, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_ICHG_MASK) >> MT6360_ICHG_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_ICHG], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_max_ichg(struct mt6360_chg_info *mci,
				       union power_supply_propval *val)
{
	val->intval = MT6360_ICHG_MAX;
	return 0;
}

static int mt6360_charger_get_cv(struct mt6360_chg_info *mci,
				 union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL4, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_VOREG_MASK) >> MT6360_VOREG_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_VOREG], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_max_cv(struct mt6360_chg_info *mci,
				     union power_supply_propval *val)
{
	val->intval = MT6360_VOREG_MAX;
	return 0;
}

static int mt6360_charger_get_aicr(struct mt6360_chg_info *mci,
				   union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL3, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_IAICR_MASK) >> MT6360_IAICR_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_AICR], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_mivr(struct mt6360_chg_info *mci,
				   union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL6, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_VMIVR_MASK) >> MT6360_VMIVR_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_VMIVR], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_iprechg(struct mt6360_chg_info *mci,
				      union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL8, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_IPREC_MASK) >> MT6360_IPREC_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_IPREC], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_ieoc(struct mt6360_chg_info *mci,
				   union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL9, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_IEOC_MASK) >> MT6360_IEOC_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_IEOC], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_set_online(struct mt6360_chg_info *mci,
				     const union power_supply_propval *val)
{
	u8 force_sleep = val->intval ? 0 : 1;
	int ret;

	ret = regmap_update_bits(mci->regmap,
				 MT6360_PMU_CHG_CTRL1,
				 MT6360_FSLP_MASK,
				 force_sleep << MT6360_FSLP_SHFT);
	if (ret)
		return ret;

	/*
	 * Clearing force-sleep alone is not enough: CHG_EN gates the charge
	 * path itself. The boot chain leaves it at whatever it needs, and with
	 * CHG_EN clear the part still reports "charging" in CHG_STAT while the
	 * pack draws no current. Vendor mt6360_chg_enable() drives the same bit.
	 */
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL2,
				  MT6360_CHG_EN_MASK,
				  val->intval ? MT6360_CHG_EN_MASK : 0);
}

static int mt6360_charger_set_ichg(struct mt6360_chg_info *mci,
				   const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_ICHG], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL7,
				  MT6360_ICHG_MASK,
				  sel << MT6360_ICHG_SHFT);
}

static int mt6360_charger_set_cv(struct mt6360_chg_info *mci,
				 const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_VOREG], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL4,
				  MT6360_VOREG_MASK,
				  sel << MT6360_VOREG_SHFT);
}

static int mt6360_charger_set_aicr(struct mt6360_chg_info *mci,
				   const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_AICR], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL3,
				  MT6360_IAICR_MASK,
				  sel << MT6360_IAICR_SHFT);
}

static int mt6360_charger_set_mivr(struct mt6360_chg_info *mci,
				   const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_VMIVR], val->intval, &sel);
	/* VMIVR lives in CHG_CTRL6; CHG_CTRL3 carries IAICR. */
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL6,
				  MT6360_VMIVR_MASK,
				  sel << MT6360_VMIVR_SHFT);
}

static int mt6360_charger_set_iprechg(struct mt6360_chg_info *mci,
				      const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_IPREC], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL8,
				  MT6360_IPREC_MASK,
				  sel << MT6360_IPREC_SHFT);
}

static int mt6360_charger_set_ieoc(struct mt6360_chg_info *mci,
				   const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_IEOC], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL9,
				  MT6360_IEOC_MASK,
				  sel << MT6360_IEOC_SHFT);
}

/*
 * Charge policy.
 *
 * The boot chain leaves the charger running on whatever preloader and LK
 * programmed, and nothing re-applies those values once Linux owns the PMIC.
 * Program the limits we are willing to run with whenever an input is present
 * and stop charging when it goes away, so the charge path is driven by Linux
 * instead of inherited state.
 *
 * The charge voltage (VOREG) is deliberately never touched: it is battery
 * specific and the pack already sits at ~4.23 V at rest, i.e. above a plain
 * 4.20 V setting, so guessing here would risk overcharging. Keep whatever the
 * bootloader selected.
 */
static int mt6360_charger_effective_usb_type(struct mt6360_chg_info *mci)
{
	if (mci->aicr_pd > 0) {
		if (mci->pd_usb_type == POWER_SUPPLY_USB_TYPE_PD ||
		    mci->pd_usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS)
			return POWER_SUPPLY_USB_TYPE_PD;
		if (mci->pd_usb_type == POWER_SUPPLY_USB_TYPE_C)
			return POWER_SUPPLY_USB_TYPE_C;
	}
	return mci->psy_usb_type;
}

static const char *mt6360_charger_usb_type_name(int type)
{
	switch (type) {
	case POWER_SUPPLY_USB_TYPE_SDP:
		return "SDP";
	case POWER_SUPPLY_USB_TYPE_CDP:
		return "CDP";
	case POWER_SUPPLY_USB_TYPE_DCP:
		return "DCP";
	case POWER_SUPPLY_USB_TYPE_C:
		return "USB-C";
	case POWER_SUPPLY_USB_TYPE_PD:
		return "PD";
	default:
		return "unknown";
	}
}

static u32 mt6360_charger_aicr_for_type(struct mt6360_chg_info *mci)
{
	if (mci->aicr_pd)
		return mci->aicr_pd;

	switch (mci->psy_usb_type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		return mci->aicr_cdp;
	case POWER_SUPPLY_USB_TYPE_DCP:
		return mci->aicr_dcp;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		/* Unknown sources are treated as a plain USB port. */
		return mci->aicr_sdp;
	}
}

static void mt6360_charger_apply_policy(struct mt6360_chg_info *mci, bool attached)
{
	union power_supply_propval val = { };
	u32 aicr;
	int ret;

	if (!attached) {
		/* No VBUS: keep the charge path in force-sleep and reset PD/VOOC state. */
		mci->aicr_pd = 0;
		mci->pd_volt = 0;
		mci->pd_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		mci->mivr = mci->default_mivr;
		mci->vooc_suspended = false;
		val.intval = 0;
		ret = mt6360_charger_set_online(mci, &val);
		if (ret)
			dev_warn(mci->dev, "Failed to stop charging: %d\n", ret);
		return;
	}

	if (mci->vooc_suspended) {
		/* Keep MT6360 buck charger suspended while VOOC direct charge is active. */
		val.intval = 0;
		ret = mt6360_charger_set_online(mci, &val);
		if (ret)
			dev_warn(mci->dev, "Failed to keep charger suspended for VOOC: %d\n", ret);
		return;
	}

	if (mci->mivr) {
		val.intval = mci->mivr;
		ret = mt6360_charger_set_mivr(mci, &val);
		if (ret)
			dev_warn(mci->dev, "Failed to set mivr: %d\n", ret);
	}

	if (mci->iprec) {
		val.intval = mci->iprec;
		ret = mt6360_charger_set_iprechg(mci, &val);
		if (ret)
			dev_warn(mci->dev, "Failed to set precharge current: %d\n", ret);
	}

	if (mci->ieoc) {
		val.intval = mci->ieoc;
		ret = mt6360_charger_set_ieoc(mci, &val);
		if (ret)
			dev_warn(mci->dev, "Failed to set termination current: %d\n", ret);
	}

	if (mci->ichg) {
		val.intval = mci->ichg;
		ret = mt6360_charger_set_ichg(mci, &val);
		if (ret)
			dev_warn(mci->dev, "Failed to set charge current: %d\n", ret);
	}

	/* The input limit must be in place before charging is enabled. */
	aicr = mt6360_charger_aicr_for_type(mci);
	if (aicr) {
		val.intval = aicr;
		ret = mt6360_charger_set_aicr(mci, &val);
		if (ret)
			dev_warn(mci->dev, "Failed to set input current limit: %d\n", ret);
	}

	val.intval = 1;
	ret = mt6360_charger_set_online(mci, &val);
	if (ret)
		dev_warn(mci->dev, "Failed to start charging: %d\n", ret);

	dev_info(mci->dev,
		 "charge policy applied: %s type, %u uV mivr, %u uA ichg, %u uA aicr, %u uA ieoc\n",
		 mt6360_charger_usb_type_name(mt6360_charger_effective_usb_type(mci)),
		 mci->mivr, mci->ichg, aicr, mci->ieoc);
}

static int mt6360_charger_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(psy);
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = mt6360_charger_get_online(mci, val);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = mt6360_charger_get_status(mci, val);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = mt6360_charger_get_charge_type(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = mt6360_charger_get_ichg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = mt6360_charger_get_max_ichg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = mt6360_charger_get_cv(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = mt6360_charger_get_max_cv(mci, val);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = mt6360_charger_get_aicr(mci, val);
		break;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		ret = mt6360_charger_get_mivr(mci, val);
		break;
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		ret = mt6360_charger_get_iprechg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = mt6360_charger_get_ieoc(mci, val);
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = mt6360_charger_effective_usb_type(mci);
		break;
	default:
		ret = -ENODATA;
	}
	return ret;
}

static int mt6360_charger_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		/*
		 * Writing 1 re-runs the whole policy instead of only clearing
		 * force-sleep: the boot chain, an earlier test run or userspace
		 * poking input_current_limit can leave limits that have nothing
		 * to do with the source that is actually attached, and "enable
		 * charging" should leave a known state behind. Writing 0 only
		 * stops the charge path and keeps the programmed limits.
		 */
		if (val->intval) {
			union power_supply_propval off = { .intval = 0 };
			bool attached = false;

			ret = mt6360_get_chrdet_ext_stat(mci, &attached);
			if (ret)
				break;
			if (!attached) {
				/* Nothing plugged in: keep the path off. */
				ret = mt6360_charger_set_online(mci, &off);
				break;
			}
			mutex_lock(&mci->chgdet_lock);
			mt6360_charger_apply_policy(mci, true);
			mutex_unlock(&mci->chgdet_lock);
		} else {
			ret = mt6360_charger_set_online(mci, val);
		}
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = mt6360_charger_set_ichg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = mt6360_charger_set_cv(mci, val);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = mt6360_charger_set_aicr(mci, val);
		break;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		ret = mt6360_charger_set_mivr(mci, val);
		break;
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		ret = mt6360_charger_set_iprechg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = mt6360_charger_set_ieoc(mci, val);
		break;
	default:
		ret = -EINVAL;
	}
	return ret;
}

static int mt6360_charger_property_is_writeable(struct power_supply *psy,
					       enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return 1;
	default:
		return 0;
	}
}

static enum power_supply_property mt6360_charger_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

struct mt6360_tcpc_match {
	struct power_supply *psy;
	char name[64];
};

static int mt6360_match_tcpc_child(struct device *dev, void *data)
{
	struct mt6360_tcpc_match *match = data;
	const char *dname = dev_name(dev);
	char psy_name[64];

	if (strncmp(dname, "mt6360-tcpc", 11) != 0)
		return 0;

	snprintf(psy_name, sizeof(psy_name), "tcpm-source-psy-%s", dname);
	match->psy = power_supply_get_by_name(psy_name);
	if (match->psy) {
		strscpy(match->name, psy_name, sizeof(match->name));
		return 1;
	}
	return 0;
}

static struct power_supply *mt6360_find_tcpm_psy(struct mt6360_chg_info *mci)
{
	struct mt6360_tcpc_match match = { };
	unsigned long flags;
	char cached[64];

	spin_lock_irqsave(&mci->tcpm_lock, flags);
	strscpy(cached, mci->tcpm_psy_name, sizeof(cached));
	spin_unlock_irqrestore(&mci->tcpm_lock, flags);

	if (cached[0]) {
		struct power_supply *psy = power_supply_get_by_name(cached);

		if (psy)
			return psy;
	}

	if (mci->dev->parent &&
	    device_for_each_child(mci->dev->parent, &match,
				  mt6360_match_tcpc_child) &&
	    match.psy) {
		spin_lock_irqsave(&mci->tcpm_lock, flags);
		strscpy(mci->tcpm_psy_name, match.name, sizeof(mci->tcpm_psy_name));
		spin_unlock_irqrestore(&mci->tcpm_lock, flags);
		return match.psy;
	}

	return NULL;
}

static void mt6360_charger_sync_tcpm(struct mt6360_chg_info *mci)
{
	struct power_supply *tcpm_psy;
	union power_supply_propval val = { };
	u32 pd_cur = 0, pd_volt = 0, new_mivr = mci->default_mivr;
	int pd_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	int online = 0, cur_max = 0, volt_now = 0;
	int usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	bool changed, had_pd;

	tcpm_psy = mt6360_find_tcpm_psy(mci);
	if (!tcpm_psy)
		return;

	if (!power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_ONLINE, &val))
		online = val.intval;
	if (!power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_USB_TYPE, &val))
		usb_type = val.intval;
	if (!power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val))
		cur_max = val.intval;
	if (!power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val))
		volt_now = val.intval;

	power_supply_put(tcpm_psy);

	if (online && cur_max > 0) {
		pd_cur = cur_max;
		pd_volt = volt_now > 0 ? volt_now : 0;
		pd_usb_type = usb_type;
		if (pd_volt >= 8000000) {
			/* 9V contract: clamp to 2.0A max (18W target), set MIVR to 8.1V */
			if (pd_cur > 2000000)
				pd_cur = 2000000;
			new_mivr = 8100000;
		} else {
			/* 5V contract: clamp to 3.0A max, use DT default MIVR */
			if (pd_cur > 3000000)
				pd_cur = 3000000;
			new_mivr = mci->default_mivr;
		}
	}

	mutex_lock(&mci->chgdet_lock);
	changed = (mci->aicr_pd != pd_cur || mci->pd_volt != pd_volt ||
		   mci->mivr != new_mivr || mci->pd_usb_type != pd_usb_type);
	if (changed) {
		had_pd = mci->aicr_pd > 0;
		mci->aicr_pd = pd_cur;
		mci->pd_volt = pd_volt;
		mci->mivr = new_mivr;
		mci->pd_usb_type = pd_usb_type;
		if (pd_cur > 0)
			dev_info(mci->dev,
				 "Type-C/PD supply negotiated: %u mV, %u uA, MIVR=%u uV\n",
				 pd_volt / 1000, pd_cur, new_mivr);
		else if (had_pd)
			dev_info(mci->dev,
				 "Type-C/PD supply cleared, reverting to BC1.2 limits\n");
		if (mci->pwr_rdy) {
			mt6360_charger_apply_policy(mci, true);
			power_supply_changed(mci->psy);
			if (mci->psy_bat)
				power_supply_changed(mci->psy_bat);
		}
	}
	mutex_unlock(&mci->chgdet_lock);
}

static void mt6360_pd_work(struct work_struct *work)
{
	struct mt6360_chg_info *mci = container_of(work, struct mt6360_chg_info, pd_work);

	mt6360_charger_sync_tcpm(mci);
}

static void mt6360_charger_external_power_changed(struct power_supply *psy)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(psy);

	schedule_work(&mci->pd_work);
}

static int mt6360_psy_notifier_cb(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	struct mt6360_chg_info *mci = container_of(nb, struct mt6360_chg_info, psy_nb);
	struct power_supply *psy = data;
	unsigned long flags;

	if (event != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_OK;
	if (!psy || psy == mci->psy || psy == mci->psy_bat ||
	    !psy->desc || !psy->desc->name)
		return NOTIFY_OK;
	if (strncmp(psy->desc->name, "tcpm-source-psy-", 16) != 0)
		return NOTIFY_OK;
	if (psy->dev.parent && psy->dev.parent->parent &&
	    psy->dev.parent->parent != mci->dev->parent)
		return NOTIFY_OK;

	spin_lock_irqsave(&mci->tcpm_lock, flags);
	strscpy(mci->tcpm_psy_name, psy->desc->name, sizeof(mci->tcpm_psy_name));
	spin_unlock_irqrestore(&mci->tcpm_lock, flags);

	schedule_work(&mci->pd_work);
	return NOTIFY_OK;
}

static void mt6360_psy_unreg_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

static const struct power_supply_desc mt6360_charger_desc = {
	.type			= POWER_SUPPLY_TYPE_USB,
	.properties		= mt6360_charger_properties,
	.num_properties		= ARRAY_SIZE(mt6360_charger_properties),
	.get_property		= mt6360_charger_get_property,
	.set_property		= mt6360_charger_set_property,
	.property_is_writeable	= mt6360_charger_property_is_writeable,
	.external_power_changed	= mt6360_charger_external_power_changed,
	.usb_types		= BIT(POWER_SUPPLY_USB_TYPE_SDP) |
				  BIT(POWER_SUPPLY_USB_TYPE_CDP) |
				  BIT(POWER_SUPPLY_USB_TYPE_DCP) |
				  BIT(POWER_SUPPLY_USB_TYPE_C) |
				  BIT(POWER_SUPPLY_USB_TYPE_PD) |
				  BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
};

static enum power_supply_property mt6360_battery_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int mt6360_battery_get_current_now(struct mt6360_chg_info *mci, int *cur_ua)
{
	int raw = 0, scale_val = 0, scale_val2 = 0, ret;
	s16 sraw;

	if (!mci->chan_ibat)
		return -ENODATA;

	ret = iio_read_channel_raw(mci->chan_ibat, &raw);
	if (ret < 0)
		return ret;

	sraw = (s16)raw;
	ret = iio_read_channel_scale(mci->chan_ibat, &scale_val, &scale_val2);
	if (ret >= 0 && scale_val2 > 0)
		*cur_ua = (int)(((s64)sraw * scale_val * 1000) / scale_val2);
	else
		*cur_ua = (int)sraw * 192;

	return 0;
}

#define BATT_1PCT_UAS (145440000LL)

static int mt6360_battery_get_capacity(struct mt6360_chg_info *mci)
{
	union power_supply_propval status_val = { };
	int cur_ua = 0, v_ocv_uv, volt_uv = 4100000, volt_mv = 0;
	int target_soc = 50, ret, chg_status = POWER_SUPPLY_STATUS_UNKNOWN;
	ktime_t now = ktime_get_boottime();
	s64 elapsed_ms;

	mutex_lock(&mci->soc_lock);

	if (mci->chan_vbat && !iio_read_channel_processed(mci->chan_vbat, &volt_mv))
		volt_uv = volt_mv * 1000;

	mt6360_battery_get_current_now(mci, &cur_ua);

	if (!mt6360_charger_get_status(mci, &status_val))
		chg_status = status_val.intval;

	v_ocv_uv = volt_uv - (int)(((s64)cur_ua * 135) / 1000);
	v_ocv_uv = clamp(v_ocv_uv, 2800000, 4400000);

	if (mci->bat_info && mci->bat_info->ocv_table[0]) {
		ret = power_supply_batinfo_ocv2cap(mci->bat_info, v_ocv_uv, 25);
		if (ret >= 0)
			target_soc = clamp(ret, 0, 100);
	} else {
		if (v_ocv_uv <= 3400000)
			target_soc = 0;
		else if (v_ocv_uv >= 4380000)
			target_soc = 100;
		else
			target_soc = (v_ocv_uv - 3400000) * 100 / (4380000 - 3400000);
	}

	/* Initial boot: initialize ui_soc directly from target_soc */
	if (mci->ui_soc < 0) {
		mci->ui_soc = clamp(target_soc, 1, 100);
		mci->last_soc_update = now;
		mci->last_coulomb_sample = now;
		mci->coulomb_charge_uas = 0;
		ret = mci->ui_soc;
		mutex_unlock(&mci->soc_lock);
		return ret;
	}

	/* Coulomb accumulation: current in uA * seconds = uAs */
	elapsed_ms = ktime_to_ms(ktime_sub(now, mci->last_coulomb_sample));
	if (elapsed_ms > 0) {
		mci->coulomb_charge_uas += (s64)cur_ua * elapsed_ms / 1000;
		mci->last_coulomb_sample = now;
	}

	/* Rate limit and monotonicity filter (MediaTek GM3.0 style) */
	elapsed_ms = ktime_to_ms(ktime_sub(now, mci->last_soc_update));

	if (chg_status == POWER_SUPPLY_STATUS_FULL) {
		/* Float / termination reached: step smoothly to 100% and latch */
		if (mci->ui_soc < 100 && elapsed_ms >= 15000) {
			mci->ui_soc++;
			mci->last_soc_update = now;
			mci->coulomb_charge_uas = 0;
		}
	} else if (chg_status == POWER_SUPPLY_STATUS_CHARGING) {
		/*
		 * Monotonicity: ui_soc CANNOT decrease while charging!
		 * Pacing: increment at most 1% every 20s or on 1% Coulomb accumulation.
		 */
		if (mci->ui_soc < 100 && target_soc > mci->ui_soc) {
			if (elapsed_ms >= 20000 || mci->coulomb_charge_uas >= BATT_1PCT_UAS) {
				mci->ui_soc++;
				mci->last_soc_update = now;
				mci->coulomb_charge_uas = 0;
			}
		}
	} else {
		/*
		 * Discharging / Not charging:
		 * Monotonicity: ui_soc CANNOT increase while discharging!
		 * Pacing: decrement at most 1% every 30s or on 1% Coulomb discharge.
		 */
		if (mci->ui_soc > 0 && target_soc < mci->ui_soc) {
			if (elapsed_ms >= 30000 || mci->coulomb_charge_uas <= -BATT_1PCT_UAS || v_ocv_uv <= 3400000) {
				mci->ui_soc--;
				mci->last_soc_update = now;
				mci->coulomb_charge_uas = 0;
			}
		}
	}

	mci->ui_soc = clamp(mci->ui_soc, 0, 100);
	ret = mci->ui_soc;
	mutex_unlock(&mci->soc_lock);
	return ret;
}

static int mt6360_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(psy);
	int ret, volt_mv = 0, volt_uv = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return mt6360_charger_get_status(mci, val);
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "BLP805";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "OPPO";
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (mci->chan_vbat) {
			ret = iio_read_channel_processed(mci->chan_vbat, &volt_mv);
			if (!ret) {
				val->intval = volt_mv * 1000;
				return 0;
			}
		}
		return -ENODATA;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6360_battery_get_current_now(mci, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (mci->bat_info && mci->bat_info->charge_full_design_uah > 0)
			val->intval = mci->bat_info->charge_full_design_uah;
		else
			val->intval = 4040000;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_NOW: {
		int cap = 0, full = 4040000;
		union power_supply_propval cval;

		if (mci->bat_info && mci->bat_info->charge_full_design_uah > 0)
			full = mci->bat_info->charge_full_design_uah;

		ret = mt6360_battery_get_property(psy, POWER_SUPPLY_PROP_CAPACITY, &cval);
		if (!ret)
			cap = cval.intval;
		val->intval = (int)(((s64)full * cap) / 100);
		return 0;
	}
	case POWER_SUPPLY_PROP_TEMP:
		if (mci->chan_temp) {
			int temp_mv = 0;

			ret = iio_read_channel_processed(mci->chan_temp, &temp_mv);
			if (!ret && temp_mv > 50 && temp_mv < 1750) {
				/*
				 * Standard NTC divider: Vref=1800mV, R_pullup=10000 ohm, B=3950, T0=298.15K (25C).
				 * Linear approximation around 25C (805mV):
				 * T (decidegrees C) ~ 250 + (805 - temp_mv) * 9 / 7
				 */
				val->intval = 250 + ((805 - temp_mv) * 9 / 7);
				return 0;
			}
		}
		val->intval = 250;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV: {
		int cur_ua = 0, v_ocv_uv;

		if (mci->chan_vbat) {
			ret = iio_read_channel_processed(mci->chan_vbat, &volt_mv);
			if (!ret)
				volt_uv = volt_mv * 1000;
		}
		if (volt_uv <= 0)
			volt_uv = 4100000;

		mt6360_battery_get_current_now(mci, &cur_ua);
		v_ocv_uv = volt_uv - (int)(((s64)cur_ua * 135) / 1000);
		val->intval = clamp(v_ocv_uv, 2800000, 4400000);
		return 0;
	}
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = mt6360_battery_get_capacity(mci);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc mt6360_battery_desc = {
	.name			= "battery",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.properties		= mt6360_battery_properties,
	.num_properties		= ARRAY_SIZE(mt6360_battery_properties),
	.get_property		= mt6360_battery_get_property,
	.external_power_changed	= power_supply_changed,
};

static const struct regulator_ops mt6360_chg_otg_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
};

static const struct regulator_desc mt6360_otg_rdesc = {
	.of_match = "usb-otg-vbus-regulator",
	.name = "usb-otg-vbus",
	.ops = &mt6360_chg_otg_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 4425000,
	.uV_step = 25000,
	.n_voltages = 57,
	.vsel_reg = MT6360_PMU_CHG_CTRL5,
	.vsel_mask = MT6360_VOBST_MASK,
	.enable_reg = MT6360_PMU_CHG_CTRL1,
	.enable_mask = MT6360_OPA_MODE_MASK,
};

static void mt6360_bc12_timeout_work(struct work_struct *work)
{
	struct mt6360_chg_info *mci = container_of(work, struct mt6360_chg_info,
						   bc12_timeout_work.work);

	mutex_lock(&mci->chgdet_lock);
	if (mci->bc12_en) {
		dev_warn(mci->dev, "BC1.2 detection timeout, releasing USB PHY\n");
		regmap_update_bits(mci->regmap, MT6360_PMU_DEVICE_TYPE,
				   MT6360_USBCHGEN_MASK, 0);
		mci->bc12_en = false;
		mtk_tphy_bc11_switch(false);
	}
	mutex_unlock(&mci->chgdet_lock);
}

static void mt6360_cancel_bc12_timeout(void *data)
{
	struct mt6360_chg_info *mci = data;

	cancel_delayed_work_sync(&mci->bc12_timeout_work);
}

static irqreturn_t mt6360_pmu_attach_i_handler(int irq, void *data)
{
	struct mt6360_chg_info *mci = data;
	int ret;
	unsigned int usb_status;
	int last_usb_type;

	mutex_lock(&mci->chgdet_lock);
	if (!mci->bc12_en) {
		dev_warn(mci->dev, "Received attach interrupt, bc12 disabled, ignore irq\n");
		goto out;
	}
	last_usb_type = mci->psy_usb_type;
	/* Plug in */
	ret = regmap_read(mci->regmap, MT6360_PMU_USB_STATUS1, &usb_status);
	if (ret < 0)
		goto out;
	usb_status &= MT6360_USB_STATUS_MASK;
	usb_status >>= MT6360_USB_STATUS_SHFT;
	switch (usb_status) {
	case MT6360_CHG_TYPE_NOVBUS:
		dev_dbg(mci->dev, "Received attach interrupt, no vbus\n");
		goto out;
	case MT6360_CHG_TYPE_UNDER_GOING:
		dev_dbg(mci->dev, "Received attach interrupt, under going...\n");
		goto out;
	case MT6360_CHG_TYPE_SDP:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case MT6360_CHG_TYPE_SDPNSTD:
		/* Match stock 4.14: NONSTANDARD_CHARGER maps to DCP (for VOOC/A-to-C adapters). */
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	case MT6360_CHG_TYPE_CDP:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case MT6360_CHG_TYPE_DCP:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	case MT6360_CHG_TYPE_DISABLE_BC12:
		dev_dbg(mci->dev, "Received attach interrupt, bc12 detect not enable\n");
		goto out;
	default:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		dev_dbg(mci->dev, "Received attach interrupt, reserved address\n");
		goto out;
	}

	cancel_delayed_work(&mci->bc12_timeout_work);
	mci->bc12_en = false;

	if (mci->psy_usb_type == POWER_SUPPLY_USB_TYPE_DCP) {
		/*
		 * Match stock 4.14 (CONFIG_OPLUS_HVDCP_SUPPORT=y): keep USBCHGEN=1
		 * so DPDM_CTRL=0x13 (DP=0V, DM=0V) stays electrically driven to
		 * isolate D+/D- to GND before RK826 mux switch.
		 */
		regmap_write(mci->regmap, MT6360_PMU_HVDCP_DEVICE_TYPE, 0x00);
		regmap_write(mci->regmap, MT6360_PMU_DPDM_CTRL, 0x13);
		mtk_tphy_bc11_switch(true);
	} else {
		regmap_update_bits(mci->regmap, MT6360_PMU_DEVICE_TYPE,
				   MT6360_USBCHGEN_MASK, 0);
		regmap_write(mci->regmap, MT6360_PMU_DPDM_CTRL, 0x00);
		mtk_tphy_bc11_switch(false);
	}

	dev_info(mci->dev, "BC1.2 attach: usb_status=%u -> %s\n",
		 usb_status, mt6360_charger_usb_type_name(mci->psy_usb_type));
	if (last_usb_type != mci->psy_usb_type) {
		/* Re-limit the input current to what this source can deliver. */
		mt6360_charger_apply_policy(mci, true);
		power_supply_changed(mci->psy);
		if (mci->psy_bat)
			power_supply_changed(mci->psy_bat);
	}
out:
	mutex_unlock(&mci->chgdet_lock);
	return IRQ_HANDLED;
}

static void mt6360_handle_chrdet_ext_evt(struct mt6360_chg_info *mci)
{
	int ret;
	bool pwr_rdy;

	mutex_lock(&mci->chgdet_lock);
	ret = mt6360_get_chrdet_ext_stat(mci, &pwr_rdy);
	if (ret < 0)
		goto out;
	if (mci->pwr_rdy == pwr_rdy) {
		dev_dbg(mci->dev, "Received vbus interrupt, pwr_rdy is same(%d)\n", pwr_rdy);
		goto out;
	}
	mci->pwr_rdy = pwr_rdy;
	dev_dbg(mci->dev, "Received vbus interrupt, pwr_rdy = %d\n", pwr_rdy);
	if (!pwr_rdy) {
		cancel_delayed_work(&mci->bc12_timeout_work);
		regmap_write(mci->regmap, MT6360_PMU_DPDM_CTRL, 0x00);
		regmap_write(mci->regmap, MT6360_PMU_HVDCP_DEVICE_TYPE, 0x00);
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		mt6360_charger_apply_policy(mci, false);
		power_supply_changed(mci->psy);
		if (mci->psy_bat)
			power_supply_changed(mci->psy_bat);
		regmap_update_bits(mci->regmap, MT6360_PMU_DEVICE_TYPE,
				   MT6360_USBCHGEN_MASK, 0);
		mci->bc12_en = false;
		mtk_tphy_bc11_switch(false);
		goto out;
	}

	/* Disconnect SoC USB2 PHY D+ pull-up before starting BC1.2 detection. */
	regmap_write(mci->regmap, MT6360_PMU_HVDCP_DEVICE_TYPE, 0x00);
	regmap_write(mci->regmap, MT6360_PMU_DPDM_CTRL, 0x00);
	mtk_tphy_bc11_switch(true);

	ret = regmap_update_bits(mci->regmap,
				 MT6360_PMU_DEVICE_TYPE,
				 MT6360_USBCHGEN_MASK,
				 MT6360_USBCHGEN_MASK);
	if (ret < 0) {
		mtk_tphy_bc11_switch(false);
		goto out;
	}
	mci->bc12_en = true;
	mod_delayed_work(system_dfl_wq, &mci->bc12_timeout_work,
			 msecs_to_jiffies(1000));
	/*
	 * VBUS is present but BC1.2 has not run yet, so assume the most
	 * restrictive source: charging starts at the SDP limit instead of
	 * whatever the bootloader left behind.
	 */
	mt6360_charger_apply_policy(mci, true);
	power_supply_changed(mci->psy);
	if (mci->psy_bat)
		power_supply_changed(mci->psy_bat);
out:
	mutex_unlock(&mci->chgdet_lock);
}

static void mt6360_chrdet_work(struct work_struct *work)
{
	struct mt6360_chg_info *mci = (struct mt6360_chg_info *)container_of(
				     work, struct mt6360_chg_info, chrdet_work);

	mt6360_handle_chrdet_ext_evt(mci);
	mt6360_charger_sync_tcpm(mci);
}

static irqreturn_t mt6360_pmu_chrdet_ext_evt_handler(int irq, void *data)
{
	struct mt6360_chg_info *mci = data;

	mt6360_handle_chrdet_ext_evt(mci);
	return IRQ_HANDLED;
}

/*
 * Termination, recharge and end-of-charge interrupts only affect what userspace
 * should be told, so they just push a notification instead of touching the
 * hardware: the status is always decoded from CHG_STAT on demand.
 */
static irqreturn_t mt6360_pmu_chg_state_handler(int irq, void *data)
{
	struct mt6360_chg_info *mci = data;

	if (mci->psy)
		power_supply_changed(mci->psy);
	if (mci->psy_bat)
		power_supply_changed(mci->psy_bat);
	return IRQ_HANDLED;
}

static int mt6360_chg_irq_register(struct platform_device *pdev)
{
	const struct {
		const char *name;
		irq_handler_t handler;
	} irq_descs[] = {
		{ "attach_i", mt6360_pmu_attach_i_handler },
		{ "chrdet_ext_evt", mt6360_pmu_chrdet_ext_evt_handler },
		{ "chg_termi", mt6360_pmu_chg_state_handler },
		{ "chg_rechgi", mt6360_pmu_chg_state_handler },
		{ "chg_ieoci", mt6360_pmu_chg_state_handler }
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(irq_descs); i++) {
		ret = platform_get_irq_byname_optional(pdev, irq_descs[i].name);
		if (ret < 0)
			continue;

		ret = devm_request_threaded_irq(&pdev->dev, ret, NULL,
						irq_descs[i].handler,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						irq_descs[i].name,
						platform_get_drvdata(pdev));
		if (ret < 0)
			return ret;
	}

	return 0;
}

static u32 mt6360_vinovp_trans_to_sel(u32 val)
{
	u32 vinovp_tbl[] = { 5500000, 6500000, 11000000, 14500000 };
	int i;

	/* Select the smaller and equal supported value */
	for (i = 0; i < ARRAY_SIZE(vinovp_tbl)-1; i++) {
		if (val < vinovp_tbl[i+1])
			break;
	}
	return i;
}

/*
 * The vendor boot chain enables both the charger I2C watchdog and the PMU
 * AP-reset watchdog. Neither is fed by the mainline charger driver, and the
 * charger watchdog expires about 32 seconds after the last PMU access, which
 * reboots the SoC while the system is otherwise alive or suspended. Linux
 * already has its own AP watchdog, so disable both PMU reset sources here.
 */
static int mt6360_chg_disable_watchdogs(struct mt6360_chg_info *mci)
{
	unsigned int core_ctrl2, chg_ctrl13;
	int ret;

	ret = regmap_read(mci->regmap, MT6360_PMU_CORE_CTRL2, &core_ctrl2);
	if (ret)
		return ret;
	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL13, &chg_ctrl13);
	if (ret)
		return ret;

	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CORE_CTRL2,
				 MT6360_APWDTRST_EN_MASK, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL13,
				 MT6360_CHG_WDT_EN_MASK, 0);
	if (ret)
		return ret;

	dev_info(mci->dev,
		 "disabled MT6360 watchdogs: CORE_CTRL2 %#04x -> %#04x, CHG_CTRL13 %#04x -> %#04x\n",
		 core_ctrl2, (unsigned int)(core_ctrl2 & ~MT6360_APWDTRST_EN_MASK),
		 chg_ctrl13, (unsigned int)(chg_ctrl13 & ~MT6360_CHG_WDT_EN_MASK));
	return 0;
}

static int mt6360_chg_init_setting(struct mt6360_chg_info *mci)
{
	int ret;
	u32 sel;

	ret = mt6360_chg_disable_watchdogs(mci);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to disable watchdogs\n", __func__);
	sel = mt6360_vinovp_trans_to_sel(mci->vinovp);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL19,
				  MT6360_VINOVP_MASK, sel << MT6360_VINOVP_SHFT);
	if (ret)
		return dev_err_probe(mci->dev, ret, "%s: Failed to apply vinovp\n", __func__);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_DEVICE_TYPE,
				 MT6360_USBCHGEN_MASK, 0);
	if (ret)
		return dev_err_probe(mci->dev, ret, "%s: Failed to disable bc12\n", __func__);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL2,
				 MT6360_IINLMTSEL_MASK,
				 MT6360_IINLMTSEL_AICR <<
					MT6360_IINLMTSEL_SHFT);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to switch iinlmtsel to aicr\n", __func__);
	/* Termination is on by default in the vendor configuration (en_te). */
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL2,
				 MT6360_TE_EN_MASK, MT6360_TE_EN_MASK);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to enable termination\n", __func__);
	usleep_range(5000, 6000);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL3,
				 MT6360_ILIM_EN_MASK, 0);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to disable ilim\n", __func__);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL10,
				 MT6360_OTG_OC_MASK, MT6360_OTG_OC_MASK);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to config otg oc to 3A\n", __func__);
	return 0;
}

static DEFINE_MUTEX(g_mt6360_chg_lock);
static struct mt6360_chg_info *g_mt6360_chg;

static void mt6360_clear_global(void *data)
{
	struct mt6360_chg_info *mci = data;

	mutex_lock(&g_mt6360_chg_lock);
	if (g_mt6360_chg == mci)
		g_mt6360_chg = NULL;
	mutex_unlock(&g_mt6360_chg_lock);
}

int mt6360_charger_set_vooc_suspend(bool suspend)
{
	struct mt6360_chg_info *mci;
	union power_supply_propval val = { .intval = 0 };
	int ret = 0;

	mutex_lock(&g_mt6360_chg_lock);
	mci = g_mt6360_chg;
	if (!mci) {
		mutex_unlock(&g_mt6360_chg_lock);
		return -ENODEV;
	}

	mutex_lock(&mci->chgdet_lock);
	mci->vooc_suspended = suspend;
	if (suspend) {
		ret = mt6360_charger_set_online(mci, &val);
		dev_info(mci->dev, "MT6360 suspended for VOOC direct charge (ret=%d)\n", ret);
	} else if (mci->pwr_rdy) {
		mt6360_charger_apply_policy(mci, true);
		dev_info(mci->dev, "MT6360 resumed after VOOC exit\n");
	}
	mutex_unlock(&mci->chgdet_lock);

	if (mci->psy)
		power_supply_changed(mci->psy);
	mutex_unlock(&g_mt6360_chg_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(mt6360_charger_set_vooc_suspend);

int mt6360_charger_set_vooc_aicr(u32 aicr_ua)
{
	struct mt6360_chg_info *mci;
	union power_supply_propval val = { .intval = aicr_ua };
	int ret = 0;

	mutex_lock(&g_mt6360_chg_lock);
	mci = g_mt6360_chg;
	if (!mci) {
		mutex_unlock(&g_mt6360_chg_lock);
		return -ENODEV;
	}

	mutex_lock(&mci->chgdet_lock);
	if (mci->pwr_rdy)
		ret = mt6360_charger_set_aicr(mci, &val);
	mutex_unlock(&mci->chgdet_lock);

	mutex_unlock(&g_mt6360_chg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6360_charger_set_vooc_aicr);

static int mt6360_charger_probe(struct platform_device *pdev)
{
	struct mt6360_chg_info *mci;
	struct power_supply_config charger_cfg = {};
	struct regulator_config config = { };
	int ret;

	mci = devm_kzalloc(&pdev->dev, sizeof(*mci), GFP_KERNEL);
	if (!mci)
		return -ENOMEM;

	mci->dev = &pdev->dev;
	mci->vinovp = 6500000;
	mci->ui_soc = -1;
	mci->pd_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	mutex_init(&mci->chgdet_lock);
	mutex_init(&mci->soc_lock);
	spin_lock_init(&mci->tcpm_lock);
	platform_set_drvdata(pdev, mci);
	ret = devm_work_autocancel(&pdev->dev, &mci->chrdet_work, mt6360_chrdet_work);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to set delayed work\n");
	ret = devm_work_autocancel(&pdev->dev, &mci->pd_work, mt6360_pd_work);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to set PD work\n");
	INIT_DELAYED_WORK(&mci->bc12_timeout_work, mt6360_bc12_timeout_work);
	ret = devm_add_action_or_reset(&pdev->dev, mt6360_cancel_bc12_timeout, mci);
	if (ret)
		return ret;

	ret = device_property_read_u32(&pdev->dev, "richtek,vinovp-microvolt", &mci->vinovp);
	if (ret)
		dev_warn(&pdev->dev, "Failed to parse vinovp in DT, keep default 6.5v\n");

	/*
	 * Charge policy defaults. They stay well inside the USB 2.0 budget for
	 * an unknown source; the input current limit is what actually protects
	 * the cable and port, so a higher ICHG is harmless there.
	 */
	mci->ichg = 2000000;
	mci->aicr_sdp = 500000;
	mci->aicr_cdp = 1500000;
	mci->aicr_dcp = 1500000;
	mci->mivr = 4400000;
	mci->ieoc = 150000;
	mci->iprec = 200000;

	device_property_read_u32(&pdev->dev, "richtek,charge-current-microamp", &mci->ichg);
	device_property_read_u32(&pdev->dev, "richtek,sdp-input-current-microamp", &mci->aicr_sdp);
	device_property_read_u32(&pdev->dev, "richtek,cdp-input-current-microamp", &mci->aicr_cdp);
	device_property_read_u32(&pdev->dev, "richtek,dcp-input-current-microamp", &mci->aicr_dcp);
	device_property_read_u32(&pdev->dev, "richtek,mivr-microvolt", &mci->mivr);
	mci->default_mivr = mci->mivr;
	device_property_read_u32(&pdev->dev, "richtek,eoc-current-microamp", &mci->ieoc);
	device_property_read_u32(&pdev->dev, "richtek,precharge-current-microamp", &mci->iprec);

	mci->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!mci->regmap)
		return dev_err_probe(&pdev->dev, -ENODEV, "Failed to get parent regmap\n");

	mci->chan_vbat = devm_iio_channel_get(&pdev->dev, "vbat");
	if (IS_ERR(mci->chan_vbat)) {
		ret = PTR_ERR(mci->chan_vbat);
		if (ret == -EPROBE_DEFER)
			return ret;
		mci->chan_vbat = NULL;
	}

	mci->chan_ibat = devm_iio_channel_get(&pdev->dev, "ibat");
	if (IS_ERR(mci->chan_ibat)) {
		ret = PTR_ERR(mci->chan_ibat);
		if (ret == -EPROBE_DEFER)
			return ret;
		mci->chan_ibat = NULL;
	}

	mci->chan_temp = devm_iio_channel_get(&pdev->dev, "temp");
	if (IS_ERR(mci->chan_temp)) {
		ret = PTR_ERR(mci->chan_temp);
		if (ret == -EPROBE_DEFER)
			return ret;
		mci->chan_temp = NULL;
	}

	ret = mt6360_chg_init_setting(mci);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to initial setting\n");

	memcpy(&mci->psy_desc, &mt6360_charger_desc, sizeof(mci->psy_desc));
	mci->psy_desc.name = dev_name(&pdev->dev);
	charger_cfg.drv_data = mci;
	charger_cfg.fwnode = dev_fwnode(&pdev->dev);
	mci->psy = devm_power_supply_register(&pdev->dev,
					      &mci->psy_desc, &charger_cfg);
	if (IS_ERR(mci->psy))
		return dev_err_probe(&pdev->dev, PTR_ERR(mci->psy),
				     "Failed to register power supply dev\n");

	if (mci->chan_vbat || device_property_present(&pdev->dev, "monitored-battery")) {
		struct power_supply_config bat_cfg = { };

		memcpy(&mci->psy_bat_desc, &mt6360_battery_desc, sizeof(mci->psy_bat_desc));
		bat_cfg.drv_data = mci;
		bat_cfg.fwnode = dev_fwnode(&pdev->dev);
		mci->psy_bat = devm_power_supply_register(&pdev->dev,
							  &mci->psy_bat_desc, &bat_cfg);
		if (IS_ERR(mci->psy_bat))
			return dev_err_probe(&pdev->dev, PTR_ERR(mci->psy_bat),
					     "Failed to register battery power supply dev\n");

		ret = power_supply_get_battery_info(mci->psy_bat, &mci->bat_info);
		if (ret)
			dev_info(&pdev->dev, "No battery info in DT: %d, using default curve\n", ret);
	}


	if (to_i2c_client(pdev->dev.parent)->irq > 0) {
		ret = mt6360_chg_irq_register(pdev);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "Failed to register irqs\n");
	}

	config.dev = &pdev->dev;
	config.regmap = mci->regmap;
	mci->otg_rdev = devm_regulator_register(&pdev->dev, &mt6360_otg_rdesc,
						&config);
	if (IS_ERR(mci->otg_rdev))
		return PTR_ERR(mci->otg_rdev);

	mci->psy_nb.notifier_call = mt6360_psy_notifier_cb;
	ret = power_supply_reg_notifier(&mci->psy_nb);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to register psy notifier\n");
	ret = devm_add_action_or_reset(&pdev->dev, mt6360_psy_unreg_notifier,
				       &mci->psy_nb);
	if (ret)
		return ret;

	mutex_lock(&g_mt6360_chg_lock);
	g_mt6360_chg = mci;
	mutex_unlock(&g_mt6360_chg_lock);
	ret = devm_add_action_or_reset(&pdev->dev, mt6360_clear_global, mci);
	if (ret)
		return ret;

	schedule_work(&mci->chrdet_work);

	return 0;
}

static const struct of_device_id __maybe_unused mt6360_charger_of_id[] = {
	{ .compatible = "mediatek,mt6360-chg", },
	{},
};
MODULE_DEVICE_TABLE(of, mt6360_charger_of_id);

static const struct platform_device_id mt6360_charger_id[] = {
	{ .name = "mt6360-chg" },
	{ }
};
MODULE_DEVICE_TABLE(platform, mt6360_charger_id);

static struct platform_driver mt6360_charger_driver = {
	.driver = {
		.name = "mt6360-chg",
		.of_match_table = mt6360_charger_of_id,
	},
	.probe = mt6360_charger_probe,
	.id_table = mt6360_charger_id,
};
module_platform_driver(mt6360_charger_driver);

MODULE_AUTHOR("Gene Chen <gene_chen@richtek.com>");
MODULE_DESCRIPTION("MT6360 Charger Driver");
MODULE_LICENSE("GPL");

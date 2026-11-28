// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5714 switching charger driver
 *
 * The charger block keeps its registers across reboots (it is powered from
 * the battery), so whatever the previous kernel or bootloader programmed is
 * still active when this driver probes. By default the driver only reports
 * that state. Charging is managed only after userspace writes "auto" to
 * charge_behaviour or the driver is loaded with enable_charging=1; it then
 * programs the limits from the monitored-battery node, capped to what the
 * Samsung kernel uses for a USB port (no input type detection is done).
 *
 * The operating mode field is shared with the reverse boost, which feeds
 * either VBUS (USB OTG) or the flash LED driver. The driver arbitrates it
 * the way the downstream sm5714_charger_oper.c table does: the boost users
 * are the OTG VBUS regulator registered here and the flash LED driver,
 * which is instantiated from a child node and calls
 * sm5714_charger_set_torch_boost().
 *
 * Register layout, encodings and the enable sequence come from the Samsung
 * downstream driver (drivers/battery/charger/sm5714_charger).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/power/sm5714_charger.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/workqueue.h>

#define SM5714_CHG_REG_STATUS1		0x0d
#define SM5714_CHG_STATUS1_VBUSOVP	BIT(2)
#define SM5714_CHG_STATUS1_VBUSUVLO	BIT(1)
#define SM5714_CHG_STATUS1_VBUSPOK	BIT(0)
#define SM5714_CHG_REG_STATUS2		0x0e
#define SM5714_CHG_STATUS2_WDTMROFF	BIT(7)
#define SM5714_CHG_STATUS2_DONE		BIT(6)
#define SM5714_CHG_STATUS2_TOPOFF	BIT(5)
#define SM5714_CHG_STATUS2_CHGON	BIT(3)
#define SM5714_CHG_STATUS2_NOBAT	BIT(2)
#define SM5714_CHG_STATUS2_BATOVP	BIT(1)
#define SM5714_CHG_REG_STATUS3		0x0f
#define SM5714_CHG_STATUS3_FASTTMROFF	BIT(5)
#define SM5714_CHG_STATUS3_TRICKLETMROFF BIT(4)
#define SM5714_CHG_STATUS3_OTGFAIL	BIT(2)
#define SM5714_CHG_STATUS3_THEMSHDN	BIT(1)
#define SM5714_CHG_REG_CNTL1		0x13
#define SM5714_CHG_CNTL1_AICLEN_VBUS	BIT(6)
#define SM5714_CHG_CNTL1_ENQ4FET	BIT(3)
#define SM5714_CHG_REG_CNTL2		0x14
#define SM5714_CHG_CNTL2_OP_MODE	GENMASK(3, 0)
#define SM5714_CHG_OP_MODE_SUSPEND	0x0
#define SM5714_CHG_OP_MODE_CHG_ON_VBUS	0x5
#define SM5714_CHG_OP_MODE_USB_OTG	0x7
#define SM5714_CHG_OP_MODE_FLASH_BOOST	0x8
#define SM5714_CHG_REG_VBUSCNTL		0x15
#define SM5714_CHG_VBUSCNTL_LIMIT	GENMASK(6, 0)
#define SM5714_CHG_REG_CHGCNTL2		0x18	/* fast charge current */
#define SM5714_CHG_REG_CHGCNTL4		0x1a
#define SM5714_CHG_CHGCNTL4_AUTOSTOP	BIT(6)
#define SM5714_CHG_CHGCNTL4_BATREG	GENMASK(5, 0)
#define SM5714_CHG_REG_CHGCNTL5		0x1b
#define SM5714_CHG_CHGCNTL5_TOPOFF	GENMASK(4, 0)
#define SM5714_CHG_REG_CHGCNTL7		0x1d
#define SM5714_CHG_CHGCNTL7_TOPOFF_TMR	GENMASK(4, 3)
#define SM5714_CHG_TOPOFF_TMR_45MIN	0x3
#define SM5714_CHG_REG_WDTCNTL		0x22
#define SM5714_CHG_WDTCNTL_CLEAR	BIT(6)
#define SM5714_CHG_WDTCNTL_KICK		BIT(3)
#define SM5714_CHG_WDTCNTL_TMR		GENMASK(2, 1)
#define SM5714_CHG_WDT_90S		0x2
#define SM5714_CHG_WDTCNTL_EN		BIT(0)
#define SM5714_CHG_REG_BSTCNTL1		0x23
#define SM5714_CHG_BSTCNTL1_OTG_CURRENT	GENMASK(7, 6)
#define SM5714_CHG_OTG_CURRENT_500MA	0x0
#define SM5714_CHG_OTG_CURRENT_900MA	0x1
#define SM5714_CHG_BSTCNTL1_BSTOUT	GENMASK(3, 0)
#define SM5714_CHG_BSTOUT_4500MV	0x1
#define SM5714_CHG_BSTOUT_5100MV	0x6
#define SM5714_CHG_REG_CHGCNTL11	0x46
#define SM5714_CHG_CHGCNTL11_AICL_TH	GENMASK(7, 6)
#define SM5714_CHG_AICL_TH_4500MV	0x2
#define SM5714_CHG_REG_DEVICEID		0x50
#define SM5714_CHG_DEVICEID_VENDOR	GENMASK(2, 0)

/*
 * Limits for a USB port (SEC_BATTERY_CABLE_USB, cable-info current_group_12
 * in the stock DT: input 475 mA, charge 550 mA). Without BC1.2/Type-C
 * detection every input is treated as a USB port.
 */
#define SM5714_CHG_USB_INPUT_MA		475
#define SM5714_CHG_USB_CHARGE_UA	550000
/* Samsung shutdown/cable-removal input limit */
#define SM5714_CHG_DEFAULT_INPUT_MA	500
/* Highest float voltage in the stock DT (battery,chg_float_voltage) */
#define SM5714_CHG_FLOAT_MAX_UV		4420000

/*
 * Charging is allowed while the fuel gauge temperature stays within the
 * band where the stock kernel allows at least 550 mA and the full float
 * voltage (wire_cool3_cool2_thresh = 5.0 C, wire_normal_warm_thresh =
 * 42.0 C), with 2 C of hysteresis. Values in tenths of a degree.
 */
#define SM5714_CHG_TEMP_MIN		50
#define SM5714_CHG_TEMP_MAX		420
#define SM5714_CHG_TEMP_HYST		20

/* Samsung polls every 10 s while charging; the watchdog is 90 s */
#define SM5714_CHG_POLL_MS		10000

static bool enable_charging;
module_param(enable_charging, bool, 0444);
MODULE_PARM_DESC(enable_charging,
		 "Manage charging from probe (default: report only until charge_behaviour is written)");

struct sm5714_chg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct delayed_work poll_work;
	struct mutex lock;

	/* Limits from monitored-battery, 0 if none */
	int float_uv;
	int charge_ua;
	int term_ua;

	bool managed;		/* driver controls charging */
	bool behaviour_auto;	/* charge when possible (if managed) */
	bool charging;		/* driver has enabled charging */
	bool resync;		/* reprogram on the next poll */
	bool temp_ok;
	u8 last_status1;
	u8 last_status2;

	/* Reverse boost users, protected by lock */
	bool otg_on;
	bool torch_on;
	bool boost_owned;	/* op mode currently set by the arbiter */
	u8 boost_mode;
};

static const struct regmap_config sm5714_chg_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

/* Encodings from the downstream chg_set_*() helpers */
static unsigned int sm5714_chg_batreg_encode(int mv)
{
	if (mv <= 3700)
		return 0x0;
	if (mv < 3900)
		return (mv - 3700) / 50;
	if (mv < 4050)
		return (mv - 3900) / 100 + 4;
	return (mv - 4050) / 10 + 6;	/* caller caps to 4420 mV */
}

static int sm5714_chg_batreg_decode(unsigned int reg)
{
	if (reg <= 0x3)
		return 3700 + reg * 50;
	if (reg <= 0x5)
		return 3900 + (reg - 0x4) * 100;
	return 4050 + (reg - 0x6) * 10;
}

static unsigned int sm5714_chg_fcc_encode(int ua)
{
	if (ua < 109375)
		return 0x07;
	if (ua > 3500000)
		return 0xe0;
	return 7 + (ua - 109375) / 15625;
}

static int sm5714_chg_fcc_decode(unsigned int reg)
{
	if (reg <= 0x07)
		return 109375;
	if (reg >= 0xe0)
		return 3500000;
	return 109375 + (reg - 7) * 15625;
}

static unsigned int sm5714_chg_topoff_encode(int ma)
{
	if (ma < 100)
		return 0x0;
	if (ma < 800)
		return (ma - 100) / 25;
	return 0x1c;
}

static int sm5714_chg_topoff_decode(unsigned int reg)
{
	if (reg >= 0x1c)
		return 800;
	return 100 + reg * 25;
}

static unsigned int sm5714_chg_vbus_limit_encode(int ma)
{
	if (ma < 100)
		return 0x0;
	return (ma - 100) / 25;
}

static int sm5714_chg_read(struct sm5714_chg *chg, unsigned int reg, u8 *val)
{
	unsigned int v;
	int ret;

	ret = regmap_read(chg->regmap, reg, &v);
	if (ret)
		return ret;

	*val = v;

	return 0;
}

static int sm5714_chg_get_status(struct sm5714_chg *chg, int *status)
{
	u8 st1, st2;
	int ret;

	ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS1, &st1);
	if (ret)
		return ret;

	ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS2, &st2);
	if (ret)
		return ret;

	/* Same decision order as the downstream psy_chg_get_status() */
	if (st2 & SM5714_CHG_STATUS2_TOPOFF)
		*status = POWER_SUPPLY_STATUS_FULL;
	else if (st2 & SM5714_CHG_STATUS2_CHGON)
		*status = POWER_SUPPLY_STATUS_CHARGING;
	else if (st1 & SM5714_CHG_STATUS1_VBUSPOK)
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else
		*status = POWER_SUPPLY_STATUS_DISCHARGING;

	return 0;
}

static int sm5714_chg_get_health(struct sm5714_chg *chg, int *health)
{
	u8 st1, st2, st3;
	int ret;

	ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS1, &st1);
	if (!ret)
		ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS2, &st2);
	if (!ret)
		ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS3, &st3);
	if (ret)
		return ret;

	if (st3 & SM5714_CHG_STATUS3_THEMSHDN)
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if ((st1 & SM5714_CHG_STATUS1_VBUSOVP) ||
		 (st2 & SM5714_CHG_STATUS2_BATOVP))
		*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (st3 & (SM5714_CHG_STATUS3_FASTTMROFF |
			SM5714_CHG_STATUS3_TRICKLETMROFF))
		*health = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	else if (st2 & SM5714_CHG_STATUS2_WDTMROFF)
		*health = POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE;
	else
		*health = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int sm5714_chg_get_charge_type(struct sm5714_chg *chg, int *type)
{
	u8 st2;
	int ret;

	ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS2, &st2);
	if (ret)
		return ret;

	if (st2 & SM5714_CHG_STATUS2_TOPOFF)
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	else if (st2 & SM5714_CHG_STATUS2_CHGON)
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
	else
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;

	return 0;
}

static int sm5714_chg_get_field(struct sm5714_chg *chg, unsigned int reg,
				u8 mask, u8 *val)
{
	u8 v;
	int ret;

	ret = sm5714_chg_read(chg, reg, &v);
	if (ret)
		return ret;

	*val = (v & mask) >> __ffs(mask);

	return 0;
}

/* Called with chg->lock held */
static int sm5714_chg_enable(struct sm5714_chg *chg)
{
	struct regmap *map = chg->regmap;
	u8 mode, st2, vbus_limit;
	int ret;

	ret = sm5714_chg_get_field(chg, SM5714_CHG_REG_CNTL2,
				   SM5714_CHG_CNTL2_OP_MODE, &mode);
	if (ret)
		return ret;

	/* Leave OTG and flash boost alone */
	if (mode != SM5714_CHG_OP_MODE_CHG_ON_VBUS &&
	    mode != SM5714_CHG_OP_MODE_SUSPEND) {
		dev_warn(chg->dev, "operating mode %u, not charging\n", mode);
		return -EBUSY;
	}

	/* sm5714_chg_init(): AICL at 4.5 V */
	ret = regmap_update_bits(map, SM5714_CHG_REG_CHGCNTL11,
				 SM5714_CHG_CHGCNTL11_AICL_TH,
				 FIELD_PREP(SM5714_CHG_CHGCNTL11_AICL_TH,
					    SM5714_CHG_AICL_TH_4500MV));
	if (ret)
		return ret;

	ret = regmap_set_bits(map, SM5714_CHG_REG_CNTL1,
			      SM5714_CHG_CNTL1_AICLEN_VBUS);
	if (ret)
		return ret;

	/* Float voltage, auto-stop after top-off */
	ret = regmap_update_bits(map, SM5714_CHG_REG_CHGCNTL4,
				 SM5714_CHG_CHGCNTL4_AUTOSTOP |
				 SM5714_CHG_CHGCNTL4_BATREG,
				 SM5714_CHG_CHGCNTL4_AUTOSTOP |
				 FIELD_PREP(SM5714_CHG_CHGCNTL4_BATREG,
					    sm5714_chg_batreg_encode(chg->float_uv / 1000)));
	if (ret)
		return ret;

	/* Termination current and 45 minute top-off timer */
	ret = regmap_update_bits(map, SM5714_CHG_REG_CHGCNTL5,
				 SM5714_CHG_CHGCNTL5_TOPOFF,
				 FIELD_PREP(SM5714_CHG_CHGCNTL5_TOPOFF,
					    sm5714_chg_topoff_encode(chg->term_ua / 1000)));
	if (ret)
		return ret;

	ret = regmap_update_bits(map, SM5714_CHG_REG_CHGCNTL7,
				 SM5714_CHG_CHGCNTL7_TOPOFF_TMR,
				 FIELD_PREP(SM5714_CHG_CHGCNTL7_TOPOFF_TMR,
					    SM5714_CHG_TOPOFF_TMR_45MIN));
	if (ret)
		return ret;

	/* Fast charge current, then input current limit */
	ret = regmap_write(map, SM5714_CHG_REG_CHGCNTL2,
			   sm5714_chg_fcc_encode(chg->charge_ua));
	if (ret)
		return ret;

	vbus_limit = sm5714_chg_vbus_limit_encode(SM5714_CHG_USB_INPUT_MA);
	ret = regmap_update_bits(map, SM5714_CHG_REG_VBUSCNTL,
				 SM5714_CHG_VBUSCNTL_LIMIT,
				 FIELD_PREP(SM5714_CHG_VBUSCNTL_LIMIT, vbus_limit));
	if (ret)
		return ret;

	/* Buck on (the stock op-mode table default) */
	if (mode == SM5714_CHG_OP_MODE_SUSPEND) {
		ret = regmap_update_bits(map, SM5714_CHG_REG_CNTL2,
					 SM5714_CHG_CNTL2_OP_MODE,
					 SM5714_CHG_OP_MODE_CHG_ON_VBUS);
		if (ret)
			return ret;
		/* Buck start-up time, as in sm5714_chg_buck_control() */
		usleep_range(10000, 11000);
	}

	/* sm5714_chg_charging(): re-arm an expired watchdog */
	ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS2, &st2);
	if (ret)
		return ret;

	if (st2 & SM5714_CHG_STATUS2_WDTMROFF) {
		ret = regmap_write_bits(map, SM5714_CHG_REG_WDTCNTL,
					SM5714_CHG_WDTCNTL_CLEAR,
					SM5714_CHG_WDTCNTL_CLEAR);
		if (ret)
			return ret;
	}

	ret = regmap_update_bits(map, SM5714_CHG_REG_WDTCNTL,
				 SM5714_CHG_WDTCNTL_TMR,
				 FIELD_PREP(SM5714_CHG_WDTCNTL_TMR,
					    SM5714_CHG_WDT_90S));
	if (ret)
		return ret;

	ret = regmap_set_bits(map, SM5714_CHG_REG_CNTL1,
			      SM5714_CHG_CNTL1_ENQ4FET);
	if (ret)
		return ret;

	ret = regmap_write_bits(map, SM5714_CHG_REG_WDTCNTL,
				SM5714_CHG_WDTCNTL_EN | SM5714_CHG_WDTCNTL_KICK,
				SM5714_CHG_WDTCNTL_EN | SM5714_CHG_WDTCNTL_KICK);
	if (ret)
		return ret;

	dev_info(chg->dev, "charging enabled: %d mV, %d mA, input %d mA, term %d mA\n",
		 chg->float_uv / 1000, chg->charge_ua / 1000,
		 SM5714_CHG_USB_INPUT_MA, chg->term_ua / 1000);

	return 0;
}

/* Called with chg->lock held */
static int sm5714_chg_disable(struct sm5714_chg *chg)
{
	int ret;

	/* sm5714_chg_charging(0): ENQ4FET off, watchdog off */
	ret = regmap_clear_bits(chg->regmap, SM5714_CHG_REG_CNTL1,
				SM5714_CHG_CNTL1_ENQ4FET);
	if (ret)
		return ret;

	ret = regmap_clear_bits(chg->regmap, SM5714_CHG_REG_WDTCNTL,
				SM5714_CHG_WDTCNTL_EN);
	if (ret)
		return ret;

	dev_info(chg->dev, "charging disabled\n");

	return 0;
}

static bool sm5714_chg_update_temp(struct sm5714_chg *chg)
{
	union power_supply_propval val;
	struct power_supply *fg;
	int ret;

	fg = power_supply_get_by_name("sm5714-fuel-gauge");
	if (!fg) {
		chg->temp_ok = false;
		return false;
	}

	ret = power_supply_get_property(fg, POWER_SUPPLY_PROP_TEMP, &val);
	power_supply_put(fg);
	if (ret) {
		chg->temp_ok = false;
		return false;
	}

	if (chg->temp_ok) {
		if (val.intval < SM5714_CHG_TEMP_MIN ||
		    val.intval > SM5714_CHG_TEMP_MAX) {
			dev_warn(chg->dev, "temperature %d.%d C out of range\n",
				 val.intval / 10, abs(val.intval % 10));
			chg->temp_ok = false;
		}
	} else if (val.intval >= SM5714_CHG_TEMP_MIN + SM5714_CHG_TEMP_HYST &&
		   val.intval <= SM5714_CHG_TEMP_MAX - SM5714_CHG_TEMP_HYST) {
		chg->temp_ok = true;
	}

	return chg->temp_ok;
}

/* Called with chg->lock held */
static void sm5714_chg_manage(struct sm5714_chg *chg, bool vbus)
{
	bool want;
	int ret;

	if (!chg->managed)
		return;

	want = chg->behaviour_auto && vbus && chg->float_uv &&
	       sm5714_chg_update_temp(chg);

	if (want && (!chg->charging || chg->resync)) {
		chg->resync = false;
		ret = sm5714_chg_enable(chg);
		if (ret) {
			dev_err(chg->dev, "failed to enable charging: %d\n", ret);
			sm5714_chg_disable(chg);
			return;
		}
		chg->charging = true;
	} else if (!want && (chg->charging || chg->resync)) {
		chg->resync = false;
		sm5714_chg_disable(chg);
		chg->charging = false;
	} else if (chg->charging) {
		u8 st2 = 0;

		sm5714_chg_read(chg, SM5714_CHG_REG_STATUS2, &st2);
		if (st2 & SM5714_CHG_STATUS2_WDTMROFF) {
			dev_warn(chg->dev, "watchdog expired, re-arming\n");
			if (sm5714_chg_enable(chg)) {
				sm5714_chg_disable(chg);
				chg->charging = false;
			}
		} else {
			/* The kick bit is written even if it reads back set */
			regmap_write_bits(chg->regmap, SM5714_CHG_REG_WDTCNTL,
					  SM5714_CHG_WDTCNTL_KICK,
					  SM5714_CHG_WDTCNTL_KICK);
		}
	}
}

static int sm5714_chg_set_boost(struct sm5714_chg *chg, u8 mode, u8 bstout,
				u8 otg_current)
{
	int ret;

	ret = regmap_write(chg->regmap, SM5714_CHG_REG_BSTCNTL1,
			   FIELD_PREP(SM5714_CHG_BSTCNTL1_OTG_CURRENT, otg_current) |
			   FIELD_PREP(SM5714_CHG_BSTCNTL1_BSTOUT, bstout));
	if (ret)
		return ret;

	return regmap_update_bits(chg->regmap, SM5714_CHG_REG_CNTL2,
				  SM5714_CHG_CNTL2_OP_MODE, mode);
}

/*
 * Pick the operating mode for the current boost users, following the
 * downstream op-mode table:
 *   OTG requested             -> USB_OTG, 5.1 V, 900 mA
 *   torch only, VBUS present  -> CHG_ON_VBUS (torch runs from VBUS)
 *   torch only, no VBUS       -> FLASH_BOOST, 5.1 V, 900 mA
 *   no users                  -> CHG_ON_VBUS, 4.5 V, 500 mA (stock default)
 * The OTG case ignores VBUSPOK, which our own boost output may set; the
 * Type-C driver only requests VBUS when a sink is attached.
 *
 * Called with chg->lock held.
 */
static int sm5714_chg_update_boost(struct sm5714_chg *chg)
{
	u8 mode, cur_mode, st1;
	int ret;

	if (!chg->otg_on && !chg->torch_on) {
		if (!chg->boost_owned)
			return 0;

		ret = sm5714_chg_set_boost(chg, SM5714_CHG_OP_MODE_CHG_ON_VBUS,
					   SM5714_CHG_BSTOUT_4500MV,
					   SM5714_CHG_OTG_CURRENT_500MA);
		if (ret)
			return ret;

		chg->boost_owned = false;
		chg->boost_mode = SM5714_CHG_OP_MODE_CHG_ON_VBUS;
		/* Let the charging logic re-apply its settings */
		chg->resync = true;
		dev_info(chg->dev, "boost off\n");
		return 0;
	}

	if (chg->otg_on) {
		mode = SM5714_CHG_OP_MODE_USB_OTG;
	} else {
		ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS1, &st1);
		if (ret)
			return ret;
		mode = (st1 & SM5714_CHG_STATUS1_VBUSPOK) ?
			SM5714_CHG_OP_MODE_CHG_ON_VBUS :
			SM5714_CHG_OP_MODE_FLASH_BOOST;
	}

	if (chg->boost_owned && chg->boost_mode == mode)
		return 0;

	if (mode == SM5714_CHG_OP_MODE_CHG_ON_VBUS) {
		ret = sm5714_chg_set_boost(chg, mode, SM5714_CHG_BSTOUT_4500MV,
					   SM5714_CHG_OTG_CURRENT_500MA);
	} else {
		ret = sm5714_chg_get_field(chg, SM5714_CHG_REG_CNTL2,
					   SM5714_CHG_CNTL2_OP_MODE, &cur_mode);
		if (ret)
			return ret;

		/*
		 * fled_set_enable_push_event(): the flash boost is started
		 * through OTG mode when the boost is not running yet.
		 */
		if (mode == SM5714_CHG_OP_MODE_FLASH_BOOST &&
		    cur_mode != SM5714_CHG_OP_MODE_USB_OTG &&
		    cur_mode != SM5714_CHG_OP_MODE_FLASH_BOOST) {
			ret = sm5714_chg_set_boost(chg, SM5714_CHG_OP_MODE_USB_OTG,
						   SM5714_CHG_BSTOUT_5100MV,
						   SM5714_CHG_OTG_CURRENT_900MA);
			if (ret)
				return ret;
			usleep_range(2000, 2500);
		}

		ret = sm5714_chg_set_boost(chg, mode, SM5714_CHG_BSTOUT_5100MV,
					   SM5714_CHG_OTG_CURRENT_900MA);
	}
	if (ret)
		return ret;

	chg->boost_owned = true;
	chg->boost_mode = mode;
	dev_info(chg->dev, "operating mode %u (otg %d, torch %d)\n",
		 mode, chg->otg_on, chg->torch_on);

	return 0;
}

/* Called with chg->lock held */
static void sm5714_chg_check_boost(struct sm5714_chg *chg)
{
	u8 st3 = 0;

	if (!chg->boost_owned)
		return;

	if (chg->otg_on &&
	    !sm5714_chg_read(chg, SM5714_CHG_REG_STATUS3, &st3) &&
	    (st3 & SM5714_CHG_STATUS3_OTGFAIL))
		dev_warn_ratelimited(chg->dev, "OTG boost overcurrent\n");

	/* Torch only: follow VBUS between flash boost and charger mode */
	if (!chg->otg_on && chg->torch_on)
		sm5714_chg_update_boost(chg);
}

/**
 * sm5714_charger_set_torch_boost() - request power for the flash LED in
 *	torch mode
 * @dev: the SM5714 charger device (parent of the flash LED device)
 * @on: whether the torch is on
 *
 * Return: 0 on success or a negative error code.
 */
int sm5714_charger_set_torch_boost(struct device *dev, bool on)
{
	struct sm5714_chg *chg = dev_get_drvdata(dev);
	int ret;

	if (!chg)
		return -ENODEV;

	mutex_lock(&chg->lock);
	chg->torch_on = on;
	ret = sm5714_chg_update_boost(chg);
	if (ret && on) {
		chg->torch_on = false;
		sm5714_chg_update_boost(chg);
	}
	mutex_unlock(&chg->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(sm5714_charger_set_torch_boost);

static int sm5714_chg_otg_set(struct regulator_dev *rdev, bool on)
{
	struct sm5714_chg *chg = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chg->lock);
	chg->otg_on = on;
	ret = sm5714_chg_update_boost(chg);
	if (ret && on) {
		chg->otg_on = false;
		sm5714_chg_update_boost(chg);
	}
	mutex_unlock(&chg->lock);

	return ret;
}

static int sm5714_chg_otg_enable(struct regulator_dev *rdev)
{
	return sm5714_chg_otg_set(rdev, true);
}

static int sm5714_chg_otg_disable(struct regulator_dev *rdev)
{
	return sm5714_chg_otg_set(rdev, false);
}

static int sm5714_chg_otg_is_enabled(struct regulator_dev *rdev)
{
	struct sm5714_chg *chg = rdev_get_drvdata(rdev);
	bool on;

	mutex_lock(&chg->lock);
	on = chg->otg_on;
	mutex_unlock(&chg->lock);

	return on;
}

static const struct regulator_ops sm5714_chg_otg_ops = {
	.enable = sm5714_chg_otg_enable,
	.disable = sm5714_chg_otg_disable,
	.is_enabled = sm5714_chg_otg_is_enabled,
	.list_voltage = regulator_list_voltage_linear,
};

/* Stock op-mode table: USB OTG runs at BSTOUT 5.1 V with a 900 mA limit */
static const struct regulator_desc sm5714_chg_otg_desc = {
	.name = "sm5714-usb-otg-vbus",
	.of_match = "usb-otg-vbus-regulator",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &sm5714_chg_otg_ops,
	.n_voltages = 1,
	.min_uV = 5100000,
	.fixed_uV = 5100000,
	.enable_time = 10000,
};

static void sm5714_chg_poll(struct work_struct *work)
{
	struct sm5714_chg *chg = container_of(work, struct sm5714_chg,
					      poll_work.work);
	bool changed = false;
	u8 st1, st2;

	mutex_lock(&chg->lock);

	if (!sm5714_chg_read(chg, SM5714_CHG_REG_STATUS1, &st1) &&
	    !sm5714_chg_read(chg, SM5714_CHG_REG_STATUS2, &st2)) {
		changed = st1 != chg->last_status1 || st2 != chg->last_status2;
		chg->last_status1 = st1;
		chg->last_status2 = st2;

		sm5714_chg_check_boost(chg);
		/* In OTG mode VBUSPOK comes from our own boost */
		sm5714_chg_manage(chg, (st1 & SM5714_CHG_STATUS1_VBUSPOK) &&
				  !chg->otg_on);
	}

	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);

	queue_delayed_work(system_freezable_wq, &chg->poll_work,
			      msecs_to_jiffies(SM5714_CHG_POLL_MS));
}

static const enum power_supply_property sm5714_chg_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int sm5714_chg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct sm5714_chg *chg = power_supply_get_drvdata(psy);
	u8 v = 0;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = sm5714_chg_read(chg, SM5714_CHG_REG_STATUS1, &v);
		val->intval = !!(v & SM5714_CHG_STATUS1_VBUSPOK);
		return ret;
	case POWER_SUPPLY_PROP_STATUS:
		return sm5714_chg_get_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return sm5714_chg_get_health(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return sm5714_chg_get_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		ret = sm5714_chg_read(chg, SM5714_CHG_REG_CNTL1, &v);
		if (chg->managed)
			val->intval = chg->behaviour_auto ?
				POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
				POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		else
			val->intval = (v & SM5714_CHG_CNTL1_ENQ4FET) ?
				POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
				POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		return ret;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = sm5714_chg_get_field(chg, SM5714_CHG_REG_VBUSCNTL,
					   SM5714_CHG_VBUSCNTL_LIMIT, &v);
		val->intval = (100 + v * 25) * 1000;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sm5714_chg_read(chg, SM5714_CHG_REG_CHGCNTL2, &v);
		val->intval = sm5714_chg_fcc_decode(v);
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = sm5714_chg_get_field(chg, SM5714_CHG_REG_CHGCNTL4,
					   SM5714_CHG_CHGCNTL4_BATREG, &v);
		val->intval = sm5714_chg_batreg_decode(v) * 1000;
		return ret;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = sm5714_chg_get_field(chg, SM5714_CHG_REG_CHGCNTL5,
					   SM5714_CHG_CHGCNTL5_TOPOFF, &v);
		val->intval = sm5714_chg_topoff_decode(v) * 1000;
		return ret;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "SM5714";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Silicon Mitus";
		return 0;
	default:
		return -EINVAL;
	}
}

static int sm5714_chg_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct sm5714_chg *chg = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR)
		return -EINVAL;

	switch (val->intval) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		if (!chg->float_uv)
			return -EOPNOTSUPP;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&chg->lock);
	if (!chg->managed) {
		/* Start from a known state when taking over */
		chg->managed = true;
		chg->resync = true;
	}
	chg->behaviour_auto = val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	mutex_unlock(&chg->lock);

	mod_delayed_work(system_freezable_wq, &chg->poll_work, 0);

	return 0;
}

static int sm5714_chg_property_is_writeable(struct power_supply *psy,
					    enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;
}

static const struct power_supply_desc sm5714_chg_desc = {
	.name = "sm5714-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm5714_chg_properties,
	.num_properties = ARRAY_SIZE(sm5714_chg_properties),
	.get_property = sm5714_chg_get_property,
	.set_property = sm5714_chg_set_property,
	.property_is_writeable = sm5714_chg_property_is_writeable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

static void sm5714_chg_get_limits(struct sm5714_chg *chg)
{
	struct power_supply_battery_info *info;
	int ret;

	ret = power_supply_get_battery_info(chg->psy, &info);
	if (ret) {
		dev_info(chg->dev, "no monitored-battery, charging control disabled\n");
		return;
	}

	if (info->constant_charge_voltage_max_uv <= 0 ||
	    info->constant_charge_current_max_ua <= 0 ||
	    info->charge_term_current_ua <= 0) {
		dev_warn(chg->dev, "incomplete battery info, charging control disabled\n");
		return;
	}

	chg->float_uv = min(info->constant_charge_voltage_max_uv,
			    SM5714_CHG_FLOAT_MAX_UV);
	chg->charge_ua = min(info->constant_charge_current_max_ua,
			     SM5714_CHG_USB_CHARGE_UA);
	chg->term_ua = info->charge_term_current_ua;
}

static void sm5714_chg_dump(struct sm5714_chg *chg)
{
	u8 cntl1 = 0, cntl2 = 0, vbus = 0, fcc = 0, batreg = 0, wdt = 0;
	u8 st1 = 0, st2 = 0, st3 = 0;

	sm5714_chg_read(chg, SM5714_CHG_REG_STATUS1, &st1);
	sm5714_chg_read(chg, SM5714_CHG_REG_STATUS2, &st2);
	sm5714_chg_read(chg, SM5714_CHG_REG_STATUS3, &st3);
	sm5714_chg_read(chg, SM5714_CHG_REG_CNTL1, &cntl1);
	sm5714_chg_read(chg, SM5714_CHG_REG_CNTL2, &cntl2);
	sm5714_chg_read(chg, SM5714_CHG_REG_VBUSCNTL, &vbus);
	sm5714_chg_read(chg, SM5714_CHG_REG_CHGCNTL2, &fcc);
	sm5714_chg_read(chg, SM5714_CHG_REG_CHGCNTL4, &batreg);
	sm5714_chg_read(chg, SM5714_CHG_REG_WDTCNTL, &wdt);

	dev_info(chg->dev,
		 "status %02x %02x %02x, cntl1 %02x (ENQ4FET %d), mode %u, input %d mA, fcc %d mA, float %d mV, wdt %02x\n",
		 st1, st2, st3, cntl1, !!(cntl1 & SM5714_CHG_CNTL1_ENQ4FET),
		 (unsigned int)FIELD_GET(SM5714_CHG_CNTL2_OP_MODE, cntl2),
		 100 + (int)FIELD_GET(SM5714_CHG_VBUSCNTL_LIMIT, vbus) * 25,
		 sm5714_chg_fcc_decode(fcc) / 1000,
		 sm5714_chg_batreg_decode(FIELD_GET(SM5714_CHG_CHGCNTL4_BATREG, batreg)),
		 wdt);
}

static void sm5714_chg_cancel_work(void *data)
{
	struct sm5714_chg *chg = data;

	cancel_delayed_work_sync(&chg->poll_work);
}

static int sm5714_chg_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct regulator_config reg_cfg = {};
	struct regulator_dev *rdev;
	struct sm5714_chg *chg;
	u8 id;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	i2c_set_clientdata(client, chg);

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&chg->poll_work, sm5714_chg_poll);

	chg->regmap = devm_regmap_init_i2c(client, &sm5714_chg_regmap_config);
	if (IS_ERR(chg->regmap))
		return dev_err_probe(dev, PTR_ERR(chg->regmap),
				     "failed to init regmap\n");

	ret = sm5714_chg_read(chg, SM5714_CHG_REG_DEVICEID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read device id\n");

	/* Same check as the downstream mfd core */
	if (FIELD_GET(SM5714_CHG_DEVICEID_VENDOR, id) != 0x1)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected device id 0x%02x\n", id);

	dev_info(dev, "SM5714 rev %lu\n", FIELD_GET(GENMASK(7, 3), id));
	sm5714_chg_dump(chg);

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(dev);

	chg->psy = devm_power_supply_register(dev, &sm5714_chg_desc, &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	sm5714_chg_get_limits(chg);

	if (enable_charging && chg->float_uv) {
		chg->managed = true;
		chg->behaviour_auto = true;
		/* Start from a known state */
		chg->resync = true;
	}

	ret = devm_add_action_or_reset(dev, sm5714_chg_cancel_work, chg);
	if (ret)
		return ret;

	queue_delayed_work(system_freezable_wq, &chg->poll_work, 0);

	reg_cfg.dev = dev;
	reg_cfg.driver_data = chg;
	rdev = devm_regulator_register(dev, &sm5714_chg_otg_desc, &reg_cfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register OTG regulator\n");

	/* Flash LED */
	ret = devm_of_platform_populate(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add child devices\n");

	return 0;
}

static void sm5714_chg_shutdown(struct i2c_client *client)
{
	struct sm5714_chg *chg = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&chg->poll_work);

	mutex_lock(&chg->lock);
	if (chg->boost_owned) {
		/* Leave no boost running across a reboot */
		chg->otg_on = false;
		chg->torch_on = false;
		sm5714_chg_update_boost(chg);
	}
	if (chg->managed) {
		/* Downstream sm5714_charger_shutdown() */
		regmap_clear_bits(chg->regmap, SM5714_CHG_REG_CNTL1,
				  SM5714_CHG_CNTL1_ENQ4FET);
		regmap_update_bits(chg->regmap, SM5714_CHG_REG_CNTL2,
				   SM5714_CHG_CNTL2_OP_MODE,
				   SM5714_CHG_OP_MODE_CHG_ON_VBUS);
		regmap_update_bits(chg->regmap, SM5714_CHG_REG_VBUSCNTL,
				   SM5714_CHG_VBUSCNTL_LIMIT,
				   sm5714_chg_vbus_limit_encode(SM5714_CHG_DEFAULT_INPUT_MA));
	}
	mutex_unlock(&chg->lock);
}

static int sm5714_chg_resume(struct device *dev)
{
	struct sm5714_chg *chg = dev_get_drvdata(dev);

	mod_delayed_work(system_freezable_wq, &chg->poll_work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sm5714_chg_pm_ops, NULL, sm5714_chg_resume);

static const struct of_device_id sm5714_chg_of_match[] = {
	{ .compatible = "siliconmitus,sm5714-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5714_chg_of_match);

static const struct i2c_device_id sm5714_chg_id[] = {
	{ "sm5714-charger" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5714_chg_id);

static struct i2c_driver sm5714_chg_driver = {
	.driver = {
		.name = "sm5714-charger",
		.of_match_table = sm5714_chg_of_match,
		.pm = pm_sleep_ptr(&sm5714_chg_pm_ops),
	},
	.probe = sm5714_chg_probe,
	.shutdown = sm5714_chg_shutdown,
	.id_table = sm5714_chg_id,
};
module_i2c_driver(sm5714_chg_driver);

MODULE_AUTHOR("Phapoom Saksri <hello@mindhas403.dev>");
MODULE_DESCRIPTION("Silicon Mitus SM5714 charger driver");
MODULE_LICENSE("GPL");

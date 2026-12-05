// SPDX-License-Identifier: GPL-2.0
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <mt-plat/charger_class.h>
#include <mt-plat/charger_type.h>
#include <mt-plat/mtk_battery.h>

#include "mtk_charger_intf.h"

/* TI bq24196, SLUSB98A, register map. All limits below use micro-units. */
#define BQ_INPUT		0x00
#define BQ_IINLIM		GENMASK(2, 0)
#define BQ_HIZ			BIT(7)
#define BQ_POWER		0x01
#define BQ_WDT_RESET		BIT(6)
#define BQ_CHG_MODE		GENMASK(5, 4)
#define BQ_CHG_ENABLE		BIT(4)
#define BQ_CURRENT		0x02
#define BQ_ICHG			GENMASK(7, 2)
#define BQ_FORCE_20PCT		BIT(0)
#define BQ_TERM_CURRENT		0x03
#define BQ_ITERM		GENMASK(3, 0)
#define BQ_VOLTAGE		0x04
#define BQ_VREG			GENMASK(7, 2)
#define BQ_RECHARGE		BIT(0)
#define BQ_TIMER		0x05
#define BQ_EN_TERM		BIT(7)
#define BQ_EN_TIMER		BIT(3)
#define BQ_STATUS		0x08
#define BQ_CHG_STATUS		GENMASK(5, 4)
#define BQ_CHG_DONE		BQ_CHG_STATUS
#define BQ_POWER_GOOD		BIT(2)
#define BQ_PART			0x0a
#define BQ_PART_MASK		GENMASK(5, 3)
#define BQ_PART_24196		(5 << 3)

#define BQ_ICHG_MIN		512000
#define BQ_ICHG_STEP		64000
#define BQ_VREG_MIN		3504000
#define BQ_VREG_STEP		16000
#define BQ_ITERM_MIN		128000
#define BQ_ITERM_STEP		128000

static const u32 bq_input_limits[] = {
	100000, 150000, 500000, 900000, 1200000, 1500000, 2000000,
};

/* ponytail: pause in OEM bands below the 512 mA termination-capable mode. */
static const struct {
	const char *temp;
	const char *charge;
	const char *voltage;
} a83_profile[] = {
	{ "qcom,little_cool_bat_decidegc", "qcom,temp_little_cool_fastchg_current_ma",
	  "qcom,temp_little_cool_vfloat_mv" },
	{ "qcom,normal_bat_decidegc", "qcom,temp_normal_fastchg_current_ma",
	  "qcom,temp_normal_vfloat_mv_normalchg" },
	{ "qcom,warm_bat_decidegc", "qcom,temp_warm_fastchg_current_ma",
	  "qcom,temp_warm_vfloat_mv" },
};

struct bq24196_a83 {
	struct regmap *regmap;
	struct charger_device *charger;
	struct mutex lock;
	u32 usb_input_ua;
	u32 ac_input_ua;
	u32 termination_ua;
	u32 temp_max;
	struct {
		u32 temp_min;
		u32 current_ua;
		u32 voltage_uv;
	} limits[ARRAY_SIZE(a83_profile)];
	u32 input_ua;
	u32 charge_ua;
	u32 cv_uv;
	bool requested;
};

static int bq24196_apply(struct charger_device *charger)
{
	struct bq24196_a83 *bq = charger_get_data(charger);
	unsigned int status, input_step;
	u32 input, charge, voltage, input_cap;
	int zone, temp, ret;

	if (!bq->requested)
		return regmap_update_bits(bq->regmap, BQ_POWER, BQ_CHG_MODE, 0);

	temp = battery_get_bat_temperature() * 10;
	for (zone = ARRAY_SIZE(bq->limits) - 1; zone >= 0; zone--)
		if (temp >= (int)bq->limits[zone].temp_min)
			break;
	if (zone < 0 || temp >= (int)bq->temp_max)
		return regmap_update_bits(bq->regmap, BQ_POWER, BQ_CHG_MODE, 0);

	ret = regmap_read(bq->regmap, BQ_STATUS, &status);
	if (ret)
		goto disable;
	if (!(status & BQ_POWER_GOOD))
		return regmap_update_bits(bq->regmap, BQ_POWER, BQ_CHG_MODE, 0);

	input_cap = mt_get_charger_type() == STANDARD_CHARGER ?
		bq->ac_input_ua : bq->usb_input_ua;
	input = min(bq->input_ua, input_cap);
	charge = min(bq->charge_ua, bq->limits[zone].current_ua);
	voltage = min(bq->cv_uv, bq->limits[zone].voltage_uv);
	/*
	 * A83's USB profile permits the 512 mA hardware minimum with
	 * the separate 500 mA input limit. FORCE_20PCT prevents normal EOC.
	 */
	if (charge == 500000 && input == 500000)
		charge = BQ_ICHG_MIN;
	if (input < bq_input_limits[0] || charge < BQ_ICHG_MIN ||
	    voltage < BQ_VREG_MIN)
		return regmap_update_bits(bq->regmap, BQ_POWER, BQ_CHG_MODE, 0);

	input_step = ARRAY_SIZE(bq_input_limits) - 1;
	while (bq_input_limits[input_step] > input)
		input_step--;

	ret = regmap_update_bits(bq->regmap, BQ_VOLTAGE, BQ_VREG | BQ_RECHARGE,
				 ((voltage - BQ_VREG_MIN) / BQ_VREG_STEP) << 2);
	if (ret)
		goto disable;
	ret = regmap_update_bits(bq->regmap, BQ_INPUT, BQ_HIZ | BQ_IINLIM,
				 input_step);
	if (ret)
		goto disable;
	ret = regmap_update_bits(bq->regmap, BQ_CURRENT, BQ_ICHG | BQ_FORCE_20PCT,
				 ((charge - BQ_ICHG_MIN) / BQ_ICHG_STEP) << 2);
	if (ret)
		goto disable;
	ret = regmap_update_bits(bq->regmap, BQ_TERM_CURRENT, BQ_ITERM,
				 (bq->termination_ua - BQ_ITERM_MIN) / BQ_ITERM_STEP);
	if (ret)
		goto disable;
	ret = regmap_update_bits(bq->regmap, BQ_TIMER, BQ_EN_TERM | BQ_EN_TIMER,
				 BQ_EN_TERM | BQ_EN_TIMER);
	if (ret)
		goto disable;
	ret = regmap_update_bits(bq->regmap, BQ_POWER, BQ_WDT_RESET | BQ_CHG_MODE,
				 BQ_WDT_RESET | BQ_CHG_ENABLE);
	if (!ret)
		return 0;

disable:
	regmap_update_bits(bq->regmap, BQ_POWER, BQ_CHG_MODE, 0);
	dev_err_ratelimited(&charger->dev, "failed to apply charging limits: %d\n", ret);
	return ret;
}

static int bq24196_enable(struct charger_device *charger, bool enable)
{
	struct bq24196_a83 *bq = charger_get_data(charger);
	int ret;

	mutex_lock(&bq->lock);
	bq->requested = enable;
	ret = bq24196_apply(charger);
	mutex_unlock(&bq->lock);
	return ret;
}

static int bq24196_set_input(struct charger_device *charger, u32 ua)
{
	struct bq24196_a83 *bq = charger_get_data(charger);
	int ret = 0;

	mutex_lock(&bq->lock);
	bq->input_ua = ua;
	if (bq->requested)
		ret = bq24196_apply(charger);
	mutex_unlock(&bq->lock);
	return ret;
}

static int bq24196_set_current(struct charger_device *charger, u32 ua)
{
	struct bq24196_a83 *bq = charger_get_data(charger);
	int ret = 0;

	mutex_lock(&bq->lock);
	bq->charge_ua = ua;
	if (bq->requested)
		ret = bq24196_apply(charger);
	mutex_unlock(&bq->lock);
	return ret;
}

static int bq24196_set_voltage(struct charger_device *charger, u32 uv)
{
	struct bq24196_a83 *bq = charger_get_data(charger);
	int ret = 0;

	mutex_lock(&bq->lock);
	bq->cv_uv = uv;
	if (bq->requested)
		ret = bq24196_apply(charger);
	mutex_unlock(&bq->lock);
	return ret;
}

static int bq24196_unplug(struct charger_device *charger)
{
	struct bq24196_a83 *bq = charger_get_data(charger);
	int ret;

	mutex_lock(&bq->lock);
	bq->requested = false;
	ret = bq24196_apply(charger);
	if (!ret)
		ret = regmap_update_bits(bq->regmap, BQ_INPUT, BQ_IINLIM, 0);
	mutex_unlock(&bq->lock);
	return ret;
}

static int bq24196_done(struct charger_device *charger, bool *done)
{
	struct bq24196_a83 *bq = charger_get_data(charger);
	unsigned int status;
	int ret;

	*done = false;
	ret = regmap_read(bq->regmap, BQ_STATUS, &status);
	if (!ret)
		*done = (status & (BQ_POWER_GOOD | BQ_CHG_STATUS)) ==
			(BQ_POWER_GOOD | BQ_CHG_DONE);
	return ret;
}

static int bq24196_event(struct charger_device *charger, u32 event, u32 args)
{
	switch (event) {
	case EVENT_EOC:
		return charger_dev_notify(charger, CHARGER_DEV_NOTIFY_EOC);
	case EVENT_RECHARGE:
		return charger_dev_notify(charger, CHARGER_DEV_NOTIFY_RECHG);
	default:
		return 0;
	}
}

static int bq24196_kick_wdt(struct charger_device *charger)
{
	struct bq24196_a83 *bq = charger_get_data(charger);
	int ret = 0;

	mutex_lock(&bq->lock);
	if (bq->requested)
		ret = regmap_update_bits(bq->regmap, BQ_POWER, BQ_WDT_RESET,
					 BQ_WDT_RESET);
	mutex_unlock(&bq->lock);
	return ret;
}

static const struct charger_ops bq24196_ops = {
	.kick_wdt = bq24196_kick_wdt,
	.enable = bq24196_enable,
	.plug_out = bq24196_unplug,
	.set_input_current = bq24196_set_input,
	.set_charging_current = bq24196_set_current,
	.set_constant_voltage = bq24196_set_voltage,
	.is_charging_done = bq24196_done,
	.event = bq24196_event,
};

static int bq24196_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	static const struct regmap_config config = {
		.reg_bits = 8, .val_bits = 8, .max_register = BQ_PART,
	};
	static const struct charger_properties props = {
		.alias_name = "bq24196-a83",
	};
	struct device_node *np = client->dev.of_node;
	struct bq24196_a83 *bq;
	u32 usb_ma, ac_ma, term_ma, term_disabled, recharge_mv, temp, ma, mv;
	unsigned int part;
	int i, ret;

	bq = devm_kzalloc(&client->dev, sizeof(*bq), GFP_KERNEL);
	if (!bq)
		return -ENOMEM;
	bq->regmap = devm_regmap_init_i2c(client, &config);
	if (IS_ERR(bq->regmap))
		return PTR_ERR(bq->regmap);
	ret = regmap_read(bq->regmap, BQ_PART, &part);
	if (ret)
		return ret;
	if ((part & BQ_PART_MASK) != BQ_PART_24196)
		return -ENODEV;
	if (of_property_read_u32(np, "qcom,input_current_usb_ma", &usb_ma) ||
	    of_property_read_u32(np, "qcom,input_current_charger_ma", &ac_ma) ||
	    of_property_read_u32(np, "qcom,iterm-ma", &term_ma) ||
	    of_property_read_u32(np, "qcom,iterm-disabled", &term_disabled) ||
	    of_property_read_u32(np, "qcom,recharge-mv", &recharge_mv) ||
	    of_property_read_u32(np, "qcom,hot_bat_decidegc", &bq->temp_max) ||
	    usb_ma < 100 || usb_ma > 500 || ac_ma < usb_ma || ac_ma > 2000 ||
	    term_ma < 128 || term_ma > 150 || term_disabled || recharge_mv != 100 ||
	    bq->temp_max > 530)
		return -EINVAL;
	bq->usb_input_ua = usb_ma * 1000;
	bq->ac_input_ua = ac_ma * 1000;
	bq->termination_ua = term_ma * 1000;
	for (i = 0; i < ARRAY_SIZE(a83_profile); i++) {
		if (of_property_read_u32(np, a83_profile[i].temp, &temp) ||
		    of_property_read_u32(np, a83_profile[i].charge, &ma) ||
		    of_property_read_u32(np, a83_profile[i].voltage, &mv) ||
		    temp < 120 || temp >= bq->temp_max ||
		    (i && temp <= bq->limits[i - 1].temp_min) ||
		    ma < 512 || ma > 2024 || mv < 3504 || mv > 4370)
			return -EINVAL;
		bq->limits[i].temp_min = temp;
		bq->limits[i].current_ua = ma * 1000;
		bq->limits[i].voltage_uv = mv * 1000;
	}
	/* SwitchCharging supplies the first complete set of limits. */
	mutex_init(&bq->lock);
	ret = regmap_update_bits(bq->regmap, BQ_POWER, BQ_CHG_MODE, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(bq->regmap, BQ_INPUT, BQ_IINLIM, 0);
	if (ret)
		return ret;

	bq->charger = charger_device_register("primary_chg", &client->dev, bq,
					      &bq24196_ops, &props);
	if (IS_ERR(bq->charger))
		return PTR_ERR(bq->charger);
	i2c_set_clientdata(client, bq);
	dev_info(&client->dev, "BQ24196 registered as primary_chg, ID 0x%02x\n", part);
	return 0;
}

static int bq24196_remove(struct i2c_client *client)
{
	struct bq24196_a83 *bq = i2c_get_clientdata(client);

	bq24196_enable(bq->charger, false);
	charger_device_unregister(bq->charger);
	return 0;
}

static const struct of_device_id bq24196_of_match[] = {
	{ .compatible = "oppo,bq24196-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, bq24196_of_match);

static const struct i2c_device_id bq24196_ids[] = {
	{ "bq24196-charger", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bq24196_ids);

static struct i2c_driver bq24196_driver = {
	.driver = {
		.name = "bq24196-a83",
		.of_match_table = bq24196_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = bq24196_probe,
	.remove = bq24196_remove,
	.id_table = bq24196_ids,
};
module_i2c_driver(bq24196_driver);

MODULE_DESCRIPTION("OPPO A83 BQ24196 switching charger");
MODULE_LICENSE("GPL");

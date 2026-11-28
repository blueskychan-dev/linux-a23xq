// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MPB03 camera power management IC regulator driver
 *
 * The S2MPB03 is a small I2C PMIC with seven LDOs, used to power the
 * camera modules on Samsung phones. Register layout and voltage ranges
 * are taken from the Samsung downstream s2mpb03 driver.
 */

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define S2MPB03_REG_PMIC_ID		0x00
#define S2MPB03_REG_STATUS		0x01
#define S2MPB03_REG_CTRL		0x02
#define S2MPB03_REG_LDO_CTRL(n)		(0x03 + (n))	/* n = 0..6 */
#define S2MPB03_REG_LDO_SLEW1		0x0a
#define S2MPB03_REG_LDO_SLEW2		0x0b

#define S2MPB03_LDO_ENABLE		BIT(7)
#define S2MPB03_LDO_VSEL_MASK		GENMASK(5, 0)
#define S2MPB03_LDO_N_VOLTAGES		(S2MPB03_LDO_VSEL_MASK + 1)

#define S2MPB03_LDO_ENABLE_TIME_US	150
#define S2MPB03_RAMP_DELAY_UV_US	12000

enum s2mpb03_ldo {
	S2MPB03_LDO1,
	S2MPB03_LDO2,
	S2MPB03_LDO3,
	S2MPB03_LDO4,
	S2MPB03_LDO5,
	S2MPB03_LDO6,
	S2MPB03_LDO7,
	S2MPB03_NUM_LDOS,
};

static const struct regulator_ops s2mpb03_ldo_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
};

#define S2MPB03_LDO(_num, _min_uv, _step_uv)				\
	[S2MPB03_LDO##_num] = {						\
		.name		= "ldo" #_num,				\
		.of_match	= of_match_ptr("ldo" #_num),		\
		.regulators_node = of_match_ptr("regulators"),		\
		.id		= S2MPB03_LDO##_num,			\
		.ops		= &s2mpb03_ldo_ops,			\
		.type		= REGULATOR_VOLTAGE,			\
		.owner		= THIS_MODULE,				\
		.min_uV		= _min_uv,				\
		.uV_step	= _step_uv,				\
		.n_voltages	= S2MPB03_LDO_N_VOLTAGES,		\
		.vsel_reg	= S2MPB03_REG_LDO_CTRL(S2MPB03_LDO##_num), \
		.vsel_mask	= S2MPB03_LDO_VSEL_MASK,		\
		.enable_reg	= S2MPB03_REG_LDO_CTRL(S2MPB03_LDO##_num), \
		.enable_mask	= S2MPB03_LDO_ENABLE,			\
		.enable_time	= S2MPB03_LDO_ENABLE_TIME_US,		\
		.ramp_delay	= S2MPB03_RAMP_DELAY_UV_US,		\
	}

/* LDO1/2/4: 0.7 V + 12.5 mV, LDO3: 0.7 V + 25 mV, LDO5/6/7: 1.8 V + 25 mV */
static const struct regulator_desc s2mpb03_regulators[S2MPB03_NUM_LDOS] = {
	S2MPB03_LDO(1, 700000, 12500),
	S2MPB03_LDO(2, 700000, 12500),
	S2MPB03_LDO(3, 700000, 25000),
	S2MPB03_LDO(4, 700000, 12500),
	S2MPB03_LDO(5, 1800000, 25000),
	S2MPB03_LDO(6, 1800000, 25000),
	S2MPB03_LDO(7, 1800000, 25000),
};

static const struct regmap_config s2mpb03_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = S2MPB03_REG_LDO_SLEW2,
};

static int s2mpb03_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	struct regmap *regmap;
	unsigned int id;
	int i, ret;

	regmap = devm_regmap_init_i2c(client, &s2mpb03_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "failed to init regmap\n");

	ret = regmap_read(regmap, S2MPB03_REG_PMIC_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read PMIC ID\n");

	dev_dbg(dev, "S2MPB03 PMIC ID 0x%02x\n", id);

	config.dev = dev;
	config.regmap = regmap;

	for (i = 0; i < S2MPB03_NUM_LDOS; i++) {
		rdev = devm_regulator_register(dev, &s2mpb03_regulators[i],
					       &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     s2mpb03_regulators[i].name);
	}

	return 0;
}

static const struct of_device_id s2mpb03_of_match[] = {
	{ .compatible = "samsung,s2mpb03" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpb03_of_match);

static const struct i2c_device_id s2mpb03_i2c_id[] = {
	{ "s2mpb03" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s2mpb03_i2c_id);

static struct i2c_driver s2mpb03_driver = {
	.driver = {
		.name = "s2mpb03",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = s2mpb03_of_match,
	},
	.probe = s2mpb03_probe,
	.id_table = s2mpb03_i2c_id,
};
module_i2c_driver(s2mpb03_driver);

MODULE_DESCRIPTION("Samsung S2MPB03 camera PMIC regulator driver");
MODULE_LICENSE("GPL");

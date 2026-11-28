// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5714 flash LED driver (torch mode)
 *
 * The flash LED current source lives in the charger register map of the
 * SM5714 and is powered by the charger's reverse boost, so this is a child
 * device of the sm5714-charger driver. Only the torch ("movie") mode is
 * exposed, as a LED class device; the high current flash mode is never
 * enabled (the flash enable line is held low).
 *
 * Registers, the torch current encoding and the enable sequence come from
 * the Samsung downstream driver (drivers/leds/leds-sm5714-fled.c).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/gpio/consumer.h>
#include <linux/leds.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power/sm5714_charger.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define SM5714_REG_FLEDCNTL1		0x41
#define SM5714_FLEDCNTL1_MODE		GENMASK(1, 0)
#define SM5714_FLED_MODE_OFF		0x0
#define SM5714_FLED_MODE_TORCH		0x1
#define SM5714_FLED_MODE_EXTERNAL	0x3	/* FLASHEN/TORCHEN pins */
#define SM5714_REG_FLEDCNTL2		0x42
#define SM5714_FLEDCNTL2_MLED_CURRENT	GENMASK(6, 4)

/* Torch current: 50 mA + 25 mA * code, code 0..7 (50..225 mA) */
#define SM5714_TORCH_MIN_UA		50000
#define SM5714_TORCH_STEP_UA		25000
#define SM5714_TORCH_MAX_UA		225000

struct sm5714_fled {
	struct device *dev;
	struct regmap *regmap;
	struct led_classdev cdev;
	struct gpio_desc *flash_gpio;
	struct gpio_desc *torch_gpio;
	struct mutex lock;
	bool on;
};

static int sm5714_fled_off(struct sm5714_fled *fled)
{
	int ret;

	ret = regmap_update_bits(fled->regmap, SM5714_REG_FLEDCNTL1,
				 SM5714_FLEDCNTL1_MODE, SM5714_FLED_MODE_OFF);

	gpiod_set_value_cansleep(fled->torch_gpio, 0);
	gpiod_set_value_cansleep(fled->flash_gpio, 0);

	if (fled->on) {
		sm5714_charger_set_torch_boost(fled->dev->parent, false);
		fled->on = false;
	}

	return ret;
}

static int sm5714_fled_brightness_set(struct led_classdev *cdev,
				      enum led_brightness brightness)
{
	struct sm5714_fled *fled = container_of(cdev, struct sm5714_fled, cdev);
	int ret;

	mutex_lock(&fled->lock);

	if (brightness == LED_OFF) {
		ret = sm5714_fled_off(fled);
		goto out;
	}

	/* Same order as downstream: current, boost, then enable */
	ret = regmap_update_bits(fled->regmap, SM5714_REG_FLEDCNTL2,
				 SM5714_FLEDCNTL2_MLED_CURRENT,
				 FIELD_PREP(SM5714_FLEDCNTL2_MLED_CURRENT,
					    brightness - 1));
	if (ret)
		goto out;

	if (fled->on)
		goto out;

	ret = sm5714_charger_set_torch_boost(fled->dev->parent, true);
	if (ret) {
		dev_err(fled->dev, "failed to power the torch: %d\n", ret);
		goto out;
	}
	fled->on = true;

	if (fled->torch_gpio) {
		/* sm5714_fled_control(FLED_MODE_TORCH) with GPIO control */
		ret = regmap_update_bits(fled->regmap, SM5714_REG_FLEDCNTL1,
					 SM5714_FLEDCNTL1_MODE,
					 SM5714_FLED_MODE_EXTERNAL);
		if (!ret) {
			gpiod_set_value_cansleep(fled->flash_gpio, 0);
			gpiod_set_value_cansleep(fled->torch_gpio, 1);
		}
	} else {
		ret = regmap_update_bits(fled->regmap, SM5714_REG_FLEDCNTL1,
					 SM5714_FLEDCNTL1_MODE,
					 SM5714_FLED_MODE_TORCH);
	}

	if (ret)
		sm5714_fled_off(fled);

out:
	mutex_unlock(&fled->lock);

	return ret;
}

static void sm5714_fled_cleanup(void *data)
{
	struct sm5714_fled *fled = data;

	mutex_lock(&fled->lock);
	sm5714_fled_off(fled);
	mutex_unlock(&fled->lock);
}

static int sm5714_fled_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct led_init_data init_data = {};
	struct fwnode_handle *child;
	struct sm5714_fled *fled;
	u32 max_ua = SM5714_TORCH_MAX_UA;
	int ret;

	fled = devm_kzalloc(dev, sizeof(*fled), GFP_KERNEL);
	if (!fled)
		return -ENOMEM;

	fled->dev = dev;

	fled->regmap = dev_get_regmap(dev->parent, NULL);
	if (!fled->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = devm_mutex_init(dev, &fled->lock);
	if (ret)
		return ret;

	/* Optional enable lines; without them the mode register is used */
	fled->flash_gpio = devm_gpiod_get_optional(dev, "flash", GPIOD_OUT_LOW);
	if (IS_ERR(fled->flash_gpio))
		return dev_err_probe(dev, PTR_ERR(fled->flash_gpio),
				     "failed to get flash GPIO\n");

	fled->torch_gpio = devm_gpiod_get_optional(dev, "torch", GPIOD_OUT_LOW);
	if (IS_ERR(fled->torch_gpio))
		return dev_err_probe(dev, PTR_ERR(fled->torch_gpio),
				     "failed to get torch GPIO\n");

	/* sm5714_fled_init() */
	ret = regmap_update_bits(fled->regmap, SM5714_REG_FLEDCNTL1,
				 SM5714_FLEDCNTL1_MODE, SM5714_FLED_MODE_OFF);
	if (ret)
		return dev_err_probe(dev, ret, "failed to turn the LED off\n");

	ret = devm_add_action_or_reset(dev, sm5714_fled_cleanup, fled);
	if (ret)
		return ret;

	child = device_get_next_child_node(dev, NULL);
	if (!child)
		return dev_err_probe(dev, -EINVAL, "no LED child node\n");

	fwnode_property_read_u32(child, "led-max-microamp", &max_ua);
	max_ua = clamp(max_ua, SM5714_TORCH_MIN_UA, SM5714_TORCH_MAX_UA);

	fled->cdev.max_brightness =
		(max_ua - SM5714_TORCH_MIN_UA) / SM5714_TORCH_STEP_UA + 1;
	fled->cdev.brightness_set_blocking = sm5714_fled_brightness_set;
	fled->cdev.flags = LED_CORE_SUSPENDRESUME;

	init_data.fwnode = child;
	init_data.devicename = "sm5714";
	init_data.default_label = "torch";

	ret = devm_led_classdev_register_ext(dev, &fled->cdev, &init_data);
	fwnode_handle_put(child);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register LED\n");

	return 0;
}

static const struct of_device_id sm5714_fled_of_match[] = {
	{ .compatible = "siliconmitus,sm5714-fled" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5714_fled_of_match);

static struct platform_driver sm5714_fled_driver = {
	.driver = {
		.name = "sm5714-fled",
		.of_match_table = sm5714_fled_of_match,
	},
	.probe = sm5714_fled_probe,
};
module_platform_driver(sm5714_fled_driver);

MODULE_AUTHOR("Phapoom Saksri <hello@mindhas403.dev>");
MODULE_DESCRIPTION("Silicon Mitus SM5714 flash LED driver");
MODULE_LICENSE("GPL");

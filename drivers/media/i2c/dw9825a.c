// SPDX-License-Identifier: GPL-2.0
/*
 * Dongwoon DW9825A voice coil motor (VCM) driver
 *
 * There is no public datasheet. The register usage below follows the
 * Samsung Galaxy A23 5G stock camera stack:
 *  - 0x00/0x01 hold the DAC code, MSB first and left-justified. CamX
 *    writes a 10-bit code shifted left by 6, as one 16-bit write to 0x00.
 *  - 0x02 is a control register. CamX writes 0x00 there at init time.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define DW9825A_REG_DAC			CCI_REG16(0x00)
#define DW9825A_DAC_SHIFT		6

#define DW9825A_REG_CONTROL		CCI_REG8(0x02)
#define DW9825A_CONTROL_ACTIVE		0x00

#define DW9825A_MAX_FOCUS_POS		1023
/*
 * Initial lens position written by the stock camera stack. With no autofocus
 * in userspace, code 0 leaves the lens at its mechanical end stop and the
 * image soft at normal distances.
 */
#define DW9825A_DEFAULT_FOCUS_POS	240
/* Move the lens in small steps on power transitions to avoid a click */
#define DW9825A_MOVE_STEPS		16
#define DW9825A_MOVE_DELAY_US		1000

/* Stock delays: 10 ms after VIO (CamX), 12 ms after VDD (kernel DT) */
#define DW9825A_VIO_DELAY_US		10000
#define DW9825A_VDD_DELAY_US		12000

struct dw9825a {
	struct v4l2_subdev sd;
	struct device *dev;
	struct regmap *regmap;
	struct regulator *vio;
	struct regulator *vdd;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
};

static inline struct dw9825a *sd_to_dw9825a(struct v4l2_subdev *sd)
{
	return container_of(sd, struct dw9825a, sd);
}

static int dw9825a_set_dac(struct dw9825a *dw, u16 val)
{
	return cci_write(dw->regmap, DW9825A_REG_DAC,
			 val << DW9825A_DAC_SHIFT, NULL);
}

static int dw9825a_power_off(struct dw9825a *dw)
{
	int ret, ret2;

	ret = regulator_disable(dw->vdd);
	ret2 = regulator_disable(dw->vio);

	return ret ?: ret2;
}

static int dw9825a_power_on(struct dw9825a *dw)
{
	int ret;

	ret = regulator_enable(dw->vio);
	if (ret)
		return ret;
	fsleep(DW9825A_VIO_DELAY_US);

	ret = regulator_enable(dw->vdd);
	if (ret)
		goto err_vio;
	fsleep(DW9825A_VDD_DELAY_US);

	ret = cci_write(dw->regmap, DW9825A_REG_CONTROL,
			DW9825A_CONTROL_ACTIVE, NULL);
	if (ret) {
		dev_err(dw->dev, "failed to activate: %d\n", ret);
		goto err_vdd;
	}

	return 0;

err_vdd:
	regulator_disable(dw->vdd);
err_vio:
	regulator_disable(dw->vio);
	return ret;
}

static int dw9825a_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dw9825a *dw = container_of(ctrl->handler, struct dw9825a, ctrls);
	int ret = 0;

	/* Only touch the hardware while it is powered */
	if (!pm_runtime_get_if_in_use(dw->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_FOCUS_ABSOLUTE:
		ret = dw9825a_set_dac(dw, ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(dw->dev);

	return ret;
}

static const struct v4l2_ctrl_ops dw9825a_ctrl_ops = {
	.s_ctrl = dw9825a_set_ctrl,
};

static int dw9825a_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct dw9825a *dw = sd_to_dw9825a(sd);
	int val;

	/*
	 * Park the lens gently. VDD may be shared with other devices and stay
	 * on, so leave the DAC at zero as well.
	 */
	for (val = dw->focus->val; val > 0; val -= DW9825A_MOVE_STEPS) {
		dw9825a_set_dac(dw, val);
		fsleep(DW9825A_MOVE_DELAY_US);
	}
	dw9825a_set_dac(dw, 0);

	return dw9825a_power_off(dw);
}

static int dw9825a_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct dw9825a *dw = sd_to_dw9825a(sd);
	int target = dw->focus->val;
	int val, ret;

	ret = dw9825a_power_on(dw);
	if (ret)
		return ret;

	for (val = target % DW9825A_MOVE_STEPS; val < target;
	     val += DW9825A_MOVE_STEPS) {
		ret = dw9825a_set_dac(dw, val);
		if (ret)
			goto err_power_off;
		fsleep(DW9825A_MOVE_DELAY_US);
	}

	ret = dw9825a_set_dac(dw, target);
	if (ret)
		goto err_power_off;

	return 0;

err_power_off:
	dw9825a_power_off(dw);
	return ret;
}

static int dw9825a_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int dw9825a_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops dw9825a_internal_ops = {
	.open = dw9825a_open,
	.close = dw9825a_close,
};

static const struct v4l2_subdev_ops dw9825a_ops = { };

static int dw9825a_init_controls(struct dw9825a *dw)
{
	v4l2_ctrl_handler_init(&dw->ctrls, 1);

	dw->focus = v4l2_ctrl_new_std(&dw->ctrls, &dw9825a_ctrl_ops,
				      V4L2_CID_FOCUS_ABSOLUTE, 0,
				      DW9825A_MAX_FOCUS_POS, 1,
				      DW9825A_DEFAULT_FOCUS_POS);

	if (dw->ctrls.error) {
		int ret = dw->ctrls.error;

		v4l2_ctrl_handler_free(&dw->ctrls);
		return dev_err_probe(dw->dev, ret, "failed to init controls\n");
	}

	dw->sd.ctrl_handler = &dw->ctrls;

	return 0;
}

static int dw9825a_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct dw9825a *dw;
	int ret;

	dw = devm_kzalloc(dev, sizeof(*dw), GFP_KERNEL);
	if (!dw)
		return -ENOMEM;

	dw->dev = dev;

	dw->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(dw->regmap))
		return PTR_ERR(dw->regmap);

	dw->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(dw->vio))
		return dev_err_probe(dev, PTR_ERR(dw->vio),
				     "failed to get vio supply\n");

	dw->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(dw->vdd))
		return dev_err_probe(dev, PTR_ERR(dw->vdd),
				     "failed to get vdd supply\n");

	v4l2_i2c_subdev_init(&dw->sd, client, &dw9825a_ops);
	dw->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	dw->sd.internal_ops = &dw9825a_internal_ops;

	ret = dw9825a_init_controls(dw);
	if (ret)
		return ret;

	ret = media_entity_pads_init(&dw->sd.entity, 0, NULL);
	if (ret)
		goto err_free_ctrls;

	dw->sd.entity.function = MEDIA_ENT_F_LENS;

	/*
	 * Power up once to check that the chip answers. Without runtime PM
	 * this leaves it powered, so the lens keeps working.
	 */
	ret = dw9825a_power_on(dw);
	if (ret) {
		dev_err_probe(dev, ret, "failed to power on\n");
		goto err_cleanup_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev(&dw->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto err_pm;
	}

	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_set_suspended(dev);
	dw9825a_power_off(dw);
err_cleanup_entity:
	media_entity_cleanup(&dw->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&dw->ctrls);
	return ret;
}

static void dw9825a_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9825a *dw = sd_to_dw9825a(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&dw->ctrls);
	media_entity_cleanup(&dw->sd.entity);

	pm_runtime_dont_use_autosuspend(&client->dev);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		dw9825a_runtime_suspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id dw9825a_of_match[] = {
	{ .compatible = "dongwoon,dw9825a" },
	{ }
};
MODULE_DEVICE_TABLE(of, dw9825a_of_match);

static const struct i2c_device_id dw9825a_id[] = {
	{ "dw9825a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, dw9825a_id);

static DEFINE_RUNTIME_DEV_PM_OPS(dw9825a_pm_ops, dw9825a_runtime_suspend,
				 dw9825a_runtime_resume, NULL);

static struct i2c_driver dw9825a_i2c_driver = {
	.driver = {
		.name = "dw9825a",
		.pm = pm_ptr(&dw9825a_pm_ops),
		.of_match_table = dw9825a_of_match,
	},
	.probe = dw9825a_probe,
	.remove = dw9825a_remove,
	.id_table = dw9825a_id,
};
module_i2c_driver(dw9825a_i2c_driver);

MODULE_DESCRIPTION("Dongwoon DW9825A VCM driver");
MODULE_LICENSE("GPL");

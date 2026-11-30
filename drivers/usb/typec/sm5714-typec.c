// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5714 USB Type-C port driver
 *
 * The SM5714 USB PD block runs the Type-C attach state machine in
 * hardware and reports the result in CC_STATUS. This driver only uses that
 * part: it reports the port state to the Type-C class, switches the USB
 * controller between host and device through a USB role switch and turns
 * on VBUS (the SM5714 charger's OTG boost) when a sink is attached. USB PD
 * messaging is left disabled, so the port stays at 5 V.
 *
 * Register addresses and values come from the Samsung downstream driver
 * (drivers/usb/typec/sm/sm5714/sm5714_typec.c).
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeirq.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/string_choices.h>
#include <linux/usb/role.h>
#include <linux/usb/typec.h>

#define SM5714_REG_INT1			0x01
#define SM5714_REG_INT_MASK1		0x06
#define SM5714_INT_NUM			5
#define SM5714_REG_STATUS1		0x0b
#define SM5714_STATUS1_VBUSPOK		BIT(0)
#define SM5714_STATUS1_ATTACH		BIT(3)
#define SM5714_STATUS1_DETACH		BIT(4)
#define SM5714_REG_CORR_CNTL4		0x23
#define SM5714_REG_CORR_CNTL5		0x24
#define SM5714_REG_CC_STATUS		0x28
#define SM5714_CC_STATUS_ATTACH_TYPE	GENMASK(2, 0)
#define SM5714_ATTACH_NONE		0x0
#define SM5714_ATTACH_SOURCE		0x1	/* partner is a source */
#define SM5714_ATTACH_SINK		0x2	/* partner is a sink */
#define SM5714_ATTACH_AUDIO		0x3
#define SM5714_ATTACH_UNORI_DEBUG	0x4
#define SM5714_ATTACH_ORI_DEBUG		0x5
#define SM5714_CC_STATUS_ADV_CURR	GENMASK(4, 3)
#define SM5714_ADV_CURR_DEFAULT		0x00
#define SM5714_ADV_CURR_1_5A		0x08
#define SM5714_CC_STATUS_FLIP		BIT(5)
#define SM5714_REG_CC_CNTL1		0x29
#define SM5714_CC_CNTL1_DRP		0x41
#define SM5714_CC_CNTL1_SNK		0x45
#define SM5714_CC_CNTL1_SRC		0x49
#define SM5714_REG_CC_CNTL3		0x2b
#define SM5714_CC_CNTL3_OP_EN		0x80
#define SM5714_CC_CNTL3_UNATT_SRC	0x81
#define SM5714_CC_CNTL3_UNATT_SNK	0x82
#define SM5714_CC_CNTL3_DETACH		BIT(3)
#define SM5714_REG_CC_CNTL5		0x2d
#define SM5714_CC_CNTL5_VCONN_OFF	0x18
#define SM5714_REG_CC_CNTL7		0x2f
#define SM5714_CC_CNTL7_PR_SWAP		GENMASK(1, 0)
#define SM5714_REG_PD_CNTL1		0x38
#define SM5714_REG_PD_CNTL2		0x39
#define SM5714_PD_CNTL2_DFP		BIT(0)
#define SM5714_PD_CNTL2_SRC		BIT(1)
#define SM5714_PD_CNTL2_DETACHED	0x04
#define SM5714_REG_PD_CNTL4		0x3b
#define SM5714_PD_CNTL4_RESET_DONE	0x01
#define SM5714_REG_PD_STATE0		0xd5
#define SM5714_PD_STATE0_CC_STATE	GENMASK(3, 0)
#define SM5714_CC_STATE_DISABLED	0x1
#define SM5714_CC_STATE_ATTWAIT_SRC	0xa
#define SM5714_REG_PD_STATE3		0xd8
#define SM5714_PD_STATE3_RESET_WAIT	GENMASK(2, 1)

/* Only the attach state machine interrupts are used */
#define SM5714_INT1_ENABLED	(SM5714_STATUS1_VBUSPOK | SM5714_STATUS1_ATTACH | \
				 SM5714_STATUS1_DETACH)

struct sm5714_typec {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *muic;
	struct regulator *vbus;
	struct usb_role_switch *role_sw;
	struct typec_capability cap;
	struct typec_port *port;
	struct typec_partner *partner;
	struct mutex lock;

	enum typec_port_type port_type;
	unsigned int attach_type;	/* SM5714_ATTACH_*, NONE if detached */
	bool vbus_on;
};

static const struct regmap_config sm5714_typec_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

/*
 * The SM5714 MUIC (I2C 0x25, same chip) switches the connector D+/D- lines
 * onto the SoC. In automatic mode it only closes the switch after detecting
 * a USB host by BC1.2, which needs VBUS coming in, so it stays open when we
 * source VBUS ourselves. Force the USB path while we are the host.
 */
#define SM5714_MUIC_ADDR		0x25
#define SM5714_MUIC_REG_MANUAL_SW	0x06
#define SM5714_MUIC_MANSW_MANUAL	BIT(7)
#define SM5714_MUIC_MANSW_USB		(0x1 << 3 | 0x1)

static void sm5714_typec_set_muic(struct sm5714_typec *sm, enum usb_role role)
{
	unsigned int val = 0;
	int ret;

	if (!sm->muic)
		return;

	if (role == USB_ROLE_HOST)
		val = SM5714_MUIC_MANSW_MANUAL | SM5714_MUIC_MANSW_USB;

	ret = regmap_write(sm->muic, SM5714_MUIC_REG_MANUAL_SW, val);
	if (ret)
		dev_warn(sm->dev, "failed to set the MUIC switch: %d\n", ret);
}

static u8 sm5714_typec_cc_cntl1(enum typec_port_type type)
{
	switch (type) {
	case TYPEC_PORT_SNK:
		return SM5714_CC_CNTL1_SNK;
	case TYPEC_PORT_SRC:
		return SM5714_CC_CNTL1_SRC;
	case TYPEC_PORT_DRP:
	default:
		return SM5714_CC_CNTL1_DRP;
	}
}

static u8 sm5714_typec_cc_cntl3(enum typec_port_type type)
{
	switch (type) {
	case TYPEC_PORT_SNK:
		return SM5714_CC_CNTL3_UNATT_SNK;
	case TYPEC_PORT_SRC:
		return SM5714_CC_CNTL3_UNATT_SRC;
	case TYPEC_PORT_DRP:
	default:
		return SM5714_CC_CNTL3_OP_EN;
	}
}

static void sm5714_typec_set_vbus(struct sm5714_typec *sm, bool on)
{
	int ret;

	if (sm->vbus_on == on)
		return;

	if (on)
		ret = regulator_enable(sm->vbus);
	else
		ret = regulator_disable(sm->vbus);

	if (ret) {
		dev_err(sm->dev, "failed to turn VBUS %s: %d\n",
			str_on_off(on), ret);
		return;
	}

	sm->vbus_on = on;
}

static void sm5714_typec_set_role(struct sm5714_typec *sm, enum usb_role role)
{
	int ret;

	sm5714_typec_set_muic(sm, role);

	ret = usb_role_switch_set_role(sm->role_sw, role);
	if (ret)
		dev_err(sm->dev, "failed to set USB role %s: %d\n",
			usb_role_string(role), ret);
}

static void sm5714_typec_unregister_partner(struct sm5714_typec *sm)
{
	if (sm->partner) {
		typec_unregister_partner(sm->partner);
		sm->partner = NULL;
	}
}

/*
 * Called with sm->lock held. @hw restarts the attach state machine, which
 * is only done when the hardware no longer reports an attached partner.
 */
static void sm5714_typec_detach(struct sm5714_typec *sm, bool hw)
{
	struct regmap *map = sm->regmap;
	unsigned int val;

	dev_dbg(sm->dev, "detached\n");

	/* sm5714_usbpd_notify_detach() */
	sm5714_typec_set_vbus(sm, false);
	sm5714_typec_set_role(sm, USB_ROLE_NONE);
	sm5714_typec_unregister_partner(sm);

	typec_set_pwr_role(sm->port, TYPEC_SINK);
	typec_set_data_role(sm->port, TYPEC_DEVICE);
	typec_set_vconn_role(sm->port, TYPEC_SINK);
	typec_set_pwr_opmode(sm->port, TYPEC_PWR_MODE_USB);
	typec_set_orientation(sm->port, TYPEC_ORIENTATION_NONE);

	sm->attach_type = SM5714_ATTACH_NONE;

	if (!hw)
		return;

	regmap_write(map, SM5714_REG_CC_CNTL5, SM5714_CC_CNTL5_VCONN_OFF);
	regmap_write(map, SM5714_REG_CORR_CNTL5, 0x00);
	regmap_write(map, SM5714_REG_PD_CNTL2, SM5714_PD_CNTL2_DETACHED);
	if (!regmap_read(map, SM5714_REG_PD_STATE3, &val))
		regmap_write(map, SM5714_REG_PD_CNTL4,
			     (val & SM5714_PD_STATE3_RESET_WAIT) ?
			     SM5714_PD_CNTL4_RESET_DONE : 0x00);
	regmap_write(map, SM5714_REG_PD_CNTL1, 0x00);
	regmap_clear_bits(map, SM5714_REG_CC_CNTL7, SM5714_CC_CNTL7_PR_SWAP);

	/* Back to the configured port type and restart the state machine */
	regmap_write(map, SM5714_REG_CC_CNTL1,
		     sm5714_typec_cc_cntl1(sm->port_type));
	regmap_write(map, SM5714_REG_CC_CNTL3,
		     sm5714_typec_cc_cntl3(sm->port_type));
}

static enum typec_pwr_opmode sm5714_typec_opmode(unsigned int cc_status)
{
	switch (cc_status & SM5714_CC_STATUS_ADV_CURR) {
	case SM5714_ADV_CURR_DEFAULT:
		return TYPEC_PWR_MODE_USB;
	case SM5714_ADV_CURR_1_5A:
		return TYPEC_PWR_MODE_1_5A;
	default:
		return TYPEC_PWR_MODE_3_0A;
	}
}

/* Called with sm->lock held */
static void sm5714_typec_attach(struct sm5714_typec *sm)
{
	struct typec_partner_desc desc = {};
	enum typec_role pwr_role = TYPEC_SINK;
	enum usb_role usb_role = USB_ROLE_NONE;
	unsigned int cc_status, type;
	int ret;

	ret = regmap_read(sm->regmap, SM5714_REG_CC_STATUS, &cc_status);
	if (ret) {
		dev_err(sm->dev, "failed to read CC status: %d\n", ret);
		return;
	}

	type = cc_status & SM5714_CC_STATUS_ATTACH_TYPE;
	if (type == sm->attach_type)
		return;

	if (sm->attach_type != SM5714_ATTACH_NONE)
		sm5714_typec_detach(sm, false);

	dev_dbg(sm->dev, "attached, CC status 0x%02x\n", cc_status);

	switch (type) {
	case SM5714_ATTACH_SOURCE:
		/* We are the sink and the USB device */
		sm5714_typec_set_vbus(sm, false);
		regmap_clear_bits(sm->regmap, SM5714_REG_PD_CNTL2,
				  SM5714_PD_CNTL2_DFP | SM5714_PD_CNTL2_SRC);
		usb_role = USB_ROLE_DEVICE;
		typec_set_pwr_opmode(sm->port, sm5714_typec_opmode(cc_status));
		break;
	case SM5714_ATTACH_SINK:
		/* We are the source and the USB host */
		regmap_set_bits(sm->regmap, SM5714_REG_PD_CNTL2,
				SM5714_PD_CNTL2_DFP | SM5714_PD_CNTL2_SRC);
		sm5714_typec_set_vbus(sm, true);
		pwr_role = TYPEC_SOURCE;
		usb_role = USB_ROLE_HOST;
		typec_set_pwr_opmode(sm->port, TYPEC_PWR_MODE_USB);
		break;
	case SM5714_ATTACH_AUDIO:
		desc.accessory = TYPEC_ACCESSORY_AUDIO;
		break;
	case SM5714_ATTACH_UNORI_DEBUG:
	case SM5714_ATTACH_ORI_DEBUG:
		/* Debug source: we are the sink */
		desc.accessory = TYPEC_ACCESSORY_DEBUG;
		usb_role = USB_ROLE_DEVICE;
		break;
	default:
		dev_warn(sm->dev, "unknown attach type, CC status 0x%02x\n",
			 cc_status);
		return;
	}

	sm->partner = typec_register_partner(sm->port, &desc);
	if (IS_ERR(sm->partner)) {
		dev_err(sm->dev, "failed to register partner: %ld\n",
			PTR_ERR(sm->partner));
		sm->partner = NULL;
	}

	typec_set_pwr_role(sm->port, pwr_role);
	typec_set_data_role(sm->port, pwr_role == TYPEC_SOURCE ?
			    TYPEC_HOST : TYPEC_DEVICE);
	typec_set_vconn_role(sm->port, TYPEC_SINK);
	typec_set_orientation(sm->port, (cc_status & SM5714_CC_STATUS_FLIP) ?
			      TYPEC_ORIENTATION_REVERSE :
			      TYPEC_ORIENTATION_NORMAL);

	sm5714_typec_set_role(sm, usb_role);

	sm->attach_type = type;
}

/*
 * sm5714_check_cc_state(): restart a state machine that is stuck in the
 * disabled or attach-wait-source state while unattached.
 */
static void sm5714_typec_check_cc_state(struct sm5714_typec *sm)
{
	unsigned int state;

	if (regmap_read(sm->regmap, SM5714_REG_PD_STATE0, &state))
		return;

	state &= SM5714_PD_STATE0_CC_STATE;
	if (state == SM5714_CC_STATE_DISABLED ||
	    state == SM5714_CC_STATE_ATTWAIT_SRC)
		regmap_write(sm->regmap, SM5714_REG_CC_CNTL3,
			     SM5714_CC_CNTL3_UNATT_SNK);
	else
		regmap_write(sm->regmap, SM5714_REG_CC_CNTL3,
			     sm5714_typec_cc_cntl3(sm->port_type));
}

static void sm5714_typec_update(struct sm5714_typec *sm, bool initial)
{
	u8 intr[SM5714_INT_NUM];
	unsigned int status;
	int ret;

	mutex_lock(&sm->lock);

	/* Reading the interrupt registers clears them */
	ret = regmap_bulk_read(sm->regmap, SM5714_REG_INT1, intr, sizeof(intr));
	if (!ret)
		ret = regmap_read(sm->regmap, SM5714_REG_STATUS1, &status);
	if (ret) {
		dev_err(sm->dev, "failed to read status: %d\n", ret);
		goto out;
	}

	if (initial)
		intr[0] = status & SM5714_INT1_ENABLED;

	dev_dbg(sm->dev, "INT1 0x%02x STATUS1 0x%02x\n", intr[0], status);

	if ((intr[0] & SM5714_STATUS1_VBUSPOK) &&
	    (status & SM5714_STATUS1_VBUSPOK) &&
	    !(status & SM5714_STATUS1_ATTACH))
		sm5714_typec_check_cc_state(sm);

	if (status & SM5714_STATUS1_ATTACH) {
		/* A detach and a new attach may come in one interrupt */
		if ((intr[0] & SM5714_STATUS1_DETACH) &&
		    sm->attach_type != SM5714_ATTACH_NONE)
			sm5714_typec_detach(sm, false);
		sm5714_typec_attach(sm);
	} else if (sm->attach_type != SM5714_ATTACH_NONE ||
		   (intr[0] & SM5714_STATUS1_DETACH)) {
		sm5714_typec_detach(sm, true);
	}

out:
	mutex_unlock(&sm->lock);
}

static irqreturn_t sm5714_typec_irq(int irq, void *data)
{
	struct sm5714_typec *sm = data;

	sm5714_typec_update(sm, false);

	return IRQ_HANDLED;
}

static int sm5714_typec_port_type_set(struct typec_port *port,
				      enum typec_port_type type)
{
	struct sm5714_typec *sm = typec_get_drvdata(port);
	int ret;

	mutex_lock(&sm->lock);

	sm->port_type = type;

	if (type == TYPEC_PORT_DRP) {
		/* sm5714_rprd_mode_change(TYPE_C_ATTACH_DRP) */
		ret = regmap_write(sm->regmap, SM5714_REG_CC_CNTL1,
				   SM5714_CC_CNTL1_DRP);
		goto out;
	}

	/* sm5714_set_detach(), wait, sm5714_set_attach() */
	ret = regmap_set_bits(sm->regmap, SM5714_REG_CC_CNTL3,
			      SM5714_CC_CNTL3_DETACH);
	if (ret)
		goto out;

	mutex_unlock(&sm->lock);
	msleep(1000);
	mutex_lock(&sm->lock);

	ret = regmap_write(sm->regmap, SM5714_REG_CC_CNTL1,
			   sm5714_typec_cc_cntl1(sm->port_type));
	if (!ret)
		ret = regmap_write(sm->regmap, SM5714_REG_CC_CNTL3,
				   sm5714_typec_cc_cntl3(sm->port_type));
out:
	mutex_unlock(&sm->lock);

	return ret;
}

static const struct typec_operations sm5714_typec_ops = {
	.port_type_set = sm5714_typec_port_type_set,
};

static int sm5714_typec_hw_init(struct sm5714_typec *sm)
{
	struct regmap *map = sm->regmap;
	unsigned int status, val;
	int i, ret;

	ret = regmap_read(map, SM5714_REG_STATUS1, &status);
	if (ret)
		return ret;

	/* sm5714_usbpd_reg_init(): no SBU sourcing, no water detection */
	regmap_write(map, SM5714_REG_CORR_CNTL5, 0x00);
	regmap_write(map, SM5714_REG_CORR_CNTL4, 0x00);
	if (!regmap_read(map, SM5714_REG_PD_STATE3, &val) &&
	    (val & SM5714_PD_STATE3_RESET_WAIT))
		regmap_write(map, SM5714_REG_PD_CNTL4,
			     SM5714_PD_CNTL4_RESET_DONE);

	/*
	 * Switch from the reset default (sink only) to the configured port
	 * type. If a partner is already attached (e.g. the USB cable we boot
	 * with) this is deferred to the detach, so it is not disturbed.
	 */
	if (!(status & SM5714_STATUS1_ATTACH)) {
		ret = regmap_write(map, SM5714_REG_CC_CNTL1,
				   sm5714_typec_cc_cntl1(sm->port_type));
		if (ret)
			return ret;
		sm5714_typec_check_cc_state(sm);
	}

	/* Unmask attach, detach and VBUS, mask everything else */
	for (i = 0; i < SM5714_INT_NUM; i++) {
		ret = regmap_write(map, SM5714_REG_INT_MASK1 + i,
				   i ? 0xff : (u8)~SM5714_INT1_ENABLED);
		if (ret)
			return ret;
	}

	return 0;
}

static void sm5714_typec_put_role_sw(void *data)
{
	usb_role_switch_put(data);
}

static void sm5714_typec_unregister_port(void *data)
{
	struct sm5714_typec *sm = data;

	mutex_lock(&sm->lock);
	sm5714_typec_set_role(sm, USB_ROLE_NONE);
	sm5714_typec_unregister_partner(sm);
	mutex_unlock(&sm->lock);
	typec_unregister_port(sm->port);
}

static void sm5714_typec_vbus_off(void *data)
{
	struct sm5714_typec *sm = data;

	sm5714_typec_set_vbus(sm, false);
}

static int sm5714_typec_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct fwnode_handle *connector;
	struct sm5714_typec *sm;
	struct i2c_client *muic;
	int ret;

	sm = devm_kzalloc(dev, sizeof(*sm), GFP_KERNEL);
	if (!sm)
		return -ENOMEM;

	sm->dev = dev;
	i2c_set_clientdata(client, sm);

	ret = devm_mutex_init(dev, &sm->lock);
	if (ret)
		return ret;

	sm->regmap = devm_regmap_init_i2c(client, &sm5714_typec_regmap_config);
	if (IS_ERR(sm->regmap))
		return dev_err_probe(dev, PTR_ERR(sm->regmap),
				     "failed to init regmap\n");

	muic = devm_i2c_new_dummy_device(dev, client->adapter, SM5714_MUIC_ADDR);
	if (IS_ERR(muic)) {
		dev_warn(dev, "no MUIC, USB host may not work: %ld\n",
			 PTR_ERR(muic));
	} else {
		sm->muic = devm_regmap_init_i2c(muic,
						&sm5714_typec_regmap_config);
		if (IS_ERR(sm->muic)) {
			dev_warn(dev, "failed to init the MUIC regmap: %ld\n",
				 PTR_ERR(sm->muic));
			sm->muic = NULL;
		}
	}

	sm->vbus = devm_regulator_get(dev, "vbus");
	if (IS_ERR(sm->vbus))
		return dev_err_probe(dev, PTR_ERR(sm->vbus),
				     "failed to get VBUS supply\n");

	ret = devm_add_action_or_reset(dev, sm5714_typec_vbus_off, sm);
	if (ret)
		return ret;

	connector = device_get_named_child_node(dev, "connector");
	if (!connector)
		return dev_err_probe(dev, -ENODEV, "no connector node\n");

	ret = typec_get_fw_cap(&sm->cap, connector);
	if (ret) {
		fwnode_handle_put(connector);
		return dev_err_probe(dev, ret, "invalid connector node\n");
	}

	sm->role_sw = fwnode_usb_role_switch_get(connector);
	fwnode_handle_put(connector);
	if (IS_ERR(sm->role_sw))
		return dev_err_probe(dev, PTR_ERR(sm->role_sw),
				     "failed to get USB role switch\n");
	if (!sm->role_sw)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "USB role switch not ready\n");

	ret = devm_add_action_or_reset(dev, sm5714_typec_put_role_sw,
				       sm->role_sw);
	if (ret)
		return ret;

	sm->port_type = sm->cap.type;
	sm->attach_type = SM5714_ATTACH_NONE;

	ret = sm5714_typec_hw_init(sm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init hardware\n");

	sm->cap.revision = USB_TYPEC_REV_1_2;
	sm->cap.accessory[0] = TYPEC_ACCESSORY_AUDIO;
	sm->cap.accessory[1] = TYPEC_ACCESSORY_DEBUG;
	sm->cap.orientation_aware = true;
	sm->cap.driver_data = sm;
	sm->cap.ops = &sm5714_typec_ops;

	sm->port = typec_register_port(dev, &sm->cap);
	if (IS_ERR(sm->port))
		return dev_err_probe(dev, PTR_ERR(sm->port),
				     "failed to register port\n");

	ret = devm_add_action_or_reset(dev, sm5714_typec_unregister_port, sm);
	if (ret)
		return ret;

	/* Pick up a partner attached before the driver loaded */
	sm5714_typec_update(sm, true);

	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					sm5714_typec_irq, IRQF_ONESHOT,
					dev_name(dev), sm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	ret = devm_device_init_wakeup(dev);
	if (!ret)
		ret = dev_pm_set_wake_irq(dev, client->irq);
	if (ret)
		dev_warn(dev, "failed to set up wakeup: %d\n", ret);

	return 0;
}

static void sm5714_typec_remove(struct i2c_client *client)
{
	dev_pm_clear_wake_irq(&client->dev);
}

static void sm5714_typec_shutdown(struct i2c_client *client)
{
	struct sm5714_typec *sm = i2c_get_clientdata(client);

	disable_irq(client->irq);

	mutex_lock(&sm->lock);
	sm5714_typec_set_vbus(sm, false);
	mutex_unlock(&sm->lock);
}

static const struct of_device_id sm5714_typec_of_match[] = {
	{ .compatible = "siliconmitus,sm5714-typec" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5714_typec_of_match);

static const struct i2c_device_id sm5714_typec_id[] = {
	{ "sm5714-typec" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5714_typec_id);

static struct i2c_driver sm5714_typec_driver = {
	.driver = {
		.name = "sm5714-typec",
		.of_match_table = sm5714_typec_of_match,
	},
	.probe = sm5714_typec_probe,
	.remove = sm5714_typec_remove,
	.shutdown = sm5714_typec_shutdown,
	.id_table = sm5714_typec_id,
};
module_i2c_driver(sm5714_typec_driver);

MODULE_AUTHOR("Phapoom Saksri <hello@mindhas403.dev>");
MODULE_DESCRIPTION("Silicon Mitus SM5714 USB Type-C port driver");
MODULE_LICENSE("GPL");

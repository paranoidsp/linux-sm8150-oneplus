// SPDX-License-Identifier: GPL-2.0
/*
 * Focus motor of the IMX586 main camera on the OnePlus 7 family.
 *
 * The camera module comes from two makers, with one of two motor drivers on
 * the same bus: ON Semiconductor LC898217XC at 0x72, or Asahi Kasei AK7374 at
 * 0x0c. The phone doesn't say which one it has, so ask for both when the motor
 * first gets power.
 *
 * The registers come from the LC898217XC and AK7374 support that Sr-0w wrote
 * for the OnePlus 7T Pro.
 *
 * Copyright (C) 2026 Sr-0w <Sr-0w@users.noreply.github.com>
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

/*
 * Low is far, high is near; the chips take 0..1023. Measured on a OnePlus 7
 * with the LC898217XC: 2 m is sharpest at 280, a hand's width still gets
 * sharper at 780. The maker's table ends at 400, too early for anything near.
 * It starts at 0, and a OnePlus 7T Pro was once sharpest at 130.
 */
#define VCM_FOCUS_MIN		0
#define VCM_FOCUS_MAX		1000
#define VCM_FOCUS_DEFAULT	260
#define VCM_PARK_STEP		16
#define VCM_POWER_DELAY_US	10000
/* The LC898217XC needs far longer than 30 ms after power-on; the 7T Pro port waits this long. */
#define VCM_READY_RETRIES	80
#define VCM_READY_DELAY_US	5000

struct vcm_reg {
	u8 addr;
	u8 val;
};

struct vcm_chip {
	const char *name;
	u16 addr;
	u8 reg_status;		/* read to see whether the chip is there */
	bool wait_status_zero;
	u8 reg_position;
	u8 shift;
	const struct vcm_reg *init;
	unsigned int num_init;
};

static const struct vcm_reg ak7374_init[] = {
	{ 0x00, 0x3c },
	{ 0x01, 0x00 },
	{ 0x02, 0x00 },		/* standby -> active */
};

static const struct vcm_chip vcm_chips[] = {
	{
		.name = "LC898217XC",
		.addr = 0x72,
		.reg_status = 0xb3,
		.wait_status_zero = true,
		.reg_position = 0x84,
	}, {
		.name = "AK7374",
		.addr = 0x0c,
		.reg_status = 0x02,
		.reg_position = 0x00,
		.shift = 6,
		.init = ak7374_init,
		.num_init = ARRAY_SIZE(ak7374_init),
	},
};

static const char * const vcm_supply_names[] = { "vdd", "vio" };

struct oneplus_vcm {
	struct i2c_client *client;
	const struct vcm_chip *chip;	/* NULL until one has answered */
	bool powered;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_subdev sd;
	struct v4l2_ctrl *focus;
	struct regulator_bulk_data supplies[ARRAY_SIZE(vcm_supply_names)];
};

static inline struct oneplus_vcm *to_vcm(struct v4l2_subdev *sd)
{
	return container_of(sd, struct oneplus_vcm, sd);
}

static int vcm_read(struct oneplus_vcm *vcm, const struct vcm_chip *chip,
		    u8 reg, u8 *val)
{
	struct i2c_msg msgs[] = {
		{ .addr = chip->addr, .len = 1, .buf = &reg },
		{ .addr = chip->addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	int ret = i2c_transfer(vcm->client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int vcm_write(struct oneplus_vcm *vcm, u8 *buf, u16 len)
{
	struct i2c_msg msg = { .addr = vcm->chip->addr, .len = len, .buf = buf };
	int ret = i2c_transfer(vcm->client->adapter, &msg, 1);

	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

static int vcm_set_position(struct oneplus_vcm *vcm, u16 pos)
{
	u16 val = pos << vcm->chip->shift;
	u8 buf[] = { vcm->chip->reg_position, val >> 8, val & 0xff };

	return vcm_write(vcm, buf, sizeof(buf));
}

static int vcm_find_chip(struct oneplus_vcm *vcm)
{
	unsigned int i;
	u8 val;

	for (i = 0; i < ARRAY_SIZE(vcm_chips); i++) {
		if (vcm_read(vcm, &vcm_chips[i], vcm_chips[i].reg_status, &val))
			continue;
		vcm->chip = &vcm_chips[i];
		dev_info(&vcm->client->dev, "found %s\n", vcm->chip->name);
		return 0;
	}

	return -ENODEV;
}

static int vcm_start_chip(struct oneplus_vcm *vcm)
{
	const struct vcm_chip *chip = vcm->chip;
	unsigned int i;
	int ret = 0;
	u8 val = 0xff;

	if (chip->wait_status_zero) {
		for (i = 0; i < VCM_READY_RETRIES; i++) {
			ret = vcm_read(vcm, chip, chip->reg_status, &val);
			if (!ret && !val)
				break;
			usleep_range(VCM_READY_DELAY_US, VCM_READY_DELAY_US + 500);
		}
		if (i == VCM_READY_RETRIES) {
			dev_warn_ratelimited(&vcm->client->dev,
					     "still busy, status 0x%02x\n", val);
			return ret ? ret : -EBUSY;
		}
		dev_dbg(&vcm->client->dev, "ready after %u reads\n", i + 1);
	}

	for (i = 0; i < chip->num_init; i++) {
		u8 buf[] = { chip->init[i].addr, chip->init[i].val };

		ret = vcm_write(vcm, buf, sizeof(buf));
		if (ret)
			return ret;
		usleep_range(100, 150);
	}

	return vcm_set_position(vcm, vcm->focus->val);
}

/*
 * The sensor is linked to this device and can't start when this fails, so a
 * missing or broken motor only leaves the motor off.
 */
static int vcm_runtime_resume(struct device *dev)
{
	struct oneplus_vcm *vcm = to_vcm(dev_get_drvdata(dev));
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
	if (ret) {
		dev_warn_ratelimited(dev, "no power for the motor: %d\n", ret);
		return 0;
	}
	usleep_range(VCM_POWER_DELAY_US, VCM_POWER_DELAY_US + 500);

	if (!vcm->chip)
		ret = vcm_find_chip(vcm);
	if (!ret)
		ret = vcm_start_chip(vcm);
	if (ret) {
		dev_warn_ratelimited(dev, "the motor doesn't answer: %d\n", ret);
		regulator_bulk_disable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
		return 0;
	}

	vcm->powered = true;
	return 0;
}

static int vcm_runtime_suspend(struct device *dev)
{
	struct oneplus_vcm *vcm = to_vcm(dev_get_drvdata(dev));
	int pos;

	if (!vcm->powered)
		return 0;

	/* Let the lens down slowly, it clicks when it drops. */
	for (pos = round_down(vcm->focus->val, VCM_PARK_STEP); pos >= 0;
	     pos -= VCM_PARK_STEP) {
		if (vcm_set_position(vcm, pos))
			break;
		usleep_range(1000, 1100);
	}

	vcm->powered = false;
	regulator_bulk_disable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
	return 0;
}

static int vcm_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct oneplus_vcm *vcm = container_of(ctrl->handler,
					       struct oneplus_vcm, ctrls);
	struct device *dev = &vcm->client->dev;
	int ret = 0;

	/* Kept in the control, and set when the camera starts. */
	if (pm_runtime_get_if_in_use(dev) <= 0)
		return 0;

	if (vcm->powered)
		ret = vcm_set_position(vcm, ctrl->val);
	pm_runtime_put(dev);

	return ret;
}

static const struct v4l2_ctrl_ops vcm_ctrl_ops = {
	.s_ctrl = vcm_set_ctrl,
};

/*
 * libcamera keeps the lens open as long as it runs, so opening it must not
 * keep the motor on: the link from the sensor does that while it streams.
 * Say here once whether there is a motor at all.
 */
static int vcm_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct oneplus_vcm *vcm = to_vcm(sd);
	int ret;

	if (vcm->chip)
		return 0;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret)
		return ret;
	pm_runtime_put(sd->dev);

	return vcm->chip ? 0 : -ENODEV;
}

static const struct v4l2_subdev_internal_ops vcm_internal_ops = {
	.open = vcm_open,
};

static const struct v4l2_subdev_ops vcm_subdev_ops = { };

static int vcm_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct oneplus_vcm *vcm;
	unsigned int i;
	int ret;

	vcm = devm_kzalloc(dev, sizeof(*vcm), GFP_KERNEL);
	if (!vcm)
		return -ENOMEM;
	vcm->client = client;

	for (i = 0; i < ARRAY_SIZE(vcm_supply_names); i++)
		vcm->supplies[i].supply = vcm_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(vcm->supplies),
				      vcm->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	v4l2_i2c_subdev_init(&vcm->sd, client, &vcm_subdev_ops);
	vcm->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	vcm->sd.internal_ops = &vcm_internal_ops;
	vcm->sd.entity.function = MEDIA_ENT_F_LENS;

	v4l2_ctrl_handler_init(&vcm->ctrls, 1);
	vcm->focus = v4l2_ctrl_new_std(&vcm->ctrls, &vcm_ctrl_ops,
				       V4L2_CID_FOCUS_ABSOLUTE, VCM_FOCUS_MIN,
				       VCM_FOCUS_MAX, 1, VCM_FOCUS_DEFAULT);
	if (vcm->ctrls.error) {
		ret = vcm->ctrls.error;
		goto err_free_ctrls;
	}
	vcm->sd.ctrl_handler = &vcm->ctrls;

	ret = media_entity_pads_init(&vcm->sd.entity, 0, NULL);
	if (ret)
		goto err_free_ctrls;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&vcm->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&vcm->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&vcm->ctrls);
	return ret;
}

static void vcm_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct oneplus_vcm *vcm = to_vcm(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		vcm_runtime_suspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&vcm->ctrls);
}

static const struct of_device_id vcm_of_match[] = {
	{ .compatible = "oneplus,imx586-vcm" },
	{ }
};
MODULE_DEVICE_TABLE(of, vcm_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(vcm_pm_ops, vcm_runtime_suspend,
				 vcm_runtime_resume, NULL);

static struct i2c_driver vcm_i2c_driver = {
	.driver = {
		.name = "oneplus-imx586-vcm",
		.pm = pm_ptr(&vcm_pm_ops),
		.of_match_table = vcm_of_match,
	},
	.probe = vcm_probe,
	.remove = vcm_remove,
};
module_i2c_driver(vcm_i2c_driver);

MODULE_DESCRIPTION("Focus motor of the OnePlus 7 family's main camera");
MODULE_LICENSE("GPL");

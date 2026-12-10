// SPDX-License-Identifier: GPL-2.0-only
/*
 * MagnaChip MXM1120 Dual-Hall 3-Position Alert Slider driver (polled)
 *
 * Uses two MXM1120 10-bit Hall sensors on the same I2C bus:
 *   - Primary client at 0x0d ("up", DHALL_1)
 *   - Companion client at 0x0c ("down", DHALL_0)
 * Reports 3-position sound profile via ABS_SND_PROFILE (0=Silent, 1=Vibrate, 2=Ring).
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#ifndef ABS_SND_PROFILE
#define ABS_SND_PROFILE		0x22
#endif
#ifndef SND_PROFILE_SILENT
#define SND_PROFILE_SILENT	0x00
#define SND_PROFILE_VIBRATE	0x01
#define SND_PROFILE_RING	0x02
#endif

#define MXM1120_DOWN_ADDR	0x0c

#define MXM1120_REG_INTSRS	0x01
#define MXM1120_REG_SRST	0x07
#define MXM1120_REG_OPF		0x08
#define MXM1120_REG_DID		0x09
#define MXM1120_REG_ST1		0x10

#define MXM1120_DID_VAL		0x9c
/* IRQ disabled, polling mode, 10-bit 0.068 mT/LSB */
#define MXM1120_INTSRS_POLL	0x00
/* 10 Hz continuous mode (low power) */
#define MXM1120_OPF_10HZ	0x11

#define MXM1120_DELTA_THRESH	30
#define MXM1120_POLL_MS		250
#define MXM1120_POLL_MIN_MS	100
#define MXM1120_POLL_MAX_MS	1000

struct mxm1120_slider {
	struct device *dev;
	struct i2c_client *up;
	struct i2c_client *down;
	struct input_dev *input;
	int last_pos;
};

static void mxm1120_regulator_disable(void *data)
{
	regulator_disable(data);
}

static int mxm1120_init_sensor(struct i2c_client *client)
{
	int ret, did;

	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_SRST, 0x01);
	if (ret < 0)
		return ret;

	msleep(20);

	did = i2c_smbus_read_byte_data(client, MXM1120_REG_DID);
	if (did < 0)
		return did;
	if (did != MXM1120_DID_VAL) {
		dev_err(&client->dev, "unexpected MXM1120 DID 0x%02x (expected 0x%02x)\n",
			did, MXM1120_DID_VAL);
		return -ENODEV;
	}

	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_INTSRS, MXM1120_INTSRS_POLL);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_OPF, MXM1120_OPF_10HZ);
	if (ret < 0)
		return ret;

	msleep(20);
	return 0;
}

static int mxm1120_read_hall(struct i2c_client *client, s16 *out)
{
	u8 buf[3];
	s16 val;
	int ret;

	ret = i2c_smbus_read_i2c_block_data(client, MXM1120_REG_ST1, sizeof(buf), buf);
	if (ret < 0)
		return ret;
	if (ret != sizeof(buf))
		return -EIO;

	val = (((buf[2] & 0x40) >> 6) << 8) | buf[1];
	if (buf[2] & 0x80)
		val -= 0x200;

	*out = val;
	return 0;
}

static int mxm1120_update_state(struct mxm1120_slider *slider)
{
	s16 up = 0, dn = 0, delta;
	int pos, ret;

	ret = mxm1120_read_hall(slider->up, &up);
	if (ret < 0) {
		dev_err_ratelimited(slider->dev, "failed to read up sensor: %d\n", ret);
		return ret;
	}

	ret = mxm1120_read_hall(slider->down, &dn);
	if (ret < 0) {
		dev_err_ratelimited(slider->dev, "failed to read down sensor: %d\n", ret);
		return ret;
	}

	delta = (up < 0 || dn < 0) ? ((-up) - (-dn)) : (up - dn);
	if (delta > MXM1120_DELTA_THRESH)
		pos = SND_PROFILE_SILENT;
	else if (delta < -MXM1120_DELTA_THRESH)
		pos = SND_PROFILE_RING;
	else
		pos = SND_PROFILE_VIBRATE;

	if (pos != slider->last_pos) {
		dev_info(slider->dev, "position=%d (up=%d down=%d delta=%d)\n",
			 pos, up, dn, delta);
		slider->last_pos = pos;
		input_report_abs(slider->input, ABS_SND_PROFILE, pos);
		input_sync(slider->input);
	}

	return 0;
}

static void mxm1120_poll(struct input_dev *input)
{
	struct mxm1120_slider *slider = input_get_drvdata(input);

	mxm1120_update_state(slider);
}

static int mxm1120_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct mxm1120_slider *slider;
	struct regulator *vdd;
	int ret;

	slider = devm_kzalloc(dev, sizeof(*slider), GFP_KERNEL);
	if (!slider)
		return -ENOMEM;

	slider->dev = dev;
	slider->up = client;
	slider->last_pos = -1;

	vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(vdd)) {
		if (PTR_ERR(vdd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(vdd),
					     "failed to get vdd supply\n");
		vdd = NULL;
	}

	if (vdd) {
		ret = regulator_enable(vdd);
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable vdd\n");
		ret = devm_add_action_or_reset(dev, mxm1120_regulator_disable, vdd);
		if (ret)
			return ret;
		msleep(20);
	}

	slider->down = devm_i2c_new_dummy_device(dev, client->adapter, MXM1120_DOWN_ADDR);
	if (IS_ERR(slider->down))
		return dev_err_probe(dev, PTR_ERR(slider->down),
				     "failed to register companion sensor at 0x%02x\n",
				     MXM1120_DOWN_ADDR);

	ret = mxm1120_init_sensor(slider->up);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init up sensor (0x%02x)\n",
				     slider->up->addr);

	ret = mxm1120_init_sensor(slider->down);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init down sensor (0x%02x)\n",
				     slider->down->addr);

	slider->input = devm_input_allocate_device(dev);
	if (!slider->input)
		return -ENOMEM;

	slider->input->name = "Alert slider";
	slider->input->id.bustype = BUS_I2C;
	input_set_drvdata(slider->input, slider);
	input_set_abs_params(slider->input, ABS_SND_PROFILE,
			     SND_PROFILE_SILENT, SND_PROFILE_RING, 0, 0);

	ret = input_setup_polling(slider->input, mxm1120_poll);
	if (ret)
		return dev_err_probe(dev, ret, "failed to setup input polling\n");

	input_set_poll_interval(slider->input, MXM1120_POLL_MS);
	input_set_min_poll_interval(slider->input, MXM1120_POLL_MIN_MS);
	input_set_max_poll_interval(slider->input, MXM1120_POLL_MAX_MS);

	ret = mxm1120_update_state(slider);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read initial slider state\n");

	ret = input_register_device(slider->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	i2c_set_clientdata(client, slider);
	dev_info(dev, "MXM1120 dual-Hall alert slider ready (polled %dms)\n",
		 MXM1120_POLL_MS);

	return 0;
}

static const struct of_device_id mxm1120_of_match[] = {
	{ .compatible = "magnachip,mxm1120-alert-slider" },
	{ }
};
MODULE_DEVICE_TABLE(of, mxm1120_of_match);

static const struct i2c_device_id mxm1120_id_table[] = {
	{ "mxm1120-alert-slider" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mxm1120_id_table);

static struct i2c_driver mxm1120_driver = {
	.driver = {
		.name = "mxm1120-alert-slider",
		.of_match_table = mxm1120_of_match,
	},
	.probe = mxm1120_probe,
	.id_table = mxm1120_id_table,
};
module_i2c_driver(mxm1120_driver);

MODULE_DESCRIPTION("MagnaChip MXM1120 Dual-Hall 3-Position Alert Slider driver");
MODULE_LICENSE("GPL");

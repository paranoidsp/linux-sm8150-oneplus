// SPDX-License-Identifier: GPL-2.0-only
/*
 * MagnaChip MXM1120 Dual-Hall 3-Position Alert Slider driver
 *
 * Uses two MXM1120 10-bit Hall sensors on the same I2C bus:
 *   - Primary client at 0x0d ("up", DHALL_1)
 *   - Companion client at 0x0c ("down", DHALL_0)
 * Reports 3-position sound profile via ABS_SND_PROFILE (0=Silent, 1=Vibrate, 2=Ring).
 *
 * When both "up" and "down" interrupts are described in DT, the driver uses
 * MXM1120 out-of-window threshold interrupts with zero periodic polling.
 * Otherwise it falls back to input polling.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_irq.h>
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

#define MXM1120_REG_PERSINT	0x00
#define MXM1120_REG_INTSRS	0x01
#define MXM1120_REG_LTHL	0x02
#define MXM1120_REG_LTHH	0x03
#define MXM1120_REG_HTHL	0x04
#define MXM1120_REG_HTHH	0x05
#define MXM1120_REG_SRST	0x07
#define MXM1120_REG_OPF		0x08
#define MXM1120_REG_DID		0x09
#define MXM1120_REG_ST1		0x10

#define MXM1120_DID_VAL		0x9c
/* PERSINT [7:4] = persistence count, [0] = INTCLR */
#define MXM1120_PERSINT_COUNT_2	0x20
#define MXM1120_PERSINT_INTCLR	BIT(0)
/* INTSRS [7] = INTON, [4] = INT_TYP (0=outside window), [2:0] = SRS */
#define MXM1120_INTSRS_IRQ_EN	BIT(7)
#define MXM1120_INTSRS_SRS_0068	0x00
/* 10 Hz continuous mode, 10-bit resolution (low power) */
#define MXM1120_OPF_10HZ	0x11

#define MXM1120_HALL_MIN	(-512)
#define MXM1120_HALL_MAX	511
#define MXM1120_HALL_WINDOW	22
#define MXM1120_HALL_FAR_LIMIT	500
#define MXM1120_MAX_IRQ_ERRORS	5

#define MXM1120_DELTA_THRESH	30
#define MXM1120_POLL_MS		250
#define MXM1120_POLL_MIN_MS	100
#define MXM1120_POLL_MAX_MS	1000

struct mxm1120_slider {
	struct device *dev;
	struct i2c_client *up;
	struct i2c_client *down;
	struct input_dev *input;
	struct mutex lock; /* serialize sensor reads, state, and window updates */
	int last_pos;
	int irq_up;
	int irq_down;
	int irq_errors;
	bool irq_mode;
	bool irq_disabled;
};

static void mxm1120_regulator_disable(void *data)
{
	regulator_disable(data);
}

static u8 mxm1120_threshold_msb(int value)
{
	/* Bits 9:8 of the signed 10-bit sample occupy bits 7:6. */
	return (value & GENMASK(9, 8)) >> 2;
}

static int mxm1120_set_window(struct i2c_client *client, int low, int high)
{
	int ret;

	low = clamp(low, MXM1120_HALL_MIN, MXM1120_HALL_MAX - 1);
	high = clamp(high, low + 1, MXM1120_HALL_MAX);

	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_HTHH,
					mxm1120_threshold_msb(high));
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_HTHL, high & 0xff);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_LTHH,
					mxm1120_threshold_msb(low));
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_LTHL, low & 0xff);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_INTSRS,
					MXM1120_INTSRS_IRQ_EN |
					MXM1120_INTSRS_SRS_0068);
	if (ret < 0)
		return ret;

	/* Persistence 2 samples (~200 ms at 10 Hz) and clear latched IRQ. */
	return i2c_smbus_write_byte_data(client, MXM1120_REG_PERSINT,
					 MXM1120_PERSINT_COUNT_2 |
					 MXM1120_PERSINT_INTCLR);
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

	/* Start with IRQs masked and any stale latch cleared. */
	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_INTSRS,
					MXM1120_INTSRS_SRS_0068);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_write_byte_data(client, MXM1120_REG_PERSINT,
					MXM1120_PERSINT_INTCLR);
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

static int mxm1120_update_state_locked(struct mxm1120_slider *slider)
{
	s16 up = 0, dn = 0, delta;
	int pos, ret, err = 0;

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

	if (slider->irq_mode) {
		int up_low = pos == SND_PROFILE_RING ? -MXM1120_HALL_FAR_LIMIT
						     : up - MXM1120_HALL_WINDOW;
		int up_high = pos == SND_PROFILE_RING ? MXM1120_HALL_FAR_LIMIT
						      : up + MXM1120_HALL_WINDOW;
		int dn_low = pos == SND_PROFILE_SILENT ? -MXM1120_HALL_FAR_LIMIT
						       : dn - MXM1120_HALL_WINDOW;
		int dn_high = pos == SND_PROFILE_SILENT ? MXM1120_HALL_FAR_LIMIT
							: dn + MXM1120_HALL_WINDOW;

		ret = mxm1120_set_window(slider->up, up_low, up_high);
		err = mxm1120_set_window(slider->down, dn_low, dn_high);
		if (ret || err) {
			dev_err_ratelimited(slider->dev,
					    "failed to arm IRQ window (up=%d down=%d)\n",
					    ret, err);
			return ret ?: err;
		}
	}

	return 0;
}

static int mxm1120_update_state(struct mxm1120_slider *slider)
{
	int ret;

	mutex_lock(&slider->lock);
	ret = mxm1120_update_state_locked(slider);
	mutex_unlock(&slider->lock);

	return ret;
}

static irqreturn_t mxm1120_irq_thread(int irq, void *dev_id)
{
	struct mxm1120_slider *slider = dev_id;
	int ret;

	mutex_lock(&slider->lock);
	ret = mxm1120_update_state_locked(slider);
	if (ret) {
		slider->irq_errors++;
		if (!slider->irq_disabled &&
		    slider->irq_errors >= MXM1120_MAX_IRQ_ERRORS) {
			disable_irq_nosync(slider->irq_up);
			disable_irq_nosync(slider->irq_down);
			slider->irq_disabled = true;
			dev_err(slider->dev,
				"disabling alert slider IRQs after %d consecutive errors\n",
				slider->irq_errors);
		}
	} else {
		slider->irq_errors = 0;
	}
	mutex_unlock(&slider->lock);

	return IRQ_HANDLED;
}

static void mxm1120_poll(struct input_dev *input)
{
	struct mxm1120_slider *slider = input_get_drvdata(input);

	mxm1120_update_state(slider);
}

static int mxm1120_get_irqs(struct device *dev, struct mxm1120_slider *slider)
{
	int irq_up, irq_down;

	irq_up = of_irq_get_byname(dev->of_node, "up");
	if (irq_up == -EPROBE_DEFER)
		return irq_up;
	irq_down = of_irq_get_byname(dev->of_node, "down");
	if (irq_down == -EPROBE_DEFER)
		return irq_down;

	if (irq_up > 0 && irq_down > 0) {
		slider->irq_up = irq_up;
		slider->irq_down = irq_down;
		slider->irq_mode = true;
	}

	return 0;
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

	ret = devm_mutex_init(dev, &slider->lock);
	if (ret)
		return ret;

	ret = mxm1120_get_irqs(dev, slider);
	if (ret)
		return ret;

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

	if (!slider->irq_mode) {
		ret = input_setup_polling(slider->input, mxm1120_poll);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to setup input polling\n");

		input_set_poll_interval(slider->input, MXM1120_POLL_MS);
		input_set_min_poll_interval(slider->input, MXM1120_POLL_MIN_MS);
		input_set_max_poll_interval(slider->input, MXM1120_POLL_MAX_MS);
	}

	/* Read initial position and, in IRQ mode, arm windows before requesting IRQs. */
	ret = mxm1120_update_state(slider);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read initial slider state\n");

	ret = input_register_device(slider->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	if (slider->irq_mode) {
		ret = devm_request_threaded_irq(dev, slider->irq_up, NULL,
						mxm1120_irq_thread,
						IRQF_ONESHOT,
						"mxm1120-up", slider);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request up IRQ %d\n",
					     slider->irq_up);

		ret = devm_request_threaded_irq(dev, slider->irq_down, NULL,
						mxm1120_irq_thread,
						IRQF_ONESHOT,
						"mxm1120-down", slider);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request down IRQ %d\n",
					     slider->irq_down);
	}

	i2c_set_clientdata(client, slider);
	if (slider->irq_mode)
		dev_info(dev, "MXM1120 dual-Hall alert slider ready (IRQ %d/%d)\n",
			 slider->irq_up, slider->irq_down);
	else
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

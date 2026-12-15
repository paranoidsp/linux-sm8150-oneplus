// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM8150B SPMI LRA Haptics driver
 *
 * Minimal force-feedback (ff-memless) driver for PM8150B haptics peripheral
 * (USID 3, base 0xc000), configured for direct VMAX playback of a fixed-rate
 * 150 Hz LRA actuator.
 */

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

/* PM8150B haptics register offsets from peripheral base (0xc000) */
#define HAP_STATUS1_REG			0x0a
#define HAP_SC_DET_BIT			BIT(3)

#define HAP_EN_CTL1_REG			0x46
#define HAP_EN_BIT			BIT(7)

#define HAP_EN_CTL2_REG			0x48
#define HAP_BRAKE_EN_BIT		BIT(0)

#define HAP_EN_CTL3_REG			0x4a
#define HAP_EN_CTL3_INIT		0xfd

#define HAP_AUTO_RES_CTRL_REG		0x4b
#define HAP_AUTO_RES_EN_BIT		BIT(7)
#define HAP_AUTO_RES_CTRL_INIT		0x6c

#define HAP_CFG1_REG			0x4c
#define HAP_CFG1_LRA			0x00

#define HAP_CFG2_REG			0x4d
#define HAP_CFG2_SINE			0x00

#define HAP_SEL_REG			0x4e
#define HAP_SEL_DIRECT			0x00

#define HAP_AUTO_RES_CFG_REG		0x4f
#define HAP_AUTO_RES_CFG_MASK		0x8f
#define HAP_AUTO_RES_CFG_VAL		0x8a

#define HAP_VMAX_CFG_REG		0x51
#define HAP_VMAX_SHIFT			1
#define HAP_VMAX_MASK			GENMASK(5, 1)
#define HAP_VMAX_STEP_MV		116
/* Default when the DT has no qcom,vmax-mv; a DT value may go up to HAP_VMAX_ABS_MAX_MV. */
#define HAP_VMAX_MAX_MV			2820
#define HAP_VMAX_ABS_MAX_MV		3596

#define HAP_ILIM_CFG_REG		0x52
#define HAP_ILIM_1000MA			0x02

#define HAP_SC_DEB_CFG_REG		0x53
#define HAP_SC_DEB_INIT			0x03

#define HAP_RATE_CFG1_REG		0x54
#define HAP_RATE_CFG2_REG		0x55
#define HAP_RATE_DEFAULT_US		6667

#define HAP_SC_CLR_REG			0x59
#define HAP_SC_CLR_BIT			BIT(0)

#define HAP_ZX_CFG_REG			0x5a
#define HAP_ZX_CFG_INIT			0x03

#define HAP_BRAKE_REG			0x5c
#define HAP_BRAKE_LEN			4

#define HAP_PLAY_REG			0x70
#define HAP_PLAY_BIT			BIT(7)

static bool auto_res = true;
module_param(auto_res, bool, 0644);
MODULE_PARM_DESC(auto_res, "Enable PM8150B LRA auto-resonance tracking (default: true)");

static unsigned int vmax_mv;
module_param(vmax_mv, uint, 0644);
MODULE_PARM_DESC(vmax_mv, "Override max VMAX in mV (0 = use DT default, max 3596)");

static unsigned int play_rate_us;
module_param(play_rate_us, uint, 0644);
MODULE_PARM_DESC(play_rate_us, "Override LRA play period in us (0 = use DT default)");

struct spmi_haptics {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct regulator *vdd;
	struct work_struct work;
	struct mutex play_lock;
	atomic_t magnitude;
	u32 base;
	u32 max_vmax_mv;
	u32 play_rate_us;
	u8 brake_pattern[HAP_BRAKE_LEN];
	bool vdd_enabled;
	bool active;
};

static int spmi_haptics_write(struct spmi_haptics *haptics, u16 offset, u8 val)
{
	return regmap_write(haptics->regmap, haptics->base + offset, val);
}

static int spmi_haptics_update_bits(struct spmi_haptics *haptics, u16 offset,
				    u8 mask, u8 val)
{
	return regmap_update_bits(haptics->regmap, haptics->base + offset,
				  mask, val);
}

static void spmi_haptics_stop_locked(struct spmi_haptics *haptics)
{
	int ret;

	if (haptics->active) {
		ret = spmi_haptics_write(haptics, HAP_PLAY_REG, 0x00);
		if (ret)
			dev_err(haptics->dev, "failed to clear PLAY: %d\n", ret);

		ret = spmi_haptics_write(haptics, HAP_EN_CTL1_REG, 0x00);
		if (ret)
			dev_err(haptics->dev, "failed to clear EN_CTL1: %d\n", ret);

		haptics->active = false;
	}

	if (haptics->vdd && haptics->vdd_enabled) {
		ret = regulator_disable(haptics->vdd);
		if (ret)
			dev_err(haptics->dev, "failed to disable vdd: %d\n", ret);
		else
			haptics->vdd_enabled = false;
	}
}

static int spmi_haptics_start_locked(struct spmi_haptics *haptics, u32 magnitude)
{
	unsigned int status = 0;
	u32 max_mv, mv, vmax_val, rate_us, rate_code;
	u8 auto_res_ctrl;
	int ret;

	if (haptics->vdd && !haptics->vdd_enabled) {
		ret = regulator_enable(haptics->vdd);
		if (ret) {
			dev_err(haptics->dev, "failed to enable vdd: %d\n", ret);
			return ret;
		}
		haptics->vdd_enabled = true;
	}

	/* Clear latched short-circuit detection if present */
	ret = regmap_read(haptics->regmap, haptics->base + HAP_STATUS1_REG, &status);
	if (!ret && (status & HAP_SC_DET_BIT)) {
		dev_warn(haptics->dev, "short-circuit detected, clearing\n");
		spmi_haptics_write(haptics, HAP_SC_CLR_REG, HAP_SC_CLR_BIT);
	}

	auto_res_ctrl = HAP_AUTO_RES_CTRL_INIT | (auto_res ? HAP_AUTO_RES_EN_BIT : 0);
	ret = spmi_haptics_write(haptics, HAP_AUTO_RES_CTRL_REG, auto_res_ctrl);
	if (ret)
		goto err_stop;

	rate_us = (play_rate_us >= 5) ? play_rate_us : haptics->play_rate_us;
	rate_code = rate_us / 5;
	ret = spmi_haptics_write(haptics, HAP_RATE_CFG1_REG, rate_code & 0xff);
	if (ret)
		goto err_stop;

	ret = spmi_haptics_write(haptics, HAP_RATE_CFG2_REG, (rate_code >> 8) & 0x0f);
	if (ret)
		goto err_stop;

	max_mv = vmax_mv ? clamp_t(u32, vmax_mv, HAP_VMAX_STEP_MV, HAP_VMAX_ABS_MAX_MV)
			 : haptics->max_vmax_mv;
	mv = div_u64((u64)max_mv * magnitude, 0xffff);
	mv = clamp_t(u32, mv, HAP_VMAX_STEP_MV, max_mv);
	vmax_val = ((mv / HAP_VMAX_STEP_MV) << HAP_VMAX_SHIFT) & HAP_VMAX_MASK;

	ret = spmi_haptics_update_bits(haptics, HAP_VMAX_CFG_REG,
				       HAP_VMAX_MASK, vmax_val);
	if (ret)
		goto err_stop;

	ret = spmi_haptics_write(haptics, HAP_EN_CTL1_REG, HAP_EN_BIT);
	if (ret)
		goto err_stop;

	ret = spmi_haptics_write(haptics, HAP_PLAY_REG, HAP_PLAY_BIT);
	if (ret)
		goto err_stop;

	haptics->active = true;
	return 0;

err_stop:
	dev_err(haptics->dev, "failed to start haptics: %d\n", ret);
	haptics->active = true;
	spmi_haptics_stop_locked(haptics);
	return ret;
}

static void spmi_haptics_work(struct work_struct *work)
{
	struct spmi_haptics *haptics = container_of(work, struct spmi_haptics, work);
	u32 magnitude = atomic_read(&haptics->magnitude);

	mutex_lock(&haptics->play_lock);
	if (magnitude)
		spmi_haptics_start_locked(haptics, magnitude);
	else
		spmi_haptics_stop_locked(haptics);
	mutex_unlock(&haptics->play_lock);
}

static int spmi_haptics_play_effect(struct input_dev *dev, void *data,
				    struct ff_effect *effect)
{
	struct spmi_haptics *haptics = input_get_drvdata(dev);
	u32 magnitude;

	magnitude = effect->u.rumble.strong_magnitude;
	if (!magnitude)
		magnitude = effect->u.rumble.weak_magnitude;

	atomic_set(&haptics->magnitude, magnitude);
	schedule_work(&haptics->work);

	return 0;
}

static void spmi_haptics_close(struct input_dev *dev)
{
	struct spmi_haptics *haptics = input_get_drvdata(dev);

	atomic_set(&haptics->magnitude, 0);
	cancel_work_sync(&haptics->work);

	mutex_lock(&haptics->play_lock);
	spmi_haptics_stop_locked(haptics);
	mutex_unlock(&haptics->play_lock);
}

static int spmi_haptics_hw_init(struct spmi_haptics *haptics)
{
	u32 rate_code = haptics->play_rate_us / 5;
	u8 vmax_val, brake_val = 0;
	int i, ret;

	ret = spmi_haptics_write(haptics, HAP_PLAY_REG, 0x00);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_EN_CTL1_REG, 0x00);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_CFG1_REG, HAP_CFG1_LRA);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_CFG2_REG, HAP_CFG2_SINE);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_SEL_REG, HAP_SEL_DIRECT);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_AUTO_RES_CTRL_REG,
				 HAP_AUTO_RES_CTRL_INIT |
				 (auto_res ? HAP_AUTO_RES_EN_BIT : 0));
	if (ret)
		return ret;

	ret = spmi_haptics_update_bits(haptics, HAP_AUTO_RES_CFG_REG,
				       HAP_AUTO_RES_CFG_MASK,
				       HAP_AUTO_RES_CFG_VAL);
	if (ret)
		return ret;

	vmax_val = ((haptics->max_vmax_mv / HAP_VMAX_STEP_MV) << HAP_VMAX_SHIFT) &
		   HAP_VMAX_MASK;
	ret = spmi_haptics_update_bits(haptics, HAP_VMAX_CFG_REG,
				       HAP_VMAX_MASK, vmax_val);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_ILIM_CFG_REG, HAP_ILIM_1000MA);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_SC_DEB_CFG_REG, HAP_SC_DEB_INIT);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_RATE_CFG1_REG, rate_code & 0xff);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_RATE_CFG2_REG, (rate_code >> 8) & 0x0f);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_ZX_CFG_REG, HAP_ZX_CFG_INIT);
	if (ret)
		return ret;

	/* REG_HAP_BRAKE (0x5c) packs four 2-bit brake steps into a single byte. */
	for (i = 0; i < HAP_BRAKE_LEN; i++)
		brake_val |= (haptics->brake_pattern[i] & 0x03) << (i * 2);
	ret = spmi_haptics_write(haptics, HAP_BRAKE_REG, brake_val);
	if (ret)
		return ret;

	ret = spmi_haptics_write(haptics, HAP_EN_CTL2_REG, HAP_BRAKE_EN_BIT);
	if (ret)
		return ret;

	return spmi_haptics_write(haptics, HAP_EN_CTL3_REG, HAP_EN_CTL3_INIT);
}

static int spmi_haptics_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spmi_haptics *haptics;
	u32 val;
	int ret;

	haptics = devm_kzalloc(dev, sizeof(*haptics), GFP_KERNEL);
	if (!haptics)
		return -ENOMEM;

	haptics->dev = dev;
	mutex_init(&haptics->play_lock);
	INIT_WORK(&haptics->work, spmi_haptics_work);
	atomic_set(&haptics->magnitude, 0);

	haptics->regmap = dev_get_regmap(dev->parent, NULL);
	if (!haptics->regmap)
		return dev_err_probe(dev, -ENODEV, "failed to get parent regmap\n");

	ret = of_property_read_u32(dev->of_node, "reg", &haptics->base);
	if (ret)
		return dev_err_probe(dev, ret, "missing reg property\n");

	haptics->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(haptics->vdd)) {
		if (PTR_ERR(haptics->vdd) == -ENODEV)
			haptics->vdd = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(haptics->vdd),
					     "failed to get vdd supply\n");
	}

	haptics->max_vmax_mv = HAP_VMAX_MAX_MV;
	if (!of_property_read_u32(dev->of_node, "qcom,vmax-mv", &val))
		haptics->max_vmax_mv = clamp_t(u32, val, HAP_VMAX_STEP_MV,
					       HAP_VMAX_ABS_MAX_MV);

	haptics->play_rate_us = HAP_RATE_DEFAULT_US;
	if (!of_property_read_u32(dev->of_node, "qcom,wave-play-rate-us", &val) && val >= 5)
		haptics->play_rate_us = val;

	memset(haptics->brake_pattern, 0x03, HAP_BRAKE_LEN);
	of_property_read_u8_array(dev->of_node, "qcom,brake-pattern",
				  haptics->brake_pattern, HAP_BRAKE_LEN);

	ret = spmi_haptics_hw_init(haptics);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize haptics hw\n");

	haptics->input = devm_input_allocate_device(dev);
	if (!haptics->input)
		return -ENOMEM;

	haptics->input->name = "spmi_haptics";
	haptics->input->phys = "spmi_haptics/input0";
	haptics->input->close = spmi_haptics_close;
	input_set_drvdata(haptics->input, haptics);
	input_set_capability(haptics->input, EV_FF, FF_RUMBLE);

	ret = input_ff_create_memless(haptics->input, NULL,
				      spmi_haptics_play_effect);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create memless ff\n");

	ret = input_register_device(haptics->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	platform_set_drvdata(pdev, haptics);
	dev_info(dev, "PM8150B SPMI haptics ready (vmax=%umV, rate=%uus)\n",
		 haptics->max_vmax_mv, haptics->play_rate_us);

	return 0;
}

static void spmi_haptics_remove(struct platform_device *pdev)
{
	struct spmi_haptics *haptics = platform_get_drvdata(pdev);

	atomic_set(&haptics->magnitude, 0);
	cancel_work_sync(&haptics->work);

	mutex_lock(&haptics->play_lock);
	spmi_haptics_stop_locked(haptics);
	mutex_unlock(&haptics->play_lock);
}

static int spmi_haptics_suspend(struct device *dev)
{
	struct spmi_haptics *haptics = dev_get_drvdata(dev);

	atomic_set(&haptics->magnitude, 0);
	cancel_work_sync(&haptics->work);

	mutex_lock(&haptics->play_lock);
	spmi_haptics_stop_locked(haptics);
	mutex_unlock(&haptics->play_lock);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(spmi_haptics_pm_ops, spmi_haptics_suspend, NULL);

static const struct of_device_id spmi_haptics_match_table[] = {
	{ .compatible = "qcom,pm8150b-haptics" },
	{ }
};
MODULE_DEVICE_TABLE(of, spmi_haptics_match_table);

static struct platform_driver spmi_haptics_driver = {
	.driver = {
		.name = "qcom-spmi-haptics",
		.of_match_table = spmi_haptics_match_table,
		.pm = pm_sleep_ptr(&spmi_haptics_pm_ops),
	},
	.probe = spmi_haptics_probe,
	.remove = spmi_haptics_remove,
};
module_platform_driver(spmi_haptics_driver);

MODULE_DESCRIPTION("Qualcomm PM8150B SPMI LRA Haptics driver");
MODULE_LICENSE("GPL");

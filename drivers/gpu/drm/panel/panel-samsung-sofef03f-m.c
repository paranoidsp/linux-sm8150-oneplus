// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung SOFEF03F-M command-mode AMOLED, OnePlus 7T, 60 Hz.
 *
 * Initialization and power sequence based on OnePlusOSS Android R commit
 * 5c3a4299de5522b86304ae2daaeb1eedd63c6c24,
 * dsi-panel-samsung_sofef03f_m_fhd_dsc_cmd.dtsi (timing@0) and dsi_panel.c.
 * The original panel driver skeleton was generated with lmdpdg (28c4df25).
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <video/mipi_display.h>

struct sofef03f_m {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator *vddio;
	struct gpio_desc *poc_gpio;
	struct gpio_desc *vddd_gpio;
	struct gpio_desc *reset_gpio;
};

static void sofef03f_m_write(struct mipi_dsi_multi_context *ctx, u8 type,
			   const u8 *data, size_t len)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	const struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = type,
		.flags = MIPI_DSI_MSG_USE_LPM,
		.tx_buf = data,
		.tx_len = len,
	};
	ssize_t ret;

	if (ctx->accum_err)
		return;

	/* Preserve the panel's long DCS packets even with a two-byte payload. */
	ret = dsi->host->ops->transfer(dsi->host, &msg);
	if (ret < 0) {
		dev_err(&dsi->dev, "DCS command %#02x failed: %zd\n", data[0], ret);
		ctx->accum_err = ret;
	}
}

#define sofef03f_m_write_seq(ctx, type, ...)					\
	do {									\
		static const u8 data[] = { __VA_ARGS__ };				\
		sofef03f_m_write(ctx, type, data, ARRAY_SIZE(data));		\
	} while (0)

static int sofef03f_m_on(struct sofef03f_m *ctx)
{
	struct mipi_dsi_multi_context tx = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;
	u8 pps_cmd[1 + sizeof(pps)] = { 0x9e };

	/*
	 * The MSM host has filled this config from the selected mode.
	 * Send it once via the panel's vendor DCS command before sleep-out.
	 */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	memcpy(pps_cmd + 1, &pps, sizeof(pps));

	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0x9d, 0x01);
	sofef03f_m_write(&tx, MIPI_DSI_DCS_LONG_WRITE, pps_cmd, sizeof(pps_cmd));
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_SHORT_WRITE, 0x11);
	mipi_dsi_msleep(&tx, 10);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0x35, 0x00);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0xa5, 0xa5);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0x2a, 0x00, 0x00, 0x04, 0x37);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0x2b, 0x00, 0x00, 0x09, 0x5f);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb0, 0x05);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb7, 0x13);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0xa5, 0xa5);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb0, 0x01);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb7, 0x53);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0xa5, 0xa5);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb0, 0x06);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb7, 0x01);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0xa5, 0xa5);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xdf, 0x83);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0xa5, 0xa5);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb0, 0x0a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xd5, 0x05);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0xa5, 0xa5);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb0, 0x02);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xec, 0x00, 0xc2, 0xc2, 0x42);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb0, 0x0d);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xec, 0x19);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0xa5, 0xa5);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xfc, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xb0, 0x01);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xe4, 0xa6, 0xc3, 0x42);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE,
			     0xe9, 0x11, 0x75, 0xa6, 0xc3, 0x42, 0x96, 0x2f,
			     0x58, 0x96, 0x2f, 0x58, 0x00, 0x32, 0x32);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xfc, 0xa5, 0xa5);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0x53, 0x20);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0x5a, 0x5a);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0x60, 0x00);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_LONG_WRITE, 0xf0, 0xa5, 0xa5);
	mipi_dsi_msleep(&tx, 60);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_SHORT_WRITE, 0x29);
	return tx.accum_err;
}

static int sofef03f_m_off(struct sofef03f_m *ctx)
{
	struct mipi_dsi_multi_context tx = { .dsi = ctx->dsi };

	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_SHORT_WRITE, 0x28, 0x00);
	mipi_dsi_msleep(&tx, 20);
	sofef03f_m_write_seq(&tx, MIPI_DSI_DCS_SHORT_WRITE, 0x10, 0x00);
	mipi_dsi_msleep(&tx, 100);
	return tx.accum_err;
}

static int sofef03f_m_prepare(struct drm_panel *panel)
{
	struct sofef03f_m *ctx = container_of(panel, struct sofef03f_m, panel);
	int ret;

	ret = regulator_enable(ctx->vddio);
	if (ret)
		return ret;

	msleep(20);
	ret = gpiod_direction_output(ctx->poc_gpio, 1);
	if (ret)
		goto disable_vddio;

	ret = gpiod_direction_output(ctx->vddd_gpio, 1);
	if (ret)
		goto disable_poc;

	ret = gpiod_direction_output(ctx->reset_gpio, 0);
	if (ret)
		goto disable_vddd;

	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);

	ret = sofef03f_m_on(ctx);
	if (!ret)
		return 0;

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(10);
disable_vddd:
	gpiod_set_value_cansleep(ctx->vddd_gpio, 0);
disable_poc:
	gpiod_set_value_cansleep(ctx->poc_gpio, 0);
disable_vddio:
	regulator_disable(ctx->vddio);
	return ret;
}

static int sofef03f_m_unprepare(struct drm_panel *panel)
{
	struct sofef03f_m *ctx = container_of(panel, struct sofef03f_m, panel);

	sofef03f_m_off(ctx);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(ctx->vddd_gpio, 0);
	gpiod_set_value_cansleep(ctx->poc_gpio, 0);
	regulator_disable(ctx->vddio);

	return 0;
}

static const struct drm_display_mode sofef03f_m_mode = {
	.clock = 1180 * 3620 * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 52,
	.hsync_end = 1080 + 52 + 24,
	.htotal = 1180,
	.vdisplay = 2400,
	.vsync_start = 2400 + 1208,
	.vsync_end = 2400 + 1208 + 4,
	.vtotal = 3620,
	.width_mm = 68,
	.height_mm = 145,
};

static int sofef03f_m_get_modes(struct drm_panel *panel,
			      struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &sofef03f_m_mode);
}

static const struct drm_panel_funcs sofef03f_m_funcs = {
	.prepare = sofef03f_m_prepare,
	.unprepare = sofef03f_m_unprepare,
	.get_modes = sofef03f_m_get_modes,
};

static int sofef03f_m_backlight_update_status(struct backlight_device *bl)
{
	return mipi_dsi_dcs_set_display_brightness_large(bl_get_data(bl),
						      backlight_get_brightness(bl));
}

static const struct backlight_ops sofef03f_m_backlight_ops = {
	.update_status = sofef03f_m_backlight_update_status,
};

static const struct backlight_properties sofef03f_m_backlight_props = {
	.type = BACKLIGHT_RAW,
	.brightness = 160,
	.max_brightness = 1023,
};

static int sofef03f_m_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct sofef03f_m *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct sofef03f_m, panel,
				   &sofef03f_m_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio), "Failed to get VDDIO\n");

	ctx->poc_gpio = devm_gpiod_get(dev, "poc", GPIOD_ASIS);
	if (IS_ERR(ctx->poc_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->poc_gpio), "Failed to get POC GPIO\n");

	ctx->vddd_gpio = devm_gpiod_get(dev, "vddd", GPIOD_ASIS);
	if (IS_ERR(ctx->vddd_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddd_gpio), "Failed to get VDDD GPIO\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio), "Failed to get reset GPIO\n");

	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev),
					dev, dsi, &sofef03f_m_backlight_ops,
					&sofef03f_m_backlight_props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register backlight\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;
	dsi->hs_rate = 1100000000;

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 30;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	ctx->panel.prepare_prev_first = true;
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void sofef03f_m_remove(struct mipi_dsi_device *dsi)
{
	struct sofef03f_m *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id sofef03f_m_of_match[] = {
	{ .compatible = "samsung,sofef03f-m" },
	{ }
};
MODULE_DEVICE_TABLE(of, sofef03f_m_of_match);

static struct mipi_dsi_driver sofef03f_m_driver = {
	.probe = sofef03f_m_probe,
	.remove = sofef03f_m_remove,
	.driver = {
		.name = "panel-samsung-sofef03f-m",
		.of_match_table = sofef03f_m_of_match,
	},
};
module_mipi_dsi_driver(sofef03f_m_driver);

MODULE_DESCRIPTION("Samsung SOFEF03F-M AMOLED DRM panel");
MODULE_LICENSE("GPL");

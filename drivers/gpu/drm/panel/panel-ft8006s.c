// SPDX-License-Identifier: GPL-2.0-only
/*
 * BOE / FocalTech FT8006S 720x1600 DSI video mode panel
 * ("ft8006s_vdo_hdp_boe_helitai" module, MediaTek MT6765 phones).
 *
 * Timings, init and suspend sequences are taken from the vendor LCM driver
 * ft8006s_vdo_hdp_boe_helitai.c.  Regulators/bias are not handled here yet;
 * an optional backlight enable GPIO can be described in the DT.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

struct ft8006s_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *bl_gpio;
};

static inline struct ft8006s_panel *to_ft8006s_panel(struct drm_panel *panel)
{
	return container_of(panel, struct ft8006s_panel, panel);
}

static int ft8006s_write_seq(struct ft8006s_panel *ctx, u8 cmd,
			     const u8 *data, size_t len)
{
	ssize_t err;

	err = mipi_dsi_dcs_write(ctx->dsi, cmd, data, len);
	if (err < 0)
		return err;

	return 0;
}

static int ft8006s_init_sequence(struct ft8006s_panel *ctx)
{
	int err;

	err = ft8006s_write_seq(ctx, 0x41, (const u8[]){ 0x5a, 0x19 }, 2);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0xa0,
				(const u8[]){ 0x05, 0x05, 0x02, 0x00 }, 4);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0x41, (const u8[]){ 0x5a, 0x24 }, 2);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0x42, (const u8[]){ 0x24 }, 1);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0x8d, (const u8[]){ 0x5a }, 1);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0x41, (const u8[]){ 0x5a, 0x2f }, 2);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0x19, (const u8[]){ 0x01 }, 1);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0x4c, (const u8[]){ 0x03 }, 1);
	if (err)
		return err;

	err = mipi_dsi_dcs_exit_sleep_mode(ctx->dsi);
	if (err < 0)
		return err;
	msleep(120);

	err = mipi_dsi_dcs_set_display_on(ctx->dsi);
	if (err < 0)
		return err;

	err = mipi_dsi_dcs_set_display_brightness(ctx->dsi, 0x00);
	if (err < 0)
		return err;
	err = ft8006s_write_seq(ctx, 0x53, (const u8[]){ 0x2c }, 1);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0x55, (const u8[]){ 0x00 }, 1);
	if (err)
		return err;

	msleep(10);

	return 0;
}

static int ft8006s_prepare(struct drm_panel *panel)
{
	struct ft8006s_panel *ctx = to_ft8006s_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	int err;

	if (ctx->reset_gpio) {
		/*
		 * reset-gpios is GPIO_ACTIVE_LOW: logical 1 asserts the reset
		 * (physical low), logical 0 releases it (physical high).
		 * Vendor lcm_init(): LCM_RST low 1 ms, then high 35 ms.
		 */
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		msleep(35);
	} else {
		msleep(35);
	}

	err = ft8006s_init_sequence(ctx);
	if (err < 0) {
		dev_err(dev, "failed to initialize panel: %d\n", err);
		if (ctx->reset_gpio)
			gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		return err;
	}

	return 0;
}

static int ft8006s_enable(struct drm_panel *panel)
{
	struct ft8006s_panel *ctx = to_ft8006s_panel(panel);
	int err;

	/* Vendor enables the backlight rail before applying brightness. */
	if (ctx->bl_gpio)
		gpiod_set_value_cansleep(ctx->bl_gpio, 1);

	err = mipi_dsi_dcs_set_display_brightness(ctx->dsi, 0xb8);
	if (err < 0)
		return err;

	return 0;
}

static int ft8006s_disable(struct drm_panel *panel)
{
	struct ft8006s_panel *ctx = to_ft8006s_panel(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	int err;

	if (ctx->bl_gpio)
		gpiod_set_value_cansleep(ctx->bl_gpio, 0);

	err = mipi_dsi_dcs_set_display_off(dsi);
	if (err < 0)
		return err;
	msleep(20);

	err = mipi_dsi_dcs_enter_sleep_mode(dsi);
	if (err < 0)
		return err;
	msleep(120);

	err = ft8006s_write_seq(ctx, 0x17, (const u8[]){ 0x5a }, 1);
	if (err)
		return err;
	err = ft8006s_write_seq(ctx, 0x18, (const u8[]){ 0x5a }, 1);
	if (err)
		return err;

	msleep(150);

	return 0;
}

static int ft8006s_unprepare(struct drm_panel *panel)
{
	struct ft8006s_panel *ctx = to_ft8006s_panel(panel);

	/* Assert reset (physical low) while the panel is off. */
	if (ctx->reset_gpio)
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	return 0;
}

static const struct drm_display_mode ft8006s_mode = {
	.clock = 95000,
	.hdisplay = 720,
	.hsync_start = 720 + 48,
	.hsync_end = 720 + 48 + 16,
	.htotal = 720 + 48 + 16 + 45,
	.vdisplay = 1600,
	.vsync_start = 1600 + 115,
	.vsync_end = 1600 + 115 + 8,
	.vtotal = 1600 + 115 + 8 + 45,
	.width_mm = 68,
	.height_mm = 151,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int ft8006s_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &ft8006s_mode);
}

static const struct drm_panel_funcs ft8006s_panel_funcs = {
	.prepare = ft8006s_prepare,
	.enable = ft8006s_enable,
	.disable = ft8006s_disable,
	.unprepare = ft8006s_unprepare,
	.get_modes = ft8006s_get_modes,
};

static int ft8006s_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ft8006s_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ft8006s_panel, panel,
				   &ft8006s_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->bl_gpio = devm_gpiod_get_optional(dev, "backlight", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->bl_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->bl_gpio),
				     "failed to get backlight-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE;

	ctx->panel.prepare_prev_first = true;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);

	return ret;
}

static void ft8006s_remove(struct mipi_dsi_device *dsi)
{
	struct ft8006s_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ft8006s_of_match[] = {
	{ .compatible = "boe,ft8006s" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8006s_of_match);

static struct mipi_dsi_driver ft8006s_driver = {
	.probe = ft8006s_probe,
	.remove = ft8006s_remove,
	.driver = {
		.name = "panel-ft8006s",
		.of_match_table = ft8006s_of_match,
	},
};
module_mipi_dsi_driver(ft8006s_driver);

MODULE_AUTHOR("uniloader");
MODULE_DESCRIPTION("BOE FT8006S 720x1600 DSI panel");
MODULE_LICENSE("GPL");

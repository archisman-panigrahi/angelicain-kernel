// SPDX-License-Identifier: GPL-2.0
/*
 * FocalTech FT8006S display with a BOE glass, module by Helitai, as in the
 * Xiaomi Poco C3 (angelicain). 720x1600, four DSI lanes, video mode.
 *
 * Commands, timing and power sequence follow Xiaomi's GPL kernel,
 * drivers/misc/mediatek/lcm/ft8006s_vdo_hdp_boe_helitai.
 */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/*
 * The panel takes 11 bits. Xiaomi never goes above 72 % of that, so neither
 * does this driver.
 */
#define FT8006S_MAX_BRIGHTNESS		1473
#define FT8006S_DEFAULT_BRIGHTNESS	600

struct ft8006s_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *avdd;
	struct regulator *avee;
	struct gpio_desc *reset;
	struct gpio_desc *bl_enable;
};

static inline struct ft8006s_panel *to_ft8006s(struct drm_panel *panel)
{
	return container_of(panel, struct ft8006s_panel, panel);
}

static int ft8006s_prepare(struct drm_panel *panel)
{
	struct ft8006s_panel *ctx = to_ft8006s(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 mode = 0;
	int ret;

	gpiod_set_value_cansleep(ctx->reset, 1);
	usleep_range(1000, 2000);

	ret = regulator_enable(ctx->avdd);
	if (ret)
		return ret;
	usleep_range(2000, 3000);

	ret = regulator_enable(ctx->avee);
	if (ret)
		goto disable_avdd;
	usleep_range(13000, 14000);

	gpiod_set_value_cansleep(ctx->reset, 0);
	msleep(35);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0x5a, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x00, 0x00, 0x46, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0x5a, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x42, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8d, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0x5a, 0x2f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x19, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4c, 0x03);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 10);
	if (dsi_ctx.accum_err) {
		ret = dsi_ctx.accum_err;
		goto disable_avee;
	}

	/* Xiaomi's health check expects 0x9c here */
	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
	dev_info(panel->dev, "power mode 0x%02x (%d)\n", mode, ret);

	return 0;

disable_avee:
	gpiod_set_value_cansleep(ctx->reset, 1);
	regulator_disable(ctx->avee);
disable_avdd:
	regulator_disable(ctx->avdd);
	return ret;
}

static int ft8006s_disable(struct drm_panel *panel)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = to_ft8006s(panel)->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	/* Deep standby. Only a reset ends it, which ft8006s_prepare() does. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x17, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x18, 0x5a);
	mipi_dsi_msleep(&dsi_ctx, 150);

	return dsi_ctx.accum_err;
}

static int ft8006s_unprepare(struct drm_panel *panel)
{
	struct ft8006s_panel *ctx = to_ft8006s(panel);

	regulator_disable(ctx->avee);
	usleep_range(2000, 3000);
	regulator_disable(ctx->avdd);

	return 0;
}

static const struct drm_display_mode ft8006s_mode = {
	.clock = (720 + 48 + 16 + 45) * (1600 + 115 + 8 + 45) * 60 / 1000,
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
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int ft8006s_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &ft8006s_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	connector->display_info.bpc = 8;

	return 1;
}

static const struct drm_panel_funcs ft8006s_funcs = {
	.prepare = ft8006s_prepare,
	.disable = ft8006s_disable,
	.unprepare = ft8006s_unprepare,
	.get_modes = ft8006s_get_modes,
};

static int ft8006s_bl_update_status(struct backlight_device *bl)
{
	struct ft8006s_panel *ctx = bl_get_data(bl);
	u16 level = backlight_get_brightness(bl) << 1;
	/* Bits 11:4 of the 12-bit level, then bits 3:1 */
	u8 buf[] = { level >> 4, level & 0x0e };
	ssize_t ret;

	if (level)
		gpiod_set_value_cansleep(ctx->bl_enable, 1);

	ret = mipi_dsi_dcs_write(ctx->dsi, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, buf, sizeof(buf));

	if (!level)
		gpiod_set_value_cansleep(ctx->bl_enable, 0);

	return ret < 0 ? ret : 0;
}

static const struct backlight_ops ft8006s_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = ft8006s_bl_update_status,
};

static int ft8006s_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = FT8006S_DEFAULT_BRIGHTNESS,
		.max_brightness = FT8006S_MAX_BRIGHTNESS,
	};
	struct device *dev = &dsi->dev;
	struct ft8006s_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ft8006s_panel, panel, &ft8006s_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ctx->avdd))
		return dev_err_probe(dev, PTR_ERR(ctx->avdd), "avdd supply\n");

	ctx->avee = devm_regulator_get(dev, "avee");
	if (IS_ERR(ctx->avee))
		return dev_err_probe(dev, PTR_ERR(ctx->avee), "avee supply\n");

	/* The boot loader leaves the panel running: no reset before prepare */
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "reset gpio\n");

	ctx->bl_enable = devm_gpiod_get(dev, "backlight", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->bl_enable))
		return dev_err_probe(dev, PTR_ERR(ctx->bl_enable), "backlight gpio\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM;

	/* The first commands need the DSI host powered */
	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
							      &ft8006s_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight), "backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "attach to the DSI host\n");
	}

	return 0;
}

static void ft8006s_remove(struct mipi_dsi_device *dsi)
{
	struct ft8006s_panel *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ft8006s_of_match[] = {
	{ .compatible = "xiaomi,angelicain-ft8006s-helitai" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8006s_of_match);

static struct mipi_dsi_driver ft8006s_driver = {
	.probe = ft8006s_probe,
	.remove = ft8006s_remove,
	.driver = {
		.name = "panel-focaltech-ft8006s",
		.of_match_table = ft8006s_of_match,
	},
};
module_mipi_dsi_driver(ft8006s_driver);

MODULE_DESCRIPTION("FocalTech FT8006S 720x1600 DSI panel (Xiaomi Poco C3)");
MODULE_LICENSE("GPL");

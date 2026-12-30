// SPDX-License-Identifier: GPL-2.0-only
/*
 * Mainline Linux 6.17 DRM/MIPI-DSI panel driver for Samsung SOFEF03F_M
 * 6.5" 1080x2400 60Hz/90Hz AMOLED DSC Command-Mode Panel (Realme X2 Pro / samurai)
 *
 * Ported for JikkaOS Stage 3 from working RMX1931 4.14 panel DT sequence.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct samsung_sofef03f {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vci_gpio;
	struct regulator_bulk_data *supplies;
	const struct drm_display_mode *mode;
	struct mutex lock;
	bool prepared;
	bool enabled;
	bool first_boot_done;
	int cur_vrefresh;
	unsigned int hbm_mode;
	unsigned int dimlayer_hbm;
	unsigned int notify_fppress;
	unsigned int dc_mode;
	unsigned int seed_mode;
	unsigned int hdr10_mode;
	unsigned int aod_light_mode;
	struct kobject *oppo_kobj;
	struct delayed_work ui_ready_work;
};

static struct samsung_sofef03f *g_sofef03f_ctx;
static DEFINE_MUTEX(g_fp_cb_lock);
static void (*g_fp_notify_cb)(int event);

void sofef03f_register_fp_notifier(void (*cb)(int event));
void sofef03f_unregister_fp_notifier(void (*cb)(int event));

void sofef03f_register_fp_notifier(void (*cb)(int event))
{
	mutex_lock(&g_fp_cb_lock);
	g_fp_notify_cb = cb;
	mutex_unlock(&g_fp_cb_lock);
}
EXPORT_SYMBOL_GPL(sofef03f_register_fp_notifier);

void sofef03f_unregister_fp_notifier(void (*cb)(int event))
{
	mutex_lock(&g_fp_cb_lock);
	if (g_fp_notify_cb == cb)
		g_fp_notify_cb = NULL;
	mutex_unlock(&g_fp_cb_lock);
}
EXPORT_SYMBOL_GPL(sofef03f_unregister_fp_notifier);

static void sofef03f_notify_fp(int event)
{
	void (*cb)(int event);

	mutex_lock(&g_fp_cb_lock);
	cb = g_fp_notify_cb;
	mutex_unlock(&g_fp_cb_lock);

	if (cb)
		cb(event);
}

static const struct regulator_bulk_data sofef03f_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vci" },
	{ .supply = "avdd" },
};

static inline struct samsung_sofef03f *to_samsung_sofef03f(struct drm_panel *panel)
{
	return container_of(panel, struct samsung_sofef03f, panel);
}

static void sofef03f_reset(struct samsung_sofef03f *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(12000, 13000);
}

static int sofef03f_on(struct samsung_sofef03f *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	u8 pps_cmd[1 + sizeof(struct drm_dsc_picture_parameter_set)];
	bool is_90hz = (ctx->cur_vrefresh == 90) ||
		       (ctx->cur_vrefresh == 0 && (!ctx->mode || drm_mode_vrefresh(ctx->mode) == 90));
	ctx->cur_vrefresh = is_90hz ? 90 : 60;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	/* DSC enable (0x9D = 0x01) + Samsung DCS long write PPS payload (0x9E) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x01);
	if (dsi_ctx.accum_err)
		dev_err(&dsi->dev, "sofef03f: 0x9d write failed: %d\n", dsi_ctx.accum_err);
	pps_cmd[0] = 0x9e;
	drm_dsc_pps_payload_pack((struct drm_dsc_picture_parameter_set *)&pps_cmd[1],
				 &ctx->dsc);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, pps_cmd, sizeof(pps_cmd));
	if (dsi_ctx.accum_err)
		dev_err(&dsi->dev, "sofef03f: 0x9e PPS write failed: %d\n", dsi_ctx.accum_err);

	/* Sleep Out (0x11) */
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);

	/* Common Setting: TE Vsync On */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_msleep(&dsi_ctx, 10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Column & Page Address Set: 1080x2400 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x00, 0x00, 0x09, 0x5f);

	/* ELVSS Dim Setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Dimming Delay Control */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x5b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Dimming Speed Control (1 frame) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* FD Setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd5, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* ERR_FG Setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xec, 0x00, 0xc2, 0xc2, 0x42);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xec, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Frame Freq Setting +0.5Hz */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd1, 0x5d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd3, 0x29, 0x00, 0x00, 0x0d, 0x29);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x78);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd3, 0x4f, 0x00, 0x00, 0x06, 0x4f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xaf);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd3, 0x29, 0x00, 0x00, 0x0d, 0x29);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9, 0x72);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);

	/* Brightness & ACL Control (keep at 0 until enable/first frame to avoid wake GRAM noise) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x00, 0x00);

	/* Refresh rate select: 0x00 = 60Hz, 0x10 = 90Hz */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (is_90hz)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x10);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_msleep(&dsi_ctx, 70);

	return dsi_ctx.accum_err;
}

static int sofef03f_enable(struct drm_panel *panel)
{
	struct samsung_sofef03f *ctx = to_samsung_sofef03f(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mutex_lock(&ctx->lock);
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	if (dsi_ctx.accum_err) {
		dev_err(&ctx->dsi->dev, "sofef03f_enable: display on failed: %d\n",
			dsi_ctx.accum_err);
	} else {
		ctx->enabled = true;
		if (ctx->notify_fppress) {
			ctx->hbm_mode = 1;
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0xe0);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x03, 0xff);
		} else {
			u16 bl_val = ctx->panel.backlight ?
				     ctx->panel.backlight->props.brightness : 0;
			u8 bl_cmd[3];
			if (bl_val < 2)
				bl_val = 2;
			ctx->hbm_mode = 0;
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
			bl_cmd[0] = 0x51;
			bl_cmd[1] = (bl_val >> 8) & 0x07;
			bl_cmd[2] = bl_val & 0xff;
			mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
		}
	}
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static int sofef03f_disable(struct drm_panel *panel)
{
	struct samsung_sofef03f *ctx = to_samsung_sofef03f(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	cancel_delayed_work_sync(&ctx->ui_ready_work);

	mutex_lock(&ctx->lock);
	ctx->enabled = false;
	ctx->hbm_mode = 0;
	ctx->notify_fppress = 0;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 22);
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static int sofef03f_off(struct samsung_sofef03f *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

extern void jikka_tp_notify_screen_off(bool screen_off);

static int sofef03f_prepare(struct drm_panel *panel)
{
	struct samsung_sofef03f *ctx = to_samsung_sofef03f(panel);
	struct device *dev = &ctx->dsi->dev;
	u8 pwr_mode = 0;
	int ret;

	mutex_lock(&ctx->lock);
	dev_info(dev, "sofef03f_prepare: enabling supplies\n");
	ret = regulator_bulk_enable(ARRAY_SIZE(sofef03f_supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "sofef03f_prepare: regulator_bulk_enable failed: %d\n", ret);
		mutex_unlock(&ctx->lock);
		return ret;
	}

	if (ctx->vci_gpio) {
		gpiod_set_value_cansleep(ctx->vci_gpio, 1);
		usleep_range(5000, 6000);
	}

	if (!ctx->first_boot_done) {
		struct mipi_dsi_multi_context off_ctx = { .dsi = ctx->dsi };
		ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
		mipi_dsi_dcs_write_seq_multi(&off_ctx, 0x51, 0x00, 0x00);
		mipi_dsi_dcs_set_display_off_multi(&off_ctx);
		mipi_dsi_msleep(&off_ctx, 25);
		ctx->first_boot_done = true;
	}

	sofef03f_reset(ctx);
	dev_info(dev, "sofef03f_prepare: reset done, sending init seq\n");

	ret = sofef03f_on(ctx);
	if (ret < 0) {
		dev_err(dev, "sofef03f_prepare: sofef03f_on failed: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(sofef03f_supplies), ctx->supplies);
		mutex_unlock(&ctx->lock);
		return ret;
	}

	ret = mipi_dsi_dcs_read(ctx->dsi, 0x0a, &pwr_mode, 1);
	dev_info(dev, "sofef03f_prepare: init OK! reg 0x0a read ret=%d val=0x%02x\n",
		 ret, pwr_mode);

	ctx->prepared = true;
	mutex_unlock(&ctx->lock);

	jikka_tp_notify_screen_off(false);
	sofef03f_notify_fp(3); /* screen ON */
	return 0;
}

static int sofef03f_unprepare(struct drm_panel *panel)
{
	struct samsung_sofef03f *ctx = to_samsung_sofef03f(panel);

	cancel_delayed_work_sync(&ctx->ui_ready_work);

	mutex_lock(&ctx->lock);
	ctx->enabled = false;
	ctx->prepared = false;
	ctx->dimlayer_hbm = 0;
	ctx->notify_fppress = 0;
	ctx->hbm_mode = 0;
	sofef03f_off(ctx);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	if (ctx->vci_gpio)
		gpiod_set_value_cansleep(ctx->vci_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(sofef03f_supplies), ctx->supplies);
	mutex_unlock(&ctx->lock);

	jikka_tp_notify_screen_off(true);
	sofef03f_notify_fp(2); /* screen OFF */

	return 0;
}

static const struct drm_display_mode sofef03f_modes[] = {
	{
		/* 90 Hz native mode (preferred) — same pixel clock as 60 Hz for seamless switching */
		.clock = (1080 + 32 + 16 + 16) * (2400 + 12 + 4 + 12) * 90 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 32,
		.hsync_end = 1080 + 32 + 16,
		.htotal = 1080 + 32 + 16 + 16,
		.vdisplay = 2400,
		.vsync_start = 2400 + 12,
		.vsync_end = 2400 + 12 + 4,
		.vtotal = 2400 + 12 + 4 + 12,
		.width_mm = 68,
		.height_mm = 152,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	{
		/* 60 Hz seamless mode — identical pixel clock (vtotal=3642 = 2428 * 3/2) */
		.clock = (1080 + 32 + 16 + 16) * (2400 + 12 + 4 + 12) * 90 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 32,
		.hsync_end = 1080 + 32 + 16,
		.htotal = 1080 + 32 + 16 + 16,
		.vdisplay = 2400,
		.vsync_start = 2400 + 1226,
		.vsync_end = 2400 + 1226 + 4,
		.vtotal = 2400 + 1226 + 4 + 12,
		.width_mm = 68,
		.height_mm = 152,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

void sofef03f_set_vrefresh(int vrefresh);
void sofef03f_set_vrefresh(int vrefresh)
{
	struct samsung_sofef03f *ctx = g_sofef03f_ctx;
	struct mipi_dsi_multi_context dsi_ctx;
	int target = (vrefresh >= 75) ? 90 : 60;

	if (!ctx)
		return;

	mutex_lock(&ctx->lock);
	if (ctx->cur_vrefresh == target) {
		mutex_unlock(&ctx->lock);
		return;
	}
	ctx->cur_vrefresh = target;
	if (!ctx->prepared || !ctx->enabled) {
		mutex_unlock(&ctx->lock);
		return;
	}
	dsi_ctx.dsi = ctx->dsi;
	dsi_ctx.accum_err = 0;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (target == 90)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x10);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "sofef03f: seamless %dHz switch failed: %d\n",
			target, dsi_ctx.accum_err);
	else
		dev_info(&ctx->dsi->dev, "sofef03f: seamless switch -> %dHz OK\n", target);
	mutex_unlock(&ctx->lock);
}
EXPORT_SYMBOL_GPL(sofef03f_set_vrefresh);

static int sofef03f_get_modes(struct drm_panel *panel,
			      struct drm_connector *connector)
{
	int count = 0;

	for (unsigned int i = 0; i < ARRAY_SIZE(sofef03f_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &sofef03f_modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}

	connector->display_info.width_mm = 68;
	connector->display_info.height_mm = 152;

	return count;
}

static int sofef03f_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct samsung_sofef03f *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	u8 payload[2];
	int ret = 0;

	if (brightness < 2)
		brightness = 2;
	payload[0] = (brightness >> 8) & 0x07;
	payload[1] = brightness & 0xff;

	mutex_lock(&ctx->lock);
	if (!ctx->prepared || !ctx->enabled || backlight_is_blank(bl) || ctx->hbm_mode) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_write(dsi, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				 payload, sizeof(payload));
	if (ret < 0)
		dev_err(&dsi->dev, "sofef03f: set brightness %u failed: %d\n",
			brightness, ret);
	mutex_unlock(&ctx->lock);
	if (ret < 0)
		return ret;

	return 0;
}

static void sofef03f_apply_hbm_locked(struct samsung_sofef03f *ctx, unsigned int val)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 bl_val;

	ctx->hbm_mode = val ? 1 : 0;
	if (!ctx->prepared || !ctx->enabled)
		return;

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	if (val) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0xe0);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x03, 0xff);
	} else {
		u8 bl_cmd[3];
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
		bl_val = ctx->panel.backlight ? ctx->panel.backlight->props.brightness : 650;
		if (bl_val < 2)
			bl_val = 2;
		bl_cmd[0] = 0x51;
		bl_cmd[1] = (bl_val >> 8) & 0x07;
		bl_cmd[2] = bl_val & 0xff;
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
	}
}

static void sofef03f_apply_seed_locked(struct samsung_sofef03f *ctx, unsigned int val)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->seed_mode = val;
	if (!ctx->prepared || !ctx->enabled)
		return;

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	if (val == 0) {
		/* DCI-P3 (seed 0) */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x92);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x2b);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1,
			0xca, 0x00, 0x00, 0x14, 0xd6, 0x00, 0x0e, 0x09, 0xf0, 0x28,
			0xfc, 0xe0, 0xf8, 0x09, 0xe5, 0xf0, 0xee, 0x01, 0xff, 0xff, 0xff);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x67);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x82);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x80);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	} else if (val == 1) {
		/* sRGB (seed 1) */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x90);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1,
			0xa8, 0x0a, 0x05, 0x41, 0xd0, 0x14, 0x0a, 0x06, 0xaf, 0x56,
			0xee, 0xd5, 0xbe, 0x13, 0xbd, 0xe6, 0xe4, 0x1c, 0xff, 0xff, 0xff);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x67);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x82);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x80);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	} else if (val == 4) {
		/* HDR10 */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x92);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x2b);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1,
			0xff, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00, 0xff, 0x00,
			0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x67);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x82);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x80);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	} else {
		/* Native / Seed 2: keep full vivid native RGB (avoid broken B1 00 01 monochrome) */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x92);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x2b);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1,
			0xff, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00, 0xff, 0x00,
			0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x67);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x82);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x80);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	}
}

static ssize_t hbm_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_sofef03f_ctx ? g_sofef03f_ctx->hbm_mode : 0);
}

static ssize_t hbm_store(struct kobject *kobj, struct kobj_attribute *attr,
			 const char *buf, size_t count)
{
	unsigned int val;

	if (!g_sofef03f_ctx || kstrtouint(buf, 0, &val))
		return -EINVAL;
	mutex_lock(&g_sofef03f_ctx->lock);
	sofef03f_apply_hbm_locked(g_sofef03f_ctx, val);
	mutex_unlock(&g_sofef03f_ctx->lock);
	return count;
}

static ssize_t dimlayer_bl_en_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_sofef03f_ctx ? g_sofef03f_ctx->dc_mode : 0);
}

static ssize_t dimlayer_bl_en_store(struct kobject *kobj, struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	unsigned int val;

	if (!g_sofef03f_ctx || kstrtouint(buf, 0, &val))
		return -EINVAL;
	mutex_lock(&g_sofef03f_ctx->lock);
	g_sofef03f_ctx->dc_mode = val ? 1 : 0;
	if (g_sofef03f_ctx->prepared && g_sofef03f_ctx->enabled) {
		struct mipi_dsi_multi_context dsi_ctx = { .dsi = g_sofef03f_ctx->dsi };
		g_sofef03f_ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
		/* Toggle ELVSS DC dim smoothing register */
		if (val)
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x28);
		else
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
	}
	mutex_unlock(&g_sofef03f_ctx->lock);
	return count;
}

static ssize_t seed_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_sofef03f_ctx ? g_sofef03f_ctx->seed_mode : 2);
}

static ssize_t seed_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	unsigned int val;

	if (!g_sofef03f_ctx || kstrtouint(buf, 0, &val))
		return -EINVAL;
	mutex_lock(&g_sofef03f_ctx->lock);
	sofef03f_apply_seed_locked(g_sofef03f_ctx, val);
	mutex_unlock(&g_sofef03f_ctx->lock);
	return count;
}

static ssize_t hdr10_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_sofef03f_ctx ? g_sofef03f_ctx->hdr10_mode : 0);
}

static ssize_t hdr10_store(struct kobject *kobj, struct kobj_attribute *attr,
			   const char *buf, size_t count)
{
	unsigned int val;

	if (!g_sofef03f_ctx || kstrtouint(buf, 0, &val))
		return -EINVAL;
	mutex_lock(&g_sofef03f_ctx->lock);
	g_sofef03f_ctx->hdr10_mode = val ? 1 : 0;
	sofef03f_apply_seed_locked(g_sofef03f_ctx, val ? 4 : g_sofef03f_ctx->seed_mode);
	mutex_unlock(&g_sofef03f_ctx->lock);
	return count;
}

static ssize_t aod_light_mode_set_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_sofef03f_ctx ? g_sofef03f_ctx->aod_light_mode : 0);
}

static ssize_t aod_light_mode_set_store(struct kobject *kobj, struct kobj_attribute *attr,
					const char *buf, size_t count)
{
	unsigned int val;

	if (!g_sofef03f_ctx || kstrtouint(buf, 0, &val))
		return -EINVAL;
	mutex_lock(&g_sofef03f_ctx->lock);
	g_sofef03f_ctx->aod_light_mode = val ? 1 : 0;
	mutex_unlock(&g_sofef03f_ctx->lock);
	return count;
}

static ssize_t panel_serial_number_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "Get panel serial number: 0x0000000000000000\n");
}

static unsigned int g_sofef03f_cabc;

static ssize_t cabc_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_sofef03f_cabc);
}

static ssize_t cabc_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	g_sofef03f_cabc = val;
	return count;
}

static ssize_t dimlayer_hbm_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_sofef03f_ctx ? g_sofef03f_ctx->dimlayer_hbm : 0);
}

static ssize_t dimlayer_hbm_store(struct kobject *kobj, struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (!g_sofef03f_ctx || kstrtouint(buf, 0, &val))
		return -EINVAL;
	val = !!val;
	mutex_lock(&g_sofef03f_ctx->lock);
	g_sofef03f_ctx->dimlayer_hbm = val;
	/*
	 * dimlayer_hbm only indicates the FOD dimlayer is active; do NOT force
	 * full-screen 1000-nit HBM until notify_fppress == 1. When dimlayer_hbm
	 * clears and no finger is pressed, ensure HBM is released cleanly.
	 */
	if (!val && !g_sofef03f_ctx->notify_fppress && g_sofef03f_ctx->hbm_mode)
		sofef03f_apply_hbm_locked(g_sofef03f_ctx, 0);
	mutex_unlock(&g_sofef03f_ctx->lock);
	return count;
}

static void sofef03f_ui_ready_work_fn(struct work_struct *work)
{
	struct samsung_sofef03f *ctx =
		container_of(to_delayed_work(work), struct samsung_sofef03f, ui_ready_work);
	bool ready;

	mutex_lock(&ctx->lock);
	ready = ctx->prepared && ctx->enabled && ctx->notify_fppress;
	mutex_unlock(&ctx->lock);

	if (ready)
		sofef03f_notify_fp(4); /* GF_NET_EVENT_UI_READY */
}

static ssize_t notify_fppress_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_sofef03f_ctx ? g_sofef03f_ctx->notify_fppress : 0);
}

static ssize_t notify_fppress_store(struct kobject *kobj, struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	unsigned int val;

	if (!g_sofef03f_ctx || kstrtouint(buf, 0, &val))
		return -EINVAL;
	val = !!val;

	if (!val)
		cancel_delayed_work_sync(&g_sofef03f_ctx->ui_ready_work);

	mutex_lock(&g_sofef03f_ctx->lock);
	g_sofef03f_ctx->notify_fppress = val;
	if (val) {
		if (!g_sofef03f_ctx->hbm_mode)
			sofef03f_apply_hbm_locked(g_sofef03f_ctx, 1);
	} else if (g_sofef03f_ctx->hbm_mode) {
		sofef03f_apply_hbm_locked(g_sofef03f_ctx, 0);
	}
	mutex_unlock(&g_sofef03f_ctx->lock);

	if (val) {
		/*
		 * Send TOUCHDOWN immediately, return so BiometricsFingerprint can call
		 * vendor HAL onFingerDown(), then fire UI_READY asynchronously ~25ms later
		 * once HBM FOD illumination has settled for 1.5 frames.
		 */
		sofef03f_notify_fp(1);
		mod_delayed_work(system_wq, &g_sofef03f_ctx->ui_ready_work,
				 msecs_to_jiffies(25));
	} else {
		sofef03f_notify_fp(0);
	}
	return count;
}

static ssize_t oplus_brightness_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned int bl = 0;

	if (g_sofef03f_ctx && g_sofef03f_ctx->panel.backlight)
		bl = g_sofef03f_ctx->panel.backlight->props.brightness;
	return sysfs_emit(buf, "%u\n", bl);
}

static ssize_t fp_state_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n",
			  (g_sofef03f_ctx && (g_sofef03f_ctx->notify_fppress || g_sofef03f_ctx->dimlayer_hbm)) ? 1 : 0);
}

static struct kobj_attribute oppo_attr_hbm = __ATTR_RW(hbm);
static struct kobj_attribute oppo_attr_dimlayer_hbm = __ATTR_RW(dimlayer_hbm);
static struct kobj_attribute oppo_attr_notify_fppress = __ATTR_RW(notify_fppress);
static struct kobj_attribute oppo_attr_oplus_brightness = __ATTR_RO(oplus_brightness);
static struct kobj_attribute oppo_attr_fp_state = __ATTR_RO(fp_state);
static struct kobj_attribute oppo_attr_dc = __ATTR_RW(dimlayer_bl_en);
static struct kobj_attribute oppo_attr_seed = __ATTR_RW(seed);
static struct kobj_attribute oppo_attr_hdr10 = __ATTR_RW(hdr10);
static struct kobj_attribute oppo_attr_aod = __ATTR_RW(aod_light_mode_set);
static struct kobj_attribute oppo_attr_cabc = __ATTR_RW(cabc);
static struct kobj_attribute oppo_attr_serial = __ATTR_RO(panel_serial_number);

static struct attribute *oppo_display_attrs[] = {
	&oppo_attr_hbm.attr,
	&oppo_attr_dimlayer_hbm.attr,
	&oppo_attr_notify_fppress.attr,
	&oppo_attr_oplus_brightness.attr,
	&oppo_attr_fp_state.attr,
	&oppo_attr_dc.attr,
	&oppo_attr_seed.attr,
	&oppo_attr_hdr10.attr,
	&oppo_attr_aod.attr,
	&oppo_attr_cabc.attr,
	&oppo_attr_serial.attr,
	NULL,
};

static const struct attribute_group oppo_display_attr_group = {
	.attrs = oppo_display_attrs,
};

static const struct backlight_ops sofef03f_bl_ops = {
	.update_status = sofef03f_bl_update_status,
};

static struct backlight_device *sofef03f_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 0,
		.max_brightness = 1023,
	};

	return devm_backlight_device_register(dev, "panel0-backlight", dev, dsi,
					      &sofef03f_bl_ops, &props);
}

static const struct drm_panel_funcs sofef03f_panel_funcs = {
	.prepare = sofef03f_prepare,
	.enable = sofef03f_enable,
	.disable = sofef03f_disable,
	.unprepare = sofef03f_unprepare,
	.get_modes = sofef03f_get_modes,
};

static int sofef03f_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct samsung_sofef03f *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct samsung_sofef03f, panel,
				   &sofef03f_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(sofef03f_supplies),
					    sofef03f_supplies, &ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->vci_gpio = devm_gpiod_get_optional(dev, "vci", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->vci_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vci_gpio),
				     "Failed to get vci-gpios\n");

	ctx->dsi = dsi;
	ctx->mode = &sofef03f_modes[0];
	ctx->seed_mode = 2;
	mutex_init(&ctx->lock);
	INIT_DELAYED_WORK(&ctx->ui_ready_work, sofef03f_ui_ready_work_fn);
	mipi_dsi_set_drvdata(dsi, ctx);
	g_sofef03f_ctx = ctx;

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_NO_EOT_PACKET;

	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = sofef03f_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	/* DSC 1.1: 1080x2400, 2 slices/line (540x30), 8bpc/8bpp */
	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 30;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	ctx->oppo_kobj = kobject_create_and_add("oppo_display", kernel_kobj);
	if (ctx->oppo_kobj) {
		if (sysfs_create_group(ctx->oppo_kobj, &oppo_display_attr_group))
			dev_warn(dev, "sofef03f: failed to create oppo_display sysfs\n");
	}

	return 0;
}

static void sofef03f_remove(struct mipi_dsi_device *dsi)
{
	struct samsung_sofef03f *ctx = mipi_dsi_get_drvdata(dsi);

	cancel_delayed_work_sync(&ctx->ui_ready_work);
	if (ctx->oppo_kobj) {
		sysfs_remove_group(ctx->oppo_kobj, &oppo_display_attr_group);
		kobject_put(ctx->oppo_kobj);
	}
	g_sofef03f_ctx = NULL;
	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id sofef03f_of_match[] = {
	{ .compatible = "samsung,sofef03f-m" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sofef03f_of_match);

static struct mipi_dsi_driver sofef03f_driver = {
	.probe = sofef03f_probe,
	.remove = sofef03f_remove,
	.driver = {
		.name = "panel-samsung-sofef03f",
		.of_match_table = sofef03f_of_match,
	},
};
module_mipi_dsi_driver(sofef03f_driver);

MODULE_AUTHOR("JikkaOS <jikka-os@github.com>");
MODULE_DESCRIPTION("DRM driver for Samsung SOFEF03F_M 90Hz AMOLED DSC panel");
MODULE_LICENSE("GPL");

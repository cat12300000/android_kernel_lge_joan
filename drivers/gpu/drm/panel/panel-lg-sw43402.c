// SPDX-License-Identifier: GPL-2.0-only
/*
 * LG SW43402 DSC command-mode DSI panel driver
 *
 * Used on the LG V30 (joan). Panel data derived from the downstream
 * LineageOS msm8998 tree (dsi-panel-sw43402-dsc-qhd-cmd-dv3_1.dtsi,
 * GPL-2.0). Structure adapted from panel-lg-sw43408.c (Linaro Ltd),
 * the closest in-tree sibling (same LG SW434xx family, DSC 1.1).
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/regulator/consumer.h>
#include <linux/suspend.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>

/*
 * Downstream uses DBV 3 for off. Device testing found 6 to be the dimmest
 * visible value. LG's lge,blmap_v1 ends at 251, but lge,blmap-ex reaches 255;
 * direct testing confirmed that 252 through 255 are accepted, echoed, and
 * visibly distinct. Expose the full raw range and leave perceptual brightness
 * curves to userspace.
 */
#define SW43402_DBV_OFF		3
#define SW43402_DBV_MIN		6
#define SW43402_DBV_MAX		255
#define SW43402_WRCTRLD		0x07

/*
 * Android's doze brightness lands on the bottom of the user curve (DBV ~32
 * here), which is unreadable for an always-on display. The only time the SoC
 * enters system suspend with the panel still prepared is AOD
 * (STATE_DOZE_SUSPEND), so raise the DBV there (149 = brightness 120 on
 * the blmap curve, chosen on the phone). The boost survives resume, so AOD
 * does not flash on every wakeup; the next brightness write from userspace
 * (leaving doze) drops it. 0 disables it.
 */
static unsigned int aod_dbv = 149;
module_param(aod_dbv, uint, 0644);
MODULE_PARM_DESC(aod_dbv, "Panel DBV used while AOD keeps the panel lit in suspend (0 = off)");

/*
 * CPU retention takes 200 to 500 us to leave on this SoC. A frame passes
 * through many threads, and these delays add up to missed frames: with
 * retention, 10 to 20 % of Android's frames were late, without it 1 to 7 %.
 * Keep the CPUs out of it while the screen is on, but not in system suspend:
 * s2idle needs it.
 */
static unsigned int cpu_latency_us = 100;
module_param(cpu_latency_us, uint, 0644);
MODULE_PARM_DESC(cpu_latency_us, "CPU wakeup latency limit while the screen is on, applied at the next screen on or resume (0 = none)");

/*
 * After sleeping with AOD the panel sometimes keeps showing its old image
 * although new frames are sent. Can read its status on every such resume, log it
 * when it changes, and power-cycle the panel if it is asleep or not displaying.
 * Off by default: reading this early in the resume causes DSI FIFO errors.
 */
static bool aod_check;
module_param(aod_check, bool, 0644);
MODULE_PARM_DESC(aod_check, "Read the panel status when resuming from AOD");

static bool aod_repower;
module_param(aod_repower, bool, 0644);
MODULE_PARM_DESC(aod_repower, "Power-cycle the panel at the next resume from AOD (clears itself)");

static const struct regulator_bulk_data sw43402_supplies[] = {
	{ .supply = "vddio" },	/* 1.8 V, board gpio-enabled */
	{ .supply = "vpnl" },	/* panel rail, board gpio-enabled */
};

struct sw43402_panel {
	struct drm_panel base;
	struct mipi_dsi_device *link;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	struct drm_dsc_config dsc;
	struct notifier_block pm_nb;
	bool in_system_suspend;
	bool self_refresh;
	/* Backlight level the AOD boost replaced, 0 if not boosted */
	unsigned int boosted_level;
	struct pm_qos_request latency_req;
	bool panel_on;
	/* Last status logged at an AOD resume, -1 before the first one */
	int aod_status;
};

static inline struct sw43402_panel *to_sw43402(struct drm_panel *panel)
{
	return container_of(panel, struct sw43402_panel, base);
}

/*
 * LG's brightness-control dimming setup. Downstream runs this at the end of
 * every panel-on sequence and sends both commands in high-speed mode.
 */
static void sw43402_bc_dim_init(struct mipi_dsi_multi_context *dsi_ctx,
				struct mipi_dsi_device *dsi)
{
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8,
				     0xca, 0x30, 0x30, 0x20, 0x20, 0x05, 0x00,
				     0x00, 0x00, 0x39, 0x05, 0x00, 0x00, 0x00,
				     0x40, 0x00, 0x10, 0x44, 0xdd, 0x15, 0x15,
				     0x02, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5e, 0x10);
	mipi_dsi_msleep(dsi_ctx, 15);

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
}

static void sw43402_write_wrctrld(struct mipi_dsi_multi_context *dsi_ctx,
				  struct mipi_dsi_device *dsi)
{
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_write_seq_multi(dsi_ctx,
				     MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     SW43402_WRCTRLD);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
}

static void sw43402_reset(struct sw43402_panel *ctx)
{
	gpiod_set_value(ctx->reset_gpio, 0);
	usleep_range(9000, 10000);
	gpiod_set_value(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value(ctx->reset_gpio, 0);
	usleep_range(9000, 10000);
}

static void sw43402_aod_boost(struct sw43402_panel *ctx);

static void sw43402_update_latency(struct sw43402_panel *ctx)
{
	unsigned int limit = READ_ONCE(cpu_latency_us);
	bool active = ctx->panel_on && !ctx->in_system_suspend && limit;

	cpu_latency_qos_update_request(&ctx->latency_req,
				       active ? min_t(unsigned int, limit, INT_MAX) :
						PM_QOS_DEFAULT_VALUE);
}

static int sw43402_pm_notifier(struct notifier_block *nb,
			       unsigned long action, void *data)
{
	struct sw43402_panel *ctx = container_of(nb, struct sw43402_panel, pm_nb);

	switch (action) {
	case PM_SUSPEND_PREPARE:
		sw43402_aod_boost(ctx);
		ctx->in_system_suspend = true;
		sw43402_update_latency(ctx);
		break;
	case PM_POST_SUSPEND:
		ctx->in_system_suspend = false;
		sw43402_update_latency(ctx);
		break;
	default:
		break;
	}

	return NOTIFY_DONE;
}

/* Bits of the DCS get_power_mode reply */
#define SW43402_POWER_MODE_ON	(BIT(4) | BIT(2))	/* sleep out, display on */

/* Returns true if the panel must be power-cycled to show new frames. */
static bool sw43402_aod_needs_repower(struct sw43402_panel *ctx)
{
	struct device *dev = &ctx->link->dev;
	u8 power = 0, signal = 0;
	int ret, status;

	if (READ_ONCE(aod_repower)) {
		WRITE_ONCE(aod_repower, false);
		dev_info(dev, "AOD resume: panel power cycle requested\n");
		return true;
	}

	if (!READ_ONCE(aod_check))
		return false;

	ret = mipi_dsi_dcs_read(ctx->link, MIPI_DCS_GET_POWER_MODE, &power, 1);
	if (ret == 1)
		ret = mipi_dsi_dcs_read(ctx->link, MIPI_DCS_GET_SIGNAL_MODE,
					&signal, 1);
	if (ret != 1) {
		/* A failed read says nothing about the image: only report it. */
		dev_warn_ratelimited(dev, "AOD resume: status read failed: %d\n",
				     ret);
		return false;
	}

	status = power << 8 | signal;
	if (status != ctx->aod_status) {
		dev_info(dev, "AOD resume: power mode 0x%02x, signal mode 0x%02x\n",
			 power, signal);
		ctx->aod_status = status;
	}

	return (power & SW43402_POWER_MODE_ON) != SW43402_POWER_MODE_ON;
}

static void sw43402_power_off(struct sw43402_panel *ctx);

static int sw43402_prepare(struct drm_panel *panel)
{
	struct sw43402_panel *ctx = to_sw43402(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->link };
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	if (ctx->self_refresh && sw43402_aod_needs_repower(ctx)) {
		dev_warn(&ctx->link->dev, "AOD resume: power-cycling the panel\n");
		ctx->self_refresh = false;
		/* Let drm_panel_enable() write the brightness again. */
		ctx->boosted_level = 0;
		sw43402_power_off(ctx);
	}

	/*
	 * Returning from system suspend while the panel stayed lit in GRAM
	 * self-refresh (AOD / STATE_DOZE_SUSPEND): supplies and reset were
	 * kept active, so skip the full reset and 290 ms power-on sequence.
	 * Re-send TE and DSC PPS after DSI PHY re-enable so the next frame
	 * updates seamlessly without blanking.
	 */
	if (ctx->self_refresh) {
		ctx->self_refresh = false;

		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_TEAR_ON);

		/*
		 * As downstream: PPS in low-power mode, time to take it, and
		 * no COMPRESSION_MODE, which can select the panel's OTP PPS
		 * over the uploaded one. Then reset the write window, or the
		 * panel can ignore new frames and keep showing the AOD image.
		 */
		drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
		mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
		mipi_dsi_msleep(&dsi_ctx, 10);

		mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0,
						      ctx->dsc.pic_width - 1);
		mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0,
						    ctx->dsc.pic_height - 1);
		return dsi_ctx.accum_err;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(sw43402_supplies),
				    ctx->supplies);
	if (ret < 0)
		return ret;

	sw43402_reset(ctx);

	/* Downstream dsi_lp_mode on-command sequence (DV3.1) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x20, 0x43);
	/* Downstream uses 0 for QHD and 1 for the panel's FHD scaler. */
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x3d,
					 ctx->dsc.pic_width == 1080 ? 0x01 : 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x03, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_TEAR_ON);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 60);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x07);
	/* The running Android stack was captured using 0x1c, not DTS' 0x0c. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x1c);

	/* Native colour-manager mode, sent by Android on every panel-on. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9,
				     0x70, 0x55, 0x78, 0x70, 0x08, 0x07, 0xf0,
				     0xfa, 0x00, 0xfa, 0x0a, 0x00, 0x00, 0x00,
				     0x00, 0x0a, 0x80, 0x7c, 0x80, 0x78, 0x78,
				     0x7c, 0x71, 0x80, 0x80, 0x80, 0x78, 0x78);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2,
				     0x5d, 0x41, 0x04, 0x8c, 0x00, 0xff, 0xff,
				     0x15, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe8, 0x08, 0x90, 0x10, 0x25);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4,
				     0x10, 0x00, 0xff, 0x60, 0x30, 0x40, 0x50,
				     0x20, 0x20, 0x20, 0x20, 0xa0, 0x00, 0x20,
				     0x00, 0x34, 0xa0, 0x08, 0xda, 0xda, 0x4a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x03, 0x77);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xed, 0x13, 0x00, 0x07, 0x00, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe2,
				     0x20, 0x0d, 0x08, 0xa8, 0x0a, 0xaa, 0x04,
				     0xa4, 0x80, 0x80, 0x80, 0x5c, 0x5c, 0x5c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe7,
				     0x00, 0x0d, 0x76, 0x1f, 0x00, 0x0d, 0x4a,
				     0x44, 0x0d, 0x76, 0x25, 0x00, 0x0d, 0x0d,
				     0x0d, 0x0d, 0x4a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xce,
				     0x81, 0x1f, 0x0f, 0x01, 0x24, 0x68, 0x22,
				     0x20, 0x04, 0x01, 0x00, 0x80, 0xff, 0x88,
				     0x08, 0x02, 0x00, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 90);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe7,
				     0x00, 0x0d, 0x76, 0x1f, 0x00, 0x0d, 0x0d,
				     0x44, 0x0d, 0x76, 0x25, 0x00, 0x0d, 0x0d,
				     0x0d, 0x0d, 0x4a, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 70);

	/* Deliver the PPS out of LPM, then re-enable LPM (as sw43408) */
	ctx->link->mode_flags &= ~MIPI_DSI_MODE_LPM;
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	ctx->link->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_compression_mode_ext_multi(&dsi_ctx, true,
					    MIPI_DSI_COMPRESSION_DSC, 0);

	/* post-panel-on: display on */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xa5, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 60);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	sw43402_write_wrctrld(&dsi_ctx, ctx->link);
	sw43402_bc_dim_init(&dsi_ctx, ctx->link);

	if (dsi_ctx.accum_err)
		regulator_bulk_disable(ARRAY_SIZE(sw43402_supplies),
				       ctx->supplies);

	ctx->panel_on = !dsi_ctx.accum_err;
	sw43402_update_latency(ctx);

	return dsi_ctx.accum_err;
}

static void sw43402_power_off(struct sw43402_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->link };

	/*
	 * LG OLED ELVSS shutdown-prep sequence, byte-faithful to the
	 * downstream DV3.1 off-command (dsi_lp_mode). Sending display-off
	 * and sleep-in without this leaves the OLED voltage rails in an
	 * unclean state, which shows up as transient rainbow/garbage on
	 * the next blank/wake cycle until the panel re-initializes.
	 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca,
				     0x00, 0x06, 0x00, 0x06, 0x00, 0x16, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcb,
				     0x0b, 0x68, 0x00, 0x0b, 0x68, 0x00, 0x0b, 0x68, 0x00,
				     0x0b, 0x68, 0x00, 0x0b, 0x68, 0x00, 0x0b, 0x68, 0x00,
				     0x0b, 0x68, 0x00, 0x0b, 0x68, 0x00, 0x0b, 0x68, 0x00,
				     0x0b, 0x68, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcc,
				     0x0b, 0x68, 0x00, 0x0b, 0x68, 0x00, 0x0b, 0x68, 0x00,
				     0x05, 0xb4, 0x00, 0x05, 0xb4, 0x00, 0x55, 0x12, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe8, 0x08, 0x90, 0x10, 0x25);

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 150);

	gpiod_set_value(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(sw43402_supplies), ctx->supplies);
}

static int sw43402_unprepare(struct drm_panel *panel)
{
	struct sw43402_panel *ctx = to_sw43402(panel);

	/*
	 * During system mem suspend while the display is still active (AOD /
	 * STATE_DOZE_SUSPEND), keep the panel rails, reset and GRAM alive so
	 * the command-mode OLED continues self-refreshing while DPU/DSI/SoC
	 * sleep. Normal display-off (PowerMode::kOff) happens outside system
	 * suspend and still performs the full ELVSS shutdown sequence below.
	 */
	if (ctx->in_system_suspend) {
		ctx->self_refresh = true;
		return 0;
	}

	ctx->panel_on = false;
	sw43402_update_latency(ctx);

	sw43402_power_off(ctx);

	return 0;
}

struct sw43402_mode_config {
	struct drm_display_mode mode;
	struct drm_dsc_config dsc;
};

/* Timings and DSC geometry from LG's SW43402 DV3.1/DV4.0 DRS tables. */
static const struct sw43402_mode_config sw43402_modes[] = {
	{
		.mode = {
			.clock = (1440 + 92 + 48 + 32) *
				 (2880 + 10 + 25 + 1) * 60 / 1000,
			.hdisplay = 1440,
			.hsync_start = 1440 + 92,
			.hsync_end = 1440 + 92 + 32,
			.htotal = 1440 + 92 + 48 + 32,
			.vdisplay = 2880,
			.vsync_start = 2880 + 10,
			.vsync_end = 2880 + 10 + 1,
			.vtotal = 2880 + 10 + 25 + 1,
			.width_mm = 68,
			.height_mm = 136,
		},
		.dsc = {
			.dsc_version_major = 1,
			.dsc_version_minor = 1,
			.pic_width = 1440,
			.pic_height = 2880,
			.slice_height = 16,
			.slice_width = 720,
			.slice_count = 2,
			.bits_per_component = 8,
			.bits_per_pixel = 8 << 4,
			.block_pred_enable = true,
		},
	}, {
		.mode = {
			.clock = (1080 + 92 + 168 + 32) *
				 (2160 + 730 + 25 + 1) * 60 / 1000,
			.hdisplay = 1080,
			.hsync_start = 1080 + 92,
			.hsync_end = 1080 + 92 + 32,
			.htotal = 1080 + 92 + 168 + 32,
			.vdisplay = 2160,
			.vsync_start = 2160 + 730,
			.vsync_end = 2160 + 730 + 1,
			.vtotal = 2160 + 730 + 25 + 1,
			.width_mm = 68,
			.height_mm = 136,
		},
		.dsc = {
			.dsc_version_major = 1,
			.dsc_version_minor = 1,
			.pic_width = 1080,
			.pic_height = 2160,
			.slice_height = 16,
			.slice_width = 540,
			.slice_count = 2,
			.bits_per_component = 8,
			.bits_per_pixel = 8 << 4,
			.block_pred_enable = true,
		},
	},
};

static const struct drm_dsc_config *
sw43402_get_mode_dsc_config(struct mipi_dsi_device *dsi,
			    const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sw43402_modes); i++)
		if (drm_mode_match(mode, &sw43402_modes[i].mode,
				   DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK |
				   DRM_MODE_MATCH_FLAGS))
			return &sw43402_modes[i].dsc;

	return NULL;
}

static int sw43402_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sw43402_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &sw43402_modes[i].mode);
		if (!mode)
			return i;

		mode->type = DRM_MODE_TYPE_DRIVER;
		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = 68;
	connector->display_info.height_mm = 136;

	return ARRAY_SIZE(sw43402_modes);
}


/*
 * Slider -> DBV curve, taken from LG's own joan lge,blmap table
 * (downstream dsi-panel-sw43402-dsc-qhd-cmd-dv4_0.dtsi, 512 entries).
 * LG ramps 27..239 over the bottom half of its slider (the top half is
 * HBM) and its shape compensates the panel: gentle at the bottom, steepest
 * in the upper middle. Resampled here onto a 256-step slider and rescaled
 * from the stock [27..239] window to this port's wider [6..255] one, so the
 * stock ramp feel survives our brighter max and dimmer min.
 */
#define SW43402_BLMAP_LEN	256
static const u8 sw43402_blmap[SW43402_BLMAP_LEN] = {
  3,	  6,	  7,	  7,	  8,	  9,	 10,	 11,
 13,	 14,	 14,	 15,	 15,	 17,	 17,	 19,
 21,	 22,	 24,	 24,	 25,	 26,	 27,	 28,
 30,	 31,	 32,	 32,	 34,	 35,	 35,	 36,
 37,	 38,	 40,	 40,	 41,	 41,	 42,	 42,
 44,	 44,	 45,	 45,	 46,	 47,	 47,	 48,
 49,	 51,	 52,	 53,	 55,	 56,	 58,	 58,
 60,	 60,	 61,	 62,	 64,	 66,	 67,	 69,
 70,	 73,	 73,	 74,	 76,	 78,	 81,	 83,
 84,	 86,	 87,	 89,	 90,	 91,	 93,	 94,
 96,	 98,	 98,	100,	101,	103,	103,	105,
107,	109,	111,	111,	113,	113,	114,	115,
117,	121,	121,	122,	122,	123,	124,	125,
127,	130,	132,	132,	134,	134,	135,	136,
138,	139,	140,	141,	143,	146,	146,	148,
149,	151,	153,	156,	159,	161,	166,	167,
168,	170,	170,	172,	172,	174,	174,	176,
177,	179,	180,	181,	182,	184,	186,	186,
188,	188,	189,	189,	192,	194,	196,	198,
200,	201,	201,	203,	206,	207,	207,	208,
211,	213,	214,	215,	216,	218,	219,	221,
222,	223,	225,	227,	228,	230,	230,	233,
233,	236,	236,	236,	236,	236,	236,	236,
236,	236,	236,	236,	236,	236,	236,	236,
236,	237,	237,	237,	237,	237,	237,	238,
239,	239,	239,	240,	240,	240,	240,	240,
241,	241,	241,	241,	241,	242,	242,	242,
242,	243,	243,	243,	243,	243,	243,	243,
244,	244,	244,	244,	246,	246,	246,	246,
247,	247,	247,	247,	247,	247,	247,	248,
249,	249,	249,	249,	250,	251,	251,	252,
253,	253,	253,	253,	254,	254,	254,	255,
};

/* Called before the SoC suspends with AOD showing: brighten the panel. */
static void sw43402_aod_boost(struct sw43402_panel *ctx)
{
	struct backlight_device *bl = ctx->base.backlight;
	unsigned int brightness, limit = READ_ONCE(aod_dbv);
	u8 dbv;

	if (!bl || !limit)
		return;

	mutex_lock(&bl->update_lock);
	brightness = backlight_get_brightness(bl);
	if (ctx->base.prepared && brightness &&
	    sw43402_blmap[min_t(unsigned int, brightness, 255)] < limit) {
		dbv = min_t(unsigned int, limit, SW43402_DBV_MAX);
		if (mipi_dsi_dcs_write(ctx->link,
				       MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				       &dbv, sizeof(dbv)) >= 0)
			ctx->boosted_level = brightness;
	}
	mutex_unlock(&bl->update_lock);
}

static int sw43402_backlight_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct sw43402_panel *ctx = mipi_dsi_get_drvdata(dsi);
	unsigned int brightness = backlight_get_brightness(bl);
	u8 dbv;
	int ret;

	/* drm_panel_disable() blanks the backlight before unprepare(). Keep the
	 * last AOD DBV while unprepare() preserves the panel in self-refresh.
	 */
	if (ctx->in_system_suspend && !brightness)
		return 0;

	/*
	 * drm_panel_enable() replays the stored level on resume. The panel
	 * stayed lit at the AOD DBV, so writing the dim doze level here would
	 * flash on every wakeup. A changed level still goes through.
	 */
	if (ctx->in_system_suspend && brightness == ctx->boosted_level)
		return 0;

	ctx->boosted_level = 0;

	/* No link yet; drm_panel_enable() sends the stored level */
	if (!ctx->base.prepared)
		return 0;

	if (!brightness)
		dbv = SW43402_DBV_OFF;
	else
		dbv = sw43402_blmap[min_t(unsigned int, brightness,
					  SW43402_BLMAP_LEN - 1)];

	/* One low-power WRDISBV command per update, matching Android. */
	ret = mipi_dsi_dcs_write(dsi, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				 &dbv, sizeof(dbv));

	return ret < 0 ? ret : 0;
}

static const struct backlight_ops sw43402_backlight_ops = {
	.update_status = sw43402_backlight_update_status,
};

static int sw43402_backlight_init(struct sw43402_panel *ctx)
{
	struct device *dev = &ctx->link->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = SW43402_DBV_MAX,
		.max_brightness = SW43402_DBV_MAX,
	};

	ctx->base.backlight = devm_backlight_device_register(dev, dev_name(dev),
							     dev, ctx->link,
							     &sw43402_backlight_ops,
							     &props);
	if (IS_ERR(ctx->base.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->base.backlight),
				     "Failed to register backlight\n");

	return 0;
}

static const struct drm_panel_funcs sw43402_funcs = {
	.prepare = sw43402_prepare,
	.unprepare = sw43402_unprepare,
	.get_modes = sw43402_get_modes,
};

/* Live panel status, to be read while the picture is stuck. */
static ssize_t panel_status_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	static const u8 regs[] = { 0x05, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f };
	struct sw43402_panel *ctx = dev_get_drvdata(dev);
	struct backlight_device *bl = ctx->base.backlight;
	int i, ret, len = 0;
	u8 val;

	mutex_lock(&bl->update_lock);
	if (!ctx->base.prepared) {
		mutex_unlock(&bl->update_lock);
		return sysfs_emit(buf, "off\n");
	}

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		val = 0;
		ret = mipi_dsi_dcs_read(ctx->link, regs[i], &val, 1);
		if (ret == 1)
			len += sysfs_emit_at(buf, len, "%02x: %02x\n",
					     regs[i], val);
		else
			len += sysfs_emit_at(buf, len, "%02x: error %d\n",
					     regs[i], ret);
	}
	mutex_unlock(&bl->update_lock);

	return len;
}
static DEVICE_ATTR_ADMIN_RO(panel_status);

static struct attribute *sw43402_attrs[] = {
	&dev_attr_panel_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(sw43402);

static int sw43402_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct sw43402_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, __typeof(*ctx), base,
				   &sw43402_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev,
					    ARRAY_SIZE(sw43402_supplies),
					    sw43402_supplies, &ctx->supplies);
	if (ret < 0)
		return ret;

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->link = dsi;
	ctx->aod_status = -1;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* Keep QHD preferred; the DSI host selects DSC geometry at mode commit. */
	ctx->dsc = sw43402_modes[0].dsc;
	dsi->dsc = &ctx->dsc;
	dsi->get_mode_dsc_config = sw43402_get_mode_dsc_config;

	ctx->base.prepare_prev_first = true;

	ret = sw43402_backlight_init(ctx);
	if (ret)
		return ret;

	cpu_latency_qos_add_request(&ctx->latency_req, PM_QOS_DEFAULT_VALUE);

	ctx->pm_nb.notifier_call = sw43402_pm_notifier;
	ret = register_pm_notifier(&ctx->pm_nb);
	if (ret) {
		cpu_latency_qos_remove_request(&ctx->latency_req);
		return dev_err_probe(dev, ret, "Failed to register PM notifier\n");
	}

	drm_panel_add(&ctx->base);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->base);
		unregister_pm_notifier(&ctx->pm_nb);
		cpu_latency_qos_remove_request(&ctx->latency_req);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void sw43402_remove(struct mipi_dsi_device *dsi)
{
	struct sw43402_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->base);
	unregister_pm_notifier(&ctx->pm_nb);
	cpu_latency_qos_remove_request(&ctx->latency_req);
}

static const struct of_device_id sw43402_of_match[] = {
	{ .compatible = "lg,sw43402" },
	{ }
};
MODULE_DEVICE_TABLE(of, sw43402_of_match);

static struct mipi_dsi_driver sw43402_driver = {
	.driver = {
		.name = "panel-lg-sw43402",
		.of_match_table = sw43402_of_match,
		.dev_groups = sw43402_groups,
	},
	.probe = sw43402_probe,
	.remove = sw43402_remove,
};
module_mipi_dsi_driver(sw43402_driver);

MODULE_DESCRIPTION("LG SW43402 DSC command-mode DSI panel driver");
MODULE_LICENSE("GPL");

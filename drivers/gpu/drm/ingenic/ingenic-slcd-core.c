// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * KMS driver for SLCD controller of Ingenic X1000 series SoCs
 *
 * Copyright (C) 2023-2024 SudoMaker, Ltd.
 * Author: Reimu NotMoe <reimu@sudomaker.com>
 *
 * The SLCDC of X1000 series SoCs does not work in the same way as the LCD
 * controller found in previous JZ series SoCs. It only supports "smart LCDs"
 * with 8080/6800 style parallel bus. So creating a new driver is more
 * logical.
 *
 * The SLCDC does contain a stripped down LCDC from previous JZ series SoCs,
 * but it's only used for DMA management and most original LCDC registers are
 * now useless, **despite their existence in the reference manual**
 * (X1000_PM.pdf). In terms of LCDC, it only contains one usable foreground
 * and DMA channel.
 *
 * PIO operations are usable as long as the clock is provided and SLCD
 * related registers are properly configured. There isn't a separate enable
 * register for the SLCD part. LCDCTRL.ENA only controls DMA operations, as
 * mentioned above.
 *
 * Pitfalls not mentioned in datasheets:
 *
 * - LCDCMD.FRM_EN is only effective in data descriptors (LCDCMD.CMD=0).
 *   For command descriptors (LCDCMD.CMD=1) it's always enabled.
 *
 * - LCDCMD<31:30> are only effective in data descriptors (LCDCMD.CMD=0).
 *   For command descriptors (LCDCMD.CMD=1) no interrupts will fire.
 *
 * - Descriptors must appear in pairs of command and data. e.g. cmd0->data0->
 *   cmd1->data1->cmd0->data0. Otherwise it will not work.
 *
 * - LCDCNUM (aka LCDCPOS<7:0>) actually denotes how many bytes (or maybe bus
 *   transfers, I don't have hardware to test in 16bit bus mode) that a
 *   command descriptor contains. So there is no need to "set it to 4 and
 *   send 0x2c2c2c2c".
 *
 * - MCFG_NEW.DTIMES will affect PIO operations. It must be 0 for PIO to work
 *   correctly (overflowed bits got stripped). Otherwise all bits in
 *   MDATA<23:0> will be sent each in the size of bus width, which is often
 *   undesired when sending commands.
 *
 * - 24bit compressed mode (LCDCPOS.BPP0=6) does not work.
 *
 * - TE waiting is still activated in PIO mode
 *
 * Notes:
 *
 * 1. On some controllers, changing the rotation (0x36) & window setting
 *    (0x2a & 0x2b) immediately after turning on the display would result in
 *    a blank screen and/or incorrect rotation being set. As a workaround, you
 *    can surround the rotation set commands with turn off display (0x28) and
 *    turn on display (0x29) commands in "rotate-sequence-x" properties.
 *
 * 2. If the image is completely broken in Xorg, check if your current display
 *    resolution is smaller than 320x200. This is a weird man-made restriction
 *    and you need to patch Xorg to remove it.
 *
 * ChangeLog:
 *
 * 2024-01-06: Fix RGB565 byte swap
 * 2024-04-11: Simplify colorspace selection & fix TE PIO bug
 * 2024-09-10: Examined Ingenic's old 3.10 kernel source and confirmed the
 *             absence of FG1
 */

#include "slcd-private.h"

#include <linux/regmap.h>

/* Fallback PIO clock (4.6875 MHz) when the DT property is absent. */
#define INGENIC_SLCD_DEFAULT_PIO_CLK_HZ	4687500
/* Default reported frame rate when the DT property is absent. */
#define INGENIC_SLCD_DEFAULT_FPS	60
/* Default panel memory-write command (MIPI DCS 0x2c). */
#define INGENIC_SLCD_CMD_MEMORY_WRITE	0x2c
/* Settle delay after panel reset, before the init sequence runs. */
#define INGENIC_SLCD_PANEL_INIT_DELAY_MS	1000
/* Delay before retrying the initial fbdev hotplug event. */
#define INGENIC_SLCD_HOTPLUG_DELAY_MS	1000
/* Valid panel dimensions: 32..1024 pixels, aligned to 4. */
#define INGENIC_SLCD_DIM_MIN		32
#define INGENIC_SLCD_DIM_MAX		1024
#define INGENIC_SLCD_DIM_ALIGN		4
/* DRM mode-config limits for the display pipe. */
#define INGENIC_SLCD_MODE_MIN_DIM	16

static void ingenic_slcd_hotplug_work(struct work_struct *work);

static const struct regmap_config ingenic_slcd_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
};

DEFINE_DRM_GEM_FOPS(ingenic_slcd_fops);

static const struct drm_driver ingenic_slcd_driver_data = {
	.driver_features	= DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name			= "r2-drm",
	.desc			= "DRM module for Ingenic X1000 SLCD controller",
	.date			= "20240411",
	.major			= 1,
	.minor			= 1,
	.patchlevel		= 0,
	.fops			= &ingenic_slcd_fops,
	DRM_GEM_SHMEM_DRIVER_OPS,
};

static void __maybe_unused ingenic_slcd_release_rmem(void *d)
{
	of_reserved_mem_device_release(d);
}

/*
 * Full-frame transaction modelled on the Rockbox X1000 LCD driver, which is
 * a known-working DMA implementation for this controller:
 *
 *   - the descriptor chain must begin with a command descriptor (a dummy one
 *     with CNUM=0 is valid), otherwise the engine advances but transmits
 *     nothing;
 *   - startup order is DMA_MODE|DMA_START, wait BUSY, DMA_TX_EN, clear STATE,
 *     load DA0, then ENABLE;
 *   - each later frame is a single DMA_MODE|DMA_START after EOF/drain.
 *
 * All waits are bounded and every failure stops the engine.
 */

/* returns 0 if the property is not present */
static u32 ingenic_slcd_property_value(struct device *dev, const char *propname)
{
	u32 val = 0;
	int ret;

	ret = device_property_read_u32(dev, propname, &val);
	if (ret == 0) {
		dev_info(dev, "%s: %s = %u\n", __func__, propname, val);
	}

	return val;
}

static struct drm_display_mode
ingenic_slcd_display_mode(u16 width, u16 height, u16 fps, const char *tag)
{
	struct drm_display_mode mode = { SIMPLEDRM_MODE(width, height) };

	/* kHz */
	mode.clock = mode.hdisplay * mode.vdisplay * fps / 1000;

	snprintf(mode.name, DRM_DISPLAY_MODE_LEN, "%dx%d%s",
		 mode.hdisplay, mode.vdisplay, tag);

	return mode;
}

static struct gpio_desc *
ingenic_slcd_request_gpio(struct ingenic_slcd_drm *priv, const char *id)
{
	struct gpio_desc *ret;

	ret = devm_gpiod_get_optional(priv->dev, id, GPIOD_OUT_HIGH);
	if (IS_ERR(ret)) {
		dev_err_probe(priv->dev, PTR_ERR(ret),
			      "Failed to get GPIO '%s'\n", id);
		return NULL;
	}
	if (!ret) {
		dev_info(priv->dev, "GPIO '%s' is unspecified\n", id);
	}

	return ret;
}

static int ingenic_slcd_properties_load_examine(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;
	struct ingenic_slcd_display *disp = &priv->disp;
	struct device *dev = priv->dev;
	unsigned int vals[2];
	int ret;
	int i;

	if (!dev_fwnode(dev)) {
		dev_err(dev, "Missing device tree properties\n");
		return -EINVAL;
	}

	disp->width = ingenic_slcd_property_value(dev, "ingenic,width");
	disp->height = ingenic_slcd_property_value(dev, "ingenic,height");

	vals[0] = disp->width;
	vals[1] = disp->height;

	for (i = 0; i < ARRAY_SIZE(vals); i++) {
		unsigned int val = vals[i];

		if (val < INGENIC_SLCD_DIM_MIN ||
		    val > INGENIC_SLCD_DIM_MAX ||
		    val % INGENIC_SLCD_DIM_ALIGN) {
			dev_err(dev,
				"width/height must be 32..1024 (x4)\n");
			return -EINVAL;
		}
	}

	disp->buswidth = ingenic_slcd_property_value(dev, "ingenic,bus-width");

	switch (disp->buswidth) {
	case 8:
	case 16: {
		break;
	}
	default: {
		dev_err(dev, "bus width must be 8 or 16\n");
		return -EINVAL;
	}
	}

	disp->bpp_vram = ingenic_slcd_property_value(dev, "ingenic,bpp-vram");

	switch (disp->bpp_vram) {
	case 16: {
		priv->format = drm_format_info(DRM_FORMAT_RGB565);
		rt_data->pitch = disp->width * 2;
		break;
	}
	case 32: {
		priv->format = drm_format_info(DRM_FORMAT_XRGB8888);
		rt_data->pitch = disp->width * 4;
		break;
	}
	default: {
		dev_err(dev, "bpp-vram must be 16 (RGB565) or 32 (XRGB8888)\n");
		return -EINVAL;
	}
	}

	disp->bpp_panel = ingenic_slcd_property_value(dev, "ingenic,bpp-panel");

	switch (disp->bpp_panel) {
	case 8: {
		rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_1;
		break;
	}
	case 16: {
		if (disp->buswidth == 16) {
			rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_1;
		} else {
			rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_2;
		}
		break;
	}
	case 24: {
		if (disp->buswidth == 16) {
			rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_2;
		} else {
			rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_3;
		}
		break;
	}
	default: {
		dev_err(dev, "bpp-panel must be 8, 16 or 24\n");
		return -EINVAL;
	}
	}

	disp->reported_fps =
		ingenic_slcd_property_value(dev, "ingenic,reported-fps");

	if (!disp->reported_fps) {
		disp->reported_fps = INGENIC_SLCD_DEFAULT_FPS;
	}

	disp->use_te = device_property_read_bool(dev, "ingenic,use-te");
	disp->bus_speed_advantage =
		device_property_read_bool(dev, "ingenic,bus-speed-advantage");
	disp->bootloader_init =
		device_property_read_bool(dev, "ingenic,bootloader-init");
	disp->use_pio = device_property_read_bool(dev, "ingenic,use-pio");
	disp->clkply_active_rising =
		device_property_read_bool(dev, "ingenic,clkply-active-rising");
	disp->fmt_conv = device_property_read_bool(dev, "ingenic,fmt-conv");
	disp->cs_active_high =
		device_property_read_bool(dev, "ingenic,cs-active-high");
	disp->wr_active_high =
		device_property_read_bool(dev, "ingenic,wr-active-high");
	disp->dc_command_high =
		device_property_read_bool(dev, "ingenic,dc-command-high");

	disp->bus_max_speed =
		ingenic_slcd_property_value(dev, "ingenic,bus-max-speed");
	disp->pio_clock =
		ingenic_slcd_property_value(dev, "ingenic,pio-clock");
	disp->pio_rotation =
		ingenic_slcd_property_value(dev, "ingenic,pio-rotation");

	/*
	 * Sequence format:
	 * 0 - (default) no conversion, clipped to bus width;
	 * 1 - 16-bit to 2x8-bit, big endian;
	 * 2 - 16-bit to 2x8-bit, little endian.
	 */
	disp->sequence_format =
		ingenic_slcd_property_value(dev, "ingenic,sequence-format");

	ret = ingenic_slcd_sequence_parse(dev, "hiby,init-sequence",
					  &disp->init_sequence);
	if (ret) {
		return ret;
	}
	ret = ingenic_slcd_sequence_parse(dev, "hiby,sleep-sequence",
					  &disp->sleep_sequence);
	if (ret) {
		return ret;
	}
	ret = ingenic_slcd_sequence_parse(dev, "hiby,resume-sequence",
					  &disp->resume_sequence);
	if (ret) {
		return ret;
	}
	ret = ingenic_slcd_sequence_parse(dev, "hiby,enable-sequence",
					  &disp->enable_sequence);
	if (ret) {
		return ret;
	}
	ret = ingenic_slcd_sequence_parse(dev, "hiby,disable-sequence",
					  &disp->disable_sequence);
	if (ret) {
		return ret;
	}
	ret = ingenic_slcd_sequence_parse(dev, "hiby,write-sequence",
					  &disp->write_sequence);
	if (ret) {
		return ret;
	}

	disp->write_cmd = INGENIC_SLCD_CMD_MEMORY_WRITE;
	if (disp->write_sequence.count > 0 &&
	    disp->write_sequence.steps[0].op == INGENIC_SLCD_STEP_CMD16) {
		disp->write_cmd = disp->write_sequence.steps[0].value;
	}

	/*
	 * Change FPS a little bit to prevent 180 and 270 get discarded by the
	 * arrogant drm internals.
	 */
	priv->mode[0] = ingenic_slcd_display_mode(disp->width, disp->height,
						  disp->reported_fps - 1,
						  "_0");
	priv->mode[1] = ingenic_slcd_display_mode(disp->height, disp->width,
						  disp->reported_fps - 1,
						  "_90");
	priv->mode[2] = ingenic_slcd_display_mode(disp->width, disp->height,
						  disp->reported_fps + 1,
						  "_180");
	priv->mode[3] = ingenic_slcd_display_mode(disp->height, disp->width,
						  disp->reported_fps + 1,
						  "_270");

	disp->gpio_reset = ingenic_slcd_request_gpio(priv, "reset");
	disp->gpio_rd = ingenic_slcd_request_gpio(priv, "rd");

	return 0;
}

static int ingenic_slcd_configure_hardware(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;
	struct ingenic_slcd_display *disp = &priv->disp;
	unsigned long clk_rate;
	u32 mcfg, mctrl, mcfg_new, cfg, vat;
	int ret;

	/*
	 * The driver owns one reference to the LCD clock for the lifetime of
	 * the device.  This balances unbind/suspend/resume.
	 */
	ret = clk_prepare_enable(priv->clk_lcd);
	if (ret) {
		dev_err(priv->dev, "Unable to start SLCDC clock\n");
		return ret;
	}

	if (disp->bootloader_init) {
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_NOT_USE_TE,
				   JZ_SLCD_MCTRL_NOT_USE_TE);
		priv->rt_data.in_dma_mode = true;
		priv->rt_data.dma_running = true;
		dev_info(priv->dev, "using bootloader panel init\n");
		return 0;
	}

	clk_rate = disp->pio_clock ?
		disp->pio_clock : INGENIC_SLCD_DEFAULT_PIO_CLK_HZ;
	ingenic_slcd_set_clock_rate(priv, clk_rate, "init");

	ingenic_slcd_quick_disable(priv);
	ingenic_slcd_poll_busy(priv);
	regmap_write(priv->map, JZ_REG_LCD_STATE, 0);

	cfg = JZ_LCD_CFG_PSM;
	if (disp->use_te) {
		/* Bit 17 is the TE enable in the vendor reference. */
		cfg |= BIT(17);
	}
	/* VAT packs width in the upper half and height in the lower half. */
	vat = (disp->width << 16) | disp->height;

	regmap_write(priv->map, JZ_REG_LCD_CFG, cfg);
	regmap_write(priv->map, JZ_REG_LCD_VAT, vat);
	regmap_write(priv->map, JZ_REG_LCD_DAH, disp->width);
	regmap_write(priv->map, JZ_REG_LCD_DAV, disp->height);
	regmap_write(priv->map, JZ_REG_LCD_HSYNC, 0);
	regmap_write(priv->map, JZ_REG_LCD_VSYNC, 0);

	switch (disp->buswidth) {
	case 8: {
		mcfg = JZ_SLCD_MCFG_CWIDTH_8;
		break;
	}
	default: {
		mcfg = JZ_SLCD_MCFG_CWIDTH_16_9;
		break;
	}
	}

	/*
	 * Legacy MCFG polarity bits: 15 = clock, 16 = chip select,
	 * 17 = data/command. The register header does not name them.
	 */
	if (disp->cs_active_high) {
		mcfg |= BIT(16);
	}
	if (disp->dc_command_high) {
		mcfg |= BIT(17);
	}
	if (disp->clkply_active_rising) {
		mcfg |= BIT(15);
	}

	switch (disp->buswidth) {
	case 8: {
		mcfg_new = JZ_SLCD_MCFGNEW_DWIDTH_8;
		break;
	}
	default: {
		mcfg_new = JZ_SLCD_MCFGNEW_DWIDTH_16;
		break;
	}
	}

	mcfg_new |= rt_data->dtimes_dma;
	if (disp->cs_active_high) {
		mcfg_new |= JZ_SLCD_MCFGNEW_CSPOL;
	}
	if (disp->wr_active_high) {
		mcfg_new |= JZ_SLCD_MCFGNEW_6800_MD;
	}
	if (disp->dc_command_high) {
		mcfg_new |= JZ_SLCD_MCFGNEW_RSPOL;
	}
	if (disp->fmt_conv) {
		mcfg_new |= JZ_SLCD_MCFGNEW_FMT_CONV;
	}
	mctrl = JZ_SLCD_MCTRL_NOT_USE_TE | JZ_SLCD_MCTRL_NEW_MODE;
	if (disp->bus_speed_advantage) {
		mctrl |= JZ_SLCD_MCTRL_FAST_MODE;
	}
	if (disp->use_te) {
		mctrl &= ~JZ_SLCD_MCTRL_NOT_USE_TE;
	}

	regmap_write(priv->map, JZ_REG_SLCD_MCFG, mcfg);
	regmap_write(priv->map, JZ_REG_SLCD_MCTRL, mctrl);
	regmap_write(priv->map, JZ_REG_SLCD_MCFG_NEW, mcfg_new);
	regmap_write(priv->map, JZ_REG_SLCD_WTIME, 0);
	regmap_write(priv->map, JZ_REG_SLCD_TASH, 0);

	ingenic_slcd_quick_enable(priv);
	ingenic_slcd_reset_panel(priv);
	msleep(INGENIC_SLCD_PANEL_INIT_DELAY_MS);
	ingenic_slcd_sequence_execute(priv, &disp->init_sequence);

	regmap_update_bits(priv->map, JZ_REG_LCD_CTRL, JZ_LCD_CTRL_BURST_MASK,
			   JZ_LCD_CTRL_BURST_64);
	/*
	 * The controller may start from the chain as soon as it is enabled;
	 * point the data descriptor at a valid, zeroed buffer.
	 */
	ingenic_slcd_update_hwdesc_fb_phys(priv, priv->dma_src_dma);
	ingenic_slcd_controller_enable(priv);
	dev_info(priv->dev,
		 "hw init: cfg=%08x vat=%08x mcfg=%08x mctrl=%08x mcfg_new=%08x\n",
		 cfg, vat, mcfg, mctrl, mcfg_new);
	return 0;
}

/* Native XRGB8888 (masked to RGB888) over PIO. */

/* Build the exact word stream PIO would emit, for the DMA source. */

static ssize_t ingenic_slcd_sysfs_set_pio_fill(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err) {
		return err;
	}

	err = ingenic_slcd_pio_fill(priv, (u32)val);
	if (err) {
		return err;
	}

	return count;
}

static ssize_t ingenic_slcd_sysfs_set_pio_rotation(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err) {
		return err;
	}
	if (val % 90 || val >= 360) {
		return -EINVAL;
	}
	priv->disp.pio_rotation = val;
	return count;
}

static ssize_t ingenic_slcd_sysfs_show_pio_rotation(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%u\n", priv->disp.pio_rotation);
}

static ssize_t ingenic_slcd_sysfs_set_tx_mode(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err) {
		return err;
	}
	if (val > 1) {
		return -EINVAL;
	}
	priv->disp.use_pio = val;
	return count;
}

static ssize_t ingenic_slcd_sysfs_show_tx_mode(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%u\n", priv->disp.use_pio ? 1 : 0);
}

static ssize_t ingenic_slcd_sysfs_show_gpio(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	struct ingenic_slcd_display *disp = &priv->disp;

	return sprintf(buf, "reset=%d rd=%d\n",
		disp->gpio_reset ? gpiod_get_value(disp->gpio_reset) : -1,
		disp->gpio_rd ? gpiod_get_value(disp->gpio_rd) : -1);
}

static ssize_t ingenic_slcd_sysfs_show_tx_stats(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;
	unsigned long flags;
	u64 frames, prep_total, tx_total, total_total, n;
	u64 eof_ok, eof_timeouts, eof_early, noop;
	u64 cache_hits, cache_misses, cache_evict;
	u32 last_prepare, last_tx, last_total;
	u32 prep_vmap, prep_loop, prep_sync, eof_us;
	u32 damage_clips, damage_rects, damage_area, damage_mode;
	int completion_mode, panel_sync, idle_gate, display_asleep;

	spin_lock_irqsave(&rt->stat_lock, flags);
	frames = rt->stat_frames;
	prep_total = rt->stat_prepare_us;
	tx_total = rt->stat_tx_us;
	total_total = rt->stat_total_us;
	last_prepare = rt->stat_last_prepare_us;
	last_tx = rt->stat_last_tx_us;
	last_total = rt->stat_last_total_us;
	prep_vmap = rt->stat_prep_vmap_us;
	prep_loop = rt->stat_prep_loop_us;
	prep_sync = rt->stat_prep_sync_us;
	completion_mode = rt->completion_mode;
	eof_ok = rt->stat_eof_ok;
	eof_timeouts = rt->stat_eof_timeouts;
	eof_early = rt->stat_eof_early;
	eof_us = rt->stat_eof_us;
	panel_sync = rt->panel_sync;
	damage_clips = rt->stat_damage_clips;
	damage_rects = rt->stat_damage_rects;
	damage_area = rt->stat_damage_area;
	damage_mode = rt->stat_damage_mode;
	noop = rt->stat_noop;
	idle_gate = rt->idle_gate;
	cache_hits = rt->stat_cache_hits;
	cache_misses = rt->stat_cache_misses;
	cache_evict = rt->stat_cache_evict;
	display_asleep = rt->display_asleep;
	spin_unlock_irqrestore(&rt->stat_lock, flags);

	n = frames ? frames : 1;

	return sprintf(buf,
		"frames=%llu\n"
		"last_prepare_us=%u\n"
		"last_tx_us=%u\n"
		"last_total_us=%u\n"
		"avg_prepare_us=%llu\n"
		"avg_tx_us=%llu\n"
		"avg_total_us=%llu\n"
		"prep_vmap_us=%u\n"
		"prep_loop_us=%u\n"
		"prep_sync_us=%u\n"
		"completion_mode=%d\n"
		"eof_ok=%llu\n"
		"eof_timeouts=%llu\n"
		"eof_early=%llu\n"
		"eof_us=%u\n"
		"panel_sync=%d\n"
		"damage_clips=%u\n"
		"damage_rects=%u\n"
		"damage_area=%u\n"
		"damage_mode=%u\n"
		"noop=%llu\n"
		"idle_gate=%d\n"
		"cache_hits=%llu\n"
		"cache_misses=%llu\n"
		"cache_evict=%llu\n"
		"display_asleep=%d\n",
		frames,
		last_prepare, last_tx, last_total,
		div_u64(prep_total, n),
		div_u64(tx_total, n),
		div_u64(total_total, n),
		prep_vmap, prep_loop, prep_sync,
		completion_mode,
		eof_ok,
		eof_timeouts,
		eof_early,
		eof_us,
		panel_sync,
		damage_clips, damage_rects, damage_area, damage_mode,
		noop,
		idle_gate,
		cache_hits,
		cache_misses,
		cache_evict,
		display_asleep);
}

static ssize_t ingenic_slcd_sysfs_show_completion_mode(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", priv->rt_data.completion_mode);
}

static ssize_t ingenic_slcd_sysfs_set_completion_mode(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err) {
		return err;
	}
	if (val > 1) {
		return -EINVAL;
	}
	priv->rt_data.completion_mode = val;
	return count;
}

static ssize_t ingenic_slcd_sysfs_show_idle_gate(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", priv->rt_data.idle_gate);
}

static ssize_t ingenic_slcd_sysfs_set_idle_gate(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err) {
		return err;
	}
	if (val > 1) {
		return -EINVAL;
	}
	priv->rt_data.idle_gate = val;
	if (!val) {
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_GATE_MASK, 0);
	}
	return count;
}

static ssize_t ingenic_slcd_sysfs_show_panel_power(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", priv->rt_data.display_asleep ? 0 : 1);
}

static ssize_t ingenic_slcd_sysfs_set_panel_power(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err) {
		return err;
	}
	if (val > 1) {
		return -EINVAL;
	}

	mutex_lock(&priv->tx_lock);
	if (!val && !rt->display_asleep && priv->disp.sleep_sequence.count) {
		ingenic_slcd_dma_pause(priv);
		ingenic_slcd_sequence_execute(priv, &priv->disp.sleep_sequence);
		rt->display_asleep = true;
		rt->dma_src_valid = false;
		rt->panel_sync = false;
	} else if (val && rt->display_asleep &&
		   priv->disp.resume_sequence.count) {
		ingenic_slcd_sequence_execute(priv,
					      &priv->disp.resume_sequence);
		rt->display_asleep = false;
		rt->dma_src_valid = false;
		rt->panel_sync = false;
	}
	mutex_unlock(&priv->tx_lock);
	return count;
}

static struct device_attribute dev_attr_gpio_state =
	__ATTR(gpio_state, 0444, ingenic_slcd_sysfs_show_gpio, NULL);
static struct device_attribute dev_attr_pio_fill =
	__ATTR(pio_fill, 0200, NULL, ingenic_slcd_sysfs_set_pio_fill);
static struct device_attribute dev_attr_tx_mode =
	__ATTR(tx_mode, 0644,
	       ingenic_slcd_sysfs_show_tx_mode,
	       ingenic_slcd_sysfs_set_tx_mode);
static struct device_attribute dev_attr_pio_rotation =
	__ATTR(pio_rotation, 0644,
	       ingenic_slcd_sysfs_show_pio_rotation,
	       ingenic_slcd_sysfs_set_pio_rotation);
static struct device_attribute dev_attr_tx_stats =
	__ATTR(tx_stats, 0444, ingenic_slcd_sysfs_show_tx_stats, NULL);
static struct device_attribute dev_attr_completion_mode =
	__ATTR(completion_mode, 0644,
	       ingenic_slcd_sysfs_show_completion_mode,
	       ingenic_slcd_sysfs_set_completion_mode);
static struct device_attribute dev_attr_idle_gate =
	__ATTR(idle_gate, 0644,
	       ingenic_slcd_sysfs_show_idle_gate,
	       ingenic_slcd_sysfs_set_idle_gate);
static struct device_attribute dev_attr_panel_power =
	__ATTR(panel_power, 0644,
	       ingenic_slcd_sysfs_show_panel_power,
	       ingenic_slcd_sysfs_set_panel_power);

static struct attribute *ingenic_slcd_device_attrs[] = {
	&dev_attr_gpio_state.attr,
	&dev_attr_pio_fill.attr,
	&dev_attr_tx_mode.attr,
	&dev_attr_pio_rotation.attr,
	&dev_attr_tx_stats.attr,
	&dev_attr_completion_mode.attr,
	&dev_attr_idle_gate.attr,
	&dev_attr_panel_power.attr,
	NULL,
};

static const struct attribute_group ingenic_slcd_device_attr_group = {
	.attrs = ingenic_slcd_device_attrs,
};

static const u64 ingenic_slcd_format_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static int
ingenic_slcd_connector_helper_get_modes(struct drm_connector *connector)
{
	struct ingenic_slcd_drm *priv = drm_device_get_priv(connector->dev);
	struct drm_display_mode *mode;
	int i;

	for (i = 0; i < ARRAY_SIZE(priv->mode); i++) {
		mode = drm_mode_duplicate(connector->dev, &priv->mode[i]);
		if (!mode) {
			break;
		}

		if (!mode->name[0]) {
			drm_mode_set_name(mode);
		}

		if (i == 0) {
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		}

		drm_mode_probed_add(connector, mode);
	}

	return i;
}

static const struct drm_connector_helper_funcs
ingenic_slcd_connector_helper_funcs = {
	.get_modes = ingenic_slcd_connector_helper_get_modes,
};

static const struct drm_connector_funcs ingenic_slcd_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static enum drm_mode_status
ingenic_slcd_simple_display_pipe_mode_valid(
		struct drm_simple_display_pipe *pipe,
		const struct drm_display_mode *mode)
{
	struct ingenic_slcd_drm *priv = drm_device_get_priv(pipe->crtc.dev);
	struct drm_display_mode *pmode;
	int i;

	for (i = 0; i < ARRAY_SIZE(priv->mode); i++) {
		pmode = &priv->mode[i];

		if (mode->hdisplay == pmode->hdisplay &&
		    mode->vdisplay == pmode->vdisplay &&
		    mode->clock == pmode->clock) {
			return MODE_OK;
		}
	}

	return MODE_PANEL;
}

static void
ingenic_slcd_process_crtc_vblank_event(struct drm_crtc *crtc)
{
	struct drm_crtc_state *crtc_state = crtc->state;
	struct drm_pending_vblank_event *vb_event = crtc_state->event;

	if (vb_event) {
		crtc_state->event = NULL;

		spin_lock_irq(&crtc->dev->event_lock);
		if (crtc->state->active && drm_crtc_vblank_get(crtc) == 0) {
			drm_crtc_arm_vblank_event(crtc, vb_event);
		} else {
			drm_crtc_send_vblank_event(crtc, vb_event);
		}
		spin_unlock_irq(&crtc->dev->event_lock);
	}
}

static void
ingenic_slcd_simple_display_pipe_enable(struct drm_simple_display_pipe *pipe,
					struct drm_crtc_state *crtc_state,
					struct drm_plane_state *plane_state)
{
	struct drm_display_mode *mode = &crtc_state->mode;
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_device *dev = crtc->dev;
	struct ingenic_slcd_drm *priv = drm_device_get_priv(dev);
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;
	dma_addr_t dst = 0;

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_GATE_MASK, 0);
	rt_data->dma_src_valid = false;
	rt_data->panel_sync = false;

	if (rt_data->display_asleep) {
		ingenic_slcd_sequence_execute(priv,
					      &priv->disp.resume_sequence);
		rt_data->display_asleep = false;
	}

	drm_crtc_vblank_on(crtc);

	x1000_slcdc_debug(priv->dev,
			  "display enabled, fb addr: 0x%08x, mode name: %s\n",
			  dst, mode->name);
}

static void
ingenic_slcd_simple_display_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_device *dev = crtc->dev;
	struct ingenic_slcd_drm *priv = drm_device_get_priv(dev);
	struct drm_crtc_state *crtc_state = crtc->state;
	struct drm_pending_vblank_event *vb_event = crtc_state->event;

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_GATE_MASK, 0);
	priv->rt_data.dma_src_valid = false;
	priv->rt_data.panel_sync = false;

	drm_crtc_vblank_off(crtc);

	if (vb_event) {
		crtc_state->event = NULL;
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, vb_event);
		spin_unlock_irq(&crtc->dev->event_lock);
	}

	ingenic_slcd_dma_pause(priv);
	ingenic_slcd_sequence_execute(priv, &priv->disp.disable_sequence);

	if (!priv->rt_data.display_asleep && priv->disp.sleep_sequence.count) {
		ingenic_slcd_dma_pause(priv);
		ingenic_slcd_sequence_execute(priv, &priv->disp.sleep_sequence);
		priv->rt_data.display_asleep = true;
	}

	x1000_slcdc_debug(priv->dev, "display disabled\n");
}

static void
ingenic_slcd_simple_display_pipe_update(struct drm_simple_display_pipe *pipe,
				     struct drm_plane_state *old_plane_state)
{
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_device *dev = crtc->dev;
	struct ingenic_slcd_drm *priv = drm_device_get_priv(dev);
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;
	struct drm_plane_state *plane_state = pipe->plane.state;
	struct drm_framebuffer *fb = plane_state->fb;

	if (!fb) {
		ingenic_slcd_process_crtc_vblank_event(crtc);
		return;
	}

	if (priv->disp.use_pio) {
		if (ingenic_slcd_copy_framebuffer(priv, fb)) {
			dev_err_once(priv->dev, "framebuffer copy failed\n");
			goto event;
		}
		ingenic_slcd_update_hwdesc_fb_phys(priv, priv->frame_dma);
		if (ingenic_slcd_pio_frame(priv)) {
			rt_data->panel_sync = false;
			dev_warn_ratelimited(priv->dev, "pio frame failed\n");
		} else {
			rt_data->panel_sync = true;
		}
		goto event;
	}

	{
		struct drm_rect rects[INGENIC_SLCD_MAX_DAMAGE_RECTS];
		const struct drm_rect *dmg;
		unsigned int nrects = 0;
		bool no_damage = false;
		u32 prep_us, tx_us, tot_us;
		unsigned long stat_flags;
		u64 t0, t1, t2, t3;

		if (!rt_data->dma_src_valid || !old_plane_state) {
			dmg = NULL;
			rt_data->stat_damage_clips = 0;
			rt_data->stat_damage_rects = 1;
			rt_data->stat_damage_area =
				priv->disp.width * priv->disp.height;
			rt_data->stat_damage_mode = 0;
		} else {
			nrects = ingenic_slcd_collect_damage(priv,
							     old_plane_state,
							     plane_state, rects,
							     &no_damage);
			if (nrects) {
				dmg = rects;
			} else if (no_damage && rt_data->panel_sync) {
				spin_lock(&rt_data->stat_lock);
				rt_data->stat_noop++;
				spin_unlock(&rt_data->stat_lock);
				goto event;
			} else {
				dmg = NULL;
				rt_data->stat_damage_rects = 1;
				rt_data->stat_damage_area =
					priv->disp.width * priv->disp.height;
				rt_data->stat_damage_mode = 0;
			}
		}

		t0 = ktime_get_ns();
		if (ingenic_slcd_prepare_dma_from_fb(priv, fb, dmg,
						     dmg ? nrects : 0)) {
			if (ingenic_slcd_copy_framebuffer(priv, fb) ||
			    ingenic_slcd_prepare_dma_source(priv)) {
				dev_err_once(priv->dev,
					     "framebuffer prep failed\n");
				goto event;
			}
		}
		rt_data->dma_src_valid = true;
		t1 = ktime_get_ns();
		ingenic_slcd_update_hwdesc_fb_phys(priv, priv->dma_src_dma);
		if (ingenic_slcd_run_transaction(priv)) {
			rt_data->panel_sync = false;
			dev_warn_ratelimited(priv->dev,
					     "tx: frame not synchronized\n");
		} else {
			rt_data->panel_sync = true;
		}
		t2 = ktime_get_ns();
		ingenic_slcd_process_crtc_vblank_event(crtc);
		t3 = ktime_get_ns();

		prep_us = (u32)(t1 - t0) / NSEC_PER_USEC;
		tx_us = (u32)(t2 - t1) / NSEC_PER_USEC;
		tot_us = (u32)(t3 - t0) / NSEC_PER_USEC;
		spin_lock_irqsave(&rt_data->stat_lock, stat_flags);
		rt_data->stat_frames++;
		rt_data->stat_prepare_us += prep_us;
		rt_data->stat_tx_us += tx_us;
		rt_data->stat_total_us += tot_us;
		rt_data->stat_last_prepare_us = prep_us;
		rt_data->stat_last_tx_us = tx_us;
		rt_data->stat_last_total_us = tot_us;
		spin_unlock_irqrestore(&rt_data->stat_lock, stat_flags);
		return;
	}

event:
	ingenic_slcd_process_crtc_vblank_event(crtc);
}

static int
ingenic_slcd_simple_display_pipe_enable_vblank(
		struct drm_simple_display_pipe *pipe)
{
	/*
	 * PIO frames complete synchronously in .update(). There is no
	 * hardware vblank the atomic helper can wait on, so refuse vblank
	 * gets; the pending event is then sent directly.
	 */
	return -EINVAL;
}

static void
ingenic_slcd_simple_display_pipe_disable_vblank(
		struct drm_simple_display_pipe *pipe)
{
	struct ingenic_slcd_drm *priv = drm_device_get_priv(pipe->crtc.dev);

	regmap_update_bits(priv->map, JZ_REG_LCD_CTRL,
			   JZ_LCD_CTRL_EOF_IRQ, 0);
	regmap_update_bits(priv->map, JZ_REG_LCD_STATE,
			   JZ_LCD_STATE_EOF_IRQ, 0);

	x1000_slcdc_debug(priv->dev, "HW VSYNC disabled\n");
}

static const struct drm_simple_display_pipe_funcs
ingenic_slcd_simple_display_pipe_funcs = {
	.mode_valid = ingenic_slcd_simple_display_pipe_mode_valid,
	.enable = ingenic_slcd_simple_display_pipe_enable,
	.disable = ingenic_slcd_simple_display_pipe_disable,
	.update = ingenic_slcd_simple_display_pipe_update,
	.enable_vblank = ingenic_slcd_simple_display_pipe_enable_vblank,
	.disable_vblank = ingenic_slcd_simple_display_pipe_disable_vblank,
};

static const struct drm_mode_config_funcs ingenic_slcd_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const struct drm_mode_config_helper_funcs
ingenic_slcd_mode_config_helpers = {
	/*
	 * Using this function is necessary to commit atomic updates
	 * that need the CRTC to be enabled before a commit, as is
	 * the case with e.g. DSI displays.
	 */
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

static int ingenic_slcd_init_modeset(struct ingenic_slcd_drm *priv)
{
	struct drm_simple_display_pipe *pipe = &priv->pipe;
	struct ingenic_slcd_display *disp = &priv->disp;
	struct drm_connector *connector = &priv->connector;
	struct drm_device *drm = &priv->drm;
	struct device *dev = priv->dev;
	u32 format = priv->format->format;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret) {
		dev_err(dev, "drmm_mode_config_init() failed: %d\n", ret);
		return ret;
	}

	drm->mode_config.min_width = INGENIC_SLCD_MODE_MIN_DIM;
	drm->mode_config.max_width = INGENIC_SLCD_DIM_MAX;
	drm->mode_config.min_height = INGENIC_SLCD_MODE_MIN_DIM;
	drm->mode_config.max_height = INGENIC_SLCD_DIM_MAX;
	drm->mode_config.preferred_depth = priv->format->cpp[0] * 8;
	drm->mode_config.funcs = &ingenic_slcd_mode_config_funcs;
	drm->mode_config.helper_private = &ingenic_slcd_mode_config_helpers;

	ret = drm_connector_init(drm, connector, &ingenic_slcd_connector_funcs,
				 DRM_MODE_CONNECTOR_DPI);
	if (ret) {
		dev_err(dev, "drm_connector_init() failed: %d\n", ret);
		return ret;
	}

	drm_connector_helper_add(connector,
				 &ingenic_slcd_connector_helper_funcs);
	drm_connector_set_panel_orientation_with_quirk(
		connector, DRM_MODE_PANEL_ORIENTATION_UNKNOWN,
		disp->width, disp->height);

	ret = drm_simple_display_pipe_init(
		drm, pipe, &ingenic_slcd_simple_display_pipe_funcs,
		&format, 1, ingenic_slcd_format_modifiers, connector);

	if (ret) {
		dev_err(dev, "drm_simple_display_pipe_init() failed: %d\n",
			ret);
		return ret;
	}

	drm_plane_enable_fb_damage_clips(&pipe->plane);

	ret = drm_vblank_init(drm, 1);
	if (ret) {
		dev_err(dev, "drm_vblank_init() failed: %d\n", ret);
		return ret;
	}

	drm_mode_config_reset(drm);

	return 0;
}

static int ingenic_slcd_bind(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct regmap_config regmap_config;
	struct ingenic_slcd_display *disp;
	struct ingenic_slcd_drm *priv;
	struct drm_device *drm;
	struct resource *res;
	unsigned int sz_dma_hwdescs;
	void __iomem *base;
	int ret, irq;

	if (IS_ENABLED(CONFIG_OF_RESERVED_MEM)) {
		ret = of_reserved_mem_device_init(dev);

		if (ret && ret != -ENODEV) {
			dev_warn(dev, "Failed to get reserved memory: %d\n",
				 ret);
		}

		if (!ret) {
			ret = devm_add_action_or_reset(
				dev, ingenic_slcd_release_rmem, dev);
			if (ret) {
				return ret;
			}
		}
	}

	priv = devm_drm_dev_alloc(dev, &ingenic_slcd_driver_data,
				  struct ingenic_slcd_drm, drm);
	if (IS_ERR(priv)) {
		return PTR_ERR(priv);
	}

	priv->dev = dev;
	disp = &priv->disp;
	drm = &priv->drm;

	platform_set_drvdata(pdev, priv);

	{
		struct regulator *vcc = devm_regulator_get(dev, "vcc");
		struct regulator *vddio = devm_regulator_get(dev, "vddio");

		if (IS_ERR(vcc)) {
			return dev_err_probe(dev, PTR_ERR(vcc),
					     "Failed to get vcc supply\n");
		}
		if (IS_ERR(vddio)) {
			return dev_err_probe(dev, PTR_ERR(vddio),
					     "Failed to get vddio supply\n");
		}
		ret = regulator_enable(vcc);
		if (ret) {
			return dev_err_probe(dev, ret,
					     "Failed to enable vcc\n");
		}
		ret = regulator_enable(vddio);
		if (ret) {
			return dev_err_probe(dev, ret,
					     "Failed to enable vddio\n");
		}
	}

	priv->clk_lcd = devm_clk_get(dev, "lcd");
	if (IS_ERR(priv->clk_lcd)) {
		dev_err(dev, "Failed to get lcd clock\n");
		return PTR_ERR(priv->clk_lcd);
	}

	ret = ingenic_slcd_properties_load_examine(priv);
	if (ret) {
		return ret;
	}

	ret = ingenic_slcd_init_modeset(priv);
	if (ret) {
		return ret;
	}

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base)) {
		dev_err(dev, "Failed to get memory resource\n");
		return PTR_ERR(base);
	}

	priv->base = base;

	regmap_config = ingenic_slcd_regmap_config;
	regmap_config.max_register = res->end - res->start;
	priv->map = devm_regmap_init_mmio(dev, base, &regmap_config);
	if (IS_ERR(priv->map)) {
		dev_err(dev, "Failed to create regmap\n");
		return PTR_ERR(priv->map);
	}

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		return irq;
	}

	mutex_init(&priv->tx_lock);
	mutex_init(&priv->fb_cache_lock);
	spin_lock_init(&priv->rt_data.stat_lock);
	priv->rt_data.completion_mode = 1;
	priv->rt_data.idle_gate = true;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(dev, "Failed to set DMA mask\n");
		return ret;
	}

	sz_dma_hwdescs = sizeof(*priv->dma_hwdescs);
	dev_info(dev, "Allocating %u bytes for DMA descriptors\n",
		 sz_dma_hwdescs);
	priv->dma_hwdescs = dmam_alloc_coherent(dev, sz_dma_hwdescs,
						&priv->dma_hwdescs_phys,
						GFP_KERNEL);
	if (!priv->dma_hwdescs) {
		dev_err(dev, "Failed to allocate DMA descriptors\n");
		return -ENOMEM;
	}

	priv->frame_pitch = disp->width * (disp->bpp_vram / 8);
	priv->frame_size = priv->frame_pitch * disp->height;
	priv->frame_cpu = dmam_alloc_coherent(dev, priv->frame_size,
					      &priv->frame_dma, GFP_KERNEL);
	if (!priv->frame_cpu) {
		dev_err(dev, "Failed to allocate coherent frame buffer\n");
		return -ENOMEM;
	}
	/*
	 * Cached, physically contiguous source buffer with streaming DMA
	 * mapping.  Coherent allocations are uncached on this MIPS port and
	 * the per-pixel uncached writes dominated frame preparation.
	 */
	priv->dma_src_cpu = alloc_pages_exact(priv->frame_size, GFP_KERNEL);
	if (!priv->dma_src_cpu) {
		dev_err(dev, "Failed to allocate cached DMA source\n");
		return -ENOMEM;
	}
	priv->dma_src_dma = dma_map_single(dev, priv->dma_src_cpu,
					   priv->frame_size, DMA_TO_DEVICE);
	if (dma_mapping_error(dev, priv->dma_src_dma)) {
		dev_err(dev, "Failed to map DMA source\n");
		free_pages_exact(priv->dma_src_cpu, priv->frame_size);
		priv->dma_src_cpu = NULL;
		return -ENOMEM;
	}
	memset(priv->dma_src_cpu, 0, priv->frame_size);
	ret = devm_add_action_or_reset(dev, ingenic_slcd_release_dma_src, priv);
	if (ret) {
		return ret;
	}
	priv->transpose_tile = devm_kcalloc(dev,
					    INGENIC_SLCD_TRANSPOSE_TILE *
					    INGENIC_SLCD_TRANSPOSE_TILE,
					    sizeof(u32), GFP_KERNEL);
	if (!priv->transpose_tile) {
		dev_err(dev, "Failed to allocate transpose tile\n");
		return -ENOMEM;
	}
	ret = devm_add_action_or_reset(dev, ingenic_slcd_release_fb_cache,
				       priv);
	if (ret) {
		return ret;
	}
	dev_info(dev, "frame 0x%08x dma-src 0x%08x (%zu bytes, cached), descriptors 0x%08x\n",
		 (u32)priv->frame_dma, (u32)priv->dma_src_dma, priv->frame_size,
		 (u32)priv->dma_hwdescs_phys);

	ingenic_slcd_configure_hwdesc(priv);

	ret = devm_request_irq(dev, irq, ingenic_slcd_irq_handler, 0,
			       drm->driver->name, drm);
	if (ret) {
		dev_err(dev, "Unable to install IRQ handler\n");
		return ret;
	}

	ret = ingenic_slcd_configure_hardware(priv);
	if (ret) {
		dev_err(dev, "Unable to configure SLCDC hardware\n");
		goto err_devclk_disable;
	}

	ret = drm_dev_register(drm, 0);
	if (ret) {
		dev_err(dev, "Failed to register DRM driver\n");
		goto err_devclk_disable;
	}

	ret = sysfs_create_group(&dev->kobj, &ingenic_slcd_device_attr_group);
	if (ret) {
		dev_err(dev, "Failed to register sysfs files\n");
		goto err_devclk_disable;
	}

	drm_fbdev_generic_setup(drm, 0);

	INIT_DELAYED_WORK(&priv->hotplug_work, ingenic_slcd_hotplug_work);
	schedule_delayed_work(&priv->hotplug_work,
			      msecs_to_jiffies(INGENIC_SLCD_HOTPLUG_DELAY_MS));

	return 0;

err_devclk_disable:
	clk_disable_unprepare(priv->clk_lcd);

	return ret;
}

static void ingenic_slcd_hotplug_work(struct work_struct *work)
{
	struct ingenic_slcd_drm *priv;

	priv = container_of(to_delayed_work(work), struct ingenic_slcd_drm,
			    hotplug_work);

	/*
	 * The initial fbdev hotplug can race with panel bring-up. Retry once
	 * the panel has settled so the display pipe is enabled without
	 * requiring a userspace modeset.
	 */
	if (priv->drm.fb_helper) {
		drm_fb_helper_hotplug_event(priv->drm.fb_helper);
	}
}

static void ingenic_slcd_unbind(struct device *dev)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	struct ingenic_slcd_display *disp = &priv->disp;

	cancel_delayed_work_sync(&priv->hotplug_work);

	mutex_lock(&priv->fb_cache_lock);
	ingenic_slcd_fb_cache_release(priv);
	mutex_unlock(&priv->fb_cache_lock);

	ingenic_slcd_controller_disable(priv);
	drm_dev_unplug(&priv->drm);

	ingenic_slcd_sequence_free(&disp->init_sequence);
	ingenic_slcd_sequence_free(&disp->sleep_sequence);
	ingenic_slcd_sequence_free(&disp->resume_sequence);
	ingenic_slcd_sequence_free(&disp->enable_sequence);
	ingenic_slcd_sequence_free(&disp->disable_sequence);
	ingenic_slcd_sequence_free(&disp->write_sequence);

	dmam_free_coherent(dev, sizeof(*priv->dma_hwdescs), priv->dma_hwdescs,
			   priv->dma_hwdescs_phys);

	clk_disable_unprepare(priv->clk_lcd);
}

static int ingenic_slcd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	return ingenic_slcd_bind(dev);
}

static int ingenic_slcd_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	ingenic_slcd_unbind(dev);
	return 0;
}

static int __maybe_unused ingenic_slcd_suspend(struct device *dev)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	int ret;

	ret = drm_mode_config_helper_suspend(&priv->drm);
	if (ret) {
		return ret;
	}

	ingenic_slcd_controller_disable(priv);
	ingenic_slcd_sequence_execute(priv, &priv->disp.sleep_sequence);
	ingenic_slcd_poll_busy(priv);

	clk_disable_unprepare(priv->clk_lcd);

	dev_info(dev, "suspend\n");

	return 0;
}

static int __maybe_unused ingenic_slcd_resume(struct device *dev)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(priv->clk_lcd);
	if (ret) {
		dev_err(dev, "Unable to start SLCDC clock again\n");
		return ret;
	}

	ingenic_slcd_sequence_execute(priv, &priv->disp.resume_sequence);
	ingenic_slcd_poll_busy(priv);
	ingenic_slcd_controller_enable(priv);

	dev_info(dev, "resume\n");

	return drm_mode_config_helper_resume(&priv->drm);
}

static SIMPLE_DEV_PM_OPS(ingenic_slcd_pm_ops, ingenic_slcd_suspend,
			 ingenic_slcd_resume);

static const struct of_device_id ingenic_slcd_of_match[] = {
	{ .compatible = "ingenic,x1000-slcd" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, ingenic_slcd_of_match);

static struct platform_driver ingenic_slcd_driver = {
	.driver = {
		.name = "r2-drm",
		.pm = pm_ptr(&ingenic_slcd_pm_ops),
		.of_match_table = of_match_ptr(ingenic_slcd_of_match),
	},
	.probe = ingenic_slcd_probe,
	.remove = ingenic_slcd_remove,
};

static int ingenic_slcd_init(void)
{
	if (drm_firmware_drivers_only()) {
		return -ENODEV;
	}

	return platform_driver_register(&ingenic_slcd_driver);
}
module_init(ingenic_slcd_init);

static void ingenic_slcd_exit(void)
{
	platform_driver_unregister(&ingenic_slcd_driver);
}
module_exit(ingenic_slcd_exit);

MODULE_AUTHOR("Reimu NotMoe <reimu@sudomaker.com>");
MODULE_DESCRIPTION("DRM driver for Ingenic X1000 series SoCs\n");
MODULE_LICENSE("GPL v2");

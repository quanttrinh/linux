// SPDX-License-Identifier: GPL-2.0-or-later
//
// KMS driver for SLCD controller of Ingenic X1000 series SoCs

// Copyright (C) 2023-2024 SudoMaker, Ltd.
// Author: Reimu NotMoe <reimu@sudomaker.com>

// The SLCDC of X1000 series SoCs does not work in the same way as the LCD
// controller found in previous JZ series SoCs. It only supports "smart LCDs"
// with 8080/6800 style parallel bus. So creating a new driver is more logical.

// The SLCDC do contain a stripped down LCDC from previous JZ series SoCs, but it's
// only used for DMA management and most original LCDC registers are now useless,
// **despite their existence in the reference manual** (X1000_PM.pdf).
// In the terms of LCDC, it only contains one usable foreground and DMA channel.

// PIO operations are usable as long as the clock is provided and SLCD related
// registers are properly configured. There isn't a separate enable register for
// the SLCD part. LCDCTRL.ENA only controls DMA operations, as mentioned above.

// Pitfalls not mentioned in datasheets:

// - LCDCMD.FRM_EN is only effective in data descriptors (LCDCMD.CMD=0).
// For command descriptors (LCDCMD.CMD=1) it's always enabled.

// - LCDCMD<31:30> are only effective in data descriptors (LCDCMD.CMD=0).
// For command descriptors (LCDCMD.CMD=1) no interrupts will fire.

// - Descriptors must appear in pairs of command and data. e.g. cmd0->data0->
// cmd1->data1->cmd0->data0. Otherwise it will not work.

// - LCDCNUM (aka LCDCPOS<7:0>) actually denotes how many bytes (or maybe bus
// transfers, I don't have hardware to test in 16bit bus mode) that a command
// descriptor contains. So there is no need to "set it to 4 and send 0x2c2c2c2c".

// - MCFG_NEW.DTIMES will affect PIO operations. It must be 0 for PIO to work
// correctly (overflowed bits got stripped). Otherwise all bits in MDATA<23:0>
// will be sent each in the size of bus width, which is often undesired when
// sending commands.

// - 24bit compressed mode (LCDCPOS.BPP0=6) does not work.

// - TE waiting is still activated in PIO mode


// Notes:

// 1. On some controllers, changing the rotation (0x36) & window setting
// (0x2a & 0x2b) immediately after turning on the display would result in a
// blank screen and/or incorrect rotation being set. As a workaround, you can
// surround the rotation set commands with turn off display (0x28) and turn on
// display (0x29) commands in "rotate-sequence-x" properties.

// 2. If the image is completely broken in Xorg, check if your current display
// resolution is smaller than 320x200. This is a weird man-made restriction and
// you need to patch Xorg to remove it.


// ChangeLog:

// 2024-01-06: Fix RGB565 byte swap
// 2024-04-11: Simplify colorspace selection & fix TE PIO bug
// 2024-09-10: Examined Ingenic's old 3.10 kernel source and confirmed the absence of FG1


#include "ingenic-r2-drm.h"

#include <linux/bitfield.h>
#include <linux/component.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/iosys-map.h>
#include <linux/of_device.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/timer.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/spinlock.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_of.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_framebuffer.h>

/*
 * Assume a monitor resolution of 96 dpi to
 * get a somewhat reasonable screen size.
 */
#define RES_MM(d)	\
	(((d) * 254ul) / (96ul * 10ul))

#define SIMPLEDRM_MODE(hd, vd)	\
	DRM_SIMPLE_MODE(hd, vd, RES_MM(hd), RES_MM(vd))

/* Tile edge (in pixels) for the cache-blocked 270-degree transpose. */
#define R2DRM_TRANSPOSE_TILE	16

/* Bounded multi-rect damage processing. */
#define R2DRM_MAX_DAMAGE_RECTS		8
#define R2DRM_DAMAGE_RECT_OVERHEAD_PX	512

/* Number of framebuffer GEM mappings kept alive between commits.  Keeping
 * the shmem vmap resident avoids a vmap/vunmap pair (~2 ms) per frame. */
#define R2DRM_FB_CACHE_MAX	4

struct ingenic_dma_hwdesc {
	u32 next;
	u32 addr;
	u32 id;
	u32 cmd;
	u32 offsize;
	u32 pagewidth;
	u32 cpos;
	u32 descsize;
};

// DMA descriptors allocation:
// desc[0]: cmd[0]: command[0]<7:0> = 0x2c (memory write)
// desc[1]: dat[0]: pixel data, updated in display pipe functions

struct ingenic_dma_hwdescs {
	struct ingenic_dma_hwdesc hwdesc[3];	// size: 0x30
	uint32_t command[4];			// size: 0x10
};

struct ingenic_slcd_runtime_data {
	bool in_dma_mode;
	bool vsync_enabled;
	bool dma_running;
	bool preserve_switched;
	bool te_pending;
	bool te_irq_enabled;
	bool tx_owned;
	int te_irq;
	struct gpio_desc *te_gpio;
	int rotation;
	u32 dtimes_dma;
	u32 pitch;
	struct timer_list idle_timer;
	struct drm_rect old_rect;

	u64 stat_frames;
	u64 stat_prepare_us;
	u64 stat_tx_us;
	u64 stat_total_us;
	u32 stat_last_prepare_us;
	u32 stat_last_tx_us;
	u32 stat_last_total_us;
	u32 stat_prep_vmap_us;
	u32 stat_prep_loop_us;
	u32 stat_prep_sync_us;
	bool dma_src_valid;
	bool panel_sync;

	/* Completion observer: 0 = legacy BUSY/DMASTART, 1 = + new EOF. */
	int completion_mode;
	u64 stat_eof_ok;
	u64 stat_eof_timeouts;
	u64 stat_eof_early;
	u32 stat_eof_us;
	u32 stat_damage_clips;
	u32 stat_damage_rects;
	u32 stat_damage_area;
	u32 stat_damage_mode;
	u64 stat_noop;
	u64 stat_cache_hits;
	u64 stat_cache_misses;
	u64 stat_cache_evict;
	spinlock_t stat_lock;
	bool idle_gate;
	bool display_asleep;
};

struct ingenic_slcd_display {
	u16 width;
	u16 height;
	u8 buswidth;
	u8 bpp_vram;
	u8 bpp_panel;
	u16 rotation_default;
	u16 reported_fps;

	u32 bus_max_speed;
	u32 pio_clock;
	u32 lcd_lpcdr;
	u32 dma_lpcdr;
	u32 init_mcfg_new;
	u32 init_mctrl;

	/* Optional raw hardware overrides from DT. Zero means "compute". */
	u32 hw_mcfg;
	u32 hw_mctrl;
	u32 hw_mcfg_new;
	u32 hw_wtime;
	u32 hw_tas;
	u32 hw_lcdc_cfg;
	u32 hw_lcdc_vat;

	/* Optional descriptor overrides from DT. Zero means "compute". */
	u32 desc_cpos;
	u32 desc_descsize;
	u32 desc_cmd_data;
	u32 desc_cmd_command;

	bool send_write_cmd;
	bool full_init;

	/* DT-driven pre-DMA hook (our own dma_transfer_begin equivalent). */
	u16 *dma_pre_sequence;
	struct gpio_desc *dma_ready_gpio;
	bool dma_ready_active_high;
	bool use_te_irq;
	bool use_pio;
	u16 pio_rotation;
	u32 dma_ready_timeout_ms;
	u32 dma_pre_delay_us;
	bool clkply_active_rising;
	bool fmt_conv;
	u8 sequence_format;
	u8 debug;

	bool skip_panel_init;
	bool preserve_uboot;
	bool use_te;
	bool te_active_low;
	bool bus_speed_advantage;
	bool cs_active_high;
	bool wr_active_high;
	bool dc_command_high;

	u16 *init_sequence;
	u16 *sleep_sequence;
	u16 *resume_sequence;
	u16 *enable_sequence;
	u16 *disable_sequence;
	u16 *write_sequence;
	u16 *window_sequence;
	unsigned window_sequence_len;

	u16 *rotate_sequence_0;
	u16 *rotate_sequence_90;
	u16 *rotate_sequence_180;
	u16 *rotate_sequence_270;

	struct gpio_desc *gpio_reset, *gpio_rd;
};

struct r2drm_fb_map {
	struct drm_framebuffer *fb;
	struct iosys_map map[DRM_FORMAT_MAX_PLANES];
	struct iosys_map data[DRM_FORMAT_MAX_PLANES];
	u64 stamp;
};

struct ingenic_slcd_drm {
	// Driver internals
	struct ingenic_slcd_runtime_data rt_data;
	struct ingenic_slcd_display disp;

	// DRM stuff
	struct drm_device drm;
	struct drm_display_mode mode[4];
	const struct drm_format_info *format;
	struct drm_connector connector;
	struct drm_simple_display_pipe pipe;

	// Hardware stuff
	struct device *dev;
	struct regmap *map;
	void __iomem *base;
	struct clk *clk_lcd;
	void __iomem *cgu;

	struct ingenic_dma_hwdescs *dma_hwdescs;
	dma_addr_t dma_hwdescs_phys;
	dma_addr_t uboot_fb_phys;

	/* Coherent transfer buffer: hostile-cache-free staging for the SLCD
	 * DMA engine. The GEM framebuffer is copied here on every update. */
	void *frame_cpu;
	dma_addr_t frame_dma;
	size_t frame_size;
	unsigned int frame_pitch;

	/* DMA source: same rotated word order that PIO emits. */
	void *dma_src_cpu;
	dma_addr_t dma_src_dma;
	struct mutex tx_lock;

	/* Persistent GEM mappings, keyed by framebuffer. */
	struct r2drm_fb_map fb_cache[R2DRM_FB_CACHE_MAX];
	u64 fb_cache_stamp;
	struct mutex fb_cache_lock;

	struct delayed_work hotplug_work;
};

static void r2drm_hotplug_work(struct work_struct *work);

struct ingenic_slcd_drm_bridge {
	struct drm_encoder encoder;
	struct drm_bridge bridge, *next_bridge;

	struct drm_bus_cfg bus_cfg;
};

#if 0
#define x1000_slcdc_debug(dev, str, ...)		dev_info(dev, str, ##__VA_ARGS__)
#else
#define x1000_slcdc_debug(dev, str, ...)		if (0) dev_info(dev, str, ##__VA_ARGS__)
#endif

static inline struct ingenic_slcd_drm_bridge *
to_r2drm_bridge(struct drm_encoder *encoder)
{
	return container_of(encoder, struct ingenic_slcd_drm_bridge, encoder);
}

static const struct regmap_config r2drm_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
};

static inline struct ingenic_slcd_drm *drm_device_get_priv(struct drm_device *drm)
{
	return container_of(drm, struct ingenic_slcd_drm, drm);
}

static inline dma_addr_t dma_hwdesc_addr(const struct ingenic_slcd_drm *priv,
					 unsigned int idx)
{
	u32 offset = offsetof(struct ingenic_dma_hwdescs, hwdesc[idx]);

	return priv->dma_hwdescs_phys + offset;
}

static inline dma_addr_t dma_command_addr(const struct ingenic_slcd_drm *priv,
					 unsigned int idx)
{
	u32 offset = offsetof(struct ingenic_dma_hwdescs, command[idx]);

	return priv->dma_hwdescs_phys + offset;
}

static inline bool is_valid_degree(unsigned val) {
	val %= 360;

	return (val % 90) == 0;
}

static void r2drm_execute_panel_sequence(struct ingenic_slcd_drm *priv, u16 *seq);

static inline void r2drm_quick_enable(struct ingenic_slcd_drm *priv)
{
	regmap_update_bits(priv->map, JZ_REG_LCD_CTRL, JZ_LCD_CTRL_ENABLE, JZ_LCD_CTRL_ENABLE);
}

static inline void r2drm_quick_disable(struct ingenic_slcd_drm *priv)
{
	regmap_update_bits(priv->map, JZ_REG_LCD_CTRL, JZ_LCD_CTRL_ENABLE, 0);
}

static inline int r2drm_poll_busy_timeout(struct ingenic_slcd_drm *priv)
{
	u32 var;

	return regmap_read_poll_timeout(priv->map, JZ_REG_SLCD_MSTATE, var,
					(var & JZ_SLCD_MSTATE_BUSY) == 0,
					1, 200 * USEC_PER_MSEC);
}

static inline int r2drm_poll_busy(struct ingenic_slcd_drm *priv)
{
	int ret = r2drm_poll_busy_timeout(priv);

	if (ret)
		dev_warn_ratelimited(priv->dev,
				     "SLCD busy wait timed out\n");
	return ret;
}

static inline int r2drm_wait_start_clear(struct ingenic_slcd_drm *priv)
{
	u32 var;

	return regmap_read_poll_timeout(priv->map, JZ_REG_SLCD_MCTRL, var,
					(var & JZ_SLCD_MCTRL_DMASTART) == 0,
					100, 500 * USEC_PER_MSEC);
}

static inline void r2drm_commit_clock(struct ingenic_slcd_drm *priv)
{
	/* LPCDR.CE must be cleared to latch the new divider. */
	if (!priv->cgu)
		return;
	if (priv->disp.lcd_lpcdr)
		writel(priv->disp.lcd_lpcdr, priv->cgu + 0x64);
	else
		writel(readl(priv->cgu + 0x64) & ~BIT(28), priv->cgu + 0x64);
}

static inline void r2drm_poll_disable(struct ingenic_slcd_drm *priv)
{
	u32 var;
	regmap_read_poll_timeout(priv->map, JZ_REG_LCD_STATE, var,
				 var & JZ_LCD_STATE_QD, 200, 1 * 1000 * 1000);

	regmap_update_bits(priv->map, JZ_REG_LCD_STATE, JZ_LCD_STATE_QD, 0);
}

static inline void r2drm_pio_write_command(struct ingenic_slcd_drm *priv, u16 cmd)
{
	u8 sf = priv->disp.sequence_format;
	u32 reg;

	// cmd = cpu_to_be16(cmd);

	if (sf == 1) {
		r2drm_poll_busy(priv);
		reg = (u32)((cmd >> 8) & 0xff) | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
		r2drm_poll_busy(priv);
		reg = (u32)((cmd >> 0) & 0xff) | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
	} else if (sf == 2) {
		r2drm_poll_busy(priv);
		reg = (u32)((cmd >> 0) & 0xff) | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
		r2drm_poll_busy(priv);
		reg = (u32)((cmd >> 8) & 0xff) | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
	} else {
		r2drm_poll_busy(priv);
		reg = (u32)cmd | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
	}
}

static inline void r2drm_pio_write_data(struct ingenic_slcd_drm *priv, u16 dat)
{
	u8 sf = priv->disp.sequence_format;

	if (sf == 1) {
		r2drm_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, (u32)((dat >> 8) & 0xff));
		r2drm_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, (u32)((dat >> 0) & 0xff));
	} else if (sf == 2) {
		r2drm_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, (u32)((dat >> 0) & 0xff));
		r2drm_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, (u32)((dat >> 8) & 0xff));
	} else {
		r2drm_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, (u32)dat);
	}
}

static inline void r2drm_pio_write_data32(struct ingenic_slcd_drm *priv, u32 dat)
{
	r2drm_poll_busy(priv);
	regmap_write(priv->map, JZ_REG_SLCD_MDATA, dat);
}

/* Hot path: direct MMIO with a tight FIFO-busy check. regmap plus the
 * poll helper's sleep dominated the per-pixel cost. */
static inline int r2drm_pio_write_data_fast(struct ingenic_slcd_drm *priv,
					    u32 dat)
{
	unsigned int timeout = 1000000;

	while (readl(priv->base + JZ_REG_SLCD_MSTATE) & JZ_SLCD_MSTATE_BUSY) {
		if (!--timeout)
			return -ETIMEDOUT;
		cpu_relax();
	}
	writel(dat, priv->base + JZ_REG_SLCD_MDATA);
	return 0;
}

static inline void r2drm_set_clock_rate(struct ingenic_slcd_drm *priv,
					unsigned long rate, const char *what)
{
	int ret = clk_set_rate(priv->clk_lcd, rate);

	if (ret)
		dev_warn_ratelimited(priv->dev,
				     "failed to set %s clock: %d\n", what, ret);
}

static inline void r2drm_set_pio_mode(struct ingenic_slcd_drm *priv)
{
	// Reduce clock speed when PIO mode
	// See the comments in r2drm_configure_hardware() for reason
	r2drm_set_clock_rate(priv,
			     priv->disp.pio_clock ? priv->disp.pio_clock : 4687500,
			     "PIO");
	r2drm_commit_clock(priv);

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL, JZ_SLCD_MCTRL_NOT_USE_TE|JZ_SLCD_MCTRL_GATE_MASK, JZ_SLCD_MCTRL_NOT_USE_TE);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW, JZ_SLCD_MCFGNEW_DTIMES_MASK | JZ_SLCD_MCFGNEW_FMT_CONV, JZ_SLCD_MCFGNEW_DTIMES_1);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW,
			   priv->disp.init_mcfg_new, priv->disp.init_mcfg_new);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   priv->disp.init_mctrl, priv->disp.init_mctrl);
	if (priv->disp.bus_speed_advantage)
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_FAST_MODE,
				   JZ_SLCD_MCTRL_FAST_MODE);

	priv->rt_data.in_dma_mode = false;
}

static inline void r2drm_set_dma_mode(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;

	if (priv->rt_data.in_dma_mode)
		return;

	r2drm_poll_busy(priv);

	// Peripheral clock speed is double of bus speed
	// See X1000_PM.pdf p.87
	r2drm_set_clock_rate(priv, priv->disp.bus_max_speed * 2, "DMA");
	if (priv->disp.dma_lpcdr && priv->cgu)
		writel(priv->disp.dma_lpcdr, priv->cgu + 0x64);
	else
		r2drm_commit_clock(priv);

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL, JZ_SLCD_MCTRL_NOT_USE_TE,
		priv->disp.use_te ? 0 : JZ_SLCD_MCTRL_NOT_USE_TE);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW,
			   priv->disp.init_mcfg_new | JZ_SLCD_MCFGNEW_DTIMES_MASK | JZ_SLCD_MCFGNEW_FMT_CONV, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL, priv->disp.init_mctrl, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW, JZ_SLCD_MCFGNEW_DTIMES_MASK | JZ_SLCD_MCFGNEW_FMT_CONV, rt_data->dtimes_dma | JZ_SLCD_MCFGNEW_FMT_CONV);

	priv->rt_data.in_dma_mode = true;
}

static u32 r2drm_property_value(struct device *dev, const char *propname);

DEFINE_DRM_GEM_FOPS(r2drm_fops);

static const struct drm_driver r2drm_driver_data = {
	.driver_features	= DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name			= "r2-drm",
	.desc			= "DRM module for Ingenic X1000 SLCD controller",
	.date			= "20240411",
	.major			= 1,
	.minor			= 1,
	.patchlevel		= 0,
	.fops			= &r2drm_fops,
	DRM_GEM_SHMEM_DRIVER_OPS,
};

static void __maybe_unused r2drm_release_rmem(void *d)
{
	of_reserved_mem_device_release(d);
}

static void r2drm_configure_hwdesc(struct ingenic_slcd_drm *priv)
{
	struct ingenic_dma_hwdescs *dma_hwdescs = priv->dma_hwdescs;
	struct ingenic_dma_hwdesc *hd = &dma_hwdescs->hwdesc[0];
	struct ingenic_slcd_display *disp = &priv->disp;
	u32 write_cmd = 0x2c;
	u16 sf = disp->sequence_format;

	u32 cpos_dd = disp->desc_cpos;
	u32 descsize_dd = disp->desc_descsize;
	u32 len = disp->width * disp->height;
	u32 write_cmd_value = r2drm_property_value(priv->dev, "desc-write-cmd");

	if (!cpos_dd)
		cpos_dd = (disp->bpp_vram == 32 ? (5 << 27) : (4 << 27)) | 0x05000000;
	if (!descsize_dd)
		descsize_dd = 0xff000000 | (disp->width - 1) | ((disp->height - 1) << 12);

	// This magic comes from Ingenic folks; NEEDS REVISIT
	if (priv->disp.bpp_vram == 16)
		len = (len + 1) / 2;

	if (disp->write_sequence)
		write_cmd = disp->write_sequence[1];

	if (sf == 1) {
		write_cmd = be16_to_cpu(write_cmd);
		hd[0].cpos = 2;
	} else if (sf == 2) {
		hd[0].cpos = 2;
	} else {
		/* Live stock jzfb chain: command descriptor has cpos/CNUM=1
		 * and cmd=0x24000001, so the DMA chain itself emits the
		 * 0x2C2C2C2C write-memory command before the pixel data. */
		hd[0].cpos = 1;
		write_cmd = 0x2c2c2c2c;
	}

	if (write_cmd_value)
		write_cmd = write_cmd_value;
	dma_hwdescs->command[0] = write_cmd;

	hd[0].next = dma_hwdesc_addr(priv, 1);
	hd[0].addr = dma_command_addr(priv, 0);
	hd[0].id = 0x00da0da2;
	hd[0].cmd = disp->desc_cmd_command ? : 0x24000001;
	hd[0].offsize = 0;
	hd[0].pagewidth = 0;

	hd[1].next = dma_hwdesc_addr(priv, 2);
	hd[1].addr = 0;
	hd[1].id = 0x00da0da0;
	hd[1].cmd = disp->desc_cmd_data ? : ((1 << 26) | (1 << 30) | len);
	hd[1].offsize = 0;
	hd[1].pagewidth = 0;
	hd[1].cpos = cpos_dd;
	hd[1].descsize = descsize_dd;

	/* Stock U-Boot sends the 0x2C command once, then loops
	 * data -> null -> data -> null. */
	hd[2].next = dma_hwdesc_addr(priv, 1);
	hd[2].addr = 0;
	hd[2].id = 0x00da0da1;
	hd[2].cmd = 0x24000000;
	hd[2].offsize = 0;
	hd[2].pagewidth = 0;
	hd[2].cpos = 0;
	hd[2].descsize = 0;
}

static inline void r2drm_update_hwdesc_fb_phys(struct ingenic_slcd_drm *priv, dma_addr_t fb_phys) {
	priv->dma_hwdescs->hwdesc[1].addr = fb_phys;
}


static const u16 r2drm_default_window_sequence[] = {
	1, 0x2a, 4, 0, 4, 1, 4, 2, 4, 3,
	1, 0x2b, 4, 4, 4, 5, 4, 6, 4, 7,
};

static void r2drm_update_panel_window(struct ingenic_slcd_drm *priv, bool rotated) {
	struct ingenic_slcd_display *disp = &priv->disp;
	unsigned stpl_len = disp->window_sequence_len;
	const u16 *stpl = disp->window_sequence;
	u16 *seq;
	u16 type, value;

	unsigned x1 = 0, x2 = disp->width - 1, y1 = 0, y2 = disp->height - 1;

	if (rotated) {
		x2 = disp->height - 1;
		y2 = disp->width - 1;
	} else {
		x2 = disp->width - 1;
		y2 = disp->height - 1;
	}

	if (!stpl) {
		stpl = r2drm_default_window_sequence;
		stpl_len = ARRAY_SIZE(r2drm_default_window_sequence);
	}

	// I hear ya, no VLAs!
	// Let's kmalloc() for this less-than-50-bytes array! 🤡
	seq = kmalloc((stpl_len + 2) * sizeof(u16), GFP_KERNEL);
	if (!seq) {
		dev_err(priv->dev, "panel window sequence allocation failed\n");
		return;
	}

	seq[stpl_len] = 0;
	seq[stpl_len+1] = 0;

	for (unsigned i=0; i<stpl_len; i++) {
		if (i % 2) { // Odd: Value
			value = stpl[i];

			if (type == 4) { // Type is template
				seq[i-1] = 2; // Filled type is data
				switch (value) {
				case 0:
					// x1<15:8>
					seq[i] = x1 >> 8;
					break;
				case 1:
					// x1<7:0>
					seq[i] = x1 & 0xff;
					break;
				case 2:
					// x2<15:8>
					seq[i] = x2 >> 8;
					break;
				case 3:
					// x2<7:0>
					seq[i] = x2 & 0xff;
					break;
				case 4:
					// y1<15:8>
					seq[i] = y1 >> 8;
					break;
				case 5:
					// y1<7:0>
					seq[i] = y1 & 0xff;
					break;
				case 6:
					// y2<15:8>
					seq[i] = y2 >> 8;
					break;
				case 7:
					// y2<7:0>
					seq[i] = y2 & 0xff;
					break;
				case 16:
					// x1<15:0>
					seq[i] = x1 & 0xffff;
					break;
				case 17:
					// x2<15:0>
					seq[i] = x2 & 0xffff;
					break;
				case 18:
					// y1<15:0>
					seq[i] = y1 & 0xffff;
					break;
				case 19:
					// y2<15:0>
					seq[i] = y2 & 0xffff;
					break;
				default:
					break;
				}
			} else { // Type is not template, just copy
				seq[i-1] = type;
				seq[i] = value;
			}
		} else { // Even: Type
			type = stpl[i];
		}
	}

	r2drm_execute_panel_sequence(priv, seq);

	kfree(seq);

	x1000_slcdc_debug(priv->dev, "panel window: [%u %u] [%u %u]\n", x1, x2, y1, y2);
}

static inline void r2drm_dma_cont(struct ingenic_slcd_drm *priv) {
	if (priv->rt_data.dma_running)
		return;
	// Set DMAMODE to 0 (continually transfer data)
	// Set DMASTART to 1
	// Set DMATXEN to 1
	u32 mask = JZ_SLCD_MCTRL_DMAMODE|JZ_SLCD_MCTRL_DMATXEN|JZ_SLCD_MCTRL_DMASTART;
	u32 val = JZ_SLCD_MCTRL_DMATXEN|JZ_SLCD_MCTRL_DMASTART;
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL, mask, val);
	priv->rt_data.dma_running = true;
}

static inline void r2drm_dma_pause(struct ingenic_slcd_drm *priv) {
	// Set DMAMODE to 1 (stop when one descriptor finished)
	// Set DMASTART to 0
	// Set DMATXEN to 0
	u32 mask = JZ_SLCD_MCTRL_DMAMODE|JZ_SLCD_MCTRL_DMASTART|JZ_SLCD_MCTRL_DMATXEN;
	u32 val = JZ_SLCD_MCTRL_DMAMODE;
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL, mask, val);
	r2drm_poll_busy(priv);
	priv->rt_data.dma_running = false;
}

/* Equivalent of the old kernel's board-specific dma_transfer_begin hook.
 * Everything it does is described in the device tree so it can be tuned
 * without rebuilding the driver. */
static void r2drm_dma_pre_hook(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_display *disp = &priv->disp;
	u16 type, value;

	if (disp->dma_pre_sequence) {
		for (unsigned i = 0; ; i++) {
			value = disp->dma_pre_sequence[i];
			if (i % 2) {
				switch (type) {
				case 1:
					r2drm_pio_write_command(priv, value);
					break;
				case 2:
					r2drm_pio_write_data(priv, value);
					break;
				case 3:
					msleep(value);
					break;
				}
			} else {
				type = value;
				if (!type)
					break;
			}
		}
		r2drm_poll_busy(priv);
	}

	if (disp->dma_pre_delay_us)
		usleep_range(disp->dma_pre_delay_us, disp->dma_pre_delay_us + 10);

	if (disp->dma_ready_gpio) {
		unsigned long timeout = jiffies +
			msecs_to_jiffies(disp->dma_ready_timeout_ms ? : 100);
		while (time_before(jiffies, timeout)) {
			int v = gpiod_get_value_cansleep(disp->dma_ready_gpio);
			if (v == disp->dma_ready_active_high)
				return;
			usleep_range(100, 200);
		}
		dev_warn(priv->dev, "dma-ready GPIO timeout\n");
	}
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
static int r2drm_wait_eof(struct ingenic_slcd_drm *priv)
{
	u32 var;

	return regmap_read_poll_timeout(priv->map, JZ_REG_LCD_STATE, var,
					var & JZ_LCD_STATE_EOF_IRQ,
					50, 50 * USEC_PER_MSEC);
}

static void r2drm_dma_trace(struct ingenic_slcd_drm *priv, const char *tag)
{
	u32 ctrl, state, da0, mcfg, mcfgn, mctrl, mstate;

	if (!priv->disp.debug)
		return;

	regmap_read(priv->map, JZ_REG_LCD_CTRL, &ctrl);
	regmap_read(priv->map, JZ_REG_LCD_STATE, &state);
	regmap_read(priv->map, JZ_REG_LCD_DA0, &da0);
	regmap_read(priv->map, JZ_REG_SLCD_MCFG, &mcfg);
	regmap_read(priv->map, JZ_REG_SLCD_MCFG_NEW, &mcfgn);
	regmap_read(priv->map, JZ_REG_SLCD_MCTRL, &mctrl);
	regmap_read(priv->map, JZ_REG_SLCD_MSTATE, &mstate);
	dev_info(priv->dev,
		 "dma[%s] ctrl=%08x state=%08x da0=%08x mcfg=%08x mcfgn=%08x mctrl=%08x mstate=%08x\n",
		 tag, ctrl, state, da0, mcfg, mcfgn, mctrl, mstate);
}

static void r2drm_dma_trace_desc(struct ingenic_slcd_drm *priv)
{
	struct ingenic_dma_hwdesc *hd = priv->dma_hwdescs->hwdesc;
	int i;

	if (!priv->disp.debug)
		return;

	for (i = 0; i < 3; i++)
		dev_info(priv->dev,
			 "dma desc[%d] next=%08x addr=%08x id=%08x cmd=%08x off=%08x pw=%08x cpos=%08x size=%08x\n",
			 i, hd[i].next, hd[i].addr, hd[i].id, hd[i].cmd,
			 hd[i].offsize, hd[i].pagewidth, hd[i].cpos,
			 hd[i].descsize);
	dev_info(priv->dev, "dma src[0..3]=%08x %08x %08x %08x\n",
		 ((u32 *)priv->dma_src_cpu)[0], ((u32 *)priv->dma_src_cpu)[1],
		 ((u32 *)priv->dma_src_cpu)[2], ((u32 *)priv->dma_src_cpu)[3]);
}

static int r2drm_run_transaction(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;
	u32 mctrl, state;
	u64 t_start = 0;
	unsigned long stat_flags;
	int ret;

	mutex_lock(&priv->tx_lock);

	/* Any register access requires the SLCD clock; clear a previous
	 * automatic idle gate before touching the controller. */
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_GATE_MASK, 0);

	r2drm_dma_trace(priv, "A-before");

	/* 1. Freeze the inherited/previous transfer. */
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
	ret = r2drm_poll_busy_timeout(priv);
	if (ret) {
		dev_err(priv->dev, "tx: pre-idle timeout\n");
		goto out_stop;
	}
	rt->dma_running = false;

	/* 2/3. Stock model: do not replay the PIO window/0x2C preparation
	 * here. The stock jzfb_pan_display only does MCTRL |= 6 on the
	 * existing chain; the bridge state comes from the U-Boot init.
	 * Enter DMA mode and load our descriptors once. */
	rt->in_dma_mode = false;
	r2drm_set_dma_mode(priv);
	r2drm_dma_trace(priv, "C-dma-mode");
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	r2drm_quick_disable(priv);
	r2drm_poll_disable(priv);

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW,
			   JZ_SLCD_MCFGNEW_DTIMES_MASK | JZ_SLCD_MCFGNEW_FMT_CONV,
			   rt->dtimes_dma | JZ_SLCD_MCFGNEW_FMT_CONV);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_NOT_USE_TE, JZ_SLCD_MCTRL_NOT_USE_TE);
	r2drm_dma_trace_desc(priv);
	r2drm_dma_trace(priv, "D-before-start");

	/* 4. Rockbox start order: MODE|START, wait BUSY, TX_EN, DA0, ENABLE. */
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE | JZ_SLCD_MCTRL_DMASTART,
			   JZ_SLCD_MCTRL_DMAMODE | JZ_SLCD_MCTRL_DMASTART);
	ret = r2drm_poll_busy_timeout(priv);
	if (ret) {
		dev_err(priv->dev, "tx: start BUSY timeout\n");
		goto out_stop;
	}
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMATXEN, JZ_SLCD_MCTRL_DMATXEN);
	regmap_write(priv->map, JZ_REG_LCD_STATE, 0);
	regmap_write(priv->map, JZ_REG_LCD_DA0, dma_hwdesc_addr(priv, 0));
	dma_wmb();
	r2drm_quick_enable(priv);
	t_start = ktime_get_ns();

	/* A stale EOF means the pre-start clear did not latch; the poll
	 * below would then return immediately and prove nothing. */
	regmap_read(priv->map, JZ_REG_LCD_STATE, &state);
	if (state & JZ_LCD_STATE_EOF_IRQ) {
		spin_lock_irqsave(&rt->stat_lock, stat_flags);
		rt->stat_eof_early++;
		spin_unlock_irqrestore(&rt->stat_lock, stat_flags);
	}

	/* 5. Wait for the frame and its bus traffic to drain. */
	ret = r2drm_wait_start_clear(priv);
	if (ret) {
		dev_err(priv->dev, "tx: DMASTART never cleared\n");
		goto out_stop;
	}

	/* DMASTART is a single-mode restart control, not a frame fence.
	 * When enabled, also require a freshly latched pixel-frame EOF. */
	if (rt->completion_mode) {
		ret = r2drm_wait_eof(priv);
		if (ret) {
			spin_lock_irqsave(&rt->stat_lock, stat_flags);
			rt->stat_eof_timeouts++;
			spin_unlock_irqrestore(&rt->stat_lock, stat_flags);
			dev_warn_once(priv->dev,
				      "tx: pixel EOF timeout, falling back to drain\n");
		} else {
			u32 eof_us = (u32)(ktime_get_ns() - t_start) / 1000;

			spin_lock_irqsave(&rt->stat_lock, stat_flags);
			rt->stat_eof_ok++;
			rt->stat_eof_us = eof_us;
			spin_unlock_irqrestore(&rt->stat_lock, stat_flags);
		}
	}

	ret = r2drm_poll_busy_timeout(priv);
	if (ret) {
		dev_err(priv->dev, "tx: post-frame drain timeout\n");
		goto out_stop;
	}

	regmap_read(priv->map, JZ_REG_SLCD_MCTRL, &mctrl);
	if (priv->disp.debug)
		dev_info(priv->dev, "tx: ok mctrl=%08x\n", mctrl);
	r2drm_dma_trace(priv, "E-done");
	rt->dma_running = true;
	rt->tx_owned = true;
	if (rt->idle_gate)
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_GATE_MASK,
				   JZ_SLCD_MCTRL_GATE_MASK);
	mutex_unlock(&priv->tx_lock);
	return 0;

out_stop:
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
	rt->tx_owned = false;
	dev_err(priv->dev, "tx: aborted, engine stopped\n");
	mutex_unlock(&priv->tx_lock);
	return ret;
}

static inline int r2drm_dma_once(struct ingenic_slcd_drm *priv)
{
	return r2drm_run_transaction(priv);
}

static irqreturn_t r2drm_te_irq_handler(int irq, void *data)
{
	struct ingenic_slcd_drm *priv = data;
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;

	if (rt->te_pending) {
		rt->te_pending = false;
		r2drm_dma_once(priv);
	}
	disable_irq_nosync(rt->te_irq);
	rt->te_irq_enabled = false;
	return IRQ_HANDLED;
}

static void r2drm_controller_enable(struct ingenic_slcd_drm *priv) {
	u32 da0 = priv->dma_hwdescs_phys;

	r2drm_poll_busy(priv);
	/* Always start with the command descriptor: the X1000 DMA engine
	 * requires the chain's first descriptor to be a command. */
	regmap_write(priv->map, JZ_REG_LCD_DA0, da0);
	r2drm_quick_enable(priv);
}

static void r2drm_controller_disable(struct ingenic_slcd_drm *priv) {
	r2drm_dma_pause(priv);
	r2drm_quick_disable(priv);
	r2drm_poll_disable(priv);
}

static irqreturn_t r2drm_irq_handler(int irq, void *arg)
{
	struct ingenic_slcd_drm *priv = drm_device_get_priv(arg);
	static uint64_t last_time;
	uint64_t now_time;
	unsigned int state;

	regmap_read(priv->map, JZ_REG_LCD_STATE, &state);

	regmap_update_bits(priv->map, JZ_REG_LCD_STATE,
			   JZ_LCD_STATE_EOF_IRQ, 0);

	if (state & JZ_LCD_STATE_EOF_IRQ) {
		now_time = ktime_get_ns();
		x1000_slcdc_debug(priv->dev, "EOF, %llu ns\n", now_time - last_time);
		last_time = now_time;
		drm_crtc_handle_vblank(&priv->pipe.crtc);
	}

	return IRQ_HANDLED;
}

/* returns 0 if the property is not present */
static u32 r2drm_property_value(struct device *dev, const char *propname)
{
	int ret;
	u32 val = 0;

	ret = device_property_read_u32(dev, propname, &val);
	if (ret == 0)
		dev_info(dev, "%s: %s = %u\n", __func__, propname, val);

	return val;
}

// @return		0 is success
static int r2drm_property_array_value(struct device *dev, const char *propname, u16 **out_values,
	unsigned *out_count)
{
	int count, ret;
	u16 *values;

	count = device_property_count_u16(dev, propname);
	if (count < 0)
		return count;
	if (count == 0 || count % 2)
		return -EINVAL;

	values = kmalloc_array(count + 2, sizeof(*values), GFP_KERNEL);
	if (!values)
		return -ENOMEM;

	values[count] = 0;
	values[count+1] = 0;

	ret = device_property_read_u16_array(dev, propname, values, count);
	if (ret) {
		dev_err(dev, "unable to read props\n");
		kfree(values);
	} else {
		if (out_values)
			*out_values = values;
		if (out_count)
			*out_count = count;
	}

	return ret;
}

static struct drm_display_mode r2drm_display_mode(u16 width,
					      u16 height, u16 fps, const char *tag)
{
	struct drm_display_mode mode = { SIMPLEDRM_MODE(width, height) };

	mode.clock = mode.hdisplay * mode.vdisplay * fps / 1000 /* kHz */;

	snprintf(mode.name, DRM_DISPLAY_MODE_LEN, "%dx%d%s",
			 mode.hdisplay, mode.vdisplay, tag);

	return mode;
}

static struct gpio_desc *r2drm_request_gpio(struct ingenic_slcd_drm *priv, const char *id) {
	struct gpio_desc *ret;

	ret = devm_gpiod_get_optional(priv->dev, id, GPIOD_OUT_HIGH);
	if (IS_ERR(ret)) {
		dev_err_probe(priv->dev, PTR_ERR(ret), "Failed to get GPIO '%s'\n", id);
		return NULL;
	}
	if (!ret)
		dev_info(priv->dev, "GPIO '%s' is unspecified\n", id);

	return ret;
}

static int r2drm_properties_load_examine(struct ingenic_slcd_drm *priv)
{
	struct device *dev = priv->dev;
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;
	struct ingenic_slcd_display *disp = &priv->disp;

	unsigned int vals[2];

	if (!dev_fwnode(dev)) {
		dev_err(dev, "Missing platform data or properties\n");
		return -EINVAL;
	}

	disp->width = r2drm_property_value(dev, "width");
	disp->height = r2drm_property_value(dev, "height");

	vals[0] = disp->width;
	vals[1] = disp->height;

	for (int i=0; i<(sizeof(vals)/sizeof(unsigned int)); i++) {
		unsigned int val = vals[i];

		if (val < 32 || val > 1024 || val % 4) {
			dev_err(dev, "width and height must between 32..1024 and is multiple of 4\n");
			return -EINVAL;
		}
	}

	disp->buswidth = r2drm_property_value(dev, "buswidth");

	switch (disp->buswidth) {
	case 8:
	case 16:
		break;
	default:
		dev_err(dev, "buswidth must be 8 or 16\n");
		return -EINVAL;
	}

	disp->bpp_vram = r2drm_property_value(dev, "bpp-vram");

	switch (disp->bpp_vram) {
	case 16:
		priv->format = drm_format_info(DRM_FORMAT_RGB565);
		rt_data->pitch = disp->width * 2;
		break;
	case 32:
		priv->format = drm_format_info(DRM_FORMAT_XRGB8888);
		rt_data->pitch = disp->width * 4;
		break;
	default:
		dev_err(dev, "bpp-vram must be 16 (RGB565) or 32 (XRGB8888)\n");
		return -EINVAL;
	}

	disp->bpp_panel = r2drm_property_value(dev, "bpp-panel");

	switch (disp->bpp_panel) {
	case 8:
		rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_1;
		break;
	case 16:
		if (disp->buswidth == 16)
			rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_1;
		else
			rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_2;
		break;
	case 24:
		if (disp->buswidth == 16)
			rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_2;
		else
			rt_data->dtimes_dma = JZ_SLCD_MCFGNEW_DTIMES_3;
		break;
	default:
		dev_err(dev, "bpp-panel must be 8, 16 or 24\n");
		return -EINVAL;
	}

	disp->debug = r2drm_property_value(dev, "debug");
	disp->rotation_default = r2drm_property_value(dev, "rotation-default");
	disp->reported_fps = r2drm_property_value(dev, "reported-fps");

	if (!disp->reported_fps)
		disp->reported_fps = 60;

	if (!is_valid_degree(disp->rotation_default)) {
		dev_err(dev, "rotation-default must be 0, 90, 180, 270\n");
		return -EINVAL;
	}

	rt_data->rotation = -1;

	disp->skip_panel_init = r2drm_property_value(dev, "skip-panel-init");
	disp->preserve_uboot = r2drm_property_value(dev, "preserve-uboot");
	disp->use_te = r2drm_property_value(dev, "use-te");
	disp->te_active_low = r2drm_property_value(dev, "te-active-low");
	disp->bus_speed_advantage = r2drm_property_value(dev, "bus-speed-advantage");

	disp->bus_max_speed = r2drm_property_value(dev, "bus-max-speed");
	disp->pio_clock = r2drm_property_value(dev, "pio-clock");
	disp->lcd_lpcdr = r2drm_property_value(dev, "lcd-lpcdr");
	disp->dma_lpcdr = r2drm_property_value(dev, "dma-lpcdr");
	disp->init_mcfg_new = r2drm_property_value(dev, "init-mcfg-new");
	disp->init_mctrl = r2drm_property_value(dev, "init-mctrl");
	disp->use_pio = r2drm_property_value(dev, "use-pio");
	disp->pio_rotation = r2drm_property_value(dev, "pio-rotation");

	disp->hw_mcfg = r2drm_property_value(dev, "hw-mcfg");
	disp->hw_mctrl = r2drm_property_value(dev, "hw-mctrl");
	disp->hw_mcfg_new = r2drm_property_value(dev, "hw-mcfg-new");
	disp->hw_wtime = r2drm_property_value(dev, "hw-wtime");
	disp->hw_tas = r2drm_property_value(dev, "hw-tas");
	disp->hw_lcdc_cfg = r2drm_property_value(dev, "hw-lcdc-cfg");
	disp->hw_lcdc_vat = r2drm_property_value(dev, "hw-lcdc-vat");

	disp->desc_cpos = r2drm_property_value(dev, "desc-cpos");
	disp->desc_descsize = r2drm_property_value(dev, "desc-descsize");
	disp->desc_cmd_data = r2drm_property_value(dev, "desc-cmd-data");
	disp->desc_cmd_command = r2drm_property_value(dev, "desc-cmd-command");
	disp->send_write_cmd = r2drm_property_value(dev, "send-write-cmd");
	disp->full_init = r2drm_property_value(dev, "full-init");
	disp->clkply_active_rising = r2drm_property_value(dev, "clkply-active-rising");
	disp->fmt_conv = r2drm_property_value(dev, "fmt-conv");

	r2drm_property_array_value(dev, "dma-pre-sequence", &disp->dma_pre_sequence, NULL);
	disp->dma_ready_timeout_ms = r2drm_property_value(dev, "dma-ready-timeout-ms");
	disp->dma_ready_active_high = r2drm_property_value(dev, "dma-ready-active-high");
	disp->dma_pre_delay_us = r2drm_property_value(dev, "dma-pre-delay-us");
	disp->use_te_irq = r2drm_property_value(dev, "use-te-irq");
	disp->dma_ready_gpio = devm_gpiod_get_optional(dev, "dma-ready", GPIOD_IN);
	if (IS_ERR(disp->dma_ready_gpio))
		return dev_err_probe(dev, PTR_ERR(disp->dma_ready_gpio),
				     "Failed to get dma-ready GPIO\n");

	// Sequence format:
	// 0 - (Default) No conversion, clipped to bus width. e.g. 0x2c -> 0x2c
	// 1 - 16bit to 2x8bit, big endian. e.g. 0x2c00 -> 0x2c 0x00 (such as NT35510 and R61509V)
	// 2 - 16bit to 2x8bit, little endian. e.g. 0x2c00 -> 0x00 0x2c
	disp->sequence_format = r2drm_property_value(dev, "sequence-format");

	r2drm_property_array_value(dev, "init-sequence", &disp->init_sequence, NULL);
	r2drm_property_array_value(dev, "sleep-sequence", &disp->sleep_sequence, NULL);
	r2drm_property_array_value(dev, "resume-sequence", &disp->resume_sequence, NULL);
	r2drm_property_array_value(dev, "enable-sequence", &disp->enable_sequence, NULL);
	r2drm_property_array_value(dev, "disable-sequence", &disp->disable_sequence, NULL);
	r2drm_property_array_value(dev, "write-sequence", &disp->write_sequence, NULL);
	r2drm_property_array_value(dev, "window-sequence", &disp->window_sequence, &disp->window_sequence_len);
	r2drm_property_array_value(dev, "rotate-sequence-0", &disp->rotate_sequence_0, NULL);
	r2drm_property_array_value(dev, "rotate-sequence-90", &disp->rotate_sequence_90, NULL);
	r2drm_property_array_value(dev, "rotate-sequence-180", &disp->rotate_sequence_180, NULL);
	r2drm_property_array_value(dev, "rotate-sequence-270", &disp->rotate_sequence_270, NULL);

	// Change FPS a little bit to prevent 180 and 270 get discarded by the arrogant drm internals
	priv->mode[0] = r2drm_display_mode(disp->width, disp->height, disp->reported_fps - 1, "_0");
	priv->mode[1] = r2drm_display_mode(disp->height, disp->width, disp->reported_fps - 1, "_90");
	priv->mode[2] = r2drm_display_mode(disp->width, disp->height, disp->reported_fps + 1, "_180");
	priv->mode[3] = r2drm_display_mode(disp->height, disp->width, disp->reported_fps + 1, "_270");

	if (!disp->preserve_uboot) {
		disp->gpio_reset = r2drm_request_gpio(priv, "reset");
		disp->gpio_rd = r2drm_request_gpio(priv, "rd");
	}

	return 0;
}

static void r2drm_execute_panel_sequence_raw(struct ingenic_slcd_drm *priv,
					      u16 *seq)
{
	u16 type, value;

	if (!seq)
		return;

	r2drm_set_pio_mode(priv);

	for (unsigned i=0; ; i++) {
		if (i % 2) { // Odd: Value
			value = seq[i];

			switch (type) {
			case 1: // Command
				r2drm_pio_write_command(priv, value);
				x1000_slcdc_debug(priv->dev, "command: %x\n", value);
				break;
			case 2: // Data
				r2drm_pio_write_data(priv, value);
				x1000_slcdc_debug(priv->dev, "data: %x\n", value);
				break;
			case 3: // Sleep (ms)
				x1000_slcdc_debug(priv->dev, "sleep: %x\n", value);
				msleep(value);
				break;
			default:
				x1000_slcdc_debug(priv->dev, "unknown type %x: %x\n", type, value);
				break;
			}
		} else { // Even: Type
			type = seq[i];
			if (type == 0) {
				x1000_slcdc_debug(priv->dev, "done, cnt=%u\n", i);
				break;
			}
		}
	}

}

/* Guarded variant: bring-up sequences are skipped while preserving the
 * U-Boot logo.  Explicit screen-off/on uses the raw variant. */
static void r2drm_execute_panel_sequence(struct ingenic_slcd_drm *priv,
					 u16 *seq)
{
	if (!seq || priv->disp.preserve_uboot)
		return;
	r2drm_execute_panel_sequence_raw(priv, seq);
}

static void r2drm_reset_panel(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_display *disp = &priv->disp;

	if (disp->gpio_rd)
		gpiod_set_value_cansleep(disp->gpio_rd, 1);

	if (!disp->gpio_reset)
		return;

	x1000_slcdc_debug(priv->dev, "resetting panel...\n");

	gpiod_set_value_cansleep(disp->gpio_reset, 1);
	msleep(50);
	gpiod_set_value_cansleep(disp->gpio_reset, 0);
	msleep(120);
}

static int r2drm_configure_hardware(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_display *disp = &priv->disp;
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;
	u32 mcfg, mctrl, mcfg_new, cfg, vat;
	int ret;

	/* The driver owns one reference to the LCD clock for the lifetime of
	 * the device, including preserve-uboot mode where U-Boot left it
	 * running.  This balances unbind/suspend/resume and is the
	 * prerequisite for runtime PM. */
	ret = clk_prepare_enable(priv->clk_lcd);
	if (ret) {
		dev_err(priv->dev, "Unable to start SLCDC clock\n");
		return ret;
	}

	/* Preserve U-Boot's initialized panel without touching hardware. */
	if (disp->preserve_uboot && !disp->full_init) {
		priv->uboot_fb_phys = r2drm_property_value(priv->dev, "uboot-fb-phys");
		if (!priv->uboot_fb_phys)
			priv->uboot_fb_phys = 0x02200000;
		dev_info(priv->dev, "preserving U-Boot scanout at 0x%08x\n",
			 priv->uboot_fb_phys);
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_NOT_USE_TE,
				   JZ_SLCD_MCTRL_NOT_USE_TE);
		priv->rt_data.in_dma_mode = true;
		priv->rt_data.dma_running = true;
		return 0;
	}

	r2drm_set_clock_rate(priv,
			     disp->pio_clock ? disp->pio_clock : 4687500,
			     "init");
	r2drm_commit_clock(priv);

	r2drm_quick_disable(priv);
	r2drm_poll_busy(priv);
	regmap_write(priv->map, JZ_REG_LCD_STATE, 0);

	/* Old-kernel style: write complete register values. DTS raw overrides
	 * win over computed values, so any board can be described exactly. */
	cfg = disp->hw_lcdc_cfg;
	if (!cfg) {
		cfg = JZ_LCD_CFG_PSM;
		if (disp->use_te)
			cfg |= BIT(17);
	}
	vat = disp->hw_lcdc_vat;
	if (!vat)
		vat = (disp->width << 16) | disp->height;

	regmap_write(priv->map, JZ_REG_LCD_CFG, cfg);
	regmap_write(priv->map, JZ_REG_LCD_VAT, vat);
	regmap_write(priv->map, JZ_REG_LCD_DAH, disp->width);
	regmap_write(priv->map, JZ_REG_LCD_DAV, disp->height);
	regmap_write(priv->map, JZ_REG_LCD_HSYNC, 0);
	regmap_write(priv->map, JZ_REG_LCD_VSYNC, 0);

	mcfg = disp->hw_mcfg;
	if (!mcfg) {
		switch (disp->buswidth) {
		case 8:  mcfg = JZ_SLCD_MCFG_CWIDTH_8; break;
		default: mcfg = JZ_SLCD_MCFG_CWIDTH_16_9; break;
		}
		if (disp->cs_active_high) mcfg |= BIT(16);
		if (disp->dc_command_high) mcfg |= BIT(17);
		if (disp->clkply_active_rising) mcfg |= BIT(15);
	}
	mcfg_new = disp->hw_mcfg_new;
	if (!mcfg_new) {
		switch (disp->buswidth) {
		case 8:  mcfg_new = JZ_SLCD_MCFGNEW_DWIDTH_8; break;
		default: mcfg_new = JZ_SLCD_MCFGNEW_DWIDTH_16; break;
		}
		mcfg_new |= rt_data->dtimes_dma;
		if (disp->cs_active_high) mcfg_new |= JZ_SLCD_MCFGNEW_CSPOL;
		if (disp->wr_active_high) mcfg_new |= JZ_SLCD_MCFGNEW_6800_MD;
		if (disp->dc_command_high) mcfg_new |= JZ_SLCD_MCFGNEW_RSPOL;
		if (disp->fmt_conv) mcfg_new |= JZ_SLCD_MCFGNEW_FMT_CONV;
	}
	mctrl = disp->hw_mctrl;
	if (!mctrl) {
		mctrl = JZ_SLCD_MCTRL_NOT_USE_TE | JZ_SLCD_MCTRL_NEW_MODE;
		if (disp->bus_speed_advantage) mctrl |= JZ_SLCD_MCTRL_FAST_MODE;
		if (disp->use_te) mctrl &= ~JZ_SLCD_MCTRL_NOT_USE_TE;
	}

	regmap_write(priv->map, JZ_REG_SLCD_MCFG, mcfg);
	regmap_write(priv->map, JZ_REG_SLCD_MCTRL, mctrl);
	regmap_write(priv->map, JZ_REG_SLCD_MCFG_NEW, mcfg_new);
	regmap_write(priv->map, JZ_REG_SLCD_WTIME, disp->hw_wtime);
	regmap_write(priv->map, JZ_REG_SLCD_TASH, disp->hw_tas);

	if (!disp->skip_panel_init) {
		r2drm_reset_panel(priv);
		msleep(1000);
		r2drm_execute_panel_sequence(priv, disp->init_sequence);
	}

	regmap_update_bits(priv->map, JZ_REG_LCD_CTRL, JZ_LCD_CTRL_BURST_MASK,
			   JZ_LCD_CTRL_BURST_64);
	r2drm_controller_enable(priv);
	dev_info(priv->dev,
		 "hw init: cfg=%08x vat=%08x mcfg=%08x mctrl=%08x mcfg_new=%08x\n",
		 cfg, vat, mcfg, mctrl, mcfg_new);
	return 0;
}

static void r2drm_pio_set_window(struct ingenic_slcd_drm *priv)
{
	u16 x2 = priv->disp.width - 1;
	u16 y2 = priv->disp.height - 1;

	r2drm_pio_write_command(priv, 0xbc00);
	r2drm_pio_write_data(priv, 0x0400);
	r2drm_pio_write_command(priv, 0xbd00);
	r2drm_pio_write_data(priv, 0x0000);
	r2drm_pio_write_command(priv, 0x2a00);
	r2drm_pio_write_data(priv, 0x0000);
	r2drm_pio_write_data(priv, x2);

	r2drm_pio_write_command(priv, 0xbc00);
	r2drm_pio_write_data(priv, 0x0400);
	r2drm_pio_write_command(priv, 0xbd00);
	r2drm_pio_write_data(priv, 0x0000);
	r2drm_pio_write_command(priv, 0x2b00);
	r2drm_pio_write_data(priv, 0x0000);
	r2drm_pio_write_data(priv, y2);
}

static int r2drm_pio_fill(struct ingenic_slcd_drm *priv, u32 color)
{
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;
	unsigned i;
	int ret = 0;

	mutex_lock(&priv->tx_lock);

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
	r2drm_poll_busy_timeout(priv);

	rt->in_dma_mode = false;
	r2drm_set_pio_mode(priv);
	r2drm_pio_set_window(priv);
	r2drm_pio_write_command(priv, 0x2c2c);
	for (i = 0; i < (unsigned)priv->disp.width * priv->disp.height; i++) {
		if (r2drm_pio_write_data_fast(priv, color & 0x00ffffff)) {
			ret = -ETIMEDOUT;
			break;
		}
	}
	if (!ret)
		ret = r2drm_poll_busy_timeout(priv);

	mutex_unlock(&priv->tx_lock);
	return ret;
}

/* Native XRGB8888 (masked to RGB888) over PIO. */
static int r2drm_pio_frame(struct ingenic_slcd_drm *priv)
{
	const u32 *src = priv->frame_cpu;
	unsigned i, n = (unsigned)priv->disp.width * priv->disp.height;
	int ret = 0;

	mutex_lock(&priv->tx_lock);

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
	r2drm_poll_busy_timeout(priv);

	priv->rt_data.in_dma_mode = false;
	r2drm_set_pio_mode(priv);
	r2drm_pio_set_window(priv);

	r2drm_pio_write_command(priv, 0x2c2c);
	{
		unsigned W = priv->disp.width;
		unsigned H = priv->disp.height;
		unsigned rot = priv->disp.pio_rotation % 360;
		unsigned ow = (rot == 90 || rot == 270) ? H : W;
		unsigned oh = (rot == 90 || rot == 270) ? W : H;

		for (i = 0; i < ow * oh; i++) {
			unsigned ox = i % ow, oy = i / ow;
			unsigned sx, sy;
			u32 p;

			switch (rot) {
			case 90:
				sx = oy;
				sy = H - 1 - ox;
				break;
			case 180:
				sx = W - 1 - ox;
				sy = H - 1 - oy;
				break;
			case 270:
				sx = W - 1 - oy;
				sy = ox;
				break;
			default:
				sx = ox;
				sy = oy;
				break;
			}
			p = src[sy * W + sx];
			if (r2drm_pio_write_data_fast(priv,
						      p & 0x00ffffff)) {
				ret = -ETIMEDOUT;
				break;
			}
		}
	}
	if (!ret)
		ret = r2drm_poll_busy_timeout(priv);

	mutex_unlock(&priv->tx_lock);
	return ret;
}

/* Build the exact word stream PIO would emit, for the DMA source. */
static int r2drm_prepare_dma_source(struct ingenic_slcd_drm *priv)
{
	const u32 *src = priv->frame_cpu;
	u32 *dst = priv->dma_src_cpu;
	unsigned W = priv->disp.width;
	unsigned H = priv->disp.height;
	unsigned rot = priv->disp.pio_rotation % 360;
	unsigned ow = (rot == 90 || rot == 270) ? H : W;
	unsigned oh = (rot == 90 || rot == 270) ? W : H;
	unsigned i;

	if (!dst)
		return -ENOMEM;

	for (i = 0; i < ow * oh; i++) {
		unsigned ox = i % ow, oy = i / ow;
		unsigned sx, sy;

		switch (rot) {
		case 90:
			sx = oy;
			sy = H - 1 - ox;
			break;
		case 180:
			sx = W - 1 - ox;
			sy = H - 1 - oy;
			break;
		case 270:
			sx = W - 1 - oy;
			sy = ox;
			break;
		default:
			sx = ox;
			sy = oy;
			break;
		}
		/* The LCDC DMA pipeline treats the upper byte as alpha.
		 * XRGB8888 sources carry 0x00 there, which the panel renders
		 * as fully transparent. Force opaque alpha. */
		dst[i] = src[sy * W + sx] | 0xff000000;
	}
	dma_wmb();
	return 0;
}

static ssize_t r2drm_sysfs_set_pio_fill(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err)
		return err;

	err = r2drm_pio_fill(priv, (u32)val);
	if (err)
		return err;

	return count;
}

static ssize_t r2drm_sysfs_set_pio_rotation(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err)
		return err;
	if (val % 90 || val >= 360)
		return -EINVAL;
	priv->disp.pio_rotation = val;
	return count;
}

static ssize_t r2drm_sysfs_set_dma_lpcdr(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err)
		return err;
	priv->disp.dma_lpcdr = val;
	return count;
}

static ssize_t r2drm_sysfs_show_dma_lpcdr(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%08x\n", priv->disp.dma_lpcdr);
}

static ssize_t r2drm_sysfs_show_pio_rotation(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%u\n", priv->disp.pio_rotation);
}

static ssize_t r2drm_sysfs_set_tx_mode(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err)
		return err;
	if (val > 1)
		return -EINVAL;
	priv->disp.use_pio = val;
	return count;
}

static ssize_t r2drm_sysfs_show_tx_mode(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%u\n", priv->disp.use_pio ? 1 : 0);
}

static ssize_t r2drm_sysfs_show_rotation_default(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%u\n", priv->disp.rotation_default);
}

static ssize_t r2drm_sysfs_set_rotation_default(struct device *dev, struct device_attribute *attr,
		       const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	unsigned long val;
	int err;

	err = kstrtoul(buf, 10, &val);
	if (err) {
		return err;
	}

	if (!is_valid_degree(val))
		return -EINVAL;

	priv->disp.rotation_default = val;

	return count;
}

static ssize_t r2drm_sysfs_show_gpio(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	struct ingenic_slcd_display *disp = &priv->disp;

	return sprintf(buf, "reset=%d rd=%d\n",
		disp->gpio_reset ? gpiod_get_value(disp->gpio_reset) : -1,
		disp->gpio_rd ? gpiod_get_value(disp->gpio_rd) : -1);
}

static ssize_t r2drm_sysfs_show_tx_stats(struct device *dev,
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
		(unsigned long long)frames,
		last_prepare, last_tx, last_total,
		(unsigned long long)div_u64(prep_total, n),
		(unsigned long long)div_u64(tx_total, n),
		(unsigned long long)div_u64(total_total, n),
		prep_vmap, prep_loop, prep_sync,
		completion_mode,
		(unsigned long long)eof_ok,
		(unsigned long long)eof_timeouts,
		(unsigned long long)eof_early,
		eof_us,
		panel_sync,
		damage_clips, damage_rects, damage_area, damage_mode,
		(unsigned long long)noop,
		idle_gate,
		(unsigned long long)cache_hits,
		(unsigned long long)cache_misses,
		(unsigned long long)cache_evict,
		display_asleep);
}

static ssize_t r2drm_sysfs_show_completion_mode(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", priv->rt_data.completion_mode);
}

static ssize_t r2drm_sysfs_set_completion_mode(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err)
		return err;
	if (val > 1)
		return -EINVAL;
	priv->rt_data.completion_mode = val;
	return count;
}

static ssize_t r2drm_sysfs_show_idle_gate(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", priv->rt_data.idle_gate);
}

static ssize_t r2drm_sysfs_set_idle_gate(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err)
		return err;
	if (val > 1)
		return -EINVAL;
	priv->rt_data.idle_gate = val;
	if (!val)
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_GATE_MASK, 0);
	return count;
}

static ssize_t r2drm_sysfs_show_panel_power(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", priv->rt_data.display_asleep ? 0 : 1);
}

static ssize_t r2drm_sysfs_set_panel_power(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;
	unsigned long val;
	int err;

	err = kstrtoul(buf, 0, &val);
	if (err)
		return err;
	if (val > 1)
		return -EINVAL;

	mutex_lock(&priv->tx_lock);
	if (!val && !rt->display_asleep && priv->disp.sleep_sequence) {
		r2drm_dma_pause(priv);
		r2drm_execute_panel_sequence_raw(priv, priv->disp.sleep_sequence);
		rt->display_asleep = true;
		rt->dma_src_valid = false;
		rt->panel_sync = false;
	} else if (val && rt->display_asleep &&
		   priv->disp.resume_sequence) {
		r2drm_execute_panel_sequence_raw(priv, priv->disp.resume_sequence);
		rt->display_asleep = false;
		rt->dma_src_valid = false;
		rt->panel_sync = false;
	}
	mutex_unlock(&priv->tx_lock);
	return count;
}

static struct device_attribute r2drm_device_attrs_real[] = {
	__ATTR(rotation_default, S_IRUGO | S_IWUSR,
		r2drm_sysfs_show_rotation_default,
		r2drm_sysfs_set_rotation_default),
	__ATTR(gpio_state, S_IRUGO,
		r2drm_sysfs_show_gpio, NULL),
	__ATTR(pio_fill, S_IWUSR, NULL, r2drm_sysfs_set_pio_fill),
	__ATTR(tx_mode, S_IRUGO | S_IWUSR,
		r2drm_sysfs_show_tx_mode, r2drm_sysfs_set_tx_mode),
	__ATTR(pio_rotation, S_IRUGO | S_IWUSR,
		r2drm_sysfs_show_pio_rotation, r2drm_sysfs_set_pio_rotation),
	__ATTR(dma_lpcdr, S_IRUGO | S_IWUSR,
		r2drm_sysfs_show_dma_lpcdr, r2drm_sysfs_set_dma_lpcdr),
	__ATTR(tx_stats, S_IRUGO,
		r2drm_sysfs_show_tx_stats, NULL),
	__ATTR(completion_mode, S_IRUGO | S_IWUSR,
		r2drm_sysfs_show_completion_mode,
		r2drm_sysfs_set_completion_mode),
	__ATTR(idle_gate, S_IRUGO | S_IWUSR,
		r2drm_sysfs_show_idle_gate, r2drm_sysfs_set_idle_gate),
	__ATTR(panel_power, S_IRUGO | S_IWUSR,
		r2drm_sysfs_show_panel_power, r2drm_sysfs_set_panel_power),
};

static struct attribute *r2drm_device_attrs[] = {
	&r2drm_device_attrs_real[0].attr,
	&r2drm_device_attrs_real[1].attr,
	&r2drm_device_attrs_real[2].attr,
	&r2drm_device_attrs_real[3].attr,
	&r2drm_device_attrs_real[4].attr,
	&r2drm_device_attrs_real[5].attr,
	&r2drm_device_attrs_real[6].attr,
	&r2drm_device_attrs_real[7].attr,
	&r2drm_device_attrs_real[8].attr,
	&r2drm_device_attrs_real[9].attr,
	NULL,
};

static const struct attribute_group r2drm_device_attr_group = {
	.attrs = r2drm_device_attrs,
};

static const uint64_t r2drm_format_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

static int r2drm_rotation_from_mode(struct ingenic_slcd_drm *priv,
		struct drm_display_mode *mode)
{
	struct drm_display_mode *pmode;

	for (int i=0; i<4; i++) {
		pmode = &priv->mode[i];

		if (mode->hdisplay == pmode->hdisplay &&
	    	mode->vdisplay == pmode->vdisplay &&
	    	mode->clock == pmode->clock)
			return i * 90;
	}

	return -1;

}

static void r2drm_set_rotation(struct ingenic_slcd_drm *priv,
		       int deg)
{
	struct ingenic_slcd_display *disp = &priv->disp;

	u16 *seq = NULL;
	bool r = false;

	switch (deg) {
	case 0:
		seq = disp->rotate_sequence_0;
		break;
	case 90:
		seq = disp->rotate_sequence_90;
		r = true;
		break;
	case 180:
		seq = disp->rotate_sequence_180;
		break;
	case 270:
		seq = disp->rotate_sequence_270;
		r = true;
		break;
	default:
		break;
	}

	x1000_slcdc_debug(priv->dev, "panel rotation changed to %d\n", deg);

	r2drm_execute_panel_sequence(priv, seq);
	r2drm_update_panel_window(priv, r);
}

static int r2drm_connector_helper_get_modes(struct drm_connector *connector)
{
	struct ingenic_slcd_drm *priv = drm_device_get_priv(connector->dev);
	struct drm_display_mode *mode;

	int i;
	int deg2idx = priv->disp.rotation_default / 90;

	for (i=0; i<4; i++) {
		mode = drm_mode_duplicate(connector->dev, &priv->mode[i]);
		if (!mode)
			break;

		if (!mode->name[0])
			drm_mode_set_name(mode);

		if (i == deg2idx)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_probed_add(connector, mode);
	}

	return i;
}

static const struct drm_connector_helper_funcs r2drm_connector_helper_funcs = {
	.get_modes = r2drm_connector_helper_get_modes,
};

static const struct drm_connector_funcs r2drm_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static enum drm_mode_status
r2drm_simple_display_pipe_mode_valid(struct drm_simple_display_pipe *pipe,
				    const struct drm_display_mode *mode)
{
	struct ingenic_slcd_drm *priv = drm_device_get_priv(pipe->crtc.dev);
	struct drm_display_mode *pmode;

	for (int i=0; i<4; i++) {
		pmode = &priv->mode[i];

		if (mode->hdisplay == pmode->hdisplay &&
	   	mode->vdisplay == pmode->vdisplay &&
	   	mode->clock == pmode->clock)
			return MODE_OK;
	}

	return MODE_PANEL;
}

static void
r2drm_process_crtc_vblank_event(struct drm_crtc *crtc) {
	struct drm_crtc_state *crtc_state = crtc->state;
	struct drm_pending_vblank_event *vb_event = crtc_state->event;

	if (vb_event) {
		crtc_state->event = NULL;

		spin_lock_irq(&crtc->dev->event_lock);
		if (crtc->state->active && drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, vb_event);
		else
			drm_crtc_send_vblank_event(crtc, vb_event);
		spin_unlock_irq(&crtc->dev->event_lock);
	}
}

static void
r2drm_idle_timer_callback(struct timer_list *t)
{
	struct ingenic_slcd_runtime_data *rt_data = from_timer(rt_data, t, idle_timer);
	struct ingenic_slcd_drm *priv = container_of(rt_data, struct ingenic_slcd_drm, rt_data);

	if (rt_data->dma_running && !priv->disp.preserve_uboot) {
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL, JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
		rt_data->dma_running = false;
		// printk("idle\n");
	}
}

static int r2drm_copy_framebuffer(struct ingenic_slcd_drm *priv,
				  struct drm_framebuffer *fb)
{
	struct iosys_map src[DRM_FORMAT_MAX_PLANES];
	struct iosys_map data[DRM_FORMAT_MAX_PLANES];
	struct iosys_map dst;
	unsigned int dst_pitch = priv->frame_pitch;
	struct drm_rect clip;
	int ret;

	if (!priv->frame_cpu)
		return -ENOMEM;
	if (fb->width > priv->disp.width || fb->height > priv->disp.height)
		return -EINVAL;

	ret = drm_gem_fb_vmap(fb, src, data);
	if (ret)
		return ret;

	iosys_map_set_vaddr(&dst, priv->frame_cpu);
	clip = (struct drm_rect) {
		.x1 = 0, .y1 = 0,
		.x2 = fb->width, .y2 = fb->height,
	};
	drm_fb_memcpy(&dst, &dst_pitch, data, fb, &clip);

	drm_gem_fb_vunmap(fb, src);
	return 0;
}

static void
r2drm_simple_display_pipe_enable(struct drm_simple_display_pipe *pipe,
				     struct drm_crtc_state *crtc_state,
				     struct drm_plane_state *plane_state)
{
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_device *dev = crtc->dev;
	struct ingenic_slcd_drm *priv = drm_device_get_priv(dev);
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;
	struct drm_framebuffer *fb = plane_state->fb;
	struct drm_display_mode *mode = &crtc_state->mode;

	dma_addr_t dst = 0;
	int rotation;

	timer_setup(&rt_data->idle_timer, r2drm_idle_timer_callback, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_GATE_MASK, 0);
	rt_data->dma_src_valid = false;
	rt_data->panel_sync = false;

	if (!priv->disp.preserve_uboot) {
		r2drm_dma_pause(priv);
		rotation = r2drm_rotation_from_mode(priv, mode);
		if (rt_data->rotation != rotation) {
			r2drm_set_rotation(priv, rotation);
			rt_data->rotation = rotation;
		}
		r2drm_execute_panel_sequence(priv, priv->disp.enable_sequence);
	}

	if (rt_data->display_asleep) {
		r2drm_execute_panel_sequence_raw(priv, priv->disp.resume_sequence);
		rt_data->display_asleep = false;
	}

	drm_crtc_vblank_on(crtc);

	x1000_slcdc_debug(priv->dev, "display enabled, fb addr: 0x%08x, mode name: %s\n", dst, mode->name);
}

static void
r2drm_simple_display_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_device *dev = crtc->dev;
	struct ingenic_slcd_drm *priv = drm_device_get_priv(dev);
	struct drm_crtc_state *crtc_state = crtc->state;
	struct drm_pending_vblank_event *vb_event = crtc_state->event;

	del_timer(&priv->rt_data.idle_timer);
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

	if (!priv->disp.preserve_uboot) {
		r2drm_dma_pause(priv);
		r2drm_execute_panel_sequence(priv, priv->disp.disable_sequence);
	}

	if (!priv->rt_data.display_asleep && priv->disp.sleep_sequence) {
		r2drm_dma_pause(priv);
		r2drm_execute_panel_sequence_raw(priv, priv->disp.sleep_sequence);
		priv->rt_data.display_asleep = true;
	}

	x1000_slcdc_debug(priv->dev, "display disabled\n");
}

/* One-pass GEM -> native-order opaque DMA source (270-degree mapping). */
static void r2drm_fb_cache_release(struct ingenic_slcd_drm *priv)
{
	int i;

	for (i = 0; i < R2DRM_FB_CACHE_MAX; i++) {
		struct r2drm_fb_map *slot = &priv->fb_cache[i];

		if (!slot->fb)
			continue;
		drm_gem_fb_vunmap(slot->fb, slot->map);
		drm_framebuffer_put(slot->fb);
		memset(slot, 0, sizeof(*slot));
	}
}

static void r2drm_release_fb_cache(void *data)
{
	struct ingenic_slcd_drm *priv = data;

	mutex_lock(&priv->fb_cache_lock);
	r2drm_fb_cache_release(priv);
	mutex_unlock(&priv->fb_cache_lock);
}

/* Return a persistent mapping for @fb, creating or evicting as needed.
 * Caller must hold fb_cache_lock. */
static int r2drm_fb_cache_get(struct ingenic_slcd_drm *priv,
			      struct drm_framebuffer *fb,
			      struct r2drm_fb_map **out)
{
	struct r2drm_fb_map *slot = NULL;
	int i, ret;

	for (i = 0; i < R2DRM_FB_CACHE_MAX; i++) {
		if (priv->fb_cache[i].fb == fb) {
			priv->fb_cache[i].stamp = ++priv->fb_cache_stamp;
			spin_lock(&priv->rt_data.stat_lock);
			priv->rt_data.stat_cache_hits++;
			spin_unlock(&priv->rt_data.stat_lock);
			*out = &priv->fb_cache[i];
			return 0;
		}
	}
	spin_lock(&priv->rt_data.stat_lock);
	priv->rt_data.stat_cache_misses++;
	spin_unlock(&priv->rt_data.stat_lock);

	for (i = 0; i < R2DRM_FB_CACHE_MAX; i++) {
		if (!priv->fb_cache[i].fb) {
			slot = &priv->fb_cache[i];
			break;
		}
		if (!slot || priv->fb_cache[i].stamp < slot->stamp)
			slot = &priv->fb_cache[i];
	}

	if (slot->fb) {
		spin_lock(&priv->rt_data.stat_lock);
		priv->rt_data.stat_cache_evict++;
		spin_unlock(&priv->rt_data.stat_lock);
		drm_gem_fb_vunmap(slot->fb, slot->map);
		drm_framebuffer_put(slot->fb);
		memset(slot, 0, sizeof(*slot));
	}

	drm_framebuffer_get(fb);
	ret = drm_gem_fb_vmap(fb, slot->map, slot->data);
	if (ret) {
		drm_framebuffer_put(fb);
		memset(slot, 0, sizeof(*slot));
		return ret;
	}
	slot->fb = fb;
	slot->stamp = ++priv->fb_cache_stamp;
	*out = slot;
	return 0;
}

/* Cache-blocked 270-degree transpose of one framebuffer rectangle. */
static void r2drm_transpose_rect(const u32 *src, unsigned pitch_px, u32 *dst,
				 unsigned W, unsigned H,
				 unsigned x1, unsigned y1,
				 unsigned x2, unsigned y2)
{
	unsigned ox0, ox, oy, oy0;

	for (ox0 = x1; ox0 < x2; ox0 += R2DRM_TRANSPOSE_TILE) {
		unsigned ox1 = min(ox0 + R2DRM_TRANSPOSE_TILE, x2);

		for (oy0 = y1; oy0 < y2; oy0 += R2DRM_TRANSPOSE_TILE) {
			unsigned oy1 = min(oy0 + R2DRM_TRANSPOSE_TILE, y2);
			u32 tile[R2DRM_TRANSPOSE_TILE][R2DRM_TRANSPOSE_TILE];

			for (oy = oy0; oy < oy1; oy++) {
				const u32 *row = src + (size_t)oy * pitch_px + ox0;
				u32 *t = tile[oy - oy0];

				for (ox = 0; ox < ox1 - ox0; ox++)
					t[ox] = row[ox] | 0xff000000;
			}

			for (ox = ox0; ox < ox1; ox++) {
				unsigned dy = W - 1 - ox;
				u32 *d = dst + (size_t)dy * H + oy0;
				unsigned tc = ox - ox0;

				for (oy = 0; oy < oy1 - oy0; oy++)
					d[oy] = tile[oy][tc];
			}
		}
	}
}

static unsigned int r2drm_rect_area(const struct drm_rect *r)
{
	return (unsigned int)(r->x2 - r->x1) *
	       (unsigned int)(r->y2 - r->y1);
}

/* Merge two rectangles only when the union is not much larger than their
 * combined area, i.e. they overlap or are close enough that merging is free. */
static void r2drm_merge_damage(struct drm_rect *rects, unsigned int *count)
{
	unsigned int i, j;
	bool changed = true;

	while (changed && *count > 1) {
		changed = false;
		for (i = 0; i < *count && !changed; i++) {
			for (j = i + 1; j < *count; j++) {
				struct drm_rect u;
				u64 merged_area, sum_area;

				u.x1 = min(rects[i].x1, rects[j].x1);
				u.y1 = min(rects[i].y1, rects[j].y1);
				u.x2 = max(rects[i].x2, rects[j].x2);
				u.y2 = max(rects[i].y2, rects[j].y2);
				merged_area = r2drm_rect_area(&u);
				sum_area = (u64)r2drm_rect_area(&rects[i]) +
					   r2drm_rect_area(&rects[j]);
				if (merged_area * 4 <= sum_area * 5) {
					rects[i] = u;
					rects[j] = rects[--(*count)];
					changed = true;
					break;
				}
			}
		}
	}
}

/* Collect the validated damage clips, merge cheap neighbours, and bound the
 * result.  Returns >0 with @rects filled, or 0 when there is no visible
 * damage (@no_damage set). */
static unsigned int r2drm_collect_damage(struct ingenic_slcd_drm *priv,
					 const struct drm_plane_state *old_state,
					 struct drm_plane_state *state,
					 struct drm_rect *rects,
					 bool *no_damage)
{
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect clip, all;
	unsigned int raw = 0, n = 0, i;
	int W = priv->disp.width, H = priv->disp.height;
	u64 sum = 0;
	bool overflow = false;

	*no_damage = false;
	all.x1 = all.y1 = 0x7fffffff;
	all.x2 = all.y2 = 0;

	drm_atomic_helper_damage_iter_init(&iter, old_state, state);
	drm_atomic_for_each_plane_damage(&iter, &clip) {
		clip.x1 = max(clip.x1, 0);
		clip.y1 = max(clip.y1, 0);
		clip.x2 = min(clip.x2, W);
		clip.y2 = min(clip.y2, H);
		if (clip.x2 <= clip.x1 || clip.y2 <= clip.y1)
			continue;
		raw++;
		all.x1 = min(all.x1, clip.x1);
		all.y1 = min(all.y1, clip.y1);
		all.x2 = max(all.x2, clip.x2);
		all.y2 = max(all.y2, clip.y2);
		if (n < R2DRM_MAX_DAMAGE_RECTS)
			rects[n++] = clip;
		else
			overflow = true;
	}

	priv->rt_data.stat_damage_clips = raw;
	if (!raw) {
		*no_damage = true;
		priv->rt_data.stat_damage_rects = 0;
		priv->rt_data.stat_damage_area = 0;
		priv->rt_data.stat_damage_mode = 0;
		return 0;
	}

	if (overflow) {
		n = 1;
		rects[0] = all;
	} else {
		r2drm_merge_damage(rects, &n);
		for (i = 0; i < n; i++)
			sum += r2drm_rect_area(&rects[i]);
		if (n > 1 &&
		    sum + (u64)n * R2DRM_DAMAGE_RECT_OVERHEAD_PX >=
		    (u64)r2drm_rect_area(&all)) {
			n = 1;
			rects[0] = all;
		}
	}

	sum = 0;
	for (i = 0; i < n; i++)
		sum += r2drm_rect_area(&rects[i]);
	priv->rt_data.stat_damage_rects = n;
	priv->rt_data.stat_damage_area = (u32)sum;
	priv->rt_data.stat_damage_mode = n > 1 ? 2 : 1;
	return n;
}

static int r2drm_prepare_dma_from_fb(struct ingenic_slcd_drm *priv,
				     struct drm_framebuffer *fb,
				     const struct drm_rect *rects,
				     unsigned int nrects)
{
	struct r2drm_fb_map *slot;
	const u32 *src;
	u32 *dst = priv->dma_src_cpu;
	unsigned W = priv->disp.width, H = priv->disp.height;
	unsigned pitch_px, i;
	u64 t0, t1, t2, t3;
	int ret;

	if (!dst)
		return -ENOMEM;
	if ((priv->disp.pio_rotation % 360) != 270)
		return -EOPNOTSUPP;
	if (fb->format->format != DRM_FORMAT_XRGB8888)
		return -EOPNOTSUPP;
	if (fb->width != W || fb->height != H)
		return -EINVAL;
	if (fb->pitches[0] < W * 4)
		return -EINVAL;

	t0 = ktime_get_ns();
	mutex_lock(&priv->fb_cache_lock);
	ret = r2drm_fb_cache_get(priv, fb, &slot);
	if (ret) {
		mutex_unlock(&priv->fb_cache_lock);
		return ret;
	}
	t1 = ktime_get_ns();
	if (iosys_map_is_null(&slot->data[0]) || slot->data[0].is_iomem) {
		mutex_unlock(&priv->fb_cache_lock);
		return -EOPNOTSUPP;
	}

	src = slot->data[0].vaddr;
	pitch_px = fb->pitches[0] / 4;
	dma_sync_single_for_cpu(priv->dev, priv->dma_src_dma,
				priv->frame_size, DMA_TO_DEVICE);

	if (!rects || !nrects) {
		r2drm_transpose_rect(src, pitch_px, dst, W, H, 0, 0, W, H);
	} else {
		for (i = 0; i < nrects; i++) {
			unsigned x1 = clamp_t(unsigned, rects[i].x1, 0, W);
			unsigned y1 = clamp_t(unsigned, rects[i].y1, 0, H);
			unsigned x2 = clamp_t(unsigned, rects[i].x2, 0, W);
			unsigned y2 = clamp_t(unsigned, rects[i].y2, 0, H);

			if (x2 > x1 && y2 > y1)
				r2drm_transpose_rect(src, pitch_px, dst, W, H,
						     x1, y1, x2, y2);
		}
	}

	t2 = ktime_get_ns();
	mutex_unlock(&priv->fb_cache_lock);

	dma_sync_single_for_device(priv->dev, priv->dma_src_dma,
				   priv->frame_size, DMA_TO_DEVICE);
	t3 = ktime_get_ns();
	dma_wmb();

	priv->rt_data.stat_prep_vmap_us = (u32)(t1 - t0) / 1000;
	priv->rt_data.stat_prep_loop_us = (u32)(t2 - t1) / 1000;
	priv->rt_data.stat_prep_sync_us = (u32)(t3 - t2) / 1000;
	return 0;
}

static void
r2drm_simple_display_pipe_update(struct drm_simple_display_pipe *pipe,
				     struct drm_plane_state *old_plane_state)
{
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_device *dev = crtc->dev;
	struct ingenic_slcd_drm *priv = drm_device_get_priv(dev);
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;
	struct drm_plane_state *plane_state = pipe->plane.state;
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb = plane_state->fb;
	dma_addr_t dst;
	int rotation;

	if (fb) {
		crtc_state = plane_state->crtc->state;

		/* Preserve+DMA: prepare directly from the GEM mapping into the
		 * native-order opaque DMA buffer, skipping the intermediate
		 * coherent landscape copy. */
		if (priv->disp.preserve_uboot && !priv->disp.use_pio) {
			struct drm_rect rects[R2DRM_MAX_DAMAGE_RECTS];
			const struct drm_rect *dmg;
			unsigned int nrects = 0;
			bool no_damage = false;
			u32 prep_us, tx_us, tot_us;
			unsigned long stat_flags;
			u64 t0, t1, t2, t3;

			if (!rt_data->preserve_switched) {
				rt_data->preserve_switched = true;
				dev_info(priv->dev, "first frame skipped, logo kept\n");
				r2drm_process_crtc_vblank_event(crtc);
				return;
			}

			/* Damage clips are in framebuffer coordinates.  The
			 * iterator yields the full plane when no damage was
			 * supplied (legacy flips still work) and nothing when
			 * an explicit, entirely invisible damage set is used. */
			if (!rt_data->dma_src_valid || !old_plane_state) {
				dmg = NULL;
				rt_data->stat_damage_clips = 0;
				rt_data->stat_damage_rects = 1;
				rt_data->stat_damage_area =
					priv->disp.width * priv->disp.height;
				rt_data->stat_damage_mode = 0;
			} else {
				nrects = r2drm_collect_damage(priv,
							      old_plane_state,
							      plane_state,
							      rects, &no_damage);
				if (nrects) {
					dmg = rects;
				} else if (no_damage && rt_data->panel_sync) {
					/* No visible change and the panel already
					 * shows the shadow: nothing to send. */
					spin_lock(&rt_data->stat_lock);
					rt_data->stat_noop++;
					spin_unlock(&rt_data->stat_lock);
					r2drm_process_crtc_vblank_event(crtc);
					return;
				} else {
					dmg = NULL;
					rt_data->stat_damage_rects = 1;
					rt_data->stat_damage_area =
						priv->disp.width * priv->disp.height;
					rt_data->stat_damage_mode = 0;
				}
			}

			t0 = ktime_get_ns();
			if (r2drm_prepare_dma_from_fb(priv, fb, dmg,
						      dmg ? nrects : 0)) {
				if (r2drm_copy_framebuffer(priv, fb)) {
					dev_err_once(priv->dev,
						     "framebuffer copy failed\n");
					return;
				}
				if (r2drm_prepare_dma_source(priv))
					return;
			}
			rt_data->dma_src_valid = true;
			t1 = ktime_get_ns();
			r2drm_update_hwdesc_fb_phys(priv, priv->dma_src_dma);
			if (r2drm_run_transaction(priv)) {
				rt_data->panel_sync = false;
				dev_warn_ratelimited(priv->dev,
						     "tx: frame not synchronized\n");
			} else {
				rt_data->panel_sync = true;
			}
			t2 = ktime_get_ns();
			r2drm_process_crtc_vblank_event(crtc);
			t3 = ktime_get_ns();

			prep_us = (u32)(t1 - t0) / 1000;
			tx_us = (u32)(t2 - t1) / 1000;
			tot_us = (u32)(t3 - t0) / 1000;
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

		if (r2drm_copy_framebuffer(priv, fb)) {
			dev_err_once(priv->dev, "framebuffer copy failed\n");
			return;
		}
		dst = priv->frame_dma;

		if (priv->disp.preserve_uboot) {
			if (!rt_data->preserve_switched) {
				rt_data->preserve_switched = true;
				dev_info(priv->dev, "first frame skipped, logo kept\n");
				r2drm_process_crtc_vblank_event(crtc);
				return;
			}
			if (priv->disp.use_pio) {
				r2drm_update_hwdesc_fb_phys(priv, dst);
				if (r2drm_pio_frame(priv)) {
					rt_data->panel_sync = false;
					dev_warn_ratelimited(priv->dev,
							     "pio frame failed\n");
				} else {
					rt_data->panel_sync = true;
				}
			} else {
				if (!r2drm_prepare_dma_source(priv)) {
					r2drm_update_hwdesc_fb_phys(priv,
							    priv->dma_src_dma);
					if (r2drm_run_transaction(priv)) {
						rt_data->panel_sync = false;
						dev_warn_ratelimited(priv->dev,
								     "tx: frame not synchronized\n");
					} else {
						rt_data->panel_sync = true;
					}
				}
			}
			/* Completion is published only after the transfer has
			 * drained; this is host-transfer completion, not a
			 * measured panel scanout boundary. */
			r2drm_process_crtc_vblank_event(crtc);
			x1000_slcdc_debug(priv->dev, "frame sent to 0x%08x\n", dst);
			return;
		}

		r2drm_update_hwdesc_fb_phys(priv, dst);

		if (drm_atomic_crtc_needs_modeset(crtc_state)) {
			rotation = r2drm_rotation_from_mode(priv, &crtc_state->mode);

			r2drm_dma_pause(priv);
			r2drm_set_rotation(priv, rotation);
			r2drm_execute_panel_sequence(priv, priv->disp.enable_sequence);

			rt_data->rotation = rotation;
			x1000_slcdc_debug(priv->dev, "modeset done\n");
		}

		x1000_slcdc_debug(priv->dev, "display updated, fb addr: 0x%08x\n", dst);
	} else {
		x1000_slcdc_debug(priv->dev, "display updated\n");
	}

	if (r2drm_run_transaction(priv)) {
		rt_data->panel_sync = false;
		dev_warn_ratelimited(priv->dev, "tx: frame not synchronized\n");
	} else {
		rt_data->panel_sync = true;
	}
	r2drm_process_crtc_vblank_event(crtc);

	mod_timer(&rt_data->idle_timer, jiffies + msecs_to_jiffies(100));
}

static int
r2drm_simple_display_pipe_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	/* PIO frames complete synchronously in .update(). There is no
	 * hardware vblank the atomic helper can wait on, so refuse vblank
	 * gets; the pending event is then sent directly. */
	return -EINVAL;
}

static void
r2drm_simple_display_pipe_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct ingenic_slcd_drm *priv = drm_device_get_priv(pipe->crtc.dev);

	regmap_update_bits(priv->map, JZ_REG_LCD_CTRL,
			   JZ_LCD_CTRL_EOF_IRQ, 0);
	regmap_update_bits(priv->map, JZ_REG_LCD_STATE,
			   JZ_LCD_STATE_EOF_IRQ, 0);

	priv->rt_data.vsync_enabled = false;
	x1000_slcdc_debug(priv->dev, "HW VSYNC disabled\n");
}

static const struct drm_simple_display_pipe_funcs
r2drm_simple_display_pipe_funcs = {
	.mode_valid = r2drm_simple_display_pipe_mode_valid,
	.enable = r2drm_simple_display_pipe_enable,
	.disable = r2drm_simple_display_pipe_disable,
	.update = r2drm_simple_display_pipe_update,
	.enable_vblank = r2drm_simple_display_pipe_enable_vblank,
	.disable_vblank = r2drm_simple_display_pipe_disable_vblank,
};

static const struct drm_mode_config_funcs r2drm_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const struct drm_mode_config_helper_funcs r2drm_mode_config_helpers = {
	/*
	 * Using this function is necessary to commit atomic updates
	 * that need the CRTC to be enabled before a commit, as is
	 * the case with e.g. DSI displays.
	 */
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

static int r2drm_init_modeset(struct ingenic_slcd_drm *priv)
{
	struct device *dev = priv->dev;
	struct ingenic_slcd_display *disp = &priv->disp;
	struct drm_device *drm = &priv->drm;
	struct drm_connector *connector = &priv->connector;
	struct drm_simple_display_pipe *pipe = &priv->pipe;

	uint32_t format = priv->format->format;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret) {
		dev_err(dev, "drmm_mode_config_init() failed: %d\n", ret);
		return ret;
	}

	drm->mode_config.min_width = 16;
	drm->mode_config.max_width = 1024;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_height = 1024;
	drm->mode_config.preferred_depth = priv->format->cpp[0] * 8;
	drm->mode_config.funcs = &r2drm_mode_config_funcs;
	drm->mode_config.helper_private = &r2drm_mode_config_helpers;

	ret = drm_connector_init(drm, connector, &r2drm_connector_funcs,
				 DRM_MODE_CONNECTOR_DPI);
	if (ret) {
		dev_err(dev, "drm_connector_init() failed: %d\n", ret);
		return ret;
	}

	drm_connector_helper_add(connector, &r2drm_connector_helper_funcs);
	drm_connector_set_panel_orientation_with_quirk(connector,
						       DRM_MODE_PANEL_ORIENTATION_UNKNOWN,
						       disp->width, disp->height);

	ret = drm_simple_display_pipe_init(drm, pipe, &r2drm_simple_display_pipe_funcs,
					   &format, 1, r2drm_format_modifiers,
					   connector);

	if (ret) {
		dev_err(dev, "drm_simple_display_pipe_init() failed: %d\n", ret);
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

static void r2drm_release_dma_src(void *data)
{
	struct ingenic_slcd_drm *priv = data;

	if (priv->dma_src_dma)
		dma_unmap_single(priv->dev, priv->dma_src_dma,
				 priv->frame_size, DMA_TO_DEVICE);
	if (priv->dma_src_cpu)
		free_pages_exact(priv->dma_src_cpu, priv->frame_size);
}

static int r2drm_bind(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct ingenic_slcd_drm *priv;
	struct ingenic_slcd_display *disp;
	struct drm_device *drm;
	void __iomem *base;
	struct resource *res;
	struct regmap_config regmap_config;
	unsigned int sz_dma_hwdescs;
	int ret, irq;

	if (IS_ENABLED(CONFIG_OF_RESERVED_MEM)) {
		ret = of_reserved_mem_device_init(dev);

		if (ret && ret != -ENODEV)
			dev_warn(dev, "Failed to get reserved memory: %d\n", ret);

		if (!ret) {
			ret = devm_add_action_or_reset(dev, r2drm_release_rmem, dev);
			if (ret)
				return ret;
		}
	}

	priv = devm_drm_dev_alloc(dev, &r2drm_driver_data,
				  struct ingenic_slcd_drm, drm);
	if (IS_ERR(priv))
		return PTR_ERR(priv);

	priv->dev = dev;
	disp = &priv->disp;
	drm = &priv->drm;

	platform_set_drvdata(pdev, priv);

	if (!r2drm_property_value(dev, "preserve-uboot")) {
		struct regulator *vcc = devm_regulator_get(dev, "vcc");
		struct regulator *vddio = devm_regulator_get(dev, "vddio");

		if (IS_ERR(vcc))
			return dev_err_probe(dev, PTR_ERR(vcc), "Failed to get vcc supply\n");
		if (IS_ERR(vddio))
			return dev_err_probe(dev, PTR_ERR(vddio), "Failed to get vddio supply\n");
		regulator_enable(vcc);
		regulator_enable(vddio);
	}

	priv->clk_lcd = devm_clk_get(dev, "lcd");
	if (IS_ERR(priv->clk_lcd)) {
		dev_err(dev, "Failed to get lcd clock\n");
		return PTR_ERR(priv->clk_lcd);
	}

	{
		struct device_node *cgu_np = of_parse_phandle(dev->of_node, "ingenic,cgu", 0);
		if (cgu_np)
			priv->cgu = of_iomap(cgu_np, 0);
	}

	ret = r2drm_properties_load_examine(priv);
	if (ret)
		return ret;

	if (priv->disp.use_te_irq) {
		unsigned long flags = priv->disp.te_active_low ?
			IRQF_TRIGGER_FALLING : IRQF_TRIGGER_RISING;
		priv->rt_data.te_gpio = devm_gpiod_get(priv->dev, "te", GPIOD_IN);
		if (IS_ERR(priv->rt_data.te_gpio))
			return dev_err_probe(priv->dev, PTR_ERR(priv->rt_data.te_gpio),
					     "Failed to get te-gpios\n");
		else {
			priv->rt_data.te_irq = gpiod_to_irq(priv->rt_data.te_gpio);
			ret = devm_request_irq(priv->dev, priv->rt_data.te_irq,
					       r2drm_te_irq_handler, flags,
					       "r2drm-te", priv);
			if (ret) {
				dev_warn(priv->dev, "TE IRQ request failed: %d\n", ret);
				priv->rt_data.te_irq = 0;
			} else {
				disable_irq_nosync(priv->rt_data.te_irq);
				priv->rt_data.te_irq_enabled = false;
				dev_info(priv->dev, "TE IRQ %d registered\n",
					 priv->rt_data.te_irq);
			}
		}
	}

	ret = r2drm_init_modeset(priv);
	if (ret)
		return ret;

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base)) {
		dev_err(dev, "Failed to get memory resource\n");
		return PTR_ERR(base);
	}

	priv->base = base;

	regmap_config = r2drm_regmap_config;
	regmap_config.max_register = res->end - res->start;
	priv->map = devm_regmap_init_mmio(dev, base, &regmap_config);
	if (IS_ERR(priv->map)) {
		dev_err(dev, "Failed to create regmap\n");
		return PTR_ERR(priv->map);
	}

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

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
	dev_info(dev, "Allocating %u bytes for DMA descriptors\n", sz_dma_hwdescs);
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
	/* Cached, physically contiguous source buffer with streaming DMA
	 * mapping.  Coherent allocations are uncached on this MIPS port and
	 * the per-pixel uncached writes dominated frame preparation. */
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
	ret = devm_add_action_or_reset(dev, r2drm_release_dma_src, priv);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, r2drm_release_fb_cache, priv);
	if (ret)
		return ret;
	dev_info(dev, "frame 0x%08x dma-src 0x%08x (%zu bytes, cached), descriptors 0x%08x\n",
		 (u32)priv->frame_dma, (u32)priv->dma_src_dma, priv->frame_size,
		 (u32)priv->dma_hwdescs_phys);

	r2drm_configure_hwdesc(priv);

	ret = devm_request_irq(dev, irq, r2drm_irq_handler, 0, drm->driver->name, drm);
	if (ret) {
		dev_err(dev, "Unable to install IRQ handler\n");
		return ret;
	}

	ret = r2drm_configure_hardware(priv);
	if (ret) {
		dev_err(dev, "Unable to configure SLCDC hardware\n");
		goto err_devclk_disable;
	}

	ret = drm_dev_register(drm, 0);
	if (ret) {
		dev_err(dev, "Failed to register DRM driver\n");
		goto err_devclk_disable;
	}

	ret = sysfs_create_group(&dev->kobj, &r2drm_device_attr_group);
	if (ret) {
		dev_err(dev, "Failed to register sysfs files\n");
		goto err_devclk_disable;
	}

	drm_fbdev_generic_setup(drm, 0);

	INIT_DELAYED_WORK(&priv->hotplug_work, r2drm_hotplug_work);
	schedule_delayed_work(&priv->hotplug_work, msecs_to_jiffies(1000));

	return 0;

err_devclk_disable:
	clk_disable_unprepare(priv->clk_lcd);

	return ret;
}

static void r2drm_hotplug_work(struct work_struct *work)
{
	struct ingenic_slcd_drm *priv =
		container_of(to_delayed_work(work), struct ingenic_slcd_drm, hotplug_work);

	/* The initial fbdev hotplug can race with panel bring-up. Retry once
	 * the panel has settled so the display pipe is enabled without
	 * requiring a userspace modeset. */
	if (priv->drm.fb_helper)
		drm_fb_helper_hotplug_event(priv->drm.fb_helper);
}

static inline void kfree_if_not_null(void *p) {
	if (p)
		kfree(p);
}

static void r2drm_unbind(struct device *dev)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	struct ingenic_slcd_display *disp = &priv->disp;

	cancel_delayed_work_sync(&priv->hotplug_work);

	mutex_lock(&priv->fb_cache_lock);
	r2drm_fb_cache_release(priv);
	mutex_unlock(&priv->fb_cache_lock);

	r2drm_controller_disable(priv);
	drm_dev_unplug(&priv->drm);

	kfree_if_not_null(&disp->init_sequence);
	kfree_if_not_null(&disp->sleep_sequence);
	kfree_if_not_null(&disp->resume_sequence);
	kfree_if_not_null(&disp->enable_sequence);
	kfree_if_not_null(&disp->disable_sequence);
	kfree_if_not_null(&disp->write_sequence);
	kfree_if_not_null(&disp->window_sequence);
	kfree_if_not_null(&disp->rotate_sequence_0);
	kfree_if_not_null(&disp->rotate_sequence_90);
	kfree_if_not_null(&disp->rotate_sequence_180);
	kfree_if_not_null(&disp->rotate_sequence_270);

	dmam_free_coherent(dev, sizeof(*priv->dma_hwdescs), priv->dma_hwdescs, priv->dma_hwdescs_phys);

	clk_disable_unprepare(priv->clk_lcd);
}

static int r2drm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	return r2drm_bind(dev);
}

static int r2drm_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	r2drm_unbind(dev);
	return 0;
}

static int __maybe_unused r2drm_suspend(struct device *dev)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);

	int ret = drm_mode_config_helper_suspend(&priv->drm);
	if (ret)
		return ret;

	r2drm_controller_disable(priv);
	r2drm_execute_panel_sequence(priv, priv->disp.sleep_sequence);
	r2drm_poll_busy(priv);

	clk_disable_unprepare(priv->clk_lcd);

	dev_info(dev, "suspend\n");

	return 0;
}

static int __maybe_unused r2drm_resume(struct device *dev)
{
	struct ingenic_slcd_drm *priv = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(priv->clk_lcd);
	if (ret) {
		dev_err(dev, "Unable to start SLCDC clock again\n");
		return ret;
	}

	r2drm_execute_panel_sequence(priv, priv->disp.resume_sequence);
	r2drm_poll_busy(priv);
	r2drm_controller_enable(priv);

	dev_info(dev, "resume\n");

	return drm_mode_config_helper_resume(&priv->drm);
}

static SIMPLE_DEV_PM_OPS(r2drm_pm_ops, r2drm_suspend, r2drm_resume);

static const struct of_device_id r2drm_of_match[] = {
	{ .compatible = "ingenic,x1000-slcd", .data = NULL },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, r2drm_of_match);

static struct platform_driver r2drm_driver = {
	.driver = {
		.name = "r2-drm",
		.pm = pm_ptr(&r2drm_pm_ops),
		.of_match_table = of_match_ptr(r2drm_of_match),
	},
	.probe = r2drm_probe,
	.remove = r2drm_remove,
};

static int r2drm_init(void)
{
	if (drm_firmware_drivers_only())
		return -ENODEV;

	return platform_driver_register(&r2drm_driver);
}
module_init(r2drm_init);

static void r2drm_exit(void)
{
	platform_driver_unregister(&r2drm_driver);
}
module_exit(r2drm_exit);

MODULE_AUTHOR("Reimu NotMoe <reimu@sudomaker.com>");
MODULE_DESCRIPTION("DRM driver for Ingenic X1000 series SoCs\n");
MODULE_LICENSE("GPL v2");

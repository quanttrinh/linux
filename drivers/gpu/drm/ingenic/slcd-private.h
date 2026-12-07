/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Internal interfaces for the Ingenic X1000 SLCD display driver.
 */

#ifndef DRIVERS_GPU_DRM_INGENIC_SLCD_PRIVATE_H
#define DRIVERS_GPU_DRM_INGENIC_SLCD_PRIVATE_H

#include "ingenic-slcd-regs.h"

#include <dt-bindings/display/ingenic-slcd.h>

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spinlock.h>
#include <linux/timer.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_of.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

/*
 * Assume a monitor resolution of 96 dpi to
 * get a somewhat reasonable screen size.
 */
#define RES_MM(d)	\
	(((d) * 254ul) / (96ul * 10ul))

#define SIMPLEDRM_MODE(hd, vd)	\
	DRM_SIMPLE_MODE(hd, vd, RES_MM(hd), RES_MM(vd))

/* Tile edge (in pixels) for the cache-blocked 270-degree transpose. */
#define INGENIC_SLCD_TRANSPOSE_TILE	16

/* Bounded multi-rect damage processing. */
#define INGENIC_SLCD_MAX_DAMAGE_RECTS		8
#define INGENIC_SLCD_DAMAGE_RECT_OVERHEAD_PX	512

/*
 * Number of framebuffer GEM mappings kept alive between commits.  Keeping
 * the shmem vmap resident avoids a vmap/vunmap pair (~2 ms) per frame.
 */
#define INGENIC_SLCD_FB_CACHE_MAX	4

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

/*
 * DMA descriptors allocation:
 * desc[0]: cmd[0]: command[0]<7:0> = 0x2c (memory write)
 * desc[1]: dat[0]: pixel data, updated in display pipe functions
 */
struct ingenic_dma_hwdescs {
	struct ingenic_dma_hwdesc hwdesc[3];	/* size: 0x30 */
	uint32_t command[4];			/* size: 0x10 */
};

struct ingenic_slcd_runtime_data {
	bool in_dma_mode;
	bool dma_running;
	bool tx_owned;
	u32 dtimes_dma;
	u32 pitch;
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

enum ingenic_slcd_seq_op {
	INGENIC_SLCD_STEP_CMD16,
	INGENIC_SLCD_STEP_DATA16,
	INGENIC_SLCD_STEP_DELAY_MS,
};

struct ingenic_slcd_seq_step {
	enum ingenic_slcd_seq_op op;
	u32 value;
};

struct ingenic_slcd_sequence {
	struct ingenic_slcd_seq_step *steps;
	unsigned int count;
};

struct ingenic_slcd_display {
	u16 width;
	u16 height;
	u8 buswidth;
	u8 bpp_vram;
	u8 bpp_panel;
	u16 reported_fps;

	u32 bus_max_speed;
	u32 pio_clock;

	bool use_pio;
	u16 pio_rotation;
	bool clkply_active_rising;
	bool fmt_conv;
	u8 sequence_format;

	bool use_te;
	bool bus_speed_advantage;
	bool bootloader_init;
	bool cs_active_high;
	bool wr_active_high;
	bool dc_command_high;

	struct ingenic_slcd_sequence init_sequence;
	struct ingenic_slcd_sequence sleep_sequence;
	struct ingenic_slcd_sequence resume_sequence;
	struct ingenic_slcd_sequence enable_sequence;
	struct ingenic_slcd_sequence disable_sequence;
	struct ingenic_slcd_sequence write_sequence;
	u16 write_cmd;

	struct gpio_desc *gpio_reset, *gpio_rd;
};

struct ingenic_slcd_fb_map {
	struct drm_framebuffer *fb;
	struct iosys_map map[DRM_FORMAT_MAX_PLANES];
	struct iosys_map data[DRM_FORMAT_MAX_PLANES];
	u64 stamp;
};

struct ingenic_slcd_drm {
	/* Driver internals */
	struct ingenic_slcd_runtime_data rt_data;
	struct ingenic_slcd_display disp;

	/* DRM stuff */
	struct drm_device drm;
	struct drm_display_mode mode[4];
	const struct drm_format_info *format;
	struct drm_connector connector;
	struct drm_simple_display_pipe pipe;

	/* Hardware stuff */
	struct device *dev;
	struct regmap *map;
	void __iomem *base;
	struct clk *clk_lcd;

	struct ingenic_dma_hwdescs *dma_hwdescs;
	dma_addr_t dma_hwdescs_phys;

	/*
	 * Coherent transfer buffer: hostile-cache-free staging for the SLCD
	 * DMA engine. The GEM framebuffer is copied here on every update.
	 */
	void *frame_cpu;
	dma_addr_t frame_dma;
	size_t frame_size;
	unsigned int frame_pitch;

	/* DMA source: same rotated word order that PIO emits. */
	void *dma_src_cpu;
	dma_addr_t dma_src_dma;

	/* Scratch tile for the cache-blocked transpose (kept off the stack). */
	u32 (*transpose_tile)[INGENIC_SLCD_TRANSPOSE_TILE];

	struct mutex tx_lock;

	/* Persistent GEM mappings, keyed by framebuffer. */
	struct ingenic_slcd_fb_map fb_cache[INGENIC_SLCD_FB_CACHE_MAX];
	u64 fb_cache_stamp;
	struct mutex fb_cache_lock;

	struct delayed_work hotplug_work;
};

struct ingenic_slcd_drm_bridge {
	struct drm_encoder encoder;
	struct drm_bridge bridge, *next_bridge;

	struct drm_bus_cfg bus_cfg;
};

#define x1000_slcdc_debug(dev, fmt, ...)	no_printk(fmt, ##__VA_ARGS__)

static inline struct ingenic_slcd_drm_bridge *
to_ingenic_slcd_bridge(struct drm_encoder *encoder)
{
	return container_of(encoder, struct ingenic_slcd_drm_bridge, encoder);
}

static inline struct ingenic_slcd_drm *
drm_device_get_priv(struct drm_device *drm)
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

/* Image preparation (slcd-image.c). */
int ingenic_slcd_copy_framebuffer(struct ingenic_slcd_drm *priv,
				  struct drm_framebuffer *fb);
void ingenic_slcd_fb_cache_release(struct ingenic_slcd_drm *priv);
void ingenic_slcd_release_fb_cache(void *data);
int ingenic_slcd_prepare_dma_source(struct ingenic_slcd_drm *priv);
int ingenic_slcd_prepare_dma_from_fb(struct ingenic_slcd_drm *priv,
				     struct drm_framebuffer *fb,
				     const struct drm_rect *rects,
				     unsigned int nrects);
void ingenic_slcd_release_dma_src(void *data);
unsigned int ingenic_slcd_collect_damage(struct ingenic_slcd_drm *priv,
					 const struct drm_plane_state *old_state,
					 struct drm_plane_state *new_state,
					 struct drm_rect *rects,
					 bool *no_damage);

/* Hardware transport (ingenic-slcd-hw.c). */
void ingenic_slcd_quick_enable(struct ingenic_slcd_drm *priv);
void ingenic_slcd_quick_disable(struct ingenic_slcd_drm *priv);
int ingenic_slcd_poll_busy_timeout(struct ingenic_slcd_drm *priv);
int ingenic_slcd_poll_busy(struct ingenic_slcd_drm *priv);
void ingenic_slcd_pio_write_command(struct ingenic_slcd_drm *priv, u16 cmd);
void ingenic_slcd_pio_write_data(struct ingenic_slcd_drm *priv, u16 dat);
int ingenic_slcd_pio_write_data_fast(struct ingenic_slcd_drm *priv, u32 dat);
void ingenic_slcd_set_clock_rate(struct ingenic_slcd_drm *priv,
				 unsigned long rate, const char *what);
void ingenic_slcd_set_pio_mode(struct ingenic_slcd_drm *priv);
void ingenic_slcd_configure_hwdesc(struct ingenic_slcd_drm *priv);
void ingenic_slcd_update_hwdesc_fb_phys(struct ingenic_slcd_drm *priv,
					dma_addr_t fb_phys);
void ingenic_slcd_dma_pause(struct ingenic_slcd_drm *priv);
int ingenic_slcd_run_transaction(struct ingenic_slcd_drm *priv);
void ingenic_slcd_controller_enable(struct ingenic_slcd_drm *priv);
void ingenic_slcd_controller_disable(struct ingenic_slcd_drm *priv);
irqreturn_t ingenic_slcd_irq_handler(int irq, void *arg);

/* Display protocol (slcd-display.c). */
void ingenic_slcd_sequence_free(struct ingenic_slcd_sequence *seq);
int ingenic_slcd_sequence_parse(struct device *dev, const char *prop,
				struct ingenic_slcd_sequence *seq);
int ingenic_slcd_sequence_execute(struct ingenic_slcd_drm *priv,
				  const struct ingenic_slcd_sequence *seq);
void ingenic_slcd_reset_panel(struct ingenic_slcd_drm *priv);
int ingenic_slcd_pio_fill(struct ingenic_slcd_drm *priv, u32 color);
int ingenic_slcd_pio_frame(struct ingenic_slcd_drm *priv);

#endif /* DRIVERS_GPU_DRM_INGENIC_SLCD_PRIVATE_H */

// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Image preparation for the Ingenic X1000 SLCD driver: framebuffer cache,
 * 270-degree transpose and damage handling.
 */

#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/iosys-map.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/time64.h>

#include <drm/drm_damage_helper.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_rect.h>

#include "slcd-private.h"

/* XRGB8888 pixel size in bytes. */
#define INGENIC_SLCD_XRGB8888_BPP	4

/* Force an opaque alpha channel in the panel's 32-bit DMA words. */
#define INGENIC_SLCD_ALPHA_OPAQUE	0xff000000

int ingenic_slcd_copy_framebuffer(struct ingenic_slcd_drm *priv,
				  struct drm_framebuffer *fb)
{
	struct iosys_map src[DRM_FORMAT_MAX_PLANES];
	struct iosys_map data[DRM_FORMAT_MAX_PLANES];
	struct iosys_map dst;
	unsigned int dst_pitch = priv->frame_pitch;
	struct drm_rect clip;
	int ret;

	if (!priv->frame_cpu) {
		return -ENOMEM;
	}
	if (fb->width > priv->disp.width ||
	    fb->height > priv->disp.height) {
		return -EINVAL;
	}

	ret = drm_gem_fb_vmap(fb, src, data);
	if (ret) {
		return ret;
	}

	iosys_map_set_vaddr(&dst, priv->frame_cpu);
	clip = (struct drm_rect) {
		.x1 = 0, .y1 = 0,
		.x2 = fb->width, .y2 = fb->height,
	};
	drm_fb_memcpy(&dst, &dst_pitch, data, fb, &clip);

	drm_gem_fb_vunmap(fb, src);
	return 0;
}

void ingenic_slcd_fb_cache_release(struct ingenic_slcd_drm *priv)
{
	int i;

	for (i = 0; i < INGENIC_SLCD_FB_CACHE_MAX; i++) {
		struct ingenic_slcd_fb_map *slot = &priv->fb_cache[i];

		if (!slot->fb) {
			continue;
		}
		drm_gem_fb_vunmap(slot->fb, slot->map);
		drm_framebuffer_put(slot->fb);
		memset(slot, 0, sizeof(*slot));
	}
}

void ingenic_slcd_release_fb_cache(void *data)
{
	struct ingenic_slcd_drm *priv = data;

	mutex_lock(&priv->fb_cache_lock);
	ingenic_slcd_fb_cache_release(priv);
	mutex_unlock(&priv->fb_cache_lock);
}

/*
 * Return a persistent mapping for @fb, creating or evicting as needed.
 * Caller must hold fb_cache_lock.
 */
static int ingenic_slcd_fb_cache_get(struct ingenic_slcd_drm *priv,
				     struct drm_framebuffer *fb,
				     struct ingenic_slcd_fb_map **out)
{
	struct ingenic_slcd_fb_map *slot = NULL;
	int i, ret;

	for (i = 0; i < INGENIC_SLCD_FB_CACHE_MAX; i++) {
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

	for (i = 0; i < INGENIC_SLCD_FB_CACHE_MAX; i++) {
		if (!priv->fb_cache[i].fb) {
			slot = &priv->fb_cache[i];
			break;
		}
		if (!slot || priv->fb_cache[i].stamp < slot->stamp) {
			slot = &priv->fb_cache[i];
		}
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
static void ingenic_slcd_transpose_rect(const u32 *src, unsigned int pitch_px,
					u32 *dst, unsigned int W,
					unsigned int H, unsigned int x1,
					unsigned int y1, unsigned int x2,
					unsigned int y2,
					u32 (*tile)[INGENIC_SLCD_TRANSPOSE_TILE])
{
	unsigned int ox0, ox, oy, oy0;

	for (ox0 = x1; ox0 < x2; ox0 += INGENIC_SLCD_TRANSPOSE_TILE) {
		unsigned int ox1 = min(ox0 + INGENIC_SLCD_TRANSPOSE_TILE, x2);

		for (oy0 = y1; oy0 < y2; oy0 += INGENIC_SLCD_TRANSPOSE_TILE) {
			unsigned int oy1 = min(oy0 +
					       INGENIC_SLCD_TRANSPOSE_TILE, y2);

			for (oy = oy0; oy < oy1; oy++) {
				const u32 *row = src +
						 (size_t)oy * pitch_px + ox0;
				u32 *t = tile[oy - oy0];

				for (ox = 0; ox < ox1 - ox0; ox++) {
					t[ox] = row[ox] |
						INGENIC_SLCD_ALPHA_OPAQUE;
				}
			}

			for (ox = ox0; ox < ox1; ox++) {
				unsigned int dy = W - 1 - ox;
				u32 *d = dst + (size_t)dy * H + oy0;
				unsigned int tc = ox - ox0;

				for (oy = 0; oy < oy1 - oy0; oy++) {
					d[oy] = tile[oy][tc];
				}
			}
		}
	}
}

static unsigned int ingenic_slcd_rect_area(const struct drm_rect *r)
{
	return (unsigned int)(r->x2 - r->x1) *
	       (unsigned int)(r->y2 - r->y1);
}

/*
 * Merge two rectangles only when the union is not much larger than their
 * combined area, i.e. they overlap or are close enough that merging is free.
 */
static void ingenic_slcd_merge_damage(struct drm_rect *rects,
				      unsigned int *count)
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
				merged_area = ingenic_slcd_rect_area(&u);
				sum_area =
					(u64)ingenic_slcd_rect_area(&rects[i]);
				sum_area += ingenic_slcd_rect_area(&rects[j]);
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

/*
 * Collect the validated damage clips, merge cheap neighbours, and bound the
 * result.  Returns >0 with @rects filled, or 0 when there is no visible
 * damage (@no_damage set).
 */
unsigned int ingenic_slcd_collect_damage(struct ingenic_slcd_drm *priv,
					 const struct drm_plane_state *old_state,
					 struct drm_plane_state *state,
					 struct drm_rect *rects,
					 bool *no_damage)
{
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect clip, all;
	unsigned int raw = 0;
	unsigned int n = 0;
	unsigned int i;
	int W = priv->disp.width;
	int H = priv->disp.height;
	u64 sum = 0;
	bool overflow = false;

	*no_damage = false;
	all.x1 = INT_MAX;
	all.y1 = INT_MAX;
	all.x2 = 0;
	all.y2 = 0;

	drm_atomic_helper_damage_iter_init(&iter, old_state, state);
	drm_atomic_for_each_plane_damage(&iter, &clip) {
		clip.x1 = max(clip.x1, 0);
		clip.y1 = max(clip.y1, 0);
		clip.x2 = min(clip.x2, W);
		clip.y2 = min(clip.y2, H);
		if (clip.x2 <= clip.x1 || clip.y2 <= clip.y1) {
			continue;
		}
		raw++;
		all.x1 = min(all.x1, clip.x1);
		all.y1 = min(all.y1, clip.y1);
		all.x2 = max(all.x2, clip.x2);
		all.y2 = max(all.y2, clip.y2);
		if (n < INGENIC_SLCD_MAX_DAMAGE_RECTS) {
			rects[n++] = clip;
		} else {
			overflow = true;
		}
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
		ingenic_slcd_merge_damage(rects, &n);
		for (i = 0; i < n; i++) {
			sum += ingenic_slcd_rect_area(&rects[i]);
		}
		if (n > 1 &&
		    sum + (u64)n * INGENIC_SLCD_DAMAGE_RECT_OVERHEAD_PX >=
		    (u64)ingenic_slcd_rect_area(&all)) {
			n = 1;
			rects[0] = all;
		}
	}

	sum = 0;
	for (i = 0; i < n; i++) {
		sum += ingenic_slcd_rect_area(&rects[i]);
	}
	priv->rt_data.stat_damage_rects = n;
	priv->rt_data.stat_damage_area = (u32)sum;
	/* 1 = single rectangle, 2 = merged multi-rectangle set. */
	priv->rt_data.stat_damage_mode = n > 1 ? 2 : 1;
	return n;
}

int ingenic_slcd_prepare_dma_from_fb(struct ingenic_slcd_drm *priv,
				     struct drm_framebuffer *fb,
				     const struct drm_rect *rects,
				     unsigned int nrects)
{
	struct ingenic_slcd_fb_map *slot;
	const u32 *src;
	unsigned int pitch_px;
	unsigned int i;
	unsigned int W = priv->disp.width;
	unsigned int H = priv->disp.height;
	u32 (*tile)[INGENIC_SLCD_TRANSPOSE_TILE] = priv->transpose_tile;
	u32 *dst = priv->dma_src_cpu;
	u64 t0, t1, t2, t3;
	int ret;

	if (!dst) {
		return -ENOMEM;
	}
	if ((priv->disp.pio_rotation % 360) != 270) {
		return -EOPNOTSUPP;
	}
	if (fb->format->format != DRM_FORMAT_XRGB8888) {
		return -EOPNOTSUPP;
	}
	if (fb->width != W || fb->height != H) {
		return -EINVAL;
	}
	if (fb->pitches[0] < W * INGENIC_SLCD_XRGB8888_BPP) {
		return -EINVAL;
	}

	t0 = ktime_get_ns();
	mutex_lock(&priv->fb_cache_lock);
	ret = ingenic_slcd_fb_cache_get(priv, fb, &slot);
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
	pitch_px = fb->pitches[0] / INGENIC_SLCD_XRGB8888_BPP;
	dma_sync_single_for_cpu(priv->dev, priv->dma_src_dma,
				priv->frame_size, DMA_TO_DEVICE);

	if (!rects || !nrects) {
		ingenic_slcd_transpose_rect(src, pitch_px, dst, W, H, 0, 0,
					    W, H, tile);
	} else {
		for (i = 0; i < nrects; i++) {
			const struct drm_rect *r = &rects[i];
			unsigned int x1 = clamp_t(unsigned int, r->x1, 0, W);
			unsigned int y1 = clamp_t(unsigned int, r->y1, 0, H);
			unsigned int x2 = clamp_t(unsigned int, r->x2, 0, W);
			unsigned int y2 = clamp_t(unsigned int, r->y2, 0, H);

			if (x2 > x1 && y2 > y1) {
				ingenic_slcd_transpose_rect(src, pitch_px,
							    dst, W, H, x1, y1,
							    x2, y2, tile);
			}
		}
	}

	t2 = ktime_get_ns();
	mutex_unlock(&priv->fb_cache_lock);

	dma_sync_single_for_device(priv->dev, priv->dma_src_dma,
				   priv->frame_size, DMA_TO_DEVICE);
	t3 = ktime_get_ns();
	dma_wmb();

	priv->rt_data.stat_prep_vmap_us = (u32)(t1 - t0) / NSEC_PER_USEC;
	priv->rt_data.stat_prep_loop_us = (u32)(t2 - t1) / NSEC_PER_USEC;
	priv->rt_data.stat_prep_sync_us = (u32)(t3 - t2) / NSEC_PER_USEC;
	return 0;
}

/* One-pass GEM -> native-order opaque DMA source (270-degree mapping). */
int ingenic_slcd_prepare_dma_source(struct ingenic_slcd_drm *priv)
{
	const u32 *src = priv->frame_cpu;
	u32 *dst = priv->dma_src_cpu;
	unsigned int W = priv->disp.width;
	unsigned int H = priv->disp.height;
	unsigned int rot = priv->disp.pio_rotation % 360;
	unsigned int ow = (rot == 90 || rot == 270) ? H : W;
	unsigned int oh = (rot == 90 || rot == 270) ? W : H;
	unsigned int i;

	if (!dst) {
		return -ENOMEM;
	}

	for (i = 0; i < ow * oh; i++) {
		unsigned int ox = i % ow;
		unsigned int oy = i / ow;
		unsigned int sx, sy;

		switch (rot) {
		case 90: {
			sx = oy;
			sy = H - 1 - ox;
			break;
		}
		case 180: {
			sx = W - 1 - ox;
			sy = H - 1 - oy;
			break;
		}
		case 270: {
			sx = W - 1 - oy;
			sy = ox;
			break;
		}
		default: {
			sx = ox;
			sy = oy;
			break;
		}
		}
		/*
		 * The LCDC DMA pipeline treats the upper byte as alpha.
		 * XRGB8888 sources carry 0x00 there, which the panel renders
		 * as fully transparent. Force opaque alpha.
		 */
		dst[i] = src[sy * W + sx] | INGENIC_SLCD_ALPHA_OPAQUE;
	}
	dma_wmb();
	return 0;
}

void ingenic_slcd_release_dma_src(void *data)
{
	struct ingenic_slcd_drm *priv = data;

	if (priv->dma_src_dma) {
		dma_unmap_single(priv->dev, priv->dma_src_dma,
				 priv->frame_size, DMA_TO_DEVICE);
	}
	if (priv->dma_src_cpu) {
		free_pages_exact(priv->dma_src_cpu, priv->frame_size);
	}
}

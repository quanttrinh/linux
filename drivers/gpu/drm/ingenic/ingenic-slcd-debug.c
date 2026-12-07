// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Debug interface for the Ingenic X1000 SLCD driver.
 */

#include <linux/debugfs.h>
#include <linux/gpio/consumer.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>

#include "slcd-private.h"

static int ingenic_slcd_debug_tx_mode_get(void *data, u64 *val)
{
	struct ingenic_slcd_drm *priv = data;

	*val = priv->disp.use_pio ? 1 : 0;
	return 0;
}

static int ingenic_slcd_debug_tx_mode_set(void *data, u64 val)
{
	struct ingenic_slcd_drm *priv = data;

	if (val > 1) {
		return -EINVAL;
	}

	priv->disp.use_pio = val;
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(ingenic_slcd_tx_mode_fops,
			 ingenic_slcd_debug_tx_mode_get,
			 ingenic_slcd_debug_tx_mode_set, "%llu\n");

static int ingenic_slcd_debug_pio_rotation_get(void *data, u64 *val)
{
	struct ingenic_slcd_drm *priv = data;

	*val = priv->disp.pio_rotation;
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(ingenic_slcd_pio_rotation_fops,
			 ingenic_slcd_debug_pio_rotation_get, NULL, "%llu\n");

static int ingenic_slcd_debug_completion_mode_get(void *data, u64 *val)
{
	struct ingenic_slcd_drm *priv = data;

	*val = priv->rt_data.completion_mode;
	return 0;
}

static int ingenic_slcd_debug_completion_mode_set(void *data, u64 val)
{
	struct ingenic_slcd_drm *priv = data;

	if (val > 1) {
		return -EINVAL;
	}

	priv->rt_data.completion_mode = val;
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(ingenic_slcd_completion_mode_fops,
			 ingenic_slcd_debug_completion_mode_get,
			 ingenic_slcd_debug_completion_mode_set, "%llu\n");

static int ingenic_slcd_debug_idle_gate_get(void *data, u64 *val)
{
	struct ingenic_slcd_drm *priv = data;

	*val = priv->rt_data.idle_gate;
	return 0;
}

static int ingenic_slcd_debug_idle_gate_set(void *data, u64 val)
{
	struct ingenic_slcd_drm *priv = data;

	if (val > 1) {
		return -EINVAL;
	}

	priv->rt_data.idle_gate = val;
	if (!val) {
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_GATE_MASK, 0);
	}

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(ingenic_slcd_idle_gate_fops,
			 ingenic_slcd_debug_idle_gate_get,
			 ingenic_slcd_debug_idle_gate_set, "%llu\n");

static int ingenic_slcd_debug_panel_power_get(void *data, u64 *val)
{
	struct ingenic_slcd_drm *priv = data;

	*val = priv->rt_data.display_asleep ? 0 : 1;
	return 0;
}

static int ingenic_slcd_debug_panel_power_set(void *data, u64 val)
{
	struct ingenic_slcd_drm *priv = data;
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;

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

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(ingenic_slcd_panel_power_fops,
			 ingenic_slcd_debug_panel_power_get,
			 ingenic_slcd_debug_panel_power_set, "%llu\n");

static int ingenic_slcd_debug_pio_fill_set(void *data, u64 val)
{
	struct ingenic_slcd_drm *priv = data;

	return ingenic_slcd_pio_fill(priv, (u32)val);
}

DEFINE_DEBUGFS_ATTRIBUTE(ingenic_slcd_pio_fill_fops, NULL,
			 ingenic_slcd_debug_pio_fill_set, "%llu\n");

static int ingenic_slcd_debug_gpio_state_show(struct seq_file *s, void *data)
{
	struct ingenic_slcd_drm *priv = s->private;
	struct ingenic_slcd_display *disp = &priv->disp;

	seq_printf(s, "reset=%d rd=%d\n",
		   disp->gpio_reset ? gpiod_get_value(disp->gpio_reset) : -1,
		   disp->gpio_rd ? gpiod_get_value(disp->gpio_rd) : -1);

	return 0;
}

DEFINE_SHOW_ATTRIBUTE(ingenic_slcd_debug_gpio_state);

static int ingenic_slcd_debug_tx_stats_show(struct seq_file *s, void *data)
{
	struct ingenic_slcd_drm *priv = s->private;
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

	seq_printf(s,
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

	return 0;
}

DEFINE_SHOW_ATTRIBUTE(ingenic_slcd_debug_tx_stats);

void ingenic_slcd_debugfs_init(struct ingenic_slcd_drm *priv)
{
	struct dentry *dir;

	dir = debugfs_create_dir(dev_name(priv->dev), NULL);
	if (IS_ERR_OR_NULL(dir)) {
		priv->debugfs_dir = NULL;
		return;
	}

	priv->debugfs_dir = dir;

	debugfs_create_file("gpio_state", 0444, dir, priv,
			    &ingenic_slcd_debug_gpio_state_fops);
	debugfs_create_file("pio_fill", 0200, dir, priv,
			    &ingenic_slcd_pio_fill_fops);
	debugfs_create_file("tx_mode", 0644, dir, priv,
			    &ingenic_slcd_tx_mode_fops);
	debugfs_create_file("pio_rotation", 0444, dir, priv,
			    &ingenic_slcd_pio_rotation_fops);
	debugfs_create_file("tx_stats", 0444, dir, priv,
			    &ingenic_slcd_debug_tx_stats_fops);
	debugfs_create_file("completion_mode", 0644, dir, priv,
			    &ingenic_slcd_completion_mode_fops);
	debugfs_create_file("idle_gate", 0644, dir, priv,
			    &ingenic_slcd_idle_gate_fops);
	debugfs_create_file("panel_power", 0644, dir, priv,
			    &ingenic_slcd_panel_power_fops);
}

void ingenic_slcd_debugfs_remove(struct ingenic_slcd_drm *priv)
{
	debugfs_remove_recursive(priv->debugfs_dir);
	priv->debugfs_dir = NULL;
}

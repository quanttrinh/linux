// SPDX-License-Identifier: GPL-2.0-or-later
//
// HiBy R2 II board profile for the Ingenic X1000 SLCD core.

#include <linux/module.h>
#include <linux/of.h>

#include "ingenic-slcd-drm.h"

static const struct ingenic_slcd_board r2ii_board = {
	.name = "hiby,r2ii",
	.width = 480,
	.height = 360,
	.buswidth = 16,
	.bpp_vram = 32,
	.bpp_panel = 16,
	.reported_fps = 60,
	.bus_max_speed = 21428571,
	.pio_clock = 42857143,
	.lcd_lpcdr = 0x9000000d,
	.dma_lpcdr = 0x8000000e,
	.init_mcfg_new = 0x1,
	.init_mctrl = 0x5,
	.hw_mcfg = 0x00001400,
	.hw_mctrl = 0x00000115,
	.hw_mcfg_new = 0x00004001,
	.hw_wtime = 0,
	.hw_tas = 0,
	.hw_lcdc_cfg = 0,
	.hw_lcdc_vat = 0,
	.desc_cpos = 0x2D000000,
	.desc_descsize = 0xFF1671DF,
	.desc_cmd_data = 0x4402A300,
	.desc_cmd_command = 0x24000001,
	.use_pio = false,
	.pio_rotation = 270,
	.clkply_active_rising = false,
	.fmt_conv = true,
	.sequence_format = 0,
	.use_te = false,
	.bus_speed_advantage = true,
	/* The full driver-init path needs the panel/bridge reset and power
	 * sequencing, which is not documented yet.  Keep the bootloader's
	 * initialized panel and take over the framebuffer. */
	.bootloader_init = true,
};

const struct of_device_id ingenic_slcd_of_match[] = {
	{ .compatible = "hiby,r2ii", .data = &r2ii_board },
	{ .compatible = "ingenic,x1000-slcd", .data = NULL },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, ingenic_slcd_of_match);

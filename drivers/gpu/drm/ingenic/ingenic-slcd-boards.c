// SPDX-License-Identifier: GPL-2.0-or-later
//
// Board registry for the Ingenic X1000 SLCD core.
//
// Keep the compatible strings and the profiles they select here, not in the
// generic core.  Adding a board means adding its profile object to the
// composite driver and one entry to this table.

#include <linux/module.h>

#include "ingenic-slcd-drm.h"
#include "ingenic-r2-drm.h"

const struct of_device_id ingenic_slcd_of_match[] = {
	{ .compatible = "hiby,r2ii", .data = &ingenic_r2ii_board },
	{ .compatible = "ingenic,x1000-slcd", .data = NULL },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, ingenic_slcd_of_match);

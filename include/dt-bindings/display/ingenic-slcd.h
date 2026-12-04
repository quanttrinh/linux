/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Ingenic SLCD display sequence opcodes.
 *
 * Each sequence property is an array of fixed opcode/argument pairs.
 * The argument for COMMAND16 and DATA16 must fit in 16 bits; DELAY_MS is
 * measured in milliseconds.
 */

#ifndef _DT_BINDINGS_DISPLAY_INGENIC_SLCD_H
#define _DT_BINDINGS_DISPLAY_INGENIC_SLCD_H

#define INGENIC_SLCD_SEQ_COMMAND16	1
#define INGENIC_SLCD_SEQ_DATA16		2
#define INGENIC_SLCD_SEQ_DELAY_MS	3

#endif /* _DT_BINDINGS_DISPLAY_INGENIC_SLCD_H */

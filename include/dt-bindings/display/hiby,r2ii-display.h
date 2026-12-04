/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * HiBy R2 II display assembly sequence opcodes.
 *
 * Each sequence property is an array of fixed opcode/argument pairs.
 * The argument for COMMAND16 and DATA16 must fit in 16 bits; DELAY_MS is
 * measured in milliseconds.
 */

#ifndef _DT_BINDINGS_DISPLAY_HIBY_R2II_DISPLAY_H
#define _DT_BINDINGS_DISPLAY_HIBY_R2II_DISPLAY_H

#define HIBY_R2II_SEQ_COMMAND16	1
#define HIBY_R2II_SEQ_DATA16	2
#define HIBY_R2II_SEQ_DELAY_MS	3

#endif /* _DT_BINDINGS_DISPLAY_HIBY_R2II_DISPLAY_H */

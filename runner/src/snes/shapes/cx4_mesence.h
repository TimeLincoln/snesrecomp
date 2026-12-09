/*
 * cx4_mesence: the Cx4 instruction table of the mesence model, built by rule from MesenCE's Cx4 (Core/SNES/Coprocessors/CX4/Cx4.Instructions.cpp, Cx4.cpp), not by probing a core.
 *
 * Same format as cx4_shapes.h (Cx4ShapeTable: shapes, index[opcode][taken], mask, per-reference parameters) and the same edges (one per opcode, at offset 0).
 * Rules (each cited in cx4_mesence.c): every opcode ends with Step(1) (Exec, 99); a taken Branch/JSR adds Step(2) (261-282), RTS Step(2) (284-288), a taken Skip Step(1)
 * (241-259); WAIT steps the pending bus delay (234-239); STOP halts; the opcodes that read a source register (GetSourceValue 102-168) start a background bus
 * access when the source is $2E (ROM) or $2F (RAM), Store (628-635) starts a write when its destination is $2E/$2F. A started access leaves a WAIT costing
 * max(wait, 1) (Step, Cx4.cpp:108-128). A program page load is 512 byte reads of (1 + ROM wait) cycles (Cx4.cpp:187-203, GetAccessDelay 251-263).
 *
 * The chip keeps its own clock: 20,000,000 Hz against the 21,477,270 Hz master clock (Cx4.cpp:58, SnesConsole.cpp:214).
 */
#ifndef SNES_SHAPES_CX4_MESENCE_H
#define SNES_SHAPES_CX4_MESENCE_H
#include "cx4_shapes.h"

extern const ChipClockRatio cx4_mesence_ratio;
const Cx4ShapeTable *cx4_mesence_table(void);   /* process-wide; NULL only on a rule error */
const QmShapeTable *cx4_mesence_descriptor(void);
int cx4_mesence_register(void);   /* the instruction table under ("cx4", SHAPE_REF_MESENCE), experimental; 0 on success */
#endif

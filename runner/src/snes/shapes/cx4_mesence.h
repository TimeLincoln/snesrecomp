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

/* Step edges (spec 5.3): rows at every Step boundary of the instruction. Cx4::Run tests the target only between instructions (Cx4.cpp:60-100) and Exec runs whole, so the instruction start
 * (offset 0, QM_EDGE_MEMBER_END) is cuttable by every event kind and the boundary between an extra Step(2)/Step(1) and the instruction's own Step(1) (Cx4.Instructions.cpp:261-288, 99) is an
 * explicit "not cuttable here" row (cut_mask 0); WAIT's boundary after its pending-delay step (234-239) is runtime-dependent: a row at offset 0 with QM_EDGE_RUNTIME and an empty mask. */
typedef struct Cx4MesenceTable {
  Cx4ShapeTable base;                     /* first member: the descriptor's `table` is usable as a Cx4ShapeTable */
  QmEdge edge[CX4_SHAPE_MAX][3];          /* per shape of base.shape */
  uint8_t nedge[CX4_SHAPE_MAX];
  uint64_t hash;                          /* base entries + edges */
} Cx4MesenceTable;
extern const ChipClockRatio cx4_mesence_ratio;
const Cx4ShapeTable *cx4_mesence_table(void);   /* process-wide; NULL only on a rule error */
const Cx4MesenceTable *cx4_mesence_full(void);   /* the table with its edge rows */
uint64_t cx4_mesence_hash(const Cx4MesenceTable *t);
const QmShapeTable *cx4_mesence_descriptor(void);
int cx4_mesence_register(void);   /* the instruction table under ("cx4", SHAPE_REF_MESENCE), experimental; 0 on success */
#endif

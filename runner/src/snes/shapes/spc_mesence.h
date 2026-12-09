/*
 * spc_mesence: the SPC700 instruction table of the mesence model, built by rule from MesenCE's step functions (Core/SNES/Spc.Instructions.cpp), not by probing a core.
 *
 * MesenCE runs the SPC700 as a state machine with one bus cycle per call of Spc::ProcessCycle (Spc.Instructions.cpp:21-50): opcode fetch, then the addressing
 * function's cases, then the operation's cases; `EndAddr` makes the next call the operation's first case, an addressing-less immediate form finishes in the same call
 * as its addressing (the *_Imm operations run at SpcOpStep::AfterAddressing). A case number that does not exist is a call that does nothing and costs no cycle.
 * spc_mesence_rules.inc lists every addressing mode and operation as a token string (one token per bus cycle, each row citing the function's lines) and
 * spc_mesence_ops.inc maps the 256 opcodes to (addressing, operation) with the dispatch line. The table composes them; a branch's taken outcome appends the
 * `|` part (Branch: two idle cycles, 1646-1657).
 *
 * Step edges (spec 5.3): one row per step boundary. A step is one call of Spc::ProcessCycle, i.e. one bus cycle (a case number without a body is no step); Spc::Run stops
 * whenever Cycle >= target - 1 after a step (Spc.Instructions.cpp:6-17), so every boundary is cuttable by every kind of event: cut_mask QM_ANY_EVENT. Row k sits at the master
 * clocks of k cycles (floor of the ratio); row 0, the instruction start, carries QM_EDGE_MEMBER_END. Wait states (TEST register) lengthen a step; offsets are the nominal ones.
 *
 * The entries use the SpcShape format of spc_shapes.h (cycles, length, accesses with cycle, read/write and class), the same edges (one per opcode, at offset 0,
 * open to every event) and the 4-field QmEdge. Dummy reads of the program counter (token D) are not accesses of the table (they never reach a port or a register
 * that has a side effect on the data bus the chips share), as in the bsnes table. The chip keeps its own clock: ratio 21,477,270 : 1,024,000 master clocks per cycle
 * (SnesConsole.cpp:214 master clock, Spc.cpp:126 the cycle counter is 2 per SPC cycle at 32000 * 64 per second).
 *
 * Differences from the bsnes table are listed in tests/shapes/spc_mesence_test.c and facts/mesence-conformance-chips.md: the cycle counts are all equal; nine
 * entries place an access on another cycle (timing); none changes the order of accesses (no behavior difference).
 */
#ifndef SNES_SHAPES_SPC_MESENCE_H
#define SNES_SHAPES_SPC_MESENCE_H
#include "spc_shapes.h"

#define SPC_MESENCE_MAX_STEPS 12   /* the longest opcode (DIV, 12 cycles) */
typedef struct SpcMesenceTable {
  SpcShape shape[256][2];   /* [opcode][taken] */
  QmEdge edge[256][2][SPC_MESENCE_MAX_STEPS];   /* a row at EVERY step boundary (spec 5.3 STEP EDGES): see spc_mesence.c */
  uint8_t nedge[256][2];
  uint8_t mask[256];        /* SPC_X_TAKEN where the outcome matters */
  uint64_t hash;            /* FNV-1a over the entries and the clock ratio */
} SpcMesenceTable;

extern const ChipClockRatio spc_mesence_ratio;
const SpcMesenceTable *spc_mesence_table(void);
const SpcShape *spc_mesence_lookup(const SpcMesenceTable *t, uint8_t opcode, unsigned extras);
uint64_t spc_mesence_table_hash(const SpcMesenceTable *t);
const QmShapeTable *spc_mesence_descriptor(void);
/* Registers the table under ("apu", SHAPE_REF_MESENCE) with the ratio and the experimental mark; 0 on success. */
int spc_mesence_register(void);
#endif

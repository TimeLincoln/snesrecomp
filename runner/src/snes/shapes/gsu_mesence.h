/*
 * gsu_mesence: the non-FX3 GSU (Super FX) of the mesence model, device "gsu" under SHAPE_REF_MESENCE: MesenCE's Gsu rules (the FX3 derivation, fx3_shapes.h) at clock ratio 1:1.
 *
 * MesenCE has one GSU class; `_isFx3` switches the FX3's differences (Gsu.cpp:113-119 clock x4, Gsu.Instructions.cpp:7-11 STOP, :205-218 MERGE, Gsu.cpp:54-65 ROM range, :486-497 register reads,
 * :519 VCR). With it false the clock multiplier is max(1, GsuClockSpeed / 100) = 1, so the table is the FX3 table's accounting in master clocks: ratio 1:1. The timing rules MesenCE applies
 * to every GSU (a fill is followed by the hit step, a fill waits for the ROM buffer, the R14 write starts the buffer inside the instruction, MULT/LMULT extras, RPIX placement; list:
 * facts/fx3-mesence.md) are in both. MERGE ($70) writes its destination (a ROM buffer start when DREG is R14), the one entry the FX3 table models differently.
 *
 * Step edges (spec 5.3): Gsu::Run executes whole instructions while CycleCount < target (Gsu.cpp:131-133); the instruction start is a row for every event kind, and each STEP boundary inside
 * the instruction is an explicit empty-mask row (QM_EDGE_RUNTIME: the offsets assume both buffers idle). The table is the Fx3ShapeTable storage plus those rows; the hash covers entries,
 * ratio and rows.
 */
#ifndef SNES_SHAPES_GSU_MESENCE_H
#define SNES_SHAPES_GSU_MESENCE_H
#include "fx3_shapes.h"
#include "fx3_dev_timing.h"

extern const ChipClockRatio gsu_mesence_ratio;   /* 1 : 1 */
const Fx3ShapeTable *gsu_mesence_table(void);
uint64_t gsu_mesence_hash(const Fx3ShapeTable *t);   /* what the descriptor carries (entries, ratio, step rows) */
const QmShapeTable *gsu_mesence_descriptor(void);
const DevTable *gsu_mesence_event_table(void);       /* ids of fx3_dev_timing.h (Fx3Event), units DEV_U_GSU_CLOCK */
int gsu_mesence_register(void);                       /* ("gsu", SHAPE_REF_MESENCE): INSN and EVENT, experimental; 0 on success */
#endif

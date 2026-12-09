/*
 * dsp1_shapes: the instruction shape table of the DSP-1's uPD77C25 core (dsp1.c, the low-level core; dsp1_hle.c is not the
 * reference), per timing reference.
 *
 * Built by running the real core through its public interface on a synthetic probe image made of instruction words only
 * (random operations, returns, jumps and loads of the four instruction classes; no firmware content): for each class the
 * program runs under many sync spans and the cycles the core charged (its sync budget) per executed instruction are read from
 * dsp1_instructions_executed. The core is a function of the instruction class alone as far as time goes: every instruction
 * (operation, return, jump taken or not, load) is one chip cycle, so the table has one entry per class and the cycle is 1.
 *
 * Clock: 7.6 MHz against the 21.477 MHz master clock (dsp1.c kDsp1Hz); the ratio is data (dsp1_shape_ratio).
 *
 * Edges: an instruction is one cycle, and dsp1_sync runs whole instructions until its budget is spent, so each instruction
 * boundary is a stop/resume point with identical results: one edge per entry at offset 0, open to every event kind; a program
 * is a chain of one-cycle units.
 *
 * Timing references: dsp1.c has no bsnes/fpga difference; both references get the same entries and each its own descriptor and hash
 * (the reference is part of the hash).
 */
#ifndef SNES_SHAPES_DSP1_SHAPES_H
#define SNES_SHAPES_DSP1_SHAPES_H

#include "chip_shapes.h"

enum { DSP1_CLASS_OP = 0, DSP1_CLASS_RT, DSP1_CLASS_JP, DSP1_CLASS_LD, DSP1_CLASSES };

typedef struct Dsp1Shape { uint8_t cycles; } Dsp1Shape;

typedef struct Dsp1ShapeTable {
  Dsp1Shape shape[DSP1_CLASSES];   /* by instruction class: opcode >> 22 */
  SnesTimingRef which;
  uint64_t hash;
} Dsp1ShapeTable;

Dsp1ShapeTable *dsp1_shape_table_build(SnesTimingRef ref);   /* NULL if the core charges other than a whole number per class */
void dsp1_shape_table_free(Dsp1ShapeTable *t);
uint64_t dsp1_shape_table_hash(const Dsp1ShapeTable *t);
const Dsp1ShapeTable *dsp1_shape_table(SnesTimingRef ref);
const Dsp1Shape *dsp1_shape_lookup(const Dsp1ShapeTable *t, uint32_t opcode);   /* 24-bit instruction word */

/* Probe seam for the test: run `words` (up to 2048 instruction words) from reset, sync to each master clock of `spans` in turn
 * (ascending), and return the instructions executed after the last. 0 on a setup failure. */
uint64_t dsp1_shape_probe_run(const uint32_t *words, unsigned n, const uint64_t *spans, unsigned nspans);

extern const ChipClockRatio dsp1_shape_ratio;   /* master clocks per DSP cycle: 21477272 / 7600000 */
const QmShapeTable *dsp1_shape_descriptor(SnesTimingRef ref);
DeviceShapeSet *dsp1_shape_set(SnesTimingRef ref);
const QmEdge *dsp1_shape_edges(const void *table, uint32_t key, unsigned extras, unsigned *n);

#endif

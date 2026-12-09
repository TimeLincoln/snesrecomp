/*
 * cx4_shapes: the instruction shape table of the Cx4 (HG51B), one entry per 16-bit opcode and branch outcome, per timing
 * reference.
 *
 * Built by running the real core (cx4.c) through its public interface only: a probe ROM holds a short program (a flag-setting
 * prefix, the opcode under test, a WAIT, NOPs; the instruction set only, no game or firmware data), cx4_sync is stepped one master
 * clock at a time, and cx4_instructions_executed gives each instruction's start. The core charges its Cx4 cycles as a debt against a
 * budget that grows 20 / 21.477 per master clock, so an instruction starts at the first master clock where budget > consumed, and
 * the start of instruction n+1 minus the start of n is instruction n's cost in Cx4 cycles, exactly.
 *
 * Entry: cycles (the instruction's own charge, 1 for the fetch/decode step plus taken-branch, return and skip extras), bus_src (the
 * opcode starts a background bus access on the ROM or the RAM wait state), waits_bus (WAIT: stalls for the access still pending),
 * halts. Per reference: bus_pending[src][ws] (how long a started access stays pending, in Cx4 cycles) and page_load[ws] (the program
 * page load that precedes the first fetch from a page not cached: 256 word reads on bsnes, 512 byte reads on fpga, each one
 * ROM wait state).
 *
 * Edges: the core runs an instruction whole and charges its cycles as debt, so a catch-up target inside an instruction changes
 * nothing visible; the only point where the chip can stop and resume with identical results is the instruction boundary: one edge per
 * entry at offset 0, open to every event kind. The same holds for a page load (one atomic step: cx4_fill_page).
 *
 * Not in this table (other agents / not shapes): the Cx4 DMA entry registers in the same DeviceShapeSet under QM_SHAPE_DMA; the
 * $7F48 refill, suspend, lock and idle steps are chip-state steps with no opcode.
 */
#ifndef SNES_SHAPES_CX4_SHAPES_H
#define SNES_SHAPES_CX4_SHAPES_H

#include "chip_shapes.h"

enum { CX4_BUS_NONE = 0, CX4_BUS_ROM = 1, CX4_BUS_RAM = 2 };
#define CX4_X_TAKEN 1u       /* extras: the branch/skip/call is taken */
#define CX4_SHAPE_MAX 64
#define CX4_OPCODES 65536u

typedef struct Cx4Shape {
  uint8_t cycles;      /* the instruction's own length in Cx4 cycles */
  uint8_t bus_src;     /* CX4_BUS_*: starts a background bus access on that wait state */
  uint8_t waits_bus;   /* WAIT: stalls for the pending access (cycles is its own 1 only) */
  uint8_t halts;       /* HALT */
} Cx4Shape;

typedef struct Cx4RefParams {
  uint8_t bus_pending[3][8];    /* [bus_src][wait state]: cycles the started access stays pending (0 unused row) */
  uint16_t page_load[8];        /* [ROM wait state]: Cx4 cycles of a program page load */
} Cx4RefParams;

typedef struct Cx4ShapeTable {
  Cx4Shape shape[CX4_SHAPE_MAX];
  unsigned nshape;
  uint8_t index[CX4_OPCODES][2];   /* [opcode][taken] into shape */
  uint8_t mask[CX4_OPCODES];       /* extras that matter (CX4_X_TAKEN or 0) */
  Cx4RefParams ref;
  SnesTimingRef which;
  uint64_t hash;
} Cx4ShapeTable;

Cx4ShapeTable *cx4_shape_table_build(SnesTimingRef ref);   /* NULL if the core is not a function of (opcode, outcome) on the probe */
void cx4_shape_table_free(Cx4ShapeTable *t);
uint64_t cx4_shape_table_hash(const Cx4ShapeTable *t);
const Cx4ShapeTable *cx4_shape_table(SnesTimingRef ref);   /* process-wide, built on first use */
const Cx4Shape *cx4_shape_lookup(const Cx4ShapeTable *t, uint16_t opcode, unsigned extras);

/* Probe seam: Cx4 cycles at which each of the first `want` instructions of `prog` starts (instruction 0's cost includes the page load), with the
 * ROM and RAM wait states set; returns how many started within the limit. The test uses it to compare random programs. */
unsigned cx4_shape_probe_starts(SnesTimingRef ref, const uint16_t *prog, unsigned n, unsigned ws_rom, unsigned ws_ram, int64_t *starts, unsigned want);

extern const ChipClockRatio cx4_shape_ratio;   /* master clocks per Cx4 cycle: 21477272 / 20000000 */
const QmShapeTable *cx4_shape_descriptor(SnesTimingRef ref);
DeviceShapeSet *cx4_shape_set(SnesTimingRef ref);   /* the device's table set; the DMA table registers into it */
const QmEdge *cx4_shape_edges(const void *table, uint32_t key, unsigned extras, unsigned *n);

#endif

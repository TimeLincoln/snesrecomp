/*
 * spc_shapes: the instruction shape table of the SPC700 (S-SMP), one entry per opcode and per branch outcome.
 *
 * Built by running every opcode on the real core (spc.c, spc_core.inc, through the existing SNESRECOMP_SPC_BUS_LOG seam
 * spc_busLog) over a probe APU with random registers and memory, and classifying each bus access: the instruction's own
 * bytes are fetches, page 1 near SP is stack, everything else is data. The entry keeps the opcode's cycle count and each
 * access's hardware cycle (the core's own order), read or write, and class. Nothing is typed by hand; the test
 * (tests/shapes/spc_shapes_test.c) compares the table with the core on random state and pins a hash.
 *
 * Clock: the SPC700 cycle is the chip's own clock; the ratio to the master clock is data (spc_shape_ratio).
 *
 * Edges: the core runs an opcode whole at its first clock (apu.c: the hold mechanism leaves an opcode unstarted when one of
 * its $F4-$F7 accesses falls after the catch-up target, spc_probePortCycle), so the only point where the chip can be stopped
 * and resumed with identical results is the opcode boundary: one edge per entry, at offset 0, open to every event kind. A
 * port access inside the opcode sees S-CPU writes due by its own cycle through the port queue (apu_drainPortQueueTo); that
 * is an observation point, listed in the entry's access cycles, not a pause point.
 *
 * Timing references: the entries are identical for bsnes and fpga (storage shared). What differs is chip data: the power-on
 * timer prescaler phase (apu.c apu_reset: bsnes -1, fpga +1), kept in SpcRefParams and covered by each descriptor's hash.
 * The TEST register's wait states re-price the cycles of an opcode (apu_cycleCost); that is bus timing data, not shape.
 */
#ifndef SNES_SHAPES_SPC_SHAPES_H
#define SNES_SHAPES_SPC_SHAPES_H

#include "chip_shapes.h"
#include "../apu.h"
#include "../spc.h"

enum { SPC_ACC_FETCH = 0, SPC_ACC_DATA, SPC_ACC_STACK };
#define SPC_SHAPE_MAX_ACC 6
typedef struct SpcAccess { uint8_t cycle, write, cls; } SpcAccess;   /* cycle: the opcode's hardware cycle of the access */
typedef struct SpcShape {
  uint8_t cycles;        /* the opcode's length in SPC cycles */
  uint8_t len;           /* bytes of the instruction (operands accessed) */
  uint8_t n_acc;         /* accesses the core makes, in its order (not necessarily cycle order) */
  SpcAccess acc[SPC_SHAPE_MAX_ACC];
} SpcShape;

#define SPC_X_TAKEN 1u   /* extras: the branch is taken (conditional branches, BBS/BBC, CBNE, DBNZ add 2 cycles) */

typedef struct SpcRefParams {
  int8_t timer_phase;        /* prescaler phase at power-on (apu_reset), in SPC cycles */
  uint8_t stopped_cycles;    /* what a step costs while the core is stopped (SLEEP/STOP executed) */
} SpcRefParams;

typedef struct SpcShapeTable {
  SpcShape shape[256][2];    /* [opcode][taken]; both equal when the branch outcome does not matter */
  uint8_t  mask[256];        /* extras that matter (SPC_X_TAKEN or 0) */
  SpcRefParams ref[2];       /* by SnesTimingRef: bsnes, fpga */
  uint64_t hash_entries;     /* FNV-1a over the entries (shared by both references) */
} SpcShapeTable;

/* Build by probing the core; NULL if the core's behavior is not a pure function of (opcode, taken) on the probe (a bug). */
SpcShapeTable *spc_shape_table_build(void);
void spc_shape_table_free(SpcShapeTable *t);
uint64_t spc_shape_table_hash(const SpcShapeTable *t, SnesTimingRef ref);   /* entries + that reference's parameters */

/* The process-wide table, built on first use. */
const SpcShapeTable *spc_shape_table(void);
const SpcShape *spc_shape_lookup(const SpcShapeTable *t, uint8_t opcode, unsigned extras);   /* extras not in mask are ignored */

/* The probe the generator and the test share. A probe APU comes from apu_init; spc_shape_probe_setup puts the core at a random state for
 * `opcode` (code at $0200, memory bytes chosen so no access can reach $F0-$FF, SP in $C0-$EF, P flag clear), spc_shape_probe_run runs
 * one opcode (general or fast variant) and returns its cycles with the raw access log; spc_shape_probe_classify turns the log into a shape. */
typedef struct SpcProbeLog { uint8_t n; struct { uint8_t cycle, write; uint16_t adr; } e[16]; } SpcProbeLog;
void spc_shape_probe_setup(Apu *apu, uint8_t opcode, uint64_t *rng);
int spc_shape_probe_run(Apu *apu, int general, SpcProbeLog *log);
void spc_shape_probe_classify(const SpcProbeLog *log, uint16_t pc, uint8_t sp, int cycles, SpcShape *out);

/* Descriptors (QmShapeTable): key = opcode, extras = SPC_X_TAKEN. One per timing reference, sharing the table storage; the
 * class tables of the device are in the ChipShapeSet (insn filled; DMA and halt NULL for the SPC700). */
extern const ChipClockRatio spc_shape_ratio;   /* master clocks per SPC cycle */
const QmShapeTable *spc_shape_descriptor(SnesTimingRef ref);
const ChipShapeSet *spc_shape_set(SnesTimingRef ref);
const QmEdge *spc_shape_edges(const void *table, uint32_t key, unsigned extras, unsigned *n);
const SpcRefParams *spc_shape_ref_params(const SpcShapeTable *t, SnesTimingRef ref);

#endif

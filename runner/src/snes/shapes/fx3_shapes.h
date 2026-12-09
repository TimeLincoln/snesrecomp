/*
 * fx3_shapes: the instruction shape table of the FX3 (Limited Run Games' enhanced Super FX), and the FX3 model's notes.
 *
 * EXPERIMENTAL. The FX3 has no bsnes or fpga-core model. The official spec (FX3.pdf v1.0, 2026-06-06, section 3) names MesenCE as the emulation
 * reference, so this table is MesenCE's FX3 path (nesdev-org/MesenCE 7756516, Core/SNES/Coprocessors/GSU/): one source for both timing references,
 * not verified against hardware or against the bsnes/fpga Super FX models. The hardware (RP2350B, 150 MHz) has no defined cycle timing; its
 * differences from emulation are listed in fx3_overrides() as unmodeled notes.
 *
 * Derived, not probed: nothing in the table comes from running our Super FX core (FX3 execution is not in the core). Each instruction's shape is
 * built from MesenCE's accounting, which charges time in Step() calls only: ReadProgramByte (Gsu.cpp:347-370), InitProgramCache (Gsu.cpp:311-330),
 * the ROM buffer / RAM write delays (Gsu.cpp:409-423, 454-474, Gsu.h:72-92), MULT/FMULT/LMULT extras (Gsu.Instructions.cpp:307, 327) and the pixel
 * cache flush and RPIX plane reads (Gsu.Instructions.cpp:585-732). MesenCE's own non-FX3 GSU path does not equal our Super FX table (list:
 * facts/fx3-mesence.md); this table follows MesenCE.
 *
 * Clock: MesenCE counts GSU cycles at clock multiplier x4 for the FX3 (Gsu.cpp:113-119, 129: target = master clock * multiplier), so one unit
 * of every length here is 1/4 master clock: ratio master_num/master_den = 1/4 (fx3_shape_ratio), exact. Nothing is rounded; a length in master
 * clocks is units / 4 (fx3_units_to_master gives the whole clocks and the remaining quarters).
 *
 * Key: the Super FX's (sfx_key: opcode | ALT bits << 8 | CLSR << 10 | CFGR.MS0 << 11 | SCMR mode << 12). Extras: the Super FX's (fetch source | pixel-cache
 * state << 2 | DREG==R14 << 4) plus bit 5 = the WITH prefix flag B (the FX3 table covers MOVE/MOVES, whose R14 write starts a ROM buffer load).
 * Edges: instruction ends only, as for the Super FX (MesenCE runs whole instructions: Gsu.cpp:131-133).
 *
 * Items: the Super FX's STEP / MEM_* / SYNC_ROM / SYNC_RAM, and SET_ROM / SET_RAM (MesenCE writes R14 / issues a RAM store: the buffer's busy time
 * starts there and is drained by every later step of the instruction). The evaluator applies MesenCE's delay counters exactly (Gsu.h:72-92).
 */
#ifndef SNES_SHAPES_FX3_SHAPES_H
#define SNES_SHAPES_FX3_SHAPES_H

#include "superfx_shapes.h"

enum { FX3_I_SET_ROM = SFX_I_SYNC_RAM + 1, FX3_I_SET_RAM };   /* `clocks` = the buffer's busy time set (5 or 6 units) */

#define FX3_KEYS SFX_KEYS
#define FX3_EXTRAS 64
static inline unsigned fx3_extras(unsigned fetch, unsigned pix, unsigned dreg14, unsigned prefix_b) { return sfx_extras(fetch, pix, dreg14) | prefix_b << 5; }

typedef struct Fx3Shape { uint32_t first; uint16_t n; uint16_t fixed_total; } Fx3Shape;   /* fixed_total: units of the STEPs with both buffers idle */
typedef struct Fx3ShapeTable {
  uint16_t index[FX3_KEYS][FX3_EXTRAS];
  Fx3Shape *shape; unsigned nshape;
  SfxItem *pool; unsigned npool;
  uint64_t hash;
  QmEdge *edge; uint32_t *edge_first; uint16_t *edge_n;   /* per shape: the step edge rows (not in `hash`: fx3_shape_edges_hash) */
} Fx3ShapeTable;

/* Built on first use from the rules; the same table serves both timing references. */
const Fx3ShapeTable *fx3_shape_table(void);
const Fx3Shape *fx3_shape_lookup(const Fx3ShapeTable *t, uint32_t key, unsigned extras);
const SfxItem *fx3_shape_items(const Fx3ShapeTable *t, const Fx3Shape *s);
uint64_t fx3_shape_table_hash(const Fx3ShapeTable *t);
uint64_t fx3_shape_table_hash_ratio(const Fx3ShapeTable *t, const ChipClockRatio *ratio);   /* the same hash over another clock ratio (the non-FX3 GSU, gsu_mesence.h) */
/* The same rules for the non-FX3 GSU (MesenCE's _isFx3 false): MERGE writes its destination (an R14 destination starts a ROM buffer load) instead of running a firmware command.
 * Returns a new table (caller frees pool, shape, table) with hash 0; used by gsu_mesence.c. */
Fx3ShapeTable *fx3_shape_table_build_variant(int non_fx3);
/* Step edge rows (spec 5.3), the row format of the mesence non-FX3 GSU table (6e0d68b6): row 0 = the instruction start (every event kind, QM_EDGE_MEMBER_END), then one
 * empty-mask row (not cuttable: MesenCE's Gsu::Run tests the target between instructions only, Gsu.cpp:131-133) with QM_EDGE_RUNTIME after each stored STEP that does not
 * end the instruction (offset = the units of the STEPs so far with idle buffers; a buffer wait is a run-time Step the evaluator resolves). Not part of fx3_shape_table_hash
 * (its value is unchanged); hashed on its own. */
const QmEdge *fx3_shape_edges(const void *table, uint32_t key, unsigned extras, unsigned *n);
uint64_t fx3_shape_edges_hash(const Fx3ShapeTable *t);

/* The items MesenCE performs with the ROM buffer busy for rom_rem more units and the RAM unit for ram_rem: waits become STEPs with their length,
 * and a buffer completing inside a step appears as the MEM_ROM_READ / MEM_RAM_WRITE it performs, after that step. Returns the item count;
 * *total = units of all STEPs; *rom_after / *ram_after = busy time left afterwards. */
unsigned fx3_shape_eval(const Fx3ShapeTable *t, const Fx3Shape *s, unsigned rom_rem, unsigned ram_rem, SfxItem *out, unsigned cap,
                        unsigned *total, unsigned *rom_after, unsigned *ram_after);

extern const ChipClockRatio fx3_shape_ratio;   /* master clocks per FX3 unit: 1 / 4 */
/* units -> whole master clocks and the quarters left (units = 4 * whole + quarters), no rounding. */
static inline uint64_t fx3_units_to_master(uint64_t units, unsigned *quarters) { if (quarters) *quarters = (unsigned)(units % 4u); return units / 4u; }

/* The descriptor (one for both references): its `length` op follows the chip convention (master clocks, floor); fx3_shape_lookup()->fixed_total is exact. */
const QmShapeTable *fx3_shape_descriptor(void);

/* The FX3 model: its differences from the parent device "gsu" (the Super FX), by name. kind: behavior (access sequence or an effect, spec 6.2a),
 * timing (lengths), coverage (what the table does not key), hardware (the real cartridge differs from emulation: unmodeled). */
typedef enum Fx3OverrideKind { FX3_OV_BEHAVIOR = 0, FX3_OV_TIMING, FX3_OV_COVERAGE, FX3_OV_HARDWARE } Fx3OverrideKind;
typedef struct Fx3Override { const char *name; Fx3OverrideKind kind; const char *what; const char *source; } Fx3Override;
const Fx3Override *fx3_overrides(unsigned *n);
const char *fx3_model_notes(void);   /* "experimental: MesenCE-based, not verified against hardware or bsnes/fpga; one source (MesenCE) for both references" */

/* Registers the FX3 device "fx3" for both references: the instruction table (QM_SHAPE_INSN) and the event table (QM_SHAPE_EVENT, fx3_dev_timing.h),
 * ratio 1/4, parent "gsu", source "mesence", flag DSS_F_EXPERIMENTAL. Returns 0, or -1 when a class slot is taken by another table. */
int fx3_shapes_register(void);
#endif

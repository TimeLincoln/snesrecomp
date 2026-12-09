/*
 * superfx_shapes: the instruction shape table of the Super FX (GSU), per timing reference.
 *
 * Built by running the real core (superfx.c with SNESRECOMP_SUPERFX_PROBE: every clock charge and every Game Pak ROM/RAM access is
 * reported by the core) for one instruction at a time on a probe cartridge, over every opcode and every static mode that changes
 * its cycles, and recording the items in the order the core performs them. Nothing is typed by hand.
 *
 * Clock: the core counts master clocks directly (GSU clock = master clock / 1; a 10.7 MHz GSU cycle is 2 of them, a 21.4 MHz one is 1),
 * so lengths are master clocks and the ratio is 1:1 (sfx_shape_ratio).
 *
 * Key (static): opcode | alt << 8 | clsr << 10 | cfgr_ms0 << 11 | scmr_md << 12  (ALT1/ALT2 prefix state, CLSR bit 0, CFGR bit 5, SCMR
 * mode, i.e. bits per pixel). Extras (runtime): fetch source of the next opcode (cache hit, line fill, ROM, RAM) | pixel-cache state
 * << 2 (no flush, flush full cache, flush partial, pixel cache fills) | DREG==14 << 4. The ROM and RAM buffers' remaining busy time is a runtime
 * input of the evaluator, not part of the key: the entry holds SYNC items where the core waits for a buffer, and how much of the
 * buffer the instruction's own steps drain before it.
 *
 * Items (SfxItem): STEP (the core charged `clocks`; `alt` = the clocks used instead when the ROM buffer is still busy at that
 * point, 0 = none), MEM_* (a Game Pak access), SYNC_ROM / SYNC_RAM (the core waits for the buffer: a STEP of its remaining time).
 *
 * Edges: the core runs whole instructions off its credit (sync_loop) and charges them as debt, so a catch-up target inside an
 * instruction cannot stop it; the only stop/resume point with identical results is the instruction boundary: one edge per entry at
 * offset 0, open to every event kind. The items inside are observation points (when the ROM/RAM is read or written), not cuts.
 *
 * Reconciliation with the device-side table (feat/shapes-devices, superfx_dev_timing.*): the step lengths here are the values the
 * core charges, and the device table lists the same values as events (cache hit/fill, access, buffer latency, store stall, plane
 * access, RPIX extra). They are not defined twice in code (each is generated from the core by its own probe); the test
 * superfx_shapes_devcheck compares every overlapping value and lists them.
 */
#ifndef SNES_SHAPES_SUPERFX_SHAPES_H
#define SNES_SHAPES_SUPERFX_SHAPES_H

#include "chip_shapes.h"

enum SfxItemKind { SFX_I_STEP = 0, SFX_I_MEM_ROM_READ, SFX_I_MEM_RAM_READ, SFX_I_MEM_RAM_WRITE, SFX_I_SYNC_ROM, SFX_I_SYNC_RAM };
typedef struct SfxItem {
  uint8_t kind;
  uint8_t clocks;   /* STEP: master clocks charged (0 for a wait: its length is the buffer's remaining time) */
  uint8_t alt;      /* STEP: clocks if the ROM buffer is busy when the step is reached (fpga uncached fetch), else 0 */
  uint8_t drain;    /* SYNC: clocks of the buffer's busy time the instruction's own steps drained before this point */
  uint8_t alt_next; /* SYNC_ROM: the next STEP takes its alt clocks when the buffer was busy at the SYNC */
} SfxItem;

typedef struct SfxShape {
  uint32_t first; uint16_t n;
  uint8_t rom_after, ram_after;     /* buffer remaining time the instruction leaves when it sets it (0: it does not) */
  uint8_t rom_drain, ram_drain;     /* clocks of the buffers' busy time its steps drain when it never syncs */
  uint8_t has_sync_rom, has_sync_ram;
  uint16_t fixed_total;             /* clocks of the steps with both buffers idle */
} SfxShape;

enum { SFX_FETCH_HIT = 0, SFX_FETCH_FILL, SFX_FETCH_ROM, SFX_FETCH_RAM, SFX_FETCHES };
enum { SFX_PIX_NONE = 0, SFX_PIX_FLUSH_FULL, SFX_PIX_FLUSH_PARTIAL, SFX_PIX_FILLS, SFX_PIXES };
#define SFX_KEYS (1u << 14)
#define SFX_EXTRAS (SFX_FETCHES * SFX_PIXES * 2)   /* fetch | pix << 2 | dreg14 << 4: the destination register is R14 (a write starts a ROM-buffer load) */
static inline uint32_t sfx_key(unsigned op, unsigned alt, unsigned clsr, unsigned ms0, unsigned md) { return op | alt << 8 | clsr << 10 | ms0 << 11 | md << 12; }
static inline unsigned sfx_extras(unsigned fetch, unsigned pix, unsigned dreg14) { return fetch | pix << 2 | dreg14 << 4; }

#define SFX_POOL_MAX 400000u
typedef struct SfxShapeTable {
  uint16_t index[SFX_KEYS][SFX_EXTRAS];
  SfxShape *shape; unsigned nshape;
  SfxItem *pool; unsigned npool;
  SnesTimingRef which;
  uint64_t hash;
} SfxShapeTable;

SfxShapeTable *sfx_shape_table_build(SnesTimingRef ref);
void sfx_shape_table_free(SfxShapeTable *t);
uint64_t sfx_shape_table_hash(const SfxShapeTable *t);
const SfxShapeTable *sfx_shape_table(SnesTimingRef ref);
const SfxShape *sfx_shape_lookup(const SfxShapeTable *t, uint32_t key, unsigned extras);
const SfxItem *sfx_shape_items(const SfxShapeTable *t, const SfxShape *s);

/* The items the core would perform with the ROM buffer busy for rom_rem more clocks and the RAM buffer for ram_rem (waits become STEPs
 * with their length). Returns the item count; *total = clocks of all STEPs; *rom_after / *ram_after = remaining busy time afterwards. */
unsigned sfx_shape_eval(const SfxShapeTable *t, const SfxShape *s, unsigned rom_rem, unsigned ram_rem, SfxItem *out, unsigned cap,
                        unsigned *total, unsigned *rom_after, unsigned *ram_after);

/* Probe seam (shared by the generator and the test): a core, a random context for `key`/`extras`, one instruction run. */
typedef struct SfxProbe SfxProbe;
SfxProbe *sfx_probe_new(SnesTimingRef ref);
void sfx_probe_free(SfxProbe *p);
void sfx_probe_setup(SfxProbe *p, uint32_t key, unsigned extras, unsigned rom_rem, unsigned ram_rem, uint64_t *rng);
/* Runs the instruction; items are the core's own (no SYNC markers: a wait is a STEP with its length). Returns 1 on success. */
int sfx_probe_run(SfxProbe *p, SfxItem *items, unsigned cap, unsigned *n, unsigned *cost, unsigned *rom_after, unsigned *ram_after);

extern const ChipClockRatio sfx_shape_ratio;   /* master clocks per GSU clock unit: 1 / 1 */
const QmShapeTable *sfx_shape_descriptor(SnesTimingRef ref);
DeviceShapeSet *sfx_shape_set(SnesTimingRef ref);
const QmEdge *sfx_shape_edges(const void *table, uint32_t key, unsigned extras, unsigned *n);

#endif

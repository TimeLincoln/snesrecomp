#ifndef SNES_CX4_H
#define SNES_CX4_H

#include <stdint.h>

/* Capcom Cx4 — a Hitachi HG51B S169 DSP in a Capcom package.
 *
 * Used by exactly two commercial titles: Mega Man X2 and Mega Man X3. Both
 * declare it through the internal header as chipset $F3 (ROM + coprocessor,
 * coprocessor id $F "custom") with the $FFBF sub-type byte $10.
 *
 * This is INSTRUCTION-LEVEL emulation: the DSP fetches and executes the Cx4
 * program out of cartridge ROM, so it is the faithful floor per PRINCIPLES.md
 * rather than a host-side reimplementation of what that program computes.
 * There is consequently no "unknown command" surface — whatever the game's own
 * Cx4 code does, the core runs.
 *
 * Ported from ares (ISC licence) — see THIRD_PARTY_ATTRIBUTION.md.
 *
 * ── CPU-visible map (Mapping 0, which is what MMX2/X3 use) ────────────────
 *
 *   $00-$3F,$80-$BF:$6000-$6BFF   3 KB DSP data RAM  (mirrored at $7000-$7BFF)
 *   $00-$3F,$80-$BF:$6C00-$6FFF   IO window          (mirrored at $7C00-$7FFF)
 *     ...within which:
 *       $7F40-$7F47   DMA source / length / target  (target byte 2 triggers)
 *       $7F48-$7F4F   program cache: page, base, locks, entry PB/PC
 *                     $7F4F ALSO STARTS THE DSP when it is halted — the value
 *                     is the entry program counter, not a command id
 *       $7F50-$7F5F   wait states, IRQ enable, ROM config, suspend, status
 *       $7F60-$7F7F   32 vector bytes
 *       $7F80-$7FAF   general-purpose registers R0-R15, 3 bytes each
 *       $7FC0-$7FEF   mirror of the GPR window
 *   $00-$3F,$80-$BF:$8000-$FFFF   ordinary LoROM
 *   $70-$77:$0000-$7FFF           cartridge save RAM (neither X2 nor X3 has any)
 *
 * The DSP runs at 20 MHz against the SNES's ~21.477 MHz master clock, so it
 * must be advanced before any observation of its state — see cx4_sync().
 */

typedef struct Cx4 Cx4;
struct SaveLoadInfo;

/* Presentation observers see the original DSP's untruncated RAM register.
 * instruction is its cartridge byte address, or UINT32_MAX for bus writes.
 * Callbacks must not modify the device or guest memory. Host wiring is not
 * serialized; a title retaining derived metadata must snapshot that metadata. */
typedef void (*Cx4RamWriteObserver)(void *context, uint32_t instruction,
                                   uint16_t address, unsigned byte,
                                   uint32_t value);
void cx4_set_ram_write_observer(Cx4 *cx4, Cx4RamWriteObserver observer,
                                void *context);

/* rom/rom_size is the cartridge image in the engine's linear LoROM layout;
 * ram/ram_size is cartridge save RAM (may be NULL/0). Neither is owned. */
Cx4 *cx4_create(const uint8_t *rom, uint32_t rom_size,
                uint8_t *ram, uint32_t ram_size);
void cx4_destroy(Cx4 *cx4);
void cx4_reset(Cx4 *cx4);

/* Advance the DSP to the given SNES master clock. MUST be called before any
 * read/write of the Cx4 window and before DMA sources data out of its RAM:
 * unlike a command-level model, this DSP's results appear over time. */
void cx4_sync(Cx4 *cx4, uint64_t master_clock);

/* addr is the raw 16-bit CPU address; only $6000-$7FFF is meaningful. */
uint8_t cx4_read(Cx4 *cx4, uint16_t addr);
void cx4_write(Cx4 *cx4, uint16_t addr, uint8_t val);

/* Stable storage for bulk readers (DMA, debug dumps), or NULL when the address
 * is an IO register that must go through cx4_read/cx4_write. */
uint8_t *cx4_ram_ptr(Cx4 *cx4, uint16_t addr);

/* True while the DSP owns the bus. In that state a CPU read of the vector area
 * ($00:$7FC0-$7FFF under Mapping 0) returns Cx4 IO registers instead of ROM,
 * which is how the coprocessor overrides the reset/interrupt vectors. */
int cx4_owns_bus(const Cx4 *cx4);
uint8_t cx4_read_vector_override(Cx4 *cx4, uint16_t addr);
/* Whether a CPU read of $00:addr is covered by the override above. */
int cx4_vector_override_applies(const Cx4 *cx4, uint16_t addr);

/* The Cx4 can assert the CPU IRQ line when it halts (if IRQs are enabled).
 * Mirrors superfx->irq_pending; consumers must OR it into their IRQ check. */
int cx4_irq_pending(const Cx4 *cx4);
/* The IRQ-line byte itself (cart.c's inline IRQ fast path). */
const volatile uint8_t *cx4_irq_line_ptr(const Cx4 *cx4);
void cx4_irq_acknowledge(Cx4 *cx4);

void cx4_saveload(Cx4 *cx4, struct SaveLoadInfo *sli);

/* ── data ROM ─────────────────────────────────────────────────────────────
 * The HG51B S169 carries a 1024-entry x 24-bit internal data ROM that is NOT
 * part of the game ROM. It turns out to be six closed-form mathematical tables
 * (reciprocal, sqrt, sin, asin, tan, cos), verified BIT-EXACT for all 1024
 * entries against a real dump -- so it is SYNTHESIZED and NO FIRMWARE FILE IS
 * REQUIRED, by developers or users.
 *
 * cx4_load_firmware() synthesizes, then looks for a dump
 * ($SNESRECOMP_CX4_ROM, ./cx4.rom, ./cx4.data.rom, ./firmware/cx4.rom, or the
 * game ROM's directory) purely to CROSS-CHECK the synthesis. A mismatch is
 * reported loudly and the file wins. Always returns 1: there is nothing to
 * fail at. */
int cx4_load_firmware(Cx4 *cx4, const char *rom_path);
/* Recompute the table from closed forms. Called by cx4_load_firmware; exposed
 * so a test or tool can build the table without any file. */
void cx4_synthesize_data_rom(Cx4 *cx4);
/* 1 once the table is populated (synthesis alone is sufficient). */
int cx4_firmware_loaded(const Cx4 *cx4);

/* ── observability ────────────────────────────────────────────────────────
 * Always-on ring of DSP program starts ($7F4F writes that un-halt the core),
 * recorded from device creation so probes read history rather than arming a
 * trace. `rdrom_hits` counts real RDROM executions, making data-ROM coverage
 * visible to tests and debug probes. */
typedef struct Cx4RunEvent {
  uint32_t seq;
  uint16_t pb;        /* entry program bank */
  uint8_t pc;         /* entry program counter (snes9x called this the "command") */
  uint32_t base;      /* cache base address in cartridge ROM */
} Cx4RunEvent;

enum { kCx4RunRingEntries = 4096 };

uint32_t cx4_run_ring_count(const Cx4 *cx4);
uint32_t cx4_run_ring_copy(const Cx4 *cx4, Cx4RunEvent *out, uint32_t max);
uint64_t cx4_instructions_executed(const Cx4 *cx4);
uint32_t cx4_rdrom_hits(const Cx4 *cx4);

/* Which data-ROM indices the game's Cx4 program actually reads.
 *
 * The 1024-entry table is four 256-entry sub-tables: [0..255] reciprocal
 * (floor(0x800000/n)), [256..511] square root (sqrt(n)*0x100000), and
 * [512..1023] a trigonometric pair. Knowing which blocks a title touches bounds
 * how much of the table has to be reproduced exactly — a block the games never
 * read cannot affect them.
 *
 * `block` is 0-3. cx4_rdrom_distinct returns how many of the 1024 entries have
 * been read at least once. */
uint32_t cx4_rdrom_block_hits(const Cx4 *cx4, unsigned block);
uint32_t cx4_rdrom_distinct(const Cx4 *cx4);
/* Lowest/highest index read so far, or 0/0 when nothing has been read. */
void cx4_rdrom_index_range(const Cx4 *cx4, uint32_t *lo, uint32_t *hi);
/* Set when the core wedged the bus (a DMA with both ends in the same space),
 * which on hardware requires a reset to clear. A loud stuck-state indicator. */
int cx4_locked(const Cx4 *cx4);
/* UINT64_MAX when the DSP is halted with nothing pending (the state in which
 * cx4_sync is a no-op) and no IRQ is asserted; else `now`. */
uint64_t cx4_quiet_until(const Cx4 *cx4, uint64_t now);
/* Lazy catch-up (cart.c): the master clock the core has been run to. */
uint64_t cx4_clock(const Cx4 *cx4);
struct AnnounceChannel;
void cx4_set_link(Cx4 *cx4, struct AnnounceChannel *link);   /* the two-way queue link (cart_load) */
/* True when no host observer sees its RAM writes as they happen. */
int cx4_lazy_ok(const Cx4 *cx4);
/* Could the core assert its IRQ line from its current state with no S-CPU
 * access in between (running, locked or suspended with IRQs enabled)? */
int cx4_irq_possible(const Cx4 *cx4);

/* Clock extension for execution snapshots. The original RTLS Cx4 payload
 * predates this anchor; stream it from the versioned title extension. */
void cx4_saveload_clock(Cx4 *cx4, struct SaveLoadInfo *sli);

/* ── bus/event log (diagnostic, default off) ──────────────────────────────
 * SNESRECOMP_CX4_BUSLOG=<file> makes cx4_create open a text log. The cart
 * layer reports every S-CPU access to the Cx4 window ("W|R master bank:addr
 * value"); the core adds events ("E master cyc=<total> ...": halt/IRQ, cache
 * page loads, DMA, bus-access completion) stamped with the master clock the
 * rate converter places them at. Observation only: no emulated state reads
 * it. A no-op when the variable is unset. */
void cx4_buslog_access(Cx4 *cx4, uint64_t master, uint8_t bank, uint16_t addr,
                       uint8_t val, int is_write);

/* The signal wait's hookup of the status byte $7F5E (chip_wait.h). */
extern const struct ChipWaitHook cx4_wait_hook;

/* ── the new core's time (core_cx4.c, SNESRECOMP_NEW_CORE) ───────────────────────────────────────────────────────────────────────
 * NULL in the old core, whose timing path is the leaf's own (budget and literals). With it set the leaf charges nothing: at each point where the processor spends time it names the
 * KIND of step (shapes/cx4_cost.h CX4_K_*), the length comes from `len` (the engine's cost table, by kind) and the step is handed to `step`, which advances the owner's clock; the owner
 * puts the clocks left until the S-CPU's time in the budget before each run (cx4_nc_set_credit). The bsnes timing reference yields to the S-CPU after every step (hitachidsp.cpp:16-19
 * step(): synchronizeCPU() inside the step): the leaf stops where the budget is spent and resumes there at the next run (cx4_nc_sync). Host state. */
typedef struct Cx4StepPred { uint8_t kind; uint16_t clocks; uint16_t count; } Cx4StepPred;   /* `count` steps of `clocks` */
enum { CX4_PRED_MAX = 64 };
typedef struct Cx4Time {
  const uint8_t *len;                                           /* the engine's cost table: len[kind] */
  void *ctx;
  void (*step)(void *ctx, unsigned kind, unsigned clocks);      /* a step of the processor (time passing); the owner charges it */
  void (*insn)(void *ctx, int phase);                           /* 0: a unit starts (an instruction, a page load, one step of a DMA, a suspend), 1: it ends, 2: it yielded in the middle (an instruction after its fetch step; phase 1 comes when its body has run, no phase 0 before) */
  uint64_t (*now)(void *ctx);                                   /* the master clock the processor (or the S-CPU's access being served) is at */
  void (*decode)(void *ctx, const Cx4StepPred *steps, int n);   /* before a run of the processor starts: its step list, predicted from the state (n < 0: not predictable) */
} Cx4Time;
void cx4_set_time(Cx4 *cx4, const Cx4Time *t);
void cx4_nc_set_credit(Cx4 *cx4, int64_t clocks);   /* the processor's clocks until the S-CPU's time (ceil), before cx4_nc_sync */
int64_t cx4_nc_credit(const Cx4 *cx4);
void cx4_nc_sync(Cx4 *cx4);                          /* run while the credit lasts: whole steps, the last one may overdraw it */
int cx4_nc_idle(const Cx4 *cx4);                     /* nothing runs, nothing is pending: the processor only passes time */
/* the S-CPU's view of the board (hitachidsp/memory.cpp through the board's maps, boards.bml SHVC-2DC0N-01): data RAM $6000-$6BFF / $7000-$7BFF, IO $6C00-$6FFF / $7C00-$7FFF, program ROM $8000-$FFFF
 * of banks $00-$3F / $80-$BF; 0 for an address no map covers (open bus) */
int cx4_nc_space(const Cx4 *cx4, uint32_t a24);
int cx4_nc_timed(const Cx4 *cx4, uint32_t a24);       /* does the access need the processor brought to its clock: the window always, ROM while the processor can be busy */
uint8_t cx4_nc_cpu_read(Cx4 *cx4, uint32_t a24, uint8_t open_bus);
void cx4_nc_cpu_write(Cx4 *cx4, uint32_t a24, uint8_t v);
int cx4_nc_cpu_peek(const Cx4 *cx4, uint32_t a24, uint8_t *out);   /* no side effects; 0 where nothing can be given (the IO registers) */
void cx4_nc_saveload(Cx4 *cx4, struct SaveLoadInfo *sli);          /* the new core's own state (the step in progress) */
void cx4_nc_bind(Cx4 *cx4);                                        /* the bsnes behavior and timing reference, whatever the axis names (an engine that borrows the device runs on it) */
int cx4_nc_irq_possible(const Cx4 *cx4);

#endif /* SNES_CX4_H */

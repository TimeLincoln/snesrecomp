/*
 * Nintendo SA-1 coprocessor.
 *
 * The CPU is the runner's existing MIT-licensed interp816 core. Cartridge
 * mapping, MMIO, DMA, arithmetic, bitmap and synchronization behavior are
 * adapted from ares (ISC), Copyright (c) 2004-2025 ares team, Near et al.
 */
#ifndef SNESRECOMP_SA1_H
#define SNESRECOMP_SA1_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "saveload.h"

typedef struct Sa1 Sa1;

/* Optional host presentation observation. Called immediately before a matched
 * instruction, never for idle WAI/STP cycles or interrupt entry. Memory views
 * are borrowed, read-only, and valid only during the call. Observers must not
 * execute guest code or re-enter the chip. Host configuration survives reset
 * and state load, and is deliberately excluded from serialized guest state. */
typedef struct Sa1Observation {
  uint32_t pc;
  uint64_t master_clock;
  const uint8_t *iram, *bwram;
  size_t iram_size, bwram_size;
  uint16_t x;
} Sa1Observation;
typedef void (*Sa1Observer)(void *context, const Sa1Observation *observation);
bool sa1_set_observer(Sa1 *sa1, const uint32_t *addresses, size_t count,
                     Sa1Observer observer, void *context);

Sa1 *sa1_create(uint8_t *rom, uint32_t rom_size,
                uint8_t *bwram, uint32_t bwram_size);
void sa1_destroy(Sa1 *sa1);
void sa1_reset(Sa1 *sa1);
void sa1_cpu_log_reset(Sa1 *sa1);   /* cpu_log_restart: the S-CPU log restarts */
void sa1_set_cpu_bus_address(Sa1 *sa1, uint32_t address);
struct AnnounceChannel;
/* The S-CPU's input queue of the SA-1 (two-way queue): sa1_note_cpu_cycle/pattern only append once it is enabled; the SA-1 replays the
 * entries, in order and through the same bookkeeping, at its next public entry (sync, catch-up, S-CPU access, line query). The cart
 * checks the fill at its sync points (sa1_queue_high); a full queue on append is an assertion. */
void sa1_queue_enable(Sa1 *sa1);
bool sa1_queue_high(const Sa1 *sa1);
void sa1_queue_stats(const Sa1 *sa1, uint64_t out[6]);   /* entry high-water mark, entries replayed, full-queue assertions, pattern high-water mark, value entries appended, value high-water mark */
void sa1_catch_up_stats(uint64_t out[16]);   /* catch-ups made, by who asked: 4 and 5 are the S-CPU's register and memory writes */
void sa1_set_link(Sa1 *sa1, struct AnnounceChannel *link);   /* the two-way queue link (cart_load) */
uint64_t sa1_frontier(const Sa1 *sa1);   /* the clock the SA-1 has run to (no catch-up) */
bool sa1_deferred(const Sa1 *sa1);
bool sa1_irq_line_now(const Sa1 *sa1);   /* the S-CPU IRQ line from the flags as they are now (no catch-up) */
uint64_t sa1_ack_horizon(const Sa1 *sa1);   /* the quiet horizon an ack carries (sa1_cpu_irq_quiet_until at the SA-1's frontier) */
/* A cycle of the S-CPU's bus, for the accurate model's memory conflicts: from master clock
 * `start`, `length` clocks, `address` on the bus (an internal cycle: the address of the access
 * before it).
 *   SA1_CPU_CYCLE_BUS: one CPU cycle; it holds shared memory for its last 4 clocks.
 *   SA1_CPU_CYCLE_REFRESH: DRAM refresh (40 clocks): ROM and BW-RAM as five 8-clock cycles,
 *     I-RAM free.
 *   SA1_CPU_CYCLE_DMA: DMA or HDMA transfers from `address`, 8 clocks each.
 *   SA1_CPU_CYCLE_NEXT: the S-CPU's next bus cycle (an opcode fetch) as the instruction just run
 *     leaves it, a BUS cycle until the next instruction's own first cycle replaces it.
 *   SA1_CPU_CYCLE_HALT: not a cycle: the S-CPU halted for `length` clocks from `start` (HDMA,
 *     general DMA); the cycles logged for the instruction that was running and lie at or after
 *     `start` move later by `length`; the halt's own slots (DMA cycles) and the NEXT cycle that follows are
 *     logged after it, at their times.
 *   SA1_CPU_CYCLE_IDLE: not a cycle: the S-CPU stops using the bus from `start` (WAI, after the
 *     instruction's own cycles): it idles in `length`-clock cycles (6) on the address of its last
 *     bus cycle, until SA1_CPU_CYCLE_IDLE_END at its wake clock (`start`). One entry per wait,
 *     open until closed; the next BUS or NEXT cycle closes an open one too. What the bus does in
 *     the wait: bsnes and the FPGA core keep the S-CPU's last address (its MAR / address bus) and
 *     decide the SA-1's ROM, BW-RAM and I-RAM conflicts from it, so the idle cycles hold that
 *     memory like any cycle on it.
 * The log is kept in time order: the cycles of an instruction come as it runs, a halt's slots
 * after it was placed inside the instruction (they are inserted in order).
 */
typedef enum {
  SA1_CPU_CYCLE_BUS, SA1_CPU_CYCLE_REFRESH, SA1_CPU_CYCLE_DMA, SA1_CPU_CYCLE_NEXT, SA1_CPU_CYCLE_HALT,
  SA1_CPU_CYCLE_IDLE, SA1_CPU_CYCLE_IDLE_END,
  SA1_CPU_CYCLE_PATTERN   /* a log entry only, never passed to sa1_note_cpu_cycle: see sa1_note_cpu_pattern */
} Sa1CpuCycleKind;
void sa1_note_cpu_cycle(Sa1 *sa1, uint64_t start, uint32_t length, uint32_t address,
                        Sa1CpuCycleKind kind);
/* A pattern lock (designs/sa1-pattern-locks.md): the S-CPU's cycles of one compiled instruction as one log entry, from `start`:
 * the length in clocks, the shared memory (SA1_MEM_*) and the bus address of each bus cycle in order, back to back. Exactly the
 * log that noting the cycles one by one as SA1_CPU_CYCLE_BUS makes (cpu_log_append_pattern admits each cycle through the one
 * append point), only stored compactly: the ring keeps lengths and memories, readers expand a pattern in their own scratch. */
#define SA1_PATTERN_MAX 16
typedef struct Sa1Pattern {
  uint8_t n;
  uint8_t len[SA1_PATTERN_MAX], mem[SA1_PATTERN_MAX];
  uint16_t own;               /* sum of len */
  uint16_t starts;            /* bit k: cycle k opens an instruction after the first of a merged block (cart_note_cpu_pattern admits the anticipated fetch the one-by-one log has there) */
  uint32_t first_addr, last_addr;   /* the opcode fetch; the address on the bus after the last cycle */
  const uint32_t *addr;       /* the bus address of every cycle (valid during the call), or NULL: then only first_addr and last_addr are known */
} Sa1Pattern;
void sa1_note_cpu_pattern(Sa1 *sa1, uint64_t start, const Sa1Pattern *pattern);
/* `reps` iterations back to back as one entry (the repeat entry of skipped wait-loop laps; cart_note_cpu_pattern_rep). */
void sa1_note_cpu_pattern_rep(Sa1 *sa1, uint64_t start, const Sa1Pattern *pattern, uint32_t reps);
uint64_t sa1_cpu_irq_quiet_until(const Sa1 *sa1, uint64_t now);   /* line cannot rise before this (0: unknown, the SA-1 must run) */
bool sa1_cpu_irq_enabled(const Sa1 *sa1);   /* an enable of the SA-1's IRQ to the S-CPU is set */
/* SA-1 accesses on shared memory, grant hits (answered with one compare), queries made (ownership lookups). */
void sa1_grant_stats(uint64_t out[3]);
/* Wait-loop sleeps made, the iterations in them, queries asked while a verified loop was running, accesses whose catch-up was deferred. */
void sa1_loop_sleep_stats(uint64_t out[4]);
void sa1_irq_quiet_stats(uint64_t out[6]);
void sa1_sync(Sa1 *sa1, uint64_t master_clock);
#define SA1_UNTIL_RAISE 1u   /* the S-CPU IRQ line rises (sa1_run_until) */
#define SA1_UNTIL_WRITE 2u   /* the SA-1 writes a watched range (sa1_watch_set); announced as ANN_SA1W, aux = space << 24 | offset */
#define SA1_WATCH_MAX 4
enum { SA1_WATCH_IRAM = 1, SA1_WATCH_BWRAM, SA1_WATCH_REG };   /* the spaces: I-RAM offset, BW-RAM offset (mirrored), register address */
typedef struct Sa1Watch { uint8_t space; uint32_t lo, hi; } Sa1Watch;   /* [lo, hi) */
void sa1_watch_set(Sa1 *sa1, const Sa1Watch *w, unsigned n);
uint32_t sa1_watch_hits(const Sa1 *sa1);
bool sa1_watch_unchanged(const Sa1 *sa1, const Sa1Watch *w);   /* the byte is what the S-CPU's last read of it returned */   /* writes into the watched ranges since sa1_watch_set */
bool sa1_watch_for_cpu_read(const Sa1 *sa1, uint8_t bank, uint16_t address, unsigned width, Sa1Watch *out);
uint64_t sa1_sync_clock(const Sa1 *sa1);   /* the latest clock the S-CPU asked the SA-1 to be brought to */
void sa1_set_sync_clock(Sa1 *sa1, uint64_t clock);
bool sa1_queue_pending_writes(const Sa1 *sa1);
uint8_t sa1_run_until(Sa1 *sa1, uint64_t target, uint8_t until);
bool sa1_log_cut_from(Sa1 *sa1, uint64_t start);   /* pop the log copy from the entry that starts at `start` on (itself included) */
bool sa1_log_cut_after(Sa1 *sa1, uint64_t start);   /* pop the log copy after the anticipated fetch that starts at `start` */
/* sa1_sync with the S-CPU's bus address (set when the SA-1 is run); the run may be left until sa1_catch_up. */
void sa1_sync_at(Sa1 *sa1, uint64_t master_clock, uint32_t bus_address);
/* Run the SA-1 up to the latest clock it was asked to be synced to (the S-CPU's accesses to what it can change, its IRQ
 * line, saved state, counters call it themselves; hosts reading the chip's memory through a pointer need not). */
void sa1_catch_up(Sa1 *sa1);
/* True when SNESRECOMP_SA1_TIMING selects the hybrid model. */
bool sa1_timing_is_hybrid(void);
/* True when SNESRECOMP_SA1_TIMING selects the accurate model (the default). */
bool sa1_timing_is_accurate(void);
void sa1_saveload(Sa1 *sa1, SaveLoadInfo *sli);

uint8_t sa1_cpu_read(Sa1 *sa1, uint8_t bank, uint16_t address,
                     uint8_t open_bus);
void sa1_cpu_write(Sa1 *sa1, uint8_t bank, uint16_t address, uint8_t data);

/* Stable host pointer for pointer-oriented generated helpers. Returns NULL
 * for MMIO and switched interrupt-vector bytes. */
uint8_t *sa1_cpu_memory_ptr(Sa1 *sa1, uint8_t bank, uint16_t address);

bool sa1_cpu_irq_pending(const Sa1 *sa1);
/* True when nothing the SA-1 does or has pending can change what the S-CPU
 * sees until the S-CPU next writes it: the CPU is held (reset or wait bit) or
 * asleep (STP, or WAI with no timer, DMA or enabled flag that can wake it), no
 * DMA is running, and the S-CPU's IRQ line is not asserted. */
bool sa1_quiescent(const Sa1 *sa1);
uint64_t sa1_instructions_executed(const Sa1 *sa1);
uint64_t sa1_master_clock(const Sa1 *sa1);

#endif

/* The S-CPU's log of bus time: ONE append call for every producer (designs/log-entry.md).
 *
 * Every producer of S-CPU bus time publishes through cpu_log_append (= cart_note_cpu_cycle, the cart's noteCpuCycle):
 * interpreted and compiled instruction cycles, interrupt entry, DMA/HDMA set-up, slots and tail, refresh, the predicted next
 * fetch, wait idling. Entries are appended in START order. Enforced here, in one place:
 *  - check builds (CPU_LOG_CHECK: debug builds, or -DSNESRECOMP_LOG_CHECK=1) print the latest entries and abort on an entry that
 *    starts before the latest one; release builds pay nothing;
 *  - an entry that starts inside the anticipated end of an earlier one (the predicted fetch) is the next entry and cuts it:
 *    its effective end is min(its end, the next entry's start). Nothing is moved or replaced;
 *  - the entry the first cycle of the next instruction repeats (same start, length, address as the predicted fetch) is that
 *    entry, confirmed: it is not appended again.
 * cart->logEnd is the frontier: the end of the published log. */
#ifndef SNESRECOMP_CPU_LOG_H
#define SNESRECOMP_CPU_LOG_H

#include "cart.h"
#include "../cpu_state.h"
#include "sa1.h"
#include "desync.h"
#include <stdio.h>

#if defined(SNESRECOMP_LOG_CHECK) || !defined(NDEBUG)
#define CPU_LOG_CHECK 1
#else
#define CPU_LOG_CHECK 0
#endif

static inline void cpu_log_append(Cart *cart, uint64_t start, uint32_t length, uint32_t address, int kind) {
#if !CPU_LOG_CHECK
  /* A board where no consumer needs history (no SA-1 ring, no cycle hook, no hash): the append only moves the frontier and notes
   * the access time, a couple of stores, and the same values cpu_log_admit leaves (a confirmed predicted fetch repeats its
   * start and end). Check builds take the one full path so the order assertion covers every producer. */
  if (cart->logLean && !cart->cycleLogHook) {
    if (kind == SA1_CPU_CYCLE_HALT || (!length && kind != SA1_CPU_CYCLE_IDLE_END)) return;
    if (kind == SA1_CPU_CYCLE_BUS) cart->logAccessStart = start;
    else if (__builtin_expect(start < cart->logLastStart, 0) && kind == SA1_CPU_CYCLE_NEXT) desync_note(DESYNC_LOG_ORDER);
    if (kind != SA1_CPU_CYCLE_IDLE_END) { cart->logLastStart = start; cart->logEnd = g_frontier = start + length; }
    return;
  }
#endif
  cart->noteCpuCycle(cart, start, length, address, kind);
}

/* One compiled instruction's bus cycles (back to back from `start`) as one entry, through the same append point: every cycle is
 * admitted exactly as cpu_log_append would admit it (order, hash, anticipated fetch), the SA-1's ring stores the entry once. SA-1
 * the other consumers read the frontier and the access time only. */
static inline void cpu_log_append_pattern(Cart *cart, uint64_t start, const struct Sa1Pattern *pattern) {
  cart->noteCpuPattern(cart, start, pattern);
}

/* The time of the S-CPU access in flight: the start of the bus cycle entry the producer published for it before the access reached
 * the cartridge (interpreted: as the cycle is made; compiled: through the access, the presync hook of the board). The cartridge
 * syncs every chip to this time (cart.c, cart_sync_access); no other copy of "now" is read. Equal to the clock where the log
 * restarted until a bus cycle is published. */
static inline uint64_t cpu_log_access_time(const Cart *cart) { return cart->logAccessStart; }

/* The end of the published log (the frontier), 0 when nothing was published. */
/* A board with no consumer that keeps history has the one global, g_frontier, which every charge and lean entry moves. */
/* The halt placement audit's board class (desync.h). */
static inline int cpu_log_board_class(const Cart *c) {
  return !c ? BOARD_PLAIN : c->sa1 ? BOARD_SA1 : c->superfx ? BOARD_SUPERFX : c->cx4 ? BOARD_CX4 : c->dsp1 ? BOARD_DSP1 : c->sdd1 ? BOARD_SDD1 : BOARD_PLAIN;
}

static inline uint64_t cpu_log_frontier(const Cart *cart) { return cart->logLean && !cart->logPublishes ? g_frontier : cart->logEnd; }

/* The debug-build check on the producers' clocks: the S-CPU's clock never runs ahead of the log end by more than the
 * instruction being published (`in_flight` clocks: 0 at an instruction boundary, where the instruction and the predicted
 * fetch after it are published). Nothing in release builds. Returns false (after printing, or aborting) on a violation. */
bool cpu_log_check_clock(Cart *cart, uint64_t clock, uint64_t in_flight);

/* A snapshot of the log's bookkeeping (frontier, latest entries, the anticipated fetch, the entry count and the SA1LOGHASH/count) taken
 * where a merged block's entries are published, restored when the entries after a boundary are popped (Rule 8: the producer appends,
 * an unconsumed entry is cut by a pop; designs/central-queue.md, part 2). The consumers' copies (the SA-1's ring) are cut by their own
 * pop. Nothing here is saved in a state. */
typedef struct CpuLogMark {
  uint64_t logAccessStart, logLastStart, logEnd, logIncoming, logRefreshStart, logRefreshEnd, logPredStart, frontier;
  uint32_t logPredLength, logPredAddress, logCount;
  bool logPred;
  uint64_t hash, hashCount;
} CpuLogMark;
void cart_log_hash_state(uint64_t *hash, uint64_t *count);
void cart_log_hash_set(int on);
void cpu_log_mark(const Cart *cart, CpuLogMark *m);
void cpu_log_cut_to(Cart *cart, const CpuLogMark *m);

/* Forget the log. */
void cpu_log_reset(Cart *cart);
/* The clock is a different timeline's (cpu_clock_restart: reset, state load, rewind/rollback load): reset the S-CPU log, every
 * consumer cursor (the SA-1's ring, idle spans, predicted-fetch and lookup hints, deferral) and the frontier, to `clock`.
 * This is the only way the log goes back; an append that starts before the latest entry without it is an order violation. */
void cpu_log_restart(Cart *cart, uint64_t clock);
/* Print the latest entries (what an abort prints). */
void cpu_log_dump(const Cart *cart, FILE *out);

#endif

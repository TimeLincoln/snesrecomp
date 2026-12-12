/* cx4_cost.h: the Cx4 (Hitachi HG51B169) step cost table, per engine (timing only; the cost-table header of the device, dev_cx4.h).
 *
 * The leaf (cx4.c, cx4_core.inc) in the new core charges nothing: at each point where the processor spends time it names the KIND of step (CX4_K_*) and the length comes
 * from the engine's table below (Cx4Time.len); the wrapper (core_cx4.c) advances the processor's clock by it. The unit is a processor clock (one cycle of the HG51B):
 * the clock ratio against the master clock is the table's header (cx4_clock_ratio).
 *   - a kind whose length is a number of the leaf's own giving holds the table's base and the leaf adds what the state gives: the wait states of a bus access (CX4_K_BUS and the
 *     kinds that wait on a bus: the table's 1 plus the wait-state register), or the whole count (a suspend's duration, the remaining time of a pending bus access): 0 here;
 *   - a kind an engine does not use holds 0.
 * The old core keeps the leaf's own literals (the values below are the same numbers). */
#ifndef SNES_SHAPES_CX4_COST_H
#define SNES_SHAPES_CX4_COST_H
#include <stdint.h>

enum {
  CX4_K_IDLE = 0,      /* one clock of a halted, locked or indefinitely suspended processor */
  CX4_K_FETCH,         /* the fetch and decode step of an instruction */
  CX4_K_BRANCH,        /* the extra of a taken JMP / JSR and of RTS */
  CX4_K_SKIP,          /* the extra of a taken SKIP */
  CX4_K_WAIT,          /* WAIT with a bus access pending: the pending count (not a table length) */
  CX4_K_SUSPEND,       /* a suspend of a set duration: the duration (not a table length) */
  CX4_K_CACHE,         /* one word of a program page load: the table's base plus the wait state of the address */
  CX4_K_DMA_SRC,       /* the source access of a DMA byte: the base plus the wait state of the address */
  CX4_K_DMA_DST,       /* the destination access of a DMA byte: the base plus the wait state of the address */
  CX4_K_BUS,           /* the clocks a started bus access ($2E / $2F register) stays pending: the base plus the wait state (not a step) */
  CX4_K_COUNT
};
typedef struct Cx4CostRow { const char *name; uint8_t len; const char *cite; } Cx4CostRow;

#define CX4_BSNES_TIMING "bsnes v115 sfc/coprocessor/hitachidsp/ and processor/hg51b/"
/* bsnes v115 (the reference's numbers, the model the leaf's bsnes behavior follows) */
static const Cx4CostRow cx4_cost_rows_bsnes[CX4_K_COUNT] __attribute__((unused)) = {
  [CX4_K_IDLE]    = { "idle clock",       1, CX4_BSNES_TIMING "hg51b/hg51b.cpp:25-32 main() (step(1) at :26 locked, :30 halted) and :65-66 suspend() without a duration" },
  [CX4_K_FETCH]   = { "fetch",            1, CX4_BSNES_TIMING "hg51b/hg51b.cpp:47-53 execute(): advance(); step(1) (:51) before the instruction runs" },
  [CX4_K_BRANCH]  = { "branch extra",     2, CX4_BSNES_TIMING "hg51b/instructions.cpp:178,186,262: step(2) of a taken JMP (:174-179), a taken JSR (:181-187) and RTS (:259-263)" },
  [CX4_K_SKIP]    = { "skip extra",       1, CX4_BSNES_TIMING "hg51b/instructions.cpp:265-269 instructionSKIP(): advance(); step(1) of a taken skip" },
  [CX4_K_WAIT]    = { "wait for the bus", 0, CX4_BSNES_TIMING "hg51b/instructions.cpp:318-321 instructionWAIT(): step(io.bus.pending) while an access is pending (the pending count)" },
  [CX4_K_SUSPEND] = { "suspend",          0, CX4_BSNES_TIMING "hg51b/hg51b.cpp:65-70 suspend(): step(io.suspend.duration) (:67, the register's count)" },
  [CX4_K_CACHE]   = { "page word",        1, CX4_BSNES_TIMING "hg51b/hg51b.cpp:72-92 cache(): step(wait(address)) (:87) per word; wait() (:19-23) = 1 + io.wait.rom or .ram" },
  [CX4_K_DMA_SRC] = { "DMA source byte",  1, CX4_BSNES_TIMING "hg51b/hg51b.cpp:94-110 dma(): step(wait(source)) (:102); wait() = 1 + io.wait.rom or .ram" },
  [CX4_K_DMA_DST] = { "DMA target byte",  1, CX4_BSNES_TIMING "hg51b/hg51b.cpp:94-110 dma(): step(wait(target)) (:105); wait() = 1 + io.wait.rom or .ram" },
  [CX4_K_BUS]     = { "bus access",       1, CX4_BSNES_TIMING "hg51b/registers.cpp:15,21,79,85 readRegister / writeRegister $2e, $2f: io.bus.pending = 1 + io.wait.rom or .ram" },
};
/* the engine's table: the bsnes numbers (device work is bsnes-only for now: an engine that borrows the device runs on them); NULL: unknown */
static inline const Cx4CostRow *cx4_cost_rows(const char *engine) {
  if (!engine) return 0;
  return cx4_cost_rows_bsnes;
}
/* The processor's clock against the master clock: a processor clock lasts master / cx4 master clocks (the cost table's header: a ratio, not a step length). The reference simulator
 * runs the processor at its board's crystal. */
typedef struct Cx4ClockRatio { uint32_t cx4, master; const char *cite; } Cx4ClockRatio;
static const Cx4ClockRatio cx4_clock_bsnes __attribute__((unused)) = { 20000000u, 21477272u,
  CX4_BSNES_TIMING "hitachidsp.cpp:38-42 power(): create(Enter, Frequency) with Frequency = the board's oscillator (sfc/cartridge/load.cpp:409-412; Database/Super Famicom.bml and heuristics/super-famicom.cpp:123: 20 MHz); hitachidsp.cpp:22-26 step(): clock += clocks * cpu.frequency (:24); "
  "cpu/timing.cpp:21-25 coprocessor->clock -= Clocks * coprocessor->frequency (the CPU's 21477272 against the processor's 20000000)" };
static inline const Cx4ClockRatio *cx4_clock_ratio(const char *engine) { return engine ? &cx4_clock_bsnes : 0; }
#endif

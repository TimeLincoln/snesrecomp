/* core_dsp1.h: the DSP-1 (NEC uPD77C25 / uPD7725 core) as a participant of the new core (designs/device-cpu-unify.md; designs/central-queue.md, DECIDED 2026-12-11: every device on the same
 * CPU-style model, the SA-1's wrapper methodology).
 *
 * The leaf (snes/dsp1.c) keeps the processor's registers and instruction behavior; the wrapper owns its time, the way core_sa1.c, core_gsu.c and core_cx4.c own theirs:
 *   - the leaf charges no time: it names the KIND of each step (shapes/dsp1_cost.h DSP1_K_*) and the wrapper's hook takes the length from the ENGINE'S COST TABLE (dsp1_cost_rows),
 *     advances the processor's clock and records the step; the S-CPU's accesses drive it (no timeline of its own);
 *   - the bsnes timing reference runs an instruction whole when the processor's clock is below the S-CPU's (necdsp.cpp:20-24, row dsp1_catchup_edge): the leaf runs instructions while
 *     the clocks until the S-CPU's time last (dsp1_nc_sync);
 *   - the S-CPU's side (the data and status register window of the board): the processor is brought to the access's clock, then the leaf makes the access (row dsp1_access_sync);
 *   - the processor has no line to the S-CPU: no link, no poll hook. */
#ifndef CORE_DSP1_H
#define CORE_DSP1_H
#include "core_dev_cpu.h"
#include "core_log.h"
#include "core_sched.h"
#include "snes/dsp1.h"
#include "snes/cart.h"
#include "snes/shapes/dsp1_cost.h"
#include "snes/shapes/shape_ref.h"
#include "shapes/dev_shape.h"

typedef struct CoreDsp1 {
  QmParticipant part;
  CoreLog log;
  Dsp1 *d;                    /* borrowed from the cart */
  const Cart *cart;           /* the board's window map */
  Dsp1Time time;              /* the leaf's seam (the hooks below) */
  uint8_t len[DSP1_K_COUNT];  /* the engine's cost table by kind */
  const Dsp1CostRow *rows;    /* the cost table's rows (names and cites) */
  const Dsp1ClockRatio *clk;  /* the processor's clock against the master clock (the cost table's header) */
  uint64_t g;                 /* the processor's clocks since power (its position in the log's units is g * master / dsp1) */
  uint64_t mc;                /* the master clock the processor has been run to */
  int64_t x;                  /* the clock ratio's remainder: -clock of the reference simulator, in 1/master units (what the processor is behind the S-CPU) */
  DevRef cost, exec;
  QmEntry held;               /* the run of idle clocks not yet in the log */
  /* the unit in progress (device-CPU block data): its step list predicted before it ran (the leaf's decode-ahead), the unit built from it, and where the recorded step is */
  Dsp1StepPred pred;
  int npred;                  /* steps predicted: 1, or -2 none (before the first unit, or the last one ended) */
  uint8_t seen;               /* the predicted step was recorded */
  CoreDevUnit unit, idle_unit;   /* the unit being published (one cycle: the step, its length in the log's clocks, one edge row) and the run of idle clocks */
  CoreSched sched;            /* the publishing context core_publish_unit needs (as the SA-1's): this processor the only member; the S-CPU's accesses drive it, it has no timeline of its own */
  CoreDevPred dp; uint32_t dplen; unsigned ndp;   /* the recorded step (type, kind), its length in the log's clocks, and whether it is not yet published */
  uint64_t win_g;             /* the processor's clock at the step */
  uint8_t inst;               /* a unit is in progress (not an idle stretch) */
  /* statistics (not state) */
  uint64_t accesses, catch_ups, steps, instructions, decoded, units, kind_steps[DSP1_K_COUNT];
} CoreDsp1;

/* `d`: the cart's DSP-1; `cart`: its board; `cost`: the engine whose cost table charges every step; `exec`: the behavior variant. 0 on failure (an HLE build, no firmware, an engine row this wrapper does not implement). */
int core_dsp1_init(CoreDsp1 *w, Dsp1 *d, const Cart *cart, DevRef cost, DevRef exec);
void core_dsp1_free(CoreDsp1 *w);
/* is the address the DSP-1's data / status register window of the board */
int core_dsp1_space(const CoreDsp1 *w, uint32_t a24);
uint8_t core_dsp1_cpu_read(CoreDsp1 *w, uint32_t a24, uint64_t t);
void core_dsp1_cpu_write(CoreDsp1 *w, uint32_t a24, uint8_t v, uint64_t t);
uint64_t core_dsp1_catch_up(CoreDsp1 *w, uint64_t target);
void core_dsp1_bring(CoreDsp1 *w, uint64_t t);
static inline uint64_t core_dsp1_clock(const CoreDsp1 *w) { return core_log_clock(&w->log); }
extern const QmParticipantOps core_dsp1_ops;
#endif

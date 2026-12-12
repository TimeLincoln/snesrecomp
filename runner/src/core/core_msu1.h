/* core_msu1.h: the MSU-1 as a participant of the new core (designs/device-cpu-unify.md; designs/central-queue.md, DECIDED 2026-12-11: every device on the same CPU-style model, the SA-1's wrapper methodology).
 *
 * The leaf (snes/msu1_chip.c) keeps the chip's registers, its data file and its audio track; the wrapper owns its time, the way core_dsp1.c owns the DSP-1's:
 *   - the leaf charges no time: it names the KIND of each step (shapes/msu1_cost.h MSU1_K_*) and the wrapper's hook takes the length from the ENGINE'S COST TABLE (msu1_cost_rows), advances the
 *     chip's clock and records the step. The chip's clock is the audio stream's: a thread of 44,100 Hz against the S-CPU's clock, one tick per stream sample (a frame read from the track, the decision at its
 *     end, or silence); the register accesses are made inside the S-CPU's access and have no length (MSU1_K_REG, 0);
 *   - the bsnes timing reference runs a tick whole while the chip's clock is below the S-CPU's (msu1.cpp:14-19 Enter, :21-48 main, :9-11 synchronizeCPU; cpu/timing.cpp:47-50): the leaf runs ticks
 *     while the clocks until the S-CPU's time last (msu1_chip_sync); the S-CPU's accesses drive it (no timeline of its own);
 *   - the S-CPU's side ($2000-$2007 of banks $00-$3F / $80-$BF, on any board): the chip is brought to the access's clock, then the leaf makes the access (cpu.synchronizeCoprocessors, :113, :143);
 *   - the chip has no line to the S-CPU: no link, no poll hook. */
#ifndef CORE_MSU1_H
#define CORE_MSU1_H
#include "core_dev_cpu.h"
#include "core_log.h"
#include "core_sched.h"
#include "snes/msu1_chip.h"
#include "snes/shapes/msu1_cost.h"
#include "snes/shapes/shape_ref.h"
#include "shapes/dev_shape.h"

typedef struct CoreMsu1 {
  QmParticipant part;
  CoreLog log;
  Msu1Chip chip;              /* the leaf */
  Msu1Time time;              /* the leaf's seam (the hooks below) */
  uint8_t len[MSU1_K_COUNT];  /* the engine's cost table by kind */
  const Msu1CostRow *rows;    /* the cost table's rows (names and cites) */
  const Msu1ClockRatio *clk;  /* the chip's clock against the master clock (the cost table's header) */
  uint64_t g;                 /* the chip's clocks since power (its position in the log's units is g * master / msu1) */
  uint64_t mc;                /* the master clock the chip has been run to */
  int64_t x;                  /* the clock ratio's remainder: -clock of the reference simulator, in 1/master units (what the chip is behind the S-CPU) */
  DevRef cost, exec;
  QmEntry held;               /* the run of idle clocks not yet in the log */
  Msu1StepPred pred;          /* the unit in progress: its step predicted before it ran (the leaf's decode-ahead) */
  int npred;                  /* steps predicted: 1, or -2 none (before the first unit, or the last one ended) */
  uint8_t seen;               /* the predicted step was recorded */
  CoreDevUnit unit, idle_unit;
  CoreSched sched;            /* the publishing context core_publish_unit needs (as the SA-1's): this chip the only member; the S-CPU's accesses drive it, it has no timeline of its own */
  CoreDevPred dp; uint32_t dplen; unsigned ndp;   /* the recorded step (type, kind), its length in the log's clocks, and whether it is not yet published */
  uint64_t win_g;             /* the chip's clock at the step */
  uint8_t inst;               /* a unit is in progress (not an idle stretch) */
  /* the stream's frames (what a consumer of the audio gets; the pair is before the S-DSP's mute): count and a hash over the float bit patterns (tests) */
  uint64_t stream_frames, stream_hash;
  /* statistics (not state) */
  uint64_t accesses, catch_ups, steps, ticks, decoded, units, kind_steps[MSU1_K_COUNT];
} CoreMsu1;

/* `base`: the ROM's path without its extension ("<base>.msu" is the data stream, "<base>-<N>.pcm" a track); `cost`: the engine whose cost table charges every step; `exec`: the behavior variant.
 * 1: the chip is there; 0: no chip ("<base>.msu" does not exist) or a failure (core_fail: an engine row this wrapper does not implement). */
int core_msu1_init(CoreMsu1 *w, const char *base, DevRef cost, DevRef exec);
void core_msu1_free(CoreMsu1 *w);
/* is the address one of the chip's registers ($2000-$2007 of banks $00-$3F / $80-$BF) */
int core_msu1_space(uint32_t a24);
uint8_t core_msu1_cpu_read(CoreMsu1 *w, uint32_t a24, uint64_t t);
void core_msu1_cpu_write(CoreMsu1 *w, uint32_t a24, uint8_t v, uint64_t t);
uint64_t core_msu1_catch_up(CoreMsu1 *w, uint64_t target);
void core_msu1_bring(CoreMsu1 *w, uint64_t t);
static inline uint64_t core_msu1_clock(const CoreMsu1 *w) { return core_log_clock(&w->log); }
extern const QmParticipantOps core_msu1_ops;
#endif

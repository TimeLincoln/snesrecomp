/* msu1_cost.h: the MSU-1 step cost table, per engine (timing only; the cost-table header of the device, dev_msu1.h).
 *
 * The MSU-1 has two kinds of work. Its REGISTER accesses ($2000-$2007) are made inside the S-CPU's own access and take no time of their own in the timing references (every length 0, as the
 * S-DD1's operations: the access is the S-CPU's cycle). Its AUDIO STREAM is a clock of its own: the chip is a thread of 44,100 Hz against the S-CPU's clock, and each tick of it is one stream
 * sample (one frame read from the track, the decision at the track's end, or nothing when no track plays). The leaf (msu1_chip.c) in the new core charges nothing: at each tick it names the KIND
 * (MSU1_K_*) and the length comes from the engine's table below (Msu1Time.len); the wrapper (core_msu1.c) advances the chip's clock by it. The unit of the stream is the chip's clock (one tick);
 * its ratio against the master clock is the table's header (msu1_clock_ratio). A run of ticks with nothing playing is one step (MSU1_K_IDLE with the number of ticks). The old core keeps its
 * own path (msu1.c: the host's mix calls consume the track, not a clock; the old tables are shapes/msu1_timing.c). */
#ifndef SNES_SHAPES_MSU1_COST_H
#define SNES_SHAPES_MSU1_COST_H
#include <stdint.h>

enum {
  MSU1_K_REG = 0,      /* an access of a register ($2000-$2007 read or write): made inside the S-CPU's access */
  MSU1_K_IDLE,         /* one tick with no track playing (the sample is silence, nothing changes) */
  MSU1_K_STREAM,       /* one tick that reads a frame (4 bytes) of the playing track */
  MSU1_K_END,          /* one tick at the end of the track's data (stop or loop), or with the track's file missing (stop) */
  MSU1_K_COUNT
};
typedef struct Msu1CostRow { const char *name; uint8_t len; const char *cite; } Msu1CostRow;

#define MSU1_BSNES_TIMING "bsnes v115 sfc/coprocessor/msu1/ "
/* bsnes v115 (the reference's numbers, the model the leaf's bsnes behavior follows) */
static const Msu1CostRow msu1_cost_rows_bsnes[MSU1_K_COUNT] __attribute__((unused)) = {
  [MSU1_K_REG] = { "register access", 0, MSU1_BSNES_TIMING "msu1.cpp:112-180 readIO / writeIO: cpu.synchronizeCoprocessors() and the register's effect, no step() (MSU1::step is called only from main(), :46)" },
  [MSU1_K_IDLE] = { "idle tick", 1, MSU1_BSNES_TIMING "msu1.cpp:21-48 main(): with io.audioPlay clear nothing changes, stream->sample(0, 0) (:45), step(1) (:46, one tick of the chip's clock), synchronizeCPU() (:47)" },
  [MSU1_K_STREAM] = { "stream tick", 1, MSU1_BSNES_TIMING "msu1.cpp:34-39 main(): io.audioPlayOffset += 4, one left and one right sample read from the track (two readl(2)), then the same step(1)" },
  [MSU1_K_END] = { "end tick", 1, MSU1_BSNES_TIMING "msu1.cpp:26-33 main(): audioFile->end() with io.audioPlay: stop (:28-30) or seek to the loop offset (:31-32) and no sample read; :40-42 no audioFile: io.audioPlay = false; the same step(1)" },
};
/* the engine's table: the bsnes numbers (device work is bsnes-only for now: an engine that borrows the device runs on them); NULL: unknown */
static inline const Msu1CostRow *msu1_cost_rows(const char *engine) {
  if (!engine) return 0;
  return msu1_cost_rows_bsnes;
}
/* The chip's clock against the master clock: a tick lasts master / msu1 master clocks (the cost table's header: a ratio, not a step length). */
typedef struct Msu1ClockRatio { uint32_t msu1, master; const char *cite; } Msu1ClockRatio;
static const Msu1ClockRatio msu1_clock_bsnes __attribute__((unused)) = { 44100u, 21477272u,
  MSU1_BSNES_TIMING "msu1.cpp:59-61 power(): create(MSU1::Enter, 44100) (the thread's frequency, clock = 0: sfc/sfc.hpp:75-86 Thread::create), :50-52 step(): clock += clocks * cpu.frequency (the CPU's 21477272: sfc/cpu/cpu.cpp:70, "
  "system.cpuFrequency()); sfc/cpu/timing.cpp:47-50 coprocessor->clock -= Clocks * coprocessor->frequency for the MSU-1 after the S-CPU's step (the 44100 against the 21477272); the stream runs while the clock is negative "
  "(cpu.synchronizeCoprocessors, sfc/cpu/cpu.cpp:21-25)" };
static inline const Msu1ClockRatio *msu1_clock_ratio(const char *engine) { return engine ? &msu1_clock_bsnes : 0; }
#endif

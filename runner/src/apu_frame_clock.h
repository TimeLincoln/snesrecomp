#pragma once
#include <stdint.h>

#define RTL_MASTER_CYCLES_PER_FRAME 357368ull
#define RTL_APU_CYCLES_PER_FRAME 17088ull

/* A host iteration can include an NMI-disabled loader spanning many hardware
 * frames. Keep its elapsed time when beginning the following iteration. */
typedef struct RtlApuFrameClock {
  uint64_t start_master, start_guest, next_guest, last_duration;
  /* Master clocks the last iteration really ran (no one-field floor). Host
   * pacing only; never feeds the APU timeline. */
  uint64_t last_master_run;
} RtlApuFrameClock;

static inline void rtl_apu_clock_begin(RtlApuFrameClock *clock, uint64_t master) {
  clock->start_master = master;
  clock->start_guest = clock->next_guest;
}

static inline uint64_t rtl_apu_clock_now(const RtlApuFrameClock *clock,
                                        uint64_t master) {
  /* RESET may initialize CPU state inside the first host iteration. */
  uint64_t within = master >= clock->start_master ? master - clock->start_master : 0;
  return clock->start_guest + within * RTL_APU_CYCLES_PER_FRAME /
                               RTL_MASTER_CYCLES_PER_FRAME;
}

static inline uint64_t rtl_apu_clock_finish(RtlApuFrameClock *clock,
                                           uint64_t master) {
  uint64_t end = rtl_apu_clock_now(clock, master);
  uint64_t minimum = clock->start_guest + RTL_APU_CYCLES_PER_FRAME;
  if (end < minimum) end = minimum;  /* WAI still advances a hardware frame. */
  clock->last_duration = end - clock->start_guest;
  clock->last_master_run = master >= clock->start_master ? master - clock->start_master : 0;
  clock->next_guest = end;
  /* Leave the current origin intact: raster IRQs can still touch APU ports
   * between the completed game iteration and the next clock_begin. */
  return end;
}

/* Guest frame periods the host should charge the wall clock for an iteration
 * that ran `master_run` CPU master clocks. A host iteration ends at its own
 * boundary (0.8-1.2 fields in practice, mean 1.0), and in master-clock APU
 * mode the SPC/DSP produce exactly the audio of the master clocks run, so
 * charging a whole field per iteration starves the output on short ones.
 * Clamped so a degenerate iteration cannot stall or burst the pacer. */
#define RTL_PACE_PERIODS_MIN 0.25
static inline double rtl_pace_periods(uint64_t master_run, double fallback) {
  if (!master_run) return fallback;
  double p = (double)master_run / (double)RTL_MASTER_CYCLES_PER_FRAME;
  return p < RTL_PACE_PERIODS_MIN ? RTL_PACE_PERIODS_MIN : p;
}

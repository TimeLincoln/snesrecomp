/* Host pacing charges an iteration the master clocks it ran, not a whole field.
 * Header-only: the math lives in runner/src/apu_frame_clock.h. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "../runner/src/apu_frame_clock.h"

int main(void) {
  const uint64_t F = RTL_MASTER_CYCLES_PER_FRAME;
  assert(fabs(rtl_pace_periods(F, 9.0) - 1.0) < 1e-12);
  assert(fabs(rtl_pace_periods(F * 81 / 100, 9.0) - 0.81) < 1e-4);   /* short: not rounded up to a field */
  assert(fabs(rtl_pace_periods(F * 119 / 100, 9.0) - 1.19) < 1e-4);
  assert(rtl_pace_periods(0, 1.5) == 1.5);                            /* nothing run: fallback */
  assert(rtl_pace_periods(10, 1.0) == RTL_PACE_PERIODS_MIN);          /* degenerate: clamped */
  assert(fabs(rtl_pace_periods(F * 43, 1.0) - 43.0) < 1e-9);          /* loader spanning many fields */

  /* The clock records the real run next to the floored APU duration. */
  RtlApuFrameClock c = {0};
  rtl_apu_clock_begin(&c, 1000);
  (void)rtl_apu_clock_finish(&c, 1000 + F * 8 / 10);
  assert(c.last_duration == RTL_APU_CYCLES_PER_FRAME);                /* APU floor unchanged */
  assert(c.last_master_run == F * 8 / 10);
  /* Wall time over a mean-1.0 sequence equals emulated time exactly. */
  double wall = 0; uint64_t master = 0;
  const uint64_t runs[4] = {F * 81 / 100, F * 119 / 100, F * 95 / 100, F * 105 / 100};
  for (int i = 0; i < 4000; ++i) { wall += rtl_pace_periods(runs[i & 3], 1.0); master += runs[i & 3]; }
  assert(fabs(wall - (double)master / F) < 1e-6);
  return 0;
}

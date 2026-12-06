/*
 * host_clock_test.c — the desktop host's pacing clock (runner/src/desktop/
 * host_clock.c), checked in isolation.
 *
 * These cases came up from SuperMetroidRecomp with the clock itself. Each one
 * is a bug that shipped: a lag frame that made the next N frames burst, a
 * paused window whose wall-time debt was repaid as a sprint, a loader whose
 * 18 hardware periods were counted a second time as 17 extra iterations.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "host_clock.h"

#ifdef SNES_TEST_REFERENCE_CLOCK
#define COMPLETE(c, start, now, debt, periods) \
  ((void)(start), snes_host_clock_simulation_done(c, now, debt, periods))
#else
#define COMPLETE snes_host_clock_simulation_done_from_start
#endif

static void completed_work_is_not_idle(double work, double present) {
  SnesHostClock c;
  snes_host_clock_reset(&c, 0, SNES_HOST_NTSC_HZ, 60);
  double now=0, idle=0;
  for(unsigned i=0;i<120;++i) {
    if(now<c.next_simulation) {idle+=c.next_simulation-now;now=c.next_simulation;}
    double started=now;now+=work;
    COMPLETE(&c,started,now,false,1);now+=present;
  }
  printf("host work=%.3f present=%.3f: wall=%.6f idle=%.6f fps=%.3f\n",
      work,present,now,idle,120/now);
  assert(idle<1e-9 && fabs(now-120*(work+present))<1e-9);
}

int main(void) {
  /* Slow CPU work and serial guest/presentation work must run at their real
   * capacity; re-anchoring after completion adds an artificial idle period. */
  completed_work_is_not_idle(0.018,0);
  completed_work_is_not_idle(0.011,0.008);
  const double sim = SNES_HOST_NTSC_HZ;
  const unsigned rates[] = {60, 90, 120, 144, 165, 240, 360};
  for (unsigned r = 0; r < sizeof(rates) / sizeof(rates[0]); ++r) {
    SnesHostClock clock;
    snes_host_clock_reset(&clock, 0, sim, rates[r]);
    for (int ms = 0; ms <= 10000; ++ms) {
      double now = ms / 1000.0;
      while (snes_host_clock_simulation_due(&clock, now))
        snes_host_clock_simulation_done(&clock, now, false, 1);
      if (snes_host_clock_presentation_due(&clock, now))
        snes_host_clock_presentation_done(&clock, now);
      double alpha = snes_host_clock_alpha(&clock, now);
      assert(alpha >= 0 && alpha <= 1);
    }
    /* Ten seconds of NTSC frames, whatever the presentation rate. */
    assert(clock.simulation_frames == 601);
    assert(clock.presentations >= rates[r] * 10 - 1 &&
           clock.presentations <= rates[r] * 10 + 1);
  }

  /* Realtime play must discard stalled wall-time debt: five seconds without
   * a simulated frame is one frame, not three hundred. */
  SnesHostClock stalled;
  snes_host_clock_reset(&stalled, 0, sim, 144);
  snes_host_clock_presentation_done(&stalled, 5);
  assert(stalled.simulation_frames == 0 && snes_host_clock_simulation_due(&stalled, 5));
  while (snes_host_clock_simulation_due(&stalled, 5))
    snes_host_clock_simulation_done(&stalled, 5, false, 1);
  assert(stalled.simulation_frames == 1);
  SnesHostClock dispatch;
  snes_host_clock_reset(&dispatch,0,sim,144);
  COMPLETE(&dispatch,5,5,false,1);
  assert(dispatch.simulation_frames==1 && !snes_host_clock_simulation_due(&dispatch,5));
  /* Dropping a late dispatch cannot throw away genuine multi-period guest
   * work; preserve-debt loading still retains its original clock phase. */
  snes_host_clock_reset(&dispatch,0,sim,144);
  COMPLETE(&dispatch,5,5.1,false,18);
  assert(fabs(dispatch.next_simulation-(5+18/sim))<1e-9);
  snes_host_clock_reset(&dispatch,0,sim,144);
  COMPLETE(&dispatch,5,5.1,true,18);
  assert(fabs(dispatch.next_simulation-18/sim)<1e-9);

  /* A title may ask to PRESERVE the debt (a loading phase that refills a
   * guest-driven audio queue) -- then the backlog is repaid in full. */
  SnesHostClock loading;
  snes_host_clock_reset(&loading, 0, sim, 144);
  while (snes_host_clock_simulation_due(&loading, 5))
    snes_host_clock_simulation_done(&loading, 5, true, 1);
  assert(loading.simulation_frames == 301);

  /* A frame that spanned 18 hardware periods already generated their audio.
   * Waiting those periods must not trigger 17 extra game iterations. */
  SnesHostClock extended;
  snes_host_clock_reset(&extended, 0, sim, 165);
  snes_host_clock_simulation_done(&extended, 0.23, true, 18);
  assert(fabs(extended.next_simulation - 18 / sim) < 1e-9);
  assert(!snes_host_clock_simulation_due(&extended, 0.29));
  snes_host_clock_simulation_done(&extended, 18 / sim, false, 1);
  assert(fabs(extended.next_simulation - 19 / sim) < 1e-9);

  /* A PAL title passes its own rate; nothing in the clock is NTSC. */
  SnesHostClock pal;
  snes_host_clock_reset(&pal, 0, 50.0, 50.0);
  for (int ms = 0; ms <= 1000; ++ms) {
    double now = ms / 1000.0;
    while (snes_host_clock_simulation_due(&pal, now))
      snes_host_clock_simulation_done(&pal, now, false, 1);
  }
  assert(pal.simulation_frames >= 50 && pal.simulation_frames <= 51); /* 1.0 vs 50 x 0.02 in floating point */

  /* Presentation-rate policy: an explicit supported fps wins, otherwise the
   * display's refresh, clamped; garbage falls back to 60. */
  assert(snes_host_valid_fps(0) && snes_host_valid_fps(144) && !snes_host_valid_fps(100));
  assert(snes_host_presentation_hz(0, 165) == 165);
  assert(snes_host_presentation_hz(0, 1000) == 360);
  assert(snes_host_presentation_hz(0, NAN) == 60);
  assert(snes_host_presentation_hz(120, 165) == 120);
  assert(snes_host_presentation_hz(100, 165) == 165);

  /* Presentation mode (0 auto, 1 lockstep, 2 decoupled). */
  assert(!snes_host_presentation_decoupled(0, 60.0, SNES_HOST_NTSC_HZ, false));
  assert(!snes_host_presentation_decoupled(0, 59.94, SNES_HOST_NTSC_HZ, false));
  assert(!snes_host_presentation_decoupled(0, 60.0988, SNES_HOST_NTSC_HZ, false));
  assert(!snes_host_presentation_decoupled(0, 60.5, SNES_HOST_NTSC_HZ, false));
  assert(snes_host_presentation_decoupled(0, 61.0, SNES_HOST_NTSC_HZ, false));  /* beyond 1% */
  assert(snes_host_presentation_decoupled(0, 74.970, SNES_HOST_NTSC_HZ, false));
  assert(snes_host_presentation_decoupled(0, 144.0, SNES_HOST_NTSC_HZ, false));
  assert(snes_host_presentation_decoupled(0, 120.0, SNES_HOST_NTSC_HZ, false));
  assert(snes_host_presentation_decoupled(0, 60.0, 50.007, false));            /* PAL title on a 60 Hz panel */
  assert(!snes_host_presentation_decoupled(0, 50.0, 50.007, false));
  assert(!snes_host_presentation_decoupled(0, 74.970, SNES_HOST_NTSC_HZ, true)); /* variable refresh */
  assert(!snes_host_presentation_decoupled(0, NAN, SNES_HOST_NTSC_HZ, false));  /* unknown display */
  assert(!snes_host_presentation_decoupled(0, 0, SNES_HOST_NTSC_HZ, false));
  assert(!snes_host_presentation_decoupled(1, 74.970, SNES_HOST_NTSC_HZ, false)); /* forced lockstep */
  assert(snes_host_presentation_decoupled(2, 60.0, SNES_HOST_NTSC_HZ, false));    /* forced decoupled */
  assert(snes_host_presentation_decoupled(2, 74.970, SNES_HOST_NTSC_HZ, true));

  /* Black frame insertion: the decision (refresh, multiple, tolerance). */
  {
    const char *why;
    const double pal = 50.007;
    assert(snes_host_bfi_multiple(kSnesBfi_Off, 0, 120, sim, false, &why) == 0 && why == NULL);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 120.0, sim, false, &why) == 2);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 119.88, sim, false, &why) == 2);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 180.0, sim, false, &why) == 3);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 240.0, sim, false, &why) == 4);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 100.0, pal, false, &why) == 2);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 150.0, pal, false, &why) == 3);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 200.0, pal, false, &why) == 4);
    /* Not within 1% of a multiple: off, with a reason. */
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 74.970, sim, false, &why) == 0 && why);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 144.0, sim, false, &why) == 0 && why);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 165.0, sim, false, &why) == 0 && why);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 60.0, sim, false, &why) == 0 && why);   /* multiple 1 */
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 60.0, pal, false, &why) == 0 && why);   /* PAL title on 60 Hz */
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 121.5, sim, false, &why) == 0 && why);  /* 1.2% off 2x */
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 120.0, sim, true, &why) == 0 && why);   /* variable refresh */
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, NAN, sim, false, &why) == 0 && why);
    assert(snes_host_bfi_multiple(kSnesBfi_Auto, 0, 960.0, sim, false, &why) == 0 && why);  /* 16x: above the maximum */
    /* A fixed N must match the display too. */
    assert(snes_host_bfi_multiple(kSnesBfi_Fixed, 2, 120.0, sim, false, &why) == 2);
    assert(snes_host_bfi_multiple(kSnesBfi_Fixed, 4, 240.0, sim, false, &why) == 4);
    assert(snes_host_bfi_multiple(kSnesBfi_Fixed, 2, 240.0, sim, false, &why) == 0 && why);
    assert(snes_host_bfi_multiple(kSnesBfi_Fixed, 2, 74.970, sim, false, &why) == 0 && why);
    assert(snes_host_bfi_multiple(kSnesBfi_Fixed, 1, 60.0, sim, false, &why) == 0 && why);
  }

  /* Simulated 120 Hz display against the emulated clock: the refresh log must alternate lit/black, and every lit
   * refresh must show a new game frame (the log of the present path prints the same columns). */
  for (unsigned mult = 2; mult <= 4; ++mult) {
    SnesHostClock c;
    const double refresh = sim * mult * 1.0016;   /* a real panel: close to, never exactly, a multiple */
    snes_host_clock_reset(&c, 0, sim, refresh);
    SnesHostBfi b;
    snes_host_bfi_reset(&b, snes_host_bfi_multiple(kSnesBfi_Auto, 0, refresh, sim, false, NULL));
    assert(b.n == mult);
    uint64_t last_lit_frame = 0, refreshes = 0, nonalternating = 0, dup_lit = 0;
    int since_lit = -1;
    const double dt = 1.0 / refresh;
    for (double now = 0; now < 20.0; now += dt) {      /* one iteration = one refresh */
      while (snes_host_clock_simulation_due(&c, now + dt))   /* a frame due before the next refresh is simulated now */
        snes_host_clock_simulation_done(&c, now, false, 1);
      bool lit = snes_host_bfi_next_lit(&b, c.simulation_frames);
      ++refreshes;
      if (lit) {
        if (since_lit >= 0 && since_lit != (int)mult - 1) ++nonalternating;
        if (c.simulation_frames == last_lit_frame) ++dup_lit;
        last_lit_frame = c.simulation_frames;
        since_lit = 0;
      } else if (since_lit >= 0) ++since_lit;
    }
    printf("bfi x%u: %llu refreshes, %llu lit, %llu black, %llu repeated, %llu off-cadence\n", mult,
           (unsigned long long)refreshes, (unsigned long long)b.lit, (unsigned long long)b.black,
           (unsigned long long)b.repeated, (unsigned long long)nonalternating);
    assert(b.lit + b.black == refreshes);
    assert(nonalternating == 0);                        /* exactly one lit refresh then mult-1 black, every cycle */
    /* Display slightly above mult x the game rate: a lit frame is repeated now and then, never a longer black run. */
    assert(b.lit >= refreshes / mult - 1 && b.lit <= refreshes / mult + 1);
    assert(dup_lit == b.repeated);
  }
  /* The simulated frame stream is untouched by the decision: the same frames with it on and off. */
  {
    SnesHostBfi b; snes_host_bfi_reset(&b, 2);
    assert(snes_host_bfi_next_lit(&b, 5) && !snes_host_bfi_next_lit(&b, 6) && snes_host_bfi_next_lit(&b, 6));
    snes_host_bfi_reset(&b, 0);
    assert(snes_host_bfi_next_lit(&b, 1) && snes_host_bfi_next_lit(&b, 1));     /* off: always lit */
  }

  puts("host_clock: all checks passed");
  return 0;
}

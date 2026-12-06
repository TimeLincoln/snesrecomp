/* host_clock.c — see host_clock.h. */
#include "host_clock.h"

#include <math.h>
#include <stddef.h>

void snes_host_clock_reset(SnesHostClock *c, double now,
                           double simulation_hz, double presentation_hz) {
  *c = (SnesHostClock){
      .next_simulation = now,
      .next_presentation = now,
      .simulation_hz = isfinite(simulation_hz) && simulation_hz > 0
                           ? simulation_hz : SNES_HOST_NTSC_HZ,
      .presentation_hz = isfinite(presentation_hz) && presentation_hz > 0
                             ? presentation_hz : 60};
}

bool snes_host_clock_simulation_due(const SnesHostClock *c, double now) {
  return now >= c->next_simulation;
}

static void simulation_done(SnesHostClock *c, double now, bool preserve_debt,
                            double elapsed_periods, double restart_at) {
  double deadline = c->next_simulation + elapsed_periods / c->simulation_hz;
  /* Keep ordinary sub-frame scheduling jitter on the original phase. A
   * loader may preserve its backlog so its non-interactive frames refill the
   * guest-driven audio queue; all ordinary gameplay drops stale work. */
  c->next_simulation = preserve_debt || now <= deadline
      ? deadline : restart_at;
  ++c->simulation_frames;
}

void snes_host_clock_simulation_done(SnesHostClock *c, double now,
                                     bool preserve_debt, double elapsed_periods) {
  simulation_done(c, now, preserve_debt, elapsed_periods,
                  now + 1.0 / c->simulation_hz);
}

void snes_host_clock_simulation_done_from_start(SnesHostClock *c,
    double started_at, double now, bool preserve_debt, double elapsed_periods) {
  /* Work already consumed time in this frame. Dropping stale scheduling debt
   * must not add another full period after that work finished. Genuine guest
   * lag periods still count, and a paused/late dispatch starts a fresh phase. */
  simulation_done(c, now, preserve_debt, elapsed_periods,
                  started_at + elapsed_periods / c->simulation_hz);
}

bool snes_host_clock_presentation_due(const SnesHostClock *c, double now) {
  return now >= c->next_presentation;
}

void snes_host_clock_presentation_done(SnesHostClock *c, double now) {
  double period = 1.0 / c->presentation_hz;
  double overdue = fmax(0, now - c->next_presentation);
  uint64_t missed = (uint64_t)floor(overdue / period);
  c->missed_presentations += missed;
  c->next_presentation += (double)(missed + 1) * period;
  ++c->presentations;
}

double snes_host_clock_alpha(const SnesHostClock *c, double now) {
  return fmax(0, fmin(1, 1 - (c->next_simulation - now) * c->simulation_hz));
}

double snes_host_clock_next_deadline(const SnesHostClock *c) {
  return fmin(c->next_simulation, c->next_presentation);
}

bool snes_host_valid_fps(unsigned fps) {
  return fps == 0 || fps == 60 || fps == 90 || fps == 120 || fps == 144 ||
         fps == 165 || fps == 240 || fps == 360;
}

double snes_host_presentation_hz(unsigned fps, double display_refresh) {
  if (!snes_host_valid_fps(fps)) fps = 0;
  if (fps) return fps;
  if (!isfinite(display_refresh) || display_refresh < 1) return 60;
  return fmin(display_refresh, 360);
}

bool snes_host_presentation_decoupled(int mode, double display_refresh,
                                      double simulation_hz, bool variable_refresh) {
  if (mode == 1) return false;
  if (mode == 2) return true;
  if (variable_refresh) return false;
  if (!isfinite(display_refresh) || display_refresh < 1 ||
      !isfinite(simulation_hz) || simulation_hz <= 0) return false;
  return fabs(display_refresh - simulation_hz) > simulation_hz * SNES_HOST_PRESENT_TOLERANCE;
}

unsigned snes_host_bfi_multiple(int mode, unsigned fixed_n, double display_refresh,
                                double simulation_hz, bool variable_refresh, const char **why) {
  static const char *none;
  if (!why) why = &none;
  *why = NULL;
  if (mode != kSnesBfi_Auto && mode != kSnesBfi_Fixed) return 0;
  if (variable_refresh) { *why = "variable-refresh display"; return 0; }
  if (!isfinite(display_refresh) || display_refresh < 1 || !isfinite(simulation_hz) || simulation_hz <= 0) {
    *why = "display refresh unknown"; return 0;
  }
  double ratio = display_refresh / simulation_hz;
  unsigned n = mode == kSnesBfi_Fixed ? fixed_n : (unsigned)floor(ratio + 0.5);
  if (n < 2) { *why = "display refresh is below twice the game rate"; return 0; }
  if (n > SNES_HOST_BFI_MAX) { *why = "multiple above the supported maximum"; return 0; }
  if (fabs(display_refresh - n * simulation_hz) > n * simulation_hz * SNES_HOST_BFI_TOLERANCE) {
    *why = "display refresh is not within 1% of an integer multiple of the game rate"; return 0;
  }
  return n;
}

void snes_host_bfi_reset(SnesHostBfi *b, unsigned n) {
  *b = (SnesHostBfi){.n = n};
}

bool snes_host_bfi_next_lit(SnesHostBfi *b, uint64_t newest_frame) {
  if (b->n < 2) { ++b->lit; return true; }
  if (b->black_left > 0) {
    --b->black_left;
    ++b->black;
    return false;
  }
  if (b->has_lit && newest_frame == b->last_lit_frame) ++b->repeated;
  b->has_lit = true;
  b->last_lit_frame = newest_frame;
  b->black_left = b->n - 1;
  ++b->lit;
  return true;
}

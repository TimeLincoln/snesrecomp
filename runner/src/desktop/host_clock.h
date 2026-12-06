#pragma once

/*
 * host_clock.h — the desktop host's simulation/presentation pacing clock.
 *
 * Two independent deadlines: when the next guest frame is due, and when the
 * next presented frame is due. They coincide for an ordinary host (present
 * every simulated frame). A host with a custom presenter may present at the
 * display's refresh rate while simulating at the guest's, interpolating
 * between simulated frames; `alpha` is the interpolation weight.
 *
 * Debt policy: an ordinary slow frame drops its wall-time debt (the next
 * deadline is re-anchored to now) so the guest never bursts forward to catch
 * up. A game may ask to PRESERVE the debt for phases where bursting is the
 * right thing -- Super Metroid's door transitions, whose non-interactive
 * frames refill the guest-driven audio queue -- through the host descriptor's
 * keep_pacing_debt hook.
 *
 * Moved up from SuperMetroidRecomp's sm_video.c, where it was called SmClock
 * and hardwired to that title's frame rate. Nothing in it was Super Metroid.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* NTSC SNES field rate: 21.477272 MHz / (262 * 1364). */
#define SNES_HOST_NTSC_HZ 60.098811862

typedef struct SnesHostClock {
  double next_simulation, next_presentation;
  double simulation_hz, presentation_hz;
  uint64_t simulation_frames, presentations, missed_presentations;
} SnesHostClock;

void   snes_host_clock_reset(SnesHostClock *c, double now,
                             double simulation_hz, double presentation_hz);
bool   snes_host_clock_simulation_due(const SnesHostClock *c, double now);
/* `elapsed_periods` is how many guest frame periods the simulated frame
 * actually spanned (RtlLastFramePeriods()); a lag frame spans more than one. */
void   snes_host_clock_simulation_done(SnesHostClock *c, double now,
                                       bool preserve_debt, double elapsed_periods);
/* Whole-frame owner: pass the actual dispatch and completion timestamps.
 * A late restart is measured from dispatch, so completed work counts toward
 * the period instead of creating another idle wait. The completion-only API
 * above retains its existing policy for legacy callers without dispatch time. */
void snes_host_clock_simulation_done_from_start(SnesHostClock *c,
    double started_at, double now, bool preserve_debt, double elapsed_periods);
bool   snes_host_clock_presentation_due(const SnesHostClock *c, double now);
void   snes_host_clock_presentation_done(SnesHostClock *c, double now);
double snes_host_clock_alpha(const SnesHostClock *c, double now);
double snes_host_clock_next_deadline(const SnesHostClock *c);

/* Which presentation rate to run at: an explicit fps if it is one the clock
 * supports, else the display's refresh, clamped to a sane range. 0 = display. */
bool   snes_host_valid_fps(unsigned fps);
double snes_host_presentation_hz(unsigned fps, double display_refresh);

/* Presentation mode decision. `mode` is the config value (0 auto, 1 lockstep,
 * 2 decoupled, the kSnesPresentation_* values in config.h). Auto decouples when
 * the display refresh is not within SNES_HOST_PRESENT_TOLERANCE (relative) of
 * the emulated frame rate: a lockstep present then waits on a refresh that does
 * not divide the frame period, and the two pacers beat against each other.
 * An unknown refresh (<1 Hz, NaN) and a variable-refresh display stay lockstep. */
#define SNES_HOST_PRESENT_TOLERANCE 0.01
bool snes_host_presentation_decoupled(int mode, double display_refresh,
                                      double simulation_hz, bool variable_refresh);

/* Black frame insertion ([Graphics] BlackFrameInsertion = off | auto | N, docs/DISPLAY_PACING.md): on a display
 * whose refresh is an integer multiple N of the emulated frame rate, show each game frame for one refresh and
 * black (or a dimmed frame) for the other N-1. Presentation only. */
enum { kSnesBfi_Off = 0, kSnesBfi_Auto = 1, kSnesBfi_Fixed = 2 };   /* config values */
#define SNES_HOST_BFI_MAX 8
#define SNES_HOST_BFI_TOLERANCE 0.01   /* relative, like SNES_HOST_PRESENT_TOLERANCE */
/* The multiple N (2..SNES_HOST_BFI_MAX) to insert at, or 0 for off. `mode` is the config value; `fixed_n` the
 * count of a Fixed mode. The refresh must be within SNES_HOST_BFI_TOLERANCE of N x simulation_hz (auto picks the
 * nearest integer N >= 2); anything else, and a variable-refresh display, is off. `why` (optional) receives a
 * short reason for an off result of an enabled mode, NULL when it is simply off by configuration. */
unsigned snes_host_bfi_multiple(int mode, unsigned fixed_n, double display_refresh,
                                double simulation_hz, bool variable_refresh, const char **why);

/* Phase lock to the game frame. Call once per refresh with the number of the newest completed game frame; true =
 * show that frame, false = show black. A new frame starts a cycle (one lit refresh, then n-1 black); a frame that
 * arrives early waits for the cycle to end and the newest one is shown; if the cycle has ended and no new frame has
 * arrived (a lag frame, or a display a hair faster than n x the game rate) the last frame is lit again, so the
 * duty cycle never gaps. */
typedef struct SnesHostBfi {
  unsigned n, black_left;
  bool has_lit;
  uint64_t last_lit_frame;
  uint64_t lit, black, repeated;   /* counters */
} SnesHostBfi;
void snes_host_bfi_reset(SnesHostBfi *b, unsigned n);
bool snes_host_bfi_next_lit(SnesHostBfi *b, uint64_t newest_frame);

#ifdef __cplusplus
}
#endif

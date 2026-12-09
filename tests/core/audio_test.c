/* Sound from the new core (core_run_audio): tone_rom.h's synthetic ROM uploads an SPC700 program through the IPL ports that keys a square wave on
 * through the S-DSP. A session drains the APU leaf's output ring after each field. Checks, bsnes, fpga and mesence:
 *   1. from the first non-silent sample on, the session's samples equal the APU leaf's own reference (the same program uploaded the same way into
 *      a standalone leaf) pair for pair over 4000 pairs;
 *   2. the tone: 32-sample square periods (1001.25 Hz at the native 32040 Hz);
 *   3. the ring fills at the native rate: each field after the first adds the field's length in samples (a field of 357368 or 357364 master
 *      clocks; 21477272 / 32040 / 21.333... = one sample per 670.3 clocks: 533 +- 1);
 *   4. the audio lock (core_run_set_audio_lock) is taken and released in pairs around the leaf's runs, and the run with it equals the run without. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_run.h"
#include "tone_rom.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

enum { NF = 24, CAP = NF * 600, M = 4000 };
static unsigned g_locks, g_unlocks; static int g_depth, g_bad_depth;
static void count_lock(int enter) { if (enter) { g_locks++; if (g_depth++) g_bad_depth = 1; } else { g_unlocks++; if (--g_depth) g_bad_depth = 1; } }

static void test_model(const char *model, const uint8_t *rom, const int16_t *ref, unsigned nref) {
  int16_t *s = calloc(CAP * 2, sizeof *s);
  unsigned per[NF] = { 0 }, n = 0;
  CoreRunResult *r = calloc(1, sizeof *r), *r2 = calloc(1, sizeof *r2);
  CoreRunOpts o = { .frames = NF, .log_head = 4, .model = model };
  CoreRunSession *ss = core_run_open(rom, TONE_ROM_SIZE, &o, NULL, r);
  CHECK(ss != NULL);
  if (!ss) { free(s); free(r); free(r2); return; }
  g_locks = g_unlocks = 0; g_depth = g_bad_depth = 0;
  core_run_set_audio_lock(ss, count_lock);
  for (unsigned f = 0; f < NF; f++) { CHECK(core_run_field(ss) == 1); per[f] = tone_drain(core_run_audio(ss), s, &n, CAP); }
  core_run_close(ss);
  CHECK(r->ok);
  /* 1. against the reference */
  const unsigned a0 = tone_first_sound(s, n), b0 = tone_first_sound(ref, nref);
  CHECK(a0 < n && a0 + M <= n && b0 + M <= nref);
  unsigned diff = 0, first = M;
  if (a0 + M <= n && b0 + M <= nref)
    for (unsigned i = 0; i < M; i++) if (s[2 * (a0 + i)] != ref[2 * (b0 + i)] || s[2 * (a0 + i) + 1] != ref[2 * (b0 + i) + 1]) { if (first == M) first = i; diff++; }
  if (diff) fprintf(stderr, "  [%s] %u of %u pairs differ from the reference, first at %u: %d/%d want %d/%d\n", model, diff, M, first,
                    s[2 * (a0 + first)], s[2 * (a0 + first) + 1], ref[2 * (b0 + first)], ref[2 * (b0 + first) + 1]);
  CHECK(diff == 0);
  /* 2. the tone: sign changes every 16 samples once it plays (the interpolation smooths the edges; count the sign of L over whole periods) */
  unsigned flips = 0;
  for (unsigned i = a0 + 64; i + 1 < a0 + 64 + 32 * 64 && i + 1 < n; i++) flips += (s[2 * i] >= 0) != (s[2 * (i + 1)] >= 0);
  if (flips != 128) { fprintf(stderr, "  [%s] %u sign changes:", model, flips); for (unsigned i = a0; i < a0 + 80 && i < n; i++) fprintf(stderr, " %d", s[2 * i]); fprintf(stderr, "\n"); }
  CHECK(flips == 128);
  /* 3. the native rate */
  unsigned off = 0;
  for (unsigned f = 1; f < NF; f++) if (per[f] < 532 || per[f] > 534) { if (!off) fprintf(stderr, "  [%s] field %u: %u samples\n", model, f + 1, per[f]); off++; }
  CHECK(off == 0);
  /* 4. the lock: in pairs, never nested; the run equals one without the lock */
  CHECK(g_locks > 0 && g_locks == g_unlocks && !g_bad_depth);
  CHECK(core_run_rom(rom, TONE_ROM_SIZE, &o, r2) == 1 && r2->frame_hash == r->frame_hash && r2->log_hash == r->log_hash && r2->clock == r->clock);
  printf("  [%s] %u fields, %u sample pairs (first sound at %u; reference at %u), %u pairs equal the leaf's reference, %u locks\n", model, NF, n, a0, b0, M, g_locks);
  free(s); free(r); free(r2);
}

int main(void) {
  uint8_t *rom = tone_rom_make();
  int16_t *ref = calloc((M + 64) * 2, sizeof *ref);
  const unsigned nref = tone_reference(ref, M + 64);
  CHECK(nref == M + 64 && tone_first_sound(ref, nref) < 64);
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) test_model(models[i], rom, ref, nref);
  free(rom); free(ref);
  if (g_fail) { fprintf(stderr, "core audio: %d failures\n", g_fail); return 1; }
  printf("core audio: ok\n");
  return 0;
}

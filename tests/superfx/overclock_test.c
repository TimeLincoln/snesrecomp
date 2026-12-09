/* [Enhancements] SuperFXOverclock: the GSU earns oc/100 clocks per master clock. 100 changes nothing, a higher
 * value executes proportionally more of the same program, syncing in pieces equals syncing at once (the lazy
 * catch-up), the setting survives reset, is clamped, and is refused in a TAS / tier verification environment.
 * No game ROM required. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/superfx.h"

static int failures;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

enum { kRomSize = 65536, kRamSize = 65536, kIncs = 60000 };

static SuperFx *make(uint8_t *rom, uint8_t *ram, unsigned oc) {
  SuperFx *fx = superfx_create(rom, kRomSize, ram, kRamSize);
  superfx_set_overclock(fx, oc);
  superfx_cpu_write_io(fx, 0x303a, 0x18); superfx_cpu_write_io(fx, 0x301e, 0);
  superfx_cpu_write_io(fx, 0x301f, 0);   /* start at 0 */
  return fx;
}

int main(void) {
  uint8_t *rom = calloc(kRomSize, 1), *ram = calloc(kRamSize, 1), *ram2 = calloc(kRamSize, 1);
  if (!rom || !ram || !ram2) return 2;
  memset(rom, 0xd1, kIncs);   /* inc r1 ... then NOPs (rom is zero = STOP after) */

  CHECK(superfx_clamp_overclock(50) == 100 && superfx_clamp_overclock(100) == 100 &&
        superfx_clamp_overclock(450) == 450 && superfx_clamp_overclock(5000) == 800 && superfx_clamp_overclock(-3) == 100);

  /* 100: identical to a GSU that never heard of overclocking (a fresh create). */
  SuperFx *plain = superfx_create(rom, kRomSize, ram, kRamSize);
  SuperFx *oc100 = make(rom, ram2, 100);
  superfx_cpu_write_io(plain, 0x303a, 0x18); superfx_cpu_write_io(plain, 0x301e, 0); superfx_cpu_write_io(plain, 0x301f, 0);
  for (uint64_t t = 1000; t <= 20000; t += 97) { superfx_sync(plain, t); superfx_sync(oc100, t); }
  CHECK(superfx_reg(plain, 1) == superfx_reg(oc100, 1) && superfx_reg(plain, 1) > 1000);
  CHECK(plain->clock_credit == oc100->clock_credit && plain->instruction_count == oc100->instruction_count);
  SuperFx *one = make(rom, ram, 100);
  superfx_sync(one, 20000);
  uint16_t base = superfx_reg(one, 1);
  superfx_destroy(one);

  /* 200 / 300 / 400 / 800: proportionally more of the same program in the same master-clock span. */
  static const unsigned pct[] = {200, 300, 400, 800};
  for (unsigned i = 0; i < 4; ++i) {
    SuperFx *a = make(rom, ram, pct[i]);
    superfx_sync(a, 20000);
    unsigned got = superfx_reg(a, 1);
    double ratio = (double)got / base;
    printf("overclock %u%%: %u increments in the span (x%.3f)\n", pct[i], got, ratio);
    CHECK(ratio > pct[i] / 100.0 * 0.97 && ratio < pct[i] / 100.0 * 1.06);
    /* The same span in many small syncs (a fractional percentage carry included) is the same state as one sync. */
    SuperFx *b = make(rom, ram2, pct[i]);
    for (uint64_t t = 1; t <= 20000; t += 7) superfx_sync(b, t);
    superfx_sync(b, 20000);
    CHECK(superfx_reg(b, 1) == superfx_reg(a, 1) && b->clock_credit == a->clock_credit &&
          b->instruction_count == a->instruction_count);
    superfx_destroy(a); superfx_destroy(b);
  }
  /* A non-multiple of 100 carries its remainder: 150% over 3 master clocks earns 4 whole clocks plus 50/100. */
  {
    SuperFx *a = make(rom, ram, 150), *b = make(rom, ram2, 150);
    superfx_sync(a, 20000);
    for (uint64_t t = 1; t <= 20000; t += 3) superfx_sync(b, t);
    superfx_sync(b, 20000);
    CHECK(superfx_reg(a, 1) == superfx_reg(b, 1) && a->clock_credit == b->clock_credit);
    superfx_destroy(a); superfx_destroy(b);
  }

  /* The setting survives reset and is a creation default. */
  superfx_set_default_overclock(300);
  SuperFx *d = superfx_create(rom, kRomSize, ram, kRamSize);
  CHECK(d->oc_pct == 300);
  superfx_reset(d);
  CHECK(d->oc_pct == 300);
  superfx_set_default_overclock(100);
  superfx_destroy(d);

  /* TAS / tier verification environments refuse it (and 100 is always fine). */
  bool refused = false;
  unsetenv("SNESRECOMP_INPUT_CLOCK"); unsetenv("SNESRECOMP_STATE_SAVE"); unsetenv("SNESRECOMP_RAM_SAVE");
  unsetenv("SNESRECOMP_TIER2"); unsetenv("SNESRECOMP_TIER2_CAPTURE");
  unsetenv("SNESRECOMP_TIER2_MANIFEST"); unsetenv("SNESRECOMP_TIER2_JOURNAL");
  CHECK(superfx_overclock_for_run(250, &refused) == 250 && !refused);
  static const char *const kEnv[] = {"SNESRECOMP_INPUT_CLOCK", "SNESRECOMP_STATE_SAVE", "SNESRECOMP_RAM_SAVE",
                                     "SNESRECOMP_TIER2", "SNESRECOMP_TIER2_CAPTURE", "SNESRECOMP_TIER2_MANIFEST",
                                     "SNESRECOMP_TIER2_JOURNAL"};
  for (unsigned i = 0; i < sizeof(kEnv) / sizeof(kEnv[0]); ++i) {
    setenv(kEnv[i], "joypad", 1);
    refused = false;
    CHECK(superfx_overclock_for_run(250, &refused) == 100 && refused);
    refused = true;
    CHECK(superfx_overclock_for_run(100, &refused) == 100 && !refused);
    unsetenv(kEnv[i]);
  }

  /* The explicit measurement opt-in lifts the refusal (never set by the TAS / tier tools). */
  setenv("SNESRECOMP_INPUT_CLOCK", "joypad", 1); setenv("SNESRECOMP_OVERCLOCK_MEASURE", "1", 1);
  refused = true;
  CHECK(superfx_overclock_for_run(250, &refused) == 250 && !refused);
  unsetenv("SNESRECOMP_OVERCLOCK_MEASURE");
  CHECK(superfx_overclock_for_run(250, &refused) == 100 && refused);
  unsetenv("SNESRECOMP_INPUT_CLOCK");

  superfx_destroy(plain); superfx_destroy(oc100);
  free(rom); free(ram); free(ram2);
  if (failures) return 1;
  puts("superfx overclock: all checks passed");
  return 0;
}

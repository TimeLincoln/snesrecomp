/* SNESRECOMP_TIMING_REF: the accessor defaults to bsnes, and the Cx4 program
 * page load costs 256 word reads (bsnes) or 512 byte reads (fpga). */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "snes/cx4.h"
#include "snes/timing_ref.h"

#ifdef _WIN32
static void set_env(const char *k, const char *v) { _putenv_s(k, v ? v : ""); }
#else
static void set_env(const char *k, const char *v) {
  if (v) setenv(k, v, 1); else unsetenv(k);
}
#endif

/* Master clocks from the $7F4F start to the halt, polling every clock. */
static uint32_t run_clocks(uint8_t ws) {
  uint8_t rom[32768] = {0};
  /* LD A,3; SHL A,8; ST RAM,A; LD A,0; WRRAM byte0,A; HALT. */
  const uint16_t prog[] = {0x6403, 0xdc08, 0xe00c, 0x6400, 0xe800, 0xfc00};
  for (unsigned i = 0; i < 6; i++) {
    rom[i * 2] = (uint8_t)prog[i]; rom[i * 2 + 1] = (uint8_t)(prog[i] >> 8);
  }
  Cx4 *c = cx4_create(rom, sizeof rom, NULL, 0);
  assert(c);
  cx4_sync(c, 1000);
  cx4_write(c, 0x7f50, ws);
  cx4_write(c, 0x7f49, 0); cx4_write(c, 0x7f4a, 0x80); cx4_write(c, 0x7f4b, 0);
  cx4_write(c, 0x7f4f, 0);
  uint64_t t = 1000;
  for (;;) {
    cx4_sync(c, ++t);
    if (!(cx4_read(c, 0x7f5e) & 0x40)) break;
    assert(t < 1000000);
  }
  cx4_destroy(c);
  return (uint32_t)(t - 1000);
}

static void expect(uint32_t got, uint32_t cx4_cycles) {
  const uint32_t want = (uint32_t)(((uint64_t)cx4_cycles * 21477272u + 19999999u) / 20000000u);
  assert(got + 2 >= want && got <= want + 2);
}

/* Clocks the status stays busy after a $7F48 page load (called twice in a
 * row: the second one is a refill of an unchanged page). */
static uint32_t refill_clocks(int second) {
  uint8_t rom[32768] = {0};
  Cx4 *c = cx4_create(rom, sizeof rom, NULL, 0);
  assert(c);
  uint64_t t = 1000;
  cx4_sync(c, t);
  cx4_write(c, 0x7f49, 0); cx4_write(c, 0x7f4a, 0x80); cx4_write(c, 0x7f4b, 0);
  for (int pass = 0; pass < 1 + second; pass++) {
    const uint64_t t0 = t;
    cx4_write(c, 0x7f48, 0);
    uint32_t busy = 0;
    for (int i = 0; i < 20000; i++) {
      cx4_sync(c, ++t);
      if (cx4_read(c, 0x7f5e) & 0x40) busy = (uint32_t)(t - t0);
    }
    if (pass == second) { cx4_destroy(c); return busy; }
  }
  return 0;
}

int main(void) {
  set_env("SNESRECOMP_TIMING_REF", NULL);
  assert(snes_timing_ref() == SNES_TIMING_REF_BSNES);       /* default */
  set_env("SNESRECOMP_TIMING_REF", "");
  assert(snes_timing_ref() == SNES_TIMING_REF_BSNES);
  set_env("SNESRECOMP_TIMING_REF", "nonsense");
  assert(snes_timing_ref() == SNES_TIMING_REF_BSNES);
  set_env("SNESRECOMP_TIMING_REF", "bsnes");
  assert(snes_timing_ref() == SNES_TIMING_REF_BSNES);
  set_env("SNESRECOMP_TIMING_REF", "fpga");
  assert(snes_timing_ref() == SNES_TIMING_REF_FPGA);

  /* Page load + 6 instructions; ROM wait (bits 6:4 of $7F50) of 0, 3 and 7. */
  const uint8_t ws[] = {0x00, 0x33, 0x77};
  const uint32_t waits[] = {0, 3, 7};
  for (unsigned i = 0; i < 3; i++) {
    set_env("SNESRECOMP_TIMING_REF", "bsnes");
    expect(run_clocks(ws[i]), 256 * (1 + waits[i]) + 6);
    set_env("SNESRECOMP_TIMING_REF", "fpga");
    expect(run_clocks(ws[i]), 512 * (1 + waits[i]) + 6);
  }
  set_env("SNESRECOMP_TIMING_REF", NULL);
  expect(run_clocks(0x33), 256 * 4 + 6);                     /* default = bsnes */

  /* $7F48: bsnes loads once and skips a cached page; the status never shows
   * the load. fpga refills every time and is busy for the whole span. */
  assert(refill_clocks(0) == 0 && refill_clocks(1) == 0);
  set_env("SNESRECOMP_TIMING_REF", "fpga");
  expect(refill_clocks(0), 512 * 4);
  expect(refill_clocks(1), 512 * 4);
  puts("cx4_timing_ref_test: PASS");
  return 0;
}

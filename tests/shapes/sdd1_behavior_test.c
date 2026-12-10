/* S-DD1 behavior variants as include files (spec 6.2i): sdd1_behavior_bsnes.inc (base) and sdd1_behavior_mesence.inc (overrides only), the register core (sdd1_regs.inc)
 * compiled once per variant, the active one chosen at sdd1_create by the ops table from the behavior axis. The test includes sdd1.c to reach both variants in one process.
 *  1. selection (SNESRECOMP_EXEC_MODEL, the combined switch, fpga -> bsnes, unknown -> bsnes);
 *  2. $4804-$4807: bsnes keeps value & 0x8f; mesence stores and reads the whole byte (MesenCE Sdd1.cpp:58-65, 75-84) while the mapping (bits 0-3 and 7) is the same;
 *  3. $4802/$4803: bsnes reads 0; mesence reads through to the S-CPU register handler (Sdd1.cpp:67), which returns the open bus (InternalRegisters.cpp:288-290);
 *  4. $4800/$4801 and the rest are the same in both. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../runner/src/snes/sdd1.c"

static int fails, checks;
#define EXPECT(c, what) do { checks++; if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", what, __LINE__); fails++; } } while (0)
static uint8_t rom[0x400000];
static Sdd1 *make(const char *b) {
  if (b) setenv("SNESRECOMP_EXEC_MODEL", b, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  Sdd1 *s = sdd1_create(rom, sizeof rom, NULL, 0);
  sdd1_reset(s);
  return s;
}
int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF");
  { Sdd1 *s = make(NULL); EXPECT(s->ops == &s_sdd1_ops_bsnes, "default bsnes"); sdd1_destroy(s); }
  { Sdd1 *s = make("mesence"); EXPECT(s->ops == &s_sdd1_ops_mesence, "mesence"); sdd1_destroy(s); }
  { Sdd1 *s = make("fpga"); EXPECT(s->ops == &s_sdd1_ops_bsnes, "fpga -> bsnes"); sdd1_destroy(s); }
  { Sdd1 *s = make("nope"); EXPECT(s->ops == &s_sdd1_ops_bsnes, "unknown -> bsnes"); sdd1_destroy(s); }
  setenv("SNESRECOMP_TIMING_REF", "mesence", 1);
  { Sdd1 *s = make(NULL); EXPECT(s->ops == &s_sdd1_ops_mesence, "combined switch"); sdd1_destroy(s); }
  { Sdd1 *s = make("bsnes"); EXPECT(s->ops == &s_sdd1_ops_bsnes, "axis switch overrides"); sdd1_destroy(s); }
  unsetenv("SNESRECOMP_TIMING_REF");

  for (unsigned v = 0; v < 2; v++) {
    Sdd1 *s = make(v ? "mesence" : "bsnes");
    for (unsigned r = 4; r < 8; r++)
      for (unsigned val = 0; val < 256; val += 5) {
        sdd1_write(s, (uint16_t)(0x4800 + r), (uint8_t)val);
        const uint8_t got = sdd1_read_open(s, (uint16_t)(0x4800 + r), 0x77);
        EXPECT(got == (v ? val : (val & 0x8fu)), v ? "mesence: $4804-7 whole byte" : "bsnes: $4804-7 masked 0x8f");
        /* the mapping uses bits 0-3 (page) and 7 only: the same under both */
        EXPECT(sdd1_mmc_linear(s, (uint32_t)(r - 4) << 20) == (uint32_t)(val & 0x0f) << 20, "page = bits 0-3 in both");
      }
    for (unsigned r = 2; r < 4; r++) {
      sdd1_write(s, (uint16_t)(0x4800 + r), 0x5a);
      EXPECT(sdd1_read_open(s, (uint16_t)(0x4800 + r), 0x77) == (v ? 0x77 : 0x00), v ? "mesence: $4802/3 read through (open bus)" : "bsnes: $4802/3 read 0");
    }
    sdd1_write(s, 0x4800, 0xa5); sdd1_write(s, 0x4801, 0x0f);
    EXPECT(sdd1_read_open(s, 0x4800, 0x11) == 0xa5 && sdd1_read_open(s, 0x4801, 0x11) == 0x0f && sdd1_read(s, 0x4800) == 0xa5, "$4800/$4801 equal in both");
    sdd1_destroy(s);
  }
  if (fails) { fprintf(stderr, "sdd1_behavior_test: %d of %d failed\n", fails, checks); return 1; }
  printf("sdd1_behavior_test: PASS (%d checks)\n", checks);
  return 0;
}

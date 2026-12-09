/* The mesence model's S-CPU bus rows against an independent evaluation of MesenCE's master-clock table
 * (SnesMemoryManager.cpp:88-127 GenerateMasterClockTable, :413-416 GetCpuSpeed, :423-449 speeds 6/8/12), for every bank and page, MEMSEL off and on;
 * internal cycles 6 (SnesCpu.cpp:88-96 Idle: SetCpuSpeed(6)); and the FX3 cartridge's regions (Gsu.cpp:56-65, 95-100; facts/fx3-mesence.md section 4).
 * Differences from the bsnes rows are listed by the test as the empty set (cpu-memory.cpp:9-37 decodes the same map). */
#include <stdio.h>
#include <string.h>
#include "snes/shape_model.h"

static int fails;
#define expect(c, ...) do { if (!(c)) { if (fails++ < 20) { fprintf(stderr, "FAIL: "); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } } while (0)

/* GenerateMasterClockTable, written out again from the cited lines (SnesMemoryManager.cpp:90-125) */
static unsigned char mc_table[0x800];
static void gen(void) {
  for (int i = 0; i < 0x800; i++) {
    const unsigned bank = (i & 0x300) >> 8;
    if (bank == 1) mc_table[i] = 8;                                  /* :92-95 banks $40-$7F */
    else if (bank == 3) mc_table[i] = (i >= 0x400) ? 6 : 8;           /* :96-99 banks $C0-$FF, fast by register */
    else {
      const unsigned page = i & 0xff;
      if (page <= 0x1f) mc_table[i] = 8;                              /* :102-104 */
      else if (page <= 0x3f) mc_table[i] = 6;                         /* :105-107 */
      else if (page == 0x40 || page == 0x41) mc_table[i] = 12;        /* :108-110 */
      else if (page <= 0x5f) mc_table[i] = 6;                         /* :111-113 */
      else if (page <= 0x7f) mc_table[i] = 8;                         /* :114-116 */
      else if (bank == 0) mc_table[i] = 8;                            /* :117-119 */
      else mc_table[i] = (i >= 0x400) ? 6 : 8;                        /* :120-124 */
    }
  }
}
static unsigned mc_speed(uint32_t addr, int fast) { return mc_table[((unsigned)fast << 10) | ((addr & 0xC00000u) >> 14) | ((addr & 0xFF00u) >> 8)]; }   /* :415 */

int main(void) {
  gen();
  ShapeModel *me = shape_model_find("mesence"), *b = shape_model_find("bsnes");
  expect(me && b, "models");
  if (!me || !b) return 1;
  unsigned diff_bsnes = 0;
  for (unsigned bank = 0; bank < 256; bank++)
    for (unsigned page = 0; page < 256; page++)
      for (unsigned lo = 0; lo < 256; lo += 255)
        for (int fast = 0; fast < 2; fast++) {
          const uint32_t a = (bank << 16) | (page << 8) | lo;
          const unsigned want = mc_speed(a, fast), got = shape_bus_clocks(me, a, fast);
          expect(got == want, "bank %02x page %02x fast %d: table %u, model %u", bank, page, fast, want, got);
          if (shape_bus_clocks(b, a, fast) != want) diff_bsnes++;
        }
  expect(me->internal_clocks == 6, "internal cycles are 6 clocks (Idle: SetCpuSpeed(6))");
  expect(diff_bsnes == 0, "no difference from the bsnes rows (bsnes cpu-memory.cpp:9-37 is the same map): %u", diff_bsnes);
  /* the FX3 cartridge: S-CPU $00-$3F/$80-$BF upper halves ROM, $40-$6F and $C0-$FF 64 KiB ROM banks, $70-$71 FX RAM (Gsu.cpp:56-65, 95-100):
   * the S-CPU speed of each follows the bank class above: $40-$7F always 8, $C0-$FF 8 or 6 with MEMSEL, upper halves 8 or (banks $80+) 6 */
  for (unsigned bank = 0x40; bank <= 0x71; bank++) expect(shape_bus_clocks(me, bank << 16 | 0x1234, 0) == 8 && shape_bus_clocks(me, bank << 16 | 0x1234, 1) == 8, "FX3 bank %02x is slow", bank);
  for (unsigned bank = 0xc0; bank <= 0xef; bank++) expect(shape_bus_clocks(me, bank << 16 | 0x1234, 0) == 8 && shape_bus_clocks(me, bank << 16 | 0x1234, 1) == 6, "FX3 bank %02x: 8, fast ROM 6", bank);
  expect(shape_bus_clocks(me, 0x001234 | 0x8000, 1) == 8 && shape_bus_clocks(me, 0x808000, 1) == 6 && shape_bus_clocks(me, 0x808000, 0) == 8, "FX3 upper halves");
  expect(shape_bus_clocks(me, 0x007000, 0) == 8 && shape_bus_clocks(me, 0x807000, 1) == 8, "FX3 registers $7000-$7FFF of banks $00-$3F/$80-$BF: 8 (the $6000-$7FFF region)");
  if (fails) return 1;
  puts("mesence_bus_test: PASS");
  return 0;
}

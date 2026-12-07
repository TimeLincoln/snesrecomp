/* The SA-1's side of the filled log (J7, designs/architecture.md rule 1a): a general DMA's set-up, per-channel and per-byte
 * slots, the refresh inside it and its tail are stretches of the S-CPU's ownership timeline, so the SA-1's two questions,
 * "is the memory free at t?" (cpu_busy_until / cpu_holds) and "when is it next free after t?" (free_cycle), get answers from
 * the logged stretches. The same log with the set-up and tail left out (a hole) answers from the S-CPU's last address
 * instead, which is the difference J7 makes. Built against sa1.c itself; run once per SNESRECOMP_SA1_TIMING mode. */
#define _POSIX_C_SOURCE 200112L /* setenv */
#include "../../runner/src/snes/sa1.c"

#include <stdio.h>

uint32_t snes_saveload_get_version(void) { return 15; }

static int fails;
static void check(int condition, const char *what) {
  if (!condition) { fprintf(stderr, "FAIL: %s\n", what); fails++; }
}

enum { ROM_SIZE = 0x10000, BWRAM_SIZE = 0x2000 };
static uint8_t rom[ROM_SIZE], bwram_a[BWRAM_SIZE], bwram_b[BWRAM_SIZE];

static Sa1 *boot(uint8_t *bwram, uint32_t cpu_bus_address) {
  memset(bwram, 0, BWRAM_SIZE);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, 0x00);
  sa1_cpu_write(chip, 0, 0x2204, 0x80);
  sa1_cpu_write(chip, 0, 0x2200, 0);
  sa1_set_cpu_bus_address(chip, cpu_bus_address);
  return chip;
}

static void note(Sa1 *c, uint64_t start, uint32_t length, uint32_t address, Sa1CpuCycleKind kind) {
  sa1_note_cpu_cycle(c, start, length, address, kind);
}

/* The S-CPU's 6-clock ROM cycles until 1002, then a general DMA from ROM ($c00000) the way snes.c logs it:
 * a 14-clock set-up (hold, address $002100: no shared memory), seven 8-clock slots on ROM with a refresh (40 clocks, ROM
 * address) between the third and the fourth, a 10-clock tail (hold), then the S-CPU's cycles again.
 * With `filled` false the set-up, refresh and tail are left out of the log (the slots stay where they are). */
enum { DMA_AT = 1002, SETUP = 14, TAIL = 10 };
static uint64_t g_slot0, g_refresh_at, g_tail_start, g_tail_end;
static Sa1 *scene(uint8_t *bwram, bool filled) {
  Sa1 *c = boot(bwram, 0x808000);
  for (uint64_t at = 0; at < DMA_AT; at += 6) note(c, at, 6, 0x808000, SA1_CPU_CYCLE_BUS);
  uint64_t t = DMA_AT;
  if (filled) note(c, t, SETUP, 0x002100, SA1_CPU_CYCLE_DMA);
  t += SETUP;
  g_slot0 = t;
  for (unsigned i = 0; i < 7; i++) {
    if (i == 3) {
      g_refresh_at = t;
      if (filled) note(c, t, 40, 0xc00000, SA1_CPU_CYCLE_REFRESH);
      t += 40;
    }
    note(c, t, 8, 0xc00000, SA1_CPU_CYCLE_DMA);
    t += 8;
  }
  g_tail_start = t;
  if (filled) note(c, t, TAIL, 0x002100, SA1_CPU_CYCLE_DMA);
  t += TAIL;
  g_tail_end = t;
  for (int k = 0; k < 20; k++, t += 6) note(c, t, 6, 0x808000, SA1_CPU_CYCLE_BUS);
  return c;
}

static unsigned holes_in(Sa1 *sa1) {
  unsigned holes = 0;
  for (uint32_t i = sa1->cpu_ring_first + 1; i < sa1->cpu_ring_count; i++)
    if (RING(i)->start > RING(i - 1)->end) holes++;
  return holes;
}

/* The S-CPU's predicted next fetch lies before the entries of a DMA that follows it; the instruction after the DMA repeats the
 * fetch at the same place and the repeat is the prediction becoming real, however many entries the DMA made (set-up, runs split
 * by refreshes, tail): no second entry at that clock. */
static void test_prediction_survives_a_long_dma(void) {
  Sa1 *c = boot(bwram_a, 0x808000);
  for (uint64_t at = 0; at < 1002; at += 6) note(c, at, 6, 0x808000, SA1_CPU_CYCLE_BUS);
  note(c, 1002, 8, 0x808008, SA1_CPU_CYCLE_NEXT);
  uint64_t t = 1010;
  note(c, t, 14, 0x002100, SA1_CPU_CYCLE_DMA); t += 14;
  for (unsigned r = 0; r < 4; r++) {   /* four runs of ROM slots, a refresh between each: ten entries after the prediction */
    for (unsigned i = 0; i < 6; i++, t += 8) note(c, t, 8, 0xc00000, SA1_CPU_CYCLE_DMA);
    note(c, t, 40, 0xc00000, SA1_CPU_CYCLE_REFRESH); t += 40;
  }
  note(c, t, 10, 0x002100, SA1_CPU_CYCLE_DMA);
  const uint32_t before = c->cpu_ring_count;
  note(c, 1002, 8, 0x808008, SA1_CPU_CYCLE_BUS);   /* the fetch the prediction named */
  check(c->cpu_ring_count == before, "the repeat of a predicted fetch is not a second entry, after a DMA of many entries");
  unsigned at1002 = 0;
  Sa1 *sa1 = c;   /* for RING */
  for (uint32_t i = c->cpu_ring_first; i < c->cpu_ring_count; i++) if (RING(i)->start == 1002) at1002++;
  check(at1002 == 1, "one entry at the fetch's clock");
  sa1_destroy(c);
}

/* One refresh point is one refresh: a DMA's tail logs the one it crosses, the next instruction's first cycle logs the one
 * it passes; the second, over the first, is not an entry. A refresh 1364 clocks later is. */
static void test_one_refresh_point_one_entry(void) {
  Sa1 *c = boot(bwram_b, 0x808000);
  for (uint64_t at = 0; at < 3000; at += 6) note(c, at, 6, 0x808000, SA1_CPU_CYCLE_BUS);
  note(c, 3000, 40, 0x808000, SA1_CPU_CYCLE_REFRESH);
  uint32_t n = c->cpu_ring_count;
  note(c, 3004, 40, 0x808000, SA1_CPU_CYCLE_REFRESH);
  check(c->cpu_ring_count == n, "a refresh over a refresh already logged is not logged again");
  note(c, 3040, 6, 0x808000, SA1_CPU_CYCLE_BUS);
  note(c, 4364, 40, 0x808000, SA1_CPU_CYCLE_REFRESH);
  check(c->cpu_ring_count == n + 2, "the next refresh point, a line later, is an entry");
  sa1_destroy(c);
}

int main(void) {
  test_prediction_survives_a_long_dma();
  test_one_refresh_point_one_entry();
  Sa1 *f = scene(bwram_a, true), *h = scene(bwram_b, false);
  const uint64_t setup0 = DMA_AT, slot0 = g_slot0, REFRESH_AT = g_refresh_at;
  /* free at t? */
  check(!cpu_holds(f, SA1_MEM_ROM, setup0, setup0 + SETUP), "filled: ROM is free through the DMA set-up");
  check(cpu_holds(h, SA1_MEM_ROM, setup0, setup0 + SETUP), "hole: the S-CPU's last address stands over the missing set-up");
  check(!cpu_holds(f, SA1_MEM_ROM, slot0, slot0 + 4) && cpu_holds(f, SA1_MEM_ROM, slot0 + 4, slot0 + 8),
        "a DMA slot on ROM: the SA-1 has its first 4 clocks, the DMA the last 4");
  check(cpu_busy_until(f, SA1_MEM_ROM, slot0 + 4, slot0 + 8) == slot0 + 8, "busy until the slot's end");
  check(cpu_holds(f, SA1_MEM_ROM, REFRESH_AT + 4, REFRESH_AT + 8) && !cpu_holds(f, SA1_MEM_ROM, REFRESH_AT, REFRESH_AT + 4) &&
        !cpu_holds(f, SA1_MEM_IRAM, REFRESH_AT, REFRESH_AT + 40), "the refresh: ROM as five 8-clock cycles, I-RAM free");
  check(!cpu_holds(f, SA1_MEM_ROM, g_tail_start, g_tail_end), "filled: ROM is free through the tail");
  check(cpu_holds(f, SA1_MEM_ROM, g_tail_end + 4, g_tail_end + 6), "the S-CPU's cycles after the tail hold ROM again");
  /* next free after t? : the grid of SA-1 cycles (2 clocks) against the brute-force window scan */
  for (uint64_t at = 990; at < g_tail_end + 20; at += 2) {
    uint64_t want = at;
    while (cpu_holds(f, SA1_MEM_ROM, want, want + SA1_MASTER_CLOCKS_PER_CPU_CYCLE)) want += SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
    if (free_cycle(f, SA1_MEM_ROM, at) != want) { check(0, "free_cycle = first free SA-1 cycle on the grid"); break; }
  }
  check(free_cycle(f, SA1_MEM_ROM, slot0 + 4) == slot0 + 8, "next free after a held slot half: the slot's end");
  check(free_cycle(f, SA1_MEM_ROM, setup0) == setup0, "next free inside the set-up: now");
  /* the log has no hole: every entry starts where the one before it ends */
  check(holes_in(f) == 0, "filled log: no hole");
  check(holes_in(h) >= 3, "the unfilled log has them (set-up, refresh, tail)");
  sa1_destroy(f); sa1_destroy(h);
  if (fails) return 1;
  puts("SA-1 filled log: PASS free-at and next-free across DMA set-up, slots, refresh and tail");
  return 0;
}

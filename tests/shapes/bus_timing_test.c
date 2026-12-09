/* The bus timing tables (runner/src/snes/shapes/bus_timing.c) against every old-core copy of the rule, per timing reference:
 *   S-CPU: cpu_state.c cpu_region_speed (MEMSEL from g_memsel), aot_cycle_shapes.c aot_region_speed_for, snes_cycles.h snes_region_speed,
 *          over every 256-byte page of the 24-bit space (every rule boundary is page aligned), MEMSEL 0 and 1; and, with "dump", the same
 *          values as text for the Python copy (recompiler/snes_cycles.py region_speed), compared by run_shapes_tests.sh.
 *   SA-1:  sa1.c's address classes (sa1_rom_address, sa1_bwram_address, sa1_iram_address, cpu_memory) over every page, and the conflict-free
 *          access cost of access_cycles_at in the three SA-1 timing modes; the S-CPU-cycle hold windows against sa1.c's own window rule
 *          (the cycle_busy_end comment) by probing the free-cycle search with log entries of each kind. */
#define main sa1_dma_main
#include "../sa1/sa1_dma_test.c"
#undef main
#include "snes/shapes/device_shapes.h"
#include "snes/shapes/bus_timing.h"
#include "snes/aot_cycle_shapes.h"
#include "snes/snes_cycles.h"
#include <inttypes.h>
#include <stdint.h>

int g_tier2_capture_active;
void tier2_capture_cpu_instruction(uint8_t processor, uint32_t pc, uint8_t mx, uint8_t emulation, unsigned guest_cycles) { (void)processor; (void)pc; (void)mx; (void)emulation; (void)guest_cycles; }

#define PIN_SCPU_BUS_HASH 0x282ee98b14e96b90ull
#define PIN_SA1_BUS_HASH 0x130036b87ebcf1acull

static int fails;
static void expect(int ok, const char *what) { if (!ok) { fails++; fprintf(stderr, "FAIL: %s\n", what); } }

/* cpu_state.c cpu_region_speed itself: run_shapes_tests.sh cuts the function out of the file (the rest of cpu_state.c needs the whole runner) */
uint8_t g_memsel;
#include "cpu_region_speed.inc"

static void test_scpu(ShapeRef ref) {
  const ScpuBusTiming *t = scpu_bus_timing(ref);
  expect(t->internal_clocks == 6 && t->memsel_default == 0, "internal cycle 6, MEMSEL 0 after reset");
  for (int ms = 0; ms < 2; ms++) {
    g_memsel = (uint8_t)ms;
    for (uint32_t a = 0; a < 0x1000000u; a += 0x100u) {
      const unsigned want = bus_scpu_clocks(t, a, ms);
      const uint32_t old = cpu_region_speed(a);
      if (want != old) { fprintf(stderr, "%06x memsel %d: cpu_region_speed %u table %u\n", a, ms, old, want); expect(0, "cpu_region_speed = table"); return; }
      if (aot_region_speed_for(a, ms) != want) { fprintf(stderr, "%06x memsel %d: aot %u table %u\n", a, ms, aot_region_speed_for(a, ms), want); expect(0, "aot_region_speed_for = table"); return; }
      if ((unsigned)snes_region_speed(a, ms) != want) { fprintf(stderr, "%06x memsel %d: snes_cycles.h %d table %u\n", a, ms, snes_region_speed(a, ms), want); expect(0, "snes_region_speed = table"); return; }
    }
  }
  /* every address inside a page behaves as its page (the rules' boundaries are page aligned) */
  for (uint32_t a = 0; a < 0x1000000u; a += 0x101u)
    for (int ms = 0; ms < 2; ms++) { g_memsel = (uint8_t)ms; if (bus_scpu_clocks(t, a, ms) != cpu_region_speed(a)) { expect(0, "off-page address"); return; } }
}

static void dump(void) {
  const ScpuBusTiming *t = scpu_bus_timing(SHAPE_REF_BSNES);
  for (int ms = 0; ms < 2; ms++) for (uint32_t a = 0; a < 0x1000000u; a += 0x100u) printf("%d %06x %u\n", ms, a, bus_scpu_clocks(t, a, ms));
}

static void test_sa1_classes(ShapeRef ref) {
  const Sa1BusTiming *t = sa1_bus_timing(ref);
  for (uint32_t a = 0; a < 0x1000000u; a += 0x100u) {
    for (uint32_t off = 0; off < 0x100u; off += 0x7f) {
      const uint32_t x = a + off;
      unsigned want_sa1 = sa1_rom_address(x) ? SA1_MEM_ROM : sa1_bwram_address(x) ? SA1_MEM_BWRAM : sa1_iram_address(x) ? SA1_MEM_IRAM : SA1_MEM_OTHER;
      if (bus_sa1_memory(t, x) != want_sa1) { fprintf(stderr, "%06x: sa1 class old %u table %u\n", x, want_sa1, bus_sa1_memory(t, x)); expect(0, "SA-1 address class"); return; }
      if (bus_sa1_cpu_memory(t, x) != (unsigned)cpu_memory(x)) { fprintf(stderr, "%06x: cpu class old %d table %u\n", x, cpu_memory(x), bus_sa1_cpu_memory(t, x)); expect(0, "S-CPU-side address class"); return; }
    }
  }
}

static void test_sa1_access(ShapeRef ref) {
  const Sa1BusTiming *t = sa1_bus_timing(ref);
  static uint8_t bw[BWRAM_SIZE];
  const int accurate = sa1_timing() == SA1_TIMING_ACCURATE;
  static const uint32_t probe[] = { 0x008000u, 0x00ffffu, 0xc01234u, 0x006000u, 0x400000u, 0x600000u, 0x000000u, 0x0007ffu, 0x003000u, 0x0037ffu, 0x002200u, 0x7e0000u };
  for (unsigned i = 0; i < sizeof probe / sizeof *probe; i++) {
    Sa1 *chip = boot(bw, NULL, 0);
    sa1_sync(chip, 100);
    const unsigned mem = bus_sa1_memory(t, probe[i]);
    const unsigned got = access_cycles_at(chip, probe[i], 1000, false), want = bus_sa1_clocks(t, mem, accurate, 0, 0);
    if (got != want) fprintf(stderr, "%06x (%u): sa1.c %u table %u\n", probe[i], mem, got, want);
    expect(got == want, "conflict-free access cycles = table");
  }
  /* a program fetch: the word not held costs the word read, a held one 1 */
  if (accurate) {
    Sa1 *chip = boot(bw, NULL, 0);
    sa1_sync(chip, 100);
    const unsigned miss = access_cycles_at(chip, 0x008000u, 1000, true);
    expect(miss == bus_sa1_clocks(t, BUS_MEM_ROM, 1, 1, 1) || miss == bus_sa1_clocks(t, BUS_MEM_ROM, 1, 1, 0), "first fetch costs a table value");
    fprintf(stderr, "first fetch of a ROM word: %u SA-1 clocks (table: miss %u, hit %u)\n", miss, bus_sa1_clocks(t, BUS_MEM_ROM, 1, 1, 1), bus_sa1_clocks(t, BUS_MEM_ROM, 1, 1, 0));
  }
}

/* The hold windows: an S-CPU log entry against the free-cycle search of sa1.c (free_cycle: the first SA-1 cycle at or after `from` that the
 * memory is free in), over every phase. */
static void test_sa1_windows(ShapeRef ref) {
  const Sa1BusTiming *t = sa1_bus_timing(ref);
  static uint8_t bw[BWRAM_SIZE];
  static const struct { unsigned len; } lens[] = { {6}, {8}, {12}, {4}, {2} };
  for (unsigned mem = SA1_MEM_ROM; mem <= SA1_MEM_IRAM; mem++)
    for (unsigned li = 0; li < sizeof lens / sizeof *lens; li++) {
      const unsigned len = lens[li].len;
      const uint32_t addr = mem == SA1_MEM_ROM ? 0x008000u : mem == SA1_MEM_BWRAM ? 0x006000u : 0x003000u;
      Sa1 *chip = boot(bw, NULL, 0);
      sa1_sync(chip, 100);
      sa1_note_cpu_cycle(chip, 1000, len, addr, SA1_CPU_CYCLE_BUS);
      /* every SA-1 cycle window [at, at+2) inside the logged span: busy in sa1.c exactly when the table holds. (Past the span sa1.c goes on with
       * cycles like the latest, cpu_holds_unlogged: behavior, not table data.) */
      for (uint64_t at = 990; at + 2 <= 1000 + len; at += 2) {
        const bool old = cpu_busy_until(chip, (int)mem, at, at + 2) != 0;
        const bool tab = bus_sa1_entry_holds(t, BUS_ENTRY_CYCLE, mem, 1000, 1000 + len, at, at + 2) != 0;
        if (old != tab) fprintf(stderr, "mem %u len %u window %llu: sa1.c %d table %d\n", mem, len, (unsigned long long)at, old, tab);
        expect(old == tab, "S-CPU cycle hold window = table");
      }
    }
}

/* DMA/HDMA slot runs and DRAM refresh: the second half of each 8-clock slot is held; refresh leaves I-RAM free. */
static void test_sa1_slots(ShapeRef ref) {
  const Sa1BusTiming *t = sa1_bus_timing(ref);
  static uint8_t bw[BWRAM_SIZE];
  static const struct { unsigned kind, len, ek; } ent[] = { { SA1_CPU_CYCLE_DMA, 24, BUS_ENTRY_DMA }, { SA1_CPU_CYCLE_REFRESH, 40, BUS_ENTRY_REFRESH } };
  for (unsigned e = 0; e < 2; e++)
    for (unsigned mem = SA1_MEM_ROM; mem <= SA1_MEM_IRAM; mem++) {
      const uint32_t addr = mem == SA1_MEM_ROM ? 0x008000u : mem == SA1_MEM_BWRAM ? 0x006000u : 0x003000u;
      Sa1 *chip = boot(bw, NULL, 0);
      sa1_sync(chip, 100);
      sa1_note_cpu_cycle(chip, 1000, ent[e].len, addr, ent[e].kind);
      for (uint64_t at = 990; at + 2 <= 1000 + ent[e].len; at += 2) {
        const bool old = cpu_busy_until(chip, (int)mem, at, at + 2) != 0;
        const bool tab = bus_sa1_entry_holds(t, ent[e].ek, mem, 1000, 1000 + ent[e].len, at, at + 2) != 0;
        if (old != tab) fprintf(stderr, "kind %u mem %u window %llu: sa1.c %d table %d\n", ent[e].kind, mem, (unsigned long long)at, old, tab);
        expect(old == tab, "DMA slot / refresh hold window = table");
      }
    }
}

int main(int argc, char **argv) {
  if (argc > 1 && !strcmp(argv[1], "dump")) { dump(); return 0; }
  const ShapeRef ref = getenv("SNESRECOMP_TIMING_REF") && !strcmp(getenv("SNESRECOMP_TIMING_REF"), "fpga") ? SHAPE_REF_FPGA : SHAPE_REF_BSNES;
  test_scpu(ref);
  test_sa1_classes(ref);
  test_sa1_access(ref);
  test_sa1_windows(ref);
  test_sa1_slots(ref);
  device_shape_registry_clear();
  expect(scpu_bus_timing_register() == 0 && sa1_bus_timing_register() == 0, "register bus tables");
  const QmShapeTable *a = device_shape_find("scpu", ref, QM_SHAPE_BUS), *b = device_shape_find("sa1", ref, QM_SHAPE_BUS);
  expect(a && b && a->hash == scpu_bus_timing_hash(ref) && b->hash == sa1_bus_timing_hash(ref), "descriptors per device and reference");
  fprintf(stderr, "bus hashes scpu %016" PRIx64 " sa1 %016" PRIx64 "\n", scpu_bus_timing_hash(ref), sa1_bus_timing_hash(ref));
  expect(scpu_bus_timing_hash(SHAPE_REF_BSNES) == PIN_SCPU_BUS_HASH && sa1_bus_timing_hash(SHAPE_REF_BSNES) == PIN_SA1_BUS_HASH, "the bus table hashes are pinned");
  if (fails) return 1;
  printf("bus_timing_test (%s, sa1 %s): PASS\n", shape_ref_name(ref), sa1_timing() == SA1_TIMING_ACCURATE ? "accurate" : sa1_timing() == SA1_TIMING_HYBRID ? "hybrid" : "fast");
  return 0;
}

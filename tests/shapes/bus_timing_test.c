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
#define PIN_SA1_BUS_HASH 0x8873ef8dbc9dcf74ull         /* bsnes: the conflict model (test_sa1_bsnes); pass 11: the BW-RAM linear window is $40-$4F (was 0x740612d6d2f62464) */
#define PIN_SA1_BUS_FPGA_HASH 0x617d49766a376689ull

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
      if (ref == SHAPE_REF_BSNES && ((x >> 16) & 0xf0u) == 0x50u) want_sa1 = SA1_MEM_OTHER;   /* the bsnes row's linear window is $40-$4F (sa1/memory.cpp:30): $50-$5F is no BW-RAM (row sa1_bwram_banks) */
      if (bus_sa1_memory(t, x) != want_sa1) { fprintf(stderr, "%06x: sa1 class old %u table %u\n", x, want_sa1, bus_sa1_memory(t, x)); expect(0, "SA-1 address class"); return; }
      if (bus_sa1_cpu_memory(t, x) != (unsigned)cpu_memory(x)) { fprintf(stderr, "%06x: cpu class old %d table %u\n", x, cpu_memory(x), bus_sa1_cpu_memory(t, x)); expect(0, "S-CPU-side address class"); return; }
    }
  }
}

static void test_sa1_access(ShapeRef ref) {
  const Sa1BusTiming *t = sa1_bus_timing(SHAPE_REF_FPGA);   /* the old core's values live in the fpga row (the bsnes row departs: test_sa1_bsnes) */
  (void)ref;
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
  /* a program fetch: the fpga row follows the MiSTer RTL (user decision 2026-12-09): every ROM byte 1 clock, fetched or not, held word or not (GHDL: 4,660
   * fetches, none of 2; facts/sa1-tables-check.md). The old core's word read (sa1.c fetch_cycles: 2 for a word not held) is no longer the reference. */
  if (accurate)
    expect(bus_sa1_clocks(t, BUS_MEM_ROM, 1, 1, 1) == 1 && bus_sa1_clocks(t, BUS_MEM_ROM, 1, 1, 0) == 1 && bus_sa1_clocks(t, BUS_MEM_ROM, 1, 0, 0) == 1 && t->rom_word_clocks_in_a_row == 0,
           "fpga ROM fetch 1 clock (MiSTer RTL)");
}

/* The hold windows: an S-CPU log entry against the free-cycle search of sa1.c (free_cycle: the first SA-1 cycle at or after `from` that the
 * memory is free in), over every phase. */
static void test_sa1_windows(ShapeRef ref) {
  const Sa1BusTiming *t = sa1_bus_timing(SHAPE_REF_FPGA);
  (void)ref;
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
        /* I-RAM: the MiSTer RTL (SA1.vhd; GHDL, facts/sa1-tables-check.md): held from the SYSCLKR edge, 3 clocks in, to the end; a cycle of 4 or fewer
         * clocks whole. The old core's rule (its last 4 clocks) agrees for 6-clock cycles only. ROM / BW-RAM: the old core's rule. */
        const bool old = mem == SA1_MEM_IRAM ? (len <= 4 ? at < 1000u + len && at + 2 > 1000 : at + 2 > 1003 && at < 1000u + len) : cpu_busy_until(chip, (int)mem, at, at + 2) != 0;
        const bool tab = bus_sa1_entry_holds(t, BUS_ENTRY_CYCLE, mem, 1000, 1000 + len, at, at + 2) != 0;
        if (old != tab) fprintf(stderr, "mem %u len %u window %llu: %s %d table %d\n", mem, len, (unsigned long long)at, mem == SA1_MEM_IRAM ? "RTL" : "sa1.c", old, tab);
        expect(old == tab, "S-CPU cycle hold window = table (I-RAM: the RTL)");
        if (mem == SA1_MEM_IRAM && len == 6) expect(old == (cpu_busy_until(chip, (int)mem, at, at + 2) != 0), "6-clock I-RAM cycles: the RTL rule = the old core's");
      }
    }
}

/* DMA/HDMA slot runs and DRAM refresh: the second half of each 8-clock slot is held; refresh leaves I-RAM free. */
static void test_sa1_slots(ShapeRef ref) {
  const Sa1BusTiming *t = sa1_bus_timing(SHAPE_REF_FPGA);
  (void)ref;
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


/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * The bsnes row: the SA-1 / S-CPU bus-conflict model and the SA-1's ROM read cost, from the bsnes SOURCE (sa1/memory.cpp:1-58, rom.cpp:1-7, bwram.cpp:1-6,
 * iram.cpp:1-6, cpu/memory.cpp, cpu/timing.cpp:53-61, cpu/dma.cpp:99-103,152-168, sa1/sa1.cpp:88-91).
 * Model of the two threads: the S-CPU runs synchronized steps (a read: step<speed-4,1> after setting r.mar, then step<4,0>; a write: one step<n,1>; a DMA
 * byte: readA = step<4,1> and step<4,1> with r.mar set before; an INTERNAL cycle (cpu/memory.cpp:1-7 idle(): step<6,0>), refresh and DMA/HDMA overhead steps are
 * step<..,0>: unsynchronized, so the SA-1 catches up over them at the next synchronized step, with the NEXT bus cycle's r.mar) and after each
 * synchronized step resumes the SA-1 when sa1.clock < 0, i.e. when the SA-1's time is behind; each SA-1 step (2 master clocks) resumes the S-CPU when the
 * SA-1's time has reached the S-CPU's. So at an SA-1 conflict test the S-CPU stands at its first synchronized step end later than the SA-1's time, and
 * cpu.r.mar is the address of the last bus cycle that started by then (internal cycles keep it). */
typedef struct { uint64_t start; unsigned len; uint32_t addr; unsigned kind; int sets; } SimCy;   /* kind 0 read, 1 write/internal, 2 DMA byte */
static void sim_syncs(const SimCy *c, unsigned n, uint64_t *at, uint32_t *mar, unsigned *ns, uint32_t initial) {
  uint32_t m = initial; unsigned k = 0;
  for (unsigned j = 0; j < n; j++) {
    if (c[j].sets) m = c[j].addr;
    if (c[j].kind == 0) { at[k] = c[j].start + c[j].len - 4; mar[k++] = m; }
    else if (c[j].kind == 1) { if (c[j].sets) { at[k] = c[j].start + c[j].len; mar[k++] = m; } }   /* a write synchronizes at its end; an internal cycle or a refresh (sets nothing) does not */
    else { at[k] = c[j].start + 4; mar[k++] = m; at[k] = c[j].start + 8; mar[k++] = m; }
  }
  *ns = k;
}
static uint32_t sim_mar_at(const uint64_t *at, const uint32_t *mar, unsigned ns, uint64_t T, uint32_t initial) {
  for (unsigned i = 0; i < ns; i++) if (at[i] > T) return mar[i];
  return ns ? mar[ns - 1] : initial;
}
static unsigned sim_steps(unsigned mem, const uint64_t *at, const uint32_t *mar, unsigned ns, uint64_t *T, uint32_t initial, const Sa1BusTiming *t) {
  /* sa1/memory.cpp:10-58: base steps, then the memory's conflict tests, each evaluated after the steps so far */
  static const unsigned base[4] = { 1, 1, 2, 1 }, checks[4] = { 0, 1, 2, 2 };   /* other, ROM, BW-RAM, I-RAM */
  unsigned n = base[mem];
  *T += 2u * base[mem];
  for (unsigned i = 0; i < checks[mem]; i++)
    if (bus_sa1_cpu_memory(t, sim_mar_at(at, mar, ns, *T, initial)) == mem && mem != BUS_MEM_OTHER) { n++; *T += 2; }
  return n;
}
static void test_sa1_bsnes(void) {
  const Sa1BusTiming *t = sa1_bus_timing(SHAPE_REF_BSNES), *f = sa1_bus_timing(SHAPE_REF_FPGA);
  /* fields, each with its line */
  expect(t->conflict_model == BUS_CONFLICT_CPU_ADDRESS && f->conflict_model == BUS_CONFLICT_WINDOWS, "bsnes: conflicts keyed on cpu.r.mar (rom.cpp:2-7, bwram.cpp:2-6, iram.cpp:2-6); fpga: hold windows");
  expect(t->conflict_checks[BUS_MEM_OTHER] == 0 && t->conflict_checks[BUS_MEM_ROM] == 1 && t->conflict_checks[BUS_MEM_BWRAM] == 2 && t->conflict_checks[BUS_MEM_IRAM] == 2 && t->conflict_step_clocks == 1,
         "conflict tests per access: ROM 1 (memory.cpp:12-14), BW-RAM 2 (:21-24), I-RAM 2 (:30-33), each +1 SA-1 clock");
  expect(t->conflict_cpu_sync_read_lead == 4, "the S-CPU is resumed 4 clocks before a read's end (cpu/memory.cpp: step<speed-4,1> then step<4,0>)");
  expect(t->rom_data == 1 && t->rom_word_read == 1 && t->rom_fetch_hit == 1 && t->bwram == 2 && t->iram == 1 && t->other == 1, "bsnes: one step per ROM read, whatever the access (memory.cpp:12-14)");
  expect(t->rom_word_clocks_in_a_row == 0 && t->bwram_clocks_in_a_row == 0 && t->short_cycle_clocks == 0 && t->hold_from_start == 0 && t->dma_slot_hold_from == 0 &&
         t->dma_slot_clocks == 0 && t->refresh_leaves_iram_free == 0, "bsnes: no hold windows, no in-a-row rule (the conflict model replaces them); a refresh is never seen in state 1 (its steps do not synchronize)");
  expect(bus_sa1_clocks(t, BUS_MEM_ROM, 1, 1, 1) == 1 && bus_sa1_clocks(t, BUS_MEM_ROM, 1, 1, 0) == 1 && bus_sa1_clocks(t, BUS_MEM_ROM, 1, 0, 0) == 1, "ROM read cost 1 (miss, hit, data)");
  expect(f->rom_word_read == 1 && f->rom_word_clocks_in_a_row == 0 && f->rom_fetch_hit == 1 && f->hold_from_start == 4 && f->conflict_checks[BUS_MEM_ROM] == 0,
         "fpga: the MiSTer RTL reads every ROM byte in 1 clock (no word read), holds from 4 clocks in");
  expect(bus_sa1_entry_holds(t, BUS_ENTRY_CYCLE, BUS_MEM_ROM, 1000, 1008, 1000, 1008) == 0 && bus_sa1_entry_holds(f, BUS_ENTRY_CYCLE, BUS_MEM_ROM, 1000, 1008, 1000, 1008) == 1, "bsnes has no windows; fpga does");
  /* classes of the S-CPU's last address are the conflict regions of the source */
  for (uint32_t a = 0; a < 0x1000000u; a += 0x1d3) {
    const unsigned c = bus_sa1_cpu_memory(t, a);
    const int rom = (a & 0x408000) == 0x008000 || (a & 0xc00000) == 0xc00000;
    const int bw = (a & 0x40e000) == 0x006000 || (a & 0xf00000) == 0x400000;
    const int ir = (a & 0x40f800) == 0x003000;
    if (c != (rom ? BUS_MEM_ROM : bw ? BUS_MEM_BWRAM : ir ? BUS_MEM_IRAM : BUS_MEM_OTHER)) { fprintf(stderr, "%06x: class %u\n", a, c); expect(0, "conflict regions = rom.cpp:3-4, bwram.cpp:4-5, iram.cpp:4"); break; }
  }
  /* random S-CPU cycle lists and SA-1 accesses: the table's evaluation equals the two-thread model */
  static const uint32_t addrs[] = { 0x008000, 0x80ffff, 0xc01234, 0x006000, 0x407fff, 0x7e1234, 0x000100, 0x003000, 0x0037ff, 0x002100, 0x004016, 0x420b00, 0x00d000 };
  unsigned conflicts = 0, accesses = 0;
  uint64_t rng = 0x1234567ull;
#define RND(n) (rng = rng * 6364136223846793005ull + 1442695040888963407ull, (unsigned)((rng >> 33) % (n)))
  for (unsigned it = 0; it < 20000; it++) {
    SimCy c[24]; const unsigned n = 2 + RND(22); uint64_t at0 = 5000;
    for (unsigned j = 0; j < n; j++) {
      static const unsigned lens[3] = { 6, 8, 12 };
      c[j].kind = RND(5) == 0 ? 2 : RND(2) ? 0 : 1; c[j].len = c[j].kind == 2 ? 8 : lens[RND(3)]; c[j].start = at0; at0 += c[j].len;
      c[j].addr = addrs[RND(sizeof addrs / sizeof *addrs)]; c[j].sets = c[j].kind == 1 ? RND(3) == 0 : 1;   /* internal cycles do not set it */
    }
    uint64_t sat[64]; uint32_t smar[64]; unsigned ns; const uint32_t initial = 0x00ffff;
    sim_syncs(c, n, sat, smar, &ns, initial);
    BusCpuCycle bc[24];
    for (unsigned j = 0; j < n; j++) bc[j] = (BusCpuCycle){ c[j].start, c[j].len, c[j].addr, (uint8_t)c[j].kind, (uint8_t)c[j].sets };
    uint64_t T = 5000 + 2 * RND(30);
    for (unsigned a = 0; a < 3 && T < at0 - 20; a++) {
      const unsigned mem = RND(4), fetch = RND(2);
      const uint64_t T0 = T;
      uint64_t Tm = T; const unsigned want = sim_steps(mem, sat, smar, ns, &Tm, initial, t);
      const unsigned got = bus_sa1_access_clocks(t, mem, fetch, T0, bc, n, initial);
      expect(got == want, "SA-1 access clocks with conflicts = the two-thread model");
      if (got != want) { fprintf(stderr, "mem %u at %" PRIu64 ": model %u table %u\n", mem, T0, want, got); return; }
      accesses++; if (got > (mem == BUS_MEM_BWRAM ? 2u : 1u)) conflicts++;
      T = Tm;
    }
    for (unsigned q = 0; q < 8; q++) { const uint64_t TT = 5000 + RND((unsigned)(at0 - 5000)); expect(bus_sa1_cpu_address_at(t, bc, n, TT, initial) == sim_mar_at(sat, smar, ns, TT, initial), "S-CPU address seen at an SA-1 time"); }
  }
  expect(accesses > 20000 && conflicts > 3000, "the random cases reach conflicts");
}

/* the synchronization points of the bsnes S-CPU (cpu/timing.cpp, cpu/memory.cpp): a DRAM refresh in a write's step runs before its synchronization; a scanline start synchronizes
 * with the whole step it falls in charged; a read cut at its access point synchronizes there. The address (ROM 0x008046 / WRAM 0x7f8000) the SA-1's test at T sees: */
static void test_sa1_sync_points(void) {
  const Sa1BusTiming *t = sa1_bus_timing(SHAPE_REF_BSNES);
  const uint32_t ROM = 0x008046u, WR = 0x7f8000u;
  {   /* a write (8) then its refresh (40): the synchronization is after the refresh, so a test inside them sees the write's address */
    BusCpuCycle c[3] = { { .start = 100, .len = 8, .addr = WR, .kind = 1, .sets = 1 }, { .start = 108, .len = 40, .addr = WR, .kind = 1, .refresh = 1 }, { .start = 160, .len = 8, .addr = ROM, .kind = 0, .sets = 1 } };
    expect(bus_sa1_cpu_address_at(t, c, 3, 112, 0x108000u) == WR, "a refresh in a write's step: the test inside it sees the write's address");
    expect(bus_sa1_cpu_address_at(t, c, 3, 140, 0x108000u) == WR, "a refresh in a write's step: the test inside the refresh sees the write's address");
  }
  {   /* a read (6: step 2 + step 4) in which a line starts at its first step's end: the test at that clock moves to the next synchronization */
    BusCpuCycle c[4] = { { .start = 100, .len = 6, .addr = 0x002140u, .kind = 0, .sets = 1 }, { .start = 102, .len = 0, .kind = 3 }, { .start = 106, .len = 8, .addr = ROM, .kind = 0, .sets = 1 }, { .start = 114, .len = 8, .addr = ROM, .kind = 0, .sets = 1 } };
    expect(bus_sa1_cpu_address_at(t, c, 4, 102, 0x108000u) == ROM, "a line at a step's end: its synchronization does not serve a test at that clock");
  }
  {   /* a line that falls inside the step of an internal cycle (6, one step): the SA-1 may run to the step's end */
    BusCpuCycle c[4] = { { .start = 100, .len = 8, .addr = WR, .kind = 1, .sets = 1 }, { .start = 108, .len = 6, .addr = WR, .kind = 1 }, { .start = 110, .len = 0, .kind = 3 }, { .start = 114, .len = 8, .addr = ROM, .kind = 0, .sets = 1 } };
    expect(bus_sa1_cpu_address_at(t, c, 4, 112, 0x108000u) == WR, "a line inside a step: the test before the step's end sees the address before the next cycle");
  }
  {   /* a DMA's tail step (synchronized) with a refresh inside it: the synchronization is after the refresh */
    BusCpuCycle c[4] = { { .start = 100, .len = 16, .addr = WR, .kind = 4, .sets = 1, .n = 2, .slot = 8, .off = -4, .tail = 1 }, { .start = 100, .len = 18, .addr = WR, .kind = 2 },
                         { .start = 118, .len = 40, .addr = WR, .kind = 1, .refresh = 1 }, { .start = 158, .len = 8, .addr = ROM, .kind = 0, .sets = 1 } };
    expect(bus_sa1_cpu_address_at(t, c, 4, 120, 0x108000u) == WR, "a refresh in a DMA's tail step: the test inside it sees the DMA's address");
  }
  {   /* a read cut at its access point (the S-CPU's read in progress): the synchronization is at the cut, the address its own */
    BusCpuCycle c[3] = { { .start = 100, .len = 8, .addr = 0x108000u, .kind = 0, .sets = 1 }, { .start = 108, .len = 2, .addr = WR, .kind = 0, .sets = 1, .cut = 1 }, { .start = 110, .len = 8, .addr = ROM, .kind = 0, .sets = 1 } };
    expect(bus_sa1_cpu_address_at(t, c, 3, 109, 0x108000u) == WR, "a cut read synchronizes at its cut");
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
  test_sa1_bsnes();
  test_sa1_sync_points();
  device_shape_registry_clear();
  expect(scpu_bus_timing_register() == 0 && sa1_bus_timing_register() == 0, "register bus tables");
  const QmShapeTable *a = device_shape_find("scpu", ref, QM_SHAPE_BUS), *b = device_shape_find("sa1", ref, QM_SHAPE_BUS);
  expect(a && b && a->hash == scpu_bus_timing_hash(ref) && b->hash == sa1_bus_timing_hash(ref), "descriptors per device and reference");
  fprintf(stderr, "bus hashes scpu %016" PRIx64 " sa1 %016" PRIx64 "\n", scpu_bus_timing_hash(ref), sa1_bus_timing_hash(ref));
  expect(scpu_bus_timing_hash(SHAPE_REF_BSNES) == PIN_SCPU_BUS_HASH && sa1_bus_timing_hash(SHAPE_REF_BSNES) == PIN_SA1_BUS_HASH && sa1_bus_timing_hash(SHAPE_REF_FPGA) == PIN_SA1_BUS_FPGA_HASH, "the bus table hashes are pinned");
  if (fails) return 1;
  printf("bus_timing_test (%s, sa1 %s): PASS\n", shape_ref_name(ref), sa1_timing() == SA1_TIMING_ACCURATE ? "accurate" : sa1_timing() == SA1_TIMING_HYBRID ? "hybrid" : "fast");
  return 0;
}

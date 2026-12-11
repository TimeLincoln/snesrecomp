/* The S-CPU's and SA-1's bus timing tables. Citations (old-core copies this table replaces; each equal to it, probed by tests/shapes/bus_timing_test.c):
 *   S-CPU: cpu_state.c:345 cpu_region_speed; aot_cycle_shapes.c:310 aot_region_speed_for; interp_bridge.c:202 bridge_region_speed (calls the first);
 *          snes_cycles.h:210 snes_region_speed; recompiler/snes_cycles.py region_speed. WRAM and $0000-$1FFF mirror 8, PPU/APU $2000-$3FFF 6,
 *          joypad $4000-$41FF 12, $4200-$5FFF 6, $6000-$7FFF 8, banks $40-$7F 8, $C0+ and $80-$BF:$8000+ 8 or 6 by MEMSEL, $00-$3F:$8000+ 8.
 *          (bsnes CPU::read/write speed rule; MiSTer: same regions.)
 *   SA-1:  sa1.c:459-481 address classes; sa1.c:1417-1470 access_cycles_with (ROM data 1, ROM word read 2 in a row with a fetch hit 1,
 *          BW-RAM 2 in a row, I-RAM 1, other 1; fast/hybrid: BW-RAM 2, rest 1); sa1.c:1047 cycle_busy_end and its comment (an S-CPU bus cycle
 *          holds ROM/BW-RAM from 4 clocks in and I-RAM for its last 4, a cycle of 4 or fewer wholly; DMA slots and refresh hold the second
 *          half of each 8-clock slot, refresh leaves I-RAM free; logic-analyzer captures and MiSTer SA1.vhd WINDOW per that comment). */
#include "bus_timing.h"
#include "device_shapes.h"
#include "../em_engines.h"
#include <string.h>
#include <stdlib.h>

/* The S-CPU's bus map is the cost table's rows (em_engines.h: one copy, shared with the model descriptors); this is its view as a ScpuBusTiming, built on first use. MEMSEL after reset is
 * the register's power-on state, not a cost. */
static ScpuBusTiming s_scpu;
static const ScpuBusTiming *scpu_view(void) {
  if (s_scpu.n) return &s_scpu;
  const DevCostTable *t = em_scpu_cost_for("bsnes");
  const DevCostRow *r, *a, *b, *sl, *fa;
  ScpuBusTiming v = { .name = "scpu.bus", .memsel_default = 0 };
  if (!t || !emr_cost_find(t, SCPU_SEG_INTERNAL, 0, &r, NULL)) abort();
  v.internal_clocks = (uint8_t)r->clocks;
  while (emr_cost_find(t, SCPU_SEG_BUS_BANKS, v.n, &a, NULL)) {
    const unsigned i = v.n;
    if (i == sizeof v.rule / sizeof v.rule[0] || !emr_cost_find(t, SCPU_SEG_BUS_ADDR, i, &b, NULL) || !emr_cost_find(t, SCPU_SEG_BUS_SLOW, i, &sl, NULL) || !emr_cost_find(t, SCPU_SEG_BUS_FAST, i, &fa, NULL)) abort();
    v.rule[i] = (BusRule){ (uint8_t)(a->clocks >> 8), (uint8_t)a->clocks, (uint16_t)(b->clocks >> 16), (uint16_t)b->clocks, (uint8_t)sl->clocks, (uint8_t)fa->clocks };
    v.n++;
  }
  s_scpu = v;
  return &s_scpu;
}
static const Sa1BusTiming s_sa1_fpga = {
  .name = "sa1.bus", .master_per_clock = 2,
  .sa1_rom = { { 0x408000u, 0x008000u }, { 0xc00000u, 0xc00000u } },
  .sa1_bwram = { { 0x40e000u, 0x006000u }, { 0xe00000u, 0x400000u }, { 0xf00000u, 0x600000u } },
  .sa1_iram = { { 0x40f800u, 0x000000u }, { 0x40f800u, 0x003000u } },
  .cpu_bwram = { { 0x40e000u, 0x006000u }, { 0xf00000u, 0x400000u } },
  .cpu_iram = { { 0x40f800u, 0x003000u } },
  .rom_data = 1, .rom_word_read = 1, .rom_fetch_hit = 1, .bwram = 2, .iram = 1, .other = 1,
  .fast_bwram = 2, .fast_other = 1,
  .bwram_clocks_in_a_row = 2, .rom_word_clocks_in_a_row = 0,
  .short_cycle_clocks = 4, .hold_from_start = 4,
  .dma_slot_clocks = 8, .dma_slot_hold_from = 4, .refresh_leaves_iram_free = 1,
};

/* bsnes (sa1/memory.cpp:1-58, rom.cpp:1-7, bwram.cpp:1-6, iram.cpp:1-6, sa1/sa1.cpp:88-91, cpu/memory.cpp, cpu/timing.cpp:53-61): one SA-1 step per ROM read (rom_word_read = rom_fetch_hit = 1;
 * no word fetch cache), BW-RAM 2, I-RAM 1; conflicts are tested after those steps against the S-CPU's last address (cpu.r.mar): ROM 1 test, BW-RAM 2, I-RAM 2, each +1 step. There are no
 * hold windows, no in-a-row rule and no DMA-slot or refresh holds: a refresh's steps do not synchronize, so the SA-1 never observes refresh() == 1 and an I-RAM conflict is never
 * waived. The classes and the other costs are the fpga row's (they agree with the source) except the BW-RAM linear window: banks $40-$4F only. Names differ so the two rows are two tables. */
static const Sa1BusTiming s_sa1_bsnes = {
  .name = "sa1.bus.bsnes", .master_per_clock = 2,
  .sa1_rom = { { 0x408000u, 0x008000u }, { 0xc00000u, 0xc00000u } },
  .sa1_bwram = { { 0x40e000u, 0x006000u }, { 0xf00000u, 0x400000u }, { 0xf00000u, 0x600000u } },   /* the linear window is banks $40-$4F (sa1/memory.cpp:30, bwram.cpp:4); the fpga row's is $40-$5F */
  .sa1_iram = { { 0x40f800u, 0x000000u }, { 0x40f800u, 0x003000u } },
  .cpu_bwram = { { 0x40e000u, 0x006000u }, { 0xf00000u, 0x400000u } },
  .cpu_iram = { { 0x40f800u, 0x003000u } },
  .rom_data = 1, .rom_word_read = 1, .rom_fetch_hit = 1, .bwram = 2, .iram = 1, .other = 1,
  .fast_bwram = 2, .fast_other = 1,
  .conflict_model = BUS_CONFLICT_CPU_ADDRESS, .conflict_step_clocks = 1, .conflict_cpu_sync_read_lead = 4,
  .conflict_checks = { 0, 1, 2, 2 },
};

/* mesence (MesenCE Core/SNES/Coprocessors/SA1/Sa1.cpp:44-86 mappings, Sa1Cpu.cpp:87-150): the SA-1's own classes are the same ROM / BW-RAM rows; the I-RAM class is 0000-0FFF and 3000-3FFF in banks
 * $00-$3F/$80-$BF (the handler is registered over 4 KB, Sa1.cpp:54-56, though only 2 KB exist: the 0800-0FFF and 3800-3FFF halves read 0 and are still the I-RAM memory type for a conflict). The S-CPU's classes
 * are its mappings (cpuMappings: I-RAM 3000-3FFF, BW-RAM 6000-7FFF and banks $40-$4F, ROM as the SA-1's). Conflicts are by memory TYPE, sampled once per SA-1 instruction from the S-CPU's last access
 * (Sa1::GetSnesCpuMemoryType), and the SA-1's own class is that of its previous access (GetSa1MemoryType is set after the cycle is charged): lag 1. Charges (ProcessCpuCycle): every access 1 clock; after a
 * BW-RAM access +1 (2 in all) and a conflict +2; otherwise a conflict +1, and after an I-RAM access with the S-CPU's cycle at 6 master clocks (FastROM speed, IsSnesCpuFastRomSpeed) +1 more. Internal cycles: 1,
 * never delayed (Idle, 87-93). The jump costs (IdleEndJump 98-111, IdleTakeBranch 112-120) are execution-model behavior, not this row (sa1_behavior_mesence.inc). */
static const Sa1BusTiming s_sa1_mesence = {
  .name = "sa1.bus.mesence", .master_per_clock = 2,
  .sa1_rom = { { 0x408000u, 0x008000u }, { 0xc00000u, 0xc00000u } },
  .sa1_bwram = { { 0x40e000u, 0x006000u }, { 0xe00000u, 0x400000u }, { 0xf00000u, 0x600000u } },
  .sa1_iram = { { 0x40f000u, 0x000000u }, { 0x40f000u, 0x003000u } },
  .cpu_bwram = { { 0x40e000u, 0x006000u }, { 0xf00000u, 0x400000u } },
  .cpu_iram = { { 0x40f000u, 0x003000u } },
  .rom_data = 1, .rom_word_read = 1, .rom_fetch_hit = 1, .bwram = 1, .iram = 1, .other = 1,
  .fast_bwram = 2, .fast_other = 1,
  .conflict_model = BUS_CONFLICT_SAMPLED,
  .sampled_lag = 1, .sampled_fast_clocks = 6, .sampled_internal = 1,
  .sampled_base = { 1, 1, 2, 1 }, .sampled_conflict = { 0, 1, 2, 1 }, .sampled_fast_extra = { 0, 0, 0, 1 },
};

uint64_t bus_scpu_hash(const ScpuBusTiming *t) {
  uint64_t h = shape_hash_str(SHAPE_HASH_INIT, t->name);
  h = shape_hash_mix(h, t->internal_clocks); h = shape_hash_mix(h, t->memsel_default); h = shape_hash_mix(h, t->n);
  for (unsigned i = 0; i < t->n; i++) {
    const BusRule *r = &t->rule[i];
    h = shape_hash_mix(h, r->bank_lo); h = shape_hash_mix(h, r->bank_hi); h = shape_hash_mix(h, r->addr_lo); h = shape_hash_mix(h, r->addr_hi);
    h = shape_hash_mix(h, r->clocks_slow); h = shape_hash_mix(h, r->clocks_fast);
  }
  return h;
}
uint64_t bus_sa1_hash(const Sa1BusTiming *t) {
  uint64_t h = shape_hash_str(SHAPE_HASH_INIT, t->name);
  h = shape_hash_mix(h, t->master_per_clock);
  for (unsigned i = 0; i < 2; i++) { h = shape_hash_mix(h, t->sa1_rom[i].mask); h = shape_hash_mix(h, t->sa1_rom[i].value); h = shape_hash_mix(h, t->sa1_iram[i].mask); h = shape_hash_mix(h, t->sa1_iram[i].value); h = shape_hash_mix(h, t->cpu_bwram[i].mask); h = shape_hash_mix(h, t->cpu_bwram[i].value); }
  for (unsigned i = 0; i < 3; i++) { h = shape_hash_mix(h, t->sa1_bwram[i].mask); h = shape_hash_mix(h, t->sa1_bwram[i].value); }
  h = shape_hash_mix(h, t->cpu_iram[0].mask); h = shape_hash_mix(h, t->cpu_iram[0].value);
  const uint8_t v[] = { t->rom_data, t->rom_word_read, t->rom_fetch_hit, t->bwram, t->iram, t->other, t->fast_bwram, t->fast_other, t->bwram_clocks_in_a_row,
                        t->rom_word_clocks_in_a_row, t->short_cycle_clocks, t->hold_from_start, t->dma_slot_clocks, t->dma_slot_hold_from, t->refresh_leaves_iram_free };
  for (unsigned i = 0; i < sizeof v; i++) h = shape_hash_mix(h, v[i]);
  if (t->conflict_model) {   /* the conflict model enters only when set: the window rows keep their hash */
    h = shape_hash_mix(h, t->conflict_model); h = shape_hash_mix(h, t->conflict_step_clocks); h = shape_hash_mix(h, t->conflict_cpu_sync_read_lead);
    for (unsigned i = 0; i < 4; i++) h = shape_hash_mix(h, t->conflict_checks[i]);
  }
  if (t->conflict_model == BUS_CONFLICT_SAMPLED) {   /* the sampled model's rules enter only for it: the other rows keep their hashes */
    h = shape_hash_mix(h, t->sampled_lag); h = shape_hash_mix(h, t->sampled_fast_clocks); h = shape_hash_mix(h, t->sampled_internal);
    for (unsigned i = 0; i < 4; i++) { h = shape_hash_mix(h, t->sampled_base[i]); h = shape_hash_mix(h, t->sampled_conflict[i]); h = shape_hash_mix(h, t->sampled_fast_extra[i]); }
  }
  return h;
}
const ScpuBusTiming *scpu_bus_timing(ShapeRef ref) { (void)ref; return scpu_view(); }
const Sa1BusTiming *sa1_bus_timing(ShapeRef ref) { return ref == SHAPE_REF_FPGA ? &s_sa1_fpga : ref == SHAPE_REF_MESENCE ? &s_sa1_mesence : &s_sa1_bsnes; }
uint64_t scpu_bus_timing_hash(ShapeRef ref) { return bus_scpu_hash(scpu_bus_timing(ref)); }
uint64_t sa1_bus_timing_hash(ShapeRef ref) { return bus_sa1_hash(sa1_bus_timing(ref)); }

static const void *bus_lookup(const void *table, uint32_t key, unsigned extras) { (void)extras; return key == 0 ? table : NULL; }
static int reg(const char *dev, const char *base, ShapeRef r, const void *tbl, uint64_t hash) {
  static QmShapeTable tab[8];
  static char names[8][32];
  static unsigned used;
  for (unsigned i = 0; i < used; i++) if (tab[i].table == tbl && !strncmp(names[i], base, strlen(base)) && names[i][strlen(base)] == '.' && !strcmp(names[i] + strlen(base) + 1, shape_ref_name(r))) return device_shape_register(dev, r, &tab[i]);
  if (used >= 8) return -1;
  strcpy(names[used], base); strcat(names[used], "."); strcat(names[used], shape_ref_name(r));
  tab[used] = (QmShapeTable){ names[used], QM_SHAPE_BUS, 1, hash, tbl, bus_lookup, NULL, NULL, NULL };
  return device_shape_register(dev, r, &tab[used++]);
}
int scpu_bus_timing_register(void) { int b = 0; for (int r = 0; r < SHAPE_REF_COUNT; r++) b |= reg("scpu", "scpu.bus", (ShapeRef)r, scpu_bus_timing((ShapeRef)r), scpu_bus_timing_hash((ShapeRef)r)); return b; }
int sa1_bus_timing_register_mesence(void) { return reg("sa1", "sa1.bus", SHAPE_REF_MESENCE, sa1_bus_timing(SHAPE_REF_MESENCE), sa1_bus_timing_hash(SHAPE_REF_MESENCE)); }
int sa1_bus_timing_register(void) { int b = 0; for (int r = 0; r < SHAPE_REF_COUNT; r++) b |= reg("sa1", "sa1.bus", (ShapeRef)r, sa1_bus_timing((ShapeRef)r), sa1_bus_timing_hash((ShapeRef)r)); return b; }

unsigned bus_scpu_clocks(const ScpuBusTiming *t, uint32_t addr24, int memsel) {
  const unsigned bank = (addr24 >> 16) & 0xffu, a = addr24 & 0xffffu;
  for (unsigned i = 0; i < t->n; i++) {
    const BusRule *r = &t->rule[i];
    if (bank >= r->bank_lo && bank <= r->bank_hi && a >= r->addr_lo && a <= r->addr_hi) return memsel ? r->clocks_fast : r->clocks_slow;
  }
  return t->rule[0].clocks_slow;   /* every address is covered; unreachable */
}
static int in_class(const BusMask *m, unsigned n, uint32_t a) { for (unsigned i = 0; i < n; i++) if ((a & m[i].mask) == m[i].value) return 1; return 0; }
unsigned bus_sa1_memory(const Sa1BusTiming *t, uint32_t a) {
  if (in_class(t->sa1_rom, 2, a)) return BUS_MEM_ROM;
  if (in_class(t->sa1_bwram, 3, a)) return BUS_MEM_BWRAM;
  if (in_class(t->sa1_iram, 2, a)) return BUS_MEM_IRAM;
  return BUS_MEM_OTHER;
}
unsigned bus_sa1_cpu_memory(const Sa1BusTiming *t, uint32_t a) {
  if (in_class(t->sa1_rom, 2, a)) return BUS_MEM_ROM;
  if (in_class(t->cpu_bwram, 2, a)) return BUS_MEM_BWRAM;
  if (in_class(t->cpu_iram, 1, a)) return BUS_MEM_IRAM;
  return BUS_MEM_OTHER;
}
unsigned bus_sa1_clocks(const Sa1BusTiming *t, unsigned memory, int accurate, int fetch, int fetch_miss) {
  if (!accurate) return memory == BUS_MEM_BWRAM ? t->fast_bwram : t->fast_other;
  switch (memory) {
    case BUS_MEM_ROM: return fetch ? (fetch_miss ? t->rom_word_read : t->rom_fetch_hit) : t->rom_data;
    case BUS_MEM_BWRAM: return t->bwram;
    case BUS_MEM_IRAM: return t->iram;
    default: return t->other;
  }
}
/* The windows model's I-RAM rule (fpga contention, MiSTer SA1.vhd): an S-CPU cycle on I-RAM holds it from its SYSCLKR edge, 3 clocks into the cycle, to its
 * end (measured under GHDL, facts/sa1-tables-check.md: 16,359 of 16,359 cycles of 6, 8 and 12 clocks). Execution-model contention, not table data (user
 * decision 2026-12-09); it stays beside the other window rules until they all leave the bus row together. */
enum { FPGA_IRAM_HOLD_FROM = 3 };
int bus_sa1_entry_holds(const Sa1BusTiming *t, unsigned kind, unsigned memory, uint64_t start, uint64_t end, uint64_t t0, uint64_t t1) {
  if (t->conflict_model != BUS_CONFLICT_WINDOWS) return 0;   /* the conflict model has no windows: bus_sa1_access_clocks */
  if (kind == BUS_ENTRY_CYCLE) {
    const uint64_t len = end - start;
    const uint64_t from = len <= t->short_cycle_clocks ? start : start + (memory == BUS_MEM_IRAM ? FPGA_IRAM_HOLD_FROM : t->hold_from_start);
    return from < t1 && t0 < end;
  }
  if (kind == BUS_ENTRY_REFRESH && memory == BUS_MEM_IRAM && t->refresh_leaves_iram_free) return 0;
  uint64_t slot = start;
  if (t0 > slot) slot += (t0 - slot) / t->dma_slot_clocks * t->dma_slot_clocks;
  for (; slot < end && slot < t1; slot += t->dma_slot_clocks) {
    const uint64_t from = slot + t->dma_slot_hold_from, to = slot + t->dma_slot_clocks < end ? slot + t->dma_slot_clocks : end;
    if (from < t1 && t0 < to) return 1;
  }
  return 0;
}

/* the end of the DRAM refresh that follows a cycle ending at `end` (line synchronizations, which have no length, may lie between), or `end` */
uint64_t bus_cpu_refresh_end_after(const BusCpuCycle *c, unsigned n, unsigned j, uint64_t end) {
  for (unsigned k = j + 1; k < n; k++) {
    if (c[k].kind == 3) continue;
    return c[k].refresh && c[k].start == end ? c[k].start + c[k].len : end;
  }
  return end;
}
/* the time the SA-1 may run to at the scanline start c[j] (kind 3): the line start itself, or, when it falls inside the previous cycle, that step's synchronization (a read's two steps: its first step's end, else the cycle's end) */
uint64_t bus_cpu_line_reach(const Sa1BusTiming *t, const BusCpuCycle *c, unsigned n, unsigned j) {
  uint64_t reach = c[j].start;
  if (j > 0 && c[j - 1].kind <= 1 && c[j - 1].start < c[j].start && c[j].start < c[j - 1].start + c[j - 1].len) {
    const uint64_t end = c[j - 1].start + c[j - 1].len, mid = end - (c[j - 1].kind == 0 && !c[j - 1].cut ? t->conflict_cpu_sync_read_lead : 0);   /* a read is two steps (step<len-4,1>, step<4,0>); the others one */
    reach = c[j].start <= mid ? mid : end;
  } else if (j + 1 < n && c[j + 1].kind == 4 && c[j + 1].n) {
    /* before a run of DMA bytes: its first transfer (s0) is preceded by the channel's step<8,0> (cpu/dma.cpp channel dmaRun) and, for the DMA's first channel (the alignment marker before the line), by dmaRun's own step<8,0> (:15-20): neither synchronizes, both charge the coprocessors their whole length at their start (timing.cpp:18-24), so a line that starts inside one is synchronized with the SA-1 run to that step's end */
    const uint64_t s0 = c[j + 1].start + (int64_t)c[j + 1].off;
    if (c[j].start > s0 - 8 && c[j].start <= s0) reach = s0;
    else if (j > 0 && c[j - 1].kind == 4 && c[j - 1].align && c[j].start > s0 - 16 && c[j].start <= s0 - 8) reach = s0 - 8;
  }
  return reach;
}
uint32_t bus_sa1_cpu_address_at(const Sa1BusTiming *t, const BusCpuCycle *c, unsigned n, uint64_t T, uint32_t initial) {
  uint32_t mar = initial;
  for (unsigned j = 0; j < n; j++) {
    if (c[j].kind == 4) {   /* a run of DMA bytes: the first synchronization after T is in the byte whose transfer (start .. +slot) contains T (or the first, before the run) */
      const uint64_t s0 = c[j].start + (int64_t)c[j].off, end = s0 + (uint64_t)c[j].n * c[j].slot;
      if (c[j].align) { if ((int64_t)c[j].start + (int64_t)c[j].off > (int64_t)T) return mar; continue; }   /* the DMA's alignment step ended: synchronized, the address still the old one */
      if (c[j].n && T < end) return bus_cpu_run_addr(&c[j], T < s0 ? 0 : (uint32_t)((T - s0) / c[j].slot));
      if (c[j].n) mar = bus_cpu_run_addr(&c[j], c[j].n - 1);
      continue;
    }
    if (c[j].kind == 2 && j > 0 && c[j - 1].kind == 4 && c[j - 1].start == c[j].start) {   /* the piece of a DMA whose bytes are runs: they synchronize, not the piece; its tail step, when it ends the DMA */
      const uint64_t tail_sync = bus_cpu_refresh_end_after(c, n, j, c[j].start + c[j].len);   /* a refresh in the tail step runs before its synchronization (cpu/timing.cpp:45-52, :80) */
      if (c[j - 1].tail && tail_sync > T) return mar;
      continue;
    }
    if (c[j].sets) mar = c[j].addr;
    if (c[j].kind == 3) {   /* a scanline start: cpu/timing.cpp:96-100 scanline() synchronizes the coprocessors (the cycle list's, no length), from the tick that ends the line's last clock, inside the S-CPU step that charged the coprocessors its whole length (timing.cpp:18-24): the SA-1 may run to that step's end */
      if (bus_cpu_line_reach(t, c, n, j) > T) return mar;
      continue;
    }
    if (c[j].kind == 1 && !c[j].sets) continue;   /* an internal cycle (cpu/memory.cpp:1-7 idle(): step<6,0>) or a refresh does not synchronize: the SA-1 catches up over it at the next synchronized step */
    if (c[j].kind == 2) { if (c[j].start + 4 > T) return mar; if (c[j].start + 8 > T) return mar; continue; }
    uint64_t sync = c[j].kind == 0 ? c[j].start + c[j].len - (c[j].cut ? 0u : t->conflict_cpu_sync_read_lead) : c[j].start + c[j].len;   /* a read cut at its access point synchronizes at the cut */
    /* a write is one synchronized step (cpu/memory.cpp:46-62 step<N,1>) and a DRAM refresh that falls in a step runs inside it, before its synchronization (cpu/timing.cpp:45-52 then :80) */
    if (c[j].kind == 1 || (c[j].kind == 0 && c[j].cut)) sync = bus_cpu_refresh_end_after(c, n, j, sync);   /* a read cut at its access point: the refresh inside its synchronizing step is before it */
    if (sync > T) return mar;
  }
  return mar;
}
unsigned bus_sa1_access_clocks(const Sa1BusTiming *t, unsigned memory, int fetch, uint64_t at, const BusCpuCycle *c, unsigned n, uint32_t initial) {
  unsigned clocks = bus_sa1_clocks(t, memory, 1, fetch, 1);
  if (t->conflict_model != BUS_CONFLICT_CPU_ADDRESS) return clocks;
  for (unsigned i = 0; i < t->conflict_checks[memory & 3]; i++) {
    const uint64_t now = at + (uint64_t)clocks * t->master_per_clock;
    if (memory != BUS_MEM_OTHER && bus_sa1_cpu_memory(t, bus_sa1_cpu_address_at(t, c, n, now, initial)) == memory) clocks += t->conflict_step_clocks;
  }
  return clocks;
}

unsigned bus_sa1_sampled_clocks(const Sa1BusTiming *t, unsigned prev, unsigned cpu, unsigned cpu_clocks) {
  prev &= 3; cpu &= 3;
  unsigned clocks = t->sampled_base[prev];
  if (cpu == prev && prev != BUS_MEM_OTHER) {   /* a conflict: the same memory type; MesenCE's registers are a type of their own and never conflict */
    clocks += t->sampled_conflict[prev];
    if (cpu_clocks == t->sampled_fast_clocks) clocks += t->sampled_fast_extra[prev];
  }
  return clocks;
}

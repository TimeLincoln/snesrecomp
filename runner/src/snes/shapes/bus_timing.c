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
#include <string.h>

static const ScpuBusTiming s_scpu = {
  .name = "scpu.bus", .internal_clocks = 6, .memsel_default = 0, .n = 9,
  .rule = {
    { 0x40, 0x7f, 0x0000, 0xffff, 8, 8 },    /* WRAM and the HiROM/ExHiROM slow banks */
    { 0xc0, 0xff, 0x0000, 0xffff, 8, 6 },    /* the fast ROM mirror */
    { 0x00, 0x3f, 0x8000, 0xffff, 8, 8 },    /* LoROM in the slow banks */
    { 0x80, 0xbf, 0x8000, 0xffff, 8, 6 },    /* LoROM in the fast banks */
    { 0x00, 0xbf, 0x0000, 0x1fff, 8, 8 },    /* WRAM mirror */
    { 0x00, 0xbf, 0x2000, 0x3fff, 6, 6 },    /* PPU/APU */
    { 0x00, 0xbf, 0x4000, 0x41ff, 12, 12 },  /* joypad ports */
    { 0x00, 0xbf, 0x4200, 0x5fff, 6, 6 },    /* internal registers, DMA */
    { 0x00, 0xbf, 0x6000, 0x7fff, 8, 8 },    /* expansion / cart RAM window */
  },
};
static const Sa1BusTiming s_sa1 = {
  .name = "sa1.bus", .master_per_clock = 2,
  .sa1_rom = { { 0x408000u, 0x008000u }, { 0xc00000u, 0xc00000u } },
  .sa1_bwram = { { 0x40e000u, 0x006000u }, { 0xe00000u, 0x400000u }, { 0xf00000u, 0x600000u } },
  .sa1_iram = { { 0x40f800u, 0x000000u }, { 0x40f800u, 0x003000u } },
  .cpu_bwram = { { 0x40e000u, 0x006000u }, { 0xf00000u, 0x400000u } },
  .cpu_iram = { { 0x40f800u, 0x003000u } },
  .rom_data = 1, .rom_word_read = 2, .rom_fetch_hit = 1, .bwram = 2, .iram = 1, .other = 1,
  .fast_bwram = 2, .fast_other = 1,
  .bwram_clocks_in_a_row = 2, .rom_word_clocks_in_a_row = 2,
  .short_cycle_clocks = 4, .hold_from_start = 4, .iram_hold_last = 4,
  .dma_slot_clocks = 8, .dma_slot_hold_from = 4, .refresh_leaves_iram_free = 1,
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
                        t->rom_word_clocks_in_a_row, t->short_cycle_clocks, t->hold_from_start, t->iram_hold_last, t->dma_slot_clocks, t->dma_slot_hold_from, t->refresh_leaves_iram_free };
  for (unsigned i = 0; i < sizeof v; i++) h = shape_hash_mix(h, v[i]);
  return h;
}
const ScpuBusTiming *scpu_bus_timing(ShapeRef ref) { (void)ref; return &s_scpu; }
const Sa1BusTiming *sa1_bus_timing(ShapeRef ref) { (void)ref; return &s_sa1; }
uint64_t scpu_bus_timing_hash(ShapeRef ref) { return bus_scpu_hash(scpu_bus_timing(ref)); }
uint64_t sa1_bus_timing_hash(ShapeRef ref) { return bus_sa1_hash(sa1_bus_timing(ref)); }

static const void *bus_lookup(const void *table, uint32_t key, unsigned extras) { (void)extras; return key == 0 ? table : NULL; }
static int reg(const char *dev, const char *base, ShapeRef r, const void *tbl, uint64_t hash) {
  static QmShapeTable tab[8];
  static char names[8][32];
  static unsigned used;
  for (unsigned i = 0; i < used; i++) if (tab[i].table == tbl && !strncmp(names[i], base, strlen(base)) && !strcmp(names[i] + strlen(base), r == SHAPE_REF_FPGA ? ".fpga" : ".bsnes")) return device_shape_register(dev, r, &tab[i]);
  if (used >= 8) return -1;
  strcpy(names[used], base); strcat(names[used], r == SHAPE_REF_FPGA ? ".fpga" : ".bsnes");
  tab[used] = (QmShapeTable){ names[used], QM_SHAPE_BUS, 1, hash, tbl, bus_lookup, NULL, NULL, NULL };
  return device_shape_register(dev, r, &tab[used++]);
}
int scpu_bus_timing_register(void) { int b = 0; for (int r = 0; r < SHAPE_REF_COUNT; r++) b |= reg("scpu", "scpu.bus", (ShapeRef)r, scpu_bus_timing((ShapeRef)r), scpu_bus_timing_hash((ShapeRef)r)); return b; }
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
int bus_sa1_entry_holds(const Sa1BusTiming *t, unsigned kind, unsigned memory, uint64_t start, uint64_t end, uint64_t t0, uint64_t t1) {
  if (kind == BUS_ENTRY_CYCLE) {
    const uint64_t len = end - start;
    const uint64_t from = len <= t->short_cycle_clocks ? start : memory == BUS_MEM_IRAM ? end - t->iram_hold_last : start + t->hold_from_start;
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

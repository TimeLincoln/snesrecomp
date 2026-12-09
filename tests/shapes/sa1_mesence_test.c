/* The SA-1 tables of the mesence model (shapes/sa1_mesence.c, bus_timing.c, sa1_dma_shapes.c) against independent models of MesenCE's rules (Sa1Cpu.cpp, Sa1.cpp, SnesCpu.Instructions.h):
 *  1. events: arithmetic latency 5 (multiply, divide) and 6 (sum) SA-1 clocks; every other row equals the bsnes row except the H/V timer rows, which are model gaps (NOT_MODELED);
 *  2. bus: the I-RAM class (0000-0FFF, 3000-3FFF, so the 0800 half too), the sampled conflict rule for every (previous class, S-CPU class, S-CPU speed), jump and branch costs;
 *  3. DMA: the cost of a byte for every transfer kind and sampled S-CPU class against RunDma (Sa1.cpp:596-650), cut after every byte;
 *  4. instruction table: every key's length is 2 clocks per cycle, the edge rows, the jump classes, the hash pins;
 *  5. registration under ("sa1", mesence). */
#define _POSIX_C_SOURCE 200809L
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/sa1_mesence.h"
#include "snes/shapes/bus_timing.h"
#include "snes/shapes/dma_shape.h"

#define PIN_BUS 0x5faf5caeb0667680ull
#define PIN_DMA 0x0e9e6f9d8595da51ull
#define PIN_INSN 0x5adc5ba34f4b37b2ull
#define PIN_EVENTS 0x666395c57fca5bdbull
static int fails, checks;
#define EXPECT(c, what) do { checks++; if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", what, __LINE__); fails++; } } while (0)

/* ---- MesenCE, as written (independent of the table code) ---- */
enum { OTHER = BUS_MEM_OTHER, ROM = BUS_MEM_ROM, BW = BUS_MEM_BWRAM, IR = BUS_MEM_IRAM };
/* Sa1Cpu::ProcessCpuCycle: `prev` is GetSa1MemoryType() (the previous access), `cpu` GetSnesCpuMemoryType(); registers are SnesRegister, never a conflict */
static unsigned mc_cycle(unsigned prev, unsigned cpu, unsigned cpu_speed) {
  unsigned c = 1;
  const int conflict = cpu == prev && prev != OTHER;
  if (prev == BW) { c += 1; if (conflict) c += 2; }
  else if (conflict) { c += 1; if (prev == IR && cpu_speed == 6) c += 1; }
  return c;
}
/* IdleEndJump / IdleTakeBranch */
static unsigned mc_jump(int end_jump, int target_rom, int odd, unsigned cpu) {
  unsigned c = 0;
  if (end_jump) { if (target_rom) { c += 1; if (cpu == ROM) c += 1; } }
  else if (odd && target_rom) c += 1;
  return c;
}
/* RunDma, per byte beyond the conflict-free slot: kind 1 ROM->I-RAM, 2 ROM->BW-RAM, 3 I-RAM->BW-RAM, 4 BW-RAM->I-RAM */
static unsigned mc_dma(unsigned kind, unsigned cpu) {
  switch (kind) {
    case 1: { unsigned c = 1; if (cpu == ROM || cpu == IR) { c++; if (cpu == IR) c++; } return c; }
    case 2: return 2 + (cpu == BW ? 2 : 0);
    default: { unsigned c = 2; if (cpu == BW || cpu == IR) { c++; if (cpu == BW) c++; } return c; }
  }
}

int main(void) {
  /* 1. events */
  const DevTable *m = sa1_mesence_event_table(), *b = sa1_event_table(DEV_REF_BSNES);
  EXPECT(m && m->count == SA1_E_COUNT && m->cls == QM_SHAPE_EVENT && m->ref == DEV_REF_MESENCE, "event table");
  const DevEntry *mu = dev_entry(m, SA1_E_ARITH_MUL), *dv = dev_entry(m, SA1_E_ARITH_DIV), *mc = dev_entry(m, SA1_E_ARITH_MAC);
  EXPECT(mu->length == 5 && dv->length == 5 && mc->length == 6 && mu->unit == DEV_U_SA1_CYCLE && !(mu->flags & DEV_F_NOT_MODELED) && !(mc->flags & DEV_F_NOT_MODELED), "math latency 5 / 5 / 6 SA-1 clocks (Sa1.cpp:726)");
  unsigned gaps = 0;
  for (unsigned i = 0; i < SA1_E_COUNT; i++) {
    const DevEntry *a = dev_entry(m, i), *c = dev_entry(b, i);
    EXPECT(a->source && (strstr(a->source, "Sa1.cpp") || strstr(a->source, "Sa1Cpu.cpp") || strstr(a->source, "bsnes row")), "row cites MesenCE or the shared row");
    const int timer = i >= SA1_E_TIMER_RESET && i <= SA1_E_TIMER_READ_LATCH;
    if (timer) { EXPECT(a->flags & DEV_F_NOT_MODELED, "timer rows are model gaps"); gaps++; continue; }
    if (i == SA1_E_ARITH_MUL || i == SA1_E_ARITH_DIV || i == SA1_E_ARITH_MAC) continue;
    EXPECT(a->length == c->length && a->due == c->due && a->unit == c->unit && a->anchor == c->anchor && a->count == c->count, "other rows equal the bsnes row");
  }
  EXPECT(gaps == 9, "nine H/V timer rows listed as gaps (SA-1 timers: Sa1.cpp:427 'TODO: Timer irq flag', 441-442)");

  /* 2. bus */
  const Sa1BusTiming *t = sa1_bus_timing(SHAPE_REF_MESENCE), *bs = sa1_bus_timing(SHAPE_REF_BSNES);
  EXPECT(t != bs && t->conflict_model == BUS_CONFLICT_SAMPLED && t->master_per_clock == 2, "mesence bus row");
  for (uint32_t a = 0x000000; a < 0x001000; a += 0x40) {
    EXPECT(bus_sa1_memory(t, a) == IR && bus_sa1_memory(t, 0x800000 | a) == IR, "SA-1 I-RAM class 0000-0FFF (the 0800 half included)");
    EXPECT(bus_sa1_memory(t, 0x003000 + a) == IR, "SA-1 I-RAM class 3000-3FFF");
  }
  EXPECT(bus_sa1_memory(t, 0x002200) == OTHER && bus_sa1_memory(t, 0x00fff0) == ROM && bus_sa1_memory(t, 0x006000) == BW && bus_sa1_memory(t, 0x400000) == BW && bus_sa1_memory(t, 0x600000) == BW && bus_sa1_memory(t, 0xc00000) == ROM, "other classes as the SA-1's mappings (Sa1.cpp:44-86)");
  EXPECT(bus_sa1_cpu_memory(t, 0x003000) == IR && bus_sa1_cpu_memory(t, 0x000000) == OTHER && bus_sa1_cpu_memory(t, 0x006000) == BW && bus_sa1_cpu_memory(t, 0x408000) == BW, "S-CPU classes");
  EXPECT(t->sampled_lag == 1, "one access of lag");
  for (unsigned prev = 0; prev < 4; prev++) for (unsigned cpu = 0; cpu < 4; cpu++) for (unsigned sp = 6; sp <= 12; sp += 2)
    EXPECT(bus_sa1_sampled_clocks(t, prev, cpu, sp) == mc_cycle(prev, cpu, sp), "sampled access cost equals ProcessCpuCycle");
  EXPECT(bus_sa1_sampled_clocks(t, IR, IR, 6) == 3 && bus_sa1_sampled_clocks(t, IR, IR, 8) == 2 && bus_sa1_sampled_clocks(t, BW, BW, 8) == 4 && bus_sa1_sampled_clocks(t, BW, OTHER, 8) == 2, "spot values: I-RAM conflict +1 (+2 at S-CPU speed 6), BW-RAM after BW-RAM 2 (4 in conflict)");
  for (unsigned cls = 1; cls <= 2; cls++) for (int rom = 0; rom < 2; rom++) for (int odd = 0; odd < 2; odd++) for (unsigned cpu = 0; cpu < 4; cpu++)
    EXPECT(bus_sa1_jump_extra(t, cls, rom, odd, cpu) == mc_jump(cls == SA1_JC_END_JUMP, rom, odd, cpu), "jump extras equal IdleEndJump / IdleTakeBranch");
  EXPECT(t->sampled_internal == 1, "internal cycles are not delayed (Sa1Cpu.cpp:87-93)");
  fprintf(stderr, "sa1 mesence bus hash %016" PRIx64 "\n", sa1_bus_timing_hash(SHAPE_REF_MESENCE));
  EXPECT(sa1_bus_timing_hash(SHAPE_REF_MESENCE) != sa1_bus_timing_hash(SHAPE_REF_BSNES), "bus hashes differ");
  EXPECT(sa1_bus_timing_hash(SHAPE_REF_MESENCE) == PIN_BUS, "mesence bus hash pinned");

  /* 3. DMA */
  unsigned n; const DmaShape *d = sa1_dma_shapes(SHAPE_REF_MESENCE, &n), *db = sa1_dma_shapes(SHAPE_REF_BSNES, &n);
  EXPECT(n == 2 && d[0].unit_kind == QM_UNIT_DMA_SA1 && d[1].unit_kind == QM_UNIT_DMA_SA1_CC && d != db, "two shapes, separate storage");
  EXPECT(d[0].edge_granularity == DMA_EDGE_SLOT && d[0].cut_slot == QM_ANY_EVENT && d[0].cut_setup == 0 && d[0].cut_end == 0, "cut after every byte (Sa1.cpp:578-590)");
  for (unsigned kind = 1; kind <= 4; kind++) for (unsigned cpu = 0; cpu < 4; cpu++) {
    unsigned c = d[0].slot_by_kind[kind];
    for (unsigned k = 0; k < 2; k++) {
      const uint8_t mask = d[0].native.device.conflict_tests[kind][k];
      const unsigned bit = cpu == ROM ? DMA_CT_ROM : cpu == BW ? DMA_CT_BWRAM : cpu == IR ? DMA_CT_IRAM : 0;
      if (mask & bit) c += d[0].native.device.conflict_step;
    }
    EXPECT(c == mc_dma(kind, cpu), "DMA byte cost equals RunDma");
  }
  EXPECT(d[0].lead_by_kind[1] == 0 && d[0].lead_by_kind[2] == 0, "no first-word lead (the read is inside the byte)");
  EXPECT(sa1_dma_shapes_hash(SHAPE_REF_MESENCE) == PIN_DMA && sa1_dma_shapes_hash(SHAPE_REF_BSNES) == 0x171c0bffdddcc3e8ull, "DMA hashes: mesence pinned, bsnes unchanged");

  /* 4. instruction table */
  const Shape65Table *base = sa1_mesence_insn_base();
  const QmShapeTable *desc = sa1_mesence_insn_descriptor();
  EXPECT(base && desc && desc->cls == QM_SHAPE_INSN, "instruction descriptor");
  unsigned keys = 0, bad_len = 0, bad_edge = 0;
  for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) {
    const uint32_t key = S65_KEY(op, mode, S65_CLS_INSN, 0);
    const S65Shape *s = shape65_lookup(base, key, 0);
    if (!s) continue;
    keys++;
    const uint32_t len = desc->length(desc->table, key, 0);
    unsigned ne; const QmEdge *e = desc->edges(desc->table, key, 0, &ne);
    if (len != 2u * s->used) bad_len++;
    if (ne != (s->used ? s->used : 1u) || e[0].offset != 0 || e[0].cut_mask != QM_ANY_EVENT || !(e[0].flags & QM_EDGE_MEMBER_END)) bad_edge++;
    for (unsigned i = 1; i < ne; i++) if (e[i].offset != 2u * i || e[i].cut_mask != 0) bad_edge++;
  }
  EXPECT(keys > 1000 && !bad_len && !bad_edge, "length 2 clocks per cycle; one edge row per step boundary, row 0 any event, the rest explicit empty");
  static const uint8_t endj[] = { 0x4c, 0x6c, 0x7c, 0x5c, 0xdc, 0x22, 0x20, 0xfc, 0x40, 0x6b, 0x60 }, br[] = { 0x10, 0x30, 0x50, 0x70, 0x80, 0x90, 0xb0, 0xd0, 0xf0, 0x82 };
  unsigned cj = 0, cb = 0;
  for (unsigned op = 0; op < 256; op++) { const unsigned c = sa1_mesence_jump_class((uint8_t)op); cj += c == SA1_JC_END_JUMP; cb += c == SA1_JC_BRANCH; }
  EXPECT(cj == sizeof endj && cb == sizeof br, "jump class counts");
  for (unsigned i = 0; i < sizeof endj; i++) EXPECT(sa1_mesence_jump_class(endj[i]) == SA1_JC_END_JUMP, "end-jump opcode");
  for (unsigned i = 0; i < sizeof br; i++) EXPECT(sa1_mesence_jump_class(br[i]) == SA1_JC_BRANCH, "branch opcode");
  if (sa1_mesence_insn_hash() != PIN_INSN || m->hash != PIN_EVENTS) fprintf(stderr, "  instruction hash %016llx, event hash %016llx\n", (unsigned long long)sa1_mesence_insn_hash(), (unsigned long long)m->hash);
  EXPECT(sa1_mesence_insn_hash() == PIN_INSN && m->hash == PIN_EVENTS, "instruction and event hashes pinned");

  /* 5. registration */
  device_shape_registry_clear();
  EXPECT(sa1_mesence_register() == 0, "register");
  EXPECT(device_shape_find("sa1", SHAPE_REF_MESENCE, QM_SHAPE_INSN) && device_shape_find("sa1", SHAPE_REF_MESENCE, QM_SHAPE_EVENT) && device_shape_find("sa1", SHAPE_REF_MESENCE, QM_SHAPE_BUS) && device_shape_find("sa1", SHAPE_REF_MESENCE, QM_SHAPE_DMA), "four classes under (sa1, mesence)");
  EXPECT(device_shape_experimental("sa1", SHAPE_REF_MESENCE), "experimental");
  if (fails) { fprintf(stderr, "sa1_mesence_test: %d of %d failed\n", fails, checks); return 1; }
  printf("sa1_mesence_test: PASS (%d checks)\n", checks);
  return 0;
}

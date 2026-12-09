/*
 * dsp1_mesence: the DSP-1 mesence table (runner/src/snes/shapes/dsp1_mesence.c, rules of NecDsp.cpp:152-180) against
 *  1. an independent model of NecDsp::Run: instructions executed after each sync = the target cycle floor(master * (7600000 / 21477270)) in double arithmetic as MesenCE writes
 *     it (154), one cycle per instruction of any class, for random sync sequences; the table's integer ratio must give the same counts;
 *  2. the leaf probes' tables (bsnes, fpga): the class cycles are equal; the clock differs (21,477,270 against 21,477,272: timing);
 *  3. descriptor, the single instruction-start step row, registration, hash pin, mutation.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/dsp1_shapes.h"
#include "snes/shapes/dsp1_mesence.h"

#define GOLDEN_MESENCE 0xa29d73cc1807fd79ull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)
static uint64_t rng = 0x243f6a8885a308d3ull;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }

int main(void) {
  const Dsp1ShapeTable *t = dsp1_mesence_table();
  /* 1. NecDsp::Run, typed: while (CycleCount < target) { run one instruction; CycleCount++ } */
  unsigned bad = 0;
  for (unsigned trial = 0; trial < 2000; trial++) {
    uint64_t m = 0, cyc = 0, tbl = 0;
    for (unsigned k = 0; k < 6; k++) {
      m += 1 + rnd() % 200000;
      const uint64_t target = (uint64_t)((double)m * (7600000.0 / 21477270.0));
      while (cyc < target) { const uint32_t op = (uint32_t)rnd() & 0xffffffu; cyc += t->shape[op >> 22].cycles; }
      tbl = m * 7600000ull / 21477270ull;   /* the table's ratio: master_den / master_num */
      if (cyc != tbl) bad++;
    }
  }
  CHECK(bad == 0, "%u spans where the integer ratio differs from MesenCE's double target", bad);
  for (unsigned c = 0; c < DSP1_CLASSES; c++) CHECK(t->shape[c].cycles == 1, "class %u is one cycle (NecDsp.cpp:178)", c);
  /* 2. against the probed tables */
  for (unsigned r = 0; r < 2; r++) {
    const Dsp1ShapeTable *o = dsp1_shape_table((SnesTimingRef)r);
    CHECK(o != NULL, "reference table");
    for (unsigned c = 0; o && c < DSP1_CLASSES; c++) CHECK(o->shape[c].cycles == t->shape[c].cycles, "class %u cycles equal to %s", c, r ? "fpga" : "bsnes");
  }
  CHECK(dsp1_shape_ratio.master_num == 21477272u && dsp1_mesence_ratio.master_num == 21477270u && dsp1_mesence_ratio.master_den == dsp1_shape_ratio.master_den, "clock differs in the master rate only (timing)");
  /* 3. descriptor and registration */
  const QmShapeTable *d = dsp1_mesence_descriptor();
  CHECK(d && d->cls == QM_SHAPE_INSN && !strcmp(d->name, "dsp1") && d->count == 4, "descriptor");
  for (uint32_t op = 0; d && op < 0x1000000u; op += 0x10001u) {
    CHECK(d->lookup(d->table, op, 0) == dsp1_shape_lookup(t, op), "lookup %06X", op);
    unsigned n = 9; const QmEdge *e = d->edges(d->table, op, 0, &n);
    CHECK(e && n == 1 && e[0].offset == 0 && e[0].cut_mask == QM_ANY_EVENT && e[0].back == 0 && e[0].flags == QM_EDGE_MEMBER_END, "step row %06X", op);
    CHECK(d->length(d->table, op, 0) == (uint32_t)chip_to_master_floor(&dsp1_mesence_ratio, 1), "length %06X", op);
  }
  CHECK(d->lookup(d->table, 0x1000000u, 0) == NULL, "lookup out of range");
  device_shape_registry_clear();
  CHECK(dsp1_mesence_register() == 0, "register");
  const DeviceShapeSet *set = device_shape_set("dsp1", SHAPE_REF_MESENCE);
  CHECK(set->tables[QM_SHAPE_INSN] == d && (set->flags & DSS_F_EXPERIMENTAL) && set->source && !strcmp(set->source, "mesence"), "set");
  CHECK(set->ratio.master_num == 21477270u && set->ratio.master_den == 7600000u, "set ratio");
  CHECK(device_shape_find("dsp1", SHAPE_REF_BSNES, QM_SHAPE_INSN) == NULL && device_shape_find("dsp1", SHAPE_REF_FPGA, QM_SHAPE_INSN) == NULL, "other models untouched");
  CHECK(d->hash == GOLDEN_MESENCE, "hash %#llx", (unsigned long long)d->hash);
  Dsp1ShapeTable m2 = *t; m2.shape[2].cycles = 2;
  CHECK(dsp1_shape_table_hash(&m2) != t->hash, "mutation changes hash");
  printf("dsp1 mesence: %u checks, %u failures; vs bsnes/fpga: class cycles equal, clock 21,477,270 against 21,477,272 (timing), 0 behavior; hash %#llx\n", g_checks, g_fail, (unsigned long long)d->hash);
  return g_fail != 0;
}

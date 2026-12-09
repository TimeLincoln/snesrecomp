/*
 * dsp1_shapes: the DSP-1 shape table equals the core.
 *
 * Random instruction-word programs of every class run on the real core under random sync spans; the instructions executed after
 * each span must equal what the table predicts: floor(master * den-ratio) cycles, one per instruction. Each timing reference has
 * its own descriptor and a pinned hash.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/dsp1_shapes.h"

#define GOLDEN_BSNES 0x4d67b9d0d3db49f3ull
#define GOLDEN_FPGA  0x6f6202b6f92d1e48ull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint64_t rng = 0x243f6a8885a308d3ull;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }

static void check_ref(SnesTimingRef ref, unsigned long long golden) {
  const char *nm = ref == SNES_TIMING_REF_FPGA ? "fpga" : "bsnes";
  const Dsp1ShapeTable *t = dsp1_shape_table(ref);
  CHECK(t != NULL, "%s table", nm);
  if (!t) return;
  CHECK(t->hash == golden, "%s hash %#llx", nm, (unsigned long long)t->hash);

  /* random programs: every instruction word of a random class, random fields; predicted instruction count from the table */
  for (unsigned trial = 0; trial < 200; trial++) {
    uint32_t words[2048];
    const int cls = trial % 5 == 4 ? -1 : (int)(trial % 4);   /* every class alone, and a mix */
    for (unsigned i = 0; i < 2048; i++) {
      const uint32_t c = cls < 0 ? rnd() & 3u : (uint32_t)cls;
      words[i] = (c << 22) | (rnd() & 0x3fffffu);
    }
    words[0] = 0xc00000u | (words[0] & 0x3fffffu);   /* class LD first: the image's byte order is then unambiguous */
    uint64_t spans[4], m = 0;
    for (unsigned k = 0; k < 4; k++) { m += 1 + rnd() % 3000; spans[k] = m; }
    const uint64_t got = dsp1_shape_probe_run(words, 2048, spans, 4);
    /* every instruction costs the table's cycles for its class; the classes are all 1, so the budget is the count */
    uint64_t want = spans[3] * dsp1_shape_ratio.master_den / dsp1_shape_ratio.master_num;
    unsigned c1 = 1;
    for (unsigned k = 0; k < DSP1_CLASSES; k++) if (t->shape[k].cycles != 1) c1 = 0;
    CHECK(c1, "%s all classes are one cycle", nm);
    CHECK(got == want, "%s trial %u class %d: %llu instructions, table %llu", nm, trial, cls, (unsigned long long)got, (unsigned long long)want);
  }

  const QmShapeTable *d = dsp1_shape_descriptor(ref);
  CHECK(d && d->hash == t->hash && d->cls == QM_SHAPE_INSN && !strcmp(d->name, "dsp1") && d->count == DSP1_CLASSES && d->table == t, "%s descriptor", nm);
  for (uint32_t w = 0; w < 0x1000000u; w += 0x3a001u) {
    const Dsp1Shape *s = d->lookup(d->table, w, 0);
    CHECK(s && s == &t->shape[w >> 22], "lookup %06X", w);
    unsigned ne = 0; const QmEdge *e = d->edges(d->table, w, 0, &ne);
    CHECK(e && ne == 1 && e[0].offset == 0 && e[0].cut_mask == QM_ANY_EVENT && e[0].back == 0 && e[0].flags == QM_EDGE_MEMBER_END, "edges");
    CHECK(d->length(d->table, w, 0) == chip_to_master_floor(&dsp1_shape_ratio, 1), "length");
  }
  CHECK(d->lookup(d->table, 0x1000000u, 0) == NULL, "out of range");
  DeviceShapeSet *set = dsp1_shape_set(ref);
  CHECK(set->tables[QM_SHAPE_INSN] == d && set->ref == ref && !set->tables[QM_SHAPE_DMA], "set");
}

int main(void) {
  check_ref(SNES_TIMING_REF_BSNES, GOLDEN_BSNES);
  check_ref(SNES_TIMING_REF_FPGA, GOLDEN_FPGA);
  const Dsp1ShapeTable *b = dsp1_shape_table(SNES_TIMING_REF_BSNES), *f = dsp1_shape_table(SNES_TIMING_REF_FPGA);
  if (b && f) {
    CHECK(!memcmp(b->shape, f->shape, sizeof b->shape), "entries identical across references (dsp1.c has no difference)");
    CHECK(b->hash != f->hash, "references hash differently");
    /* a mutated table changes the hash */
    Dsp1ShapeTable m = *b; m.shape[2].cycles = 2;
    CHECK(dsp1_shape_table_hash(&m) != b->hash, "mutation changes hash");
  }
  printf("dsp1 shapes: %u checks, %u failures, bsnes %#llx fpga %#llx\n", g_checks, g_fail, b ? (unsigned long long)b->hash : 0ull, f ? (unsigned long long)f->hash : 0ull);
  return g_fail != 0;
}

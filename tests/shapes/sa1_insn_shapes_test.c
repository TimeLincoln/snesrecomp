/* The SA-1 instruction tables of the bsnes and fpga models (shapes/sa1_insn_shapes.c):
 *  1. every instruction key (opcode x mode x extras) is the shared 65816 cycle list (shape65), under both models;
 *  2. the interrupt entries: fpga = the shared entry (its two vector reads are cycles); bsnes = the shared entry without its two vector reads (bsnes
 *     SA1::interrupt takes the vector from r.vector: no bus cycle); mesence answers from the mesence table (sa1_mesence.c);
 *  3. the step edges: row 0 at the start, any event, a member end; one empty row per later cycle start; the length 2 master clocks per cycle;
 *  4. the hash pins and the registration under ("sa1", bsnes / fpga, QM_SHAPE_INSN). */
#define _POSIX_C_SOURCE 200809L
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "snes/shapes/sa1_insn_shapes.h"
#include "snes/shapes/sa1_mesence.h"
#include "snes/shapes/device_shapes.h"

#define PIN_BSNES 0x8d86c318b4992120ull
#define PIN_FPGA 0xa119bbe4c7e78e95ull
static int fails, checks;
#define EXPECT(c, what) do { checks++; if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", what, __LINE__); fails++; } } while (0)

static int same(const AotShape *a, const AotShape *b) {
  if (a->n != b->n || a->n_data != b->n_data || a->n_stack != b->n_stack) return 0;
  for (unsigned i = 0; i < a->n; i++) if (a->c[i].kind != b->c[i].kind || a->c[i].idx != b->c[i].idx || a->c[i].word != b->c[i].word || a->c[i].hi != b->c[i].hi) return 0;
  return 1;
}
int main(void) {
  static const ShapeBusRule bus[] = { { 0x00, 0xff, 0x0000, 0xffff, 2, 2 } };
  static ShapeModel ref = { .name = "sa1.insn.test", .bus = bus, .nbus = 1, .internal_clocks = 2 };
  const Shape65Table *base = shape65_for(&ref);
  EXPECT(base != NULL, "the shared lists");
  unsigned insn_diff = 0, keys = 0;
  for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < AOT_MODES; mode++) for (unsigned x = 0; x < 8; x++) {
    const uint32_t key = S65_KEY(op, mode, S65_CLS_INSN, 0);
    const S65Shape *s = shape65_lookup(base, key, x), *b = sa1_insn_lookup(SHAPE_REF_BSNES, key, x), *f = sa1_insn_lookup(SHAPE_REF_FPGA, key, x);
    keys++;
    if (!s || !b || !f || !same(&s->sh, &b->sh) || !same(&s->sh, &f->sh)) insn_diff++;
  }
  EXPECT(insn_diff == 0, "every instruction key is the shared cycle list under bsnes and fpga");
  for (unsigned cls = S65_CLS_IRQ; cls <= S65_CLS_NMI; cls++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
    const uint32_t key = S65_KEY(0, mode, cls, 0);
    const S65Shape *s = shape65_lookup(base, key, 0), *b = sa1_insn_lookup(SHAPE_REF_BSNES, key, 0), *f = sa1_insn_lookup(SHAPE_REF_FPGA, key, 0);
    const S65Shape *m = sa1_insn_lookup(SHAPE_REF_MESENCE, key, 0), *mm = shape65_lookup(sa1_mesence_insn_base(), key, 0);
    EXPECT(s && f && same(&s->sh, &f->sh), "fpga entry = the shared entry");
    EXPECT(m && mm && m == mm, "mesence entry from the mesence table");
    int ok = s && b && b->sh.n + 2 == s->sh.n && b->sh.n_data + 1 == s->sh.n_data && s->sh.c[s->sh.n - 1].kind == AOT_CY_DATA_READ && s->sh.c[s->sh.n - 2].kind == AOT_CY_DATA_READ;
    for (unsigned i = 0; ok && i < b->sh.n; i++) ok = b->sh.c[i].kind == s->sh.c[i].kind && b->sh.c[i].idx == s->sh.c[i].idx;
    EXPECT(ok, "bsnes entry = the shared entry less its two vector reads");
    if (mode == 0 && cls == S65_CLS_IRQ && s && b) printf("  entry (E, IRQ): shared %u cycles, bsnes %u\n", s->sh.n, b->sh.n);
  }
  /* edges and lengths through the descriptors */
  for (int r = 0; r < 2; r++) {
    const QmShapeTable *d = sa1_insn_descriptor(r ? SHAPE_REF_FPGA : SHAPE_REF_BSNES);
    EXPECT(d && !strcmp(d->name, r ? "65816.sa1.fpga" : "65816.sa1.bsnes"), "descriptor name");
    if (!d) continue;
    unsigned bad = 0;
    for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
      const uint32_t key = S65_KEY(op, mode, S65_CLS_INSN, 0);
      const S65Shape *s = d->lookup(d->table, key, 0);
      unsigned n = 0; const QmEdge *e = d->edges(d->table, key, 0, &n);
      if (!s || d->length(d->table, key, 0) != 2u * s->sh.n || n != s->sh.n) { bad++; continue; }
      for (unsigned i = 0; i < n; i++)
        if (e[i].offset != 2u * i || e[i].cut_mask != (i ? 0u : QM_ANY_EVENT) || e[i].flags != (i ? 0u : QM_EDGE_MEMBER_END)) bad++;
    }
    EXPECT(bad == 0, "step edges and 2 clocks per cycle");
  }
  const uint64_t hb = sa1_insn_hash(SHAPE_REF_BSNES), hf = sa1_insn_hash(SHAPE_REF_FPGA);
  printf("  hashes: bsnes %016" PRIx64 ", fpga %016" PRIx64 "\n", hb, hf);
  EXPECT(hb != hf, "two tables");
  EXPECT(hb == PIN_BSNES && hf == PIN_FPGA, "hashes pinned");
  EXPECT(sa1_insn_register() == 0, "register");
  EXPECT(device_shape_find("sa1", SHAPE_REF_BSNES, QM_SHAPE_INSN) == sa1_insn_descriptor(SHAPE_REF_BSNES) &&
         device_shape_find("sa1", SHAPE_REF_FPGA, QM_SHAPE_INSN) == sa1_insn_descriptor(SHAPE_REF_FPGA), "registered");
  printf("sa1 insn shapes: %d checks, %d failures (%u instruction keys)\n", checks, fails, keys);
  return fails != 0;
}

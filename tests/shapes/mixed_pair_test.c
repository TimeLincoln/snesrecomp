/* Mixed pairs (spec 6.2f): the shape is the behavior model's access sequence timed by the timing model; a cycle the timing model has no length or edges for (one that only the behavior
 * model's named override creates) takes the behavior model's timing and the entry is marked "timing borrowed from <behavior model>".
 *  (A) a pure pair (bsnes+bsnes, fpga+fpga, mesence+mesence) is the model's own table, and bsnes behavior + fpga timing is the fpga table except at fpga's own behavior-override
 *      keys (WAI: bsnes's FII timed by fpga; user decision 2026-12-09), no entry borrowed;
 *  (B) mesence behavior + fpga timing: the E-mode RMW dummy write (and the other mesence overrides) are borrowed; every other key is the fpga entry;
 *  (C) synthetic models whose bus rows differ: the borrowed cycle is timed by the behavior model's bus rows, the others by the timing model's, interior edge rows of a borrowed cycle come
 *      from the behavior model's cut rules, the rest from the timing model's. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape65.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 30) { fprintf(stderr, "FAIL: "); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } } while (0)

static unsigned nominal(const ShapeModel *m, const S65Shape *s, unsigned cyc, int use_m) {
  (void)use_m;
  const AotCycle *c = &s->sh.c[cyc];
  return c->kind == AOT_CY_INTERNAL ? m->internal_clocks : shape_bus_clocks(m, 0x7e0100u, 0);
}

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_EXEC_MODEL");
  ShapeModel *me = shape_model_find("mesence"), *b = shape_model_find("bsnes"), *f = shape_model_find("fpga");
  if (!me || !b || !f) return 1;

  /* (A) */
  const Shape65Table *pb = shape65_for_pair(b, b), *pf = shape65_for_pair(f, f), *pm = shape65_for_pair(me, me), *bf = shape65_for_pair(b, f);
  CHECK(shape65_hash(pb) == shape65_hash(shape65_for(b)) && shape65_hash(pf) == shape65_hash(shape65_for(f)) && shape65_hash(pm) == shape65_hash(shape65_for(me)), "pure pairs are the model's table");
  {   /* bsnes behavior + fpga timing is the fpga table except at fpga's own behavior-override keys (FPGA_WAI_THREE_INTERNALS: WAI), which keep bsnes's sequence timed by fpga */
    const Shape65Table *tf = shape65_for(f), *tb = shape65_for(b);
    unsigned same = 0, ovk = 0;
    for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) {
      int ov = 0;
      for (unsigned i = 0; i < f->n_insn_overrides; i++) { const S65Override *o = &f->insn_overrides[i];
        if (o->axis == S65_OV_BEHAVIOR && (o->modes >> mode & 1u)) for (unsigned k = 0; k < o->nops; k++) ov |= o->ops[k] == op; }
      for (unsigned xs = 0; xs < 8; xs++) {
        const uint32_t key = S65_KEY(op, mode, S65_CLS_INSN, 0);
        const S65Shape *a = shape65_lookup(bf, key, xs), *x = shape65_lookup(ov ? tb : tf, key, xs);
        unsigned n1, n2; const QmEdge *e1 = shape65_edges(bf, key, xs, &n1), *e2 = shape65_edges(tf, key, xs, &n2);
        const int seq = a->sh.n == x->sh.n && !memcmp(a->sh.c, x->sh.c, sizeof(AotCycle) * a->sh.n);
        if (ov) { ovk++; CHECK(seq && shape65_lookup(tf, key, xs)->sh.n != a->sh.n, "op %02x mode %u xs %u: fpga's override key has bsnes's sequence", op, mode, xs); }
        else { same++; CHECK(seq && n1 == n2 && !memcmp(e1, e2, n1 * sizeof *e1) && shape65_length(bf, key, xs) == shape65_length(tf, key, xs), "op %02x mode %u xs %u: bsnes behavior + fpga timing is the fpga entry", op, mode, xs); }
      }
    }
    CHECK(ovk > 0 && same > ovk, "fpga's behavior-override keys %u, the others %u", ovk, same);
  }
  unsigned nb = 0;
  for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) for (unsigned xs = 0; xs < 8; xs++) {
    const uint32_t key = S65_KEY(op, mode, S65_CLS_INSN, 0);
    nb += shape65_timing_borrowed(bf, key, xs) != NULL || shape65_timing_borrowed(pm, key, xs) != NULL;
  }
  CHECK(nb == 0, "no entry of a pure pair or of bsnes+fpga is borrowed (%u)", nb);

  /* (B) mesence behavior, fpga timing */
  const Shape65Table *mf = shape65_for_pair(me, f), *tf = shape65_for(f), *tm = shape65_for(me);
  unsigned borrowed = 0, same_as_fpga = 0;
  for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) for (unsigned xs = 0; xs < 8; xs++) {
    const uint32_t key = S65_KEY(op, mode, S65_CLS_INSN, 0);
    const char *bo = shape65_timing_borrowed(mf, key, xs);
    const S65Shape *a = shape65_lookup(mf, key, xs), *m = shape65_lookup(tm, key, xs), *x = shape65_lookup(tf, key, xs);
    CHECK(a->sh.n == m->sh.n && !memcmp(a->sh.c, m->sh.c, sizeof(AotCycle) * a->sh.n), "op %02x mode %u: the access sequence is mesence's", op, mode);
    if (bo) { borrowed++; CHECK(!strcmp(bo, "mesence"), "borrowed from mesence"); }
    else { same_as_fpga++; unsigned n1, n2; const QmEdge *e1 = shape65_edges(mf, key, xs, &n1), *e2 = shape65_edges(tf, key, xs, &n2);
           CHECK(a->sh.n == x->sh.n && n1 == n2 && !memcmp(e1, e2, n1 * sizeof *e1) && shape65_length(mf, key, xs) == shape65_length(tf, key, xs), "op %02x mode %u xs %u: not borrowed, so the fpga entry", op, mode, xs); }
  }
  { const char *r = shape65_timing_borrowed(mf, S65_KEY(0xe6, 0, S65_CLS_INSN, 0), 0); CHECK(r && !strcmp(r, "mesence"), "E-mode INC dp: the dummy write is borrowed");
    CHECK(!shape65_timing_borrowed(mf, S65_KEY(0xe6, 1, S65_CLS_INSN, 0), 0), "native INC dp has no dummy write");
    CHECK(shape65_timing_borrowed(mf, S65_KEY(0xcb, 1, S65_CLS_INSN, 0), 0) && !shape65_timing_borrowed(mf, S65_KEY(0xea, 1, S65_CLS_INSN, 0), 0), "WAI is borrowed, NOP is not");
    char d[96]; shape65_describe_entry(mf, S65_KEY(0xe6, 0, S65_CLS_INSN, 0), 0, d, sizeof d);
    CHECK(strstr(d, "timing borrowed from mesence") != NULL, "describe reports the borrow: '%s'", d);
    shape65_describe_entry(mf, S65_KEY(0xea, 1, S65_CLS_INSN, 0), 0, d, sizeof d);
    CHECK(strstr(d, "borrowed") == NULL, "describe of an unborrowed entry"); }
  CHECK(borrowed > 0 && same_as_fpga > borrowed, "census: %u borrowed, %u fpga", borrowed, same_as_fpga);
  CHECK(shape65_hash(mf) != shape65_hash(tf) && shape65_hash(mf) != shape65_hash(tm), "the mixed table is its own");

  /* (C) synthetic: behavior = mesence rows with a 12-clock WRAM bus and 4-clock internal cycles, timing = fpga rows as they are */
  static ShapeBusRule bus[1]; bus[0] = (ShapeBusRule){ 0x00, 0xff, 0x0000, 0xffff, 12, 12 };
  static ShapeModel beh, tim;
  beh = *me; beh.name = "syn_behavior"; beh.bus = bus; beh.nbus = 1; beh.internal_clocks = 4; beh.built = NULL;
  tim = *f; tim.name = "syn_timing"; tim.built = NULL;
  const Shape65Table *sy = shape65_for_pair(&beh, &tim);
  const uint32_t key = S65_KEY(0xe6, 0, S65_CLS_INSN, 0);   /* E-mode INC dp: F O R D W */
  const S65Shape *s = shape65_lookup(sy, key, 0);
  uint32_t want = 0, start = 0, dstart = 0, dend = 0;
  for (unsigned c = 0; c < s->sh.n; c++) {
    const int dummy = s->sh.c[c].kind == AOT_CY_DATA_WRITE && s->sh.c[c].idx == S65_DUMMY_IDX;
    const unsigned l = nominal(dummy ? &beh : &tim, s, c, dummy);
    if (dummy) { dstart = start; dend = start + l; }
    want += l; start += l;
  }
  CHECK(dend > dstart && shape65_length(sy, key, 0) == want, "borrowed cycle timed by the behavior model, the others by the timing model: length %u want %u", shape65_length(sy, key, 0), want);
  CHECK(shape65_timing_borrowed(sy, key, 0) && !strcmp(shape65_timing_borrowed(sy, key, 0), "syn_behavior"), "marked with the behavior model's name");
  unsigned ne; const QmEdge *ed = shape65_edges(sy, key, 0, &ne);
  unsigned in_borrowed = 0, in_other = 0, bound[AOT_SHAPE_MAX_CYCLES + 1], nbound = 0, acc = 0;
  for (unsigned c = 0; c < s->sh.n; c++) { const int dummy = s->sh.c[c].kind == AOT_CY_DATA_WRITE && s->sh.c[c].idx == S65_DUMMY_IDX; acc += nominal(dummy ? &beh : &tim, s, c, dummy); bound[nbound++] = acc; }
  for (unsigned i = 0; i < ne; i++) if (ed[i].cut_mask & QM_EVENT_BIT(QM_EVENT_HALT_REFRESH)) {
    int on_boundary = 0; for (unsigned k = 0; k < nbound; k++) on_boundary |= ed[i].offset == bound[k];
    if (ed[i].offset > dstart && ed[i].offset < dend) in_borrowed++; else if (!on_boundary) in_other++;
  }
  CHECK(in_borrowed == (dend - dstart) / 2 - 1 && in_other == 0, "refresh rows inside the borrowed cycle are the behavior model's (every 2 clocks: %u), none elsewhere (%u)", in_borrowed, in_other);
  if (fails) return 1;
  puts("mixed_pair_test: PASS");
  return 0;
}

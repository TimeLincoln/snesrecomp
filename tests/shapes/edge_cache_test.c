/* The edge cache (shape65.h Shape65EdgeCache): shape65_edges_cached is shape65_edges_at memoized by (entry, cycle lengths). For the three models' tables and a mixed pair: every dense
 * key x extras, random cycle lengths (each list asked twice, so the second is a hit), check mode on: the cached rows equal the fresh ones (count, length, every field); the same cache
 * across two tables (flush on a table change); a result larger than the caller's cap fails like the fresh one; entries are stored once per (entry, lengths). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shape65.h"

static int fails;
#define expect(c, m) do { if (!(c)) { if (fails++ < 40) fprintf(stderr, "FAIL: %s (line %d)\n", m, __LINE__); } } while (0)

static uint32_t seed = 12345;
static unsigned rnd(void) { seed = seed * 1664525u + 1013904223u; return seed >> 16; }

static unsigned sweep(Shape65EdgeCache *ec, const Shape65Table *t, unsigned reps) {
  unsigned nk = 0;
  for (unsigned cls = 0; cls < S65_CLS_COUNT; cls++) for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) for (unsigned xs = 0; xs < 16; xs++) {
    if (cls != S65_CLS_INSN && op) continue;
    const uint32_t key = S65_KEY(op, mode, cls, 0);
    const S65Shape *s = shape65_lookup(t, key, xs);
    if (!s) continue;
    nk++;
    for (unsigned r = 0; r < reps; r++) {
      uint8_t len[AOT_SHAPE_MAX_CYCLES];
      for (unsigned i = 0; i < s->sh.n; i++) len[i] = (uint8_t)(6 + 2 * (rnd() % 4));
      for (unsigned twice = 0; twice < 2; twice++) {
        QmEdge a[256], b[256]; uint32_t la = 0, lb = 0;
        const unsigned na = shape65_edges_cached(ec, t, key, xs, len, a, 256, &la), nb = shape65_edges_at(t, key, xs, len, b, 256, &lb);
        expect(na == nb, "row count");
        if (na == nb && na != ~0u) {
          expect(la == lb, "length");
          for (unsigned e = 0; e < na; e++) expect(a[e].offset == b[e].offset && a[e].cut_mask == b[e].cut_mask && a[e].back == b[e].back && a[e].flags == b[e].flags, "row");
          if (na > 1) { QmEdge c[256]; uint32_t lc; expect(shape65_edges_cached(ec, t, key, xs, len, c, na - 1, &lc) == ~0u, "cap smaller than the rows fails"); }
        }
      }
    }
  }
  return nk;
}

int main(void) {
  const ShapeModel *m[3] = { shape_model_find("bsnes"), shape_model_find("fpga"), shape_model_find("mesence") };
  expect(m[0] && m[1] && m[2], "the three models");
  Shape65EdgeCache *ec = shape65_edge_cache_new();
  expect(ec != NULL, "cache");
  shape65_edge_cache_set_check(ec, 1);
  const Shape65Table *tab[4] = { shape65_for(m[0]), shape65_for(m[1]), shape65_for(m[2]), shape65_for_pair(m[0], m[2]) };
  for (unsigned round = 0; round < 2; round++)   /* tables alternate on one cache: every change flushes */
    for (unsigned i = 0; i < 4; i++) { expect(tab[i] != NULL, "table"); if (tab[i]) expect(sweep(ec, tab[i], 3) > 1000, "keys swept"); }
  uint64_t calls, hits, entries, checked, mism;
  shape65_edge_cache_stats(ec, &calls, &hits, &entries, &checked, &mism);
  expect(mism == 0, "no mismatch in check mode");
  expect(checked == calls && calls > 10000 && hits > 0, "check mode compared every call; the second ask of a list hits");
  /* one entry per (entry, lengths): asking the same list again stores nothing */
  { uint8_t len[4] = { 6, 6, 6, 8 }; QmEdge a[64]; uint32_t l; const uint64_t before = entries;
    shape65_edge_cache_flush(ec); shape65_edge_cache_stats(ec, NULL, NULL, &entries, NULL, NULL); expect(entries == 0, "flush empties");
    (void)before;
    const uint32_t key = S65_KEY(0xa5, 1, S65_CLS_INSN, 0);
    const unsigned n1 = shape65_edges_cached(ec, tab[0], key, 0, len, a, 64, &l); shape65_edge_cache_stats(ec, NULL, NULL, &entries, NULL, NULL);
    const unsigned n2 = shape65_edges_cached(ec, tab[0], key, 0, len, a, 64, &l);
    uint64_t e2; shape65_edge_cache_stats(ec, NULL, NULL, &e2, NULL, NULL);
    expect(n1 == n2 && n1 != ~0u && entries == 1 && e2 == 1, "one entry per (entry, lengths)"); }
  shape65_edge_cache_free(ec);
  if (fails) { fprintf(stderr, "edge_cache_test: %d failures\n", fails); return 1; }
  printf("edge_cache_test: ok\n");
  return 0;
}

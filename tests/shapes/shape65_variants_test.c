/* Behavior-variant key detection (spec 6.2g): the 65816 keys whose ACCESS SEQUENCE differs between behavior models, found by comparing the
 * models' shape tables (shape65_variants.h). Timing never makes a variant.
 *  (A) the registered models: bsnes vs fpga: WAI only (fpga's behavior override FPGA_WAI_THREE_INTERNALS, 5 modes x 8 extras; user decision 2026-12-09); bsnes vs mesence: exactly mesence's four behavior overrides (mesence_model.inc,
 *      facts/mesence-conformance.md): the E-mode 8-bit RMW dummy write (28 opcodes x 8 extras), WAI (one fetch), STP (fetch + idle) in every
 *      mode, and the idleIRQ variant entries of STP and XBA; 304 instruction keys (the conformance note's count) + 10 variant entries.
 *  (B) the timing axis is ignored: tables of mixed pairs (bsnes behavior + fpga timing, fpga + bsnes, mesence + bsnes, mesence + fpga) give
 *      exactly the keys and groups of their behavior models' pure tables.
 *  (C) a timing-only difference is not flagged: a synthetic model with bsnes behavior and other bus rows, internal clocks and cut rules (a
 *      different table: other hash, other lengths and edges) has no variant key against bsnes.
 *  (D) a behavior-only difference is flagged exactly: a synthetic model whose one override replaces NOP's cycle list in one mode gives
 *      exactly that opcode and mode's 8 keys and its idleIRQ variant entry.
 * Prints the report: counts per model pair, the opcodes involved and how they differ. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape65.h"
#include "shape65_variants.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 30) { fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } } while (0)

enum { CAP = 4096 };
static S65VariantKey g_a[CAP], g_b[CAP];

static unsigned keys_of(const Shape65Table *x, const Shape65Table *y, S65VariantKey *out) {
  const Shape65Table *t[2] = { x, y };
  const unsigned n = shape65_variant_keys(t, 2, out, CAP);
  CHECK(n <= CAP, "capacity");
  return n;
}
static int same_result(const S65VariantKey *a, unsigned na, const S65VariantKey *b, unsigned nb) {
  if (na != nb) return 0;
  for (unsigned i = 0; i < na; i++)
    if (a[i].key != b[i].key || a[i].extras != b[i].extras || a[i].ngroups != b[i].ngroups || memcmp(a[i].group, b[i].group, sizeof a[i].group)) return 0;
  return 1;
}
static int in(uint8_t op, const uint8_t *ops, unsigned n) { for (unsigned i = 0; i < n; i++) if (ops[i] == op) return 1; return 0; }

static void report(const char *an, const Shape65Table *ta, const char *bn, const Shape65Table *tb, const S65VariantKey *k, unsigned n) {
  unsigned insn = 0, var = 0, other = 0;
  for (unsigned i = 0; i < n; i++) {
    const unsigned cls = (k[i].key >> 11) & 7, xs = (k[i].key >> 16) & 15;
    if (cls != S65_CLS_INSN) other++; else if (xs & S65_X_IRQ) var++; else insn++;
  }
  printf("variant keys %s vs %s: %u (instruction keys %u, idleIRQ variant entries %u, other classes %u)\n", an, bn, n, insn, var, other);
  /* one line per (opcode, kind of entry): its modes and how the access sequences differ */
  for (unsigned i = 0; i < n; i++) {
    const unsigned op = k[i].key & 0xff, mode = (k[i].key >> 8) & 7, cls = (k[i].key >> 11) & 7, xs = (k[i].key >> 16) & 15;
    int first = 1;
    for (unsigned j = 0; j < i && first; j++)
      if ((k[j].key & 0xff) == op && ((k[j].key >> 11) & 7) == cls && (((k[j].key >> 16) & 15) & S65_X_IRQ) == (xs & S65_X_IRQ)) first = 0;
    if (!first) continue;
    unsigned modes = 0, cnt = 0;
    for (unsigned j = i; j < n; j++)
      if ((k[j].key & 0xff) == op && ((k[j].key >> 11) & 7) == cls && (((k[j].key >> 16) & 15) & S65_X_IRQ) == (xs & S65_X_IRQ)) { modes |= 1u << ((k[j].key >> 8) & 7); cnt++; }
    char sa[64], sb[64];
    shape65_access_string(shape65_lookup(ta, k[i].key, k[i].extras), sa, sizeof sa);
    shape65_access_string(shape65_lookup(tb, k[i].key, k[i].extras), sb, sizeof sb);
    printf("  op %02X%s modes %02x keys %2u: %s %s, %s %s (mode %u extras %u)\n", op, xs & S65_X_IRQ ? " idleIRQ" : "", modes, cnt, an, sa, bn, sb, mode, k[i].extras);
  }
}

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_EXEC_MODEL");
  shape_models_register_builtins();
  ShapeModel *b = shape_model_find("bsnes"), *f = shape_model_find("fpga"), *me = shape_model_find("mesence");
  if (!b || !f || !me) { fprintf(stderr, "FAIL: models\n"); return 1; }
  const Shape65Table *tb = shape65_for(b), *tf = shape65_for(f), *tm = shape65_for(me);

  /* (A) */
  const unsigned nbf = keys_of(tb, tf, g_a);
  { unsigned wai = 0; for (unsigned i = 0; i < nbf; i++) wai += (g_a[i].key & 0xff) == 0xcb && ((g_a[i].key >> 11) & 7) == S65_CLS_INSN && !((g_a[i].key >> 16) & S65_X_IRQ);
    CHECK(nbf == 5 * 8 && wai == nbf, "bsnes vs fpga: %u keys, WAI %u (want WAI x 5 modes x 8 extras: FPGA_WAI_THREE_INTERNALS)", nbf, wai); }
  const unsigned nbm = keys_of(tb, tm, g_a);
  report("bsnes", tb, "mesence", tm, g_a, nbm);
  static const uint8_t rmw8[] = { 0x04, 0x06, 0x0c, 0x0e, 0x14, 0x16, 0x1c, 0x1e, 0x26, 0x2e, 0x36, 0x3e, 0x46, 0x4e, 0x56, 0x5e, 0x66, 0x6e, 0x76, 0x7e,
                                  0xc6, 0xce, 0xd6, 0xde, 0xe6, 0xee, 0xf6, 0xfe };
  unsigned insn = 0, var = 0, rmw = 0, wai = 0, stp = 0, varok = 0;
  for (unsigned i = 0; i < nbm; i++) {
    const unsigned op = g_a[i].key & 0xff, mode = (g_a[i].key >> 8) & 7, cls = (g_a[i].key >> 11) & 7, xs = (g_a[i].key >> 16) & 15;
    CHECK(cls == S65_CLS_INSN, "only instruction entries differ (key %08X)", g_a[i].key);
    CHECK(g_a[i].ngroups == 2 && g_a[i].group[0] == 0 && g_a[i].group[1] == 1, "two groups");
    if (xs & S65_X_IRQ) { var++; varok += (op == 0xdb || op == 0xeb); continue; }
    insn++;
    if (in((uint8_t)op, rmw8, sizeof rmw8)) { rmw++; CHECK(mode == 0, "RMW dummy write only in E mode (op %02X mode %u)", op, mode); }
    else if (op == 0xcb) wai++;
    else if (op == 0xdb) stp++;
    else CHECK(0, "op %02X mode %u is not one of mesence's overrides", op, mode);
  }
  CHECK(rmw == 28 * 8 && wai == 5 * 8 && stp == 5 * 8 && insn == 304, "instruction keys: rmw %u wai %u stp %u total %u (want 224 40 40 304)", rmw, wai, stp, insn);
  CHECK(var == 10 && varok == 10, "idleIRQ variant entries: %u (want STP and XBA x 5 modes)", var);
  { /* the RMW one is a write where bsnes idles: show it */
    const S65Shape *sb = shape65_lookup(tb, S65_KEY(0xee, 0, S65_CLS_INSN, 0), 0), *sm = shape65_lookup(tm, S65_KEY(0xee, 0, S65_CLS_INSN, 0), 0);
    char x[64], y[64]; shape65_access_string(sb, x, sizeof x); shape65_access_string(sm, y, sizeof y);
    CHECK(!strcmp(x, "FOORIW") && !strcmp(y, "FOORwW"), "INC abs E mode: bsnes %s mesence %s", x, y);
  }
  const unsigned nfm = keys_of(tf, tm, g_b);
  CHECK(same_result(g_a, nbm, g_b, nfm), "fpga vs mesence == bsnes vs mesence");
  printf("variant keys fpga vs mesence: %u (the same keys as bsnes vs mesence)\n", nfm);
  { const Shape65Table *t3[3] = { tb, tf, tm };
    const unsigned n3 = shape65_variant_keys(t3, 3, g_b, CAP);
    unsigned ok = n3 == nbm;
    for (unsigned i = 0; ok && i < n3; i++) ok = (g_b[i].key & 0xff) == 0xcb ? (g_b[i].ngroups == 3 && g_b[i].group[0] == 0 && g_b[i].group[1] == 1 && g_b[i].group[2] == 2)
                                                                           : (g_b[i].ngroups == 2 && g_b[i].group[0] == 0 && g_b[i].group[1] == 0 && g_b[i].group[2] == 1);
    CHECK(ok, "three models: bsnes and fpga one group, mesence the other; WAI three groups (FII, FIII, F)");
    printf("variant keys bsnes/fpga/mesence: %u, every one bsnes = fpga != mesence but WAI (three groups)\n", n3); }

  /* (B) */
  const Shape65Table *bf = shape65_for_pair(b, f), *fb = shape65_for_pair(f, b), *mb = shape65_for_pair(me, b), *mf = shape65_for_pair(me, f);
  CHECK(shape65_count_borrowed(mb) > 0, "mesence + bsnes timing borrows the override cycles' timing");
  { const Shape65Table *pure[3] = { tb, tf, tm }, *mixed[3] = { bf, fb, mb };
    const unsigned np = shape65_variant_keys(pure, 3, g_a, CAP), nx = shape65_variant_keys(mixed, 3, g_b, CAP);
    CHECK(same_result(g_a, np, g_b, nx), "mixed pairs (bsnes+fpga, fpga+bsnes, mesence+bsnes) == pure (bsnes, fpga, mesence)"); }
  { const unsigned n1 = keys_of(tb, mb, g_a), n2 = keys_of(bf, mf, g_b);
    CHECK(same_result(g_a, n1, g_b, n2) && n1 == nbm, "bsnes vs mesence behavior, under bsnes timing and under fpga timing: %u %u", n1, n2);
    printf("mixed pairs: mesence behavior + bsnes timing vs bsnes: %u keys; + fpga timing: %u (timing ignored)\n", n1, n2); }

  /* (C) a timing-only model: bsnes behavior, other timing */
  static const ShapeBusRule slow_bus[] = { { 0x00, 0xff, 0x0000, 0xffff, 12, 10 } };
  ShapeModel tonly = *b;
  tonly.name = "timing-only"; tonly.bus = slow_bus; tonly.nbus = 1; tonly.internal_clocks = 8; tonly.rules = f->rules; tonly.nrules = f->nrules; tonly.built = NULL;
  Shape65Table *tt = shape65_build(&tonly);
  CHECK(shape65_hash(tt) != shape65_hash(tb), "the timing-only model is a different table");
  CHECK(shape65_length(tt, S65_KEY(0xea, 1, 0, 0), 0) != shape65_length(tb, S65_KEY(0xea, 1, 0, 0), 0), "with other lengths");
  const unsigned nto = keys_of(tb, tt, g_a);
  CHECK(nto == 0, "timing-only difference flagged: %u keys", nto);
  printf("timing-only model vs bsnes: %u variant keys (hash %016llx vs %016llx)\n", nto, (unsigned long long)shape65_hash(tt), (unsigned long long)shape65_hash(tb));
  shape65_free(tt);

  /* (D) a behavior-only model: NOP in mode 1 becomes a fetch and a read */
  static const uint8_t nop[] = { 0xea };
  static const S65Override ov[] = { { "TEST_NOP_READ", "synthetic", "two cycles FI", S65_OV_BEHAVIOR, S65_OVK_REPLACE, 1u << 1, 0, nop, 1, "FR", NULL } };
  ShapeModel bonly = *b;
  bonly.name = "behavior-only"; bonly.insn_overrides = ov; bonly.n_insn_overrides = 1; bonly.built = NULL;
  Shape65Table *tbo = shape65_build(&bonly);
  const unsigned nbo = keys_of(tb, tbo, g_a);
  /* NOP is one of bsnes's idleIRQ opcodes: the replaced list has no idleIRQ cycle, so its variant entry differs too */
  unsigned only_nop = nbo == 9;
  for (unsigned i = 0; only_nop && i < 8; i++) only_nop = g_a[i].key == S65_KEY(0xea, 1, S65_CLS_INSN, 0) && g_a[i].extras == i;
  only_nop = only_nop && g_a[8].key == S65_KEY(0xea, 1, S65_CLS_INSN, S65_X_IRQ);
  CHECK(only_nop, "behavior-only difference: %u keys, want NOP mode 1 x 8 extras + its idleIRQ variant entry", nbo);
  printf("behavior-only model (NOP mode 1 replaced) vs bsnes: %u keys\n", nbo);
  shape65_free(tbo);

  if (fails) { fprintf(stderr, "shape65_variants_test: %d failures\n", fails); return 1; }
  printf("shape65_variants_test: PASS\n");
  return 0;
}

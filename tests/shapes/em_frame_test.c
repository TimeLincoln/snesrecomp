/* em_frame (refactor/em-frame, commit 1): the device cost table and the device execution-model unit, their base + override resolution, their hashes and
 * the builder. Value-agnostic: the rows below are synthetic (no model's data is read or pinned here). The identity of the S-CPU's builder with today's
 * tables is checked over every (execution model, cost model) pair of the registry: same table, same shape65 hash as a private build. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/em_frame.h"
#include "snes/em_model.h"

static int fails;
#define expect(c, m) do { if (!(c)) { fails++; fprintf(stderr, "FAIL: %s (line %d)\n", m, __LINE__); } } while (0)

typedef struct Rec { uint16_t a, b; } Rec;
static const Rec recs1[3] = { {1, 2}, {3, 4}, {5, 6} };
static const Rec recs2[3] = { {1, 2}, {3, 4}, {5, 7} };

static const DevEmRule base_rules[] = {
  { 10, EM_RK_VALUE, 7, NULL, 0, 0, "switch A", "ref a", NULL, NULL },
  { 5, EM_RK_ROWS, 0, recs1, 3, sizeof(Rec), "rows B", "ref b", NULL, NULL },
  { 20, EM_RK_VALUE, -1, NULL, 0, 0, "switch C", "ref c", NULL, NULL },
};
static const DevEmRule ov_rules[] = {
  { 10, EM_RK_VALUE, 8, NULL, 0, 0, "switch A (override)", "ref a2", NULL, NULL },   /* replaces */
  { 30, EM_RK_VALUE, 1, NULL, 0, 0, "switch D", "ref d", NULL, NULL },               /* adds */
  { 20, EM_RK_REMOVED, 0, NULL, 0, 0, "switch C gone", "ref c2", NULL, NULL },       /* removes */
};
static const DevEmRule ov2_rules[] = { { 5, EM_RK_ROWS, 0, recs2, 3, sizeof(Rec), "rows B (2)", "ref b2", NULL, NULL } };
static const DevExecUnit ubase = { EM_DEV_SCPU, "base", NULL, base_rules, 3, NULL, 0, NULL };
static const DevExecUnit uov = { EM_DEV_SCPU, "ov", &ubase, ov_rules, 3, NULL, 0, NULL };
static const DevExecUnit uov2 = { EM_DEV_SCPU, "ov2", &uov, ov2_rules, 1, NULL, 0, NULL };   /* a chain: base <- ov <- ov2 */
static const DevExecUnit unoop = { EM_DEV_SCPU, "noop", &ubase, NULL, 0, NULL, 0, NULL };

static void test_unit(void) {
  const DevEmRule *r; const DevExecUnit *from;
  expect(em_unit_find(&ubase, 10, &r, &from) && r->value == 7 && from == &ubase, "base rule found in the base");
  expect(em_unit_find(&uov, 10, &r, &from) && r->value == 8 && from == &uov, "an override replaces the base's rule and reports its holder");
  expect(em_unit_find(&uov, 5, &r, &from) && r->rows == recs1 && from == &ubase, "a rule the override does not touch comes from the base");
  expect(em_unit_find(&uov, 30, &r, &from) && r->value == 1 && from == &uov, "an override adds a rule");
  expect(!em_unit_find(&uov, 20, &r, &from), "a tombstone hides the base's rule");
  expect(em_unit_find(&ubase, 20, &r, NULL) && r->value == -1, "the base still has it");
  expect(!em_unit_find(&uov, 99, &r, &from) && !em_unit_find(NULL, 10, &r, &from), "absent ids and NULL");
  expect(em_unit_find(&uov2, 5, &r, &from) && r->rows == recs2 && from == &uov2, "a two-level chain: the nearest holder wins");
  expect(em_unit_find(&uov2, 10, &r, &from) && r->value == 8 && from == &uov, "... and the middle one is seen through");

  const DevEmRule *v[8];
  unsigned n = em_unit_resolve(&ubase, v, 8);
  expect(n == 3 && v[0]->id == 5 && v[1]->id == 10 && v[2]->id == 20, "resolve: sorted by id");
  n = em_unit_resolve(&uov, v, 8);
  expect(n == 3 && v[0]->id == 5 && v[1]->id == 10 && v[1]->value == 8 && v[2]->id == 30, "resolve: replace, add, remove applied");
  expect(em_unit_resolve(&uov, v, 2) == ~0u, "resolve: cap too small");
  expect(em_unit_resolve(&unoop, v, 8) == 3, "resolve: an empty override list shows the base");

  /* a cycle and a chain longer than EM_MAX_CHAIN are refused, not followed */
  DevExecUnit a = { EM_DEV_SCPU, "a", NULL, base_rules, 3, NULL, 0, NULL }, b = { EM_DEV_SCPU, "b", &a, NULL, 0, NULL, 0, NULL };
  a.base = &b;
  expect(em_unit_resolve(&a, v, 8) == ~0u && em_unit_hash(&a) == 0 && !em_unit_find(&a, 10, &r, NULL), "a cyclic base chain is refused");
  DevExecUnit ch[EM_MAX_CHAIN + 1];
  for (unsigned i = 0; i <= EM_MAX_CHAIN; i++) { ch[i].dev = EM_DEV_SCPU; ch[i].model = "c"; ch[i].rules = base_rules; ch[i].nrules = 3; ch[i].legacy = NULL; ch[i].base = i ? &ch[i - 1] : NULL; }
  expect(em_unit_resolve(&ch[EM_MAX_CHAIN], v, 8) == ~0u, "a chain longer than the maximum is refused");
  expect(em_unit_resolve(&ch[EM_MAX_CHAIN - 1], v, 8) == 3, "... one at the maximum is fine");
}

static void test_unit_hash(void) {
  const uint64_t hb = em_unit_hash(&ubase), ho = em_unit_hash(&uov), h2 = em_unit_hash(&uov2);
  expect(hb && ho && h2 && hb != ho && ho != h2 && hb != h2, "hashes are non-zero and differ with the resolved rows");
  expect(em_unit_hash(&unoop) == hb, "a unit with no overrides hashes as its base");
  /* the hash covers the resolved view only: names, citations, the model name and how the rows are split between base and override are not in it */
  static const DevEmRule flat[] = { { 5, EM_RK_ROWS, 0, recs1, 3, sizeof(Rec), "x", "y", NULL, NULL }, { 10, EM_RK_VALUE, 8, NULL, 0, 0, "x", "y", NULL, NULL }, { 30, EM_RK_VALUE, 1, NULL, 0, 0, "x", "y", NULL, NULL } };
  const DevExecUnit uflat = { EM_DEV_SCPU, "flat", NULL, flat, 3, NULL, 0, NULL };
  expect(em_unit_hash(&uflat) == ho, "the same visible rows hash equal however they are split between base and override, named or cited");
  static const DevEmRule shuffled[] = { { 30, EM_RK_VALUE, 1, NULL, 0, 0, "", "", NULL, NULL }, { 10, EM_RK_VALUE, 8, NULL, 0, 0, "", "", NULL, NULL }, { 5, EM_RK_ROWS, 0, recs1, 3, sizeof(Rec), "", "", NULL, NULL } };
  const DevExecUnit ush = { EM_DEV_SCPU, "sh", NULL, shuffled, 3, NULL, 0, NULL };
  expect(em_unit_hash(&ush) == ho, "the order of the rules in the array is not in the hash");
  /* every field that matters moves it */
  static const DevEmRule v1[] = { { 1, EM_RK_VALUE, 1, NULL, 0, 0, "", "", NULL, NULL } }, v2[] = { { 1, EM_RK_VALUE, 2, NULL, 0, 0, "", "", NULL, NULL } }, v3[] = { { 2, EM_RK_VALUE, 1, NULL, 0, 0, "", "", NULL, NULL } };
  const DevExecUnit a1 = { EM_DEV_SCPU, "m", NULL, v1, 1, NULL, 0, NULL }, a2 = { EM_DEV_SCPU, "m", NULL, v2, 1, NULL, 0, NULL }, a3 = { EM_DEV_SCPU, "m", NULL, v3, 1, NULL, 0, NULL },
                    a4 = { EM_DEV_SA1, "m", NULL, v1, 1, NULL, 0, NULL }, a5 = { EM_DEV_SCPU, "m", NULL, NULL, 0, NULL, 0, NULL };
  expect(em_unit_hash(&a1) != em_unit_hash(&a2) && em_unit_hash(&a1) != em_unit_hash(&a3) && em_unit_hash(&a1) != em_unit_hash(&a4) && em_unit_hash(&a1) != em_unit_hash(&a5), "value, id, device and rule count each move the hash");
  const DevExecUnit uo2 = { EM_DEV_SCPU, "ov", &ubase, (const DevEmRule[]){ { 5, EM_RK_ROWS, 0, recs2, 3, sizeof(Rec), "", "", NULL, NULL } }, 1, NULL, 0, NULL };
  expect(em_unit_hash(&uo2) != hb, "one byte of a record table moves the hash");
  static const DevEmRule rk[] = { { 1, EM_RK_ROWS, 0, recs1, 2, sizeof(Rec), "", "", NULL, NULL } };
  const DevExecUnit ur = { EM_DEV_SCPU, "m", NULL, rk, 1, NULL, 0, NULL };
  static const DevEmRule rk3[] = { { 1, EM_RK_ROWS, 0, recs1, 3, sizeof(Rec), "", "", NULL, NULL } };
  const DevExecUnit ur3 = { EM_DEV_SCPU, "m", NULL, rk3, 1, NULL, 0, NULL };
  expect(em_unit_hash(&ur) != em_unit_hash(&ur3), "the record count moves the hash");
  expect(em_unit_hash(NULL) == 0, "NULL hashes to 0");
  /* a known value pins the algorithm (FNV-1a 64 of fixed little-endian numbers): the hash of an empty unit of device 0 */
  const DevExecUnit e = { EM_DEV_SCPU, "e", NULL, NULL, 0, NULL, 0, NULL };
  uint64_t h = 0xcbf29ce484222325ull;
  for (unsigned i = 0; i < 16; i++) { h ^= 0; h *= 0x100000001b3ull; }   /* dev 0, count 0: sixteen zero bytes */
  expect(em_unit_hash(&e) == h, "the hash algorithm is FNV-1a 64 over fixed-width little-endian numbers");
}

static const DevCostRow cbase_rows[] = { { 1, 0, 6, "c1" }, { 1, 1, 8, "c2" }, { 2, 0, 12, "c3" } };
static const DevCostRow cov_rows[] = { { 1, 1, 9, "c2'" }, { 3, 0, 40, "c4" } };
static const DevCostTable cbase = { EM_DEV_DMA, "base", NULL, cbase_rows, 3, 4, 1, NULL };
static const DevCostTable cov = { EM_DEV_DMA, "ov", &cbase, cov_rows, 2, 0, 0, NULL };
static const DevCostTable cnoop = { EM_DEV_DMA, "noop", &cbase, NULL, 0, 0, 0, NULL };

static void test_cost(void) {
  const DevCostRow *r; const DevCostTable *from;
  expect(em_cost_find(&cov, 1, 1, &r, &from) && r->clocks == 9 && from == &cov, "a cost override replaces the row of its (seg, sel)");
  expect(em_cost_find(&cov, 1, 0, &r, &from) && r->clocks == 6 && from == &cbase, "other rows come from the base");
  expect(em_cost_find(&cov, 3, 0, &r, &from) && r->clocks == 40, "an override adds a row");
  expect(!em_cost_find(&cov, 3, 1, &r, &from), "(seg, sel) is the key");
  const DevCostRow *v[8];
  unsigned n = em_cost_resolve(&cov, v, 8);
  expect(n == 4 && v[0]->seg == 1 && v[0]->sel == 0 && v[1]->sel == 1 && v[1]->clocks == 9 && v[2]->seg == 2 && v[3]->seg == 3, "resolve sorted by (seg, sel) with the override applied");
  expect(em_cost_resolve(&cov, v, 3) == ~0u, "cap too small");
  const uint64_t hb = em_cost_hash(&cbase), ho = em_cost_hash(&cov);
  expect(hb && ho && hb != ho, "cost hashes differ with the resolved rows");
  expect(em_cost_hash(&cnoop) == hb, "a table with no overrides hashes as its base (the ratio is inherited)");
  static const DevCostRow flat[] = { { 3, 0, 40, "x" }, { 2, 0, 12, "x" }, { 1, 1, 9, "x" }, { 1, 0, 6, "x" } };
  const DevCostTable cflat = { EM_DEV_DMA, "flat", NULL, flat, 4, 4, 1, NULL };
  expect(em_cost_hash(&cflat) == ho, "the same resolved rows and ratio hash equal however split and ordered");
  const DevCostTable cr = { EM_DEV_DMA, "r", NULL, flat, 4, 8, 1, NULL };
  expect(em_cost_hash(&cr) != ho, "the clock ratio is in the hash");
  const DevCostTable cd = { EM_DEV_SA1, "d", NULL, flat, 4, 4, 1, NULL };
  expect(em_cost_hash(&cd) != ho, "the device is in the hash");
  static const DevCostRow one[] = { { 1, 0, 6, "" } }, two[] = { { 1, 0, 7, "" } };
  const DevCostTable c1 = { EM_DEV_DMA, "1", NULL, one, 1, 0, 0, NULL }, c2 = { EM_DEV_DMA, "2", NULL, two, 1, 0, 0, NULL };
  expect(em_cost_hash(&c1) != em_cost_hash(&c2), "a length moves the hash");
  expect(em_cost_hash(NULL) == 0, "NULL hashes to 0");
}

static unsigned s_fake_calls;
static const void *s_fake_last_eu, *s_fake_last_ct;
static const void *fake_build(const DevExecUnit *eu, const DevCostTable *ct) { s_fake_calls++; s_fake_last_eu = eu; s_fake_last_ct = ct; return &s_fake_calls; }

static void test_builder(void) {
  expect(em_builder(EM_DEV_SCPU) != NULL, "the S-CPU's builder is built in");
  expect(!em_register_builder(EM_DEV_SCPU, fake_build), "the S-CPU's builder cannot be replaced");
  expect(!em_register_builder(EM_DEV_COUNT, fake_build) && !em_register_builder(EM_DEV_PORT, NULL), "a bad device or builder is refused");
  expect(em_builder(EM_DEV_PORT) == NULL && em_build(EM_DEV_PORT, &ubase, (const DevCostTable *)&cbase) == NULL, "a device without a builder builds nothing");
  expect(em_register_builder(EM_DEV_PORT, fake_build), "a device registers its builder");
  expect(!em_register_builder(EM_DEV_PORT, fake_build), "... once");
  expect(em_build(EM_DEV_PORT, &ubase, &cbase) == &s_fake_calls && s_fake_calls == 1 && s_fake_last_eu == &ubase && s_fake_last_ct == &cbase, "the builder gets the unit and the table it is asked for (a mixed pair passes two models')");

  /* identity of the S-CPU's builder with today's tables: every (execution model, cost model) pair of the registry */
  unsigned pairs = 0;
  for (unsigned i = 0; i < shape_model_count(); i++) for (unsigned j = 0; j < shape_model_count(); j++) {
    const ShapeModel *bm = shape_model_at(i), *tm = shape_model_at(j);
    const DevExecUnit *eu = em_exec_unit(EM_DEV_SCPU, bm); const DevCostTable *ct = em_cost_table(EM_DEV_SCPU, tm);
    expect(eu && ct && eu->dev == EM_DEV_SCPU && ct->dev == EM_DEV_SCPU && !strcmp(eu->model, bm->name) && !strcmp(ct->model, tm->name), "unit and table of a model");
    const Shape65Table *t = em_build_scpu(eu, ct), *old = shape65_for_pair(bm, tm);
    expect(t && t == old, "the builder returns today's table for the pair (same pointer)");
    Shape65Table *priv = shape65_build_pair(bm, tm);
    expect(priv && t && shape65_hash(priv) == shape65_hash(t) && shape65_nkeys(priv) == shape65_nkeys(t), "... and a private rebuild has the same table hash");
    shape65_free(priv);
    pairs++;
  }
  expect(pairs >= 9, "every pair of the three builtin models was covered");
  expect(em_build_scpu(NULL, em_cost_table(EM_DEV_SCPU, shape_model_find("bsnes"))) == NULL, "NULL unit builds nothing");
}

static void test_models(void) {
  const ShapeModel *b = shape_model_find("bsnes"), *f = shape_model_find("fpga"), *m = shape_model_find("mesence");
  for (unsigned d = 0; d < EM_DEV_COUNT; d++) {
    const DevExecUnit *ub = em_exec_unit((EmDevice)d, b), *uf = em_exec_unit((EmDevice)d, f), *um = em_exec_unit((EmDevice)d, m);
    expect(ub && uf && um && ub->dev == (EmDevice)d, "a unit per device and model");
    expect(!ub->base && !uf->base && !um->base, "no engine unit has a base: every engine is a full unit (em_model.h)");
    expect(em_exec_unit((EmDevice)d, b) == ub, "pointers are stable");
    const DevCostTable *cb = em_cost_table((EmDevice)d, b), *cm = em_cost_table((EmDevice)d, m);
    expect(cb && cm && !cb->base && cm->base == cb, "the cost tables have the same shape");
    if (d == EM_DEV_SCPU) {   /* the S-CPU's data has moved (refactor/em-scpu): the overrides differ, the rows themselves are tested in em_scpu_test.c */
      expect(em_unit_hash(uf) != em_unit_hash(ub) && em_unit_hash(um) != em_unit_hash(ub) && em_cost_hash(cm) != em_cost_hash(cb), "the S-CPU's models hold overrides");
      expect(em_cost_hash(em_cost_table(EM_DEV_SCPU, f)) == em_cost_hash(cb), "fpga's S-CPU cost table is the base's (no row differs)");
    } else if (d == EM_DEV_FX3) {   /* bsnes and fpga borrow the mesence rows (stubs: equal to each other); mesence holds them */
      expect(em_unit_hash(uf) == em_unit_hash(ub) && em_unit_hash(um) != em_unit_hash(ub) && em_cost_hash(cm) == em_cost_hash(cb), "the FX3 unit: mesence holds the rows, bsnes and fpga declare the borrow");
    } else if (em_model_device((EmDevice)d)) {   /* the behavior rows of the DMA, refresh, PPU, APU and SA-1 units (the engine headers): each engine's own values; the cost tables hold no rows yet */
      expect(em_unit_hash(uf) != em_unit_hash(ub) && em_unit_hash(um) != em_unit_hash(ub) && em_cost_hash(cm) == em_cost_hash(cb), "the device's units hold the engines' own behavior rows");
    } else expect(em_unit_hash(uf) == em_unit_hash(ub) && em_cost_hash(cm) == em_cost_hash(cb), "no data has moved yet: the units hold no rules, so the hashes are equal");
  }
  expect(strcmp(em_device_name(EM_DEV_SCPU), "S-CPU") == 0 && strcmp(em_device_name((EmDevice)99), "?") == 0, "device names");
  expect(!em_exec_unit(EM_DEV_SCPU, NULL) && !em_exec_unit(EM_DEV_COUNT, b) && !em_cost_table(EM_DEV_COUNT, b), "bad arguments");
  /* a model registered by a test (not a builtin) gets bsnes as its base too */
  static ShapeModel custom;
  custom = *b; custom.name = "em_frame_test_model"; custom.built = NULL;
  expect(shape_model_register(&custom), "register a test model");
  const DevExecUnit *uc = em_exec_unit(EM_DEV_SCPU, &custom);
  expect(uc && uc->base == em_exec_unit(EM_DEV_SCPU, b) && uc->legacy == &custom, "a registered model without a unit of its own is defined by the bsnes unit and has its own legacy source");
}

int main(void) {
  test_unit(); test_unit_hash(); test_cost(); test_builder(); test_models();
  if (fails) { fprintf(stderr, "em_frame: %d failures\n", fails); return 1; }
  printf("em_frame: ok\n");
  return 0;
}

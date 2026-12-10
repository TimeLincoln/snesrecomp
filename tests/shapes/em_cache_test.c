/* em_frame (refactor/em-frame, commit 2): the per-pair cache (spec 6.7, 6.14). Entries are built once for a (execution model, cost model) pair when the pair is first
 * selected and are the same objects afterwards; each pair has its own cache; a mixed pair is its own pair. Value-agnostic: the identity of the S-CPU entries with
 * today's builder is pointer and hash equality, the builder registry is exercised with fakes. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/em_frame.h"

static int fails;
#define expect(c, m) do { if (!(c)) { fails++; fprintf(stderr, "FAIL: %s (line %d)\n", m, __LINE__); } } while (0)

static unsigned s_calls, s_fail_calls;
static const DevExecUnit *s_last_eu; static const DevCostTable *s_last_ct;
static const void *fake_build(const DevExecUnit *eu, const DevCostTable *ct) { s_calls++; s_last_eu = eu; s_last_ct = ct; return &s_calls; }
static const void *fail_build(const DevExecUnit *eu, const DevCostTable *ct) { (void)eu; (void)ct; s_fail_calls++; return NULL; }

int main(void) {
  const ShapeModel *m[3] = { shape_model_find("bsnes"), shape_model_find("fpga"), shape_model_find("mesence") };
  expect(m[0] && m[1] && m[2], "the three models");

  /* before any device but the S-CPU has a builder: one build per cache */
  const EmCache *c00 = em_cache_for(m[0], m[0]);
  expect(c00 && em_cache_builds(c00) == 1, "a cache builds the S-CPU's entries once, at its creation");
  expect(em_cache_for(m[0], m[0]) == c00 && em_cache_builds(c00) == 1, "the same pair is the same cache; nothing is rebuilt");
  expect(em_cache_scpu(c00) == shape65_for_pair(m[0], m[0]), "the S-CPU entries are today's table for the pair");

  /* a builder registered for another device: called once per pair, with the pair's unit (execution model) and table (cost model) */
  expect(em_register_builder(EM_DEV_PORT, fake_build), "register a device builder");
  const unsigned before = s_calls;
  const EmCache *cfb = em_cache_for(m[1], m[0]);   /* execution fpga, cost bsnes: a mixed pair */
  expect(cfb && s_calls == before + 1 && em_cache_builds(cfb) == 2, "a new pair builds every device with a builder, once");
  expect(s_last_eu == em_exec_unit(EM_DEV_PORT, m[1]) && s_last_ct == em_cost_table(EM_DEV_PORT, m[0]), "the builder got the execution model's unit and the cost model's table");
  expect(em_cache_for(m[1], m[0]) == cfb && s_calls == before + 1, "asking again builds nothing");
  expect(em_cache_entries(cfb, EM_DEV_PORT) == &s_calls && em_cache_entries(c00, EM_DEV_PORT) == NULL, "entries of a device exist only in caches created after its builder");
  expect(em_cache_entries(cfb, EM_DEV_MSU1) == NULL && em_cache_entries(NULL, EM_DEV_PORT) == NULL, "no builder, no entries");

  /* every pair of the registry: its own cache, entries equal to today's, the pair's models and unit/table */
  const EmCache *seen[9]; unsigned n = 0;
  for (unsigned i = 0; i < 3; i++) for (unsigned j = 0; j < 3; j++) {
    const EmCache *c = em_cache_for(m[i], m[j]);
    expect(c && em_cache_exec_model(c) == m[i] && em_cache_cost_model(c) == m[j], "the cache knows its pair");
    expect(em_cache_unit(c, EM_DEV_SCPU) == em_exec_unit(EM_DEV_SCPU, m[i]) && em_cache_cost(c, EM_DEV_SCPU) == em_cost_table(EM_DEV_SCPU, m[j]), "unit from the execution model, table from the cost model");
    expect(em_cache_scpu(c) == shape65_for_pair(m[i], m[j]), "S-CPU entries: the pointer of today's builder");
    Shape65Table *priv = shape65_build_pair(m[i], m[j]);
    expect(priv && shape65_hash(priv) == shape65_hash(em_cache_scpu(c)), "S-CPU entries: the table hash of a private rebuild");
    shape65_free(priv);
    for (unsigned k = 0; k < n; k++) expect(seen[k] != c, "each pair has its own cache");
    seen[n++] = c;
  }
  expect(em_cache_for(m[1], m[0]) == cfb, "the mixed pair is the same cache as before");
  expect(em_cache_for(m[0], m[1]) != cfb, "(execution, cost) is ordered: (bsnes, fpga) is another pair than (fpga, bsnes)");

  char buf[128];
  em_cache_describe(em_cache_for(m[2], m[1]), buf, sizeof buf);
  expect(!strcmp(buf, "execution model mesence, cost model fpga"), "the run line's text");
  expect(em_cache_for(NULL, m[0]) == NULL && em_cache_for(m[0], NULL) == NULL && em_cache_builds(NULL) == 0 && em_cache_scpu(NULL) == NULL, "bad arguments");

  /* a builder that fails: the pair is not cached (it would hand out a half-built set), every later ask fails the same way */
  expect(em_register_builder(EM_DEV_MSU1, fail_build), "register a failing builder");
  static ShapeModel custom;
  custom = *m[0]; custom.name = "em_cache_test_model"; custom.built = NULL;
  expect(shape_model_register(&custom), "register a test model");
  expect(em_cache_for(&custom, &custom) == NULL && em_cache_for(&custom, &custom) == NULL && s_fail_calls == 2, "a failed build is not cached");
  expect(em_cache_for(m[0], m[0]) == c00, "caches built before are untouched");
  if (fails) { fprintf(stderr, "em_cache: %d failures\n", fails); return 1; }
  printf("em_cache: ok\n");
  return 0;
}

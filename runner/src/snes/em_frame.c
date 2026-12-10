/* See em_frame.h. */
#include "em_frame.h"
#include "em_resolve.h"
#include "em_scpu.h"
#include "em_devices.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *const k_dev_names[EM_DEV_COUNT] = { "S-CPU", "DMA", "refresh", "PPU", "APU", "SA-1", "Super FX", "Cx4", "DSP-1", "S-DD1", "MSU-1", "FX3", "port" };
const char *em_device_name(EmDevice d) { return (unsigned)d < EM_DEV_COUNT ? k_dev_names[d] : "?"; }

/* ---- hashing: FNV-1a 64 over bytes; numbers as 8 little-endian bytes so the hash does not depend on the host ---- */
#define FNV0 0xcbf29ce484222325ull
static uint64_t h_bytes(uint64_t h, const void *p, size_t n) {
  const uint8_t *b = p;
  for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 0x100000001b3ull; }
  return h;
}
static uint64_t h_num(uint64_t h, uint64_t v) {
  for (unsigned i = 0; i < 8; i++) { h ^= (v >> (8 * i)) & 0xff; h *= 0x100000001b3ull; }
  return h;
}

int em_unit_find(const DevExecUnit *u, uint32_t id, const DevEmRule **rule, const DevExecUnit **from) { return emr_unit_find(u, id, rule, from); }

unsigned em_unit_resolve(const DevExecUnit *u, const DevEmRule **out, unsigned cap) { return emr_unit_resolve(u, out, cap); }

uint64_t em_unit_hash(const DevExecUnit *u) {
  const DevExecUnit *ch[EM_MAX_CHAIN];
  const unsigned n = u ? emr_unit_chain(u, ch) : 0;
  if (!n) return 0;
  unsigned total = 0;
  for (unsigned i = 0; i < n; i++) total += ch[i]->nrules;
  const DevEmRule **v = malloc((total ? total : 1) * sizeof *v);
  if (!v) return 0;
  const unsigned k = em_unit_resolve(u, v, total);
  uint64_t h = h_num(FNV0, (uint64_t)u->dev);
  h = h_num(h, k);
  for (unsigned i = 0; i < k && k != ~0u; i++) {
    const DevEmRule *r = v[i];
    h = h_num(h, r->id); h = h_num(h, r->kind); h = h_num(h, (uint64_t)r->value);
    h = h_num(h, r->nrows); h = h_num(h, r->rowsize);
    if (r->rows && r->nrows && r->rowsize) h = h_bytes(h, r->rows, (size_t)r->nrows * r->rowsize);
  }
  free(v);
  return k == ~0u ? 0 : h;
}

int em_cost_find(const DevCostTable *t, uint32_t seg, uint32_t sel, const DevCostRow **row, const DevCostTable **from) { return emr_cost_find(t, seg, sel, row, from); }
unsigned em_cost_resolve(const DevCostTable *t, const DevCostRow **out, unsigned cap) { return emr_cost_resolve(t, out, cap); }
uint64_t em_cost_hash(const DevCostTable *t) {
  const DevCostTable *ch[EM_MAX_CHAIN];
  const unsigned n = t ? emr_cost_chain(t, ch) : 0;
  if (!n) return 0;
  unsigned total = 0;
  for (unsigned i = 0; i < n; i++) total += ch[i]->nrows;
  const DevCostRow **v = malloc((total ? total : 1) * sizeof *v);
  if (!v) return 0;
  const unsigned k = em_cost_resolve(t, v, total);
  uint32_t rn = 0, rd = 0;
  for (unsigned i = 0; i < n; i++) if (ch[i]->ratio_num || ch[i]->ratio_den) { rn = ch[i]->ratio_num; rd = ch[i]->ratio_den; break; }
  uint64_t h = h_num(FNV0, (uint64_t)t->dev);
  h = h_num(h, rn); h = h_num(h, rd); h = h_num(h, k);
  for (unsigned i = 0; i < k && k != ~0u; i++) { h = h_num(h, v[i]->seg); h = h_num(h, v[i]->sel); h = h_num(h, v[i]->clocks); }
  free(v);
  return k == ~0u ? 0 : h;
}

/* ---- the builders ---- */
/* The unit states three facts of the shared sequences (em_scpu.h) that shape65.c's probe-built base must still have; the table is built from the model descriptors
 * whose S-CPU fields are the resolved view of the unit and cost table (shape_models_builtin.c), the cut rules and stopped-step rows of the COST model's unit as today's
 * mixed pairs have them (spec 6.6 moves that at the re-pin step). */
const Shape65Table *em_build_scpu(const DevExecUnit *eu, const DevCostTable *ct) {
  if (!eu || !ct || !eu->legacy || !ct->legacy) return NULL;
  const DevEmRule *r;
  if (!em_unit_find(eu, SCPU_R_SEQ_PROBE, &r, NULL) || r->value != 1 || !em_unit_find(eu, SCPU_R_EXTRAS, &r, NULL) || r->value != (S65_X_DL | S65_X_CROSS | S65_X_TAKEN) ||
      !em_unit_find(eu, SCPU_R_IDLE_IRQ_EXTRA, &r, NULL) || r->value != S65_X_IRQ) return NULL;
  return shape65_for_pair(eu->legacy, ct->legacy);
}
static const void *build_scpu(const DevExecUnit *eu, const DevCostTable *ct) { return em_build_scpu(eu, ct); }
static EmBuildFn s_builders[EM_DEV_COUNT] = { build_scpu };
int em_register_builder(EmDevice dev, EmBuildFn fn) {
  if ((unsigned)dev >= EM_DEV_COUNT || dev == EM_DEV_SCPU || !fn || s_builders[dev]) return 0;
  s_builders[dev] = fn;
  return 1;
}
EmBuildFn em_builder(EmDevice dev) { return (unsigned)dev < EM_DEV_COUNT ? s_builders[dev] : NULL; }
const void *em_build(EmDevice dev, const DevExecUnit *eu, const DevCostTable *ct) {
  const EmBuildFn f = em_builder(dev);
  return f ? f(eu, ct) : NULL;
}

/* ---- the units and tables of the registered models ---- */
#define MAX_SLOTS 16
static const ShapeModel *s_slot_model[MAX_SLOTS];
static DevExecUnit s_unit[MAX_SLOTS][EM_DEV_COUNT];
static DevCostTable s_cost[MAX_SLOTS][EM_DEV_COUNT];
static unsigned s_nslots;
static int slot_of(const ShapeModel *m) {
  for (unsigned i = 0; i < s_nslots; i++) if (s_slot_model[i] == m) return (int)i;
  if (s_nslots == MAX_SLOTS) return -1;
  const unsigned i = s_nslots++;
  const ShapeModel *base = shape_model_find("bsnes");
  s_slot_model[i] = m;
  for (unsigned d = 0; d < EM_DEV_COUNT; d++) {
    s_unit[i][d].dev = (EmDevice)d; s_unit[i][d].model = m->name; s_unit[i][d].legacy = m;
    s_cost[i][d].dev = (EmDevice)d; s_cost[i][d].model = m->name; s_cost[i][d].legacy = m;
  }
  /* the bsnes definitions are the bases: filled for the bsnes slot first, the others point at them */
  {   /* the S-CPU's rows of a built-in model (em_scpu.h): its own, the base chain is wired below */
    const DevExecUnit *du = em_scpu_unit_for(m->name); const DevCostTable *dc = em_scpu_cost_for(m->name);
    if (du) { s_unit[i][EM_DEV_SCPU].rules = du->rules; s_unit[i][EM_DEV_SCPU].nrules = du->nrules; }
    for (unsigned d = 0; d < EM_DEV_COUNT; d++) {   /* the other devices' behavior rows (em_devices.h) */
      const DevExecUnit *dv = em_dev_unit_for((EmDevice)d, m->name);
      if (dv) { s_unit[i][d].rules = dv->rules; s_unit[i][d].nrules = dv->nrules; }
    }
    if (dc) { s_cost[i][EM_DEV_SCPU].rows = dc->rows; s_cost[i][EM_DEV_SCPU].nrows = dc->nrows; }
  }
  for (unsigned d = 0; d < EM_DEV_COUNT && base && m != base; d++) {
    const int b = slot_of(base);
    if (b < 0) break;
    s_cost[i][d].base = &s_cost[b][d];   /* the cost tables keep the bsnes base */
    /* the execution-model units of the built-in engines are full (em_model.h): no base. A model registered without a unit of its own (a test's copy of a descriptor) is defined by the bsnes unit. */
    if (!em_scpu_unit_for(m->name)) s_unit[i][d].base = &s_unit[b][d];
  }
  return (int)i;
}
const DevExecUnit *em_exec_unit(EmDevice dev, const ShapeModel *m) {
  if (!m || (unsigned)dev >= EM_DEV_COUNT) return NULL;
  const int i = slot_of(m);
  return i < 0 ? NULL : &s_unit[i][dev];
}
const DevCostTable *em_cost_table(EmDevice dev, const ShapeModel *m) {
  if (!m || (unsigned)dev >= EM_DEV_COUNT) return NULL;
  const int i = slot_of(m);
  return i < 0 ? NULL : &s_cost[i][dev];
}

/* ---- the per-pair cache ---- */
struct EmCache {
  const ShapeModel *exec, *cost;
  const DevExecUnit *unit[EM_DEV_COUNT];
  const DevCostTable *table[EM_DEV_COUNT];
  const void *entries[EM_DEV_COUNT];
  unsigned builds;
};
#define MAX_CACHES 32
static EmCache s_cache[MAX_CACHES];
static unsigned s_ncache;

const EmCache *em_cache_for(const ShapeModel *exec, const ShapeModel *cost) {
  if (!exec || !cost) return NULL;
  for (unsigned i = 0; i < s_ncache; i++) if (s_cache[i].exec == exec && s_cache[i].cost == cost) return &s_cache[i];
  if (s_ncache == MAX_CACHES) return NULL;
  EmCache *c = &s_cache[s_ncache];
  memset(c, 0, sizeof *c);
  c->exec = exec; c->cost = cost;
  for (unsigned d = 0; d < EM_DEV_COUNT; d++) {
    c->unit[d] = em_exec_unit((EmDevice)d, exec);
    c->table[d] = em_cost_table((EmDevice)d, cost);
    if (!c->unit[d] || !c->table[d]) return NULL;
  }
  for (unsigned d = 0; d < EM_DEV_COUNT; d++) {
    if (!em_builder((EmDevice)d)) continue;
    c->entries[d] = em_build((EmDevice)d, c->unit[d], c->table[d]);
    c->builds++;
    if (!c->entries[d]) return NULL;   /* the cache is not kept: the pair could not be built */
  }
  s_ncache++;
  return c;
}
const ShapeModel *em_cache_exec_model(const EmCache *c) { return c ? c->exec : NULL; }
const ShapeModel *em_cache_cost_model(const EmCache *c) { return c ? c->cost : NULL; }
const DevExecUnit *em_cache_unit(const EmCache *c, EmDevice dev) { return c && (unsigned)dev < EM_DEV_COUNT ? c->unit[dev] : NULL; }
const DevCostTable *em_cache_cost(const EmCache *c, EmDevice dev) { return c && (unsigned)dev < EM_DEV_COUNT ? c->table[dev] : NULL; }
const void *em_cache_entries(const EmCache *c, EmDevice dev) { return c && (unsigned)dev < EM_DEV_COUNT ? c->entries[dev] : NULL; }
const Shape65Table *em_cache_scpu(const EmCache *c) { return em_cache_entries(c, EM_DEV_SCPU); }
unsigned em_cache_builds(const EmCache *c) { return c ? c->builds : 0; }
int em_cache_describe(const EmCache *c, char *buf, size_t n) {
  if (!c) return snprintf(buf, n, "execution model ?, cost model ?");
  return snprintf(buf, n, "execution model %s, cost model %s", c->exec->name, c->cost->name);
}

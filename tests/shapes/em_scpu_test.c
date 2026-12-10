/* em_scpu (refactor/em-scpu): the S-CPU's cost table and execution-model unit (runner/src/snes/em_scpu.h) are the definition of the model descriptors' S-CPU fields.
 * Oracle: the hand-written descriptors the data moved from (copied below, citations dropped), kept here until the merge after the re-pin step (restructure-plan.md step (c)).
 * Value-agnostic about the model rows' meaning: it checks that the RESOLVED VIEW of the unit and table equals the old tables, for every (execution model, cost model) pair of
 * bsnes, fpga and mesence (9 pairs): the bus clocks of every bank x page x MEMSEL, every dense key x extras (cycle list, used, stop, borrowed, length, edge rows), the exact
 * edges on random cycle lengths, the table hash; and that a row equal to the base is not an override. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/em_scpu.h"
#include "snes/em_frame.h"

static int fails;
#define expect(c, m) do { if (!(c)) { if (fails++ < 40) fprintf(stderr, "FAIL: %s (line %d)\n", m, __LINE__); } } while (0)
#define EV_HDMA QM_EVENT_HALT_HDMA
#define EV_REF QM_EVENT_HALT_REFRESH
#define EV_DMA QM_EVENT_HALT_DMA

static const ShapeBusRule o_bus[] = {
  { 0x40, 0x7f, 0x0000, 0xffff, 8, 8 }, { 0xc0, 0xff, 0x0000, 0xffff, 8, 6 }, { 0x00, 0x3f, 0x8000, 0xffff, 8, 8 }, { 0x80, 0xbf, 0x8000, 0xffff, 8, 6 }, { 0x00, 0xbf, 0x0000, 0x1fff, 8, 8 },
  { 0x00, 0xbf, 0x2000, 0x3fff, 6, 6 }, { 0x00, 0xbf, 0x4000, 0x41ff, 12, 12 }, { 0x00, 0xbf, 0x4200, 0x5fff, 6, 6 }, { 0x00, 0xbf, 0x6000, 0x7fff, 8, 8 },
};
static const ShapeCutRule o_bsnes_rules[] = {
  { EV_HDMA, SHP_CHK_END | SHP_CHK_READ_PRE, 1, "" }, { EV_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY, 1, "" }, { EV_REF, SHP_CHK_END | SHP_CHK_READ_PRE | SHP_LAND_BEFORE_WRITE, 0, "" },
  { QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0), 0, "" }, { QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0), 0, "" },
};
static const ShapeCutRule o_fpga_rules[] = {
  { EV_HDMA, SHP_CHK_START_PLUS(3), 1, "" }, { EV_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY, 1, "" }, { EV_REF, SHP_CHK_END, 0, "" },
  { QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(4), 0, "" }, { QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(-1), 0, "" },
};
static const ShapeCutRule o_mesence_rules[] = {
  { QM_EVENT_HALT_HDMA, SHP_CHK_END | SHP_LOCKS_START, 1, "" }, { QM_EVENT_HALT_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY | SHP_LOCKS_START, 1, "" },
  { QM_EVENT_HALT_REFRESH, SHP_CHK_ANY2 | SHP_LAND_BEFORE_WRITE, 0, "" },
  { QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0) | SHP_LOCK_SUPPRESS, 0, "" },
  { QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE_CYCLES(0) | SHP_LOCK_DEFER, 0, "" },
  { QM_EVENT_NMI_ENABLE, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE_CYCLES(1) | SHP_LOCK_DEFER, 0, "" },
};
static const uint8_t o_rmw8[] = { 0x04, 0x06, 0x0c, 0x0e, 0x14, 0x16, 0x1c, 0x1e, 0x26, 0x2e, 0x36, 0x3e, 0x46, 0x4e, 0x56, 0x5e, 0x66, 0x6e, 0x76, 0x7e, 0xc6, 0xce, 0xd6, 0xde, 0xe6, 0xee, 0xf6, 0xfe };
static const uint8_t o_wai[] = { 0xcb }, o_stp[] = { 0xdb }, o_stp_xba[] = { 0xdb, 0xeb };
static const S65Override o_fpga_insn[] = {
  { "FPGA_WAI_THREE_INTERNALS", "", "", S65_OV_BEHAVIOR, S65_OVK_REPLACE, 0x1f, 0, o_wai, sizeof o_wai, "FIII", NULL },
};
static const S65Override o_mesence_insn[] = {
  { "rmw_e_internal: DUMMY_WRITE", "", "", S65_OV_BEHAVIOR, S65_OVK_DUMMY_WRITE, 1u << 0, 0, o_rmw8, sizeof o_rmw8, NULL, NULL },
  { "MESENCE_WAI_ONE_FETCH", "", "", S65_OV_BEHAVIOR, S65_OVK_REPLACE, 0x1f, 0, o_wai, sizeof o_wai, "F", NULL },
  { "MESENCE_STP_FETCH_IDLE", "", "", S65_OV_BEHAVIOR, S65_OVK_REPLACE, 0x1f, 0, o_stp, sizeof o_stp, "FI", NULL },
  { "MESENCE_STP_XBA_IDLE_IRQ", "", "", S65_OV_BEHAVIOR, S65_OVK_IRQ_IDLE_AT, 0x1f, 1, o_stp_xba, sizeof o_stp_xba, NULL, "x" },
};

/* the old descriptor of a model: the registered one with its S-CPU fields set from the literals above */
static ShapeModel old_model(const ShapeModel *m) {
  ShapeModel o = *m; o.built = NULL;
  o.bus = o_bus; o.nbus = sizeof o_bus / sizeof o_bus[0]; o.internal_clocks = 6;
  o.insn_overrides = NULL; o.n_insn_overrides = 0; o.dummy_write_starts = 0; o.stop_clocks = 0; o.stop_blocked = 0;
  if (!strcmp(m->name, "bsnes")) { o.rules = o_bsnes_rules; o.nrules = sizeof o_bsnes_rules / sizeof o_bsnes_rules[0]; }
  else if (!strcmp(m->name, "fpga")) { o.rules = o_fpga_rules; o.nrules = sizeof o_fpga_rules / sizeof o_fpga_rules[0]; o.insn_overrides = o_fpga_insn; o.n_insn_overrides = 1; }
  else {
    o.rules = o_mesence_rules; o.nrules = sizeof o_mesence_rules / sizeof o_mesence_rules[0]; o.insn_overrides = o_mesence_insn; o.n_insn_overrides = 4;
    o.dummy_write_starts = 2; o.stop_clocks = 4; o.stop_blocked = QM_EVENT_BIT(QM_EVENT_HALT_HDMA) | QM_EVENT_BIT(QM_EVENT_HALT_DMA);
  }
  return o;
}

static int same_keys(const Shape65Table *a, const Shape65Table *b, uint32_t seed) {
  int ok = 1; unsigned nk = 0;
  for (unsigned cls = 0; cls < S65_CLS_COUNT; cls++) for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) for (unsigned xs = 0; xs < 16; xs++) {
    if (cls != S65_CLS_INSN && op) continue;
    const uint32_t key = S65_KEY(op, mode, cls, 0);
    const S65Shape *x = shape65_lookup(a, key, xs), *y = shape65_lookup(b, key, xs);
    if (!x != !y) { ok = 0; continue; }
    if (!x) continue;
    nk++;
    unsigned n1, n2; const QmEdge *e1 = shape65_edges(a, key, xs, &n1), *e2 = shape65_edges(b, key, xs, &n2);
    if (x->sh.n != y->sh.n || memcmp(x->sh.c, y->sh.c, sizeof(AotCycle) * x->sh.n) || x->used != y->used || x->stop != y->stop || x->borrowed != y->borrowed ||
        n1 != n2 || shape65_length(a, key, xs) != shape65_length(b, key, xs) || shape65_internal_clocks(a, key, xs) != shape65_internal_clocks(b, key, xs) ||
        shape65_extras_mask(a, op, mode) != shape65_extras_mask(b, op, mode)) ok = 0;
    for (unsigned e = 0; n1 == n2 && e < n1; e++) if (e1[e].offset != e2[e].offset || e1[e].cut_mask != e2[e].cut_mask || e1[e].back != e2[e].back || e1[e].flags != e2[e].flags) ok = 0;
    /* the exact edges on random cycle lengths */
    uint8_t len[AOT_SHAPE_MAX_CYCLES];
    for (unsigned t = 0; t < 2; t++) {
      for (unsigned i = 0; i < x->sh.n; i++) { seed = seed * 1664525u + 1013904223u; len[i] = (uint8_t)(6 + 2 * ((seed >> 16) % 4)); }
      QmEdge r1[256], r2[256]; uint32_t l1 = 0, l2 = 0;
      const unsigned c1 = shape65_edges_at(a, key, xs, len, r1, 256, &l1), c2 = shape65_edges_at(b, key, xs, len, r2, 256, &l2);
      if (c1 != c2 || l1 != l2) ok = 0;
      for (unsigned e = 0; c1 == c2 && c1 != ~0u && e < c1; e++) if (r1[e].offset != r2[e].offset || r1[e].cut_mask != r2[e].cut_mask || r1[e].back != r2[e].back || r1[e].flags != r2[e].flags) ok = 0;
    }
  }
  return ok && nk > 1000;
}

int main(void) {
  const ShapeModel *m[3] = { shape_model_find("bsnes"), shape_model_find("fpga"), shape_model_find("mesence") };
  expect(m[0] && m[1] && m[2], "the three models");
  ShapeModel o[3];
  for (unsigned i = 0; i < 3; i++) o[i] = old_model(m[i]);

  /* the descriptors' S-CPU fields are the unit's and table's resolved view = the old fields */
  for (unsigned i = 0; i < 3; i++) {
    expect(m[i]->nbus == o[i].nbus && !memcmp(m[i]->bus, o[i].bus, o[i].nbus * sizeof o[i].bus[0]), "bus rows");
    expect(m[i]->internal_clocks == o[i].internal_clocks && m[i]->stop_clocks == o[i].stop_clocks && m[i]->stop_blocked == o[i].stop_blocked && m[i]->dummy_write_starts == o[i].dummy_write_starts, "scalars");
    expect(m[i]->nrules == o[i].nrules, "cut rule count");
    for (unsigned r = 0; r < o[i].nrules && r < m[i]->nrules; r++)
      expect(m[i]->rules[r].event_kind == o[i].rules[r].event_kind && m[i]->rules[r].checks == o[i].rules[r].checks && m[i]->rules[r].lag == o[i].rules[r].lag && m[i]->rules[r].source && *m[i]->rules[r].source, "cut rules in order, each with its citation");
    expect(m[i]->n_insn_overrides == o[i].n_insn_overrides, "override count");
    for (unsigned r = 0; r < o[i].n_insn_overrides && r < m[i]->n_insn_overrides; r++) {
      const S65Override *a = &m[i]->insn_overrides[r], *b = &o[i].insn_overrides[r];
      expect(!strcmp(a->name, b->name) && a->axis == b->axis && a->kind == b->kind && a->modes == b->modes && a->cycle == b->cycle && a->nops == b->nops && !memcmp(a->ops, b->ops, b->nops) &&
             ((a->kinds == NULL) == (b->kinds == NULL)) && (!a->kinds || !strcmp(a->kinds, b->kinds)) && ((a->needs == NULL) == (b->needs == NULL)) && a->cite && a->bsnes, "override rows and their documentation");
    }
  }
  /* the bus clocks of every bank x page x MEMSEL */
  for (unsigned i = 0; i < 3; i++) for (unsigned ms = 0; ms < 2; ms++) for (uint32_t bank = 0; bank < 256; bank++) for (uint32_t pg = 0; pg < 256; pg++) {
    const uint32_t a = bank << 16 | pg << 8 | (pg * 7 & 0xff);
    if (shape_bus_clocks(m[i], a, (int)ms) != shape_bus_clocks(&o[i], a, (int)ms)) { expect(0, "shape_bus_clocks differs"); i = 3; ms = 2; break; }
  }
  /* every pair: the cache's table is the old descriptors' table */
  for (unsigned i = 0; i < 3; i++) for (unsigned j = 0; j < 3; j++) {
    const Shape65Table *now = em_cache_scpu(em_cache_for(m[i], m[j]));
    Shape65Table *was = shape65_build_pair(&o[i], &o[j]);
    expect(now && was && shape65_hash(now) == shape65_hash(was), "the pair's table hash equals the old descriptors'");
    expect(now && was && shape65_nkeys(now) == shape65_nkeys(was), "key count");
    expect(now && was && same_keys(now, was, 12345u + 31u * i + j), "every dense key x extras: cycle list, used, stop, borrowed, length, edges; exact edges on random lengths");
    expect(now && was && shape65_count_borrowed(now) == shape65_count_borrowed(was), "borrowed entries");
    shape65_free(was);
  }

  /* structure: bsnes is the base, an override is a row that differs, the override counts */
  const DevExecUnit *ub = em_exec_unit(EM_DEV_SCPU, m[0]), *uf = em_exec_unit(EM_DEV_SCPU, m[1]), *um = em_exec_unit(EM_DEV_SCPU, m[2]);
  const DevCostTable *cb = em_cost_table(EM_DEV_SCPU, m[0]), *cf = em_cost_table(EM_DEV_SCPU, m[1]), *cm = em_cost_table(EM_DEV_SCPU, m[2]);
  expect(!ub->base && uf->base == ub && um->base == ub && !cb->base && cf->base == cb && cm->base == cb, "bsnes is the base");
  expect(ub->nrules == 8 + 14 && uf->nrules == 6 && um->nrules == 11 + 6, "unit rows: bsnes 8 (3 facts, 5 cut rules) + 14 instruction-behavior rows (3 R1, 3 R2, 4 + 4 switches), fpga 5 overrides + plb_e_pull, mesence 11 + 6 overrides (the dummy-write override is derived from rmw_e_internal)");
  expect(cb->nrows == 37 && cf->nrows == 0 && cm->nrows == 1, "cost rows: the bus map (4 per entry x 9) and the idle step; fpga none; mesence the stopped step");
  for (unsigned r = 0; r < uf->nrules; r++) {
    const DevEmRule *x = &uf->rules[r], *base = NULL;
    expect(!(x->id >= SCPU_R_CUT && x->id < SCPU_R_CUT_END && em_unit_find(ub, x->id, &base, NULL) && base->value == x->value), "a fpga cut rule equal to bsnes's is not an override");
  }
  for (unsigned r = 0; r < um->nrules; r++) {
    const DevEmRule *x = &um->rules[r], *base = NULL;
    expect(!(em_unit_find(ub, x->id, &base, NULL) && base->kind == x->kind && base->value == x->value && base->nrows == x->nrows), "a mesence rule equal to bsnes's is not an override");
  }
  const DevEmRule *r;
  expect(em_unit_find(um, SCPU_R_DUMMY_WRITE_STARTS, &r, NULL) && r->value == 2 && !em_unit_find(ub, SCPU_R_DUMMY_WRITE_STARTS, &r, NULL), "dummy_write_starts: mesence only");
  expect(em_unit_hash(ub) && em_unit_hash(uf) != em_unit_hash(ub) && em_unit_hash(um) != em_unit_hash(uf) && em_cost_hash(cm) != em_cost_hash(cb) && em_cost_hash(cf) == em_cost_hash(cb), "hashes tell the models apart");
  /* the bus-timing view is the same rows */
  const DevCostRow *row;
  for (unsigned s = 0; s < 9; s++) {
    expect(em_cost_find(cb, SCPU_SEG_BUS_SLOW, s, &row, NULL) && row->clocks == o_bus[s].slow && em_cost_find(cb, SCPU_SEG_BUS_FAST, s, &row, NULL) && row->clocks == o_bus[s].fast, "bus clocks of row s");
    expect(em_cost_find(cb, SCPU_SEG_BUS_BANKS, s, &row, NULL) && row->clocks == (uint32_t)(o_bus[s].bank_lo << 8 | o_bus[s].bank_hi) && em_cost_find(cb, SCPU_SEG_BUS_ADDR, s, &row, NULL) && row->clocks == ((uint32_t)o_bus[s].adr_lo << 16 | o_bus[s].adr_hi), "bus ranges of row s");
  }
  if (fails) { fprintf(stderr, "em_scpu: %d failures\n", fails); return 1; }
  printf("em_scpu: ok\n");
  return 0;
}

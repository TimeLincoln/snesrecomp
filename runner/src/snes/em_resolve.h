/* em_resolve: the base + override resolution of the device cost tables and execution-model units (em_frame.h), as header-inline code so that the model
 * descriptors (shape_models_builtin.c) and the bus-timing view (shapes/bus_timing.c) can read their rows without linking em_frame.c. em_frame.c's public
 * em_unit_find / em_unit_resolve / em_cost_find / em_cost_resolve are these. */
#ifndef SNES_EM_RESOLVE_H
#define SNES_EM_RESOLVE_H
#include <stdint.h>
#include <stdlib.h>
#include "em_frame.h"

/* ---- the chain: unit -> base -> base ..., nearest first; 0 on a chain longer than EM_MAX_CHAIN (a cycle included) ---- */
static inline unsigned emr_unit_chain(const DevExecUnit *u, const DevExecUnit **chain) {
  unsigned n = 0;
  for (; u; u = u->base) { if (n == EM_MAX_CHAIN) return 0; chain[n++] = u; }
  return n;
}
static inline unsigned emr_cost_chain(const DevCostTable *t, const DevCostTable **chain) {
  unsigned n = 0;
  for (; t; t = t->base) { if (n == EM_MAX_CHAIN) return 0; chain[n++] = t; }
  return n;
}

static inline int emr_unit_find(const DevExecUnit *u, uint32_t id, const DevEmRule **rule, const DevExecUnit **from) {
  const DevExecUnit *ch[EM_MAX_CHAIN];
  const unsigned n = u ? emr_unit_chain(u, ch) : 0;
  for (unsigned i = 0; i < n; i++)
    for (unsigned r = 0; r < ch[i]->nrules; r++)
      if (ch[i]->rules[r].id == id) {
        if (ch[i]->rules[r].kind == EM_RK_REMOVED) return 0;
        if (rule) *rule = &ch[i]->rules[r];
        if (from) *from = ch[i];
        return 1;
      }
  return 0;
}

static inline int emr_rule_cmp(const void *a, const void *b) {
  const uint32_t x = (*(const DevEmRule *const *)a)->id, y = (*(const DevEmRule *const *)b)->id;
  return x < y ? -1 : x > y;
}
static inline unsigned emr_unit_resolve(const DevExecUnit *u, const DevEmRule **out, unsigned cap) {
  const DevExecUnit *ch[EM_MAX_CHAIN];
  const unsigned n = u ? emr_unit_chain(u, ch) : 0;
  if (!n) return u ? ~0u : 0;
  unsigned k = 0;
  /* nearest first: a rule is taken when no nearer unit holds its id (a tombstone included: it hides the base's) */
  for (unsigned i = 0; i < n; i++)
    for (unsigned r = 0; r < ch[i]->nrules; r++) {
      const DevEmRule *ru = &ch[i]->rules[r];
      int hidden = 0;
      for (unsigned j = 0; j < i && !hidden; j++)
        for (unsigned q = 0; q < ch[j]->nrules; q++) if (ch[j]->rules[q].id == ru->id) { hidden = 1; break; }
      for (unsigned q = 0; q < r && !hidden; q++) if (ch[i]->rules[q].id == ru->id) hidden = 1;   /* a duplicate id inside one unit: the first wins */
      if (hidden || ru->kind == EM_RK_REMOVED) continue;
      if (k >= cap) return ~0u;
      out[k++] = ru;
    }
  qsort(out, k, sizeof out[0], emr_rule_cmp);
  return k;
}

/* ---- the cost table: the same, keyed by (seg, sel); the ratio is the nearest table's that sets one ---- */
static inline int emr_cost_find(const DevCostTable *t, uint32_t seg, uint32_t sel, const DevCostRow **row, const DevCostTable **from) {
  const DevCostTable *ch[EM_MAX_CHAIN];
  const unsigned n = t ? emr_cost_chain(t, ch) : 0;
  for (unsigned i = 0; i < n; i++)
    for (unsigned r = 0; r < ch[i]->nrows; r++)
      if (ch[i]->rows[r].seg == seg && ch[i]->rows[r].sel == sel) {
        if (row) *row = &ch[i]->rows[r];
        if (from) *from = ch[i];
        return 1;
      }
  return 0;
}
static inline int emr_row_cmp(const void *a, const void *b) {
  const DevCostRow *x = *(const DevCostRow *const *)a, *y = *(const DevCostRow *const *)b;
  if (x->seg != y->seg) return x->seg < y->seg ? -1 : 1;
  return x->sel < y->sel ? -1 : x->sel > y->sel;
}
static inline unsigned emr_cost_resolve(const DevCostTable *t, const DevCostRow **out, unsigned cap) {
  const DevCostTable *ch[EM_MAX_CHAIN];
  const unsigned n = t ? emr_cost_chain(t, ch) : 0;
  if (!n) return t ? ~0u : 0;
  unsigned k = 0;
  for (unsigned i = 0; i < n; i++)
    for (unsigned r = 0; r < ch[i]->nrows; r++) {
      const DevCostRow *ru = &ch[i]->rows[r];
      int hidden = 0;
      for (unsigned j = 0; j < i && !hidden; j++)
        for (unsigned q = 0; q < ch[j]->nrows; q++) if (ch[j]->rows[q].seg == ru->seg && ch[j]->rows[q].sel == ru->sel) { hidden = 1; break; }
      for (unsigned q = 0; q < r && !hidden; q++) if (ch[i]->rows[q].seg == ru->seg && ch[i]->rows[q].sel == ru->sel) hidden = 1;
      if (hidden) continue;
      if (k >= cap) return ~0u;
      out[k++] = ru;
    }
  qsort(out, k, sizeof out[0], emr_row_cmp);
  return k;
}

#endif

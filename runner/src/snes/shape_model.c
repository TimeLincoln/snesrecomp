#include "shape_model.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_MODELS 16
static ShapeModel *s_models[MAX_MODELS];
static unsigned s_nmodels;
static const char *s_selected;
static int s_builtins;

int shape_model_register(ShapeModel *m) {
  for (unsigned i = 0; i < s_nmodels; i++) if (!strcmp(s_models[i]->name, m->name)) return 0;
  if (s_nmodels == MAX_MODELS) return 0;
  s_models[s_nmodels++] = m;
  return 1;
}
static void ensure_builtins(void) { if (!s_builtins) { s_builtins = 1; shape_models_register_builtins(); } }
ShapeModel *shape_model_find(const char *name) {
  ensure_builtins();
  for (unsigned i = 0; i < s_nmodels; i++) if (!strcmp(s_models[i]->name, name)) return s_models[i];
  return NULL;
}
unsigned shape_model_count(void) { ensure_builtins(); return s_nmodels; }
ShapeModel *shape_model_at(unsigned i) { ensure_builtins(); return i < s_nmodels ? s_models[i] : NULL; }
void shape_model_select(const char *name) { s_selected = name; }
/* The switches SNESRECOMP_BEHAVIOR and SNESRECOMP_TIMING were renamed SNESRECOMP_EXEC_MODEL and SNESRECOMP_COST_MODEL (spec 6.10) and the old names are not read: one
 * line on stderr, once, when either is set, so a script still using one is not silently run under the default model. */
static void warn_removed_switches(void) {
  static int done;
  if (done) return;
  done = 1;
  if (getenv("SNESRECOMP_BEHAVIOR")) fprintf(stderr, "snesrecomp: SNESRECOMP_BEHAVIOR is removed and ignored: use SNESRECOMP_EXEC_MODEL\n");
  if (getenv("SNESRECOMP_TIMING")) fprintf(stderr, "snesrecomp: SNESRECOMP_TIMING is removed and ignored: use SNESRECOMP_COST_MODEL\n");
}
const char *shape_axis_name(ShapeAxis axis) {
  warn_removed_switches();
  if (s_selected) return s_selected;
  const char *v = getenv(axis == SHAPE_AXIS_BEHAVIOR ? "SNESRECOMP_EXEC_MODEL" : "SNESRECOMP_COST_MODEL");
  if (!v || !*v) v = getenv("SNESRECOMP_TIMING_REF");
  return v && *v ? v : "bsnes";
}
ShapePreset shape_preset_from_env(void) {
  warn_removed_switches();
  const ShapeRef both = shape_ref_parse(getenv("SNESRECOMP_TIMING_REF"), SHAPE_REF_BSNES);
  ShapePreset p = { shape_ref_parse(getenv("SNESRECOMP_EXEC_MODEL"), both), shape_ref_parse(getenv("SNESRECOMP_COST_MODEL"), both) };
  return p;
}
static ShapeModel *axis_model(ShapeAxis axis) {
  ShapeModel *m = shape_model_find(shape_axis_name(axis));
  return m ? m : shape_model_find("bsnes");   /* default, and any unknown value, as timing_ref.h */
}
ShapeRef shape_model_ref(const ShapeModel *m) { return m ? shape_ref_parse(m->name, SHAPE_REF_BSNES) : SHAPE_REF_BSNES; }
int shape_switch_on(const char *name) { const char *v = name ? getenv(name) : NULL; return v && *v && strcmp(v, "0"); }
ShapeModel *shape_model_current(void) { return axis_model(SHAPE_AXIS_TIMING); }
ShapeModel *shape_behavior_current(void) { return axis_model(SHAPE_AXIS_BEHAVIOR); }

unsigned shape_bus_clocks(const ShapeModel *m, uint32_t a, int fast) {
  const unsigned bank = (a >> 16) & 0xff, adr = a & 0xffff;
  for (unsigned i = 0; i < m->nbus; i++) {
    const ShapeBusRule *r = &m->bus[i];
    if (bank >= r->bank_lo && bank <= r->bank_hi && adr >= r->adr_lo && adr <= r->adr_hi) return fast ? r->fast : r->slow;
  }
  return 8;
}

int shape_model_idle_reads_pc(const ShapeModel *m, QmKind kind) {
  for (unsigned i = 0; i < m->nrules; i++)
    if (m->rules[i].event_kind == kind && (m->rules[i].checks & SHP_CHK_UNIT_END) && (m->rules[i].checks & SHP_IDLE_READS_PC)) return 1;
  return 0;
}

int shape_model_halt_in_cycle(const ShapeModel *m, QmKind kind) {
  return kind >= QM_EVENT_FIRST && kind <= QM_EVENT_LAST && (m->halts_in_cycle & QM_EVENT_BIT(kind)) != 0;
}
int shape_model_halt_after_sample(const ShapeModel *m, QmKind kind) {
  return kind >= QM_EVENT_FIRST && kind <= QM_EVENT_LAST && (m->halts_after_sample & QM_EVENT_BIT(kind)) != 0;
}
int shape_model_halt_locks(const ShapeModel *m, QmKind kind) {
  for (unsigned i = 0; i < m->nrules; i++) if (m->rules[i].event_kind == kind && (m->rules[i].checks & SHP_LOCKS_START)) return 1;
  return 0;
}

#define MAXROWS 2048
static int row_cmp(const void *a, const void *b) {
  const QmEdge *x = a, *y = b;
  if (x->offset != y->offset) return x->offset < y->offset ? -1 : 1;
  if (x->back != y->back) return x->back < y->back ? -1 : 1;
  if (x->flags != y->flags) return x->flags < y->flags ? -1 : 1;
  return 0;
}

unsigned shape_policy_edges(const ShapeModel *m, const ShapeCyc *cyc, unsigned n, QmEdge *out, unsigned cap, uint32_t *length) {
  QmEdge rows[MAXROWS]; unsigned k = 0;
  uint32_t end[256];
  uint32_t t = 0;
  if (n > 256) return ~0u;
  for (unsigned i = 0; i < n; i++) { t += cyc[i].len; end[i] = t; }
  *length = t;
#define ADD(off, bit, bk, fl) do { if (k >= MAXROWS) return ~0u; rows[k].offset = (off); rows[k].cut_mask = (bit); rows[k].back = (bk); rows[k].flags = (fl); k++; } while (0)
  for (unsigned r = 0; r < m->nrules; r++) {
    const ShapeCutRule *cr = &m->rules[r];
    const uint64_t bit = QM_EVENT_BIT(cr->event_kind);
    /* Interrupts: taken at the end of an instruction, seen by the sample point of its last cycle (cr->sample clocks after its start): a row at
     * the end of every instruction of the unit (a member's end in a composed block, spec 5.4: a block's edges are its members' edges) */
    if (cr->checks & SHP_CHK_UNIT_END) {
      const int cmode = (cr->checks & SHP_SAMPLE_CYCLES(0) & ~SHP_SAMPLE(0)) != 0;   /* the sample counts cycle starts */
      const int lockr = (cr->checks & (SHP_LOCK_SUPPRESS | SHP_LOCK_DEFER)) != 0, defer = (cr->checks & SHP_LOCK_DEFER) != 0;
      if (!cmode && !lockr) {
        for (unsigned j = 0; j < n; j++) if (j == n - 1 || cyc[j].member_end) { const int b = (int)cyc[j].len - SHP_SAMPLE_N(cr->checks); ADD(end[j], bit, b > 0 ? (uint32_t)b : 0u, 0); }
        continue;
      }
      /* the cycle starts as entries, in order: a cycle that is two starts has two entries at one clock; only its first can see a halt that landed there */
      unsigned ecyc[2 * 256], ne = 0; unsigned ecount[256];
      for (unsigned i = 0; i < n && ne + 2 <= 2 * 256; i++) { ecount[i] = ne; ecyc[ne++] = i; if (cyc[i].starts > 1) for (unsigned k = 1; k < cyc[i].starts && ne < 2 * 256; k++) ecyc[ne++] = i; }
      for (unsigned j = 0; j < n; j++) {
        if (!(j == n - 1 || cyc[j].member_end)) continue;
        const int last = (int)(j + 1 < n ? ecount[j + 1] : ne) - 1;   /* the last entry of cycle j */
        const int Nn = cmode ? SHP_SAMPLE_N(cr->checks) : 0;
        const int e0 = defer ? (last - SHP_LOCK_WINDOW > 0 ? last - SHP_LOCK_WINDOW : 0) : last;
        for (int e = e0; e <= last; e++) {
          const int dec = e - Nn;
          uint32_t back, flags = 0;
          if (!cmode) back = cyc[j].len > (unsigned)SHP_SAMPLE_N(cr->checks) ? cyc[j].len - (unsigned)SHP_SAMPLE_N(cr->checks) : 0;
          else if (dec >= 0) back = end[j] - (ecyc[dec] ? end[ecyc[dec] - 1] : 0u);
          else if (dec == -1) { back = end[j]; flags = QM_EDGE_PREV_CYCLE; }
          else if (e == last) return ~0u;   /* a sample more than one start before the unit: the previous unit's cycle list is not known */
          else continue;
          const unsigned ec = ecyc[e];
          const int first_entry = ecount[ec] == (unsigned)e;
          if (lockr && first_entry) flags |= QM_EDGE_LOCK | ((end[j] - (ec ? end[ec - 1] : 0u)) << 16);
          ADD(end[j], bit, back, flags);
        }
      }
      continue;
    }
    /* An event seen before this unit's first cycle (in the previous unit's last cycle, whose end is this unit's offset 0) takes the bus after `lag`
     * whole cycles of this unit: the row at the lag-th cycle's end, serving due times up to offset 0 (back = its distance from 0). Without it a unit
     * published alone lands such an event one cycle later than the same cycles composed into a block, where the member boundary has the row. Whether
     * the previous cycle could raise the event (a write for a DMA) is the scheduler's business: it only schedules events that were raised. */
    if (cr->lag >= 1 && cr->lag <= n && (cr->checks & SHP_CHK_END)) ADD(end[cr->lag - 1], bit, end[cr->lag - 1], 0);
    if (cr->checks & SHP_CHK_ANY2) {
      /* every 2-clock step end of every cycle serves a due time up to itself (lag 0, back 0): the event lands at its own clock. A landing at the end of a write cycle precedes that write's access. */
      for (unsigned j = 0; j < n; j++) {
        const uint32_t start = j ? end[j - 1] : 0;
        for (uint32_t o = start + 2; o <= end[j]; o += 2)
          ADD(o, bit, 0, (o == end[j] && (cr->checks & SHP_LAND_BEFORE_WRITE) && cyc[j].is_write) ? QM_EDGE_BEFORE_ACCESS : 0);
      }
      continue;
    }
    if (cr->checks & SHP_CHK_START_BIT) {
      /* one check per cycle at start + N: a request at clock 0..N-1 is seen in that cycle and lands `lag` whole cycles after its end (so the halt starts
       * at the end of cycle j + lag), a request at N.. is left to the next cycle's check. The requests before this unit's first cycle that the previous unit
       * could not place are served by cycle 0's row (back reaches to clock N-1 of cycle 0 and everything earlier); only a request in the first N clocks of the
       * previous unit's LAST cycle would land one cycle earlier, which needs that cycle's length: not known to a unit alone, documented in the model notes. */
      const unsigned nn = SHP_START_N(cr->checks);
      /* the check of the previous unit's last cycle (clock N-1 of it is before this unit's start): lands at the end of this unit's lag-th cycle; its row needs
       * that cycle's length, which the unit gets from its creator (QmUnit.prev_cycle_len) */
      if (cr->lag >= 1 && cr->lag <= n) ADD(end[cr->lag - 1], bit, end[cr->lag - 1], QM_EDGE_PREV_CYCLE | ((nn - 1) << 8));
      for (unsigned j = 0; j < n; j++) {
        if ((cr->checks & SHP_CHK_WRITE_ONLY) && !cyc[j].is_write) continue;
        const unsigned jl = j + cr->lag + 0u;
        if (jl >= n) continue;
        const uint32_t start = j ? end[j - 1] : 0;
        ADD(end[jl], bit, end[jl] - (start + nn - 1), 0);
      }
      continue;
    }
    for (unsigned j = 0; j < n; j++) {
      if ((cr->checks & SHP_CHK_WRITE_ONLY) && !cyc[j].is_write) continue;
      const uint32_t chk_end = end[j];
      if (cr->lag == 0) {
        if (cr->checks & SHP_CHK_READ_PRE && cyc[j].is_read) ADD(chk_end - 4, bit, 0, 0);
        if (cr->checks & SHP_CHK_END)
          ADD(chk_end, bit, 0, ((cr->checks & SHP_LAND_BEFORE_WRITE) && cyc[j].is_write) ? QM_EDGE_BEFORE_ACCESS : 0);
      } else {
        /* the latest check of cycle j is its end; a read's earlier check lands at the same place and is covered by it */
        const unsigned jl = j + cr->lag;
        if (jl >= n) continue;   /* lands in the next unit: the composition (or the next unit) resolves it */
        ADD(end[jl], bit, end[jl] - chk_end, 0);
      }
    }
  }
  for (unsigned r = 0; r < m->nrules && n; r++) if (m->rules[r].checks & SHP_CHK_START_BIT) { ADD(end[n - 1], 0, cyc[n - 1].len, QM_EDGE_LAST_CYCLE); break; }
  for (unsigned j = 0; j < n; j++) if (cyc[j].member_end) ADD(end[j], 0, 0, QM_EDGE_MEMBER_END);
  qsort(rows, k, sizeof rows[0], row_cmp);
  unsigned o = 0;
  for (unsigned i = 0; i < k; i++) {
    if (o && out[o - 1].offset == rows[i].offset && out[o - 1].back == rows[i].back && out[o - 1].flags == rows[i].flags) { out[o - 1].cut_mask |= rows[i].cut_mask; continue; }
    if (o >= cap) return ~0u;
    out[o++] = rows[i];
  }
  return o;
}

const ShapeScpuPoints *shape_model_scpu(const ShapeModel *m) {
  if (m && m->scpu) return m->scpu;
  const ShapeModel *d = shape_model_find("bsnes");
  return d ? d->scpu : NULL;
}
uint64_t shape_autojoy_start(const ShapeAutoJoy *j, uint64_t vbl) {
  const uint64_t from = vbl + j->from;
  return from + (j->phase + j->grid - from % j->grid) % j->grid;
}

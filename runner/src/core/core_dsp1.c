/* core_dsp1.c: the DSP-1 participant (core_dsp1.h). The SA-1's wrapper methodology, as core_gsu.c and core_cx4.c: caught up by the S-CPU, a local scheduler only as the publishing context. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_dsp1.h"
#include "core_sched.h"
#include "snes/em_model.h"
#include "snes/em_engines.h"

/* ---- the processor's time: the leaf names the kind of each step, the length is the cost table's; the steps are units (core_dev_cpu.h) published on the wrapper's own scheduler ---- */
static QmUnitOps s_unit_ops;
/* the processor's clock n in the log's units: a clock lasts master / dsp1 master clocks */
static inline uint64_t at_clock(const CoreDsp1 *w, uint64_t n) { return n * w->clk->master / w->clk->dsp1; }
/* the run of idle clocks (one held unit: its start and length) up to `upto` (a master clock): the shared publisher skips what the log already covers and spans a gap; what is not yet published stays held */
static void flush_held(CoreDsp1 *w, uint64_t upto) {
  if (!w->held.length) return;
  const CoreDevPred p = { CORE_ACC_IDLE, 0, 0, DSP1_K_IDLE }; const uint32_t len = (uint32_t)w->held.length;
  const CoreDevStepRows rows = { QM_ANY_EVENT, 0u, QM_EDGE_MEMBER_END, 0u };   /* dsp1_catchup_edge: no cut inside an instruction (a run of them is cut only where a catch-up falls) */
  core_dev_unit_build_steps(&w->idle_unit, &s_unit_ops, QM_UNIT_INSN, QM_PART_DSP1, w->held.start, &w->part, QM_SHAPE_INSN, 0, 0, &p, &len, 1, &rows);
  w->idle_unit.owner = w;
  if (core_dev_publish_front(&w->sched, &w->sched.member[0], &w->idle_unit, &w->log, QM_PART_DSP1, upto)) w->held.length = 0;
  core_part_sync(&w->part, &w->log);
}
/* the step recorded since the last publication, as one unit: every event kind at its start; a catch-up falling inside the instruction does not cut it (row dsp1_catchup_edge) */
static void publish_unit(CoreDsp1 *w) {
  if (!w->ndp) return;
  const CoreDevStepRows rows = { QM_ANY_EVENT, 0u, QM_EDGE_MEMBER_END, 0u };
  core_dev_unit_build_steps(&w->unit, &s_unit_ops, QM_UNIT_INSN, QM_PART_DSP1, at_clock(w, w->win_g), &w->part, QM_SHAPE_INSN, 0, 0, &w->dp, &w->dplen, 1, &rows);
  w->unit.owner = w;
  core_dev_publish_front(&w->sched, &w->sched.member[0], &w->unit, &w->log, QM_PART_DSP1, UINT64_MAX);
  core_part_sync(&w->part, &w->log);
  w->ndp = 0;
  w->units++;
}
static void pred_fail(CoreDsp1 *w, const char *what, unsigned kind, unsigned clocks) {
  char m[200];
  snprintf(m, sizeof m, "DSP-1: the step of the unit differs from its prediction (%s; recorded %u/%u, predicted %u/%u)", what, kind, clocks, w->npred > 0 ? w->pred.kind : 0u, w->npred > 0 ? w->pred.clocks : 0u);
  core_fail(m);
  w->npred = -1;
}
static void t_step(void *ctx, unsigned kind, unsigned clocks) {
  CoreDsp1 *w = ctx;
  if (w->npred >= 0) {
    if (w->seen) pred_fail(w, "more steps than predicted", kind, clocks);
    else if (w->pred.kind != kind || w->pred.clocks != clocks) pred_fail(w, "a different step", kind, clocks);
    else w->seen = 1;
  }
  w->steps++; w->kind_steps[kind < DSP1_K_COUNT ? kind : 0]++;
  const uint64_t start = at_clock(w, w->g), len = at_clock(w, w->g + clocks) - start;
  if (kind == DSP1_K_IDLE) {   /* a run of idle clocks between units is one unit */
    w->g += clocks;
    if (!len) return;
    if (w->held.length && w->held.start + w->held.length == start) { w->held.length += len; return; }
    flush_held(w, UINT64_MAX);
    w->held = (QmEntry){ start, len, 0, DSP1_K_IDLE, 0, QM_PART_DSP1, QM_PART_DSP1, 0 };
    return;
  }
  flush_held(w, UINT64_MAX);   /* the idle run before it first */
  w->win_g = w->g;
  w->dp = (CoreDevPred){ CORE_ACC_IDLE, 0, 0, kind };
  w->dplen = (uint32_t)len;
  w->ndp = 1;
  w->g += clocks;
}
/* ---- the decode-ahead: the unit's step, named before it runs; the recorded step is checked against it ---- */
static void t_decode(void *ctx, const Dsp1StepPred *steps, int n) {
  CoreDsp1 *w = ctx;
  w->decoded++;
  w->seen = 0;
  w->inst = !(n == 1 && steps[0].kind == DSP1_K_IDLE);
  if (n != 1) { w->npred = -1; return; }
  w->pred = steps[0]; w->npred = 1;
}
static void t_insn(void *ctx, int phase) {
  CoreDsp1 *w = ctx;
  if (phase == 0) return;
  w->instructions++;
  if (w->npred >= 0 && !w->seen) pred_fail(w, "fewer steps than predicted", 0, 0);
  publish_unit(w);
  w->inst = 0;
  w->npred = -2;
}

/* the processor run to `t` (never set back: an access earlier than the clock it has been brought to finds it ahead and observes it there) */
static void run_to(CoreDsp1 *w, uint64_t t) {
  if (t <= w->mc) return;
  /* a processor clock is not a master clock: the reference simulator keeps `clock` as the processor's clocks times the S-CPU's frequency less the master clocks times its own
   * (necdsp.cpp:26-28, cpu/timing.cpp:21-25) and runs an instruction while that is negative; the leaf's credit is that, rounded up to whole processor clocks */
  w->x += (int64_t)(t - w->mc) * (int64_t)w->clk->dsp1;
  const int64_t fc = (int64_t)w->clk->master;
  const int64_t c0 = w->x >= 0 ? (w->x + fc - 1) / fc : -((-w->x) / fc);
  w->mc = t;
  dsp1_nc_set_credit(w->d, c0);
  dsp1_nc_sync(w->d);
  w->x -= (c0 - dsp1_nc_credit(w->d)) * fc;
}

/* the processor and its log brought to `t` by an S-CPU access; a log already past t stays */
static void advance(CoreDsp1 *w, uint64_t t) {
  run_to(w, t);
  publish_unit(w);
  flush_held(w, t);
  const uint64_t lc = core_log_clock(&w->log);
  if (lc < t) {   /* nothing ran (the processor is ahead, or time before its first step): the span */
    const QmEntry g = { lc, t - lc, 0, DSP1_K_IDLE, 0, QM_PART_DSP1, QM_PART_DSP1, 0 };
    core_log_append(&w->log, &g);
  }
  core_part_sync(&w->part, &w->log);
}
uint64_t core_dsp1_catch_up(CoreDsp1 *w, uint64_t target) {
  w->catch_ups++;
  advance(w, target);
  return target;
}
void core_dsp1_bring(CoreDsp1 *w, uint64_t t) { core_dsp1_catch_up(w, t); }

/* ---- the S-CPU's side (the board's map, sfc/cartridge/load.cpp loaduPD7725: the data / status register window) ---- */
int core_dsp1_space(const CoreDsp1 *w, uint32_t a24) { return cart_is_dsp1_window(w->cart, (uint8_t)(a24 >> 16), (uint16_t)a24); }
uint8_t core_dsp1_cpu_read(CoreDsp1 *w, uint32_t a24, uint64_t t) {
  w->accesses++;
  if (t) advance(w, t);
  return dsp1_read(w->d, cart_dsp1_register(w->cart, (uint16_t)a24));
}
void core_dsp1_cpu_write(CoreDsp1 *w, uint32_t a24, uint8_t v, uint64_t t) {
  w->accesses++;
  if (t) advance(w, t);
  dsp1_write(w->d, cart_dsp1_register(w->cart, (uint16_t)a24), v);
}

/* ---- the participant ---- */
static void op_reset(QmParticipant *p) {
  CoreDsp1 *w = (CoreDsp1 *)p;
  dsp1_reset(w->d);
  w->mc = core_log_clock(&w->log);   /* the processor starts at the log's end */
  w->g = w->mc * w->clk->dsp1 / w->clk->master; w->x = 0;
  w->held.length = 0;
}
/* the leaf's state is in the cart's block (cart_saveload -> dsp1_saveload); here the wrapper's own: the held run and the clocks */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreDsp1 *w = (CoreDsp1 *)p;
  sli->func(sli, &w->held, sizeof w->held); sli->func(sli, &w->g, sizeof w->g); sli->func(sli, &w->x, sizeof w->x); sli->func(sli, &w->mc, sizeof w->mc);
  if (sli->loading) { w->npred = -2; w->inst = 0; w->ndp = 0; w->seen = 0; }
}
static uint64_t op_catch_up(QmParticipant *p, uint64_t target) { return core_dsp1_catch_up((CoreDsp1 *)p, target); }
static uint8_t op_read(QmParticipant *p, uint32_t adr, uint64_t at) { (void)p; (void)adr; (void)at; return 0; }
static void op_write(QmParticipant *p, uint32_t adr, uint8_t v, uint64_t at) { (void)p; (void)adr; (void)v; (void)at; }
static uint64_t op_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; (void)what; (void)now; return ANNOUNCE_NEVER; }   /* no line to the S-CPU: nothing is due */
const QmParticipantOps core_dsp1_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

/* the engine's value of a header row (device work is bsnes-only for now: the borrowing engines hold the bsnes rows) */
static int row_value(unsigned id, int64_t *out) {
  const DevExecUnit *u = em_dev_unit_for(EM_DEV_DSP1, "bsnes");
  for (unsigned i = 0; u && i < u->nrules; i++) if (u->rules[i].id == id && u->rules[i].kind == EM_RK_VALUE) { *out = u->rules[i].value; return 1; }
  return 0;
}
int core_dsp1_init(CoreDsp1 *w, Dsp1 *d, const Cart *cart, DevRef cost, DevRef exec) {
  memset(w, 0, sizeof *w);
  w->d = d; w->cart = cart; w->cost = cost; w->exec = exec;
  w->rows = dsp1_cost_rows(shape_ref_name((ShapeRef)cost));
  w->clk = dsp1_clock_ratio(shape_ref_name((ShapeRef)cost));
  if (!w->clk) { core_fail("DSP-1: no clock ratio for the engine"); return 0; }
  if (!w->rows) { core_fail("DSP-1: no cost table for the engine"); return 0; }
  int64_t v;
  if (!row_value(DSP1_R_CATCHUP_EDGE, &v) || v != DSP1_EDGE_INSN) { core_fail("DSP-1: the engine's dsp1_catchup_edge is not the whole instruction"); return 0; }
  if (!row_value(DSP1_R_ACCESS_SYNC, &v) || v != 1) { core_fail("DSP-1: the engine's dsp1_access_sync is not 1"); return 0; }
  if (!dsp1_nc_ready(d)) { core_fail("DSP-1: the new core runs the instruction-level chip with its firmware (an LLE build and SNESRECOMP_DSP1_ROM or a dsp1b.rom nearby)"); return 0; }
  for (unsigned k = 0; k < DSP1_K_COUNT; k++) w->len[k] = w->rows[k].len;
  if (!s_unit_ops.piece) core_dev_unit_ops_init(&s_unit_ops);
  w->npred = -2;
  w->time = (Dsp1Time){ w->len, w, t_step, t_insn, t_decode };
  dsp1_set_time(d, &w->time);
  dsp1_reset(d);
  qm_part_init(&w->part, &core_dsp1_ops, QM_PART_DSP1);
  core_log_init(&w->log, 0);
  core_sched_init(&w->sched);
  if (!core_sched_add(&w->sched, &w->part, &w->log)) { core_log_free(&w->log); return 0; }
  return 1;
}
void core_dsp1_free(CoreDsp1 *w) {
  if (!w->d) return;
  core_log_free(&w->log);
  dsp1_set_time(w->d, NULL);
  w->d = NULL;
}
#else
typedef int core_dsp1_disabled;
#endif

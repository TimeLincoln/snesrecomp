/* core_cx4.c: the Cx4 participant on its link (core_cx4.h). The SA-1's wrapper methodology, as core_gsu.c: caught up by the S-CPU, a local scheduler only as the publishing context. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_cx4.h"
#include "core_sched.h"

static void apply_irq(void *ctx, const CoreLinkEntry *e) {
  CoreCx4 *w = ctx;
  if (w->on_irq) w->on_irq(w->on_irq_ctx, e->value != 0);
}
static const CoreLinkDecl k_decl[] = {
  { CORE_LINK_TO_CPU, CORE_LINK_LINE, CORE_CX4_TO_CPU_IRQ, CORE_LINK_LEVEL | CORE_LINK_RAISES, "cx4_irq", apply_irq },
};

/* ---- the processor's time: the leaf names the kind of each step, the length is the cost table's; the steps are units (core_dev_cpu.h) published on the wrapper's own scheduler ---- */
static QmUnitOps s_unit_ops;
/* the processor's clock n in the log's units: a clock lasts master / cx4 master clocks */
static inline uint64_t at_clock(const CoreCx4 *w, uint64_t n) { return n * w->clk->master / w->clk->cx4; }
static uint8_t step_type(unsigned kind) {
  switch (kind) {
  case CX4_K_CACHE: case CX4_K_DMA_SRC: return CORE_ACC_READ;
  case CX4_K_DMA_DST: return CORE_ACC_WRITE;
  default: return CORE_ACC_IDLE;
  }
}
static uint64_t cut_mask(const CoreCx4 *w) { (void)w; return QM_EVENT_BIT(QM_EVENT_ANNOUNCE); }   /* the row cx4_catchup_edge: a catch-up cuts at the start of every step */
/* the run of idle clocks (one held unit: its start and length) up to `upto` (a master clock): the shared publisher skips what the log already covers, spans a gap and cuts at the target;
 * what is not yet published stays held */
static void flush_held(CoreCx4 *w, uint64_t upto) {
  if (!w->held.length) return;
  const CoreDevPred p = { CORE_ACC_IDLE, 0, 0, CX4_K_IDLE }; const uint32_t len = (uint32_t)w->held.length;
  const CoreDevStepRows rows = { QM_ANY_EVENT, cut_mask(w), QM_EDGE_MEMBER_END, 0u };
  core_dev_unit_build_steps(&w->idle_unit, &s_unit_ops, QM_UNIT_INSN, QM_PART_CX4, w->held.start, &w->part, QM_SHAPE_INSN, 0, 0, &p, &len, 1, &rows);
  w->idle_unit.owner = w;
  if (core_dev_publish_front(&w->sched, &w->sched.member[0], &w->idle_unit, &w->log, QM_PART_CX4, upto)) w->held.length = 0;
  core_part_sync(&w->part, &w->log);
}
/* the steps recorded since the last publication (a unit, or the part of it a catch-up cut) as one unit: the first part takes every event kind at its start, a later part the catch-up
 * announcement where cx4_catchup_edge cuts at steps */
static void publish_win(CoreCx4 *w) {
  if (!w->ndp) return;
  const uint64_t later = cut_mask(w);
  const CoreDevStepRows rows = { w->win_first ? QM_ANY_EVENT : later, later, w->win_first ? QM_EDGE_MEMBER_END : 0u, 0u };
  core_dev_unit_build_steps(&w->unit, &s_unit_ops, QM_UNIT_INSN, QM_PART_CX4, at_clock(w, w->win_g), &w->part, QM_SHAPE_INSN, 0, 0, w->dp, w->dplen, w->ndp, &rows);
  w->unit.owner = w;
  core_dev_publish_front(&w->sched, &w->sched.member[0], &w->unit, &w->log, QM_PART_CX4, UINT64_MAX);
  core_part_sync(&w->part, &w->log);
  w->ndp = 0; w->win_first = 0;
  w->units++;
}
static void pred_fail(CoreCx4 *w, const char *what, const Cx4StepPred *got) {
  char m[240];
  snprintf(m, sizeof m, "Cx4: the steps of the call differ from its prediction (%s; step of run %u: recorded %u/%u, predicted %u/%u x%u of %d runs)", what, w->pi, got ? got->kind : 0u, got ? got->clocks : 0u,
           w->pi < (unsigned)w->npred ? w->pred[w->pi].kind : 0u, w->pi < (unsigned)w->npred ? w->pred[w->pi].clocks : 0u, w->pi < (unsigned)w->npred ? w->pred[w->pi].count : 0u, w->npred);
  core_fail(m);
  w->npred = -1;
}
static void t_step(void *ctx, unsigned kind, unsigned clocks) {
  CoreCx4 *w = ctx;
  if (w->npred >= 0) {
    const Cx4StepPred got = { (uint8_t)kind, (uint16_t)clocks, 1 };
    if (w->pi >= (unsigned)w->npred) pred_fail(w, "more steps than predicted", &got);
    else if (w->pred[w->pi].kind != kind || w->pred[w->pi].clocks != clocks) pred_fail(w, "a different step", &got);
    else if (++w->pk == w->pred[w->pi].count) { w->pi++; w->pk = 0; }
  }
  w->steps++; w->kind_steps[kind < CX4_K_COUNT ? kind : 0]++;
  const uint64_t start = at_clock(w, w->g), len = at_clock(w, w->g + clocks) - start;
  if (kind == CX4_K_IDLE && !w->inst) {   /* a run of idle clocks between units is one unit */
    w->g += clocks;
    if (!len) return;
    if (w->held.length && w->held.start + w->held.length == start) { w->held.length += len; return; }
    flush_held(w, UINT64_MAX);
    w->held = (QmEntry){ start, len, 0, CX4_K_IDLE, 0, QM_PART_CX4, QM_PART_CX4, 0 };
    return;
  }
  if (w->ndp == CORE_DEV_MAX_CYCLES) publish_win(w);   /* a long page load or DMA: the steps so far are a unit, the rest the next */
  if (!w->ndp) { flush_held(w, UINT64_MAX); w->win_g = w->g; }   /* the idle before it first */
  w->dp[w->ndp] = (CoreDevPred){ step_type(kind), 0, 0, kind };
  w->dplen[w->ndp] = (uint32_t)len;
  w->ndp++;
  w->g += clocks;
}
/* ---- the decode-ahead: the call's step list, named before it runs; the recorded steps are checked against it ---- */
static void t_decode(void *ctx, const Cx4StepPred *steps, int n) {
  CoreCx4 *w = ctx;
  if (w->npred >= 0 && (w->pi != (unsigned)w->npred || w->pk)) pred_fail(w, "a call ended short", NULL);
  w->decoded++;
  w->pi = 0; w->pk = 0;
  w->inst = !(n == 1 && steps[0].kind == CX4_K_IDLE);   /* a run of idle clocks is one held unit */
  if (w->inst && !w->resumed) w->win_first = 1;
  if (n < 0) { w->npred = -1; w->unpredicted++; return; }
  memcpy(w->pred, steps, (size_t)n * sizeof *steps);
  w->npred = n;
}
static void t_insn(void *ctx, int phase) {
  CoreCx4 *w = ctx;
  if (phase == 0) return;
  if (phase == 2) {   /* the instruction yielded after its fetch step: the steps so far are its first part, the body's steps follow in the next call */
    w->npred = -2; w->resumed = 1;
    return;
  }
  w->instructions++; w->resumed = 0;
  if (w->npred >= 0 && (w->pi != (unsigned)w->npred || w->pk)) pred_fail(w, "fewer steps than predicted", NULL);
  publish_win(w);   /* the unit (or its rest) */
  w->inst = 0; w->win_first = 1;
  w->npred = -2;
}
/* the clock an event of the processor is at: the S-CPU's access being served (a register write that clears the line), else where the processor is (its last step's end) */
static uint64_t t_now(void *ctx) { CoreCx4 *w = ctx; return w->at ? w->at : at_clock(w, w->g); }

/* the leaf's line announcements -> TO_CPU entries, in start order */
static uint64_t horizon(const CoreCx4 *w);
static void post_lines(CoreCx4 *w) {
  int posted = 0;
  for (uint32_t i = 0; i < w->ann.count;) {
    AnnounceEntry *a = ann_at(&w->ann, i);
    if (a->what != ANN_IRQ) { ann_remove(&w->ann, i); continue; }
    uint64_t t = a->time;
    if (t < w->posted) t = w->posted;
    if (core_link_post(&w->link, CORE_LINK_LINE, CORE_CX4_TO_CPU_IRQ, a->value, 0, t) == CORE_LINK_POSTED) { w->posted = t; posted = 1; }
    w->ann.wire = a->value;
    ann_remove(&w->ann, i);
  }
  const uint64_t h = horizon(w);   /* an access may start or stop the processor ($7F4F, $7F53): the quiet horizon follows it, not only the acks */
  if (h != w->link.horizon) {
    w->link.horizon = h;
    if (h == 0 && w->cpu_sched) core_sched_pull(w->cpu_sched, core_sched_now(w->cpu_sched));   /* started: the S-CPU's next compare takes it up */
  }
  if (posted && w->cpu_sched) core_sched_pull(w->cpu_sched, w->posted);
}
/* the processor run to `t` (never set back: an access earlier than the clock it has been brought to finds it ahead and observes it there) */
static void run_to(CoreCx4 *w, uint64_t t) {
  if (t <= w->mc) return;
  /* a processor clock is not a master clock: the reference simulator keeps `clock` as the processor's clocks times the S-CPU's frequency less the master clocks times its own
   * (hitachidsp.cpp:19, cpu/timing.cpp:21-25) and runs it while that is negative; the leaf's credit is that, rounded up to whole processor clocks */
  w->x += (int64_t)(t - w->mc) * (int64_t)w->clk->cx4;
  const int64_t fc = (int64_t)w->clk->master;
  const int64_t c0 = w->x >= 0 ? (w->x + fc - 1) / fc : -((-w->x) / fc);
  w->mc = t;
  cx4_nc_set_credit(w->cx, c0);
  cx4_nc_sync(w->cx);
  w->x -= (c0 - cx4_nc_credit(w->cx)) * fc;
}
/* the quiet horizon of the line: none while the processor cannot raise it, else unknown */
static uint64_t horizon(const CoreCx4 *w) { return cx4_nc_irq_possible(w->cx) ? 0 : ANNOUNCE_NEVER; }

/* the processor and its log brought to `t` by an S-CPU access (no ack: the link's catch-up acks); a log already past t stays */
static void advance(CoreCx4 *w, uint64_t t) {
  run_to(w, t);
  post_lines(w);
  publish_win(w);   /* the instruction a catch-up cut: the steps made so far */
  flush_held(w, t);
  const uint64_t lc = core_log_clock(&w->log);
  if (lc < t) {   /* nothing ran (the processor is ahead, or time before its first step): the span */
    const QmEntry g = { lc, t - lc, 0, CX4_K_IDLE, 0, QM_PART_CX4, QM_PART_CX4, 0 };
    core_log_append(&w->log, &g);
  }
  core_part_sync(&w->part, &w->log);
}
uint64_t core_cx4_catch_up(CoreCx4 *w, uint64_t target) {
  w->catch_ups++;
  advance(w, target);
  core_link_ack(&w->link, target, 0, 0, horizon(w));   /* where the call was asked to bring it (the processor may be ahead: an access served it at its clock) */
  return target;
}
int core_cx4_catch_up_to_poll(CoreCx4 *w, uint64_t limit, uint64_t *due) {
  core_cx4_bring(w, limit + 1);   /* the synchronization the limit stands for is one clock after it (the entries ending there are not seen) */
  return core_link_raised_by(&w->link, limit, due);
}
void core_cx4_bring(CoreCx4 *w, uint64_t t) {
  CoreLinkAck a;
  core_cx4_catch_up(w, t);
  if (core_link_take_ack(&w->link, &a)) w->link.horizon = a.horizon;
}
void core_cx4_attach_sched(CoreCx4 *w, struct CoreSched *s) { w->cpu_sched = s; }

/* ---- the S-CPU's side (the board's maps, sfc/target-bsnes/resource/system/boards.bml SHVC-2DC0N-01) ---- */
int core_cx4_space(uint32_t a24) {
  const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24;
  return !((bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) && adr < 0x6000);   /* the S-CPU's own system area (WRAM mirror, I/O) is the board's */
}
int core_cx4_timed(const CoreCx4 *w, uint32_t a24) { return cx4_nc_space(w->cx, a24) && cx4_nc_timed(w->cx, a24); }
uint8_t core_cx4_cpu_read(CoreCx4 *w, uint32_t a24, uint8_t open_bus, uint64_t t) {
  w->accesses++;
  if (!t) return cx4_nc_cpu_read(w->cx, a24, open_bus);
  advance(w, t); w->at = t;
  const uint8_t v = cx4_nc_cpu_read(w->cx, a24, open_bus);
  w->at = 0; post_lines(w);
  return v;
}
void core_cx4_cpu_write(CoreCx4 *w, uint32_t a24, uint8_t v, uint64_t t) {
  w->accesses++;
  if (!t) { cx4_nc_cpu_write(w->cx, a24, v); return; }
  advance(w, t); w->at = t;
  cx4_nc_cpu_write(w->cx, a24, v);
  w->at = 0; post_lines(w);
}
int core_cx4_cpu_peek(CoreCx4 *w, uint32_t a24, uint8_t *out) { return cx4_nc_cpu_peek(w->cx, a24, out); }

/* ---- the participant ---- */
static void op_reset(QmParticipant *p) {
  CoreCx4 *w = (CoreCx4 *)p;
  cx4_reset(w->cx);
  w->mc = core_log_clock(&w->log);   /* the processor starts at the log's end */
  w->g = w->mc * w->clk->cx4 / w->clk->master; w->x = 0;
  w->held.length = 0;
}
/* the leaf's state is in the cart's block (cart_saveload -> cx4_saveload); here the wrapper's own and the leaf's step in progress: the held run, the posting clock and the clocks */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreCx4 *w = (CoreCx4 *)p;
  sli->func(sli, &w->held, sizeof w->held); sli->func(sli, &w->posted, sizeof w->posted); sli->func(sli, &w->g, sizeof w->g); sli->func(sli, &w->x, sizeof w->x); sli->func(sli, &w->mc, sizeof w->mc);
  cx4_nc_saveload(w->cx, sli);
  if (sli->loading) { memset(&w->ann, 0, sizeof w->ann); w->npred = -2; w->pi = w->pk = 0; w->inst = 0; w->win_first = 1; w->ndp = 0; w->resumed = 0; }
}
static uint64_t op_catch_up(QmParticipant *p, uint64_t target) { return core_cx4_catch_up((CoreCx4 *)p, target); }
static uint8_t op_read(QmParticipant *p, uint32_t adr, uint64_t at) { (void)p; (void)adr; (void)at; return 0; }
static void op_write(QmParticipant *p, uint32_t adr, uint8_t v, uint64_t at) { (void)p; (void)adr; (void)v; (void)at; }
static uint64_t op_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; (void)what; (void)now; return ANNOUNCE_NEVER; }   /* the link answers */
const QmParticipantOps core_cx4_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

int core_cx4_init(CoreCx4 *w, Cx4 *cx, DevRef cost, DevRef exec) {
  memset(w, 0, sizeof *w);
  w->cx = cx; w->cost = cost; w->exec = exec;
  w->rows = cx4_cost_rows(shape_ref_name((ShapeRef)cost));
  w->clk = cx4_clock_ratio(shape_ref_name((ShapeRef)cost));
  if (!w->clk) { core_fail("Cx4: no clock ratio for the engine"); return 0; }
  if (!w->rows) { core_fail("Cx4: no cost table for the engine"); return 0; }
  for (unsigned k = 0; k < CX4_K_COUNT; k++) w->len[k] = w->rows[k].len;
  if (!s_unit_ops.piece) core_dev_unit_ops_init(&s_unit_ops);
  w->npred = -2; w->win_first = 1;
  w->time = (Cx4Time){ w->len, w, t_step, t_insn, t_now, t_decode };
  cx4_nc_bind(cx);   /* device work is bsnes-only: the bsnes behavior and timing reference (an engine that borrows the device runs on them) */
  cx4_set_time(cx, &w->time);
  cx4_set_link(cx, &w->ann);
  cx4_reset(cx);
  qm_part_init(&w->part, &core_cx4_ops, QM_PART_CX4);
  core_log_init(&w->log, 0);
  core_sched_init(&w->sched);
  if (!core_sched_add(&w->sched, &w->part, &w->log)) { core_log_free(&w->log); return 0; }
  if (!core_link_init(&w->link, QM_PART_CX4, k_decl, sizeof k_decl / sizeof k_decl[0], w, w)) { core_log_free(&w->log); return 0; }
  return 1;
}
void core_cx4_free(CoreCx4 *w) {
  if (!w->cx) return;
  core_link_free(&w->link); core_log_free(&w->log);
  cx4_set_time(w->cx, NULL); cx4_set_link(w->cx, NULL);
  w->cx = NULL;
}
#else
typedef int core_cx4_disabled;
#endif

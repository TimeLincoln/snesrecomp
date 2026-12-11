/* core_gsu.c: the Super FX participant on its link (core_gsu.h). */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_gsu.h"
#include "core_sched.h"

static void apply_irq(void *ctx, const CoreLinkEntry *e) {
  CoreGsu *w = ctx;
  if (w->on_irq) w->on_irq(w->on_irq_ctx, e->value != 0);
}
static const CoreLinkDecl k_decl[] = {
  { CORE_LINK_TO_CPU, CORE_LINK_LINE, CORE_GSU_TO_CPU_IRQ, CORE_LINK_LEVEL | CORE_LINK_RAISES, "gsu_irq", apply_irq },
};

/* ---- the processor's time: the leaf names the kind of each step, the length is the cost table's, the step goes to the log ---- */
/* the held entry to the log up to `upto` (a master clock): a gap where the processor's clock is behind the log's end (an entry already covered is dropped, one that crosses the end is cut),
 * the part past `upto` stays held */
static void flush_held(CoreGsu *w, uint64_t upto) {
  QmEntry e = w->held;
  if (!e.length) return;
  const uint64_t lc = core_log_clock(&w->log);
  const uint64_t end = e.start + e.length;
  if (end <= lc) { w->held.length = 0; return; }
  if (lc >= upto) return;
  if (e.start < lc) { e.unit_offset += lc - e.start; e.length = end - lc; e.start = lc; }
  if (e.start > lc) {   /* the processor's clock is ahead of the log: the time between is the span's */
    const uint64_t to = e.start < upto ? e.start : upto;
    const QmEntry g = { lc, to - lc, 0, 0, 0, QM_PART_SUPERFX, QM_PART_SUPERFX, 0 };
    core_log_append(&w->log, &g);
    if (to < e.start) return;
  }
  if (e.start + e.length > upto) {   /* cut at the target: the rest waits for the next catch-up */
    QmEntry first = e; first.length = upto - e.start;
    core_log_append(&w->log, &first);
    w->held.unit_offset = e.unit_offset + first.length; w->held.length = e.length - first.length; w->held.start = upto;
    return;
  }
  core_log_append(&w->log, &e);
  w->held.length = 0;
}
/* the processor's clock n in the log's units: a clock lasts master / gsu master clocks (1 where the processor runs on the master clock) */
static inline uint64_t at_clock(const CoreGsu *w, uint64_t n) { return w->clk->gsu == w->clk->master ? n : n * w->clk->master / w->clk->gsu; }
static void pred_fail(CoreGsu *w, const char *what, unsigned k, const SfxStepPred *got);
static void leave_units(CoreGsu *w);
static void t_step(void *ctx, unsigned kind, unsigned clocks) {
  CoreGsu *w = ctx; SuperFx *f = w->fx;
  if (w->npred >= 0) {
    const SfxStepPred got = { (uint8_t)kind, (uint16_t)clocks };
    if (superfx_nc_perturbed(f)) { w->npred = -1; leave_units(w); }   /* an S-CPU access reached the instruction in flight: its steps are no longer the prediction's */
    else if (w->kpred >= (unsigned)w->npred) pred_fail(w, "more steps than predicted", w->kpred, &got);
    else if (w->pred[w->kpred].kind != kind || w->pred[w->kpred].clocks != clocks) pred_fail(w, "a different step", w->kpred, &got);
    else w->kpred++;
  }
  f->clock_credit -= (int64_t)clocks;
  if (w->pubmode) { w->g += clocks; w->steps++; w->kind_steps[kind < SFX_K_COUNT ? kind : 0]++; return; }   /* published as a unit with the instruction */
  const uint64_t start = at_clock(w, w->g), end = at_clock(w, w->g + clocks);
  w->g += clocks;
  w->steps++; w->kind_steps[kind < SFX_K_COUNT ? kind : 0]++;
  if (end <= start) return;
  const uint64_t len = end - start;
  if (w->held.length && w->held.pos == kind && kind == SFX_K_IDLE && w->held.start + w->held.length == start) { w->held.length += len; return; }   /* a run of idle quanta is one entry */
  flush_held(w, UINT64_MAX);
  const QmEntry e = { start, len, 0, kind, 0, QM_PART_SUPERFX, QM_PART_SUPERFX, 0 };
  w->held = e;
}
/* ---- the decode-ahead: the instruction's step list, named before it runs; the unit built from it; the recorded steps checked against it ---- */
static QmUnitOps s_unit_ops;
static uint8_t step_type(unsigned kind) {
  switch (kind) {
  case SFX_K_FETCH_ROM: case SFX_K_FETCH_RAM: case SFX_K_HIT: return CORE_ACC_READ;
  case SFX_K_RAM_ACCESS: case SFX_K_RAM_CE: case SFX_K_RAM_CE_LOAD: case SFX_K_PLANE: case SFX_K_FILL_BYTE: case SFX_K_FILL_TAIL: case SFX_K_RPIX_TAIL: return CORE_ACC_WRITE;
  default: return CORE_ACC_IDLE;
  }
}
/* publish the steps pub_from..to-1 of the instruction as one unit through the scheduler's publisher (core_publish_unit, as the SA-1's publish_range): the first part takes every event kind at its start,
 * a later part (the rest of an instruction a catch-up cut) the catch-up announcement where the row gsu_catchup_edge cuts at steps */
static void publish_range(CoreGsu *w, unsigned to) {
  const unsigned from = w->pub_from;
  if (to <= from) return;
  const uint64_t later = (!w->fx->fpga && !w->fx->mesence) ? QM_EVENT_BIT(QM_EVENT_ANNOUNCE) : 0u;   /* the row gsu_catchup_edge */
  const CoreDevStepRows rows = { from ? later : QM_ANY_EVENT, later, from ? 0u : QM_EDGE_MEMBER_END, 0u };
  core_dev_unit_build_steps(&w->unit, &s_unit_ops, QM_UNIT_INSN, QM_PART_SUPERFX, core_log_clock(&w->log), &w->part, QM_SHAPE_INSN, 0, 0, w->dp + from, w->dplen + from, to - from, &rows);
  w->unit.first = from; w->unit.owner = w;
  core_publish_unit(&w->sched, &w->sched.member[0], &w->unit.insn.unit);
  core_part_sync(&w->part, &w->log);
  w->pub_from = to;
  w->units++;
}
static void leave_units(CoreGsu *w) { if (w->pubmode) { publish_range(w, w->kpred); w->pubmode = 0; } }
static void pred_fail(CoreGsu *w, const char *what, unsigned k, const SfxStepPred *got) {
  char m[200];
  snprintf(m, sizeof m, "GSU: the steps of the instruction differ from its prediction (%s; step %u: recorded %u/%u, predicted %u/%u of %d)", what, k, got ? got->kind : 0u, got ? got->clocks : 0u,
           k < (unsigned)w->npred ? w->pred[k].kind : 0u, k < (unsigned)w->npred ? w->pred[k].clocks : 0u, w->npred);
  core_fail(m);
  if (w->pubmode) { publish_range(w, w->kpred < (unsigned)w->npred ? w->kpred : (unsigned)w->npred); w->pubmode = 0; }
  w->npred = -1;
}
static void t_decode(void *ctx, const SfxStepPred *steps, int n) {
  CoreGsu *w = ctx;
  if (w->npred >= 0 && w->kpred != (unsigned)w->npred) pred_fail(w, "an idle quantum ended short", w->kpred, NULL);
  w->decoded++;
  w->kpred = 0; w->pub_from = 0; w->pubmode = 0;
  if (n < 0) { w->npred = -1; w->unpredicted++; return; }
  memcpy(w->pred, steps, (size_t)n * sizeof *steps);
  w->npred = n;
  uint64_t g = w->g;
  for (int i = 0; i < n; i++) {
    w->dp[i] = (CoreDevPred){ step_type(steps[i].kind), 0, 0, steps[i].kind };
    w->dplen[i] = (uint32_t)(at_clock(w, g + steps[i].clocks) - at_clock(w, g));
    g += steps[i].clocks;
  }
  if (n == 1 && steps[0].kind == SFX_K_IDLE) return;   /* an idle quantum: runs of them are one held entry */
  /* an instruction: the log up to its start (the idle before it), then its steps are published as units; where the log is already past the start the steps go per step as entries */
  flush_held(w, UINT64_MAX);
  const uint64_t start = at_clock(w, w->g), lc = core_log_clock(&w->log);
  if (lc < start) { const QmEntry gap = { lc, start - lc, 0, 0, 0, QM_PART_SUPERFX, QM_PART_SUPERFX, 0 }; core_log_append(&w->log, &gap); }
  w->pubmode = lc <= start;
}
static void t_access(void *ctx, uint32_t addr, int write) { (void)addr; (void)write; ((CoreGsu *)ctx)->instructions += 0; }
static void t_insn(void *ctx, int phase) {
  CoreGsu *w = ctx;
  if (phase == 1) {
    w->instructions++;
    if (w->npred >= 0 && !superfx_nc_perturbed(w->fx) && w->kpred != (unsigned)w->npred) pred_fail(w, "fewer steps than predicted", w->kpred, NULL);
    if (w->pubmode && w->npred >= 0) publish_range(w, (unsigned)w->npred);
    w->pubmode = 0;
    w->npred = -2;
  }
}
/* the clock an event of the processor is at: the S-CPU's access being served (a register read that clears the line), else where the processor is (its last step's end) */
static uint64_t t_now(void *ctx) { CoreGsu *w = ctx; return w->at ? w->at : at_clock(w, w->g); }

/* the leaf's line announcements -> TO_CPU entries, in start order */
static uint64_t horizon(const CoreGsu *w);
static void post_lines(CoreGsu *w) {
  int posted = 0;
  for (uint32_t i = 0; i < w->ann.count;) {
    AnnounceEntry *a = ann_at(&w->ann, i);
    if (a->what != ANN_IRQ) { ann_remove(&w->ann, i); continue; }
    uint64_t t = a->time;
    if (t < w->posted) t = w->posted;
    if (core_link_post(&w->link, CORE_LINK_LINE, CORE_GSU_TO_CPU_IRQ, a->value, 0, t) == CORE_LINK_POSTED) { w->posted = t; posted = 1; }
    w->ann.wire = a->value;
    ann_remove(&w->ann, i);
  }
  const uint64_t h = horizon(w);   /* an access may start or stop the processor (R15, CFGR): the quiet horizon follows it, not only the acks */
  if (h != w->link.horizon) {
    w->link.horizon = h;
    if (h == 0 && w->cpu_sched) core_sched_pull(w->cpu_sched, core_sched_now(w->cpu_sched));   /* started: the S-CPU's next compare takes it up */
  }
  if (posted && w->cpu_sched) core_sched_pull(w->cpu_sched, w->posted);
}
/* the processor run to `t` (never set back: an access earlier than the clock it has been brought to finds it ahead and observes it there) */
static void run_to(CoreGsu *w, uint64_t t) {
  SuperFx *f = w->fx;
  if (t <= f->master_clock) return;
  if (w->clk->gsu == w->clk->master) { superfx_sync(f, t); return; }
  /* a processor clock is not a master clock: the reference simulator keeps `clock` as the processor's clocks times the S-CPU's frequency less the master clocks times its own
   * (superfx/timing.cpp:17, cpu/timing.cpp:21-25) and runs it while that is negative; the leaf's credit is that, rounded up to whole processor clocks */
  w->x += (int64_t)(t - f->master_clock) * (int64_t)w->clk->gsu;
  const int64_t fc = (int64_t)w->clk->master;
  const int64_t c0 = w->x >= 0 ? (w->x + fc - 1) / fc : -((-w->x) / fc);
  f->clock_credit = c0; f->master_clock = t;
  superfx_nc_sync(f);
  w->x -= (c0 - f->clock_credit) * fc;
}
/* the quiet horizon of the line: none while the GSU cannot raise it, else unknown */
static uint64_t horizon(const CoreGsu *w) { return superfx_irq_possible(w->fx) ? 0 : ANNOUNCE_NEVER; }

/* the processor and its log brought to `t` by an S-CPU access (no ack: the link's catch-up acks); a log already past t stays */
static void advance(CoreGsu *w, uint64_t t) {
  run_to(w, t);
  post_lines(w);
  if (w->pubmode) publish_range(w, w->kpred);   /* the instruction a catch-up cut: the steps made so far */
  flush_held(w, t);
  const uint64_t lc = core_log_clock(&w->log);
  if (lc < t) {   /* nothing ran (the processor is ahead, or time before its first step): the span */
    const QmEntry g = { lc, t - lc, 0, SFX_K_IDLE, 0, QM_PART_SUPERFX, QM_PART_SUPERFX, 0 };
    core_log_append(&w->log, &g);
  }
  core_part_sync(&w->part, &w->log);
}
uint64_t core_gsu_catch_up(CoreGsu *w, uint64_t target) {
  w->catch_ups++;
  advance(w, target);
  core_link_ack(&w->link, target, 0, 0, horizon(w));   /* where the call was asked to bring it (the processor may be ahead: an access served it at its clock) */
  return target;
}
int core_gsu_line_peek(CoreGsu *w, uint64_t limit, uint64_t *due) {
  core_gsu_bring(w, limit + 1);   /* the synchronization the limit stands for is one clock after it (the entries ending there are not seen) */
  QmEntry e;
  if (!core_cursor_peek(&w->link.q[CORE_LINK_TO_CPU].cur, &e) || e.start > limit || e.arg != 1u) return 0;
  *due = e.start;
  return 1;
}
void core_gsu_bring(CoreGsu *w, uint64_t t) {
  CoreLinkAck a;
  core_gsu_catch_up(w, t);
  if (core_link_take_ack(&w->link, &a)) w->link.horizon = a.horizon;
}
void core_gsu_attach_sched(CoreGsu *w, struct CoreSched *s) { w->cpu_sched = s; }

/* ---- the S-CPU's side (the Game Pak's map on a Super FX board: the old core's cart.c) ---- */
static inline int is_io(uint8_t bank, uint16_t adr) { return (bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) && adr >= 0x3000 && adr <= 0x32ff; }
static inline int is_ram(uint8_t bank, uint16_t adr) {
  return bank == 0x70 || bank == 0x71 || bank == 0xf0 || bank == 0xf1 || (adr >= 0x6000 && adr < 0x8000 && (bank < 0x40 || (bank >= 0x80 && bank < 0xc0)));
}
static inline int is_rom(uint8_t bank, uint16_t adr) { return adr >= 0x8000 || (bank & 0x7f) >= 0x40; }
static inline uint32_t ram_off(uint8_t bank, uint16_t adr) { return (bank == 0x70 || bank == 0x71 || bank == 0xf0 || bank == 0xf1) ? ((uint32_t)(bank & 1) << 16) | adr : (uint32_t)(adr & 0x1fff); }
static inline uint32_t rom_off(uint8_t bank, uint16_t adr) { const uint8_t b = bank & 0x7f; return b < 0x40 ? ((uint32_t)b << 15) | (adr & 0x7fff) : ((uint32_t)(b - 0x40) << 16) | adr; }
int core_gsu_space(uint32_t a24) { const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24; return is_io(bank, adr) || is_ram(bank, adr) || is_rom(bank, adr); }
int core_gsu_timed(const CoreGsu *w, uint32_t a24) {
  const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24; const SuperFx *f = w->fx;
  if (is_io(bank, adr)) return 1;
  if (is_ram(bank, adr)) return (f->sfr & 0x20u) || f->romcl || f->ramcl;
  return is_rom(bank, adr) && (f->sfr & 0x20u) && (f->scmr & 0x10u);
}
uint8_t core_gsu_cpu_read(CoreGsu *w, uint32_t a24, uint8_t open_bus, uint64_t t) {
  const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24; SuperFx *f = w->fx;
  w->accesses++;
  if (is_io(bank, adr)) { advance(w, t); w->at = t; const uint8_t v = superfx_cpu_read_io(f, adr); w->at = 0; post_lines(w); return v; }
  if (is_ram(bank, adr)) { if ((f->sfr & 0x20u) || f->romcl || f->ramcl) advance(w, t); return superfx_cpu_read_ram(f, ram_off(bank, adr), open_bus); }
  if ((f->sfr & 0x20u) && (f->scmr & 0x10u)) advance(w, t);
  return superfx_cpu_read_rom(f, rom_off(bank, adr), 0);
}
void core_gsu_cpu_write(CoreGsu *w, uint32_t a24, uint8_t v, uint64_t t) {
  const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24; SuperFx *f = w->fx;
  w->accesses++;
  if (is_io(bank, adr)) { advance(w, t); w->at = t; superfx_cpu_write_io(f, adr, v); w->at = 0; post_lines(w); return; }
  if (is_ram(bank, adr)) { if ((f->sfr & 0x20u) || f->romcl || f->ramcl) advance(w, t); superfx_cpu_write_ram(f, ram_off(bank, adr), v); }
}
int core_gsu_cpu_peek(CoreGsu *w, uint32_t a24, uint8_t *out) {
  const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24;
  if (is_io(bank, adr)) return 0;
  if (is_ram(bank, adr)) { *out = superfx_cpu_read_ram(w->fx, ram_off(bank, adr), *out); return 1; }
  if (!is_rom(bank, adr)) return 0;
  *out = superfx_cpu_read_rom(w->fx, rom_off(bank, adr), 0);
  return 1;
}

/* ---- the participant ---- */
static void op_reset(QmParticipant *p) {
  CoreGsu *w = (CoreGsu *)p;
  superfx_reset(w->fx);
  w->fx->master_clock = core_log_clock(&w->log); w->fx->clock_credit = 0;   /* the processor starts at the log's end */
  w->g = w->fx->master_clock * w->clk->gsu / w->clk->master; w->x = 0;
  w->held.length = 0;
}
/* the leaf's state is in the cart's block (cart_saveload -> superfx_saveload + the instruction in flight); here the wrapper's own: the held step and the posting clock */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreGsu *w = (CoreGsu *)p;
  sli->func(sli, &w->held, sizeof w->held); sli->func(sli, &w->posted, sizeof w->posted); sli->func(sli, &w->g, sizeof w->g); sli->func(sli, &w->x, sizeof w->x);
  if (sli->loading) { memset(&w->ann, 0, sizeof w->ann); w->npred = -2; w->kpred = 0; w->pubmode = 0; w->pub_from = 0; }
}
static uint64_t op_catch_up(QmParticipant *p, uint64_t target) { return core_gsu_catch_up((CoreGsu *)p, target); }
static uint8_t op_read(QmParticipant *p, uint32_t adr, uint64_t at) { (void)p; (void)adr; (void)at; return 0; }
static void op_write(QmParticipant *p, uint32_t adr, uint8_t v, uint64_t at) { (void)p; (void)adr; (void)v; (void)at; }
static uint64_t op_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; (void)what; (void)now; return ANNOUNCE_NEVER; }   /* the link answers */
const QmParticipantOps core_gsu_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

int core_gsu_init(CoreGsu *w, SuperFx *fx, DevRef cost, DevRef exec) {
  memset(w, 0, sizeof *w);
  w->fx = fx; w->cost = cost; w->exec = exec;
  w->rows = sfx_cost_rows(shape_ref_name((ShapeRef)cost));
  w->clk = sfx_clock_ratio(shape_ref_name((ShapeRef)cost));
  if (!w->clk) { core_fail("GSU: no clock ratio for the engine"); return 0; }
  if (!w->rows) { core_fail("GSU: no cost table for the engine"); return 0; }
  for (unsigned k = 0; k < SFX_K_COUNT; k++) { w->len[k][0] = w->rows[k].len[0]; w->len[k][1] = w->rows[k].len[1]; }
  if (!s_unit_ops.piece) core_dev_unit_ops_init(&s_unit_ops);
  w->npred = -2;
  w->time = (SuperFxTime){ w->len, w, t_step, t_access, t_insn, t_now, t_decode };
  fx->fpga = cost == DEV_REF_FPGA;   /* the timing numbering: the hardware's (MiSTer) or the reference simulator's */
  fx->oc_pct = 100;
  superfx_set_time(fx, &w->time);
  superfx_set_link(fx, &w->ann);
  qm_part_init(&w->part, &core_gsu_ops, QM_PART_SUPERFX);
  core_log_init(&w->log, 0);
  core_sched_init(&w->sched);
  if (!core_sched_add(&w->sched, &w->part, &w->log)) { core_log_free(&w->log); return 0; }
  if (!core_link_init(&w->link, QM_PART_SUPERFX, k_decl, sizeof k_decl / sizeof k_decl[0], w, w)) { core_log_free(&w->log); return 0; }
  return 1;
}
void core_gsu_free(CoreGsu *w) {
  if (!w->fx) return;
  core_link_free(&w->link); core_log_free(&w->log);
  superfx_set_time(w->fx, NULL); superfx_set_link(w->fx, NULL);
  w->fx = NULL;
}
#else
typedef int core_gsu_disabled;
#endif

/* core_msu1.c: the MSU-1 participant (core_msu1.h). The SA-1's wrapper methodology, as core_dsp1.c: caught up by the S-CPU, a local scheduler only as the publishing context. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_msu1.h"
#include "core_sched.h"
#include "snes/em_model.h"
#include "snes/em_engines.h"

/* ---- the chip's time: the leaf names the kind of each step, the length is the cost table's; the steps are units (core_dev_cpu.h) published on the wrapper's own scheduler ---- */
static QmUnitOps s_unit_ops;
/* the chip's clock n in the log's units: a clock lasts master / msu1 master clocks */
static inline uint64_t at_clock(const CoreMsu1 *w, uint64_t n) { return n * w->clk->master / w->clk->msu1; }
/* the run of idle clocks (one held unit: its start and length) up to `upto` (a master clock): the shared publisher skips what the log already covers and spans a gap; what is not yet published stays held */
static void flush_held(CoreMsu1 *w, uint64_t upto) {
  if (!w->held.length) return;
  const CoreDevPred p = { CORE_ACC_IDLE, 0, 0, MSU1_K_IDLE }; const uint32_t len = (uint32_t)w->held.length;
  const CoreDevStepRows rows = { QM_ANY_EVENT, 0u, QM_EDGE_MEMBER_END, 0u };   /* msu1_catchup_edge: no cut inside a tick (a run of them is cut only where a catch-up falls) */
  core_dev_unit_build_steps(&w->idle_unit, &s_unit_ops, QM_UNIT_INSN, QM_PART_MSU1, w->held.start, &w->part, QM_SHAPE_INSN, 0, 0, &p, &len, 1, &rows);
  w->idle_unit.owner = w;
  if (core_dev_publish_front(&w->sched, &w->sched.member[0], &w->idle_unit, &w->log, QM_PART_MSU1, upto)) w->held.length = 0;
  core_part_sync(&w->part, &w->log);
}
/* the step recorded since the last publication, as one unit: every event kind at its start; a catch-up falling inside the tick does not cut it */
static void publish_unit(CoreMsu1 *w) {
  if (!w->ndp) return;
  const CoreDevStepRows rows = { QM_ANY_EVENT, 0u, QM_EDGE_MEMBER_END, 0u };
  core_dev_unit_build_steps(&w->unit, &s_unit_ops, QM_UNIT_INSN, QM_PART_MSU1, at_clock(w, w->win_g), &w->part, QM_SHAPE_INSN, 0, 0, &w->dp, &w->dplen, 1, &rows);
  w->unit.owner = w;
  core_dev_publish_front(&w->sched, &w->sched.member[0], &w->unit, &w->log, QM_PART_MSU1, UINT64_MAX);
  core_part_sync(&w->part, &w->log);
  w->ndp = 0;
  w->units++;
}
static void pred_fail(CoreMsu1 *w, const char *what, unsigned kind, unsigned clocks) {
  char m[200];
  snprintf(m, sizeof m, "MSU-1: the step of the unit differs from its prediction (%s; recorded %u/%u, predicted %u/%u)", what, kind, clocks, w->npred > 0 ? w->pred.kind : 0u, w->npred > 0 ? w->pred.clocks : 0u);
  core_fail(m);
  w->npred = -1;
}
static void t_step(void *ctx, unsigned kind, unsigned clocks) {
  CoreMsu1 *w = ctx;
  if (kind == MSU1_K_REG) {   /* a register access: made inside the S-CPU's access, no length of its own (a length would have no wait to be charged to) */
    if (clocks) core_fail("MSU-1: a register access with a length (the wrapper has no wait to charge it to)");
    w->steps++; w->kind_steps[MSU1_K_REG]++;
    return;
  }
  if (w->npred >= 0) {
    if (w->seen) pred_fail(w, "more steps than predicted", kind, clocks);
    else if (w->pred.kind != kind || w->pred.clocks != clocks) pred_fail(w, "a different step", kind, clocks);
    else w->seen = 1;
  }
  w->steps++; w->kind_steps[kind < MSU1_K_COUNT ? kind : 0]++;
  const uint64_t start = at_clock(w, w->g), len = at_clock(w, w->g + clocks) - start;
  if (kind == MSU1_K_IDLE) {   /* a run of idle ticks between units is one unit */
    w->g += clocks; w->ticks += clocks;
    if (!len) return;
    if (w->held.length && w->held.start + w->held.length == start) { w->held.length += len; return; }
    flush_held(w, UINT64_MAX);
    w->held = (QmEntry){ start, len, 0, MSU1_K_IDLE, 0, QM_PART_MSU1, QM_PART_MSU1, 0 };
    return;
  }
  flush_held(w, UINT64_MAX);   /* the idle run before it first */
  w->win_g = w->g;
  w->dp = (CoreDevPred){ CORE_ACC_IDLE, 0, 0, kind };
  w->dplen = (uint32_t)len;
  w->ndp = 1;
  w->g += clocks; w->ticks += clocks;
}
/* ---- the decode-ahead: the unit's step, named before it runs; the recorded step is checked against it ---- */
static void t_decode(void *ctx, const Msu1StepPred *steps, int n) {
  CoreMsu1 *w = ctx;
  w->decoded++;
  w->seen = 0;
  w->inst = !(n == 1 && steps[0].kind == MSU1_K_IDLE);
  if (n != 1) { w->npred = -1; return; }
  w->pred = steps[0]; w->npred = 1;
}
static void t_insn(void *ctx, int phase) {
  CoreMsu1 *w = ctx;
  if (phase == 0) return;
  if (w->npred >= 0 && !w->seen) pred_fail(w, "fewer steps than predicted", 0, 0);
  publish_unit(w);
  w->inst = 0;
  w->npred = -2;
}
/* a stream frame the tick read: counted and hashed over the float bit patterns (FNV-1a 64: left, then right, each 4 bytes little-endian) */
static void t_frame(void *ctx, float l, float r) {
  CoreMsu1 *w = ctx;
  uint32_t b[2];
  memcpy(&b[0], &l, 4); memcpy(&b[1], &r, 4);
  for (unsigned i = 0; i < 2; i++) for (unsigned k = 0; k < 4; k++) { w->stream_hash ^= (b[i] >> (8 * k)) & 0xffu; w->stream_hash *= 0x100000001b3ull; }
  w->stream_frames++;
}

/* the chip run to `t` (never set back: an access earlier than the clock it has been brought to finds it ahead and observes it there) */
static void run_to(CoreMsu1 *w, uint64_t t) {
  if (t <= w->mc) return;
  /* a chip clock is not a master clock: the reference simulator keeps `clock` as the chip's clocks times the S-CPU's frequency less the master clocks times its own (msu1.cpp:50-52, cpu/timing.cpp:47-50)
   * and runs a tick while that is negative; the leaf's credit is that, rounded up to whole chip clocks */
  w->x += (int64_t)(t - w->mc) * (int64_t)w->clk->msu1;
  const int64_t fc = (int64_t)w->clk->master;
  const int64_t c0 = w->x >= 0 ? (w->x + fc - 1) / fc : -((-w->x) / fc);
  w->mc = t;
  msu1_chip_set_credit(&w->chip, c0);
  msu1_chip_sync(&w->chip);
  w->x -= (c0 - msu1_chip_credit(&w->chip)) * fc;
}

/* the chip and its log brought to `t` by an S-CPU access; a log already past t stays */
static void advance(CoreMsu1 *w, uint64_t t) {
  run_to(w, t);
  publish_unit(w);
  flush_held(w, t);
  const uint64_t lc = core_log_clock(&w->log);
  if (lc < t) {   /* nothing ran (the chip is ahead, or time before its first step): the span */
    const QmEntry g = { lc, t - lc, 0, MSU1_K_IDLE, 0, QM_PART_MSU1, QM_PART_MSU1, 0 };
    core_log_append(&w->log, &g);
  }
  core_part_sync(&w->part, &w->log);
}
uint64_t core_msu1_catch_up(CoreMsu1 *w, uint64_t target) {
  w->catch_ups++;
  advance(w, target);
  return target;
}
void core_msu1_bring(CoreMsu1 *w, uint64_t t) { core_msu1_catch_up(w, t); }

/* ---- the S-CPU's side (sfc/cartridge/load.cpp:726-730 loadMSU1: bus.map(readIO, writeIO, "00-3f,80-bf:2000-2007") on every board that has the data file) ---- */
int core_msu1_space(uint32_t a24) { const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24; return (bank & 0x7f) < 0x40 && adr >= 0x2000 && adr <= 0x2007; }
uint8_t core_msu1_cpu_read(CoreMsu1 *w, uint32_t a24, uint64_t t) {
  w->accesses++;
  if (t) advance(w, t);
  return msu1_chip_read(&w->chip, a24 & 7u);
}
void core_msu1_cpu_write(CoreMsu1 *w, uint32_t a24, uint8_t v, uint64_t t) {
  w->accesses++;
  if (t) advance(w, t);
  msu1_chip_write(&w->chip, a24 & 7u, v);
}

/* ---- the participant ---- */
static void op_reset(QmParticipant *p) {
  CoreMsu1 *w = (CoreMsu1 *)p;
  msu1_chip_power(&w->chip);
  w->mc = core_log_clock(&w->log);   /* the chip starts at the log's end */
  w->g = w->mc * w->clk->msu1 / w->clk->master; w->x = 0;
  w->held.length = 0;
}
/* bsnes serializes the chip's registers and its thread's clock (sfc/coprocessor/msu1/serialization.cpp:54-77) and reopens the files at the loaded offsets (dataOpen, audioOpen: the error flag and the loop offset are
 * recomputed from the track file); the wrapper's own state is the held run, the clocks and the stream's count */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreMsu1 *w = (CoreMsu1 *)p;
  Msu1Chip *c = &w->chip;
  sli->func(sli, &w->held, sizeof w->held); sli->func(sli, &w->g, sizeof w->g); sli->func(sli, &w->x, sizeof w->x); sli->func(sli, &w->mc, sizeof w->mc);
  sli->func(sli, &c->data_seek, sizeof c->data_seek); sli->func(sli, &c->data_read, sizeof c->data_read);
  sli->func(sli, &c->play_off, sizeof c->play_off); sli->func(sli, &c->loop_off, sizeof c->loop_off);
  sli->func(sli, &c->track, sizeof c->track); sli->func(sli, &c->volume, sizeof c->volume);
  sli->func(sli, &c->resume_track, sizeof c->resume_track); sli->func(sli, &c->resume_off, sizeof c->resume_off);
  sli->func(sli, &c->err, sizeof c->err); sli->func(sli, &c->play, sizeof c->play); sli->func(sli, &c->repeat, sizeof c->repeat);
  sli->func(sli, &c->audio_busy, sizeof c->audio_busy); sli->func(sli, &c->data_busy, sizeof c->data_busy);
  if (sli->loading) { msu1_chip_reload(c); w->npred = -2; w->inst = 0; w->ndp = 0; w->seen = 0; }
}
static uint64_t op_catch_up(QmParticipant *p, uint64_t target) { return core_msu1_catch_up((CoreMsu1 *)p, target); }
static uint8_t op_read(QmParticipant *p, uint32_t adr, uint64_t at) { (void)p; (void)adr; (void)at; return 0; }
static void op_write(QmParticipant *p, uint32_t adr, uint8_t v, uint64_t at) { (void)p; (void)adr; (void)v; (void)at; }
static uint64_t op_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; (void)what; (void)now; return ANNOUNCE_NEVER; }   /* no line to the S-CPU: nothing is due */
const QmParticipantOps core_msu1_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

/* the engine's value of a header row (device work is bsnes-only for now: the borrowing engines hold the bsnes rows) */
static int row_value(unsigned id, int64_t *out) {
  const DevExecUnit *u = em_dev_unit_for(EM_DEV_MSU1, "bsnes");
  for (unsigned i = 0; u && i < u->nrules; i++) if (u->rules[i].id == id && u->rules[i].kind == EM_RK_VALUE) { *out = u->rules[i].value; return 1; }
  return 0;
}
int core_msu1_init(CoreMsu1 *w, const char *base, DevRef cost, DevRef exec) {
  memset(w, 0, sizeof *w);
  w->cost = cost; w->exec = exec;
  w->rows = msu1_cost_rows(shape_ref_name((ShapeRef)cost));
  w->clk = msu1_clock_ratio(shape_ref_name((ShapeRef)cost));
  if (!w->clk) { core_fail("MSU-1: no clock ratio for the engine"); return 0; }
  if (!w->rows) { core_fail("MSU-1: no cost table for the engine"); return 0; }
  static const struct { unsigned id; int64_t want; const char *name; } k_rows[] = {
    { MSU1_R_ID_STATUS, MSU1_ID_REV2, "msu1_id_status" }, { MSU1_R_BUSY, MSU1_BUSY_NEVER, "msu1_busy" }, { MSU1_R_DATA_PORT, MSU1_DATA_CLAMP, "msu1_data_port" },
    { MSU1_R_TRACK_OPEN, MSU1_TRACK_STRICT, "msu1_track_open" }, { MSU1_R_SELECT, MSU1_SELECT_STOPS, "msu1_select" }, { MSU1_R_CONTROL, MSU1_CONTROL_NOT_ON_ERROR, "msu1_control" },
    { MSU1_R_RESUME, MSU1_RESUME_AT_SELECT, "msu1_resume" }, { MSU1_R_SAMPLE_CLOCK, MSU1_CLOCK_THREAD, "msu1_sample_clock" }, { MSU1_R_END, MSU1_END_NEXT_TICK, "msu1_end" },
    { MSU1_R_VOLUME, MSU1_VOLUME_ZERO_AT_POWER, "msu1_volume" },
    { MSU1_R_LOOP_OFFSET, MSU1_LOOP_FIELD32, "msu1_loop_offset" }, { MSU1_R_PARTIAL_FRAME, MSU1_PARTIAL_ZERO, "msu1_partial_frame" }, { MSU1_R_PLAY_CONTROL, MSU1_PLAYCTL_LIVE, "msu1_play_control" },
    { MSU1_R_RESUME_SLOT, MSU1_SLOT_SINGLE, "msu1_resume_slot" }, { MSU1_R_TICK_PHASE, MSU1_PHASE_FREE_RUN, "msu1_tick_phase" }, { MSU1_R_DATA_EMPTY, MSU1_EMPTY_PRESENT, "msu1_data_empty" },
    { MSU1_R_WINDOW, MSU1_WINDOW_EXACT, "msu1_window" }, { MSU1_R_RESET, MSU1_RESET_POWER, "msu1_reset" }, { MSU1_R_STATE, MSU1_STATE_REGS, "msu1_state" } };
  for (unsigned i = 0; i < sizeof k_rows / sizeof k_rows[0]; i++) {
    int64_t v;
    if (!row_value(k_rows[i].id, &v) || v != k_rows[i].want) { char m[160]; snprintf(m, sizeof m, "MSU-1: the engine's %s is not the value this wrapper implements", k_rows[i].name); core_fail(m); return 0; }
  }
  for (unsigned k = 0; k < MSU1_K_COUNT; k++) w->len[k] = w->rows[k].len;
  if (w->len[MSU1_K_REG]) { core_fail("MSU-1: the engine's cost table gives a register access a length (the wrapper has no wait to charge it to)"); return 0; }
  if (!w->len[MSU1_K_IDLE] || !w->len[MSU1_K_STREAM] || !w->len[MSU1_K_END]) { core_fail("MSU-1: the engine's cost table gives a tick of the stream no length"); return 0; }
  if (!s_unit_ops.piece) core_dev_unit_ops_init(&s_unit_ops);
  w->npred = -2;
  w->time = (Msu1Time){ w->len, w, t_step, t_insn, t_decode, t_frame };
  w->stream_hash = 0xcbf29ce484222325ull;
  msu1_chip_set_time(&w->chip, &w->time);
  if (!msu1_chip_open(&w->chip, base)) return 0;   /* no data file: no chip */
  qm_part_init(&w->part, &core_msu1_ops, QM_PART_MSU1);
  core_log_init(&w->log, 0);
  core_sched_init(&w->sched);
  if (!core_sched_add(&w->sched, &w->part, &w->log)) { core_log_free(&w->log); msu1_chip_close(&w->chip); return 0; }
  return 1;
}
void core_msu1_free(CoreMsu1 *w) {
  msu1_chip_close(&w->chip);
  core_log_free(&w->log);
}
#else
typedef int core_msu1_disabled;
#endif

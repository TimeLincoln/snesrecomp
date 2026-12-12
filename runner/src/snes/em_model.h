/* em_model: the TOP-LEVEL execution-model specification (refactor/em-neutral3b; central-queue.md "an execution model is the top level header, devices and cost tables have their own headers
 * that are included here").
 *
 * This header includes every device header (dev_scpu.h, dev_dma.h, dev_refresh.h, dev_ppu.h, dev_apu.h, dev_sa1.h, dev_fx3.h) and every cost-table header (cost_scpu.h, cost_devices.h).
 * A device header says WHICH rows the device has: per row its id, name, kind, a generic description and its test case; it holds no value, no engine name and no citation. It also names
 * the cost-table header the device requires and, for a device CPU, the three sections of the one cut logic (entry classes, edge rows, block data). Every engine (em_bsnes.h,
 * em_mesence.h, em_fpga.h) is ONE object (EmEngine) that implements every device header: a full unit per device (a value and a citation for EVERY row, exactly once, no base: no
 * engine inherits from another, so a change to one engine's value never reaches another) and its cost tables. A row an engine does not have is a tombstone (EM_RK_REMOVED, with
 * its citation); the resolved view (em_frame.h) leaves tombstones out, so a unit's hash is the hash of the rules it has. A device an engine lacks as a whole is a DECLARED stub
 * (dev_spec.h EmStub): `unsupported` (refused at open) or `borrowed` from another engine (marked and named in the run log); a unit without rows and without a stub is a failure.
 *
 * Selecting an engine selects its object (em_engines.h em_engine_find). The cost model is selected independently: a pair (--exec-model X --cost-model Y) takes the units of X and the
 * cost tables of Y.
 *
 * The case field: the targeted test of the row = a small probe ROM that exercises the behavior (case_probe: the probe's id) and the stored golden trace of the reference
 * (case_trace: its path) that the suites compare the core's run of the probe against. Empty strings: the row has no case yet; the rows that existed when the field was
 * introduced are a frozen backlog in the test (they may lack a case), every row added after must have both. */
#ifndef SNES_EM_MODEL_H
#define SNES_EM_MODEL_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "dev_spec.h"
#include "dev_scpu.h"
#include "dev_dma.h"
#include "dev_refresh.h"
#include "dev_ppu.h"
#include "dev_apu.h"
#include "dev_sa1.h"
#include "dev_fx3.h"
#include "dev_gsu.h"
#include "dev_cx4.h"
#include "dev_dsp1.h"
#include "dev_sdd1.h"
#include "dev_msu1.h"
#include "dev_port.h"

/* One execution model: the engine's units and cost tables, per device (NULL: the engine does not mention the device, a failure for a device that has a header). The cost table of a
 * device whose cost header is not segment rows is NULL (the shape tables carry it). */
typedef struct EmEngine {
  const char *name;
  const DevExecUnit *unit[EM_DEV_COUNT];
  const DevCostTable *cost[EM_DEV_COUNT];
} EmEngine;

/* The spec of device d (its header), or NULL for a device without one. */
static inline const EmModelDev *em_model_device(EmDevice d) {
  switch (d) {
    case EM_DEV_SCPU: return &dev_scpu_spec;
    case EM_DEV_DMA: return &dev_dma_spec;
    case EM_DEV_REFRESH: return &dev_refresh_spec;
    case EM_DEV_PPU: return &dev_ppu_spec;
    case EM_DEV_APU: return &dev_apu_spec;
    case EM_DEV_SA1: return &dev_sa1_spec;
    case EM_DEV_FX3: return &dev_fx3_spec;
    case EM_DEV_SFX: return &dev_gsu_spec;
    case EM_DEV_CX4: return &dev_cx4_spec;
    case EM_DEV_DSP1: return &dev_dsp1_spec;
    case EM_DEV_SDD1: return &dev_sdd1_spec;
    case EM_DEV_MSU1: return &dev_msu1_spec;
    case EM_DEV_PORT: return &dev_port_spec;
    default: return NULL;
  }
}
/* the devices that have a header, in order */
#define EM_SPEC_NDEV 13
static inline EmDevice em_spec_device(unsigned i) {
  static const EmDevice d[EM_SPEC_NDEV] = { EM_DEV_SCPU, EM_DEV_DMA, EM_DEV_REFRESH, EM_DEV_PPU, EM_DEV_APU, EM_DEV_SA1, EM_DEV_FX3, EM_DEV_PORT, EM_DEV_SFX, EM_DEV_CX4, EM_DEV_DSP1, EM_DEV_SDD1, EM_DEV_MSU1 };
  return d[i];
}

/* The header row of `id` in device d's rows, or NULL. */
static inline const EmRowDef *em_model_row(EmDevice d, uint32_t id) {
  const EmModelDev *md = em_model_device(d);
  for (unsigned i = 0; md && i < md->nrows; i++) if (md->rows[i].id == id) return &md->rows[i];
  return NULL;
}

/* The completeness check of an engine unit against the header: every header row exactly once among the unit's OWN rules (a tombstone counts as the row), no rule
 * outside the header, no base. Returns the number of problems (0: complete); each problem is described through `report` (may be NULL) as (what, row id). */
static inline unsigned em_model_check_unit(const DevExecUnit *u, void (*report)(const char *what, uint32_t id, void *ctx), void *ctx) {
  unsigned bad = 0;
  const EmModelDev *md = u ? em_model_device(u->dev) : NULL;
  if (!md) { if (report) report("no header for the unit's device", 0, ctx); return 1; }
  if (u->stub && u->nrules) { if (report) report("a stub holds no rule", 0, ctx); return 1; }
  if (u->base) { bad++; if (report) report("the unit has a base: an engine inherits from no other engine", 0, ctx); }
  if (u->stub) {   /* a declared stub: an engine without the device holds no rule, and says unsupported or from which engine it borrows */
    if (u->stub == EM_STUB_UNSUPPORTED && !u->stub_from) return bad;
    if (u->stub == EM_STUB_BORROWED && u->stub_from && *u->stub_from) return bad;
    if (report) report("a stub that is neither unsupported nor borrowed from a named engine", 0, ctx);
    return bad + 1;
  }
  for (unsigned i = 0; i < md->nrows; i++) {
    unsigned n = 0;
    for (unsigned r = 0; r < u->nrules; r++) n += u->rules[r].id == md->rows[i].id;
    if (n != 1) { bad++; if (report) report(n ? "row given more than once" : "row missing", md->rows[i].id, ctx); }
  }
  for (unsigned r = 0; r < u->nrules; r++) {
    const DevEmRule *x = &u->rules[r];
    const EmRowDef *d = em_model_row(u->dev, x->id);
    if (!d) { bad++; if (report) report("rule not in the header", x->id, ctx); continue; }
    if (x->kind != EM_RK_REMOVED && x->kind != d->kind) { bad++; if (report) report("rule kind differs from the header's", x->id, ctx); }
    if (!x->cite || !*x->cite) { bad++; if (report) report("rule without a citation", x->id, ctx); }
  }
  return bad;
}

/* The device-header check: a device CPU defines its three sections (or names the step that does), every device names its cost-table header, rows have distinct ids and names.
 * Returns the number of problems. */
static inline unsigned em_model_check_spec(const EmModelDev *md, void (*report)(const char *what, uint32_t id, void *ctx), void *ctx) {
  unsigned bad = 0;
  if (!md || !md->id || !*md->id || !md->kind) { if (report) report("a device header without an id or kind", 0, ctx); return 1; }
  if (!md->cost || md->cost->dev != md->dev || !md->cost->name || !md->cost->kind) { bad++; if (report) report("a device header without its cost-table header", 0, ctx); }
  else if (md->cost->kind == EM_COST_SEGMENTS && (!md->cost->segs || !md->cost->nsegs)) { bad++; if (report) report("a segment cost header without segments", 0, ctx); }
  else if (md->cost->kind != EM_COST_SEGMENTS && (!md->cost->tables || !*md->cost->tables)) { bad++; if (report) report("a cost header that names no carrier table", 0, ctx); }
  if (md->kind == EM_DK_CPU) {
    const EmSection *sec[3] = { &md->entry_classes, &md->edge_rows, &md->block_data };
    for (unsigned i = 0; i < 3; i++)
      if ((sec[i]->state != EM_SEC_DEFINED && sec[i]->state != EM_SEC_PENDING) || !sec[i]->where || !*sec[i]->where) { bad++; if (report) report("a device CPU section is neither defined nor pending with a named step", i, ctx); }
  }
  for (unsigned i = 0; i < md->nrows; i++)
    for (unsigned j = 0; j < i; j++)
      if (md->rows[j].id == md->rows[i].id || !strcmp(md->rows[j].name, md->rows[i].name)) { bad++; if (report) report("header ids and names are distinct", md->rows[i].id, ctx); }
  return bad;
}

/* The cost table of one engine against its device's cost-table header: for segment rows every required segment has a row in the resolved table (the table's base chain applied) and no row
 * has a segment the header does not name; for the other states the engine's table, if any, has no rows. Returns the number of problems. */
static inline unsigned em_model_check_cost(const EmCostSpec *cs, const DevCostTable *t, void (*report)(const char *what, uint32_t id, void *ctx), void *ctx) {
  unsigned bad = 0;
  if (!cs) { if (report) report("no cost header", 0, ctx); return 1; }
  if (cs->kind != EM_COST_SEGMENTS) {
    if (t && t->nrows) { bad++; if (report) report("a table with rows for a device whose cost header names shape tables", 0, ctx); }
    return bad;
  }
  if (!t) { if (report) report("the engine has no cost table for a device with a segment cost header", 0, ctx); return 1; }
  for (unsigned i = 0; i < cs->nsegs; i++) {
    unsigned n = 0;
    for (const DevCostTable *c = t; c; c = c->base) for (unsigned r = 0; r < c->nrows; r++) n += c->rows[r].seg == cs->segs[i].seg;
    if (cs->segs[i].required && !n) { bad++; if (report) report("a required segment has no row", cs->segs[i].seg, ctx); }
  }
  for (const DevCostTable *c = t; c; c = c->base)
    for (unsigned r = 0; r < c->nrows; r++) {
      unsigned known = 0;
      for (unsigned i = 0; i < cs->nsegs; i++) known |= c->rows[r].seg == cs->segs[i].seg;
      if (!known) { bad++; if (report) report("a cost row with a segment the header does not name", c->rows[r].seg, ctx); }
    }
  return bad;
}

/* An engine against the whole spec: every device header has a unit (rows or a declared stub; a borrowed stub names an engine that is not the engine itself) and its cost table. */
static inline unsigned em_model_check_engine(const EmEngine *e, void (*report)(const char *what, uint32_t id, void *ctx), void *ctx) {
  unsigned bad = 0;
  for (unsigned i = 0; i < EM_SPEC_NDEV; i++) {
    const EmDevice d = em_spec_device(i);
    const EmModelDev *md = em_model_device(d);
    if (!e->unit[d]) { bad++; if (report) report("the engine has no unit for a device header", d, ctx); continue; }
    if (e->unit[d]->dev != d) { bad++; if (report) report("a unit of another device", d, ctx); continue; }
    bad += em_model_check_unit(e->unit[d], report, ctx);
    if (e->unit[d]->stub == EM_STUB_BORROWED && e->unit[d]->stub_from && !strcmp(e->unit[d]->stub_from, e->name)) { bad++; if (report) report("an engine borrows a device from itself", d, ctx); }
    bad += em_model_check_cost(md->cost, e->cost[d], report, ctx);
  }
  return bad;
}
#endif

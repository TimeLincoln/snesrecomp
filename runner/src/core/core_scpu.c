/* core_scpu.c: see core_scpu.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_scpu.h"
#include "shapes/source_summary.h"

/* ---- the recording bus interp816 runs on ---- */
static void rec_add(CoreScpu *c, uint8_t type, uint32_t addr) {
  if (c->nrec < CORE_SCPU_MAX_CYCLES + 8) { c->rec[c->nrec].type = type; c->rec[c->nrec].addr = addr; c->nrec++; }
  /* the idleIRQ variant: the interrupt is pending from the start of the opcode's last cycle (interp816 reads PC instead of idling) */
  if (c->raise && c->nrec == 1) { if (c->raise == 1) c->cpu->irqWanted = true; else c->cpu->nmiWanted = true; }
}
static uint8_t rec_read(void *mem, uint32_t a) {
  CoreScpu *c = mem;
  rec_add(c, CORE_ACC_READ, a & 0xffffffu);
  return c->bus.read(c->bus.ctx, a & 0xffffffu);
}
static void rec_write(void *mem, uint32_t a, uint8_t v) {
  CoreScpu *c = mem;
  rec_add(c, CORE_ACC_WRITE, a & 0xffffffu);
  c->bus.write(c->bus.ctx, a & 0xffffffu, v);
}
static void rec_idle(void *mem) {
  CoreScpu *c = mem;
  rec_add(c, CORE_ACC_IDLE, 0);
}
static bool rec_peek(void *ctx, uint32_t a, uint8_t *out) { const CoreScpu *c = ctx; return c->bus.peek(c->bus.ctx, a & 0xffffffu, out); }

/* ---- the instruction unit: kind data is the cycle list; its edges are the exact ones of this execution ---- */
static void insn_piece(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  const CoreInsnUnit *iu = (const CoreInsnUnit *)u;
  uint64_t b = 0;
  for (uint32_t k = 0; k < iu->ncyc; k++) {
    const uint64_t e = b + iu->cyc[k].len, lo = from > b ? from : b, hi = to < e ? to : e;
    if (lo < hi) {   /* a cycle cut by an event appears as two entries, one per side */
      QmEntry en = { at + (lo - from), hi - lo, lo, k, iu->cyc[k].addr, u->base.kind, u->base.producer, iu->cyc[k].type };
      qm_sink_append(sink, &en);
    }
    b = e;
  }
  u->resume_pos = (uint32_t)to;
}
static const QmEdge *insn_edges(const QmUnit *u, unsigned *n) {
  const CoreInsnUnit *iu = (const CoreInsnUnit *)u;
  *n = iu->nedge;
  return iu->edge;
}
static QmUnitOps s_insn_ops;   /* the shared defaults with piece and edges overridden: the only behavior that differs */
static void insn_ops_init(void) {
  if (s_insn_ops.piece) return;
  s_insn_ops = qm_unit_default_ops;
  s_insn_ops.piece = insn_piece;
  s_insn_ops.edges = insn_edges;
}

/* ---- participant ops ---- */
static CoreScpu *scpu_of(QmParticipant *p) { return (CoreScpu *)p; }
static void op_reset(QmParticipant *p) { interp816_reset(scpu_of(p)->cpu); }
/* Architectural state only: the registers, flags and pending requests (the interp816 block) and MEMSEL. The clock is the walk's. */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreScpu *c = scpu_of(p);
  interp816_saveload(c->cpu, sli);
  int fast = c->fast;
  sli->func(sli, &fast, sizeof fast);
  c->fast = fast;
}
static int op_describe(const QmBase *m, char *buf, size_t n) {
  const CoreScpu *c = (const CoreScpu *)m;
  return snprintf(buf, n, " clock=%llu pc=%06x", (unsigned long long)core_log_clock(&c->log), ((unsigned)c->cpu->k << 16) | c->cpu->pc);
}
/* The leader is not caught up: the scheduler runs it; asking for a target reports where it is. */
static uint64_t op_catch_up(QmParticipant *p, uint64_t target) { (void)target; return p->clock; }
static uint8_t op_read(QmParticipant *p, uint32_t a, uint64_t at) { (void)at; CoreScpu *c = scpu_of(p); return c->bus.read(c->bus.ctx, a); }
static void op_write(QmParticipant *p, uint32_t a, uint8_t v, uint64_t at) { (void)at; CoreScpu *c = scpu_of(p); c->bus.write(c->bus.ctx, a, v); }
/* The S-CPU's own events are the scheduler's pending events: it has no horizon of its own. */
static uint64_t op_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; (void)what; (void)now; return ANNOUNCE_NEVER; }
const QmParticipantOps core_scpu_ops = { { qm_default_when, qm_default_end, qm_default_place, op_describe },
  op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

int core_scpu_init(CoreScpu *c, const CoreBus *bus, const ShapeModel *model) {
  memset(c, 0, sizeof *c);
  insn_ops_init();
  c->bus = *bus;
  c->model = model ? model : shape_model_current();
  if (!c->model) return 0;
  c->table = model ? shape65_for(model) : shape65_for_pair(shape_behavior_current(), c->model);   /* spec 6.2f: the behavior model's sequences timed by the timing model */
  if (!c->table) return 0;
  if (!model) {   /* the resolved pair (the runner's path): the source attribution summary into the run log, once per process (spec 6.2h) */
    static int logged;
    if (!logged) { char line[512]; logged = 1; shape_source_summary(shape_behavior_current(), c->model, line, sizeof line); core_info(line); }
  }
  c->cpu = interp816_init(c, rec_read, rec_write);
  if (!c->cpu) return 0;
  interp816_set_idle_handler(c->cpu, rec_idle);
  interp816_set_brk_hook_enabled(c->cpu, false);
  interp816_reset(c->cpu);
  qm_part_init(&c->part, &core_scpu_ops, QM_PART_SCPU);
  /* The S-CPU's table set (device_shapes.h), reached through the device: the model's 65816 table and the generated tables of the model's
   * reference (a model without tables of its own, a test model, uses the bsnes ones). Registration is idempotent. */
  const ShapeRef ref = shape_ref_parse(c->model->name, SHAPE_REF_BSNES);
  if (scpu_dma_shapes_register() || scpu_halt_shapes_register() || scpu_bus_timing_register() || scpu_timing_register()) { core_fail("S-CPU: shape table registration failed"); return 0; }
  device_shape_register("scpu", ref, shape65_desc(c->table));   /* refused (-1) when another model's table holds the slot: ignored, the part below is authoritative */
  c->part.shapes[QM_SHAPE_INSN] = shape65_desc(c->table);
  c->part.shapes[QM_SHAPE_DMA] = device_shape_find("scpu", ref, QM_SHAPE_DMA);
  c->part.shapes[QM_SHAPE_HALT] = device_shape_find("scpu", ref, QM_SHAPE_HALT);
  c->part.shapes[QM_SHAPE_EVENT] = device_shape_find("scpu", ref, QM_SHAPE_EVENT);
  c->part.shapes[QM_SHAPE_UNIT] = device_shape_find("scpu", ref, QM_SHAPE_UNIT);
  c->part.shapes[QM_SHAPE_BUS] = device_shape_find("scpu", ref, QM_SHAPE_BUS);
  core_log_init(&c->log, 0);
  return 1;
}
void core_scpu_free(CoreScpu *c) { interp816_free(c->cpu); core_log_free(&c->log); c->cpu = NULL; }
void core_scpu_set_pc(CoreScpu *c, uint32_t pc24) { c->cpu->k = (uint8_t)(pc24 >> 16); c->cpu->pc = (uint16_t)pc24; }

/* The unit of one execution: cycle lengths from the timing model's bus rows, edges from the 65816 table's cut rules over these cycles.
 * Shared by the interpreter step and the tier bridge (a compiled instruction is the same unit, by shape id). */
int core_scpu_make_unit(CoreScpu *c, uint32_t key, unsigned extras, const uint8_t *type, const uint32_t *addr, unsigned n) {
  CoreInsnUnit *u = &c->unit;
  memset(u, 0, sizeof *u);
  if (n > CORE_SCPU_MAX_CYCLES) { core_fail("S-CPU: too many cycles for a unit"); return 0; }
  uint8_t len[CORE_SCPU_MAX_CYCLES]; uint64_t total = 0;
  for (unsigned i = 0; i < n; i++) {
    len[i] = (uint8_t)(type[i] == CORE_ACC_IDLE ? c->model->internal_clocks : shape_bus_clocks(c->model, addr[i], c->fast));
    u->cyc[i].type = type[i]; u->cyc[i].addr = addr[i]; u->cyc[i].len = len[i]; total += len[i];
  }
  u->ncyc = n;
  uint32_t shape_len = 0;
  u->nedge = shape65_edges_at(c->table, key, extras, len, u->edge, CORE_SCPU_MAX_EDGES, &shape_len);
  if (u->nedge == ~0u || shape_len != total) { core_fail("S-CPU: edge expansion failed"); return 0; }
  qm_unit_init(&u->insn.unit, &s_insn_ops, QM_UNIT_INSN, QM_PART_SCPU, core_log_clock(&c->log), total);
  qm_unit_bind_device(&u->insn.unit, &c->part, QM_SHAPE_INSN, key);
  u->insn.unit.shape_extras = extras;
  u->insn.reps = 1;
  u->insn.unit.prev_cycle_len = c->prev_cycle_len;   /* the previous unit's last bus cycle (0 after a block or a load: unknown) */
  c->prev_cycle_len = n ? len[n - 1] : 0;
  c->last_key = key; c->last_extras = extras;
  return 1;
}

/* Publish the prepared unit: the one compare. Nothing scheduled before its end: publish whole; otherwise the segment driver. */
uint64_t core_scpu_publish(CoreSched *s, CoreMember *m, CoreScpu *c) {
  QmUnit *u = &c->unit.insn.unit;
  if (qm_unit_end(u) <= s->next) {
    QmSink sink = core_log_sink(m->log);
    qm_unit_resume(u, &sink);
    core_part_sync(m->p, m->log);
  } else {
    core_publish_unit(s, m, u);
  }
  return core_log_clock(&c->log);
}

/* ---- idleIRQ ---- */
unsigned core_scpu_idle_irq(const CoreSched *s, const CoreScpu *c, uint32_t key, unsigned extras, uint32_t pc24, int irq_open, QmKind *kind) {
  if (((key >> 11) & 7) != S65_CLS_INSN) return 0;
  const unsigned op = key & 0xff, mode = (key >> 8) & 7;
  if (!shape65_irq_idle_reads_pc(c->table, (uint8_t)op, mode)) return 0;
  const int does[3] = { shape_model_idle_reads_pc(c->model, QM_EVENT_IRQ), shape_model_idle_reads_pc(c->model, QM_EVENT_NMI), shape_model_idle_reads_pc(c->model, QM_EVENT_NMI_ENABLE) };
  if (!does[0] && !does[1] && !does[2]) return 0;
  const S65Shape *sh = shape65_lookup(c->table, key, extras);
  if (!sh || sh->sh.n < 1 || sh->sh.n > 8) return 0;
  uint8_t len[8];
  for (unsigned i = 0; i < sh->sh.n; i++) len[i] = (uint8_t)(i == 0 ? shape_bus_clocks(c->model, pc24, c->fast) : c->model->internal_clocks);
  QmEdge ed[16]; uint32_t length = 0;
  const unsigned ne = shape65_edges_at(c->table, key, extras, len, ed, 16, &length);
  if (ne == ~0u) return 0;
  static const QmKind kinds[3] = { QM_EVENT_IRQ, QM_EVENT_NMI, QM_EVENT_NMI_ENABLE };
  uint32_t back[3] = { 0, 0, 0 }; int has[3];
  for (unsigned x = 0; x < 3; x++) has[x] = does[x] && core_edges_end_row(ed, ne, length, kinds[x], &back[x]);
  const QmEvent *ev = core_sched_interrupt_at_end(s, kind, back, has, core_log_clock(&c->log) + length, irq_open);
  return ev ? S65_X_IRQ : 0;
}

/* ---- one step ---- */
uint64_t core_scpu_step(CoreSched *s, CoreMember *m, CoreScpu *c) {
  Interp816 *cpu = c->cpu;
  if (cpu->waiting || cpu->stopped) { core_fail("S-CPU WAI/STP: not in the skeleton (TODO: wait/idle entries as events)"); return core_log_clock(&c->log); }

  /* 1. which shape entry: an interrupt entry when one is pending and not masked, else the decoded instruction (interp816's own decode) */
  const unsigned mode = aot_shape_mode(cpu->e, cpu->mf, cpu->xf);
  uint32_t key; unsigned extras = 0;
  if (cpu->nmiWanted) key = S65_KEY(0, mode, S65_CLS_NMI, 0);
  else if (cpu->irqWanted && !cpu->i) key = S65_KEY(0, mode, S65_CLS_IRQ, 0);
  else {
    uint8_t op; Interp816Decode d;
    if (!interp816_decodeStart(cpu, rec_peek, c, &op, &d)) { core_fail("S-CPU: instruction cycles not known at its start (skeleton)"); return core_log_clock(&c->log); }
    key = S65_KEY(op, mode, S65_CLS_INSN, 0); extras = d.extras;
  }
  c->last_pc24 = ((uint32_t)cpu->k << 16) | cpu->pc;

  /* 1b. idleIRQ: an interrupt pending at the start of this instruction's last cycle makes it the variant entry (the table's S65_X_IRQ key) */
  QmKind pend_kind = 0;
  const unsigned var = core_scpu_idle_irq(s, c, key, extras, ((uint32_t)cpu->k << 16) | cpu->pc, !cpu->i, &pend_kind);

  /* 2. run it on the recording bus: the access list in bus order (the variant: interp816 sees the interrupt from its last cycle, as bsnes's idleIRQ) */
  c->nrec = 0;
  const bool sv_irq = cpu->irqWanted, sv_nmi = cpu->nmiWanted;
  c->raise = var ? (pend_kind == QM_EVENT_NMI || pend_kind == QM_EVENT_NMI_ENABLE ? 2 : 1) : 0;
  interp816_runOpcode(cpu);
  c->raise = 0;
  if (var) { cpu->irqWanted = sv_irq; cpu->nmiWanted = sv_nmi; }   /* the event applies at the unit's end, not before */
  extras |= var;
  const S65Shape *sh = shape65_lookup(c->table, key, extras);
  if (!sh || sh->sh.n != c->nrec || c->nrec > CORE_SCPU_MAX_CYCLES) { core_fail("S-CPU: the recorded cycles do not match the shape table entry"); return core_log_clock(&c->log); }

  uint8_t type[CORE_SCPU_MAX_CYCLES]; uint32_t addr[CORE_SCPU_MAX_CYCLES];
  for (unsigned i = 0; i < c->nrec; i++) { type[i] = c->rec[i].type; addr[i] = c->rec[i].addr; }
  if (!core_scpu_make_unit(c, key, extras, type, addr, c->nrec)) return core_log_clock(&c->log);
  return core_scpu_publish(s, m, c);
}

uint64_t core_scpu_run(CoreSched *s, CoreMember *m, CoreScpu *c, uint64_t until) {
  while (core_log_clock(&c->log) < until) core_scpu_step(s, m, c);
  return core_log_clock(&c->log);
}

/* ---- interrupts ---- */
static void irq_take(void *ctx, const QmInterruptEvent *irq) {
  CoreScpu *c = ctx;
  const int on = irq->level != 0;
  if (qm_kind(&irq->ev.base) == QM_EVENT_NMI || qm_kind(&irq->ev.base) == QM_EVENT_NMI_ENABLE) c->cpu->nmiWanted = on; else c->cpu->irqWanted = on;
}
void core_scpu_irq_init(CoreInterruptEvent *e, CoreScpu *c, QmKind kind, uint64_t due, uint8_t level) {
  core_irq_init(e, kind, QM_PART_SCPU, due, 0, level, irq_take, c);
}
#else
typedef int core_scpu_disabled;
#endif

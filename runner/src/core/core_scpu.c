/* core_scpu.c: see core_scpu.h. Compiled only with SNESRECOMP_NEW_CORE. */
#define _POSIX_C_SOURCE 200809L
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_scpu.h"
#include "core_dev_cpu.h"
#include "shapes/source_summary.h"
#include "em_frame.h"
#include "em_engines.h"
#include "behavior_variant.h"
#include "core_reftrace.h"

/* ---- the recording bus interp816 runs on: the shared one (core_dev_cpu.h) with the access hook of a halt that has bus effects ---- */
static void rec_hook(void *owner, unsigned k, uint8_t type) { (void)k; (void)type; core_scpu_before_access(owner); }   /* reads and writes only: the recording bus runs no hook for an internal cycle here */
static bool rec_peek(void *ctx, uint32_t a, uint8_t *out) { const CoreScpu *c = ctx; return c->bus.peek(c->bus.ctx, a & 0xffffffu, out); }

/* ---- the instruction unit: the shared one (core_dev_cpu.h; kind data is the cycle list; its edges are the exact ones of this execution) ---- */
/* The shared insert; check builds compare a halt the step's access clock predicted with what is placed here (the same halt: kind and due, whichever
 * event object carries it; the same edge, the same length). */
static uint64_t insn_insert(QmUnit *u, QmSink *sink, QmEvent *ev) {
  const uint64_t due = ev->due, at = qm_unit_cursor(u);   /* applying it may plan the object again for a later line */
  const QmKind kind = qm_kind(&ev->base);
  const uint64_t len = qm_unit_insert_default(u, sink, ev);
  struct CoreScpu *c = ((CoreInsnUnit *)u)->owner;
  if (CORE_CHECK && c && u == &c->unit.insn.unit)
    for (unsigned i = 0; i < c->npred; i++) {
      if (c->pred[i].kind != kind || c->pred[i].due != due || c->pred[i].placed) continue;   /* an event object can be planned again for a later line in the same unit */
      if (at != c->pred[i].edge || len != c->pred[i].len) core_fail("S-CPU: a halt is placed at another edge or with another length than its access clock predicted");
      else c->halts_checked[kind - QM_EVENT_HALT_HDMA]++;
      c->pred[i].placed = 1;
    }
  return len;
}
static QmUnitOps s_insn_ops;   /* the shared device unit ops with insert overridden: the only behavior that differs */
static void insn_ops_init(void) {
  if (s_insn_ops.piece) return;
  core_dev_unit_ops_init(&s_insn_ops);
  s_insn_ops.insert = insn_insert;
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
  sli->func(sli, &c->cycles, sizeof c->cycles);
  sli->func(sli, &c->prev_cycle_len, sizeof c->prev_cycle_len);   /* the edge rows of start-relative checks read it at the next unit */
  sli->func(sli, &c->wake_left, sizeof c->wake_left);   /* a WAI wake in progress */
  if (c->save_hook) c->save_hook(c->save_ctx, sli);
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

/* The interpreter variant a behavior model runs (behavior_variant.h bv_interp_name: a model without rows of its own runs the bsnes one). */
static const char *variant_name(const ShapeModel *bm) { return bv_interp_name((SnesBehaviorRef)shape_model_ref(bm)); }
/* interp816 takes its variant from the behavior axis when it is created (interp816_select_ops, timing_ref.h snes_behavior_ref) and keeps it per
 * instance. The S-CPU's behavior model selects it the way the chip table generators select a chip's reference (chip_shapes.h chip_ref_env_push/pop):
 * the axis switch set for the creation and restored after it, so the process's switches are what they were and each S-CPU holds its own variant. */
static Interp816 *interp_for(CoreScpu *c, const ShapeModel *bm) {
  const char *v = getenv("SNESRECOMP_EXEC_MODEL");
  char *keep = v ? strdup(v) : NULL;
  if (v && !keep) return NULL;
  setenv("SNESRECOMP_EXEC_MODEL", bm->name, 1);
  Interp816 *cpu = interp816_init(&c->rec, core_dev_rec_read, core_dev_rec_write);
  if (keep) setenv("SNESRECOMP_EXEC_MODEL", keep, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  free(keep);
  return cpu;
}

static int scpu_init(CoreScpu *c, const CoreBus *bus, const ShapeModel *bm, const ShapeModel *tm, int resolved);
int core_scpu_init(CoreScpu *c, const CoreBus *bus, const ShapeModel *model) {
  /* A model is a (behavior, timing) pair (spec 6.2a, 6.2b, 6.2f): a named model is both axes; none: the pair the switches select (mixed pairs included). */
  return scpu_init(c, bus, model ? model : shape_behavior_current(), model ? model : shape_model_current(), !model);
}
int core_scpu_init_pair(CoreScpu *c, const CoreBus *bus, const ShapeModel *behavior, const ShapeModel *timing) { return scpu_init(c, bus, behavior, timing, 0); }
static int scpu_init(CoreScpu *c, const CoreBus *bus, const ShapeModel *bm, const ShapeModel *tm, int resolved) {
  memset(c, 0, sizeof *c);
  insn_ops_init();
  c->bus = *bus;
  c->rec.io = &c->bus; c->rec.fast = &c->fast; c->rec.owner = c; c->rec.hook = rec_hook;
  c->model = tm;
  if (!c->model || !bm) return 0;
  /* spec 6.2f, 6.7: the execution model's sequences timed by the cost model; the pair's entries are built once for the pair (em_frame.h) and read through this
   * pointer from here on: no per-step cost */
  c->table = em_cache_scpu(em_cache_for(bm, c->model));
  if (!c->table) return 0;
  c->ecache = shape65_edge_cache_new();
  c->wai_cycles = (uint8_t)em_scpu_replace_len(em_exec_unit(EM_DEV_SCPU, bm), 0xcb); c->stp_cycles = (uint8_t)em_scpu_replace_len(em_exec_unit(EM_DEV_SCPU, bm), 0xdb);
  if (resolved) {   /* the resolved pair (the runner's path): the source attribution summary into the run log, once per process (spec 6.2h) */
    static int logged;
    if (!logged) { char line[512]; logged = 1; shape_source_summary(bm, c->model, line, sizeof line); core_info(line); }
  }
  c->cpu = interp_for(c, bm);
  if (!c->cpu) return 0;
  /* the interpreter runs the table's behavior: a pinned interpreter build, or any other way the two could part, stops here */
  const char *ops = c->cpu->ops ? c->cpu->ops->name : "(none)", *want = variant_name(shape65_behavior(c->table));
  if (strcmp(ops, want)) {
    char msg[200];
    snprintf(msg, sizeof msg, "S-CPU: the interpreter runs the %s behavior variant, the table's behavior model %s runs the %s variant", ops, shape65_behavior(c->table)->name, want);
    core_fail(msg); interp816_free(c->cpu); c->cpu = NULL; return 0;
  }
  interp816_set_idle_handler(c->cpu, core_dev_rec_idle);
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
  /* the access hooks' window (core_scpu_before_access): the slowest cycle the model's rows give, times the most cycles a unit has (a filter only: the slow path is exact) */
  uint32_t slowest = c->model->internal_clocks;
  for (unsigned i = 0; i < c->model->nbus; i++) { if (c->model->bus[i].slow > slowest) slowest = c->model->bus[i].slow; if (c->model->bus[i].fast > slowest) slowest = c->model->bus[i].fast; }
  c->unit_bound = CORE_SCPU_MAX_CYCLES * slowest;
  return 1;
}
void core_scpu_free(CoreScpu *c) { shape65_edge_cache_free(c->ecache); c->ecache = NULL; interp816_free(c->cpu); core_log_free(&c->log); c->cpu = NULL; }
void core_scpu_set_pc(CoreScpu *c, uint32_t pc24) { c->cpu->k = (uint8_t)(pc24 >> 16); c->cpu->pc = (uint16_t)pc24; }

/* The unit of one execution: cycle lengths from the timing model's bus rows, edges from the 65816 table's cut rules over these cycles.
 * Shared by the interpreter step and the tier bridge (a compiled instruction is the same unit, by shape id). */
int core_scpu_make_unit(CoreScpu *c, uint32_t key, unsigned extras, const uint8_t *type, const uint32_t *addr, unsigned n) {
  return core_scpu_make_unit_speeds(c, key, extras, type, addr, NULL, n);
}
/* an internal cycle: the timing model's; a wait cycle (WAI_IDLE) or a stopped step (STP_IDLE) takes the table entry's (ShapeModel.stop_clocks: MesenCE 4) */
uint8_t core_scpu_cycle_len(const CoreScpu *c, uint32_t key, unsigned extras, uint8_t type, uint32_t addr, int fast) {
  if (type != CORE_ACC_IDLE) return (uint8_t)shape_bus_clocks(c->model, addr, fast);
  const unsigned kcls = (key >> 11) & 7;
  return (uint8_t)(kcls == S65_CLS_STP_IDLE || kcls == S65_CLS_WAI_IDLE ? shape65_internal_clocks(c->table, key, extras) : c->model->internal_clocks);
}
uint8_t core_scpu_wait_len(const CoreScpu *c) {
  const Interp816 *cpu = c->cpu;
  if (!cpu->stopped && !cpu->waiting) return 0;
  const uint32_t key = S65_KEY(0, aot_shape_mode(cpu->e, cpu->mf, cpu->xf), cpu->stopped ? S65_CLS_STP_IDLE : S65_CLS_WAI_IDLE, 0);
  return core_scpu_cycle_len(c, key, 0, CORE_ACC_IDLE, 0, 0);
}
int core_scpu_make_unit_speeds(CoreScpu *c, uint32_t key, unsigned extras, const uint8_t *type, const uint32_t *addr, const uint8_t *fast, unsigned n) {
  CoreInsnUnit *u = &c->unit;
  /* a prefix of this unit is published already (a halt with bus effects landed before one of its accesses): its segment state is kept, and the
   * cycles it covers must be the ones recorded now */
  const int prefix = c->prefix;
  const QmUnit kept = u->insn.unit;
  CoreInsnUnit pre;
  if (prefix) pre = *u;
  c->prefix = 0;
  core_dev_unit_clear(u);
  if (n > CORE_SCPU_MAX_CYCLES) { core_fail("S-CPU: too many cycles for a unit"); return 0; }
  uint8_t len[CORE_SCPU_MAX_CYCLES]; uint64_t total = 0;
  for (unsigned i = 0; i < n; i++) {
    len[i] = core_scpu_cycle_len(c, key, extras, type[i], addr[i], fast ? fast[i] : c->fast);
    u->cyc[i].type = type[i]; u->cyc[i].addr = addr[i]; u->cyc[i].len = len[i]; u->cyc[i].fast = (uint8_t)((fast ? fast[i] : c->fast) != 0); total += len[i];
  }
  u->ncyc = n; u->owner = c;
  uint32_t shape_len = 0;
  u->nedge = shape65_edges_cached(c->ecache, c->table, key, extras, len, u->edge, CORE_SCPU_MAX_EDGES, &shape_len);
  if (u->nedge == ~0u || shape_len != total) { core_fail("S-CPU: edge expansion failed"); return 0; }
  qm_unit_init(&u->insn.unit, &s_insn_ops, QM_UNIT_INSN, QM_PART_SCPU, prefix ? kept.base.start : core_log_clock(&c->log), total);
  qm_unit_bind_device(&u->insn.unit, &c->part, QM_SHAPE_INSN, key);
  u->insn.unit.shape_extras = extras;
  u->insn.unit.age_from_due = shape_model_scpu(shape65_behavior(c->table))->halt_age_from_due;
  u->insn.reps = 1;
  u->insn.unit.prev_cycle_len = c->prev_cycle_len;   /* the previous unit's last bus cycle (0 after a block or a load: unknown) */
  if (prefix) {   /* resume from the prefix: the same cycles up to where it was published, then the rest with their lengths now known */
    if (key != c->step_key || pre.insn.unit.shape_key != key) { core_fail("S-CPU: a published prefix belongs to another shape entry"); return 0; }
    uint64_t b = 0;
    for (unsigned i = 0; i < n && b < kept.published; b += len[i], i++)
      if (i >= pre.ncyc || pre.cyc[i].type != type[i] || pre.cyc[i].addr != addr[i] || pre.cyc[i].len != len[i]) { core_fail("S-CPU: the cycles of a published prefix changed"); return 0; }
    u->insn.unit.published = kept.published; u->insn.unit.inserted = kept.inserted; u->insn.unit.clean = kept.clean; u->insn.unit.resume_pos = kept.resume_pos;
    u->insn.unit.nlock = kept.nlock; memcpy(u->insn.unit.lock_at, kept.lock_at, sizeof kept.lock_at);
    u->insn.unit.nin = kept.nin; u->insn.unit.in_after = kept.in_after; memcpy(u->insn.unit.in_at, kept.in_at, sizeof kept.in_at); memcpy(u->insn.unit.in_len, kept.in_len, sizeof kept.in_len);
    u->insn.unit.prev_cycle_len = kept.prev_cycle_len;
  }
  c->prev_cycle_len = n ? len[n - 1] : 0;
  c->last_key = key; c->last_extras = extras;
  c->idle_armed = 0; c->variant = 0;
  return 1;
}

int core_scpu_cycles_valid(const CoreScpu *c, uint32_t key, unsigned extras, const uint8_t *type, unsigned n) {
  const S65Shape *sh = shape65_lookup(c->table, key, extras);
  if (!sh || sh->sh.n != n || n > CORE_SCPU_MAX_CYCLES) return 0;
  const S65Shape *var = ((key >> 11) & 7) == S65_CLS_INSN && !(extras & S65_X_IRQ) && shape65_irq_idle_reads_pc(c->table, (uint8_t)(key & 0xff), (key >> 8) & 7)
                        ? shape65_lookup(c->table, key, extras | S65_X_IRQ) : NULL;
  for (unsigned i = 0; i < n; i++) {
    if (type[i] == core_scpu_kind_type(sh->sh.c[i].kind)) continue;
    if (var && var->sh.n == n && type[i] == CORE_ACC_READ && core_scpu_kind_type(var->sh.c[i].kind) == CORE_ACC_READ) continue;
    return 0;
  }
  return 1;
}

/* the opcodes whose IRQ decision bsnes takes with the I flag from before they change it (interp816 calls interp816_sampleIrq in the same five) */
int core_scpu_samples_i_before(unsigned op) { return op == 0x78 || op == 0x58 || op == 0x28 || op == 0xc2 || op == 0xe2; }
void core_scpu_irq_sample_start(CoreScpu *c, uint32_t key, int irq_open_start, uint32_t next_pc24) {
  Interp816 *cpu = c->cpu;
  if (irq_open_start < 0 || ((key >> 11) & 7) != S65_CLS_INSN || !core_scpu_samples_i_before(key & 0xff) || !(cpu->irqWanted || c->chip_peek)) return;
  cpu->irqSample = ((uint32_t)(irq_open_start ? 1 : 2) << 24) | (next_pc24 & 0xffffffu);
}

/* ---- idleIRQ ---- */
void core_scpu_idle_arm(CoreScpu *c, uint32_t key, unsigned extras, int irq_open) {
  c->idle_armed = 0;
  if (((key >> 11) & 7) != S65_CLS_INSN || (extras & S65_X_IRQ)) return;
  const unsigned op = key & 0xff, mode = (key >> 8) & 7;
  if (!shape65_irq_idle_reads_pc(c->table, (uint8_t)op, mode)) return;
  if (!shape_model_idle_reads_pc(c->model, QM_EVENT_IRQ) && !shape_model_idle_reads_pc(c->model, QM_EVENT_NMI) && !shape_model_idle_reads_pc(c->model, QM_EVENT_NMI_ENABLE)) return;
  const S65Shape *nom = shape65_lookup(c->table, key, extras), *var = shape65_lookup(c->table, key, extras | S65_X_IRQ);
  if (!nom || !var || nom->sh.n != var->sh.n || nom->sh.n != c->unit.ncyc || c->unit.ncyc < 2) return;
  unsigned first = ~0u;   /* the variant's rows: where its cycle list differs from the nominal one (bsnes/fpga: the last cycle; mesence XBA/STP: the first internal one) */
  for (unsigned i = 0; i < nom->sh.n && first == ~0u; i++) if (nom->sh.c[i].kind != var->sh.c[i].kind || nom->sh.c[i].idx != var->sh.c[i].idx) first = i;
  if (first == ~0u || first == 0) return;
  c->idle_armed = 1; c->idle_irq_open = irq_open != 0; c->variant_cycle = (uint8_t)first;
}

/* The unit as the variant: every cycle where the table's variant entry differs from the nominal one becomes the variant's (a read of PC: the opcode's address plus
 * the cycle's fetch index) at its region's speed and the MEMSEL in effect for that cycle; the edges are the variant's over the new lengths. The cycles before the first
 * of them (variant_cycle), and so everything published and inserted up to its start, are unchanged. 0: the table does not match. */
static int retarget_variant(CoreScpu *c) {
  CoreInsnUnit *u = &c->unit;
  const unsigned extras = u->insn.unit.shape_extras | S65_X_IRQ, n = u->ncyc;
  const S65Shape *sh = shape65_lookup(c->table, c->last_key, extras), *nom = shape65_lookup(c->table, c->last_key, u->insn.unit.shape_extras);
  if (!sh || !nom || sh->sh.n != n || nom->sh.n != n) return 0;
  const uint32_t a0 = u->cyc[0].addr;
  uint8_t len[CORE_SCPU_MAX_CYCLES]; uint64_t total = 0;
  for (unsigned i = 0; i < n; i++) {
    if (sh->sh.c[i].kind != nom->sh.c[i].kind || sh->sh.c[i].idx != nom->sh.c[i].idx) {
      if (sh->sh.c[i].kind != AOT_CY_FETCH_OPERAND) return 0;   /* a variant cycle is a read of PC */
      u->cyc[i].type = CORE_ACC_READ;
      u->cyc[i].addr = (a0 & 0xff0000u) | ((a0 + sh->sh.c[i].idx) & 0xffffu);
      u->cyc[i].len = (uint8_t)shape_bus_clocks(c->model, u->cyc[i].addr, u->cyc[i].fast);
    }
    len[i] = u->cyc[i].len; total += len[i];
  }
  uint32_t shape_len = 0;
  const unsigned ne = shape65_edges_cached(c->ecache, c->table, c->last_key, extras, len, u->edge, CORE_SCPU_MAX_EDGES, &shape_len);
  if (ne == ~0u || shape_len != total) return 0;
  u->nedge = ne;
  u->insn.unit.base.length = total;
  u->insn.unit.shape_extras = extras;
  c->last_extras = extras; c->prev_cycle_len = len[n - 1]; c->variant = 1;
  return 1;
}
static uint64_t chip_line_limit_of(const CoreScpu *c, int prepared, uint64_t at_poll);
void core_scpu_add_chip_poll(CoreScpu *c, int (*catch_up)(void *chip, uint64_t limit, uint64_t *due), void *chip, int in_log) {
  if (c->nchip_poll >= sizeof c->chip_poll / sizeof c->chip_poll[0]) { core_fail("S-CPU: too many chips with a poll catch-up"); return; }
  c->chip_poll[c->nchip_poll].catch_up = catch_up; c->chip_poll[c->nchip_poll].chip = chip; c->chip_poll[c->nchip_poll].in_log = in_log != 0; c->nchip_poll++;
}
/* the chips of one class caught up to the poll edge `lim` (the common step of every chip with a line to the S-CPU), their lines read: the earliest raise not yet consumed decides */
static void poll_chips(CoreScpu *c, int in_log, uint64_t lim) {
  for (unsigned i = 0; i < c->nchip_poll; i++) {
    uint64_t due = 0;
    if (c->chip_poll[i].in_log != in_log || !c->chip_poll[i].catch_up(c->chip_poll[i].chip, lim, &due)) continue;
    if (!c->chip_peek || due < c->chip_peek_due) c->chip_peek_due = due;
    c->chip_peek = 1;
  }
}
static int poll_chips_in_log(const CoreScpu *c) { for (unsigned i = 0; i < c->nchip_poll; i++) if (c->chip_poll[i].in_log) return 1; return 0; }
typedef struct IdleCtx { CoreSched *s; CoreMember *m; CoreScpu *c; uint64_t last; int failed; } IdleCtx;
static int idle_pending_taken(const IdleCtx *x, QmUnit *u, const QmEvent *ev) {
  const QmKind k = qm_kind(&ev->base);
  if (!qm_is_interrupt_kind(k) || !((const QmInterruptEvent *)ev)->level) return 0;
  if (k == QM_EVENT_IRQ && !x->c->idle_irq_open) return 0;
  if (!shape_model_idle_reads_pc(x->c->model, k)) return 0;
  return qm_unit_interrupt_taken(u, k, ev->due);   /* the unit's own end row at the end as it stands: the model's sample point, the locks, the halts placed so far */
}
static void idle_choose(void *ctx, QmUnit *u, QmEvent *const *held, unsigned nheld) {
  IdleCtx *x = ctx;
  int take = 0;
  if (poll_chips_in_log(x->c)) {   /* a chip whose costs read the S-CPU's cycles: the unit published up to the poll edge (its last cycle's start), the chip caught up to it, its line read */
    const uint64_t at = u->base.start + u->inserted + x->last;   /* the last cycle's start as the placed halts left it */
    QmSink sink = core_log_sink(x->m->log);
    if (at > qm_unit_cursor(u)) qm_unit_publish_upto(u, &sink, at);
    const uint64_t lim = chip_line_limit_of(x->c, 0, at);
    if (lim != UINT64_MAX) poll_chips(x->c, 1, lim);
  }
  if (x->c->chip_peek && x->c->idle_irq_open && shape_model_idle_reads_pc(x->c->model, QM_EVENT_IRQ)) take = qm_unit_interrupt_taken(u, QM_EVENT_IRQ, x->c->chip_peek_due);   /* the chip's line at this instruction's own poll */
  for (unsigned i = 0; i < x->s->npend && !take; i++) take = idle_pending_taken(x, u, x->s->pend[i]);
  for (unsigned i = 0; i < nheld && !take; i++) take = idle_pending_taken(x, u, held[i]);
  if (take && !retarget_variant(x->c)) { x->failed = 1; core_fail("S-CPU: the idleIRQ variant does not match the shape table entry"); }
}

/* Publish the prepared unit: the one compare. Nothing scheduled at or before its end: publish whole (an interrupt that the last cycle's start samples is due before
 * the end, so an unarmed-by-time unit is never the variant); otherwise the segment driver, with the variant chosen after the halts before the last cycle are placed.
 * An event due exactly AT the end is not past the unit: the end row serves it (a refresh: the step that ends there sees it, as at every other cycle end), so it
 * takes the slow path's end rule, the same landing as a member end inside a block. */
uint64_t core_scpu_publish(CoreSched *s, CoreMember *m, CoreScpu *c) {
  QmUnit *u = &c->unit.insn.unit;
  c->chip_peek = 0;
  if (c->nchip_poll && c->idle_armed) {   /* the chip's line as this instruction's last-cycle poll sees it: decides the idleIRQ variant */
    const uint64_t lim = chip_line_limit_of(c, 1, UINT64_MAX);
    if (lim != UINT64_MAX) poll_chips(c, 0, lim);
  }
  if (qm_unit_end(u) < s->next && !(poll_chips_in_log(c) && c->idle_armed)) {   /* an event due at the end itself may be served by the unit's end row: core_publish_unit decides; a chip that reads the S-CPU's cycles takes the choosing path (its poll catch-up needs the unit published up to the poll) */
    QmSink sink = core_log_sink(m->log);
    qm_unit_resume(u, &sink);
    core_part_sync(m->p, m->log);
  } else if (c->idle_armed) {
    IdleCtx x = { s, m, c, 0, 0 };
    uint64_t last = 0;
    for (unsigned i = 0; i < c->variant_cycle && i < c->unit.ncyc; i++) last += c->unit.cyc[i].len;   /* the start of the variant's first differing cycle */
    x.last = last;
    CoreChoice ch = { last, idle_choose, &x };
    core_publish_unit_choosing(s, m, u, &ch);
  } else {
    core_publish_unit(s, m, u);
  }
  return core_log_clock(&c->log);
}

/* ---- the clock of an access inside the step (Q1) ---- */
static void discard_entry(void *ctx, const QmEntry *e) { (void)ctx; (void)e; }
/* check builds: a halt predicted for an access, compared when publication places it (insn_insert); two accesses predict it alike. The halt is its
 * kind and due (CoreScpu.pred): the walk's dry apply may plan it into another of the board's pooled objects than publication does */
static void note_prediction(CoreScpu *c, QmKind kind, uint64_t due, uint64_t edge, uint64_t len) {
  for (unsigned i = 0; i < c->npred; i++)
    if (c->pred[i].kind == kind && c->pred[i].due == due) { if (c->pred[i].edge != edge || c->pred[i].len != len) core_fail("S-CPU: two accesses predict one halt differently"); return; }
  if (c->npred == sizeof c->pred / sizeof c->pred[0]) { core_fail("S-CPU: too many predicted halts in one step"); return; }
  c->pred[c->npred].kind = (uint8_t)kind; c->pred[c->npred].due = due; c->pred[c->npred].edge = edge; c->pred[c->npred].len = len; c->pred[c->npred].placed = 0; c->npred++;
}
/* A halt that moves bytes on the bus (general DMA, HDMA); a refresh only takes time. */
static int halt_moves_bytes(QmKind k) { return k == QM_EVENT_HALT_DMA || k == QM_EVENT_HALT_HDMA; }
/* The unit of the step as far as its access k is known: cycles 0..k exact (their recorded access and MEMSEL), the later ones placeholders (no edge
 * at or before access k depends on them); the segment state of the prefix published so far, when there is one. *at = the body offset of access k. */
static int unit_upto(CoreScpu *c, CoreInsnUnit *u, unsigned k, uint64_t *at, uint8_t *lenk) {
  const S65Shape *sh = shape65_lookup(c->table, c->step_key, c->step_extras);
  if (!sh || sh->sh.n > CORE_SCPU_MAX_CYCLES || k >= sh->sh.n) { core_fail("S-CPU: an access outside the shape entry"); return 0; }
  const unsigned n = sh->sh.n;
  uint8_t len[CORE_SCPU_MAX_CYCLES]; uint64_t total = 0;
  *at = 0;
  for (unsigned i = 0; i < n; i++) {
    if (i <= k) len[i] = (uint8_t)(c->rec.cyc[i].type == CORE_ACC_IDLE ? c->model->internal_clocks : shape_bus_clocks(c->model, c->rec.cyc[i].addr, c->rec.cyc[i].fast));
    else len[i] = (uint8_t)c->model->internal_clocks;   /* placeholder: no edge at or before the access depends on it */
    if (i < k) *at += len[i];
    total += len[i];
  }
  *lenk = len[k];
  const QmUnit kept = c->unit.insn.unit;   /* the prefix's segment state (u may be c->unit itself) */
  core_dev_unit_clear(u);
  for (unsigned i = 0; i < n; i++) { u->cyc[i].type = i < c->rec.n ? c->rec.cyc[i].type : 0; u->cyc[i].addr = i < c->rec.n ? c->rec.cyc[i].addr : 0; u->cyc[i].len = len[i]; u->cyc[i].fast = i < c->rec.n ? c->rec.cyc[i].fast : 0; }
  u->ncyc = n; u->owner = c;
  uint32_t shape_len = 0;
  u->nedge = shape65_edges_cached(c->ecache, c->table, c->step_key, c->step_extras, len, u->edge, CORE_SCPU_MAX_EDGES, &shape_len);
  if (u->nedge == ~0u || shape_len != total) { core_fail("S-CPU: edge expansion failed (access clock)"); return 0; }
  qm_unit_init(&u->insn.unit, &s_insn_ops, QM_UNIT_INSN, QM_PART_SCPU, c->step_start, total);
  qm_unit_bind_device(&u->insn.unit, &c->part, QM_SHAPE_INSN, c->step_key);
  u->insn.unit.shape_extras = c->step_extras;
  u->insn.unit.age_from_due = shape_model_scpu(shape65_behavior(c->table))->halt_age_from_due;
  u->insn.unit.prev_cycle_len = c->prev_cycle_len;
  u->insn.reps = 1;
  if (c->prefix) {
    u->insn.unit.published = kept.published; u->insn.unit.inserted = kept.inserted; u->insn.unit.clean = kept.clean; u->insn.unit.resume_pos = kept.resume_pos;
    u->insn.unit.nlock = kept.nlock; memcpy(u->insn.unit.lock_at, kept.lock_at, sizeof kept.lock_at);
    u->insn.unit.nin = kept.nin; u->insn.unit.in_after = kept.in_after; memcpy(u->insn.unit.in_at, kept.in_at, sizeof kept.in_at); memcpy(u->insn.unit.in_len, kept.in_len, sizeof kept.in_len);
  }
  return 1;
}
/* ShapeScpuPoints.refresh_before_write of the execution model: the end row (QM_EDGE_BEFORE_ACCESS) takes effect in the walk (bsnes only; the others' rows are held) */
#define RBW(c) (shape_model_scpu(shape65_behavior((c)->table))->refresh_before_write)
#define EB(c, q, k) (RBW(c) ? qm_unit_end_before_access((q), (k)) : QM_NO_EDGE)
#define EF(c, q, e, k) (qm_unit_edge_flags((q), (e), (k)) & (RBW(c) ? ~0u : ~(uint32_t)QM_EDGE_BEFORE_ACCESS))
/* Does the pending event at the walk's front land before the access: its edge at or before the access point (an edge at a write's cycle end comes after it) */
/* ... unless its row is QM_EDGE_BEFORE_ACCESS (the model's SHP_LAND_BEFORE_WRITE: bsnes runs the refresh inside the step of the cycle, before the write's bus access) */
static int lands_before(uint64_t edge, uint64_t pt, uint32_t point, uint8_t lenk, uint32_t eflags) { return edge < pt || (edge == pt && ((eflags & QM_EDGE_BEFORE_ACCESS) || !(point > 0 && point >= lenk))); }
/* The walk of the segment driver over the pending events up to access k at `point`, without publishing (see core_scpu_access_clock): returns the
 * access's clock; *moving = the halts with bus effects among the ones it places. */
static uint64_t walk(CoreScpu *c, unsigned k, uint32_t point, unsigned *moving) {
  *moving = 0;
  CoreInsnUnit *u = &c->prov;
  uint64_t at; uint8_t lenk;
  if (!unit_upto(c, u, k, &at, &lenk)) return c->step_start + point;
  /* interrupts without an edge are held aside (core_publish_unit), the first other event without an edge ends it, an edge after the point ends it.
   * With the owner's dry hook (a board) each halt is taken and applied as publication will (no bus effects; the owner snapshots its state and the
   * scheduler and puts them back): its length is then the one publication gives it (alignment, the preempted cycle: the provisional unit's u->cyc
   * there, the halts it takes inside it), and the events it takes are not seen again. Without one the length is asked placed at its edge.
   * The walk changes nothing until it takes its first event: the snapshot is taken just before that, and put back only when taken (most accesses take
   * none). */
  CoreSched *s = c->step_sched;
  QmUnit *q = &u->insn.unit;
  const int dry = c->dry_hook != NULL;
  unsigned snaps = 0, taken = 0;
  QmEventSource rsrc = core_sched_source(s);
  const QmEvent *done[4]; unsigned ndone = 0;   /* events placed ahead of the one before them in the queue (the model's order) */
  for (unsigned i = 0; i < s->npend;) {
    QmEvent *ev = s->pend[i];
    if (ev->due > qm_unit_end(q) || (ev->due == qm_unit_end(q) && (qm_is_interrupt_kind(qm_kind(&ev->base)) || EB(c, q, qm_kind(&ev->base)) == QM_NO_EDGE))) break;   /* a due time at the unit's end counts when its row lands before the last write's access */
    { unsigned d = 0; while (d < ndone && done[d] != ev) d++; if (d < ndone) { i++; continue; } }
    uint64_t edge = qm_event_find_edge(q, ev, ev->base.start);
    if (edge == QM_NO_EDGE && !qm_is_interrupt_kind(qm_kind(&ev->base))) edge = EB(c, q, qm_kind(&ev->base));   /* due inside the last (write) cycle: lands at the unit's end, before the write's bus access (QM_EDGE_BEFORE_ACCESS) */
    if (edge == QM_NO_EDGE) { if (qm_is_interrupt_kind(qm_kind(&ev->base))) { i++; continue; } break; }
    uint64_t redge = edge;
    QmEvent *first = qm_source_reorder(q, &rsrc, ev, &redge);
    if (first) {   /* not dry: the refresh stays pending, so it is taken once (done), then the DMA behind it */
      unsigned d = 0; while (d < ndone && done[d] != first) d++;
      if (d < ndone) first = NULL;
      else { ev = first; edge = redge; if (!dry && ndone < 4) done[ndone++] = first; }
    }
    const QmKind kind = qm_kind(&ev->base);
    const uint64_t pt = c->step_start + q->inserted + at + point;
    if (!lands_before(edge, pt, point, lenk, EF(c, q, edge, kind))) break;
    q->published = edge - (c->step_start + q->inserted);
    const uint64_t due = ev->due;   /* applying it may plan the object again for a later line */
    const int halt = qm_is_halt(&ev->base);
    uint64_t len;
    if (dry) {
      if (!taken++) { c->dry_hook(c->dry_ctx, 1); snaps++; }
      core_sched_cancel(s, ev);
      qm_place(&ev->base, edge, ev->base.length);
      QmSink sink = { NULL, discard_entry };
      qm_event_apply(ev, &sink);
      len = qm_event_length(ev);
    } else {
      const uint64_t s0 = ev->base.start, l0 = ev->base.length;
      qm_place(&ev->base, edge, l0);
      len = qm_event_length(ev);
      qm_place(&ev->base, s0, l0);
      if (!first) i++;
    }
    if ((ev->base.flags & (QM_F_IN_CYCLE | QM_F_AFTER_SAMPLE)) && q->nin < 8) { if (ev->base.flags & QM_F_AFTER_SAMPLE) q->in_after |= (uint8_t)(1u << q->nin); q->in_at[q->nin] = (uint32_t)q->published; q->in_len[q->nin++] = (uint32_t)len; }   /* as qm_unit_insert_default (the aged clamp) */
    q->inserted += len;
    if (halt_moves_bytes(kind)) (*moving)++;
    if (CORE_CHECK && halt) note_prediction(c, kind, due, edge, len);
  }
  if (snaps) c->dry_hook(c->dry_ctx, 0);
  const uint64_t clock = c->step_start + q->inserted + at + point;
  if (CORE_CHECK && dry) {
    c->dry_calls[taken != 0]++; c->dry_snaps[taken != 0] += snaps;
    if (taken) { c->dry_event_hash = (c->dry_event_hash ? c->dry_event_hash : 0xcbf29ce484222325ull); for (unsigned i = 0; i < 8; i++) c->dry_event_hash = (c->dry_event_hash ^ (uint8_t)(clock >> (8 * i))) * 0x100000001b3ull; }
  }
  return clock;
}
/* spec 4.2 for the halts with bus effects before access k: the step's unit is published for real up to each event's edge and the event inserted
 * there (it applies with its effects), in time order, through the last of the `moving` halts the walk found; the access is made after. `to_point`
 * (a read another participant must see at its clock, core_scpu_publish_to_access): every event landing before the access is placed the same way and
 * the unit is published on up to the access's point. The pass runs
 * as publication does (stepping off: the halts see the unit itself, c->unit, as at the step's end). The rest of the unit is published at the step's
 * end, resumed from this prefix (core_scpu_make_unit_speeds keeps its segment state). */
static void publish_prefix(CoreScpu *c, unsigned k, uint32_t point, unsigned moving, int to_point) {
  CoreSched *s = c->step_sched;
  CoreInsnUnit *u = &c->unit;
  uint64_t at; uint8_t lenk;
  if (!unit_upto(c, u, k, &at, &lenk)) return;
  c->prefix = 1;
  QmUnit *q = &u->insn.unit;
  QmSink sink = core_log_sink(&c->log);
  if (qm_unit_cursor(q) < core_log_frontier(&c->log)) { core_fail("S-CPU: a prefix would start before the log end"); return; }
  c->stepping = 0;
  core_log_set_inflight(&c->log, q);
  QmEventSource rsrc = core_sched_source(s);
  for (unsigned i = 0; i < s->npend && (moving || to_point);) {
    QmEvent *ev = s->pend[i];
    if (ev->due >= qm_unit_end(q)) break;
    uint64_t edge = qm_event_find_edge(q, ev, ev->base.start);
    if (edge == QM_NO_EDGE) { if (qm_is_interrupt_kind(qm_kind(&ev->base))) { i++; continue; } break; }
    QmEvent *first = qm_source_reorder(q, &rsrc, ev, &edge);
    if (first) ev = first;
    const QmKind kind = qm_kind(&ev->base);
    if (!lands_before(edge, c->step_start + q->inserted + at + point, point, lenk, EF(c, q, edge, kind))) break;
    qm_unit_publish_upto(q, &sink, edge);
    core_sched_cancel(s, ev);
    qm_unit_insert(q, &sink, ev);
    if (halt_moves_bytes(kind)) moving--;
  }
  if (to_point) {   /* up to the unit's last edge at or before the access's point (publication cuts a unit only at its shape's edges) */
    const uint64_t pt = c->step_start + q->inserted + at + point, base = q->base.start + q->inserted;
    uint64_t to = 0;
    for (unsigned i = 0; i < u->nedge; i++) if (base + u->edge[i].offset <= pt && base + u->edge[i].offset > to) to = base + u->edge[i].offset;
    if (to > qm_unit_cursor(q)) qm_unit_publish_upto(q, &sink, to);
  }
  core_log_set_inflight(&c->log, NULL);
  if (moving) core_fail("S-CPU: a halt with bus effects the walk placed before an access is not placed by its prefix");
  c->stepping = 1;
  core_part_sync(&c->part, &c->log);
  core_sched_recompute(s);
  c->effects_until = c->step_start + q->inserted + c->unit_bound;
}
int core_scpu_access_next_to_last(const CoreScpu *c) {
  if (!c->stepping || !c->rec.n) return 0;
  const S65Shape *sh = shape65_lookup(c->table, c->step_key, c->step_extras);
  return sh && c->rec.n + 1u == sh->sh.n;
}
int core_scpu_access_is_last(const CoreScpu *c) {
  if (!c->stepping || !c->rec.n) return 0;
  const S65Shape *sh = shape65_lookup(c->table, c->step_key, c->step_extras);
  return sh && c->rec.n == sh->sh.n;
}
uint64_t core_scpu_access_clock(CoreScpu *c, uint32_t point) {
  if (!c->stepping || !c->rec.n || !c->step_sched) return core_log_clock(&c->log) + point;
  const unsigned k = c->rec.n - 1;   /* the access being made is the last one recorded */
  unsigned moving = 0;
  const uint64_t clock = walk(c, k, point, &moving);
  if (moving) publish_prefix(c, k, point, moving, 0);
  if (CORE_CHECK && c->nacc < CORE_SCPU_MAX_CYCLES) { c->acc[c->nacc].cycle = k; c->acc[c->nacc].point = point; c->acc[c->nacc].clock = clock; c->nacc++; }
  return clock;
}
uint64_t core_scpu_publish_to_access(CoreScpu *c, uint32_t point) {
  if (!c->stepping || !c->rec.n || !c->step_sched) return core_scpu_access_clock(c, point);
  const unsigned k = c->rec.n - 1;
  unsigned moving = 0;
  const uint64_t clock = walk(c, k, point, &moving);
  publish_prefix(c, k, point, moving, 1);
  if (CORE_CHECK && c->nacc < CORE_SCPU_MAX_CYCLES) { c->acc[c->nacc].cycle = k; c->acc[c->nacc].point = point; c->acc[c->nacc].clock = clock; c->nacc++; }
  return clock;
}
void core_scpu_effects_slow(CoreScpu *c) {
  if (!c->rec.n) return;
  const unsigned k = c->rec.n - 1;
  /* a halt lands at or after its due time: only one due by the access's cycle start can land before it */
  uint64_t start = c->step_start + (c->prefix ? c->unit.insn.unit.inserted : 0);
  for (unsigned i = 0; i < k; i++) start += c->rec.cyc[i].type == CORE_ACC_IDLE ? c->model->internal_clocks : shape_bus_clocks(c->model, c->rec.cyc[i].addr, c->rec.cyc[i].fast);
  /* nothing to do unless a halt is due by the cycle start (an interrupt never lands inside a unit; a halt landing before the access moves it, but is
   * then due by its start itself) and one with bus effects is pending */
  const CoreSched *s = c->step_sched;
  int due = 0, moves = 0;
  for (unsigned i = 0; i < s->npend; i++) {
    const QmEvent *ev = s->pend[i];
    const QmKind kind = qm_kind(&ev->base);
    if (qm_is_interrupt_kind(kind)) continue;
    due |= ev->due <= start;
    moves |= halt_moves_bytes(kind);
  }
  if (!due || !moves) return;
  unsigned moving = 0;
  walk(c, k, 0, &moving);
  if (moving) publish_prefix(c, k, 0, moving, 0);
}
/* Check builds: each clock handed out equals the published log's clock of that point (the last piece of the cycle holding it). */
static void check_access_clocks(CoreScpu *c, size_t first) {
  for (unsigned a = 0; a < c->nacc; a++) {
    uint64_t body = 0, got = UINT64_MAX;
    for (uint32_t i = 0; i < c->acc[a].cycle && i < c->unit.ncyc; i++) body += c->unit.cyc[i].len;
    body += c->acc[a].point;
    for (size_t i = first; i < c->log.count; i++) {
      const QmEntry *e = &c->log.e[i];
      if (e->kind != QM_UNIT_INSN || e->pos != c->acc[a].cycle) continue;
      if (e->unit_offset <= body && body <= e->unit_offset + e->length) got = e->start + (body - e->unit_offset);
    }
    /* a halt that runs inside the cycle's steps before a write's bus access (QM_EDGE_BEFORE_ACCESS) is published after the cycle's piece, at its end: the access follows it */
    for (int again = 1; again && got != UINT64_MAX && got != c->acc[a].clock;) {
      again = 0;
      for (size_t i = first; i < c->log.count; i++) { const QmEntry *e = &c->log.e[i]; if (e->kind >= QM_EVENT_FIRST && e->start == got && e->length) { got = e->start + e->length; again = 1; break; } }
    }
    /* a halt before the last write's access that the scheduler places after the unit (a refresh due at the unit's end): not in the log yet, the access follows it */
    for (unsigned i = 0; i < c->npred && got != c->acc[a].clock; i++)
      if (!c->pred[i].placed && c->pred[i].edge == qm_unit_end(&c->unit.insn.unit) && got + c->pred[i].len == c->acc[a].clock) got = c->acc[a].clock;
    if (got != c->acc[a].clock) core_fail("S-CPU: an access clock differs from the published log");
  }
}

/* ---- the wait (spec 7): after WAI and STP the S-CPU publishes one wait cycle per step, the table's WAI_IDLE / STP_IDLE entry (one internal cycle with the
 * model's rows), so halts land in it and an interrupt is sampled by its end row like at any other unit end. bsnes instructionWait: `while(r.wai) { L idle(); }
 * idle();` (an interrupt sampled at the start of a loop idle ends the loop, one more idle follows); MesenCE ProcessHaltedState (SnesCpu.cpp:63-86): `over` is
 * read before the Idle(), so the cycle after the one whose start saw the interrupt is the last. Both: the wait cycle whose row latches the interrupt, then one
 * more. An IRQ wakes with the I flag set too (bsnes irqTest, MesenCE DetectNmiSignalEdge); STP wakes on nothing but reset. */
static uint64_t wait_cycle(CoreSched *s, CoreMember *m, CoreScpu *c, unsigned cls) {
  const uint32_t key = S65_KEY(0, aot_shape_mode(c->cpu->e, c->cpu->mf, c->cpu->xf), cls, 0);
  const S65Shape *sh = shape65_lookup(c->table, key, 0);
  if (!sh || sh->sh.n != 1 || sh->sh.c[0].kind != AOT_CY_INTERNAL) { core_fail("S-CPU: the wait entry is not one internal cycle"); return core_log_clock(&c->log); }
  const uint8_t type = CORE_ACC_IDLE; const uint32_t addr = 0;
  c->last_pc24 = ((uint32_t)c->cpu->k << 16) | c->cpu->pc;
  /* A halt that locks the cycle start it runs at (QM_F_LOCKS_START, from the timing model's SHP_LOCKS_START: MesenCE IrqLock) and landed at the previous unit's end
   * ran at THIS cycle's start: the wait cycle is one cycle, so its sample start is its own start (offset 0), which the unit's own lock notes never reach. */
  const QmUnit *pu = &c->unit.insn.unit;
  int locked = 0;
  if (pu->nlock) {   /* the previous unit is the last S-CPU unit in the log (only halts after it) and a lock was noted at its end */
    size_t i = c->log.count;
    while (i && c->log.e[i - 1].kind >= QM_EVENT_HALT_HDMA && c->log.e[i - 1].kind <= QM_EVENT_HALT_LAST) i--;
    if (i && c->log.e[i - 1].kind == QM_UNIT_INSN && c->log.e[i - 1].start + c->log.e[i - 1].length == qm_unit_end(pu))
      for (unsigned k = 0; k < pu->nlock; k++) locked |= pu->lock_at[k] == pu->base.length;
  }
  if (!core_scpu_make_unit(c, key, 0, &type, &addr, 1)) return core_log_clock(&c->log);
  if (locked) qm_unit_note_lock(&c->unit.insn.unit, 0);
  const uint64_t end = core_scpu_publish(s, m, c);
  c->cycles += 1;
  return end;
}
/* After WAI's own unit (its fetch, then nI internal cycles: bsnes 2, the loop's first idle and the end one, the end row sampling at the last one's start;
 * fpga 3, WAI's own internal cycle that never samples, the first wait cycle and the end one (facts/wai-fpga-sim.md); mesence 0): an interrupt wanted when it
 * started, or sampled at the start of internal cycle i < nI (that cycle's wait rows placed there), was seen by loop idle i and the unit already holds the idle
 * after it; one latched by the end row only was seen by idle nI: one wait cycle more. */
static void wai_after(CoreScpu *c, int wanted_before, size_t first) {
  Interp816 *cpu = c->cpu;
  const S65Shape *sh = shape65_lookup(c->table, c->last_key, c->last_extras);
  const unsigned ni = sh->sh.n - 1;
  c->wake_left = 0;
  if (!ni || !(cpu->irqWanted || cpu->nmiWanted)) return;
  unsigned k = wanted_before ? 1 : ni;
  for (unsigned i = 1; i < ni && k == ni; i++) {
    uint64_t at = ~0ull;
    for (size_t j = first; j < c->log.count; j++) if (c->log.e[j].kind == QM_UNIT_INSN && c->log.e[j].pos == i) { at = c->log.e[j].start; break; }
    if (at == ~0ull) continue;
    const uint32_t wkey = S65_KEY(0, (c->last_key >> 8) & 7, S65_CLS_WAI_IDLE, 0);
    unsigned ne; const QmEdge *ed = shape65_edges(c->table, wkey, 0, &ne);
    QmUnit *w = &c->prov.insn.unit;   /* scratch: the wait cycle at internal cycle i, only its end rows read */
    memset(&c->prov, 0, sizeof c->prov);
    c->prov.ncyc = 1; c->prov.cyc[0].type = CORE_ACC_IDLE; c->prov.cyc[0].len = (uint8_t)c->model->internal_clocks; c->prov.owner = c;
    c->prov.nedge = ne <= CORE_SCPU_MAX_EDGES ? ne : 0; memcpy(c->prov.edge, ed, c->prov.nedge * sizeof *ed);
    qm_unit_init(w, &s_insn_ops, QM_UNIT_INSN, QM_PART_SCPU, at, c->model->internal_clocks);
    qm_unit_bind_device(w, &c->part, QM_SHAPE_INSN, wkey);
    w->prev_cycle_len = c->unit.cyc[i - 1].len;
    if ((cpu->nmiWanted && qm_unit_interrupt_taken(w, QM_EVENT_NMI, c->wake_due[1])) || (cpu->irqWanted && qm_unit_interrupt_taken(w, QM_EVENT_IRQ, c->wake_due[0]))) k = i;
  }
  if (k + 1 <= ni) cpu->waiting = false;   /* woken inside the unit: the next step is the entry or the instruction */
  else c->wake_left = 1;
}

/* chip_irq_at_sync (execution model): the S-CPU's poll for a coprocessor's line before the last cycle of the instruction that ended at the log clock sees what the chip has made by the last
 * synchronization before that cycle (bsnes cpu/timing.cpp step<N,1>: a read synchronizes N-4 clocks into its cycle, a write at its end, an idle cycle not at all), strictly: a chip write ending
 * at that clock is made after the S-CPU's step. The entries delivered at the service end with the clock before it; UINT64_MAX: no limit (the row off, or no instruction to take it from). */
static int entry_is_halt(const QmEntry *e) { return (e->kind >= QM_UNIT_DMA_FIRST && e->kind <= QM_UNIT_DMA_LAST) || (e->kind >= QM_EVENT_HALT_HDMA && e->kind <= QM_EVENT_HALT_LAST); }
static uint64_t chip_line_sync_limit(const CoreScpu *c, uint64_t *poll, int prepared, uint64_t at_poll) {
  if (!shape_model_scpu(shape65_behavior(c->table))->chip_irq_at_sync || c->unit.ncyc < 2 || c->unit.ncyc > CORE_SCPU_MAX_CYCLES) return UINT64_MAX;
  /* Halts (an HDMA/DMA/refresh) placed at the instruction's end, or at the start of its last cycle, run in a bus step after the poll (bsnes read(): lastCycle() before
   * dmaEdge(); the halt after the last access follows it): the poll's clock is the end of the cycle before them. */
  uint64_t end = core_log_clock(&c->log), t;
  if (at_poll != UINT64_MAX) t = at_poll;   /* the poll's own clock (the last cycle's start as the placed halts left it): the unit is not whole in the log yet */
  else {
    if (prepared) { end += c->unit.insn.unit.base.length; }   /* the unit made and not yet published: its end if no halt lands in it */
    else for (size_t i = c->log.count; i-- > 0; ) {
      const QmEntry *e = &c->log.e[i];
      if (entry_is_halt(e) && e->start + e->length == end) { end = e->start; continue; }
      break;
    }
    t = end - c->unit.cyc[c->unit.ncyc - 1].len;   /* the start of the last cycle */
  }
  {   /* a halt inside the instruction (a refresh) that landed at the start of the last cycle or after it runs in that cycle's bus step, after the poll */
    uint64_t boff = 0;
    for (unsigned i = 0; i + 1 < c->unit.ncyc; i++) boff += c->unit.cyc[i].len;
    const QmUnit *u = &c->unit.insn.unit;
    for (unsigned k = 0; !prepared && k < u->nin; k++) if (u->in_at[k] >= boff && t >= u->in_len[k]) t -= u->in_len[k];
  }
  *poll = t;
  for (size_t i = c->log.count; !prepared && i-- > 0; ) {
    const QmEntry *e = &c->log.e[i];
    if (entry_is_halt(e) && e->start + e->length == t) { t = e->start; continue; }
    if (e->start >= t) continue;
    break;
  }
  for (unsigned i = c->unit.ncyc - 1; i-- > 0; ) {   /* the cycles before it, latest first: the end of the first one that synchronizes */
    const uint8_t ty = c->unit.cyc[i].type;
    if (ty == CORE_ACC_READ) return t >= 5 ? t - 5 : 0;   /* its sync is 4 clocks before its end; an entry ending there is not seen */
    if (ty == CORE_ACC_WRITE) return t >= 1 ? t - 1 : 0;
    t -= c->unit.cyc[i].len;
  }
  return t >= 1 ? t - 1 : 0;   /* none: the instruction's start */
}

/* A chip that is also synchronized at every scanline start (CPU::scanline, hcounter 0) made what it makes by that start: a start between the last bus synchronization and the poll moves the limit up to it (strictly, as above). */
static uint64_t chip_line_limit_of(const CoreScpu *c, int prepared, uint64_t at_poll) {
  uint64_t poll = 0;
  uint64_t lim = chip_line_sync_limit(c, &poll, prepared, at_poll);
  if (lim != UINT64_MAX && c->chip_line_at) {
    const uint64_t l = c->chip_line_at(c->chip_line_ctx, poll);
    if (l >= 1 && l <= poll && l - 1 > lim) lim = l - 1;
  }
  return lim;
}
static uint64_t chip_line_limit(const CoreScpu *c) { return chip_line_limit_of(c, 0, UINT64_MAX); }

/* ---- one step ---- */
/* One wait step of a stopped (STP) or waiting (WAI) S-CPU: the wait cycle, then the wake bookkeeping. The scheduler's service has run (core_scpu_step's compare). */
static uint64_t wait_step_body(CoreSched *s, CoreMember *m, CoreScpu *c) {
  Interp816 *cpu = c->cpu;
  if (cpu->stopped) return wait_cycle(s, m, c, S65_CLS_STP_IDLE);
  if (cpu->waiting) {
    const uint64_t end = wait_cycle(s, m, c, S65_CLS_WAI_IDLE);
    if (c->wake_left) {   /* the idle after the one that saw the interrupt: awake (interp816 runPending clears it the same) */
      c->wake_left = 0; cpu->waiting = false;
      /* The end-of-wait check takes the IRQ sampled at this last cycle's start (MesenCE ProcessHaltedState -> CheckForInterrupts: PrevIrqSource). A lock there (the
       * IRQ row's SHP_LOCK_SUPPRESS: an HDMA ran at that start) cancels the sample: the instruction after WAI runs first and its own end samples the IRQ again
       * (facts/mesence-wai-render.md D2). An NMI is not affected (NeedNmi survives the lock). Models without lock rows never get here with a lock. */
      const QmUnit *u = &c->unit.insn.unit;
      if (u->nlock && cpu->irqWanted && !cpu->nmiWanted && interp816_irqOpen(cpu) && !qm_unit_interrupt_taken(u, QM_EVENT_IRQ, 0))
        cpu->irqSample = (2u << 24) | (((uint32_t)cpu->k << 16) | cpu->pc);
    } else if (cpu->irqWanted || cpu->nmiWanted) c->wake_left = 1;
    return end;
  }
  return core_log_clock(&c->log);
}

/* The wait step for a caller that is not core_scpu_step (the compiled tier at an instruction edge while the CPU waits): the same service compare, then the same body.
 * 0: the CPU is neither stopped nor waiting, nothing done. Otherwise 1, *end the log clock after the wait cycle. */
int core_scpu_wait_step(CoreSched *s, CoreMember *m, CoreScpu *c, uint64_t *end) {
  if (!c->cpu->stopped && !c->cpu->waiting) return 0;
  if (core_log_clock(&c->log) >= s->next) { s->link_limit = chip_line_limit(c); core_sched_service(s); s->link_limit = UINT64_MAX; }
  *end = wait_step_body(s, m, c);
  return 1;
}

uint64_t core_scpu_step(CoreSched *s, CoreMember *m, CoreScpu *c) {
  Interp816 *cpu = c->cpu;
  if (core_log_clock(&c->log) >= s->next) {   /* the one compare: members whose next event has come plan theirs */
    s->link_limit = chip_line_limit(c);
    core_sched_service(s);
    s->link_limit = UINT64_MAX;
  }
  if (cpu->stopped || cpu->waiting) return wait_step_body(s, m, c);

  /* 1. which shape entry: an interrupt entry when one is pending and not masked, else the decoded instruction (interp816's own decode) */
  const unsigned mode = aot_shape_mode(cpu->e, cpu->mf, cpu->xf);
  uint32_t key; unsigned extras = 0;
  if (cpu->nmiWanted) key = S65_KEY(0, mode, S65_CLS_NMI, 0);
  else if (cpu->irqWanted && interp816_irqOpen(cpu)) key = S65_KEY(0, mode, S65_CLS_IRQ, 0);
  else {
    uint8_t op; Interp816Decode d;
    if (!interp816_decodeStart(cpu, rec_peek, c, &op, &d)) {
      /* BRK, COP, WAI, STP: no decode, and none is needed: their cycles have no runtime extras (the table's mask is 0) */
      if (!rec_peek(c, ((uint32_t)cpu->k << 16) | cpu->pc, &op) || shape65_extras_mask(c->table, op, mode) != 0) { core_fail("S-CPU: instruction cycles not known at its start"); return core_log_clock(&c->log); }
      d.extras = 0;
    }
    key = S65_KEY(op, mode, S65_CLS_INSN, 0); extras = d.extras;
  }
  c->last_pc24 = ((uint32_t)cpu->k << 16) | cpu->pc;

  /* 2. run it on the recording bus: the access list in bus order */
  c->rec.n = 0; c->nacc = 0; c->npred = 0;
  const int wanted_before = cpu->irqWanted || cpu->nmiWanted;
  const int irq_open = !cpu->i;   /* the I flag the instruction starts with decides (SEI/CLI: bsnes samples before the flag changes) */
  /* irq_after_nmi (execution model): an NMI entry chosen at a poll where an IRQ was wanted and open too (I as the poll had it: interp816_irqOpen) leaves that IRQ pending
   * (bsnes: the independent irqPending latch survives interrupt()), to be entered at the handler's first slot with I set by the entry; decided here, before the entry runs */
  const int irq_after_nmi = ((key >> 11) & 7) == S65_CLS_NMI && cpu->irqWanted && shape_model_scpu(shape65_behavior(c->table))->irq_after_nmi && interp816_irqOpen(cpu);
  if (c->prefix) { core_fail("S-CPU: a published prefix was left by the step before"); c->prefix = 0; }
  core_scpu_step_begin(c, s, key, extras);
  interp816_runOpcode(cpu);
  c->stepping = 0;
  const S65Shape *sh = shape65_lookup(c->table, key, extras);
  const unsigned kop = key & 0xff;
  if (((key >> 11) & 7) == S65_CLS_INSN && (kop == 0xcb || kop == 0xdb)) {
    const unsigned seq = kop == 0xcb ? c->wai_cycles : c->stp_cycles;   /* what the execution model's unit makes of WAI / STP: 0 = interp816's own record */
    if (seq && c->rec.n > seq) {
      /* WAI/STP: interp816 records bsnes's fetch and two idles; a unit with fewer (mesence WAI: the fetch; STP: fetch, idle) drops the surplus, which must be idle */
      for (unsigned i = seq; i < c->rec.n; i++) if (c->rec.cyc[i].type != CORE_ACC_IDLE) { core_fail("S-CPU: a WAI/STP cycle dropped for the table is not idle"); return core_log_clock(&c->log); }
      c->rec.n = seq;
    }
    if (kop == 0xcb && sh && seq && c->rec.n < seq && seq <= CORE_SCPU_MAX_CYCLES) {
      /* WAI: a unit with more (fpga: the fetch and three internal cycles, FPGA_WAI_THREE_INTERNALS) pads interp816's record with internal cycles, the mirror of the drop
       * above; a padded cycle makes no bus access, so the table's must be internal ones */
      for (unsigned i = c->rec.n; i < seq && i < sh->sh.n; i++) if (sh->sh.c[i].kind != AOT_CY_INTERNAL) { core_fail("S-CPU: a WAI cycle padded for the table is not internal"); return core_log_clock(&c->log); }
      while (c->rec.n < seq) core_dev_rec_idle(&c->rec);
    }
  }
  if (!sh || sh->sh.n != c->rec.n || c->rec.n > CORE_SCPU_MAX_CYCLES) { core_fail("S-CPU: the recorded cycles do not match the shape table entry"); return core_log_clock(&c->log); }

  uint8_t type[CORE_SCPU_MAX_CYCLES], fast[CORE_SCPU_MAX_CYCLES]; uint32_t addr[CORE_SCPU_MAX_CYCLES];
  for (unsigned i = 0; i < c->rec.n; i++) { type[i] = c->rec.cyc[i].type; addr[i] = c->rec.cyc[i].addr; fast[i] = c->rec.cyc[i].fast; }
  /* check builds: the cycle types too, as the bridge checks them (the entry's, or its idleIRQ variant's read of PC) */
  if (CORE_CHECK && !core_scpu_cycles_valid(c, key, extras, type, c->rec.n)) { core_fail("S-CPU: the recorded cycle types do not match the shape table entry"); return core_log_clock(&c->log); }
  if (!core_scpu_make_unit_speeds(c, key, extras, type, addr, fast, c->rec.n)) return core_log_clock(&c->log);
  /* idleIRQ (1b): armed here, decided at publication after the halts are placed; the variant's read of PC is the bus access interp816 made when it saw the interrupt */
  core_scpu_idle_arm(c, key, extras, irq_open);
  const uint64_t end = core_scpu_publish(s, m, c);
  const size_t first = c->step_first > c->log.first_seq ? (size_t)(c->step_first - c->log.first_seq) : 0;   /* the step's entries, its prefix's included */
  core_scpu_irq_sample_start(c, key, irq_open, ((uint32_t)cpu->k << 16) | cpu->pc);   /* an IRQ the publication raised at the unit's end: decided by the I flag the instruction started with */
  if (irq_after_nmi && cpu->irqWanted) cpu->irqSample = (1u << 24) | (((uint32_t)cpu->k << 16) | cpu->pc);   /* open at the handler's first slot (the sample slot of interp816_irqOpen): the IRQ entry follows */
  c->cycles += c->rec.n;
  if (CORE_CHECK && c->nacc) check_access_clocks(c, first);
  if (CORE_CHECK) for (unsigned i = 0; i < c->npred; i++) if (!c->pred[i].placed && c->pred[i].edge != qm_unit_end(&c->unit.insn.unit)) core_fail("S-CPU: a halt predicted for an access is not placed in its unit");   /* one at the unit's end (before the last write's access) is placed by the scheduler after it */
  c->npred = 0;
  if (c->variant) c->bus.read(c->bus.ctx, c->unit.cyc[c->variant_cycle].addr);
  const unsigned cls = (key >> 11) & 7;
  if (cls == S65_CLS_INSN && kop == 0xcb && cpu->waiting) {
    wai_after(c, wanted_before, first);
    /* A behavior whose interrupt entry leaves the wait state (interp816_entry_ends_wait: mesence) has WAI's own end-of-instruction check: an interrupt WAI's
     * end rows took (an NMI, an IRQ with I clear) is entered next, before any wait cycle, the CPU still waiting (facts/mesence-wai-render.md D1). wake_left 2
     * marks that entry; the wait goes on after it (below). */
    if (cpu->waiting && !interp816_entry_ends_wait(cpu) && (cpu->nmiWanted || (cpu->irqWanted && interp816_irqOpen(cpu)))) { cpu->waiting = false; c->wake_left = 2; }
  } else if (c->wake_left == 2) {
    /* the entry WAI's check took: the CPU is waiting again. An IRQ source is up during the entry's cycles (MesenCE DetectNmiSignalEdge sets _waiOver), so the wake
     * is already sampled: one wait cycle, then the handler. After an NMI entry (NeedNmi consumed, _waiOver cleared by WAI) the CPU waits for the next interrupt,
     * unless an IRQ is up too. */
    c->wake_left = 0;
    if (cls == S65_CLS_IRQ || cls == S65_CLS_NMI) { cpu->waiting = true; if (cls == S65_CLS_IRQ || cpu->irqWanted) c->wake_left = 1; }
  }
  if (c->entry_hook && cls != S65_CLS_INSN) c->entry_hook(c->entry_ctx, cls);
  if (c->trace) core_reftrace_edge(c->trace, cpu);   /* X: the instruction's or the entry's end state (wait cycles returned above) */
  return end;
}

/* ---- the reset entry (ShapeModel.reset of the execution model; the lengths of its cycles from the cost model) ---- */
/* One unit of the entry: the cycles given, edges from the run's cut rules over them (as every unit of the run: shape_policy_edges, step edges at
 * every cycle end), published like an instruction (the segment driver lands whatever is due inside). */
static int reset_unit(CoreSched *s, CoreMember *m, CoreScpu *c, const uint8_t *type, const uint32_t *addr, const uint8_t *len, unsigned n) {
  CoreInsnUnit *u = &c->unit;
  core_dev_unit_clear(u);
  ShapeCyc sc[CORE_SCPU_MAX_CYCLES]; uint64_t total = 0;
  for (unsigned i = 0; i < n; i++) {
    u->cyc[i].type = type[i]; u->cyc[i].addr = addr[i]; u->cyc[i].len = len[i]; u->cyc[i].fast = 0;
    sc[i] = (ShapeCyc){ len[i], type[i] == CORE_ACC_READ, type[i] == CORE_ACC_WRITE, 0, 1 };
    total += len[i];
  }
  u->ncyc = n; u->owner = c;
  uint32_t length = 0;
  u->nedge = shape_policy_edges(c->model, sc, n, u->edge, CORE_SCPU_MAX_EDGES, &length);
  if (u->nedge == ~0u || length != total) { core_fail("S-CPU: the reset entry's edges could not be built"); return 0; }
  qm_unit_init(&u->insn.unit, &s_insn_ops, QM_UNIT_INSN, QM_PART_SCPU, core_log_clock(&c->log), total);
  qm_unit_bind_device(&u->insn.unit, &c->part, QM_SHAPE_INSN, 0);
  u->insn.reps = 1;
  u->insn.unit.prev_cycle_len = c->prev_cycle_len;
  c->prev_cycle_len = len[n - 1];
  c->idle_armed = 0; c->variant = 0;
  core_scpu_publish(s, m, c);
  return 1;
}
/* A hold step (no bus cycle). A long one under cut rules with a row every 2 clocks (a mixed pair: fpga's 150-clock hold, MesenCE's refresh rule) has more
 * rows than a unit holds: it is published as two halves, split at an even clock (a row of that rule already; nothing else can be pending during the
 * power-on hold: no DMA or HDMA is enabled and the first refresh point is past it). */
static int reset_hold(CoreSched *s, CoreMember *m, CoreScpu *c, uint8_t len) {
  const uint8_t idle = CORE_ACC_IDLE; const uint32_t zero = 0;
  ShapeCyc sc = { len, 0, 0, 0, 1 }; QmEdge ed[CORE_SCPU_MAX_EDGES]; uint32_t length;
  if (shape_policy_edges(c->model, &sc, 1, ed, CORE_SCPU_MAX_EDGES, &length) != ~0u || len < 4) return reset_unit(s, m, c, &idle, &zero, &len, 1);
  const uint8_t a = (uint8_t)((len / 2) & ~1u), b = (uint8_t)(len - a);
  return reset_hold(s, m, c, a) && reset_hold(s, m, c, b);
}
int core_scpu_reset_entry(CoreSched *s, CoreMember *m, CoreScpu *c) {
  const ShapeModel *em = shape65_behavior(c->table);
  const ShapeResetEntry *r = em ? em->reset : NULL;
  if (!r) return 1;   /* a model without one: the run starts at the vector at its clock */
  Interp816 *cpu = c->cpu;
  /* the hold: no bus cycle; a step is one internal cycle of the cost model or the model's own master-clock step */
  const uint8_t hold = r->hold_step_clocks ? r->hold_step_clocks : c->model->internal_clocks;
  for (unsigned i = 0; i < r->hold_steps; i++) if (!reset_hold(s, m, c, hold)) return 0;
  uint16_t sp = r->s_reset;
  uint32_t pc = ((uint32_t)cpu->k << 16) | cpu->pc;   /* without the entry: the vector interp816_reset read (a peek in the model: no bus cycle) */
  if (r->entry) {
    /* the 65816 reset sequence from the power-on PC (000000): read of PC, an internal cycle, three pushes at S (emulation: S.l--), the vector */
    uint8_t type[7], len[7]; uint32_t addr[7];
    const uint8_t push[3] = { 0x00, 0x00, (uint8_t)(r->p_reset & ~0x10u) };   /* PC.h, PC.l, P with B clear (bsnes instruction.cpp:5-7) */
    unsigned n = 0;
    type[n] = CORE_ACC_READ; addr[n] = 0x000000; n++;
    type[n] = CORE_ACC_IDLE; addr[n] = 0; n++;
    for (unsigned k = 0; k < 3; k++) { type[n] = r->push_reads ? CORE_ACC_READ : CORE_ACC_WRITE; addr[n] = sp; n++; sp = (uint16_t)((sp & 0xff00u) | ((sp - 1) & 0xffu)); }
    type[n] = CORE_ACC_READ; addr[n] = 0x00fffc; n++;
    type[n] = CORE_ACC_READ; addr[n] = 0x00fffd; n++;
    for (unsigned i = 0; i < n; i++) len[i] = (uint8_t)(type[i] == CORE_ACC_IDLE ? c->model->internal_clocks : shape_bus_clocks(c->model, addr[i], 0));
    if (r->first_clocks) len[0] = r->first_clocks;
    uint8_t vec[2] = { 0, 0 };
    for (unsigned i = 0, k = 0; i < n; i++) {   /* the accesses, in bus order (WRAM and ROM: no access clock needed) */
      if (type[i] == CORE_ACC_IDLE) continue;
      if (type[i] == CORE_ACC_WRITE) c->bus.write(c->bus.ctx, addr[i], push[i - 2]);
      else { const uint8_t v = c->bus.read(c->bus.ctx, addr[i]); if (addr[i] >= 0x00fffc) vec[k++] = v; }
    }
    pc = (uint32_t)vec[0] | (uint32_t)vec[1] << 8;
    if (!reset_unit(s, m, c, type, addr, len, n)) return 0;
  }
  cpu->sp = sp; cpu->e = true; cpu->dp = 0; cpu->db = 0;
  interp816_setFlags(cpu, r->p_reset);
  cpu->k = (uint8_t)(pc >> 16); cpu->pc = (uint16_t)pc;
  c->cycles += r->entry ? 7 : 0;
  return 1;
}

uint64_t core_scpu_run(CoreSched *s, CoreMember *m, CoreScpu *c, uint64_t until) {
  while (core_log_clock(&c->log) < until) core_scpu_step(s, m, c);
  return core_log_clock(&c->log);
}

/* ---- interrupts ---- */
static void irq_take(void *ctx, const QmInterruptEvent *irq) {
  CoreScpu *c = ctx;
  const int on = irq->level != 0;
  const int nmi = qm_kind(&irq->ev.base) == QM_EVENT_NMI || qm_kind(&irq->ev.base) == QM_EVENT_NMI_ENABLE;
  if (on && !(nmi ? c->cpu->nmiWanted : c->cpu->irqWanted)) c->wake_due[nmi] = irq->ev.due;   /* WAI: where it arrived, to place its sample (wai_after) */
  if (nmi) c->cpu->nmiWanted = on; else c->cpu->irqWanted = on;
}
void core_scpu_irq_init(CoreInterruptEvent *e, CoreScpu *c, QmKind kind, uint64_t due, uint8_t level) {
  core_irq_init(e, kind, QM_PART_SCPU, due, 0, level, irq_take, c);
}
#else
typedef int core_scpu_disabled;
#endif

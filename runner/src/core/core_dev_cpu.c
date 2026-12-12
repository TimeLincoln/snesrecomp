/* core_dev_cpu.c: see core_dev_cpu.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <string.h>
#include "core_dev_cpu.h"

int core_dev_rec_matches(const CoreDevRec *r, const CoreDevPred *pred, unsigned npred) {
  if (r->n != npred) return 0;
  for (unsigned i = 0; i < npred; i++)
    if (!(r->cyc[i].type == pred[i].type && (pred[i].type == CORE_ACC_IDLE || r->cyc[i].addr == pred[i].addr))) return 0;
  return 1;
}
unsigned core_dev_rec_first_diff(const CoreDevRec *r, const CoreDevPred *pred, unsigned npred) {
  unsigned k = 0;
  while (k < npred && k < r->n && r->cyc[k].type == pred[k].type && (pred[k].type == CORE_ACC_IDLE || r->cyc[k].addr == pred[k].addr)) k++;
  return k;
}

/* ---- the cut and replay modes ---- */
uint8_t core_dev_rec_read_modal(CoreDevRec *r, uint32_t a) {
  const unsigned i = r->n;
  if ((r->mode & CORE_DEV_REC_CUT) && i == r->cut) longjmp(r->jb, 1);
  core_dev_rec_add(r, CORE_ACC_READ, a);
  if ((r->mode & CORE_DEV_REC_REPLAY) && i < r->replay) return r->val[i];   /* made before: its value, no hook, no access */
  if (r->hook) r->hook(r->owner, i, CORE_ACC_READ);
  const uint8_t v = r->io->read(r->io->ctx, a);
  if (i < CORE_DEV_REC_MAX) r->val[i] = v;
  return v;
}
void core_dev_rec_write_modal(CoreDevRec *r, uint32_t a, uint8_t v) {
  const unsigned i = r->n;
  if ((r->mode & CORE_DEV_REC_CUT) && i == r->cut) longjmp(r->jb, 1);
  core_dev_rec_add(r, CORE_ACC_WRITE, a);
  if ((r->mode & CORE_DEV_REC_REPLAY) && i < r->replay) return;   /* already applied */
  if (r->hook) r->hook(r->owner, i, CORE_ACC_WRITE);
  r->io->write(r->io->ctx, a, v);
}
void core_dev_rec_idle_modal(CoreDevRec *r) {
  const unsigned i = r->n;
  if ((r->mode & CORE_DEV_REC_CUT) && i == r->cut) longjmp(r->jb, 1);
  if (!((r->mode & CORE_DEV_REC_REPLAY) && i < r->replay) && r->hook_idle && r->hook) r->hook(r->owner, i, CORE_ACC_IDLE);
  core_dev_rec_add(r, CORE_ACC_IDLE, 0);
}
int core_dev_rec_run_cut(CoreDevRec *r, void (*run)(void *), void *arg) {
  if (setjmp(r->jb)) { r->mode = 0; return 1; }
  run(arg);
  r->mode = 0;
  return 0;
}

static void unit_piece(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  const CoreDevUnit *du = (const CoreDevUnit *)u;
  uint64_t b = 0;
  for (uint32_t k = 0; k < du->ncyc; k++) {
    const uint64_t e = b + du->cyc[k].len, lo = from > b ? from : b, hi = to < e ? to : e;
    if (lo < hi) {   /* a cycle cut by an event appears as two entries, one per side */
      QmEntry en = { at + (lo - from), hi - lo, lo, du->first + k, du->cyc[k].addr, u->base.kind, u->base.producer, du->cyc[k].type };
      qm_sink_append(sink, &en);
    }
    b = e;
  }
  u->resume_pos = (uint32_t)to;
}
static const QmEdge *unit_edges(const QmUnit *u, unsigned *n) {
  const CoreDevUnit *du = (const CoreDevUnit *)u;
  *n = du->nedge;
  return du->edge;
}
void core_dev_unit_ops_init(QmUnitOps *ops) {
  *ops = qm_unit_default_ops;
  ops->piece = unit_piece;
  ops->edges = unit_edges;
}

void core_dev_unit_build_steps(CoreDevUnit *u, const QmUnitOps *ops, QmKind kind, QmKind producer, uint64_t start, QmParticipant *part, QmShapeClass cls, uint32_t key,
                          unsigned extras, const CoreDevPred *pred, const uint32_t *plen, unsigned n, const CoreDevStepRows *rows) {
  core_dev_unit_clear(u);
  uint64_t total = 0;
  for (unsigned i = 0; i < n; i++) {
    u->cyc[i].type = pred[i].type; u->cyc[i].addr = pred[i].addr; u->cyc[i].len = plen[i]; u->cyc[i].fast = 0;
    u->edge[i] = (QmEdge){ (uint32_t)total, i ? rows->later_mask : rows->first_mask, 0u, i ? rows->later_flags : rows->first_flags };
    total += plen[i];
  }
  u->ncyc = n; u->nedge = n ? n : 1u;
  if (!n) u->edge[0] = (QmEdge){ 0, rows->first_mask, 0u, rows->first_flags };
  qm_unit_init(&u->insn.unit, ops, kind, producer, start, total);
  qm_unit_bind_device(&u->insn.unit, part, cls, key);
  u->insn.unit.shape_extras = extras;
  u->insn.reps = 1;
}

static void unit_cut_edge(CoreDevUnit *u, uint64_t off) {   /* the cut target as an edge of the unit (the announcement row): a prefix may end there */
  for (unsigned i = 0; i < u->nedge; i++) if (u->edge[i].offset == off) return;
  if (u->nedge >= CORE_DEV_MAX_EDGES) { core_fail("device unit: no room for a cut edge"); return; }
  unsigned i = u->nedge++;
  while (i && u->edge[i - 1].offset > off) { u->edge[i] = u->edge[i - 1]; i--; }
  u->edge[i] = (QmEdge){ (uint32_t)off, QM_EVENT_BIT(QM_EVENT_ANNOUNCE), 0u, 0u };
}
int core_dev_publish_front(CoreSched *s, CoreMember *m, CoreDevUnit *u, CoreLog *log, QmKind producer, uint64_t upto) {
  QmUnit *q = &u->insn.unit;
  const uint64_t start = q->base.start, end = start + q->base.length;
  const uint64_t lc = core_log_clock(log);
  if (end <= lc) return 1;
  if (lc >= upto) return 0;
  if (start < lc) q->published = (uint32_t)(lc - start);
  if (start > lc) {
    const uint64_t to = start < upto ? start : upto;
    const QmEntry g = { lc, to - lc, 0, 0, 0, producer, producer, 0 };
    core_log_append(log, &g);
    if (to < start) return 0;
  }
  if (end > upto) {
    QmSink sink = core_log_sink(log);
    unit_cut_edge(u, upto - start);
    qm_unit_publish_upto(q, &sink, upto);
    return 0;
  }
  core_publish_unit(s, m, q);
  return 1;
}

void core_dev_cpu_run_to(void *dev, const CoreDevCpuOps *ops, uint64_t target) {
  for (;;) {
    /* the other devices' cycles up to the target (more cannot matter to a step that ends by it); a full buffer: run to its last cycle, trim, go on */
    const int full = ops->feed_until(dev, target);
    const uint64_t fed = ops->frontier(dev);
    uint64_t limit = target < fed ? target : fed, last;
    if (full && ops->last_start(dev, &last) && last < limit) limit = last;
    const uint64_t before = ops->clock(dev);
    while (ops->clock(dev) < limit && ops->step(dev, limit)) {}
    const unsigned had = ops->held(dev);
    ops->trim(dev);
    if (!full) break;
    if (ops->held(dev) == had && ops->clock(dev) == before) { core_fail(ops->full_msg); break; }
  }
}
#else
typedef int core_dev_cpu_disabled;
#endif

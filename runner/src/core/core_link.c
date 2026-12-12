/* core_link.c: see core_link.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <string.h>
#include "core_link.h"

static inline uint8_t ecls(const QmEntry *e) { return (uint8_t)(e->pos >> 16); }
static inline uint16_t eid(const QmEntry *e) { return (uint16_t)e->pos; }

static int q_describe(const QmBase *m, char *buf, size_t n) {
  const CoreLinkQueue *q = (const CoreLinkQueue *)m;
  return snprintf(buf, n, " link entries=%zu consumed_next=%llu wake_at=%llu", q->log.count - (size_t)(q->cur.seq - q->log.first_seq),
                  (unsigned long long)q->consumed_next, (unsigned long long)q->wake_at);
}
static const QmBaseOps s_queue_ops = { qm_default_when, qm_default_end, qm_default_place, q_describe };

static void q_sync(CoreLinkQueue *q) { q->base.length = core_log_frontier(&q->log) - q->base.start; }   /* the frontier is the log's */
static size_t q_pending_first(const CoreLinkQueue *q) { return (size_t)(q->cur.seq - q->log.first_seq); }   /* index of the first unconsumed entry */

static int find_row(const CoreLink *l, uint16_t cls, uint16_t id) {
  for (unsigned i = 0; i < l->ndecl; i++) if (l->decl[i].cls == cls && l->decl[i].id == id) return (int)i;
  return -1;
}

int core_link_init(CoreLink *l, QmKind chip_kind, const CoreLinkDecl *rows, unsigned n, void *chip_ctx, void *cpu_ctx) {
  memset(l, 0, sizeof *l);
  if (n > CORE_LINK_MAX_ROUTES) { core_fail("link: too many declared routes"); return 0; }
  for (unsigned i = 0; i < n; i++) {
    if (rows[i].dir >= CORE_LINK_DIRS || rows[i].cls == CORE_LINK_ACK || rows[i].cls == 0) { core_fail("link: bad declaration row"); return 0; }
    for (unsigned j = 0; j < i; j++) if (rows[j].cls == rows[i].cls && rows[j].id == rows[i].id) { core_fail("link: a route is declared twice"); return 0; }
  }
  for (unsigned i = 0; i < n; i++) if (rows[i].dir == CORE_LINK_TO_CPU && (rows[i].flags & CORE_LINK_RAISES)) l->raises = 1;
  l->decl = rows; l->ndecl = n; l->ctx[CORE_LINK_TO_CHIP] = chip_ctx; l->ctx[CORE_LINK_TO_CPU] = cpu_ctx; l->chip_kind = chip_kind;
  for (unsigned d = 0; d < CORE_LINK_QUEUES; d++) {
    CoreLinkQueue *q = &l->q[d];
    qm_init(&q->base, &s_queue_ops, QM_EVENT_ANNOUNCE, d == CORE_LINK_TO_CHIP ? QM_PART_SCPU : chip_kind, 0, 0);
    core_log_init(&q->log, 0);
    core_cursor_attach(&q->cur, &q->log);
    q->wake_at = ANNOUNCE_NEVER;
  }
  l->horizon = 0;   /* unknown until the chip's first ack: it must be run */
  return 1;
}
void core_link_free(CoreLink *l) {
  for (unsigned d = 0; d < CORE_LINK_QUEUES; d++) { if (l->q[d].cur.log) core_cursor_detach(&l->q[d].cur); core_log_free(&l->q[d].log); }
}

/* ---- the horizon's derived part: the first unconsumed entry the chip watches ---- */
static void wake_recompute(CoreLink *l) {
  CoreLinkQueue *q = &l->q[CORE_LINK_TO_CHIP];
  q->wake_at = ANNOUNCE_NEVER;
  for (size_t i = q_pending_first(q); i < q->log.count; i++) {
    const QmEntry *e = &q->log.e[i];
    if (l->decl[e->reserved].flags & CORE_LINK_WAKES) { q->wake_at = e->start; break; }
  }
}

/* ---- producer side ---- */
static uint32_t level_before(const CoreLink *l, const CoreLinkQueue *q, unsigned route) {
  for (size_t i = q->log.count; i > q_pending_first(q); i--) if (q->log.e[i - 1].reserved == route) return q->log.e[i - 1].arg;
  return l->latched[route];
}
int core_link_post(CoreLink *l, uint16_t cls, uint16_t id, uint32_t value, uint64_t aux, uint64_t time) {
  const int r = find_row(l, cls, id);
  if (r < 0) { core_fail("link: post on an undeclared route"); return CORE_LINK_REFUSED; }
  const CoreLinkDecl *row = &l->decl[r];
  CoreLinkQueue *q = &l->q[row->dir];
  if ((row->flags & CORE_LINK_LEVEL) && level_before(l, q, (unsigned)r) == value) return CORE_LINK_SAME;
  QmEntry e; memset(&e, 0, sizeof e);
  e.start = time; e.length = 0; e.unit_offset = aux; e.pos = ((uint32_t)cls << 16) | id; e.arg = value;
  e.kind = QM_EVENT_ANNOUNCE; e.producer = (uint8_t)q->base.producer; e.reserved = (uint16_t)r;
  if (!core_log_append(&q->log, &e)) return CORE_LINK_REFUSED;
  if (l->tap) l->tap(l->tap_ctx, row->dir, &e);
  if ((row->flags & CORE_LINK_WAKES) && row->dir == CORE_LINK_TO_CHIP && time < q->wake_at) q->wake_at = time;
  q_sync(q);
  return CORE_LINK_POSTED;
}
int core_link_raised_by(CoreLink *l, uint64_t limit, uint64_t *due) {
  QmEntry e;
  if (!core_cursor_peek(&l->q[CORE_LINK_TO_CPU].cur, &e) || e.start > limit || e.arg != 1u) return 0;
  *due = e.start;
  return 1;
}
int core_link_ack(CoreLink *l, uint64_t end, int diverted, uint32_t output, uint64_t horizon) {
  CoreLinkQueue *q = &l->q[CORE_LINK_ACKS];
  QmEntry e; memset(&e, 0, sizeof e);
  e.start = end; e.unit_offset = horizon; e.pos = (uint32_t)CORE_LINK_ACK << 16; e.arg = output;
  e.kind = QM_EVENT_ANNOUNCE; e.producer = (uint8_t)q->base.producer; e.reserved = diverted ? 1u : 0u;
  if (!core_log_append(&q->log, &e)) return 0;
  if (l->tap) l->tap(l->tap_ctx, CORE_LINK_ACKS, &e);
  q_sync(q);
  return 1;
}

/* ---- consumer side ---- */
enum { UNTIL_INCL, UNTIL_EXCL };
static unsigned consume_impl(CoreLink *l, unsigned dir, uint64_t bound, int mode) {
  CoreLinkQueue *q = &l->q[dir];
  QmEntry e; unsigned n = 0, any = 0;
  while (core_cursor_peek(&q->cur, &e)) {
    if (mode == UNTIL_INCL ? e.start > bound : e.start >= bound) break;
    core_cursor_next(&q->cur, &e);
    any = 1; q->consumed_next = e.start + 1;
    const CoreLinkDecl *row = &l->decl[e.reserved];
    l->latched[e.reserved] = e.arg;
    if (row->apply) {
      const CoreLinkEntry ce = { e.start, e.unit_offset, e.arg, eid(&e), ecls(&e), (uint8_t)dir, e.reserved };
      row->apply(l->ctx[dir], &ce);
    }
    n++;
  }
  if (any) { core_log_trim(&q->log); if (dir == CORE_LINK_TO_CHIP) wake_recompute(l); q_sync(q); }
  return n;
}
unsigned core_link_consume(CoreLink *l, unsigned dir, uint64_t upto) { return consume_impl(l, dir, upto, UNTIL_INCL); }
unsigned core_link_consume_before(CoreLink *l, unsigned dir, uint64_t t) { return consume_impl(l, dir, t, UNTIL_EXCL); }

uint64_t core_link_due(const CoreLink *l, unsigned dir) {
  const CoreLinkQueue *q = &l->q[dir];
  if (q_pending_first(q) < q->log.count) return q->log.e[q_pending_first(q)].start;
  return ANNOUNCE_NEVER;
}
uint64_t core_link_due_route(const CoreLink *l, uint16_t cls, uint16_t id) {
  const int r = find_row(l, cls, id);
  if (r < 0) return ANNOUNCE_NEVER;
  const CoreLinkQueue *q = &l->q[l->decl[r].dir];
  for (size_t i = q_pending_first(q); i < q->log.count; i++) if (q->log.e[i].reserved == (unsigned)r) return q->log.e[i].start;
  return ANNOUNCE_NEVER;
}
uint32_t core_link_value(const CoreLink *l, uint16_t cls, uint16_t id) { const int r = find_row(l, cls, id); return r < 0 ? 0 : l->latched[r]; }

int core_link_take_ack(CoreLink *l, CoreLinkAck *out) {
  CoreLinkQueue *q = &l->q[CORE_LINK_ACKS];
  QmEntry e; int got = 0;
  while (core_cursor_next(&q->cur, &e)) {      /* every unconsumed ack is consumed; the latest supersedes the others */
    q->consumed_next = e.start + 1;
    l->ack = (CoreLinkAck){ e.start, e.unit_offset, e.arg, (uint8_t)(e.reserved & 1u), 1 }; got = 1;
  }
  if (got) { core_log_trim(&q->log); q_sync(q); }
  if (!l->ack.valid) return 0;
  if (out) *out = l->ack;
  l->ack.valid = 0;
  return 1;
}

/* ---- quiet horizons and calls ---- */
uint64_t core_link_horizon(const CoreLink *l) {
  const uint64_t w = l->q[CORE_LINK_TO_CHIP].wake_at;
  return l->horizon && w < l->horizon ? w : l->horizon;   /* 0 stays 0 (unknown) */
}
uint64_t core_link_next_event(const CoreLink *l, uint16_t what, uint64_t now) {
  (void)what; (void)now;
  if (!l->raises) return ANNOUNCE_NEVER;
  const uint64_t h = core_link_horizon(l);
  if (!h) return 0;
  const uint64_t d = core_link_due(l, CORE_LINK_TO_CPU);
  return d < h ? d : h;
}
int core_link_call_needed(const CoreLink *l, uint64_t target) { const uint64_t h = core_link_horizon(l); return h == 0 || h <= target; }

int core_link_catch_up(CoreLink *l, QmParticipant *chip, uint64_t target, CoreLinkAck *out) {
  if (!core_link_call_needed(l, target)) {
    l->skipped++;
    *out = (CoreLinkAck){ target, core_link_horizon(l), 0, 0, 1 };   /* quiet: as of the target the chip is where it was */
    return CORE_LINK_SKIPPED;
  }
  l->calls++;
  const uint64_t reached = qm_part_catch_up(chip, target);
  CoreLinkAck a;
  if (!core_link_take_ack(l, &a)) { core_fail("link: the callee published no ack"); a = (CoreLinkAck){ reached, 0, 0, 0, 1 }; }
  else if (a.end > target) core_fail("link: the ack ends beyond the target");
  l->horizon = a.horizon;
  *out = a;
  return CORE_LINK_CALLED;
}

/* ---- a cut lands ---- */
unsigned core_link_cut(CoreLink *l, uint64_t t) {
  for (unsigned d = 0; d < CORE_LINK_QUEUES; d++)
    if (l->q[d].consumed_next > t) { core_fail("link: a cut lands below an entry that was already consumed"); return 0; }
  unsigned popped = 0;
  for (unsigned d = 0; d < CORE_LINK_QUEUES; d++) { popped += (unsigned)core_log_pop_from(&l->q[d].log, t); q_sync(&l->q[d]); }
  if (l->ack.valid && l->ack.end >= t) l->ack.valid = 0;
  wake_recompute(l);
  return popped;
}

/* ---- save and load ---- */
#define SL(x) sli->func(sli, &(x), sizeof(x))
int core_link_saveload(CoreLink *l, SaveLoadInfo *sli) {
  uint32_t nd = l->ndecl; SL(nd);
  if (nd != l->ndecl) { core_fail("save state: link route count differs"); return 0; }
  SL(l->horizon); SL(l->ack.end); SL(l->ack.horizon); SL(l->ack.output); SL(l->ack.diverted); SL(l->ack.valid);
  for (unsigned i = 0; i < l->ndecl; i++) SL(l->latched[i]);
  for (unsigned d = 0; d < CORE_LINK_QUEUES; d++) {
    CoreLinkQueue *q = &l->q[d];
    uint64_t end = core_log_frontier(&q->log), cn = q->consumed_next;
    uint32_t n = sli->loading ? 0 : (uint32_t)(q->log.count - q_pending_first(q));
    SL(end); SL(cn); SL(n);
    if (sli->loading && n > (1u << 20)) { core_fail("save state: link entry count out of range"); return 0; }
    q->consumed_next = cn;
    if (sli->loading) {
      /* the log restarts where the first unconsumed entry starts (or at the saved end), then the entries are appended in order */
      core_log_restart(&q->log, n ? 0 : end);
      for (uint32_t i = 0; i < n; i++) {
        QmEntry e; memset(&e, 0, sizeof e);
        SL(e.start); SL(e.length); SL(e.unit_offset); SL(e.pos); SL(e.arg); SL(e.kind); SL(e.producer); SL(e.reserved);
        if (i == 0) core_log_restart(&q->log, e.start);
        if (d != CORE_LINK_ACKS && e.reserved >= l->ndecl) { core_fail("save state: link entry names no route"); return 0; }
        if (!core_log_append(&q->log, &e)) return 0;
      }
    } else {
      for (size_t i = q_pending_first(q); i < q->log.count; i++) {
        QmEntry e = q->log.e[i];
        SL(e.start); SL(e.length); SL(e.unit_offset); SL(e.pos); SL(e.arg); SL(e.kind); SL(e.producer); SL(e.reserved);
      }
    }
    q_sync(q);
  }
  if (sli->loading) wake_recompute(l);
  return 1;
}
#else
typedef int core_link_disabled;
#endif

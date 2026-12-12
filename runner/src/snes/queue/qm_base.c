/* qm_base.c: the generic functions that use only the queue-member interface (qm_base.h, qm_event.h, qm_unit.h, qm_participant.h):
 * base defaults, describe/trace helpers, the shared segment behavior of units, the segmented-publication driver (Rule 9), the
 * generic min over participants. Nothing here names a chip or tests a device kind. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "qm_base.h"
#include "qm_event.h"
#include "qm_unit.h"
#include "qm_participant.h"

/* ---- base ---- */
uint64_t qm_default_when(const QmBase *m) { return m->start; }
uint64_t qm_default_end(const QmBase *m) { return m->start + m->length; }
void qm_default_place(QmBase *m, uint64_t start, uint64_t length) { m->start = start; m->length = length; }
const QmBaseOps qm_base_default_ops = { qm_default_when, qm_default_end, qm_default_place, NULL };

void qm_init(QmBase *m, const QmBaseOps *ops, QmKind kind, QmKind producer, uint64_t start, uint64_t length) {
  m->ops = ops; m->kind = (uint8_t)kind; m->producer = (uint8_t)producer; m->flags = 0;
  m->start = start; m->length = length;
}

const char *qm_kind_name(QmKind k) {
  switch (k) {
    case QM_PART_SCPU: return "scpu";        case QM_PART_SA1: return "sa1";          case QM_PART_SUPERFX: return "superfx";
    case QM_PART_CX4: return "cx4";          case QM_PART_DSP1: return "dsp1";        case QM_PART_SDD1: return "sdd1";
    case QM_PART_APU: return "apu";          case QM_PART_PPU: return "ppu";          case QM_PART_MSU1: return "msu1";
    case QM_UNIT_INSN: return "insn";        case QM_UNIT_BLOCK: return "block";
    case QM_UNIT_DMA: return "dma";          case QM_UNIT_DMA_GENERAL: return "dma-general"; case QM_UNIT_DMA_HDMA: return "dma-hdma";
    case QM_UNIT_DMA_SA1: return "dma-sa1";  case QM_UNIT_DMA_SA1_CC: return "dma-sa1-cc";   case QM_UNIT_DMA_SDD1: return "dma-sdd1";
    case QM_UNIT_DMA_CX4: return "dma-cx4";  case QM_EVENT_HALT_HDMA: return "halt-hdma";    case QM_EVENT_HALT_REFRESH: return "halt-refresh";
    case QM_EVENT_HALT_DMA: return "halt-dma"; case QM_EVENT_IRQ: return "irq";      case QM_EVENT_NMI: return "nmi";
    case QM_EVENT_ANNOUNCE: return "announce"; case QM_EVENT_WAIT: return "wait"; case QM_EVENT_NMI_ENABLE: return "nmi-enable";    case QM_KIND_NONE: return "none";
    default: return "?";
  }
}

int qm_describe(const QmBase *m, char *buf, size_t n) {
  if (!n) return 0;
  int w = snprintf(buf, n, "kind=%s producer=%s start=%llu length=%llu", qm_kind_name(qm_kind(m)), qm_kind_name(qm_producer(m)),
                   (unsigned long long)m->start, (unsigned long long)m->length);
  if (w < 0) { buf[0] = 0; return 0; }
  if ((size_t)w >= n) return (int)(n - 1);
  if (m->ops->describe) { int x = m->ops->describe(m, buf + w, n - (size_t)w); if (x > 0) w += x; }
  return w < (int)n ? w : (int)(n - 1);
}

static void default_fail(const char *msg) { fprintf(stderr, "[queue member] %s\n", msg); abort(); }
static QmFailFn s_fail = default_fail;
void qm_set_fail_handler(QmFailFn fn) { s_fail = fn ? fn : default_fail; }
#if QM_CHECK
static void fail_msg(const char *fmt, const char *a, unsigned b) {
  char msg[200]; snprintf(msg, sizeof msg, fmt, a, b); s_fail(msg);
}
#endif
int qm_kind_fail(const QmBase *m, QmKind lo, QmKind hi, const char *type, const char *file, int line) {
  char msg[200];
  snprintf(msg, sizeof msg, "downcast to %s: member kind %s (0x%02x) outside [0x%02x, 0x%02x] at %s:%d", type, qm_kind_name(qm_kind(m)),
           (unsigned)m->kind, (unsigned)lo, (unsigned)hi, file, line);
  s_fail(msg);
  return 0;
}

/* ---- events ---- */
uint64_t qm_event_length_field(const QmEvent *ev) { return ev->base.length; }
void qm_event_apply_marker(QmEvent *ev, QmSink *sink) {
  QmEntry e = { ev->base.start, qm_event_length(ev), 0, 0, 0, ev->base.kind, ev->base.producer, 0 };
  qm_sink_append(sink, &e);
}
const QmEventOps qm_event_default_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, qm_event_apply_marker, qm_event_length_field };
void qm_event_init(QmEvent *ev, const QmEventOps *ops, QmKind kind, QmKind producer, uint64_t start, uint64_t length) {
  qm_init(&ev->base, &ops->base, kind, producer, start, length);
  ev->due = start; ev->shape = NULL;
}

/* ---- units ---- */
void qm_unit_place(QmBase *m, uint64_t start, uint64_t length) {
  qm_default_place(m, start, length);
  QmUnit *u = QM_CONTAINER_OF(m, QmUnit, base);
  u->published = 0; u->inserted = 0; u->clean = 0; u->resume_pos = 0; u->nlock = 0; u->nin = 0;
}

const QmEdge *qm_unit_edges_default(const QmUnit *u, unsigned *n) {
  *n = 0;
  if (!u->shape || !u->shape->edges) return NULL;
  return u->shape->edges(u->shape->table, u->shape_key, u->shape_extras, n);
}
static const QmEdge *unit_edges(const QmUnit *u, unsigned *n) { return qm_unit_ops(u)->edges(u, n); }

/* the cursor without the in-cycle halts inserted at or after P: where an event of QM_F_KEEPS_AGE due at P is clamped to */
static uint64_t aged_floor(const QmUnit *u, uint64_t P) {
  uint64_t cur = qm_unit_cursor(u);
  for (unsigned k = 0; k < u->nin; k++) if (u->base.start + u->in_at[k] >= P && cur >= u->in_len[k]) cur -= u->in_len[k];
  return cur;
}
static uint64_t find_edge_from(const QmUnit *u, uint64_t P, QmKind event_kind, uint64_t floor) {
  const uint64_t cur = qm_unit_cursor(u), end = qm_unit_end(u), q = P > floor ? P : floor;
  if (q >= end) return QM_NO_EDGE;
  unsigned n; const QmEdge *ed = unit_edges(u, &n);
  if (!ed) return q;   /* no edge list yet (TODO(inventory)): any clock, any kind */
  const uint64_t base = u->base.start + u->inserted, bit = QM_EVENT_BIT(event_kind);
  for (unsigned i = 0; i < n; i++) {
    const uint64_t at = base + ed[i].offset;
    uint64_t back = ed[i].back, qq = q;
    if (ed[i].flags & (QM_EDGE_PREV_CYCLE | QM_EDGE_UNCLAMPED)) qq = P;
    if (ed[i].flags & QM_EDGE_PREV_CYCLE) {   /* serves due times up to start - prev_cycle_len + (flags >> 8): back = offset + prev_cycle_len - (flags >> 8) */
      if (!u->prev_cycle_len || u->prev_cycle_len < QM_EDGE_NN(ed[i].flags)) continue;
      back = (uint64_t)ed[i].back + u->prev_cycle_len - QM_EDGE_NN(ed[i].flags);
    }
    if (at < end && at >= cur && at >= qq + back && (ed[i].cut_mask & bit)) return at;
  }
  return QM_NO_EDGE;
}
uint64_t qm_unit_find_edge_default(const QmUnit *u, uint64_t P, QmKind event_kind) { return find_edge_from(u, P, event_kind, qm_unit_cursor(u) - (u->age_from_due ? u->clean : 0u)); }
uint64_t qm_unit_find_edge_aged(const QmUnit *u, uint64_t P, QmKind event_kind) { return find_edge_from(u, P, event_kind, aged_floor(u, P)); }

uint64_t qm_unit_find_edge_accepted(const QmUnit *u, uint64_t P, QmKind event_kind) {
  const uint64_t cur = qm_unit_cursor(u), end = qm_unit_end(u), q = P > cur ? P : cur;
  if (q >= end) return QM_NO_EDGE;
  unsigned n; const QmEdge *ed = unit_edges(u, &n);
  if (!ed) return q;
  const uint64_t base = u->base.start + u->inserted, bit = QM_EVENT_BIT(event_kind);
  uint64_t best = QM_NO_EDGE;
  for (unsigned i = 0; i < n; i++) {
    if (!(ed[i].cut_mask & bit) || (ed[i].flags & (QM_EDGE_PREV_CYCLE | QM_EDGE_UNCLAMPED)) || ed[i].back > ed[i].offset) continue;
    const uint64_t at = base + ed[i].offset, c = at - ed[i].back;   /* its check point where that is an edge (lag 0 at the sample), else the edge itself */
    const uint64_t e = c >= q && qm_unit_is_edge(u, c) ? c : at;
    if (e >= q && e < end && e < best) best = e;
  }
  return best;
}

uint32_t qm_unit_edge_flags(const QmUnit *u, uint64_t P, QmKind event_kind) {
  unsigned n; const QmEdge *ed = unit_edges(u, &n);
  uint32_t f = 0;
  for (unsigned i = 0; ed && i < n; i++) if (u->base.start + u->inserted + ed[i].offset == P && (ed[i].cut_mask & QM_EVENT_BIT(event_kind))) f |= ed[i].flags;
  return f;
}

uint64_t qm_unit_end_before_access(const QmUnit *u, QmKind event_kind) {
  unsigned n; const QmEdge *ed = unit_edges(u, &n);
  for (unsigned i = 0; ed && i < n; i++)
    if (ed[i].offset == u->base.length && (ed[i].flags & QM_EDGE_BEFORE_ACCESS) && (ed[i].cut_mask & QM_EVENT_BIT(event_kind))) return qm_unit_end(u);
  return QM_NO_EDGE;
}

int qm_unit_is_edge(const QmUnit *u, uint64_t P) {
  if (P <= qm_unit_cursor(u) || P >= qm_unit_end(u)) return 1;
  unsigned n; const QmEdge *ed = unit_edges(u, &n);
  if (!ed) return 1;
  for (unsigned i = 0; i < n; i++) if (u->base.start + u->inserted + ed[i].offset == P) return 1;
  return 0;
}

uint64_t qm_unit_publish_upto_default(QmUnit *u, QmSink *sink, uint64_t P) {
  const uint64_t cur = qm_unit_cursor(u);
  if (P <= cur || qm_unit_done(u)) return u->published;
#if QM_CHECK
  if (!qm_unit_is_edge(u, P)) fail_msg("publish_upto(%s): P=%u is not an edge of the unit's shape", qm_kind_name(qm_kind(&u->base)), (unsigned)P);
#endif
  uint64_t to = P - u->base.start - u->inserted;
  if (to > u->base.length) to = u->base.length;
  qm_unit_ops(u)->piece(u, sink, u->published, to, cur);
  u->clean += (uint32_t)(to - u->published);
  u->published = to;
  return u->published;
}

void qm_unit_note_lock(QmUnit *u, uint32_t body_offset) { if (u->nlock < 8) u->lock_at[u->nlock++] = body_offset; }
static int unit_locked_at(const QmUnit *u, uint64_t off) { for (unsigned i = 0; i < u->nlock; i++) if (u->lock_at[i] == off) return 1; return 0; }
int qm_unit_interrupt_taken(const QmUnit *u, QmKind kind, uint64_t due) {
  unsigned n = 0;
  const QmEdge *ed = qm_unit_ops(u)->edges(u, &n);
  const uint64_t end = qm_unit_end(u), bit = QM_EVENT_BIT(kind);
  for (unsigned i = 0; ed && i < n; i++) {
    if (ed[i].offset != u->base.length || !(ed[i].cut_mask & bit)) continue;
    uint64_t back = ed[i].back;
    if (ed[i].flags & QM_EDGE_PREV_CYCLE) {   /* the sample is in the previous unit's last cycle: needs its length */
      if (!u->prev_cycle_len || u->prev_cycle_len < QM_EDGE_NN(ed[i].flags)) continue;
      back += u->prev_cycle_len - QM_EDGE_NN(ed[i].flags);
    }
    /* halts that belong to a cycle the sample precedes (QM_F_IN_CYCLE, landed after the sample point in the body) do not move the sample */
    uint64_t after = 0;
    for (unsigned k = 0; k < u->nin; k++) {
      const int64_t at = (int64_t)u->in_at[k], s = (int64_t)u->base.length - (int64_t)back;
      if (at > s || ((u->in_after >> k) & 1 && at == s)) after += u->in_len[k];   /* an AFTER_SAMPLE halt at the sampling start itself runs after the sample */
    }
    if (due + back > end - after) continue;
    if ((ed[i].flags & QM_EDGE_LOCK) && unit_locked_at(u, (uint64_t)ed[i].offset - QM_EDGE_LOCK_DIST(ed[i].flags))) continue;
    return 1;
  }
  return 0;
}

uint64_t qm_unit_insert_default(QmUnit *u, QmSink *sink, QmEvent *ev) {
  const uint64_t cur = qm_unit_cursor(u);
  if (ev->base.flags & QM_F_LOCKS_START) qm_unit_note_lock(u, (uint32_t)u->published);
  if (ev->base.start != cur) qm_place(&ev->base, cur, ev->base.length);   /* it lands where the unit has been published to */
  qm_event_apply(ev, sink);
  const uint64_t len = qm_event_length(ev);
  if ((ev->base.flags & (QM_F_IN_CYCLE | QM_F_AFTER_SAMPLE)) && u->nin < 8) { if (ev->base.flags & QM_F_AFTER_SAMPLE) u->in_after |= (uint8_t)(1u << u->nin); u->in_at[u->nin] = (uint32_t)u->published; u->in_len[u->nin++] = (uint32_t)len; }
  u->inserted += len;
  u->clean = 0;
  return len;
}

void qm_unit_resume_default(QmUnit *u, QmSink *sink) {
  if (qm_unit_done(u)) return;
  qm_unit_ops(u)->piece(u, sink, u->published, u->base.length, qm_unit_cursor(u));
  u->published = u->base.length;
}

void qm_unit_piece_marker(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  QmEntry e = { at, to - from, from, u->resume_pos, 0, u->base.kind, u->base.producer, 0 };
  qm_sink_append(sink, &e);
  u->resume_pos = (uint32_t)to;
}

const QmUnitOps qm_unit_default_ops = {
  { qm_default_when, qm_default_end, qm_unit_place, NULL },
  qm_unit_piece_marker, qm_unit_edges_default, qm_unit_find_edge_default, qm_unit_publish_upto_default, qm_unit_insert_default, qm_unit_resume_default
};

void qm_unit_init(QmUnit *u, const QmUnitOps *ops, QmKind kind, QmKind producer, uint64_t start, uint64_t length) {
  memset(u, 0, sizeof *u);
  qm_init(&u->base, &ops->base, kind, producer, start, length);
}

void qm_unit_bind_device(QmUnit *u, const QmParticipant *device, QmShapeClass cls, uint32_t key) {
  u->shape = qm_shape_of(device, cls);
  u->shape_key = key;
  u->base.producer = device->base.kind;
}

/* The segmented-publication driver. Written once against the ops; kind-free. */
uint64_t qm_publish_segmented(QmUnit *u, QmSink *sink, QmEventSource *src) {
  QmEvent *ev;
  while ((ev = src->peek(src->ctx, qm_unit_end(u) + (u->end_lands ? 1u : 0u))) != NULL) {
    if (qm_unit_end(u) <= ev->due && !(u->end_lands & QM_EVENT_BIT(qm_kind(&ev->base)))) break;   /* due at the end: only a kind the unit lands there */
    uint64_t edge = qm_event_find_edge(u, ev, ev->base.start);
    if (edge == QM_NO_EDGE) break;   /* no allowed edge before the end: the event follows the unit (the scheduler applies it) */
    QmEvent *first = qm_source_reorder(u, src, ev, &edge);
    if (first) ev = first;
    qm_unit_publish_upto(u, sink, edge);
    if (first) src->take_ev(src->ctx, first); else src->take(src->ctx);
    qm_unit_insert(u, sink, ev);
  }
  qm_unit_resume(u, sink);
  return qm_unit_end(u);
}

/* ---- DMA: shared unit behavior with a slot-based piece ---- */
void qm_dma_piece(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  QmDmaUnit *d = (QmDmaUnit *)u;   /* the unit is the first member */
  QmEntry e = { at, to - from, from, d->byte_index, 0, u->base.kind, u->base.producer, 0 };
  qm_sink_append(sink, &e);
  uint64_t slot = to > d->setup_cycles && d->slot_cycles ? (to - d->setup_cycles) / d->slot_cycles : 0;
  if (slot > d->byte_count) slot = d->byte_count;
  d->byte_index = (uint32_t)slot;
  u->resume_pos = (uint32_t)slot;
}

const QmUnitOps qm_dma_default_ops = {
  { qm_default_when, qm_default_end, qm_unit_place, NULL },
  qm_dma_piece, qm_unit_edges_default, qm_unit_find_edge_default, qm_unit_publish_upto_default, qm_unit_insert_default, qm_unit_resume_default
};

void qm_dma_init(QmDmaUnit *d, const QmUnitOps *ops, QmKind kind, QmKind producer, uint64_t start, uint8_t channel,
                 uint32_t byte_count, uint32_t setup_cycles, uint32_t slot_cycles) {
  memset(d, 0, sizeof *d);
  qm_unit_init(&d->unit, ops, kind, producer, start, (uint64_t)setup_cycles + (uint64_t)byte_count * slot_cycles);
  d->channel = channel; d->byte_count = byte_count; d->setup_cycles = setup_cycles; d->slot_cycles = slot_cycles;
}

/* ---- participants ---- */
void qm_part_init(QmParticipant *p, const QmParticipantOps *ops, QmKind kind) {
  memset(p, 0, sizeof *p);
  qm_init(&p->base, &ops->base, kind, kind, 0, 0);
  p->announce.dev = p;
}

uint64_t qm_part_catch_up(QmParticipant *p, uint64_t target) {
  p->target = target;
  const uint64_t reached = qm_part_ops(p)->catch_up(p, target);
  p->base.length = reached - p->base.start;
  return reached;
}

uint64_t qm_min_next_event(QmParticipant *const *parts, unsigned n, uint16_t what, uint64_t now) {
  uint64_t v = ANNOUNCE_NEVER;
  for (unsigned i = 0; i < n; i++) {
    const uint64_t t = qm_part_next_event(parts[i], what, now);
    if (t == 0) return 0;   /* one participant cannot say: the minimum is unknown */
    if (t < v) v = t;
  }
  return v;
}

/* ---- merged blocks: edges composed from the members' shapes ---- */
unsigned qm_block_compose_edges(const QmShapeTable *t, const QmBlockDef *def, int memsel, QmEdge *out, unsigned cap, uint64_t *length, QmBlockLayout *lay) {
  const QmBlockMember *m = def->member; const unsigned n = def->member_count;
  if (t && t->compose) return t->compose(t->table, m, n, memsel, out, cap, length, lay);
  uint64_t off = 0; unsigned k = 0; uint32_t prev_last = 0;
  for (unsigned i = 0; i < n; i++) {
    if (!t || !t->length || !qm_shape_lookup(t, m[i].shape_id, 0)) return QM_COMPOSE_FAIL;
    unsigned ne = 0; const QmEdge *e = t->edges ? t->edges(t->table, m[i].shape_id, 0, &ne) : NULL;
    if (!e) { if (k >= cap) return QM_COMPOSE_FAIL; out[k] = (QmEdge){ (uint32_t)off, QM_ANY_EVENT, 0, 0 }; k++; }
    uint32_t last = 0;
    for (unsigned j = 0; e && j < ne; j++) {
      if (e[j].flags & QM_EDGE_LAST_CYCLE) { last = e[j].back; if (i + 1 < n) continue; }   /* kept only at the block's end */
      if (k >= cap) return QM_COMPOSE_FAIL;
      out[k] = e[j]; out[k].offset = (uint32_t)(off + e[j].offset);
      if (i && (e[j].flags & QM_EDGE_PREV_CYCLE)) {   /* resolve against the previous member's last cycle */
        const unsigned nm1 = QM_EDGE_NN(e[j].flags);
        if (!prev_last || prev_last < nm1) continue;
        out[k].back = e[j].back + prev_last - nm1; out[k].flags = (out[k].flags & ~(QM_EDGE_PREV_CYCLE | 0xff00u)) | QM_EDGE_UNCLAMPED;
      }
      k++;
    }
    prev_last = last;
    if (lay) { lay[i].first_cycle = 0; lay[i].clock_offset = (uint32_t)off; lay[i].ncycles = 0; lay[i].runtime = m[i].rt_extras != 0; }
    off += t->length(t->table, m[i].shape_id, 0);
  }
  *length = off;
  return k;
}

const QmEdge *qm_block_edges(const QmUnit *u, unsigned *n) {
  const QmBlockUnit *b = (const QmBlockUnit *)u;
  *n = b->edge_count;
  return b->edge;
}

const QmUnitOps qm_block_default_ops = {
  { qm_default_when, qm_default_end, qm_unit_place, NULL },
  qm_unit_piece_marker, qm_block_edges, qm_unit_find_edge_default, qm_unit_publish_upto_default, qm_unit_insert_default, qm_unit_resume_default
};

int qm_block_init(QmBlockUnit *b, const QmUnitOps *ops, const QmParticipant *device, uint64_t start, const QmBlockDef *def, int memsel,
                  QmEdge *edge_buf, unsigned edge_cap) {
  memset(b, 0, sizeof *b);
  qm_unit_init(&b->unit, ops, QM_UNIT_BLOCK, device->base.kind, start, 0);
  qm_unit_bind_device(&b->unit, device, QM_SHAPE_INSN, 0);
  uint64_t len;
  const unsigned ne = qm_block_compose_edges(b->unit.shape, def, memsel, edge_buf, edge_cap, &len, NULL);
  if (ne == QM_COMPOSE_FAIL) return 0;
  b->def = def; b->edge = edge_buf; b->edge_count = ne; b->edge_cap = edge_cap;
  b->unit.base.length = len;
  return 1;
}

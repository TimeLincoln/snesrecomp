/* core_events.c: see core_events.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include "core_events.h"

/* ---- the stub shape table: an empty table, so a stubbed device's halts have no invented length ---- */
static const void *stub_lookup(const void *t, uint32_t key, unsigned x) { (void)t; (void)key; (void)x; return NULL; }
const QmShapeTable core_halt_shape_stub = { "halt-stub", QM_SHAPE_HALT, 0, 0, NULL, stub_lookup, NULL, NULL, NULL };
static uint64_t s_unshaped;
uint64_t core_events_unshaped(void) { return s_unshaped; }

/* ---- halts ---- */
static uint64_t halt_length(const QmEvent *ev) {
  const CoreHaltEvent *h = (const CoreHaltEvent *)ev;   /* QmHaltEvent.ev is the first member and CoreHaltEvent.h the first */
  const QmShapeTable *t = ev->shape;
  if (t && t->lookup(t->table, h->shape_key, h->shape_extras) && t->length) return t->length(t->table, h->shape_key, h->shape_extras);
  s_unshaped++;
  return 0;
}
static void halt_apply(QmEvent *ev, QmSink *sink) {
  const uint64_t before = s_unshaped;
  const uint64_t len = qm_event_length(ev);
  QmEntry e = { ev->base.start, len, 0, ((const CoreHaltEvent *)ev)->h.what, 0, ev->base.kind, ev->base.producer,
                (uint16_t)(s_unshaped != before ? CORE_ENTRY_UNSHAPED : 0) };
  qm_sink_append(sink, &e);
}
const QmEventOps core_halt_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, halt_apply, halt_length };
void core_halt_init(CoreHaltEvent *e, QmKind kind, const QmParticipant *device, uint64_t due, uint32_t what, uint32_t shape_key, unsigned shape_extras) {
  *e = (CoreHaltEvent){ 0 };
  qm_event_init(&e->h.ev, &core_halt_ops, kind, device->base.kind, due, 0);
  e->h.ev.shape = qm_shape_of(device, QM_SHAPE_HALT) ? qm_shape_of(device, QM_SHAPE_HALT) : &core_halt_shape_stub;
  e->h.what = what; e->shape_key = shape_key; e->shape_extras = shape_extras;
}

void core_halt_lock_from_model(CoreHaltEvent *e, const ShapeModel *m) { if (m && shape_model_halt_locks(m, qm_kind(&e->h.ev.base))) e->h.ev.base.flags |= QM_F_LOCKS_START; }
void core_halt_in_cycle_from_model(CoreHaltEvent *e, const ShapeModel *m) {
  if (m && shape_model_halt_in_cycle(m, qm_kind(&e->h.ev.base))) e->h.ev.base.flags |= QM_F_IN_CYCLE;
  if (m && shape_model_halt_after_sample(m, qm_kind(&e->h.ev.base))) e->h.ev.base.flags |= QM_F_AFTER_SAMPLE;
}

/* ---- interrupts ---- */
static void irq_apply(QmEvent *ev, QmSink *sink) {
  (void)sink;   /* no cycles of its own: the entry sequence is a unit the participant publishes next */
  const CoreInterruptEvent *e = (const CoreInterruptEvent *)ev;
  if (e->take) e->take(e->ctx, &e->irq);
}
static uint64_t zero_length(const QmEvent *ev) { (void)ev; return 0; }
const QmEventOps core_irq_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, irq_apply, zero_length };
void core_irq_init(CoreInterruptEvent *e, QmKind kind, QmKind producer, uint64_t due, uint8_t line, uint8_t level,
                   void (*take)(void *, const QmInterruptEvent *), void *ctx) {
  *e = (CoreInterruptEvent){ 0 };
  qm_event_init(&e->irq.ev, &core_irq_ops, kind, producer, due, 0);
  e->irq.line = line; e->irq.level = level; e->take = take; e->ctx = ctx;
}

/* ---- announcements ---- */
static void announce_apply(QmEvent *ev, QmSink *sink) {
  (void)sink;
  const CoreAnnounceEvent *e = (const CoreAnnounceEvent *)ev;
  announce_publish(e->channel, e->a.device, e->a.what, e->a.value, ev->base.start);
}
const QmEventOps core_announce_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, announce_apply, zero_length };
void core_announce_init(CoreAnnounceEvent *e, QmKind producer, AnnounceChannel *ch, uint64_t due, uint8_t device, uint16_t what, uint32_t value) {
  *e = (CoreAnnounceEvent){ 0 };
  qm_event_init(&e->a.ev, &core_announce_ops, QM_EVENT_ANNOUNCE, producer, due, 0);
  e->a.device = device; e->a.what = what; e->a.value = value; e->channel = ch;
}

/* ---- waits ---- */
static void wait_apply(QmEvent *ev, QmSink *sink) {
  const CoreWaitEvent *e = (const CoreWaitEvent *)ev;
  QmEntry en = { ev->base.start, qm_event_length(ev), 0, e->w.head_pc, e->w.laps, ev->base.kind, ev->base.producer, 0 };
  qm_sink_append(sink, &en);
}
const QmEventOps core_wait_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, wait_apply, qm_event_length_field };
void core_wait_init(CoreWaitEvent *e, QmKind producer, uint64_t start, uint64_t length, uint32_t head_pc, uint32_t laps) {
  *e = (CoreWaitEvent){ 0 };
  qm_event_init(&e->w.ev, &core_wait_ops, QM_EVENT_WAIT, producer, start, length);
  e->w.head_pc = head_pc; e->w.laps = laps;
}
#else
typedef int core_events_disabled;
#endif

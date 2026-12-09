/* qm_event.h: events, the third branch of the queue-member hierarchy (Rule 11): halts (HDMA, refresh, DMA, future kinds), interrupts,
 * announcements, skipped waits. An event is what is inserted between the segments of a unit (Rule 9) or consumed at a cursor.
 * Adds to the base: its kind data; ops apply (the effect at its cycle) and length. The numbers of an event (cycles, line, what, value)
 * are data; what it does is an apply override. */
#ifndef SNES_QUEUE_QM_EVENT_H
#define SNES_QUEUE_QM_EVENT_H
#include "qm_base.h"

typedef struct QmEvent {
  QmBase base;       /* start = the event's cycle (its true master cycle); length = its length when it is plain data */
  uint64_t due;      /* the cycle the event was due at; base.start is where it landed (the first allowed edge at or after due, in a unit) */
  const QmShapeTable *shape;   /* its halt shape (QM_SHAPE_HALT) from the device it belongs to; NULL = none yet (TODO(inventory): refresh/HDMA shape tables) */
} QmEvent;

typedef struct QmEventOps {
  QmBaseOps base;
  /* The effect of the event at its cycle (base.start): appends its entries to the sink (and, in real members, runs the effect: the
   * HDMA work, the interrupt entry, the announcement). Default: qm_event_apply_marker, one marker entry. */
  void (*apply)(QmEvent *ev, QmSink *sink);
  /* Master clocks the event takes from whatever it cuts; the rest of the cut unit follows shifted by this. Default: base.length
   * (qm_event_length_field). An override answers a length that depends on state (TODO(inventory): refresh and HDMA lengths). */
  uint64_t (*length)(const QmEvent *ev);
} QmEventOps;

#define QM_AS_EVENT(m) QM_DOWNCAST(QmEvent, base, (m), QM_EVENT_FIRST, QM_EVENT_LAST)
static inline const QmEventOps *qm_event_ops(const QmEvent *ev) { return (const QmEventOps *)ev->base.ops; }
static inline void qm_event_apply(QmEvent *ev, QmSink *sink) { qm_event_ops(ev)->apply(ev, sink); }
static inline uint64_t qm_event_length(const QmEvent *ev) { return qm_event_ops(ev)->length(ev); }

void qm_event_apply_marker(QmEvent *ev, QmSink *sink);
uint64_t qm_event_length_field(const QmEvent *ev);
extern const QmEventOps qm_event_default_ops;
void qm_event_init(QmEvent *ev, const QmEventOps *ops, QmKind kind, QmKind producer, uint64_t start, uint64_t length);

/* Kind data (fields only). Each starts with the QmEvent; behavior comes from the ops table chosen at creation. */
typedef struct QmHaltEvent {          /* QM_EVENT_HALT_*: HDMA, refresh, DMA, future kinds */
  QmEvent ev;
  uint32_t what;                      /* kind-defined: HDMA channel mask, refresh slot, ... */
  /* TODO(inventory): what a halt records for the audit (the beam point it was due at, the dot) and which units it cannot cut. */
} QmHaltEvent;

typedef struct QmInterruptEvent {     /* QM_EVENT_IRQ, QM_EVENT_NMI */
  QmEvent ev;
  uint8_t line;                       /* which line (IRQ of which chip; NMI) */
  uint8_t level;                      /* level after the change */
  /* TODO(inventory): the latch derivation (IRQ/NMI latch inputs) and the entry-sequence length are per-silo; they belong in apply / length. */
} QmInterruptEvent;

typedef struct QmAnnounceEvent {      /* QM_EVENT_ANNOUNCE: the fields of announce.h's AnnounceEntry; ev.base.start is its time */
  QmEvent ev;
  uint32_t value;
  uint16_t what;                      /* ANN_* or a device-defined id */
  uint8_t device;                     /* ANN_DEV_* */
} QmAnnounceEvent;

typedef struct QmWaitEvent {          /* QM_EVENT_WAIT: skipped laps of a recognized wait loop (start = now, length = until - now) */
  QmEvent ev;
  uint32_t head_pc;                   /* the loop head */
  uint32_t laps;                      /* laps skipped */
  /* TODO(inventory): ChipWaitHook identity and the chip's hold value V (feat/gsu-irq-announce) once that branch is merged. */
} QmWaitEvent;
#endif

/* core_events.h: the concrete events of the new core as QmEvent subclasses (qm_event.h): halts, interrupts, announcements and waits.
 * Each embeds the existing kind-data struct first and sets its ops table at init; shared code (scheduler, segment driver) sees only
 * QmEvent. Numbers are data; the effect is the apply override.
 *
 * No timing constant lives here (spec I1). A halt's length is read from the halt shape of the device it belongs to
 * (QmParticipant.shapes[QM_SHAPE_HALT], looked up by the event's shape key: for the S-CPU a HaltRole, extras = the work of a DMA-taking halt).
 * A device without a generated halt table points at core_halt_shape_stub: an empty table, so a stubbed halt has length 0, is counted
 * (core_events_unshaped) and its log entry is marked unshaped; nothing is invented. The S-CPU is wired to its real tables (core_scpu_init):
 * core_events_unshaped() stays 0 in the core tests. */
#ifndef CORE_EVENTS_H
#define CORE_EVENTS_H
#include "core_log.h"
#include "qm_participant.h"
#include "../snes/shape_model.h"

enum { CORE_ENTRY_UNSHAPED = 0x8000 };   /* QmEntry.reserved bit of an entry whose shape table was the stub */

/* The stub halt/DMA shape table: no entries. Devices without generated tables point their shapes[QM_SHAPE_HALT]/[QM_SHAPE_DMA] here. */
extern const QmShapeTable core_halt_shape_stub;
uint64_t core_events_unshaped(void);        /* count of lengths asked of the stub */

/* ---- halts (HDMA, refresh, general DMA, future kinds) ---- */
typedef struct CoreHaltEvent {
  QmHaltEvent h;
  uint32_t shape_key, shape_extras;         /* the entry of the device's halt table this halt expands */
} CoreHaltEvent;
/* Flags the halt as locking the cycle start it lands at when the model's rule for its kind says so (SHP_LOCKS_START): data, no device test. */
void core_halt_lock_from_model(CoreHaltEvent *e, const ShapeModel *m);
void core_halt_in_cycle_from_model(CoreHaltEvent *e, const ShapeModel *m);
void core_halt_init(CoreHaltEvent *e, QmKind kind, const QmParticipant *device, uint64_t due, uint32_t what, uint32_t shape_key, unsigned shape_extras);
extern const QmEventOps core_halt_ops;

/* ---- interrupts: latched at the shape's end row by the segment driver; applying takes the line (the participant then runs the entry as a unit) ---- */
typedef struct CoreInterruptEvent {
  QmInterruptEvent irq;
  void (*take)(void *ctx, const QmInterruptEvent *irq);   /* the participant's side of taking it */
  void *ctx;
} CoreInterruptEvent;
void core_irq_init(CoreInterruptEvent *e, QmKind kind, QmKind producer, uint64_t due, uint8_t line, uint8_t level,
                   void (*take)(void *, const QmInterruptEvent *), void *ctx);
extern const QmEventOps core_irq_ops;

/* ---- announcements: publish `what/value` on a channel at the cycle the event lands (the addressee consumes it at its cursor) ---- */
typedef struct CoreAnnounceEvent { QmAnnounceEvent a; AnnounceChannel *channel; } CoreAnnounceEvent;
void core_announce_init(CoreAnnounceEvent *e, QmKind producer, AnnounceChannel *ch, uint64_t due, uint8_t device, uint16_t what, uint32_t value);
extern const QmEventOps core_announce_ops;

/* ---- waits: skipped laps as one repeat entry (start = now, length = until - now) ---- */
typedef struct CoreWaitEvent { QmWaitEvent w; } CoreWaitEvent;
void core_wait_init(CoreWaitEvent *e, QmKind producer, uint64_t start, uint64_t length, uint32_t head_pc, uint32_t laps);
extern const QmEventOps core_wait_ops;
#endif

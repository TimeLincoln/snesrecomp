/* core_sched.h: the scheduler of the new timing core (spec.md section 7.1; architecture.md Rule 6).
 *
 * Keeps the master timeline and ONE number, `next`: the min over every member's next event and the earliest pending event. Compiled
 * code and interpreters compare their clock against it once per instruction or block and do nothing else; anything that changes what
 * the next event is (an event scheduled, a chip state change, a mode switch) calls core_sched_recompute, or core_sched_pull to bring
 * `next` to now so the next compare fires.
 *
 * Members are registered by their QmBase (QmParticipant); each has its CoreLog (its one append point). The first member registered is
 * the leader: the master timeline's `now` is the leader's clock, derived from its account (core_log.h), never a separate counter.
 * The scheduler names no chip: it uses the participant ops (next_event) and the event ops only. */
#ifndef CORE_SCHED_H
#define CORE_SCHED_H
#include "core_log.h"
#include "core_link.h"
#include "qm_participant.h"
#include "qm_event.h"

#define CORE_MAX_PARTS 8
#define CORE_MAX_EVENTS 64
#define CORE_WHAT_ANY 0xFFFFu   /* the `what` of a participant's next_event meaning "any observable change" */

typedef struct CoreMember { QmParticipant *p; CoreLog *log; CoreLink *link; } CoreMember;   /* link: the chip's link to the leader (NULL: none) */

typedef struct CoreSched {
  CoreMember member[CORE_MAX_PARTS];
  unsigned nmember;
  QmEvent *pend[CORE_MAX_EVENTS];   /* pending events sorted by due time, equal due times in schedule order */
  unsigned npend;
  QmEvent *(*before)(void *ctx, const QmEvent *ev);   /* optional (the board): the pending event the model runs before ev at its edge (qm_unit.h QmEventSource.before) */
  void *before_ctx;
  uint64_t link_limit;              /* a service delivers a linked chip's entries for the S-CPU only up to here (the poll rule chip_irq_at_sync, set by the S-CPU step); UINT64_MAX: up to now */
  uint64_t next;                    /* THE next-event value: min(member next events, pend[0]->due); ANNOUNCE_NEVER when none */
  uint64_t services, services_idle; /* statistics (not state): core_sched_service calls, and those where no member was due and no event was pending by now */
} CoreSched;

void core_sched_init(CoreSched *s);
/* Register a participant with its log; the first is the leader. Returns 0 when full. */
int core_sched_add(CoreSched *s, QmParticipant *p, CoreLog *log);
/* The same for a chip with a link (core_link.h): its quiet horizon and the entries due for the S-CPU join the next-event value, and the
 * generic save walk saves the link with the member. */
int core_sched_add_linked(CoreSched *s, QmParticipant *p, CoreLog *log, CoreLink *link);
/* Schedule an event at its due time (ev->due; base.start is set to it: where it is wanted). Returns 0 when the queue is full. */
int core_sched_schedule(CoreSched *s, QmEvent *ev);
/* Recompute `next` from the members and the pending events; a member that cannot say (next_event returns 0) counts as "now". */
uint64_t core_sched_recompute(CoreSched *s);
static inline uint64_t core_sched_next(const CoreSched *s) { return s->next; }
static inline const uint64_t *core_sched_next_ptr(const CoreSched *s) { return &s->next; }   /* what compiled code compares against */
void core_sched_pull(CoreSched *s, uint64_t now);   /* next = min(next, now): the next compare fires */
/* Remove a pending event (its owner withdrew it: a register write changed what it predicted). 1 when it was pending. */
int core_sched_cancel(CoreSched *s, QmEvent *ev);
/* What the leader runs when its compare fires (its clock reached `next`): every other member without a link whose next_event is due by
 * now is caught up to now (a participant that plans events ahead, e.g. the PPU's line hook, schedules them there), then `next` is
 * recomputed. Linked chips are called through their link (core_link_catch_up), not here. */
void core_sched_service(CoreSched *s);
uint64_t core_sched_now(const CoreSched *s);        /* the leader's clock */

/* Mirror the participant header from its account: clock and base.length are written ONLY here, from the log's one record. */
void core_part_sync(QmParticipant *p, const CoreLog *log);

/* The pending events as the segment driver's source (qm_unit.h QmEventSource): peek the first with due < before, take removes it. */
QmEventSource core_sched_source(CoreSched *s);
QmEvent *core_sched_peek(CoreSched *s, uint64_t before);
void core_sched_take(CoreSched *s);
#endif

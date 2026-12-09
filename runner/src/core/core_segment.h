/* core_segment.h: the segment driver wired into the scheduler (spec.md section 4; architecture.md Rule 9).
 *
 * core_publish_unit publishes one unit (any kind: it uses only the QmUnit interface) on a member's log:
 *   1. the unit is the log's in-flight unit while its rest is held (the account's clock leads the frontier by exactly that rest);
 *   2. qm_publish_segmented takes the scheduler's pending events due inside the unit, in time order: find_edge from the unit's SHAPE,
 *      publish up to the edge, insert the event there (its `due` is kept, its start becomes the edge), resume the rest shifted;
 *   3. an event with no allowed edge before the unit's end stays pending: it carries to the next unit (the next call finds its
 *      first allowed edge there);
 *   4. events of a kind whose shape row is the unit's END (interrupts: seen by the start of the last cycle, taken at the instruction
 *      end) are applied at the boundary when their due time is early enough for that row (due <= end - row.back); later ones carry
 *      to the next unit's end;
 *   5. the participant header is mirrored from the account and `next` is recomputed.
 * Nothing is undone: only events already scheduled can split a unit (the lookahead cap, spec I4). */
#ifndef CORE_SEGMENT_H
#define CORE_SEGMENT_H
#include "core_sched.h"

/* The row of the unit's edge list at the unit's end (offset == body length) that allows `kind`; 1 and *back set, or 0 when none. */
int core_unit_end_row(const QmUnit *u, QmKind kind, uint32_t *back);
/* The same on an edge list (a unit not built yet: `length` its body length). */
int core_edges_end_row(const QmEdge *ed, unsigned n, uint64_t length, QmKind kind, uint32_t *back);
/* Is the interrupt event `ev` one that a unit with this end row and end `end` (its start + length + what is inserted) takes at its end:
 * due <= end - back (the row's sample point is the start of the last cycle plus the model's sample offset). The one predicate of publication
 * (core_publish_unit) and of the idleIRQ variant selection (the interrupt that is taken at an instruction's end is the one pending at its last cycle). */
int core_event_served_at_end(const QmEvent *ev, uint32_t back, uint64_t end);
/* The first pending interrupt event (IRQ, NMI or the NMI raised by enabling it; line high; an IRQ only when `irq_open`) that the end row of its kind of a unit ending at `end` serves; NULL when none.
 * back[] / has_row[]: the end row per kind, indexed IRQ 0, NMI 1, NMI_ENABLE 2. */
const QmEvent *core_sched_interrupt_at_end(const CoreSched *s, QmKind *kind_out, const uint32_t back[3], const int has_row[3], uint64_t end, int irq_open);
/* Publish `u` (its cursor must be at or after the member log's end: its start, or where a prefix published before left it) and return the clock after it (the unit end, shifted by what was inserted). */
uint64_t core_publish_unit(CoreSched *s, CoreMember *m, QmUnit *u);
/* The same, with a choice that needs the halts placed first (the idleIRQ variant: the interrupt is sampled at the last cycle's START, which halts landing
 * before it move, and a locking halt landing at it cancels the sample). Every pending halt with an edge at or before body offset `last_start` (the start of
 * the unit's last cycle) is placed first; then `choose` runs once, with the unit published up to there (qm_unit_end(u) is the end shifted by what was
 * inserted, the locks are noted, u->base.start + u->inserted + last_start is the last cycle's start as it landed) and the interrupt events not yet taken
 * (the scheduler's pending ones and the `nheld` held aside); it may re-form the unit's tail (the last cycle and its edges only). The rest is published as ever. */
typedef struct CoreChoice {
  uint64_t last_start;
  void (*choose)(void *ctx, QmUnit *u, QmEvent *const *held, unsigned nheld);
  void *ctx;
} CoreChoice;
uint64_t core_publish_unit_choosing(CoreSched *s, CoreMember *m, QmUnit *u, const CoreChoice *ch);
#endif

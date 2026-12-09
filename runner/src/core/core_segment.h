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
/* Publish `u` (its start must be at or after the member log's end) and return the clock after it (the unit end, shifted by what was inserted). */
uint64_t core_publish_unit(CoreSched *s, CoreMember *m, QmUnit *u);
#endif

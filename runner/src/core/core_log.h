/* core_log.h: the new timing core's shared log, its cursors and the one time account (spec.md I2, I5, section 7.2).
 *
 * One CoreLog per producer: one append point, entries in start order, append-only. Consumers read lazily through CoreCursors and
 * never past the frontier. The ONE TIME ACCOUNT of a producer is the CoreAccount inside its log:
 *
 *     end       the append position: the log end, which IS the published frontier
 *     inflight  the unit being published in segments (its held rest has not been appended yet), or NULL
 *
 * Everything else is derived from those two fields and nothing else is stored:
 *     frontier = end                                   (consumers may read entries ending at or before it)
 *     clock    = inflight ? max(end, unit end) : end   (where the producer is; the held rest is the unit's own record, not a lead counter)
 * There is no setter for the clock or the frontier. Time moves only by appending an entry (core_log_append), and the participant
 * header's `clock` / `base.length` mirror fields are written only by core_part_sync (core_sched.h) from the account. A producer that
 * "skips" time (a wait) appends a wait entry; a stall (refresh, DMA, halt) is an entry. That is how the d9e8d38a pattern (clock,
 * lead, skip counter and DMA charge as separate accounts of one refresh) is designed out.
 *
 * Convention of the entries (QmEntry, qm_base.h) for a bus-publishing producer: start/length master clocks; arg = the 24-bit bus
 * address; reserved = CORE_ACC_*; pos = the resume point at the piece start; kind/producer as emitted by the member. */
#ifndef CORE_LOG_H
#define CORE_LOG_H
#include <stddef.h>
#include <stdint.h>
#include "qm_base.h"
#include "qm_unit.h"

enum { CORE_ACC_NONE = 0, CORE_ACC_READ, CORE_ACC_WRITE, CORE_ACC_IDLE };

typedef struct CoreAccount {
  uint64_t end;                 /* log end == published frontier */
  const QmUnit *inflight;       /* unit published in segments, rest held; NULL when none */
} CoreAccount;

#define CORE_MAX_CURSORS 8
struct CoreCursor;
typedef struct CoreLog {
  CoreAccount acct;
  QmEntry *e;                   /* entries [first_seq, first_seq + count) */
  size_t cap, count;
  uint64_t first_seq;           /* sequence number of e[0]; trim drops from the front */
  uint64_t violations;          /* ordering violations seen (the append was refused) */
  struct CoreCursor *cursor[CORE_MAX_CURSORS];
  unsigned ncursor;
} CoreLog;

typedef struct CoreCursor {
  const CoreLog *log;
  uint64_t seq;                 /* next entry to read */
} CoreCursor;

/* Check builds: an out-of-order append (start before the log end) calls the fail handler and is refused. Default on without NDEBUG. */
#ifndef CORE_CHECK
#ifdef NDEBUG
#define CORE_CHECK 0
#else
#define CORE_CHECK 1
#endif
#endif
typedef void (*CoreFailFn)(const char *message);
void core_set_fail_handler(CoreFailFn fn);   /* NULL restores the default (print and abort) */
void core_fail(const char *message);
typedef void (*CoreInfoFn)(const char *message);
void core_set_info_handler(CoreInfoFn fn);   /* NULL restores the default (one "[core] ..." line on stderr) */
void core_info(const char *message);         /* the run log: startup facts, not errors */

void core_log_init(CoreLog *l, uint64_t start);
void core_log_free(CoreLog *l);
/* The one append point. Entries must start at or after the log end (a gap is idle time); returns 1, or 0 when refused (check builds). */
int core_log_append(CoreLog *l, const QmEntry *e);
/* A cut landed at `t` (spec.md section 4): pop the entries that start at or after t, newest first. They must be unconsumed (a cursor past one
 * calls the fail handler and nothing is popped). The end becomes max(end of what remains, t), never later than before. Returns the number popped. */
size_t core_log_pop_from(CoreLog *l, uint64_t t);
/* Restart a log at `end`: no entries, no unit in flight, cursors positioned at the (empty) log. */
void core_log_restart(CoreLog *l, uint64_t end);
QmSink core_log_sink(CoreLog *l);                 /* a QmSink appending to this log */

static inline uint64_t core_acct_frontier(const CoreAccount *a) { return a->end; }
static inline uint64_t core_acct_clock(const CoreAccount *a) {
  if (!a->inflight) return a->end;
  const uint64_t u = qm_unit_end(a->inflight);
  return u > a->end ? u : a->end;
}
void core_log_set_inflight(CoreLog *l, const QmUnit *u);   /* the unit whose rest is held; NULL when published whole */
static inline uint64_t core_log_clock(const CoreLog *l) { return core_acct_clock(&l->acct); }
static inline uint64_t core_log_frontier(const CoreLog *l) { return l->acct.end; }
static inline uint64_t core_log_count(const CoreLog *l) { return l->first_seq + l->count; }   /* total appended */

/* Cursors: lazy pull. next() returns 1 and fills *out with the next unread entry when it ends at or before the frontier. */
void core_cursor_attach(CoreCursor *c, CoreLog *l);   /* starts at the oldest retained entry */
void core_cursor_detach(CoreCursor *c);
int core_cursor_peek(const CoreCursor *c, QmEntry *out);
int core_cursor_next(CoreCursor *c, QmEntry *out);
/* The time up to which the cursor has consumed (the end of the last entry read; the log start if none). */
uint64_t core_cursor_time(const CoreCursor *c);
/* Drop entries every attached cursor has consumed; returns the number dropped. */
size_t core_log_trim(CoreLog *l);
#endif

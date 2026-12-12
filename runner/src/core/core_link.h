/* core_link.h: the generic link between the S-CPU and one chip (spec.md 7.4a; designs/architecture.md "Links handoff").
 *
 * One structure for every chip, the SA-1 included. A link is two input queues, one per direction (and a third stream for the acks of calls, below), each a QmBase-derived member
 * (CoreLinkQueue; kind QM_EVENT_ANNOUNCE: its entries are announcements, spec 3.4) over its own CoreLog, so every rule of the log holds:
 * one append point, entries in start order (an out-of-order post is a bug, refused), published entries never changed, the addressee
 * reads through its own cursor and never past the frontier.
 *
 *   CORE_LINK_TO_CHIP   S-CPU -> chip: register and shared-memory writes, bus use, interrupts to the chip. The chip consumes them when
 *                       its clock reaches the entry (core_link_consume in its catch-up).
 *   CORE_LINK_TO_CPU    chip -> S-CPU: interrupt raises, status and port changes, shared-memory writes, and the ack of a call. The
 *                       S-CPU consumes them at its compare points (core_link_due feeds the scheduler's next-event value).
 *
 * The acks of calls are a stream of their own (CORE_LINK_ACKS, same rules): an ack is addressed to the caller of one call, and taking it
 * must not deliver the entries the callee published ahead of the caller's clock (a chip may run past the S-CPU's clock to its next change).
 *
 * Routing is by what an entry acts on: a (class, id) pair, class LINE (a level), PORT (a byte or word the other side reads) or
 * RESOURCE (an addressed store; `aux` is the address or offset). The pair maps through the chip's DECLARATION TABLE (CoreLinkDecl rows,
 * the whole of what a chip wrapper writes for its link) to the direction, the flags and the optional effect the addressee applies when
 * its cursor reaches the entry. Nothing here names a chip or tests a device (I7), and no number here is a time (I1).
 *
 * Calls: the S-CPU calls a chip only when it could have changed something. The chip's quiet horizon (the new horizon of its last ack,
 * lowered to the time of the first unconsumed entry it watches, CORE_LINK_WAKES) says when; core_link_catch_up skips the call when the
 * target is before it. A call ends in an ack entry (where the callee ended, diverted or not, one output word, the new horizon); a callee
 * that publishes none is a bug. The scheduler takes the link's horizon in its next-event value (core_sched_add_linked) when the chip can raise
 * something the S-CPU sees without an access (a RAISES row); otherwise the link adds nothing there.
 *
 * A cut that lands pops the unconsumed entries it leaves behind (core_link_cut); the horizon is derived from what remains, so there is
 * nothing to restore. Save and load go through the scheduler's generic walk (core_link_saveload: the unconsumed entries and the
 * route values travel with the state; consumed entries do not). */
#ifndef CORE_LINK_H
#define CORE_LINK_H
#include "core_log.h"
#include "qm_participant.h"
#include "saveload.h"

enum { CORE_LINK_TO_CHIP = 0, CORE_LINK_TO_CPU = 1, CORE_LINK_DIRS = 2, CORE_LINK_ACKS = 2, CORE_LINK_QUEUES = 3 };   /* ACKS: the third stream, see below */
enum { CORE_LINK_LINE = 1, CORE_LINK_PORT = 2, CORE_LINK_RESOURCE = 3, CORE_LINK_ACK = 15 };
/* Row flags. LEVEL: a repeat of the route's level (the latest unconsumed value, else the consumed one) is not an entry.
 * WAKES (TO_CHIP rows): the chip must be run by the entry's time: it lowers the horizon to it.
 * RAISES (TO_CPU rows): the S-CPU sees the route without accessing the chip (an interrupt line). Only a link with such a row takes part in the
 * scheduler's next-event value (spec 3.2: the S-CPU leads; a chip it sees only through its own accesses is caught up by those accesses,
 * core_link_catch_up, and its quiet horizon bounds only how far the chip may run on its own catch-up). */
enum { CORE_LINK_LEVEL = 1, CORE_LINK_WAKES = 2, CORE_LINK_RAISES = 4 };
enum { CORE_LINK_REFUSED = -1, CORE_LINK_SAME = 0, CORE_LINK_POSTED = 1 };   /* core_link_post */
enum { CORE_LINK_SKIPPED = 0, CORE_LINK_CALLED = 1 };                        /* core_link_catch_up */
#define CORE_LINK_MAX_ROUTES 32

/* An entry as the addressee sees it. */
typedef struct CoreLinkEntry {
  uint64_t time;     /* where it takes effect: the producer's own clock at the change */
  uint64_t aux;      /* RESOURCE: the address or offset; otherwise 0 */
  uint32_t value;    /* the level, the byte or word, the data */
  uint16_t id;
  uint8_t cls, dir;
  uint16_t route;    /* index of its declaration row */
} CoreLinkEntry;

typedef void (*CoreLinkApply)(void *ctx, const CoreLinkEntry *e);
/* A declaration row. `dir` says who consumes (and so who produces: the other side); (cls, id) is unique in a table. `apply` is the effect
 * at the addressee when its cursor reaches the entry (NULL: the route's latched value, core_link_value, is the whole effect). */
typedef struct CoreLinkDecl {
  uint8_t dir, cls;
  uint16_t id, flags;
  const char *name;
  CoreLinkApply apply;
} CoreLinkDecl;

typedef struct CoreLinkAck {
  uint64_t end;        /* where the callee ended (its frontier after the call) */
  uint64_t horizon;    /* its new quiet horizon: 0 unknown (run it again), ANNOUNCE_NEVER none */
  uint32_t output;     /* one output word of the call */
  uint8_t diverted;    /* 1: it stopped short of the target for a reason of its own */
  uint8_t valid;
} CoreLinkAck;

typedef struct CoreLinkQueue {
  QmBase base;               /* QM_EVENT_ANNOUNCE; start 0, length = the frontier (written only by the link, from the log) */
  CoreLog log;               /* the one append point */
  CoreCursor cur;            /* the addressee's cursor */
  uint64_t wake_at;          /* TO_CHIP: the time of the first unconsumed WAKES entry, ANNOUNCE_NEVER none (derived from the log) */
  uint64_t consumed_next;    /* the start of the last consumed entry + 1, 0 none: a cut below it is a bug */
} CoreLinkQueue;

typedef struct CoreLink {
  CoreLinkQueue q[CORE_LINK_QUEUES];
  const CoreLinkDecl *decl; unsigned ndecl;
  void *ctx[CORE_LINK_DIRS];          /* the `ctx` of an apply: [TO_CHIP] the chip's side, [TO_CPU] the S-CPU's side */
  QmKind chip_kind;
  uint8_t raises;                     /* the table has a TO_CPU row flagged RAISES */
  uint32_t latched[CORE_LINK_MAX_ROUTES];   /* per route: the value of the last entry consumed */
  uint64_t horizon;                   /* the chip's horizon as of its last ack: 0 unknown, ANNOUNCE_NEVER none */
  CoreLinkAck ack;                    /* the latest ack consumed and not yet taken (a newer one supersedes it) */
  uint64_t calls, skipped;            /* statistics: calls made, calls skipped by the horizon */
  void (*tap)(void *ctx, unsigned queue, const QmEntry *e);   /* optional: every entry appended (audit, traces, tests); not state */
  void *tap_ctx;
} CoreLink;

/* Declare the link: `rows` (static storage) is the chip's table. Returns 0 on a bad table (too many rows, a duplicate route). */
int core_link_init(CoreLink *l, QmKind chip_kind, const CoreLinkDecl *rows, unsigned n, void *chip_ctx, void *cpu_ctx);
void core_link_free(CoreLink *l);

/* Producer side. Append an entry for the route (cls, id) at `time` (the producer's clock; start order per queue). The direction comes from
 * the table. REFUSED: undeclared route or out of order (the fail handler is called); SAME: a LEVEL route's level did not change, nothing appended. */
int core_link_post(CoreLink *l, uint16_t cls, uint16_t id, uint32_t value, uint64_t aux, uint64_t time);
/* The chip ends a call: its ack (where it ended, diverted or not, an output word, its new horizon) as an entry of the ack stream at `end`. */
int core_link_ack(CoreLink *l, uint64_t end, int diverted, uint32_t output, uint64_t horizon);

/* Consumer side. Deliver, in order, the entries of `dir` that start at or before `upto` (consume) / before `t` (consume_before): the route's
 * latched value is set and its apply, if any, is called. Returns the entries delivered . */
unsigned core_link_consume(CoreLink *l, unsigned dir, uint64_t upto);
unsigned core_link_consume_before(CoreLink *l, unsigned dir, uint64_t t);
/* the S-CPU's poll of a chip's line (every chip with a line to the S-CPU): the first TO_CPU entry not yet consumed is a raise made by `limit`: 1 and its time, else 0 */
int core_link_raised_by(CoreLink *l, uint64_t limit, uint64_t *due);
uint64_t core_link_due(const CoreLink *l, unsigned dir);                    /* start of the first unconsumed entry, ANNOUNCE_NEVER none */
uint64_t core_link_due_route(const CoreLink *l, uint16_t cls, uint16_t id); /* the same for one route */
uint32_t core_link_value(const CoreLink *l, uint16_t cls, uint16_t id);     /* the value of the last entry consumed on the route (0 before any) */
/* Take the ack of the call just made (the latest wins; older ones are superseded). 0 when the callee published none. Delivers no other entry. */
int core_link_take_ack(CoreLink *l, CoreLinkAck *out);

/* Quiet horizon: the time before which the chip cannot change anything the S-CPU observes unless written to; 0 unknown. */
uint64_t core_link_horizon(const CoreLink *l);
/* What the scheduler adds to its next-event value for this chip: min(horizon, the first entry due for the S-CPU); 0 when the chip must be run.
 * ANNOUNCE_NEVER for a link that declares no RAISES row: nothing the chip does reaches the S-CPU before the S-CPU's next access to it. */
uint64_t core_link_next_event(const CoreLink *l, uint16_t what, uint64_t now);
int core_link_call_needed(const CoreLink *l, uint64_t target);   /* the horizon is not after the target (or unknown) */
/* The S-CPU's call: skipped (SKIPPED, `out` says the chip is where the target is, quiet) or made through the chip's catch_up (CALLED, `out` is its ack). */
int core_link_catch_up(CoreLink *l, QmParticipant *chip, uint64_t target, CoreLinkAck *out);

/* A cut lands at `t` (spec section 4): pop the unconsumed entries that start at or after it, in both queues. Returns the entries popped.
 * A consumed entry at or after t is a bug (the fail handler is called and nothing is popped). */
unsigned core_link_cut(CoreLink *l, uint64_t t);

/* Part of the scheduler's generic save walk (core_save.c): unconsumed entries, route values, horizon, the untaken ack. The same function loads. */
int core_link_saveload(CoreLink *l, SaveLoadInfo *sli);
#endif

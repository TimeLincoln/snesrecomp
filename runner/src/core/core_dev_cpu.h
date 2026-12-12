/* core_dev_cpu.h: the device-CPU component shared by every participant that runs an instruction set on a recording bus (designs/device-cpu-unify.md
 * section 4; the S-CPU and the SA-1 use it). It holds the device-neutral pieces:
 *   - CoreDevRec: the recording bus an interpreter runs on (every access and internal cycle appended to a cycle list, an optional per-access hook, the
 *     leaf's accessors behind it), with the cut mode (the bus jumps out of the instruction at a cycle: nothing runs past it) and the replay mode (the
 *     accesses already made are fed back, not made again) of a catch-up that lands inside an instruction;
 *   - CoreDevUnit: the unit a step publishes (cycle list with lengths, edge rows) with its piece/edges ops;
 *   - decode-ahead validation (CoreDevPred: the predicted cycle list against the recording);
 *   - the step rows of a device that is cut only at instruction starts (core_dev_unit_build_steps);
 *   - the catch-up loop (core_dev_cpu_run_to) over a device's own feed/step/trim operations.
 * A device supplies the leaf behind the accessors, its decode and cost functions, and the hook; nothing here knows an instruction set or a timing. */
#ifndef CORE_DEV_CPU_H
#define CORE_DEV_CPU_H
#include <setjmp.h>
#include <stdint.h>
#include <string.h>
#include "core_bus.h"
#include "core_log.h"
#include "core_segment.h"

#define CORE_DEV_MAX_CYCLES 24      /* cycles of one instruction unit */
#define CORE_DEV_MAX_EDGES 64
#define CORE_DEV_REC_MAX (CORE_DEV_MAX_CYCLES + 8)

/* ---- the recording bus ---- */
typedef struct CoreDevRec {
  struct { uint8_t type, fast; uint32_t addr; } cyc[CORE_DEV_REC_MAX];   /* CORE_ACC_*, MEMSEL as the access starts (0 without `fast`), address */
  unsigned n;                                  /* cycles recorded (not counted past the list's end) */
  const int *fast;                             /* the device's fast-bank flag, read as each cycle is recorded; NULL: 0 */
  const CoreBus *io;                           /* the leaf's accessors, read live (the owner may rebind the contents) */
  void *owner;                                 /* handed to the hook */
  void (*hook)(void *owner, unsigned k, uint8_t type);   /* after cycle k is recorded, before its access is made; NULL: none */
  uint8_t hook_idle;                           /* the hook also runs for internal cycles */
  /* cut / replay (core_dev_rec_run_cut): `mode` is 0 for the plain bus, so a plain access pays one test */
  uint8_t mode;                                /* CORE_DEV_REC_CUT | CORE_DEV_REC_REPLAY */
  unsigned cut;                                /* CUT: the bus jumps out when cycle `cut` is about to be recorded: neither recorded nor made */
  unsigned replay;                             /* REPLAY: cycles 0..replay-1 are recorded again but not made: a read returns val[i], a write and the hook are skipped */
  uint8_t val[CORE_DEV_REC_MAX];               /* the value each read returned (set in the cut and replay modes) */
  jmp_buf jb;                                  /* where a cut jumps to */
} CoreDevRec;
enum { CORE_DEV_REC_CUT = 1, CORE_DEV_REC_REPLAY = 2 };
/* the accesses in the cut / replay modes (the plain ones are the inline functions below) */
uint8_t core_dev_rec_read_modal(CoreDevRec *r, uint32_t a);
void core_dev_rec_write_modal(CoreDevRec *r, uint32_t a, uint8_t v);
void core_dev_rec_idle_modal(CoreDevRec *r);
/* Calls run(arg), the interpreter's opcode on this bus, with the mode set by the caller. 1: the bus jumped out at the cut (the opcode did not finish: the caller restores
 * the registers it saved); 0: the opcode finished. Clears the mode. */
int core_dev_rec_run_cut(CoreDevRec *r, void (*run)(void *), void *arg);
static inline void core_dev_rec_add(CoreDevRec *r, uint8_t type, uint32_t addr) {
  if (r->n < CORE_DEV_REC_MAX) { r->cyc[r->n].type = type; r->cyc[r->n].fast = (uint8_t)(r->fast && *r->fast != 0); r->cyc[r->n].addr = addr; r->n++; }
}
/* The interpreter's read/write/idle callbacks (mem = the CoreDevRec). */
static inline uint8_t core_dev_rec_read(void *mem, uint32_t a) {
  CoreDevRec *r = mem;
  a &= 0xffffffu;
  if (__builtin_expect(r->mode, 0)) return core_dev_rec_read_modal(r, a);
  core_dev_rec_add(r, CORE_ACC_READ, a);
  if (r->hook) r->hook(r->owner, r->n - 1u, CORE_ACC_READ);
  return r->io->read(r->io->ctx, a);
}
static inline void core_dev_rec_write(void *mem, uint32_t a, uint8_t v) {
  CoreDevRec *r = mem;
  a &= 0xffffffu;
  if (__builtin_expect(r->mode, 0)) { core_dev_rec_write_modal(r, a, v); return; }
  core_dev_rec_add(r, CORE_ACC_WRITE, a);
  if (r->hook) r->hook(r->owner, r->n - 1u, CORE_ACC_WRITE);
  r->io->write(r->io->ctx, a, v);
}
static inline void core_dev_rec_idle(void *mem) {
  CoreDevRec *r = mem;
  if (__builtin_expect(r->mode, 0)) { core_dev_rec_idle_modal(r); return; }
  if (r->hook_idle && r->hook) r->hook(r->owner, r->n, CORE_ACC_IDLE);
  core_dev_rec_add(r, CORE_ACC_IDLE, 0);
}

/* ---- decode-ahead: the cycle list known before the opcode runs ---- */
typedef struct CoreDevPred { uint8_t type, fetch, vector; uint32_t addr; } CoreDevPred;
/* 1: the recording has the predicted cycle count, types, and addresses (an internal cycle's address is not compared) */
int core_dev_rec_matches(const CoreDevRec *r, const CoreDevPred *pred, unsigned npred);
/* the first cycle where the recording and the prediction differ */
unsigned core_dev_rec_first_diff(const CoreDevRec *r, const CoreDevPred *pred, unsigned npred);

/* ---- the unit ---- */
typedef struct CoreDevUnit {
  QmInsnUnit insn;                           /* the unit base */
  struct { uint8_t type; uint32_t addr; uint32_t len; uint8_t fast; } cyc[CORE_DEV_MAX_CYCLES];   /* the unit's body cycles: access, address, clocks, MEMSEL as it started */
  uint32_t ncyc;
  uint32_t first;                            /* the index in the instruction of the unit's first cycle (a unit that resumes a cut instruction starts after the cycles already published) */
  QmEdge edge[CORE_DEV_MAX_EDGES];                /* the exact edges of this execution */
  unsigned nedge;
  void *owner;                               /* the participant whose step it is */
} CoreDevUnit;
/* Starts a unit's build: every field is cleared except the two large arrays (cyc, edge), which every reader indexes below ncyc / nedge only, and which the
 * builder writes below those counts before it sets them. CORE_DEV_UNIT_POISON (test builds): the arrays are filled with 0xA5 instead of left stale, so a read
 * beyond the counts changes the output. */
static inline void core_dev_unit_clear(CoreDevUnit *u) {
  memset(&u->insn, 0, sizeof u->insn);
  u->ncyc = 0; u->first = 0; u->nedge = 0; u->owner = NULL;
#ifdef CORE_DEV_UNIT_POISON
  memset(u->cyc, 0xA5, sizeof u->cyc); memset(u->edge, 0xA5, sizeof u->edge);
#endif
}
/* piece and edges over the cycle list, onto the shared defaults; the caller adds the ops it overrides (the S-CPU's insert) */
void core_dev_unit_ops_init(QmUnitOps *ops);
/* The step rows of a device cut only at its instruction starts: row 0 takes `first_mask` (an instruction start; MEMBER_END), later cycle starts take
 * `later_mask`. Fills the cycles from `pred` and `plen`, the rows, and initializes the unit's base for `part`; returns nothing, the caller publishes. */
typedef struct CoreDevStepRows { uint64_t first_mask, later_mask; uint32_t first_flags, later_flags; } CoreDevStepRows;
void core_dev_unit_build_steps(CoreDevUnit *u, const QmUnitOps *ops, QmKind kind, QmKind producer, uint64_t start, QmParticipant *part, QmShapeClass cls, uint32_t key,
                          unsigned extras, const CoreDevPred *pred, const uint32_t *plen, unsigned n, const CoreDevStepRows *rows);

/* ---- the catch-up loop ---- */
typedef struct CoreDevCpuOps {
  const char *full_msg;                                  /* core_fail text when the cost buffer is full and no step fits */
  int (*feed_until)(void *dev, uint64_t target);         /* take the other devices' cycles up to target into the cost buffer; 1: the buffer filled before target */
  uint64_t (*frontier)(void *dev);                       /* the leader's published frontier: the device runs no further */
  uint64_t (*clock)(void *dev);                          /* the device's own time */
  int (*step)(void *dev, uint64_t limit);                /* 1 made a step, 0 nothing fits before limit */
  int (*last_start)(void *dev, uint64_t *start);         /* start of the last buffered cost cycle; 0: none held */
  unsigned (*held)(void *dev);                           /* buffered cost cycles */
  void (*trim)(void *dev);                               /* drop the buffered cycles no later step reads */
} CoreDevCpuOps;
/* Publish the front unit of a device wrapper's pending units, up to `upto` (a master clock), on the wrapper's local scheduler (core_publish_unit); 1 when it is fully in the log. The log's clock may lead the unit
 * (the device's clock was behind the log: a hold, a reset, a load, a catch-up that went past the unit's start): the part of the unit before it is skipped (the unit's cursor moves there); where the unit starts
 * after the log's end the time between is the span's (a gap entry of `producer`). A unit that ends past `upto` is cut there: the target becomes an edge of the unit (the announcement row) and the prefix is
 * published, the rest waits as the unit's unpublished part for the next call. */
int core_dev_publish_front(CoreSched *s, CoreMember *m, CoreDevUnit *u, CoreLog *log, QmKind producer, uint64_t upto);
/* run whole steps up to `target`, never past the leader's frontier (spec 4.6) */
void core_dev_cpu_run_to(void *dev, const CoreDevCpuOps *ops, uint64_t target);
#endif

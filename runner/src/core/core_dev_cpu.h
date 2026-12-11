/* core_dev_cpu.h: the device-CPU component shared by every participant that runs an instruction set on a recording bus (designs/device-cpu-unify.md
 * section 4; the S-CPU and the SA-1 use it). It holds the device-neutral pieces:
 *   - CoreDevRec: the recording bus an interpreter runs on (every access and internal cycle appended to a cycle list, an optional per-access hook, the
 *     leaf's accessors behind it);
 *   - CoreDevUnit: the unit a step publishes (cycle list with lengths, edge rows) with its piece/edges ops;
 *   - decode-ahead validation (CoreDevPred: the predicted cycle list against the recording);
 *   - the step rows of a device that is cut only at instruction starts (core_dev_unit_build_steps);
 *   - the catch-up loop (core_dev_cpu_run_to) over a device's own feed/step/trim operations.
 * A device supplies the leaf behind the accessors, its decode and cost functions, and the hook; nothing here knows an instruction set or a timing. */
#ifndef CORE_DEV_CPU_H
#define CORE_DEV_CPU_H
#include <stdint.h>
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
} CoreDevRec;
static inline void core_dev_rec_add(CoreDevRec *r, uint8_t type, uint32_t addr) {
  if (r->n < CORE_DEV_REC_MAX) { r->cyc[r->n].type = type; r->cyc[r->n].fast = (uint8_t)(r->fast && *r->fast != 0); r->cyc[r->n].addr = addr; r->n++; }
}
/* The interpreter's read/write/idle callbacks (mem = the CoreDevRec). */
static inline uint8_t core_dev_rec_read(void *mem, uint32_t a) {
  CoreDevRec *r = mem;
  a &= 0xffffffu;
  core_dev_rec_add(r, CORE_ACC_READ, a);
  if (r->hook) r->hook(r->owner, r->n - 1u, CORE_ACC_READ);
  return r->io->read(r->io->ctx, a);
}
static inline void core_dev_rec_write(void *mem, uint32_t a, uint8_t v) {
  CoreDevRec *r = mem;
  a &= 0xffffffu;
  core_dev_rec_add(r, CORE_ACC_WRITE, a);
  if (r->hook) r->hook(r->owner, r->n - 1u, CORE_ACC_WRITE);
  r->io->write(r->io->ctx, a, v);
}
static inline void core_dev_rec_idle(void *mem) {
  CoreDevRec *r = mem;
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
  QmEdge edge[CORE_DEV_MAX_EDGES];                /* the exact edges of this execution */
  unsigned nedge;
  void *owner;                               /* the participant whose step it is */
} CoreDevUnit;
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
/* run whole steps up to `target`, never past the leader's frontier (spec 4.6) */
void core_dev_cpu_run_to(void *dev, const CoreDevCpuOps *ops, uint64_t target);
#endif

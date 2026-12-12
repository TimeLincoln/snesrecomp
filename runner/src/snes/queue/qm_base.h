/* qm_base.h: the base queue member (designs/architecture.md, Rule 11: "any member of the queue should be inheriting from the same
 * class to maintain some uniformity of interface").
 *
 * Every member of the central queue (a chip, a unit of publication, an event) starts with a QmBase: kind tag, position on the master
 * timeline (start, length, in master clocks), producer, and a const ops pointer chosen at creation. The queue, scheduler, audit,
 * traces and save states see only the base; each layer sees only its branch:
 *
 *   QmBase                       qm_base.h          when/end, place, describe
 *     QmParticipant   (Rule 10)  qm_participant.h   chips, the S-CPU included
 *     QmUnit          (Rule 9)   qm_unit.h          instruction, merged block, DMA (and its variants)
 *     QmEvent                    qm_event.h         halts, interrupts, announcements, waits
 *
 * C form: the base struct is the FIRST member of the branch struct, the branch struct the first member of the subclass struct, so a
 * pointer converts by cast and the downcast macros are container_of with a kind check. Operation tables inherit the same way: a
 * branch's table (QmUnitOps) starts with the QmBaseOps. A subclass overrides an operation by copying the parent table and replacing
 * one pointer; shared code never tests the device kind (Rule 11, Overrides): a difference in numbers is data, in behavior an override.
 *
 * Hot paths (Rule 6): nothing here is called per instruction or per access. The ops pointer is set when the member is created.
 * The field accessors below are static inline (zero cost). Where a measured call cost shows (icount2), a caller may replace an ops
 * call by `switch (qm_kind(m))` with identical semantics; the kind enum is laid out so a branch test is one range compare
 * (qm_is_participant / qm_is_unit / qm_is_event). Not done anywhere yet: nothing is measured. */
#ifndef SNES_QUEUE_QM_BASE_H
#define SNES_QUEUE_QM_BASE_H
#include <stddef.h>
#include <stdint.h>

/* Kind tag. One enum, three branch ranges (a range compare identifies the branch). Add a kind inside its branch's range; a new
 * member kind adds its data struct and its ops table, nothing else. */
typedef enum QmKind {
  QM_KIND_NONE = 0,

  /* participants (Rule 10): one per chip; the S-CPU is a chip like the others */
  QM_PART_FIRST = 0x10,
  QM_PART_SCPU = QM_PART_FIRST,
  QM_PART_SA1,
  QM_PART_SUPERFX,
  QM_PART_CX4,
  QM_PART_DSP1,
  QM_PART_SDD1,
  QM_PART_APU,                 /* SPC700 + DSP */
  QM_PART_PPU,                 /* the PPU on the master timeline, no link (user 2026-12-09, spec 3.2); appended, earlier values keep theirs */
  QM_PART_MSU1,                /* the MSU-1's audio clock (device-CPU step 4); appended, earlier values keep theirs */
  QM_PART_LAST = 0x3F,

  /* units of publication (Rule 9) */
  QM_UNIT_FIRST = 0x40,
  QM_UNIT_INSN = QM_UNIT_FIRST,   /* one instruction (pattern + compiled replay position) */
  QM_UNIT_BLOCK,                  /* a merged block (edge table + member index) */
  QM_UNIT_DMA,                    /* the base DMA unit; the variants below are its subclasses (qm_is_dma) */
  QM_UNIT_DMA_FIRST = QM_UNIT_DMA,
  QM_UNIT_DMA_GENERAL,            /* S-CPU general DMA */
  QM_UNIT_DMA_HDMA,               /* S-CPU HDMA */
  QM_UNIT_DMA_SA1,                /* SA-1 DMA */
  QM_UNIT_DMA_SA1_CC,             /* SA-1 character-conversion DMA */
  QM_UNIT_DMA_SDD1,               /* S-DD1 decompressing DMA */
  QM_UNIT_DMA_CX4,                /* Cx4 DMA */
  QM_UNIT_DMA_LAST = QM_UNIT_DMA_CX4,
  QM_UNIT_LAST = 0x7F,

  /* events: what is inserted between segments, or consumed at a cursor */
  QM_EVENT_FIRST = 0x80,
  QM_EVENT_HALT_HDMA = QM_EVENT_FIRST,
  QM_EVENT_HALT_REFRESH,
  QM_EVENT_HALT_DMA,              /* a general DMA seen as a halt of what it runs inside */
  QM_EVENT_HALT_LAST = QM_EVENT_HALT_DMA,   /* future halt kinds go before this and extend the range */
  QM_EVENT_IRQ,                   /* interrupt entry (IRQ line) */
  QM_EVENT_NMI,
  QM_EVENT_ANNOUNCE,              /* an announcement (announce.h: what, value, time) */
  QM_EVENT_WAIT,                  /* a wait skipped as one repeat entry (central-queue.md, gsu-irq-announce handoff) */
  QM_EVENT_NMI_ENABLE,            /* the NMI raised by enabling it while the flag is up: its own kind because its sample rule differs (shape_model.h SHP_SAMPLE_CYCLES); appended, earlier values keep theirs */
  QM_EVENT_LAST = 0xBF
} QmKind;

/* Output of publication: the timeline log's append point as the generic code sees it. The real sink is the central queue
 * (cpu_log.h); tests supply their own. Passive: it only appends. */
typedef struct QmEntry {
  uint64_t start;         /* master clock where the piece begins */
  uint64_t length;        /* master clocks */
  uint64_t unit_offset;   /* units: cycles of the unit's body before this piece; events: 0 */
  uint32_t pos;           /* units: the resume point at the piece start (kind-defined); events: what */
  uint32_t arg;           /* units: 0; events: value */
  uint8_t kind;           /* QmKind of the member that emitted it */
  uint8_t producer;       /* QmKind of its producing participant */
  uint16_t reserved;
} QmEntry;

typedef struct QmSink {
  void *ctx;
  void (*append)(void *ctx, const QmEntry *e);
} QmSink;
static inline void qm_sink_append(QmSink *s, const QmEntry *e) { s->append(s->ctx, e); }

/* Shape table descriptor (architecture.md Rule 11, Shapes): the generated, hash-pinned table of the bus cycles/slots of one kind of
 * unit or halt for one device. Tables are generated from the reference core (aot_cycle_shapes.h for the 65816, built from interp816
 * and pinned by hash) and never written by hand. The descriptor wraps the table; `lookup` is the table's own accessor (key and extras
 * are table-defined; for the 65816: key = opcode | mode << 8, extras = AOT_X_*). Units and events reach their shape through their
 * device (qm_shape_of in qm_participant.h), never by a device test in shared code. */
/* The one class list of a device's table set (device_shapes.h): INSN = instruction cycles; DMA = the uniform DMA shapes of the device;
 * HALT = halts the device takes the bus with (refresh, HDMA, DMA start); EVENT = timed device events and latencies (IRQ, math unit result,
 * timers, port visibility, buffers); UNIT = timed device units that span time and can be cut (math unit run, auto-joypad read);
 * BUS = region/memory access timing. */
typedef enum QmShapeClass { QM_SHAPE_INSN = 0, QM_SHAPE_DMA, QM_SHAPE_HALT, QM_SHAPE_EVENT, QM_SHAPE_UNIT, QM_SHAPE_BUS, QM_SHAPE_CLASSES } QmShapeClass;
/* Edges (architecture.md Rule 11, "Single source of timing", "Edges in shapes"): a shape also defines where an event may split its
 * unit. Per shape entry an edge list: `offset` in master clocks from the start of the unit's body, and `cut_mask`: the event kinds
 * allowed to cut there (bit QM_EVENT_BIT(kind); e.g. a DMA only before a read). The generic code takes edges from here and never
 * computes them. Lists are sorted by offset; an edge at offset == body length is the unit's end (not a split). */
#define QM_EVENT_BIT(kind) (1ull << ((unsigned)(kind) - 0x80u))   /* kind in the QM_EVENT_* range */
#define QM_ANY_EVENT (~0ull)
/* An edge row: `offset` is where an event of an allowed kind takes the bus (clocks from the body start); `back` is how far before `offset` its
 * due time may lie and still be served by this row (the check point: a request seen at a cycle's end lands after the next cycle, so
 * back = that cycle's length; 0 = the event takes effect at the check itself, the usual case). find_edge serves a point P with the first row
 * allowed for the kind whose offset - back >= P. `flags`: QM_EDGE_*. */
#define QM_EDGE_MEMBER_END   1u   /* the end of a member of a merged block (an instruction boundary) */
#define QM_EDGE_RUNTIME      2u   /* offset assumes the runtime extras of earlier members resolve to none; exact only after resolution */
#define QM_EDGE_PREV_CYCLE   8u   /* a start-relative check (SHP_CHK_START_PLUS) of the PREVIOUS unit's last cycle: the row serves due times up to
                                   * unit start - prev_cycle_len + (flags >> 8); `back` = offset. Needs the unit's prev_cycle_len; skipped when it is 0 (unknown). */
#define QM_EDGE_LAST_CYCLE   16u  /* marker row (cut_mask 0, offset = unit end, back = the clocks of the unit's last bus cycle): lets a composer resolve the next member's
                                   * QM_EDGE_PREV_CYCLE rows; emitted only by models with start-relative checks; dropped from a composed list except its last one */
#define QM_EDGE_UNCLAMPED    32u  /* the row is tested against the due time P itself, not max(P, cursor) (a start-relative row serves due times far behind the cursor) */
#define QM_EDGE_BEFORE_ACCESS 4u  /* the event lands before the bus access of the cycle ending here (write cycles under bsnes' step order) */
#define QM_EDGE_LOCK         64u  /* an interrupt row whose sampling start can be locked by a halt that landed there (SHP_LOCK_*): bits 16..31 = clocks from the row's offset back to that start */
#define QM_EDGE_NN(flags)    (((flags) >> 8) & 0xffu)       /* PREV_CYCLE: the sample is N-1 clocks into the previous cycle */
#define QM_EDGE_LOCK_DIST(flags) ((flags) >> 16)
#define QM_F_IN_CYCLE 2u          /* QmBase.flags of a halt: part of the cycle it lands in or at whose end it lands (ShapeModel.halts_in_cycle of the run's execution model): it does not move that cycle's start */
#define QM_F_LOCKS_START 1u       /* QmBase.flags of a halt: it runs at a cycle start and locks it (the cycle that starts where it landed) */
#define QM_F_ACCEPTED 4u          /* QmBase.flags of a halt: its request needs no acceptance cycle (the owner's rule: a DMA-family request after a stale acceptance, a request
                                   * the owner defers to the next serve point): it lands at the first check point (a row's offset - back) at or after its due time, among
                                   * the rows of the kind in bits 8..15 (0: its own kind) */
#define QM_F_KEEPS_AGE 8u         /* QmBase.flags of a halt: its request keeps its age across the in-cycle halts (QM_F_IN_CYCLE) inserted into the unit after it was made: those do not
                                   * move its clamp to the cursor (ShapeScpuPoints.refresh_before_dma: a DMA the refresh in its first cycle delays is still that old at the cycle's end) */
#define QM_F_AFTER_SAMPLE 16u     /* QmBase.flags of a halt: it runs at a cycle start AFTER that cycle's interrupt sample (ShapeModel.halts_after_sample of the run's execution model): an interrupt sample at the start where it landed does not move for it, and an interrupt due inside it is not taken at that sample */
#define QM_F_LAND_KIND(k) ((uint16_t)((unsigned)(k) << 8))
#define QM_F_LAND_KIND_OF(flags) (((unsigned)(flags) >> 8) & 0xffu)
static inline int qm_is_interrupt_kind(unsigned k) { return k == QM_EVENT_IRQ || k == QM_EVENT_NMI || k == QM_EVENT_NMI_ENABLE; }
typedef struct QmEdge { uint32_t offset; uint64_t cut_mask; uint32_t back; uint32_t flags; } QmEdge;

/* A merged block's member: a reference into the device's shape table, no timing. `shape_id` is the table's key (65816: opcode, mode,
 * static extras); `rt_extras` the mask of extras only known at execution (the member's exact shape is looked up again from the same
 * table with them). */
typedef struct QmBlockMember { uint32_t shape_id; uint32_t pc; uint32_t rt_extras; } QmBlockMember;
/* Where each member landed in a composition: its first cycle index, clock offset, cycle count; runtime = it has runtime extras. */
typedef struct QmBlockLayout { uint32_t first_cycle, clock_offset, ncycles; uint8_t runtime; } QmBlockLayout;
#define QM_COMPOSE_FAIL (~0u)

typedef struct QmShapeTable {
  const char *name;                 /* e.g. "65816" */
  QmShapeClass cls;
  uint32_t count;                   /* entries */
  uint64_t hash;                    /* the pinned hash (aot_shape_table_hash) */
  const void *table;                /* the table, owned by its generator module */
  const void *(*lookup)(const void *table, uint32_t key, unsigned extras);   /* NULL result: no such shape */
  /* The edge list of one shape entry (same key/extras as lookup); *n its length. NULL op or NULL result: the table carries no edges yet
   * (TODO(inventory): aot_cycle_shapes.h has none; its generator must emit them from the reference core with the per-cycle clocks and
   * the allowed event kinds). A unit without edges is then splittable at any clock by any event (today's behavior, not a computation). */
  const QmEdge *(*edges)(const void *table, uint32_t key, unsigned extras, unsigned *n);
  /* The entry's length in master clocks (the body of a unit expanded from it). Needed to compose shapes (merged blocks). */
  uint32_t (*length)(const void *table, uint32_t key, unsigned extras);
  /* Optional: compose the edges of a block's members from the table (cycle lists in sequence, with the table's own rules across member
   * boundaries). NULL: qm_block_compose_edges concatenates the members' own edge lists. `memsel` is the run-time bus state ($420D bit 0) the
   * members run under: the bus rows of the members' cycles are read at it, as per-instruction publication reads them. */
  unsigned (*compose)(const void *table, const QmBlockMember *m, unsigned n, int memsel, QmEdge *out, unsigned cap, uint64_t *length, QmBlockLayout *lay);
} QmShapeTable;
static inline const void *qm_shape_lookup(const QmShapeTable *t, uint32_t key, unsigned extras) { return t->lookup(t->table, key, extras); }

struct QmBase;
typedef struct QmBaseOps {
  /* The member's first clock on the master timeline, and the clock after its last. Defaults: start, start + length
   * (qm_default_when / qm_default_end); an override answers where those fields are not the whole truth (TODO(inventory): none known). */
  uint64_t (*when)(const struct QmBase *m);
  uint64_t (*end)(const struct QmBase *m);
  /* Put the member on the timeline (start, length). Default stores both (qm_default_place). A unit's place also resets its segment
   * state to "nothing published". */
  void (*place)(struct QmBase *m, uint64_t start, uint64_t length);
  /* Kind-specific part of the trace/audit/save-state record: appends to buf (size n) and returns the characters written (snprintf
   * convention), or NULL for "nothing beyond the common part" (qm_describe prints the common part: kind, producer, start, length). */
  int (*describe)(const struct QmBase *m, char *buf, size_t n);
} QmBaseOps;

typedef struct QmBase {
  const QmBaseOps *ops;   /* chosen at creation; never changes */
  uint64_t start;         /* master clocks. Participant: 0 (timeline origin). Unit/event: first clock. */
  uint64_t length;        /* master clocks. Participant: the published frontier (log end). Unit/event: its length. */
  uint8_t kind;           /* QmKind */
  uint8_t producer;       /* QmKind of the participant that produced it (QM_PART_*); a participant produces itself */
  uint16_t flags;         /* QM_F_*; the audit may need "cut", "held" */
} QmBase;

/* Field accessors: static inline, no dispatch. */
static inline uint64_t qm_start(const QmBase *m) { return m->start; }
static inline uint64_t qm_length(const QmBase *m) { return m->length; }
static inline uint64_t qm_end_field(const QmBase *m) { return m->start + m->length; }
static inline QmKind qm_kind(const QmBase *m) { return (QmKind)m->kind; }
static inline QmKind qm_producer(const QmBase *m) { return (QmKind)m->producer; }
static inline int qm_kind_in(const QmBase *m, QmKind lo, QmKind hi) { return m->kind >= lo && m->kind <= hi; }
static inline int qm_is_participant(const QmBase *m) { return qm_kind_in(m, QM_PART_FIRST, QM_PART_LAST); }
static inline int qm_is_unit(const QmBase *m) { return qm_kind_in(m, QM_UNIT_FIRST, QM_UNIT_LAST); }
static inline int qm_is_event(const QmBase *m) { return qm_kind_in(m, QM_EVENT_FIRST, QM_EVENT_LAST); }
static inline int qm_is_dma(const QmBase *m) { return qm_kind_in(m, QM_UNIT_DMA_FIRST, QM_UNIT_DMA_LAST); }
static inline int qm_is_halt(const QmBase *m) { return qm_kind_in(m, QM_EVENT_HALT_HDMA, QM_EVENT_HALT_LAST); }

/* Base operations through the table (cold paths: scheduler, audit, trace, save state). */
static inline uint64_t qm_when(const QmBase *m) { return m->ops->when(m); }
static inline uint64_t qm_end(const QmBase *m) { return m->ops->end(m); }
static inline void qm_place(QmBase *m, uint64_t start, uint64_t length) { m->ops->place(m, start, length); }

uint64_t qm_default_when(const QmBase *m);
uint64_t qm_default_end(const QmBase *m);
void qm_default_place(QmBase *m, uint64_t start, uint64_t length);
/* The shared base table: defaults for when/end/place, no describe extension. A branch table starts from a copy of it. */
extern const QmBaseOps qm_base_default_ops;

void qm_init(QmBase *m, const QmBaseOps *ops, QmKind kind, QmKind producer, uint64_t start, uint64_t length);
const char *qm_kind_name(QmKind kind);
/* "kind=NAME producer=NAME start=S length=L" then the kind's describe(), into buf (size n, always terminated); returns the length written. */
int qm_describe(const QmBase *m, char *buf, size_t n);

/* Downcast with a kind check. QM_CHECK defaults to on in builds without NDEBUG (-DQM_CHECK=0/1 overrides). In a checked build a
 * kind outside [lo, hi] calls the fail handler (default: print and abort) and the macro yields NULL if the handler returns; in an
 * unchecked build it is a bare container_of.
 *   T: the subclass struct; path: the member of T that is the QmBase (e.g. unit.base); m: a QmBase*. */
#ifndef QM_CHECK
#ifdef NDEBUG
#define QM_CHECK 0
#else
#define QM_CHECK 1
#endif
#endif

#define QM_CONTAINER_OF(ptr, T, path) ((T *)((char *)(ptr) - offsetof(T, path)))
typedef void (*QmFailFn)(const char *message);
void qm_set_fail_handler(QmFailFn fn);   /* NULL restores the default (print and abort) */
int qm_kind_fail(const QmBase *m, QmKind lo, QmKind hi, const char *type, const char *file, int line);   /* 0: handler returned */
#if QM_CHECK
#define QM_DOWNCAST(T, path, m, lo, hi) \
  ((qm_kind_in((m), (lo), (hi)) || qm_kind_fail((m), (lo), (hi), #T, __FILE__, __LINE__)) ? QM_CONTAINER_OF((m), T, path) : (T *)0)
#else
#define QM_DOWNCAST(T, path, m, lo, hi) QM_CONTAINER_OF((m), T, path)
#endif
#endif

/* qm_unit.h: units of publication, the Rule 9 branch of the queue-member hierarchy: one instruction, a merged block, a DMA.
 * A unit is published as segments split at the scheduled event points that fall inside it ("publish unit up to P, insert event,
 * resume from P"). Only points known ahead split a unit, so nothing is undone. Callers (scheduler, halts, interrupts, chip
 * announcements) use only this interface and never the kind.
 *
 * Timeline arithmetic. A unit has a body of base.length cycles (its own, unshifted). Events inserted into it add their length, so
 * the unit's next unpublished cycle sits at  cursor = base.start + inserted + published.  The unit ends at
 * base.start + inserted + base.length.  Publication never goes behind the cursor (an event whose point is behind it is a bug and
 * calls the fail handler: no retro-cut into already-published cycles). */
#ifndef SNES_QUEUE_QM_UNIT_H
#define SNES_QUEUE_QM_UNIT_H
#include "qm_base.h"
#include "qm_event.h"

typedef struct QmUnit {
  QmBase base;           /* start, length: the unit's first clock and its body length (without events inserted into it) */
  uint64_t published;    /* body cycles published so far, 0..base.length */
  uint64_t inserted;     /* master clocks of events inserted so far (the shift of the rest) */
  const QmShapeTable *shape;   /* the unit's shape table, taken from its device at creation (qm_unit_bind_device); NULL = none yet */
  unsigned shape_extras; /* extras for lookup (65816: AOT_X_*) */
  uint32_t shape_key;    /* lookup key into shape (65816: opcode | mode << 8; DMA: table-defined). TODO(inventory): extras (AOT_X_*) come from the access record */
  uint32_t resume_pos;   /* resume point: kind-defined index into the body (insn: replay position; block: member index; DMA: slot/byte) */
  uint32_t prev_cycle_len;/* clocks of the last bus cycle of the unit published just before (0 = unknown): edge rows with QM_EDGE_PREV_CYCLE need it */
  uint32_t lock_at[8];   /* body offsets where a halt flagged QM_F_LOCKS_START landed in this unit (the cycle starting there is locked); cleared by place */
  uint8_t nlock;
  uint8_t nin;           /* halts flagged QM_F_IN_CYCLE inserted into this unit: body offset and length (an interrupt sample before them does not move) */
  uint32_t in_at[8], in_len[8];
  uint8_t in_after;      /* bit k: the halt of in_at[k] is QM_F_AFTER_SAMPLE (it runs after the sample at its own start: the sample moves only for halts that landed before that start) */
  uint32_t clean;        /* body cycles published since the last event was inserted (a prefix published with no event): the age of a request is counted from the cursor without them when age_from_due */
  uint8_t age_from_due;  /* the unit's bsnes row halt_age_from_due: find_edge counts a request's age from its due time, not from the end of a published prefix */
  uint32_t end_lands;    /* bit per event kind (QM_EVENT_BIT): an event due at or before the unit's end lands AT the end (the unit's last step is the one whose end reaches the event's point): the segmented driver offers events due == end and find_edge may return the end */
  uint32_t cut_mask;     /* TODO(inventory): bit per event class the unit may be cut by (what can cut a DMA); not read by shared code yet */
} QmUnit;

typedef struct QmUnitOps {
  QmBaseOps base;
  /* The one kind-specific operation of a segment: publish body cycles [from, to) at master clock `at` as entries; sets
   * u->resume_pos to the resume point at `to`. Everything below has a shared default built on it. */
  void (*piece)(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at);
  /* The unit's edge list (sorted offsets from the body start, as QmShapeTable.edges): default = its shape entry's list (qm_unit_edges_default),
   * NULL/0 when it has none. A merged block overrides it with the list composed from its members' shapes. Shared code (find_edge,
   * publish_upto's check) takes edges only through this op, never computes them. */
  const QmEdge *(*edges)(const QmUnit *u, unsigned *n);
  /* The master clock where an event of `event_kind` due at P lands in this unit: the first edge of the unit's shape at or after
   * max(P, cursor) that allows the kind; QM_NO_EDGE when there is none before the unit's end (the event then follows the unit). Edges
   * come from the shape (shape->edges), never computed; a unit with no edge list answers max(P, cursor) while that is before the end. */
  uint64_t (*find_edge)(const QmUnit *u, uint64_t P, QmKind event_kind);
  /* Publish the body up to master clock P (stops at the unit's end); returns body cycles published in total. P at or before the
   * cursor publishes nothing. P is an edge (a find_edge result); a checked build calls the fail handler for a P that is not one. */
  uint64_t (*publish_upto)(QmUnit *u, QmSink *sink, uint64_t P);
  /* Insert an event at the cursor: its effect lands at its cycle (event apply), the rest of the unit follows shifted by its
   * length. Returns the length inserted. */
  uint64_t (*insert)(QmUnit *u, QmSink *sink, QmEvent *ev);
  /* Publish the rest of the body from the resume point, shifted. */
  void (*resume)(QmUnit *u, QmSink *sink);
} QmUnitOps;

#define QM_AS_UNIT(m) QM_DOWNCAST(QmUnit, base, (m), QM_UNIT_FIRST, QM_UNIT_LAST)
static inline const QmUnitOps *qm_unit_ops(const QmUnit *u) { return (const QmUnitOps *)u->base.ops; }
static inline uint64_t qm_unit_cursor(const QmUnit *u) { return u->base.start + u->inserted + u->published; }
static inline uint64_t qm_unit_end(const QmUnit *u) { return u->base.start + u->inserted + u->base.length; }
static inline int qm_unit_done(const QmUnit *u) { return u->published >= u->base.length; }
static inline uint64_t qm_unit_publish_upto(QmUnit *u, QmSink *s, uint64_t P) { return qm_unit_ops(u)->publish_upto(u, s, P); }
static inline uint64_t qm_unit_insert(QmUnit *u, QmSink *s, QmEvent *ev) { return qm_unit_ops(u)->insert(u, s, ev); }
static inline void qm_unit_resume(QmUnit *u, QmSink *s) { qm_unit_ops(u)->resume(u, s); }

/* Shared segment behavior (qm_base.c), written once against the ops. A unit table is a copy of qm_unit_default_ops with `piece` set
 * (and, for a subclass, anything else it overrides). */
#define QM_NO_EDGE UINT64_MAX
static inline uint64_t qm_unit_find_edge(const QmUnit *u, uint64_t P, QmKind k) { return qm_unit_ops(u)->find_edge(u, P, k); }
const QmEdge *qm_unit_edges_default(const QmUnit *u, unsigned *n);
uint64_t qm_unit_find_edge_default(const QmUnit *u, uint64_t P, QmKind event_kind);
uint64_t qm_unit_find_edge_aged(const QmUnit *u, uint64_t P, QmKind event_kind);   /* the default search with the clamp ignoring the unit's in-cycle halts inserted at or after P (QM_F_KEEPS_AGE) */
/* QM_F_ACCEPTED: the first point at or after max(P, cursor), before the end, of the rows that serve `event_kind`: a row's check point (offset - back) when it
 * is an edge of the unit, else the row's edge (no request age: lag 0); QM_NO_EDGE when none */
uint64_t qm_unit_find_edge_accepted(const QmUnit *u, uint64_t P, QmKind event_kind);
/* The edge where the pending event `ev` (due P) lands in u: the unit's find_edge, or for a halt flagged QM_F_ACCEPTED in a unit with the default row search, the
 * accepted landing (one flag test on the common path) */
static inline uint64_t qm_event_find_edge(const QmUnit *u, const QmEvent *ev, uint64_t P) {
  const QmKind k = qm_kind(&ev->base);
  if (__builtin_expect((ev->base.flags & QM_F_ACCEPTED) != 0, 0) && qm_unit_ops(u)->find_edge == qm_unit_find_edge_default) {
    const unsigned lk = QM_F_LAND_KIND_OF(ev->base.flags);
    return qm_unit_find_edge_accepted(u, P, lk ? (QmKind)lk : k);
  }
  if (__builtin_expect((ev->base.flags & QM_F_KEEPS_AGE) != 0, 0) && qm_unit_ops(u)->find_edge == qm_unit_find_edge_default) return qm_unit_find_edge_aged(u, P, k);
  return qm_unit_find_edge(u, P, k);
}
int qm_unit_is_edge(const QmUnit *u, uint64_t P);   /* P is an edge of any kind (or the cursor/end), for the check build */
uint64_t qm_unit_publish_upto_default(QmUnit *u, QmSink *sink, uint64_t P);
uint64_t qm_unit_insert_default(QmUnit *u, QmSink *sink, QmEvent *ev);
void qm_unit_resume_default(QmUnit *u, QmSink *sink);
void qm_unit_piece_marker(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at);   /* one entry per piece */
void qm_unit_place(QmBase *m, uint64_t start, uint64_t length);   /* qm_default_place + clears the segment state */
extern const QmUnitOps qm_unit_default_ops;
/* Interrupt sampling at the unit's end, from the unit's own end rows (shape_model.h SHP_SAMPLE*, SHP_LOCK_*): is an interrupt of `kind` due at `due` taken here? A row serves it when
 * due + back <= the unit's end, and, for a lock row, when no halt landed at that start (qm_unit_note_lock). Any serving row suffices (the NMI count may complete at several starts). */
void qm_unit_note_lock(QmUnit *u, uint32_t body_offset);
int qm_unit_interrupt_taken(const QmUnit *u, QmKind kind, uint64_t due);
uint64_t qm_unit_end_before_access(const QmUnit *u, QmKind event_kind);   /* the unit's end when it has a row for the kind that lands before the access of the last (write) cycle: the halt lands inside that cycle, after its steps; else QM_NO_EDGE */
uint32_t qm_unit_edge_flags(const QmUnit *u, uint64_t P, QmKind event_kind);   /* the flags (QM_EDGE_*) of the unit's rows for the kind at the clock P */
/* Point the unit at its device's shape for `cls` (no device test: the device's header holds the pointers). */
struct QmParticipant;
void qm_unit_bind_device(QmUnit *u, const struct QmParticipant *device, QmShapeClass cls, uint32_t key);
void qm_unit_init(QmUnit *u, const QmUnitOps *ops, QmKind kind, QmKind producer, uint64_t start, uint64_t length);

/* The events due before a unit ends, in nondecreasing start order. The source may grow while events apply (an HDMA inside a DMA
 * slot, a refresh inside that). peek returns the first not-yet-taken event with start < before, or NULL; take removes it. */
typedef struct QmEventSource {
  void *ctx;
  QmEvent *(*peek)(void *ctx, uint64_t before);
  void (*take)(void *ctx);
  /* optional (NULL: none): another pending event the model runs before `ev` at its edge (peek's first), or NULL; the driver runs it first when it lands at or before ev's edge, taking it with take_ev */
  QmEvent *(*before)(void *ctx, const QmEvent *ev);
  void (*take_ev)(void *ctx, QmEvent *ev);
} QmEventSource;
/* The event to run before `ev` (due first, landing at `*edge`): the source's `before` when that event lands at or before *edge (*edge becomes its landing); else NULL */
static inline QmEvent *qm_source_reorder(const QmUnit *u, const QmEventSource *src, const QmEvent *ev, uint64_t *edge) {
  QmEvent *first = src->before ? src->before(src->ctx, ev) : NULL;
  if (!first) return NULL;
  const uint64_t e1 = qm_event_find_edge(u, first, first->base.start);
  if (e1 == QM_NO_EDGE || e1 > *edge) return NULL;
  *edge = e1;
  return first;
}

/* The generic segmented-publication driver (Rule 9): for each event inside the unit: find its edge, publish up to it, insert it there (the event's start becomes the edge), then resume
 * the rest. Event points at the unit's start split at 0; at its end do not split. Returns the unit's end on the timeline. */
uint64_t qm_publish_segmented(QmUnit *u, QmSink *sink, QmEventSource *src);

/* ---- subclass data (fields only; behavior is the ops table chosen at creation) ---- */
struct Sa1Pattern;
typedef struct QmInsnUnit {            /* QM_UNIT_INSN */
  QmUnit unit;
  const struct Sa1Pattern *pattern;    /* the instruction's cycles (sa1.h Sa1Pattern) */
  uint32_t reps;                       /* laps, for a repeat entry; 1 otherwise */
  uint32_t replay_pos;                 /* compiled replay position (the resume point as the compiled tier counts it) */
  /* TODO(inventory): pattern lifetime (Sa1Pattern.addr is valid only during the publishing call): copy or recompute at resume. */
} QmInsnUnit;

/* One block definition for every tier (user decision 2026-12-08: the tiers share the same instruction shapes, blocks differ only in
 * definition). Source: where the block's bytes come from; validation: what must still hold at entry for the definition to be valid;
 * members: references into the device's shape table plus the pc, nothing else. A block's cycle offsets and edges are composed from the
 * table (qm_block_compose_edges), never stored. A member with rt_extras resolves its exact shape at execution from the same table. */
typedef enum QmBlockSource { QM_BLK_AOT_ROM = 0, QM_BLK_RAM_IMAGE, QM_BLK_L2_CACHE, QM_BLK_INTERP_BATCH } QmBlockSource;
typedef enum QmBlockValidate {
  QM_BLKV_NONE = 0,          /* nothing to check (the source cannot change) */
  QM_BLKV_ROM_MAPPING,       /* the bytes still map where they did at generation (SA-1 mapping check) */
  QM_BLKV_BYTES_COMPARE,     /* RAM image / cache: the bytes at pc..pc+arg still equal the block's copy */
  QM_BLKV_BYTES_HASH,        /* the same, by hash (arg = the byte count; the hash is the source's) */
  QM_BLKV_NO_WRITE_SEEN      /* no write since the block was built (a generation counter of the source) */
} QmBlockValidate;
typedef struct QmBlockDef {
  QmBlockSource source;
  QmBlockValidate validate;
  uint32_t validate_arg;               /* byte count for the byte checks, else 0 */
  const QmBlockMember *member;         /* in execution order */
  uint16_t member_count;
} QmBlockDef;
typedef struct QmBlockUnit {           /* QM_UNIT_BLOCK */
  QmUnit unit;                         /* unit.shape: the device's QM_SHAPE_INSN table the members' shape ids are keys of */
  const QmBlockDef *def;
  uint16_t member_index;               /* resume member */
  QmEdge *edge;                        /* composed edges (storage owned by the creator), edge_count of them, capacity edge_cap */
  unsigned edge_count, edge_cap;
  QmBlockLayout *layout;               /* optional: per member layout (the creator's storage, member_count entries) */
} QmBlockUnit;
/* Compose the edges of a block definition from `t`: through the table's compose op when it has one (exact rules across member
 * boundaries, runtime members marked), else the members' own edge lists concatenated. Returns the edge count and sets *length to the
 * body length (extras resolved to none) at the bus state `memsel` (MEMSEL, run-time: it is not part of the definition); QM_COMPOSE_FAIL when a shape is unknown or out has too few slots. */
unsigned qm_block_compose_edges(const QmShapeTable *t, const QmBlockDef *def, int memsel, QmEdge *out, unsigned cap, uint64_t *length, QmBlockLayout *lay);
const QmEdge *qm_block_edges(const QmUnit *u, unsigned *n);   /* the edges op of a block */
extern const QmUnitOps qm_block_default_ops;
/* Create a block on `device` (its QM_SHAPE_INSN table), compose its edges into edge_buf and set its length; 0 on failure. */
int qm_block_init(QmBlockUnit *b, const QmUnitOps *ops, const struct QmParticipant *device, uint64_t start, const QmBlockDef *def, int memsel,
                  QmEdge *edge_buf, unsigned edge_cap);

typedef struct QmDmaUnit {             /* QM_UNIT_DMA and the base of every DMA variant */
  QmUnit unit;
  uint8_t channel;
  uint8_t mode;
  uint8_t b_adr;
  uint8_t a_bank;
  uint16_t a_adr;
  uint8_t from_b, fixed, decrement;
  uint32_t byte_count;                 /* bytes to transfer */
  uint32_t byte_index;                 /* resume: next byte */
  uint32_t setup_cycles;               /* data: cycles before the first slot */
  uint32_t slot_cycles;                /* data: master clocks per slot (the numbers; bus timing differences are data or a piece override) */
  /* body length = setup_cycles + byte_count * slot_cycles unless a variant sets it otherwise */
} QmDmaUnit;
/* DMA variants: subclasses of QmDmaUnit sharing publish_upto/insert/resume and overriding only what differs. Placeholders: the
 * variant's own data is TODO(inventory) (per-unit transfer, bus timing, what it can be cut by). */
typedef struct QmGeneralDmaUnit { QmDmaUnit dma; /* TODO(inventory): S-CPU general DMA: refresh and HDMA inside its slots (halt-inside-DMA cut) */ } QmGeneralDmaUnit;
typedef struct QmHdmaUnit { QmDmaUnit dma; uint16_t table_adr; uint8_t line; /* TODO(inventory): init vs transfer work, rev 1/2 init timing */ } QmHdmaUnit;
typedef struct QmSa1DmaUnit { QmDmaUnit dma; /* TODO(inventory): SA-1 DMA (normal) */ } QmSa1DmaUnit;
typedef struct QmSa1CcDmaUnit { QmDmaUnit dma; /* TODO(inventory): SA-1 character-conversion DMA (type 1 / type 2) */ } QmSa1CcDmaUnit;
typedef struct QmSdd1DmaUnit { QmDmaUnit dma; /* TODO(inventory): S-DD1 decompressing DMA: decompressor state */ } QmSdd1DmaUnit;
typedef struct QmCx4DmaUnit { QmDmaUnit dma; /* TODO(inventory): Cx4 DMA */ } QmCx4DmaUnit;

#define QM_AS_INSN_UNIT(m) QM_DOWNCAST(QmInsnUnit, unit.base, (m), QM_UNIT_INSN, QM_UNIT_INSN)
#define QM_AS_BLOCK_UNIT(m) QM_DOWNCAST(QmBlockUnit, unit.base, (m), QM_UNIT_BLOCK, QM_UNIT_BLOCK)
#define QM_AS_DMA_UNIT(m) QM_DOWNCAST(QmDmaUnit, unit.base, (m), QM_UNIT_DMA_FIRST, QM_UNIT_DMA_LAST)
#define QM_AS_GENERAL_DMA_UNIT(m) QM_DOWNCAST(QmGeneralDmaUnit, dma.unit.base, (m), QM_UNIT_DMA_GENERAL, QM_UNIT_DMA_GENERAL)
#define QM_AS_HDMA_UNIT(m) QM_DOWNCAST(QmHdmaUnit, dma.unit.base, (m), QM_UNIT_DMA_HDMA, QM_UNIT_DMA_HDMA)
#define QM_AS_SA1_DMA_UNIT(m) QM_DOWNCAST(QmSa1DmaUnit, dma.unit.base, (m), QM_UNIT_DMA_SA1, QM_UNIT_DMA_SA1)
#define QM_AS_SA1_CC_DMA_UNIT(m) QM_DOWNCAST(QmSa1CcDmaUnit, dma.unit.base, (m), QM_UNIT_DMA_SA1_CC, QM_UNIT_DMA_SA1_CC)
#define QM_AS_SDD1_DMA_UNIT(m) QM_DOWNCAST(QmSdd1DmaUnit, dma.unit.base, (m), QM_UNIT_DMA_SDD1, QM_UNIT_DMA_SDD1)
#define QM_AS_CX4_DMA_UNIT(m) QM_DOWNCAST(QmCx4DmaUnit, dma.unit.base, (m), QM_UNIT_DMA_CX4, QM_UNIT_DMA_CX4)

/* The base DMA unit's table: shared segment behavior with a slot-based piece (entries per piece; resume_pos/byte_index the slot the
 * piece ends in, from setup_cycles and slot_cycles). A variant copies it and overrides only what differs. */
void qm_dma_piece(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at);
extern const QmUnitOps qm_dma_default_ops;
void qm_dma_init(QmDmaUnit *d, const QmUnitOps *ops, QmKind kind, QmKind producer, uint64_t start, uint8_t channel,
                 uint32_t byte_count, uint32_t setup_cycles, uint32_t slot_cycles);
#endif

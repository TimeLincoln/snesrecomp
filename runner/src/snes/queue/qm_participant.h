/* qm_participant.h: participants, the Rule 10 branch of the queue-member hierarchy: every chip, the S-CPU included (SA-1, Super FX,
 * Cx4, DSP-1, S-DD1, the APU/SPC700, later FX3). The S-CPU's role as leader (the master timeline the others catch up to) is
 * scheduling policy, not a different interface: every chip publishes its own log and consumes the logs it reads through cursors.
 *
 * The cart, the central queue, announcements, save states and the scheduler use only this interface and never name a chip.
 * Compiled code's per-instruction path does not go through the ops table (Rule 6: one compare against the next event time); the
 * ops serve the scheduler, the queue, announcements, save states and the cart. */
#ifndef SNES_QUEUE_QM_PARTICIPANT_H
#define SNES_QUEUE_QM_PARTICIPANT_H
#include "qm_base.h"
#include "announce.h"

struct SaveLoadInfo;
struct ChipWaitHook;   /* feat/gsu-irq-announce, chip_wait.h: not in this tree yet */

/* Input queue S-CPU -> chip (the chip's input queue, the two-way queue): the S-CPU only appends, the chip consumes on catch-up when its
 * own clock reaches an entry's time. Entries reuse announce.h's AnnounceEntry (time, what, value, aux, device). The chip -> S-CPU
 * direction is the announcement table's channel (announce.h AnnounceChannel, below). Passive data: no dispatcher. */
#define QM_INQ_RING 64u
typedef struct QmInQueue {
  uint32_t head, count;
  AnnounceEntry e[QM_INQ_RING];
} QmInQueue;
static inline int qm_inq_push(QmInQueue *q, const AnnounceEntry *e) {   /* 0 when full: the caller (a catch-up) must consume first; never dropped silently */
  if (q->count == QM_INQ_RING) return 0;
  q->e[(q->head + q->count++) % QM_INQ_RING] = *e;
  return 1;
}
static inline const AnnounceEntry *qm_inq_peek(const QmInQueue *q) { return q->count ? &q->e[q->head] : (const AnnounceEntry *)0; }
static inline void qm_inq_pop(QmInQueue *q) { if (q->count) { q->head = (q->head + 1) % QM_INQ_RING; q->count--; } }
/* the time of the first entry, ANNOUNCE_NEVER if none: the consumer's next due time for its input, one compare */
static inline uint64_t qm_inq_due(const QmInQueue *q) { return q->count ? q->e[q->head].time : ANNOUNCE_NEVER; }

/* A cursor into another member's log: how far this participant has consumed it. */
typedef struct QmCursor {
  const struct QmParticipant *log_of;   /* whose log (NULL: unused slot) */
  uint64_t pos;                         /* consumed up to this master clock */
  uint32_t index;                       /* TODO(inventory): entry index vs time: the central queue's real cursor type (cpu_log.h CpuLogMark) */
} QmCursor;
#define QM_MAX_CURSORS 4   /* TODO(inventory): count of logs a chip reads (S-CPU log; the SA-1 also reads the SPC/DMA producers?) */

typedef struct QmParticipant {
  QmBase base;                 /* start 0 = timeline origin; length = the published frontier (the end of this participant's log) */
  uint64_t clock;              /* own clock, master clocks. TODO(inventory): chips with their own units (SPC700, SA-1) keep a ratio */
  uint64_t target;             /* catch-up target the scheduler asked for (never run past it) */
  QmCursor cursor[QM_MAX_CURSORS];
  const volatile uint8_t *irq_line;   /* the chip's IRQ-line byte to the S-CPU (cart coprocIrq), NULL = no IRQ line (DSP-1, S-DD1) */
  AnnounceChannel announce;    /* announcement table (Rule 8) and the chip -> S-CPU queue; announce.dev is the participant */
  const QmShapeTable *shapes[QM_SHAPE_CLASSES];   /* this device's shape tables, by class: insn, DMA slot/unit, halt. S-CPU and SA-1 both point at the
                                                   * one 65816 table (+ their own bus timing as data). NULL = no table yet.
                                                   * TODO(inventory): Super FX, Cx4, DSP-1, SPC700 insn shapes when they publish; DMA and halt shapes
                                                   * (S-CPU general DMA/HDMA, SA-1 DMA/CC-DMA, S-DD1, Cx4; refresh, HDMA) are not generated yet. */
  QmInQueue input;             /* S-CPU -> chip queue */
  /* TODO(inventory): the SA-1 log as the input queue (boundary polling and the loop engine's read-set guard are replaced by it): `input`
   * may be cursor-based over the S-CPU's cpu_log instead of a ring. Whether one ring per direction is enough for the S-CPU itself. */
} QmParticipant;

typedef struct QmParticipantOps {
  QmBaseOps base;
  void (*reset)(QmParticipant *p);
  void (*saveload)(QmParticipant *p, struct SaveLoadInfo *sli);
  /* Run (consume input, publish own log) up to `target`, never past it or past a scheduled halt point; returns the clock reached
   * (the ack's frontier). */
  uint64_t (*catch_up)(QmParticipant *p, uint64_t target);
  /* Bus access to the participant's registers/memory at master clock `at`. addr24 is the S-CPU bus address (or the chip's own
   * register offset, TODO(inventory): which, per chip). Not a per-access dispatch for compiled code: the cart picks the ops at load. */
  uint8_t (*read)(QmParticipant *p, uint32_t addr24, uint64_t at);
  void (*write)(QmParticipant *p, uint32_t addr24, uint8_t value, uint64_t at);
  /* Quiet horizon: `what` (ANN_* id) cannot change before the returned master clock (ANNOUNCE_NEVER none; 0 unknown, the chip must be
   * run). The generalization of superfx/cx4/dsp1/sdd1_quiet_until and sa1_cpu_irq_quiet_until. */
  uint64_t (*next_event)(const QmParticipant *p, uint16_t what, uint64_t now);
  /* The wait conditions the chip announces (chip_wait.h ChipWaitHook table); returns the count, *hooks the array. NULL op: none.
   * TODO(inventory): ChipWaitHook is on feat/gsu-irq-announce; its `present`/`hold` become part of this op once merged. */
  unsigned (*waits)(const QmParticipant *p, const struct ChipWaitHook *const **hooks);
} QmParticipantOps;

#define QM_AS_PARTICIPANT(m) QM_DOWNCAST(QmParticipant, base, (m), QM_PART_FIRST, QM_PART_LAST)
static inline const QmParticipantOps *qm_part_ops(const QmParticipant *p) { return (const QmParticipantOps *)p->base.ops; }
static inline uint64_t qm_part_clock(const QmParticipant *p) { return p->clock; }
static inline uint64_t qm_part_frontier(const QmParticipant *p) { return p->base.start + p->base.length; }
static inline int qm_part_has_irq(const QmParticipant *p) { return p->irq_line != (const volatile uint8_t *)0; }

static inline const QmShapeTable *qm_shape_of(const QmParticipant *p, QmShapeClass cls) { return p->shapes[cls]; }

/* Cold-path wrappers (scheduler, cart, save states). */
static inline void qm_part_reset(QmParticipant *p) { qm_part_ops(p)->reset(p); }
static inline void qm_part_saveload(QmParticipant *p, struct SaveLoadInfo *s) { qm_part_ops(p)->saveload(p, s); }
uint64_t qm_part_catch_up(QmParticipant *p, uint64_t target);   /* sets p->target, runs the op, records the frontier in base.length */
static inline uint8_t qm_part_read(QmParticipant *p, uint32_t a, uint64_t at) { return qm_part_ops(p)->read(p, a, at); }
static inline void qm_part_write(QmParticipant *p, uint32_t a, uint8_t v, uint64_t at) { qm_part_ops(p)->write(p, a, v, at); }
static inline uint64_t qm_part_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { return qm_part_ops(p)->next_event(p, what, now); }
static inline unsigned qm_part_waits(const QmParticipant *p, const struct ChipWaitHook *const **h) {
  return qm_part_ops(p)->waits ? qm_part_ops(p)->waits(p, h) : 0u;
}

/* The generic "min over participants' next_event(what)" the cart's cart_coproc_irq_quiet_until does today by naming chips. */
uint64_t qm_min_next_event(QmParticipant *const *parts, unsigned n, uint16_t what, uint64_t now);

void qm_part_init(QmParticipant *p, const QmParticipantOps *ops, QmKind kind);
#endif

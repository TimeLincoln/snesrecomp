/* Segment driver through the scheduler: segmented publication == per-cycle publication for a unit hit by an HDMA-like and a
 * refresh-like event; an event with no allowed edge carries to the next unit; an interrupt is taken only at the shape's end row. */
#include <stdio.h>
#include <string.h>
#include "core_segment.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

/* ---- a stub device: one unit shape (6 cycles) whose edges, cut masks and end rows are table data ---- */
#define HD QM_EVENT_BIT(QM_EVENT_HALT_HDMA)
#define RF QM_EVENT_BIT(QM_EVENT_HALT_REFRESH)
#define IR QM_EVENT_BIT(QM_EVENT_IRQ)
static const unsigned k_len[6] = { 6, 8, 8, 12, 6, 8 };   /* cycle lengths: the table's data, total 48 */
/* Shape A: every cycle end is an edge for HDMA; refresh not at the third cycle's end (a write); IRQ only at the end (back = last cycle). */
static const QmEdge k_edges_a[] = { { 6, HD | RF, 0, 0 }, { 14, HD | RF, 0, 0 }, { 22, HD, 0, 0 }, { 34, HD | RF, 0, 0 }, { 40, HD | RF, 0, 0 },
                                    { 48, IR, 8, 0 } };
/* Shape B: a unit no refresh can cut anywhere (e.g. a register-write sequence); same length. */
static const QmEdge k_edges_b[] = { { 6, HD, 0, 0 }, { 14, HD, 0, 0 }, { 22, HD, 0, 0 }, { 34, HD, 0, 0 }, { 40, HD, 0, 0 }, { 48, IR, 8, 0 } };
static const void *t_lookup(const void *t, uint32_t key, unsigned x) { (void)t; (void)x; return key < 2 ? &k_len : NULL; }
static const QmEdge *t_edges(const void *t, uint32_t key, unsigned x, unsigned *n) { (void)t; (void)x; *n = 6; return key == 0 ? k_edges_a : k_edges_b; }
static uint32_t t_length(const void *t, uint32_t key, unsigned x) { (void)t; (void)key; (void)x; return 48; }
static const QmShapeTable k_table = { "stub", QM_SHAPE_INSN, 2, 0, NULL, t_lookup, t_edges, t_length, NULL };

typedef struct Dev { QmParticipant p; } Dev;
static uint64_t d_next(const QmParticipant *p, uint16_t w, uint64_t n) { (void)p; (void)w; (void)n; return ANNOUNCE_NEVER; }
static void d_reset(QmParticipant *p) { (void)p; }
static void d_sl(QmParticipant *p, struct SaveLoadInfo *s) { (void)p; (void)s; }
static uint64_t d_cu(QmParticipant *p, uint64_t t) { (void)p; return t; }
static uint8_t d_rd(QmParticipant *p, uint32_t a, uint64_t at) { (void)p; (void)a; (void)at; return 0; }
static void d_wr(QmParticipant *p, uint32_t a, uint8_t v, uint64_t at) { (void)p; (void)a; (void)v; (void)at; }
static const QmParticipantOps d_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, d_reset, d_sl, d_cu, d_rd, d_wr, d_next, NULL };

/* piece: one entry per body cycle overlap, so a cut shows as two entries of one cycle (unit_offset = the body clock of the piece) */
static void cyc_piece(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  uint64_t b = 0;
  for (unsigned c = 0; c < 6; c++) {
    const uint64_t e = b + k_len[c], lo = from > b ? from : b, hi = to < e ? to : e;
    if (lo < hi) { QmEntry en = { at + (lo - from), hi - lo, lo, c, 0, u->base.kind, u->base.producer, CORE_ACC_READ }; qm_sink_append(sink, &en); }
    b = e;
  }
  u->resume_pos = (uint32_t)to;
}
static QmUnitOps g_unit_ops;

typedef struct Rig { CoreSched s; Dev d; CoreLog log; CoreMember *m; QmEntry *rec; } Rig;
static void rig_init(Rig *r) {
  core_sched_init(&r->s); qm_part_init(&r->d.p, &d_ops, QM_PART_SCPU);
  r->d.p.shapes[QM_SHAPE_INSN] = &k_table;
  core_log_init(&r->log, 0); core_sched_add(&r->s, &r->d.p, &r->log); r->m = &r->s.member[0];
  g_unit_ops = qm_unit_default_ops; g_unit_ops.piece = cyc_piece;
}
static void unit_make(Rig *r, QmUnit *u, uint64_t start, uint32_t key) {
  qm_unit_init(u, &g_unit_ops, QM_UNIT_INSN, QM_PART_SCPU, start, 48);
  qm_unit_bind_device(u, &r->d.p, QM_SHAPE_INSN, key);
}
static QmEvent *mk(QmEvent *e, QmKind k, uint64_t due, uint64_t len) { qm_event_init(e, &qm_event_default_ops, k, QM_PART_SCPU, due, len); return e; }

/* The reference: per-cycle publication straight from the definition. Walks the shifted timeline one clock at a time; at each edge row
 * (offset >0 and <48) it applies the first pending event, in order, that is due by now and allowed there, repeating at the same row.
 * Writes per-clock cells: body clock for the unit, 5000+kind for an event. */
#define CELLS 400
static void ref_publish(const QmEdge *edges, QmEvent *ev, unsigned nev, uint64_t start, int32_t *cell, unsigned *taken) {
  memset(cell, 0, CELLS * sizeof *cell); *taken = 0;
  uint64_t t = start; unsigned next = 0;
  for (uint64_t body = 0; body < 48; body++) {
    for (unsigned r = 0; r < 6; r++) {
      if (edges[r].offset != body || body == 0) continue;
      while (next < nev && ev[next].due <= t && (edges[r].cut_mask & QM_EVENT_BIT(qm_kind(&ev[next].base)))) {
        for (uint64_t c = 0; c < ev[next].base.length; c++) cell[t + c] = 5000 + qm_kind(&ev[next].base);
        t += ev[next].base.length; next++; (*taken)++;
      }
    }
    cell[t++] = (int32_t)(1000 + body);
  }
}
static void flatten(const QmEntry *e, unsigned n, int32_t *cell) {
  memset(cell, 0, CELLS * sizeof *cell);
  for (unsigned i = 0; i < n; i++)
    for (uint64_t c = 0; c < e[i].length; c++) {
      if (e[i].start + c >= CELLS || cell[e[i].start + c]) { CHECK(0 && "overlap"); return; }
      cell[e[i].start + c] = e[i].kind >= QM_EVENT_FIRST ? 5000 + e[i].kind : (int32_t)(1000 + e[i].unit_offset + c);
    }
}

static void test_equals_per_cycle(void) {
  static const struct { uint64_t hd_due, rf_due; } cases[] = { { 10, 30 }, { 0, 0 }, { 14, 14 }, { 7, 50 }, { 21, 22 }, { 100, 100 }, { 6, 42 }, { 3, 4 } };
  for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
    Rig r; rig_init(&r);
    QmEvent ev[2];
    mk(&ev[0], QM_EVENT_HALT_HDMA, cases[k].hd_due, 20); mk(&ev[1], QM_EVENT_HALT_REFRESH, cases[k].rf_due, 40);
    QmEvent *sorted[2] = { &ev[0], &ev[1] };
    if (ev[1].due < ev[0].due) { sorted[0] = &ev[1]; sorted[1] = &ev[0]; }
    QmEvent ref[2] = { *sorted[0], *sorted[1] };
    int32_t want[CELLS]; unsigned taken;
    ref_publish(k_edges_a, ref, 2, 0, want, &taken);
    core_sched_schedule(&r.s, &ev[0]); core_sched_schedule(&r.s, &ev[1]);
    QmUnit u; unit_make(&r, &u, 0, 0);
    const uint64_t end = core_publish_unit(&r.s, r.m, &u);
    int32_t got[CELLS]; flatten(r.log.e, (unsigned)r.log.count, got);
    CHECK(memcmp(want, got, sizeof want) == 0);
    CHECK(end == core_log_clock(&r.log) && end == core_log_frontier(&r.log));   /* nothing left in flight */
    CHECK(r.log.acct.inflight == NULL && r.d.p.clock == end);
    /* the shifted end equals 48 + the lengths of the events the reference took */
    uint64_t sum = 0; for (unsigned i = 0; i < taken; i++) sum += ref[i].base.length;
    CHECK(end == 48 + sum);
    CHECK(r.s.npend == 2u - taken);                                  /* the rest stay pending */
    core_log_free(&r.log);
  }
}

static void test_carry(void) {
  Rig r; rig_init(&r);
  QmEvent rf; mk(&rf, QM_EVENT_HALT_REFRESH, 20, 40); core_sched_schedule(&r.s, &rf);
  QmUnit a; unit_make(&r, &a, 0, 1);                                 /* shape B: no refresh edge anywhere */
  CHECK(core_publish_unit(&r.s, r.m, &a) == 48);
  CHECK(r.log.count == 6 && r.s.npend == 1 && r.s.pend[0] == &rf);   /* a's log is as if no event existed; the refresh carries */
  CHECK(core_sched_next(&r.s) == 20);
  QmUnit b; unit_make(&r, &b, 48, 0);                                /* shape A allows it at its first row */
  const uint64_t end = core_publish_unit(&r.s, r.m, &b);
  CHECK(end == 48 + 48 + 40 && r.s.npend == 0);
  CHECK(rf.base.start == 48 + 6 && rf.due == 20);                    /* landed at b's first allowed edge, the due time is kept */
  core_log_free(&r.log);
}

/* An interrupt event: a default event whose apply marker records the clock it was taken at. */
static void test_irq_row(void) {
  static const struct { uint64_t due; int same_unit; } cases[] = { { 0, 1 }, { 30, 1 }, { 40, 1 }, { 41, 0 }, { 47, 0 }, { 200, -1 } };
  for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
    Rig r; rig_init(&r);
    QmEvent irq; mk(&irq, QM_EVENT_IRQ, cases[k].due, 0); core_sched_schedule(&r.s, &irq);
    QmUnit a; unit_make(&r, &a, 0, 0);
    CHECK(core_publish_unit(&r.s, r.m, &a) == 48);
    const int taken_a = r.s.npend == 0;
    if (cases[k].same_unit > 0) {
      CHECK(taken_a);                                                 /* seen by the start of the last cycle (due <= 48 - 8) */
      CHECK(irq.base.start == 48);                                    /* taken at the unit end, never inside */
      for (unsigned i = 0; i < r.log.count; i++) if (r.log.e[i].kind == QM_EVENT_IRQ) CHECK(r.log.e[i].start == 48);
    } else if (cases[k].same_unit == 0) {
      CHECK(!taken_a);                                                /* due inside the last cycle: it carries past this unit's end ... */
      QmUnit b; unit_make(&r, &b, 48, 0);
      CHECK(core_publish_unit(&r.s, r.m, &b) == 96 && r.s.npend == 0 && irq.base.start == 96);   /* ... and is taken at the next unit's end */
    } else {
      CHECK(!taken_a && r.s.npend == 1);                              /* not due yet: stays scheduled */
    }
    core_log_free(&r.log);
  }
}

static void test_end_row_query(void) {
  Rig r; rig_init(&r); QmUnit a; unit_make(&r, &a, 0, 0); uint32_t back = 99;
  CHECK(core_unit_end_row(&a, QM_EVENT_IRQ, &back) && back == 8);
  CHECK(!core_unit_end_row(&a, QM_EVENT_HALT_HDMA, &back));          /* halts have no end row: they are only inserted inside */
  core_log_free(&r.log);
}

int main(void) {
  test_equals_per_cycle(); test_carry(); test_irq_row(); test_end_row_query();
  if (g_fail) { fprintf(stderr, "core segment: %d failures\n", g_fail); return 1; }
  printf("core segment: ok\n"); return 0;
}

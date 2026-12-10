/* Queue member interface tests: fake members built only on the interface (runner/src/snes/queue/).
 *  - segmented publication == publishing piece by piece, for a unit split at 0, 1 and many points;
 *  - an override replaces only its operation;
 *  - two devices with different shape tables: a unit expands by its own device's table, with no device test in shared code;
 *  - the debug downcast check catches a wrong kind. */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "qm_base.h"
#include "qm_event.h"
#include "qm_unit.h"
#include "qm_participant.h"

static int g_fail;
static int g_handler_calls;
static void count_fail(const char *m) { (void)m; g_handler_calls++; }
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

#define MAXE 4096
#define CLK 4096
typedef struct Rec { QmEntry e[MAXE]; unsigned n; unsigned tagged; } Rec;
static void rec_append(void *ctx, const QmEntry *e) { Rec *r = ctx; if (r->n < MAXE) r->e[r->n++] = *e; else g_fail++; }

/* Per-clock view: 0 empty; a unit's body cycle k -> 1000 + k; an event -> 5000. Overlaps are failures. */
static void flatten(const Rec *r, int32_t *cell) {
  memset(cell, 0, CLK * sizeof *cell);
  for (unsigned i = 0; i < r->n; i++)
    for (uint64_t c = 0; c < r->e[i].length; c++) {
      uint64_t t = r->e[i].start + c;
      if (t >= CLK || cell[t]) { CHECK(0 && "overlap or out of range"); return; }
      cell[t] = r->e[i].kind >= QM_EVENT_FIRST ? 5000 : (int32_t)(1000 + r->e[i].unit_offset + c);
    }
}

/* ---- event source over a sorted array ---- */
typedef struct EvList { QmEvent *ev; unsigned n, i; } EvList;
static QmEvent *evl_peek(void *ctx, uint64_t before) { EvList *l = ctx; return l->i < l->n && l->ev[l->i].base.start < before ? &l->ev[l->i] : NULL; }
static void evl_take(void *ctx) { ((EvList *)ctx)->i++; }
static QmEventSource evl_source(EvList *l) { return (QmEventSource){ l, evl_peek, evl_take, NULL, NULL }; }

static void make_events(QmEvent *ev, const uint64_t (*pl)[2], unsigned n) {
  for (unsigned i = 0; i < n; i++) qm_event_init(&ev[i], &qm_event_default_ops, QM_EVENT_HALT_REFRESH, QM_PART_SCPU, pl[i][0], pl[i][1]);
}

/* Reference: publish one body cycle at a time. Events whose point is at the cursor go in first; no driver is used. */
static void publish_per_cycle(QmUnit *u, QmSink *s, QmEvent *ev, unsigned n) {
  unsigned i = 0;
  for (;;) {
    while (i < n && ev[i].base.start <= qm_unit_cursor(u) && !qm_unit_done(u)) qm_unit_insert(u, s, &ev[i++]);
    if (qm_unit_done(u)) break;
    qm_unit_publish_upto(u, s, qm_unit_cursor(u) + 1);
  }
}

/* The expected clock layout from the definition alone: body cycle k lands at start + k + (lengths of events whose point is <= its position). */
static void expect_layout(int32_t *cell, uint64_t start, uint64_t len, const uint64_t (*pl)[2], unsigned n) {
  memset(cell, 0, CLK * sizeof *cell);
  uint64_t t = start, k = 0; unsigned i = 0;
  while (k < len) {
    while (i < n && pl[i][0] <= t) { for (uint64_t c = 0; c < pl[i][1]; c++) cell[t++] = 5000; i++; }
    cell[t++] = (int32_t)(1000 + k++);
  }
}

static void run_split_case(const char *name, uint64_t start, uint32_t len, const uint64_t (*pl)[2], unsigned n) {
  QmEvent evA[16], evB[16]; QmDmaUnit a, b; Rec ra = {0}, rb = {0}; QmSink sa = { &ra, rec_append }, sb = { &rb, rec_append };
  make_events(evA, pl, n); make_events(evB, pl, n);
  qm_dma_init(&a, &qm_dma_default_ops, QM_UNIT_DMA_GENERAL, QM_PART_SCPU, start, 0, len, 0, 1);
  qm_dma_init(&b, &qm_dma_default_ops, QM_UNIT_DMA_GENERAL, QM_PART_SCPU, start, 0, len, 0, 1);
  EvList la = { evA, n, 0 }; QmEventSource src = evl_source(&la);
  uint64_t end = qm_publish_segmented(&a.unit, &sa, &src);
  publish_per_cycle(&b.unit, &sb, evB, n);
  static int32_t ca[CLK], cb[CLK], ce[CLK];
  flatten(&ra, ca); flatten(&rb, cb); expect_layout(ce, start, len, pl, n);
  if (memcmp(ca, cb, sizeof ca)) { fprintf(stderr, "FAIL %s: segmented != per piece\n", name); g_fail++; }
  if (memcmp(ca, ce, sizeof ca)) { fprintf(stderr, "FAIL %s: segmented != definition\n", name); g_fail++; }
  CHECK(qm_unit_done(&a.unit) && qm_unit_cursor(&a.unit) == end && end == qm_unit_end(&a.unit));
  CHECK(la.i == n || pl[la.i][0] >= end);   /* an event at or after the unit's end is not taken */
}

static void test_segmented(void) {
  const uint64_t none[1][2] = {{0, 0}};
  run_split_case("no split", 100, 40, none, 0);
  const uint64_t at0[][2] = {{100, 6}};
  run_split_case("split at 0", 100, 40, at0, 1);
  const uint64_t at1[][2] = {{101, 6}};
  run_split_case("split at 1", 100, 40, at1, 1);
  const uint64_t many[][2] = {{100, 2}, {100, 3}, {101, 5}, {110, 4}, {111, 1}, {125, 9}, {139, 7}, {200, 6}};   /* last: at/after the end, not inserted */
  run_split_case("many", 100, 40, many, 8);
  /* a point inside an inserted event's shift: the second event falls where the first pushed the rest to */
  const uint64_t shifted[][2] = {{105, 10}, {120, 3}};
  run_split_case("shifted", 100, 40, shifted, 2);
  const uint64_t len0[][2] = {{100, 3}};
  run_split_case("empty unit", 100, 0, len0, 1);
}

/* ---- an override replaces only its operation ---- */
static unsigned g_custom_pieces;
static void custom_piece(QmUnit *u, QmSink *s, uint64_t from, uint64_t to, uint64_t at) {
  QmEntry e = { at, to - from, from, 777, 0, (uint8_t)u->base.kind, u->base.producer, 0 };
  g_custom_pieces++; qm_sink_append(s, &e); u->resume_pos = (uint32_t)to;
}
static int d_describe(const QmBase *m, char *b, size_t n) { (void)m; return snprintf(b, n, " custom"); }

static void test_override(void) {
  QmUnitOps sub = qm_dma_default_ops;
  sub.piece = custom_piece;
  CHECK(sub.publish_upto == qm_dma_default_ops.publish_upto && sub.insert == qm_dma_default_ops.insert &&
        sub.resume == qm_dma_default_ops.resume && !memcmp(&sub.base, &qm_dma_default_ops.base, sizeof sub.base));
  CHECK(qm_dma_default_ops.piece == qm_dma_piece);   /* the base table is untouched */
  CHECK(sub.piece != qm_dma_default_ops.piece);

  const uint64_t pl[][2] = {{110, 4}, {120, 2}};
  QmEvent ev[2]; make_events(ev, pl, 2); EvList l = { ev, 2, 0 }; QmEventSource src = evl_source(&l);
  QmDmaUnit d; Rec r = {0}; QmSink s = { &r, rec_append };
  qm_dma_init(&d, &sub, QM_UNIT_DMA_SDD1, QM_PART_SCPU, 100, 1, 40, 0, 1);
  qm_publish_segmented(&d.unit, &s, &src);
  CHECK(g_custom_pieces == 3);   /* 3 segments, each through the override; the driver, insert and resume are the shared ones */
  static int32_t c1[CLK], c2[CLK]; flatten(&r, c1); expect_layout(c2, 100, 40, pl, 2);
  CHECK(!memcmp(c1, c2, sizeof c1));
  for (unsigned i = 0; i < r.n; i++) if (r.e[i].pos == 777) r.tagged++;
  CHECK(r.tagged == 3);

  /* overriding only describe: everything else of the base table is the same */
  QmUnitOps dd = qm_dma_default_ops; dd.base.describe = d_describe;
  CHECK(dd.piece == qm_dma_default_ops.piece && dd.base.when == qm_dma_default_ops.base.when && dd.base.place == qm_dma_default_ops.base.place);
  QmDmaUnit d2; qm_dma_init(&d2, &dd, QM_UNIT_DMA_CX4, QM_PART_CX4, 5, 0, 8, 2, 1);
  char buf[160]; qm_describe(&d2.unit.base, buf, sizeof buf);
  CHECK(strstr(buf, "start=5") && strstr(buf, "length=10") && strstr(buf, " custom"));
}

/* ---- two devices with different shape tables ---- */
typedef struct FakeTable { uint32_t cycles[8]; } FakeTable;
static uint32_t g_scratch;
static const void *fake_lookup(const void *t, uint32_t key, unsigned extras) {
  const FakeTable *ft = t; if (key >= 8) return NULL;
  g_scratch = ft->cycles[key] + extras; return &g_scratch;
}
static FakeTable tabA = {{2, 3, 4, 5, 6, 7, 8, 9}}, tabB = {{10, 20, 30, 40, 50, 60, 70, 80}};
static uint32_t fake_length(const void *t, uint32_t key, unsigned extras) { (void)extras; return ((const FakeTable *)t)->cycles[key]; }
static const QmShapeTable shA = { .name = "fakeA", .cls = QM_SHAPE_INSN, .count = 8, .hash = 0xA, .table = &tabA, .lookup = fake_lookup, .length = fake_length },
                          shB = { .name = "fakeB", .cls = QM_SHAPE_INSN, .count = 8, .hash = 0xB, .table = &tabB, .lookup = fake_lookup, .length = fake_length };
static void fake_reset(QmParticipant *p) { p->clock = 0; }
static uint64_t fake_catch_up(QmParticipant *p, uint64_t t) { p->clock = t < p->clock ? p->clock : t; return p->clock; }
static uint8_t fake_read(QmParticipant *p, uint32_t a, uint64_t at) { (void)p; (void)at; return (uint8_t)a; }
static void fake_write(QmParticipant *p, uint32_t a, uint8_t v, uint64_t at) { (void)a; (void)at; p->clock += v; }
static uint64_t fake_next(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; return what == ANN_IRQ ? now + 100 : ANNOUNCE_NEVER; }
static QmParticipantOps fake_ops;

static void shape_piece(QmUnit *u, QmSink *s, uint64_t from, uint64_t to, uint64_t at) {
  QmEntry e = { at, to - from, from, u->resume_pos, 0, (uint8_t)u->base.kind, u->base.producer, 0 };
  qm_sink_append(s, &e); u->resume_pos = (uint32_t)to;
}
/* An instruction unit that expands by the shape its device gave it: no knowledge of which device. */
static void make_insn(QmInsnUnit *i, const QmUnitOps *ops, const QmParticipant *dev, uint32_t key, uint64_t start) {
  qm_unit_init(&i->unit, ops, QM_UNIT_INSN, (QmKind)dev->base.kind, start, 0);
  qm_unit_bind_device(&i->unit, dev, QM_SHAPE_INSN, key);
  const uint32_t *n = qm_shape_lookup(i->unit.shape, i->unit.shape_key, 0);
  CHECK(n != NULL);
  qm_place(&i->unit.base, start, *n);
}

static void test_devices(void) {
  fake_ops = (QmParticipantOps){ .base = qm_base_default_ops, .reset = fake_reset, .catch_up = fake_catch_up, .read = fake_read,
                                 .write = fake_write, .next_event = fake_next };
  QmParticipant a, b; qm_part_init(&a, &fake_ops, QM_PART_SCPU); qm_part_init(&b, &fake_ops, QM_PART_SA1);
  a.shapes[QM_SHAPE_INSN] = &shA; b.shapes[QM_SHAPE_INSN] = &shB;
  CHECK(qm_shape_of(&a, QM_SHAPE_INSN) == &shA && qm_shape_of(&b, QM_SHAPE_DMA) == NULL);
  QmUnitOps ops = qm_unit_default_ops; ops.piece = shape_piece;
  QmInsnUnit ia, ib; make_insn(&ia, &ops, &a, 3, 0); make_insn(&ib, &ops, &b, 3, 0);
  CHECK(ia.unit.base.length == 5 && ib.unit.base.length == 40);   /* same key, each device's own table */
  CHECK(ia.unit.shape == &shA && ib.unit.shape == &shB && ia.unit.base.producer == QM_PART_SCPU && ib.unit.base.producer == QM_PART_SA1);
  /* segmented publication of each equals its own table's length plus the event */
  const uint64_t pl[][2] = {{2, 6}};
  for (int k = 0; k < 2; k++) {
    QmInsnUnit *iu = k ? &ib : &ia; QmEvent ev[1]; make_events(ev, pl, 1); EvList l = { ev, 1, 0 }; QmEventSource src = evl_source(&l);
    Rec r = {0}; QmSink s = { &r, rec_append };
    uint64_t end = qm_publish_segmented(&iu->unit, &s, &src);
    CHECK(end == iu->unit.base.length + 6);
  }
  /* participant ops */
  CHECK(qm_part_catch_up(&a, 500) == 500 && a.target == 500 && qm_part_frontier(&a) == 500);
  qm_part_write(&a, 0, 3, 0); CHECK(a.clock == 503 && qm_part_read(&a, 0x1234, 0) == 0x34);
  QmParticipant *both[2] = { &a, &b };
  CHECK(qm_min_next_event(both, 2, ANN_IRQ, 10) == 110 && qm_min_next_event(both, 2, 0, 10) == ANNOUNCE_NEVER);
  CHECK(!qm_part_has_irq(&a));
  const struct ChipWaitHook *const *hooks; CHECK(qm_part_waits(&a, &hooks) == 0);
  AnnounceEntry e = { .time = 7, .what = 1 }, e2 = { .time = 9 };
  CHECK(qm_inq_due(&a.input) == ANNOUNCE_NEVER && qm_inq_push(&a.input, &e) && qm_inq_push(&a.input, &e2));
  CHECK(qm_inq_due(&a.input) == 7); qm_inq_pop(&a.input); CHECK(qm_inq_due(&a.input) == 9);
}


/* ---- shapes with edges: a split lands on the first allowed edge at or after P for that event kind ---- */
#define R QM_EVENT_BIT(QM_EVENT_HALT_REFRESH)
#define H QM_EVENT_BIT(QM_EVENT_HALT_HDMA)
#define I QM_EVENT_BIT(QM_EVENT_IRQ)
static const QmEdge e0[] = {{0, R | I, 0, 0}, {5, H, 0, 0}, {9, QM_ANY_EVENT, 0, 0}, {14, R, 0, 0}};
static const QmEdge e1[] = {{0, QM_ANY_EVENT, 0, 0}, {2, R, 0, 0}};
static const QmEdge e2[] = {{0, QM_ANY_EVENT, 0, 0}, {3, H, 0, 0}};
static const QmEdge e3[] = {{1, QM_ANY_EVENT, 0, 0}};
typedef struct EdgeTable { uint32_t len[4]; const QmEdge *e[4]; unsigned n[4]; } EdgeTable;
static const EdgeTable tabE = {{20, 4, 6, 5}, {e0, e1, e2, e3}, {4, 2, 2, 1}};
static const void *edge_lookup(const void *t, uint32_t key, unsigned x) { (void)x; return key < 4 ? (const char *)t + key : NULL; }
static uint32_t edge_length(const void *t, uint32_t key, unsigned x) { (void)x; return ((const EdgeTable *)t)->len[key]; }
static const QmEdge *edge_edges(const void *t, uint32_t key, unsigned x, unsigned *n) { (void)x; *n = ((const EdgeTable *)t)->n[key]; return ((const EdgeTable *)t)->e[key]; }
static const QmShapeTable shE = { .name = "fakeE", .cls = QM_SHAPE_INSN, .count = 4, .hash = 0xE, .table = &tabE, .lookup = edge_lookup,
                                  .edges = edge_edges, .length = edge_length };

static void test_edges(void) {
  QmParticipant dev; qm_part_init(&dev, &fake_ops, QM_PART_SCPU); dev.shapes[QM_SHAPE_INSN] = &shE;
  QmUnit u; qm_unit_init(&u, &qm_unit_default_ops, QM_UNIT_INSN, QM_PART_SCPU, 100, 20);
  qm_unit_bind_device(&u, &dev, QM_SHAPE_INSN, 0);
  CHECK(qm_unit_find_edge(&u, 103, QM_EVENT_HALT_REFRESH) == 109);   /* 105 is HDMA-only */
  CHECK(qm_unit_find_edge(&u, 100, QM_EVENT_HALT_REFRESH) == 100);
  CHECK(qm_unit_find_edge(&u, 100, QM_EVENT_HALT_HDMA) == 105);
  CHECK(qm_unit_find_edge(&u, 106, QM_EVENT_HALT_HDMA) == 109);
  CHECK(qm_unit_find_edge(&u, 110, QM_EVENT_HALT_REFRESH) == 114);
  CHECK(qm_unit_find_edge(&u, 115, QM_EVENT_HALT_REFRESH) == QM_NO_EDGE);   /* no edge left before the end */
  CHECK(qm_unit_find_edge(&u, 10, QM_EVENT_IRQ) == 100);                    /* a point before the unit lands at its first allowed edge */
  CHECK(qm_unit_find_edge(&u, 101, QM_EVENT_IRQ) == 109);
  CHECK(qm_unit_find_edge(&u, 110, QM_EVENT_NMI) == QM_NO_EDGE);            /* the mask excludes the kind everywhere after 109 */
  CHECK(qm_unit_find_edge(&u, 120, QM_EVENT_HALT_REFRESH) == QM_NO_EDGE);   /* at the end: not inside */
  /* the driver: refresh due 103 lands at 109 (4 clocks), an HDMA due 106 then lands at the next HDMA edge, 109 + shift = 113 */
  QmEvent ev[2]; const uint64_t pl[][2] = {{103, 4}, {106, 2}};
  qm_event_init(&ev[0], &qm_event_default_ops, QM_EVENT_HALT_REFRESH, QM_PART_SCPU, pl[0][0], pl[0][1]);
  qm_event_init(&ev[1], &qm_event_default_ops, QM_EVENT_HALT_HDMA, QM_PART_SCPU, pl[1][0], pl[1][1]);
  EvList l = { ev, 2, 0 }; QmEventSource src = evl_source(&l); Rec r = {0}; QmSink s = { &r, rec_append };
  uint64_t end = qm_publish_segmented(&u, &s, &src);
  static int32_t c[CLK]; flatten(&r, c);
  CHECK(end == 126 && ev[0].base.start == 109 && ev[0].due == 103 && ev[1].base.start == 113 && ev[1].due == 106);
  CHECK(c[108] == 1008 && c[109] == 5000 && c[114] == 5000 && c[115] == 1009 && c[125] == 1019);
  /* publishing up to a clock that is no edge is refused in a checked build */
  QmUnit v; qm_unit_init(&v, &qm_unit_default_ops, QM_UNIT_INSN, QM_PART_SCPU, 100, 20); qm_unit_bind_device(&v, &dev, QM_SHAPE_INSN, 0);
  Rec r2 = {0}; QmSink s2 = { &r2, rec_append };
  qm_set_fail_handler(count_fail); g_handler_calls = 0;
  qm_unit_publish_upto(&v, &s2, 102); CHECK(g_handler_calls == 1);
  qm_unit_publish_upto(&v, &s2, 105); CHECK(g_handler_calls == 1);
  qm_set_fail_handler(NULL);
}

/* ---- a row with `back`: the event is seen at offset - back and lands at offset ---- */
static const QmEdge eb[] = {{4, QM_EVENT_BIT(QM_EVENT_HALT_HDMA), 4, 0}, {10, QM_EVENT_BIT(QM_EVENT_HALT_HDMA), 6, 0}};
static const QmEdge *eb_edges(const void *t, uint32_t key, unsigned x, unsigned *n) { (void)t; (void)key; (void)x; *n = 2; return eb; }
static const QmShapeTable shBk = { .name = "fakeBk", .cls = QM_SHAPE_INSN, .count = 1, .table = &tabE, .lookup = edge_lookup, .edges = eb_edges, .length = edge_length };
static void test_back(void) {
  QmParticipant dev; qm_part_init(&dev, &fake_ops, QM_PART_SCPU); dev.shapes[QM_SHAPE_INSN] = &shBk;
  QmUnit u; qm_unit_init(&u, &qm_unit_default_ops, QM_UNIT_INSN, QM_PART_SCPU, 100, 20);
  qm_unit_bind_device(&u, &dev, QM_SHAPE_INSN, 0);
  CHECK(qm_unit_find_edge(&u, 100, QM_EVENT_HALT_HDMA) == 104);   /* seen by 100 (= 104 - 4) */
  CHECK(qm_unit_find_edge(&u, 101, QM_EVENT_HALT_HDMA) == 110);   /* 101 is past the first check: the next row */
  CHECK(qm_unit_find_edge(&u, 104, QM_EVENT_HALT_HDMA) == 110);
  CHECK(qm_unit_find_edge(&u, 105, QM_EVENT_HALT_HDMA) == QM_NO_EDGE);   /* the second row's check is 104 + 0: 110 - 6 = 104 */
}

/* ---- merged block: edges composed from the members' shapes ---- */
static void test_block(void) {
  QmParticipant dev; qm_part_init(&dev, &fake_ops, QM_PART_SA1); dev.shapes[QM_SHAPE_INSN] = &shE;
  const QmBlockMember mem[3] = {{1, 0x8000, 0}, {2, 0x8002, 0}, {3, 0x8005, 0}};
  const QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, mem, 3 };
  QmEdge buf[16]; QmBlockUnit b;
  CHECK(qm_block_init(&b, &qm_block_default_ops, &dev, 1000, &def, 0, buf, 16));
  /* the concatenated member edges, offsets shifted by the lengths before them */
  QmEdge want[8]; unsigned nw = 0; uint32_t off = 0;
  for (unsigned i = 0; i < 3; i++) {
    unsigned ne; const QmEdge *e = shE.edges(shE.table, mem[i].shape_id, 0, &ne);
    for (unsigned j = 0; j < ne; j++) { want[nw].offset = off + e[j].offset; want[nw++].cut_mask = e[j].cut_mask; }
    off += shE.length(shE.table, mem[i].shape_id, 0);
  }
  CHECK(nw == 5 && b.edge_count == nw && b.unit.base.length == 15 && off == 15);
  for (unsigned i = 0; i < nw && i < b.edge_count; i++) CHECK(buf[i].offset == want[i].offset && buf[i].cut_mask == want[i].cut_mask);
  CHECK(buf[3].offset == 7 && buf[4].offset == 11);
  /* a block's table holds references only: its members carry a shape id and a pc, no offsets */
  CHECK(sizeof(QmBlockMember) == 3 * sizeof(uint32_t));
  /* it splits at the composed edges, through the shared find_edge */
  CHECK(qm_unit_find_edge(&b.unit, 1001, QM_EVENT_HALT_HDMA) == 1004 && qm_unit_find_edge(&b.unit, 1001, QM_EVENT_HALT_REFRESH) == 1002);
  CHECK(qm_unit_find_edge(&b.unit, 1005, QM_EVENT_HALT_HDMA) == 1007 && qm_unit_find_edge(&b.unit, 1012, QM_EVENT_HALT_HDMA) == QM_NO_EDGE);
  QmEvent ev; qm_event_init(&ev, &qm_event_default_ops, QM_EVENT_HALT_HDMA, QM_PART_SCPU, 1005, 3);
  EvList l = { &ev, 1, 0 }; QmEventSource src = evl_source(&l); Rec r = {0}; QmSink s = { &r, rec_append };
  CHECK(qm_publish_segmented(&b.unit, &s, &src) == 1018 && ev.base.start == 1007);
  static int32_t c[CLK]; flatten(&r, c);
  CHECK(c[1006] == 1000 + 6 && c[1007] == 5000 && c[1010] == 1007);
  /* a failing composition (unknown shape id) is refused */
  const QmBlockMember bad[1] = {{99, 0, 0}};
  const QmBlockDef baddef = { QM_BLK_RAM_IMAGE, QM_BLKV_BYTES_COMPARE, 4, bad, 1 };
  CHECK(!qm_block_init(&b, &qm_block_default_ops, &dev, 0, &baddef, 0, buf, 16));
  CHECK(!qm_block_init(&b, &qm_block_default_ops, &dev, 0, &def, 0, buf, 2));
}

/* ---- the downcast check ---- */
static void test_downcast(void) {
  qm_set_fail_handler(count_fail);
  QmInsnUnit insn; qm_unit_init(&insn.unit, &qm_unit_default_ops, QM_UNIT_INSN, QM_PART_SCPU, 0, 4);
  QmDmaUnit dma; qm_dma_init(&dma, &qm_dma_default_ops, QM_UNIT_DMA_SA1_CC, QM_PART_SA1, 0, 0, 2, 0, 1);
  QmEvent ev; qm_event_init(&ev, &qm_event_default_ops, QM_EVENT_IRQ, QM_PART_SCPU, 0, 0);
  QmParticipant p; qm_part_init(&p, &fake_ops, QM_PART_APU);
  g_handler_calls = 0;
  CHECK(QM_AS_INSN_UNIT(&insn.unit.base) == &insn && QM_AS_UNIT(&insn.unit.base) == &insn.unit);
  CHECK(QM_AS_DMA_UNIT(&dma.unit.base) == &dma && QM_AS_SA1_CC_DMA_UNIT(&dma.unit.base) == (QmSa1CcDmaUnit *)&dma);
  CHECK(QM_AS_EVENT(&ev.base) == &ev && QM_AS_PARTICIPANT(&p.base) == &p);
  CHECK(g_handler_calls == 0);
  CHECK(QM_AS_DMA_UNIT(&insn.unit.base) == NULL && g_handler_calls == 1);          /* instruction as DMA */
  CHECK(QM_AS_SDD1_DMA_UNIT(&dma.unit.base) == NULL && g_handler_calls == 2);      /* DMA variant as another variant */
  CHECK(QM_AS_PARTICIPANT(&ev.base) == NULL && g_handler_calls == 3);              /* event as chip */
  CHECK(QM_AS_EVENT(&p.base) == NULL && QM_AS_UNIT(&ev.base) == NULL && g_handler_calls == 5);
  CHECK(qm_is_dma(&dma.unit.base) && !qm_is_dma(&insn.unit.base) && qm_is_halt(&((QmEvent){ .base = { .kind = QM_EVENT_HALT_HDMA } }).base) && !qm_is_halt(&ev.base));
  qm_set_fail_handler(NULL);
}

int main(void) {
  test_segmented(); test_override(); test_devices(); test_edges(); test_back(); test_block(); test_downcast();
  if (g_fail) { fprintf(stderr, "%d failure(s)\n", g_fail); return 1; }
  puts("qm_test: ok"); return 0;
}

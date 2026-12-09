/* Concrete events: halts take their length from the device's halt shape (stubbed until generated), interrupts latch at the shape's
 * end row and call the participant, announcements publish on a channel, waits append one repeat entry. */
#include <stdio.h>
#include <string.h>
#include "core_segment.h"
#include "core_events.h"

static int g_fail, g_handler;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static void count_fail(const char *m) { (void)m; g_handler++; }

/* A test halt table (test data, not core code): key 1 -> 20 clocks, key 2 -> 40. */
static const uint32_t k_halt_len[3] = { 0, 20, 40 };
static const void *h_lookup(const void *t, uint32_t key, unsigned x) { (void)x; return key >= 1 && key <= 2 ? (const char *)t + key : NULL; }
static uint32_t h_length(const void *t, uint32_t key, unsigned x) { (void)x; return ((const uint32_t *)t)[key]; }
static const QmShapeTable k_halts = { "test-halts", QM_SHAPE_HALT, 2, 0, k_halt_len, h_lookup, NULL, h_length, NULL };

/* unit shape for the cut test: 3 cycles of 8, an HDMA row after each */
#define HD QM_EVENT_BIT(QM_EVENT_HALT_HDMA)
static const QmEdge k_e[] = { { 8, HD, 0, 0 }, { 16, HD, 0, 0 }, { 24, QM_EVENT_BIT(QM_EVENT_IRQ), 8, 0 } };
static const void *u_lookup(const void *t, uint32_t k, unsigned x) { (void)k; (void)x; return t; }
static const QmEdge *u_edges(const void *t, uint32_t k, unsigned x, unsigned *n) { (void)t; (void)k; (void)x; *n = 3; return k_e; }
static uint32_t u_length(const void *t, uint32_t k, unsigned x) { (void)t; (void)k; (void)x; return 24; }
static const QmShapeTable k_unit = { "test-unit", QM_SHAPE_INSN, 1, 0, &k_e, u_lookup, u_edges, u_length, NULL };

static uint64_t d_next(const QmParticipant *p, uint16_t w, uint64_t n) { (void)p; (void)w; (void)n; return ANNOUNCE_NEVER; }
static void d_reset(QmParticipant *p) { (void)p; }
static void d_sl(QmParticipant *p, struct SaveLoadInfo *s) { (void)p; (void)s; }
static uint64_t d_cu(QmParticipant *p, uint64_t t) { (void)p; return t; }
static uint8_t d_rd(QmParticipant *p, uint32_t a, uint64_t at) { (void)p; (void)a; (void)at; return 0; }
static void d_wr(QmParticipant *p, uint32_t a, uint8_t v, uint64_t at) { (void)p; (void)a; (void)v; (void)at; }
static const QmParticipantOps d_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, d_reset, d_sl, d_cu, d_rd, d_wr, d_next, NULL };

static void test_halt_lengths(void) {
  QmParticipant dev; qm_part_init(&dev, &d_ops, QM_PART_SCPU); dev.shapes[QM_SHAPE_HALT] = &k_halts;
  CoreHaltEvent a, b; core_halt_init(&a, QM_EVENT_HALT_HDMA, &dev, 100, 3, 1, 0); core_halt_init(&b, QM_EVENT_HALT_REFRESH, &dev, 100, 0, 2, 0);
  CHECK(qm_event_length(&a.h.ev) == 20 && qm_event_length(&b.h.ev) == 40);   /* the table's data, in two events of two kinds */
  CHECK(a.h.what == 3 && qm_is_halt(&a.h.ev.base) && a.h.ev.due == 100);
  CoreLog l; core_log_init(&l, 100); QmSink s = core_log_sink(&l);
  qm_event_apply(&a.h.ev, &s);
  CHECK(l.count == 1 && l.e[0].start == 100 && l.e[0].length == 20 && l.e[0].kind == QM_EVENT_HALT_HDMA && !(l.e[0].reserved & CORE_ENTRY_UNSHAPED));
  CHECK(core_log_frontier(&l) == 120);
  /* a device with the stub table: no length is invented */
  QmParticipant stubbed; qm_part_init(&stubbed, &d_ops, QM_PART_SCPU); stubbed.shapes[QM_SHAPE_HALT] = &core_halt_shape_stub;
  CoreHaltEvent c; core_halt_init(&c, QM_EVENT_HALT_HDMA, &stubbed, 130, 0, 1, 0);
  const uint64_t before = core_events_unshaped();
  qm_event_apply(&c.h.ev, &s);
  CHECK(qm_event_length(&c.h.ev) == 0 && core_events_unshaped() == before + 2);
  CHECK(l.count == 2 && l.e[1].length == 0 && (l.e[1].reserved & CORE_ENTRY_UNSHAPED));
  /* a device with no table at all behaves as the stub */
  QmParticipant none; qm_part_init(&none, &d_ops, QM_PART_SCPU);
  CoreHaltEvent n; core_halt_init(&n, QM_EVENT_HALT_REFRESH, &none, 0, 0, 2, 0);
  CHECK(qm_event_length(&n.h.ev) == 0);
  core_log_free(&l);
}

static unsigned g_taken; static uint64_t g_taken_at; static uint8_t g_taken_line;
static CoreLog *g_log;
static void take_cb(void *ctx, const QmInterruptEvent *irq) { (void)ctx; g_taken++; g_taken_at = core_log_frontier(g_log); g_taken_line = irq->line; }

static void test_cut_and_irq(void) {
  CoreSched sc; core_sched_init(&sc);
  QmParticipant dev; qm_part_init(&dev, &d_ops, QM_PART_SCPU); dev.shapes[QM_SHAPE_HALT] = &k_halts; dev.shapes[QM_SHAPE_INSN] = &k_unit;
  CoreLog log; core_log_init(&log, 0); g_log = &log; core_sched_add(&sc, &dev, &log);
  CoreHaltEvent h; core_halt_init(&h, QM_EVENT_HALT_HDMA, &dev, 5, 0, 1, 0);
  CoreInterruptEvent irq; core_irq_init(&irq, QM_EVENT_IRQ, QM_PART_SCPU, 10, 7, 1, take_cb, NULL);
  core_sched_schedule(&sc, &h.h.ev); core_sched_schedule(&sc, &irq.irq.ev);
  QmUnit u; qm_unit_init(&u, &qm_unit_default_ops, QM_UNIT_INSN, QM_PART_SCPU, 0, 24); qm_unit_bind_device(&u, &dev, QM_SHAPE_INSN, 0);
  /* the halt takes its length from the table: the unit ends 20 later; the irq (due 10 <= 24+20-8) is taken at the shifted end */
  const uint64_t end = core_publish_unit(&sc, &sc.member[0], &u);
  CHECK(end == 44 && h.h.ev.base.start == 8 && g_taken == 1 && g_taken_at == 44 && g_taken_line == 7);
  for (unsigned i = 0; i < log.count; i++) if (log.e[i].kind == QM_EVENT_IRQ) CHECK(0 && "an interrupt appends no entry itself");
  core_log_free(&log);
}

static void test_announce(void) {
  AnnounceChannel ch; announce_init(&ch, NULL, NULL, NULL);
  CoreAnnounceEvent e; core_announce_init(&e, QM_PART_SA1, &ch, 500, ANN_DEV_SA1, ANN_IRQ, 1);
  CoreLog l; core_log_init(&l, 0); QmSink s = core_log_sink(&l);
  qm_place(&e.a.ev.base, 512, 0);                    /* landed at a later edge than its due time */
  qm_event_apply(&e.a.ev, &s);
  AnnounceEntry out; CHECK(announce_next(&ch, ANN_IRQ, 0, &out) && out.time == 512 && out.value == 1 && out.device == ANN_DEV_SA1);
  CHECK(e.a.ev.due == 500 && qm_event_length(&e.a.ev) == 0 && l.count == 0);   /* publishing is the effect; no cycles */
  core_log_free(&l);
}

static void test_wait(void) {
  core_set_fail_handler(count_fail); g_handler = 0;
  CoreLog l; core_log_init(&l, 0); QmSink s = core_log_sink(&l);
  QmEntry pre; memset(&pre, 0, sizeof pre); pre.start = 0; pre.length = 30; core_log_append(&l, &pre);
  CoreWaitEvent w; core_wait_init(&w, QM_PART_SCPU, 30, 4000, 0x8123, 500);
  qm_event_apply(&w.w.ev, &s);
  CHECK(l.count == 2 && l.e[1].start == 30 && l.e[1].length == 4000 && l.e[1].kind == QM_EVENT_WAIT && l.e[1].arg == 500 && l.e[1].pos == 0x8123);
  CHECK(core_log_clock(&l) == 4030);                 /* the skip is an entry: it is the only way time moves */
  CoreWaitEvent late; core_wait_init(&late, QM_PART_SCPU, 100, 10, 0, 1);
  qm_event_apply(&late.w.ev, &s);                    /* starts behind the log end: the ordering check refuses it */
  CHECK(g_handler == 1 && l.count == 2);
  core_log_free(&l); core_set_fail_handler(NULL);
}

int main(void) {
  test_halt_lengths(); test_cut_and_irq(); test_announce(); test_wait();
  if (g_fail) { fprintf(stderr, "core events: %d failures\n", g_fail); return 1; }
  printf("core events: ok\n"); return 0;
}

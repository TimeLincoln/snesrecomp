/* The scheduler: next-event value == min over members and pending events; events are scheduled at their due time; the participant
 * header mirrors are derived from the one account. */
#include <stdio.h>
#include <string.h>
#include "core_sched.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

/* A stub participant with a settable horizon. */
typedef struct Stub { QmParticipant p; uint64_t horizon; } Stub;
static uint64_t stub_next(const QmParticipant *p, uint16_t what, uint64_t now) { (void)what; (void)now; return ((const Stub *)p)->horizon; }
static void stub_reset(QmParticipant *p) { (void)p; }
static void stub_saveload(QmParticipant *p, struct SaveLoadInfo *s) { (void)p; (void)s; }
static uint64_t stub_catch_up(QmParticipant *p, uint64_t t) { (void)p; return t; }
static uint8_t stub_read(QmParticipant *p, uint32_t a, uint64_t at) { (void)p; (void)a; (void)at; return 0; }
static void stub_write(QmParticipant *p, uint32_t a, uint8_t v, uint64_t at) { (void)p; (void)a; (void)v; (void)at; }
static const QmParticipantOps stub_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL },
  stub_reset, stub_saveload, stub_catch_up, stub_read, stub_write, stub_next, NULL };
static void stub_init(Stub *s, QmKind k, uint64_t horizon) { qm_part_init(&s->p, &stub_ops, k); s->horizon = horizon; }

static QmEvent *mk(QmEvent *e, uint64_t due) { qm_event_init(e, &qm_event_default_ops, QM_EVENT_HALT_REFRESH, QM_PART_SCPU, due, 40); return e; }

static void test_min(void) {
  CoreSched s; core_sched_init(&s);
  CHECK(core_sched_recompute(&s) == ANNOUNCE_NEVER);          /* nothing registered */
  Stub a, b, c; CoreLog la, lb, lc;
  stub_init(&a, QM_PART_SCPU, 500); stub_init(&b, QM_PART_SA1, 300); stub_init(&c, QM_PART_APU, ANNOUNCE_NEVER);
  core_log_init(&la, 0); core_log_init(&lb, 0); core_log_init(&lc, 0);
  CHECK(core_sched_add(&s, &a.p, &la) && core_sched_add(&s, &b.p, &lb) && core_sched_add(&s, &c.p, &lc));
  CHECK(core_sched_recompute(&s) == 300 && core_sched_next(&s) == 300 && *core_sched_next_ptr(&s) == 300);
  QmEvent e1, e2, e3; mk(&e1, 700); mk(&e2, 200); mk(&e3, 250);
  CHECK(core_sched_schedule(&s, &e1)); CHECK(core_sched_next(&s) == 300);   /* scheduling keeps `next` current */
  CHECK(core_sched_schedule(&s, &e2)); CHECK(core_sched_next(&s) == 200);
  CHECK(core_sched_schedule(&s, &e3)); CHECK(core_sched_next(&s) == 200);
  b.horizon = 100; CHECK(core_sched_recompute(&s) == 100);   /* a member's change is picked up at recompute */
  b.horizon = ANNOUNCE_NEVER; a.horizon = ANNOUNCE_NEVER;
  CHECK(core_sched_recompute(&s) == 200);                    /* only pending events remain */
  /* exhaustive over small horizon sets: next == min of the set */
  for (unsigned m = 0; m < 64; m++) {
    CoreSched t; core_sched_init(&t); Stub st[3]; CoreLog lg[3]; QmEvent ev[3]; uint64_t want = ANNOUNCE_NEVER;
    for (unsigned i = 0; i < 3; i++) {
      const uint64_t h = (m >> i) & 1 ? 1000 + 37 * i + m : ANNOUNCE_NEVER;
      stub_init(&st[i], (QmKind)(QM_PART_SCPU + i), h); core_log_init(&lg[i], 0); core_sched_add(&t, &st[i].p, &lg[i]);
      if (h < want) want = h;
      if ((m >> (3 + i)) & 1) { const uint64_t d = 900 + 53 * i + m; core_sched_schedule(&t, mk(&ev[i], d)); if (d < want) want = d; }
    }
    CHECK(core_sched_recompute(&t) == want);
    for (unsigned i = 0; i < 3; i++) core_log_free(&lg[i]);
  }
  /* a participant that cannot say (0) pulls next to now */
  a.horizon = 0; la.acct.end = 640;
  CHECK(core_sched_now(&s) == 640 && core_sched_recompute(&s) == 200);   /* now (640) is later than the pending 200 */
  { CoreSched t; core_sched_init(&t); core_sched_add(&t, &a.p, &la); CHECK(core_sched_recompute(&t) == 640); }   /* unknown = now */
  core_log_free(&la); core_log_free(&lb); core_log_free(&lc);
}

static void test_events_at_due(void) {
  CoreSched s; core_sched_init(&s);
  QmEvent e[4]; mk(&e[0], 50); mk(&e[1], 30); mk(&e[2], 30); mk(&e[3], 90);
  for (unsigned i = 0; i < 4; i++) core_sched_schedule(&s, &e[i]);
  CHECK(e[1].base.start == 30 && e[1].due == 30);
  QmEventSource src = core_sched_source(&s);
  CHECK(src.peek(src.ctx, 30) == NULL);                       /* strictly before */
  QmEvent *p = src.peek(src.ctx, 100);
  CHECK(p == &e[1]); src.take(src.ctx);                       /* equal due times keep schedule order */
  CHECK(src.peek(src.ctx, 100) == &e[2]); src.take(src.ctx);
  CHECK(core_sched_next(&s) == 50);                           /* taking updates `next` */
  CHECK(src.peek(src.ctx, 100) == &e[0]); src.take(src.ctx);
  CHECK(src.peek(src.ctx, 90) == NULL);
  CHECK(src.peek(src.ctx, 91) == &e[3]); src.take(src.ctx);
  CHECK(core_sched_next(&s) == ANNOUNCE_NEVER);
  /* queue full */
  QmEvent many[CORE_MAX_EVENTS + 1];
  for (unsigned i = 0; i < CORE_MAX_EVENTS; i++) CHECK(core_sched_schedule(&s, mk(&many[i], 10 + i)));
  CHECK(!core_sched_schedule(&s, mk(&many[CORE_MAX_EVENTS], 5)));
}

static void test_pull_and_mirror(void) {
  CoreSched s; core_sched_init(&s);
  Stub a; CoreLog la; stub_init(&a, QM_PART_SCPU, 1000); core_log_init(&la, 0); core_sched_add(&s, &a.p, &la);
  core_sched_recompute(&s); CHECK(core_sched_next(&s) == 1000);
  QmEntry en; memset(&en, 0, sizeof en); en.start = 0; en.length = 60; core_log_append(&la, &en);
  core_sched_pull(&s, core_sched_now(&s));                   /* a mode change pulls next to now: the next compare fires */
  CHECK(core_sched_next(&s) == 60);
  core_part_sync(&a.p, &la);
  CHECK(a.p.clock == 60 && qm_part_frontier(&a.p) == 60 && a.p.base.length == 60);
  QmUnit u; qm_unit_init(&u, &qm_unit_default_ops, QM_UNIT_INSN, QM_PART_SCPU, 60, 30);
  core_log_set_inflight(&la, &u); core_part_sync(&a.p, &la);
  CHECK(a.p.clock == 90 && qm_part_frontier(&a.p) == 60);   /* clock leads the frontier only by the held unit rest */
  core_log_free(&la);
}

int main(void) {
  test_min(); test_events_at_due(); test_pull_and_mirror();
  if (g_fail) { fprintf(stderr, "core sched: %d failures\n", g_fail); return 1; }
  printf("core sched: ok\n"); return 0;
}

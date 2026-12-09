/* The core log: one append point per producer, ordering check, cursors, and the ONE time account. */
#include <stdio.h>
#include <string.h>
#include "core_log.h"

static int g_fail, g_handler;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static void count_fail(const char *m) { (void)m; g_handler++; }

static QmEntry ent(uint64_t s, uint64_t l) { QmEntry e; memset(&e, 0, sizeof e); e.start = s; e.length = l; e.kind = QM_UNIT_INSN; e.arg = (uint32_t)s; return e; }

static void test_append_and_frontier(void) {
  CoreLog l; core_log_init(&l, 100);
  CHECK(core_log_frontier(&l) == 100 && core_log_clock(&l) == 100);
  QmEntry a = ent(100, 8), b = ent(108, 6);
  CHECK(core_log_append(&l, &a) && core_log_append(&l, &b));
  CHECK(core_log_frontier(&l) == 114 && core_log_clock(&l) == 114 && core_log_count(&l) == 2);
  QmSink s = core_log_sink(&l); QmEntry c = ent(114, 6); qm_sink_append(&s, &c);
  CHECK(core_log_frontier(&l) == 120);
  core_log_free(&l);
}

static void test_ordering(void) {
  core_set_fail_handler(count_fail); g_handler = 0;
  CoreLog l; core_log_init(&l, 0);
  QmEntry a = ent(0, 10), back = ent(5, 3), gap = ent(14, 2);
  CHECK(core_log_append(&l, &a));
  CHECK(!core_log_append(&l, &back));                  /* overlaps the previous entry: out of order */
  CHECK(g_handler == 1 && l.violations == 1 && core_log_count(&l) == 1 && core_log_frontier(&l) == 10);   /* refused, nothing moved */
  CHECK(core_log_append(&l, &gap) && core_log_frontier(&l) == 16);   /* a gap is idle time, allowed */
  core_log_free(&l); core_set_fail_handler(NULL);
}

static void test_cursors(void) {
  CoreLog l; core_log_init(&l, 0);
  CoreCursor c1, c2; core_cursor_attach(&c1, &l); core_cursor_attach(&c2, &l);
  QmEntry o;
  CHECK(!core_cursor_next(&c1, &o));                   /* nothing yet */
  for (unsigned i = 0; i < 5; i++) { QmEntry e = ent(i * 4, 4); core_log_append(&l, &e); }
  CHECK(core_cursor_next(&c1, &o) && o.start == 0 && core_cursor_time(&c1) == 4);
  CHECK(core_cursor_peek(&c1, &o) && o.start == 4);    /* peek does not consume */
  CHECK(core_cursor_next(&c1, &o) && o.start == 4);
  CHECK(core_cursor_next(&c2, &o) && o.start == 0);    /* independent cursors */
  CHECK(core_log_trim(&l) == 1);                       /* c2 consumed 1, c1 consumed 2: only entry 0 is dropped */
  CHECK(core_cursor_next(&c2, &o) && o.start == 4 && core_cursor_next(&c2, &o) && o.start == 8);
  CHECK(core_log_trim(&l) == 1 && core_log_count(&l) == 5);   /* total appended stays */
  core_cursor_detach(&c2);
  while (core_cursor_next(&c1, &o)) {}
  CHECK(core_cursor_time(&c1) == 20 && core_log_trim(&l) == 3);
  core_cursor_detach(&c1); core_log_free(&l);
}

/* A consumer never reads past the frontier: an entry of an in-flight unit is not in the log until it is published. */
static void test_one_account(void) {
  CoreLog l; core_log_init(&l, 0);
  QmUnit u; qm_unit_init(&u, &qm_unit_default_ops, QM_UNIT_INSN, QM_PART_SCPU, 0, 24);
  QmEntry a = ent(0, 8); core_log_append(&l, &a);
  core_log_set_inflight(&l, &u);                       /* unit [0,24) published only up to 8: the rest is held */
  CHECK(core_log_frontier(&l) == 8 && core_log_clock(&l) == 24);   /* clock derived from the unit's record, not a separate counter */
  u.inserted = 12;                                     /* an event shifts the held rest: the clock follows with no second update */
  CHECK(core_log_clock(&l) == 36 && core_log_frontier(&l) == 8);
  core_log_set_inflight(&l, NULL);
  CHECK(core_log_clock(&l) == 8);                      /* nothing held: clock == frontier */
  core_log_free(&l);
}

int main(void) {
  test_append_and_frontier(); test_ordering(); test_cursors(); test_one_account();
  if (g_fail) { fprintf(stderr, "core log: %d failures\n", g_fail); return 1; }
  printf("core log: ok\n"); return 0;
}

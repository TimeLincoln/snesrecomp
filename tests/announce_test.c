#include "announce.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t g_t;
static uint64_t run(void *dev, uint64_t limit) {   /* a device that changes `what` 1 every 10 clocks */
  AnnounceChannel *ch = dev;
  uint64_t next = (g_t / 10 + 1) * 10;
  if (next > limit) { g_t = limit; return limit; }
  g_t = next;
  announce_publish(ch, 1, 1, (uint32_t)(next / 10), next);
  return next;
}
static uint64_t horizon(void *dev, uint16_t what, uint64_t now) { (void)dev; (void)what; return now; }
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

/* ---- the chip -> S-CPU link: addressed entries, consumption model ---- */
static void test_link(void) {
  static AnnounceChannel l;
  AnnounceEntry e;
  memset(&l, 0, sizeof l);
  /* order and addressee: a raise at 100 and an ack are two entries; consuming at 99 takes nothing, at 100 the raise only */
  announce_publish_level(&l, 1, ANN_IRQ, 1, 100);
  announce_publish_ack(&l, 1, 120, false, 500);
  CHECK(l.count == 2 && announce_irq_due(&l) == 100);
  CHECK(announce_consume_level(&l, 99) == 0 && l.count == 2);        /* not due: the line is still low at the consumer */
  CHECK(announce_consume_level(&l, 100) == 1 && l.count == 1);       /* consumed at its time, the ack is not an IRQ entry */
  CHECK(l.wire == 1 && announce_irq_due(&l) == ANNOUNCE_NEVER);
  /* ack contents: frontier, how, horizon; taking it removes it; a second take finds none */
  CHECK(announce_take_ack(&l, &e) && e.time == 120 && e.what == ANN_ACK && e.value == 0 && e.aux == 500);
  CHECK(!announce_take_ack(&l, &e) && l.count == 0);
  announce_publish_ack(&l, 1, 130, true, ANNOUNCE_NEVER);
  CHECK(announce_take_ack(&l, &e) && e.value == 1 && e.aux == ANNOUNCE_NEVER);   /* diverted */
  /* an ack the caller did not take is superseded: one is held at most */
  for (unsigned i = 0; i < 1000; i++) announce_publish_ack(&l, 1, 200 + i, false, 0);
  CHECK(l.count == 1 && l.e[l.head].time == 1199);
  /* a repeat of the level is no entry; a pulse nobody consumed is cut (returns to the consumer's level) */
  announce_restart(&l, 0, 1000);
  announce_publish_level(&l, 1, ANN_IRQ, 0, 1001);                   /* no change */
  CHECK(l.count == 0);
  announce_publish_level(&l, 1, ANN_IRQ, 1, 1002);
  announce_publish_level(&l, 1, ANN_IRQ, 1, 1003);                   /* repeat */
  CHECK(l.count == 1 && announce_irq_due(&l) == 1002);
  announce_publish_level(&l, 1, ANN_IRQ, 0, 1004);                   /* back to the consumer's level: the pulse is cut (a pop) */
  CHECK(l.count == 0 && announce_irq_due(&l) == ANNOUNCE_NEVER);
  /* a pulse that was consumed is not cut: rise, consume, fall -> a second entry at its time, in order */
  announce_publish_level(&l, 1, ANN_IRQ, 1, 1010);
  CHECK(announce_consume_level(&l, 1010) == 1);
  announce_publish_level(&l, 1, ANN_IRQ, 0, 1005);                   /* earlier than the last: raised to start order */
  CHECK(l.count == 1 && l.e[l.head].time == 1010 && announce_consume_level(&l, 1010) == 0);
  /* a ring is never overrun by a line and acks, whatever the S-CPU does: alternate 100000 times with no consumption of the line */
  announce_restart(&l, 0, 0);
  for (unsigned i = 0; i < 100000; i++) { announce_publish_level(&l, 1, ANN_IRQ, i & 1, i); announce_publish_ack(&l, 1, i, false, 0); }
  CHECK(l.count <= 2);
  /* restart: nothing survives, the wire is the level given (a state load derives it from the chip) */
  announce_restart(&l, 1, 5000);
  CHECK(l.count == 0 && l.wire == 1 && l.frontier == 5000);
  announce_publish_level(&l, 1, ANN_IRQ, 0, 5001);
  CHECK(announce_consume_level(&l, 5001) == 0);
  /* a full ring aborts on a direct publish (existing rule) and the link's own entries never reach it: space is untouched by acks */
  announce_restart(&l, 0, 0);
  CHECK(announce_space(&l) == ANNOUNCE_RING);
}
int main(void) {
  static AnnounceChannel ch;
  announce_init(&ch, &ch, run, horizon);
  /* run to the next change only */
  CHECK(announce_run_to(&ch, 1000) == 10);
  AnnounceEntry e;
  CHECK(announce_next(&ch, 1, 0, &e) && e.time == 10 && e.value == 1);
  CHECK(announce_quiet_until(&ch, 1, 0) == 10);                 /* announced change bounds the horizon */
  /* fill the ring: run_to stops, nothing is lost */
  for (unsigned i = 0; i < 200; i++) announce_run_to(&ch, 100000);
  CHECK(announce_space(&ch) == 0 && ch.count == ANNOUNCE_RING);
  CHECK(announce_run_to(&ch, 100000) == ch.frontier);           /* full: does not run */
  CHECK(ch.e[ch.head].time == 10);                              /* the oldest is still there */
  for (uint32_t i = 0; i < ANNOUNCE_RING; i++) CHECK(ch.e[(ch.head + i) % ANNOUNCE_RING].value == i + 1);   /* no gap */
  announce_trim(&ch, 30);
  CHECK(announce_space(&ch) == 2);
  CHECK(announce_run_to(&ch, 100000) > 640);                    /* runs again once trimmed */
  test_link();
  puts("announce_test ok");
  return 0;
}

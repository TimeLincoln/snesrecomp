#include "announce.h"
#include <stdio.h>
#include <stdlib.h>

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
  puts("announce_test ok");
  return 0;
}

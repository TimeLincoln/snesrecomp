/* The release-build desync counters (snes/desync.h): the per-cycle bus append carries no order compare in a release
 * build (0.4-0.8% of the instructions on the coprocessor boards; check builds count it, see timing_audit_test); the anticipated fetch
 * (one per instruction) does, on the full and the lean path, and counts a start before the latest entry; an
 * in-order log counts nothing, and a refresh inside a stretch logged past it counts nothing. Built WITHOUT the check (-DNDEBUG): that is the point. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <string.h>

#include "snes/cart.h"
#include "snes/cpu_log.h"
#include "snes/desync.h"
#include "snes/snes.h"
#include "cart_coprocessor_stubs.h"

void sa1_reset(Sa1 *s) { (void)s; }
void superfx_reset(SuperFx *f) { (void)f; }
void cx4_reset(Cx4 *c) { (void)c; }
void dsp1_reset(Dsp1 *d) { (void)d; }
void sdd1_reset(Sdd1 *d) { (void)d; }

static int g_failures;
static void check(int cond, const char *what) {
  if (!cond) { fprintf(stderr, "FAIL: %s\n", what); g_failures++; }
}

int main(void) {
#if CPU_LOG_CHECK
  puts("desync_counter_test: skipped (check build)");
  return 0;
#else
  for (int lean = 0; lean < 2; lean++) {
    static Cart cart;
    memset(&cart, 0, sizeof cart);
    cart.noteCpuCycle = cart_note_cpu_cycle;
    cart.logLean = (uint8_t)lean;
    memset(g_desync, 0, sizeof g_desync);
    cpu_log_append(&cart, 1000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
    cpu_log_append(&cart, 1008, 8, 0x008001, SA1_CPU_CYCLE_BUS);
    cpu_log_append(&cart, 1016, 40, 0x008001, SA1_CPU_CYCLE_DMA);
    check(g_desync[DESYNC_LOG_ORDER] == 0, "an in-order log counts nothing");
    cpu_log_append(&cart, 1020, 40, 0x008001, SA1_CPU_CYCLE_REFRESH);   /* clamped by the full path, ignored by the lean one */
    check(g_desync[DESYNC_LOG_ORDER] == 0, "a refresh inside a logged stretch is not a disagreement");
    cpu_log_append(&cart, 1012, 8, 0x008002, SA1_CPU_CYCLE_BUS);   /* starts before the latest entry: not compared in a release build */
    check(g_desync[DESYNC_LOG_ORDER] == 0, "a release build does not compare the per-cycle bus append (check builds count it: timing_audit_test)");
    cpu_log_append(&cart, 1030, 8, 0x008003, SA1_CPU_CYCLE_NEXT);   /* the anticipated fetch, started before the latest entry */
    cpu_log_append(&cart, 1010, 8, 0x008003, SA1_CPU_CYCLE_NEXT);
    check(g_desync[DESYNC_LOG_ORDER] == 1, lean ? "lean: an anticipated fetch before the latest entry is counted" : "full: an anticipated fetch before the latest entry is counted");
    cpu_log_append(&cart, 2000, 8, 0x008003, SA1_CPU_CYCLE_BUS);
    check(g_desync[DESYNC_LOG_ORDER] == 1, "the log goes on in order after it");
  }
  /* the poll probe: repeated reads of one address are poll-like (all but the first), a write or another address breaks the run */
  memset(g_desync_poll, 0, sizeof g_desync_poll);
  for (int i = 0; i < 4; i++) desync_poll_catchup(1, 0x007f5e, 0);
  check(g_desync_poll[1].catchups == 4 && g_desync_poll[1].poll == 3, "four reads of one address: three poll-like");
  desync_poll_catchup(1, 0x007f40, 1);
  desync_poll_catchup(1, 0x007f5e, 0);
  desync_poll_catchup(1, 0x007f5f, 0);
  check(g_desync_poll[1].poll == 3, "a write and a read of another address do not continue the run");
  check(g_desync_poll[0].catchups == 0, "the other chips are separate");
  { uint64_t n = 0; for (int i = 0; i < DESYNC_SITES; i++) n += g_desync_poll[1].site[i].n; check(n == 3, "the sites hold the poll-like catch-ups"); }
  if (g_failures) return 1;
  puts("desync_counter_test ok");
  return 0;
#endif
}

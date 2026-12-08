/* The release-build desync counters (snes/desync.h): an append that starts before the latest entry is counted in release builds, on
 * the full path and on the lean one, an in-order log counts nothing, and a refresh that falls inside a stretch logged past it (clamped,
 * not a disagreement) counts nothing. Built WITHOUT the check (-DNDEBUG): that is the point. */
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
    cpu_log_append(&cart, 1012, 8, 0x008002, SA1_CPU_CYCLE_BUS);   /* starts before the latest entry */
    check(g_desync[DESYNC_LOG_ORDER] == 1, lean ? "lean: an out-of-order append is counted" : "full: an out-of-order append is counted");
    cpu_log_append(&cart, 2000, 8, 0x008003, SA1_CPU_CYCLE_BUS);
    check(g_desync[DESYNC_LOG_ORDER] == 1, "the log goes on in order after it");
  }
  if (g_failures) return 1;
  puts("desync_counter_test ok");
  return 0;
#endif
}

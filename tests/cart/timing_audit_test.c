/* Audit mode (snes/desync.h, SNESRECOMP_TIMING_AUDIT=1, check builds): a log disagreement is counted and the run goes on instead of
 * aborting; the clock-ahead check counts too. Built WITH the check (-DSNESRECOMP_LOG_CHECK=1). */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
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
  setenv("SNESRECOMP_TIMING_AUDIT", "1", 1);
  setenv("SNESRECOMP_TIMING_AUDIT_N", "2", 1);
  static Cart cart;
  memset(&cart, 0, sizeof cart);
  cart.noteCpuCycle = cart_note_cpu_cycle;
  cpu_log_append(&cart, 1000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  for (int i = 0; i < 5; i++) cpu_log_append(&cart, 900 - i, 8, 0x008001, SA1_CPU_CYCLE_BUS);   /* each starts before the latest: no abort */
  check(g_desync[DESYNC_LOG_ORDER] == 5, "five out-of-order appends are counted and none aborts");
  check(g_desync_reports[DESYNC_LOG_ORDER] == 5, "every report is counted, the first two printed");
  check(!cpu_log_check_clock(&cart, 5000, 0) && g_desync_reports[DESYNC_LOG_AHEAD] == 1, "a clock ahead of the log is a counted report");
  if (g_failures) return 1;
  puts("timing_audit_test ok");
  return 0;
}

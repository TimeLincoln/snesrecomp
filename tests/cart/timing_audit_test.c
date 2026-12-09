/* Audit mode (snes/desync.h, SNESRECOMP_TIMING_AUDIT=1, check builds): a log disagreement is counted and the run goes on instead of
 * aborting; the clock-ahead check counts too. Built WITH the check (-DSNESRECOMP_LOG_CHECK=1). */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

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
  char path[256];
  snprintf(path, sizeof path, "/tmp/timing_audit_test.%ld", (long)getpid());
  setenv("SNESRECOMP_TIMING_AUDIT", path, 1);
  setenv("SNESRECOMP_TIMING_AUDIT_N", "2", 1);
  static Cart cart;
  memset(&cart, 0, sizeof cart);
  cart.noteCpuCycle = cart_note_cpu_cycle;
  cpu_log_append(&cart, 1000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  for (int i = 0; i < 5; i++) cpu_log_append(&cart, 900 - i, 8, 0x008001, SA1_CPU_CYCLE_BUS);   /* each starts before the latest: no abort */
  check(g_desync[DESYNC_LOG_ORDER] == 5, "five out-of-order appends are counted and none aborts");
  check(g_desync_reports[DESYNC_LOG_ORDER] == 5, "every report is counted, the first two printed");
  check(!cpu_log_check_clock(&cart, 5000, 0) && g_desync_reports[DESYNC_LOG_AHEAD] == 1, "a clock ahead of the log is a counted report");
  /* halt placement: a halt published at its scheduled cycle is counted, one published elsewhere is counted as moved and reported */
  desync_halt_place(HALT_HDMA_EDGE, BOARD_SA1, 5000, 5000);
  desync_halt_place(HALT_HDMA_EDGE, BOARD_SA1, 5000, 5016);
  desync_halt_place(HALT_REFRESH, BOARD_PLAIN, 7000, 7004);
  check(g_halt_total[HALT_HDMA_EDGE][BOARD_SA1] == 2 && g_halt_moved[HALT_HDMA_EDGE][BOARD_SA1] == 1, "a halt published away from its scheduled cycle is counted as moved");
  check(g_halt_moved[HALT_REFRESH][BOARD_PLAIN] == 1 && g_halt_moved[HALT_DMA][BOARD_PLAIN] == 0, "halt counts are per kind and board class");
  /* a request inside a general DMA is scheduled in the log's time: the beam's clock plus the DMA's lead and the refreshes its slots crossed */
  check(desync_request_log_time(1000, 1, 30, 80) == 1110 && desync_request_log_time(1000, 0, 30, 80) == 1000,
        "a request inside a DMA is scheduled at the beam clock plus the lead and the refresh shift, one outside at the beam clock");
  /* a refresh published at the end of the cycle its point falls in is on its cycle: at the point or up to a cycle (12 clocks) after it;
   * before it, or more than a cycle after it, is moved */
  desync_halt_place_within(HALT_REFRESH, BOARD_SDD1, 9000, 9000, DESYNC_LONGEST_CYCLE);
  desync_halt_place_within(HALT_REFRESH, BOARD_SDD1, 9000, 9005, DESYNC_LONGEST_CYCLE);
  desync_halt_place_within(HALT_REFRESH, BOARD_SDD1, 9000, 9012, DESYNC_LONGEST_CYCLE);
  desync_halt_place_within(HALT_REFRESH, BOARD_SDD1, 9000, 9013, DESYNC_LONGEST_CYCLE);
  desync_halt_place_within(HALT_REFRESH, BOARD_SDD1, 9000, 8999, DESYNC_LONGEST_CYCLE);
  check(g_halt_total[HALT_REFRESH][BOARD_SDD1] == 5 && g_halt_moved[HALT_REFRESH][BOARD_SDD1] == 2,
        "a refresh at the end of the cycle its point falls in is not counted as moved");
  /* the report file is one for every translation unit: a line this unit writes must not truncate what cart.c wrote */
  fprintf(desync_audit_file(), "MARK from the test unit\n");
  fflush(NULL);
  {
    char name[300], line[512]; int cpulog = 0, mark = 0;
    snprintf(name, sizeof name, "%s.%ld", path, (long)getpid());
    FILE *f = fopen(name, "r");
    while (f && fgets(line, sizeof line, f)) { cpulog += strncmp(line, "CPULOG:", 7) == 0; mark += strncmp(line, "MARK", 4) == 0; }
    if (f) fclose(f);
    remove(name);
    check(cpulog >= 2 && mark == 1, "reports of two translation units land in one file");
  }
  if (g_failures) return 1;
  puts("timing_audit_test ok");
  return 0;
}

/* The lean append of boards where no consumer keeps history (cpu_log.h): the frontier, the latest start and the access time are what
 * the full path leaves, for every kind, the anticipated fetch and its confirmation included. Built WITHOUT the order check (release:
 * -DNDEBUG), because the check builds take the full path for every producer. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/cart.h"
#include "snes/cpu_log.h"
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
  puts("cpu_log_lean_test: skipped (check build)");
  return 0;
#else
  /* A board where no consumer keeps history appends by moving the frontier only (cpu_log.h, lean path): the frontier, the latest
   * start and the access time are what the full path leaves, for every kind, the anticipated fetch and its confirmation included. */
  {
    static Cart lean, full;
    memset(&lean, 0, sizeof lean); memset(&full, 0, sizeof full);
    lean.noteCpuCycle = full.noteCpuCycle = cart_note_cpu_cycle;
    lean.logLean = 1;
    uint64_t t = 400;
    static const int kinds[] = { SA1_CPU_CYCLE_BUS, SA1_CPU_CYCLE_REFRESH, SA1_CPU_CYCLE_DMA, SA1_CPU_CYCLE_NEXT, SA1_CPU_CYCLE_HALT,
                                 SA1_CPU_CYCLE_IDLE, SA1_CPU_CYCLE_IDLE_END, SA1_CPU_CYCLE_BUS };
    for (unsigned i = 0; i < 64; i++) {
      const int kind = kinds[i % (sizeof kinds / sizeof *kinds)];
      const uint32_t len = (i % 9 == 8) ? 0 : 6 + (i % 3) * 2;
      cpu_log_append(&lean, t, len, 0x008000 + i, kind);
      cpu_log_append(&full, t, len, 0x008000 + i, kind);
      check(lean.logEnd == full.logEnd && lean.logLastStart == full.logLastStart && lean.logAccessStart == full.logAccessStart,
            "the lean append leaves the frontier, the latest start and the access time of the full path");
      t += len;
    }
    cpu_log_append(&lean, t, 8, 0x008100, SA1_CPU_CYCLE_NEXT); cpu_log_append(&full, t, 8, 0x008100, SA1_CPU_CYCLE_NEXT);
    cpu_log_append(&lean, t, 8, 0x008100, SA1_CPU_CYCLE_BUS); cpu_log_append(&full, t, 8, 0x008100, SA1_CPU_CYCLE_BUS);
    check(lean.logEnd == full.logEnd && lean.logAccessStart == full.logAccessStart && cpu_log_access_time(&lean) == t,
          "the confirmed anticipated fetch is the access on both paths");
  }
  if (g_failures) { fprintf(stderr, "%d failure(s)\n", g_failures); return 1; }
  puts("cpu_log_lean_test: PASS");
  return 0;
#endif
}

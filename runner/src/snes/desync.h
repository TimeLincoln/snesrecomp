/* Desync counters: every disagreement between the clock, the S-CPU's bus-time log and the interpreter's queue that the check
 * builds assert on, counted in release builds too. The count is one increment on the branch that is already failing, so a run
 * that agrees pays nothing. The exit line (common_cpu_infra.c) prints the nonzero kinds as "desync":{"name":n,...}; the
 * catch-up counters are not disagreements, they are printed as "catchup_empty" and "catchup_noop".
 *
 * The array is a weak definition in every translation unit that includes this header (the linker keeps one), so a test or
 * a chip model that is linked without the rest of the runtime needs no extra object. */
#ifndef SNESRECOMP_DESYNC_H
#define SNESRECOMP_DESYNC_H

#include <stdint.h>

enum DesyncKind {
  DESYNC_LOG_ORDER,        /* an append that starts before the latest entry (cart.c, cpu_log_admit; also the lean append) */
  DESYNC_LOG_AHEAD,        /* the clock at an instruction's publish is past the end of the log (the interpreter's session end) */
  DESYNC_QUEUE_MISMATCH,   /* a cycle the interpreter made differs from the entry published for the instruction */
  DESYNC_QUEUE_PREFIX,     /* a compiled instruction's published prefix differs from its record's expansion */
  DESYNC_SA1_UNORDERED,    /* the SA-1's ring: a cycle logged that starts before the one before it */
  DESYNC_SA1_OVERLAP,      /* the SA-1's ring: a cycle logged that starts before the one before it ended */
  DESYNC_KINDS,
  DESYNC_CATCHUP_EMPTY = DESYNC_KINDS,   /* sa1_catch_up called with nothing deferred */
  DESYNC_CATCHUP_NOOP,                   /* sa1_catch_up of deferred calls that moved the SA-1 nowhere (already at the clock) */
  DESYNC_N
};

__attribute__((weak)) uint64_t g_desync[DESYNC_N];

static inline void desync_note(enum DesyncKind k) { g_desync[k]++; }

static inline void desync_note_if(enum DesyncKind k, int cond) { g_desync[k] += cond != 0; }

static inline const char *desync_name(int k) {
  static const char *const names[DESYNC_N] = {"log_order", "log_ahead", "queue_mismatch", "queue_prefix", "sa1_unordered", "sa1_overlap",
                                              "catchup_empty", "catchup_noop"};
  return names[k];
}

#endif

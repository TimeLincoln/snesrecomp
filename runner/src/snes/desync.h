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
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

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

/* Check builds (the same condition as cpu_log.h's CPU_LOG_CHECK) */
#if defined(SNESRECOMP_LOG_CHECK) || !defined(NDEBUG)
#define DESYNC_CHECK_BUILD 1
#else
#define DESYNC_CHECK_BUILD 0
#endif

/* Audit mode (check builds, SNESRECOMP_TIMING_AUDIT=1): a failing check counts and goes on instead of aborting, and the first
 * SNESRECOMP_TIMING_AUDIT_N (default 20) reports of each kind are printed with their context (both clocks, the log tail, the
 * interpreter's pc, the tier, the call path: rtl_timing_audit_context). One run then lists everything. */
__attribute__((weak)) uint64_t g_desync_reports[DESYNC_KINDS];
static inline int desync_audit(void) {
  static int on = -1;
  if (on < 0) on = getenv("SNESRECOMP_TIMING_AUDIT") != NULL;
  return on;
}
/* Where the reports go: stderr, or with SNESRECOMP_TIMING_AUDIT=<path> the file <path>.<pid> (a header line names the run's save
 * directory, ref and tier switches), so a gate's filtered run log does not lose their context. */
static inline FILE *desync_audit_file(void) {
  static FILE *f;
  if (f) return f;
  const char *e = getenv("SNESRECOMP_TIMING_AUDIT");
  if (!e || !*e || (e[0] == '1' && !e[1])) return stderr;
  char name[1024];
  snprintf(name, sizeof name, "%s.%ld", e, (long)getpid());
  f = fopen(name, "w");
  if (!f) return stderr;
  const char *sd = getenv("SNESRECOMP_SAVE_DIR"), *rf = getenv("SNESRECOMP_TIMING_REF"), *lb = getenv("SNESRECOMP_LLE_BOUNCE"),
             *sc = getenv("SNESRECOMP_SA1_COMPILED");
  fprintf(f, "RUN save_dir=%s ref=%s lle_bounce=%s sa1_compiled=%s\n", sd ? sd : "-", rf ? rf : "-", lb ? lb : "-", sc ? sc : "-");
  setvbuf(f, NULL, _IOLBF, 0);
  return f;
}
/* Whether this report of `k` is printed (audit mode only); counts it. */
static inline int desync_audit_report(enum DesyncKind k) {
  static unsigned limit;
  if (!desync_audit()) return 0;
  if (!limit) { const char *e = getenv("SNESRECOMP_TIMING_AUDIT_N"); limit = e && atoi(e) > 0 ? (unsigned)atoi(e) : 20u; }
  return g_desync_reports[k]++ < limit;
}
/* Both clocks, the log tail, the interpreter's pc and tier, the call path (common_cpu_infra.c; absent where a test links without it). */
extern void rtl_timing_audit_context(FILE *out, const char *kind) __attribute__((weak));

static inline void desync_note(enum DesyncKind k) { g_desync[k]++; }

static inline void desync_note_if(enum DesyncKind k, int cond) { g_desync[k] += cond != 0; }

static inline const char *desync_name(int k) {
  static const char *const names[DESYNC_N] = {"log_order", "log_ahead", "queue_mismatch", "queue_prefix", "sa1_unordered", "sa1_overlap",
                                              "catchup_empty", "catchup_noop"};
  return names[k];
}

#endif

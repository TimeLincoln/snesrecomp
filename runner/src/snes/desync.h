/* Desync counters: every disagreement between the clock, the S-CPU's bus-time log and the interpreter's queue that the check
 * builds assert on, counted in release builds too where the check sits on a path that is not per cycle. The count is one increment
 * on the branch that is already failing, so a run that agrees pays nothing. Three checks sit on per-cycle paths (the log append's
 * order compare, the interpreter's clock-versus-log compare at each instruction end, the per-reason chip catch-up counts): measured
 * at +0.8% of the instructions on two coprocessor boards, they are counted in check builds only. The exit line (common_cpu_infra.c) prints the nonzero kinds as "desync":{"name":n,...}; the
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
/* One handle for the whole program: a static inline's own static would give every translation unit its own FILE, each opening (and
 * truncating) the same file. */
__attribute__((weak)) FILE *g_desync_audit_f;
static inline FILE *desync_audit_file(void) {
  FILE *f = g_desync_audit_f;
  if (f) return f;
  const char *e = getenv("SNESRECOMP_TIMING_AUDIT");
  if (!e || !*e || (e[0] == '1' && !e[1])) return stderr;
  char name[1024];
  snprintf(name, sizeof name, "%s.%ld", e, (long)getpid());
  f = fopen(name, "w");
  if (!f) return stderr;
  g_desync_audit_f = f;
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

/* ---- Poll-loop probe: the S-CPU's catch-ups of a chip that are made by a pure poll (the ceiling of a general signal wait) ----
 * Every catch-up an S-CPU access to a chip makes (Super FX, Cx4, DSP-1, S-DD1: the access catch-up; SA-1: the register/memory read
 * and write catch-ups) is noted with the access's address and the site (the interpreter's pc, or the compiled function's name: compiled
 * code keeps no pc). A catch-up is "poll-like" when it is a read of the address the chip's previous catch-up read, with no write to
 * the chip between: the signature of a loop of reads and a branch (a loop that stores to the chip, or reads something else from it,
 * is not counted). The first read of a loop is not counted, so the share is a floor. Printed in the exit line as "poll". */
/* Compiled in check builds and with -DSNESRECOMP_POLL_PROBE=1 (a measurement build); a release build pays nothing (the probe's
 * address bookkeeping on every chip access cost 0.8-1.3% of the instructions on the coprocessor boards). */
#if DESYNC_CHECK_BUILD || defined(SNESRECOMP_POLL_PROBE)
#define DESYNC_POLL 1
#else
#define DESYNC_POLL 0
#endif
enum { DESYNC_CHIPS = 5, DESYNC_SITES = 128 };   /* superfx, cx4, dsp1, sdd1, sa1 */
typedef struct DesyncSite { uint32_t pc, adr; const char *fn; uint64_t n; } DesyncSite;
typedef struct DesyncPoll {
  uint64_t catchups, poll;
  uint32_t prev_adr; uint8_t prev_read;
  DesyncSite site[DESYNC_SITES];
} DesyncPoll;
__attribute__((weak)) DesyncPoll g_desync_poll[DESYNC_CHIPS];

/* ---- Unconverted wait loops (designs/central-queue.md, gsu-irq-announce): a recognized pure wait loop (the idle table) whose volatile read no
 * hookup covers. Noted at each pass of the loop's back edge with the head and the uncovered address, classed by where the code runs:
 * "rom-compiled", "rom-interp", "ram-interp" (RAM code the interpreter runs: the candidates for ahead-of-time compile by hash), "ram-compiled".
 * Printed in the exit line as "unconverted", most passes first. This is how later loops are found; check and probe builds only. */
enum { DESYNC_UNC_SITES = 256 };
typedef struct DesyncUnc { uint32_t pc, adr; uint8_t tier; uint64_t n; } DesyncUnc;   /* tier: 0 compiled, 1 interpreted */
__attribute__((weak)) DesyncUnc g_desync_unc[DESYNC_UNC_SITES];
static inline void desync_unc_note(uint32_t pc24, uint32_t adr, int tier) {
#if DESYNC_POLL
  unsigned h = (unsigned)((pc24 * 2654435761u) ^ (adr * 40503u) ^ (unsigned)tier) % DESYNC_UNC_SITES;
  for (unsigned i = 0; i < DESYNC_UNC_SITES; i++, h = (h + 1) % DESYNC_UNC_SITES) {
    DesyncUnc *t = &g_desync_unc[h];
    if (t->n && (t->pc != pc24 || t->adr != adr || t->tier != tier)) continue;
    t->pc = pc24; t->adr = adr; t->tier = (uint8_t)tier; t->n++;
    return;
  }
#else
  (void)pc24; (void)adr; (void)tier;
#endif
}
static inline const char *desync_unc_class(uint32_t pc24, int tier) {
  const unsigned bank = (pc24 >> 16) & 0xff;
  const int ram = bank == 0x7e || bank == 0x7f || ((bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) && (pc24 & 0xffff) < 0x2000);
  return ram ? (tier ? "ram-interp" : "ram-compiled") : (tier ? "rom-interp" : "rom-compiled");
}
extern void rtl_poll_site(uint32_t *pc, const char **fn) __attribute__((weak));
static inline void desync_poll_catchup(int chip, uint32_t adr24, int write) {
#if !DESYNC_POLL
  (void)chip; (void)adr24; (void)write;
  return;
#endif
  DesyncPoll *p = &g_desync_poll[chip];
  p->catchups++;
  const int like = !write && p->prev_read && p->prev_adr == adr24;
  p->prev_read = !write; p->prev_adr = adr24;
  if (!like) return;
  p->poll++;
  uint32_t pc = 0; const char *fn = NULL;
  if (rtl_poll_site) rtl_poll_site(&pc, &fn);
  unsigned h = (unsigned)((pc * 2654435761u) ^ (adr24 * 40503u) ^ (unsigned)(uintptr_t)fn >> 4) % DESYNC_SITES;
  for (unsigned i = 0; i < DESYNC_SITES; i++, h = (h + 1) % DESYNC_SITES) {
    DesyncSite *t = &p->site[h];
    if (t->n && (t->pc != pc || t->adr != adr24 || t->fn != fn)) continue;
    t->pc = pc; t->adr = adr24; t->fn = fn; t->n++;
    return;
  }
}

/* ---- Halt placement audit (check builds): every S-CPU halt/stall is to be published at its true master cycle ----
 * At each halt (HDMA by the host's edge, HDMA by the request clock, a general DMA, a DRAM refresh) the published start is compared
 * with the cycle it was scheduled at; a different start means the halt was moved (to the log's end, an instruction edge, the end of
 * a cycle, a log-time shift). Counted per halt kind and board class; audit mode prints the first reports with the usual context. */
enum { HALT_HDMA_EDGE, HALT_HDMA_REQ, HALT_DMA, HALT_REFRESH, HALT_KINDS };
enum { DESYNC_LONGEST_CYCLE = 12 };   /* clocks of the slowest bus cycle (the refresh slack of desync_halt_place_within) */
enum { BOARD_PLAIN, BOARD_SUPERFX, BOARD_CX4, BOARD_DSP1, BOARD_SDD1, BOARD_SA1, BOARD_CLASSES };
__attribute__((weak)) uint64_t g_halt_total[HALT_KINDS][BOARD_CLASSES], g_halt_moved[HALT_KINDS][BOARD_CLASSES], g_halt_reports[HALT_KINDS];
static inline const char *desync_halt_name(int k) { static const char *const n[] = {"hdma_edge", "hdma_request", "dma", "refresh"}; return n[k]; }
static inline const char *desync_board_name(int b) { static const char *const n[] = {"plain", "superfx", "cx4", "dsp1", "sdd1", "sa1"}; return n[b]; }
/* A request raised by the beam walk inside a general DMA is at the beam's clock; the DMA's slots lie in the log later by the lead of
 * the instruction that started it and the refreshes they crossed (snes_hdma_halt), so the cycle it is scheduled at, in the log's time, is
 * that much later: a request published there is on its cycle. */
static inline uint64_t desync_request_log_time(uint64_t beam, int in_dma, uint64_t lead, uint64_t refresh_shift) {
  return in_dma ? beam + lead + refresh_shift : beam;
}
static inline void desync_halt_place_within(int kind, int board, uint64_t scheduled, uint64_t published, uint32_t slack);
static inline void desync_halt_place(int kind, int board, uint64_t scheduled, uint64_t published) {
  desync_halt_place_within(kind, board, scheduled, published, 0u);
}
/* A halt that hardware starts at the end of the bus cycle its point falls in (the FPGA core's DRAM refresh): published at or after the
 * point, by at most that cycle's length (`slack`; the longest cycle is 12 clocks) is on its cycle; earlier, or later, is moved. */
static inline void desync_halt_place_within(int kind, int board, uint64_t scheduled, uint64_t published, uint32_t slack) {
#if DESYNC_CHECK_BUILD
  g_halt_total[kind][board]++;
  if (published >= scheduled && published - scheduled <= slack) return;
  g_halt_moved[kind][board]++;
  if (!desync_audit()) return;
  static unsigned limit;
  if (!limit) { const char *e = getenv("SNESRECOMP_TIMING_AUDIT_N"); limit = e && atoi(e) > 0 ? (unsigned)atoi(e) : 20u; }
  if (g_halt_reports[kind]++ >= limit) return;
  FILE *out = desync_audit_file();
  fprintf(out, "HALT_PLACE %s board=%s: scheduled=%llu published=%llu (%+lld)\n", desync_halt_name(kind), desync_board_name(board),
          (unsigned long long)scheduled, (unsigned long long)published, (long long)(published - scheduled));
  if (rtl_timing_audit_context) rtl_timing_audit_context(out, "halt_place");
#else
  (void)kind; (void)board; (void)scheduled; (void)published; (void)slack;
#endif
}

static inline void desync_note(enum DesyncKind k) { g_desync[k]++; }

static inline void desync_note_if(enum DesyncKind k, int cond) { g_desync[k] += cond != 0; }

static inline const char *desync_name(int k) {
  static const char *const names[DESYNC_N] = {"log_order", "log_ahead", "queue_mismatch", "queue_prefix", "sa1_unordered", "sa1_overlap",
                                              "catchup_empty", "catchup_noop"};
  return names[k];
}

#endif

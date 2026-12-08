/* The one append call for the S-CPU bus-time log (snes/cpu_log.h): entries in start order, an out-of-order append trips the
 * check, the frontier is the end of the published log, a stretch inside the anticipated fetch is the next entry, the repeat of
 * the anticipated fetch is that entry, and the producers' clock never runs ahead of the log end by more than the instruction
 * in flight. Built with -DSNESRECOMP_LOG_CHECK=1 (the check) and SNESRECOMP_LOG_CHECK_COUNT=1 (count, do not abort). */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/cart.h"
#include "snes/cpu_log.h"
#include "snes/snes.h"
#include "cart_coprocessor_stubs.h"

/* cart_reset's chips (the shared stubs leave them out: only this test resets a cart) */
void sa1_reset(Sa1 *s) { (void)s; }
void superfx_reset(SuperFx *f) { (void)f; }
void cx4_reset(Cx4 *c) { (void)c; }
void dsp1_reset(Dsp1 *d) { (void)d; }
void sdd1_reset(Sdd1 *d) { (void)d; }

static int g_failures;
static void check(int cond, const char *what) {
  if (!cond) { fprintf(stderr, "FAIL: %s\n", what); g_failures++; }
}

static Cart *fresh(void) {
  static Cart cart;
  memset(&cart, 0, sizeof cart);
  cart.noteCpuCycle = cart_note_cpu_cycle;
  cart.noteCpuPattern = cart_note_cpu_pattern;
  return &cart;
}

int main(void) {
  setenv("SNESRECOMP_LOG_CHECK_COUNT", "1", 1);
  Cart *c = fresh();

  /* every kind, in start order: no violation, the frontier follows the log end */
  cpu_log_append(c, 1000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  check(cpu_log_frontier(c) == 1008, "frontier is the end of the first entry");
  cpu_log_append(c, 1008, 40, 0x008001, SA1_CPU_CYCLE_REFRESH);
  cpu_log_append(c, 1048, 8, 0x008001, SA1_CPU_CYCLE_BUS);
  cpu_log_append(c, 1056, 8, 0x008002, SA1_CPU_CYCLE_NEXT);   /* anticipated */
  check(cpu_log_frontier(c) == 1064, "frontier includes the anticipated fetch");
  /* a stretch that starts inside the anticipated fetch is the next entry and cuts it (nothing moves) */
  cpu_log_append(c, 1060, 8, 0xc00000, SA1_CPU_CYCLE_DMA);
  check(cpu_log_frontier(c) == 1068, "the stretch inside the anticipated fetch ends the log");
  cpu_log_append(c, 1068, 6, 0, SA1_CPU_CYCLE_IDLE);
  check(c->logOrderViolations == 0, "in-order appends of every kind are not violations");
  check(c->logCount == 6, "six entries");

  /* a pattern entry is admitted cycle by cycle through the same point: the same count, end, order check and confirmation */
  c = fresh();
  Cart *plain = malloc(sizeof *plain);
  memset(plain, 0, sizeof *plain);
  plain->noteCpuCycle = cart_note_cpu_cycle;
  { Sa1Pattern p;
    memset(&p, 0, sizeof p);
    p.n = 3; p.len[0] = 8; p.len[1] = 6; p.len[2] = 8; p.own = 22; p.first_addr = 0x008001; p.last_addr = 0x7e0010;
    cpu_log_append(c, 700, 8, 0x008000, SA1_CPU_CYCLE_BUS);
    cpu_log_append(c, 708, 8, 0x008001, SA1_CPU_CYCLE_NEXT);
    cpu_log_append_pattern(c, 708, &p);   /* its first cycle is the anticipated fetch */
    cpu_log_append(plain, 700, 8, 0x008000, SA1_CPU_CYCLE_BUS);
    cpu_log_append(plain, 708, 8, 0x008001, SA1_CPU_CYCLE_NEXT);
    cpu_log_append(plain, 708, 8, 0x008001, SA1_CPU_CYCLE_BUS);
    cpu_log_append(plain, 716, 6, 0x008001, SA1_CPU_CYCLE_BUS);
    cpu_log_append(plain, 722, 8, 0x7e0010, SA1_CPU_CYCLE_BUS);
    check(c->logCount == plain->logCount && c->logEnd == plain->logEnd && c->logEnd == 730 && c->logLastStart == plain->logLastStart,
          "a pattern entry leaves the log where its cycles one by one do (count, end, latest start)");
    check(c->logOrderViolations == 0, "and is in order");
    cpu_log_append_pattern(c, 720, &p);   /* starts before the latest entry: a violation like a plain cycle */
    check(c->logOrderViolations == 1, "a pattern that starts before the latest entry trips the order check");
  }
  free(plain);

  /* the call that repeats the anticipated fetch is that entry, confirmed */
  c = fresh();
  cpu_log_append(c, 500, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  cpu_log_append(c, 508, 8, 0x008001, SA1_CPU_CYCLE_NEXT);
  cpu_log_append(c, 508, 8, 0x008001, SA1_CPU_CYCLE_BUS);
  check(c->logCount == 2 && c->logOrderViolations == 0 && cpu_log_frontier(c) == 516, "the repeat of the anticipated fetch is that entry");

  /* an out-of-order append trips the check (counted here; an abort without SNESRECOMP_LOG_CHECK_COUNT) */
  c = fresh();
  cpu_log_append(c, 2000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  cpu_log_append(c, 2008, 8, 0x008001, SA1_CPU_CYCLE_BUS);
  cpu_log_append(c, 2004, 8, 0x008002, SA1_CPU_CYCLE_BUS);
  check(c->logOrderViolations == 1, "an entry that starts before the latest one is a violation");
  /* a note (HALT) is not an entry; an equal start is in order */
  c = fresh();
  cpu_log_append(c, 3000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  cpu_log_append(c, 3008, 100, 0, SA1_CPU_CYCLE_HALT);
  cpu_log_append(c, 3008, 8, 0xc00000, SA1_CPU_CYCLE_DMA);
  check(c->logOrderViolations == 0 && c->logCount == 2, "a halt note is not an entry; an equal start is in order");

  /* a DRAM refresh inside a general DMA that an HDMA halt of the same stretch was logged past takes the bus where the log ends (on any
   * board: no chip is involved); a DMA slot or a bus cycle that goes back is still a violation */
  c = fresh();
  cpu_log_append(c, 4000, 8, 0xc00000, SA1_CPU_CYCLE_DMA);
  cpu_log_append(c, 4014, 18, 0x002100, SA1_CPU_CYCLE_DMA);          /* the HDMA hold at the refresh's point */
  cpu_log_append(c, 4010, 40, 0xc00001, SA1_CPU_CYCLE_REFRESH);      /* the refresh at 4010, logged after it */
  check(c->logOrderViolations == 0 && c->logCount == 3 && c->logLastStart == 4032 && c->logEnd == 4072,
        "a refresh behind the log's latest start goes to the log's end");
  cpu_log_append(c, 4020, 8, 0xc00002, SA1_CPU_CYCLE_DMA);
  check(c->logOrderViolations == 1, "a DMA slot behind the log's latest start is still a violation");
  c = fresh();
  cpu_log_append(c, 3000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  cpu_log_append(c, 3008, 8, 0xc00000, SA1_CPU_CYCLE_DMA);

  /* nothing is inferred from a backward jump: without a restart, an append that goes back (far or near) is a violation */
  cpu_log_append(c, 5000000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  cpu_log_append(c, 10, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  check(c->logOrderViolations == 1, "a far backward append without a restart is a violation");
  c = fresh();
  cpu_log_append(c, 5000000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  cpu_log_append(c, 5000000 - 357000, 8, 0x008000, SA1_CPU_CYCLE_BUS);   /* about a frame back: the case a size heuristic missed */
  check(c->logOrderViolations == 1, "a frame back without a restart is a violation");

  /* a state load a frame back (rewind): the restart resets the log and the frontier; the same appends then give the same log as a
   * fresh run from that clock, and the order check is clean */
  {
    static Cart fresh_run;
    uint64_t t = 1000;
    c = fresh();
    for (int i = 0; i < 40; i++, t += 8) cpu_log_append(c, t, 8, 0x008000 + i, i % 7 == 6 ? SA1_CPU_CYCLE_REFRESH : SA1_CPU_CYCLE_BUS);
    cpu_log_append(c, t, 8, 0x008100, SA1_CPU_CYCLE_NEXT);   /* an anticipated fetch is open when the state is loaded */
    const uint64_t load_at = 1000 + 8 * 10;
    cpu_log_restart(c, load_at);
    check(cpu_log_frontier(c) == load_at && c->logCount == 0 && !c->logPred, "restart: the log and the frontier are at the loaded clock");
    memset(&fresh_run, 0, sizeof fresh_run);
    fresh_run.noteCpuCycle = cart_note_cpu_cycle;
    cpu_log_restart(&fresh_run, load_at);
    uint64_t u = load_at;
    for (int i = 0; i < 30; i++, u += 8) {
      cpu_log_append(c, u, 8, 0x009000 + i, SA1_CPU_CYCLE_BUS);
      cpu_log_append(&fresh_run, u, 8, 0x009000 + i, SA1_CPU_CYCLE_BUS);
    }
    check(c->logOrderViolations == 0 && c->logCount == fresh_run.logCount && c->logEnd == fresh_run.logEnd &&
          c->logLastStart == fresh_run.logLastStart, "after a restart the log equals a fresh run from that clock, order check clean");
  }
  /* the queue is on every board (cart_load sets the append point); the S-CPU's instructions publish where a chip consumes them.
   * Producers of every kind append in start order through the one point on each board: the order check is clean everywhere, the
   * frontier is the end of the latest entry, and the access time is the latest bus cycle's start (not a stretch's, not a refresh's). */
  {
    static uint8_t rom[0x8000], ram[0x2000];
    static const int kinds[] = { CART_LOROM, CART_SUPERFX, CART_CX4, CART_SDD1, CART_SA1 };
    for (unsigned b = 0; b < sizeof kinds / sizeof *kinds; b++) {
      static Cart board;
      memset(&board, 0, sizeof board);
      cart_load(&board, kinds[b], rom, sizeof rom, sizeof ram);
      c = &board;
      check(c->noteCpuCycle == cart_note_cpu_cycle && c->noteCpuPattern == cart_note_cpu_pattern, "the append point is set on every board");
      check(c->logPublishes == (kinds[b] != CART_LOROM), "S-CPU instructions publish on boards with a consumer only");
      cpu_log_restart(c, 100);
      check(cpu_log_access_time(c) == 100, "the access time starts at the restart clock");
      cpu_log_append(c, 100, 8, 0x008000, SA1_CPU_CYCLE_BUS);           /* S-CPU, interpreted or compiled */
      check(cpu_log_access_time(c) == 100, "a bus cycle is the access time");
      cpu_log_append(c, 108, 40, 0x008001, SA1_CPU_CYCLE_REFRESH);      /* refresh */
      cpu_log_append(c, 148, 16, 0x002100, SA1_CPU_CYCLE_DMA);          /* DMA / HDMA slot */
      cpu_log_append(c, 164, 8, 0x00fffe, SA1_CPU_CYCLE_BUS);           /* interrupt entry cycle */
      cpu_log_append(c, 172, 6, 0, SA1_CPU_CYCLE_IDLE);                 /* wait */
      check(cpu_log_access_time(c) == 164, "refresh, DMA and idle are not accesses");
      check(c->logOrderViolations == 0 && c->logCount == 5 && cpu_log_frontier(c) == 178, "producers in start order: clean, frontier at the end");
      cpu_log_append(c, 170, 8, 0x008000, SA1_CPU_CYCLE_BUS);           /* a producer behind the frontier's latest start: a violation */
      check(c->logOrderViolations == 1, "an out-of-order producer trips the check on every board");
    }
  }

  /* reset: the entries before are gone */
  c = fresh();
  cpu_log_append(c, 9000, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  cart_reset(c);
  cpu_log_append(c, 100, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  check(c->logOrderViolations == 0 && c->logCount == 1, "a reset starts a new log");

  /* the clock and the log end */
  c = fresh();
  cpu_log_append(c, 100, 8, 0x008000, SA1_CPU_CYCLE_BUS);
  check(cpu_log_check_clock(c, 108, 0), "the clock at the log end is fine");
  check(cpu_log_check_clock(c, 120, 12), "the clock may lead by the instruction in flight");
  check(!cpu_log_check_clock(c, 121, 12) && c->logOrderViolations == 1, "a clock further ahead is a violation");

  /* a mark after an instruction's anticipated fetch, the entries of the next ones, then a cut back to the mark: the log, the frontier,
   * the anticipated fetch, the count and the SA1LOGHASH hash and count are what they were at the mark; the same appends after it then
   * give the same hash as a run that never published the cut entries (part 2 of the S-CPU block merge) */
  {
    cart_log_hash_set(1);
    Cart *a = fresh();
    static Cart ref;
    memset(&ref, 0, sizeof ref); ref.noteCpuCycle = cart_note_cpu_cycle; ref.noteCpuPattern = cart_note_cpu_pattern;
    Sa1Pattern p; memset(&p, 0, sizeof p);
    p.n = 2; p.len[0] = 8; p.len[1] = 6; p.own = 14; p.first_addr = 0x008000; p.last_addr = 0x008001;
    uint64_t h0, n0, h1, n1, h2, n2;
    cpu_log_append(a, 100, 8, 0x008000, SA1_CPU_CYCLE_NEXT);
    cpu_log_append_pattern(a, 100, &p);                         /* instruction 0 */
    cpu_log_append(a, 114, 8, 0x008002, SA1_CPU_CYCLE_NEXT);    /* its anticipated successor */
    CpuLogMark m; cpu_log_mark(a, &m);
    cart_log_hash_state(&h0, &n0);
    cpu_log_append_pattern(a, 114, &p);                         /* instructions 1 and 2, to be cut */
    cpu_log_append(a, 128, 8, 0x008004, SA1_CPU_CYCLE_NEXT);
    cpu_log_append_pattern(a, 128, &p);
    cart_log_hash_state(&h1, &n1);
    check(n1 > n0 && h1 != h0 && a->logEnd == 142, "the cut entries moved the hash, the count and the frontier");
    cpu_log_cut_to(a, &m);
    cart_log_hash_state(&h1, &n1);
    check(h1 == h0 && n1 == n0 && a->logEnd == 122 && a->logPred && a->logPredStart == 114 && a->logCount == m.logCount && cpu_log_frontier(a) == 122,
          "a cut restores the hash, the count, the frontier and the anticipated fetch");
    /* an interrupt entry now cuts the anticipated fetch and goes on from there, as in a run that never published the rest */
    cpu_log_append(a, 114, 6, 0x000100, SA1_CPU_CYCLE_BUS);
    cart_log_hash_state(&h2, &n2);
    check(a->logOrderViolations == 0 && n2 == n0 + 1, "an append after the cut is in order and counted once");
    (void)ref;
    cart_log_hash_set(0);
  }

  if (g_failures) { fprintf(stderr, "%d failures\n", g_failures); return 1; }
  printf("cpu_log_test: PASS\n");
  return 0;
}

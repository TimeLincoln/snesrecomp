/* cart_note_cpu_pattern_rep: `reps` identical laps of a wait loop as ONE log entry leave the log the stepped laps leave. The loop
 * (LDA abs on an I/O port, CMP #imm, BNE back) is published lap by lap through the one-by-one call (every cycle, the anticipated
 * fetch of each next instruction, the loop head's fetch at each lap's end) and as one repeat entry; then compared: the entry count
 * and the hash of every admitted entry (SNESRECOMP_SA1_LOG_HASH on: every cycle is admitted; off: the laps after the second are one
 * multiplication), the frontier and access time, the open anticipated fetch, and the SA-1's answers (does the S-CPU hold ROM, I-RAM
 * or BW-RAM in a window) at every clock of the run and around it. argv[1]: "hash" or "nohash". */
#include "../../runner/src/snes/sa1.c"
#include "../../runner/src/snes/superfx.c"
#define kSnesMasterHz kSnesMasterHz_cx4
#include "../../runner/src/snes/cx4.c"
#undef kSnesMasterHz
#include "../../runner/src/snes/dsp1.c"
#include "../../runner/src/snes/sdd1.c"
#include "../../runner/src/snes/cart.c"

uint32_t snes_saveload_get_version(void) { return 13; }
int g_tier2_capture_active;
void tier2_capture_cpu_instruction(uint8_t processor, uint32_t pc, uint8_t mx, uint8_t e, unsigned cycles) {
  (void)processor; (void)pc; (void)mx; (void)e; (void)cycles;
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 20) { fprintf(stderr, "FAIL: " __VA_ARGS__); fputc('\n', stderr); } } } while (0)

static uint8_t rom[0x100000], bw[0x8000];

typedef struct { Cart cart; uint64_t hash, count; } Log;

static Sa1Pattern lap(uint32_t *addr) {
  static const uint8_t len[] = { 8, 8, 8, 6, 8, 8, 8, 8, 6 }, mem[] = { 1, 1, 1, 0, 1, 1, 1, 1, 1 };
  static const uint32_t a[] = { 0x808000, 0x808001, 0x808002, 0x002140, 0x808003, 0x808004, 0x808005, 0x808006, 0x808006 };
  Sa1Pattern p; memset(&p, 0, sizeof p);
  p.n = 9; p.own = 0;
  for (unsigned i = 0; i < 9; i++) { p.len[i] = len[i]; p.mem[i] = mem[i]; p.own = (uint16_t)(p.own + len[i]); addr[i] = a[i]; }
  p.starts = (1u << 4) | (1u << 6);
  p.first_addr = a[0]; p.last_addr = a[8]; p.addr = addr;
  return p;
}

/* one lap, cycle by cycle, as a stepped run publishes it */
static uint64_t step_lap_ex(Cart *c, uint64_t t, const Sa1Pattern *p, int trail) {
  for (unsigned i = 0; i < p->n; i++) {
    if ((p->starts >> i) & 1u) cart_note_cpu_cycle(c, t, p->len[i], p->addr[i], SA1_CPU_CYCLE_NEXT);
    cart_note_cpu_cycle(c, t, p->len[i], p->addr[i], SA1_CPU_CYCLE_BUS);
    t += p->len[i];
  }
  if (trail) cart_note_cpu_cycle(c, t, p->len[0], p->addr[0], SA1_CPU_CYCLE_NEXT);
  return t;
}
static uint64_t step_lap(Cart *c, uint64_t t, const Sa1Pattern *p) { return step_lap_ex(c, t, p, 1); }

static void open_log(Log *l, int preseed, uint64_t t0, const Sa1Pattern *p) {
  memset(l, 0, sizeof *l);
  l->cart.sa1 = sa1_create(rom, sizeof rom, bw, sizeof bw);
  sa1_cpu_write(l->cart.sa1, 0, 0x2200, 0x00);   /* the SA-1 runs: its ring is read */
  s_log_hash = 1469598103934665603ULL; s_log_count = 0;
  g_frontier = 0;
  /* a lap that ran for real: 1: the head's fetch is anticipated at its end (the interpreter's boundary); 2: its cycles are published and
   * its instruction's end, which anticipates the next fetch, comes after (a compiled back edge) */
  step_lap_ex(&l->cart, t0, p, preseed == 1);
}

int main(int argc, char **argv) {
  const int hash = argc > 1 && !strcmp(argv[1], "hash");
  s_log_hash_on = hash;
  uint32_t addr[16];
  const Sa1Pattern p = lap(addr);
  static const uint32_t counts[] = { 1, 2, 3, 4, 17, 300 };
  for (int preseed = 1; preseed <= 2; preseed++)
    for (unsigned ci = 0; ci < sizeof counts / sizeof *counts; ci++) {
      const uint32_t reps = counts[ci];
      const uint64_t t0 = 100000, start = t0 + p.own;
      Log a, b;
      open_log(&a, preseed, t0, &p);
      uint64_t t = start;
      /* stepped: the instruction end the closed lap lacked (the anticipated fetch), then the laps; skipped: the repeat entry, then the end of
       * the instruction that called it, at the new clock */
      if (preseed == 2) cart_note_cpu_cycle(&a.cart, start, p.len[0], addr[0], SA1_CPU_CYCLE_NEXT);
      for (uint32_t k = 0; k < reps; k++) t = step_lap(&a.cart, t, &p);
      const uint64_t ha = s_log_hash, ca = s_log_count, fa = g_frontier;
      open_log(&b, preseed, t0, &p);
      cart_note_cpu_pattern_rep(&b.cart, start, &p, reps);
      if (preseed == 2) cart_note_cpu_cycle(&b.cart, start + (uint64_t)reps * p.own, p.len[0], addr[0], SA1_CPU_CYCLE_NEXT);
      const uint64_t hb = s_log_hash, cb = s_log_count, fb = g_frontier;
      char w[64]; snprintf(w, sizeof w, "preseed %d reps %u", preseed, reps);
      CHECK(a.cart.logCount == b.cart.logCount, "%s: count %u vs %u", w, a.cart.logCount, b.cart.logCount);
      CHECK(a.cart.logEnd == b.cart.logEnd && fa == fb, "%s: frontier %llu/%llu", w, (unsigned long long)a.cart.logEnd, (unsigned long long)b.cart.logEnd);
      CHECK(a.cart.logLastStart == b.cart.logLastStart, "%s: last start", w);
      CHECK(a.cart.logAccessStart == b.cart.logAccessStart, "%s: access start", w);
      CHECK(a.cart.logPred == b.cart.logPred && a.cart.logPredStart == b.cart.logPredStart && a.cart.logPredLength == b.cart.logPredLength &&
            a.cart.logPredAddress == b.cart.logPredAddress, "%s: anticipated fetch", w);
      if (hash) CHECK(ha == hb && ca == cb, "%s: hash %016llx/%016llx count %llu/%llu", w, (unsigned long long)ha, (unsigned long long)hb,
                      (unsigned long long)ca, (unsigned long long)cb);
      /* the SA-1's view of the S-CPU's bus: the same holds at every clock of the run and around it, every memory, several window widths */
      unsigned diffs = 0;
      const uint64_t end = start + (uint64_t)reps * p.own;
      const uint64_t step = reps > 20 ? 5 : 1;
      /* (the stepped log keeps a bounded ring: for long runs compare the last laps, which it still holds) */
      for (uint64_t q = reps > 20 ? end - 20u * p.own : t0 - 16; q < end + 40; q += step)
        for (int m = 1; m <= 3; m++)
          for (uint64_t wd = 1; wd <= 9; wd += 4)
            if (cpu_holds_scan(a.cart.sa1, m, q, q + wd) != cpu_holds_scan(b.cart.sa1, m, q, q + wd) ||
                cpu_holds_expanded(b.cart.sa1, m, q, q + wd) != cpu_holds_scan(b.cart.sa1, m, q, q + wd)) diffs++;   /* the debug reference expands every iteration */
      CHECK(!diffs, "%s: %u windows differ in what the SA-1 sees", w, diffs);
      sa1_destroy(a.cart.sa1); sa1_destroy(b.cart.sa1);
    }
  /* the S-CPU poll skip publishes laps up to a limit, lets the SA-1 run, then cuts back to the laps that read the old value: a repeat entry
   * cut to `keep` laps (the mark, the SA-1's pop, the republish) is the log of `keep` laps published fresh */
  for (int preseed = 1; preseed <= 2; preseed++)
    for (uint32_t keep = 0; keep <= 6; keep += (keep < 2 ? 1 : 4)) {
      const uint32_t reps = 17;
      const uint64_t t0 = 100000, start = t0 + p.own;
      Log a, b;
      open_log(&a, preseed, t0, &p);
      if (keep) cart_note_cpu_pattern_rep(&a.cart, start, &p, keep);
      const uint64_t ha = s_log_hash, ca = s_log_count, fa = g_frontier;
      open_log(&b, preseed, t0, &p);
      CpuLogMark mark;
      cpu_log_mark(&b.cart, &mark);
      cart_note_cpu_pattern_rep(&b.cart, start, &p, reps);
      CHECK(preseed == 1 ? sa1_log_cut_after(b.cart.sa1, start) : sa1_log_cut_from(b.cart.sa1, start), "cut: the entry at the start is found");
      cpu_log_cut_to(&b.cart, &mark);
      if (keep) cart_note_cpu_pattern_rep(&b.cart, start, &p, keep);
      const uint64_t hb = s_log_hash, cb = s_log_count, fb = g_frontier;
      char w[64]; snprintf(w, sizeof w, "cut preseed %d keep %u", preseed, keep);
      CHECK(a.cart.logCount == b.cart.logCount && a.cart.logEnd == b.cart.logEnd && fa == fb && a.cart.logLastStart == b.cart.logLastStart &&
            a.cart.logAccessStart == b.cart.logAccessStart, "%s: the log's bookkeeping", w);
      CHECK(a.cart.logPred == b.cart.logPred && a.cart.logPredStart == b.cart.logPredStart, "%s: anticipated fetch", w);
      if (hash) CHECK(ha == hb && ca == cb, "%s: hash/count", w);
      CHECK(a.cart.sa1->cpu_ring_count == b.cart.sa1->cpu_ring_count && a.cart.sa1->has_predicted == b.cart.sa1->has_predicted, "%s: the SA-1's ring (%u vs %u entries)", w,
            a.cart.sa1->cpu_ring_count, b.cart.sa1->cpu_ring_count);
      unsigned diffs = 0;
      const uint64_t end = start + (uint64_t)keep * p.own;
      for (uint64_t q = t0 - 16; q < end + 200; q++)
        for (int m = 1; m <= 3; m++)
          if (cpu_holds_scan(a.cart.sa1, m, q, q + 5) != cpu_holds_scan(b.cart.sa1, m, q, q + 5)) diffs++;
      CHECK(!diffs, "%s: %u windows differ in what the SA-1 sees", w, diffs);
      sa1_destroy(a.cart.sa1); sa1_destroy(b.cart.sa1);
    }
  if (!fails) printf("pattern_rep_test %s: ok\n", hash ? "hash" : "nohash");
  return fails ? 1 : 0;
}

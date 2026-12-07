/* Pattern locks (designs/sa1-pattern-locks.md): the S-CPU's compiled instructions as one entry of the SA-1's ownership
 * timeline each. Built against sa1.c and aot_cycle_shapes.c themselves; run once per SNESRECOMP_SA1_TIMING mode.
 *
 *  1. block shape composition = the concatenation of aot_cycle_shape per instruction (kinds, counts, static fetch classes);
 *  2. the lock cycles of a record (aot_lock_from_record, shape + captured addresses, with its static cache) = the cycles of
 *     aot_record_expand with the speed and memory class of each address, for every opcode, mode, extras set, FastROM on and off;
 *  3. free-at-t and next-free-after-t answered from pattern entries = those from the same cycles noted one by one, at every
 *     t over the stretch, every memory, several windows, forwards and backwards (the per-memory cursors);
 *  4. one entry repeated k times = k expanded copies (and the entry count stays one);
 *  5. a halt (DMA/HDMA/interrupt stall) cutting into an entry, with its stretch after it, answers like the plain log;
 *  6. a prediction of the next fetch that the next instruction repeats goes without the SA-1 caught up, one that it does not
 *     is replaced;
 *  7. the S-CPU side's queue is flushed before the SA-1 is caught up, and a write then lands after the instructions before it;
 *  8. the wait-loop engine's expansion (ring_materialize) leaves the answers as they were. */
#define _POSIX_C_SOURCE 200112L
#include "../../runner/src/snes/sa1.c"
#include "../../runner/src/snes/aot_cycle_shapes.h"

#include <stdio.h>

uint32_t snes_saveload_get_version(void) { return 15; }

static int fails;
static void check(int condition, const char *what) {
  if (!condition) { fprintf(stderr, "FAIL: %s\n", what); fails++; }
}
#define CHECKF(cond, ...) do { if (!(cond)) { fprintf(stderr, "FAIL: "); fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); fails++; } } while (0)

#define R(s, i) (&(s)->cpu_ring[(i) % SA1_CPU_RING])
static uint64_t rng_state = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(void) {
  rng_state ^= rng_state << 13; rng_state ^= rng_state >> 7; rng_state ^= rng_state << 17;
  return (uint32_t)(rng_state >> 16);
}

enum { ROM_SIZE = 0x10000, BWRAM_SIZE = 0x2000 };
static uint8_t rom[ROM_SIZE], bwram_a[BWRAM_SIZE], bwram_b[BWRAM_SIZE];

static Sa1 *boot(uint8_t *bwram) {
  memset(bwram, 0, BWRAM_SIZE);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, 0x00);
  sa1_cpu_write(chip, 0, 0x2204, 0x80);
  sa1_cpu_write(chip, 0, 0x2200, 0);
  sa1_set_cpu_bus_address(chip, 0x808000);
  return chip;
}

/* ---- 1 and 2: shapes ---- */
static void test_block_composition(void) {
  aot_cycle_shapes_init();
  for (int iter = 0; iter < 300; iter++) {
    AotBlockInsn insns[8];
    const unsigned n = 1 + rnd() % 8;
    unsigned want = 0;
    for (unsigned k = 0; k < n; k++) {
      AotBlockInsn *in = &insns[k];
      in->pc24 = (rnd() & 1 ? 0x800000u : 0xc00000u) | (rnd() & 0xffffu);
      in->opcode = (uint8_t)rnd();
      const unsigned mode = rnd() % AOT_MODES;
      in->e = mode == 0; in->m = mode == 1 || mode == 2; in->x = mode == 1 || mode == 3;
      in->extras = (uint8_t)(rnd() & aot_cycle_shape_extras_mask(in->opcode, in->e, in->m, in->x));
      want += aot_cycle_shape(in->opcode, in->e, in->m, in->x, in->extras)->n;
    }
    AotBlockShape bs;
    CHECKF(aot_block_shape_compose(insns, n, &bs), "block composes (iter %d)", iter);
    CHECKF(bs.n == want, "block of %u instructions: %u cycles, concatenation has %u", n, bs.n, want);
    unsigned at = 0;
    for (unsigned k = 0; k < n; k++) {
      const AotShape *s = aot_cycle_shape(insns[k].opcode, insns[k].e, insns[k].m, insns[k].x, insns[k].extras);
      for (unsigned i = 0; i < s->n; i++, at++) {
        const AotBlockCycle *c = &bs.c[at];
        const bool dyn = s->c[i].kind == AOT_CY_DATA_READ || s->c[i].kind == AOT_CY_DATA_WRITE ||
                         s->c[i].kind == AOT_CY_STACK_READ || s->c[i].kind == AOT_CY_STACK_WRITE;
        if (c->kind != s->c[i].kind || c->dyn != dyn) { CHECKF(0, "block cycle %u kind/dyn differs from its instruction's shape", at); return; }
        if (s->c[i].kind == AOT_CY_FETCH_OP || s->c[i].kind == AOT_CY_FETCH_OPERAND) {
          const uint32_t a = (insns[k].pc24 & 0xff0000u) | ((insns[k].pc24 + s->c[i].idx) & 0xffffu);
          if (c->mem != aot_lock_mem_class(a) || c->len_slow != aot_region_speed_for(a, false) || c->len_fast != aot_region_speed_for(a, true)) {
            CHECKF(0, "block fetch cycle %u: static class/speed differs", at); return;
          }
        } else if (!dyn && c->len_slow != 6) { CHECKF(0, "block internal cycle %u is not 6 clocks", at); return; }
      }
    }
  }
}

static void test_lock_from_record(void) {
  aot_cycle_shapes_init();
  /* an address on each memory class and speed */
  static const uint32_t addrs[] = {0x7e0100, 0x000010, 0x003100, 0x006100, 0x408000, 0x808000, 0xc01234, 0x002100, 0x004016, 0x00ffff, 0x7effff, 0x017fff};
  unsigned checked = 0, skipped = 0;
  for (unsigned op = 0; op < 256; op++)
  for (unsigned mode = 0; mode < AOT_MODES; mode++)
  for (unsigned ex = 0; ex < AOT_X_COUNT; ex++) {
    const bool e = mode == 0, m = mode == 1 || mode == 2, x = mode == 1 || mode == 3;
    if (ex & ~aot_cycle_shape_extras_mask((uint8_t)op, e, m, x)) continue;
    const AotShape *s = aot_cycle_shape((uint8_t)op, e, m, x, ex);
    for (int fast = 0; fast < 2; fast++)
    for (int rep = 0; rep < 3; rep++) {   /* rep 1, 2: the cache of the instructions with no data access */
      AotRecord r;
      memset(&r, 0, sizeof r);
      r.pc24 = (rnd() & 1 ? 0x008000u : (rnd() & 1 ? 0x80f000u : 0xc00000u)) | (rnd() & 0x7ffeu);
      r.e = e; r.m = m; r.x = x;
      r.dl = (ex & AOT_X_DL) ? 1 : 0;
      r.charges = (uint8_t)(1 + ((ex & AOT_X_DL) ? 1 : 0) + ((ex & (AOT_X_TAKEN | AOT_X_CROSS)) ? 1 : 0));
      r.taken_hint = 0;
      r.next_pc24 = r.pc24 + s->len;
      uint16_t seen_d = 0, seen_s = 0;
      for (unsigned i = 0; i < s->n; i++) {
        const AotCycle *c = &s->c[i];
        const bool is_d = c->kind == AOT_CY_DATA_READ || c->kind == AOT_CY_DATA_WRITE;
        const bool is_s = c->kind == AOT_CY_STACK_READ || c->kind == AOT_CY_STACK_WRITE;
        if (!is_d && !is_s) continue;
        uint16_t *seen = is_d ? &seen_d : &seen_s;
        if (*seen & (1u << c->idx)) continue;
        *seen |= (uint16_t)(1u << c->idx);
        AotRecAccess *a = &r.acc[r.n++];
        a->addr = addrs[rnd() % (sizeof addrs / sizeof *addrs)];
        a->width = c->word ? 2 : 1;
        a->write = c->kind == AOT_CY_DATA_WRITE || c->kind == AOT_CY_STACK_WRITE;
      }
      AotBusCycle cy[AOT_SHAPE_MAX_CYCLES];
      int why;
      const unsigned n = aot_record_expand(&r, (uint8_t)op, cy, &why);
      AotLockCycles got, want;
      if (!n) { skipped++; continue; }   /* the record's extras the charges cannot say (a statically resolved branch) */
      check(aot_lock_from_cycles(cy, n, fast, &want), "reference lock cycles");
      const bool ok = aot_lock_from_record(&r, (uint8_t)op, fast, &got, &why);
      checked++;
      if (!ok || got.n != want.n || got.own != want.own || got.first_addr != want.first_addr || got.last_addr != want.last_addr ||
          memcmp(got.len, want.len, want.n) || memcmp(got.mem, want.mem, want.n)) {
        CHECKF(0, "lock cycles of op %02X mode %u extras %u fast %d (rep %d) differ from the expansion's", op, mode, ex, fast, rep);
        return;
      }
    }
  }
  CHECKF(checked > 1000, "lock cycles checked on many instructions (%u, %u skipped)", checked, skipped);
}

/* ---- 3 to 7: the log ---- */
static uint32_t canon(uint8_t mem) {
  switch (mem) { case SA1_MEM_ROM: return 0x008000u; case SA1_MEM_BWRAM: return 0x006000u; case SA1_MEM_IRAM: return 0x003000u; default: return 0x7e0000u; }
}

static void random_pattern(Sa1Pattern *p) {
  memset(p, 0, sizeof *p);
  const unsigned n = 1 + rnd() % 12;
  uint8_t mem = (uint8_t)(rnd() % 4);
  p->n = (uint8_t)n;
  for (unsigned i = 0; i < n; i++) {
    const bool internal = i > 0 && rnd() % 4 == 0;
    if (!internal) mem = (uint8_t)(i == 0 || rnd() % 2 ? rnd() % 4 : mem);
    p->mem[i] = mem;
    p->len[i] = internal ? 6 : mem == SA1_MEM_OTHER ? (uint8_t)(rnd() % 3 == 0 ? 12 : rnd() % 2 ? 6 : 8) : (uint8_t)(rnd() % 3 ? 8 : 6);
    p->own = (uint16_t)(p->own + p->len[i]);
  }
  p->first_addr = canon(p->mem[0]);
  p->last_addr = canon(p->mem[n - 1]);
  p->addr = NULL;
}

static void feed_plain(Sa1 *c, uint64_t start, const Sa1Pattern *p) {
  uint64_t t = start;
  for (unsigned i = 0; i < p->n; i++) {
    const uint32_t a = i + 1 == p->n ? p->last_addr : i == 0 ? p->first_addr : canon(p->mem[i]);
    sa1_note_cpu_cycle(c, t, p->len[i], a, SA1_CPU_CYCLE_BUS);
    t += p->len[i];
  }
}

/* Every answer of the ownership timeline over [lo, hi), several windows, upwards then downwards (the cursors). */
static void dump_ring(const char *tag, Sa1 *s) {
  fprintf(stderr, "  %s: %u entries, grants", tag, s->cpu_ring_count - s->cpu_ring_first);
  for (int m = 1; m < 4; m++) fprintf(stderr, " [%llu,%llu)", (unsigned long long)s->grant_from[m], (unsigned long long)s->grant_until[m]);
  fprintf(stderr, "\n");
  for (uint32_t i = s->cpu_ring_first; i < s->cpu_ring_count; i++) {
    const Sa1CpuCycle *c = R(s, i);
    fprintf(stderr, "    %llu+%u..%llu k%d mem%d pred%d pn%u\n", (unsigned long long)c->start, c->length, (unsigned long long)c->end, c->kind, c->memory, c->predicted, c->pn);
  }
}
static bool same_answers(Sa1 *a, Sa1 *b, uint64_t lo, uint64_t hi, const char *what) {
  static const unsigned win[] = {1, 2, 4, 6, 8, 12, 20};
  for (int pass = 0; pass < 2; pass++)
    for (uint64_t k = 0; k < hi - lo; k++) {
      const uint64_t t = pass ? hi - 1 - k : lo + k;
      for (int mem = 1; mem < 4; mem++) {
        for (unsigned w = 0; w < sizeof win / sizeof *win; w++) {
          const uint64_t x = cpu_busy_until(a, mem, t, t + win[w]), y = cpu_busy_until(b, mem, t, t + win[w]);
          if (x != y) {
            CHECKF(0, "%s: busy-until mem %d [%llu,+%u): pattern %llu, plain %llu", what, mem, (unsigned long long)t, win[w],
                   (unsigned long long)x, (unsigned long long)y);
            if (getenv("PLT_DUMP")) { dump_ring("pattern", a); dump_ring("plain", b); }
            return false;
          }
        }
        if ((t & 1) == 0) {
          const uint64_t fa = free_cycle(a, mem, t), fb = free_cycle(b, mem, t);
          const uint64_t pa = free_pair(a, mem, t), pb = free_pair(b, mem, t);
          if (fa != fb || pa != pb) {
            CHECKF(0, "%s: next free mem %d after %llu: pattern %llu/%llu, plain %llu/%llu", what, mem, (unsigned long long)t,
                   (unsigned long long)fa, (unsigned long long)pa, (unsigned long long)fb, (unsigned long long)pb);
            return false;
          }
        }
      }
    }
  return true;
}

/* A run of instructions: `idx` picks the pattern of each; the prediction of the next fetch follows each. */
static void feed_run(Sa1 *pat, Sa1 *plain, uint64_t t0, const Sa1Pattern *kinds, const unsigned *idx, unsigned n, uint64_t *end_out) {
  uint64_t t = t0;
  for (unsigned i = 0; i < n; i++) {
    const Sa1Pattern *p = &kinds[idx[i]];
    sa1_note_cpu_pattern(pat, t, p);
    feed_plain(plain, t, p);
    t += p->own;
    if (i + 1 < n) {
      const Sa1Pattern *q = &kinds[idx[i + 1]];
      sa1_note_cpu_cycle(pat, t, q->len[0], q->first_addr, SA1_CPU_CYCLE_NEXT);
      sa1_note_cpu_cycle(plain, t, q->len[0], q->first_addr, SA1_CPU_CYCLE_NEXT);
    }
  }
  *end_out = t;
}

static void test_answers(void) {
  for (int seed = 0; seed < 40; seed++) {
    Sa1 *pat = boot(bwram_a), *plain = boot(bwram_b);
    Sa1Pattern kinds[4];
    for (int i = 0; i < 4; i++) random_pattern(&kinds[i]);
    unsigned idx[16];
    const unsigned n = 4 + rnd() % 12;
    for (unsigned i = 0; i < n; i++) idx[i] = i && rnd() % 3 ? idx[i - 1] : rnd() % 4;
    const uint64_t t0 = 1000 + (rnd() & 0xff) * 2;
    uint64_t end;
    feed_run(pat, plain, t0, kinds, idx, n, &end);
    char what[64];
    snprintf(what, sizeof what, "seed %d", seed);
    check(same_answers(pat, plain, t0 - 8, end + 24, what), "answers equal over the run");
    CHECKF(pat->cpu_ring_count - pat->cpu_ring_first < plain->cpu_ring_count - plain->cpu_ring_first || n == 1 ||
           kinds[idx[0]].n == 1, "%s: the pattern log has fewer entries (%u) than the plain one (%u)", what,
           pat->cpu_ring_count - pat->cpu_ring_first, plain->cpu_ring_count - plain->cpu_ring_first);
    for (uint32_t i = pat->cpu_ring_first; i < pat->cpu_ring_count; i++) check(R(pat, i)->pk <= 1, "no repeat count: an entry is one instruction");
    sa1_destroy(pat); sa1_destroy(plain);
  }
}

/* A stretch published after a pattern, at every clock from its start to past its end: the next entry, nothing moved. A stretch
 * that starts inside a cycle waits for it (the producer's rule), so it starts at a cycle edge or after the pattern; the check
 * covers every cycle edge and the first clocks after the end. */
static void test_stretch_after(void) {
  for (int seed = 0; seed < 30; seed++) {
    Sa1Pattern kinds[3];
    for (int i = 0; i < 3; i++) random_pattern(&kinds[i]);
    const unsigned idx[5] = {0, 1, 2, 1, 2};
    const unsigned n = 2 + (unsigned)seed % 4;
    for (int upto = 0; upto <= (int)kinds[idx[n - 1]].n; upto++) {
      for (int kind = 0; kind < 2; kind++) {
        Sa1 *pat = boot(bwram_a), *plain = boot(bwram_b);
        uint64_t t = 2000;
        for (unsigned i = 0; i < n; i++) {
          const Sa1Pattern *p = &kinds[idx[i]];
          const Sa1Pattern *q = &kinds[idx[i + 1 < n ? i + 1 : 0]];
          if (i + 1 == n) {   /* the last: only its first `upto` cycles are published, then the stretch, then the next instruction */
            Sa1Pattern head = *p;
            head.n = (uint8_t)upto; head.own = 0;
            if (upto) head.last_addr = upto == 1 ? p->first_addr : canon(p->mem[upto - 1]);
            for (int k = 0; k < upto; k++) head.own = (uint16_t)(head.own + p->len[k]);
            if (upto) { sa1_note_cpu_pattern(pat, t, &head); feed_plain(plain, t, &head); }
            t += head.own;
            const uint32_t len = kind ? 40 : 24;
            const uint32_t a = kind ? 0x808000u : 0x002100u;
            const int k = kind ? SA1_CPU_CYCLE_REFRESH : SA1_CPU_CYCLE_DMA;
            sa1_note_cpu_cycle(pat, t, len, a, k); sa1_note_cpu_cycle(plain, t, len, a, k);
            t += len;
            sa1_note_cpu_pattern(pat, t, q); feed_plain(plain, t, q);
            t += q->own;
          } else {
            sa1_note_cpu_pattern(pat, t, p); feed_plain(plain, t, p);
            t += p->own;
            sa1_note_cpu_cycle(pat, t, q->len[0], q->first_addr, SA1_CPU_CYCLE_NEXT);
            sa1_note_cpu_cycle(plain, t, q->len[0], q->first_addr, SA1_CPU_CYCLE_NEXT);
          }
        }
        char what[96];
        snprintf(what, sizeof what, "stretch seed %d n %u after %d cycles kind %d", seed, n, upto, kind);
        if (!same_answers(pat, plain, 1990, t + 24, what)) { sa1_destroy(pat); sa1_destroy(plain); return; }
        sa1_destroy(pat); sa1_destroy(plain);
      }
    }
  }
}

/* The prediction of the next fetch: right (the pattern's first cycle is that entry, the SA-1 not caught up), wrong (cut). */
static void test_prediction(void) {
  Sa1 *c = boot(bwram_a), *ref = boot(bwram_b);
  Sa1Pattern a, b;
  random_pattern(&a); random_pattern(&b);
  a.mem[0] = SA1_MEM_ROM; a.len[0] = 8; a.first_addr = 0x808000;
  b.mem[0] = SA1_MEM_ROM; b.len[0] = 8; b.first_addr = 0x808000;
  a.own = 0; for (unsigned i = 0; i < a.n; i++) a.own = (uint16_t)(a.own + a.len[i]);
  b.own = 0; for (unsigned i = 0; i < b.n; i++) b.own = (uint16_t)(b.own + b.len[i]);
  a.last_addr = a.n == 1 ? a.first_addr : canon(a.mem[a.n - 1]);
  b.last_addr = b.n == 1 ? b.first_addr : canon(b.mem[b.n - 1]);
  sa1_note_cpu_pattern(c, 3000, &a); feed_plain(ref, 3000, &a);
  sa1_note_cpu_cycle(c, 3000 + a.own, 8, 0x808000, SA1_CPU_CYCLE_NEXT); sa1_note_cpu_cycle(ref, 3000 + a.own, 8, 0x808000, SA1_CPU_CYCLE_NEXT);
  sa1_sync_at(c, 3000 + a.own, 0x808000);   /* the SA-1 now defers: it is behind, the log is looked at later */
  const bool deferred = c->deferred;
  const uint32_t entries = c->cpu_ring_count;
  sa1_note_cpu_pattern(c, 3000 + a.own, &b); feed_plain(ref, 3000 + a.own, &b);   /* the prediction was right */
  check(!deferred || c->deferred, "a right prediction does not catch the SA-1 up");
  check(!c->has_predicted, "the prediction is settled");
  CHECKF(c->cpu_ring_count <= entries + 1, "a right prediction adds at most the entry of the cycles after the first (%u -> %u)", entries, c->cpu_ring_count);
  uint32_t predicted = 0;
  for (uint32_t i = c->cpu_ring_first; i < c->cpu_ring_count; i++) predicted += R(c, i)->predicted;
  check(predicted == 0, "no predicted entry is left after the instruction's own first cycle");
  check(same_answers(c, ref, 2990, 3000 + a.own + b.own + 16, "right prediction"), "answers equal the plain log's");
  /* a wrong one (another length) is cut */
  Sa1Pattern w = b;
  sa1_note_cpu_cycle(c, 3000 + a.own + b.own, 6, 0x7e0000, SA1_CPU_CYCLE_NEXT); sa1_note_cpu_cycle(ref, 3000 + a.own + b.own, 6, 0x7e0000, SA1_CPU_CYCLE_NEXT);
  w.len[0] = 8; w.mem[0] = SA1_MEM_ROM; w.first_addr = 0x808000;
  w.own = 0; for (unsigned i = 0; i < w.n; i++) w.own = (uint16_t)(w.own + w.len[i]);
  w.last_addr = w.n == 1 ? w.first_addr : canon(w.mem[w.n - 1]);
  sa1_note_cpu_pattern(c, 3000 + a.own + b.own, &w); feed_plain(ref, 3000 + a.own + b.own, &w);
  predicted = 0;
  for (uint32_t i = c->cpu_ring_first; i < c->cpu_ring_count; i++) predicted += R(c, i)->predicted;
  check(predicted == 0, "a wrong prediction is cut by the instruction's first cycle");
  check(same_answers(c, ref, 2990, 3000 + a.own + b.own + w.own + 16, "wrong prediction"), "answers equal the plain log's");
  sa1_destroy(c); sa1_destroy(ref);
}

/* Grants: the same queries with grants off (every query a lookup) and on give the same answers. */
static void test_grants(void) {
  for (int seed = 0; seed < 30; seed++) {
    Sa1 *g = boot(bwram_a), *n = boot(bwram_b);
    Sa1Pattern kinds[3];
    for (int i = 0; i < 3; i++) random_pattern(&kinds[i]);
    uint64_t t = 1000;
    unsigned mism = 0;
    for (int step = 0; step < 60; step++) {
      const Sa1Pattern *p = &kinds[rnd() % 3];
      if (rnd() % 5 == 0) {   /* a stretch */
        const uint32_t len = rnd() % 2 ? 40 : 16;
        const int k = rnd() % 2 ? SA1_CPU_CYCLE_REFRESH : SA1_CPU_CYCLE_DMA;
        sa1_note_cpu_cycle(g, t, len, 0x808000, k); sa1_note_cpu_cycle(n, t, len, 0x808000, k);
        t += len;
      }
      sa1_note_cpu_pattern(g, t, p); sa1_note_cpu_pattern(n, t, p);
      t += p->own;
      /* the SA-1 asks about windows behind the log's end, in time order as it does, between the appends */
      for (int q = 0; q < 12; q++) {
        const uint64_t at = t - 1 - rnd() % 120, w = 2 + rnd() % 14;
        const int mem = 1 + (int)(rnd() % 3);
        s_grants_on = 1;
        const uint64_t x = cpu_busy_until(g, mem, at, at + w);
        s_grants_on = 0;
        const uint64_t y = cpu_busy_until(n, mem, at, at + w);
        s_grants_on = 1;
        if (x != y) mism++;
      }
    }
    CHECKF(mism == 0, "grants seed %d: %u queries answered differently from a lookup", seed, mism);
    sa1_destroy(g); sa1_destroy(n);
  }
  s_grants_on = -1;
}

int main(void) {
  test_block_composition();
  test_lock_from_record();
  test_answers();
  test_stretch_after();
  test_prediction();
  test_grants();
  if (fails) return 1;
  printf("SA-1 pattern locks: PASS shapes, lock cycles, answers equal to expanded cycles, stretches after a pattern, prediction, grants (late clamps %llu)\n",
         (unsigned long long)s_late_clamps);
  return 0;
}

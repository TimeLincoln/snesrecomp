/*
 * SA-1 measurement tooling (P0 of the SA-1 compilation plan). Included once by sa1.c; static, default off.
 * Nothing here changes what the SA-1 does: every hook only reads the model's state.
 *
 *   SNESRECOMP_SA1_P0_STATS=<file|->     counters, printed at exit (and by sa1_p0_report):
 *       - block candidates (straight-line runs between flow changes, taken branches, and instructions that stay
 *         interpreted), the length histogram, and for each block "would a batched quiet check say yes": the S-CPU's
 *         log has no cycle on the memories the block touches, no hole and no predicted cycle in
 *         [t0 - SKEW, t_end + REACH), per memory region and over the union of the regions, and the other conditions
 *         a compiled block would need (sync target, no interrupt source, no timer match in the run);
 *       - the SA-1 PCs executed (file <file>.pcs: pc, widths seen, executed/skipped instructions and clocks,
 *         wait-loop class), the share of instructions that run from RAM;
 *       - the wait-loop split: instructions and clocks executed and skipped in closed form in detected wait loops, and
 *         outside them.
 *   SNESRECOMP_SA1_TRACE_HASH=<file|->   FNV-1a over every SA-1 instruction at its commit: pc, A, X, Y, S, D, P, E,
 *       the pc after, the start and the end clock; a line every 2^20 instructions and a last one at exit.
 *   SNESRECOMP_SA1_P0_LOOPPCS=<file>     the .pcs file of an earlier run: classifies instructions as in a wait loop
 *       or not before they run, for the per-class block counters and for a callgrind run (the build
 *       -DSNESRECOMP_SA1_P0_SPLIT, or the env SNESRECOMP_SA1_P0_SPLIT=1, runs each instruction through one of three
 *       separate functions so the profiler attributes its host cost: p0_step_skipped_loop, p0_step_detected_loop,
 *       p0_step_work).
 * The counters are per process and keep no game data in the source.
 */
#ifndef SNESRECOMP_SA1_P0_H
#define SNESRECOMP_SA1_P0_H

enum { P0_STATS = 1, P0_TRACE = 2, P0_SPLIT = 4 };
enum { P0_CLS_WORK, P0_CLS_DETECTED, P0_CLS_SKIPPED, P0_NCLS };   /* by the loop sets of an earlier run */
enum {
  P0_Q_OK, P0_Q_IDLE_ON_MEM, P0_Q_IDLE_SHORT, P0_Q_NOCOVER, P0_Q_ENTRY_ON_MEM, P0_Q_HOLE, P0_Q_PREDICTED, P0_Q_LOGEND,
  P0_Q_N
};
static const char *const p0_q_name[P0_Q_N] = {
  "quiet", "S-CPU parked (idle wait) on a memory of the block", "idle wait ends inside the window",
  "log does not cover the window start (gap, or past the log end)", "S-CPU cycle on a memory of the block",
  "hole in the log (unlogged S-CPU stretch)", "predicted S-CPU cycle in the window", "log ends before the window ends"};
enum { P0_R_NONE, P0_R_TARGET, P0_R_IRQ, P0_R_TIMER, P0_R_N };   /* reasons left once the log says quiet */
static const char *const p0_r_name[P0_R_N] = {"admitted", "block ends after the sync target", "interrupt source set at entry",
                                              "timer match inside the block"};
static const uint32_t p0_sweep_b[] = {0, 8, 16, 32, 64};
enum { P0_NSWEEP = 5, P0_B = SA1_CPU_RING_SKEW, P0_F = 4, P0_MAXLEN = 255, P0_HIST = 12, P0_TABLE = 1 << 18, P0_SPECIAL = 8 };
static const char *const p0_special_name[P0_SPECIAL] = {"MMIO or unmapped access ($2200-$23FF)", "WAI", "STP", "BRK/COP",
                                                         "block move", "XCE", "interrupt entry", "other"};

typedef struct P0Cell { uint64_t n, ins, clk, hit_q, hit_all, ins_q, ins_all, clk_q, clk_all; } P0Cell;
typedef struct P0Pc {
  uint32_t pc;
  uint8_t used, mx, cls;
  uint64_t n, clk, skip_n, skip_clk;
} P0Pc;

static struct {
  uint64_t instr, clocks, idle_clocks, held_clocks;       /* committed (not skipped) */
  uint64_t waits_seen;
  uint8_t imask;                                          /* memories (bit per SA1_MEM_*) the instruction touched */
  /* block */
  struct { uint32_t n; uint32_t pc0; uint64_t t0, tend, tgt0, tm_at; uint8_t mask, cls; bool irq0; uint64_t waits; } blk;
  P0Cell cell[P0_NCLS][8];                                /* by class and memory combination (bits 1..3 >> 1) */
  P0Cell region[P0_NCLS][3];                              /* blocks touching ROM, BW-RAM, I-RAM: single-region check */
  P0Cell cause[P0_NCLS][P0_Q_N];
  P0Cell reason[P0_NCLS][P0_R_N];
  P0Cell nowait[P0_NCLS][4];                              /* blocks in which the model made no wait for the S-CPU (what a perfect check could admit): overall, ROM, BW-RAM, I-RAM */
  P0Cell sweep[P0_NCLS][P0_NSWEEP][4];                    /* log-quiet by how far before the block the window starts: all, ROM, BW-RAM, I-RAM */
  uint64_t hist_n[P0_NCLS][P0_HIST], hist_ins[P0_NCLS][P0_HIST];
  uint64_t blocks, hit_but_waited, miss_no_wait, hit_all_blocks, cut_by_cap;
  uint64_t special_n[P0_SPECIAL], special_clk[P0_SPECIAL];
  /* wait loops */
  uint64_t skipped_instr, skipped_clk, skips;
  P0Pc *pc;
  uint64_t pc_dropped;
  uint8_t *loop_bits;                                     /* 1 bit pair per pc24: detected, skipped (from the file) */
  uint32_t flags_on;
  /* trace hash */
  uint64_t hash, hash_n;
  FILE *trace_out, *stats_out;
  char stats_path[512];
  bool registered;
} p0;

static const char *const p0_v_name[P0_V_N] = {
  "warm-up (state not yet equal to the ones before: no period found)", "skipped in closed form (the visit that made the skip)",
  "refused: timer counters outside their period", "refused: log not quiet / not periodic (no environment)",
  "refused: environment ends before the iteration's reach", "refused: no room before the sync target / timer match",
  "refused: a longer period may fit"};
static uint64_t p0_visits[P0_V_N];
static const char *const p0_x_name[P0_X_N] = {"an interrupt entry", "a write by the SA-1 (memory or register with effects)", "an S-CPU access that may change what the SA-1 sees",
                                              "a new loop head (backward flow elsewhere)", "wait/stop, DMA, observer or capture on"};
static uint64_t p0_resets[P0_X_N], p0_reset_visits[P0_X_N];
static void p0_reset(int why, uint32_t visits) { p0_resets[why]++; p0_reset_visits[why] += visits; }
enum { P0_SYNC_HIST = 9 };
static uint64_t p0_sync_calls, p0_sync_n[P0_SYNC_HIST], p0_sync_ins[P0_SYNC_HIST];
static uint64_t p0_sync_begin(void);
static void p0_sync_end(uint64_t begin);
static void p0_visit(int outcome) { p0_visits[outcome]++; }
static void p0_loop_pc(uint32_t pc, bool skipped);
static void p0_report(FILE *f);
static void p0_atexit(void);

static uint64_t p0_sync_begin(void) { return p0.instr; }
/* executed instructions per call of the timed sync (the SA-1 is caught up lazily, to the S-CPU's clock at the latest call) */
static void p0_sync_end(uint64_t begin) {
  const uint64_t n = p0.instr - begin;
  static const uint8_t lim[P0_SYNC_HIST - 1] = {0, 1, 2, 4, 8, 16, 32, 64};
  int b = 0;
  while (b < P0_SYNC_HIST - 1 && n > lim[b]) b++;
  p0_sync_calls++;
  p0_sync_n[b]++;
  p0_sync_ins[b] += n;
}

static inline int p0_region(uint32_t a) {
  if ((a & 0x40fe00u) == 0x002200u) return 0;                      /* $2200-$23FF: registers */
  if (sa1_rom_address(a)) return SA1_MEM_ROM;
  if (sa1_bwram_address(a)) return SA1_MEM_BWRAM;
  if (sa1_iram_address(a)) return SA1_MEM_IRAM;
  return 0;
}

static void p0_note_access(uint32_t address) { p0.imask |= (uint8_t)(1u << p0_region(address)); }

static P0Pc *p0_pc_find(uint32_t pc) {
  if (!p0.pc) return NULL;
  uint32_t h = (pc * 2654435761u) >> 14 & (P0_TABLE - 1);
  for (uint32_t i = 0; i < 64; i++, h = (h + 1) & (P0_TABLE - 1)) {
    P0Pc *e = &p0.pc[h];
    if (!e->used) { e->used = 1; e->pc = pc; return e; }
    if (e->pc == pc) return e;
  }
  p0.pc_dropped++;
  return NULL;
}

static inline int p0_loop_class(uint32_t pc) {
  if (!p0.loop_bits) return P0_CLS_WORK;
  const uint8_t b = p0.loop_bits[pc >> 2] >> ((pc & 3u) * 2) & 3u;
  return b & 2 ? P0_CLS_SKIPPED : b & 1 ? P0_CLS_DETECTED : P0_CLS_WORK;
}

static void p0_loop_pc(uint32_t pc, bool skipped) {
  P0Pc *e = p0_pc_find(pc);
  if (e && e->cls < (skipped ? P0_CLS_SKIPPED : P0_CLS_DETECTED)) e->cls = skipped ? P0_CLS_SKIPPED : P0_CLS_DETECTED;
}

/* loop_skip made: `k` iterations of the recorded body skipped, `span` clocks in all. */
static void p0_loop_skipped(const Sa1 *sa1, uint32_t from, uint32_t to, uint64_t k, uint64_t span) {
  p0.skips++;
  p0.skipped_instr += k * (to - from);
  p0.skipped_clk += span;
  for (uint32_t r = from; r != to; r++) {
    const Sa1LoopRec *rec = &sa1->loop.rec[r % SA1_LOOP_RECS];
    if (g_rp_on) { int sp; uint32_t off; if (rp_sa1_loc(sa1, rec->pc, &sp, &off)) rp_sa1_skip(sp, off, (uint64_t)rec->clocks * k); }
    P0Pc *e = p0_pc_find(rec->pc);
    if (!e) continue;
    e->cls = P0_CLS_SKIPPED;
    e->skip_n += k;
    e->skip_clk += (uint64_t)rec->clocks * k;
  }
}

static void p0_loop_detected(const Sa1 *sa1, uint32_t from, uint32_t to) {
  for (uint32_t r = from; r != to; r++) p0_loop_pc(sa1->loop.rec[r % SA1_LOOP_RECS].pc, false);
}

/* ---- the batched quiet check (what sa1_quiet_until of the plan answers) ---------------------------------------------
 * The same questions as loop_quiet_until, with the reason for a no, and the idle waits (WAI) of the log as the plan
 * has them: a wait on a memory of the block is a no, one on another memory (or none) is free until it ends. */
static int p0_quiet(const Sa1 *sa1, uint64_t w0, unsigned mem, uint64_t need) {
  const uint32_t n = sa1->cpu_ring_count, first = sa1->cpu_ring_first;
  const Sa1IdleSpan *in = NULL;
  for (uint32_t i = sa1->idle_count, c = 0; i > 0 && c < SA1_IDLE_SPANS; --i, ++c) {
    const Sa1IdleSpan *s = &sa1->idle[(i - 1) % SA1_IDLE_SPANS];
    if (s->start <= w0 && w0 < s->end) { in = s; break; }
  }
  uint64_t end = 0;
  int cause = P0_Q_NOCOVER;
  if (!in) {
    if (n <= first) return P0_Q_NOCOVER;
    uint32_t lo = first, hi = n;
    while (lo < hi) {
      const uint32_t mid = lo + (hi - lo) / 2;
      if (RING(mid)->end + SA1_CPU_RING_SKEW > w0) hi = mid; else lo = mid + 1;
    }
    uint32_t a = lo;
    while (a < n && RING(a)->end + SA1_CPU_RING_SKEW <= w0) a++;
    while (a > first && RING(a - 1)->end + SA1_CPU_RING_SKEW > w0) a--;
    while (a < n && RING(a)->end <= w0) a++;
    if (a >= n || RING(a)->start > w0 || RING(a)->end <= w0) return P0_Q_NOCOVER;
#define BEFORE(k, m) ((k) < n ? RING(k)->before[m] : sa1->cpu_ring_before_end[m])
    uint32_t e_mem = n, e_hole = n;
    for (int pass = 0; pass < 2; pass++) {
      uint32_t l = a + pass, h = pass ? e_mem : n;
      while (l < h) {
        const uint32_t mid = l + (h - l) / 2;
        uint32_t d = 0;
        if (pass) d = BEFORE(mid + 1, 4) - BEFORE(a + 1, 4);
        else for (int m = 1; m < 4; m++) if (mem >> m & 1) d += BEFORE(mid + 1, m) - BEFORE(a, m);
        if (d) h = mid; else l = mid + 1;
      }
      if (pass) e_hole = l; else e_mem = l;
    }
#undef BEFORE
    uint32_t e_pred = n;
    if (sa1->has_predicted)
      for (uint32_t i = n; i > a && i + 8 > n; --i)
        if (RING(i - 1)->predicted && i - 1 < e_pred) e_pred = i - 1;
    uint32_t e = e_mem;
    cause = P0_Q_ENTRY_ON_MEM;
    if (e_hole < e) { e = e_hole; cause = P0_Q_HOLE; }
    if (e_pred < e) { e = e_pred; cause = P0_Q_PREDICTED; }
    if (e == n) cause = P0_Q_LOGEND;
    if (e <= a) return cause == P0_Q_LOGEND ? P0_Q_NOCOVER : cause;
    end = RING(e - 1)->end;
    if (e < n && RING(e)->start < end) end = RING(e)->start;
    if (end >= need) return P0_Q_OK;
    if (cause != P0_Q_LOGEND) return cause;
    /* the log ends: an idle wait that starts there goes on from it */
    in = NULL;
    for (uint32_t i = sa1->idle_count, c = 0; i > 0 && c < SA1_IDLE_SPANS; --i, ++c) {
      const Sa1IdleSpan *s = &sa1->idle[(i - 1) % SA1_IDLE_SPANS];
      if (s->start <= end + SA1_CPU_RING_SKEW && end < s->end) { in = s; break; }
    }
    if (!in) return P0_Q_LOGEND;
  }
  if (mem >> in->memory & 1) return P0_Q_IDLE_ON_MEM;
  uint64_t lim = in->end;
  for (uint32_t i = n; i > first; --i) {   /* a cycle logged inside the wait (a DMA slot) ends the stretch */
    const Sa1CpuCycle *c = RING(i - 1);
    if (c->end + SA1_CPU_RING_SKEW <= in->start) break;
    if (c->start < in->start || c->start >= lim) continue;
    lim = c->start;
  }
  return lim >= need ? P0_Q_OK : P0_Q_IDLE_SHORT;
}

static void p0_cell_add(P0Cell *c, uint64_t ins, uint64_t clk, bool q, bool all) {
  c->n++; c->ins += ins; c->clk += clk;
  if (q) { c->hit_q++; c->ins_q += ins; c->clk_q += clk; }
  if (all) { c->hit_all++; c->ins_all += ins; c->clk_all += clk; }
}

static int p0_hist_bucket(uint32_t n) {
  static const uint8_t lim[P0_HIST - 1] = {1, 2, 3, 4, 5, 8, 12, 16, 24, 32, 64};
  for (int i = 0; i < P0_HIST - 1; i++) if (n <= lim[i]) return i;
  return P0_HIST - 1;
}

static void p0_block_close(const Sa1 *sa1) {
  if (!p0.blk.n) return;
  const uint64_t t0 = p0.blk.t0, tend = p0.blk.tend, clk = tend - t0, ins = p0.blk.n;
  const unsigned mem = p0.blk.mask & ~1u;
  const int cls = p0.blk.cls;
  const uint64_t w0 = t0 > P0_B ? t0 - P0_B : 0, need = tend + P0_F;
  const int why = p0_quiet(sa1, w0, mem, need);
  const bool q = why == P0_Q_OK;
  int reason = P0_R_NONE;
  if (q) {
    if (need + SA1_MASTER_CLOCKS_PER_CPU_CYCLE > p0.blk.tgt0) reason = P0_R_TARGET;
    else if (p0.blk.irq0) reason = P0_R_IRQ;
    else if (p0.blk.tm_at != UINT64_MAX && p0.blk.tm_at <= need) reason = P0_R_TIMER;
  }
  const bool all = q && reason == P0_R_NONE;
  p0.blocks++;
  p0_cell_add(&p0.cell[cls][(p0.blk.mask >> 1) & 7], ins, clk, q, all);
  for (int r = 0; r < 3; r++) {
    const unsigned bit = 2u << r;   /* ROM (1), BW-RAM (2), I-RAM (3) */
    if (!(p0.blk.mask & bit)) continue;
    const bool rq = p0_quiet(sa1, w0, bit, need) == P0_Q_OK;
    p0_cell_add(&p0.region[cls][r], ins, clk, rq, rq && reason == P0_R_NONE);
  }
  for (int b = 0; b < P0_NSWEEP; b++) {
    const uint64_t wb = t0 > p0_sweep_b[b] ? t0 - p0_sweep_b[b] : 0;
    p0_cell_add(&p0.sweep[cls][b][0], ins, clk, p0_quiet(sa1, wb, mem, need) == P0_Q_OK, false);
    for (int r = 0; r < 3; r++)
      if (p0.blk.mask & (2u << r)) p0_cell_add(&p0.sweep[cls][b][1 + r], ins, clk, p0_quiet(sa1, wb, 2u << r, need) == P0_Q_OK, false);
  }
  p0_cell_add(&p0.nowait[cls][0], ins, clk, p0.blk.waits == 0, false);
  for (int r = 0; r < 3; r++)
    if (p0.blk.mask & (2u << r)) p0_cell_add(&p0.nowait[cls][1 + r], ins, clk, p0.blk.waits == 0, false);
  p0_cell_add(&p0.cause[cls][why], ins, clk, q, all);
  if (q) p0_cell_add(&p0.reason[cls][reason], ins, clk, q, all);
  const int hb = p0_hist_bucket(p0.blk.n);
  p0.hist_n[cls][hb]++;
  p0.hist_ins[cls][hb] += ins;
  if (q && p0.blk.waits) p0.hit_but_waited++;      /* the check said no waits and the model waited: must stay 0 */
  if (!q && !p0.blk.waits) p0.miss_no_wait++;      /* conservative misses */
  if (all) p0.hit_all_blocks++;
  p0.blk.n = 0;
}

static void p0_special(const Sa1 *sa1, int kind, uint64_t clk) {
  p0_block_close(sa1);
  p0.special_n[kind]++;
  p0.special_clk[kind] += clk;
}

static uint32_t p0_irq_sources(const Sa1 *sa1) {
  const Sa1Io *io = &sa1->io;
  return (io->sa1_nmi_enable && io->sa1_nmi_flag) || (io->timer_irq_enable && io->timer_irq_flag) ||
         (io->dma_irq_enable && io->dma_irq_flag) || (io->sa1_irq_enable && io->sa1_irq_flag);
}

static void p0_hash_word(uint64_t w) { p0.hash = (p0.hash ^ w) * 0x100000001b3ull; }

/* The hash covers every SA-1 instruction as if stepped: an instruction skipped in closed form (loop_skip) is hashed from the
 * recorded iteration with its clocks moved, so the hash does not depend on which iterations a skip took. */
typedef struct { uint64_t w0, w1, w2, start, end; } P0Tr;
static P0Tr p0_tr[SA1_LOOP_RECS];
static void p0_trace_emit(const P0Tr *r, uint64_t shift) {
  p0_hash_word(r->w0);
  p0_hash_word(r->w1);
  p0_hash_word(r->w2);
  p0_hash_word(r->start + shift);
  p0_hash_word(r->end + shift);
  if (!(++p0.hash_n & 0xfffffu) && p0.trace_out) {
    fprintf(p0.trace_out, "sa1_trace_hash_at instructions=%llu hash=%016llx\n", (unsigned long long)p0.hash_n, (unsigned long long)p0.hash);
    fflush(p0.trace_out);
  }
}

static void p0_trace_commit(const Sa1 *sa1, uint32_t pc, bool interrupt, uint64_t start, uint64_t end) {
  const Interp816 *c = sa1->cpu;
  const uint8_t p = (uint8_t)(c->n << 7 | c->v << 6 | c->mf << 5 | c->xf << 4 | c->d << 3 | c->i << 2 | c->z << 1 | c->c);
  P0Tr *r = &p0_tr[p0.hash_n % SA1_LOOP_RECS];
  r->w0 = (uint64_t)pc | (uint64_t)p << 24 | (uint64_t)c->e << 32 | (uint64_t)interrupt << 33 |
          (uint64_t)(((uint32_t)c->k << 16) | c->pc) << 40;
  r->w1 = (uint64_t)c->a | (uint64_t)c->x << 16 | (uint64_t)c->y << 32 | (uint64_t)c->sp << 48;
  r->w2 = (uint64_t)c->dp;
  r->start = start;
  r->end = end;
  p0_trace_emit(r, 0);
}

/* loop_skip is about to skip `k` iterations of `ninstr` instructions, `period` clocks each: the last `ninstr` committed
 * instructions are the iteration. */
static void p0_trace_skipped(uint32_t ninstr, uint64_t k, uint64_t period) {
  if (!(g_sa1_p0 & P0_TRACE) || ninstr > SA1_LOOP_RECS || p0.hash_n < ninstr) return;
  const uint64_t n0 = p0.hash_n;
  P0Tr it[SA1_LOOP_RECS];
  for (uint32_t i = 0; i < ninstr; i++) it[i] = p0_tr[(n0 - ninstr + i) % SA1_LOOP_RECS];
  for (uint64_t j = 1; j <= k; j++)
    for (uint32_t i = 0; i < ninstr; i++) { p0_trace_emit(&it[i], j * period); p0_tr[(p0.hash_n - 1) % SA1_LOOP_RECS] = it[i]; p0_tr[(p0.hash_n - 1) % SA1_LOOP_RECS].start += j * period; p0_tr[(p0.hash_n - 1) % SA1_LOOP_RECS].end += j * period; }
}

/* loop_replay ran one iteration of `ninstr` instructions (starts[i], ends[i]): hashed as the instructions committed, from the
 * ones the last iteration left (the registers are the same each iteration). */
static void p0_trace_replay(uint32_t ninstr, const uint64_t *starts, const uint64_t *ends) {
  if (!(g_sa1_p0 & P0_TRACE) || ninstr > SA1_LOOP_RECS || p0.hash_n < ninstr) return;
  const uint64_t n0 = p0.hash_n;
  P0Tr it[SA1_LOOP_RECS];
  for (uint32_t i = 0; i < ninstr; i++) it[i] = p0_tr[(n0 - ninstr + i) % SA1_LOOP_RECS];
  for (uint32_t i = 0; i < ninstr; i++) {
    it[i].start = starts[i];
    it[i].end = ends[i];
    p0_trace_emit(&it[i], 0);
    p0_tr[(p0.hash_n - 1) % SA1_LOOP_RECS] = it[i];
  }
}

/* The instruction at `pc` (with the widths `mx`) has just committed. `target`: the clock this sync runs the SA-1 to. */
static void p0_commit(const Sa1 *sa1, uint32_t pc, uint8_t mx, uint8_t e, bool interrupt, int cycles, uint32_t clocks,
                      uint64_t target) {
  const uint64_t start = sa1->step.start, end = sa1->master_clock;
  if (g_sa1_p0 & P0_TRACE) p0_trace_commit(sa1, pc, interrupt, start, end);
  if (!(g_sa1_p0 & P0_STATS)) return;
  (void)cycles;
  p0.instr++;
  p0.clocks += clocks;
  P0Pc *t = p0_pc_find(pc);
  if (t) { t->n++; t->clk += clocks; t->mx |= (uint8_t)(1u << (mx | (e ? 4 : 0)) & 0xff); }
  const uint8_t mask = p0.imask;
  const uint8_t op = sa1->first_read;
  int special = -1;
  if (interrupt) special = 6;
  else if (mask & 1) special = 0;
  else switch (op) {
    case 0xcb: special = 1; break;
    case 0xdb: special = 2; break;
    case 0x00: case 0x02: special = 3; break;
    case 0x44: case 0x54: special = 4; break;
    case 0xfb: special = 5; break;
    default: break;
  }
  if (p0.blk.n && start != p0.blk.tend) p0_block_close(sa1);   /* the clock moved between them (idle cycles, a skip) */
  if (special >= 0) {
    p0_special(sa1, special, end - start);
    p0.waits_seen = g_p0_waits;
    return;
  }
  if (!p0.blk.n) {
    p0.blk.t0 = start;
    p0.blk.pc0 = pc;
    p0.blk.tgt0 = target;
    p0.blk.mask = 0;
    p0.blk.waits = 0;
    p0.blk.cls = (uint8_t)p0_loop_class(pc);
    p0.blk.irq0 = p0_irq_sources(sa1) != 0;
    const uint64_t tm = timer_clocks_to_match(sa1);
    p0.blk.tm_at = tm == UINT64_MAX ? UINT64_MAX : start + tm;
  }
  p0.blk.n++;
  p0.blk.mask |= mask;
  p0.blk.tend = end;
  p0.blk.waits += g_p0_waits - p0.waits_seen;
  p0.waits_seen = g_p0_waits;
  bool ends = changes_flow(op) || ends_in_taken_branch(sa1, cycles);
  if (!ends && p0.blk.n >= P0_MAXLEN) { ends = true; p0.cut_by_cap++; }
  if (ends) p0_block_close(sa1);
}

static int p0_split_class(const Sa1 *sa1) {
  return p0_loop_class(((uint32_t)sa1->cpu->k << 16) | sa1->cpu->pc);
}

static const char *const p0_cls_name[P0_NCLS] = {"outside wait loops (work)", "in loops detected but never skipped",
                                                  "in loops skipped in closed form at least once"};
static const char *const p0_mem_name[8] = {"none", "ROM", "BW-RAM", "ROM+BW-RAM", "I-RAM", "ROM+I-RAM", "BW-RAM+I-RAM",
                                           "ROM+BW-RAM+I-RAM"};

static double p0_pct(uint64_t a, uint64_t b) { return b ? 100.0 * (double)a / (double)b : 0.0; }

static int p0_cmp_pc(const void *a, const void *b) {
  const P0Pc *x = a, *y = b;
  return x->pc < y->pc ? -1 : x->pc > y->pc;
}

static int p0_cmp_u64(const void *a, const void *b) {
  const uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
  return x < y ? 1 : x > y ? -1 : 0;
}

static void p0_write_pcs(const char *path) {
  FILE *f = fopen(path, "w");
  if (!f || !p0.pc) { if (f) fclose(f); return; }
  uint32_t n = 0;
  P0Pc *v = malloc(sizeof(P0Pc) * P0_TABLE);
  if (!v) { fclose(f); return; }
  for (uint32_t i = 0; i < P0_TABLE; i++) if (p0.pc[i].used) v[n++] = p0.pc[i];
  qsort(v, n, sizeof *v, p0_cmp_pc);
  fprintf(f, "# pc24 widths(bit = M<<1|X, +4 for E) executed clocks skipped skipped_clocks class(w work, d detected, s skipped-loop)\n");
  for (uint32_t i = 0; i < n; i++)
    fprintf(f, "%06x %02x %llu %llu %llu %llu %c\n", v[i].pc, v[i].mx, (unsigned long long)v[i].n, (unsigned long long)v[i].clk,
            (unsigned long long)v[i].skip_n, (unsigned long long)v[i].skip_clk, "wds"[v[i].cls]);
  free(v);
  fclose(f);
}

static void p0_report(FILE *f) {
  if (g_sa1_p0 & P0_TRACE) {
    FILE *o = p0.trace_out ? p0.trace_out : f;
    fprintf(o, "sa1_trace_hash=%016llx instructions=%llu\n", (unsigned long long)p0.hash, (unsigned long long)p0.hash_n);
  }
  if (!(g_sa1_p0 & P0_STATS)) return;
  fprintf(f, "P0 instructions=%llu clocks=%llu idle_clocks=%llu held_clocks=%llu blocks=%llu cut_by_cap=%llu\n",
          (unsigned long long)p0.instr, (unsigned long long)p0.clocks, (unsigned long long)p0.idle_clocks,
          (unsigned long long)p0.held_clocks, (unsigned long long)p0.blocks, (unsigned long long)p0.cut_by_cap);
  fprintf(f, "P0 soundness: blocks the check says quiet that the model made wait=%llu (must be 0); blocks not quiet with no wait=%llu\n",
          (unsigned long long)p0.hit_but_waited, (unsigned long long)p0.miss_no_wait);
  /* instruction kinds that stay interpreted */
  fprintf(f, "P0 interpreted-only instructions (end a block, never compiled):\n");
  for (int k = 0; k < P0_SPECIAL; k++)
    if (p0.special_n[k]) fprintf(f, "P0   %-40s n=%llu clocks=%llu\n", p0_special_name[k], (unsigned long long)p0.special_n[k], (unsigned long long)p0.special_clk[k]);
  for (int cls = 0; cls < P0_NCLS; cls++) {
    uint64_t nb = 0, ni = 0, nc = 0, hq = 0, ha = 0, iq = 0, ia = 0, cq = 0, ca = 0;
    for (int m = 0; m < 8; m++) {
      const P0Cell *c = &p0.cell[cls][m];
      nb += c->n; ni += c->ins; nc += c->clk; hq += c->hit_q; ha += c->hit_all; iq += c->ins_q; ia += c->ins_all; cq += c->clk_q; ca += c->clk_all;
    }
    if (!nb) continue;
    fprintf(f, "P0 [%s] blocks=%llu instructions=%llu clocks=%llu mean_length=%.2f\n", p0_cls_name[cls], (unsigned long long)nb,
            (unsigned long long)ni, (unsigned long long)nc, (double)ni / (double)nb);
    fprintf(f, "P0   overall: log quiet: blocks %.2f%% instructions %.2f%% clocks %.2f%%; all conditions: blocks %.2f%% instructions %.2f%% clocks %.2f%%\n",
            p0_pct(hq, nb), p0_pct(iq, ni), p0_pct(cq, nc), p0_pct(ha, nb), p0_pct(ia, ni), p0_pct(ca, nc));
    fprintf(f, "P0   by memory combination of the block (blocks, instructions, clocks, quiet %% of blocks/instructions/clocks, all %% of blocks):\n");
    for (int m = 1; m < 8; m++) {
      const P0Cell *c = &p0.cell[cls][m];
      if (c->n) fprintf(f, "P0     %-18s %llu %llu %llu  %.2f %.2f %.2f  %.2f\n", p0_mem_name[m], (unsigned long long)c->n, (unsigned long long)c->ins,
                        (unsigned long long)c->clk, p0_pct(c->hit_q, c->n), p0_pct(c->ins_q, c->ins), p0_pct(c->clk_q, c->clk), p0_pct(c->hit_all, c->n));
    }
    fprintf(f, "P0   single-region check, blocks touching the region (blocks, instructions, clocks, quiet %% of blocks/instructions/clocks, all %%):\n");
    static const char *const rn[3] = {"ROM", "BW-RAM", "I-RAM"};
    for (int r = 0; r < 3; r++) {
      const P0Cell *c = &p0.region[cls][r];
      if (c->n) fprintf(f, "P0     %-18s %llu %llu %llu  %.2f %.2f %.2f  %.2f\n", rn[r], (unsigned long long)c->n, (unsigned long long)c->ins,
                        (unsigned long long)c->clk, p0_pct(c->hit_q, c->n), p0_pct(c->ins_q, c->ins), p0_pct(c->clk_q, c->clk), p0_pct(c->hit_all, c->n));
    }
    fprintf(f, "P0   why the log says no (blocks, instructions, share of instructions):\n");
    for (int q = 0; q < P0_Q_N; q++) {
      const P0Cell *c = &p0.cause[cls][q];
      if (c->n) fprintf(f, "P0     %-62s %llu %llu %.2f%%\n", p0_q_name[q], (unsigned long long)c->n, (unsigned long long)c->ins, p0_pct(c->ins, ni));
    }
    fprintf(f, "P0   log-quiet by window start before the block (clocks): overall / ROM / BW-RAM / I-RAM, %% of blocks (instructions)\n");
    for (int b = 0; b < P0_NSWEEP; b++) {
      fprintf(f, "P0     B=%-3u", p0_sweep_b[b]);
      for (int r = 0; r < 4; r++) fprintf(f, "  %6.2f (%6.2f)", p0_pct(p0.sweep[cls][b][r].hit_q, p0.sweep[cls][b][r].n), p0_pct(p0.sweep[cls][b][r].ins_q, p0.sweep[cls][b][r].ins));
      fprintf(f, "\n");
    }
    fprintf(f, "P0   blocks with no wait at all made for the S-CPU (the most any check could admit): overall / ROM / BW-RAM / I-RAM, %% of blocks (instructions)\n");
    fprintf(f, "P0    ");
    for (int r = 0; r < 4; r++) fprintf(f, "  %6.2f (%6.2f)", p0_pct(p0.nowait[cls][r].hit_q, p0.nowait[cls][r].n), p0_pct(p0.nowait[cls][r].ins_q, p0.nowait[cls][r].ins));
    fprintf(f, "\n");
    fprintf(f, "P0   of the quiet blocks, what else decides (blocks, instructions):\n");
    for (int r = 0; r < P0_R_N; r++) {
      const P0Cell *c = &p0.reason[cls][r];
      if (c->n) fprintf(f, "P0     %-62s %llu %llu\n", p0_r_name[r], (unsigned long long)c->n, (unsigned long long)c->ins);
    }
    fprintf(f, "P0   length histogram (<=1 2 3 4 5 8 12 16 24 32 64 more): blocks / instructions\n");
    for (int h = 0; h < P0_HIST; h++) fprintf(f, "P0     bucket %2d blocks %llu instructions %llu\n", h, (unsigned long long)p0.hist_n[cls][h], (unsigned long long)p0.hist_ins[cls][h]);
  }
  /* wait loops and PC set from the per-PC table */
  uint64_t cn[P0_NCLS] = {0}, cc[P0_NCLS] = {0}, sn[P0_NCLS] = {0}, sc[P0_NCLS] = {0}, pcs = 0, ram_n = 0, ram_pcs = 0, iram_n = 0, bw_n = 0;
  uint64_t top2048 = 0, all_n = 0;
  if (p0.pc) {
    for (uint32_t i = 0; i < P0_TABLE; i++) {
      const P0Pc *e = &p0.pc[i];
      if (!e->used) continue;
      pcs++;
      cn[e->cls] += e->n; cc[e->cls] += e->clk; sn[e->cls] += e->skip_n; sc[e->cls] += e->skip_clk;
      all_n += e->n;
      if (sa1_iram_address(e->pc)) { ram_pcs++; ram_n += e->n; iram_n += e->n; }
      else if (sa1_bwram_address(e->pc)) { ram_pcs++; ram_n += e->n; bw_n += e->n; }
    }
    /* the share of clocks of the 2048 most expensive PCs */
    uint64_t *cl = malloc(sizeof(uint64_t) * pcs), tot = 0;
    if (cl) {
      uint32_t k = 0;
      for (uint32_t i = 0; i < P0_TABLE; i++) if (p0.pc[i].used) { cl[k++] = p0.pc[i].clk; tot += p0.pc[i].clk; }
      qsort(cl, k, sizeof *cl, p0_cmp_u64);
      for (uint32_t i = 0; i < k && i < 2048; i++) top2048 += cl[i];
      free(cl);
      fprintf(f, "P0 distinct SA-1 PCs=%llu (dropped %llu); top 2048 PCs hold %.2f%% of executed clocks\n", (unsigned long long)pcs,
              (unsigned long long)p0.pc_dropped, p0_pct(top2048, tot));
    }
  }
  fprintf(f, "P0 RAM-resident: instructions %llu of %llu (%.3f%%): I-RAM %llu, BW-RAM %llu; distinct PCs %llu\n", (unsigned long long)ram_n,
          (unsigned long long)all_n, p0_pct(ram_n, all_n), (unsigned long long)iram_n, (unsigned long long)bw_n, (unsigned long long)ram_pcs);
  fprintf(f, "P0 wait-loop split (classes by the loop PCs the run found; executed = run by the model, skipped = closed form):\n");
  for (int c = 0; c < P0_NCLS; c++)
    fprintf(f, "P0   %-48s executed: instructions %llu clocks %llu   skipped: instructions %llu clocks %llu\n", p0_cls_name[c],
            (unsigned long long)cn[c], (unsigned long long)cc[c], (unsigned long long)sn[c], (unsigned long long)sc[c]);
  fprintf(f, "P0 S-CPU log: BUS cycles on ROM %llu (%llu clocks), BW-RAM %llu, I-RAM %llu, other %llu; model waits made for the S-CPU: %llu SA-1 cycles\n",
          (unsigned long long)g_p0_cpu_cycles[SA1_MEM_ROM], (unsigned long long)g_p0_cpu_clocks[SA1_MEM_ROM], (unsigned long long)g_p0_cpu_cycles[SA1_MEM_BWRAM],
          (unsigned long long)g_p0_cpu_cycles[SA1_MEM_IRAM], (unsigned long long)g_p0_cpu_cycles[SA1_MEM_OTHER], (unsigned long long)g_p0_waits);
  fprintf(f, "P0 sync calls=%llu; executed instructions per call (<=0 1 2 4 8 16 32 64 more): calls / instructions\n", (unsigned long long)p0_sync_calls);
  for (int b = 0; b < P0_SYNC_HIST; b++) fprintf(f, "P0   bucket %d calls %llu instructions %llu\n", b, (unsigned long long)p0_sync_n[b], (unsigned long long)p0_sync_ins[b]);
  fprintf(f, "P0 wait-loop head visits (one per executed iteration of a loop; the skip itself covers more iterations):\n");
  for (int v = 0; v < P0_V_N; v++) fprintf(f, "P0   %-72s %llu\n", p0_v_name[v], (unsigned long long)p0_visits[v]);
  fprintf(f, "P0 loop history discarded (count, and the visits it held) because of:\n");
  for (int x = 0; x < P0_X_N; x++) fprintf(f, "P0   %-60s %llu %llu\n", p0_x_name[x], (unsigned long long)p0_resets[x], (unsigned long long)p0_reset_visits[x]);
  fprintf(f, "P0   skips=%llu skipped_instructions=%llu skipped_clocks=%llu (exact: from loop_skip)\n", (unsigned long long)p0.skips,
          (unsigned long long)p0.skipped_instr, (unsigned long long)p0.skipped_clk);
  fflush(f);
}

static void p0_atexit(void) {
  FILE *f = stderr;
  if (p0.stats_path[0] && strcmp(p0.stats_path, "-")) f = fopen(p0.stats_path, "w");
  if (!f) f = stderr;
  p0_report(f);
  if (f != stderr) fclose(f);
  if ((g_sa1_p0 & P0_STATS) && p0.stats_path[0] && strcmp(p0.stats_path, "-")) {
    char pcs[560];
    snprintf(pcs, sizeof pcs, "%s.pcs", p0.stats_path);
    p0_write_pcs(pcs);
  }
  if (p0.trace_out && p0.trace_out != stderr) fclose(p0.trace_out);
  p0.trace_out = NULL;
}

static void p0_load_loop_pcs(const char *path) {
  FILE *f = fopen(path, "r");
  if (!f) { fprintf(stderr, "SA1 P0: cannot read %s\n", path); return; }
  p0.loop_bits = calloc((size_t)1 << 22, 1);   /* 2 bits per pc24 */
  char line[256];
  while (p0.loop_bits && fgets(line, sizeof line, f)) {
    unsigned pc, mx; unsigned long long a, b, c, d; char k;
    if (line[0] == '#' || sscanf(line, "%x %x %llu %llu %llu %llu %c", &pc, &mx, &a, &b, &c, &d, &k) != 7) continue;
    if (k == 's') p0.loop_bits[pc >> 2] |= (uint8_t)(3u << ((pc & 3u) * 2));
    else if (k == 'd') p0.loop_bits[pc >> 2] |= (uint8_t)(1u << ((pc & 3u) * 2));
  }
  fclose(f);
}

/* Called by sa1_create: the env decides what is on (read at every create so tests can switch it). */
static void p0_init(void) {
  free(p0.pc);
  free(p0.loop_bits);
  if (p0.trace_out && p0.trace_out != stderr) fclose(p0.trace_out);
  memset(&p0, 0, sizeof p0);
  g_p0_waits = 0;
  memset(p0_visits, 0, sizeof p0_visits); memset(p0_resets, 0, sizeof p0_resets); memset(p0_reset_visits, 0, sizeof p0_reset_visits);
  memset(p0_sync_n, 0, sizeof p0_sync_n); memset(p0_sync_ins, 0, sizeof p0_sync_ins); p0_sync_calls = 0;
  memset(g_p0_cpu_cycles, 0, sizeof g_p0_cpu_cycles); memset(g_p0_cpu_clocks, 0, sizeof g_p0_cpu_clocks);
  g_sa1_p0 = 0;
  const char *st = getenv("SNESRECOMP_SA1_P0_STATS"), *tr = getenv("SNESRECOMP_SA1_TRACE_HASH"), *lp = getenv("SNESRECOMP_SA1_P0_LOOPPCS");
  if (st && *st) {
    g_sa1_p0 |= P0_STATS;
    snprintf(p0.stats_path, sizeof p0.stats_path, "%s", st);
    p0.pc = calloc(P0_TABLE, sizeof(P0Pc));
    if (!p0.pc) g_sa1_p0 &= ~(unsigned)P0_STATS;
  }
  if (tr && *tr) {
    g_sa1_p0 |= P0_TRACE;
    p0.hash = 0xcbf29ce484222325ull;
    p0.trace_out = strcmp(tr, "-") ? fopen(tr, "w") : stderr;
    if (!p0.trace_out) p0.trace_out = stderr;
  }
  if (lp && *lp) p0_load_loop_pcs(lp);
#ifdef SNESRECOMP_SA1_P0_SPLIT
  g_sa1_p0 |= P0_SPLIT;
#else
  if (getenv("SNESRECOMP_SA1_P0_SPLIT")) g_sa1_p0 |= P0_SPLIT;
#endif
  static bool registered;
  if (g_sa1_p0 && !registered) { registered = true; atexit(p0_atexit); }
}

#endif

/*
 * Compiled SA-1 code: the runtime half (designs/sa1-compile.md). Included by sa1.c after sa1_step and before sa1_sync_timed,
 * because it uses the file-static model of the SA-1 (access_cycles_at, fetch_cycles, cpu_busy_until through them,
 * timer_advance, sa1_bus_read_raw / sa1_bus_write_raw, sa1_step for interrupt entries): a compiled instruction is timed by the
 * same functions the interpreter times it with, so waits, the ROM controller and the S-CPU priority rules cannot differ.
 *
 * What is NOT here any more: a per-instruction record/buffer/commit pass. Generated functions carry the timing inline
 * (sa1_compiled.h); this file has the slow paths they call, the run loop, entering/leaving a compiled run (the register
 * conversion Interp816 <-> CpuState happens there, once per run), the due/limit computation and the dispatch table.
 */

#if defined(__GNUC__) || defined(__clang__)
#define SA1C_WEAK __attribute__((weak))
#else
#define SA1C_WEAK
#endif

const Sa1cTable *sa1c_generated_table(void) SA1C_WEAK;
const Sa1cTable *sa1c_generated_table(void) { return NULL; }

_Static_assert(sizeof(Sa1cPf) == sizeof(Sa1RomPrefetch), "Sa1cPf mirrors Sa1RomPrefetch");
_Static_assert(offsetof(Sa1cPf, next) == offsetof(Sa1RomPrefetch, next), "Sa1cPf.next");
_Static_assert(offsetof(Sa1cPf, branch_read) == offsetof(Sa1RomPrefetch, branch_read), "Sa1cPf.branch_read");
_Static_assert(offsetof(Sa1cPf, branch) == offsetof(Sa1RomPrefetch, branch), "Sa1cPf.branch");
_Static_assert(offsetof(Sa1cWord, ready) == offsetof(Sa1RomWord, ready) && offsetof(Sa1cWord, valid) == offsetof(Sa1RomWord, valid), "Sa1cWord");
_Static_assert((int)SA1C_M_ROM == (int)SA1_MEM_ROM && (int)SA1C_M_BWRAM == (int)SA1_MEM_BWRAM && (int)SA1C_M_IRAM == (int)SA1_MEM_IRAM, "memory ids");

static inline Sa1C *sa1c_S(CpuState *cpu) { return (Sa1C *)(void *)cpu; }

/* ---- Side-effect-free peek (the sa1_bus_read_raw map without register effects and extra_cycles) ----------------------------- */

static inline bool sa1c_is_reg(uint32_t a) { return (a & 0x7f0000u) < 0x400000u && (uint16_t)a >= 0x2200 && (uint16_t)a < 0x2400; }

static uint8_t sa1c_peek_raw(Sa1 *sa1, uint32_t address, uint8_t open_bus) {
  const uint8_t bank = (uint8_t)(address >> 16), canonical = bank & 0x7f;
  const uint16_t lo = (uint16_t)address;
  if (canonical < 0x40 && (lo < 0x0800 || (lo >= 0x3000 && lo < 0x3800))) return iram_read(sa1, lo);
  if (canonical < 0x40 && lo >= 0x6000 && lo < 0x8000) return bwram_read_sa1_window(sa1, lo);
  if (bank >= 0x40 && bank < 0x60) return bwram_read_raw(sa1, ((uint32_t)(bank - 0x40) << 16) | lo);
  if (bank >= 0x60 && bank < 0x70) return bwram_read_bitmap(sa1, ((uint32_t)(bank - 0x60) << 16) | lo);
  return rom_cpu_read(sa1, bank, lo, open_bus);
}

/* ---- Limits, devices ------------------------------------------------------------------------------------------------------ */

/* lim[mem]: the latest clock an access on `mem` may end at: min(the grant, lim_time). A memory without a usable grant gets 0, so
 * every access takes the slow path (which asks the log and makes a grant). */
static void sa1c_refresh(Sa1C *S) {
  const Sa1 *sa1 = S->sa1;
  S->lim[SA1C_M_OTHER] = S->lim_time;
  for (unsigned m = 1; m < 4; m++) {
    uint64_t l = sa1->grant_until[m];
    if (!l || sa1->grant_from[m] > S->clk) { S->lim[m] = 0; continue; }
    S->lim[m] = l < S->lim_time ? l : S->lim_time;
  }
}

/* Events that the compiled tier does not time itself pull the limits to zero: the next instruction start finds nothing it may do
 * and stops (rule 6: handled where it changes). */
static void sa1c_pull(Sa1C *S) {
  S->lim_time = 0;
  S->due = 0;
  S->ldue = 0;
  S->lim[0] = S->lim[1] = S->lim[2] = S->lim[3] = 0;
}

/* The last clock any access of this run may end at: before the catch-up target and before the next timer match (the interpreter
 * makes the instruction a flag rises in, with its poll).
 * HOOK (two-way queue, designs/sa1-compile.md section 5): interrupt sources announce themselves as queue entries with a raise
 * time T; then `due` here is min(target, timer match, the head entry's take edge) and sa1c_iedge recomputes the take edge at an
 * I-bit change. Until the S-CPU's writes to $2200 etc. publish (LATER.md, SA-1 catch-up decision 2) they catch the SA-1 up
 * before they take effect, so nothing is raised inside a run and this stays as it is. The published S-CPU log is read only
 * through the grants (lim[]): a compare against grant_until, which is min(next entry on the memory, the log's end = frontier). */
static void sa1c_set_limits(Sa1C *S, uint64_t target) {
  const Sa1 *sa1 = S->sa1;
  uint64_t lt = target ? target - 1 : 0;
  const uint64_t t = timer_clocks_to_match(sa1);
  if (t == 0) lt = 0;
  else if (t != UINT64_MAX && S->dev_clk + t - 1 < lt) lt = S->dev_clk + t - 1;
  S->lim_time = lt;
  S->due = lt;
  S->ldue = S->lh_on ? 0 : lt;   /* a backward flow into a wait-loop candidate stops the run while the loop engine may take the loop over */
  sa1c_refresh(S);
}

/* Bring the timer to the clock the current instruction started at, before a register access sees the devices. */
static void sa1c_dev_sync(Sa1C *S) {
  Sa1 *sa1 = S->sa1;
  if (S->t0 > S->dev_clk) {
    timer_advance(sa1, (uint32_t)(S->t0 - S->dev_clk));
    S->dev_clk = S->t0;
  }
  sa1->master_clock = S->t0;
}

void sa1c_pf_save(Sa1C *S) {
  if (S->pfu_t0 != S->t0) { memcpy(&S->pfu, S->pf, sizeof S->pfu); S->pfu_t0 = S->t0; }
}

/* A stop: the ROM controller and the clock go back to the instruction's start (the function restores its registers). */
enum { WS_NOCOMP, WS_NR_OFF, WS_NR_PARTIAL, WS_HW, WS_LOOP, WS_POLL_RISE, WS_INT_ENTRY, WS_NO_ENTRY, WS_LIM_TARGET, WS_LIM_TIMER, WS_LIM_REGWRITE, WS_LEFT_UNCOMPILED, WS_IEDGE, WS_NOPROG, WS_LOOP_EXIT, WS_N };
void sa1c_undo(Sa1C *S) {
  if (S->pfu_t0 == S->t0) memcpy(S->pf, &S->pfu, sizeof *S->pf);
  S->clk = S->t0;
  S->ob = S->ob0;   /* the instruction is not made: the bus value it saw first is the one before it */
  S->stops++;
  if (__builtin_expect(g_why_on, 0)) g_why_stop = S->lim_time == 0 ? WS_LIM_REGWRITE : S->target && S->lim_time == S->target - 1 ? WS_LIM_TARGET : WS_LIM_TIMER;
}

/* ---- SNESRECOMP_SA1_WHY=1 (debug): why a compiled access or fetch took the slow path, and how the catch-up runs look ---------------- */
enum { W_FRONTIER = 1, W_OWN, W_HOLE, W_PRED, W_EV_TARGET, W_EV_TIMER, W_NOGRANT, W_ODD_NOWORD, W_ODD_NOTREADY, W_EVEN_NONEXT, W_OTHER, W_N };
static const char *const s_why_names[W_N] = {"-", "(1) log end (frontier)", "(2) own S-CPU entry on the memory", "(2h) hole in the log", "(2p) predicted next fetch",
  "(3) event: catch-up target", "(3) event: timer match / pulled", "(4) no grant (none or not yet)", "(5) odd byte: word not held", "(5) odd byte: word not ready",
  "(5) even byte: word not prefetched", "(5) other"};
static struct {
  uint64_t acc[4][W_N], fet[W_N], own_kind[2][8][4];   /* own_kind[0] accesses, [1] fetches: the entry's kind x memory */
  uint64_t run_n[32], run_clk[32], run_c[32], run_i[32], run_zero[32];
  uint64_t why_n[16], why_clk[16], why_c[16], why_i[16], why_zero[16], why_zero_clk[16];
  uint64_t fe_acc[2][16], fe_tgt[2][16], fe_grant[2][2], fe_idle[2][2][2], fe_cls[6][3][3], fe_tg2[6][2][16], fe_perrun[8];
  uint64_t tot_clk, tot_adv, zero_n, zero_clk, tot_n, tot_c, tot_i, short_clk;
} s_why;
static unsigned sa1c_why_class(const Sa1C *S, unsigned m, uint64_t end, unsigned *kind, unsigned *kmem) {
  const Sa1 *sa1 = S->sa1;
  *kind = *kmem = 0;
  if (end > S->lim_time) return S->target && S->lim_time == S->target - 1 ? W_EV_TARGET : W_EV_TIMER;
  if (m == SA1C_M_OTHER) return W_OTHER;
  const uint64_t l = S->lim[m];
  if (!l) return W_NOGRANT;
  if (end > l) {
    if (sa1->grant_until[m] != l) return W_OTHER;
    *kind = sa1->grant_kind[m]; *kmem = sa1->grant_mem[m];
    return sa1->grant_why[m] ? sa1->grant_why[m] : W_OTHER;
  }
  return W_OTHER;
}
/* Missing-grant audit (SNESRECOMP_SA1_WHY): after a slow path on memory m found it free at clock t0, a grant for m should reach the next
 * entry that holds m, or the end of the log or the wait, or an event limit. A second slow path on m before that bound, with nothing
 * appended to the log (cpu_ring_count) and no wait opened or closed since, is a missing grant: counted by memory and by what the first
 * slow path's grant_make did (g_gm_out) and why loop_quiet_until had no bound (g_qz_why). */
static struct {
  struct { bool valid; uint32_t ring, idle; uint64_t t0; uint8_t out, qz; } m[4];
  uint64_t miss[4][16], expl[4], first[4][16], missw[4][16], nog[3];
  uint64_t entry_n[512]; uint32_t entry_pc[512];
} s_aud;
static unsigned sa1c_aud_code(unsigned out, unsigned qz) { return out == 3 ? 8 + (qz & 7) : out; }
static void sa1c_aud_before(const Sa1C *S, unsigned m, uint64_t t1, unsigned w) {
  if (w != W_FRONTIER && w != W_OWN && w != W_HOLE && w != W_PRED && w != W_NOGRANT) return;
  const Sa1 *sa1 = S->sa1;
  if (m > 3) return;
  if (s_aud.m[m].valid && s_aud.m[m].ring == sa1->cpu_ring_count && s_aud.m[m].idle == sa1->idle_count && t1 <= S->lim_time) {
    const uint64_t b = loop_quiet_until(sa1, s_aud.m[m].t0, 1u << m, UINT64_MAX);
    bool open_ok = false;
    if (sa1->idle_count) { const Sa1IdleSpan *sp = &sa1->idle[(sa1->idle_count - 1) % SA1_IDLE_SPANS]; open_ok = sp->open && sp->memory != m && s_aud.m[m].t0 >= sp->start; }
    if (b >= t1 || open_ok) {
      s_aud.miss[m][sa1c_aud_code(s_aud.m[m].out, s_aud.m[m].qz)]++;
      s_aud.missw[m][w]++;
      if (w == W_NOGRANT) { const unsigned k = !sa1->grant_until[m] ? 0 : sa1->grant_from[m] > S->clk ? 1 : 2; s_aud.nog[k]++; }
      uint32_t h = (S->why_entry * 2654435761u) >> 23;
      for (unsigned i = 0; i < 512; i++, h = (h + 1) & 511) {
        if (!s_aud.entry_pc[h]) s_aud.entry_pc[h] = S->why_entry | 0x1000000u;
        if (s_aud.entry_pc[h] == (S->why_entry | 0x1000000u)) { s_aud.entry_n[h]++; break; }
      }
    } else s_aud.expl[m]++;
  } else s_aud.expl[m]++;
  s_aud.m[m].valid = false;
}
static void sa1c_aud_after(const Sa1C *S, unsigned m, uint64_t t0, unsigned w) {
  if (w != W_FRONTIER && w != W_OWN && w != W_HOLE && w != W_PRED && w != W_NOGRANT) return;
  if (m > 3) return;
  const Sa1 *sa1 = S->sa1;
  if (!g_gm_out) return;   /* the S-CPU holds the memory there: a real entry explains the slow path */
  s_aud.m[m].valid = true; s_aud.m[m].ring = sa1->cpu_ring_count; s_aud.m[m].idle = sa1->idle_count; s_aud.m[m].t0 = t0;
  s_aud.m[m].out = g_gm_out; s_aud.m[m].qz = g_qz_why;
  s_aud.first[m][sa1c_aud_code(g_gm_out, g_qz_why)]++;
}
static uint64_t s_why_fe_run;   /* frontier failures in the catch-up run being made */
/* A slow path that failed at the log's end: where the access, the S-CPU's clock and the run's target are against the published log,
 * and what the log's last entry (an instruction's, a wait's) is. */
static void sa1c_why_frontier(const Sa1C *S, unsigned m, uint64_t end) {
  const Sa1 *sa1 = S->sa1;
  s_why_fe_run++;
  if (sa1->cpu_ring_count <= sa1->cpu_ring_first) { s_why.fe_cls[5][0][0]++; return; }
  const Sa1CpuCycle *last = &sa1->cpu_ring[(sa1->cpu_ring_count - 1) % SA1_CPU_RING];
  const Sa1CpuCycle *real = last;   /* the last entry that is not the predicted fetch: the instruction's end */
  if (last->predicted && sa1->cpu_ring_count - 1 > sa1->cpu_ring_first) real = &sa1->cpu_ring[(sa1->cpu_ring_count - 2) % SA1_CPU_RING];
  const bool open = sa1->idle_count && sa1->idle[(sa1->idle_count - 1) % SA1_IDLE_SPANS].open;
  const unsigned cls = open ? 4 : real->kind == SA1_CPU_CYCLE_PATTERN ? 0 : real->kind == SA1_CPU_CYCLE_BUS ? 1 : real->kind == SA1_CPU_CYCLE_DMA ? 2 : 3;
  const unsigned pos = end <= real->end ? 0 : end <= last->end ? 1 : 2;   /* inside the instruction / in the predicted fetch / beyond the log */
  const unsigned sc = sa1->sync_clock <= real->end ? 0 : sa1->sync_clock <= last->end ? 1 : 2;   /* the S-CPU's clock: same */
  s_why.fe_cls[cls][pos][sc]++;
  const int64_t d = (int64_t)S->target - (int64_t)last->end;
  unsigned b = 0;
  for (uint64_t v = d < 0 ? (uint64_t)-d : (uint64_t)d; v; v >>= 1) b++;
  s_why.fe_tg2[cls][d < 0][b > 15 ? 15 : b]++;
  (void)m;
}
static unsigned s_aud_w, s_aud_m; static uint64_t s_aud_t0;
static void sa1c_why_acc(const Sa1C *S, uint32_t a) {
  const unsigned m = sa1c_mem(a);
  unsigned kind, kmem;
  const unsigned w = sa1c_why_class(S, m, S->clk + sa1c_clocks(m), &kind, &kmem);
  s_why.acc[m][w]++;
  if (w == W_OWN) s_why.own_kind[0][kind & 7][kmem & 3]++;
  if (w == W_FRONTIER) sa1c_why_frontier(S, m, S->clk + sa1c_clocks(m));
  sa1c_aud_before(S, m, S->clk + sa1c_clocks(m), w);
  s_aud_w = w; s_aud_m = m; s_aud_t0 = S->clk; g_gm_out = 0;
}
static void sa1c_why_fetch(const Sa1C *S, uint32_t a) {
  const Sa1cPf *pf = S->pf;
  const uint64_t t = S->clk;
  const uint32_t w = a & 0xfffffeu;
  unsigned kind = 0, kmem = 0, r;
  if (a & 1u) {
    if (!(pf->current.valid && pf->current.word == w)) r = W_ODD_NOWORD;
    else if (pf->current.ready > t + 2) r = W_ODD_NOTREADY;
    else r = sa1c_why_class(S, SA1C_M_OTHER, t + 2, &kind, &kmem);
  } else if (!(pf->next.valid && pf->next.word == w)) r = W_EVEN_NONEXT;
  else {
    const uint64_t from = pf->next.start, ready = from + 4;
    if (from < S->gfrom[SA1C_M_ROM]) r = W_NOGRANT;
    else if (ready > S->lim[SA1C_M_ROM]) r = sa1c_why_class(S, SA1C_M_ROM, ready, &kind, &kmem);
    else r = sa1c_why_class(S, SA1C_M_OTHER, ready > t + 2 ? ready : t + 2, &kind, &kmem);
  }
  s_why.fet[r]++;
  if (r == W_FRONTIER) sa1c_why_frontier(S, SA1C_M_OTHER, t + 2);
  if (r == W_OWN) s_why.own_kind[1][kind & 7][kmem & 3]++;
  { const uint64_t t1 = (a & 1u) ? t + 2 : (pf->next.valid ? pf->next.start + 4 : t + 4);
    sa1c_aud_before(S, SA1C_M_ROM, t1, r);
    s_aud_w = r; s_aud_m = SA1C_M_ROM; s_aud_t0 = t; g_gm_out = 0; }
}
static uint64_t sa1c_why_cins(const Sa1 *sa1) { return sa1->comp ? sa1->comp->insns : 0; }
static void sa1c_why_run(Sa1 *sa1, uint64_t clk0, uint64_t target, uint8_t why, uint64_t ins0, uint64_t cins0) {
  const uint64_t len = target > clk0 ? target - clk0 : 0, adv = sa1->master_clock > clk0 ? sa1->master_clock - clk0 : 0;
  const uint64_t di = sa1->instructions - ins0, dc = sa1c_why_cins(sa1) - cins0, dint = di - dc;
  unsigned b = 0;
  for (uint64_t v = len; v; v >>= 1) b++;
  if (b > 31) b = 31;
  if (why > 15) why = 0;
  s_why.run_n[b]++; s_why.run_clk[b] += len; s_why.run_c[b] += dc; s_why.run_i[b] += dint;
  s_why.why_n[why]++; s_why.why_clk[why] += len; s_why.why_c[why] += dc; s_why.why_i[why] += dint;
  s_why.tot_n++; s_why.tot_clk += len; s_why.tot_adv += adv; s_why.tot_c += dc; s_why.tot_i += dint;
  s_why.fe_perrun[s_why_fe_run > 7 ? 7 : s_why_fe_run]++; s_why_fe_run = 0;
  if (di <= 1) { s_why.zero_n++; s_why.zero_clk += len; s_why.run_zero[b]++; s_why.why_zero[why]++; s_why.why_zero_clk[why] += len; }
}
/* Why the interpreter made an instruction (g_why_stop is set where the compiled run gives it up). */
static const char *const s_ws_names[WS_N] = {"no compiled tier", "compiled tier not ready (off/timing/observer)", "not ready: partial instruction pending at the target",
  "hardware state (reset, ready, wait, stop, e, DMA)", "inside a wait loop the loop engine holds", "interrupt source rose after the stored poll", "interrupt entry",
  "no compiled entry for the pc", "run ended by the catch-up target", "run ended by the timer match", "run ended by a register write (limits pulled)",
  "compiled code left to the interpreter (no code for the next pc)", "I-bit change point / in-place stop", "no progress", "after the loop engine's hand-off"};
static struct { uint64_t n[WS_N], clocks[WS_N], steps[WS_N]; } s_wst;
static Sa1 *s_why_sa1;
#define WS_PCS 8192
static struct { uint32_t pc; uint64_t n[WS_N]; } s_wpc[WS_PCS];
static void sa1c_why_pc(uint32_t pc, unsigned why, uint64_t n) {
  uint32_t h = (pc * 2654435761u) >> 19;
  for (unsigned i = 0; i < WS_PCS; i++, h = (h + 1) & (WS_PCS - 1)) {
    if (!s_wpc[h].pc) s_wpc[h].pc = pc | 0x1000000u;
    if (s_wpc[h].pc == (pc | 0x1000000u)) { s_wpc[h].n[why] += n; return; }
  }
}
static bool sa1c_why_step(Sa1 *sa1, uint64_t t) {
  const Interp816 *c = sa1->cpu;
  s_why_sa1 = sa1;
  const uint32_t pc = ((uint32_t)c->k << 16) | c->pc;
  const uint64_t i0 = sa1->instructions, k0 = g_why_skip[0] + g_why_skip[1], ck0 = sa1->master_clock;
  const unsigned why = g_why_stop < WS_N ? g_why_stop : 0;
  const bool r = sa1_step_for_why(sa1, t);
  const uint64_t di = sa1->instructions - i0, dk = g_why_skip[0] + g_why_skip[1] - k0, ex = di > dk ? di - dk : 0;
  s_wst.n[why] += ex; s_wst.steps[why]++; s_wst.clocks[why] += sa1->master_clock - ck0;
  if (ex) sa1c_why_pc(pc, why, ex);
  return r;
}
static void sa1c_why_steps_report(void) {
  uint64_t tot = 0;
  for (unsigned w = 0; w < WS_N; w++) tot += s_wst.n[w];
  fprintf(stderr, "WHY interpreted instructions executed by the interpreter: %llu; skipped by the loop engine (closed form %llu, replayed %llu)\n",
          (unsigned long long)tot, (unsigned long long)g_why_skip[0], (unsigned long long)g_why_skip[1]);
  for (unsigned w = 0; w < WS_N; w++)
    if (s_wst.steps[w]) fprintf(stderr, "WHY  interp %-62s steps %10llu  instructions %10llu (%5.1f%%)  clocks %llu\n", s_ws_names[w], (unsigned long long)s_wst.steps[w],
                                (unsigned long long)s_wst.n[w], tot ? 100.0 * s_wst.n[w] / tot : 0.0, (unsigned long long)s_wst.clocks[w]);
  /* top pcs (addresses only), with the reason that made most of them */
  for (unsigned rank = 0; rank < 30; rank++) {
    unsigned best = WS_PCS; uint64_t bn = 0;
    for (unsigned i = 0; i < WS_PCS; i++) {
      if (!s_wpc[i].pc) continue;
      uint64_t n = 0; for (unsigned w = 0; w < WS_N; w++) n += s_wpc[i].n[w];
      if (n > bn) { bn = n; best = i; }
    }
    if (best == WS_PCS) break;
    unsigned bw = 0; for (unsigned w = 1; w < WS_N; w++) if (s_wpc[best].n[w] > s_wpc[best].n[bw]) bw = w;
    { const uint32_t pc = s_wpc[best].pc & 0xffffffu; const uint8_t *rp = s_why_sa1 ? rom_cpu_ptr(s_why_sa1, (uint8_t)(pc >> 16), (uint16_t)pc) : NULL;
      fprintf(stderr, "WHY  top pc %06X op %02X  instructions %llu  mostly: %s\n", (unsigned)pc, rp ? (unsigned)*rp : 0u, (unsigned long long)bn, s_ws_names[bw]); }
    for (unsigned w = 0; w < WS_N; w++) s_wpc[best].n[w] = 0;
  }
}
static void sa1c_why_report(void) {
  sa1c_why_steps_report();
  static const char *const cu[13] = {"other/none", "ring_remove", "append overlap", "ring full", "S-CPU register ($22xx/$23xx) access", "S-CPU I-RAM/BW-RAM access", "memory pointer (DMA etc)",
    "irq pending query", "instruction/clock query (frame end, stats)", "state save/load", "S-CPU sync call (bus address)", "forced sync (sa1_sync)", "bridge"};
  static const char *const kn[8] = {"BUS", "REFRESH", "DMA", "NEXT", "HALT", "IDLE", "IDLE_END", "PATTERN"};
  static const char *const mn[4] = {"other", "ROM", "BW-RAM", "I-RAM"};
  fprintf(stderr, "WHY slow paths (compiled tier): reasons the inline compare failed\n");
  uint64_t ta = 0, tf = 0;
  for (unsigned w = 1; w < W_N; w++) { for (unsigned m = 0; m < 4; m++) ta += s_why.acc[m][w]; tf += s_why.fet[w]; }
  for (unsigned w = 1; w < W_N; w++) {
    uint64_t a = 0; for (unsigned m = 0; m < 4; m++) a += s_why.acc[m][w];
    fprintf(stderr, "WHY  %-40s access %10llu (%5.1f%%)  [ROM %llu BW-RAM %llu I-RAM %llu other %llu]  fetch %10llu (%5.1f%%)\n", s_why_names[w], (unsigned long long)a, ta ? 100.0 * a / ta : 0.0,
            (unsigned long long)s_why.acc[1][w], (unsigned long long)s_why.acc[2][w], (unsigned long long)s_why.acc[3][w], (unsigned long long)s_why.acc[0][w],
            (unsigned long long)s_why.fet[w], tf ? 100.0 * s_why.fet[w] / tf : 0.0);
  }
  fprintf(stderr, "WHY  total slow access %llu fetch %llu\n", (unsigned long long)ta, (unsigned long long)tf);
  for (unsigned t = 0; t < 2; t++) for (unsigned k = 0; k < 8; k++) for (unsigned m = 0; m < 4; m++)
    if (s_why.own_kind[t][k][m]) fprintf(stderr, "WHY  (2) own entry: %s limited by a %s entry on %s: %llu\n", t ? "fetch" : "access", kn[k], mn[m], (unsigned long long)s_why.own_kind[t][k][m]);
  for (unsigned n = 0; n < 2; n++) for (unsigned b = 0; b < 16; b++) {
    if (s_why.fe_acc[n][b]) fprintf(stderr, "WHY  frontier access: log end %s the access by 2^%u-ish clocks: %llu\n", n ? "BEFORE" : "after", b, (unsigned long long)s_why.fe_acc[n][b]);
    if (s_why.fe_tgt[n][b]) fprintf(stderr, "WHY  frontier access: target %s log end by 2^%u-ish clocks: %llu\n", n ? "BEFORE" : "after", b, (unsigned long long)s_why.fe_tgt[n][b]);
  }
  fprintf(stderr, "WHY  frontier access: grant_until set/none x grant_from later: %llu %llu / %llu %llu\n", (unsigned long long)s_why.fe_grant[0][0], (unsigned long long)s_why.fe_grant[0][1], (unsigned long long)s_why.fe_grant[1][0], (unsigned long long)s_why.fe_grant[1][1]);
  for (unsigned a = 0; a < 2; a++) for (unsigned b = 0; b < 2; b++) for (unsigned c = 0; c < 2; c++) fprintf(stderr, "WHY  frontier access: idle span open %u, predicted fetch %u, access beyond log end %u: %llu\n", a, b, c, (unsigned long long)s_why.fe_idle[a][b][c]);
  { static const char *const cn[6] = {"compiled-pattern", "single/interpreted bus", "dma", "other(refresh,halt..)", "S-CPU wait open", "ring empty"}, *const pn[3] = {"inside instruction", "in predicted fetch", "beyond log"};
    for (unsigned c = 0; c < 6; c++) for (unsigned p = 0; p < 3; p++) for (unsigned q = 0; q < 3; q++)
      if (s_why.fe_cls[c][p][q]) fprintf(stderr, "WHY  FE last entry %-24s access end %-20s S-CPU clock %-20s: %llu\n", cn[c], pn[p], pn[q], (unsigned long long)s_why.fe_cls[c][p][q]);
    for (unsigned c = 0; c < 6; c++) for (unsigned n = 0; n < 2; n++) for (unsigned b = 0; b < 16; b++)
      if (s_why.fe_tg2[c][n][b]) fprintf(stderr, "WHY  FE last entry %-24s target %s log end by 2^%u-ish: %llu\n", cn[c], n ? "BEFORE" : "after", b, (unsigned long long)s_why.fe_tg2[c][n][b]);
    for (unsigned i = 0; i < 8; i++) fprintf(stderr, "WHY  FE failures per catch-up run: %u%s runs %llu\n", i, i == 7 ? "+" : "", (unsigned long long)s_why.fe_perrun[i]); }
  { static const char *const kk[8] = {"BUS", "REFRESH", "DMA", "NEXT(predicted)", "HALT", "IDLE", "IDLE_END", "PATTERN calls"};
    for (unsigned k = 0; k < 8; k++) if (g_why_pub[k][0]) fprintf(stderr, "WHY  published into the SA-1 log: %-16s calls %llu cycles %llu\n", kk[k], (unsigned long long)g_why_pub[k][0], (unsigned long long)g_why_pub[k][1]); }
  { static const char *const mnn[4] = {"I-O/other", "ROM", "BW-RAM", "I-RAM"};
    static const char *const cn[16] = {"-", "grant made (not reaching)", "bound inside the window", "no bound: -", "grants off", "made inside an open wait", "-", "-",
      "no bound: -", "no bound: log empty", "no bound: beyond the log's end (no entry covers t0)", "no bound: hole before t0", "no bound: entry on the memory / predicted fetch at once", "-", "no bound: no covering entry",""};
    uint64_t tm = 0;
    for (unsigned m = 0; m < 4; m++) for (unsigned c = 0; c < 16; c++) tm += s_aud.miss[m][c];
    fprintf(stderr, "WHY missing-grant audit: %llu missing grants (second slow path on a memory, log and waits unchanged, bound not reached)\n", (unsigned long long)tm);
    for (unsigned m = 0; m < 4; m++) {
      uint64_t mt = 0; for (unsigned c = 0; c < 16; c++) mt += s_aud.miss[m][c];
      fprintf(stderr, "WHY  audit %-9s: missing %llu, explained slow paths %llu\n", mnn[m], (unsigned long long)mt, (unsigned long long)s_aud.expl[m]);
      for (unsigned c = 0; c < 16; c++) if (s_aud.miss[m][c] || s_aud.first[m][c]) fprintf(stderr, "WHY    first slow path ended: %-58s first %10llu  then missing %10llu\n", cn[c], (unsigned long long)s_aud.first[m][c], (unsigned long long)s_aud.miss[m][c]);
    }
    for (unsigned m = 1; m < 4; m++) for (unsigned w = 1; w < W_N; w++) if (s_aud.missw[m][w]) fprintf(stderr, "WHY    audit missing on %s failed as: %s: %llu\n", mnn[m], s_why_names[w], (unsigned long long)s_aud.missw[m][w]);
    fprintf(stderr, "WHY    audit missing, no grant: grant cleared %llu, grant starts after the clock %llu, window starts before the grant %llu\n", (unsigned long long)s_aud.nog[0], (unsigned long long)s_aud.nog[1], (unsigned long long)s_aud.nog[2]);
    for (unsigned r = 0; r < 12; r++) {
      unsigned best = 512; uint64_t bn = 0;
      for (unsigned i = 0; i < 512; i++) if (s_aud.entry_pc[i] && s_aud.entry_n[i] > bn) { bn = s_aud.entry_n[i]; best = i; }
      if (best == 512) break;
      fprintf(stderr, "WHY    audit top routine %06X: %llu missing grants\n", (unsigned)(s_aud.entry_pc[best] & 0xffffffu), (unsigned long long)bn);
      s_aud.entry_n[best] = 0;
    } }
  fprintf(stderr, "WHY catch-up runs: %llu, %llu clocks asked, %llu advanced, compiled instructions %llu, interpreted %llu; runs of <= 1 instruction: %llu (%.1f%% of runs, %.2f%% of the clocks)\n",
          (unsigned long long)s_why.tot_n, (unsigned long long)s_why.tot_clk, (unsigned long long)s_why.tot_adv, (unsigned long long)s_why.tot_c, (unsigned long long)s_why.tot_i,
          (unsigned long long)s_why.zero_n, s_why.tot_n ? 100.0 * s_why.zero_n / s_why.tot_n : 0.0, s_why.tot_clk ? 100.0 * s_why.zero_clk / s_why.tot_clk : 0.0);
  for (unsigned b = 0; b < 32; b++)
    if (s_why.run_n[b]) fprintf(stderr, "WHY  length %s%llu..%llu clocks: runs %llu  clocks %llu  compiled %llu  interpreted %llu  (<=1 instruction: %llu)\n", b ? "" : "0 ", b ? 1ull << (b - 1) : 0ull,
            b ? (1ull << b) - 1 : 0ull, (unsigned long long)s_why.run_n[b], (unsigned long long)s_why.run_clk[b], (unsigned long long)s_why.run_c[b], (unsigned long long)s_why.run_i[b], (unsigned long long)s_why.run_zero[b]);
  for (unsigned w = 0; w < 13; w++)
    if (s_why.why_n[w]) fprintf(stderr, "WHY  trigger %-45s runs %10llu  clocks %12llu  compiled %10llu  interpreted %10llu  (<=1 instruction: %llu runs, %llu clocks)\n", cu[w], (unsigned long long)s_why.why_n[w],
            (unsigned long long)s_why.why_clk[w], (unsigned long long)s_why.why_c[w], (unsigned long long)s_why.why_i[w], (unsigned long long)s_why.why_zero[w], (unsigned long long)s_why.why_zero_clk[w]);
}

/* ---- Slow paths ----------------------------------------------------------------------------------------------------------- */

bool sa1c_acc_slow(Sa1C *S, uint32_t a) {
  Sa1 *sa1 = S->sa1;
  S->slow_acc++;
  if (__builtin_expect(g_why_on, 0)) sa1c_why_acc(S, a);
  s_grant_want = 1;   /* the grant this query makes is for the accesses that follow (grants on demand) */
  const uint64_t end = S->clk + (uint64_t)access_cycles_at(sa1, a, S->clk, false) * SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  s_grant_want = 0;
  grant_flush(sa1);
  if (__builtin_expect(g_why_on, 0)) sa1c_aud_after(S, s_aud_m, s_aud_t0, s_aud_w);
  sa1c_refresh(S);
  if (end > S->lim_time) return false;
  S->clk = end;
  return true;
}

bool sa1c_fetch_slow(Sa1C *S, uint32_t a) {
  Sa1 *sa1 = S->sa1;
  S->slow_fetch++;
  if (__builtin_expect(g_why_on, 0)) sa1c_why_fetch(S, a);
  sa1c_pf_save(S);
  s_grant_want = 1;
  const uint64_t end = S->clk + (uint64_t)fetch_cycles(sa1, false, a, S->clk) * SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  s_grant_want = 0;
  grant_flush(sa1);
  if (__builtin_expect(g_why_on, 0)) sa1c_aud_after(S, s_aud_m, s_aud_t0, s_aud_w);
  sa1c_refresh(S);
  if (end > S->lim_time) return false;   /* the instruction is not made; sa1c_undo puts the controller back */
  S->clk = end;
  return true;
}

uint8_t sa1c_reg_load8(Sa1C *S, uint32_t a) {
  Sa1 *sa1 = S->sa1;
  sa1c_dev_sync(S);
  sa1->open_bus = S->ob;
  const uint8_t v = sa1_bus_read_raw(sa1, a);   /* the effects ($2302 latch, $230C/D port) happen in access order */
  sa1->writes++;
  return v;
}

/* Registers: the write has its effect (mapping, DMA, timer, interrupt flags) in the SA-1 model; anything it can change stops the
 * run at the next instruction edge. $2250-$2254 (the arithmetic unit) and $2258+ change nothing the run depends on. */
void sa1c_reg_store8(Sa1C *S, uint32_t a, uint8_t v) {
  Sa1 *sa1 = S->sa1;
  sa1c_dev_sync(S);
  sa1->writes++;
  /* The interpreter polls at the start of this instruction's last cycle, i.e. before the write has its effect: keep that result
   * for the run loop (a write that clears a source must not hide an interrupt the poll already found, nor one that raises it
   * make one the poll did not). Only the compiled run's instructions end here: the write is the instruction's last access. */
  const uint8_t polled = poll_interrupt(sa1, S->w._flag_I);
  sa1_bus_write_raw(sa1, a, v);
  const uint16_t lo = (uint16_t)a;
  if (!(lo >= 0x2250 && lo <= 0x2254) && !(lo >= 0x2258 && lo < 0x2300)) { S->ipend = polled; S->ipend_valid = 1; sa1c_pull(S); }
}

uint16_t sa1c_peek16(Sa1C *S, uint8_t bank, uint16_t addr) {
  const uint32_t a = ((uint32_t)bank << 16) | addr, h = (a & 0xff0000u) | ((a + 1u) & 0xffffu);
  if (sa1c_is_reg(a) || sa1c_is_reg(h)) return 0;
  return (uint16_t)(sa1c_peek_raw(S->sa1, a, S->ob) | ((uint16_t)sa1c_peek_raw(S->sa1, h, S->ob) << 8));
}

uint8_t sa1c_load8(Sa1C *S, uint32_t a) {
  if (sa1c_is_reg(a)) return sa1c_reg_load8(S, a);
  return sa1c_peek_raw(S->sa1, a, S->ob);
}

void sa1c_store8(Sa1C *S, uint32_t a, uint8_t v) {
  if (sa1c_is_reg(a)) { sa1c_reg_store8(S, a, v); return; }
  S->sa1->writes++;
  sa1_bus_write_raw(S->sa1, a, v);
}

#ifdef SA1C_EDGE_HOOK
/* The edge trace / lockstep hook of a unit built with -DSA1C_EDGE_HOOK (the interpreter's sa1_step_end line, from compiled code). */
static void sa1c_store_regs(const Sa1C *S, Interp816 *c);
void sa1c_edge(Sa1C *S, uint32_t pc24) {
  Sa1 *sa1 = S->sa1;
  sa1c_store_regs(S, sa1->cpu);
  sa1->master_clock = S->clk;
  sa1->instructions += S->nins - S->nins_edge;   /* the count a trace line shows; sa1c_leave adds only what is not counted yet */
  S->nins_edge = S->nins;
  sa1->step.pending = poll_interrupt(sa1, sa1->cpu->i);   /* what sa1c_leave would store (an I change point's own poll is not shown here) */
  if (g_sa1_edge_trace) sa1_edge_trace_line(sa1, pc24);
  if (S->edge_hook) S->edge_hook(S->edge_ctx, pc24, S->clk);
}
#endif

/* ---- Register conversion Interp816 <-> CpuState: once per compiled run ---------------------------------------------------- */

static void sa1c_load_regs(Sa1C *S, const Interp816 *c) {
  CpuState *w = &S->w;
  w->A = c->a; w->X = c->x; w->Y = c->y; w->S = c->sp; w->D = c->dp; w->DB = c->db; w->PB = c->k;
  w->m_flag = c->mf; w->x_flag = c->xf; w->emulation = c->e;
  w->_flag_C = c->c; w->_flag_Z = c->z; w->_flag_I = c->i; w->_flag_D = c->d; w->_flag_V = c->v; w->_flag_N = c->n;
  cpu_mirrors_to_p(w);
}

static void sa1c_store_regs(const Sa1C *S, Interp816 *c) {
  const CpuState *w = &S->w;
  c->a = w->A; c->x = w->X; c->y = w->Y; c->sp = w->S; c->dp = w->D; c->db = w->DB;
  c->mf = w->m_flag; c->xf = w->x_flag; c->e = w->emulation;
  c->c = w->_flag_C; c->z = w->_flag_Z; c->i = w->_flag_I; c->d = w->_flag_D; c->v = w->_flag_V; c->n = w->_flag_N;
}

static void sa1c_enter(Sa1 *sa1, Sa1C *S, uint64_t target) {
  sa1c_load_regs(S, sa1->cpu);
  S->clk = S->clk0 = S->t0 = S->dev_clk = sa1->master_clock;
  S->pfu_t0 = UINT64_MAX;
  S->pf = (Sa1cPf *)(void *)&sa1->fetch;
  S->gfrom = sa1->grant_from;
  S->nins = S->nins_edge = 0;
  S->ob = S->ob0 = sa1->open_bus;
  S->target = target;
  S->lh_on = !sa1->noskip && sa1->instructions >= S->lh_off_until;
  sa1->interrupt_vector_kind = 0;
  sa1c_set_limits(S, target);
}

/* Leave a compiled run at the instruction edge `pc24`: the interpreter's state is whole again (registers, clock, timer, count). */
static void sa1c_leave(Sa1 *sa1, Sa1C *S, uint32_t pc24) {
  Interp816 *c = sa1->cpu;
  sa1c_store_regs(S, c);
  c->k = (uint8_t)(pc24 >> 16);
  c->pc = (uint16_t)pc24;
  const uint64_t clocks = S->clk - S->clk0;
  S->clk0 = S->clk;
  if (S->clk > S->dev_clk) timer_advance(sa1, (uint32_t)(S->clk - S->dev_clk));
  S->dev_clk = S->clk;
  sa1->master_clock = S->clk;
  interp816_account_n(INTERP816_DOMAIN_SA1, clocks / SA1_MASTER_CLOCKS_PER_CPU_CYCLE, S->nins);   /* the run's instructions, not one */
  sa1->instructions += S->nins - S->nins_edge;   /* nins_edge: already counted by a lockstep build's edge hook (0 otherwise) */
  S->insns += S->nins;
  S->nins_edge = 0;
  sa1->open_bus = S->ob;
  if (S->ipend_valid) {   /* an I-bit change point (sa1c_iedge): the poll the interpreter made at its last cycle, with the old I */
    sa1->step.pending = S->ipend;
    sa1->step.pending_polled = true;
    S->ipend_valid = 0;
  } else if (S->nins) {
    /* sa1_step_end's poll: at the start of the last instruction's last cycle, with I as it is after the instruction (an I change point
     * stored its own above). Nothing a run does changes a source, and the run ends before a timer match, so the state now is the state
     * then; an interrupt raised later (the S-CPU's write after this catch-up) waits for the next instruction's poll, as in the
     * interpreter. The poll is made only when that cycle started before the target (`ev_last_start < master_clock`): the last cycle
     * is internal (2 clocks) when the clock is two past the target, a bus cycle ends before it. */
    sa1->step.pending = poll_interrupt(sa1, c->i);
    sa1->step.pending_polled = S->clk - 2 < S->target;
  }   /* nothing made: the poll the interpreter stored stays */
  sa1->interrupt_vector_kind = 0;
  /* The loop engine saw none of these instructions: its history is void. */
  loop_restart(&sa1->loop);
  sa1->loop.head_valid = false;
}

/* ---- Dispatch ------------------------------------------------------------------------------------------------------------ */

static inline uint32_t sa1c_hash(uint32_t pc24, uint8_t m, uint8_t x) {
  return (pc24 * 2654435761u) ^ ((uint32_t)(m * 2 + x) * 40503u);
}

/* The entry's bytes are where the live Super MMC state puts them. */
static bool sa1c_entry_valid(Sa1 *sa1, const Sa1cEntry *e) {
  for (unsigned i = 0; i < e->len; i++) {
    const uint32_t a = (e->pc24 & 0xff0000u) | ((e->pc24 + i) & 0xffffu);
    const uint8_t *p = rom_cpu_ptr(sa1, (uint8_t)(a >> 16), (uint16_t)a);
    if (!p || (uint32_t)(p - sa1->rom) != e->rom_off + i) return false;
  }
  return true;
}

static void sa1c_rebuild(Sa1 *sa1, Sa1C *S) {
  free((void *)S->hash);
  S->hash = NULL;
  S->hash_mask = 0;
  if (!S->table || !S->table->count || !sa1->rom) return;
  uint32_t size = 16;
  while (size < S->table->count * 2u) size <<= 1;
  const Sa1cEntry **h = (const Sa1cEntry **)calloc(size, sizeof *h);
  if (!h) return;
  for (uint32_t i = 0; i < S->table->count; i++) {
    const Sa1cEntry *e = &S->table->entries[i];
    if (!sa1c_entry_valid(sa1, e)) continue;
    uint32_t k = sa1c_hash(e->pc24, e->m, e->x) & (size - 1);
    while (h[k]) k = (k + 1) & (size - 1);
    h[k] = e;
  }
  S->hash = h;
  S->hash_mask = size - 1;
  S->remaps++;
}

static void sa1c_map_refresh(Sa1 *sa1, Sa1C *S) {
  uint8_t sel[4], mode[4];
  for (int i = 0; i < 4; i++) { sel[i] = sa1->io.bank_select[i]; mode[i] = sa1->io.bank_mode[i]; }
  if (S->map_valid && !memcmp(sel, S->map_select, 4) && !memcmp(mode, S->map_mode, 4)) return;
  memcpy(S->map_select, sel, 4);
  memcpy(S->map_mode, mode, 4);
  S->map_valid = true;
  sa1c_rebuild(sa1, S);
}

static inline const Sa1cEntry *sa1c_lookup(const Sa1C *S, uint32_t pc24, uint8_t m, uint8_t x) {
  if (!S->hash) return NULL;
  uint32_t k = sa1c_hash(pc24, m, x) & S->hash_mask;
  for (const Sa1cEntry *e; (e = S->hash[k]) != NULL; k = (k + 1) & S->hash_mask)
    if (e->pc24 == pc24 && e->m == m && e->x == x) return e;
  return NULL;
}

/* What must hold for compiled code to run at all this sync. */
static bool sa1c_ready(const Sa1 *sa1, const Sa1C *S) {
  if (!S->on || !S->hash) return false;
  if (sa1_timing() != SA1_TIMING_ACCURATE) return false;
  if (sa1->observer || g_tier2_capture_active || g_sa1_p0 || sa1->step.partial) return false;
  return true;
}

/* ---- Wait-loop hand-off (designs/sa1-compile.md section 7) -------------------------------------------------------------------- */

/* A compiled run reached a backward flow into a wait-loop candidate: the interpreter's loop engine takes the loop over from this
 * edge, exactly as sa1_step_end + loop_note would have at the instruction that flowed back (the head is set, the history is
 * void, this is visit 0, the interrupt poll stored as step_end stores it). From here the interpreter makes the iterations
 * (with the loop's records and templates) until the engine's loop is left or given up, so sleeping/skipping/replay and
 * everything the lock log decides are the interpreter's own code on the interpreter's own history. Nothing here polls for an
 * interrupt: the engine's key holds the interrupt state and the timer match bounds a skip (rule 6). */
static void sa1c_loop_handoff(Sa1 *sa1, Sa1C *S, uint32_t head, uint64_t target) {
  Sa1Loop *L = &sa1->loop;
  const Interp816 *c = sa1->cpu;
  if (!S->lh_on || c->waiting || c->stopped || sa1->dma.kind || sa1->observer) return;
  if (sa1->io.sa1_reset || sa1->io.sa1_ready) return;
  sa1->step.pending = poll_interrupt(sa1, c->i);   /* sa1_step_end's poll at the last cycle (a compiled run changes nothing between) */
  sa1->step.pending_polled = true;
  L->head = head;
  L->head_valid = true;
  loop_restart(L);
  L->writes_seen = sa1->writes;
  L->ext_seen = sa1->ext_writes;
  L->last_visit_ins = sa1->instructions;
  S->lh_active = 1;
  S->lh_head = head;
  S->lh_ins0 = sa1->instructions;
  S->loop_handoffs++;
  loop_visit(sa1, target);
}

/* Whether the loop engine holds the SA-1 in the loop it was handed: the interpreter keeps making instructions while it does. It
 * does while the head is the one handed over, a visit is recorded, the pc is inside the loop (head .. the branch that flowed back)
 * and the loop is either verified or has not yet had its first 2048 instructions: a loop whose registers never repeat (a counter)
 * is given up and the compiled tier runs it for the next 50000 instructions. */
static bool sa1c_loop_armed(Sa1 *sa1, Sa1C *S, uint32_t pc24) {
  const Sa1Loop *L = &sa1->loop;
  if (!S->lh_active) return false;
  if (!L->head_valid || L->head != S->lh_head || !L->visits) return false;
  if ((pc24 ^ S->lh_head) >> 16 || (uint16_t)pc24 < (uint16_t)S->lh_head || (uint16_t)pc24 > (uint16_t)S->lh_from) return false;
  if (!L->cert && sa1->instructions - S->lh_ins0 > 2048) {
    S->lh_off_until = sa1->instructions + 50000;
    S->lh_active = 0;
    S->loop_giveups++;
    return false;
  }
  return true;
}

/* ---- I-bit change points and in-place interrupts ----------------------------------------------------------------------------- */

/* An interrupt is taken at the edge `next24` of a running function, in place: the interpreter's own step makes the entry (its
 * bus cycles, the pushes, the vector) with the registers handed over and taken back, then the handler is called nested through
 * the table and its RTI is checked (the stack pointer, the popped pc/bank, M/X) against what the entry stacked. A normal
 * return gives SA1C_CONT: the caller's function goes on with its next instruction. Anything else (the handler rewrote its
 * return, left by RTS, was stopped) is a value for the caller to return, so the stack of native calls unwinds and the run
 * loop goes on at the emulated pc (rule 4). A handler that is not compiled stops at its first instruction: the interpreter. */
static uint32_t sa1c_inplace(Sa1C *S, uint8_t pend, uint32_t next24) {
  Sa1 *sa1 = S->sa1;
  const uint64_t target = S->target;
  const uint16_t sp = S->w.S;
  const uint8_t mx = (uint8_t)((S->w.m_flag << 1) | S->w.x_flag);
  sa1c_leave(sa1, S, next24);
  sa1->step.pending = pend;            /* the poll stored at the I-changing instruction's last cycle */
  sa1->step.pending_polled = true;
  const bool stopped = sa1_step(sa1, target);
  sa1c_enter(sa1, S, target);          /* the registers, clock and limits again (a partial entry leaves them as they were) */
  if (stopped) return next24 | SA1C_STOP;
  S->irq_entries++;
  S->inplace++;
  const Interp816 *c = sa1->cpu;
  const uint32_t hpc = ((uint32_t)c->k << 16) | c->pc;
  const Sa1cEntry *e = c->e || c->waiting || c->stopped ? NULL : sa1c_lookup(S, hpc, c->mf, c->xf);
  if (!e || S->nest >= 8) return hpc | SA1C_STOP;
  S->nest++;
  const uint32_t r = e->fn(S, SA1C_KEY(hpc, e->m, e->x));
  S->nest--;
  const bool rti = S->rti_seen;
  S->rti_seen = 0;
  if (rti && r == next24 && S->w.S == sp && (uint8_t)((S->w.m_flag << 1) | S->w.x_flag) == mx) {
    S->inplace_normal++;
    return SA1C_CONT;
  }
  S->inplace_diverted++;
  return r;
}

/* After CLI, SEI, PLP and REP/SEP of I (the generated code calls it at their edge, after S->nins++): the interpreter polled at
 * the start of the instruction's last cycle with I as it was then (`i_before`), so:
 *  - a poll that found an interrupt (an NMI, or an IRQ with I clear before): taken now, at this edge, whatever I is now (SEI);
 *  - one that found nothing, while the new I would let a source in (CLI, PLP, REP): the next instruction's own poll takes it, one
 *    instruction later: the run ends here with the poll result stored (none), and the interpreter makes that instruction;
 *  - nothing pending either way: SA1C_CONT, the function goes on.
 * `mx_ok` 0 (PLP changed M/X): the variant is wrong, the run ends here the same way (the poll result is kept for the interpreter).
 * The sources cannot change inside a run (a timer match and a register write end it first), so the state read here is the state
 * at the poll. */
uint32_t sa1c_iedge(Sa1C *S, uint8_t i_before, uint32_t next24, int mx_ok) {
  Sa1 *sa1 = S->sa1;
  S->iedges++;
  const uint8_t pend = poll_interrupt(sa1, i_before);
  const uint8_t late = poll_interrupt(sa1, S->w._flag_I);
  if (!mx_ok) {
    S->ipend = pend; S->ipend_valid = 1;
    if (late || pend) g_why_stop = WS_IEDGE;
    return next24 | (late || pend ? SA1C_STOP : 0);
  }
  if (pend) {
    /* at the target the interpreter makes no further step (the entry would start and be rewound: a partial the interpreter never had) */
    if (S->nest >= 8 || S->clk >= S->target) { S->ipend = pend; S->ipend_valid = 1; g_why_stop = WS_IEDGE; return next24 | SA1C_STOP; }
    return sa1c_inplace(S, pend, next24);
  }
  if (late) { S->ipend = 0; S->ipend_valid = 1; g_why_stop = WS_IEDGE; return next24 | SA1C_STOP; }
  return SA1C_CONT;
}

/* ---- The run loop ---------------------------------------------------------------------------------------------------------- */

/* Whether the instruction is one the generator gives an `sa1c_iedge` (CLI, SEI, PLP, and SEP/REP with the I bit in the operand). */
static bool sa1c_changes_i(Sa1 *sa1, const Sa1cEntry *e) {
  switch (e->opcode) {
  case 0x58: case 0x78: case 0x28: return true;
  case 0xE2: case 0xC2: return (sa1c_peek_raw(sa1, e->pc24 + 1u, sa1->open_bus) & 4u) != 0;
  default: return false;
  }
}

uint32_t sa1c_run_to(Sa1 *sa1, uint64_t target) {
  Sa1C *S = sa1 ? sa1->comp : NULL;
  if (!S) return 0;
  sa1c_map_refresh(sa1, S);
  if (!sa1c_ready(sa1, S)) { S->not_ready++; g_why_stop = sa1->step.partial ? WS_NR_PARTIAL : WS_NR_OFF; return 0; }
  uint32_t made = 0;
  while (sa1->master_clock < target) {
    Interp816 *c = sa1->cpu;
    if (sa1->io.sa1_reset || sa1->io.sa1_ready || c->waiting || c->stopped || c->e || sa1->dma.kind || sa1->step.partial) { g_why_stop = WS_HW; break; }
    /* inside a wait loop the loop engine holds (a verified loop sleeps and skips there): the interpreter's steps */
    if (S->lh_active && sa1c_loop_armed(sa1, S, ((uint32_t)c->k << 16) | c->pc)) { g_why_stop = WS_LOOP; break; }
    /* the interrupt poll sa1_step makes at the start of an instruction */
    sa1_request_interrupt(sa1);
    const uint8_t pending = sa1->step.pending_polled ? sa1->step.pending : poll_interrupt(sa1, c->i);
    if (!pending && sa1->step.pending_polled && poll_interrupt(sa1, c->i)) {
      /* A source rose after the poll the last instruction stored (an S-CPU write between two syncs): this instruction's own poll, at
       * its last cycle, sees it, so the interpreter makes it and the interrupt is taken at the next edge. Inside a run nothing rises.
       * An I-bit change point polls itself (sa1c_iedge: taken in place, at its edge): that one goes on compiled. */
      const uint32_t pc0 = ((uint32_t)c->k << 16) | c->pc;
      const Sa1cEntry *e0 = sa1c_lookup(S, pc0, c->mf, c->xf);
      if (!e0 || !sa1c_changes_i(sa1, e0)) {
        g_why_stop = WS_POLL_RISE;
        if (sa1_step(sa1, target)) break;
        continue;
      }
    }
    if (pending) {
      /* Interrupt at an edge: the entry (pushes, vector, its bus cycles) is the interpreter's own step, then the handler is
       * entered compiled right here; its RTI is checked below against what the entry stacked. */
      const uint32_t ret = ((uint32_t)c->k << 16) | c->pc;
      const uint16_t sp = c->sp;
      const uint8_t mx = (uint8_t)((c->mf << 1) | c->xf);
      g_why_stop = WS_INT_ENTRY;
      if (sa1_step(sa1, target)) break;
      S->irq_entries++;
      S->irq_ret_pc24 = ret; S->irq_ret_sp = sp; S->irq_ret_mx = mx; S->irq_depth++;
      continue;
    }
    c->nmiWanted = false; c->irqWanted = false;   /* what sa1_step leaves after its poll (sa1_request_interrupt set them from the sources) */
    const uint32_t pc24 = ((uint32_t)c->k << 16) | c->pc;
    const Sa1cEntry *e = sa1c_lookup(S, pc24, c->mf, c->xf);
    if (!e) { S->no_entry++; g_why_stop = WS_NO_ENTRY; break; }
    const uint64_t clk0 = sa1->master_clock;
    sa1c_enter(sa1, S, target);
    g_why_stop = WS_LEFT_UNCOMPILED;
    if (__builtin_expect(g_why_on, 0)) S->why_entry = pc24;
    const uint32_t r = e->fn(S, SA1C_KEY(pc24, e->m, e->x));
    const uint32_t next = r & 0xffffffu;
    const bool rti = S->rti_seen;
    S->rti_seen = 0;
    made += S->nins;
    sa1c_leave(sa1, S, next);
    if (r & SA1C_LOOP) sa1c_loop_handoff(sa1, S, next, target);
    if (rti && S->irq_depth) {   /* RTI check: the same stack, the same place, the same mode as the entry saw */
      S->irq_depth--;
      if (next == S->irq_ret_pc24 && sa1->cpu->sp == S->irq_ret_sp && (uint8_t)((sa1->cpu->mf << 1) | sa1->cpu->xf) == S->irq_ret_mx)
        S->rti_normal++;
      else
        S->rti_diverted++;   /* the handler rewrote its return: the run simply continues where it went */
    }
    if (r & SA1C_STOP) break;
    if (sa1->master_clock == clk0) { g_why_stop = WS_NOPROG; break; }   /* no progress: leave it to the interpreter */
  }
  return made;
}

/* ---- Attach, switches, counters -------------------------------------------------------------------------------------------- */

Sa1C *sa1c_of(Sa1 *sa1) { return sa1 ? sa1->comp : NULL; }

static void sa1c_print_stats(const Sa1C *S) {
  fprintf(stderr, "[sa1c] insns=%llu stops=%llu no_entry=%llu not_ready=%llu irq_entries=%llu rti_normal=%llu rti_diverted=%llu "
            "slow_acc=%llu slow_fetch=%llu remaps=%llu loop_handoffs=%llu loop_giveups=%llu iedges=%llu inplace=%llu inplace_normal=%llu "
            "inplace_diverted=%llu\n",
            (unsigned long long)S->insns, (unsigned long long)S->stops, (unsigned long long)S->no_entry,
            (unsigned long long)S->not_ready, (unsigned long long)S->irq_entries, (unsigned long long)S->rti_normal,
            (unsigned long long)S->rti_diverted, (unsigned long long)S->slow_acc, (unsigned long long)S->slow_fetch,
            (unsigned long long)S->remaps, (unsigned long long)S->loop_handoffs, (unsigned long long)S->loop_giveups,
            (unsigned long long)S->iedges, (unsigned long long)S->inplace, (unsigned long long)S->inplace_normal,
            (unsigned long long)S->inplace_diverted);
}

static Sa1C *s_stats_S;   /* the chip the exit report is for (SNESRECOMP_SA1_COMPILED_STATS=1); cleared when it is freed after reporting */
static void sa1c_exit_report(void) { if (s_stats_S) sa1c_print_stats(s_stats_S); }

static Sa1C *sa1c_make(Sa1 *sa1) {
  if (sa1->comp) return sa1->comp;
  Sa1C *S = (Sa1C *)calloc(1, sizeof *S);
  if (!S) return NULL;
  S->sa1 = sa1;
  sa1->comp = S;
  if (getenv("SNESRECOMP_SA1_WHY")) { static int once_w; g_why_on = 1; if (!once_w) { once_w = 1; atexit(sa1c_why_report); } }
  if (getenv("SNESRECOMP_SA1_COMPILED_STATS")) { static int once; s_stats_S = S; if (!once) { once = 1; atexit(sa1c_exit_report); } }
  return S;
}

void sa1c_set_table(Sa1 *sa1, const Sa1cTable *table) {
  if (!sa1) return;
  Sa1C *S = sa1c_make(sa1);
  if (!S) return;
  S->table = table && table->abi == SA1C_ABI ? table : NULL;
  S->map_valid = false;
  const char *env = getenv("SNESRECOMP_SA1_COMPILED");
  S->on = S->table != NULL && !(env && env[0] == '0');
  /* Grants are off by default in sa1.c (the interpreter's queries cost less than keeping them). Compiled code lives on them: an
   * access inside a grant is one compare in the generated function, so they are on whenever a table is linked and the switch
   * is not off. SNESRECOMP_SA1_GRANTS=0 forces them off (every shared access then takes the slow path: exact, slower); the
   * answers are the same either way (SA1ANSWERHASH equal with grants on and off). */
  if (S->on) {
    const char *g = getenv("SNESRECOMP_SA1_GRANTS");
    if (!(g && g[0] == '0')) s_grants_on = 1;
  }
}

void sa1c_set_enabled(Sa1 *sa1, bool on) {
  Sa1C *S = sa1 ? sa1->comp : NULL;
  if (S) S->on = on && S->table != NULL;
}

void sa1c_attach(Sa1 *sa1) {
  const Sa1cTable *t = sa1c_generated_table();
  if (t) sa1c_set_table(sa1, t);
}

/* Reset, state load and the S-CPU log's restart (cpu_log_restart -> sa1_cpu_log_reset; sa1_saveload; sa1_reset): everything the
 * compiled tier keeps BETWEEN runs goes back to "nothing known". A save state holds none of it (rule 5): the interrupt-entry
 * bookkeeping, the hand-off to the loop engine (its off-until count is in instructions of the old timeline), the Super MMC
 * mapping the dispatch hash was built for (the loaded registers decide it again), the poll of an I-bit change point. Per-run state
 * (clock, limits, grants copied into `lim`, the ROM controller's saved copy) is set at every sa1c_enter. */
static void sa1c_restart(Sa1 *sa1) {
  Sa1C *S = sa1 ? sa1->comp : NULL;
  if (!S) return;
  S->map_valid = false;
  S->lh_on = S->lh_active = 0;
  S->lh_head = S->lh_from = 0;
  S->lh_ins0 = S->lh_off_until = 0;
  S->ipend = S->ipend_valid = 0;
  S->nest = 0;
  S->rti_seen = 0;
  S->irq_ret_pc24 = S->irq_depth = 0;
  S->irq_ret_sp = 0;
  S->irq_ret_mx = 0;
  S->pfu_t0 = UINT64_MAX;
  S->lim_time = S->due = S->ldue = 0;
  S->lim[0] = S->lim[1] = S->lim[2] = S->lim[3] = 0;
}

static void sa1c_free(Sa1 *sa1) {
  Sa1C *S = sa1->comp;
  if (!S) return;
  if (getenv("SNESRECOMP_SA1_COMPILED_STATS") && s_stats_S == S) { sa1c_print_stats(S); s_stats_S = NULL; }
  free((void *)S->hash);
  free(S);
  sa1->comp = NULL;
}

#define _POSIX_C_SOURCE 200809L
/* BRK, COP, WAI and STP on the new core's S-CPU, and the wait (spec 4.4, 5.2, I4, 7). interp816_decodeStart gives no cycle list for these four;
 * their cycles have no runtime extras (the table's extras mask is 0), so the key is the opcode's. The wait after WAI and STP is published one wait
 * cycle at a time (the table's WAI_IDLE / STP_IDLE entry: one internal cycle with the model's rows), so halts land in it and the wake is sampled
 * through the existing path.
 *   steppable  each model, each mode: one step of the opcode publishes the table entry's cycles (types and lengths); BRK/COP reach the vector,
 *              WAI waits, STP stops; the next step publishes one wait cycle.
 *   wake       an IRQ (I clear and I set) and an NMI due at every clock across several wait cycles. Independent rule: the wait is a run of internal
 *              cycles from the fetch's end; the interrupt is sampled at an idle cycle's start (bsnes: due <= start, lastCycle() before idle() in
 *              instructionWait; fpga: IRQ due <= start + 4, NMI due <= start - 1, and the wait cycles start one internal cycle after WAI's fetch
 *              (its own internal cycle never samples), facts/wai-fpga-sim.md; mesence: due <= start, DetectNmiSignalEdge in ProcessCpuCycle at the cycle's
 *              start, SnesCpu.Shared.h:317-348); the wake follows ONE more idle cycle (bsnes: the idle() after the loop; MesenCE SnesCpu.cpp:63-86
 *              ProcessHaltedState: `over` read before the Idle()). Then the entry (IRQ open, NMI) or the next instruction (IRQ masked: it wakes, not taken).
 *              mesence behavior (D1, facts/mesence-wai-render.md, 73 MesenCE cases): an IRQ open or an NMI up at WAI's own fetch start (taken by WAI's
 *              end-of-instruction check, not by the instruction before) is entered right after the fetch with the CPU still waiting (MesenCE ProcessInterrupt
 *              leaves StopState): IRQ: one wait cycle after the entry (the source is up during the entry's cycles), then the handler's first fetch; NMI: the
 *              CPU waits at the handler until the next interrupt, then the usual wake and a second NMI entry that pushes the handler's address.
 *              Mixed pairs: the behavior model decides (mesence behavior + bsnes timing has D1; bsnes behavior + mesence timing has not).
 *   hdma wake  mesence timing: an HDMA landing at a wait cycle's start locks it (IrqLock, SHP_LOCK_SUPPRESS / SHP_LOCK_DEFER): an IRQ (open or masked) is not
 *              seen there and an NMI's count completes at the next start, so the wake is one cycle later (59 MesenCE cases); on the LAST wait cycle (the one
 *              after the wake) the lock cancels the IRQ sample of the end-of-wait check (D2, 63 MesenCE cases): the instruction after WAI runs first (a NOP:
 *              its internal cycle is a read of PC, the IRQ being pending again) and the IRQ is entered after it (pushed PC = WAI + 2). An NMI is entered.
 *              The rule is an independent simulation of MesenCE's cycle starts (SnesCpu.cpp ProcessHaltedState / ProcessCpuCycle, SnesCpu.Shared.h
 *              DetectNmiSignalEdge); IRQ open measured, masked and NMI derived from the same source lines.
 *   refresh    a refresh and an HDMA due at every clock of the wait land where the model lands them in an internal cycle, and the wait cycles after
 *              them keep their grid. Refresh: bsnes/fpga the end of the cycle it is due in, mesence the next 2-clock step. HDMA: bsnes and mesence
 *              the end of the cycle after the one it is due in (bsnes dmaEdge; tests/shapes/mesence_cut_rules_test.c against MesenCE's mechanism);
 *              fpga seen at clocks 0..2 of a cycle and landing after the next one (facts/dma-fpga-sim.md, within-instruction landing: nb 2 / 3),
 *              which in one-cycle units is a row of the previous unit (QM_EDGE_PREV_CYCLE) served at the unit's end.
 *   stp        an NMI does not wake STP. The stopped steps: bsnes and fpga one 6-clock internal cycle each; mesence timing a 4-clock step with no CPU cycle
 *              (facts/mesence-wai-render.md: 2,991 of 3,000 MesenCE steps are 4 clocks, 9 are 44 = 4 + refresh; SnesCpu.cpp ProcessHaltedState
 *              IncMasterClock4), a refresh landing at its own clock inside it, and no HDMA or DMA ever (ProcessPendingTransfers runs only from a CPU cycle:
 *              zero transfers measured). Mixed pairs: the timing model decides.
 * Synthetic code only. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_scpu.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail, g_core_fails;
static char g_last_fail[200];
static void on_fail(const char *m) { g_core_fails++; snprintf(g_last_fail, sizeof g_last_fail, "%s", m); }
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; } Rig;
/* The behavior axis (spec 6.2a) picks interp816's variant when the CPU is made: set to `beh` for the rig. m: a pure model (the table is m's own); NULL: the pair
 * beh x tim through the resolver (spec 6.2f). */
static void rig_env(const char *beh, const char *tim) { setenv("SNESRECOMP_EXEC_MODEL", beh, 1); setenv("SNESRECOMP_COST_MODEL", tim, 1); unsetenv("SNESRECOMP_TIMING_REF"); }
static void rig_init_m(Rig *r, const ShapeModel *m, uint8_t op, unsigned mode, int iflag) {
  memset(r, 0, sizeof *r);
  core_plain_bus_init(&r->pb, &r->bus);
  r->pb.mem[0x8000] = op; r->pb.mem[0x8001] = 0x12; memset(r->pb.mem + 0x8002, 0xea, 16);
  static const uint16_t vec[] = { 0xffe4, 0xffe6, 0xffea, 0xffee, 0xfff4, 0xfffa, 0xfffe };
  for (unsigned i = 0; i < sizeof vec / sizeof *vec; i++) { r->pb.mem[vec[i]] = 0x00; r->pb.mem[vec[i] + 1] = 0x90; }
  r->pb.mem[0x9000] = 0x40;
  core_scpu_init(&r->c, &r->bus, m); core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  Interp816 *c = r->c.cpu;
  core_scpu_set_pc(&r->c, 0x8000); c->sp = 0x1ff; c->e = mode == 0; c->mf = mode <= 2; c->xf = mode == 0 || mode == 1 || mode == 3; c->i = iflag != 0;
}
static void rig_init(Rig *r, const ShapeModel *m, uint8_t op, unsigned mode, int iflag) { rig_env(m->name, m->name); rig_init_m(r, m, op, mode, iflag); }
static void rig_init_pair(Rig *r, const char *beh, const char *tim, uint8_t op, unsigned mode, int iflag) { rig_env(beh, tim); rig_init_m(r, NULL, op, mode, iflag); }
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }
static void step(Rig *r) { core_scpu_step(&r->s, &r->s.member[0], &r->c); }

static const char *k_models[3] = { "bsnes", "fpga", "mesence" };
enum { MB = 0, MF = 1, MM = 2 };
/* A stopped CPU's step under timing model `ti` (facts/mesence-wai-render.md: MesenCE advances 4 clocks per Exec while stopped; bsnes `L idle()`, the MiSTer core
 * 6-clock internal cycles, facts/wai-fpga-sim.md). */
static uint64_t stop_step_clocks(unsigned ti) { return ti == MM ? 4 : 6; }

static void steppable(void) {
  static const uint8_t ops[] = { 0x00, 0x02, 0xcb, 0xdb };
  for (unsigned mi = 0; mi < 3; mi++) for (unsigned mode = 0; mode < 5; mode++) for (unsigned oi = 0; oi < 4; oi++) {
    const ShapeModel *m = shape_model_find(k_models[mi]);
    const uint8_t op = ops[oi];
    Rig r; rig_init(&r, m, op, mode, 1);
    const int f0 = g_core_fails;
    step(&r);
    if (g_core_fails != f0) { fprintf(stderr, "FAIL %s mode %u op %02x: core failure: %s\n", k_models[mi], mode, op, g_last_fail); g_fail++; rig_free(&r); continue; }
    const S65Shape *sh = shape65_lookup(r.c.table, S65_KEY(op, mode, S65_CLS_INSN, 0), 0);
    CHECK(r.c.log.count == sh->sh.n);
    uint64_t t = 0;
    for (unsigned i = 0; i < r.c.log.count && i < sh->sh.n; i++) {
      const QmEntry *e = &r.c.log.e[i];
      const uint8_t ty = core_scpu_kind_type(sh->sh.c[i].kind);
      const uint64_t len = ty == CORE_ACC_IDLE ? m->internal_clocks : shape_bus_clocks(m, e->arg, 0);
      if (e->reserved != ty || e->start != t || e->length != len) { fprintf(stderr, "FAIL %s mode %u op %02x cycle %u: type %u %llu+%llu, table type %u %llu+%llu\n", k_models[mi], mode, op, i, e->reserved, (unsigned long long)e->start, (unsigned long long)e->length, ty, (unsigned long long)t, (unsigned long long)len); g_fail++; break; }
      t += len;
    }
    if (op == 0x00 || op == 0x02) CHECK(r.c.cpu->k == 0 && r.c.cpu->pc == 0x9000 && r.c.cpu->i);
    else {
      CHECK(op == 0xcb ? r.c.cpu->waiting : r.c.cpu->stopped);
      const size_t n0 = r.c.log.count; const uint64_t c0 = core_log_clock(&r.c.log);
      step(&r);   /* one wait cycle */
      const uint64_t step_len = op == 0xdb ? stop_step_clocks(mi) : m->internal_clocks;
      CHECK(g_core_fails == f0 && r.c.log.count == n0 + 1 && r.c.log.e[n0].reserved == CORE_ACC_IDLE && r.c.log.e[n0].start == c0 && r.c.log.e[n0].length == step_len);
      CHECK(op == 0xcb ? r.c.cpu->waiting : r.c.cpu->stopped);
    }
    rig_free(&r);
  }
}

/* pending at a wait cycle starting at s, under timing model ti */
static int pending(unsigned ti, int nmi, long due, long s) {
  if (ti == MF) return due <= s + (nmi ? -1 : 4);
  return due <= s;
}
static uint16_t rd16(const Rig *r, uint32_t a) { return (uint16_t)(r->pb.mem[a] | r->pb.mem[a + 1] << 8); }

/* D1 (mesence behavior; facts/mesence-wai-render.md departure 1): the interrupt is up at WAI's fetch start ws, so WAI's end-of-instruction check takes it:
 * the entry starts at the fetch's end fe with the CPU still waiting. IRQ: then ONE wait cycle (the IRQ source is up during the entry's cycles: _waiOver), then
 * the handler's first fetch (MesenCE: fetch S, entry S+8..S+70, wait S+70, handler S+76). NMI: the CPU waits at the handler until the next interrupt (_waiOver
 * was cleared by WAI and NeedNmi consumed by the entry), then the usual wake (the cycle that sees it, one more) and a second NMI entry pushing the handler's
 * address. The entry pushes WAI + 1 (native mode: K, PCH, PCL, P from SP $1FF). Returns 1 on a failure. */
static int d1_check(Rig *r, unsigned ti, int kind, long due, long ws, long fe, uint32_t wai, const char *tag) {
  const long ic = (long)r->c.model->internal_clocks;
  const int f0 = g_core_fails;
  char why[256] = "";
  const size_t n0 = r->c.log.count;
  step(r);   /* the entry */
  const long e_start = r->c.log.count > n0 ? (long)r->c.log.e[n0].start : -1, e_end = (long)core_log_clock(&r->c.log);
  if (r->c.log.count < n0 + 7 || r->c.log.e[n0].reserved != CORE_ACC_READ) snprintf(why, sizeof why, "no entry right after WAI's fetch (the step at %ld is %zu cycle(s)), rule: the entry at Fe", e_start, r->c.log.count - n0);
  else if (e_start != fe) snprintf(why, sizeof why, "the entry starts at %ld (Fe%+ld), rule Fe", e_start, e_start - fe);
  else if (!r->c.cpu->waiting) snprintf(why, sizeof why, "the CPU is not waiting after the entry (rule: MesenCE ProcessInterrupt leaves the wait state)");
  else if (rd16(r, 0x1fd) != (uint16_t)(wai + 1)) snprintf(why, sizeof why, "the entry pushed %04x, rule %04x (WAI + 1)", rd16(r, 0x1fd), (unsigned)(uint16_t)(wai + 1));
  else if (kind == 0) {
    step(r);   /* one wait cycle */
    const QmEntry *w = &r->c.log.e[r->c.log.count - 1];
    if (r->c.cpu->waiting || (long)w->start != e_end || (long)w->length != ic || w->reserved != CORE_ACC_IDLE)
      snprintf(why, sizeof why, "after the entry (end %ld): %s, last entry %llu+%llu; rule one wait cycle %ld+%ld, then awake", e_end, r->c.cpu->waiting ? "still waiting" : "awake",
               (unsigned long long)w->start, (unsigned long long)w->length, e_end, ic);
    else {
      const size_t n1 = r->c.log.count;
      step(r);   /* the handler's first instruction */
      if (r->c.log.count <= n1 || (long)r->c.log.e[n1].start != e_end + ic || r->c.log.e[n1].arg != 0x9000)
        snprintf(why, sizeof why, "the handler's fetch is not at %ld from $9000", e_end + ic);
    }
  } else {
    for (unsigned i = 0; i < 30 && !why[0]; i++) {
      step(r);
      const QmEntry *w = &r->c.log.e[r->c.log.count - 1];
      if (!r->c.cpu->waiting || w->reserved != CORE_ACC_IDLE || (long)w->length != ic) snprintf(why, sizeof why, "wait cycle %u after the NMI entry: %s, %llu+%llu", i, r->c.cpu->waiting ? "waiting" : "awake", (unsigned long long)w->start, (unsigned long long)w->length);
    }
    if (!why[0]) {   /* the next interrupt: a second NMI */
      const long now = (long)core_log_clock(&r->c.log), due2 = now + 3;
      CoreInterruptEvent ev2; core_scpu_irq_init(&ev2, &r->c, QM_EVENT_NMI, (uint64_t)due2, 1); core_sched_schedule(&r->s, &ev2.irq.ev);
      long s = now; while (!pending(ti, 1, due2, s)) s += ic;
      for (unsigned i = 0; i < 40 && r->c.cpu->waiting; i++) step(r);
      const long got = r->c.cpu->waiting ? -1 : (long)core_log_clock(&r->c.log);
      step(r);   /* the second entry */
      if (got != s + 2 * ic) snprintf(why, sizeof why, "second NMI due %ld: the wait ends at %ld, rule %ld", due2, got, s + 2 * ic);
      else if (r->c.cpu->pc != 0x9000 || rd16(r, 0x1f9) != 0x9000) snprintf(why, sizeof why, "the second NMI entry pushed %04x (rule $9000, the handler's address)", rd16(r, 0x1f9));
    }
  }
  if (g_core_fails != f0 && !why[0]) snprintf(why, sizeof why, "core failure: %s", g_last_fail);
  if (why[0]) { fprintf(stderr, "FAIL wake %s %s due %ld (WAI fetch %ld, Fe %ld): D1: %s\n", tag, kind == 0 ? "IRQ" : "NMI", due, ws, fe, why); return 1; }
  return 0;
}

/* One WAI with an interrupt due at `due` (clock 0 = the start of the first instruction) on the pair behavior bi x timing ti. pre: a NOP (fetch, internal) before
 * the WAI, so the interrupt can be pending when WAI's fetch starts; fast: the code in bank $80 with MEMSEL set (WAI's fetch 6 clocks, not 8).
 * Independent rule, Fe = the end of WAI's fetch:
 *   bsnes, mesence  the wait cycles start at Fe (bsnes's first loop idle), each sampling at its start (due <= start).
 *   fpga            facts/wai-fpga-sim.md (GHDL MiSTer S-CPU, 754 wake rows, 0 misses): WAI's own internal cycle at Fe never samples (WAIExec is
 *                   set at its end), so the wait cycles start at Fe + 6; one at s sees an IRQ due <= s + 4 and an NMI due <= s - 1, including one
 *                   pending at WAI's fetch or raised in its fetch or its internal cycle. So the wait ends at Fe + 18 for an IRQ due <= Fe + 10 (NMI
 *                   <= Fe + 5; Fe + 4 is the last reachable flag), at Fe + 24 for one due by Fe + 16 (NMI Fe + 11), then every 6 clocks.
 *   mesence behavior, an IRQ open or an NMI due at or before WAI's fetch start: D1 (d1_check).
 * Every model: the wake follows ONE more idle cycle after the one that saw it. The interrupt must reach WAI: with `pre`, one the NOP takes at its
 * end (bsnes: due <= its last cycle's start; fpga: the idleIRQ points, IRQ <= start + 4, NMI <= start - 1) is not a WAI case and is skipped. */
static int wake_one(unsigned bi, unsigned ti, int kind, long due, int pre, int fast) {
  const ShapeModel *m = shape_model_find(k_models[ti]);
  const long ic = (long)m->internal_clocks;
  Rig r;
  if (bi == ti) rig_init(&r, m, 0xcb, 1, kind == 1); else rig_init_pair(&r, k_models[bi], k_models[ti], 0xcb, 1, kind == 1);
  char tag[48]; snprintf(tag, sizeof tag, "%s%s%s%s%s", k_models[bi], bi == ti ? "" : "+", bi == ti ? "" : k_models[ti], pre ? " after NOP" : "", fast ? " fast" : "");
  uint32_t base = 0x8000;
  if (fast) { base = 0x808000; memcpy(r.pb.mem + base, r.pb.mem + 0x8000, 32); r.c.fast = 1; }
  if (pre) { r.pb.mem[base] = 0xea; r.pb.mem[base + 1] = 0xcb; r.pb.mem[base + 2] = 0x12; }
  core_scpu_set_pc(&r.c, base);
  const long lb = (long)shape_bus_clocks(m, base, fast);   /* a fetch: NOP's and WAI's */
  const long ws = pre ? lb + ic : 0, fe = ws + lb;
  if (pre && kind != 1 && due <= ws - ic + (ti == MF ? (kind == 2 ? -1 : 4) : 0)) { rig_free(&r); return -1; }   /* the NOP takes it */
  CoreInterruptEvent ev; core_scpu_irq_init(&ev, &r.c, kind == 2 ? QM_EVENT_NMI : QM_EVENT_IRQ, (uint64_t)due, 1); core_sched_schedule(&r.s, &ev.irq.ev);
  const int f0 = g_core_fails;
  if (pre) step(&r);   /* NOP */
  step(&r);            /* WAI */
  if (bi == MM && kind != 1 && due <= ws) { const int bad = d1_check(&r, ti, kind, due, ws, fe, base + (pre ? 1u : 0u), tag); rig_free(&r); return bad; }
  long s = bi == MF ? fe + ic : fe;
  while (!pending(ti, kind == 2, due, s)) s += ic;
  const long want = s + 2 * ic;   /* the end of the idle after the one that saw it */
  for (unsigned i = 0; i < 40 && r.c.cpu->waiting; i++) step(&r);
  const long got = r.c.cpu->waiting ? -1 : (long)core_log_clock(&r.c.log);
  step(&r);   /* the entry, or the instruction after WAI */
  const uint16_t after = (uint16_t)(base + (pre ? 4 : 3));   /* the instruction after WAI (ORA (dp), 2 bytes): not taken */
  const int entry_ok = kind == 1 ? (r.c.cpu->pc == after) : (r.c.cpu->pc == 0x9000 || r.c.cpu->pc == 0x9001);
  int bad = 0;
  if (g_core_fails != f0 || got != want || !entry_ok) {
    fprintf(stderr, "FAIL wake %s %s due %ld (Fe %ld): the wait ends at %ld (Fe%+ld), rule %ld (Fe%+ld); pc %04x%s%s\n", tag,
            kind == 0 ? "IRQ" : kind == 1 ? "IRQ masked" : "NMI", due, fe, got, got - fe, want, want - fe,
            r.c.cpu->pc, g_core_fails != f0 ? "; core failure: " : "", g_core_fails != f0 ? g_last_fail : "");
    bad = 1;
  }
  rig_free(&r);
  return bad;
}
static unsigned g_wake_cases, g_d1_cases;
static void wake(void) {
  for (unsigned mi = 0; mi < 3; mi++) for (int kind = 0; kind < 3; kind++)   /* 0 IRQ open, 1 IRQ masked, 2 NMI */
    for (long due = 0; due <= 60; due++) {
      const int r = wake_one(mi, mi, kind, due, 0, 0);
      if (r > 0) g_fail++;
      if (r >= 0) g_wake_cases++;
      if (r >= 0 && mi == MM && kind != 1 && due == 0) g_d1_cases++;
    }
  /* the measurements' cases (facts/wai-fpga-sim.md, facts/mesence-wai-render.md): pending at WAI (after a NOP), raised during WAI's fetch and its internal
   * cycle, slow and fast ROM */
  for (unsigned mi = 0; mi < 3; mi++) for (int fast = 0; fast < 2; fast++) for (int pre = 0; pre < 2; pre++) for (int kind = 0; kind < 3; kind++)
    for (long due = 0; due <= 70; due++) {
      if (!pre && !fast) continue;   /* the sweep above */
      const int r = wake_one(mi, mi, kind, due, pre, fast);
      if (r > 0) g_fail++;
      if (r >= 0) g_wake_cases++;
      if (r >= 0 && mi == MM && kind != 1 && due <= (pre ? (fast ? 12 : 14) : 0)) g_d1_cases++;
    }
  /* mixed pairs: D1 is the behavior model's (mesence + bsnes timing has it, bsnes + mesence timing has not); the samples are the timing model's */
  static const unsigned pairs[2][2] = { { MM, MB }, { MB, MM } };
  for (unsigned pi = 0; pi < 2; pi++) for (int pre = 0; pre < 2; pre++) for (int kind = 0; kind < 3; kind++)
    for (long due = 0; due <= 60; due++) {
      const int r = wake_one(pairs[pi][0], pairs[pi][1], kind, due, pre, 0);
      if (r > 0) g_fail++;
      if (r >= 0) g_wake_cases++;
      if (r >= 0 && pairs[pi][0] == MM && kind != 1 && due <= (pre ? 14 : 0)) g_d1_cases++;
    }
}

/* mesence timing: an HDMA and an interrupt in the wait. WAI at $8000 (slow: Fe = 8), a NOP after it; the interrupt due at `due` > 0 (after WAI's fetch start: not
 * D1), an HDMA requested at `hdue`. Independent rule (MesenCE, behavior only): the HDMA is seen at the first cycle start >= hdue (0, Fe, Fe + 6, ...) and runs at
 * the next one (SnesDmaController _dmaStartDelay), its clocks before that cycle's; that start is locked (ProcessCpuCycle: IrqLock). A wait cycle at an unlocked
 * start c (after any HDMA there) sees an IRQ (open or masked: _waiOver) due <= c and an NMI whose count completes there (due <= c; a locked start defers it to the
 * next); exactly one more cycle follows; the end-of-wait check (CheckForInterrupts) enters an NMI, and an open IRQ only if the last cycle's start was unlocked
 * (PrevIrqSource); else the NOP runs (its internal cycle a read of PC: the IRQ is pending again) and the IRQ is entered after it. */
static unsigned g_hdma_wake_cases, g_d2_cases, g_lock_cases;
static int hdma_wake_one(int kind, long due, long hdue) {
  const ShapeModel *m = shape_model_find("mesence");
  const long ic = (long)m->internal_clocks;
  Rig r; rig_init(&r, m, 0xcb, 1, kind == 1);
  r.pb.mem[0x8001] = 0xea;   /* NOP after WAI */
  const long lb = (long)shape_bus_clocks(m, 0x8000, 0), fe = lb;
  CoreInterruptEvent ev; core_scpu_irq_init(&ev, &r.c, kind == 2 ? QM_EVENT_NMI : QM_EVENT_IRQ, (uint64_t)due, 1); core_sched_schedule(&r.s, &ev.irq.ev);
  CoreHaltEvent h; core_halt_init(&h, QM_EVENT_HALT_HDMA, &r.c.part, (uint64_t)hdue, 0, HALT_ROLE_HDMA_LINE, 8); core_halt_lock_from_model(&h, m); core_sched_schedule(&r.s, &h.h.ev);
  const int f0 = g_core_fails;
  step(&r);   /* WAI */
  for (unsigned i = 0; i < 40 && r.c.cpu->waiting; i++) step(&r);
  long got = -1;   /* the end of the last wait cycle (an HDMA landing at its end is published in the same step: it runs at the next cycle's start) */
  for (size_t i = 0; !r.c.cpu->waiting && i < r.c.log.count; i++) if (r.c.log.e[i].kind == QM_UNIT_INSN && r.c.log.e[i].reserved == CORE_ACC_IDLE) got = (long)(r.c.log.e[i].start + r.c.log.e[i].length);
  long land = -1, hlen = 0;
  for (size_t i = 0; i < r.c.log.count; i++) if (r.c.log.e[i].kind == QM_EVENT_HALT_HDMA) { land = (long)r.c.log.e[i].start; hlen = (long)r.c.log.e[i].length; break; }
  /* the rule */
  long b = 0; while (b < hdue) b = b == 0 ? fe : b + ic;   /* the first cycle start >= hdue */
  const long x = b == 0 ? fe : b + ic;                     /* the HDMA runs at the next start */
  long c = fe, end = -1; int seen = 0, last_locked = 0, lock_delayed = 0;
  for (unsigned i = 0; i < 40 && end < 0; i++) {
    const int locked = c == x; const long cs = locked ? c + hlen : c;
    if (seen) { last_locked = locked; end = cs + ic; break; }
    if (!locked && due <= cs) seen = 1;
    if (locked && due <= cs) lock_delayed = 1;   /* the start that would see it is locked: one cycle later */
    c = cs + ic;
  }
  const int d2 = kind == 0 && last_locked;
  int bad = g_core_fails != f0 || got != end || (x < end && (land != x || hlen <= 0));
  char why[256] = "";
  if (!bad) {
    const size_t n0 = r.c.log.count;
    step(&r);   /* the entry, or the NOP */
    if (kind == 2 || (kind == 0 && !d2)) {
      if (r.c.cpu->pc != 0x9000 || rd16(&r, 0x1fd) != 0x8001) { bad = 1; snprintf(why, sizeof why, "no entry after the wait (pc %04x, pushed %04x; rule an entry pushing $8001)", r.c.cpu->pc, rd16(&r, 0x1fd)); }
    } else {
      const QmEntry *e[2] = { NULL, NULL }; unsigned ne = 0;   /* the NOP's two cycles (a halt landing inside it is skipped) */
      for (size_t i = n0; i < r.c.log.count && ne < 2; i++) if (r.c.log.e[i].kind == QM_UNIT_INSN && r.c.log.e[i].pos == ne) e[ne++] = &r.c.log.e[i];
      const int idle_read = kind == 0;   /* IRQ open: the NOP's internal cycle reads PC ($8002) */
      if (r.c.cpu->pc != 0x8002 || ne < 2 || e[0]->arg != 0x8001 || (idle_read ? (e[1]->reserved != CORE_ACC_READ || e[1]->arg != 0x8002) : e[1]->reserved != CORE_ACC_IDLE)) {
        bad = 1; snprintf(why, sizeof why, "the NOP after WAI does not run %s (pc %04x)", idle_read ? "with its internal cycle a read of PC" : "", r.c.cpu->pc);
      } else if (kind == 0) {
        step(&r);   /* the IRQ entry after the NOP */
        if (r.c.cpu->pc != 0x9000 || rd16(&r, 0x1fd) != 0x8002) { bad = 1; snprintf(why, sizeof why, "the IRQ is not entered after the NOP (pc %04x, pushed %04x; rule $8002)", r.c.cpu->pc, rd16(&r, 0x1fd)); }
      }
    }
  }
  if (bad) fprintf(stderr, "FAIL hdma wake mesence %s due %ld, HDMA requested %ld: HDMA at %ld (rule %ld) len %ld; the wait ends at %ld, rule %ld%s%s%s%s%s\n",
                   kind == 0 ? "IRQ" : kind == 1 ? "IRQ masked" : "NMI", due, hdue, land, x, hlen, got, end, lock_delayed ? " (the sample start locked)" : "", d2 ? " (D2: the NOP first)" : "",
                   why[0] ? "; " : "", why, g_core_fails != f0 ? g_last_fail : "");
  g_d2_cases += d2; g_lock_cases += lock_delayed;
  rig_free(&r);
  return bad;
}
static void hdma_wake(void) {
  for (int kind = 0; kind < 3; kind++) for (long due = 1; due <= 50; due++) for (long hdue = 0; hdue <= 50; hdue++) {
    if (hdma_wake_one(kind, due, hdue)) g_fail++;
    g_hdma_wake_cases++;
  }
}

static unsigned g_refresh_cases;
static void refresh(void) {
  for (unsigned mi = 0; mi < 3; mi++) for (int hdma = 0; hdma < 2; hdma++) {
    const ShapeModel *m = shape_model_find(k_models[mi]);
    const long lf = (long)shape_bus_clocks(m, 0x8000, 0), ic = (long)m->internal_clocks;
    for (long due = lf + 1; due <= 60; due++) {
      Rig r; rig_init(&r, m, 0xcb, 1, 1);
      const QmKind hk = hdma ? QM_EVENT_HALT_HDMA : QM_EVENT_HALT_REFRESH;
      CoreHaltEvent h; core_halt_init(&h, hk, &r.c.part, (uint64_t)due, 0, hdma ? HALT_ROLE_HDMA_LINE : HALT_ROLE_REFRESH, hdma ? 8 : 0); core_sched_schedule(&r.s, &h.h.ev);
      const int f0 = g_core_fails;
      for (unsigned i = 0; i < 20; i++) step(&r);
      long land = -1, len = 0; size_t at = 0;
      for (size_t i = 0; i < r.c.log.count; i++) if (r.c.log.e[i].kind == hk) { land = (long)r.c.log.e[i].start; len = (long)r.c.log.e[i].length; at = i; break; }
      long want;
      if (!hdma) { if (mi == 2) want = due + (due & 1); else { want = lf; while (want < due) want += ic; } }
      else if (mi == 1) { want = lf; while (want + 2 < due) want += ic; want += 2 * ic; }   /* fpga: seen at pos <= 2 of a cycle, the halt after the next one */
      else { want = lf; while (want < due) want += ic; want += ic; }   /* bsnes, mesence: after the cycle following the one it is due in */
      int ok = g_core_fails == f0 && land == want && len > 0;
      /* the wait cycles after it keep their grid, shifted by its length */
      for (size_t i = at + 1; ok && i < r.c.log.count; i++) {
        const QmEntry *e = &r.c.log.e[i];
        if (e->kind == hk) continue;
        const long shifted = (long)e->start - len;
        if (e->reserved != CORE_ACC_IDLE || (mi != 2 && (shifted - lf) % ic != 0 && e->unit_offset == 0)) ok = 0;
      }
      if (!ok) { fprintf(stderr, "FAIL %s %s due %ld: landed %ld len %ld, rule %ld%s%s\n", hdma ? "HDMA" : "refresh", k_models[mi], due, land, len, want, g_core_fails != f0 ? "; core failure: " : "", g_core_fails != f0 ? g_last_fail : ""); g_fail++; }
      g_refresh_cases++;
      rig_free(&r);
    }
  }
}

static void stp_never_wakes(void) {
  for (unsigned mi = 0; mi < 3; mi++) {
    Rig r; rig_init(&r, shape_model_find(k_models[mi]), 0xdb, 1, 0);
    CoreInterruptEvent ev; core_scpu_irq_init(&ev, &r.c, QM_EVENT_NMI, 10, 1); core_sched_schedule(&r.s, &ev.irq.ev);
    const int f0 = g_core_fails;
    for (unsigned i = 0; i < 30; i++) step(&r);
    CHECK(g_core_fails == f0 && r.c.cpu->stopped && r.c.cpu->pc == 0x8001);
    for (size_t i = 1; i < r.c.log.count; i++) if (r.c.log.e[i].reserved != CORE_ACC_IDLE) { CHECK(!"an access after STP"); break; }
    rig_free(&r);
  }
}

/* The stopped CPU's steps after STP, per pair (the timing model decides: a step is a timing row). Clock U = the end of STP's own unit. Rule:
 *   steps     ti bsnes/fpga: 6-clock internal cycles; ti mesence: 4-clock steps (facts/mesence-wai-render.md, SnesCpu.cpp ProcessHaltedState IncMasterClock4).
 *   refresh   due at U + 1 .. U + 40: bsnes/fpga at the end of the 6-clock cycle it is due in; mesence at its own clock (the next even clock: the 2-clock step that
 *             reaches it, as in every cycle), inside the 4-clock step, which becomes 44 (MesenCE: 9 of 3,000 steps); the grid continues after it.
 *   HDMA      bsnes: after the cycle following the one it is due in; fpga: seen at clocks 0..2 of a cycle, after the next one (as in the WAI wait, refresh()
 *             above); mesence: never while stopped (ProcessPendingTransfers is called only from a CPU cycle; zero transfers measured). */
static unsigned g_stp_cases;
static int stp_one(unsigned bi, unsigned ti, int what, long d) {
  const ShapeModel *m = shape_model_find(k_models[ti]);
  Rig r;
  if (bi == ti) rig_init(&r, m, 0xdb, 1, 1); else rig_init_pair(&r, k_models[bi], k_models[ti], 0xdb, 1, 1);
  const int f0 = g_core_fails;
  step(&r);   /* STP */
  const long u = (long)core_log_clock(&r.c.log), st = (long)stop_step_clocks(ti), ic = 6;
  const size_t n0 = r.c.log.count;
  const QmKind hk = what == 2 ? QM_EVENT_HALT_HDMA : QM_EVENT_HALT_REFRESH;
  CoreHaltEvent h;
  if (what) { core_halt_init(&h, hk, &r.c.part, (uint64_t)(u + d), 0, what == 2 ? HALT_ROLE_HDMA_LINE : HALT_ROLE_REFRESH, what == 2 ? 8 : 0); core_halt_lock_from_model(&h, m); core_sched_schedule(&r.s, &h.h.ev); }
  for (unsigned i = 0; i < 50; i++) step(&r);
  const long due = u + d;
  long want = -1;
  if (what == 1) { if (ti == MM) want = due + (due & 1); else { want = u; while (want < due) want += ic; } }
  else if (what == 2 && ti == MB) { want = u; while (want < due) want += ic; want += ic; }
  else if (what == 2 && ti == MF) { want = u; while (want + 2 < due) want += ic; want += 2 * ic; }
  long land = -1, len = 0;
  for (size_t i = n0; i < r.c.log.count && land < 0; i++) if (r.c.log.e[i].kind == QM_EVENT_HALT_REFRESH || r.c.log.e[i].kind == QM_EVENT_HALT_HDMA) { land = (long)r.c.log.e[i].start; len = (long)r.c.log.e[i].length; }
  int ok = g_core_fails == f0 && r.c.cpu->stopped;
  long t = u;   /* contiguous; every unit start on the step grid (shifted by the halt) */
  for (size_t i = n0; ok && i < r.c.log.count; i++) {
    const QmEntry *e = &r.c.log.e[i];
    if ((long)e->start != t) ok = 0;
    t = (long)(e->start + e->length);
    if (e->kind == QM_EVENT_HALT_REFRESH || e->kind == QM_EVENT_HALT_HDMA) continue;
    if (e->reserved != CORE_ACC_IDLE) ok = 0;
    const long shifted = (long)e->start - (land >= 0 && (long)e->start > land ? len : 0) - u;
    if (e->unit_offset == 0 && shifted % st) ok = 0;
    if (e->unit_offset == 0 && e->length != (uint64_t)st && !(land >= 0 && (long)(e->start + e->length) == land)) ok = 0;
  }
  if (ok && land != want) ok = 0;
  if (ok && want >= 0 && len <= 0) ok = 0;
  if (!ok) fprintf(stderr, "FAIL stp %s%s%s %s due U%+ld (U %ld): the steps are not %ld clocks or the %s lands at %ld (rule %ld)%s%s\n", k_models[bi], bi == ti ? "" : "+", bi == ti ? "" : k_models[ti],
                   what == 0 ? "plain" : what == 1 ? "refresh" : "HDMA", d, u, st, what == 2 ? "HDMA" : "refresh", land, want, g_core_fails != f0 ? "; core failure: " : "", g_core_fails != f0 ? g_last_fail : "");
  rig_free(&r);
  return !ok;
}
static void stp_steps(void) {
  static const unsigned pairs[5][2] = { { MB, MB }, { MF, MF }, { MM, MM }, { MM, MB }, { MB, MM } };
  for (unsigned pi = 0; pi < 5; pi++) for (int what = 0; what < 3; what++) for (long d = what ? 1 : 0; d <= (what ? 40 : 0); d++) {
    if (stp_one(pairs[pi][0], pairs[pi][1], what, d)) g_fail++;
    g_stp_cases++;
  }
}

int main(void) {
  shape_models_register_builtins();
  core_set_fail_handler(on_fail);
  steppable();
  wake();
  refresh();
  hdma_wake();
  stp_never_wakes();
  stp_steps();
  core_set_fail_handler(NULL);
  printf("S-CPU BRK/COP/WAI/STP and the wait: %u wake cases (%u mesence D1), %u refresh cases, %u HDMA-in-wait cases (mesence: %u lock-delayed, %u D2), %u STP cases, 3 models + 2 mixed pairs\n",
         g_wake_cases, g_d1_cases, g_refresh_cases, g_hdma_wake_cases, g_lock_cases, g_d2_cases, g_stp_cases);
  if (g_fail) { printf("S-CPU wait: %d failures\n", g_fail); return 1; }
  printf("S-CPU wait: ok\n");
  return 0;
}

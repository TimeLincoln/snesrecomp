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
 *              Known departure, not tested: mesence with an IRQ open or an NMI pending at WAI's own fetch start (MesenCE takes it right after the fetch).
 *   refresh    a refresh and an HDMA due at every clock of the wait land where the model lands them in an internal cycle, and the wait cycles after
 *              them keep their grid. Refresh: bsnes/fpga the end of the cycle it is due in, mesence the next 2-clock step. HDMA: bsnes and mesence
 *              the end of the cycle after the one it is due in (bsnes dmaEdge; tests/shapes/mesence_cut_rules_test.c against MesenCE's mechanism);
 *              fpga seen at clocks 0..2 of a cycle and landing after the next one (facts/dma-fpga-sim.md, within-instruction landing: nb 2 / 3),
 *              which in one-cycle units is a row of the previous unit (QM_EDGE_PREV_CYCLE) served at the unit's end.
 *   stp        an NMI does not wake STP.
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
static void rig_init(Rig *r, const ShapeModel *m, uint8_t op, unsigned mode, int iflag) {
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
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }
static void step(Rig *r) { core_scpu_step(&r->s, &r->s.member[0], &r->c); }

static const char *k_models[3] = { "bsnes", "fpga", "mesence" };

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
      CHECK(g_core_fails == f0 && r.c.log.count == n0 + 1 && r.c.log.e[n0].reserved == CORE_ACC_IDLE && r.c.log.e[n0].start == c0 && r.c.log.e[n0].length == m->internal_clocks);
      CHECK(op == 0xcb ? r.c.cpu->waiting : r.c.cpu->stopped);
    }
    rig_free(&r);
  }
}

/* pending at a wait cycle starting at s */
static int pending(unsigned mi, int nmi, long due, long s) {
  if (mi == 1) return due <= s + (nmi ? -1 : 4);
  return due <= s;
}
/* One WAI with an interrupt due at `due` (clock 0 = the start of the first instruction). pre: a NOP (fetch, internal) before the WAI, so the
 * interrupt can be pending when WAI's fetch starts; fast: the code in bank $80 with MEMSEL set (WAI's fetch 6 clocks, not 8).
 * Independent rule, Fe = the end of WAI's fetch:
 *   bsnes, mesence  the wait cycles start at Fe (bsnes's first loop idle), each sampling at its start (due <= s).
 *   fpga            facts/wai-fpga-sim.md (GHDL MiSTer S-CPU, 754 wake rows, 0 misses): WAI's own internal cycle at Fe never samples (WAIExec is
 *                   set at its end), so the wait cycles start at Fe + 6; one at s sees an IRQ due <= s + 4 and an NMI due <= s - 1, including one
 *                   pending at WAI's fetch or raised in its fetch or its internal cycle. So the wait ends at Fe + 18 for an IRQ due <= Fe + 10 (NMI
 *                   <= Fe + 5; Fe + 4 is the last reachable flag), at Fe + 24 for one due by Fe + 16 (NMI Fe + 11), then every 6 clocks.
 * Every model: the wake follows ONE more idle cycle after the one that saw it. The interrupt must reach WAI: with `pre`, one the NOP takes at its
 * end (bsnes: due <= its last cycle's start; fpga: the idleIRQ points, IRQ <= start + 4, NMI <= start - 1) is not a WAI case and is skipped. */
static int wake_one(unsigned mi, int kind, long due, int pre, int fast) {
  const ShapeModel *m = shape_model_find(k_models[mi]);
  const long ic = (long)m->internal_clocks;
  Rig r; rig_init(&r, m, 0xcb, 1, kind == 1);
  uint32_t base = 0x8000;
  if (fast) { base = 0x808000; memcpy(r.pb.mem + base, r.pb.mem + 0x8000, 32); r.c.fast = 1; }
  if (pre) { r.pb.mem[base] = 0xea; r.pb.mem[base + 1] = 0xcb; r.pb.mem[base + 2] = 0x12; }
  core_scpu_set_pc(&r.c, base);
  const long lb = (long)shape_bus_clocks(m, base, fast);   /* a fetch: NOP's and WAI's */
  const long ws = pre ? lb + ic : 0, fe = ws + lb;
  if (pre && kind != 1 && due <= ws - ic + (mi == 1 ? (kind == 2 ? -1 : 4) : 0)) { rig_free(&r); return -1; }   /* the NOP takes it */
  CoreInterruptEvent ev; core_scpu_irq_init(&ev, &r.c, kind == 2 ? QM_EVENT_NMI : QM_EVENT_IRQ, (uint64_t)due, 1); core_sched_schedule(&r.s, &ev.irq.ev);
  long s = mi == 1 ? fe + ic : fe;
  while (!pending(mi, kind == 2, due, s)) s += ic;
  const long want = s + 2 * ic;   /* the end of the idle after the one that saw it */
  const int f0 = g_core_fails;
  if (pre) step(&r);   /* NOP */
  step(&r);            /* WAI */
  for (unsigned i = 0; i < 40 && r.c.cpu->waiting; i++) step(&r);
  const long got = r.c.cpu->waiting ? -1 : (long)core_log_clock(&r.c.log);
  step(&r);   /* the entry, or the instruction after WAI */
  const uint16_t after = (uint16_t)(base + (pre ? 4 : 3));   /* the instruction after WAI (ORA (dp), 2 bytes): not taken */
  const int entry_ok = kind == 1 ? (r.c.cpu->pc == after) : (r.c.cpu->pc == 0x9000 || r.c.cpu->pc == 0x9001);
  int bad = 0;
  if (g_core_fails != f0 || got != want || !entry_ok) {
    fprintf(stderr, "FAIL wake %s %s%s%s due %ld (Fe %ld): the wait ends at %ld (Fe%+ld), rule %ld (Fe%+ld); pc %04x%s%s\n", k_models[mi],
            kind == 0 ? "IRQ" : kind == 1 ? "IRQ masked" : "NMI", pre ? " after NOP" : "", fast ? " fast" : "", due, fe, got, got - fe, want, want - fe,
            r.c.cpu->pc, g_core_fails != f0 ? "; core failure: " : "", g_core_fails != f0 ? g_last_fail : "");
    bad = 1;
  }
  rig_free(&r);
  return bad;
}
static unsigned g_wake_cases;
static void wake(void) {
  for (unsigned mi = 0; mi < 3; mi++) for (int kind = 0; kind < 3; kind++)   /* 0 IRQ open, 1 IRQ masked, 2 NMI */
    for (long due = 0; due <= 60; due++) {
      if (mi == 2 && due == 0 && kind != 1) continue;   /* the known mesence departure (header) */
      const int r = wake_one(mi, kind, due, 0, 0);
      if (r > 0) g_fail++;
      if (r >= 0) g_wake_cases++;
    }
  /* the measurement's cases (facts/wai-fpga-sim.md): pending at WAI (after a NOP), raised during WAI's fetch and its internal cycle, slow and fast ROM */
  for (unsigned mi = 0; mi < 2; mi++) for (int fast = 0; fast < 2; fast++) for (int pre = 0; pre < 2; pre++) for (int kind = 0; kind < 3; kind++)
    for (long due = 0; due <= 70; due++) {
      if (!pre && !fast) continue;   /* the sweep above */
      const int r = wake_one(mi, kind, due, pre, fast);
      if (r > 0) g_fail++;
      if (r >= 0) g_wake_cases++;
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

int main(void) {
  shape_models_register_builtins();
  core_set_fail_handler(on_fail);
  steppable();
  wake();
  refresh();
  stp_never_wakes();
  core_set_fail_handler(NULL);
  printf("S-CPU BRK/COP/WAI/STP and the wait: %u wake cases, %u refresh cases, 3 models\n", g_wake_cases, g_refresh_cases);
  if (g_fail) { printf("S-CPU wait: %d failures\n", g_fail); return 1; }
  printf("S-CPU wait: ok\n");
  return 0;
}

#define _POSIX_C_SOURCE 200809L
/* A refresh due at every clock around the member ends of a synthetic block lands at the reference landing, the same through every
 * publication path (spec I4, I6, 4.2, 4.3, 5.3):
 *   interp    the interpreter, one instruction at a time (core_scpu_step)
 *   insn      the compiled tier, one instruction at a time by shape id (core_bridge_publish_insn)
 *   block     the compiled tier, the members merged into one block (core_bridge_publish_block)
 *   reference the timing model's rule, computed here from the members' cycle lists and the cited sources, not from the edge rows:
 *     bsnes   the refresh runs inside step(), after the step whose end reaches the point (sfc/cpu/timing.cpp:53); steps are a whole cycle
 *             (idle(), write(): memory.cpp) or a read's first len-4 clocks and its last 4 (read(): step<N-4>, bus read, step<4>).
 *             So: the first cycle end, or a read's end - 4, at or after the due time.
 *     fpga    the halt starts at the first CPU cycle end at or after the request (facts/dma-fpga-sim.md, "Within-instruction landing",
 *             14823 + 3310 halts; k_fpga_rules END lag 0).
 *     mesence the refresh fires in the 2-clock Exec() that reaches the point and stalls there (SnesMemoryManager.cpp Exec, ProcessEvent
 *             DramRefresh -> IncMasterClock40): the first 2-clock step end at or after the due time.
 *   In all three a due time EQUAL to a cycle end is served at that end: the step (cycle) that ends there sees it. An instruction end is
 *   no different from any other cycle end, so a refresh due exactly at a member end lands there, in a block and one by one alike; at the
 *   block's (or the last unit's) end it lands at that end too, before the next unit.
 * Code in slow ROM (bank $00), fast ROM (bank $80, MEMSEL) and WRAM ($7E), emulation and native mode, the three models; in fast ROM only
 * the one-by-one paths (a block is composed at slow ROM speed, shape65.c d_compose, MEMSEL 0). Synthetic code only: no game data. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

enum { REFRESH_LEN = 40, MAXM = 8 };
typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; CoreBridge br; } Rig;
static void rig_init(Rig *r, const ShapeModel *m, uint32_t pc24, const uint8_t *prog, unsigned n, int emu, int fast) {
  memset(r, 0, sizeof *r);
  core_plain_bus_init(&r->pb, &r->bus); memcpy(r->pb.mem + pc24, prog, n);
  core_scpu_init(&r->c, &r->bus, m); core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  r->c.fast = fast;
  core_bridge_init(&r->br, &r->s, &r->s.member[0], &r->c);
  CoreMachineState st; memset(&st, 0, sizeof st);
  st.pc24 = pc24; st.sp = 0x01ff; st.e = (uint8_t)emu; st.flags = emu ? 0x34 : 0x04;   /* I set: no interrupt in this test */
  core_bridge_handback(&r->br, &st);
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

typedef struct Mem { uint32_t key; unsigned n; uint32_t addr[CORE_SCPU_MAX_CYCLES]; uint8_t type[CORE_SCPU_MAX_CYCLES], len[CORE_SCPU_MAX_CYCLES]; } Mem;

/* The reference landing: the first point at or after `due` (relative to the block start) where the model's refresh may run; ~0 if none
 * before or at the block end (the refresh follows the block). */
static uint64_t ref_landing(const char *model, const Mem *mm, unsigned nmem, uint64_t due) {
  uint64_t t = 0;
  const int bsnes = !strcmp(model, "bsnes"), mes = !strcmp(model, "mesence");
  for (unsigned i = 0; i < nmem; i++)
    for (unsigned c = 0; c < mm[i].n; c++) {
      const uint64_t s = t, e = t + mm[i].len[c];
      if (mes) { for (uint64_t p = s + 2; p <= e; p += 2) if (p >= due) return p; }
      else {
        if (bsnes && mm[i].type[c] == CORE_ACC_READ && e - 4 > s && e - 4 >= due) return e - 4;
        if (e >= due) return e;
      }
      t = e;
    }
  return ~0ull;
}

typedef struct Res { uint64_t end, halt; int applied; } Res;

static unsigned g_cases, g_at_end, g_bad[3];
static const char *const k_path[3] = { "interp", "insn", "block" };

static void one_case(const char *model, uint32_t pc24, const uint8_t *prog, unsigned plen, unsigned nmem, int emu, int fast) {
  const ShapeModel *m = shape_model_find(model);
  if (!m) { CHECK(m != NULL); return; }
  Mem mm[MAXM]; QmBlockMember bm[MAXM]; uint64_t mend[MAXM]; uint64_t c0 = 0, blen = 0;
  { Rig a; rig_init(&a, m, pc24, prog, plen, emu, fast);   /* the interpreter names each member's shape and cycles */
    c0 = core_bridge_clock(&a.br);
    for (unsigned i = 0; i < nmem; i++) {
      CoreMachineState st; core_bridge_take_state(&a.br, &st);
      core_scpu_step(&a.s, &a.s.member[0], &a.c);
      CHECK(a.c.last_extras == 0);
      mm[i].key = a.c.last_key; mm[i].n = a.c.unit.ncyc;
      for (unsigned c = 0; c < mm[i].n; c++) { mm[i].addr[c] = a.c.unit.cyc[c].addr; mm[i].type[c] = a.c.unit.cyc[c].type; mm[i].len[c] = a.c.unit.cyc[c].len; }
      bm[i] = (QmBlockMember){ mm[i].key, st.pc24, 0 };
      mend[i] = core_bridge_clock(&a.br) - c0;
    }
    blen = mend[nmem - 1];
    rig_free(&a); }
  const QmBlockDef def = { (pc24 >> 16) == 0x7e ? QM_BLK_RAM_IMAGE : QM_BLK_AOT_ROM, (pc24 >> 16) == 0x7e ? QM_BLKV_NO_WRITE_SEEN : QM_BLKV_NONE, 0, bm, (uint16_t)nmem };
  /* Each path's reference is computed from that path's own cycles: the interpreter's recorded accesses (interp), the table's cycle kinds (insn and block; the
   * block is composed from the same kinds). Where those two differ (mesence E-mode RMW: the table's dummy write, 8 clocks, vs the interpreter's internal cycle, 6),
   * that is not this test's subject. */
  Mem ms[MAXM]; uint64_t send[MAXM];
  { Rig a; rig_init(&a, m, pc24, prog, plen, emu, fast);
    for (unsigned i = 0; i < nmem; i++) {
      core_bridge_publish_insn(&a.br, mm[i].key, 0, mm[i].addr, mm[i].n);
      ms[i] = mm[i];
      for (unsigned c = 0; c < ms[i].n; c++) { ms[i].type[c] = a.c.unit.cyc[c].type; ms[i].len[c] = a.c.unit.cyc[c].len; }
      send[i] = core_bridge_clock(&a.br) - c0;
    }
    rig_free(&a); }
  /* every clock within 10 of a member end (the last one included), and past the block end */
  for (uint64_t due = 1; due <= blen + 12; due++) {
    int near = 0, at_any = 0;
    for (unsigned i = 0; i < nmem; i++) { near |= due + 10 >= mend[i] && due <= mend[i] + 10; at_any |= due == mend[i] || due == send[i]; }
    if (!near) continue;
    g_at_end += at_any; g_cases++;
    for (unsigned p = 0; p < 3; p++) {
      if (p == 2 && fast) continue;   /* the block composition is slow ROM only (shape65.c d_compose: MEMSEL 0) */
      const Mem *cy = p ? ms : mm; const uint64_t len = p ? send[nmem - 1] : blen;
      int at_end = 0;
      for (unsigned i = 0; i < nmem; i++) at_end |= due == (p ? send[i] : mend[i]);
      Rig g; rig_init(&g, m, pc24, prog, plen, emu, fast);
      CoreHaltEvent h; core_halt_init(&h, QM_EVENT_HALT_REFRESH, &g.c.part, c0 + due, 0, HALT_ROLE_REFRESH, 0);
      core_sched_schedule(&g.s, &h.h.ev);
      uint64_t end = 0;
      if (p == 0) for (unsigned i = 0; i < nmem; i++) end = core_scpu_step(&g.s, &g.s.member[0], &g.c);
      else if (p == 1) for (unsigned i = 0; i < nmem; i++) end = core_bridge_publish_insn(&g.br, mm[i].key, 0, mm[i].addr, mm[i].n);
      else { QmBlockUnit blk; QmEdge edges[2048]; end = core_bridge_publish_block(&g.br, &blk, &def, edges, 2048); }
      int pending = 0;
      for (unsigned k = 0; k < g.s.npend; k++) pending |= g.s.pend[k] == &h.h.ev;
      const Res r = { end - c0, h.h.ev.base.start - c0, !pending };
      rig_free(&g);
      const uint64_t L = ref_landing(model, cy, nmem, due);
      const Res want = L == ~0ull ? (Res){ len, due, 0 } : (Res){ len + REFRESH_LEN, L, 1 };
      const int ok = r.applied == want.applied && r.end == want.end && (!want.applied || r.halt == want.halt);
      if (!ok && g_bad[p]++ < (getenv("RME_ALL") ? 100000u : 4u))
        fprintf(stderr, "FAIL refresh %s %s %06X %s due %llu%s: %s end %llu halt %llu%s, reference end %llu halt %llu%s\n", model, fast ? "fast" : "slow", pc24,
                emu ? "E" : "native", (unsigned long long)due, at_end ? " (a member end)" : "", k_path[p], (unsigned long long)r.end,
                (unsigned long long)r.halt, r.applied ? "" : " (carried)", (unsigned long long)want.end, (unsigned long long)want.halt, want.applied ? "" : " (carried)");
    }
  }
}

int main(void) {
  shape_models_register_builtins();
  /* E mode: LDA #$12; STA $0300; INC $0300; NOP; LDX $0300; TAX */
  static const uint8_t p_emu[] = { 0xa9, 0x12, 0x8d, 0x00, 0x03, 0xee, 0x00, 0x03, 0xea, 0xae, 0x00, 0x03, 0xaa };
  /* native M16 X16: LDA #$1234; STA $0300; PHA; PLA; XBA; INX; STZ $0302; NOP */
  static const uint8_t p_nat[] = { 0xa9, 0x34, 0x12, 0x8d, 0x00, 0x03, 0x48, 0x68, 0xeb, 0xe8, 0x9c, 0x02, 0x03, 0xea };
  static const char *const models[3] = { "bsnes", "fpga", "mesence" };
  static const struct { uint32_t pc; int fast; } where[3] = { { 0x008000, 0 }, { 0x808000, 1 }, { 0x7e2000, 0 } };   /* slow ROM, fast ROM, WRAM */
  for (unsigned mi = 0; mi < 3; mi++) for (unsigned b = 0; b < 3; b++) {
    one_case(models[mi], where[b].pc, p_emu, sizeof p_emu, 6, 1, where[b].fast);
    one_case(models[mi], where[b].pc, p_nat, sizeof p_nat, 8, 0, where[b].fast);
  }
  printf("refresh at member ends: %u due times (%u exactly at a member end) x 3 paths, 3 models, slow ROM / fast ROM / WRAM, E and native\n", g_cases, g_at_end);
  for (unsigned p = 0; p < 3; p++) CHECK(g_bad[p] == 0);
  if (g_bad[0] + g_bad[1] + g_bad[2]) fprintf(stderr, "refresh at member ends: mismatches interp %u, insn %u, block %u\n", g_bad[0], g_bad[1], g_bad[2]);
  if (g_fail) { fprintf(stderr, "refresh at member ends: %d failures\n", g_fail); return 1; }
  printf("refresh at member ends: ok\n"); return 0;
}

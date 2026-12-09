#define _POSIX_C_SOURCE 200809L
/* A composed block equals its members published one by one, at every MEMSEL the code can run under (spec I6, 4.2, 4.5, 5.3, 5.4):
 * MEMSEL is run-time state, so the block's composition takes it as an input, as per-instruction publication does (CoreScpu.fast).
 * Code in slow ROM ($00), fast ROM ($80 and $C0 with MEMSEL=1, and $80 with MEMSEL=0 as the control) and WRAM, emulation and native, under bsnes, fpga and mesence.
 * Per case, the members are published three ways: the interpreter one by one (core_scpu_step), the compiled tier one by one
 * (core_bridge_publish_insn) and as one block (core_bridge_publish_block). Swept across the block: a refresh halt and an HDMA halt due at every clock (the
 * landing and the end must match), and an IRQ due at every clock (the block is cut at the member the interrupt is taken after, which must be the one the
 * interpreter takes it after, with the same clock). Also: a block published when MEMSEL changed since it started is refused (nothing published). Synthetic code only. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

enum { MAXM = 8 };
typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; CoreBridge br; } Rig;
static void rig_init(Rig *r, const ShapeModel *m, uint32_t pc24, const uint8_t *prog, unsigned n, int emu, int fast, int iflag) {
  memset(r, 0, sizeof *r);
  core_plain_bus_init(&r->pb, &r->bus); memcpy(r->pb.mem + pc24, prog, n);
  memset(r->pb.mem + pc24 + n, 0xea, 16);
  r->pb.mem[0xffee] = 0x00; r->pb.mem[0xffef] = 0x90; r->pb.mem[0xffea] = 0x00; r->pb.mem[0xffeb] = 0x90;   /* vectors: RTI at $9000 */
  r->pb.mem[0xfffe] = 0x00; r->pb.mem[0xffff] = 0x90; r->pb.mem[0xfffa] = 0x00; r->pb.mem[0xfffb] = 0x90; r->pb.mem[0x9000] = 0x40;
  core_scpu_init(&r->c, &r->bus, m); core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  r->c.fast = fast;
  core_bridge_init(&r->br, &r->s, &r->s.member[0], &r->c);
  CoreMachineState st; memset(&st, 0, sizeof st);
  st.pc24 = pc24; st.sp = 0x01ff; st.e = (uint8_t)emu; st.flags = (uint8_t)((emu ? 0x30 : 0) | (iflag ? 4 : 0));
  core_bridge_handback(&r->br, &st);
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

typedef struct Mem { uint32_t key, pc; unsigned n; uint32_t addr[CORE_SCPU_MAX_CYCLES]; } Mem;
static unsigned g_cases, g_bad[3];

static const char *k_name[3] = { "refresh", "hdma", "irq" };
static void report(const char *what, const char *model, uint32_t pc24, int fast, int emu, uint64_t due, const char *why) {
  if (g_bad[what[0] == 'r' ? 0 : what[0] == 'h' ? 1 : 2]++ < (getenv("BF_ALL") ? 100000u : 4u)) fprintf(stderr, "FAIL %s %s %06X fast=%d %s due %llu: %s\n", what, model, pc24, fast, emu ? "E" : "native", (unsigned long long)due, why);
}

static void one_case(const char *model, uint32_t pc24, const uint8_t *prog, unsigned plen, unsigned nmem, int emu, int fast) {
  const ShapeModel *m = shape_model_find(model);
  if (!m) { CHECK(m != NULL); return; }
  Mem mm[MAXM]; QmBlockMember bm[MAXM];
  uint64_t c0, blen_one, mend[MAXM];   /* the one-by-one extent without events, and each member's end */
  { Rig a; rig_init(&a, m, pc24, prog, plen, emu, fast, 1);
    c0 = core_bridge_clock(&a.br);
    for (unsigned i = 0; i < nmem; i++) {
      CoreMachineState st; core_bridge_take_state(&a.br, &st);
      core_scpu_step(&a.s, &a.s.member[0], &a.c);
      mm[i].key = a.c.last_key; mm[i].n = a.c.unit.ncyc; mm[i].pc = st.pc24;
      for (unsigned c = 0; c < mm[i].n; c++) mm[i].addr[c] = a.c.unit.cyc[c].addr;
      bm[i] = (QmBlockMember){ mm[i].key, st.pc24, 0 };
    }
    rig_free(&a); }
  { Rig a; rig_init(&a, m, pc24, prog, plen, emu, fast, 1);   /* the compiled tier one by one is the reference extent: it reads the table's cycle kinds, as the block does */
    for (unsigned i = 0; i < nmem; i++) { core_bridge_publish_insn(&a.br, mm[i].key, 0, mm[i].addr, mm[i].n); mend[i] = core_bridge_clock(&a.br) - c0; }
    blen_one = mend[nmem - 1];
    rig_free(&a); }
  /* Where the table and the interpreter's recorded cycles differ (mesence E-mode read-modify-write: the table's dummy write, 8 clocks, the interpreter's internal cycle, 6)
   * the interpreter is not a reference for the block; that is not this test's subject. */
  const int interp_ok = !(emu && !strcmp(model, "mesence"));
  const QmBlockDef def = { (pc24 >> 16) == 0x7e ? QM_BLK_RAM_IMAGE : QM_BLK_AOT_ROM, (pc24 >> 16) == 0x7e ? QM_BLKV_NO_WRITE_SEEN : QM_BLKV_NONE, 0, bm, (uint16_t)nmem };
  /* no event: the block's extent is its members' */
  { Rig g; rig_init(&g, m, pc24, prog, plen, emu, fast, 1); QmBlockUnit blk; QmEdge edges[2048];
    const uint64_t end = core_bridge_publish_block(&g.br, &blk, &def, edges, 2048);
    g_cases++;
    if (end - c0 != blen_one) { if (g_bad[0]++ < 4) fprintf(stderr, "FAIL length %s %06X fast=%d %s: block %llu one by one %llu\n", model, pc24, fast, emu ? "E" : "native", (unsigned long long)(end - c0), (unsigned long long)blen_one); }
    rig_free(&g); }
  /* halts: a refresh and an HDMA line due at every clock across the block and past it */
  for (unsigned kind = 0; kind < 2; kind++)
    for (uint64_t due = 0; due <= blen_one + 12; due++) {
      /* A halt due exactly at a member end is landed there by a block, and one by one only with fix/refresh-at-member-end (the unit-end rule of
       * core_scpu_publish); that is that branch's test (tests/core/refresh_member_end_test.c), so it is left out here. */
      int at_end = 0; for (unsigned i = 0; i < nmem; i++) at_end |= due == mend[i];
      if (at_end) continue;
      uint64_t end[3], start[3]; int pend[3];
      for (unsigned p = 0; p < 3; p++) {
        Rig g; rig_init(&g, m, pc24, prog, plen, emu, fast, 1);
        CoreHaltEvent h;
        if (kind == 0) core_halt_init(&h, QM_EVENT_HALT_REFRESH, &g.c.part, c0 + due, 0, HALT_ROLE_REFRESH, 0);
        else core_halt_init(&h, QM_EVENT_HALT_HDMA, &g.c.part, c0 + due, 0, HALT_ROLE_HDMA_LINE, 8);
        core_sched_schedule(&g.s, &h.h.ev);
        uint64_t e = 0;
        if (p == 0) for (unsigned i = 0; i < nmem; i++) e = core_scpu_step(&g.s, &g.s.member[0], &g.c);
        else if (p == 1) for (unsigned i = 0; i < nmem; i++) e = core_bridge_publish_insn(&g.br, mm[i].key, 0, mm[i].addr, mm[i].n);
        else { QmBlockUnit blk; QmEdge edges[2048]; e = core_bridge_publish_block(&g.br, &blk, &def, edges, 2048); }
        int pending = 0;
        for (unsigned k = 0; k < g.s.npend; k++) pending |= g.s.pend[k] == &h.h.ev;
        end[p] = e - c0; start[p] = h.h.ev.base.start - c0; pend[p] = pending;
        rig_free(&g);
      }
      g_cases++;
      char why[200];
      if (end[2] != end[1] || pend[2] != pend[1] || (!pend[1] && start[2] != start[1])) {
        snprintf(why, sizeof why, "block end %llu halt %llu%s, one by one (insn) end %llu halt %llu%s", (unsigned long long)end[2], (unsigned long long)start[2], pend[2] ? " (carried)" : "",
                 (unsigned long long)end[1], (unsigned long long)start[1], pend[1] ? " (carried)" : "");
        report(k_name[kind], model, pc24, fast, emu, due, why);
      } else if (interp_ok && (end[2] != end[0] || pend[2] != pend[0] || (!pend[0] && start[2] != start[0]))) {
        snprintf(why, sizeof why, "block end %llu halt %llu%s, interpreter end %llu halt %llu%s", (unsigned long long)end[2], (unsigned long long)start[2], pend[2] ? " (carried)" : "",
                 (unsigned long long)end[0], (unsigned long long)start[0], pend[0] ? " (carried)" : "");
        report(k_name[kind], model, pc24, fast, emu, due, why);
      }
    }
  /* an IRQ due at every clock (I clear): the block is cut at the member the interpreter takes it after, same clock, same decision after */
  for (uint64_t due = 0; interp_ok && due <= blen_one + 12; due++) {
    Rig a, b; rig_init(&a, m, pc24, prog, plen, emu, fast, 0); rig_init(&b, m, pc24, prog, plen, emu, fast, 0);
    CoreInterruptEvent ea, eb;
    core_scpu_irq_init(&ea, &a.c, QM_EVENT_IRQ, c0 + due, 1); core_sched_schedule(&a.s, &ea.irq.ev);
    core_scpu_irq_init(&eb, &b.c, QM_EVENT_IRQ, c0 + due, 1); core_sched_schedule(&b.s, &eb.irq.ev);
    Interp816 snap[MAXM + 1]; snap[0] = *b.c.cpu;
    for (unsigned i = 0; i < nmem; i++) { interp816_runOpcode(b.c.cpu); snap[i + 1] = *b.c.cpu; }
    QmBlockUnit blk; QmEdge edges[2048];
    g_cases++;
    if (!core_bridge_publish_block(&b.br, &blk, &def, edges, 2048)) { report("irq", model, pc24, fast, emu, due, "block refused"); rig_free(&a); rig_free(&b); continue; }
    const unsigned done = blk.def->member_count;
    {   /* mesence's idleIRQ variant reads PC in the cycle BEFORE the last (the table's cycle list: fetch, read PC+1, internal), and the one-by-one paths retarget the LAST cycle to that
         * read (core_scpu.c retarget_variant: the recorded internal address, a WRAM-speed read), which in fast ROM charges 8 where the table's read is 6. A block is composed from
         * the table, so it is right; the one-by-one path is a separate finding (reported, not part of this change), and a cut at such a member is left out here. */
      const uint32_t id = bm[done - 1].shape_id;
      if (!strcmp(model, "mesence") && fast && shape65_irq_idle_reads_pc(b.c.table, (uint8_t)(id & 0xff), (id >> 8) & 7)) { rig_free(&a); rig_free(&b); continue; }
    }
    const bool qi = b.c.cpu->irqWanted, qn = b.c.cpu->nmiWanted;
    *b.c.cpu = snap[done]; b.c.cpu->irqWanted = qi; b.c.cpu->nmiWanted = qn;
    for (unsigned i = 0; i < done; i++) core_scpu_step(&a.s, &a.s.member[0], &a.c);
    int bad = core_log_clock(&a.c.log) != core_log_clock(&b.c.log) || a.c.cpu->pc != b.c.cpu->pc;
    for (unsigned i = 0; !bad && i < 2; i++) {   /* the interrupt entry and the step after it */
      core_scpu_step(&a.s, &a.s.member[0], &a.c); core_scpu_step(&b.s, &b.s.member[0], &b.c);
      bad |= core_log_clock(&a.c.log) != core_log_clock(&b.c.log) || a.c.cpu->pc != b.c.cpu->pc;
    }
    if (bad) {
      char why[160];
      snprintf(why, sizeof why, "block cut after %u members; clock block %llu interpreter %llu, pc block %04x interpreter %04x (after the cut and up to 2 steps)", done,
               (unsigned long long)(core_log_clock(&b.c.log) - c0), (unsigned long long)(core_log_clock(&a.c.log) - c0), b.c.cpu->pc, a.c.cpu->pc);
      report("irq", model, pc24, fast, emu, due, why);
    }
    rig_free(&a); rig_free(&b);
  }
}

/* A block published after MEMSEL changed since the compiled code started it is refused: nothing published, the members go one by one. */
static void test_memsel_change_refused(void) {
  static const uint8_t prog[] = { 0xa9, 0x01, 0x8d, 0x0d, 0x42, 0xea };   /* LDA #$01; STA $420D; NOP */
  const ShapeModel *m = shape_model_find("bsnes");
  Rig r; rig_init(&r, m, 0x808000, prog, sizeof prog, 1, 0, 1);
  QmBlockMember bm[3] = { { S65_KEY(0xa9, 0, S65_CLS_INSN, 0), 0x808000, 0 }, { S65_KEY(0x8d, 0, S65_CLS_INSN, 0), 0x808002, 0 }, { S65_KEY(0xea, 0, S65_CLS_INSN, 0), 0x808005, 0 } };
  const QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, bm, 3 };
  QmBlockUnit blk; QmEdge edges[256];
  core_bridge_set_memsel(&r.br, 0);   /* the compiled code started the block at MEMSEL 0 ... */
  r.c.fast = 1;                       /* ... and the write to $420D set it */
  CHECK(core_bridge_publish_block(&r.br, &blk, &def, edges, 256) == 0 && r.c.log.count == 0);
  core_bridge_set_memsel(&r.br, 1);   /* started at 1, still 1: published, and the handed value was for that publication only */
  CHECK(core_bridge_publish_block(&r.br, &blk, &def, edges, 256) != 0);
  r.c.fast = 0;
  CHECK(core_bridge_publish_block(&r.br, &blk, &def, edges, 256) != 0);   /* nothing handed: the state's MEMSEL */
  rig_free(&r);
}

int main(void) {
  shape_models_register_builtins();
  /* E mode: LDA #$12; STA $0300; INC $0300; NOP; LDX $0300; TAX */
  static const uint8_t p_emu[] = { 0xa9, 0x12, 0x8d, 0x00, 0x03, 0xee, 0x00, 0x03, 0xea, 0xae, 0x00, 0x03, 0xaa };
  /* native M16 X16: LDA #$1234; STA $0300; PHA; PLA; XBA; INX; STZ $0302; NOP */
  static const uint8_t p_nat[] = { 0xa9, 0x34, 0x12, 0x8d, 0x00, 0x03, 0x48, 0x68, 0xeb, 0xe8, 0x9c, 0x02, 0x03, 0xea };
  static const char *const models[3] = { "bsnes", "fpga", "mesence" };
  static const struct { uint32_t pc; int fast; } where[] = {
    { 0x008000, 0 }, { 0x808000, 1 }, { 0xc08000, 1 }, { 0xc00100, 1 }, { 0x808000, 0 }, { 0x7e2000, 0 }, { 0x7e2000, 1 } };   /* slow, fast $80, fast $C0, fast $C0 low, control, WRAM */
  for (unsigned mi = 0; mi < 3; mi++) for (unsigned b = 0; b < sizeof where / sizeof *where; b++) {
    one_case(models[mi], where[b].pc, p_emu, sizeof p_emu, 6, 1, where[b].fast);
    one_case(models[mi], where[b].pc, p_nat, sizeof p_nat, 8, 0, where[b].fast);
  }
  test_memsel_change_refused();
  printf("block fast ROM: %u cases (halts, IRQ, extent), 3 models, slow/fast/WRAM\n", g_cases);
  for (unsigned p = 0; p < 3; p++) { CHECK(g_bad[p] == 0); if (g_bad[p]) fprintf(stderr, "block fast ROM: %u mismatches (%s)\n", g_bad[p], p ? k_name[p] : "refresh/length"); }
  if (g_fail) { fprintf(stderr, "block fast ROM: %d failures\n", g_fail); return 1; }
  printf("block fast ROM: ok\n"); return 0;
}

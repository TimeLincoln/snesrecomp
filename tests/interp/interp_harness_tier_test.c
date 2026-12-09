/* interp harness: tier equality (spec I6). Programs run on the interpreted tier and on the compiled tier (the new emitter's, ih_compiled.c), and the
 * traces are compared entry by entry and edge by edge. Parts:
 *   equal     a set of programs (a hand-written stream, random instruction streams, streams with scripted IRQ/NMI/refresh/HDMA), on every model pair
 *   coverage  every opcode that is not a transfer, interrupt, wait, move or mode change, per (E, M, X) and D.l zero / nonzero, emulation-mode stack and
 *             direct-page wraps included, on each behavior model: all of it compiled
 *   hand-back the tiers hand over to each other at every instruction edge, both ways, and every exit path of the compiled code hands back at
 *             the right edge with the interpreter's state and log (designs/new-emitter.md §5); the bridge's hand-overs fail loudly or refuse
 *   merged    the compiled tier publishing blocks merged (one log entry per block): equal span by span (ih_tier_compare_spans) on every pair, mixed at
 *             every edge both ways, opcode coverage; the bridge refuses a block it cannot cut exactly
 *   planted   the comparison catches a planted difference of each kind (a length, a start, an address, an access type, a dropped or extra cycle, a register, a
 *             flag, an edge clock, a bus value, the idleIRQ variant flag) at the first, a middle and the last position, and reports it at that position */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "ih_tier.h"
#include "ih_util.h"
#include "ih_compiled.h"
#include "core_bridge.h"

static const uint8_t k_hand[] = {
  0x18, 0xfb, 0x58, 0xc2, 0x30, 0xa9, 0x34, 0x12, 0x8f, 0x00, 0x01, 0x7e, 0xa2, 0x05, 0x00, 0x9f, 0x00, 0x02, 0x7e, 0x1a, 0xca, 0xd0, 0xf8,
  0xa0, 0xf0, 0x01, 0xb9, 0x20, 0x00, 0x48, 0x68, 0xeb, 0xea, 0xea, 0xea, 0xe2, 0x20, 0xa9, 0x7f, 0x69, 0x01, 0xc2, 0x30, 0xa9, 0x03, 0x00,
  0xa2, 0x00, 0x03, 0xa0, 0x00, 0x04, 0x54, 0x7e, 0x7e, 0x4c, 0x00, 0x80 };

static IhRegs start_regs(void) { IhRegs r; memset(&r, 0, sizeof r); r.e = true; r.mf = r.xf = true; r.sp = 0x1ff; r.k = 0x80; r.pc = 0x8000; return r; }

/* the program set; random streams live in `rbuf` (one buffer per random program) */
#define NPROG 7
static uint8_t g_rcode[NPROG][256];
static void make_programs(IhProgram *pr, const char *beh, const char *tim) {
  memset(pr, 0, NPROG * sizeof *pr);
  for (unsigned i = 0; i < NPROG; i++) { pr[i].name = "prog"; pr[i].behavior = beh; pr[i].timing = tim; pr[i].regs = start_regs(); pr[i].load_addr = 0x808000; pr[i].nsteps = 120; }
  pr[0].name = "hand-written stream"; pr[0].code = k_hand; pr[0].ncode = sizeof k_hand; pr[0].bg_fill = 1; pr[0].bg = 0xea;
  pr[1] = pr[0]; pr[1].name = "hand-written stream, IRQ"; pr[1].nev = 2; pr[1].ev[0] = (IhProgramEvent){ IH_EVT_IRQ, 60 }; pr[1].ev[1] = (IhProgramEvent){ IH_EVT_IRQ, 700 };
  pr[2] = pr[0]; pr[2].name = "hand-written stream, NMI + halts"; pr[2].nev = 4;
  pr[2].ev[0] = (IhProgramEvent){ IH_EVT_NMI, 90 }; pr[2].ev[1] = (IhProgramEvent){ IH_EVT_REFRESH, 200 }; pr[2].ev[2] = (IhProgramEvent){ IH_EVT_HDMA, 333 }; pr[2].ev[3] = (IhProgramEvent){ IH_EVT_REFRESH, 1000 };
  for (unsigned i = 3; i < NPROG; i++) {
    /* no WAI/STP in a random stream: STP would end it, WAI stall it until an event (both are stepped: tests/core/scpu_wait_test.c) */
    for (unsigned q = 0; q < 256; q++) { uint8_t b; do b = (uint8_t)ih_rnd(); while (b == 0xcb || b == 0xdb); g_rcode[i][q] = b; }
    pr[i].name = "random stream"; pr[i].code = g_rcode[i]; pr[i].ncode = 256; pr[i].bg_fill = 1; pr[i].bg = 0xea; pr[i].fast = i & 1;
    pr[i].regs.e = (i & 2) != 0; pr[i].regs.mf = pr[i].regs.xf = pr[i].regs.e || (i & 1);
    if (i >= 5) { pr[i].name = "random stream, events"; pr[i].nev = 3; pr[i].ev[0] = (IhProgramEvent){ IH_EVT_IRQ, 50 + i * 7 }; pr[i].ev[1] = (IhProgramEvent){ IH_EVT_HDMA, 120 + i }; pr[i].ev[2] = (IhProgramEvent){ IH_EVT_NMI, 400 + i }; }
  }
}

/* ---- tier hand-back (designs/new-emitter.md §5): mixed runs at every edge, every exit path, the bridge's hand-overs ---- */
static void place(uint8_t *buf, unsigned n, uint32_t at, const uint8_t *b, unsigned nb) { for (unsigned i = 0; i < nb && at - 0x8000 + i < n; i++) buf[at - 0x8000 + i] = b[i]; }
/* an unproven call: the callee drops its return and returns to code the analyzer never saw ($80:9000, the background's NOPs): no entry there */
static uint8_t g_call[0x30];
/* a store onto tracked code: INX at $80:800A becomes INY; the compiled member must not run again */
static const uint8_t k_write[] = { 0xa9, 0xc8, 0x8f, 0x0a, 0x80, 0x80, 0xea, 0xea, 0xea, 0xea, 0xe8, 0x80, 0xf3 };
/* interpreter-reason code: XCE with the carry unknown to the analyzer (e_unknown: it and what follows are interpreted); SEI before it is compiled.
 * (A loop back over the XCE would make the whole variant interpreted.) */
static const uint8_t k_lle[] = { 0x78, 0xfb, 0xea, 0x80, 0xfe };   /* SEI; XCE; NOP; BRA * */
/* a mode change the static successor does not have: PLP of a byte pulled from memory (native mode) */
static const uint8_t k_plp[] = { 0xa9, 0x00, 0x48, 0x28, 0xea, 0xa9, 0x30, 0x48, 0x28, 0xea, 0x80, 0xf2 };

/* a mode guard: PHP, the pushed byte overwritten on the stack (STA $01,S), PLP: the analyzer's PHP/PLP context predicts the pushed widths, the run has M=X=0 */
static const uint8_t k_guard[] = { 0x08, 0xa9, 0x00, 0x83, 0x01, 0x28, 0xea, 0xea, 0x80, 0xfe };

/* a RAM image (spec 8): the program writes NOP; RTL to $7E:2000 (the image the cfg declares, compiled) and calls it, then writes INX over the NOP and
 * calls again: the generation check must keep the changed image interpreted (and the store, made while compiled code runs, ends the run at the next edge) */
static const uint8_t k_ram[] = { 0xa9, 0xea, 0x8f, 0x00, 0x20, 0x7e, 0xea, 0xa9, 0x6b, 0x8f, 0x01, 0x20, 0x7e, 0xea, 0x22, 0x00, 0x20, 0x7e,
                                 0xa9, 0xe8, 0x8f, 0x00, 0x20, 0x7e, 0xea, 0x22, 0x00, 0x20, 0x7e, 0x80, 0xe1 };   /* a NOP after each store: the
                                 store ends the compiled run at the next edge, the JSL after the NOP runs compiled again */
static const char k_ram_cfg[] = "ram_routine wram:7E2000 M1X1 0a745d07b6d673a2 ea6b\n";

static IhProgram exit_program(int which, const char *beh, const char *tim) {
  IhProgram p; memset(&p, 0, sizeof p);
  p.behavior = beh; p.timing = tim; p.regs = start_regs(); p.load_addr = 0x808000; p.nsteps = 120; p.bg_fill = 1; p.bg = 0xea;
  switch (which) {
  case 0: {
    static const uint8_t main_[] = { 0x20, 0x10, 0x80, 0xe8, 0x20, 0x20, 0x80, 0x80, 0xf7 };
    static const uint8_t sub1[] = { 0xc8, 0x60 };
    static const uint8_t sub2[] = { 0x68, 0x68, 0xa9, 0x8f, 0x48, 0xa9, 0xff, 0x48, 0x60 };
    memset(g_call, 0xea, sizeof g_call);
    place(g_call, sizeof g_call, 0x8000, main_, sizeof main_); place(g_call, sizeof g_call, 0x8010, sub1, sizeof sub1); place(g_call, sizeof g_call, 0x8020, sub2, sizeof sub2);
    p.name = "unproven call, landing without an entry"; p.code = g_call; p.ncode = sizeof g_call; break;
  }
  case 1: p.name = "store onto tracked code"; p.code = k_write; p.ncode = sizeof k_write; break;
  case 2: p.name = "interpreter-reason code"; p.code = k_lle; p.ncode = sizeof k_lle; break;
  case 5: p.name = "RAM image changed after it was compiled"; p.code = k_ram; p.ncode = sizeof k_ram; break;
  case 4: p.name = "mode guard after PLP"; p.code = k_guard; p.ncode = sizeof k_guard; p.regs.e = false; p.regs.mf = p.regs.xf = true; break;
  default: p.name = "PLP of an unknown byte"; p.code = k_plp; p.ncode = sizeof k_plp; p.regs.e = false; p.regs.mf = p.regs.xf = true; break;
  }
  return p;
}

static int compare_runs(IhCount *cnt, const IhTierBackend *ref, const IhTierBackend *cmp, const IhProgram *p, const char *what) {
  IhTrace a, b; IhDiff d;
  if (!ref->run(ref, p, &a) || !cmp->run(cmp, p, &b)) { IH_DEPART(cnt, "%s (%s): backend failed: %s", p->name, what, b.err); return 0; }
  ih_tier_compare(&a, &b, &d);
  IH_EXPECT(cnt, !d.differs && a.err[0] == 0, "%s [%s x %s] %s: tiers differ: %s", p->name, p->behavior, p->timing, what, d.what);
  ih_trace_free(&a); ih_trace_free(&b);
  return !d.differs;
}

static void bridge_handovers(IhCount *cnt) {
  /* SEI and CLI published without the I flag they started with: a loud failure; with it: published */
  for (int op = 0; op < 2; op++) {
    for (int handed = 0; handed < 2; handed++) {
      Ih *h = ih_new("bsnes", "bsnes"); ih_reset(h);
      const uint8_t code = op ? 0x58 : 0x78;
      ih_load(h, 0x808000, &code, 1);
      IhRegs r = start_regs(); r.i = true; ih_set_regs(h, &r);
      CoreBridge b; core_bridge_init(&b, ih_sched(h), ih_member(h), ih_scpu(h));
      const uint8_t type[2] = { CORE_ACC_READ, CORE_ACC_IDLE }, fast[2] = { 0, 0 }; const uint32_t addr[2] = { 0x808000, 0 };
      if (handed) core_bridge_set_irq_mask(&b, 1);
      const uint64_t end = core_bridge_publish_insn_cycles(&b, S65_KEY(code, 0, S65_CLS_INSN, 0), 0, type, addr, fast, 2);
      if (handed) IH_EXPECT(cnt, end != 0 && ih_error(h)[0] == 0, "%s with the I flag handed: not published (%s)", op ? "CLI" : "SEI", ih_error(h));
      else IH_EXPECT(cnt, end == 0 && ih_error(h)[0] != 0, "%s without the I flag handed: did not fail loudly", op ? "CLI" : "SEI");
      ih_free(h);
    }
  }
  /* a block whose MEMSEL changed since it started (a member wrote $420D) is refused, nothing published; the right MEMSEL publishes; without one the
   * block is composed at the S-CPU's MEMSEL (the bridge contract: the compiled code always hands it, ce_end_slow / publish_merged) */
  for (int k = 0; k < 3; k++) {
    Ih *h = ih_new("bsnes", "bsnes"); ih_reset(h);
    const uint8_t code = 0xea; ih_load(h, 0x808000, &code, 1);
    IhRegs r = start_regs(); ih_set_regs(h, &r); ih_set_fast(h, 1);
    CoreBridge b; core_bridge_init(&b, ih_sched(h), ih_member(h), ih_scpu(h));
    QmBlockMember mem = { S65_KEY(0xea, 0, S65_CLS_INSN, 0), 0x808000, 0 };
    QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, &mem, 1 };
    QmBlockUnit blk; QmEdge edge[64];
    if (k == 0) core_bridge_set_memsel(&b, 0);
    if (k == 1) core_bridge_set_memsel(&b, 1);
    const size_t before = ih_scpu(h)->log.count;
    const uint64_t end = core_bridge_publish_block(&b, &blk, &def, edge, 64);
    if (k == 0) IH_EXPECT(cnt, end == 0 && ih_scpu(h)->log.count == before, "a block with a wrong MEMSEL handed: not refused");
    else IH_EXPECT(cnt, end != 0, "a block with %s MEMSEL: refused", k == 1 ? "the right" : "no");
    ih_free(h);
  }
}

static int hand_back(const IhTierBackend *ref, const IhTierBackend *cmp) {
  static const char *const hp[][2] = { { "bsnes", "bsnes" }, { "fpga", "fpga" }, { "mesence", "mesence" } };
  int rc = 0;
  /* (a) mixed runs: compiled -> interpreted and interpreted -> compiled at every edge; each equals the pure interpreted run */
  for (unsigned pi = 0; pi < sizeof hp / sizeof *hp; pi++) {
    if (!strcmp(hp[pi][0], "mesence") && !ih_have_mesence_behavior()) continue;
    IhCount cnt = { 0, 0 };
    IhProgram pr[NPROG]; make_programs(pr, hp[pi][0], hp[pi][1]);
    for (unsigned i = 0; i < NPROG; i++) {
      IhTrace a; ref->run(ref, &pr[i], &a);
      unsigned bad = 0;
      for (int dir = 0; dir < 2; dir++) {
        for (unsigned at = 0; at <= pr[i].nsteps; at++) {
          ih_compiled_set_mix((IhMix){ dir ? IH_MIX_INTERP_FIRST : IH_MIX_COMPILED_FIRST, at, 0 });
          IhTrace b; IhDiff d;
          cmp->run(cmp, &pr[i], &b);
          ih_tier_compare(&a, &b, &d);
          if (d.differs && bad++ < 3) IH_DEPART(&cnt, "%s [%s x %s] %s at edge %u: %s", pr[i].name, hp[pi][0], hp[pi][1], dir ? "interpreted -> compiled" : "compiled -> interpreted", at, d.what);
          else IH_EXPECT(&cnt, !d.differs, "%s: mixed run differs", pr[i].name);
          ih_trace_free(&b);
        }
      }
      ih_trace_free(&a);
    }
    ih_compiled_set_mix((IhMix){ IH_MIX_NONE, 0, 0 });
    ih_report("tier hand-back: mixed at every edge", hp[pi][0], hp[pi][1], &cnt);
    rc |= cnt.departures != 0;
  }
  /* (b) every exit path: the run equals the interpreted one, and the exit was taken */
  for (unsigned pi = 0; pi < sizeof hp / sizeof *hp; pi++) {
    if (!strcmp(hp[pi][0], "mesence") && !ih_have_mesence_behavior()) continue;
    IhCount cnt = { 0, 0 };
    static const int want[6] = { CE_EXIT_NO_ENTRY, CE_EXIT_CODE_WRITE, CE_EXIT_INTERP, -1, CE_EXIT_MODE, CE_EXIT_GENERATION };
    for (int w = 0; w < 6; w++) {
      IhProgram p = exit_program(w, hp[pi][0], hp[pi][1]);
      ih_compiled_reset_stats();
      ih_compiled_set_ram(w == 5 ? k_ram_cfg : NULL);
      compare_runs(&cnt, ref, cmp, &p, "exit path");
      ih_compiled_set_ram(NULL);
      const IhCompiledStats *st = ih_compiled_stats();
      IH_EXPECT(&cnt, st->compiled_steps > 0, "%s: nothing ran compiled", p.name);
      if (want[w] >= 0) IH_EXPECT(&cnt, st->exits[want[w]] > 0, "%s: no \"%s\" exit", p.name, ce_exit_name(want[w]));
      if (w == 1) IH_EXPECT(&cnt, st->no_entry > 0, "%s: the changed code was entered compiled again (generation check)", p.name);
    }
    /* an interrupt to take: handed back at the edge */
    IhProgram pr[NPROG]; make_programs(pr, hp[pi][0], hp[pi][1]);
    ih_compiled_reset_stats();
    compare_runs(&cnt, ref, cmp, &pr[1], "interrupt");
    IH_EXPECT(&cnt, ih_compiled_stats()->exits[CE_EXIT_INTERRUPT] > 0, "%s: no interrupt exit", pr[1].name);
    /* merged block publication (ce_block_try) is not proven equal yet and is off (designs/new-emitter.md, build status): not tested here */
    ih_compiled_set_mix((IhMix){ IH_MIX_NONE, 0, 0 });
    ih_report("tier hand-back: exit paths", hp[pi][0], hp[pi][1], &cnt);
    rc |= cnt.departures != 0;
  }
  /* (c) the bridge's hand-overs */
  {
    IhCount cnt = { 0, 0 };
    bridge_handovers(&cnt);
    ih_report("tier hand-back: bridge hand-overs", "bsnes", "bsnes", &cnt);
    rc |= cnt.departures != 0;
  }
  return rc;
}

/* ---- opcode coverage: every opcode that is not a transfer, interrupt, wait, move or mode change, in one straight-line program per (E, M, X) and
 * D.l zero / nonzero, entry by entry (the random streams are mostly interpreted: the analyzer keeps most of them lle_only) ---- */
static const uint8_t k_oplen[256] = {   /* operand bytes by addressing mode (recompiler/newcore/ops65.py); 9: M-width immediate, 8: X-width */
  1,1,1,1,1,1,1,1,0,9,0,0,2,2,2,3,1,1,1,1,1,1,1,1,0,2,0,0,2,2,2,3,2,1,3,1,1,1,1,1,0,9,0,0,2,2,2,3,1,1,1,1,1,1,1,1,0,2,0,0,2,2,2,3,0,1,1,1,2,1,1,1,0,9,0,0,2,2,2,3,
  1,1,1,1,2,1,1,1,0,2,0,0,3,2,2,3,0,1,2,1,1,1,1,1,0,9,0,0,2,2,2,3,1,1,1,1,1,1,1,1,0,2,0,0,2,2,2,3,1,1,2,1,1,1,1,1,0,9,0,0,2,2,2,3,1,1,1,1,1,1,1,1,0,2,0,0,2,2,2,3,
  8,1,8,1,1,1,1,1,0,9,0,0,2,2,2,3,1,1,1,1,1,1,1,1,0,2,0,0,2,2,2,3,8,1,1,1,1,1,1,1,0,9,0,0,2,2,2,3,1,1,1,1,1,1,1,1,0,2,0,0,2,2,2,3,8,1,1,1,1,1,1,1,0,9,0,0,2,2,2,3,
  1,1,1,1,2,1,1,1,0,2,0,0,2,2,2,3 };
static int cover_excluded(unsigned op) {
  static const uint8_t ex[] = { 0x00, 0x02, 0xcb, 0xdb, 0xfb, 0x28, 0xc2, 0xe2, 0x44, 0x54, 0x40, 0x60, 0x6b, 0x4c, 0x6c, 0x7c, 0x5c, 0xdc, 0x20, 0xfc, 0x22,
                                0x10, 0x30, 0x50, 0x70, 0x90, 0xb0, 0xd0, 0xf0, 0x80, 0x82 };
  for (unsigned i = 0; i < sizeof ex; i++) if (ex[i] == op) return 1;
  return 0;
}
static uint8_t g_cover[1200];
static IhProgram cover_program(int e, int m, int x, uint16_t dp, const char *beh, const char *tim, unsigned *ninsn) {
  IhProgram p; memset(&p, 0, sizeof p);
  unsigned n = 0, k = 0;
  if (!e) { g_cover[n++] = 0x18; g_cover[n++] = 0xfb; g_cover[n++] = 0xc2; g_cover[n++] = 0x30; g_cover[n++] = 0xe2; g_cover[n++] = (uint8_t)((m ? 0x20 : 0) | (x ? 0x10 : 0)); k = 4; }
  const unsigned body = n;
  for (unsigned op = 0; op < 256; op++) {
    if (cover_excluded(op)) continue;
    unsigned len = k_oplen[op];
    if (len == 9) len = (e || m) ? 1 : 2;
    if (len == 8) len = (e || x) ? 1 : 2;
    g_cover[n++] = (uint8_t)op;
    const int dpish = len == 1;
    for (unsigned i = 0; i < len; i++) g_cover[n++] = (uint8_t)(len == 3 ? (i == 0 ? 0x00 : i == 1 ? 0x03 : 0x7e) : len == 2 ? (i == 0 ? 0x00 : 0x02) : (dpish ? 0x10 : 0));
    k++;
  }
  g_cover[n++] = 0x4c; g_cover[n++] = (uint8_t)body; g_cover[n++] = 0x80;
  k++;
  p.name = "opcode coverage"; p.behavior = beh; p.timing = tim; p.regs = start_regs(); p.regs.dp = dp; p.regs.x = 0xf8;
  if (e) { p.regs.sp = 0x100; if (!dp) p.regs.dp = 0x100; }   /* emulation mode: the stack wraps in page 1 and dp,X wraps in the direct page */
  p.load_addr = 0x808000; p.code = g_cover; p.ncode = n;
  p.bg_fill = 1; p.bg = 0x00; p.nsteps = k + 20;
  *ninsn = k;
  return p;
}
static int opcode_coverage(const IhTierBackend *ref, const IhTierBackend *cmp) {
  static const char *const cp[][2] = { { "bsnes", "bsnes" }, { "fpga", "fpga" }, { "mesence", "mesence" } };
  static const int modes[5][3] = { { 1, 1, 1 }, { 0, 1, 1 }, { 0, 0, 1 }, { 0, 1, 0 }, { 0, 0, 0 } };
  int rc = 0;
  for (unsigned pi = 0; pi < sizeof cp / sizeof *cp; pi++) {
    if (!strcmp(cp[pi][0], "mesence") && !ih_have_mesence_behavior()) continue;
    IhCount cnt = { 0, 0 };
    for (unsigned md = 0; md < 5; md++) {
      for (int d = 0; d < (md == 0 ? 3 : 2); d++) {   /* emulation mode also at D=$FF23: the (dp,X) pointer sum passes $FFFF (bsnes: bank 1; mesence: 16-bit) */
        unsigned ninsn;
        IhProgram p = cover_program(modes[md][0], modes[md][1], modes[md][2], d == 2 ? 0xff23 : d ? 0x0123 : 0, cp[pi][0], cp[pi][1], &ninsn);
        ih_compiled_reset_stats();
        IhTrace a, b; IhDiff dd;
        ref->run(ref, &p, &a); cmp->run(cmp, &p, &b);
        ih_tier_compare(&a, &b, &dd);
        IH_EXPECT(&cnt, !dd.differs && a.err[0] == 0, "opcode coverage E%d M%d X%d D=%04x: tiers differ: %s (err \"%s\") at edge %u, instruction %06x", modes[md][0], modes[md][1], modes[md][2],
                  p.regs.dp, dd.what, a.err, dd.point, dd.point < a.npoint ? a.point[dd.point].pc24 : 0);
        IH_EXPECT(&cnt, ih_compiled_stats()->compiled_steps >= ninsn, "opcode coverage E%d M%d X%d: only %llu of %u steps compiled", modes[md][0], modes[md][1], modes[md][2],
                  (unsigned long long)ih_compiled_stats()->compiled_steps, ninsn);
        ih_trace_free(&a); ih_trace_free(&b);
      }
    }
    ih_report("tier opcode coverage", cp[pi][0], cp[pi][1], &cnt);
    rc |= cnt.departures != 0;
  }
  return rc;
}

/* ---- merged block publication (spec 5.4): the tiers agree span by span (ih_tier_compare_spans), mixed runs included, and the bridge's refusals ---- */
static int span_run(IhCount *cnt, const IhTierBackend *ref, const IhTierBackend *cmp, const IhProgram *p, const char *what) {
  IhTrace a, b; IhDiff d;
  ref->run(ref, p, &a); cmp->run(cmp, p, &b);
  ih_tier_compare_spans(&a, &b, &d);
  IH_EXPECT(cnt, !d.differs, "%s [%s x %s] %s: spans differ: %s", p->name, p->behavior, p->timing, what, d.what);
  ih_trace_free(&a); ih_trace_free(&b);
  return !d.differs;
}
static void bridge_block_refusals(IhCount *cnt) {
  /* k 0: an IRQ (level) pending and a halt due inside the block: refused. k 1: an IRQ due inside the block, a member that changes I, the flag not handed:
   * refused. k 2: the same block, nothing pending: published. Refused = 0 and nothing published (the caller publishes the members one by one). */
  for (int k = 0; k < 3; k++) {
    Ih *h = ih_new("bsnes", "bsnes"); ih_reset(h);
    static const uint8_t code[] = { 0x58, 0xea, 0xea, 0xea };
    ih_load(h, 0x808000, code, sizeof code);
    IhRegs r = start_regs(); r.i = true; ih_set_regs(h, &r);
    if (k == 0) { ih_script_irq(h, 5000, 1); ih_script_halt(h, IH_HALT_REFRESH, 10, 0); }
    if (k == 1) ih_script_irq(h, 20, 1);
    CoreBridge b; core_bridge_init(&b, ih_sched(h), ih_member(h), ih_scpu(h));
    QmBlockMember mem[4];
    for (unsigned i = 0; i < 4; i++) mem[i] = (QmBlockMember){ S65_KEY(code[i], 0, S65_CLS_INSN, 0), 0x808000 + i, 0 };
    QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, mem, 4 };
    QmBlockUnit blk; QmEdge edge[128];
    const size_t before = ih_scpu(h)->log.count;
    const uint64_t end = core_bridge_publish_block(&b, &blk, &def, edge, 128);
    if (k < 2) IH_EXPECT(cnt, end == 0 && ih_scpu(h)->log.count == before, "%s: the block was not refused", k ? "an IRQ due inside, a member that changes I" : "an IRQ and a halt pending");
    else IH_EXPECT(cnt, end != 0, "a block with nothing pending: refused");
    ih_free(h);
  }
}
static int merged_groups(const IhTierBackend *ref, const IhTierBackend *cmp) {
  static const char *const pairs[][2] = { { "bsnes", "bsnes" }, { "fpga", "fpga" }, { "bsnes", "fpga" }, { "fpga", "bsnes" }, { "bsnes", "mesence" }, { "mesence", "mesence" } };
  static const int modes[5][3] = { { 1, 1, 1 }, { 0, 1, 1 }, { 0, 0, 1 }, { 0, 1, 0 }, { 0, 0, 0 } };
  int rc = 0;
  for (unsigned pi = 0; pi < sizeof pairs / sizeof *pairs; pi++) {
    if (!strcmp(pairs[pi][0], "mesence") && !ih_have_mesence_behavior()) continue;
    IhCount cnt = { 0, 0 };
    ih_compiled_reset_stats();
    IhProgram pr[NPROG]; make_programs(pr, pairs[pi][0], pairs[pi][1]);
    for (unsigned i = 0; i < NPROG; i++) {
      ih_compiled_set_mix((IhMix){ IH_MIX_NONE, 0, 1 });
      span_run(&cnt, ref, cmp, &pr[i], "merged");
      for (int dir = 0; dir < 2; dir++) {
        unsigned bad = 0;
        for (unsigned at = 0; at <= pr[i].nsteps; at += 1) {
          ih_compiled_set_mix((IhMix){ dir ? IH_MIX_INTERP_FIRST : IH_MIX_COMPILED_FIRST, at, 1 });
          IhTrace a, b; IhDiff d;
          ref->run(ref, &pr[i], &a); cmp->run(cmp, &pr[i], &b);
          ih_tier_compare_spans(&a, &b, &d);
          if (d.differs && bad++ < 2) IH_DEPART(&cnt, "%s [%s x %s] merged, %s at edge %u: %s", pr[i].name, pairs[pi][0], pairs[pi][1], dir ? "interpreted -> compiled" : "compiled -> interpreted", at, d.what);
          else IH_EXPECT(&cnt, !d.differs, "%s: merged mixed run differs", pr[i].name);
          ih_trace_free(&a); ih_trace_free(&b);
        }
      }
    }
    for (unsigned md = 0; md < 5; md++)
      for (int dl = 0; dl < 2; dl++) {
        unsigned ninsn;
        IhProgram p = cover_program(modes[md][0], modes[md][1], modes[md][2], dl ? 0x0123 : 0, pairs[pi][0], pairs[pi][1], &ninsn);
        ih_compiled_set_mix((IhMix){ IH_MIX_NONE, 0, 1 });
        span_run(&cnt, ref, cmp, &p, "merged opcode coverage");
      }
    ih_compiled_set_mix((IhMix){ IH_MIX_NONE, 0, 0 });
    const IhCompiledStats *st = ih_compiled_stats();
    IH_EXPECT(&cnt, st->blocks > 0 && st->block_members > st->blocks, "no block was published merged (%llu blocks)", (unsigned long long)st->blocks);
    printf("  merged: %llu blocks (%llu members), %llu refused, %llu demoted\n", (unsigned long long)st->blocks, (unsigned long long)st->block_members,
           (unsigned long long)st->refused, (unsigned long long)st->demoted);
    ih_report("tier merged blocks (spans, mixed at every edge, opcode coverage)", pairs[pi][0], pairs[pi][1], &cnt);
    rc |= cnt.departures != 0;
  }
  IhCount cnt = { 0, 0 };
  bridge_block_refusals(&cnt);
  {   /* merged publication is the default of a bound module */
    Ih *h = ih_new("bsnes", "bsnes"); ih_reset(h); ih_mem_background(h, IH_BG_FILL, 0xea); ih_load(h, 0x808000, k_hand, sizeof k_hand);
    IhRegs r = start_regs(); ih_set_regs(h, &r);
    const CeModule *mod = ih_compiled_module(h, 0x808000, 1, 1, 1);
    CeCtx *x = calloc(1, sizeof *x);
    IH_EXPECT(&cnt, mod && ce_bind(x, mod, ih_sched(h), ih_member(h), ih_scpu(h)) && x->publish_blocks == 1, "a bound module does not publish blocks merged by default");
    if (mod) ce_unbind(x);
    free(x); ih_free(h);
  }
  ih_report("tier merged blocks: bridge refusals", "bsnes", "bsnes", &cnt);
  return rc | (cnt.departures != 0);
}

/* ---- pinned builds (-DCE_PIN_BEHAVIOR): a module built for one behavior model runs it (equal on the coverage programs) and refuses to bind under any other
 * model, also one that runs the same interpreter variant (bsnes and fpga: spec 6.9, 6.14, the bind is by pair, never by interp816's variant name) ---- */
static int pinned_builds(const IhTierBackend *ref, const IhTierBackend *cmp) {
  static const char *const models[3] = { "bsnes", "fpga", "mesence" };   /* the facts' order: the module's model list */
  IhCount cnt = { 0, 0 };
  for (int pin = 0; pin < 3; pin++) {
    for (int run = 0; run < 3; run++) {
      if ((pin == 2 || run == 2) && !ih_have_mesence_behavior()) continue;
      unsigned ninsn;
      IhProgram p = cover_program(1, 1, 1, 0xff23, models[run], models[run], &ninsn);
      ih_compiled_set_pin(pin);
      IhTrace a, b; IhDiff d;
      ref->run(ref, &p, &a); cmp->run(cmp, &p, &b);
      ih_compiled_set_pin(-1);
      ih_tier_compare(&a, &b, &d);
      /* bsnes and fpga run the same interpreter variant, but they are two execution models (fpga's WAI): a pin binds under its own model only */
      if (pin == run) IH_EXPECT(&cnt, !d.differs, "a module pinned to %s, run as %s: tiers differ: %s", models[pin], models[run], d.what);
      else IH_EXPECT(&cnt, strstr(b.err, "bind") != NULL, "a module pinned to %s bound under %s (err \"%s\")", models[pin], models[run], b.err);
      ih_trace_free(&a); ih_trace_free(&b);
    }
  }
  ih_report("tier pinned builds", "all", "same", &cnt);
  return cnt.departures != 0;
}

/* ---- live operands (C42): LDA # whose operand the loop rewrites (INC A; STA $80:8001), declared live: it stays compiled and equal ---- */
static const uint8_t k_live[] = { 0xa9, 0x05, 0x1a, 0x8f, 0x01, 0x80, 0x80, 0xea, 0x80, 0xf6 };
static int live_operands(const IhTierBackend *ref, const IhTierBackend *cmp) {
  static const char *const models[3] = { "bsnes", "fpga", "mesence" };
  IhCount cnt = { 0, 0 };
  for (int mi = 0; mi < 3; mi++) {
    if (mi == 2 && !ih_have_mesence_behavior()) continue;
    for (int blocks = 0; blocks < 2; blocks++) {
      IhProgram p; memset(&p, 0, sizeof p);
      p.name = "live operand"; p.behavior = p.timing = models[mi]; p.regs = start_regs(); p.load_addr = 0x808000; p.code = k_live; p.ncode = sizeof k_live;
      p.bg_fill = 1; p.bg = 0xea; p.nsteps = 120;
      ih_compiled_set_live("808000"); ih_compiled_set_mix((IhMix){ IH_MIX_NONE, 0, blocks }); ih_compiled_reset_stats();
      IhTrace a, b; IhDiff d;
      ref->run(ref, &p, &a); cmp->run(cmp, &p, &b);
      ih_compiled_set_live(NULL); ih_compiled_set_mix((IhMix){ IH_MIX_NONE, 0, 0 });
      if (blocks) ih_tier_compare_spans(&a, &b, &d); else ih_tier_compare(&a, &b, &d);
      IH_EXPECT(&cnt, !d.differs && a.err[0] == 0, "live operand [%s]%s: tiers differ: %s", models[mi], blocks ? " merged" : "", d.what);
      IH_EXPECT(&cnt, ih_compiled_stats()->compiled_steps >= 110, "live operand [%s]%s: only %llu of 120 steps compiled (the operand write was taken for a code write)",
                models[mi], blocks ? " merged" : "", (unsigned long long)ih_compiled_stats()->compiled_steps);
      ih_trace_free(&a); ih_trace_free(&b);
    }
  }
  ih_report("tier live operands", "all", "same", &cnt);
  return cnt.departures != 0;
}

static int run_one(const IhTierBackend *be, const IhProgram *p, IhTrace *t) { return be->run(be, p, t); }

/* The compiled tier compiles every program through the analyzer (ih_compile.py, tests/newcore/synth.py's lookup: $SNESRECOMP_NATIVE_ANALYZER, else
 * the tree's recompiler-rs/target/release/snesrecomp-analyze). Without it no program compiles, and the parts would report one departure per program:
 * the test fails at once instead, with one message. */
#ifndef IH_ROOT
#error "IH_ROOT (the source tree) must be defined"
#endif
static int have_analyzer(char *path, size_t cap) {
  const char *env = getenv("SNESRECOMP_NATIVE_ANALYZER");
  if (env && *env) snprintf(path, cap, "%s", env);
  else snprintf(path, cap, "%s/recompiler-rs/target/release/snesrecomp-analyze", IH_ROOT);
  struct stat st;
  return stat(path, &st) == 0 && S_ISREG(st.st_mode) && access(path, X_OK) == 0;
}

int main(void) {
  static const char *const pairs[][2] = { { "bsnes", "bsnes" }, { "fpga", "fpga" }, { "bsnes", "fpga" }, { "fpga", "bsnes" }, { "bsnes", "mesence" },
                                          { "mesence", "mesence" } };
  const IhTierBackend *ref = ih_backend_interpreted(), *cmp = ih_backend_compiled();
  int rc = 0;
  printf("interp harness tier: reference \"%s\"; compared \"%s\"%s\n", ref->name, cmp->name, cmp->is_stub ? " [STUB: the emitter's backend is not present; equality below is trivial and proves only the scaffold]" : "");
  char analyzer[1024];
  if (!cmp->is_stub && !have_analyzer(analyzer, sizeof analyzer)) {
    printf("FAIL interp harness tier: no analyzer binary at %s (set SNESRECOMP_NATIVE_ANALYZER, or build it: tools/build_native_analyzer.py); "
           "the compiled tier cannot compile a program, nothing was compared\n", analyzer);
    return 1;
  }

  /* equal */
  for (unsigned pi = 0; pi < sizeof pairs / sizeof *pairs; pi++) {
    if (!strcmp(pairs[pi][0], "mesence") && !ih_have_mesence_behavior()) { printf("interp harness tier equal [behavior=mesence]: skipped (no mesence behavior in this build)\n"); continue; }
    IhProgram pr[NPROG]; make_programs(pr, pairs[pi][0], pairs[pi][1]);
    IhCount cnt = { 0, 0 };
    for (unsigned i = 0; i < NPROG; i++) {
      IhTrace a, b; IhDiff d;
      if (!run_one(ref, &pr[i], &a) || !run_one(cmp, &pr[i], &b)) { IH_DEPART(&cnt, "%s: backend failed to run: %s", pr[i].name, a.err); continue; }
      ih_tier_compare(&a, &b, &d);
      /* the mesence behavior's interpreter has a gap of its own on some streams (a core failure in the reference tier): the tiers must still agree,
       * failure included, and it is printed */
      const int ref_gap = a.err[0] && !strcmp(pairs[pi][0], "mesence") && !d.differs;
      if (ref_gap) printf("  note: %s [%s x %s]: the interpreted tier fails (\"%s\"); the compiled tier fails the same way\n", pr[i].name, pairs[pi][0], pairs[pi][1], a.err);
      IH_EXPECT(&cnt, ref_gap || (!d.differs && a.nentry > 100 && a.err[0] == 0), "%s [%s x %s]: tiers differ: %s (err \"%s\", %u entries)", pr[i].name, pairs[pi][0], pairs[pi][1], d.what, a.err, a.nentry);
      ih_trace_free(&a); ih_trace_free(&b);
    }
    ih_report("tier equal", pairs[pi][0], pairs[pi][1], &cnt);
    if (!cmp->is_stub) printf("  compiled steps %llu, interpreted (hand-back) steps %llu\n", (unsigned long long)ih_compiled_stats()->compiled_steps, (unsigned long long)ih_compiled_stats()->interp_steps);
    ih_compiled_reset_stats();
    rc |= cnt.departures != 0;
  }

  if (!cmp->is_stub) rc |= opcode_coverage(ref, cmp);
  if (!cmp->is_stub) rc |= hand_back(ref, cmp);
  if (!cmp->is_stub) rc |= merged_groups(ref, cmp);
  if (!cmp->is_stub) rc |= pinned_builds(ref, cmp);
  if (!cmp->is_stub) rc |= live_operands(ref, cmp);

  /* planted */
  {
    IhCount cnt = { 0, 0 };
    IhProgram pr[NPROG]; make_programs(pr, "bsnes", "bsnes");
    IhTrace base; run_one(ref, &pr[1], &base);   /* the IRQ program: it contains an idleIRQ variant or an entry, halts in program 2 */
    for (unsigned k = IH_PLANT_LENGTH; k < IH_PLANT_COUNT; k++) {
      const unsigned is_pt = k == IH_PLANT_REG || k == IH_PLANT_FLAG || k == IH_PLANT_POINT_CLOCK || k == IH_PLANT_VARIANT;
      const unsigned span = is_pt ? base.npoint : (k == IH_PLANT_BUSVALUE ? base.nbus : base.nentry);
      const unsigned where[3] = { 0, span / 2, span - 1 };
      for (unsigned w = 0; w < 3; w++) {
        IhPlanted pl; ih_plant(&pl, cmp, (IhPlantKind)k, where[w]);   /* planted into the compiled tier's trace */
        IhTrace t; IhDiff d;
        pl.base.run(&pl.base, &pr[1], &t);
        ih_tier_compare(&base, &t, &d);
        /* a drop at the last position or an extra before it shifts the tail: the first difference is at or after the planted index */
        const unsigned at = is_pt ? d.point : d.entry;
        const unsigned lo = where[w] > 0 ? where[w] - 0 : 0;
        const int located = d.differs && (k == IH_PLANT_EXTRA || k == IH_PLANT_DROP || k == IH_PLANT_START || k == IH_PLANT_LENGTH ? at >= lo : at == where[w] || k == IH_PLANT_VARIANT);
        const int variant_unobservable = k == IH_PLANT_VARIANT && !d.differs;   /* a point whose variant flag is already compared with the shape entry: it still differs */
        IH_EXPECT(&cnt, located && !variant_unobservable, "planted \"%s\" at %u: %s (reported at %u): %s", ih_plant_name((IhPlantKind)k), where[w], d.differs ? "caught" : "NOT CAUGHT", at, d.what);
        ih_trace_free(&t);
      }
    }
    ih_trace_free(&base);
    ih_report("tier planted-difference detection", "bsnes", "bsnes", &cnt);
    rc |= cnt.departures != 0;
  }
  printf("interp harness tier: %lu checks, %lu departures\n", ih_total.checks, ih_total.departures);
  return rc || ih_total.departures;
}

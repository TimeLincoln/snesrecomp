/* interp harness: conformance of the S-CPU (core_scpu on interp816) against the bsnes v115 reference, per behavior x timing pair. The expected bus cycles and
 * registers are the GOLDEN TRACES recorded from the reference's own 65816 core (tests/interp/golden/bsnes-v115-insn.trace, refs/insn-trace in the CI tree): this test
 * carries no rule logic of its own.
 *
 *   golden    every case of the trace file: every opcode in every mode (E, native m/x = 11, 10, 01, 00) over states that exercise the conditions (D.l zero / nonzero,
 *             index page cross, E-mode stack and direct-page wraps, program counter and bank ends, pending interrupt at the last cycle), the edge grid, PEA #$C2AE;
 *             the published log (cycle kinds, addresses, lengths from the independent bus timing, contiguous starts), the bus accesses with their values, and every
 *             register and flag at the instruction edge
 *   entry     IRQ and NMI entry in every mode (golden n / q cases: 7 cycles in E, 8 native; P pushed with B clear in E), and RTI back
 *   sample    an IRQ or NMI due at every clock of the first three instructions: taken at the first instruction end whose last cycle starts at or after the
 *             due time (less the model's sample offset), never inside an instruction, with the I flag from before the instruction deciding an IRQ
 *             (SEI, CLI, PLP, REP, SEP); the instructions before it are the undisturbed ones
 *   idleirq   the 31 two-cycle implied opcodes: the last cycle is a read of PC iff the interrupt is taken at their end, in every mode and under both masks
 *   bcd       decimal ADC/SBC on valid BCD operands against arithmetic truth
 * Expected: 0 departures. The pair under test is given by argv ("behavior timing", default: all pairs below). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ih_fixture.h"
#include "ih_golden.h"
#include "ih_rules.h"
#include "ih_util.h"

static const char *k_mode_name[5] = { "E", "N11", "N10", "N01", "N00" };
static const uint8_t k_idle31[] = { 0x18, 0x38, 0x58, 0x78, 0xb8, 0xd8, 0xf8, 0xaa, 0xa8, 0x8a, 0x9b, 0x98, 0xbb, 0x5b, 0x1b, 0x7b, 0x3b, 0xba, 0x9a,
                                    0x1a, 0x3a, 0xe8, 0xc8, 0xca, 0x88, 0x0a, 0x4a, 0x2a, 0x6a, 0xea, 0xfb };
static int is_idle31(uint8_t op) { for (unsigned i = 0; i < sizeof k_idle31; i++) if (k_idle31[i] == op) return 1; return 0; }
static const uint8_t k_rmw8[] = { 0x04, 0x06, 0x0c, 0x0e, 0x14, 0x16, 0x1c, 0x1e, 0x26, 0x2e, 0x36, 0x3e, 0x46, 0x4e, 0x56, 0x5e, 0x66, 0x6e, 0x76, 0x7e,
                                  0xc6, 0xce, 0xd6, 0xde, 0xe6, 0xee, 0xf6, 0xfe };

/* WAI and STP: one step is the instruction's own cycles (checked in every group below against the oracle's fetch and two idles; mesence's fewer, fpga
 * behavior's WAI one more internal cycle: see golden_insn); the steps after it are wait cycles, not instructions, so the interrupt groups' rule (the
 * instruction after which an interrupt is taken, in an instruction stream) does not apply: a WAI/STP is never the opcode under test there nor one that
 * follows. The wait itself (the wake by IRQ/NMI at every clock over several wait cycles, refresh and HDMA in it, STP never waking) is
 * tests/core/scpu_wait_test.c, per model. */
static int is_wait(unsigned op) { return op == 0xcb || op == 0xdb; }

/* what the pair under test does differently from the bsnes oracle (the behavior axis, spec 6.2a) */
typedef struct Pair { const char *beh, *tim; int mesence_beh; } Pair;


static IhRegs random_state(unsigned mode, uint16_t pc16, uint8_t bank) {
  IhRegs r; memset(&r, 0, sizeof r);
  const bool e = mode == 0, m = mode <= 2, x = mode == 1 || mode == 3 || mode == 0;
  r.e = e; r.mf = m; r.xf = x;
  r.a = (uint16_t)ih_rnd();
  const unsigned xmax = (ih_rnd() % 3 == 0) ? 4 : (ih_rnd() % 2) ? 0x100 : 0x400;
  r.x = (uint16_t)(ih_rnd() % xmax); r.y = (uint16_t)(ih_rnd() % xmax);
  if (ih_rnd() % 8 == 0) { r.x = (uint16_t)ih_rnd(); r.y = (uint16_t)ih_rnd(); }
  if (x) { r.x &= 0xff; r.y &= 0xff; }
  uint16_t dp = (uint16_t)ih_rr(0x4000, 0x7eff);
  switch (ih_rnd() % 4) { case 0: dp = (uint16_t)(dp & 0xff00); break; case 1: dp = (uint16_t)((dp & 0xff00) | ih_rr(1, 255)); break;
                          case 2: dp = (uint16_t)(0xff00 | ih_rr(0, 255)); break; default: break; }
  r.dp = dp;
  r.sp = e ? (uint16_t)(0x100 | ((ih_rnd() % 4 == 0) ? ih_rr(0, 3) : (ih_rnd() % 4 == 0) ? ih_rr(0xfd, 0xff) : ih_rr(0x10, 0xef))) : (uint16_t)ih_rr(0x200, 0x1f00);
  if (!e && ih_rnd() % 6 == 0) r.sp = (uint16_t)ih_rr(0, 4);
  r.db = (uint8_t)ih_rr(0x10, 0x7e);
  r.k = bank; r.pc = pc16;
  r.n = ih_rnd() & 1; r.v = ih_rnd() & 1; r.z = ih_rnd() & 1; r.c = ih_rnd() & 1; r.d = ih_rnd() & 1; r.i = ih_rnd() & 1;
  return r;
}
static uint8_t random_bank(void) { switch (ih_rnd() % 4) { case 0: return 0x80; case 1: return 0x00; case 2: return 0x7e; default: return 0xc0; } }

/* Compare the entries [e0, e1) of the log with the oracle's events: kinds, addresses, lengths (independent bus timing), starts (contiguous from `t0`),
 * and the bus accesses with values from bus record [b0, ...). Returns the number of departures found (also reported through `cnt`). */
typedef struct Exp { IhEv ev[IH_MAXEV]; unsigned n; IhRegs after; int wait_insn; } Exp;
static void compare_events(IhCount *cnt, Ih *h, unsigned e0, unsigned e1, uint64_t t0, unsigned b0, const Exp *o, unsigned limit, int fast, const char *what, unsigned op, unsigned mode) {
  const IhEntry *en = ih_entries(h); const IhBus *bus = ih_bus(h);
  unsigned n = e1 - e0;
  if (limit && n > limit) n = limit;
  unsigned want = o->n; if (limit && want > limit) want = limit;
  if (n != want) { IH_DEPART(cnt, "%s op %02x %s: %u cycles published, bsnes %u", what, op, k_mode_name[mode], e1 - e0, o->n); return; }
  uint64_t t = t0; unsigned bi = b0;
  for (unsigned i = 0; i < n; i++) {
    const IhEntry *x = &en[e0 + i]; const IhEv *w = &o->ev[i];
    if (x->event || x->type != w->t || (w->t != IH_EV_I && x->addr != w->adr)) { IH_DEPART(cnt, "%s op %02x %s: cycle %u is type %u adr %06x, bsnes type %u adr %06x", what, op, k_mode_name[mode], i, x->type, x->addr, w->t, w->adr); return; }
    const unsigned len = w->t == IH_EV_I ? IH_INTERNAL_CLOCKS : ih_bus_clocks(w->adr, fast);
    if (x->start != t || x->length != len) { IH_DEPART(cnt, "%s op %02x %s: cycle %u start %llu len %llu, want %llu / %u", what, op, k_mode_name[mode], i, (unsigned long long)x->start, (unsigned long long)x->length, (unsigned long long)t, len); return; }
    t += len;
    if (w->t != IH_EV_I) {
      if (bus[bi].type != w->t || bus[bi].addr != w->adr || bus[bi].value != w->v) { IH_DEPART(cnt, "%s op %02x %s: bus access %u is %u %06x=%02x, bsnes %u %06x=%02x", what, op, k_mode_name[mode], i, bus[bi].type, bus[bi].addr, bus[bi].value, w->t, w->adr, w->v); return; }
      bi++;
    }
    ih_check_ok(cnt);
  }
}
static int regs_equal(const IhRegs *c, const IhRegs *r, char *why, size_t cap) {
#define CMP(f, fmt) if (c->f != r->f) { snprintf(why, cap, #f " core " fmt " bsnes " fmt, (unsigned)c->f, (unsigned)r->f); return 0; }
  CMP(a, "%04x") CMP(x, "%04x") CMP(y, "%04x") CMP(sp, "%04x") CMP(pc, "%04x") CMP(dp, "%04x") CMP(k, "%02x") CMP(db, "%02x")
  CMP(c, "%u") CMP(z, "%u") CMP(v, "%u") CMP(n, "%u") CMP(i, "%u") CMP(d, "%u") CMP(xf, "%u") CMP(mf, "%u") CMP(e, "%u")
#undef CMP
  return 1;
}
static void compare_regs(IhCount *cnt, const IhRegs *got, const IhRegs *want, const char *what, unsigned op, unsigned mode) {
  char why[120];
  if (regs_equal(got, want, why, sizeof why)) ih_check_ok(cnt); else IH_DEPART(cnt, "%s op %02x %s: regs: %s", what, op, k_mode_name[mode], why);
}

/* The effects the pair's behavior model has that the bsnes oracle does not (spec 6.2a), for the mesence variant when this build has it. */
static int skipped_by_behavior(const Pair *p, unsigned op, unsigned mode) {
  if (!p->mesence_beh || mode != 0) return 0;
  for (unsigned i = 0; i < sizeof k_rmw8; i++) if (k_rmw8[i] == op) return 1;   /* the E-mode 8-bit RMW dummy write: ih_models */
  return (op & 0x1f) == 0x01;                                                   /* the E-mode (dp,X) pointer read (not modeled by the oracle's mesence option) */
}

/* The golden case `g` replayed on the pair under test: the state and memory set from the case (every address the reference read holds the value it read; the rest of the
 * memory is hash background the reference never touched), one step, the published cycles and the registers against the case. */
static void golden_load_case(Ih *h, const IhGold *g, uint32_t seed) {
  ih_reset(h);
  ih_mem_background(h, IH_BG_HASH, seed);
  for (unsigned i = 0; i < g->n; i++) if (g->ev[i].t == IH_EV_R) ih_poke(h, g->ev[i].adr, g->ev[i].v);
  ih_set_regs(h, &g->in);
}
static unsigned mode_of(const IhRegs *r) { return r->e ? 0 : (r->mf ? (r->xf ? 1 : 2) : (r->xf ? 3 : 4)); }

static void golden_insn(IhCount *cnt, Ih *h, const Pair *p, const IhGold *g, uint32_t seed, int fast, const char *what) {
  const unsigned op = g->ev[0].v, mode = mode_of(&g->in);
  if (skipped_by_behavior(p, op, mode)) return;
  golden_load_case(h, g, seed); ih_set_fast(h, fast);
  if (g->pending) ih_script_irq(h, 1, 1);   /* the IRQ rises during the first cycle: pending at the instruction's last cycle, taken after it (the entry is the next step) */
  Exp o; memset(&o, 0, sizeof o); o.n = g->n; memcpy(o.ev, g->ev, g->n * sizeof g->ev[0]); o.after = g->out;
  o.wait_insn = op == 0xcb || op == 0xdb;
  if (o.wait_insn) {   /* WAI/STP: the reference core idles in a wait loop until the scheduler synchronizes, so only the fetch is the instruction's own; the cycles after it are wait
                        * cycles whose number the scheduler decides (tests/core/scpu_wait_test.c); the unit published here is the fetch and two internal cycles */
    for (o.n = 1; o.n < 3; o.n++) o.ev[o.n] = (IhEv){IH_EV_I, 0, 0};
  }
  if (p->mesence_beh && is_wait(op)) {   /* mesence: WAI is its fetch, STP its fetch and one internal cycle (the mesence 65816 table, facts/mesence-conformance.md;
                                          * MesenCE SnesCpu.Instructions.h WAI()/STP()): the reference's surplus cycles must be internal ones */
    const unsigned keep = op == 0xcb ? 1u : 2u;
    for (unsigned i = keep; i < o.n; i++) IH_EXPECT(cnt, o.ev[i].t == IH_EV_I, "%s op %02x: a WAI/STP cycle beyond mesence's is not internal", what, op);
    if (o.n > keep) o.n = keep;
  }
  if (!strcmp(p->beh, "fpga") && op == 0xcb) {   /* fpga behavior: WAI is its fetch and THREE internal cycles (FPGA_WAI_THREE_INTERNALS, facts/wai-fpga-sim.md: WAI's own internal
                                                  * cycle, which never samples, then the bsnes-form two); the core pads interp816's record with one internal cycle */
    IH_EXPECT(cnt, o.n == 3 && o.ev[1].t == IH_EV_I && o.ev[2].t == IH_EV_I, "%s op cb: the reference's WAI is not its fetch and two internal cycles", what);
    if (o.n < IH_MAXEV) { o.ev[o.n] = o.ev[o.n - 1]; o.n++; }
  }
  if (!ih_step(h)) { IH_DEPART(cnt, "%s op %02x %s: core failure: %s", what, op, k_mode_name[mode], ih_error(h)); return; }
  compare_events(cnt, h, 0, ih_point(h, 1)->nentries, 0, 0, &o, o.wait_insn ? 4 : 0, fast, what, op, mode);   /* 4: the longest WAI/STP unit (fpga WAI) */
  if (!o.wait_insn) compare_regs(cnt, &ih_point(h, 1)->regs, &o.after, what, op, mode);
  IH_EXPECT(cnt, ih_point(h, 1)->clock == (ih_nentries(h) ? ih_entries(h)[ih_nentries(h) - 1].start + ih_entries(h)[ih_nentries(h) - 1].length : 0), "%s op %02x: point clock != log end", what, op);
}

/* An interrupt entry case: the line high before the step; the pushed P of mesence behavior in E mode has bit 4 set (the engine's difference; bsnes clears it). */
static void golden_entry(IhCount *cnt, Ih *h, const Pair *p, const IhGold *g, uint32_t seed, int fast, const char *what) {
  const unsigned mode = mode_of(&g->in), nmi = g->kind == 'n';
  golden_load_case(h, g, seed); ih_set_fast(h, fast);
  if (nmi) ih_line_nmi(h, 1); else ih_line_irq(h, 1);
  Exp o; memset(&o, 0, sizeof o); o.n = g->n; memcpy(o.ev, g->ev, g->n * sizeof g->ev[0]); o.after = g->out;
  if (p->mesence_beh && g->in.e) o.ev[4].v |= 0x10;
  if (!ih_step(h)) { IH_DEPART(cnt, "%s: core failure: %s", what, ih_error(h)); return; }
  compare_events(cnt, h, 0, ih_point(h, 1)->nentries, 0, 0, &o, 0, fast, what, nmi ? 0x101 : 0x100, mode);
  compare_regs(cnt, &ih_point(h, 1)->regs, &o.after, what, nmi ? 0x101 : 0x100, mode);
  IH_EXPECT(cnt, !ih_point(h, 1)->irq_wanted || nmi, "irq line still taken after the entry");
  /* RTI from the pushed frame: the registers come back (K only in native mode) */
  const IhRegs ent = ih_point(h, 1)->regs, r = g->in;
  ih_poke(h, ((uint32_t)ent.k << 16) | ent.pc, 0x40);
  const unsigned e0 = ih_point(h, 1)->nentries;
  if (!ih_step(h)) { IH_DEPART(cnt, "entry: RTI core failure: %s", ih_error(h)); return; }
  const IhRegs back = ih_point(h, 2)->regs;
  IH_EXPECT(cnt, back.pc == r.pc && (r.e || back.k == r.k) && back.e == r.e, "RTI after the entry: pc %04x k %02x, expected %04x %02x (%s)", back.pc, back.k, r.pc, r.k, k_mode_name[mode]);
  IH_EXPECT(cnt, ih_point(h, 2)->nentries - e0 == (mode == 0 ? 6u : 7u), "RTI cycles %u in mode %s", ih_point(h, 2)->nentries - e0, k_mode_name[mode]);
}

/* Known departures from the reference found by the golden traces, held on purpose (a change is its own approved value):
 *   PLB in E mode with S.l == $FF: bsnes v115 pulls with pull() (the stack pointer wraps inside page 1: instructionPullB, instructions-other.cpp); the bsnes row (plb_e_pull
 *   WRAP_PAGE1) does that. The mesence and fpga behaviors hold interp816's earlier rule (the 65816 pull, then page 1 forced: reads $0200) until their own PLB is measured (SCPU-36).
 * Strict: a case listed here that no longer departs fails the test, so the entry is removed when its value changes. */
static int known_departure(const IhGold *g, const Pair *p) {
  return strcmp(p->beh, "bsnes") && g->kind == 'i' && g->ev[0].v == 0xab && g->in.e && (g->in.sp & 0xff) == 0xff;
}

/* every case of the trace file: instructions and interrupt entries */
static void group_golden(Ih *h, const Pair *p, const IhGold *gold, size_t ngold) {
  IhCount ci = { 0, 0 }, ce = { 0, 0 };
  unsigned long known_cases = 0, known_hits = 0;
  for (size_t i = 0; i < ngold; i++) {
    const IhGold *g = &gold[i];
    if (g->kind == 'i' && known_departure(g, p)) {
      IhCount tmp = { 0, 0 }; const IhCount saved = ih_total;
      ih_quiet = 1;   /* the known departures are counted, not printed */
      golden_insn(&tmp, h, p, g, (uint32_t)(0x5eed + i), (int)(i & 1), "golden insn (known)");
      ih_total = saved; known_cases++;
      ih_quiet = 0;
      if (tmp.departures) known_hits++; else if (tmp.checks) IH_DEPART(&ci, "known departure at golden case %zu (op %02x) no longer departs: remove its entry in known_departure()", i, g->ev[0].v);
      continue;
    }
    if (g->kind == 'i') golden_insn(&ci, h, p, g, (uint32_t)(0x5eed + i), (int)(i & 1), "golden insn");
    else golden_entry(&ce, h, p, g, (uint32_t)(0x5eed + i), (int)(i & 1), g->kind == 'n' ? "nmi entry" : "irq entry");
  }
  ih_report("conformance golden insn", p->beh, p->tim, &ci);
  ih_report("conformance golden entry", p->beh, p->tim, &ce);
  printf("interp harness conformance golden known departures [behavior=%s timing=%s]: %lu cases, %lu departing as recorded\n", p->beh, p->tim, known_cases, known_hits);
  if (ci.departures || ce.departures) exit(1);
}

/* ---- interrupts due at every clock ---- */
typedef struct Base { unsigned first[4], n[4]; uint64_t last_start[4]; uint8_t op[4]; uint32_t pc24[4]; int i_start[4]; unsigned steps; } Base;
static void setup_sample(Ih *h, const IhRegs *r, const uint8_t code[4], int fast) {
  ih_reset(h);
  ih_mem_background(h, IH_BG_FILL, 0xea);
  const uint32_t pc24 = ((uint32_t)r->k << 16) | r->pc;
  for (unsigned i = 0; i < 4; i++) ih_poke(h, (pc24 & 0xff0000u) | ((r->pc + i) & 0xffffu), code[i]);
  ih_set_regs(h, r); ih_set_fast(h, fast);
}
static Ih *g_h2;   /* the second instance of the pair under test (entry replay in the sample groups) */
static void sample_case(IhCount *cnt, Ih *h, const Pair *p, unsigned op, unsigned mode, unsigned seed_state, const char *group, int only_idle_check) {
  (void)only_idle_check;
  ih_rng_s ^= (uint64_t)seed_state * 0x9e3779b97f4a7c15ull;
  const uint16_t pc16 = (uint16_t)ih_rr(0xc000, 0xc0e0); const uint8_t bank = random_bank();
  IhRegs r = random_state(mode, pc16, bank);
  uint8_t code[4] = { (uint8_t)op, (uint8_t)ih_rr(0x10, 0x7e), (uint8_t)ih_rr(0x20, 0x7f), (uint8_t)ih_rnd() };
  for (unsigned i = 1; i < 4; i++) while (is_wait(code[i])) code[i] = (uint8_t)ih_rnd();   /* the instructions that follow are never a wait (see is_wait) */
  const int fast = ih_rnd() & 1;
  /* baseline: three instructions undisturbed */
  setup_sample(h, &r, code, fast);
  if (!ih_run(h, 3)) { IH_DEPART(cnt, "%s op %02x %s: baseline core failure: %s", group, op, k_mode_name[mode], ih_error(h)); return; }
  Base b; memset(&b, 0, sizeof b);
  IhEntry bl[160]; const unsigned nbl = ih_nentries(h) < 160 ? ih_nentries(h) : 160; memcpy(bl, ih_entries(h), nbl * sizeof bl[0]);
  uint64_t end = 0;
  for (unsigned j = 0; j < 3; j++) {
    b.first[j] = ih_point(h, j)->nentries; b.n[j] = ih_point(h, j + 1)->nentries - b.first[j];
    b.last_start[j] = ih_entries(h)[b.first[j] + b.n[j] - 1].start;
    b.pc24[j] = ih_point(h, j + 1)->pc24; b.op[j] = ih_peek(h, b.pc24[j]); b.i_start[j] = ih_point(h, j)->regs.i;
    end = ih_point(h, j + 1)->clock;
  }
  b.i_start[3] = ih_point(h, 3)->regs.i;
  /* mesence: XBA's idleIRQ read is at its FIRST internal cycle, not the last (facts/mesence-conformance.md section 2, MESENCE_STP_XBA_IDLE_IRQ): not this oracle's rule */
  if (p->mesence_beh) for (unsigned j = 0; j < 3; j++) if (b.op[j] == 0xeb) return;
  for (unsigned kind = 0; kind < 2; kind++) {
    const int off = kind ? ih_nmi_sample(p->tim) : ih_irq_sample(p->tim);
    for (uint64_t due = 0; due <= b.last_start[2] + 8; due++) {
      /* the instruction after which it is taken: the first whose last cycle starts at or after the due time less the offset, with an IRQ open there.
       * bsnes (facts/interp-bsnes-conformance.md "SEI/CLI/PLP/REP/SEP"): lastCycle() samples I before SEI, CLI, PLP, REP, SEP change it; every other instruction
       * (RTI included: its P is popped early) has its final I. */
      int jstar = -1;
      for (unsigned j = 0; j < 3; j++) {
        if ((int64_t)due > (int64_t)b.last_start[j] + off) continue;
        const int five = b.op[j] == 0x78 || b.op[j] == 0x58 || b.op[j] == 0x28 || b.op[j] == 0xc2 || b.op[j] == 0xe2;
        if (jstar < 0 && (kind || !(five ? b.i_start[j] : b.i_start[j + 1]))) jstar = (int)j;
      }
      setup_sample(h, &r, code, fast);
      if (kind) ih_script_nmi(h, due, 1); else ih_script_irq(h, due, 1);
      const unsigned steps = jstar < 0 ? 3 : (unsigned)jstar + 2;
      if (!ih_run(h, steps)) { IH_DEPART(cnt, "%s op %02x %s kind %u due %llu: core failure: %s", group, op, k_mode_name[mode], kind, (unsigned long long)due, ih_error(h)); return; }
      const IhEntry *en = ih_entries(h);
      /* every instruction before the taking one, and the taking one but for its idleIRQ cycle, is the undisturbed one (entry by entry) */
      const unsigned upto = jstar < 0 ? 3 : (unsigned)jstar + 1;
      int ok = 1;
      for (unsigned j = 0; j < upto && ok; j++) {
        const unsigned f = ih_point(h, j)->nentries, n = ih_point(h, j + 1)->nentries - f;
        if (n != b.n[j]) { IH_DEPART(cnt, "%s op %02x %s kind %u due %llu: instruction %u has %u cycles, %u undisturbed", group, op, k_mode_name[mode], kind, (unsigned long long)due, j, n, b.n[j]); ok = 0; break; }
        const unsigned lastc = (jstar >= 0 && j == (unsigned)jstar && is_idle31(b.op[j])) ? n - 1 : n;   /* the idleIRQ cycle is checked below */
        for (unsigned c = 0; c < lastc; c++) {
          const IhEntry *x = &en[f + c], *y = &bl[b.first[j] + c];
          if (x->start != y->start || x->length != y->length || x->addr != y->addr || x->type != y->type) {
            IH_DEPART(cnt, "%s op %02x %s kind %u due %llu: cycle %u of instruction %u differs from the undisturbed run (start %llu/%llu len %llu/%llu)", group, op, k_mode_name[mode], kind, (unsigned long long)due, c, j,
                      (unsigned long long)x->start, (unsigned long long)y->start, (unsigned long long)x->length, (unsigned long long)y->length);
            ok = 0; break;
          }
        }
        if (ok) ih_check_ok(cnt);
      }
      if (!ok) return;
      if (jstar >= 0) {
        const unsigned j = (unsigned)jstar, f = ih_point(h, j)->nentries, n = ih_point(h, j + 1)->nentries - f;
        const IhEntry *last = &en[f + n - 1];
        if (is_idle31(b.op[j]) && n >= 2) {
          const uint32_t want = (b.pc24[j] & 0xff0000u) | ((b.pc24[j] + 1) & 0xffffu);
          IH_EXPECT(cnt, last->type == IH_EV_R && last->addr == want && last->length == ih_bus_clocks(want, fast) && last->start == b.last_start[j],
                    "%s op %02x %s kind %u due %llu: taken at its end, last cycle is type %u adr %06x len %llu, want a read of PC (%06x, %u clocks)", group, op, k_mode_name[mode], kind, (unsigned long long)due, last->type, last->addr, (unsigned long long)last->length, want, ih_bus_clocks(want, fast));
        }
        /* the entry follows at once */
        const IhRegs at = ih_point(h, j + 1)->regs;
        const unsigned e0 = ih_point(h, j + 1)->nentries, e1 = ih_point(h, j + 2)->nentries;
        /* The entry's content is the golden "entry" cases' (checked there against the reference's recorded cycles); here the entry reached through the scheduler at an
         * arbitrary state must be the same sequence as the entry from that state with the line high before the step (second instance of the pair; for an IRQ the I flag
         * of the state is cleared there, so the pushed P byte is the one value not compared). */
        Ih *h2 = g_h2; IhRegs at2 = at; if (!kind) at2.i = false;
        ih_reset(h2); ih_mem_background(h2, IH_BG_FILL, 0xea);
        for (unsigned bx = ih_point(h, j + 1)->nbus; bx < ih_point(h, j + 2)->nbus; bx++) if (ih_bus(h)[bx].type == IH_EV_R) ih_poke(h2, ih_bus(h)[bx].addr, ih_bus(h)[bx].value);   /* the same bytes read */
        ih_set_regs(h2, &at2); ih_set_fast(h2, fast);
        if (kind) ih_line_nmi(h2, 1); else ih_line_irq(h2, 1);
        if (!ih_step(h2)) { IH_DEPART(cnt, "%s op %02x: entry replay core failure: %s", group, op, ih_error(h2)); return; }
        const unsigned n2 = ih_point(h2, 1)->nentries;
        if (n2 != e1 - e0) { IH_DEPART(cnt, "%s op %02x %s kind %u due %llu: the entry has %u cycles, the entry from the same state %u", group, op, k_mode_name[mode], kind, (unsigned long long)due, e1 - e0, n2); return; }
        const unsigned pidx = at.e ? 4u : 5u, nb = ih_point(h, j + 1)->nbus;
        unsigned bi2 = 0, bi = nb;
        for (unsigned c = 0; c < n2; c++) {
          const IhEntry *x = &en[e0 + c], *y = &ih_entries(h2)[c];
          IH_EXPECT(cnt, x->type == y->type && (x->type == IH_EV_I || x->addr == y->addr), "%s op %02x %s kind %u due %llu: entry cycle %u is type %u adr %06x, from the same state type %u adr %06x", group, op, k_mode_name[mode], kind, (unsigned long long)due, c, x->type, x->addr, y->type, y->addr);
          IH_EXPECT(cnt, x->start - en[e0].start == y->start && x->length == y->length, "%s op %02x %s: entry cycle %u start/length %llu/%llu differs from the entry from the same state", group, op, k_mode_name[mode], c, (unsigned long long)(x->start - en[e0].start), (unsigned long long)x->length);
          if (x->type != IH_EV_I) {
            if (c != pidx) IH_EXPECT(cnt, ih_bus(h)[bi].value == ih_bus(h2)[bi2].value, "%s op %02x %s: entry bus value %u differs from the entry from the same state", group, op, k_mode_name[mode], c);
            bi++; bi2++;
          }
        }
        IH_EXPECT(cnt, en[e0].start == ih_point(h, j + 1)->clock, "%s op %02x: entry does not start at the instruction end", group, op);
      } else {
        IH_EXPECT(cnt, ih_nentries(h) == ih_point(h, 3)->nentries && ih_point(h, 3)->nentries == b.first[2] + b.n[2], "%s op %02x: entries grew without an interrupt", group, op);
        for (unsigned j = 0; j < 3; j++) IH_EXPECT(cnt, ih_point(h, j + 1)->pc24 == b.pc24[j], "%s op %02x %s: not taken (kind %u due %llu) but the instruction stream changed", group, op, k_mode_name[mode], kind, (unsigned long long)due);
      }
    }
  }
  (void)end;
}

static void group_sample(Ih *h, const Pair *p, int idle_only) {
  IhCount cnt = { 0, 0 };
  for (unsigned mode = 0; mode < 5; mode++) {
    if (idle_only) { for (unsigned i = 0; i < sizeof k_idle31; i++) for (unsigned s = 0; s < 3; s++) sample_case(&cnt, h, p, k_idle31[i], mode, s + 1, "idleirq", 1); }
    else for (unsigned op = 0; op < 256; op++) { if (is_wait(op)) continue; sample_case(&cnt, h, p, op, mode, 100, "sample", 0); }
  }
  ih_report(idle_only ? "conformance idleirq" : "conformance sample", p->beh, p->tim, &cnt);
  if (cnt.departures) exit(1);
}

/* Decimal ADC/SBC on valid BCD against arithmetic truth (decimal arithmetic itself, not a bus rule): the expected accumulator (width per `wide`) and carry. */
static void bcd_truth(int sbc, int wide, unsigned a, unsigned b, int carry_in, uint16_t *res, int *carry_out) {
  const unsigned digits = wide ? 4 : 2, mod = wide ? 10000 : 100;
  unsigned da = 0, db = 0, mul = 1;
  for (unsigned i = 0; i < digits; i++, mul *= 10) { da += ((a >> (4 * i)) & 15) * mul; db += ((b >> (4 * i)) & 15) * mul; }
  int truth = sbc ? (int)da - (int)db - !carry_in : (int)da + (int)db + carry_in;
  *carry_out = sbc ? truth >= 0 : truth >= (int)mod;
  truth = ((truth % (int)mod) + (int)mod) % (int)mod;
  unsigned bt = 0; for (unsigned i = 0, v = (unsigned)truth; i < digits; i++, v /= 10) bt |= (v % 10) << (4 * i);
  *res = (uint16_t)bt;
}
static void group_bcd(Ih *h, const Pair *p) {
  IhCount cnt = { 0, 0 };
  for (unsigned t = 0; t < 4000; t++) {
    const int wide = t & 1, sbc = (t >> 1) & 1, digits = wide ? 4 : 2;
    unsigned a = 0, b = 0;
    for (int i = 0; i < digits; i++) { a |= (ih_rnd() % 10) << (4 * i); b |= (ih_rnd() % 10) << (4 * i); }
    const int cin = ih_rnd() & 1;
    IhRegs r = random_state(wide ? 2 : 1, 0x8000, 0x80); r.e = false; r.d = true; r.c = cin; r.mf = !wide; r.a = (uint16_t)a;
    ih_reset(h);
    const uint8_t code[4] = { (uint8_t)(sbc ? 0xe9 : 0x69), (uint8_t)b, (uint8_t)(b >> 8), 0xea };
    ih_load(h, 0x808000, code, 4); ih_set_regs(h, &r);
    uint16_t want; int cw; bcd_truth(sbc, wide, a, b, cin, &want, &cw);
    if (!ih_step(h)) { IH_DEPART(&cnt, "bcd core failure: %s", ih_error(h)); continue; }
    const IhRegs g = ih_point(h, 1)->regs; const uint16_t got = wide ? g.a : (g.a & 0xff);
    IH_EXPECT(&cnt, got == want && g.c == cw, "decimal %s %x,%x c=%d wide=%d: core %04x c=%d, truth %04x c=%d", sbc ? "sbc" : "adc", a, b, cin, wide, got, g.c, want, cw);
  }
  ih_report("conformance bcd", p->beh, p->tim, &cnt);
  if (cnt.departures) exit(1);
}

int main(int argc, char **argv) {
  Pair all[] = { { "bsnes", "bsnes", 0 }, { "fpga", "fpga", 0 }, { "bsnes", "fpga", 0 }, { "fpga", "bsnes", 0 }, { "bsnes", "mesence", 0 }, { "mesence", "mesence", 1 } };
  Pair one; unsigned np = sizeof all / sizeof *all; Pair *list = all;
  if (!ih_have_mesence_behavior()) {
    np--;   /* the last pair needs the mesence behavior variant of interp816 (feat/interp-mesence) */
    printf("interp harness conformance mesence behavior: SKIPPED (not a failure): this build's interp816 has no mesence behavior variant; the pair mesence x mesence activates when it is present\n");
  }
  if (argc >= 3) { one = (Pair){ argv[1], argv[2], !strcmp(argv[1], "mesence") }; list = &one; np = 1; }
  size_t ngold = 0;
  IhGold *gold = ih_golden_load(IH_GOLDEN, &ngold);
  if (!gold) return 1;
  for (unsigned i = 0; i < np; i++) {
    Ih *h = ih_new(list[i].beh, list[i].tim);
    if (!h) { fprintf(stderr, "FAIL: cannot make pair %s x %s: %s\n", list[i].beh, list[i].tim, ih_new_error()); return 1; }
    g_h2 = ih_new(list[i].beh, list[i].tim);
    if (!g_h2) { fprintf(stderr, "FAIL: cannot make the second instance of %s x %s: %s\n", list[i].beh, list[i].tim, ih_new_error()); return 1; }
    group_golden(h, &list[i], gold, ngold);
    group_sample(h, &list[i], 0);
    group_sample(h, &list[i], 1);
    group_bcd(h, &list[i]);
    ih_free(g_h2);
    ih_free(h);
  }
  printf("interp harness conformance: %lu checks, %lu departures\n", ih_total.checks, ih_total.departures);
  return ih_total.departures ? 1 : 0;
}

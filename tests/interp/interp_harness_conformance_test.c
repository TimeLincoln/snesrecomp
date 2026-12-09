/* interp harness: conformance of the S-CPU (core_scpu on interp816) against the bsnes reference model, per behavior x timing pair.
 *
 *   insn      every opcode in every mode (E, native m/x = 11, 10, 01, 00), random states: the published log (cycle kinds, addresses, lengths from the
 *             independent bus timing, contiguous starts), the bus accesses with their values, and every register and flag at the instruction edge
 *   edges     the addressing-mode edges as a deterministic grid: page and bank wraps, D.l != 0, D near the top of the bank, E-mode stack at the page ends,
 *             index values that cross a page or a bank, program counter at the bank end
 *   entry     IRQ and NMI entry in every mode (7 cycles in E, 8 native; P pushed with B clear in E), and RTI back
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
#include "ih_oracle.h"
#include "ih_rules.h"
#include "ih_util.h"

static unsigned long g_known_i_before;   /* cases where the core takes a scripted IRQ by the I flag after SEI/CLI/PLP/REP/SEP, not before */
static const char *k_mode_name[5] = { "E", "N11", "N10", "N01", "N00" };
static const uint8_t k_idle31[] = { 0x18, 0x38, 0x58, 0x78, 0xb8, 0xd8, 0xf8, 0xaa, 0xa8, 0x8a, 0x9b, 0x98, 0xbb, 0x5b, 0x1b, 0x7b, 0x3b, 0xba, 0x9a,
                                    0x1a, 0x3a, 0xe8, 0xc8, 0xca, 0x88, 0x0a, 0x4a, 0x2a, 0x6a, 0xea, 0xfb };
static int is_idle31(uint8_t op) { for (unsigned i = 0; i < sizeof k_idle31; i++) if (k_idle31[i] == op) return 1; return 0; }
static const uint8_t k_rmw8[] = { 0x04, 0x06, 0x0c, 0x0e, 0x14, 0x16, 0x1c, 0x1e, 0x26, 0x2e, 0x36, 0x3e, 0x46, 0x4e, 0x56, 0x5e, 0x66, 0x6e, 0x76, 0x7e,
                                  0xc6, 0xce, 0xd6, 0xde, 0xe6, 0xee, 0xf6, 0xfe };

/* Known gap of the core's skeleton (core_scpu_step: interp816_decodeStart gives no cycle list for these four): BRK, COP, WAI and STP cannot be stepped yet.
 * The harness checks that this is exactly what happens (the step fails with the "not known at its start" message) and fails when it stops being so, so the
 * entry is removed together with the fix and the opcodes join every group below. facts/interp-bsnes-conformance.md has the bsnes sequences the oracle holds. */
static int core_gap(unsigned op) { return op == 0x00 || op == 0x02 || op == 0xcb || op == 0xdb; }

/* what the pair under test does differently from the bsnes oracle (the behavior axis, spec 6.2a) */
typedef struct Pair { const char *beh, *tim; int mesence_beh; } Pair;

static uint8_t orc_rd(void *ctx, uint32_t a) { return ih_peek(ctx, a); }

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
static uint16_t random_pc(void) { return (ih_rnd() % 6 == 0) ? (uint16_t)ih_rr(0xfff0, 0xffff) : (ih_rnd() % 3 == 0) ? (uint16_t)ih_rr(0xc0f0, 0xc0ff) : (uint16_t)ih_rr(0xc000, 0xc0ef); }
static uint8_t random_bank(void) { switch (ih_rnd() % 4) { case 0: return 0x80; case 1: return 0x00; case 2: return 0x7e; default: return 0xc0; } }

/* Compare the entries [e0, e1) of the log with the oracle's events: kinds, addresses, lengths (independent bus timing), starts (contiguous from `t0`),
 * and the bus accesses with values from bus record [b0, ...). Returns the number of departures found (also reported through `cnt`). */
static void compare_events(IhCount *cnt, Ih *h, unsigned e0, unsigned e1, uint64_t t0, unsigned b0, const IhOrcResult *o, unsigned limit, int fast, const char *what, unsigned op, unsigned mode) {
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

/* One instruction from `in` on the pair, against the oracle. */
static void insn_case(IhCount *cnt, Ih *h, const Pair *p, const IhRegs *in, const uint8_t code[4], uint32_t seed, int fast, const char *what) {
  const unsigned op = code[0], mode = in->e ? 0 : (in->mf ? (in->xf ? 1 : 2) : (in->xf ? 3 : 4));
  if (skipped_by_behavior(p, op, mode)) return;
  if (core_gap(op)) {
    ih_reset(h); ih_load(h, ((uint32_t)in->k << 16) | in->pc, code, 4); ih_set_regs(h, in);
    const int ok = ih_step(h);
    IH_EXPECT(cnt, !ok && strstr(ih_error(h), "not known at its start"), "%s op %02x %s: the core now steps this opcode (ok=%d, %s): remove it from core_gap", what, op, k_mode_name[mode], ok, ih_error(h));
    return;
  }
  ih_reset(h);
  ih_mem_background(h, IH_BG_HASH, seed);
  const uint32_t pc24 = ((uint32_t)in->k << 16) | in->pc;
  for (unsigned i = 0; i < 4; i++) ih_poke(h, (pc24 & 0xff0000u) | ((in->pc + i) & 0xffffu), code[i]);
  ih_set_regs(h, in); ih_set_fast(h, fast);
  IhOrcResult o; ih_orc_insn(in, orc_rd, h, 0, &o);
  if (!ih_step(h)) { IH_DEPART(cnt, "%s op %02x %s: core failure: %s", what, op, k_mode_name[mode], ih_error(h)); return; }
  compare_events(cnt, h, 0, ih_point(h, 1)->nentries, 0, 0, &o, o.wait_insn ? 3 : 0, fast, what, op, mode);
  if (!o.skip_regs && !o.wait_insn) compare_regs(cnt, &ih_point(h, 1)->regs, &o.after, what, op, mode);
  IH_EXPECT(cnt, ih_point(h, 1)->clock == (ih_nentries(h) ? ih_entries(h)[ih_nentries(h) - 1].start + ih_entries(h)[ih_nentries(h) - 1].length : 0), "%s op %02x: point clock != log end", what, op);
}

static void group_insn(Ih *h, const Pair *p, unsigned trials) {
  IhCount cnt = { 0, 0 };
  for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < 5; mode++)
      for (unsigned t = 0; t < trials; t++) {
        const uint16_t pc16 = random_pc(); const uint8_t bank = random_bank();
        IhRegs r = random_state(mode, pc16, bank);
        uint8_t code[4] = { (uint8_t)op, (uint8_t)ih_rnd(), (uint8_t)ih_rnd(), (uint8_t)ih_rnd() };
        if (ih_rnd() & 1) { code[1] = (uint8_t)ih_rr(0x10, 0x7e); code[2] = (uint8_t)ih_rr(0x20, 0x7f); }
        insn_case(&cnt, h, p, &r, code, ih_rnd(), ih_rnd() & 1, "insn");
      }
  ih_report("conformance insn", p->beh, p->tim, &cnt);
  if (cnt.departures) exit(1);
}

/* Addressing-mode edges as a grid, not random: the values that sit at the wrap points. */
static void group_edges(Ih *h, const Pair *p) {
  IhCount cnt = { 0, 0 };
  static const uint16_t dps[] = { 0x0000, 0x0001, 0x00ff, 0xff00, 0xffff };
  static const uint16_t idx[] = { 0x0000, 0x0001, 0x00ff, 0x0100, 0xfffe, 0xffff };
  static const uint8_t opnd[][3] = { { 0x00, 0x00, 0x00 }, { 0xff, 0xff, 0xff }, { 0x01, 0x80, 0x7e }, { 0xfe, 0x00, 0x00 } };
  static const uint16_t pcs[] = { 0x8000, 0xfffd, 0xfffe, 0xffff };
  for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < 5; mode++) {
      unsigned n = 0;
      for (unsigned a = 0; a < sizeof dps / sizeof *dps; a++)
        for (unsigned b = 0; b < sizeof idx / sizeof *idx; b++)
          for (unsigned c = 0; c < sizeof opnd / sizeof *opnd; c++) {
            const unsigned pi = n % (sizeof pcs / sizeof *pcs);
            IhRegs r = random_state(mode, pcs[pi], 0x80);
            r.dp = dps[a]; r.x = idx[b]; r.y = idx[(b + c + 1) % (sizeof idx / sizeof *idx)];
            if (r.xf) { r.x &= 0xff; r.y &= 0xff; }
            static const uint16_t sps_e[] = { 0x0100, 0x01ff, 0x0101, 0x01fe }, sps_n[] = { 0x0000, 0x0001, 0xffff, 0x01ff, 0x0200 };
            r.sp = r.e ? sps_e[n % 4] : sps_n[n % 5];
            r.db = (n & 1) ? 0x7e : 0xff; if (!(n & 2)) r.db = 0x00;
            const uint8_t code[4] = { (uint8_t)op, opnd[c][0], opnd[c][1], opnd[c][2] };
            insn_case(&cnt, h, p, &r, code, 0x5eed + n, (int)(n & 1), "edges");
            n++;
          }
    }
  ih_report("conformance edges", p->beh, p->tim, &cnt);
  if (cnt.departures) exit(1);
}

/* IRQ/NMI entry from the line being high (no event), then RTI from the entry. */
static void group_entry(Ih *h, const Pair *p) {
  IhCount cnt = { 0, 0 };
  for (unsigned mode = 0; mode < 5; mode++)
    for (unsigned nmi = 0; nmi < 2; nmi++)
      for (unsigned t = 0; t < 24; t++) {
        const uint16_t pc16 = (uint16_t)ih_rr(0xc000, 0xc0ef);
        IhRegs r = random_state(mode, pc16, 0x80); r.i = false;
        ih_reset(h); ih_mem_background(h, IH_BG_HASH, ih_rnd());
        ih_poke(h, 0x80u << 16 | pc16, 0xea);
        ih_set_regs(h, &r); ih_set_fast(h, t & 1);
        if (nmi) ih_line_nmi(h, 1); else ih_line_irq(h, 1);
        IhOrcResult o; ih_orc_interrupt(&r, nmi, orc_rd, h, (p->mesence_beh ? IH_ORC_E_ENTRY_B : 0), &o);
        if (!ih_step(h)) { IH_DEPART(&cnt, "entry: core failure: %s", ih_error(h)); continue; }
        compare_events(&cnt, h, 0, ih_point(h, 1)->nentries, 0, 0, &o, 0, t & 1, nmi ? "nmi entry" : "irq entry", nmi ? 0x101 : 0x100, mode);
        compare_regs(&cnt, &ih_point(h, 1)->regs, &o.after, nmi ? "nmi entry" : "irq entry", nmi ? 0x101 : 0x100, mode);
        IH_EXPECT(&cnt, ih_point(h, 1)->nentries == (mode == 0 ? 7u : 8u), "entry cycles %u in mode %s", ih_point(h, 1)->nentries, k_mode_name[mode]);
        IH_EXPECT(&cnt, !ih_point(h, 1)->irq_wanted || nmi, "irq line still taken after the entry");
        /* RTI from the pushed frame: the registers come back (K only in native mode) */
        const IhRegs ent = ih_point(h, 1)->regs;
        ih_poke(h, ((uint32_t)ent.k << 16) | ent.pc, 0x40);
        const unsigned b0 = ih_nbus(h), e0 = ih_point(h, 1)->nentries;
        if (!ih_step(h)) { IH_DEPART(&cnt, "entry: RTI core failure: %s", ih_error(h)); continue; }
        (void)b0;
        const IhRegs back = ih_point(h, 2)->regs;
        IH_EXPECT(&cnt, back.pc == r.pc && (r.e || back.k == r.k) && back.e == r.e, "RTI after the entry: pc %04x k %02x, expected %04x %02x (%s)", back.pc, back.k, r.pc, r.k, k_mode_name[mode]);
        IH_EXPECT(&cnt, ih_point(h, 2)->nentries - e0 == (mode == 0 ? 6u : 7u), "RTI cycles %u in mode %s", ih_point(h, 2)->nentries - e0, k_mode_name[mode]);
      }
  ih_report("conformance entry", p->beh, p->tim, &cnt);
  if (cnt.departures) exit(1);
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
static void sample_case(IhCount *cnt, Ih *h, const Pair *p, unsigned op, unsigned mode, unsigned seed_state, const char *group, int only_idle_check) {
  (void)only_idle_check;
  ih_rng_s ^= (uint64_t)seed_state * 0x9e3779b97f4a7c15ull;
  const uint16_t pc16 = (uint16_t)ih_rr(0xc000, 0xc0e0); const uint8_t bank = random_bank();
  IhRegs r = random_state(mode, pc16, bank);
  uint8_t code[4] = { (uint8_t)op, (uint8_t)ih_rr(0x10, 0x7e), (uint8_t)ih_rr(0x20, 0x7f), (uint8_t)ih_rnd() };
  for (unsigned i = 1; i < 4; i++) while (core_gap(code[i])) code[i] = (uint8_t)ih_rnd();   /* the instructions that follow are never the opcodes the core cannot step yet */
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
      int jstar = -1, jalt = -1;
      int line_up = 0;   /* the event has been applied at an earlier instruction end (it is due by then): interp816 saw the IRQ pending when this instruction ran */
      for (unsigned j = 0; j < 3; j++) {
        const int up_here = line_up; line_up = line_up || (int64_t)due <= (int64_t)b.last_start[j] + off;
        if ((int64_t)due > (int64_t)b.last_start[j] + off) continue;
        const int five = b.op[j] == 0x78 || b.op[j] == 0x58 || b.op[j] == 0x28 || b.op[j] == 0xc2 || b.op[j] == 0xe2;
        if (jstar < 0 && (kind || !(five ? b.i_start[j] : b.i_start[j + 1]))) jstar = (int)j;
        if (jalt < 0 && (kind || !(five && up_here ? b.i_start[j] : b.i_start[j + 1]))) jalt = (int)j;
      }
      if (jstar != jalt) {
        /* A scripted IRQ reaches interp816 only when the event is applied at the instruction's end, after the opcode ran, so interp816 has no "I from before"
         * sample for it and the wrapper decides the entry by the NEW I: a known departure of the core (reported to main), counted, and it must keep occurring
         * (main() fails when it never does). Anything other than the two outcomes is a departure. */
        setup_sample(h, &r, code, fast); ih_script_irq(h, due, 1);
        if (!ih_run(h, 4)) { IH_DEPART(cnt, "%s op %02x %s due %llu: core failure: %s", group, op, k_mode_name[mode], (unsigned long long)due, ih_error(h)); return; }
        int k_obs = -1;
        for (unsigned st = 0; st < 4 && k_obs < 0; st++) {
          const unsigned cls = (ih_point(h, st + 1)->key >> 11) & 7;   /* the shape entry's class: an interrupt entry */
          if (cls == S65_CLS_IRQ || cls == S65_CLS_NMI) k_obs = (int)st;
        }
        if (k_obs == (jalt >= 0 ? jalt + 1 : -1) && jstar != jalt) { g_known_i_before++; ih_check_ok(cnt); continue; }
        if (k_obs == (jstar >= 0 ? jstar + 1 : -1)) { /* the facts' outcome: checked in full below */ }
        else { IH_DEPART(cnt, "%s op %02x %s due %llu: entry after step %d, bsnes after %d (core's known alternative %d)", group, op, k_mode_name[mode], (unsigned long long)due, k_obs, jstar, jalt); continue; }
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
        IhOrcResult o; ih_orc_interrupt(&at, (int)kind, orc_rd, h, (p->mesence_beh ? IH_ORC_E_ENTRY_B : 0), &o);
        const unsigned e0 = ih_point(h, j + 1)->nentries, e1 = ih_point(h, j + 2)->nentries;
        compare_events(cnt, h, e0, e1, en[e0].start, ih_point(h, j + 1)->nbus, &o, 0, fast, group, kind ? 0x101 : 0x100, mode);
        compare_regs(cnt, &ih_point(h, j + 2)->regs, &o.after, group, kind ? 0x101 : 0x100, mode);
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
    else for (unsigned op = 0; op < 256; op++) { if (core_gap(op)) continue; sample_case(&cnt, h, p, op, mode, 100, "sample", 0); }
  }
  ih_report(idle_only ? "conformance idleirq" : "conformance sample", p->beh, p->tim, &cnt);
  if (cnt.departures) exit(1);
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
    uint16_t want; int cw; ih_orc_bcd(sbc, wide, a, b, cin, &want, &cw);
    if (!ih_step(h)) { IH_DEPART(&cnt, "bcd core failure: %s", ih_error(h)); continue; }
    const IhRegs g = ih_point(h, 1)->regs; const uint16_t got = wide ? g.a : (g.a & 0xff);
    IH_EXPECT(&cnt, got == want && g.c == cw, "decimal %s %x,%x c=%d wide=%d: core %04x c=%d, truth %04x c=%d", sbc ? "sbc" : "adc", a, b, cin, wide, got, g.c, want, cw);
  }
  ih_report("conformance bcd", p->beh, p->tim, &cnt);
  if (cnt.departures) exit(1);
}

/* Fixed operands the random draws are unlikely to hit. PEA #$C2AE: interp816 once zeroed Y on this operand (a hack for one
   title); the 65816 pushes the word and changes no register. */
static void group_operands(Ih *h, const Pair *p) {
  IhCount cnt = { 0, 0 };
  for (unsigned mode = 0; mode < 5; mode++)
    for (unsigned t = 0; t < 16; t++) {
      IhRegs r = random_state(mode, random_pc(), random_bank());
      r.y = (uint16_t)(0x0101u + t * 0x1111u); if (r.xf) r.y &= 0xff;
      const uint8_t code[4] = { 0xf4, 0xae, 0xc2, 0xea };
      insn_case(&cnt, h, p, &r, code, ih_rnd(), t & 1, "operands pea c2ae");
    }
  ih_report("conformance operands", p->beh, p->tim, &cnt);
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
  const unsigned trials = argc >= 4 ? (unsigned)atoi(argv[3]) : 40;
  for (unsigned i = 0; i < np; i++) {
    Ih *h = ih_new(list[i].beh, list[i].tim);
    if (!h) { fprintf(stderr, "FAIL: cannot make pair %s x %s: %s\n", list[i].beh, list[i].tim, ih_new_error()); return 1; }
    group_insn(h, &list[i], trials);
    group_edges(h, &list[i]);
    group_entry(h, &list[i]);
    group_sample(h, &list[i], 0);
    group_sample(h, &list[i], 1);
    group_bcd(h, &list[i]);
    group_operands(h, &list[i]);
    ih_free(h);
  }
  printf("interp harness conformance: known departure (core_scpu_step decides an event's IRQ by the I flag after SEI/CLI/PLP/REP/SEP, bsnes before): %lu cases\n", g_known_i_before);
  if (!g_known_i_before) { fprintf(stderr, "FAIL: the known I-flag departure no longer occurs: remove it from the harness\n"); return 1; }
  printf("interp harness conformance: %lu checks, %lu departures\n", ih_total.checks, ih_total.departures);
  return ih_total.departures ? 1 : 0;
}

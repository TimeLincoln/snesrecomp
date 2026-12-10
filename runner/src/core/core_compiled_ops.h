/* core_compiled_ops.h: the 65816 operations the generated code calls (designs/new-emitter.md §1, C1-C21). Behavior only, written to do exactly
 * what interp816 does (interp816.c, interp816_core.inc and the engine's instruction-behavior rows, insn_rules.h: the referee of I6), on the interpreter's register file. Widths,
 * E and the behavior variant are parameters the generator passes as constants, so each call folds to one body. Accesses go through
 * ce_fetch (the member's own operand bytes) or ce_rd / ce_wr / ce_idle (data, stack, internal), in interp816's order; no timing anywhere. */
#ifndef CORE_COMPILED_OPS_H
#define CORE_COMPILED_OPS_H
#include "core_compiled.h"
#ifdef SNESRECOMP_NEW_CORE

#define CE_CPU(x) ((x)->cpu)
static inline void ce_zn(Interp816 *c, uint32_t v, int w8) {
  if (w8) { c->z = (v & 0xff) == 0; c->n = (v & 0x80) != 0; } else { c->z = (v & 0xffff) == 0; c->n = (v & 0x8000) != 0; }
}
static inline uint16_t ce_rdw(CeCtx *x, uint32_t lo, uint32_t hi) { const uint8_t l = ce_rd(x, lo); return (uint16_t)(l | (ce_rd(x, hi) << 8)); }
static inline uint16_t ce_fetchw(CeCtx *x, uint32_t lo, uint32_t hi) { const uint8_t l = ce_fetch(x, lo); return (uint16_t)(l | (ce_fetch(x, hi) << 8)); }
static inline void ce_wrw(CeCtx *x, uint32_t lo, uint32_t hi, uint16_t v, int reversed) {
  if (reversed) { ce_wr(x, hi, (uint8_t)(v >> 8)); ce_wr(x, lo, (uint8_t)v); }   /* read-modify-write write-back: high byte first (C17) */
  else { ce_wr(x, lo, (uint8_t)v); ce_wr(x, hi, (uint8_t)(v >> 8)); }
}
/* the original 6502 stack forms keep S in page 1 in emulation mode at each step; the 65816 additions (N) only when the instruction ends */
static inline void ce_push(CeCtx *x, int e, uint8_t v) { Interp816 *c = x->cpu; ce_wr(x, c->sp, v); c->sp--; if (e) c->sp = (uint16_t)((c->sp & 0xff) | 0x100); }
static inline uint8_t ce_pull(CeCtx *x, int e) { Interp816 *c = x->cpu; c->sp++; if (e) c->sp = (uint16_t)((c->sp & 0xff) | 0x100); return ce_rd(x, c->sp); }
static inline void ce_pushw(CeCtx *x, int e, uint16_t v) { ce_push(x, e, (uint8_t)(v >> 8)); ce_push(x, e, (uint8_t)v); }
static inline uint16_t ce_pullw(CeCtx *x, int e) { const uint8_t l = ce_pull(x, e); return (uint16_t)(l | (ce_pull(x, e) << 8)); }
static inline void ce_pushn(CeCtx *x, uint8_t v) { Interp816 *c = x->cpu; ce_wr(x, c->sp, v); c->sp--; }
static inline uint8_t ce_pulln(CeCtx *x) { Interp816 *c = x->cpu; c->sp++; return ce_rd(x, c->sp); }
static inline void ce_pushnw(CeCtx *x, uint16_t v) { ce_pushn(x, (uint8_t)(v >> 8)); ce_pushn(x, (uint8_t)v); }
static inline uint16_t ce_pullnw(CeCtx *x) { const uint8_t l = ce_pulln(x); return (uint16_t)(l | (ce_pulln(x) << 8)); }
static inline void ce_fixe(CeCtx *x, int e) { if (e) x->cpu->sp = (uint16_t)((x->cpu->sp & 0xff) | 0x100); }

static inline uint8_t ce_getp(const Interp816 *c) {
  return (uint8_t)(c->n << 7 | c->v << 6 | c->mf << 5 | c->xf << 4 | c->d << 3 | c->i << 2 | c->z << 1 | c->c);
}
static inline void ce_setp(Interp816 *c, uint8_t v) {   /* interp816_setFlags */
  c->n = v & 0x80; c->v = v & 0x40; c->mf = v & 0x20; c->xf = v & 0x10; c->d = v & 8; c->i = v & 4; c->z = v & 2; c->c = v & 1;
  if (c->e) { c->mf = true; c->xf = true; c->sp = (uint16_t)((c->sp & 0xff) | 0x100); }
  if (c->xf) { c->x &= 0xff; c->y &= 0xff; }
}
/* interp816_sampleIrq: SEI, CLI, PLP, REP, SEP record the I flag from before they change it for the next slot (cpu->pc already the next slot) */
static inline void ce_sample_irq(Interp816 *c, uint32_t next24) { if (c->irqWanted) c->irqSample = ((uint32_t)(c->i ? 2 : 1) << 24) | (next24 & 0xffffffu); }
/* interp816_runOpcode's idleIRQ rule for the implied two-cycle opcodes: the internal cycle is a read of PC (the byte after the opcode) when a request is up */
static inline void ce_idle_irq(CeCtx *x, uint32_t pc_after_opcode24) {
  const Interp816 *c = x->cpu;
  if (ir_irq_pending(c->nmiWanted, c->i, c->irqWanted)) (void)ce_rd(x, pc_after_opcode24); else ce_idle(x);
}

/* PLB (insn_rules.h ir_st_native): the pull of the 65816 kind followed by the page fix in emulation mode, or the 6502 form (S.l wraps in page 1), by the stack step's argument and the engine's plb_e_pull row */
static inline uint8_t ce_plb(CeCtx *x, unsigned step_arg, unsigned plb_rule, int e) {
  if (!ir_st_native(step_arg, plb_rule)) return ce_pull(x, e);
  const uint8_t v = ce_pulln(x);
  ce_fixe(x, e);
  return v;
}

/* the registers the shared conditions and address rules (insn_rules.h ir_cond / ir_addr / ir_cross) read, for generated code: the member's static E / M / X as constants (the compiler folds the
 * conditions that depend on them), pc the next instruction of a branch (0 elsewhere), k the member's program bank */
#define CE_REGS(c, e_, m_, x_, pc_, k_) ((IrRegs){ (c)->dp, (c)->sp, (c)->x, (c)->y, (pc_), (c)->db, (k_), (e_) != 0, (m_) != 0, (x_) != 0 })

/* ---- loads and ALU (value already read) ---- */
static inline void ce_lda(Interp816 *c, uint16_t v, int w8) { c->a = w8 ? (uint16_t)((c->a & 0xff00) | (v & 0xff)) : v; ce_zn(c, c->a, w8); }
static inline void ce_ldx(Interp816 *c, uint16_t v, int w8) { c->x = w8 ? (uint16_t)(v & 0xff) : v; ce_zn(c, c->x, w8); }
static inline void ce_ldy(Interp816 *c, uint16_t v, int w8) { c->y = w8 ? (uint16_t)(v & 0xff) : v; ce_zn(c, c->y, w8); }
static inline void ce_and(Interp816 *c, uint16_t v, int w8) { if (w8) c->a = (uint16_t)((c->a & 0xff00) | ((c->a & v) & 0xff)); else c->a &= v; ce_zn(c, c->a, w8); }
static inline void ce_ora(Interp816 *c, uint16_t v, int w8) { if (w8) c->a = (uint16_t)((c->a & 0xff00) | ((c->a | v) & 0xff)); else c->a |= v; ce_zn(c, c->a, w8); }
static inline void ce_eor(Interp816 *c, uint16_t v, int w8) { if (w8) c->a = (uint16_t)((c->a & 0xff00) | ((c->a ^ v) & 0xff)); else c->a ^= v; ce_zn(c, c->a, w8); }
static inline void ce_bit(Interp816 *c, uint16_t v, int w8) {
  if (w8) { c->z = ((c->a & 0xff) & v & 0xff) == 0; c->n = v & 0x80; c->v = v & 0x40; }
  else { c->z = (c->a & v) == 0; c->n = v & 0x8000; c->v = v & 0x4000; }
}
static inline void ce_bit_imm(Interp816 *c, uint16_t v, int w8) { if (w8) c->z = ((c->a & 0xff) & v & 0xff) == 0; else c->z = (c->a & v) == 0; }
static inline void ce_cmpr(Interp816 *c, uint16_t reg, uint16_t v, int w8) {
  int r;
  if (w8) { r = (reg & 0xff) + ((v ^ 0xff) & 0xff) + 1; c->c = r > 0xff; }
  else { r = reg + (uint16_t)(v ^ 0xffff) + 1; c->c = r > 0xffff; }
  ce_zn(c, (uint32_t)r, w8);
}
static inline void ce_adc(Interp816 *c, uint16_t value, int w8) {
  if (w8) {
    const uint8_t v = (uint8_t)value; int r;
    if (c->d) { r = (c->a & 0xf) + (v & 0xf) + c->c; if (r > 0x9) r = ((r + 0x6) & 0xf) + 0x10; r = (c->a & 0xf0) + (v & 0xf0) + r; }
    else r = (c->a & 0xff) + v + c->c;
    c->v = (c->a & 0x80) == (v & 0x80) && (v & 0x80) != (r & 0x80);
    if (c->d && r > 0x9f) r += 0x60;
    c->c = r > 0xff;
    c->a = (uint16_t)((c->a & 0xff00) | (r & 0xff));
  } else {
    const uint16_t v = value; int r;
    if (c->d) {
      r = (c->a & 0xf) + (v & 0xf) + c->c; if (r > 0x9) r = ((r + 0x6) & 0xf) + 0x10;
      r = (c->a & 0xf0) + (v & 0xf0) + r; if (r > 0x9f) r = ((r + 0x60) & 0xff) + 0x100;
      r = (c->a & 0xf00) + (v & 0xf00) + r; if (r > 0x9ff) r = ((r + 0x600) & 0xfff) + 0x1000;
      r = (c->a & 0xf000) + (v & 0xf000) + r;
    } else r = c->a + v + c->c;
    c->v = (c->a & 0x8000) == (v & 0x8000) && (v & 0x8000) != (r & 0x8000);
    if (c->d && r > 0x9fff) r += 0x6000;
    c->c = r > 0xffff;
    c->a = (uint16_t)r;
  }
  ce_zn(c, c->a, w8);
}
static inline void ce_sbc(Interp816 *c, uint16_t value, int w8) {
  if (w8) {
    const uint8_t v = (uint8_t)(value ^ 0xff); int r;
    if (c->d) { r = (c->a & 0xf) + (v & 0xf) + c->c; if (r < 0x10) r = (r - 0x6) & ((r - 0x6 < 0) ? 0xf : 0x1f); r = (c->a & 0xf0) + (v & 0xf0) + r; }
    else r = (c->a & 0xff) + v + c->c;
    c->v = (c->a & 0x80) == (v & 0x80) && (v & 0x80) != (r & 0x80);
    if (c->d && r < 0x100) r -= 0x60;
    c->c = r > 0xff;
    c->a = (uint16_t)((c->a & 0xff00) | (r & 0xff));
  } else {
    const uint16_t v = (uint16_t)(value ^ 0xffff); int r;
    if (c->d) {
      r = (c->a & 0xf) + (v & 0xf) + c->c; if (r < 0x10) r = (r - 0x6) & ((r - 0x6 < 0) ? 0xf : 0x1f);
      r = (c->a & 0xf0) + (v & 0xf0) + r; if (r < 0x100) r = (r - 0x60) & ((r - 0x60 < 0) ? 0xff : 0x1ff);
      r = (c->a & 0xf00) + (v & 0xf00) + r; if (r < 0x1000) r = (r - 0x600) & ((r - 0x600 < 0) ? 0xfff : 0x1fff);
      r = (c->a & 0xf000) + (v & 0xf000) + r;
    } else r = c->a + v + c->c;
    c->v = (c->a & 0x8000) == (v & 0x8000) && (v & 0x8000) != (r & 0x8000);
    if (c->d && r < 0x10000) r -= 0x6000;
    c->c = r > 0xffff;
    c->a = (uint16_t)r;
  }
  ce_zn(c, c->a, w8);
}

/* ---- read-modify-write on memory (interp816 asl/lsr/rol/ror/inc/dec/tsb/trb). `ew`: the behavior variant writes the old value back in the
 * internal cycle (the engine's rmw_e_internal row, emulation mode only: insn_rules.h ir_rmw_dummy_write); otherwise an internal cycle. ---- */
enum { CE_ASL, CE_LSR, CE_ROL, CE_ROR, CE_INC, CE_DEC, CE_TSB, CE_TRB };
static inline void ce_rmw(CeCtx *x, int op, uint32_t lo, uint32_t hi, int w8, int ew) {
  Interp816 *c = x->cpu;
  if (w8) {
    const uint8_t v = ce_rd(x, lo); int r = 0; int cy = c->c;
    switch (op) {   /* interp816 computes some results before and some after the internal cycle; none depends on it */
    case CE_ASL: r = v << 1; cy = (r & 0x100) != 0; break;
    case CE_LSR: cy = v & 1; r = v >> 1; break;
    case CE_ROL: r = (v << 1) | c->c; cy = (r & 0x100) != 0; break;
    case CE_ROR: cy = v & 1; r = (v >> 1) | (c->c << 7); break;
    case CE_INC: r = v + 1; break;
    case CE_DEC: r = v - 1; break;
    case CE_TSB: r = v | (c->a & 0xff); break;
    case CE_TRB: r = v & ~(c->a & 0xff); break;
    }
    if (ew) ce_wr(x, lo, v); else ce_idle(x);
    if (op == CE_TSB || op == CE_TRB) c->z = ((c->a & 0xff) & v) == 0;
    ce_wr(x, lo, (uint8_t)r);
    if (op != CE_TSB && op != CE_TRB) ce_zn(c, (uint32_t)r, 1);
    if (op <= CE_ROR) c->c = cy;
  } else {
    const uint16_t v = ce_rdw(x, lo, hi); int r = 0; int cy = c->c;
    switch (op) {
    case CE_ASL: r = v << 1; cy = (r & 0x10000) != 0; break;
    case CE_LSR: cy = v & 1; r = v >> 1; break;
    case CE_ROL: r = (v << 1) | c->c; cy = (r & 0x10000) != 0; break;
    case CE_ROR: cy = v & 1; r = (v >> 1) | (c->c << 15); break;
    case CE_INC: r = v + 1; break;
    case CE_DEC: r = v - 1; break;
    case CE_TSB: r = v | c->a; break;
    case CE_TRB: r = v & ~c->a; break;
    }
    ce_idle(x);
    if (op == CE_TSB || op == CE_TRB) c->z = (c->a & v) == 0;
    ce_wrw(x, lo, hi, (uint16_t)r, 1);
    if (op != CE_TSB && op != CE_TRB) ce_zn(c, (uint32_t)r, 0);
    if (op <= CE_ROR) c->c = cy;
  }
}
/* accumulator shifts and increments (no access) */
static inline void ce_rmw_a(Interp816 *c, int op, int w8) {
  if (w8) {
    const uint8_t v = (uint8_t)c->a; int r = 0;
    switch (op) {
    case CE_ASL: c->c = v & 0x80; r = v << 1; break;
    case CE_LSR: c->c = v & 1; r = (v >> 1) & 0x7f; break;
    case CE_ROL: r = (v << 1) | c->c; c->c = (r & 0x100) != 0; break;
    case CE_ROR: { const int cy = v & 1; r = ((v >> 1) & 0x7f) | (c->c << 7); c->c = cy; break; }
    case CE_INC: r = v + 1; break;
    case CE_DEC: r = v - 1; break;
    }
    c->a = (uint16_t)((c->a & 0xff00) | (r & 0xff));
  } else {
    const uint16_t v = c->a; int r = 0;
    switch (op) {
    case CE_ASL: c->c = v & 0x8000; r = v << 1; break;
    case CE_LSR: c->c = v & 1; r = v >> 1; break;
    case CE_ROL: r = (v << 1) | c->c; c->c = (r & 0x10000) != 0; break;
    case CE_ROR: { const int cy = v & 1; r = (v >> 1) | (c->c << 15); c->c = cy; break; }
    case CE_INC: r = v + 1; break;
    case CE_DEC: r = v - 1; break;
    }
    c->a = (uint16_t)r;
  }
  ce_zn(c, c->a, w8);
}
#endif
#endif

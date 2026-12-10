/*
 * interp816 vs bsnes (v115, wdc65816 core): bus sequence, addresses, written values and register effects.
 *
 * Every opcode runs in every mode (E, native M/X = 11, 10, 01, 00) on interp816 over a probe bus (random registers,
 * operands and memory), and the recorded sequence of reads, writes (with the byte written) and internal cycles plus the
 * resulting registers are compared against an expectation derived from bsnes's instruction behavior. The expectation is
 * kept as a per-opcode class table (addressing pattern + operation), not as bsnes code: the patterns are the documented
 * bus cycles, including bsnes's conditional internal cycles (DL != 0, index page cross or 16-bit index, E-mode branch
 * page cross), the E-mode stack and direct-page wrapping rules and the E-mode quirks of (dp,X), [dp] and PEI.
 *
 * Interrupt entry (IRQ, NMI, BRK, COP) and RTI are checked in both modes; so is the idle-to-read substitution of the
 * implied two-cycle opcodes when an interrupt becomes pending in their last cycle.
 *
 * Exit status 0 only when no departure is found. Each departure prints as: op mode: first difference.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include "interp816.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

static uint64_t rng_s = 0x1234567887654321ull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 16); }
static uint32_t rr(uint32_t lo, uint32_t hi) { return lo + rnd() % (hi - lo + 1u); }

enum { EV_R, EV_W, EV_I };
typedef struct { uint8_t t, v; uint32_t adr; } Ev;
#define MAXEV 64
typedef struct {
    Ev ev[MAXEV]; unsigned n;
    uint32_t seed, pc24; uint8_t code[4];
    uint32_t ovr_adr; uint8_t ovr_val; int ovr_on;   /* the byte read at ovr_adr is ovr_val */
    Interp816 *cpu; uint32_t pend_at; int pend_kind;   /* raise a request when the read at pend_at happens */
} Run;

static uint8_t mem_byte(uint32_t seed, uint32_t adr) {
    uint32_t h = (adr + seed) * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
    return (uint8_t)h;
}
static uint8_t mem_get(const Run *r, uint32_t adr) {
    adr &= 0xffffff;
    if (r->ovr_on && adr == r->ovr_adr) return r->ovr_val;
    if ((adr >> 16) == (r->pc24 >> 16) && ((adr - r->pc24) & 0xffffu) < 4u) return r->code[(adr - r->pc24) & 3u];
    return mem_byte(r->seed, adr);
}
static uint8_t run_read(void *m, uint32_t adr) {
    Run *r = m; adr &= 0xffffff;
    const uint8_t v = mem_get(r, adr);
    if (r->n < MAXEV) r->ev[r->n++] = (Ev){EV_R, v, adr};
    if (r->pend_kind && adr == r->pend_at) { if (r->pend_kind == 1) r->cpu->nmiWanted = true; else r->cpu->irqWanted = true; }
    return v;
}
static void run_write(void *m, uint32_t adr, uint8_t v) { Run *r = m; if (r->n < MAXEV) r->ev[r->n++] = (Ev){EV_W, v, adr & 0xffffff}; }
static void run_idle(void *m) { Run *r = m; if (r->n < MAXEV) r->ev[r->n++] = (Ev){EV_I, 0, 0}; }

/* ---------------------------------------------------------------- the expectation ("model") */
typedef struct { uint16_t a, x, y, sp, pc, dp; uint8_t k, db; bool c, z, v, n, i, d, xf, mf, e; } Rg;
static Rg R;
static const Run *CUR;
static Ev XP[MAXEV]; static unsigned XN;

static uint8_t xrd(uint32_t adr) { adr &= 0xffffff; const uint8_t v = mem_get(CUR, adr); if (XN < MAXEV) XP[XN++] = (Ev){EV_R, v, adr}; return v; }
static void xwr(uint32_t adr, uint8_t v) { if (XN < MAXEV) XP[XN++] = (Ev){EV_W, v, adr & 0xffffff}; }
static void xidle(void) { if (XN < MAXEV) XP[XN++] = (Ev){EV_I, 0, 0}; }

static uint8_t fetch(void) { return xrd(((uint32_t)R.k << 16) | R.pc++); }
static void idle2(void) { if (R.dp & 0xff) xidle(); }
static void idle4(uint16_t a, uint16_t b) { if (!R.xf || (a >> 8) != (b >> 8)) xidle(); }
static void idle6(uint16_t adr) { if (R.e && (R.pc >> 8) != (adr >> 8)) xidle(); }

static void push(uint8_t v) { xwr(R.sp, v); if (R.e) R.sp = (R.sp & 0xff00) | ((R.sp - 1) & 0xff); else R.sp--; }
static uint8_t pull(void) { if (R.e) R.sp = (R.sp & 0xff00) | ((R.sp + 1) & 0xff); else R.sp++; return xrd(R.sp); }
static void pushN(uint8_t v) { xwr(R.sp, v); R.sp--; }
static uint8_t pullN(void) { return xrd(++R.sp); }
static void fixE(void) { if (R.e) R.sp = (R.sp & 0xff) | 0x100; }

static uint8_t rdDirect(uint32_t a) { if (R.e && !(R.dp & 0xff)) return xrd(R.dp | (a & 0xff)); return xrd((R.dp + a) & 0xffff); }
static void wrDirect(uint32_t a, uint8_t v) { if (R.e && !(R.dp & 0xff)) { xwr(R.dp | (a & 0xff), v); return; } xwr((R.dp + a) & 0xffff, v); }
/* (dp,X) pointer byte: bsnes v115 wdc65816/memory.cpp:52-55 readDirect(U.l + X.w + off) (instructions-read.cpp:68-69): E-mode with D.l == 0 wraps in the page, every other
 * case (E-mode with D.l != 0 included) is the 16-bit sum D + operand + X + off */
static uint8_t rdDirectX(uint32_t a, uint32_t off) {
    return rdDirect(a + off);
}
static uint8_t rdDirectN(uint32_t a) { return xrd((R.dp + a) & 0xffff); }
static uint8_t rdBank(uint32_t a) { return xrd(((uint32_t)R.db << 16) + a); }
static void wrBank(uint32_t a, uint8_t v) { xwr(((uint32_t)R.db << 16) + a, v); }
static uint8_t rdStack(uint32_t a) { return xrd((R.sp + a) & 0xffff); }
static void wrStack(uint32_t a, uint8_t v) { xwr((R.sp + a) & 0xffff, v); }

static void set_zn(uint32_t v, bool wide) { if (wide) { R.z = (v & 0xffff) == 0; R.n = v & 0x8000; } else { R.z = (v & 0xff) == 0; R.n = v & 0x80; } }

/* operations on a value */
enum { O_ORA, O_AND, O_EOR, O_ADC, O_SBC, O_CMP, O_BIT, O_BITI, O_LDA, O_LDX, O_LDY, O_CPX, O_CPY,
       O_ASL, O_LSR, O_ROL, O_ROR, O_INC, O_DEC, O_TSB, O_TRB, O_STA, O_STX, O_STY, O_STZ, O_NONE };
static bool g_skip_regs;   /* decimal ADC/SBC: register results are not audited here */
static uint32_t do_read_op(int o, uint32_t val, bool wide) {
    const uint32_t mask = wide ? 0xffff : 0xff, top = wide ? 0x8000 : 0x80;
    const uint32_t A = wide ? R.a : (R.a & 0xff);
    uint32_t r;
    switch (o) {
    case O_ORA: r = A | val; R.a = wide ? r : (R.a & 0xff00) | r; set_zn(r, wide); break;
    case O_AND: r = A & val; R.a = wide ? r : (R.a & 0xff00) | r; set_zn(r, wide); break;
    case O_EOR: r = A ^ val; R.a = wide ? r : (R.a & 0xff00) | r; set_zn(r, wide); break;
    case O_LDA: R.a = wide ? val : (R.a & 0xff00) | val; set_zn(val, wide); break;
    case O_LDX: R.x = val; set_zn(val, wide); break;
    case O_LDY: R.y = val; set_zn(val, wide); break;
    case O_ADC: case O_SBC: {
        if (R.d) { g_skip_regs = true; break; }
        const uint32_t d = o == O_SBC ? (val ^ mask) : val;
        r = A + d + R.c;
        R.v = (~(A ^ d) & (A ^ r) & top) != 0;
        R.c = r > mask;
        R.a = wide ? (r & 0xffff) : (R.a & 0xff00) | (r & 0xff);
        set_zn(r, wide); break; }
    case O_CMP: case O_CPX: case O_CPY: {
        const uint32_t reg = o == O_CMP ? A : o == O_CPX ? (wide ? R.x : R.x & 0xff) : (wide ? R.y : R.y & 0xff);
        r = reg - val; R.c = reg >= val; set_zn(r, wide); break; }
    case O_BIT: R.z = (A & val) == 0; R.v = val & (top >> 1); R.n = val & top; break;
    case O_BITI: R.z = (A & val) == 0; break;
    default: break;
    }
    return 0;
}
static uint32_t do_modify(int o, uint32_t val, bool wide) {
    const uint32_t mask = wide ? 0xffff : 0xff, top = wide ? 0x8000 : 0x80;
    const uint32_t A = wide ? R.a : (R.a & 0xff);
    uint32_t r = val;
    switch (o) {
    case O_ASL: R.c = val & top; r = (val << 1) & mask; set_zn(r, wide); break;
    case O_LSR: R.c = val & 1; r = val >> 1; set_zn(r, wide); break;
    case O_ROL: { const bool c = R.c; R.c = val & top; r = ((val << 1) | c) & mask; set_zn(r, wide); break; }
    case O_ROR: { const bool c = R.c; R.c = val & 1; r = (val >> 1) | (c ? top : 0); set_zn(r, wide); break; }
    case O_INC: r = (val + 1) & mask; set_zn(r, wide); break;
    case O_DEC: r = (val - 1) & mask; set_zn(r, wide); break;
    case O_TSB: R.z = (A & val) == 0; r = val | A; break;
    case O_TRB: R.z = (A & val) == 0; r = val & ~A; break;
    default: break;
    }
    return r;
}
static uint32_t store_val(int o) {
    switch (o) { case O_STA: return R.a; case O_STX: return R.x; case O_STY: return R.y; default: return 0; }
}

/* Addressing patterns. */
enum { A_IMM, A_ABS, A_ABX, A_ABY, A_LONG, A_LONGX, A_DP, A_DPX, A_DPY, A_IDP, A_IDX, A_IDY, A_ILP, A_ILY, A_SR, A_ISY };
typedef enum { K_READ, K_WRITE, K_MODIFY } Kind;

/* One memory instruction: operand width `wide`, addressing mode `am`, operation `o`. */
static void mem_insn(int am, Kind kind, int o, bool wide) {
    const unsigned w = wide ? 2 : 1;
    uint32_t U = 0, V = 0, P = 0;   /* U: direct offset; V: absolute/long; P: pointer */
    uint32_t I = 0;                 /* index */
    uint32_t base = 0;              /* the address base (before the byte offset) */
    int space = 0;                  /* 0 bank, 1 long, 2 direct, 3 stack, 4 direct (X wrap handled in pointer fetch) */
    switch (am) {
    case A_IMM: {
        uint32_t val = fetch(); if (wide) val |= (uint32_t)fetch() << 8;
        do_read_op(o, val, wide); return; }
    case A_ABS: V = fetch(); V |= (uint32_t)fetch() << 8; base = V; space = 0; break;
    case A_ABX: case A_ABY:
        V = fetch(); V |= (uint32_t)fetch() << 8; I = am == A_ABX ? R.x : R.y;
        if (kind == K_READ) idle4((uint16_t)V, (uint16_t)(V + I)); else xidle();
        base = V + I; space = 0; break;
    case A_LONG: case A_LONGX:
        V = fetch(); V |= (uint32_t)fetch() << 8; V |= (uint32_t)fetch() << 16; I = am == A_LONGX ? R.x : 0;
        base = V + I; space = 1; break;
    case A_DP: U = fetch(); idle2(); base = U; space = 2; break;
    case A_DPX: case A_DPY: U = fetch(); idle2(); xidle(); I = am == A_DPX ? R.x : R.y; base = U + I; space = 2; break;
    case A_IDP: U = fetch(); idle2(); P = rdDirect(U + 0); P |= (uint32_t)rdDirect(U + 1) << 8; base = P; space = 0; break;
    case A_IDX: U = fetch(); idle2(); xidle(); P = rdDirectX(U + R.x, 0); P |= (uint32_t)rdDirectX(U + R.x, 1) << 8; base = P; space = 0; break;
    case A_IDY: U = fetch(); idle2(); P = rdDirect(U + 0); P |= (uint32_t)rdDirect(U + 1) << 8;
        if (kind == K_READ) idle4((uint16_t)P, (uint16_t)(P + R.y)); else xidle();
        base = P + R.y; space = 0; break;
    case A_ILP: case A_ILY:
        U = fetch(); idle2(); P = rdDirectN(U + 0); P |= (uint32_t)rdDirectN(U + 1) << 8; P |= (uint32_t)rdDirectN(U + 2) << 16;
        base = P + (am == A_ILY ? R.y : 0); space = 1; break;
    case A_SR: U = fetch(); xidle(); base = U; space = 3; break;
    case A_ISY: U = fetch(); xidle(); P = rdStack(U + 0); P |= (uint32_t)rdStack(U + 1) << 8; xidle(); base = P + R.y; space = 0; break;
    }
    uint32_t val = 0;
#define RD(n) (space == 0 ? rdBank(base + (n)) : space == 1 ? xrd(base + (n)) : space == 2 ? rdDirect(base + (n)) : rdStack(base + (n)))
#define WR(n, v) do { if (space == 0) wrBank(base + (n), (v)); else if (space == 1) xwr(base + (n), (v)); \
                      else if (space == 2) wrDirect(base + (n), (v)); else wrStack(base + (n), (v)); } while (0)
    if (kind == K_WRITE) {
        const uint32_t sv = store_val(o);
        WR(0, sv & 0xff);
        if (w == 2) WR(1, (sv >> 8) & 0xff);
        return;
    }
    val = RD(0);
    if (w == 2) val |= (uint32_t)RD(1) << 8;
    if (kind == K_READ) { do_read_op(o, val, wide); return; }
    xidle();
    const uint32_t r = do_modify(o, val, wide);
    if (w == 2) { WR(1, r >> 8); WR(0, r & 0xff); } else WR(0, r);
#undef RD
#undef WR
}

/* ---------------------------------------------------------------- opcode classes */
typedef enum {
    C_MEMR, C_MEMW, C_MEMM, C_IMPIRQ, C_BRANCH, C_SPECIAL
} Cls;
typedef struct { Cls cls; int am; int o; bool xw; } Desc;   /* xw: the width follows X (else M) */

static const int alu_ops[8] = {O_ORA, O_AND, O_EOR, O_ADC, O_STA, O_LDA, O_CMP, O_SBC};
static const int alu_am[32] = {[0x01]=A_IDX, [0x03]=A_SR, [0x05]=A_DP, [0x07]=A_ILP, [0x09]=A_IMM, [0x0d]=A_ABS, [0x0f]=A_LONG,
    [0x11]=A_IDY, [0x12]=A_IDP, [0x13]=A_ISY, [0x15]=A_DPX, [0x17]=A_ILY, [0x19]=A_ABY, [0x1d]=A_ABX, [0x1f]=A_LONGX};
static const bool alu_has[32] = {[0x01]=1,[0x03]=1,[0x05]=1,[0x07]=1,[0x09]=1,[0x0d]=1,[0x0f]=1,[0x11]=1,[0x12]=1,[0x13]=1,[0x15]=1,[0x17]=1,[0x19]=1,[0x1d]=1,[0x1f]=1};

static bool classify(uint8_t op, Desc *d) {
    memset(d, 0, sizeof *d);
    if ((op & 3) == 1 || (op & 3) == 3 || op == 0x12 || op == 0x32 || op == 0x52 || op == 0x72 || op == 0x92 || op == 0xb2 || op == 0xd2 || op == 0xf2) {
        const unsigned lo = op & 0x1f;
        if (alu_has[lo] && !(op == 0x89)) {
            const int o = alu_ops[op >> 5];
            if (o == O_STA) { if (lo == 0x09) return false; d->cls = C_MEMW; } else d->cls = C_MEMR;
            d->am = alu_am[lo]; d->o = o; return true;
        }
    }
    switch (op) {
    /* BIT */
    case 0x24: *d = (Desc){C_MEMR, A_DP, O_BIT, 0}; return true;
    case 0x2c: *d = (Desc){C_MEMR, A_ABS, O_BIT, 0}; return true;
    case 0x34: *d = (Desc){C_MEMR, A_DPX, O_BIT, 0}; return true;
    case 0x3c: *d = (Desc){C_MEMR, A_ABX, O_BIT, 0}; return true;
    case 0x89: *d = (Desc){C_MEMR, A_IMM, O_BITI, 0}; return true;
    /* LDX LDY CPX CPY */
    case 0xa0: *d = (Desc){C_MEMR, A_IMM, O_LDY, 1}; return true;
    case 0xa4: *d = (Desc){C_MEMR, A_DP, O_LDY, 1}; return true;
    case 0xac: *d = (Desc){C_MEMR, A_ABS, O_LDY, 1}; return true;
    case 0xb4: *d = (Desc){C_MEMR, A_DPX, O_LDY, 1}; return true;
    case 0xbc: *d = (Desc){C_MEMR, A_ABX, O_LDY, 1}; return true;
    case 0xa2: *d = (Desc){C_MEMR, A_IMM, O_LDX, 1}; return true;
    case 0xa6: *d = (Desc){C_MEMR, A_DP, O_LDX, 1}; return true;
    case 0xae: *d = (Desc){C_MEMR, A_ABS, O_LDX, 1}; return true;
    case 0xb6: *d = (Desc){C_MEMR, A_DPY, O_LDX, 1}; return true;
    case 0xbe: *d = (Desc){C_MEMR, A_ABY, O_LDX, 1}; return true;
    case 0xe0: *d = (Desc){C_MEMR, A_IMM, O_CPX, 1}; return true;
    case 0xe4: *d = (Desc){C_MEMR, A_DP, O_CPX, 1}; return true;
    case 0xec: *d = (Desc){C_MEMR, A_ABS, O_CPX, 1}; return true;
    case 0xc0: *d = (Desc){C_MEMR, A_IMM, O_CPY, 1}; return true;
    case 0xc4: *d = (Desc){C_MEMR, A_DP, O_CPY, 1}; return true;
    case 0xcc: *d = (Desc){C_MEMR, A_ABS, O_CPY, 1}; return true;
    /* STX STY STZ */
    case 0x84: *d = (Desc){C_MEMW, A_DP, O_STY, 1}; return true;
    case 0x8c: *d = (Desc){C_MEMW, A_ABS, O_STY, 1}; return true;
    case 0x94: *d = (Desc){C_MEMW, A_DPX, O_STY, 1}; return true;
    case 0x86: *d = (Desc){C_MEMW, A_DP, O_STX, 1}; return true;
    case 0x8e: *d = (Desc){C_MEMW, A_ABS, O_STX, 1}; return true;
    case 0x96: *d = (Desc){C_MEMW, A_DPY, O_STX, 1}; return true;
    case 0x64: *d = (Desc){C_MEMW, A_DP, O_STZ, 0}; return true;
    case 0x74: *d = (Desc){C_MEMW, A_DPX, O_STZ, 0}; return true;
    case 0x9c: *d = (Desc){C_MEMW, A_ABS, O_STZ, 0}; return true;
    case 0x9e: *d = (Desc){C_MEMW, A_ABX, O_STZ, 0}; return true;
    /* RMW */
    case 0x04: *d = (Desc){C_MEMM, A_DP, O_TSB, 0}; return true;
    case 0x0c: *d = (Desc){C_MEMM, A_ABS, O_TSB, 0}; return true;
    case 0x14: *d = (Desc){C_MEMM, A_DP, O_TRB, 0}; return true;
    case 0x1c: *d = (Desc){C_MEMM, A_ABS, O_TRB, 0}; return true;
    case 0x06: case 0x16: case 0x0e: case 0x1e: case 0x26: case 0x36: case 0x2e: case 0x3e:
    case 0x46: case 0x56: case 0x4e: case 0x5e: case 0x66: case 0x76: case 0x6e: case 0x7e:
    case 0xc6: case 0xd6: case 0xce: case 0xde: case 0xe6: case 0xf6: case 0xee: case 0xfe: {
        static const int ops[8] = {O_ASL, O_ROL, O_LSR, O_ROR, 0, 0, O_DEC, O_INC};
        const int o = ops[op >> 5];
        const unsigned lo = op & 0x1f;
        d->cls = C_MEMM; d->o = o; d->am = lo == 0x06 ? A_DP : lo == 0x16 ? A_DPX : lo == 0x0e ? A_ABS : A_ABX; return true; }
    /* branches */
    case 0x10: case 0x30: case 0x50: case 0x70: case 0x80: case 0x90: case 0xb0: case 0xd0: case 0xf0: d->cls = C_BRANCH; return true;
    /* implied with idleIRQ */
    case 0x18: case 0x38: case 0x58: case 0x78: case 0xb8: case 0xd8: case 0xf8:
    case 0xaa: case 0xa8: case 0x8a: case 0x9b: case 0x98: case 0xbb: case 0x5b: case 0x1b: case 0x7b: case 0x3b: case 0xba: case 0x9a:
    case 0x1a: case 0x3a: case 0xe8: case 0xc8: case 0xca: case 0x88: case 0x0a: case 0x4a: case 0x2a: case 0x6a: case 0xea: case 0xfb:
        d->cls = C_IMPIRQ; return true;
    default: d->cls = C_SPECIAL; return true;
    }
}

static void model_implied(uint8_t op) {
    /* the opcode's own work after the (idle or substituted read) cycle */
    const bool xwide = !R.xf, mwide = !R.mf;
    switch (op) {
    case 0x18: R.c = 0; break; case 0x38: R.c = 1; break; case 0x58: R.i = 0; break; case 0x78: R.i = 1; break;
    case 0xb8: R.v = 0; break; case 0xd8: R.d = 0; break; case 0xf8: R.d = 1; break;
    case 0xaa: if (R.xf) R.x = (R.x & 0xff00) | (R.a & 0xff); else R.x = R.a; set_zn(R.x, xwide); break;   /* TAX */
    case 0xa8: if (R.xf) R.y = (R.y & 0xff00) | (R.a & 0xff); else R.y = R.a; set_zn(R.y, xwide); break;   /* TAY */
    case 0x8a: if (R.mf) R.a = (R.a & 0xff00) | (R.x & 0xff); else R.a = R.x; set_zn(R.a, mwide); break;   /* TXA */
    case 0x98: if (R.mf) R.a = (R.a & 0xff00) | (R.y & 0xff); else R.a = R.y; set_zn(R.a, mwide); break;   /* TYA */
    case 0x9b: if (R.xf) R.y = (R.y & 0xff00) | (R.x & 0xff); else R.y = R.x; set_zn(R.y, xwide); break;   /* TXY */
    case 0xbb: if (R.xf) R.x = (R.x & 0xff00) | (R.y & 0xff); else R.x = R.y; set_zn(R.x, xwide); break;   /* TYX */
    case 0x5b: R.dp = R.a; set_zn(R.dp, true); break;
    case 0x7b: R.a = R.dp; set_zn(R.a, true); break;
    case 0x1b: R.sp = R.a; fixE(); break;
    case 0x3b: R.a = R.sp; set_zn(R.a, true); break;
    case 0xba: if (R.xf) R.x = (R.x & 0xff00) | (R.sp & 0xff); else R.x = R.sp; set_zn(R.x, xwide); break;
    case 0x9a: if (R.e) R.sp = (R.sp & 0xff00) | (R.x & 0xff); else R.sp = R.x; break;
    case 0x1a: R.a = mwide ? R.a + 1 : (R.a & 0xff00) | ((R.a + 1) & 0xff); set_zn(R.a, mwide); break;
    case 0x3a: R.a = mwide ? R.a - 1 : (R.a & 0xff00) | ((R.a - 1) & 0xff); set_zn(R.a, mwide); break;
    case 0xe8: R.x = xwide ? R.x + 1 : (R.x & 0xff00) | ((R.x + 1) & 0xff); set_zn(R.x, xwide); break;
    case 0xc8: R.y = xwide ? R.y + 1 : (R.y & 0xff00) | ((R.y + 1) & 0xff); set_zn(R.y, xwide); break;
    case 0xca: R.x = xwide ? R.x - 1 : (R.x & 0xff00) | ((R.x - 1) & 0xff); set_zn(R.x, xwide); break;
    case 0x88: R.y = xwide ? R.y - 1 : (R.y & 0xff00) | ((R.y - 1) & 0xff); set_zn(R.y, xwide); break;
    case 0x0a: case 0x4a: case 0x2a: case 0x6a: {
        static const int ops[4] = {O_ASL, O_LSR, O_ROL, O_ROR};
        const int o = ops[op >> 6 | ((op >> 5) & 1)];   /* 0a asl, 4a lsr, 2a rol, 6a ror */
        const int oo = op == 0x0a ? O_ASL : op == 0x4a ? O_LSR : op == 0x2a ? O_ROL : O_ROR; (void)o;
        const uint32_t v = mwide ? R.a : (R.a & 0xff);
        const uint32_t r = do_modify(oo, v, mwide);
        R.a = mwide ? r : (R.a & 0xff00) | r; break; }
    case 0xea: break;
    case 0xfb: {
        const bool t = R.c; R.c = R.e; R.e = t;
        if (R.e) { R.xf = R.mf = 1; R.x &= 0xff; R.y &= 0xff; R.sp = (R.sp & 0xff) | 0x100; }
        break; }
    }
}


static void model_special(uint8_t op) {
    const bool mw = !R.mf, xw = !R.xf;
    uint32_t U, V, W, T;
    switch (op) {
    case 0x00: case 0x02: {   /* BRK COP */
        fetch();
        if (!R.e) push(R.k);
        push(R.pc >> 8); push(R.pc & 0xff);
        {   uint8_t p = R.n << 7 | R.v << 6 | R.mf << 5 | R.xf << 4 | R.d << 3 | R.i << 2 | R.z << 1 | R.c; push(p); }
        R.i = 1; R.d = 0;
        const uint32_t vec = op == 0x00 ? (R.e ? 0xfffe : 0xffe6) : (R.e ? 0xfff4 : 0xffe4);
        uint16_t lo = xrd(vec); lo |= (uint16_t)xrd(vec + 1) << 8; R.pc = lo; R.k = 0;
        break; }
    case 0x08: xidle(); push(R.n << 7 | R.v << 6 | R.mf << 5 | R.xf << 4 | R.d << 3 | R.i << 2 | R.z << 1 | R.c); break;
    case 0x0b: xidle(); pushN(R.dp >> 8); pushN(R.dp & 0xff); fixE(); break;
    case 0x20: U = fetch(); U |= (uint32_t)fetch() << 8; xidle(); { uint16_t r = R.pc - 1; push(r >> 8); push(r & 0xff); } R.pc = U; break;
    case 0x22: V = fetch(); V |= (uint32_t)fetch() << 8; pushN(R.k); xidle(); V |= (uint32_t)fetch() << 16;
        { uint16_t r = R.pc - 1; pushN(r >> 8); pushN(r & 0xff); } R.pc = V & 0xffff; R.k = V >> 16; fixE(); break;
    case 0x28: xidle(); xidle(); { uint8_t p = pull();
        R.n = p & 0x80; R.v = p & 0x40; R.mf = p & 0x20; R.xf = p & 0x10; R.d = p & 8; R.i = p & 4; R.z = p & 2; R.c = p & 1;
        if (R.e) { R.xf = 1; R.mf = 1; }
        if (R.xf) { R.x &= 0xff; R.y &= 0xff; } } break;
    case 0x2b: xidle(); xidle(); R.dp = pullN(); R.dp |= (uint16_t)pullN() << 8; set_zn(R.dp, true); fixE(); break;
    case 0x40: xidle(); xidle(); { uint8_t p = pull();
        R.n = p & 0x80; R.v = p & 0x40; R.mf = p & 0x20; R.xf = p & 0x10; R.d = p & 8; R.i = p & 4; R.z = p & 2; R.c = p & 1;
        if (R.e) { R.xf = 1; R.mf = 1; }
        if (R.xf) { R.x &= 0xff; R.y &= 0xff; } }
        R.pc = pull(); if (R.e) { R.pc |= (uint16_t)pull() << 8; } else { R.pc |= (uint16_t)pull() << 8; R.k = pull(); } break;
    case 0x42: fetch(); break;
    case 0x44: case 0x54: {
        const int adj = op == 0x44 ? -1 : 1;
        U = fetch(); V = fetch(); R.db = U;
        W = xrd((V << 16) | R.x); xwr((U << 16) | R.y, W); xidle();
        if (R.xf) { R.x = (R.x & 0xff00) | ((R.x + adj) & 0xff); R.y = (R.y & 0xff00) | ((R.y + adj) & 0xff); } else { R.x += adj; R.y += adj; }
        xidle();
        if (R.a--) R.pc -= 3;
        break; }
    case 0x48: xidle(); if (mw) push(R.a >> 8); push(R.a & 0xff); break;
    case 0x5a: xidle(); if (xw) push(R.y >> 8); push(R.y & 0xff); break;
    case 0xda: xidle(); if (xw) push(R.x >> 8); push(R.x & 0xff); break;
    case 0x4b: xidle(); push(R.k); break;
    case 0x8b: xidle(); push(R.db); break;
    case 0x4c: U = fetch(); U |= (uint32_t)fetch() << 8; R.pc = U; break;
    case 0x5c: V = fetch(); V |= (uint32_t)fetch() << 8; V |= (uint32_t)fetch() << 16; R.pc = V; R.k = V >> 16; break;
    case 0x60: xidle(); xidle(); W = pull(); W |= (uint32_t)pull() << 8; xidle(); R.pc = W + 1; break;
    case 0x6b: xidle(); xidle(); V = pullN(); V |= (uint32_t)pullN() << 8; V |= (uint32_t)pullN() << 16; R.pc = V + 1; R.k = V >> 16; fixE(); break;
    case 0x62: V = fetch(); V |= (uint32_t)fetch() << 8; xidle(); W = (uint16_t)(R.pc + (int16_t)V); pushN(W >> 8); pushN(W & 0xff); fixE(); break;
    case 0x68: xidle(); xidle(); if (mw) { R.a = pull() | (uint16_t)pull() << 8; set_zn(R.a, true); } else { R.a = (R.a & 0xff00) | pull(); set_zn(R.a, false); } break;
    case 0x7a: xidle(); xidle(); if (xw) { R.y = pull() | (uint16_t)pull() << 8; set_zn(R.y, true); } else { R.y = pull(); set_zn(R.y, false); } break;
    case 0xfa: xidle(); xidle(); if (xw) { R.x = pull() | (uint16_t)pull() << 8; set_zn(R.x, true); } else { R.x = pull(); set_zn(R.x, false); } break;
    case 0xab: xidle(); xidle(); R.db = pullN(); set_zn(R.db, false); fixE(); break;
    case 0x6c: V = fetch(); V |= (uint32_t)fetch() << 8; W = xrd((uint16_t)V); W |= (uint32_t)xrd((uint16_t)(V + 1)) << 8; R.pc = W; break;
    case 0x7c: V = fetch(); V |= (uint32_t)fetch() << 8; xidle();
        W = xrd(((uint32_t)R.k << 16) | (uint16_t)(V + R.x)); W |= (uint32_t)xrd(((uint32_t)R.k << 16) | (uint16_t)(V + R.x + 1)) << 8; R.pc = W; break;
    case 0xdc: U = fetch(); U |= (uint32_t)fetch() << 8;
        V = xrd((uint16_t)U); V |= (uint32_t)xrd((uint16_t)(U + 1)) << 8; V |= (uint32_t)xrd((uint16_t)(U + 2)) << 16; R.pc = V; R.k = V >> 16; break;
    case 0xfc: V = fetch(); pushN(R.pc >> 8); pushN(R.pc & 0xff); V |= (uint32_t)fetch() << 8; xidle();
        W = xrd(((uint32_t)R.k << 16) | (uint16_t)(V + R.x)); W |= (uint32_t)xrd(((uint32_t)R.k << 16) | (uint16_t)(V + R.x + 1)) << 8; R.pc = W; fixE(); break;
    case 0x82: U = fetch(); U |= (uint32_t)fetch() << 8; xidle(); R.pc = (uint16_t)(R.pc + (int16_t)U); break;
    case 0xc2: case 0xe2: {
        W = fetch(); xidle();
        uint8_t p = R.n << 7 | R.v << 6 | R.mf << 5 | R.xf << 4 | R.d << 3 | R.i << 2 | R.z << 1 | R.c;
        p = op == 0xc2 ? (p & ~W) : (p | W);
        R.n = p & 0x80; R.v = p & 0x40; R.mf = p & 0x20; R.xf = p & 0x10; R.d = p & 8; R.i = p & 4; R.z = p & 2; R.c = p & 1;
        if (R.e) { R.xf = 1; R.mf = 1; }
        if (R.xf) { R.x &= 0xff; R.y &= 0xff; }
        break; }
    case 0xd4: U = fetch(); idle2(); W = rdDirectN(U); W |= (uint32_t)rdDirectN(U + 1) << 8; pushN(W >> 8); pushN(W & 0xff); fixE(); break;
    case 0xf4: W = fetch(); W |= (uint32_t)fetch() << 8; pushN(W >> 8); pushN(W & 0xff); fixE(); break;
    case 0xeb: xidle(); xidle(); R.a = (R.a >> 8) | (R.a << 8); set_zn(R.a & 0xff, false); break;
    case 0xcb: case 0xdb: (void)T; break;   /* handled by the caller */
    default: break;
    }
}

static void model_branch(uint8_t op) {
    bool take;
    switch (op) {
    case 0x10: take = !R.n; break; case 0x30: take = R.n; break; case 0x50: take = !R.v; break; case 0x70: take = R.v; break;
    case 0x80: take = true; break; case 0x90: take = !R.c; break; case 0xb0: take = R.c; break; case 0xd0: take = !R.z; break;
    default: take = R.z; break;
    }
    const uint8_t u = fetch();
    if (!take) return;
    const uint16_t t = (uint16_t)(R.pc + (int8_t)u);
    idle6(t); xidle();
    R.pc = t;
}

/* ---------------------------------------------------------------- compare */
static const char *mode_name[5] = {"E", "N11", "N10", "N01", "N00"};
static unsigned g_dep, g_checks;
static unsigned g_dep_by_op[260][5];
static char g_first[260][5][400];

/* Departures are grouped; a group listed as known is reported but does not fail the run, and fails it when it stops
 * occurring (the entry then has to be removed). A fix commit removes its group's entry. */
enum { CAT_OTHER, CAT_BRANCH_XPAGE, CAT_IDX_E_QUIRK, CAT_INTERRUPT, CAT_IDLEIRQ, CAT_INT_PRE, CAT_SEICLI, CAT_COUNT };
static const char *cat_name[CAT_COUNT] = {"unclassified", "E-mode taken branch across a page", "E-mode (dp,X) pointer carry out of the page",
                                          "IRQ/NMI entry", "pending interrupt turns the last internal cycle into a read",
                                          "IRQ/NMI entry starts with read(PC) and an internal cycle",
                                          "SEI/CLI/PLP/REP/SEP: an IRQ pending in the last cycle is taken by the I flag from before the instruction"};
static const bool cat_known[CAT_COUNT] = {
    [CAT_OTHER] = false,   /* no departure is known: every one fails the run */
};
static unsigned g_cat_n[CAT_COUNT];
static int g_ctx_idleirq, g_ctx_seicli;

static int category(unsigned op, unsigned mode) {
    if (g_ctx_seicli) return CAT_SEICLI;
    if (g_ctx_idleirq) return CAT_IDLEIRQ;
    if (op == 258) return CAT_INT_PRE;
    if (op >= 256) return CAT_INTERRUPT;
    if (mode == 0) {
        switch (op) {
        case 0x10: case 0x30: case 0x50: case 0x70: case 0x80: case 0x90: case 0xb0: case 0xd0: case 0xf0: return CAT_BRANCH_XPAGE;
        case 0x01: case 0x21: case 0x41: case 0x61: case 0x81: case 0xa1: case 0xc1: case 0xe1: return CAT_IDX_E_QUIRK;
        default: break;
        }
    }
    return CAT_OTHER;
}

static void depart(unsigned op, unsigned mode, const char *fmt, ...) {
    g_dep++;
    g_cat_n[category(op, mode)]++;
    if (g_dep_by_op[op][mode]++ == 0) {
        va_list ap; va_start(ap, fmt); vsnprintf(g_first[op][mode], sizeof g_first[op][mode], fmt, ap); va_end(ap);
    }
}

static const char *ev_str(const Ev *e, char *b) {
    if (e->t == EV_I) snprintf(b, 24, "I");
    else snprintf(b, 24, "%c%06x%s%02x", e->t == EV_R ? 'R' : 'W', e->adr, e->t == EV_W ? "=" : ":", e->v);
    return b;
}
static void seq_str(const Ev *ev, unsigned n, char *out, size_t cap) {
    out[0] = 0; char b[24];
    for (unsigned i = 0; i < n; i++) { size_t l = strlen(out); if (l + 26 > cap) break; snprintf(out + l, cap - l, "%s%s", i ? " " : "", ev_str(&ev[i], b)); }
}

static void load_state(Interp816 *cpu, unsigned mode, uint16_t pc16, uint8_t bank) {
    const bool e = mode == 0, m = mode <= 2, x = mode == 1 || mode == 3 || mode == 0;
    cpu->e = e; cpu->mf = m; cpu->xf = x;
    cpu->a = (uint16_t)rnd();
    const unsigned xmax = (rnd() % 3 == 0) ? 4 : (rnd() % 2) ? 0x100 : 0x400;
    cpu->x = (uint16_t)(rnd() % xmax); cpu->y = (uint16_t)(rnd() % xmax);
    if (rnd() % 8 == 0) { cpu->x = (uint16_t)rnd(); cpu->y = (uint16_t)rnd(); }
    if (x) { cpu->x &= 0xff; cpu->y &= 0xff; }
    uint16_t dp = (uint16_t)rr(0x4000, 0x7eff);
    switch (rnd() % 4) { case 0: dp = (uint16_t)(dp & 0xff00); break; case 1: dp = (uint16_t)((dp & 0xff00) | rr(1, 255)); break;
                         case 2: dp = (uint16_t)(0xff00 | rr(0, 255)); break; default: break; }
    cpu->dp = dp;
    cpu->sp = e ? (uint16_t)(0x100 | ((rnd() % 4 == 0) ? rr(0, 3) : (rnd() % 4 == 0) ? rr(0xfd, 0xff) : rr(0x10, 0xef))) : (uint16_t)rr(0x200, 0x1f00);
    if (!e && rnd() % 6 == 0) cpu->sp = (uint16_t)rr(0, 4);
    cpu->db = (uint8_t)rr(0x10, 0x7e);
    cpu->k = bank; cpu->pc = pc16;
    cpu->n = rnd() & 1; cpu->v = rnd() & 1; cpu->z = rnd() & 1; cpu->c = rnd() & 1; cpu->d = rnd() & 1; cpu->i = rnd() & 1;
    cpu->irqWanted = cpu->nmiWanted = false; cpu->waiting = cpu->stopped = false;
}
static void to_model(const Interp816 *c) {
    R = (Rg){c->a, c->x, c->y, c->sp, c->pc, c->dp, c->k, c->db, c->c, c->z, c->v, c->n, c->i, c->d, c->xf, c->mf, c->e};
}
static bool regs_equal(const Interp816 *c, char *why, size_t cap) {
#define CMP(f, fmt) if ((c->f) != (R.f)) { snprintf(why, cap, #f " interp " fmt " bsnes " fmt, (unsigned)(c->f), (unsigned)(R.f)); return false; }
    CMP(a, "%04x") CMP(x, "%04x") CMP(y, "%04x") CMP(sp, "%04x") CMP(pc, "%04x") CMP(dp, "%04x") CMP(k, "%02x") CMP(db, "%02x")
    CMP(c, "%u") CMP(z, "%u") CMP(v, "%u") CMP(n, "%u") CMP(i, "%u") CMP(d, "%u") CMP(xf, "%u") CMP(mf, "%u") CMP(e, "%u")
#undef CMP
    return true;
}

static void compare(unsigned op, unsigned mode, const Run *r, int used, const Interp816 *cpu, bool check_regs, bool check_cycles) {
    g_checks++;
    char why[200], a[900], b[900];
    unsigned i = 0;
    bool same = r->n == XN;
    for (; same && i < XN; i++) {
        const Ev *p = &r->ev[i], *q = &XP[i];
        if (p->t != q->t || (p->t != EV_I && p->adr != q->adr) || (p->t == EV_W && p->v != q->v)) { same = false; break; }
    }
    if (!same) {
        seq_str(r->ev, r->n, a, sizeof a); seq_str(XP, XN, b, sizeof b);
        depart(op, mode, "bus: interp [%s] bsnes [%s]", a, b);
        return;
    }
    if (check_cycles && (unsigned)used != r->n) { depart(op, mode, "cyclesUsed %d but %u bus cycles", used, r->n); return; }
    if (check_regs && !g_skip_regs && !regs_equal(cpu, why, sizeof why)) depart(op, mode, "regs: %s", why);
}

static Interp816 *new_cpu(Run *r) {
    Interp816 *cpu = interp816_init(r, run_read, run_write);
    cpu->idle = run_idle; cpu->brkHookEnabled = false;
    return cpu;
}

static void run_opcode(unsigned op, unsigned mode, Interp816 *cpu, bool force_dl_branch) {
    (void)force_dl_branch;
    Run r; memset(&r, 0, sizeof r);
    const uint16_t pc16 = (rnd() % 6 == 0) ? (uint16_t)rr(0xfff0, 0xffff) : (rnd() % 3 == 0) ? (uint16_t)rr(0xc0f0, 0xc0ff) : (uint16_t)rr(0xc000, 0xc0ef);
    r.pc24 = (0x80u << 16) | pc16; r.seed = rnd();
    r.code[0] = (uint8_t)op; r.code[1] = (uint8_t)rnd(); r.code[2] = (uint8_t)rnd(); r.code[3] = (uint8_t)rnd();
    if (rnd() & 1) { r.code[1] = (uint8_t)rr(0x10, 0x7e); r.code[2] = (uint8_t)rr(0x20, 0x7f); }
    cpu->mem = &r;
    load_state(cpu, mode, pc16, 0x80);
    Desc d; classify((uint8_t)op, &d);
    /* Make a branch take about half the time. */
    to_model(cpu);
    CUR = &r; XN = 0; g_skip_regs = false;
    bool check_regs = true, check_cycles = true;
    /* the expectation */
    fetch();
    switch (d.cls) {
    case C_MEMR: case C_MEMW: case C_MEMM: {
        const bool wide = d.xw ? !R.xf : !R.mf;
        if (d.o == O_STZ) { /* STZ stores zero */ }
        if (d.cls == C_MEMW && d.o == O_STZ) { /* handled via store_val() == 0 */ }
        mem_insn(d.am, d.cls == C_MEMR ? K_READ : d.cls == C_MEMW ? K_WRITE : K_MODIFY, d.o, wide);
        break; }
    case C_IMPIRQ: xidle(); model_implied((uint8_t)op); break;
    case C_BRANCH: model_branch((uint8_t)op); break;
    default:
        if (op == 0xcb || op == 0xdb) { check_regs = false; check_cycles = false; xidle(); xidle(); }
        else model_special((uint8_t)op);
        break;
    }
    /* ADC/SBC decimal: flagged by do_read_op */
    const int used = interp816_replayOpcode(cpu);
    if (op == 0xcb || op == 0xdb) {
        /* WAI/STP: the wait loop is an event; only the opcode fetch and the two cycles after it are compared. */
        if (r.n != XN) { depart(op, mode, "bus count interp %u bsnes-start %u", r.n, XN); return; }
        compare(op, mode, &r, used, cpu, false, false);
        return;
    }
    compare(op, mode, &r, used, cpu, check_regs, check_cycles);
}

/* ---------------------------------------------------------------- interrupts */
static uint8_t pack_p(const Rg *g) { return g->n << 7 | g->v << 6 | g->mf << 5 | g->xf << 4 | g->d << 3 | g->i << 2 | g->z << 1 | g->c; }

/* IRQ/NMI entry as bsnes does it: read PC, idle, [PB when native], PC high, PC low, P (B clear in E mode), vector. */
static void interrupt_case(bool nmi, unsigned mode) {
    Run r; memset(&r, 0, sizeof r);
    Interp816 *cpu = new_cpu(&r);
    const uint16_t pc16 = (uint16_t)rr(0xc000, 0xc0ef);
    r.pc24 = (0x80u << 16) | pc16; r.seed = rnd();
    for (unsigned t = 0; t < 8; t++) {
        memset(r.ev, 0, sizeof r.ev); r.n = 0;
        load_state(cpu, mode, pc16, 0x80);
        cpu->i = false;
        if (nmi) cpu->nmiWanted = true; else cpu->irqWanted = true;
        to_model(cpu); CUR = &r; XN = 0;
        xrd(((uint32_t)R.k << 16) | R.pc); xidle();
        if (!R.e) push(R.k);
        push(R.pc >> 8); push(R.pc & 0xff);
        push(R.e ? (uint8_t)(pack_p(&R) & ~0x10) : pack_p(&R));
        const uint32_t vec = nmi ? (R.e ? 0xfffa : 0xffea) : (R.e ? 0xfffe : 0xffee);
        uint16_t lo = xrd(vec); lo |= (uint16_t)xrd(vec + 1) << 8;
        R.pc = lo; R.k = 0; R.i = 1; R.d = 0;
        const int used = interp816_runOpcode(cpu);
        const unsigned full = XN;
        const bool pre = r.n >= 2 && r.ev[0].t == EV_R && r.ev[0].adr == r.pc24 && r.ev[1].t == EV_I;
        if (!pre) {
            /* the entry does not begin with bsnes's read of PC and internal cycle: compare the rest */
            depart(258, mode, "no read(PC) + idle at the start of the entry (cycles used %d)", used);
            memmove(XP, XP + 2, (XN - 2) * sizeof XP[0]); XN -= 2;
        }
        compare(nmi ? 257 : 256, mode, &r, used, cpu, true, false);
        if ((unsigned)used != full) depart(nmi ? 257 : 256, mode, "interrupt cycles returned %d, bsnes %u", used, full);
    }
    free(cpu);
}
/* Opcodes 0xfe/0xff are used as the report slots of IRQ/NMI below (they are real opcodes too; the interrupt rows are
 * reported with the "irq"/"nmi" label instead). */

/* An implied two-cycle opcode whose last cycle sees a pending interrupt: bsnes turns its internal cycle into a read of PC. */
static void idleirq_case(uint8_t op, unsigned mode) {
    Run r; memset(&r, 0, sizeof r);
    Interp816 *cpu = new_cpu(&r);
    const uint16_t pc16 = (uint16_t)rr(0xc000, 0xc0ef);
    r.pc24 = (0x80u << 16) | pc16; r.seed = rnd(); r.code[0] = op;
    g_ctx_idleirq = 1;
    for (int kind = 1; kind <= 2; kind++) {
        memset(r.ev, 0, sizeof r.ev); r.n = 0;
        load_state(cpu, mode, pc16, 0x80);
        cpu->i = false;
        r.cpu = cpu; r.pend_at = r.pc24; r.pend_kind = kind;   /* the request rises during the opcode fetch */
        to_model(cpu); CUR = &r; XN = 0;
        fetch();
        xrd(((uint32_t)R.k << 16) | R.pc);   /* the substituted read: PC not incremented */
        model_implied(op);
        const int used = interp816_replayOpcode(cpu);   /* replay clears requests first; use runOpcode below */
        (void)used;
        /* replay cleared the flags before the opcode, so the request raised by the fetch callback is seen */
        compare(op, mode, &r, used, cpu, true, true);
        r.pend_kind = 0;
    }
    g_ctx_idleirq = 0;
    free(cpu);
}


/* SEI, CLI, PLP, REP, SEP followed by an IRQ that is pending in the instruction's last cycle: bsnes (lastCycle runs before the flag changes:
 * instructionSetFlag/ClearFlag `L idleIRQ()`, instructionPullP `L P = pull()`, instructionResetP/SetP `L idle()`; lastCycle tests I) takes it
 * right after the instruction iff the I flag from BEFORE the instruction was clear. If it was set, the IRQ is held for one instruction (NOP
 * here) and taken after it iff the new I is clear. The request is raised by the opcode fetch (the replay clears requests first). */
static void seicli_case(uint8_t op, unsigned mode) {
    static const char *nm[256] = {[0x78] = "sei", [0x58] = "cli", [0x28] = "plp", [0xc2] = "rep #$04", [0xe2] = "sep #$04"};
    Run r; memset(&r, 0, sizeof r);
    Interp816 *cpu = new_cpu(&r);
    g_ctx_seicli = 1;
    for (unsigned oldi = 0; oldi < 2; oldi++)
    for (unsigned newi = 0; newi < 2; newi++) {
        if ((op == 0x78 && !newi) || (op == 0x58 && newi) || (op == 0xc2 && newi) || (op == 0xe2 && !newi)) continue;
        const uint16_t pc16 = (uint16_t)rr(0xc000, 0xc0e0);
        memset(&r, 0, sizeof r);
        r.pc24 = (0x80u << 16) | pc16; r.seed = rnd(); r.code[0] = op;
        if (op == 0xc2 || op == 0xe2) { r.code[1] = 0x04; r.code[2] = 0xea; } else r.code[1] = 0xea;
        load_state(cpu, mode, pc16, 0x80);
        cpu->i = oldi; r.cpu = cpu; r.pend_at = r.pc24; r.pend_kind = 2;
        if (op == 0x28) {   /* the popped P byte carries the new I */
            r.ovr_on = 1; r.ovr_adr = cpu->e ? (0x100u | ((cpu->sp + 1u) & 0xff)) : (uint16_t)(cpu->sp + 1u);
            r.ovr_val = (uint8_t)((rnd() & ~4u) | (newi << 2));
        }
        (void)interp816_replayOpcode(cpu);
        r.pend_kind = 0; r.ovr_on = 0;
        const bool want_after_flag = (oldi == 0);
        if (cpu->i != (bool)newi) { depart(op, mode, "%s: test setup, I is %u after, expected %u", nm[op], cpu->i, newi); continue; }
        if (!cpu->irqWanted) { depart(op, mode, "%s: IRQ lost", nm[op]); continue; }
        /* second instruction: the interrupt entry when bsnes takes it, else the NOP */
        (void)interp816_runOpcode(cpu);
        const bool taken = !cpu->irqWanted;
        if (taken != want_after_flag)
            depart(op, mode, "%s with I=%u before and I=%u after, IRQ pending in the last cycle: interp %s it right after, bsnes %s it", nm[op], oldi, newi,
                   taken ? "takes" : "holds", want_after_flag ? "takes" : "holds");
        if (!taken) {   /* held: bsnes takes it after the NOP when the new I is clear */
            (void)interp816_runOpcode(cpu);
            if (!newi && cpu->irqWanted) depart(op, mode, "%s: IRQ still pending after the next instruction with I clear", nm[op]);
            if (newi && !cpu->irqWanted) depart(op, mode, "%s: IRQ taken with I set", nm[op]);
        }
    }
    g_ctx_seicli = 0;
    free(cpu);
}

static void rti_case(unsigned mode) {
    Run r; memset(&r, 0, sizeof r);
    Interp816 *cpu = new_cpu(&r);
    for (unsigned t = 0; t < 16; t++) {
        memset(r.ev, 0, sizeof r.ev); r.n = 0;
        const uint16_t pc16 = (uint16_t)rr(0xc000, 0xc0ef);
        r.pc24 = (0x80u << 16) | pc16; r.seed = rnd(); r.code[0] = 0x40;
        load_state(cpu, mode, pc16, 0x80);
        to_model(cpu); CUR = &r; XN = 0; g_skip_regs = false;
        fetch(); model_special(0x40);
        const int used = interp816_replayOpcode(cpu);
        compare(0x40, mode, &r, used, cpu, true, true);
    }
    free(cpu);
}

/* Decimal ADC/SBC with valid BCD operands against arithmetic truth (bsnes's algorithms are not in the reference copy,
 * so only the unambiguous inputs are audited). */
static void bcd_case(void) {
    Run r; memset(&r, 0, sizeof r);
    Interp816 *cpu = new_cpu(&r);
    unsigned bad = 0;
    for (unsigned t = 0; t < 4000 && bad < 5; t++) {
        const bool wide = t & 1, sbc = t & 2;
        const unsigned digits = wide ? 4 : 2;
        unsigned a = 0, b = 0;
        for (unsigned i = 0; i < digits; i++) { a = a * 10 + rnd() % 10; b = b * 10 + rnd() % 10; }
        const unsigned mod = wide ? 10000 : 100;
        uint32_t ba = 0, bb = 0;
        for (unsigned i = 0, aa = a, bv = b; i < digits; i++, aa /= 10, bv /= 10) { ba |= (aa % 10) << (4 * i); bb |= (bv % 10) << (4 * i); }
        const bool c = rnd() & 1;
        int truth = sbc ? (int)a - (int)b - !c : (int)a + (int)b + c;
        const bool carry = sbc ? truth >= 0 : truth >= (int)mod;
        truth = ((truth % (int)mod) + (int)mod) % (int)mod;
        uint32_t bt = 0; for (unsigned i = 0, v = (unsigned)truth; i < digits; i++, v /= 10) bt |= (v % 10) << (4 * i);
        memset(&r, 0, sizeof r); r.pc24 = 0x808000; r.seed = 1; r.code[0] = sbc ? 0xe9 : 0x69; r.code[1] = bb & 0xff; r.code[2] = bb >> 8;
        load_state(cpu, wide ? 2 : 1, 0x8000, 0x80);
        cpu->e = false; cpu->d = true; cpu->c = c; cpu->mf = !wide; cpu->a = (uint16_t)ba;
        interp816_replayOpcode(cpu);
        const uint16_t got = wide ? cpu->a : (cpu->a & 0xff);
        if (got != bt || cpu->c != carry) { bad++; depart(sbc ? 0xe9 : 0x69, wide ? 2 : 1, "decimal %s %u,%u c=%d: interp %04x c=%d expect %04x c=%d", sbc ? "sbc" : "adc", a, b, c, got, cpu->c, bt, carry); }
    }
    free(cpu);
}

int main(int argc, char **argv) {
    const unsigned trials = argc > 1 ? (unsigned)atoi(argv[1]) : 200;
    Run dummy; memset(&dummy, 0, sizeof dummy);
    Interp816 *cpu = new_cpu(&dummy);
    for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < 5; mode++)
    for (unsigned t = 0; t < trials; t++) run_opcode(op, mode, cpu, false);
    free(cpu);
    for (unsigned mode = 0; mode < 5; mode++) {
        interrupt_case(false, mode); interrupt_case(true, mode); rti_case(mode);
        static const uint8_t imp[] = {0x18,0x38,0x58,0x78,0xb8,0xd8,0xf8,0xaa,0xa8,0x8a,0x9b,0x98,0xbb,0x5b,0x1b,0x7b,0x3b,0xba,0x9a,0x1a,0x3a,0xe8,0xc8,0xca,0x88,0x0a,0x4a,0x2a,0x6a,0xea,0xfb};
        for (unsigned i = 0; i < sizeof imp; i++) idleirq_case(imp[i], mode);
        for (unsigned t = 0; t < 8; t++) { seicli_case(0x78, mode); seicli_case(0x58, mode); }
        for (unsigned t = 0; t < 8; t++) { seicli_case(0x28, mode); seicli_case(0xc2, mode); seicli_case(0xe2, mode); }
    }
    bcd_case();
    unsigned nops = 0, rc = 0;
    for (unsigned op = 0; op < 259; op++) for (unsigned mode = 0; mode < 5; mode++) if (g_dep_by_op[op][mode]) {
        nops++;
        if (op >= 256) { printf("DEPARTURE %s mode %-3s x%-4u %s\n", op == 256 ? "irq" : op == 257 ? "nmi" : "entry", mode_name[mode], g_dep_by_op[op][mode], g_first[op][mode]); continue; }
        printf("DEPARTURE op %02x mode %-3s x%-4u %s\n", op, mode_name[mode], g_dep_by_op[op][mode], g_first[op][mode]);
    }
    for (int c = 0; c < CAT_COUNT; c++) {
        if (g_cat_n[c] && !cat_known[c]) { printf("FAIL: %u departures in group \"%s\"\n", g_cat_n[c], cat_name[c]); rc = 1; }
        if (!g_cat_n[c] && cat_known[c]) { printf("FAIL: known group \"%s\" no longer occurs: remove it from cat_known\n", cat_name[c]); rc = 1; }
        if (g_cat_n[c] && cat_known[c]) printf("known: %u departures in group \"%s\"\n", g_cat_n[c], cat_name[c]);
    }
    printf("interp_bsnes_conformance: %u checks, %u departures in %u (opcode,mode) rows\n", g_checks, g_dep, nops);
    return rc;
}

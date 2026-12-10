/* ih_oracle.c: the bsnes reference for the 65816 (wdc65816 core, v115), written as an expectation: for each instruction the bus events (reads with the
 * value read, writes with the value, internal cycles) in order, and the registers afterwards. Kept as a per-opcode class table (addressing pattern +
 * operation), not as bsnes code: the patterns are the documented bus cycles, including bsnes's conditional internal cycles (DL != 0, index page cross or
 * 16-bit index, E-mode branch page cross), the E-mode stack and direct-page wrapping rules and the E-mode quirks of (dp,X), [dp] and PEI, and the idleIRQ
 * read of PC (the 31 two-cycle implied opcodes with an interrupt pending at their last cycle). Re-transcribed for the new harness from the audit in
 * facts/interp-bsnes-conformance.md; it knows nothing of interp816, the core or any timing model.
 * Single-threaded: the instruction in progress lives in file-level state. */
#include <stdio.h>
#include <string.h>
#include "ih_oracle.h"

static IhRegs R;
static IhOrcRead g_rd; static void *g_ctx;
static IhEv XP[IH_MAXEV]; static unsigned XN;

static uint8_t xrd(uint32_t adr) { adr &= 0xffffff; const uint8_t v = g_rd(g_ctx, adr); if (XN < IH_MAXEV) XP[XN++] = (IhEv){IH_EV_R, v, adr}; return v; }
static void xwr(uint32_t adr, uint8_t v) { if (XN < IH_MAXEV) XP[XN++] = (IhEv){IH_EV_W, v, adr & 0xffffff}; }
static void xidle(void) { if (XN < IH_MAXEV) XP[XN++] = (IhEv){IH_EV_I, 0, 0}; }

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
/* (dp,X) pointer byte: bsnes v115 wdc65816/memory.cpp:52-55 readDirect(U.l + X.w + off) (instructions-read.cpp:68-69): the 16-bit sum D + operand + X + off, except E-mode
 * with D.l == 0 (page wrap) */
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


/* ---------------------------------------------------------------- the public entry points */
static uint8_t pack_p(const IhRegs *g) { return g->n << 7 | g->v << 6 | g->mf << 5 | g->xf << 4 | g->d << 3 | g->i << 2 | g->z << 1 | g->c; }
uint8_t ih_orc_pack_p(const IhRegs *g) { return pack_p(g); }

static void finish(IhOrcResult *out) {
  out->n = XN; memcpy(out->ev, XP, XN * sizeof XP[0]); out->after = R;
}

void ih_orc_insn(const IhRegs *in, IhOrcRead rd, void *ctx, unsigned opts, IhOrcResult *out) {
  R = *in; g_rd = rd; g_ctx = ctx; XN = 0; g_skip_regs = false;
  out->wait_insn = 0;
  const uint32_t pc24 = ((uint32_t)R.k << 16) | R.pc;
  const uint8_t op = (uint8_t)fetch();
  Desc d; classify(op, &d);
  switch (d.cls) {
  case C_MEMR: case C_MEMW: case C_MEMM: {
    const bool wide = d.xw ? !R.xf : !R.mf;
    mem_insn(d.am, d.cls == C_MEMR ? K_READ : d.cls == C_MEMW ? K_WRITE : K_MODIFY, d.o, wide);
    break; }
  case C_IMPIRQ:
    if (opts & IH_ORC_IDLEIRQ) xrd((pc24 & 0xff0000u) | ((pc24 + 1) & 0xffffu)); else xidle();   /* the substituted read: the address after the opcode, PC not moved */
    model_implied(op); break;
  case C_BRANCH: model_branch(op); break;
  default:
    if (op == 0xcb || op == 0xdb) { out->wait_insn = 1; xidle(); xidle(); }   /* WAI/STP: only the fetch and two cycles; the wait after them is wait cycles (tests/core/scpu_wait_test.c) */
    else model_special(op);
    break;
  }
  out->op = op; out->skip_regs = g_skip_regs;
  finish(out);
}

/* IRQ/NMI entry as bsnes does it: read PC, idle, [PB when native], PC high, PC low, P (B clear in E mode), vector. */
void ih_orc_interrupt(const IhRegs *in, int nmi, IhOrcRead rd, void *ctx, unsigned opts, IhOrcResult *out) {
  R = *in; g_rd = rd; g_ctx = ctx; XN = 0; g_skip_regs = false;
  xrd(((uint32_t)R.k << 16) | R.pc); xidle();
  if (!R.e) push(R.k);
  push(R.pc >> 8); push(R.pc & 0xff);
  push(R.e && !(opts & IH_ORC_E_ENTRY_B) ? (uint8_t)(pack_p(&R) & ~0x10) : pack_p(&R));
  const uint32_t vec = nmi ? (R.e ? 0xfffa : 0xffea) : (R.e ? 0xfffe : 0xffee);
  uint16_t lo = xrd(vec); lo |= (uint16_t)xrd(vec + 1) << 8;
  R.pc = lo; R.k = 0; R.i = 1; R.d = 0;
  out->op = 0; out->skip_regs = 0; out->wait_insn = 0;
  finish(out);
}

/* Decimal ADC/SBC on valid BCD against arithmetic truth: the expected accumulator (width per `wide`) and carry. */
void ih_orc_bcd(int sbc, int wide, unsigned a, unsigned b, int carry_in, uint16_t *res, int *carry_out) {
  const unsigned digits = wide ? 4 : 2, mod = wide ? 10000 : 100;
  unsigned da = 0, db = 0, mul = 1;
  for (unsigned i = 0; i < digits; i++, mul *= 10) { da += ((a >> (4 * i)) & 15) * mul; db += ((b >> (4 * i)) & 15) * mul; }
  int truth = sbc ? (int)da - (int)db - !carry_in : (int)da + (int)db + carry_in;
  *carry_out = sbc ? truth >= 0 : truth >= (int)mod;
  truth = ((truth % (int)mod) + (int)mod) % (int)mod;
  unsigned bt = 0; for (unsigned i = 0, v = (unsigned)truth; i < digits; i++, v /= 10) bt |= (v % 10) << (4 * i);
  *res = (uint16_t)bt;
}

/* insn_rules: the 65816 instruction-behavior rules of the S-CPU execution-model unit (designs/insn-behavior.md; central-queue.md "Instruction behavior is
 * controlled through the execution model only"). ONE implementation of each rule, static inline, shared by every tier: the interpreter (interp816.c, one
 * compiled instance per engine with its InsnRules as a constant), the decoder (interp816_decodeStart), the compiled runtime (core_compiled_ops.h) and the
 * emitter's output (recompiler/newcore/emit.py writes calls with the rule constants, from the facts dump of the same rows). No tier re-types a rule.
 *
 * InsnRules is the engine's rows resolved from the unit (em_engines.h SCPU_R_IR_*: bsnes base, mesence/fpga overrides): pointer-free bytes, so the unit's hash
 * covers them. The values and their citations are in insn_rules_data.h. No length, clock or edge is here: a row says WHICH accesses happen in WHAT order at
 * WHICH address; the cost table gives each step its length.
 *   R1 idle rows (per opcode): internal cycles right after the opcode fetch, which of them become a read of PC under a pending interrupt (idleIRQ), internal
 *      cycles at the end.
 *   R2 mode programs: per addressing mode an ordered list of steps {kind, condition, address rule} (which accesses happen in what order at which address), and per
 *      opcode the mode it runs (op_mode) and whether it is an 8-bit memory read-modify-write (op_rmw). The conditions and address rules are the closed sets below, ONE
 *      static-inline definition each (ir_cond, ir_addr, ir_branch_cross, ir_stack_*); each tier carries the step KINDS out its own way (the interpreter performs the bus
 *      access, the decoder peeks and records the address, the emitter writes a call): that vocabulary of about ten kinds is the evaluator, not a rule.
 *   R3 switches: the named differences between engines. */
#ifndef SNES_INSN_RULES_H
#define SNES_INSN_RULES_H
#include <stdint.h>
#include <stdbool.h>

/* dpx_e_ptr: where the pointer bytes of (dp,X) are read in emulation mode with D.l != 0 (SCPU-18) */
enum { IR_DPX_SUM16 = 0,              /* each byte at the 16-bit sum D + offset + X (+1): no carry into bank 1, no page wrap (bsnes v115) */
       IR_DPX_SUM16_PREV_PAGE = 1 };  /* the same sums; a high byte whose address has a zero low byte is read from the previous page (MesenCE) */
/* plb_e_pull: how PLB pulls in emulation mode with S.l == $FF (SCPU-36). WRAP_PAGE1: the 6502 form, S.l wraps inside page 1 and the byte is read at $0100 (bsnes v115). PULLN: the 65816 form, the
 * pointer is incremented as 16 bit ($0200) and then forced back to page 1 (interp816 before this row; MesenCE and the fpga model are held at it: not measured) */
enum { IR_PLB_WRAP_PAGE1 = 0, IR_PLB_PULLN = 1 };
/* rmw_e_internal: the cycle between the read and the write of an 8-bit read-modify-write in emulation mode (SCPU-17; native mode always idles) */
enum { IR_RMW_IDLE = 0, IR_RMW_DUMMY_WRITE = 1 };
/* the P byte an interrupt entry pushes in emulation mode, per kind: (P & int_p_and) | int_p_or (native mode pushes P as it is) */
enum { IR_INT_IRQ = 0, IR_INT_NMI = 1, IR_INT_BRK = 2, IR_INT_COP = 3, IR_INT_KINDS = 4 };

/* ---- R2 mode programs ---- */
#define IR_INLINE static inline __attribute__((always_inline))
/* modes: the shape of an instruction's operand and memory accesses (the interpreter's adr* functions, the decoder's classes). The _W modes are the write forms of the indexed modes (stores and
 * read-modify-writes: the index cycle is always taken). NONE: no operand-derived address (implied, immediate, and the instructions whose addressing the body does itself). */
#define IR_MODES(X) \
  X(NONE) X(DECLINE) X(REL) X(MV) X(DP) X(DPX) X(DPY) X(IDP) X(IDX) X(IDY) X(IDL) X(ILY) X(ISY) X(SR) X(ABS) X(ABX) X(ABY) X(ABL) X(ALX) X(IND) X(IAX) X(IAL) X(PEI) X(JSR) X(JSL) X(JSRIAX) X(RTI) X(RTL) X(PUSH1) X(PUSHN2) X(PULL1) X(PLB) X(PULLN2) X(PULL2) X(PHM) X(PHX) X(PLM) X(PLX) X(IDY_W) X(ABX_W) X(ABY_W)
enum {
#define X(n) IR_M_##n,
  IR_MODES(X)
#undef X
  IR_NMODES };

/* step kinds. OPERAND n: the instruction's operand bytes (arg = 1..3). CYC: the cycle count the instruction reports grows by one (when cond). IDLE: an internal cycle (when cond).
 * PTR: read a pointer (arg bytes 2 or 3) at the addresses of `rule` over the operand; the value becomes the base of the target. PTRX: the same access, but its value forms no later address
 * (the decoder records the addresses without peeking). TGT: the target's low and high byte addresses by `rule` over the current base. BRANCH: a branch, taken or not (the decoder: taken
 * sets X_TAKEN, and X_CROSS when cond holds). EXTRA: no cycle; the decoder's extras of cond (D.l != 0, page cross) where the cycle itself is not conditional (the write forms). PUSH / PULL: one stack access (arg: IR_ST_*; cond). DECLINE: the decoder cannot know the cycles at the start. A zero kind ends the program. */
#define IR_KINDS(X) \
  X(END) X(DECLINE) X(OPERAND) X(CYC) X(IDLE) X(PTR) X(PTRX) X(TGT) X(BRANCH) X(PUSH) X(PULL) X(EXTRA)
enum {
#define X(n) IR_K_##n,
  IR_KINDS(X)
#undef X
  IR_NKINDS };
/* conditions: ALWAYS; DL (D.l != 0); XC_X / XC_Y (X or Y 16 bit, or indexing the current base crosses a page); NOT_E, M16, X16 (stack steps); E_BRANCH_CROSS (emulation mode, the taken
 * branch lands on another page than the next instruction). */
#define IR_CONDS(X) \
  X(ALWAYS) X(DL) X(XC_X) X(XC_Y) X(NOT_E) X(M16) X(X16) X(E_BRANCH_CROSS)
enum {
#define X(n) IR_C_##n,
  IR_CONDS(X)
#undef X
  IR_NCONDS };
/* address rules: the address of byte n of an access formed over base b (ir_addr). DP: bank 0, D + b + n, 16 bit (the 65816's own direct modes never wrap in the page); DP6502 / DP6502_X / DP6502_Y: the original
 * 6502 modes, ir_dpadr(e, D, b + index + n); DPX_E: the (dp,X) pointer bytes, ir_dpx_ptr_rule with the engine's dpx_e_ptr row; SP: bank 0, S + b + n; BANK[_X|_Y]: DB:b + index + n, 24 bit;
 * LONG[_X|_Y]: b + index + n, 24 bit; K_X: program bank, 16 bit wrap; ABS16: bank 0, 16 bit; MV_SRC / MV_DST: a block move's source bank:X and destination bank:Y (operand = dest | src << 8). */
#define IR_RULES(X) \
  X(NONE) X(DP) X(DP6502) X(DP6502_X) X(DP6502_Y) X(DPX_E) X(SP) X(BANK) X(BANK_X) X(BANK_Y) X(LONG) X(LONG_X) X(LONG_Y) X(K_X) X(ABS16) X(MV_SRC) X(MV_DST)
enum {
#define X(n) IR_A_##n,
  IR_RULES(X)
#undef X
  IR_NRULES };
enum { IR_ST_STEP = 0, IR_ST_NATIVE = 1, IR_ST_PLB = 2 };   /* a push or pull of the original 6502 forms keeps S in page 1 in emulation mode at each step; the 65816 additions only when the instruction ends; PLB: the engine's plb_e_pull row chooses (ir_st_native) */
typedef struct { uint8_t kind, cond, rule, arg; } IrStep;
#define IR_MAXSTEPS 8
typedef struct { IrStep step[IR_MAXSTEPS]; } IrProg;

typedef struct InsnRules {
  uint8_t idle_after[256];   /* R1: internal cycles right after the opcode fetch */
  uint8_t idle_irq[256];     /* R1: nonzero: those internal cycles are a read of PC (PC not moved) while an interrupt is pending (idleIRQ) */
  uint8_t idle_end[256];     /* R1: internal cycles after the operation */
  uint8_t dpx_e_ptr;         /* R3 SCPU-18 */
  uint8_t rmw_e_internal;    /* R3 SCPU-17 */
  uint8_t plb_e_pull;        /* R3 SCPU-36 */
  uint8_t entry_ends_wait;   /* R3: an interrupt entry ends the wait state WAI set (bsnes yes; MesenCE no: WAI's own end check takes it) */
  uint8_t int_p_and[IR_INT_KINDS], int_p_or[IR_INT_KINDS];   /* R3: the pushed P in emulation mode, per interrupt kind */
  uint8_t op_mode[256];      /* R2: the mode (IR_M_*) of each opcode */
  uint8_t op_rmw[256];       /* R2: nonzero: an 8-bit memory read-modify-write (the opcodes whose internal cycle is the rmw_e_internal row) */
  IrProg prog[IR_NMODES];    /* R2: the step program of each mode */
} InsnRules;

/* the registers the conditions and address rules read (a tier fills it from its own CPU state) */
typedef struct { uint16_t dp, sp, x, y, pc; uint8_t db, k; bool e, mf, xf; } IrRegs;

/* direct page byte n (n may exceed 0xff: offset + index) of the original 6502 modes (dp,x dp,y (dp,x) (dp) (dp),y): in emulation mode with D.l == 0 the access wraps inside
 * the page, otherwise in bank 0. The 65816's own modes ([dp], PEI) never wrap in the page. */
static inline uint32_t ir_dpadr(bool e, uint16_t dp, uint32_t n) {
  if (e && (dp & 0xff) == 0) return (uint32_t)(dp & 0xff00) | (n & 0xff);
  return (dp + n) & 0xffff;
}
/* (dp,X): the addresses of the pointer's low and high byte for direct-page offset `adr` and index `x`. The generic 6502 form is ir_dpadr; emulation mode with D.l != 0 is the
 * engine's dpx_e_ptr row (SCPU-18). `rule` is the row's value: the interpreter and the decoder pass it from their InsnRules (a constant of the compiled instance), the generated
 * code passes the value the facts dump gave. */
static inline void ir_dpx_ptr_rule(unsigned rule, bool e, uint16_t dp, uint8_t adr, uint16_t x, uint32_t *pl, uint32_t *ph) {
  *pl = ir_dpadr(e, dp, adr + x);
  *ph = ir_dpadr(e, dp, adr + x + 1u);
  if (e && (dp & 0xff)) {
    *pl = (uint16_t)(dp + adr + x);
    *ph = (uint16_t)(dp + adr + x + 1u);
    if (rule == IR_DPX_SUM16_PREV_PAGE && (*ph & 0xff) == 0) *ph = (uint16_t)(*ph - 0x100);
  }
}
static inline void ir_dpx_ptr(const InsnRules *r, bool e, uint16_t dp, uint8_t adr, uint16_t x, uint32_t *pl, uint32_t *ph) { ir_dpx_ptr_rule(r->dpx_e_ptr, e, dp, adr, x, pl, ph); }
/* ---- the conditions and address rules (R2) ---- */
/* a taken short branch in emulation mode lands on another page than the next instruction: one more internal cycle (bsnes idle6; the 6502 behavior). pc: the address of the next
 * instruction. BRL has none. */
IR_INLINE bool ir_branch_cross(bool e, uint16_t pc, uint8_t rel) { return e && (uint8_t)(pc >> 8) != (uint8_t)((uint16_t)(pc + (int8_t)rel) >> 8); }
/* the page-crossing part of XC_X / XC_Y: indexing the base by the register crosses a page (also the decoder's X_CROSS extra) */
IR_INLINE bool ir_cross(unsigned cond, IrRegs g, uint32_t base) {
  const unsigned idx = cond == IR_C_XC_X ? g.x : cond == IR_C_XC_Y ? g.y : 0u;
  return (cond == IR_C_XC_X || cond == IR_C_XC_Y) && (base >> 8) != ((base + idx) >> 8);
}
/* a step's condition. base: the current base (the operand, or the pointer after a PTR step); for E_BRANCH_CROSS the operand byte, with g.pc the next instruction's address */
IR_INLINE bool ir_cond(unsigned cond, IrRegs g, uint32_t base) {
  switch (cond) {
  case IR_C_ALWAYS: return true;
  case IR_C_DL: return (g.dp & 0xff) != 0;
  case IR_C_XC_X: case IR_C_XC_Y: return !g.xf || ir_cross(cond, g, base);
  case IR_C_NOT_E: return !g.e;
  case IR_C_M16: return !g.mf;
  case IR_C_X16: return !g.xf;
  case IR_C_E_BRANCH_CROSS: return ir_branch_cross(g.e, g.pc, (uint8_t)base);
  }
  return false;
}
/* the address of byte n (0 low, 1 high, 2 bank byte of a long pointer) of an access of address rule `rule` over base b. dpx: the engine's dpx_e_ptr row (read by IR_A_DPX_E only) */
IR_INLINE uint32_t ir_addr(unsigned rule, unsigned dpx, IrRegs g, uint32_t b, unsigned n) {
  const uint32_t db = (uint32_t)g.db << 16;
  switch (rule) {
  case IR_A_DP: return (g.dp + b + n) & 0xffffu;
  case IR_A_DP6502: return ir_dpadr(g.e, g.dp, b + n);
  case IR_A_DP6502_X: return ir_dpadr(g.e, g.dp, b + g.x + n);
  case IR_A_DP6502_Y: return ir_dpadr(g.e, g.dp, b + g.y + n);
  case IR_A_DPX_E: { uint32_t pl, ph; ir_dpx_ptr_rule(dpx, g.e, g.dp, (uint8_t)b, g.x, &pl, &ph); return n ? ph : pl; }
  case IR_A_SP: return (g.sp + b + n) & 0xffffu;
  case IR_A_BANK: return (db + b + n) & 0xffffffu;
  case IR_A_BANK_X: return (db + b + g.x + n) & 0xffffffu;
  case IR_A_BANK_Y: return (db + b + g.y + n) & 0xffffffu;
  case IR_A_LONG: return (b + n) & 0xffffffu;
  case IR_A_LONG_X: return (b + g.x + n) & 0xffffffu;
  case IR_A_LONG_Y: return (b + g.y + n) & 0xffffffu;
  case IR_A_K_X: return ((uint32_t)g.k << 16) | ((b + g.x + n) & 0xffffu);
  case IR_A_ABS16: return (b + n) & 0xffffu;
  case IR_A_MV_SRC: return ((b >> 8 & 0xffu) << 16) | g.x;
  case IR_A_MV_DST: return ((b & 0xffu) << 16) | g.y;
  }
  return 0;
}
/* one stack access: a push writes at S then lowers it, a pull raises it then reads; `native`: the 65816 additions keep S in page 1 in emulation mode only when the instruction ends (not here) */
/* whether a stack step is of the 65816 (native) kind: its arg, with the engine's plb_e_pull row for PLB's step */
IR_INLINE bool ir_st_native(unsigned arg, unsigned plb_rule) { return arg == IR_ST_NATIVE || (arg == IR_ST_PLB && plb_rule == IR_PLB_PULLN); }
IR_INLINE uint16_t ir_stack_push(bool e, bool native, uint16_t *s) { const uint16_t a = *s; (*s)--; if (e && !native) *s = (uint16_t)((*s & 0xff) | 0x100); return a; }
IR_INLINE uint16_t ir_stack_pull(bool e, bool native, uint16_t *s) { (*s)++; if (e && !native) *s = (uint16_t)((*s & 0xff) | 0x100); return *s; }
/* an interrupt is pending for the idleIRQ read of PC: an NMI, or an IRQ with I clear */
static inline bool ir_irq_pending(bool nmiWanted, bool i, bool irqWanted) { return nmiWanted || (!i && irqWanted); }
/* the internal cycle of an 8-bit read-modify-write is a write of the old value back */
static inline bool ir_rmw_dummy_write_rule(unsigned rule, bool e) { return e && rule == IR_RMW_DUMMY_WRITE; }
static inline bool ir_rmw_dummy_write(const InsnRules *r, bool e) { return ir_rmw_dummy_write_rule(r->rmw_e_internal, e); }
/* the P byte pushed by an interrupt entry of `kind`; p is the flag byte as the CPU reads it */
static inline uint8_t ir_int_p(const InsnRules *r, unsigned kind, bool e, uint8_t p) { return e ? (uint8_t)((p & r->int_p_and[kind]) | r->int_p_or[kind]) : p; }
/* FNV-1a 64 of the rows (pointer-free bytes): the identity of an engine's instruction behavior. A compiled module records it per model and refuses to bind under other rows. */
static inline uint64_t ir_hash(const InsnRules *r) {
  uint64_t h = 1469598103934665603ull;
  for (unsigned i = 0; i < sizeof *r; i++) { h ^= ((const uint8_t *)r)[i]; h *= 1099511628211ull; }
  return h;
}
/* Which R3 switches an opcode reads, in emulation mode only: the bits of ir_op_refs. Derived from the rows: a mode program with a step of the rule IR_A_DPX_E reads dpx_e_ptr; an 8-bit
 * memory read-modify-write (op_rmw) reads rmw_e_internal; a PULL step of the arg IR_ST_PLB reads plb_e_pull. The facts dump lists them (REF rows) so the emitter writes one body per distinct value. */
#define IR_REF_DPX_E 1u
#define IR_REF_RMW_E 2u
#define IR_REF_PLB_E 4u
static inline unsigned ir_op_refs(const InsnRules *r, uint8_t op) {
  const IrProg *p = &r->prog[r->op_mode[op]];
  unsigned m = r->op_rmw[op] ? IR_REF_RMW_E : 0u;
  for (unsigned i = 0; i < IR_MAXSTEPS && p->step[i].kind; i++) {
    if (p->step[i].rule == IR_A_DPX_E) m |= IR_REF_DPX_E;
    if (p->step[i].kind == IR_K_PULL && p->step[i].arg == IR_ST_PLB) m |= IR_REF_PLB_E;
  }
  return m;
}
static inline bool ir_entry_ends_wait(const InsnRules *r) { return r->entry_ends_wait != 0; }
#endif

/* insn_rules: the 65816 instruction-behavior rules of the S-CPU execution-model unit (designs/insn-behavior.md; central-queue.md "Instruction behavior is
 * controlled through the execution model only"). ONE implementation of each rule, static inline, shared by every tier: the interpreter (interp816.c, one
 * compiled instance per engine with its InsnRules as a constant), the decoder (interp816_decodeStart), the compiled runtime (core_compiled_ops.h) and the
 * emitter's output (recompiler/newcore/emit.py writes calls with the rule constants, from the facts dump of the same rows). No tier re-types a rule.
 *
 * InsnRules is the engine's rows resolved from the unit (em_scpu.h SCPU_R_IR_*: bsnes base, mesence/fpga overrides): pointer-free bytes, so the unit's hash
 * covers them. The values and their citations are in insn_rules_data.h. No length, clock or edge is here: a row says WHICH accesses happen in WHAT order at
 * WHICH address; the cost table gives each step its length.
 *   R1 idle rows (per opcode): internal cycles right after the opcode fetch, which of them become a read of PC under a pending interrupt (idleIRQ), internal
 *      cycles at the end.
 *   R3 switches: the named differences between engines. */
#ifndef SNES_INSN_RULES_H
#define SNES_INSN_RULES_H
#include <stdint.h>
#include <stdbool.h>

/* dpx_e_ptr: where the pointer bytes of (dp,X) are read in emulation mode with D.l != 0 (SCPU-18) */
enum { IR_DPX_SUM16 = 0,              /* each byte at the 16-bit sum D + offset + X (+1): no carry into bank 1, no page wrap (bsnes v115) */
       IR_DPX_SUM16_PREV_PAGE = 1 };  /* the same sums; a high byte whose address has a zero low byte is read from the previous page (MesenCE) */
/* rmw_e_internal: the cycle between the read and the write of an 8-bit read-modify-write in emulation mode (SCPU-17; native mode always idles) */
enum { IR_RMW_IDLE = 0, IR_RMW_DUMMY_WRITE = 1 };
/* the P byte an interrupt entry pushes in emulation mode, per kind: (P & int_p_and) | int_p_or (native mode pushes P as it is) */
enum { IR_INT_IRQ = 0, IR_INT_NMI = 1, IR_INT_BRK = 2, IR_INT_COP = 3, IR_INT_KINDS = 4 };

typedef struct InsnRules {
  uint8_t idle_after[256];   /* R1: internal cycles right after the opcode fetch */
  uint8_t idle_irq[256];     /* R1: nonzero: those internal cycles are a read of PC (PC not moved) while an interrupt is pending (idleIRQ) */
  uint8_t idle_end[256];     /* R1: internal cycles after the operation */
  uint8_t dpx_e_ptr;         /* R3 SCPU-18 */
  uint8_t rmw_e_internal;    /* R3 SCPU-17 */
  uint8_t entry_ends_wait;   /* R3: an interrupt entry ends the wait state WAI set (bsnes yes; MesenCE no: WAI's own end check takes it) */
  uint8_t int_p_and[IR_INT_KINDS], int_p_or[IR_INT_KINDS];   /* R3: the pushed P in emulation mode, per interrupt kind */
} InsnRules;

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
static inline bool ir_entry_ends_wait(const InsnRules *r) { return r->entry_ends_wait != 0; }
#endif

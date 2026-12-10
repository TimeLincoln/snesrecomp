/* insn_rules_data: the values of the S-CPU's instruction-behavior rows (insn_rules.h) and the compiled instance of each engine's resolved rows. THE ONE place
 * the values are typed: em_scpu.h's unit rules (SCPU_R_IR_*) take them from the macros here, and the engines' InsnRules objects are built from the same macros,
 * so tests/shapes/em_insn_rules_test.c can check the object equals the unit's resolved view byte for byte. bsnes (v115) is the base; mesence holds only the
 * rows that differ; fpga holds none (it takes the base: SCPU-08 bus traces identical; the RTL's (dp,X) row is a separate measured change, central-queue.md Q6).
 * Header-only: each tier includes what it reads. */
#ifndef SNES_INSN_RULES_DATA_H
#define SNES_INSN_RULES_DATA_H
#include "insn_rules.h"

/* R1, the base rows (moved unchanged from interp816.c kIdleAfterOpcode / kIdleIrq / kIdleAtEnd). Units: internal cycles. */
#define IR_BSNES_IDLE_AFTER { \
  [0x08]=1,[0x0a]=1,[0x0b]=1,[0x18]=1,[0x1a]=1,[0x1b]=1,[0x28]=2,[0x2a]=1,[0x2b]=2, \
  [0x38]=1,[0x3a]=1,[0x3b]=1,[0x40]=2,[0x48]=1,[0x4a]=1,[0x4b]=1,[0x58]=1,[0x5a]=1, \
  [0x5b]=1,[0x60]=2,[0x68]=2,[0x6a]=1,[0x6b]=2,[0x78]=1,[0x7a]=2,[0x7b]=1,[0x88]=1, \
  [0x8a]=1,[0x8b]=1,[0x98]=1,[0x9a]=1,[0x9b]=1,[0xa8]=1,[0xaa]=1,[0xab]=2,[0xb8]=1, \
  [0xba]=1,[0xbb]=1,[0xc8]=1,[0xca]=1,[0xcb]=2,[0xd8]=1,[0xda]=1,[0xdb]=2,[0xe8]=1, \
  [0xea]=1,[0xeb]=2,[0xf8]=1,[0xfa]=2,[0xfb]=1 }
#define IR_BSNES_IDLE_IRQ { \
  [0x18]=1,[0x38]=1,[0x58]=1,[0x78]=1,[0xb8]=1,[0xd8]=1,[0xf8]=1, \
  [0xaa]=1,[0xa8]=1,[0x8a]=1,[0x9b]=1,[0x98]=1,[0xbb]=1,[0x5b]=1,[0x1b]=1,[0x7b]=1,[0x3b]=1,[0xba]=1,[0x9a]=1, \
  [0x1a]=1,[0x3a]=1,[0xe8]=1,[0xc8]=1,[0xca]=1,[0x88]=1,[0x0a]=1,[0x4a]=1,[0x2a]=1,[0x6a]=1,[0xea]=1,[0xfb]=1 }
#define IR_BSNES_IDLE_END { [0x44]=2,[0x54]=2,[0x60]=1,[0x80]=1,[0x82]=1,[0xc2]=1,[0xe2]=1 }

/* R3 values, bsnes (the base) and mesence (only what differs). The int_p columns are IRQ, NMI, BRK, COP. */
#define IR_BSNES_DPX_E_PTR IR_DPX_SUM16
#define IR_BSNES_RMW_E_INTERNAL IR_RMW_IDLE
#define IR_BSNES_ENTRY_ENDS_WAIT 1
#define IR_BSNES_INT_P_AND_IRQ 0xef   /* IRQ/NMI entry in E mode: the B bit (bit 4) is clear */
#define IR_BSNES_INT_P_OR_IRQ 0x00
#define IR_BSNES_INT_P_AND_NMI 0xef
#define IR_BSNES_INT_P_OR_NMI 0x00
#define IR_BSNES_INT_P_AND_BRK 0xff   /* BRK in E mode pushes P with bit 4 set */
#define IR_BSNES_INT_P_OR_BRK 0x10
#define IR_BSNES_INT_P_AND_COP 0xff   /* COP pushes P as it is (in E mode the X flag, bit 4, reads set) */
#define IR_BSNES_INT_P_OR_COP 0x00
#define IR_MESENCE_DPX_E_PTR IR_DPX_SUM16_PREV_PAGE
#define IR_MESENCE_RMW_E_INTERNAL IR_RMW_DUMMY_WRITE
#define IR_MESENCE_ENTRY_ENDS_WAIT 0
#define IR_MESENCE_INT_P_AND_IRQ 0xff   /* IRQ/NMI entry in E mode: PushByte(PS | 0x20) with the X flag (bit 4) set */
#define IR_MESENCE_INT_P_OR_IRQ 0x30
#define IR_MESENCE_INT_P_AND_NMI 0xff
#define IR_MESENCE_INT_P_OR_NMI 0x30

#define IR_BSNES_INIT { \
  .idle_after = IR_BSNES_IDLE_AFTER, .idle_irq = IR_BSNES_IDLE_IRQ, .idle_end = IR_BSNES_IDLE_END, \
  .dpx_e_ptr = IR_BSNES_DPX_E_PTR, .rmw_e_internal = IR_BSNES_RMW_E_INTERNAL, .entry_ends_wait = IR_BSNES_ENTRY_ENDS_WAIT, \
  .int_p_and = { IR_BSNES_INT_P_AND_IRQ, IR_BSNES_INT_P_AND_NMI, IR_BSNES_INT_P_AND_BRK, IR_BSNES_INT_P_AND_COP }, \
  .int_p_or = { IR_BSNES_INT_P_OR_IRQ, IR_BSNES_INT_P_OR_NMI, IR_BSNES_INT_P_OR_BRK, IR_BSNES_INT_P_OR_COP } }
#define IR_MESENCE_INIT { \
  .idle_after = IR_BSNES_IDLE_AFTER, .idle_irq = IR_BSNES_IDLE_IRQ, .idle_end = IR_BSNES_IDLE_END, \
  .dpx_e_ptr = IR_MESENCE_DPX_E_PTR, .rmw_e_internal = IR_MESENCE_RMW_E_INTERNAL, .entry_ends_wait = IR_MESENCE_ENTRY_ENDS_WAIT, \
  .int_p_and = { IR_MESENCE_INT_P_AND_IRQ, IR_MESENCE_INT_P_AND_NMI, IR_BSNES_INT_P_AND_BRK, IR_BSNES_INT_P_AND_COP }, \
  .int_p_or = { IR_MESENCE_INT_P_OR_IRQ, IR_MESENCE_INT_P_OR_NMI, IR_BSNES_INT_P_OR_BRK, IR_BSNES_INT_P_OR_COP } }

/* Which opcodes read an R3 switch (bits of ir_op_refs), both in emulation mode only: the (dp,X) forms read dpx_e_ptr; the 8-bit read-modify-write opcodes (memory forms: ASL LSR ROL
 * ROR INC DEC TSB TRB at dp, dp,X, abs, abs,X) read rmw_e_internal. The facts dump lists them (REF rows) so the emitter writes one body per distinct value. Replaced by the
 * mode programs (insn-behavior.md R2), which name the switches each step reads. */
#define IR_REF_DPX_E 1u
#define IR_REF_RMW_E 2u
#define IR_RMW8_OPS 0x04, 0x06, 0x0c, 0x0e, 0x14, 0x16, 0x1c, 0x1e, 0x26, 0x2e, 0x36, 0x3e, 0x46, 0x4e, 0x56, 0x5e, 0x66, 0x6e, 0x76, 0x7e, 0xc6, 0xce, 0xd6, 0xde, 0xe6, 0xee, 0xf6, 0xfe
static inline unsigned ir_op_refs(uint8_t op) {
  static const uint8_t rmw8[] = { IR_RMW8_OPS };
  unsigned m = (op & 0x1f) == 0x01 ? IR_REF_DPX_E : 0;
  for (unsigned i = 0; i < sizeof rmw8; i++) if (rmw8[i] == op) m |= IR_REF_RMW_E;
  return m;
}

/* The compiled instances (the interpreter's per-engine variants read these as constants). fpga is the bsnes object. */
static const InsnRules insn_rules_bsnes = IR_BSNES_INIT;
static const InsnRules insn_rules_mesence = IR_MESENCE_INIT;
#endif

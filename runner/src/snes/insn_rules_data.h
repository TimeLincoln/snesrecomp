/* insn_rules_data: the values of the S-CPU's instruction-behavior rows (insn_rules.h) and the compiled instance of each engine's rows. THE ONE place
 * the values are typed: em_engines.h's unit rules (SCPU_R_IR_*) take them from the macros here, and the engines' InsnRules objects are built from the same macros,
 * so tests/shapes/em_insn_rules_test.c can check the object equals the unit's resolved view byte for byte. Every engine has its OWN macros for every row
 * (IR_BSNES_*, IR_FPGA_*, IR_MESENCE_*; refactor/em-neutral: no engine reads another engine's macro, so a change to one engine's value cannot reach another). The
 * text of a row an engine took from the bsnes base before em-neutral is a copy of the bsnes text (its unit cites it as inherited, not verified for that engine).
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
#define IR_BSNES_PLB_E_PULL IR_PLB_WRAP_PAGE1   /* PLB in E mode pulls with S.l wrapping in page 1 (bsnes v115 instructionPullB: pull()) */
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
#define IR_MESENCE_PLB_E_PULL IR_PLB_PULLN   /* HELD: interp816's rule before the bsnes row changed; MesenCE's PLB is not measured */
#define IR_FPGA_PLB_E_PULL IR_PLB_PULLN      /* HELD: the same, the fpga model's PLB is not measured */
#define IR_MESENCE_ENTRY_ENDS_WAIT 0
#define IR_MESENCE_INT_P_AND_IRQ 0xff   /* IRQ/NMI entry in E mode: PushByte(PS | 0x20) with the X flag (bit 4) set */
#define IR_MESENCE_INT_P_OR_IRQ 0x30
#define IR_MESENCE_INT_P_AND_NMI 0xff
#define IR_MESENCE_INT_P_OR_NMI 0x30

/* fpga: its own values for every row (inherited from the bsnes base before em-neutral where the bsnes macro text equals them; not verified for fpga, em_engines.h). */
#define IR_FPGA_DPX_E_PTR IR_DPX_SUM16
#define IR_FPGA_RMW_E_INTERNAL IR_RMW_IDLE
#define IR_FPGA_ENTRY_ENDS_WAIT 1
#define IR_FPGA_INT_P_AND_IRQ 0xef
#define IR_FPGA_INT_P_OR_IRQ 0x00
#define IR_FPGA_INT_P_AND_NMI 0xef
#define IR_FPGA_INT_P_OR_NMI 0x00
#define IR_FPGA_INT_P_AND_BRK 0xff
#define IR_FPGA_INT_P_OR_BRK 0x10
#define IR_FPGA_INT_P_AND_COP 0xff
#define IR_FPGA_INT_P_OR_COP 0x00
#define IR_MESENCE_INT_P_AND_BRK 0xff
#define IR_MESENCE_INT_P_OR_BRK 0x10
#define IR_MESENCE_INT_P_AND_COP 0xff
#define IR_MESENCE_INT_P_OR_COP 0x00

#define IR_BSNES_INIT { \
  .idle_after = IR_BSNES_IDLE_AFTER, .idle_irq = IR_BSNES_IDLE_IRQ, .idle_end = IR_BSNES_IDLE_END, \
  .dpx_e_ptr = IR_BSNES_DPX_E_PTR, .rmw_e_internal = IR_BSNES_RMW_E_INTERNAL, .entry_ends_wait = IR_BSNES_ENTRY_ENDS_WAIT, \
  .int_p_and = { IR_BSNES_INT_P_AND_IRQ, IR_BSNES_INT_P_AND_NMI, IR_BSNES_INT_P_AND_BRK, IR_BSNES_INT_P_AND_COP }, \
  .int_p_or = { IR_BSNES_INT_P_OR_IRQ, IR_BSNES_INT_P_OR_NMI, IR_BSNES_INT_P_OR_BRK, IR_BSNES_INT_P_OR_COP }, \
  .plb_e_pull = IR_BSNES_PLB_E_PULL, .op_mode = IR_BSNES_OP_MODE, .op_rmw = IR_BSNES_OP_RMW, .prog = IR_BSNES_PROGS }
#define IR_FPGA_INIT { \
  .idle_after = IR_FPGA_IDLE_AFTER, .idle_irq = IR_FPGA_IDLE_IRQ, .idle_end = IR_FPGA_IDLE_END, \
  .dpx_e_ptr = IR_FPGA_DPX_E_PTR, .rmw_e_internal = IR_FPGA_RMW_E_INTERNAL, .entry_ends_wait = IR_FPGA_ENTRY_ENDS_WAIT, \
  .int_p_and = { IR_FPGA_INT_P_AND_IRQ, IR_FPGA_INT_P_AND_NMI, IR_FPGA_INT_P_AND_BRK, IR_FPGA_INT_P_AND_COP }, \
  .int_p_or = { IR_FPGA_INT_P_OR_IRQ, IR_FPGA_INT_P_OR_NMI, IR_FPGA_INT_P_OR_BRK, IR_FPGA_INT_P_OR_COP }, \
  .plb_e_pull = IR_FPGA_PLB_E_PULL, .op_mode = IR_FPGA_OP_MODE, .op_rmw = IR_FPGA_OP_RMW, .prog = IR_FPGA_PROGS }
#define IR_MESENCE_INIT { \
  .idle_after = IR_MESENCE_IDLE_AFTER, .idle_irq = IR_MESENCE_IDLE_IRQ, .idle_end = IR_MESENCE_IDLE_END, \
  .dpx_e_ptr = IR_MESENCE_DPX_E_PTR, .rmw_e_internal = IR_MESENCE_RMW_E_INTERNAL, .entry_ends_wait = IR_MESENCE_ENTRY_ENDS_WAIT, \
  .int_p_and = { IR_MESENCE_INT_P_AND_IRQ, IR_MESENCE_INT_P_AND_NMI, IR_MESENCE_INT_P_AND_BRK, IR_MESENCE_INT_P_AND_COP }, \
  .int_p_or = { IR_MESENCE_INT_P_OR_IRQ, IR_MESENCE_INT_P_OR_NMI, IR_MESENCE_INT_P_OR_BRK, IR_MESENCE_INT_P_OR_COP }, \
  .plb_e_pull = IR_MESENCE_PLB_E_PULL, .op_mode = IR_MESENCE_OP_MODE, .op_rmw = IR_MESENCE_OP_RMW, .prog = IR_MESENCE_PROGS }

/* R2: the mode of each opcode (the decoder's old s_decodeClass; the _W forms are the store / read-modify-write forms of the indexed modes the interpreter always called with write = true). */
#define IR_BSNES_OP_MODE { \
  IR_M_DECLINE, IR_M_IDX, IR_M_DECLINE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PUSH1, IR_M_NONE, IR_M_NONE, IR_M_PUSHN2, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DP, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_JSR, IR_M_IDX, IR_M_JSL, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PULL1, IR_M_NONE, IR_M_NONE, IR_M_PULLN2, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_RTI, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_MV, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PHM, IR_M_NONE, IR_M_NONE, IR_M_PUSH1, IR_M_NONE, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_MV, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PHX, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_PULL2, IR_M_IDX, IR_M_PUSHN2, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PLM, IR_M_NONE, IR_M_NONE, IR_M_RTL, IR_M_IND, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PLX, IR_M_NONE, IR_M_IAX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_REL, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_PUSH1, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY_W, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPY, IR_M_ILY, IR_M_NONE, IR_M_ABY_W, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABX_W, IR_M_ABX_W, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_PLB, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPY, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX, IR_M_ABY, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_DECLINE, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_PEI, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PHX, IR_M_DECLINE, IR_M_IAL, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_PUSHN2, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PLX, IR_M_NONE, IR_M_JSRIAX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, }
/* R2: the 8-bit memory read-modify-write opcodes (ASL LSR ROL ROR INC DEC TSB TRB at dp, dp,X, abs, abs,X): their internal cycle is the rmw_e_internal row (emulation mode only). */
#define IR_BSNES_OP_RMW { [0x04]=1, [0x06]=1, [0x0c]=1, [0x0e]=1, [0x14]=1, [0x16]=1, [0x1c]=1, [0x1e]=1, [0x26]=1, [0x2e]=1, [0x36]=1, [0x3e]=1, [0x46]=1, [0x4e]=1, [0x56]=1, [0x5e]=1, [0x66]=1, [0x6e]=1, [0x76]=1, [0x7e]=1, [0xc6]=1, [0xce]=1, [0xd6]=1, [0xde]=1, [0xe6]=1, [0xee]=1, [0xf6]=1, [0xfe]=1 }
/* R2 mode programs (insn_rules.h): the order of the accesses an addressing mode makes up to its target, from the interpreter's adr* functions (unchanged order and conditions) and the
 * decoder's class formulas. Shared by every engine (no engine differs in them; the one engine-dependent address, the (dp,X) pointer, is the rule IR_A_DPX_E reading dpx_e_ptr).
 * bsnes v115 processor/wdc65816/memory.cpp readDirect/readBank/readLong/readStack (the address forms), instructions-read.cpp / -write.cpp / -modify.cpp (the order of the idle cycles);
 * WDC W65C816S data sheet table 5-7 (the D.l != 0 cycle, the index cycle on a page cross or 16-bit index, the write forms' always-taken index cycle). The old copies (interp816.c adr*,
 * s_decodeClass and the decoder's formulas, emit.py adr()) are deleted; the conformance traces (tests/interp/golden) pin the result. */
#define IR_S_OP(n) { IR_K_OPERAND, 0, 0, (n) }
#define IR_S_CYC(c) { IR_K_CYC, (c), 0, 0 }
#define IR_S_IDLE(c) { IR_K_IDLE, (c), 0, 0 }
#define IR_S_PTR(r, n) { IR_K_PTR, 0, (r), (n) }
#define IR_S_PTRX(r, n) { IR_K_PTRX, 0, (r), (n) }
#define IR_S_TGT(r) { IR_K_TGT, 0, (r), 0 }
#define IR_S_XTRA(c) { IR_K_EXTRA, (c), 0, 0 }
#define IR_S_BR(c) { IR_K_BRANCH, (c), 0, 0 }
#define IR_S_PUSH(a, c) { IR_K_PUSH, (c), 0, (a) }
#define IR_S_PULL(a, c) { IR_K_PULL, (c), 0, (a) }
#define IR_S_DL IR_S_OP(1), IR_S_CYC(IR_C_DL), IR_S_IDLE(IR_C_DL)   /* a direct-page operand byte, then the D.l != 0 cycle */
#define IR_BSNES_PROGS { \
  [IR_M_DECLINE] = {{ { IR_K_DECLINE, 0, 0, 0 } }}, \
  [IR_M_REL] = {{ IR_S_BR(IR_C_E_BRANCH_CROSS) }}, \
  [IR_M_MV] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_MV_SRC, 1), IR_S_PTRX(IR_A_MV_DST, 1) }}, \
  [IR_M_DP] = {{ IR_S_DL, IR_S_TGT(IR_A_DP) }}, \
  [IR_M_DPX] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_DP6502_X) }}, \
  [IR_M_DPY] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_DP6502_Y) }}, \
  [IR_M_IDP] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_IDX] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_PTR(IR_A_DPX_E, 2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_IDY] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_CYC(IR_C_XC_Y), IR_S_IDLE(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_IDY_W] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_IDL] = {{ IR_S_DL, IR_S_PTR(IR_A_DP, 3), IR_S_TGT(IR_A_LONG) }}, \
  [IR_M_ILY] = {{ IR_S_DL, IR_S_PTR(IR_A_DP, 3), IR_S_TGT(IR_A_LONG_Y) }}, \
  [IR_M_SR] = {{ IR_S_OP(1), IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_SP) }}, \
  [IR_M_ISY] = {{ IR_S_OP(1), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTR(IR_A_SP, 2), IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABS] = {{ IR_S_OP(2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_ABX] = {{ IR_S_OP(2), IR_S_CYC(IR_C_XC_X), IR_S_IDLE(IR_C_XC_X), IR_S_TGT(IR_A_BANK_X) }}, \
  [IR_M_ABY] = {{ IR_S_OP(2), IR_S_CYC(IR_C_XC_Y), IR_S_IDLE(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABX_W] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_X), IR_S_TGT(IR_A_BANK_X) }}, \
  [IR_M_ABY_W] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABL] = {{ IR_S_OP(3), IR_S_TGT(IR_A_LONG) }}, \
  [IR_M_ALX] = {{ IR_S_OP(3), IR_S_TGT(IR_A_LONG_X) }}, \
  [IR_M_IND] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_ABS16, 2) }}, \
  [IR_M_IAL] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_ABS16, 3) }}, \
  [IR_M_IAX] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTRX(IR_A_K_X, 2) }}, \
  [IR_M_PEI] = {{ IR_S_DL, IR_S_TGT(IR_A_DP), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_JSR] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, 0) }}, \
  [IR_M_JSL] = {{ IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_JSRIAX] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTRX(IR_A_K_X, 2), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_RTI] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_NOT_E) }}, \
  [IR_M_RTL] = {{ IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0) }}, \
  [IR_M_PUSH1] = {{ IR_S_PUSH(IR_ST_STEP, 0) }}, \
  [IR_M_PUSHN2] = {{ IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_PULL1] = {{ IR_S_PULL(IR_ST_STEP, 0) }}, \
  [IR_M_PLB] = {{ IR_S_PULL(IR_ST_PLB, 0) }}, \
  [IR_M_PULLN2] = {{ IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0) }}, \
  [IR_M_PULL2] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0) }}, \
  [IR_M_PHM] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, IR_C_M16) }}, \
  [IR_M_PHX] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, IR_C_X16) }}, \
  [IR_M_PLM] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_M16) }}, \
  [IR_M_PLX] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_X16) }} }


/* fpga: its OWN copy of the R1/R2 rows (text equal to the bsnes rows today; no engine reads another engine's macro, em_model.h). */
#define IR_FPGA_IDLE_AFTER { \
  [0x08]=1,[0x0a]=1,[0x0b]=1,[0x18]=1,[0x1a]=1,[0x1b]=1,[0x28]=2,[0x2a]=1,[0x2b]=2, \
  [0x38]=1,[0x3a]=1,[0x3b]=1,[0x40]=2,[0x48]=1,[0x4a]=1,[0x4b]=1,[0x58]=1,[0x5a]=1, \
  [0x5b]=1,[0x60]=2,[0x68]=2,[0x6a]=1,[0x6b]=2,[0x78]=1,[0x7a]=2,[0x7b]=1,[0x88]=1, \
  [0x8a]=1,[0x8b]=1,[0x98]=1,[0x9a]=1,[0x9b]=1,[0xa8]=1,[0xaa]=1,[0xab]=2,[0xb8]=1, \
  [0xba]=1,[0xbb]=1,[0xc8]=1,[0xca]=1,[0xcb]=2,[0xd8]=1,[0xda]=1,[0xdb]=2,[0xe8]=1, \
  [0xea]=1,[0xeb]=2,[0xf8]=1,[0xfa]=2,[0xfb]=1 }
#define IR_FPGA_IDLE_IRQ { \
  [0x18]=1,[0x38]=1,[0x58]=1,[0x78]=1,[0xb8]=1,[0xd8]=1,[0xf8]=1, \
  [0xaa]=1,[0xa8]=1,[0x8a]=1,[0x9b]=1,[0x98]=1,[0xbb]=1,[0x5b]=1,[0x1b]=1,[0x7b]=1,[0x3b]=1,[0xba]=1,[0x9a]=1, \
  [0x1a]=1,[0x3a]=1,[0xe8]=1,[0xc8]=1,[0xca]=1,[0x88]=1,[0x0a]=1,[0x4a]=1,[0x2a]=1,[0x6a]=1,[0xea]=1,[0xfb]=1 }
#define IR_FPGA_IDLE_END { [0x44]=2,[0x54]=2,[0x60]=1,[0x80]=1,[0x82]=1,[0xc2]=1,[0xe2]=1 }
#define IR_FPGA_OP_MODE { \
  IR_M_DECLINE, IR_M_IDX, IR_M_DECLINE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PUSH1, IR_M_NONE, IR_M_NONE, IR_M_PUSHN2, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DP, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_JSR, IR_M_IDX, IR_M_JSL, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PULL1, IR_M_NONE, IR_M_NONE, IR_M_PULLN2, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_RTI, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_MV, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PHM, IR_M_NONE, IR_M_NONE, IR_M_PUSH1, IR_M_NONE, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_MV, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PHX, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_PULL2, IR_M_IDX, IR_M_PUSHN2, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PLM, IR_M_NONE, IR_M_NONE, IR_M_RTL, IR_M_IND, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PLX, IR_M_NONE, IR_M_IAX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_REL, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_PUSH1, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY_W, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPY, IR_M_ILY, IR_M_NONE, IR_M_ABY_W, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABX_W, IR_M_ABX_W, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_PLB, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPY, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX, IR_M_ABY, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_DECLINE, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_PEI, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PHX, IR_M_DECLINE, IR_M_IAL, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_PUSHN2, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PLX, IR_M_NONE, IR_M_JSRIAX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, }
#define IR_FPGA_OP_RMW { [0x04]=1, [0x06]=1, [0x0c]=1, [0x0e]=1, [0x14]=1, [0x16]=1, [0x1c]=1, [0x1e]=1, [0x26]=1, [0x2e]=1, [0x36]=1, [0x3e]=1, [0x46]=1, [0x4e]=1, [0x56]=1, [0x5e]=1, [0x66]=1, [0x6e]=1, [0x76]=1, [0x7e]=1, [0xc6]=1, [0xce]=1, [0xd6]=1, [0xde]=1, [0xe6]=1, [0xee]=1, [0xf6]=1, [0xfe]=1 }
#define IR_FPGA_PROGS { \
  [IR_M_DECLINE] = {{ { IR_K_DECLINE, 0, 0, 0 } }}, \
  [IR_M_REL] = {{ IR_S_BR(IR_C_E_BRANCH_CROSS) }}, \
  [IR_M_MV] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_MV_SRC, 1), IR_S_PTRX(IR_A_MV_DST, 1) }}, \
  [IR_M_DP] = {{ IR_S_DL, IR_S_TGT(IR_A_DP) }}, \
  [IR_M_DPX] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_DP6502_X) }}, \
  [IR_M_DPY] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_DP6502_Y) }}, \
  [IR_M_IDP] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_IDX] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_PTR(IR_A_DPX_E, 2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_IDY] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_CYC(IR_C_XC_Y), IR_S_IDLE(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_IDY_W] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_IDL] = {{ IR_S_DL, IR_S_PTR(IR_A_DP, 3), IR_S_TGT(IR_A_LONG) }}, \
  [IR_M_ILY] = {{ IR_S_DL, IR_S_PTR(IR_A_DP, 3), IR_S_TGT(IR_A_LONG_Y) }}, \
  [IR_M_SR] = {{ IR_S_OP(1), IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_SP) }}, \
  [IR_M_ISY] = {{ IR_S_OP(1), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTR(IR_A_SP, 2), IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABS] = {{ IR_S_OP(2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_ABX] = {{ IR_S_OP(2), IR_S_CYC(IR_C_XC_X), IR_S_IDLE(IR_C_XC_X), IR_S_TGT(IR_A_BANK_X) }}, \
  [IR_M_ABY] = {{ IR_S_OP(2), IR_S_CYC(IR_C_XC_Y), IR_S_IDLE(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABX_W] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_X), IR_S_TGT(IR_A_BANK_X) }}, \
  [IR_M_ABY_W] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABL] = {{ IR_S_OP(3), IR_S_TGT(IR_A_LONG) }}, \
  [IR_M_ALX] = {{ IR_S_OP(3), IR_S_TGT(IR_A_LONG_X) }}, \
  [IR_M_IND] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_ABS16, 2) }}, \
  [IR_M_IAL] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_ABS16, 3) }}, \
  [IR_M_IAX] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTRX(IR_A_K_X, 2) }}, \
  [IR_M_PEI] = {{ IR_S_DL, IR_S_TGT(IR_A_DP), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_JSR] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, 0) }}, \
  [IR_M_JSL] = {{ IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_JSRIAX] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTRX(IR_A_K_X, 2), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_RTI] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_NOT_E) }}, \
  [IR_M_RTL] = {{ IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0) }}, \
  [IR_M_PUSH1] = {{ IR_S_PUSH(IR_ST_STEP, 0) }}, \
  [IR_M_PUSHN2] = {{ IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_PULL1] = {{ IR_S_PULL(IR_ST_STEP, 0) }}, \
  [IR_M_PLB] = {{ IR_S_PULL(IR_ST_PLB, 0) }}, \
  [IR_M_PULLN2] = {{ IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0) }}, \
  [IR_M_PULL2] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0) }}, \
  [IR_M_PHM] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, IR_C_M16) }}, \
  [IR_M_PHX] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, IR_C_X16) }}, \
  [IR_M_PLM] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_M16) }}, \
  [IR_M_PLX] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_X16) }} }

/* mesence: its OWN copy of the R1/R2 rows (text equal to the bsnes rows today; no engine reads another engine's macro, em_model.h). */
#define IR_MESENCE_IDLE_AFTER { \
  [0x08]=1,[0x0a]=1,[0x0b]=1,[0x18]=1,[0x1a]=1,[0x1b]=1,[0x28]=2,[0x2a]=1,[0x2b]=2, \
  [0x38]=1,[0x3a]=1,[0x3b]=1,[0x40]=2,[0x48]=1,[0x4a]=1,[0x4b]=1,[0x58]=1,[0x5a]=1, \
  [0x5b]=1,[0x60]=2,[0x68]=2,[0x6a]=1,[0x6b]=2,[0x78]=1,[0x7a]=2,[0x7b]=1,[0x88]=1, \
  [0x8a]=1,[0x8b]=1,[0x98]=1,[0x9a]=1,[0x9b]=1,[0xa8]=1,[0xaa]=1,[0xab]=2,[0xb8]=1, \
  [0xba]=1,[0xbb]=1,[0xc8]=1,[0xca]=1,[0xcb]=2,[0xd8]=1,[0xda]=1,[0xdb]=2,[0xe8]=1, \
  [0xea]=1,[0xeb]=2,[0xf8]=1,[0xfa]=2,[0xfb]=1 }
#define IR_MESENCE_IDLE_IRQ { \
  [0x18]=1,[0x38]=1,[0x58]=1,[0x78]=1,[0xb8]=1,[0xd8]=1,[0xf8]=1, \
  [0xaa]=1,[0xa8]=1,[0x8a]=1,[0x9b]=1,[0x98]=1,[0xbb]=1,[0x5b]=1,[0x1b]=1,[0x7b]=1,[0x3b]=1,[0xba]=1,[0x9a]=1, \
  [0x1a]=1,[0x3a]=1,[0xe8]=1,[0xc8]=1,[0xca]=1,[0x88]=1,[0x0a]=1,[0x4a]=1,[0x2a]=1,[0x6a]=1,[0xea]=1,[0xfb]=1 }
#define IR_MESENCE_IDLE_END { [0x44]=2,[0x54]=2,[0x60]=1,[0x80]=1,[0x82]=1,[0xc2]=1,[0xe2]=1 }
#define IR_MESENCE_OP_MODE { \
  IR_M_DECLINE, IR_M_IDX, IR_M_DECLINE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PUSH1, IR_M_NONE, IR_M_NONE, IR_M_PUSHN2, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DP, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_JSR, IR_M_IDX, IR_M_JSL, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PULL1, IR_M_NONE, IR_M_NONE, IR_M_PULLN2, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_RTI, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_MV, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PHM, IR_M_NONE, IR_M_NONE, IR_M_PUSH1, IR_M_NONE, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_MV, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PHX, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_PULL2, IR_M_IDX, IR_M_PUSHN2, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_PLM, IR_M_NONE, IR_M_NONE, IR_M_RTL, IR_M_IND, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PLX, IR_M_NONE, IR_M_IAX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_REL, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_PUSH1, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY_W, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPY, IR_M_ILY, IR_M_NONE, IR_M_ABY_W, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABX_W, IR_M_ABX_W, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_PLB, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_DPX, IR_M_DPX, IR_M_DPY, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_NONE, IR_M_NONE, IR_M_ABX, IR_M_ABX, IR_M_ABY, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_DECLINE, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_PEI, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PHX, IR_M_DECLINE, IR_M_IAL, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, \
  IR_M_NONE, IR_M_IDX, IR_M_NONE, IR_M_SR, IR_M_DP, IR_M_DP, IR_M_DP, IR_M_IDL, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_NONE, IR_M_ABS, IR_M_ABS, IR_M_ABS, IR_M_ABL, \
  IR_M_REL, IR_M_IDY, IR_M_IDP, IR_M_ISY, IR_M_PUSHN2, IR_M_DPX, IR_M_DPX, IR_M_ILY, IR_M_NONE, IR_M_ABY, IR_M_PLX, IR_M_NONE, IR_M_JSRIAX, IR_M_ABX, IR_M_ABX_W, IR_M_ALX, }
#define IR_MESENCE_OP_RMW { [0x04]=1, [0x06]=1, [0x0c]=1, [0x0e]=1, [0x14]=1, [0x16]=1, [0x1c]=1, [0x1e]=1, [0x26]=1, [0x2e]=1, [0x36]=1, [0x3e]=1, [0x46]=1, [0x4e]=1, [0x56]=1, [0x5e]=1, [0x66]=1, [0x6e]=1, [0x76]=1, [0x7e]=1, [0xc6]=1, [0xce]=1, [0xd6]=1, [0xde]=1, [0xe6]=1, [0xee]=1, [0xf6]=1, [0xfe]=1 }
#define IR_MESENCE_PROGS { \
  [IR_M_DECLINE] = {{ { IR_K_DECLINE, 0, 0, 0 } }}, \
  [IR_M_REL] = {{ IR_S_BR(IR_C_E_BRANCH_CROSS) }}, \
  [IR_M_MV] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_MV_SRC, 1), IR_S_PTRX(IR_A_MV_DST, 1) }}, \
  [IR_M_DP] = {{ IR_S_DL, IR_S_TGT(IR_A_DP) }}, \
  [IR_M_DPX] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_DP6502_X) }}, \
  [IR_M_DPY] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_DP6502_Y) }}, \
  [IR_M_IDP] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_IDX] = {{ IR_S_DL, IR_S_IDLE(IR_C_ALWAYS), IR_S_PTR(IR_A_DPX_E, 2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_IDY] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_CYC(IR_C_XC_Y), IR_S_IDLE(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_IDY_W] = {{ IR_S_DL, IR_S_PTR(IR_A_DP6502, 2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_IDL] = {{ IR_S_DL, IR_S_PTR(IR_A_DP, 3), IR_S_TGT(IR_A_LONG) }}, \
  [IR_M_ILY] = {{ IR_S_DL, IR_S_PTR(IR_A_DP, 3), IR_S_TGT(IR_A_LONG_Y) }}, \
  [IR_M_SR] = {{ IR_S_OP(1), IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_SP) }}, \
  [IR_M_ISY] = {{ IR_S_OP(1), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTR(IR_A_SP, 2), IR_S_IDLE(IR_C_ALWAYS), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABS] = {{ IR_S_OP(2), IR_S_TGT(IR_A_BANK) }}, \
  [IR_M_ABX] = {{ IR_S_OP(2), IR_S_CYC(IR_C_XC_X), IR_S_IDLE(IR_C_XC_X), IR_S_TGT(IR_A_BANK_X) }}, \
  [IR_M_ABY] = {{ IR_S_OP(2), IR_S_CYC(IR_C_XC_Y), IR_S_IDLE(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABX_W] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_X), IR_S_TGT(IR_A_BANK_X) }}, \
  [IR_M_ABY_W] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_XTRA(IR_C_XC_Y), IR_S_TGT(IR_A_BANK_Y) }}, \
  [IR_M_ABL] = {{ IR_S_OP(3), IR_S_TGT(IR_A_LONG) }}, \
  [IR_M_ALX] = {{ IR_S_OP(3), IR_S_TGT(IR_A_LONG_X) }}, \
  [IR_M_IND] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_ABS16, 2) }}, \
  [IR_M_IAL] = {{ IR_S_OP(2), IR_S_PTRX(IR_A_ABS16, 3) }}, \
  [IR_M_IAX] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTRX(IR_A_K_X, 2) }}, \
  [IR_M_PEI] = {{ IR_S_DL, IR_S_TGT(IR_A_DP), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_JSR] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, 0) }}, \
  [IR_M_JSL] = {{ IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_JSRIAX] = {{ IR_S_OP(2), IR_S_IDLE(IR_C_ALWAYS), IR_S_PTRX(IR_A_K_X, 2), IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_RTI] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_NOT_E) }}, \
  [IR_M_RTL] = {{ IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0) }}, \
  [IR_M_PUSH1] = {{ IR_S_PUSH(IR_ST_STEP, 0) }}, \
  [IR_M_PUSHN2] = {{ IR_S_PUSH(IR_ST_NATIVE, 0), IR_S_PUSH(IR_ST_NATIVE, 0) }}, \
  [IR_M_PULL1] = {{ IR_S_PULL(IR_ST_STEP, 0) }}, \
  [IR_M_PLB] = {{ IR_S_PULL(IR_ST_PLB, 0) }}, \
  [IR_M_PULLN2] = {{ IR_S_PULL(IR_ST_NATIVE, 0), IR_S_PULL(IR_ST_NATIVE, 0) }}, \
  [IR_M_PULL2] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, 0) }}, \
  [IR_M_PHM] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, IR_C_M16) }}, \
  [IR_M_PHX] = {{ IR_S_PUSH(IR_ST_STEP, 0), IR_S_PUSH(IR_ST_STEP, IR_C_X16) }}, \
  [IR_M_PLM] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_M16) }}, \
  [IR_M_PLX] = {{ IR_S_PULL(IR_ST_STEP, 0), IR_S_PULL(IR_ST_STEP, IR_C_X16) }} }

/* The compiled instances (the interpreter's per-engine variants read these as constants). fpga is the bsnes object. */
static const InsnRules insn_rules_bsnes = IR_BSNES_INIT;
static const InsnRules insn_rules_mesence = IR_MESENCE_INIT;
static const InsnRules insn_rules_fpga = IR_FPGA_INIT;   /* run by the bsnes variant's code (Interp816Ops "fpga"): the rows that differ from bsnes are read at run time, not folded */
#endif

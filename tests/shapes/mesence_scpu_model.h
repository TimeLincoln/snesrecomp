/* mesence_scpu_model.h: an independent model of MesenCE's S-CPU access sequence (nesdev-org/MesenCE 7756516, Core/SNES/), written from the cited
 * lines of the source (behavior only, nothing copied): the kind of every bus cycle of every opcode, per mode and extra.
 *
 * Kinds: F opcode fetch, O operand fetch, R data read, W data write, s stack pull, p stack push, I internal cycle,
 *        D dummy write (the old value written back), q read of PC in place of an internal cycle (IdleOrRead with an interrupt pending).
 * Cites (file:line of MesenCE):
 *   SnesCpu.Shared.h:36-297 RunOp (opmap), :388-396 IdleOrRead, :398-410 operand reads, SnesCpu.cpp:28-43 Exec, :98-111 IdleOrDummyWrite,
 *   SnesCpu.Instructions.h:232-246 BranchRelative, :284-305 REP/SEP, :352-369 IncDec, :414-563 jumps and interrupts, :653-730 shifts (RMW),
 *   :735-790 MVN/MVP, :792-1000 push/pull/load/store, :1031-1074 TRB/TSB, :1136-1141 XBA, :1175-1197 STP/WAI,
 *   :1199-1389 addressing modes (index idle: isWrite || !IndexMode8 || page cross; DL idle in ReadDirectOperandByte :1271-1279).
 * Modes as the shape table: 0 emulation, 1 native M1X1, 2 native M1X0, 3 native M0X1, 4 native M0X0. Extras: 1 DL, 2 CROSS, 4 TAKEN. */
#ifndef MESENCE_SCPU_MODEL_H
#define MESENCE_SCPU_MODEL_H
#include <string.h>
#include "mesence_opmap.h"

typedef struct McCtx { char *o; unsigned n; unsigned e, m8, x8, dl, cross, taken; int irq; } McCtx;
static void mc_put(McCtx *c, char k) { c->o[c->n++] = k; }
static void mc_idle(McCtx *c) { mc_put(c, 'I'); }
/* SnesCpu.Shared.h:388: the 6-clock idle becomes a dummy read of PC when an interrupt will be taken (irq flag = the pending state at that cycle) */
static void mc_idle_or_read(McCtx *c) { mc_put(c, c->irq ? 'q' : 'I'); }
static void mc_dir_operand(McCtx *c) { mc_put(c, 'O'); if (c->dl) mc_idle(c); }   /* Instructions.h:1271-1279 */
static void mc_word(McCtx *c, char k) { mc_put(c, k); mc_put(c, k); }

static int mc_addr_mode(McCtx *c, unsigned am, int *imm) {
  *imm = 0;
  switch (am) {
  case MC_AM_None: break;
  case MC_AM_Abs: case MC_AM_AbsJmp: case MC_AM_BlkMov: mc_word(c, 'O'); break;
  case MC_AM_AbsIdxX_R: case MC_AM_AbsIdxY_R: mc_word(c, 'O'); if (!c->x8 || c->cross) mc_idle(c); break;
  case MC_AM_AbsIdxX_W: case MC_AM_AbsIdxY_W: mc_word(c, 'O'); mc_idle(c); break;
  case MC_AM_AbsLng: case MC_AM_AbsLngIdxX: case MC_AM_AbsLngJmp: mc_word(c, 'O'); mc_put(c, 'O'); break;
  case MC_AM_AbsInd: mc_word(c, 'O'); mc_word(c, 'R'); break;
  case MC_AM_AbsIndLng: mc_word(c, 'O'); mc_word(c, 'R'); mc_put(c, 'R'); break;
  case MC_AM_Acc: case MC_AM_Imp: mc_idle_or_read(c); break;
  case MC_AM_Dir: mc_dir_operand(c); break;
  case MC_AM_DirIdxX: case MC_AM_DirIdxY: mc_dir_operand(c); mc_idle(c); break;
  case MC_AM_DirInd: mc_dir_operand(c); mc_word(c, 'R'); break;
  case MC_AM_DirIdxIndX: mc_dir_operand(c); mc_idle(c); mc_word(c, 'R'); break;
  case MC_AM_DirIndIdxY_R: mc_dir_operand(c); mc_word(c, 'R'); if (!c->x8 || c->cross) mc_idle(c); break;
  case MC_AM_DirIndIdxY_W: mc_dir_operand(c); mc_word(c, 'R'); mc_idle(c); break;
  case MC_AM_DirIndLng: case MC_AM_DirIndLngIdxY: mc_dir_operand(c); mc_word(c, 'R'); mc_put(c, 'R'); break;
  case MC_AM_Imm8: mc_put(c, 'O'); *imm = 1; break;
  case MC_AM_Imm16: mc_word(c, 'O'); *imm = 1; break;
  case MC_AM_ImmM: mc_put(c, 'O'); if (!c->m8) mc_put(c, 'O'); *imm = 1; break;
  case MC_AM_ImmX: mc_put(c, 'O'); if (!c->x8) mc_put(c, 'O'); *imm = 1; break;
  case MC_AM_Rel: mc_put(c, 'O'); break;
  case MC_AM_RelLng: mc_word(c, 'O'); mc_idle(c); break;
  case MC_AM_StkRel: mc_put(c, 'O'); mc_idle(c); break;
  case MC_AM_StkRelIndIdxY: mc_put(c, 'O'); mc_idle(c); mc_word(c, 'R'); mc_idle(c); break;
  default: return -1;
  }
  return 0;
}
static void mc_width(McCtx *c, char k, int eight) { mc_put(c, k); if (!eight) mc_put(c, k); }
static void mc_rmw(McCtx *c) {   /* Instructions.h:352-369, :653-662, :1031-1074 */
  if (c->m8) { mc_put(c, 'R'); mc_put(c, c->e ? 'D' : 'I'); mc_put(c, 'W'); }
  else { mc_word(c, 'R'); mc_idle(c); mc_word(c, 'W'); }
}
static void mc_branch(McCtx *c, int always) {   /* Instructions.h:232-246 */
  if (always || c->taken) { mc_idle(c); if (c->e && c->cross) mc_idle(c); }
}
static void mc_interrupt_push(McCtx *c) {   /* Instructions.h:523-551 after the two wasted cycles */
  if (c->e) { mc_word(c, 'p'); mc_put(c, 'p'); } else { mc_put(c, 'p'); mc_word(c, 'p'); mc_put(c, 'p'); }
  mc_word(c, 'R');
}

/* One instruction of MesenCE: kinds into out (NUL terminated), returns the count; -1 for an unknown opcode. `irq` = an interrupt is pending when IdleOrRead runs. */
static int mc_insn(unsigned opc, unsigned mode, unsigned xs, int irq, char *out) {
  McCtx c; memset(&c, 0, sizeof c);
  c.o = out; c.e = mode == 0; c.m8 = mode <= 2; c.x8 = mode == 0 || mode == 1 || mode == 3;
  c.dl = xs & 1; c.cross = (xs >> 1) & 1; c.taken = (xs >> 2) & 1; c.irq = irq;
  mc_put(&c, 'F');
  int imm;
  if (mc_addr_mode(&c, mc_am[opc], &imm) < 0) return -1;
  switch (mc_op[opc]) {
  case MC_OP_ADC: case MC_OP_AND: case MC_OP_BIT: case MC_OP_CMP: case MC_OP_EOR: case MC_OP_LDA: case MC_OP_ORA: case MC_OP_SBC:
    if (!imm) mc_width(&c, 'R', c.m8);
    break;
  case MC_OP_CPX: case MC_OP_CPY: case MC_OP_LDX: case MC_OP_LDY: if (!imm) mc_width(&c, 'R', c.x8);
    break;
  case MC_OP_STA: case MC_OP_STZ: mc_width(&c, 'W', c.m8); break;
  case MC_OP_STX: case MC_OP_STY: mc_width(&c, 'W', c.x8); break;
  case MC_OP_ASL: case MC_OP_LSR: case MC_OP_ROL: case MC_OP_ROR: case MC_OP_INC: case MC_OP_DEC: case MC_OP_TRB: case MC_OP_TSB: mc_rmw(&c); break;
  case MC_OP_BCC: case MC_OP_BCS: case MC_OP_BEQ: case MC_OP_BMI: case MC_OP_BNE: case MC_OP_BPL: case MC_OP_BVC: case MC_OP_BVS: mc_branch(&c, 0); break;
  case MC_OP_BRA: mc_branch(&c, 1); break;
  case MC_OP_Idle_JSR: mc_idle(&c); mc_word(&c, 'p'); break;                                    /* RunOp 0x20: Idle(); JSR() = PushWord */
  case MC_OP_JSL: mc_word(&c, 'O'); mc_put(&c, 'p'); mc_idle(&c); mc_put(&c, 'O'); mc_word(&c, 'p'); break;   /* Instructions.h:427-443 */
  case MC_OP_JSR_AbsIdxXInd: mc_put(&c, 'O'); mc_word(&c, 'p'); mc_put(&c, 'O'); mc_idle(&c); mc_word(&c, 'R'); break;   /* :464-479 */
  case MC_OP_JMP_AbsIdxXInd: mc_word(&c, 'O'); mc_idle(&c); mc_word(&c, 'R'); break;            /* :452-462 */
  case MC_OP_RTI: mc_idle(&c); mc_idle(&c); mc_word(&c, 's'); mc_put(&c, 's'); if (!c.e) mc_put(&c, 's'); break;
  case MC_OP_RTL: mc_idle(&c); mc_idle(&c); mc_word(&c, 's'); mc_put(&c, 's'); break;
  case MC_OP_RTS: mc_idle(&c); mc_idle(&c); mc_word(&c, 's'); mc_idle(&c); break;
  case MC_OP_BRK: case MC_OP_COP: mc_interrupt_push(&c); break;
  case MC_OP_MVN: case MC_OP_MVP: mc_put(&c, 'R'); mc_put(&c, 'W'); mc_idle(&c); mc_idle(&c); break;
  case MC_OP_PEA: case MC_OP_PER: mc_word(&c, 'p'); break;
  case MC_OP_PEI: mc_word(&c, 'R'); mc_word(&c, 'p'); break;
  case MC_OP_PHA: mc_idle(&c); mc_width(&c, 'p', c.m8); break;
  case MC_OP_PHX: case MC_OP_PHY: mc_idle(&c); mc_width(&c, 'p', c.x8); break;
  case MC_OP_PHB: case MC_OP_PHK: case MC_OP_PHP: mc_idle(&c); mc_put(&c, 'p'); break;
  case MC_OP_PHD: mc_idle(&c); mc_word(&c, 'p'); break;
  case MC_OP_PLA: mc_idle(&c); mc_idle(&c); mc_width(&c, 's', c.m8); break;
  case MC_OP_PLX: case MC_OP_PLY: mc_idle(&c); mc_idle(&c); mc_width(&c, 's', c.x8); break;
  case MC_OP_PLB: case MC_OP_PLP: mc_idle(&c); mc_idle(&c); mc_put(&c, 's'); break;
  case MC_OP_PLD: mc_idle(&c); mc_idle(&c); mc_word(&c, 's'); break;
  case MC_OP_REP: case MC_OP_SEP: mc_idle(&c); break;
  case MC_OP_XBA: mc_idle(&c); break;                                                           /* :1136 (the second idle; the first is Imp's IdleOrRead) */
  default: break;   /* flag ops, transfers, JMP/JML/BRL, NOP, WDM, STP, WAI, accumulator ops: the addressing mode's cycles only */
  }
  out[c.n] = 0;
  return (int)c.n;
}
/* Hardware interrupt entry (Instructions.h:523-551, SnesCpu.cpp:45-60): ReadCode(PC), Idle, then the pushes and the vector. */
static int mc_entry(unsigned mode, char *out) {
  McCtx c; memset(&c, 0, sizeof c); c.o = out; c.e = mode == 0;
  mc_put(&c, 'q'); mc_idle(&c); mc_interrupt_push(&c);
  out[c.n] = 0; return (int)c.n;
}
#endif

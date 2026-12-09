/* ih_oracle.h: the bsnes expectation of one 65816 instruction or interrupt entry (ih_oracle.c). */
#ifndef IH_ORACLE_H
#define IH_ORACLE_H
#include "ih_types.h"

typedef uint8_t (*IhOrcRead)(void *ctx, uint32_t addr24);   /* the memory the instruction reads: the same bytes the core's bus gives */
enum {
  IH_ORC_IDLEIRQ = 1,       /* an interrupt is pending at the last cycle: the 31 idleIRQ opcodes read PC there instead of an internal cycle */
  IH_ORC_E_ENTRY_B = 2      /* the E-mode interrupt entry pushes P with bit 4 set (a model's difference; bsnes clears it) */
};
typedef struct IhOrcResult {
  IhEv ev[IH_MAXEV]; unsigned n;   /* the bus events in order */
  IhRegs after;
  uint8_t op;
  int skip_regs;                   /* decimal ADC/SBC: register results are audited separately (ih_orc_bcd) */
  int wait_insn;                   /* WAI/STP: only the fetch and two internal cycles are specified; the wait is the scheduler's event */
} IhOrcResult;

void ih_orc_insn(const IhRegs *in, IhOrcRead rd, void *ctx, unsigned opts, IhOrcResult *out);
void ih_orc_interrupt(const IhRegs *in, int nmi, IhOrcRead rd, void *ctx, unsigned opts, IhOrcResult *out);
uint8_t ih_orc_pack_p(const IhRegs *g);
void ih_orc_bcd(int sbc, int wide, unsigned a_bcd, unsigned b_bcd, int carry_in, uint16_t *res_bcd, int *carry_out);
#endif


#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "spc.h"
#include "apu.h"

// addressing modes and opcode functions not declared, only used after defintions

#ifdef SNESRECOMP_SPC_BUS_LOG
/* Test seam (tests/spc, the FPGA microtest harness): every bus access of a run, with its hardware cycle. */
extern void spc_busLog(uint8_t idx, uint8_t cycle, uint16_t adr, int write, uint8_t val);
#endif

/* TEST at its power-on value (apu.h pad[0] == 0): a read of RAM outside $F0-$FF and the IPL window ($FFC0 up, readable
 * after reset) is the plain array access; the write has no side effect outside $F0-$FF either, except for the
 * diagnostic and trace hooks of apu_cpuWrite (when built in, the write goes through it). */
#define SPC_PLAIN_ADR(adr) (((uint16_t)((adr) - 0xf0u) >= 0x10u) & ((adr) < 0xffc0u))
#define SPC_PLAIN_READ(apu, adr) (SPC_PLAIN_ADR(adr) ? (apu)->ram[adr] : apu_cpuRead((apu), (adr)))
#if !SNESRECOMP_TRACE && !SNESRECOMP_SPC_DIAGNOSTICS
#define SPC_PLAIN_WRITE_OK 1
#else
#define SPC_PLAIN_WRITE_OK 0
#endif

#ifdef SNESRECOMP_SPC_BUS_LOG
/* Test seams (tests/spc): spc_pathLog is called once per opcode run with the variant chosen (1 general, 0 fast; weak,
 * the default does nothing), and a nonzero g_spc_forceGeneral selects the general variant whatever TEST holds, which
 * is the reference the fast variant must match byte for byte. */
__attribute__((weak)) void spc_pathLog(int general) { (void)general; }
int g_spc_forceGeneral;
#endif

/* Opt-in SPC instruction trace (SNESRECOMP_SPC_TRACE=1): ring of the last
 * executed (pc, opcode) pairs, dumped when the core halts on SLEEP/STOP so
 * the exact path into the halt can be inspected. */
#define SPC_TRACE_RING 65536
static uint16_t s_spc_trace_pc[SPC_TRACE_RING];
static uint8_t s_spc_trace_op[SPC_TRACE_RING];
static uint32_t s_spc_trace_head = 0;
static uint32_t s_spc_trace_count = 0;
static int s_spc_trace_on = -1;


#define SPC_GENERAL 1
#include "spc_core.inc"
#undef SPC_GENERAL
#define SPC_GENERAL 0
#include "spc_core.inc"
#undef SPC_GENERAL

Spc* spc_init(Apu* apu) {
  Spc* spc = calloc(1, sizeof(Spc));  /* zero padding: saveload/co-sim hash determinism */
  spc->apu = apu;
  spc->access = apu_busAccess;   /* the bus owner (apu.c); the new core's wrapper replaces it */
  return spc;
}

void spc_free(Spc* spc) {
  free(spc);
}

void spc_reset(Spc* spc) {
  spc->a = 0;
  spc->x = 0;
  spc->y = 0;
  spc->sp = 0;
  spc->pc = spc_read_g(spc, 0xfffe) | (spc_read_g(spc, 0xffff) << 8);
  spc->c = false;
  spc->z = false;
  spc->v = false;
  spc->n = false;
  spc->i = false;
  spc->h = false;
  spc->p = false;
  spc->b = false;
  spc->stopped = false;
  spc->cyclesUsed = 0;
  spc->busIdx = 0;
  spc->opPc = 0;
  spc->op = 0;
  spc->accessCycle = 0;
  spc->dry = false;
  spc->dryLastPort = -1;
  spc->dryLastPortRead = -1;
  spc->dryWrites = 0;
  memset(spc->dryPortWrite, 0, sizeof(spc->dryPortWrite));
  spc->dryPortWrites = 0;
}

void spc_saveload(Spc *spc, SaveLoadInfo *sli) {
  sli->func(sli, &spc->a, offsetof(Spc, cyclesUsed) - offsetof(Spc, a));
  /* An opcode's bus effects can lead its remaining clocks. Retain its
   * access cursor beside the APU's timer/DSP advance debt. Probe-only
   * fields starting at dry are temporary and stay outside the snapshot. */
  sli->func(sli, &spc->cyclesUsed, offsetof(Spc, dry) - offsetof(Spc, cyclesUsed));
}

/* The hardware cycle of the last port access of the next opcode (the access steps of the cost table, through the bus owner), as the dry run saw it; -1 for none.
 * *op and *taken: the opcode and its branch outcome, for the owner's cap by the opcode's steps (apu.c apu_holdOpcode). */
int spc_probePortCycle(Spc* spc, uint8_t *op, bool *taken, int *lastRead) {
  if (spc->stopped) return -1;
  Spc saved = *spc;
  spc->dry = true;
  spc->busIdx = 0;
  spc->dryLastPort = -1;
  spc->dryLastPortRead = -1;
  spc->dryWrites = 0;
  spc->dryPortWrites = 0;
  spc->taken = false;
  spc->op = spc_read_g(spc, spc->pc);  /* the bus owner's step table needs the opcode */
  spc->busIdx = 0;
  spc->costAcc = spc->tickAcc = 0;   /* the wait-state accounting starts with the opcode, not with that look-ahead read (the struct is restored below) */
  uint8_t opcode = spc_readOpcode_g(spc);
  spc_doOpcode_g(spc, opcode);
  const int last = spc->dryLastPort;
  if (lastRead) *lastRead = spc->dryLastPortRead;
  *op = opcode; *taken = spc->taken;
  *spc = saved;
  return last;
}

/* The variants, for the run loops (apu.c, apu_native.inc), which choose once per entry from TEST (the stored form in apu.h
 * pad[0], zero at power-on, after a reset and in an older state) and again when an opcode reports a change: the fast
 * variant has no wait-state test per access, no probe-run branches and reads and writes plain RAM directly. The opcodes
 * that can make an access after writing $F0 (INCW, DECW, MOVW, DBNZ on a direct-page byte) run in the general variant
 * from inside the fast one. */
void spc_runOpcodeFast(Spc* spc) {
#ifdef SNESRECOMP_SPC_BUS_LOG
  spc_pathLog(0);
#endif
  spc_run_f(spc);
}

void spc_runOpcodeGeneral(Spc* spc) {
#ifdef SNESRECOMP_SPC_BUS_LOG
  spc_pathLog(1);
#endif
  spc_run_g(spc);
}

/* One opcode with the variant chosen from TEST now (single steps). */
void spc_runOpcode(Spc* spc) {
#ifdef SNESRECOMP_SPC_BUS_LOG
  const int general = spc->apu->pad[0] != 0 || g_spc_forceGeneral;
#else
  const int general = spc->apu->pad[0] != 0;
#endif
  if (general) spc_runOpcodeGeneral(spc); else spc_runOpcodeFast(spc);
}

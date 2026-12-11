#ifndef SPC_H
#define SPC_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct Spc Spc;

#include "apu.h"
#include "saveload.h"

struct Spc {
  Apu* apu;
  // registers
  uint8_t a;
  uint8_t x;
  uint8_t y;
  uint8_t sp;
  uint16_t pc;
  // flags
  bool c;
  bool z;
  bool v;
  bool n;
  bool i;
  bool h;
  bool p;
  bool b;
  // stopping
  bool stopped;
  // internal use
  uint8_t cyclesUsed; // the cycles the opcode was charged: set by the cost owner after the run (apu.c apu_chargeOpcode, the new core's core_apu.c); the leaf charges no time
  /* Access timing (saved with the remaining opcode clocks). The core runs an opcode
   * at its first clock; busIdx numbers its bus accesses so a port access can
   * be placed on its own cycle (apu.c: port lookahead and hold). */
  uint8_t busIdx;
  uint16_t opPc;        /* address of the running opcode */
  uint8_t op;
  uint8_t accessCycle;  /* cycle of the access in progress */
  bool dry;             /* probe run: no side effects, port accesses recorded */
  int8_t dryLastPort;   /* latest port ($F4-$F7) access cycle seen in a probe, -1 none */
  int8_t dryLastPortRead;   /* the latest of them that is a read, -1 none */
  uint8_t dryWrites;    /* writes seen in a probe */
  int8_t dryPortWrite[4]; /* write ordinal of each port write in a probe */
  uint8_t dryPortWrites;
  /* Wait-state accounting of the running opcode (TEST bits 4-7, apu.c): cost and timer ticks so far. */
  uint16_t costAcc;
  uint16_t tickAcc;
  /* Timer ticks of each cycle of the running opcode under wait states (host scratch, not serialized): a timer access
   * on cycle k sees the ticks of cycles 0..k (apu.c apu_timersTo). */
  uint8_t cycTick[16];
  /* With wait states selected and the execution model's apu_wait_scaled: the SPC cycle (from the opcode's first) the access in progress lands on as a write or
   * a $F3 access (the last cycle of its wait) and as a $F4-$F7 read (the middle of its wait). Host scratch, not serialized (apu.c apu_writeOff / apu_readOff). */
  uint16_t writeOff, readOff;
  /* What the behavior reports for the cost owner (not serialized): the last opcode's branch was taken; it did not run (the core is stopped). */
  bool taken, skipped;
  /* The bus owner: the hardware step (from the opcode's first) the access `idx` of the running opcode lands on, called before every access. apu.c apu_busAccess is
   * the default (the cost table's steps, the wait-state accounting); the new core's wrapper (core_apu.c) wraps it and records the access. Host state, not serialized. */
  uint8_t (*access)(Spc* spc, uint8_t idx, uint16_t adr, int write);
};

Spc* spc_init(Apu* apu);
void spc_free(Spc* spc);
void spc_reset(Spc* spc);
/* Run one opcode's behavior, choosing the variant from TEST (apu.h pad[0]): for single steps. The run loops in apu.c and
 * apu_native.inc choose once and call the variant functions below. The leaf charges no time: apu.c apu_chargeOpcode gives the opcode's cycles
 * from the cost table (shapes/spc_cost.h) and the outcome the leaf reports (Spc.taken, Spc.skipped). */
void spc_runOpcode(Spc* spc);
/* The variant for TEST at its power-on value (pad[0] == 0 at the call): no wait-state or probe tests per access and none
 * at the end. A TEST write inside it makes apu_cpuWrite end the loop that called it (apu.h inFastLoop). */
void spc_runOpcodeFast(Spc* spc);
/* The general variant, for any TEST value. */
void spc_runOpcodeGeneral(Spc* spc);
/* Dry-run the next opcode without side effects: the last cycle (from the opcode's first) on which it reads or writes $F4-$F7, or -1 if it does not
 * (uncapped: the owner caps it by the opcode's steps, with *op and *taken). */
int spc_probePortCycle(Spc* spc, uint8_t *op, bool *taken, int *lastRead);   /* the latest port access cycle; *lastRead (may be NULL): the latest port read's */
void spc_saveload(Spc *spc, SaveLoadInfo *sli);

#endif

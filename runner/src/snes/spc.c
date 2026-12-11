
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "spc.h"
#include "apu.h"

static const int cyclesPerOpcode[256] = {
  2, 8, 4, 5, 3, 4, 3, 6, 2, 6, 5, 4, 5, 4, 6, 8,
  2, 8, 4, 5, 4, 5, 5, 6, 5, 5, 6, 5, 2, 2, 4, 6,
  2, 8, 4, 5, 3, 4, 3, 6, 2, 6, 5, 4, 5, 4, 5, 4,
  2, 8, 4, 5, 4, 5, 5, 6, 5, 5, 6, 5, 2, 2, 3, 8,
  2, 8, 4, 5, 3, 4, 3, 6, 2, 6, 4, 4, 5, 4, 6, 6,
  2, 8, 4, 5, 4, 5, 5, 6, 5, 5, 4, 5, 2, 2, 4, 3,
  2, 8, 4, 5, 3, 4, 3, 6, 2, 6, 4, 4, 5, 4, 5, 5,
  2, 8, 4, 5, 4, 5, 5, 6, 5, 5, 5, 5, 2, 2, 3, 6,
  2, 8, 4, 5, 3, 4, 3, 6, 2, 6, 5, 4, 5, 2, 4, 5,
  2, 8, 4, 5, 4, 5, 5, 6, 5, 5, 5, 5, 2, 2, 12,5,
  3, 8, 4, 5, 3, 4, 3, 6, 2, 6, 4, 4, 5, 2, 4, 4,
  2, 8, 4, 5, 4, 5, 5, 6, 5, 5, 5, 5, 2, 2, 3, 4,
  3, 8, 4, 5, 4, 5, 4, 7, 2, 5, 6, 4, 5, 2, 4, 9,
  2, 8, 4, 5, 5, 6, 6, 7, 4, 5, 5, 5, 2, 2, 6, 3,
  2, 8, 4, 5, 3, 4, 3, 6, 2, 4, 5, 3, 4, 3, 4, 3,
  2, 8, 4, 5, 4, 5, 5, 6, 3, 4, 5, 4, 2, 2, 4, 3
};

// addressing modes and opcode functions not declared, only used after defintions

/* The core runs an opcode's accesses in an order and a number that differ from the S-SMP's cycles: it makes no access
 * for the cycles the hardware spends on a dummy read or an internal operation (a one-byte opcode's second cycle, the
 * cycle before an indexed or stack access, ...), and dp,dp operations read the source before fetching the destination
 * operand. This table gives, per opcode, the hardware cycle of each of the core's accesses in the order it makes them
 * (the S-SMP's per-cycle bus pattern, measured on the FPGA SMP in simulation; tests/spc/spc_bus_test.c holds the
 * expected patterns). A port or timer access lands on its cycle through it (apu.c). */
static const uint8_t spc_accessCycleTab[256][6] = {
  {0, 0, 0, 0, 0, 0}, /* 00 */
  {0, 3, 4, 6, 7, 0}, /* 01 */
  {0, 1, 2, 3, 0, 0}, /* 02 */
  {0, 1, 2, 3, 0, 0}, /* 03 */
  {0, 1, 2, 0, 0, 0}, /* 04 */
  {0, 1, 2, 3, 0, 0}, /* 05 */
  {0, 2, 0, 0, 0, 0}, /* 06 */
  {0, 1, 3, 4, 5, 0}, /* 07 */
  {0, 1, 0, 0, 0, 0}, /* 08 */
  {0, 1, 3, 2, 4, 5}, /* 09 */
  {0, 1, 2, 3, 0, 0}, /* 0a */
  {0, 1, 2, 3, 0, 0}, /* 0b */
  {0, 1, 2, 3, 4, 0}, /* 0c */
  {0, 2, 0, 0, 0, 0}, /* 0d */
  {0, 1, 2, 3, 4, 5}, /* 0e */
  {0, 2, 3, 4, 6, 7}, /* 0f */
  {0, 1, 0, 0, 0, 0}, /* 10 */
  {0, 3, 4, 6, 7, 0}, /* 11 */
  {0, 1, 2, 3, 0, 0}, /* 12 */
  {0, 1, 2, 3, 0, 0}, /* 13 */
  {0, 1, 3, 0, 0, 0}, /* 14 */
  {0, 1, 2, 4, 0, 0}, /* 15 */
  {0, 1, 2, 4, 0, 0}, /* 16 */
  {0, 1, 2, 3, 5, 0}, /* 17 */
  {0, 2, 1, 3, 4, 0}, /* 18 */
  {0, 2, 3, 4, 0, 0}, /* 19 */
  {0, 1, 2, 4, 3, 5}, /* 1a */
  {0, 1, 3, 4, 0, 0}, /* 1b */
  {0, 0, 0, 0, 0, 0}, /* 1c */
  {0, 0, 0, 0, 0, 0}, /* 1d */
  {0, 1, 2, 3, 0, 0}, /* 1e */
  {0, 1, 2, 4, 5, 0}, /* 1f */
  {0, 0, 0, 0, 0, 0}, /* 20 */
  {0, 3, 4, 6, 7, 0}, /* 21 */
  {0, 1, 2, 3, 0, 0}, /* 22 */
  {0, 1, 2, 3, 0, 0}, /* 23 */
  {0, 1, 2, 0, 0, 0}, /* 24 */
  {0, 1, 2, 3, 0, 0}, /* 25 */
  {0, 2, 0, 0, 0, 0}, /* 26 */
  {0, 1, 3, 4, 5, 0}, /* 27 */
  {0, 1, 0, 0, 0, 0}, /* 28 */
  {0, 1, 3, 2, 4, 5}, /* 29 */
  {0, 1, 2, 3, 0, 0}, /* 2a */
  {0, 1, 2, 3, 0, 0}, /* 2b */
  {0, 1, 2, 3, 4, 0}, /* 2c */
  {0, 2, 0, 0, 0, 0}, /* 2d */
  {0, 1, 2, 3, 0, 0}, /* 2e */
  {0, 1, 0, 0, 0, 0}, /* 2f */
  {0, 1, 0, 0, 0, 0}, /* 30 */
  {0, 3, 4, 6, 7, 0}, /* 31 */
  {0, 1, 2, 3, 0, 0}, /* 32 */
  {0, 1, 2, 3, 0, 0}, /* 33 */
  {0, 1, 3, 0, 0, 0}, /* 34 */
  {0, 1, 2, 4, 0, 0}, /* 35 */
  {0, 1, 2, 4, 0, 0}, /* 36 */
  {0, 1, 2, 3, 5, 0}, /* 37 */
  {0, 2, 1, 3, 4, 0}, /* 38 */
  {0, 2, 3, 4, 0, 0}, /* 39 */
  {0, 1, 2, 4, 3, 5}, /* 3a */
  {0, 1, 3, 4, 0, 0}, /* 3b */
  {0, 0, 0, 0, 0, 0}, /* 3c */
  {0, 0, 0, 0, 0, 0}, /* 3d */
  {0, 1, 2, 0, 0, 0}, /* 3e */
  {0, 1, 2, 3, 4, 0}, /* 3f */
  {0, 0, 0, 0, 0, 0}, /* 40 */
  {0, 3, 4, 6, 7, 0}, /* 41 */
  {0, 1, 2, 3, 0, 0}, /* 42 */
  {0, 1, 2, 3, 0, 0}, /* 43 */
  {0, 1, 2, 0, 0, 0}, /* 44 */
  {0, 1, 2, 3, 0, 0}, /* 45 */
  {0, 2, 0, 0, 0, 0}, /* 46 */
  {0, 1, 3, 4, 5, 0}, /* 47 */
  {0, 1, 0, 0, 0, 0}, /* 48 */
  {0, 1, 3, 2, 4, 5}, /* 49 */
  {0, 1, 2, 3, 0, 0}, /* 4a */
  {0, 1, 2, 3, 0, 0}, /* 4b */
  {0, 1, 2, 3, 4, 0}, /* 4c */
  {0, 2, 0, 0, 0, 0}, /* 4d */
  {0, 1, 2, 3, 4, 5}, /* 4e */
  {0, 1, 3, 4, 0, 0}, /* 4f */
  {0, 1, 0, 0, 0, 0}, /* 50 */
  {0, 3, 4, 6, 7, 0}, /* 51 */
  {0, 1, 2, 3, 0, 0}, /* 52 */
  {0, 1, 2, 3, 0, 0}, /* 53 */
  {0, 1, 3, 0, 0, 0}, /* 54 */
  {0, 1, 2, 4, 0, 0}, /* 55 */
  {0, 1, 2, 4, 0, 0}, /* 56 */
  {0, 1, 2, 3, 5, 0}, /* 57 */
  {0, 2, 1, 3, 4, 0}, /* 58 */
  {0, 2, 3, 4, 0, 0}, /* 59 */
  {0, 1, 2, 3, 0, 0}, /* 5a */
  {0, 1, 3, 4, 0, 0}, /* 5b */
  {0, 0, 0, 0, 0, 0}, /* 5c */
  {0, 0, 0, 0, 0, 0}, /* 5d */
  {0, 1, 2, 3, 0, 0}, /* 5e */
  {0, 1, 2, 0, 0, 0}, /* 5f */
  {0, 0, 0, 0, 0, 0}, /* 60 */
  {0, 3, 4, 6, 7, 0}, /* 61 */
  {0, 1, 2, 3, 0, 0}, /* 62 */
  {0, 1, 2, 3, 0, 0}, /* 63 */
  {0, 1, 2, 0, 0, 0}, /* 64 */
  {0, 1, 2, 3, 0, 0}, /* 65 */
  {0, 2, 0, 0, 0, 0}, /* 66 */
  {0, 1, 3, 4, 5, 0}, /* 67 */
  {0, 1, 0, 0, 0, 0}, /* 68 */
  {0, 1, 3, 2, 4, 0}, /* 69 */
  {0, 1, 2, 3, 0, 0}, /* 6a */
  {0, 1, 2, 3, 0, 0}, /* 6b */
  {0, 1, 2, 3, 4, 0}, /* 6c */
  {0, 2, 0, 0, 0, 0}, /* 6d */
  {0, 1, 2, 3, 4, 0}, /* 6e */
  {0, 2, 3, 0, 0, 0}, /* 6f */
  {0, 1, 0, 0, 0, 0}, /* 70 */
  {0, 3, 4, 6, 7, 0}, /* 71 */
  {0, 1, 2, 3, 0, 0}, /* 72 */
  {0, 1, 2, 3, 0, 0}, /* 73 */
  {0, 1, 3, 0, 0, 0}, /* 74 */
  {0, 1, 2, 4, 0, 0}, /* 75 */
  {0, 1, 2, 4, 0, 0}, /* 76 */
  {0, 1, 2, 3, 5, 0}, /* 77 */
  {0, 2, 1, 3, 0, 0}, /* 78 */
  {0, 2, 3, 0, 0, 0}, /* 79 */
  {0, 1, 2, 4, 0, 0}, /* 7a */
  {0, 1, 3, 4, 0, 0}, /* 7b */
  {0, 0, 0, 0, 0, 0}, /* 7c */
  {0, 0, 0, 0, 0, 0}, /* 7d */
  {0, 1, 2, 0, 0, 0}, /* 7e */
  {0, 2, 4, 5, 0, 0}, /* 7f */
  {0, 0, 0, 0, 0, 0}, /* 80 */
  {0, 3, 4, 6, 7, 0}, /* 81 */
  {0, 1, 2, 3, 0, 0}, /* 82 */
  {0, 1, 2, 3, 0, 0}, /* 83 */
  {0, 1, 2, 0, 0, 0}, /* 84 */
  {0, 1, 2, 3, 0, 0}, /* 85 */
  {0, 2, 0, 0, 0, 0}, /* 86 */
  {0, 1, 3, 4, 5, 0}, /* 87 */
  {0, 1, 0, 0, 0, 0}, /* 88 */
  {0, 1, 3, 2, 4, 5}, /* 89 */
  {0, 1, 2, 3, 0, 0}, /* 8a */
  {0, 1, 2, 3, 0, 0}, /* 8b */
  {0, 1, 2, 3, 4, 0}, /* 8c */
  {0, 1, 0, 0, 0, 0}, /* 8d */
  {0, 3, 0, 0, 0, 0}, /* 8e */
  {0, 2, 1, 3, 4, 0}, /* 8f */
  {0, 1, 0, 0, 0, 0}, /* 90 */
  {0, 3, 4, 6, 7, 0}, /* 91 */
  {0, 1, 2, 3, 0, 0}, /* 92 */
  {0, 1, 2, 3, 0, 0}, /* 93 */
  {0, 1, 3, 0, 0, 0}, /* 94 */
  {0, 1, 2, 4, 0, 0}, /* 95 */
  {0, 1, 2, 4, 0, 0}, /* 96 */
  {0, 1, 2, 3, 5, 0}, /* 97 */
  {0, 2, 1, 3, 4, 0}, /* 98 */
  {0, 2, 3, 4, 0, 0}, /* 99 */
  {0, 1, 2, 4, 0, 0}, /* 9a */
  {0, 1, 3, 4, 0, 0}, /* 9b */
  {0, 0, 0, 0, 0, 0}, /* 9c */
  {0, 0, 0, 0, 0, 0}, /* 9d */
  {0, 0, 0, 0, 0, 0}, /* 9e */
  {0, 0, 0, 0, 0, 0}, /* 9f */
  {0, 0, 0, 0, 0, 0}, /* a0 */
  {0, 3, 4, 6, 7, 0}, /* a1 */
  {0, 1, 2, 3, 0, 0}, /* a2 */
  {0, 1, 2, 3, 0, 0}, /* a3 */
  {0, 1, 2, 0, 0, 0}, /* a4 */
  {0, 1, 2, 3, 0, 0}, /* a5 */
  {0, 2, 0, 0, 0, 0}, /* a6 */
  {0, 1, 3, 4, 5, 0}, /* a7 */
  {0, 1, 0, 0, 0, 0}, /* a8 */
  {0, 1, 3, 2, 4, 5}, /* a9 */
  {0, 1, 2, 3, 0, 0}, /* aa */
  {0, 1, 2, 3, 0, 0}, /* ab */
  {0, 1, 2, 3, 4, 0}, /* ac */
  {0, 1, 0, 0, 0, 0}, /* ad */
  {0, 3, 0, 0, 0, 0}, /* ae */
  {0, 3, 0, 0, 0, 0}, /* af */
  {0, 1, 0, 0, 0, 0}, /* b0 */
  {0, 3, 4, 6, 7, 0}, /* b1 */
  {0, 1, 2, 3, 0, 0}, /* b2 */
  {0, 1, 2, 3, 0, 0}, /* b3 */
  {0, 1, 3, 0, 0, 0}, /* b4 */
  {0, 1, 2, 4, 0, 0}, /* b5 */
  {0, 1, 2, 4, 0, 0}, /* b6 */
  {0, 1, 2, 3, 5, 0}, /* b7 */
  {0, 2, 1, 3, 4, 0}, /* b8 */
  {0, 2, 3, 4, 0, 0}, /* b9 */
  {0, 1, 2, 4, 0, 0}, /* ba */
  {0, 1, 3, 4, 0, 0}, /* bb */
  {0, 0, 0, 0, 0, 0}, /* bc */
  {0, 0, 0, 0, 0, 0}, /* bd */
  {0, 0, 0, 0, 0, 0}, /* be */
  {0, 2, 0, 0, 0, 0}, /* bf */
  {0, 0, 0, 0, 0, 0}, /* c0 */
  {0, 3, 4, 6, 7, 0}, /* c1 */
  {0, 1, 2, 3, 0, 0}, /* c2 */
  {0, 1, 2, 3, 0, 0}, /* c3 */
  {0, 1, 2, 3, 0, 0}, /* c4 */
  {0, 1, 2, 3, 4, 0}, /* c5 */
  {0, 2, 3, 0, 0, 0}, /* c6 */
  {0, 1, 3, 4, 5, 6}, /* c7 */
  {0, 1, 0, 0, 0, 0}, /* c8 */
  {0, 1, 2, 3, 4, 0}, /* c9 */
  {0, 1, 2, 3, 5, 0}, /* ca */
  {0, 1, 2, 3, 0, 0}, /* cb */
  {0, 1, 2, 3, 4, 0}, /* cc */
  {0, 1, 0, 0, 0, 0}, /* cd */
  {0, 2, 0, 0, 0, 0}, /* ce */
  {0, 0, 0, 0, 0, 0}, /* cf */
  {0, 1, 0, 0, 0, 0}, /* d0 */
  {0, 3, 4, 6, 7, 0}, /* d1 */
  {0, 1, 2, 3, 0, 0}, /* d2 */
  {0, 1, 2, 3, 0, 0}, /* d3 */
  {0, 1, 3, 4, 0, 0}, /* d4 */
  {0, 1, 2, 4, 5, 0}, /* d5 */
  {0, 1, 2, 4, 5, 0}, /* d6 */
  {0, 1, 2, 3, 5, 6}, /* d7 */
  {0, 1, 2, 3, 0, 0}, /* d8 */
  {0, 1, 3, 4, 0, 0}, /* d9 */
  {0, 1, 2, 3, 4, 0}, /* da */
  {0, 1, 3, 4, 0, 0}, /* db */
  {0, 0, 0, 0, 0, 0}, /* dc */
  {0, 0, 0, 0, 0, 0}, /* dd */
  {0, 1, 3, 2, 0, 0}, /* de */
  {0, 0, 0, 0, 0, 0}, /* df */
  {0, 0, 0, 0, 0, 0}, /* e0 */
  {0, 3, 4, 6, 7, 0}, /* e1 */
  {0, 1, 2, 3, 0, 0}, /* e2 */
  {0, 1, 2, 3, 0, 0}, /* e3 */
  {0, 1, 2, 0, 0, 0}, /* e4 */
  {0, 1, 2, 3, 0, 0}, /* e5 */
  {0, 2, 0, 0, 0, 0}, /* e6 */
  {0, 1, 3, 4, 5, 0}, /* e7 */
  {0, 1, 0, 0, 0, 0}, /* e8 */
  {0, 1, 2, 3, 0, 0}, /* e9 */
  {0, 1, 2, 3, 4, 0}, /* ea */
  {0, 1, 2, 0, 0, 0}, /* eb */
  {0, 1, 2, 3, 0, 0}, /* ec */
  {0, 0, 0, 0, 0, 0}, /* ed */
  {0, 2, 0, 0, 0, 0}, /* ee */
  {0, 0, 0, 0, 0, 0}, /* ef */
  {0, 1, 0, 0, 0, 0}, /* f0 */
  {0, 3, 4, 6, 7, 0}, /* f1 */
  {0, 1, 2, 3, 0, 0}, /* f2 */
  {0, 1, 2, 3, 0, 0}, /* f3 */
  {0, 1, 3, 0, 0, 0}, /* f4 */
  {0, 1, 2, 4, 0, 0}, /* f5 */
  {0, 1, 2, 4, 0, 0}, /* f6 */
  {0, 1, 2, 3, 5, 0}, /* f7 */
  {0, 1, 2, 0, 0, 0}, /* f8 */
  {0, 1, 3, 0, 0, 0}, /* f9 */
  {0, 1, 3, 2, 4, 0}, /* fa */
  {0, 1, 3, 0, 0, 0}, /* fb */
  {0, 0, 0, 0, 0, 0}, /* fc */
  {0, 0, 0, 0, 0, 0}, /* fd */
  {0, 1, 0, 0, 0, 0}, /* fe */
  {0, 0, 0, 0, 0, 0}, /* ff */
};

static uint8_t spc_hwCycle(const Spc* spc, uint8_t idx) {
  return idx < sizeof(spc_accessCycleTab[0]) ? spc_accessCycleTab[spc->op][idx] : idx;
}

/* Out of line and by value: taking the address of spc_read's argument there would cost every access a stack slot. */
__attribute__((noinline, cold)) static void spc_accountAccess(Spc* spc, uint16_t adr, uint8_t cycle) {
  uint8_t cost, ticks, idle, idleTicks;
  apu_cycleCost(spc->apu, &adr, &cost, &ticks);
  apu_cycleCost(spc->apu, NULL, &idle, &idleTicks);
  /* Where the access lands (execution-model row apu_wait_scaled; bsnes smp/memory.cpp:11-35, wait(address) before the access): the cycles before it are the
   * accesses so far at their costs and the idle cycles before its hardware cycle (cycle - its ordinal) at the internal wait state; a write ends its own wait
   * (its last cycle), a $F4-$F7 read samples at the middle of it (wait(address, 1) on both sides). */
  const unsigned start = spc->costAcc + (unsigned)(cycle - (spc->busIdx - 1)) * idle;
  spc->writeOff = (uint16_t)(start + cost - 1);
  spc->readOff = (uint16_t)(start + (cost - 1) / 2);
  spc->costAcc += cost;
  spc->tickAcc += ticks;
  if (cycle < sizeof spc->cycTick) spc->cycTick[cycle] = ticks;
}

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

/* The opcode that just ran, with a wait state selected: its cost in SPC cycles, and its timer ticks for the APU. The
 * cycles the core does not make as bus accesses (internal operation, taken-branch cycles) are idle cycles at the
 * internal wait state. */
__attribute__((noinline, cold)) static int spc_waitOpcodeCost(Spc* spc) {
  uint8_t cost, ticks;
  apu_cycleCost(spc->apu, NULL, &cost, &ticks);
  const int idle = spc->cyclesUsed > spc->busIdx ? spc->cyclesUsed - spc->busIdx : 0;
  const unsigned c = spc->costAcc + idle * cost, t = spc->tickAcc + idle * ticks;
  apu_setOpCost(spc->apu, c, t);
  return c > 255 ? 255 : (int)c;
}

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

/* The hardware cycle of the last port access of the next opcode (spc_accessCycleTab). */
int spc_probePortCycle(Spc* spc) {
  if (spc->stopped) return -1;
  Spc saved = *spc;
  spc->dry = true;
  spc->busIdx = 0;
  spc->dryLastPort = -1;
  spc->dryWrites = 0;
  spc->dryPortWrites = 0;
  spc->op = spc_read_g(spc, spc->pc);  /* spc_hwCycle needs the opcode */
  spc->busIdx = 0;
  spc->costAcc = spc->tickAcc = 0;   /* the wait-state accounting starts with the opcode, not with that look-ahead read (the struct is restored below) */
  uint8_t opcode = spc_readOpcode_g(spc);
  spc->cyclesUsed = cyclesPerOpcode[opcode];
  spc_doOpcode_g(spc, opcode);
  int last = spc->dryLastPort;
  if (last >= spc->cyclesUsed && !(spc->apu->waitScaled && apu_waitStates(spc->apu))) last = spc->cyclesUsed - 1;
  *spc = saved;
  return last;
}

/* The variants, for the run loops (apu.c, apu_native.inc), which choose once per entry from TEST (the stored form in apu.h
 * pad[0], zero at power-on, after a reset and in an older state) and again when an opcode reports a change: the fast
 * variant has no wait-state test per access, no probe-run branches and reads and writes plain RAM directly. The opcodes
 * that can make an access after writing $F0 (INCW, DECW, MOVW, DBNZ on a direct-page byte) run in the general variant
 * from inside the fast one. */
int spc_runOpcodeFast(Spc* spc) {
#ifdef SNESRECOMP_SPC_BUS_LOG
  spc_pathLog(0);
#endif
  return spc_run_f(spc);
}

int spc_runOpcodeGeneral(Spc* spc) {
#ifdef SNESRECOMP_SPC_BUS_LOG
  spc_pathLog(1);
#endif
  return spc_run_g(spc);
}

/* One opcode with the variant chosen from TEST now (single steps). */
int spc_runOpcode(Spc* spc) {
#ifdef SNESRECOMP_SPC_BUS_LOG
  const int general = spc->apu->pad[0] != 0 || g_spc_forceGeneral;
#else
  const int general = spc->apu->pad[0] != 0;
#endif
  return general ? spc_runOpcodeGeneral(spc) : spc_runOpcodeFast(spc);
}

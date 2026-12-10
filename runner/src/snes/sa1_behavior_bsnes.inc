/* sa1_behavior_bsnes.inc: the SA-1's bsnes behavior for the new core's device interface (spec 6.2i; sa1_dev.h). The base variant: today's leaf
 * behavior, reached through the leaf's own functions unchanged. A function guarded by SA1_OVERRIDE_<name> is replaced by a variant that defines
 * the macro before including this file (sa1_behavior_mesence.inc does); every other function is inherited from here. SA1_V(name) names the
 * function for the variant being compiled. Compiled only with SNESRECOMP_NEW_CORE (inside sa1.c's device-interface block). */

#ifndef SA1_OVERRIDE_write
/* An SA-1-side write: the leaf's bus write (a $2254 write runs the arithmetic at once: no latency), except a same-memory DMA's start (dev_dma_same_memory:
 * nothing moves). The fpga model's behavior (this variant) keeps the leaf's copy. */
static void SA1_V(write)(Sa1 *sa1, uint32_t a24, uint8_t v) {
  sa1->writes++;
  if (sa1->dev.behavior != SNES_BEHAVIOR_FPGA && dev_dma_same_memory(sa1, a24, v)) return;
  sa1_bus_write_raw(sa1, a24, v);
}
#endif
#ifndef SA1_OVERRIDE_cpu_write
/* The S-CPU's write: the leaf's, except a same-memory DMA's start (as above). */
static void SA1_V(cpu_write)(Sa1 *sa1, uint8_t bank, uint16_t address, uint8_t v) {
  if (sa1->dev.behavior != SNES_BEHAVIOR_FPGA && dev_dma_same_memory(sa1, ((uint32_t)bank << 16) | address, v)) return;
  sa1_cpu_write(sa1, bank, address, v);
}
#endif
#ifndef SA1_OVERRIDE_read
static uint8_t SA1_V(read)(Sa1 *sa1, uint32_t a24) { return sa1_bus_read_raw(sa1, a24); }
#endif
#ifndef SA1_OVERRIDE_timer_advance
/* The H/V timer ($2210-$2215) `clocks` master clocks on: the leaf's counters, the match sets the timer IRQ flag. */
static void SA1_V(timer_advance)(Sa1 *sa1, uint32_t clocks) { timer_advance(sa1, clocks); }
#endif
#ifndef SA1_OVERRIDE_timer_to_match
static uint64_t SA1_V(timer_to_match)(const Sa1 *sa1) { return timer_clocks_to_match(sa1); }
#endif
#ifndef SA1_OVERRIDE_jump_extra
/* The SA-1 clocks a jump costs past its cycle list (execution-model behavior, user decision 2026-12-09; not bus-table data): bsnes SA1::idleJump
 * (memory.cpp:6-14): when the new PC is in ROM, a step, and a step more when rom.conflict() (the S-CPU's address on ROM: *conflict, tested by the
 * core's conflict model after the first step). It runs at the end of JMP/JML, JSR/JSL, RTS, RTL, RTI (instructions-pc.cpp; the opcodes of the
 * END_JUMP class, sa1_mesence_jump_class), of a taken branch (Bcc, BRA, BRL) to an odd address (idleBranch, memory.cpp:17-19: the same two steps),
 * (the interrupt entry has none: SA1::interrupt, sa1/sa1.cpp:45-55, replaces the 65816's, whose idleJump at the end, wdc65816/instruction.cpp:13, the SA-1 does not run). Jumps and taken odd branches: measured and source
 * (facts/sa1-tables-check.md idleJump counts: +1 into ROM, +2 with the S-CPU on ROM, 0 into I-RAM / BW-RAM). The fpga model's behavior (the bsnes variant) has none: the MiSTer RTL charges no jump. */
static unsigned SA1_V(jump_extra)(const Sa1 *sa1, uint8_t op, bool entry, bool taken, uint32_t target, unsigned *conflict) {
  if (sa1->dev.behavior == SNES_BEHAVIOR_FPGA || entry || !dev_rom_address(target)) return 0;   /* entry: SA1::interrupt (sa1/sa1.cpp:45-55) overrides the 65816's and has no idleJump */
  const unsigned jc = sa1_mesence_jump_class(op);
  if (jc == SA1_JC_END_JUMP || (jc == SA1_JC_BRANCH && taken && (target & 1u))) { *conflict = 1; return 1; }
  return 0;
}
#endif

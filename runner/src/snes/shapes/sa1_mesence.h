/*
 * sa1_mesence: the SA-1 tables of the mesence model, built by rule from MesenCE's SA-1 (Core/SNES/Coprocessors/SA1/Sa1.cpp, Sa1Cpu.cpp, SnesCpu.Instructions.h; behavior only).
 *
 *   events  (sa1_mesence_event_table): the arithmetic unit's latency (ProcessMathOp, Sa1.cpp:720-760: 5 SA-1 clocks for multiply and divide, 6 for the cumulative sum, counted from the
 *           $2254 write), the rows of the bsnes/fpga table that MesenCE does the same way, and the H/V timer rows recorded as MODEL GAPS (MesenCE has no SA-1 timer IRQ flag, Sa1.cpp:427
 *           "TODO: Timer irq flag", $2302/$2303 read nothing, 441-442): flagged DEV_F_NOT_MODELED, not invented.
 *   bus     (bus_timing.c, Sa1BusTiming for SHAPE_REF_MESENCE): classes, I-RAM class 0000-0FFF and 3000-3FFF, the sampled conflict rule and the jump costs, all numbers as data.
 *   dma     (sa1_dma_shapes.c, ref mesence): the uniform DMA header; a byte is one atomic Step batch (Sa1.cpp:596-650), the target is tested after every byte (578-590).
 *   insn    (here): the 65816 shapes under the SA-1's timing: every bus or internal cycle is one SA-1 clock (Sa1Cpu.cpp:127-150, Idle 87-93), 2 master clocks; the cycle lists are the shared
 *           ones (interp816). Step edges (spec 5.3): Sa1::Run tests the target only between instructions (578-590) and Exec runs whole, so row 0 (the instruction start) is cuttable by
 *           every event kind and every later cycle boundary is an explicit empty-mask row.
 * The jump costs (Sa1Cpu.cpp:98-120 IdleEndJump, IdleTakeBranch) depend on the target and the sampled S-CPU class: the opcode classes are listed here, the numbers are the bus row's.
 */
#ifndef SNES_SHAPES_SA1_MESENCE_H
#define SNES_SHAPES_SA1_MESENCE_H
#include "sa1_timing.h"
#include "device_shapes.h"
#include "../shape65.h"

extern const ChipClockRatio sa1_mesence_ratio;      /* 2 master clocks per SA-1 clock (Sa1.cpp:578) */
const DevTable *sa1_mesence_event_table(void);
enum { SA1_JC_NONE = 0, SA1_JC_END_JUMP = 1, SA1_JC_BRANCH = 2 };
unsigned sa1_mesence_jump_class(uint8_t opcode);    /* the opcodes that run IdleEndJump (JMP/JML/JSR/JSL/RTS/RTL/RTI forms) or IdleTakeBranch (Bcc, BRA, BRL) */
const Shape65Table *sa1_mesence_insn_base(void);    /* the 65816 shapes with every cycle 2 master clocks */
const QmShapeTable *sa1_mesence_insn_descriptor(void);
uint64_t sa1_mesence_insn_hash(void);               /* the base table, the edge rows and the jump classes */
int sa1_mesence_register(void);                     /* ("sa1", SHAPE_REF_MESENCE): insn, event, bus, DMA; experimental; 0 on success */
#endif

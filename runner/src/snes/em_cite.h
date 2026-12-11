/* em_cite: the rule initializers and the citation texts the engine headers (em_bsnes.h, em_mesence.h, em_fpga.h) share. Shared TEXT only: every engine gives its own value and its
 * own citation for every row (em_model.h); a citation macro used by two engines is the same evidence, written once. */
#ifndef SNES_EM_CITE_H
#define SNES_EM_CITE_H
#include <stddef.h>
#include "em_model.h"
#include "shape65.h"
#include "shapes/dma_shape.h"

#define EM_SCPU_CUT_VALUE(kind, checks, lag) ((int64_t)((uint64_t)(uint32_t)(checks) | (uint64_t)(uint8_t)(lag) << 32 | (uint64_t)(uint8_t)(kind) << 40))
#define EM_K4(a, b, c, d) ((uint32_t)(uint8_t)(a) | (uint32_t)(uint8_t)(b) << 8 | (uint32_t)(uint8_t)(c) << 16 | (uint32_t)(uint8_t)(d) << 24)
#define EM_SCPU_INSN_VALUE(axis, kind, modes, cycle, k4) ((int64_t)((uint64_t)(uint8_t)(axis) | (uint64_t)(uint8_t)(kind) << 8 | (uint64_t)(uint8_t)(modes) << 16 | (uint64_t)(uint8_t)(cycle) << 24 | (uint64_t)(uint32_t)(k4) << 32))
/* a cut rule (id SCPU_R_CUT + n) */
#define EM_SCPU_CUT(n, kind, checks, lag, name, src) { SCPU_R_CUT + (n), EM_RK_VALUE, EM_SCPU_CUT_VALUE(kind, checks, lag), NULL, 0, 0, name, src, NULL, NULL }
/* an override of the cycle lists (S65Override's initializer order; the opcodes are the rule's rows) */
#define EM_SCPU_INSN(id, name, cite, bsnes, axis, kind, modes, cycle, ops, nops, k4, needs) \
  { (id), EM_RK_ROWS, EM_SCPU_INSN_VALUE(axis, kind, modes, cycle, k4), (ops), (nops), 1, name, cite, bsnes, needs }
#define EM_SCPU_ROWS(id, rows_, n, size, name, src) { (id), EM_RK_ROWS, 0, (rows_), (n), (size), name, src, NULL, NULL }
#define EM_SCPU_INT_P(kind, and_, or_, name, src) EM_SCPU_SCALAR(SCPU_R_IR_INT_P + (kind), (int64_t)((and_) | (or_) << 8), name, src)
#define EM_SCPU_SCALAR(id, v, name, src) { (id), EM_RK_VALUE, (v), NULL, 0, 0, name, src, NULL, NULL }
/* A row an engine has no rule for is a tombstone (EM_SCPU_NONE). Before em-neutral, fpga and mesence held only the rows that differ from bsnes; the rows they took
 * only by inheriting the bsnes base carry a citation that says so (EM_INH): the bsnes citation is kept after it, but the row is NOT verified for that engine. */
#define EM_SCPU_NONE(id, name, cite) { (id), EM_RK_REMOVED, 0, NULL, 0, 0, name, cite, NULL, NULL }
#define EM_INH(eng) "inherited from the bsnes base before em-neutral; not verified for " eng ". Base citation: "
#define EM_INH_NONE(eng) "no such rule in " eng ": absent in the bsnes base and inherited from it before em-neutral; not verified for " eng

#define C_DMA_SRC "bsnes cpu/timing.cpp dmaEdge() + facts/dma-end-alignment.md: a $420B write sets dmaPending at the end of its cycle, the next cycle runs whole, " \
                  "the DMA runs at the start of the one after (lag 1); FPGA: DMA starts after the cycle that follows the write (facts/dma-fpga-sim.md)"
#define C_HDMA_SRC "bsnes cpu/timing.cpp step()/dmaEdge(): hdmaPending is set at any step check (read: cc-4 and end; write, internal: end), the next cycle runs " \
                   "whole, HDMA runs at the start of the one after (lag 1); fpga: no within-instruction measurement (facts/dma-fpga-sim.md gives the stall only): shares this rule"
#define C_REFRESH_SRC "bsnes cpu/timing.cpp step(): the refresh runs inside step() after each step<> call (read: after cc-4 and after the last 4; write: after the whole step, before bus.write; internal: end)"
#define C_BSNES_IRQ_SRC "bsnes sfc/cpu/irq.cpp lastCycle() (line 99), called by the L macro (processor/wdc65816/registers.hpp:30) at the START of the last cycle, before the cycle's " \
                        "read/idle: the interrupt is pending iff its transition was latched by then (due <= start of the last cycle); the same sample takes the interrupt at the " \
                        "instruction end and, in the 31 idleIRQ opcodes (processor/wdc65816/memory.cpp:9 idleIRQ), turns the internal cycle into read(PC)"
#define C_SEQ_PROBE "aot_cycle_shapes.c probe; shape65.c base_build: no list is written by hand"
#define C_EXTRAS "shape65.h S65_X_*"
#define C_IDLE_IRQ_EXTRA "bsnes processor/wdc65816/memory.cpp:9 idleIRQ; shape65.h S65_X_IRQ"
#define C_IDLE_AFTER "interp816.c kIdleAfterOpcode (moved unchanged); bsnes v115 processor/wdc65816 instructions-*.cpp idle() after the opcode's fetch (implied, push, pull, return, transfer forms); WDC W65C816S data sheet table 5-7"
#define C_IDLE_IRQ "interp816.c kIdleIrq (moved unchanged); bsnes v115 processor/wdc65816/memory.cpp:9 idleIRQ, called by the 31 two-cycle implied opcodes (instructions-other.cpp, instructions-read.cpp)"
#define C_IDLE_END "interp816.c kIdleAtEnd (moved unchanged); bsnes v115 instructions-other.cpp (REP/SEP, BRA/BRL, RTS, block moves MVN/MVP end with idle())"
#define C_OP_MODE "interp816.c s_decodeClass (moved unchanged) and the interpreter's adr* call sites (the write flag, now the _W modes); bsnes v115 processor/wdc65816 instructions-read/-write/-modify.cpp: the addressing function each opcode calls"
#define C_OP_RMW "bsnes v115 instructions-modify.cpp instructionBankModify8 / instructionDirectModify8 / instructionBankIndexedModify8 / instructionDirectIndexedModify8: ASL LSR ROL ROR INC DEC TSB TRB at dp, dp,X, abs, abs,X (the 28 opcodes interp816 routes through rmwInternal)"
#define C_PROGS "interp816.c adr* (moved unchanged) and the decoder's class formulas; bsnes v115 processor/wdc65816 memory.cpp readDirect/readBank/readLong/readStack, instructions-read/-write/-modify.cpp (order of the accesses and idle cycles); WDC W65C816S data sheet table 5-7"
#define C_BSNES_DPX_E_PTR "bsnes v115 wdc65816/memory.cpp:52-55 readDirect: read(D.w + address & 0xffff), called as readDirect(U.l + X.w + 0 / + 1) (instructions-read.cpp:68-69): each pointer byte at the 16-bit sum, no page wrap (SCPU-18)"
#define C_BSNES_RMW_E_INTERNAL "bsnes v115 instructions-modify.cpp instructionBankModify8 / instructionDirectModify8: the cycle between the read and the write is idle() in every mode (SCPU-17)"
#define C_BSNES_ENTRY_ENDS_WAIT "bsnes v115 processor/wdc65816 instructions-other.cpp:73-80 instructionWait: the wait ends only by the wake (irq.cpp irqTest / nmiTest clear r.wai); an entry is never taken while it is set"
#define C_BSNES_INT_P_IRQ_NMI "bsnes v115 wdc65816/instruction.cpp:7 interrupt(): push(EF ? P & ~0x10 : P)"
#define C_BSNES_INT_P_BRK_COP_BRK "bsnes v115 wdc65816/instructions-other.cpp:54-65 instructionInterrupt: push(P); in E mode XF = 1, so bit 4 reads set"
#define C_BSNES_INT_P_BRK_COP_COP "bsnes v115 wdc65816/instructions-other.cpp:54-65 instructionInterrupt: push(P)"

#define EM_RULE_NONE_N(id, name, cite, note) { (id), EM_RK_REMOVED, 0, NULL, 0, 0, name, cite, note, NULL }
#define EM_DMA_NATIVE(id, recs, i, name, cite, note) { (id), EM_RK_ROWS, 0, &(recs)[i], 1, offsetof(DmaNative, source), name, cite, note, NULL }
#endif

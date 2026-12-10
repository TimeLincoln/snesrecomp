/* em_scpu: the S-CPU's cost table and execution-model unit as data (refactor/em-scpu; spec 6.2, 6.3; restructure-plan.md step (b)). Header-only so that the model
 * descriptors (shape_models_builtin.c), the bus-timing view (shapes/bus_timing.c) and the per-pair cache (em_frame.c) read the ONE source text without a new link
 * dependency. The definition is the cost table and the execution-model unit of each engine below. The execution-model units are FULL (em_model.h, the neutral header): each engine gives every header row, no engine inherits from another; the cost tables still have bsnes as base (not part of refactor/em-neutral).
 * The ShapeModel fields the table generator and the hot path read (bus, nbus, internal_clocks, stop_clocks, rules, nrules, insn_overrides, dummy_write_starts,
 * stop_blocked) are the RESOLVED VIEW of these rows, filled once when the model is registered (shape_models_builtin.c); no data is written twice.
 *
 * Cost table rows (DevCostRow {seg, sel, clocks}): SCPU_SEG_INTERNAL (an internal cycle), SCPU_SEG_STOP (one stopped step, absent = an internal cycle), and the bus map,
 * four rows per decode-order index `sel`: BUS_BANKS (bank_lo << 8 | bank_hi), BUS_ADDR (adr_lo << 16 | adr_hi), BUS_SLOW, BUS_FAST (clocks at MEMSEL 0 / 1).
 * Unit rules: SCPU_R_CUT + n a cut rule (EM_SCPU_CUT_VALUE: checks | lag << 32 | event kind << 40; the citation is the evidence), SCPU_R_INSN + n a named override of the
 * 65816 cycle lists (rows = the opcodes; value: axis | kind << 8 | modes << 16 | cycle << 24 | the replacement cycle kinds, 4 characters, << 32), the scalars
 * SCPU_R_DUMMY_WRITE_STARTS and SCPU_R_STOP_BLOCKED, and three facts of the shared sequences the builder checks (SCPU_R_SEQ_PROBE ...). */
#ifndef SNES_EM_SCPU_H
#define SNES_EM_SCPU_H
#include <string.h>
#include "em_resolve.h"
#include "em_model.h"
#include "shape_model.h"
#include "shape65.h"
#include "insn_rules_data.h"

enum { SCPU_SEG_INTERNAL = 1, SCPU_SEG_STOP = 2, SCPU_SEG_BUS_BANKS = 3, SCPU_SEG_BUS_ADDR = 4, SCPU_SEG_BUS_SLOW = 5, SCPU_SEG_BUS_FAST = 6 };
#define EM_SCPU_CUT_VALUE(kind, checks, lag) ((int64_t)((uint64_t)(uint32_t)(checks) | (uint64_t)(uint8_t)(lag) << 32 | (uint64_t)(uint8_t)(kind) << 40))
#define EM_K4(a, b, c, d) ((uint32_t)(uint8_t)(a) | (uint32_t)(uint8_t)(b) << 8 | (uint32_t)(uint8_t)(c) << 16 | (uint32_t)(uint8_t)(d) << 24)
#define EM_SCPU_INSN_VALUE(axis, kind, modes, cycle, k4) ((int64_t)((uint64_t)(uint8_t)(axis) | (uint64_t)(uint8_t)(kind) << 8 | (uint64_t)(uint8_t)(modes) << 16 | (uint64_t)(uint8_t)(cycle) << 24 | (uint64_t)(uint32_t)(k4) << 32))
/* one cost row set of the bus map */
#define EM_SCPU_BUS(i, blo, bhi, alo, ahi, slow, fast, src) \
  { SCPU_SEG_BUS_BANKS, (i), ((uint32_t)(blo) << 8) | (bhi), src }, { SCPU_SEG_BUS_ADDR, (i), ((uint32_t)(alo) << 16) | (ahi), src }, \
  { SCPU_SEG_BUS_SLOW, (i), (slow), src }, { SCPU_SEG_BUS_FAST, (i), (fast), src }
/* a cut rule (id SCPU_R_CUT + n) */
#define EM_SCPU_CUT(n, kind, checks, lag, name, src) { SCPU_R_CUT + (n), EM_RK_VALUE, EM_SCPU_CUT_VALUE(kind, checks, lag), NULL, 0, 0, name, src, NULL, NULL }
/* an override of the cycle lists (S65Override's initializer order; the opcodes are the rule's rows) */
#define EM_SCPU_INSN(id, name, cite, bsnes, axis, kind, modes, cycle, ops, nops, k4, needs) \
  { (id), EM_RK_ROWS, EM_SCPU_INSN_VALUE(axis, kind, modes, cycle, k4), (ops), (nops), 1, name, cite, bsnes, needs }
#define EM_SCPU_ROWS(id, rows_, n, size, name, src) { (id), EM_RK_ROWS, 0, (rows_), (n), (size), name, src, NULL, NULL }
#define EM_SCPU_INT_P(kind, and_, or_, name, src) EM_SCPU_SCALAR(SCPU_R_IR_INT_P + (kind), (int64_t)((and_) | (or_) << 8), name, src)
#define EM_SCPU_SCALAR(id, v, name, src) { (id), EM_RK_VALUE, (v), NULL, 0, 0, name, src, NULL, NULL }
/* ---- the cost table ---- */

/* S-CPU bus timing (cost model). Evidence: bsnes cpu-memory.cpp read()/write() (the address decode and clockCount per region, FastROM only on banks $80+), the same map as the FPGA core's S-CPU;
 * MesenCE SnesMemoryManager.cpp:88-127 GenerateMasterClockTable, :413-416 GetCpuSpeed (speeds 6, 8, 12); SnesCpu.cpp:88-96 Idle() = SetCpuSpeed(6): the same map (tests/shapes/mesence_bus_test.c),
 * so fpga and mesence override no bus row. Rows in decode order. The five old hand copies of this rule (cpu_state.c cpu_region_speed, aot_cycle_shapes.c aot_region_speed_for, interp_bridge.c
 * bridge_region_speed, snes_cycles.h snes_region_speed, recompiler/snes_cycles.py region_speed) are equal to it (tests/shapes/bus_timing_test.c). */
static const DevCostRow em_scpu_cost_bsnes_rows[] = {
  { SCPU_SEG_INTERNAL, 0, 6, "bsnes cpu/memory.cpp idle(): step<6,0>; MesenCE SnesCpu.cpp:88-96 Idle() = SetCpuSpeed(6); the FPGA core: 6-clock internal cycles (facts/wai-fpga-sim.md)" },
  EM_SCPU_BUS(0, 0x40, 0x7f, 0x0000, 0xffff, 8, 8,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (HiROM image, WRAM); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :92-95 banks $40-$7F (HiROM image, WRAM; FX3 ROM banks $40-$6F and FX RAM $70-$71): slow"),
  EM_SCPU_BUS(1, 0xc0, 0xff, 0x0000, 0xffff, 8, 6,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (WS2 HiROM image: fast with MEMSEL); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :96-99 banks $C0-$FF: slow or fast by MEMSEL"),
  EM_SCPU_BUS(2, 0x00, 0x3f, 0x8000, 0xffff, 8, 8,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (LoROM, slow); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :117-119 pages $80+ of banks $00-$3F: slow"),
  EM_SCPU_BUS(3, 0x80, 0xbf, 0x8000, 0xffff, 8, 6,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (WS2 LoROM); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :120-124 pages $80+ of banks $80-$BF: by MEMSEL"),
  EM_SCPU_BUS(4, 0x00, 0xbf, 0x0000, 0x1fff, 8, 8,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (WRAM mirror); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :102-104"),
  EM_SCPU_BUS(5, 0x00, 0xbf, 0x2000, 0x3fff, 6, 6,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (PPU, APU, I/O); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :105-107"),
  EM_SCPU_BUS(6, 0x00, 0xbf, 0x4000, 0x41ff, 12, 12,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (manual joypad); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :108-110 manual joypad: extra slow"),
  EM_SCPU_BUS(7, 0x00, 0xbf, 0x4200, 0x5fff, 6, 6,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (CPU registers, DMA); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :111-113"),
  EM_SCPU_BUS(8, 0x00, 0xbf, 0x6000, 0x7fff, 8, 8,
    "bsnes cpu-memory.cpp read()/write() decode, the FPGA core's S-CPU map (expansion); MesenCE SnesMemoryManager.cpp GenerateMasterClockTable :114-116 (the FX3 registers $7000-$7FFF live here: Gsu.cpp:56-57)"),
};
static const DevCostTable em_scpu_cost_bsnes = { EM_DEV_SCPU, "bsnes", NULL, em_scpu_cost_bsnes_rows, sizeof em_scpu_cost_bsnes_rows / sizeof em_scpu_cost_bsnes_rows[0], 0, 0, NULL };
/* fpga: the bsnes rows (the same map, 6-clock internal cycles; facts/wai-fpga-sim.md for the stopped step: an internal cycle). No override. */
static const DevCostTable em_scpu_cost_fpga = { EM_DEV_SCPU, "fpga", &em_scpu_cost_bsnes, NULL, 0, 0, 0, NULL };
/* mesence: one row, the stopped step. stopped (STP): SnesCpu.cpp:63-73 ProcessHaltedState: each Exec while stopped is IncMasterClock4, no CPU cycle, so no ProcessCpuCycle and no ProcessPendingTransfers (SnesCpu.cpp:123-132): 4-clock steps, no HDMA or DMA; the refresh still runs in the 2-clock step that reaches it (SnesMemoryManager.cpp:206-242). Measured, facts/mesence-wai-render.md: 2,991 of 3,000 steps are 4 clocks, 9 are 44 (4 + refresh), zero transfers with HDMA enabled on the lines crossed. Timing (the length and the landings of a step), so the timing model's. */
static const DevCostRow em_scpu_cost_mesence_rows[] = {
  { SCPU_SEG_STOP, 0, 4, "MesenCE SnesCpu.cpp:63-73 ProcessHaltedState: each Exec while stopped is IncMasterClock4, no CPU cycle; facts/mesence-wai-render.md (2,991 of 3,000 steps are 4 clocks)" },
};
static const DevCostTable em_scpu_cost_mesence = { EM_DEV_SCPU, "mesence", &em_scpu_cost_bsnes, em_scpu_cost_mesence_rows, 1, 0, 0, NULL };

/* ---- the execution-model units: one FULL unit per engine (em_model.h) ---- */
/* Every unit gives every row of the header (em_model.h, S-CPU rows) exactly once, with a value and a citation, and has no base: an engine does not inherit from another
 * engine. A row an engine has no rule for is a tombstone (EM_SCPU_NONE). Before em-neutral, fpga and mesence held only the rows that differ from bsnes; the rows they took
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

/* the opcodes of the overrides */
static const uint8_t em_scpu_ops_fpga_wai[] = { 0xcb };
static const uint8_t em_scpu_ops_wai[] = { 0xcb }, em_scpu_ops_stp[] = { 0xdb }, em_scpu_ops_xba[] = { 0xeb }, em_scpu_ops_stp_xba[] = { 0xdb, 0xeb };

/* ---- bsnes ---- */
static const DevEmRule em_scpu_rules_bsnes[] = {
  EM_SCPU_SCALAR(SCPU_R_SEQ_PROBE, 1, "sequences: the shared 65816 cycle lists are interp816's (bsnes behavior), found by probing it", C_SEQ_PROBE),
  EM_SCPU_SCALAR(SCPU_R_EXTRAS, S65_X_DL | S65_X_CROSS | S65_X_TAKEN, "extras of the dense keys: D.l != 0, index page cross, branch taken", C_EXTRAS),
  EM_SCPU_SCALAR(SCPU_R_IDLE_IRQ_EXTRA, S65_X_IRQ, "the idleIRQ variant of an entry (an interrupt pending at the last cycle of a 2-cycle implied opcode makes the internal cycle a read of PC)", C_IDLE_IRQ_EXTRA),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_AFTER, insn_rules_bsnes.idle_after, 256, 1, "R1 idle after the opcode fetch (per opcode: internal cycles)", C_IDLE_AFTER),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_IRQ, insn_rules_bsnes.idle_irq, 256, 1, "R1 idleIRQ opcodes (per opcode: nonzero = the internal cycle reads PC while an interrupt is pending)", C_IDLE_IRQ),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_END, insn_rules_bsnes.idle_end, 256, 1, "R1 idle at the end (per opcode: internal cycles after the operation)", C_IDLE_END),
  EM_SCPU_ROWS(SCPU_R_IR_OP_MODE, insn_rules_bsnes.op_mode, 256, 1, "R2 mode of each opcode (IR_M_*; the _W forms are the stores and read-modify-writes of the indexed modes)", C_OP_MODE),
  EM_SCPU_ROWS(SCPU_R_IR_OP_RMW, insn_rules_bsnes.op_rmw, 256, 1, "R2 8-bit memory read-modify-write opcodes (nonzero: the internal cycle is the rmw_e_internal row)", C_OP_RMW),
  EM_SCPU_ROWS(SCPU_R_IR_PROGS, insn_rules_bsnes.prog, IR_NMODES, sizeof(IrProg), "R2 mode programs (per mode IR_M_*: the steps kind, condition, address rule, argument; a zero kind ends)", C_PROGS),
  EM_SCPU_SCALAR(SCPU_R_IR_DPX_E_PTR, IR_BSNES_DPX_E_PTR, "dpx_e_ptr: SUM16", C_BSNES_DPX_E_PTR),
  EM_SCPU_SCALAR(SCPU_R_IR_RMW_E_INTERNAL, IR_BSNES_RMW_E_INTERNAL, "rmw_e_internal: IDLE", C_BSNES_RMW_E_INTERNAL),
  EM_SCPU_SCALAR(SCPU_R_IR_PLB_E_PULL, IR_BSNES_PLB_E_PULL, "plb_e_pull: WRAP_PAGE1",
    "bsnes v115 wdc65816/instructions-other.cpp:205-211 instructionPullB: B = pull(), memory.cpp:34-37 pull(): in emulation mode S.l++ (S.h stays 1), then read(S.w): at S.l == $FF the byte is read at $0100 (SCPU-36)"),
  EM_SCPU_SCALAR(SCPU_R_IR_ENTRY_ENDS_WAIT, IR_BSNES_ENTRY_ENDS_WAIT, "entry_ends_wait: 1", C_BSNES_ENTRY_ENDS_WAIT),
  EM_SCPU_INT_P(IR_INT_IRQ, IR_BSNES_INT_P_AND_IRQ, IR_BSNES_INT_P_OR_IRQ, "int_p IRQ: B clear in E mode", C_BSNES_INT_P_IRQ_NMI),
  EM_SCPU_INT_P(IR_INT_NMI, IR_BSNES_INT_P_AND_NMI, IR_BSNES_INT_P_OR_NMI, "int_p NMI: B clear in E mode", C_BSNES_INT_P_IRQ_NMI),
  EM_SCPU_INT_P(IR_INT_BRK, IR_BSNES_INT_P_AND_BRK, IR_BSNES_INT_P_OR_BRK, "int_p BRK: P with bit 4 set in E mode", C_BSNES_INT_P_BRK_COP_BRK),
  EM_SCPU_INT_P(IR_INT_COP, IR_BSNES_INT_P_AND_COP, IR_BSNES_INT_P_OR_COP, "int_p COP: P as it is", C_BSNES_INT_P_BRK_COP_COP),
  EM_SCPU_CUT(EM_SCPU_CUT_HDMA, QM_EVENT_HALT_HDMA, SHP_CHK_END | SHP_CHK_READ_PRE, 1, "cut: HDMA halt", C_HDMA_SRC),
  EM_SCPU_CUT(EM_SCPU_CUT_DMA, QM_EVENT_HALT_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY, 1, "cut: DMA halt", C_DMA_SRC),
  EM_SCPU_CUT(EM_SCPU_CUT_REFRESH, QM_EVENT_HALT_REFRESH, SHP_CHK_END | SHP_CHK_READ_PRE | SHP_LAND_BEFORE_WRITE, 0, "cut: refresh halt", C_REFRESH_SRC),
  EM_SCPU_CUT(EM_SCPU_CUT_IRQ, QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0), 0, "cut: IRQ entry", C_BSNES_IRQ_SRC),
  EM_SCPU_CUT(EM_SCPU_CUT_NMI, QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0), 0, "cut: NMI entry", C_BSNES_IRQ_SRC),
  EM_SCPU_NONE(SCPU_R_CUT + EM_SCPU_CUT_NMI_ENABLE, "cut: NMI entry (enabled in vblank): none",
    "bsnes v115 sfc/cpu/irq.cpp:34-51 nmitimenUpdate, :7-17 nmiPoll: no separate sample rule for an NMI enabled in vblank; the board takes the NMI kind when the model has no such rule (core_board.c)"),
  EM_SCPU_NONE(SCPU_R_INSN_WAI_A, "insn.wai_cycles_a: none",
    "bsnes v115 instructions-other.cpp:73-80 instructionWait: the shared list stands (the opcode fetch and two internal cycles before the wait, interp816 shape FII)"),
  EM_SCPU_NONE(SCPU_R_INSN_WAI_B, "insn.wai_cycles_b: none",
    "bsnes v115 instructions-other.cpp:73-80 instructionWait: the shared list stands (the opcode fetch and two internal cycles before the wait, interp816 shape FII)"),
  EM_SCPU_NONE(SCPU_R_INSN_STP, "insn.stp_cycles: none",
    "bsnes v115 instructions-other.cpp instructionStop: the shared list stands (the opcode fetch and two internal cycles, interp816 shape FII)"),
  EM_SCPU_NONE(SCPU_R_INSN_IDLE_IRQ_FIRST, "insn.idle_irq_first: none",
    "bsnes v115 processor/wdc65816/memory.cpp:9 idleIRQ is only the last cycle of the 31 two-cycle implied opcodes (instructions-other.cpp); XBA and STP have none"),
  EM_SCPU_NONE(SCPU_R_DUMMY_WRITE_STARTS, "dummy_write_starts: none",
    "bsnes v115 instructions-modify.cpp: the cycle between the read and the write of an 8-bit read-modify-write is idle() in every mode (no dummy write: nothing counted)"),
  EM_SCPU_NONE(SCPU_R_STOP_BLOCKED, "stop_blocked: none",
    "bsnes v115 instructions-other.cpp instructionStop `L idle()`: the stopped CPU runs internal cycles, so no event kind is blocked while stopped"),
};
static const DevExecUnit em_scpu_unit_bsnes = { EM_DEV_SCPU, "bsnes", NULL, em_scpu_rules_bsnes, sizeof em_scpu_rules_bsnes / sizeof em_scpu_rules_bsnes[0], NULL };

/* ---- fpga ---- */
#define C_FPGA_HDMA_SRC "facts/dma-fpga-sim.md 'Within-instruction landing' (MiSTer S-CPU simulation, 5130 + 1215 halts): the HBLANK request is sampled by a flop on the " \
                        "CPU's mid-cycle clock enable, 3 clocks after the cycle start; a request at clock 0..2 of a cycle halts after that cycle and the next (2 cycle ends), " \
                        "at clock 3.. after 3; same for every cycle kind (F O D W I) and length (6 8 12), read, write and internal; no end-of-cycle check and no 4-before-read-end point"
#define C_FPGA_IRQ_SRC "facts/dma-fpga-sim.md 'idleIRQ, 2026-12-08' (GHDL, fpga-sim/dma idleirq.* tests, 16 M clocks): the due time is the IRQ flag's rise (the pin follows 1 clock later); " \
                       "an IRQ whose flag rose at or before the last cycle's start + 4 clocks (measured: taken <= +3, not taken >= +5; +4 not reachable) is taken at this " \
                       "instruction's end, and in the idleIRQ opcodes that last cycle is then a read of PC at its region's speed (100% of 14477 samples)"
#define C_FPGA_NMI_SRC "facts/dma-fpga-sim.md 'idleIRQ, 2026-12-08': the due time is the NMI flag's rise (pin 1 clock later); taken at this instruction's end iff the flag rose " \
                       "before the last cycle's start (measured: taken <= -2, not taken >= 0; -1 not reachable); the idleIRQ opcodes then read PC in that cycle (931 samples)"
/* fpga: The 65816 cycle list the fpga model differs in (shape65.h S65Override, a behavior override like MESENCE_WAI_ONE_FETCH; user decision, 2026-12-09): WAI. facts/wai-fpga-sim.md (GHDL MiSTer S-CPU, 754 wake rows, 0 misses): WAI's opcode fetch, then
 * one internal cycle at whose end WAIExec rises, then 6-clock wait cycles sampling the interrupt; the internal cycle at the fetch's end never samples, so even an interrupt
 * pending at WAI waits one wait cycle and the one more after it: the wait ends at fetch end + 18. As a unit: the fetch and three internal cycles (user, 2026-12-09), whose
 * end row samples at the third one's start (fetch end + 12): the core's wai_after with three internals gives the measured times. interp816 records bsnes's two idles; the
 * core pads the third (core_scpu_step, the mirror of mesence's drop). */
static const DevEmRule em_scpu_rules_fpga[] = {
  EM_SCPU_SCALAR(SCPU_R_SEQ_PROBE, 1, "sequences: the shared 65816 cycle lists are interp816's (bsnes behavior), found by probing it", EM_INH("fpga") C_SEQ_PROBE),
  EM_SCPU_SCALAR(SCPU_R_EXTRAS, S65_X_DL | S65_X_CROSS | S65_X_TAKEN, "extras of the dense keys: D.l != 0, index page cross, branch taken", EM_INH("fpga") C_EXTRAS),
  EM_SCPU_SCALAR(SCPU_R_IDLE_IRQ_EXTRA, S65_X_IRQ, "the idleIRQ variant of an entry (an interrupt pending at the last cycle of a 2-cycle implied opcode makes the internal cycle a read of PC)", EM_INH("fpga") C_IDLE_IRQ_EXTRA),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_AFTER, insn_rules_fpga.idle_after, 256, 1, "R1 idle after the opcode fetch (per opcode: internal cycles)", EM_INH("fpga") C_IDLE_AFTER),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_IRQ, insn_rules_fpga.idle_irq, 256, 1, "R1 idleIRQ opcodes (per opcode: nonzero = the internal cycle reads PC while an interrupt is pending)", EM_INH("fpga") C_IDLE_IRQ),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_END, insn_rules_fpga.idle_end, 256, 1, "R1 idle at the end (per opcode: internal cycles after the operation)", EM_INH("fpga") C_IDLE_END),
  EM_SCPU_ROWS(SCPU_R_IR_OP_MODE, insn_rules_fpga.op_mode, 256, 1, "R2 mode of each opcode (IR_M_*; the _W forms are the stores and read-modify-writes of the indexed modes)", EM_INH("fpga") C_OP_MODE),
  EM_SCPU_ROWS(SCPU_R_IR_OP_RMW, insn_rules_fpga.op_rmw, 256, 1, "R2 8-bit memory read-modify-write opcodes (nonzero: the internal cycle is the rmw_e_internal row)", EM_INH("fpga") C_OP_RMW),
  EM_SCPU_ROWS(SCPU_R_IR_PROGS, insn_rules_fpga.prog, IR_NMODES, sizeof(IrProg), "R2 mode programs (per mode IR_M_*: the steps kind, condition, address rule, argument; a zero kind ends)", EM_INH("fpga") C_PROGS),
  EM_SCPU_SCALAR(SCPU_R_IR_DPX_E_PTR, IR_FPGA_DPX_E_PTR, "dpx_e_ptr: SUM16", EM_INH("fpga") C_BSNES_DPX_E_PTR),
  EM_SCPU_SCALAR(SCPU_R_IR_RMW_E_INTERNAL, IR_FPGA_RMW_E_INTERNAL, "rmw_e_internal: IDLE", EM_INH("fpga") C_BSNES_RMW_E_INTERNAL),
  EM_SCPU_SCALAR(SCPU_R_IR_PLB_E_PULL, IR_FPGA_PLB_E_PULL, "plb_e_pull: PULLN (held)", "held: interp816's rule before the bsnes row changed (the 65816 pull, S incremented as 16 bit, then page 1 forced: $0200 at S.l == $FF); the fpga core's PLB at S.l == $FF is not measured (SCPU-36)"),
  EM_SCPU_SCALAR(SCPU_R_IR_ENTRY_ENDS_WAIT, IR_FPGA_ENTRY_ENDS_WAIT, "entry_ends_wait: 1", EM_INH("fpga") C_BSNES_ENTRY_ENDS_WAIT),
  EM_SCPU_INT_P(IR_INT_IRQ, IR_FPGA_INT_P_AND_IRQ, IR_FPGA_INT_P_OR_IRQ, "int_p IRQ: B clear in E mode", EM_INH("fpga") C_BSNES_INT_P_IRQ_NMI),
  EM_SCPU_INT_P(IR_INT_NMI, IR_FPGA_INT_P_AND_NMI, IR_FPGA_INT_P_OR_NMI, "int_p NMI: B clear in E mode", EM_INH("fpga") C_BSNES_INT_P_IRQ_NMI),
  EM_SCPU_INT_P(IR_INT_BRK, IR_FPGA_INT_P_AND_BRK, IR_FPGA_INT_P_OR_BRK, "int_p BRK: P with bit 4 set in E mode", EM_INH("fpga") C_BSNES_INT_P_BRK_COP_BRK),
  EM_SCPU_INT_P(IR_INT_COP, IR_FPGA_INT_P_AND_COP, IR_FPGA_INT_P_OR_COP, "int_p COP: P as it is", EM_INH("fpga") C_BSNES_INT_P_BRK_COP_COP),
  EM_SCPU_CUT(EM_SCPU_CUT_HDMA, QM_EVENT_HALT_HDMA, SHP_CHK_START_PLUS(3), 1, "cut: HDMA halt", C_FPGA_HDMA_SRC),
  EM_SCPU_CUT(EM_SCPU_CUT_DMA, QM_EVENT_HALT_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY, 1, "cut: DMA halt", EM_INH("fpga") C_DMA_SRC),
  EM_SCPU_CUT(EM_SCPU_CUT_REFRESH, QM_EVENT_HALT_REFRESH, SHP_CHK_END, 0, "cut: refresh halt",
    "facts/dma-fpga-sim.md (MiSTer CPU.vhd simulation): the refresh starts at the first CPU cycle boundary after its trigger; old core: bridge_sa1_publish_cycle (published after the cycle holding its point)"),
  EM_SCPU_CUT(EM_SCPU_CUT_IRQ, QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(4), 0, "cut: IRQ entry", C_FPGA_IRQ_SRC),
  EM_SCPU_CUT(EM_SCPU_CUT_NMI, QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(-1), 0, "cut: NMI entry", C_FPGA_NMI_SRC),
  EM_SCPU_NONE(SCPU_R_CUT + EM_SCPU_CUT_NMI_ENABLE, "cut: NMI entry (enabled in vblank): none", EM_INH_NONE("fpga")),
  EM_SCPU_INSN(SCPU_R_INSN_WAI_A,
    "FPGA_WAI_THREE_INTERNALS", "facts/wai-fpga-sim.md (MiSTer S-CPU simulation): WAI = fetch, one internal (WAIExec at its end), then wait cycles; the internal at the fetch's end never samples",
    "bsnes: the opcode fetch and two internal cycles before the wait, the first loop idle sampling at the fetch's end (interp816 shape FII)",
    S65_OV_BEHAVIOR, S65_OVK_REPLACE, 0x1f, 0, em_scpu_ops_fpga_wai, sizeof em_scpu_ops_fpga_wai, EM_K4('F','I','I','I'), NULL),
  EM_SCPU_NONE(SCPU_R_INSN_WAI_B, "insn.wai_cycles_b: none", EM_INH_NONE("fpga")),
  EM_SCPU_NONE(SCPU_R_INSN_STP, "insn.stp_cycles: none", EM_INH_NONE("fpga")),
  EM_SCPU_NONE(SCPU_R_INSN_IDLE_IRQ_FIRST, "insn.idle_irq_first: none", EM_INH_NONE("fpga")),
  EM_SCPU_NONE(SCPU_R_DUMMY_WRITE_STARTS, "dummy_write_starts: none", EM_INH_NONE("fpga")),
  EM_SCPU_NONE(SCPU_R_STOP_BLOCKED, "stop_blocked: none", EM_INH_NONE("fpga")),
};
static const DevExecUnit em_scpu_unit_fpga = { EM_DEV_SCPU, "fpga", NULL, em_scpu_rules_fpga, sizeof em_scpu_rules_fpga / sizeof em_scpu_rules_fpga[0], NULL };

/* ---- mesence ---- */
/* mesence, the 65816 cycle lists: interp816's (bsnes behavior), with MesenCE's differences as named overrides (shape65.h S65Override). Found by comparing an independent model of MesenCE's
 * access sequence (tests/shapes/mesence_scpu_model.h, all 256 opcodes x 5 modes x 8 extras) with the shared lists: 304 keys differ, in these four groups and no others. */
/* Cut rules: where each event is seen and where it takes the bus, from MesenCE's own mechanism (nothing here is a bsnes rule).
 *  HDMA: the HdmaStart event (SnesMemoryManager.cpp:244-248, at hclock 1104 = 276*4) runs BeginHdmaTransfer (SnesDmaController.cpp:364-371): _hdmaPending and _dmaStartDelay.
 *   ProcessCpuCycle (SnesCpu.cpp:123-132) runs ProcessPendingTransfers (SnesDmaController.cpp:380-417) at the START of every CPU cycle: the first call only clears the delay, the
 *   next one runs the HDMA. A request at clock d is seen at the first cycle start >= d (= the end of the cycle holding d) and the HDMA takes the bus one whole cycle later:
 *   seen at cycle ends, lag 1; no 4-clocks-before-a-read's-end check (bsnes), the event fires in the master-clock step (SnesMemoryManager.cpp:206-222).
 *  DMA: the $420B write (SnesDmaController.cpp:422-436) sets _dmaPending and _dmaStartDelay when the write executes, which is after the cycle's clocks
 *   (SnesMemoryManager.cpp:345-347); then as above: lag 1 from the write's end. Only a write cycle raises it.
 *  Refresh: SnesMemoryManager.cpp:211-213 fires the event in the 2-clock step that reaches hClock == _nextEventClock; ProcessEvent (:233-242) runs IncMasterClock40() there, in
 *   the middle of whatever access is in progress: the stall begins at the refresh point itself (an even clock), at any 2-clock step of a cycle; in a write's cycle always before
 *   the write (the write follows all of its clocks), in a read before or after the data access by the read's own split (speed - 4, then 4: :267-291).
 *  IRQ/NMI: SnesCpu.cpp:38-39 Exec: RunOp then CheckForInterrupts; the decision uses PrevIrqSource/NeedNmi, set by ProcessCpuCycle's DetectNmiSignalEdge
 *   (SnesCpu.Shared.h:317-348) at the START of the last cycle from the sources as they are then (IrqSource set by ProcessIrqCounters, InternalRegisters.h:103+; the vblank NMI is
 *   SetNmiFlag(1), InternalRegisters.h:148: NeedNmi at the first cycle start after it). The interrupt is taken iff its flag is up by the start of the last cycle (due <= start: sample 0)
 *   and, for the two-cycle implied opcodes, IdleOrRead (SnesCpu.Shared.h:388-396) turns the idle into a read of PC under the same condition.
 *  Interrupt counting (data, shape_model.h SHP_SAMPLE_CYCLES / SHP_LOCK_* / SHP_LOCKS_START, ShapeModel.dummy_write_starts):
 *   the vblank NMI is SetNmiFlag(1) (InternalRegisters.h:147-149): taken when one start at or after its due time falls by the last start = SHP_SAMPLE_CYCLES(0); the $4200-enable NMI is
 *   SetNmiFlag(2) (InternalRegisters.cpp:316-319): two starts = SHP_SAMPLE_CYCLES(1), its own kind QM_EVENT_NMI_ENABLE; IdleOrDummyWrite runs ProcessCpuCycle twice in E mode (SnesCpu.cpp:98-111):
 *   dummy_write_starts 2; ProcessCpuCycle sets IrqLock = ProcessPendingTransfers() (SnesCpu.cpp:123-132): a DMA or HDMA that ran at a start locks it: IrqSource is not sampled there
 *   (PrevIrqSource = 0, SHP_LOCK_SUPPRESS) and the NMI counter reaching 0 there is delayed one start (SHP_LOCK_DEFER; SnesCpu.Shared.h:325-347); the HDMA and DMA rules carry SHP_LOCKS_START (the
 *   refresh does not: IncMasterClock40 does not touch IrqLock). */
static const DevEmRule em_scpu_rules_mesence[] = {
  EM_SCPU_SCALAR(SCPU_R_SEQ_PROBE, 1, "sequences: the shared 65816 cycle lists are interp816's (bsnes behavior), found by probing it", EM_INH("mesence") C_SEQ_PROBE),
  EM_SCPU_SCALAR(SCPU_R_EXTRAS, S65_X_DL | S65_X_CROSS | S65_X_TAKEN, "extras of the dense keys: D.l != 0, index page cross, branch taken", EM_INH("mesence") C_EXTRAS),
  EM_SCPU_SCALAR(SCPU_R_IDLE_IRQ_EXTRA, S65_X_IRQ, "the idleIRQ variant of an entry (an interrupt pending at the last cycle of a 2-cycle implied opcode makes the internal cycle a read of PC)", EM_INH("mesence") C_IDLE_IRQ_EXTRA),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_AFTER, insn_rules_mesence.idle_after, 256, 1, "R1 idle after the opcode fetch (per opcode: internal cycles)", EM_INH("mesence") C_IDLE_AFTER),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_IRQ, insn_rules_mesence.idle_irq, 256, 1, "R1 idleIRQ opcodes (per opcode: nonzero = the internal cycle reads PC while an interrupt is pending)", EM_INH("mesence") C_IDLE_IRQ),
  EM_SCPU_ROWS(SCPU_R_IR_IDLE_END, insn_rules_mesence.idle_end, 256, 1, "R1 idle at the end (per opcode: internal cycles after the operation)", EM_INH("mesence") C_IDLE_END),
  EM_SCPU_ROWS(SCPU_R_IR_OP_MODE, insn_rules_mesence.op_mode, 256, 1, "R2 mode of each opcode (IR_M_*; the _W forms are the stores and read-modify-writes of the indexed modes)", EM_INH("mesence") C_OP_MODE),
  EM_SCPU_ROWS(SCPU_R_IR_OP_RMW, insn_rules_mesence.op_rmw, 256, 1, "R2 8-bit memory read-modify-write opcodes (nonzero: the internal cycle is the rmw_e_internal row)", EM_INH("mesence") C_OP_RMW),
  EM_SCPU_ROWS(SCPU_R_IR_PROGS, insn_rules_mesence.prog, IR_NMODES, sizeof(IrProg), "R2 mode programs (per mode IR_M_*: the steps kind, condition, address rule, argument; a zero kind ends)", EM_INH("mesence") C_PROGS),
  EM_SCPU_SCALAR(SCPU_R_IR_DPX_E_PTR, IR_MESENCE_DPX_E_PTR, "dpx_e_ptr: SUM16_PREV_PAGE",
    "MesenCE SnesCpu.Shared.h:508-533 GetDirectAddress / GetDirectAddressIndirectWordWithPageWrap, SnesCpu.Instructions.h:1306-1311: the 16-bit sums; a high byte at a zero low byte comes from the previous page (SCPU-18)"),
  EM_SCPU_SCALAR(SCPU_R_IR_RMW_E_INTERNAL, IR_MESENCE_RMW_E_INTERNAL, "rmw_e_internal: DUMMY_WRITE",
    "MesenCE SnesCpu.cpp:98-111 IdleOrDummyWrite; SnesCpu.Instructions.h:356,657,679,701,723,1037,1058: in E mode the old value is written back (SCPU-17)"),
  EM_SCPU_SCALAR(SCPU_R_IR_PLB_E_PULL, IR_MESENCE_PLB_E_PULL, "plb_e_pull: PULLN (held)",
    "held: interp816's rule before the bsnes row changed (the 65816 pull, S incremented as 16 bit, then page 1 forced: $0200 at S.l == $FF); MesenCE's PLB at S.l == $FF is not measured (SCPU-36)"),
  EM_SCPU_SCALAR(SCPU_R_IR_ENTRY_ENDS_WAIT, IR_MESENCE_ENTRY_ENDS_WAIT, "entry_ends_wait: 0",
    "MesenCE SnesCpu.Instructions.h:523-551 ProcessInterrupt leaves StopState; only ProcessHaltedState's wake does (SnesCpu.cpp:74-85); an interrupt up at WAI's fetch start is entered by WAI's own end check (SnesCpu.cpp:38-39; facts/mesence-wai-render.md D1)"),
  EM_SCPU_INT_P(IR_INT_IRQ, IR_MESENCE_INT_P_AND_IRQ, IR_MESENCE_INT_P_OR_IRQ, "int_p IRQ: bit 4 set in E mode", "MesenCE SnesCpu.Instructions.h:531-534: PushByte(PS | 0x20), and PS has the X flag (bit 4) set in emulation mode"),
  EM_SCPU_INT_P(IR_INT_NMI, IR_MESENCE_INT_P_AND_NMI, IR_MESENCE_INT_P_OR_NMI, "int_p NMI: bit 4 set in E mode", "MesenCE SnesCpu.Instructions.h:531-534: PushByte(PS | 0x20), and PS has the X flag (bit 4) set in emulation mode"),
  EM_SCPU_INT_P(IR_INT_BRK, IR_MESENCE_INT_P_AND_BRK, IR_MESENCE_INT_P_OR_BRK, "int_p BRK: P with bit 4 set in E mode", EM_INH("mesence") C_BSNES_INT_P_BRK_COP_BRK),
  EM_SCPU_INT_P(IR_INT_COP, IR_MESENCE_INT_P_AND_COP, IR_MESENCE_INT_P_OR_COP, "int_p COP: P as it is", EM_INH("mesence") C_BSNES_INT_P_BRK_COP_COP),
  EM_SCPU_CUT(EM_SCPU_CUT_HDMA, QM_EVENT_HALT_HDMA, SHP_CHK_END | SHP_LOCKS_START, 1, "cut: HDMA halt",
    "MesenCE SnesDmaController.cpp:364-417, SnesCpu.cpp:123-132: seen at a cycle start (the previous cycle's end), taken one whole cycle later (the start delay)"),
  EM_SCPU_CUT(EM_SCPU_CUT_DMA, QM_EVENT_HALT_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY | SHP_LOCKS_START, 1, "cut: DMA halt",
    "MesenCE SnesDmaController.cpp:422-436 + SnesMemoryManager.cpp:345-347: set after the write's clocks, taken one whole cycle later"),
  EM_SCPU_CUT(EM_SCPU_CUT_REFRESH, QM_EVENT_HALT_REFRESH, SHP_CHK_ANY2 | SHP_LAND_BEFORE_WRITE, 0, "cut: refresh halt",
    "MesenCE SnesMemoryManager.cpp:206-242: at its own clock, inside the access in progress (any 2-clock step)"),
  EM_SCPU_CUT(EM_SCPU_CUT_IRQ, QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0) | SHP_LOCK_SUPPRESS, 0, "cut: IRQ entry",
    "MesenCE SnesCpu.Shared.h:339-345 (PrevIrqSource at the start of the last cycle; 0 under IrqLock, :343-345), :388-396 IdleOrRead, SnesCpu.cpp:45-60"),
  EM_SCPU_CUT(EM_SCPU_CUT_NMI, QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE_CYCLES(0) | SHP_LOCK_DEFER, 0, "cut: NMI entry",
    "MesenCE SnesCpu.Shared.h:317-337 (NeedNmi at the cycle start after SetNmiFlag(1), InternalRegisters.h:148; IrqLock delays it one start, :327-332), :388-396, SnesCpu.cpp:45-60"),
  EM_SCPU_CUT(EM_SCPU_CUT_NMI_ENABLE, QM_EVENT_NMI_ENABLE, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE_CYCLES(1) | SHP_LOCK_DEFER, 0, "cut: NMI entry (enabled in vblank)",
    "MesenCE InternalRegisters.cpp:316-319 SetNmiFlag(2) when $4200 enables NMI in vblank: two cycle starts (SnesCpu.Shared.h:317-337), :388-396 (NmiFlagCounter == 1), IrqLock as the NMI"),
  EM_SCPU_INSN(SCPU_R_INSN_WAI_B,
    "MESENCE_WAI_ONE_FETCH", "SnesCpu.Instructions.h:1181-1197 WAI (RunOp 0xCB: no addressing mode, no idle); SnesCpu.cpp:63-86 ProcessHaltedState (one Idle() per Exec, one more after the wake)",
    "bsnes: the opcode fetch and two internal cycles before the wait (interp816 shape FII)",
    S65_OV_BEHAVIOR, S65_OVK_REPLACE, 0x1f, 0, em_scpu_ops_wai, sizeof em_scpu_ops_wai, EM_K4('F',0,0,0), NULL),
  EM_SCPU_INSN(SCPU_R_INSN_STP,
    "MESENCE_STP_FETCH_IDLE", "SnesCpu.Shared.h RunOp 0xDB: AddrMode_Imp(); STP(); Instructions.h:1175-1179; SnesCpu.cpp:69-73 (each Exec while stopped: IncMasterClock4, no CPU cycle)",
    "bsnes: the opcode fetch and two internal cycles (interp816 shape FII)",
    S65_OV_BEHAVIOR, S65_OVK_REPLACE, 0x1f, 0, em_scpu_ops_stp, sizeof em_scpu_ops_stp, EM_K4('F','I',0,0), NULL),
  EM_SCPU_INSN(SCPU_R_INSN_IDLE_IRQ_FIRST,
    "MESENCE_STP_XBA_IDLE_IRQ", "SnesCpu.Shared.h:388-396 IdleOrRead called by AddrMode_Imp (Instructions.h:1357-1360) for RunOp 0xDB (STP) and 0xEB (XBA)",
    "bsnes: idleIRQ is only the last cycle of the 31 two-cycle implied opcodes (instructions-other.cpp, memory.cpp idleIRQ); XBA and STP have none. Here the variant is the FIRST internal cycle (index 1), "
    "sampled at its own start: not the instruction's last cycle",
    S65_OV_BEHAVIOR, S65_OVK_IRQ_IDLE_AT, 0x1f, 1, em_scpu_ops_stp_xba, sizeof em_scpu_ops_stp_xba, EM_K4(0,0,0,0),
    "interp816 has no idleIRQ read in XBA/STP; the core's variant selection (core_scpu_idle_irq) samples the last cycle only: both need approval/changes"),
  EM_SCPU_SCALAR(SCPU_R_DUMMY_WRITE_STARTS, 2, "dummy_write_starts: cycle starts a dummy write counts for interrupt sampling", "MesenCE SnesCpu.cpp:98-111 IdleOrDummyWrite runs ProcessCpuCycle twice in E mode"),
  EM_SCPU_SCALAR(SCPU_R_STOP_BLOCKED, (int64_t)(QM_EVENT_BIT(QM_EVENT_HALT_HDMA) | QM_EVENT_BIT(QM_EVENT_HALT_DMA)), "stop_blocked: the event kinds that never land while stopped (HDMA, DMA)", "MesenCE SnesCpu.cpp:63-73 ProcessHaltedState: 4-clock steps with no ProcessCpuCycle and no ProcessPendingTransfers (SnesCpu.cpp:123-132); facts/mesence-wai-render.md: zero transfers with HDMA enabled on the lines crossed"),
  EM_SCPU_NONE(SCPU_R_INSN_WAI_A, "insn.wai_cycles_a: none", EM_INH_NONE("mesence")),
};
static const DevExecUnit em_scpu_unit_mesence = { EM_DEV_SCPU, "mesence", NULL, em_scpu_rules_mesence, sizeof em_scpu_rules_mesence / sizeof em_scpu_rules_mesence[0], NULL };

/* The engine's instruction-behavior rows resolved from its unit into the form the tiers read (insn_rules.h). 1 when every row is present, 0 when one is missing or the
 * unit does not resolve (out is then incomplete). The interpreter's compiled instances (insn_rules_data.h) equal this view (tests/shapes/em_insn_rules_test.c). */
static inline int em_scpu_insn_rules(const DevExecUnit *u, InsnRules *out) {
  const DevEmRule *r;
  memset(out, 0, sizeof *out);
  const struct { uint32_t id; uint8_t *dst; } rows[5] = { { SCPU_R_IR_IDLE_AFTER, out->idle_after }, { SCPU_R_IR_IDLE_IRQ, out->idle_irq }, { SCPU_R_IR_IDLE_END, out->idle_end },
                                                        { SCPU_R_IR_OP_MODE, out->op_mode }, { SCPU_R_IR_OP_RMW, out->op_rmw } };
  for (unsigned i = 0; i < 5; i++) {
    if (!emr_unit_find(u, rows[i].id, &r, NULL) || r->kind != EM_RK_ROWS || r->nrows != 256 || r->rowsize != 1) return 0;
    memcpy(rows[i].dst, r->rows, 256);
  }
  if (!emr_unit_find(u, SCPU_R_IR_PROGS, &r, NULL) || r->kind != EM_RK_ROWS || r->nrows != IR_NMODES || r->rowsize != sizeof(IrProg)) return 0;
  memcpy(out->prog, r->rows, sizeof out->prog);
  const struct { uint32_t id; uint8_t *dst; } sc[4] = { { SCPU_R_IR_DPX_E_PTR, &out->dpx_e_ptr }, { SCPU_R_IR_RMW_E_INTERNAL, &out->rmw_e_internal }, { SCPU_R_IR_ENTRY_ENDS_WAIT, &out->entry_ends_wait },
                                                       { SCPU_R_IR_PLB_E_PULL, &out->plb_e_pull } };
  for (unsigned i = 0; i < 4; i++) {
    if (!emr_unit_find(u, sc[i].id, &r, NULL) || r->kind != EM_RK_VALUE) return 0;
    *sc[i].dst = (uint8_t)r->value;
  }
  for (unsigned k = 0; k < IR_INT_KINDS; k++) {
    if (!emr_unit_find(u, SCPU_R_IR_INT_P + k, &r, NULL) || r->kind != EM_RK_VALUE) return 0;
    out->int_p_and[k] = (uint8_t)r->value; out->int_p_or[k] = (uint8_t)(r->value >> 8);
  }
  return 1;
}

/* The definitions of a registered built-in model (NULL for any other name: a model registered with its own fields, e.g. by a test, has no rows here). */
static inline const DevExecUnit *em_scpu_unit_for(const char *name) {
  return !strcmp(name, "bsnes") ? &em_scpu_unit_bsnes : !strcmp(name, "fpga") ? &em_scpu_unit_fpga : !strcmp(name, "mesence") ? &em_scpu_unit_mesence : NULL;
}
static inline const DevCostTable *em_scpu_cost_for(const char *name) {
  return !strcmp(name, "bsnes") ? &em_scpu_cost_bsnes : !strcmp(name, "fpga") ? &em_scpu_cost_fpga : !strcmp(name, "mesence") ? &em_scpu_cost_mesence : NULL;
}
/* The length of the cycle list the unit gives the 65816 opcode `op` by a REPLACE override (WAI, STP), or 0 when the unit has none: the shared probe's list stands. The core reads
 * this to pad or drop the cycles interp816 records for WAI / STP (core_scpu_step). */
static inline unsigned em_scpu_replace_len(const DevExecUnit *u, uint8_t op) {
  const DevEmRule *rs[64];
  const unsigned k = emr_unit_resolve(u, rs, 64);
  unsigned len = 0;
  for (unsigned i = 0; k != ~0u && i < k; i++) {
    const DevEmRule *e = rs[i];
    if (e->id < SCPU_R_INSN || e->id >= SCPU_R_INSN_END || (uint8_t)(e->value >> 8) != S65_OVK_REPLACE) continue;
    for (unsigned o = 0; o < e->nrows; o++) if (((const uint8_t *)e->rows)[o] == op) { len = 0; for (unsigned c = 0; c < 4; c++) len += ((uint32_t)(e->value >> 32) >> (8 * c) & 0xffu) != 0; }
  }
  return len;
}
#endif

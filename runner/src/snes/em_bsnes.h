/* em_bsnes.h: the bsnes execution model, ONE object (em_engine_bsnes) that implements every device header (em_model.h): its S-CPU cost table, then a full unit per device, a value and a citation
 * for every row, no base. The behavior of each device lives here, implemented against the device's header (dev_*.h). Header-only: the units are read by the model descriptors
 * (shape_models_builtin.c), the per-pair cache (em_frame.c) and the tests. */
#ifndef SNES_EM_BSNES_H
#define SNES_EM_BSNES_H
#include "em_model.h"
#include "em_cite.h"
#include "cost_scpu.h"
#include "insn_rules_data.h"
#include "shape65.h"
#include "shapes/dma_shape.h"
#include "shapes/halt_shapes.h"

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

static const EmJoyRec em_scpu_joy_bsnes = { 0, 256, 0, 0, 4096, 1, 17, 1, 0,
  { 0, 0, 256, 512, 768, 1024, 1280, 1536, 1792, 2048, 2304, 2560, 2816, 3072, 3328, 3584, 3840 } };
static const EmResetRec em_scpu_reset_bsnes = { 22, 0, 1, 0, 0, 0x01ff, 0x34, 0 };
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
  /* the beam points, register rules and reset entry (moved from ShapeScpuPoints / ShapeModel, em-neutral2) */
  EM_RULE_VALUE(SCPU_R_NMI_SEEN, 6, "nmi_seen",
    "bsnes v115 sfc/cpu/timing.cpp:11-16 (stepOnce polls at hcounter = 2 mod 4), cpu/irq.cpp:7-17 nmiPoll: the hc 2 poll of line vdisp "
    "raises nmiLine and nmiHold, the hc 6 poll lowers nmiHold and, NMI enabled, sets nmiTransition; lastCycle() (irq.cpp:89-94) at the "
    "last cycle's start takes it: seen at the line start + 6"),
  EM_RULE_VALUE(SCPU_R_READ_SAMPLE, EM_P2(0, 4), "read_sample",
    "bsnes v115 sfc/cpu/memory.cpp:9-46 read(): dmaEdge, step(clockCount - 4), bus.read, step(4): sampled at the cycle's start + "
    "length - 4 (6: +2, 8: +4, 12: +8)"),
  EM_RULE_VALUE(SCPU_R_RDNMI, EM_P4(2, 2, 2, 4), "rdnmi",
    "bsnes v115 sfc/cpu/irq.cpp:7-17 nmiPoll at every hcounter = 2 mod 4 (timing.cpp:14): the hc 2 poll of line vdisp sets nmiLine and "
    "nmiHold, the hc 6 poll lowers nmiHold, the hc 2 poll of line 0 (vcounter(2) < vdisp) clears nmiLine; irq.cpp:53-59 rdnmi() clears "
    "nmiLine only when nmiHold is 0: a read at hc 2..5 keeps it"),
  EM_RULE_VALUE(SCPU_R_POWER_REGS, EM_POWER_REGS(255, 255, 65535, 1, 1), "power_regs",
    "bsnes v115 cpu/cpu.hpp:138-146 (io.pio $FF, wrmpya $FF, wrdiva $FFFF), :201-232 (every DMA channel field all ones), cpu/io.cpp:44 "
    "($4213 returns io.pio, the $4201 value), :65-92 readDMA ($43xB and $43xF the same register, $43xC-$43xE not decoded: open bus); "
    "refs/bsnes-probes/S3"),
  EM_RULE_VALUE(SCPU_R_OPEN_BUS, 1, "io_reads_keep_mdr",
    "bsnes v115 cpu/memory.cpp:43-44: read() sets r.mdr only when (address & 0x40fc00) != 0x4000; refs/bsnes-probes/S24"),
  EM_RULE_VALUE(SCPU_R_TIMEUP_KEEP, 4, "timeup_keep_len",
    "bsnes v115 cpu/irq.cpp:19-32 irqPoll: the raising poll sets irqHold, the next poll (4 clocks later) clears it; :61-68 timeup() "
    "clears irqLine only when irqHold is 0"),
  EM_RULE_VALUE(SCPU_R_WRIO_LATCH, 1, "wrio_latch",
    "bsnes v115 cpu/io.cpp:138-141: $4201 with io.pio bit 7 set and data bit 7 clear calls ppu.latchCounters() (ppu-fast/io.cpp:7-11: "
    "hdot, vcounter) at the write, after its cycle's clocks (cpu/memory.cpp:79-80)"),
  EM_RULE_VALUE(SCPU_R_IRQ_LOCK, 1, "irq_lock",
    "bsnes v115 cpu/irq.cpp:34-51 nmitimenUpdate sets status.irqLock; cpu/memory.cpp:39,80 (and idle) clear it after the next cycle's "
    "clocks; irq.cpp:89-94 lastCycle() skips both interrupt tests while it is set"),
  EM_RULE_VALUE(SCPU_R_IRQ_SHORT_END, EM_SHORT_END(-1, 241), "irq_short_end",
    "bsnes v115 cpu/irq.cpp:29: hcounter(10) == (HTIME + 1) * 4 = 1360 is never reached on the 1360-clock line "
    "(cnt/counter-inline.hpp:55-58): no match, none carried (was SCPU_E_IRQ_SHORT_END: match at line 241 H 0, the old core's)"),
  EM_RULE_VALUE(SCPU_R_HALTS_IN_CYCLE, (int64_t)0x2ull, "halts_in_cycle",
    "bsnes cpu/timing.cpp step(): the refresh runs inside step(), called from the access in progress (memory.cpp read/write/idle "
    "return after it), after that cycle's lastCycle() sample (cpu/irq.cpp:89)"),
  EM_RULE_VALUE(SCPU_R_HALTS_AFTER_SAMPLE, (int64_t)0x5ull, "halts_after_sample",
    "bsnes v115 cpu/memory.cpp:3-8,9-46,60-80 read()/write()/idle(): dmaEdge() (cpu/timing.cpp:161-201: dmaRun, hdmaRun) is the first "
    "thing the access does, after the opcode's lastCycle() (cpu/irq.cpp:89-94, processor/wdc65816/registers.hpp:30 `L` before the last "
    "access): an interrupt that becomes due inside the DMA is sampled at the next opcode's last cycle (gate fzero field 123)"),
  EM_RULE_VALUE(SCPU_R_SRAM_POWER, 255, "sram_power",
    "bsnes v115 memory/writable.hpp:8 allocate() fills $FF (cartridge/load.cpp:119-125)"),
  EM_RULE_VALUE(SCPU_R_RESET_KEEPS_MEMORIES, 1, "reset_keeps_memories",
    "bsnes v115 ppu-fast/ppu.cpp:186-190 clears VRAM/CGRAM/objects only when !reset; dsp/dsp.cpp:49-65 soft_reset keeps the DSP RAM; "
    "smp/smp.cpp:40-51 keeps ARAM"),
  EM_RULE_VALUE(SCPU_R_TIMEUP_SAMPLED, 0, "timeup_withdraws_sampled",
    "bsnes v115 cpu/irq.cpp:89-94 lastCycle() runs before the last cycle's access and latches irqTransition into irqPending (irqTest consumes it); the $4211 read of that cycle (cpu/io.cpp:34 timeup(), irq.cpp:63-68) clears irqLine / irqTransition only afterwards, so the interrupt is still taken; gate irq.smc / blobs_irq field 6; inventory SCPU-07"),
  EM_RULE_VALUE(SCPU_R_HALT_AGE_FROM_DUE, 1, "halt_age_from_due",
    "bsnes v115 cpu/timing.cpp:76-85 sets hdmaPending at the step end where hcounter >= position and cpu/timing.cpp:161-193 dmaEdge serves it from the second cycle start after, both from the S-CPU cycle sequence alone: how the SA-1 synchronization splits the publication of an instruction does not enter; gate ooooo field 239; inventory SCPU-07 / SA1-14"),
  EM_RULE_VALUE(SCPU_R_CHIP_IRQ_AT_SYNC, 1, "chip_irq_at_sync",
    "bsnes v115 sfc/cpu/timing.cpp:19-83 CPU::step<Clocks,Synchronize>: only the bus steps of a read (step<N-4,1> before the access, step<4,0> after) and of a write (step<N,1>) synchronize the coprocessors, an idle step "
    "(memory.cpp:1-7 step<6,0>) does not; sfc/coprocessor/sa1/sa1.cpp:88-90 SA1::step (clock += 2 master; synchronizeCPU() hands over when clock >= 0) and sa1/memory.cpp:65-73 write(): step() then writeIOSA1, "
    "so an SA-1 write ending at the synchronization time is made after it; sa1/io.cpp:115-124 ($2209) cpu.irq(1); sfc/cpu/irq.cpp:77-82,90-95 lastCycle() reads r.irq before the last cycle's bus step. The poll sees an SA-1 "
    "write that ended strictly before the last synchronization (case sa1_line_sync; gate ooooo field 1973; inventory SCPU-29)"),
  EM_RULE_VALUE(SCPU_R_CART_RAM_HEADER, 1, "cart_ram_header",
    "bsnes v115 heuristics/super-famicom.cpp:490-508 ramSize() = 1024 << min(data[header+0x28] & 15, 8) (0 = none) and expansionRamSize() = the same of data[header+0x0d] when data[header+0x2a] == 0x33 (a GSU board: 32 KiB), "
    "header = $7fb0 / $ffb0 / $407fb0 / $40ffb0; :92-98 manifest: one RAM Save memory each, the board's RAM is the first; the type, chipset and RAM bytes are not consulted otherwise, so a header of $FF in the unused bytes "
    "(hvdma $FFBD with maker $33, hvdma_max all $FF) gives 256 KiB, filled with sram_power; case cart_ram_header; hvdma, hvdma_max"),
  EM_RULE_VALUE(SCPU_R_IRQ_POWER_TIME, 0x1ff | 0x1ffll << 16, "irq_power_time",
    "bsnes v115 sfc/cpu/cpu.hpp:149-150 `uint12 htime = 0x1ff + 1 << 2; uint9 vtime = 0x1ff;` (io.cpp:191-200 holds htime as (register + 1) << 2: the register is $1ff, with the V-IRQ never matching line 511 and the H-IRQ never matching the line's 1364 clocks), so an H/V IRQ enabled without a write of $4207-$420A does not occur; case irq_power_time; smk fields 134-135"),
  EM_RULE_VALUE(SCPU_R_IRQ_AFTER_NMI, 1, "irq_after_nmi",
    "bsnes v115 sfc/cpu/irq.cpp:89-94 lastCycle() `if(nmiTest()) nmiPending = interruptPending = 1; if(irqTest()) irqPending = interruptPending = 1` (two independent latches, irqTest = !r.p.i at the poll), "
    "sfc/cpu/cpu.cpp:37-50 main() `if(nmiPending) { nmiPending = 0; vector = 0xffea; return interrupt(); } if(irqPending) { irqPending = 0; vector = 0xffee; return interrupt(); }`: the NMI entry (which sets I, "
    "processor/wdc65816/instruction.cpp interrupt()) does not clear irqPending, so the IRQ entry follows it before the first NMI-handler instruction; case irq_after_nmi (probe q_3000, bsnes probe build 1ee3f17cde1e, "
    "field 11 first); the SA-1's own CPU has one interruptPending and one vector (sa1/sa1.cpp:57-84), so no such latch there"),
  EM_RULE_VALUE(SCPU_R_LOROM_LOW_HALF, 0, "lorom_low_half",
    "bsnes v115 target-bsnes/resource/system/boards.bml `board: LOROM` / `LOROM-RAM` (selected by heuristics/super-famicom.cpp:253,296-307 for a LoROM header; the `#A` variant only up to 2 MiB): ROM at 00-7d,80-ff:8000-ffff only, so $40-$7D / $C0-$FF:0000-7FFF is unmapped and reads open bus (the ROM above 2 MiB is not mirrored into the lower halves); gate celeste field 1612; inventory SCPU-34"),
  EM_RULE_ROWS(SCPU_R_JOY, &em_scpu_joy_bsnes, 1, sizeof(EmJoyRec), "joy",
    "bsnes v115 sfc/cpu/timing.cpp:6-9,15 (joypadEdge when counter.cpu & 255 == 0; counter.cpu counts from power, cpu.cpp:111), "
    ":103-109 (autoJoypadCounter = 0 at line 0), :204-274 joypadEdge (non-fast path, configuration fastJoypadPolling false): on lines "
    ">= vdisp; counter 0 caches $4200 bit 0 (:245); autoJoypadActive = counter <= 15 at every edge, whatever the enable (:246; $4212 "
    "bit 0, io.cpp:39): busy from edge 0 to edge 16 = 4096; enabled: at counter 0 latch(1), latch(0) (pads taken at the start) and the "
    "registers cleared, then one bit per edge 0..15 (:249-270): bit 0 shifted in at the start, complete at start + 3840; the bits "
    "through controllerPort->data() (serial: controller/gamepad/gamepad.cpp latch() resets the pad counter and takes the buttons on "
    "the fall, data() returns bit[counter++], 1 from 16 on)"),
  EM_RULE_ROWS(SCPU_R_RESET_ENTRY, &em_scpu_reset_bsnes, 1, sizeof(EmResetRec), "reset_entry",
    "bsnes sfc/cpu/cpu.cpp main() resetPending: 22 x step<6,0>() (no bus cycle, no DMA edge), then interrupt() "
    "(processor/wdc65816/instruction.cpp:1-14) from power() (wdc65816.cpp:17-35: PC 000000, S 01FF, P 34, E 1): read(PC), idle(), push "
    "PC.h, PC.l, P & ~0x10 (memory.cpp:39-42: written; E: S.l--), read 00FFFC/D"),
};
static const DevExecUnit em_scpu_unit_bsnes = { EM_DEV_SCPU, "bsnes", NULL, em_scpu_rules_bsnes, sizeof em_scpu_rules_bsnes / sizeof em_scpu_rules_bsnes[0], NULL, 0, NULL };


/* bsnes v115 DMA placement (execution model). General DMA: an HDMA request lands at the dmaEdge after the set-up step<8> (cpu/dma.cpp:19), after each channel's
 * step<8> (:111) and after each byte (:117), never in the tail; no request age (cpu/timing.cpp:161-193 tests hdmaPending only; the age rule 1 / 16 was the newer
 * tree's hdmaRequested); a refresh at every step end (timing.cpp:53; a byte = two step<4>, dma.cpp:64-69). HDMA nested in a running DMA (dmaEnable() true):
 * no alignment, no tail, hdmaRun's step<8> and the work counted in counter.dma (timing.cpp:172-181, dma.cpp:35-41, Channel::step). same_edge unchanged. */
/* the records are the DmaNative of the rows without their `source` (the row's citation; the record's bytes up to `source` are what a unit hashes) */
static const DmaNative em_dma_native_bsnes[2] = {
  { .landing = { .land = { { DMA_LAND_PART_END, DMA_LAND_SLOT, DMA_LAND_NONE }, { DMA_LAND_STEP, DMA_LAND_STEP, DMA_LAND_STEP } }, .min_age = { { 0, 0, 0 }, { 0, 0, 0 } },
                 .slot_step = 4, .channel_step = 8, .end_lands = { 0, 1 } },   /* a refresh the tail step's end reaches runs before the next cycle: timing.cpp:66-77 step<>, :196-200 the tail step(clockCount - counter.dma % clockCount) */
    .same_edge = { 1, 1, 0, 1, 0 },
    /* the family rules (D12, D14, D16): cpu/dma.cpp:141-145 hdmaSetup and :172-175 hdmaTransfer clear dmaEnable (init: enabled channels, line: active);
     * :109-123 dmaRun: `do { transfer; edge(); } while(dmaEnable && --transferSize)`: a cut at the overhead edge (:113) still moves one byte, and the
     * byte before a cut does not count down (DAS = N - k + 1); timing.cpp:170-183: a nested HDMA that leaves no channel enabled takes the tail
     * clockCount - counter.dma % clockCount, and :185-193 a DMA with no channel enabled is skipped (`if(dmaEnable())`); :170-200: every request pending
     * at a serve edge runs there, HDMA first (one halt); counter.dma (cpu.hpp counter, dma.cpp:17,31,38,49) is only set by an aligned start, so an
     * unaligned HDMA's tail rounds the value left by the previous halt; :171-183: hdmaPending dropped with hdmaEnable() false leaves dmaActive set
     * (the next request is served at its first edge). */
    .family = { .defined = 1, .cancel_init = 1, .cancel_line = 1, .keep_one_byte = 1, .das_residue = 1, .cut_hdma_tail = 1, .empty_halts = 0,
                .join = DMA_JOIN_EDGE, .join_lead = 0, .carried_counter = 1, .stale_accept = 1 } },
  { .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE }, { DMA_LAND_STEP, DMA_LAND_STEP, DMA_LAND_STEP } }, .slot_step = 4, .channel_step = 4 },
    .nested = { 1, 0, 0, 1, 0 }, .same_edge = { 1, 0, 1, 0, 0 } },
};

/* ---- bsnes ---- */
static const EmHaltRec em_dma_halt_bsnes[4] = { { 4, HALT_PUBLISH_MID_READ, 0, 0, 0 }, { 4, HALT_PUBLISH_CYCLE_END, 0, 0, 1 }, { 4, HALT_PUBLISH_CYCLE_END, 1, 1, 0 }, { 0, HALT_PUBLISH_CYCLE_END, 0, 0, 0 } };
static const DevEmRule em_dma_rules_bsnes[] = {
  EM_DMA_NATIVE(DMA_R_NATIVE_GENERAL, em_dma_native_bsnes, 0, "dma.native_general",
    "bsnes v115 cpu/timing.cpp:53,66-77,161-201, cpu/dma.cpp:16-22,64-69,100-123,141-145,172-175, cpu/memory.cpp:1-11 (idle: dmaEdge, then step<6,0>)",
    "bsnes v115 (k_bsnes_dma_native): HDMA inside a DMA lands with no request age and runs with no alignment (was min_age 1 / 16 and "
    "nested align 8, the newer tree's)"),
  EM_DMA_NATIVE(DMA_R_NATIVE_HDMA, em_dma_native_bsnes, 1, "dma.native_hdma",
    "bsnes v115 cpu/timing.cpp:53,170-183, cpu/dma.cpp:35-41,52-55,64-69",
    "bsnes v115 (k_bsnes_dma_native): HDMA inside a DMA lands with no request age and runs with no alignment (was min_age 1 / 16 and "
    "nested align 8, the newer tree's)"),
  EM_RULE_VALUE(DMA_R_SETS_MAR, 1, "dma.sets_mar",
    "bsnes v115 cpu/dma.cpp:97 Channel::transfer sets cpu.r.mar = addressA before every byte's readA / writeA (HDMA: :152, :162, :166 hdmaReload, and the same transfer for each byte); sa1/rom.cpp:1-7 ROM::conflict() tests cpu.r.mar; inventory SA1-13"),
  EM_RULE_VALUE(DMA_R_PREEMPTS_WAIT_CYCLE, 1, "dma.preempts_wait_cycle",
    "bsnes v115 cpu/timing.cpp:178-181 step(status.clockCount - counter.dma % status.clockCount): clockCount is the cycle the halt preempts; instructionWait (wdc65816/instructions-other.cpp:74-80) runs idle() (clockCount 6, cpu/memory.cpp:1-7) for every wait cycle; inventory SCPU-15 / REF-08; gate ooooo field 208"),

  EM_RULE_ROWS(DMA_R_HALT_TRIGGERS, em_dma_halt_bsnes, 4, sizeof(EmHaltRec), "dma.halt_triggers",
    "bsnes v115 cpu/timing.cpp:52-62 step<>: the refresh and the HDMA request are checked after every step, and a read is step<speed-4> then step<4>, so a request is seen 4 clocks before a read's end and a refresh stalls mid-read (published 4 before the read's end); a general DMA start is raised by the $420B write (cpu/io.cpp) and seen at the write's end; cpu/timing.cpp:64-75,116-119: the HDMA init only if hdmaEnable() when the setup position is reached, the HDMA line only if hdmaActive() at 1104 and only on lines before vdisp (moved unchanged from halt_shapes.c native columns)"),
};

static const DevEmRule em_refresh_rules_bsnes[] = {
  EM_RULE_VALUE(REFRESH_R_BEFORE_DMA, 1, "refresh_before_dma",
    "bsnes v115 cpu/timing.cpp:52-62 (step<> runs the refresh inside the access in progress), :161-201 + memory.cpp "
    "read()/write()/idle() (dmaEdge() before the cycle's own step: $420B only sets dmaPending, the DMA runs at the dmaEdge of the "
    "cycle after the first); probe refs/bsnes-probes rf0 (the cycle after the write 48 clocks, the DMA's 32 after it); inventory REF-02"),
  EM_RULE_VALUE(REFRESH_R_BEFORE_WRITE, 1, "refresh_before_write",
    "bsnes v115 cpu/timing.cpp:52-62 step<> runs the refresh after the whole step of a write cycle, then memory.cpp:60-80 write() "
    "calls bus.write: the write's bus access follows the refresh due inside its cycle (gate celeste field 227; inventory SCPU-07 / "
    "PPU-08)"),
};

static const EmCounterRec em_ppu_counter_bsnes = { 225, 240, 262, 1, 1, 1, 0 };
static const DevEmRule em_ppu_rules_bsnes[] = {
  EM_RULE_VALUE(PPU_R_INIDISP_OAM_RESET, 1, "inidisp_oam_reset",
    "bsnes v115 ppu-fast/io.cpp:196-198: INIDISP write with io.displayDisable (the old value) set and cpu.vcounter() == vdisp() calls "
    "oamAddressReset(); refs/bsnes-probes/P31"),
  EM_RULE_VALUE(PPU_R_INTERLACE_LINE, 0, "interlace_line",
    "bsnes v115 ppu/counter/counter-inline.hpp:20-23: time.interlace = ppu.interlace() when vcounter reaches 128, and ppu.interlace() is the PPU's display.interlace, latched from io.interlace "
    "at the PPU's line 0 (ppu-fast/ppu.cpp:113, ppu/main.cpp:11; a $2133 write synchronizes the PPU first, ppu-fast/io.cpp:193), so the bit the field's length (vperiod +1 when interlace && !field) "
    "and the short line (:55-58) follow is the one at the field's start; a write after line 0 acts from the next field (sweep demo_irq field 21; was 128: the live bit)"),
  EM_RULE_VALUE(PPU_R_ACCESS_RULE, 1, "ppu_access_rule",
    "bsnes v115 ppu-fast/io.cpp:43-77: display on, V < vdisp: OAM read at latch.oamAddress, OAM write to $0218; display on, 0 < V < "
    "vdisp, 88 <= H < 1096: CGRAM at latch.cgramAddress; neither latch is ever set (ppu.hpp:60-61): 0"),
  EM_RULE_VALUE(PPU_R_POWER_INIDISP, 128, "ppu_power_inidisp",
    "bsnes v115 ppu-fast/ppu.cpp:193 power(): io = {}, IO::displayDisable = 1 (ppu.hpp:80): force blank, brightness 0"),
  EM_RULE_VALUE(PPU_R_HDMA_VRAM_BLOCK, 1, "ppu_hdma_vram_block",
    "bsnes v115 ppu-fast/io.cpp:31-32 writeVRAM: !displayDisable && vcounter < vdisp drops the write, whoever makes it (HDMA included)"),
  EM_RULE_VALUE(PPU_R_FIELD_POWER, 0, "ppu_field_power",
    "bsnes v115 ppu-fast/io.cpp:177 ORs the counter's field() into $213F bit 7; the field is 0 at power (ppu/counter/counter.hpp:37, "
    "counter-inline.hpp:78-83 reset via ppu-fast/ppu.cpp:179) and flips when vcounter wraps to 0 (:29-31), so the power-on frame reads "
    "0, the next 1 (the leaf's own power-on flip made it 1)"),
  EM_RULE_VALUE(PPU_R_OBJ_OVER_VBLANK, 1, "ppu_obj_over_vblank",
    "bsnes v115 ppu-fast/ppu.cpp main caches each line (Line::cache) and cpu/timing.cpp step() runs PPUfast::Line::flush when vcounter() == ppu.vdisp() (also ppu.cpp scanline at 240), which "
    "renders the cached lines (line.cpp:4-24: renderObject, object.cpp:95-96 sets io.obj.rangeOver / timeOver); io.cpp:169 reads them, ppu.cpp:119-120 clears them at vcounter 0: "
    "$213E bits 6-7 read the field's flags only from the V-blank line; case ppu_obj_over, sweep speed_test_v51 f43"),
  EM_RULE_VALUE(PPU_R_OBJ_OVER_LAYER, 1, "ppu_obj_over_layer",
    "bsnes v115 ppu-fast/object.cpp:2 renderObject returns when neither aboveEnable ($212C bit 4) nor belowEnable ($212D bit 4) is set, before the range / time evaluation of object.cpp:95-96: "
    "a line rendered with the object layer off on both screens sets no flag; case ppu_obj_layer, sweep speed_test_v51 f43"),
  EM_RULE_VALUE(PPU_R_FIELD_AT_SYNC, 1, "ppu_field_at_sync",
    "bsnes v115 ppu-fast/io.cpp:177 reads field() of the PPU's own counter; the PPU thread runs whole steps (ppu-fast/ppu.cpp main: the line's end for lines outside 1..239, "
    "the render point then the end for lines 1..239) and a register read synchronizes it first (cpu/memory.cpp readBus -> synchronizePPU), so a $213F read after the start of the "
    "field's last line sees the counter after that line's end, the next field's flag; case ppu_field_sync, sweep test_irqb f11"),
  EM_RULE_VALUE(PPU_R_POWER_OAM_Y, 255, "ppu_power_oam_y",
    "bsnes v115 ppu-fast/object.cpp:141 readObject returns objects[n].y - 1 and objects[] power up zero (ppu-fast/ppu.cpp power), so a "
    "never-written object's Y reads $FF"),
  EM_RULE_VALUE(PPU_R_CGRAM_15BIT, 1, "ppu_cgram_15bit",
    "bsnes v115 ppu-fast/io.cpp:439-447, 68-75: the CGRAM high byte is written (data & 0x7f) << 8, words are 15 bits"),
  EM_RULE_VALUE(PPU_R_VRAM_READ_GATE, 1, "ppu_vram_read_gate",
    "bsnes v115 ppu-fast/io.cpp:24-28 readVRAM: !displayDisable && vcounter < vdisp returns 0; the $2116 / $2117 prefetch (:366-376) "
    "and the $2139 / $213A reload (:117-133) call it"),
  EM_RULE_ROWS(PPU_R_COUNTER, &em_ppu_counter_bsnes, 1, sizeof(EmCounterRec), "ppu_counter",
    "bsnes counter-inline.hpp tickScanline (262 lines; 263 on the interlaced field whose flag is 0, vperiod += interlace && !field at V=128; NTSC non-interlace V=240 of field 1 is 1360), ppu/io.cpp:654 (vdisp from the register as last written) (moved unchanged from halt_shapes.c native columns)"),
};

static const DevEmRule em_apu_rules_bsnes[] = {
  EM_RULE_VALUE(APU_R_F1_DRAIN, 1, "apu_f1_drain",
    "bsnes v115 smp/io.cpp:113-122: bits 4/5 synchronizeCPU() then clear the ports: a CPU write landed by the $F1 write is erased"),
  EM_RULE_VALUE(APU_R_POWER_SP, 239, "apu_power_sp",
    "bsnes v115 processor/spc700/spc700.cpp:36 SPC700::power S = 0xef (smp/smp.cpp:40-51)"),
  EM_RULE_VALUE(APU_R_POWER_FLG, 224, "apu_power_flg",
    "bsnes v115 dsp/SPC_DSP.cpp:879 FLG = 0xE0 at reset/soft_reset (dsp/dsp.cpp:49-65)"),
  EM_RULE_VALUE(APU_R_POWER_PSW, 2, "apu_power_psw",
    "bsnes v115 processor/spc700/spc700.cpp:37 SPC700::power P = 0x02 (smp/smp.cpp:40-51)"),
  EM_RULE_VALUE(APU_R_TIMER2_QUIRK, 1, "apu_timer2_quirk",
    "bsnes v115 smp/io.cpp:108 `if(!timer2.enable.raise(data & 0x04))` resets timer 2's stage 2 / 3 on every $F1 write that is not its "
    "enable's 0 -> 1 edge (timers 0 and 1: :96-106 on the edge); inventory APU-12"),
  EM_RULE_VALUE(APU_R_DSP_LEAD, 1, "apu_dsp_lead",
    "bsnes v115 smp/memory.cpp:12-35 read/write call wait(address) -> step() -> synchronizeDSP() (timing.cpp:9-40; dsp.cpp:8-16 main "
    "runs spc_dsp.run(1) per SPC cycle) before readIO/writeIO: a $F3 access sees the S-DSP after the clocks of its own cycle; probe "
    "refs/bsnes-probes/U9 (ENVX / ENDX transition times equal); inventory APU-14"),
  EM_RULE_VALUE(APU_R_WAIT_SCALED, 1, "apu_wait_scaled",
    "bsnes v115 smp/memory.cpp:11-35 read() / write(): wait(address) -> step(cycleWaitStates[w] >> half) (smp/timing.cpp:10-23, {2,4,10,20} clocks by TEST bits 4-7: external RAM bits 4-5, I/O $F0-$FF, the IPL ROM and idle cycles bits 6-7) precedes the access, so a port write lands at the end of its wait, a $F4-$F7 read (wait(address, 1) twice) at the middle of it, a $F3 access after it; every earlier cycle of the opcode has taken its own wait; case spc_test_write; gate test_speed field 11; inventory APU-05"),
  EM_RULE_VALUE(APU_R_DSP_RAM_SYNC, 1, "apu_dsp_ram_sync",
    "bsnes v115 smp/memory.cpp:11-35 read() / write(): wait(address) -> step() -> synchronizeDSP() (smp/timing.cpp:30-35: while(dsp.clock < 0) dsp.main(), one S-DSP clock per SMP cycle, dsp/dsp.cpp:8-16) runs before every "
    "bus access, RAM included: the S-DSP's echo read (clock 22/23) and echo write (clock 29/30) of RAM land in cycle order with the SPC's reads and writes of the same bytes (case spc_echo_ram; sweep spc_dsp6 field 112, "
    "the echo buffer polled at $FFF0)"),
  EM_RULE_VALUE(APU_R_PORT_WRITE_AHEAD, 1, "apu_port_write_ahead",
    "bsnes v115 smp/smp.cpp:11-13 synchronizeCPU() (resumes the S-CPU only if the SMP's clock is not behind it) called by smp/io.cpp:34-46, :114-120, :138-153 (the $F4-$F7 reads and writes, after the cycle's wait): the SMP thread runs on through every "
    "access whose clock is behind the S-CPU's and stops before the first port access that is not, so the port writes before it are made and it and later ones are not; an opcode's second port write (MOVW $F6,YA) is not seen with its first; "
    "case spc_port_ahead; sweep spctest field 45"),
  EM_RULE_VALUE(APU_R_ECHO_INT16, 1, "apu_echo_int16",
    "bsnes v115 dsp/SPC_DSP.cpp:683-690 echo_output: each product is cast to int16 before the sum; inventory APU-14"),
};

static const DevEmRule em_sa1_rules_bsnes[] = {
  EM_RULE_VALUE(SA1_R_IRAM_PROTECT, 0, "sa1_iram_protect",
    "bsnes v115 sa1/iram.cpp:15-37 IRAM::write / writeCPU / writeSA1 store the byte at once; sa1/io.cpp:227 (siwp) and :335 (ciwp) "
    "only store the registers, nothing reads them: every write lands"),
  EM_RULE_VALUE(SA1_R_BWRAM_PROTECT, 0, "sa1_bwram_protect",
    "bsnes v115 sa1/bwram.cpp:1-90 (write / writeCPU / writeSA1 / writeLinear / writeBitmap store the byte at once), sa1/dma.cpp (the DMA writes bwram directly): sa1/io.cpp:215,221,329 "
    "(swen, bwp, cwen) only store the registers, nothing reads them: every write lands; case sa1_bwram_protect, sweep SA1RamProtectionTest f2"),
  EM_RULE_VALUE(SA1_R_RESET_REGS, 0, "sa1_reset_regs",
    "bsnes v115 sa1/io.cpp:109-113 writeIOCPU $2200: a write that releases the reset sets r.pc.d = mmio.crv and nothing else of the CPU's registers (sa1.cpp power(): WDC65816::power() "
    "(wdc65816.cpp:17-35: S = $01FF, P = $34, e = 1, the rest 0) once); case sa1_reset_regs, sweep SA1RamProtectionTest f3"),
  EM_RULE_VALUE(SA1_R_BWRAM_BANKS, 0, "sa1_bwram_banks",
    "bsnes v115 sa1/memory.cpp:30-31 (read) and :80-81 (write) decode the BW-RAM linear window as (address & 0xf00000) == 0x400000, banks $40-$4F; $50-$5F falls to the end of read() "
    "(step(); return data: the bus value r.mdr) and write() (step(); nothing stored), costing one cycle; sa1/bwram.cpp:2-7 conflict() the same masks; case sa1_bwram_banks, sweep SA1RamProtectionTest f40"),
  EM_RULE_VALUE(SA1_R_HCR_AT_READ, 1, "sa1_hcr_at_read",
    "bsnes v115 sa1/io.cpp:44-49 (HCR read latches status.hcounter), sa1/memory.cpp read(): the cycle's step() runs before readIOSA1; "
    "inventory SA1-12"),
  EM_RULE_VALUE(SA1_R_IRQ_POLL_AT_LAST_CYCLE, 1, "sa1_irq_poll_at_last_cycle",
    "bsnes v115 sa1/sa1.cpp:57-82 lastCycle() sets interruptPending from the registers as they are when the instruction's last cycle starts (the wdc65816 instructions call "
    "lastCycle() before the last read / write / idle); sa1.cpp:35-39 main() takes it before the next instruction"),
  EM_RULE_VALUE(SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, 1, "sa1_vector_override_bank0_only",
    "bsnes v115 sa1/rom.cpp:18-26 readCPU() overrides only the translated address $7fea-$7fef ('00:ffe0-ffef'); the bus mask 0x408000 (rom.cpp:16-17) translates banks $80-$bf to $2xxxxx, so a bank $80 read is ROM"),
  EM_RULE_VALUE(SA1_R_LINE_AT_POLL, 1, "sa1_line_at_poll",
    "bsnes v115 sfc/cpu/irq.cpp lastCycle() reads r.irq (set by the SA-1's $2209 write at its own clock, sa1/io.cpp:245-255, cleared by the $2202 write) in the poll before an instruction's last cycle, after the S-CPU's last synchronization of the SA-1 "
    "(cpu/timing.cpp step<N,1>, and CPU::scanline() at every scanline start: the poll sees the SA-1 up to the start of the scanline holding it); "
    "processor/wdc65816/memory.cpp idleIRQ() then turns that cycle into a bus read (interruptPending), and an SEI/CLI is tested with the I flag from before it changes: the line decides the instruction's own variant and sample "
    "(probe tests/core/em_cases/sa1_line_poll: INC A loop, entries after 8-clock reads, a CLI before the line)"),
  EM_RULE_VALUE(SA1_R_CATCHUP_EDGE, SA1_EDGE_CYCLE_BEFORE, "sa1_catchup_edge",
    "bsnes v115 sa1/sa1.cpp SA1::step (clock += ...; synchronizeCPU(): the S-CPU resumes when clock >= 0) and sa1/memory.cpp read() / write() (every cycle's step() runs before its access): at the S-CPU's "
    "synchronization t the SA-1 has made the accesses of the cycles that ended before t; the cycle in which its clock reaches t yields inside its step and makes its access after the S-CPU's "
    "(probe tests/core/em_cases/sa1_cut_write: a write ending at the S-CPU read's synchronization is seen, one ending 2 clocks later is not; the rest of the instruction resumes)"),
};

static const DevExecUnit em_dma_unit_bsnes = { EM_DEV_DMA, "bsnes", NULL, em_dma_rules_bsnes, sizeof em_dma_rules_bsnes / sizeof em_dma_rules_bsnes[0], NULL, 0, NULL };
static const DevExecUnit em_refresh_unit_bsnes = { EM_DEV_REFRESH, "bsnes", NULL, em_refresh_rules_bsnes, sizeof em_refresh_rules_bsnes / sizeof em_refresh_rules_bsnes[0], NULL, 0, NULL };
static const DevExecUnit em_ppu_unit_bsnes = { EM_DEV_PPU, "bsnes", NULL, em_ppu_rules_bsnes, sizeof em_ppu_rules_bsnes / sizeof em_ppu_rules_bsnes[0], NULL, 0, NULL };
static const DevExecUnit em_apu_unit_bsnes = { EM_DEV_APU, "bsnes", NULL, em_apu_rules_bsnes, sizeof em_apu_rules_bsnes / sizeof em_apu_rules_bsnes[0], NULL, 0, NULL };
static const DevEmRule em_sfx_rules_bsnes[] = {
  EM_RULE_VALUE(GSU_R_CATCHUP_EDGE, GSU_EDGE_STEP, "gsu_catchup_edge",
    "bsnes v115 sfc/coprocessor/superfx/timing.cpp:1-19 SuperFX::step (clock += clocks * cpu.frequency; synchronizeCPU() hands over to the S-CPU when clock >= 0, inside the step) and cpu/timing.cpp:19-33,cpu/cpu.cpp:21-25 "
    "(the S-CPU resumes the processor while its clock is below zero, at every S-CPU step): every step of an instruction yields, the code after the step runs when the S-CPU next resumes it; at the S-CPU's "
    "synchronization t the effects of the steps that ended before t are seen (probe tests/core/em_cases/gsu_step_cut: R1 and SFR read at 256 phases of a running loop)"),
  EM_RULE_VALUE(GSU_R_LINE_SYNC, 1, "gsu_line_sync",
    "bsnes v115 sfc/cpu/timing.cpp CPU::scanline() (called at hcounter 0) calls synchronizeCoprocessors(), and cpu/irq.cpp lastCycle() polls r.irq before the last cycle: the processor is also run at every scanline start, "
    "so a STOP whose step falls between the last bus synchronization and the poll is seen up to that scanline start (probe tests/core/em_cases/gsu_irq_poll: 256 trials of a start, a counting loop and the IRQ entry, 12 fields)"),
  EM_RULE_VALUE(GSU_R_LINE_AT_POLL, 1, "gsu_line_at_poll",
    "bsnes v115 sfc/cpu/irq.cpp lastCycle() reads r.irq (set by the processor's STOP, superfx/instructions.cpp) in the poll before an instruction's last cycle; processor/wdc65816/memory.cpp idleIRQ() then turns that cycle into a bus read "
    "(interruptPending), and an SEI/CLI is tested with the I flag from before it changes: the line decides the instruction's own variant and sample (probe tests/core/em_cases/gsu_irq_poll: INC A loop, entries after 8-clock reads, a CLI before the line)"),
};
static const DevEmRule em_cx4_rules_bsnes[] = {
  EM_RULE_VALUE(CX4_R_CATCHUP_EDGE, CX4_EDGE_STEP, "cx4_catchup_edge",
    "bsnes v115 sfc/coprocessor/hitachidsp/hitachidsp.cpp:22-26 HitachiDSP::step (clock += clocks * cpu.frequency; synchronizeCPU(), :11-13, hands over to the S-CPU when clock >= 0, inside the step) and "
    "cpu/timing.cpp:19-33,cpu/cpu.cpp:21-25 (the S-CPU resumes the processor while its clock is below zero, at every S-CPU step): every step() of processor/hg51b/hg51b.cpp yields (the fetch step of execute(), :51; a page word, :87; "
    "a DMA access, :102,105; a suspend, :67), the code after the step runs when the S-CPU next resumes it; at the S-CPU's synchronization t the effects of the steps that ended before t are seen "
    "(probe tests/core/em_cases/cx4_step_cut: a status read, a register read of the instruction after a fetch step, and a page load's busy flag at 256 phases)"),
  EM_RULE_VALUE(CX4_R_LINE_SYNC, 1, "cx4_line_sync",
    "bsnes v115 sfc/cpu/timing.cpp CPU::scanline() (called at hcounter 0) calls synchronizeCoprocessors(), and cpu/irq.cpp lastCycle() polls r.irq before the last cycle; HitachiDSP::halt() (hitachidsp.cpp:28-31) raises it with cpu.irq(r.i = 1) "
    "(the same line as superfx/core.cpp:2): the processor is also run at every scanline start, so a HLT whose step falls between the last bus synchronization and the poll is seen up to that scanline start "
    "(probe tests/core/em_cases/cx4_irq_poll: 256 trials of a start, a counting loop and the IRQ entry, 12 fields)"),
  EM_RULE_VALUE(CX4_R_LINE_AT_POLL, 1, "cx4_line_at_poll",
    "bsnes v115 sfc/cpu/irq.cpp lastCycle() reads r.irq (set by HitachiDSP::halt(), hitachidsp.cpp:28-31, while io.irq is clear) in the poll before an instruction's last cycle; processor/wdc65816/memory.cpp idleIRQ() then turns that cycle into a bus read "
    "(interruptPending), and an SEI/CLI is tested with the I flag from before it changes: the line decides the instruction's own variant and sample (probe tests/core/em_cases/cx4_irq_poll: INC A loop, entries after 8-clock reads, a CLI before the line)"),
  EM_RULE_VALUE(CX4_R_BUSY_ROM_OPEN, 1, "cx4_busy_rom_open",
    "bsnes v115 sfc/coprocessor/hitachidsp/memory.cpp:42-52 readROM(): the S-CPU's ROM read returns the ROM only if the processor is the reader or not busy() (io.cache.enable, io.dma.enable or a bus access pending, hg51b.cpp:116-118); "
    "while it holds the bus a read of 00:ffc0-ffff (Mapping 0: (address & 0xbfffc0) == 0x007fc0) returns the IO register readIO(0x7f40 | address & 0x3f) and any other read the open bus (probe tests/core/em_cases/cx4_busy_rom)"),
};
static const DevExecUnit em_cx4_unit_bsnes = { EM_DEV_CX4, "bsnes", NULL, em_cx4_rules_bsnes, sizeof em_cx4_rules_bsnes / sizeof em_cx4_rules_bsnes[0], NULL, 0, NULL };
static const DevEmRule em_dsp1_rules_bsnes[] = {
  EM_RULE_VALUE(DSP1_R_CATCHUP_EDGE, DSP1_EDGE_INSN, "dsp1_catchup_edge",
    "bsnes v115 sfc/coprocessor/necdsp/necdsp.cpp:20-24 NECDSP::main() (exec(); step(1); synchronizeCPU(): the instruction's effects are made, then the clock advances and the S-CPU resumes when clock >= 0) and "
    "cpu/cpu.cpp:21-25, cpu/timing.cpp:19-33 (the S-CPU resumes the processor while its clock is below zero): an instruction that starts before the S-CPU's synchronization t runs whole, one that starts at or after t is not run "
    "(probe tests/core/em_cases/dsp1_insn_cut: a command's last input word, then a status poll loop whose start is shifted trial by trial: the poll count at which RQM is seen)"),
  EM_RULE_VALUE(DSP1_R_ACCESS_SYNC, 1, "dsp1_access_sync",
    "bsnes v115 sfc/coprocessor/necdsp/necdsp.cpp:30-37 NECDSP::read and :39-46 NECDSP::write call cpu.synchronizeCoprocessors() before the status / data register is read or written (readDR / writeDR / readSR, "
    "processor/upd96050/memory.cpp:1-43): the access sees the processor brought to its own clock, and its effect (RQM, DRS, DR) is in place for the instructions the processor starts after it "
    "(probe tests/core/em_cases/dsp1_access_sync: a command's input words written at shifted phases, the answer read back)"),
};
static const DevExecUnit em_dsp1_unit_bsnes = { EM_DEV_DSP1, "bsnes", NULL, em_dsp1_rules_bsnes, sizeof em_dsp1_rules_bsnes / sizeof em_dsp1_rules_bsnes[0], NULL, 0, NULL };
static const DevEmRule em_sdd1_rules_bsnes[] = {
  EM_RULE_VALUE(SDD1_R_DECODE_AT, SDD1_DECODE_IN_READ, "sdd1_decode_at",
    "bsnes v115 sfc/coprocessor/sdd1/sdd1.cpp:105-119 mcuRead: the first matching read runs decompressor.init(addr) (:106-110) and every matching read returns decompressor.read() (:113, decompressor.cpp:284-286), so the byte is "
    "made inside the read that returns it; SDD1 is not a Thread and nothing in sdd1.cpp or decompressor.cpp steps or waits (cost table sdd1_cost.h: every operation 0): no latency after the transfer's start, no stall of the DMA or the S-CPU "
    "(probe tests/core/em_cases/sdd1_decode_read: a DMA of a decompressed stream from the ROM window into WRAM, then the stream read byte by byte by the S-CPU; the bus clocks of the transfer equal those of a plain ROM source)"),
  EM_RULE_VALUE(SDD1_R_MATCH, SDD1_MATCH_SNOOP, "sdd1_match",
    "bsnes v115 sfc/coprocessor/sdd1/sdd1.cpp:17 bus.map(dmaRead, dmaWrite, 00-3f,80-bf:4300-437f) and :66-76 dmaWrite (dma[channel].addr from $43x2-$43x4, .size from $43x5-$43x6, then cpu.writeDMA), :100-123 mcuRead: with "
    "r4800 & r4801 set, a read of c0-ff whose address equals dma[n].addr of an enabled channel n is the stream's (no test of who reads: a DMA or the S-CPU), :114-117 `--dma[n].size == 0` ends the stream and clears the channel's r4801 bit "
    "(a size of 0 counts 65536 reads), :106-110 dmaReady opens the stream at the first matching read (probe tests/core/em_cases/sdd1_match: channels 0 and 5, S-CPU reads and a DMA of the same stream, a size that ends the stream and a read after it)"),
  EM_RULE_VALUE(SDD1_R_MAP, SDD1_MAP_PAGES, "sdd1_map",
    "bsnes v115 sfc/coprocessor/sdd1/sdd1.cpp:78-86 mmcRead: c0-cf, d0-df, e0-ef, f0-ff read ROM at (r4804..r4807 & 0xf) << 20 | addr & 0xfffff; :92-97 mcuRead for 00-3f,80-bf:8000-ffff: bank bit 21 cleared when 20-3f and r4805 bit 7 "
    "(:93) or a0-bf and r4807 bit 7 (:94), then addr >> 1 & 0x1f8000 | addr & 0x7fff; :55-58 ioWrite stores data & 0x8f; :19-24 power(): r4804..r4807 = 0, 1, 2, 3; sfc/cartridge/load.cpp:694-709 loadSDD1 and target-bsnes/resource/system/boards.bml:903-909 "
    "(board SDD1): the mcu maps 00-3f,80-bf:8000-ffff and c0-ff:0000-ffff and nothing else, so banks 40-7d (and the low half of 00-3f,80-bf except the register window and the system area) read open bus "
    "(probe tests/core/em_cases/sdd1_map: the power-on pages, $4804-$4807 written with every bit pattern and the windows read, bank $40 and $7D)"),
  EM_RULE_VALUE(SDD1_R_IO_WINDOW, SDD1_IO_ROM_BEHIND, "sdd1_io_window",
    "bsnes v115 sfc/coprocessor/sdd1/sdd1.cpp:33-47 ioRead: addr = 0x4800 | addr & 0xf, $4800/$4801/$4804-$4807 return the registers, `00-3f,80-bf:4802-4803,4808-480f falls through to ROM`: return rom.read(addr) with addr = $48xx "
    "(sfc/memory/readable.hpp: self.data[address], the ROM file's own byte at that offset); the window is mapped by boards.bml:905 `00-3f,80-bf:4800-480f`; ioWrite :49-60 ignores the other offsets "
    "(probe tests/core/em_cases/sdd1_io_window: $4800-$480f read in bank $00 and bank $80, after the registers were written)"),
};
static const DevExecUnit em_sdd1_unit_bsnes = { EM_DEV_SDD1, "bsnes", NULL, em_sdd1_rules_bsnes, sizeof em_sdd1_rules_bsnes / sizeof em_sdd1_rules_bsnes[0], NULL, 0, NULL };
static const DevEmRule em_msu1_rules_bsnes[] = {
  EM_RULE_VALUE(MSU1_R_ID_STATUS, MSU1_ID_REV2, "msu1_id_status",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:112-137 readIO: addr & 7 = 0 returns Revision | audioError << 3 | audioPlay << 4 | audioRepeat << 5 | audioBusy << 6 | dataBusy << 7 with Revision = 0x02 (msu1.hpp:24), 2-7 return 'S', '-', 'M', 'S', 'U', '1'; "
    "sfc/cartridge/load.cpp:726-730 loadMSU1: bus.map(readIO, writeIO, \"00-3f,80-bf:2000-2007\") on any board whose msu1/data.rom (the .msu file beside the ROM, target-libretro/program.cpp:349-352) exists (load.cpp:72) "
    "(probe tests/core/em_cases/msu1_regs: $2000-$2007 read in banks $00 and $80, before and after writes)"),
  EM_RULE_VALUE(MSU1_R_BUSY, MSU1_BUSY_NEVER, "msu1_busy",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:78-79 power() clears audioBusy and dataBusy and nothing in msu1.cpp ever sets them (grep: only :78-79, :122-123, :126, :169 read or clear them): the seek (:149-152), the data read (:125-130) and the track load "
    "(:154-163, audioOpen :93-110) are complete in the access, so the flags read 0 and a read right after a seek or a track select returns the new data / state (cost table msu1_cost.h: MSU1_K_REG 0) "
    "(probe tests/core/em_cases/msu1_regs: status after every write; msu1_data: a read right after a seek)"),
  EM_RULE_VALUE(MSU1_R_DATA_PORT, MSU1_DATA_CLAMP, "msu1_data_port",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:146-152 writeIO: $2000-$2002 replace one byte of io.dataSeekOffset, $2003 replaces the top byte, then io.dataReadOffset = io.dataSeekOffset and dataFile->seek(); nall/file-buffer.hpp:135-155 seek(): "
    "a read-only file's seek past the end stops at the end; :125-130 readIO $2001: dataBusy / no file / dataFile->end() return 0 without advancing (end(): file-buffer.hpp:177-180 offset >= size), else io.dataReadOffset++ and dataFile->read() "
    "(file-buffer.hpp:59-65: 0 past the end) (probe tests/core/em_cases/msu1_data: seeks to the start, inside, the last bytes, the end, past the end, a partial address without the commit)"),
  EM_RULE_VALUE(MSU1_R_TRACK_OPEN, MSU1_TRACK_STRICT, "msu1_track_open",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:93-110 audioOpen: the file \"msu1/track-<io.audioTrack>.pcm\" (target-libretro/program.cpp:354-360: \"<rom>-<n>.pcm\"); size >= 8 and audioFile->readm(4) == 0x4d535531 (\"MSU1\", :97-99) accept it, "
    "audioLoopOffset = 8 + readl(4) * 4 (:100, held in the 32-bit field) or 8 when it exceeds the size (:101), audioError = false, seek(audioPlayOffset) (:102-103); any other file, a short one or none: audioFile.reset() and audioError = true (:107-109); "
    ":59-82 power() opens track 0 with audioPlayOffset 0 (so a missing track-0.pcm sets the error flag at power-on) "
    "(probe tests/core/em_cases/msu1_track: power-on status, a valid track, a wrong header, a short file, a missing file, a loop offset past the end, a track with no frames)"),
  EM_RULE_VALUE(MSU1_R_SELECT, MSU1_SELECT_STOPS, "msu1_select",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:153-164 writeIO $2004 / $2005: $2005 sets the track's high byte, then audioPlay = false, audioRepeat = false (:155-156), audioPlayOffset = 8 (:157), the resume point if the track matches (:158-162), and audioOpen() (:163); "
    "$2004 alone only latches the low byte (:153) (probe tests/core/em_cases/msu1_track: select while playing with repeat; $2004 written without $2005)"),
  EM_RULE_VALUE(MSU1_R_CONTROL, MSU1_CONTROL_NOT_ON_ERROR, "msu1_control",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:168-178 writeIO $2007: ignored with audioBusy (:169) or audioError (:170); audioPlay = bit 0, audioRepeat = bit 1 (:171-172, stored whether or not a track plays), "
    "bit 2 with bit 0 clear saves audioResumeTrack / audioResumeOffset (:173-177) (probe tests/core/em_cases/msu1_track: writes with the error flag set, repeat without play, play with repeat)"),
  EM_RULE_VALUE(MSU1_R_RESUME, MSU1_RESUME_AT_SELECT, "msu1_resume",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:173-177 writeIO $2007 saves audioResumeTrack = audioTrack and audioResumeOffset = audioPlayOffset, :158-162 $2005 with audioTrack == audioResumeTrack starts at audioResumeOffset and erases the point "
    "(audioResumeTrack = ~0, offset 0); :59-82 power() has none (probe tests/core/em_cases/msu1_resume: stop with the resume bit mid-track, play another track, select the first again: the time it plays is shorter by the frames already played)"),
  EM_RULE_VALUE(MSU1_R_SAMPLE_CLOCK, MSU1_CLOCK_THREAD, "msu1_sample_clock",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:14-19 Enter, :21-48 main(): one stream sample per tick, step(1) (:46) adds cpu.frequency to the thread's clock (:50-52), sfc/cpu/timing.cpp:47-50 subtracts 44100 per S-CPU master clock after the S-CPU's step; "
    "the thread runs while its clock is negative (sfc/cpu/cpu.cpp:21-25 synchronizeCoprocessors, called after every S-CPU step, cpu/timing.cpp's step() with Synchronize, and at the start of readIO / writeIO :113, :143; synchronizeCPU :9-11 hands back "
    "when clock >= 0); power() :60 create(Enter, 44100) with clock = 0 (sfc/sfc.hpp:78-86), the S-CPU's frequency 21477272 (cpu.cpp:70) (probe tests/core/em_cases/msu1_play: the playing flag polled while a track plays, from several start alignments)"),
  EM_RULE_VALUE(MSU1_R_END, MSU1_END_NEXT_TICK, "msu1_end",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:25-43 main(): with audioPlay, a tick finding audioFile->end() acts on it (:27-33): without repeat audioPlay = false and audioPlayOffset = 8 with the file seeked to 8, with repeat the file seeks to audioLoopOffset; "
    "the tick that reads the last frame (:34-39) does not act on the end, the next one does; no audioFile: audioPlay = false (:40-42) (probe tests/core/em_cases/msu1_play: the playing flag's clear time for a track of n frames, a repeating loop, a replay after the stop)"),
  EM_RULE_VALUE(MSU1_R_VOLUME, MSU1_VOLUME_ZERO_AT_POWER, "msu1_volume",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:36-37 main(): left = (double)(int16)readl(2) / 32768.0 * (double)audioVolume / 255.0 (right likewise), passed to stream->sample(float(left), float(right)) (:45; :38 zeroes the pair when the S-DSP is muted: "
    "the consumer's), :70 power() audioVolume = 0, :165-167 $2006 sets it (probe tests/core/em_cases/msu1_volume: tracks played at volumes 0, 1, 127, 128, 255, with the extreme sample values; the stream's frames compared as a hash, golden.msu, from the probe build's "
    "\"m\" records of its MLOG)"),
  EM_RULE_VALUE(MSU1_R_LOOP_OFFSET, MSU1_LOOP_FIELD32, "msu1_loop_offset",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:100-101 audioOpen: io.audioLoopOffset = 8 + audioFile->readl(4) * 4 (nall/vfs/vfs.hpp:31-35 readl returns a uintmax: the sum is made in 64 bits and kept in the uint32 io.audioLoopOffset, msu1.hpp:37: "
    "a loop field of 0x40000000 gives 8, 0x3fffffff gives 4, 0x3ffffffe gives 0), then only a value > the file's size (:101, not equal) is replaced by 8; :27-33 main(): at the end of the data with repeat the file seeks to io.audioLoopOffset "
    "(nall/file-buffer.hpp:135-155 seek), which at the size is the end again, so every tick takes the end branch and audioPlay stays set (probe tests/core/em_cases/msu1_loop: tracks with loop fields 6 (= the size), 5, 7, 0x40000000, 0x3fffffff, 0x3ffffffe, 0xffffffff, 0, 1, played with repeat, the stream's frames compared)"),
  EM_RULE_VALUE(MSU1_R_PARTIAL_FRAME, MSU1_PARTIAL_ZERO, "msu1_partial_frame",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:34-39 main(): a tick that does not find audioFile->end() (nall/vfs/vfs.hpp:22-24: offset >= size) reads two readl(2) samples (four bytes) whatever is left; nall/file-buffer.hpp:59-65 read() returns 0 at or past the end "
    "and does not advance, so the missing bytes are 0 and the frame is played; audioPlayOffset += 4 (:35); the next tick finds the end (:27-33) (probe tests/core/em_cases/msu1_loop: tracks of 3 frames and 2, 3 and 1 bytes after them, played to the end and with repeat)"),
  EM_RULE_VALUE(MSU1_R_PLAY_CONTROL, MSU1_PLAYCTL_LIVE, "msu1_play_control",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:168-178 writeIO $2007: only io.audioPlay, io.audioRepeat and the resume point are written (:171-177): bit 0 clear stops the thread's reading (:25) with the file position and io.audioPlayOffset untouched, bit 0 set again goes on "
    "from them; a play write with the track playing changes nothing else; bit 1 is read at the end of the data (:27-33) so it is live; bits 3-7 are never read; :153-164 $2005 clears audioPlay and audioRepeat (:155-156), sets audioPlayOffset = 8 (:157) and calls audioOpen() "
    "(:163), which reopens the file (:93-110: a missing or invalid track sets audioError and drops audioFile, :107-109; main() then ends playing at :40-42); $2004 (:153) writes io.audioTrack's low byte only; :166-167 $2006 sets io.audioVolume, read at each frame (:36-37) "
    "(probe tests/core/em_cases/msu1_ctl: stop and go on, repeated play, repeat on and off while playing, the same / a missing track selected while playing, $2004 alone while playing, the volume changed while playing, control writes with bits 3-7 set)"),
  EM_RULE_VALUE(MSU1_R_RESUME_SLOT, MSU1_SLOT_SINGLE, "msu1_resume_slot",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:173-177 writeIO $2007: with audioPlay clear and bit 2 set audioResumeTrack / audioResumeOffset are written (one pair, msu1.hpp:42-43: a second save replaces the first whatever its track); with audioPlay set nothing is saved; "
    ":158-162 $2005 with audioTrack == audioResumeTrack uses and erases it, any other track leaves it; :72 ~0 at power (probe tests/core/em_cases/msu1_ctl: play with bit 2, a point of track 1 replaced by track 2's, a point saved with repeat, a point saved at the end of a track)"),
  EM_RULE_VALUE(MSU1_R_TICK_PHASE, MSU1_PHASE_FREE_RUN, "msu1_tick_phase",
    "bsnes v115 sfc/coprocessor/msu1/msu1.cpp:60 create(Enter, 44100): sfc/sfc.hpp:78-86 clock = 0 at power(), the S-CPU's clock too (sfc/cpu/cpu.cpp:70); :21-48 main() runs every tick whatever io.audioPlay is (:25 only decides what the sample is) and :46 step(1) adds cpu.frequency; "
    "sfc/cpu/timing.cpp:47-49 subtracts 44100 per S-CPU master clock after each S-CPU step and :22-24 skips the MSU-1 in the first loop; the thread resumes while its clock is negative (sfc/cpu/cpu.cpp:21-25: cpu.synchronizeCoprocessors, timing.cpp:81, :101, "
    "and at the start of readIO / writeIO :113, :143): a tick is a whole one run when the S-CPU's clock has passed its start, the play write (:171) sets a flag and moves no clock (probe tests/core/em_cases/msu1_phase: the flag read k NOPs after a play of a one-frame and a two-frame track, k = 0 to 63)"),
  EM_RULE_VALUE(MSU1_R_DATA_EMPTY, MSU1_EMPTY_PRESENT, "msu1_data_empty",
    "bsnes v115 sfc/cartridge/load.cpp:72 loadMSU1() when platform->open(\"msu1/data.rom\") returns a file (target-libretro/program.cpp:349-352 -> nall/vfs/fs/file.hpp:43-46 _open: nall/file-buffer.hpp:182 open opens any existing file, of 0 bytes too); msu1.cpp:85-91 dataOpen keeps it, "
    ":125-130 a read finds dataFile->end() (offset 0 >= size 0) and returns 0 without advancing, a seek stays at 0 (file-buffer.hpp:135-155) (probe tests/core/em_cases/msu1_empty: the registers and the data port at several seeks, a DMA from the port, a track played)"),
  EM_RULE_VALUE(MSU1_R_WINDOW, MSU1_WINDOW_EXACT, "msu1_window",
    "bsnes v115 sfc/cartridge/load.cpp:729 bus.map(readIO, writeIO, \"00-3f,80-bf:2000-2007\"): banks $00-$3f and $80-$bf, addresses $2000-$2007 only (msu1.cpp:115, 145 take addr & 7 of an address already inside the window); a write elsewhere never reaches writeIO, "
    "a read elsewhere is the bus's (probe tests/core/em_cases/msu1_window: $2000-$2007 read in banks $3f, $bf, $40, $7f, $c0, $ff, $2008-$200f and $20ff and $1fff of bank 0, the seek registers written through banks $3f / $bf (they take) and $40 / $c0 / $7f / $7e (they do not), a write to $2008 / $200f)"),
  EM_RULE_VALUE(MSU1_R_RESET, MSU1_RESET_POWER, "msu1_reset",
    "bsnes v115 sfc/interface/interface.cpp:222-224 reset() = system.power(true) (target-libretro/libretro.cpp:557-560 retro_reset), sfc/system/system.cpp:176 power(reset) calls msu1.power() at :205 whatever the flag (the argument is not passed on), msu1.cpp:59-83 power(): "
    "create() (a new thread, clock = 0, sfc.hpp:78-86), every io register set (volume 0, track 0, play offset 0, loop offset 0, resume track ~0, flags clear), dataOpen() and audioOpen() (the error flag from track 0's file); the S-CPU restarts its clock too "
    "(cpu.cpp:70) (probe tests/core/em_cases/msu1_reset: a reset after field 3 of a program that played, stopped with the resume bit, and played again with repeat; the second boot reads the status, the data port, plays tracks and a phase sweep; the reference's call of "
    "a run ends at the V-blank, so the field it resets in and the first after it are not compared; the stream is counted from the reset)"),
  EM_RULE_VALUE(MSU1_R_STATE, MSU1_STATE_REGS, "msu1_state",
    "bsnes v115 sfc/coprocessor/msu1/serialization.cpp:54-77 serialize(): Thread::serialize (frequency, clock: sfc.hpp:92-95), every io member (:57-73), and on load dataOpen() and audioOpen() (:75-76: the files are reopened, the data file at io.dataReadOffset, the track at io.audioPlayOffset, "
    "the error flag and loop offset recomputed); sfc/system/serialization.cpp:74 serializes it when the cartridge has the MSU-1 (probe tests/core/em_cases/msu1_state: a state saved after field 2 with the chip stopped, repeating, with a resume point and the data port advanced; "
    "a stage that changes every register; the state restored after field 7: the fields after it repeat the fields after field 2, the track resumed from the saved point; the first field after the restore is not compared (its bus-cycle digest c differs for any program))"),
};
static const DevExecUnit em_msu1_unit_bsnes = { EM_DEV_MSU1, "bsnes", NULL, em_msu1_rules_bsnes, sizeof em_msu1_rules_bsnes / sizeof em_msu1_rules_bsnes[0], NULL, 0, NULL };
static const DevExecUnit em_sfx_unit_bsnes = { EM_DEV_SFX, "bsnes", NULL, em_sfx_rules_bsnes, sizeof em_sfx_rules_bsnes / sizeof em_sfx_rules_bsnes[0], NULL, 0, NULL };
static const DevExecUnit em_sa1_unit_bsnes = { EM_DEV_SA1, "bsnes", NULL, em_sa1_rules_bsnes, sizeof em_sa1_rules_bsnes / sizeof em_sa1_rules_bsnes[0], NULL, 0, NULL };


/* FX3: this engine has no FX3 model of its own: it borrows the mesence one (the reference's FX3 table is the one table under every model; a run that uses it under this engine is an opt-in,
 * SNESRECOMP_FX3_ANY_MODEL, device_shape_support in fx3_shapes.c) */
static const DevExecUnit em_fx3_unit_bsnes = EM_STUB_UNIT(EM_DEV_FX3, "bsnes", EM_STUB_BORROWED, "mesence");

static const DevEmRule em_port_rules_bsnes[] = {
  EM_RULE_VALUE(PORT_R_PAD_DPAD_EXCLUSIVE, 1, "pad_dpad_exclusive",
    "bsnes v115 sfc/controller/gamepad/gamepad.cpp:11-30 Gamepad::data(): up & !down, down & !up, left & !right, right & !left (the D-pad physically prevents opposite directions); gate fzero field 1868; case pad_dpad"),
  EM_RULE_VALUE(PORT_R_EMPTY_DATA, 0, "empty_data",
    "bsnes v115 sfc/controller/controller.cpp:41 ControllerPort::connect(None) builds the base Controller, controller.hpp:20 its data() returns 0, latch() / iobit do nothing; cpu/io.cpp:17,23 read it into $4016 / $4017 bit 0 (DEV-01; case port_none)"),
  EM_RULE_VALUE(PORT_R_POST_DATA, 1, "post_data",
    "bsnes v115 sfc/controller/gamepad/gamepad.cpp:7 Gamepad::data(): `if(counter >= 16) return 1` (case port_post16)"),
  EM_RULE_VALUE(PORT_R_LIVE_B, 1, "live_b",
    "bsnes v115 sfc/controller/gamepad/gamepad.cpp:8 Gamepad::data(): latched == 1 returns inputPoll(B) now, no counter advance (case port_live_b)"),
  EM_RULE_VALUE(PORT_R_DATA2, 0, "data2",
    "bsnes v115 sfc/controller/gamepad/gamepad.cpp:6 Gamepad::data() returns bit 0 only (uint2: bit 1 is 0), cpu/io.cpp:23 ORs it into $4017; the automatic read (cpu/timing.cpp:231-237,262-263 shifts data bit 1 into joy3 / joy4) fills $421C / $421E with 0 (case port_data2)"),
};
static const DevExecUnit em_port_unit_bsnes = { EM_DEV_PORT, "bsnes", NULL, em_port_rules_bsnes, sizeof em_port_rules_bsnes / sizeof em_port_rules_bsnes[0], NULL, 0, NULL };

/* the engine object: selecting this engine selects every unit and cost table below */
static const EmEngine em_engine_bsnes = {
  "bsnes",
  { [EM_DEV_SCPU] = &em_scpu_unit_bsnes, [EM_DEV_DMA] = &em_dma_unit_bsnes, [EM_DEV_REFRESH] = &em_refresh_unit_bsnes, [EM_DEV_PPU] = &em_ppu_unit_bsnes,
    [EM_DEV_APU] = &em_apu_unit_bsnes, [EM_DEV_SA1] = &em_sa1_unit_bsnes, [EM_DEV_FX3] = &em_fx3_unit_bsnes, [EM_DEV_SFX] = &em_sfx_unit_bsnes, [EM_DEV_CX4] = &em_cx4_unit_bsnes, [EM_DEV_DSP1] = &em_dsp1_unit_bsnes, [EM_DEV_SDD1] = &em_sdd1_unit_bsnes, [EM_DEV_MSU1] = &em_msu1_unit_bsnes, [EM_DEV_PORT] = &em_port_unit_bsnes },
  { [EM_DEV_SCPU] = &em_scpu_cost_bsnes },
};
#endif

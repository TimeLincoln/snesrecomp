/* em_mesence.h: the mesence execution model, ONE object (em_engine_mesence) that implements every device header (em_model.h): its S-CPU cost table, then a full unit per device, a value and a citation
 * for every row, no base. The behavior of each device lives here, implemented against the device's header (dev_*.h). Header-only: the units are read by the model descriptors
 * (shape_models_builtin.c), the per-pair cache (em_frame.c) and the tests. */
#ifndef SNES_EM_MESENCE_H
#define SNES_EM_MESENCE_H
#include "em_model.h"
#include "em_cite.h"
#include "em_bsnes.h"   /* the cost tables keep the bsnes base (em_frame.h); the execution-model units do not inherit */
#include "cost_scpu.h"
#include "insn_rules_data.h"
#include "shape65.h"
#include "shapes/dma_shape.h"
#include "shapes/halt_shapes.h"

/* mesence: one row, the stopped step. stopped (STP): SnesCpu.cpp:63-73 ProcessHaltedState: each Exec while stopped is IncMasterClock4, no CPU cycle, so no ProcessCpuCycle and no ProcessPendingTransfers (SnesCpu.cpp:123-132): 4-clock steps, no HDMA or DMA; the refresh still runs in the 2-clock step that reaches it (SnesMemoryManager.cpp:206-242). Measured, facts/mesence-wai-render.md: 2,991 of 3,000 steps are 4 clocks, 9 are 44 (4 + refresh), zero transfers with HDMA enabled on the lines crossed. Timing (the length and the landings of a step), so the timing model's. */
static const DevCostRow em_scpu_cost_mesence_rows[] = {
  { SCPU_SEG_STOP, 0, 4, "MesenCE SnesCpu.cpp:63-73 ProcessHaltedState: each Exec while stopped is IncMasterClock4, no CPU cycle; facts/mesence-wai-render.md (2,991 of 3,000 steps are 4 clocks)" },
};
static const DevCostTable em_scpu_cost_mesence = { EM_DEV_SCPU, "mesence", &em_scpu_cost_bsnes, em_scpu_cost_mesence_rows, 1, 0, 0, NULL };
static const uint8_t em_scpu_ops_wai[] = { 0xcb }, em_scpu_ops_stp[] = { 0xdb }, em_scpu_ops_xba[] = { 0xeb }, em_scpu_ops_stp_xba[] = { 0xdb, 0xeb };
static const EmJoyRec em_scpu_joy_mesence = { 130, 256, 0, 128, 4224, 0, 17, 0, 0,
  { 0, 384, 640, 896, 1152, 1408, 1664, 1920, 2176, 2432, 2688, 2944, 3200, 3456, 3712, 3968, 4224 } };
static const EmResetRec em_scpu_reset_mesence = { 93, 2, 0, 0, 0, 0x01ff, 0x34, 0 };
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
  /* the beam points, register rules and reset entry (moved from ShapeScpuPoints / ShapeModel, em-neutral2) */
  EM_RULE_VALUE(SCPU_R_NMI_SEEN, 6, "nmi_seen",
    "MesenCE InternalRegisters.h:147-149 SetNmiFlag(1) at hClock 6, SnesCpu.Shared.h:317-337: NeedNmi at the first cycle start after "
    "it (the cut rule samples at the start of the last cycle)"),
  EM_RULE_VALUE(SCPU_R_READ_SAMPLE, EM_P2(2, 0), "read_sample",
    "moved unchanged from SCPU_E_ACCESS_SAMPLE (constant 2). MesenCE SnesMemoryManager.cpp:267-288 Read runs speed - 4 clocks before "
    "the handler (the same rule as bsnes: read_sample_end 4): a value change held for the mesence branch"),
  EM_RULE_VALUE(SCPU_R_RDNMI, EM_P4(2, 2, 0, 0), "rdnmi",
    "moved unchanged from SCPU_E_RDNMI_SET / SCPU_E_RDNMI_CLEAR_FIELD: MesenCE InternalRegisters.h:166-172 _nmiFlag set at hClock 2 of "
    "the NMI line, cleared at hClock 2 of line 0. The keep window (InternalRegisters.cpp:231-243, row SCPU_E_M_RDNMI_KEEP 2..5) is not "
    "applied by the core today: keep_len 0 here, a change held for the mesence branch"),
  EM_RULE_VALUE(SCPU_R_POWER_REGS, EM_POWER_REGS(0, 0, 0, 0, 0), "power_regs",
    "mesence: the board's current rule held (power-on zeros, $4213 open bus, $43x0-$43xF plain storage): a change held for the mesence "
    "branch"),
  EM_RULE_VALUE(SCPU_R_OPEN_BUS, 0, "io_reads_keep_mdr",
    "mesence: the board's current rule held (every read sets the open bus); inventory row MS6 says MesenCE keeps it for $4000-$43FF "
    "too: a change held for the mesence branch"),
  EM_RULE_VALUE(SCPU_R_TIMEUP_KEEP, 0, "timeup_keep_len",
    "mesence: no keep window applied by the core (its row SCPU_E_M_TIMEUP_KEEP, MesenCE InternalRegisters.cpp:253-260, is not read): a "
    "change held for the mesence branch"),
  EM_RULE_VALUE(SCPU_R_WRIO_LATCH, 0, "wrio_latch",
    "mesence: no latch on $4201 (the board's current rule held): a change held for the mesence branch"),
  EM_RULE_VALUE(SCPU_R_IRQ_LOCK, 0, "irq_lock",
    "mesence: no lock (the board's current rule held)"),
  EM_RULE_VALUE(SCPU_R_IRQ_SHORT_END, EM_SHORT_END(-1, 241), "irq_short_end",
    "moved unchanged from SCPU_E_IRQ_SHORT_END: MesenCE InternalRegisters.h:151-170, SnesPpu.cpp:409: HTIME 339 does not exist on the "
    "1360-clock line (no match)"),
  EM_RULE_VALUE(SCPU_R_HALTS_IN_CYCLE, (int64_t)0x2ull, "halts_in_cycle",
    "MesenCE SnesMemoryManager.cpp:206-242: the refresh fires in the 2-clock Exec of the access in progress (part of that access), "
    "after the interrupt sample at its cycle start (SnesCpu.Shared.h:317-345)"),
  EM_RULE_VALUE(SCPU_R_HALTS_AFTER_SAMPLE, (int64_t)0x0ull, "halts_after_sample",
    "mesence: held (value not set; MesenCE locks the start a DMA landed at: SHP_LOCK_*, inventory SCPU-31)"),
  EM_RULE_VALUE(SCPU_R_SRAM_POWER, 0, "sram_power",
    "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory MEM-01)"),
  EM_RULE_VALUE(SCPU_R_RESET_KEEPS_MEMORIES, 0, "reset_keeps_memories",
    "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-35)"),
  EM_RULE_VALUE(SCPU_R_TIMEUP_SAMPLED, 1, "timeup_withdraws_sampled",
    "mesence: the flag read withdraws the pending interrupt (the board's current rule held)"),
  EM_RULE_VALUE(SCPU_R_HALT_AGE_FROM_DUE, 0, "halt_age_from_due",
    "mesence: the age counts from the end of the published prefix (the board's current rule, held)"),
  EM_RULE_VALUE(SCPU_R_CHIP_IRQ_AT_SYNC, 0, "chip_irq_at_sync",
    "mesence: the coprocessor's line is taken at the S-CPU's step boundary as the leaf does (held)"),
  EM_RULE_VALUE(SCPU_R_CART_RAM_HEADER, 0, "cart_ram_header",
    "mesence: the cartridge RAM is the loader's size (the header's $FFD8 byte as the loader decodes it; held)"),
  EM_RULE_VALUE(SCPU_R_IRQ_POWER_TIME, 0, "irq_power_time",
    "mesence: the compare registers are 0 at power-on (the board's own; held)"),
  EM_SCPU_NONE(SCPU_R_IRQ_AFTER_NMI, "irq_after_nmi: none",
    "mesence: no such rule; the entry decides an IRQ with the I flag at the entry (the NMI entry sets I, so the IRQ waits for the handler's RTI; the previous behavior, held)"),
  EM_RULE_VALUE(SCPU_R_LOROM_LOW_HALF, 1, "lorom_low_half",
    "mesence: the ROM above 2 MiB is read in the lower halves of banks $40-$7D / $C0-$FF as a mirror of the upper half (the leaf's mapping, held)"),
  EM_RULE_ROWS(SCPU_R_JOY, &em_scpu_joy_mesence, 1, sizeof(EmJoyRec), "joy",
    "MesenCE InternalRegisters.cpp:53-150 (moved unchanged from the S-CPU event/unit tables): busy (step 1 to step 34) 33 x 128 = 4224 "
    "clocks from the first multiple of 256 at or after the vblank line start + 130, only when enabled; :82-108 strobe down at step 2 "
    "(start + 128), BaseControlDevice.cpp:67-75 pads taken on the falling edge; :100-125 registers cleared at busy start and shifted "
    "at steps 4,6..34 (offsets 384 + 256 i)"),
  EM_RULE_ROWS(SCPU_R_RESET_ENTRY, &em_scpu_reset_mesence, 1, sizeof(EmResetRec), "reset_entry",
    "MesenCE SnesConsole.cpp:144-148, SnesMemoryManager.cpp:187-192 IncMasterClockStartup (186/2 Exec steps of 2 clocks), "
    "SnesCpu.Shared.h:1-14 PowerOn (vector by peek, S 01FF, P 34)"),
};
static const DevExecUnit em_scpu_unit_mesence = { EM_DEV_SCPU, "mesence", NULL, em_scpu_rules_mesence, sizeof em_scpu_rules_mesence / sizeof em_scpu_rules_mesence[0], NULL, 0, NULL };
/* ---- mesence ---- */
/* The mesence placement rules (moved from the DMA shape table, scpu_dma_shapes.c). Each line cites SnesDmaController.cpp unless stated.
 * NATIVE differences from bsnes (all TIMING): (1) HDMA seen at ProcessPendingTransfers calls only (after the set-up, after each channel's 8, after each byte: :380-417), and each request first
 * costs one call (_dmaStartDelay, :364-371): it takes the bus at the SECOND call at or after the request: slots part, step 8, min_age 8; not in the set-up part (its only call is the set-up end,
 * which consumes the delay), not in the tail. bsnes: age 16 in the byte loop, the set-up end at age 1. (2) A refresh fires from Exec's 2-clock step (SnesMemoryManager.cpp:206-222) wherever the
 * clock is, align and tail included: ANY in all parts (bsnes: step ends). (3) An HDMA inside a DMA: no alignment, `8 + work` counted in the host counter, no tail (:258-263 needSync false) = the
 * bsnes nested charge without its align step. (4) An HDMA with a pending general DMA is NOT stand-alone: the $420B write sets DmaActive when it executes (:422-426), so an HDMA that runs after it has
 * needSync false (:258-263) = the nested charge, and the two requests arm one start delay and are served one per call, the HDMA first (:364-371, :380-417): same_edge.shared_delay (the DMA follows by a
 * whole cycle; dma_shape_shared_start). An HDMA that runs before the write is stand-alone (align and tail of its own). */
static const DmaNative em_dma_native_mesence[2] = {
  {
    .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_STEP, DMA_LAND_NONE }, { DMA_LAND_ANY, DMA_LAND_ANY, DMA_LAND_ANY } }, .min_age = { { 0, 8, 0 }, { 0, 0, 0 } }, .slot_step = 8, .channel_step = 8 },
    .same_edge = { 1, 1, 0, 1, 1 },
    /* the family rules: :139-145 InitHdmaChannels and :274 ProcessHdmaChannels clear DmaActive (init: enabled channels, line: active); RunDma :83-102:
     * TransferSize-- before ProcessPendingTransfers, the loop tests DmaActive after the byte (one byte after an overhead-edge cut, DAS = N - k);
     * :258-263 needSync is false while a channel is active (a nested HDMA has no tail of its own); :391-414 a DMA with no channel still runs
     * SyncStartDma + 8 + SyncEndDma (it halts); one request per call (the shared start delay above, no join); no acceptance flag to go stale. */
    .family = { .defined = 1, .cancel_init = 1, .cancel_line = 1, .keep_one_byte = 1, .das_residue = 0, .cut_hdma_tail = 0, .empty_halts = 1,
                .join = DMA_JOIN_NONE, .join_lead = 0, .carried_counter = 0, .stale_accept = 0 } },
  {
    .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE }, { DMA_LAND_ANY, DMA_LAND_ANY, DMA_LAND_ANY } } },
    .nested = { 1, 0, 0, 1, 0 }, .same_edge = { 1, 0, 1, 0 } },
};
static const EmHaltRec em_dma_halt_mesence[4] = { { 0, HALT_PUBLISH_AT_POINT, 0, 0, 0 }, { 0, HALT_PUBLISH_CYCLE_END, 0, 0, 1 }, { 0, HALT_PUBLISH_CYCLE_END, 1, 1, 0 }, { 0, HALT_PUBLISH_CYCLE_END, 0, 0, 0 } };
static const DevEmRule em_dma_rules_mesence[] = {
  EM_DMA_NATIVE(DMA_R_NATIVE_GENERAL, em_dma_native_mesence, 0, "dma.native_general",
    "MesenCE SnesDmaController.cpp:74-107,139-145,210-222,258-263,274,380-417, SnesMemoryManager.cpp:194-222",
    "mesence: the engine's own placement rules, moved unchanged from the DMA shape table (scpu_dma_shapes.c) into the execution model"),
  EM_DMA_NATIVE(DMA_R_NATIVE_HDMA, em_dma_native_mesence, 1, "dma.native_hdma",
    "MesenCE SnesDmaController.cpp:249-350 (needSync false when a channel is active: no align, no tail), :380-417",
    "mesence: the engine's own placement rules, moved unchanged from the DMA shape table (scpu_dma_shapes.c) into the execution model"),
  EM_RULE_VALUE(DMA_R_SETS_MAR, 0, "dma.sets_mar",
    "mesence: no DMA address reaches the coprocessor's conflict model (its own conflict model; held)"),
  EM_RULE_VALUE(DMA_R_PREEMPTS_WAIT_CYCLE, 0, "dma.preempts_wait_cycle",
    "mesence: a halt landing in a wait cycle rounds its tail to the instruction fetch at the PC (held; inventory SCPU-15)"),

  EM_RULE_ROWS(DMA_R_HALT_TRIGGERS, em_dma_halt_mesence, 4, sizeof(EmHaltRec), "dma.halt_triggers",
    "MesenCE SnesMemoryManager.cpp:251-253 and :233-242: the refresh fires from the 2-clock step reaching its point and stalls THERE, inside the access in progress (seen at no lead, published at the point itself); the HDMA line event at 1104 on lines before vblank only when a channel is active (SnesDmaController.cpp:364-371), seen at cycle starts (lead 0); the HDMA init event at line 0 only when a channel is enabled (InitHdmaChannels :109-178) (moved unchanged from halt_shapes.c native columns)"),
};

static const DevEmRule em_refresh_rules_mesence[] = {
  EM_RULE_VALUE(REFRESH_R_BEFORE_DMA, 0, "refresh_before_dma",
    "mesence: events in due order; held (the board already lands the refresh first here: tests/core/dma_refresh_order_test.c)"),
  EM_RULE_VALUE(REFRESH_R_BEFORE_WRITE, 0, "refresh_before_write",
    "mesence: held (the walk does not use the end row for MesenCE)"),
};

static const EmCounterRec em_ppu_counter_mesence = { 225, 240, 262, 0, 1, 1, 1 };
static const DevEmRule em_ppu_rules_mesence[] = {
  EM_RULE_VALUE(PPU_R_INIDISP_OAM_RESET, 0, "inidisp_oam_reset",
    "mesence: no reset on the write (the core's current rule held)"),
  EM_RULE_VALUE(PPU_R_INTERLACE_LINE, 0, "interlace_line",
    "mesence: at the field's start (the core's current rule held)"),
  EM_RULE_VALUE(PPU_R_ACCESS_RULE, 2, "ppu_access_rule",
    "mesence: MesenCE SnesPpu.cpp:1781-1795 GetOamAddress + :1842-1858 ($2138), :1728-1735 CanAccessCgram + :1884-1902 ($213B): a read "
    "during display takes the address the PPU is reading; the leaf models the sprite fetch address and, with no layer enabled, color 0"),
  EM_RULE_VALUE(PPU_R_POWER_INIDISP, 0, "ppu_power_inidisp",
    "mesence: the leaf's power-on value (the core's current one held)"),
  EM_RULE_VALUE(PPU_R_HDMA_VRAM_BLOCK, 1, "ppu_hdma_vram_block",
    "mesence: MesenCE SnesPpu.cpp:1737-1744 CanAccessVram, :2159-2166 VMDATAL: the write lands only in V-blank or forced blank, "
    "whoever makes it (HDMA included)"),
  EM_RULE_VALUE(PPU_R_FIELD_POWER, 1, "ppu_field_power",
    "mesence: the leaf's power-on field flag (the core's current one held; MesenCE's field starts 0 as bsnes' does: a value change "
    "held for the mesence branch)"),
  EM_RULE_VALUE(PPU_R_OBJ_OVER_VBLANK, 0, "ppu_obj_over_vblank",
    "mesence: the flags are readable as each line sets them (the leaf's own); held, not measured for this engine"),
  EM_RULE_VALUE(PPU_R_OBJ_OVER_LAYER, 0, "ppu_obj_over_layer",
    "mesence: every displayed line sets the flags (the leaf's own); held, not measured for this engine"),
  EM_RULE_VALUE(PPU_R_FIELD_AT_SYNC, 0, "ppu_field_at_sync",
    "mesence: the field flag flips at the field's first line (the leaf's own); held, not measured for this engine"),
  EM_RULE_VALUE(PPU_R_POWER_OAM_Y, 0, "ppu_power_oam_y",
    "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-34)"),
  EM_RULE_VALUE(PPU_R_CGRAM_15BIT, 0, "ppu_cgram_15bit",
    "mesence: the leaf's own (stored); held, MesenCE does not store bit 15 either (SnesPpu.cpp:2216-2241) but fpga is unknown, so not "
    "a shared change (inventory PPU-38)"),
  EM_RULE_VALUE(PPU_R_VRAM_READ_GATE, 1, "ppu_vram_read_gate",
    "mesence: MesenCE SnesPpu.cpp:1737-1744 CanAccessVram, :1795-1800 UpdateVramReadBuffer ($2116 / $2117 :2145-2157 and $2139 / $213A "
    ":1860-1882 call it): the buffer loads 0 unless V-blank or forced blank"),
  EM_RULE_ROWS(PPU_R_COUNTER, &em_ppu_counter_mesence, 1, sizeof(EmCounterRec), "ppu_counter",
    "MesenCE SnesPpu.cpp:558-574 (262 lines, 263 on the interlaced field whose odd-frame flag is 0, evaluated at line 0), :409 (line 240 of the odd frame is 1360 in non-interlace), :412-421, :587 (vdisp 225/240 from $2133.2 as latched at the end of line 0: vdisp_live 0, vdisp_latch_line0 1) (moved unchanged from halt_shapes.c native columns)"),
};

static const DevEmRule em_apu_rules_mesence[] = {
  EM_RULE_VALUE(APU_R_F1_DRAIN, 0, "apu_f1_drain",
    "mesence: the leaf's rule (writes drained at the opcode's start; held)"),
  EM_RULE_VALUE(APU_R_POWER_SP, 0, "apu_power_sp",
    "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory APU-15)"),
  EM_RULE_VALUE(APU_R_POWER_FLG, 0, "apu_power_flg",
    "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory APU-14)"),
  EM_RULE_VALUE(APU_R_POWER_PSW, 0, "apu_power_psw",
    "mesence: the leaf's own (zero); held, the value is not measured for this engine (inventory APU-15)"),
  EM_RULE_VALUE(APU_R_TIMER2_QUIRK, 0, "apu_timer2_quirk",
    "mesence: MesenCE SpcTimer.h:45-52, Spc.cpp:307-322: every timer resets on the enable's rising edge only (inventory APU-12)"),
  EM_RULE_VALUE(APU_R_PORT_WRITE_AHEAD, 0, "apu_port_write_ahead",
    "mesence: an opcode with a port access past the S-CPU's clock waits whole (the leaf's own, held)"),
  EM_RULE_VALUE(APU_R_DSP_RAM_SYNC, 0, "apu_dsp_ram_sync",
    "mesence: the S-DSP runs after the opcode that made the access (the leaf's own, held)"),
  EM_RULE_VALUE(APU_R_DSP_LEAD, 0, "apu_dsp_lead",
    "mesence: the leaf's own (the S-DSP runs through the cycles before the access's own); held, not taken from MesenCE for this row "
    "(inventory APU-14)"),
  EM_RULE_VALUE(APU_R_WAIT_SCALED, 0, "apu_wait_scaled",
    "mesence: an access lands at its nominal cycle number of the opcode whatever the wait states (the leaf's own, held)"),
  EM_RULE_VALUE(APU_R_ECHO_INT16, 0, "apu_echo_int16",
    "mesence: held (the leaf's own: no cast)"),
};

static const DevEmRule em_sa1_rules_mesence[] = {
  EM_RULE_VALUE(SA1_R_IRAM_PROTECT, 1, "sa1_iram_protect",
    "mesence: MesenCE Sa1.cpp:34-35,174,299,358 (SIWP / CIWP, cleared on a CCNT reset) and the I-RAM handlers: a write to a protected "
    "page is dropped (the leaf's rule, held)"),
  EM_RULE_VALUE(SA1_R_BWRAM_PROTECT, 1, "sa1_bwram_protect",
    "mesence: the leaf's BW-RAM write protection (BWPA / SWEN / CWEN gate the writes); held, not measured for this engine"),
  EM_RULE_VALUE(SA1_R_RESET_REGS, 1, "sa1_reset_regs",
    "mesence: a release of the reset restarts the CPU with reset values (the leaf's own: S = $0100, A, X, Y, D, DB = 0, P = $34); held, not measured for this engine"),
  EM_RULE_VALUE(SA1_R_BWRAM_BANKS, 1, "sa1_bwram_banks",
    "mesence: banks $40-$5F map the BW-RAM (the leaf's own: 32 banks); held, not measured for this engine"),
  EM_RULE_VALUE(SA1_R_HCR_AT_READ, 0, "sa1_hcr_at_read",
    "mesence: held (the counters of the instruction's start, the leaf's own)"),
  EM_RULE_VALUE(SA1_R_IRQ_POLL_AT_LAST_CYCLE, 0, "sa1_irq_poll_at_last_cycle",
    "mesence: held (the poll after the instruction, with the registers its writes left)"),
  EM_RULE_VALUE(SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, 0, "sa1_vector_override_bank0_only",
    "mesence: held (banks $00 and $80 both)"),
  EM_RULE_VALUE(SA1_R_LINE_AT_POLL, 0, "sa1_line_at_poll",
    "mesence: held (the S-CPU's decisions at an instruction's own poll see the SA-1's line as of the last compare; not measured for this engine)"),
  EM_RULE_VALUE(SA1_R_CATCHUP_EDGE, SA1_EDGE_INSN, "sa1_catchup_edge",
    "mesence: held (an instruction runs only when it ends by the catch-up time; no measurement of the SA-1's instruction edges)"),
};

static const DevExecUnit em_dma_unit_mesence = { EM_DEV_DMA, "mesence", NULL, em_dma_rules_mesence, sizeof em_dma_rules_mesence / sizeof em_dma_rules_mesence[0], NULL, 0, NULL };
static const DevExecUnit em_refresh_unit_mesence = { EM_DEV_REFRESH, "mesence", NULL, em_refresh_rules_mesence, sizeof em_refresh_rules_mesence / sizeof em_refresh_rules_mesence[0], NULL, 0, NULL };
static const DevExecUnit em_ppu_unit_mesence = { EM_DEV_PPU, "mesence", NULL, em_ppu_rules_mesence, sizeof em_ppu_rules_mesence / sizeof em_ppu_rules_mesence[0], NULL, 0, NULL };
static const DevExecUnit em_apu_unit_mesence = { EM_DEV_APU, "mesence", NULL, em_apu_rules_mesence, sizeof em_apu_rules_mesence / sizeof em_apu_rules_mesence[0], NULL, 0, NULL };
/* Super FX: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_sfx_unit_mesence = EM_STUB_UNIT(EM_DEV_SFX, "mesence", EM_STUB_BORROWED, "bsnes");
/* Cx4: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_cx4_unit_mesence = EM_STUB_UNIT(EM_DEV_CX4, "mesence", EM_STUB_BORROWED, "bsnes");
/* DSP-1: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_dsp1_unit_mesence = EM_STUB_UNIT(EM_DEV_DSP1, "mesence", EM_STUB_BORROWED, "bsnes");
/* S-DD1: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_sdd1_unit_mesence = EM_STUB_UNIT(EM_DEV_SDD1, "mesence", EM_STUB_BORROWED, "bsnes");
/* MSU-1: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_msu1_unit_mesence = EM_STUB_UNIT(EM_DEV_MSU1, "mesence", EM_STUB_BORROWED, "bsnes");
static const DevExecUnit em_sa1_unit_mesence = { EM_DEV_SA1, "mesence", NULL, em_sa1_rules_mesence, sizeof em_sa1_rules_mesence / sizeof em_sa1_rules_mesence[0], NULL, 0, NULL };

/* the FX3 (an enhanced Super FX): the emulation reference's model of the 15 behaviors that differ from the Super FX. FX3 exists only in this model (the official spec names it as the
 * emulation reference); the other two engines borrow it (dev_fx3.h). A rule's value is 1 (the behavior is the one the citation and the note describe); the note is the behavior's text. */
#define EM_FX3_MC "MesenCE 7756516 Core/SNES/Coprocessors/GSU/"
static const DevEmRule em_fx3_rules_mesence[] = {
  { FX3_R_1, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_STOP_R15_ZERO",
    EM_FX3_MC "Gsu.Instructions.cpp:7-11; spec 2.3", "STOP sets R15 to 0 so the S-CPU can poll it; the STOP's own R15 increment is skipped", NULL },
  { FX3_R_2, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_R15_READ_WHILE_RUNNING",
    EM_FX3_MC "Gsu.cpp:492-497; spec 2.2", "R15 ($301E/$301F) is readable while the FX runs; other registers read 0 except SFR and VCR", NULL },
  { FX3_R_3, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_VCR_52",
    EM_FX3_MC "Gsu.cpp:519; spec 2.5", "the version register reads $52 (the Super FX reads $04)", NULL },
  { FX3_R_4, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_MERGE_FIRMWARE_COMMANDS",
    EM_FX3_MC "Gsu.Instructions.cpp:205-218,779-790; spec 5", "MERGE ($70) runs the firmware command numbered by R0 instead of merging R7/R8; no clock is charged, flags are not set; any other number is a no-op", NULL },
  { FX3_R_5, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_MERGE_C2P_NOP",
    EM_FX3_MC "GsuTypes.h:104-117, Gsu.Instructions.cpp:781-789; spec 5", "commands 0, 1, 2 (chunky to planar, thirds A, B, C) do nothing under emulation", NULL },
  { FX3_R_6, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_MERGE_CLEAR_A",
    EM_FX3_MC "Gsu.Instructions.cpp:746-777,782", "command 3: clear third A: 9 columns (0-8) x 18 rows of 64-byte characters at GSU RAM $10000 + row*64 + col*1280 set to the fixed pattern", NULL },
  { FX3_R_7, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_MERGE_CLEAR_B",
    EM_FX3_MC "Gsu.Instructions.cpp:746-777,783", "command 4: clear third B (columns 9-17)", NULL },
  { FX3_R_8, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_MERGE_CLEAR_C",
    EM_FX3_MC "Gsu.Instructions.cpp:746-777,784", "command 5: clear third C (columns 18-26)", NULL },
  { FX3_R_9, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_ROM_RANGE_3MIB",
    EM_FX3_MC "Gsu.cpp:54-65,99,360; spec 1.3", "the FX sees ROM in banks $00-$6F (3 MiB); program banks up to $6F fetch from ROM, $70+ from RAM (Super FX: $5F)", NULL },
  { FX3_R_10, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_CPU_NO_RON_RAN_CONFLICT",
    EM_FX3_MC "Gsu.cpp:38-52,56-65; spec 1.1", "the S-CPU reads ROM and RAM at all times: no GsuRomHandler/GsuRamHandler, no pseudo-ROM values, no blocked RAM writes; the FX and the S-CPU access them simultaneously", NULL },
  { FX3_R_11, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_GSU_STILL_WAITS_RON_RAN",
    EM_FX3_MC "Gsu.cpp:425-441,598-617", "MesenCE still stalls the FX while SCMR RON (ROM) or RAN (RAM) is clear, until the S-CPU sets it; the spec is silent whether hardware does", NULL },
  { FX3_R_12, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_MEMORY_MAP",
    EM_FX3_MC "Gsu.cpp:56-65,95-100; spec 6, 7", "S-CPU: $00-$3F/$80-$BF upper halves ROM, $40-$6F and $C0-$FF 64 KiB ROM banks, $70-$71 FX RAM; FX: $00-$3F both halves, $40-$6F, $70-$71", NULL },
  { FX3_R_13, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_REGISTERS_AT_7000",
    EM_FX3_MC "Gsu.cpp:56-57,489-527; spec 2.1", "registers at $7000-$7FFF of banks $00-$3F and $80-$BF (Super FX: $3000-$3FFF); $7100-$72FF the code cache", NULL },
  { FX3_R_14, EM_RK_VALUE, 1, NULL, 0, 0, "FX3_CART_TYPE_17_18",
    EM_FX3_MC "Gsu.h:180-181, BaseCartridge.cpp:231-233,541; spec 2.6", "header type $17 = FX3, $18 = FX3 with battery", NULL },
  { FX3_R_19, EM_RK_VALUE, 1, NULL, 0, 0, "MESENCE_REGS_READ_WHILE_RUNNING_NON_FX3",
    EM_FX3_MC "Gsu.cpp:492", "for a non-FX3 GSU MesenCE does not restrict register reads while running (the condition ends in _isFx3 &&); our Super FX returns 0 as the manual says", NULL },
};
static const DevExecUnit em_fx3_unit_mesence = { EM_DEV_FX3, "mesence", NULL, em_fx3_rules_mesence, sizeof em_fx3_rules_mesence / sizeof em_fx3_rules_mesence[0], NULL, 0, NULL };


static const DevEmRule em_port_rules_mesence[] = {
  EM_RULE_VALUE(PORT_R_PAD_DPAD_EXCLUSIVE, 0, "pad_dpad_exclusive",
    "mesence: the pad word is read as pressed (opposite directions both; held). MesenCE 7756516 Input/SnesController.cpp:44-55 filters them unless AllowInvalidInput; the harness setting is not confirmed"),
  EM_RULE_VALUE(PORT_R_EMPTY_DATA, 0, "empty_data",
    "MesenCE 7756516 SNES/SnesControlManager.cpp:40-41 ControllerType::None creates no device, :92-102 registers none, :115-124 Read() ORs only the registered devices into the open-bus masked value: data bit 0 is 0 (DEV-01; case port_none)"),
  EM_RULE_VALUE(PORT_R_POST_DATA, 1, "post_data",
    "MesenCE 7756516 SNES/Input/SnesController.cpp:88-107 ReadRam(): after each shift `_stateBuffer |= 0x8000`, so the reads after 16 bits return 1 (case port_post16)"),
  EM_RULE_VALUE(PORT_R_LIVE_B, 1, "live_b",
    "MesenCE 7756516 Shared/BaseControlDevice.cpp:60-65 StrobeProcessRead(): while the strobe is set every read refreshes the state buffer (B now), SnesController.cpp:88-107 (case port_live_b)"),
  EM_RULE_VALUE(PORT_R_DATA2, 0, "data2",
    "MesenCE 7756516 SNES/Input/SnesController.cpp:88-107 ReadRam(): a pad on port 0 / 1 returns bit 0 only; SnesControlManager.cpp:115-124 ($4017: 0x1C or-ed, no bit 1 from a pad) (case port_data2)"),
};
static const DevExecUnit em_port_unit_mesence = { EM_DEV_PORT, "mesence", NULL, em_port_rules_mesence, sizeof em_port_rules_mesence / sizeof em_port_rules_mesence[0], NULL, 0, NULL };

/* the engine object: selecting this engine selects every unit and cost table below */
static const EmEngine em_engine_mesence = {
  "mesence",
  { [EM_DEV_SCPU] = &em_scpu_unit_mesence, [EM_DEV_DMA] = &em_dma_unit_mesence, [EM_DEV_REFRESH] = &em_refresh_unit_mesence, [EM_DEV_PPU] = &em_ppu_unit_mesence,
    [EM_DEV_APU] = &em_apu_unit_mesence, [EM_DEV_SA1] = &em_sa1_unit_mesence, [EM_DEV_FX3] = &em_fx3_unit_mesence, [EM_DEV_SFX] = &em_sfx_unit_mesence, [EM_DEV_CX4] = &em_cx4_unit_mesence, [EM_DEV_DSP1] = &em_dsp1_unit_mesence, [EM_DEV_SDD1] = &em_sdd1_unit_mesence, [EM_DEV_MSU1] = &em_msu1_unit_mesence, [EM_DEV_PORT] = &em_port_unit_mesence },
  { [EM_DEV_SCPU] = &em_scpu_cost_mesence },
};
#endif

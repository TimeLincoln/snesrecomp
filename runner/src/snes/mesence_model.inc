/* The mesence timing model (experimental; referee: MesenCE): a FULL execution model built from MesenCE's source (nesdev-org/MesenCE 7756516, Core/SNES/, behavior
 * only, nothing copied), user decision 2026-12-08. Every rule below carries its MesenCE file:line; every difference from the bsnes model is labeled behavior (what
 * accesses happen) or timing (how long, where events land) per spec 6.2a, and listed in designs/facts/mesence-conformance.md.
 * The S-CPU side is here (bus rows, cut rules, 65816 overrides); the DMA/HDMA/refresh, PPU counter and joypad rows are in shapes/scpu_*.c under SHAPE_REF_MESENCE. */
/* included by shape_models_builtin.c (so every link that has the registry has the model) */

/* S-CPU bus timing. Evidence: SnesMemoryManager.cpp:88-127 GenerateMasterClockTable, :413-416 GetCpuSpeed (index = MEMSEL << 10 | bank bits 7:6 << 8 | page), :423-449
 * (speeds 6, 8, 12); SnesCpu.cpp:88-96 Idle() = SetCpuSpeed(6). Rows in decode order. Same map as bsnes (cpu-memory.cpp:9-37): no difference (tests/shapes/mesence_bus_test.c). */
static const ShapeBusRule k_mesence_bus[] = {
  { 0x40, 0x7f, 0x0000, 0xffff, 8, 8 },      /* :92-95 banks $40-$7F (HiROM image, WRAM; FX3 ROM banks $40-$6F and FX RAM $70-$71): slow */
  { 0xc0, 0xff, 0x0000, 0xffff, 8, 6 },      /* :96-99 banks $C0-$FF: slow or fast by MEMSEL */
  { 0x00, 0x3f, 0x8000, 0xffff, 8, 8 },      /* :117-119 pages $80+ of banks $00-$3F: slow */
  { 0x80, 0xbf, 0x8000, 0xffff, 8, 6 },      /* :120-124 pages $80+ of banks $80-$BF: by MEMSEL */
  { 0x00, 0xbf, 0x0000, 0x1fff, 8, 8 },      /* :102-104 */
  { 0x00, 0xbf, 0x2000, 0x3fff, 6, 6 },      /* :105-107 */
  { 0x00, 0xbf, 0x4000, 0x41ff, 12, 12 },    /* :108-110 manual joypad: extra slow */
  { 0x00, 0xbf, 0x4200, 0x5fff, 6, 6 },      /* :111-113 */
  { 0x00, 0xbf, 0x6000, 0x7fff, 8, 8 },      /* :114-116 (the FX3 registers $7000-$7FFF live here: Gsu.cpp:56-57) */
};

/* The 65816 cycle lists: interp816's (bsnes behavior), with MesenCE's differences as named overrides (shape65.h S65Override). Found by comparing an independent model of MesenCE's
 * access sequence (tests/shapes/mesence_scpu_model.h, all 256 opcodes x 5 modes x 8 extras) with the shared lists: 304 keys differ, in these four groups and no others. */
static const uint8_t k_ov_rmw8[] = { 0x04, 0x06, 0x0c, 0x0e, 0x14, 0x16, 0x1c, 0x1e, 0x26, 0x2e, 0x36, 0x3e, 0x46, 0x4e, 0x56, 0x5e, 0x66, 0x6e, 0x76, 0x7e, 0xc6, 0xce, 0xd6, 0xde, 0xe6, 0xee, 0xf6, 0xfe };
static const uint8_t k_ov_wai[] = { 0xcb }, k_ov_stp[] = { 0xdb }, k_ov_xba[] = { 0xeb }, k_ov_stp_xba[] = { 0xdb, 0xeb };
static const S65Override k_mesence_insn[] = {
  { "MESENCE_E_RMW8_DUMMY_WRITE", "SnesCpu.cpp:98-111 IdleOrDummyWrite; Instructions.h:356 (INC/DEC), 657 (ASL), 679 (LSR), 701 (ROL), 723 (ROR), 1037 (TRB), 1058 (TSB)",
    "bsnes: the cycle between the read and the write of an 8-bit read-modify-write is an internal cycle in every mode (instructions-modify.cpp instructionBankModify8: idle())",
    S65_OV_BEHAVIOR, S65_OVK_DUMMY_WRITE, 1u << 0, 0, k_ov_rmw8, sizeof k_ov_rmw8, NULL,
    "interp816 idles; the E-mode dummy write (the old value written back, a second write to I/O registers) is an interpreter change" },
  { "MESENCE_WAI_ONE_FETCH", "SnesCpu.Instructions.h:1181-1197 WAI (RunOp 0xCB: no addressing mode, no idle); SnesCpu.cpp:63-86 ProcessHaltedState (one Idle() per Exec, one more after the wake)",
    "bsnes: the opcode fetch and two internal cycles before the wait (interp816 shape FII)",
    S65_OV_BEHAVIOR, S65_OVK_REPLACE, 0x1f, 0, k_ov_wai, sizeof k_ov_wai, "F", NULL },
  { "MESENCE_STP_FETCH_IDLE", "SnesCpu.Shared.h RunOp 0xDB: AddrMode_Imp(); STP(); Instructions.h:1175-1179; SnesCpu.cpp:69-73 (each Exec while stopped: IncMasterClock4, no CPU cycle)",
    "bsnes: the opcode fetch and two internal cycles (interp816 shape FII)",
    S65_OV_BEHAVIOR, S65_OVK_REPLACE, 0x1f, 0, k_ov_stp, sizeof k_ov_stp, "FI", NULL },
  { "MESENCE_STP_XBA_IDLE_IRQ", "SnesCpu.Shared.h:388-396 IdleOrRead called by AddrMode_Imp (Instructions.h:1357-1360) for RunOp 0xDB (STP) and 0xEB (XBA)",
    "bsnes: idleIRQ is only the last cycle of the 31 two-cycle implied opcodes (instructions-other.cpp, memory.cpp idleIRQ); XBA and STP have none. Here the variant is the FIRST internal cycle (index 1), "
    "sampled at its own start: not the instruction's last cycle",
    S65_OV_BEHAVIOR, S65_OVK_IRQ_IDLE_AT, 0x1f, 1, k_ov_stp_xba, sizeof k_ov_stp_xba, NULL,
    "interp816 has no idleIRQ read in XBA/STP; the core's variant selection (core_scpu_idle_irq) samples the last cycle only: both need approval/changes" },
};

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
static const ShapeCutRule k_mesence_rules[] = {
  { QM_EVENT_HALT_HDMA, SHP_CHK_END | SHP_LOCKS_START, 1, "MesenCE SnesDmaController.cpp:364-417, SnesCpu.cpp:123-132: seen at a cycle start (the previous cycle's end), taken one whole cycle later (the start delay)" },
  { QM_EVENT_HALT_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY | SHP_LOCKS_START, 1, "MesenCE SnesDmaController.cpp:422-436 + SnesMemoryManager.cpp:345-347: set after the write's clocks, taken one whole cycle later" },
  { QM_EVENT_HALT_REFRESH, SHP_CHK_ANY2 | SHP_LAND_BEFORE_WRITE, 0, "MesenCE SnesMemoryManager.cpp:206-242: at its own clock, inside the access in progress (any 2-clock step)" },
  { QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0) | SHP_LOCK_SUPPRESS, 0, "MesenCE SnesCpu.Shared.h:339-345 (PrevIrqSource at the start of the last cycle; 0 under IrqLock, :343-345), :388-396 IdleOrRead, SnesCpu.cpp:45-60" },
  { QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE_CYCLES(0) | SHP_LOCK_DEFER, 0, "MesenCE SnesCpu.Shared.h:317-337 (NeedNmi at the cycle start after SetNmiFlag(1), InternalRegisters.h:148; IrqLock delays it one start, :327-332), :388-396, SnesCpu.cpp:45-60" },
  { QM_EVENT_NMI_ENABLE, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE_CYCLES(1) | SHP_LOCK_DEFER, 0, "MesenCE InternalRegisters.cpp:316-319 SetNmiFlag(2) when $4200 enables NMI in vblank: two cycle starts (SnesCpu.Shared.h:317-337), :388-396 (NmiFlagCounter == 1), IrqLock as the NMI" },
};

/* Reset entry: SnesConsole.cpp:144-148 (power-on: PowerOn, then IncMasterClockStartup), SnesMemoryManager.cpp:187-192 (93 Exec() steps of 2 master clocks, no
 * CPU cycle: the PPU and events run, the CPU does not), SnesCpu.Shared.h:1-14 PowerOn (PC from the vector by PeekWord: no bus cycle; S 01FF, P 34, E 1). */
static const ShapeResetEntry k_mesence_reset = { 93, 2, 0, 0, 0, 0x01ff, 0x34,
  "MesenCE SnesConsole.cpp:144-148, SnesMemoryManager.cpp:187-192 IncMasterClockStartup (186/2 Exec steps of 2 clocks), SnesCpu.Shared.h:1-14 PowerOn (vector by peek, S 01FF, P 34)" };

static const uint16_t k_mesence_joy_edges[17] = { 0, 384, 640, 896, 1152, 1408, 1664, 1920, 2176, 2432, 2688, 2944, 3200, 3456, 3712, 3968, 4224 };
static const ShapeScpuPoints k_mesence_scpu = {
  6, "MesenCE InternalRegisters.h:147-149 SetNmiFlag(1) at hClock 6, SnesCpu.Shared.h:317-337: NeedNmi at the first cycle start after it (the cut rule samples at the start of the last cycle)",
  { 130, 256, 0, 128, 4224, 0, 17, 0, k_mesence_joy_edges,
    "MesenCE InternalRegisters.cpp:53-150 (moved unchanged from the S-CPU event/unit tables): busy (step 1 to step 34) 33 x 128 = 4224 clocks from the first multiple of 256 at or "
    "after the vblank line start + 130, only when enabled; :82-108 strobe down at step 2 (start + 128), BaseControlDevice.cpp:67-75 pads taken on the falling edge; :100-125 "
    "registers cleared at busy start and shifted at steps 4,6..34 (offsets 384 + 256 i)" },
  2, 0, "moved unchanged from SCPU_E_ACCESS_SAMPLE (constant 2). MesenCE SnesMemoryManager.cpp:267-288 Read runs speed - 4 clocks before the handler (the same rule as bsnes: "
        "read_sample_end 4): a value change held for the mesence branch",
  2, 2, 0, 0, "moved unchanged from SCPU_E_RDNMI_SET / SCPU_E_RDNMI_CLEAR_FIELD: MesenCE InternalRegisters.h:166-172 _nmiFlag set at hClock 2 of the NMI line, cleared at hClock 2 of "
              "line 0. The keep window (InternalRegisters.cpp:231-243, row SCPU_E_M_RDNMI_KEEP 2..5) is not applied by the core today: keep_len 0 here, a change held for the mesence branch",
  NULL, "mesence: its own scpu DMA table rows (scpu_dma_shapes.c build_mesence), unchanged",
  0, 0, 0, 0, 0, "mesence: the board's current rule held (power-on zeros, $4213 open bus, $43x0-$43xF plain storage): a change held for the mesence branch",
  0, "mesence: the board's current rule held (every read sets the open bus); inventory row MS6 says MesenCE keeps it for $4000-$43FF too: a change held for the mesence branch",
  0, "mesence: no keep window applied by the core (its row SCPU_E_M_TIMEUP_KEEP, MesenCE InternalRegisters.cpp:253-260, is not read): a change held for the mesence branch",
  0, "mesence: no latch on $4201 (the board's current rule held): a change held for the mesence branch",
  0, "mesence: no lock (the board's current rule held)",
  0, "mesence: no reset on the write (the core's current rule held)",
  -1, 241, "moved unchanged from SCPU_E_IRQ_SHORT_END: MesenCE InternalRegisters.h:151-170, SnesPpu.cpp:409: HTIME 339 does not exist on the 1360-clock line (no match)",
  0, "mesence: at the field's start (the core's current rule held)",
  2, "mesence: MesenCE SnesPpu.cpp:1781-1795 GetOamAddress + :1842-1858 ($2138), :1728-1735 CanAccessCgram + :1884-1902 ($213B): a read during display takes the address the PPU is reading; the leaf models the sprite fetch address and, with no layer enabled, color 0",
  0, "mesence: the leaf's power-on value (the core's current one held)",
  0, "mesence: the leaf's rule (writes drained at the opcode's start; held)",
  1, "mesence: MesenCE SnesPpu.cpp:1737-1744 CanAccessVram, :2159-2166 VMDATAL: the write lands only in V-blank or forced blank, whoever makes it (HDMA included)",
  1, "mesence: the leaf's power-on field flag (the core's current one held; MesenCE's field starts 0 as bsnes' does: a value change held for the mesence branch)",
  0, "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-34)",
  0, "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory MEM-01)",
  0, "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory APU-15)",
  0, "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory APU-14)",
  0, "mesence: the leaf's own (zero); held, the value is not measured for this engine (inventory APU-15)",
  0, "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-35)",
  0, "mesence: the leaf's own (stored); held, MesenCE does not store bit 15 either (SnesPpu.cpp:2216-2241) but fpga is unknown, so not a shared change (inventory PPU-38)",
  1, "mesence: MesenCE SnesPpu.cpp:1737-1744 CanAccessVram, :1795-1800 UpdateVramReadBuffer ($2116 / $2117 :2145-2157 and $2139 / $213A :1860-1882 call it): the buffer loads 0 unless V-blank or forced blank",
  1, "mesence: MesenCE Sa1.cpp:34-35,174,299,358 (SIWP / CIWP, cleared on a CCNT reset) and the I-RAM handlers: a write to a protected page is dropped (the leaf's rule, held)",
  0, "mesence: MesenCE SpcTimer.h:45-52, Spc.cpp:307-322: every timer resets on the enable's rising edge only (inventory APU-12)" };

static ShapeModel k_mesence = { "mesence", k_mesence_bus, sizeof k_mesence_bus / sizeof k_mesence_bus[0], 6, k_mesence_rules, sizeof k_mesence_rules / sizeof k_mesence_rules[0],
                         "experimental; referee: MesenCE (nesdev-org/MesenCE 7756516, Core/SNES/, behavior only, never copied). Built from MesenCE's source, not verified against hardware, "
                         "bsnes or the fpga core; every difference from bsnes is a behavior override or timing data, listed in facts/mesence-conformance.md",
                         0, SHM_F_EXPERIMENTAL, "MesenCE", k_mesence_insn, sizeof k_mesence_insn / sizeof k_mesence_insn[0], 2 /* dummy_write_starts: SnesCpu.cpp:98-111 */,
                         /* stopped (STP): SnesCpu.cpp:63-73 ProcessHaltedState: each Exec while stopped is IncMasterClock4, no CPU cycle, so no ProcessCpuCycle and no
                          * ProcessPendingTransfers (SnesCpu.cpp:123-132): 4-clock steps, no HDMA or DMA; the refresh still runs in the 2-clock step that reaches it
                          * (SnesMemoryManager.cpp:206-242). Measured, facts/mesence-wai-render.md: 2,991 of 3,000 steps are 4 clocks, 9 are 44 (4 + refresh), zero
                          * transfers with HDMA enabled on the lines crossed. Timing (the length and the landings of a step), so the timing model's. */
                         4, QM_EVENT_BIT(QM_EVENT_HALT_HDMA) | QM_EVENT_BIT(QM_EVENT_HALT_DMA), &k_mesence_reset,
                         QM_EVENT_BIT(QM_EVENT_HALT_REFRESH), "MesenCE SnesMemoryManager.cpp:206-242: the refresh fires in the 2-clock Exec of the access in progress (part of that access), after the interrupt sample at its cycle start (SnesCpu.Shared.h:317-345)", &k_mesence_scpu };

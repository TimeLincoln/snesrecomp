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

static ShapeModel k_mesence = { "mesence", k_mesence_bus, sizeof k_mesence_bus / sizeof k_mesence_bus[0], 6, NULL, 0,
                         "experimental; referee: MesenCE (nesdev-org/MesenCE 7756516, Core/SNES/, behavior only, never copied). Built from MesenCE's source, not verified against hardware, "
                         "bsnes or the fpga core; every difference from bsnes is a behavior override or timing data, listed in facts/mesence-conformance.md",
                         0, SHM_F_EXPERIMENTAL, "MesenCE", k_mesence_insn, sizeof k_mesence_insn / sizeof k_mesence_insn[0] };

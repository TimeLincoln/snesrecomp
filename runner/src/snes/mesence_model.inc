/* The mesence timing model (experimental; referee: MesenCE): a FULL execution model built from MesenCE's source (nesdev-org/MesenCE 7756516, Core/SNES/, behavior
 * only, nothing copied), user decision 2026-12-08. Every rule below carries its MesenCE file:line; every difference from the bsnes model is labeled behavior (what
 * accesses happen) or timing (how long, where events land) per spec 6.2a, and listed in designs/facts/mesence-conformance.md.
 * The S-CPU side is here (bus rows, cut rules, 65816 overrides); the DMA/HDMA/refresh, PPU counter and joypad rows are in shapes/scpu_*.c under SHAPE_REF_MESENCE. */
/* included by shape_models_builtin.c (so every link that has the registry has the model) */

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
  0, "mesence: MesenCE SpcTimer.h:45-52, Spc.cpp:307-322: every timer resets on the enable's rising edge only (inventory APU-12)",
  0, "mesence: the leaf's own (the S-DSP runs through the cycles before the access's own); held, not taken from MesenCE for this row (inventory APU-14)",
  0, "mesence: events in due order; held (the board already lands the refresh first here: tests/core/dma_refresh_order_test.c)",
  0, "mesence: held (the walk does not use the end row for MesenCE)",
  0, "mesence: held (the leaf's own: no cast)",
  0, "mesence: held (the counters of the instruction's start, the leaf's own)" };

static ShapeModel k_mesence = { "mesence", NULL, 0, 0, NULL, 0,
                         "experimental; referee: MesenCE (nesdev-org/MesenCE 7756516, Core/SNES/, behavior only, never copied). Built from MesenCE's source, not verified against hardware, "
                         "bsnes or the fpga core; every difference from bsnes is a behavior override or timing data, listed in facts/mesence-conformance.md",
                         0, SHM_F_EXPERIMENTAL, "MesenCE", NULL, 0, 0 /* dummy_write_starts */, 0 /* stop_clocks */, 0 /* stop_blocked: all from the S-CPU cost table and unit (em_scpu.h) */,
                         &k_mesence_reset,
                         QM_EVENT_BIT(QM_EVENT_HALT_REFRESH), "MesenCE SnesMemoryManager.cpp:206-242: the refresh fires in the 2-clock Exec of the access in progress (part of that access), after the interrupt sample at its cycle start (SnesCpu.Shared.h:317-345)", &k_mesence_scpu,
                         0, "mesence: held (value not set; MesenCE locks the start a DMA landed at: SHP_LOCK_*, inventory SCPU-31)" };

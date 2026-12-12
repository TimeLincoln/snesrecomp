/* em_fpga.h: the fpga execution model, ONE object (em_engine_fpga) that implements every device header (em_model.h): its S-CPU cost table, then a full unit per device, a value and a citation
 * for every row, no base. The behavior of each device lives here, implemented against the device's header (dev_*.h). Header-only: the units are read by the model descriptors
 * (shape_models_builtin.c), the per-pair cache (em_frame.c) and the tests. */
#ifndef SNES_EM_FPGA_H
#define SNES_EM_FPGA_H
#include "em_model.h"
#include "em_cite.h"
#include "em_bsnes.h"   /* the cost tables keep the bsnes base (em_frame.h); the execution-model units do not inherit */
#include "cost_scpu.h"
#include "insn_rules_data.h"
#include "shape65.h"
#include "shapes/dma_shape.h"
#include "shapes/halt_shapes.h"

/* fpga: the bsnes rows (the same map, 6-clock internal cycles; facts/wai-fpga-sim.md for the stopped step: an internal cycle). No override. */
static const DevCostTable em_scpu_cost_fpga = { EM_DEV_SCPU, "fpga", &em_scpu_cost_bsnes, NULL, 0, 0, 0, NULL };
static const uint8_t em_scpu_ops_fpga_wai[] = { 0xcb };
static const EmJoyRec em_scpu_joy_fpga = { 3, 256, 128, 128, 4352, 0, 17, 0, 0,
  { 256, 512, 768, 1024, 1280, 1536, 1792, 2048, 2304, 2560, 2816, 3072, 3328, 3584, 3840, 4096, 4352 } };
static const EmResetRec em_scpu_reset_fpga = { 1, 150, 1, 1, 3, 0x0100, 0x34, 0 };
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
  /* the beam points, register rules and reset entry (moved from ShapeScpuPoints / ShapeModel, em-neutral2) */
  EM_RULE_VALUE(SCPU_R_NMI_SEEN, 5, "nmi_seen",
    "fpga: facts/dma-fpga-sim.md \"NMI / $4212 / joypad\": the NMI flag rises 5 clocks after VBLANK rises (the V-blank line start); "
    "\"idleIRQ\": taken when the flag's rise <= the last cycle's start - 1 (the model's sample rule)"),
  EM_RULE_VALUE(SCPU_R_READ_SAMPLE, EM_P2(2, 0), "read_sample",
    "fpga (moved unchanged from SCPU_E_ACCESS_SAMPLE, the old core's constant: 2 clocks into the bus cycle); no fpga measurement of "
    "the register sample point"),
  EM_RULE_VALUE(SCPU_R_RDNMI, EM_P4(0, 0, 0, 0), "rdnmi",
    "fpga (moved unchanged from SCPU_E_RDNMI_SET / SCPU_E_RDNMI_CLEAR_FIELD, the old core's: the flag at the vblank line start, "
    "cleared at the field start; no keep window)"),
  EM_RULE_VALUE(SCPU_R_POWER_REGS, EM_POWER_REGS(0, 0, 0, 0, 0), "power_regs",
    "fpga: the board's current rule held (power-on zeros, $4213 open bus, $43x0-$43xF plain storage); no fpga measurement"),
  EM_RULE_VALUE(SCPU_R_OPEN_BUS, 0, "io_reads_keep_mdr",
    "fpga: the board's current rule held (every read sets the open bus)"),
  EM_RULE_VALUE(SCPU_R_TIMEUP_KEEP, 0, "timeup_keep_len",
    "fpga: no keep window (the board's current rule held)"),
  EM_RULE_VALUE(SCPU_R_WRIO_LATCH, 0, "wrio_latch",
    "fpga: no latch on $4201 (the board's current rule held)"),
  EM_RULE_VALUE(SCPU_R_IRQ_LOCK, 0, "irq_lock",
    "fpga: no lock (the board's current rule held)"),
  EM_RULE_VALUE(SCPU_R_IRQ_SHORT_END, EM_SHORT_END(0, 241), "irq_short_end",
    "fpga (moved unchanged from SCPU_E_IRQ_SHORT_END, the old core's: snes.c:snes_irq_short_end_match, HTIME 339 on the short line 240 "
    "matches at line 241 H 0)"),
  EM_RULE_VALUE(SCPU_R_HALTS_IN_CYCLE, (int64_t)0x0ull, "halts_in_cycle",
    "facts/wai-fpga-sim.md: the refresh starts at a cycle boundary and stretches the NEXT cycle (\"the stretched cycle (40 + 6) "
    "samples like any wait cycle at its end\"); facts/dma-fpga-sim.md: no halt lands mid-cycle"),
  EM_RULE_VALUE(SCPU_R_HALTS_AFTER_SAMPLE, (int64_t)0x0ull, "halts_after_sample",
    "fpga: held (not measured for this engine)"),
  EM_RULE_VALUE(SCPU_R_SRAM_POWER, 0, "sram_power",
    "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory MEM-01)"),
  EM_RULE_VALUE(SCPU_R_RESET_KEEPS_MEMORIES, 0, "reset_keeps_memories",
    "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-35)"),
  EM_RULE_VALUE(SCPU_R_TIMEUP_SAMPLED, 1, "timeup_withdraws_sampled",
    "fpga: the flag read withdraws the pending interrupt (the board's current rule held)"),
  EM_RULE_VALUE(SCPU_R_HALT_AGE_FROM_DUE, 0, "halt_age_from_due",
    "fpga: the age counts from the end of the published prefix (the board's current rule, held)"),
  EM_RULE_VALUE(SCPU_R_CHIP_IRQ_AT_SYNC, 0, "chip_irq_at_sync",
    "fpga: the coprocessor's line is taken at the S-CPU's step boundary as the leaf does (held)"),
  EM_RULE_VALUE(SCPU_R_CART_RAM_HEADER, 0, "cart_ram_header",
    "fpga: the cartridge RAM is the loader's size (the header's $FFD8 byte as the loader decodes it; held)"),
  EM_RULE_VALUE(SCPU_R_IRQ_POWER_TIME, 0, "irq_power_time",
    "fpga: the compare registers are 0 at power-on (the board's own; held)"),
  EM_SCPU_NONE(SCPU_R_IRQ_AFTER_NMI, "irq_after_nmi: none",
    "fpga: no such rule; the entry decides an IRQ with the I flag at the entry (the NMI entry sets I, so the IRQ waits for the handler's RTI; the previous behavior, held)"),
  EM_RULE_VALUE(SCPU_R_LOROM_LOW_HALF, 1, "lorom_low_half",
    "fpga: the ROM above 2 MiB is read in the lower halves of banks $40-$7D / $C0-$FF as a mirror of the upper half (the leaf's mapping, held)"),
  EM_RULE_ROWS(SCPU_R_JOY, &em_scpu_joy_fpga, 1, sizeof(EmJoyRec), "joy",
    "fpga (moved unchanged from the S-CPU event/unit tables, the old core's values): start = first clock >= vblank line + 3 at 128 mod "
    "256 (snes.c:snes_autojoy_start, MesenCE autoReadClockStart), busy 4352 (17 x 256) only when enabled, edges every 256 from start + "
    "256 (the first clears); pads at start + 128 (MiSTer rtl/CPU.vhd:1263-1316: AUTO_JOY_STRB falls at the next 128-clock slot). "
    "facts: busy 33 x 128 = 4224 measured: an fpga value change held for step (d)"),
  EM_RULE_ROWS(SCPU_R_RESET_ENTRY, &em_scpu_reset_fpga, 1, sizeof(EmResetRec), "reset_entry",
    "facts/fpga-reset-points.md (MiSTer 3ac236a, GHDL whole-console bench): CPU.vhd:268-305 holds the 65C816 150 clocks after RST_N; a "
    "partial 3-clock fetch of 00:0000 (the 8-clock divider runs from the release), an internal cycle, three pushes as reads with the "
    "write suppressed (P65C816.vhd:467-472) from SP 0100 (:267), the vector reads (:588-590): the first opcode after 199 clocks, S "
    "01FD, P 34 (:366)"),
};
static const DevExecUnit em_scpu_unit_fpga = { EM_DEV_SCPU, "fpga", NULL, em_scpu_rules_fpga, sizeof em_scpu_rules_fpga / sizeof em_scpu_rules_fpga[0], NULL, 0, NULL };
/* ---- fpga ---- */
/* The fpga placement rules (moved from the DMA shape table, scpu_dma_shapes.c):   native columns, fpga (facts/dma-fpga-sim.md "HDMA", hdmadma 40 tests): MEASURED: an HDMA request during a general DMA is serviced as an H block of 24-25 clocks (1 channel mode 0:
 * 9 + 8 + 8) at the next slot boundary, no alignment and no tail beyond it; a refresh inside a long DMA lands on an 8-clock slot boundary. ASSUMED (not measured): the set-up and
 * tail parts (the part end), the age rule (none), that the nested clocks count in the resume rounding (as the refresh's do), a refresh cutting an HDMA (atomic, as the old core),
 * the same-edge order (HDMA first, nested charge, the DMA realigns: "HDMA during a pending general DMA" was not measured). */
static const DmaNative em_dma_native_fpga[2] = {
  { .landing = { .land = { { DMA_LAND_PART_END, DMA_LAND_SLOT, DMA_LAND_NONE }, { DMA_LAND_PART_END, DMA_LAND_SLOT, DMA_LAND_PART_END } } },
                                       .same_edge = { 1, 1, 0, 1 },
                                       /* the family rules: fpga-sim overnight (MiSTer 3ac236a, results/SUMMARY.md) dmasame: the line HDMA cuts its channel's DMA in 16/16
                                        * runs, DAS = N - k exactly, one halt; dmajoin: an HDMA request after the $420B write's end runs in the DMA's halt (one halt), a
                                        * write ending 8-10 clocks before the HDMA start joins the HDMA's halt, 0-2 clocks before gives two halts (join_lead 1); dmastale: no
                                        * stale-acceptance effect. MiSTer rtl/CPU.vhd (not measured): HDS_INIT :1065 clears MDMAEN of the enabled channels (cancel_init),
                                        * DS_TRANSFER :985-1012 tests MDMAEN before every byte (no byte after a cut at the overhead edge), DS_IDLE :977-982 starts only with
                                        * MDMAEN set (an emptied DMA does not halt), the tail is the CPU's resume (no HDMA tail of its own) */
                                       .family = { .defined = 1, .cancel_init = 1, .cancel_line = 1, .keep_one_byte = 0, .das_residue = 0, .cut_hdma_tail = 0, .empty_halts = 0,
                                                   .join = DMA_JOIN_EDGE, .join_lead = 1, .carried_counter = 0, .stale_accept = 0 } },
  { .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE }, { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE } } },
                                       .nested = { 1, 0, 0, 1, 0 }, .same_edge = { 1, 0, 1, 0 } },
};
static const EmHaltRec em_dma_halt_fpga[4] = { { 0, HALT_PUBLISH_CYCLE_END, 0, 0, 0 }, { 0, HALT_PUBLISH_CYCLE_END, 0, 0, 1 }, { 0, HALT_PUBLISH_CYCLE_END, 1, 1, 0 }, { 0, HALT_PUBLISH_CYCLE_END, 0, 0, 0 } };
static const DevEmRule em_dma_rules_fpga[] = {
  EM_DMA_NATIVE(DMA_R_NATIVE_GENERAL, em_dma_native_fpga, 0, "dma.native_general",
    "facts/dma-fpga-sim.md: slot landing measured (hdmadma, refresh in long DMA); set-up/end parts, ages, same-edge assumed; family: fpga-sim overnight dmasame/dmajoin/dmastale measured, cancel_init/keep_one_byte/empty_halts from MiSTer rtl/CPU.vhd",
    "fpga: the engine's own placement rules, moved unchanged from the DMA shape table (scpu_dma_shapes.c) into the execution model"),
  EM_DMA_NATIVE(DMA_R_NATIVE_HDMA, em_dma_native_fpga, 1, "dma.native_hdma",
    "facts/dma-fpga-sim.md: nested H block 9 + work with no alignment measured; rounding, refresh-in-HDMA, same-edge assumed",
    "fpga: the engine's own placement rules, moved unchanged from the DMA shape table (scpu_dma_shapes.c) into the execution model"),
  EM_RULE_VALUE(DMA_R_SETS_MAR, 0, "dma.sets_mar",
    "fpga: no DMA address reaches the coprocessor's conflict model (its own conflict model; held)"),
  EM_RULE_VALUE(DMA_R_PREEMPTS_WAIT_CYCLE, 0, "dma.preempts_wait_cycle",
    "fpga: a halt landing in a wait cycle rounds its tail to the instruction fetch at the PC (held; inventory SCPU-15)"),

  EM_RULE_ROWS(DMA_R_HALT_TRIGGERS, em_dma_halt_fpga, 4, sizeof(EmHaltRec), "dma.halt_triggers",
    "fpga: facts/dma-fpga-sim.md: the MiSTer core takes a refresh and an HDMA request at the first CPU cycle boundary after its trigger (seen at no lead, published at the cycle end); the trigger conditions are ASSUMED equal to bsnes (the PPU is the same hardware; \"Enabling HDMA mid-frame inits next frame\" supports the init rule) (moved unchanged from halt_shapes.c native columns)"),
};

static const DevEmRule em_refresh_rules_fpga[] = {
  EM_RULE_VALUE(REFRESH_R_BEFORE_DMA, 0, "refresh_before_dma",
    "fpga: events in due order; held, not measured for this engine (inventory REF-02)"),
  EM_RULE_VALUE(REFRESH_R_BEFORE_WRITE, 0, "refresh_before_write",
    "fpga: held (not measured for this engine)"),
};

static const EmCounterRec em_ppu_counter_fpga = { 225, 240, 262, 0, 1, 1, 0 };
static const DevEmRule em_ppu_rules_fpga[] = {
  EM_RULE_VALUE(PPU_R_INIDISP_OAM_RESET, 0, "inidisp_oam_reset",
    "fpga: no reset on the write (the core's current rule held)"),
  EM_RULE_VALUE(PPU_R_INTERLACE_LINE, 0, "interlace_line",
    "fpga: at the field's start (the core's current rule held)"),
  EM_RULE_VALUE(PPU_R_ACCESS_RULE, 0, "ppu_access_rule",
    "fpga: the leaf's rule (the core's current one held)"),
  EM_RULE_VALUE(PPU_R_POWER_INIDISP, 0, "ppu_power_inidisp",
    "fpga: the leaf's power-on value (the core's current one held)"),
  EM_RULE_VALUE(PPU_R_HDMA_VRAM_BLOCK, 1, "ppu_hdma_vram_block",
    "fpga: SNES_MiSTer rtl/PPU.vhd:775-779: VRAM1/2_WRITE only while NO_BLANK = '0', whoever makes the write (HDMA included)"),
  EM_RULE_VALUE(PPU_R_FIELD_POWER, 1, "ppu_field_power",
    "fpga: the leaf's power-on field flag (the core's current one held; the power-on phase is not measured, inventory PPU-37)"),
  EM_RULE_VALUE(PPU_R_OBJ_OVER_VBLANK, 0, "ppu_obj_over_vblank",
    "fpga: the flags are readable as each line sets them (the leaf's own); held, not measured for this engine"),
  EM_RULE_VALUE(PPU_R_OBJ_OVER_LAYER, 0, "ppu_obj_over_layer",
    "fpga: every displayed line sets the flags (the leaf's own); held, not measured for this engine"),
  EM_RULE_VALUE(PPU_R_FIELD_AT_SYNC, 0, "ppu_field_at_sync",
    "fpga: the field flag flips at the field's first line (the leaf's own); held, not measured for this engine"),
  EM_RULE_VALUE(PPU_R_POWER_OAM_Y, 0, "ppu_power_oam_y",
    "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-34)"),
  EM_RULE_VALUE(PPU_R_CGRAM_15BIT, 0, "ppu_cgram_15bit",
    "fpga: the leaf's own (stored); held, the value is not measured for this engine (inventory PPU-38 UNKNOWN)"),
  EM_RULE_VALUE(PPU_R_VRAM_READ_GATE, 1, "ppu_vram_read_gate",
    "fpga: SNES_MiSTer rtl/PPU.vhd:452-458 ($2116 / $2117 prefetch) and :648-663 ($2139 / $213A reload): VRAMDATA_Prefetch loads the "
    "VRAM word only while FORCE_BLANK or IN_VBL, else 0 (the $2116 / $2117 sample is VRAMRD_CNT = 3 later: not modeled)"),
  EM_RULE_ROWS(PPU_R_COUNTER, &em_ppu_counter_fpga, 1, sizeof(EmCounterRec), "ppu_counter",
    "fpga: ASSUMED equal to bsnes (the PPU is the same hardware; facts/dma-fpga-sim.md), except vdisp_live 0 (the old core's latch at line 225; the fpga core's behavior is not measured) (moved unchanged from halt_shapes.c native columns)"),
};

static const DevEmRule em_apu_rules_fpga[] = {
  EM_RULE_VALUE(APU_R_F1_DRAIN, 0, "apu_f1_drain",
    "fpga: the leaf's rule (writes drained at the opcode's start; held)"),
  EM_RULE_VALUE(APU_R_POWER_SP, 0, "apu_power_sp",
    "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory APU-15)"),
  EM_RULE_VALUE(APU_R_POWER_FLG, 0, "apu_power_flg",
    "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory APU-14)"),
  EM_RULE_VALUE(APU_R_POWER_PSW, 0, "apu_power_psw",
    "fpga: the leaf's own (zero); held, the value is not measured for this engine (inventory APU-15)"),
  EM_RULE_VALUE(APU_R_TIMER2_QUIRK, 0, "apu_timer2_quirk",
    "fpga: MEASURED (smpt_quirk, MiSTer 3ac236a; inventory APU-12): a second identical $F1 write does not reset timer 2 (unlike the "
    "bsnes quirk)"),
  EM_RULE_VALUE(APU_R_PORT_WRITE_AHEAD, 0, "apu_port_write_ahead",
    "fpga: an opcode with a port access past the S-CPU's clock waits whole (the leaf's own, held)"),
  EM_RULE_VALUE(APU_R_DSP_RAM_SYNC, 0, "apu_dsp_ram_sync",
    "fpga: the S-DSP runs after the opcode that made the access (the leaf's own, held)"),
  EM_RULE_VALUE(APU_R_DSP_LEAD, 0, "apu_dsp_lead",
    "fpga: the leaf's own (the S-DSP runs through the cycles before the access's own); held, not measured for this engine (inventory "
    "APU-14)"),
  EM_RULE_VALUE(APU_R_WAIT_SCALED, 0, "apu_wait_scaled",
    "fpga: an access lands at its nominal cycle number of the opcode whatever the wait states (the leaf's own, held)"),
  EM_RULE_VALUE(APU_R_ECHO_INT16, 0, "apu_echo_int16",
    "fpga: held (the leaf's own: no cast)"),
};

static const DevEmRule em_sa1_rules_fpga[] = {
  EM_RULE_VALUE(SA1_R_IRAM_PROTECT, 1, "sa1_iram_protect",
    "fpga: SNES_MiSTer rtl/SA1.vhd:629-630 gates the I-RAM write by the write-protect bit of its 256-byte page (the leaf's rule, held)"),
  EM_RULE_VALUE(SA1_R_BWRAM_PROTECT, 1, "sa1_bwram_protect",
    "fpga: the leaf's BW-RAM write protection (BWPA / SWEN / CWEN gate the writes); held, not measured for this engine"),
  EM_RULE_VALUE(SA1_R_RESET_REGS, 1, "sa1_reset_regs",
    "fpga: a release of the reset restarts the CPU with reset values (the leaf's own: S = $0100, A, X, Y, D, DB = 0, P = $34); held, not measured for this engine"),
  EM_RULE_VALUE(SA1_R_BWRAM_BANKS, 1, "sa1_bwram_banks",
    "fpga: banks $40-$5F map the BW-RAM (the leaf's own: 32 banks); held, not measured for this engine"),
  EM_RULE_VALUE(SA1_R_HCR_AT_READ, 0, "sa1_hcr_at_read",
    "fpga: held (no SA-1 measurement)"),
  EM_RULE_VALUE(SA1_R_IRQ_POLL_AT_LAST_CYCLE, 0, "sa1_irq_poll_at_last_cycle",
    "fpga: held (the poll after the instruction, with the registers its writes left)"),
  EM_RULE_VALUE(SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, 0, "sa1_vector_override_bank0_only",
    "fpga: held (banks $00 and $80 both)"),
  EM_RULE_VALUE(SA1_R_LINE_AT_POLL, 0, "sa1_line_at_poll",
    "fpga: held (the S-CPU's decisions at an instruction's own poll see the SA-1's line as of the last compare; not measured for this engine)"),
  EM_RULE_VALUE(SA1_R_CATCHUP_EDGE, SA1_EDGE_INSN, "sa1_catchup_edge",
    "fpga: held (an instruction runs only when it ends by the catch-up time; no measurement of the SA-1's instruction edges)"),
};

static const DevExecUnit em_dma_unit_fpga = { EM_DEV_DMA, "fpga", NULL, em_dma_rules_fpga, sizeof em_dma_rules_fpga / sizeof em_dma_rules_fpga[0], NULL, 0, NULL };
static const DevExecUnit em_refresh_unit_fpga = { EM_DEV_REFRESH, "fpga", NULL, em_refresh_rules_fpga, sizeof em_refresh_rules_fpga / sizeof em_refresh_rules_fpga[0], NULL, 0, NULL };
static const DevExecUnit em_ppu_unit_fpga = { EM_DEV_PPU, "fpga", NULL, em_ppu_rules_fpga, sizeof em_ppu_rules_fpga / sizeof em_ppu_rules_fpga[0], NULL, 0, NULL };
static const DevExecUnit em_apu_unit_fpga = { EM_DEV_APU, "fpga", NULL, em_apu_rules_fpga, sizeof em_apu_rules_fpga / sizeof em_apu_rules_fpga[0], NULL, 0, NULL };
/* Super FX: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_sfx_unit_fpga = EM_STUB_UNIT(EM_DEV_SFX, "fpga", EM_STUB_BORROWED, "bsnes");
/* Cx4: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_cx4_unit_fpga = EM_STUB_UNIT(EM_DEV_CX4, "fpga", EM_STUB_BORROWED, "bsnes");
/* DSP-1: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_dsp1_unit_fpga = EM_STUB_UNIT(EM_DEV_DSP1, "fpga", EM_STUB_BORROWED, "bsnes");
/* S-DD1: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_sdd1_unit_fpga = EM_STUB_UNIT(EM_DEV_SDD1, "fpga", EM_STUB_BORROWED, "bsnes");
/* MSU-1: device work is bsnes-only for now (user decision 2026-12-11): the engine borrows the bsnes unit and cost table until its own rows and tables are completed */
static const DevExecUnit em_msu1_unit_fpga = EM_STUB_UNIT(EM_DEV_MSU1, "fpga", EM_STUB_BORROWED, "bsnes");
static const DevExecUnit em_sa1_unit_fpga = { EM_DEV_SA1, "fpga", NULL, em_sa1_rules_fpga, sizeof em_sa1_rules_fpga / sizeof em_sa1_rules_fpga[0], NULL, 0, NULL };


/* FX3: this engine has no FX3 model of its own: it borrows the mesence one (the reference's FX3 table is the one table under every model; a run that uses it under this engine is an opt-in,
 * SNESRECOMP_FX3_ANY_MODEL, device_shape_support in fx3_shapes.c) */
static const DevExecUnit em_fx3_unit_fpga = EM_STUB_UNIT(EM_DEV_FX3, "fpga", EM_STUB_BORROWED, "mesence");

static const DevEmRule em_port_rules_fpga[] = {
  EM_RULE_VALUE(PORT_R_PAD_DPAD_EXCLUSIVE, 0, "pad_dpad_exclusive",
    "fpga: the pad word is read as pressed (opposite directions both; held). MiSTer 3ac236a rtl/ioport.sv:19-31 passes JOYSTICK bits through; whether the console glue filters is not measured"),
  EM_RULE_VALUE(PORT_R_EMPTY_DATA, 0, "empty_data",
    "fpga: an empty port reads 0 (held). MiSTer 3ac236a rtl/ioport.sv has no empty-port state; the value is the board's current rule (DEV-01; case port_none)"),
  EM_RULE_VALUE(PORT_R_POST_DATA, 1, "post_data",
    "fpga: the reads after 16 bits return 1 (held; the board's current rule). MiSTer 3ac236a rtl/ioport.sv:36-43 shifts zeros into JOY_LATCH (inverted at the console input); not measured (case port_post16)"),
  EM_RULE_VALUE(PORT_R_LIVE_B, 1, "live_b",
    "fpga: a read with the latch line high returns B now (held). MiSTer 3ac236a rtl/ioport.sv:36-43 reloads JOY_LATCH from the buttons while PORT_LATCH is high (case port_live_b)"),
  EM_RULE_VALUE(PORT_R_DATA2, 0, "data2",
    "fpga: a plain pad's second line reads 0 (held). MiSTer 3ac236a rtl/ioport.sv:25 PORT_DO[1] = (JOY_LATCH1[15] & ~PORT_LATCH) | ~MULTITAP reads 1 on a port without a tap; to be measured against the board, not applied (case port_data2)"),
};
static const DevExecUnit em_port_unit_fpga = { EM_DEV_PORT, "fpga", NULL, em_port_rules_fpga, sizeof em_port_rules_fpga / sizeof em_port_rules_fpga[0], NULL, 0, NULL };

/* the engine object: selecting this engine selects every unit and cost table below */
static const EmEngine em_engine_fpga = {
  "fpga",
  { [EM_DEV_SCPU] = &em_scpu_unit_fpga, [EM_DEV_DMA] = &em_dma_unit_fpga, [EM_DEV_REFRESH] = &em_refresh_unit_fpga, [EM_DEV_PPU] = &em_ppu_unit_fpga,
    [EM_DEV_APU] = &em_apu_unit_fpga, [EM_DEV_SA1] = &em_sa1_unit_fpga, [EM_DEV_FX3] = &em_fx3_unit_fpga, [EM_DEV_SFX] = &em_sfx_unit_fpga, [EM_DEV_CX4] = &em_cx4_unit_fpga, [EM_DEV_DSP1] = &em_dsp1_unit_fpga, [EM_DEV_SDD1] = &em_sdd1_unit_fpga, [EM_DEV_MSU1] = &em_msu1_unit_fpga, [EM_DEV_PORT] = &em_port_unit_fpga },
  { [EM_DEV_SCPU] = &em_scpu_cost_fpga },
};
#endif

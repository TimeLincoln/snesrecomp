/* em_model: the NEUTRAL execution-model header (refactor/em-neutral; central-queue.md "execution model defined as its own neutral header").
 *
 * The header says WHICH rows an execution model has: per device, each row's id, name, kind, a generic description and its test case. It holds no value, no engine name
 * and no citation. Every engine (bsnes, mesence, fpga) is a full unit (em_scpu.h for the S-CPU) that gives a value and a citation for EVERY row of the header, exactly once:
 * no engine inherits from another engine (DevExecUnit.base is NULL), so a change to one engine's value never reaches another. A row an engine does not have is given as a
 * tombstone (EM_RK_REMOVED: "this engine has no such rule") with its citation; the resolved view (em_frame.h) leaves tombstones out, so a unit's hash is the hash of the
 * rules it has.
 *
 * Rows are grouped per device (EmModelDev; the units of the S-CPU are em_scpu.h, those of the other devices em_devices.h): a table of EmRowDef per device, returned by
 * em_model_device. Adding a row needs a case (below), and an engine unit that lacks it fails tests/shapes/em_model_test.c.
 *
 * The case field: the targeted test of the row = a small probe ROM that exercises the behavior (case_probe: the probe's id) and the stored golden trace of the reference
 * (case_trace: its path) that the suites compare the core's run of the probe against. Empty strings: the row has no case yet; the rows that existed when the field was
 * introduced are a frozen backlog in the test (they may lack a case), every row added after must have both. */
#ifndef SNES_EM_MODEL_H
#define SNES_EM_MODEL_H
#include <stddef.h>
#include <stdint.h>
#include "em_frame.h"

typedef struct EmRowDef {
  uint32_t id;               /* device-specific rule id (the DevEmRule.id every engine's unit uses for this row) */
  uint8_t kind;              /* EM_RK_VALUE (a scalar) or EM_RK_ROWS (a table of fixed-size records) */
  const char *name;          /* neutral row name */
  const char *desc;          /* generic description: what the row decides (no value, no engine) */
  const char *case_probe;    /* the targeted case: probe ROM id ("" = none yet) */
  const char *case_trace;    /* the targeted case: golden trace path ("" = none yet) */
} EmRowDef;
typedef struct EmModelDev {
  EmDevice dev;
  const EmRowDef *rows;
  unsigned nrows;
} EmModelDev;

/* ---- S-CPU row ids ---- */
enum { SCPU_R_SEQ_PROBE = 1, SCPU_R_EXTRAS = 2, SCPU_R_IDLE_IRQ_EXTRA = 3, SCPU_R_DUMMY_WRITE_STARTS = 0x10, SCPU_R_STOP_BLOCKED = 0x11,
       SCPU_R_CUT = 0x100, SCPU_R_CUT_END = 0x200, SCPU_R_INSN = 0x200, SCPU_R_INSN_END = 0x300,
       /* the instruction-behavior rows (insn_rules.h, designs/insn-behavior.md): R1 idle rows (ROWS, one byte per opcode) and the R3 switches (VALUE) */
       SCPU_R_IR_IDLE_AFTER = 0x300, SCPU_R_IR_IDLE_IRQ = 0x301, SCPU_R_IR_IDLE_END = 0x302, SCPU_R_IR_OP_MODE = 0x303, SCPU_R_IR_OP_RMW = 0x304, SCPU_R_IR_PROGS = 0x305,
       SCPU_R_IR_DPX_E_PTR = 0x310, SCPU_R_IR_RMW_E_INTERNAL = 0x311, SCPU_R_IR_ENTRY_ENDS_WAIT = 0x312, SCPU_R_IR_PLB_E_PULL = 0x313,
       SCPU_R_IR_INT_P = 0x320,   /* + kind (IR_INT_*): value = and | or << 8 */
       SCPU_R_IR_END = 0x400 };
/* The S-CPU's points in time against the beam and its register rules (moved from ShapeScpuPoints, refactor/em-neutral2; scalar rows are packed with the EM_P* macros below). */
enum { SCPU_R_NMI_SEEN = 0x400, SCPU_R_JOY = 0x401, SCPU_R_READ_SAMPLE = 0x402, SCPU_R_RDNMI = 0x403, SCPU_R_POWER_REGS = 0x404, SCPU_R_OPEN_BUS = 0x405, SCPU_R_TIMEUP_KEEP = 0x406,
       SCPU_R_WRIO_LATCH = 0x407, SCPU_R_IRQ_LOCK = 0x408, SCPU_R_IRQ_SHORT_END = 0x409, SCPU_R_RESET_ENTRY = 0x40a, SCPU_R_HALTS_IN_CYCLE = 0x40b, SCPU_R_HALTS_AFTER_SAMPLE = 0x40c,
       SCPU_R_SRAM_POWER = 0x40d, SCPU_R_RESET_KEEPS_MEMORIES = 0x40e, SCPU_R_TIMEUP_SAMPLED = 0x40f, SCPU_R_HALT_AGE_FROM_DUE = 0x410, SCPU_R_PAD_DPAD_EXCLUSIVE = 0x411, SCPU_R_BEH_END = 0x500 };
/* the other devices' behavior rows (ids distinct within the device) */
enum { DMA_R_NATIVE_GENERAL = 1, DMA_R_NATIVE_HDMA = 2, DMA_R_SETS_MAR = 3, DMA_R_PREEMPTS_WAIT_CYCLE = 4 };
enum { REFRESH_R_BEFORE_DMA = 1, REFRESH_R_BEFORE_WRITE = 2 };
enum { PPU_R_INIDISP_OAM_RESET = 1, PPU_R_INTERLACE_LINE = 2, PPU_R_ACCESS_RULE = 3, PPU_R_POWER_INIDISP = 4, PPU_R_HDMA_VRAM_BLOCK = 5, PPU_R_FIELD_POWER = 6, PPU_R_POWER_OAM_Y = 7,
       PPU_R_CGRAM_15BIT = 8, PPU_R_VRAM_READ_GATE = 9 };
enum { APU_R_F1_DRAIN = 1, APU_R_POWER_SP = 2, APU_R_POWER_FLG = 3, APU_R_POWER_PSW = 4, APU_R_TIMER2_QUIRK = 5, APU_R_DSP_LEAD = 6, APU_R_ECHO_INT16 = 7 };
enum { SA1_R_IRAM_PROTECT = 1, SA1_R_HCR_AT_READ = 2, SA1_R_IRQ_POLL_AT_LAST_CYCLE = 3, SA1_R_VECTOR_OVERRIDE_BANK0_ONLY = 4 };
/* Packing of the scalar rows that give several numbers (a row's value is one int64): two bytes, four bytes, the register power-on contents, the short-line H-IRQ rule. */
#define EM_P2(a, b) ((int64_t)((uint64_t)(uint8_t)(a) | (uint64_t)(uint8_t)(b) << 8))
#define EM_P4(a, b, c, d) ((int64_t)((uint64_t)(uint8_t)(a) | (uint64_t)(uint8_t)(b) << 8 | (uint64_t)(uint8_t)(c) << 16 | (uint64_t)(uint8_t)(d) << 24))
#define EM_POWER_REGS(dma, wrmpya, wrdiva, rdio_wrio, dma_unused_open) ((int64_t)((uint64_t)(uint8_t)(dma) | (uint64_t)(uint8_t)(wrmpya) << 8 | (uint64_t)(uint16_t)(wrdiva) << 16 | \
                                                                                  (uint64_t)(uint8_t)(rdio_wrio) << 32 | (uint64_t)(uint8_t)(dma_unused_open) << 40))
#define EM_SHORT_END(due, line) ((int64_t)((uint64_t)(uint16_t)(int16_t)(due) | (uint64_t)(uint16_t)(line) << 16))
/* The record rows (no pointers, no padding bytes: they are hashed as bytes). The auto-joypad read: it starts at the first clock at or after the vblank line's start + `from` with
 * clock % grid == phase; the pads are taken at start + sample; $4212 bit 0 is set from the start to start + busy (busy_any: even when the read is disabled); $4218-$421F change at
 * the edges (edges[0] clears them when enabled, every later edge shifts one bit in); serial: the read goes through the pads' serial ports. */
typedef struct EmJoyRec { uint16_t from, grid, phase, sample, busy; uint8_t busy_any, nedges, serial, pad; uint16_t edges[17]; } EmJoyRec;
/* The S-CPU's reset entry: a hold of hold_steps steps (an internal cycle of the cost model when hold_step_clocks is 0, else that many master clocks), then with `entry` the 65816 reset
 * sequence (push_reads: the three pushes are reads with the write suppressed; first_clocks: a partial first cycle), S and P after it. */
typedef struct EmResetRec { uint16_t hold_steps; uint8_t hold_step_clocks, entry, push_reads, first_clocks; uint16_t s_reset; uint8_t p_reset, pad; } EmResetRec;
/* rule initializers shared by every device's units */
#define EM_RULE_VALUE(id, v, name, cite) { (id), EM_RK_VALUE, (v), NULL, 0, 0, name, cite, NULL, NULL }
#define EM_RULE_ROWS(id, rows_, n, size, name, cite) { (id), EM_RK_ROWS, 0, (rows_), (n), (size), name, cite, NULL, NULL }
#define EM_RULE_NONE(id, name, cite) { (id), EM_RK_REMOVED, 0, NULL, 0, 0, name, cite, NULL, NULL }
/* the event kind of a cut rule's n, in the order the rules were always listed (the table hash mixes them in this order) */
#define EM_SCPU_CUT_HDMA 0
#define EM_SCPU_CUT_DMA 1
#define EM_SCPU_CUT_REFRESH 2
#define EM_SCPU_CUT_IRQ 3
#define EM_SCPU_CUT_NMI 4
#define EM_SCPU_CUT_NMI_ENABLE 5
/* The 65816 cycle-list override slots (a replacement list for one instruction; an engine fills the slot it needs, the other slots are tombstones). The slot ids are those the
 * resolved view (and so the unit hash) has always used. */
#define SCPU_R_INSN_WAI_A 0x200
#define SCPU_R_INSN_WAI_B 0x211
#define SCPU_R_INSN_STP 0x212
#define SCPU_R_INSN_IDLE_IRQ_FIRST 0x213

#define EM_ROW(id_, kind_, name_, desc_) { (id_), (kind_), (name_), (desc_), "", "" }

/* The rows of each device (S-CPU, DMA, refresh, PPU, APU, SA-1). The case fields are empty: every row below is in the frozen backlog of tests/shapes/em_model_test.c. */
static inline const EmModelDev *em_model_device(EmDevice d) {
  static const EmRowDef scpu_rows[] = {
    EM_ROW(SCPU_R_SEQ_PROBE, EM_RK_VALUE, "seq.source", "where the shared 65816 per-opcode cycle lists come from (a fact of the sequences the table builder checks)"),
    EM_ROW(SCPU_R_EXTRAS, EM_RK_VALUE, "seq.extras", "the extras that make up the dense keys of a cycle list (direct-page low byte, index page cross, branch taken)"),
    EM_ROW(SCPU_R_IDLE_IRQ_EXTRA, EM_RK_VALUE, "seq.idle_irq_extra", "the extra that marks the idle-IRQ variant of an entry (an interrupt pending at the last cycle of a two-cycle implied opcode)"),
    EM_ROW(SCPU_R_DUMMY_WRITE_STARTS, EM_RK_VALUE, "dummy_write_starts", "the cycle starts a dummy-write cycle counts for interrupt sampling (a row absent: the engine has none or counts one)"),
    EM_ROW(SCPU_R_STOP_BLOCKED, EM_RK_VALUE, "stop_blocked", "the event kinds that never land while the CPU is stopped"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_HDMA, EM_RK_VALUE, "cut.hdma", "where an HDMA request is seen and when it takes the bus (check points, lag in whole cycles, lock behavior)"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_DMA, EM_RK_VALUE, "cut.dma", "where a general-DMA start is seen and when it takes the bus (check points, lag in whole cycles, lock behavior)"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_REFRESH, EM_RK_VALUE, "cut.refresh", "where the DRAM refresh is seen and where it lands relative to the access in progress"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_IRQ, EM_RK_VALUE, "cut.irq", "where the IRQ is sampled for the instruction's end and whether an idle-IRQ opcode then reads PC (sample point, lock behavior)"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_NMI, EM_RK_VALUE, "cut.nmi", "where the vblank NMI is sampled for the instruction's end and whether an idle-IRQ opcode then reads PC (sample point, lock behavior)"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_NMI_ENABLE, EM_RK_VALUE, "cut.nmi_enable", "the NMI taken after $4200 enables it during vblank: its own sample rule (a row absent: no such rule)"),
    EM_ROW(SCPU_R_INSN_WAI_A, EM_RK_ROWS, "insn.wai_cycles_a", "replacement cycle list of WAI (slot A); a row absent: the shared list stands"),
    EM_ROW(SCPU_R_INSN_WAI_B, EM_RK_ROWS, "insn.wai_cycles_b", "replacement cycle list of WAI (slot B); a row absent: the shared list stands"),
    EM_ROW(SCPU_R_INSN_STP, EM_RK_ROWS, "insn.stp_cycles", "replacement cycle list of STP; a row absent: the shared list stands"),
    EM_ROW(SCPU_R_INSN_IDLE_IRQ_FIRST, EM_RK_ROWS, "insn.idle_irq_first", "an idle-IRQ variant at the first internal cycle of STP and XBA; a row absent: they have none"),
    EM_ROW(SCPU_R_IR_IDLE_AFTER, EM_RK_ROWS, "insn.idle_after", "per opcode: internal cycles right after the opcode fetch"),
    EM_ROW(SCPU_R_IR_IDLE_IRQ, EM_RK_ROWS, "insn.idle_irq", "per opcode: whether the internal cycle reads PC while an interrupt is pending"),
    EM_ROW(SCPU_R_IR_IDLE_END, EM_RK_ROWS, "insn.idle_end", "per opcode: internal cycles after the operation"),
    EM_ROW(SCPU_R_IR_OP_MODE, EM_RK_ROWS, "insn.op_mode", "per opcode: its addressing mode (selects the mode program)"),
    EM_ROW(SCPU_R_IR_OP_RMW, EM_RK_ROWS, "insn.op_rmw", "per opcode: whether it is an 8-bit memory read-modify-write (its internal cycle is the rmw_e_internal row)"),
    EM_ROW(SCPU_R_IR_PROGS, EM_RK_ROWS, "insn.mode_programs", "per addressing mode: the order of accesses and idle cycles up to the target (step kind, condition, address rule, argument)"),
    EM_ROW(SCPU_R_IR_DPX_E_PTR, EM_RK_VALUE, "insn.dpx_e_ptr", "emulation-mode (dp,X): how the two pointer bytes' addresses are formed"),
    EM_ROW(SCPU_R_IR_RMW_E_INTERNAL, EM_RK_VALUE, "insn.rmw_e_internal", "emulation-mode 8-bit read-modify-write: what the cycle between the read and the write is"),
    EM_ROW(SCPU_R_IR_ENTRY_ENDS_WAIT, EM_RK_VALUE, "insn.entry_ends_wait", "whether an interrupt entry itself ends WAI"),
    EM_ROW(SCPU_R_IR_PLB_E_PULL, EM_RK_VALUE, "insn.plb_e_pull", "emulation-mode PLB at S.l == $FF: the address of the pulled byte"),
    EM_ROW(SCPU_R_IR_INT_P + 0, EM_RK_VALUE, "insn.int_p.irq", "emulation-mode IRQ entry: the P byte pushed (and-mask, or-mask)"),
    EM_ROW(SCPU_R_IR_INT_P + 1, EM_RK_VALUE, "insn.int_p.nmi", "emulation-mode NMI entry: the P byte pushed (and-mask, or-mask)"),
    EM_ROW(SCPU_R_IR_INT_P + 2, EM_RK_VALUE, "insn.int_p.brk", "emulation-mode BRK: the P byte pushed (and-mask, or-mask)"),
    EM_ROW(SCPU_R_IR_INT_P + 3, EM_RK_VALUE, "insn.int_p.cop", "emulation-mode COP: the P byte pushed (and-mask, or-mask)"),
    EM_ROW(SCPU_R_NMI_SEEN, EM_RK_VALUE, "nmi_seen", "when the vblank NMI is seen by the CPU's interrupt logic, in clocks from the vblank line's start"),
    EM_ROW(SCPU_R_JOY, EM_RK_ROWS, "joy", "the auto-joypad read: its start grid, the point the pads are taken, the busy flag's length, the register edges and whether it goes through the pads' serial ports"),
    EM_ROW(SCPU_R_READ_SAMPLE, EM_RK_VALUE, "read_sample", "where a timed read (a register, the APU ports, SA-1 space) samples inside its cycle (clocks after the cycle's start, or before its end)"),
    EM_ROW(SCPU_R_RDNMI, EM_RK_VALUE, "rdnmi", "the vblank flag of $4210: when it is set, when the field clears it, and the window in which a read returns it without clearing it"),
    EM_ROW(SCPU_R_POWER_REGS, EM_RK_VALUE, "power_regs", "the S-CPU register contents at power-on (DMA channel bytes, the multiply and divide operands) and the register decode rules ($4213, the unused $43xx bytes)"),
    EM_ROW(SCPU_R_OPEN_BUS, EM_RK_VALUE, "io_reads_keep_mdr", "whether a read of the CPU register range leaves the open bus as it was"),
    EM_ROW(SCPU_R_TIMEUP_KEEP, EM_RK_VALUE, "timeup_keep_len", "the window after the IRQ line's rise in which a $4211 read returns the flag without clearing it"),
    EM_ROW(SCPU_R_WRIO_LATCH, EM_RK_VALUE, "wrio_latch", "whether a $4201 write that takes bit 7 from 1 to 0 latches the PPU counters"),
    EM_ROW(SCPU_R_IRQ_LOCK, EM_RK_VALUE, "irq_lock", "whether a $4200 write locks the interrupt test until the next cycle has run"),
    EM_ROW(SCPU_R_IRQ_SHORT_END, EM_RK_VALUE, "irq_short_end", "an H-IRQ whose match falls past the end of the short line: the line and clock it is matched at, or not at all"),
    EM_ROW(SCPU_R_RESET_ENTRY, EM_RK_ROWS, "reset_entry", "the S-CPU's reset sequence at power-on: the hold, the latency out of reset, the pushes, the register state after it"),
    EM_ROW(SCPU_R_HALTS_IN_CYCLE, EM_RK_VALUE, "halts_in_cycle", "the halt kinds that are part of the CPU cycle they land inside or at whose end they land"),
    EM_ROW(SCPU_R_HALTS_AFTER_SAMPLE, EM_RK_VALUE, "halts_after_sample", "the halt kinds that run at a cycle start after that cycle's interrupt sample"),
    EM_ROW(SCPU_R_SRAM_POWER, EM_RK_VALUE, "sram_power", "the byte cartridge battery RAM holds before a save is loaded"),
    EM_ROW(SCPU_R_RESET_KEEPS_MEMORIES, EM_RK_VALUE, "reset_keeps_memories", "whether a soft reset keeps the PPU's and the APU's memories"),
    { SCPU_R_TIMEUP_SAMPLED, EM_RK_VALUE, "timeup_withdraws_sampled", "whether a read of the IRQ flag in an instruction's last cycle withdraws an interrupt that cycle's start had already sampled",
      "irq_read_sampled", "tests/core/em_cases/irq_read_sampled/golden.dig" },
    { SCPU_R_HALT_AGE_FROM_DUE, EM_RK_VALUE, "halt_age_from_due", "whether a halt request's age (the cycles that must pass before its edge) counts from the request's own time even when a prefix of the instruction's unit was published past that time (the SA-1 wrapper publishes up to an I-RAM access)",
      "halt_age_prefix", "tests/core/em_cases/halt_age_prefix/golden.dig" },
    { SCPU_R_PAD_DPAD_EXCLUSIVE, EM_RK_VALUE, "pad_dpad_exclusive", "whether a standard pad reads two opposite D-pad directions pressed together as both released",
      "pad_dpad", "tests/core/em_cases/pad_dpad/golden.dig" },
  };
  static const EmRowDef dma_rows[] = {
    EM_ROW(DMA_R_NATIVE_GENERAL, EM_RK_ROWS, "dma.native_general", "the S-CPU general DMA's placement rules: where its requests land, nested requests, same-edge requests, the family rules"),
    EM_ROW(DMA_R_NATIVE_HDMA, EM_RK_ROWS, "dma.native_hdma", "the S-CPU HDMA's placement rules: where its requests land, nested requests, same-edge requests"),
    { DMA_R_SETS_MAR, EM_RK_VALUE, "dma.sets_mar", "whether each DMA / HDMA transfer puts its A-bus address on the S-CPU's last-address register, which a coprocessor's ROM conflict test reads",
      "sa1_dma_mar", "tests/core/em_cases/sa1_dma_mar/golden.dig" },
    { DMA_R_PREEMPTS_WAIT_CYCLE, EM_RK_VALUE, "dma.preempts_wait_cycle", "whether a DMA / HDMA halt landing while the S-CPU waits (WAI, STP) rounds its tail to the wait cycle's length instead of the length of the instruction fetch that would come next",
      "dma_wait_cycle", "tests/core/em_cases/dma_wait_cycle/golden.dig" },
  };
  static const EmRowDef refresh_rows[] = {
    EM_ROW(REFRESH_R_BEFORE_DMA, EM_RK_VALUE, "refresh_before_dma", "the order of a refresh and a general DMA that land at the same cycle"),
    EM_ROW(REFRESH_R_BEFORE_WRITE, EM_RK_VALUE, "refresh_before_write", "whether a write's bus access follows a refresh due inside its cycle"),
  };
  static const EmRowDef ppu_rows[] = {
    EM_ROW(PPU_R_INIDISP_OAM_RESET, EM_RK_VALUE, "inidisp_oam_reset", "whether a display-control write with force blank set resets the OAM address"),
    EM_ROW(PPU_R_INTERLACE_LINE, EM_RK_VALUE, "interlace_line", "the line at which the interlace bit a field's length follows is sampled"),
    EM_ROW(PPU_R_ACCESS_RULE, EM_RK_VALUE, "ppu_access_rule", "the OAM and CGRAM address rule while the PPU displays"),
    EM_ROW(PPU_R_POWER_INIDISP, EM_RK_VALUE, "ppu_power_inidisp", "the display-control register at power-on and reset"),
    EM_ROW(PPU_R_HDMA_VRAM_BLOCK, EM_RK_VALUE, "ppu_hdma_vram_block", "whether an HDMA write to the VRAM port is dropped while the display is on, as a CPU write is"),
    EM_ROW(PPU_R_FIELD_POWER, EM_RK_VALUE, "ppu_field_power", "the field flag of the power-on frame"),
    EM_ROW(PPU_R_POWER_OAM_Y, EM_RK_VALUE, "ppu_power_oam_y", "the Y byte a never-written OAM object reads back"),
    EM_ROW(PPU_R_CGRAM_15BIT, EM_RK_VALUE, "ppu_cgram_15bit", "whether CGRAM words are 15 bits (the high byte's top bit is not stored)"),
    EM_ROW(PPU_R_VRAM_READ_GATE, EM_RK_VALUE, "ppu_vram_read_gate", "whether the VRAM read prefetch and buffer reload load zero while the display is on"),
  };
  static const EmRowDef apu_rows[] = {
    EM_ROW(APU_R_F1_DRAIN, EM_RK_VALUE, "apu_f1_drain", "whether the APU's port clear first applies the CPU port writes due by the control register write's cycle"),
    EM_ROW(APU_R_POWER_SP, EM_RK_VALUE, "apu_power_sp", "the SPC700 stack pointer after power-on"),
    EM_ROW(APU_R_POWER_FLG, EM_RK_VALUE, "apu_power_flg", "the DSP's flag register after power-on"),
    EM_ROW(APU_R_POWER_PSW, EM_RK_VALUE, "apu_power_psw", "the SPC700's status word after power-on"),
    EM_ROW(APU_R_TIMER2_QUIRK, EM_RK_VALUE, "apu_timer2_quirk", "which control-register writes reset timer 2's stages"),
    EM_ROW(APU_R_DSP_LEAD, EM_RK_VALUE, "apu_dsp_lead", "whether the DSP has run the clocks of an access's own cycle when the SPC reads or writes a DSP register"),
    EM_ROW(APU_R_ECHO_INT16, EM_RK_VALUE, "apu_echo_int16", "whether each echo volume product is cast to 16 bits before the sum"),
  };
  static const EmRowDef sa1_rows[] = {
    EM_ROW(SA1_R_IRAM_PROTECT, EM_RK_VALUE, "sa1_iram_protect", "whether the I-RAM write-protect registers gate writes"),
    EM_ROW(SA1_R_HCR_AT_READ, EM_RK_VALUE, "sa1_hcr_at_read", "whether the SA-1 timer's counters are latched at the read's cycle inside the instruction or at the instruction's start"),
    { SA1_R_IRQ_POLL_AT_LAST_CYCLE, EM_RK_VALUE, "sa1_irq_poll_at_last_cycle", "whether the SA-1 polls its interrupt conditions at the start of the instruction's last cycle (an S-CPU write landing later waits an instruction) or after the instruction",
      "sa1_irq_poll", "tests/core/em_cases/sa1_irq_poll/golden.dig" },
    { SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, EM_RK_VALUE, "sa1_vector_override_bank0_only", "whether the SA-1's S-CPU NMI / IRQ vector registers replace the vector bytes only in bank $00 or also in the mirror bank $80",
      "sa1_vector_override", "tests/core/em_cases/sa1_vector_override/golden.dig" },
  };
  static const EmModelDev scpu = { EM_DEV_SCPU, scpu_rows, sizeof scpu_rows / sizeof scpu_rows[0] };
  static const EmModelDev dma = { EM_DEV_DMA, dma_rows, sizeof dma_rows / sizeof dma_rows[0] };
  static const EmModelDev refresh = { EM_DEV_REFRESH, refresh_rows, sizeof refresh_rows / sizeof refresh_rows[0] };
  static const EmModelDev ppu = { EM_DEV_PPU, ppu_rows, sizeof ppu_rows / sizeof ppu_rows[0] };
  static const EmModelDev apu = { EM_DEV_APU, apu_rows, sizeof apu_rows / sizeof apu_rows[0] };
  static const EmModelDev sa1 = { EM_DEV_SA1, sa1_rows, sizeof sa1_rows / sizeof sa1_rows[0] };
  switch (d) {
    case EM_DEV_SCPU: return &scpu;
    case EM_DEV_DMA: return &dma;
    case EM_DEV_REFRESH: return &refresh;
    case EM_DEV_PPU: return &ppu;
    case EM_DEV_APU: return &apu;
    case EM_DEV_SA1: return &sa1;
    default: return NULL;
  }
}

/* The header row of `id` in device d's rows, or NULL. */
static inline const EmRowDef *em_model_row(EmDevice d, uint32_t id) {
  const EmModelDev *md = em_model_device(d);
  for (unsigned i = 0; md && i < md->nrows; i++) if (md->rows[i].id == id) return &md->rows[i];
  return NULL;
}

/* The completeness check of an engine unit against the header: every header row exactly once among the unit's OWN rules (a tombstone counts as the row), no rule
 * outside the header, no base. Returns the number of problems (0: complete); each problem is described through `report` (may be NULL) as (what, row id). */
static inline unsigned em_model_check_unit(const DevExecUnit *u, void (*report)(const char *what, uint32_t id, void *ctx), void *ctx) {
  unsigned bad = 0;
  const EmModelDev *md = u ? em_model_device(u->dev) : NULL;
  if (!md) { if (report) report("no header for the unit's device", 0, ctx); return 1; }
  if (u->base) { bad++; if (report) report("the unit has a base: an engine inherits from no other engine", 0, ctx); }
  for (unsigned i = 0; i < md->nrows; i++) {
    unsigned n = 0;
    for (unsigned r = 0; r < u->nrules; r++) n += u->rules[r].id == md->rows[i].id;
    if (n != 1) { bad++; if (report) report(n ? "row given more than once" : "row missing", md->rows[i].id, ctx); }
  }
  for (unsigned r = 0; r < u->nrules; r++) {
    const DevEmRule *x = &u->rules[r];
    const EmRowDef *d = em_model_row(u->dev, x->id);
    if (!d) { bad++; if (report) report("rule not in the header", x->id, ctx); continue; }
    if (x->kind != EM_RK_REMOVED && x->kind != d->kind) { bad++; if (report) report("rule kind differs from the header's", x->id, ctx); }
    if (!x->cite || !*x->cite) { bad++; if (report) report("rule without a citation", x->id, ctx); }
  }
  return bad;
}
#endif

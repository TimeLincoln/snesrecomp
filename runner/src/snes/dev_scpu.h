/* dev_scpu.h: the S-CPU (the 65816 master timeline): behavior rows, cost-table header, entry classes, edge rows, block data (neutral: no value, no engine). */
#ifndef SNES_DEV_SCPU_H
#define SNES_DEV_SCPU_H
#include "dev_spec.h"
#include "cost_scpu.h"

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
       SCPU_R_SRAM_POWER = 0x40d, SCPU_R_RESET_KEEPS_MEMORIES = 0x40e, SCPU_R_TIMEUP_SAMPLED = 0x40f, SCPU_R_HALT_AGE_FROM_DUE = 0x410, SCPU_R_LOROM_LOW_HALF = 0x412, SCPU_R_CHIP_IRQ_AT_SYNC = 0x413, SCPU_R_CART_RAM_HEADER = 0x414, SCPU_R_IRQ_POWER_TIME = 0x415, SCPU_R_IRQ_AFTER_NMI = 0x416, SCPU_R_BEH_END = 0x500 };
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

/* The record rows (no pointers, no padding bytes: they are hashed as bytes). The auto-joypad read: it starts at the first clock at or after the vblank line's start + `from` with
 * clock % grid == phase; the pads are taken at start + sample; $4212 bit 0 is set from the start to start + busy (busy_any: even when the read is disabled); $4218-$421F change at
 * the edges (edges[0] clears them when enabled, every later edge shifts one bit in); serial: the read goes through the pads' serial ports. */
typedef struct EmJoyRec { uint16_t from, grid, phase, sample, busy; uint8_t busy_any, nedges, serial, pad; uint16_t edges[17]; } EmJoyRec;
/* The S-CPU's reset entry: a hold of hold_steps steps (an internal cycle of the cost model when hold_step_clocks is 0, else that many master clocks), then with `entry` the 65816 reset
 * sequence (push_reads: the three pushes are reads with the write suppressed; first_clocks: a partial first cycle), S and P after it. */
typedef struct EmResetRec { uint16_t hold_steps; uint8_t hold_step_clocks, entry, push_reads, first_clocks; uint16_t s_reset; uint8_t p_reset, pad; } EmResetRec;
static const EmRowDef dev_scpu_rows[] = {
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
  { SCPU_R_LOROM_LOW_HALF, EM_RK_VALUE, "lorom_low_half", "whether the ROM of a LoROM board larger than 2 MiB is also decoded in the lower halves ($0000-$7FFF) of banks $40-$7D / $C0-$FF (a mirror of the upper half)",
    "lorom_low_half", "tests/core/em_cases/lorom_low_half/golden.dig" },
  { SCPU_R_CHIP_IRQ_AT_SYNC, EM_RK_VALUE, "chip_irq_at_sync", "whether the S-CPU's poll for a coprocessor's IRQ line (the SA-1's) at its last cycle sees what the chip has made by the S-CPU's last synchronization of it (the end of the latest synchronizing bus step before the last cycle), not by the last cycle's start",
    "sa1_line_sync", "tests/core/em_cases/sa1_line_sync/golden.dig" },
  { SCPU_R_CART_RAM_HEADER, EM_RK_VALUE, "cart_ram_header", "whether the cartridge RAM of a plain board is sized by the header's two RAM-size nibbles ($FFD8 low nibble, else the extended header's $FFBD low nibble when $FFDA is $33), as the reference's cartridge heuristics read them (an unused byte holding $FF gives 256 KiB), not by the loader's own header decode",
    "cart_ram_header", "tests/core/em_cases/cart_ram_header/golden.dig" },
  { SCPU_R_IRQ_POWER_TIME, EM_RK_VALUE, "irq_power_time", "the H-IRQ and V-IRQ compare registers ($4207-$4208 HTIME, $4209-$420A VTIME, 9 bits each) at power-on, packed HTIME | VTIME << 16: an H/V IRQ enabled by $4200 without a write of the compare registers matches against these",
    "irq_power_time", "tests/core/em_cases/irq_power_time/golden.dig" },
  { SCPU_R_IRQ_AFTER_NMI, EM_RK_VALUE, "irq_after_nmi", "whether an IRQ that was wanted and open (I clear) at the same poll that chose an NMI entry stays pending past that entry and is entered right after it, before the first NMI-handler instruction, with I set by the NMI entry (an independent IRQ latch that the NMI entry does not clear); 0: the IRQ is decided with the I flag at the entry, so it waits until the handler's RTI",
    "irq_after_nmi", "tests/core/em_cases/irq_after_nmi/golden.dig" },
};
static const EmModelDev dev_scpu_spec = { EM_DEV_SCPU, dev_scpu_rows, sizeof dev_scpu_rows / sizeof dev_scpu_rows[0], "scpu", EM_DK_CPU, &cost_scpu_spec,
  { EM_SEC_DEFINED, "entry classes: instruction (opcode key with the register-width mode bits), interrupt entries (IRQ, NMI, BRK, COP, reset), wait and stop entries (shape65.h S65_CLS_*)" },
  { EM_SEC_DEFINED, "per cycle boundary of an instruction, the event kinds that may cut there: the cut rows of this header applied over the cycles the behavior produces (shape65_edges_at, shape65.h)" },
  { EM_SEC_DEFINED, "shape key = opcode and mode bits, extras = the seq.extras row, code spaces ROM and RAM, entry key (pc24, E, M, X), edges composed per block by qm_block_compose_edges (qm_unit.h)" } };
#endif

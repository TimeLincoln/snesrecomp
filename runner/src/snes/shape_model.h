/* shape_model: timing models as a registry (architecture.md "Timing models are pluggable").
 *
 * A model is one descriptor: a name, the bus timing rules (data), the cut rules (data: which event kinds may take the bus where, in
 * terms of the cycles of a unit), and the tables generated under them. The switch selects one by name (SNESRECOMP_TIMING_REF, default
 * "bsnes"; unchanged values "bsnes" and "fpga"). A new model is one more descriptor registered with shape_model_register(): the
 * generator, the descriptors and the shared code never name a model. The 65816 tables of a model are built from its descriptor
 * (shape65.h); the instruction cycle lists are shared by every model (they come from interp816 alone), the edges come from the
 * model's cut rules.
 *
 * Cut rules say where an event takes the bus, from the cycles only. Each rule: an event kind, the check points of a cycle at which
 * the event is seen (the end of the cycle; for reads also 4 clocks before the end), whether only a write cycle can raise it, and the
 * lag: the number of whole cycles that run after the cycle that saw the event before it takes the bus (0 = at the check itself). A rule
 * may instead say the event is only taken at the end of the unit (interrupts). */
#ifndef SNES_SHAPE_MODEL_H
#define SNES_SHAPE_MODEL_H
#include <stdint.h>
#include "queue/qm_base.h"
#include "shapes/shape_ref.h"

/* Bus timing as data: the first matching row gives the clocks of one access (slow = MEMSEL 0, fast = MEMSEL 1). Internal cycles take
 * `internal_clocks`. */
typedef struct ShapeBusRule { uint8_t bank_lo, bank_hi; uint16_t adr_lo, adr_hi; uint8_t slow, fast; } ShapeBusRule;

enum {
  SHP_CHK_END = 1,           /* the event is seen at the end of a cycle */
  SHP_CHK_READ_PRE = 2,      /* ... and, for a read cycle, 4 clocks before its end */
  SHP_CHK_WRITE_ONLY = 4,    /* only a write cycle can raise the event (a general DMA is started by a register write) */
  SHP_CHK_UNIT_END = 8,      /* taken only at the end of the unit, seen by the start of the last cycle (interrupts) */
  SHP_LAND_BEFORE_WRITE = 16, /* a landing at the end of a write cycle precedes that write's bus access */
  SHP_CHK_ANY2 = 128,        /* the event takes effect at its own clock, at every 2-clock step inside every cycle (MesenCE: the refresh runs from the master-clock step that reaches its point) */
  SHP_IDLE_READS_PC = 64,    /* with SHP_CHK_UNIT_END: an interrupt of this kind pending at the sample point turns the internal last cycle of a 2-cycle implied opcode into a read of PC (idleIRQ) */
  SHP_CHK_START_BIT = 32      /* the event is seen at ONE point of every cycle: N clocks after the cycle's START (any kind and length); see SHP_CHK_START_PLUS */
};
/* A request visible at clock 0..N-1 of a cycle (clock 0 = the cycle's first) is seen in that cycle; at clock N or later it is seen by the next cycle's
 * check. The row serves due times up to cycle start + N - 1. N rides in the high byte of `checks`. */
#define SHP_CHK_START_PLUS(n) ((uint32_t)(SHP_CHK_START_BIT | ((unsigned)(n) << 8)))
/* SHP_CHK_UNIT_END rules: clocks after the START of the unit's last cycle at which the interrupt's due time is sampled (signed, in the high byte; 0 = at the
 * start, bsnes). An interrupt due at or before it is taken at this unit's end (and, with SHP_IDLE_READS_PC, makes the idleIRQ opcodes read PC). */
#define SHP_SAMPLE(n) ((uint32_t)(((unsigned)(n) & 0xffu) << 8))
/* Interrupt rule kinds (with SHP_CHK_UNIT_END), all data read by shape_policy_edges and qm_unit_interrupt_taken:
 *  SHP_SAMPLE_CYCLES(n)  the sample is the START of the cycle n starts before the last start (n >= 0), not n clocks into it. An NMI whose counter needs k cycle starts (MesenCE SetNmiFlag(k)) is
 *                        taken when k starts at or after its due time fall by the last start: SHP_SAMPLE_CYCLES(k - 1). A cycle that is two starts (ShapeModel.dummy_write_starts) counts twice.
 *  SHP_LOCK_SUPPRESS     a halt that landed at the sampling start (a locking kind: SHP_LOCKS_START on the halt's rule) cancels this sample: an IRQ is not seen at that start (MesenCE IrqLock).
 *  SHP_LOCK_DEFER        ... defers it by one start: the NMI's count completes at the next unlocked start; the rows consider the last SHP_LOCK_WINDOW + 1 starts.
 *  SHP_LOCKS_START       on a HALT kind's rule: a halt of this kind lands at a cycle start and locks it. The event creator sets QM_F_LOCKS_START from it (shape_model_halt_locks). */
#define SHP_SAMPLE_CYCLES(n) (SHP_SAMPLE(n) | 0x10000u)
#define SHP_LOCK_SUPPRESS 0x20000u
#define SHP_LOCK_DEFER 0x40000u
#define SHP_LOCKS_START 0x80000u
#define SHP_LOCK_WINDOW 4
#define SHP_SAMPLE_N(checks) ((int)(int8_t)(((unsigned)(checks) >> 8) & 0xffu))
#define SHP_START_N(checks) (((unsigned)(checks) >> 8) & 0xffu)
typedef struct ShapeCutRule {
  uint8_t event_kind;        /* QmKind */
  uint32_t checks;           /* SHP_CHK_* (SHP_CHK_START_PLUS(n) / SHP_SAMPLE carry n in bits 8..15) and the interrupt kinds below (bits 16..) */
  uint8_t lag;               /* whole cycles that run before the event takes the bus after the cycle that saw it */
  const char *source;        /* "observed" (from interp816) or the citation of the evidence */
} ShapeCutRule;

/* The S-CPU's reset entry (power-on), execution-model data (spec 6.2: the sequence, the latency out of reset, the register state): the run starts with it
 * (core_scpu_reset_entry). A hold of `hold_steps` steps, each one internal cycle of the COST model (hold_step_clocks 0) or a step of `hold_step_clocks`
 * master clocks (a latency of the model: no bus cycle); then, with `entry`, the 65816 reset sequence: read of PC (000000), an internal cycle, three
 * pushes at S in emulation mode (S.l--) written (push_reads 0) or made as reads with the write suppressed (push_reads 1), the vector reads 00FFFC/00FFFD.
 * Every bus and internal cycle's length is the cost model's, except a partial first cycle (`first_clocks`, a divider phase of the model; 0 = full).
 * Without `entry` the PC comes from the vector without a bus cycle. After it: S as the pushes leave it (s_reset - 3, or s_reset), P = p_reset, E = 1,
 * D = DB = PB = 0. */
typedef struct ShapeResetEntry {
  uint16_t hold_steps; uint8_t hold_step_clocks;
  uint8_t entry, push_reads, first_clocks;
  uint16_t s_reset; uint8_t p_reset;
  const char *source;
} ShapeResetEntry;

/* THE RESOLVED VIEW of the execution model's behavior rows (refactor/em-neutral2): ShapeScpuPoints, the reset entry (ShapeModel.reset), halts_in_cycle and halts_after_sample are no data
 * of their own: they are built once, when a built-in model is registered, from the engine's units (em_engines.h: S-CPU, DMA, refresh, PPU, APU, SA-1) whose rows are listed by
 * the neutral header (em_model.h); every value and its citation is a row of the unit. A model registered with its own fields (a test) is the definition of itself.
 *
 * The S-CPU's points in time against the beam, execution-model data (spec 6.2: points and latencies are execution model), read through the run's
 * EXECUTION model (shape65_behavior) by the board, so a mixed pair takes its execution model's points. Moved here from the S-CPU event table
 * (scpu_timing.c, read from the cost model) one row at a time as each is fixed (fix/bsnes-exec); the rest moves in step (b). Every field has its
 * citation. */
/* The auto-joypad read (was SCPU_E_AUTOJOY_BUSY / SCPU_E_AUTOJOY_SAMPLE / SCPU_U_AUTOJOY_READ): it starts at the first clock at or after the vblank line's
 * start + `from` with clock % grid == phase (a clock divider of the model, counted from power-on); the pads are taken at start + sample; $4212 bit 0 is
 * set from the start to start + busy (busy_any: even when $4200 bit 0 was clear at the start, the read then shifting nothing); $4218-$421F change at
 * the edges: edges[0] clears them (enabled), every later edge shifts one bit in (bit 15 of the pad word first). Points (execution model); the bit
 * period inside them is a cost segment and moves to the cost model in step (b). */
typedef struct ShapeAutoJoy {
  uint16_t from, grid, phase, sample, busy;
  uint8_t busy_any, nedges;
  /* serial: the read goes through the pads' serial ports (a device rule): edges[0] latches the pads (their counter to 0, the buttons taken) and clears the
   * registers, every later edge shifts the pad's next serial bit in (its counter + 1; 1 from 16 on), so a $4016/$4017 read during the read takes a bit
   * from it. 0: the read takes the 16 bits at `sample` and leaves the pads' counters at 16 */
  uint8_t serial;
  const uint16_t *edges;
  const char *source;
} ShapeAutoJoy;
typedef struct ShapeScpuPoints {
  int16_t nmi_seen; const char *nmi_seen_source;   /* the vblank NMI is seen by the CPU's interrupt logic at the vblank line's start + nmi_seen (was SCPU_E_NMI_SEEN) */
  ShapeAutoJoy joy;                                /* the auto-joypad read */
  /* a timed read (a register, the APU ports, SA-1 space) samples at its cycle's start + read_sample, or, with read_sample_end, at the start + the
   * cycle's length (the cost model's) - read_sample_end (was SCPU_E_ACCESS_SAMPLE) */
  uint8_t read_sample, read_sample_end; const char *read_sample_source;
  /* $4210 bit 7 (was SCPU_E_RDNMI_SET / SCPU_E_RDNMI_CLEAR_FIELD): a read sampled at or after the vblank line's start + rdnmi_set sees it, until it is read
   * or the field's start + rdnmi_clear; a read inside [vblank line + keep_from, + keep_len) returns it and does not clear it (keep_len 0: none) */
  uint8_t rdnmi_set, rdnmi_clear, rdnmi_keep_from, rdnmi_keep_len; const char *rdnmi_source;
  /* the S-CPU DMA's placement rules (the DmaNative landing, nested and same_edge columns; was the cost model's scpu DMA table rows): [0] general DMA,
   * [1] HDMA. The board composes the cost model's DMA shape (clocks) with these. NULL: the execution model's own scpu DMA table rows (scpu_dma_shapes) */
  const struct DmaNative *dma_native; const char *dma_native_source;
  /* power-on register contents and S-CPU register device rules: every $43xx channel byte = power_dma, WRMPYA = power_wrmpya, WRDIVA = power_wrdiva at
   * power-on; rdio_wrio: $4213 reads the WRIO value ($4201), else open bus; dma_unused_open: $43xC-$43xE read open bus and $43xF is the $43xB register,
   * else all 16 bytes are plain storage */
  uint8_t power_dma, power_wrmpya; uint16_t power_wrdiva; uint8_t rdio_wrio, dma_unused_open; const char *power_source;
  /* the open bus (device rule): io_reads_keep_mdr: an S-CPU read of $4000-$43FF (banks $00-$3F, $80-$BF) leaves the open bus as it was; 0: every read sets it */
  uint8_t io_reads_keep_mdr; const char *open_bus_source;
  /* $4211: a read sampled in [the IRQ line's rise, + timeup_keep_len) returns the flag and does not clear it (0: none) */
  uint8_t timeup_keep_len; const char *timeup_keep_source;
  /* wrio_latch: a $4201 write taking bit 7 from 1 to 0 latches the PPU's counters at the write (as a $2137 latch there); 0: it does not */
  uint8_t wrio_latch; const char *wrio_latch_source;
  /* irq_lock: a $4200 write locks the interrupt test until the next cycle has run: written by an instruction's next-to-last cycle, that instruction
   * takes no interrupt (the ones it would take wait for the next); 0: no lock */
  uint8_t irq_lock; const char *irq_lock_source;
  /* a $4211 read in an instruction's last cycle (bsnes v115 cpu/irq.cpp:63-68, 89-94): 1 = withdraws the pending interrupt even when the cycle's start had sampled it (the board's rule, held for the other engines); 0 = an interrupt due by the cycle's start is kept */
  uint8_t timeup_withdraws_sampled; const char *timeup_withdraws_sampled_source;
  /* a halt request's age counts from its own time even when a prefix of the unit was published past it (bsnes cpu/timing.cpp:76-85,161-193: the S-CPU's cycle sequence alone); 0 = from the prefix's end (QmUnit.age_from_due) */
  uint8_t halt_age_from_due; const char *halt_age_from_due_source;
  /* a standard pad reads two opposite D-pad directions pressed together as both released (bsnes sfc/controller/gamepad/gamepad.cpp:11-30); 0 = as pressed */
  uint8_t pad_dpad_exclusive; const char *pad_dpad_exclusive_source;
  /* the port device's rows (dev_port.h; PortSet in joypad.h reads them): the data-line levels of an empty port, of a pad after its 16 bits, of a pad's second line; live_b: a read with the latch high returns B now */
  uint8_t port_empty_data, port_post_data, port_live_b, port_data2; const char *port_empty_data_source, *port_post_data_source, *port_live_b_source, *port_data2_source;
  /* the ROM of a LoROM board larger than 2 MiB is also read in the lower halves of banks $40-$7D / $C0-$FF (a mirror of the upper half); 0 = unmapped, open bus (bsnes boards.bml LOROM) */
  uint8_t lorom_low_half; const char *lorom_low_half_source;
  uint8_t chip_irq_at_sync; const char *chip_irq_at_sync_source;
  /* the cartridge RAM of a plain board is sized by the header's RAM-size nibbles as bsnes's heuristics read them (super-famicom.cpp ramSize() / expansionRamSize()); 0 = the loader's size */
  uint8_t cart_ram_header; const char *cart_ram_header_source;
  /* $4207-$420A at power-on: htime, vtime (9 bits each) */
  uint16_t power_htime, power_vtime; const char *power_irq_time_source;
  /* irq_after_nmi: an IRQ wanted and open at the poll that chose an NMI entry is entered right after the entry (before the handler's first instruction); 0: it waits for the handler's RTI */
  uint8_t irq_after_nmi; const char *irq_after_nmi_source;
  /* inidisp_oam_reset: a $2100 write (CPU or DMA) on line vdisp while the old value has force blank resets the OAM address to its base; 0: no reset */
  uint8_t inidisp_oam_reset; const char *inidisp_oam_reset_source;
  /* an H-IRQ whose match falls past the end of the 1360-clock line (HTIME 339): matched on line irq_short_end_line (the next) at its start +
   * irq_short_end_due, or (due < 0) not at all (was SCPU_E_IRQ_SHORT_END) */
  int16_t irq_short_end_due; uint16_t irq_short_end_line; const char *irq_short_end_source;
  /* the interlace bit ($2133 bit 0) a field's length and short line follow is sampled as the beam enters line interlace_line (0: at the field's start) */
  uint16_t interlace_line; const char *interlace_line_source;
  /* the PPU's OAM / CGRAM access rule while it displays (the leaf's g_ppu_access_rule): 0 the CPU's addresses (the old runner's leaf: its own MesenCE rule, behind its beam hook),
   * 1 bsnes v115's fast PPU, 2 MesenCE's: a $2138 / $213B read takes the address the PPU is reading (the beam hook answers $2138 / $213B for it) */
  uint8_t ppu_access_rule; const char *ppu_access_rule_source;
  /* INIDISP at power-on and reset (the PPU leaf's inidisp after ppu_reset): bsnes v115 $80 (force blank), the others 0 (the leaf's own) */
  uint8_t ppu_power_inidisp; const char *ppu_power_inidisp_source;
  /* the APU's $F1 port clear: 1 = it first applies the CPU port writes due by the $F1 write's cycle (ApuExecModel.f1_drain); 0 = the leaf's own */
  uint8_t apu_f1_drain; const char *apu_f1_drain_source;
  /* the PPU's VRAM port gate while it displays (the leaf's g_ppu_hdma_vram_block): 1 = an HDMA write to $2118/$2119 is dropped as a CPU write is (the address still advances);
   * 0 = the leaf's own (HDMA writes are exempt) */
  uint8_t ppu_hdma_vram_block; const char *ppu_hdma_vram_block_source;
  /* the $213F bit 7 field flag of the power-on frame (and after a reset): the frame counter's field, which flips at each field's line 0. The leaf's own: 1 (it flips at
   * the power-on line 0 too); bsnes v115: 0 (the counter's field starts 0 and flips at the first vcounter wrap) */
  uint8_t ppu_field_power; const char *ppu_field_power_source;
  uint8_t ppu_obj_over_layer; const char *ppu_obj_over_layer_source;   /* 1: a line with the object layer off on both screens sets no range / time-over flag (bsnes renderObject returns first), 0: every displayed line does */
  uint8_t ppu_obj_over_vblank; const char *ppu_obj_over_vblank_source;   /* $213E bits 6-7 (sprite range / time over): 1: the flags the field's lines set become readable when the V-blank line starts, 0: each line's, as evaluated */
  uint8_t ppu_field_at_sync; const char *ppu_field_at_sync_source;   /* $213F bit 7 read after the start of the field's last line: the next field's flag (the PPU thread finishes the line when synchronized) */
  /* power-on contents (0 = the leaf's own: zero fill). ppu_power_oam_y: the Y byte every never-written OAM object reads back through $2138 (bsnes v115 $FF: objects[n].y - 1 of y = 0);
   * sram_power: the byte cartridge battery RAM holds before a save is loaded; apu_power_sp / apu_power_flg: the SPC700 stack pointer (bsnes $EF) and the DSP FLG register (bsnes $E0)
   * after power-on; reset_keeps_memories: 1 = a soft reset keeps VRAM / CGRAM / OAM and ARAM / DSP RAM (bsnes v115), 0 = the leaf's own (cleared) */
  uint8_t ppu_power_oam_y; const char *ppu_power_oam_y_source;
  uint8_t sram_power; const char *sram_power_source;
  uint8_t apu_power_sp; const char *apu_power_sp_source;
  uint8_t apu_power_flg; const char *apu_power_flg_source;
  uint8_t apu_power_psw; const char *apu_power_psw_source;   /* the SPC700's P after power-on (bsnes $02: Z set) */
  uint8_t reset_keeps_memories; const char *reset_keeps_memories_source;
  /* CGRAM words are 15 bits: 1 = the high byte's bit 7 is not stored (bsnes v115 ppu-fast/io.cpp:439-447), 0 = the leaf's own (stored) */
  uint8_t ppu_cgram_15bit; const char *ppu_cgram_15bit_source;
  /* the PPU's VRAM read side while it displays (the leaf's g_ppu_vram_read_gate): 1 = with the display on and the beam on a visible line the read prefetch ($2116 / $2117 write)
   * and the read buffer's reload ($2139 / $213A) load 0, not the VRAM word; 0 = they load it */
  uint8_t ppu_vram_read_gate; const char *ppu_vram_read_gate_source;
  /* the SA-1's I-RAM write protection (SIWP $2229 for the S-CPU, CIWP $222A for the SA-1; per 256-byte page): 1 = a write to a page whose bit is clear is dropped (MesenCE, the RTL, the leaf's own),
   * 0 = the registers are stored and ignored, every write lands (bsnes v115 sa1/iram.cpp:15-37). The SA-1's own DMA is never subject to it. */
  uint8_t sa1_iram_protect; const char *sa1_iram_protect_source;
  uint8_t sa1_bwram_banks; const char *sa1_bwram_banks_source;   /* the SA-1's own BW-RAM linear window: 1: banks $40-$5F (the leaf's own), 0: banks $40-$4F (bsnes); outside it a read returns the bus value and a write is dropped */
  uint8_t sa1_reset_regs; const char *sa1_reset_regs_source;   /* a release of the SA-1's reset: 1: the CPU's registers are reset (S = $0100, the rest 0, P = $34; the leaf's own), 0: only PC = CRV (bank 0) is set, the registers keep their values (power-on S = $01FF; bsnes) */
  uint8_t sa1_bwram_protect; const char *sa1_bwram_protect_source;   /* 1: BWPA / SWEN / CWEN gate BW-RAM writes (the leaf's own), 0: every write lands (bsnes) */
  /* the SMP's $F1 write and timer 2 (bsnes v115 smp/io.cpp:108): 1 = timer 2's stage 2 and 3 are reset by every $F1 write that is NOT its enable's 0 -> 1 edge (timers 0 and 1 reset on the
   * edge); 0 = every timer is reset on the 0 -> 1 edge only (the leaf's own, MesenCE, the RTL) */
  uint8_t apu_timer2_quirk; const char *apu_timer2_quirk_source;
  /* the S-DSP at an SPC $F3 access (bsnes v115 smp/memory.cpp:12-35, timing.cpp:9-40): the DSP clocks run for the access's own cycle before the register is read or written, so the
   * DSP has run (preceding cycles + this) clocks: 1 = those clocks of the access's own cycle too; 0 = only the preceding cycles' (the leaf's own: MesenCE, the RTL, held) */
  uint8_t apu_dsp_lead; const char *apu_dsp_lead_source;
  /* an SPC access to RAM the S-DSP's echo buffer covers first runs the S-DSP through the access's own cycle (bsnes: every SMP step synchronizes the DSP); 0 = the leaf's own (the DSP runs after the opcode) */
  uint8_t apu_dsp_ram_sync; const char *apu_dsp_ram_sync_source;
  /* the SMP runs on past the S-CPU's clock through its own $F4-$F7 writes and waits only at a port read it cannot answer (bsnes: the SMP thread resumes the S-CPU at a port access whose clock is not behind it, so the
   * writes before it are made, those at or after it are not; a multi-port opcode is seen up to the access); 0 = an opcode with any port access past the S-CPU's clock waits whole (held for the other engines) */
  uint8_t apu_port_write_ahead; const char *apu_port_write_ahead_source;
  /* a refresh and a general DMA that land at the same cycle (bsnes v115 cpu/timing.cpp:52-62, :161-201): 1 = the refresh due inside that cycle runs first (it is part of the cycle, the DMA runs at the
   * next cycle's dmaEdge, after it); 0 = the events run in due order (the DMA first, the refresh inside it; held for the other engines) */
  uint8_t refresh_before_dma; const char *refresh_before_dma_source;
  /* a refresh due inside a write cycle (the cycle's steps run it before the write's bus access: bsnes v115 cpu/timing.cpp:52-62, memory.cpp write()): 1 = the write's access clock follows the refresh
   * (the walk places the QM_EDGE_BEFORE_ACCESS end row); 0 = the end row is not used (held for the other engines) */
  uint8_t refresh_before_write; const char *refresh_before_write_source;
  /* the S-DSP echo output stage (bsnes v115 dsp/SPC_DSP.cpp:683-690): 1 = each volume product is cast to int16 before the sum; 0 = the leaf's own (held for the other engines) */
  uint8_t apu_echo_int16; const char *apu_echo_int16_source;
  /* with wait states selected an SPC bus access lands at the cycle its opcode's accumulated wait cost puts it (bsnes smp/memory.cpp:11-35 wait() before the access); 0 = at its nominal cycle number */
  uint8_t apu_wait_scaled; const char *apu_wait_scaled_source;
  /* the SA-1 timer's HCR / VCR latch ($2302 read): 1 = the counters at the read's cycle inside the instruction (bsnes v115 sa1/io.cpp:44-49); 0 = at the instruction's start (the leaf's own, held) */
  uint8_t sa1_hcr_at_read; const char *sa1_hcr_at_read_source;
  /* the SA-1's interrupt poll (bsnes v115 sa1/sa1.cpp:57-82 lastCycle()): 1 = with the registers as they are at the start of the instruction's last cycle (a write of the S-CPU landing later waits an instruction); 0 = after the instruction (held) */
  uint8_t sa1_irq_poll_at_last_cycle; const char *sa1_irq_poll_at_last_cycle_source;
  /* where the SA-1 stops when the S-CPU catches it up to a time inside an instruction (dev_sa1.h SA1_EDGE_*): 1 = at the last cycle edge at or before the time, the rest of the instruction resumes at the next catch-up (bsnes v115); 0 = at an instruction edge (held) */
  uint8_t sa1_catchup_edge; const char *sa1_catchup_edge_source;
  /* sa1_line_at_poll (dev_sa1.h): 1 = the SA-1's line at the S-CPU instruction's own poll (the SA-1 caught up to it) decides that instruction's idleIRQ variant and I sample (bsnes cpu/irq.cpp lastCycle); 0 = held */
  uint8_t sa1_line_at_poll; const char *sa1_line_at_poll_source;
  uint8_t sa1_vector_override_bank0_only; const char *sa1_vector_override_bank0_only_source;
  /* a DMA / HDMA transfer's A-bus address (bsnes v115 cpu/dma.cpp:97, 152, 162, 166: cpu.r.mar = addressA) is the S-CPU address the SA-1's ROM conflict test reads (sa1/rom.cpp:1-7): 1 = the DMA publishes each byte's
   * address to the SA-1 wrapper; 0 = the DMA entries carry none (held for the other engines) */
  uint8_t dma_sets_mar; const char *dma_sets_mar_source;
  /* a DMA / HDMA halt landing while the S-CPU waits (WAI, STP): 1 = its tail rounds to the wait cycle's length (bsnes cpu/timing.cpp:178-181, clockCount of instructionWait's idle()); 0 = to the instruction fetch at the PC */
  uint8_t dma_preempts_wait_cycle; const char *dma_preempts_wait_cycle_source;
  /* the Super FX's interrupt line (dev_gsu.h): gsu_line_sync 1 = the S-CPU's poll sees it up to the start of the scanline holding the poll (bsnes CPU::scanline synchronizes the chip); gsu_line_at_poll 1 = the line at an instruction's own poll decides its idleIRQ variant and I sample; 0 = not (held for the other engines) */
  uint8_t gsu_line_sync; const char *gsu_line_sync_source;
  uint8_t gsu_line_at_poll; const char *gsu_line_at_poll_source;
  /* the Cx4's interrupt line (dev_cx4.h cx4_line_sync, cx4_line_at_poll): the same two decisions as the Super FX's */
  uint8_t cx4_line_sync; const char *cx4_line_sync_source;
  uint8_t cx4_line_at_poll; const char *cx4_line_at_poll_source;
} ShapeScpuPoints;

typedef struct ShapeModel {
  const char *name;
  /* the S-CPU fields below (bus .. nrules, insn_overrides, dummy_write_starts, stop_clocks, stop_blocked) of a built-in model are the resolved view of its S-CPU cost table and
   * execution-model unit (em_engines.h, filled at registration by shape_models_builtin.c); a model registered with its own fields (a test) is the definition of itself */
  const ShapeBusRule *bus; unsigned nbus; uint8_t internal_clocks;
  const ShapeCutRule *rules; unsigned nrules;
  const char *notes;         /* what this model shares with others and what is not covered */
  const void *built;         /* owned by the table generator (shape65.c): the model's tables, built on first use */
  uint32_t flags;            /* SHM_F_*: data about the model, read by tools and the options list */
  const char *referee;       /* the source the model is checked against ("MesenCE"); NULL: the model's own reference (bsnes / the fpga core) */
  const struct S65Override *insn_overrides; unsigned n_insn_overrides;   /* the model's named differences in the 65816 cycle lists (shape65.h); none: the shared lists */
  uint8_t dummy_write_starts;   /* cycle starts a dummy-write cycle (S65_OVK_DUMMY_WRITE) counts for interrupt sampling (MesenCE: 2); 0 = the model has none or counts one */
  /* The stopped CPU (after STP; the 65816 table's STP_IDLE entry, one step per publication), timing data: */
  uint8_t stop_clocks;          /* the clocks of one stopped step when it is not an internal cycle (MesenCE: 4); 0 = one internal cycle (internal_clocks) */
  uint64_t stop_blocked;        /* QM_EVENT_BIT()s of the event kinds that never land while stopped (MesenCE: HDMA and DMA); 0 = the internal cycle's rows */
  const ShapeResetEntry *reset; /* the S-CPU reset entry (execution model); NULL: none (the run starts at the vector at clock 0) */
  /* Execution model, read through the run's EXECUTION model (shape65_behavior), as the reset entry; not part of the cost tables or their hashes:
   * the QM_EVENT_BIT()s of the halt kinds that are part of the S-CPU cycle they land inside or at whose end they land (the access returns after
   * them: bsnes step(), MesenCE's access Exec). An interrupt sample at that cycle's start does not move for one that lands after it
   * (qm_unit_interrupt_taken), and the reference trace counts it into that cycle's C record. A kind not listed is a stretch before the next
   * cycle (fpga). The event creator sets QM_F_IN_CYCLE from it (shape_model_halt_in_cycle). */
  uint64_t halts_in_cycle;
  const char *halts_in_cycle_source;
  const ShapeScpuPoints *scpu;  /* the S-CPU's beam points (execution model; above); NULL: the S-CPU event table's rows (a model registered without them) */
  /* Execution model: the QM_EVENT_BIT()s of the halt kinds that run at a cycle start AFTER that cycle's interrupt sample (bsnes: lastCycle() precedes the access, the DMA
   * runs in dmaEdge() inside it): an interrupt due inside such a halt is not taken at the sample of the cycle the halt landed at. The event creator sets QM_F_AFTER_SAMPLE. */
  uint64_t halts_after_sample;
  const char *halts_after_sample_source;
} ShapeModel;
/* The model is experimental: built from a third-party emulator's source (user, 2026-12-08), referee = that emulator, not verified against hardware. */
#define SHM_F_EXPERIMENTAL 0x1u

int shape_model_register(ShapeModel *m);          /* 0 on a duplicate name; the model must outlive the registry */
ShapeModel *shape_model_find(const char *name);
unsigned shape_model_count(void);
ShapeModel *shape_model_at(unsigned i);
void shape_model_select(const char *name_or_null); /* explicit selection (tests, hosts); NULL = follow the environment */
/* The one resolver of the three switches (spec 6.2b), all defaulting to bsnes; an unknown value is bsnes:
 *   SNESRECOMP_TIMING_REF  the combined switch (both axes);   SNESRECOMP_EXEC_MODEL  the execution model only;   SNESRECOMP_COST_MODEL  the cost model only.
 * (The old names SNESRECOMP_BEHAVIOR and SNESRECOMP_TIMING are removed, spec 6.10: ignored, with one stderr line when set.)
 * An axis switch, when set, overrides the combined one for its axis. shape_model_select(name) (tests, hosts) sets both axes. */
typedef enum ShapeAxis { SHAPE_AXIS_BEHAVIOR = 0, SHAPE_AXIS_TIMING = 1 } ShapeAxis;
const char *shape_axis_name(ShapeAxis axis);      /* the model name the axis resolves to */
ShapePreset shape_preset_from_env(void);          /* the pair as reference enums (a name other than "fpga" is bsnes); ignores shape_model_select */
ShapeModel *shape_model_current(void);            /* the TIMING axis' model: bus rules, cut rules, tables */
ShapeModel *shape_behavior_current(void);         /* the BEHAVIOR axis' model: its overrides */
void shape_models_register_builtins(void);        /* shape_models_builtin.c: bsnes, fpga, mesence */
ShapeRef shape_model_ref(const ShapeModel *m);    /* the model's reference enum (bsnes 0, fpga 1, mesence 2; any other registered name: bsnes) */
int shape_switch_on(const char *name);            /* an on/off switch read through the same resolver: set, non-empty and not "0" */

/* Does the model turn the last cycle of the idleIRQ opcodes into a read of PC when an interrupt of `kind` is pending (its UNIT_END rule has SHP_IDLE_READS_PC)? */
int shape_model_idle_reads_pc(const ShapeModel *m, QmKind kind);
/* Does a halt of `kind` lock the cycle start it lands at (its rule has SHP_LOCKS_START)? */
int shape_model_halt_after_sample(const ShapeModel *m, QmKind kind);   /* the kind is in m->halts_after_sample (pass the EXECUTION model) */
int shape_model_halt_in_cycle(const ShapeModel *m, QmKind kind);   /* the kind is in m->halts_in_cycle (pass the EXECUTION model) */
int shape_model_halt_locks(const ShapeModel *m, QmKind kind);
/* The S-CPU points of an execution model: its own, or the default model's (bsnes) for a model registered without them. */
const ShapeScpuPoints *shape_model_scpu(const ShapeModel *exec);
uint64_t shape_autojoy_start(const ShapeAutoJoy *j, uint64_t vblank_line_start);

unsigned shape_bus_clocks(const ShapeModel *m, uint32_t addr24, int fast);

/* The generic edge generator: one cycle of a unit, in order (len in master clocks). */
/* starts: cycle starts the cycle counts as for interrupt sampling (0 or 1: one; a dummy write: ShapeModel.dummy_write_starts). */
typedef struct ShapeCyc { uint8_t len, is_read, is_write, member_end, starts; } ShapeCyc;
/* Edge rows of the cycle list under the model's cut rules, sorted, with equal rows merged. Returns the count, or ~0u when `cap` is too
 * small. *length = the body length. */
unsigned shape_policy_edges(const ShapeModel *m, const ShapeCyc *cyc, unsigned n, QmEdge *out, unsigned cap, uint32_t *length);
#endif

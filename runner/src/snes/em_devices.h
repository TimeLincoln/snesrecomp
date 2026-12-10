/* em_devices: the execution-model units of the devices other than the S-CPU (em_scpu.h): DMA, refresh, PPU, APU, SA-1 (refactor/em-neutral2; header rows: em_model.h).
 * Each engine (bsnes, mesence, fpga) is a FULL unit per device: it gives every header row of the device exactly once, with a value and a citation, and has no base. The rows
 * were the fields of ShapeScpuPoints (shape_model.h), moved here unchanged; the resolved view that the board and the devices read (ShapeScpuPoints) is built from these units
 * when the model is registered (shape_models_builtin.c). Header-only, as em_scpu.h. */
#ifndef SNES_EM_DEVICES_H
#define SNES_EM_DEVICES_H
#include <stddef.h>
#include <string.h>
#include "em_frame.h"
#include "em_model.h"
#include "shapes/dma_shape.h"

#define EM_RULE_NONE_N(id, name, cite, note) { (id), EM_RK_REMOVED, 0, NULL, 0, 0, name, cite, note, NULL }
#define EM_DMA_NATIVE(id, recs, i, name, cite, note) { (id), EM_RK_ROWS, 0, &(recs)[i], 1, offsetof(DmaNative, source), name, cite, note, NULL }


/* bsnes v115 DMA placement (execution model). General DMA: an HDMA request lands at the dmaEdge after the set-up step<8> (cpu/dma.cpp:19), after each channel's
 * step<8> (:111) and after each byte (:117), never in the tail; no request age (cpu/timing.cpp:161-193 tests hdmaPending only; the age rule 1 / 16 was the newer
 * tree's hdmaRequested); a refresh at every step end (timing.cpp:53; a byte = two step<4>, dma.cpp:64-69). HDMA nested in a running DMA (dmaEnable() true):
 * no alignment, no tail, hdmaRun's step<8> and the work counted in counter.dma (timing.cpp:172-181, dma.cpp:35-41, Channel::step). same_edge unchanged. */
/* the records are the DmaNative of the rows without their `source` (the row's citation; the record's bytes up to `source` are what a unit hashes) */
static const DmaNative em_dma_native_bsnes[2] = {
  { .landing = { .land = { { DMA_LAND_PART_END, DMA_LAND_SLOT, DMA_LAND_NONE }, { DMA_LAND_STEP, DMA_LAND_STEP, DMA_LAND_STEP } }, .min_age = { { 0, 0, 0 }, { 0, 0, 0 } },
                 .slot_step = 4, .channel_step = 8 },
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
static const DevEmRule em_dma_rules_bsnes[] = {
  EM_DMA_NATIVE(DMA_R_NATIVE_GENERAL, em_dma_native_bsnes, 0, "dma.native_general",
    "bsnes v115 cpu/timing.cpp:53,161-201, cpu/dma.cpp:16-22,64-69,100-123,141-145,172-175",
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

static const DevEmRule em_ppu_rules_bsnes[] = {
  EM_RULE_VALUE(PPU_R_INIDISP_OAM_RESET, 1, "inidisp_oam_reset",
    "bsnes v115 ppu-fast/io.cpp:196-198: INIDISP write with io.displayDisable (the old value) set and cpu.vcounter() == vdisp() calls "
    "oamAddressReset(); refs/bsnes-probes/P31"),
  EM_RULE_VALUE(PPU_R_INTERLACE_LINE, 128, "interlace_line",
    "bsnes v115 ppu/counter/counter-inline.hpp:20-23: time.interlace = ppu.interlace() when vcounter reaches 128; vperiod (+1 when "
    "interlace && !field) and the short line (:55-58) follow it"),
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
  EM_RULE_VALUE(PPU_R_POWER_OAM_Y, 255, "ppu_power_oam_y",
    "bsnes v115 ppu-fast/object.cpp:141 readObject returns objects[n].y - 1 and objects[] power up zero (ppu-fast/ppu.cpp power), so a "
    "never-written object's Y reads $FF"),
  EM_RULE_VALUE(PPU_R_CGRAM_15BIT, 1, "ppu_cgram_15bit",
    "bsnes v115 ppu-fast/io.cpp:439-447, 68-75: the CGRAM high byte is written (data & 0x7f) << 8, words are 15 bits"),
  EM_RULE_VALUE(PPU_R_VRAM_READ_GATE, 1, "ppu_vram_read_gate",
    "bsnes v115 ppu-fast/io.cpp:24-28 readVRAM: !displayDisable && vcounter < vdisp returns 0; the $2116 / $2117 prefetch (:366-376) "
    "and the $2139 / $213A reload (:117-133) call it"),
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
  EM_RULE_VALUE(APU_R_ECHO_INT16, 1, "apu_echo_int16",
    "bsnes v115 dsp/SPC_DSP.cpp:683-690 echo_output: each product is cast to int16 before the sum; inventory APU-14"),
};

static const DevEmRule em_sa1_rules_bsnes[] = {
  EM_RULE_VALUE(SA1_R_IRAM_PROTECT, 0, "sa1_iram_protect",
    "bsnes v115 sa1/iram.cpp:15-37 IRAM::write / writeCPU / writeSA1 store the byte at once; sa1/io.cpp:227 (siwp) and :335 (ciwp) "
    "only store the registers, nothing reads them: every write lands"),
  EM_RULE_VALUE(SA1_R_HCR_AT_READ, 1, "sa1_hcr_at_read",
    "bsnes v115 sa1/io.cpp:44-49 (HCR read latches status.hcounter), sa1/memory.cpp read(): the cycle's step() runs before readIOSA1; "
    "inventory SA1-12"),
  EM_RULE_VALUE(SA1_R_IRQ_POLL_AT_LAST_CYCLE, 1, "sa1_irq_poll_at_last_cycle",
    "bsnes v115 sa1/sa1.cpp:57-82 lastCycle() sets interruptPending from the registers as they are when the instruction's last cycle starts (the wdc65816 instructions call "
    "lastCycle() before the last read / write / idle); sa1.cpp:35-39 main() takes it before the next instruction"),
  EM_RULE_VALUE(SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, 1, "sa1_vector_override_bank0_only",
    "bsnes v115 sa1/rom.cpp:18-26 readCPU() overrides only the translated address $7fea-$7fef ('00:ffe0-ffef'); the bus mask 0x408000 (rom.cpp:16-17) translates banks $80-$bf to $2xxxxx, so a bank $80 read is ROM"),
};

static const DevExecUnit em_dma_unit_bsnes = { EM_DEV_DMA, "bsnes", NULL, em_dma_rules_bsnes, sizeof em_dma_rules_bsnes / sizeof em_dma_rules_bsnes[0], NULL };
static const DevExecUnit em_refresh_unit_bsnes = { EM_DEV_REFRESH, "bsnes", NULL, em_refresh_rules_bsnes, sizeof em_refresh_rules_bsnes / sizeof em_refresh_rules_bsnes[0], NULL };
static const DevExecUnit em_ppu_unit_bsnes = { EM_DEV_PPU, "bsnes", NULL, em_ppu_rules_bsnes, sizeof em_ppu_rules_bsnes / sizeof em_ppu_rules_bsnes[0], NULL };
static const DevExecUnit em_apu_unit_bsnes = { EM_DEV_APU, "bsnes", NULL, em_apu_rules_bsnes, sizeof em_apu_rules_bsnes / sizeof em_apu_rules_bsnes[0], NULL };
static const DevExecUnit em_sa1_unit_bsnes = { EM_DEV_SA1, "bsnes", NULL, em_sa1_rules_bsnes, sizeof em_sa1_rules_bsnes / sizeof em_sa1_rules_bsnes[0], NULL };

/* ---- fpga ---- */
static const DevEmRule em_dma_rules_fpga[] = {
  EM_RULE_NONE_N(DMA_R_NATIVE_GENERAL, "dma.native_general: none",
    "fpga: its own scpu DMA table rows (scpu_dma_shapes.c build_fpga), unchanged",
    "fpga: its own scpu DMA table rows (scpu_dma_shapes.c build_fpga), unchanged"),
  EM_RULE_NONE_N(DMA_R_NATIVE_HDMA, "dma.native_hdma: none",
    "fpga: its own scpu DMA table rows (scpu_dma_shapes.c build_fpga), unchanged",
    "fpga: its own scpu DMA table rows (scpu_dma_shapes.c build_fpga), unchanged"),
  EM_RULE_VALUE(DMA_R_SETS_MAR, 0, "dma.sets_mar",
    "fpga: no DMA address reaches the coprocessor's conflict model (its own conflict model; held)"),
  EM_RULE_VALUE(DMA_R_PREEMPTS_WAIT_CYCLE, 0, "dma.preempts_wait_cycle",
    "fpga: a halt landing in a wait cycle rounds its tail to the instruction fetch at the PC (held; inventory SCPU-15)"),

};

static const DevEmRule em_refresh_rules_fpga[] = {
  EM_RULE_VALUE(REFRESH_R_BEFORE_DMA, 0, "refresh_before_dma",
    "fpga: events in due order; held, not measured for this engine (inventory REF-02)"),
  EM_RULE_VALUE(REFRESH_R_BEFORE_WRITE, 0, "refresh_before_write",
    "fpga: held (not measured for this engine)"),
};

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
  EM_RULE_VALUE(PPU_R_POWER_OAM_Y, 0, "ppu_power_oam_y",
    "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-34)"),
  EM_RULE_VALUE(PPU_R_CGRAM_15BIT, 0, "ppu_cgram_15bit",
    "fpga: the leaf's own (stored); held, the value is not measured for this engine (inventory PPU-38 UNKNOWN)"),
  EM_RULE_VALUE(PPU_R_VRAM_READ_GATE, 1, "ppu_vram_read_gate",
    "fpga: SNES_MiSTer rtl/PPU.vhd:452-458 ($2116 / $2117 prefetch) and :648-663 ($2139 / $213A reload): VRAMDATA_Prefetch loads the "
    "VRAM word only while FORCE_BLANK or IN_VBL, else 0 (the $2116 / $2117 sample is VRAMRD_CNT = 3 later: not modeled)"),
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
  EM_RULE_VALUE(APU_R_DSP_LEAD, 0, "apu_dsp_lead",
    "fpga: the leaf's own (the S-DSP runs through the cycles before the access's own); held, not measured for this engine (inventory "
    "APU-14)"),
  EM_RULE_VALUE(APU_R_ECHO_INT16, 0, "apu_echo_int16",
    "fpga: held (the leaf's own: no cast)"),
};

static const DevEmRule em_sa1_rules_fpga[] = {
  EM_RULE_VALUE(SA1_R_IRAM_PROTECT, 1, "sa1_iram_protect",
    "fpga: SNES_MiSTer rtl/SA1.vhd:629-630 gates the I-RAM write by the write-protect bit of its 256-byte page (the leaf's rule, held)"),
  EM_RULE_VALUE(SA1_R_HCR_AT_READ, 0, "sa1_hcr_at_read",
    "fpga: held (no SA-1 measurement)"),
  EM_RULE_VALUE(SA1_R_IRQ_POLL_AT_LAST_CYCLE, 0, "sa1_irq_poll_at_last_cycle",
    "fpga: held (the poll after the instruction, with the registers its writes left)"),
  EM_RULE_VALUE(SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, 0, "sa1_vector_override_bank0_only",
    "fpga: held (banks $00 and $80 both)"),
};

static const DevExecUnit em_dma_unit_fpga = { EM_DEV_DMA, "fpga", NULL, em_dma_rules_fpga, sizeof em_dma_rules_fpga / sizeof em_dma_rules_fpga[0], NULL };
static const DevExecUnit em_refresh_unit_fpga = { EM_DEV_REFRESH, "fpga", NULL, em_refresh_rules_fpga, sizeof em_refresh_rules_fpga / sizeof em_refresh_rules_fpga[0], NULL };
static const DevExecUnit em_ppu_unit_fpga = { EM_DEV_PPU, "fpga", NULL, em_ppu_rules_fpga, sizeof em_ppu_rules_fpga / sizeof em_ppu_rules_fpga[0], NULL };
static const DevExecUnit em_apu_unit_fpga = { EM_DEV_APU, "fpga", NULL, em_apu_rules_fpga, sizeof em_apu_rules_fpga / sizeof em_apu_rules_fpga[0], NULL };
static const DevExecUnit em_sa1_unit_fpga = { EM_DEV_SA1, "fpga", NULL, em_sa1_rules_fpga, sizeof em_sa1_rules_fpga / sizeof em_sa1_rules_fpga[0], NULL };

/* ---- mesence ---- */
static const DevEmRule em_dma_rules_mesence[] = {
  EM_RULE_NONE_N(DMA_R_NATIVE_GENERAL, "dma.native_general: none",
    "mesence: its own scpu DMA table rows (scpu_dma_shapes.c build_mesence), unchanged",
    "mesence: its own scpu DMA table rows (scpu_dma_shapes.c build_mesence), unchanged"),
  EM_RULE_NONE_N(DMA_R_NATIVE_HDMA, "dma.native_hdma: none",
    "mesence: its own scpu DMA table rows (scpu_dma_shapes.c build_mesence), unchanged",
    "mesence: its own scpu DMA table rows (scpu_dma_shapes.c build_mesence), unchanged"),
  EM_RULE_VALUE(DMA_R_SETS_MAR, 0, "dma.sets_mar",
    "mesence: no DMA address reaches the coprocessor's conflict model (its own conflict model; held)"),
  EM_RULE_VALUE(DMA_R_PREEMPTS_WAIT_CYCLE, 0, "dma.preempts_wait_cycle",
    "mesence: a halt landing in a wait cycle rounds its tail to the instruction fetch at the PC (held; inventory SCPU-15)"),

};

static const DevEmRule em_refresh_rules_mesence[] = {
  EM_RULE_VALUE(REFRESH_R_BEFORE_DMA, 0, "refresh_before_dma",
    "mesence: events in due order; held (the board already lands the refresh first here: tests/core/dma_refresh_order_test.c)"),
  EM_RULE_VALUE(REFRESH_R_BEFORE_WRITE, 0, "refresh_before_write",
    "mesence: held (the walk does not use the end row for MesenCE)"),
};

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
  EM_RULE_VALUE(PPU_R_POWER_OAM_Y, 0, "ppu_power_oam_y",
    "mesence: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-34)"),
  EM_RULE_VALUE(PPU_R_CGRAM_15BIT, 0, "ppu_cgram_15bit",
    "mesence: the leaf's own (stored); held, MesenCE does not store bit 15 either (SnesPpu.cpp:2216-2241) but fpga is unknown, so not "
    "a shared change (inventory PPU-38)"),
  EM_RULE_VALUE(PPU_R_VRAM_READ_GATE, 1, "ppu_vram_read_gate",
    "mesence: MesenCE SnesPpu.cpp:1737-1744 CanAccessVram, :1795-1800 UpdateVramReadBuffer ($2116 / $2117 :2145-2157 and $2139 / $213A "
    ":1860-1882 call it): the buffer loads 0 unless V-blank or forced blank"),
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
  EM_RULE_VALUE(APU_R_DSP_LEAD, 0, "apu_dsp_lead",
    "mesence: the leaf's own (the S-DSP runs through the cycles before the access's own); held, not taken from MesenCE for this row "
    "(inventory APU-14)"),
  EM_RULE_VALUE(APU_R_ECHO_INT16, 0, "apu_echo_int16",
    "mesence: held (the leaf's own: no cast)"),
};

static const DevEmRule em_sa1_rules_mesence[] = {
  EM_RULE_VALUE(SA1_R_IRAM_PROTECT, 1, "sa1_iram_protect",
    "mesence: MesenCE Sa1.cpp:34-35,174,299,358 (SIWP / CIWP, cleared on a CCNT reset) and the I-RAM handlers: a write to a protected "
    "page is dropped (the leaf's rule, held)"),
  EM_RULE_VALUE(SA1_R_HCR_AT_READ, 0, "sa1_hcr_at_read",
    "mesence: held (the counters of the instruction's start, the leaf's own)"),
  EM_RULE_VALUE(SA1_R_IRQ_POLL_AT_LAST_CYCLE, 0, "sa1_irq_poll_at_last_cycle",
    "mesence: held (the poll after the instruction, with the registers its writes left)"),
  EM_RULE_VALUE(SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, 0, "sa1_vector_override_bank0_only",
    "mesence: held (banks $00 and $80 both)"),
};

static const DevExecUnit em_dma_unit_mesence = { EM_DEV_DMA, "mesence", NULL, em_dma_rules_mesence, sizeof em_dma_rules_mesence / sizeof em_dma_rules_mesence[0], NULL };
static const DevExecUnit em_refresh_unit_mesence = { EM_DEV_REFRESH, "mesence", NULL, em_refresh_rules_mesence, sizeof em_refresh_rules_mesence / sizeof em_refresh_rules_mesence[0], NULL };
static const DevExecUnit em_ppu_unit_mesence = { EM_DEV_PPU, "mesence", NULL, em_ppu_rules_mesence, sizeof em_ppu_rules_mesence / sizeof em_ppu_rules_mesence[0], NULL };
static const DevExecUnit em_apu_unit_mesence = { EM_DEV_APU, "mesence", NULL, em_apu_rules_mesence, sizeof em_apu_rules_mesence / sizeof em_apu_rules_mesence[0], NULL };
static const DevExecUnit em_sa1_unit_mesence = { EM_DEV_SA1, "mesence", NULL, em_sa1_rules_mesence, sizeof em_sa1_rules_mesence / sizeof em_sa1_rules_mesence[0], NULL };

/* The unit of a built-in engine for a device with behavior rows (NULL for any other device or name: a model registered with its own fields, e.g. by a test, has no rows here;
 * the S-CPU's units are em_scpu_unit_for). */
static inline const DevExecUnit *em_dev_unit_for(EmDevice d, const char *name) {
  const int e = !strcmp(name, "bsnes") ? 0 : !strcmp(name, "fpga") ? 1 : !strcmp(name, "mesence") ? 2 : -1;
  if (e < 0) return NULL;
  switch (d) {
    case EM_DEV_DMA: { static const DevExecUnit *const u[3] = { &em_dma_unit_bsnes, &em_dma_unit_fpga, &em_dma_unit_mesence }; return u[e]; }
    case EM_DEV_REFRESH: { static const DevExecUnit *const u[3] = { &em_refresh_unit_bsnes, &em_refresh_unit_fpga, &em_refresh_unit_mesence }; return u[e]; }
    case EM_DEV_PPU: { static const DevExecUnit *const u[3] = { &em_ppu_unit_bsnes, &em_ppu_unit_fpga, &em_ppu_unit_mesence }; return u[e]; }
    case EM_DEV_APU: { static const DevExecUnit *const u[3] = { &em_apu_unit_bsnes, &em_apu_unit_fpga, &em_apu_unit_mesence }; return u[e]; }
    case EM_DEV_SA1: { static const DevExecUnit *const u[3] = { &em_sa1_unit_bsnes, &em_sa1_unit_fpga, &em_sa1_unit_mesence }; return u[e]; }
    default: return NULL;
  }
}
#endif

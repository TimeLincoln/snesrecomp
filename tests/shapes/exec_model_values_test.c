/* The execution models' VALUES against their references: one check per model (bsnes, mesence, fpga). Each row names a field of the model's
 * execution-model points (a row of the engine's unit: the engine headers em_bsnes.h, em_mesence.h, em_fpga.h; the values are read from the unit's rules), the value its reference gives and the citation: bsnes = bsnes v115
 * (~/Projects/reference/bsnes-v115, file:line), mesence = MesenCE (file:line), fpga = the fpga core's facts / bench results. A row marked HELD is a
 * value kept unchanged from the core's rule before it moved to the execution model (no reference value has been taken for that model yet: the
 * model's own change is held for its branch); it is still compared, so a change to it is seen.
 * The MECHANICS (that the engine applies each value, in every execution x cost pair) are tested elsewhere (tests/core/bsnes_exec_test.c,
 * tests/core/apu_test.c f1clear), with the values read from the model, not from here.
 * Usage: exec_model_values_test [VALUES]: VALUES (optional) is a file of "model field value" lines that replace the model's values before the
 * comparison (to show the check against another build's values, e.g. those in effect at an earlier commit). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape_model.h"
#include "em_engines.h"
#include "em_engines.h"
#include "shapes/dma_shape.h"
#include "shapes/apu_timing.h"
#include "../queue/qm_base.h"

/* A row of the engine's unit, read through the unit itself (not through the resolved view the board reads): the unit's own rule of `id` (a value, or the record of a rows rule), NULL for a tombstone. */
static const DevEmRule *unit_rule(const char *model, EmDevice dev, uint32_t id) {
  const DevExecUnit *u = dev == EM_DEV_SCPU ? em_scpu_unit_for(model) : em_dev_unit_for(dev, model);
  const DevEmRule *r;
  return u && emr_unit_find(u, id, &r, NULL) ? r : NULL;
}
/* the field's value in model m, read from the unit's rows (the resolved view is checked against them in em_model_test) */
static long field(const char *model, const char *f) {
  const ShapeModel *m = shape_model_find(model);
  if (!strncmp(f, "insn.", 5)) {   /* the S-CPU unit's instruction-behavior switches (insn_rules.h), resolved over the base */
    InsnRules r;
    if (!em_scpu_insn_rules(em_scpu_unit_for(model), &r)) return -999;
    if (!strcmp(f, "insn.plb_e_pull")) return r.plb_e_pull;
    return -999;
  }
  if (!strncmp(f, "apu.", 4)) {   /* the APU event rows (apu_timing.c) of the model's reference */
    const DevTable *t = apu_event_table((DevRef)shape_ref_parse(model, SHAPE_REF_BSNES));
    if (!strcmp(f, "apu.timer01_first_tick")) return dev_entry(t, APU_E_TIMER01_FIRST_TICK)->due;
    if (!strcmp(f, "apu.timer2_first_tick")) return dev_entry(t, APU_E_TIMER2_FIRST_TICK)->due;
    return -999;
  }
  if (!strncmp(f, "dma.", 4)) {
    const int h = !strncmp(f, "dma.hdma.", 9);
    const DevEmRule *ur = unit_rule(model, EM_DEV_DMA, h ? DMA_R_NATIVE_HDMA : DMA_R_NATIVE_GENERAL);
    const DmaNative *n = ur ? (const DmaNative *)ur->rows : NULL;   /* the unit's record: the DmaNative up to its source */
    if (!n) return -999;   /* every engine gives both placement rows (em-neutral3b: the fpga and mesence rules moved from the DMA shape table into their units) */
    const char *g = f + (h ? 9 : 12);
    if (!strcmp(g, "hdma_age_slots")) return n->landing.min_age[DMA_LK_HDMA][DMA_PART_SLOTS];
    if (!strcmp(g, "hdma_age_setup")) return n->landing.min_age[DMA_LK_HDMA][DMA_PART_SETUP];
    if (!strcmp(g, "nested_align")) return n->nested.align_grid;
    if (!strcmp(g, "nested_tail")) return n->nested.tail;
    if (!strcmp(g, "shared_delay")) return n->same_edge.shared_delay;
    if (!h && !strncmp(g, "family.", 7) && n->family.defined) {   /* the DMA family rules (D12, D14, D16): the general row's */
      const DmaFamily *fa = &n->family; const char *q = g + 7;
      if (!strcmp(q, "cancel_init")) return fa->cancel_init;
      if (!strcmp(q, "cancel_line")) return fa->cancel_line;
      if (!strcmp(q, "keep_one_byte")) return fa->keep_one_byte;
      if (!strcmp(q, "das_residue")) return fa->das_residue;
      if (!strcmp(q, "cut_hdma_tail")) return fa->cut_hdma_tail;
      if (!strcmp(q, "empty_halts")) return fa->empty_halts;
      if (!strcmp(q, "join")) return fa->join;
      if (!strcmp(q, "join_lead")) return fa->join_lead;
      if (!strcmp(q, "carried_counter")) return fa->carried_counter;
      if (!strcmp(q, "stale_accept")) return fa->stale_accept;
    }
    return -999;
  }
  if (!strncmp(f, "halt_after_sample.", 18)) {
    const DevEmRule *r = unit_rule(model, EM_DEV_SCPU, SCPU_R_HALTS_AFTER_SAMPLE);
    const QmKind k = !strcmp(f, "halt_after_sample.dma") ? QM_EVENT_HALT_DMA : !strcmp(f, "halt_after_sample.hdma") ? QM_EVENT_HALT_HDMA : (QmKind)0;
    return r && k ? ((uint64_t)r->value & QM_EVENT_BIT(k)) != 0 : -999;
  }
  if (!strncmp(f, "joy.", 4)) {
    const DevEmRule *r = unit_rule(model, EM_DEV_SCPU, SCPU_R_JOY);
    const EmJoyRec *j = r ? r->rows : NULL;
    if (!j) return -999;
    if (!strncmp(f, "joy.edges[", 10)) { const unsigned i = (unsigned)atoi(f + 10); return i < j->nedges ? (long)j->edges[i] : -1; }
    if (!strcmp(f, "joy.from")) return j->from;
    if (!strcmp(f, "joy.grid")) return j->grid;
    if (!strcmp(f, "joy.phase")) return j->phase;
    if (!strcmp(f, "joy.sample")) return j->sample;
    if (!strcmp(f, "joy.busy")) return j->busy;
    if (!strcmp(f, "joy.busy_any")) return j->busy_any;
    if (!strcmp(f, "joy.nedges")) return j->nedges;
    if (!strcmp(f, "joy.serial")) return j->serial;
    return -999;
  }
  if (!strcmp(f, "irq_after_nmi")) {   /* fpga and mesence have no such rule (a tombstone): the entry decides an IRQ with I at the entry, 0 */
    const DevEmRule *r = unit_rule(model, EM_DEV_SCPU, SCPU_R_IRQ_AFTER_NMI);
    return r && r->kind == EM_RK_VALUE ? (long)r->value : 0;
  }
  /* the scalar rows: field -> (device, row id, byte shift, width in bytes, signed) */
  static const struct { const char *name; EmDevice dev; uint32_t id; unsigned shift, bytes; int sign; } sc[] = {
    { "nmi_seen", EM_DEV_SCPU, SCPU_R_NMI_SEEN, 0, 2, 1 },
    { "read_sample", EM_DEV_SCPU, SCPU_R_READ_SAMPLE, 0, 1, 0 }, { "read_sample_end", EM_DEV_SCPU, SCPU_R_READ_SAMPLE, 8, 1, 0 },
    { "rdnmi_set", EM_DEV_SCPU, SCPU_R_RDNMI, 0, 1, 0 }, { "rdnmi_clear", EM_DEV_SCPU, SCPU_R_RDNMI, 8, 1, 0 }, { "rdnmi_keep_from", EM_DEV_SCPU, SCPU_R_RDNMI, 16, 1, 0 }, { "rdnmi_keep_len", EM_DEV_SCPU, SCPU_R_RDNMI, 24, 1, 0 },
    { "power_dma", EM_DEV_SCPU, SCPU_R_POWER_REGS, 0, 1, 0 }, { "power_wrmpya", EM_DEV_SCPU, SCPU_R_POWER_REGS, 8, 1, 0 }, { "power_wrdiva", EM_DEV_SCPU, SCPU_R_POWER_REGS, 16, 2, 0 },
    { "rdio_wrio", EM_DEV_SCPU, SCPU_R_POWER_REGS, 32, 1, 0 }, { "dma_unused_open", EM_DEV_SCPU, SCPU_R_POWER_REGS, 40, 1, 0 },
    { "io_reads_keep_mdr", EM_DEV_SCPU, SCPU_R_OPEN_BUS, 0, 1, 0 }, { "timeup_keep_len", EM_DEV_SCPU, SCPU_R_TIMEUP_KEEP, 0, 1, 0 }, { "wrio_latch", EM_DEV_SCPU, SCPU_R_WRIO_LATCH, 0, 1, 0 },
    { "irq_lock", EM_DEV_SCPU, SCPU_R_IRQ_LOCK, 0, 1, 0 }, { "irq_short_end_due", EM_DEV_SCPU, SCPU_R_IRQ_SHORT_END, 0, 2, 1 }, { "irq_short_end_line", EM_DEV_SCPU, SCPU_R_IRQ_SHORT_END, 16, 2, 0 },
    { "sram_power", EM_DEV_SCPU, SCPU_R_SRAM_POWER, 0, 1, 0 }, { "reset_keeps_memories", EM_DEV_SCPU, SCPU_R_RESET_KEEPS_MEMORIES, 0, 1, 0 }, { "timeup_withdraws_sampled", EM_DEV_SCPU, SCPU_R_TIMEUP_SAMPLED, 0, 1, 0 }, { "halt_age_from_due", EM_DEV_SCPU, SCPU_R_HALT_AGE_FROM_DUE, 0, 1, 0 }, { "pad_dpad_exclusive", EM_DEV_PORT, PORT_R_PAD_DPAD_EXCLUSIVE, 0, 1, 0 }, { "empty_data", EM_DEV_PORT, PORT_R_EMPTY_DATA, 0, 1, 0 }, { "post_data", EM_DEV_PORT, PORT_R_POST_DATA, 0, 1, 0 }, { "live_b", EM_DEV_PORT, PORT_R_LIVE_B, 0, 1, 0 }, { "data2", EM_DEV_PORT, PORT_R_DATA2, 0, 1, 0 }, { "lorom_low_half", EM_DEV_SCPU, SCPU_R_LOROM_LOW_HALF, 0, 1, 0 }, { "cart_ram_header", EM_DEV_SCPU, SCPU_R_CART_RAM_HEADER, 0, 1, 0 }, { "chip_irq_at_sync", EM_DEV_SCPU, SCPU_R_CHIP_IRQ_AT_SYNC, 0, 1, 0 }, { "halt_age_from_due", EM_DEV_SCPU, SCPU_R_HALT_AGE_FROM_DUE, 0, 1, 0 },
    { "dma_sets_mar", EM_DEV_DMA, DMA_R_SETS_MAR, 0, 1, 0 }, { "dma_preempts_wait_cycle", EM_DEV_DMA, DMA_R_PREEMPTS_WAIT_CYCLE, 0, 1, 0 }, { "refresh_before_dma", EM_DEV_REFRESH, REFRESH_R_BEFORE_DMA, 0, 1, 0 }, { "refresh_before_write", EM_DEV_REFRESH, REFRESH_R_BEFORE_WRITE, 0, 1, 0 },
    { "inidisp_oam_reset", EM_DEV_PPU, PPU_R_INIDISP_OAM_RESET, 0, 1, 0 }, { "interlace_line", EM_DEV_PPU, PPU_R_INTERLACE_LINE, 0, 2, 0 }, { "ppu_access_rule", EM_DEV_PPU, PPU_R_ACCESS_RULE, 0, 1, 0 },
    { "ppu_power_inidisp", EM_DEV_PPU, PPU_R_POWER_INIDISP, 0, 1, 0 }, { "ppu_hdma_vram_block", EM_DEV_PPU, PPU_R_HDMA_VRAM_BLOCK, 0, 1, 0 }, { "ppu_field_power", EM_DEV_PPU, PPU_R_FIELD_POWER, 0, 1, 0 },
    { "ppu_power_oam_y", EM_DEV_PPU, PPU_R_POWER_OAM_Y, 0, 1, 0 }, { "ppu_cgram_15bit", EM_DEV_PPU, PPU_R_CGRAM_15BIT, 0, 1, 0 }, { "ppu_vram_read_gate", EM_DEV_PPU, PPU_R_VRAM_READ_GATE, 0, 1, 0 },
    { "apu_f1_drain", EM_DEV_APU, APU_R_F1_DRAIN, 0, 1, 0 }, { "apu_power_sp", EM_DEV_APU, APU_R_POWER_SP, 0, 1, 0 }, { "apu_power_flg", EM_DEV_APU, APU_R_POWER_FLG, 0, 1, 0 },
    { "apu_power_psw", EM_DEV_APU, APU_R_POWER_PSW, 0, 1, 0 }, { "apu_timer2_quirk", EM_DEV_APU, APU_R_TIMER2_QUIRK, 0, 1, 0 }, { "apu_dsp_lead", EM_DEV_APU, APU_R_DSP_LEAD, 0, 1, 0 },
    { "apu_echo_int16", EM_DEV_APU, APU_R_ECHO_INT16, 0, 1, 0 }, { "apu_wait_scaled", EM_DEV_APU, APU_R_WAIT_SCALED, 0, 1, 0 }, { "apu_dsp_ram_sync", EM_DEV_APU, APU_R_DSP_RAM_SYNC, 0, 1, 0 }, { "apu_port_write_ahead", EM_DEV_APU, APU_R_PORT_WRITE_AHEAD, 0, 1, 0 }, { "ppu_field_at_sync", EM_DEV_PPU, PPU_R_FIELD_AT_SYNC, 0, 1, 0 }, { "ppu_obj_over_vblank", EM_DEV_PPU, PPU_R_OBJ_OVER_VBLANK, 0, 1, 0 }, { "ppu_obj_over_layer", EM_DEV_PPU, PPU_R_OBJ_OVER_LAYER, 0, 1, 0 }, { "sa1_bwram_protect", EM_DEV_SA1, SA1_R_BWRAM_PROTECT, 0, 1, 0 }, { "sa1_reset_regs", EM_DEV_SA1, SA1_R_RESET_REGS, 0, 1, 0 }, { "sa1_bwram_banks", EM_DEV_SA1, SA1_R_BWRAM_BANKS, 0, 1, 0 }, { "sa1_iram_protect", EM_DEV_SA1, SA1_R_IRAM_PROTECT, 0, 1, 0 }, { "sa1_hcr_at_read", EM_DEV_SA1, SA1_R_HCR_AT_READ, 0, 1, 0 }, { "sa1_irq_poll_at_last_cycle", EM_DEV_SA1, SA1_R_IRQ_POLL_AT_LAST_CYCLE, 0, 1, 0 }, { "sa1_vector_override_bank0_only", EM_DEV_SA1, SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, 0, 1, 0 }, { "sa1_catchup_edge", EM_DEV_SA1, SA1_R_CATCHUP_EDGE, 0, 1, 0 }, { "sa1_line_at_poll", EM_DEV_SA1, SA1_R_LINE_AT_POLL, 0, 1, 0 },
  };
  (void)m;
  for (unsigned i = 0; i < sizeof sc / sizeof sc[0]; i++) {
    if (strcmp(f, sc[i].name)) continue;
    const DevEmRule *r = unit_rule(model, sc[i].dev, sc[i].id);
    if (!r || r->kind != EM_RK_VALUE) return -999;
    const uint64_t v = ((uint64_t)r->value >> sc[i].shift) & (sc[i].bytes == 1 ? 0xffull : 0xffffull);
    return sc[i].sign ? (long)(int16_t)v : (long)v;
  }
  return -999;
}

typedef struct Row { const char *field; long value; const char *cite; } Row;
#define HELD "HELD (the core's rule before the move, unchanged)"

static const Row k_bsnes[] = {
  { "empty_data", 0, "controller/controller.cpp:41 ControllerPort::connect(None) builds the base Controller, controller.hpp:20 data() returns 0 (DEV-01; case port_none)" },
  { "post_data", 1, "controller/gamepad/gamepad.cpp:7 `if(counter >= 16) return 1` (case port_post16)" },
  { "live_b", 1, "controller/gamepad/gamepad.cpp:8 latched == 1 returns inputPoll(B) now (case port_live_b)" },
  { "data2", 0, "controller/gamepad/gamepad.cpp:6 data() returns bit 0 only; cpu/timing.cpp:231-237 shifts bit 1 into joy3 / joy4 (case port_data2)" },
  { "insn.plb_e_pull", 0, "bsnes v115 wdc65816/instructions-other.cpp:205-211 instructionPullB (B = pull()), memory.cpp:34-37 pull(): in emulation mode S.l++ with S.h kept, then read(S.w): WRAP_PAGE1, the byte at $0100 when S.l == $FF (SCPU-36)" },
  { "nmi_seen", 6, "cpu/timing.cpp:11-16 (polls at hc 2 mod 4), cpu/irq.cpp:7-17 nmiPoll (hc 2 raises nmiLine/nmiHold, hc 6 sets nmiTransition), :89-94 lastCycle" },
  { "joy.from", 0, "cpu/timing.cpp:6-9,15 joypadEdge at every counter.cpu multiple of 256, :204-246 on lines >= vdisp" },
  { "joy.grid", 256, "cpu/timing.cpp:6-9 (counter.cpu & 255) == 0" },
  { "joy.phase", 0, "cpu/timing.cpp:6-9 (from power-on, cpu.cpp:111)" },
  { "joy.sample", 0, "cpu/timing.cpp:249-252 latch(1), latch(0) at counter 0" },
  { "joy.busy", 4096, "cpu/timing.cpp:246 autoJoypadActive = counter <= 15: 16 edges x 256" },
  { "joy.busy_any", 1, "cpu/timing.cpp:246 (whatever the enable)" },
  { "joy.nedges", 17, "cpu/timing.cpp:249-270 (a clear and 16 bits)" },
  { "joy.serial", 1, "cpu/timing.cpp:249-270 controllerPort->data(); controller/gamepad/gamepad.cpp latch(), data()" },
  { "joy.edges[0]", 0, "cpu/timing.cpp:249-252 (clear at counter 0)" }, { "joy.edges[1]", 0, "cpu/timing.cpp:253-270 (bit at counter 0)" },
  { "joy.edges[2]", 256, "cpu/timing.cpp:253-270" }, { "joy.edges[16]", 3840, "cpu/timing.cpp:253-270 (counter 15)" },
  { "read_sample_end", 4, "cpu/memory.cpp:9-46 read(): step(len - 4), bus.read, step(4)" },
  { "rdnmi_set", 2, "cpu/irq.cpp:7-17 nmiPoll at hc 2 of line vdisp" },
  { "rdnmi_clear", 2, "cpu/irq.cpp:13-16 (vcounter(2) < vdisp at hc 2 of line 0)" },
  { "rdnmi_keep_from", 2, "cpu/irq.cpp:53-59 rdnmi() keeps nmiLine while nmiHold (hc 2..5)" },
  { "rdnmi_keep_len", 4, "cpu/irq.cpp:7-11 nmiHold lowered at the next poll (hc 6)" },
  { "dma.general.hdma_age_slots", 0, "cpu/timing.cpp:161-193 dmaEdge tests hdmaPending only (no request age)" },
  { "dma.hdma.nested_align", 0, "cpu/timing.cpp:172-181 (dmaEnable(): no alignment), cpu/dma.cpp:35-41" },
  { "dma.hdma.nested_tail", 0, "cpu/timing.cpp:172-181 (no tail while a DMA is enabled)" },
  { "dma.general.family.cancel_init", 1, "cpu/dma.cpp:141-145 hdmaSetup: dmaEnable = false on an enabled channel" },
  { "dma.general.family.cancel_line", 1, "cpu/dma.cpp:172-175 hdmaTransfer: dmaEnable = false on an active channel" },
  { "dma.general.family.keep_one_byte", 1, "cpu/dma.cpp:112-120 dmaRun: edge() after the step<8>, then do { transfer } while (dmaEnable && ...)" },
  { "dma.general.family.das_residue", 1, "cpu/dma.cpp:120 `dmaEnable && --transferSize`: no count-down after the cut (DAS N - k + 1; probe D12)" },
  { "dma.general.family.cut_hdma_tail", 1, "cpu/timing.cpp:178-181: !dmaEnable() after the HDMA: step(clockCount - counter.dma % clockCount)" },
  { "dma.general.family.empty_halts", 0, "cpu/timing.cpp:185-193: `if(dmaEnable())` skips a DMA with no channel enabled" },
  { "dma.general.family.join", 1, "cpu/timing.cpp:170-200: every pending request runs at the serve edge, HDMA first (probe D14: one halt)" },
  { "dma.general.family.join_lead", 0, "cpu/timing.cpp:170-200: a request pending at the edge (dmaPending set by the $420B write, io.cpp:216)" },
  { "dma.general.family.carried_counter", 1, "cpu/timing.cpp:173-181: counter.dma set only by an aligned start (unaligned HDMA: the previous halt's value; probe D14 HNOALIGN)" },
  { "dma.general.family.stale_accept", 1, "cpu/timing.cpp:171-183: hdmaPending dropped with hdmaEnable() false leaves dmaActive set" },
  { "dma.general.shared_delay", 0, "cpu/timing.cpp:196-200: dmaActive is set once for all pending requests (no shared re-armed delay)" },
  { "power_dma", 0xff, "cpu/cpu.hpp:201-232 (every DMA channel field all ones)" },
  { "power_wrmpya", 0xff, "cpu/cpu.hpp:138-146" }, { "power_wrdiva", 0xffff, "cpu/cpu.hpp:138-146" },
  { "rdio_wrio", 1, "cpu/io.cpp:44 ($4213 returns io.pio)" },
  { "dma_unused_open", 1, "cpu/io.cpp:65-92 readDMA ($43xC-E not decoded, $43xF = $43xB)" },
  { "io_reads_keep_mdr", 1, "cpu/memory.cpp:43-44 (r.mdr only when (address & 0x40fc00) != 0x4000)" },
  { "timeup_keep_len", 4, "cpu/irq.cpp:19-32 irqHold for one poll, :61-68 timeup()" },
  { "wrio_latch", 1, "cpu/io.cpp:138-141 ($4201 bit 7 1 -> 0: ppu.latchCounters())" },
  { "irq_lock", 1, "cpu/irq.cpp:34-51 nmitimenUpdate irqLock, :89-94 lastCycle" },
  { "inidisp_oam_reset", 1, "ppu-fast/io.cpp:196-198 (displayDisable && vcounter == vdisp: oamAddressReset)" },
  { "irq_short_end_due", -1, "cpu/irq.cpp:29 (hcounter(10) == 1360 never on the short line, cnt/counter-inline.hpp:55-58)" },
  { "interlace_line", 0, "ppu/counter/counter-inline.hpp:20-23 (V = 128 reads ppu.interlace()) + ppu-fast/ppu.cpp:113 (display.interlace latched at the PPU's line 0): the bit at the field's start" },
  { "ppu_access_rule", 1, "ppu-fast/io.cpp:43-77 (OAM / CGRAM at the latches during display)" },
  { "ppu_power_inidisp", 0x80, "ppu-fast/ppu.cpp:193 (io = {}), ppu.hpp:80 displayDisable = 1" },
  { "apu_f1_drain", 1, "smp/io.cpp:113-122 ($F1 bits 4/5: synchronizeCPU, then clear)" },
  { "ppu_hdma_vram_block", 1, "ppu-fast/io.cpp:31-32 writeVRAM (display on and vcounter < vdisp: return, any writer incl. HDMA)" },
  { "ppu_field_power", 0, "ppu-fast/io.cpp:177 (field() into $213F bit 7), ppu/counter/counter.hpp:37 (field = 0), counter-inline.hpp:78-83 (reset), :29-31 (flips at the vcounter wrap), ppu-fast/ppu.cpp:179 (power: PPUcounter::reset)" },
  { "ppu_power_oam_y", 255, "bsnes v115 ppu-fast/object.cpp:141 readObject returns objects[n].y - 1 and objects[] power up zero (ppu-fast/ppu.cpp power), so a never-written object's Y reads $FF" },
  { "sram_power", 255, "bsnes v115 memory/writable.hpp:8 allocate() fills $FF (cartridge/load.cpp:119-125)" },
  { "apu_power_sp", 239, "bsnes v115 processor/spc700/spc700.cpp:36 SPC700::power S = 0xef (smp/smp.cpp:40-51)" },
  { "apu_power_flg", 224, "bsnes v115 dsp/SPC_DSP.cpp:879 FLG = 0xE0 at reset/soft_reset (dsp/dsp.cpp:49-65)" },
  { "apu_power_psw", 2, "bsnes v115 processor/spc700/spc700.cpp:37 SPC700::power P = 0x02 (smp/smp.cpp:40-51)" },
  { "reset_keeps_memories", 1, "bsnes v115 ppu-fast/ppu.cpp:186-190 clears VRAM/CGRAM/objects only when !reset; dsp/dsp.cpp:49-65 soft_reset keeps the DSP RAM; smp/smp.cpp:40-51 keeps ARAM" },
  { "ppu_cgram_15bit", 1, "ppu-fast/io.cpp:439-447, 68-75 (the CGRAM high byte is written (data & 0x7f) << 8)" },
  { "ppu_vram_read_gate", 1, "ppu-fast/io.cpp:24-28 readVRAM (display on and vcounter < vdisp: 0), called by the $2116 / $2117 write :366-376 and the $2139 / $213A reads :117-133" },
  { "sa1_iram_protect", 0, "sa1/iram.cpp:15-37 (write / writeCPU / writeSA1 store at once), sa1/io.cpp:227,335 (siwp / ciwp only stored); inventory SA1-13, probe A4, SA1RamProtectionTest" },
  { "apu.timer01_first_tick", 127, "smp/timing.cpp:48-78 (Timer<128>::step: stage 1 toggles every 64 cycles, the pulse is its 1->0 edge, so the first pulse ends SPC cycle index 127 and a $FD read in cycle >= 127 sees it), smp/smp.cpp:40-51 (power: timers zeroed, no startup cycles); probe: bsnes v115 SMP $FD read log, visible-from phase 127 mod 128 over 323 transitions (inventory APU-03)" },
  { "apu.timer2_first_tick", 15, "smp/timing.cpp:48-78 Timer<16>: the first pulse ends SPC cycle index 15; probe: visible-from phase 15 mod 16 over 2582 transitions (inventory APU-03)" },
  { "apu_dsp_lead", 1, "smp/memory.cpp:12-35 read/write call wait(address) (timing.cpp:9-24 step -> synchronizeDSP: while(dsp.clock < 0) dsp.main()) before readIO/writeIO, so a $F3 access sees the S-DSP after the clocks of its own cycle (dsp/dsp.cpp:8-16 main: spc_dsp.run(1) per SPC cycle); probe refs/bsnes-probes/U9 ENVX/ENDX transitions; inventory APU-14" },
  { "refresh_before_dma", 1, "cpu/timing.cpp:52-62 (the refresh runs in step<> of the access in progress), :161-201 + memory.cpp read()/write()/idle() (dmaEdge() at a cycle's start; $420B only sets dmaPending: the DMA runs at the dmaEdge of the cycle after the first): a refresh due inside that first cycle is part of it and precedes the DMA; probe refs/bsnes-probes rf0 (48-clock cycle, then the DMA's 32); inventory REF-02" },
  { "refresh_before_write", 1, "cpu/timing.cpp:52-62 (step<> runs the refresh after the whole step of a write cycle), memory.cpp:60-80 write() (bus.write after it): the write's bus access follows the refresh due inside its cycle; gate celeste field 227; inventory SCPU-07 / PPU-08" },
  { "apu_echo_int16", 1, "dsp/SPC_DSP.cpp:683-690 echo_output: each product cast to int16 before the sum; inventory APU-14" },
  { "apu_wait_scaled", 1, "smp/memory.cpp:11-35 read() / write(): wait(address) (smp/timing.cpp:10-23 {2,4,10,20} clocks by TEST bits 4-7, I/O, IPL ROM and idle cycles at bits 6-7) before the access: a write lands at the end of its wait, a $F4-$F7 read at the middle (wait(address, 1) twice), a $F3 access after it; case spc_test_write (probe + golden); gate test_speed field 11; inventory APU-05" },
  { "apu_dsp_ram_sync", 1, "smp/memory.cpp:11-35 read() / write() and smp/timing.cpp:30-35 step(): every SMP bus cycle first runs the DSP up to it, so an access to the echo buffer sees the echo writes made earlier in the opcode; case spc_echo_ram" },
  { "apu_port_write_ahead", 1, "smp/smp.cpp:11-13 + smp/io.cpp:34-46, :138-153: the SMP thread runs on through port accesses whose clock is behind the S-CPU's and stops at the first that is not, so an opcode's first port write is seen and its second is not; case spc_port_ahead" },
  { "ppu_obj_over_vblank", 1, "cpu/timing.cpp step(): Line::flush at vcounter() == vdisp renders the cached lines (ppu-fast/line.cpp:4-24, object.cpp:95-96 sets io.obj.rangeOver / timeOver), io.cpp:169 reads them, ppu.cpp:119-120 clears at vcounter 0; case ppu_obj_over, sweep speed_test_v51" },
  { "ppu_obj_over_layer", 1, "ppu-fast/object.cpp:2 renderObject returns when neither aboveEnable nor belowEnable is set, before object.cpp:95-96; case ppu_obj_layer, sweep speed_test_v51" },
  { "sa1_bwram_banks", 0, "sa1/memory.cpp:30-31, :80-81 (address & 0xf00000) == 0x400000: BW-RAM banks $40-$4F; $50-$5F reads the bus value and drops writes; case sa1_bwram_banks, sweep SA1RamProtectionTest" },
  { "sa1_reset_regs", 0, "sa1/io.cpp:109-113 writeIOCPU $2200: a write that releases the reset sets only r.pc.d = crv; sa1.cpp power(): WDC65816::power() once (S = $01FF); case sa1_reset_regs, sweep SA1RamProtectionTest" },
  { "sa1_bwram_protect", 0, "sa1/bwram.cpp (write / writeCPU / writeSA1 / writeLinear / writeBitmap store at once), sa1/io.cpp:215,221,329 (swen, bwp, cwen only stored); case sa1_bwram_protect, sweep SA1RamProtectionTest" },
  { "ppu_field_at_sync", 1, "ppu-fast/io.cpp:177 (field()), ppu-fast/ppu.cpp main (whole-line steps), cpu/memory.cpp readBus synchronizePPU: a $213F read after the start of the last line sees the next field; case ppu_field_sync" },
  { "sa1_irq_poll_at_last_cycle", 1, "sa1/sa1.cpp:57-82 lastCycle() polls before the instruction's last cycle; sa1.cpp:35-39 main() takes it" },
  { "dma_preempts_wait_cycle", 1, "cpu/timing.cpp:178-181 dmaEdge tail step(status.clockCount - counter.dma % status.clockCount); wdc65816/instructions-other.cpp:74-80 instructionWait runs idle() (cpu/memory.cpp:1-7: clockCount 6) for each wait cycle; case dma_wait_cycle (probe + golden); gate ooooo field 208; inventory SCPU-15" },
  { "sa1_line_at_poll", 1, "cpu/irq.cpp lastCycle() reads r.irq before the last cycle (the SA-1's $2209 write, sa1/io.cpp:245-255), wdc65816/memory.cpp idleIRQ(); cpu/timing.cpp step<N,1> and scanline() synchronize the SA-1; case sa1_line_poll" },
  { "sa1_catchup_edge", 1, "sa1/sa1.cpp SA1::step (clock += ...; synchronizeCPU() resumes the S-CPU when clock >= 0), sa1/memory.cpp read() / write() (each cycle's step() before its access); case sa1_cut_write (a write ending at the S-CPU's synchronization is seen, one ending 2 clocks later is not)" },
  { "sa1_vector_override_bank0_only", 1, "sa1/rom.cpp:18-26 readCPU() overrides only the translated 00:ffe0-ffef; the bus mask 0x408000 (rom.cpp:16-17) leaves bank $80 at $2xxxxx" },
  { "sa1_hcr_at_read", 1, "sa1/io.cpp:44-49 (HCR read latches the counters), sa1/memory.cpp read(): the cycle's step() precedes readIOSA1; inventory SA1-12" },
  { "dma_sets_mar", 1, "cpu/dma.cpp:97 Channel::transfer: cpu.r.mar = addressA before each byte's readA / writeA (HDMA: :152, :162, :166 hdmaReload, the transfers the same); sa1/rom.cpp:1-7 ROM::conflict() tests cpu.r.mar & 0x408000 / 0xc00000; case sa1_dma_mar (probe + golden); inventory SA1-13" },
  { "pad_dpad_exclusive", 1, "sfc/controller/gamepad/gamepad.cpp:11-30 Gamepad::data(): up & !down, down & !up, left & !right, right & !left (the D-pad physically prevents opposite directions); case pad_dpad (probe + input script + golden); gate fzero field 1868" },
  { "chip_irq_at_sync", 1, "cpu/timing.cpp:19-83 (step<N,1> synchronizes the coprocessors in a read before the access and in a write; an idle step does not), sa1/sa1.cpp:88-90 SA1::step + sa1/memory.cpp:65-73 write() (step() then writeIOSA1: a write ending at the synchronization time is made after it), sa1/io.cpp:115-124 ($2209: cpu.irq(1)), cpu/irq.cpp:90-95 lastCycle() before the last cycle's bus step: the poll sees an SA-1 write that ended strictly before the last synchronization; case sa1_line_sync (probe + golden); gate ooooo field 1973; inventory SCPU-29" },
  { "cart_ram_header", 1, "heuristics/super-famicom.cpp:490-508 ramSize() = 1024 << min(data[header+0x28] & 15, 8), expansionRamSize() = the same of data[header+0x0d] when data[header+0x2a] == 0x33; :92-98 manifest (RAM Save memories); case cart_ram_header (probe + golden); hvdma, hvdma_max" },
  { "irq_after_nmi", 1, "sfc/cpu/irq.cpp:89-94 lastCycle() latches nmiPending and irqPending independently (irqTest = !r.p.i at the poll), cpu/cpu.cpp:37-50 main() takes the NMI entry then the IRQ entry (irqPending is not cleared by interrupt()); case irq_after_nmi (probe q_3000, field 11)" },
  { "lorom_low_half", 0, "target-bsnes/resource/system/boards.bml `board: LOROM` / `LOROM-RAM`: ROM at 00-7d,80-ff:8000-ffff only (the `#A` variant, which maps 00-3f,80-bf, only up to 2 MiB; heuristics/super-famicom.cpp:296-307), so the lower halves of banks $40-$7D / $C0-$FF read open bus; case lorom_low_half (probe + golden); gate celeste field 1612; inventory SCPU-34" },
  { "halt_age_from_due", 1, "cpu/timing.cpp:76-85 (hdmaPending at the step end where hcounter >= hdmaPosition) and :161-193 dmaEdge (dmaActive at the next cycle start, the DMA at the one after): the S-CPU's cycle sequence alone, nothing of how a coprocessor synchronization splits an instruction's publication; case halt_age_prefix (probe + golden); gate ooooo field 239; inventory SCPU-07 / SA1-14" },
  { "timeup_withdraws_sampled", 0, "cpu/irq.cpp:89-94 lastCycle() (called before the last cycle's access) latches irqTransition into irqPending; cpu/io.cpp:34 + irq.cpp:63-68 timeup() of that cycle's read clears irqLine / irqTransition afterwards: the interrupt is still taken; case irq_read_sampled; gate irq.smc / blobs_irq field 6; inventory SCPU-07" },
  { "halt_after_sample.dma", 1, "cpu/memory.cpp:9-46 read() (dmaEdge() is the access's first act), cpu/timing.cpp:161-201, dma.cpp:16-22 vs irq.cpp:89-94 lastCycle() before the access: the DMA runs after the sample; inventory SCPU-31 / SCPU-07" },
  { "halt_after_sample.hdma", 1, "cpu/timing.cpp:161-201 dmaEdge hdmaRun, dma.cpp:35-41 (as the general DMA); inventory SCPU-31" },
  { "apu_timer2_quirk", 1, "smp/io.cpp:108 (!timer2.enable.raise(data & 0x04) resets stage 2 / 3), :96-106 (timers 0 and 1 on the edge); inventory APU-12" },
};
static const Row k_mesence[] = {
  { "empty_data", 0, "MesenCE SNES/SnesControlManager.cpp:40-41,92-102,115-124 (no device for ControllerType::None)" },
  { "post_data", 1, "MesenCE SNES/Input/SnesController.cpp:88-107 (_stateBuffer |= 0x8000)" },
  { "live_b", 1, "MesenCE Shared/BaseControlDevice.cpp:60-65 StrobeProcessRead" },
  { "data2", 0, "MesenCE SNES/Input/SnesController.cpp:88-107 (bit 0 only)" },
  { "insn.plb_e_pull", 1, HELD " (SCPU-36: interp816's PLB before the bsnes row, the 65816 pull then the page fix; MesenCE's PLB at S.l == $FF is not measured)" },
  { "nmi_seen", 6, "MesenCE InternalRegisters.h:147-149 (SetNmiFlag at hClock 6), SnesCpu.Shared.h:317-337" },
  { "joy.from", 130, "MesenCE InternalRegisters.cpp:53-150 (autoReadClockStart)" },
  { "joy.grid", 256, "MesenCE InternalRegisters.cpp:53-150" }, { "joy.phase", 0, "MesenCE InternalRegisters.cpp:53-150" },
  { "joy.sample", 128, "MesenCE InternalRegisters.cpp:82-108 (strobe down at step 2), BaseControlDevice.cpp:67-75" },
  { "joy.busy", 4224, "MesenCE InternalRegisters.cpp:53-150 (33 x 128)" }, { "joy.busy_any", 0, "MesenCE InternalRegisters.cpp:53-150 (only when enabled)" },
  { "joy.nedges", 17, "MesenCE InternalRegisters.cpp:100-125" }, { "joy.serial", 0, HELD },
  { "joy.edges[0]", 0, "MesenCE InternalRegisters.cpp:100-125 (cleared at busy start)" }, { "joy.edges[1]", 384, "MesenCE InternalRegisters.cpp:100-125 (step 4)" },
  { "joy.edges[16]", 4224, "MesenCE InternalRegisters.cpp:100-125 (step 34)" },
  { "read_sample", 2, HELD " (MesenCE SnesMemoryManager.cpp:267-288 is speed - 4: change held for the mesence branch)" }, { "read_sample_end", 0, HELD },
  { "rdnmi_set", 2, "MesenCE InternalRegisters.h:166-170" }, { "rdnmi_clear", 2, "MesenCE InternalRegisters.h:166-172" },
  { "rdnmi_keep_from", 0, HELD " (MesenCE InternalRegisters.cpp:231-243 keeps 2..5)" }, { "rdnmi_keep_len", 0, HELD },
  { "dma.general.hdma_age_slots", 8, "the mesence DMA rows (em_mesence.h, moved from scpu_dma_shapes.c build_mesence; MesenCE SnesDmaController.cpp)" },
  { "dma.hdma.nested_align", 0, "the mesence DMA rows (em_mesence.h, moved from scpu_dma_shapes.c build_mesence)" },
  { "dma.general.family.cancel_init", 1, "MesenCE SnesDmaController.cpp:139-145 InitHdmaChannels: DmaActive = false on an enabled channel" },
  { "dma.general.family.cancel_line", 1, "MesenCE SnesDmaController.cpp:270-274 ProcessHdmaChannels: DmaActive = false on an active channel" },
  { "dma.general.family.keep_one_byte", 1, "MesenCE SnesDmaController.cpp:81-102 RunDma: ProcessPendingTransfers after the 8, then do { CopyDmaByte } while (... && DmaActive)" },
  { "dma.general.family.das_residue", 0, "MesenCE SnesDmaController.cpp:98-101: TransferSize-- before ProcessPendingTransfers (DAS N - k)" },
  { "dma.general.family.cut_hdma_tail", 0, "MesenCE SnesDmaController.cpp:258-263: needSync decided before the cut (no SyncEndDma for the HDMA)" },
  { "dma.general.family.empty_halts", 1, "MesenCE SnesDmaController.cpp:391-414: SyncStartDma + 8 + SyncEndDma whatever the channels" },
  { "dma.general.family.join", 0, "MesenCE SnesDmaController.cpp:380-417: one request per call" },
  { "dma.general.family.join_lead", 0, "(no join)" },
  { "dma.general.family.carried_counter", 0, "MesenCE SnesDmaController.cpp:210-222: SyncStartDma resets _dmaClockCounter at every start that syncs; an unsynced HDMA has no tail" },
  { "dma.general.family.stale_accept", 0, "MesenCE SnesDmaController.cpp:364-371,431-432: the start delay is re-armed by every request (no acceptance flag)" },
  { "dma.general.shared_delay", 1, "MesenCE SnesDmaController.cpp:364-371,380-388,431-432: _dmaStartDelay armed by every request, cleared by one call (MD7)" },
  { "power_dma", 0, HELD }, { "power_wrmpya", 0, HELD }, { "power_wrdiva", 0, HELD }, { "rdio_wrio", 0, HELD }, { "dma_unused_open", 0, HELD },
  { "io_reads_keep_mdr", 0, HELD " (inventory MS6)" }, { "timeup_keep_len", 0, HELD " (MesenCE InternalRegisters.cpp:253-260)" },
  { "wrio_latch", 0, HELD }, { "irq_lock", 0, HELD }, { "inidisp_oam_reset", 0, HELD },
  { "irq_short_end_due", -1, "MesenCE InternalRegisters.h:151-170, SnesPpu.cpp:409 (HTIME 339 absent on the 1360-clock line)" },
  { "interlace_line", 0, HELD }, { "ppu_access_rule", 2, "MesenCE SnesPpu.cpp:1781-1795 GetOamAddress + :1842-1858 $2138 (during display the PPU's sprite address), :1728-1735 CanAccessCgram + :1884-1902 $213B (88 <= H < 1096: InternalCgramAddress); was 0, the CPU's addresses (the new core had no beam hook for them)" },
  { "ppu_power_inidisp", 0, HELD }, { "apu_f1_drain", 0, HELD },
  { "ppu_hdma_vram_block", 1, "MesenCE SnesPpu.cpp:1737-1744 CanAccessVram (V-blank or forced blank only), :2159-2166 VMDATAL: any writer" },
  { "ppu_field_power", 1, HELD " (inventory PPU-37: MesenCE's field starts 0 as bsnes' does, SnesPpu.cpp:1905-1966; a value change held for the mesence branch)" },
  { "ppu_power_oam_y", 0, HELD " (inventory SCPU-34: not measured for this engine)" },
  { "sram_power", 0, HELD " (inventory MEM-01: not measured for this engine)" },
  { "apu_power_sp", 0, HELD " (inventory APU-15: not measured for this engine)" },
  { "apu_power_flg", 0, HELD " (inventory APU-14: not measured for this engine)" },
  { "apu_power_psw", 0, HELD " (inventory APU-15: not measured for this engine)" },
  { "reset_keeps_memories", 0, HELD " (inventory SCPU-35: not measured for this engine)" },
  { "ppu_cgram_15bit", 0, HELD " (inventory PPU-38: MesenCE agrees with bsnes, SnesPpu.cpp:2216-2241, but fpga is unknown: not a shared change)" },
  { "ppu_vram_read_gate", 1, "MesenCE SnesPpu.cpp:1795-1800 UpdateVramReadBuffer (CanAccessVram ? vram : 0), called by $2116 / $2117 :2145-2157 and $2139 / $213A :1860-1882" },
  { "sa1_iram_protect", 1, "MesenCE Sa1.cpp:34-35,174,299,358 (inventory SA1-13: the protection is enforced; unchanged)" },
  { "apu.timer01_first_tick", 128, HELD " (MesenCE SpcTimer.h:60-69 from stage0 = 0, Spc.cpp:36-48; inventory APU-03)" },
  { "apu.timer2_first_tick", 16, HELD " (MesenCE SpcTimer.h:60-69 SpcTimer<16>; inventory APU-03)" },
  { "apu_dsp_lead", 0, HELD " (the leaf's own: the S-DSP runs through the cycles before the access's own; inventory APU-14)" },
  { "refresh_before_dma", 0, HELD " (events in due order; inventory REF-02)" },
  { "refresh_before_write", 0, HELD " (the walk does not use the end row; inventory SCPU-07)" },
  { "apu_echo_int16", 0, HELD " (the leaf's own: no cast; inventory APU-14)" },
  { "apu_wait_scaled", 0, HELD " (an access lands at its nominal cycle of the opcode; inventory APU-05)" },
  { "apu_dsp_ram_sync", 0, HELD " (the DSP is run per cycle after the opcode's accesses; a value change held)" },
  { "apu_port_write_ahead", 0, HELD " (an opcode with a port access past the S-CPU's clock waits whole; a value change held)" },
  { "ppu_obj_over_vblank", 0, HELD " (each line's flags are readable as it is evaluated; a value change held)" },
  { "ppu_obj_over_layer", 0, HELD " (every displayed line sets the flags, the object layer enabled or not; a value change held)" },
  { "sa1_bwram_protect", 1, HELD " (BWPA / SWEN / CWEN gate the BW-RAM writes: the leaf's rule; a value change held)" },
  { "sa1_reset_regs", 1, HELD " (a release of the reset resets the registers: the leaf's rule; a value change held)" },
  { "sa1_bwram_banks", 1, HELD " (banks $40-$5F map the BW-RAM: the leaf's rule; a value change held)" },
  { "ppu_field_at_sync", 0, HELD " (the field flag flips at the field's first line; a value change held)" },
  { "sa1_hcr_at_read", 0, HELD " (the instruction's start; inventory SA1-12)" },
  { "sa1_irq_poll_at_last_cycle", 0, HELD " (the poll after the instruction)" },
  { "sa1_line_at_poll", 0, HELD " (the S-CPU's decisions at an instruction's own poll see the SA-1's line as of the last compare)" },
  { "sa1_catchup_edge", 0, HELD " (an instruction runs only when it ends by the catch-up time)" },
  { "sa1_vector_override_bank0_only", 0, HELD " (banks $00 and $80)" },
  { "dma_preempts_wait_cycle", 0, HELD " (the tail rounds to the instruction fetch at the PC; inventory SCPU-15)" },
  { "dma_sets_mar", 0, HELD " (the DMA entries carry no A-bus address; inventory SA1-13)" },
  { "timeup_withdraws_sampled", 1, HELD " (the flag read withdraws the pending interrupt; inventory SCPU-07)" },
  { "halt_age_from_due", 0, HELD " (the age counts from the end of the published prefix)" },
  { "pad_dpad_exclusive", 0, HELD " (opposite directions both read as pressed)" },
  { "cart_ram_header", 0, HELD " (the cartridge RAM is the loader's size, from $FFD8 as the loader decodes it)" },
  { "irq_after_nmi", 0, HELD " (no such rule: the entry decides an IRQ with the I flag at the entry; case irq_after_nmi)" },
  { "lorom_low_half", 1, HELD " (the ROM above 2 MiB is read in the lower halves of banks $40-$7D / $C0-$FF; inventory SCPU-34)" },
  { "chip_irq_at_sync", 0, HELD " (the coprocessor line is taken at the S-CPU step boundary; inventory SCPU-29)" },
  { "halt_after_sample.dma", 0, HELD " (inventory SCPU-31: MesenCE locks the start instead)" },
  { "halt_after_sample.hdma", 0, HELD " (inventory SCPU-31)" },
  { "apu_timer2_quirk", 0, "MesenCE SpcTimer.h:45-52, Spc.cpp:307-322 (the enable's rising edge resets every timer; inventory APU-12)" },
};
static const Row k_fpga[] = {
  { "empty_data", 0, "HELD (an empty port reads 0: the board's rule; MiSTer ioport.sv has no empty state)" },
  { "post_data", 1, "HELD (the reads after 16 bits return 1; ioport.sv:36-43 not measured)" },
  { "live_b", 1, "MiSTer 3ac236a rtl/ioport.sv:36-43 (JOY_LATCH reloaded while PORT_LATCH is high)" },
  { "data2", 0, "HELD (ioport.sv:25 PORT_DO[1] reads 1 on a port without a tap: to be measured, not applied)" },
  { "insn.plb_e_pull", 1, HELD " (SCPU-36: interp816's PLB before the bsnes row; the fpga core's PLB at S.l == $FF is not measured)" },
  { "nmi_seen", 5, "facts/dma-fpga-sim.md \"NMI / $4212 / joypad\" (the flag 5 after VBLANK)" },
  { "joy.from", 3, HELD " (snes.c snes_autojoy_start)" }, { "joy.grid", 256, HELD }, { "joy.phase", 128, HELD " (MiSTer rtl/CPU.vhd:1263-1316)" },
  { "joy.sample", 128, HELD " (MiSTer rtl/CPU.vhd:1263-1316)" }, { "joy.busy", 4352, HELD " (facts: 4224 measured, change held for step (d))" },
  { "joy.busy_any", 0, HELD }, { "joy.nedges", 17, HELD }, { "joy.serial", 0, HELD },
  { "joy.edges[0]", 256, HELD }, { "joy.edges[16]", 4352, HELD },
  { "read_sample", 2, HELD }, { "read_sample_end", 0, HELD },
  { "rdnmi_set", 0, HELD }, { "rdnmi_clear", 0, HELD }, { "rdnmi_keep_from", 0, HELD }, { "rdnmi_keep_len", 0, HELD },
  { "dma.general.hdma_age_slots", 0, "the fpga DMA rows (em_fpga.h, moved from scpu_dma_shapes.c build_fpga; facts/dma-fpga-sim.md)" },
  { "dma.hdma.nested_align", 0, "the fpga DMA rows (em_fpga.h, moved from scpu_dma_shapes.c build_fpga)" },
  { "dma.general.family.cancel_init", 1, "MiSTer rtl/CPU.vhd:1064-1065 HDS_INIT clears MDMAEN of the channel it works (not measured)" },
  { "dma.general.family.cancel_line", 1, "fpga-sim overnight dmasame (MiSTer 3ac236a): cut in 16/16 runs" },
  { "dma.general.family.keep_one_byte", 0, "MiSTer rtl/CPU.vhd:985-1012 DS_TRANSFER tests MDMAEN before each byte (not measured)" },
  { "dma.general.family.das_residue", 0, "fpga-sim overnight dmasame: DAS = N - k in 16/16 runs" },
  { "dma.general.family.cut_hdma_tail", 0, "fpga-sim overnight dmasame: one halt (dmarun+hdmarun), no resume between" },
  { "dma.general.family.empty_halts", 0, "MiSTer rtl/CPU.vhd:977-982 DS_IDLE starts only with MDMAEN set (not measured)" },
  { "dma.general.family.join", 1, "fpga-sim overnight dmajoin: an HDMA starting after the $420B write's effect takes the DMA into its halt (one halt, 70 clocks)" },
  { "dma.general.family.join_lead", 1, "fpga-sim overnight dmajoin: write end 8-10 clocks before the HDMA start: one halt; 0-2 clocks: two halts, gap 10" },
  { "dma.general.family.carried_counter", 0, "fpga-sim overnight dmajoin: no carried rounding (the resume is the CPU's)" },
  { "dma.general.family.stale_accept", 0, "fpga-sim overnight dmastale: no stale-acceptance effect (DMA start delay 10 in every case)" },
  { "dma.general.shared_delay", 0, "fpga-sim overnight dmajoin: requests apart run at their own starts" },
  { "power_dma", 0, HELD }, { "power_wrmpya", 0, HELD }, { "power_wrdiva", 0, HELD }, { "rdio_wrio", 0, HELD }, { "dma_unused_open", 0, HELD },
  { "io_reads_keep_mdr", 0, HELD }, { "timeup_keep_len", 0, HELD }, { "wrio_latch", 0, HELD }, { "irq_lock", 0, HELD }, { "inidisp_oam_reset", 0, HELD },
  { "irq_short_end_due", 0, HELD " (snes.c snes_irq_short_end_match)" }, { "irq_short_end_line", 241, HELD },
  { "interlace_line", 0, HELD }, { "ppu_access_rule", 0, "UNKNOWN, today's rule kept (the CPU's addresses): the RTL reads OAM / CGRAM at the PPU's scan / compose address during display (PPU.vhd:726-735, 1540-1541, 743-747, 363-364), the exact address and window are not measured (facts/ppu-fpga-sim.md: writes only) and not modeled" }, { "ppu_power_inidisp", 0, HELD }, { "apu_f1_drain", 0, HELD },
  { "ppu_hdma_vram_block", 1, "MiSTer rtl/PPU.vhd:775-779 (VRAM1_WRITE / VRAM2_WRITE only while NO_BLANK = '0', any writer)" },
  { "ppu_field_power", 1, HELD " (inventory PPU-37: the power-on phase is not measured)" },
  { "ppu_power_oam_y", 0, HELD " (inventory SCPU-34: not measured for this engine)" },
  { "sram_power", 0, HELD " (inventory MEM-01: not measured for this engine)" },
  { "apu_power_sp", 0, HELD " (inventory APU-15: not measured for this engine)" },
  { "apu_power_flg", 0, HELD " (inventory APU-14: not measured for this engine)" },
  { "apu_power_psw", 0, HELD " (inventory APU-15: not measured for this engine)" },
  { "reset_keeps_memories", 0, HELD " (inventory SCPU-35: not measured for this engine)" },
  { "ppu_cgram_15bit", 0, HELD " (inventory PPU-38: MesenCE agrees with bsnes, SnesPpu.cpp:2216-2241, but fpga is unknown: not a shared change)" },
  { "ppu_vram_read_gate", 1, "MiSTer rtl/PPU.vhd:452-458 ($2116 / $2117 prefetch, 4 clocks after the write) and :648-663 ($2139 / $213A reload): VRAMDATA_Prefetch takes the VRAM word only while FORCE_BLANK or IN_VBL, else 0" },
  { "sa1_iram_protect", 1, "MiSTer rtl/SA1.vhd:629-630 (inventory SA1-13: the protection is enforced; unchanged)" },
  { "apu.timer01_first_tick", 128, HELD " (MiSTer SMP.vhd TM01_CNT from 0, GHDL first tick 128; inventory APU-03)" },
  { "apu.timer2_first_tick", 16, HELD " (MiSTer SMP.vhd TM2_CNT from 0, GHDL first tick 16; inventory APU-03)" },
  { "apu_dsp_lead", 0, HELD " (the leaf's own: the S-DSP runs through the cycles before the access's own; inventory APU-14)" },
  { "refresh_before_dma", 0, HELD " (events in due order; inventory REF-02)" },
  { "refresh_before_write", 0, HELD " (the walk does not use the end row; inventory SCPU-07)" },
  { "apu_echo_int16", 0, HELD " (the leaf's own: no cast; inventory APU-14)" },
  { "apu_wait_scaled", 0, HELD " (an access lands at its nominal cycle of the opcode; inventory APU-05)" },
  { "apu_dsp_ram_sync", 0, HELD " (the DSP is run per cycle after the opcode's accesses; a value change held)" },
  { "apu_port_write_ahead", 0, HELD " (an opcode with a port access past the S-CPU's clock waits whole; a value change held)" },
  { "ppu_obj_over_vblank", 0, HELD " (each line's flags are readable as it is evaluated; a value change held)" },
  { "ppu_obj_over_layer", 0, HELD " (every displayed line sets the flags, the object layer enabled or not; a value change held)" },
  { "sa1_bwram_protect", 1, HELD " (BWPA / SWEN / CWEN gate the BW-RAM writes: the leaf's rule; a value change held)" },
  { "sa1_reset_regs", 1, HELD " (a release of the reset resets the registers: the leaf's rule; a value change held)" },
  { "sa1_bwram_banks", 1, HELD " (banks $40-$5F map the BW-RAM: the leaf's rule; a value change held)" },
  { "ppu_field_at_sync", 0, HELD " (the field flag flips at the field's first line; a value change held)" },
  { "sa1_hcr_at_read", 0, HELD " (the instruction's start; inventory SA1-12)" },
  { "sa1_irq_poll_at_last_cycle", 0, HELD " (the poll after the instruction)" },
  { "sa1_line_at_poll", 0, HELD " (the S-CPU's decisions at an instruction's own poll see the SA-1's line as of the last compare)" },
  { "sa1_catchup_edge", 0, HELD " (an instruction runs only when it ends by the catch-up time)" },
  { "sa1_vector_override_bank0_only", 0, HELD " (banks $00 and $80)" },
  { "dma_preempts_wait_cycle", 0, HELD " (the tail rounds to the instruction fetch at the PC; inventory SCPU-15)" },
  { "dma_sets_mar", 0, HELD " (the DMA entries carry no A-bus address; inventory SA1-13)" },
  { "timeup_withdraws_sampled", 1, HELD " (the flag read withdraws the pending interrupt; inventory SCPU-07)" },
  { "halt_age_from_due", 0, HELD " (the age counts from the end of the published prefix)" },
  { "pad_dpad_exclusive", 0, HELD " (opposite directions both read as pressed)" },
  { "cart_ram_header", 0, HELD " (the cartridge RAM is the loader's size, from $FFD8 as the loader decodes it)" },
  { "irq_after_nmi", 0, HELD " (no such rule: the entry decides an IRQ with the I flag at the entry; case irq_after_nmi)" },
  { "lorom_low_half", 1, HELD " (the ROM above 2 MiB is read in the lower halves of banks $40-$7D / $C0-$FF; inventory SCPU-34)" },
  { "chip_irq_at_sync", 0, HELD " (the coprocessor line is taken at the S-CPU step boundary; inventory SCPU-29)" },
  { "halt_after_sample.dma", 0, HELD " (inventory SCPU-31: MesenCE locks the start instead)" },
  { "halt_after_sample.hdma", 0, HELD " (inventory SCPU-31)" },
  { "apu_timer2_quirk", 0, "MEASURED smpt_quirk, MiSTer 3ac236a (a second identical $F1 write does not reset timer 2; inventory APU-12)" },
};

/* the override file */
typedef struct Ov { char model[16], field[48]; long value; } Ov;
static Ov s_ov[256]; static unsigned s_nov;
static int got(const char *model, const char *f, long *v) {
  for (unsigned i = 0; i < s_nov; i++) if (!strcmp(s_ov[i].model, model) && !strcmp(s_ov[i].field, f)) { *v = s_ov[i].value; return 1; }
  *v = field(model, f);
  return *v != -999;
}

static unsigned check(const char *model, const Row *rows, unsigned n) {
  unsigned bad = 0;
  for (unsigned i = 0; i < n; i++) {
    long v;
    if (!got(model, rows[i].field, &v)) { fprintf(stderr, "  [%s] %s: no such field\n", model, rows[i].field); bad++; continue; }
    if (v != rows[i].value) { fprintf(stderr, "  [%s] %s = %ld, the reference %ld (%s)\n", model, rows[i].field, v, rows[i].value, rows[i].cite); bad++; }
  }
  printf("  [%s] %u values, %u differ from the reference\n", model, n, bad);
  return bad;
}

int main(int argc, char **argv) {
  shape_models_register_builtins();
  if (argc > 1) {
    FILE *f = fopen(argv[1], "r");
    if (!f) { fprintf(stderr, "exec model values: cannot read %s\n", argv[1]); return 2; }
    char line[256];
    while (fgets(line, sizeof line, f) && s_nov < 256) {
      Ov *o = &s_ov[s_nov];
      if (line[0] == '#' || sscanf(line, "%15s %47s %li", o->model, o->field, &o->value) != 3) continue;
      s_nov++;
    }
    fclose(f);
    printf("exec model values: %u values replaced from %s\n", s_nov, argv[1]);
  }
  unsigned bad = 0;
  bad += check("bsnes", k_bsnes, sizeof k_bsnes / sizeof k_bsnes[0]);
  bad += check("mesence", k_mesence, sizeof k_mesence / sizeof k_mesence[0]);
  bad += check("fpga", k_fpga, sizeof k_fpga / sizeof k_fpga[0]);
  if (bad) { printf("exec_model_values_test: FAIL (%u values)\n", bad); return 1; }
  printf("exec_model_values_test: PASS\n");
  return 0;
}

/* The models of the timing switch: bsnes (default), fpga, and the experimental mesence. Each is data: bus rules and cut rules with their evidence. */
#include "shape_model.h"
#include "shape65.h"
#include "shapes/dma_shape.h"   /* DmaNative (the execution model's DMA placement rules) */   /* S65Override (the mesence model's 65816 differences) */

#include "em_scpu.h"   /* the S-CPU cost table and execution-model unit of each model: the definitions of the bus map, cut rules and 65816 cycle-list overrides below */


/* The reset entries (execution model; behavior references only, nothing copied). */
static const ShapeResetEntry k_bsnes_reset = { 22, 0, 1, 0, 0, 0x01ff, 0x34,
  "bsnes sfc/cpu/cpu.cpp main() resetPending: 22 x step<6,0>() (no bus cycle, no DMA edge), then interrupt() (processor/wdc65816/instruction.cpp:1-14) from "
  "power() (wdc65816.cpp:17-35: PC 000000, S 01FF, P 34, E 1): read(PC), idle(), push PC.h, PC.l, P & ~0x10 (memory.cpp:39-42: written; E: S.l--), read 00FFFC/D" };
static const ShapeResetEntry k_fpga_reset = { 1, 150, 1, 1, 3, 0x0100, 0x34,
  "facts/fpga-reset-points.md (MiSTer 3ac236a, GHDL whole-console bench): CPU.vhd:268-305 holds the 65C816 150 clocks after RST_N; a partial 3-clock fetch of "
  "00:0000 (the 8-clock divider runs from the release), an internal cycle, three pushes as reads with the write suppressed (P65C816.vhd:467-472) from SP 0100 "
  "(:267), the vector reads (:588-590): the first opcode after 199 clocks, S 01FD, P 34 (:366)" };

/* The S-CPU's beam points (execution model, ShapeScpuPoints). */
static const uint16_t k_bsnes_joy_edges[17] = { 0, 0, 256, 512, 768, 1024, 1280, 1536, 1792, 2048, 2304, 2560, 2816, 3072, 3328, 3584, 3840 };
/* bsnes v115 DMA placement (execution model). General DMA: an HDMA request lands at the dmaEdge after the set-up step<8> (cpu/dma.cpp:19), after each channel's
 * step<8> (:111) and after each byte (:117), never in the tail; no request age (cpu/timing.cpp:161-193 tests hdmaPending only; the age rule 1 / 16 was the newer
 * tree's hdmaRequested); a refresh at every step end (timing.cpp:53; a byte = two step<4>, dma.cpp:64-69). HDMA nested in a running DMA (dmaEnable() true):
 * no alignment, no tail, hdmaRun's step<8> and the work counted in counter.dma (timing.cpp:172-181, dma.cpp:35-41, Channel::step). same_edge unchanged. */
static const DmaNative k_bsnes_dma_native[2] = {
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
                .join = DMA_JOIN_EDGE, .join_lead = 0, .carried_counter = 1, .stale_accept = 1 },
    .source = "bsnes v115 cpu/timing.cpp:53,161-201, cpu/dma.cpp:16-22,64-69,100-123,141-145,172-175" },
  { .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE }, { DMA_LAND_STEP, DMA_LAND_STEP, DMA_LAND_STEP } }, .slot_step = 4, .channel_step = 4 },
    .nested = { 1, 0, 0, 1, 0 }, .same_edge = { 1, 0, 1, 0, 0 }, .source = "bsnes v115 cpu/timing.cpp:53,170-183, cpu/dma.cpp:35-41,52-55,64-69" },
};
static const ShapeScpuPoints k_bsnes_scpu = {
  6, "bsnes v115 sfc/cpu/timing.cpp:11-16 (stepOnce polls at hcounter = 2 mod 4), cpu/irq.cpp:7-17 nmiPoll: the hc 2 poll of line vdisp raises nmiLine and nmiHold, "
     "the hc 6 poll lowers nmiHold and, NMI enabled, sets nmiTransition; lastCycle() (irq.cpp:89-94) at the last cycle's start takes it: seen at the line start + 6",
  { 0, 256, 0, 0, 4096, 1, 17, 1, k_bsnes_joy_edges,
    "bsnes v115 sfc/cpu/timing.cpp:6-9,15 (joypadEdge when counter.cpu & 255 == 0; counter.cpu counts from power, cpu.cpp:111), :103-109 (autoJoypadCounter = 0 at line 0), "
    ":204-274 joypadEdge (non-fast path, configuration fastJoypadPolling false): on lines >= vdisp; counter 0 caches $4200 bit 0 (:245); autoJoypadActive = counter <= 15 at every "
    "edge, whatever the enable (:246; $4212 bit 0, io.cpp:39): busy from edge 0 to edge 16 = 4096; enabled: at counter 0 latch(1), latch(0) (pads taken at the start) and the "
    "registers cleared, then one bit per edge 0..15 (:249-270): bit 0 shifted in at the start, complete at start + 3840; the bits through controllerPort->data() (serial: controller/gamepad/gamepad.cpp latch() resets the pad counter and takes the buttons on the fall, data() returns bit[counter++], 1 from 16 on)" },
  0, 4, "bsnes v115 sfc/cpu/memory.cpp:9-46 read(): dmaEdge, step(clockCount - 4), bus.read, step(4): sampled at the cycle's start + length - 4 (6: +2, 8: +4, 12: +8)",
  2, 2, 2, 4, "bsnes v115 sfc/cpu/irq.cpp:7-17 nmiPoll at every hcounter = 2 mod 4 (timing.cpp:14): the hc 2 poll of line vdisp sets nmiLine and nmiHold, the hc 6 poll "
              "lowers nmiHold, the hc 2 poll of line 0 (vcounter(2) < vdisp) clears nmiLine; irq.cpp:53-59 rdnmi() clears nmiLine only when nmiHold is 0: a read at hc 2..5 keeps it",
  k_bsnes_dma_native, "bsnes v115 (k_bsnes_dma_native): HDMA inside a DMA lands with no request age and runs with no alignment (was min_age 1 / 16 and nested align 8, the newer tree's)",
  0xff, 0xff, 0xffff, 1, 1, "bsnes v115 cpu/cpu.hpp:138-146 (io.pio $FF, wrmpya $FF, wrdiva $FFFF), :201-232 (every DMA channel field all ones), cpu/io.cpp:44 ($4213 returns "
                            "io.pio, the $4201 value), :65-92 readDMA ($43xB and $43xF the same register, $43xC-$43xE not decoded: open bus); refs/bsnes-probes/S3",
  1, "bsnes v115 cpu/memory.cpp:43-44: read() sets r.mdr only when (address & 0x40fc00) != 0x4000; refs/bsnes-probes/S24",
  4, "bsnes v115 cpu/irq.cpp:19-32 irqPoll: the raising poll sets irqHold, the next poll (4 clocks later) clears it; :61-68 timeup() clears irqLine only when irqHold is 0",
  1, "bsnes v115 cpu/io.cpp:138-141: $4201 with io.pio bit 7 set and data bit 7 clear calls ppu.latchCounters() (ppu-fast/io.cpp:7-11: hdot, vcounter) at the write, after its cycle's clocks (cpu/memory.cpp:79-80)",
  1, "bsnes v115 cpu/irq.cpp:34-51 nmitimenUpdate sets status.irqLock; cpu/memory.cpp:39,80 (and idle) clear it after the next cycle's clocks; irq.cpp:89-94 lastCycle() "
     "skips both interrupt tests while it is set",
  1, "bsnes v115 ppu-fast/io.cpp:196-198: INIDISP write with io.displayDisable (the old value) set and cpu.vcounter() == vdisp() calls oamAddressReset(); refs/bsnes-probes/P31",
  -1, 241, "bsnes v115 cpu/irq.cpp:29: hcounter(10) == (HTIME + 1) * 4 = 1360 is never reached on the 1360-clock line (cnt/counter-inline.hpp:55-58): no match, none carried "
            "(was SCPU_E_IRQ_SHORT_END: match at line 241 H 0, the old core's)",
  128, "bsnes v115 ppu/counter/counter-inline.hpp:20-23: time.interlace = ppu.interlace() when vcounter reaches 128; vperiod (+1 when interlace && !field) and the short line "
       "(:55-58) follow it",
  1, "bsnes v115 ppu-fast/io.cpp:43-77: display on, V < vdisp: OAM read at latch.oamAddress, OAM write to $0218; display on, 0 < V < vdisp, 88 <= H < 1096: CGRAM at "
     "latch.cgramAddress; neither latch is ever set (ppu.hpp:60-61): 0",
  0x80, "bsnes v115 ppu-fast/ppu.cpp:193 power(): io = {}, IO::displayDisable = 1 (ppu.hpp:80): force blank, brightness 0",
  1, "bsnes v115 smp/io.cpp:113-122: bits 4/5 synchronizeCPU() then clear the ports: a CPU write landed by the $F1 write is erased",
  1, "bsnes v115 ppu-fast/io.cpp:31-32 writeVRAM: !displayDisable && vcounter < vdisp drops the write, whoever makes it (HDMA included)",
  0, "bsnes v115 ppu-fast/io.cpp:177 ORs the counter's field() into $213F bit 7; the field is 0 at power (ppu/counter/counter.hpp:37, counter-inline.hpp:78-83 reset via "
     "ppu-fast/ppu.cpp:179) and flips when vcounter wraps to 0 (:29-31), so the power-on frame reads 0, the next 1 (the leaf's own power-on flip made it 1)",
  255, "bsnes v115 ppu-fast/object.cpp:141 readObject returns objects[n].y - 1 and objects[] power up zero (ppu-fast/ppu.cpp power), so a never-written object's Y reads $FF",
  255, "bsnes v115 memory/writable.hpp:8 allocate() fills $FF (cartridge/load.cpp:119-125)",
  239, "bsnes v115 processor/spc700/spc700.cpp:36 SPC700::power S = 0xef (smp/smp.cpp:40-51)",
  224, "bsnes v115 dsp/SPC_DSP.cpp:879 FLG = 0xE0 at reset/soft_reset (dsp/dsp.cpp:49-65)",
  2, "bsnes v115 processor/spc700/spc700.cpp:37 SPC700::power P = 0x02 (smp/smp.cpp:40-51)",
  1, "bsnes v115 ppu-fast/ppu.cpp:186-190 clears VRAM/CGRAM/objects only when !reset; dsp/dsp.cpp:49-65 soft_reset keeps the DSP RAM; smp/smp.cpp:40-51 keeps ARAM",
  1, "bsnes v115 ppu-fast/io.cpp:439-447, 68-75: the CGRAM high byte is written (data & 0x7f) << 8, words are 15 bits",
  1, "bsnes v115 ppu-fast/io.cpp:24-28 readVRAM: !displayDisable && vcounter < vdisp returns 0; the $2116 / $2117 prefetch (:366-376) and the $2139 / $213A reload (:117-133) call it",
  0, "bsnes v115 sa1/iram.cpp:15-37 IRAM::write / writeCPU / writeSA1 store the byte at once; sa1/io.cpp:227 (siwp) and :335 (ciwp) only store the registers, nothing reads them: every write lands",
  1, "bsnes v115 smp/io.cpp:108 `if(!timer2.enable.raise(data & 0x04))` resets timer 2's stage 2 / 3 on every $F1 write that is not its enable's 0 -> 1 edge (timers 0 and 1: :96-106 on the edge); inventory APU-12",
  1, "bsnes v115 smp/memory.cpp:12-35 read/write call wait(address) -> step() -> synchronizeDSP() (timing.cpp:9-40; dsp.cpp:8-16 main runs spc_dsp.run(1) per SPC cycle) before readIO/writeIO: a $F3 access sees the S-DSP after the clocks of its own cycle; probe refs/bsnes-probes/U9 (ENVX / ENDX transition times equal); inventory APU-14",
  1, "bsnes v115 cpu/timing.cpp:52-62 (step<> runs the refresh inside the access in progress), :161-201 + memory.cpp read()/write()/idle() (dmaEdge() before the cycle's own step: $420B only sets dmaPending, the DMA runs at the dmaEdge of the cycle after the first); probe refs/bsnes-probes rf0 (the cycle after the write 48 clocks, the DMA's 32 after it); inventory REF-02",
  1, "bsnes v115 cpu/timing.cpp:52-62 step<> runs the refresh after the whole step of a write cycle, then memory.cpp:60-80 write() calls bus.write: the write's bus access follows the refresh due inside its cycle (gate celeste field 227; inventory SCPU-07 / PPU-08)",
  1, "bsnes v115 dsp/SPC_DSP.cpp:683-690 echo_output: each product is cast to int16 before the sum; inventory APU-14",
  1, "bsnes v115 sa1/io.cpp:44-49 (HCR read latches status.hcounter), sa1/memory.cpp read(): the cycle's step() runs before readIOSA1; inventory SA1-12" };
static const uint16_t k_fpga_joy_edges[17] = { 256, 512, 768, 1024, 1280, 1536, 1792, 2048, 2304, 2560, 2816, 3072, 3328, 3584, 3840, 4096, 4352 };
static const ShapeScpuPoints k_fpga_scpu = {
  5, "fpga: facts/dma-fpga-sim.md \"NMI / $4212 / joypad\": the NMI flag rises 5 clocks after VBLANK rises (the V-blank line start); \"idleIRQ\": "
     "taken when the flag's rise <= the last cycle's start - 1 (the model's sample rule)",
  { 3, 256, 128, 128, 4352, 0, 17, 0, k_fpga_joy_edges,
    "fpga (moved unchanged from the S-CPU event/unit tables, the old core's values): start = first clock >= vblank line + 3 at 128 mod 256 (snes.c:snes_autojoy_start, MesenCE "
    "autoReadClockStart), busy 4352 (17 x 256) only when enabled, edges every 256 from start + 256 (the first clears); pads at start + 128 (MiSTer rtl/CPU.vhd:1263-1316: "
    "AUTO_JOY_STRB falls at the next 128-clock slot). facts: busy 33 x 128 = 4224 measured: an fpga value change held for step (d)" },
  2, 0, "fpga (moved unchanged from SCPU_E_ACCESS_SAMPLE, the old core's constant: 2 clocks into the bus cycle); no fpga measurement of the register sample point",
  0, 0, 0, 0, "fpga (moved unchanged from SCPU_E_RDNMI_SET / SCPU_E_RDNMI_CLEAR_FIELD, the old core's: the flag at the vblank line start, cleared at the field start; no keep window)",
  NULL, "fpga: its own scpu DMA table rows (scpu_dma_shapes.c build_fpga), unchanged",
  0, 0, 0, 0, 0, "fpga: the board's current rule held (power-on zeros, $4213 open bus, $43x0-$43xF plain storage); no fpga measurement",
  0, "fpga: the board's current rule held (every read sets the open bus)",
  0, "fpga: no keep window (the board's current rule held)",
  0, "fpga: no latch on $4201 (the board's current rule held)",
  0, "fpga: no lock (the board's current rule held)",
  0, "fpga: no reset on the write (the core's current rule held)",
  0, 241, "fpga (moved unchanged from SCPU_E_IRQ_SHORT_END, the old core's: snes.c:snes_irq_short_end_match, HTIME 339 on the short line 240 matches at line 241 H 0)",
  0, "fpga: at the field's start (the core's current rule held)",
  0, "fpga: the leaf's rule (the core's current one held)",
  0, "fpga: the leaf's power-on value (the core's current one held)",
  0, "fpga: the leaf's rule (writes drained at the opcode's start; held)",
  1, "fpga: SNES_MiSTer rtl/PPU.vhd:775-779: VRAM1/2_WRITE only while NO_BLANK = '0', whoever makes the write (HDMA included)",
  1, "fpga: the leaf's power-on field flag (the core's current one held; the power-on phase is not measured, inventory PPU-37)",
  0, "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-34)",
  0, "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory MEM-01)",
  0, "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory APU-15)",
  0, "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory APU-14)",
  0, "fpga: the leaf's own (zero); held, the value is not measured for this engine (inventory APU-15)",
  0, "fpga: the leaf's own (zero / cleared); held, the value is not measured for this engine (inventory SCPU-35)",
  0, "fpga: the leaf's own (stored); held, the value is not measured for this engine (inventory PPU-38 UNKNOWN)",
  1, "fpga: SNES_MiSTer rtl/PPU.vhd:452-458 ($2116 / $2117 prefetch) and :648-663 ($2139 / $213A reload): VRAMDATA_Prefetch loads the VRAM word only while FORCE_BLANK or IN_VBL, else 0 (the $2116 / $2117 sample is VRAMRD_CNT = 3 later: not modeled)",
  1, "fpga: SNES_MiSTer rtl/SA1.vhd:629-630 gates the I-RAM write by the write-protect bit of its 256-byte page (the leaf's rule, held)",
  0, "fpga: MEASURED (smpt_quirk, MiSTer 3ac236a; inventory APU-12): a second identical $F1 write does not reset timer 2 (unlike the bsnes quirk)",
  0, "fpga: the leaf's own (the S-DSP runs through the cycles before the access's own); held, not measured for this engine (inventory APU-14)",
  0, "fpga: events in due order; held, not measured for this engine (inventory REF-02)",
  0, "fpga: held (not measured for this engine)",
  0, "fpga: held (the leaf's own: no cast)",
  0, "fpga: held (no SA-1 measurement)" };

static ShapeModel k_bsnes = { "bsnes", NULL, 0, 0, NULL, 0,
                              "bsnes v115 / ares reference (default)", 0, 0, NULL, NULL, 0, 0, 0, 0, &k_bsnes_reset,
                              QM_EVENT_BIT(QM_EVENT_HALT_REFRESH), "bsnes cpu/timing.cpp step(): the refresh runs inside step(), called from the access in progress (memory.cpp read/write/idle return after it), after that cycle's lastCycle() sample (cpu/irq.cpp:89)", &k_bsnes_scpu,
                              QM_EVENT_BIT(QM_EVENT_HALT_DMA) | QM_EVENT_BIT(QM_EVENT_HALT_HDMA), "bsnes v115 cpu/memory.cpp:3-8,9-46,60-80 read()/write()/idle(): dmaEdge() (cpu/timing.cpp:161-201: dmaRun, hdmaRun) is the first thing the access does, after the opcode's lastCycle() (cpu/irq.cpp:89-94, processor/wdc65816/registers.hpp:30 `L` before the last access): an interrupt that becomes due inside the DMA is sampled at the next opcode's last cycle (gate fzero field 123)" };   /* stopped: bsnes instructionStop `L idle()`: internal cycles */
static ShapeModel k_fpga = { "fpga", NULL, 0, 0, NULL, 0,
                             "MiSTer FPGA core (timing axis). Differs from bsnes in: a refresh takes the bus at cycle ends only (request 526 + (line_start & 7)); HDMA is seen at one point, "
                             "cycle start + 3 clocks, and the line request is the HBLANK rise at 1092; DMA set-up 2, body at t = 7 mod 8, HDMA fixed part 9, refresh counted in the "
                             "resume rounding (tables: scpu_dma_shapes.c, halt_shapes.c). Within-instruction landing: measured on the MiSTer S-CPU simulation (2026-12-08): refresh and "
                             "general DMA agree with the cut rules, HDMA is the start+3 rule above; this is the D3 item, still under verification by a second measurement. Assumed, not "
                             "measured: the HDMA init edge and HDMA arriving while a general DMA is pending (taken to use the same mid-cycle sampling). A start-relative check of the "
                             "previous unit's last cycle needs that cycle's length (QmUnit.prev_cycle_len): known after an interpreted/compiled instruction, unknown (0) after a "
                             "block or a load, where such a request lands one cycle late. 65816 cycle list: WAI is the fetch and three internal cycles (FPGA_WAI_THREE_INTERNALS, measured)",
                             0, 0, NULL, NULL, 0, 0, 0, 0, &k_fpga_reset,
                             0, "facts/wai-fpga-sim.md: the refresh starts at a cycle boundary and stretches the NEXT cycle (\"the stretched cycle (40 + 6) samples like any wait cycle at its end\"); facts/dma-fpga-sim.md: no halt lands mid-cycle", &k_fpga_scpu,
                             0, "fpga: held (not measured for this engine)" };   /* stopped: 6-clock internal cycles (facts/wai-fpga-sim.md) */

#include "mesence_model.inc"   /* k_mesence */

/* The S-CPU fields of a built-in model's descriptor, filled from its cost table and execution-model unit (em_scpu.h): the resolved view the table generator
 * (shape65.c) and the per-cycle code read, built once at registration. Nothing here is data of its own. */
#define EM_SCPU_VIEW_MAX 16
typedef struct { ShapeBusRule bus[EM_SCPU_VIEW_MAX]; ShapeCutRule cut[EM_SCPU_VIEW_MAX]; S65Override ov[EM_SCPU_VIEW_MAX]; char kinds[EM_SCPU_VIEW_MAX][5]; uint8_t rmw_ops[256]; } ScpuView;
static ScpuView s_scpu_view[3];
static void scpu_fill_model(ShapeModel *m, ScpuView *v) {
  const DevExecUnit *u = em_scpu_unit_for(m->name);
  const DevCostTable *t = em_scpu_cost_for(m->name);
  const DevCostRow *r, *a, *b, *sl, *fa;
  if (!u || !t || !emr_cost_find(t, SCPU_SEG_INTERNAL, 0, &r, NULL)) abort();
  m->internal_clocks = (uint8_t)r->clocks;
  m->stop_clocks = emr_cost_find(t, SCPU_SEG_STOP, 0, &r, NULL) ? (uint8_t)r->clocks : 0;
  unsigned n = 0;
  while (emr_cost_find(t, SCPU_SEG_BUS_BANKS, n, &a, NULL)) {
    if (n == EM_SCPU_VIEW_MAX || !emr_cost_find(t, SCPU_SEG_BUS_ADDR, n, &b, NULL) || !emr_cost_find(t, SCPU_SEG_BUS_SLOW, n, &sl, NULL) || !emr_cost_find(t, SCPU_SEG_BUS_FAST, n, &fa, NULL)) abort();
    v->bus[n] = (ShapeBusRule){ (uint8_t)(a->clocks >> 8), (uint8_t)a->clocks, (uint16_t)(b->clocks >> 16), (uint16_t)b->clocks, (uint8_t)sl->clocks, (uint8_t)fa->clocks };
    n++;
  }
  m->bus = v->bus; m->nbus = n;
  const DevEmRule *rs[64];
  const unsigned k = emr_unit_resolve(u, rs, 64);
  if (k == ~0u) abort();
  unsigned nc = 0, no = 0;
  m->dummy_write_starts = 0; m->stop_blocked = 0;
  /* The E-mode 8-bit read-modify-write dummy write is the engine's rmw_e_internal row (insn_rules.h): the table's override of those opcodes is derived from it, not a second row. */
  const DevEmRule *rmw;
  const DevEmRule *rmw_rows;
  if (emr_unit_find(u, SCPU_R_IR_RMW_E_INTERNAL, &rmw, NULL) && rmw->value == IR_RMW_DUMMY_WRITE) {
    if (!emr_unit_find(u, SCPU_R_IR_OP_RMW, &rmw_rows, NULL) || rmw_rows->nrows != 256 || rmw_rows->rowsize != 1) abort();
    unsigned nr = 0;   /* the opcodes of the op_rmw row */
    for (unsigned op = 0; op < 256; op++) if (((const uint8_t *)rmw_rows->rows)[op]) v->rmw_ops[nr++] = (uint8_t)op;
    v->kinds[no][0] = 0;
    v->ov[no++] = (S65Override){ "rmw_e_internal: DUMMY_WRITE", rmw->cite, "bsnes: the cycle between the read and the write of an 8-bit read-modify-write is an internal cycle in every mode (instructions-modify.cpp instructionBankModify8: idle())",
                                 S65_OV_BEHAVIOR, S65_OVK_DUMMY_WRITE, 1u << 0, 0, v->rmw_ops, nr, NULL, NULL };
  }
  for (unsigned i = 0; i < k; i++) {
    const DevEmRule *e = rs[i];
    if (e->id >= SCPU_R_CUT && e->id < SCPU_R_CUT_END) {
      if (nc == EM_SCPU_VIEW_MAX) abort();
      v->cut[nc++] = (ShapeCutRule){ (uint8_t)(e->value >> 40), (uint32_t)e->value, (uint8_t)(e->value >> 32), e->cite };
    } else if (e->id >= SCPU_R_INSN && e->id < SCPU_R_INSN_END) {
      if (no == EM_SCPU_VIEW_MAX) abort();
      const uint64_t x = (uint64_t)e->value; const uint32_t k4 = (uint32_t)(x >> 32);
      for (unsigned c = 0; c < 4; c++) v->kinds[no][c] = (char)(k4 >> (8 * c));
      v->kinds[no][4] = 0;
      v->ov[no] = (S65Override){ e->name, e->cite, e->note, (uint8_t)x, (uint8_t)(x >> 8), (uint8_t)(x >> 16), (uint8_t)(x >> 24), (const uint8_t *)e->rows, e->nrows, v->kinds[no][0] ? v->kinds[no] : NULL, e->needs };
      no++;
    } else if (e->id == SCPU_R_DUMMY_WRITE_STARTS) m->dummy_write_starts = (uint8_t)e->value;
    else if (e->id == SCPU_R_STOP_BLOCKED) m->stop_blocked = (uint64_t)e->value;
  }
  m->rules = nc ? v->cut : NULL; m->nrules = nc;
  m->insn_overrides = no ? v->ov : NULL; m->n_insn_overrides = no;
}

void shape_models_register_builtins(void) {
  scpu_fill_model(&k_bsnes, &s_scpu_view[0]); scpu_fill_model(&k_fpga, &s_scpu_view[1]); scpu_fill_model(&k_mesence, &s_scpu_view[2]);
  shape_model_register(&k_bsnes);
  shape_model_register(&k_fpga);
  shape_model_register(&k_mesence);
}

/* The models of the timing switch: bsnes (default), fpga, and the experimental mesence. Each is data: bus rules and cut rules with their evidence. */
#include "shape_model.h"

/* S-CPU bus timing, identical under both references. Evidence: bsnes cpu-memory.cpp read()/write() (the address decode and clockCount
 * per region, FastROM only on banks $80+), the same map as the FPGA core's S-CPU. Rows in decode order; internal cycles are 6. */
static const ShapeBusRule k_scpu_bus[] = {
  { 0x40, 0x7f, 0x0000, 0xffff, 8, 8 },      /* HiROM image, WRAM */
  { 0xc0, 0xff, 0x0000, 0xffff, 8, 6 },      /* WS2 HiROM image: fast with MEMSEL */
  { 0x00, 0x3f, 0x8000, 0xffff, 8, 8 },      /* LoROM, slow */
  { 0x80, 0xbf, 0x8000, 0xffff, 8, 6 },      /* WS2 LoROM */
  { 0x00, 0xbf, 0x0000, 0x1fff, 8, 8 },      /* WRAM mirror */
  { 0x00, 0xbf, 0x2000, 0x3fff, 6, 6 },      /* PPU, APU, I/O */
  { 0x00, 0xbf, 0x4000, 0x41ff, 12, 12 },    /* manual joypad */
  { 0x00, 0xbf, 0x4200, 0x5fff, 6, 6 },      /* CPU registers, DMA */
  { 0x00, 0xbf, 0x6000, 0x7fff, 8, 8 },      /* expansion */
};

#define EV_HDMA QM_EVENT_HALT_HDMA
#define EV_REF QM_EVENT_HALT_REFRESH
#define EV_DMA QM_EVENT_HALT_DMA
static const char *const k_dma_src = "bsnes cpu/timing.cpp dmaEdge() + facts/dma-end-alignment.md: a $420B write sets dmaPending at the end of its cycle, the next cycle runs whole, "
                                     "the DMA runs at the start of the one after (lag 1); FPGA: DMA starts after the cycle that follows the write (facts/dma-fpga-sim.md)";
static const char *const k_hdma_src = "bsnes cpu/timing.cpp step()/dmaEdge(): hdmaPending is set at any step check (read: cc-4 and end; write, internal: end), the next cycle runs "
                                      "whole, HDMA runs at the start of the one after (lag 1); fpga: no within-instruction measurement (facts/dma-fpga-sim.md gives the stall only): shares this rule";

static const char *const k_bsnes_irq_src = "bsnes sfc/cpu/irq.cpp lastCycle() (line 99), called by the L macro (processor/wdc65816/registers.hpp:30) at the START of the last cycle, before the cycle's "
                                           "read/idle: the interrupt is pending iff its transition was latched by then (due <= start of the last cycle); the same sample takes the interrupt at the "
                                           "instruction end and, in the 31 idleIRQ opcodes (processor/wdc65816/memory.cpp:9 idleIRQ), turns the internal cycle into read(PC)";
static const ShapeCutRule k_bsnes_rules[] = {
  { EV_HDMA, SHP_CHK_END | SHP_CHK_READ_PRE, 1, k_hdma_src },
  { EV_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY, 1, k_dma_src },
  { EV_REF, SHP_CHK_END | SHP_CHK_READ_PRE | SHP_LAND_BEFORE_WRITE, 0,
    "bsnes cpu/timing.cpp step(): the refresh runs inside step() after each step<> call (read: after cc-4 and after the last 4; write: after the whole step, before bus.write; internal: end)" },
  { QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0), 0, k_bsnes_irq_src },
  { QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(0), 0, k_bsnes_irq_src },
};
static const char *const k_fpga_hdma_src = "facts/dma-fpga-sim.md 'Within-instruction landing' (MiSTer S-CPU simulation, 5130 + 1215 halts): the HBLANK request is sampled by a flop on the "
                                           "CPU's mid-cycle clock enable, 3 clocks after the cycle start; a request at clock 0..2 of a cycle halts after that cycle and the next (2 cycle ends), "
                                           "at clock 3.. after 3; same for every cycle kind (F O D W I) and length (6 8 12), read, write and internal; no end-of-cycle check and no 4-before-read-end point";
static const char *const k_fpga_irq_src = "facts/dma-fpga-sim.md 'idleIRQ, 2026-12-08' (GHDL, fpga-sim/dma idleirq.* tests, 16 M clocks): the due time is the IRQ flag's rise (the pin follows 1 clock later); "
                                          "an IRQ whose flag rose at or before the last cycle's start + 4 clocks (measured: taken <= +3, not taken >= +5; +4 not reachable) is taken at this "
                                          "instruction's end, and in the idleIRQ opcodes that last cycle is then a read of PC at its region's speed (100% of 14477 samples)";
static const char *const k_fpga_nmi_src = "facts/dma-fpga-sim.md 'idleIRQ, 2026-12-08': the due time is the NMI flag's rise (pin 1 clock later); taken at this instruction's end iff the flag rose "
                                          "before the last cycle's start (measured: taken <= -2, not taken >= 0; -1 not reachable); the idleIRQ opcodes then read PC in that cycle (931 samples)";
static const ShapeCutRule k_fpga_rules[] = {
  { EV_HDMA, SHP_CHK_START_PLUS(3), 1, k_fpga_hdma_src },
  { EV_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY, 1, k_dma_src },
  { EV_REF, SHP_CHK_END, 0, "facts/dma-fpga-sim.md (MiSTer CPU.vhd simulation): the refresh starts at the first CPU cycle boundary after its trigger; old core: bridge_sa1_publish_cycle (published after the cycle holding its point)" },
  { QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(4), 0, k_fpga_irq_src },
  { QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_IDLE_READS_PC | SHP_SAMPLE(-1), 0, k_fpga_nmi_src },
};

static ShapeModel k_bsnes = { "bsnes", k_scpu_bus, sizeof k_scpu_bus / sizeof k_scpu_bus[0], 6, k_bsnes_rules, sizeof k_bsnes_rules / sizeof k_bsnes_rules[0],
                              "bsnes v115 / ares reference (default)", 0, 0, NULL };
static ShapeModel k_fpga = { "fpga", k_scpu_bus, sizeof k_scpu_bus / sizeof k_scpu_bus[0], 6, k_fpga_rules, sizeof k_fpga_rules / sizeof k_fpga_rules[0],
                             "MiSTer FPGA core (timing axis). Differs from bsnes in: a refresh takes the bus at cycle ends only (request 526 + (line_start & 7)); HDMA is seen at one point, "
                             "cycle start + 3 clocks, and the line request is the HBLANK rise at 1092; DMA set-up 2, body at t = 7 mod 8, HDMA fixed part 9, refresh counted in the "
                             "resume rounding (tables: scpu_dma_shapes.c, halt_shapes.c). Within-instruction landing: measured on the MiSTer S-CPU simulation (2026-12-08): refresh and "
                             "general DMA agree with the cut rules, HDMA is the start+3 rule above; this is the D3 item, still under verification by a second measurement. Assumed, not "
                             "measured: the HDMA init edge and HDMA arriving while a general DMA is pending (taken to use the same mid-cycle sampling). A start-relative check of the "
                             "previous unit's last cycle needs that cycle's length (QmUnit.prev_cycle_len): known after an interpreted/compiled instruction, unknown (0) after a "
                             "block or a load, where such a request lands one cycle late", 0, 0, NULL };

/* mesence (experimental, referee MesenCE; user 2026-12-08): a FULL third model built from MesenCE's source (Core/SNES/, behavior only). Its S-CPU rules (bus, cut rules)
 * are filled in by the commits that follow the registration; until then it has the shared S-CPU bus rows and no cut rules. */
static ShapeModel k_mesence = { "mesence", k_scpu_bus, sizeof k_scpu_bus / sizeof k_scpu_bus[0], 6, NULL, 0,
                                "experimental; referee: MesenCE (nesdev-org/MesenCE 7756516, Core/SNES/, behavior only, never copied). Built from MesenCE's source, not verified against hardware, "
                                "bsnes or the fpga core; every difference from bsnes is a behavior override or timing data, listed in facts/mesence-conformance.md", 0, SHM_F_EXPERIMENTAL, "MesenCE" };

void shape_models_register_builtins(void) {
  shape_model_register(&k_bsnes);
  shape_model_register(&k_fpga);
  shape_model_register(&k_mesence);
}

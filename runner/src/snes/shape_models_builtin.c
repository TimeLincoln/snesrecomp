/* The two models of the timing switch: bsnes (default) and fpga. Each is data: bus rules and cut rules with their evidence. */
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
static const char *const k_irq_src = "observed: interp816 takes a pending IRQ/NMI only at the start of the next instruction (probed at every cycle boundary); "
                                     "the due time is seen by the start of the last cycle (old core: interp_bridge_last_cycle_start; latch constants are not table data in this step)";
static const char *const k_dma_src = "bsnes cpu/timing.cpp dmaEdge() + facts/dma-end-alignment.md: a $420B write sets dmaPending at the end of its cycle, the next cycle runs whole, "
                                     "the DMA runs at the start of the one after (lag 1); FPGA: DMA starts after the cycle that follows the write (facts/dma-fpga-sim.md)";
static const char *const k_hdma_src = "bsnes cpu/timing.cpp step()/dmaEdge(): hdmaPending is set at any step check (read: cc-4 and end; write, internal: end), the next cycle runs "
                                      "whole, HDMA runs at the start of the one after (lag 1); fpga: no within-instruction measurement (facts/dma-fpga-sim.md gives the stall only): shares this rule";

static const ShapeCutRule k_bsnes_rules[] = {
  { EV_HDMA, SHP_CHK_END | SHP_CHK_READ_PRE, 1, k_hdma_src },
  { EV_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY, 1, k_dma_src },
  { EV_REF, SHP_CHK_END | SHP_CHK_READ_PRE | SHP_LAND_BEFORE_WRITE, 0,
    "bsnes cpu/timing.cpp step(): the refresh runs inside step() after each step<> call (read: after cc-4 and after the last 4; write: after the whole step, before bus.write; internal: end)" },
  { QM_EVENT_IRQ, SHP_CHK_UNIT_END, 0, k_irq_src },
  { QM_EVENT_NMI, SHP_CHK_UNIT_END, 0, k_irq_src },
};
static const ShapeCutRule k_fpga_rules[] = {
  { EV_HDMA, SHP_CHK_END | SHP_CHK_READ_PRE, 1, k_hdma_src },
  { EV_DMA, SHP_CHK_END | SHP_CHK_WRITE_ONLY, 1, k_dma_src },
  { EV_REF, SHP_CHK_END, 0, "facts/dma-fpga-sim.md (MiSTer CPU.vhd simulation): the refresh starts at the first CPU cycle boundary after its trigger; old core: bridge_sa1_publish_cycle (published after the cycle holding its point)" },
  { QM_EVENT_IRQ, SHP_CHK_UNIT_END, 0, k_irq_src },
  { QM_EVENT_NMI, SHP_CHK_UNIT_END, 0, k_irq_src },
};

static ShapeModel k_bsnes = { "bsnes", k_scpu_bus, sizeof k_scpu_bus / sizeof k_scpu_bus[0], 6, k_bsnes_rules, sizeof k_bsnes_rules / sizeof k_bsnes_rules[0],
                              "bsnes v115 / ares reference (default)", 0 };
static ShapeModel k_fpga = { "fpga", k_scpu_bus, sizeof k_scpu_bus / sizeof k_scpu_bus[0], 6, k_fpga_rules, sizeof k_fpga_rules / sizeof k_fpga_rules[0],
                             "MiSTer FPGA core: differs from bsnes in where a refresh may take the bus (cycle ends only)", 0 };

void shape_models_register_builtins(void) {
  shape_model_register(&k_bsnes);
  shape_model_register(&k_fpga);
}

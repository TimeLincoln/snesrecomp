/* The SA-1's DMA shapes: normal DMA and character-conversion DMA (device "sa1"). Costs are in SA-1 clocks (2 master clocks each,
 * sa1.c SA1_MASTER_CLOCKS_PER_CPU_CYCLE); the unit runs on the SA-1's own clock and is not in the S-CPU's log as a halt.
 *
 * Normal DMA, conflict-free slot (sa1.c dma_slot: `s.end = t + (kind == ROM_IRAM ? step : 2 * step)`; dma_normal's cycles_per_byte, the
 * fast/hybrid models: 1 for ROM->I-RAM, else 2), and the first ROM word read before a ROM-sourced transfer's first byte (2 SA-1 clocks,
 * `rom_ready = free_pair(...) + 2 * step`): probed by tests/shapes/sa1_dma_shapes_test.c against sa1.c itself (the transfer() timing of
 * tests/sa1/sa1_dma_test.c: ROM->I-RAM 2 + n, ROM->BW-RAM 2 + 2n, I-RAM->BW-RAM 2n, BW-RAM->I-RAM 2n).
 * What the table cannot hold, the override DMA_OV_SLOT_LENGTH names: the slot is stretched by the arbitration with the S-CPU's log
 * (dma_slot's busy loops, free_pair/free_cycle); the conflict rules are bus_timing data (shapes/bus_timing.h, Sa1 conflicts), not here.
 * Edges: the transfer is cut by no event kind (the S-CPU's refresh/HDMA appear to it as bus holds in the arbitration, not as cuts).
 * Character conversion: type 1 converts when the S-CPU reads BW-RAM (dma_cc1_read), type 2 per line from the SA-1 (dma_cc2_line); neither
 * charges a clock of its own (probed: sa1->extra_cycles unchanged), so the entry carries DMA_F_NO_BUS_CLOCKS.
 * The SA-1 does not read snes_timing_ref(), so bsnes and fpga share storage. */
#include "dma_shape.h"
#include "device_shapes.h"
#include <string.h>

/* SA-1 transfer kinds, the order of sa1.c's enum { SA1_DMA_NONE, ROM_IRAM, ROM_BWRAM, IRAM_BWRAM, BWRAM_IRAM }. */
static const DmaShape s_sa1[2] = {
  { .name = "sa1.dma", .unit_kind = QM_UNIT_DMA_SA1, .edge_granularity = DMA_EDGE_NONE,
    .flags = DMA_F_OWN_CLOCK, .overrides = DMA_OV_SLOT_LENGTH | DMA_OV_TRANSFER_BYTE,
    .clock_num = 2, .clock_den = 1,
    .slot_by_kind = { 2, 1, 2, 2, 2 }, .lead_by_kind = { 0, 2, 2, 0, 0 },
    .cut_setup = 0, .cut_slot = 0, .cut_end = 0 },
  { .name = "sa1.cc_dma", .unit_kind = QM_UNIT_DMA_SA1_CC, .edge_granularity = DMA_EDGE_NONE,
    .flags = DMA_F_OWN_CLOCK | DMA_F_NO_BUS_CLOCKS, .overrides = DMA_OV_CONVERT | DMA_OV_TRANSFER_BYTE,
    .clock_num = 2, .clock_den = 1,
    .cut_setup = 0, .cut_slot = 0, .cut_end = 0 },
};
const DmaShape *sa1_dma_shapes(ShapeRef ref, unsigned *n) { (void)ref; if (n) *n = 2; return s_sa1; }
uint64_t sa1_dma_shapes_hash(ShapeRef ref) { (void)ref; return dma_shape_set_hash(s_sa1, 2); }
int sa1_dma_shapes_register(void) {
  static QmShapeTable tab[SHAPE_REF_COUNT];
  static char name[SHAPE_REF_COUNT][24];
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    if (!tab[r].name) {
      strcpy(name[r], r == SHAPE_REF_FPGA ? "sa1.dma.fpga" : "sa1.dma.bsnes");
      dma_shape_table(&tab[r], name[r], sa1_dma_shapes((ShapeRef)r, NULL), 2, sa1_dma_shapes_hash((ShapeRef)r));
    }
    bad |= device_shape_register("sa1", (ShapeRef)r, &tab[r]);
  }
  return bad;
}

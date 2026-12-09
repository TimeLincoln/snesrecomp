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
 * The old core's SA-1 does not read snes_timing_ref(): its values are the fpga row. The bsnes row follows the bsnes source (sa1/dma.cpp:2-47, complete copy): the ROM read is part of the
 * slot's step (no first-word lead: lead_by_kind 0), and each byte tests for S-CPU conflicts after its conflict-free steps (the memory classes per kind below; the conflict state is the
 * bus table's cpu.r.mar model, bus_timing.h). The slot lengths and the absence of cuts agree. */
#include "dma_shape.h"
#include "device_shapes.h"
#include <string.h>

/* SA-1 transfer kinds, the order of sa1.c's enum { SA1_DMA_NONE, ROM_IRAM, ROM_BWRAM, IRAM_BWRAM, BWRAM_IRAM }. */
static const DmaShape s_sa1_fpga[2] = {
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
/* bsnes sa1/dma.cpp:2-47: ROM -> BW-RAM: step, step, test BW-RAM, test BW-RAM; ROM -> I-RAM: step, test I-RAM or ROM, test I-RAM; BW-RAM -> I-RAM and I-RAM -> BW-RAM: step, step, test
 * BW-RAM or I-RAM, test BW-RAM. Kinds: 1 ROM->I-RAM, 2 ROM->BW-RAM, 3 I-RAM->BW-RAM, 4 BW-RAM->I-RAM. */
static DmaShape s_sa1_bsnes[2], s_sa1_mesence[2];
static int s_built;
static void build(void) {
  if (s_built) return;
  memcpy(s_sa1_bsnes, s_sa1_fpga, sizeof s_sa1_fpga);
  DmaShape *n = &s_sa1_bsnes[0];
  for (unsigned k = 0; k < 5; k++) n->lead_by_kind[k] = 0;
  n->native.device.conflict_step = 1;
  n->native.device.conflict_tests[1][0] = DMA_CT_IRAM | DMA_CT_ROM; n->native.device.conflict_tests[1][1] = DMA_CT_IRAM;
  n->native.device.conflict_tests[2][0] = DMA_CT_BWRAM;             n->native.device.conflict_tests[2][1] = DMA_CT_BWRAM;
  n->native.device.conflict_tests[3][0] = DMA_CT_BWRAM | DMA_CT_IRAM; n->native.device.conflict_tests[3][1] = DMA_CT_BWRAM;
  n->native.device.conflict_tests[4][0] = DMA_CT_BWRAM | DMA_CT_IRAM; n->native.device.conflict_tests[4][1] = DMA_CT_BWRAM;
  n->native.source = "bsnes sa1/dma.cpp:2-47 (complete source); the old core's first-word lead (2) is not in bsnes";
  /* mesence (MesenCE Sa1.cpp:596-650 RunDma, Run 578-590): the per-byte steps and the S-CPU-class tests are the bsnes numbers (ROM->I-RAM 1, +1 for an S-CPU class of ROM or I-RAM, +1 for I-RAM;
   * ROM->BW-RAM 2, +2 for BW-RAM; BW<->I-RAM 2, +1 for BW-RAM or I-RAM, +1 for BW-RAM), with the class now the live type of the S-CPU's last access (GetSnesCpuMemoryType). A byte is one atomic
   * IncreaseCycleCount batch, and Run loops byte by byte testing the target (a DmaRunning iteration per byte): every event may cut at a slot boundary, nothing inside a byte (no step rows). */
  memcpy(s_sa1_mesence, s_sa1_bsnes, sizeof s_sa1_bsnes);
  s_sa1_mesence[0].edge_granularity = DMA_EDGE_SLOT;
  s_sa1_mesence[0].cut_slot = QM_ANY_EVENT;
  s_sa1_mesence[0].native.source = "MesenCE Sa1.cpp:596-650 RunDma (per-byte class tests on the live S-CPU memory type), run loop 578-590 (the target is tested after every byte)";
  s_built = 1;
}
static const DmaShape *sa1_rows(ShapeRef ref) { return ref == SHAPE_REF_FPGA ? s_sa1_fpga : ref == SHAPE_REF_MESENCE ? s_sa1_mesence : s_sa1_bsnes; }
const DmaShape *sa1_dma_shapes(ShapeRef ref, unsigned *n) { build(); if (n) *n = 2; return sa1_rows(ref); }
uint64_t sa1_dma_shapes_hash(ShapeRef ref) { build(); return dma_shape_set_hash(sa1_rows(ref), 2); }
int sa1_dma_shapes_register_mesence(void) {
  static QmShapeTable tab;
  build();
  if (!tab.name) dma_shape_table(&tab, "sa1.dma.mesence", s_sa1_mesence, 2, sa1_dma_shapes_hash(SHAPE_REF_MESENCE));
  return device_shape_register("sa1", SHAPE_REF_MESENCE, &tab);
}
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

/* The S-CPU's DMA shapes: general DMA and HDMA (device "scpu"). One uniform DmaShape per unit class (dma_shape.h).
 *
 * Every number below is what the old core charges, found by running it (tests/shapes/scpu_dma_shapes_test.c probes snes.c/dma.c and compares
 * the table's formulas with the charges and the log entries); the citations say where the old core keeps the constant:
 *   align 8, set-up 8, tail to the preempted cycle's grid ..... snes.c snes_dma_halt_clocks (bsnes CPU::dmaEdge, read for behavior)
 *   12 stand-in when the start edge is unknown ............... snes.c $420B handler, `dma_startup = 12`
 *   edge {24,6,6} when the bridge cannot place the write ....... snes.c $420B handler (MesenCE measurement: FastROM STA abs, FastROM operand fetch)
 *   8 per channel, 8 per byte ................................ dma.c dma_transferNextByte (slot(dma->snes, 8) twice), snes.c dma_runDmaTimed slots
 *   HDMA: 8 per unit byte, 8 counter read per live line, 16 indirect address read, 18 unplaced halt overhead .... dma.c dma_doHdmaWork,
 *         dma_hdmaLoadDescriptor, snes.c snes_hdma_halt (`work + 18u`)
 *   mode lengths 1,2,2,4,4,4,2,4 and B-bus offsets ........... dma.c transferLength, bAdrOffsets
 * Timing references: the old core's S-CPU DMA does not read the reference (snes_timing_ref is read only by Cx4, Super FX, APU); the bsnes set is
 * what it charges. The fpga set (below) takes the MiSTer core's values for what the old core never modeled (facts/dma-fpga-sim.md). */
#include "dma_shape.h"
#include "device_shapes.h"
#include <string.h>

#define CUT_HALTS (QM_EVENT_BIT(QM_EVENT_HALT_HDMA) | QM_EVENT_BIT(QM_EVENT_HALT_REFRESH))

#define MODE_BYTES { 1, 2, 2, 4, 4, 4, 2, 4 }
#define MODE_OFFS { {0,0,0,0}, {0,1,0,1}, {0,0,0,0}, {0,0,1,1}, {0,1,2,3}, {0,1,0,1}, {0,0,0,0}, {0,0,1,1} }

static const DmaShape s_scpu[2] = {
  { .name = "scpu.general", .unit_kind = QM_UNIT_DMA_GENERAL, .edge_granularity = DMA_EDGE_ANY_CLOCK,
    .flags = DMA_F_HALTS_CPU | DMA_F_START_NEEDS_EDGE | DMA_F_CUT_NEEDS_LOG_BOARD,
    .overrides = DMA_OV_TRANSFER_BYTE | DMA_OV_START_PLACE,
    .clock_num = 1, .clock_den = 1,
    .align_grid = 8, .setup_clocks = 8, .setup_unplaced = 12, .edge_write_end = 24, .edge_next = 6, .edge_preempted = 6,
    .channel_clocks = 8, .slot_clocks = 8,
    .unit_bytes = MODE_BYTES, .b_offset = MODE_OFFS,
    .end_grid_preempted = 1,
    .cut_setup = CUT_HALTS, .cut_slot = CUT_HALTS, .cut_end = CUT_HALTS },
  { .name = "scpu.hdma", .unit_kind = QM_UNIT_DMA_HDMA, .edge_granularity = DMA_EDGE_NONE,
    .flags = DMA_F_HALTS_CPU | DMA_F_START_NEEDS_EDGE | DMA_F_PER_LINE,
    .overrides = DMA_OV_TRANSFER_BYTE | DMA_OV_START_PLACE,
    .clock_num = 1, .clock_den = 1,
    .align_grid = 8, .setup_clocks = 8, .setup_unplaced = 18, .edge_write_end = 0, .edge_next = 0, .edge_preempted = 0,
    .channel_clocks = 8, .slot_clocks = 8,
    .reload_indirect_clocks = 16, .terminated_reads_alone = 1, .terminated_reads_later = 2, .halt_overhead_unplaced = 18,
    .unit_bytes = MODE_BYTES, .b_offset = MODE_OFFS,
    .end_grid_preempted = 1,
    .cut_setup = 0, .cut_slot = 0, .cut_end = 0 },   /* an HDMA is atomic in the old core (snes.c: "refresh inside an HDMA is not modeled as a cut") */
};

/* The fpga set (spec 1.3a, D6): the same behavior, the MiSTer S-CPU's timing where the old core never modeled it (facts/dma-fpga-sim.md "General DMA",
 * "HDMA"; 112 microtests, exact fit): general DMA set-up 2 (bsnes 8); the body starts at the first t = 7 mod 8 strictly after the preempted cycle's start
 * (align_offset 1); a refresh inside the stretch counts in the resume rounding; HDMA fixed part 9 (bsnes 8). Derived, not measured: the unplaced stand-ins
 * follow the same split as the old core's (12 = 8 + 4, so 2 + 4 = 6; 18 = 8 + 10, so 9 + 10 = 19). The HDMA start grid is assumed equal to bsnes's. */
static DmaShape s_scpu_fpga[2];
static int s_fpga_built;
static void build_fpga(void) {
  if (s_fpga_built) return;
  memcpy(s_scpu_fpga, s_scpu, sizeof s_scpu);
  s_scpu_fpga[0].name = "scpu.general"; s_scpu_fpga[0].align_offset = 1; s_scpu_fpga[0].setup_clocks = 2; s_scpu_fpga[0].setup_unplaced = 6; s_scpu_fpga[0].refresh_in_resume_rounding = 1;
  s_scpu_fpga[1].setup_clocks = 9; s_scpu_fpga[1].setup_unplaced = 19; s_scpu_fpga[1].halt_overhead_unplaced = 19;
  s_fpga_built = 1;
}
const DmaShape *scpu_dma_shapes(ShapeRef ref, unsigned *n) { if (n) *n = 2; build_fpga(); return ref == SHAPE_REF_FPGA ? s_scpu_fpga : s_scpu; }
uint64_t scpu_dma_shapes_hash(ShapeRef ref) { return dma_shape_set_hash(scpu_dma_shapes(ref, NULL), 2); }

int scpu_dma_shapes_register(void) {
  static QmShapeTable tab[SHAPE_REF_COUNT];
  static char name[SHAPE_REF_COUNT][24];
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    if (!tab[r].name) {
      strcpy(name[r], r == SHAPE_REF_FPGA ? "scpu.dma.fpga" : "scpu.dma.bsnes");
      dma_shape_table(&tab[r], name[r], scpu_dma_shapes((ShapeRef)r, NULL), 2, scpu_dma_shapes_hash((ShapeRef)r));
    }
    bad |= device_shape_register("scpu", (ShapeRef)r, &tab[r]);
  }
  return bad;
}

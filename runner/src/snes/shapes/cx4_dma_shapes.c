/* The Cx4's DMA shape (device "cx4"). Kept in its own file, to be joined with the chips agent's Cx4 instruction table (branch
 * feat/shapes-chips) under the same device descriptor name "cx4".
 *
 * cx4.c cx4_dma: per byte, cx4_wait(source) then cx4_wait(target) Cx4 cycles, cx4_wait = access_base(1) + the region's wait register
 * ($7F50: RAM in the low bits, ROM in the high; reset value 3, so a ROM or RAM access costs 4), an access to any other space 1 cycle.
 * The data here is the base (1) and the fpga adjustment; the per-region wait registers are chip state, so the slot length is an override
 * (DMA_OV_SLOT_LENGTH) that adds them. Differences between the references (docs/TIMING_REFERENCE.md "DMA byte into data RAM", MiSTer
 * DMA_WAIT_CNT): fpga reads the source one cycle faster when the destination is the data RAM and the source wait exceeds 1.
 * A same-space transfer (ROM->ROM, RAM->RAM) wedges the bus (DMA_OV_BUS_LOCK). The transfer runs in one go on the chip's own clock
 * (20 MHz against the 21.477272 MHz master, cx4.c kSnesMasterHz/kCx4Hz): no event cuts it in the old core. (The fpga reference's other
 * differences, bus access cost `wait` vs `1 + wait` for $2E/$2F reads and the 512-byte page loads, are instruction/bus costs for the chips
 * agent's table, not DMA.) */
#include "dma_shape.h"
#include "device_shapes.h"
#include <string.h>

static const DmaShape s_cx4_bsnes[1] = {
  { .name = "cx4.dma", .unit_kind = QM_UNIT_DMA_CX4, .edge_granularity = DMA_EDGE_NONE,
    .flags = DMA_F_OWN_CLOCK, .overrides = DMA_OV_SLOT_LENGTH | DMA_OV_BUS_LOCK | DMA_OV_TRANSFER_BYTE,
    .clock_num = 21477272, .clock_den = 20000000,
    .access_base = 1, .src_adjust_dst_ram = 0, .src_adjust_min_wait = 1,
    .cut_setup = 0, .cut_slot = 0, .cut_end = 0,
    /* bsnes processor/hg51b/hg51b.cpp:19-23: wait(address) is 1 + the wait register for the ROM or the cartridge RAM and 0 for any other address (the data RAM, I/O); cx4.c returns 1 */
    .native = { .device = { .access_other_adjust = -1 }, .source = "bsnes hg51b.cpp:19-23 (an access outside ROM and RAM takes 0 Cx4 clocks; the old core charges 1)" } },
};
static const DmaShape s_cx4_fpga[1] = {
  { .name = "cx4.dma", .unit_kind = QM_UNIT_DMA_CX4, .edge_granularity = DMA_EDGE_NONE,
    .flags = DMA_F_OWN_CLOCK, .overrides = DMA_OV_SLOT_LENGTH | DMA_OV_BUS_LOCK | DMA_OV_TRANSFER_BYTE,
    .clock_num = 21477272, .clock_den = 20000000,
    .access_base = 1, .src_adjust_dst_ram = -1, .src_adjust_min_wait = 1,
    .cut_setup = 0, .cut_slot = 0, .cut_end = 0 },
};
/* mesence (MesenCE Cx4.cpp:216-263 ProcessDma / GetAccessDelay): per byte Step(delay(source)), read, Step(delay(dest)), write; delay = 1 + the region's wait for ROM and save RAM, 1 for anything
 * else (262: the data RAM costs 1, no adjustment as in bsnes' -1 or the fpga's source adjust). The clock is 20,000,000 against 21,477,270 (Cx4.cpp:58, SnesConsole.cpp:214). The transfer yields to
 * the target cycle after every byte (240-242): slot-boundary edges (the leaf core runs it whole: needs-approval). The lock rule (equal handler types, or a ROM destination, 225-232) is
 * device code under DMA_OV_BUS_LOCK; it differs from the leaf for RAM->ROM and DRAM->ROM (behavior, needs-approval). */
static const DmaShape s_cx4_mesence[1] = {
  { .name = "cx4.dma", .unit_kind = QM_UNIT_DMA_CX4, .edge_granularity = DMA_EDGE_SLOT,
    .flags = DMA_F_OWN_CLOCK, .overrides = DMA_OV_SLOT_LENGTH | DMA_OV_BUS_LOCK | DMA_OV_TRANSFER_BYTE,
    .clock_num = 21477270, .clock_den = 20000000,
    .access_base = 1, .src_adjust_dst_ram = 0, .src_adjust_min_wait = 1,
    .cut_setup = 0, .cut_slot = QM_ANY_EVENT, .cut_end = 0,   /* step edges (spec 5.3): the target is tested after every byte (cut_slot); the boundary between a byte's source and destination Step, and the set-up and end, are not cuttable (0) */
    /* the byte is two Steps (233-236, source then destination); the target is tested only after the byte (240-242): the boundary after step 1 is explicitly not cuttable */
    .native = { .steps = { .n = 1, .row = { { .after_step = 1, .cut_mask = 0 } } }, .device = { .access_other_adjust = 0 }, .source = "MesenCE Cx4.cpp:251-263 GetAccessDelay (1 + wait for ROM and save RAM, else 1), ProcessDma 216-249" } },
};
static const DmaShape *cx4_rows(ShapeRef ref) { return ref == SHAPE_REF_FPGA ? s_cx4_fpga : ref == SHAPE_REF_MESENCE ? s_cx4_mesence : s_cx4_bsnes; }
const DmaShape *cx4_dma_shapes(ShapeRef ref, unsigned *n) { if (n) *n = 1; return cx4_rows(ref); }
uint64_t cx4_dma_shapes_hash(ShapeRef ref) { return dma_shape_set_hash(cx4_rows(ref), 1); }
int cx4_dma_shapes_register_mesence(void) {
  static QmShapeTable tab;
  if (!tab.name) dma_shape_table(&tab, "cx4.dma.mesence", s_cx4_mesence, 1, cx4_dma_shapes_hash(SHAPE_REF_MESENCE));
  return device_shape_register("cx4", SHAPE_REF_MESENCE, &tab);
}
int cx4_dma_shapes_register(void) {
  static QmShapeTable tab[SHAPE_REF_COUNT];
  static char name[SHAPE_REF_COUNT][24];
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    if (!tab[r].name) {
      strcpy(name[r], r == SHAPE_REF_FPGA ? "cx4.dma.fpga" : "cx4.dma.bsnes");
      dma_shape_table(&tab[r], name[r], cx4_dma_shapes((ShapeRef)r, NULL), 1, cx4_dma_shapes_hash((ShapeRef)r));
    }
    bad |= device_shape_register("cx4", (ShapeRef)r, &tab[r]);
  }
  return bad;
}

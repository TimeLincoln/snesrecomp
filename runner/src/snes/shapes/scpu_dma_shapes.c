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
    .cut_setup = CUT_HALTS, .cut_slot = CUT_HALTS, .cut_end = CUT_HALTS,
    /* native columns (bsnes source, complete: cpu/timing.cpp, cpu/dma.cpp). Landing: an HDMA request is served by the nested dmaEdge() after the set-up step<8> (dma.cpp:19,
     * timing.cpp:179: dmaTransferring is not yet set, so age != 0 suffices), after each channel's step<8> (dma.cpp:111) and each byte (dma.cpp:117) with age >= 16 (dmaTransferring,
     * timing.cpp:213-217), never in the tail (a step(uint) with no edge after it). The refresh is checked after every step (timing.cpp:53): the align step, the set-up step<8>, a channel's
     * step<8>, a byte's two step<4> (dma.cpp:64-69), the tail step. Same edge: HDMA first (timing.cpp:170-190), then the DMA realigns (timing.cpp:197). */
    .native = { .landing = { .land = { { DMA_LAND_PART_END, DMA_LAND_SLOT, DMA_LAND_NONE }, { DMA_LAND_STEP, DMA_LAND_STEP, DMA_LAND_STEP } },
                             .min_age = { { 1, 16, 0 }, { 0, 0, 0 } }, .slot_step = 4, .channel_step = 8 },
                .same_edge = { 1, 1, 0, 1 },
                .source = "MOVED (landing, nested, same_edge) to the execution model (ShapeModel.scpu->dma_native, bsnes v115: no request age, no nested alignment): not read by the new core's board. Was: bsnes cpu/timing.cpp:53,165-216, cpu/dma.cpp:16-122 (complete source)" } },
  { .name = "scpu.hdma", .unit_kind = QM_UNIT_DMA_HDMA, .edge_granularity = DMA_EDGE_NONE,
    .flags = DMA_F_HALTS_CPU | DMA_F_START_NEEDS_EDGE | DMA_F_PER_LINE,
    .overrides = DMA_OV_TRANSFER_BYTE | DMA_OV_START_PLACE,
    .clock_num = 1, .clock_den = 1,
    .align_grid = 8, .setup_clocks = 8, .setup_unplaced = 18, .edge_write_end = 0, .edge_next = 0, .edge_preempted = 0,
    .channel_clocks = 8, .slot_clocks = 8,
    .reload_indirect_clocks = 16, .terminated_reads_alone = 1, .terminated_reads_later = 2, .init_terminated_reads_later = 2, .halt_overhead_unplaced = 18,
    .unit_bytes = MODE_BYTES, .b_offset = MODE_OFFS,
    .end_grid_preempted = 1,
    .cut_setup = 0, .cut_slot = 0, .cut_end = 0,   /* an HDMA is atomic in the old core (snes.c: "refresh inside an HDMA is not modeled as a cut") */
    /* native columns: a refresh cuts an HDMA at any step end (the counter read, indirect reads and bytes are readA = two step<4> each; dma.cpp:64-69; the fixed part and the align and
     * tail steps are one step each), also when it runs nested; an HDMA does not cut an HDMA. Nested charge (timing.cpp:173-190, dma.cpp:35-41, complete source): an align step
     * `step(8 - dmaCounter())` that is NOT added to counter.dma (8 clocks at a slot boundary), then `counter.dma += 8; step<8,0>()` and the work, both counted in the host's
     * tail rounding, and no tail. The partial copy of bsnes lacked the align step (it charged 8 + work). */
    .native = { .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE }, { DMA_LAND_STEP, DMA_LAND_STEP, DMA_LAND_STEP } }, .slot_step = 4, .channel_step = 4 },
                .nested = { 1, 8, 0, 1, 0 }, .same_edge = { 1, 0, 1, 0 },
                .source = "MOVED (landing, nested, same_edge) to the execution model (ShapeModel.scpu->dma_native, bsnes v115: no request age, no nested alignment): not read by the new core's board. Was: bsnes cpu/timing.cpp:53,165-216, cpu/dma.cpp:28-41,64-69 (complete source)" } },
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
  /* native columns, fpga (facts/dma-fpga-sim.md "HDMA", hdmadma 40 tests): MEASURED: an HDMA request during a general DMA is serviced as an H block of 24-25 clocks (1 channel mode 0:
   * 9 + 8 + 8) at the next slot boundary, no alignment and no tail beyond it; a refresh inside a long DMA lands on an 8-clock slot boundary. ASSUMED (not measured): the set-up and
   * tail parts (the part end), the age rule (none), that the nested clocks count in the resume rounding (as the refresh's do), a refresh cutting an HDMA (atomic, as the old core),
   * the same-edge order (HDMA first, nested charge, the DMA realigns: "HDMA during a pending general DMA" was not measured). */
  memset(&s_scpu_fpga[0].native, 0, sizeof s_scpu_fpga[0].native); memset(&s_scpu_fpga[1].native, 0, sizeof s_scpu_fpga[1].native);
  s_scpu_fpga[0].native = (DmaNative){ .landing = { .land = { { DMA_LAND_PART_END, DMA_LAND_SLOT, DMA_LAND_NONE }, { DMA_LAND_PART_END, DMA_LAND_SLOT, DMA_LAND_PART_END } } },
                                       .same_edge = { 1, 1, 0, 1 },
                                       /* the family rules: fpga-sim overnight (MiSTer 3ac236a, results/SUMMARY.md) dmasame: the line HDMA cuts its channel's DMA in 16/16
                                        * runs, DAS = N - k exactly, one halt; dmajoin: an HDMA request after the $420B write's end runs in the DMA's halt (one halt), a
                                        * write ending 8-10 clocks before the HDMA start joins the HDMA's halt, 0-2 clocks before gives two halts (join_lead 1); dmastale: no
                                        * stale-acceptance effect. MiSTer rtl/CPU.vhd (not measured): HDS_INIT :1065 clears MDMAEN of the enabled channels (cancel_init),
                                        * DS_TRANSFER :985-1012 tests MDMAEN before every byte (no byte after a cut at the overhead edge), DS_IDLE :977-982 starts only with
                                        * MDMAEN set (an emptied DMA does not halt), the tail is the CPU's resume (no HDMA tail of its own) */
                                       .family = { .defined = 1, .cancel_init = 1, .cancel_line = 1, .keep_one_byte = 0, .das_residue = 0, .cut_hdma_tail = 0, .empty_halts = 0,
                                                   .join = DMA_JOIN_EDGE, .join_lead = 1, .carried_counter = 0, .stale_accept = 0 },
                                       .source = "facts/dma-fpga-sim.md: slot landing measured (hdmadma, refresh in long DMA); set-up/end parts, ages, same-edge assumed; family: fpga-sim overnight dmasame/dmajoin/dmastale measured, cancel_init/keep_one_byte/empty_halts from MiSTer rtl/CPU.vhd" };
  s_scpu_fpga[1].native = (DmaNative){ .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE }, { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE } } },
                                       .nested = { 1, 0, 0, 1, 0 }, .same_edge = { 1, 0, 1, 0 },
                                       .source = "facts/dma-fpga-sim.md: nested H block 9 + work with no alignment measured; rounding, refresh-in-HDMA, same-edge assumed" };
  s_fpga_built = 1;
}
/* The mesence set (MesenCE, behavior only; each line cites SnesDmaController.cpp unless stated). Same costs as the old columns: align 8 - (clock & 7) (SyncStartDma :210-214), set-up 8 (:373 area:
 * `SyncStartDma(); IncMasterClock8()`), a channel 8 + 8 per byte (RunDma :74-107), HDMA fixed 8 + 8 per counter read and unit byte, 16 for a new indirect address (:109-178, :249-350), the tail
 * `speed - counter % speed` with the speed of the cycle being resumed (SyncEndDma :217-222) = end_grid_preempted. A refresh stall does not enter the counter (refresh_in_resume_rounding 0).
 * NATIVE differences from bsnes (all TIMING): (1) HDMA seen at ProcessPendingTransfers calls only (after the set-up, after each channel's 8, after each byte: :380-417), and each request first
 * costs one call (_dmaStartDelay, :364-371): it takes the bus at the SECOND call at or after the request: slots part, step 8, min_age 8; not in the set-up part (its only call is the set-up end,
 * which consumes the delay), not in the tail. bsnes: age 16 in the byte loop, the set-up end at age 1. (2) A refresh fires from Exec's 2-clock step (SnesMemoryManager.cpp:206-222) wherever the
 * clock is, align and tail included: ANY in all parts (bsnes: step ends). (3) An HDMA inside a DMA: no alignment, `8 + work` counted in the host counter, no tail (:258-263 needSync false) = the
 * bsnes nested charge without its align step. (4) An HDMA with a pending general DMA is NOT stand-alone: the $420B write sets DmaActive when it executes (:422-426), so an HDMA that runs after it has
 * needSync false (:258-263) = the nested charge, and the two requests arm one start delay and are served one per call, the HDMA first (:364-371, :380-417): same_edge.shared_delay (the DMA follows by a
 * whole cycle; dma_shape_shared_start). An HDMA that runs before the write is stand-alone (align and tail of its own). */
static DmaShape s_scpu_mesence[2];
static int s_mesence_built;
static void build_mesence(void) {
  if (s_mesence_built) return;
  memcpy(s_scpu_mesence, s_scpu, sizeof s_scpu);
  memset(&s_scpu_mesence[0].native, 0, sizeof s_scpu_mesence[0].native); memset(&s_scpu_mesence[1].native, 0, sizeof s_scpu_mesence[1].native);
  s_scpu_mesence[0].native = (DmaNative){
    .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_STEP, DMA_LAND_NONE }, { DMA_LAND_ANY, DMA_LAND_ANY, DMA_LAND_ANY } }, .min_age = { { 0, 8, 0 }, { 0, 0, 0 } }, .slot_step = 8, .channel_step = 8 },
    .same_edge = { 1, 1, 0, 1, 1 },
    /* the family rules: :139-145 InitHdmaChannels and :274 ProcessHdmaChannels clear DmaActive (init: enabled channels, line: active); RunDma :83-102:
     * TransferSize-- before ProcessPendingTransfers, the loop tests DmaActive after the byte (one byte after an overhead-edge cut, DAS = N - k);
     * :258-263 needSync is false while a channel is active (a nested HDMA has no tail of its own); :391-414 a DMA with no channel still runs
     * SyncStartDma + 8 + SyncEndDma (it halts); one request per call (the shared start delay above, no join); no acceptance flag to go stale. */
    .family = { .defined = 1, .cancel_init = 1, .cancel_line = 1, .keep_one_byte = 1, .das_residue = 0, .cut_hdma_tail = 0, .empty_halts = 1,
                .join = DMA_JOIN_NONE, .join_lead = 0, .carried_counter = 0, .stale_accept = 0 },
    .source = "MesenCE SnesDmaController.cpp:74-107,139-145,210-222,258-263,274,380-417, SnesMemoryManager.cpp:194-222" };
  s_scpu_mesence[1].init_terminated_reads_later = 1;   /* gap 6: InitHdmaChannels :139-156 reads the counter and ONE byte of a terminated indirect channel, a later channel or not */
  s_scpu_mesence[1].native = (DmaNative){
    .landing = { .land = { { DMA_LAND_NONE, DMA_LAND_NONE, DMA_LAND_NONE }, { DMA_LAND_ANY, DMA_LAND_ANY, DMA_LAND_ANY } } },
    .nested = { 1, 0, 0, 1, 0 }, .same_edge = { 1, 0, 1, 0 },
    .source = "MesenCE SnesDmaController.cpp:249-350 (needSync false when a channel is active: no align, no tail), :380-417" };
  s_mesence_built = 1;
}
const DmaShape *scpu_dma_shapes(ShapeRef ref, unsigned *n) {
  if (n) *n = 2;
  build_fpga(); build_mesence();
  return ref == SHAPE_REF_FPGA ? s_scpu_fpga : ref == SHAPE_REF_MESENCE ? s_scpu_mesence : s_scpu;
}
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
  static QmShapeTable mtab;   /* the mesence set: SHAPE_REF_COUNT stays 2, so it is registered by name here */
  if (!mtab.name) dma_shape_table(&mtab, "scpu.dma.mesence", scpu_dma_shapes(SHAPE_REF_MESENCE, NULL), 2, scpu_dma_shapes_hash(SHAPE_REF_MESENCE));
  bad |= device_shape_register("scpu", SHAPE_REF_MESENCE, &mtab);
  bad |= device_shape_mark("scpu", SHAPE_REF_MESENCE, DSS_F_EXPERIMENTAL, "mesence", NULL);   /* experimental; referee: MesenCE */
  return bad;
}

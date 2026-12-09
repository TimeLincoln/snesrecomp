#include "sdd1_timing.h"
#include "device_shapes.h"

#define E(i, nm, anc, un, fl, due_, len_, vis_, cnt_, src) \
  [i] = { (i), (anc), (un), 0, (fl), 0, (due_), (len_), (vis_), 0, 0, (cnt_), 0, 0, (nm), (src) }
#define NM DEV_F_NOT_MODELED
static const DevEntry s_entries[SDD1_E_COUNT] = {
  E(SDD1_E_ARM, "arm", DEV_A_WRITE, DEV_U_MASTER, 0, 0, 0, 0, 0,
    "measured: sdd1_timing_test (sdd1_dma_init active at once when $4800 & $4801 select the channel); sdd1.c:sdd1_dma_init:641, dma.c:718"),
  E(SDD1_E_FIRST_BYTE, "first_byte", DEV_A_START_CYCLE, DEV_U_MASTER, NM, 0, 0, 0, 0,
    "measured: sdd1_timing_test (the first byte is returned by the first request, no clock input exists); sdd1.c:sdd1_dma_get_byte:665, sdd1_sync:548 no-op"),
  E(SDD1_E_OUTPUT_RATE, "output_rate", DEV_A_NONE, DEV_U_BYTE, NM, 0, 0, 0, 0,
    "measured: sdd1_timing_test (every requested byte is available; 0/0 = unbounded); sdd1.c:sdd1_dma_get_byte:665 (whole block decoded on the first request)"),
  E(SDD1_E_DMA_STALL, "dma_stall", DEV_A_NONE, DEV_U_MASTER, NM, 0, 0, 0, 0,
    "measured: sdd1_timing_test; dma.c:351 reads the byte with no wait"),
  E(SDD1_E_MMC_WRITE, "mmc_write", DEV_A_WRITE, DEV_U_MASTER, 0, 0, 0, 0, 0,
    "measured: sdd1_timing_test (register state at the write); sdd1.c:sdd1_write; matches the FPGA RTL (facts/sdd1-fpga-sim.md: next bus cycle)"),
};
static DevTable s_t[DEV_REFS];
static int s_ready;
static void init(void) {
  if (s_ready) return;
  dev_table_init(&s_t[DEV_REF_BSNES], "sdd1-rate/bsnes", DEV_REF_BSNES, QM_SHAPE_EVENT, s_entries, SDD1_E_COUNT);
  dev_table_init(&s_t[DEV_REF_FPGA], "sdd1-rate/fpga", DEV_REF_FPGA, QM_SHAPE_EVENT, s_entries, SDD1_E_COUNT);
  s_ready = 1;
}
const DevTable *sdd1_rate_table(DevRef r) { init(); return &s_t[r]; }
const QmShapeTable *sdd1_rate_shapes(DevRef r) { return &sdd1_rate_table(r)->qm; }
uint64_t sdd1_bytes_ready_clocks(DevRef r, uint32_t bytes) {
  const DevTable *t = sdd1_rate_table(r);
  const DevEntry *rate = dev_entry(t, SDD1_E_OUTPUT_RATE);
  uint64_t c = dev_entry(t, SDD1_E_FIRST_BYTE)->due;
  if (rate->count && rate->length) c += ((uint64_t)bytes * rate->length + rate->count - 1) / rate->count;   /* unbounded: nothing added */
  return c;
}

/* Registers the table(s) in the device's set (device_shapes.h): the EVENT class. */
int sdd1_timing_register(void) {
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    bad |= device_shape_register("sdd1", (ShapeRef)r, sdd1_rate_shapes((DevRef)r));
  }
  return bad;
}

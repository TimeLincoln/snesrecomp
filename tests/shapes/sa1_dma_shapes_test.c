/* The SA-1's DMA shapes (runner/src/snes/shapes/sa1_dma_shapes.c) against sa1.c itself, built into the test like tests/sa1/sa1_dma_test.c.
 * Run once per SNESRECOMP_SA1_TIMING mode (accurate, fast, hybrid): accurate probes the bus-master transfer (slot per kind, first ROM word
 * lead, both with no S-CPU cycle logged), every mode probes dma_normal's per-byte clocks (extra_cycles) and the conversion DMA's zero charge.
 * Units: SA-1 clocks (2 master clocks); the table's slot_by_kind/lead_by_kind are in them. */
#define main sa1_dma_main
#include "../sa1/sa1_dma_test.c"
#undef main
#include "snes/shapes/device_shapes.h"
#include "snes/shapes/dma_shape.h"
#include <inttypes.h>

/* tier2_capture.c (and its sha256 dependency) is not linked: the capture is off */
int g_tier2_capture_active;
void tier2_capture_cpu_instruction(uint8_t processor, uint32_t pc, uint8_t mx, uint8_t emulation, unsigned guest_cycles) { (void)processor; (void)pc; (void)mx; (void)emulation; (void)guest_cycles; }

#define PIN_SA1_DMA_FPGA_HASH 0x56f71c27d5ab4febull
#define PIN_SA1_DMA_HASH 0ull   /* bsnes: re-pinned in the pin commit */

/* the old core's values are the fpga row (the bsnes row follows the bsnes source: dma_bsnes_source_test) */
static const DmaShape *shape(uint8_t kind) { unsigned n; const DmaShape *t = sa1_dma_shapes(SHAPE_REF_FPGA, &n); return dma_shape_find(t, n, kind); }

static long long transfer_n(uint8_t dcnt, unsigned count) {
  static uint8_t bw[BWRAM_SIZE];
  Sa1 *chip = boot(bw, NULL, 0);
  sa1_sync(chip, 100);
  const uint8_t source = dcnt & 3;
  io_write_sa1(chip, 0x2230, dcnt);
  io_write_sa1(chip, 0x2238, (uint8_t)count); io_write_sa1(chip, 0x2239, (uint8_t)(count >> 8));
  io_write_sa1(chip, 0x2232, 0x00); io_write_sa1(chip, 0x2233, source == 0 ? 0x90 : 0x01); io_write_sa1(chip, 0x2234, 0x00);
  io_write_sa1(chip, 0x2235, 0x00); io_write_sa1(chip, 0x2236, 0x02);
  if (dcnt & DST_BW) io_write_sa1(chip, 0x2237, 0x00);
  for (uint64_t t = 101; chip->dma.active && t < 20000; t++) sa1_sync(chip, t);
  long long cycles = chip->dma.active ? -1 : (long long)(chip->dma.end - chip->dma.start) / 2;
  sa1_destroy(chip);
  return cycles;
}

/* dma_normal's charge: SA-1 clocks added per byte (extra_cycles), by the kind of the transfer */
static long long normal_charge(uint8_t dcnt, unsigned count) {
  static uint8_t bw[BWRAM_SIZE];
  Sa1 *chip = boot(bw, NULL, 0);
  sa1_sync(chip, 100);
  const uint8_t source = dcnt & 3;
  const uint64_t before = chip->extra_cycles;
  io_write_sa1(chip, 0x2230, dcnt);
  io_write_sa1(chip, 0x2238, (uint8_t)count); io_write_sa1(chip, 0x2239, 0);
  io_write_sa1(chip, 0x2232, 0x00); io_write_sa1(chip, 0x2233, source == 0 ? 0x90 : 0x01); io_write_sa1(chip, 0x2234, 0x00);
  io_write_sa1(chip, 0x2235, 0x00); io_write_sa1(chip, 0x2236, 0x02);
  if (dcnt & DST_BW) io_write_sa1(chip, 0x2237, 0x00);
  const long long got = (long long)(chip->extra_cycles - before);
  sa1_destroy(chip);
  return got;
}

int main(void) {
  fill_rom();
  const DmaShape *n = shape(QM_UNIT_DMA_SA1), *cc = shape(QM_UNIT_DMA_SA1_CC);
  check(n && cc, "both SA-1 entries exist");
  /* kinds: 1 ROM->I-RAM, 2 ROM->BW-RAM, 3 I-RAM->BW-RAM, 4 BW-RAM->I-RAM; 0 = no bus-master kind (I-RAM->I-RAM, BW-RAM->BW-RAM) */
  const uint8_t dcnt[5] = { DMA_EN | SRC_I, DMA_EN, DMA_EN | DST_BW, DMA_EN | SRC_I | DST_BW, DMA_EN | SRC_BW };
  if (sa1_timing() == SA1_TIMING_ACCURATE) {
    for (unsigned k = 1; k < 5; k++)
      for (unsigned count = 1; count <= 40; count += 13) {
        const long long want = n->lead_by_kind[k] + (long long)count * n->slot_by_kind[k];
        const long long got = transfer_n(dcnt[k], count);
        if (got != want) fprintf(stderr, "kind %u count %u: sa1.c %lld table %lld\n", k, count, got, want);
        check(got == want, "bus-master transfer clocks = lead + count * slot (table)");
      }
  }
  /* the per-byte clocks dma_normal charges (the only model of the fast/hybrid modes, and of kind 0 in accurate) */
  for (unsigned k = 0; k < 5; k++) {
    if (sa1_timing() == SA1_TIMING_ACCURATE && k) continue;   /* the bus master runs instead */
    const long long got = normal_charge(dcnt[k], 16);
    if (got != 16ll * n->slot_by_kind[k]) fprintf(stderr, "kind %u: dma_normal %lld table %lld\n", k, got, 16ll * n->slot_by_kind[k]);
    check(got == 16ll * n->slot_by_kind[k], "dma_normal charge per byte = slot_by_kind");
  }
  /* character conversion charges nothing */
  { static uint8_t bw[BWRAM_SIZE];
    Sa1 *chip = boot(bw, NULL, 0);
    const uint64_t before = chip->extra_cycles, clock = chip->master_clock;
    dma_cc2_line(chip);
    (void)dma_cc1_read(chip, 0x400000u);
    check(chip->extra_cycles == before && chip->master_clock == clock && (cc->flags & DMA_F_NO_BUS_CLOCKS) && cc->slot_clocks == 0, "character conversion charges no clock (table: NO_BUS_CLOCKS)");
    sa1_destroy(chip); }
  check(!(n->flags & DMA_F_HALTS_CPU) && (n->flags & DMA_F_OWN_CLOCK) && n->clock_num == 2 && n->clock_den == 1 && n->edge_granularity == DMA_EDGE_NONE, "SA-1 DMA: own clock, no S-CPU halt, 2 master clocks per clock, no event cuts");
  check(!(n->cut_slot | n->cut_setup | n->cut_end | cc->cut_slot), "no event kind cuts an SA-1 transfer");
  /* descriptors */
  device_shape_registry_clear();
  check(sa1_dma_shapes_register() == 0, "register sa1");
  const QmShapeTable *b = device_shape_find("sa1", SHAPE_REF_BSNES, QM_SHAPE_DMA), *f = device_shape_find("sa1", SHAPE_REF_FPGA, QM_SHAPE_DMA);
  check(b && f && b != f && b->hash != f->hash && sa1_dma_shapes(SHAPE_REF_BSNES, NULL) != sa1_dma_shapes(SHAPE_REF_FPGA, NULL), "own descriptor and storage per reference (the bsnes row has no lead and conflict tests)");
  fprintf(stderr, "sa1 dma hash %016" PRIx64 "\n", sa1_dma_shapes_hash(SHAPE_REF_BSNES));
  fprintf(stderr, "sa1 dma fpga hash %016" PRIx64 "\n", sa1_dma_shapes_hash(SHAPE_REF_FPGA));
  check(sa1_dma_shapes_hash(SHAPE_REF_FPGA) == PIN_SA1_DMA_FPGA_HASH, "the SA-1 DMA fpga (old core) table hash is pinned");
  check(sa1_dma_shapes_hash(SHAPE_REF_BSNES) == PIN_SA1_DMA_HASH, "the SA-1 DMA bsnes table hash is pinned");
  if (fails) return 1;
  printf("sa1_dma_shapes_test (%s): PASS\n", sa1_timing() == SA1_TIMING_ACCURATE ? "accurate" : sa1_timing() == SA1_TIMING_FAST ? "fast" : "hybrid");
  return 0;
}

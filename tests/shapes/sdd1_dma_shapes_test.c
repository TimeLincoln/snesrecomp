/* The S-DD1's DMA shape (runner/src/snes/shapes/sdd1_dma_shapes.c): sdd1.c charges no cycle of its own and dma.c's slot loop does not branch on
 * the chip (dma_transferNextByte slots 8 clocks per byte for any source; the decompressor's byte is read inside it), so every numeric field
 * must equal the S-CPU general DMA's, the differences being the named overrides (byte source, arming). Pins the hash and the registration.
 * Also checks the shared edge helpers on the general entry (slot-boundary list, find_edge parts). */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "snes/shapes/device_shapes.h"
#include "snes/shapes/dma_shape.h"

#define PIN_SDD1_DMA_HASH 0x8360ede87d5214e4ull
static int fails;
static void expect(int ok, const char *what) { if (!ok) { fprintf(stderr, "FAIL: %s\n", what); fails++; } }

int main(void) {
  unsigned ng, ns;
  const DmaShape *all = scpu_dma_shapes(SHAPE_REF_BSNES, &ng);
  const DmaShape *g = dma_shape_find(all, ng, QM_UNIT_DMA_GENERAL);
  const DmaShape *d = sdd1_dma_shapes(SHAPE_REF_BSNES, &ns);
  expect(g && d && ns == 1 && d->unit_kind == QM_UNIT_DMA_SDD1, "entries");
  DmaShape a = *g, b = *d;
  a.name = b.name = ""; a.unit_kind = b.unit_kind = 0; a.overrides = b.overrides = 0;
  expect(!memcmp(&a, &b, sizeof a), "every field but name, kind and overrides equals the general DMA's");
  expect((d->overrides & (DMA_OV_BYTE_SOURCE | DMA_OV_ARM)) == (DMA_OV_BYTE_SOURCE | DMA_OV_ARM) && (d->flags & DMA_F_HALTS_CPU), "S-DD1 DMA halts the S-CPU; overrides byte source and arming");
  expect(sdd1_dma_shapes(SHAPE_REF_FPGA, NULL) == d, "bsnes and fpga share storage");
  /* edges helpers on the general entry */
  QmEdge e[16];
  const unsigned n = dma_shape_slot_edges(g, 14, 5, g->slot_clocks, e, 16);
  expect(n == 6 && e[0].offset == 14 && e[5].offset == 14 + 5 * 8 && e[3].cut_mask == g->cut_slot, "slot-boundary edge list: one per boundary, slot cut mask");
  /* parts: set-up [0,14), slots [14,54), end [54,60): refresh may cut anywhere; a mask without the bit is skipped */
  DmaShape m = *g; m.cut_setup = 0; m.cut_end = 0;
  expect(dma_shape_find_edge(&m, 3, 14, 54, 60, QM_EVENT_HALT_REFRESH) == 14, "set-up not cuttable: the edge is the slots' start");
  expect(dma_shape_find_edge(&m, 56, 14, 54, 60, QM_EVENT_HALT_REFRESH) == UINT64_MAX, "end not cuttable and nothing after: no edge");
  m.edge_granularity = DMA_EDGE_SLOT;
  expect(dma_shape_find_edge(&m, 15, 14, 54, 60, QM_EVENT_HALT_HDMA) == 22, "slot granularity: the next slot boundary");
  /* QmShapeTable view */
  QmShapeTable t;
  dma_shape_table(&t, "sdd1.dma", d, ns, sdd1_dma_shapes_hash(SHAPE_REF_BSNES));
  expect(t.cls == QM_SHAPE_DMA && t.count == 1 && qm_shape_lookup(&t, QM_UNIT_DMA_SDD1, 0) == d && !qm_shape_lookup(&t, QM_UNIT_DMA_SA1, 0), "QmShapeTable lookup by unit kind");
  device_shape_registry_clear();
  expect(sdd1_dma_shapes_register() == 0 && device_shape_find("sdd1", SHAPE_REF_FPGA, QM_SHAPE_DMA), "register sdd1");
  fprintf(stderr, "sdd1 dma hash %016" PRIx64 "\n", sdd1_dma_shapes_hash(SHAPE_REF_BSNES));
  expect(sdd1_dma_shapes_hash(SHAPE_REF_BSNES) == PIN_SDD1_DMA_HASH, "the S-DD1 DMA table hash is pinned");
  if (fails) return 1;
  puts("sdd1_dma_shapes_test: PASS");
  return 0;
}

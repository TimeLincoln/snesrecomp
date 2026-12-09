/* The S-DD1's DMA shape (device "sdd1"): a general DMA whose source bytes come from the decompressor. The old core charges no cycle of its
 * own for the chip (sdd1.c has no clock charge; dma.c dma_transferByte reads sdd1_dma_get_byte inside the same 8-clock slot), so the numbers
 * are the S-CPU general DMA's and the difference is two named overrides: the byte source and the arming (enable bits $4800/$4801 per channel
 * with a $C0-$FF source window, dma.c dma_startDma). Copied from the S-CPU's entry at registration time so the two cannot drift: a test pins
 * the equality of every numeric field. */
#include "dma_shape.h"
#include "device_shapes.h"
#include <string.h>

static DmaShape s_sdd1[1], s_sdd1_mes[1];
static int s_built;
static void build(void) {
  if (s_built) return;
  unsigned n; const DmaShape *all = scpu_dma_shapes(SHAPE_REF_BSNES, &n);
  const DmaShape *g = dma_shape_find(all, n, QM_UNIT_DMA_GENERAL);
  s_sdd1[0] = *g;
  s_sdd1[0].name = "sdd1.dma";
  s_sdd1[0].unit_kind = QM_UNIT_DMA_SDD1;
  s_sdd1[0].overrides |= DMA_OV_BYTE_SOURCE | DMA_OV_ARM;
  /* mesence: the S-CPU mesence general row (MesenCE's DMA, SnesDmaController.cpp:74-110) plus the same two overrides; the decompressor charges no clock (Sdd1Mmc.cpp:44-75) */
  const DmaShape *gm = dma_shape_find(scpu_dma_shapes(SHAPE_REF_MESENCE, &n), n, QM_UNIT_DMA_GENERAL);
  s_sdd1_mes[0] = *gm;
  s_sdd1_mes[0].name = "sdd1.dma";
  s_sdd1_mes[0].unit_kind = QM_UNIT_DMA_SDD1;
  s_sdd1_mes[0].overrides |= DMA_OV_BYTE_SOURCE | DMA_OV_ARM;
  s_built = 1;
}
const DmaShape *sdd1_dma_shapes(ShapeRef ref, unsigned *n) { build(); if (n) *n = 1; return ref == SHAPE_REF_MESENCE ? s_sdd1_mes : s_sdd1; }
uint64_t sdd1_dma_shapes_hash(ShapeRef ref) { build(); return dma_shape_set_hash(ref == SHAPE_REF_MESENCE ? s_sdd1_mes : s_sdd1, 1); }
int sdd1_dma_shapes_register_mesence(void) {
  static QmShapeTable tab;
  build();
  if (!tab.name) dma_shape_table(&tab, "sdd1.dma.mesence", s_sdd1_mes, 1, sdd1_dma_shapes_hash(SHAPE_REF_MESENCE));
  return device_shape_register("sdd1", SHAPE_REF_MESENCE, &tab);
}
int sdd1_dma_shapes_register(void) {
  static QmShapeTable tab[SHAPE_REF_COUNT];
  static char name[SHAPE_REF_COUNT][24];
  int bad = 0;
  build();
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    if (!tab[r].name) {
      strcpy(name[r], r == SHAPE_REF_FPGA ? "sdd1.dma.fpga" : "sdd1.dma.bsnes");
      dma_shape_table(&tab[r], name[r], sdd1_dma_shapes((ShapeRef)r, NULL), 1, sdd1_dma_shapes_hash((ShapeRef)r));
    }
    bad |= device_shape_register("sdd1", (ShapeRef)r, &tab[r]);
  }
  return bad;
}

/* both mesence tables of the device in one call (here, not in sdd1_timing.c, so the rate table links without the DMA machinery) */
int sdd1_mesence_register(void) {
  int bad = device_shape_register("sdd1", SHAPE_REF_MESENCE, sdd1_rate_shapes(DEV_REF_MESENCE));
  bad |= sdd1_dma_shapes_register_mesence();
  bad |= device_shape_mark("sdd1", SHAPE_REF_MESENCE, DSS_F_EXPERIMENTAL, "mesence", NULL);
  return bad;
}

/* The S-DD1's mesence tables registered together: the event rows (sdd1_timing.c) and the DMA row (sdd1_dma_shapes.c). Its own file so that each of those two links without the other. */
#include "dma_shape.h"
#include "device_shapes.h"
#include "sdd1_timing.h"

int sdd1_mesence_register(void) {
  int bad = device_shape_register("sdd1", SHAPE_REF_MESENCE, sdd1_rate_shapes(DEV_REF_MESENCE));
  bad |= sdd1_dma_shapes_register_mesence();
  bad |= device_shape_mark("sdd1", SHAPE_REF_MESENCE, DSS_F_EXPERIMENTAL, "mesence", NULL);
  return bad;
}

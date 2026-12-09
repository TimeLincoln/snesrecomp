/* sdd1_timing.h: the S-DD1 decompressor as data the S-DD1 DMA variant reads (QM_SHAPE_DMA class): when the first byte is ready
 * after the arming write, the output rate, the stall it puts on the DMA it feeds, and when the MMC window writes take effect.
 * The old core decompresses instantly (sdd1.c: the whole block on the first byte request, sdd1_sync is a no-op) at both timing
 * references; the MiSTer RTL numbers are in the gap list, not here (the tables equal what the old core does). */
#ifndef SNES_SHAPES_SDD1_TIMING_H
#define SNES_SHAPES_SDD1_TIMING_H
#include "dev_shape.h"

enum Sdd1Entry {
  SDD1_E_ARM = 0,            /* $4800 & $4801 bits: the channel is armed at the S-CPU's write; the DMA start opens the session */
  SDD1_E_FIRST_BYTE,         /* master clocks from the DMA start to the first decoded byte being available (0: instantly) */
  SDD1_E_OUTPUT_RATE,        /* bytes per master clock the decoder produces: `count` bytes per `length` clocks; 0/0 = unbounded */
  SDD1_E_DMA_STALL,          /* master clocks the DMA is held waiting for the decoder (0: never) */
  SDD1_E_MMC_WRITE,          /* $4804-$4807 write: the window mapping changes at the write, the next read sees it */
  SDD1_E_COUNT
};

const DevTable *sdd1_rate_table(DevRef ref);
const QmShapeTable *sdd1_rate_shapes(DevRef ref);
/* Master clocks until `bytes` decoded bytes are available after the DMA start (from the table). */
uint64_t sdd1_bytes_ready_clocks(DevRef ref, uint32_t bytes);
int sdd1_timing_register(void);
int sdd1_mesence_register(void);   /* the mesence event table and DMA row under ("sdd1", SHAPE_REF_MESENCE), marked experimental; 0 on success */   /* registers into the device's DeviceShapeSet: 0, or -1 when a class slot is taken by another table */
#endif

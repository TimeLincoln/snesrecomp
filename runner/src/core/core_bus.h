/* core_bus.h: the bus the S-CPU wrapper's interpreter reads and writes through. A bus is data: callbacks and a context. The skeleton
 * ships a plain bus (flat 24-bit memory, no registers, no mirrors) for tests and for boards without hardware behind the access; the
 * real WRAM/ROM/register bus is the existing bus code, adapted behind the same struct when the S-CPU class moves over. The bus
 * defines no timing: cycle lengths come from the timing model's bus rows (shape_model.h). */
#ifndef CORE_BUS_H
#define CORE_BUS_H
#include <stdbool.h>
#include <stdint.h>

typedef struct CoreBus {
  void *ctx;
  uint8_t (*read)(void *ctx, uint32_t addr24);
  void (*write)(void *ctx, uint32_t addr24, uint8_t value);
  bool (*peek)(void *ctx, uint32_t addr24, uint8_t *out);   /* no side effects; false where there is nothing to give */
} CoreBus;

typedef struct CorePlainBus { uint8_t *mem; /* 1 << 24 bytes */ } CorePlainBus;
int core_plain_bus_init(CorePlainBus *b, CoreBus *out);   /* 0 on out of memory */
void core_plain_bus_free(CorePlainBus *b);
#endif

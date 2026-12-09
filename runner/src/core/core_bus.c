#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdlib.h>
#include "core_bus.h"

static uint8_t pb_read(void *ctx, uint32_t a) { return ((CorePlainBus *)ctx)->mem[a & 0xffffffu]; }
static void pb_write(void *ctx, uint32_t a, uint8_t v) { ((CorePlainBus *)ctx)->mem[a & 0xffffffu] = v; }
static bool pb_peek(void *ctx, uint32_t a, uint8_t *out) { *out = ((CorePlainBus *)ctx)->mem[a & 0xffffffu]; return true; }

int core_plain_bus_init(CorePlainBus *b, CoreBus *out) {
  b->mem = calloc(1u << 24, 1);
  if (!b->mem) return 0;
  *out = (CoreBus){ b, pb_read, pb_write, pb_peek };
  return 1;
}
void core_plain_bus_free(CorePlainBus *b) { free(b->mem); b->mem = NULL; }
#else
typedef int core_bus_disabled;
#endif

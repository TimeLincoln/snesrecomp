/* One table set per device keyed by class (spec 3.5, 5.1): every module of a device registers its QmShapeTable under the device's
 * name and reference; a class slot holds one table; the S-DD1's DMA entry and its rate (event) table no longer collide. */
#include <stdio.h>
#include <string.h>
#include "device_shapes.h"
#include "scpu_timing.h"
#include "sdd1_timing.h"
#include "dma_shape.h"
#include "halt_shapes.h"
#include "bus_timing.h"

static int fails;
#define expect(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

int main(void) {
  device_shape_registry_clear();
  expect(QM_SHAPE_EVENT != QM_SHAPE_HALT && QM_SHAPE_EVENT != QM_SHAPE_DMA && QM_SHAPE_EVENT != QM_SHAPE_INSN && QM_SHAPE_EVENT < QM_SHAPE_CLASSES, "QM_SHAPE_EVENT is its own class");
  expect(scpu_dma_shapes_register() == 0 && scpu_halt_shapes_register() == 0 && scpu_bus_timing_register() == 0 && scpu_timing_register() == 0, "register the S-CPU modules");
  expect(sdd1_dma_shapes_register() == 0 && sdd1_timing_register() == 0, "register the S-DD1 modules");
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    const ShapeRef ref = (ShapeRef)r;
    const DeviceShapeSet *s = device_shape_set("scpu", ref);
    expect(s && s->ref == ref && !strcmp(s->device, "scpu"), "scpu set");
    expect(s->tables[QM_SHAPE_DMA] && s->tables[QM_SHAPE_HALT] && s->tables[QM_SHAPE_BUS] && s->tables[QM_SHAPE_EVENT] && s->tables[QM_SHAPE_UNIT], "scpu: one table per class");
    expect(s->tables[QM_SHAPE_DMA]->cls == QM_SHAPE_DMA && s->tables[QM_SHAPE_HALT]->cls == QM_SHAPE_HALT && s->tables[QM_SHAPE_EVENT]->cls == QM_SHAPE_EVENT, "each table sits in its own class");
    expect(s->tables[QM_SHAPE_HALT]->hash == scpu_halt_shapes_hash(ref) && s->tables[QM_SHAPE_DMA]->hash == scpu_dma_shapes_hash(ref), "descriptors carry the pinned hashes");
    expect(device_shape_find("scpu", ref, QM_SHAPE_HALT) == s->tables[QM_SHAPE_HALT], "find by class");
    const DeviceShapeSet *d = device_shape_set("sdd1", ref);
    expect(d->tables[QM_SHAPE_DMA] && d->tables[QM_SHAPE_EVENT] && d->tables[QM_SHAPE_DMA] != d->tables[QM_SHAPE_EVENT], "sdd1: DMA entry and rate table in one set");
  }
  expect(device_shape_find("scpu", SHAPE_REF_BSNES, QM_SHAPE_DMA) != device_shape_find("scpu", SHAPE_REF_FPGA, QM_SHAPE_DMA), "own descriptor per reference");
  expect(scpu_dma_shapes_register() == 0, "registering the same table again is idempotent");
  { QmShapeTable other = *device_shape_find("scpu", SHAPE_REF_BSNES, QM_SHAPE_DMA); other.name = "other";
    expect(device_shape_register("scpu", SHAPE_REF_BSNES, &other) == -1, "a different table in a taken class is refused"); }
  expect(device_shape_find("nodev", SHAPE_REF_BSNES, QM_SHAPE_DMA) == NULL, "unknown device");
  if (fails) return 1;
  puts("device_sets_test: PASS");
  return 0;
}

/* Device set metadata (spec 3.6, 6.2): a set names its parent device (the class it overrides), its model source, and carries flags as data.
 * The experimental flag marks a model whose source is not bsnes or the fpga core; tools and the options list read it from the registry,
 * shared code never tests a device name. */
#include <stdio.h>
#include <string.h>
#include "device_shapes.h"

static int fails;
#define expect(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

int main(void) {
  device_shape_registry_clear();
  /* a plain set carries no metadata */
  DeviceShapeSet *plain = device_shape_set("plain", SHAPE_REF_BSNES);
  expect(plain && plain->flags == 0 && plain->source == NULL && plain->parent == NULL, "a new set has no flags, source or parent");
  expect(!device_shape_experimental("plain", SHAPE_REF_BSNES), "a plain set is not experimental");
  expect(!device_shape_experimental("nodev", SHAPE_REF_BSNES), "an unknown device is not experimental");

  expect(device_shape_mark("dev", SHAPE_REF_BSNES, DSS_F_EXPERIMENTAL, "somesource", "base") == 0, "mark a set");
  expect(device_shape_mark("dev", SHAPE_REF_FPGA, DSS_F_EXPERIMENTAL, "somesource", "base") == 0, "mark the other reference");
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    const DeviceShapeSet *s = device_shape_set("dev", (ShapeRef)r);
    expect(s->flags & DSS_F_EXPERIMENTAL, "flag stored");
    expect(!strcmp(s->source, "somesource") && !strcmp(s->parent, "base"), "source and parent stored");
    expect(device_shape_experimental("dev", (ShapeRef)r), "query reports experimental");
  }
  expect(device_shape_mark("dev", SHAPE_REF_BSNES, DSS_F_EXPERIMENTAL, "somesource", "base") == 0, "marking again with the same data is idempotent");
  expect(device_shape_mark("dev", SHAPE_REF_BSNES, 0, "other", "base") == -1, "a different source for a marked set is refused");
  expect(device_shape_mark(NULL, SHAPE_REF_BSNES, 0, "x", NULL) == -1, "NULL device refused");

  char buf[256];
  const int n = device_shape_describe(device_shape_set("dev", SHAPE_REF_BSNES), buf, sizeof buf);
  expect(n > 0 && strstr(buf, "dev/bsnes") && strstr(buf, "experimental") && strstr(buf, "source=somesource") && strstr(buf, "parent=base"), "describe line names device, reference, flag, source, parent");
  device_shape_describe(plain, buf, sizeof buf);
  expect(!strstr(buf, "experimental"), "a plain set's line does not say experimental");

  /* the registry lists every experimental set */
  unsigned seen = 0;
  for (unsigned i = 0; i < device_shape_sets(); i++) { const DeviceShapeSet *s = device_shape_set_at(i); if (s && (s->flags & DSS_F_EXPERIMENTAL)) seen++; }
  expect(seen == 2, "the registry enumerates the two experimental sets");
  if (fails) return 1;
  puts("device_flags_test: PASS");
  return 0;
}

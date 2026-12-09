#include "device_shapes.h"
#include <string.h>
enum { kMaxSets = 64 };
static DeviceShapeSet s_set[kMaxSets];
static unsigned s_n;

DeviceShapeSet *device_shape_set(const char *device, ShapeRef ref) {
  for (unsigned i = 0; i < s_n; i++)
    if (s_set[i].ref == ref && !strcmp(s_set[i].device, device)) return &s_set[i];
  if (s_n >= kMaxSets) return NULL;
  DeviceShapeSet *s = &s_set[s_n++];
  memset(s, 0, sizeof *s);
  s->device = device; s->ref = ref;
  return s;
}
int device_shape_register(const char *device, ShapeRef ref, const QmShapeTable *t) {
  if (!t || (unsigned)t->cls >= QM_SHAPE_CLASSES) return -1;
  DeviceShapeSet *s = device_shape_set(device, ref);
  if (!s) return -1;
  if (s->tables[t->cls]) return s->tables[t->cls] == t ? 0 : -1;   /* idempotent for the same table */
  s->tables[t->cls] = t;
  return 0;
}
const QmShapeTable *device_shape_find(const char *device, ShapeRef ref, QmShapeClass cls) {
  for (unsigned i = 0; i < s_n; i++)
    if (s_set[i].ref == ref && !strcmp(s_set[i].device, device)) return s_set[i].tables[cls];
  return NULL;
}
unsigned device_shape_sets(void) { return s_n; }
void device_shape_registry_clear(void) { s_n = 0; }

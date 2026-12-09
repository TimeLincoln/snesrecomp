#include "device_shapes.h"
#include <string.h>
#include <stdio.h>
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
const DeviceShapeSet *device_shape_set_at(unsigned i) { return i < s_n ? &s_set[i] : NULL; }
int device_shape_mark(const char *device, ShapeRef ref, uint32_t flags, const char *source, const char *parent) {
  if (!device) return -1;
  DeviceShapeSet *s = device_shape_set(device, ref);
  if (!s) return -1;
  const int marked = s->flags || s->source || s->parent;
  if (marked) {
    const int same = s->flags == flags && ((!s->source && !source) || (s->source && source && !strcmp(s->source, source))) &&
                     ((!s->parent && !parent) || (s->parent && parent && !strcmp(s->parent, parent)));
    return same ? 0 : -1;
  }
  s->flags = flags; s->source = source; s->parent = parent;
  return 0;
}
int device_shape_experimental(const char *device, ShapeRef ref) {
  for (unsigned i = 0; i < s_n; i++)
    if (s_set[i].ref == ref && !strcmp(s_set[i].device, device)) return (s_set[i].flags & DSS_F_EXPERIMENTAL) != 0;
  return 0;
}
int device_shape_describe(const DeviceShapeSet *s, char *buf, size_t n) {
  static const char *const cls[QM_SHAPE_CLASSES] = { "insn", "dma", "halt", "event", "unit", "bus" };
  if (!s || !buf || !n) return 0;
  int w = snprintf(buf, n, "%s/%s", s->device, s->ref == SHAPE_REF_FPGA ? "fpga" : "bsnes");
  if (s->parent && w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " parent=%s", s->parent);
  if (s->source && w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " source=%s", s->source);
  if ((s->flags & DSS_F_EXPERIMENTAL) && w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " experimental");
  if (w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " tables=");
  int first = 1;
  for (int c = 0; c < QM_SHAPE_CLASSES && w > 0 && (size_t)w < n; c++)
    if (s->tables[c]) { w += snprintf(buf + w, n - (size_t)w, "%s%s", first ? "" : ",", cls[c]); first = 0; }
  return w;
}

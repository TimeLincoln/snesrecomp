#include "source_summary.h"
#include "device_shapes.h"
#include "../shape65.h"
#include <stdio.h>
#include <string.h>

int shape_source_summary(const ShapeModel *bm, const ShapeModel *tm, char *buf, size_t n) {
  if (!buf || !n) return 0;
  const ShapeRef br = shape_model_ref(bm), tr = shape_model_ref(tm);
  int w = snprintf(buf, n, "sources: behavior=%s timing=%s; borrowed: ", bm->name, tm->name);
  const size_t head = (size_t)w;
  const unsigned nb = shape65_count_borrowed(shape65_for_pair(bm, tm));
  if (nb && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, "scpu.insn cycle-borrowed(%s)=%u", bm->name, nb);
  const char *seen[32]; unsigned nseen = 0;
  for (unsigned i = 0; i < device_shape_sets() && nseen < 32; i++) {
    const DeviceShapeSet *s = device_shape_set_at(i);
    int dup = 0; for (unsigned k = 0; k < nseen; k++) dup |= !strcmp(seen[k], s->device);
    if (dup) continue;
    seen[nseen++] = s->device;
    const DeviceSupport *sup = device_shape_support_of(s->device);
    const int optin = sup && sup->optin_switch && shape_switch_on(sup->optin_switch);
    if (device_shape_use(s->device, br, tr, optin, NULL, 0) == DEV_USE_REFUSED) continue;
    const ShapeSource src = device_shape_resolve(s->device, br, tr);
    if (src.kind != SHAPE_SRC_DEVICE_BORROWED) continue;
    const DeviceShapeSet *own = device_shape_set(s->device, tr);
    unsigned nt = 0; for (int c = 0; c < QM_SHAPE_CLASSES; c++) nt += own && own->tables[c] != NULL;
    if ((size_t)w < n) w += snprintf(buf + w, n - (size_t)w, "%s%s device-borrowed(%s)=%u", (size_t)w > head ? ", " : "", s->device, shape_ref_name(src.timing), nt);
  }
  if ((size_t)w == head && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, "none");
  return w;
}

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
static DeviceSupport s_sup[kMaxSets];
static unsigned s_nsup;
void device_shape_registry_clear(void) { s_n = 0; s_nsup = 0; }
const DeviceSupport *device_shape_support_of(const char *device) {
  for (unsigned i = 0; i < s_nsup; i++) if (!strcmp(s_sup[i].device, device)) return &s_sup[i];
  return NULL;
}
int device_shape_support(const char *device, const char *display, uint32_t native, uint32_t optin, const char *optin_switch) {
  if (!device) return -1;
  const DeviceSupport *o = device_shape_support_of(device);
  if (o) {
    const int same = o->native == native && o->optin == optin && ((!o->optin_switch && !optin_switch) || (o->optin_switch && optin_switch && !strcmp(o->optin_switch, optin_switch)));
    return same ? 0 : -1;
  }
  if (s_nsup >= kMaxSets) return -1;
  s_sup[s_nsup++] = (DeviceSupport){ device, display ? display : device, native, optin & ~native, optin_switch };
  return 0;
}
static void names_of(uint32_t mask, char *out, size_t n, const char *sep) {
  out[0] = 0;
  for (unsigned r = 0; r < SHAPE_MODEL_COUNT; r++) if (mask & DSUP_MODEL(r)) {
    const size_t l = strlen(out);
    snprintf(out + l, n - l, "%s%s", l ? sep : "", shape_ref_name((ShapeRef)r));
  }
}
DeviceUse device_shape_use(const char *device, ShapeRef behavior, ShapeRef timing, int optin_on, char *msg, size_t n) {
  const DeviceSupport *s = device_shape_support_of(device);
  if (msg && n) msg[0] = 0;
  if (!s) return DEV_USE_NATIVE;
  const uint32_t used = DSUP_MODEL(behavior) | DSUP_MODEL(timing), foreign = used & ~s->native;
  char a[96], b[96], c[192];
  if (!foreign) return DEV_USE_NATIVE;
  names_of(foreign, a, sizeof a, "+");
  if (!(foreign & ~(optin_on && s->optin_switch ? s->optin : 0u))) {
    if (msg && n) snprintf(msg, n, "experimental mix (%s under %s): no referee", s->display, a);
    return DEV_USE_OPTIN;
  }
  names_of(s->native, b, sizeof b, "/");
  if (s->optin_switch && s->optin) snprintf(c, sizeof c, "; %s=1 allows an experimental mix with no referee", s->optin_switch);
  else c[0] = 0;
  if (msg && n) snprintf(msg, n, "%s is available only under the %s model (selected: %s)%s", s->display, b, a, c);
  return DEV_USE_REFUSED;
}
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
static ShapeRef set_source_ref(const char *device, ShapeRef ref) {
  for (unsigned i = 0; i < s_n; i++)
    if (s_set[i].ref == ref && !strcmp(s_set[i].device, device)) return s_set[i].source ? shape_ref_parse(s_set[i].source, ref) : ref;
  return ref;
}
ShapeSource device_shape_resolve(const char *device, ShapeRef behavior, ShapeRef timing) {
  ShapeSource r = { set_source_ref(device, behavior), set_source_ref(device, timing), SHAPE_SRC_NATIVE };
  if (r.behavior != behavior || r.timing != timing) r.kind = SHAPE_SRC_DEVICE_BORROWED;
  return r;
}
int device_shape_describe(const DeviceShapeSet *s, char *buf, size_t n) {
  static const char *const cls[QM_SHAPE_CLASSES] = { "insn", "dma", "halt", "event", "unit", "bus" };
  if (!s || !buf || !n) return 0;
  int w = snprintf(buf, n, "%s/%s", s->device, shape_ref_name(s->ref));
  if (s->parent && w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " parent=%s", s->parent);
  if (s->source && w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " source=%s", s->source);
  if ((s->flags & DSS_F_EXPERIMENTAL) && w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " experimental");
  { const DeviceSupport *sup = device_shape_support_of(s->device);
    if (sup && w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, (sup->native & DSUP_MODEL(s->ref)) ? " native" : (sup->optin & DSUP_MODEL(s->ref)) ? " opt-in(%s)" : " unsupported", sup->optin_switch ? sup->optin_switch : ""); }
  { const ShapeSource r = device_shape_resolve(s->device, s->ref, s->ref);
    if (w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " behavior=%s timing=%s%s", shape_ref_name(r.behavior), shape_ref_name(r.timing), r.kind == SHAPE_SRC_DEVICE_BORROWED ? " device-borrowed" : ""); }
  if (w > 0 && (size_t)w < n) w += snprintf(buf + w, n - (size_t)w, " tables=");
  int first = 1;
  for (int c = 0; c < QM_SHAPE_CLASSES && w > 0 && (size_t)w < n; c++)
    if (s->tables[c]) { w += snprintf(buf + w, n - (size_t)w, "%s%s", first ? "" : ",", cls[c]); first = 0; }
  return w;
}

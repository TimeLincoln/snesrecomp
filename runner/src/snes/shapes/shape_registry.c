#include "shape_ref.h"
#include <string.h>
enum { kMax = 64 };
static ShapeSetDesc s_set[kMax];
static unsigned s_n;
int shape_register(const ShapeSetDesc *d) {
  if (shape_find(d->device, d->ref, d->kind) || s_n >= kMax) return -1;
  s_set[s_n++] = *d;
  return 0;
}
const ShapeSetDesc *shape_find(const char *device, ShapeRef ref, ShapeTableKind kind) {
  for (unsigned i = 0; i < s_n; i++)
    if (s_set[i].ref == ref && s_set[i].kind == kind && !strcmp(s_set[i].device, device)) return &s_set[i];
  return NULL;
}
unsigned shape_registered(void) { return s_n; }
void shape_registry_clear(void) { s_n = 0; }

#include <stdlib.h>
ShapePreset shape_preset_from_env(void) {
  const ShapeRef both = shape_ref_parse(getenv("SNESRECOMP_TIMING_REF"), SHAPE_REF_BSNES);
  ShapePreset p = { shape_ref_parse(getenv("SNESRECOMP_BEHAVIOR"), both), shape_ref_parse(getenv("SNESRECOMP_TIMING"), both) };
  return p;
}

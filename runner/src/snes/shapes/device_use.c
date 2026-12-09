/* The environment-facing half of the device support registry (device_shapes.h): which models the switches select now, and the device's own opt-in switch,
 * both through the one resolver of shape_model.h. Kept apart from shape_registry.c so the registry links without the model registry. */
#include "device_shapes.h"
#include "../shape_model.h"

DeviceUse device_shape_use_current(const char *device, char *msg, size_t n) {
  const DeviceSupport *s = device_shape_support_of(device);
  const int on = s && s->optin_switch && shape_switch_on(s->optin_switch);
  return device_shape_use(device, shape_model_ref(shape_behavior_current()), shape_model_ref(shape_model_current()), on, msg, n);
}
ShapeSource device_shape_resolve_current(const char *device) { return device_shape_resolve(device, shape_model_ref(shape_behavior_current()), shape_model_ref(shape_model_current())); }

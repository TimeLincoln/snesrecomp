/* The "mesence" model in the timing-model registry, and device table sets registered for a subset of models (spec 6.1, 6.2b, 6.2d).
 *  - the registry knows "mesence", marked experimental, referee MesenCE; the three switches resolve it on both axes;
 *  - a device's set lists the models it supports as DATA (native / opt-in + switch); FX3 is native under mesence, refused under bsnes and fpga
 *    unless SNESRECOMP_FX3_ANY_MODEL=1, which allows it with the label "experimental mix (FX3 under <model>): no referee". */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shape_model.h"
#include "snes/shapes/device_shapes.h"
int fx3_shapes_register(void);

static int fails;
#define expect(c, m) do { if (!(c)) { fails++; fprintf(stderr, "FAIL: %s\n", m); } } while (0)

static void clear_env(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_BEHAVIOR"); unsetenv("SNESRECOMP_TIMING"); unsetenv("SNESRECOMP_FX3_ANY_MODEL");
  shape_model_select(NULL);
}

int main(void) {
  clear_env();
  /* ---- the model ---- */
  ShapeModel *me = shape_model_find("mesence"), *b = shape_model_find("bsnes"), *f = shape_model_find("fpga");
  expect(me && b && f && me != b && me != f, "mesence is a third registered model");
  expect(me && (me->flags & SHM_F_EXPERIMENTAL), "mesence is marked experimental");
  expect(me && me->referee && !strcmp(me->referee, "MesenCE"), "mesence names its referee");
  expect(me && me->notes && strstr(me->notes, "experimental") && strstr(me->notes, "referee: MesenCE"), "the notes say experimental; referee: MesenCE");
  expect(b && !(b->flags & SHM_F_EXPERIMENTAL) && f && !(f->flags & SHM_F_EXPERIMENTAL), "bsnes and fpga are not experimental");
  expect(shape_model_ref(me) == SHAPE_REF_MESENCE && shape_model_ref(b) == SHAPE_REF_BSNES && shape_model_ref(f) == SHAPE_REF_FPGA, "model to reference enum");
  expect(shape_model_count() >= 3, "three models registered");

  /* ---- both axes ---- */
  expect(shape_model_current() == b && shape_behavior_current() == b, "default bsnes on both axes");
  setenv("SNESRECOMP_TIMING_REF", "mesence", 1);
  expect(shape_model_current() == me && shape_behavior_current() == me, "TIMING_REF=mesence sets both axes");
  ShapePreset p = shape_preset_from_env();
  expect(p.behavior == SHAPE_REF_MESENCE && p.timing == SHAPE_REF_MESENCE, "preset pair is mesence/mesence");
  setenv("SNESRECOMP_COST_MODEL", "bsnes", 1);
  expect(shape_model_current() == b && shape_behavior_current() == me, "TIMING axis overrides the combined switch");
  p = shape_preset_from_env();
  expect(p.behavior == SHAPE_REF_MESENCE && p.timing == SHAPE_REF_BSNES, "mixed pair: mesence behavior, bsnes timing");
  unsetenv("SNESRECOMP_COST_MODEL"); setenv("SNESRECOMP_EXEC_MODEL", "fpga", 1);
  expect(shape_model_current() == me && shape_behavior_current() == f, "BEHAVIOR axis alone");
  unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_TIMING_REF");
  setenv("SNESRECOMP_EXEC_MODEL", "mesence", 1);
  expect(shape_behavior_current() == me && shape_model_current() == b, "BEHAVIOR=mesence alone leaves timing bsnes");
  clear_env();
  setenv("SNESRECOMP_TIMING_REF", "mesence ", 1);
  expect(shape_model_current() == b, "an unknown value stays bsnes");
  clear_env();
  shape_model_select("mesence");
  expect(shape_model_current() == me && shape_behavior_current() == me, "explicit selection sets both axes");
  clear_env();

  /* ---- the removed names SNESRECOMP_BEHAVIOR / SNESRECOMP_TIMING are not read (spec 6.10) ---- */
  setenv("SNESRECOMP_BEHAVIOR", "mesence", 1); setenv("SNESRECOMP_TIMING", "mesence", 1);
  expect(shape_model_current() == b && shape_behavior_current() == b, "the removed switch names change nothing");
  p = shape_preset_from_env();
  expect(p.behavior == SHAPE_REF_BSNES && p.timing == SHAPE_REF_BSNES, "... in the preset either");
  setenv("SNESRECOMP_COST_MODEL", "fpga", 1);
  expect(shape_model_current() == f && shape_behavior_current() == b, "SNESRECOMP_COST_MODEL is the cost model axis");
  unsetenv("SNESRECOMP_COST_MODEL"); setenv("SNESRECOMP_EXEC_MODEL", "mesence", 1);
  expect(shape_behavior_current() == me && shape_model_current() == b, "SNESRECOMP_EXEC_MODEL is the execution model axis");
  clear_env();

  /* ---- a set for a subset of models (registry data) ---- */
  device_shape_registry_clear();
  char msg[320];
  expect(device_shape_use("nodev", SHAPE_REF_BSNES, SHAPE_REF_BSNES, 0, msg, sizeof msg) == DEV_USE_NATIVE, "a device without a support row is native everywhere");
  expect(device_shape_support("only2", "Only2", DSUP_MODEL(SHAPE_REF_MESENCE), 0, NULL) == 0, "register a mesence-only device with no opt-in");
  expect(device_shape_use("only2", SHAPE_REF_MESENCE, SHAPE_REF_MESENCE, 0, msg, sizeof msg) == DEV_USE_NATIVE, "native under its model");
  expect(device_shape_use("only2", SHAPE_REF_FPGA, SHAPE_REF_FPGA, 1, msg, sizeof msg) == DEV_USE_REFUSED && strstr(msg, "Only2") && strstr(msg, "mesence") && !strstr(msg, "ANY_MODEL"), "no opt-in row: refused even with a switch on; the message names the device and the native model");
  expect(device_shape_support("only2", "Only2", DSUP_MODEL(SHAPE_REF_BSNES), 0, NULL) == -1, "a different support row for the same device is refused");
  expect(device_shape_support("only2", "Only2", DSUP_MODEL(SHAPE_REF_MESENCE), 0, NULL) == 0, "the same row again is idempotent");

  /* ---- FX3: native mesence, opt-in bsnes/fpga ---- */
  expect(fx3_shapes_register() == 0, "register the FX3 sets");
  const DeviceSupport *s = device_shape_support_of("fx3");
  expect(s && s->native == DSUP_MODEL(SHAPE_REF_MESENCE) && s->optin == (DSUP_MODEL(SHAPE_REF_BSNES) | DSUP_MODEL(SHAPE_REF_FPGA)) && !strcmp(s->optin_switch, "SNESRECOMP_FX3_ANY_MODEL"), "FX3 support data");
  expect(device_shape_find("fx3", SHAPE_REF_MESENCE, QM_SHAPE_INSN) && device_shape_find("fx3", SHAPE_REF_MESENCE, QM_SHAPE_EVENT), "the FX3 set exists under mesence");
  expect(device_shape_experimental("fx3", SHAPE_REF_MESENCE), "and is experimental");
  expect(device_shape_use("fx3", SHAPE_REF_MESENCE, SHAPE_REF_MESENCE, 0, msg, sizeof msg) == DEV_USE_NATIVE && !msg[0], "native: no label");
  const ShapeRef other[2] = { SHAPE_REF_BSNES, SHAPE_REF_FPGA }; const char *oname[2] = { "bsnes", "fpga" };
  for (int i = 0; i < 2; i++) {
    char want[128];
    expect(device_shape_use("fx3", other[i], other[i], 0, msg, sizeof msg) == DEV_USE_REFUSED, "refused without the switch");
    expect(strstr(msg, "FX3") && strstr(msg, oname[i]) && strstr(msg, "mesence") && strstr(msg, "SNESRECOMP_FX3_ANY_MODEL=1"), "the refusal names FX3, the model, the native model and the switch");
    snprintf(want, sizeof want, "experimental mix (FX3 under %s): no referee", oname[i]);
    expect(device_shape_use("fx3", other[i], other[i], 1, msg, sizeof msg) == DEV_USE_OPTIN && !strcmp(msg, want), "opt-in allowed with the exact label");
  }
  expect(device_shape_use("fx3", SHAPE_REF_MESENCE, SHAPE_REF_BSNES, 0, msg, sizeof msg) == DEV_USE_REFUSED, "mesence behavior with bsnes timing: the bsnes axis is refused");
  expect(device_shape_use("fx3", SHAPE_REF_MESENCE, SHAPE_REF_BSNES, 1, msg, sizeof msg) == DEV_USE_OPTIN && strstr(msg, "FX3 under bsnes"), "... allowed with the switch, label names the non-native axis model");

  /* the same through the environment (the one switch resolver) */
  setenv("SNESRECOMP_TIMING_REF", "mesence", 1);
  expect(device_shape_use_current("fx3", msg, sizeof msg) == DEV_USE_NATIVE, "env: mesence native");
  setenv("SNESRECOMP_TIMING_REF", "bsnes", 1);
  expect(device_shape_use_current("fx3", msg, sizeof msg) == DEV_USE_REFUSED, "env: bsnes refused");
  setenv("SNESRECOMP_FX3_ANY_MODEL", "1", 1);
  expect(device_shape_use_current("fx3", msg, sizeof msg) == DEV_USE_OPTIN && !strcmp(msg, "experimental mix (FX3 under bsnes): no referee"), "env: bsnes with the switch");
  setenv("SNESRECOMP_FX3_ANY_MODEL", "0", 1);
  expect(device_shape_use_current("fx3", msg, sizeof msg) == DEV_USE_REFUSED, "env: switch 0 is off");
  setenv("SNESRECOMP_TIMING_REF", "fpga", 1); setenv("SNESRECOMP_FX3_ANY_MODEL", "1", 1);
  expect(device_shape_use_current("fx3", msg, sizeof msg) == DEV_USE_OPTIN && strstr(msg, "FX3 under fpga"), "env: fpga with the switch");
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_FX3_ANY_MODEL");
  expect(device_shape_use_current("fx3", msg, sizeof msg) == DEV_USE_REFUSED, "env: the default model (bsnes) refuses FX3");
  /* the describe line says it too */
  char d[256]; device_shape_describe(device_shape_set("fx3", SHAPE_REF_MESENCE), d, sizeof d);
  expect(strstr(d, "fx3/mesence") && strstr(d, "experimental") && strstr(d, "native"), "describe line: fx3/mesence ... native");
  device_shape_describe(device_shape_set("fx3", SHAPE_REF_BSNES), d, sizeof d);
  expect(strstr(d, "opt-in"), "describe line: bsnes set is opt-in");
  if (fails) return 1;
  puts("model_registry_test: PASS");
  return 0;
}

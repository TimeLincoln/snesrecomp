/* Source attribution (spec 6.2h): every resolved entry carries {behavior_source, timing_source}, per key and per device: native, cycle-borrowed (6.2f) or device-borrowed (a device
 * whose set is built from another model, e.g. FX3 under bsnes: both axes from mesence). Exposed by shape65_entry_source, device_shape_resolve, device_shape_describe and the one-line
 * run-log summary shape_source_summary (counts of borrowed entries by device and source). Three cases: native bsnes (everything bsnes), mesence behavior + fpga timing (the borrowed
 * cycles' timing_source is mesence, every other entry fpga), FX3 under bsnes with the opt-in (FX3 device-borrowed from mesence, the S-CPU still bsnes). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape65.h"
#include "shapes/device_shapes.h"
#include "shapes/source_summary.h"
int fx3_shapes_register(void);
int scpu_dma_shapes_register(void);
static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 30) { fprintf(stderr, "FAIL: "); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } } while (0)

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_FX3_ANY_MODEL");
  ShapeModel *me = shape_model_find("mesence"), *b = shape_model_find("bsnes"), *f = shape_model_find("fpga");
  device_shape_registry_clear();
  CHECK(fx3_shapes_register() == 0 && scpu_dma_shapes_register() == 0, "registration");
  char line[512], d[256];

  /* (1) native bsnes */
  const Shape65Table *tb = shape65_for_pair(b, b);
  unsigned bad = 0;
  for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) {
    const ShapeSource s = shape65_entry_source(tb, S65_KEY(op, mode, S65_CLS_INSN, 0), 0);
    bad += !(s.behavior == SHAPE_REF_BSNES && s.timing == SHAPE_REF_BSNES && s.kind == SHAPE_SRC_NATIVE);
  }
  CHECK(!bad, "native bsnes: %u entries not all-bsnes", bad);
  ShapeSource ds = device_shape_resolve("scpu", SHAPE_REF_BSNES, SHAPE_REF_BSNES);
  CHECK(ds.behavior == SHAPE_REF_BSNES && ds.timing == SHAPE_REF_BSNES && ds.kind == SHAPE_SRC_NATIVE, "scpu native under bsnes");
  ds = device_shape_resolve("nodev", SHAPE_REF_FPGA, SHAPE_REF_BSNES);
  CHECK(ds.behavior == SHAPE_REF_FPGA && ds.timing == SHAPE_REF_BSNES && ds.kind == SHAPE_SRC_NATIVE, "a device without a set: the requested models");
  shape_source_summary(b, b, line, sizeof line);
  CHECK(strstr(line, "behavior=bsnes") && strstr(line, "timing=bsnes") && strstr(line, "borrowed: none"), "summary native: '%s'", line);

  /* (2) mesence behavior, fpga timing */
  const Shape65Table *mf = shape65_for_pair(me, f);
  ShapeSource rmw = shape65_entry_source(mf, S65_KEY(0xe6, 0, S65_CLS_INSN, 0), 0), nop = shape65_entry_source(mf, S65_KEY(0xea, 1, S65_CLS_INSN, 0), 0);
  CHECK(rmw.behavior == SHAPE_REF_MESENCE && rmw.timing == SHAPE_REF_MESENCE && rmw.kind == SHAPE_SRC_CYCLE_BORROWED, "E-mode INC dp: behavior mesence, timing borrowed from mesence");
  CHECK(nop.behavior == SHAPE_REF_MESENCE && nop.timing == SHAPE_REF_FPGA && nop.kind == SHAPE_SRC_NATIVE, "NOP: mesence behavior timed by fpga");
  unsigned nm = 0, nf = 0;
  for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) { const ShapeSource s = shape65_entry_source(mf, S65_KEY(op, mode, S65_CLS_INSN, 0), 0); nm += s.timing == SHAPE_REF_MESENCE; nf += s.timing == SHAPE_REF_FPGA; }
  CHECK(nm > 0 && nf > nm, "some timing_source = mesence (%u), most fpga (%u)", nm, nf);
  shape_source_summary(me, f, line, sizeof line);
  CHECK(strstr(line, "behavior=mesence") && strstr(line, "timing=fpga") && strstr(line, "scpu.insn cycle-borrowed(mesence)="), "summary mixed: '%s'", line);
  CHECK(!strstr(line, "fx3"), "no FX3 line when FX3 is not in the pair's models");

  /* (3) FX3 under bsnes (the opt-in): both axes from mesence; the S-CPU stays bsnes */
  ds = device_shape_resolve("fx3", SHAPE_REF_BSNES, SHAPE_REF_BSNES);
  CHECK(ds.behavior == SHAPE_REF_MESENCE && ds.timing == SHAPE_REF_MESENCE && ds.kind == SHAPE_SRC_DEVICE_BORROWED, "FX3 under bsnes: device-borrowed from mesence");
  ds = device_shape_resolve("fx3", SHAPE_REF_MESENCE, SHAPE_REF_MESENCE);
  CHECK(ds.behavior == SHAPE_REF_MESENCE && ds.kind == SHAPE_SRC_NATIVE, "FX3 under mesence: native");
  ds = device_shape_resolve("scpu", SHAPE_REF_BSNES, SHAPE_REF_BSNES);
  CHECK(ds.kind == SHAPE_SRC_NATIVE && ds.timing == SHAPE_REF_BSNES, "the S-CPU under bsnes is native");
  setenv("SNESRECOMP_FX3_ANY_MODEL", "1", 1);   /* FX3 in use under bsnes only by its opt-in switch */
  shape_source_summary(b, b, line, sizeof line);
  CHECK(strstr(line, "fx3 device-borrowed(mesence)=") && !strstr(line, "scpu"), "summary: FX3 borrowed from mesence, the S-CPU not: '%s'", line);
  device_shape_describe(device_shape_set("fx3", SHAPE_REF_BSNES), d, sizeof d);
  CHECK(strstr(d, "behavior=mesence") && strstr(d, "timing=mesence") && strstr(d, "device-borrowed"), "describe: '%s'", d);
  device_shape_describe(device_shape_set("scpu", SHAPE_REF_BSNES), d, sizeof d);
  CHECK(strstr(d, "behavior=bsnes") && strstr(d, "timing=bsnes") && !strstr(d, "borrowed"), "describe scpu: '%s'", d);
  if (fails) return 1;
  puts("source_attribution_test: PASS");
  return 0;
}

/* The behavior-variant resolver of the chip cores (timing_ref.h snes_behavior_ref, header-only so a core linked alone needs no registry) against the registry's
 * resolver (shape_model.h shape_preset_from_env().behavior) for every combination of the two switches, and the pin macros of behavior_variant.h. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include "snes/shape_model.h"
#include "snes/behavior_variant.h"

int main(void) {
  static const char *const v[] = { NULL, "", "bsnes", "fpga", "mesence", "bogus" };
  int n = 0, bad = 0;
  for (unsigned a = 0; a < sizeof v / sizeof *v; a++)
    for (unsigned b = 0; b < sizeof v / sizeof *v; b++) {
      if (v[a]) setenv("SNESRECOMP_EXEC_MODEL", v[a], 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
      if (v[b]) setenv("SNESRECOMP_TIMING_REF", v[b], 1); else unsetenv("SNESRECOMP_TIMING_REF");
      const ShapeRef r = shape_preset_from_env().behavior;
      const SnesBehaviorRef c = snes_behavior_ref();
      const int same = (r == SHAPE_REF_MESENCE) == (c == SNES_BEHAVIOR_MESENCE) && (r == SHAPE_REF_FPGA) == (c == SNES_BEHAVIOR_FPGA);
      n++;
      if (!same) { bad++; fprintf(stderr, "FAIL: behavior=%s timing_ref=%s: registry %d chip %d\n", v[a] ? v[a] : "(unset)", v[b] ? v[b] : "(unset)", (int)r, (int)c); }
    }
  if (!(BV_HAVE_BSNES && BV_HAVE_MESENCE)) { fprintf(stderr, "FAIL: the default build has both variants\n"); bad++; }
  if (bad) return 1;
  printf("behavior_variant_test: PASS (%d switch combinations)\n", n);
  return 0;
}

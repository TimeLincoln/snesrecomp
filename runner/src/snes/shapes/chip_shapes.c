/* chip_shapes: helpers shared by the generators (see chip_shapes.h). */
#define _POSIX_C_SOURCE 200809L
#include "chip_shapes.h"
#include <stdlib.h>
#include <string.h>

void chip_ref_env_push(SnesTimingRef ref, ChipRefEnv *save) {
  const char *v = getenv("SNESRECOMP_TIMING_REF");
  save->had = v != NULL;
  save->value = v ? strdup(v) : NULL;
  setenv("SNESRECOMP_TIMING_REF", ref == SNES_TIMING_REF_FPGA ? "fpga" : "bsnes", 1);
}

void chip_ref_env_pop(ChipRefEnv *save) {
  if (save->had) setenv("SNESRECOMP_TIMING_REF", save->value, 1); else unsetenv("SNESRECOMP_TIMING_REF");
  free(save->value);
  save->value = NULL;
}

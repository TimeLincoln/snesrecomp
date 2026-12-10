#ifndef SNES_TIMING_REF_H
#define SNES_TIMING_REF_H

#include <stdlib.h>
#include <string.h>

/* Timing reference: which behavior the emulation follows where bsnes v115 /
 * ares and the real hardware differ.
 *
 * SNESRECOMP_TIMING_REF selects it, process-wide, for every chip and subsystem:
 *   bsnes     (default) what bsnes v115 / ares do. Compatible with the
 *             speedrun community's tools and with what this runtime has always
 *             done; every difference below is off.
 *   fpga      what the MiSTer SNES core's FPGA models do, where they follow
 *             the silicon (the differences are listed in
 *             docs/TIMING_REFERENCE.md, each with its evidence).
 *
 * This is NOT a speed-vs-accuracy mode (compare SNESRECOMP_SA1_TIMING): both
 * values are meant to be as accurate as their reference. A new fpga-vs-bsnes
 * difference adds a branch on snes_timing_ref() and an entry in the document;
 * it must not add a switch of its own.
 *
 * Read when a device is created (not per access), so a device keeps the value
 * it was built with; it is not part of saved state. */
typedef enum { SNES_TIMING_REF_BSNES = 0, SNES_TIMING_REF_FPGA = 1 } SnesTimingRef;

static inline SnesTimingRef snes_timing_ref(void) {
  const char *v = getenv("SNESRECOMP_TIMING_REF");
  if (v && !strcmp(v, "fpga")) return SNES_TIMING_REF_FPGA;
  return SNES_TIMING_REF_BSNES;
}

/* The behavior axis for the chip cores' variant selection (spec 6.2i): the same precedence as shape_model.h's resolver (SNESRECOMP_EXEC_MODEL when set, else
 * SNESRECOMP_TIMING_REF, else bsnes; any other value is bsnes), here header-only so a core that is linked alone (the unit tests) needs no registry. tests/shapes/
 * behavior_variant_test.c checks it equals shape_preset_from_env().behavior for every combination. A chip core reads it once, when the device is created. */
typedef enum { SNES_BEHAVIOR_BSNES = 0, SNES_BEHAVIOR_FPGA = 1, SNES_BEHAVIOR_MESENCE = 2 } SnesBehaviorRef;

static inline SnesBehaviorRef snes_behavior_ref(void) {
  const char *v = getenv("SNESRECOMP_EXEC_MODEL");
  if (!v || !*v) v = getenv("SNESRECOMP_TIMING_REF");
  if (v && !strcmp(v, "fpga")) return SNES_BEHAVIOR_FPGA;
  if (v && !strcmp(v, "mesence")) return SNES_BEHAVIOR_MESENCE;
  return SNES_BEHAVIOR_BSNES;
}

#endif /* SNES_TIMING_REF_H */

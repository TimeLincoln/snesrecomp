/* behavior_variant.h: which behavior variants a build contains (spec 6.2g, 6.2i).
 *
 * A chip core whose behavior differs between execution models keeps the differing functions in one include file per variant
 * (<chip>_behavior_bsnes.inc, <chip>_behavior_mesence.inc) and compiles its shared core once per variant into separately named functions
 * (a name-suffix macro); the device's ops table selects the active variant once, when the device is created, from the behavior axis
 * (timing_ref.h snes_behavior_ref). The fpga model's behavior is the bsnes core's own fpga branches (cx4.c), so it uses the bsnes variant.
 *
 * Pinning: a build may contain one variant only (-DSNESRECOMP_PIN_BEHAVIOR_BSNES or -DSNESRECOMP_PIN_BEHAVIOR_MESENCE). The other variant's include
 * is not compiled, so it is not offered; asking for it reports that the build contains only the pinned model (bv_note_pinned) and runs the
 * pinned variant. Default: both are compiled and selected at startup. */
#ifndef SNES_BEHAVIOR_VARIANT_H
#define SNES_BEHAVIOR_VARIANT_H
#include <stdio.h>
#include "timing_ref.h"

#if defined(SNESRECOMP_PIN_BEHAVIOR_BSNES) && defined(SNESRECOMP_PIN_BEHAVIOR_MESENCE)
#error "a build can be pinned to one behavior variant only"
#endif
#if defined(SNESRECOMP_PIN_BEHAVIOR_MESENCE)
#define BV_HAVE_BSNES 0
#define BV_HAVE_MESENCE 1
#define BV_PINNED_NAME "mesence"
#elif defined(SNESRECOMP_PIN_BEHAVIOR_BSNES)
#define BV_HAVE_BSNES 1
#define BV_HAVE_MESENCE 0
#define BV_PINNED_NAME "bsnes"
#else
#define BV_HAVE_BSNES 1
#define BV_HAVE_MESENCE 1
#endif

/* The variant index of a behavior reference: 0 = bsnes (and fpga), 1 = mesence. */
static inline int bv_index(SnesBehaviorRef r) { return r == SNES_BEHAVIOR_MESENCE ? 1 : 0; }

/* The name of the S-CPU interpreter variant a behavior reference runs (Interp816Ops name): the fpga model has its own rows (insn_rules.h) on the bsnes variant's code. */
static inline const char *bv_interp_name(SnesBehaviorRef r) { return r == SNES_BEHAVIOR_MESENCE ? "mesence" : r == SNES_BEHAVIOR_FPGA ? "fpga" : "bsnes"; }

#ifdef BV_PINNED_NAME
/* A stale switch naming a variant this build does not contain: said once per translation unit (one chip core), on stderr. */
static inline void bv_note_pinned(const char *chip, SnesBehaviorRef want) {
  static int said;
  if (said || bv_index(want) == (BV_HAVE_MESENCE ? 1 : 0)) return;
  said = 1;
  fprintf(stderr, "[%s] this build contains only the %s behavior variant; the requested model is not offered\n", chip, BV_PINNED_NAME);
}
#endif
#endif

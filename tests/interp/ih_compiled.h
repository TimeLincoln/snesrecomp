/* ih_compiled.h: the compiled tier's backend (ih_compiled.c) beyond ih_backend_compiled(): the mixed policy and the pieces the hand-back
 * tests drive themselves. */
#ifndef IH_COMPILED_H
#define IH_COMPILED_H
#include "ih_fixture.h"
#include "core_compiled.h"

typedef enum IhMixKind { IH_MIX_NONE = 0, IH_MIX_COMPILED_FIRST, IH_MIX_INTERP_FIRST } IhMixKind;
typedef struct IhMix { IhMixKind kind; unsigned at; int blocks; } IhMix;   /* the first `at` steps on one tier, the rest on the other; blocks: merged
                                                                         * publication of blocks entered at their head (else instruction by instruction) */
void ih_compiled_set_mix(IhMix m);
/* RAM images the next programs declare (ram_routine lines of a ram_images.cfg, NULL none): compiled into the module and tracked by generation. */
void ih_compiled_set_ram(const char *cfg);
/* Build the next modules with -DCE_PIN_BEHAVIOR=<pin> (the index of a behavior model in the module's list), or -1: not pinned. */
void ih_compiled_set_pin(int pin);
/* live_operand sites of the next programs (comma-separated 24-bit hex PCs, NULL none). */
void ih_compiled_set_live(const char *pcs);

typedef struct IhCompiledStats { uint64_t compiled_steps, interp_steps, no_entry, exits[CE_EXIT_COUNT], blocks, block_members, refused, demoted; } IhCompiledStats;
const IhCompiledStats *ih_compiled_stats(void);
void ih_compiled_reset_stats(void);
const char *ih_compiled_error(void);

/* The module for the S-CPU's window ($80:8000-$80:FFBF as `h` holds it now) entered at (pc24, e, m, x): compiled and loaded once. */
const CeModule *ih_compiled_module(Ih *h, uint32_t pc24, int e, int m, int x);
/* Run `nsteps` steps of `h` on `mod` with the interpreter making the hand-back steps; the module's stats in *st. 0 on a core failure. */
int ih_compiled_drive(Ih *h, const CeModule *mod, unsigned nsteps, IhMix mix, CeStats *st);
#endif

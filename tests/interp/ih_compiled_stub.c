/* ih_compiled_stub.c: the compiled tier's place in the tier-equality scaffold (ih_tier.h), a STUB until the new emitter exists.
 *
 * The stand-in runs the program on the interpreter again (a separate instance), so a comparison of it with the interpreted tier is trivially equal:
 * it proves the scaffold, not the emitter. The stub flag says so, and the test prints it. When the emitter lands, replace this file with a backend that
 * compiles the program to native code for the pair and runs it; keep the function name and the IhTierBackend shape. */
#include "ih_tier.h"

static int stub_run(const IhTierBackend *self, const IhProgram *prog, IhTrace *out) { (void)self; return ih_backend_interpreted()->run(ih_backend_interpreted(), prog, out); }
static const IhTierBackend k_compiled = { "compiled (STUB: interpreter stand-in)", 1, stub_run };
const IhTierBackend *ih_backend_compiled(void) { return &k_compiled; }

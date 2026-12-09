/* The runner library carries the compiled tier's run-time glue (runner/src/core/core_compiled.c, designs/new-emitter.md): a generated module
 * and the runner entry that binds it link against the runner library alone. This harness is linked with the library only (no core source
 * named on its command line): every glue symbol a generated module calls must come from it. */
#include <stdio.h>
#include <string.h>
#include "core_compiled.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

/* what generated code calls (core_compiled.h "used by generated code") plus the caller's side (bind, lookup, enter) */
static void *const k_used[] = { (void *)ce_bind, (void *)ce_unbind, (void *)ce_lookup, (void *)ce_can_enter, (void *)ce_enter, (void *)ce_edge_slow,
                                (void *)ce_exit, (void *)ce_dyn, (void *)ce_block_try, (void *)ce_demote, (void *)ce_end_slow, (void *)ce_rd_slow,
                                (void *)ce_wr_slow };

int main(void) {
  for (unsigned i = 0; i < sizeof k_used / sizeof *k_used; i++) CHECK(k_used[i] != NULL);
  CHECK(!strcmp(ce_exit_name(CE_EXIT_INTERP), "interpreter"));
  CeCtx x;
  CHECK(ce_bind(&x, NULL, NULL, NULL, NULL) == 0);   /* no module: refused before anything is touched */
  if (g_fail) return 1;
  printf("compiled glue in the runner library: ok\n");
  return 0;
}

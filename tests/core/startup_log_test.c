#define _POSIX_C_SOURCE 200809L
/* The run log at startup (spec 6.2h): the S-CPU's init with no model given (the runner's path: the behavior and timing models resolved from the switches) logs the source attribution
 * summary ONCE per process through the core's info hook; an init with an explicit model (the tests') logs nothing. The line is shape_source_summary's. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"
#include "shapes/source_summary.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static unsigned g_lines; static char g_last[512];
static void hook(const char *msg) { g_lines++; snprintf(g_last, sizeof g_last, "%s", msg); }

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_EXEC_MODEL");
  shape_models_register_builtins();
  core_set_info_handler(hook);
  CorePlainBus pb; CoreBus bus; CoreScpu c1, c2, c3;
  CHECK(core_plain_bus_init(&pb, &bus));
  CHECK(core_scpu_init(&c1, &bus, shape_model_find("mesence")));        /* an explicit model: silent */
  CHECK(g_lines == 0);
  CHECK(core_scpu_init(&c2, &bus, NULL));                               /* resolved from the switches: the summary, once */
  CHECK(g_lines == 1);
  char want[512]; shape_source_summary(shape_behavior_current(), shape_model_current(), want, sizeof want);
  CHECK(strcmp(g_last, want) == 0 && strncmp(g_last, "sources: behavior=bsnes timing=bsnes", 36) == 0);
  CHECK(core_scpu_init(&c3, &bus, NULL));                               /* a second init: not again */
  CHECK(g_lines == 1);
  core_scpu_free(&c1); core_scpu_free(&c2); core_scpu_free(&c3); core_plain_bus_free(&pb);
  if (g_fail) { fprintf(stderr, "startup log: %d failures\n", g_fail); return 1; }
  printf("startup log: ok\n"); return 0;
}

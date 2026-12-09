/* newcore_run_main.c: the runner entry of the new core as a command line (core_run.h: core_run_main), linked by tools/newcore_build.py --cli with
 * the glue exported (ce_*) so a compiled module (--module PATH.so) resolves the glue in it. No old-core host: the stubs the leaves reach are empty. */
#include "core_run.h"
int interp816_opcode_hook(unsigned addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
int main(int argc, char **argv) { return core_run_main(argc, argv, 0); }

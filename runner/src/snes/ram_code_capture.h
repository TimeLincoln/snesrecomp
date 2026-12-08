/* Capture recorder for RAM-resident code (SNESRECOMP_TIER2_CAPTURE=1): see ram_code_capture.c. */
#ifndef RAM_CODE_CAPTURE_H
#define RAM_CODE_CAPTURE_H
#include <stdint.h>
#include <stdio.h>
#include "../ram_code_track.h"   /* RCT_WRAM / RCT_IRAM / RCT_BWRAM are the space numbers */

#ifdef __cplusplus
extern "C" {
#endif
#define RCC_NSPACE RCT_NSPACE

/* The functions are weak so a test that links interp_bridge.c without this file still links: they are reached only with the capture active. */
/* One executed instruction whose pc is in RAM space `space` at flat offset `off` (pc24 as the CPU executed it: a WRAM mirror keeps its
 * bank), with its `len` bytes read before it ran and the m/x/e flags it ran with. */
void ram_code_capture_exec(int space, uint32_t pc24, uint32_t off, unsigned len, const uint8_t *bytes, uint8_t mx, uint8_t e) __attribute__((weak));
/* The cycles of the instruction just recorded. */
void ram_code_capture_cycles(unsigned cycles) __attribute__((weak));
/* Writes `"ram_code_overflow":N,"ram_code":[...],` (merged ranges, bytes hex-encoded). mem[space] is the live memory the gaps are read from. */
void ram_code_capture_emit(FILE *f, const uint8_t *const mem[RCC_NSPACE]) __attribute__((weak));
void ram_code_capture_reset(void);
#ifdef __cplusplus
}
#endif
#endif

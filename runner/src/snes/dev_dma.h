/* dev_dma.h: the S-CPU-side DMA and HDMA (general DMA, HDMA, their halts): behavior rows and the cost-table header (neutral). */
#ifndef SNES_DEV_DMA_H
#define SNES_DEV_DMA_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { DMA_R_NATIVE_GENERAL = 1, DMA_R_NATIVE_HDMA = 2, DMA_R_SETS_MAR = 3, DMA_R_PREEMPTS_WAIT_CYCLE = 4 };
/* the halt of one role (the S-CPU's halts: refresh, HDMA init, HDMA line, general DMA start): how far before a read's end the request is seen (0: only at cycle ends), where the stall
 * is published against the access in progress (0 at the cycle's end, 1 mid-read, 2 at the request's own point) and when the trigger is raised (HDMA line: only on lines before the
 * V-blank line and only with a channel active; HDMA init: only with a channel enabled). One record per role, in role order. No padding bytes: records are hashed as bytes. */
typedef struct EmHaltRec { uint8_t seen_read_lead, publish_rule, hdma_below_vdisp, needs_active, needs_enabled; } EmHaltRec;
enum { DMA_R_HALT_TRIGGERS = 5 };
static const EmRowDef dev_dma_rows[] = {
  EM_ROW(DMA_R_NATIVE_GENERAL, EM_RK_ROWS, "dma.native_general", "the S-CPU general DMA's placement rules: where its requests land, nested requests, same-edge requests, the family rules"),
  EM_ROW(DMA_R_NATIVE_HDMA, EM_RK_ROWS, "dma.native_hdma", "the S-CPU HDMA's placement rules: where its requests land, nested requests, same-edge requests"),
  { DMA_R_SETS_MAR, EM_RK_VALUE, "dma.sets_mar", "whether each DMA / HDMA transfer puts its A-bus address on the S-CPU's last-address register, which a coprocessor's ROM conflict test reads",
    "sa1_dma_mar", "tests/core/em_cases/sa1_dma_mar/golden.dig" },
  { DMA_R_PREEMPTS_WAIT_CYCLE, EM_RK_VALUE, "dma.preempts_wait_cycle", "whether a DMA / HDMA halt landing while the S-CPU waits (WAI, STP) rounds its tail to the wait cycle's length instead of the length of the instruction fetch that would come next",
    "dma_wait_cycle", "tests/core/em_cases/dma_wait_cycle/golden.dig" },
    EM_ROW(DMA_R_HALT_TRIGGERS, EM_RK_ROWS, "dma.halt_triggers", "per halt role (refresh, HDMA init, HDMA line, general DMA start): how far before a read's end the request is seen, where its stall is published relative to the access in progress, and the conditions under which the trigger is raised"),
};
static const EmModelDev dev_dma_spec = { EM_DEV_DMA, dev_dma_rows, sizeof dev_dma_rows / sizeof dev_dma_rows[0], "dma", EM_DK_DMA, &cost_dma_spec,
  { EM_SEC_NA, "not a device CPU" },
  { EM_SEC_NA, "not a device CPU" },
  { EM_SEC_NA, "not a device CPU" } };
#endif

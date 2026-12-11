/* dev_refresh.h: the DRAM refresh: behavior rows and the cost-table header (neutral). */
#ifndef SNES_DEV_REFRESH_H
#define SNES_DEV_REFRESH_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { REFRESH_R_BEFORE_DMA = 1, REFRESH_R_BEFORE_WRITE = 2 };

static const EmRowDef dev_refresh_rows[] = {
  EM_ROW(REFRESH_R_BEFORE_DMA, EM_RK_VALUE, "refresh_before_dma", "the order of a refresh and a general DMA that land at the same cycle"),
  EM_ROW(REFRESH_R_BEFORE_WRITE, EM_RK_VALUE, "refresh_before_write", "whether a write's bus access follows a refresh due inside its cycle"),
};
static const EmModelDev dev_refresh_spec = { EM_DEV_REFRESH, dev_refresh_rows, sizeof dev_refresh_rows / sizeof dev_refresh_rows[0], "refresh", EM_DK_EVENT, &cost_refresh_spec,
  { EM_SEC_NA, "not a device CPU" },
  { EM_SEC_NA, "not a device CPU" },
  { EM_SEC_NA, "not a device CPU" } };
#endif

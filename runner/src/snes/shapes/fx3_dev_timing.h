/* fx3_dev_timing.h: the FX3's device events as DevEntry rows (the uniform device-event format), per MesenCE (nesdev-org/MesenCE 7756516,
 * Core/SNES/Coprocessors/GSU/). EXPERIMENTAL: one MesenCE-sourced table for both timing references; not verified against hardware or bsnes/fpga.
 *
 * The ids 0..SFX_E_COUNT-1 are the Super FX's (superfx_dev_timing.h) in the same order: the FX3 is a subclass of the Super FX and a row is
 * overridden by changing its value. The ids from SFX_E_COUNT on are the FX3's own. Times are in DEV_U_FX3_CLOCK (1/4 master clock, exact);
 * flags and counts are DEV_U_COUNT with the value in `length` (the Super FX convention). Each row's `source` cites MesenCE file:line or the spec;
 * the FX3-only rows carry a [NAME] tag naming their entry of the override list (fx3_overrides). Not in the rows, listed as unmodeled in the
 * overrides: the hardware's chunky frame buffer, fast PLOT, missing FX IRQ and undefined cycle timing (FX3.pdf sections 1, 4). */
#ifndef SNES_SHAPES_FX3_DEV_TIMING_H
#define SNES_SHAPES_FX3_DEV_TIMING_H
#include "dev_shape.h"
#include "superfx_dev_timing.h"

enum Fx3Event {
  FX3_E_START_DELAY_C0 = SFX_E_START_DELAY_C0, FX3_E_START_DELAY_C1 = SFX_E_START_DELAY_C1,
  FX3_E_ACCESS_C0 = SFX_E_ACCESS_C0, FX3_E_ACCESS_C1 = SFX_E_ACCESS_C1,
  FX3_E_CACHE_HIT_C0 = SFX_E_CACHE_HIT_C0, FX3_E_CACHE_HIT_C1 = SFX_E_CACHE_HIT_C1,
  FX3_E_CACHE_FILL_C0 = SFX_E_CACHE_FILL_C0, FX3_E_CACHE_FILL_C1 = SFX_E_CACHE_FILL_C1,
  FX3_E_CACHE_FILL_OVERHEAD_C0 = SFX_E_CACHE_FILL_OVERHEAD_C0, FX3_E_CACHE_FILL_OVERHEAD_C1 = SFX_E_CACHE_FILL_OVERHEAD_C1,
  FX3_E_ROMBUF_LATENCY_C0 = SFX_E_ROMBUF_LATENCY_C0, FX3_E_ROMBUF_LATENCY_C1 = SFX_E_ROMBUF_LATENCY_C1,
  FX3_E_ROMBUF_CPU_R14 = SFX_E_ROMBUF_CPU_R14, FX3_E_ROM_FETCH_OVERLAP = SFX_E_ROM_FETCH_OVERLAP,
  FX3_E_RAM_LOAD_WORD_C0 = SFX_E_RAM_LOAD_WORD_C0, FX3_E_RAM_LOAD_WORD_C1 = SFX_E_RAM_LOAD_WORD_C1,
  FX3_E_RAM_LOAD_BYTE_C0 = SFX_E_RAM_LOAD_BYTE_C0, FX3_E_RAM_LOAD_BYTE_C1 = SFX_E_RAM_LOAD_BYTE_C1,
  FX3_E_RAM_STORE_STALL_C0 = SFX_E_RAM_STORE_STALL_C0, FX3_E_RAM_STORE_STALL_C1 = SFX_E_RAM_STORE_STALL_C1,
  FX3_E_RAM_STORE_BUSY_C0 = SFX_E_RAM_STORE_BUSY_C0, FX3_E_RAM_STORE_BUSY_C1 = SFX_E_RAM_STORE_BUSY_C1,
  FX3_E_PLOT_PLANE_C0 = SFX_E_PLOT_PLANE_C0, FX3_E_PLOT_PLANE_C1 = SFX_E_PLOT_PLANE_C1,
  FX3_E_PLOT_BACKGROUND = SFX_E_PLOT_BACKGROUND, FX3_E_RPIX_EXTRA_C0 = SFX_E_RPIX_EXTRA_C0, FX3_E_RPIX_EXTRA_C1 = SFX_E_RPIX_EXTRA_C1,
  FX3_E_STOP_IRQ = SFX_E_STOP_IRQ,   /* the delay from STOP to G falling and the IRQ: 0 */
  /* the FX3's own rows */
  FX3_E_CLOCK_MULT = SFX_E_COUNT,    /* 4 */
  FX3_E_MULT_EXTRA_NHS, FX3_E_MULT_EXTRA_HS,   /* MULT/UMULT extra step: CFGR.MS0 clear / set; not scaled by CLSR */
  FX3_E_LMULT_NHS, FX3_E_LMULT_HS,             /* FMULT/LMULT step before the CLSR factor (x2 at 10.7 MHz, x1 at 21.4) */
  FX3_E_FILL_HIT_AFTER,              /* 1: the hit step follows the line fill */
  FX3_E_FILL_WAITS_BUFFER,           /* 1: the fill first waits for the pending ROM buffer (the RAM unit for a RAM-bank program) */
  FX3_E_R14_BUFFER_AT_WRITE,         /* 1: the ROM buffer's busy time starts at the R14 write, inside the instruction */
  FX3_E_MERGE_CMD_COST,              /* 0: units charged by a MERGE firmware command beyond its fetch */
  FX3_E_MERGE_C2P_NOP,               /* count 3: commands 0-2 do nothing under emulation */
  FX3_E_MERGE_CLEAR_A, FX3_E_MERGE_CLEAR_B, FX3_E_MERGE_CLEAR_C,   /* behavior: count characters cleared, period = column stride in bytes, phase = first column */
  FX3_E_STOP_R15_ZERO,               /* 1: STOP sets R15 = 0 */
  FX3_E_IRQ_AT_STOP,                 /* 1: STOP raises the FX IRQ under emulation (unless CFGR bit 7); hardware raises none */
  FX3_E_R15_READ_RUNNING,            /* 1: R15 is readable while the FX runs */
  FX3_E_VCR,                         /* $52 */
  FX3_E_ROM_BANK_MAX,                /* $6F: the last program bank the FX fetches from ROM */
  FX3_E_CPU_ROM_CONFLICT,            /* 0: the FX's ROM use never blocks or alters the S-CPU's ROM access */
  FX3_E_CPU_RAM_CONFLICT,            /* 0: likewise for RAM */
  FX3_E_GSU_WAIT_RON, FX3_E_GSU_WAIT_RAN,   /* 1: MesenCE stalls the FX while SCMR RON / RAN is clear */
  FX3_E_REGS_BASE,                   /* $7000 */
  FX3_E_CART_TYPE, FX3_E_CART_TYPE_BATTERY,   /* $17, $18 */
  FX3_E_COUNT
};

const DevTable *fx3_event_table(DevRef ref);
const QmShapeTable *fx3_event_shapes(DevRef ref);
#endif

/* superfx_dev_timing.h: the Super FX's device-side timing as the S-CPU and the chip's buffers see it: start latency after the
 * R15 strobe, the code cache (hit, line fill), the ROM and RAM buffers (latency, stalls, busy time), the pixel cache flush, STOP/IRQ.
 * The instruction table (opcode clocks) is the chips agent's (feat/shapes-chips; at the time of writing it has the SPC700 table
 * only): these entries are the per-access / per-event parameters the core's functions apply, so they do not duplicate it. Values
 * are in master clocks, per CLSR (clock select bit 0): `_C0` is 10.7 MHz, `_C1` 21.4 MHz (the core's `clsr ? 5 : 6`). */
#ifndef SNES_SHAPES_SUPERFX_DEV_TIMING_H
#define SNES_SHAPES_SUPERFX_DEV_TIMING_H
#include "dev_shape.h"

enum SfxEvent {
  SFX_E_START_DELAY_C0 = 0,   /* R15 high byte write -> SFR.G effective this many clocks later (fpga only) */
  SFX_E_START_DELAY_C1,
  SFX_E_ACCESS_C0,            /* an uncached opcode fetch / one ROM or RAM byte access */
  SFX_E_ACCESS_C1,
  SFX_E_CACHE_HIT_C0,         /* an opcode fetch from the code cache */
  SFX_E_CACHE_HIT_C1,
  SFX_E_CACHE_FILL_C0,        /* the miss: a 16-byte line fill, including the fpga's overhead after the last byte */
  SFX_E_CACHE_FILL_C1,
  SFX_E_CACHE_FILL_OVERHEAD_C0,   /* the part of it after the last byte (fpga; runs alongside a multiplier's extra cycles) */
  SFX_E_CACHE_FILL_OVERHEAD_C1,
  SFX_E_ROMBUF_LATENCY_C0,    /* R14 changed by the program -> the ROM buffer ready */
  SFX_E_ROMBUF_LATENCY_C1,
  SFX_E_ROMBUF_CPU_R14,       /* an S-CPU write of R14 starts a ROM-buffer load (count 1) or none (0) */
  SFX_E_ROM_FETCH_OVERLAP,    /* an uncached fetch that overlaps a pending ROM-buffer load: clocks after it finishes (fpga: 4; bsnes: a normal access) */
  SFX_E_RAM_LOAD_WORD_C0,     /* stall of a RAM word load (fpga) */
  SFX_E_RAM_LOAD_WORD_C1,
  SFX_E_RAM_LOAD_BYTE_C0,     /* stall of a RAM byte load (fpga) */
  SFX_E_RAM_LOAD_BYTE_C1,
  SFX_E_RAM_STORE_STALL_C0,   /* clocks the GSU is stalled at issue by a RAM store (fpga: one clock enable) */
  SFX_E_RAM_STORE_STALL_C1,
  SFX_E_RAM_STORE_BUSY_C0,    /* the RAM unit busy after the store; the next RAM-class operation and STOP wait for it */
  SFX_E_RAM_STORE_BUSY_C1,
  SFX_E_PLOT_PLANE_C0,        /* one plane access of a pixel-cache flush */
  SFX_E_PLOT_PLANE_C1,
  SFX_E_PLOT_BACKGROUND,      /* 0: the flush stalls the PLOT for every plane access (bsnes); 1: it runs on the RAM unit (fpga) */
  SFX_E_RPIX_EXTRA_C0,        /* RPIX's extra clocks after its plane reads (fpga) */
  SFX_E_RPIX_EXTRA_C1,
  SFX_E_STOP_IRQ,             /* STOP: SFR.G falls and the IRQ is raised at the end of the STOP instruction, at the same clock */
  SFX_E_COUNT
};

const DevTable *sfx_event_table(DevRef ref);
const QmShapeTable *sfx_event_shapes(DevRef ref);
int sfx_timing_register(void);   /* registers into the device's DeviceShapeSet: 0, or -1 when a class slot is taken by another table */
#endif

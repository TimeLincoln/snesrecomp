/* gsu_cost.h: the Super FX (GSU) step cost table, per engine (timing only; the cost-table header of the device, dev_gsu.h).
 *
 * The leaf (superfx.c, superfx_core.inc) in the new core charges nothing: at each point where the processor spends time it names the KIND of step (SFX_K_*) and the
 * length comes from the engine's table below (SuperFxTime.len); the wrapper (core_gsu.c) advances the processor's clock by it. A kind's length is per clock-select
 * (CLSR bit 0: 0 = 10.7 MHz, 1 = 21.4 MHz); the unit is the master clock (the core counts master clocks directly, shapes/superfx_shapes.h).
 *   - the length of a step is the table's number times the count the leaf gives (a multiply of 7 units is SFX_K_MULT x 7); the buffer waits (SFX_K_WAIT) have no length
 *     of their own: the leaf passes the remaining time of the ROM / RAM buffer (itself a kind: SFX_K_ROM_LATENCY / SFX_K_RAM_ACCESS set when the buffer starts);
 *   - a kind an engine does not use holds 0 (its engine has no such step).
 * The old core keeps the leaf's own literals (the values below are the same numbers; tests/shapes/gsu_cost_test.c compares them with the shape tables the probe
 * builds from the leaf). */
#ifndef SNES_SHAPES_GSU_COST_H
#define SNES_SHAPES_GSU_COST_H
#include <stdint.h>

enum {
  SFX_K_IDLE = 0,      /* one quantum of a stopped processor */
  SFX_K_WAIT,          /* a wait for a buffer: the leaf gives the remaining time (not a table length) */
  SFX_K_WAIT_RES,      /* one step of the wait for the ROM / RAM bus (SCMR RON / RAN clear) */
  SFX_K_ROM_LATENCY,   /* the ROM buffer's load after a write of R14 */
  SFX_K_RAM_ACCESS,    /* one RAM access (buffered store, plot / pixel-cache plane access, load stall) */
  SFX_K_RAM_CE,        /* the clock-enable a store takes before its access starts */
  SFX_K_RAM_CE_LOAD,   /* the extra a byte load / store stalls for */
  SFX_K_MULT,          /* the unit of a multiplier's extra steps */
  SFX_K_FILL_BYTE,     /* one byte of a cache line fill */
  SFX_K_FILL_TAIL,     /* the overhead after a line fill */
  SFX_K_HIT,           /* a program-byte fetch from the cache */
  SFX_K_FETCH_BUSY,    /* an uncached ROM fetch while the ROM buffer is busy */
  SFX_K_FETCH_ROM,     /* an uncached program-byte fetch from ROM */
  SFX_K_FETCH_RAM,     /* an uncached program-byte fetch from RAM */
  SFX_K_PLANE,         /* one plane access of a pixel flush / read */
  SFX_K_RPIX_TAIL,     /* the extra after a pixel read */
  SFX_K_START,         /* the delay between the S-CPU's start strobe and SFR.G rising */
  SFX_K_COUNT
};
typedef struct SfxCostRow { const char *name; uint8_t len[2]; const char *cite; } SfxCostRow;   /* len[clsr] */

#define SFX_BSNES_TIMING "bsnes v115 sfc/coprocessor/superfx/"
/* bsnes v115 (the reference's numbers, the model the leaf's bsnes timing reference follows) */
static const SfxCostRow sfx_cost_rows_bsnes[SFX_K_COUNT] __attribute__((unused)) = {
  [SFX_K_IDLE]        = { "idle quantum",        { 6, 6 }, SFX_BSNES_TIMING "superfx.cpp:26 main(): step(6) while SFR.G is clear" },
  [SFX_K_WAIT]        = { "buffer wait",         { 0, 0 }, SFX_BSNES_TIMING "timing.cpp:21-23,35-37 syncROMBuffer / syncRAMBuffer: step(remaining)" },
  [SFX_K_WAIT_RES]    = { "bus wait",            { 6, 6 }, SFX_BSNES_TIMING "memory.cpp:3-8,12-17,21-26,34-39 while(!ron / !ran) step(6)" },
  [SFX_K_ROM_LATENCY] = { "ROM buffer latency",  { 6, 5 }, SFX_BSNES_TIMING "timing.cpp:30-33 updateROMBuffer: romcl = clsr ? 5 : 6" },
  [SFX_K_RAM_ACCESS]  = { "RAM access",          { 6, 5 }, SFX_BSNES_TIMING "timing.cpp:44-49 writeRAMBuffer: ramcl = clsr ? 5 : 6" },
  [SFX_K_RAM_CE]      = { "RAM clock-enable",    { 0, 0 }, "not a step of the reference" },
  [SFX_K_RAM_CE_LOAD] = { "RAM load stall",      { 0, 0 }, "not a step of the reference" },
  [SFX_K_MULT]        = { "multiplier unit",     { 2, 1 }, "bsnes v115 processor/gsu/instructions.cpp:228 MULT / UMULT step(clsr ? 1 : 2) (CFGR.MS0 clear), :304 LMULT step((ms0 ? 3 : 7) * (clsr ? 1 : 2))" },
  [SFX_K_FILL_BYTE]   = { "line fill byte",      { 6, 5 }, SFX_BSNES_TIMING "memory.cpp:98-101 readOpcode: step(clsr ? 5 : 6) per byte" },
  [SFX_K_FILL_TAIL]   = { "line fill tail",      { 0, 0 }, "not a step of the reference" },
  [SFX_K_HIT]         = { "cache hit",           { 2, 1 }, SFX_BSNES_TIMING "memory.cpp:103-105 readOpcode: step(clsr ? 1 : 2)" },
  [SFX_K_FETCH_BUSY]  = { "fetch while buffered",{ 0, 0 }, "not a step of the reference" },
  [SFX_K_FETCH_ROM]   = { "ROM fetch",           { 6, 5 }, SFX_BSNES_TIMING "memory.cpp:109-113 readOpcode: step(clsr ? 5 : 6)" },
  [SFX_K_FETCH_RAM]   = { "RAM fetch",           { 6, 5 }, SFX_BSNES_TIMING "memory.cpp:114-118 readOpcode: step(clsr ? 5 : 6)" },
  [SFX_K_PLANE]       = { "pixel plane access",  { 6, 5 }, SFX_BSNES_TIMING "core.cpp:66,94,98 flushPixelCache / readPixel: step(clsr ? 5 : 6) per plane access" },
  [SFX_K_RPIX_TAIL]   = { "pixel read tail",     { 0, 0 }, "not a step of the reference" },
  [SFX_K_START]       = { "start delay",         { 0, 0 }, SFX_BSNES_TIMING "io.cpp:70 writeIO: SFR.G is set at once" },
};
/* the MiSTer SNES core's GSU (the numbers the leaf's fpga timing reference follows: docs/TIMING_REFERENCE.md "Super FX", each with its evidence there) */
#define SFX_FPGA_TIMING "MiSTer SNES GSU.vhd as recorded in docs/TIMING_REFERENCE.md (Super FX): "
static const SfxCostRow sfx_cost_rows_fpga[SFX_K_COUNT] __attribute__((unused)) = {
  [SFX_K_IDLE]        = { "idle quantum",        { 6, 6 }, SFX_FPGA_TIMING "six clocks is the longest idle quantum" },
  [SFX_K_WAIT]        = { "buffer wait",         { 0, 0 }, SFX_FPGA_TIMING "the wait is the buffer's remaining time" },
  [SFX_K_WAIT_RES]    = { "bus wait",            { 6, 6 }, SFX_FPGA_TIMING "a stall for the ROM / RAM bus is a quantum of six" },
  [SFX_K_ROM_LATENCY] = { "ROM buffer latency",  { 12, 8 }, SFX_FPGA_TIMING "the ROM buffer answers 12 (8 at CLSR=1) clocks after the instruction that changed R14" },
  [SFX_K_RAM_ACCESS]  = { "RAM access",          { 6, 5 }, SFX_FPGA_TIMING "a RAM access takes 6 (5) clocks" },
  [SFX_K_RAM_CE]      = { "RAM clock-enable",    { 2, 1 }, SFX_FPGA_TIMING "a store retires one clock-enable after its access starts" },
  [SFX_K_RAM_CE_LOAD] = { "RAM load stall",      { 2, 1 }, SFX_FPGA_TIMING "a byte load or store adds one clock-enable to the access" },
  [SFX_K_MULT]        = { "multiplier unit",     { 2, 1 }, SFX_FPGA_TIMING "the multiplier's extra cycles (they run alongside the owed fill overhead)" },
  [SFX_K_FILL_BYTE]   = { "line fill byte",      { 6, 5 }, SFX_FPGA_TIMING "a line fill reads 16 bytes at the access time" },
  [SFX_K_FILL_TAIL]   = { "line fill tail",      { 4, 2 }, SFX_FPGA_TIMING "a line fill is followed by 4 (2) clocks of overhead" },
  [SFX_K_HIT]         = { "cache hit",           { 2, 1 }, SFX_FPGA_TIMING "a cache hit takes 2 (1) clocks" },
  [SFX_K_FETCH_BUSY]  = { "fetch while buffered",{ 4, 4 }, SFX_FPGA_TIMING "an uncached fetch starts one clock-enable before the ROM buffer load ends" },
  [SFX_K_FETCH_ROM]   = { "ROM fetch",           { 6, 5 }, SFX_FPGA_TIMING "an uncached ROM fetch takes 6 (5) clocks" },
  [SFX_K_FETCH_RAM]   = { "RAM fetch",           { 6, 5 }, SFX_FPGA_TIMING "an uncached RAM fetch takes 6 (5) clocks" },
  [SFX_K_PLANE]       = { "pixel plane access",  { 6, 5 }, SFX_FPGA_TIMING "a pixel-cache plane access takes 6 (5) clocks" },
  [SFX_K_RPIX_TAIL]   = { "pixel read tail",     { 4, 2 }, SFX_FPGA_TIMING "a pixel read ends with 4 (2) clocks" },
  [SFX_K_START]       = { "start delay",         { 3, 2 }, SFX_FPGA_TIMING "SFR.G rises 3 (2 at CLSR=1) clocks after the strobe" },
};
/* the mesence engine: the numbers the leaf's mesence behavior variant runs on today are the bsnes timing numbers (MesenCE's own accounting is the gsu_mesence shape table, which the leaf does not read) */
static const SfxCostRow sfx_cost_rows_mesence[SFX_K_COUNT] __attribute__((unused)) = {
  [SFX_K_IDLE]        = { "idle quantum",        { 6, 6 }, "held: the bsnes numbers (the leaf's mesence behavior runs on them; MesenCE Gsu.cpp Step(rest) is not modeled)" },
  [SFX_K_WAIT]        = { "buffer wait",         { 0, 0 }, "held: the bsnes numbers" },
  [SFX_K_WAIT_RES]    = { "bus wait",            { 6, 6 }, "held: the bsnes numbers" },
  [SFX_K_ROM_LATENCY] = { "ROM buffer latency",  { 6, 5 }, "held: the bsnes numbers" },
  [SFX_K_RAM_ACCESS]  = { "RAM access",          { 6, 5 }, "held: the bsnes numbers" },
  [SFX_K_RAM_CE]      = { "RAM clock-enable",    { 0, 0 }, "held: the bsnes numbers" },
  [SFX_K_RAM_CE_LOAD] = { "RAM load stall",      { 0, 0 }, "held: the bsnes numbers" },
  [SFX_K_MULT]        = { "multiplier unit",     { 2, 1 }, "held: the bsnes numbers" },
  [SFX_K_FILL_BYTE]   = { "line fill byte",      { 6, 5 }, "held: the bsnes numbers" },
  [SFX_K_FILL_TAIL]   = { "line fill tail",      { 0, 0 }, "held: the bsnes numbers" },
  [SFX_K_HIT]         = { "cache hit",           { 2, 1 }, "held: the bsnes numbers" },
  [SFX_K_FETCH_BUSY]  = { "fetch while buffered",{ 0, 0 }, "held: the bsnes numbers" },
  [SFX_K_FETCH_ROM]   = { "ROM fetch",           { 6, 5 }, "held: the bsnes numbers" },
  [SFX_K_FETCH_RAM]   = { "RAM fetch",           { 6, 5 }, "held: the bsnes numbers" },
  [SFX_K_PLANE]       = { "pixel plane access",  { 6, 5 }, "held: the bsnes numbers" },
  [SFX_K_RPIX_TAIL]   = { "pixel read tail",     { 0, 0 }, "held: the bsnes numbers" },
  [SFX_K_START]       = { "start delay",         { 0, 0 }, "held: the bsnes numbers" },
};
/* the engine's table: "bsnes", "fpga", "mesence" (NULL: unknown) */
static inline const SfxCostRow *sfx_cost_rows(const char *engine) {
  if (!engine) return 0;
  if (engine[0] == 'b') return sfx_cost_rows_bsnes;
  if (engine[0] == 'f') return sfx_cost_rows_fpga;
  if (engine[0] == 'm') return sfx_cost_rows_mesence;
  return 0;
}
/* The processor's clock against the master clock: a processor clock lasts master / gsu master clocks (the cost table's header: a ratio, not a step length). The reference simulator
 * runs the processor at its board's crystal. */
typedef struct SfxClockRatio { uint32_t gsu, master; const char *cite; } SfxClockRatio;
static const SfxClockRatio sfx_clock_bsnes __attribute__((unused)) = { 21440000u, 21477272u,
  SFX_BSNES_TIMING "superfx.cpp:51 create(Enter, Frequency * overclock) with Frequency = the board's oscillator (sfc/cartridge/load.cpp:337: 21.44 MHz, GSU-1 / GSU-2); timing.cpp:17 clock += clocks * cpu.frequency; "
  "cpu/timing.cpp:21-25 coprocessor->clock -= Clocks * coprocessor->frequency (the CPU's 21477272 against the processor's 21440000)" };
static const SfxClockRatio sfx_clock_fpga __attribute__((unused)) = { 1u, 1u, SFX_FPGA_TIMING "the GSU runs on the SNES master clock" };
static const SfxClockRatio sfx_clock_mesence __attribute__((unused)) = { 1u, 1u, "held: the master clock (the leaf's mesence behavior runs on it)" };
static inline const SfxClockRatio *sfx_clock_ratio(const char *engine) {
  if (!engine) return 0;
  return engine[0] == 'b' ? &sfx_clock_bsnes : engine[0] == 'f' ? &sfx_clock_fpga : engine[0] == 'm' ? &sfx_clock_mesence : 0;
}
#endif

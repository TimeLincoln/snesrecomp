/* sdd1_cost.h: the S-DD1 step cost table, per engine (timing only; the cost-table header of the device, dev_sdd1.h).
 *
 * The S-DD1 has no instruction stream and no clock of its own in the timing references: it is a decompressor behind the S-CPU's read of the ROM, and its registers. The unit of the device
 * is an OPERATION: an access of a register of its window, a snoop of a DMA channel register, the start of a decompression (the decompressor's init at the first matching read) and one
 * decompressed byte. The leaf (sdd1.c) in the new core charges nothing: at each operation it names the KIND (SDD1_K_*) and the length comes from the engine's table below (Sdd1Time.len); the
 * wrapper (core_sdd1.c) charges it. The unit is a master clock (the chip has no clock to take a ratio against). A length of 0 is an operation that takes no time: the S-CPU's access that makes it
 * is its time (its own bus cycle, charged by the S-CPU's table). The old core keeps the leaf's own literals (none: sdd1_sync charges nothing; the values below are the same numbers). */
#ifndef SNES_SHAPES_SDD1_COST_H
#define SNES_SHAPES_SDD1_COST_H
#include <stdint.h>

enum {
  SDD1_K_REG = 0,      /* an access of a register ($4800-$480f read or write) or the snoop of a DMA channel register ($4300-$437f write) */
  SDD1_K_INIT,         /* the decompressor's start, in the first matching read of a transfer */
  SDD1_K_BYTE,         /* one decompressed byte, in the matching read that returns it */
  SDD1_K_COUNT
};
typedef struct Sdd1CostRow { const char *name; uint8_t len; const char *cite; } Sdd1CostRow;

#define SDD1_BSNES_TIMING "bsnes v115 sfc/coprocessor/sdd1/ "
/* bsnes v115 (the reference's numbers, the model the leaf's bsnes behavior follows): every operation is made inside the S-CPU's access, with no step of the chip's own: SDD1 is not a Thread
 * (sdd1.hpp: no clock, no main(); system.cpp:203 power() only) and neither the register handlers nor the decompressor (decompressor.cpp) call step() or wait. */
static const Sdd1CostRow sdd1_cost_rows_bsnes[SDD1_K_COUNT] __attribute__((unused)) = {
  [SDD1_K_REG]  = { "register access", 0, SDD1_BSNES_TIMING "sdd1.cpp:33-60 ioRead / ioWrite and :62-76 dmaRead / dmaWrite: a register read or write, the snoop of $43x2-$43x6 and the pass on to cpu.readDMA / writeDMA; no step" },
  [SDD1_K_INIT] = { "decompressor start", 0, SDD1_BSNES_TIMING "sdd1.cpp:105-110 mcuRead: decompressor.init(addr) (decompressor.cpp:269-282) in the first matching read; the reads of the first two bytes go through mmcRead (:78-86), no step" },
  [SDD1_K_BYTE] = { "decompressed byte", 0, SDD1_BSNES_TIMING "sdd1.cpp:112-119 mcuRead: decompressor.read() (decompressor.cpp:284-286, OL::decompress :238-262) runs to the byte inside the read that returns it, no step: the byte is the read's own" },
};
/* the engine's table: the bsnes numbers (device work is bsnes-only for now: an engine that borrows the device runs on them); NULL: unknown */
static inline const Sdd1CostRow *sdd1_cost_rows(const char *engine) {
  if (!engine) return 0;
  return sdd1_cost_rows_bsnes;
}
#endif

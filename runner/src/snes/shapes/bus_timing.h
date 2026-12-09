/* bus_timing.h: per-device bus timing as data (the 65816 instruction shapes read it through the device; designs/architecture.md "Shapes"):
 * how long an access takes by address region, per device. One copy, replacing the five hand copies of the S-CPU rule (cpu_state.c
 * cpu_region_speed, aot_cycle_shapes.c aot_region_speed_for, interp_bridge.c bridge_region_speed, snes_cycles.h snes_region_speed,
 * recompiler/snes_cycles.py region_speed) and the SA-1's memory rules (sa1.c).
 *   S-CPU: rules in order, first match wins: bank range, address range, clocks with MEMSEL ($420D bit 0) clear and set.
 *   SA-1: the three shared memories and how each side addresses them, conflict-free access cost in SA-1 clocks, and the S-CPU-cycle hold
 *         windows the SA-1 must avoid (the ownership timeline's rule), as far as sa1.c models them.
 * The old core reads no timing reference here: both references share the tables (descriptors differ, storage and hash are equal). */
#ifndef SNES_SHAPES_BUS_TIMING_H
#define SNES_SHAPES_BUS_TIMING_H
#include <stdint.h>
#include "shape_ref.h"

typedef struct BusRule { uint8_t bank_lo, bank_hi; uint16_t addr_lo, addr_hi; uint8_t clocks_slow, clocks_fast; } BusRule;
typedef struct ScpuBusTiming {
  const char *name;
  uint8_t internal_clocks;     /* an internal (no bus) cycle: 6 */
  uint8_t memsel_default;      /* MEMSEL after reset: 0 (slow) */
  uint8_t n;
  BusRule rule[10];
} ScpuBusTiming;

enum { BUS_MEM_OTHER = 0, BUS_MEM_ROM = 1, BUS_MEM_BWRAM = 2, BUS_MEM_IRAM = 3 };   /* the order of sa1.c's SA1_MEM_* */
typedef struct BusMask { uint32_t mask, value; } BusMask;   /* an address is in the class when (a & mask) == value; a class is an OR of up to three */
typedef struct Sa1BusTiming {
  const char *name;
  uint32_t master_per_clock;          /* master clocks per SA-1 clock: 2 */
  BusMask sa1_rom[2], sa1_bwram[3], sa1_iram[2];   /* as the SA-1's own address decoding sees them (sa1.c sa1_rom_address ...) */
  BusMask cpu_bwram[2], cpu_iram[1];  /* as the S-CPU's address sees them (sa1.c cpu_memory; ROM is sa1_rom) */
  /* conflict-free access cost in SA-1 clocks (accurate model); the fast/hybrid models: fast_bwram for BW-RAM, fast_other for the rest */
  uint8_t rom_data, rom_word_read, rom_fetch_hit, bwram, iram, other;
  uint8_t fast_bwram, fast_other;
  uint8_t bwram_clocks_in_a_row, rom_word_clocks_in_a_row;   /* SA-1 clocks the memory must be free in a row: BW-RAM access 2, a ROM word read 2 */
  /* what an S-CPU bus cycle holds against the SA-1: a cycle of at most short_cycle_clocks holds the whole cycle; longer: ROM/BW-RAM from
   * hold_from_start clocks into it, I-RAM for its last iram_hold_last clocks */
  uint8_t short_cycle_clocks, hold_from_start, iram_hold_last;
  /* S-CPU DMA slots and DRAM refresh (8-clock slots): the second half of every slot is the S-CPU side's; refresh leaves I-RAM free */
  uint8_t dma_slot_clocks, dma_slot_hold_from, refresh_leaves_iram_free;
} Sa1BusTiming;

uint64_t bus_scpu_hash(const ScpuBusTiming *t);
uint64_t bus_sa1_hash(const Sa1BusTiming *t);
const ScpuBusTiming *scpu_bus_timing(ShapeRef ref);
const Sa1BusTiming *sa1_bus_timing(ShapeRef ref);
uint64_t scpu_bus_timing_hash(ShapeRef ref);
uint64_t sa1_bus_timing_hash(ShapeRef ref);
int scpu_bus_timing_register(void);
int sa1_bus_timing_register(void);

/* S-CPU: clocks of one access at a 24-bit address. */
unsigned bus_scpu_clocks(const ScpuBusTiming *t, uint32_t addr24, int memsel);
/* SA-1: which shared memory, as the SA-1 addresses it / as the S-CPU does. */
unsigned bus_sa1_memory(const Sa1BusTiming *t, uint32_t sa1_addr);
unsigned bus_sa1_cpu_memory(const Sa1BusTiming *t, uint32_t cpu_addr);
/* SA-1 clocks of a conflict-free access of `memory` (accurate model unless `accurate` is 0). `fetch_miss`: a program fetch whose ROM word is not held. */
unsigned bus_sa1_clocks(const Sa1BusTiming *t, unsigned memory, int accurate, int fetch, int fetch_miss);
/* Whether an S-CPU log entry holds `memory` at some clock of [t0, t1): kind 0 a bus cycle, 1 a DMA/HDMA slot run, 2 a refresh. start/end its span. */
enum { BUS_ENTRY_CYCLE = 0, BUS_ENTRY_DMA = 1, BUS_ENTRY_REFRESH = 2 };
int bus_sa1_entry_holds(const Sa1BusTiming *t, unsigned entry_kind, unsigned memory, uint64_t start, uint64_t end, uint64_t t0, uint64_t t1);
#endif

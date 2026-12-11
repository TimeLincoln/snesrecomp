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
  uint8_t bwram_clocks_in_a_row, rom_word_clocks_in_a_row;   /* SA-1 clocks the memory must be free in a row: BW-RAM access 2; a ROM word read (none in any row: 0) */
  /* what an S-CPU bus cycle holds against the SA-1: a cycle of at most short_cycle_clocks holds the whole cycle; longer: ROM/BW-RAM from
   * hold_from_start clocks into it to its end. I-RAM is the windows model's own contention rule (bus_sa1_entry_holds), not a field. */
  uint8_t short_cycle_clocks, hold_from_start;
  /* S-CPU DMA slots and DRAM refresh (8-clock slots): the second half of every slot is the S-CPU side's; refresh leaves I-RAM free */
  uint8_t dma_slot_clocks, dma_slot_hold_from, refresh_leaves_iram_free;
  /* The conflict model (spec 1.3a, per timing model). BUS_CONFLICT_WINDOWS (0): the hold windows above decide (fpga: logic analyzer / MiSTer). BUS_CONFLICT_CPU_ADDRESS: the
   * bsnes model: no windows; at each conflict test of an SA-1 access (the SA-1's time after the steps so far) the S-CPU's last address (cpu.r.mar, set by bus cycles and DMA/HDMA
   * transfers, kept through internal cycles, refresh and DMA overhead) is classed with cpu_bwram / cpu_iram / sa1_rom; a conflict adds conflict_step_clocks. An access costs its
   * conflict-free clocks, then conflict_checks[memory] tests in sequence, each after the clocks so far. The SA-1 sees the S-CPU at its synchronized step ends: a read's is
   * conflict_cpu_sync_read_lead clocks before its end, any other cycle's at its end, a DMA byte's at 4 and 8. */
  uint8_t conflict_model, conflict_step_clocks, conflict_cpu_sync_read_lead;
  uint8_t conflict_checks[4];     /* by BUS_MEM_*: other, ROM, BW-RAM, I-RAM */
  /* BUS_CONFLICT_SAMPLED (mesence, MesenCE Sa1Cpu.cpp:127-150 ProcessCpuCycle): the S-CPU's memory CLASS (not its address) is sampled once per SA-1 instruction, from its last access
   * (Sa1::GetSnesCpuMemoryType); an access is charged by the class of the SA-1's PREVIOUS access, `sampled_lag` accesses back (GetSa1MemoryType is set after the cycle is charged), so the
   * charge is: base[prev]; if the sampled S-CPU class equals prev's (a conflict; never for BUS_MEM_OTHER, where MesenCE's registers are excluded) + conflict[prev], and when the S-CPU's
   * last cycle was fast_clocks master clocks long a further fast_extra[prev] (I-RAM only). Internal cycles cost internal_cycle. The jump costs (IdleEndJump, IdleTakeBranch,
   * bsnes idleJump) are not here: they are execution-model behavior (user decision 2026-12-09; sa1_behavior_*.inc jump_extra).
   * Also model gaps recorded as data: no SA-1 prefetch or hold windows, MesenCE has no SA-1 H/V timers (sa1_mesence_event_table). */
  uint8_t sampled_lag, sampled_fast_clocks, sampled_internal;
  uint8_t sampled_base[4], sampled_conflict[4], sampled_fast_extra[4];   /* by BUS_MEM_* */
} Sa1BusTiming;
enum { BUS_CONFLICT_WINDOWS = 0, BUS_CONFLICT_CPU_ADDRESS = 1, BUS_CONFLICT_SAMPLED = 2 };

uint64_t bus_scpu_hash(const ScpuBusTiming *t);
uint64_t bus_sa1_hash(const Sa1BusTiming *t);
const ScpuBusTiming *scpu_bus_timing(ShapeRef ref);
const Sa1BusTiming *sa1_bus_timing(ShapeRef ref);
uint64_t scpu_bus_timing_hash(ShapeRef ref);
uint64_t sa1_bus_timing_hash(ShapeRef ref);
int scpu_bus_timing_register(void);
int sa1_bus_timing_register(void);
int sa1_bus_timing_register_mesence(void);   /* ("sa1", mesence, QM_SHAPE_BUS) */

/* S-CPU: clocks of one access at a 24-bit address. */
unsigned bus_scpu_clocks(const ScpuBusTiming *t, uint32_t addr24, int memsel);
/* SA-1: which shared memory, as the SA-1 addresses it / as the S-CPU does. */
unsigned bus_sa1_memory(const Sa1BusTiming *t, uint32_t sa1_addr);
unsigned bus_sa1_cpu_memory(const Sa1BusTiming *t, uint32_t cpu_addr);
/* SA-1 clocks of a conflict-free access of `memory` (accurate model unless `accurate` is 0). `fetch_miss`: a program fetch whose ROM word is not held. */
unsigned bus_sa1_clocks(const Sa1BusTiming *t, unsigned memory, int accurate, int fetch, int fetch_miss);
/* The bsnes conflict model over a list of S-CPU cycles. kind: 0 a read (synchronizes `lead` clocks before its end), 1 a write or an internal cycle (at its end), 2 a DMA byte
 * (at 4 and 8). `sets`: the cycle sets the address (internal cycles, refresh and DMA overhead do not). A kind 1 cycle that sets nothing (an internal cycle, a refresh) does not synchronize; kind 3 is a synchronization with no length (a scanline start). */
/* kind 4: a run of DMA bytes (ShapeScpuPoints.dma_sets_mar): `n` transfers of `slot` clocks on consecutive addresses, the first at start + off (cpu/dma.cpp:97: mar = the byte's A-bus address at its
 * transfer's start; the transfer's two steps synchronize at +4 and +8, :64-69); addr: the first address, step: +1 / -1 / 0 (the low 16 bits move, the bank stays). It sets the address. align (n == 0): a synchronization at start + off, the end of the DMA's alignment step (cpu/timing.cpp:196-199 step(8 - dmaCounter()) is synchronized); tail: the piece it belongs to ends the DMA, whose tail step (cpu/timing.cpp:196-199, synchronized) ends with the piece. */
typedef struct BusCpuCycle { uint64_t start; uint32_t len; uint32_t addr; uint8_t kind; uint8_t sets; int8_t step; uint8_t slot; uint32_t n; int32_t off; uint8_t tail, align, refresh, cut; } BusCpuCycle;
static inline uint32_t bus_cpu_run_addr(const BusCpuCycle *c, uint32_t i) { return (c->addr & 0xff0000u) | ((c->addr + (uint32_t)((int32_t)c->step * (int32_t)i)) & 0xffffu); }
/* the address a cycle leaves in the register (a run: its last byte's) */
/* the end of the DRAM refresh that follows cycle j when it ends at `end` (line synchronizations may lie between), else `end` */
uint64_t bus_cpu_refresh_end_after(const BusCpuCycle *c, unsigned n, unsigned j, uint64_t end);
static inline uint32_t bus_cpu_cycle_end_addr(const BusCpuCycle *c) { return c->kind == 4 && c->n ? bus_cpu_run_addr(c, c->n - 1) : c->addr; }
/* The S-CPU's last address as the SA-1 sees it at SA-1 time T: the address set by the first cycle whose synchronized step ends after T (kept from earlier cycles when it sets none). */
uint64_t bus_cpu_line_reach(const Sa1BusTiming *t, const BusCpuCycle *c, unsigned n, unsigned j);   /* where the SA-1 may run to at the scanline start c[j] (kind 3) */
uint32_t bus_sa1_cpu_address_at(const Sa1BusTiming *t, const BusCpuCycle *c, unsigned n, uint64_t T, uint32_t initial);
/* SA-1 clocks of one access of `memory` starting at SA-1 time `at` (master clocks): the conflict-free cost plus a step per conflict test that finds the S-CPU's address in the same memory. */
unsigned bus_sa1_access_clocks(const Sa1BusTiming *t, unsigned memory, int fetch, uint64_t at, const BusCpuCycle *c, unsigned n, uint32_t initial);
/* The mesence conflict model: SA-1 clocks of one access whose preceding access (sampled_lag back) was of class `prev`, with the S-CPU's sampled class `cpu` and the clocks of its last cycle. */
unsigned bus_sa1_sampled_clocks(const Sa1BusTiming *t, unsigned prev, unsigned cpu, unsigned cpu_clocks);
/* Whether an S-CPU log entry holds `memory` at some clock of [t0, t1): kind 0 a bus cycle, 1 a DMA/HDMA slot run, 2 a refresh. start/end its span. */
enum { BUS_ENTRY_CYCLE = 0, BUS_ENTRY_DMA = 1, BUS_ENTRY_REFRESH = 2 };
int bus_sa1_entry_holds(const Sa1BusTiming *t, unsigned entry_kind, unsigned memory, uint64_t start, uint64_t end, uint64_t t0, uint64_t t1);
#endif

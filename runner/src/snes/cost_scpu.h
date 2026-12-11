/* cost_scpu: the S-CPU's cost-table header (neutral): the segment kinds of the step cost every engine's table must give (DevCostTable rows, em_frame.h). A segment is an
 * indivisible length in master clocks keyed by (segment, selector): an internal cycle, one stopped step, and the bus map, four rows per decode-order index `sel` (bank range, address range,
 * the clocks at MEMSEL 0 and at MEMSEL 1). The header holds no value: the lengths are the engines' (the engine headers, em_*.h). Contention rules that read another device's
 * cycles are execution-model rules, not cost rows. */
#ifndef SNES_COST_SCPU_H
#define SNES_COST_SCPU_H
#include "dev_spec.h"

enum { SCPU_SEG_INTERNAL = 1, SCPU_SEG_STOP = 2, SCPU_SEG_BUS_BANKS = 3, SCPU_SEG_BUS_ADDR = 4, SCPU_SEG_BUS_SLOW = 5, SCPU_SEG_BUS_FAST = 6 };
/* one cost row set of the bus map: rows of decode-order index i (bank range, address range, clocks at MEMSEL 0 and 1) */
#define EM_SCPU_BUS(i, blo, bhi, alo, ahi, slow, fast, src) \
  { SCPU_SEG_BUS_BANKS, (i), ((uint32_t)(blo) << 8) | (bhi), src }, { SCPU_SEG_BUS_ADDR, (i), ((uint32_t)(alo) << 16) | (ahi), src }, \
  { SCPU_SEG_BUS_SLOW, (i), (slow), src }, { SCPU_SEG_BUS_FAST, (i), (fast), src }
static const EmCostSegDef cost_scpu_segs[] = {
  { SCPU_SEG_INTERNAL, "internal", "the length of an internal (idle) cycle", 1 },
  { SCPU_SEG_STOP, "stop", "the length of one step while the CPU is stopped (a row absent: an internal cycle)", 0 },
  { SCPU_SEG_BUS_BANKS, "bus.banks", "per bus-map index: the bank range (low, high)", 1 },
  { SCPU_SEG_BUS_ADDR, "bus.addr", "per bus-map index: the address range (low, high)", 1 },
  { SCPU_SEG_BUS_SLOW, "bus.slow", "per bus-map index: the clocks of an access at the slow memory speed", 1 },
  { SCPU_SEG_BUS_FAST, "bus.fast", "per bus-map index: the clocks of an access at the fast memory speed", 1 },
};
static const EmCostSpec cost_scpu_spec = { EM_DEV_SCPU, EM_COST_SEGMENTS, "scpu", cost_scpu_segs, sizeof cost_scpu_segs / sizeof cost_scpu_segs[0], NULL };
#endif

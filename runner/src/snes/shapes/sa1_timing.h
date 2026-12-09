/* sa1_timing.h: shape tables for the SA-1's internals that are not instructions, DMA or bus-region cost: the arithmetic unit
 * (multiply, divide, cumulative sum), the variable-length bit port, the H/V timer and its IRQ, the S-CPU <-> SA-1 message and IRQ
 * registers. The old core has no bsnes/fpga branch in the SA-1 (sa1.c names none), so both references share the entries. The SA-1
 * clock is 2 master clocks per SA-1 cycle (sa1.c SA1_MASTER_CLOCKS_PER_CPU_CYCLE); the timer counts master clocks. */
#ifndef SNES_SHAPES_SA1_TIMING_H
#define SNES_SHAPES_SA1_TIMING_H
#include "dev_shape.h"

enum Sa1Event {
  SA1_E_CYCLE = 0,            /* master clocks per SA-1 cycle */
  SA1_E_ARITH_MUL,            /* $2254 write -> $2306-$230A: latency */
  SA1_E_ARITH_DIV,
  SA1_E_ARITH_MAC,            /* cumulative sum: also sets the overflow bit $230B at the same point */
  SA1_E_VBIT_ADVANCE,         /* $2258 write (auto-increment off): the bit pointer advances at once */
  SA1_E_VBIT_READ_ADVANCE,    /* $230D read (auto-increment on): the pointer advances after the high byte */
  SA1_E_TIMER_RESET,          /* $2211 write: both counters to 0 at the write */
  SA1_E_TIMER_LINE,           /* a timer line lasts 1364 counts (normal) ... */
  SA1_E_TIMER_LINE_LINEAR,    /* ... or 2048 (linear mode) */
  SA1_E_TIMER_FIELD,          /* V counter wraps after 262 lines (normal) ... */
  SA1_E_TIMER_FIELD_LINEAR,   /* ... or 512 (linear: & 0x1ff) */
  SA1_E_TIMER_MATCH_H,        /* H match: counter == HCNT * 4 (first count after a reset: HCNT * 4, or a whole line for 0) */
  SA1_E_TIMER_MATCH_V,        /* V-only match: H == 0 on line VCNT */
  SA1_E_TIMER_FLAG,           /* $2301.6 set at the matching count; seen by the next read / instruction boundary */
  SA1_E_TIMER_READ_LATCH,     /* $2302 read latches both counters (H as count >> 2) */
  SA1_E_MSG_SCPU_TO_SA1_IRQ,  /* $2200 write bit 7: $2301.7 flag set at the write */
  SA1_E_MSG_SCPU_TO_SA1_NMI,  /* $2200 bit 4 */
  SA1_E_MSG_SA1_TO_SCPU_IRQ,  /* $2209 write bit 7: $2300.7 flag set and the S-CPU line announced at the SA-1's own clock */
  SA1_E_MSG_FLAG_CLEAR,       /* $2202 / $220B write: flag cleared at the write */
  SA1_E_SYNC_MARGIN,          /* the lazy S-CPU->SA-1 sync reaches this many clocks before the end of the log (SA1_LAZY_MARGIN) */
  SA1_E_BWRAM_BITMAP,         /* a bitmap-window BW-RAM access costs the plain BW-RAM access (no cycle of its own) */
  SA1_E_COUNT
};

const DevTable *sa1_event_table(DevRef ref);
const QmShapeTable *sa1_event_shapes(DevRef ref);

/* Master clocks from a counter reset ($2211) to the first IRQ flag for the given mode (evaluated from the table). */
uint64_t sa1_timer_first_match(DevRef ref, int h_en, int v_en, unsigned hcnt, unsigned vcnt, int linear);
int sa1_timing_register(void);   /* registers into the device's DeviceShapeSet: 0, or -1 when a class slot is taken by another table */
#endif

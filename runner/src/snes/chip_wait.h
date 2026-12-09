/* chip_wait.h: the declarative hookup of a lazily synced coprocessor to the S-CPU's signal wait (interp_bridge.c, signal_wait_bridge.inc).
 *
 * A recognized pure S-CPU wait loop (the idle-loop table) that reads a coprocessor status byte waits for the chip's announcement instead of
 * spinning: the chip is run once, to just before its next change of what the loop reads, and the laps that cannot see the change are charged
 * as one repeat entry. The wait code knows no chip. A chip is one ChipWaitHook, listed in cart.c's table; adding a chip or a loop site is a
 * table entry (ranges, mask, and the two callbacks) plus a test.
 *
 * Stable mask: the bits of the byte read that cannot change before the chip's next announced change (the change `hold` reports). The wait
 * accepts a loop only when every lap read is "LDA <covered byte> / AND #imm" with imm inside the mask: the lap's registers, flags and branch
 * are then a function of stable bits alone, so the skipped laps are the laps already run. */
#ifndef SNES_CHIP_WAIT_H
#define SNES_CHIP_WAIT_H
#include <stdint.h>

struct Cart;
#define CW_NEVER UINT64_MAX

typedef struct ChipWaitRange {
  uint16_t lo, hi;   /* offsets [lo, hi) in the system banks ($00-$3F, $80-$BF) */
  uint8_t mask;      /* stable bits of every byte read there */
} ChipWaitRange;

typedef struct ChipWaitHook {
  const char *name;                      /* the switch name (SNESRECOMP_ANNOUNCE_OFF=name,...) */
  const ChipWaitRange *ranges;
  unsigned nranges;
  /* The chip is in a state the wait may use (lazily synced, no hosts running inside it, no overclock, ...). */
  int (*present)(const void *chip);
  /* The chip is caught up to `from` (the S-CPU's clock) and is run to min(limit, just before its next change of the watched condition), in
   * one call. Returns V, the first S-CPU clock at which a read sees the change (CW_NEVER: none before `limit`). Idempotent: called again
   * with the chip already held it returns the same V. */
  uint64_t (*hold)(void *chip, uint64_t from, uint64_t limit);
} ChipWaitHook;

/* The table (cart.c). Lookup: the hookup covering a read of `adr` (24-bit S-CPU address), enabled by the switch and present on `cart`. */
const ChipWaitHook *cart_wait_find(const struct Cart *cart, uint32_t adr, uint8_t *mask);
/* Hold `h`'s chip (see ChipWaitHook.hold) and leave the cart's lazy bookkeeping as "the chip is ahead of the S-CPU". */
uint64_t cart_wait_hold(struct Cart *cart, const ChipWaitHook *h, uint64_t from, uint64_t limit);
#endif

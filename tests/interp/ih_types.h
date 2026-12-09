/* ih_types.h: plain data shared by the interp harness (tests/interp): the architectural register set as the harness sees it, the bus-event record of
 * the bsnes oracle, and the independent bus timing the expected cycle lengths come from. No runtime header is included: the oracle and the timing
 * rules are written from the reference's documented behavior (facts/interp-bsnes-conformance.md, facts/dma-fpga-sim.md), not from the code under test. */
#ifndef IH_TYPES_H
#define IH_TYPES_H
#include <stdbool.h>
#include <stdint.h>

typedef struct IhRegs {
  uint16_t a, x, y, sp, pc, dp;
  uint8_t k, db;
  bool c, z, v, n, i, d, xf, mf, e;
} IhRegs;

enum { IH_EV_R = 1, IH_EV_W = 2, IH_EV_I = 3 };   /* the values of core_log.h CORE_ACC_READ / WRITE / IDLE (checked by the fixture) */
typedef struct IhEv { uint8_t t, v; uint32_t adr; } IhEv;
#define IH_MAXEV 64

/* The master clocks of one bus access at `addr24` (fast: MEMSEL set), bsnes cpu-memory.cpp's decode; an internal cycle is IH_INTERNAL_CLOCKS. */
#define IH_INTERNAL_CLOCKS 6u
static inline unsigned ih_bus_clocks(uint32_t addr24, int fast) {
  const unsigned bank = (addr24 >> 16) & 0xff, a = addr24 & 0xffff;
  if (bank >= 0x40 && bank <= 0x7f) return 8;
  if (bank >= 0xc0) return fast ? 6 : 8;
  /* banks 00-3f and 80-bf */
  if (a < 0x2000) return 8;
  if (a < 0x4000) return 6;
  if (a < 0x4200) return 12;
  if (a < 0x6000) return 6;
  if (a < 0x8000) return 8;
  return (bank >= 0x80 && fast) ? 6 : 8;
}
#endif

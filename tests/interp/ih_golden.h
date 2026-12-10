/* ih_golden.h: the golden bus-cycle traces of the bsnes v115 65816 core (tests/interp/golden/bsnes-v115-insn.trace), loaded as data. Each case is a start state, the bus
 * cycles of one instruction or interrupt entry (reads carry the value read), and the registers after. The cases are produced by the reference core itself (measurement
 * tooling outside this repo, the header of the file names the build and generator); nothing in the tests re-derives a rule from them. */
#ifndef IH_GOLDEN_H
#define IH_GOLDEN_H
#include <stddef.h>
#include "ih_types.h"

typedef struct IhGold {
  char kind;               /* 'i' instruction, 'n' NMI entry, 'q' IRQ entry */
  bool pending;            /* an interrupt is pending at the instruction's last cycle (idleIRQ) */
  IhRegs in, out;
  unsigned n;              /* events */
  IhEv ev[IH_MAXEV];
} IhGold;

/* Loads every case of the file; NULL (and a message on stderr) when it cannot be read or a line is malformed. The caller frees the array. */
IhGold *ih_golden_load(const char *path, size_t *count);
uint8_t ih_golden_pack_p(const IhRegs *g);
#endif

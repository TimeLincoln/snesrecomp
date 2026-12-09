/* ih_rules.h: the per-timing-model rules the harness expects, written from the model sources' documented behavior and measurements, not from the
 * model registry (shape_models_builtin.c): where in a bus cycle an interrupt is sampled, and where a halt request is seen. The test compares the
 * core against these. bsnes: facts/interp-bsnes-conformance.md, cpu/irq.cpp lastCycle(), cpu/timing.cpp step(). fpga: facts/dma-fpga-sim.md
 * ("Within-instruction landing", "idleIRQ"). mesence: facts/mesence-conformance.md section 3 (only the rules the S-CPU harness uses). */
#ifndef IH_RULES_H
#define IH_RULES_H
#include <stdint.h>
#include <string.h>

/* Clocks after the START of an instruction's last cycle up to which an interrupt due time still counts as pending there (taken at this instruction's end;
 * in the 31 idleIRQ opcodes the last cycle is then a read of PC). */
static inline int ih_irq_sample(const char *timing) { return !strcmp(timing, "fpga") ? 4 : 0; }
static inline int ih_nmi_sample(const char *timing) { return !strcmp(timing, "fpga") ? -1 : 0; }

typedef struct IhCyc { uint64_t start; unsigned len; int is_read, is_write; } IhCyc;
/* The check points (absolute clocks) at which a halt request of `refresh` (else HDMA) is seen in cycle `c`, and the lag (whole cycles that run after the
 * cycle that saw it before it takes the bus; 0 = at the check itself). Returns the number of check points (<= 2).
 * *exact: the sources decide a request due exactly AT a check point (the fpga HDMA flop: due <= start + 2 is seen, start + 3 is not: measured, "pos" 0..2 / 3..).
 * Where it is 0 the sources do not say whether the check sees a request due at its own clock (a step check after the step vs a request raised in it): the harness
 * does not assert those dues, and a request due strictly between checks is seen by the next check. */
static inline unsigned ih_halt_checks(const char *timing, int refresh, const IhCyc *c, uint64_t out[2], unsigned *lag, int *exact) {
  const uint64_t end = c->start + c->len;
  unsigned n = 0;
  *exact = 0;
  if (!strcmp(timing, "fpga")) {
    if (refresh) { *lag = 0; out[n++] = end; }                     /* the refresh starts at the first cycle boundary */
    else { *lag = 1; *exact = 1; out[n++] = c->start + 3; }                    /* the HBLANK request is sampled 3 clocks after the cycle start */
  } else {   /* bsnes (the mesence rules differ: not used by the harness's halt sweeps) */
    if (c->is_read) out[n++] = end - 4;                            /* a read: also 4 clocks before its end */
    out[n++] = end;
    *lag = refresh ? 0 : 1;
  }
  return n;
}
#endif

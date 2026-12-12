/* core_sdd1.h: the S-DD1 as a device of the new core (designs/device-cpu-unify.md; designs/central-queue.md, DECIDED 2026-12-11: every device on the same CPU-style model; units are operations for a device
 * with no instruction stream).
 *
 * The leaf (snes/sdd1.c) keeps the chip's registers, the bank mapper and the decompressor; the wrapper owns what the chip costs, the way core_dsp1.c and core_cx4.c own theirs:
 *   - the leaf charges no time: it names each OPERATION's steps (shapes/sdd1_cost.h SDD1_K_*) and the wrapper takes the length from the ENGINE'S COST TABLE (sdd1_cost_rows), checking the recorded
 *     steps against the step list the leaf predicted before the operation (the decode-ahead);
 *   - the chip has no timeline: it is not a member of the scheduler and has no log. The timing references make every operation inside the S-CPU's (or the DMA's) own access and charge nothing
 *     for it (every length 0), so no unit is published; an engine whose table gives a length is refused (there is no wait to charge it to);
 *   - the S-CPU's side: the register window $4800-$480f (read and write), the snoop of the DMA channel registers $4300-$437f (every write), and the reads of banks $C0-$FF while a channel is
 *     enabled (a match with a channel's source address returns the decompressed byte; any other read is the board's plain ROM read);
 *   - the chip has no line to the S-CPU: no link, no poll hook. */
#ifndef CORE_SDD1_H
#define CORE_SDD1_H
#include <stdint.h>
#include "snes/sdd1.h"
#include "snes/cart.h"
#include "snes/shapes/sdd1_cost.h"
#include "snes/shapes/shape_ref.h"
#include "shapes/dev_shape.h"

typedef struct CoreSdd1 {
  Sdd1 *d;                     /* borrowed from the cart */
  Sdd1Time time;               /* the leaf's seam (the hooks below) */
  uint8_t len[SDD1_K_COUNT];   /* the engine's cost table by kind */
  const Sdd1CostRow *rows;
  DevRef cost, exec;
  Sdd1StepPred pred[SDD1_PRED_MAX];   /* the operation's step list, predicted before it ran */
  int npred;                   /* its length; -1: not checked (no prediction was made) */
  int seen;                    /* steps of the list recorded */
  uint8_t inop;                /* an operation is in progress */
  /* statistics (not state) */
  uint64_t operations, decoded, steps, kind_steps[SDD1_K_COUNT], io_reads, io_writes, snoops, stream_reads, stream_starts;
} CoreSdd1;

/* `d`: the cart's S-DD1; `cost`: the engine whose cost table charges every step; `exec`: the behavior variant. 0 on failure (an engine row this wrapper does not implement, a length it cannot charge). */
int core_sdd1_init(CoreSdd1 *w, Sdd1 *d, Cart *cart, DevRef cost, DevRef exec);
void core_sdd1_free(CoreSdd1 *w);
/* is the address the chip's register window ($4800-$480f of banks $00-$3F / $80-$BF) */
int core_sdd1_space(uint32_t a24);
/* a read of `a24` the chip makes (a register of the window; the decompressed byte of a read of banks $C0-$FF matching a stream): 1 and *out, else 0 (the board makes the read) */
int core_sdd1_cpu_read(CoreSdd1 *w, uint32_t a24, uint8_t *out);
int core_sdd1_cpu_peek(CoreSdd1 *w, uint32_t a24, uint8_t *out);   /* the same with no operation made and nothing consumed */
void core_sdd1_cpu_write(CoreSdd1 *w, uint32_t a24, uint8_t v);    /* a write of the window; the bank registers change the ROM map of the cart */
void core_sdd1_dma_write(CoreSdd1 *w, uint16_t adr, uint8_t v);   /* a write of $4300-$437f (the snoop) */
#endif

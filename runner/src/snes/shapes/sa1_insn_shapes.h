/* sa1_insn_shapes: the SA-1's 65816 instruction tables of the bsnes and fpga models (designs/central-queue.md, DECIDED 2026-12-09: the SA-1 joins the
 * execution model like the S-CPU), built the way the mesence one is (sa1_mesence.c): the shared 65816 cycle lists (shape65, from interp816) with every
 * cycle one SA-1 clock (2 master clocks) as its nominal length, and the step edges (row 0, the instruction start, cuttable by every event kind; every
 * later cycle boundary an empty-mask row: the SA-1 takes events only between instructions). The real length of each cycle is a run-time cost of the
 * model's bus row (bus_timing.h: the conflict model), not part of the table.
 *
 * Cycle lists are behavior (spec 6.2a): the SA-1's interrupt entry under bsnes makes no vector bus cycle (bsnes sfc/coprocessor/sa1/sa1.cpp SA1::interrupt:
 * the vector comes from r.vector, no read), so the bsnes table's IRQ and NMI entries are the shared entry without its two vector reads; the fpga table keeps
 * them (each a cycle on hardware: logic-analyzer capture of an SA-1 IRQ, 8 cycles from the entry's first to the handler's first fetch; sa1.c sa1_bus_read).
 * sa1_insn_lookup answers by the behavior model (mesence: the mesence table). */
#ifndef SNES_SHAPES_SA1_INSN_SHAPES_H
#define SNES_SHAPES_SA1_INSN_SHAPES_H
#include "shape_ref.h"
#include "../shape65.h"

const S65Shape *sa1_insn_lookup(ShapeRef behavior, uint32_t key, unsigned extras);   /* NULL: no such entry */
unsigned sa1_insn_extras_mask(uint8_t op, unsigned mode);                            /* the runtime extras that matter (the shared lists') */
const QmShapeTable *sa1_insn_descriptor(ShapeRef ref);                               /* bsnes / fpga: "65816.sa1.bsnes" / ".fpga"; mesence: sa1_mesence_insn_descriptor */
uint64_t sa1_insn_hash(ShapeRef ref);
int sa1_insn_register(void);                                                         /* ("sa1", bsnes and fpga, QM_SHAPE_INSN): 0 on success */
/* The behavior-axis 65816 overrides of the registered model `model` (shape_models_builtin.c, mesence_model.inc), copied into buf: the cycle lists each SA-1
 * table is built with (its behavior's own sequences). Returns the count. */
unsigned sa1_insn_behavior_overrides(const char *model, S65Override *buf, unsigned cap);
#endif

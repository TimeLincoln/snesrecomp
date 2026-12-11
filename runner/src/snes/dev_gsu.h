/* dev_gsu.h: the Super FX (a device CPU with its own instruction set and clock): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_GSU_H
#define SNES_DEV_GSU_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { GSU_R_CATCHUP_EDGE = 1 };
/* values of GSU_R_CATCHUP_EDGE: where the processor stops when the S-CPU catches it up to a time t that falls inside an instruction */
enum { GSU_EDGE_INSN = 0,   /* an instruction runs whole: it starts when the processor's clock is before t and its effects are all made */
       GSU_EDGE_STEP = 1 }; /* at the step that reaches t: the processor yields to the S-CPU after every step (a bus access, a cache or buffer wait, a multiplier cycle); the effects after that step are made only at the next catch-up */

static const EmRowDef dev_gsu_rows[] = {
  { GSU_R_CATCHUP_EDGE, EM_RK_VALUE, "gsu_catchup_edge", "where a catch-up of the processor to a time inside one of its instructions stops: after the whole instruction or at the step that reaches the time (the effects after that step wait for the next catch-up)",
    "gsu_step_cut", "tests/core/em_cases/gsu_step_cut/golden.dig" },
};
static const EmModelDev dev_gsu_spec = { EM_DEV_SFX, dev_gsu_rows, sizeof dev_gsu_rows / sizeof dev_gsu_rows[0], "gsu", EM_DK_CPU, &cost_gsu_spec,
  { EM_SEC_DEFINED, "the instruction key of the leaf (opcode, ALT prefix bits, clock select, multiplier bit): the leaf names the kind of each step (gsu_cost.h SFX_K_*), core_gsu.c t_step" },
  { EM_SEC_DEFINED, "one log entry per step (a run of idle quanta is one entry), cut at the step that spends the catch-up budget where gsu_catchup_edge cuts at steps (the leaf's instruction in flight: superfx.c SuperFxFlight)" },
  { EM_SEC_PENDING, "designs/device-cpu-unify.md step 5: no decode-ahead step list and no unit per instruction yet; no compiled member of the key space" } };
#endif

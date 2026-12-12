/* dev_dsp1.h: the DSP-1 (a NEC uPD77C25 / uPD7725 core: a device CPU with its own instruction set and clock, no line to the S-CPU): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_DSP1_H
#define SNES_DEV_DSP1_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { DSP1_R_CATCHUP_EDGE = 1, DSP1_R_ACCESS_SYNC = 2 };
/* values of DSP1_R_CATCHUP_EDGE: where the processor stops when the S-CPU catches it up to a time t that falls inside an instruction */
enum { DSP1_EDGE_INSN = 0,   /* an instruction runs whole: it starts when the processor's clock is before t and its effects are all made (its step follows) */
       DSP1_EDGE_STEP = 1 }; /* at the step that reaches t: the effects after that step are made only at the next catch-up (no engine holds it; the value exists for the table's completeness) */

static const EmRowDef dev_dsp1_rows[] = {
  { DSP1_R_CATCHUP_EDGE, EM_RK_VALUE, "dsp1_catchup_edge", "where a catch-up of the processor to a time inside one of its instructions stops: after the whole instruction or at the step that reaches the time (the effects after that step wait for the next catch-up)",
    "dsp1_insn_cut", "tests/core/em_cases/dsp1_insn_cut/golden.dig" },
  { DSP1_R_ACCESS_SYNC, EM_RK_VALUE, "dsp1_access_sync", "whether an S-CPU access of the processor's data or status register first brings the processor to the access's own clock (the register is then read or written at that clock), else the processor is only brought up at other synchronizations",
    "dsp1_access_sync", "tests/core/em_cases/dsp1_access_sync/golden.dig" },
};
static const EmModelDev dev_dsp1_spec = { EM_DEV_DSP1, dev_dsp1_rows, sizeof dev_dsp1_rows / sizeof dev_dsp1_rows[0], "dsp1", EM_DK_CPU, &cost_dsp1_spec,
  { EM_SEC_DEFINED, "none: the processor has no interrupt line to the S-CPU (the board wires none), so it takes no part in the S-CPU poll and announces no entry (core_dsp1.c: an unlinked member of the scheduler, op_next_event never)" },
  { EM_SEC_DEFINED, "one edge row per instruction (and per run of idle instructions): every event kind at its start, no catch-up announcement inside it (dsp1_catchup_edge cuts after whole instructions: core_dsp1.c publish_unit); the leaf has no instruction in flight to resume" },
  { EM_SEC_DEFINED, "the step list of the next unit, named before it runs (the decode-ahead: dsp1.c dsp1_nc_sync, core_dsp1.c t_decode): one instruction step (dsp1_cost.h DSP1_K_INSN) or, where the next instruction jumps to itself with its condition holding (the wait for the host: it changes no state), one idle step of as many clocks as the catch-up covers (DSP1_K_IDLE). The unit of one instruction (core_dev_cpu.h CoreDevUnit: one cycle, its length in the log's clocks) is built from the recorded step (core_dsp1.c publish_unit); the recorded step is checked against the predicted list as it is charged (core_dsp1.c t_step, t_insn: core_fail on a different, extra or missing step); the unit is published with its edges through core_publish_unit from the wrapper's own scheduler (the processor its only member: a publishing context, no timeline of its own; the S-CPU's accesses drive it) by the shared publisher core_dev_publish_front; a run of idle instructions is one idle unit" } };
#endif

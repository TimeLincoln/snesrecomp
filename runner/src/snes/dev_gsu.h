/* dev_gsu.h: the Super FX (a device CPU with its own instruction set and clock): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_GSU_H
#define SNES_DEV_GSU_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { GSU_R_CATCHUP_EDGE = 1, GSU_R_LINE_SYNC = 2, GSU_R_LINE_AT_POLL = 3 };
/* values of GSU_R_CATCHUP_EDGE: where the processor stops when the S-CPU catches it up to a time t that falls inside an instruction */
enum { GSU_EDGE_INSN = 0,   /* an instruction runs whole: it starts when the processor's clock is before t and its effects are all made */
       GSU_EDGE_STEP = 1 }; /* at the step that reaches t: the processor yields to the S-CPU after every step (a bus access, a cache or buffer wait, a multiplier cycle); the effects after that step are made only at the next catch-up */

static const EmRowDef dev_gsu_rows[] = {
  { GSU_R_CATCHUP_EDGE, EM_RK_VALUE, "gsu_catchup_edge", "where a catch-up of the processor to a time inside one of its instructions stops: after the whole instruction or at the step that reaches the time (the effects after that step wait for the next catch-up)",
    "gsu_step_cut", "tests/core/em_cases/gsu_step_cut/golden.dig" },
  { GSU_R_LINE_SYNC, EM_RK_VALUE, "gsu_line_sync", "whether the processor is also synchronized with the S-CPU at every scanline start, so that its interrupt line is seen by the S-CPU's poll up to the start of the scanline holding the poll (else only up to the last bus synchronization before the poll)",
    "gsu_irq_poll", "tests/core/em_cases/gsu_irq_poll/golden.dig" },
  { GSU_R_LINE_AT_POLL, EM_RK_VALUE, "gsu_line_at_poll", "whether the interrupt line the S-CPU's poll of an instruction's last cycle sees (the processor brought up to that poll's last synchronization) also decides that instruction's own idle-cycle read variant and the I flag it samples (an SEI/CLI), not only the entry after it",
    "gsu_irq_poll", "tests/core/em_cases/gsu_irq_poll/golden.dig" },
};
static const EmModelDev dev_gsu_spec = { EM_DEV_SFX, dev_gsu_rows, sizeof dev_gsu_rows / sizeof dev_gsu_rows[0], "gsu", EM_DK_CPU, &cost_gsu_spec,
  { EM_SEC_DEFINED, "the instruction's step list, named before it runs (the decode-ahead: the leaf's own code run once on a snapshot of its state, superfx.c sfx_decode_steps; core_gsu.c t_decode): the kind of each step (gsu_cost.h SFX_K_*) and its clocks, from the opcode, ALT prefix bits, buffer and cache state, clock select and multiplier bit" },
  { EM_SEC_DEFINED, "one edge row per step start: the first takes every event kind, a later one the catch-up announcement where gsu_catchup_edge cuts at steps, else none (core_gsu.c t_decode); the leaf's instruction in flight (superfx.c SuperFxFlight) is the cut and its replay resume" },
  { EM_SEC_DEFINED, "the unit of one instruction (core_dev_cpu.h CoreDevUnit: one cycle per step, its length in the log's clocks) built from the recorded steps (core_gsu.c publish_win: the steps of the instruction, or of the part a catch-up cut, and the steps of a run of idle quanta between instructions as one idle unit); the recorded steps are checked against the predicted list as they are charged (core_gsu.c t_step, t_insn: core_fail on a different, extra or missing step), where the instruction was predicted; the units are published with their edges through core_publish_unit from the wrapper's own scheduler (the processor its only member: a publishing context, no timeline of its own; the S-CPU's catch-ups drive it) by the shared publisher core_dev_publish_front, which skips what the log already covers, spans a gap and cuts at the catch-up target (the rest of the unit is published at the next call); no merged block: a member of the key space is one instruction" } };
#endif

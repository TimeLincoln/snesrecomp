/* dev_cx4.h: the Cx4 (a device CPU with its own instruction set and clock): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_CX4_H
#define SNES_DEV_CX4_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { CX4_R_CATCHUP_EDGE = 1, CX4_R_LINE_SYNC = 2, CX4_R_LINE_AT_POLL = 3, CX4_R_BUSY_ROM_OPEN = 4 };
/* values of CX4_R_CATCHUP_EDGE: where the processor stops when the S-CPU catches it up to a time t that falls inside an instruction */
enum { CX4_EDGE_INSN = 0,   /* an instruction runs whole: it starts when the processor's clock is before t and its effects are all made */
       CX4_EDGE_STEP = 1 }; /* at the step that reaches t: the processor yields to the S-CPU after every step (the fetch step of an instruction, a page word, a DMA access, a suspend); the effects after that step are made only at the next catch-up */

static const EmRowDef dev_cx4_rows[] = {
  { CX4_R_CATCHUP_EDGE, EM_RK_VALUE, "cx4_catchup_edge", "where a catch-up of the processor to a time inside one of its instructions stops: after the whole instruction or at the step that reaches the time (the instruction's effects after its fetch step, the end of a page load or a suspend, a DMA byte's read and write wait for the next catch-up)",
    "cx4_step_cut", "tests/core/em_cases/cx4_step_cut/golden.dig" },
  { CX4_R_LINE_SYNC, EM_RK_VALUE, "cx4_line_sync", "whether the processor is also synchronized with the S-CPU at every scanline start, so that its interrupt line is seen by the S-CPU's poll up to the start of the scanline holding the poll (else only up to the last bus synchronization before the poll)",
    "cx4_irq_poll", "tests/core/em_cases/cx4_irq_poll/golden.dig" },
  { CX4_R_LINE_AT_POLL, EM_RK_VALUE, "cx4_line_at_poll", "whether the interrupt line the S-CPU's poll of an instruction's last cycle sees (the processor brought up to that poll's last synchronization) also decides that instruction's own idle-cycle read variant and the I flag it samples (an SEI/CLI), not only the entry after it",
    "cx4_irq_poll", "tests/core/em_cases/cx4_irq_poll/golden.dig" },
  { CX4_R_BUSY_ROM_OPEN, EM_RK_VALUE, "cx4_busy_rom_open", "what the S-CPU reads from the program ROM while the processor holds the bus (a program page load, a DMA, a bus access pending): the open bus, except the interrupt vector area of bank 0 which reads the processor's own IO registers; else the ROM",
    "cx4_busy_rom", "tests/core/em_cases/cx4_busy_rom/golden.dig" },
};
static const EmModelDev dev_cx4_spec = { EM_DEV_CX4, dev_cx4_rows, sizeof dev_cx4_rows / sizeof dev_cx4_rows[0], "cx4", EM_DK_CPU, &cost_cx4_spec,
  { EM_SEC_DEFINED, "the call's step list, named before it runs (the decode-ahead: the control flow of the processor's main loop, instruction, program-cache and DMA code on a copy of what they read, cx4.c cx4_predict; core_cx4.c t_decode): the kind of each step (cx4_cost.h CX4_K_*) and its clocks, from the opcode, the flags, the program counter, the program cache's tags and locks, the wait-state registers and the pending bus access" },
  { EM_SEC_DEFINED, "one edge row per step start: the first takes every event kind, a later one the catch-up announcement where cx4_catchup_edge cuts at steps, else none (core_cx4.c publish_win); the leaf's step in progress (cx4.c: the instruction whose body is next, the end of a page load or a suspend, the DMA's phase) is the cut and its resume" },
  { EM_SEC_DEFINED, "the unit of one instruction (core_dev_cpu.h CoreDevUnit: one cycle per step, its length in the log's clocks) built from the recorded steps (core_cx4.c publish_win: the steps of the instruction, or of the part a catch-up cut; a page load, a suspend and one DMA access are units of their own, a run of idle clocks is one idle unit); the recorded steps are checked against the predicted list as they are charged (core_cx4.c t_step, t_insn: core_fail on a different, extra or missing step); the units are published with their edges through core_publish_unit from the wrapper's own scheduler (the processor its only member: a publishing context, no timeline of its own; the S-CPU's catch-ups drive it) by the shared publisher core_dev_publish_front; no merged block: a member of the key space is one instruction" } };
#endif

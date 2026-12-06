/* Handback and resume counters (environment-gated measurement).
 *
 * Enabled only when SNESRECOMP_HANDBACK_STATS=FILE is set in the environment
 * at startup; then the bridge's hooks count unwinds, resume outcomes, the
 * interpreted cycles after each unwind and compiled run lengths, and FILE is
 * written at exit (format: docs/EXECUTION_COUNTERS.md). Unset, every hook is
 * one predictable branch on g_interp_hb_stats_on and nothing is counted.
 *
 * Not thread-safe: the counters are touched only by the S-CPU interpreter
 * loop and the compiled code that calls back into it. */
#ifndef SNESRECOMP_INTERP_HANDBACK_STATS_H
#define SNESRECOMP_INTERP_HANDBACK_STATS_H

#include <stdbool.h>
#include <stdint.h>

#include "../cpu_state.h"

/* Cause classes (the same numbering the measurement note uses):
 * 1 deadline at a DRAM refresh stop, 2 deadline at the hard stop,
 * 3 deadline at an H/V IRQ latch, 4 handback of the instruction in place,
 * 5 transfer out of the variant's CFG, 6 other unwind (RTI, yield primitive),
 * 7 nested interpreter run for a call without a compiled body. */
extern bool g_interp_hb_stats_on;

/* An LLE yield unwind to the owning interpreter. `resume_pc24` is where the
 * interpreter resumes; `deadline` is s_lle_next_unwind_is_deadline;
 * `master_deadline` is the slice's master-clock deadline (0 = none). */
void interp_hb_stats_unwind(const CpuState *cpu, uint32_t resume_pc24,
                            int deadline, uint64_t master_deadline);
/* A tail transfer from a compiled variant, taken as an unwind (owner depth > 0). */
void interp_hb_stats_tail(uint32_t site_pc24, uint32_t target_pc24);
/* A call without a compiled body run by a nested interpreter (class 7). */
void interp_hb_stats_balanced(uint32_t target_pc24);
/* One interpreted instruction, after its cycles were charged. `first_step`
 * is set for the first step of an interpreter run. */
void interp_hb_stats_step(uint32_t pc24, unsigned cycles, uint16_t sp, bool first_step);
/* The first interpreter step after an unwind met the resume block. `reason`:
 * 0 taken, 1 no record, 2 handback skipped in place, 3 record S mismatch,
 * 4 record pc mismatch, 5 no variant, 6 emulation mode, 7 entered as an owner root
 * (no record: the probe at an instruction a compiled variant holds). */
void interp_hb_stats_resume(int reason);
/* A compiled run entered by a bounce: `resumed` when it continues a record. */
void interp_hb_stats_run_begin(bool resumed, uint64_t cycles);
void interp_hb_stats_run_end(uint64_t cycles);
/* One instruction run in place inside a compiled frame (interp_bridge_step_in_place). */
void interp_hb_stats_inplace(void);
/* One compiled instruction (cpu_aot_insn_begin). */
void interp_hb_stats_insn(void);

#endif

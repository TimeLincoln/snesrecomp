/* dsp1_cost.h: the DSP-1 (NEC uPD77C25 / uPD7725 core) step cost table, per engine (timing only; the cost-table header of the device, dev_dsp1.h).
 *
 * The leaf (dsp1.c) in the new core charges nothing: at each point where the processor spends time it names the KIND of step (DSP1_K_*) and the length comes from the engine's table
 * below (Dsp1Time.len); the wrapper (core_dsp1.c) advances the processor's clock by it. The unit is a processor clock (one cycle of the uPD7725): the clock ratio against the master clock
 * is the table's header (dsp1_clock_ratio). A processor instruction is one step; the step of a run of instructions that jump to themselves while their condition holds (the wait for the
 * host: they change no state) is DSP1_K_IDLE with the number of clocks of the run. The old core keeps the leaf's own literals (the values below are the same numbers). */
#ifndef SNES_SHAPES_DSP1_COST_H
#define SNES_SHAPES_DSP1_COST_H
#include <stdint.h>

enum {
  DSP1_K_INSN = 0,     /* one instruction (every opcode class takes the same time) */
  DSP1_K_IDLE,         /* one instruction of a run that changes no state (a jump to itself whose condition holds) */
  DSP1_K_COUNT
};
typedef struct Dsp1CostRow { const char *name; uint8_t len; const char *cite; } Dsp1CostRow;

#define DSP1_BSNES_TIMING "bsnes v115 sfc/coprocessor/necdsp/ and processor/upd96050/"
/* bsnes v115 (the reference's numbers, the model the leaf's bsnes behavior follows) */
static const Dsp1CostRow dsp1_cost_rows_bsnes[DSP1_K_COUNT] __attribute__((unused)) = {
  [DSP1_K_INSN] = { "instruction", 1, DSP1_BSNES_TIMING "necdsp.cpp:20-24 main(): exec(); step(1); synchronizeCPU() (one clock per instruction, every opcode class: upd96050/instructions.cpp exec())" },
  [DSP1_K_IDLE] = { "idle instruction", 1, DSP1_BSNES_TIMING "necdsp.cpp:20-24 main(): the same step(1) for an instruction that jumps to itself (upd96050/instructions.cpp:161-221 execJP (:212-216 JNRQM, JRQM, LJMP, HJMP) with the target equal to the program counter and its condition holding) and changes nothing" },
};
/* the engine's table: the bsnes numbers (device work is bsnes-only for now: an engine that borrows the device runs on them); NULL: unknown */
static inline const Dsp1CostRow *dsp1_cost_rows(const char *engine) {
  if (!engine) return 0;
  return dsp1_cost_rows_bsnes;
}
/* The processor's clock against the master clock: a processor clock lasts master / dsp1 master clocks (the cost table's header: a ratio, not a step length). The reference simulator
 * runs the processor at its board's crystal. */
typedef struct Dsp1ClockRatio { uint32_t dsp1, master; const char *cite; } Dsp1ClockRatio;
static const Dsp1ClockRatio dsp1_clock_bsnes __attribute__((unused)) = { 7600000u, 21477272u,
  DSP1_BSNES_TIMING "necdsp.cpp:58-61 power(): create(NECDSP::Enter, Frequency) with Frequency = the board's oscillator (sfc/cartridge/load.cpp:483-485 loaduPD7725: 7.6 MHz without one; heuristics/super-famicom.cpp:128 and the database: 7600000); necdsp.cpp:26-28 step(): clock += clocks * cpu.frequency; "
  "cpu/timing.cpp:21-25 coprocessor->clock -= Clocks * coprocessor->frequency (the CPU's 21477272 against the processor's 7600000)" };
static inline const Dsp1ClockRatio *dsp1_clock_ratio(const char *engine) { return engine ? &dsp1_clock_bsnes : 0; }
#endif

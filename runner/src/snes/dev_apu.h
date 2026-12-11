/* dev_apu.h: the APU (the sound CPU and the DSP): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_APU_H
#define SNES_DEV_APU_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { APU_R_F1_DRAIN = 1, APU_R_POWER_SP = 2, APU_R_POWER_FLG = 3, APU_R_POWER_PSW = 4, APU_R_TIMER2_QUIRK = 5, APU_R_DSP_LEAD = 6, APU_R_ECHO_INT16 = 7, APU_R_WAIT_SCALED = 8, APU_R_DSP_RAM_SYNC = 9, APU_R_PORT_WRITE_AHEAD = 10 };

static const EmRowDef dev_apu_rows[] = {
  EM_ROW(APU_R_F1_DRAIN, EM_RK_VALUE, "apu_f1_drain", "whether the APU's port clear first applies the CPU port writes due by the control register write's cycle"),
  EM_ROW(APU_R_POWER_SP, EM_RK_VALUE, "apu_power_sp", "the SPC700 stack pointer after power-on"),
  EM_ROW(APU_R_POWER_FLG, EM_RK_VALUE, "apu_power_flg", "the DSP's flag register after power-on"),
  EM_ROW(APU_R_POWER_PSW, EM_RK_VALUE, "apu_power_psw", "the SPC700's status word after power-on"),
  EM_ROW(APU_R_TIMER2_QUIRK, EM_RK_VALUE, "apu_timer2_quirk", "which control-register writes reset timer 2's stages"),
  EM_ROW(APU_R_DSP_LEAD, EM_RK_VALUE, "apu_dsp_lead", "whether the DSP has run the clocks of an access's own cycle when the SPC reads or writes a DSP register"),
  EM_ROW(APU_R_ECHO_INT16, EM_RK_VALUE, "apu_echo_int16", "whether each echo volume product is cast to 16 bits before the sum"),
  { APU_R_WAIT_SCALED, EM_RK_VALUE, "apu_wait_scaled", "whether, with wait states selected, an SPC bus access (port, DSP register) lands at the cycle where the opcode's accumulated wait cost puts it, not at its nominal cycle number",
    "spc_test_write", "tests/core/em_cases/spc_test_write/golden.dig" },
  { APU_R_DSP_RAM_SYNC, EM_RK_VALUE, "apu_dsp_ram_sync", "whether the DSP has run the clocks of an SPC access's own cycle before the access reads or writes RAM inside the echo buffer (the DSP's echo accesses and the SPC's land in cycle order)",
    "spc_echo_ram", "tests/core/em_cases/spc_echo_ram/golden.dig" },
  { APU_R_PORT_WRITE_AHEAD, EM_RK_VALUE, "apu_port_write_ahead", "whether the SPC runs on through its own port writes past the S-CPU's clock and waits only at a port read, so that of an opcode writing two ports the one before the S-CPU's clock is seen and the other is not",
    "spc_port_ahead", "tests/core/em_cases/spc_port_ahead/golden.dig" },
};
static const EmModelDev dev_apu_spec = { EM_DEV_APU, dev_apu_rows, sizeof dev_apu_rows / sizeof dev_apu_rows[0], "apu", EM_DK_CPU, &cost_apu_spec,
  { EM_SEC_DEFINED, "the instruction key is the opcode (extras: the branch taken); a stopped core is one step; the cost table is shapes/spc_cost.h (steps, taken steps, access steps) and the apu.events wait-state rows (core_apu.c wrap_start)" },
  { EM_SEC_DEFINED, "one edge row per step from the step table (spc_shapes.h): row 0 every event kind, later rows the catch-up announcement; the catch-up granularity is an instruction boundary: the SPC runs an opcode whole at its first clock, its remaining cycles pass in the catch-up that reaches them" },
  { EM_SEC_PENDING, "designs/device-cpu-unify.md: no block assembly for this device yet" } };
#endif

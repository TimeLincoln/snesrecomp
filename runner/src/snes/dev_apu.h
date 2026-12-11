/* dev_apu.h: the APU (the sound CPU and the DSP): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_APU_H
#define SNES_DEV_APU_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { APU_R_F1_DRAIN = 1, APU_R_POWER_SP = 2, APU_R_POWER_FLG = 3, APU_R_POWER_PSW = 4, APU_R_TIMER2_QUIRK = 5, APU_R_DSP_LEAD = 6, APU_R_ECHO_INT16 = 7, APU_R_WAIT_SCALED = 8 };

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
};
static const EmModelDev dev_apu_spec = { EM_DEV_APU, dev_apu_rows, sizeof dev_apu_rows / sizeof dev_apu_rows[0], "apu", EM_DK_CPU, &cost_apu_spec,
  { EM_SEC_PENDING, "designs/device-cpu-unify.md step 3: the wrapper logs one entry per catch-up span; instruction entries come with the shared component" },
  { EM_SEC_PENDING, "designs/device-cpu-unify.md step 3: the step table has a row at every instruction step (inner rows empty); not read by the wrapper yet" },
  { EM_SEC_PENDING, "designs/device-cpu-unify.md step 3: no block assembly for this device yet" } };
#endif

/* dev_sa1.h: the SA-1 (a second 65816 on its own clock): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_SA1_H
#define SNES_DEV_SA1_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { SA1_R_IRAM_PROTECT = 1, SA1_R_HCR_AT_READ = 2, SA1_R_IRQ_POLL_AT_LAST_CYCLE = 3, SA1_R_VECTOR_OVERRIDE_BANK0_ONLY = 4 };

static const EmRowDef dev_sa1_rows[] = {
  EM_ROW(SA1_R_IRAM_PROTECT, EM_RK_VALUE, "sa1_iram_protect", "whether the I-RAM write-protect registers gate writes"),
  EM_ROW(SA1_R_HCR_AT_READ, EM_RK_VALUE, "sa1_hcr_at_read", "whether the SA-1 timer's counters are latched at the read's cycle inside the instruction or at the instruction's start"),
  { SA1_R_IRQ_POLL_AT_LAST_CYCLE, EM_RK_VALUE, "sa1_irq_poll_at_last_cycle", "whether the SA-1 polls its interrupt conditions at the start of the instruction's last cycle (an S-CPU write landing later waits an instruction) or after the instruction",
    "sa1_irq_poll", "tests/core/em_cases/sa1_irq_poll/golden.dig" },
  { SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, EM_RK_VALUE, "sa1_vector_override_bank0_only", "whether the SA-1's S-CPU NMI / IRQ vector registers replace the vector bytes only in bank $00 or also in the mirror bank $80",
    "sa1_vector_override", "tests/core/em_cases/sa1_vector_override/golden.dig" },
};
static const EmModelDev dev_sa1_spec = { EM_DEV_SA1, dev_sa1_rows, sizeof dev_sa1_rows / sizeof dev_sa1_rows[0], "sa1", EM_DK_CPU, &cost_sa1_spec,
  { EM_SEC_DEFINED, "the S-CPU class set (instruction keys, interrupt entry as the NMI class key): core_sa1.c predict and set_pred" },
  { EM_SEC_DEFINED, "one edge row per cycle start: row 0 every event kind, later rows an empty mask (core_sa1.c publish)" },
  { EM_SEC_PENDING, "designs/device-cpu-unify.md step 5: no compiled member of the SA-1 key space yet" } };
#endif

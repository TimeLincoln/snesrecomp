/* dev_sa1.h: the SA-1 (a second 65816 on its own clock): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_SA1_H
#define SNES_DEV_SA1_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { SA1_R_IRAM_PROTECT = 1, SA1_R_HCR_AT_READ = 2, SA1_R_IRQ_POLL_AT_LAST_CYCLE = 3, SA1_R_VECTOR_OVERRIDE_BANK0_ONLY = 4, SA1_R_CATCHUP_EDGE = 5, SA1_R_BWRAM_PROTECT = 6, SA1_R_RESET_REGS = 7, SA1_R_BWRAM_BANKS = 8, SA1_R_LINE_AT_POLL = 9 };
/* values of SA1_R_CATCHUP_EDGE: where the SA-1 stops when the S-CPU catches it up to a time t that falls inside an instruction */
enum { SA1_EDGE_INSN = 0,          /* at an instruction edge: an instruction runs only when it ends by t (the cycles of one that does not wait for the next catch-up) */
       SA1_EDGE_CYCLE_BEFORE = 1 };/* at the last cycle edge at or before t: the cycles that end by t are carried out (their accesses made, the instruction published as a prefix), the cycle in which t falls and the rest resume at the next catch-up */

static const EmRowDef dev_sa1_rows[] = {
  EM_ROW(SA1_R_IRAM_PROTECT, EM_RK_VALUE, "sa1_iram_protect", "whether the I-RAM write-protect registers gate writes"),
  EM_ROW(SA1_R_HCR_AT_READ, EM_RK_VALUE, "sa1_hcr_at_read", "whether the SA-1 timer's counters are latched at the read's cycle inside the instruction or at the instruction's start"),
  { SA1_R_IRQ_POLL_AT_LAST_CYCLE, EM_RK_VALUE, "sa1_irq_poll_at_last_cycle", "whether the SA-1 polls its interrupt conditions at the start of the instruction's last cycle (an S-CPU write landing later waits an instruction) or after the instruction",
    "sa1_irq_poll", "tests/core/em_cases/sa1_irq_poll/golden.dig" },
  { SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, EM_RK_VALUE, "sa1_vector_override_bank0_only", "whether the SA-1's S-CPU NMI / IRQ vector registers replace the vector bytes only in bank $00 or also in the mirror bank $80",
    "sa1_vector_override", "tests/core/em_cases/sa1_vector_override/golden.dig" },
  { SA1_R_CATCHUP_EDGE, EM_RK_VALUE, "sa1_catchup_edge", "where a catch-up of the SA-1 to a time inside one of its instructions stops: at an instruction edge (the instruction waits for the next catch-up) or at the last cycle edge at or before the time (the prefix is carried out, the rest resumes later)",
    "sa1_cut_write", "tests/core/em_cases/sa1_cut_write/golden.dig" },
  { SA1_R_BWRAM_PROTECT, EM_RK_VALUE, "sa1_bwram_protect", "whether the BW-RAM write-protect registers (BWPA, SWEN, CWEN) gate writes (an S-CPU, SA-1 or character-conversion DMA write to a protected area is dropped)",
    "sa1_bwram_protect", "tests/core/em_cases/sa1_bwram_protect/golden.dig" },
  { SA1_R_RESET_REGS, EM_RK_VALUE, "sa1_reset_regs", "what a release of the SA-1's reset (CCNT bit 5 clear) does to the SA-1 CPU's registers: set only the program counter (PC = CRV, bank 0), every other register keeping its value (power-on S = $01FF), or reset them all (S = $0100, A, X, Y, D, DB = 0, P = $34)",
    "sa1_reset_regs", "tests/core/em_cases/sa1_reset_regs/golden.dig" },
  { SA1_R_BWRAM_BANKS, EM_RK_VALUE, "sa1_bwram_banks", "which banks the SA-1's own address decoding maps the BW-RAM linear window in: $40-$5F (32 banks) or $40-$4F; an access to a bank outside reads the bus value and writes nothing",
    "sa1_bwram_banks", "tests/core/em_cases/sa1_bwram_banks/golden.dig" },
  { SA1_R_LINE_AT_POLL, EM_RK_VALUE, "sa1_line_at_poll", "whether the interrupt line the S-CPU's poll of an instruction's last cycle sees (the SA-1 caught up to that poll, from the S-CPU's cycles up to it, and to the start of the scanline holding it) also decides that instruction's own idle-cycle read variant and the I flag it samples (an SEI/CLI), not only the entry after it",
    "sa1_line_poll", "tests/core/em_cases/sa1_line_poll/golden.dig" },
};
static const EmModelDev dev_sa1_spec = { EM_DEV_SA1, dev_sa1_rows, sizeof dev_sa1_rows / sizeof dev_sa1_rows[0], "sa1", EM_DK_CPU, &cost_sa1_spec,
  { EM_SEC_DEFINED, "the S-CPU class set (instruction keys, interrupt entry as the NMI class key): core_sa1.c predict and set_pred" },
  { EM_SEC_DEFINED, "one edge row per cycle start: row 0 every event kind, later rows the catch-up announcement where sa1_catchup_edge cuts at cycle edges, else an empty mask (core_sa1.c publish)" },
  { EM_SEC_PENDING, "designs/device-cpu-unify.md step 5: no compiled member of the SA-1 key space yet" } };
#endif

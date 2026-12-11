/* dev_fx3.h: the FX3 (an enhanced Super FX, a device CPU): behavior rows, cost-table header, device-CPU sections (neutral). */
#ifndef SNES_DEV_FX3_H
#define SNES_DEV_FX3_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { FX3_R_1 = 1, FX3_R_2 = 2, FX3_R_3 = 3, FX3_R_4 = 4, FX3_R_5 = 5, FX3_R_6 = 6, FX3_R_7 = 7, FX3_R_8 = 8, FX3_R_9 = 9, FX3_R_10 = 10, FX3_R_11 = 11, FX3_R_12 = 12, FX3_R_13 = 13, FX3_R_14 = 14, FX3_R_19 = 19 };   /* the row id is the position of the behavior entry in the FX3 model's list (fx3_overrides) */
static const EmRowDef dev_fx3_rows[] = {
  EM_ROW(FX3_R_1, EM_RK_VALUE, "fx3.stop_r15_zero", "whether STOP sets R15 to 0 so that the S-CPU can poll it, and skips its own R15 increment"),
  EM_ROW(FX3_R_2, EM_RK_VALUE, "fx3.r15_read_while_running", "whether R15 can be read while the processor runs, and what the other registers read as"),
  EM_ROW(FX3_R_3, EM_RK_VALUE, "fx3.version_register", "the value the version register reads"),
  EM_ROW(FX3_R_4, EM_RK_VALUE, "fx3.merge_firmware_commands", "whether MERGE runs the firmware command numbered by R0 instead of merging R7 and R8 (no clock charged, flags not set, an unknown number does nothing)"),
  EM_ROW(FX3_R_5, EM_RK_VALUE, "fx3.merge_c2p", "what the chunky-to-planar firmware commands (0, 1, 2) do"),
  EM_ROW(FX3_R_6, EM_RK_VALUE, "fx3.merge_clear_a", "what firmware command 3 (clear third A of the character area) does"),
  EM_ROW(FX3_R_7, EM_RK_VALUE, "fx3.merge_clear_b", "what firmware command 4 (clear third B of the character area) does"),
  EM_ROW(FX3_R_8, EM_RK_VALUE, "fx3.merge_clear_c", "what firmware command 5 (clear third C of the character area) does"),
  EM_ROW(FX3_R_9, EM_RK_VALUE, "fx3.rom_range", "the banks in which the processor sees ROM, and the first program bank that fetches from RAM"),
  EM_ROW(FX3_R_10, EM_RK_VALUE, "fx3.cpu_ron_ran_conflict", "whether the S-CPU reads of ROM and RAM are blocked or replaced while the processor owns them"),
  EM_ROW(FX3_R_11, EM_RK_VALUE, "fx3.waits_ron_ran", "whether the processor stalls while the ROM or RAM access flag of the screen mode register is clear, until the S-CPU sets it"),
  EM_ROW(FX3_R_12, EM_RK_VALUE, "fx3.memory_map", "how the S-CPU and the processor see ROM and RAM in the banks"),
  EM_ROW(FX3_R_13, EM_RK_VALUE, "fx3.registers_base", "where the registers and the code cache are mapped"),
  EM_ROW(FX3_R_14, EM_RK_VALUE, "fx3.cart_type", "the cartridge header type values that name this chip"),
  EM_ROW(FX3_R_19, EM_RK_VALUE, "fx3.regs_read_while_running_super_fx", "whether a Super FX that is not an FX3 restricts register reads while it runs"),
};
static const EmModelDev dev_fx3_spec = { EM_DEV_FX3, dev_fx3_rows, sizeof dev_fx3_rows / sizeof dev_fx3_rows[0], "fx3", EM_DK_CPU, &cost_fx3_spec,
  { EM_SEC_PENDING, "designs/device-cpu-unify.md step 4: no wrapper in the new core; the instruction key is the Super FX key (opcode, prefix flags, clock and screen-mode bits)" },
  { EM_SEC_DEFINED, "fx3_shape_edges (fx3_shapes.h): row 0 the instruction start (every event kind), an empty-mask row after each stored step" },
  { EM_SEC_PENDING, "designs/device-cpu-unify.md step 4: no block assembly for this device yet" } };
#endif

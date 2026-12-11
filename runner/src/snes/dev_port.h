/* dev_port.h: the controller ports (the devices in them: a standard pad, an empty port): behavior rows and cost-table header (neutral). Same style as dev_scpu.h / dev_apu.h: the header says WHICH rows the
 * port device has, every engine (em_*.h) gives each row a value and a citation; the one implementation of the port protocol is joypad.c (PortSet), which reads these rows. The timing of the
 * auto-joypad read (its edges, its busy flag) is the S-CPU's joy row; the cost header below names it. */
#ifndef SNES_DEV_PORT_H
#define SNES_DEV_PORT_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { PORT_R_PAD_DPAD_EXCLUSIVE = 1, PORT_R_EMPTY_DATA = 2, PORT_R_POST_DATA = 3, PORT_R_LIVE_B = 4, PORT_R_DATA2 = 5 };

static const EmRowDef dev_port_rows[] = {
  { PORT_R_PAD_DPAD_EXCLUSIVE, EM_RK_VALUE, "pad_dpad_exclusive", "whether a standard pad reads two opposite D-pad directions pressed together as both released",
    "pad_dpad", "tests/core/em_cases/pad_dpad/golden.dig" },
  { PORT_R_EMPTY_DATA, EM_RK_VALUE, "empty_data", "the level of the data lines of a port with no device in it, on every read, latch and clock (the manual port reads and the automatic read alike)",
    "port_none", "tests/core/em_cases/port_none/golden.dig" },
  { PORT_R_POST_DATA, EM_RK_VALUE, "post_data", "the level of a standard pad's data line for the reads after its 16 bits have been clocked out",
    "port_post16", "tests/core/em_cases/port_post16/golden.dig" },
  { PORT_R_LIVE_B, EM_RK_VALUE, "live_b", "whether a standard pad read while the latch line is high returns the B button as it is now (1) or the B button latched at the last latch (0), and does not advance",
    "port_live_b", "tests/core/em_cases/port_live_b/golden.dig" },
  { PORT_R_DATA2, EM_RK_VALUE, "data2", "the level of the second data line of a port holding a standard pad (the port-2 read's bit 1, and the registers $421C / $421E after the automatic read)",
    "port_data2", "tests/core/em_cases/port_data2/golden.dig" },
};
static const EmModelDev dev_port_spec = { EM_DEV_PORT, dev_port_rows, sizeof dev_port_rows / sizeof dev_port_rows[0], "port", EM_DK_PERIPHERAL, &cost_port_spec,
  { EM_SEC_NA, "a passive device: no instruction stream" }, { EM_SEC_NA, "a passive device: no edge rows of its own" }, { EM_SEC_NA, "a passive device: no blocks" } };
#endif

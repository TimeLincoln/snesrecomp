/* dev_ppu.h: the PPU: behavior rows and the cost-table header (neutral). */
#ifndef SNES_DEV_PPU_H
#define SNES_DEV_PPU_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { PPU_R_INIDISP_OAM_RESET = 1, PPU_R_INTERLACE_LINE = 2, PPU_R_ACCESS_RULE = 3, PPU_R_POWER_INIDISP = 4, PPU_R_HDMA_VRAM_BLOCK = 5, PPU_R_FIELD_POWER = 6, PPU_R_POWER_OAM_Y = 7,
       PPU_R_CGRAM_15BIT = 8, PPU_R_VRAM_READ_GATE = 9 };
/* the counter row: the field geometry the PPU counter follows (no padding bytes: hashed as bytes) */
enum { PPU_R_COUNTER = 10, PPU_R_FIELD_AT_SYNC = 11, PPU_R_OBJ_OVER_VBLANK = 12, PPU_R_OBJ_OVER_LAYER = 13 };
/* the first V-blank line (normal, with overscan) and the lines in a field, the extra line of the interlaced field whose field flag is 0, the field flag value whose line short_line_v is short,
 * and when the overscan bit that decides the V-blank line is taken: vdisp_live 1 as last written, latch_line0 1 as it is when line 0 ends, both 0 when the V-blank line starts. */
typedef struct EmCounterRec { uint16_t vdisp_normal, vdisp_overscan, field_lines; uint8_t vdisp_live, interlace_extra_line, short_line_field, vdisp_latch_line0; } EmCounterRec;
static const EmRowDef dev_ppu_rows[] = {
  EM_ROW(PPU_R_INIDISP_OAM_RESET, EM_RK_VALUE, "inidisp_oam_reset", "whether a display-control write with force blank set resets the OAM address"),
  EM_ROW(PPU_R_INTERLACE_LINE, EM_RK_VALUE, "interlace_line", "the line at which the interlace bit a field's length follows is sampled"),
  EM_ROW(PPU_R_ACCESS_RULE, EM_RK_VALUE, "ppu_access_rule", "the OAM and CGRAM address rule while the PPU displays"),
  EM_ROW(PPU_R_POWER_INIDISP, EM_RK_VALUE, "ppu_power_inidisp", "the display-control register at power-on and reset"),
  EM_ROW(PPU_R_HDMA_VRAM_BLOCK, EM_RK_VALUE, "ppu_hdma_vram_block", "whether an HDMA write to the VRAM port is dropped while the display is on, as a CPU write is"),
  EM_ROW(PPU_R_FIELD_POWER, EM_RK_VALUE, "ppu_field_power", "the field flag of the power-on frame"),
  EM_ROW(PPU_R_POWER_OAM_Y, EM_RK_VALUE, "ppu_power_oam_y", "the Y byte a never-written OAM object reads back"),
  EM_ROW(PPU_R_CGRAM_15BIT, EM_RK_VALUE, "ppu_cgram_15bit", "whether CGRAM words are 15 bits (the high byte's top bit is not stored)"),
  EM_ROW(PPU_R_VRAM_READ_GATE, EM_RK_VALUE, "ppu_vram_read_gate", "whether the VRAM read prefetch and buffer reload load zero while the display is on"),
  { PPU_R_OBJ_OVER_VBLANK, EM_RK_VALUE, "ppu_obj_over_vblank", "whether the sprite range-over / time-over flags (read at $213E) the field's lines have set become readable only when the V-blank line starts (1) or as each line sets them (0)", "ppu_obj_over", "tests/core/em_cases/ppu_obj_over/golden.dig" },
  { PPU_R_OBJ_OVER_LAYER, EM_RK_VALUE, "ppu_obj_over_layer", "whether the sprite range-over / time-over flags are set only by a line rendered with the object layer enabled on the main or sub screen ($212C / $212D bit 4) (1) or by every displayed line that has the sprites (0)", "ppu_obj_layer", "tests/core/em_cases/ppu_obj_layer/golden.dig" },
  { PPU_R_FIELD_AT_SYNC, EM_RK_VALUE, "ppu_field_at_sync", "whether a field-flag read after the start of a field's last line already sees the next field's flag (the PPU finishes the line it is synchronized through)", "ppu_field_sync", "tests/core/em_cases/ppu_field_sync/golden.dig" },
    EM_ROW(PPU_R_COUNTER, EM_RK_ROWS, "ppu_counter", "the PPU counter's field geometry: the first V-blank line (with and without overscan) and when the overscan choice is taken, the lines in a field, the extra line of an interlaced field and which field has the short line"),
};
static const EmModelDev dev_ppu_spec = { EM_DEV_PPU, dev_ppu_rows, sizeof dev_ppu_rows / sizeof dev_ppu_rows[0], "ppu", EM_DK_PERIPHERAL, &cost_ppu_spec,
  { EM_SEC_NA, "not a device CPU" },
  { EM_SEC_NA, "not a device CPU" },
  { EM_SEC_NA, "not a device CPU" } };
#endif

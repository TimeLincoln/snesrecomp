#include "superfx_dev_timing.h"
#include "device_shapes.h"

/* Entry layout: the value is `length` (master clocks, or a flag/count for the rows marked DEV_U_COUNT). Rows are per-reference
 * arrays because the two references differ in most of them; entries equal in both are listed with equal values. */
static const DevEntry s_bsnes[SFX_E_COUNT] = {
  [SFX_E_START_DELAY_C0] = { SFX_E_START_DELAY_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "start_delay_c0", "bsnes: io.cpp:70 (R15 high byte write sets sfr.g at once), superfx.cpp:26-28 (G clear: step(6) per main(); G set: the next instruction); 0 clocks after the write, on the GSU idle quantum. core: superfx.c:superfx_cpu_write_io (fpga: clock_credit -= clsr ? 2 : 3); pinned by superfx_dev_timing_test" },
  [SFX_E_START_DELAY_C1] = { SFX_E_START_DELAY_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "start_delay_c1", "bsnes: io.cpp:70 (R15 high byte write sets sfr.g at once), superfx.cpp:26-28 (G clear: step(6) per main(); G set: the next instruction); 0 clocks after the write, on the GSU idle quantum. core: superfx.c:superfx_cpu_write_io (fpga: clock_credit -= clsr ? 2 : 3); pinned by superfx_dev_timing_test" },
  [SFX_E_ACCESS_C0] = { SFX_E_ACCESS_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0, 0, "access_c0", "bsnes: memory.cpp:62-64 (ROM), :67-69 (RAM) readOpcode: sync the buffer, step(regs.clsr ? 5 : 6), read. core: superfx_core.inc:read_opcode; checked by superfx_bsnes_source_test and superfx_dev_timing_test" },
  [SFX_E_ACCESS_C1] = { SFX_E_ACCESS_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, "access_c1", "bsnes: memory.cpp:62-64 (ROM), :67-69 (RAM) readOpcode: sync the buffer, step(regs.clsr ? 5 : 6), read. core: superfx_core.inc:read_opcode; checked by superfx_bsnes_source_test and superfx_dev_timing_test" },
  [SFX_E_CACHE_HIT_C0] = { SFX_E_CACHE_HIT_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, "cache_hit_c0", "bsnes: memory.cpp:55 step(regs.clsr ? 1 : 2). core: superfx_core.inc:read_opcode" },
  [SFX_E_CACHE_HIT_C1] = { SFX_E_CACHE_HIT_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, "cache_hit_c1", "bsnes: memory.cpp:55 step(regs.clsr ? 1 : 2). core: superfx_core.inc:read_opcode" },
  [SFX_E_CACHE_FILL_C0] = { SFX_E_CACHE_FILL_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 96, 0, 0, 0, 0, 0, 0, "cache_fill_c0", "bsnes: memory.cpp:46-53 16 x (step(regs.clsr ? 5 : 6) + read), no hit step after the last byte (fpga: 100 / 82, tests/superfx/fpga_microtests.txt). core: superfx_core.inc:read_opcode" },
  [SFX_E_CACHE_FILL_C1] = { SFX_E_CACHE_FILL_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 80, 0, 0, 0, 0, 0, 0, "cache_fill_c1", "bsnes: memory.cpp:46-53 16 x (step(regs.clsr ? 5 : 6) + read), no hit step after the last byte (fpga: 100 / 82, tests/superfx/fpga_microtests.txt). core: superfx_core.inc:read_opcode" },
  [SFX_E_CACHE_FILL_OVERHEAD_C0] = { SFX_E_CACHE_FILL_OVERHEAD_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "cache_fill_overhead_c0", "bsnes: memory.cpp:49-57 nothing is charged after the last byte (the fpga adds 4 / 2). core: superfx_core.inc:read_opcode" },
  [SFX_E_CACHE_FILL_OVERHEAD_C1] = { SFX_E_CACHE_FILL_OVERHEAD_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "cache_fill_overhead_c1", "bsnes: memory.cpp:49-57 nothing is charged after the last byte (the fpga adds 4 / 2). core: superfx_core.inc:read_opcode" },
  [SFX_E_ROMBUF_LATENCY_C0] = { SFX_E_ROMBUF_LATENCY_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0, 0, "rombuf_latency_c0", "bsnes: timing.cpp:30-33 updateROMBuffer: romcl = regs.clsr ? 5 : 6, called after the instruction that modified R14 (superfx.cpp:30-33) and at an S-CPU write of R14 (io.cpp:68). core: superfx_core.inc:update_rom_buffer" },
  [SFX_E_ROMBUF_LATENCY_C1] = { SFX_E_ROMBUF_LATENCY_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, "rombuf_latency_c1", "bsnes: timing.cpp:30-33 updateROMBuffer: romcl = regs.clsr ? 5 : 6, called after the instruction that modified R14 (superfx.cpp:30-33) and at an S-CPU write of R14 (io.cpp:68). core: superfx_core.inc:update_rom_buffer" },
  [SFX_E_ROMBUF_CPU_R14] = { SFX_E_ROMBUF_CPU_R14, DEV_A_GSU_CLOCK, DEV_U_COUNT, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, "rombuf_cpu_r14", "bsnes: io.cpp:68 `if(n == 14) updateROMBuffer()` (the write also leaves R14.modified set, so the next instruction restarts the buffer: not representable here, see facts/superfx-bsnes-conformance.md). core: superfx.c:superfx_cpu_write_io" },
  [SFX_E_ROM_FETCH_OVERLAP] = { SFX_E_ROM_FETCH_OVERLAP, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "rom_fetch_overlap", "bsnes: memory.cpp:62-63 syncROMBuffer(), then the ordinary step(regs.clsr ? 5 : 6): no special overlap clocks (0). core: superfx_core.inc:read_opcode (fpga: 4)" },
  [SFX_E_RAM_LOAD_WORD_C0] = { SFX_E_RAM_LOAD_WORD_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ram_load_word_c0", "bsnes: timing.cpp:39-42 readRAMBuffer: syncRAMBuffer, read, no step of its own (the wait for the RAM unit is the instruction table's SYNC). core: superfx_core.inc:ram_load_stall" },
  [SFX_E_RAM_LOAD_WORD_C1] = { SFX_E_RAM_LOAD_WORD_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ram_load_word_c1", "bsnes: timing.cpp:39-42 readRAMBuffer: syncRAMBuffer, read, no step of its own (the wait for the RAM unit is the instruction table's SYNC). core: superfx_core.inc:ram_load_stall" },
  [SFX_E_RAM_LOAD_BYTE_C0] = { SFX_E_RAM_LOAD_BYTE_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ram_load_byte_c0", "bsnes: timing.cpp:39-42 readRAMBuffer: syncRAMBuffer, read, no step of its own (the wait for the RAM unit is the instruction table's SYNC). core: superfx_core.inc:ram_load_stall" },
  [SFX_E_RAM_LOAD_BYTE_C1] = { SFX_E_RAM_LOAD_BYTE_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ram_load_byte_c1", "bsnes: timing.cpp:39-42 readRAMBuffer: syncRAMBuffer, read, no step of its own (the wait for the RAM unit is the instruction table's SYNC). core: superfx_core.inc:ram_load_stall" },
  [SFX_E_RAM_STORE_STALL_C0] = { SFX_E_RAM_STORE_STALL_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ram_store_stall_c0", "bsnes: timing.cpp:44-49 writeRAMBuffer: syncRAMBuffer, arm ramcl, no step at issue. core: superfx_core.inc:write_ram_buffer" },
  [SFX_E_RAM_STORE_STALL_C1] = { SFX_E_RAM_STORE_STALL_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ram_store_stall_c1", "bsnes: timing.cpp:44-49 writeRAMBuffer: syncRAMBuffer, arm ramcl, no step at issue. core: superfx_core.inc:write_ram_buffer" },
  [SFX_E_RAM_STORE_BUSY_C0] = { SFX_E_RAM_STORE_BUSY_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0, 0, "ram_store_busy_c0", "bsnes: timing.cpp:46 ramcl = regs.clsr ? 5 : 6 (the byte lands when it runs out: :10-14). core: superfx_core.inc:write_ram_buffer" },
  [SFX_E_RAM_STORE_BUSY_C1] = { SFX_E_RAM_STORE_BUSY_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, "ram_store_busy_c1", "bsnes: timing.cpp:46 ramcl = regs.clsr ? 5 : 6 (the byte lands when it runs out: :10-14). core: superfx_core.inc:write_ram_buffer" },
  [SFX_E_PLOT_PLANE_C0] = { SFX_E_PLOT_PLANE_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0, 0, "plot_plane_c0", "bsnes: core.cpp:94,98 flushPixelCache: step(regs.clsr ? 5 : 6) before the read of a partial byte and before every write; RPIX core.cpp:66 per plane. core: superfx_core.inc:flush_pixel" },
  [SFX_E_PLOT_PLANE_C1] = { SFX_E_PLOT_PLANE_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, "plot_plane_c1", "bsnes: core.cpp:94,98 flushPixelCache: step(regs.clsr ? 5 : 6) before the read of a partial byte and before every write; RPIX core.cpp:66 per plane. core: superfx_core.inc:flush_pixel" },
  [SFX_E_PLOT_BACKGROUND] = { SFX_E_PLOT_BACKGROUND, DEV_A_GSU_CLOCK, DEV_U_COUNT, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "plot_background", "bsnes: core.cpp:93-99 the flush steps synchronously inside PLOT (no background RAM unit). core: superfx_core.inc:flush_pixel" },
  [SFX_E_RPIX_EXTRA_C0] = { SFX_E_RPIX_EXTRA_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "rpix_extra_c0", "bsnes: core.cpp:64-70 per plane step then read, nothing after the last plane. core: superfx_core.inc:rpix" },
  [SFX_E_RPIX_EXTRA_C1] = { SFX_E_RPIX_EXTRA_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "rpix_extra_c1", "bsnes: core.cpp:64-70 per plane step then read, nothing after the last plane. core: superfx_core.inc:rpix" },
  [SFX_E_STOP_IRQ] = { SFX_E_STOP_IRQ, DEV_A_GSU_CLOCK, DEV_U_COUNT, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "stop_irq", "bsnes: instructions.cpp:2-9 STOP: stop() (cpu.irq(1)) unless CFGR.irq, then sfr.g = 0, inside the instruction after its fetch step; $3031 read clears it (io.cpp:19-21). core: superfx_core.inc:instruction" },
};
static const DevEntry s_fpga[SFX_E_COUNT] = {
  [SFX_E_START_DELAY_C0] = { SFX_E_START_DELAY_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 3, 0, 0, 0, 0, 0, 0, "start_delay_c0", "core: superfx.c:superfx_cpu_write_io:819 (fpga: clock_credit -= clsr ? 2 : 3; measured by superfx_dev_timing_test)" },
  [SFX_E_START_DELAY_C1] = { SFX_E_START_DELAY_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 2, 0, 0, 0, 0, 0, 0, "start_delay_c1", "as above" },
  [SFX_E_ACCESS_C0] = { SFX_E_ACCESS_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0, 0, "access_c0", "measured: superfx_dev_timing_test (uncached fetch consumed clocks); superfx_core.inc:read_opcode:98" },
  [SFX_E_ACCESS_C1] = { SFX_E_ACCESS_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, "access_c1", "as above" },
  [SFX_E_CACHE_HIT_C0] = { SFX_E_CACHE_HIT_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, "cache_hit_c0", "measured: superfx_dev_timing_test; superfx_core.inc:read_opcode:88" },
  [SFX_E_CACHE_HIT_C1] = { SFX_E_CACHE_HIT_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, "cache_hit_c1", "as above" },
  [SFX_E_CACHE_FILL_C0] = { SFX_E_CACHE_FILL_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 100, 0, 0, 0, 0, 0, 0, "cache_fill_c0", "measured: superfx_dev_timing_test (docs/TIMING_REFERENCE.md: 100 / 82 on the FPGA, tests/superfx/fpga_microtests.txt); superfx_core.inc:read_opcode:79" },
  [SFX_E_CACHE_FILL_C1] = { SFX_E_CACHE_FILL_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 82, 0, 0, 0, 0, 0, 0, "cache_fill_c1", "as above" },
  [SFX_E_CACHE_FILL_OVERHEAD_C0] = { SFX_E_CACHE_FILL_OVERHEAD_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 4, 0, 0, 0, 0, 0, 0, "cache_fill_overhead_c0", "measured: superfx_dev_timing_test (fill difference); superfx_core.inc:read_opcode:84" },
  [SFX_E_CACHE_FILL_OVERHEAD_C1] = { SFX_E_CACHE_FILL_OVERHEAD_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 2, 0, 0, 0, 0, 0, 0, "cache_fill_overhead_c1", "as above" },
  [SFX_E_ROMBUF_LATENCY_C0] = { SFX_E_ROMBUF_LATENCY_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 12, 0, 0, 0, 0, 0, 0, "rombuf_latency_c0", "measured: superfx_dev_timing_test (romcl after update_rom_buffer); superfx_core.inc:update_rom_buffer:33" },
  [SFX_E_ROMBUF_LATENCY_C1] = { SFX_E_ROMBUF_LATENCY_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 8, 0, 0, 0, 0, 0, 0, "rombuf_latency_c1", "as above" },
  [SFX_E_ROMBUF_CPU_R14] = { SFX_E_ROMBUF_CPU_R14, DEV_A_GSU_CLOCK, DEV_U_COUNT, 0, DEV_F_PER_REF, 0, 0, 0, 0, 0, 0, 0, 0, 0, "rombuf_cpu_r14", "measured: superfx_dev_timing_test (S-CPU write of R14 leaves romcl set / clear); superfx.c:superfx_cpu_write_io:816" },
  [SFX_E_ROM_FETCH_OVERLAP] = { SFX_E_ROM_FETCH_OVERLAP, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 4, 0, 0, 0, 0, 0, 0, "rom_fetch_overlap", "constant: superfx_core.inc:read_opcode:94 (fpga: 4 clocks after sync_rom; bsnes: a normal access, 0 here)" },
  [SFX_E_RAM_LOAD_WORD_C0] = { SFX_E_RAM_LOAD_WORD_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 12, 0, 0, 0, 0, 0, 0, "ram_load_word_c0", "measured: superfx_dev_timing_test (ram_load_stall); superfx_core.inc:ram_load_stall:73" },
  [SFX_E_RAM_LOAD_WORD_C1] = { SFX_E_RAM_LOAD_WORD_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 10, 0, 0, 0, 0, 0, 0, "ram_load_word_c1", "as above" },
  [SFX_E_RAM_LOAD_BYTE_C0] = { SFX_E_RAM_LOAD_BYTE_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 8, 0, 0, 0, 0, 0, 0, "ram_load_byte_c0", "as above" },
  [SFX_E_RAM_LOAD_BYTE_C1] = { SFX_E_RAM_LOAD_BYTE_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 6, 0, 0, 0, 0, 0, 0, "ram_load_byte_c1", "as above" },
  [SFX_E_RAM_STORE_STALL_C0] = { SFX_E_RAM_STORE_STALL_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 2, 0, 0, 0, 0, 0, 0, "ram_store_stall_c0", "measured: superfx_dev_timing_test (write_ram_buffer); superfx_core.inc:write_ram_buffer:40" },
  [SFX_E_RAM_STORE_STALL_C1] = { SFX_E_RAM_STORE_STALL_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 1, 0, 0, 0, 0, 0, 0, "ram_store_stall_c1", "as above" },
  [SFX_E_RAM_STORE_BUSY_C0] = { SFX_E_RAM_STORE_BUSY_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 4, 0, 0, 0, 0, 0, 0, "ram_store_busy_c0", "measured: superfx_dev_timing_test (ramcl after the store); superfx_core.inc:write_ram_buffer:45,53 (bsnes: busy, no stall at issue)" },
  [SFX_E_RAM_STORE_BUSY_C1] = { SFX_E_RAM_STORE_BUSY_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 4, 0, 0, 0, 0, 0, 0, "ram_store_busy_c1", "as above" },
  [SFX_E_PLOT_PLANE_C0] = { SFX_E_PLOT_PLANE_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0, 0, "plot_plane_c0", "measured: superfx_dev_timing_test (flush_pixel); superfx_core.inc:flush_pixel:136" },
  [SFX_E_PLOT_PLANE_C1] = { SFX_E_PLOT_PLANE_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, "plot_plane_c1", "as above" },
  [SFX_E_PLOT_BACKGROUND] = { SFX_E_PLOT_BACKGROUND, DEV_A_GSU_CLOCK, DEV_U_COUNT, 0, DEV_F_PER_REF, 0, 0, 1, 0, 0, 0, 0, 0, 0, "plot_background", "measured: superfx_dev_timing_test (bsnes charges the plane accesses at the flush, fpga sets ramcl); superfx_core.inc:flush_pixel:150" },
  [SFX_E_RPIX_EXTRA_C0] = { SFX_E_RPIX_EXTRA_C0, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 4, 0, 0, 0, 0, 0, 0, "rpix_extra_c0", "measured: superfx_dev_timing_test; superfx_core.inc:rpix:182" },
  [SFX_E_RPIX_EXTRA_C1] = { SFX_E_RPIX_EXTRA_C1, DEV_A_GSU_CLOCK, DEV_U_MASTER, 0, DEV_F_PER_REF, 0, 0, 2, 0, 0, 0, 0, 0, 0, "rpix_extra_c1", "as above" },
  [SFX_E_STOP_IRQ] = { SFX_E_STOP_IRQ, DEV_A_GSU_CLOCK, DEV_U_COUNT, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "stop_irq", "measured: superfx_dev_timing_test (G clear and irq_pending set after the STOP instruction); superfx_core.inc:instruction:196" },
};

static DevTable s_t[DEV_REFS];
static int s_ready;
static void init(void) {
  if (s_ready) return;
  dev_table_init(&s_t[DEV_REF_BSNES], "superfx-device/bsnes", DEV_REF_BSNES, QM_SHAPE_EVENT, s_bsnes, SFX_E_COUNT);
  dev_table_init(&s_t[DEV_REF_FPGA], "superfx-device/fpga", DEV_REF_FPGA, QM_SHAPE_EVENT, s_fpga, SFX_E_COUNT);
  s_ready = 1;
}
const DevTable *sfx_event_table(DevRef r) { init(); return &s_t[r]; }
const QmShapeTable *sfx_event_shapes(DevRef r) { return &sfx_event_table(r)->qm; }

/* Registers the table(s) in the device's set (device_shapes.h): the EVENT class. */
int sfx_timing_register(void) {
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    bad |= device_shape_register("gsu", (ShapeRef)r, sfx_event_shapes((DevRef)r));
  }
  return bad;
}

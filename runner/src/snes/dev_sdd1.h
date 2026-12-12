/* dev_sdd1.h: the S-DD1 (a decompressor behind the S-CPU's ROM reads, with a register window and a bank mapper): behavior rows, cost-table header, sections (neutral). The device has no instruction
 * stream: its unit is an OPERATION (a register access, a snoop of a DMA channel register, the decompressor's start, one decompressed byte), with the cost-table header's kinds (sdd1_cost.h). */
#ifndef SNES_DEV_SDD1_H
#define SNES_DEV_SDD1_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { SDD1_R_DECODE_AT = 1, SDD1_R_MATCH = 2, SDD1_R_MAP = 3, SDD1_R_IO_WINDOW = 4 };
/* values of SDD1_R_DECODE_AT: when the decompressed byte of a matching read exists, relative to that read */
enum { SDD1_DECODE_IN_READ = 0,   /* in the read itself: the first byte has no latency after the transfer's start, a byte costs no clock, nothing stalls the reader (a DMA or an S-CPU access alike) */
       SDD1_DECODE_AHEAD = 1 };   /* a time after the transfer's start / per byte, the reader waits (the value exists for the table's completeness: no engine here holds it) */
/* values of SDD1_R_MATCH: how a read of the ROM window is recognized as a read of the decompressor's stream */
enum { SDD1_MATCH_SNOOP = 0,      /* the address of a read equals the source address the chip saw written to $43x2-$43x4 of an enabled channel (both enable registers' bits), whoever reads (a DMA or the S-CPU); the channel's size, saw written to $43x5-$43x6, is counted down per matching read and disables the channel at 0 (0 = 65536 reads) */
       SDD1_MATCH_DMA_START = 1 };/* the transfer's start (the DMA unit) opens the stream: no engine here holds it */
/* values of SDD1_R_MAP: the board's map of the ROM and of the bank registers */
enum { SDD1_MAP_PAGES = 0 };      /* banks $C0-$FF: four 1 MiB windows by $4804-$4807 (bits 0-3, a page of the ROM); banks $00-$3F / $80-$BF at $8000-$FFFF: the LoROM window, whose banks $20-$3F / $A0-$BF alias the first
                                     * 1 MiB when $4805 / $4807 bit 7; all other banks are unmapped (open bus); the bank registers keep bits 0-3 and 7; at power-on 0, 1, 2, 3 */
/* values of SDD1_R_IO_WINDOW: the answers of the register window $4800-$480f */
enum { SDD1_IO_ROM_BEHIND = 0 };  /* $4800, $4801, $4804-$4807 read as stored; every other offset of the window reads the ROM byte at the offset's own address ($4800 + n, a file offset) */

static const EmRowDef dev_sdd1_rows[] = {
  { SDD1_R_DECODE_AT, EM_RK_VALUE, "sdd1_decode_at", "when the decompressed byte of a matching read exists: in the read itself (no latency after the transfer's start, no clock for a byte, no stall of the reader) or a time later (the reader waits)",
    "sdd1_decode_read", "tests/core/em_cases/sdd1_decode_read/golden.dig" },
  { SDD1_R_MATCH, EM_RK_VALUE, "sdd1_match", "how a read is recognized as a read of the decompressor's stream: by the source address and size the chip saw written to the DMA channel registers (any channel, whoever reads), or by the start of a DMA",
    "sdd1_match", "tests/core/em_cases/sdd1_match/golden.dig" },
  { SDD1_R_MAP, EM_RK_VALUE, "sdd1_map", "the board's map of the ROM (the 1 MiB windows of banks $C0-$FF by the bank registers, the LoROM window and its bit 7 alias, the unmapped banks) and the bank registers' stored bits and power-on pages",
    "sdd1_map", "tests/core/em_cases/sdd1_map/golden.dig" },
  { SDD1_R_IO_WINDOW, EM_RK_VALUE, "sdd1_io_window", "what a read of the chip's register window returns where no register is: the ROM byte behind the address, or the open bus",
    "sdd1_io_window", "tests/core/em_cases/sdd1_io_window/golden.dig" },
};
static const EmModelDev dev_sdd1_spec = { EM_DEV_SDD1, dev_sdd1_rows, sizeof dev_sdd1_rows / sizeof dev_sdd1_rows[0], "sdd1", EM_DK_PERIPHERAL, &cost_sdd1_spec,
  { EM_SEC_NA, "a passive device: it takes no step of its own and has no line to the S-CPU (the board wires none): no poll hook, no entry class" },
  { EM_SEC_NA, "a passive device: its operations are made inside the access that makes them, at no cost of their own in the references; no edge rows" },
  { EM_SEC_DEFINED, "the operation's step list, named before it runs (the decode-ahead: sdd1.c sdd1_nc_*, core_sdd1.c t_decode): one register step (sdd1_cost.h SDD1_K_REG), or, for a read matching an enabled channel, the decompressor's start (SDD1_K_INIT, when no stream is open) and one byte (SDD1_K_BYTE); the recorded steps are checked against the predicted list as they are charged (core_sdd1.c t_step, t_insn: core_fail on a different, extra or missing step) and their lengths are the cost table's; an operation of zero length publishes no unit (core_sdd1.c refuses an engine whose table gives a length: the wrapper has no wait to charge it to)" } };
#endif

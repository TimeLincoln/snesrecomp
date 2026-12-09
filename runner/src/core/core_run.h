/* core_run.h: the runner entry of the new timing core (designs/bus-wrapper.md step 8; spec 9.4: compiled only with SNESRECOMP_NEW_CORE).
 *
 * Boots a ROM given at run time on the plain board (core_board: S-CPU wrapper on interp816, the interpreted tier; the PPU participant; the APU on
 * its link) under the selected timing model (SNESRECOMP_TIMING_REF and the axis switches, or a model named by the caller), runs N frames
 * headless (a frame = a PPU field: it ends when the beam enters line 0 of the next field) and reports what a comparison needs:
 *   - the frame checksum: FNV-1a 64 over WRAM, VRAM, CGRAM, OAM (+ high OAM) after the PPU and the APU are caught up to the end clock;
 *   - the S-CPU log: its hash over every entry (start, length, kind, address, access type) and its first entries (the head).
 * Nothing is drawn and no audio device is opened: the run is silent by construction. The map and SRAM size come from the old loader's header
 * choice (snes_loadRom on a scratch context), so both cores see the same cartridge; a board with a coprocessor is refused (plain board only).
 * A core_fail ends the run at the next instruction edge with its message (CoreRunResult.fail).
 *
 * CLI (core_run_main; also reached from the desktop host with --new-core-run, host_main.c):
 *   [--new-core-run] [--frames N] [--log-head K] [--model bsnes|fpga|mesence] ROM
 *   environment, when the argument is absent: SNESRECOMP_NEW_CORE_ROM (the path), SNESRECOMP_NEW_CORE_FRAMES (N, default 60),
 *   SNESRECOMP_NEW_CORE_LOG_HEAD (K, default 16).
 * Output lines: "core run: ...", "frames N clock C steps S", "frame H wram H ppu H log H entries E", "head i: start length kind address acc", and
 * "failed: <message> at clock C pc P" when a core_fail stopped it. Exit status 0 (N frames, no core_fail), 1 (stopped by a core_fail), 2 (bad
 * arguments, unreadable ROM, not a plain board). */
#ifndef CORE_RUN_H
#define CORE_RUN_H
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "core_log.h"

#define CORE_RUN_MAX_HEAD 64

typedef struct CoreRunOpts {
  unsigned frames;        /* fields to run */
  unsigned log_head;      /* S-CPU log entries to keep from the start (<= CORE_RUN_MAX_HEAD) */
  const char *model;      /* NULL: the selected model (the timing switches) */
} CoreRunOpts;

typedef struct CoreRunResult {
  int ok;                 /* the frames were reached without a core_fail */
  char fail[256];         /* the first core_fail's message, or the reason the ROM was refused */
  int cart_type;          /* CART_LOROM, CART_HIROM, CART_EXHIROM, CART_EXLOROM */
  uint32_t ram_size;
  unsigned frames;        /* fields completed */
  uint64_t clock, steps;  /* the S-CPU's end clock and the steps run */
  uint32_t pc;            /* PB:PC at the end */
  uint64_t frame_hash, wram_hash, ppu_hash, log_hash, log_entries;
  QmEntry head[CORE_RUN_MAX_HEAD]; unsigned nhead;
  uint8_t wram[0x20000];
  uint16_t cgram[0x100];
} CoreRunResult;

/* Boot `rom` (a ROM image as on disk, a copier header allowed) and run. Returns 1 when it ran (r->ok says whether it reached the frames), 0 when it
 * was refused (r->fail says why). */
int core_run_rom(const uint8_t *rom, size_t len, const CoreRunOpts *o, CoreRunResult *r);
/* The CLI above; output to `out` (NULL: stdout). Returns the exit status. */
int core_run_main(int argc, char **argv, FILE *out);
/* For a host: the status of core_run_main when argv has --new-core-run or SNESRECOMP_NEW_CORE_ROM is set; -1 otherwise (run as usual). */
int core_run_if_asked(int argc, char **argv);
#endif

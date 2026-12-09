/* core_run.h: the runner entry of the new timing core (designs/bus-wrapper.md step 8; spec 9.4: compiled only with SNESRECOMP_NEW_CORE).
 *
 * Boots a ROM given at run time on the plain board (core_board: S-CPU wrapper on interp816, the interpreted tier; the PPU participant; the APU on
 * its link) under the selected timing model (SNESRECOMP_TIMING_REF and the axis switches, or a model named by the caller), runs N frames
 * headless (a frame = a PPU field: it ends when the beam enters line 0 of the next field) and reports what a comparison needs:
 *   - the frame checksum: FNV-1a 64 over WRAM, VRAM, CGRAM, OAM (+ high OAM) after the PPU and the APU are caught up to the end clock;
 *   - the S-CPU log: its hash over every entry (start, length, kind, address, access type) and its first entries (the head).
 * No audio device is opened: the run is silent by construction. Nothing is drawn unless asked (host video, core_video.h): a field callback, a
 * frame dump or verify mode draw the fields after they end; the emulation and every hash above are the same either way. The map and SRAM size come from the old loader's header
 * choice (snes_loadRom on a scratch context), so both cores see the same cartridge; a board with a coprocessor is refused (plain board only).
 * A core_fail ends the run at the next instruction edge with its message (CoreRunResult.fail).
 *
 * CLI (core_run_main; also reached from the desktop host with --new-core-run, host_main.c):
 *   [--new-core-run] [--frames N] [--log-head K] [--model bsnes|fpga|mesence] [--dump-frame N --dump-out PATH.png] [--gpu-ppu off|on|verify] ROM
 *   --gpu-ppu (builds with SNESRECOMP_GPU_PPU only; also SNESRECOMP_GPU_PPU=off|on|verify): draw every field with the GPU PPU (gpu/gpu_ppu.h);
 *   verify: draw it with both and compare byte for byte. Adds "gpu ppu: ..." lines (device, lines on the GPU and software lines by reason,
 *   timing) and "gpu verify: fields F failed X lines L mismatching M" (+ the first differing pixel); a mismatch makes the exit status 1.
 *   No Vulkan device: "gpu ppu: unavailable: <reason>" and the software drawer draws.
 *   environment, when the argument is absent: SNESRECOMP_NEW_CORE_ROM (the path), SNESRECOMP_NEW_CORE_FRAMES (N, default 60),
 *   SNESRECOMP_NEW_CORE_LOG_HEAD (K, default 16), SNESRECOMP_NEW_CORE_DUMP_FRAME and SNESRECOMP_NEW_CORE_DUMP_OUT (the dump: field N's picture
 *   as a 256x224 RGB PNG; the first field is 1).
 * Output lines: "core run: ... behavior B timing T interpreter V" (the pair that ran: the S-CPU table's models and the interpreter's variant), "frames N clock C steps S", "frame H wram H ppu H log H entries E", "head i: start length kind address acc", and
 * "dump N PATH: written|failed|not reached" when a dump was asked, "sa1 instructions I clock C catch-ups K accesses A writes-early W" on an SA-1 board, and
 * "failed: <message> at clock C pc P" when a core_fail stopped it. Exit status 0 (N frames, no core_fail), 1 (stopped by a core_fail), 2 (bad
 * arguments, unreadable ROM, not a plain board, a module that cannot be loaded).
 *
 * The compiled tier (designs/new-emitter.md; spec I6, 7.5): with a module (CoreRunOpts.module; CLI --module PATH.so[:SYMBOL], default symbol ce_module,
 * built by tools/newcore_build.py; the executable must export the glue, ce_*) the S-CPU runs the module where it has an entry for the state
 * (ce_can_enter) and the interpreter's step elsewhere: interrupt entries and every hand-back. Field ends are seen at every compiled member's end (the
 * module stops at the next edge), so both tiers stop at the same instruction edge. merged (CLI --blocks 1) lets blocks entered at their head publish
 * merged; 0 (default) publishes every member as an instruction: the log is then comparable with the interpreted run entry by entry.
 * CLI output adds "compiled steps C interpreted I share P%" and the exit counts. Debug output (both tiers): --trace (per field: "field F entries E
 * log H wram H", to stdout), --dump-field F FILE (the steps of field F, 1-based: "S c|i PC" per step, then "E start length kind address acc" per
 * log entry published since). */
#ifndef CORE_RUN_H
#define CORE_RUN_H
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "core_log.h"
#include "core_compiled.h"
#include "core_video.h"

#define CORE_RUN_MAX_HEAD 64

typedef struct CoreRunOpts {
  unsigned frames;        /* fields to run */
  unsigned log_head;      /* S-CPU log entries to keep from the start (<= CORE_RUN_MAX_HEAD) */
  const char *model;      /* NULL: the selected model (the timing switches) */
  const CeModule *module; /* NULL: interpreted only; else the compiled tier where the module has an entry */
  int merged;             /* with a module: blocks entered at their head may publish merged (0: every member as an instruction) */
  FILE *trace;            /* NULL, or per field one line: "field F entries E log H wram H" */
  unsigned dump_field;    /* 0: none; else the field (1-based) whose steps and log entries are written to dump */
  FILE *dump;
} CoreRunOpts;

/* Host video for core_run_rom_video (core_video.h); zero = off */
typedef struct CoreRunVideo {
  unsigned dump_frame;    /* > 0: field N's picture to dump_path (PNG) */
  const char *dump_path;
  int verify;             /* draw the per-line reference too and compare (tests) */
  CoreVideoOnField *on_field; void *on_field_ctx;   /* each drawn field, as it ends */
  const CoreVideoDrawer *drawer;   /* NULL: the software drawer; else every field is drawn by it (verify: and compared, core_video.h) */
} CoreRunVideo;

typedef struct CoreRunResult {
  int ok;                 /* the frames were reached without a core_fail */
  char fail[256];         /* the first core_fail's message, or the reason the ROM was refused */
  int cart_type;          /* CART_LOROM, CART_HIROM, CART_EXHIROM, CART_EXLOROM */
  char behavior[24], timing[24], interp[24];   /* the pair that ran: the S-CPU table's behavior and timing models, and the interpreter's variant (Interp816Ops name) */
  uint32_t ram_size;
  unsigned frames;        /* fields completed */
  uint64_t clock, steps;  /* the S-CPU's end clock and the steps run */
  uint32_t pc;            /* PB:PC at the end */
  uint64_t frame_hash, wram_hash, ppu_hash, log_hash, log_entries;
  uint64_t compiled_steps, interp_steps;   /* steps = their sum; a compiled step is a member published (or merged) by the module */
  uint64_t exits[CE_EXIT_COUNT];           /* the module's exits by code */
  uint64_t blocks, block_members, demoted, refused;   /* merged publication (CeStats) */
  uint64_t sa1_instructions, sa1_clock, sa1_catch_ups, sa1_accesses, sa1_writes_early;   /* the SA-1 board: the leaf's instructions and frontier, the participant's calls, S-CPU writes applied before the SA-1 reached their clock */
  QmEntry head[CORE_RUN_MAX_HEAD]; unsigned nhead;
  /* host video (zero when off) */
  unsigned fields_drawn; uint64_t picture_hash; int dumped;
  uint64_t verify_lines, verify_mismatch_lines; unsigned verify_first_field, verify_first_line;
  unsigned drawer_fields, drawer_failed; uint64_t drawer_verify_lines, drawer_mismatch_lines;
  unsigned drawer_first_field, drawer_first_line, drawer_first_x; uint32_t drawer_first_software, drawer_first_drawer;
  uint8_t wram[0x20000];
  uint16_t cgram[0x100];
} CoreRunResult;

/* Boot `rom` (a ROM image as on disk, a copier header allowed) and run. Returns 1 when it ran (r->ok says whether it reached the frames), 0 when it
 * was refused (r->fail says why). */
int core_run_rom(const uint8_t *rom, size_t len, const CoreRunOpts *o, CoreRunResult *r);
/* The same with host video (NULL: none, = core_run_rom). */
int core_run_rom_video(const uint8_t *rom, size_t len, const CoreRunOpts *o, const CoreRunVideo *v, CoreRunResult *r);
/* The CLI above; output to `out` (NULL: stdout). Returns the exit status. */
int core_run_main(int argc, char **argv, FILE *out);
/* For a host: the status of core_run_main when argv has --new-core-run or SNESRECOMP_NEW_CORE_ROM is set; -1 otherwise (run as usual). */
int core_run_if_asked(int argc, char **argv);
#endif

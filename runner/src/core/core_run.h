/* core_run.h: the runner entry of the new timing core (designs/bus-wrapper.md step 8; spec 9.4: compiled only with SNESRECOMP_NEW_CORE).
 *
 * Boots a ROM given at run time on the plain board (core_board: S-CPU wrapper on interp816, the interpreted tier; the PPU participant; the APU on
 * its link) under the selected timing model (SNESRECOMP_TIMING_REF and the SNESRECOMP_EXEC_MODEL / SNESRECOMP_COST_MODEL switches, or a model named by the caller), runs N frames
 * headless (a frame = a PPU field: it ends when the beam enters line 0 of the next field) and reports what a comparison needs:
 *   - the frame checksum: FNV-1a 64 over WRAM, VRAM, CGRAM, OAM (+ high OAM) after the PPU and the APU are caught up to the end clock;
 *   - the S-CPU log: its hash over every entry (start, length, kind, address, access type) and its first entries (the head).
 * No audio device is opened: the run is silent by construction (a host plays the APU's samples: core_run_audio). Nothing is drawn unless asked (host video, core_video.h): a field callback, a
 * frame dump or verify mode draw the fields after they end; the emulation and every hash above are the same either way. The map and SRAM size come from the old loader's header
 * choice (snes_loadRom on a scratch context), so both cores see the same cartridge; a board with a coprocessor is refused (plain board only).
 * A core_fail ends the run at the next instruction edge with its message (CoreRunResult.fail).
 *
 * CLI (core_run_main; also reached from the desktop host with --new-core-run --headless, host_main.c):
 *   [--new-core-run] [--headless] [--frames N] [--log-head K] [--model bsnes|fpga|mesence] [--exec-model M] [--cost-model M] [--dump-frame N --dump-out PATH.png] [--gpu-ppu off|on|verify] ROM
 *   --gpu-ppu (builds with SNESRECOMP_GPU_PPU only; also SNESRECOMP_GPU_PPU=off|on|verify): draw every field with the GPU PPU (gpu/gpu_ppu.h);
 *   verify: draw it with both and compare byte for byte. Adds "gpu ppu: ..." lines (device, lines on the GPU and software lines by reason,
 *   timing) and "gpu verify: fields F failed X lines L mismatching M" (+ the first differing pixel); a mismatch makes the exit status 1.
 *   No Vulkan device: "gpu ppu: unavailable: <reason>" and the software drawer draws.
 *   environment, when the argument is absent: SNESRECOMP_NEW_CORE_ROM (the path), SNESRECOMP_NEW_CORE_FRAMES (N, default 60),
 *   SNESRECOMP_NEW_CORE_LOG_HEAD (K, default 16), SNESRECOMP_NEW_CORE_DUMP_FRAME and SNESRECOMP_NEW_CORE_DUMP_OUT (the dump: field N's picture
 *   as a 256x224 RGB PNG; the first field is 1).
 * Output lines: "core run: ... execution model X, cost model Y, interpreter V" (the pair that ran: the S-CPU table's models and the interpreter's variant), "frames N clock C steps S", "frame H wram H ppu H log H entries E", "head i: start length kind address acc", and
 * "dump N PATH: written|failed|not reached" when a dump was asked, "sa1 instructions I clock C catch-ups K accesses A writes-early W" on an SA-1 board, and
 * "failed: <message> at clock C pc P" when a core_fail stopped it. Exit status 0 (N frames, no core_fail), 1 (stopped by a core_fail), 2 (bad
 * arguments, unreadable ROM, not a plain board, a module that cannot be loaded).
 *
 * Binding (spec 6.9, 6.14): the module is bound only when it lists the run's (behavior, timing) pair with the hash the pair's 65816 table has in this
 * build (ce_module_match); otherwise one log line (core_info: "compiled: bind refused for module M: ...", both pairs named; also
 * CoreRunResult.module_refused) and the run is interpreted. A mismatched module is never bound silently. The SA-1 board's leaves take the run's
 * behavior model too (a named model is both axes for every device).
 * The compiled tier (designs/new-emitter.md; spec I6, 7.5): with a module (CoreRunOpts.module; CLI --module PATH.so[:SYMBOL], default symbol ce_module,
 * built by tools/newcore_build.py; the executable must export the glue, ce_*) the S-CPU runs the module where it has an entry for the state
 * (ce_can_enter) and the interpreter's step elsewhere: interrupt entries and every hand-back. Field ends are seen at every compiled member's end (the
 * module stops at the next edge), so both tiers stop at the same instruction edge. merged (CLI --blocks 1) lets blocks entered at their head publish
 * merged; 0 (default) publishes every member as an instruction: the log is then comparable with the interpreted run entry by entry.
 * CLI output adds "compiled steps C interpreted I share P%" and the exit counts. Debug output (both tiers): --trace (per field: "field F entries E
 * log H wram H", to stdout), --dump-field F FILE (the steps of field F, 1-based: "S c|i PC" per step, then "E start length kind address acc" per
 * log entry published since). --capture FILE (or SNESRECOMP_CAPTURE=FILE): the runtime capture (core_capture.h) written to FILE at the end, and a
 * line "capture FILE: interrupt=N wait=N ram=N no_entry=N entry_miss=N interp_reason=N other=N" (interpreted steps per class); the run's results
 * are the same with it on.
 *
 * The session (designs/host-video.md step B): core_run_open boots the ROM, core_run_field runs one field (the run loop's body), core_run_close
 * ends the run and fills the result; core_run_rom_video is open + N fields + close. The desktop host runs a session in its window
 * (host_main.c: --new-core-run without --headless), one field per presented frame. With the capture on, core_run_close writes it. */
#ifndef CORE_RUN_H
#define CORE_RUN_H
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "core_log.h"
#include "core_compiled.h"
#include "core_video.h"

#define CORE_RUN_MAX_HEAD 64
#define CORE_RUN_CAPTURE_CLASSES 8

typedef struct CoreRunOpts {
  unsigned frames;        /* fields to run */
  unsigned log_head;      /* S-CPU log entries to keep from the start (<= CORE_RUN_MAX_HEAD) */
  const char *model;      /* NULL: the selected model (the switches); else one model for both halves of the pair */
  const char *exec_model, *cost_model;   /* NULL: the half comes from model, else from the switches (SNESRECOMP_EXEC_MODEL, SNESRECOMP_COST_MODEL); else this model (--exec-model, --cost-model) */
  const char *port[2];    /* the run's port setup, per port: NULL or "pad" (a standard pad), "none" (no device); CLI --ports A B. Unset: the ref-trace script's "ports" line, else pads */
  const CeModule *module; /* NULL: interpreted only; else the compiled tier where the module has an entry */
  int merged;             /* with a module: blocks entered at their head may publish merged (0: every member as an instruction) */
  FILE *trace;            /* NULL, or per field one line: "field F entries E log H wram H" */
  unsigned dump_field;    /* 0: none; else the field (1-based) whose steps and log entries are written to dump */
  FILE *dump;
  const char *capture;    /* NULL: off; else the runtime capture is written to this file at the end (core_capture.h) */
  const char *msu1_base;  /* NULL: no MSU-1; else the ROM's path without its extension: "<base>.msu" (the chip is there when the file exists, any board) and "<base>-<N>.pcm" (core_msu1.h); CLI: taken from the ROM's path */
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
  uint64_t block_cuts, block_resumes;                 /* the current-block record's (spec 6.15; boards with cycles_read): cuts, resumes, and the last cut: */
  unsigned cut_member, cut_cycle, resume_member;      /* the member and access cycle that cut, the member it resumed from (the cut one, from its edge) */
  uint64_t cut_published;                             /* the clock offset from the block's head the prefix was published to */
  uint64_t cut_member_start;                          /* the offset of the cut member's start (cut_published beyond it: a mid-instruction edge) */
  uint64_t cuts_inside;                               /* cuts whose prefix ended inside the cut member */
  uint64_t sa1_instructions, sa1_clock, sa1_catch_ups, sa1_accesses, sa1_writes_early;   /* the SA-1 board: the leaf's instructions and frontier, the participant's calls, S-CPU writes applied before the SA-1 reached their clock */
  QmEntry head[CORE_RUN_MAX_HEAD]; unsigned nhead;
  /* host video (zero when off) */
  unsigned fields_drawn; uint64_t picture_hash; int dumped;
  uint64_t verify_lines, verify_mismatch_lines; unsigned verify_first_field, verify_first_line;
  unsigned drawer_fields, drawer_failed; uint64_t drawer_verify_lines, drawer_mismatch_lines;
  unsigned drawer_first_field, drawer_first_line, drawer_first_x; uint32_t drawer_first_software, drawer_first_drawer;
  int msu1;               /* the board has the MSU-1 (its data file exists) */
  uint64_t msu1_frames, msu1_hash, msu1_ticks;   /* the MSU-1's stream: frames read from tracks, FNV-1a 64 over their float pairs (core_msu1.h), ticks of its clock run */
  uint64_t capture_classes[CORE_RUN_CAPTURE_CLASSES];   /* with the capture: interpreted steps per class (core_capture.h CAP_C_*) */
  char module_refused[600];  /* a module was given but not bound (ce_module_match: another pair, or tables changed since its build): the log line; the run is interpreted */
  uint8_t wram[0x20000];
  uint16_t cgram[0x100];
} CoreRunResult;

/* Boot `rom` (a ROM image as on disk, a copier header allowed) and run. Returns 1 when it ran (r->ok says whether it reached the frames), 0 when it
 * was refused (r->fail says why). */
int core_run_rom(const uint8_t *rom, size_t len, const CoreRunOpts *o, CoreRunResult *r);
/* The same with host video (NULL: none, = core_run_rom). */
int core_run_rom_video(const uint8_t *rom, size_t len, const CoreRunOpts *o, const CoreRunVideo *v, CoreRunResult *r);
/* The session. One at a time (the core_fail handler is process-wide). `o`, `v` and `r` must outlive the session; `r` is cleared by open and
 * filled as the session runs (frames, steps, ...) and by close (the end clock, hashes, host video stats). */
typedef struct CoreRunSession CoreRunSession;
/* Boot `rom`; NULL when it was refused (r->fail says why). o->frames is not read until close. */
CoreRunSession *core_run_open(const uint8_t *rom, size_t len, const CoreRunOpts *o, const CoreRunVideo *v, CoreRunResult *r);
/* Run one field. 1: the field completed; 0: a core_fail stopped the run (r->fail; later calls do nothing and return 0). With host video on, a
 * field's picture goes to v->on_field when its last displayed line has been captured (the PPU enters the field's V-blank line), inside the call
 * that runs the field (the field end brings the PPU to the S-CPU's clock): a host presenting after each call shows that field, no field of
 * latency. Close draws no further field. */
int core_run_field(CoreRunSession *s);
/* The host's controllers from now on (the S-CPU's clock between fields; standard pads on ports 1 and 2, core_board_set_pads): `inputs` is the
 * runner's input word, as RtlRunFrame and --input-script take it (pad 1 in bits 0-11, pad 2 in bits 12-23, each B Y Select Start Up Down Left
 * Right A X L R from bit 0), turned into the serial order by the old runner's joypad_auto_read_word. Field N's auto-joypad read and its manual
 * latches take the word set before the core_run_field that runs field N. */
void core_run_set_input(CoreRunSession *s, uint32_t inputs);
/* The run's port setup (a run input; design: port-devices.md minimal step): each port "pad" or "none" (NULL = pad). 0 for another name. */
int core_run_set_ports(CoreRunSession *s, const char *port1, const char *port2);
/* Host audio: the APU leaf's S-DSP. Its output ring (dsp.h: dsp_available, dsp_peek, dsp_advance; stereo at the native 32040 Hz) fills as the
 * APU runs; each field end brings the APU to the S-CPU's clock, so after core_run_field the ring holds the field's samples (when drained: it
 * keeps the newest 8192 pairs' room and drops what does not fit). The old host's consumer (RtlRenderAudio) reads it. */
struct Dsp *core_run_audio(CoreRunSession *s);
/* The session's APU participant (tests: what the run's pair built; rebuilt by a state load that switches the pair). */
struct CoreApu *core_run_apu(CoreRunSession *s);
/* The session's S-CPU participant and board (tests: the state after the reset entry, the registers and memory the run left). */
struct CoreScpu *core_run_scpu(CoreRunSession *s);
struct CoreBoard *core_run_board(CoreRunSession *s);
/* The cartridge RAM (battery SRAM / SA-1 BW-RAM: cart->ram, as the old runner'''s g_sram) after the SA-1 is brought to the S-CPU'''s clock, between fields; NULL and size 0
 * when the board has none. Valid until core_run_close. The host'''s battery file (host_main.c) loads it after open (after the sized, power-filled RAM) and stores it before close. */
uint8_t *core_run_cart_ram(CoreRunSession *s, uint32_t *size);
/* lock(1) before and lock(0) after each run of the APU leaf: the ring's producer side, as the old host's RtlApuLock/RtlApuUnlock (NULL: none). */
void core_run_set_audio_lock(CoreRunSession *s, void (*lock)(int enter));
/* End the run: the PPU and the APU caught up to the end clock, the hashes and host video stats into r; r->ok when no core_fail stopped it
 * and at least o->frames fields completed. Frees the session (NULL: nothing). */
void core_run_close(CoreRunSession *s);

/* Save states of the session (spec I10, 6.14; DECIDED (user, 2026-12-09) §13 Q2), between fields (core_run_field returned): the pair block
 * (core_save.h CoreStatePair: the run's behavior and timing models, the SA-1's behavior, the S-CPU's 65816 table hash and the hash over every
 * member's tables), then the scheduler's walk (core_sched_saveload). Loading a state saved under another pair is not an error: the session is
 * rebuilt under the state's pair (every participant's tables, the interpreter variants, the board's event table; the module bound again when it
 * matches that pair, else refused with its line) and the state loaded into it: a restart of the run under the state's pair. One log line names both
 * pairs; another one when the state's table hashes differ from this build's. The result's counters (frames, steps, hashes of the drained log)
 * continue. 1: loaded; 0: a core_fail (r->fail at close). */
struct SaveLoadInfo;
int core_run_save_state(CoreRunSession *s, struct SaveLoadInfo *sli);
int core_run_load_state(CoreRunSession *s, struct SaveLoadInfo *sli);

/* The board's soft reset (SCPU-03, bsnes System::power(reset), sfc/system/system.cpp:176, cpu/cpu.cpp:51-56,95,119-120), between fields: every participant is built again
 * under the run's pair and starts from the power-on entry (the counters restart: beam 0,0; the S-CPU's reset entry), keeping the memories the execution model's
 * reset_keeps_memories row names (WRAM, VRAM / CGRAM / OAM, ARAM and the DSP registers, cartridge RAM). 1: done; 0: a core_fail. */
int core_run_soft_reset(CoreRunSession *s);

/* A compiled module (CLI --module PATH[:SYMBOL], default symbol ce_module): dlopen'd, its CeModule checked for CE_ABI. NULL on failure (the
 * reason in err); *handle is for core_run_unload_module. */
const CeModule *core_run_load_module(const char *spec, void **handle, char *err, size_t errn);
void core_run_unload_module(void *handle);

/* The CLI above; output to `out` (NULL: stdout). Returns the exit status. */
int core_run_main(int argc, char **argv, FILE *out);
/* For a host: the status of core_run_main when argv has --new-core-run --headless, or SNESRECOMP_NEW_CORE_ROM is set and argv has no
 * --new-core-run; -1 otherwise (run as usual, or a session: core_run_session_args). */
int core_run_if_asked(int argc, char **argv);
/* The host's session switch: --new-core-run without --headless. When argv asks for one, its new-core options (--new-core-run, --model NAME, --exec-model NAME, --cost-model NAME,
 * --module PATH[:SYMBOL], --blocks 0|1, --ports A B) are taken out of argv (the rest stays, in order, for the host's parser) into `a`, and 1 is returned;
 * 0 otherwise (argv untouched). */
typedef struct CoreRunHostArgs { const char *model, *exec_model, *cost_model, *module; int merged; const char *port[2]; } CoreRunHostArgs;
int core_run_session_args(int *argc, char **argv, CoreRunHostArgs *a);
#endif

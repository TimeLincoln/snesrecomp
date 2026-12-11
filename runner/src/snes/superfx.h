#ifndef SNESRECOMP_SUPERFX_H
#define SNESRECOMP_SUPERFX_H

#include <stdbool.h>
#include <stddef.h>
#include <setjmp.h>
#include <stdint.h>

typedef struct SuperFxReg {
  uint16_t data;
  bool modified;
} SuperFxReg;

typedef struct SuperFxPixelCache {
  uint16_t offset;
  uint8_t bitpend;
  uint8_t data[8];
} SuperFxPixelCache;

typedef struct SuperFxTraceEntry {
  uint64_t sequence;
  uint16_t r15;
  uint16_t sfr;
  uint8_t pbr;
  uint8_t opcode;
} SuperFxTraceEntry;

/* Host-side presentation enhancements. The default is always the faithful
 * hardware execution path; enhanced modes must be selected explicitly by a
 * title and never change the authoritative GSU registers, RAM, or native
 * framebuffer. */
typedef enum SuperFxEnhancementMode {
  kSuperFxEnhancement_None = 0,
  kSuperFxEnhancement_WidescreenLinearProjection = 1,
  kSuperFxEnhancement_PresentationReplay = 2,
} SuperFxEnhancementMode;

/* An instruction the GSU has started and not finished, as bsnes has it: SuperFX::step() yields to the S-CPU after every step, so what the S-CPU
 * sees between two steps is the state after that step's effects (a read, a write of SCMR, the G flag) and the code that follows the step has not
 * run. The core stops an instruction at the step where the S-CPU's time is reached (bsnes step granularity) and resumes it later.
 * The stop abandons the C frame, so the instruction is resumed by running it again from its first state (`s0`, the registers, pixel caches and
 * flags at its start, with the cache and the RAM bytes its steps changed undone) with the steps already done not charged again; what the S-CPU
 * did meanwhile (register, cache RAM and RAM writes, the $3031 read that clears the IRQ) is in `in[]` with the step count it landed after and is
 * applied at that step again. A wait for SCMR RON/RAN (bsnes `while(!ron) step(6)`) is the same stop: the steps spent waiting are only counted
 * until the S-CPU grants the resource. Only the bsnes timing reference does this (the fpga core runs whole instructions).
 * `st` is saved state (RTL v17+); the rest is host-only. */
enum { kSuperFxFlightInputs = 64, kSuperFxFlightRamLog = 64, kSuperFxS0Bytes = 112 };
typedef struct SuperFxFlightInput { uint32_t ord, addr; uint8_t kind, value, pad[2]; } SuperFxFlightInput;
typedef struct SuperFxFlightRam { uint32_t index; uint8_t old; uint8_t pad[3]; } SuperFxFlightRam;
typedef struct SuperFxFlightState {
  uint8_t active, waiting, op, cache_saved;
  uint8_t wait_need;                 /* SCMR bit the instruction waits for (0x10 RON, 0x08 RAN) */
  uint8_t irq0, pad[3];
  uint32_t k;                        /* steps done (including the steps spent waiting) */
  uint32_t ninputs, nramlog;
  uint32_t pipeline_pc0;
  uint8_t s0[kSuperFxS0Bytes];
  SuperFxPixelCache pixel0[2];
  uint8_t cache0[512];
  bool valid0[32];
  SuperFxFlightInput in[kSuperFxFlightInputs];
  SuperFxFlightRam ramlog[kSuperFxFlightRamLog];
} SuperFxFlightState;
/* The state the mesence behavior variant keeps (superfx_behavior_mesence.inc): the register latch shared by all sixteen registers, and the two halt flags of the RON / RAN
 * rule. Saved (RTL v17+, after the instruction in progress) by that variant only. */
typedef struct SuperFxMesenceState { uint8_t latch, wait_rom, wait_ram, pad; } SuperFxMesenceState;
struct SuperFxOps;
/* The new core's time (core_gsu.c, SNESRECOMP_NEW_CORE): NULL in the old core, whose timing path is the leaf's own (credit and literals). With it set the leaf charges nothing: at each
 * point where the processor spends time it names the KIND of step (shapes/gsu_cost.h SFX_K_*), the length comes from `len` (the engine's cost table, by kind and CLSR) and the step is
 * handed to `step`, which advances the owner's clock (and the budget in `clock_credit`, which the owner sets before each run: the clocks left until the S-CPU's time). Host state. */
/* A step the leaf will take, named before the instruction runs (the decode-ahead of the step list): the kind and its clocks (a wait's clocks are the buffer's remaining count). */
typedef struct SfxStepPred { uint8_t kind; uint16_t clocks; } SfxStepPred;
enum { SFX_PRED_MAX = 64 };
typedef struct SuperFxTime {
  const uint8_t (*len)[2];                                   /* the engine's cost table: len[kind][CLSR] */
  void *ctx;
  void (*step)(void *ctx, unsigned kind, unsigned clocks);   /* a step of the processor (or a delay: time passing); the owner charges it */
  void (*access)(void *ctx, uint32_t addr, int write);       /* a Game Pak ROM / RAM access of the processor (after its step) */
  void (*insn)(void *ctx, int phase);                        /* 0: an instruction starts, 1: it ends (a resumed one ends once) */
  uint64_t (*now)(void *ctx);                                /* the master clock the processor (or the S-CPU's access being served) is at */
  void (*decode)(void *ctx, const SfxStepPred *steps, int n);   /* before an instruction starts: its step list, predicted from the state (n < 0: not predictable, the S-CPU owns a resource the instruction needs); NULL: not wanted */
} SuperFxTime;
typedef struct SuperFxFlight {
  SuperFxFlightState st;
  jmp_buf *jb;   /* the abort target: a local of the run in progress, NULL otherwise (so states compare equal across runs) */
  uint8_t armed, no_abort, in_wait, wait_need;
  uint32_t skip, ord, in_next;
} SuperFxFlight;

/* Architectural state for the Nintendo GSU/Super FX coprocessor.  This is a
 * correctness-oriented LLE core: callers expose the real register and memory
 * buses and advance it from the shared SNES master-clock timeline. */
typedef struct SuperFx {
  uint8_t *rom;
  uint32_t rom_size, rom_mask;
  uint8_t *ram;
  uint32_t ram_size, ram_mask;

  SuperFxReg r[16];
  uint16_t sfr;
  uint8_t pbr, rombr, rambr;
  uint16_t cbr;
  uint8_t scbr, scmr, colr, por, bramr, vcr, cfgr, clsr;
  uint8_t pipeline;
  uint16_t ramaddr;
  uint8_t sreg, dreg;

  uint32_t romcl;
  uint8_t romdr;
  uint32_t ramcl;
  uint16_t ramar;
  uint8_t ramdr;

  uint8_t cache[512];
  bool cache_valid[32];
  SuperFxPixelCache pixel[2];

  uint64_t master_clock;
  int64_t clock_credit;
  bool irq_pending;

  uint64_t instruction_count;
  SuperFxTraceEntry trace[256];

  /* SNESRECOMP_TIMING_REF=fpga (docs/TIMING_REFERENCE.md), read at creation.
   * Host-only: not part of the save-state range, kept across reset. */
  bool fpga;
  /* [Enhancements] SuperFXOverclock (docs/ENHANCEMENTS.md): the GSU's clock as a percentage of
   * real (100 = hardware, up to 800). Host-only like `fpga`: not saved state, kept across reset.
   * oc_frac carries the remainder of the percentage scaling between syncs. */
  uint16_t oc_pct;
  uint16_t oc_frac;
  struct AnnounceChannel *link;   /* host-only: the cartridge's chip -> S-CPU queue (cart_load), NULL when off; not saved state */
  unsigned fill_owed;     /* fpga: cache-line fill overhead of this instruction's fetch a multiply's extra cycles overlap */

  /* Address of the opcode in `pipeline` (PBR<<16 | R15 at fetch), so a PC
   * hook fires on the instruction actually executing -- including a branch
   * target entered after its delay slot. UINT32_MAX = unknown (after STOP,
   * reset). Host-only; not part of the save-state range. */
  uint32_t pipeline_pc;
  struct SuperFxPcHookSlot *pc_hooks;
  uint16_t pc_hook_count, pc_hook_cap;
  bool redirect_pending;
  uint16_t redirect_pc;
  /* Host-only, not saved. Set by the instruction that raises a presentation or widescreen replay (STOP); the sync
   * loop's one compare (clock_credit against its floor) folds it in, so the loop leaves at the clock the replay was
   * raised and the replay runs there. 0 = nothing raised. */
  uint8_t replay_due;

  /* Optional presentation-only enhancement state. Architectural GSU state
   * above remains authoritative and always follows native hardware behavior. */
  SuperFxEnhancementMode enhancement_mode;
  uint8_t *ws_pixels;
  uint8_t *ws_valid;
  uint8_t *ws_present_pixels;
  uint8_t *ws_present_valid;
  void *ws_task_state;
  uint8_t *ws_task_ram;
  uint16_t ws_width, ws_extra;
  uint8_t ws_height;
  bool ws_render_active, ws_replay_pending, ws_replay_mode, ws_frame_ready;
  bool ws_pending_ready;
  uint8_t ws_replay_zero_word_count;
  uint16_t ws_replay_zero_words[8];
  uint16_t ws_saved_center_x, ws_saved_max_x;
  uint16_t ws_last_task, ws_task_address;
  uint16_t ws_center_ram, ws_max_ram;
  uint8_t ws_task_pbr;
  struct SuperFxPresentationReplay *presentation;
  SuperFxFlight flight;   /* the instruction in progress (bsnes timing reference) */
  /* ── behavior variant (spec 6.2i), after every older member so their offsets are unchanged; `mes` is zeroed by a reset, `ops` and `mesence` are kept ── */
  SuperFxMesenceState mes;
  const struct SuperFxOps *ops;   /* the active behavior variant (superfx.c), chosen at create */
  uint8_t mesence;                /* host-only: the active variant is mesence (constant for the core's life) */
  const SuperFxTime *time;        /* the new core's time (above); NULL: the leaf's own (the old core). Kept across a reset. */
} SuperFx;

/* A title may edit only the private RAM supplied to prepare. Returning false
 * declines this task. Complete receives a temporary, read-only replay result,
 * or NULL if the bounded replay failed. Neither callback may drive the real
 * core. No snapshots are allocated or callbacks invoked in faithful mode. */
typedef bool SuperFxReplayPrepare(void *context, const SuperFx *source,
                                  uint8_t *private_ram);
typedef void SuperFxReplayComplete(void *context, const SuperFx *result);
/* Execute an additional private pass of an opted-in snapshot. private_ram
 * must be a distinct ram_size-byte buffer; result must not alias source.
 * The instruction limit is fixed, and no native state is updated. */
bool superfx_replay_snapshot(const SuperFx *source, uint8_t *private_ram,
                             SuperFx *result);
bool superfx_set_presentation_replay(SuperFx *fx, uint8_t task_bank,
                                     uint16_t task_address,
                                     SuperFxReplayPrepare *prepare,
                                     SuperFxReplayComplete *complete,
                                     void *context);

/* The GSU's trace ring (last 256 instructions, read by the debug server and crash dumps) is written only by a loop variant
 * chosen once: SNESRECOMP_CRASH_LOG=1, a debug-rings build, or this call (before the cores run). */
void superfx_set_trace(int on);
int superfx_trace_enabled(void);

SuperFx *superfx_create(uint8_t *rom, uint32_t rom_size,
                        uint8_t *ram, uint32_t ram_size);
void superfx_destroy(SuperFx *fx);
/* Overclock (percent of the real GSU clock, clamped to 100..800; default 100). Applies to GSUs created after
 * the call and, via superfx_set_overclock, to an existing one. 100 leaves the timing exactly as without it. */
#define SUPERFX_OVERCLOCK_MIN 100u
#define SUPERFX_OVERCLOCK_MAX 800u
unsigned superfx_clamp_overclock(long pct);
void superfx_set_default_overclock(unsigned pct);
void superfx_set_overclock(SuperFx *fx, unsigned pct);
/* Overclocking is not accurate, so a run that exists to verify accuracy must not have it. Returns the percent to
 * use: `requested` unless it is not 100 and one of the verification environments is active
 * (SNESRECOMP_INPUT_CLOCK, SNESRECOMP_STATE_SAVE, SNESRECOMP_RAM_SAVE, SNESRECOMP_TIER2*), in which case 100;
 * *refused is set and a loud message printed to stderr. */
unsigned superfx_overclock_for_run(unsigned requested, bool *refused);
void superfx_reset(SuperFx *fx);
struct SaveLoadInfo;
/* RTLS v9+: architectural state only. Cartridge RAM is streamed by cart. */
void superfx_saveload(SuperFx *fx, struct SaveLoadInfo *sli);
/* RTL v17+: the instruction in progress (bsnes timing reference), after superfx_saveload's block; present = the state file has it. */
void superfx_saveload_flight(SuperFx *fx, struct SaveLoadInfo *sli, bool present);

/* The new core (core_gsu.c): the wrapper sets `time`, then spends the budget it put in `clock_credit` by calling superfx_nc_sync (the behavior variant's loop: whole instructions,
 * or at bsnes step granularity an instruction stopped at the step that spends the budget and resumed by the next call). */
void superfx_set_time(SuperFx *fx, const SuperFxTime *t);
void superfx_nc_sync(SuperFx *fx);
/* 1: an instruction is stopped between two steps (bsnes timing), 2: it waits for the S-CPU to grant SCMR RON / RAN, 0: none */
int superfx_nc_inflight(const SuperFx *fx);
/* 1: an S-CPU access was applied to the instruction in flight (its step list may differ from the prediction made at its start) */
int superfx_nc_perturbed(const SuperFx *fx);
/* Synchronize to the S-CPU's monotonically increasing SNES master clock. */
void superfx_sync(SuperFx *fx, uint64_t master_clock);
struct AnnounceChannel;
void superfx_set_link(SuperFx *fx, struct AnnounceChannel *link);   /* the two-way queue link (cart_load) */
/* True while the GSU is executing (SFR.G). A frame-model host whose CPU has
 * parked polling SFR uses this to decide whether advancing time can change
 * what that poll reads. */
bool superfx_is_running(const SuperFx *fx);
/* UINT64_MAX when the GSU is stopped with nothing in flight (no pending ROM/RAM
 * access, no IRQ, no replay work); else `now`. */
uint64_t superfx_quiet_until(const SuperFx *fx, uint64_t now);
/* Lazy catch-up (cart.c): true when the core may lag the S-CPU clock, i.e. no
 * title hook, enhancement or presentation replay runs host code as it executes. */
bool superfx_lazy_ok(const SuperFx *fx);
/* Could the core raise its IRQ line from its current state with no S-CPU access
 * in between? False while stopped with nothing in flight or with IRQ masked
 * (CFGR.IRQ): then a stale state still answers the line exactly. */
bool superfx_irq_possible(const SuperFx *fx);
/* The signal wait's hookup of the status byte $3030 (chip_wait.h). */
extern const struct ChipWaitHook superfx_wait_hook;

/* GSU PC hooks: title policy run immediately before the GSU executes the
 * instruction at `pc24` (PBR<<16 | address, as in the disassembly). The GSU is
 * always interpreted, so a hook here fires whatever tier the 65816 side runs
 * on -- unlike an interpreter pre-opcode hook, it cannot be bypassed by an AOT
 * promotion. The hook may read and write registers (superfx_reg /
 * superfx_set_reg) and Game Pak RAM (fx->ram), and may ask for the
 * instruction at another address of the same bank to execute instead
 * (superfx_hook_redirect). Nothing is armed by default; with no hooks the
 * core pays one counter test per instruction. Passing hook=NULL disarms
 * `pc24`. A hook changes guest execution: a title arms one only while its
 * feature is on, and must leave it inert (or disarmed) otherwise. */
typedef void SuperFxPcHook(SuperFx *fx, uint32_t pc24, void *context);
/* Explicit hooks for an additional private presentation pass. Native hooks
 * are never inherited. Callbacks may edit only the private core/registers
 * and RAM; ROM and any external authoritative state remain read-only. */
typedef struct SuperFxReplayPcHook {
  uint32_t pc24;
  SuperFxPcHook *hook;
  void *context;
} SuperFxReplayPcHook;
/* Same opt-in and instruction bound as superfx_replay_snapshot. Hook storage
 * is private to this call and released before returning, including failure.
 * The result is a borrowed architectural snapshot, not an owned core: do not
 * pass it to superfx_destroy. A nonzero hook_count requires non-NULL hooks. */
bool superfx_replay_snapshot_with_hooks(const SuperFx *source,
                                        uint8_t *private_ram, SuperFx *result,
                                        const SuperFxReplayPcHook *hooks,
                                        unsigned hook_count);
bool superfx_set_pc_hook(SuperFx *fx, uint32_t pc24, SuperFxPcHook *hook,
                         void *context);
void superfx_clear_pc_hooks(SuperFx *fx);
uint16_t superfx_reg(const SuperFx *fx, unsigned n);
/* Game Pak RAM (in the current RAMBR bank) as the GSU sees it now, including a
 * store it issued that has not completed yet. Reading fx->ram directly from a
 * hook right after a store sees the OLD byte. Does not advance the core. */
uint8_t superfx_ram_peek(const SuperFx *fx, uint16_t address);
void superfx_set_reg(SuperFx *fx, unsigned n, uint16_t value);
/* From inside a hook: execute the instruction at `address` (same PBR) next,
 * instead of the hooked one. Branch delay slots are not modelled across a
 * redirect, so do not redirect from, or into, a delay slot. */
void superfx_hook_redirect(SuperFx *fx, uint16_t address);

/* Always-on ring of GSU jobs: one entry per start (the S-CPU's R15 high-byte
 * write) with the master clock it started and stopped at (0 while still
 * running). The GSU-side half of a timing comparison against an oracle: a
 * job that runs longer here than on hardware is a GSU timing fault; a job of
 * the same length that starts later is the S-CPU's. */
typedef struct SuperFxJob {
  uint64_t start_master, stop_master;
  uint32_t pc24;     /* PBR:R15 the job was started at */
} SuperFxJob;
/* Copies up to `cap` most recent jobs, oldest first. */
int superfx_job_log(SuperFxJob *out, int cap);

uint8_t superfx_cpu_read_io(SuperFx *fx, uint16_t address);
void superfx_cpu_write_io(SuperFx *fx, uint16_t address, uint8_t data);
uint8_t superfx_cpu_read_rom(SuperFx *fx, uint32_t address, uint8_t open_bus);
uint8_t superfx_cpu_read_ram(SuperFx *fx, uint32_t address, uint8_t open_bus);
void superfx_cpu_write_ram(SuperFx *fx, uint32_t address, uint8_t data);

/* Select a host-side presentation enhancement. Newly created cores default
 * to None. Changing modes discards all queued/presented enhanced frames. */
void superfx_set_enhancement_mode(SuperFx *fx,
                                  SuperFxEnhancementMode mode);
SuperFxEnhancementMode superfx_get_enhancement_mode(const SuperFx *fx);

/* Configure a presentation-only wider replay for a GSU rendering task.
 * Configuration is inert unless WidescreenLinearProjection was explicitly
 * selected above. The task's projection center and maximum X are supplied as
 * GSU RAM offsets, keeping title-specific addresses out of the LLE core.
 * `extra` is the added projected width per side; zero disables it. */
void superfx_set_widescreen(SuperFx *fx, uint16_t extra, uint8_t task_pbr,
                            uint16_t task_address, uint16_t center_x_ram,
                            uint16_t max_x_ram, uint8_t height);
/* Clear title-selected word flags only in the presentation replay. This lets
 * callers exclude screen-space HUD/effect subpasses from a task while keeping
 * the authoritative native task unchanged. */
void superfx_set_widescreen_replay_zero_words(SuperFx *fx,
                                              const uint16_t *ram_offsets,
                                              unsigned count);
bool superfx_get_widescreen_frame(const SuperFx *fx, const uint8_t **pixels,
                                  const uint8_t **valid, unsigned *width,
                                  unsigned *height);
/* Promote the most recently completed replay after the current PPU picture
 * has consumed the previously presented generation. */
void superfx_latch_widescreen_frame(SuperFx *fx);

#endif

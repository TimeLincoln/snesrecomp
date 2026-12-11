/*
 * Nintendo GSU / Super FX LLE core.
 *
 * The instruction semantics and pixel/cache behavior were independently
 * adapted from the ISC-licensed ares implementation (ares team, Near et al),
 * commit 449b93716fb162632de2fd43bf2eba2064fa43f2.  This file is a C model
 * integrated with snesrecomp's cart bus and master-clock scheduler; it does
 * not include ares framework code.
 */
#include "superfx.h"
#include "chip_wait.h"
#include "saveload.h"
#include "announce.h"
static uint64_t superfx_now(const SuperFx *f);
static void sfx_armed_step(SuperFx *f, unsigned kind, unsigned clocks);
void superfx_set_link(SuperFx *f, struct AnnounceChannel *link) { if (f) f->link = link; }
#include "timing_ref.h"
#include "behavior_variant.h"
#include "shapes/gsu_cost.h"
#include <stddef.h>

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef SNESRECOMP_SUPERFX_IDLE_NATIVE
#define SNESRECOMP_SUPERFX_IDLE_NATIVE 0
#endif

enum { kSuperFxWsMaxExtra = 288, kSuperFxWsMaxWidth = 800 };

/* The trace ring (the debug server's last 256 GSU instructions) is written by the traced step only. Chosen once per
 * process: a debug-rings build, SNESRECOMP_CRASH_LOG=1 (the user switch), or superfx_set_trace(). */
static int s_sfx_trace = -1;
void superfx_set_trace(int on) { s_sfx_trace = on ? 1 : 0; }
int superfx_trace_enabled(void) { return s_sfx_trace > 0; }
static void sfx_trace_decide(void) {
#if defined(SNESRECOMP_TRACE) && SNESRECOMP_TRACE
  s_sfx_trace = 1;
#else
  const char *e = getenv("SNESRECOMP_CRASH_LOG");
  s_sfx_trace = e && e[0] && e[0] != '0' ? 1 : 0;
#endif
}

void superfx_saveload(SuperFx *fx, SaveLoadInfo *sli) {
  /* ROM/RAM pointers precede r; diagnostics and private presentation replay
   * follow irq_pending. Neither belongs to the emulated GSU state. */
  _Static_assert(offsetof(SuperFx, instruction_count) - offsetof(SuperFx, r) == 696,
                 "Super FX state layout changed: bump RTL_SAV_VERSION");
  /* pipeline_pc is not in the saved range. A save must not touch it (a run
   * that snapshots every frame for rewind has to execute exactly like one
   * that does not), so it is rebuilt only when the call actually replaced the
   * state -- i.e. a load. A running core's pipeline byte came from R15-1 in
   * straight-line code; an idle core's is the post-STOP NOP. */
  uint8_t before[696];
  memcpy(before, &fx->r, sizeof(before));
  sli->func(sli, &fx->r, 696);
  if (memcmp(before, &fx->r, sizeof(before)) != 0) {
    fx->pipeline_pc = (fx->sfr & (1u << 5))
        ? (((uint32_t)fx->pbr << 16) | (uint16_t)(fx->r[15].data - 1u))
        : UINT32_MAX;
    fx->redirect_pending = false;
  }
}

static void sfx_saveload_variant(SuperFx *fx, SaveLoadInfo *sli, bool present);
/* RTL v17: the instruction in progress (bsnes step granularity, see SuperFxFlight): its first state and the S-CPU accesses that landed in it,
 * after the block above. `present` = the file has it (older states: every instruction whole). Host-only parts are not saved. */
void superfx_saveload_flight(SuperFx *fx, SaveLoadInfo *sli, bool present) {
  if (present) sli->func(sli, &fx->flight.st, sizeof(fx->flight.st));
  else if (sli->loading) memset(&fx->flight.st, 0, sizeof(fx->flight.st));
  if (sli->loading) { fx->flight.armed = fx->flight.no_abort = fx->flight.in_wait = 0; fx->flight.skip = fx->flight.ord = fx->flight.in_next = 0; }
  sfx_saveload_variant(fx, sli, present);
}

typedef struct SuperFxPresentationReplay {
  SuperFx clone;
  uint8_t *ram;
  uint8_t bank;
  uint16_t address;
  bool active, pending;
  SuperFxReplayPrepare *prepare;
  SuperFxReplayComplete *complete;
  void *context;
} SuperFxPresentationReplay;

enum {
  SFR_Z = 1u << 1, SFR_CY = 1u << 2, SFR_S = 1u << 3,
  SFR_OV = 1u << 4, SFR_G = 1u << 5, SFR_R = 1u << 6,
  SFR_ALT1 = 1u << 8, SFR_ALT2 = 1u << 9, SFR_B = 1u << 12,
  SFR_IRQ = 1u << 15,
};

static bool bit(uint16_t v, unsigned b) { return (v >> b) & 1; }
static void flag(SuperFx *f, uint16_t m, bool v) {
  if (v) f->sfr |= m; else f->sfr &= (uint16_t)~m;
}
static uint16_t rv(SuperFx *f, unsigned n) { return f->r[n & 15].data; }
static void wr(SuperFx *f, unsigned n, uint32_t v) {
  f->r[n & 15].data = (uint16_t)v;
  f->r[n & 15].modified = true;
}
static uint16_t sr(SuperFx *f) { return rv(f, f->sreg); }
static void wd(SuperFx *f, uint32_t v) { wr(f, f->dreg, v); }
static unsigned alt(SuperFx *f) { return (f->sfr >> 8) & 3; }
static unsigned scmr_md(const SuperFx *f) { return f->scmr & 3; }
static unsigned scmr_ht(SuperFx *f) {
  return ((f->scmr >> 5) & 1) * 2 + ((f->scmr >> 2) & 1);
}
static bool scmr_ron(SuperFx *f) { return f->scmr & 0x10; }
static bool scmr_ran(SuperFx *f) { return f->scmr & 0x08; }

static void reset_prefix(SuperFx *f) {
  f->sfr &= (uint16_t)~(SFR_B | SFR_ALT1 | SFR_ALT2);
  f->sreg = f->dreg = 0;
}


static inline uint64_t sfx_clock(const SuperFx *f) { return f->time ? f->time->now(f->time->ctx) : f->master_clock; }
static void job_start(SuperFx *f);
static void job_stop(SuperFx *f);

/* Shape-table probe (off by default; with the macro undefined this expands to nothing and the object code is unchanged): the
 * core's every clock charge (superfx_core.inc step_clocks) and every Game Pak ROM/RAM access report to the generator
 * (shapes/superfx_shapes.c), which records the cycle list of an instruction. Observation only. */
#ifdef SNESRECOMP_SUPERFX_PROBE
extern void sfx_probe_step(SuperFx *f, unsigned clocks);
extern void sfx_probe_mem(SuperFx *f, uint32_t address, int write);
#define SFX_PROBE_STEP(f, n) sfx_probe_step((f), (n))
#define SFX_PROBE_MEM(f, a, w) sfx_probe_mem((f), (a), (w))
#else
#define SFX_PROBE_STEP(f, n) ((void)0)
#define SFX_PROBE_MEM(f, a, w) do { if ((f)->time) (f)->time->access((f)->time->ctx, (a), (w)); } while (0)
#endif
/* The length of a step of `kind`: the engine's cost table in the new core (f->time), else the old core's literal. A step is charged by sfx_debit: the owner in the new core, the credit here
 * in the old. */
#define SFX_L(f, kind, lit) ((f)->time ? (unsigned)(f)->time->len[(kind)][(f)->clsr & 1u] : (unsigned)(lit))
static inline void sfx_debit(SuperFx *f, unsigned kind, unsigned clocks) { if (f->time) f->time->step(f->time->ctx, kind, clocks); else f->clock_credit -= (int64_t)clocks; }

/* bsnes SuperFX::read/write (memory.cpp:3-8, 12-17, 21-26, 34-39): a ROM access waits, in steps of 6 clocks, while SCMR.RON is clear and a RAM access
 * while SCMR.RAN is clear. The wait is a stop of the instruction (sfx_gsu_wait, below); the cores that run an instruction whole (fpga, replays,
 * a credit that cannot run out) do not wait. */
#if BV_HAVE_BSNES
static void sfx_gsu_wait(SuperFx *f, unsigned need);
static void sfx_ram_journal(SuperFx *f, uint32_t index);
#endif
static void sfx_cache_touch(SuperFx *f);

static void flush_cache(SuperFx *f) { sfx_cache_touch(f); memset(f->cache_valid, 0, sizeof(f->cache_valid)); }
static uint8_t read_cache(SuperFx *f, uint16_t a) {
  return f->cache[(uint16_t)(a + f->cbr) & 511];
}
static void write_cache(SuperFx *f, uint16_t a, uint8_t v) {
  sfx_cache_touch(f);
  a = (uint16_t)(a + f->cbr) & 511;
  f->cache[a] = v;
  if ((a & 15) == 15) f->cache_valid[a >> 4] = true;
}

static unsigned bpp(SuperFx *f) {
  static const uint8_t k[4] = {2, 4, 4, 8};
  return k[scmr_md(f)];
}
static uint32_t pixel_character(SuperFx *f, uint8_t x, uint8_t y) {
  switch ((f->por & 0x10) ? 3 : scmr_ht(f)) {
    case 0: return ((x & 0xf8) << 1) + ((y & 0xf8) >> 3);
    case 1: return ((x & 0xf8) << 1) + ((x & 0xf8) >> 1) + ((y & 0xf8) >> 3);
    case 2: return ((x & 0xf8) << 1) + (x & 0xf8) + ((y & 0xf8) >> 3);
    default:return ((y & 0x80) << 2) + ((x & 0x80) << 1) +
                  ((y & 0x78) << 1) + ((x & 0x78) >> 3);
  }
}
static uint32_t pixel_address(SuperFx *f, uint8_t x, uint8_t y) {
  return 0x700000u + pixel_character(f, x, y) * (bpp(f) << 3) +
         ((uint32_t)f->scbr << 10) + ((y & 7) * 2);
}
static uint8_t color(SuperFx *f, uint8_t s) {
  if (f->por & 4) return (f->colr & 0xf0) | (s >> 4);
  if (f->por & 8) return (f->colr & 0xf0) | (s & 15);
  return s;
}
static bool plot_transparent(const SuperFx *f) {
  if (!(f->por & 1)) {
    if (scmr_md(f) == 3) {
      if ((f->por & 8) ? !(f->colr & 15) : !f->colr) return true;
    } else if (!(f->colr & 15)) return true;
  }
  return false;
}

static uint8_t plot_color(const SuperFx *f, uint16_t x, uint8_t y) {
  uint8_t c = f->colr;
  if ((f->por & 2) && scmr_md(f) != 3) {
    if ((x ^ y) & 1) c >>= 4;
    c &= 15;
  }
  return c;
}

static void enhanced_plot(SuperFx *f, uint16_t x, uint8_t y) {
  if (plot_transparent(f)) return;
  if (x < f->ws_width && y < f->ws_height) {
    const size_t offset = (size_t)y * f->ws_width + x;
    /* Preserve the native framebuffer's dither phase. The wider replay's
     * x=extra is the original viewport's x=0. */
    const uint8_t pixel = plot_color(f, (uint16_t)(x - f->ws_extra), y);
    f->ws_pixels[offset] = pixel;
    /* The PPU treats color index zero as transparent even when the GSU's POR
     * setting allowed PLOT to erase an older framebuffer pixel. */
    f->ws_valid[offset] = pixel != 0;
  }
}

static uint8_t enhanced_rpix(SuperFx *f, uint16_t x, uint8_t y) {
  return x < f->ws_width && y < f->ws_height
             ? f->ws_pixels[(size_t)y * f->ws_width + x]
             : 0;
}

static void set_sz(SuperFx *f, uint16_t v) {
  flag(f, SFR_S, v & 0x8000); flag(f, SFR_Z, v == 0);
}

struct SuperFxPcHookSlot {
  uint32_t pc24;
  SuperFxPcHook *hook;
  void *context;
};
/* ---- behavior variants (spec 6.2i, behavior_variant.h) ----
 * superfx_behavior_<variant>.inc holds the functions whose behavior differs between execution models (the mesence include overrides only what differs and includes the
 * bsnes one last, so the rest is inherited). Each variant's functions are compiled once, named by SFX_V (name_bsnes, name_mesence); the core (superfx_core.inc) is
 * compiled once per timing reference and per variant (superfx_core_names.inc), because it calls the variant's gsu_read / gsu_write. The ops table picks the variant when
 * the device is created, from the behavior axis (snes_behavior_ref); a pinned build compiles one variant and calls it directly. */
typedef struct SuperFxOps {
  const char *name;
  bool (*io_blocked)(const SuperFx *f, uint16_t a);
  void (*io_reg_write)(SuperFx *f, uint16_t a, uint8_t v);
  void (*io_sfr)(SuperFx *f, uint16_t a, uint8_t v);
  void (*io_scmr)(SuperFx *f, uint8_t v);
  uint8_t (*ram_busy_value)(uint8_t open);
  bool (*ram_busy_drops)(const SuperFx *f);
  bool (*wait_ok)(const SuperFx *f);
  void (*sync_loop)(SuperFx *f);
  void (*saveload)(SuperFx *f, struct SaveLoadInfo *sli, bool present);
} SuperFxOps;
#if BV_HAVE_BSNES && BV_HAVE_MESENCE
#define SFX_OP(f, n) ((f)->ops->n)
#elif BV_HAVE_MESENCE
#define SFX_OP(f, n) n##_mesence
#else
#define SFX_OP(f, n) n##_bsnes
#endif

#if defined(__GNUC__)
#define SFX_INLINE static inline __attribute__((always_inline))
#else
#define SFX_INLINE static inline
#endif
/* the behavior hooks (ops table entries): inlined where a pinned build calls them directly, outlined copies serve the table */
#define SFX_BEH SFX_INLINE
enum { kSuperFxLoopGuard = 2000000 };
static void update_rom_buffer(SuperFx *f);
static void finish_presentation_replay(SuperFx *f);
static void finish_widescreen_replay(SuperFx *f);
#if BV_HAVE_BSNES
static void run_due_replays(SuperFx *f);
static inline void sfx_run_bsnes(SuperFx *f, const bool hooked, const bool traced);
static void run_one_fpga(SuperFx *f);
static void run_one_plain_fpga(SuperFx *f);
static void run_one_traced_fpga(SuperFx *f);
#endif
#if BV_HAVE_MESENCE
static void step_clocks_bsnes_mes(SuperFx *f, unsigned kind, unsigned clocks);
static void step_clocks_fpga_mes(SuperFx *f, unsigned kind, unsigned clocks);
static void run_one_bsnes_mes(SuperFx *f);
static void run_one_plain_bsnes_mes(SuperFx *f);
static void run_one_traced_bsnes_mes(SuperFx *f);
static void run_one_fpga_mes(SuperFx *f);
static void run_one_plain_fpga_mes(SuperFx *f);
static void run_one_traced_fpga_mes(SuperFx *f);
#endif
#if BV_HAVE_BSNES
#define SFX_V(n) n##_bsnes
#include "superfx_behavior_bsnes.inc"
#undef SFX_V
static const SuperFxOps s_sfx_ops_bsnes = { "bsnes", io_blocked_bsnes, io_reg_write_bsnes, io_sfr_bsnes, io_scmr_bsnes, ram_busy_value_bsnes, ram_busy_drops_bsnes,
                                            wait_ok_bsnes, sync_loop_bsnes, saveload_bsnes };
#endif
#if BV_HAVE_MESENCE
#define SFX_V(n) n##_mesence
#include "superfx_behavior_mesence.inc"
#undef SFX_V
static const SuperFxOps s_sfx_ops_mesence = { "mesence", io_blocked_mesence, io_reg_write_mesence, io_sfr_mesence, io_scmr_mesence, ram_busy_value_mesence,
                                              ram_busy_drops_mesence, wait_ok_mesence, sync_loop_mesence, saveload_mesence };
#endif

/* What the active variant keeps beyond the common stream (superfx_saveload_flight, after the instruction in progress). */
static void sfx_saveload_variant(SuperFx *fx, SaveLoadInfo *sli, bool present) { SFX_OP(fx, saveload)(fx, sli, present); }

/* The variant the behavior axis names, chosen once at create (a pinned build has one: bv_note_pinned says so when the other is asked for). fpga behavior is the bsnes
 * variant with its own fpga branches. */
static const SuperFxOps *sfx_select_ops(void) {
  const SnesBehaviorRef want = snes_behavior_ref();
#if BV_HAVE_BSNES && BV_HAVE_MESENCE
  return want == SNES_BEHAVIOR_MESENCE ? &s_sfx_ops_mesence : &s_sfx_ops_bsnes;
#elif BV_HAVE_MESENCE
  bv_note_pinned("superfx", want);
  return &s_sfx_ops_mesence;
#else
  bv_note_pinned("superfx", want);
  return &s_sfx_ops_bsnes;
#endif
}

/* The core below exists once per timing reference and behavior variant, see superfx_core.inc and superfx_core_names.inc. */
#if BV_HAVE_BSNES
#define SFX_V(n) n##_bsnes
#define SFX_FPGA 0
#define SFX_T bsnes
#define SFX_BS
#include "superfx_core_names.inc"
#include "superfx_core.inc"
#include "superfx_core_unnames.inc"
#undef SFX_BS
#undef SFX_T
#undef SFX_FPGA
#define SFX_FPGA 1
#define SFX_T fpga
#define SFX_BS
#include "superfx_core_names.inc"
#include "superfx_core.inc"
#include "superfx_core_unnames.inc"
#undef SFX_BS
#undef SFX_T
#undef SFX_FPGA
#undef SFX_V
#endif
#if BV_HAVE_MESENCE
#define SFX_V(n) n##_mesence
#define SFX_FPGA 0
#define SFX_T bsnes
#define SFX_BS _mes
#include "superfx_core_names.inc"
#include "superfx_core.inc"
#include "superfx_core_unnames.inc"
#undef SFX_BS
#undef SFX_T
#undef SFX_FPGA
#define SFX_FPGA 1
#define SFX_T fpga
#define SFX_BS _mes
#include "superfx_core_names.inc"
#include "superfx_core.inc"
#include "superfx_core_unnames.inc"
#undef SFX_BS
#undef SFX_T
#undef SFX_FPGA
#undef SFX_V
#endif


/* Mode dispatch for the callers that are not hot: the per-instruction loop in superfx_sync picks the
 * variant once per call. */
#if BV_HAVE_BSNES && BV_HAVE_MESENCE
#define SFX_ISMES(f) ((f)->mesence)
#elif BV_HAVE_MESENCE
#define SFX_ISMES(f) 1
#endif
static inline void step_clocks(SuperFx *f, unsigned kind, unsigned clocks) {
#if BV_HAVE_MESENCE
  if (SFX_ISMES(f)) { if (f->fpga) step_clocks_fpga_mes(f, kind, clocks); else step_clocks_bsnes_mes(f, kind, clocks); return; }
#endif
#if BV_HAVE_BSNES
  if (f->fpga) step_clocks_fpga(f, kind, clocks); else step_clocks_bsnes(f, kind, clocks);
#endif
}
static void run_one(SuperFx *f) {
#if BV_HAVE_MESENCE
  if (SFX_ISMES(f)) { if (f->fpga) run_one_fpga_mes(f); else run_one_bsnes_mes(f); return; }
#endif
#if BV_HAVE_BSNES
  if (f->fpga) run_one_fpga(f); else run_one_bsnes(f);
#endif
}
static void flush_pixel(SuperFx *f, SuperFxPixelCache *p) {
#if BV_HAVE_MESENCE
  if (SFX_ISMES(f)) { if (f->fpga) flush_pixel_fpga_mes(f, p); else flush_pixel_bsnes_mes(f, p); return; }
#endif
#if BV_HAVE_BSNES
  if (f->fpga) flush_pixel_fpga(f, p); else flush_pixel_bsnes(f, p);
#endif
}
static void update_rom_buffer(SuperFx *f) {
#if BV_HAVE_MESENCE
  if (SFX_ISMES(f)) { if (f->fpga) update_rom_buffer_fpga_mes(f); else update_rom_buffer_bsnes_mes(f); return; }
#endif
#if BV_HAVE_BSNES
  if (f->fpga) update_rom_buffer_fpga(f); else update_rom_buffer_bsnes(f);
#endif
}


/* ---- bsnes step granularity (see SuperFxFlight in superfx.h) ---- */
enum { kInIoWrite = 1, kInIrqClear = 2, kInRamWrite = 3 };
_Static_assert(offsetof(SuperFx, cache) - offsetof(SuperFx, r) <= kSuperFxS0Bytes, "Super FX flight snapshot too small");
#if BV_HAVE_BSNES
enum { kSfxSnapCredit = 512 };   /* an instruction is shorter than this many clocks unless it waits for RON/RAN: with this much credit it cannot be stopped */

static void sfx_ram_journal(SuperFx *f, uint32_t index) {
  SuperFxFlight *fl = &f->flight;
  if (!fl->armed && !fl->st.active) return;
  if (fl->st.nramlog >= (unsigned)kSuperFxFlightRamLog) { fl->no_abort = 1; return; }   /* cannot be undone: this run goes to the instruction's end */
  fl->st.ramlog[fl->st.nramlog++] = (SuperFxFlightRam){ index, f->ram[index], {0, 0, 0} };
}
static void sfx_cache_touch(SuperFx *f) {
  SuperFxFlight *fl = &f->flight;
  if ((!fl->armed && !fl->st.active) || fl->st.cache_saved) return;
  memcpy(fl->st.cache0, f->cache, sizeof f->cache); memcpy(fl->st.valid0, f->cache_valid, sizeof f->cache_valid);
  fl->st.cache_saved = 1;
}
static void sfx_gsu_wait(SuperFx *f, unsigned need) {
  SuperFxFlight *fl = &f->flight;
  if (f->fpga || !fl->armed) return;
  fl->in_wait = 1; fl->wait_need = (uint8_t)need;
  while (!(f->scmr & need)) {
    if (fl->no_abort) break;
    step_clocks_bsnes(f, SFX_K_WAIT_RES, SFX_L(f, SFX_K_WAIT_RES, 6));
  }
  fl->in_wait = 0;
}
/* The step charge of an instruction on a credit that can run out: the steps already done by an earlier pass are not charged again; the S-CPU's
 * accesses that landed after a step are applied after it; when the credit is spent the instruction stops (bsnes: step() yields to the S-CPU). */
static void sfx_apply_input(SuperFx *f, const SuperFxFlightInput *in);
static void sfx_armed_step(SuperFx *f, unsigned kind, unsigned clocks) {
  SuperFxFlight *fl = &f->flight;
  const uint32_t o = ++fl->ord;
  const bool replaying = fl->skip != 0;
  if (replaying) fl->skip--; else sfx_debit(f, kind, clocks);
  while (fl->in_next < fl->st.ninputs && fl->st.in[fl->in_next].ord <= o) sfx_apply_input(f, &fl->st.in[fl->in_next++]);
  if (!replaying && f->clock_credit <= 0 && !fl->no_abort) { fl->st.k = o; longjmp(*fl->jb, 1); }
}

static void sfx_flight_snapshot(SuperFx *f, uint8_t op) {
  SuperFxFlightState *st = &f->flight.st;
  memcpy(st->s0, &f->r, offsetof(SuperFx, cache) - offsetof(SuperFx, r));
  memcpy(st->pixel0, f->pixel, sizeof f->pixel);
  st->pipeline_pc0 = f->pipeline_pc; st->irq0 = f->irq_pending;
  st->active = 1; st->waiting = 0; st->op = op; st->cache_saved = 0; st->k = 0; st->ninputs = st->nramlog = 0;
}
static void sfx_flight_rollback(SuperFx *f) {
  SuperFxFlightState *st = &f->flight.st;
  for (unsigned i = st->nramlog; i-- > 0;) f->ram[st->ramlog[i].index] = st->ramlog[i].old;
  st->nramlog = 0;
  if (st->cache_saved) { memcpy(f->cache, st->cache0, sizeof f->cache); memcpy(f->cache_valid, st->valid0, sizeof f->cache_valid); }
  memcpy(&f->r, st->s0, offsetof(SuperFx, cache) - offsetof(SuperFx, r));
  memcpy(f->pixel, st->pixel0, sizeof f->pixel);
  f->pipeline_pc = st->pipeline_pc0; f->irq_pending = st->irq0;
}
/* Run (or run again, past `skip` steps) the instruction body until it ends or stops. */
static void sfx_flight_run(SuperFx *f) {
  SuperFxFlight *fl = &f->flight;
  fl->armed = 1; fl->in_wait = 0; fl->in_next = 0; fl->ord = 0;
  jmp_buf jb;
  fl->jb = &jb;
  if (setjmp(jb) == 0) {
    run_body_bsnes(f, fl->st.op);
    fl->armed = 0; fl->st.active = 0; fl->st.waiting = 0;
  } else {
    fl->armed = 0; fl->st.waiting = fl->in_wait; fl->st.wait_need = fl->wait_need; fl->in_wait = 0;
  }
  fl->jb = NULL;
}
static void sfx_flight_resume(SuperFx *f) {
  SuperFxFlight *fl = &f->flight;
  if (fl->st.waiting && !(f->scmr & fl->st.wait_need)) {   /* still waiting for the S-CPU: the credit is spent in steps of 6 */
    const int64_t n = (f->clock_credit + 5) / 6;
    if (n > 0) { sfx_debit(f, SFX_K_WAIT_RES, 6u * (unsigned)n); fl->st.k += (uint32_t)n; }
    return;
  }
  sfx_flight_rollback(f);
  fl->skip = fl->st.k;
  sfx_flight_run(f);
}
/* Run the instruction on to its end whatever the credit (a trace of S-CPU accesses too long to keep, a save state, ...). */
static void sfx_flight_finish(SuperFx *f) {
  SuperFxFlight *fl = &f->flight;
  if (!fl->st.active) return;
  fl->no_abort = 1;
  sfx_flight_rollback(f);
  fl->skip = fl->st.k;
  sfx_flight_run(f);
  fl->no_abort = 0;
}
static void sfx_run_armed(SuperFx *f, const bool hooked, const bool traced) {
  uint8_t op;
  if (!run_begin_bsnes(f, hooked, traced, &op)) return;
  SuperFxFlight *fl = &f->flight;
  sfx_flight_snapshot(f, op);
  fl->skip = 0; fl->no_abort = 0;
  sfx_flight_run(f);
}
/* The decode-ahead (SuperFxTime.decode): the step list of the instruction about to start, named before it runs. The leaf's own code is the decode: the instruction runs once on the
 * state of the flight snapshot (registers, buffers, cache, pixel caches, the RAM bytes it writes: all journaled) with a recorder for the time, and the state is rolled back. No
 * announcement leaves it (the link is off), no hook runs, nothing is charged. -1: not predictable (the S-CPU owns a resource the instruction would wait for, or a title hook runs). */
typedef struct { SfxStepPred *out; unsigned n, max; } SfxDryRec;
static void sfx_dry_step(void *ctx, unsigned kind, unsigned clocks) { SfxDryRec *r = ctx; if (r->n < r->max) { r->out[r->n].kind = (uint8_t)kind; r->out[r->n].clocks = (uint16_t)clocks; } r->n++; }
static void sfx_dry_access(void *ctx, uint32_t addr, int write) { (void)ctx; (void)addr; (void)write; }
static void sfx_dry_insn(void *ctx, int phase) { (void)ctx; (void)phase; }
static uint64_t sfx_dry_now(void *ctx) { (void)ctx; return 0; }
static int sfx_decode_steps(SuperFx *f, SfxStepPred *out, unsigned max) {
  if (!(f->sfr & SFR_G)) { out[0].kind = SFX_K_IDLE; out[0].clocks = (uint16_t)SFX_L(f, SFX_K_IDLE, 6); return 1; }
  if ((f->scmr & 0x18) != 0x18 || f->pc_hook_count || f->flight.st.active) return -1;
  SfxDryRec rec = { out, 0, max };
  const SuperFxTime *saved = f->time;
  SuperFxTime dry = *saved;
  dry.ctx = &rec; dry.step = sfx_dry_step; dry.access = sfx_dry_access; dry.insn = sfx_dry_insn; dry.now = sfx_dry_now; dry.decode = NULL;
  struct AnnounceChannel *const link = f->link; const uint64_t ic = f->instruction_count; const int64_t cc = f->clock_credit;
  f->time = &dry; f->link = NULL;
  sfx_flight_snapshot(f, 0);
  uint8_t op;
  if (run_begin_bsnes(f, false, false, &op)) run_body_bsnes(f, op);
  sfx_flight_rollback(f);
  f->flight.st.active = 0; f->flight.st.nramlog = 0;
  f->time = saved; f->link = link; f->instruction_count = ic; f->clock_credit = cc;
  return rec.n > max ? -1 : (int)rec.n;
}
int superfx_nc_perturbed(const SuperFx *f) {
#if BV_HAVE_BSNES
  return !f->fpga && f->flight.st.active && f->flight.st.ninputs != 0;
#else
  (void)f; return 0;
#endif
}
/* One step of the sync loop for the bsnes timing reference: an instruction, the rest of the one in progress, or an idle quantum. */
static inline void sfx_run_bsnes(SuperFx *f, const bool hooked, const bool traced) {
  if (f->flight.st.active) { sfx_flight_resume(f); return; }
  if (f->time && f->time->decode && !f->mesence) { SfxStepPred p[SFX_PRED_MAX]; const int n = sfx_decode_steps(f, p, SFX_PRED_MAX); f->time->decode(f->time->ctx, p, n); }
  if (!(f->sfr & SFR_G)) { step_clocks_bsnes(f, SFX_K_IDLE, SFX_L(f, SFX_K_IDLE, 6)); return; }
  if (f->clock_credit >= kSfxSnapCredit && (f->scmr & 0x18) == 0x18) {
    if (traced) run_one_traced_bsnes(f); else if (hooked) run_one_bsnes(f); else run_one_plain_bsnes(f);
    return;
  }
  sfx_run_armed(f, hooked, traced);
}
#else
/* A build without the bsnes behavior variant has no instruction in flight: the step-resumable path (audit D4) is bsnes'. */
static void sfx_cache_touch(SuperFx *f) { (void)f; }
static void sfx_armed_step(SuperFx *f, unsigned kind, unsigned clocks) { (void)f; (void)kind; (void)clocks; }
#endif
#ifdef SNESRECOMP_SUPERFX_PROBE
/* The probe runs exactly one instruction on a credit of its own (the shape generator, shapes/superfx_shapes.c). */
void sfx_probe_one(SuperFx *f) { run_one(f); }
#endif

#if BV_HAVE_BSNES
/* A write of the S-CPU to the register state, and the other things the S-CPU does to the GSU (a read of $3031 clears the IRQ flag, a write of RAM),
 * are applied to the instruction in progress at the step it stopped at and logged, so that the instruction can be run again to the same state. */
static void io_write_state(SuperFx *f, uint16_t a, uint8_t v);
static void sfx_apply_input(SuperFx *f, const SuperFxFlightInput *in) {
  switch (in->kind) {
  case kInIoWrite: io_write_state(f, in->addr, in->value); break;
  case kInIrqClear: f->sfr &= (uint16_t)~SFR_IRQ; f->irq_pending = false; break;
  default: { const uint32_t i = in->addr & f->ram_mask; sfx_ram_journal(f, i); f->ram[i] = in->value; } break;
  }
}
static void sfx_cpu_input(SuperFx *f, unsigned kind, uint32_t addr, uint8_t value) {
  SuperFxFlight *fl = &f->flight;
  SuperFxFlightInput in = { fl->st.k, addr, (uint8_t)kind, value, {0, 0} };
  if (fl->st.ninputs >= (unsigned)kSuperFxFlightInputs || fl->st.nramlog + 1u >= (unsigned)kSuperFxFlightRamLog) {
    if (!fl->st.waiting) sfx_flight_finish(f);   /* more accesses than the log holds: the instruction ends first */
    else { sfx_apply_input(f, &in); return; }     /* waiting for the S-CPU: applied, not logged */
    sfx_apply_input(f, &in);
    return;
  }
  fl->st.in[fl->st.ninputs++] = in;
  sfx_apply_input(f, &in);
}
static inline bool sfx_in_flight(const SuperFx *f) { return !f->fpga && f->flight.st.active; }
#else
static void sfx_cpu_input(SuperFx *f, unsigned kind, uint32_t addr, uint8_t value) { (void)f; (void)kind; (void)addr; (void)value; }
static inline bool sfx_in_flight(const SuperFx *f) { (void)f; return false; }
#endif

bool superfx_set_pc_hook(SuperFx *f, uint32_t pc24, SuperFxPcHook *hook,
                         void *context) {
  if (!f) return false;
  pc24 &= 0xFFFFFFu;
  for (unsigned i = 0; i < f->pc_hook_count; i++) {
    if (f->pc_hooks[i].pc24 != pc24) continue;
    if (hook) {
      f->pc_hooks[i].hook = hook;
      f->pc_hooks[i].context = context;
    } else {
      f->pc_hooks[i] = f->pc_hooks[--f->pc_hook_count];
    }
    return true;
  }
  if (!hook) return true;
  if (f->pc_hook_count == f->pc_hook_cap) {
    unsigned cap = f->pc_hook_cap ? f->pc_hook_cap * 2u : 8u;
    struct SuperFxPcHookSlot *grown =
        realloc(f->pc_hooks, cap * sizeof(*grown));
    if (!grown) return false;
    f->pc_hooks = grown;
    f->pc_hook_cap = (uint16_t)cap;
  }
  f->pc_hooks[f->pc_hook_count++] =
      (struct SuperFxPcHookSlot){pc24, hook, context};
  return true;
}

void superfx_clear_pc_hooks(SuperFx *f) { if (f) f->pc_hook_count = 0; }
uint8_t superfx_ram_peek(const SuperFx *f, uint16_t address) {
  /* A GSU store completes a few clocks after the instruction that issued it
   * (write_ram_buffer); until then it lives in ramar/ramdr, and fx->ram still
   * holds the old byte. Only the most recent store can be pending. */
  if (f->ramcl && !f->fpga && f->ramar == address) return f->ramdr;
  uint32_t a = ((uint32_t)(f->rambr & 1) << 16) | address;
  return f->ram[a & f->ram_mask];
}
uint16_t superfx_reg(const SuperFx *f, unsigned n) { return f->r[n & 15].data; }
void superfx_set_reg(SuperFx *f, unsigned n, uint16_t value) {
  f->r[n & 15].data = value;
  if ((n & 15) == 14) update_rom_buffer(f);
}
void superfx_hook_redirect(SuperFx *f, uint16_t address) {
  f->redirect_pending = true;
  f->redirect_pc = address;
}
/* The GSU bus read of the active behavior variant, for the callers outside the core. */
static uint8_t sfx_gsu_read_active(SuperFx *f, uint32_t a) {
#if BV_HAVE_MESENCE
  if (SFX_ISMES(f)) return gsu_read_mesence(f, a);
#endif
#if BV_HAVE_BSNES
  return gsu_read_bsnes(f, a);
#endif
}
static bool render_widescreen_frame(SuperFx *f) {
  if (f->enhancement_mode !=
      kSuperFxEnhancement_WidescreenLinearProjection)
    return false;
  SuperFx clone;
  uint8_t *work_ram = (uint8_t *)malloc(f->ram_size);
  if (!work_ram) return false;

  memcpy(&clone, f->ws_task_state, sizeof(clone));
  memcpy(work_ram, f->ws_task_ram, f->ram_size);
  clone.ram = work_ram;
  clone.ws_pixels = f->ws_pixels;
  clone.ws_valid = f->ws_valid;
  clone.ws_width = f->ws_width;
  clone.ws_height = f->ws_height;
  clone.ws_extra = f->ws_extra;
  clone.ws_saved_center_x = f->ws_saved_center_x;
  clone.ws_saved_max_x = f->ws_saved_max_x;
  clone.ws_render_active = false;
  clone.ws_replay_pending = false;
  clone.ws_replay_mode = true;
  clone.pc_hook_count = 0;   /* a replay never runs title policy */
  for (unsigned i = 0; i < clone.ws_replay_zero_word_count; i++) {
    const unsigned address = clone.ws_replay_zero_words[i];
    if (address + 1u < clone.ram_size) {
      clone.ram[address] = 0;
      clone.ram[address + 1u] = 0;
    }
  }

  /* Materialize any pixels still in the task snapshot's two hardware caches
   * before using its framebuffer as the RPIX seed for the wider replay. */
  flush_pixel(&clone, &clone.pixel[1]);
  flush_pixel(&clone, &clone.pixel[0]);

  /* Seed the native picture at its matching location in the wide coordinate
   * system. It is intentionally not marked valid: only pixels actually
   * plotted by this replay may be composited into the new side columns. */
  const unsigned native_width = (unsigned)f->ws_saved_max_x + 1u;
  for (unsigned y = 0; y < f->ws_height; y++) {
    for (unsigned native_x = 0; native_x < native_width; native_x++) {
      const uint32_t a =
          pixel_address(&clone, (uint8_t)native_x, (uint8_t)y);
      const unsigned bit_index = (native_x & 7) ^ 7;
      uint8_t pixel = 0;
      for (unsigned n = 0; n < bpp(&clone); n++) {
        const uint32_t plane = ((n >> 1) << 4) + (n & 1);
        pixel |= ((sfx_gsu_read_active(&clone, a + plane) >> bit_index) & 1) << n;
      }
      f->ws_pixels[(size_t)y * f->ws_width + f->ws_extra + native_x] =
          pixel;
    }
  }

  /* One coherent camera spans the native framebuffer plus both margins.
   * Camera-bound objects therefore remain centered, while the game's own
   * polygon clipper receives the true output bounds instead of two shifted
   * 224-pixel substitutes. PLOT and RPIX use the linear host surface above,
   * avoiding the hardware framebuffer's 8-bit X/tile addressing limit. */
  const uint16_t center =
      (uint16_t)(f->ws_saved_center_x + f->ws_extra);
  const uint16_t max_x =
      (uint16_t)(f->ws_saved_max_x + 2u * f->ws_extra);
  clone.ram[f->ws_center_ram] = (uint8_t)center;
  clone.ram[f->ws_center_ram + 1] = (uint8_t)(center >> 8);
  clone.ram[f->ws_max_ram] = (uint8_t)max_x;
  clone.ram[f->ws_max_ram + 1] = (uint8_t)(max_x >> 8);

  unsigned guard = 0;
  while ((clone.sfr & SFR_G) && guard++ < 20000000)
    run_one(&clone);
  bool complete = !(clone.sfr & SFR_G);
  if (!complete)
    fprintf(stderr, "[superfx] widescreen replay exceeded guard\n");

  free(work_ram);
  return complete;
}

bool superfx_replay_snapshot(const SuperFx *source, uint8_t *private_ram,
                             SuperFx *result) {
  return superfx_replay_snapshot_with_hooks(source, private_ram, result, NULL, 0);
}

bool superfx_replay_snapshot_with_hooks(const SuperFx *source,
                                        uint8_t *private_ram, SuperFx *result,
                                        const SuperFxReplayPcHook *hooks,
                                        unsigned hook_count) {
  if (!source || !private_ram || !result || source == result ||
      private_ram == source->ram ||
      (hook_count && !hooks) || hook_count > UINT16_MAX ||
      source->enhancement_mode != kSuperFxEnhancement_PresentationReplay)
    return false;
  struct SuperFxPcHookSlot *private_hooks = NULL;
  if (hook_count) {
    private_hooks = malloc(hook_count * sizeof(*private_hooks));
    if (!private_hooks) return false;
    for (unsigned i = 0; i < hook_count; ++i) {
      if (!hooks[i].hook) { free(private_hooks); return false; }
      private_hooks[i] = (struct SuperFxPcHookSlot){
          hooks[i].pc24 & 0xFFFFFFu, hooks[i].hook, hooks[i].context};
    }
  }
  *result = *source;
  result->ram = private_ram;
  result->presentation = NULL;
  result->enhancement_mode = kSuperFxEnhancement_None;
  result->ws_render_active = result->ws_replay_pending = result->ws_replay_mode = false;
  result->pc_hooks = private_hooks;
  result->pc_hook_count = result->pc_hook_cap = (uint16_t)hook_count;
  result->redirect_pending = false;
  unsigned guard = 0;
  while ((result->sfr & SFR_G) && guard++ < 20000000)
    run_one(result);
  free(result->pc_hooks);
  result->pc_hooks = NULL;
  result->pc_hook_count = result->pc_hook_cap = 0;
  return !(result->sfr & SFR_G);
}

static void finish_presentation_replay(SuperFx *f) {
  SuperFxPresentationReplay *p = f->presentation;
  p->pending = false;
  unsigned guard = 0;
  while ((p->clone.sfr & SFR_G) && guard++ < 20000000)
    run_one(&p->clone);
  if (p->complete)
    p->complete(p->context, (p->clone.sfr & SFR_G) ? NULL : &p->clone);
}

bool superfx_set_presentation_replay(SuperFx *f, uint8_t bank,
                                     uint16_t address,
                                     SuperFxReplayPrepare *prepare,
                                     SuperFxReplayComplete *complete,
                                     void *context) {
  if (!f || f->enhancement_mode != kSuperFxEnhancement_PresentationReplay)
    return false;
  if (!f->presentation) {
    SuperFxPresentationReplay *p = calloc(1, sizeof(*p));
    if (!p) return false;
    p->ram = malloc(f->ram_size);
    if (!p->ram) { free(p); return false; }
    f->presentation = p;
  }
  SuperFxPresentationReplay *p = f->presentation;
  if (p->bank != bank || p->address != address || p->prepare != prepare ||
      p->complete != complete || p->context != context)
    p->active = p->pending = false;
  p->bank = bank; p->address = address;
  p->prepare = prepare; p->complete = complete; p->context = context;
  return true;
}

static void finish_widescreen_replay(SuperFx *f) {
  f->ws_replay_pending = false;
  memset(f->ws_pixels, 0, (size_t)kSuperFxWsMaxWidth * 192);
  memset(f->ws_valid, 0, (size_t)kSuperFxWsMaxWidth * 192);
  f->ws_pending_ready = render_widescreen_frame(f);
}

static unsigned s_default_overclock = 100;

SuperFx *superfx_create(uint8_t *rom, uint32_t rom_size, uint8_t *ram, uint32_t ram_size) {
  SuperFx *f=(SuperFx*)calloc(1,sizeof(*f)); if(!f) return NULL;
  if (s_sfx_trace < 0) sfx_trace_decide();
  f->rom=rom; f->rom_size=rom_size; f->rom_mask=rom_size-1;
  f->ram=ram; f->ram_size=ram_size; f->ram_mask=ram_size-1;
  f->fpga = snes_timing_ref() == SNES_TIMING_REF_FPGA;
  f->ops = sfx_select_ops();
  f->mesence = BV_HAVE_MESENCE && (!BV_HAVE_BSNES || snes_behavior_ref() == SNES_BEHAVIOR_MESENCE);
  f->oc_pct = (uint16_t)s_default_overclock;
  superfx_reset(f); return f;
}
unsigned superfx_clamp_overclock(long pct) {
  if (pct < (long)SUPERFX_OVERCLOCK_MIN) return SUPERFX_OVERCLOCK_MIN;
  if (pct > (long)SUPERFX_OVERCLOCK_MAX) return SUPERFX_OVERCLOCK_MAX;
  return (unsigned)pct;
}
void superfx_set_default_overclock(unsigned pct) { s_default_overclock = superfx_clamp_overclock((long)pct); }
void superfx_set_overclock(SuperFx *f, unsigned pct) {
  if (!f) return;
  f->oc_pct = (uint16_t)superfx_clamp_overclock((long)pct);
  f->oc_frac = 0;
}
unsigned superfx_overclock_for_run(unsigned requested, bool *refused) {
  static const char *const kEnv[] = {"SNESRECOMP_INPUT_CLOCK", "SNESRECOMP_STATE_SAVE", "SNESRECOMP_RAM_SAVE",
                                     "SNESRECOMP_TIER2", "SNESRECOMP_TIER2_CAPTURE", "SNESRECOMP_TIER2_MANIFEST",
                                     "SNESRECOMP_TIER2_JOURNAL"};
  if (refused) *refused = false;
  requested = superfx_clamp_overclock((long)requested);
  if (requested == 100u) return 100u;
  /* Measurement runs (drawn fps, logic rate) need the deterministic input clock and RAM dumps; they opt in
   * explicitly, so the TAS / tier tools (which never set this) stay refused. */
  { const char *m = getenv("SNESRECOMP_OVERCLOCK_MEASURE"); if (m && *m == '1') return requested; }
  for (size_t i = 0; i < sizeof(kEnv) / sizeof(kEnv[0]); i++) {
    const char *v = getenv(kEnv[i]);
    if (v && *v) {
      fprintf(stderr, "\n*** SuperFXOverclock = %u%% REFUSED: %s is set (a TAS / tier verification run). Overclocking is not accurate; "
                      "running the Super FX at 100%% instead. ***\n\n", requested, kEnv[i]);
      if (refused) *refused = true;
      return 100u;
    }
  }
  return requested;
}
void superfx_destroy(SuperFx *f) {
  if (!f) return;
  free(f->ws_pixels);
  free(f->ws_valid);
  free(f->ws_present_pixels);
  free(f->ws_present_valid);
  free(f->ws_task_state);
  free(f->ws_task_ram);
  if (f->presentation) {
    free(f->presentation->ram);
    free(f->presentation);
  }
  free(f->pc_hooks);
  free(f);
}
void superfx_reset(SuperFx *f) {
  /* PC hooks are host policy, not GSU state: they survive a reset. */
  struct SuperFxPcHookSlot *pc_hooks = f->pc_hooks;
  uint16_t pc_hook_count = f->pc_hook_count, pc_hook_cap = f->pc_hook_cap;
  uint8_t *rom=f->rom,*ram=f->ram; uint32_t rs=f->rom_size,rm=f->ram_size;
  uint8_t *ws_pixels=f->ws_pixels,*ws_valid=f->ws_valid;
  uint8_t *ws_present_pixels=f->ws_present_pixels;
  uint8_t *ws_present_valid=f->ws_present_valid;
  void *ws_task_state=f->ws_task_state; uint8_t *ws_task_ram=f->ws_task_ram;
  SuperFxEnhancementMode enhancement_mode=f->enhancement_mode;
  SuperFxPresentationReplay *presentation=f->presentation;
  uint16_t ws_extra=f->ws_extra;
  const bool fpga=f->fpga; const uint16_t oc_pct=f->oc_pct; struct AnnounceChannel *link=f->link;   /* host wiring survives a reset */
  memset(f,0,offsetof(SuperFx,ops)); f->link=link; f->fpga=fpga; f->oc_pct=oc_pct; f->rom=rom;f->rom_size=rs;f->rom_mask=rs-1;f->ram=ram;f->ram_size=rm;f->ram_mask=rm-1;
  f->ws_pixels=ws_pixels;f->ws_valid=ws_valid;f->ws_task_state=ws_task_state;
  f->ws_present_pixels=ws_present_pixels;
  f->ws_present_valid=ws_present_valid;
  f->ws_task_ram=ws_task_ram;f->ws_extra=ws_extra;
  f->enhancement_mode=enhancement_mode;
  f->presentation=presentation;
  if (presentation) presentation->active=presentation->pending=false;
  f->vcr=4; f->pipeline=1; f->pixel[0].offset=f->pixel[1].offset=UINT16_MAX;
  f->pipeline_pc=UINT32_MAX;
  f->pc_hooks=pc_hooks; f->pc_hook_count=pc_hook_count; f->pc_hook_cap=pc_hook_cap;
}
bool superfx_is_running(const SuperFx *f) { return f && (f->sfr & SFR_G) != 0; }

/* The same state superfx_sync's idle path treats as having no observers
 * between quanta (stopped, no ROM/RAM access in flight, no replay work), and
 * no IRQ asserted. A running GSU owns ROM/RAM (SCMR RON/RAN), changes
 * registers, RAM and SFR, and raises the IRQ at STOP. */
uint64_t superfx_quiet_until(const SuperFx *f, uint64_t now) {
  if (!f) return UINT64_MAX;
  if ((f->sfr & SFR_G) || f->romcl || f->ramcl || f->irq_pending ||
      (f->presentation && f->presentation->pending) || f->ws_replay_pending)
    return now;
  return UINT64_MAX;
}

bool superfx_lazy_ok(const SuperFx *f) {
  return f && f->pc_hook_count == 0 &&
         f->enhancement_mode == kSuperFxEnhancement_None && !f->presentation;
}

/* STOP raises the line (instruction 0x00, only while the GSU runs) unless CFGR
 * masks it; CFGR changes only by an S-CPU write. */
bool superfx_irq_possible(const SuperFx *f) {
  if (!f) return false;
  if (f->cfgr & 0x80) return false;
  return (f->sfr & SFR_G) || f->romcl || f->ramcl ||
         (f->presentation && f->presentation->pending) || f->ws_replay_pending;
}

#define SUPERFX_JOB_CAP 4096u
static SuperFxJob s_jobs[SUPERFX_JOB_CAP];
static uint32_t s_job_head;   /* total jobs ever started */
static const SuperFx *s_job_owner;

static void job_start(SuperFx *f) {
  s_job_owner = f;
  SuperFxJob *j = &s_jobs[s_job_head++ & (SUPERFX_JOB_CAP - 1)];
  j->start_master = sfx_clock(f);
  j->stop_master = 0;
  j->pc24 = ((uint32_t)f->pbr << 16) | rv(f, 15);
}
/* The master clock the GSU is at inside a sync span: the span's end less the credit it has not spent (what job_stop records). */
static uint64_t superfx_now(const SuperFx *f) {
  if (f->time) return f->time->now(f->time->ctx);
  const int64_t c = f->clock_credit > 0 ? (f->oc_pct > 100 ? f->clock_credit * 100 / f->oc_pct : f->clock_credit) : 0;
  return f->master_clock - (uint64_t)c;
}
static void job_stop(SuperFx *f) {
  /* Private presentation clones execute STOP too. Only the core that began
   * the recorded job may finish it; a replay must not truncate its timing. */
  if (!s_job_head || s_job_owner != f) return;
  SuperFxJob *j = &s_jobs[(s_job_head - 1) & (SUPERFX_JOB_CAP - 1)];
  if (!j->stop_master)
    j->stop_master = f->time ? f->time->now(f->time->ctx) : f->master_clock - (uint64_t)(f->clock_credit > 0 ? (f->oc_pct > 100 ? f->clock_credit * 100 / f->oc_pct : f->clock_credit) : 0);
}
int superfx_job_log(SuperFxJob *out, int cap) {
  uint32_t n = s_job_head < SUPERFX_JOB_CAP ? s_job_head : SUPERFX_JOB_CAP;
  if (cap < 0) cap = 0;
  if (n > (uint32_t)cap) n = (uint32_t)cap;
  for (uint32_t i = 0; i < n; i++)
    out[i] = s_jobs[(s_job_head - n + i) & (SUPERFX_JOB_CAP - 1)];
  return (int)n;
}

/* The replays raised by the instruction the loop just left after, in the order the per-instruction tests ran them. */
#if BV_HAVE_BSNES
static void run_due_replays(SuperFx *f) {
  f->replay_due = 0;
  if (f->presentation && f->presentation->pending)
    finish_presentation_replay(f);
  if (f->ws_replay_pending)
    finish_widescreen_replay(f);
}
#endif

/* The new core's entry (core_gsu.c): the variant's loop over the budget the owner put in clock_credit (see SuperFxTime). */
void superfx_set_time(SuperFx *f, const SuperFxTime *t) { f->time = t; }
void superfx_nc_sync(SuperFx *f) { SFX_OP(f, sync_loop)(f); }
int superfx_nc_inflight(const SuperFx *f) {
#if BV_HAVE_BSNES
  if (!f->fpga && f->flight.st.active) return f->flight.st.waiting ? 2 : 1;
#endif
  (void)f;
  return 0;
}

void superfx_sync(SuperFx *f, uint64_t master) {
  if(!f) return;
  if(master < f->master_clock){ f->master_clock=master; f->clock_credit=0; return; }
  int64_t span = (int64_t)(master-f->master_clock);
  if (f->oc_pct > 100) {   /* overclocked: the GSU earns oc_pct/100 clocks per master clock (remainder carried) */
    uint64_t scaled = (uint64_t)span * f->oc_pct + f->oc_frac;
    span = (int64_t)(scaled / 100u); f->oc_frac = (uint16_t)(scaled % 100u);
  }
  f->clock_credit += span; f->master_clock=master;
  SFX_OP(f, sync_loop)(f);
}

/* ---- The signal wait (chip_wait.h): status byte $3030 bit 5 (SFR.G), stable until the GSU executes STOP ----
 * fpga: the GSU executes an instruction when it holds 6 clocks of credit, so a sync to t executes STOP iff t - position >= 6, position being
 * master_clock - clock_credit (the clock the previous instruction ended at). The hold runs the plain loop up to the instruction before STOP
 * (the next opcode, f->pipeline, is 0) and leaves the chip at that position with no credit: every later sync composes from there, and the
 * first read that sees G clear is the first one at or after position + 6.
 * bsnes: STOP clears G in the code after its own fetch step, which runs once the S-CPU's time is past the step's end (timing.cpp:17-18): the hold
 * leaves the chip at the end of the instruction before STOP and the first read that sees G clear is the first one after position + the clocks of
 * STOP's fetch (sfx_fetch_clocks). The hot loop is untouched: this is its own loop, entered only here. */
static const ChipWaitRange s_sfx_wait_ranges[] = { { 0x3030, 0x3031, 0x20u } };
static int sfx_wait_present(const void *chip) {
  const SuperFx *f = (const SuperFx *)chip;
  return f && (f->sfr & SFR_G) && superfx_lazy_ok(f) && f->oc_pct <= 100 && SFX_OP(f, wait_ok)(f);
}
#if BV_HAVE_BSNES
SFX_INLINE void hold_loop(SuperFx *f, const bool fpga) {
  if (fpga) {
    while (f->clock_credit >= 6 && f->pipeline != 0) run_one_plain_fpga(f);
    return;
  }
  while (f->clock_credit > 0 && (f->sfr & SFR_G) && (f->flight.st.active || f->pipeline != 0)) sfx_run_bsnes(f, false, false);
}
/* The clocks bsnes' readOpcode(R15) takes for the byte after the opcode about to run (memory.cpp:43-71), without running it. */
static unsigned sfx_fetch_clocks(const SuperFx *f) {
  const uint16_t off = (uint16_t)(rv((SuperFx *)f, 15) - f->cbr);
  const unsigned c = f->clsr ? 5 : 6;
  if (off < 512) return f->cache_valid[off >> 4] ? (f->clsr ? 1 : 2) : 16 * c;
  return (f->pbr <= 0x5f ? f->romcl : f->ramcl) + c;
}
static uint64_t sfx_wait_hold(void *chip, uint64_t from, uint64_t limit) {
  SuperFx *f = (SuperFx *)chip;
  if (!(f->sfr & SFR_G)) return from;   /* the GSU has stopped already: the change is behind the S-CPU */
  if (limit > f->master_clock) { f->clock_credit += (int64_t)(limit - f->master_clock); f->master_clock = limit; }
  if (f->fpga) {
    hold_loop(f, true);
    if (!(f->sfr & SFR_G) || f->pipeline != 0 || f->clock_credit < 6) return CW_NEVER;
    const uint64_t at = f->master_clock - (uint64_t)f->clock_credit;   /* where the instruction before STOP ended */
    f->master_clock = at; f->clock_credit = 0;
    return at + 6u;
  }
  hold_loop(f, false);
  if (!(f->sfr & SFR_G) || f->flight.st.active || f->pipeline != 0 || f->clock_credit <= 0) return CW_NEVER;
  const uint64_t at = f->master_clock - (uint64_t)f->clock_credit;     /* where the instruction before STOP ended */
  const uint64_t v = at + sfx_fetch_clocks(f) + 1u;                    /* G clears after the fetch step; a read after its end sees it */
  if (v > limit) return CW_NEVER;
  f->master_clock = at; f->clock_credit = 0;
  return v;
}
#else
/* wait_ok is false for the mesence variant: the hold is never asked for. */
static uint64_t sfx_wait_hold(void *chip, uint64_t from, uint64_t limit) { (void)chip; (void)from; (void)limit; return CW_NEVER; }
#endif
const ChipWaitHook superfx_wait_hook = { "gsu", s_sfx_wait_ranges, 1, sfx_wait_present, sfx_wait_hold };

uint8_t superfx_cpu_read_io(SuperFx *f, uint16_t a) {
  a=0x3000|(a&0x3ff);
  if(a>=0x3100) return read_cache(f,a-0x3100);
  if(a<=0x301f) return (uint8_t)(rv(f,(a>>1)&15)>>((a&1)*8));
  switch(a){
    case 0x3030:return (uint8_t)(f->sfr&0x9f7eu);   /* bsnes SFR::operator uint: data & 0x9f7e (io.cpp:15) */
    case 0x3031:{uint8_t v=(uint8_t)((f->sfr&0x9f7eu)>>8);
      if(sfx_in_flight(f)) sfx_cpu_input(f,kInIrqClear,0,0); else {f->sfr&=~SFR_IRQ;f->irq_pending=false;}
      if(f->link){announce_publish_level(f->link,ANN_DEV_SFX,ANN_IRQ,0u,sfx_clock(f));}
      return v;}
    case 0x3034:return f->pbr; case 0x3036:return f->rombr; case 0x303b:return f->vcr;
    case 0x303c:return f->rambr; case 0x303e:return (uint8_t)f->cbr; case 0x303f:return (uint8_t)(f->cbr>>8);
    default:return 0;
  }
}
/* The state effect of a write of the S-CPU to the GSU's registers (the part applied again when an instruction in progress is run again). What differs between the
 * behavior variants is in the ops table: which writes are taken, how a register byte and SFR are stored, what an SCMR write releases. */
static void io_write_state(SuperFx *f, uint16_t a, uint8_t v) {
  if(a>=0x3100){ if(!SFX_OP(f,io_blocked)(f,a)) write_cache(f,a-0x3100,v); return; }
  if(SFX_OP(f,io_blocked)(f,a))return;
  if(a<=0x301f){ SFX_OP(f,io_reg_write)(f,a,v); return; }
  switch(a){
    case 0x3030: case 0x3031: SFX_OP(f,io_sfr)(f,a,v); break;
    case 0x3033:f->bramr=v&1;break; case 0x3034:f->pbr=v&0x7f;flush_cache(f);break;
    case 0x3037:f->cfgr=v&0xa0;break; case 0x3038:f->scbr=v;break;
    case 0x3039:f->clsr=v&1;break; case 0x303a:SFX_OP(f,io_scmr)(f,v);break;
  }
}
void superfx_cpu_write_io(SuperFx *f, uint16_t a, uint8_t v) {
  a=0x3000|(a&0x3ff);
  if(SFX_OP(f,io_blocked)(f,a))return;
  if(sfx_in_flight(f)) sfx_cpu_input(f,kInIoWrite,a,v); else io_write_state(f,a,v);
  if(a==0x301f){
    job_start(f);
    SuperFxPresentationReplay *p = f->presentation;
    if (f->enhancement_mode == kSuperFxEnhancement_PresentationReplay && p &&
        p->prepare && p->bank == f->pbr && p->address == rv(f,15)) {
      p->clone = *f; p->clone.link = NULL;   /* a private clone never announces on the cartridge's link */
      memcpy(p->ram, f->ram, f->ram_size);
      p->clone.ram = p->ram;
      p->clone.presentation = NULL;
      p->clone.enhancement_mode = kSuperFxEnhancement_None;
      p->clone.ws_render_active = p->clone.ws_replay_pending = false;
      p->clone.ws_replay_mode = false;
      p->clone.pc_hook_count = 0;
      memset(&p->clone.flight, 0, sizeof p->clone.flight);
      p->active = p->prepare(p->context, f, p->ram);
      p->pending = false;
    }
    /* Snapshot the configured rendering task so presentation-only side
     * passes can replay it after the authoritative native pass. */
    if(f->enhancement_mode ==
           kSuperFxEnhancement_WidescreenLinearProjection &&
       f->ws_extra && f->pbr==f->ws_task_pbr &&
       rv(f,15)==f->ws_task_address && f->ws_pixels &&
       f->ws_task_state && f->ws_task_ram){
      f->ws_saved_center_x=f->ram[f->ws_center_ram]|
          ((uint16_t)f->ram[f->ws_center_ram+1]<<8);
      f->ws_saved_max_x=f->ram[f->ws_max_ram]|
          ((uint16_t)f->ram[f->ws_max_ram+1]<<8);
      unsigned base_width=(unsigned)f->ws_saved_max_x+1;
      unsigned width=base_width+2u*f->ws_extra;
      if(width<=kSuperFxWsMaxWidth &&
         f->ws_saved_center_x<=f->ws_saved_max_x){
        f->ws_width=(uint16_t)width;
        memcpy(f->ws_task_state,f,sizeof(*f));
        memcpy(f->ws_task_ram,f->ram,f->ram_size);
        /* Keep presenting the last completed wide frame while this native
         * task and its replay are in flight. */
        f->ws_render_active=true;
      }
    }
  }
}
uint8_t superfx_cpu_read_rom(SuperFx *f,uint32_t a,uint8_t open){
  (void)open;
  if((f->sfr&SFR_G)&&scmr_ron(f)){static const uint8_t v[16]={0,1,0,1,4,1,0,1,0,1,8,1,0,1,12,1};return v[a&15];}
  return f->rom[a&f->rom_mask];
}
uint8_t superfx_cpu_read_ram(SuperFx *f,uint32_t a,uint8_t open){return ((f->sfr&SFR_G)&&scmr_ran(f))?SFX_OP(f,ram_busy_value)(open):f->ram[a&f->ram_mask];}
void superfx_cpu_write_ram(SuperFx *f,uint32_t a,uint8_t v){
  if(SFX_OP(f,ram_busy_drops)(f))return;
  if(sfx_in_flight(f)) { sfx_cpu_input(f,kInRamWrite,a&f->ram_mask,v); return; }
  f->ram[a&f->ram_mask]=v;
}

void superfx_set_enhancement_mode(SuperFx *f,
                                  SuperFxEnhancementMode mode) {
  if (!f) return;
  if (mode != kSuperFxEnhancement_None &&
      mode != kSuperFxEnhancement_WidescreenLinearProjection &&
      mode != kSuperFxEnhancement_PresentationReplay)
    mode = kSuperFxEnhancement_None;
  if (f->enhancement_mode == mode)
    return;

  f->enhancement_mode = mode;
  if (f->presentation)
    f->presentation->active = f->presentation->pending = false;
  f->ws_extra = 0;
  f->ws_width = 0;
  f->ws_height = 0;
  f->ws_render_active = false;
  f->ws_replay_pending = false;
  f->ws_replay_mode = false;
  f->ws_frame_ready = false;
  f->ws_pending_ready = false;
  f->ws_replay_zero_word_count = 0;
}

SuperFxEnhancementMode superfx_get_enhancement_mode(const SuperFx *f) {
  return f ? f->enhancement_mode : kSuperFxEnhancement_None;
}

void superfx_set_widescreen(SuperFx *f, uint16_t extra, uint8_t task_pbr,
                            uint16_t task_address, uint16_t center_x_ram,
                            uint16_t max_x_ram, uint8_t height) {
  if (!f) return;
  if (f->enhancement_mode !=
      kSuperFxEnhancement_WidescreenLinearProjection) {
    f->ws_extra = 0;
    return;
  }
  if (extra > kSuperFxWsMaxExtra) extra = kSuperFxWsMaxExtra;
  /* The architectural framebuffer persists until the game replaces it, so
   * its presentation-only wide replay must persist as well. Clearing this
   * on every host frame made objects disappear whenever RenderObjects did
   * not finish a fresh task between two adjacent PPU draws. */
  if (!extra || extra != f->ws_extra) {
    f->ws_frame_ready = false;
    f->ws_pending_ready = false;
  }
  if (!extra) {
    f->ws_render_active = false;
    f->ws_replay_pending = false;
    f->ws_replay_mode = false;
  }
  f->ws_extra = extra;
  f->ws_task_pbr = task_pbr;
  f->ws_task_address = task_address;
  f->ws_center_ram = center_x_ram;
  f->ws_max_ram = max_x_ram;
  f->ws_height = height > 192 ? 192 : height;
  if (extra && !f->ws_pixels) {
    f->ws_pixels =
        (uint8_t *)calloc((size_t)kSuperFxWsMaxWidth * 192, 1);
    f->ws_valid =
        (uint8_t *)calloc((size_t)kSuperFxWsMaxWidth * 192, 1);
    f->ws_present_pixels =
        (uint8_t *)calloc((size_t)kSuperFxWsMaxWidth * 192, 1);
    f->ws_present_valid =
        (uint8_t *)calloc((size_t)kSuperFxWsMaxWidth * 192, 1);
    f->ws_task_state = calloc(1, sizeof(*f));
    f->ws_task_ram = (uint8_t *)malloc(f->ram_size);
    if (!f->ws_pixels || !f->ws_valid || !f->ws_present_pixels ||
        !f->ws_present_valid || !f->ws_task_state || !f->ws_task_ram) {
      free(f->ws_pixels); free(f->ws_valid);
      free(f->ws_present_pixels); free(f->ws_present_valid);
      free(f->ws_task_state); free(f->ws_task_ram);
      f->ws_pixels = f->ws_valid = NULL;
      f->ws_present_pixels = f->ws_present_valid = NULL;
      f->ws_task_state = NULL; f->ws_task_ram = NULL;
      f->ws_extra = 0;
    }
  }
}

void superfx_set_widescreen_replay_zero_words(SuperFx *f,
                                              const uint16_t *ram_offsets,
                                              unsigned count) {
  if (!f) return;
  if (f->enhancement_mode !=
      kSuperFxEnhancement_WidescreenLinearProjection)
    count = 0;
  if (!ram_offsets) count = 0;
  if (count > 8) count = 8;
  f->ws_replay_zero_word_count = (uint8_t)count;
  if (count && ram_offsets)
    memcpy(f->ws_replay_zero_words, ram_offsets,
           count * sizeof(f->ws_replay_zero_words[0]));
}

bool superfx_get_widescreen_frame(const SuperFx *f, const uint8_t **pixels,
                                  const uint8_t **valid, unsigned *width,
                                  unsigned *height) {
  if (!f ||
      f->enhancement_mode !=
          kSuperFxEnhancement_WidescreenLinearProjection ||
      !f->ws_frame_ready || !f->ws_present_pixels ||
      !f->ws_present_valid) return false;
  if (pixels) *pixels = f->ws_present_pixels;
  if (valid) *valid = f->ws_present_valid;
  if (width) *width = f->ws_width;
  if (height) *height = f->ws_height;
  return true;
}

void superfx_latch_widescreen_frame(SuperFx *f) {
  if (!f ||
      f->enhancement_mode !=
          kSuperFxEnhancement_WidescreenLinearProjection ||
      !f->ws_pending_ready) return;
  uint8_t *pixels = f->ws_present_pixels;
  uint8_t *valid = f->ws_present_valid;
  f->ws_present_pixels = f->ws_pixels;
  f->ws_present_valid = f->ws_valid;
  f->ws_pixels = pixels;
  f->ws_valid = valid;
  f->ws_pending_ready = false;
  f->ws_frame_ready = true;
}

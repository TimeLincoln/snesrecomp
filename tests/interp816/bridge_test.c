/*
 * interp_bridge Phase-1 contract harness (no game / no ROM).
 *
 * Proves the interp<->AOT bridge mechanics deterministically with fakes:
 *   - cpu_read8/cpu_write8  -> a flat RAM (the bus the bridge routes through);
 *   - cpu_dispatch_pc / cpu_dispatch_has_entry -> ONE known "compiled" entry
 *     whose fake body mutates A and pops its return frame (modelling a real
 *     AOT function's RTS: pop frame, dispatch-miss on return addr, S restored).
 *
 * Scenarios:
 *   S1: interp routine that JSRs into the compiled entry -> the bounce runs the
 *       compiled body, state syncs, stack stays balanced, resume at return addr.
 *   S2: pure interp routine (no call) -> exits balanced, no bounce.
 *   S3: interp routine that JSRs a NON-compiled target -> interpreted through,
 *       its RTS returns to caller level (no premature exit), final RTS exits.
 *   S13: runtime-call fallback executing M=0 PLA; RTL consumes its inner JSR
 *        and an outer JSL, propagating SKIP_1 to the compiled caller.
 *
 * Build/run: tests/interp816/run.sh (WSL gcc). Validation only.
 */
#if defined(__APPLE__) && !defined(_XOPEN_SOURCE)
#define _XOPEN_SOURCE 700
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <ucontext.h>
#endif
#include "debug_server.h"     /* SNESRECOMP_REVERSE_DEBUG */
#include "interp_bridge.h"   /* -> cpu_state.h (types, inline frame helpers) */
#include "cpu_plain_rom_read.h"
#ifndef SNESRECOMP_INTERP_FUSED_ROM_READ
#define SNESRECOMP_INTERP_FUSED_ROM_READ 0
#endif
#include "tier2_capture.h"
#include "snes.h"            /* Snes storage for the bridge's APU clock hook */
#include "sa1.h"             /* S-CPU cycle kinds (S34) */
#include "cpu_log.h"        /* CpuLogMark (S34d) */
#include "cx4.h"            /* S8p on a Cx4 cart */
#include "apu.h"
#include "sa1.h"
#include "interp816.h"
#include "snes_cycles.h"
#include "aot_cycle_shapes.h"
#include "bus_class.inc"   /* this fixture has no cpu_state.c: its own bus class table (cart.h) */

CpuState g_cpu;
void (*g_cpu_aot_master_credit_hook)(CpuState *cpu, uint64 clocks);
void (*g_cpu_aot_instruction_boundary_hook)(CpuState *cpu);
void (*g_cpu_aot_instruction_pc_hook)(CpuState *cpu, uint32_t pc24);
void (*g_cpu_aot_note_hook)(CpuState *cpu, unsigned kind, uint8_t bank, uint16_t addr);

/* This fixture supplies the CPU runtime surface itself. Keep the nullable
 * boundary relay identical to cpu_state.c so the real bridge callback still
 * runs, without linking the unrelated production bus/dispatcher. */
void cpu_aot_instruction_boundary(CpuState *cpu) {
    if (g_cpu_aot_instruction_boundary_hook)
        g_cpu_aot_instruction_boundary_hook(cpu);
}

/* cpu_state.c's boundary, with the pc hook first. */
void cpu_aot_instruction_boundary_at(CpuState *cpu, uint16_t pc16) {
    if (g_cpu_aot_instruction_pc_hook)
        g_cpu_aot_instruction_pc_hook(cpu, ((uint32_t)cpu->PB << 16) | pc16);
    cpu_aot_instruction_boundary(cpu);
}

/* cpu_state.c's edge of two compiled instructions: the refresh stall the clock owes, then the boundary (this
 * fixture's snes_refresh_charge is the one the real function reaches through common_rtl.c). */
extern void snes_refresh_charge(void);
uint32_t g_cpu_aot_edge_pc24;
uint64_t g_cpu_aot_edge_master, g_cpu_aot_edge_due;
extern uint64_t interp_bridge_edge_due(const CpuState *cpu);
void cpu_aot_edge_events(CpuState *cpu, uint16_t pc16) {
    snes_refresh_charge();
    cpu_aot_instruction_boundary_at(cpu, pc16);
    g_cpu_aot_edge_pc24 = ((uint32_t)cpu->PB << 16) | pc16;
    g_cpu_aot_edge_master = cpu->master_cycles;
    g_cpu_aot_edge_due = interp_bridge_edge_due(cpu);
}
/* The generated block head (emit_function.py): one compare, the events only when it fires. */
#define S8E_BLOCK_HEAD(cpu_, pc16_) do { if (CPU_AOT_EDGE_DUE(cpu_)) cpu_aot_edge_events(cpu_, pc16_); } while (0)

#define MEMSZ 0x1000000u
static uint8_t *RAM;
static int      g_aot_called;
static int      g_aot_rewrites_return;
static int      g_aot_nested_rewrite;
static int      g_aot_interp_nlr;
static int      g_aot_double_rewrite;
static int      g_aot_crosses_interp_owner;
static int      g_aot_skips_interp_owner;
static int      g_aot_deadline_unwind;
static int      g_aot_paced_boundary;
static int      g_aot_poll_i;
static int      g_aot_nested_deadline;
static int      g_after_nested_deadline;
static int      g_aot_gap_walks_into_wait;
static int      g_owner_target_result;
static int      g_aot_tail_chain_probe;
static int      g_aot_skips_root;
static int      g_tail_chain_direct;
static int      g_paired_return_probe;
static uint8_t  g_paired_inline_bytes;
static uint32_t g_paired_target, g_paired_popped_pc;
static int      g_nested_chain_direct;
#define FAKE_AOT 0x008100u
#define FAKE_AOT_2 0x008200u

/* ── fakes the bridge links against (cpu_state.c provides these in prod) ── */
/* The Phase-2 manifest recorder stamps the live frame counter on each
 * discovery; the bridge references it as extern. */
int snes_frame_counter = 0;
const char *rtl_game_title(void) { return "bridge_test"; }
static Snes g_test_snes;
static uint64_t g_test_irq_master;
/* The host's H/V IRQ prediction (beam_frame_driver.c in the real runner):
 * the master clock at which the next comparator match latches, 0 = none. */
static uint64_t g_test_irq_latch, g_test_irq_relatch;
static int g_test_irq_raise;
static uint64_t test_next_irq_latch(void) { return g_test_irq_latch; }
Snes *g_snes = &g_test_snes;
uint64_t g_apu_last_sync_master;
int g_interp_apu_driving;
static bool g_frame_timeline, g_extended_frames;
static unsigned g_absolute_syncs, g_relative_syncs;
bool rtl_apu_frame_timeline_active(void) { return g_frame_timeline; }
bool rtl_apu_extended_frame_timing(void) { return g_extended_frames; }
void rtl_sync_apu_to_cpu_locked(void) { ++g_absolute_syncs; }
/* A synthetic coprocessor IRQ line (S8t): the SA-1's query and the Super FX/Cx4 byte rise once the chip has been
 * synced to a clock at or past g_test_line_at (0 = never), as a chip that raises its line at that clock. */
static uint64_t g_test_line_at, g_test_chip_clock;
static volatile uint8_t g_test_line_byte;
bool sa1_cpu_irq_pending(const Sa1 *sa1) { (void)sa1; return g_test_line_at && g_test_chip_clock >= g_test_line_at; }
int cart_link_decide(Cart *cart, uint64_t now, int polled) __attribute__((weak));   /* the two-way queue's consumption (cart.c): the polled line decides here */
int cart_link_decide(Cart *cart, uint64_t now, int polled) { (void)cart; (void)now; return polled; }
uint64_t cart_link_irq_due(const Cart *cart) __attribute__((weak));
uint64_t cart_link_irq_due(const Cart *cart) { (void)cart; return UINT64_MAX; }
void sa1_catch_up(Sa1 *sa1) { (void)sa1; }
int g_recomp_stack_top;
uint16_t g_cpu_entry_s[64];
uint8 g_memsel;
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
/* This focused bridge harness does not enter isolated guest scopes. */
void RtlGuestScopeCheckpoint(void) {}
/* CPU call-control isolation has its own production test. This bridge fixture
 * permits only the explicit native-fiber scenario below to cross that seam. */
static int g_allow_native_suspend;
void cpu_with_host_context(CpuState *cpu, void (*host)(void *), void *argument) {
    if (!g_allow_native_suspend) {
        fprintf(stderr, "unexpected native coroutine switch in bridge fixture\n");
        abort();
    }
    const int top = g_recomp_stack_top;
    const uint8_t hrv = cpu->host_return_valid;
    g_recomp_stack_top = 0;
    cpu->host_return_valid = 0;
    host(argument);
    g_recomp_stack_top = top;
    cpu->host_return_valid = hrv;
}

/* Per-frame NMI/IRQ tally (ppu_dma_trace.c in the real runner). */
void ppudma_note_interrupt(int is_nmi) { (void)is_nmi; }
uint32_t cpu_region_speed(uint32_t addr24) {
    return (uint32_t)snes_region_speed(addr24, g_memsel);
}
/* Compiled resume (cpu_state.c, common_cpu_infra.c): off (no entries, no
 * live frame) except in S8r, which models one resumable compiled frame. */
const unsigned g_aot_resume_count = 0;
static unsigned g_test_resume_count;
unsigned cpu_aot_resume_count(void) { return g_aot_resume_count + g_test_resume_count; }
/* Owner root (return contract 4): the interpreter enters a variant at any instruction whose PC may hit. S8o. */
const unsigned g_aot_owner_root = 1;
#define S8O_PC 0x008001u
static int g_test_owner_root;                    /* 0 off, 1 the variant exists, 2 the probe hits but no variant fits the live M/X */
static int g_s8o_calls, g_s8o_hrv = -1;
static uint16_t g_s8o_entry_s;
int cpu_aot_resume_pc_may_hit(uint32 pc24) { return g_test_owner_root && (pc24 & 0xFFFFFFu) == S8O_PC; }
const uint8_t *cpu_aot_resume_bits(void) {
    static uint8_t bits[1u << 21];
    bits[S8O_PC >> 3] = (uint8_t)(1u << (S8O_PC & 7));
    return g_test_owner_root ? bits : NULL;
}
int cpu_aot_resume_armed(void) { return 0; }
int cpu_dispatch_pc_matches(uint32 a, uint32 b) {
    a &= 0xFFFFFFu; b &= 0xFFFFFFu;
    return a == b || ((a ^ b) == 0x800000u &&
                     (a & 0x7F0000u) < 0x400000u && (a & 0xFFFFu) >= 0x8000u);
}
int g_recomp_yield_popped_top;
/* S8r's frame: suspended at S8R_PC in the variant s8r_variant, one recomp
 * slot above the bounce, entered by the JSL at $8000 (S8R_ENTRY_S). */
#define S8R_PC 0x008103u
#define S8R_ENTRY_S 0x01FCu
static int g_s8r_frame, g_s8r_first_poll_fired;
/* S8v: the resume table refuses every frame while set; s8r_variant counts its entries. */
static int g_test_reject_variant, g_s8r_calls;
/* S8h: the resumed frame hands its own instruction back in place (a tail to S8R_PC). */
static int g_s8r_handback;
/* S8p: the resumed frame runs its instruction (LDA abs on a register address)
 * in place: 0 off, 1 expect the in-place step to be taken, 2 expect a refusal. */
static int g_s8r_inplace, g_s8r_inplace_rc = -1;
static uint64_t g_s8r_inplace_master, g_s8r_inplace_cycles;
static RecompReturn s8r_variant(CpuState *cpu);
static RecompReturn s8o_variant(CpuState *cpu);
RecompReturn (*cpu_aot_resume_fn(CpuState *cpu, uint32 pc24))(CpuState *) {
    (void)cpu;
    return g_test_owner_root == 1 && (pc24 & 0xFFFFFFu) == S8O_PC ? s8o_variant : NULL;
}
RecompReturn (*cpu_aot_resume_variant(CpuState *cpu, uint32 pc24,
                                      RecompReturn (*fn)(CpuState *)))(CpuState *) {
    (void)cpu;
    return g_test_resume_count && !g_test_reject_variant && fn == s8r_variant &&
           (pc24 & 0xFFFFFFu) == S8R_PC ? fn : NULL;
}
RecompReturn cpu_dispatch_resume_paired(CpuState *cpu, uint32 pc24, uint16 entry_s, uint8 hrv,
                                        RecompReturn (*fn)(CpuState *)) {
    if (fn == s8o_variant && (pc24 & 0xFFFFFFu) == S8O_PC) {
        g_s8o_calls++; g_s8o_hrv = hrv; g_s8o_entry_s = entry_s;
        cpu->host_return_valid = hrv;
        return fn(cpu);
    }
    if (fn != s8r_variant || (pc24 & 0xFFFFFFu) != S8R_PC || entry_s != S8R_ENTRY_S || hrv != 3)
        abort();   /* only S8r's frame resumes */
    cpu->host_return_valid = hrv;
    return fn(cpu);
}
int cpu_entry_frame(int slot, uint16_t *entry_s, uint8_t *hrv, int *tail) {
    if (!g_s8r_frame || slot != g_recomp_stack_top) return 0;
    *entry_s = S8R_ENTRY_S; *hrv = 3; *tail = 0; return 1;
}
RecompReturn (*cpu_entry_frame_fn(int slot))(CpuState *) {
    return g_s8r_frame && slot == g_recomp_stack_top ? s8r_variant : NULL;
}
/* As common_cpu_infra.h declares it; that header cannot be included here (its g_fail is this file's). */
typedef struct CpuTailcallContextSave { uint8_t valid; uint16_t entry_s; uint8_t hrv; } CpuTailcallContextSave;
void cpu_tailcall_context_save(CpuTailcallContextSave *out) { if (out) memset(out, 0, sizeof *out); }
uint8_t sdd1_read(Sdd1 *sdd1, uint16_t addr) {
    (void)sdd1;
    (void)addr;
    return 0;
}

/* Attribution-scope stubs (common_cpu_infra.c in the real runner). The test
 * doubles record what the bridge pushed so the interp scope is testable: the
 * write rings copy g_last_recomp_func / the stack at write time, and if the
 * bridge stops installing its interp@$ name, interpreted writes silently
 * re-attribute to the stale enclosing AOT frame. */
const char *g_last_recomp_func = "(none)";
static const char *g_push_log[16];
static int g_push_count = 0;
static int g_interp_push_count = 0;
static int g_push_depth = 0;
static int g_pop_underflow = 0;
/* Model the real push/pop on g_recomp_stack_top too (common_cpu_infra.c
 * seeds g_cpu_entry_s[slot] = S at push). The bridge keys its "did this
 * rewritten return cross into a compiled ancestor" decision on
 * s_interp_bounce_recomp_base = g_recomp_stack_top at bounce time; with a
 * stub that never advanced the top, that whole branch was untestable and
 * S8d below could not fail. */
static CpuState g_c;
/* DRAM refresh tax (common_cpu_infra.c in the real runner). The model is
 * the clocks a compiled block charged without settling before it handed
 * over: the first charge call pays them, later calls are no-ops. */
static uint64_t g_refresh_owed;
/* S30 arms a scanline refresh model like the runtime's beam rule: a 40-clock
 * stall at each point FF_REFRESH_PHASE clocks into a 1364-clock line, charged
 * for every point crossed since the last charge. */
#define FF_REFRESH_PHASE 538u
static int g_test_refresh_lines;
/* the charge watermark is the runtime's own name: interp_bridge_edge_due reads it */
uint64_t g_refresh_charged_upto;
#define g_test_refresh_upto g_refresh_charged_upto
static uint64_t g_test_refresh_stalls;
static uint64_t test_next_refresh(uint64_t t) {
    const uint64_t k = t < FF_REFRESH_PHASE ? 0 : (t - FF_REFRESH_PHASE) / 1364u + 1u;
    return k * 1364u + FF_REFRESH_PHASE;
}
static uint64_t g_test_refresh_point = UINT64_MAX;
static bool g_test_point_charged = true;   /* S34f arms it (false): the refresh point g_test_refresh_point then charges its 40 clocks at the first boundary after it */
void snes_refresh_charge(void) {
    g_c.master_cycles += g_refresh_owed;
    g_refresh_owed = 0;
    if (g_test_refresh_point != UINT64_MAX && !g_test_point_charged && g_c.master_cycles > g_test_refresh_point) {
        g_c.master_cycles += 40u; g_test_point_charged = true;
    }
    if (!g_test_refresh_lines) return;
    uint64_t m = g_c.master_cycles;
    if (!g_test_refresh_upto || m < g_test_refresh_upto) { g_test_refresh_upto = m; return; }
    for (uint64_t next = test_next_refresh(g_test_refresh_upto); next <= m;
         next = test_next_refresh(next)) {
        m += 40u;
        g_test_refresh_stalls++;
    }
    g_c.master_cycles = m;
    g_test_refresh_upto = m;
}
static void redirect_to_return(CpuState *cpu, uint32_t pc) {
    (void)cpu; (void)pc;
    interp_bridge_pre_opcode_redirect(0x008500);
}
void RecompStackPush(const char *name) {
    if (g_push_count < 16) g_push_log[g_push_count] = name;
    g_push_count++;
    g_push_depth++;
    if (g_recomp_stack_top < 64) {
        g_cpu_entry_s[g_recomp_stack_top] = g_c.S;
        g_recomp_stack_top++;
    }
}
void RecompStackPushInterpreter(const char *name) {
    ++g_interp_push_count;
    RecompStackPush(name);
}
void RecompStackPop(void) {
    if (g_push_depth <= 0) g_pop_underflow = 1;
    g_push_depth--;
    if (g_recomp_stack_top > 0) g_recomp_stack_top--;
}
void snes_catchupApu(Snes *snes) { (void)snes; ++g_relative_syncs; }
/* A beam point whose walk stalls the CPU (an HDMA transfer): reaching it
 * charges g_test_stall_clocks to the CPU, as the real charge hook does. */
static uint64_t g_test_stall_at = UINT64_MAX;
static uint32_t g_test_stall_clocks;
static bool g_test_halt_note;   /* the fake walk notes its stall as a halt (snes_note_halt) */
static uint64_t g_test_halt_after;   /* ... that many clocks after the clock that triggered it (a halt after the fetch that follows the instruction) */
static Cart *g_test_cart_ptr;
/* When set, the stall also stores 1 to this low-WRAM byte (an HDMA write). */
static uint32_t g_test_stall_store;
/* The stall after it (zero clocks), if any. */
static uint64_t g_test_stall_then = UINT64_MAX;
uint64_t snes_next_beam_point(const Snes *snes) { (void)snes; return g_test_stall_at; }
uint64_t snes_next_beam_stall(const Snes *snes) { (void)snes; return g_test_stall_at; }
/* DRAM refresh at the beam (snes.c): one refresh point, or none. */
bool snes_refresh_at_beam(void) { return g_test_refresh_point != UINT64_MAX; }
uint64_t snes_next_refresh(const Snes *snes, uint64_t after) {
    (void)snes; return g_test_refresh_point > after ? g_test_refresh_point : UINT64_MAX;
}
uint64_t snes_refresh_point_of_cycle_end(const Snes *snes, uint64_t end) { return snes_next_refresh(snes, end - 13u); }   /* the halt audit's yardstick (check builds) */
/* the signal wait's chip hookups (cart.c): this fixture has no lazy chip to wait on */
#include "chip_wait.h"
const ChipWaitHook *cart_wait_find(const struct Cart *cart, uint32_t adr, uint8_t *mask) { (void)cart; (void)adr; (void)mask; return NULL; }
uint64_t cart_wait_hold(struct Cart *cart, const ChipWaitHook *h, uint64_t from, uint64_t limit) { (void)cart; (void)h; (void)from; return limit; }
/* S32: on the first sync after an instruction, ask the bridge where a line's
 * HDMA requested at each of these clocks would take the bus. */
bool (*g_snes_hdma_edge_hook)(uint64_t trigger, uint64_t *start, uint32_t *preempted);
static int g_hdma_probe_n = -1;
static uint32_t g_hdma_probe_halt;
static struct { uint64_t start; uint32_t length, address; int kind; } g_snap[64];   /* the log when the halt's entries and the cut-off cycle are in */
static unsigned g_snap_n;
static uint64_t g_snap_access;
static void test_snap_log(void);   /* a halt of this many clocks follows a placed request */
static uint64_t g_hdma_probe_at[8], g_hdma_probe_start[8];
static uint32_t g_hdma_probe_cc[8];
static bool g_hdma_probe_ok[8];
static uint64_t g_hdma_probe_clock;  /* the sync the probes ran at */
static bool g_test_first_seen;   /* the first sync after a run starts: the clock the instruction ended at */
static uint64_t g_test_first_clock;
void snes_sync_master_clock(Snes *snes, uint64_t master_clock) {
    if (!g_test_first_seen) { g_test_first_seen = true; g_test_first_clock = master_clock; }
    if (g_hdma_probe_n > 0 && g_snes_hdma_edge_hook) {
        g_hdma_probe_clock = master_clock;
        for (int k = 0; k < g_hdma_probe_n; k++)
            g_hdma_probe_ok[k] = g_snes_hdma_edge_hook(g_hdma_probe_at[k], &g_hdma_probe_start[k],
                                                       &g_hdma_probe_cc[k]);
        if (g_hdma_probe_halt && g_hdma_probe_ok[0]) {   /* snes_hdma_halt: the halt's entries, then the instruction's rest */
            extern void interp_bridge_note_halt(uint64_t start, uint64_t length);
            extern void interp_bridge_halt_done(uint64_t length);
            const uint64_t at = g_hdma_probe_start[0];
            interp_bridge_note_halt(at, g_hdma_probe_halt);
            g_test_cart_ptr->noteCpuCycle(g_test_cart_ptr, at, g_hdma_probe_halt, 0, SA1_CPU_CYCLE_HALT);
            g_test_cart_ptr->noteCpuCycle(g_test_cart_ptr, at, g_hdma_probe_halt, 0x2100, SA1_CPU_CYCLE_DMA);
            interp_bridge_halt_done(g_hdma_probe_halt);
            g_hdma_probe_halt = 0;
            test_snap_log();
        }
        g_hdma_probe_n = 0;
    }
    if (master_clock >= g_test_stall_at) {
        if (g_test_halt_note && g_test_stall_clocks) {   /* snes_note_halt */
            extern void interp_bridge_note_halt(uint64_t start, uint64_t length);
            interp_bridge_note_halt(g_test_stall_at + g_test_halt_after, g_test_stall_clocks);
            if (g_test_cart_ptr && g_test_cart_ptr->noteCpuCycle)
                g_test_cart_ptr->noteCpuCycle(g_test_cart_ptr, g_test_stall_at + g_test_halt_after, g_test_stall_clocks, 0, SA1_CPU_CYCLE_HALT);
        }
        g_c.master_cycles += g_test_stall_clocks;
        master_clock = g_c.master_cycles;
        if (g_test_stall_store) RAM[g_test_stall_store] = 1;
        g_test_stall_store = 0;
        g_test_stall_at = g_test_stall_then;
        g_test_stall_then = UINT64_MAX;
        g_test_stall_clocks = 0;
    }
    if (g_test_irq_master && master_clock >= g_test_irq_master)
        snes->inIrq = true;
    snes->beamMasterLast = master_clock;
}
/* The beam's IRQ prediction (snes.c) for this fixture's model, where the IRQ
 * latches at the first sync at or past g_test_irq_master: the match is the
 * clock before it (the walk latches one clock past the match). */
bool snes_next_irq_master(const Snes *snes, uint64_t now, uint64_t *out) {
    if (!(snes->hIrqEnabled || snes->vIrqEnabled) || !g_test_irq_master ||
        g_test_irq_master <= now)
        return false;
    *out = g_test_irq_master - 1u;
    return true;
}
/* This fixture has no DMA producers; parked CPU waits observe the same IRQ
 * deadline as an ordinary beam synchronization. */
void snes_sync_master_clock_parked(Snes *snes, uint64_t master_clock) {
    snes_sync_master_clock(snes, master_clock);
}
/* cart.c's hook (J6): the presync hook runs in cart_sync_coprocessors for an SA-1 board. */
void cart_sync_coprocessors(Cart *cart, uint64_t master_clock) {
    g_test_chip_clock = master_clock;
    if (g_test_line_at && master_clock >= g_test_line_at) g_test_line_byte = 1;
    if (cart && cart->sa1 && cart->sa1PresyncHook) cart->sa1PresyncHook();
}
void cart_catch_up_coprocessors(Cart *cart) { (void)cart; }
int cart_coproc_irq_slow(Cart *cart) { (void)cart; return 0; }
/* What the cart's coprocessors guarantee: UINT64_MAX (nothing changes) unless a
 * case lowers it. */
static uint64_t g_test_quiet = UINT64_MAX;
uint64_t cart_coproc_quiet_until(const Cart *cart, uint64_t now) {
    (void)cart; (void)now; return g_test_quiet;
}
uint64_t cart_coproc_irq_quiet_until(const Cart *cart, uint64_t now) { (void)cart; (void)now; return g_test_quiet; }
static uint64_t g_test_gsu_quiet = UINT64_MAX;
uint64_t superfx_quiet_until(const SuperFx *fx, uint64_t now) {
    (void)fx; (void)now; return g_test_gsu_quiet;
}
static int g_test_gsu_trace;
void superfx_set_trace(int on) { g_test_gsu_trace = on != 0; }
int superfx_trace_enabled(void) { return g_test_gsu_trace; }
/* The S-CPU cycles the SA-1 is given (S34): logged when a test puts this on the cart. */
static struct { uint64_t start; uint32_t length, address; int kind; } g_sync_log[16384];
static unsigned g_sync_n;
static bool g_test_track_log;
static void note_cpu_cycle(Cart *cart, uint64_t start, uint32_t length, uint32_t address, int kind) {
    if (cart->cycleLogHook) cart->cycleLogHook();   /* cart.c: before every entry */
    if (g_test_track_log && kind != SA1_CPU_CYCLE_HALT) {   /* the fields cart.c keeps, as a lean log reads them */
        cart->logLastStart = start; cart->logEnd = start + length; cart->logCount++;
        if (kind == SA1_CPU_CYCLE_BUS) cart->logAccessStart = start;
    }
    if (g_sync_n < sizeof g_sync_log / sizeof *g_sync_log) {
        g_sync_log[g_sync_n].start = start; g_sync_log[g_sync_n].length = length;
        g_sync_log[g_sync_n].address = address; g_sync_log[g_sync_n].kind = kind;
    }
    g_sync_n++;
}
/* cart.c's cpu_log_mark / cpu_log_cut_to on the fields the mock keeps; the mock's history loses the entries that start at or after the mark's end. */
static void test_snap_log(void) {
    g_snap_n = g_sync_n < 64 ? g_sync_n : 64;
    memcpy(g_snap, g_sync_log, g_snap_n * sizeof g_snap[0]);
    g_snap_access = g_test_cart_ptr->logAccessStart;
}
void cpu_log_mark(const Cart *cart, CpuLogMark *m) {
    memset(m, 0, sizeof *m);
    m->logAccessStart = cart->logAccessStart; m->logLastStart = cart->logLastStart; m->logEnd = cart->logEnd;
    m->logPred = cart->logPred; m->logCount = cart->logCount;
}
void cpu_log_cut_to(Cart *cart, const CpuLogMark *m) {
    cart->logAccessStart = m->logAccessStart; cart->logLastStart = m->logLastStart; cart->logEnd = m->logEnd;
    cart->logPred = m->logPred; cart->logCount = m->logCount;
    unsigned k = g_sync_n < sizeof g_sync_log / sizeof *g_sync_log ? g_sync_n : (unsigned)(sizeof g_sync_log / sizeof *g_sync_log);
    while (k && g_sync_log[k - 1].start >= m->logEnd) k--;
    g_sync_n = k;
}
/* A pattern entry noted as the single cycles it stands for (what the log's order check and hash admit); S36/S37 run with it. */
static unsigned g_pat_calls;
static void note_cpu_pattern(Cart *cart, uint64_t start, const Sa1Pattern *p) {
    uint64_t t = start;
    g_pat_calls++;
    for (unsigned i = 0; i < p->n; i++) {
        note_cpu_cycle(cart, t, p->len[i], p->addr[i], SA1_CPU_CYCLE_BUS);
        t += p->len[i];
    }
}
/* Skipped laps of a wait loop as ONE entry (cart.c): noted as the cycles of the stepped laps, the order cart_note_cpu_pattern_rep admits them
 * in: each instruction after the first anticipated, the cycles, the loop head's fetch at each lap's end. */
static unsigned g_rep_calls; static uint64_t g_rep_laps;
void cart_note_cpu_pattern_rep(Cart *cart, uint64_t start, const Sa1Pattern *p, uint32_t reps) {
    uint64_t t = start;
    g_rep_calls++; g_rep_laps += reps;
    for (uint32_t k = 0; k < reps; k++) {
        for (unsigned i = 0; i < p->n; i++) {
            if ((p->starts >> i) & 1u) note_cpu_cycle(cart, t, p->len[i], p->addr[i], SA1_CPU_CYCLE_NEXT);
            note_cpu_cycle(cart, t, p->len[i], p->addr[i], SA1_CPU_CYCLE_BUS);
            t += p->len[i];
        }
        note_cpu_cycle(cart, t, p->len[0], p->addr[0], SA1_CPU_CYCLE_NEXT);
    }
}
uint32_t snes_refresh_stall(const Snes *snes, uint64_t start, uint32_t lead) {
    return snes_refresh_at_beam() && snes_next_refresh(snes, start - 1u) <= start + lead ? 40u : 0u;
}
/* A plain LoROM cart over the flat RAM: $8000-$FFFF of every non-WRAM bank is
 * ROM. The stable-poll detector asks the cart which reads are ROM. */
static Cart g_test_cart;
static uint8_t g_test_cart_sa1_placeholder;  /* S34: a cart with an SA-1, only tested for presence */
uint8_t *cart_getRomPtr(Cart *cart, uint8_t bank, uint16_t adr) {
    if (bank == 0x7E || bank == 0x7F) return NULL;
    if (cart && cart->type == CART_SUPERFX) return NULL;   /* the product's cart_getRomPtr has no Super FX case */
    /* HiROM: the full 64K of banks $40-$7D/$C0-$FF are ROM. */
    if (adr < 0x8000 && !(cart && cart->type == CART_HIROM && (bank & 0x40))) return NULL;
    return &RAM[((uint32_t)bank << 16) | adr];
}
/* cpu_state.c isn't linked here; the bridge's constructor installs its
 * step-ring dump into this hook, so provide the slot. */
void (*g_interp_recent_dump_hook)(int n, FILE *out) = 0;
/* Compiled I/O (Cio) recorder: what a device behind the register window sees of an access: which, the value, the lead the
 * interpreter's timing window gives it (interp_bridge_access_lead) and the clock it is made at. */
extern uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback);
extern uint64_t interp_bridge_access_cycle(uint16_t adr, uint64_t fallback);
typedef struct { uint32_t adr, lead; uint64_t clock; uint8_t write, value; uint64_t cyc; } CioEvent;
static CioEvent g_cio_ev[64];
static unsigned g_cio_n;
static int g_cio_rec;
static void cio_note(CpuState *cpu, uint8 bank, uint16 addr, int write, uint8 v) {
    if (!g_cio_rec || (bank & 0x7F) >= 0x40 || addr < 0x2000 || addr >= 0x6000 || g_cio_n >= 64) return;
    g_cio_ev[g_cio_n++] = (CioEvent){ ((uint32_t)bank << 16) | addr, interp_bridge_access_lead(addr, 0xFFFFFFFFu),
                                      cpu->master_cycles, (uint8_t)write, v, interp_bridge_access_cycle(addr, UINT64_MAX) };
}
/* The beam wait's fixture (S38): $4210-$4212 read one tested bit that flips at a sample clock (the instruction's clock plus the access
 * lead), and the beam's next-change answer is that clock. */
static struct { int on; uint16_t reg; uint8_t bit; int fall; uint64_t edge; } g_beam;
uint64_t snes_beam_status_next_change(const Snes *snes, uint64_t t, uint16_t reg, uint8_t mask) {
    (void)snes;
    if (!g_beam.on || reg != g_beam.reg || !(mask & g_beam.bit)) return UINT64_MAX;
    return g_beam.edge > t ? g_beam.edge : UINT64_MAX;
}
extern uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback);
uint8 cpu_read8(CpuState *cpu, uint8 bank, uint16 addr) {
    if (g_beam.on && ((bank & 0x7F) < 0x40) && addr == g_beam.reg) {
        const uint64_t sample = cpu->master_cycles + interp_bridge_access_lead(addr, 20);
        const int on = (sample >= g_beam.edge) != (g_beam.fall != 0);
        return (uint8)(on ? g_beam.bit : 0);
    }
    const uint8 v = RAM[(((uint32)bank << 16) | addr) & 0xFFFFFF];
    cio_note(cpu, bank, addr, 0, v);
    return v;
}
/* Model the claimed immutable read through this harness's flat-memory bus.
 * The actual cpu_state implementation/latches have their own bus test. */
static uint32_t g_plain_rom_low_claim = 0xFFFFFFFFu;  /* last claim below $8000 */
static unsigned g_claims[0x10000];                    /* claims per address (low 16 bits) */
bool cpu_read8_plain_rom(CpuState *cpu, uint8 bank, uint16 addr, uint8 *out) {
    if ((addr < 0x8000 && (bank & 0x7F) < 0x40) || !g_snes || !g_snes->cart ||
        (g_snes->cart->type != CART_LOROM && g_snes->cart->type != CART_HIROM) ||
        !cart_getRomPtr(g_snes->cart, bank, addr)) return false;
    if (addr < 0x8000) g_plain_rom_low_claim = ((uint32_t)bank << 16) | addr;
    g_claims[((uint32_t)bank << 16 | addr) & 0xFFFFu]++;
    *out = cpu_read8(cpu, bank, addr);
    cpu->open_bus = *out;   /* the product's claim latches the byte */
    return true;
}
/* Write-site attribution probe (S16): what the bridge published as the
 * executing opcode's PC when this store reached the bus. */
extern uint32_t g_interp_wlog_pc24;
static uint32_t g_write_site_pc24 = 0xFFFFFFFFu;
static uint32_t g_aot_saw_site_pc24 = 0xFFFFFFFFu;
/* snes.c's slot for the bridge's DMA edge (not linked here), and what the
 * bridge reported for the last $420B write (S31). */
bool (*g_snes_dma_edge_hook)(uint16_t adr, SnesDmaEdge *edge);
static SnesDmaEdge g_dma_edge;
static int g_dma_edge_ok = -1;
void cpu_write8(CpuState *cpu, uint8 bank, uint16 addr, uint8 v) {
    cio_note(cpu, bank, addr, 1, v);
    RAM[(((uint32)bank << 16) | addr) & 0xFFFFFF] = v;
    if (bank == 0 && addr == 0x0420) g_write_site_pc24 = g_interp_wlog_pc24;
    if ((bank & 0x7F) < 0x40 && addr == 0x420B && g_snes_dma_edge_hook)
        g_dma_edge_ok = g_snes_dma_edge_hook(0x420B, &g_dma_edge);
}
uint16 cpu_read16(CpuState *cpu, uint8 bank, uint16 addr) {
    uint8 lo = cpu_read8(cpu, bank, addr);
    uint8 hi = cpu_read8(cpu, bank, (uint16)(addr + 1));
    return (uint16)(lo | ((uint16)hi << 8));
}
void cpu_write16(CpuState *cpu, uint8 bank, uint16 addr, uint16 v) {
    cpu_write8(cpu, bank, addr, (uint8)v);
    cpu_write8(cpu, bank, (uint16)(addr + 1), (uint8)(v >> 8));
}
void wlog_scope_enter(const char *tag) { (void)tag; }
void wlog_scope_exit(void) {}
int cpu_take_tailcall_return_context(uint16_t *entry_s, uint8_t *hrv) {
    (void)entry_s; (void)hrv; return 0;
}
void cpu_interrupt_context_enter(void) {}
void cpu_interrupt_context_leave(void) {}
int cpu_interrupt_context_active(void) { return 0; }
uint8 cpu_dispatch_inline_arg_bytes(uint32 pc24) {
    return g_paired_return_probe && pc24 == g_paired_target ? g_paired_inline_bytes : 0;
}
int cpu_dispatch_has_entry(CpuState *cpu, uint32 pc24) {
    (void)cpu;
    pc24 &= 0xFFFFFF;
    if (g_paired_return_probe) return pc24 == g_paired_target;
    return pc24 == FAKE_AOT ||
           ((g_aot_double_rewrite || g_aot_crosses_interp_owner || g_aot_nested_deadline) &&
            pc24 == FAKE_AOT_2);
}
static int g_abandon_called;
static int g_post_return_skip;
int cpu_resolve_post_return_skip(uint16_t post_s) {
    (void)post_s; return g_post_return_skip;
}
RecompReturn cpu_unresolved_abandon_balanced(CpuState *cpu, uint32 site_pc24,
                                             uint16 entry_s, uint8 hrv) {
    (void)site_pc24; g_abandon_called++;
    cpu->S = (uint16)(entry_s + hrv);
    return RECOMP_RETURN_NORMAL;
}
RecompReturn cpu_dispatch_pc(CpuState *cpu, uint32 pc24, uint16 miss_restore) {
    if ((pc24 & 0xFFFFFF) == FAKE_AOT) {
        g_aot_called++;
        g_aot_saw_site_pc24 = g_interp_wlog_pc24;
        cpu->A = (uint16)(cpu->A + 0x0100);     /* observable "compiled" work */
        cpu->S = (uint16)(cpu->S + 2);          /* models RTS popping its frame */
        return RECOMP_RETURN_NORMAL;
    }
    cpu->S = miss_restore;
    return RECOMP_RETURN_NORMAL;
}
/* S8o's root: runs the NOP at S8O_PC, then an RTS that pops the return address the test pushed ($9000) and leaves
 * through the unwind to the owner, as generated code does for return contract 4. */
/* S8b (task B): the root runs three 100-clock instructions, each ended by the generated edge (boundary, deadline poll).
 * The host's refresh-stop hook (below) decides whether a deadline reached at the first edge is taken in place. */
static int g_s8b_on, g_s8b_hook_calls, g_s8b_hook_takes, g_s8b_poll_fired;
static bool s8b_hook(uint64_t *next) {
    g_s8b_hook_calls++;
    if (!g_s8b_hook_takes) return false;
    g_c.master_cycles += 40;                      /* the refresh stall, charged in place */
    *next = g_c.master_cycles + 100000;
    return true;
}
/* S8c (task C): one 100-clock instruction, then the generated edge and poll with an IRQ due. */
static int g_s8c_on, g_s8c_calls, g_s8c_result, g_s8c_fired, g_s8c_alu;
static uint32_t g_s8c_pc;
static int s8c_hook(uint32_t pc24, uint64_t *next, uint32_t *redirect) {
    g_s8c_calls++; g_s8c_pc = pc24;
    if (g_s8c_result == EDGE_IRQ_TAKEN) *next = g_c.master_cycles + 5000;
    if (g_s8c_result == EDGE_IRQ_DIVERTED) *redirect = 0x00A000u;
    return g_s8c_result;
}
/* S8u: a root frame reaches a continuation it cannot run (a truncated tail: interp_tier_dispatch_balanced with the
 * owner-root contract 4). It has no host caller, so it must leave through the unwind to the owner at the target. */
static int g_s8u_on;
static RecompReturn s8o_variant(CpuState *cpu) {
    if (g_s8u_on == 2) return interp_tier_dispatch_balanced(cpu, 0x009000, S8O_PC, cpu->S, 2, false);
    if (g_s8u_on) return interp_tier_dispatch_balanced(cpu, 0x009000, S8O_PC, cpu->S, 4, false);
    if (g_s8c_on) {
        cpu->master_cycles += 100;
        /* a multiply started by a register write inside this frame: entry is refused while one runs (the owner-root
         * gate), so the frame can only meet it here */
        if (g_s8c_alu) g_test_snes.aluCtr = 4;
        cpu_aot_edge_events(cpu, S8O_PC);
        if (interp_bridge_lle_master_deadline_reached(cpu)) {
            g_s8c_fired++;
            return interp_bridge_lle_yield_unwind(cpu, S8O_PC);
        }
    }
    if (g_s8b_on) {
        for (int i = 0; i < 3; i++) {
            cpu->master_cycles += 100;
            cpu_aot_instruction_boundary_at(cpu, S8O_PC);
            if (interp_bridge_lle_master_deadline_reached(cpu)) {
                g_s8b_poll_fired++;
                return interp_bridge_lle_yield_unwind(cpu, S8O_PC);
            }
        }
    }
    cpu->master_cycles += 12;
    cpu->A = 0x0042;
    const uint16 lo = cpu_read8(cpu, 0, (uint16)(cpu->S + 1)), hi = cpu_read8(cpu, 0, (uint16)(cpu->S + 2));
    cpu->S = (uint16)(cpu->S + 2);
    return interp_bridge_lle_yield_unwind(cpu, (uint32)(uint16)((lo | (hi << 8)) + 1u));
}
/* S8r's frame resumed at S8R_PC: region-paced code reports the boundary and
 * polls before each instruction. */
static RecompReturn s8r_variant(CpuState *cpu) {
    g_s8r_calls++;
    if (g_s8r_handback)
        return interp_tier_dispatch_tail(cpu, S8R_PC, S8R_PC, S8R_ENTRY_S, 3);
    cpu_aot_instruction_boundary(cpu);
    if (interp_bridge_lle_master_deadline_reached(cpu)) {
        g_s8r_first_poll_fired = 1;
        return interp_bridge_lle_yield_unwind(cpu, S8R_PC);
    }
    if (g_s8r_inplace) {
        const uint64_t m0 = cpu->master_cycles, c0 = cpu->cycles;
        g_s8r_inplace_rc = interp_bridge_step_in_place(cpu, S8R_PC, 3);
        g_s8r_inplace_master = cpu->master_cycles - m0;
        g_s8r_inplace_cycles = cpu->cycles - c0;
        if (!g_s8r_inplace_rc)
            return interp_bridge_lle_yield_unwind(cpu, S8R_PC);   /* refused: the owner runs it */
        cpu_aot_instruction_boundary(cpu);
        if (interp_bridge_lle_master_deadline_reached(cpu))
            return interp_bridge_lle_yield_unwind(cpu, S8R_PC + 3);
        abort();
    }
    cpu->master_cycles += 12;   /* the instruction at S8R_PC */
    cpu->A = 0x0103;
    cpu_aot_instruction_boundary(cpu);
    if (interp_bridge_lle_master_deadline_reached(cpu))
        return interp_bridge_lle_yield_unwind(cpu, S8R_PC + 1);
    abort();   /* the IRQ is due: the poll after the instruction takes it */
}
RecompReturn cpu_dispatch_pc_paired(CpuState *cpu, uint32 pc24,
                                    uint8 frame_size) {
    cpu->host_return_valid = frame_size;
    if (g_paired_return_probe && pc24 == g_paired_target) {
        ++g_aot_called;
        uint16_t lo = cpu_read8(cpu, 0, ++cpu->S);
        uint16_t hi = cpu_read8(cpu, 0, ++cpu->S);
        if (frame_size == 3) cpu->PB = cpu_read8(cpu, 0, ++cpu->S);
        g_paired_popped_pc = ((uint32_t)cpu->PB << 16) |
            (uint16_t)((lo | (hi << 8)) + 1u + g_paired_inline_bytes);
        /* Only bound the bridge run after this real guest-frame pop.
         * The arbitrary charge is not a hardware timing assertion. */
        cpu->master_cycles += 64;
        return RECOMP_RETURN_NORMAL;
    }
    if (g_aot_nested_deadline && pc24 == FAKE_AOT) {
        RecompReturn result = interp_tier_dispatch_balanced(
            cpu, 0x008300, FAKE_AOT, cpu->S, frame_size, false);
        if (result != RECOMP_RETURN_NORMAL) return result;
        /* This continuation must never run after the inner deadline. */
        ++g_after_nested_deadline;
        cpu->A = 0xdead;
        if (interp_bridge_lle_master_deadline_reached(cpu))
            return interp_bridge_lle_yield_unwind(cpu, 0x008104);
        return result;
    }
    if (g_aot_nested_deadline && pc24 == FAKE_AOT_2) {
        cpu->master_cycles = 200;
        if (interp_bridge_lle_master_deadline_reached(cpu))
            return interp_bridge_lle_yield_unwind(cpu, FAKE_AOT_2);
    }
    if (g_aot_skips_interp_owner && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        /* Model interpreter outer -> interpreter inner -> compiled root ->
         * compiled child. The child manually discards the generated child and
         * root frames, then its RTS consumes the interpreted inner frame and
         * lands at the outer continuation. No generated ancestor owns that
         * PC, so the active interpreter must resume it directly. */
        g_aot_called++;
        const int base = g_recomp_stack_top;
        g_recomp_stack_top += 2;
        g_cpu_entry_s[base] = cpu->S;
        cpu->S = (uint16)(cpu->S - 2);       /* root JSRs compiled child */
        g_cpu_entry_s[base + 1] = cpu->S;
        const uint16 ret_s = (uint16)(cpu->S + 4); /* expose inner's frame */
        cpu->S = (uint16)(ret_s +
            (g_aot_skips_interp_owner == 3 ? 3 : 2)); /* final RTS/RTL */
        g_owner_target_result =
            interp_bridge_return_targets_owner(ret_s, cpu->S);
        g_recomp_stack_top = base;
        if (g_owner_target_result)
            return interp_bridge_lle_yield_unwind(cpu, 0x008003);
        return RECOMP_RETURN_NORMAL;
    }
    if (g_aot_gap_walks_into_wait && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        /* An unresolved dispatch inside the compiled body opens a NESTED gap
         * frame (yield_pc == 0), and the interpreted routine it lands in walks
         * into the program's cooperative wait primitive. */
        g_aot_called++;
        return interp_tier_dispatch_balanced(cpu, 0x008300, 0x008000,
                                             cpu->S, frame_size, false);
    }
    if (g_aot_deadline_unwind && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        g_aot_called++;
        if (g_aot_paced_boundary == 2) {
            /* A boundary reported earlier, then clocks without one. */
            cpu->master_cycles = 150;
            cpu_aot_instruction_boundary(cpu);
        }
        cpu->master_cycles = 200;
        /* The body reprograms the comparator, or the IRQ line rises or is
         * acknowledged ($4211), before its next instruction boundary. */
        if (g_test_irq_relatch) g_test_irq_latch = g_test_irq_relatch;
        if (g_test_irq_raise) g_test_snes.inIrq = g_test_irq_raise == 1;
        /* Generated code records the I its block's last instruction polled
         * with (emit_function: CLI/SEI/REP/SEP/PLP ending a block). */
        if (g_aot_poll_i) interp_bridge_irq_poll_sampled(cpu, (uint8)(g_aot_poll_i - 1));
        /* Region-paced emission reports the boundary right before its
         * deadline poll; aggregate emission polls without one. */
        if (g_aot_paced_boundary == 1) cpu_aot_instruction_boundary(cpu);
        if (interp_bridge_lle_master_deadline_reached(cpu))
            return interp_bridge_lle_yield_unwind(cpu, 0x008100);
        cpu->A = 0x0100;
        cpu->S = (uint16)(cpu->S + frame_size);
        return RECOMP_RETURN_NORMAL;
    }
    if (g_s8r_frame && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        /* S8r: the compiled root's first instruction, then an IRQ deadline at
         * the boundary before S8R_PC suspends it (its slot just popped). */
        g_aot_called++;
        cpu->master_cycles = 200;
        cpu_aot_instruction_boundary(cpu);
        g_recomp_yield_popped_top = g_recomp_stack_top;
        if (interp_bridge_lle_master_deadline_reached(cpu))
            return interp_bridge_lle_yield_unwind(cpu, S8R_PC);
        abort();
    }
    if (g_aot_skips_root && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        /* Model a compiled root whose nested helper consumes the root's guest
         * JSL frame and returns SKIP_1 through the root host frame. The owning
         * interpreter must consume that one skip and continue after its JSL. */
        g_aot_called++;
        cpu->S = (uint16)(cpu->S + frame_size);
        return RECOMP_RETURN_SKIP_1;
    }
    if (g_aot_double_rewrite && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        /* Computed-RTS dispatcher shape: a synthetic handler address is
         * pushed and immediately popped, so the interpreted caller's real
         * JSR frame remains on the guest stack.  Continue at the selected
         * handler through the rewritten-return bridge. */
        g_aot_called++;
        return interp_tier_dispatch_rewritten_return(cpu, 0x008300, 0x0081FE);
    }
    if (g_aot_double_rewrite && (pc24 & 0xFFFFFF) == FAKE_AOT_2) {
        /* Later in that interpreted handler, a second AOT helper performs
         * PLA; PLA; RTS: consume its own JSR frame plus the dispatcher's
         * preserved caller frame, then resume the interpreted grandparent. */
        g_aot_called++;
        cpu->S = (uint16)(cpu->S + 4);
        return interp_tier_dispatch_rewritten_return(cpu, 0x008003, 0x0082FE);
    }
    if (g_aot_tail_chain_probe && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        const int base = g_recomp_stack_top;
        g_recomp_stack_top += 3;
        g_cpu_entry_s[base] = 0x01FA;
        g_cpu_entry_s[base + 1] = 0x01FA;
        g_cpu_entry_s[base + 2] = 0x01FA;
        g_tail_chain_direct = interp_bridge_has_direct_paired_bounce();
        g_cpu_entry_s[base + 1] = 0x01F8; /* materialized nested JSR */
        g_nested_chain_direct = interp_bridge_has_direct_paired_bounce();
        g_recomp_stack_top = base;
        cpu->S = (uint16)(cpu->S + frame_size);
        return RECOMP_RETURN_NORMAL;
    }
    if (g_aot_interp_nlr && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        /* Model PLA; PLA; RTS in a direct AOT bounce: consume the AOT JSR
         * frame plus its interpreted caller's JSR frame, then continue in
         * the interpreted grandparent at $8003. */
        g_aot_called++;
        cpu->S = (uint16)(cpu->S + 4);
        return interp_tier_dispatch_rewritten_return(cpu, 0x008003, 0x0081FE);
    }
    if (g_aot_nested_rewrite && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        /* Model bridge -> compiled root -> compiled parent -> rewritten-return
         * callee.  The rewritten landing is the parent's PLB/PLP/RTL epilogue;
         * interpreting it consumes only that parent's guest frame.  SKIP_1
         * then removes the matching host parent and the compiled root resumes,
         * eventually returning normally to the bridge. */
        g_aot_called++;
        g_recomp_stack_top++;                 /* paired AOT root */
        g_cpu_entry_s[g_recomp_stack_top - 1] = cpu->S;

        cpu_write8(cpu, 0, cpu->S, 0x00); cpu->S--; /* parent JSL bank */
        cpu_write8(cpu, 0, cpu->S, 0x81); cpu->S--; /* return high */
        cpu_write8(cpu, 0, cpu->S, 0x7F); cpu->S--; /* return low ($8180) */
        cpu_write8(cpu, 0, cpu->S, cpu->P); cpu->S--;  /* parent PHP */
        cpu_write8(cpu, 0, cpu->S, cpu->DB); cpu->S--; /* parent PHB */
        g_recomp_stack_top += 2;              /* parent + rewrite callee */
        g_cpu_entry_s[g_recomp_stack_top - 2] = (uint16)(cpu->S + 2);
        g_cpu_entry_s[g_recomp_stack_top - 1] = cpu->S;

        RecompReturn r = interp_tier_dispatch_rewritten_return(
            cpu, 0x008200, 0x0081FE);
        g_recomp_stack_top -= 2;
        if (r != RECOMP_RETURN_SKIP_1) {
            g_recomp_stack_top--;
            return r;
        }

        cpu->A = (uint16)(cpu->A + 0x0100);  /* root continued after parent */
        cpu->S = (uint16)(cpu->S + frame_size); /* root returns to bridge */
        g_recomp_stack_top--;
        return RECOMP_RETURN_NORMAL;
    }
    if (g_aot_crosses_interp_owner &&
        (pc24 & 0xFFFFFF) == FAKE_AOT) {
        /* Compiled root calls an untranslated routine, creating a nested
         * interpreter below the root's live host frame. */
        g_aot_called++;
        g_recomp_stack_top++;
        g_cpu_entry_s[g_recomp_stack_top - 1] = cpu->S;
        cpu_write8(cpu, 0, cpu->S, 0x81); cpu->S--;
        cpu_write8(cpu, 0, cpu->S, 0x7F); cpu->S--;
        RecompReturn r = interp_tier_run_call_frame(
            cpu, 0x008400, 0x0081F0, 2, NULL);
        g_recomp_stack_top--;
        if (r == RECOMP_RETURN_SKIP_1)
            return RECOMP_RETURN_NORMAL;
        return r;
    }
    if (g_aot_crosses_interp_owner &&
        (pc24 & 0xFFFFFF) == FAKE_AOT_2) {
        /* Consume this call frame and the nested interpreter owner's frame,
         * leaving the rewritten continuation in the compiled root. */
        g_aot_called++;
        g_recomp_stack_top++;
        g_cpu_entry_s[g_recomp_stack_top - 1] = cpu->S;
        cpu->S = (uint16)(cpu->S + frame_size + 2);
        RecompReturn r = interp_tier_dispatch_rewritten_return(
            cpu, 0x008200, 0x0082FE);
        g_recomp_stack_top--;
        return r;
    }
    if (g_aot_rewrites_return && (pc24 & 0xFFFFFF) == FAKE_AOT) {
        g_aot_called++;
        g_recomp_stack_top++;
        cpu->S = (uint16)(cpu->S + frame_size); /* rewritten RTS/RTL popped it */
        RecompReturn r = interp_tier_dispatch_rewritten_return(
            cpu, 0x008200, 0x0081FE);
        g_recomp_stack_top--;
        return r;
    }
    return cpu_dispatch_pc(cpu, pc24, cpu->S);
}

static int g_fail = 0, g_check = 0;
#define CHECK(cond, ...) do { g_check++; if (!(cond)) { \
    g_fail++; printf("    FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void init_cpu(void) {
    memset(&g_c, 0, sizeof g_c);
    g_c.S = 0x01FF; g_c.emulation = 1; g_c.m_flag = 1; g_c.x_flag = 1;
    g_c._flag_I = 1; g_c.ram = RAM; cpu_mirrors_to_p(&g_c);
}
static void load(uint32 pc24, const uint8_t *code, int len) {
    memcpy(&RAM[pc24 & 0xFFFFFF], code, (size_t)len);
}


/* With the reverse-debugger build switch on, the debug step loop calls debug_on_block_enter per interpreted
 * instruction once a debugger is attached; the fixture records the calls. */
static unsigned g_rdb_hook_calls;
static uint32_t g_rdb_hook_pcs[8];
void debug_on_block_enter(uint32_t pc, uint32_t a, uint32_t x, uint32_t y) {
    (void)a; (void)x; (void)y;
    if (g_rdb_hook_calls < 8) g_rdb_hook_pcs[g_rdb_hook_calls] = pc;
    g_rdb_hook_calls++;
}

static unsigned hook_order,hook_a,hook_b,hook_c,hook_dest;
static void observe_a(CpuState *cpu,uint32_t pc) {
    (void)pc;++hook_a;hook_order=hook_order*10+1;cpu->X=0x23;
}
static void redirect_b(CpuState *cpu,uint32_t pc) {
    (void)cpu;(void)pc;++hook_b;hook_order=hook_order*10+2;
    interp_bridge_pre_opcode_redirect(0x008010);
}
static void forbidden_c(CpuState *cpu,uint32_t pc) {(void)cpu;(void)pc;++hook_c;}
static unsigned mutable_order;
static void mutable_late(CpuState *cpu,uint32_t pc) {
    (void)cpu;(void)pc;mutable_order=mutable_order*10+3;
}
static void mutable_add_late(CpuState *cpu,uint32_t pc) {
    (void)cpu;mutable_order=mutable_order*10+2;
    interp_bridge_add_pre_opcode_hook(pc,mutable_late);
}
static void mutable_remove_self(CpuState *cpu,uint32_t pc) {
    (void)cpu;mutable_order=mutable_order*10+1;
    interp_bridge_remove_pre_opcode_hook(pc,mutable_remove_self);
}
/* S17: a "device" that answers on the 10th time the loop head is reached. */
static unsigned g_poll_visits;
static uint32_t g_poll_answer_addr;
static uint8_t g_poll_answer_value;
static void poll_device(CpuState *cpu, uint32_t pc) {
    (void)cpu; (void)pc;
    if (++g_poll_visits == 10)
        RAM[g_poll_answer_addr & 0xFFFFFF] = g_poll_answer_value;
}
/* Run `code` at $8000 as a cooperative-scheduler task whose RTS lands in the
 * scheduler's own wait at $8100 (LDA $20; BNE self, flag value 0). */
static int run_poll_task(const uint8_t *code, int len) {
    static const uint8_t scheduler_wait[] = {0xAD,0x20,0x00, 0xD0,0xFB};
    load(0x8000, code, len);
    load(0x8100, scheduler_wait, sizeof scheduler_wait);
    cpu_write8(&g_c, 0, g_c.S, 0x80); g_c.S--;
    cpu_write8(&g_c, 0, g_c.S, 0xFF); g_c.S--;
    return interp_bridge_run_loop(&g_c, 0x008000, 0x008100, 0x0020, 0);
}
static int resume_ring_has(uint64_t since, int site, int kind) {
    InterpResumeEvent e;
    for (uint64_t q = since; q < interp_bridge_resume_total(); q++)
        if (interp_bridge_resume_get(q, &e) && e.site == site && e.kind == kind)
            return 1;
    return 0;
}
static void observe_dest(CpuState *cpu,uint32_t pc) {(void)cpu;(void)pc;++hook_dest;}
/* S18: interpreted opcodes, counted through the bridge's per-opcode hook. */
static unsigned g_s18_steps;
static void s18_count(uint32_t pc24, int m, int x) {(void)pc24;(void)m;(void)x;++g_s18_steps;}

/* S18: one whole-program run of `code` at $00:8900 to a master deadline
 * 50000 master clocks out. `declare`: 0 clears every idle poll, S18_KEEP
 * leaves the table as it is, any other value is the one poll declared. What
 * is recorded is everything a replay must reproduce: guest clocks, the exit
 * and its PC, registers, open bus, APU flushes and memory. */
#define S18_KEEP 0xFFFFFFFFu
static uint64_t g_s18_span = 50000;   /* master clocks to the deadline */
typedef struct {
    int rc, site; uint64_t master, cycles; uint32_t resume;
    uint16_t a, x, y, s; uint8_t p, open_bus;
    unsigned syncs, interpreted; uint32_t ram_sum;
    uint64_t scpu_interp, scpu_replayed;   /* counter deltas */
} S18Run;
/* A second interpreter core, as a coprocessor owns one: NOPs from flat memory.
 * Like sa1.c it reports each opcode's cycles under its own domain. */
static uint8_t g_cop_mem[0x10000];
static uint8_t cop_read(void *m, uint32_t a) { (void)m; return g_cop_mem[a & 0xFFFF]; }
static void cop_write(void *m, uint32_t a, uint8_t v) { (void)m; g_cop_mem[a & 0xFFFF] = v; }
static void cop_run(unsigned n) {
    Interp816 *c = interp816_init(NULL, cop_read, cop_write);
    memset(g_cop_mem, 0xEA, sizeof g_cop_mem);
    c->pc = 0x1000; c->k = 0;
    for (unsigned i = 0; i < n; i++)
        interp816_account(INTERP816_DOMAIN_SA1, (uint64_t)interp816_runOpcode(c));
    interp816_free(c);
}
static S18Run s18_run(const uint8_t *code, int len, uint32_t declare, int i_flag) {
    S18Run r; memset(&r, 0, sizeof r);
    memset(RAM, 0, MEMSZ); init_cpu();
    g_c.emulation = 0; g_c._flag_I = (uint8)(i_flag ? 1 : 0);
    cpu_mirrors_to_p(&g_c);
    load(0x8900, code, len);
    RAM[0x2140] = 0xAA;                       /* an APU port that reads non-zero */
    interp_bridge_reset_dynamic_cache();
    if (declare != S18_KEEP) {
        interp_bridge_clear_idle_polls();
        if (declare) interp_bridge_set_idle_poll(declare);
    }
    g_c.master_cycles = 1000;
    interp_bridge_set_master_deadline(1000 + g_s18_span);
    const unsigned syncs0 = g_relative_syncs;
    const uint64_t ev0 = interp_bridge_resume_total();
    InterpExecutionShare sh0, sh1;
    InterpExecutionShareGet(&sh0);
    g_s18_steps = 0;
    g_interp_bridge_pc_hook = s18_count;
    r.rc = interp_bridge_run_until_quiescent(&g_c, 0x008900);
    g_interp_bridge_pc_hook = NULL;
    interp_bridge_set_master_deadline(0);
    cpu_mirrors_to_p(&g_c);
    r.master = g_c.master_cycles; r.cycles = g_c.cycles;
    InterpExecutionShareGet(&sh1);
    r.scpu_interp = sh1.interp_cycles - sh0.interp_cycles;
    r.scpu_replayed = sh1.scpu_replayed_cycles - sh0.scpu_replayed_cycles;
    r.resume = interp_bridge_lle_resume_pc();
    r.site = -1;
    { InterpResumeEvent e;
      const uint64_t n = interp_bridge_resume_total();
      if (n > ev0 && interp_bridge_resume_get(n - 1, &e)) r.site = e.site; }
    r.a = g_c.A; r.x = g_c.X; r.y = g_c.Y; r.s = g_c.S; r.p = g_c.P;
    r.open_bus = g_c.open_bus;
    r.syncs = g_relative_syncs - syncs0; r.interpreted = g_s18_steps;
    for (uint32_t i = 0; i < 0x2000; i++) r.ram_sum = r.ram_sum * 31u + RAM[i];
    for (uint32_t i = 0; i < 0x20000; i++) r.ram_sum = r.ram_sum * 31u + RAM[0x7E0000 + i];
    return r;
}
static int s18_same(const S18Run *a, const S18Run *b) {
    return a->rc == b->rc && a->site == b->site && a->master == b->master &&
           a->cycles == b->cycles && a->resume == b->resume && a->a == b->a &&
           a->x == b->x && a->y == b->y && a->s == b->s && a->p == b->p &&
           a->open_bus == b->open_bus && a->syncs == b->syncs &&
           a->ram_sum == b->ram_sum;
}
static void s18_print(const char *what, const S18Run *r) {
    printf("    %s: rc=%d site=%d master=%llu cycles=%llu resume=$%06X A=%04X "
           "S=%04X P=%02X flushes=%u interpreted=%u ob=%02X ram=%llx x=%04X y=%04X\n", what, r->rc, r->site,
           (unsigned long long)r->master, (unsigned long long)r->cycles,
           (unsigned)r->resume, r->a, r->s, r->p, r->syncs, r->interpreted, (unsigned)r->open_bus,
           (unsigned long long)r->ram_sum, (unsigned)r->x, (unsigned)r->y);
}

/* S19: one whole-program run of `code` at $00:8A00 to a master deadline, the
 * interpreted opcodes counted through the per-opcode hook. The count is where
 * the quiescent detector fired (or the deadline stopped the run): it pins the
 * detector's match and repeat semantics, step for step. */
static unsigned g_s19_steps;
static void s19_count(uint32_t pc24, int m, int x) {(void)pc24;(void)m;(void)x;++g_s19_steps;}
typedef struct { int rc, site; unsigned steps; uint32_t resume; uint16_t a; } S19Run;
static S19Run s19_run(const uint8_t *code, int len, int x16) {
    S19Run r; memset(&r, 0, sizeof r);
    memset(RAM, 0, MEMSZ); init_cpu();
    g_c.emulation = 0; g_c.x_flag = x16 ? 0 : 1; cpu_mirrors_to_p(&g_c);
    load(0x8A00, code, len);
    interp_bridge_reset_dynamic_cache();
    g_c.master_cycles = 1000;
    interp_bridge_set_master_deadline(1000 + 400000);
    const uint64_t ev0 = interp_bridge_resume_total();
    g_s19_steps = 0;
    g_interp_bridge_pc_hook = s19_count;
    r.rc = interp_bridge_run_until_quiescent(&g_c, 0x008A00);
    g_interp_bridge_pc_hook = NULL;
    interp_bridge_set_master_deadline(0);
    r.steps = g_s19_steps;
    r.resume = interp_bridge_lle_resume_pc();
    r.a = g_c.A;
    r.site = -1;
    { InterpResumeEvent e;
      const uint64_t n = interp_bridge_resume_total();
      if (n > ev0 && interp_bridge_resume_get(n - 1, &e)) r.site = e.site; }
    return r;
}

/* Interrupt poll timing: the 65816 polls at the start of each instruction's
 * last cycle, and CLI, SEI, REP, SEP and PLP write I after that poll (bsnes
 * wdc65816/instructions-other.cpp:94-118,214-220). RTI pulls P before its
 * last cycle (instructions-pc.cpp:105-119). One whole-program run of `code`
 * at $00:8900, native mode; `raise_at` raises the IRQ line as the
 * instruction there starts (so the poll after it sees the line), 0 = the
 * line is up from the start. Returns the resume PC and the exit site. */
static uint32_t g_irq_raise_at;
static void irq_raise_hook(uint32_t pc24, int m, int x) {
    (void)m; (void)x;
    if (g_irq_raise_at && (pc24 & 0xFFFFFFu) == g_irq_raise_at) g_test_snes.inIrq = true;
}
static uint32_t irq_poll_run(const uint8_t *code, int len, int i_flag,
                             uint32_t raise_at, uint8_t pulled_p, int *site) {
    memset(RAM, 0, MEMSZ); init_cpu();
    g_c.emulation = 0; g_c._flag_I = (uint8)(i_flag ? 1 : 0);
    cpu_mirrors_to_p(&g_c);
    load(0x8900, code, len);
    /* PLP/RTI pull P from $0200; RTI then returns to $00:8A00 (NOPs). */
    RAM[0x0200] = pulled_p; RAM[0x0201] = 0x00; RAM[0x0202] = 0x8A; RAM[0x0203] = 0x00;
    memset(&RAM[0x8A00], 0xEA, 16);
    interp_bridge_reset_dynamic_cache();
    interp_bridge_clear_idle_polls();
    interp_bridge_irq_poll_reset();
    g_test_snes.inIrq = raise_at == 0;
    g_irq_raise_at = raise_at;
    g_c.master_cycles = 1000;
    interp_bridge_set_master_deadline(1000 + 50000);
    const uint64_t ev0 = interp_bridge_resume_total();
    g_interp_bridge_pc_hook = irq_raise_hook;
    (void)interp_bridge_run_until_quiescent(&g_c, 0x008900);
    g_interp_bridge_pc_hook = NULL;
    interp_bridge_set_master_deadline(0);
    g_irq_raise_at = 0;
    g_test_snes.inIrq = false;
    *site = -1;
    { InterpResumeEvent e;
      const uint64_t n = interp_bridge_resume_total();
      if (n > ev0 && interp_bridge_resume_get(n - 1, &e)) *site = e.site; }
    return interp_bridge_lle_resume_pc();
}
static uint8_t *g_cart_rom_saved;

/* S30: idle-loop fast-forward (docs/IDLE_POLL.md, "Table loops"). Each case
 * runs a loop whole-program to a master deadline twice: spinning (no table)
 * and with a table entry for it. Everything a skip must reproduce is
 * recorded: exit, resume PC and site, master clock (the IRQ entry clock for an
 * IRQ exit), cycles, registers, open bus, refresh stalls, APU flushes and the
 * APU time they carried, memory. */
static IdleLoopStep g_ff_steps[8];
static IdleLoopEntry g_ff_entry;
static IdleLoopTable g_ff_table = { &g_ff_entry, 1, g_ff_steps };
static uint32_t ff_hash(const uint8_t *p, unsigned n) {
    uint32_t h = 0x811C9DC5u;
    for (unsigned i = 0; i < n; i++) h = (h ^ p[i]) * 0x01000193u;
    return h;
}
/* The entry the recompiler emits for `code` at $00:8900 (tests/v2/
 * test_idle_loops.py checks the scanner produces these steps). */
static void ff_entry(const uint8_t *code, unsigned len, uint8_t mx,
                     const IdleLoopStep *steps, unsigned n) {
    memcpy(g_ff_steps, steps, n * sizeof *steps);
    g_ff_entry.rom_offset = 0x008900u;
    g_ff_entry.hash = ff_hash(code, len);
    g_ff_entry.first_step = 0;
    g_ff_entry.mx = mx;
    g_ff_entry.len = (uint8_t)len;
    g_ff_entry.n_steps = (uint8_t)n;
}
typedef struct {
    int rc, site; uint64_t master, cycles; uint32_t resume;
    uint16_t a, x, y, s; uint8_t p, open_bus;
    unsigned flushes, interpreted; uint64_t stalls; double apu;
    uint32_t ram_sum; uint64_t skipped, mismatches;
} FfRun;
static int g_ff_ram;   /* 1: the loop runs from a copy in WRAM ($7E:2000), its ROM source at $00:8900; 2: the copy has one byte changed */
static struct { int i, m, x; uint16_t d, xr, sp; uint64_t span, irq_at, hdma_at, hdma_stall;
                uint16_t start; uint32_t hdma_store; uint64_t hdma_then; } g_ff;
static FfRun ff_run(const uint8_t *code, int len, int table) {
    FfRun r; memset(&r, 0, sizeof r);
    memset(RAM, 0, MEMSZ); init_cpu();
    g_c.emulation = 0; g_c._flag_I = (uint8)g_ff.i;
    g_c.m_flag = (uint8)g_ff.m; g_c.x_flag = (uint8)g_ff.x;
    g_c.D = g_ff.d; g_c.X = g_ff.xr;
    if (g_ff.sp) g_c.S = g_ff.sp;
    cpu_mirrors_to_p(&g_c);
    load(0x8900, code, len);
    RAM[0x2140] = 0xAA;                       /* an APU port that reads non-zero */
    RAM[0x7E2000] = 0;
    uint8_t *const saved_ram = g_test_snes.ram;
    const uint32_t saved_rom_size = g_test_cart.romSize;
    if (g_ff_ram) {
        memcpy(RAM + 0x7E2000, code, (size_t)len);
        if (g_ff_ram == 2) RAM[0x7E2001] ^= 1u;
        g_test_snes.ram = RAM + 0x7E0000;
        g_test_cart.romSize = 0x10000;
    }
    interp_bridge_reset_dynamic_cache();
    interp_bridge_select_idle_loops(table ? &g_ff_table : NULL);
    g_c.master_cycles = 1000;
    g_test_snes.beamMasterLast = 1000;
    g_test_snes.inIrq = false;
    g_test_snes.apuCatchupCycles = 0;
    g_test_irq_master = g_ff.irq_at;
    g_test_stall_at = g_ff.hdma_at ? g_ff.hdma_at : UINT64_MAX;
    g_test_stall_clocks = (uint32_t)g_ff.hdma_stall;
    g_test_refresh_upto = 0; g_test_refresh_stalls = 0;
    interp_bridge_set_master_deadline(1000 + g_ff.span);
    InterpIdleFfStats st0, st1;
    interp_bridge_idle_ff_stats(&st0);
    const unsigned syncs0 = g_relative_syncs;
    const uint64_t ev0 = interp_bridge_resume_total();
    g_test_stall_store = g_ff.hdma_store;
    g_test_stall_then = g_ff.hdma_then ? g_ff.hdma_then : UINT64_MAX;
    g_s18_steps = 0;
    g_interp_bridge_pc_hook = s18_count;
    r.rc = interp_bridge_run_until_quiescent(&g_c, g_ff_ram ? 0x7E2000u : 0x008900u + g_ff.start);
    g_interp_bridge_pc_hook = NULL;
    interp_bridge_set_master_deadline(0);
    interp_bridge_select_idle_loops(NULL);
    g_test_snes.ram = saved_ram; g_test_cart.romSize = saved_rom_size;
    interp_bridge_idle_ff_stats(&st1);
    cpu_mirrors_to_p(&g_c);
    r.master = g_c.master_cycles; r.cycles = g_c.cycles;
    r.resume = interp_bridge_lle_resume_pc();
    r.site = -1;
    { InterpResumeEvent e;
      const uint64_t n = interp_bridge_resume_total();
      if (n > ev0 && interp_bridge_resume_get(n - 1, &e)) r.site = e.site; }
    r.a = g_c.A; r.x = g_c.X; r.y = g_c.Y; r.s = g_c.S; r.p = g_c.P;
    r.open_bus = g_c.open_bus;
    r.flushes = g_relative_syncs - syncs0; r.interpreted = g_s18_steps;
    r.stalls = g_test_refresh_stalls; r.apu = g_test_snes.apuCatchupCycles;
    for (uint32_t i = 0; i < 0x2000; i++) r.ram_sum = r.ram_sum * 31u + RAM[i];
    for (uint32_t i = 0; i < 0x20000; i++) r.ram_sum = r.ram_sum * 31u + RAM[0x7E0000 + i];
    r.skipped = st1.iterations - st0.iterations;
    r.mismatches = st1.model_mismatches - st0.model_mismatches;
    g_test_irq_master = 0; g_test_stall_at = UINT64_MAX; g_test_snes.inIrq = false;
    g_test_stall_store = 0; g_test_stall_then = UINT64_MAX;
    return r;
}
static int ff_same(const FfRun *a, const FfRun *b) {
    return a->rc == b->rc && a->site == b->site && a->master == b->master &&
           a->cycles == b->cycles && a->resume == b->resume && a->a == b->a &&
           a->x == b->x && a->y == b->y && a->s == b->s && a->p == b->p &&
           a->open_bus == b->open_bus && a->flushes == b->flushes &&
           a->stalls == b->stalls && a->apu == b->apu && a->ram_sum == b->ram_sum;
}
static void ff_print(const char *what, const FfRun *r) {
    printf("    %s: rc=%d site=%d master=%llu cycles=%llu resume=$%06X A=%04X "
           "P=%02X flushes=%u stalls=%llu apu=%.6f interpreted=%u skipped=%llu\n",
           what, r->rc, r->site, (unsigned long long)r->master,
           (unsigned long long)r->cycles, (unsigned)r->resume, r->a, r->p,
           r->flushes, (unsigned long long)r->stalls, r->apu, r->interpreted,
           (unsigned long long)r->skipped);
}
/* Spinning and fast-forwarded must be identical; `skips` says whether the
 * table run must have skipped (1, or 2 for any skip), must not have (0), or
 * either (-1). */
static void ff_case(const char *what, const uint8_t *code, int len, int skips) {
    const FfRun spin = ff_run(code, len, 0);
    const FfRun ff = ff_run(code, len, 1);
    const int same = ff_same(&spin, &ff);
    if (!same) { ff_print("spin", &spin); ff_print("ff", &ff); }
    CHECK(same, "%s: fast-forward differs from spinning", what);
    CHECK(spin.skipped == 0 && ff.mismatches == 0,
          "%s: spinning skipped %llu, table model mismatches %llu", what,
          (unsigned long long)spin.skipped, (unsigned long long)ff.mismatches);
    if (skips < 0) {
    } else if (skips == 2)
        CHECK(ff.skipped > 0, "%s: exp some skips", what);
    else if (skips)
        CHECK(ff.skipped > 0 && ff.interpreted * 4 < spin.interpreted,
              "%s: skipped %llu iterations, interpreted %u of %u", what,
              (unsigned long long)ff.skipped, ff.interpreted, spin.interpreted);
    else
        CHECK(ff.skipped == 0 && ff.interpreted == spin.interpreted,
              "%s: exp no skip, skipped %llu", what, (unsigned long long)ff.skipped);
}

/* S8r's suspend: the compiled root yields at an IRQ deadline before S8R_PC
 * and leaves a resume record for its frame at S8R_ENTRY_S. */
static void s30_suspend_compiled_frame(void) {
    memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
    g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
    g_s8r_frame = 1; g_s8r_first_poll_fired = 0;
    g_test_irq_latch = 151;
    interp_bridge_set_master_deadline(1000000);
    interp_bridge_set_irq_deadline(test_next_irq_latch);
    static const uint8_t scheduler[] = {0x22,0x00,0x81,0x00};   /* JSL the compiled root */
    load(0x8000, scheduler, sizeof scheduler);
    const int rc = interp_bridge_run_until_quiescent(&g_c, 0x008000);
    interp_bridge_set_irq_deadline(NULL);
    interp_bridge_set_master_deadline(0);
    g_s8r_frame = 0; g_test_irq_latch = 0;
    CHECK(rc == 1 && interp_bridge_lle_resume_pc() == S8R_PC && g_c.S == S8R_ENTRY_S,
          "suspend: rc=%d resume=$%06X S=%04X", rc,
          (unsigned)interp_bridge_lle_resume_pc(), g_c.S);
}

typedef struct { uint64_t it, master, cycles, stalls; uint16_t a; uint8_t p, open_bus; uint32_t sum; double apu; } BeamRun;
/* From the head of a beam loop in the state a lap leaves (A = 0: no bit seen), optionally through the compiled back edge's wait, then
 * the interpreter to the deadline, resumed at each yield of the quiescent detector. */
static BeamRun beam_run(const uint8_t *code, int len, int wait) {
    BeamRun r; memset(&r, 0, sizeof r);
    memset(RAM, 0, MEMSZ); init_cpu();
    g_c.emulation = 0; g_c._flag_I = 1; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c);
    load(0x8900, code, len);
    RAM[0x2140] = 0xAA;
    interp_bridge_reset_dynamic_cache();
    g_c.master_cycles = 1000; g_test_snes.beamMasterLast = 1000;
    g_test_snes.apuCatchupCycles = 0; g_test_snes.inIrq = false;
    g_test_irq_master = 0; g_test_stall_at = UINT64_MAX;
    g_test_refresh_upto = 0; g_test_refresh_stalls = 0;
    interp_bridge_set_master_deadline(1000 + g_ff.span);
    if (wait) {
        interp_bridge_select_idle_loops(&g_ff_table);
        r.it = interp_bridge_beam_wait(&g_c, 0x008900);
    }
    interp_bridge_select_idle_loops(NULL);
    uint32_t pc = 0x008900;
    for (int guard = 0; guard < 100000; guard++) {
        const int rc = interp_bridge_run_until_quiescent(&g_c, pc);
        (void)rc;
        const uint32_t resume = interp_bridge_lle_resume_pc();
        if (g_c.master_cycles >= 1000 + g_ff.span || !resume) break;
        pc = resume;
    }
    interp_bridge_set_master_deadline(0);
    cpu_mirrors_to_p(&g_c);
    r.master = g_c.master_cycles; r.cycles = g_c.cycles; r.a = g_c.A; r.p = g_c.P; r.open_bus = g_c.open_bus;
    r.stalls = g_test_refresh_stalls; r.apu = g_test_snes.apuCatchupCycles;
    for (uint32_t i = 0; i < 0x2000; i++) r.sum = r.sum * 31u + RAM[i];
    for (uint32_t i = 0; i < 0x20000; i++) r.sum = r.sum * 31u + RAM[0x7E0000 + i];
    return r;
}
/* S38: the beam wait (snes/beam_wait_bridge.inc). Each loop form on $4210-$4212, run to a deadline stepped (no table) and with the
 * table, through the interpreter's idle path, and from the compiled tier's back edge (interp_bridge_beam_wait): the same clock,
 * registers, flags, open bus and memory at the end; the exit edge is a fixed number of INCs before the deadline, so any clock
 * difference at the edge changes the memory. */
static void beam_wait_cases(void) {
    static const struct {
        const char *name; uint8_t code[16]; unsigned len, loop;      /* len: with the exit tail; loop: bytes of the loop */
        IdleLoopStep steps[4]; unsigned n; uint16_t reg; uint8_t bit; int fall;
    } forms[] = {
        { "vblank wait (LDA $4212 / BPL)", {0xAD,0x12,0x42, 0x10,0xFB, 0xE6,0x10, 0x80,0xFC}, 9, 5,
          { { 0, 0xAD, 3, 4, 0, 1, SNES_MODE_ABS, 0x4212 }, { 3, 0x10, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } }, 2, 0x4212, 0x80, 0 },
        { "hblank wait (LDA $4212 / AND #$40 / BEQ)", {0xAD,0x12,0x42, 0x29,0x40, 0xF0,0xF9, 0xE6,0x10, 0x80,0xFC}, 11, 7,
          { { 0, 0xAD, 3, 4, 0, 1, SNES_MODE_ABS, 0x4212 }, { 3, 0x29, 2, 2, 0, 0, 255, 0 }, { 5, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } }, 3, 0x4212, 0x40, 0 },
        { "joypad busy wait (LDA $4212 / AND #$01 / BNE)", {0xAD,0x12,0x42, 0x29,0x01, 0xD0,0xF9, 0xE6,0x10, 0x80,0xFC}, 11, 7,
          { { 0, 0xAD, 3, 4, 0, 1, SNES_MODE_ABS, 0x4212 }, { 3, 0x29, 2, 2, 0, 0, 255, 0 }, { 5, 0xD0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } }, 3, 0x4212, 0x01, 1 },
        { "BIT wait (BIT $4212 / BPL)", {0x2C,0x12,0x42, 0x10,0xFB, 0xE6,0x10, 0x80,0xFC}, 9, 5,
          { { 0, 0x2C, 3, 4, 0, 1, SNES_MODE_ABS, 0x4212 }, { 3, 0x10, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } }, 2, 0x4212, 0x80, 0 },
        { "RDNMI wait (LDA $4210 / BPL)", {0xAD,0x10,0x42, 0x10,0xFB, 0xE6,0x10, 0x80,0xFC}, 9, 5,
          { { 0, 0xAD, 3, 4, 0, 1, SNES_MODE_ABS, 0x4210 }, { 3, 0x10, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } }, 2, 0x4210, 0x80, 0 },
        { "TIMEUP wait (LDA $4211 / BPL)", {0xAD,0x11,0x42, 0x10,0xFB, 0xE6,0x10, 0x80,0xFC}, 9, 5,
          { { 0, 0xAD, 3, 4, 0, 1, SNES_MODE_ABS, 0x4211 }, { 3, 0x10, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } }, 2, 0x4211, 0x80, 0 },
    };
    printf("[S38] the beam wait: skipped is the same as stepped at the exit edge\n");
    g_cart_rom_saved = g_test_cart.rom;
    g_test_cart.rom = RAM;
    g_test_refresh_lines = 0;
    g_test_refresh_point = 1000 + 100000000ull;    /* the refresh is at the beam (the wait needs that), none inside the runs */
    memset(&g_ff, 0, sizeof g_ff);
    g_ff.i = 1; g_ff.m = 1; g_ff.x = 1;
    for (unsigned f = 0; f < sizeof forms / sizeof *forms; f++) {
        ff_entry(forms[f].code, forms[f].loop, 3, forms[f].steps, forms[f].n);
        g_beam.on = 1; g_beam.reg = forms[f].reg; g_beam.bit = forms[f].bit; g_beam.fall = forms[f].fall;
        for (unsigned k = 0; k < 40; k++) {
            char what[96];
            snprintf(what, sizeof what, "%s, edge +%u", forms[f].name, 3000u + 7u * k);
            g_beam.edge = 1000 + 3000 + 7u * k;
            g_ff.span = 3000 + 7u * k + 400;
            ff_case(what, forms[f].code, (int)forms[f].len, forms[f].reg == 0x4212 ? 1 : 0);
        }
        /* A far edge: the whole run is skipped but for the margin; the deadline bounds it, never the edge. */
        /* $4210 and $4211 are not continuous reads: the quiescent detector owns those polls in the interpreter. */
        g_beam.edge = 1000 + 900000; g_ff.span = 50003;
        ff_case(forms[f].name, forms[f].code, (int)forms[f].len, forms[f].reg == 0x4212 ? 1 : 0);
        /* The compiled tier's back edge: from the head after a lap, then the interpreter to the deadline. The stepped reference is
         * the interpreter alone, resumed whenever the quiescent detector yields ($4210/$4211 polls are its own). */
        for (unsigned k = 0; k < 24; k++) {
            g_beam.edge = 1000 + 5000 + 5u * k; g_ff.span = 5000 + 5u * k + 500;
            BeamRun ref = beam_run(forms[f].code, (int)forms[f].len, 0);
            BeamRun got = beam_run(forms[f].code, (int)forms[f].len, 1);
            CHECK(got.it > 0 && ref.it == 0 && got.master == ref.master && got.cycles == ref.cycles && got.a == ref.a && got.p == ref.p &&
                  got.open_bus == ref.open_bus && got.sum == ref.sum && got.stalls == ref.stalls &&
                  fabs(got.apu - ref.apu) <= 1e-9 * (ref.apu + 1.0),
                  "%s compiled entry, edge +%u: skipped %llu master %llu/%llu cyc %llu/%llu A %04X/%04X P %02X/%02X bus %02X/%02X ram %08X/%08X apu %.17g/%.17g",
                  forms[f].name, 5000u + 5u * k, (unsigned long long)got.it, (unsigned long long)got.master, (unsigned long long)ref.master,
                  (unsigned long long)got.cycles, (unsigned long long)ref.cycles, got.a, ref.a, got.p, ref.p, got.open_bus, ref.open_bus,
                  got.sum, ref.sum, got.apu, ref.apu);
        }
    }
    /* A bit the loop does not test: no skip is claimed past a change of another bit's edge, and a loop on another register is not hooked. */
    g_beam.on = 1; g_beam.reg = 0x4212; g_beam.bit = 0x40; g_beam.fall = 0; g_beam.edge = 1000 + 30000;
    ff_entry(forms[0].code, forms[0].loop, 3, forms[0].steps, forms[0].n);
    g_ff.span = 40000;
    { /* bounded by the deadline alone: the same end state; the flush count may split the APU time at another point (as for the port wait) */
      const FfRun spin = ff_run(forms[0].code, (int)forms[0].len, 0);
      FfRun ff = ff_run(forms[0].code, (int)forms[0].len, 1);
      ff.flushes = spin.flushes;
      if (fabs(ff.apu - spin.apu) <= 1e-9 * spin.apu) ff.apu = spin.apu;
      CHECK(ff_same(&spin, &ff) && ff.skipped > 0, "tested bit never changes: skipped %llu", (unsigned long long)ff.skipped); }
    g_test_refresh_point = UINT64_MAX;
    ff_case("refresh not at the beam", forms[0].code, (int)forms[0].len, 0);
    g_beam.on = 0;
    g_test_cart.rom = g_cart_rom_saved;
    g_ff.span = 50000;
}
/* The skipped laps on a board whose SA-1 reads the S-CPU's log: the repeat entry is the log of the stepped laps, with the same end state. */
static void sa1_repeat_cases(void) {
    static const uint8_t wait_dp[] = {0xA5,0x10, 0xF0,0xFC};          /* LDA $10 / BEQ */
    static const IdleLoopStep steps[] = {
        { 0, 0xA5, 2, 3, IDLE_STEP_DP, 1, SNES_MODE_DP, 0x10 },
        { 2, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 },
    };
    static const uint64_t spans[] = { 1500, 4000, 9001, 20011 };
    static const uint64_t refresh_at[] = { 1000 + 100000000ull, 1000 + 2500, 1000 + 3333 };
    printf("[S30] skipped laps on an SA-1 board: the repeat entry is the stepped laps' log\n");
    g_cart_rom_saved = g_test_cart.rom;
    g_test_cart.rom = RAM;
    g_test_refresh_lines = 0;
    memset(&g_ff, 0, sizeof g_ff);
    g_ff.i = 1; g_ff.m = 1; g_ff.x = 1;
    ff_entry(wait_dp, sizeof wait_dp, 3, steps, 2);
    const Cart saved = g_test_cart;
    g_test_cart_ptr = &g_test_cart;
    g_test_cart.sa1 = (Sa1 *)(void *)&g_test_cart_sa1_placeholder;
    g_test_cart.logPublishes = true;
    g_test_cart.noteCpuCycle = note_cpu_cycle;
    g_test_cart.noteCpuPattern = note_cpu_pattern;
    g_test_halt_note = true;
    memset(RAM, 0, MEMSZ); init_cpu();
    { static const uint8_t code[] = {0xEA, 0x60};
      load(0x8000, code, sizeof code); g_c.PB = 0; (void)interp_bridge_run(&g_c, 0x008000); }
    static struct { uint64_t start; uint32_t length, address; int kind; } ref[16384];
    for (unsigned r = 0; r < sizeof refresh_at / sizeof *refresh_at; r++)
        for (unsigned k = 0; k < sizeof spans / sizeof *spans; k++) {
            g_test_refresh_point = refresh_at[r];
            g_ff.span = spans[k];
            g_sync_n = 0;
            const FfRun spin = ff_run(wait_dp, sizeof wait_dp, 0);
            const unsigned n_ref = g_sync_n;
            memcpy(ref, g_sync_log, (n_ref < 16384 ? n_ref : 16384) * sizeof ref[0]);
            g_sync_n = 0; g_rep_calls = 0; g_rep_laps = 0;
            const FfRun ff = ff_run(wait_dp, sizeof wait_dp, 1);
            const int same = ff_same(&spin, &ff);
            CHECK(same && ff.skipped > 0 && g_rep_calls > 0 && g_rep_laps == ff.skipped,
                  "SA-1 repeat, refresh +%llu, span %llu: same end state %d, skipped %llu, repeat entries %u with %llu laps",
                  (unsigned long long)(refresh_at[r] - 1000), (unsigned long long)spans[k], same,
                  (unsigned long long)ff.skipped, g_rep_calls, (unsigned long long)g_rep_laps);
            CHECK(g_sync_n == n_ref && n_ref < 16384 && !memcmp(ref, g_sync_log, n_ref * sizeof ref[0]),
                  "SA-1 repeat, refresh +%llu, span %llu: the log has %u entries, stepped %u, same %d",
                  (unsigned long long)(refresh_at[r] - 1000), (unsigned long long)spans[k], g_sync_n, n_ref,
                  g_sync_n == n_ref && !memcmp(ref, g_sync_log, n_ref * sizeof ref[0]));
        }
    g_test_cart = saved;
    g_test_refresh_point = UINT64_MAX;
    g_test_halt_note = false;
    g_test_cart.rom = g_cart_rom_saved;
    g_ff.span = 50000;
}
/* A halt (HDMA, a general DMA) that starts after an instruction's own cycles, logged after the fetch that follows the instruction: the
 * log stands ahead of the clock by that fetch, and the first cycle of what runs next moves back to it. A wait loop met there is not
 * skipped (a repeat entry laid from the clock would start before the log's end): the head steps once, the skip comes at the next
 * visit, and the log the loop leaves is in start order, the same as the stepped laps'. */
static void sa1_early_cases(void) {
    static const uint8_t code[] = {0xA5,0x10, 0xF0,0xFC};            /* LDA $10 / BEQ */
    static const IdleLoopStep steps[] = {
        { 0, 0xA5, 2, 3, IDLE_STEP_DP, 1, SNES_MODE_DP, 0x10 },
        { 2, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 },
    };
    printf("[S30] a wait loop after a halt that follows the predicted fetch: the log stays in start order\n");
    g_cart_rom_saved = g_test_cart.rom;
    g_test_cart.rom = RAM;
    g_test_refresh_lines = 0;
    memset(&g_ff, 0, sizeof g_ff);
    g_ff.i = 1; g_ff.m = 1; g_ff.x = 1;
    ff_entry(code, sizeof code, 3, steps, 2);
    const Cart saved = g_test_cart;
    g_test_cart_ptr = &g_test_cart;
    g_test_cart.sa1 = (Sa1 *)(void *)&g_test_cart_sa1_placeholder;
    g_test_cart.logPublishes = true;
    g_test_cart.noteCpuCycle = note_cpu_cycle;
    g_test_cart.noteCpuPattern = note_cpu_pattern;
    g_test_halt_note = true;
    g_test_refresh_point = 1000 + 100000000ull;
    g_ff.span = 4000;
    static struct { uint64_t start; uint32_t length, address; int kind; } ref[16384];
    for (unsigned k = 0; k < 4; k++) {
        /* the second lap's own cycles end at 1092 (the closing branch is its last; the skip comes at the head after it); the halt starts after the fetch that follows it
         * (8 clocks), the stall is 24 and up */
        g_ff.hdma_at = 1000 + 92; g_ff.hdma_stall = 24 + 6 * k; g_test_halt_after = 8;
        g_sync_n = 0;
        const FfRun spin = ff_run(code, sizeof code, 0);
        const unsigned n_ref = g_sync_n;
        memcpy(ref, g_sync_log, (n_ref < 16384 ? n_ref : 16384) * sizeof ref[0]);
        g_sync_n = 0; g_rep_calls = 0; g_rep_laps = 0;
        const FfRun ff = ff_run(code, sizeof code, 1);
        /* start order, as the cart's append point checks it; a cycle that repeats the anticipated fetch is that entry, confirmed */
        unsigned disorder = 0;
        uint64_t last = 0, pred_at = UINT64_MAX;
        for (unsigned i = 0; i < g_sync_n && i < 16384; i++) {
            if (g_sync_log[i].kind == SA1_CPU_CYCLE_HALT) continue;
            if (g_sync_log[i].kind == SA1_CPU_CYCLE_BUS && g_sync_log[i].start == pred_at) { pred_at = UINT64_MAX; continue; }
            if (g_sync_log[i].start < last) disorder++;
            last = g_sync_log[i].start;
            pred_at = g_sync_log[i].kind == SA1_CPU_CYCLE_NEXT ? g_sync_log[i].start : UINT64_MAX;
        }
        CHECK(ff_same(&spin, &ff) && ff.skipped > 0 && g_rep_calls > 0,
              "halt %u: same end state %d, skipped %llu, repeat entries %u", k, ff_same(&spin, &ff),
              (unsigned long long)ff.skipped, g_rep_calls);
        CHECK(!disorder, "halt %u: %u entries start before the one before them", k, disorder);
        CHECK(g_sync_n == n_ref && !memcmp(ref, g_sync_log, n_ref * sizeof ref[0]),
              "halt %u: the log has %u entries, stepped %u", k, g_sync_n, n_ref);
    }
    g_test_cart = saved;
    g_test_refresh_point = UINT64_MAX;
    g_test_halt_note = false;
    g_test_cart.rom = g_cart_rom_saved;
    g_ff.span = 50000; g_ff.hdma_at = 0; g_ff.hdma_stall = 0; g_test_halt_after = 0;
}
static void idle_loop_ff_cases(void) {
    static const uint8_t wait_dp[] = {0xA5,0x10, 0xF0,0xFC};          /* LDA $10 / BEQ */
    static const IdleLoopStep wait_dp_steps[] = {
        { 0, 0xA5, 2, 3, IDLE_STEP_DP, 1, SNES_MODE_DP, 0x10 },
        { 2, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 },
    };
    g_cart_rom_saved = g_test_cart.rom;
    g_test_cart.rom = RAM;
    g_test_refresh_lines = 1;
    memset(&g_ff, 0, sizeof g_ff);
    g_ff.i = 1; g_ff.m = 1; g_ff.x = 1;

    printf("[S30] idle-loop fast-forward: same as spinning to each deadline\n");
    ff_entry(wait_dp, sizeof wait_dp, 3, wait_dp_steps, 2);
    { static const uint64_t spans[] = {700, 5000, 12345, 20011, 50000, 50003, 151564};
      for (unsigned k = 0; k < sizeof spans / sizeof *spans; k++) {
          char what[64]; snprintf(what, sizeof what, "deadline +%llu", (unsigned long long)spans[k]);
          g_ff.span = spans[k];
          ff_case(what, wait_dp, sizeof wait_dp, spans[k] < 1000 ? 2 : 1);
      } }

    printf("[S30] a RAM copy of a table loop is taken (its bytes match the ROM source), a modified copy is not\n");
    g_ff.span = 50000;
    g_ff_ram = 1; ff_case("RAM copy", wait_dp, sizeof wait_dp, 1);
    g_ff_ram = 2; ff_case("modified RAM copy", wait_dp, sizeof wait_dp, 0);
    g_ff_ram = 0;

    printf("[S30] the H-IRQ is taken at the same boundary and clock\n");
    g_test_snes.hIrqEnabled = true;
    g_ff.i = 0; g_ff.span = 50000;
    { static const uint64_t at[] = {7001, 7020, 7021, 31337};
      for (unsigned k = 0; k < sizeof at / sizeof *at; k++) {
          char what[64]; snprintf(what, sizeof what, "H-IRQ at +%llu", (unsigned long long)at[k]);
          g_ff.irq_at = 1000 + at[k];
          ff_case(what, wait_dp, sizeof wait_dp, 1);
          const FfRun r = ff_run(wait_dp, sizeof wait_dp, 1);
          CHECK(r.site == INTERP_RESUME_SITE_IRQ_PENDING && r.master >= g_ff.irq_at,
                "%s: exp an IRQ exit, site=%d", what, r.site);
      } }
    /* With I set the latch still bounds a skip (it stops the beam walk), and
     * the run goes on to the deadline; once latched, nothing more is skipped. */
    g_ff.i = 1; g_ff.irq_at = 1000 + 9000;
    ff_case("H-IRQ armed, I set", wait_dp, sizeof wait_dp, 2);
    g_ff.irq_at = 0;
    g_test_snes.hIrqEnabled = false;

    printf("[S30] an HDMA stall lands at the same boundary\n");
    g_ff.hdma_at = 1000 + 9000; g_ff.hdma_stall = 120;
    ff_case("HDMA stall", wait_dp, sizeof wait_dp, 1);
    /* A stall longer than the margin, then an IRQ: charged late, it would put
     * the IRQ at another boundary. */
    g_test_snes.hIrqEnabled = true; g_ff.i = 0;
    g_ff.hdma_stall = 1000;
    { static const uint64_t at[] = {9400, 9900, 10003, 10150};
      for (unsigned k = 0; k < sizeof at / sizeof *at; k++) {
          char what[64]; snprintf(what, sizeof what, "HDMA stall, H-IRQ at +%llu", (unsigned long long)at[k]);
          g_ff.irq_at = 1000 + at[k];
          ff_case(what, wait_dp, sizeof wait_dp, 1);
      } }
    g_test_snes.hIrqEnabled = false; g_ff.i = 1; g_ff.irq_at = 0;
    g_ff.hdma_at = 0; g_ff.hdma_stall = 0;

    printf("[S30] the step cap before the deadline\n");
    g_ff.span = 200000000;
    { const FfRun r = ff_run(wait_dp, sizeof wait_dp, 1);
      ff_case("step cap", wait_dp, sizeof wait_dp, 1);
      CHECK(r.site == INTERP_RESUME_SITE_STEP_CAP, "step cap: site=%d", r.site); }
    g_ff.span = 50000;

    printf("[S30] per-step costs: 16-bit read, D.l != 0, page-crossing index, ROM read\n");
    { static const IdleLoopStep m16[] = {
          { 0, 0xA5, 2, 4, IDLE_STEP_DP, 2, SNES_MODE_DP, 0x10 },
          { 2, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } };
      g_ff.m = 0;
      ff_entry(wait_dp, sizeof wait_dp, 1, m16, 2);
      ff_case("16-bit LDA dp", wait_dp, sizeof wait_dp, 1);
      g_ff.m = 1; }
    { static const uint8_t code[] = {0xA5,0x0F, 0xF0,0xFC};         /* LDA $0F, D=$0001 */
      static const IdleLoopStep st[] = {
          { 0, 0xA5, 2, 3, IDLE_STEP_DP, 1, SNES_MODE_DP, 0x0F },
          { 2, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } };
      g_ff.d = 0x0001;
      ff_entry(code, sizeof code, 3, st, 2);
      ff_case("D.l != 0", code, sizeof code, 1);
      g_ff.d = 0; }
    { static const uint8_t code[] = {0xBD,0xF0,0x88, 0xC5,0x12, 0xF0,0xF9}; /* LDA $88F0,X / CMP $12 / BEQ */
      static const IdleLoopStep st[] = {
          { 0, 0xBD, 3, 4, IDLE_STEP_XCROSS | IDLE_STEP_INDEX_X, 1, SNES_MODE_ABS_X, 0x88F0 },
          { 3, 0xC5, 2, 3, IDLE_STEP_DP, 1, SNES_MODE_DP, 0x12 },
          { 5, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } };
      g_ff.xr = 0x20;                    /* $88F0 + $20 crosses into $8910 (ROM) */
      ff_entry(code, sizeof code, 3, st, 3);
      ff_case("abs,X across a page, ROM", code, sizeof code, 1);
      g_ff.xr = 0; }

    printf("[S30] margin: none needed for exactness, a late stop is caught\n");
    ff_entry(wait_dp, sizeof wait_dp, 3, wait_dp_steps, 2);
    interp_bridge_idle_ff_set_margin(0);
    ff_case("margin 0", wait_dp, sizeof wait_dp, 1);
    interp_bridge_idle_ff_set_margin(-1);
    /* Without refresh an iteration is 46 clocks (LDA 24, BEQ 22): deadlines
     * 10 clocks into one make spinning stop after the LDA, mid-iteration. */
    g_test_refresh_lines = 0;
    { int differs = 0;
      static const uint64_t spans[] = {46 * 100 + 10, 46 * 300 + 10, 46 * 437 + 10, 46 * 1000 + 10};
      for (unsigned k = 0; k < sizeof spans / sizeof *spans; k++) {
          g_ff.span = spans[k];
          const FfRun a = ff_run(wait_dp, sizeof wait_dp, 0);
          const FfRun b = ff_run(wait_dp, sizeof wait_dp, 1);
          differs += !ff_same(&a, &b);
      }
      g_test_snes.hIrqEnabled = true; g_ff.i = 0; g_ff.span = 50000;
      g_ff.irq_at = 1000 + 46 * 150 + 10;
      { const FfRun a = ff_run(wait_dp, sizeof wait_dp, 0);
        const FfRun b = ff_run(wait_dp, sizeof wait_dp, 1);
        CHECK(!ff_same(&a, &b), "a skip that ends past the IRQ latch must differ"); }
      g_test_snes.hIrqEnabled = false; g_ff.i = 1; g_ff.irq_at = 0;
      CHECK(differs == 4, "a skip that ends past the deadline must differ (%d of 4)", differs); }
    /* A skip runs no opcode at its own step or at the steps it covers, so
     * their slots must say so. The run starts in 16-bit A (REP), where the
     * table entry does not apply: every step is interpreted, the head on even
     * steps. An HDMA write of 1 to $10 ends the wait; the STZ resets the step
     * count and the loop comes back in 8-bit A, its head again on even steps,
     * so the slots still hold the 16-bit steps with the same step numbers and
     * PCs. A second HDMA stall just after leaves room for one skipped
     * iteration; once it is past, the run comes back to the head with the
     * skip's step (and the step after it, written before the reset) one
     * iteration back and room for more. They must never pass for an iteration
     * that just ran: no model mismatch is recorded and the run equals
     * spinning. */
    interp_bridge_idle_ff_set_margin(0);
    { static const uint8_t code[] = {0xA5,0x10, 0xF0,0xFC,            /* LDA $10 / BEQ */
                                     0x64,0x10, 0xE2,0x20,            /* STZ $10 / SEP #$20 */
                                     0x80,0xF6,                       /* BRA $8900 */
                                     0xC2,0x20, 0x80,0xF2};           /* start: REP #$20 / BRA $8900 */
      ff_entry(wait_dp, sizeof wait_dp, 3, wait_dp_steps, 2);
      g_ff.start = 10; g_ff.hdma_store = 0x10;
      g_ff.hdma_at = 1000 + 48 * 20 + 5; g_ff.hdma_stall = 0;
      g_ff.span = 5000;
      for (uint64_t then = 300; then < 480; then++) {
          char what[64]; snprintf(what, sizeof what, "after a reset, stall at +%llu", (unsigned long long)then);
          g_ff.hdma_then = g_ff.hdma_at + then;
          ff_case(what, code, sizeof code, 2);
      }
      g_ff.start = 0; g_ff.hdma_store = 0; g_ff.hdma_at = 0; g_ff.hdma_then = 0; g_ff.span = 50000; }
    g_test_refresh_lines = 1;
    interp_bridge_idle_ff_set_margin(1);
    g_ff.span = 50000;

    printf("[S30] negative: loops the runtime must not skip\n");
    { static const uint8_t code[] = {0xAD,0x40,0x21, 0xD0,0xFB};    /* LDA $2140 / BNE */
      static const IdleLoopStep st[] = {
          { 0, 0xAD, 3, 4, 0, 1, SNES_MODE_ABS, 0x2140 },
          { 3, 0xD0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } };
      ff_entry(code, sizeof code, 3, st, 2);
      ff_case("APU port read", code, sizeof code, 0); }
    { static const uint8_t code[] = {0xAF,0x00,0x20,0x7E, 0xF0,0xFA}; /* LDA $7E2000 / BEQ */
      static const IdleLoopStep st[] = {
          { 0, 0xAF, 4, 5, 0, 1, SNES_MODE_LONG, 0x7E2000 },
          { 4, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } };
      ff_entry(code, sizeof code, 3, st, 2);
      ff_case("high-WRAM poll (the quiescent detector's)", code, sizeof code, 0); }
    { static const uint8_t code[] = {0xA5,0x10, 0x85,0x14, 0xF0,0xFA}; /* LDA $10 / STA $14 / BEQ */
      static const IdleLoopStep st[] = {   /* never emitted: a store; the runtime refuses too */
          { 0, 0xA5, 2, 3, IDLE_STEP_DP, 1, SNES_MODE_DP, 0x10 },
          { 2, 0x85, 2, 3, IDLE_STEP_DP, 0, 255, 0 },
          { 4, 0xF0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } };
      ff_entry(code, sizeof code, 3, st, 3);
      ff_case("store in the body", code, sizeof code, 0); }
    { ff_entry(wait_dp, sizeof wait_dp, 3, wait_dp_steps, 2);
      g_ff_entry.hash ^= 1u;                 /* the bytes are not the ones decoded */
      ff_case("other bytes at the head", wait_dp, sizeof wait_dp, 0);
      ff_entry(wait_dp, sizeof wait_dp, 2, wait_dp_steps, 2);   /* decoded with m=1 x=0 */
      ff_case("other widths at the head", wait_dp, sizeof wait_dp, 0);
      ff_entry(wait_dp, sizeof wait_dp, 3, wait_dp_steps, 2);
      g_ff_steps[0].cyc = 4;                 /* a model that disagrees with the CPU */
      const FfRun r = ff_run(wait_dp, sizeof wait_dp, 1);
      CHECK(r.skipped == 0 && r.mismatches > 0, "a cost mismatch must refuse and count");
      ff_entry(wait_dp, sizeof wait_dp, 3, wait_dp_steps, 2); }
    /* A declared idle poll keeps its replay (and the fast-forward stays out). */
    { interp_bridge_set_idle_poll(0x008900);
      const FfRun spin = ff_run(wait_dp, sizeof wait_dp, 0);
      const FfRun ff = ff_run(wait_dp, sizeof wait_dp, 1);
      CHECK(ff_same(&spin, &ff) && ff.skipped == 0, "declared poll: exp the replay alone");
      interp_bridge_clear_idle_polls(); }

    printf("[S30] a coprocessor quiet-until bounds the skip, and never lets it cross\n");
    { g_ff.span = 50003;
      ff_entry(wait_dp, sizeof wait_dp, 3, wait_dp_steps, 2);
      const FfRun spin = ff_run(wait_dp, sizeof wait_dp, 0);
      const FfRun full = ff_run(wait_dp, sizeof wait_dp, 1);
      CHECK(full.skipped > 0, "quiet unlimited: exp skips");
      /* Quiet already ended (at or before now): no skip, the loop is spun. */
      g_test_quiet = 1000;
      { const FfRun r = ff_run(wait_dp, sizeof wait_dp, 1);
        CHECK(ff_same(&spin, &r) && r.skipped == 0, "quiet now: no skip, same as spinning"); }
      /* Quiet to the middle: some skipped, fewer than unbounded, same result
       * as spinning, and the skipped iterations end before the limit. */
      g_test_quiet = 1000 + g_ff.span / 2;
      { const FfRun r = ff_run(wait_dp, sizeof wait_dp, 1);
        CHECK(ff_same(&spin, &r) && r.skipped > 0 && r.skipped < full.skipped,
              "quiet half way: skipped %llu of %llu", (unsigned long long)r.skipped,
              (unsigned long long)full.skipped);
        const uint64_t iter = (spin.master - 1000) / (spin.interpreted / 2 + 1);   /* a bound, not exact */
        CHECK(r.skipped * iter <= g_ff.span / 2 + g_ff.span / 8,
              "the skip crossed the quiet limit (%llu iterations)", (unsigned long long)r.skipped); }
      /* The compiled tier's entry honours it too. */
      g_test_quiet = 1000;
      { memset(RAM, 0, MEMSZ); init_cpu();
        g_c.emulation = 0; g_c._flag_I = 1; cpu_mirrors_to_p(&g_c);
        load(0x8900, wait_dp, sizeof wait_dp);
        interp_bridge_reset_dynamic_cache();
        interp_bridge_select_idle_loops(&g_ff_table);
        g_c.master_cycles = 1000; g_test_snes.beamMasterLast = 1000;
        g_c.A = 0; g_c._flag_Z = 1; cpu_mirrors_to_p(&g_c);
        interp_bridge_set_master_deadline(1000 + g_ff.span);
        const uint64_t it = interp_bridge_idle_loop_ff(&g_c, 0x008900, UINT64_MAX);
        interp_bridge_set_master_deadline(0);
        interp_bridge_select_idle_loops(NULL);
        CHECK(it == 0 && g_c.master_cycles == 1000, "compiled entry skipped under a quiet-now cart"); }
      g_test_quiet = UINT64_MAX; }

    printf("[S30] the compiled tier's entry: same as spinning from the head\n");
    { g_ff.span = 50003;
      const FfRun spin = ff_run(wait_dp, sizeof wait_dp, 0);
      memset(RAM, 0, MEMSZ); init_cpu();
      g_c.emulation = 0; g_c._flag_I = 1; cpu_mirrors_to_p(&g_c);
      load(0x8900, wait_dp, sizeof wait_dp);
      RAM[0x2140] = 0xAA;
      interp_bridge_reset_dynamic_cache();
      interp_bridge_select_idle_loops(&g_ff_table);
      g_c.master_cycles = 1000; g_test_snes.beamMasterLast = 1000;
      g_test_snes.apuCatchupCycles = 0;
      g_test_refresh_upto = 0; g_test_refresh_stalls = 0;
      /* At the head the loop's state is already its steady state (A=0, Z=1). */
      g_c.A = 0; g_c._flag_Z = 1; cpu_mirrors_to_p(&g_c);
      interp_bridge_set_master_deadline(1000 + g_ff.span);
      const unsigned syncs0 = g_relative_syncs;
      g_s18_steps = 0;
      const uint64_t it = interp_bridge_idle_loop_ff(&g_c, 0x008900, UINT64_MAX);
      interp_bridge_select_idle_loops(NULL);
      g_interp_bridge_pc_hook = s18_count;
      (void)interp_bridge_run_until_quiescent(&g_c, 0x008900);
      g_interp_bridge_pc_hook = NULL;
      interp_bridge_set_master_deadline(0);
      cpu_mirrors_to_p(&g_c);
      CHECK(it > 0 && g_c.master_cycles == spin.master && g_c.cycles == spin.cycles &&
            interp_bridge_lle_resume_pc() == spin.resume && g_c.P == spin.p &&
            g_relative_syncs - syncs0 == spin.flushes &&
            /* The spinning run's first-read progress flush splits the APU
             * time at another point; the sum agrees to rounding. */
            fabs(g_test_snes.apuCatchupCycles - spin.apu) < 1e-9 * spin.apu &&
            g_test_refresh_stalls == spin.stalls,
            "compiled entry: skipped %llu, master %llu/%llu cyc %llu/%llu resume %06X/%06X P %02X/%02X fl %u/%u apu %.17g/%.17g st %llu/%llu", (unsigned long long)it,
            (unsigned long long)g_c.master_cycles, (unsigned long long)spin.master,
            (unsigned long long)g_c.cycles, (unsigned long long)spin.cycles,
            interp_bridge_lle_resume_pc(), spin.resume, g_c.P, spin.p,
            g_relative_syncs - syncs0, spin.flushes, g_test_snes.apuCatchupCycles, spin.apu,
            (unsigned long long)g_test_refresh_stalls, (unsigned long long)spin.stalls); }
    g_ff.span = 50000;
    /* The compiled entry has no interpreted iteration to look at: its own
     * guards must refuse a device poll. */
    { static const uint8_t code[] = {0xAD,0x40,0x21, 0xD0,0xFB};    /* LDA $2140 / BNE */
      static const IdleLoopStep st[] = {
          { 0, 0xAD, 3, 4, 0, 1, SNES_MODE_ABS, 0x2140 },
          { 3, 0xD0, 2, 3, IDLE_STEP_CLOSING, 0, 255, 0 } };
      memset(RAM, 0, MEMSZ); init_cpu();
      g_c.emulation = 0; cpu_mirrors_to_p(&g_c);
      load(0x8900, code, sizeof code);
      ff_entry(code, sizeof code, 3, st, 2);
      interp_bridge_select_idle_loops(&g_ff_table);
      g_c.master_cycles = 1000; g_test_snes.beamMasterLast = 1000;
      interp_bridge_set_master_deadline(1000 + g_ff.span);
      const uint64_t it = interp_bridge_idle_loop_ff(&g_c, 0x008900, UINT64_MAX);
      interp_bridge_set_master_deadline(0);
      interp_bridge_select_idle_loops(NULL);
      CHECK(it == 0 && g_c.master_cycles == 1000, "compiled entry skipped a device poll"); }

    g_test_refresh_lines = 0;
    g_test_cart.rom = g_cart_rom_saved;

    /* aot_resume: a compiled frame suspended at S8R_ENTRY_S (as in S8r)
     * leaves a resume record. A wait loop running deeper (lower S) meets that
     * frame only when S rises to it, which the loop never does: the record
     * stays pending and the loop is skipped as without it. A loop at the
     * record's own S takes (or here, at another PC, drops) the record at its
     * first step, before any iteration is seen, and is then skipped too. */
    printf("[S30] compiled-resume records: above the loop, at the loop's S\n");
    ff_entry(wait_dp, sizeof wait_dp, 3, wait_dp_steps, 2);
    g_test_resume_count = 1;
    { static const uint16_t sps[] = { S8R_ENTRY_S - 0x10, S8R_ENTRY_S };
      for (unsigned k = 0; k < 2; k++) {
          FfRun r[2];
          for (int table = 0; table < 2; table++) {
              s30_suspend_compiled_frame();
              g_test_cart.rom = RAM;
              g_test_refresh_lines = 1;
              g_ff.sp = sps[k]; g_ff.span = 50000;
              r[table] = ff_run(wait_dp, sizeof wait_dp, table);
              g_ff.sp = 0;
              g_test_refresh_lines = 0;
              g_test_cart.rom = g_cart_rom_saved;
              interp_bridge_guest_scope_unwind();    /* drop what is left */
          }
          CHECK(ff_same(&r[0], &r[1]) && r[1].skipped > 0 && r[1].mismatches == 0,
                "record %s the loop's S: same=%d skipped=%llu", k ? "at" : "above",
                ff_same(&r[0], &r[1]), (unsigned long long)r[1].skipped);
      } }
    g_test_resume_count = 0;
}

static void irq_poll_timing_cases(void) {
    static const struct {
        const char *what;
        uint8_t code[8]; int len, i_flag; uint32_t raise_at; uint8_t pulled_p;
        uint32_t resume;   /* the IRQ is taken here (site irq_pending) */
    } cases[] = {
        /* NOP / x / NOP / NOP / BRA -2 */
        {"I clear: taken after the next instruction",
         {0xEA,0xEA,0xEA,0x80,0xFE}, 5, 0, 0, 0, 0x008901},
        {"CLI: taken one instruction later",
         {0xEA,0x58,0xEA,0xEA,0x80,0xFE}, 6, 1, 0, 0, 0x008903},
        {"REP #$04: taken one instruction later",
         {0xEA,0xC2,0x04,0xEA,0xEA,0x80,0xFE}, 7, 1, 0, 0, 0x008904},
        {"PLP clearing I: taken one instruction later",
         {0xEA,0x28,0xEA,0xEA,0x80,0xFE}, 6, 1, 0, 0x30, 0x008903},
        {"SEI: an IRQ raised during it is still taken after it",
         {0xEA,0x78,0xEA,0xEA,0x80,0xFE}, 6, 0, 0x008901, 0, 0x008902},
        {"SEP #$04: an IRQ raised during it is still taken after it",
         {0xEA,0xE2,0x04,0xEA,0xEA,0x80,0xFE}, 7, 0, 0x008901, 0, 0x008903},
        {"PLP setting I: an IRQ raised during it is still taken after it",
         {0xEA,0x28,0xEA,0xEA,0x80,0xFE}, 6, 0, 0x008901, 0x34, 0x008902},
        {"RTI restoring I clear: taken right after it",
         {0xEA,0x40}, 2, 1, 0, 0x30, 0x008A00},
    };
    printf("IRQ poll timing (CLI/SEI/REP/SEP/PLP poll before writing I)\n");
    for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        int site;
        const uint32_t resume = irq_poll_run(cases[k].code, cases[k].len, cases[k].i_flag,
                                             cases[k].raise_at, cases[k].pulled_p, &site);
        CHECK(resume == cases[k].resume && site == INTERP_RESUME_SITE_IRQ_PENDING,
              "%s: resume=$%06X site=%d exp $%06X site=%d", cases[k].what,
              (unsigned)resume, site, (unsigned)cases[k].resume,
              (int)INTERP_RESUME_SITE_IRQ_PENDING);
    }
    /* SEI with the line still low at its poll: masked, no IRQ. */
    { static const uint8_t code[] = {0xEA,0x78,0xEA,0xEA,0x80,0xFE};
      int site;
      (void)irq_poll_run(code, sizeof code, 0, 0x008902, 0, &site);
      CHECK(site != INTERP_RESUME_SITE_IRQ_PENDING,
            "SEI, line raised after it: site=%d exp not irq_pending", site); }
    /* A frame driver reads the same poll after the run: after CLI, I set. */
    { static const uint8_t code[] = {0x58,0xEA};
      memset(RAM, 0, MEMSZ); init_cpu();
      g_c.emulation = 0; g_c._flag_I = 1; cpu_mirrors_to_p(&g_c);
      load(0x8900, code, sizeof code);
      interp_bridge_reset_dynamic_cache();
      interp_bridge_irq_poll_reset();
      g_c.master_cycles = 1000;
      /* The deadline stops the run at the boundary right after CLI. */
      interp_bridge_set_master_deadline(1001);
      g_interp_bridge_pc_hook = NULL;
      (void)interp_bridge_run_until_quiescent(&g_c, 0x008900);
      interp_bridge_set_master_deadline(0);
      CHECK(interp_bridge_lle_resume_pc() == 0x008901 && !g_c._flag_I &&
            interp_bridge_irq_poll_i(&g_c) == 1,
            "after CLI: resume=$%06X I=%d poll I=%d exp $008901 0 1",
            (unsigned)interp_bridge_lle_resume_pc(), g_c._flag_I,
            interp_bridge_irq_poll_i(&g_c));
      /* An interrupt entry polls with I set itself and drops the record. */
      interp_bridge_irq_poll_reset();
      CHECK(interp_bridge_irq_poll_i(&g_c) == 0, "after reset: poll I=%d exp live 0",
            interp_bridge_irq_poll_i(&g_c));
      /* Any later instruction moves the cycle count on: the record is stale. */
      interp_bridge_irq_poll_sampled(&g_c, 1);
      g_c.cycles += 2;
      CHECK(interp_bridge_irq_poll_i(&g_c) == 0, "stale record: poll I=%d exp live 0",
            interp_bridge_irq_poll_i(&g_c));
      interp_bridge_irq_poll_reset(); }
}

/* The paired caller resumes within PB even when the sequential PC or
 * a callee's inline argument bytes cross $FFFF. Exercise real interpreted
 * JSR, JSL and JSR (abs,X) calls against a frame-consuming paired body. */
static void paired_continuation_bank_cases(void) {
    const uint8_t banks[] = {0x00, 0x40, 0x80, 0xc0, 0xff};
    const uint8_t ops[] = {0x20, 0x22, 0xfc};
    printf("Paired call continuation stays in the caller bank\n");
    g_paired_return_probe = 1;
    g_test_cart.type = CART_HIROM;
    g_test_cart.rom = RAM; g_test_cart.romSize = MEMSZ;
    for (unsigned b=0; b<sizeof banks; ++b)
      for (unsigned o=0; o<sizeof ops; ++o)
        for (unsigned scenario=0; scenario<3; ++scenario) {
          memset(RAM, 0, MEMSZ); init_cpu();
          const unsigned length = ops[o] == 0x22 ? 4 : 3;
          g_paired_inline_bytes = scenario == 2 ? 3 : 0;
          const uint16_t pc = scenario == 0 ? 0x8000 :
              (uint16_t)(0x10000u - length - g_paired_inline_bytes);
          const uint32_t start = ((uint32_t)banks[b] << 16) | pc;
          g_c.emulation=0; cpu_mirrors_to_p(&g_c);
          RAM[start]=ops[o];
          RAM[start+1]=0; RAM[start+2]=ops[o] == 0xfc ? 0x82 : 0x81;
          if (ops[o] == 0x22) RAM[start+3]=0x83;
          RAM[((uint32_t)banks[b]<<16)|0x8200]=0;
          RAM[((uint32_t)banks[b]<<16)|0x8201]=0x81;
          g_paired_target=((uint32_t)(ops[o] == 0x22 ? 0x83 : banks[b])<<16)|0x8100;
          g_aot_called=0; g_paired_popped_pc=0xffffffffu;
          interp_bridge_set_master_deadline(1);
          int rc=interp_bridge_run_until_quiescent(&g_c,start);
          uint32_t expected=((uint32_t)banks[b]<<16)|
              (uint16_t)(pc+length+g_paired_inline_bytes);
          uint32_t resume=interp_bridge_lle_resume_pc();
          CHECK(rc==1 && g_aot_called==1 && g_c.S==0x01ff &&
                g_paired_popped_pc==expected && resume==expected,
                "op=%02X start=%06X inline=%u popped=%06X resume=%06X expected=%06X S=%04X calls=%d rc=%d",
                ops[o],(unsigned)start,g_paired_inline_bytes,
                (unsigned)g_paired_popped_pc,(unsigned)resume,(unsigned)expected,
                g_c.S,g_aot_called,rc);
          interp_bridge_set_master_deadline(0);
        }
    g_paired_return_probe=0; g_paired_inline_bytes=0;
    g_test_cart.type=CART_LOROM;
}

static int g_budget_finished, g_budget_result, g_budget_yields;
#ifdef _WIN32
static void *g_budget_host, *g_budget_guest;
#else
static ucontext_t g_budget_host, g_budget_guest;
#endif
static void budget_yield_to_host(void *argument) {
    (void)argument;
    ++g_budget_yields;
#ifdef _WIN32
    SwitchToFiber(g_budget_host);
#else
    if (swapcontext(&g_budget_guest, &g_budget_host)) abort();
#endif
}
static void budget_yield_hook(CpuState *cpu, uint32_t pc) {
    (void)pc;
    interp_bridge_with_host_context(cpu, budget_yield_to_host, NULL);
}
#ifdef _WIN32
static VOID WINAPI budget_guest_entry(void *argument) {
    (void)argument;
#else
static void budget_guest_entry(void) {
#endif
    g_budget_result = interp_bridge_run(&g_c, 0x008000);
    g_budget_finished = 1;
#ifdef _WIN32
    SwitchToFiber(g_budget_host);
#else
    if (swapcontext(&g_budget_guest, &g_budget_host)) abort();
#endif
    abort();
}
static int native_yield_budget_test(void) {
    /* Each slice executes about 500 actual guest opcodes, below the 1000-step
     * limit. Ten real stack suspensions exceed it in aggregate. No AOT bounce,
     * guest-clock advancement or modeled interpreter loop resets the budget. */
    const uint8_t code[] = {0xa0,10,0xa2,250,0xca,0xd0,0xfd,0xea,0x88,0xd0,0xf7,0x60};
    memset(RAM, 0, MEMSZ); init_cpu(); load(0x8000, code, sizeof code);
    cpu_push_jsr_return_frame(&g_c);
    interp_bridge_set_pre_opcode_hook(0x008007, budget_yield_hook);
    g_allow_native_suspend = 1;
#ifdef _WIN32
    g_budget_host = ConvertThreadToFiber(NULL);
    CHECK(g_budget_host != NULL, "convert test thread to fiber");
    g_budget_guest = CreateFiber(256 * 1024, budget_guest_entry, NULL);
    CHECK(g_budget_guest != NULL, "create native guest fiber");
#else
    void *stack = malloc(256 * 1024);
    if (!stack || getcontext(&g_budget_guest)) abort();
    g_budget_guest.uc_stack.ss_sp = stack;
    g_budget_guest.uc_stack.ss_size = 256 * 1024;
    g_budget_guest.uc_link = &g_budget_host;
    makecontext(&g_budget_guest, budget_guest_entry, 0);
#endif
    while (!g_budget_finished) {
#ifdef _WIN32
        SwitchToFiber(g_budget_guest);
#else
        if (swapcontext(&g_budget_host, &g_budget_guest)) abort();
#endif
        CHECK(interp_bridge_guest_scope_idle(), "suspended guest owns no host bridge");
    }
    CHECK(g_budget_result == 1 && g_budget_yields == 10,
          "yielding routine completes: result=%d yields=%d", g_budget_result, g_budget_yields);
    CHECK(g_c.S == 0x01ff && g_c.Y == 0, "guest return/register state preserved");
#ifdef _WIN32
    DeleteFiber(g_budget_guest);
    CHECK(ConvertFiberToThread(), "restore test thread");
#else
    free(stack);
#endif
    g_allow_native_suspend = 0;
    interp_bridge_set_pre_opcode_hook(0, NULL);
    /* An uninterrupted loop must still fail closed under the same limit. */
    memset(RAM, 0, MEMSZ); init_cpu();
    const uint8_t runaway[] = {0x4c,0x00,0x80};
    load(0x8000, runaway, sizeof runaway); cpu_push_jsr_return_frame(&g_c);
    CHECK(interp_bridge_run(&g_c, 0x008000) == 0, "uninterrupted runaway retains step cap");
    printf("native yield budget: %d/%d checks passed\n", g_check-g_fail, g_check);
    return g_fail ? 1 : 0;
}

/* S34f's due-time half: runs in a process of its own (SNESRECOMP_BRIDGE_TEST_NOCHK=1), since the record check the other cases run under makes
 * every block due time 0. */
static int s34f_due_test(void) {
    static const uint8_t code[] = {0xEA, 0xEA, 0xEA, 0x60};
    extern uint64_t interp_bridge_blk_due(const CpuState *), interp_bridge_blk_irq_due(const CpuState *), interp_bridge_blk_beam_due(const CpuState *);
    extern bool interp_bridge_hdma_touches_ram(void);
    Cart *const saved_cart = g_test_snes.cart;
    Dma *const saved_dma = g_test_snes.dma;
    const uint64_t base = 100000;
    g_test_snes.cart = &g_test_cart;
    g_test_cart_ptr = &g_test_cart;
    g_test_cart.logPublishes = true; g_test_cart.logLean = true;
    g_test_cart.noteCpuCycle = note_cpu_cycle;
    g_test_cart.noteCpuPattern = note_cpu_pattern;
      /* the due times: an HDMA point, a refresh point and an APU flush inside the block do not bound it; an interrupt deadline does */
    memset(RAM, 0, MEMSZ); init_cpu(); load(0x8000, code, sizeof code);
    g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c); g_c.PB = 0; g_c.master_cycles = base;
    (void)interp_bridge_run(&g_c, 0x008000);
    g_c.master_cycles = base;
    g_test_cart.sa1 = NULL;
    g_test_stall_at = base + 20; g_test_stall_clocks = 0;
    g_test_refresh_point = base + 25;
    if (g_cpu_aot_master_credit_hook) g_cpu_aot_master_credit_hook(&g_c, 1000);   /* the APU's flush threshold (1024) is 24 clocks ahead */
    {
        CHECK(interp_bridge_blk_due(&g_c) > base + 1000 && interp_bridge_blk_irq_due(&g_c) > base + 1000,
              "the block due is %llu: an HDMA point, a refresh point or an APU flush bounds the block", (unsigned long long)(interp_bridge_blk_due(&g_c) - base));
        CHECK(interp_bridge_blk_beam_due(&g_c) == base + 20, "the beam due is +%llu, exp the HDMA point +20", (unsigned long long)(interp_bridge_blk_beam_due(&g_c) - base));
        interp_bridge_set_master_deadline(base + 30);
        CHECK(interp_bridge_blk_due(&g_c) == base + 30, "an interrupt deadline does not bound the block");
        interp_bridge_set_master_deadline(0);
        /* a B-to-A HDMA channel whose A-bus target is work RAM, and one that only writes the PPU */
        static Dma dma;
        memset(&dma, 0, sizeof dma);
        g_test_snes.dma = &dma;
        dma.channel[0].hdmaActive = true; dma.channel[0].fromB = true; dma.channel[0].bAdr = 0x18; dma.channel[0].aBank = 0x7E; dma.channel[0].aAdr = 0x0100;
        CHECK(interp_bridge_hdma_touches_ram(), "a B-to-A HDMA channel into work RAM is not seen");
        g_cpu_aot_blk_beam_due = interp_bridge_blk_beam_due(&g_c);
        CHECK(CPU_AOT_BLK_RAM_HALT(&g_c, 40u), "a block that touches memory runs past a B-to-A HDMA into work RAM (the head must go per instruction)");
        CHECK(!CPU_AOT_BLK_RAM_HALT(&g_c, 10u), "a block that ends before the HDMA point must not decline");
        dma.channel[0].fromB = false; dma.channel[0].bAdr = 0x18; dma.channel[0].aBank = 0x80; dma.channel[0].aAdr = 0x8000;
        CHECK(!interp_bridge_hdma_touches_ram() && !CPU_AOT_BLK_RAM_HALT(&g_c, 40u), "a ROM-table HDMA to the PPU must not make a memory block decline");
        g_test_snes.dma = saved_dma;
        /* the SA-1's board keeps every halt in the due time */
        g_test_cart.sa1 = (Sa1 *)(void *)&g_test_cart_sa1_placeholder;
        CHECK(interp_bridge_blk_due(&g_c) <= base + 20, "an SA-1 board's block due must still stop at the HDMA point");
        g_test_cart.sa1 = NULL;
    }
    g_test_stall_at = UINT64_MAX; g_test_refresh_point = UINT64_MAX;
    g_test_cart.noteCpuCycle = NULL; g_test_cart.noteCpuPattern = NULL;
    g_test_cart.logPublishes = false; g_test_cart.logLean = false;
    g_test_snes.cart = saved_cart;
    printf("S34f due: %d/%d checks passed\n", g_check - g_fail, g_check);
    return g_fail ? 1 : 0;
}

int main(int argc, char **argv) {
    setenv("SNESRECOMP_HANDBACK_INPLACE", "1", 1);
    if (!getenv("SNESRECOMP_BRIDGE_TEST_NOCHK")) setenv("SNESRECOMP_AOT_LOG_CHECK", "1", 1);
    const char *journal = "tier2_bridge_test.jsonl";
    remove(journal);
#ifdef _WIN32
    _putenv_s("SNESRECOMP_TIER2_JOURNAL", journal);
#else
    setenv("SNESRECOMP_TIER2_JOURNAL", journal, 1);
#endif
    interp_bridge_set_diagnostics(1);   /* the S16 edge-ring checks below need the rings */
    RAM = malloc(MEMSZ);
    g_test_cart.type = CART_LOROM;
    g_test_snes.cart = &g_test_cart;
    if (getenv("SNESRECOMP_BRIDGE_TEST_NOCHK")) return s34f_due_test();
    if (argc == 2 && !strcmp(argv[1], "--native-yield-budget")) {
#ifdef _WIN32
        _putenv_s("SNESRECOMP_INTERP_STEP_CAP", "1000");
#else
        setenv("SNESRECOMP_INTERP_STEP_CAP", "1000", 1);
#endif
        return native_yield_budget_test();
    }

    paired_continuation_bank_cases();
    irq_poll_timing_cases();
    idle_loop_ff_cases();
    sa1_repeat_cases();
    sa1_early_cases();
    beam_wait_cases();

    printf("S0 APU timeline policy remains cartridge-scoped\n");
    CHECK(!interp_bridge_use_absolute_apu_timeline(false, false, false),
          "inactive non-SA1 timeline must use legacy catch-up");
    CHECK(!interp_bridge_use_absolute_apu_timeline(true, false, false),
          "active non-SA1 timeline must use legacy catch-up");
    CHECK(!interp_bridge_use_absolute_apu_timeline(false, true, false),
          "inactive SA1 timeline must use legacy catch-up");
    CHECK(interp_bridge_use_absolute_apu_timeline(true, true, false),
          "active SA1 timeline must suppress duplicate catch-up");
    CHECK(interp_bridge_use_absolute_apu_timeline(true, false, true),
          "mapped extended frames must suppress duplicate catch-up");
    CHECK(!interp_bridge_use_absolute_apu_timeline(false, false, true),
          "mapped time before the frame loop must retain bootstrap catch-up");

    /* No APU port touches: long interpreted work must periodically sync the
     * absolute clock, while unmapped boot still uses relative catch-up. */
    { Apu apu = {0};
      g_test_snes.apu = &apu;
      g_frame_timeline = true;
      for (unsigned mode = 0; mode < 3; ++mode) {
        memset(RAM, 0, MEMSZ); init_cpu();
        uint8_t c[] = {0xA2,0xFF,0xCA,0xD0,0xFD,0x60};
        load(0x8000, c, sizeof c);
        cpu_push_jsr_return_frame(&g_c);
        g_extended_frames = mode != 0;
        apu.portTimeValid = mode == 2;
        g_absolute_syncs = g_relative_syncs = 0;
        CHECK(interp_bridge_run(&g_c, 0x008000) == 1, "timed loop returns");
        if (mode == 2)
          CHECK(g_absolute_syncs > 1 && g_relative_syncs == 0,
                "mapped work syncs repeatedly without double-driving SPC");
        else
          CHECK(g_relative_syncs > 1 && g_absolute_syncs >= g_relative_syncs,
                "legacy and unmapped boot retain relative progress");
      }
      g_test_snes.apu = NULL;
      g_frame_timeline = g_extended_frames = false;
    }

    /* S0b: LDA $C01234 ; RTS on HiROM. The low half of a full ROM bank is
     * offered to the fused claim like $8000-$FFFF; the reference build never
     * calls it. Either way the value comes from ROM. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_test_cart.type = CART_HIROM;
      uint8_t c[] = {0xAF,0x34,0x12,0xC0, 0x60};
      load(0x8000, c, sizeof c);
      RAM[0xC01234] = 0x5A;
      cpu_push_jsr_return_frame(&g_c);
      g_plain_rom_low_claim = 0xFFFFFFFFu;
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S0b HiROM low-half ROM read\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK((g_c.A & 0xFF) == 0x5A, "A=%04X exp xx5A", g_c.A);
      CHECK(g_plain_rom_low_claim == (SNESRECOMP_INTERP_FUSED_ROM_READ ? 0xC01234u : 0xFFFFFFFFu),
            "low-half claim %06X", (unsigned)g_plain_rom_low_claim);
      g_test_cart.type = CART_LOROM; }

    /* S1: LDA #$01 ; JSR $8100 (compiled) ; RTS */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      uint8_t c[] = {0xA9,0x01, 0x20,0x00,0x81, 0x60};
      load(0x8000, c, sizeof c);
      cpu_push_jsr_return_frame(&g_c);          /* sentinel return frame */
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S1 JSR-into-compiled bounce\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK(g_c.A == 0x0101, "A=%04X exp 0101 (01 from LDA + 0100 from AOT)", g_c.A);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (balanced)", g_c.S); }

    /* S2: LDA #$09 ; RTS  (no call) */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      uint8_t c[] = {0xA9,0x09, 0x60};
      load(0x8000, c, sizeof c);
      cpu_push_jsr_return_frame(&g_c);
      g_push_count = 0; g_push_depth = 0; g_pop_underflow = 0;
      g_interp_push_count = 0;
      const char *func_before = g_last_recomp_func;
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S2 pure interp routine\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 0, "aot_called=%d exp 0", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x09, "A.lo=%02X exp 09", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF", g_c.S);
      /* Attribution scope: the run pushed its interp@$ entry name, popped it
       * on exit, and restored g_last_recomp_func. */
      CHECK(g_push_count >= 1, "push_count=%d exp >=1 (interp scope pushed)",
            g_push_count);
      CHECK(g_interp_push_count == g_push_count,
            "interpreter attribution must use observer scopes");
      CHECK(g_push_count >= 1 && g_push_log[0] &&
            strcmp(g_push_log[0], "interp@$008000") == 0,
            "pushed name '%s' exp 'interp@$008000'",
            g_push_count >= 1 && g_push_log[0] ? g_push_log[0] : "(null)");
      CHECK(g_push_depth == 0, "push_depth=%d exp 0 (balanced)", g_push_depth);
      CHECK(!g_pop_underflow, "pop underflow");
      CHECK(g_last_recomp_func == func_before,
            "g_last_recomp_func not restored after run"); }

    /* S3: JSR $8200 (NOT compiled) ; RTS  /  $8200: LDA #$33 ; RTS */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      uint8_t caller[] = {0x20,0x00,0x82, 0x60};
      uint8_t callee[] = {0xA9,0x33, 0x60};
      load(0x8000, caller, sizeof caller);
      load(0x8200, callee, sizeof callee);
      cpu_push_jsr_return_frame(&g_c);
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S3 interpret-through non-compiled call\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 0, "aot_called=%d exp 0 (no compiled body)", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x33, "A.lo=%02X exp 33", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (balanced through nested RTS)", g_c.S); }

    /* S4: interp_tier_dispatch (the production tier-down entry, tail-dispatch
     * shape): a caller frame is on the stack (as after a JSR into the
     * dispatcher); the dispatched target runs and RTSes past entry. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      uint8_t c[] = {0xA9,0x07, 0x60};      /* $8000: LDA #$07 ; RTS */
      load(0x8000, c, sizeof c);
      long hits0 = interp_tier_hit_count();
      cpu_push_jsr_return_frame(&g_c);       /* the (inherited) caller frame */
      RecompReturn r = interp_tier_dispatch(&g_c, 0x008000);
      printf("S4 interp_tier_dispatch (tail-dispatch entry)\n");
      CHECK(r == RECOMP_RETURN_NORMAL, "r=%d exp NORMAL(0)", (int)r);
      CHECK((g_c.A & 0xFF) == 0x07, "A.lo=%02X exp 07", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (caller frame consumed)", g_c.S);
      CHECK(interp_tier_hit_count() == hits0 + 1, "hit_count delta exp 1"); }

    /* S5: interp_tier_dispatch_balanced (SM abandon-site upgrade). A clean
     * routine interprets to completion -> NORMAL, balanced, abandon NOT used. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0; g_abandon_called = 0;
      /* Even if an unrelated ancestor would match this post-S, the bridge
       * must not consult it when the tail consumed exactly its own frame. */
      g_post_return_skip = 1;
      uint8_t c[] = {0xA9,0x0C, 0x60};      /* $8000: LDA #$0C ; RTS */
      load(0x8000, c, sizeof c);
      cpu_push_jsr_return_frame(&g_c);       /* inherited caller frame (hrv=2) */
      uint16 entry_s = g_c.S;                /* function entry S = after caller's push */
      RecompReturn r = interp_tier_dispatch_balanced(&g_c, 0x008000, 0x00C0DE,
                                                     entry_s, 2, false);
      printf("S5 interp_tier_dispatch_balanced (clean -> interpret, no abandon)\n");
      CHECK(r == RECOMP_RETURN_NORMAL, "r=%d exp NORMAL", (int)r);
      CHECK((g_c.A & 0xFF) == 0x0C, "A.lo=%02X exp 0C (interpreted)", g_c.A & 0xFF);
      CHECK(g_abandon_called == 0, "abandon_called=%d exp 0 (clean interp)", g_abandon_called);
      CHECK(g_c.S == (uint16)(entry_s + 2), "S=%04X exp %04X (frame popped)", g_c.S, (uint16)(entry_s + 2)); }

    /* S5b: a shared suffix interpreted by the balanced tail tier performs a
     * guest non-local return (PLA; PLA; RTS).  It consumes the current return
     * frame and then returns through a compiled ancestor, so the bridge must
     * propagate the resolver's SKIP_N instead of resuming that ancestor. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_abandon_called = 0;
      g_post_return_skip = 1;
      uint8_t c[] = {0x68,0x68,0x60};        /* PLA ; PLA ; RTS */
      load(0x8000, c, sizeof c);
      cpu_push_jsr_return_frame(&g_c);       /* ancestor's return frame */
      cpu_push_jsr_return_frame(&g_c);       /* current function's frame */
      uint16 entry_s = g_c.S;
      RecompReturn r = interp_tier_dispatch_balanced(&g_c, 0x008000, 0x00C0DE,
                                                     entry_s, 2, false);
      printf("S5b balanced tail propagates interpreted non-local return\n");
      CHECK(r == RECOMP_RETURN_SKIP_1, "r=%d exp SKIP_1", (int)r);
      CHECK(g_abandon_called == 0, "abandon_called=%d exp 0 (clean interp)", g_abandon_called);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (both frames consumed)", g_c.S); }

    /* S6: rewritten return enters the caller internally. The interpreter
     * consumes that caller's frame, so the bridge must propagate SKIP_1
     * instead of letting the host resume and execute its epilogue twice. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_post_return_skip = 1;
      uint8_t c[] = {0x60};                    /* internal caller PC: RTS */
      load(0x8000, c, sizeof c);
      cpu_push_jsr_return_frame(&g_c);
      RecompReturn r = interp_tier_dispatch_rewritten_return(
          &g_c, 0x008000, 0x00C0DF);
      printf("S6 rewritten return skips consumed host caller\n");
      CHECK(r == RECOMP_RETURN_SKIP_1, "r=%d exp SKIP_1", (int)r);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (caller frame consumed once)", g_c.S); }

    /* S6b: a direct AOT bounce non-locally returns through an interpreted
     * caller. The owning ordinary (non-scheduler) interpreter must resume at
     * the grandparent's real continuation and never execute the skipped
     * inner continuation. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_interp_nlr = 1;
      uint8_t outer[] = {0x20,0x00,0x82, 0xA9,0x5A, 0x60};
      uint8_t inner[] = {0x20,0x00,0x81, 0xA9,0xEE, 0x60};
      load(0x8000, outer, sizeof outer);
      load(0x8200, inner, sizeof inner);
      cpu_push_jsr_return_frame(&g_c);       /* outer host sentinel */
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S6b AOT NLR resumes owning ordinary interpreter\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x5A,
            "A.lo=%02X exp 5A (inner continuation skipped)", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (all frames balanced)", g_c.S);
      g_aot_interp_nlr = 0; }

    /* S6bb: an AOT child non-locally returns through its compiled parent and
     * an interpreted inner caller, landing in the interpreted outer caller.
     * The generated-only ancestor table cannot see either interpreted frame;
     * the mixed-tier resolver must unwind the generated bounce and resume the
     * real popped continuation in the existing interpreter. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_skips_interp_owner = 1; g_owner_target_result = 0;
      uint8_t outer[] = {0x20,0x00,0x82, 0xA9,0x5A, 0x60};
      uint8_t inner[] = {0x20,0x00,0x81, 0xA9,0xEE, 0x60};
      load(0x8000, outer, sizeof outer);
      load(0x8200, inner, sizeof inner);
      cpu_push_jsr_return_frame(&g_c);
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S6bb nested AOT NLR resumes interpreted grandparent\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK(g_owner_target_result == 1,
            "owner_target=%d exp 1", g_owner_target_result);
      CHECK((g_c.A & 0xFF) == 0x5A,
            "A.lo=%02X exp 5A (inner continuation skipped)",
            g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (all frames balanced)", g_c.S);
      g_aot_skips_interp_owner = 0; }

    /* S6c: LttP's sprite dispatch shape performs two rewritten AOT returns in
     * one interpreted call chain.  The first computed RTS preserves the
     * caller frame and selects an interpreted handler; a later AOT helper
     * consumes its own frame plus that preserved frame.  Both continuations
     * belong to the same owning interpreter.  The wrapper epilogue must run
     * once, never once in a nested bridge and again in its owner. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_double_rewrite = 1;
      uint8_t outer[] = {0x20,0x00,0x81, 0xA9,0x5A, 0x60};
      uint8_t handler[] = {0x20,0x00,0x82, 0xA9,0xEE, 0x60};
      load(0x8000, outer, sizeof outer);
      load(0x8300, handler, sizeof handler);
      cpu_push_jsr_return_frame(&g_c);
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S6c consecutive rewritten AOT returns stay in one interpreter\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 2, "aot_called=%d exp 2", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x5A,
            "A.lo=%02X exp 5A (handler continuation skipped)", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (all frames balanced)", g_c.S);
      g_aot_double_rewrite = 0; }

    /* S7: an interrupt-owned stable-value poll must cooperatively yield at
     * CMP while the sampled WRAM byte is unchanged, then resume and return
     * normally after the next frame changes it. This is the canonical shape
     * used by Super Metroid's message-box setup during ship entry.
     *
     * The poll sits under a real caller loop. Cooperative-loop mode disables
     * the return-past-entry exit, so a poll returning into a host-pushed frame
     * would run whatever bytes follow it; the caller's store proves the poll
     * exited, and its next call yields again on the new sample. */
    { memset(RAM, 0, MEMSZ); init_cpu();
      uint8_t c[] = {
          0xAD,0x10,0x00,                    /* LDA $0010 */
          0xCD,0x10,0x00,                    /* CMP $0010 */
          0xF0,0xFB,                         /* BEQ CMP */
          0x60                               /* RTS */
      };
      uint8_t caller[] = {
          0x20,0x00,0x80,                    /* $8010: JSR $8000 */
          0x8D,0x20,0x00,                    /*        STA $0020 */
          0x80,0xF8                          /*        BRA $8010 */
      };
      load(0x8000, c, sizeof c); load(0x8010, caller, sizeof caller);
      RAM[0x10] = 0x34;
      int rc1 = interp_bridge_run_loop(&g_c, 0x008010, 0x008003, 0x0030, 0xFF);
      printf("S7 interrupt-owned stable-value poll yields and resumes\n");
      CHECK(rc1 == 1, "first rc=%d exp 1 (clean cooperative yield)", rc1);
      CHECK((g_c.A & 0xFF) == 0x34, "A.lo=%02X exp 34 (sample retained)", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FD, "yield S=%04X exp 01FD (caller frame retained)", g_c.S);
      CHECK(interp_bridge_lle_resume_pc() == 0x008003,
            "resume=$%06X exp $008003 (CMP)",
            (unsigned)interp_bridge_lle_resume_pc());
      RAM[0x10] = 0x35;                      /* models the next frame's NMI */
      int rc2 = interp_bridge_run_loop(&g_c, interp_bridge_lle_resume_pc(),
                                       0x008003, 0x0030, 0xFF);
      CHECK(rc2 == 1, "second rc=%d exp 1 (yields on the next sample)", rc2);
      CHECK(RAM[0x20] == 0x34, "caller saw $%02X exp 34 (poll exited with its sample)", RAM[0x20]);
      CHECK((g_c.A & 0xFF) == 0x35, "A.lo=%02X exp 35 (new sample)", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FD, "S=%04X exp 01FD (one frame, balanced)", g_c.S);
      CHECK(interp_bridge_lle_resume_pc() == 0x008003,
            "resume=$%06X exp $008003", (unsigned)interp_bridge_lle_resume_pc()); }

    /* S7b: host depth alone must not hide interpreter ownership across a
     * pure architectural tail chain. Every tail callee inherits the paired
     * root's entry-S watermark; a real nested JSR introduces a lower one. */
    { memset(RAM, 0, MEMSZ); init_cpu();
      g_aot_tail_chain_probe = 1;
      g_tail_chain_direct = g_nested_chain_direct = -1;
      uint8_t caller[] = {0x20,0x00,0x81, 0x60}; /* JSR fake AOT; RTS */
      load(0x8000, caller, sizeof caller);
      cpu_push_jsr_return_frame(&g_c);
      int rc = interp_bridge_run(&g_c, 0x008000);
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_tail_chain_direct == 1,
            "tail-chain direct=%d exp 1", g_tail_chain_direct);
      CHECK(g_nested_chain_direct == 0,
            "nested-chain direct=%d exp 0", g_nested_chain_direct);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF", g_c.S);
      g_aot_tail_chain_probe = 0; }

    /* S8: when an AOT callee bounced from an LLE interpreter frame rewrites
     * its return address, the rewritten continuation belongs to that active
     * interpreter. It must not be run in a nested tier frame and converted to
     * SKIP_1 (there is no compiled guest parent to skip). */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_rewrites_return = 1;
      uint8_t caller[] = {0x20,0x00,0x81};       /* JSR fake AOT */
      uint8_t continuation[] = {
          0xA9,0x5A,                             /* rewritten landing: LDA #$5A */
          0xAD,0x20,0x00, 0xD0,0xFB             /* scheduler yield loop */
      };
      load(0x8000, caller, sizeof caller);
      load(0x8200, continuation, sizeof continuation);
      RAM[0x20] = 0;
      int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008202, 0x0020, 0);
      printf("S8 LLE bounce resumes a rewritten return in its interpreter\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x5A,
            "A.lo=%02X exp 5A (rewritten continuation executed)", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (bounce frame consumed once)", g_c.S);
      g_aot_rewrites_return = 0; }

    /* S8d: the scheduler frame resumes DEEP -- inside a wait routine's
     * epilogue (WaitForNMI shape), i.e. below the S its caller runs at. The
     * caller returns to, then JSLs an AOT callee that rewrites its return
     * (inline arguments) from a SHALLOWER S than the frame's entry S. That
     * entry S is a resume point, not a compiled-ancestor boundary, so the
     * rewritten continuation must still come back to this interpreter.
     *
     * Without interp_owner_crossed()'s scheduler exemption it is classified
     * as "crossed into a compiled ancestor", run in a nested tier frame, and
     * surfaces as SKIP_1 that abandons the live frame. Super Metroid, Start
     * at the title: FileSelectMenu_0_FadeOutConfigGfx -> (JSR) WaitForNMI ->
     * LoadInitialMenuTiles -> JSL SetupDmaTransfer(+8 inline bytes), then
     * garbage into InvalidInterrupt_Crash on the next frame.
     *
     * This test exists because the fix was lost once in a rebase and nothing
     * failed (recomp-ai-rules/PRINCIPLES.md, "Enforce the Rule in the
     * Artifact"). If it starts passing with the exemption removed, the
     * harness has stopped modelling g_recomp_stack_top -- check that first. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_rewrites_return = 1;
      uint8_t wait_epilogue[] = {0x60};          /* $8300: RTS (frame entry) */
      uint8_t caller[] = {
          0x20,0x00,0x83,                        /* $8000: JSR $8300 (in progress) */
          0x22,0x00,0x81,0x00,                   /* $8003: JSL fake AOT (rewrites) */
          0xA9,0xEE                              /* $8007: must NOT execute */
      };
      uint8_t continuation[] = {
          0xA9,0x5A,                             /* $8200: rewritten landing */
          0xAD,0x20,0x00, 0xD0,0xFB             /* $8202: scheduler yield loop */
      };
      load(0x8000, caller, sizeof caller);
      load(0x8200, continuation, sizeof continuation);
      load(0x8300, wait_epilogue, sizeof wait_epilogue);
      RAM[0x20] = 0;
      /* The previous frame yielded inside $8300's callee frame: JSR $8300's
       * return address ($8002) is on the stack and S is below the caller. */
      RAM[0x1FF] = 0x80; RAM[0x1FE] = 0x02; g_c.S = 0x01FD;
      int rc = interp_bridge_run_loop(&g_c, 0x008300, 0x008202, 0x0020, 0);
      printf("S8d scheduler frame resumed below its caller keeps a rewritten return\n");
      CHECK(rc == 1, "rc=%d exp 1 (frame yields, not bail)", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x5A,
            "A.lo=%02X exp 5A (rewritten continuation ran in its owner)",
            g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (JSL frame consumed once)", g_c.S);
      CHECK(interp_bridge_lle_resume_pc() == 0x008202,
            "resume=$%06X exp $008202 (yield loop)",
            (unsigned)interp_bridge_lle_resume_pc());
      g_aot_rewrites_return = 0; }

    /* S8e: a NESTED gap frame (yield_pc == 0) that walks into the SCHEDULER's
     * wait primitive must hand the block outward, not interpret it. Only the
     * scheduler frame's contract can be satisfied here: the handshake flag is
     * cleared by the host between scheduler frames, and the host cannot run
     * while a frame below the scheduler is still on the stack. Interpreting
     * the loop here spins to the step cap, and that cap is a BAIL --
     * interp_tier_dispatch_balanced then abandons the site with its handler's
     * side effects skipped, which is silent corruption rather than a stall.
     *
     * Super Metroid, Ceres entrance, frame 2619 (deterministic from boot, no
     * input): StartGameplay_Async $80:A07B and InitAndLoadGameData_Async
     * $82:8000 each reach an unresolved dispatch that opens a nested frame;
     * inside it a bounce into the WaitForNMI HLE armed the LLE yield unwind,
     * this frame consumed it, and it resumed interpreting $80:8338 -- whose
     * loop at $80:8343 it could never satisfy. Two abandons, then ppu_read's
     * assert(0) on the state they left behind. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0; g_abandon_called = 0;
      g_aot_gap_walks_into_wait = 1;
      uint8_t scheduler[] = {
          0x22,0x00,0x81,0x00,                 /* $8000: JSL fake compiled root */
          0xA9,0x5A,                           /* $8004: must not execute */
          0xAD,0x20,0x00, 0xD0,0xFB            /* $8006: cooperative wait loop */
      };
      uint8_t gap_routine[] = {
          0xEA,                                /* $8300: NOP */
          0x4C,0x06,0x80                       /* $8301: JMP $8006 (the wait) */
      };
      load(0x8000, scheduler, sizeof scheduler);
      load(0x8300, gap_routine, sizeof gap_routine);
      RAM[0x20] = 0;
      int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008006, 0x0020, 0);
      printf("S8e nested gap frame hands the scheduler's wait outward\n");
      CHECK(rc == 1, "rc=%d exp 1 (frame yields, not bail)", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK(g_abandon_called == 0,
            "abandon_called=%d exp 0 (a wait is not an unresolved site)",
            g_abandon_called);
      CHECK((g_c.A & 0xFF) == 0x00,
            "A.lo=%02X exp 00 (scheduler continuation not executed)",
            g_c.A & 0xFF);
      CHECK(interp_bridge_lle_resume_pc() == 0x008006,
            "resume=$%06X exp $008006 (wait loop owns the block point)",
            (unsigned)interp_bridge_lle_resume_pc());
      g_aot_gap_walks_into_wait = 0; }

    /* S8f: a secondary counter wait inside nested fallback must unwind just
     * like the primary scheduler wait. Model SM's PHP; SEP; LDA counter;
     * CMP counter; BEQ; PLP, with both operand widths. Resume after a host
     * counter update and prove the real epilogue and caller execute once. */
    for (int wide = 0; wide < 2; ++wide) {
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0; g_abandon_called = 0;
      g_c.emulation = 0;
      g_aot_gap_walks_into_wait = 1;
      uint8_t scheduler[] = {
          0x22,0x00,0x81,0x00,                 /* JSL fake compiled root */
          0xA9,0x5A, 0x85,0x21,               /* observable continuation */
          0xAD,0x20,0x00, 0xD0,0xFB            /* primary wait */
      };
      uint8_t gap[] = {
          0x08, 0xE2,0x20,                    /* PHP; SEP #$20 */
          0xAD,0x10,0x00,                    /* LDA counter */
          0xCD,0x10,0x00, 0xF0,0xFB,         /* CMP counter; BEQ CMP */
          0x28, 0x6B                         /* PLP; RTL */
      };
      if (wide) gap[1] = 0xC2;                /* REP #$20 */
      load(0x8000, scheduler, sizeof scheduler);
      load(0x8300, gap, sizeof gap);
      RAM[0x10] = 0x34; RAM[0x11] = 0x12;
      const uint8_t original_p = g_c.P;
      int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008008, 0x20, 0);
      printf("S8f nested %d-bit counter wait preserves guest continuation\n", wide ? 16 : 8);
      CHECK(rc == 1 && !g_abandon_called, "counter wait must yield without abandon");
      CHECK(interp_bridge_lle_resume_pc() == 0x008306,
            "resume=$%06X exp $008306", (unsigned)interp_bridge_lle_resume_pc());
      CHECK(g_c.S == 0x01FB && RAM[0x21] == 0,
            "guest JSL/PHP retained, caller not yet executed: S=%04X", g_c.S);
      CHECK(RAM[0x01FC] == original_p, "PHP must retain original status");
      RAM[wide ? 0x11 : 0x10]++;              /* asynchronous counter change */
      rc = interp_bridge_run_loop(&g_c, interp_bridge_lle_resume_pc(),
                                   0x008008, 0x20, 0);
      CHECK(rc == 1 && g_c.S == 0x01FF && RAM[0x21] == 0x5A,
            "counter change must resume real PLP/RTL and caller: S=%04X", g_c.S);
      CHECK((g_c.P & 0x30) == (original_p & 0x30), "PLP restores widths");
      CHECK(g_aot_called == 1 && g_abandon_called == 0,
            "nested AOT body must not be re-entered or abandoned");
      g_aot_gap_walks_into_wait = 0;
    }

    /* S8b: an AOT root reached from the LLE scheduler can non-locally return
     * through its own compiled host frame while still landing normally in the
     * interpreted scheduler. SKIP_1 is consumed at that mixed-tier boundary;
     * abandoning the scheduler here leaves its current task permanently
     * marked running. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_skips_root = 1;
      uint8_t scheduler[] = {
          0x22,0x00,0x81,0x00,                 /* JSL fake compiled root */
          0xA9,0x5A,                           /* scheduler continuation */
          0xAD,0x20,0x00, 0xD0,0xFB            /* cooperative wait loop */
      };
      load(0x8000, scheduler, sizeof scheduler);
      RAM[0x20] = 0;
      int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008006, 0x0020, 0);
      printf("S8b scheduler consumes AOT-root SKIP_1\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x5A,
            "A.lo=%02X exp 5A (scheduler continuation executed)", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (JSL frame consumed once)", g_c.S);
      g_aot_skips_root = 0; }

    /* S8c: a compiled callee that reaches the host's master deadline while
     * bounced from scheduler mode must return to the host. It must not be
     * treated like a cooperative yield primitive, because that would continue
     * interpreting past the host's expired bound. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_deadline_unwind = 1;
      interp_bridge_set_master_deadline(100);
      uint8_t scheduler[] = {
          0x22,0x00,0x81,0x00,                 /* JSL fake compiled root */
          0xA9,0x5A,                           /* must not execute */
          0xAD,0x20,0x00, 0xD0,0xFB            /* cooperative wait loop */
      };
      load(0x8000, scheduler, sizeof scheduler);
      RAM[0x20] = 0;
      int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008006, 0x0020, 0);
      printf("S8c scheduler deadline unwind returns to host\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x00,
            "A.lo=%02X exp 00 (scheduler continuation not executed)",
            g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FC,
            "S=%04X exp 01FC (compiled JSL frame retained)", g_c.S);
      CHECK(interp_bridge_lle_resume_pc() == 0x008100,
            "resume=$%06X exp $008100 (compiled deadline resume)",
            (unsigned)interp_bridge_lle_resume_pc());
      interp_bridge_set_master_deadline(0);
      g_aot_deadline_unwind = 0; }

    /* S8i: a raster IRQ latching inside region-paced compiled code. The
     * interpreter syncs the beam after every opcode and yields at the first
     * boundary after the comparator latches; paced code must yield at that
     * same boundary rather than at the frame deadline. The body runs to
     * master 200 and reports its boundary there; the frame deadline is far
     * away. Aggregate blocks report no boundary and keep their behavior. */
    {
      static const struct {
        const char *what;
        /* boundary: 1 = reported at the poll, 2 = only earlier. raise: 1 =
         * the line rises in the body, 2 = pending on entry and acknowledged
         * in the body. latch/relatch: next_latch() on entry/in the body. */
        int armed, boundary, flag_i, raise, yield;
        uint64_t latch, relatch;
        /* The body's last instruction polled with I: 0 not recorded (no
         * CLI/SEI/REP/SEP/PLP), 1 clear (SEI), 2 set (CLI). */
        int poll_i;
      } cases[] = {
        {"latch reached",                 1, 1, 0, 0, 1, 151,   0, 0},
        {"I set",                         1, 1, 1, 0, 0, 151,   0, 0},
        {"comparator moved past it",      1, 1, 0, 0, 0, 151, 501, 0},
        {"comparator moved before it",    1, 1, 0, 0, 1, 501, 151, 0},
        {"IRQ already pending",           1, 1, 0, 1, 1,   0,   0, 0},
        {"acknowledged, next match ahead",1, 1, 0, 2, 0, 501,   0, 0},
        {"aggregate block",               1, 0, 0, 0, 0, 151,   0, 0},
        {"stale boundary",                1, 2, 0, 0, 0, 151,   0, 0},
        {"not armed",                     0, 1, 0, 0, 0, 151,   0, 0},
        {"CLI ended the block",           1, 1, 0, 0, 0, 151,   0, 2},
        {"SEI ended the block",           1, 1, 1, 0, 1, 151,   0, 1},
      };
      for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        g_aot_deadline_unwind = 1;
        g_aot_paced_boundary = cases[k].boundary;
        g_test_snes.inIrq = cases[k].raise == 2;   /* pending until acknowledged */
        g_test_irq_latch = cases[k].latch;
        g_test_irq_relatch = cases[k].relatch;
        g_test_irq_raise = cases[k].raise;
        g_aot_poll_i = cases[k].poll_i;
        interp_bridge_set_master_deadline(1000000);
        interp_bridge_set_irq_deadline(cases[k].armed ? test_next_irq_latch : NULL);
        g_c._flag_I = (uint8)cases[k].flag_i;
        cpu_mirrors_to_p(&g_c);
        uint8_t scheduler[] = {
            0x22,0x00,0x81,0x00,               /* JSL fake compiled root */
            0xA9,0x5A,                         /* runs only without a yield */
            0xAD,0x20,0x00, 0xD0,0xFB          /* cooperative wait loop */
        };
        load(0x8000, scheduler, sizeof scheduler);
        RAM[0x20] = 0;
        int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008006, 0x0020, 0);
        printf("S8i paced IRQ deadline: %s\n", cases[k].what);
        CHECK(g_aot_called == 1, "%s: aot_called=%d exp 1", cases[k].what, g_aot_called);
        if (cases[k].yield) {
          CHECK(rc == 1, "%s: rc=%d exp 1", cases[k].what, rc);
          CHECK(interp_bridge_lle_resume_pc() == 0x008100,
                "%s: resume=$%06X exp $008100", cases[k].what,
                (unsigned)interp_bridge_lle_resume_pc());
          CHECK((g_c.A & 0xFF) == 0x00,
                "%s: A.lo=%02X exp 00 (continuation not run)", cases[k].what, g_c.A & 0xFF);
        } else {
          CHECK((g_c.A & 0xFFFF) == 0x015A,
                "%s: A=%04X exp 015A (body and continuation ran)", cases[k].what,
                g_c.A & 0xFFFF);
        }
        interp_bridge_set_irq_deadline(NULL);
        interp_bridge_set_master_deadline(0);
        g_aot_deadline_unwind = 0; g_aot_paced_boundary = 0; g_aot_poll_i = 0;
        g_test_irq_latch = g_test_irq_relatch = 0; g_test_irq_raise = 0;
        g_test_snes.inIrq = false;
      }
    }

    /* S8i2: the one-instruction due time (the head of every compiled instruction) is 0 while the IRQ line is already up (inIrq:
     * an IRQ is pending or being taken), as it was before the block heads: a merged block's due times (mode 1/2) differ only
     * where designs/central-queue.md says (I set, the line's horizon); an instruction never skips the take. */
    {
      memset(RAM, 0, MEMSZ); init_cpu();
      g_test_irq_latch = 5000; g_test_irq_relatch = 0; g_test_irq_raise = 0;
      interp_bridge_set_master_deadline(1000000);
      interp_bridge_set_irq_deadline(test_next_irq_latch);
      g_test_refresh_point = 3000;
      void (*const saved_pc_hook)(CpuState *, uint32_t) = g_cpu_aot_instruction_pc_hook;
      g_cpu_aot_instruction_pc_hook = NULL;
      g_test_snes.inIrq = false;
      const uint64_t clear = interp_bridge_edge_due(&g_c);
      g_test_snes.inIrq = true;
      const uint64_t up = interp_bridge_edge_due(&g_c);
      CHECK(clear != 0 && clear <= 5000, "S8i2: IRQ not up: due=%llu exp (0,5000]", (unsigned long long)clear);
      CHECK(up == 0, "S8i2: IRQ line up: due=%llu exp 0 (the instruction path takes it)", (unsigned long long)up);
      g_test_snes.inIrq = false; g_test_irq_latch = 0; g_test_refresh_point = UINT64_MAX;
      g_cpu_aot_instruction_pc_hook = saved_pc_hook;
      interp_bridge_set_irq_deadline(NULL);
      interp_bridge_set_master_deadline(0);
    }

    /* S8t: a coprocessor's IRQ line (SA-1 through sa1_cpu_irq_pending, Super FX/Cx4 through the line byte) at a
     * region-paced compiled boundary, with no H/V IRQ pending. The body runs to master 200 and polls there; the line
     * rises when the chip has been run to line_at. The interpreter takes it at the first boundary at or after that
     * clock with I clear, and the chip is brought to the boundary's clock first (the interpreter syncs after every
     * instruction). A cartridge without a line, or with the line far ahead, never yields. */
    {
      static const struct { const char *what; int kind; uint64_t line_at; int flag_i, yield; } cases[] = {
        {"SA-1 line behind the boundary",    1, 150, 0, 1},
        {"SA-1 line at the boundary clock",  1, 200, 0, 1},
        {"SA-1 line one clock ahead",        1, 201, 0, 0},
        {"SA-1 line, I set",                 1, 150, 1, 0},
        {"SA-1 no line",                     1,   0, 0, 0},
        {"line byte behind the boundary",    2, 150, 0, 1},
        {"line byte at the boundary clock",  2, 200, 0, 1},
        {"line byte one clock ahead",        2, 201, 0, 0},
        {"line byte, I set",                 2, 150, 1, 0},
        {"no line on the cartridge",         0, 150, 0, 0},
      };
      for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        g_aot_deadline_unwind = 1; g_aot_paced_boundary = 1;
        g_test_irq_latch = 0; g_test_snes.inIrq = false;
        interp_bridge_irq_poll_reset();   /* no interrupt poll left over from an earlier case */
        g_test_line_at = cases[k].line_at; g_test_chip_clock = 0; g_test_line_byte = 0;
        g_test_cart.sa1 = cases[k].kind == 1 ? (Sa1 *)&g_test_cart_sa1_placeholder : NULL;
        g_test_cart.coprocIrq = cases[k].kind == 2 ? &g_test_line_byte : NULL;
        interp_bridge_set_master_deadline(1000000);
        interp_bridge_set_irq_deadline(test_next_irq_latch);
        g_c._flag_I = (uint8)cases[k].flag_i;
        cpu_mirrors_to_p(&g_c);
        uint8_t scheduler[] = {
            0x22,0x00,0x81,0x00,               /* JSL fake compiled root */
            0xA9,0x5A,                         /* runs only without a yield */
            0xAD,0x20,0x00, 0xD0,0xFB          /* cooperative wait loop */
        };
        load(0x8000, scheduler, sizeof scheduler);
        RAM[0x20] = 0;
        int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008006, 0x0020, 0);
        printf("S8t coprocessor IRQ line at a paced boundary: %s\n", cases[k].what);
        CHECK(g_aot_called == 1, "%s: aot_called=%d exp 1", cases[k].what, g_aot_called);
        if (cases[k].yield) {
          CHECK(rc == 1 && interp_bridge_lle_resume_pc() == 0x008100 && (g_c.A & 0xFF) == 0x00 &&
                g_c.master_cycles == 200,
                "%s: rc=%d resume=$%06X A=%04X master=%llu exp 1/$008100/00/200", cases[k].what, rc,
                (unsigned)interp_bridge_lle_resume_pc(), g_c.A & 0xFFFF, (unsigned long long)g_c.master_cycles);
        } else {
          CHECK((g_c.A & 0xFFFF) == 0x015A, "%s: rc=%d resume=$%06X A=%04X exp 015A (no yield)", cases[k].what, rc,
                (unsigned)interp_bridge_lle_resume_pc(), g_c.A & 0xFFFF);
        }
        interp_bridge_set_irq_deadline(NULL);
        interp_bridge_set_master_deadline(0);
        g_aot_deadline_unwind = 0; g_aot_paced_boundary = 0;
        g_test_line_at = 0; g_test_line_byte = 0;
        g_test_cart.sa1 = NULL;
        g_test_cart.logPublishes = false; g_test_cart.coprocIrq = NULL;
      }
    }

    /* S8s: a beam stall (HDMA) inside region-paced compiled code. The
     * interpreter walks the beam after every opcode, so a stall point crossed
     * by an instruction is charged before the next boundary's IRQ poll. Paced
     * code must charge it at that same boundary: the body runs to master 200
     * past a stall point at 180 that costs 42, and the IRQ latches at 230, so
     * the poll at 242 takes it. A stall point not yet reached charges nothing
     * and the IRQ stays ahead. */
    {
      static const struct { const char *what; uint64_t stall_at; int yield; uint64_t master; } cases[] = {
        {"stall point crossed", 180, 1, 242},
        {"stall point ahead",   210, 0, 200},
      };
      for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        g_aot_deadline_unwind = 1; g_aot_paced_boundary = 1;
        g_test_irq_latch = 230;
        g_test_stall_at = cases[k].stall_at; g_test_stall_clocks = 42;
        interp_bridge_set_master_deadline(1000000);
        interp_bridge_set_irq_deadline(test_next_irq_latch);
        g_c._flag_I = 0;
        cpu_mirrors_to_p(&g_c);
        uint8_t scheduler[] = {
            0x22,0x00,0x81,0x00,               /* JSL fake compiled root */
            0xA9,0x5A,                         /* runs only without a yield */
            0xAD,0x20,0x00, 0xD0,0xFB          /* cooperative wait loop */
        };
        load(0x8000, scheduler, sizeof scheduler);
        RAM[0x20] = 0;
        int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008006, 0x0020, 0);
        printf("S8s paced boundary charges a beam stall: %s\n", cases[k].what);
        CHECK(g_aot_called == 1, "%s: aot_called=%d exp 1", cases[k].what, g_aot_called);
        if (cases[k].yield) {
          CHECK(rc == 1 && interp_bridge_lle_resume_pc() == 0x008100 &&
                g_c.master_cycles == cases[k].master,
                "%s: rc=%d resume=$%06X master=%llu exp 1/$008100/%llu (IRQ taken "
                "at the boundary after the stall)", cases[k].what, rc,
                (unsigned)interp_bridge_lle_resume_pc(),
                (unsigned long long)g_c.master_cycles,
                (unsigned long long)cases[k].master);
        } else {
          CHECK((g_c.A & 0xFFFF) == 0x015A,
                "%s: A=%04X exp 015A (no stall at the boundary, no IRQ)",
                cases[k].what, g_c.A & 0xFFFF);
        }
        interp_bridge_set_irq_deadline(NULL);
        interp_bridge_set_master_deadline(0);
        g_aot_deadline_unwind = 0; g_aot_paced_boundary = 0;
        g_test_irq_latch = 0; g_test_stall_at = UINT64_MAX;
        g_test_snes.inIrq = false;
      }
    }

    /* S8r: an IRQ deadline suspends a compiled frame; the next slice resumes
     * it at its first instruction, with the IRQ still due. The interpreter
     * takes no IRQ before a run's first instruction (it polls from its second
     * step), so the resumed frame's boundary poll before that instruction
     * must not either: the IRQ is taken after it, as when it is interpreted.
     * The frame resumes in the variant it was suspended in. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);   /* resume is native-only */
      g_test_resume_count = 1; g_s8r_frame = 1; g_s8r_first_poll_fired = 0;
      g_test_irq_latch = 151;
      interp_bridge_set_master_deadline(1000000);
      interp_bridge_set_irq_deadline(test_next_irq_latch);
      uint8_t scheduler[] = {0x22,0x00,0x81,0x00};   /* JSL the compiled root */
      load(0x8000, scheduler, sizeof scheduler);
      int rc = interp_bridge_run_until_quiescent(&g_c, 0x008000);
      printf("S8r resumed first instruction runs before the IRQ\n");
      CHECK(rc == 1 && g_aot_called == 1 && interp_bridge_lle_resume_pc() == S8R_PC &&
            g_c.S == S8R_ENTRY_S,
            "suspend: rc=%d called=%d resume=$%06X S=%04X exp 1/1/$%06X/%04X", rc,
            g_aot_called, (unsigned)interp_bridge_lle_resume_pc(), g_c.S,
            (unsigned)S8R_PC, S8R_ENTRY_S);
      rc = interp_bridge_run_until_quiescent(&g_c, S8R_PC);
      CHECK(rc == 1 && !g_s8r_first_poll_fired && g_c.A == 0x0103 &&
            interp_bridge_lle_resume_pc() == S8R_PC + 1,
            "resume: rc=%d first poll fired=%d A=%04X resume=$%06X exp 1/0/0103/$%06X",
            rc, g_s8r_first_poll_fired, g_c.A, (unsigned)interp_bridge_lle_resume_pc(),
            (unsigned)(S8R_PC + 1));
      interp_bridge_set_irq_deadline(NULL);
      interp_bridge_set_master_deadline(0);
      g_test_resume_count = 0; g_s8r_frame = 0; g_test_irq_latch = 0; }

    /* S8o: owner root (return contract 4). The interpreter, at an instruction a compiled variant holds (the probe
     * cpu_aot_resume_pc_may_hit, then cpu_aot_resume_fn for the live M/X), enters the variant with hrv 4 and the live S as
     * the frame's entry S; the variant's RTS leaves through the unwind and the interpreter goes on at the popped PC.
     * A probe hit with no variant for the live M/X runs the instruction interpreted. */
    for (int mode = 1; mode <= 3; mode++) {   /* 3: a hardware multiply the interpreter started is running */
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      g_test_owner_root = mode == 3 ? 1 : mode; g_test_snes.aluCtr = mode == 3 ? 4 : 0;
      g_test_resume_count = 1; g_s8o_calls = 0; g_s8o_hrv = -1; g_s8o_entry_s = 0;
      interp_bridge_set_master_deadline(1000000);
      uint8_t prog[] = {0xEA, 0xEA, 0x4C,0x02,0x80};   /* NOP; NOP (the root's entry); JMP self */
      load(0x8000, prog, sizeof prog);
      uint8_t after[] = {0x1A, 0x4C,0x01,0x90};        /* $9000: INC A; JMP self */
      load(0x9000, after, sizeof after);
      RAM[0x0200] = 0xFF; RAM[0x0201] = 0x8F;          /* a pushed return: RTS goes to $9000 */
      g_c.S = 0x01FF;
      const int rc = interp_bridge_run_until_quiescent(&g_c, 0x008000);
      if (mode == 1) {
        CHECK(rc == 1 && g_s8o_calls == 1 && g_s8o_hrv == 4 && g_s8o_entry_s == 0x01FF &&
              g_c.A == 0x0043 && g_c.S == 0x0201 && interp_bridge_lle_resume_pc() == 0x009001,
              "S8o root: rc=%d calls=%d hrv=%d entry_s=%04X A=%04X S=%04X resume=$%06X exp 1/1/4/01FF/0043/0201/$009001",
              rc, g_s8o_calls, g_s8o_hrv, g_s8o_entry_s, g_c.A, g_c.S, (unsigned)interp_bridge_lle_resume_pc());
        printf("S8o owner-root frame (hrv 4) returns to the interpreter at the popped PC\n");
      } else {
        if (mode == 3) printf("S8o no owner-root entry while the interpreter's multiply/divide runs\n");
        CHECK(rc == 1 && g_s8o_calls == 0 && g_c.A == 0 && g_c.S == 0x01FF &&
              interp_bridge_lle_resume_pc() == 0x008002,
              "S8o no variant: rc=%d calls=%d A=%04X S=%04X resume=$%06X exp 1/0/0000/01FF/$008002",
              rc, g_s8o_calls, g_c.A, g_c.S, (unsigned)interp_bridge_lle_resume_pc());
        printf("S8o a probe hit without a variant for the live M/X is interpreted\n");
      }
      interp_bridge_set_master_deadline(0);
      g_test_owner_root = 0; g_test_resume_count = 0; g_test_snes.aluCtr = 0;
    }

    /* S8b (task B): a DRAM refresh stop inside compiled code. The deadline the driver armed is reached at the
     * first edge of an owner-root frame. With the host's hook taking it (refresh charged in place, next deadline
     * returned) the frame is not unwound: three instructions run, the clock is the instructions' plus exactly the
     * stall, no deadline poll fires, one stop counted in place. With the hook refusing (an interrupt due, a hard
     * stop) the poll fires and the frame unwinds as before. */
    for (int takes = 1; takes >= 0; takes--) {
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      g_test_owner_root = 1; g_test_snes.aluCtr = 0; g_test_resume_count = 1;
      g_s8o_calls = 0; g_s8b_on = 1; g_s8b_hook_calls = 0; g_s8b_hook_takes = takes; g_s8b_poll_fired = 0;
      g_c.master_cycles = 900;
      interp_bridge_set_master_deadline(1000);        /* the first edge (900 + 100) reaches it */
      interp_bridge_set_refresh_inplace_hook(s8b_hook);
      const uint64_t n0 = interp_bridge_refresh_inplace_count();
      uint8_t prog[] = {0xEA, 0xEA, 0x4C,0x02,0x80};
      load(0x8000, prog, sizeof prog);
      uint8_t after[] = {0x1A, 0x4C,0x01,0x90};
      load(0x9000, after, sizeof after);
      RAM[0x0200] = 0xFF; RAM[0x0201] = 0x8F;
      g_c.S = 0x01FF;
      (void)interp_bridge_run_until_quiescent(&g_c, 0x008000);
      if (takes) {
        CHECK(g_s8o_calls == 1 && g_s8b_hook_calls == 1 && g_s8b_poll_fired == 0 &&
              interp_bridge_refresh_inplace_count() == n0 + 1 && g_c.master_cycles >= 900 + 300 + 40 &&
              g_c.A == 0x0043 && interp_bridge_lle_resume_pc() == 0x009001,
              "S8b in place: calls=%d hook=%d fired=%d count+=%llu master=%llu A=%04X resume=$%06X exp 1/1/0/1/>=1240/0043/$009001",
              g_s8o_calls, g_s8b_hook_calls, g_s8b_poll_fired,
              (unsigned long long)(interp_bridge_refresh_inplace_count() - n0), (unsigned long long)g_c.master_cycles,
              g_c.A, (unsigned)interp_bridge_lle_resume_pc());
        printf("S8b a refresh stop in compiled code is charged in place (no unwind)\n");
      } else {
        CHECK(g_s8b_hook_calls == 1 && g_s8b_poll_fired == 1 && interp_bridge_refresh_inplace_count() == n0,
              "S8b refused: hook=%d fired=%d count+=%llu exp 1/1/0", g_s8b_hook_calls, g_s8b_poll_fired,
              (unsigned long long)(interp_bridge_refresh_inplace_count() - n0));
        printf("S8b a stop the host does not take in place still unwinds\n");
      }
      interp_bridge_set_refresh_inplace_hook(NULL);
      interp_bridge_set_master_deadline(0);
      g_s8b_on = 0; g_test_owner_root = 0; g_test_resume_count = 0;
    }

    /* S8c (task C): an IRQ due at an edge inside an owner-root frame. The host's hook (the frame driver's, here a
     * stub) decides: UNWIND leaves it to the unwind as before; WAIT runs the next instruction first; TAKEN means
     * the host pushed the frame, ran the handler and is back at the edge, so compiled code goes on (no unwind);
     * DIVERTED means the handler returned elsewhere: the frame unwinds to that PC, not to its own block (rule 2).
     * With the interpreter's multiply/divide running the hook is not asked and the frame unwinds. The hook gets the
     * PB:PC of the instruction that starts at the edge. */
    for (int mode = 0; mode < 5; mode++) {
      static const int results[5] = {EDGE_IRQ_UNWIND, EDGE_IRQ_WAIT, EDGE_IRQ_TAKEN, EDGE_IRQ_DIVERTED, EDGE_IRQ_TAKEN};
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      g_test_owner_root = 1; g_test_resume_count = 1; g_test_snes.aluCtr = 0; g_s8c_alu = mode == 4;
      g_s8c_on = 1; g_s8c_calls = 0; g_s8c_fired = 0; g_s8c_result = results[mode]; g_s8c_pc = 0;
      g_c.master_cycles = 900;
      g_test_irq_latch = 1;
      interp_bridge_set_master_deadline(1000000);
      interp_bridge_set_irq_deadline(test_next_irq_latch);
      interp_bridge_set_edge_irq_hook(s8c_hook);
      const uint64_t n0 = interp_bridge_edge_irq_count();
      uint8_t prog[] = {0xEA, 0xEA, 0x4C,0x02,0x80};
      load(0x8000, prog, sizeof prog);
      uint8_t after[] = {0x1A, 0x4C,0x01,0x90};
      load(0x9000, after, sizeof after);
      uint8_t diverted[] = {0x4C,0x00,0xA0};
      load(0xA000, diverted, sizeof diverted);
      RAM[0x0200] = 0xFF; RAM[0x0201] = 0x8F;
      g_c.S = 0x01FF;
      (void)interp_bridge_run_until_quiescent(&g_c, 0x008000);
      const uint64_t taken = interp_bridge_edge_irq_count() - n0;
      switch (mode) {
      case 0: case 4:
        CHECK(g_s8c_fired == 1 && g_s8c_calls == (mode == 0 ? 1 : 0) && taken == 0,
              "S8c %s: fired=%d hook calls=%d taken=%llu exp 1/%d/0", mode ? "multiply running" : "unwind",
              g_s8c_fired, g_s8c_calls, (unsigned long long)taken, mode == 0 ? 1 : 0);
        break;
      case 1:
        CHECK(g_s8c_fired == 0 && g_s8c_calls == 1 && taken == 0 && g_c.A == 0x0043 &&
              interp_bridge_lle_resume_pc() == 0x009001,
              "S8c wait: fired=%d calls=%d taken=%llu A=%04X resume=$%06X exp 0/1/0/0043/$009001",
              g_s8c_fired, g_s8c_calls, (unsigned long long)taken, g_c.A, (unsigned)interp_bridge_lle_resume_pc());
        break;
      case 2:
        CHECK(g_s8c_fired == 0 && g_s8c_calls == 1 && taken == 1 && g_s8c_pc == S8O_PC && g_c.A == 0x0043 &&
              interp_bridge_lle_resume_pc() == 0x009001,
              "S8c taken: fired=%d calls=%d taken=%llu pc=$%06X A=%04X resume=$%06X exp 0/1/1/$%06X/0043/$009001",
              g_s8c_fired, g_s8c_calls, (unsigned long long)taken, (unsigned)g_s8c_pc, g_c.A,
              (unsigned)interp_bridge_lle_resume_pc(), (unsigned)S8O_PC);
        break;
      case 3:
        CHECK(g_s8c_fired == 1 && g_s8c_calls == 1 && taken == 1 && interp_bridge_lle_resume_pc() == 0x00A000,
              "S8c diverted: fired=%d calls=%d taken=%llu resume=$%06X exp 1/1/1/$00A000",
              g_s8c_fired, g_s8c_calls, (unsigned long long)taken, (unsigned)interp_bridge_lle_resume_pc());
        break;
      }
      interp_bridge_set_edge_irq_hook(NULL);
      interp_bridge_set_irq_deadline(NULL);
      interp_bridge_set_master_deadline(0);
      g_test_irq_latch = 0; g_s8c_on = 0; g_test_owner_root = 0; g_test_resume_count = 0; g_test_snes.aluCtr = 0;
    }
    printf("S8c an IRQ at a compiled edge: taken in place, waited for, diverted to the owner, or unwound\n");

    /* S8u: a root frame's truncated tail goes on in the owner, never in a nested interpreter (whose RTS would come
     * back to the owner as the root's own NORMAL return). The code at the target must not run inside the root. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      g_test_owner_root = 1; g_test_resume_count = 1; g_test_snes.aluCtr = 0;
      g_s8o_calls = 0; g_s8u_on = 1;
      uint8_t prog[] = {0xEA, 0xEA, 0x4C,0x02,0x80};
      load(0x8000, prog, sizeof prog);
      uint8_t tail[] = {0x1A, 0x60};                    /* INC A / RTS at the target */
      load(0x9000, tail, sizeof tail);
      uint8_t idle[] = {0x4C,0x00,0xA0};                /* JMP $A000: where the RTS lands */
      load(0xA000, idle, sizeof idle);
      RAM[0x0200] = 0xFF; RAM[0x0201] = 0x9F;
      g_c.S = 0x01FF; g_c.A = 0;
      (void)interp_bridge_run_until_quiescent(&g_c, 0x008000);
      CHECK(g_s8o_calls == 1 && g_c.A == 1 && interp_bridge_lle_resume_pc() == 0x00A000,
            "S8u root truncated tail: calls=%d A=%04X resume=$%06X exp 1/0001/$00A000",
            g_s8o_calls, g_c.A, (unsigned)interp_bridge_lle_resume_pc());
      g_s8u_on = 0; g_test_owner_root = 0; g_test_resume_count = 0;
    }
    printf("S8u a root frame's truncated tail unwinds to the owner\n");

    /* S8w: a balanced run inside a compiled frame (an unproven call) stops at the slice deadline, as compiled code does at its
     * edges, and leaves through the unwind; it is not run on past the deadline to the callee's end. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      g_test_owner_root = 1; g_test_resume_count = 1; g_test_snes.aluCtr = 0;
      g_s8o_calls = 0; g_s8u_on = 2;
      g_c.master_cycles = 900;
      interp_bridge_set_master_deadline(1000);
      uint8_t prog[] = {0xEA, 0xEA, 0x4C,0x02,0x80};
      load(0x8000, prog, sizeof prog);
      uint8_t spin[] = {0x1A, 0x4C,0x00,0x90};          /* INC A / JMP $9000: never returns */
      load(0x9000, spin, sizeof spin);
      RAM[0x0200] = 0xFF; RAM[0x0201] = 0x8F;
      g_c.S = 0x01FF; g_c.A = 0;
      (void)interp_bridge_run_until_quiescent(&g_c, 0x008000);
      const uint32_t rpc = interp_bridge_lle_resume_pc();
      CHECK(g_s8o_calls == 1 && g_c.master_cycles >= 1000 && g_c.master_cycles < 1100 && (rpc == 0x009000 || rpc == 0x009001 || rpc == 0x009002),
            "S8w balanced run at the deadline: calls=%d master=%llu resume=$%06X exp 1/[1000,1100)/$00900x",
            g_s8o_calls, (unsigned long long)g_c.master_cycles, (unsigned)rpc);
      interp_bridge_set_master_deadline(0);
      g_s8u_on = 0; g_test_owner_root = 0; g_test_resume_count = 0;
    }
    printf("S8w a balanced run inside a compiled frame stops at the deadline\n");

    /* S8d (task D): a deadline unwind of a compiled frame is resumed by the owner-root probe alone. The root polls a
     * deadline at its first edge and unwinds (run 1); the next run starts at that PC with the deadline gone and must
     * re-enter the variant, with the frame records on (default) and with them off (SNESRECOMP_AOT_RECORDS=0): same
     * entries, same state, same resume PC. */
    for (int records = 1; records >= 0; records--) {
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      interp_bridge_set_aot_records(records);
      g_test_owner_root = 1; g_test_resume_count = 1; g_test_snes.aluCtr = 0;
      g_s8o_calls = 0; g_s8b_on = 1; g_s8b_hook_calls = 0; g_s8b_poll_fired = 0;
      g_c.master_cycles = 900;
      interp_bridge_set_master_deadline(1000);
      uint8_t prog[] = {0xEA, 0xEA, 0x4C,0x02,0x80};
      load(0x8000, prog, sizeof prog);
      uint8_t after[] = {0x1A, 0x4C,0x01,0x90};
      load(0x9000, after, sizeof after);
      RAM[0x0200] = 0xFF; RAM[0x0201] = 0x8F;
      g_c.S = 0x01FF;
      (void)interp_bridge_run_until_quiescent(&g_c, 0x008000);
      CHECK(g_s8o_calls == 1 && g_s8b_poll_fired == 1 && interp_bridge_lle_resume_pc() == S8O_PC,
            "S8d run 1 (records %d): calls=%d fired=%d resume=$%06X exp 1/1/$%06X", records, g_s8o_calls,
            g_s8b_poll_fired, (unsigned)interp_bridge_lle_resume_pc(), (unsigned)S8O_PC);
      interp_bridge_set_master_deadline(0);
      (void)interp_bridge_run_until_quiescent(&g_c, S8O_PC);
      CHECK(g_s8o_calls == 2 && g_s8b_poll_fired == 1 && g_c.A == 0x0043 && interp_bridge_lle_resume_pc() == 0x009001,
            "S8d run 2 (records %d): calls=%d fired=%d A=%04X resume=$%06X exp 2/1/0043/$009001", records,
            g_s8o_calls, g_s8b_poll_fired, g_c.A, (unsigned)interp_bridge_lle_resume_pc());
      g_s8b_on = 0; g_test_owner_root = 0; g_test_resume_count = 0;
    }
    interp_bridge_set_aot_records(1);
    printf("S8d a deadline resume works through the owner-root probe with and without frame records\n");

    /* S8v: the same suspended frame as S8r, but the resume table refuses its
     * variant. Nothing re-enters compiled code: the interpreter runs the
     * instruction at the record's PC itself (a JMP to itself, so the run ends
     * at the master deadline), and the variant is not entered again. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      g_test_resume_count = 1; g_s8r_frame = 1; g_s8r_first_poll_fired = 0; g_s8r_calls = 0;
      g_test_irq_latch = 151;
      interp_bridge_set_master_deadline(1000000);
      interp_bridge_set_irq_deadline(test_next_irq_latch);
      uint8_t scheduler[] = {0x22,0x00,0x81,0x00};   /* JSL the compiled root */
      load(0x8000, scheduler, sizeof scheduler);
      int rc = interp_bridge_run_until_quiescent(&g_c, 0x008000);
      CHECK(rc == 1 && g_aot_called == 1 && interp_bridge_lle_resume_pc() == S8R_PC &&
            g_c.S == S8R_ENTRY_S && g_s8r_calls == 0,
            "S8v suspend: rc=%d called=%d resume=$%06X S=%04X calls=%d exp 1/1/$%06X/%04X/0",
            rc, g_aot_called, (unsigned)interp_bridge_lle_resume_pc(), g_c.S, g_s8r_calls,
            (unsigned)S8R_PC, S8R_ENTRY_S);
      uint8_t jmp_self[] = {0x4C,0x03,0x81};          /* JMP $8103 at S8R_PC */
      load(S8R_PC, jmp_self, sizeof jmp_self);
      g_test_irq_latch = 0; interp_bridge_set_irq_deadline(NULL);
      g_test_reject_variant = 1;
      rc = interp_bridge_run_until_quiescent(&g_c, S8R_PC);
      printf("S8v refused variant is interpreted, not entered\n");
      CHECK(g_s8r_calls == 0 && g_c.A == 0 && !g_s8r_first_poll_fired,
            "refused: rc=%d calls=%d A=%04X poll=%d exp 0/0/0", rc, g_s8r_calls, g_c.A,
            g_s8r_first_poll_fired);
      CHECK(rc == 1 && interp_bridge_lle_resume_pc() == S8R_PC,
            "refused: rc=%d resume=$%06X exp 1/$%06X", rc,
            (unsigned)interp_bridge_lle_resume_pc(), (unsigned)S8R_PC);
      g_test_reject_variant = 0;
      interp_bridge_set_master_deadline(0);
      g_test_resume_count = 0; g_s8r_frame = 0; }

    /* S8p: the resumed compiled frame runs its register-access instruction in
     * place (interp_bridge_step_in_place): no unwind, no record; the frame goes
     * on at the next instruction (its own boundary poll then takes the IRQ).
     * The step is the interpreter's: its cycles and clock are what an
     * interpreted LDA abs charges, and the registers and flags arrive in the
     * frame. With a pre-opcode hook on its PC the step is refused (the interpreter owns it) and nothing ran. */
    for (int refuse = 0; refuse < 2; refuse++) {
      extern int g_tier2_capture_active;
      const int capture_saved = g_tier2_capture_active;
      g_tier2_capture_active = 0;   /* a capture run records every interpreted opcode: the step would refuse */
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; g_c.m_flag = 1; cpu_mirrors_to_p(&g_c);
      g_test_resume_count = 1; g_s8r_frame = 1; g_s8r_first_poll_fired = 0; g_s8r_calls = 0;
      g_s8r_inplace = 1; g_s8r_inplace_rc = -1;
      g_test_irq_latch = 151;
      interp_bridge_set_master_deadline(1000000);
      interp_bridge_set_irq_deadline(test_next_irq_latch);
      uint8_t scheduler[] = {0x22,0x00,0x81,0x00};
      load(0x8000, scheduler, sizeof scheduler);
      int rc = interp_bridge_run_until_quiescent(&g_c, 0x008000);
      CHECK(rc == 1 && interp_bridge_lle_resume_pc() == S8R_PC && g_s8r_calls == 0,
            "S8p suspend: rc=%d resume=$%06X calls=%d", rc,
            (unsigned)interp_bridge_lle_resume_pc(), g_s8r_calls);
      uint8_t lda[] = {0xAD,0x00,0x21, 0x4C,0x06,0x81};   /* LDA $2100; JMP self */
      load(S8R_PC, lda, sizeof lda);
      RAM[0x2100] = 0x5A;
      g_c.A = 0xFF00;
      if (refuse) interp_bridge_add_pre_opcode_hook(S8R_PC, observe_a);   /* a hook there: the interpreter owns the step */
      /* what the interpreter charges for it: the clock and cycles of the step */
      rc = interp_bridge_run_until_quiescent(&g_c, S8R_PC);
      printf("S8p in-place step inside the resumed frame: %s\n", refuse ? "refused" : "taken");
      if (!refuse) {
        CHECK(g_s8r_inplace_rc == 1 && g_s8r_calls == 1,
              "in place: rc=%d calls=%d exp 1/1", g_s8r_inplace_rc, g_s8r_calls);
        CHECK((g_c.A & 0xFF) == 0x5A && (g_c.A & 0xFF00) == 0xFF00 && !g_c._flag_Z,
              "in place: A=%04X Z=%d exp ..5A, B kept, Z=0", g_c.A, g_c._flag_Z);
        CHECK(g_s8r_inplace_cycles == 4 && g_s8r_inplace_master >= 4 * 6,
              "in place: %llu cycles %llu master exp 4 / >=24",
              (unsigned long long)g_s8r_inplace_cycles, (unsigned long long)g_s8r_inplace_master);
        CHECK(interp_bridge_lle_resume_pc() == S8R_PC + 3,
              "in place: continues at $%06X exp $%06X", (unsigned)interp_bridge_lle_resume_pc(),
              (unsigned)(S8R_PC + 3));
      } else {
        CHECK(g_s8r_inplace_rc == 0 && g_s8r_inplace_cycles == 0 && g_s8r_inplace_master == 0,
              "refused: rc=%d cycles=%llu exp 0/0 (nothing ran)", g_s8r_inplace_rc,
              (unsigned long long)g_s8r_inplace_cycles);
        interp_bridge_remove_pre_opcode_hook(S8R_PC, observe_a);
        hook_order = hook_a = hook_b = hook_c = hook_dest = 0;   /* the hook counters are shared with a later case */
      }
      g_s8r_inplace = 0; g_tier2_capture_active = capture_saved;
      g_test_irq_latch = 0; interp_bridge_set_irq_deadline(NULL);
      interp_bridge_set_master_deadline(0);
      g_test_resume_count = 0; g_s8r_frame = 0; }

    /* S8p on coprocessor carts: a step in place publishes nothing to the central bus queue, so it is refused on every board that has
     * a consumer of the S-CPU's cycles or of an access's time (cart.logPublishes: SA-1, GSU, Cx4, ...), stopped chip or not. */
    { static uint8_t placeholder;
      static uint8_t cx4_rom[0x10000], cx4_ram[0x2000];
      Cx4 *cx4 = cx4_create(cx4_rom, sizeof cx4_rom, cx4_ram, sizeof cx4_ram);
      struct { const char *what; int expect; } cs[] = {
          {"GSU stopped", 0}, {"GSU running", 0}, {"Cx4 halted", 0}, {"Cx4 running", 0}, {"SA-1", 0} };
      for (unsigned k = 0; k < sizeof cs / sizeof *cs; k++) {
        extern int g_tier2_capture_active;
        const int capture_saved = g_tier2_capture_active;
        g_tier2_capture_active = 0;
        g_test_cart.superfx = NULL; g_test_cart.cx4 = NULL; g_test_cart.sa1 = NULL;
        g_test_cart.logPublishes = true;
        g_test_gsu_quiet = UINT64_MAX;
        if (k < 2) { g_test_cart.superfx = (SuperFx *)(void *)&placeholder; g_test_gsu_quiet = k ? 0 : UINT64_MAX; }
        else if (k < 4) { g_test_cart.cx4 = cx4; cx4_reset(cx4); if (k == 3) cx4_write(cx4, 0x7f4f, 0); }
        else g_test_cart.sa1 = (Sa1 *)(void *)&placeholder;
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        g_c.emulation = 0; g_c._flag_I = 0; g_c.m_flag = 1; cpu_mirrors_to_p(&g_c);
        g_test_resume_count = 1; g_s8r_frame = 1; g_s8r_first_poll_fired = 0; g_s8r_calls = 0;
        g_s8r_inplace = 1; g_s8r_inplace_rc = -1;
        g_test_irq_latch = 151;
        interp_bridge_set_master_deadline(1000000);
        interp_bridge_set_irq_deadline(test_next_irq_latch);
        uint8_t scheduler[] = {0x22,0x00,0x81,0x00};
        load(0x8000, scheduler, sizeof scheduler);
        int rc = interp_bridge_run_until_quiescent(&g_c, 0x008000);
        CHECK(rc == 1 && g_s8r_calls == 0, "S8p cart suspend (%s): rc=%d", cs[k].what, rc);
        uint8_t lda[] = {0xAD,0x00,0x21, 0x4C,0x06,0x81};
        load(S8R_PC, lda, sizeof lda);
        RAM[0x2100] = 0x5A;
        (void)interp_bridge_run_until_quiescent(&g_c, S8R_PC);
        printf("S8p in-place step on a cart with %s: %s\n", cs[k].what, cs[k].expect ? "taken" : "refused");
        CHECK(g_s8r_inplace_rc == cs[k].expect, "in-place on %s: rc=%d exp %d", cs[k].what,
              g_s8r_inplace_rc, cs[k].expect);
        g_s8r_inplace = 0; g_tier2_capture_active = capture_saved;
        g_test_irq_latch = 0; interp_bridge_set_irq_deadline(NULL);
        interp_bridge_set_master_deadline(0);
        g_test_resume_count = 0; g_s8r_frame = 0; }
      g_test_cart.superfx = NULL; g_test_cart.cx4 = NULL; g_test_cart.sa1 = NULL;
      g_test_cart.logPublishes = false;
      g_test_gsu_quiet = UINT64_MAX;
      cx4_destroy(cx4); }

    /* S8h: a resumed compiled frame hands its instruction back in place
     * (interp_tier_dispatch_tail to its own PC). Today that instruction is
     * interpreted once and the record is dropped: the frame is not re-entered
     * at the next instruction, so the variant runs exactly once. J1 changes
     * this; the test pins the current behavior until then. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      g_test_resume_count = 1; g_s8r_frame = 1; g_s8r_first_poll_fired = 0; g_s8r_calls = 0;
      g_s8r_handback = 1;
      g_test_irq_latch = 151;
      interp_bridge_set_master_deadline(1000000);
      interp_bridge_set_irq_deadline(test_next_irq_latch);
      uint8_t scheduler[] = {0x22,0x00,0x81,0x00};   /* JSL the compiled root */
      load(0x8000, scheduler, sizeof scheduler);
      int rc = interp_bridge_run_until_quiescent(&g_c, 0x008000);
      CHECK(rc == 1 && interp_bridge_lle_resume_pc() == S8R_PC && g_s8r_calls == 0,
            "S8h suspend: rc=%d resume=$%06X calls=%d exp 1/$%06X/0", rc,
            (unsigned)interp_bridge_lle_resume_pc(), g_s8r_calls, (unsigned)S8R_PC);
      uint8_t jmp_self[] = {0x4C,0x03,0x81};          /* JMP $8103 at S8R_PC */
      load(S8R_PC, jmp_self, sizeof jmp_self);
      g_test_irq_latch = 0; interp_bridge_set_irq_deadline(NULL);
      rc = interp_bridge_run_until_quiescent(&g_c, S8R_PC);
      printf("S8h handed-back instruction is not re-entered at the next one\n");
      CHECK(g_s8r_calls == 1,
            "handback: variant entered %d times, exp 1 (interpreted after the handback)", g_s8r_calls);
      CHECK(rc == 1 && interp_bridge_lle_resume_pc() == S8R_PC,
            "handback: rc=%d resume=$%06X exp 1/$%06X", rc,
            (unsigned)interp_bridge_lle_resume_pc(), (unsigned)S8R_PC);
      g_s8r_handback = 0;
      interp_bridge_set_master_deadline(0);
      g_test_resume_count = 0; g_s8r_frame = 0; }

    /* S8h: an H/V IRQ falling inside a balanced run nested in a compiled frame is taken at the instruction boundary where
     * it falls, as the compiled edges take it (irq_deadline_hit), not at the end of the run. The master deadline is far:
     * only the IRQ line stops the run. The nested continuation must not run, and the unwind lands inside the run. */
    { memset(RAM, 0, MEMSZ); init_cpu();
      g_aot_nested_deadline = 1; g_after_nested_deadline = 0;
      g_c.emulation = 0; g_c._flag_I = 0; cpu_mirrors_to_p(&g_c);
      uint8_t scheduler[] = {0x22,0x00,0x81,0x00,0xa9,0x5a,0xad,0x20,0x00,0xd0,0xfb};
      uint8_t nested[] = {0xEA,0xEA,0xEA,0xEA,0xEA,0xEA,0xEA,0xEA,0x6b};   /* 8 NOPs ; RTL */
      load(0x8000,scheduler,sizeof scheduler); load(0x8300,nested,sizeof nested);
      g_test_irq_latch = 40; g_test_snes.hIrqEnabled = true;
      interp_bridge_set_master_deadline(1000000);
      interp_bridge_set_irq_deadline(test_next_irq_latch);
      int rc = interp_bridge_run_loop(&g_c,0x8000,0x8006,0x20,0);
      uint32_t resume = interp_bridge_lle_resume_pc();
      printf("S8h IRQ inside a nested balanced run is taken at its boundary\n");
      CHECK(rc == 1 && g_after_nested_deadline == 0 && g_c.A != 0xdead,
            "rc=%d after=%d A=%04X: the run went on past the IRQ", rc, g_after_nested_deadline, g_c.A);
      CHECK(resume > 0x8300 && resume < 0x8308, "resume=$%06X exp inside the 8 NOPs", (unsigned)resume);
      CHECK(g_c.master_cycles >= 40 && g_c.master_cycles < 120, "master=%llu exp stopped at the first boundary past 40, not at the run's end",
            (unsigned long long)g_c.master_cycles);
      interp_bridge_set_irq_deadline(NULL); interp_bridge_set_master_deadline(0);
      g_test_irq_latch = 0; g_test_snes.hIrqEnabled = false; g_aot_nested_deadline = 0;
    }

    /* A deadline inside scheduler -> AOT -> gap -> AOT belongs to the host,
     * not the nested gap's immediate bounce owner. Retain PHP/JSL and resume
     * the exact inner PC before any outer compiled continuation executes. */
    { memset(RAM, 0, MEMSZ); init_cpu();
      g_aot_nested_deadline = 1; g_after_nested_deadline = 0;
      uint8_t scheduler[] = {0x22,0x00,0x81,0x00,0xa9,0x5a,0xad,0x20,0x00,0xd0,0xfb};
      uint8_t nested[] = {0x08,0x22,0x00,0x82,0x00,0x28,0x6b};
      load(0x8000,scheduler,sizeof scheduler);load(0x8300,nested,sizeof nested);
      RAM[FAKE_AOT_2]=0x6b;
      interp_bridge_set_master_deadline(100);
      int rc=interp_bridge_run_loop(&g_c,0x8000,0x8006,0x20,0);
      uint32_t resume=interp_bridge_lle_resume_pc();
      printf("S8g nested deadline preserves inner PC and guest stack\n");
      CHECK(rc==1 && resume==FAKE_AOT_2,"rc=%d resume=%06X exp 1/008200",rc,resume);
      CHECK(g_after_nested_deadline==0 && g_c.A==0,"outer continuation ran after deadline");
      CHECK(g_c.S==0x1f8,"S=%04X exp 01F8 (both JSLs and PHP retained)",g_c.S);
      interp_bridge_set_master_deadline(0);g_aot_nested_deadline=0;
      if(resume==FAKE_AOT_2) {
        rc=interp_bridge_run_loop(&g_c,resume,0x8006,0x20,0);
        CHECK(rc==1 && g_c.S==0x1ff && (g_c.A&255)==0x5a,
              "resumed RTL/PLP/RTL must restore stack and reach caller");
      }
    }

    /* S9: the same rewrite below the paired AOT root belongs to a compiled
     * ancestor, not directly to the scheduler interpreter.  Finish that
     * ancestor's epilogue in the nested tier, propagate SKIP_1 through its
     * host frame, then let the root return normally to the bridge. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_nested_rewrite = 1;
      uint8_t caller[] = {
          0x22,0x00,0x81,0x00,                 /* JSL fake compiled root */
          0xAD,0x20,0x00, 0xD0,0xFB            /* scheduler yield loop */
      };
      uint8_t parent_epilogue[] = {0xAB,0x28,0x6B}; /* PLB; PLP; RTL */
      load(0x8000, caller, sizeof caller);
      load(0x8200, parent_epilogue, sizeof parent_epilogue);
      RAM[0x20] = 0;
      int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008004, 0x0020, 0);
      printf("S9 nested AOT rewritten return resumes compiled ancestor\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 1, "aot_called=%d exp 1", g_aot_called);
      CHECK(g_c.A == 0x0100,
            "A=%04X exp 0100 (compiled root resumed after parent)", g_c.A);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (all guest frames balanced)", g_c.S);
      CHECK(g_recomp_stack_top == 0, "recomp depth=%d exp 0", g_recomp_stack_top);
      g_aot_nested_rewrite = 0; }

    /* S9b: a direct nested bounce can rewrite past the interpreter owner's
     * stack boundary into a compiled ancestor. That ancestor epilogue must
     * execute in a nested tier and propagate SKIP_1, rather than being resumed
     * by both the interpreter and its compiled host frame. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_crosses_interp_owner = 1;
      g_post_return_skip = 1;
      uint8_t caller[] = {0x20,0x00,0x81, 0xA9,0x5A, 0x60};
      uint8_t ancestor_epilogue[] = {0x60};
      uint8_t nested[] = {0x20,0x00,0x82, 0xA9,0xEE, 0x60};
      load(0x8000, caller, sizeof caller);
      load(0x8200, ancestor_epilogue, sizeof ancestor_epilogue);
      load(0x8400, nested, sizeof nested);
      cpu_push_jsr_return_frame(&g_c);
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S9b rewritten return crossing interpreter owner skips ancestor\n");
      CHECK(rc == 1, "rc=%d exp 1", rc);
      CHECK(g_aot_called == 2, "aot_called=%d exp 2", g_aot_called);
      CHECK((g_c.A & 0xFF) == 0x5A,
            "A.lo=%02X exp 5A (compiled root consumed once)", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (ancestor consumed once)", g_c.S);
      CHECK(g_recomp_stack_top == 0, "recomp depth=%d exp 0", g_recomp_stack_top);
      g_aot_crosses_interp_owner = 0; }

    /* A compiled child can also consume the finite interpreter owner's own
     * return frame. Complete that host call without interpreting its popped
     * continuation or manufacturing a skip into an unrelated compiled host. */
    for (int frame_size = 2; frame_size <= 3; ++frame_size) {
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_aot_skips_interp_owner = frame_size; g_owner_target_result = 0;
      uint8_t owner[] = {0x20,0x00,0x81, 0xE6,0x22, 0xDB};
      load(0x8000, owner, sizeof owner);
      /* Model an ordinary generated host outside this finite bridge. */
      g_recomp_stack_top = 1; g_cpu_entry_s[0] = 0x01FF;
      if (frame_size == 2) cpu_push_jsr_return_frame(&g_c);
      else cpu_push_jsl_return_frame(&g_c);
      int rc = interp_bridge_run(&g_c, 0x008000);
      printf("S9c finite interpreter owner returns via %d-byte frame\n", frame_size);
      CHECK(rc == 1, "rc=%d exp 1 (owner completed)", rc);
      CHECK(g_owner_target_result, "popped owner frame must target its bridge");
      CHECK(RAM[0x22] == 0, "discarded owner continuation executed");
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF", g_c.S);
      CHECK(g_recomp_stack_top == 1, "unrelated compiled host was consumed");
      g_aot_skips_interp_owner = 0; g_recomp_stack_top = 0;
      uint8_t next[] = {0xA9,0x5A,0x60}; load(0x8500,next,sizeof next);
      cpu_push_jsr_return_frame(&g_c);
      rc = interp_bridge_run(&g_c,0x008500);
      CHECK(rc == 1 && g_c.S == 0x01FF && (g_c.A & 0xFF) == 0x5A,
            "completed owner left a stale unwind for the next call");
    }

    /* S10: a synchronous message box waits for fresh automatic-joypad data
     * by polling $4218/$4219. With no input it must yield to the host and
     * resume at the start of the hardware poll; once a button appears, it
     * exits through the original RTS with the caller frame balanced. */
    { memset(RAM, 0, MEMSZ); init_cpu();
      uint8_t c[] = {
          0xAD,0x12,0x42,                    /* LDA $4212 */
          0x89,0x01,                         /* BIT #$01 */
          0xD0,0xF9,                         /* BNE start */
          0xAD,0x18,0x42,                    /* LDA $4218 */
          0xD0,0x05,                         /* BNE done */
          0xAD,0x19,0x42,                    /* LDA $4219 */
          0xF0,0xEF,                         /* BEQ start */
          0x60                               /* done: RTS */
      };
      uint8_t scheduler_wait[] = {
          0xAD,0x20,0x00, 0xD0,0xFB          /* LDA $20; BNE self */
      };
      load(0x8000, c, sizeof c);
      load(0x8100, scheduler_wait, sizeof scheduler_wait);
      RAM[0x4212] = 0; RAM[0x4218] = 0; RAM[0x4219] = 0;
      /* Real JSR frame returning to the scheduler wait at $8100. */
      cpu_write8(&g_c, 0, g_c.S, 0x80); g_c.S--;
      cpu_write8(&g_c, 0, g_c.S, 0xFF); g_c.S--;
      int rc1 = interp_bridge_run_loop(&g_c, 0x008000,
                                       0x008100, 0x0020, 0);
      printf("S10 automatic-joypad wait yields and resumes\n");
      CHECK(rc1 == 1, "first rc=%d exp 1 (input wait yielded)", rc1);
      CHECK(g_c.S == 0x01FD, "yield S=%04X exp 01FD (caller retained)", g_c.S);
      CHECK(interp_bridge_lle_resume_pc() == 0x008000,
            "resume=$%06X exp $008000 (re-read joypad)",
            (unsigned)interp_bridge_lle_resume_pc());
      RAM[0x4218] = 0x80;                    /* host supplies a button */
      int rc2 = interp_bridge_run_loop(&g_c, interp_bridge_lle_resume_pc(),
                                       0x008100, 0x0020, 0);
      CHECK(rc2 == 1, "second rc=%d exp 1 (input observed)", rc2);
      CHECK(g_c.S == 0x01FF, "return S=%04X exp 01FF (balanced)", g_c.S); }

    /* S11: a dispatch-table row with no exact AOT M/X body is a known LLE
     * entry, not a mid-caller continuation.  cpu_dispatch_pc_from invokes
     * this bridge after the prior RTS already popped, so the current S is the
     * target's unwind watermark and the inherited return frame is consumed. */
    { memset(RAM, 0, MEMSZ); init_cpu();
      uint8_t c[] = {0xA9,0x44, 0x60};       /* LDA #$44 ; RTS */
      load(0x8300, c, sizeof c);
      cpu_push_jsr_return_frame(&g_c);       /* inherited target return frame */
      RecompReturn r = interp_tier_dispatch_popped_return(
          &g_c, 0x008300, 0x0082FE, 0x01FF);
      printf("S11 known non-AOT dispatch row executes exact LLE\n");
      CHECK(r == RECOMP_RETURN_NORMAL, "r=%d exp NORMAL", (int)r);
      CHECK((g_c.A & 0xFF) == 0x44, "A.lo=%02X exp 44", g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (inherited frame consumed)", g_c.S); }

    /* S12: the production feedback set must grow beyond the historical 4096
     * ceiling without dropping tuples. Kind is part of the tuple key, too. */
    { int before = 0, after = 0;
      interp_tier2_stats(&before, NULL, NULL);
      for (unsigned i = 0; i < 4352; ++i)
          Tier2CoverageTestRecord(0xC00000u + i, 0xC10000u + i,
                                  (uint8_t)(i & 3), 3, 1);
      Tier2CoverageTestRecord(0xD00000u, 0xD10000u, 3, 3, 1);
      Tier2CoverageTestRecord(0xD00000u, 0xD10000u, 3, 4, 1);
      interp_tier2_stats(&after, NULL, NULL);
      printf("S12 growable, kind-exact coverage set\n");
      CHECK(after == before + 4354, "sites=%d exp %d", after, before + 4354); }

    /* S13: a runtime-pointer JSR falls back to the interpreter at a state
     * handler whose 16-bit PLA consumes that inner JSR frame, then RTL
     * consumes the compiled caller's outer JSL frame. This is a clean guest
     * non-local return, not a balanced call return, so propagate at least
     * SKIP_1 even when the synthetic resolver has no matching ancestor. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_post_return_skip = 0;
      g_c.emulation = 0; g_c.m_flag = 0; g_c.x_flag = 0;
      cpu_mirrors_to_p(&g_c);
      uint8_t c[] = {0x68,0x6B};              /* PLA (16-bit) ; RTL */
      load(0x8400, c, sizeof c);
      cpu_push_jsl_return_frame(&g_c);        /* compiled caller's outer frame */
      cpu_push_jsr_return_frame(&g_c);        /* runtime dispatch's call frame */
      RecompReturn r = interp_tier_run_call_frame(
          &g_c, 0x008400, 0x0083FC, 2, NULL);
      printf("S13 runtime call propagates interpreted PLA; RTL NLR\n");
      CHECK(r == RECOMP_RETURN_SKIP_1, "r=%d exp SKIP_1", (int)r);
      CHECK(g_c.S == 0x01FF,
            "S=%04X exp 01FF (inner JSR and outer JSL consumed)", g_c.S); }

    /* S14: redirecting an ordinary instruction or a call directly to RTS
     * must decode RTS anew and consume exactly the inherited return frame. */
    for (unsigned i = 0; i < 2; ++i) {
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      uint8_t c[] = {i ? 0x20 : 0xA9, 0x00, 0x81, 0x60};
      load(0x8400, c, sizeof c); RAM[0x8500] = 0x60;
      cpu_push_jsr_return_frame(&g_c);
      interp_bridge_set_pre_opcode_hook(0x008400, redirect_to_return);
      int rc = interp_bridge_run(&g_c, 0x008400);
      interp_bridge_set_pre_opcode_hook(0, NULL);
      printf("S14 hook redirects %s to terminal RTS\n", i ? "JSR" : "LDA");
      CHECK(rc == 1 && g_c.S == 0x01FF, "rc=%d S=%04X", rc, g_c.S);
      CHECK(g_aot_called == 0, "abandoned call dispatched %d times", g_aot_called);
    }
    /* S14b: a run that switches stacks (TXS to another task's stack) and RTSes there has not returned to its caller:
     * the other task's RTS leaves S above the entry watermark, but only the pop of the run's own frame (after the
     * switch back) ends it. Without the stack-switch rule the first RTS exits with the other task's S. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c.m_flag = 0; g_c.x_flag = 0; cpu_mirrors_to_p(&g_c);
      uint8_t sw[]   = {0xA2,0xFF,0x04, 0x9A, 0x60};              /* LDX #$04FF ; TXS ; RTS (into the other task) */
      uint8_t task[] = {0xA9,0x42,0x00, 0xA2,0xFD,0x01, 0x9A, 0x60}; /* LDA #$0042 ; LDX #$01FD ; TXS ; RTS (back) */
      load(0x8400, sw, sizeof sw); load(0x8500, task, sizeof task);
      RAM[0x0500] = 0xFF; RAM[0x0501] = 0x84;                     /* the other task resumes at $8500 */
      cpu_push_jsr_return_frame(&g_c);
      int rc = interp_bridge_run(&g_c, 0x008400);
      printf("S14b a stack switch inside the run does not end it at the other task's RTS\n");
      CHECK(rc == 1 && g_c.S == 0x01FF, "rc=%d S=%04X exp 01FF", rc, g_c.S);
      CHECK(g_c.A == 0x0042, "A=%04X: the other task's code did not run in the run", g_c.A);
    }
    /* Explicit capture semantics survive a generated low-bank mirror and
     * distinguish an ordinary continuation whose entry equals its site. */
    for (unsigned tail = 0; tail < 2; ++tail) {
      memset(RAM, 0, MEMSZ); init_cpu(); g_post_return_skip = 0;
      g_c.emulation = 0; g_c.PB = 0xA6; cpu_mirrors_to_p(&g_c);
      uint8_t jump[] = {0xDC,0x00,0x10}; /* JML [$1000] */
      uint8_t body[] = {0xA9,0x07,0x60}; /* LDA #7 ; RTS */
      load(0xA69000, jump, sizeof jump); load(0xA69100, body, sizeof body);
      RAM[0x1000] = 0x00; RAM[0x1001] = 0x91; RAM[0x1002] = 0xA6;
      cpu_push_jsr_return_frame(&g_c);
      RecompReturn r = tail
          ? interp_tier_dispatch_tail_ex(&g_c, 0xA69000, 0x269000, g_c.S, 2, true)
          : interp_tier_dispatch_balanced(&g_c, 0xA69000, 0x269000, g_c.S, 2, true);
      CHECK(r == RECOMP_RETURN_NORMAL && g_c.S == 0x01FF && g_c.A == 7,
            "mirrored indirect tail=%u r=%d S=%04X A=%04X", tail, r, g_c.S, g_c.A);
    }
    { memset(RAM, 0, MEMSZ); init_cpu(); g_post_return_skip = 0;
      g_c.emulation = 0; g_c.PB = 0xA6; cpu_mirrors_to_p(&g_c);
      uint8_t body[] = {0xA9,0x07,0x60};
      load(0xA69200, body, sizeof body); cpu_push_jsr_return_frame(&g_c);
      RecompReturn r = interp_tier_dispatch_balanced(
          &g_c, 0xA69200, 0xA69200, g_c.S, 2, false);
      CHECK(r == RECOMP_RETURN_NORMAL && g_c.S == 0x01FF && g_c.A == 7,
            "ordinary continuation r=%d S=%04X A=%04X", r, g_c.S, g_c.A);
    }
    tier2_capture_flush();
    { FILE *f = fopen(journal, "rb"); char line[8192];
      int jump = 0, continuation = 0, false_target = 0;
      while (f && fgets(line, sizeof line, f)) {
        if (strstr(line, "\"site_pc24\":\"0xA69000\"") &&
            strstr(line, "\"target_pc24\":\"0xA69100\"") &&
            strstr(line, "\"site_kind\":\"indirect_goto\"") &&
            strstr(line, "\"completed_hits\":1")) jump = 1;
        if (strstr(line, "\"site_pc24\":\"0xA69200\"") &&
            strstr(line, "\"target_pc24\":\"0xA69200\"") &&
            strstr(line, "\"site_kind\":\"indirect_dispatch\"") &&
            strstr(line, "\"completed_hits\":1")) continuation = 1;
        if (strstr(line, "\"target_pc24\":\"0xA69202\"")) false_target = 1;
      }
      if (f) fclose(f);
      CHECK(jump, "journal must retain live jump PC and resolved destination");
      CHECK(continuation, "journal must retain ordinary continuation entry");
      CHECK(!false_target, "first instruction fall-through is not a discovered entry");
    }
    /* S15: composition is ordered/idempotent; redirection stops old-PC hooks
     * and classifies the destination opcode, including its return boundary. */
    { memset(RAM,0,MEMSZ);init_cpu();g_aot_called=0;
      interp_bridge_set_pre_opcode_hook(0,NULL);
      RAM[0x8000]=0xea;                    /* old PC is NOP */
      uint8_t c[]={0x20,0x00,0x81,0xa9,0x55,0x60}; /* destination JSR AOT; LDA #55; RTS */
      load(0x8010,c,sizeof(c));
      CHECK(interp_bridge_add_pre_opcode_hook(0x008000,observe_a),"first observer registered");
      CHECK(interp_bridge_add_pre_opcode_hook(0x808000,observe_a),"same observer/mirrored PC idempotent");
      CHECK(interp_bridge_add_pre_opcode_hook(0x008000,redirect_b),"second observer composed");
      CHECK(interp_bridge_add_pre_opcode_hook(0x008000,forbidden_c),"third observer registered");
      CHECK(interp_bridge_add_pre_opcode_hook(0x008010,observe_dest),"destination observer registered");
      cpu_push_jsr_return_frame(&g_c);
      int rc=interp_bridge_run(&g_c,0x008000);
      CHECK(rc==1 && g_c.S==0x01ff,"redirected routine returns balanced");
      CHECK(hook_order==12 && hook_a==1 && hook_b==1 && hook_c==0,"ordered composition and terminal redirect");
      CHECK(hook_dest==1 && g_aot_called==1,"destination hooks and JSR classification run");
      CHECK((g_c.A&0xff)==0x55 && g_c.X==0x23,"hook changes survive execution");
      init_cpu();RAM[0x8010]=0x60;          /* NOP -> RTS must recognize immediate return */
      cpu_push_jsr_return_frame(&g_c);
      rc=interp_bridge_run(&g_c,0x008000);
      CHECK(rc==1 && g_c.S==0x01ff,"redirected RTS is classified as return");
      interp_bridge_set_pre_opcode_hook(0,NULL);
    }
    /* S15b: combined game mods exceed 192 observers. Execute every site,
     * including the late registrations that MMX Boss Rush used to lose. */
    { memset(RAM,0,MEMSZ);init_cpu();hook_dest=0;
      interp_bridge_set_pre_opcode_hook(0,NULL);
      for(unsigned i=0;i<208;++i) {
        RAM[0x8000+i]=0xea;
        CHECK(interp_bridge_add_pre_opcode_hook(0x008000+i,observe_dest),
              "combined-mod observer %u registered",i);
      }
      RAM[0x8000+208]=0x60;
      cpu_push_jsr_return_frame(&g_c);
      int rc=interp_bridge_run(&g_c,0x008000);
      CHECK(rc==1 && g_c.S==0x01ff,"combined-mod routine returns balanced");
      CHECK(hook_dest==208,"every observer executes, including the late sites");
      interp_bridge_set_pre_opcode_hook(0,NULL);
    }
    /* Removable mod hooks share the native boundary with existing owners.
     * Mutations affect the next invocation, not the current callback order. */
    { init_cpu();mutable_order=0;uint32_t redirect=0;bool invoked=false;
      interp_bridge_set_pre_opcode_hook(0,NULL);
      CHECK(interp_bridge_add_pre_opcode_hook(0x008000,mutable_remove_self),"native self-remover registered");
      CHECK(interp_bridge_add_pre_opcode_hook(0x008000,mutable_add_late),"native later owner registered");
      CHECK(!interp_bridge_run_native_pre_opcode_hooks(&g_c,0x008000,&redirect,&invoked,NULL) && invoked,
            "native mutation invocation retains callback effects");
      CHECK(mutable_order==12,"self-removal must not skip later owner or run a newly added owner: %u",mutable_order);
      mutable_order=0;
      interp_bridge_run_native_pre_opcode_hooks(&g_c,0x008000,&redirect,&invoked,NULL);
      CHECK(mutable_order==23,"next invocation sees the updated ordered registry: %u",mutable_order);
      CHECK(interp_bridge_add_pre_opcode_hook(0x018000,mutable_late),"same-PC16 other bank registered");
      CHECK(interp_bridge_remove_pre_opcode_hook(0x008000,mutable_add_late),"remove exact first owner");
      CHECK(interp_bridge_remove_pre_opcode_hook(0x008000,mutable_late),"remove exact later owner");
      CHECK(interp_bridge_native_hooks_armed(0x008000),"other bank retains PC16 filter");
      invoked=true;
      CHECK(!interp_bridge_run_native_pre_opcode_hooks(&g_c,0x008000,&redirect,&invoked,NULL) && !invoked,
            "filter collision invokes no callback at the wrong full key");
      CHECK(interp_bridge_remove_pre_opcode_hook(0x018000,mutable_late),"remove final PC16 owner");
      CHECK(!interp_bridge_native_hooks_armed(0x008000),"last removal restores the unarmed native fast path");
      CHECK(!interp_bridge_remove_pre_opcode_hook(0x018000,mutable_late),"duplicate removal has no effect");
      interp_bridge_set_pre_opcode_hook(0,NULL);
    }
    /* S16: the always-on observability rings. One run of
     *   $8400 LDX #$05 / loop: DEX / BNE loop / STA $0420 /
     *         JSR $8200 (interpreted) / JSR $8100 (compiled) / RTS
     *   $8200 LDA #$33 / RTS
     * must leave exactly five control-transfer records -- the four taken
     * BNEs fold into ONE record, which is what keeps a spin's path in
     * readable -- and attribute the store to its exact instruction while the
     * compiled body sees no interpreter PC at all. */
    { memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      uint8_t c[] = {0xA2,0x05, 0xCA, 0xD0,0xFD, 0x8D,0x20,0x04,
                     0x20,0x00,0x82, 0x20,0x00,0x81, 0x60};
      uint8_t callee[] = {0xA9,0x33, 0x60};
      load(0x8400, c, sizeof c);
      load(0x8200, callee, sizeof callee);
      cpu_push_jsr_return_frame(&g_c);
      g_write_site_pc24 = g_aot_saw_site_pc24 = 0xFFFFFFFFu;
      const uint64_t e0 = interp_bridge_edge_total();
      int rc = interp_bridge_run(&g_c, 0x008400);
      printf("S16 edge ring folds a loop; write site and resume writes recorded\n");
      CHECK(rc == 1 && g_c.S == 0x01FF, "rc=%d S=%04X exp balanced return", rc, g_c.S);
      const uint64_t e1 = interp_bridge_edge_total();
      CHECK(e1 - e0 == 5, "edges recorded=%llu exp 5",
            (unsigned long long)(e1 - e0));
      static const struct { uint32_t from, to; int kind; uint32_t count; } want[5] = {
          {0x000000, 0x008400, INTERP_EDGE_ENTRY,    1},
          {0x008403, 0x008402, INTERP_EDGE_BRANCH,   4},
          {0x008408, 0x008200, INTERP_EDGE_CALL,     1},
          {0x008202, 0x00840B, INTERP_EDGE_RETURN,   1},
          {0x00840B, 0x008100, INTERP_EDGE_AOT_CALL, 1},
      };
      for (int i = 0; i < 5 && e1 - e0 == 5; i++) {
        InterpEdge e;
        CHECK(interp_bridge_edge_get(e0 + (uint64_t)i, &e), "edge %d readable", i);
        CHECK(e.from_pc24 == want[i].from && e.to_pc24 == want[i].to &&
              e.kind == want[i].kind && e.count == want[i].count,
              "edge %d = $%06X->$%06X %s x%u, exp $%06X->$%06X %s x%u", i,
              (unsigned)e.from_pc24, (unsigned)e.to_pc24,
              interp_bridge_edge_kind_name(e.kind), (unsigned)e.count,
              (unsigned)want[i].from, (unsigned)want[i].to,
              interp_bridge_edge_kind_name(want[i].kind),
              (unsigned)want[i].count);
      }
      InterpEdge gone;
      CHECK(!interp_bridge_edge_get(e1, &gone), "a not-yet-written record is refused");
      CHECK(g_write_site_pc24 == 0x008405,
            "store attributed to $%06X exp $008405", (unsigned)g_write_site_pc24);
      CHECK(g_aot_saw_site_pc24 == 0,
            "compiled body saw interp PC $%06X exp 0", (unsigned)g_aot_saw_site_pc24);
      CHECK(g_interp_wlog_pc24 == 0,
            "interp PC $%06X still published after the bridge returned",
            (unsigned)g_interp_wlog_pc24);

      const uint64_t r0 = interp_bridge_resume_total();
      const uint32_t before = interp_bridge_lle_resume_pc();
      interp_bridge_set_lle_resume_pc(0x00ABCD);
      InterpResumeEvent re;
      memset(&re, 0, sizeof re);
      CHECK(interp_bridge_resume_total() == r0 + 1 &&
            interp_bridge_resume_get(r0, &re) &&
            re.site == INTERP_RESUME_SITE_EXTERNAL &&
            re.kind == INTERP_RESUME_KIND_SET &&
            re.old_pc24 == (before & 0xFFFFFFu) && re.new_pc24 == 0x00ABCD,
            "external resume write recorded old->new with its site");
      CHECK(!strcmp(interp_bridge_resume_site_name(re.site), "external"),
            "site name '%s'", interp_bridge_resume_site_name(re.site));
      interp_bridge_set_lle_resume_pc(before);
    }
    /* S17: the stable-poll detector is defined by state, not by opcodes.
     * A loop that returns to its head with identical registers, having
     * written nothing and read only WRAM/ROM, can only be released by an
     * interrupt or DMA: it must yield (or, nested, hand outward) at that head
     * whatever its instructions are. A loop that makes progress, writes, or
     * reads a device must keep running. */
    for (int wide = 0; wide < 2; ++wide) {
      /* (a) nested frame, a shape no byte matcher knew: LDA/AND/BNE */
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0; g_abandon_called = 0;
      g_c.emulation = 0;
      g_aot_gap_walks_into_wait = 1;
      uint8_t scheduler[] = {
          0x22,0x00,0x81,0x00,                 /* JSL fake compiled root */
          0xA9,0x5A, 0x85,0x21,                /* observable continuation */
          0xAD,0x20,0x00, 0xD0,0xFB            /* primary wait */
      };
      uint8_t gap[] = {
          0x08, 0xE2,0x20,                     /* PHP; SEP #$20 */
          0xAD,0x10,0x00,                      /* loop: LDA flag */
          0x29,0x01,                           /*       AND #$01 */
          0xD0,0xF9,                           /*       BNE loop */
          0x28, 0x6B                           /* PLP; RTL */
      };
      if (wide) gap[1] = 0xC2;                 /* REP #$20: AND #$0001 */
      uint8_t gap16[] = {
          0x08, 0xC2,0x20, 0xAD,0x10,0x00, 0x29,0x01,0x00, 0xD0,0xF8,
          0x28, 0x6B
      };
      load(0x8000, scheduler, sizeof scheduler);
      if (wide) load(0x8300, gap16, sizeof gap16);
      else load(0x8300, gap, sizeof gap);
      RAM[0x10] = 0x01;
      const uint64_t r0 = interp_bridge_resume_total();
      int rc = interp_bridge_run_loop(&g_c, 0x008000, 0x008008, 0x20, 0);
      printf("S17a nested %d-bit LDA/AND/BNE wait hands outward\n", wide ? 16 : 8);
      CHECK(rc == 1 && !g_abandon_called, "nested wait must yield without abandon");
      CHECK(interp_bridge_lle_resume_pc() == 0x008303,
            "resume=$%06X exp $008303 (loop head)",
            (unsigned)interp_bridge_lle_resume_pc());
      CHECK(resume_ring_has(r0, INTERP_RESUME_SITE_STABLE_POLL,
                            INTERP_RESUME_KIND_UNWIND_ARM),
            "nested frame must hand the wait outward (stable_poll unwind_arm)");
      CHECK(g_c.S == 0x01FB && RAM[0x21] == 0, "frames retained, caller not run");
      RAM[0x10] = 0x00;                        /* interrupt clears the flag */
      rc = interp_bridge_run_loop(&g_c, interp_bridge_lle_resume_pc(),
                                  0x008008, 0x20, 0);
      CHECK(rc == 1 && g_c.S == 0x01FF && RAM[0x21] == 0x5A,
            "release resumes PLP/RTL and the caller once: S=%04X", g_c.S);
      CHECK(g_aot_called == 1 && g_abandon_called == 0,
            "nested body not re-entered or abandoned");
      g_aot_gap_walks_into_wait = 0;
    }
    /* (b) scheduler frame, long-indexed WRAM read: LDX; LDA long,X; BMI */
    { memset(RAM, 0, MEMSZ); init_cpu();
      const uint8_t c[] = {0xA2,0x02, 0xBF,0x0E,0x00,0x7E, 0x30,0xFA, 0x60};
      RAM[0x7E0010] = 0x80;
      int rc = run_poll_task(c, sizeof c);
      printf("S17b long-indexed WRAM wait yields at its head\n");
      CHECK(rc == 1 && interp_bridge_lle_resume_pc() == 0x008002,
            "rc=%d resume=$%06X exp $008002", rc,
            (unsigned)interp_bridge_lle_resume_pc());
      RAM[0x7E0010] = 0x00;
      rc = interp_bridge_run_loop(&g_c, interp_bridge_lle_resume_pc(),
                                  0x008100, 0x0020, 0);
      CHECK(rc == 1 && interp_bridge_lle_resume_pc() == 0x008100,
            "released loop must RTS to the scheduler wait: resume=$%06X",
            (unsigned)interp_bridge_lle_resume_pc()); }
    /* (c) negatives: each loop is released by the "device" on visit 10 and
     * must still be running then -- never parked early. */
    { static const struct { const char *what; uint8_t code[12]; int len;
                            uint32_t head, addr; uint8_t value; } neg[3] = {
        {"MMIO read ($4212)", {0xAD,0x12,0x42, 0x10,0xFB, 0x60}, 6,
         0x008000, 0x004212, 0x80},
        {"loop that writes", {0xAD,0x10,0x00, 0x8D,0x11,0x00, 0x10,0xF8, 0x60}, 9,
         0x008000, 0x000010, 0x80},
        {"loop that counts", {0xE8, 0xAD,0x10,0x00, 0x10,0xFA, 0x60}, 7,
         0x008000, 0x000010, 0x80},
      };
      for (int k = 0; k < 3; k++) {
        memset(RAM, 0, MEMSZ); init_cpu();
        g_poll_visits = 0;
        g_poll_answer_addr = neg[k].addr;
        g_poll_answer_value = neg[k].value;
        interp_bridge_set_pre_opcode_hook(neg[k].head, poll_device);
        int rc = run_poll_task(neg[k].code, neg[k].len);
        interp_bridge_set_pre_opcode_hook(0, NULL);
        printf("S17c %s is not a stable poll\n", neg[k].what);
        CHECK(rc == 1 && g_poll_visits == 10 &&
              interp_bridge_lle_resume_pc() == 0x008100,
              "rc=%d visits=%u resume=$%06X exp 10 visits then scheduler wait",
              rc, g_poll_visits, (unsigned)interp_bridge_lle_resume_pc());
      }
    }
    /* S18: a vblank wait on a direct-page flag its NMI handler clears, run
     * whole-program to a master deadline. Interpreted, every read below $2000
     * is live, so it spins to the deadline. Declared idle, the bridge replays
     * the wait's cycle instead -- and must stop at the same clock, cycle
     * count, PC and registers, with the same APU flushes, as spinning. */
    printf("[S18] declared idle poll: replayed to the deadline, same as spinning\n");
    { static const uint8_t wait[] = {0xA9,0xFF, 0x85,0x01,   /* LDA #$FF / STA $01 */
                                     0xA5,0x01, 0xD0,0xFC};  /* LDA $01 / BNE -4   */
      const S18Run spin = s18_run(wait, sizeof wait, 0, 1);
      const S18Run replay = s18_run(wait, sizeof wait, 0x008904, 1);
      CHECK(spin.rc == 1 && spin.site == INTERP_RESUME_SITE_DEADLINE &&
            spin.master >= 51000 && (spin.a & 0xFF) == 0xFF &&
            (spin.resume == 0x008904 || spin.resume == 0x008906),
            "spinning did not reach the deadline in the loop");
      if (!s18_same(&spin, &replay)) { s18_print("spin", &spin); s18_print("replay", &replay); }
      CHECK(s18_same(&spin, &replay), "replay differs from spinning");
      /* A coprocessor that may change what the S-CPU reads before the deadline
       * keeps the replay out (it is not resumable part-way): spun, identical;
       * quiet to or past the deadline: replayed. */
      g_test_quiet = 1000 + g_s18_span - 1;
      { const S18Run r = s18_run(wait, sizeof wait, 0x008904, 1);
        CHECK(s18_same(&spin, &r) && r.scpu_replayed == 0 && r.interpreted > 1000,
              "quiet short of the deadline: exp no replay (replayed %llu)",
              (unsigned long long)r.scpu_replayed); }
      g_test_quiet = 1000 + g_s18_span;
      { const S18Run r = s18_run(wait, sizeof wait, 0x008904, 1);
        CHECK(s18_same(&spin, &r) && r.scpu_replayed > 0,
              "quiet to the deadline: exp the replay"); }
      g_test_quiet = UINT64_MAX;
      CHECK(spin.interpreted > 1000 && replay.interpreted * 10 < spin.interpreted,
            "interpreted=%u/%u exp >1000 spinning, a tenth of that declared",
            spin.interpreted, replay.interpreted);

      /* Execution accounting. Every cycle of this run is either interpreted
       * or replayed, and a replayed cycle is not interpreted.
       * The replayed run charges the same total as spinning. */
      CHECK(spin.scpu_replayed == 0 && spin.scpu_interp == spin.cycles,
            "spin: interp=%llu replayed=%llu cycles=%llu",
            (unsigned long long)spin.scpu_interp,
            (unsigned long long)spin.scpu_replayed, (unsigned long long)spin.cycles);
      CHECK(replay.scpu_replayed > 0 &&
            replay.scpu_interp + replay.scpu_replayed == replay.cycles &&
            replay.scpu_interp < spin.scpu_interp,
            "replay: interp=%llu replayed=%llu cycles=%llu",
            (unsigned long long)replay.scpu_interp,
            (unsigned long long)replay.scpu_replayed,
            (unsigned long long)replay.cycles);

      /* Coprocessor interpreter work is its own counter: it neither raises
       * the S-CPU interpreted count nor eats the S-CPU's native cycles, even
       * when it exceeds every S-CPU cycle (the SA-1 runs faster and rarely
       * idles). The compiled share is whatever g_cpu.cycles charged beyond
       * the interpreted and replayed terms. */
      { InterpExecutionShare a, b;
        InterpExecutionShareGet(&a);
        /* 1000 cycles beyond the interpreted and replayed ones: compiled. */
        g_cpu.cycles = a.interp_cycles + a.scpu_replayed_cycles + 1000u;
        InterpExecutionShareGet(&a);
        const uint64_t all0 = interp816_cycles_total();
        cop_run(200000);                  /* far more cycles than the S-CPU ran */
        CHECK(interp816_cycles_total() - all0 >= 400000u,
              "coprocessor core did not run through the shared interpreter");
        InterpExecutionShareGet(&b);
        CHECK(b.interp_cycles == a.interp_cycles &&
              b.interp_insns == a.interp_insns,
              "SA-1 work leaked into the S-CPU interpreted counters");
        CHECK(b.sa1_interp_cycles - a.sa1_interp_cycles >= 400000u &&
              b.sa1_interp_insns - a.sa1_interp_insns == 200000u,
              "SA-1 interpreted work not counted under its own name");
        CHECK(a.native_cycles == 1000u && b.native_cycles == 1000u,
              "native cycles clamped or skewed by coprocessor work "
              "(native=%llu, exp 1000)", (unsigned long long)b.native_cycles);
        g_cpu.cycles = 0;
      }

      /* The FastROM mirror of the same PC is the same declaration. */
      const S18Run mirror = s18_run(wait, sizeof wait, 0x808904, 1);
      CHECK(s18_same(&spin, &mirror) && mirror.interpreted == replay.interpreted,
            "declaration through the $80 mirror is not the same");

      /* Lifetime: a declaration lasts across runs until cleared. */
      const S18Run again = s18_run(wait, sizeof wait, S18_KEEP, 1);
      CHECK(s18_same(&spin, &again) && again.interpreted == replay.interpreted,
            "declaration did not outlast its first run");
      interp_bridge_clear_idle_polls();
      const S18Run cleared = s18_run(wait, sizeof wait, S18_KEEP, 1);
      CHECK(s18_same(&spin, &cleared) && cleared.interpreted == spin.interpreted,
            "a cleared declaration still replays");
      int added = 1;
      for (uint32_t i = 0; i < 8; i++)
          added &= interp_bridge_set_idle_poll(0x009000 + i) ? 1 : 0;
      CHECK(added && interp_bridge_set_idle_poll(0x009000) &&
            !interp_bridge_set_idle_poll(0x009100),
            "8 slots, a repeat is accepted, the ninth PC is refused");
      interp_bridge_clear_idle_polls();
      CHECK(interp_bridge_set_idle_poll(0x009100), "clear frees the table");
      interp_bridge_clear_idle_polls();

      /* The step cap comes before the deadline: replay stops where spinning
       * would bail, with the same state, and leaves through the same exit. */
      printf("[S18] step cap before the deadline: replay stops at the cap\n");
      g_s18_span = 200000000;
      { const S18Run s = s18_run(wait, sizeof wait, 0, 1);
        S18Run d = s18_run(wait, sizeof wait, 0x008904, 1);
        /* With the fused ROM read, the exit's look at the resume PC (bridge_peek8 -> the claim) latches the open bus in the
         * spinning run only; that is how the product (integration) already behaves, and the fixture's claim latches like
         * the product's. The latch is the one thing a replay does not repeat, so the step-cap comparison leaves it out. */
        if (SNESRECOMP_INTERP_FUSED_ROM_READ) d.open_bus = s.open_bus;
        if (!s18_same(&s, &d)) { s18_print("spin", &s); s18_print("replay", &d); }
        CHECK(s18_same(&s, &d) && s.site == INTERP_RESUME_SITE_STEP_CAP &&
              s.master < 1000 + g_s18_span && d.interpreted * 10 < s.interpreted,
              "step cap: site=%d/%d interpreted=%u/%u", s.site, d.site,
              s.interpreted, d.interpreted); }
      g_s18_span = 50000;

      /* An HDMA stall inside the wait. Spinning pays it at the instruction
       * boundary the beam reaches it at, which moves the wait loop's phase
       * against the deadline: the NMI lands on another instruction of the
       * loop. A replay that charged it after the last replayed step would end
       * the loop a step or two off. Each run is also on the refresh grid
       * (every ~1364 clocks), long ones across 100+ points. */
      printf("[S18] HDMA stall and refresh inside the replayed wait: same boundary\n");
      g_test_refresh_lines = 1;
      { static const uint64_t spans[] = {9100, 9101, 9107, 9113, 9119, 30011, 151564};
        static const uint64_t stalls[] = {36, 48};
        int each_replayed = 1;
        for (unsigned k = 0; k < sizeof spans / sizeof *spans; k++)
          for (unsigned q = 0; q < 2; q++) {
            g_s18_span = spans[k];
            g_test_stall_at = 1000 + 9000; g_test_stall_clocks = (uint32_t)stalls[q];
            g_test_refresh_upto = 0; g_test_refresh_stalls = 0;
            const S18Run s = s18_run(wait, sizeof wait, 0, 1);
            g_test_stall_at = 1000 + 9000; g_test_stall_clocks = (uint32_t)stalls[q];
            g_test_refresh_upto = 0; g_test_refresh_stalls = 0;
            const S18Run d = s18_run(wait, sizeof wait, 0x008904, 1);
            if (!s18_same(&s, &d)) { s18_print("spin", &s); s18_print("replay", &d); }
            CHECK(s18_same(&s, &d),
                  "HDMA stall %llu, span %llu: replay differs from spinning",
                  (unsigned long long)stalls[q], (unsigned long long)spans[k]);
            if (spans[k] > 20000 && d.interpreted * 10 >= s.interpreted) each_replayed = 0;
          }
        CHECK(each_replayed, "the long waits were not replayed");
        g_test_stall_at = UINT64_MAX; g_test_stall_clocks = 0; }
      g_test_refresh_lines = 0;
      g_s18_span = 50000;

      /* Negative cases: each must run exactly as if nothing were declared,
       * interpreted step for step. */
      printf("[S18] negative: an IRQ that could fire mid-wait prevents replay\n");
      g_test_snes.vIrqEnabled = true;
      { const S18Run s = s18_run(wait, sizeof wait, 0, 0);
        const S18Run d = s18_run(wait, sizeof wait, 0x008904, 0);
        CHECK(s18_same(&s, &d) && d.interpreted == s.interpreted,
              "V-IRQ armed, I clear: interpreted=%u/%u exp equal",
              s.interpreted, d.interpreted); }
      g_test_snes.vIrqEnabled = false;
      g_test_snes.hIrqEnabled = true;
      { const S18Run s = s18_run(wait, sizeof wait, 0, 0);
        const S18Run d = s18_run(wait, sizeof wait, 0x008904, 0);
        CHECK(s18_same(&s, &d) && d.interpreted == s.interpreted,
              "H-IRQ armed, I clear: interpreted=%u/%u exp equal",
              s.interpreted, d.interpreted);
        /* With I set the armed timer cannot interrupt: replay is allowed. */
        const S18Run si = s18_run(wait, sizeof wait, 0, 1);
        const S18Run di = s18_run(wait, sizeof wait, 0x008904, 1);
        CHECK(s18_same(&si, &di) && di.interpreted * 10 < si.interpreted,
              "H-IRQ armed, I set: exp the same result, replayed"); }
      g_test_snes.hIrqEnabled = false;

      /* I may differ inside a cycle even when its endpoint state repeats.
       * The armed timer asserts after replay would have begun. */
      printf("[S18] IRQ mask changes inside the idle cycle\n");
      { static const uint8_t mask_cycle[] = {
            0xA9,0xFF, 0x85,0x01,          /* LDA #$FF / STA $01 */
            0x78, 0xA5,0x01, 0x58, 0xEA,  /* SEI / poll / CLI / NOP */
            0xD0,0xF9};                   /* BNE $8904 */
        g_test_snes.hIrqEnabled = true;
        g_test_irq_master = 10000;
        g_test_snes.inIrq = false;
        const S18Run s = s18_run(mask_cycle, sizeof mask_cycle, 0, 1);
        g_test_snes.inIrq = false;
        const S18Run d = s18_run(mask_cycle, sizeof mask_cycle, 0x008905, 1);
        if (!s18_same(&s, &d)) { s18_print("spin", &s); s18_print("declared", &d); }
        CHECK(s18_same(&s, &d) && s.site == INTERP_RESUME_SITE_IRQ_PENDING &&
              s.interpreted == d.interpreted && s.master < 51000,
              "changing I skipped IRQ: site=%d/%d master=%llu/%llu", s.site,
              d.site, (unsigned long long)s.master, (unsigned long long)d.master);
        g_test_irq_master = 0;
        g_test_snes.inIrq = false;
        g_test_snes.hIrqEnabled = false; }

      printf("[S18] negative: a pending IRQ ends the run before any replay\n");
      g_test_snes.inIrq = true;
      { const S18Run s = s18_run(wait, sizeof wait, 0, 0);
        const S18Run d = s18_run(wait, sizeof wait, 0x008904, 0);
        CHECK(s18_same(&s, &d) && s.site == INTERP_RESUME_SITE_IRQ_PENDING &&
              s.interpreted == 1 && d.interpreted == 1,
              "pending IRQ: site=%d/%d interpreted=%u/%u", s.site, d.site,
              s.interpreted, d.interpreted); }
      g_test_snes.inIrq = false;

      printf("[S18] negative: a declared poll that reads a device is not exempt\n");
      { static const uint8_t port[] = {0xAD,0x40,0x21,         /* LDA $2140 */
                                       0xD0,0xFB};             /* BNE -5    */
        const S18Run s = s18_run(port, sizeof port, 0, 1);
        const S18Run d = s18_run(port, sizeof port, 0x008900, 1);
        if (!s18_same(&s, &d)) { s18_print("spin", &s); s18_print("declared", &d); }
        CHECK(s18_same(&s, &d) && d.interpreted == s.interpreted &&
              s.interpreted > 1000,
              "APU-port poll: interpreted=%u/%u exp equal", s.interpreted,
              d.interpreted); }

      printf("[S18] negative: a device read elsewhere in the cycle prevents replay\n");
      { static const uint8_t mixed[] = {0xA9,0xFF, 0x85,0x01,   /* LDA #$FF / STA $01 */
                                        0xA5,0x01,              /* LDA $01            */
                                        0x0D,0x11,0x42,         /* ORA $4211 (TIMEUP) */
                                        0xD0,0xF9};             /* BNE -7             */
        const S18Run s = s18_run(mixed, sizeof mixed, 0, 1);
        const S18Run d = s18_run(mixed, sizeof mixed, 0x008904, 1);
        CHECK(s18_same(&s, &d) && d.interpreted == s.interpreted,
              "$4211 in the cycle: interpreted=%u/%u exp equal",
              s.interpreted, d.interpreted); }

      printf("[S18] negative: HDMA into the WRAM port prevents replay\n");
      { static Dma s_dma;
        memset(&s_dma, 0, sizeof s_dma);
        s_dma.channel[3].hdmaActive = true;
        s_dma.channel[3].bAdr = 0x80;           /* $2180 WMDATA */
        g_test_snes.dma = &s_dma;
        const S18Run s = s18_run(wait, sizeof wait, 0, 1);
        const S18Run d = s18_run(wait, sizeof wait, 0x008904, 1);
        CHECK(s18_same(&s, &d) && d.interpreted == s.interpreted,
              "HDMA to $2180: interpreted=%u/%u exp equal", s.interpreted,
              d.interpreted);
        s_dma.channel[3].bAdr = 0x18;           /* $2118 VMDATAL: harmless */
        const S18Run v = s18_run(wait, sizeof wait, 0x008904, 1);
        CHECK(s18_same(&s, &v) && v.interpreted * 10 < s.interpreted,
              "HDMA to VRAM: exp replayed");
        g_test_snes.dma = NULL; }
      interp_bridge_clear_idle_polls();
    }
    /* S19: the quiescent detector's candidates. A loop whose state at a PC
     * alternates (EOR #$01 / BRA) recurs only every second visit, so the most
     * recent visit to that PC never matches; the detector must still find the
     * older entry. Each case pins the step at which it fires on the full
     * 64-entry scan, so any faster lookup has to reproduce it exactly. */
    printf("[S19] quiescent detector: candidates beyond the last same-PC visit\n");
    { static const uint8_t alt[] = {0x49,0x01, 0x80,0xFC};      /* EOR #$01 / BRA -4 */
      uint8_t alt_long[2 + 29 + 2];                             /* EOR, 29 NOPs, BRA */
      alt_long[0] = 0x49; alt_long[1] = 0x01;
      memset(alt_long + 2, 0xEA, 29);
      alt_long[31] = 0x80; alt_long[32] = (uint8_t)(0x100 - 33);
      static const uint8_t cyc4[] = {0x1A, 0x29,0x03, 0x80,0xFB};  /* INC A / AND #3 / BRA */
      static const uint8_t wait[] = {0xAF,0x00,0x20,0x7E, 0xF0,0xFA}; /* LDA $7E2000 / BEQ */
      static const uint8_t count[] = {0xE8, 0x80,0xFD};         /* INX / BRA (16-bit X) */
      struct { const char *what; const uint8_t *code; int len, x16, quiescent;
               unsigned expect; } cases[] = {
        {"EOR #$01 / BRA alternates A", alt, (int)sizeof alt, 0, 1, 68u},
        {"alternating over 31 PCs", alt_long, (int)sizeof alt_long, 0, 1, 125u},
        {"A cycles through four values", cyc4, (int)sizeof cyc4, 0, 1, 73u},
        {"stable WRAM wait", wait, (int)sizeof wait, 0, 1, 66u},
        {"counting loop is never stable", count, (int)sizeof count, 1, 0, 22223u},
      };
      for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        const S19Run r = s19_run(cases[k].code, cases[k].len, cases[k].x16);
        printf("    %s: rc=%d site=%d steps=%u resume=$%06X\n", cases[k].what,
               r.rc, r.site, r.steps, (unsigned)r.resume);
        CHECK(r.site == (cases[k].quiescent ? INTERP_RESUME_SITE_QUIESCENT
                                            : INTERP_RESUME_SITE_DEADLINE),
              "%s: site=%d", cases[k].what, r.site);
        CHECK(r.steps == cases[k].expect, "%s: fired after %u steps, exp %u",
              cases[k].what, r.steps, cases[k].expect);
      }
    }
    /* S20: refresh tax owed at the compiled -> interpreted handover. Generated
     * code settles the tax per block (WatchdogCheck) and the interpreter after
     * each opcode, so clocks a compiled body charged after its last block
     * entry are still owed when it bounces into the interpreter. The first
     * interpreted step must settle them before it samples the deadline and
     * IRQs; otherwise that step runs 40 master clocks per owed line early.
     * With nothing owed the handover must stay as it was. */
    printf("[S20] refresh tax owed at the compiled -> interpreted handover\n");
    { static const uint8_t code[] = {0x1A, 0x1A, 0x80,0xFC};   /* INC A / INC A / BRA -4 */
      struct { const char *what; uint64_t owed; uint16_t a; uint32_t resume; } cases[] = {
        {"nothing owed: the first opcode runs, then the deadline", 0, 1, 0x008B01u},
        {"one line owed: settled before the first opcode runs",   40, 0, 0x008B00u},
      };
      for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        memset(RAM, 0, MEMSZ); init_cpu();
        g_c.emulation = 0; cpu_mirrors_to_p(&g_c);
        load(0x8B00, code, sizeof code);
        interp_bridge_reset_dynamic_cache();
        g_c.master_cycles = 1000;
        interp_bridge_set_master_deadline(1001);
        g_refresh_owed = cases[k].owed;
        const uint64_t ev0 = interp_bridge_resume_total();
        const int rc = interp_bridge_run_until_quiescent(&g_c, 0x008B00);
        interp_bridge_set_master_deadline(0);
        g_refresh_owed = 0;
        int site = -1;
        { InterpResumeEvent e;
          const uint64_t n = interp_bridge_resume_total();
          if (n > ev0 && interp_bridge_resume_get(n - 1, &e)) site = e.site; }
        const uint32_t resume = interp_bridge_lle_resume_pc();
        printf("    %s: rc=%d site=%d master=%llu A=%04X resume=$%06X\n",
               cases[k].what, rc, site, (unsigned long long)g_c.master_cycles,
               g_c.A, (unsigned)resume);
        CHECK(site == INTERP_RESUME_SITE_DEADLINE, "%s: site=%d", cases[k].what, site);
        CHECK(g_c.A == cases[k].a, "%s: A=%04X exp %04X", cases[k].what, g_c.A, cases[k].a);
        CHECK(resume == cases[k].resume, "%s: resume=$%06X exp $%06X",
              cases[k].what, (unsigned)resume, (unsigned)cases[k].resume);
        CHECK(g_c.master_cycles >= 1000 + cases[k].owed, "%s: tax not settled", cases[k].what);
      }
    }
    /* S21: an RTL trampoline in a compiled routine entered by JSR: PHK;
     * PEA cont-1; PEA rtl-1; JML callee. The callee's RTS pops the inner
     * frame, which is deeper than the routine's entry S, and lands on an RTL
     * that pops the outer frame back into the routine. The generated RTS
     * hands that continuation to interp_tier_dispatch_tail with the routine's
     * entry S: the routine's rest must run up to its own RTS, not stop at the
     * RTL and leave the hand-pushed bytes' place in the caller's frame. */
    { memset(RAM, 0, MEMSZ); init_cpu();
      g_c.emulation = 0; cpu_mirrors_to_p(&g_c);
      uint8_t cont[] = {0xA9,0x5A, 0x60};    /* LDA #$5A ; RTS */
      uint8_t rtl[]  = {0x6B};               /* RTL */
      load(0x8505, cont, sizeof cont);
      load(0x8601, rtl, sizeof rtl);
      cpu_push_jsr_return_frame(&g_c);       /* routine's own frame */
      const uint16 entry_s = g_c.S;          /* $01FD */
      cpu_write8(&g_c, 0, g_c.S--, 0x00);    /* PHK */
      cpu_write8(&g_c, 0, g_c.S--, 0x85);    /* PEA $8504 */
      cpu_write8(&g_c, 0, g_c.S--, 0x04);
      cpu_write8(&g_c, 0, g_c.S--, 0x86);    /* PEA $8600 */
      cpu_write8(&g_c, 0, g_c.S--, 0x00);
      g_c.S = (uint16)(g_c.S + 2);           /* callee's RTS pops $8600 */
      RecompReturn r = interp_tier_dispatch_tail(
          &g_c, 0x008601, 0x0084FF, entry_s, 2);
      printf("S21 RTL trampoline continuation runs to the routine's RTS\n");
      CHECK(r == RECOMP_RETURN_NORMAL, "r=%d exp NORMAL", (int)r);
      CHECK((g_c.A & 0xFF) == 0x5A, "A.lo=%02X exp 5A (continuation skipped)",
            g_c.A & 0xFF);
      CHECK(g_c.S == 0x01FF, "S=%04X exp 01FF (routine's frame popped)", g_c.S); }

    /* S31: where an interpreted $420B write sits in the bus cycles: the end
     * of its write cycle from the instruction's start, the cycle after it and
     * the cycle the DMA preempts (the next instruction's operand fetch, or an
     * internal cycle after a one-byte opcode). */
    { static const struct { const char *what; uint32_t pc; uint8_t memsel, m; uint8_t code[8]; int len;
                            uint32_t write_end, next, preempted; } cases[] = {
        /* STY $420B ; SEP #$20 ; RTS -- slow ROM: 8+8+8 then the 6-clock write */
        { "slow ROM, operand next", 0x008000, 0, 1, {0x8C,0x0B,0x42, 0xE2,0x20, 0x60}, 6, 30, 8, 8 },
        /* STA $420B ; RTS -- RTS's second cycle is internal */
        { "slow ROM, one-byte next", 0x008000, 0, 1, {0x8D,0x0B,0x42, 0x60}, 4, 30, 8, 6 },
        /* STA $420B ; LDA #$01 ; RTS -- fast ROM ($80:8000, MEMSEL set) */
        { "fast ROM, operand next", 0x808000, 1, 1, {0x8D,0x0B,0x42, 0xA9,0x01, 0x60}, 6, 24, 6, 6 },
        /* STA $420B,X ; NOP ; RTS -- the index cycle comes before the write */
        { "slow ROM, indexed store", 0x008000, 0, 1, {0x9D,0x0B,0x42, 0xEA, 0x60}, 5, 36, 8, 6 },
        /* STA $420B (16-bit) ; LDA #$0001 ; RTS -- the $420C byte follows */
        { "slow ROM, word store", 0x008000, 0, 0, {0x8D,0x0B,0x42, 0xA9,0x01,0x00, 0x60}, 7, 30, 6, 8 },
      };
      printf("S31 DMA edge of an interpreted $420B write\n");
      for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
          memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
          g_c.emulation = 0; g_c.m_flag = cases[k].m; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c);
          g_memsel = cases[k].memsel;
          load(cases[k].pc, cases[k].code, cases[k].len);
          cpu_push_jsr_return_frame(&g_c);
          g_dma_edge_ok = -1; memset(&g_dma_edge, 0, sizeof g_dma_edge);
          (void)interp_bridge_run(&g_c, cases[k].pc);
          CHECK(g_dma_edge_ok == 1 && g_dma_edge.write_end == cases[k].write_end &&
                g_dma_edge.next == cases[k].next && g_dma_edge.preempted == cases[k].preempted,
                "%s: ok=%d edge=%u/%u/%u exp %u/%u/%u", cases[k].what, g_dma_edge_ok,
                g_dma_edge.write_end, g_dma_edge.next, g_dma_edge.preempted,
                cases[k].write_end, cases[k].next, cases[k].preempted);
      }
      g_memsel = 0; }

    /* S32: where a line's HDMA request inside an interpreted instruction
     * takes the bus. STZ $7F48,X from slow ROM is fetch, two operand fetches,
     * an index cycle and the write (8 8 8 6 8): requests are seen at the
     * checks 4 clocks before and at a read's end and at the end of other
     * cycles; the next cycle runs whole and the HDMA starts at its end, before
     * the cycle after it (DEX, a one-byte opcode: its second cycle is
     * internal). A refresh point stalls 40 clocks at the check that reaches it. */
    { static const struct { uint64_t refresh; uint64_t at; bool ok; uint64_t start; uint32_t cc; } cases[] = {
        { UINT64_MAX,  5, true, 16, 8 },   /* seen at the fetch's end: the lo fetch runs */
        { UINT64_MAX, 26, true, 38, 8 },   /* seen at the index cycle's end: the write runs */
        { UINT64_MAX, 33, true, 46, 6 },   /* seen at the write's end: DEX's fetch runs */
        { UINT64_MAX, 39, false, 0, 0 },   /* after the instruction */
        { 10,         26, true, 64, 6 },   /* refresh at the lo fetch's check: all later +40 */
      };
      printf("S32 HDMA edge inside an interpreted instruction\n");
      g_snes_hdma_edge_hook = NULL;
      for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
          memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
          g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; g_c.X = 1; cpu_mirrors_to_p(&g_c);
          static const uint8_t code[] = {0x9E,0x48,0x7F, 0xCA, 0x60};
          load(0x8000, code, sizeof code);
          cpu_push_jsr_return_frame(&g_c);
          const uint64_t base = 1000;
          g_c.master_cycles = base;
          g_test_refresh_point = cases[k].refresh == UINT64_MAX ? UINT64_MAX : base + cases[k].refresh;
          g_hdma_probe_n = 1; g_hdma_probe_at[0] = base + cases[k].at;
          g_hdma_probe_ok[0] = !cases[k].ok;
          (void)interp_bridge_run(&g_c, 0x008000);
          g_test_refresh_point = UINT64_MAX;
          CHECK(g_hdma_probe_n == 0 && g_hdma_probe_ok[0] == cases[k].ok &&
                (!cases[k].ok || (g_hdma_probe_start[0] == base + cases[k].start &&
                                  g_hdma_probe_cc[0] == cases[k].cc)),
                "request +%llu (refresh %s): ok=%d start=+%llu cc=%u exp %d +%llu %u",
                (unsigned long long)cases[k].at, cases[k].refresh == UINT64_MAX ? "none" : "+10",
                g_hdma_probe_ok[0], (unsigned long long)(g_hdma_probe_start[0] - base),
                g_hdma_probe_cc[0], cases[k].ok, (unsigned long long)cases[k].start, cases[k].cc);
      }
      g_hdma_probe_n = -1; }

    /* S34: the S-CPU cycles the SA-1 is given, for its shared-memory conflicts: each cycle's
     * start, length and address. STZ $7F48,X from slow ROM: three 8-clock fetches, the index
     * cycle (6 clocks, the address before it stays on the bus), the 8-clock write; then the next
     * opcode's fetch is predicted for an SA-1 brought up to the instruction's end. A refresh
     * point runs its 40-clock stall, logged as a refresh, between the cycle the point falls in
     * and the next one (the FPGA core holds the CPU at the cycle's end), and every cycle after
     * moves; where the point falls in the instruction's last cycle the refresh comes before the
     * predicted fetch. */
    { typedef struct { uint16_t start, length; uint32_t address; int kind; } Cyc;
      static const struct { uint64_t refresh; unsigned n; Cyc c[8]; } cases[] = {
        { UINT64_MAX, 6, { {0, 8, 0x008000, SA1_CPU_CYCLE_BUS}, {8, 8, 0x008001, SA1_CPU_CYCLE_BUS},
                           {16, 8, 0x008002, SA1_CPU_CYCLE_BUS}, {24, 6, 0x008002, SA1_CPU_CYCLE_BUS},
                           {30, 8, 0x007f49, SA1_CPU_CYCLE_BUS}, {38, 8, 0x008003, SA1_CPU_CYCLE_NEXT} } },
        /* the point (+10) falls in the second cycle (8..16): the refresh follows that cycle, with the
         * third cycle's address on the bus, and the cycles after it are 40 clocks later */
        { 10, 6, { {0, 8, 0x008000, SA1_CPU_CYCLE_BUS}, {8, 8, 0x008001, SA1_CPU_CYCLE_BUS},
                   {16, 40, 0x008002, SA1_CPU_CYCLE_REFRESH}, {56, 8, 0x008002, SA1_CPU_CYCLE_BUS},
                   {64, 6, 0x008002, SA1_CPU_CYCLE_BUS}, {70, 8, 0x007f49, SA1_CPU_CYCLE_BUS} } },
        /* the point (+34) falls in the last cycle, the write: the refresh comes after it and before the
         * next opcode's fetch (the fetch's address on the bus) */
        { 34, 7, { {0, 8, 0x008000, SA1_CPU_CYCLE_BUS}, {8, 8, 0x008001, SA1_CPU_CYCLE_BUS},
                   {16, 8, 0x008002, SA1_CPU_CYCLE_BUS}, {24, 6, 0x008002, SA1_CPU_CYCLE_BUS},
                   {30, 8, 0x007f49, SA1_CPU_CYCLE_BUS}, {38, 40, 0x008003, SA1_CPU_CYCLE_REFRESH},
                   {38, 8, 0x008003, SA1_CPU_CYCLE_NEXT} } },   /* (this clock is not charged the stall) */
      };
      printf("S34 S-CPU cycles for the SA-1\n");
      g_snes_hdma_edge_hook = NULL;
      Cart *const saved_cart = g_test_snes.cart;
      g_test_snes.cart = &g_test_cart;
      g_test_cart.sa1 = (Sa1 *)(void *)&g_test_cart_sa1_placeholder;
      g_test_cart.logPublishes = true;
      g_test_cart.noteCpuCycle = note_cpu_cycle;
      for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
          memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
          g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; g_c.X = 1; cpu_mirrors_to_p(&g_c);
          static const uint8_t code[] = {0x9E,0x48,0x7F, 0xCA, 0x60};
          load(0x8000, code, sizeof code);
          cpu_push_jsr_return_frame(&g_c);
          const uint64_t base = 1000;
          g_c.master_cycles = base;
          g_test_refresh_point = cases[k].refresh == UINT64_MAX ? UINT64_MAX : base + cases[k].refresh;
          g_sync_n = 0;
          (void)interp_bridge_run(&g_c, 0x008000);
          g_test_refresh_point = UINT64_MAX;
          bool ok = g_sync_n >= cases[k].n;
          unsigned bad = 0;
          for (unsigned i = 0; ok && i < cases[k].n; i++) {
              const Cyc *c = &cases[k].c[i];
              ok = g_sync_log[i].start == base + c->start && g_sync_log[i].length == c->length &&
                   g_sync_log[i].address == c->address && g_sync_log[i].kind == c->kind;
              bad = i;
          }
          CHECK(ok, "refresh %s: %u cycles, cycle %u is %llu+%u %06X kind %d",
                cases[k].refresh == UINT64_MAX ? "none" : "set", g_sync_n, bad,
                (unsigned long long)(g_sync_log[bad].start - base), g_sync_log[bad].length,
                g_sync_log[bad].address, g_sync_log[bad].kind);
      }
      g_test_cart.noteCpuCycle = NULL;
      g_test_cart.sa1 = NULL;
      g_test_cart.logPublishes = false;
      g_test_snes.cart = saved_cart; }

    /* S34c: STP keeps the CPU on itself, so the fetch that follows it is the STP's own, not the byte after: the log's anticipated
     * entry is that fetch (a prediction of the next byte was wrong at every repeat: a halt between them put it out of order). */
    { Cart *const saved_cart = g_test_snes.cart;
      g_test_snes.cart = &g_test_cart;
      g_test_cart.sa1 = (Sa1 *)(void *)&g_test_cart_sa1_placeholder;
      g_test_cart.logPublishes = true;
      g_test_cart.noteCpuCycle = note_cpu_cycle;
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      static const uint8_t stp[] = {0xDB};
      load(0x8000, stp, sizeof stp);
      cpu_push_jsr_return_frame(&g_c);
      g_c.master_cycles = 1000;
      g_test_refresh_point = UINT64_MAX;
      g_sync_n = 0;
      interp_bridge_set_master_deadline(1000 + 40);
      (void)interp_bridge_run(&g_c, 0x008000);
      interp_bridge_set_master_deadline(0);
      printf("S34c STP's anticipated fetch is the STP\n");
      bool seen = false;
      for (unsigned i = 0; i < g_sync_n && i < sizeof g_sync_log / sizeof *g_sync_log; i++)
          if (g_sync_log[i].kind == SA1_CPU_CYCLE_NEXT) { seen = true; CHECK(g_sync_log[i].address == 0x008000, "STP: NEXT is %06X exp 008000", g_sync_log[i].address); break; }
      CHECK(seen, "STP: no anticipated fetch logged (%u entries)", g_sync_n);
      g_test_cart.noteCpuCycle = NULL;
      g_test_cart.sa1 = NULL;
      g_test_cart.logPublishes = false;
      g_test_snes.cart = saved_cart; }

    /* S34d: an HDMA request that falls inside an instruction published to a board whose chip syncs to an access's time (no SA-1:
     * Super FX, Cx4, DSP-1, S-DD1) halts at its own cycle, not at the end of the published cycles: the log is cut back to the halt,
     * the halt's entries follow, and the instruction's last cycle comes after them, the halt's length later. Start order throughout. */
    { static const struct { uint64_t at; uint32_t halt; } cases[] = { { 3, 120 }, { 10, 77 }, { 20, 120 } };
      printf("S34d HDMA inside an instruction on a chip board halts at its cycle\n");
      Cart *const saved_cart = g_test_snes.cart;
      g_test_snes.cart = &g_test_cart;
      g_test_cart_ptr = &g_test_cart;
      g_test_cart.logPublishes = true;
      g_test_cart.noteCpuCycle = note_cpu_cycle;
      g_test_track_log = true;
      for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
          memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
          g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; g_c.X = 1; cpu_mirrors_to_p(&g_c);
          static const uint8_t code[] = {0x9E,0x48,0x7F, 0xCA, 0x60};   /* STZ abs,X: cycles at +0 +8 +16 +24 +30, 8 clocks the last */
          load(0x8000, code, sizeof code);
          cpu_push_jsr_return_frame(&g_c);
          const uint64_t base = 1000;
          g_c.master_cycles = base;
          g_test_refresh_point = UINT64_MAX;
          g_test_cart.logCount = g_test_cart.logLastStart = g_test_cart.logEnd = g_test_cart.logAccessStart = 0;
          g_test_cart.logPred = false;
          g_sync_n = 0;
          g_hdma_probe_n = 1; g_hdma_probe_at[0] = base + cases[k].at; g_hdma_probe_halt = cases[k].halt;
          (void)interp_bridge_run(&g_c, 0x008000);
          const uint64_t h = g_hdma_probe_start[0];
          CHECK(g_hdma_probe_n == 0 && g_hdma_probe_ok[0], "request %llu: not placed", (unsigned long long)cases[k].at);
          CHECK(h > base + cases[k].at && h < base + 38, "request +%llu: halts at +%llu, inside the instruction (before +38)",
                (unsigned long long)cases[k].at, (unsigned long long)(h - base));
          bool halted = false, bus_after = false, ordered = true;
          uint64_t last = 0, last_bus = 0;
          for (unsigned i = 0; i < g_snap_n; i++) {
              if (g_snap[i].kind == SA1_CPU_CYCLE_HALT) continue;
              if (g_snap[i].start < last) ordered = false;
              last = g_snap[i].start;
              if (g_snap[i].kind == SA1_CPU_CYCLE_DMA && g_snap[i].start == h) halted = true;
              if (g_snap[i].kind == SA1_CPU_CYCLE_BUS && g_snap[i].start >= h + cases[k].halt) { bus_after = true; last_bus = g_snap[i].start; }
          }
          CHECK(halted, "request +%llu: the halt's entry is not at its start +%llu", (unsigned long long)cases[k].at, (unsigned long long)(h - base));
          CHECK(ordered, "request +%llu: the log is out of start order", (unsigned long long)cases[k].at);
          CHECK(bus_after && last_bus == base + 30 + cases[k].halt && g_snap_access == last_bus,
                "request +%llu: the last cycle is at +%llu (access time +%llu), exp +%llu", (unsigned long long)cases[k].at,
                (unsigned long long)(last_bus - base), (unsigned long long)(g_snap_access - base), (unsigned long long)(30 + cases[k].halt));
          g_hdma_probe_n = -1;
      }
      g_test_track_log = false;
      g_test_cart.noteCpuCycle = NULL;
      g_test_cart.logPublishes = false;
      g_test_snes.cart = saved_cart; }

    /* S34e: an HDMA request that falls inside a merged block (cpu_aot_blk_enter: three NOPs published whole, 42 clocks) on a board
     * whose chip syncs to an access's time halts at its own cycle, the next bus cycle after the request, as it does inside the same
     * instructions published one by one (S34d's rule): the halt's entry is at that cycle and the frontier and the access time end
     * where the clock puts them, the block's last cycle republished after the halt. The head (CPU_AOT_BLK_FITS) keeps a halt out
     * of a block it knows about; this is the log's rule for one that is nevertheless inside. */
    { static const struct { uint64_t at; uint32_t halt; uint64_t halt_at; } cases[] = {
        { 3, 120, 14 }, { 20, 120, 28 }, { 33, 77, 42 }, { 9, 77, 22 } };   /* NOP: fetch 8, internal 6: cycle ends at +8 +14 +22 +28 +36 +42; the request is seen by one cycle and the halt takes the bus at the end of the next */
      printf("S34e HDMA inside a merged block on a chip board halts at its cycle\n");
      Cart *const saved_cart = g_test_snes.cart;
      g_test_snes.cart = &g_test_cart;
      g_test_cart_ptr = &g_test_cart;
      g_test_cart.logPublishes = true;
      g_test_cart.noteCpuCycle = note_cpu_cycle;
      g_test_cart.noteCpuPattern = note_cpu_pattern;
      g_test_track_log = true;
      for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
          const uint64_t base = 1000;
          static const uint8_t code[] = {0xEA, 0xEA, 0xEA, 0x60};
          memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
          g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c);
          load(0x8000, code, sizeof code);
          cpu_push_jsr_return_frame(&g_c);
          (void)interp_bridge_run(&g_c, 0x008000);   /* installs the compiled-instruction hooks of this cart */
          memset(RAM, 0, MEMSZ); init_cpu(); load(0x8000, code, sizeof code);
          g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c); g_c.PB = 0;
          g_test_refresh_point = UINT64_MAX;
          g_test_cart.logCount = g_test_cart.logLastStart = g_test_cart.logEnd = g_test_cart.logAccessStart = 0;
          g_test_cart.logPred = false;
          g_sync_n = 0; g_snap_n = 0;
          g_c.master_cycles = base;
          g_hdma_probe_halt = cases[k].halt; g_hdma_probe_ok[0] = false;
          static const CpuAotBlkInsn in[3] = { {0x008000, 0xEA, 3, 1}, {0x008001, 0xEA, 3, 1}, {0x008002, 0xEA, 3, 1} };
          CHECK(cpu_aot_blk_enter(&g_c, in, 3), "request +%llu: the block was not published", (unsigned long long)cases[k].at);
          g_c.master_cycles = base + 42;
          g_hdma_probe_n = 1; g_hdma_probe_at[0] = base + cases[k].at;
          g_test_stall_at = g_c.master_cycles;
          cpu_aot_instruction_boundary(&g_c);
          g_test_stall_at = UINT64_MAX;
          const bool ok = g_hdma_probe_ok[0];
          const uint64_t h = g_hdma_probe_start[0];
          CHECK(ok && h == base + cases[k].halt_at, "request +%llu: placed %d at +%llu, exp +%llu", (unsigned long long)cases[k].at, ok,
                (unsigned long long)(h - base), (unsigned long long)cases[k].halt_at);
          bool halted = false, ordered = true; uint64_t last = 0;
          for (unsigned i = 0; i < g_snap_n; i++) {
              if (g_snap[i].kind == SA1_CPU_CYCLE_HALT) continue;
              if (g_snap[i].start < last) ordered = false;
              last = g_snap[i].start;
              if (g_snap[i].kind == SA1_CPU_CYCLE_DMA && g_snap[i].start == h) halted = true;
          }
          CHECK(halted && ordered, "request +%llu: the halt's entry at its cycle %d, log in start order %d", (unsigned long long)cases[k].at, halted, ordered);
          /* a halt inside the block moves its last cycle (republished after the halt); one at the block's end leaves it where it was */
          const uint64_t exp_access = base + 36 + (h < base + 42 ? cases[k].halt : 0);
          CHECK(g_snap_n && g_test_cart.logEnd == base + 42 + cases[k].halt && g_snap_access == exp_access,
                "request +%llu: frontier +%llu access +%llu, exp +%llu +%llu", (unsigned long long)cases[k].at,
                (unsigned long long)(g_test_cart.logEnd - base), (unsigned long long)(g_snap_access - base),
                (unsigned long long)(42 + cases[k].halt), (unsigned long long)(exp_access - base));
          g_hdma_probe_n = -1; g_hdma_probe_halt = 0;
      }
      g_test_track_log = false;
      g_test_cart.noteCpuCycle = NULL;
      g_test_cart.noteCpuPattern = NULL;
      g_test_cart.logPublishes = false;
      g_test_snes.cart = saved_cart; }

    /* S34f: halts and the APU flush no longer end a merged block on a board whose log can be cut (a chip board, a plain one): the block due
     * time (the head's CPU_AOT_BLK_FITS) carries the interrupt terms only; an HDMA point is its own value (beam due, for the head's
     * placement and its work-RAM test); a DRAM refresh inside the block is published in place, as the same instructions one by one publish it
     * (the 40-clock entry after the cycle the point falls in, the cycles after it 40 clocks later). A board with an SA-1 keeps all of them. */
    { typedef struct { uint64_t start; uint32_t length; int kind; } Ent;
      static const uint8_t code[] = {0xEA, 0xEA, 0xEA, 0x60};
      static const CpuAotBlkInsn in[3] = { {0x008000, 0xEA, 3, 1}, {0x008001, 0xEA, 3, 1}, {0x008002, 0xEA, 3, 1} };
      extern uint64_t interp_bridge_blk_due(const CpuState *), interp_bridge_blk_irq_due(const CpuState *), interp_bridge_blk_beam_due(const CpuState *);
      extern bool interp_bridge_hdma_touches_ram(void);
      printf("S34f halts and the APU flush do not end a merged block on a chip or plain board\n");
      Cart *const saved_cart = g_test_snes.cart;
      Dma *const saved_dma = g_test_snes.dma;
      const uint64_t base = 100000;
      g_test_snes.cart = &g_test_cart;
      g_test_cart_ptr = &g_test_cart;
      g_test_cart.logPublishes = true; g_test_cart.logLean = true;
      g_test_cart.noteCpuCycle = note_cpu_cycle;
      g_test_cart.noteCpuPattern = note_cpu_pattern;
      g_test_track_log = true;
      for (int refresh = 0; refresh < 2; refresh++) {   /* the point at +10 (in the second cycle) or none */
          Ent ref[32], got[32]; unsigned nref = 0, ngot = 0;
          for (int path = 0; path < 2; path++) {   /* 0: one by one (the interpreter's per-cycle path); 1: the block */
              memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
              g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c);
              load(0x8000, code, sizeof code);
              cpu_push_jsr_return_frame(&g_c);
              if (path == 1) { memset(RAM, 0, MEMSZ); init_cpu(); load(0x8000, code, sizeof code);
                  g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c); g_c.PB = 0; }
              g_test_cart.logCount = g_test_cart.logLastStart = g_test_cart.logEnd = g_test_cart.logAccessStart = 0;
              g_test_cart.logPred = false;
              g_sync_n = 0; g_c.master_cycles = base;
              g_test_refresh_point = refresh ? base + 10 : UINT64_MAX;
              g_test_point_charged = false;
              if (path == 0) (void)interp_bridge_run(&g_c, 0x008000);
              else {
                  (void)interp_bridge_run(&g_c, 0x008000);   /* (installs the hooks; the run above is discarded) */
                  memset(RAM, 0, MEMSZ); init_cpu(); load(0x8000, code, sizeof code);
                  g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c); g_c.PB = 0;
                  g_test_cart.logCount = g_test_cart.logLastStart = g_test_cart.logEnd = g_test_cart.logAccessStart = 0;
                  g_test_cart.logPred = false; g_sync_n = 0; g_c.master_cycles = base;
                  CHECK(cpu_aot_blk_enter(&g_c, in, 3), "refresh %d: the block with a refresh inside was not published", refresh);
                  g_c.master_cycles = base + 42;   /* the clock after the block; the boundary charges the refresh */
                  cpu_aot_instruction_boundary(&g_c);
              }
              Ent *o = path ? got : ref; unsigned *no = path ? &ngot : &nref;
              for (unsigned i = 0; i < g_sync_n && i < 64; i++)
                  if ((g_sync_log[i].kind == SA1_CPU_CYCLE_BUS || g_sync_log[i].kind == SA1_CPU_CYCLE_REFRESH) && g_sync_log[i].start < base + 42 + (refresh ? 40 : 0) && *no < 32)
                      o[(*no)++] = (Ent){g_sync_log[i].start, g_sync_log[i].length, g_sync_log[i].kind};
          }
          for (int w = 0; w < 2; w++) {   /* by start (the interpreter's anticipated fetches repeat a cycle), repeats dropped */
              Ent *o = w ? got : ref; unsigned *no = w ? &ngot : &nref;
              for (unsigned i = 1; i < *no; i++) for (unsigned j = i; j && o[j].start < o[j - 1].start; j--) { Ent t = o[j]; o[j] = o[j - 1]; o[j - 1] = t; }
              unsigned m = 0;
              for (unsigned i = 0; i < *no; i++) if (!m || o[i].start != o[m - 1].start || o[i].kind != o[m - 1].kind) o[m++] = o[i];
              *no = m;
          }
          CHECK(nref >= 6 && nref == ngot, "refresh %d: %u entries one by one, %u in the block", refresh, nref, ngot);
          for (unsigned i = 0; i < nref && i < ngot; i++)
              CHECK(ref[i].start == got[i].start && ref[i].length == got[i].length && ref[i].kind == got[i].kind,
                    "refresh %d: entry %u is %llu+%u kind %d, one by one %llu+%u kind %d", refresh, i, (unsigned long long)(got[i].start - base), got[i].length,
                    got[i].kind, (unsigned long long)(ref[i].start - base), ref[i].length, ref[i].kind);
          if (refresh) {
              bool seen = false;
              for (unsigned i = 0; i < ngot; i++) if (got[i].kind == SA1_CPU_CYCLE_REFRESH) seen = got[i].start == base + 14 && got[i].length == 40;
              CHECK(seen, "the refresh entry is not at +14 for 40 clocks");
              CHECK(got[ngot - 1].start == base + 36 + 40, "the last cycle is at +%llu, exp +76", (unsigned long long)(got[ngot - 1].start - base));
          }
      }
      g_test_refresh_point = UINT64_MAX;
      g_test_stall_at = UINT64_MAX; g_test_refresh_point = UINT64_MAX;
      g_test_point_charged = true;
      g_test_track_log = false;
      g_test_cart.noteCpuCycle = NULL; g_test_cart.noteCpuPattern = NULL;
      g_test_cart.logPublishes = false; g_test_cart.logLean = false;
      g_test_snes.cart = saved_cart; }

    /* S33: a line's HDMA inside a compiled (region-paced) instruction takes
     * the bus where it would inside the same instruction interpreted. The
     * fake body does what generated code does: cpu_aot_insn_begin, the
     * instruction's work (here: the registers it leaves, S1/m1/x1/e1) and
     * clocks, then the next instruction's boundary, whose beam walk asks for
     * the placement. Each instruction is run both ways for every request
     * clock across it; the compiled run charges the clocks the interpreted
     * run reached its first sync with (with a refresh stall). A charge that
     * does not match the instruction's cycles is not placed. */
    { static const struct {
          const char *what; uint32_t pc; uint8_t memsel, e, m, x;
          uint16_t X, Y, D, S; uint8_t z; uint8_t code[8]; int len;
          uint32_t data_at; uint8_t data[3]; int dlen;
          uint16_t S1; uint8_t e1, m1, x1;  /* what the instruction leaves */
      } progs[] = {
        { "STZ abs,X", 0x008000, 0, 0, 1, 1, 1, 0, 0, 0x01FD, 0, {0x9E,0x48,0x7F, 0xCA, 0x60}, 5, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "LDA (dp),Y crossing", 0x008000, 0, 0, 1, 1, 0, 1, 0, 0x01FD, 0, {0xB1,0x10, 0xEA, 0x60}, 4, 0x10, {0xFF,0x80}, 2, 0x01FD, 0, 1, 1 },
        { "LDA dp, D low byte set", 0x008000, 0, 0, 0, 1, 0, 0, 0x0001, 0x01FD, 0, {0xA5,0x12, 0x60}, 3, 0, {0}, 0, 0x01FD, 0, 0, 1 },
        { "PHA 16-bit", 0x008000, 0, 0, 0, 1, 0, 0, 0, 0x01FD, 0, {0x48, 0x68, 0x60}, 3, 0, {0}, 0, 0x01FB, 0, 0, 1 },
        { "REP #$30", 0x008000, 0, 0, 1, 1, 0, 0, 0, 0x01FD, 0, {0xC2,0x30, 0xE2,0x30, 0x60}, 5, 0, {0}, 0, 0x01FD, 0, 0, 0 },
        { "SEP #$30", 0x008000, 0, 0, 0, 0, 0, 0, 0, 0x01FD, 0, {0xE2,0x30, 0x60}, 3, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "BNE taken", 0x008000, 0, 0, 1, 1, 0, 0, 0, 0x01FD, 0, {0xD0,0x01, 0xEA, 0x60}, 4, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "JSR abs", 0x008000, 0, 0, 1, 1, 0, 0, 0, 0x01FD, 0, {0x20,0x04,0x80, 0x60, 0x60}, 5, 0, {0}, 0, 0x01FB, 0, 1, 1 },
        { "RTS", 0x008000, 0, 0, 1, 1, 0, 0, 0, 0x01FB, 0, {0x60, 0xEA, 0x60}, 3, 0x01FC, {0x00,0x80}, 2, 0x01FD, 0, 1, 1 },
        { "PLP to 8-bit", 0x008000, 0, 0, 0, 0, 0, 0, 0, 0x01FC, 0, {0x28, 0xEA, 0x60}, 3, 0x01FD, {0x30}, 1, 0x01FD, 0, 1, 1 },
        { "XCE to native", 0x008000, 0, 1, 1, 1, 0, 0, 0, 0x01FD, 0, {0xFB, 0x60}, 2, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "LDA abs,X fast ROM", 0x808000, 1, 0, 1, 0, 0x00FF, 0, 0, 0x01FD, 0, {0xBD,0x01,0x80, 0x60}, 4, 0, {0}, 0, 0x01FD, 0, 1, 0 },
        { "INC dp emulation", 0x008000, 0, 1, 1, 1, 0, 0, 0, 0x01FD, 0, {0xE6,0x20, 0x60}, 3, 0, {0}, 0, 0x01FD, 1, 1, 1 },
        { "PHA emulation, page wrap", 0x008000, 0, 1, 1, 1, 0, 0, 0, 0x0100, 0, {0x48, 0x60}, 2, 0, {0}, 0, 0x01FF, 1, 1, 1 },
        /* a long,X store into each class of bank (the access speed differs: Game Pak RAM $70-$7D, $40-$6F, WRAM, FastROM $C0+) */
        { "STA long,X to $70", 0x03B8AB, 0, 0, 1, 1, 6, 0, 0, 0x01FD, 0, {0x9F,0x2C,0x1A,0x70, 0xE8, 0x60}, 6, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "STA long,X to $40", 0x008000, 0, 0, 1, 1, 6, 0, 0, 0x01FD, 0, {0x9F,0x2C,0x1A,0x40, 0xE8, 0x60}, 6, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "STA long,X to $7E", 0x008000, 0, 0, 1, 1, 6, 0, 0, 0x01FD, 0, {0x9F,0x2C,0x1A,0x7E, 0xE8, 0x60}, 6, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "STA long,X to $C0 slow", 0x808000, 0, 0, 1, 1, 6, 0, 0, 0x01FD, 0, {0x9F,0x2C,0x1A,0xC0, 0xE8, 0x60}, 6, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "STA long,X to $C0 fast", 0x808000, 1, 0, 1, 1, 6, 0, 0, 0x01FD, 0, {0x9F,0x2C,0x1A,0xC0, 0xE8, 0x60}, 6, 0, {0}, 0, 0x01FD, 0, 1, 1 },
        { "STA long,X 16-bit to $71", 0x03B8AB, 0, 0, 0, 1, 6, 0, 0, 0x01FD, 0, {0x9F,0x2C,0x1A,0x71, 0xE8, 0x60}, 6, 0, {0}, 0, 0x01FD, 0, 0, 1 },
      };
      static const uint64_t refresh_at[] = {UINT64_MAX, 10};
      printf("S33 HDMA edge inside a compiled instruction agrees with the interpreter\n");
      uint8_t *const saved_ram = g_test_snes.ram;
      g_test_snes.ram = RAM;  /* the bridge peeks pointers in low WRAM */
      /* Pass 1 runs the same programs on a Super FX board, where cart_getRomPtr (as in the product) knows no ROM
       * pointer, so the bridge finds an instruction's bytes through its own mapping of the cart's ROM image. */
      static uint8_t sfx_rom[0x400000];
      const Cart saved_cart_s33 = g_test_cart;
      for (unsigned pass = 0; pass < 2; pass++)
      for (unsigned p = 0; p < sizeof progs / sizeof *progs; p++)
      for (unsigned r = 0; r < 2; r++) {
          unsigned compared = 0, placed = 0, mismatched = 0;
          if (pass) {
              g_test_cart.type = CART_SUPERFX; g_test_cart.rom = sfx_rom; g_test_cart.romSize = sizeof sfx_rom;
          } else g_test_cart = saved_cart_s33;
          for (uint64_t at = 1; at < 80; at++) {
              const uint64_t base = 1000;
              bool ok[2]; uint64_t start[2]; uint32_t cc[2]; uint64_t end = 0;
              for (int compiled = 0; compiled < 2; compiled++) {
                  memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
                  g_c.emulation = progs[p].e; g_c.m_flag = progs[p].m; g_c.x_flag = progs[p].x;
                  g_c.X = progs[p].X; g_c.Y = progs[p].Y; g_c.D = progs[p].D;
                  g_c._flag_Z = progs[p].z; cpu_mirrors_to_p(&g_c);
                  g_memsel = progs[p].memsel;
                  load(progs[p].pc, progs[p].code, progs[p].len);
                  if (pass) {   /* the same bytes where the Super FX map puts them: LoROM below $40, linear above */
                      const uint8_t b = (progs[p].pc >> 16) & 0x7f;
                      const uint32_t off = b < 0x40 ? ((uint32_t)b << 15) | (progs[p].pc & 0x7fff)
                                                    : ((uint32_t)(b - 0x40) << 16) | (progs[p].pc & 0xffff);
                      memset(sfx_rom, 0, sizeof sfx_rom);
                      memcpy(sfx_rom + off, progs[p].code, progs[p].len);
                  }
                  if (progs[p].dlen) load(progs[p].data_at, progs[p].data, progs[p].dlen);
                  cpu_push_jsr_return_frame(&g_c);
                  g_c.S = progs[p].S;
                  g_c.master_cycles = base;
                  g_test_refresh_point = refresh_at[r] == UINT64_MAX ? UINT64_MAX : base + refresh_at[r];
                  g_hdma_probe_n = 1; g_hdma_probe_at[0] = base + at;
                  g_hdma_probe_ok[0] = false; g_hdma_probe_start[0] = 0; g_hdma_probe_cc[0] = 0;
                  if (!compiled) {
                      (void)interp_bridge_run(&g_c, progs[p].pc);
                      end = g_hdma_probe_clock;
                  } else {
                      g_c.PB = (uint8)(progs[p].pc >> 16);
                      cpu_aot_insn_begin(&g_c, progs[p].pc & 0xFFFF);
                      g_c.S = progs[p].S1; g_c.emulation = progs[p].e1;
                      g_c.m_flag = progs[p].m1; g_c.x_flag = progs[p].x1; cpu_mirrors_to_p(&g_c);
                      g_c.master_cycles = end;           /* the instruction's charge */
                      g_test_stall_at = end;             /* the boundary walks the beam */
                      cpu_aot_instruction_boundary(&g_c);
                      g_test_stall_at = UINT64_MAX;
                  }
                  g_test_refresh_point = UINT64_MAX;
                  ok[compiled] = g_hdma_probe_n == 0 && g_hdma_probe_ok[0];
                  start[compiled] = g_hdma_probe_start[0]; cc[compiled] = g_hdma_probe_cc[0];
              }
              compared++;
              if (ok[0]) placed++;
              if (ok[0] != ok[1] || (ok[0] && (start[0] != start[1] || cc[0] != cc[1]))) {
                  if (!mismatched++)
                      CHECK(0, "%s (refresh %s) request +%llu: interpreted ok=%d +%llu/%u, compiled ok=%d +%llu/%u",
                            progs[p].what, r ? "+10" : "none", (unsigned long long)at,
                            ok[0], (unsigned long long)(start[0] - base), cc[0],
                            ok[1], (unsigned long long)(start[1] - base), cc[1]);
              }
          }
          CHECK(!mismatched && placed > 2, "%s (%s, refresh %s): %u/%u requests placed alike, %u placed",
                progs[p].what, pass ? "Super FX board" : "plain board", r ? "+10" : "none",
                compared - mismatched, compared, placed);
      }
      g_test_cart = saved_cart_s33;
      /* A compiled charge the instruction's cycles do not account for (here
       * two clocks more than STZ abs,X's 38) keeps the fixed charge. */
      { memset(RAM, 0, MEMSZ); init_cpu();
        g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; g_c.X = 1; cpu_mirrors_to_p(&g_c);
        static const uint8_t code[] = {0x9E,0x48,0x7F, 0xCA, 0x60};
        load(0x8000, code, sizeof code);
        g_c.master_cycles = 1000;
        cpu_aot_insn_begin(&g_c, 0x8000);
        g_c.master_cycles = 1000 + 40;
        g_hdma_probe_n = 1; g_hdma_probe_at[0] = 1000 + 26; g_hdma_probe_ok[0] = true;
        g_test_stall_at = g_c.master_cycles;
        cpu_aot_instruction_boundary(&g_c);
        g_test_stall_at = UINT64_MAX;
        CHECK(g_hdma_probe_n == 0 && !g_hdma_probe_ok[0], "mismatched charge: ok=%d exp 0", g_hdma_probe_ok[0]);
        /* The same charge as the cycles: placed (seen at the index cycle). */
        g_c.master_cycles = 1000;
        cpu_aot_insn_begin(&g_c, 0x8000);
        g_c.master_cycles = 1000 + 38;
        g_hdma_probe_n = 1; g_hdma_probe_ok[0] = false;
        g_test_stall_at = g_c.master_cycles;
        cpu_aot_instruction_boundary(&g_c);
        g_test_stall_at = UINT64_MAX;
        CHECK(g_hdma_probe_ok[0] && g_hdma_probe_start[0] == 1000 + 38 && g_hdma_probe_cc[0] == 8,
              "matching charge: ok=%d start=+%llu cc=%u exp 1 +38 8", g_hdma_probe_ok[0],
              (unsigned long long)(g_hdma_probe_start[0] - 1000), g_hdma_probe_cc[0]); }
      g_test_snes.ram = saved_ram;
      g_memsel = 0;
      g_hdma_probe_n = -1; }

    /* S34b: where the last bus cycle of a compiled instruction starts, for the IRQ decision
     * (interp_bridge_last_cycle_start), when an HDMA or a DRAM refresh comes after that cycle starts and
     * the CPU clock carries it: the same start the interpreted instruction has (STZ abs,X: 38 clocks, its
     * last cycle 8 long starts at +30), not the end less the cycle. A refresh before the last cycle moves
     * it 40 later. Outside the window (the line seen before the instruction began, or after its end) the
     * accessor leaves the decision to the caller's rule. */
    { extern bool interp_bridge_last_cycle_start(uint64_t *start);
      extern void interp_bridge_note_halt(uint64_t start, uint64_t length);
      static const struct { const char *what; uint64_t refresh; uint64_t halt_at, halt_len; uint64_t charge; uint64_t exp; } cases[] = {
        /* what                 refresh      halt_at halt_len charge exp */
        { "no halt",            UINT64_MAX,  0,      0,       38,    30 },
        { "HDMA after last",    UINT64_MAX,  38,     120,     158,   30 },
        { "HDMA at last start", UINT64_MAX,  30,     120,     158,   150 },
        { "refresh after last start", 36,    0,      0,       78,    30 },
        { "refresh before last",      10,    0,      0,       78,    70 },
        { "refresh after, then HDMA", 36,    78,     120,     198,   30 },
      };
      printf("S34b compiled instruction's last cycle start for the IRQ decision\n");
      uint8_t *const saved_ram = g_test_snes.ram;
      g_test_snes.ram = RAM;
      for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
          const uint64_t base = 1000;
          memset(RAM, 0, MEMSZ); init_cpu();
          g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; g_c.X = 1; cpu_mirrors_to_p(&g_c);
          static const uint8_t code[] = {0x9E,0x48,0x7F, 0xCA, 0x60};
          load(0x8000, code, sizeof code);
          g_test_refresh_point = cases[k].refresh == UINT64_MAX ? UINT64_MAX : base + cases[k].refresh;
          g_c.master_cycles = base;
          cpu_aot_insn_begin(&g_c, 0x8000);
          if (cases[k].halt_len) interp_bridge_note_halt(base + cases[k].halt_at, cases[k].halt_len);
          g_c.master_cycles = base + cases[k].charge;
          /* the line seen in the instruction: at its start + 1 */
          g_test_snes.irqMatchMaster = base + 1 - SNES_IRQ_SEEN_DELAY;
          uint64_t got = 0;
          bool ok = interp_bridge_last_cycle_start(&got);
          CHECK(ok && got == base + cases[k].exp, "%s: ok=%d start +%llu exp +%llu", cases[k].what, ok,
                (unsigned long long)(got - base), (unsigned long long)cases[k].exp);
          /* seen at or before the instruction's start, and after its end: not the replay's to answer */
          g_test_snes.irqMatchMaster = base - SNES_IRQ_SEEN_DELAY;
          CHECK(!interp_bridge_last_cycle_start(&got), "%s: line seen at the start is the caller's", cases[k].what);
          g_test_snes.irqMatchMaster = base + cases[k].charge + 1;
          CHECK(!interp_bridge_last_cycle_start(&got), "%s: line seen after the end is the caller's", cases[k].what);
          /* a charge the cycles do not account for: not answered */
          g_test_snes.irqMatchMaster = base + 1 - SNES_IRQ_SEEN_DELAY;
          g_c.master_cycles += 2;
          CHECK(!interp_bridge_last_cycle_start(&got), "%s: unaccounted charge is the caller's", cases[k].what);
      }
      g_test_refresh_point = UINT64_MAX;
      g_test_snes.irqMatchMaster = 0;
      cpu_aot_insn_begin(&g_c, 0x8000);   /* leave no halts for later cases */
      g_test_snes.ram = saved_ram; }


    /* S35: a compiled instruction's access record, captured as the paced helpers report it (g_cpu_aot_note_hook:
     * the emitted code's charge calls, each paced access in program order), is expanded at the next boundary into
     * the cycles interp816 replays for it (SNESRECOMP_AOT_LOG_CHECK, interp_bridge_aot_check_stats). The fake body
     * does what generated code does: cpu_aot_insn_begin, the charges and accesses, the registers the instruction
     * leaves, then the boundary of the instruction that follows. */
    { enum { CH = 0, R8, R16, W8, W16 };
      typedef struct { uint8_t kind; uint32_t adr; } Note;
      static const struct {
          const char *what; uint8_t e, m, x; uint16_t X, Y, D, S, S1; uint8_t db;
          uint8_t code[4]; int len; uint32_t ptr_at; uint8_t ptr[3]; int plen;
          uint16_t next; Note notes[6]; int nnotes;
      } cases[] = {
        { "LDA dp", 0, 1, 1, 0, 0, 0x0000, 0x01FD, 0x01FD, 0, {0xA5,0x12}, 2, 0, {0}, 0, 0x8002,
          {{CH,0}, {R8,0x000012}}, 2 },
        { "LDA dp, D.l != 0", 0, 1, 1, 0, 0, 0x0001, 0x01FD, 0x01FD, 0, {0xA5,0x12}, 2, 0, {0}, 0, 0x8002,
          {{CH,0}, {CH,0}, {R8,0x000013}}, 3 },
        { "LDA dp, x16, 16-bit A", 0, 0, 0, 0, 0, 0x0100, 0x01FD, 0x01FD, 0, {0xA5,0x20}, 2, 0, {0}, 0, 0x8002,
          {{CH,0}, {R16,0x000120}}, 2 },
        { "LDA abs,X page cross", 0, 1, 1, 0x20, 0, 0, 0x01FD, 0x01FD, 0, {0xBD,0xF0,0x80}, 3, 0, {0}, 0, 0x8003,
          {{CH,0}, {CH,0}, {R8,0x008110}}, 3 },
        { "LDA abs,X, no cross", 0, 1, 1, 0x05, 0, 0, 0x01FD, 0x01FD, 0, {0xBD,0xF0,0x80}, 3, 0, {0}, 0, 0x8003,
          {{CH,0}, {R8,0x0080F5}}, 2 },
        { "STA abs,X", 0, 1, 1, 0x20, 0, 0, 0x01FD, 0x01FD, 0, {0x9D,0xF0,0x80}, 3, 0, {0}, 0, 0x8003,
          {{CH,0}, {W8,0x008110}}, 2 },
        { "LDA (dp),Y page cross", 0, 1, 1, 0, 0x20, 0, 0x01FD, 0x01FD, 0, {0xB1,0x10}, 2, 0x10, {0xF0,0x80}, 2, 0x8002,
          {{CH,0}, {CH,0}, {R16,0x000010}, {R8,0x008110}}, 4 },
        { "LDA (dp),Y, D.l != 0 and a cross", 0, 1, 1, 0, 0x20, 0x0001, 0x01FD, 0x01FD, 0, {0xB1,0x10}, 2, 0x11, {0xF0,0x80}, 2, 0x8002,
          {{CH,0}, {CH,0}, {CH,0}, {R16,0x000011}, {R8,0x008110}}, 5 },
        { "STA (dp),Y", 0, 1, 1, 0, 0x20, 0, 0x01FD, 0x01FD, 0, {0x91,0x10}, 2, 0x10, {0xF0,0x80}, 2, 0x8002,
          {{CH,0}, {R16,0x000010}, {W8,0x008110}}, 3 },
        { "LDA long", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 0, {0xAF,0x34,0x12,0x7E}, 4, 0, {0}, 0, 0x8004,
          {{CH,0}, {R8,0x7E1234}}, 2 },
        { "LDA long,X 16-bit", 0, 0, 1, 0x0002, 0, 0, 0x01FD, 0x01FD, 0, {0xBF,0x34,0x12,0x7E}, 4, 0, {0}, 0, 0x8004,
          {{CH,0}, {R16,0x7E1236}}, 2 },
        { "PHA 16-bit", 0, 0, 1, 0, 0, 0, 0x01FD, 0x01FB, 0, {0x48}, 1, 0, {0}, 0, 0x8001,
          {{CH,0}, {W16,0x0001FC}}, 2 },
        { "PHA 8-bit", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FC, 0, {0x48}, 1, 0, {0}, 0, 0x8001,
          {{CH,0}, {W8,0x0001FD}}, 2 },
        { "PLA 16-bit", 0, 0, 1, 0, 0, 0, 0x01FB, 0x01FD, 0, {0x68}, 1, 0, {0}, 0, 0x8001,
          {{CH,0}, {R16,0x0001FC}}, 2 },
        { "PLX 16-bit", 0, 1, 0, 0, 0, 0, 0x01FB, 0x01FD, 0, {0xFA}, 1, 0, {0}, 0, 0x8001,
          {{CH,0}, {R16,0x0001FC}}, 2 },
        { "PEA", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FB, 0, {0xF4,0x34,0x12}, 3, 0, {0}, 0, 0x8003,
          {{CH,0}, {W16,0x0001FC}}, 2 },
        { "JSR abs", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FB, 0, {0x20,0x00,0x90}, 3, 0, {0}, 0, 0x9000,
          {{CH,0}, {W16,0x0001FC}}, 2 },
        { "JSL", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FA, 0, {0x22,0x00,0x90,0x01}, 4, 0, {0}, 0, 0x9000,
          {{CH,0}, {W8,0x0001FD}, {W16,0x0001FB}}, 3 },
        { "RTS", 0, 1, 1, 0, 0, 0, 0x01FB, 0x01FD, 0, {0x60}, 1, 0x01FC, {0x00,0x90}, 2, 0x9001,
          {{CH,0}, {R16,0x0001FC}}, 2 },
        { "RTL", 0, 1, 1, 0, 0, 0, 0x01FA, 0x01FD, 0, {0x6B}, 1, 0x01FB, {0x00,0x90,0x01}, 3, 0x9001,
          {{CH,0}, {R16,0x0001FB}, {R8,0x0001FD}}, 3 },
        { "INC abs 16-bit (RMW)", 0, 0, 1, 0, 0, 0, 0x01FD, 0x01FD, 0, {0xEE,0x34,0x12}, 3, 0, {0}, 0, 0x8003,
          {{CH,0}, {R16,0x001234}, {W16,0x001234}}, 3 },
        { "ASL abs,X 8-bit (RMW)", 0, 1, 1, 0x20, 0, 0, 0x01FD, 0x01FD, 0, {0x1E,0xF0,0x12}, 3, 0, {0}, 0, 0x8003,
          {{CH,0}, {R8,0x001310}, {W8,0x001310}}, 3 },
        { "INC dp, emulation", 1, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 0, {0xE6,0x20}, 2, 0, {0}, 0, 0x8002,
          {{CH,0}, {R8,0x000020}, {W8,0x000020}}, 3 },
        { "BEQ taken", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 0, {0xF0,0x01}, 2, 0, {0}, 0, 0x8003,
          {{CH,0}, {CH,0}}, 2 },
        { "BEQ taken, resolved statically (cycle in the precharge)", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 0, {0xF0,0x01}, 2, 0, {0}, 0, 0x8003,
          {{CH,0}}, 1 },
        { "BNE not taken", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 0, {0xD0,0x01}, 2, 0, {0}, 0, 0x8002,
          {{CH,0}}, 1 },
        { "NOP", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 0, {0xEA}, 1, 0, {0}, 0, 0x8001,
          {{CH,0}}, 1 },
      };
      extern void interp_bridge_aot_check_stats(unsigned long long *, unsigned long long *);
      printf("S35 compiled instruction's access record expands to the replay's cycles\n");
      uint8_t *const saved_ram = g_test_snes.ram;
      g_test_snes.ram = RAM;
      /* Install the capture hooks (they are set when the bridge starts a run). */
      memset(RAM, 0, MEMSZ); init_cpu();
      { static const uint8_t code[] = {0xEA, 0x60};
        load(0x8000, code, sizeof code); g_c.PB = 0; (void)interp_bridge_run(&g_c, 0x008000); }
      CHECK(g_cpu_aot_note_hook && g_cpu_aot_instruction_pc_hook, "capture hooks installed under SNESRECOMP_AOT_LOG_CHECK");
      for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++) {
          unsigned long long c0, m0, c1, m1;
          memset(RAM, 0, MEMSZ); init_cpu();
          g_c.emulation = cases[k].e; g_c.m_flag = cases[k].m; g_c.x_flag = cases[k].x;
          g_c.X = cases[k].X; g_c.Y = cases[k].Y; g_c.D = cases[k].D; g_c.DB = cases[k].db; g_c.PB = 0;
          g_c._flag_Z = 1; cpu_mirrors_to_p(&g_c);
          load(0x8000, cases[k].code, cases[k].len);
          if (cases[k].plen) load(cases[k].ptr_at, cases[k].ptr, cases[k].plen);
          g_c.S = cases[k].S; g_c.master_cycles = 1000;
          interp_bridge_aot_check_stats(&c0, &m0);
          cpu_aot_insn_begin(&g_c, 0x8000);
          g_c.S = cases[k].S1;       /* what the instruction leaves (the replay starts from it) */
          for (int i = 0; i < cases[k].nnotes; i++) {
              const Note *n = &cases[k].notes[i];
              g_cpu_aot_note_hook(&g_c, n->kind, (uint8_t)(n->adr >> 16), (uint16_t)n->adr);
          }
          cpu_aot_instruction_boundary_at(&g_c, cases[k].next);
          interp_bridge_aot_check_stats(&c1, &m1);
          CHECK(c1 == c0 + 1 && m1 == m0, "%s: checked %llu, mismatched %llu (exp 1, 0)", cases[k].what, c1 - c0, m1 - m0);
      }
      /* A record that disagrees with the instruction is counted: a wrong address, a missing access, an extra charge. */
      { static const struct { const char *what; Note notes[4]; int n; } bad[] = {
          { "wrong address", {{CH,0}, {R8,0x000013}}, 2 },
          { "missing access", {{CH,0}}, 1 },
          { "extra access", {{CH,0}, {R8,0x000012}, {R8,0x000012}}, 3 },
          { "wrong width", {{CH,0}, {R16,0x000012}}, 2 },
          { "extra charge", {{CH,0}, {CH,0}, {CH,0}, {R8,0x000012}}, 4 },
          { "write for a read", {{CH,0}, {W8,0x000012}}, 2 },
        };
        for (unsigned k = 0; k < sizeof bad / sizeof *bad; k++) {
            unsigned long long c0, m0, c1, m1;
            memset(RAM, 0, MEMSZ); init_cpu(); g_c.emulation = 0; cpu_mirrors_to_p(&g_c); g_c.PB = 0;
            static const uint8_t code[] = {0xA5, 0x12};
            load(0x8000, code, sizeof code);
            interp_bridge_aot_check_stats(&c0, &m0);
            fflush(stderr);
            cpu_aot_insn_begin(&g_c, 0x8000);
            for (int i = 0; i < bad[k].n; i++)
                g_cpu_aot_note_hook(&g_c, bad[k].notes[i].kind, (uint8_t)(bad[k].notes[i].adr >> 16), (uint16_t)bad[k].notes[i].adr);
            cpu_aot_instruction_boundary_at(&g_c, 0x8002);
            interp_bridge_aot_check_stats(&c1, &m1);
            CHECK(c1 == c0 + 1 && m1 == m0 + 1, "bad record (%s) counted: checked %llu, mismatched %llu (exp 1, 1)",
                  bad[k].what, c1 - c0, m1 - m0);
        } }
      /* MVN moves one byte per execution and leaves X, Y and A moved, so its replay (which starts from the registers
       * the instruction left) reads other addresses: the record is expanded alone and checked against the bus order
       * of one MVN iteration (opcode, two operands, source read, destination write, two internal cycles). */
      {         AotRecord rec; memset(&rec, 0, sizeof rec);
        rec.pc24 = 0x008000; rec.start = 1000; rec.charges = 1; rec.n = 2;
        rec.acc[0] = (AotRecAccess){0x7E1000, 1, 0};   /* read the source byte */
        rec.acc[1] = (AotRecAccess){0x7F2000, 1, 1};   /* write the destination byte */
        AotBusCycle ex[AOT_SHAPE_MAX_CYCLES]; int why = -1;
        unsigned n = aot_record_expand(&rec, 0x54, ex, &why);
        /* MVN: opcode, two operand fetches, the source read, the destination write, two internal cycles. */
        CHECK(n == 7 && why == AOT_REC_OK && ex[0].addr == 0x008000 && ex[1].addr == 0x008001 && ex[2].addr == 0x008002 &&
              ex[3].read && ex[3].addr == 0x7E1000 && !ex[4].read && ex[4].addr == 0x7F2000 &&
              ex[5].kind == AOT_CY_INTERNAL && ex[5].addr == 0x7F2000 && ex[6].kind == AOT_CY_INTERNAL,
              "MVN one byte: %u cycles (why %d), src %06X dst %06X", n, why, (unsigned)ex[3].addr, (unsigned)ex[4].addr);
      }
      g_test_snes.ram = saved_ram;
      g_memsel = 0; }


    /* S36: compiled instructions in the SA-1's S-CPU cycle log (compiled-bus-log J6). A compiled instruction (the fake body
     * does what generated code does: cpu_aot_insn_begin, the charges and paced accesses, the registers it leaves, then the next
     * boundary) logs the entries the interpreter logs for the same instruction: with no refresh, a refresh point in the
     * first, a middle or the last cycle, and a halt (a DMA/HDMA stall noted by the beam walk at the boundary) starting
     * inside it; with the cycles logged at the boundary or partly before it (the cart sync of a data access flushes the
     * cycles up to that access); a branch to the next instruction (offset 0) taken and not taken; and a state load
     * dropping a pending instruction. */
    { enum { CH = 0, R8, R16, W8, W16 };
      typedef struct { uint8_t kind; uint32_t adr; } Note;
      static const struct {
          const char *what; uint8_t e, m, x; uint16_t X, Y, D, S, S1; uint8_t z;
          uint8_t code[4]; int len; uint32_t ptr_at; uint8_t ptr[3]; int plen;
          uint16_t next; Note notes[6]; int nnotes;
      } cases[] = {
        { "NOP", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 1, {0xEA,0x60}, 2, 0, {0}, 0, 0x8001, {{CH,6+8}}, 1 },
        { "LDA abs ROM", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 1, {0xAD,0x00,0x90,0x60}, 4, 0, {0}, 0, 0x8003, {{CH,24}, {R8,0x009000}}, 2 },
        { "STA abs,X", 0, 1, 1, 0x20, 0, 0, 0x01FD, 0x01FD, 1, {0x9D,0xF0,0x7F,0x60}, 4, 0, {0}, 0, 0x8003, {{CH,30}, {W8,0x008010}}, 2 },
        { "LDA (dp),Y page cross", 0, 1, 1, 0, 0x20, 0, 0x01FD, 0x01FD, 1, {0xB1,0x10,0x60}, 3, 0x10, {0xF0,0x80}, 2, 0x8002,
          {{CH,16}, {CH,6}, {R16,0x000010}, {R8,0x008110}}, 4 },
        { "INC abs 16-bit (RMW)", 0, 0, 1, 0, 0, 0, 0x01FD, 0x01FD, 1, {0xEE,0x34,0x12,0x60}, 4, 0, {0}, 0, 0x8003, {{CH,30}, {R16,0x001234}, {W16,0x001234}}, 3 },
        { "JSR abs", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FB, 1, {0x20,0x03,0x80,0x60}, 4, 0, {0}, 0, 0x8003, {{CH,30}, {W16,0x0001FC}}, 2 },
        { "RTS", 0, 1, 1, 0, 0, 0, 0x01FB, 0x01FD, 1, {0x60,0xEA,0x60}, 3, 0x01FC, {0x00,0x80}, 2, 0x8001, {{CH,26}, {R16,0x0001FC}}, 2 },
        { "PHA 16-bit", 0, 0, 1, 0, 0, 0, 0x01FD, 0x01FB, 1, {0x48,0x60}, 2, 0, {0}, 0, 0x8001, {{CH,14}, {W16,0x0001FC}}, 2 },
        { "BEQ taken (dynamic charge)", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 1, {0xF0,0x01}, 2, 0, {0}, 0, 0x8003, {{CH,16}, {CH,6}}, 2 },
        { "BNE offset 0, not taken", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 1, {0xD0,0x00,0x60}, 3, 0, {0}, 0, 0x8002, {{CH,16}}, 1 },
        { "BEQ offset 0, taken (dynamic)", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 1, {0xF0,0x00,0x60}, 3, 0, {0}, 0, 0x8002, {{CH,16}, {CH,6}}, 2 },
        { "BEQ offset 0, taken (cycle in the precharge)", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 1, {0xF0,0x00,0x60}, 3, 0, {0}, 0, 0x8002, {{CH,22}}, 1 },
        { "BEQ offset 0, not taken (Z clear)", 0, 1, 1, 0, 0, 0, 0x01FD, 0x01FD, 0, {0xF0,0x00,0x60}, 3, 0, {0}, 0, 0x8002, {{CH,16}}, 1 },
      };
      static const struct { const char *what; uint64_t refresh; uint64_t halt_at; } env[] = {
        { "plain", UINT64_MAX, UINT64_MAX }, { "refresh in cycle 2", 10, UINT64_MAX }, { "refresh late", 30, UINT64_MAX },
        { "refresh at the end", 20, UINT64_MAX }, { "halt inside", UINT64_MAX, 12 }, { "halt late", UINT64_MAX, 26 },
        { "refresh and halt", 10, 30 },
      };
      printf("S36 compiled instructions log what the interpreter logs\n");
      uint8_t *const saved_ram = g_test_snes.ram;
      g_test_snes.ram = RAM;
      Cart *const saved_cart = g_test_snes.cart;
      g_test_snes.cart = &g_test_cart;
      g_test_cart_ptr = &g_test_cart;
      g_test_cart.sa1 = (Sa1 *)(void *)&g_test_cart_sa1_placeholder;
      g_test_cart.logPublishes = true;
      g_test_cart.noteCpuCycle = note_cpu_cycle;
      g_test_cart.noteCpuPattern = getenv("BRIDGE_TEST_NO_PATTERN") ? NULL : note_cpu_pattern;
      g_snes_hdma_edge_hook = NULL;
      g_test_halt_note = true;
      /* Install the hooks for an SA-1 board (the bridge does at the start of a run). */
      memset(RAM, 0, MEMSZ); init_cpu();
      { static const uint8_t code[] = {0xEA, 0x60};
        load(0x8000, code, sizeof code); g_c.PB = 0; (void)interp_bridge_run(&g_c, 0x008000); }
      CHECK(g_test_cart.sa1PresyncHook && g_test_cart.cycleLogHook, "SA-1 log hooks installed for an SA-1 board");
      for (unsigned k = 0; k < sizeof cases / sizeof *cases; k++)
      for (unsigned v = 0; v < sizeof env / sizeof *env; v++)
      for (int mode = 0; mode < 2; mode++) {   /* 0: all cycles at the boundary; 1: the cart sync of each access flushes first */
          struct { uint64_t start; uint32_t length, address; int kind; } ref[64];
          unsigned nref = 0;
          uint64_t end = 0;
          const uint64_t base = 1000;
          for (int compiled = 0; compiled < 2; compiled++) {
              memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
              g_c.emulation = cases[k].e; g_c.m_flag = cases[k].m; g_c.x_flag = cases[k].x;
              g_c.X = cases[k].X; g_c.Y = cases[k].Y; g_c.D = cases[k].D; g_c.DB = 0; g_c.PB = 0;
              g_c._flag_Z = cases[k].z; cpu_mirrors_to_p(&g_c);
              load(0x8000, cases[k].code, cases[k].len);
              if (cases[k].plen) load(cases[k].ptr_at, cases[k].ptr, cases[k].plen);
              cpu_push_jsr_return_frame(&g_c);
              g_c.S = cases[k].S;
              g_c.master_cycles = base;
              g_test_refresh_point = env[v].refresh == UINT64_MAX ? UINT64_MAX : base + env[v].refresh;
              g_test_stall_at = env[v].halt_at == UINT64_MAX ? UINT64_MAX : base + env[v].halt_at;
              g_test_stall_clocks = 42; g_test_stall_then = UINT64_MAX;
              g_hdma_probe_n = -1; g_sync_n = 0;
              if (!compiled) {
                  g_test_first_seen = false;
                  (void)interp_bridge_run(&g_c, 0x008000);
                  nref = g_sync_n < 64 ? g_sync_n : 64;
                  memcpy(ref, g_sync_log, nref * sizeof ref[0]);
                  end = 0;
              } else {
                  end = g_test_first_clock;   /* the clock the interpreter's instruction ended at (its refresh stall in, a halt not) */
                  g_c.PB = 0;
                  cpu_aot_insn_begin(&g_c, 0x8000);
                  g_c.S = cases[k].S1;
                  for (int i = 0; i < cases[k].nnotes; i++) {
                      const Note *n = &cases[k].notes[i];
                      g_cpu_aot_note_hook(&g_c, n->kind, (uint8_t)(n->adr >> 16), (uint16_t)n->adr);
                      if (mode && n->kind != CH) cart_sync_coprocessors(&g_test_cart, base);
                  }
                  g_c.master_cycles = end;
                  cpu_aot_instruction_boundary_at(&g_c, cases[k].next);
              }
              g_test_refresh_point = UINT64_MAX; g_test_stall_at = UINT64_MAX; g_test_stall_clocks = 0;
          }
          /* compare what the compiled instruction logged with the same prefix of the interpreted run's log */
          bool ok = g_sync_n > 0 && g_sync_n <= nref;
          unsigned bad = 0;
          for (unsigned i = 0; ok && i < g_sync_n; i++) {
              ok = g_sync_log[i].start == ref[i].start && g_sync_log[i].length == ref[i].length &&
                   g_sync_log[i].address == ref[i].address && g_sync_log[i].kind == ref[i].kind;
              bad = i;
          }
          if (!ok) CHECK(0, "%s, %s, %s: %u entries vs %u, entry %u is %llu+%u %06X kind %d, expected %llu+%u %06X kind %d",
                         cases[k].what, env[v].what, mode ? "flushed at each access" : "flushed at the boundary", g_sync_n, nref, bad,
                         (unsigned long long)g_sync_log[bad].start - base, g_sync_log[bad].length, g_sync_log[bad].address, g_sync_log[bad].kind,
                         (unsigned long long)ref[bad].start - base, ref[bad].length, ref[bad].address, ref[bad].kind);
          else CHECK(1, "%s, %s: %u entries equal", cases[k].what, env[v].what, g_sync_n);
      }
      /* A routine compiled from bank $00 that runs through its FastROM mirror (bank $80): the instruction's published cycles are the
       * ones the clock charges, at the running bank's speed and addresses (the generator emits the routine's own bank). */
      { const int memsel = g_memsel;
        g_memsel = 1;
        memset(RAM, 0, MEMSZ); init_cpu(); g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c);
        g_c.PB = 0x80; g_c.master_cycles = 7000; g_sync_n = 0;
        cpu_aot_insn_begin(&g_c, 0x8000);
        { const uint32_t none[8] = {0}; cpu_aot_pub(&g_c, 0x008000u, 0xEAu, 3u, 0u, none, none, 0); }
        g_c.master_cycles = 7012;
        cpu_aot_instruction_boundary_at(&g_c, 0x8001);
        CHECK(!g_test_cart.noteCpuPattern || (g_sync_n >= 2 && g_sync_log[0].start == 7000 && g_sync_log[0].length == 6 && g_sync_log[0].address == 0x808000u),
              "a mirror's instruction is published at the running bank: %u entries, first %llu+%u %06X (exp 7000+6 808000)", g_sync_n,
              (unsigned long long)g_sync_log[0].start, g_sync_log[0].length, g_sync_log[0].address);
        g_memsel = memsel; g_c.PB = 0; }
      /* S36b: a DRAM refresh point inside an instruction is published at its true cycle in both tiers: between the bus cycle the point
       * falls in (the cycle that starts before it and ends at or after it) and the next one, the FPGA core's convention, whatever
       * the point's place in the instruction. STA abs,X: cycles end at +8 +16 +24 +30 +38; the refresh entry (40 clocks) starts at
       * the end of the cycle that holds the point, and every cycle after it is 40 later. */
      { static const unsigned ends[] = {8, 16, 24, 30, 38};
        printf("S36b a refresh point is published at the end of its cycle, interpreted and compiled\n");
        for (unsigned point = 0; point <= 37; point++)
        for (int compiled = 0; compiled < 2; compiled++) {
            const uint64_t base = 1000;
            static const uint8_t code[] = {0x9D,0xF0,0x7F, 0x60};
            memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
            g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; g_c.X = 0x20; g_c.PB = 0; g_c._flag_Z = 1; cpu_mirrors_to_p(&g_c);
            load(0x8000, code, sizeof code);
            cpu_push_jsr_return_frame(&g_c);
            g_c.master_cycles = base;
            g_test_refresh_point = base + point;
            g_test_halt_note = false;
            g_sync_n = 0;
            if (!compiled) {
                (void)interp_bridge_run(&g_c, 0x008000);
            } else {
                cpu_aot_insn_begin(&g_c, 0x8000);
                g_cpu_aot_note_hook(&g_c, CPU_AOT_NOTE_CHARGE, 0, 30);
                g_cpu_aot_note_hook(&g_c, CPU_AOT_NOTE_W8, 0, 0x008010);
                g_c.master_cycles = base + 38 + 40;
                cpu_aot_instruction_boundary_at(&g_c, 0x8003);
            }
            g_test_refresh_point = UINT64_MAX;
            unsigned want = 0;
            while (ends[want] < point) want++;
            bool found = false; uint64_t at = 0;
            for (unsigned i = 0; i < g_sync_n && i < sizeof g_sync_log / sizeof *g_sync_log; i++)
                if (g_sync_log[i].kind == SA1_CPU_CYCLE_REFRESH) { found = true; at = g_sync_log[i].start; break; }
            CHECK(found && at == base + ends[want], "%s, refresh point +%u: logged at +%lld, exp the end of its cycle +%u",
                  compiled ? "compiled" : "interpreted", point, found ? (long long)(at - base) : -1ll, ends[want]);
        }
        g_test_halt_note = true; }
      /* A state holds no leftover of the last interpreted instruction: the bus-timing counters are zeroed (unless an instruction is
       * being run), whichever tier ran the instructions before (rule 5). Fields at 40 (u64 bus_master), 48 (u32 bus_cycles), 52
       * (int bus_timing_active) of the bridge blob. */
      { uint8_t blob[2048];
        extern void interp_bridge_rb_state_save(void *), interp_bridge_rb_state_clear_host_history(void *);
        interp_bridge_rb_state_save(blob);
        uint64_t master = 0x1800; uint32_t cycles = 3; int active = 0;
        memcpy(blob + 40, &master, 8); memcpy(blob + 48, &cycles, 4); memcpy(blob + 52, &active, 4);
        interp_bridge_rb_state_clear_host_history(blob);
        memcpy(&master, blob + 40, 8); memcpy(&cycles, blob + 48, 4);
        CHECK(master == 0 && cycles == 0, "a state holds no bus-timing leftover: %llu, %u", (unsigned long long)master, cycles);
        master = 0x1800; cycles = 3; active = 1;
        memcpy(blob + 40, &master, 8); memcpy(blob + 48, &cycles, 4); memcpy(blob + 52, &active, 4);
        interp_bridge_rb_state_clear_host_history(blob);
        memcpy(&master, blob + 40, 8); memcpy(&cycles, blob + 48, 4);
        CHECK(master == 0x1800 && cycles == 3, "inside an instruction the counters are kept: %llu, %u", (unsigned long long)master, cycles);
      }
      /* A state load drops a pending compiled instruction: nothing more of it reaches the log afterwards (what its accesses published stays). */
      { uint8_t blob[2048];
        extern size_t interp_bridge_rb_state_size(void);
        extern void interp_bridge_rb_state_save(void *), interp_bridge_rb_state_load(const void *);
        CHECK(interp_bridge_rb_state_size() <= sizeof blob, "bridge state blob size");
        memset(RAM, 0, MEMSZ); init_cpu(); g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c); g_c.PB = 0;
        static const uint8_t code[] = {0xAD, 0x00, 0x90, 0xEA};
        load(0x8000, code, sizeof code);
        g_c.master_cycles = 5000; g_sync_n = 0;
        cpu_aot_insn_begin(&g_c, 0x8000);
        g_cpu_aot_note_hook(&g_c, CPU_AOT_NOTE_CHARGE, 0, 24);
        g_cpu_aot_note_hook(&g_c, CPU_AOT_NOTE_R8, 0, 0x9000);
        interp_bridge_rb_state_save(blob);
        interp_bridge_rb_state_load(blob);
        g_sync_n = 0;   /* the cycles of the access were published when it was captured (nothing published is taken back) */
        g_c.master_cycles = 5024;
        cpu_aot_instruction_boundary_at(&g_c, 0x8003);
        CHECK(g_sync_n == 0, "a state load dropped the pending instruction: %u entries logged (exp 0)", g_sync_n);
        /* the next compiled instruction logs normally */
        g_c.master_cycles = 5024;
        cpu_aot_insn_begin(&g_c, 0x8003);
        g_cpu_aot_note_hook(&g_c, CPU_AOT_NOTE_CHARGE, 0, 14);
        g_c.master_cycles = 5038;
        cpu_aot_instruction_boundary_at(&g_c, 0x8004);
        CHECK(g_sync_n >= 3, "the instruction after the load is logged: %u entries", g_sync_n);
      }
      g_test_halt_note = false;
      CHECK(!g_test_cart.noteCpuPattern || g_pat_calls > 0, "compiled instructions were published as pattern entries (%u)", g_pat_calls);
      /* a board without an SA-1 takes the hooks off */
      g_test_cart.sa1 = NULL;
      g_test_cart.logPublishes = false;
      { static const uint8_t code[] = {0xEA, 0x60};
        memset(RAM, 0, MEMSZ); init_cpu(); load(0x8000, code, sizeof code); g_c.PB = 0; (void)interp_bridge_run(&g_c, 0x008000); }
      CHECK(!g_test_cart.sa1PresyncHook && !g_test_cart.cycleLogHook, "SA-1 log hooks removed without an SA-1 board");
      g_test_cart.noteCpuCycle = NULL;
      g_test_cart.noteCpuPattern = NULL;
      g_test_cart_ptr = NULL;
      g_test_snes.cart = saved_cart;
      g_test_snes.ram = saved_ram;
    }

    /* S8e (task A, rule 6): the generated block head is one compare of the clock against the next event time
     * (CPU_AOT_EDGE_DUE); cpu_aot_edge_events runs only when it fires. Here H=1104 (the HDMA point) falls 8 clocks into a
     * 14-clock instruction and a refresh stall is owed. Before the point the head charges nothing; at the instruction's
     * end it charges what the interpreter charges after an opcode, in its order (refresh, then the beam walk's halt):
     * the same clock as the interpreter's by-hand sequence. The next due time is recomputed beyond the clock, so the
     * following heads are compares only, and a second fire at the same edge charges nothing. Same under both timing
     * references (the edge must not depend on the switch). */
    for (int ref = 0; ref < 2; ref++) {
      setenv("SNESRECOMP_TIMING_REF", ref ? "fpga" : "bsnes", 1);
      static const uint8_t code[] = {0xEA, 0x60};
      memset(RAM, 0, MEMSZ); init_cpu(); load(0x8000, code, sizeof code); g_c.PB = 0;
      (void)interp_bridge_run(&g_c, 0x008000);   /* installs the compiled-instruction hooks */
      /* This process runs with SNESRECOMP_AOT_LOG_CHECK on, whose pc hook needs every edge: the event time is then 0
       * (checked first). The rest is the default case, the hook off, where the time is the next event. */
      CHECK(g_cpu_aot_instruction_pc_hook && interp_bridge_edge_due(&g_c) == 0,
            "S8e (%s): a per-edge consumer (the instruction record check) must make every edge due", ref ? "fpga" : "bsnes");
      void (*const saved_pc_hook)(CpuState *, uint32_t) = g_cpu_aot_instruction_pc_hook;
      g_cpu_aot_instruction_pc_hook = NULL;
      const uint64_t base = 100000;
      g_test_refresh_point = base + 1000000u;   /* refresh at the beam, its point far off */
      uint64_t got[2];
      for (int path = 0; path < 2; path++) {     /* 0: the interpreter's order, by hand; 1: the compiled block head */
        g_c.master_cycles = base;                /* before the instruction: nothing is due yet */
        g_test_stall_at = base + 8; g_test_stall_clocks = 24; g_test_stall_then = UINT64_MAX;
        g_cpu_aot_edge_due = interp_bridge_edge_due(&g_c);
        if (path == 1) {
          /* the slice deadline is part of the same time: one compare covers it */
          interp_bridge_set_master_deadline(base + 5);
          CHECK(interp_bridge_edge_due(&g_c) == base + 5, "S8e (%s): deadline not folded into the event time",
                ref ? "fpga" : "bsnes");
          interp_bridge_set_master_deadline(0);
          g_cpu_aot_edge_due = interp_bridge_edge_due(&g_c);
          CHECK(g_cpu_aot_edge_due <= base + 8 && g_cpu_aot_edge_due > base,
                "S8e (%s): next event time %llu, exp the HDMA point +8", ref ? "fpga" : "bsnes",
                (unsigned long long)(g_cpu_aot_edge_due - base));
          const uint64_t before = g_c.master_cycles;
          S8E_BLOCK_HEAD(&g_c, 0x8000);
          CHECK(g_c.master_cycles == before, "S8e (%s): the head charged %llu before the event time",
                ref ? "fpga" : "bsnes", (unsigned long long)(g_c.master_cycles - before));
        }
        g_c.master_cycles = base + 14;           /* the compiled instruction's whole charge */
        g_refresh_owed = 40;
        if (path == 0) { snes_refresh_charge(); snes_sync_master_clock(&g_test_snes, g_c.master_cycles); }
        else S8E_BLOCK_HEAD(&g_c, 0x8001);
        got[path] = g_c.master_cycles;
        if (path == 1) {
          const uint64_t once = g_c.master_cycles;
          CHECK(g_cpu_aot_edge_due > once, "S8e (%s): the event time %llu was not moved past the clock %llu",
                ref ? "fpga" : "bsnes", (unsigned long long)g_cpu_aot_edge_due, (unsigned long long)once);
          S8E_BLOCK_HEAD(&g_c, 0x8001);          /* the next head: a compare, no events */
          cpu_aot_edge_events(&g_c, 0x8001);     /* a forced second fire at the same edge */
          CHECK(g_c.master_cycles == once, "S8e (%s): a second edge at the same clock charged %llu more",
                ref ? "fpga" : "bsnes", (unsigned long long)(g_c.master_cycles - once));
        }
        g_test_stall_at = UINT64_MAX; g_test_stall_clocks = 0;
      }
      CHECK(got[0] == base + 14 + 40 + 24 && got[1] == got[0],
            "S8e (%s): interpreter order %llu, compiled edge %llu, exp +78 both", ref ? "fpga" : "bsnes",
            (unsigned long long)(got[0] - base), (unsigned long long)(got[1] - base));
      g_cpu_aot_instruction_pc_hook = saved_pc_hook;
      /* The block due times at the end of a slow edge: one still ahead of the clock is kept (nothing that moves it has happened: a
       * register access or interpreter run resets it to 0), one at or behind the clock is recomputed. */
      {
        extern void interp_bridge_blk_dues_refresh(const CpuState *cpu);
        extern uint64_t interp_bridge_blk_due(const CpuState *), interp_bridge_blk_irq_due(const CpuState *);
        g_c.master_cycles = base;
        g_cpu_aot_blk_due = base + 5000; g_cpu_aot_blk_irq_due = base + 7000;
        interp_bridge_blk_dues_refresh(&g_c);
        CHECK(g_cpu_aot_blk_due == base + 5000 && g_cpu_aot_blk_irq_due == base + 7000,
              "S8e (%s): a block due time ahead of the clock was recomputed (%llu, %llu)", ref ? "fpga" : "bsnes",
              (unsigned long long)(g_cpu_aot_blk_due - base), (unsigned long long)(g_cpu_aot_blk_irq_due - base));
        g_cpu_aot_blk_due = base; g_cpu_aot_blk_irq_due = base - 1;   /* at and behind the clock: stale */
        interp_bridge_blk_dues_refresh(&g_c);
        CHECK(g_cpu_aot_blk_due == interp_bridge_blk_due(&g_c) && g_cpu_aot_blk_irq_due == interp_bridge_blk_irq_due(&g_c),
              "S8e (%s): a stale block due time was kept", ref ? "fpga" : "bsnes");
      }
    }
    g_test_refresh_point = UINT64_MAX;
    unsetenv("SNESRECOMP_TIMING_REF");
    printf("S8e the block head is one compare; the edge event charges refresh then the HDMA halt as the interpreter does\n");





    /* S-CRASHLOG: the user switch (snesrecomp_crash_log_enable) selects the diagnostic variants of the interpreter and the
     * GSU. Off, a dump prints one hint line naming the switch instead of empty history sections; on, it prints the
     * history (here the step ring entries of a short routine). */
    { uint8_t c[] = {0xA9,0x09, 0xEA, 0x60};
      char *text[2] = {NULL, NULL}; size_t len[2] = {0, 0};
      uint64_t clk[2]; uint16_t a[2];
      for (int pass = 0; pass < 2; pass++) {
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        load(0x8000, c, sizeof c);
        cpu_push_jsr_return_frame(&g_c);
        interp_bridge_set_diagnostics(0);
        g_test_gsu_trace = 0;
        if (pass == 1) snesrecomp_crash_log_enable();
        CHECK(interp_bridge_rings_enabled() == pass && superfx_trace_enabled() == pass,
              "S-CRASHLOG pass %d: the switch must select the variants (interp %d, gsu %d)", pass,
              interp_bridge_rings_enabled(), superfx_trace_enabled());
        CHECK(interp_bridge_run(&g_c, 0x008000) == 1, "S-CRASHLOG pass %d: rc", pass);
        clk[pass] = g_c.master_cycles; a[pass] = g_c.A;
        FILE *m = open_memstream(&text[pass], &len[pass]);
        interp_bridge_dump_recent(16, m);
        fclose(m);
      }
      interp_bridge_set_diagnostics(1);
      CHECK(clk[0] == clk[1] && a[0] == a[1], "S-CRASHLOG: state differs between the loops (%llu/%llu)",
            (unsigned long long)clk[0], (unsigned long long)clk[1]);
      CHECK(strstr(text[0], "SNESRECOMP_CRASH_LOG") && strstr(text[0], "not recorded") && !strstr(text[0], "[interp_recent] last"),
            "S-CRASHLOG: dump with the rings off must print the hint only:\n%s", text[0]);
      CHECK(strstr(text[1], "[interp_recent] last") && strstr(text[1], "$008000") && !strstr(text[1], "not recorded"),
            "S-CRASHLOG: dump with the rings on must print the history:\n%s", text[1]);
      free(text[0]); free(text[1]);
      printf("S-CRASHLOG switch selects the variants, dumps hint or print\n"); }

    /* S-OPPEEK: the step head's opcode fetch and the interpreter's own fetch of it resolve a plain ROM mapping once
     * instead of twice. Same routine both ways: registers, stack, master clock, cycles and the open-bus latch are
     * identical; the claims at the opcode addresses are 2 per instruction with the old double lookup and 1 now
     * (the operand reads are single either way). Only in a build whose bridge uses the fused ROM claim. */
    { uint8_t c[] = {0xA9,0x09, 0xEA, 0x60};   /* LDA #$09 ; NOP ; RTS */
      uint64_t clk[2], cyc[2]; uint16_t a[2], sp[2]; uint8_t ob[2]; unsigned head[2][3];
      for (int pass = 0; pass < 2; pass++) {
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        load(0x8000, c, sizeof c);
        cpu_push_jsr_return_frame(&g_c);
        memset(g_claims, 0, sizeof g_claims);
        interp_bridge_set_op_peek(pass == 1);
        CHECK(interp_bridge_run(&g_c, 0x008000) == 1, "S-OPPEEK pass %d: rc", pass);
        clk[pass] = g_c.master_cycles; cyc[pass] = g_c.cycles; a[pass] = g_c.A; sp[pass] = g_c.S; ob[pass] = g_c.open_bus;
        head[pass][0] = g_claims[0x8000]; head[pass][1] = g_claims[0x8002]; head[pass][2] = g_claims[0x8003];
      }
      interp_bridge_set_op_peek(1);
      CHECK(clk[0] == clk[1] && cyc[0] == cyc[1] && a[0] == a[1] && sp[0] == sp[1] && ob[0] == ob[1],
            "S-OPPEEK: state differs: clock %llu/%llu cycles %llu/%llu A %04X/%04X S %04X/%04X open bus %02X/%02X",
            (unsigned long long)clk[0], (unsigned long long)clk[1], (unsigned long long)cyc[0], (unsigned long long)cyc[1],
            a[0], a[1], sp[0], sp[1], ob[0], ob[1]);
#if SNESRECOMP_INTERP_FUSED_ROM_READ
      CHECK(head[0][0] == 2 && head[0][1] == 2 && head[0][2] == 2 && head[1][0] == 1 && head[1][1] == 1 && head[1][2] == 1,
            "S-OPPEEK: opcode claims old %u/%u/%u new %u/%u/%u, exp 2/2/2 and 1/1/1", head[0][0], head[0][1], head[0][2],
            head[1][0], head[1][1], head[1][2]);
#endif
      (void)head;
      printf("S-OPPEEK opcode resolved once, same state\n"); }

    /* S-DIAG: the diagnostic rings are decided once and never change what runs. The same scripted routine (a loop,
     * a call to an interpreted subroutine, a store) is run with the rings off and on: registers, stack, master
     * clock, cycle count and the RAM it wrote are identical; the edge ring records nothing when off and the five
     * records of S16 when on. */
    { uint8_t code[] = {0xA2,0x05, 0xCA, 0xD0,0xFD, 0x8D,0x20,0x04, 0x20,0x00,0x82, 0x60};
      uint8_t callee[] = {0xA9,0x33, 0x60};
      uint64_t clk[2], cyc[2], edges[2]; uint16_t a[2], x[2], sp[2]; uint8_t st[2];
      for (int pass = 0; pass < 2; pass++) {
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        load(0x8400, code, sizeof code); load(0x8200, callee, sizeof callee);
        cpu_push_jsr_return_frame(&g_c);
        interp_bridge_set_diagnostics(pass);
        const uint64_t e0 = interp_bridge_edge_total();
        CHECK(interp_bridge_run(&g_c, 0x008400) == 1, "S-DIAG pass %d: rc", pass);
        edges[pass] = interp_bridge_edge_total() - e0;
        clk[pass] = g_c.master_cycles; cyc[pass] = g_c.cycles; a[pass] = g_c.A; x[pass] = g_c.X;
        sp[pass] = g_c.S; st[pass] = RAM[0x0420];
      }
      interp_bridge_set_diagnostics(1);
      CHECK(clk[0] == clk[1] && cyc[0] == cyc[1] && a[0] == a[1] && x[0] == x[1] && sp[0] == sp[1] && st[0] == st[1],
            "S-DIAG: rings off/on differ: clock %llu/%llu cycles %llu/%llu A %04X/%04X X %04X/%04X S %04X/%04X",
            (unsigned long long)clk[0], (unsigned long long)clk[1], (unsigned long long)cyc[0],
            (unsigned long long)cyc[1], a[0], a[1], x[0], x[1], sp[0], sp[1]);
      CHECK(edges[0] == 0 && edges[1] > 0, "S-DIAG: edge records off=%llu on=%llu, exp 0 and >0",
            (unsigned long long)edges[0], (unsigned long long)edges[1]);
      printf("S-DIAG rings off/on run identically\n"); }

    /* S-RDB: the same scripted routine gives the same state and clocks whichever step loop runs it. Without the
     * reverse-debugger switch there is one loop (no hook exists). With it, the plain loop calls no hook; after
     * interp_bridge_debugger_attached() the debug loop calls the hook once per interpreted instruction (pc 008000,
     * 008002) and the registers, stack and master clock are the same. */
    { uint8_t c[] = {0xA9,0x09, 0x60};
      uint64_t clk[2]; uint16_t a[2], sp[2];
      for (int pass = 0; pass < 2; pass++) {
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        load(0x8000, c, sizeof c);
        cpu_push_jsr_return_frame(&g_c);
#if SNESRECOMP_REVERSE_DEBUG
        g_rdb_hook_calls = 0;
        if (pass == 1) interp_bridge_debugger_attached();
#else
        if (pass == 1) interp_bridge_debugger_attached();   /* a no-op without the switch */
#endif
        CHECK(interp_bridge_run(&g_c, 0x008000) == 1, "S-RDB pass %d: rc", pass);
        clk[pass] = g_c.master_cycles; a[pass] = g_c.A; sp[pass] = g_c.S;
#if SNESRECOMP_REVERSE_DEBUG
        if (pass == 0)
          CHECK(g_rdb_hook_calls == 0, "S-RDB: plain loop called the debugger hook %u times", g_rdb_hook_calls);
        else
          CHECK(g_rdb_hook_calls == 2 && g_rdb_hook_pcs[0] == 0x008000 && g_rdb_hook_pcs[1] == 0x008002,
                "S-RDB: debug loop hook calls %u pcs %06X %06X, exp 2 at 008000 008002", g_rdb_hook_calls,
                (unsigned)g_rdb_hook_pcs[0], (unsigned)g_rdb_hook_pcs[1]);
#endif
      }
      CHECK(clk[0] == clk[1] && a[0] == a[1] && sp[0] == sp[1],
            "S-RDB: state differs between loops: clock %llu/%llu A %04X/%04X S %04X/%04X",
            (unsigned long long)clk[0], (unsigned long long)clk[1], a[0], a[1], sp[0], sp[1]);
      printf("S-RDB step-loop variants agree (switch %d)\n", SNESRECOMP_REVERSE_DEBUG); }

    /* S-CIO: compiled I/O (Rule 3). A compiled instruction that makes a register access itself (the sequence the emitter writes:
     * io_begin, io_precharge, the accesses, io_end) must show the device exactly what the interpreter's instruction does: the same
     * accesses in the same order with the same values, the same lead and clock at each, and leave the clock, A/X/Y and flags the
     * same. Every addressing mode and width, with the register at the start, in the middle and at the end of the cycle list. */
    {
      typedef struct { const char *name; uint8_t op; int len, mode; int kind; /* 0 read 1 write 2 rmw */ char reg; } Form;
      /* mode: 0 abs, 1 abs,X, 2 long, 3 dp.  reg: 'A' 'X' 'Y' 'Z' stored/loaded register, 'C' compare A, 'B' BIT, 'R' ROL, 'I' INC */
      static const Form forms[] = {
        {"LDA abs", 0xAD, 3, 0, 0, 'A'}, {"STA abs", 0x8D, 3, 0, 1, 'A'}, {"CMP abs", 0xCD, 3, 0, 0, 'C'},
        {"BIT abs", 0x2C, 3, 0, 0, 'B'}, {"ROL abs", 0x2E, 3, 0, 2, 'R'}, {"INC abs", 0xEE, 3, 0, 2, 'I'},
        {"LDX abs", 0xAE, 3, 0, 0, 'X'}, {"STY abs", 0x8C, 3, 0, 1, 'Y'}, {"STZ abs", 0x9C, 3, 0, 1, 'Z'},
        {"LDA abs,X", 0xBD, 3, 1, 0, 'A'}, {"STA abs,X", 0x9D, 3, 1, 1, 'A'},
        {"LDA long", 0xAF, 4, 2, 0, 'A'}, {"STA long", 0x8F, 4, 2, 1, 'A'},
        {"LDA dp", 0xA5, 2, 3, 0, 'A'}, {"STA dp", 0x85, 2, 3, 1, 'A'}, {"INC dp", 0xE6, 2, 3, 2, 'I'},
      };
      static const uint32_t regs[] = { 0x2140, 0x2141, 0x2142, 0x217E, 0x2118, 0x2137, 0x2100, 0x2180, 0x4016, 0x4212, 0x4200, 0x4310, 0x437E, 0x420B, 0x420C, 0x4801, 0x3000, 0x3123, 0x37F0 };
      unsigned cases = 0;
      for (unsigned f = 0; f < sizeof forms / sizeof *forms; f++)
      for (int wide = 0; wide < 2; wide++)
      for (unsigned r = 0; r < sizeof regs / sizeof *regs; r++)
      for (int dl = 0; dl < 2; dl++) {
        const Form *F = &forms[f];
        if (F->mode != 3 && dl) continue;
        if (F->mode == 3 && !dl && 0) continue;
        const int xidx = F->mode == 1 ? 3 : 0;
        uint32_t target = regs[r];
        const uint16_t dreg = F->mode == 3 ? (uint16_t)(target - (F->mode == 3 ? 0x10u : 0u)) : 0;   /* D + operand = target */
        const uint8_t operand_lo = F->mode == 3 ? 0x10 : (uint8_t)((target - xidx) & 0xFF);
        const uint8_t operand_hi = (uint8_t)((target - xidx) >> 8);
        const uint16_t D = dl ? (uint16_t)(dreg - 1u) : dreg;      /* D.l != 0 adds an internal cycle */
        const uint8_t opd = F->mode == 3 ? (uint8_t)(dl ? 0x11 : 0x10) : operand_lo;
        uint8_t code[8] = { F->op, opd, operand_hi, 0, 0, 0, 0, 0 };
        if (F->mode == 2) { code[1] = (uint8_t)target; code[2] = (uint8_t)(target >> 8); code[3] = 0x00; }
        if (F->mode == 3) code[2] = 0x60;
        const int len = F->len;
        code[len] = 0x60;   /* RTS */
        /* $4212 is read-only here: a write or read-modify-write of it stays with the interpreter (checked below) */
        if (F->kind != 0 && target == 0x4212) { CHECK(interp_bridge_io_ok(&g_c, target, 0, 1, (unsigned)F->kind) == 0, "S-CIO write of $4212 must be refused"); continue; }
        CioEvent ref[64], got[64]; unsigned nref = 0, ngot = 0;
        uint64_t clk_ref = 0, clk_got = 0, clk_nop = 0;
        SnesDmaEdge edge_ref = {0}, edge_got = {0}; int edge_ok_ref = -1, edge_ok_got = -1;
        CpuState cr, cg; memset(&cr, 0, sizeof cr); memset(&cg, 0, sizeof cg);
        for (int pass = 0; pass < 3; pass++) {
          memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
          g_c.emulation = 0; g_c.m_flag = wide ? 0 : 1; g_c.x_flag = 1; g_c._flag_I = 1; cpu_mirrors_to_p(&g_c);
          g_c.A = 0x1234; g_c.X = xidx; g_c.Y = 0x0077; g_c.D = F->mode == 3 ? D : 0; g_c.DB = 0x00;
          g_c.master_cycles = 100000; g_c._flag_C = 1;
          RAM[0x2140] = 0x5A; RAM[0x2141] = 0xA5; RAM[0x2118] = 0x11; RAM[0x2119] = 0x22; RAM[0x4212] = 0x80; RAM[0x4016] = 0x01;
          RAM[0x2142] = 0x33; RAM[0x2143] = 0x44; RAM[0x217E] = 0x77; RAM[0x217F] = 0x88;
          RAM[0x2137] = 0x33; RAM[0x2100] = 0x44; RAM[0x4200] = 0x55; RAM[0x4212] = 0x80; RAM[0x4016] = 0x01; RAM[0x4310] = 0x66; RAM[0x437E] = 0x77; RAM[0x437F] = 0x88;
          g_snes->cart = NULL;
          load(0x8000, code, len + 1);
          uint8_t nop[] = { 0xEA, 0x60 };
          if (pass == 2) load(0x8000, nop, 2);
          cpu_push_jsr_return_frame(&g_c);
          g_cio_n = 0; g_cio_rec = 1; g_dma_edge_ok = -1; memset(&g_dma_edge, 0, sizeof g_dma_edge);
          if (pass != 1 || 1) {
            if (pass == 0 || pass == 2) {
              CHECK(interp_bridge_run(&g_c, 0x008000) == 1, "S-CIO %s: interpreted run rc", F->name);
              if (pass == 0) { memcpy(&cr, &g_c, sizeof cr); memcpy(ref, g_cio_ev, sizeof ref); nref = g_cio_n; clk_ref = g_c.master_cycles; edge_ref = g_dma_edge; edge_ok_ref = g_dma_edge_ok; }
              else clk_nop = g_c.master_cycles;
            } else {
              /* the compiled instruction: the sequence the emitter writes, then the RTS the interpreter also runs */
              CpuState *c = &g_c;
              const uint32_t pc24 = 0x008000;
              const unsigned width = wide && F->mode != 3 ? 2u : (wide ? 2u : 1u);
              const unsigned wbytes = (F->kind == 2 || F->reg != 'X') ? (wide ? 2u : 1u) : 1u;
              (void)width;
              const unsigned nb = (F->reg == 'X' || F->reg == 'Y') ? 1u : wbytes;
              uint32_t ea = F->mode == 3 ? (uint16_t)(c->D + code[1]) : F->mode == 2 ? target : (uint32_t)(((uint32_t)c->DB << 16) + (code[1] | (code[2] << 8)) + c->X);
              const uint8_t bank = F->mode == 3 ? 0 : F->mode == 2 ? (uint8_t)(target >> 16) : c->DB;
              CHECK(interp_bridge_io_ok(c, ea, bank, nb, (unsigned)F->kind) == 1, "S-CIO %s $%04X: io_ok refused", F->name, (unsigned)target);
              interp_bridge_io_begin(c);
              const unsigned cyc = 0;   /* the static cycle count only picks the internal clocks below */
              (void)cyc;
              /* internal clocks of the shape: total cycles - fetches - data bytes */
              unsigned internal;
              switch (F->kind) { case 2: internal = 1; break; default: internal = 0; }
              interp_bridge_io_precharge(c, pc24, (unsigned)len, (uint64_t)internal * 6u);
              if (F->mode == 3 && (c->D & 0xFF)) interp_bridge_io_extra(c, 6);
              if (F->mode == 1) { /* page cross */ if (((code[1] | (code[2] << 8)) >> 8) != (((code[1] | (code[2] << 8)) + c->X) >> 8) && F->kind == 0) interp_bridge_io_extra(c, 6); }
              if (F->mode == 1 && F->kind == 1) interp_bridge_io_extra(c, 6);   /* abs,X store always has its indexing cycle */
              const uint16_t a16 = (uint16_t)ea;
              if (F->kind == 0) {
                if (F->reg == 'X') { c->X = interp_bridge_io_read8(c, bank, a16); c->_flag_Z = !c->X; c->_flag_N = (c->X >> 7) & 1; }
                else if (wide) { uint16_t v = interp_bridge_io_read16(c, bank, a16);
                  if (F->reg == 'A') { c->A = v; c->_flag_Z = !v; c->_flag_N = (v >> 15) & 1; }
                  else if (F->reg == 'C') { c->_flag_C = c->A >= v; c->_flag_Z = c->A == v; c->_flag_N = ((uint16_t)(c->A - v) >> 15) & 1; }
                  else if (F->reg == 'B') { c->_flag_Z = !(c->A & v); c->_flag_N = (v >> 15) & 1; c->_flag_V = (v >> 14) & 1; } }
                else { uint8_t v = interp_bridge_io_read8(c, bank, a16);
                  if (F->reg == 'A') { c->A = (c->A & 0xFF00) | v; c->_flag_Z = !v; c->_flag_N = (v >> 7) & 1; }
                  else if (F->reg == 'C') { uint8_t a = (uint8_t)c->A; c->_flag_C = a >= v; c->_flag_Z = a == v; c->_flag_N = ((uint8_t)(a - v) >> 7) & 1; }
                  else if (F->reg == 'B') { c->_flag_Z = !((uint8_t)c->A & v); c->_flag_N = (v >> 7) & 1; c->_flag_V = (v >> 6) & 1; } }
              } else if (F->kind == 1) {
                const uint16_t sv = F->reg == 'A' ? c->A : F->reg == 'Y' ? c->Y : 0;
                if (wide && F->reg != 'Y') interp_bridge_io_write16(c, bank, a16, sv, 0);
                else interp_bridge_io_write8(c, bank, a16, (uint8_t)sv);
              } else {
                if (wide) { uint16_t v = interp_bridge_io_read16(c, bank, a16);
                  { const unsigned oc = c->_flag_C; if (F->reg == 'R') { c->_flag_C = (v >> 15) & 1; v = (uint16_t)((v << 1) | oc); } else v = (uint16_t)(v + 1); }
                  c->_flag_Z = !v; c->_flag_N = (v >> 15) & 1;
                  interp_bridge_io_write16(c, bank, a16, v, 1); }
                else { uint8_t v = interp_bridge_io_read8(c, bank, a16);
                  { const unsigned oc = c->_flag_C; if (F->reg == 'R') { c->_flag_C = (v >> 7) & 1; v = (uint8_t)((v << 1) | oc); } else v = (uint8_t)(v + 1); }
                  c->_flag_Z = !v; c->_flag_N = (v >> 7) & 1;
                  interp_bridge_io_write8(c, bank, a16, v); }
              }
              interp_bridge_io_end(c);
              memcpy(&cg, c, sizeof cg); memcpy(got, g_cio_ev, sizeof got); ngot = g_cio_n; clk_got = c->master_cycles - 100000; edge_got = g_dma_edge; edge_ok_got = g_dma_edge_ok;
            }
          }
          g_cio_rec = 0;
        }
        cases++;
        /* the instruction's whole charge: the interpreter's clock after INSN+RTS less after NOP+RTS, plus the NOP's own */
        { const uint64_t want = clk_ref - clk_nop + cpu_region_speed(0x008000) + 6u;
          CHECK(clk_got == want, "S-CIO %s %s $%04X dl=%d: charge %llu exp %llu", F->name, wide ? "m16" : "m8", (unsigned)target, dl,
                (unsigned long long)clk_got, (unsigned long long)want); }
        /* the DMA edge a $420B write is placed from: where the write ends in the instruction's cycles and the next two fetches */
        CHECK(edge_ok_ref == edge_ok_got && (edge_ok_ref != 1 || (edge_ref.write_end == edge_got.write_end && edge_ref.next == edge_got.next && edge_ref.preempted == edge_got.preempted)),
              "S-CIO %s %s $%04X dl=%d: dma edge ok %d/%d write_end %u/%u next %u/%u preempted %u/%u", F->name, wide ? "m16" : "m8", (unsigned)target, dl,
              edge_ok_ref, edge_ok_got, (unsigned)edge_ref.write_end, (unsigned)edge_got.write_end, (unsigned)edge_ref.next, (unsigned)edge_got.next,
              (unsigned)edge_ref.preempted, (unsigned)edge_got.preempted);
        /* events: same accesses, values, leads and clocks */
        int same = nref == ngot;
        for (unsigned i = 0; same && i < nref; i++)
          same = ref[i].adr == got[i].adr && ref[i].write == got[i].write && ref[i].value == got[i].value &&
                 ref[i].lead == got[i].lead && ref[i].clock == got[i].clock;
        CHECK(same, "S-CIO %s %s $%04X dl=%d: device events differ (ref %u got %u; first ref adr=%06X w=%d v=%02X lead=%u clk=%llu / got adr=%06X w=%d v=%02X lead=%u clk=%llu)",
              F->name, wide ? "m16" : "m8", (unsigned)target, dl, nref, ngot,
              nref ? (unsigned)ref[0].adr : 0, nref ? ref[0].write : 0, nref ? ref[0].value : 0, nref ? (unsigned)ref[0].lead : 0, nref ? (unsigned long long)ref[0].clock : 0ull,
              ngot ? (unsigned)got[0].adr : 0, ngot ? got[0].write : 0, ngot ? got[0].value : 0, ngot ? (unsigned)got[0].lead : 0, ngot ? (unsigned long long)got[0].clock : 0ull);
        CHECK(cg.A == cr.A && cg.X == cr.X && cg.Y == cr.Y && cg._flag_Z == cr._flag_Z && cg._flag_N == cr._flag_N && cg._flag_C == cr._flag_C,
              "S-CIO %s %s $%04X: registers differ A %04X/%04X X %04X/%04X Z %d/%d N %d/%d C %d/%d", F->name, wide ? "m16" : "m8", (unsigned)target,
              cg.A, cr.A, cg.X, cr.X, cg._flag_Z, cr._flag_Z, cg._flag_N, cr._flag_N, cg._flag_C, cr._flag_C);
      }
      /* The multiply/divide unit's numbering: the cycle distance between a start write and a result read is the same for the
       * interpreter and for compiled-I/O instructions with compiled instructions between them, at every distance. The unit
       * (snes.c) steps once per cycle number the access reports. A DMA or refresh between adds no cycle number on either side. */
      { static const struct { const char *name; uint8_t code[4]; int len, cycles; } fill[] = {
          {"NOP", {0xEA}, 1, 2}, {"LDA #", {0xA9, 0x00}, 2, 2}, {"LDA dp", {0xA5, 0x10}, 2, 3}, {"LDA abs", {0xAD, 0x00, 0x01}, 3, 4}, {"INC dp", {0xE6, 0x10}, 2, 5} };
        unsigned alu_cases = 0;
        for (int w16 = 0; w16 < 2; w16++)
        for (unsigned f = 0; f < sizeof fill / sizeof *fill; f++)
        for (int n = 0; n <= 8; n++) {
          uint8_t code[64]; unsigned len = 0;
          code[len++] = 0x8D; code[len++] = 0x03; code[len++] = 0x42;           /* STA $4203 */
          const unsigned a_at = 0x8000, b_at_off = 3;
          unsigned filler_pc = a_at + b_at_off;
          for (int k = 0; k < n; k++) { memcpy(code + len, fill[f].code, (size_t)fill[f].len); len += (unsigned)fill[f].len; }
          const unsigned b_pc = a_at + len;
          code[len++] = 0xAD; code[len++] = (uint8_t)(w16 ? 0x16 : 0x14); code[len++] = 0x42;   /* LDA $4214 / $4216 */
          code[len++] = 0x60;
          CioEvent ref[8]; unsigned nref = 0; CioEvent got[8]; unsigned ngot = 0;
          for (int pass = 0; pass < 2; pass++) {
            memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
            g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; g_c._flag_I = 1; cpu_mirrors_to_p(&g_c);
            g_c.A = 0x1234; g_c.D = 0; g_c.DB = 0; g_c.master_cycles = 100000; g_c.cycles = 777;
            g_snes->cart = NULL;
            load(0x8000, code, (int)len);
            cpu_push_jsr_return_frame(&g_c);
            g_cio_n = 0; g_cio_rec = 1;
            if (pass == 0) {
              CHECK(interp_bridge_run(&g_c, 0x008000) == 1, "S-CIO-ALU run rc");
              memcpy(ref, g_cio_ev, sizeof ref); nref = g_cio_n;
            } else {
              CpuState *c = &g_c;
              /* A: the write, compiled I/O */
              CHECK(interp_bridge_io_ok(c, 0x4203, 0, 1, 1) == 1, "S-CIO-ALU: write of $4203 refused");
              interp_bridge_io_begin(c); interp_bridge_io_precharge(c, 0x008000, 3, 0); c->cycles += 4;
              interp_bridge_io_write8(c, 0, 0x4203, (uint8_t)c->A); interp_bridge_io_end(c);
              /* the compiled instructions between: only their cycle count and clock, as compiled code leaves them */
              for (int k = 0; k < n; k++) { c->cycles += (uint64_t)fill[f].cycles; cpu_clock_charge(c, (uint64_t)fill[f].cycles * cpu_region_speed(0x008000)); }
              (void)filler_pc;
              CHECK(interp_bridge_io_ok(c, 0x4214 + (w16 ? 2 : 0), 0, 1, 0) == 1, "S-CIO-ALU: read of the result refused");
              interp_bridge_io_begin(c); interp_bridge_io_precharge(c, (uint32_t)b_pc, 3, 0); c->cycles += 4;
              (void)interp_bridge_io_read8(c, 0, (uint16_t)(0x4214 + (w16 ? 2 : 0))); interp_bridge_io_end(c);
              memcpy(got, g_cio_ev, sizeof got); ngot = g_cio_n;
            }
            g_cio_rec = 0;
          }
          alu_cases++;
          CHECK(nref == 2 && ngot == 2, "S-CIO-ALU %s x%d: events %u/%u", fill[f].name, n, nref, ngot);
          if (nref == 2 && ngot == 2)
            CHECK(ref[1].cyc - ref[0].cyc == got[1].cyc - got[0].cyc,
                  "S-CIO-ALU %s x%d: cycle distance interpreted %llu compiled %llu", fill[f].name, n,
                  (unsigned long long)(ref[1].cyc - ref[0].cyc), (unsigned long long)(got[1].cyc - got[0].cyc));
        }
        printf("S-CIO-ALU cycle numbering: %u cases\n", alu_cases);
      }
      /* what stays with the interpreter */
      { memset(RAM, 0, MEMSZ); init_cpu(); g_c.emulation = 0;
        static const uint16_t refused[] = { 0x420E, 0x4220,
                                            0x4380, 0x5000, 0x3800, 0x2400 };
        for (unsigned i = 0; i < sizeof refused / sizeof *refused; i++)
          CHECK(interp_bridge_io_ok(&g_c, refused[i], 0, 1, 1) == 0 && interp_bridge_io_ok(&g_c, refused[i], 0, 1, 0) == 0,
                "S-CIO $%04X must stay with the interpreter", refused[i]);
        CHECK(interp_bridge_io_ok(&g_c, 0x2140, 0, 1, 0) == 1 && interp_bridge_io_ok(&g_c, 0x1FFF, 0, 1, 0) == 1, "S-CIO plain accesses allowed");
        CHECK(interp_bridge_io_ok(&g_c, 0x3000, 0, 1, 2) == 1 && interp_bridge_io_ok(&g_c, 0x37FF, 0, 1, 0) == 1 && interp_bridge_io_ok(&g_c, 0x37FF, 0, 2, 0) == 0, "S-CIO $3000-$37FF allowed, a word across the end refused");
        CHECK(interp_bridge_io_ok(&g_c, 0x2140, 0x01, 1, 0) == 0, "S-CIO bank mismatch refused");
        CHECK(interp_bridge_io_ok(&g_c, 0x00FFFF, 0, 2, 0) == 0, "S-CIO word across the page edge refused");
        CHECK(interp_bridge_io_ok(&g_c, 0x4210, 0, 1, 1) == 0 && interp_bridge_io_ok(&g_c, 0x4210, 0, 1, 0) == 1, "S-CIO $4210 read only");
        CHECK(interp_bridge_io_ok(&g_c, 0x1FFF, 0, 2, 0) == 0, "S-CIO word from WRAM into $2000 (not a register we run) refused");
        CHECK(interp_bridge_io_ok(&g_c, 0x2140, 0, 2, 0) == 1 && interp_bridge_io_ok(&g_c, 0x20FF, 0, 2, 0) == 0 && interp_bridge_io_ok(&g_c, 0x217F, 0, 2, 0) == 1, "S-CIO APU word allowed, $20FF/$2100 word not (the first byte is not ours)");
                g_c.emulation = 1;
        g_c.emulation = 0;
        CHECK(interp_bridge_io_ok(&g_c, 0x4202, 0, 1, 1) == 1 && interp_bridge_io_ok(&g_c, 0x4206, 0, 1, 1) == 1 && interp_bridge_io_ok(&g_c, 0x4202, 0, 1, 0) == 0 &&
              interp_bridge_io_ok(&g_c, 0x4203, 0, 1, 2) == 0, "S-CIO ALU operands: writes only");
        CHECK(interp_bridge_io_ok(&g_c, 0x4214, 0, 1, 0) == 1 && interp_bridge_io_ok(&g_c, 0x4217, 0, 1, 0) == 1 && interp_bridge_io_ok(&g_c, 0x4216, 0, 1, 1) == 0,
              "S-CIO ALU results: reads only");
        g_c.emulation = 1;
        CHECK(interp_bridge_io_ok(&g_c, 0x2140, 0, 1, 0) == 0, "S-CIO emulation mode refused");
        g_c.emulation = 0; }
      printf("S-CIO compiled I/O vs interpreted instruction: %u cases\n", cases);
    }

    printf("\n==== interp_bridge Phase-1: %d/%d checks passed ====\n", g_check - g_fail, g_check);
    if (g_fail) { printf("RESULT: FAIL (%d)\n", g_fail); return 1; }
    tier2_capture_close();
    remove(journal);
    printf("RESULT: PASS\n");
    return 0;
}

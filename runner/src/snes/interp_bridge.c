/*
 * interp_bridge.c — interp816 <-> AOT bridge. See interp_bridge.h and
 * docs/MULTI_TIER.md.
 */
#include "../cpu_trace.h"
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "interp_bridge.h"
#include "cpu_log.h"
#include "desync.h"
extern bool cpu_log_check_clock(Cart *cart, uint64_t clock, uint64_t in_flight) __attribute__((weak));   /* tests link the bridge without the cart */
#include "interp_handback_stats.h"  /* SNESRECOMP_HANDBACK_STATS hooks (off by default) */
#include "ram_probe.h"
#include "../ram_code_track.h"
#include "ram_code_capture.h"
#include "cpu_plain_rom_read.h"
#include "interp816.h"
#include "aot_cycle_shapes.h"
#include "tier2_capture.h"
#include "snes.h"   /* Snes, apuCatchupCycles, snes_catchupApu */
#include "snes_cycles.h"  /* SNES_MODE_* (idle-loop fast-forward) */
#include "apu.h"
#include "superfx.h"
#include "chip_wait.h"
#include "cx4.h"
#include "sa1.h"
#include "sdd1.h"
#include "debug_server.h"
#include "common_rtl.h"
#include "cosim.h"  /* cosim_insn — instruction-granular lockstep (no-op unless SNES_COSIM) */
#include "common_cpu_infra.h"  /* cpu_take_tailcall_return_context — swallow a stale
                                * tail-armed context on the LLE yield unwind */
#include "ppu_dma_trace.h"      /* ppudma_note_interrupt — per-frame tally */
#if defined(_MSC_VER) && !defined(__clang__)
#include <intrin.h>             /* _BitScanForward64 */
#endif

/* Guest-time-anchored APU (Rockman X JP gate #3 / audio pacing): the interp
 * tier advances the SPC per interpreted opcode by guest master cycles, exactly
 * like the faithful reference (cosim/ref_driver.c). Cold-boot handshakes that
 * poll an APU port ($2140 == $AABB) can only complete once the SPC has actually
 * run; the recomp's compiled steady-state paces the SPC on APU-port touches +
 * the wall-clock audio thread, but interpreted boot code hits neither before the
 * poll, so the SPC stayed frozen (co-sim: A outPorts=0000 vs B outPorts=AABB).
 * Scoped to the interp tier — the compiled path never enters here. */
extern Snes *g_snes;
extern uint64_t g_apu_last_sync_master;   /* common_rtl.c — keep synced so a bounce's accurate-mode delta excludes interp opcodes */
extern int g_interp_apu_driving;          /* common_rtl.c — suppresses the per-touch synthetic catch-up while set */
#ifdef SNES_COSIM
extern int cosim_apu_shared_clock(void);  /* common_rtl.c — SNES_COSIM_APU_SHARED touch-only APU pacing */
#endif
void RtlApuLock(void);                    /* real mutex in the windowed runner (audio thread also cycles the SPC); no-op in headless/cosim */
void RtlApuUnlock(void);
static const double kInterpApuPerMaster = (32040.0 * 32.0) / (1364.0 * 262.0 * 60.0);

/* Batched guest-time APU advance. v1 advanced the SPC per interpreted opcode:
 * RtlApuLock + snes_catchupApu once per opcode. In the windowed build that
 * mutex is contended by the audio thread's bulk SPC bursts, and the per-opcode
 * acquire/catchup collapsed interp-heavy frames ~250x (USA rich-cfg LLE live:
 * 0.25 fps vs 63 fps with audio off — the "chug"). Batch instead: accumulate
 * master cycles locally and convert at (a) any APU-port bus access — BEFORE
 * the access, so every port read/write still sees the SPC exactly as current
 * as the per-opcode scheme gave it, (b) every ~4096 master cycles (~190 SPC
 * cycles, well under one output sample quantum), (c) every bridge exit and
 * AOT bounce. Game-thread only (like the interp itself); nesting shares the
 * accumulator safely because flushing early is always correct. */
static uint64_t s_apu_pending_master = 0;
/* Master-cycle threshold below which the pre-AOT-bounce flush is skipped (see
 * the bounce site). 4096 (~1 output sample of SPC time) matches the periodic
 * batch-flush threshold. Env override SNESRECOMP_LLE_APU_FLUSH_THRESH is a
 * diagnostic lever: 0 restores the old flush-EVERY-bounce behavior. Cached
 * once. */
static uint64_t bridge_bounce_flush_thresh(void) {
    static int64_t s_t = -1;
    if (s_t < 0) {
        const char *e = getenv("SNESRECOMP_LLE_APU_FLUSH_THRESH");
        s_t = (e && e[0]) ? (int64_t)strtoll(e, NULL, 0) : 1024;
        if (s_t < 0) s_t = 0;
    }
    return (uint64_t)s_t;
}
#ifdef SNESRECOMP_INTERP_PROFILE
#include <time.h>
uint64_t apu_prof_calls = 0;
double apu_prof_ms = 0.0;
uint64_t bridgeq_prof_calls = 0;
double bridgeq_prof_ms = 0.0;
#endif
static void bridge_apu_flush(CpuState *cpu) {
    /* SNESRECOMP_INTERP_NOAPU=1: skip the bridge's APU catch-up entirely.
     * Bisection aid for hosts that drive the SPC themselves -- if a run that
     * hangs inside a single interpreted step completes with this set, the APU
     * path is the hang and the two sides are both trying to own the clock. */
    { static int noapu = -1;
      if (noapu < 0) noapu = getenv("SNESRECOMP_INTERP_NOAPU") ? 1 : 0;
      if (noapu) { s_apu_pending_master = 0; return; } }
    if (!s_apu_pending_master) return;
#ifdef SNESRECOMP_INTERP_PROFILE
    { extern uint64_t apu_prof_calls; extern double apu_prof_ms;
      apu_prof_calls++; }
    clock_t _t0 = clock();
#endif
    if (interp_bridge_use_absolute_apu_timeline(
            rtl_apu_frame_timeline_active(),
            g_snes && cart_has_sa1(g_snes->cart),
            rtl_apu_extended_frame_timing() &&
            g_snes && g_snes->apu && g_snes->apu->portTimeValid)) {
        /* Skip snes_catchupApu (legacy relative catch-up) to avoid
         * double-counting with the absolute guest-clock sync below.
         * But we MUST still call rtl_sync_apu_to_cpu_locked() to advance
         * the SPC to the current guest time — otherwise port writes queued
         * by RtlApuWrite are never drained and the SPC never processes them.
         * Star Ocean's name-entry music transfer writes data to $2140-$2143
         * and polls for a response; without this sync the SPC is frozen. */
        RtlApuLock();
        g_apu_last_sync_master = cpu->master_cycles;
        rtl_sync_apu_to_cpu_locked();
        RtlApuUnlock();
        s_apu_pending_master = 0;
        return;
    }
    RtlApuLock();
    g_snes->apuCatchupCycles += (double)s_apu_pending_master * kInterpApuPerMaster;
    g_apu_last_sync_master = cpu->master_cycles;
    snes_catchupApu(g_snes);
    /* After the relative catch-up, resync the SPC to the absolute guest clock.
     * snes_catchupApu advances portClock proportionally to master cycles, but
     * when the bridge runs the CPU faster than real-time (interpreted mode),
     * portClock can overshoot the guest-time target computed by
     * apu_runToGuestCycle.  Calling rtl_sync_apu_to_cpu_locked re-anchors the
     * SPC to the correct absolute position so port writes scheduled by the
     * CPU are visible when the CPU reads them back. */
    rtl_sync_apu_to_cpu_locked();
    RtlApuUnlock();
    s_apu_pending_master = 0;
#ifdef SNESRECOMP_INTERP_PROFILE
    { extern uint64_t apu_prof_calls; extern double apu_prof_ms;
      apu_prof_ms += 1000.0 * ((double)(clock() - _t0)) / CLOCKS_PER_SEC; }
#endif
}
static int bridge_is_apu_port(uint32_t adr) {
#if SNESRECOMP_BUS_CLASS_TABLE
    return (cart_bus_class((uint8_t)(adr >> 16), (uint16_t)adr) & BUS_APU) != 0;
#endif
    uint16_t a = (uint16_t)(adr & 0xFFFF);
    if (a < 0x2140 || a > 0x217F) return 0;
    uint8_t bank = (uint8_t)((adr >> 16) & 0xFF);
    return bank <= 0x3F || (bank >= 0x80 && bank <= 0xBF);
}

static int bridge_apu_port_diag_enabled(void) {
    static int enabled = -1;
    if (enabled < 0)
        enabled = getenv("SNESRECOMP_APU_PORT_DIAG") != NULL;
    return enabled;
}

/* ── memory bus shim ───────────────────────────────────────────────────────
 * The interpreter's `mem` is the CpuState*; route every access through the
 * same AOT HLE bus the compiled code uses, so the interpreter sees identical
 * WRAM / MMIO / SRAM / ROM. One memory map, zero divergence. */
uint64_t g_interp_bridge_write_epoch;
static uint64_t s_interp_continuous_read_epoch;
/* Like s_interp_continuous_read_epoch, except that a declared poll's reads
 * leave it alone. Only the idle-poll replay keys on it; the
 * quiescent detector keeps the full epoch, so declaring a poll never changes
 * what that detector decides. */
static uint64_t s_interp_idle_live_epoch;
static uint64_t s_interp_dynamic_progress_epoch;
/* Bumped by every read whose value can change while the CPU only reads: MMIO,
 * coprocessor windows, cartridge RAM a coprocessor shares, open bus. A read of
 * WRAM or ROM leaves it alone -- those change only through a CPU write, an
 * interrupt handler, or DMA. The stable-poll detector keys on it. */
static uint64_t s_interp_volatile_read_epoch;
static uint64_t s_interp_bus_master;
static unsigned s_interp_bus_cycles;
static int s_interp_bus_timing_active;
static const CpuState *s_interp_bus_cpu;   /* the CPU whose instruction is timed */
static int s_sa1_log;   /* the cart takes the S-CPU's cycles (SA-1); set at run start, so other games skip the logging */
static uint32_t s_cio_next_pc;   /* the compiled-I/O instruction's fall-through address (the DMA edge's next fetch) */
static int s_cio_quiet;  /* a compiled-I/O body runs: its cycles are the compiled instruction's own publish, not noted one by one */
typedef struct BridgeDynamicValue { uint32_t address; uint8_t value, valid; } BridgeDynamicValue;
static BridgeDynamicValue s_bridge_dynamic_values[64];

void interp_bridge_reset_dynamic_cache(void) {
    memset(s_bridge_dynamic_values, 0, sizeof(s_bridge_dynamic_values));
    s_interp_continuous_read_epoch = 0;
    s_interp_idle_live_epoch = 0;
    s_interp_dynamic_progress_epoch = 0;
    s_interp_volatile_read_epoch = 0;
    g_interp_bridge_write_epoch = 0;
}

/* Match Recompiler/snes_cycles.py::region_speed. During an interpreted
 * instruction the callbacks see every real bus transfer (opcode/operand
 * fetches, data, stack and vectors), so charging those addresses directly and
 * the remaining internal cycles at 6 master clocks is both more faithful and
 * less tier-divergent than the old blanket `cpu_cycles * 8` estimate. */
static unsigned bridge_region_speed(uint32_t adr) {
    /* Single C implementation shared with the AOT paced accessors
     * (cpu_state.c cpu_region_speed) so both tiers price transfers
     * identically. */
    return (unsigned)cpu_region_speed(adr);
}

/* Index of the lowest set bit; v must be non-zero. */
static inline unsigned bridge_ctz64(uint64_t v) {
#if defined(_MSC_VER) && !defined(__clang__)
    unsigned long i;
    _BitScanForward64(&i, v);
    return (unsigned)i;
#else
    return (unsigned)__builtin_ctzll(v);
#endif
}

/* The running instruction's cycles in bus order: where each ends (master
 * clocks from the instruction's start), its speed, and whether it is a read
 * (bsnes steps a read in two parts, so the beam is checked 4 clocks before its
 * end as well). Internal cycles are 6-clock non-reads. */
enum { kBridgeCycleMax = 24 };
typedef struct { uint16_t end; uint8_t speed, read; } BridgeCycle;
static BridgeCycle s_cycles[kBridgeCycleMax];
static unsigned s_ncycles;
static uint32_t s_interp_idle_master;
/* Every S-CPU bus cycle and internal cycle the interpreter has run, in order: the multiply/divide unit steps
 * once per cycle (snes.c snes_alu_sync). */
static uint64_t s_cpu_cycle_index;
/* Compiled code numbers its cycles in cpu->cycles (each block's static count plus its dynamic extras, the figure the interpreter's
 * own cycle count is checked against). The unit's numbering is s_cpu_cycle_index; with compiled I/O on, the cycles compiled
 * instructions ran since the last time the two were joined are added to it before an interpreted step or a compiled-I/O
 * access, so the distance between a start write and a result read is the same however each instruction ran. */
static uint64_t s_cyc_ref;
static int s_cyc_ref_set;
static int cio_on(void);
static void cio_number_access(const CpuState *cpu, unsigned nbytes);
static void bridge_cycle_resync(const CpuState *cpu) {
    if (s_cyc_ref_set && cpu->cycles >= s_cyc_ref) s_cpu_cycle_index += cpu->cycles - s_cyc_ref;
    s_cyc_ref = cpu->cycles; s_cyc_ref_set = 1;
}
static void bridge_note_cycle(unsigned speed, bool read) {
    s_cpu_cycle_index++;
    if (s_ncycles < kBridgeCycleMax)
        s_cycles[s_ncycles] = (BridgeCycle){
            (uint16_t)(s_interp_bus_master + s_interp_idle_master), (uint8_t)speed, read};
    s_ncycles++;
}

/* The S-CPU cycle that starts `off` clocks into the instruction begun at `i0`, for the SA-1's
 * memory conflicts: `sync` is where it reaches the bus (a read's first part, a write's or an
 * internal cycle's end); a DRAM refresh that falls before that runs before the cycle (logged
 * once). An internal cycle keeps the address of the access before it on the bus. */
static uint32_t s_sa1_bus_adr;
/* Part 2 of the S-CPU block merge on SA-1 boards: after a raise inside a published block the per-instruction pass runs the instructions up to
 * the take edge, whose entries are in the log already (and their anticipated fetches): `left` of them are confirmed, not published again. */
static struct { unsigned left; } s_confirm;
/* the interpreter's collected cycles (see "The interpreter's instruction as one entry") */
static struct {
    bool on;             /* publish an interpreted instruction at its start (SA-1 board, accurate timing, pattern entries) */
    bool published;      /* the running instruction's entry is in the log; its cycles are checked against it as they are made */
    bool check_abort;    /* SNESRECOMP_INTERP_QUEUE_CHECK=1: a cycle that differs from its entry aborts */
    unsigned n, k;       /* cycles of the entry; cycles made so far */
    uint8_t len[SA1_PATTERN_MAX];
    uint32_t addr[SA1_PATTERN_MAX];
} s_ib;
static bool s_sa1_refresh_logged;   /* the running instruction's refresh point is passed (its cycles after it are 40 later) */
static uint32_t s_sa1_refresh_len;
static bool s_sa1_refresh_pending;
/* A halt (a general DMA, an HDMA) that starts after the running instruction's last cycle comes after
 * the opcode fetch that follows it, which the CPU clock charges after the halt (it is the next
 * instruction's first cycle). For the SA-1's log that fetch comes before the halt: the halts noted
 * while the instruction runs and in the walk at its end are kept (`s_sa1_halts`); when one starts at or
 * after the end of the instruction's own cycles, everything the CPU clock took beyond them (the halts,
 * the DRAM refreshes charged in them) is how far back the next instruction's first cycle moves
 * (`early_next`, valid only where the instruction ended, `early_at`). */
static uint64_t s_sa1_insn_i0, s_sa1_early_next, s_sa1_early_at;
/* An HDMA halt that cut the published instruction's tail (bridge_hdma_cut_tail): its last cycle, republished after the halt. */
static struct { bool on; uint64_t last; uint32_t len; } s_hdma_tail;
/* Clocks the running instruction's refresh stall logged so far has moved its later cycles by. */
uint32_t interp_bridge_sa1_log_shift(void) {
    return s_sa1_log && s_interp_bus_cpu && s_sa1_refresh_logged ? s_sa1_refresh_len : 0u;
}

/* ---- The instruction's entries for the cart's log, published in start order (designs/log-entry.md) ----
 * Every cycle of the running instruction is published when it is made (interpreted: as it runs; compiled: as each access of
 * the instruction's record is captured), so what the SA-1 is synced on is the same in both tiers and nothing published is ever
 * moved. A stretch that the beam walk finds after the instruction began (an HDMA request inside it, one raised inside an
 * interrupt entry) takes the bus where the published cycles end (bridge_hdma_edge, interp_bridge_halt_floor); a general DMA
 * starts after the instruction's last cycle and the opcode fetch that follows it (that predicted fetch is published first, as
 * the anticipated entry the DMA's stretches follow or cut). */
static bool s_ses_busy;          /* inside our own publishing: the cycle-log hook ignores it */
static bool s_ses_active;        /* an instruction is in flight (begun, not ended) */
static bool s_ses_next_known, s_ses_next_done, s_ses_more;   /* next pc known; the predicted fetch published early; own cycles follow the halt */
static uint32_t s_ses_next_pc;
static uint64_t s_ses_end;       /* end of the instruction's latest published cycle */
static uint64_t s_sa1_refresh_at;   /* where the pending refresh starts: the end of the cycle its point fell in */
static uint64_t s_ses_halts, s_ses_cut, s_ses_refresh_shared, s_ses_clamped;
/* The instruction's refresh stall: one refresh point is one entry. A general DMA publishes the refreshes its slots cross, the
 * ones the clock has not charged yet among them; the instruction that follows it meets the same point and its cycles lie
 * after it (the stall is theirs to wait out), but the entry is the DMA's. */
static void ses_publish_refresh(uint64_t at, uint32_t adr) {
    const Cart *c = g_snes->cart;
    if (c->logRefreshEnd > at && c->logRefreshStart < at + 40u) { s_ses_refresh_shared++; return; }
#if DESYNC_CHECK_BUILD   /* the refresh's scheduled clock: the refresh point at or before the cycle end it is published at */
    desync_halt_place_within(HALT_REFRESH, cpu_log_board_class(c), snes_refresh_point_of_cycle_end(g_snes, at), at, DESYNC_LONGEST_CYCLE);
#endif
    cpu_log_append(g_snes->cart, at, 40u, adr, SA1_CPU_CYCLE_REFRESH);
}
static void ses_publish_next(uint64_t at, uint32_t pc) {
    if (s_confirm.left) return;   /* its anticipated fetch is in the log (the published block) */
    s_ses_busy = true;
    cpu_log_append(g_snes->cart, at, bridge_region_speed(pc), pc, SA1_CPU_CYCLE_NEXT);
    s_ses_busy = false;
}
/* A halt of `length` clocks from `start` (HDMA, general DMA), noted before its stretches are published. */
static void ses_halt(uint64_t start, uint64_t length) {
    (void)length;
    if (!s_ses_active) return;
    if (s_sa1_refresh_pending) {
        /* the refresh before the halt, when the halt starts after it; a halt that starts inside it owns those clocks */
        if (start >= s_sa1_refresh_at + 40u) {
            s_ses_busy = true;
            ses_publish_refresh(s_sa1_refresh_at, s_ses_next_pc);
            s_ses_busy = false;
            if (s_sa1_refresh_at + 40u > s_ses_end) s_ses_end = s_sa1_refresh_at + 40u;   /* the fetch follows the stall */
        }
        s_sa1_refresh_pending = false;
    }
    if (s_ses_next_known && !s_ses_next_done && !s_ses_more && start > s_ses_end) {
        ses_publish_next(s_ses_end, s_ses_next_pc);   /* the fetch comes before a halt that starts after it */
        s_ses_next_done = true;
    }
    s_ses_halts++;
}
/* Where the instruction being walked began: the earliest start a halt noted in its walk can have in the SA-1's log. */
uint64_t interp_bridge_halt_floor(void) {
    if (!s_sa1_log || !s_ses_active) return 0u;
    return s_ses_end > s_sa1_insn_i0 ? s_ses_end : s_sa1_insn_i0;   /* past its cycles already published (a cart access synced the SA-1) */
}
/* Every halt (HDMA, general DMA) noted since the last interpreted instruction began, for the start of
 * that instruction's last bus cycle (interp_bridge_last_cycle_start). More than 4 and the answer is off. */
static struct { uint64_t start, length; } s_halts[4];
static unsigned s_halt_n;
void interp_bridge_note_halt(uint64_t start, uint64_t length) {
    if (!length) return;
    if (s_halt_n < 4) { s_halts[s_halt_n].start = start; s_halts[s_halt_n].length = length; }
    s_halt_n++;
    if (s_sa1_log) ses_halt(start, length);
}
/* The S-CPU cycle that starts `off` clocks into the instruction begun at `i0`, as the SA-1's log
 * gets it. A DRAM refresh comes at the end of the cycle the refresh point falls in, between that cycle
 * and the next (the MiSTer core's CPU.vhd latches REFRESHED at the cycle's last clock and holds the
 * CPU there, with the next cycle's address on the bus, while the refresh runs). bsnes starts it where
 * the point falls instead, in the middle of a read (after its first part, CPU::step); the speed-test
 * rows follow the FPGA core's boundary, so the refresh is logged between the two cycles, with the
 * address of the one that follows (the next instruction's opcode fetch where it is the last cycle:
 * logged at the instruction's end, before the predicted fetch). The cycles after it are 40 clocks
 * later. `pending`: the refresh point fell in the cycle just logged and the refresh is not logged yet. */
/* Begin an instruction's SA-1 logging: no halts noted, no refresh yet, its first cycle at `i0`. */
static inline void bridge_sa1_insn_begin(uint64_t i0) {
    s_ib.published = false;
    s_ses_active = true;
    s_hdma_tail.on = false;
    s_ses_next_known = s_ses_next_done = s_ses_more = false;
    s_ses_end = 0;
    s_sa1_refresh_pending = false;
    s_sa1_refresh_logged = false;
    s_sa1_insn_i0 = i0;
    /* Halts (HDMA between two instructions, a general DMA's holds) were logged after the fetch the last instruction predicted: the
     * fetch is in the log before them and this instruction's clock starts after them, as when they came inside the last instruction
     * (bridge_sa1_insn_end): the first cycle moves back to that entry. */
    if (!s_sa1_early_next && g_snes && g_snes->cart && g_snes->cart->logPred && g_snes->cart->logPredStart < i0 &&
        g_snes->cart->logLastStart > g_snes->cart->logPredStart) {
        s_sa1_early_next = i0 - g_snes->cart->logPredStart;
        s_sa1_early_at = i0;
    }
}

/* Log one cycle of the instruction begun at `i0`, `off` clocks into it (the clocks of the cycles and
 * internal cycles before it, not counting a refresh stall), `length` clocks long, on the bus address
 * `adr` (has_adr false: an internal cycle, which keeps the previous cycle's address). Cycles of one
 * instruction go in order with the same `i0`; the caller ends the instruction with
 * bridge_sa1_insn_end. Uses no interpreter globals but the SA-1 log state above, so a compiled
 * instruction's expanded cycles can go through it too. */
__attribute__((noinline))
static void bridge_sa1_publish_cycle(uint64_t i0, uint32_t off, unsigned length, bool has_adr, uint32_t adr) {
    uint64_t point = UINT64_MAX;                             /* the refresh point, in clocks from i0 */
    if (snes_refresh_at_beam()) { const uint64_t p = snes_next_refresh(g_snes, i0 - 1u); point = p >= i0 ? p - i0 : 0; }
    if (!off && s_sa1_early_next) {
        /* the first cycle after a general DMA ran before it */
        /* only where the cycle is the fetch that was predicted: after a wrong prediction (the next instruction is not the one
         * after the last) the cycle is the instruction's own and comes at the clock, after the halts */
        const Cart *const pc = g_snes ? g_snes->cart : NULL;
        if (s_sa1_early_at == i0 && (!pc || !pc->logPred || (has_adr && (adr & 0xffffffu) == pc->logPredAddress && length == pc->logPredLength)))
            i0 -= s_sa1_early_next;
        s_sa1_early_next = 0;
    }
    const bool logged = s_sa1_refresh_logged;
    if (has_adr) s_sa1_bus_adr = adr;
    if (s_sa1_refresh_pending) {
        s_sa1_refresh_pending = false;
        ses_publish_refresh(i0 + off, s_sa1_bus_adr);
    }
    cpu_log_append(g_snes->cart, i0 + off + (logged ? 40u : 0u), length, s_sa1_bus_adr, SA1_CPU_CYCLE_BUS);
    s_ses_end = i0 + off + (logged ? 40u : 0u) + length;
    if (!logged && point <= off + length) {
        s_sa1_refresh_logged = true;
        s_sa1_refresh_len = 40u;
        s_sa1_refresh_pending = true;
        s_sa1_refresh_at = s_ses_end;
    }
}
/* A cycle of the running instruction, published as it is made. */
static void bridge_sa1_note_cycle(uint64_t i0, uint32_t off, unsigned length, bool has_adr, uint32_t adr) {
    bridge_sa1_publish_cycle(i0, off, length, has_adr, adr);
}

/* ---- The interpreter's instruction on the queue (designs/interpreter-queue.md) ----
 * An interpreted instruction is published at its START, as ONE pattern entry (the entry compiled code publishes) with its
 * whole cycle list and so its end: the SA-1's log leads the S-CPU's clock through the instruction. The cycles come from a
 * timing-only replay of the instruction on a scratch copy of the interpreter (bridge_replay_*: ROM and WRAM are peeked, writes go
 * nowhere), which is the model's own decode, not a second one. As the real instruction then runs, each cycle it makes is
 * checked against the entry and nothing is published for it. An instruction the entry cannot stand for goes the per-cycle way,
 * as before: an interrupt, wait or stop to take, more cycles than an entry holds, a byte the replay could not peek (I/O,
 * cartridge RAM), a DRAM refresh point inside it, the first cycle moved up behind a general DMA.
 * SNESRECOMP_SA1_INTERP_PATTERN=0: every cycle is its own entry (the former behavior). */
static bool bridge_code_byte(uint32_t adr, uint8_t *out);
static unsigned long long s_ib_entries, s_ib_cycles, s_ib_fallback[8], s_ib_mismatch;
static void bridge_ib_mismatch(unsigned k, unsigned length, bool has_adr, uint32_t adr) {
    s_ib_mismatch++;
    desync_note(DESYNC_QUEUE_MISMATCH);
    if (s_ib.check_abort && (!desync_audit() || desync_audit_report(DESYNC_QUEUE_MISMATCH))) {
        FILE *out = desync_audit() ? desync_audit_file() : stderr;
        fprintf(out, "INTERP_QUEUE mismatch: cycle %u of %u: made len %u adr %s%06X, entry len %u adr %06X\n", k, s_ib.n, length,
                has_adr ? "" : "(internal) ", (unsigned)adr, k < s_ib.n ? (unsigned)s_ib.len[k] : 0u, k < s_ib.n ? (unsigned)s_ib.addr[k] : 0u);
        extern uint32_t g_interp816_cur_pc;
        fprintf(out, "  pc %06X entry:", (unsigned)g_interp816_cur_pc);
        for (unsigned i = 0; i < s_ib.n; i++) fprintf(out, " %u@%06X", (unsigned)s_ib.len[i], (unsigned)s_ib.addr[i]);
        fprintf(out, "\n  bytes:");
        for (unsigned i = 0; i < 4; i++) { uint8_t b = 0; const bool ok = bridge_code_byte(g_interp816_cur_pc + i, &b); fprintf(out, " %s%02X", ok ? "" : "?", b); }
        fprintf(out, "\n");
        if (desync_audit()) { if (rtl_timing_audit_context) rtl_timing_audit_context(out, "queue_mismatch"); return; }
        abort();
    }
}
/* The interpreter's cycle: `off` is the bus and internal cycles so far, `i0` the CPU clock at the start. */
static inline void bridge_note_sa1_cycle(unsigned length, bool read, bool has_adr, uint32_t adr) {
    (void)read;
    if (__builtin_expect(s_cio_quiet, 0)) return;
    if (__builtin_expect(s_ib.published, 1)) {   /* in the log already: the cycle is checked against the entry */
        const unsigned k = s_ib.k++;
        if (has_adr) s_sa1_bus_adr = adr;
        if (k >= s_ib.n || s_ib.len[k] != length || (has_adr ? (adr & 0xffffffu) != s_ib.addr[k] : s_sa1_bus_adr != s_ib.addr[k]))
            bridge_ib_mismatch(k, length, has_adr, adr);
        return;
    }
    bridge_sa1_note_cycle(s_interp_bus_cpu->master_cycles,
                          (uint32_t)(s_interp_bus_master + s_interp_idle_master), length, has_adr, adr);
}

/* End the instruction begun at the `i0` given to bridge_sa1_insn_begin once its cycles are logged:
 * `own_clocks` is their total length (not counting a refresh stall), `end` the CPU clock after the
 * instruction and the refresh charged with it, `next_pc` where the next instruction starts. Logs the
 * refresh that fell in the last cycle, notes where a halt after the instruction puts the next fetch,
 * and logs that predicted fetch (NEXT). Call after the halts noted during the instruction and in the
 * beam walk at its end (interp_bridge_note_halt), before the SA-1 is synced to `end`. */
static void bridge_sa1_insn_end(uint64_t own_clocks, uint64_t end, uint32_t next_pc) {
    if (s_ib.published) { if (s_ib.k != s_ib.n) bridge_ib_mismatch(s_ib.k, 0, false, 0); s_ib.published = false; }
    s_sa1_early_next = 0;
    if (s_sa1_refresh_pending) {
        /* the point fell in the last cycle: the refresh comes before the next fetch (a halt that started before its end
         * owned those clocks and dropped it, ses_halt) */
        s_sa1_refresh_pending = false;
        s_ses_busy = true;
        ses_publish_refresh(s_sa1_insn_i0 + own_clocks, next_pc);
        s_ses_busy = false;
    }
    if (s_ses_next_done) {
        /* published before a halt: where the instruction's own cycles end; the CPU clock took more (the halts, and the DRAM
         * refreshes charged in them): how far back the next instruction's first cycle moves */
        if (end > s_ses_end) { s_sa1_early_next = end - s_ses_end; s_sa1_early_at = end; }
    } else {
        ses_publish_next(end, next_pc);
    }
    s_ses_active = false;
    s_ses_next_done = false;
    if (s_confirm.left) s_confirm.left--;
#if CPU_LOG_CHECK   /* per interpreted instruction: counted in check builds only (a release build pays nothing) */
    if (g_snes && g_snes->cart) {   /* the clock never runs ahead of the log at an instruction boundary (cpu_log_check_clock's rule) */
        const uint64_t frontier = cpu_log_frontier(g_snes->cart);
        if (__builtin_expect(frontier && end > frontier, 0)) {
            desync_note(DESYNC_LOG_AHEAD);
            if (cpu_log_check_clock) cpu_log_check_clock(g_snes->cart, end, 0);
        }
    }
#endif
}

static void bridge_timing_bus(uint32_t adr, bool read) {
    if (!s_interp_bus_timing_active) return;
    s_interp_bus_cycles++;
    const unsigned speed = bridge_region_speed(adr);
    if (__builtin_expect(s_sa1_log, 0)) bridge_note_sa1_cycle(speed, read, true, adr);
    s_interp_bus_master+=speed;
    bridge_note_cycle(speed, read);
}

/* Where in the running instruction an I/O access samples or lands: master
 * clocks from the instruction's start to 2 clocks into the access's own bus
 * cycle (MesenCE's sample point), for the low and high byte of the access the
 * interpreter is making. Valid while s_interp_bus_timing_active. */
static uint16_t s_access_adr;
static bool s_access_word;
static uint32_t s_access_lead_lo, s_access_lead_hi;
/* Internal cycles of the running instruction so far (6 master clocks each,
 * reported in bus order by interp816), and how many of them preceded the
 * access noted last; whether that access was a claimed word. The access leads
 * above count bus transfers only; the DMA edge below needs the whole time. */
static uint32_t s_access_idle;
static uint32_t s_access_speed_lo, s_access_speed_hi;
/* The interpreter context whose instruction is running (for the next PC). */
static const Interp816 *s_interp_running;
static void bridge_idle(void *mem) {
    (void)mem;
    if (!s_interp_bus_timing_active) return;
    if (__builtin_expect(s_sa1_log, 0)) bridge_note_sa1_cycle(6u, false, false, 0);
    s_interp_idle_master += 6u;
    bridge_note_cycle(6u, false);
}
static void bridge_note_access(uint32_t adrl, int word) {
    if (!s_interp_bus_timing_active) { s_access_adr = 0; return; }
    const unsigned sl = bridge_region_speed(adrl);
    const unsigned sh = word ? bridge_region_speed(adrl + 1) : 0;
    s_access_adr = (uint16_t)adrl;
    s_access_word = word != 0;
    s_access_lead_lo = (uint32_t)(s_interp_bus_master - sl - sh + 2);
    s_access_lead_hi = s_access_lead_lo + sl;
    s_access_idle = s_interp_idle_master;
    s_access_speed_lo = sl;
    s_access_speed_hi = sh;
}
/* The ROM byte a Super FX board maps at `bank`:`a` for the S-CPU (cart_read's ROM view: LoROM below $40, linear
 * from $40), without the access and without the bus ownership override: cart_getRomPtr has no Super FX case and
 * answers NULL for every address, which made the replay of a compiled instruction read zeros (a BRK) and refuse to
 * place an HDMA or IRQ inside it. NULL for the GSU registers and the Game Pak RAM views. */
static const uint8_t *bridge_superfx_code_ptr(const Cart *cart, uint8_t bank, uint16_t a) {
    if (!cart->rom || !cart->romSize) return NULL;
    const bool system = bank < 0x40 || (bank >= 0x80 && bank < 0xc0);
    if (system && a >= 0x3000 && a <= 0x32ff) return NULL;
    if (bank == 0x70 || bank == 0x71 || bank == 0xf0 || bank == 0xf1) return NULL;
    if (cart_is_superfx_ram_window(cart, bank, a)) return NULL;
    if (a < 0x8000 && (bank & 0x7f) < 0x40) return NULL;
    const uint8_t b = bank & 0x7f;
    const uint32_t off = b < 0x40 ? ((uint32_t)b << 15) | (a & 0x7fffu) : ((uint32_t)(b - 0x40) << 16) | a;
    return &cart->rom[off % cart->romSize];
}
/* An instruction byte for timing only: ROM or WRAM, read without a bus
 * access. False elsewhere (I/O, cartridge RAM), where the bytes are not
 * needed to be known exactly. */
static bool bridge_code_byte(uint32_t adr, uint8_t *out) {
    const uint8_t bank = (uint8_t)(adr >> 16);
    const uint16_t a = (uint16_t)adr;
    if (!g_snes) return false;
    if (!g_snes->ram && (bank == 0x7e || bank == 0x7f || a < 0x2000)) return false;
    if (bank == 0x7e || bank == 0x7f) { *out = g_snes->ram[((uint32_t)(bank & 1) << 16) | a]; return true; }
    if ((bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) && a < 0x2000) { *out = g_snes->ram[a]; return true; }
    const uint8_t *rom = g_snes->cart ? cart_getRomPtr(g_snes->cart, bank, a) : NULL;
    if (!rom && g_snes->cart && g_snes->cart->type == CART_SUPERFX) rom = bridge_superfx_code_ptr(g_snes->cart, bank, a);
    if (!rom) return false;
    *out = *rom;
    return true;
}
/* The 65816's one-byte instructions: their second cycle is internal (the
 * implied operations, pushes, pulls and returns); every other instruction's
 * is the fetch of its first operand byte. */
static bool bridge_one_byte_opcode(uint8_t op) {
    const uint8_t lo = op & 0x0f;
    return lo == 0x08 || lo == 0x0a || lo == 0x0b || op == 0x40 || op == 0x60;
}
/* The speed of the second cycle of the instruction at `pc`. */
static unsigned bridge_second_cycle_speed(uint32_t pc) {
    uint8_t op;
    const bool one_byte = bridge_code_byte(pc, &op) && bridge_one_byte_opcode(op);
    return one_byte ? 6u : bridge_region_speed((pc & 0xff0000u) | (uint16_t)(pc + 1u));
}
/* g_snes_dma_edge_hook: where the $420B write the running instruction makes
 * falls in its bus cycles, and the two cycles after it. A store's write is its
 * last cycle, except the low byte of a word store, whose high byte follows;
 * then comes the next instruction: its opcode fetch, and its operand fetch or,
 * for a one-byte instruction, an internal cycle (6 clocks). */
static bool bridge_dma_edge(uint16_t adr, SnesDmaEdge *edge) {
    if (!s_interp_bus_timing_active || !s_access_adr || (!s_interp_running && !s_cio_quiet)) return false;
    uint32_t after[3];
    unsigned n = 0;
    if (adr == s_access_adr) {
        edge->write_end = s_access_lead_lo - 2u + s_access_speed_lo + s_access_idle;
        if (s_access_speed_hi) after[n++] = s_access_speed_hi;
    } else if (s_access_speed_hi && adr == (uint16_t)(s_access_adr + 1)) {
        edge->write_end = s_access_lead_hi - 2u + s_access_speed_hi + s_access_idle;
    } else {
        return false;
    }
    /* where the next instruction starts: the interpreter's pc after the write; a compiled-I/O instruction falls through */
    const uint32_t pc = s_interp_running ? ((uint32_t)s_interp_running->k << 16) | s_interp_running->pc : s_cio_next_pc;
    if (s_sa1_log) { s_ses_next_pc = pc; s_ses_next_known = true; s_ses_more = s_access_speed_hi && adr == s_access_adr; }
    after[n++] = bridge_region_speed(pc);
    if (n < 2) after[n++] = bridge_second_cycle_speed(pc);
    edge->next = after[0];
    edge->preempted = after[1];
    return true;
}

/* The instruction that ran last, for the beam walk that follows it: its start
 * clock, its cycles and the next PC. Valid from its end until the next
 * instruction starts, and only when every cycle was reported in order. */
static struct {
    bool valid;
    uint64_t start;
    uint32_t next_pc;
    unsigned n;
    BridgeCycle cycles[kBridgeCycleMax];
} s_last_insn;

/* The clock of a step boundary `offset` clocks into the instruction that
 * started at `i0`, after the refresh stall a check there starts (once). */
static uint64_t bridge_step_clock(uint64_t i0, uint32_t offset, uint64_t refresh, uint64_t *shift) {
    uint64_t at = i0 + offset + *shift;
    if (!*shift && refresh <= at) { *shift = 40u; at += 40u; }
    return at;
}

/* Where a line's HDMA requested at `trigger` takes the bus, inside the
 * instruction that started at `i0` with these cycles and continues at
 * `next_pc`. bsnes checks the request after each step: a write's or internal
 * cycle's end, and 4 clocks before and at a read's end; a DRAM refresh point
 * reached at such a check stalls 40 clocks first. The request is seen by the
 * next bus cycle, which runs whole; the HDMA takes the bus at its end, before
 * the cycle after it (either may be the next instruction's opcode fetch or its
 * second cycle). The one rule for interpreted and compiled instructions. */
static bool bridge_hdma_place(uint64_t i0, const BridgeCycle *cycles, unsigned n,
                              uint32_t next_pc, uint64_t trigger,
                              uint64_t *start, uint32_t *preempted) {
    if (!n || trigger <= i0) return false;
    const uint64_t refresh = snes_refresh_at_beam() ? snes_next_refresh(g_snes, i0 - 1u) : UINT64_MAX;
    uint64_t shift = 0;
    unsigned seen = n;  /* the cycle whose check sees the request */
    for (unsigned j = 0; j < n && seen == n; j++) {
        const BridgeCycle *c = &cycles[j];
        if (c->read && c->speed > 4u && bridge_step_clock(i0, c->end - 4u, refresh, &shift) >= trigger) seen = j;
        else if (bridge_step_clock(i0, c->end, refresh, &shift) >= trigger) seen = j;
    }
    if (seen == n) return false;  /* after this instruction: not ours to place */
    /* The cycles after the one that saw it: the rest of this instruction, then
     * the next instruction's opcode fetch and second cycle. */
    const uint32_t pc = next_pc;
    const unsigned next_fetch = bridge_region_speed(pc);
    uint64_t end = i0 + cycles[n - 1].end + shift;
    if (seen + 1u < n) end = bridge_step_clock(i0, cycles[seen + 1u].end, refresh, &shift);
    else { const uint64_t e = end + next_fetch; end = !shift && refresh <= e ? e + 40u : e; }
    *start = end;
    *preempted = seen + 2u < n ? cycles[seen + 2u].speed
               : seen + 2u == n ? next_fetch : bridge_second_cycle_speed(pc);
    return true;
}

/* The compiled (region-paced) instruction that started last, as
 * cpu_aot_insn_begin reports it: where it is, its start clock and the CPU it
 * runs on. Set (`cpu` non-null) while it is the latest instruction: an
 * interpreted step clears it, and it supersedes the interpreter's s_last_insn.
 * Every compiled instruction pays these three stores; the beam walk that
 * places an event in it rebuilds its cycles (bridge_aot_cycles). */
static struct {
    uint32_t pc24;
    uint64_t start;
    const CpuState *cpu;
    /* The instruction's access record (aot_cycle_shapes.h), captured by the paced helpers through
     * g_cpu_aot_note_hook only while a check wants it (bridge_aot_capture_install); `live` from its
     * cpu_aot_insn_begin until it is expanded at the next boundary or dropped. */
    bool live;
    AotRecord rec;
} s_aot_insn;
/* The latest instruction ended in compiled I/O (interp_bridge_io_end): its cycles are s_last_insn's record, as an interpreted step leaves
 * them, so the beam walk places an event in it as it does an interpreted instruction; the next instruction of either kind clears this. */
static bool s_cio_last;
/* The merged block that began last (cpu_aot_blk_enter): its cycles in bus order, as an instruction's replay has them, so a halt that
 * falls inside it is placed where the same instructions published one by one place it. Valid while the block is the latest
 * instruction (s_aot_insn.start is its start); the next instruction or block begin moves that. */
enum { kBlkCyclesMax = 96 };
static struct { bool on, plain; uint64_t start, last_start; uint32_t pc24, next_pc, total; unsigned n; BridgeCycle cycles[kBlkCyclesMax]; } s_blk_hdma;

static void sync_cpu_to_interp(const CpuState *c, Interp816 *in);

/* A timing-only bus for replaying a compiled instruction through interp816:
 * reads peek ROM and WRAM (an operand, a pointer, a return address) without a
 * device access, writes go nowhere; every cycle is recorded as the
 * interpreted path records it (bridge_timing_bus, bridge_idle). */
typedef struct { BridgeCycle cycles[kBridgeCycleMax]; uint32_t addr[kBridgeCycleMax]; unsigned n; uint32_t clock; } BridgeReplay;
/* `adr` is the cycle's bus address; an internal cycle (no address) takes the previous one's, as the record's expansion does. */
static void bridge_replay_cycle(BridgeReplay *r, unsigned speed, bool read, bool has_adr, uint32_t adr) {
    r->clock += speed;
    if (r->n < kBridgeCycleMax) {
        r->cycles[r->n] = (BridgeCycle){(uint16_t)r->clock, (uint8_t)speed, read};
        r->addr[r->n] = has_adr ? adr : r->n ? r->addr[r->n - 1] : 0;
    }
    r->n++;
}
static bool s_replay_bad;   /* a replay read could not peek its byte: its cycles are not known to be the real ones */
static bool s_replay_unk;   /* a data read of a register or shared RAM (value not peeked) came; a read after it that is peeked is a pointer's target */
/* A read whose value the replay does not know and needs not: the registers, I-RAM and BW-RAM windows (a loaded value decides no
 * cycle, only a pointer would, and a pointer read from there is taken as bad when the pointer is then followed). */
static bool bridge_replay_unknown_ok(uint32_t adr) {
    const uint8_t bank = (uint8_t)(adr >> 16), b7 = bank & 0x7f;
    const uint16_t a = (uint16_t)adr;
    if (b7 < 0x40) return a >= 0x2000 && a < 0x8000;
    return b7 >= 0x40 && b7 < 0x70;   /* BW-RAM banks */
}
static uint8_t bridge_replay_read(void *mem, uint32_t adr) {
    BridgeReplay *r = (BridgeReplay *)mem;
    const unsigned k = r->n;
    bridge_replay_cycle(r, bridge_region_speed(adr), true, true, adr);
    uint8_t v = 0;
    if (bridge_code_byte(adr, &v)) { if (s_replay_unk) s_replay_bad = true; return v; }
    if (k && bridge_replay_unknown_ok(adr)) { s_replay_unk = true; return 0; }
    s_replay_bad = true;
    return 0;
}
static void bridge_replay_write(void *mem, uint32_t adr, uint8_t val) {
    (void)val;
    bridge_replay_cycle((BridgeReplay *)mem, bridge_region_speed(adr), false, true, adr);
}
static void bridge_replay_idle(void *mem) { bridge_replay_cycle((BridgeReplay *)mem, 6u, false, false, 0); }

/* Run the instruction at pc24 once on a scratch interp816 with timing-only
 * handlers, from these registers and stack pointer. */
static void bridge_replay_once(const CpuState *c, uint32_t pc24, uint16_t sp,
                               BridgeReplay *r, Interp816 *in) {
    memset(in, 0, sizeof *in);
    memset(r, 0, sizeof *r);
    in->mem = r;
    in->read = bridge_replay_read;
    in->write = bridge_replay_write;
    in->idle = bridge_replay_idle;
    sync_cpu_to_interp(c, in);
    in->sp = sp;
    in->pc = (uint16_t)pc24; in->k = (uint8_t)(pc24 >> 16);
    in->brkHookEnabled = true;
    (void)interp816_replayOpcode(in);
}


/* The interpreted instruction about to run, published whole (see "The interpreter's instruction on the queue"). Called at its
 * start, after bridge_sa1_insn_begin; `in` holds the registers it starts with. Nothing is changed when it declines.
 * The cycles come from decode, not from running it: the instruction's shape (aot_cycle_shapes, the table compiled code uses:
 * opcode, E/M/X, the extras) and the addresses of its data and stack accesses from the registers and operand bytes
 * (interp816_decodeStart). */
static bool bridge_decode_peek(void *ctx, uint32_t adr, uint8_t *out) { (void)ctx; return bridge_code_byte(adr, out); }
enum { F_PENDING, F_EARLY, F_REPLAY, F_SIZE, F_REFRESH, F_NONE };   /* F_REPLAY: the decode declined (a byte it cannot peek, BRK/COP/WAI/STP) */
/* The instruction's shape expanded with its data and stack addresses, published as ONE pattern entry at its start (the interpreter's
 * decode and the code generator's emitted addresses, cpu_aot_pub, both end here). Nothing is changed when it declines. */
static void bridge_ib_publish(uint32_t pc24, const AotShape *sh, const AotAccess *data, const AotAccess *stack, AotBusCycle *keep) {
    AotBusCycle bc[AOT_SHAPE_MAX_CYCLES];
    const unsigned n = aot_shape_expand(sh, pc24, data, stack, bc);
    if (keep) memcpy(keep, bc, n * sizeof bc[0]);   /* a compiled instruction keeps the shape's cycles to check its record against */
    Sa1Pattern pat;
    pat.starts = 0;
    unsigned total = 0, mem = 0;
    uint32_t last = bc[0].addr & 0xffffffu;
    for (unsigned k = 0; k < n; k++) {
        if (bc[k].kind == AOT_CY_INTERNAL) s_ib.len[k] = 6u;
        else { s_ib.len[k] = (uint8_t)bridge_region_speed(bc[k].addr); last = bc[k].addr & 0xffffffu; mem = aot_lock_mem_class(last); }
        s_ib.addr[k] = bc[k].kind == AOT_CY_INTERNAL ? last : (bc[k].addr & 0xffffffu);
        pat.len[k] = s_ib.len[k];
        pat.mem[k] = (uint8_t)mem;
        total += pat.len[k];
    }
    const uint64_t i0 = s_sa1_insn_i0;
    if (snes_refresh_at_beam()) {
        const uint64_t p = snes_next_refresh(g_snes, i0 - 1u), point = p >= i0 ? p - i0 : 0;
        if (point <= total) { s_ib_fallback[F_REFRESH]++; return; }   /* a refresh stall falls in it: the per-cycle path places it */
    }
    pat.n = (uint8_t)n;
    pat.own = (uint16_t)total;
    pat.first_addr = s_ib.addr[0];
    pat.last_addr = last;
    pat.addr = s_ib.addr;
    s_ib.n = n; s_ib.k = 0;
    s_ses_busy = true;
    if (!s_confirm.left) cpu_log_append_pattern(g_snes->cart, i0, &pat);   /* a confirmed instruction is in the log already (block publish, cut after a raise) */
    s_ses_busy = false;
    s_ses_end = i0 + total;
    s_ib.published = true;
    s_ib_entries++; s_ib_cycles += n;
}

static void bridge_ib_predict(const Interp816 *in, AotBusCycle *keep) {
    s_ib.published = false;
    if (!s_ib.on || !s_sa1_log) return;
    if (in->irqWanted || in->nmiWanted || in->waiting || in->stopped) { s_ib_fallback[F_PENDING]++; return; }
    if (s_sa1_early_next) { s_ib_fallback[F_EARLY]++; return; }
    Interp816Decode d;
    uint8_t op;
    if (!interp816_decodeStart(in, bridge_decode_peek, NULL, &op, &d)) { s_ib_fallback[F_REPLAY]++; return; }
    const AotShape *sh = aot_cycle_shape(op, in->e, in->mf, in->xf, d.extras);
    if (!sh || sh->n_stack != d.n_stack || sh->n_data > INTERP816_DECODE_DATA || sh->n > SA1_PATTERN_MAX || sh->n > kBridgeCycleMax) {
        s_ib_fallback[F_SIZE]++; return;
    }
    AotAccess data[INTERP816_DECODE_DATA], stack[8];
    for (unsigned k = 0; k < INTERP816_DECODE_DATA; k++) { data[k].lo = d.data[k].lo; data[k].hi = d.data[k].hi; }
    for (unsigned k = 0; k < 8; k++) { stack[k].lo = d.stack[k].lo; stack[k].hi = d.stack[k].hi; }
    bridge_ib_publish(((uint32_t)in->k << 16) | in->pc, sh, data, stack, keep);
}

/* The cycles of the compiled instruction s_aot_insn names, in bus order, and
 * the PC after it, by running it again with the registers it left. What
 * decides an instruction's cycles (its index register, D, DB, the widths it
 * runs with, the flags a branch tests, a pointer it reads) is never changed by
 * that instruction itself: the instructions that change M, X or E (REP, SEP,
 * PLP, RTI, XCE) take the same cycles at any width. The stack pointer it
 * started with is the one it left less its own push or pull, which a first
 * run measures; a return then pulls its own return address. False unless the
 * replay accounts for exactly the clocks the compiled instruction charged up
 * to `now` (with the refresh stall a point inside it added), which also
 * rejects a walk in the middle of the instruction. */
static bool bridge_aot_replay(BridgeReplay *r, uint32_t *next_pc) {
    const CpuState *c = s_aot_insn.cpu;
    if (!c || !g_snes) return false;
    Interp816 in;
    bridge_replay_once(c, s_aot_insn.pc24, c->S, r, &in);
    const uint16_t moved = (uint16_t)(in.sp - c->S);
    if (moved) {
        uint16_t sp = (uint16_t)(c->S - moved);
        if (c->emulation) sp = (uint16_t)(0x100u | (sp & 0xffu));
        bridge_replay_once(c, s_aot_insn.pc24, sp, r, &in);
    }
    if (!r->n || r->n > kBridgeCycleMax) return false;
    *next_pc = ((uint32_t)in.k << 16) | in.pc;
    return true;
}
static bool bridge_aot_cycles(uint64_t now, BridgeReplay *r, uint32_t *next_pc) {
    const CpuState *c = s_aot_insn.cpu;
    if (!c || !g_snes || now <= s_aot_insn.start) return false;
    if (!bridge_aot_replay(r, next_pc)) return false;
    const uint64_t i0 = s_aot_insn.start, charged = now - i0;
    if (charged != r->clock) {
        const bool refresh = snes_refresh_at_beam() &&
            snes_next_refresh(g_snes, i0 - 1u) <= i0 + r->clock;
        if (!refresh || charged != r->clock + 40u) return false;
    }
    return true;
}

/* The compiled instruction's master clock, for the beam walk's request: the
 * clock the walk is taking the CPU to. */
static uint64_t bridge_aot_now(void) { return s_aot_insn.cpu->master_cycles; }

/* g_snes_hdma_edge_hook: a line's HDMA request at `trigger` inside the
 * instruction that just ran, interpreted (its recorded cycles) or compiled
 * (its replayed cycles). */
static bool bridge_hdma_place_published(uint64_t trigger, uint64_t *start, uint32_t *preempted);
/* A board whose chip syncs to an access's time and runs on none of the S-CPU's published cycles (Super FX, Cx4, DSP-1, S-DD1: no
 * SA-1) takes an HDMA request that falls inside the published instruction where hardware does, at the next bus cycle: the log is
 * cut back to that point (cpu_log_cut_to) and the instruction's last cycle is published again after the halt's own entries
 * (bridge_hdma_halt_done), later by the halt's length, so the frontier and the access time are where the clock puts them. The
 * cycles between are not kept by such a log (a frontier and an access time only), so nothing else is republished. */
extern void cpu_log_mark(const Cart *, CpuLogMark *) __attribute__((weak));
extern void cpu_log_cut_to(Cart *, const CpuLogMark *) __attribute__((weak));
static bool bridge_hdma_cut_tail(uint64_t at) {
    Cart *const cart = g_snes->cart;
    if (!cart || cart->sa1 || !cpu_log_mark || !cpu_log_cut_to || s_hdma_tail.on) return false;
    if (!cart->logCount || cart->logPred || cart->logEnd != s_ses_end || at < s_sa1_insn_i0 || at > cart->logLastStart) return false;
    CpuLogMark m;
    cpu_log_mark(cart, &m);
    s_hdma_tail.last = m.logLastStart;
    s_hdma_tail.len = (uint32_t)(m.logEnd - m.logLastStart);
    m.logLastStart = m.logEnd = m.frontier = at;
    if (m.logAccessStart > at) m.logAccessStart = at;
    cpu_log_cut_to(cart, &m);
    s_hdma_tail.on = true;
    return true;
}
/* The halt's entries are published: the instruction's last cycle follows them, `length` clocks later than it was published. */
void interp_bridge_halt_done(uint64_t length) {
    if (!s_hdma_tail.on) return;
    s_hdma_tail.on = false;
    s_ses_busy = true;
    cpu_log_append(g_snes->cart, s_hdma_tail.last + length, s_hdma_tail.len, s_sa1_bus_adr, SA1_CPU_CYCLE_BUS);
    s_ses_busy = false;
    s_ses_end += length;
}
static bool bridge_hdma_edge(uint64_t trigger, uint64_t *start, uint32_t *preempted) {
    if (!bridge_hdma_place_published(trigger, start, preempted)) return false;
    /* The SA-1 log has the instruction's cycles up to a cart access that synced the SA-1 in it (the presync hook): the SA-1 was
     * run on them, so the halt takes the bus where they end, not before them (nothing published is moved: the log is appended
     * in start order). Without such an access, the halt is where the cycles put it. */
    if (s_sa1_log && s_ses_active && s_ses_end && *start < s_ses_end && !bridge_hdma_cut_tail(*start)) { *start = s_ses_end; s_ses_clamped++; }
    return true;
}
static bool bridge_hdma_place_published(uint64_t trigger, uint64_t *start, uint32_t *preempted) {
    if (!g_snes) return false;
    if (s_aot_insn.cpu && !s_cio_last) {
        BridgeReplay r;
        uint32_t next_pc;
        if (s_blk_hdma.on && s_blk_hdma.pc24 == s_aot_insn.pc24 && (s_blk_hdma.plain ? s_blk_hdma.last_start : s_blk_hdma.start) == s_aot_insn.start) {
            /* a plain board's replay stands for the run only if it accounts for the clocks the run charged (a refresh stall inside added) */
            if (s_blk_hdma.plain) {
                const uint64_t charged = bridge_aot_now() - s_blk_hdma.start;
                const bool refresh = snes_refresh_at_beam() && snes_next_refresh(g_snes, s_blk_hdma.start - 1u) <= s_blk_hdma.start + s_blk_hdma.total;
                if (charged != s_blk_hdma.total && !(refresh && charged == s_blk_hdma.total + 40u)) return false;
            }
            return bridge_hdma_place(s_blk_hdma.start, s_blk_hdma.cycles, s_blk_hdma.n, s_blk_hdma.next_pc, trigger, start, preempted);
        }
        if (!bridge_aot_cycles(bridge_aot_now(), &r, &next_pc)) return false;
        return bridge_hdma_place(s_aot_insn.start, r.cycles, r.n, next_pc, trigger, start, preempted);
    }
    if (!s_last_insn.valid) return false;
    return bridge_hdma_place(s_last_insn.start, s_last_insn.cycles, s_last_insn.n,
                             s_last_insn.next_pc, trigger, start, preempted);
}
/* Where the last bus cycle of the instruction that just ran really started: its place in the
 * instruction (the end of the cycle less its length), after a DRAM refresh the instruction stalled for
 * before it, and after every halt that began at or before it. A halt that began after it (a general DMA
 * the instruction's write started, an HDMA or a refresh between the last cycle and the next instruction)
 * is not in it. Works for every cart (it reads the instruction's cycles, not the SA-1's log).
 *
 * A compiled instruction kept no cycles: they are rebuilt by the replay (bridge_aot_cycles) from the
 * clock the instruction itself took (the CPU clock less the halts charged after it), and only when the
 * IRQ decision can depend on it: the CPU sees the line (the match + SNES_IRQ_SEEN_DELAY) after the
 * instruction began and by its end. Before that its last cycle starts after the line whatever the halts
 * were; after it, before the line. False for a compiled instruction outside that window or whose replay
 * does not account for its clocks, where the caller's rule (end less DMA less last cycle) stands, and
 * for an interpreted one whose cycles were not all reported, and when more halts than are kept. */
bool interp_bridge_last_cycle_start(uint64_t *start) {
    if (!g_snes || s_halt_n > 4) return false;
    BridgeReplay r;
    const BridgeCycle *cycles;
    unsigned n;
    uint64_t i0;
    if (s_aot_insn.cpu && !s_cio_last) {
        const uint64_t seen = g_snes->irqMatchMaster + SNES_IRQ_SEEN_DELAY;
        uint64_t halted = 0;
        for (unsigned h = 0; h < s_halt_n; h++) halted += s_halts[h].length;
        const uint64_t end = s_aot_insn.cpu->master_cycles;
        if (!g_snes->irqMatchMaster || seen <= s_aot_insn.start || seen > end || end < halted) return false;
        uint32_t next_pc;
        if (!bridge_aot_cycles(end - halted, &r, &next_pc)) return false;
        cycles = r.cycles; n = r.n; i0 = s_aot_insn.start;
    } else {
        if (!s_last_insn.valid || !s_last_insn.n) return false;
        cycles = s_last_insn.cycles; n = s_last_insn.n; i0 = s_last_insn.start;
    }
    const BridgeCycle *c = &cycles[n - 1];
    const uint64_t refresh = snes_refresh_at_beam() ? snes_next_refresh(g_snes, i0 - 1u) : UINT64_MAX;
    uint64_t shift = 0;
    uint64_t t = bridge_step_clock(i0, (uint32_t)(c->end - c->speed), refresh, &shift);
    for (unsigned h = 0; h < s_halt_n; h++)
        if (s_halts[h].start <= t) t += s_halts[h].length;
    *start = t;
    return true;
}
uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback) {
    if (!s_interp_bus_timing_active || !s_access_adr) return fallback;
    if (adr == s_access_adr) return s_access_lead_lo;
    if (adr == (uint16_t)(s_access_adr + 1)) return s_access_lead_hi;
    return fallback;
}

/* The index (bridge_note_cycle's count) of the bus cycle of the register access at `adr` the interpreter is making,
 * or `fallback` when its cycle is not known (compiled code, a DMA). */
uint64_t interp_bridge_access_cycle(uint16_t adr, uint64_t fallback) {
    if (!s_interp_bus_timing_active || !s_access_adr) return fallback;
    if (adr == s_access_adr) return s_cpu_cycle_index - (s_access_word ? 1u : 0u);
    if (s_access_word && adr == (uint16_t)(s_access_adr + 1)) return s_cpu_cycle_index;
    return fallback;
}

/* interp_bridge_set_idle_poll: the opcodes declared as a pure interrupt
 * wait's poll, and whether the one executing now is one of them. Host
 * configuration, not guest state: it lasts until cleared and is not saved. */
enum { kInterpIdlePollSlots = 8 };
static uint32_t s_idle_poll_pcs[kInterpIdlePollSlots];
static int s_idle_poll_count;
static int s_idle_poll_now;

/* Execution accounting (see InterpExecutionShare). Cycles charged to
 * g_cpu.cycles without running an opcode: replayed idle polls and the
 * hand-synthesized wait loop below. They are neither interpreted nor compiled. */
static uint64_t s_scpu_replayed_cycles;
static uint64_t s_native_resumes;
#define BRIDGE_CHARGE_REPLAYED(cpu_, n_) do { \
        (cpu_)->cycles += (n_); s_scpu_replayed_cycles += (n_); if (g_rp_on) rp_replayed(n_); } while (0)

bool interp_bridge_set_idle_poll(uint32_t pc24) {
    const uint32_t key = pc24 & 0x7FFFFFu;
    for (int i = 0; i < s_idle_poll_count; i++)
        if (s_idle_poll_pcs[i] == key) return true;
    if (s_idle_poll_count >= kInterpIdlePollSlots) return false;
    s_idle_poll_pcs[s_idle_poll_count++] = key;
    return true;
}

void interp_bridge_clear_idle_polls(void) {
    s_idle_poll_count = 0;
    s_idle_poll_now = 0;
}

static int bridge_is_idle_poll(uint32_t pc24) {
    const uint32_t key = pc24 & 0x7FFFFFu;
    for (int i = 0; i < s_idle_poll_count; i++)
        if (s_idle_poll_pcs[i] == key) return 1;
    return 0;
}

/* Can a stable cycle of `period` steps be replayed to the master deadline
 * without skipping an event the interpreted run would meet? Under a deadline
 * the bridge samples one kind of event between instructions: an IRQ. The
 * replay syncs the beam only at APU flushes and at the end, so no IRQ may be
 * able to fire: either I is set (stable across the cycle), or no H/V timer
 * is armed. A cart whose coprocessors may change what the S-CPU reads or
 * raise an IRQ before the replay ends (cart_coproc_quiet_until) is not
 * replayed, and neither is a frame whose HDMA writes the WRAM data
 * port: that is the one device that can change the polled byte without the
 * CPU, and interpreted, the poll would see it. */
static int bridge_idle_replay_allowed(const Interp816 *in, long period,
                                      uint64_t now, uint64_t deadline) {
    if (period <= 0 || period > 32 || !g_snes)
        return 0;
    if (!in->i && (g_snes->hIrqEnabled || g_snes->vIrqEnabled)) return 0;
    /* The coprocessors must stay quiet (cart_coproc_quiet_until) to the end of
     * the replay: it is not resumable part-way, so a quiet limit short of the
     * deadline refuses it and the interpreter goes on stepping. */
    if (g_snes->cart && cart_coproc_quiet_until(g_snes->cart, now) < deadline)
        return 0;
    if (g_snes->dma) {
        for (int c = 0; c < 8; c++) {
            const DmaChannel *ch = &g_snes->dma->channel[c];
            if (ch->hdmaActive && !ch->terminated &&
                ch->bAdr >= 0x7D && ch->bAdr <= 0x83)
                return 0;
        }
    }
    return 1;
}

static int bridge_continuous_read(uint32_t adr) {
#if SNESRECOMP_BUS_CLASS_TABLE
    return cart_bus_continuous(g_snes ? g_snes->cart : NULL, (uint8_t)(adr >> 16), (uint16_t)adr);
#endif
    uint8_t bank=(uint8_t)(adr>>16); uint16_t a=(uint16_t)adr;
    if (!(bank<=0x3f || (bank>=0x80 && bank<=0xbf))) {
        /* Banks $C0-$FF in S-DD1 carts: the MMC window returns data that
         * changes as the decompression engine advances its source pointer.
         * Marking these as dynamic prevents the quiescent detector from
         * mistaking the S-DD1 decompression inner loop for a stable spin. */
        if (g_snes && g_snes->cart && g_snes->cart->type == CART_SDD1)
            return 1;
        return 0;
    }
    /* Devices in these windows advance from CPU/master time or from the read
     * protocol itself. Repeating CPU registers around such a read is not a
     * quiescent interrupt wait: keep executing so the device can answer. */
    /* Zero-page and direct-page reads are used by S-DD1 decompression
     * loops and other game logic that must not be mistaken for quiescent
     * polling.  Mark them dynamic so the epoch advances. */
    if (a < 0x2000) return 1;
    if (a>=0x2134 && a<0x2180) return 1;       /* PPU counters + APU ports */
    if (a>=0x3000 && a<0x3300) return 1;       /* GSU registers/cache */
    if (a==0x4016 || a==0x4017 || a==0x4212) return 1;
    return 0;
}

/* Can the byte at `adr` change while the CPU does nothing but read? WRAM
 * (banks $7E/$7F and the low-8K mirror) and ROM cannot: only a CPU write, an
 * interrupt handler or DMA moves them. Everything else -- MMIO, expansion,
 * cartridge RAM (which SA-1 / Super FX share), coprocessor windows, the S-DD1
 * decompression window -- is volatile. */
static int bridge_read_is_stable(uint32_t adr) {
    const uint8_t bank = (uint8_t)(adr >> 16);
    const uint16_t a = (uint16_t)adr;
    if (bank == 0x7E || bank == 0x7F) return 1;
#if SNESRECOMP_BUS_CLASS_TABLE
    {
        const unsigned cls = cart_bus_class(bank, a);
        if (cls & BUS_LOWWRAM) return 1;
        if (cls & BUS_SYSIO) return 0;
    }
#else
    const int system = bank < 0x40 || (bank >= 0x80 && bank < 0xC0);
    if (system && a < 0x2000) return 1;
    if (system && a < 0x8000) return 0;
#endif
    if (!g_snes || !g_snes->cart) return 0;
    if (g_snes->cart->type == CART_SDD1 && bank >= 0xC0) return 0;
    return cart_getRomPtr(g_snes->cart, bank, a) != NULL;
}

#ifndef SNESRECOMP_INTERP_FUSED_ROM_READ
#define SNESRECOMP_INTERP_FUSED_ROM_READ 0
#endif

/* The step head's fetch of the opcode (bridge_fetch_op) is a real bus read, so it keeps every effect of one: epochs,
 * the dynamic-value table, an APU flush, a register's read side effect, the open-bus latch, the cart's bus address,
 * the access note. The interpreter then fetches the same byte again as its own first read. When the head's read was a
 * plain stable ROM claim (the fused path below: the byte cannot change and the whole effect of the claim is the bus
 * address and the latch), it leaves the byte here and that second read uses it instead of resolving the mapping a
 * second time, doing the same two stores the claim does. Every other read, and a second read of any other address,
 * takes the ordinary path. Cleared where a run starts (a ROM patch lands between runs, not inside one). */
static uint32_t s_op_peek_adr;
static uint8_t s_op_peek_val;
static bool s_op_peek_valid;
static bool s_op_peek_off;   /* tests: run the ordinary double lookup */
void interp_bridge_set_op_peek(int on) { s_op_peek_off = !on; s_op_peek_valid = false; }

static inline __attribute__((always_inline)) uint8_t bridge_bus_read_impl(void *mem, uint32_t adr, bool head) {
    CpuState *cpu = (CpuState *)mem;
    bridge_timing_bus(adr, true);
    bridge_note_access(adr, 0);
    uint8_t value;
    int stable_rom = 0;
#if SNESRECOMP_INTERP_FUSED_ROM_READ
    /* A ROM fetch used to decode the same mapping twice: once to establish
     * stable-poll eligibility, then again inside cpu_read8 -> RomPtr. Claim
     * the immutable plain-cart case once. Device and invalid reads retain the
     * reference classifier/bus, including synchronization and diagnostics.
     * Below $8000 only the non-system banks can hold ROM (HiROM full banks,
     * LoROM mirrors); the claim itself rejects WRAM and SRAM there. */
    if ((uint16_t)adr >= 0x8000 || (adr & 0x400000)) {
        if (!head && s_op_peek_valid && s_op_peek_adr == adr) {
            /* the claim's own effects, for the byte the step head resolved */
            s_op_peek_valid = false;
            value = s_op_peek_val;
            g_snes->cart->cpuBusAddress = adr & 0xFFFFFFu;   /* what cart_note_cpu_bus stores */
            cpu->open_bus = value;
            stable_rom = 1;
        } else {
            stable_rom = cpu_read8_plain_rom(cpu, (uint8_t)(adr >> 16),
                                             (uint16_t)adr, &value);
        }
    }
#endif
    if (head) {
        s_op_peek_valid = stable_rom != 0 && !s_op_peek_off;
        if (stable_rom) { s_op_peek_adr = adr; s_op_peek_val = value; }
    }
    if (!stable_rom && !bridge_read_is_stable(adr)) s_interp_volatile_read_epoch++;
    int continuous=bridge_continuous_read(adr);
    if (continuous) {
        s_interp_continuous_read_epoch++;
        /* A declared idle poll's read changes only when an interrupt handler
         * runs: not live for the replay. A declared PC that reads a device
         * instead (MMIO, an APU port) still bumps the volatile epoch, and the
         * replay requires that one unchanged too. */
        if (!s_idle_poll_now) s_interp_idle_live_epoch++;
    }
    if (bridge_is_apu_port(adr)) bridge_apu_flush(cpu);
    if (!stable_rom)
        value=cpu_read8(cpu,(uint8)((adr>>16)&0xff),(uint16)adr);
    if (continuous) {
        BridgeDynamicValue *d=&s_bridge_dynamic_values[(adr^(adr>>8)^(adr>>16))&63];
        if (!d->valid || d->address!=adr || d->value!=value) {
            d->valid=1; d->address=adr; d->value=value;
            s_interp_dynamic_progress_epoch++;
        }
    }
    return value;
}
static uint8_t bridge_bus_read(void *mem, uint32_t adr) { return bridge_bus_read_impl(mem, adr, false); }
/* The opcode byte at the head of an interpreter step: bridge_bus_read, leaving a stable ROM byte for the
 * interpreter's own fetch of it (see s_op_peek_*). */
static uint8_t bridge_fetch_op(CpuState *cpu, uint32_t adr) { return bridge_bus_read_impl(cpu, adr, true); }
/* The bridge's own look at instruction bytes (poll-shape recognition), not a
 * guest access: it must not count as a volatile read, or a shape check that
 * peeks below a bank's ROM window would disqualify the loop it is looking at. */
static uint8_t bridge_peek8(CpuState *cpu, uint32_t adr) {
    const uint64_t volatile_epoch = s_interp_volatile_read_epoch;
    const uint8_t v = bridge_bus_read(cpu, adr);
    s_interp_volatile_read_epoch = volatile_epoch;
    return v;
}
/* Diagnostic env gates, read once.
 *
 * These four sites sit on the interpreter's memory bus and in its step loop,
 * so an uncached getenv is a linear scan of the whole environment per guest
 * memory access. That is invisible in a mostly-AOT port and expensive in one
 * that runs mostly interpreted: profiling Endless Duel (whose compiled tier is
 * 31 bank-$00 entries, so effectively all execution is LLE) put getenv at 2.1%
 * of frame time, ahead of the SPC and the DSP. Every other env read in this
 * file already caches in a static; these did not.
 *
 * Kept as the FIRST operand of each guard so the almost-always-false load
 * short-circuits the port comparison behind it. */
static int bridge_yield_diag(void) {
    static int v = -1;
    if (v < 0) v = getenv("SNESRECOMP_YIELD_DIAG") ? 1 : 0;
    return v;
}
static void bridge_bus_write(void *mem, uint32_t adr, uint8_t val) {
    /* SNESRECOMP_REGWRITE_DIAG=1: announce every hardware-register write
     * BEFORE it is issued. For a bus access that does not return, the last
     * line printed names the register that blocked. */
    { static int rwd = -1;
      if (rwd < 0) rwd = getenv("SNESRECOMP_REGWRITE_DIAG") ? 1 : 0;
      if (rwd) { uint16_t a16 = (uint16_t)(adr & 0xFFFF);
        if (a16 >= 0x2100 && a16 <= 0x43FF)
          fprintf(stderr, "[regwrite] -> $%04X = %02X\n", (unsigned)a16,
                  (unsigned)val); } }
    bridge_timing_bus(adr, false);
    bridge_note_access(adr, 0);
    g_interp_bridge_write_epoch++;
    CpuState *cpu = (CpuState *)mem;
    const int is_apu_port = bridge_is_apu_port(adr);
    if (is_apu_port && bridge_apu_port_diag_enabled()) {
        static unsigned reports;
        if(reports++<131072) fprintf(stderr,"[apu_port] write $%04X=%02X master=%llu\n",
          (unsigned)(uint16_t)adr,val,(unsigned long long)cpu->master_cycles);
    }
    if (is_apu_port) bridge_apu_flush(cpu);
#if SNESRECOMP_LOG_CHECK || SNESRECOMP_TRACE
    g_rct_ctx_interp = 1;   /* the RAM write log tells interpreted stores from compiled ones */
#endif
    cpu_write8(cpu, (uint8)((adr >> 16) & 0xFF), (uint16)(adr & 0xFFFF), val);
#if SNESRECOMP_LOG_CHECK || SNESRECOMP_TRACE
    g_rct_ctx_interp = 0;
#endif
    /* Re-sync the SPC after the port write so it can see the new data.
     * bridge_apu_flush above consumed s_apu_pending_master, so calling it
     * again would be a no-op.  Instead advance the SPC directly so the
     * IPL loop can read the just-written port value (Star Ocean SPC700
     * upload handshake: writes to $2140-$2143, polls $2140 for $6B). */
    if (is_apu_port && g_snes && g_snes->apu) {
        RtlApuLock();
        rtl_sync_apu_to_cpu_locked();
        RtlApuUnlock();
    }
    { static int rwd2 = -1;
      if (rwd2 < 0) rwd2 = getenv("SNESRECOMP_REGWRITE_DIAG") ? 1 : 0;
      if (rwd2) { uint16_t a16 = (uint16_t)(adr & 0xFFFF);
        if (a16 >= 0x2100 && a16 <= 0x43FF)
          fprintf(stderr, "[regwrite]    $%04X done\n", (unsigned)a16); } }
}

/* Word bus (interp816 read_word/write_word): claim a CONTIGUOUS pair that
 * lands in the HW-register window and perform it through the same
 * width-preserving AOT bus the compiled code uses (cpu_read16/cpu_write16 →
 * ReadRegWord/WriteRegWord). Root cause this closes: a guest 16-bit store to
 * $2140 (kick lo, data hi) executed as two byte writes releases the APU lock
 * between the bytes, so the audio thread can run the SPC hundreds of samples
 * with the kick applied but the data stale — the driver latches garbage and
 * the upload/command handshake wedges (nondeterministic because it races the
 * callback). On silicon the two bus cycles sit within about one SPC cycle.
 * WriteRegWord issues both bytes under one claim, in hardware order on the
 * master-clock timeline (each at its own clock); ReadRegWord's snapshot
 * likewise fixes torn 16-bit $2140 polls. Non-HW / wrapping / RMW-reversed
 * pairs fall back to the exact byte-pair behavior. */
static int bridge_hw_word(uint32_t adrl, uint32_t adrh) {
    if (adrh != adrl + 1) return 0;               /* contiguous, no wrap */
    uint16_t a = (uint16_t)(adrl & 0xFFFF);
    if (a < 0x2000 || a + 1 >= 0x6000) return 0;  /* both bytes in HW window */
    uint8_t bank = (uint8_t)((adrl >> 16) & 0xFF);
    return bank <= 0x3F || (bank >= 0x80 && bank <= 0xBF);
}
static bool bridge_bus_read_word(void *mem, uint32_t adrl, uint32_t adrh,
                                 uint16_t *out) {
    if (!bridge_hw_word(adrl, adrh)) return false;
    bridge_timing_bus(adrl, true);
    bridge_timing_bus(adrh, true);
    bridge_note_access(adrl, 1);
    s_interp_volatile_read_epoch++;  /* a claimed word is always MMIO */
    if (bridge_continuous_read(adrl) || bridge_continuous_read(adrh))
        s_interp_continuous_read_epoch++;
    CpuState *cpu = (CpuState *)mem;
    const int is_apu_port = bridge_is_apu_port(adrl);
    if (is_apu_port) bridge_apu_flush(cpu);
    *out = cpu_read16(cpu, (uint8)((adrl >> 16) & 0xFF), (uint16)(adrl & 0xFFFF));
    if ((uint16_t)adrl == 0x2140 && bridge_apu_port_diag_enabled()) {
        static uint16_t last=0xffff; static unsigned reports;
        if (*out!=last && reports++<256) {
            fprintf(stderr,"[apu_port] read $2140=%04X pc-master=%llu pending=%llu\n",
                    *out,(unsigned long long)cpu->master_cycles,
                    (unsigned long long)s_apu_pending_master);
            last=*out;
        }
    }
    /* Byte callbacks are bypassed for a claimed word. Treat any changed byte
     * as device progress so long productive transfers do not hit the wedge cap. */
    if (bridge_continuous_read(adrl) || bridge_continuous_read(adrh)) {
        uint8_t lo=(uint8_t)*out, hi=(uint8_t)(*out>>8);
        BridgeDynamicValue *dl=&s_bridge_dynamic_values[(adrl^(adrl>>8)^(adrl>>16))&63];
        BridgeDynamicValue *dh=&s_bridge_dynamic_values[(adrh^(adrh>>8)^(adrh>>16))&63];
        if(!dl->valid||dl->address!=adrl||dl->value!=lo){dl->valid=1;dl->address=adrl;dl->value=lo;s_interp_dynamic_progress_epoch++;}
        if(!dh->valid||dh->address!=adrh||dh->value!=hi){dh->valid=1;dh->address=adrh;dh->value=hi;s_interp_dynamic_progress_epoch++;}
    }
    return true;
}
static bool bridge_bus_write_word(void *mem, uint32_t adrl, uint32_t adrh,
                                  uint16_t val, bool reversed) {
    /* reversed = RMW write-back (high byte first on hardware); keep those on
     * the faithful byte path — WriteRegWord would flip non-APU order. */
    if (reversed || !bridge_hw_word(adrl, adrh)) return false;
    bridge_timing_bus(adrl, false);
    bridge_timing_bus(adrh, false);
    bridge_note_access(adrl, 1);
    g_interp_bridge_write_epoch++;
    CpuState *cpu = (CpuState *)mem;
    const int is_apu_port = bridge_is_apu_port(adrl);
    if (is_apu_port && bridge_apu_port_diag_enabled()) {
        static unsigned reports;
        if(reports++<131072) fprintf(stderr,"[apu_port] writew $%04X=%04X master=%llu\n",
          (unsigned)(uint16_t)adrl,val,(unsigned long long)cpu->master_cycles);
    }
    if (is_apu_port) bridge_apu_flush(cpu);
    cpu_write16(cpu, (uint8)((adrl >> 16) & 0xFF), (uint16)(adrl & 0xFFFF), val);
    /* Re-sync SPC after port write so it can see the new data (same as
     * bridge_bus_write byte path). */
    if (is_apu_port && g_snes && g_snes->apu) {
        RtlApuLock();
        rtl_sync_apu_to_cpu_locked();
        RtlApuUnlock();
    }
    return true;
}

#ifdef SNESRECOMP_APU_PORT_DIAG_TEST
void interp_bridge_test_apu_port_diag_probe(CpuState *cpu, int apu_port) {
    uint16_t value;
    const uint32_t lo = apu_port ? 0x002140u : 0x002100u;
    s_apu_pending_master = 1364;
    bridge_bus_write(cpu, lo, 0x12);
    (void)bridge_bus_read_word(cpu, lo, lo + 1, &value);
    (void)bridge_bus_write_word(cpu, lo, lo + 1, 0x3456, false);
}
#endif

/* ── register/flag sync ────────────────────────────────────────────────────
 * interp816 carries flags as discrete bools + an `e` (emulation) bit; CpuState
 * carries packed P + per-bit mirrors + m/x/emulation. Map both directions.
 * PC has no CpuState home (control flow is host-C calls) — it is interp-only
 * and set explicitly by the run loop, never synced. */
static void sync_cpu_to_interp(const CpuState *c, Interp816 *in) {
    in->a  = c->A;  in->x = c->X;  in->y = c->Y;
    in->sp = c->S;  in->dp = c->D; in->db = c->DB; in->k = c->PB;
    in->c  = c->_flag_C; in->z = c->_flag_Z; in->v = c->_flag_V;
    in->n  = c->_flag_N; in->i = c->_flag_I; in->d = c->_flag_D;
    in->mf = c->m_flag;  in->xf = c->x_flag; in->e = c->emulation;
}
static void sync_interp_to_cpu(const Interp816 *in, CpuState *c) {
    c->A = in->a;  c->X = in->x;  c->Y = in->y;
    c->S = in->sp; c->D = in->dp; c->DB = in->db; c->PB = in->k;
    c->_flag_C = in->c; c->_flag_Z = in->z; c->_flag_V = in->v;
    c->_flag_N = in->n; c->_flag_I = in->i; c->_flag_D = in->d;
    c->m_flag  = in->mf; c->x_flag = in->xf; c->emulation = in->e;
    cpu_mirrors_to_p(c);   /* keep packed P consistent for PHP/PLP/stack ops */
}

/* Multi-PC pre-opcode hooks (Metal Warriors DMA widen + sprite draw-window
 * sites use 16). Callbacks may mutate CpuState and live DMA/PPU MMIO mirrors;
 * changes to CpuState are copied back into the interpreter before the opcode
 * runs. */
/* MW widescreen + H2H vert-widen registers ~125 unique PCs. MMX co-op,
 * weapon hooks and Boss Rush together need more than the former 192 slots. */
enum { kInterpPreOpcodeHookSlots = 1024 };
static struct {
    uint32_t pc24;
    InterpPreOpcodeHook hook;
} s_pre_opcode_hooks[kInterpPreOpcodeHookSlots];
static int s_pre_opcode_hook_count;
/* A cheap PC16 filter for native instruction boundaries. Bank collisions only
 * cause a full-key scan; callbacks still require the exact normalized key. */
static uint8_t s_pre_opcode_hook_bits[0x2000];
const uint8_t *const g_interp_bridge_pre_opcode_filter = s_pre_opcode_hook_bits;
static int s_pre_opcode_redirect_valid;
static uint32_t s_pre_opcode_redirect_pc24;
static int s_pre_opcode_redirect_is_return;

static int snapshot_pre_opcode_hooks(uint32_t key, InterpPreOpcodeHook *matched,
                                     InterpPreOpcodeHook skip) {
    int count = 0;
    for (int i = 0; i < s_pre_opcode_hook_count; ++i)
        if (s_pre_opcode_hooks[i].pc24 == key && s_pre_opcode_hooks[i].hook != skip)
            matched[count++] = s_pre_opcode_hooks[i].hook;
    return count;
}

bool interp_bridge_add_pre_opcode_hook(uint32_t pc24, InterpPreOpcodeHook hook) {
    if (!hook) return false;
    const uint32_t key=pc24 & 0x7FFFFFu;
    for (int i=0;i<s_pre_opcode_hook_count;++i)
        if (s_pre_opcode_hooks[i].pc24==key && s_pre_opcode_hooks[i].hook==hook)
            return true;
    if (s_pre_opcode_hook_count>=kInterpPreOpcodeHookSlots) return false;
    s_pre_opcode_hooks[s_pre_opcode_hook_count].pc24=key;
    s_pre_opcode_hooks[s_pre_opcode_hook_count].hook=hook;
    ++s_pre_opcode_hook_count;
    s_pre_opcode_hook_bits[(key & 0xFFFFu) >> 3] |= (uint8_t)(1u << (key & 7));
    return true;
}

bool interp_bridge_remove_pre_opcode_hook(uint32_t pc24, InterpPreOpcodeHook hook) {
    const uint32_t key = pc24 & 0x7FFFFFu;
    for (int i = 0; i < s_pre_opcode_hook_count; ++i) {
        if (s_pre_opcode_hooks[i].pc24 == key && s_pre_opcode_hooks[i].hook == hook) {
            for (int j = i + 1; j < s_pre_opcode_hook_count; ++j)
                s_pre_opcode_hooks[j - 1] = s_pre_opcode_hooks[j];
            --s_pre_opcode_hook_count;
            const uint32_t pc16 = key & 0xFFFFu;
            bool still_armed = false;
            for (int j = 0; j < s_pre_opcode_hook_count; ++j)
                if ((s_pre_opcode_hooks[j].pc24 & 0xFFFFu) == pc16) {
                    still_armed = true;
                    break;
                }
            if (!still_armed)
                s_pre_opcode_hook_bits[pc16 >> 3] &= (uint8_t)~(1u << (pc16 & 7));
            return true;
        }
    }
    return false;
}

void interp_bridge_set_pre_opcode_hook(uint32_t pc24,
                                       InterpPreOpcodeHook hook) {
    if (!hook) {
        s_pre_opcode_hook_count = 0;
        memset(s_pre_opcode_hook_bits, 0, sizeof(s_pre_opcode_hook_bits));
        return;
    }
    const uint32_t key = pc24 & 0x7FFFFFu;
    for (int i = 0; i < s_pre_opcode_hook_count; i++) {
        if (s_pre_opcode_hooks[i].pc24 == key) {
            s_pre_opcode_hooks[i].hook = hook;
            return;
        }
    }
    if (s_pre_opcode_hook_count < kInterpPreOpcodeHookSlots) {
        s_pre_opcode_hooks[s_pre_opcode_hook_count].pc24 = key;
        s_pre_opcode_hooks[s_pre_opcode_hook_count].hook = hook;
        s_pre_opcode_hook_count++;
        s_pre_opcode_hook_bits[(key & 0xFFFFu) >> 3] |= (uint8_t)(1u << (key & 7));
    } else {
        static int warned;
        if (!warned) {
            warned = 1;
            fprintf(stderr,
                    "[interp_bridge] pre-opcode hook table full (%d); "
                    "pc=$%06X ignored\n",
                    kInterpPreOpcodeHookSlots, (unsigned)pc24);
        }
    }
}

void interp_bridge_pre_opcode_redirect(uint32_t pc24) {
    s_pre_opcode_redirect_pc24 = pc24 & 0xFFFFFFu;
    s_pre_opcode_redirect_valid = 1;
    s_pre_opcode_redirect_is_return = 0;
}

void interp_bridge_pre_opcode_return(uint32_t pc24) {
    interp_bridge_pre_opcode_redirect(pc24);
    s_pre_opcode_redirect_is_return = 1;
}

bool interp_bridge_run_native_pre_opcode_hooks(CpuState *cpu, uint32_t pc24,
                                               uint32_t *redirect_pc24,
                                               bool *invoked,
                                               InterpPreOpcodeHook native_owned) {
    const uint32_t key = pc24 & 0x7FFFFFu;
    if (invoked) *invoked = false;
    if (!(s_pre_opcode_hook_bits[(key & 0xFFFFu) >> 3] & (1u << (key & 7))))
        return false;
    /* A hook can make a nested native guest call. Do not consume its caller's
     * pending redirect, and do not leak this invocation's redirect outward. */
    const int saved_valid = s_pre_opcode_redirect_valid;
    const uint32_t saved_pc = s_pre_opcode_redirect_pc24;
    const int saved_is_return = s_pre_opcode_redirect_is_return;
    bool redirected = false;
    InterpPreOpcodeHook matched[kInterpPreOpcodeHookSlots];
    const int matched_count = snapshot_pre_opcode_hooks(key, matched, native_owned);
    for (int i = 0; i < matched_count; ++i) {
        if (invoked) *invoked = true;
        cpu_mirrors_to_p(cpu);
        s_pre_opcode_redirect_valid = 0;
        s_pre_opcode_redirect_is_return = 0;
        matched[i](cpu, pc24);
        if (s_pre_opcode_redirect_valid) {
            *redirect_pc24 = s_pre_opcode_redirect_pc24;
            redirected = true;
            break;
        }
    }
    s_pre_opcode_redirect_valid = saved_valid;
    s_pre_opcode_redirect_pc24 = saved_pc;
    s_pre_opcode_redirect_is_return = saved_is_return;
    return redirected;
}

/* BRK bridge seam. The bounce is via explicit JSR/JSL interception below, not
 * via planted BRKs, so an interpreted BRK is treated as a no-op continue.
 * (Production hardening may route an unexpected BRK to a contained stop.) */
int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

/* ── Fiber-free LLE yield unwind (docs/LLE_SCHEDULER.md) ───────────────────
 * The guest yield primitives of a cooperative scheduler are coroutine
 * switches: they consume the caller's return frame and BRA back into the
 * scheduler loop without ever returning. A compiled task body bounced from
 * the scheduler frame that reaches one cannot host-return through the
 * paired-call chain. The game's LLE-aware yield stub arms this pending
 * unwind instead and returns the LLE sentinel; every emitted callsite
 * propagates it (`return _r - 1`) until the scheduler frame's bounce site
 * consumes it and resumes INTERPRETING at the primitive's real ROM entry —
 * the interpreter then executes the actual coroutine switch byte-exact.
 * Nested non-scheduler bridge frames (tier-2 gap runs) end on the unwind and
 * their tier helpers re-emit the sentinel, so the unwind crosses interleaved
 * compiled/interpreted frames of any depth.
 *
 * s_lle_sched_depth counts scheduler-mode (yield_pc != 0) frames on the host
 * stack; >0 is the "LLE context" the stubs test to pick unwind over fibers. */
static int      s_lle_sched_depth   = 0;
/* The yield contract (PC + handshake flag) of the innermost SCHEDULER frame on
 * the host stack. A NESTED gap frame runs with yield_pc == 0 and so has no
 * contract of its own, but it can still walk into the program's cooperative
 * block point -- and there it must hand the block outward rather than spin on
 * a flag only the scheduler frame can clear. Saved/restored per scheduler
 * frame in interp_bridge_run_ex2. */
static uint32_t s_sched_yield_pc         = 0;
static uint16_t s_sched_yield_flag_addr  = 0;
static uint8_t  s_sched_yield_flag_value = 0;
static int      s_lle_unwind_active = 0;
static uint32_t s_lle_unwind_pc24   = 0;
static int      s_lle_unwind_owner_depth = 0;
/* Why a pending unwind was raised. A yield primitive (vblank wait, task
 * switch) wants the interpreter to resume at the primitive's ROM entry and
 * carry on. A master-deadline expiry wants the opposite: the host asked for
 * a time bound, so control has to leave the bridge entirely, or the host can
 * never re-arm and the bound fires forever on every subsequent bounce. Both
 * arrive through the same interp_bridge_lle_yield_unwind() sentinel, so the
 * cause has to be recorded where it is known. */
static int      s_lle_unwind_is_deadline = 0;
static int      s_lle_next_unwind_is_deadline = 0;
static uint32_t s_lle_resume_pc24   = 0;
static int      s_interp_pctrace    = 0;
static int      s_lle_wai_yield     = 0;
static int      s_lle_quiescent_yield = 0;
static uint64_t s_lle_master_deadline = 0;
#if SNESRECOMP_REVERSE_DEBUG
static volatile int g_rdb_attached;   /* a debugger is attached: runs start in the debug step loop */
#endif
/* H/V IRQ deadline source armed by the host (NULL = off), and the master
 * clock of the last instruction boundary region-paced code reported. */
static uint64_t (*s_irq_next_latch)(void) = 0;
/* The cartridge holds an IRQ line a coprocessor can assert (SA-1, Super FX, Cx4): compiled boundaries poll it (irq_deadline_hit). */
static int      s_irq_cart_line = 0;
static uint64_t s_aot_boundary_master = 0;
static int      s_aot_boundary_marked = 0;
/* A run's first instruction executes before any IRQ is taken (the interpreter
 * polls from its second step on). When compiled code resumes at that
 * instruction, its boundary polls at this clock are before it: they leave the
 * IRQ alone. */
static uint64_t s_irq_hold_master = 0;
static int      s_irq_hold = 0;
/* Depth of nested interpreter runs and the run that owns the current paired
 * AOT bounce. A rewritten/non-local return from that AOT root must resume the
 * owning interpreter's guest call chain. */
static int      s_interp_bridge_depth = 0;
int interp_bridge_audit_depth(void) { return s_interp_bridge_depth; }   /* the audit report: 0 = compiled code (or idle), n = nested interpreter runs */
static int      s_interp_bounce_owner_depth = 0;
/* Region-paced AOT reports each actual instruction-clock increment once.
 * Queue it beside interpreted instruction credit; elapsed bounce spans also
 * contain nested interpretation/refresh/DMA and cannot safely be re-credited.
 * The existing bridge rollback state already owns this pending accumulator. */
static void bridge_aot_credit_master(CpuState *cpu, uint64 clocks) {
    (void)cpu;
    if (!s_interp_bridge_depth || !g_snes) return;
#ifdef SNES_COSIM
    if (cosim_apu_shared_clock()) return;
#endif
    /* Match the interpreted opcode's scheduling predicate. Extended-frame
     * absolute mode still needs a pending marker to schedule boundary sync;
     * bridge_apu_flush owns the absolute/relative choice and does not convert
     * this marker to relative catch-up when the absolute mapping is valid. */
    if (!rtl_apu_extended_frame_timing() &&
        interp_bridge_use_absolute_apu_timeline(
            rtl_apu_frame_timeline_active(), cart_has_sa1(g_snes->cart), false)) return;
    s_apu_pending_master += clocks;
}
/* The preceding native instruction is complete here. Credit callbacks run
 * during fetch/data/stack phases and cannot flush at a safe opcode boundary.
 * Apply the interpreter's existing batch threshold before another native
 * instruction or a host-deadline unwind; never infer or add elapsed credit. */
static void bridge_aot_instruction_boundary(CpuState *cpu) {
    if (!s_interp_bridge_depth || !g_snes || !s_apu_pending_master) return;
    if (s_apu_pending_master < bridge_bounce_flush_thresh()) return;
    snes_sync_master_clock(g_snes, cpu->master_cycles);
    bridge_apu_flush(cpu);
}
/* Region-paced code reports each boundary immediately before it polls
 * interp_bridge_lle_master_deadline_reached. Mark its clock for the H/V IRQ
 * deadline, which only such a poll may take.
 *
 * The interpreter walks the beam after every opcode, and a walk that crosses
 * an HDMA point charges that transfer's stall to the CPU there, before the
 * next instruction and its IRQ poll. Compiled code walks the beam only at its
 * own syncs (a register access, an APU flush), so a stall that fell inside a
 * run of plain instructions was paid at the next sync instead: the clocks of
 * the instructions in between, and the IRQ poll that judges them, were early.
 * Walk here as well once the clock has reached a point where the walk can
 * stall (refresh is already settled, as after an interpreted opcode). The
 * check is snes_next_beam_point, not the exact snes_next_beam_stall: it runs
 * at every compiled instruction, and a walk that charges nothing is harmless. */
static void bridge_alog_end(const CpuState *cpu);
static bool s_alog_end_due;   /* a compiled instruction's end is left to log (bridge_alog_end) */
static void bridge_aot_boundary_hook(CpuState *cpu) {
    if (g_snes && cpu->master_cycles >= snes_next_beam_point(g_snes))
        snes_sync_master_clock(g_snes, cpu->master_cycles);
    if (__builtin_expect(s_alog_end_due, 0)) bridge_alog_end(cpu);   /* the SA-1's log: the instruction that ended (after the walk above) */
    bridge_aot_instruction_boundary(cpu);
    if (s_irq_next_latch) {
        s_aot_boundary_master = cpu->master_cycles;
        s_aot_boundary_marked = 1;
    }
}
/* Count of AOT bodies entered through the paired ABI. Exposed so a host
 * can tell a genuinely-compiled run from one that quietly interpreted
 * everything -- without it, a wall-clock tier comparison is unreadable. */
unsigned long long g_interp_bridge_bounces = 0;
/* Opcodes the bridge INTERPRETED. Together with the bounce count this says
 * how much of a run the AOT tier is actually carrying. */
unsigned long long g_interp_bridge_steps = 0;

/* Optional host coverage hooks. Both are NULL by default and cost one
 * predictable branch when unset.
 *
 * A host that drives the guest through run_loop cannot see executed PCs the
 * way a per-opcode host can, so any executed-PC bitmap it keeps is empty --
 * which silently invalidates every coverage tool built on one.
 *
 * The two hooks are deliberately NOT interchangeable:
 *
 *   pc_hook     fires once per INTERPRETED opcode, with the architectural PC
 *               and the live widths. Exact.
 *   bounce_hook fires once per compiled body ENTERED, with its entry PC and
 *               entry widths. This is an entry, not an extent: a compiled body
 *               executes an unknown number of opcodes without reporting them.
 *
 * A host must not treat a bounce as coverage of the body interior. Manifest
 * min_pc24/max_pc24 will not fill that gap either -- those bounds swallow
 * nested routines and stop short of a truncated one, so expanding them
 * manufactures coverage that was never executed. Report entered variants
 * separately and join them by key instead. */
void (*g_interp_bridge_pc_hook)(uint32_t pc24, int m_flag, int x_flag) = 0;
void (*g_interp_bridge_bounce_hook)(uint32_t pc24, int m_flag, int x_flag) = 0;
/* Architectural stack boundary of the currently active interpreter frame.
 * A rewritten AOT return that has already popped above this boundary belongs
 * to a compiled ancestor, not to this interpreter's guest call chain. */
static uint16_t s_interp_owner_exit_s = 0;
static int      s_interp_owner_exit_valid = 0;
/* ...but a SCHEDULER / whole-program frame (yield_pc != 0) has no such
 * boundary. It entered at whatever S the previous frame yielded from --
 * typically deep inside a wait-for-vblank routine -- and its guest program
 * legitimately runs and returns ABOVE that S on every frame. Its s_exit is a
 * resume point, not a compiled-ancestor boundary, so "S crossed above the
 * watermark" proves nothing there. The RTS return-past-entry watermark was
 * already disabled for yield_pc mode for exactly this reason; these three
 * owner-crossing tests were not, which is the bug.
 *
 * Super Metroid, pressing Start at the title: FileSelectMenu_0_FadeOutConfigGfx
 * ($81:944E) reaches WaitForNMI through a JSR, so the frame resumes at
 * S=$1FEC; LoadInitialMenuTiles then JSLs SetupDmaTransfer ($80:91A9) at
 * S=$1FF0, whose compiled body rewrites its return (+8 inline bytes). The
 * rewrite was read as a compiled ancestor's, run in a nested tier frame, and
 * surfaced as SKIP_1 that abandoned the live scheduler frame -- the next host
 * frame then injected NMI at a stale PC over a half-unwound stack and ran
 * garbage into InvalidInterrupt_Crash ($80:8573). */
static int      s_interp_owner_is_scheduler = 0;

/* Has a post-return S crossed above the owning interpreter frame's exit
 * watermark, into a compiled ancestor? Never true for a scheduler owner.
 * One predicate, three call sites: they must agree, and when they were
 * spelled out separately they did not. */
/* Has this interpreter frame returned past its entry? `post_s` is S after an RTS/RTL/return redirect, `enter` the frame's
 * watermark. Before the frame executed a stack switch (TCS/TXS) any S above the watermark is a return to the caller (or
 * above it). After one, the stack in use can be another task's, whose own RTS leaves S above the watermark without the
 * frame having returned; only a pop of the frame's own slot (the 2- or 3-byte return address just above the watermark)
 * counts, which is what the task switching back to this stack does. */
static inline int interp_frame_returned(uint16_t post_s, uint16_t enter, int stack_switched) {
    if (post_s <= enter) return 0;
    return !stack_switched || (uint16_t)(post_s - enter) <= 3u;
}

static int interp_owner_crossed(uint16_t post_s) {
    if (!s_interp_owner_exit_valid || s_interp_owner_is_scheduler)
        return 0;
    const uint16_t d = (uint16_t)(post_s - s_interp_owner_exit_s);
    return d != 0 && d < 0x8000u;
}
/* Recomp-stack depth immediately before any interpreter frame bounces into a
 * paired AOT root. A rewritten return in that root belongs directly to the
 * interpreter; one reached below that root belongs to a compiled ancestor
 * and must first finish/skip that ancestor in the ordinary nested tier path.
 * Saved/restored around each bounce because bridge runs nest. */
static int      s_interp_bounce_recomp_base = -1;
/* PC of the opcode the interpreter is executing, published immediately before
 * it executes; 0 while compiled code runs (cleared at every bounce into an
 * AOT body and when a bridge frame returns to its compiled caller). Write-site
 * attribution reads it: the WRAM-watch recorder (cpu_trace.c), the address
 * write-log (cpu_state.c) and the off-rails report (common_rtl.c). Compiled
 * code keeps no per-instruction PC, so 0 there means "attribute to the block",
 * never a stale interpreter PC. Always published -- one store per step, next
 * to the step ring's -- so attribution never depends on what was armed. */
uint32_t g_interp_wlog_pc24 = 0;
/* The PC of the instruction making the access now: the compiled one that began last, or the interpreter's step. */
#pragma weak snes_read
uint8_t interp_bridge_debug_peek(uint32_t adr) { return g_snes && snes_read ? snes_read(g_snes, adr) : 0; }   /* SNESRECOMP_SA1_READ_PROF: the bytes of a reading instruction */
uint32_t interp_bridge_current_pc24(void) { return s_aot_insn.cpu ? s_aot_insn.pc24 : g_interp_wlog_pc24; }
static uint32_t s_lle_bounce_exclusions[16];
static size_t   s_lle_bounce_exclusion_count;

static int s_aot_resume_n; /* compiled-resume records pending (AotResumeRec, below) */

/* ── Idle-loop fast-forward (docs/IDLE_POLL.md, "Table loops") ─────────────
 * A wait loop that only reads memory nothing can change before the next event
 * is charged whole iterations up to just before that event, and then runs on
 * normally, so the event is taken at the instruction boundary the spinning
 * loop would reach. The recompiler proves the loop's shape from the ROM bytes
 * (IdleLoopTable); everything that depends on the machine's state is checked
 * here before each skip. */
static const IdleLoopTable *s_idle_loops;
/* Loop heads by the low 15 bits of their PC (= of their ROM offset under
 * every mapping): a one-bit test keeps the lookup off the common path. */
static uint8_t s_idle_loop_heads[0x8000u >> 3];
/* Iterations of room kept between a skip's end and the limit. One is the
 * design (docs/IDLE_POLL.md, "Limit"); tests lower it to prove they see a
 * skip that runs late. */
static int s_idle_ff_margin = 1;
static InterpIdleFfStats s_idle_ff_stats;
/* The DRAM refresh stall (common_cpu_infra.c snes_refresh_charge). */
#define IDLE_FF_REFRESH_CLOCKS 40u
#define IDLE_FF_MAX_STEPS 8

static int s_bl_interp_on;   /* SNESRECOMP_BEAM_LAPS=1: the lap counter also counts the interpreter's laps (beam_wait_bridge.inc) */
void interp_bridge_select_idle_loops(const IdleLoopTable *table) {
    { const char *e = getenv("SNESRECOMP_BEAM_LAPS"); s_bl_interp_on = e && e[0] == '1'; }
    s_idle_loops = table && table->count ? table : NULL;
    memset(s_idle_loop_heads, 0, sizeof s_idle_loop_heads);
    if (!s_idle_loops) return;
    for (unsigned i = 0; i < table->count; i++) {
        const uint32_t k = table->entries[i].rom_offset & 0x7FFFu;
        s_idle_loop_heads[k >> 3] |= (uint8_t)(1u << (k & 7));
    }
}
void interp_bridge_idle_ff_stats(InterpIdleFfStats *out) {
    if (out) *out = s_idle_ff_stats;
}
void interp_bridge_idle_ff_set_margin(int iterations) {
    s_idle_ff_margin = iterations;
}

static inline int idle_loop_head_bit(uint32_t pc24) {
    const uint32_t k = pc24 & 0x7FFFu;
    return (s_idle_loop_heads[k >> 3] >> (k & 7)) & 1u;
}

/* The ROM offset of pc24 with `len` bytes mapped contiguously after it, or
 * -1 (not ROM, or the bytes cross a mapping window). */
static int64_t idle_loop_rom_offset(uint32_t pc24, unsigned len) {
    if (!g_snes || !g_snes->cart || !g_snes->cart->rom) return -1;
    Cart *cart = g_snes->cart;
    const uint8_t bank = (uint8_t)(pc24 >> 16);
    const uint16_t a = (uint16_t)pc24;
    if ((uint32_t)a + len > 0x10000u) return -1;
    const uint8_t *p = cart_getRomPtr(cart, bank, a);
    if (!p || cart_getRomPtr(cart, bank, (uint16_t)(a + len - 1)) != p + len - 1)
        return -1;
    return (int64_t)(p - cart->rom);
}

static uint32_t idle_loop_hash(const uint8_t *p, unsigned len) {
    uint32_t h = 0x811C9DC5u;
    for (unsigned i = 0; i < len; i++) h = (h ^ p[i]) * 0x01000193u;
    return h;
}

/* The table entries for the loop at pc24 decoded with (m, x), as [*first,
 * *first + count); 0 when there are none or the bytes differ. */
/* Loops in WRAM matched to their ROM source (designs/architecture.md: RAM code matched to ROM images by hash). A game copies a wait loop
 * into RAM and runs it there; its bytes are those of a loop the ROM scan proved (the table has every such loop of the image, keyed by
 * ROM offset with a hash of its bytes). The loop at a WRAM head is found by hashing the bytes there at every length and looking the
 * hash up in an index of the table; a match is used only when the bytes are equal to the ROM's (idle_loop_cost compares them again on
 * every call, the guard). No match: no entry, as for any loop not in the table. SNESRECOMP_IDLE_RAM_MATCH=0 turns it off. */
static const uint8_t *s_idle_ram_bytes;   /* set by idle_loop_find when the entries returned are a WRAM loop's: its bytes in WRAM */
static uint32_t *s_idle_hidx;             /* table entry indexes sorted by hash */
static unsigned s_idle_hidx_n;
static const IdleLoopTable *s_idle_hidx_for;
typedef struct IdleRamMemo { uint32_t pc24; uint8_t mx, valid, n, snap[32]; IdleLoopEntry e[4]; } IdleRamMemo;
static IdleRamMemo s_idle_ram_memo[256];
static unsigned long long s_idle_ram_stats[4];   /* lookups, memo hits, matches, refused (no ROM source) */
void interp_bridge_idle_ram_stats(unsigned long long out[4]) { memcpy(out, s_idle_ram_stats, sizeof s_idle_ram_stats); }
static int idle_ram_match_enabled(void) {
    static int on = -1;
    if (on < 0) { const char *e = getenv("SNESRECOMP_IDLE_RAM_MATCH"); on = !(e && e[0] == '0'); }
    return on;
}
static inline int idle_loop_ram_head(uint32_t pc24) {
    const uint8_t bank = (uint8_t)(pc24 >> 16);
    const uint16_t a = (uint16_t)pc24;
    return s_idle_loops && ((bank == 0x7E || bank == 0x7F) || ((bank < 0x40 || (bank >= 0x80 && bank < 0xC0)) && a < 0x2000)) && idle_ram_match_enabled();
}
static const uint8_t *idle_wram_ptr(uint32_t pc24, unsigned len) {
    if (!g_snes || !g_snes->ram) return NULL;
    const uint8_t bank = (uint8_t)(pc24 >> 16);
    const uint32_t a = (uint16_t)pc24;
    uint32_t off;
    if (bank == 0x7E) off = a; else if (bank == 0x7F) off = 0x10000u + a;
    else if (a < 0x2000) off = a; else return NULL;
    if ((a + len > 0x10000u && (bank == 0x7E || bank == 0x7F)) || (bank != 0x7E && bank != 0x7F && a + len > 0x2000u)) return NULL;
    return g_snes->ram + off;
}
static int idle_hidx_cmp(const void *x, const void *y) {
    const IdleLoopEntry *a = &s_idle_hidx_for->entries[*(const uint32_t *)x], *b = &s_idle_hidx_for->entries[*(const uint32_t *)y];
    return a->hash < b->hash ? -1 : a->hash > b->hash;
}
static unsigned idle_loop_find_ram(uint32_t pc24, uint8_t mx, const IdleLoopEntry **first) {
    const IdleLoopTable *t = s_idle_loops;
    if (!t || !g_snes || !g_snes->cart || !g_snes->cart->rom) return 0;
    const uint8_t *p = idle_wram_ptr(pc24, 32);
    if (!p) return 0;
    if (s_idle_hidx_for != t) {
        free(s_idle_hidx);
        s_idle_hidx = (uint32_t *)malloc((size_t)t->count * sizeof *s_idle_hidx);
        s_idle_hidx_for = t;
        s_idle_hidx_n = s_idle_hidx ? t->count : 0;
        for (unsigned i = 0; i < s_idle_hidx_n; i++) s_idle_hidx[i] = i;
        if (s_idle_hidx_n) qsort(s_idle_hidx, s_idle_hidx_n, sizeof *s_idle_hidx, idle_hidx_cmp);
    }
    s_idle_ram_stats[0]++;
    IdleRamMemo *m = &s_idle_ram_memo[(pc24 ^ (pc24 >> 9)) & 255u];
    if (!(m->valid && m->pc24 == pc24 && m->mx == mx && !memcmp(m->snap, p, 32))) {
        m->valid = 1; m->pc24 = pc24; m->mx = mx; m->n = 0; memcpy(m->snap, p, 32);
        uint32_t h = 0x811C9DC5u;
        for (unsigned len = 1; len <= 32; len++) {
            h = (h ^ p[len - 1]) * 0x01000193u;
            if (len < 3) continue;
            unsigned lo = 0, hi = s_idle_hidx_n;
            while (lo < hi) { const unsigned mid = (lo + hi) / 2; if (t->entries[s_idle_hidx[mid]].hash < h) lo = mid + 1; else hi = mid; }
            for (; lo < s_idle_hidx_n && t->entries[s_idle_hidx[lo]].hash == h && m->n < 4; lo++) {
                const IdleLoopEntry *e = &t->entries[s_idle_hidx[lo]];
                if (e->len != len || e->mx != mx || (uint64_t)e->rom_offset + len > g_snes->cart->romSize || memcmp(p, g_snes->cart->rom + e->rom_offset, len)) continue;
                m->e[m->n++] = *e;
                break;   /* one entry per length: the same bytes elsewhere in the ROM are the same loop */
            }
        }
    } else s_idle_ram_stats[1]++;
    if (!m->n) { s_idle_ram_stats[3]++; return 0; }
    s_idle_ram_stats[2]++;
    s_idle_ram_bytes = p;
    *first = m->e;
    return m->n;
}

static unsigned idle_loop_find(uint32_t pc24, uint8_t mx,
                               const IdleLoopEntry **first) {
    const IdleLoopTable *t = s_idle_loops;
    s_idle_ram_bytes = NULL;
    if (!t) return 0;
    const int64_t off = idle_loop_rom_offset(pc24, 1);
    if (off < 0) return idle_loop_ram_head(pc24) ? idle_loop_find_ram(pc24, mx, first) : 0;
    unsigned lo = 0, hi = t->count;
    while (lo < hi) {
        const unsigned mid = (lo + hi) / 2;
        const IdleLoopEntry *e = &t->entries[mid];
        if (e->rom_offset < (uint32_t)off ||
            (e->rom_offset == (uint32_t)off && e->mx < mx)) lo = mid + 1;
        else hi = mid;
    }
    unsigned n = 0;
    while (lo + n < t->count && t->entries[lo + n].rom_offset == (uint32_t)off &&
           t->entries[lo + n].mx == mx)
        n++;
    *first = &t->entries[lo];
    return n;
}

/* What one iteration costs from the head state, step by step, and whether
 * every byte it reads is WRAM or ROM (bridge_read_is_stable). */
typedef struct IdleLoopRegs {
    uint8_t pb, db, m, xf;
    uint16_t pc, d, x, y;
} IdleLoopRegs;
typedef struct IdleLoopCost {
    int n;
    uint8_t cyc[IDLE_FF_MAX_STEPS];
    uint32_t master[IDLE_FF_MAX_STEPS];
    uint64_t iter_cycles, iter_master;
    /* APU-port reads of the iteration (port wait, port_wait_bridge.inc): only filled while s_idle_cost_ports is set. */
    unsigned n_port;
    struct { uint8_t step, port; uint32_t lead; uint32_t adr; } port[4];
    /* One lap's bus cycles in order (the log's view of it, for the repeat entry of skipped laps), the first of each instruction after
     * the first marked in lap_starts; lap_ok is 0 when they do not fit one pattern. */
    unsigned lap_n, lap_ok;
    uint8_t lap_len[SA1_PATTERN_MAX], lap_mem[SA1_PATTERN_MAX];
    uint32_t lap_addr[SA1_PATTERN_MAX];
    uint16_t lap_starts;
    /* SA-1 memory reads of the iteration (the SA-1 poll wait, sa1_poll_bridge.inc): only filled while s_idle_cost_sa1 is set. `lead` is the
     * bus clocks before the access from the lap's start, as for the ports. */
    unsigned n_sa1;
    struct { uint32_t lead; uint32_t adr; uint8_t width; } sa1[4];
    /* Reads a coprocessor hookup covers (the signal wait, signal_wait_bridge.inc): only filled while s_idle_cost_chip is set. `src` the loop's bytes. */
    unsigned n_chip;
    struct { uint8_t step, mask; uint32_t adr, lead; const ChipWaitHook *hook; } chip[2];
    const uint8_t *src; uint8_t src_ram; uint32_t head;
} IdleLoopCost;
static void idle_lap_push(IdleLoopCost *c, uint32_t adr, unsigned len, int internal) {
    if (c->lap_n >= SA1_PATTERN_MAX) { c->lap_ok = 0; return; }
    const unsigned k = c->lap_n++;
    if (internal && k) adr = c->lap_addr[k - 1];   /* an internal cycle takes the previous cycle's address */
    c->lap_len[k] = (uint8_t)len; c->lap_addr[k] = adr & 0xFFFFFFu; c->lap_mem[k] = (uint8_t)aot_lock_mem_class(adr & 0xFFFFFFu);
}
static int s_idle_cost_ports;   /* idle_loop_cost accepts APU-port reads and records them (the port wait) */
static int s_idle_cost_sa1;     /* idle_loop_cost accepts reads of SA-1 memory and records them (the SA-1 poll wait) */
static uint32_t s_idle_unc_adr;  /* the volatile read idle_loop_cost last refused for want of a hookup (the unconverted-loop finder, desync.h) */
static int s_idle_cost_chip;    /* idle_loop_cost accepts reads a chip hookup covers and records them (the signal wait) */
static int s_idle_cost_beam;    /* idle_loop_cost accepts $4210-$4212 reads and records them, adr in port[].adr (the beam wait) */
/* An S-CPU read of memory only the SA-1 writes while the S-CPU does nothing but read: its I-RAM at $3000-$37FF, BW-RAM through the window
 * $6000-$7FFF and banks $40-$4F (the board decides at run time that this is an SA-1 board: the wait refuses otherwise). */
static int idle_is_sa1_mem(uint32_t adr) {
    const uint8_t bank = (uint8_t)(adr >> 16);
    const uint16_t a = (uint16_t)adr;
    const int system = bank <= 0x3Fu || (bank >= 0x80u && bank <= 0xBFu);
    if (system) return (a >= 0x3000u && a < 0x3800u) || (a >= 0x6000u && a < 0x8000u);
    return bank >= 0x40u && bank <= 0x4Fu;
}
static int idle_is_beam_reg(uint32_t adr) {
    const uint8_t bank = (uint8_t)(adr >> 16);
    return (bank <= 0x3Fu || (bank >= 0x80u && bank <= 0xBFu)) && (uint16_t)adr >= 0x4210u && (uint16_t)adr <= 0x4212u;
}
static int idle_loop_cost(const IdleLoopEntry *e, const IdleLoopRegs *r,
                          IdleLoopCost *c) {
    const IdleLoopTable *t = s_idle_loops;
    if (e->n_steps == 0 || e->n_steps > IDLE_FF_MAX_STEPS) return 0;
    if (s_idle_ram_bytes) {
        /* a WRAM loop matched to its ROM source (idle_loop_find_ram): the guard is the bytes in WRAM equal to the ROM's, now */
        if (!g_snes->cart->rom || (uint64_t)e->rom_offset + e->len > g_snes->cart->romSize ||
            memcmp(s_idle_ram_bytes, g_snes->cart->rom + e->rom_offset, e->len) != 0)
            return 0;
    } else {
    const int64_t off = idle_loop_rom_offset(((uint32_t)r->pb << 16) | r->pc, e->len);
    if (off < 0 || (uint32_t)off != e->rom_offset ||
        idle_loop_hash(g_snes->cart->rom + off, e->len) != e->hash)
        return 0;
    }
    memset(c, 0, offsetof(IdleLoopCost, n_chip));   /* the chip fields after it are written before they are read */
    c->n_chip = 0; c->src = NULL; c->src_ram = 0; c->head = 0;
    c->n = e->n_steps;
    c->lap_ok = 1;
    for (int i = 0; i < c->n; i++) {
        const IdleLoopStep *s = &t->steps[e->first_step + (unsigned)i];
        unsigned cyc = s->cyc;
        uint32_t master = 0;
        const uint16_t pc = (uint16_t)(r->pc + s->off);
        if (i && c->lap_n < 16) c->lap_starts |= (uint16_t)(1u << c->lap_n);
        for (unsigned b = 0; b < s->len; b++) {
            const uint32_t fa = ((uint32_t)r->pb << 16) | (uint16_t)(pc + b);
            master += cpu_region_speed(fa);
            idle_lap_push(c, fa, cpu_region_speed(fa), 0);
        }
        unsigned pre_internal = 0;
        if ((s->flags & IDLE_STEP_DP) && (r->d & 0xFFu)) { cyc++; pre_internal++; }
        if (s->width) {
            uint32_t index = (s->flags & IDLE_STEP_INDEX_X) ? r->x
                           : (s->flags & IDLE_STEP_INDEX_Y) ? r->y : 0;
            if (r->xf) index &= 0xFFu;
            for (unsigned j = 0; j < s->width; j++) {
                uint32_t adr;
                switch (s->mode) {
                case SNES_MODE_DP: case SNES_MODE_DP_X: case SNES_MODE_DP_Y:
                    adr = (uint16_t)(r->d + s->operand + index + j);
                    break;
                case SNES_MODE_ABS: case SNES_MODE_ABS_X: case SNES_MODE_ABS_Y:
                    adr = ((((uint32_t)r->db << 16) | (uint16_t)s->operand) +
                           index + j) & 0xFFFFFFu;
                    break;
                case SNES_MODE_LONG: case SNES_MODE_LONG_X:
                    adr = (s->operand + index + j) & 0xFFFFFFu;
                    break;
                default:
                    return 0;
                }
                if (!bridge_read_is_stable(adr)) {
                    uint8_t cw_mask = 0;
                    const ChipWaitHook *cw_hook = NULL;
                    if (s_idle_cost_chip && !s_idle_cost_sa1 && !s_idle_cost_ports && !s_idle_cost_beam && c->n_chip < 2 && s->width == 1 &&
                        (cw_hook = cart_wait_find(g_snes->cart, adr, &cw_mask)) != NULL) {
                        c->chip[c->n_chip].step = (uint8_t)i; c->chip[c->n_chip].mask = cw_mask; c->chip[c->n_chip].adr = adr;
                        c->chip[c->n_chip].lead = master + 2u; c->chip[c->n_chip].hook = cw_hook; c->n_chip++;
                        c->src = s_idle_ram_bytes ? s_idle_ram_bytes : g_snes->cart->rom + e->rom_offset; c->src_ram = s_idle_ram_bytes != NULL; c->head = ((uint32_t)r->pb << 16) | r->pc;
                    } else
                    if (s_idle_cost_sa1 && !s_idle_cost_ports && !s_idle_cost_beam && idle_is_sa1_mem(adr) && c->n_sa1 < 4) {
                        c->sa1[c->n_sa1].lead = master + 2u; c->sa1[c->n_sa1].adr = adr; c->sa1[c->n_sa1].width = 1; c->n_sa1++;
                    } else
                    if (!((s_idle_cost_ports && bridge_is_apu_port(adr)) || (s_idle_cost_beam && idle_is_beam_reg(adr))) || c->n_port >= 4) { s_idle_unc_adr = adr; return 0; }
                    else {
                    c->port[c->n_port].step = (uint8_t)i;
                    c->port[c->n_port].port = (uint8_t)(adr & 3u);
                    c->port[c->n_port].adr = adr;
                    c->port[c->n_port].lead = master + 2u;   /* bus clocks before the access, as interp_bridge_access_lead */
                    c->n_port++;
                    }
                }
                master += cpu_region_speed(adr);
                if (j == 0) {   /* the internal cycles before the data: the direct-page penalty, an indexed page crossing */
                    if ((s->flags & IDLE_STEP_XCROSS) && r->xf && (((uint16_t)s->operand & 0xFFu) + index) > 0xFFu) pre_internal++;
                    for (unsigned q = 0; q < pre_internal; q++) idle_lap_push(c, 0, 6u, 1);
                }
                idle_lap_push(c, adr, cpu_region_speed(adr), 0);
            }
            if ((s->flags & IDLE_STEP_XCROSS) && r->xf &&
                (((uint16_t)s->operand & 0xFFu) + index) > 0xFFu)
                cyc++;
        }
        const unsigned bus = (unsigned)s->len + s->width;
        if (cyc < bus) return 0;
        master += (uint32_t)(cyc - bus) * 6u;
        if (cyc - bus < pre_internal && s->width) return 0;
        for (unsigned q = s->width ? pre_internal : 0; q < cyc - bus; q++) idle_lap_push(c, 0, 6u, 1);
        c->cyc[i] = (uint8_t)cyc;
        c->master[i] = master;
        c->iter_cycles += cyc;
        c->iter_master += master;
    }
    return 1;
}

/* The next clock where the beam's walk does something a skipped run of
 * instructions must not step over: one clock past the next H/V IRQ match,
 * where it latches (whether or not I is set), and, when a channel may run
 * HDMA, the next point where it stalls the CPU. UINT64_MAX when neither is
 * ahead. An interpreted step walks the beam after every opcode, so it meets
 * each of these at its own instruction boundary; a skip must stop short of
 * it, or end it step by step, to do the same. */
static uint64_t idle_beam_event(const Snes *snes, int hdma) {
    uint64_t bound = UINT64_MAX;
    if (snes->hIrqEnabled || snes->vIrqEnabled) {
        uint64_t match;
        if (snes_next_irq_master(snes, snes->beamMasterLast, &match) && match + 1u < bound)
            bound = match + 1u;
    }
    if (hdma) {
        const uint64_t stall = snes_next_beam_stall(snes);
        if (stall < bound) bound = stall;
    }
    return bound;
}

/* The master clock every skipped instruction boundary must stay before, or 0
 * when nothing may be skipped: the run's deadline; one clock past the next H/V
 * IRQ match, where the beam walk latches it (whether or not I is set: the
 * latch ends the walk there; snes_next_irq_master, as the frame driver's
 * next_irq_latch); and the next point where the beam walk may stall the CPU
 * for HDMA (snes_next_beam_stall), unless no channel runs HDMA. NMI is the
 * driver's: its deadline already sits at the field's end. The limit also stops
 * at the clock the cart's coprocessors are quiet until
 * (cart_coproc_quiet_until: no change the S-CPU can read, no IRQ). Refused
 * outright: DMA in progress, HDMA into the WRAM port, an IRQ already latched,
 * a beam the CPU clock is not synced to, a coprocessor that may change at
 * once. */
static uint64_t idle_loop_limit_ex(const CpuState *cpu, uint64_t deadline, int irq_only) {
    Snes *snes = g_snes;
    if (!snes || !snes->cart || !s_lle_master_deadline) return 0;
    const Cart *cart = snes->cart;
    /* irq_only: the loop reads nothing a coprocessor writes (the APU ports, the beam registers), so all a chip can do to it is
     * interrupt it: the chips' IRQ-line horizon (an SA-1 running with its S-CPU IRQ enables clear does not bound it), as the
     * block heads use it. */
    /* irq_only == 2: the caller runs the chip to its next write itself (the SA-1 poll wait): no chip horizon here. */
    const uint64_t quiet = irq_only == 2 ? UINT64_MAX : irq_only ? cart_coproc_irq_quiet_until(cart, cpu->master_cycles)
                                    : cart_coproc_quiet_until(cart, cpu->master_cycles);
    if (quiet <= cpu->master_cycles) return 0;
    int hdma = !snes->dma;           /* unknown: assume it may run */
    if (snes->dma) {
        if (snes->dma->dmaBusy) return 0;
        for (int c = 0; c < 8; c++) {
            const DmaChannel *ch = &snes->dma->channel[c];
            if (!ch->hdmaActive) continue;
            hdma = 1;
            if (ch->bAdr >= 0x7D && ch->bAdr <= 0x83) return 0;
        }
    }
    if (snes->beamMasterLast != cpu->master_cycles) return 0;
    if ((snes->hIrqEnabled || snes->vIrqEnabled) && snes->inIrq) return 0;
    uint64_t limit = deadline;
    if (quiet < limit) limit = quiet;
    const uint64_t event = idle_beam_event(snes, hdma);
    if (event < limit) limit = event;
    return limit;
}

/* A table loop reads only WRAM and ROM (idle_loop_cost refuses every other read that is not a declared port), so a coprocessor can only
 * interrupt it: on a board without an SA-1 the chips' IRQ-line horizon is the bound (irq_only). The SA-1 boards keep the full horizon. */
static uint64_t idle_loop_limit_to(const CpuState *cpu, uint64_t deadline) {
    const Snes *snes = g_snes;
    return idle_loop_limit_ex(cpu, deadline, snes && snes->cart && snes->cart->horizonIrqOnly ? 1 : 0);
}

static uint64_t idle_loop_limit(const CpuState *cpu) { return idle_loop_limit_to(cpu, s_lle_master_deadline); }

/* Charge whole iterations of `c` while every instruction boundary of the
 * iteration, and of `s_idle_ff_margin` more, stays before `limit`: per step
 * the cycles, the master clocks, the refresh stall and the APU's pending time
 * with its flush at the same threshold as an interpreted step. The CPU ends
 * where it began, at the loop head. Returns the iterations charged. */
extern void cpu_log_mark(const Cart *, CpuLogMark *) __attribute__((weak));
extern void cpu_log_cut_to(Cart *, const CpuLogMark *) __attribute__((weak));
static int s_sa1_poll_active;   /* idle_loop_charge is called by the SA-1 poll wait (sa1_poll_bridge.inc) */
static bool sa1_poll_board_ok(const CpuState *cpu);
static uint64_t sa1_poll_core(CpuState *cpu, const IdleLoopCost *c, uint64_t max_iterations, uint64_t *retry_at);
static uint64_t sa1_poll_run(CpuState *cpu, const IdleLoopCost *c, const Sa1Pattern *pat, const CpuLogMark *mark, uint64_t master0, uint64_t laps);
static uint64_t idle_loop_charge(CpuState *cpu, const IdleLoopCost *c,
                                 uint64_t limit, uint64_t max_iterations) {
    const uint64_t room = s_idle_ff_margin < 0 ? 0 :
        (uint64_t)(s_idle_ff_margin + 1) * (c->iter_master + IDLE_FF_REFRESH_CLOCKS);
    const int apu_pending =
        rtl_apu_extended_frame_timing() ||
        !interp_bridge_use_absolute_apu_timeline(
            rtl_apu_frame_timeline_active(), cart_has_sa1(g_snes->cart), false);
    const uint64_t master0 = cpu->master_cycles;
    uint64_t n = 0;
    /* A board whose coprocessor reads the S-CPU's log: the skipped laps are published as ONE repeat entry (cart_note_cpu_pattern_rep), so
     * they must be plain laps, with no refresh point in them (a refresh inside a lap is a stretch the stepped log places by its
     * cycles): the run stops before the next point, and the laps are charged exactly as many as were published. */
    Cart *const cart = g_snes->cart;
    if (cart && cart->logPublishes && cart->noteCpuPattern) {
        extern uint64_t g_refresh_charged_upto;
        if (!c->lap_ok || !c->lap_n || !snes_refresh_at_beam() || max_iterations == 0) return 0;
        /* The loop head's fetch is in the log already, before the halts the last instruction's end met (a DMA or HDMA stretch logged
         * after the predicted fetch): the clock stands that far behind the log, and the first cycle of what runs next is the one
         * that moves back to that entry (s_sa1_early_next, bridge_sa1_publish_cycle). A repeat entry laid from the clock would start
         * before the log's end: the head steps once, the skip comes at the next visit. */
        if (s_sa1_early_next) return 0;
        const uint64_t from = g_refresh_charged_upto < master0 ? g_refresh_charged_upto : master0 - 1u;
        const uint64_t point = snes_next_refresh(g_snes, from);
        if (point <= master0) return 0;
        if (point < limit) limit = point;
        if (master0 + room >= limit) return 0;
        uint64_t laps = (limit - room - master0 - 1u) / c->iter_master + 1u;
        if (laps > max_iterations) laps = max_iterations;
        Sa1Pattern pat;
        memset(&pat, 0, sizeof pat);
        pat.n = (uint8_t)c->lap_n;
        for (unsigned k = 0; k < c->lap_n; k++) { pat.len[k] = c->lap_len[k]; pat.mem[k] = c->lap_mem[k]; pat.own = (uint16_t)(pat.own + c->lap_len[k]); }
        pat.starts = c->lap_starts;
        pat.first_addr = c->lap_addr[0]; pat.last_addr = c->lap_addr[c->lap_n - 1u]; pat.addr = c->lap_addr;
        CpuLogMark sa1_mark;
        if (s_sa1_poll_active) cpu_log_mark(cart, &sa1_mark);
        cart_note_cpu_pattern_rep(cart, master0, &pat, (uint32_t)laps);
        max_iterations = laps;
        /* The SA-1 poll wait: the SA-1 runs on to its next write to what the loop reads, and the laps that cannot see it are the ones kept. */
        if (s_sa1_poll_active) { laps = sa1_poll_run(cpu, c, &pat, &sa1_mark, master0, laps); max_iterations = laps; if (!laps) return 0; }
    }
    while (n < max_iterations && cpu->master_cycles + room < limit) {
        for (int i = 0; i < c->n; i++) {
            BRIDGE_CHARGE_REPLAYED(cpu, c->cyc[i]);
            cpu_clock_charge(cpu, c->master[i]);
            snes_refresh_charge();
            if (apu_pending) {
                s_apu_pending_master += c->master[i];
                if (s_apu_pending_master >= bridge_bounce_flush_thresh()) {
                    snes_sync_master_clock(g_snes, cpu->master_cycles);
                    bridge_apu_flush(cpu);
                }
            }
        }
        n++;
    }
    if (n) {
        snes_sync_master_clock(g_snes, cpu->master_cycles);
        cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
        s_idle_ff_stats.skips++;
        s_idle_ff_stats.iterations += n;
        s_idle_ff_stats.steps += n * (uint64_t)c->n;
        s_idle_ff_stats.cycles += n * c->iter_cycles;
        s_idle_ff_stats.master_clocks += cpu->master_cycles - master0;
    }
    return n;
}

static uint64_t sw_compiled(CpuState *cpu, const IdleLoopEntry *e, const IdleLoopRegs *r, IdleLoopCost *c, uint64_t max_iterations);
/* The compiled tier's entry (docs/IDLE_POLL.md, "Where it runs"): `cpu`
 * stands at the head of a table loop whose previous iteration it has just
 * executed from this same state. Skips what may be skipped and returns the
 * iterations charged; execution continues at the head. */
uint64_t interp_bridge_idle_loop_ff(CpuState *cpu, uint32_t head_pc24,
                                    uint64_t max_iterations) {
    if (!s_idle_loops || cpu->emulation || !idle_loop_head_bit(head_pc24))
        return 0;
    const IdleLoopEntry *first;
    const unsigned n = idle_loop_find(head_pc24,
        (uint8_t)(((cpu->m_flag & 1u) << 1) | (cpu->x_flag & 1u)), &first);
    const IdleLoopRegs r = { cpu->PB, cpu->DB, (uint8_t)(cpu->m_flag & 1u),
                             (uint8_t)(cpu->x_flag & 1u), (uint16_t)head_pc24,
                             cpu->D, cpu->X, cpu->Y };
    for (unsigned k = 0; k < n; k++) {
        IdleLoopCost c;
        s_idle_unc_adr = 0;
        if (!idle_loop_cost(&first[k], &r, &c)) {
            /* a volatile read a chip hookup covers: the signal wait (signal_wait_bridge.inc) */
            const uint64_t w = sw_compiled(cpu, &first[k], &r, &c, max_iterations);
            if (w) return w;
            if (s_idle_unc_adr) desync_unc_note(head_pc24, s_idle_unc_adr, 0);
            continue;
        }
        /* Compiled code leaves the beam behind its clock; a back edge is an instruction boundary, where the walk is due to be synced
         * (as the port wait does). Running the whole edge-event set here instead perturbs the run (extra boundary marks). */
        if (g_snes && g_snes->beamMasterLast < cpu->master_cycles) snes_sync_master_clock(g_snes, cpu->master_cycles);
        const uint64_t limit = idle_loop_limit(cpu);
        return limit ? idle_loop_charge(cpu, &c, limit, max_iterations) : 0;
    }
    return 0;
}

static bool (*s_refresh_inplace)(uint64_t *next_deadline);   /* defined with its setter below */
#include "port_wait_bridge.inc"   /* the port wait: compiled poll loops wait on the SPC700's announced port writes */
#include "beam_wait_bridge.inc"   /* the beam wait: compiled poll loops on $4210-$4212 wait for the beam's next change */
#include "sa1_poll_bridge.inc"    /* the SA-1 poll wait: compiled poll loops on SA-1 memory wait for the SA-1's next write to it */
#include "signal_wait_bridge.inc"  /* the signal wait: poll loops on a lazy coprocessor's status byte wait for the chip's announcement (chip_wait.h) */

/* The interpreter's run-state ring (the quiescent detector's) and per-step
 * costs, kept for the last 64 steps of a whole-program run. */
typedef struct QuiescentState {
    uint32_t pc;
    uint16_t a, x, y, sp, dp;
    uint8_t db, k, c, z, v, n, i, d, mf, xf, e;
    uint64_t write_epoch;
    uint64_t continuous_read_epoch;
    uint64_t idle_live_epoch, volatile_read_epoch;
    long step;
    unsigned repeats, idle_repeats;
    uint64_t run;      /* run epoch that wrote this slot (see qring_at) */
    uint8_t bucket;    /* qbucket this state hashed to */
} QuiescentState;
/* What step `step` cost when it ran its opcode here. Every step records its
 * slot with its ring entry: -1 until the opcode's cost is in, so a step that
 * ran none here (a skip, a hook redirect, a bounce into compiled code) leaves
 * "no cost", never the cost of the step that used the slot before. */
typedef struct IdleStepCost { uint64_t master; long step; uint8_t cyc, open_bus; uint64_t run; } IdleStepCost;

/* Each _interp_run_core entry takes a fresh epoch instead of clearing the 64-slot
 * rings (about 8 KB): a slot whose `run` is not the current epoch reads as the
 * cleared state, all-zero states and steps of -1 ("no cost"). */
static uint64_t s_interp_run_epoch;
/* The two rings of one run. Runs nest (an AOT bounce can trap and re-enter), so
 * each nesting level has its own, in static storage: zeroed, so a slot never
 * written has run 0 and can never equal an epoch (they start at 1 and are 64-bit).
 * A run nested deeper than the pool uses a stack copy it clears. */
typedef struct RunRings { QuiescentState qring[64]; IdleStepCost idle_cost[64]; } RunRings;
#define RUN_RINGS_POOL 8
static RunRings s_run_rings_pool[RUN_RINGS_POOL];
static int s_run_rings_depth;
static const QuiescentState s_qring_empty;
static const IdleStepCost s_idle_cost_empty = { 0, -1, 0, 0, 0 };
static inline const QuiescentState *qring_at(const QuiescentState *ring, unsigned i,
                                             uint64_t run) {
    return ring[i & 63].run == run ? &ring[i & 63] : &s_qring_empty;
}
static inline const IdleStepCost *idle_cost_at(const IdleStepCost *cost, unsigned i,
                                               uint64_t run) {
    return cost[i & 63].run == run ? &cost[i & 63] : &s_idle_cost_empty;
}
static int quiescent_same_regs(const QuiescentState *a, const QuiescentState *b) {
    return a->pc == b->pc && a->a == b->a && a->x == b->x && a->y == b->y &&
           a->sp == b->sp && a->dp == b->dp && a->db == b->db && a->k == b->k &&
           a->c == b->c && a->z == b->z && a->v == b->v && a->n == b->n &&
           a->i == b->i && a->d == b->d && a->mf == b->mf && a->xf == b->xf &&
           a->e == b->e;
}

/* The interpreter's side. `steps` is the step about to run, at `pc`, a table
 * loop head reached by a backward branch; ring[steps & 63] holds its state.
 * The previous `period` steps must be one full interpreted iteration of the
 * table loop from the same state: same PCs, same per-step clocks as the
 * table's model, no write, no device read, at least one read the quiescent
 * detector counts as live (else that detector, not this, owns the loop) and no
 * declared idle poll or pre-opcode hook on the path. Returns the steps
 * skipped (whole iterations); 0 leaves the step to run normally. A skip whose
 * limit is too close sets *retry_at to that limit. */
static long bridge_idle_ff_interp(CpuState *cpu, const Interp816 *in,
                                  uint32_t pc, long steps, long step_cap,
                                  const QuiescentState *ring,
                                  const IdleStepCost *cost, uint64_t run,
                                  uint64_t *retry_at) {
    /* Compiled-resume records need no check (docs/IDLE_POLL.md, "Runtime
     * guards"): those above the loop's S wait until S reaches them, which a
     * wait loop never changes; one at or below it was taken or dropped at the
     * first step the loop ran at this S, before any iteration was seen. */
    if (in->e) return 0;
    /* Builds that observe every instruction (beam trace, debug server,
     * co-simulation) keep interpreting it. */
#if SNESRECOMP_TRACE || defined(SNES_COSIM)
    return 0;
#endif
    const QuiescentState *now = qring_at(ring, (unsigned)steps, run);
    if (now->step != steps || now->pc != pc) return 0;
    const IdleLoopEntry *first;
    const unsigned n = idle_loop_find(pc, (uint8_t)((in->mf << 1) | in->xf), &first);
    for (unsigned k = 0; k < n; k++) {
        const IdleLoopEntry *e = &first[k];
        const long period = e->n_steps;
        if (steps < period || period > 63) continue;
        const QuiescentState *old = qring_at(ring, (unsigned)(steps - period), run);
        if (old->step != steps - period || !quiescent_same_regs(old, now) ||
            old->write_epoch != now->write_epoch)
            continue;
        const IdleLoopRegs r = { in->k, in->db, in->mf, in->xf, (uint16_t)pc,
                                 in->dp, in->x, in->y };
        IdleLoopCost c;
        /* A beam-status loop ($4210-$4212, the beam wait) reads one volatile register per read of the lap; any other volatile
         * read keeps the loop stepping. */
        s_idle_cost_beam = 1;
        s_idle_unc_adr = 0;
        int costed = idle_loop_cost(e, &r, &c);
        s_idle_cost_beam = 0;
        /* A loop on SA-1 memory (one volatile read per lap, the SA-1 poll wait, sa1_poll_bridge.inc). */
        int sa1poll = 0;
        if (!costed) s_sp_stats.interp_seen++;
        if (!costed && sa1_poll_board_ok(cpu)) {
            s_sp_stats.interp_board++;
            s_idle_cost_sa1 = 1;
            costed = idle_loop_cost(e, &r, &c);
            s_idle_cost_sa1 = 0;
            sa1poll = costed && c.n_sa1 > 0;
            if (sa1poll) s_sp_stats.interp_costed++;
            if (costed && !sa1poll) costed = 0;
        }
        /* A loop on a coprocessor's status byte (the signal wait, signal_wait_bridge.inc). */
        int chipwait = 0;
        if (!costed && sw_board_ok(cpu)) {
            s_sw_stats.interp_seen++;
            s_idle_cost_chip = 1;
            costed = idle_loop_cost(e, &r, &c);
            s_idle_cost_chip = 0;
            chipwait = costed && c.n_chip > 0;
            if (costed && !chipwait) costed = 0;
        }
        if (!costed) { if (s_idle_unc_adr) desync_unc_note(pc, s_idle_unc_adr, 1); continue; }
        if (chipwait) {
            if (now->volatile_read_epoch - old->volatile_read_epoch != c.n_chip) continue;
            const uint64_t live = now->continuous_read_epoch - old->continuous_read_epoch;
            const uint64_t idle_live = now->idle_live_epoch - old->idle_live_epoch;
            int same = 1;
            for (long j = 0; j < period && same; j++) {
                const IdleLoopStep *st = &s_idle_loops->steps[e->first_step + (unsigned)j];
                const uint32_t at = (pc & 0xFF0000u) | (uint16_t)(pc + st->off);
                const QuiescentState *q = qring_at(ring, (unsigned)(steps - period + j), run);
                const IdleStepCost *sc = idle_cost_at(cost, (unsigned)(steps - period + j), run);
                if (q->step != steps - period + j || q->pc != at || sc->step != q->step) same = 0;
                else if (sc->cyc != c.cyc[j] || sc->master != c.master[j]) { s_idle_ff_stats.model_mismatches++; same = 0; }
                else if (s_pre_opcode_hook_count && (s_pre_opcode_hook_bits[(at & 0xFFFFu) >> 3] >> (at & 7)) & 1u) same = 0;
                else if (s_idle_poll_count && bridge_is_idle_poll(at)) same = 0;
            }
            if (!same) continue;
            const long left = step_cap - steps - period - 1;
            if (left < period) return 0;
            const uint64_t it = sw_core(cpu, e, &c, (uint64_t)(left / period), retry_at);
            if (!it) return 0;
            s_interp_volatile_read_epoch += it * c.n_chip;
            s_interp_continuous_read_epoch += it * live;
            s_interp_idle_live_epoch += it * idle_live;
            return (long)(it * (uint64_t)period);
        }
        if (sa1poll) {
            if (now->volatile_read_epoch - old->volatile_read_epoch != c.n_sa1) continue;
            const uint64_t live = now->continuous_read_epoch - old->continuous_read_epoch;
            const uint64_t idle_live = now->idle_live_epoch - old->idle_live_epoch;
            int same = 1;
            for (long j = 0; j < period && same; j++) {
                const IdleLoopStep *st = &s_idle_loops->steps[e->first_step + (unsigned)j];
                const uint32_t at = (pc & 0xFF0000u) | (uint16_t)(pc + st->off);
                const QuiescentState *q = qring_at(ring, (unsigned)(steps - period + j), run);
                const IdleStepCost *sc = idle_cost_at(cost, (unsigned)(steps - period + j), run);
                if (q->step != steps - period + j || q->pc != at || sc->step != q->step) same = 0;
                else if (sc->cyc != c.cyc[j] || sc->master != c.master[j]) { s_idle_ff_stats.model_mismatches++; same = 0; }
                else if (s_pre_opcode_hook_count && (s_pre_opcode_hook_bits[(at & 0xFFFFu) >> 3] >> (at & 7)) & 1u) same = 0;
                else if (s_idle_poll_count && bridge_is_idle_poll(at)) same = 0;
            }
            if (!same) continue;
            const long left = step_cap - steps - period - 1;
            if (left < period) return 0;
            const uint64_t it = sa1_poll_core(cpu, &c, (uint64_t)(left / period), retry_at);
            if (!it) return 0;
            s_interp_volatile_read_epoch += it * c.n_sa1;
            s_interp_continuous_read_epoch += it * live;
            s_interp_idle_live_epoch += it * idle_live;
            return (long)(it * (uint64_t)period);
        }
        const int beam = c.n_port > 0 && bw_enabled();
        if (c.n_port && !beam) continue;
        if (beam ? now->volatile_read_epoch - old->volatile_read_epoch != c.n_port
                 : old->volatile_read_epoch != now->volatile_read_epoch)
            continue;
        const uint64_t live = now->continuous_read_epoch - old->continuous_read_epoch;
        const uint64_t idle_live = now->idle_live_epoch - old->idle_live_epoch;
        if (!live) continue;       /* a poll the quiescent detector owns ($4210, $4211) stays its: the compiled tier's beam wait covers it */
        int same = 1;
        for (long j = 0; j < period && same; j++) {
            const IdleLoopStep *st = &s_idle_loops->steps[e->first_step + (unsigned)j];
            const uint32_t at = (pc & 0xFF0000u) | (uint16_t)(pc + st->off);
            const QuiescentState *q = qring_at(ring, (unsigned)(steps - period + j), run);
            const IdleStepCost *sc = idle_cost_at(cost, (unsigned)(steps - period + j), run);
            if (q->step != steps - period + j || q->pc != at ||
                sc->step != q->step)
                same = 0;     /* not one interpreted iteration */
            else if (sc->cyc != c.cyc[j] || sc->master != c.master[j]) {
                s_idle_ff_stats.model_mismatches++;
                same = 0;
            } else if (s_pre_opcode_hook_count &&
                       (s_pre_opcode_hook_bits[(at & 0xFFFFu) >> 3] >> (at & 7)) & 1u)
                same = 0;
            else if (s_idle_poll_count && bridge_is_idle_poll(at))
                same = 0;
        }
        if (!same) continue;
        const long left = step_cap - steps - period - 1;
        if (beam) {
            /* The beam wait (beam_wait_bridge.inc): the epochs of the skipped laps' reads are advanced inside. */
            if (left < period) return 0;
            const uint64_t it = bw_core(cpu, e, &c, (uint64_t)(left / period), 1, retry_at);
            if (!it) return 0;
            (void)live; (void)idle_live;
            return (long)(it * (uint64_t)period);
        }
        const uint64_t limit = idle_loop_limit(cpu);
        if (!limit) return 0;
        if (left < period) return 0;
        const uint64_t it = idle_loop_charge(cpu, &c, limit, (uint64_t)(left / period));
        if (!it) {
            if (!s_sa1_early_next) *retry_at = limit;   /* not for a skip put off until the first cycle that follows the halts has run: the next lap */
            return 0;
        }
        s_interp_continuous_read_epoch += it * live;
        s_interp_idle_live_epoch += it * idle_live;
        return (long)(it * (uint64_t)period);
    }
    return 0;
}

bool interp_bridge_guest_scope_idle(void) {
    return !s_interp_bridge_depth && !s_lle_sched_depth &&
           !s_interp_bounce_owner_depth && !s_lle_unwind_active;
}
void interp_bridge_guest_scope_unwind(void) {
    s_interp_bridge_depth = s_lle_sched_depth = 0;
    s_run_rings_depth = 0; /* the unwound runs skipped their wrappers' decrement */
    s_interp_bounce_owner_depth = 0;
    s_interp_bounce_recomp_base = -1;
    s_interp_owner_exit_s = 0;
    s_interp_owner_exit_valid = s_interp_owner_is_scheduler = 0;
    s_sched_yield_pc = s_sched_yield_flag_addr = s_sched_yield_flag_value = 0;
    s_lle_unwind_active = s_lle_unwind_owner_depth = 0;
    s_lle_unwind_pc24 = 0;
    s_lle_unwind_is_deadline = s_lle_next_unwind_is_deadline = 0;
    s_aot_resume_n = 0;
    g_interp_wlog_pc24 = 0;
}

/* Debug lever (SNESRECOMP_LLE_INTERP_TARGET_FILE): a file of hex PC24s, one per
 * line, each forced to the byte interpreter instead of its AOT body. Unbounded
 * (unlike the 16-slot programmatic list) so a whole seeded root set can be
 * disabled at once for structural-vs-execution bisection, editable between runs
 * with no rebuild. Sorted for bsearch; masked to 24 bits. */
static uint32_t *s_interp_file_targets;
static size_t    s_interp_file_count;
static int interp_file_target_cmp(const void *a, const void *b) {
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}
/* Lazy-load the SNESRECOMP_LLE_INTERP_TARGET_FILE set (idempotent). Shared by
 * the interp->AOT bounce gate and the AOT body-entry guard (rtl_aot_node_denied),
 * so the set is populated no matter which fires first. */
static void ensure_interp_file_targets_loaded(void) {
    static int s_loaded;
    if (s_loaded) return;
    s_loaded = 1;
    const char *fp = getenv("SNESRECOMP_LLE_INTERP_TARGET_FILE");
    if (!fp || !*fp) return;
    FILE *f = fopen(fp, "r");
    if (!f) return;
    size_t cap = 256, n = 0;
    uint32_t *arr = (uint32_t *)malloc(cap * sizeof *arr);
    char line[64];
    while (arr && fgets(line, sizeof line, f)) {
        char *end = NULL;
        unsigned long pc = strtoul(line, &end, 16);
        if (end == line) continue;
        if (n == cap) {
            cap *= 2;
            uint32_t *g = (uint32_t *)realloc(arr, cap * sizeof *arr);
            if (!g) break;
            arr = g;
        }
        arr[n++] = (uint32_t)(pc & 0xFFFFFFu);
    }
    fclose(f);
    if (arr && n) {
        qsort(arr, n, sizeof *arr, interp_file_target_cmp);
        s_interp_file_targets = arr;
        s_interp_file_count = n;
    } else {
        free(arr);
    }
}

/* AOT body-entry guard: generated variant bodies (when emitted with the
 * SNESRECOMP_EMIT_AOT_DENY_GATE codegen flag) call this at the prologue and
 * tier down to the interpreter if their PC is in the deny set. Unlike the
 * interp->AOT bounce gate, this fires for EVERY entry path (direct call, tail,
 * dispatch, alias), so a subset can be soundly disabled for bisection. */
int rtl_aot_node_denied(uint32 pc24) {
    ensure_interp_file_targets_loaded();
    if (!s_interp_file_count) return 0;
    uint32_t key = (uint32_t)pc24 & 0xFFFFFFu;
    return bsearch(&key, s_interp_file_targets, s_interp_file_count,
                   sizeof key, interp_file_target_cmp) != NULL;
}

/* ── Always-on LLE resume-PC ring ──────────────────────────────────────
 * There is ONE resume PC (s_lle_resume_pc24) and one pending unwind PC
 * (s_lle_unwind_pc24), and more than a dozen sites that write them. When a
 * poll deep inside a routine yields, the PC it records can be overwritten by
 * a later yield on the way out (the scheduler's own WaitForNMI, say), and the
 * guest then resumes somewhere that never finishes the abandoned routine --
 * anything that routine held behind a PHP is lost. Telling "the inner PC was
 * never recorded" from "it was recorded and then clobbered" needs the history
 * of every assignment, old -> new, with the site that made it.
 *
 * Every write goes through lle_resume_set()/lle_unwind_arm() and lands here,
 * continuously, in every build: a late observer reads it backward (debug
 * server `resume_ring`, or the interp dump at a halt/trap) instead of
 * deciding before the run which assignments to print. */
#define INTERP_RESUME_RING_LEN 1024
static InterpResumeEvent g_resume_ring[INTERP_RESUME_RING_LEN];
static uint64_t g_resume_ring_n = 0;

static const char *const k_resume_site_names[INTERP_RESUME_SITE_COUNT] = {
    [INTERP_RESUME_SITE_IRQ_PENDING]     = "irq_pending",
    [INTERP_RESUME_SITE_DEADLINE]        = "deadline",
    [INTERP_RESUME_SITE_D9_IRQ]          = "d9_irq",
    [INTERP_RESUME_SITE_D9_DEADLINE]     = "d9_deadline",
    [INTERP_RESUME_SITE_QUIESCENT]       = "quiescent",
    [INTERP_RESUME_SITE_STABLE_POLL]     = "stable_poll",
    [INTERP_RESUME_SITE_JOYPAD_WAIT]     = "joypad_wait",
    [INTERP_RESUME_SITE_NESTED_HANDOFF]  = "nested_handoff",
    [INTERP_RESUME_SITE_YIELD_FLAG]      = "yield_flag",
    [INTERP_RESUME_SITE_WAI]             = "wai",
    [INTERP_RESUME_SITE_DEADLINE_UNWIND] = "deadline_unwind",
    [INTERP_RESUME_SITE_YIELD_UNWIND]    = "yield_unwind",
    [INTERP_RESUME_SITE_YIELD_PRIMITIVE] = "yield_primitive",
    [INTERP_RESUME_SITE_STEP_CAP]        = "step_cap",
    [INTERP_RESUME_SITE_EXTERNAL]        = "external",
    [INTERP_RESUME_SITE_ROLLBACK]        = "rollback",
};
static const char *const k_resume_kind_names[] = {
    "set", "unwind_arm", "unwind_consume", "restore",
};

const char *interp_bridge_resume_site_name(int site) {
    return (site >= 0 && site < INTERP_RESUME_SITE_COUNT &&
            k_resume_site_names[site]) ? k_resume_site_names[site] : "?";
}
const char *interp_bridge_resume_kind_name(int kind) {
    return (kind >= 0 &&
            kind < (int)(sizeof k_resume_kind_names / sizeof *k_resume_kind_names))
               ? k_resume_kind_names[kind] : "?";
}

static void resume_ring_note(int site, int kind, uint32_t old_pc24,
                             uint32_t new_pc24, uint16_t sp) {
    extern int snes_frame_counter;
    InterpResumeEvent *e =
        &g_resume_ring[g_resume_ring_n++ & (INTERP_RESUME_RING_LEN - 1)];
    e->old_pc24 = old_pc24 & 0xFFFFFFu;
    e->new_pc24 = new_pc24 & 0xFFFFFFu;
    e->frame = snes_frame_counter;
    e->sp = sp;
    e->site = (uint8_t)site;
    e->kind = (uint8_t)kind;
    e->bridge_depth = (int8_t)s_interp_bridge_depth;
    e->sched_depth = (int8_t)s_lle_sched_depth;
}

uint64_t interp_bridge_resume_total(void) { return g_resume_ring_n; }
int interp_bridge_resume_capacity(void) { return INTERP_RESUME_RING_LEN; }
int interp_bridge_resume_get(uint64_t seq, InterpResumeEvent *out) {
    if (!out || seq >= g_resume_ring_n ||
        g_resume_ring_n - seq > INTERP_RESUME_RING_LEN)
        return 0;
    *out = g_resume_ring[seq & (INTERP_RESUME_RING_LEN - 1)];
    return 1;
}

void interp_bridge_dump_resume_ring(int n, FILE *out) {
    if (!out) out = stderr;
    const uint64_t have = g_resume_ring_n < INTERP_RESUME_RING_LEN
                              ? g_resume_ring_n : INTERP_RESUME_RING_LEN;
    if (n <= 0 || (uint64_t)n > have) n = (int)have;
    fprintf(out, "[interp_resume] last %d resume-PC writes (of %llu total):\n",
            n, (unsigned long long)g_resume_ring_n);
    for (uint64_t seq = g_resume_ring_n - (uint64_t)n; seq < g_resume_ring_n; seq++) {
        const InterpResumeEvent *e =
            &g_resume_ring[seq & (INTERP_RESUME_RING_LEN - 1)];
        fprintf(out, "  f%-6d %-15s %-14s $%06X -> $%06X sp=%04X depth=%d sched=%d\n",
                e->frame, interp_bridge_resume_site_name(e->site),
                interp_bridge_resume_kind_name(e->kind),
                (unsigned)e->old_pc24, (unsigned)e->new_pc24, (unsigned)e->sp,
                (int)e->bridge_depth, (int)e->sched_depth);
    }
}

/* Publish the PC the owning scheduler resumes at. */
static void lle_resume_set(uint32_t pc24, int site, uint16_t sp) {
    resume_ring_note(site, INTERP_RESUME_KIND_SET, s_lle_resume_pc24, pc24, sp);
    s_lle_resume_pc24 = pc24;
}

/* Arm a yield unwind that an outer frame consumes (resumes at pc24). */
static void lle_unwind_arm(uint32_t pc24, int owner_depth, int is_deadline,
                           int site, uint16_t sp) {
    resume_ring_note(site, INTERP_RESUME_KIND_UNWIND_ARM,
                     s_lle_unwind_active ? s_lle_unwind_pc24 : 0, pc24, sp);
    s_lle_unwind_active = 1;
    s_lle_unwind_pc24 = pc24 & 0xFFFFFFu;
    s_lle_unwind_owner_depth = owner_depth;
    s_lle_unwind_is_deadline = is_deadline;
}

int interp_bridge_in_lle_scheduler(void) { return s_lle_sched_depth > 0; }
/* A hardware wait can be reached inside an AOT body's nested fallback, not
 * just in the outer scheduler. Preserve the guest continuation and hand it
 * outward through the existing paired-call unwind until the host can run. */
static int bridge_cooperative_yield(CpuState *cpu, const Interp816 *in,
                                    uint32_t pc24, uint32_t yield_pc,
                                    int site) {
    if (yield_pc) {
        lle_resume_set(pc24, site, in->sp);
    } else {
        lle_unwind_arm(pc24, s_interp_bridge_depth - 1, 0, site, in->sp);
    }
    sync_interp_to_cpu(in, cpu);
    bridge_apu_flush(cpu);
    return 1;
}
uint32 interp_bridge_lle_resume_pc(void) { return s_lle_resume_pc24; }
/* Where the last RTI executed under the bridge returned to (interpreted or compiled): the PC a handler run to its RTI
 * ended at. s_lle_resume_pc24 is the owner's stop PC and says nothing about a handler run inside a running frame. */
static uint32_t s_last_rti_pc24;
uint32_t interp_bridge_last_rti_pc24(void) { return s_last_rti_pc24; }
int interp_bridge_lle_unwind_pending(void) { return s_lle_unwind_active; }
void interp_bridge_set_lle_resume_pc(uint32_t pc) {
    lle_resume_set(pc, INTERP_RESUME_SITE_EXTERNAL, 0);
}

/* ── rollback state (see interp_bridge.h) ─────────────────────────────── */

/* Interrupt poll timing (interp_bridge.h, interp_bridge_irq_poll_sampled).
 * The 65816 samples IRQ/NMI at the start of each instruction's last cycle.
 * CLI, SEI, REP, SEP and PLP change I in that last cycle, so their poll sees
 * the I from before them: after CLI a pending IRQ waits for one more
 * instruction, and after SEI one pending at its poll is still taken. RTI
 * restores P before its last cycle and every other instruction leaves I
 * alone: their poll sees the live I. The record is stamped with cpu->cycles
 * at the end of the instruction that made it, so it applies only at the
 * boundary right after that instruction: any later instruction or interrupt
 * entry moves the counter on. state: 0 none, 1 the poll saw I clear, 2 set. */
#define s_irq_poll_cycles g_irq_poll_cycles
#define s_irq_poll_state g_irq_poll_state

void interp_bridge_irq_poll_sampled(CpuState *cpu, uint8 i) {
    s_irq_poll_cycles = cpu->cycles;
    s_irq_poll_state = i ? 2u : 1u;
}

static uint8_t irq_poll_i(const CpuState *cpu, uint8_t live_i) {
    if (s_irq_poll_state && s_irq_poll_cycles == cpu->cycles)
        return s_irq_poll_state == 2u;
    return live_i;
}

uint8 interp_bridge_irq_poll_i(const CpuState *cpu) {
    return irq_poll_i(cpu, cpu->_flag_I);
}

void interp_bridge_irq_poll_reset(void) { s_irq_poll_state = 0; }

/* The instructions that write I in their last cycle (bsnes: CLI/SEI are
 * instructionClearFlag/SetFlag, REP/SEP instructionResetP/SetP, PLP
 * instructionPullP; each polls with its `L` before the write). */
static int irq_poll_sees_old_i(uint8_t op) {
    return op == 0x58 || op == 0x78 || op == 0xC2 || op == 0xE2 || op == 0x28;
}

typedef struct {
    uint32_t magic;
    uint64_t apu_pending_master;
    uint64_t write_epoch;
    uint64_t continuous_read_epoch;
    uint64_t dynamic_progress_epoch;
    uint64_t bus_master;
    unsigned bus_cycles;
    int      bus_timing_active;
    uint32_t lle_resume_pc24;
    int      lle_wai_yield;
    uint64_t lle_master_deadline;
    BridgeDynamicValue dynamic_values[64];
    /* The interrupt poll the last instruction made (irq_poll_i). Appended:
     * the residue zero-fills the blob, so an older state loads as "none". */
    uint64_t irq_poll_cycles;
    uint32_t irq_poll_state;
} InterpBridgeRbState;

#define INTERP_BRIDGE_RB_MAGIC 0x49425253u /* 'IBRS' */
_Static_assert(sizeof(InterpBridgeRbState) <= INTERP_BRIDGE_STATE_CAPACITY,
               "increase the public bridge state capacity");

bool interp_bridge_rb_state_valid(const void *in, size_t size) {
    if (!in || size != sizeof(InterpBridgeRbState)) return false;
    InterpBridgeRbState state;
    memcpy(&state, in, sizeof state);
    if (state.magic != INTERP_BRIDGE_RB_MAGIC ||
        state.apu_pending_master > UINT32_MAX ||
        state.bus_cycles > UINT16_MAX ||
        (state.bus_timing_active != 0 && state.bus_timing_active != 1) ||
        (state.lle_wai_yield != 0 && state.lle_wai_yield != 1) ||
        state.lle_resume_pc24 > 0xffffffu || state.irq_poll_state > 2) return false;
    for (unsigned i = 0; i < 64; ++i)
        if (state.dynamic_values[i].valid > 1 ||
            (state.dynamic_values[i].valid &&
             state.dynamic_values[i].address > 0xffffffu)) return false;
    return true;
}

size_t interp_bridge_rb_state_size(void) { return sizeof(InterpBridgeRbState); }

void interp_bridge_rb_state_save(void *out) {
    InterpBridgeRbState *s = (InterpBridgeRbState *)out;
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->magic                  = INTERP_BRIDGE_RB_MAGIC;
    s->apu_pending_master     = s_apu_pending_master;
    s->write_epoch            = g_interp_bridge_write_epoch;
    s->continuous_read_epoch  = s_interp_continuous_read_epoch;
    s->dynamic_progress_epoch = s_interp_dynamic_progress_epoch;
    s->bus_master             = s_interp_bus_master;
    s->bus_cycles             = s_interp_bus_cycles;
    s->bus_timing_active      = s_interp_bus_timing_active;
    s->lle_resume_pc24        = s_lle_resume_pc24;
    s->lle_wai_yield          = s_lle_wai_yield;
    s->lle_master_deadline    = s_lle_master_deadline;
    s->irq_poll_cycles        = s_irq_poll_cycles;
    s->irq_poll_state         = (uint32_t)s_irq_poll_state;
    memcpy(s->dynamic_values, s_bridge_dynamic_values,
           sizeof(s->dynamic_values));
}

void interp_bridge_rb_state_clear_host_history(void *blob) {
    InterpBridgeRbState *s = (InterpBridgeRbState *)blob;
    if (!s || s->magic != INTERP_BRIDGE_RB_MAGIC) return;
    s->write_epoch = s->continuous_read_epoch = s->dynamic_progress_epoch = 0;
    memset(s->dynamic_values, 0, sizeof(s->dynamic_values));
    /* The bus-timing counters are the scratch of the instruction being interpreted (zeroed where the next one starts):
     * between instructions they hold whatever the last interpreted instruction left, which a compiled run does not
     * produce. Not machine state, so a state does not carry them (rule 5). */
    if (!s->bus_timing_active) { s->bus_master = 0; s->bus_cycles = 0; }
}

static void bridge_alog_drop(void);
void interp_bridge_log_restart(void) {
    bridge_alog_drop();
    s_ses_active = s_ses_next_known = s_ses_next_done = s_ses_more = false;
    s_sa1_refresh_pending = false;
    s_sa1_early_next = 0;
    s_ses_end = 0;
}
void interp_bridge_rb_state_load(const void *in) {
    const InterpBridgeRbState *s = (const InterpBridgeRbState *)in;
    if (!s || s->magic != INTERP_BRIDGE_RB_MAGIC)
        return;
    s_apu_pending_master          = s->apu_pending_master;
    g_interp_bridge_write_epoch   = s->write_epoch;
    s_interp_continuous_read_epoch = s->continuous_read_epoch;
    s_interp_dynamic_progress_epoch = s->dynamic_progress_epoch;
    s_interp_bus_master           = s->bus_master;
    s_interp_bus_cycles           = s->bus_cycles;
    s_interp_bus_timing_active    = s->bus_timing_active;
    /* Rollback loads can run many times a frame under netplay; only a load
     * that actually moves the resume PC is worth a slot. */
    if (s->lle_resume_pc24 != s_lle_resume_pc24)
        resume_ring_note(INTERP_RESUME_SITE_ROLLBACK, INTERP_RESUME_KIND_RESTORE,
                         s_lle_resume_pc24, s->lle_resume_pc24, 0);
    s_lle_resume_pc24             = s->lle_resume_pc24;
    s_lle_wai_yield               = s->lle_wai_yield;
    s_lle_master_deadline         = s->lle_master_deadline;
    s_irq_poll_cycles             = s->irq_poll_cycles;
    s_irq_poll_state              = s->irq_poll_state;
    s_aot_resume_n                = 0; /* host-side frames; the restored guest may not have them */
    bridge_alog_drop();                /* a compiled instruction not yet in the SA-1's log belongs to the replaced timeline */
    memcpy(s_bridge_dynamic_values, s->dynamic_values,
           sizeof(s_bridge_dynamic_values));
}

int interp_bridge_lle_took_wai(void) {
    const int v = s_lle_wai_yield;
    s_lle_wai_yield = 0;
    return v;
}
/* The last yield was a quiescent read-only spin (stable CPU/memory state)
 * rather than a WAI. Whole-program LLE games that block on NMI by polling
 * $4210 (Star Ocean's $00:F6F5 wait) yield this way; the frame driver needs
 * to distinguish it from IRQ/deadline returns so it can deliver the vblank
 * NMI to a blocked game the same way it does after a WAI. */
int interp_bridge_lle_took_quiescent(void) {
    const int v = s_lle_quiescent_yield;
    s_lle_quiescent_yield = 0;
    return v;
}
void interp_bridge_set_master_deadline(uint64_t master_clock) {
    s_lle_master_deadline = master_clock;
    CPU_AOT_EDGE_RESET();
}
static int (*s_edge_irq_hook)(uint32_t edge_pc24, uint64_t *next_deadline, uint32_t *redirect_pc24);
static uint64_t s_edge_irq_n;
static uint32_t s_edge_redirect_pc24;
static int s_edge_redirect_valid;
void interp_bridge_set_edge_irq_hook(int (*hook)(uint32_t, uint64_t *, uint32_t *)) { s_edge_irq_hook = hook; }
uint64_t interp_bridge_edge_irq_count(void) { return s_edge_irq_n; }
static bool (*s_refresh_inplace)(uint64_t *next_deadline);
static uint64_t s_refresh_inplace_n;
void interp_bridge_set_refresh_inplace_hook(bool (*hook)(uint64_t *next_deadline)) { s_refresh_inplace = hook; }
uint64_t interp_bridge_refresh_inplace_count(void) { return s_refresh_inplace_n; }
void interp_bridge_set_irq_deadline(uint64_t (*next_latch)(void)) {
    s_irq_next_latch = next_latch;
    CPU_AOT_EDGE_RESET();
    s_aot_boundary_marked = 0;
    s_irq_cart_line = g_snes && g_snes->cart && (g_snes->cart->sa1 || g_snes->cart->coprocIrq);
}

/* H/V IRQ deadline (interp_bridge.h). Only the poll that directly follows a
 * region-paced instruction boundary takes it: there master_cycles is the
 * exact clock of that boundary. The bridge's own boundary call after a paired
 * bounce is followed by interpreted opcodes, which charge clocks before any
 * compiled poll, so its mark never matches. */
static int irq_deadline_hit(const CpuState *cpu) {
    if (!s_irq_next_latch)
        return 0;
    const int at_boundary = s_aot_boundary_marked &&
                            cpu->master_cycles == s_aot_boundary_master;
    s_aot_boundary_marked = 0;
    if (s_irq_hold) {
        if (cpu->master_cycles == s_irq_hold_master)
            return 0;
        s_irq_hold = 0;
    }
    if (!at_boundary || !g_snes || irq_poll_i(cpu, cpu->_flag_I))
        return 0;
    if (g_snes->inIrq)
        return 1;
    const uint64_t latch = s_irq_next_latch();
    if (latch != 0 && cpu->master_cycles >= latch)
        return 1;
    /* A coprocessor's line, as the interpreter's boundary check (interp_bridge_run) takes it: the chip is brought to this
     * boundary's clock (the interpreter syncs after every instruction), then the line is read. The lazy chips run only if
     * they could have raised it (cart_coproc_irq_pending); the SA-1's read catches up only with an enable set. One
     * flag test on a cartridge without such a line. */
    if (__builtin_expect(s_irq_cart_line, 0)) {
        Cart *cart = g_snes->cart;
        cart_sync_coprocessors(cart, cpu->master_cycles);
        const int polled = cart_coproc_irq_pending(cart) || (cart->sa1 && sa1_cpu_irq_pending(cart->sa1));
        if (cart_link_decide(cart, cpu->master_cycles, polled))   /* the chip's announced line, consumed at this boundary (the polled one decides unless SNESRECOMP_TWO_WAY=2) */
            return 1;
    }
    return 0;
}

/* Compiled resume (generate --aot-resume; SNESRECOMP_AOT_RESUME=0
 * at run time turns it off). A deadline unwinds every compiled frame of the
 * bounce it hits, and the scheduler used to interpret the rest of each: the
 * suspended routine and, after its RTS, its callers, until the next call
 * bounced. Instead the unwind records each abandoned frame (innermost last):
 * the S at which it continues and its own entry S and return contract. When
 * the scheduler's run reaches a record's S -- at once for the innermost, after
 * the callee's return for the others -- it re-enters that frame in compiled
 * code at the instruction it is at (cpu_dispatch_resume_paired), and the
 * frame's RTS/RTL host-returns to the scheduler as a bounced call's does.
 * Compiled code charges and checks the deadline per instruction exactly as the
 * interpreter does (region-paced code), so which tier runs an instruction does not
 * change the run. Records whose frame is gone (S above them) are dropped. */
typedef struct AotResumeRec {
    uint32_t pc;      /* the instruction to resume at; 0 = wherever the return lands */
    uint16_t s;       /* S at which the frame continues */
    uint16_t entry_s; /* the frame's entry S: its return frame is at entry_s + 1 */
    uint8_t hrv;      /* its return contract: 2 = JSR frame, 3 = JSL frame */
    /* The variant the frame was running: its code after an instruction
     * follows from its own entry (a PLP restores the flags its entry pushed),
     * so another variant holding the same (pc, m, x) can continue differently.
     * NULL (unknown) does not resume. */
    RecompReturn (*fn)(CpuState *);
} AotResumeRec;
#define AOT_RESUME_RECS 64
static AotResumeRec s_aot_resume[AOT_RESUME_RECS];
static int s_aot_resume_n;
/* One instruction handed back by this guest call chain, or all ones. */
static uint32_t s_aot_resume_skip = 0xFFFFFFFFu;

/* Live host progress, never part of a suspended guest's call-control state. */
static uint64_t s_native_host_resume_epoch;

void interp_bridge_with_host_context(CpuState *cpu, void (*host)(void *), void *argument) {
    /* Pending guest time is shared with the host/NMI/other tasks, unlike the
     * suspended fiber's call-control metadata. Settle it, never snapshot it. */
    bridge_apu_flush(cpu);
    const int depth=s_interp_bridge_depth, sched_depth=s_lle_sched_depth;
    const int bounce_depth=s_interp_bounce_owner_depth, bounce_base=s_interp_bounce_recomp_base;
    const uint16_t owner_s=s_interp_owner_exit_s, flag_addr=s_sched_yield_flag_addr;
    const int owner_valid=s_interp_owner_exit_valid, owner_sched=s_interp_owner_is_scheduler;
    const uint32_t yield_pc=s_sched_yield_pc, unwind_pc=s_lle_unwind_pc24;
    const uint8_t flag_value=s_sched_yield_flag_value;
    const int unwind_active=s_lle_unwind_active, unwind_depth=s_lle_unwind_owner_depth;
    const int unwind_deadline=s_lle_unwind_is_deadline, next_deadline=s_lle_next_unwind_is_deadline;
    const int resume_n=s_aot_resume_n, apu_driving=g_interp_apu_driving;
    const uint32_t resume_skip=s_aot_resume_skip;
    const uint32_t wlog_pc=g_interp_wlog_pc24, redirect_pc=s_pre_opcode_redirect_pc24;
    const int redirect_valid=s_pre_opcode_redirect_valid, redirect_return=s_pre_opcode_redirect_is_return;
    AotResumeRec resumes[AOT_RESUME_RECS];
    memcpy(resumes,s_aot_resume,sizeof resumes);
    interp_bridge_guest_scope_unwind();
    s_aot_resume_skip=0xFFFFFFFFu;
    g_interp_apu_driving=0;
    s_pre_opcode_redirect_valid=s_pre_opcode_redirect_is_return=0;
    cpu_with_host_context(cpu,host,argument);
    if (!interp_bridge_guest_scope_idle()) {
        fprintf(stderr,"[interp_bridge] host context returned with an unfinished guest bridge\n");
        abort();
    }
    s_interp_bridge_depth=depth; s_lle_sched_depth=sched_depth;
    s_interp_bounce_owner_depth=bounce_depth; s_interp_bounce_recomp_base=bounce_base;
    s_interp_owner_exit_s=owner_s; s_interp_owner_exit_valid=owner_valid;
    s_interp_owner_is_scheduler=owner_sched;
    s_sched_yield_pc=yield_pc; s_sched_yield_flag_addr=flag_addr; s_sched_yield_flag_value=flag_value;
    s_lle_unwind_active=unwind_active; s_lle_unwind_pc24=unwind_pc;
    s_lle_unwind_owner_depth=unwind_depth; s_lle_unwind_is_deadline=unwind_deadline;
    s_lle_next_unwind_is_deadline=next_deadline;
    memcpy(s_aot_resume,resumes,sizeof resumes); s_aot_resume_n=resume_n;
    s_aot_resume_skip=resume_skip;
    g_interp_apu_driving=apu_driving; g_interp_wlog_pc24=wlog_pc;
    s_pre_opcode_redirect_pc24=redirect_pc; s_pre_opcode_redirect_valid=redirect_valid;
    s_pre_opcode_redirect_is_return=redirect_return;
    ++s_native_host_resume_epoch;
}

/* Owner-root entry (return contract 4): generated code that returns such a frame to its owner defines
 * g_aot_owner_root (program_emit.py); older generated code does not, and the interpreter then never enters
 * a variant without a record. SNESRECOMP_AOT_ROOT=0 turns it off. */
extern const unsigned g_aot_owner_root __attribute__((weak));
#define HRV_OWNER_ROOT 4
static int aot_owner_root_on(void) {
    static int on = -1;
    if (on < 0) {
        const char *e = getenv("SNESRECOMP_AOT_ROOT");
        on = &g_aot_owner_root != NULL && g_aot_owner_root && !(e && e[0] == '0');
    }
    return on;
}
static int lle_yield_bounce_enabled(void);
static int aot_resume_on(void) {
    static int on = -1;
    if (on < 0) {
        const char *e = getenv("SNESRECOMP_AOT_RESUME");
        const char *t = getenv("SNESRECOMP_LLE_INTERP_TARGET_FILE");
        /* Off with the interpreter levers too: a run that keeps compiled entries
         * interpreted (bounce off, a target list) must not reach them mid-way. */
        on = !(e && e[0] == '0') && !(t && t[0]);
    }
    return on && cpu_aot_resume_count() && lle_yield_bounce_enabled();
}

/* At an unwind from compiled code: record the frames of this bounce,
 * from the one that yielded (just popped, its slot is the stack top) out to
 * the bounce root. A frame that is not paired (dispatch ABI) ends the chain:
 * where its return lands is not known. */
static void aot_resume_push(const AotResumeRec *chain, int k);
static void aot_resume_walk(int slot, uint32_t pc, uint16_t at_s,
                            AotResumeRec *chain, int k) {
    const int base = s_interp_bounce_recomp_base < 0 ? 0 : s_interp_bounce_recomp_base;
    int tail;
    uint16_t entry_s;
    uint8_t hrv;
    while (k < AOT_RESUME_RECS && slot >= base &&
           cpu_entry_frame(slot, &entry_s, &hrv, &tail) && (hrv == 2 || hrv == 3)) {
        /* A frame whose RTS/RTL already ran (S above its entry: a return to
         * the interpreter owner) continues nowhere; its caller does. */
        if (at_s <= entry_s)
            chain[k++] = (AotResumeRec){ pc, at_s, entry_s, hrv, cpu_entry_frame_fn(slot) };
        /* A tail-entered frame shares its tail caller's guest frame, and the
         * tail caller has nothing left to run: skip to the frame that owns it. */
        while (tail && --slot >= base) {
            uint16_t e; uint8_t h;
            if (!cpu_entry_frame(slot, &e, &h, &tail)) { slot = base - 1; break; }
        }
        slot--;
        at_s = (uint16_t)(entry_s + hrv);
        pc = 0;
    }
    aot_resume_push(chain, k);
}

/* The frame records of a deadline unwind (s_aot_resume) are the older way back into compiled code. The owner-root probe
 * (aot_owner_root_on) enters a compiled variant at ANY instruction edge it holds, so a deadline resume works without a
 * record: the frame the unwind left is re-entered at the stop PC as a root, and the returns of its callers are probed
 * in turn. SNESRECOMP_AOT_RECORDS=0 (default 1) stops the records being made, so the probe is the only resume path;
 * once a verification run shows no difference (lockstep, tiers, hashes, cost) the record code below can be deleted. */
static int s_aot_records = -1;
static int aot_records_on(void) {
    if (s_aot_records < 0) { const char *e = getenv("SNESRECOMP_AOT_RECORDS"); s_aot_records = !(e && e[0] == '0'); }
    return s_aot_records;
}
void interp_bridge_set_aot_records(int on) { s_aot_records = on != 0; }
static void aot_resume_capture(const CpuState *cpu, uint32_t pc24) {
    if (!aot_resume_on() || !cpu || !aot_records_on()) return;
    CpuTailcallContextSave tc;
    cpu_tailcall_context_save(&tc);
    if (tc.valid) return; /* a tail callee yielded before adopting its frame */
    AotResumeRec chain[AOT_RESUME_RECS];
    const int slot = g_recomp_yield_popped_top == g_recomp_stack_top
        ? g_recomp_stack_top : g_recomp_stack_top - 1;
    aot_resume_walk(slot, pc24 & 0xFFFFFFu, cpu->S, chain, 0);
}

/* A tail transfer out of a variant's CFG (interp_tier_dispatch_tail): the
 * target runs in the transferring frame, whose entry S and contract the call
 * site passes. Its slot may still be live (a switch-case call site) or popped
 * (a `return` call site); a live one has this entry S. */
static int s_aot_captured;
/* The instruction compiled code last handed back to the interpreter in place
 * (a tail transfer to its own PC), or all ones. */
static void aot_resume_note_handback(uint32_t target_pc24, uint32_t site_pc24) {
    if (aot_resume_on() && cpu_dispatch_pc_matches(target_pc24, site_pc24))
        s_aot_resume_skip = target_pc24 & 0xFFFFFFu;
}
static int aot_resume_take_handback(uint32_t pc24) {
    const int skip=s_aot_resume_skip!=0xFFFFFFFFu &&
        cpu_dispatch_pc_matches(s_aot_resume_skip,pc24);
    s_aot_resume_skip=0xFFFFFFFFu;
    return skip;
}
static void aot_resume_capture_tail(const CpuState *cpu, uint32_t pc24,
                                    uint16_t entry_s, uint8_t hrv) {
    if (!aot_resume_on() || !cpu || !aot_records_on()) return;
    s_aot_captured = 1;
    AotResumeRec chain[AOT_RESUME_RECS];
    int slot = g_recomp_stack_top - 1;
    uint16_t e; uint8_t h; int t;
    if (slot >= 0 && cpu_entry_frame(slot, &e, &h, &t) && e == entry_s) {
        aot_resume_walk(slot, pc24 & 0xFFFFFFu, cpu->S, chain, 0);
        return;
    }
    if (hrv != 2 && hrv != 3) return;
    /* The transferring variant's slot is gone: which variant it was is not
     * known here, so the frame itself goes on interpreted (fn NULL). */
    chain[0] = (AotResumeRec){ pc24 & 0xFFFFFFu, cpu->S, entry_s, hrv, NULL };
    aot_resume_walk(slot, 0, (uint16_t)(entry_s + hrv), chain, 1);
}

static void aot_resume_push(const AotResumeRec *chain, int k) {
    if (!k) return;
    while (s_aot_resume_n && s_aot_resume[s_aot_resume_n - 1].s <= chain[k - 1].s)
        s_aot_resume_n--;
    for (int i = k - 1; i >= 0; i--) {
        if (s_aot_resume_n == AOT_RESUME_RECS) {
            memmove(s_aot_resume, s_aot_resume + 1, sizeof s_aot_resume[0] * (AOT_RESUME_RECS - 1));
            s_aot_resume_n--;
        }
        s_aot_resume[s_aot_resume_n++] = chain[i];
    }
}

/* Where a resumed frame's return went: its return frame, still in memory at
 * entry_s + 1 after the RTS/RTL popped it (rewritten by an inline-argument
 * callee, as the RTS saw it). An RTL takes its bank from that frame; an RTS
 * keeps the program bank in effect when it ran, which is not the caller's when
 * the callee left it by JML (a hook that JMLs back into the other half of a
 * LoROM mirror, $01 <-> $81, and returns there: SlowROM vs FastROM). */
static uint32_t aot_resume_return_pc(CpuState *cpu, uint16_t entry_s, uint8_t hrv,
                                     uint32_t pc24);

/* ---- The compiled instruction's access record, expanded and checked against the replay ----
 *
 * With SNESRECOMP_AOT_LOG_CHECK set, the paced helpers report each data/stack access (and the emitted code's cycle
 * charges) to bridge_aot_note, which fills s_aot_insn.rec from cpu_aot_insn_begin on. The next instruction boundary
 * (bridge_aot_record_close, the pc hook, which runs before the boundary's beam walk) expands the record with
 * aot_record_expand into the cycles interp816 performs, and compares them with bridge_aot_replay's: count, kind
 * (read/write), address and speed of every cycle. Without the variable neither hook is installed: compiled code pays
 * one null test per access. Nothing here feeds the SA-1 log (compiled-bus-log J6 will use the same expansion). */
static struct {
    unsigned long long checked, mismatched, dropped, skipped, bad_record, next_pc_differs;
    unsigned long long by_why[5];
} s_aot_chk;
static int s_aot_chk_on = -1, s_aot_chk_shown;

static void bridge_aot_check_report(void) {
    fprintf(stderr, "[aot_log_check] checked=%llu mismatched=%llu bad_record=%llu skipped(no replay)=%llu "
            "dropped(no boundary)=%llu next_pc_differs=%llu\n",
            s_aot_chk.checked, s_aot_chk.mismatched, s_aot_chk.bad_record, s_aot_chk.skipped,
            s_aot_chk.dropped, s_aot_chk.next_pc_differs);
}

static void bridge_aot_record_begin(const CpuState *cpu, uint32_t pc24) {
    if (s_aot_insn.live) s_aot_chk.dropped++;   /* the previous instruction never reached a boundary */
    AotRecord *r = &s_aot_insn.rec;
    r->start = cpu->master_cycles;
    r->pc24 = pc24;
    r->e = cpu->emulation != 0; r->m = cpu->m_flag != 0; r->x = cpu->x_flag != 0;
    r->dl = (cpu->D & 0xFF) != 0;
    r->charges = 0;
    r->taken_hint = 0;
    r->pre_clocks = 0;
    r->n = 0;
    s_aot_insn.live = true;
}

static void bridge_alog_note_access(void);
static void bridge_aot_note(CpuState *cpu, unsigned kind, uint8_t bank, uint16_t addr) {
    (void)cpu;
    AotRecord *r = &s_aot_insn.rec;
    if (!s_aot_insn.live) return;
    if (kind == CPU_AOT_NOTE_CHARGE) {
        if (!r->charges) r->pre_clocks = addr;   /* the static precharge's clocks (a branch's taken cycle may be in it) */
        if (r->charges < 255) r->charges++;
        return;
    }
    if (r->n < AOT_REC_MAX_ACCESSES) {
        AotRecAccess *a = &r->acc[r->n];
        a->addr = ((uint32_t)bank << 16) | addr;
        a->width = (kind == CPU_AOT_NOTE_R16 || kind == CPU_AOT_NOTE_W16) ? 2u : 1u;
        a->write = kind == CPU_AOT_NOTE_W8 || kind == CPU_AOT_NOTE_W16;
    }
    if (r->n < 255) r->n++;
    /* publish the instruction's cycles through this access now, as the interpreter has by its access: what the SA-1 is synced
     * on is then the same in both tiers (nothing published is ever moved) */
    bridge_alog_note_access();
}

static void bridge_aot_check_fail(const char *what, const AotBusCycle *ex, unsigned nx, const BridgeReplay *rp, unsigned at) {
    s_aot_chk.mismatched++;
    if (s_aot_chk_shown++ >= 40) return;
    const AotRecord *r = &s_aot_insn.rec;
    uint8_t op = 0; bridge_code_byte(r->pc24, &op);
    fprintf(stderr, "[aot_log_check] MISMATCH %s pc=$%06X op=%02X e=%u m=%u x=%u dl=%u charges=%u acc=%u:",
            what, (unsigned)r->pc24, op, r->e, r->m, r->x, r->dl, r->charges, r->n);
    for (unsigned i = 0; i < r->n && i < AOT_REC_MAX_ACCESSES; i++)
        fprintf(stderr, " %c%u@%06X", r->acc[i].write ? 'w' : 'r', r->acc[i].width, (unsigned)r->acc[i].addr);
    fprintf(stderr, "\n   expanded(%u):", nx);
    for (unsigned i = 0; i < nx; i++) fprintf(stderr, " %c%06X/%u", ex[i].read ? 'r' : 'w', (unsigned)ex[i].addr, ex[i].kind);
    fprintf(stderr, "\n   replay(%u):  ", rp->n);
    for (unsigned i = 0; i < rp->n && i < kBridgeCycleMax; i++)
        fprintf(stderr, " %c%06X/%u", rp->cycles[i].read ? 'r' : 'w', (unsigned)rp->addr[i], rp->cycles[i].speed);
    fprintf(stderr, "\n   first difference at cycle %u\n", at);
}


/* ---- Compiled instructions in the SA-1's S-CPU cycle log (compiled-bus-log J6) ----
 *
 * With an SA-1 board at accurate timing the access record of every compiled instruction is expanded into the cycles the
 * interpreter would have logged for it, and logged through the interpreter's own bridge_sa1_note_cycle /
 * bridge_sa1_insn_end, so the SA-1 sees compiled and interpreted S-CPU code alike. The order at an instruction boundary is the
 * interpreter's: the instruction's remaining cycles (bridge_aot_record_close, the pc hook, before the boundary's beam
 * walk) -> the walk (HDMA/DMA halts and slots, which shift the logged cycles) -> the end of the instruction: its pending
 * refresh, the halts, the predicted next fetch with the next pc (bridge_alog_end, in the boundary hook) -> the SA-1 sync
 * at the clock the instruction ended. A sync made inside the instruction (a data access to the cartridge: cart_read ->
 * cart_sync_coprocessors) first logs the cycles up to that access (bridge_alog_partial), as the interpreter has logged
 * them by then. An interpreted step, a bounce's return and any other producer of log entries settle a pending
 * instruction first; a state load drops it. */
static struct {
    bool on;          /* gate: SA-1 board, noteCpuCycle, accurate timing */
    bool active;      /* a compiled instruction has begun and is not ended in the log yet */
    bool closed;      /* its end is known and all its cycles are logged; only bridge_sa1_insn_end is left (end_due) */
    bool busy;        /* inside our own logging (the cycle-log hook ignores it) */
    bool pre;         /* its cycles were published whole at its start (bridge_alog_predict): the record only checks them */
    unsigned n, logged, acc_seen;   /* cycles of the latest expansion, cycles logged, accesses of the record at the last partial flush */
    uint32_t off;     /* the clocks of the cycles logged (a refresh stall not counted) */
    uint32_t next_pc24;
    bool blk;         /* a merged block of no-access instructions (cpu_aot_blk_enter): published whole, there is no record to check */
    unsigned blk_n;   /* its instructions */
    uint32_t blk_last;   /* the address of its last cycle (what the bus holds after it) */
    AotBusCycle cy[AOT_SHAPE_MAX_CYCLES];
    unsigned long long insns, partial, bad_record, no_opcode, prefix_differs, length_differs, settled, foreign, dropped, bounce_settled;
} s_alog;

static unsigned long long s_pat_entries, s_pat_cycles, s_pat_plain_cycles;
/* The SA-1 side of the block merge's part 2 (sa1.c, cart.c): test fixtures that link the bridge without them keep the per-instruction path. */
extern bool sa1_cpu_irq_enabled(const Sa1 *) __attribute__((weak));
extern uint64_t sa1_cpu_irq_quiet_until(const Sa1 *, uint64_t) __attribute__((weak));
extern bool sa1_irq_line_now(const Sa1 *) __attribute__((weak));
extern uint64_t sa1_sync_clock(const Sa1 *) __attribute__((weak));
extern void sa1_set_sync_clock(Sa1 *, uint64_t) __attribute__((weak));
extern bool sa1_log_cut_after(Sa1 *, uint64_t) __attribute__((weak));
extern bool cart_sa1_probe_ok(Cart *) __attribute__((weak));
extern bool cart_sa1_probe_prepare(Cart *) __attribute__((weak));
extern bool cart_sa1_run_to_raise(Cart *, uint64_t, uint64_t *) __attribute__((weak));
extern void cpu_log_mark(const Cart *, CpuLogMark *) __attribute__((weak));
extern void cpu_log_cut_to(Cart *, const CpuLogMark *) __attribute__((weak));
static inline bool bridge_probe_linked(void) {
    return sa1_cpu_irq_enabled && sa1_cpu_irq_quiet_until && sa1_irq_line_now && sa1_sync_clock && sa1_set_sync_clock && sa1_log_cut_after &&
           cart_sa1_probe_ok && cart_sa1_probe_prepare && cart_sa1_run_to_raise && cpu_log_mark && cpu_log_cut_to;
}
static unsigned long long s_blk_who[7], s_blk_gap[5];
static unsigned long long s_blk_enter_i[2], s_blk_probe_due, s_probe_runs, s_probe_raises, s_probe_cuts, s_probe_late, s_probe_declined;
static unsigned long long s_insn_begun;   /* compiled instructions that began on their own (cpu_aot_insn_begin) */
static unsigned long long s_blk_why[8], s_blk_entered, s_blk_insns, s_blk_declined, s_blk_due0, s_blk_due_n;   /* merged blocks: published, their instructions, refused, due-time recomputes that gave 0 / all */
extern void sa1_grant_stats(uint64_t out[3]) __attribute__((weak));   /* test fixtures link without sa1.c */
extern void sa1_loop_sleep_stats(uint64_t out[4]) __attribute__((weak));
extern void sa1_irq_quiet_stats(uint64_t out[6]) __attribute__((weak));
static void bridge_alog_report(void) {
    fprintf(stderr, "[aot_sa1_log] compiled_insns=%llu partial_flushes=%llu bad_record=%llu no_opcode=%llu prefix_differs=%llu "
            "length_differs=%llu settled_late=%llu bounce_settled=%llu foreign_flush=%llu dropped=%llu\n",
            s_alog.insns, s_alog.partial, s_alog.bad_record, s_alog.no_opcode, s_alog.prefix_differs,
            s_alog.length_differs, s_alog.settled, s_alog.bounce_settled, s_alog.foreign, s_alog.dropped);
    uint64_t gr[3] = {0, 0, 0}, ls[4] = {0, 0, 0, 0};
    if (sa1_grant_stats) sa1_grant_stats(gr);
    if (sa1_loop_sleep_stats) sa1_loop_sleep_stats(ls);
    if (sa1_irq_quiet_stats) { uint64_t q[6]; sa1_irq_quiet_stats(q); fprintf(stderr, "[aot_irq_quiet] disabled=%llu line_high=%llu held=%llu not_in_loop=%llu timer_bound=%llu unbounded=%llu\n", (unsigned long long)q[0], (unsigned long long)q[1], (unsigned long long)q[2], (unsigned long long)q[3], (unsigned long long)q[4], (unsigned long long)q[5]); }
    fprintf(stderr, "[aot_blk_due] who: lle=%llu refresh=%llu beam=%llu irqq=%llu latch=%llu apu=%llu wd=%llu gap<16=%llu <64=%llu <256=%llu <1024=%llu more=%llu\n", s_blk_who[1], s_blk_who[2], s_blk_who[3], s_blk_who[4], s_blk_who[5], s_blk_who[6], s_blk_who[0], s_blk_gap[0], s_blk_gap[1], s_blk_gap[2], s_blk_gap[3], s_blk_gap[4]);
    fprintf(stderr, "[aot_blk_why] per_insn=%llu chk=%llu pchook=%llu cycwatch=%llu guest/trace=%llu no_beam_refresh=%llu inirq=%llu quiet=%llu\n", s_blk_why[0], s_blk_why[1], s_blk_why[2], s_blk_why[3], s_blk_why[4], s_blk_why[5], s_blk_why[6], s_blk_why[7]);
    fprintf(stderr, "[aot_blk_probe] enter_I_clear=%llu enter_I_set=%llu due_allowed=%llu runs=%llu raises=%llu cuts=%llu raise_at_end=%llu declined=%llu\n", s_blk_enter_i[0], s_blk_enter_i[1], s_blk_probe_due, s_probe_runs, s_probe_raises, s_probe_cuts, s_probe_late, s_probe_declined);
    fprintf(stderr, "[aot_blk_cov] merged=%llu own=%llu coverage=%.2f%%\n", s_blk_insns, s_insn_begun, 100.0 * (double)s_blk_insns / (double)(s_blk_insns + s_insn_begun + 1));
    fprintf(stderr, "[aot_blk] entered=%llu insns=%llu declined=%llu due_recomputes=%llu due_zero=%llu\n", s_blk_entered, s_blk_insns, s_blk_declined, s_blk_due_n, s_blk_due0);
    fprintf(stderr, "[interp_sa1_queue] entries=%llu cycles=%llu mismatch=%llu per-cycle: pending %llu early %llu replay %llu size %llu refresh %llu\n", s_ib_entries, s_ib_cycles, s_ib_mismatch, s_ib_fallback[0], s_ib_fallback[1], s_ib_fallback[2], s_ib_fallback[3], s_ib_fallback[4]);
    fprintf(stderr, "[aot_sa1_lock] pattern_entries=%llu pattern_cycles=%llu plain_cycles=%llu sa1_accesses=%llu grant_hits=%llu queries=%llu "
            "sleeps=%llu sleep_iterations=%llu loop_queries=%llu deferred_accesses=%llu\n", s_pat_entries, s_pat_cycles, s_pat_plain_cycles,
            (unsigned long long)gr[0], (unsigned long long)gr[1], (unsigned long long)gr[2],
            (unsigned long long)ls[0], (unsigned long long)ls[1], (unsigned long long)ls[2], (unsigned long long)ls[3]);
}

/* A conditional branch whose compiler-resolved taken cycle is in the precharge (one charge) and whose target is the next
 * instruction cannot be told from its fall-through by the pc: the precharge's clocks tell (they hold the taken cycle). */
static void bridge_alog_resolve(AotRecord *r, uint8_t op) {
    r->taken_hint = 0;
    if (r->charges != 1 || !r->pre_clocks) return;
    const bool e = r->e, m = r->m, x = r->x;
    if (!(aot_cycle_shape_extras_mask(op, e, m, x) & AOT_X_TAKEN)) return;
    const AotShape *s0 = aot_cycle_shape(op, e, m, x, 0);
    if (!s0) return;
    unsigned clocks = 0;
    for (unsigned i = 0; i < s0->n; i++) {
        const AotCycle *c = &s0->c[i];
        if (c->kind == AOT_CY_FETCH_OP || c->kind == AOT_CY_FETCH_OPERAND)
            clocks += bridge_region_speed((r->pc24 & 0xff0000u) | ((r->pc24 + c->idx) & 0xffffu));
        else if (c->kind == AOT_CY_INTERNAL) clocks += 6u;
        else return;   /* a branch has no data access: not a branch */
    }
    r->taken_hint = r->pre_clocks == clocks ? 1 : 2;
}

/* SNESRECOMP_SA1_PATTERN_LOCKS=0: every cycle is its own entry (the default is one pattern entry per run of cycles). */
static int s_pattern_locks = -1;

/* The cycles [logged, upto) of s_alog.cy as ONE pattern entry through the log call (cpu_log_append_pattern): the same cycles, at the
 * same clocks, with the same bus addresses (an internal cycle keeps the one before it) as the per-cycle path below would publish, when
 * none of that path's special cases applies: no refresh stall pending or logged, no refresh point inside these cycles, the first cycle
 * not moved up behind a halt. Returns false (nothing published) otherwise. */
static bool bridge_alog_emit_pattern(unsigned upto) {
    Cart *cart = g_snes->cart;
    if (s_pattern_locks < 0) {
        const char *e = getenv("SNESRECOMP_SA1_PATTERN_LOCKS");
        s_pattern_locks = !(e && e[0] == '0');
    }
    if (!s_pattern_locks || !cart->noteCpuPattern) return false;
    if (s_sa1_refresh_pending || s_sa1_refresh_logged) return false;
    const unsigned n = upto - s_alog.logged;
    if (!n || n > SA1_PATTERN_MAX) return false;
    if (!s_alog.off && s_sa1_early_next) return false;
    const uint64_t i0 = s_aot_insn.start;
    Sa1Pattern pat;
    pat.starts = 0;
    uint32_t addr[SA1_PATTERN_MAX];
    uint32_t cur = s_sa1_bus_adr;   /* the address on the bus: an internal cycle keeps it */
    unsigned total = 0;
    for (unsigned k = 0; k < n; k++) {
        const AotBusCycle *c = &s_alog.cy[s_alog.logged + k];
        const bool internal = c->kind == AOT_CY_INTERNAL;
        if (!internal) cur = c->addr & 0xffffffu;
        pat.len[k] = (uint8_t)(internal ? 6u : bridge_region_speed(c->addr));
        pat.mem[k] = (uint8_t)aot_lock_mem_class(cur);
        addr[k] = cur;
        total += pat.len[k];
    }
    if (snes_refresh_at_beam()) {
        const uint64_t p = snes_next_refresh(g_snes, i0 - 1u);
        const uint64_t point = p >= i0 ? p - i0 : 0;
        if (point <= s_alog.off + total) return false;   /* a refresh stall falls in these cycles: the per-cycle path places it */
    }
    pat.n = (uint8_t)n;
    pat.own = (uint16_t)total;
    pat.first_addr = addr[0];
    pat.last_addr = cur;
    pat.addr = addr;   /* the call is made from this frame */
    cpu_log_append_pattern(cart, i0 + s_alog.off, &pat);
    s_sa1_bus_adr = cur;
    s_ses_end = i0 + s_alog.off + total;
    s_alog.off += total;
    s_alog.logged = upto;
    cart->cpuBusAddress = cur;
    s_pat_entries++; s_pat_cycles += n;
    return true;
}

/* Log cycles [logged, upto) of s_alog.cy. */
static void bridge_alog_emit(unsigned upto) {
    Cart *cart = g_snes->cart;
    const uint64_t i0 = s_aot_insn.start;
    s_alog.busy = true;
    if (upto > s_alog.logged && bridge_alog_emit_pattern(upto)) { s_alog.busy = false; return; }
    for (; s_alog.logged < upto; s_alog.logged++) {
        const AotBusCycle *c = &s_alog.cy[s_alog.logged];
        const bool internal = c->kind == AOT_CY_INTERNAL;
        const unsigned length = internal ? 6u : bridge_region_speed(c->addr);
        bridge_sa1_note_cycle(i0, s_alog.off, length, !internal, c->addr);
        s_alog.off += length;
        s_pat_plain_cycles++;
        if (!internal) cart->cpuBusAddress = c->addr & 0xffffffu;   /* what the bus-address note of the access leaves */
    }
    s_alog.busy = false;
}

static void bridge_alog_predict(const CpuState *cpu, uint32_t pc24);
/* A compiled instruction publishes itself at its START with the addresses the generator computed (recompiler/v2/bus_pattern.py: the
 * same address rules as interp816_decodeStart, checked against it by a test): its opcode and widths, the dynamic extras that pick
 * the shape (D.l != 0, a page cross, a taken branch), `data` as lo/hi pairs and `stack` as single addresses in program order. Called
 * right after cpu_aot_insn_begin; it ends in the same append as the interpreter's (bridge_ib_publish), so one owner publishes it. */
/* SNESRECOMP_PUBLISH=insn (the check builds imply it): publish per instruction wherever that path exists at run time; code generated in
 * block mode is then published per instruction as the interpreter's is. One switch for compiled, plain-board and interpreted publishing. */
bool bridge_publish_per_insn(void) {
    static int v = -1;
    if (v < 0) {
        const char *e = getenv("SNESRECOMP_PUBLISH");
#if CPU_LOG_CHECK
        v = 1;
#else
        v = e && !strcmp(e, "insn");
#endif
        (void)e;
    }
    return v != 0;
}

void cpu_aot_pub(const CpuState *cpu, uint32_t pc24, unsigned op, unsigned mx, unsigned extras, const uint32_t *data, const uint32_t *stack, unsigned n_stack) {
    /* The generator emits the routine's own bank; the code may be running through a mirror (a FastROM bank $80 view of bank $00), whose
     * fetches the clock prices at the running bank's speed. The published cycles are the ones the clock charges. */
    pc24 = ((uint32_t)cpu->PB << 16) | (pc24 & 0xFFFFu);
    if (!s_alog.on || !s_ib.on || !s_alog.active || s_alog.pre || !s_sa1_log) return;
    if (s_sa1_early_next) { s_ib_fallback[F_EARLY]++; return; }
    const AotShape *sh = aot_cycle_shape((uint8_t)op, cpu->emulation, mx & 2u, mx & 1u, extras);
    if (!sh || sh->n_stack != n_stack || sh->n_data > INTERP816_DECODE_DATA || sh->n > SA1_PATTERN_MAX || sh->n > kBridgeCycleMax) {
        s_ib_fallback[F_SIZE]++; return;
    }
    AotAccess d[INTERP816_DECODE_DATA], st[8];
    for (unsigned k = 0; k < INTERP816_DECODE_DATA; k++) { d[k].lo = data[2 * k]; d[k].hi = data[2 * k + 1]; }
    for (unsigned k = 0; k < 8; k++) { st[k].lo = k < n_stack ? stack[k] : 0u; st[k].hi = 0u; }
    s_alog.busy = true;
    bridge_ib_publish(pc24, sh, d, st, s_alog.cy);
    s_alog.busy = false;
    if (s_confirm.left && !s_ib.published) { fprintf(stderr, "[block] confirm: the instruction at %06X cannot be confirmed\n", (unsigned)pc24); abort(); }
    if (!s_ib.published) return;
    s_alog.pre = true;
    s_alog.n = s_alog.logged = s_ib.n;
    s_alog.off = (uint32_t)(s_ses_end - s_sa1_insn_i0);
    s_ib.k = s_ib.n;
}

/* An instruction whose addresses the generator cannot give (a pointer it must read first, e.g. (dp),Y): decoded at its start as the
 * interpreter's is. */
void cpu_aot_pub_decode(const CpuState *cpu, uint32_t pc24) {
    pc24 = ((uint32_t)cpu->PB << 16) | (pc24 & 0xFFFFu);
    if (s_alog.on && s_alog.active && !s_alog.pre) bridge_alog_predict(cpu, pc24);
}

/* The access in flight is cycle `cycle` of the published instruction: its time is where that cycle starts (cpu_log_access_time). */
static inline void bridge_set_access_time(unsigned cycle) {
    uint64_t t = s_sa1_insn_i0;
    if (cycle >= s_ib.n) cycle = s_ib.n ? s_ib.n - 1u : 0u;
    for (unsigned i = 0; i < cycle; i++) t += s_ib.len[i];
    g_snes->cart->logAccessStart = t;
}

/* The cycles of the running instruction through its latest captured access (Cart::sa1PresyncHook). */
static void bridge_alog_partial(void) {
    if (!s_alog.active) {
        /* an interpreted instruction published at its start: the access is the cycle it is making */
        if (s_ib.published && s_ib.k) bridge_set_access_time(s_ib.k - 1u);
        return;
    }
    if (s_alog.closed || s_alog.busy || !s_aot_insn.live) return;
    AotRecord *r = &s_aot_insn.rec;
    if (r->n == s_alog.acc_seen) return;
    s_alog.acc_seen = r->n;
    uint8_t op;
    if (!bridge_code_byte(r->pc24, &op)) { s_alog.no_opcode++; return; }
    bridge_alog_resolve(r, op);
    AotBusCycle ex[AOT_SHAPE_MAX_CYCLES];
    int why;
    const unsigned n = aot_record_expand_prefix(r, op, ex, &why);
    if (s_alog.pre) {
        /* published already: the access is the latest cycle its record has reached */
        if (!n) return;
        for (unsigned i = 0; i < n && i < s_alog.n; i++)
            if (ex[i].kind != s_alog.cy[i].kind || ex[i].addr != s_alog.cy[i].addr) { s_alog.prefix_differs++; break; }
        bridge_set_access_time(n - 1u);
        g_snes->cart->cpuBusAddress = s_alog.cy[n - 1u < s_alog.n ? n - 1u : s_alog.n - 1u].addr & 0xffffffu;
        return;
    }
    if (n <= s_alog.logged) return;
    for (unsigned i = 0; i < s_alog.logged; i++)
        if (ex[i].kind != s_alog.cy[i].kind || ex[i].addr != s_alog.cy[i].addr) { s_alog.prefix_differs++; break; }
    memcpy(s_alog.cy, ex, n * sizeof ex[0]);
    s_alog.n = n;
    s_alog.partial++;
    bridge_alog_emit(n);
}

static void bridge_alog_note_access(void) { if (s_alog.on) bridge_alog_partial(); }

/* The instruction has ended (its next pc is known): log what is left of its cycles. The end of the instruction waits for
 * the beam walk (bridge_alog_end). */
static void bridge_alog_close(const CpuState *cpu, uint32_t next_pc24, bool at_boundary) {
    AotRecord *r = &s_aot_insn.rec;
    r->next_pc24 = next_pc24;
    s_ses_next_pc = next_pc24; s_ses_next_known = true; s_ses_more = false;
    uint8_t op;
    unsigned n = 0;
    if (!bridge_code_byte(r->pc24, &op)) s_alog.no_opcode++;
    else {
        bridge_alog_resolve(r, op);
        AotBusCycle ex[AOT_SHAPE_MAX_CYCLES];
        int why;
        n = aot_record_expand(r, op, ex, &why);
        if (!n) s_alog.bad_record++;
        else if (s_alog.pre) {
            bool differs = n != s_alog.n;
            for (unsigned i = 0; !differs && i < n; i++)
                if (ex[i].kind != s_alog.cy[i].kind || ex[i].addr != s_alog.cy[i].addr) differs = true;
            if (differs) { s_alog.prefix_differs++; desync_note(DESYNC_QUEUE_PREFIX); if (s_ib.check_abort) bridge_ib_mismatch(n < s_ib.n ? n : s_ib.n, 0, false, 0); }
            n = s_alog.n;
        }
        else {
            for (unsigned i = 0; i < s_alog.logged; i++)
                if (ex[i].kind != s_alog.cy[i].kind || ex[i].addr != s_alog.cy[i].addr) { s_alog.prefix_differs++; break; }
            memcpy(s_alog.cy, ex, n * sizeof ex[0]);
            s_alog.n = n;
            bridge_alog_emit(n);
        }
    }
    s_alog.insns++;
    s_alog.closed = true;
    s_alog_end_due = true;
    s_alog.next_pc24 = next_pc24;
    if (s_alog.pre && s_alog.n) {   /* the bus holds the address of its last cycle */
        s_sa1_bus_adr = s_alog.cy[s_alog.n - 1u].addr & 0xffffffu;
        if (g_snes && g_snes->cart) g_snes->cart->cpuBusAddress = s_sa1_bus_adr;
    }
    /* The clocks it charged are its cycles' (and a refresh stall the clock has since had). */
    if (at_boundary && n) {
        const uint64_t charged = cpu->master_cycles - s_aot_insn.start;
        const uint64_t stall = s_sa1_refresh_logged || s_sa1_refresh_pending ? 40u : 0u;
        if (charged != s_alog.off + stall) s_alog.length_differs++;
    }
}

/* The merged block that began last has ended (the next instruction starts at next_pc24): as bridge_alog_close ends one instruction, with
 * nothing to expand (its cycles are known whole) and the bus holding the address of its last cycle. */
static void bridge_alog_close_blk(const CpuState *cpu, uint32_t next_pc24) {
    s_ses_next_pc = next_pc24; s_ses_next_known = true; s_ses_more = false;
    s_alog.insns += s_alog.blk_n;
    s_alog.blk = false;
    s_alog.closed = true;
    s_alog_end_due = true;
    s_alog.next_pc24 = next_pc24;
    s_sa1_bus_adr = s_alog.blk_last;
    if (g_snes && g_snes->cart) g_snes->cart->cpuBusAddress = s_sa1_bus_adr;
    const uint64_t charged = cpu->master_cycles - s_aot_insn.start;
    const uint64_t stall = s_sa1_refresh_logged || s_sa1_refresh_pending ? 40u : 0u;
    if (charged != s_alog.off + stall) s_alog.length_differs++;
}

/* After the boundary's beam walk: the end of the instruction, then the sync the interpreter makes after each. */
static void bridge_alog_end(const CpuState *cpu) {
    if (!s_alog_end_due) return;
    s_alog_end_due = false;
    s_alog.active = false;
    bridge_sa1_insn_end(s_alog.off, cpu->master_cycles, s_alog.next_pc24);
    if (g_snes && g_snes->cart) cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
}

/* A pending instruction whose boundary hooks did not run (an interpreted step follows, a bounce returned, another
 * instruction begins): complete it as the boundary would. */
static void bridge_alog_settle(const CpuState *cpu, uint32_t next_pc24) {
    if (!s_alog.active) return;
    if (!s_alog.closed) {
        s_alog.settled++;
        s_aot_insn.live = false;
        snes_refresh_charge();
        if (s_alog.blk) bridge_alog_close_blk(cpu, next_pc24);
        else bridge_alog_close(cpu, next_pc24, false);
    }
    if (s_alog_end_due) {
        if (g_snes) snes_sync_master_clock(g_snes, cpu->master_cycles);
        bridge_alog_end(cpu);
    }
}

/* Cart::cycleLogHook: a log entry comes from somewhere else (a halt, a DMA slot, a wait) while an instruction's cycles are
 * not all logged. */
static void bridge_alog_foreign(void) {
    if (!s_alog.active || s_alog.closed || s_alog.busy || s_alog.pre) return;   /* a published instruction has no cycle left to log first */
    s_alog.foreign++;
    bridge_alog_partial();
}

static void bridge_ses_report(void) {
    fprintf(stderr, "CPULOG stats: entries=%u order_violations=%u halts=%llu hdma_clamped_to_published=%llu refresh_shared=%llu\n",
            g_snes && g_snes->cart ? g_snes->cart->logCount : 0u, g_snes && g_snes->cart ? g_snes->cart->logOrderViolations : 0u,
            (unsigned long long)s_ses_halts, (unsigned long long)s_ses_clamped, (unsigned long long)s_ses_refresh_shared);
}
static void bridge_ses_report_once(void) {
    static int done;
    if (!done++ && (getenv("SNESRECOMP_LOG_STATS") || getenv("SNESRECOMP_LOG_CHECK_COUNT"))) atexit(bridge_ses_report);
}
static void bridge_alog_drop(void) {
    if (s_alog.active) s_alog.dropped++;
    s_aot_insn.live = false;
    s_alog.active = s_alog.closed = s_alog_end_due = s_alog.busy = s_alog.pre = s_alog.blk = false;
    s_alog.logged = s_alog.n = s_alog.acc_seen = 0;
    s_alog.off = 0;
    s_confirm.left = 0;
}

/* A compiled instruction begins (cpu_aot_insn_begin). */
static void bridge_alog_begin(const CpuState *cpu, uint32_t pc24) {
    if (s_alog.active) bridge_alog_settle(cpu, pc24);
    s_sa1_log = 1;
    bridge_sa1_insn_begin(cpu->master_cycles);
    s_alog.active = true;
    s_alog.closed = s_alog_end_due = false;
    s_alog.pre = s_alog.blk = false;
    s_alog.logged = s_alog.n = s_alog.acc_seen = 0;
    s_alog.off = 0;
}

/* A compiled instruction is published at its START, as the interpreter's is: its cycles from the shape table with the
 * addresses of its data and stack accesses computed from the registers it starts with (bridge_ib_predict, the same decode).
 * The owner of an instruction is whoever starts it: nothing is published for it again; its access record only checks the
 * cycles (bridge_alog_close) and says which of them an access to the cartridge is (bridge_alog_partial). An instruction the
 * decode declines (an unpeekable pointer, a refresh point inside it, ...) is logged per access from its record, as before. */
static void bridge_alog_predict(const CpuState *cpu, uint32_t pc24) {
    if (!s_ib.on) return;
    Interp816 in;
    memset(&in, 0, sizeof in);
    sync_cpu_to_interp(cpu, &in);
    in.pc = (uint16_t)pc24; in.k = (uint8_t)(pc24 >> 16);
    s_alog.busy = true;
    bridge_ib_predict(&in, s_alog.cy);
    s_alog.busy = false;
    if (!s_ib.published) return;
    s_alog.pre = true;
    s_alog.n = s_alog.logged = s_ib.n;
    s_alog.off = (uint32_t)(s_ses_end - s_sa1_insn_i0);
    s_ib.k = s_ib.n;   /* no cycle of it is made one by one */
}


/* SNESRECOMP_AOT_LOG_CHECK: the record's expansion against the interp816 replay of the instruction. */
static void bridge_aot_check(AotRecord *r, uint32_t next_pc24) {
    uint8_t op;
    BridgeReplay rp;
    uint32_t replay_next;
    if (!bridge_code_byte(r->pc24, &op) || !bridge_aot_replay(&rp, &replay_next)) { s_aot_chk.skipped++; return; }
    bridge_alog_resolve(r, op);
    AotBusCycle ex[AOT_SHAPE_MAX_CYCLES];
    int why;
    const unsigned nx = aot_record_expand(r, op, ex, &why);
    s_aot_chk.checked++;
    if (!nx) {
        s_aot_chk.bad_record++; s_aot_chk.by_why[why < 5 ? why : 4]++;
        bridge_aot_check_fail(why == AOT_REC_BAD_CHARGES ? "record:charges" : why == AOT_REC_BAD_EXTRAS ? "record:extras" :
                              why == AOT_REC_OVERFLOW ? "record:overflow" : "record:accesses", ex, 0, &rp, 0);
        return;
    }
    unsigned at = 0;
    const char *what = NULL;
    if (nx != rp.n) { what = "count"; at = nx < rp.n ? nx : rp.n; }
    for (unsigned i = 0; !what && i < nx; i++) {
        const unsigned speed = ex[i].kind == AOT_CY_INTERNAL ? 6u : bridge_region_speed(ex[i].addr);
        if (ex[i].read != rp.cycles[i].read) what = "read/write";
        else if (ex[i].addr != rp.addr[i]) what = "address";
        else if (speed != rp.cycles[i].speed) what = "speed";
        at = i;
    }
    if (what) bridge_aot_check_fail(what, ex, nx, &rp, at);
    if ((next_pc24 & 0xFFFFFFu) != (replay_next & 0xFFFFFFu)) s_aot_chk.next_pc_differs++;
}

/* g_cpu_aot_instruction_pc_hook: the instruction that began last has ended and the one at pc24 starts. */
static void bridge_aot_record_close(CpuState *cpu, uint32_t next_pc24) {
    if (s_alog.blk && s_alog.active) {   /* a merged block: no record, its entry is whole */
        if (!s_aot_insn.cpu || s_aot_insn.cpu != cpu) bridge_alog_drop();
        else bridge_alog_close_blk(cpu, next_pc24);
        return;
    }
    if (!s_aot_insn.live) return;
    s_aot_insn.live = false;
    if (!s_aot_insn.cpu || s_aot_insn.cpu != cpu) { bridge_alog_drop(); return; }
    AotRecord *r = &s_aot_insn.rec;
    r->next_pc24 = next_pc24;
    if (s_aot_chk_on) bridge_aot_check(r, next_pc24);
    if (s_alog.active) bridge_alog_close(cpu, next_pc24, true);
}

void interp_bridge_aot_check_stats(unsigned long long *checked, unsigned long long *mismatched) {
    if (checked) *checked = s_aot_chk.checked;
    if (mismatched) *mismatched = s_aot_chk.mismatched;
}

/* g_cpu_aot_edge_due (cpu_state.h): the next clock a compiled edge has anything to do, from the state now: the minimum of
 * the slice deadline, the next refresh point, the next beam point where the walk stalls the CPU (snes_next_beam_point, the
 * bound the old boundary hook tested every block), the IRQ latch (the boundary mark the IRQ poll needs exists from the latch
 * on), the clock where the APU's pending credit reaches its flush threshold (credit is 1:1 with the clock, stalls add clock
 * without credit, so it is never late), a coprocessor's quiet horizon when its IRQ line can rise, and a watchdog tick.
 * 0 (every edge) only while one of these holds, each of which needs a look at every instruction boundary by its nature:
 *   - the instruction record check / SA-1 cycle log (the pc hook closes and logs each instruction at its boundary);
 *   - the IRQ line is up now (g_snes->inIrq): the poll must see the boundary where I clears;
 *   - a coprocessor with an IRQ line that is not quiet (cart_coproc_quiet_until <= now);
 *   - a guest scope (the block budget counts blocks) or the beam trace (prints every block);
 *   - refresh not at the beam (the legacy per-line settle). */
/* blk: the due time of a merged block (g_cpu_aot_blk_due): the SA-1's log and the record hooks that make every edge due for an
 * instruction do not for a block, which they close as they close an instruction; the per-instruction debug consumers still do. */
/* SNESRECOMP_BLOCK_PROBE=0: a block entered with I clear never runs the SA-1 to its end (the per-instruction path does, as before part 2) */
/* SNESRECOMP_BLOCK_PROBE=3 (test): every block of two or more instructions with an SA-1 on the link is published per instruction and cut after a
 * pseudo-random interior boundary, as if the SA-1 raised there (the SA-1 is run to that boundary only): the per-instruction pass confirms and goes on,
 * which the results must not show. SNESRECOMP_BLOCK_PROBE=2 (test): every block entered with I clear while the SA-1 IRQ is enabled takes the probe, whatever the horizon says:
 * a raise inside a block then cuts it and the per-instruction pass confirms it, which the results must not show. */
static int bridge_blk_probe_mode(void) {
    static int v = -1;
    if (v < 0) { const char *e = getenv("SNESRECOMP_BLOCK_PROBE"); v = !e || !e[0] ? 1 : e[0] == '0' ? 0 : e[0] == '2' ? 2 : e[0] == '3' ? 3 : 1; }
    return !bridge_publish_per_insn() && bridge_probe_linked() ? v : 0;
}
static bool bridge_blk_probe_on(void) { return bridge_blk_probe_mode() != 0; }
/* A merged block runs through the halts (DRAM refresh, HDMA/DMA stalls) and the APU flush: they are applied at their own cycle inside it
 * (refresh: the entry published in its place; HDMA: bridge_hdma_edge cuts the published tail, s_blk_hdma holds the block's cycles) or
 * charged after it (the APU flush: no member reads a port), and only an interrupt deadline ends a block. A board whose log publishes
 * the SA-1's view, or one that keeps a log history, keeps the halts in the block due time (its entries are whole and cannot be cut). */
static bool bridge_blk_halts_in_block(void) {
    if (!g_snes || !g_snes->cart || g_snes->cart->sa1) return false;
    return !s_alog.on || g_snes->cart->logLean;
}
static uint64_t bridge_edge_due_impl(const CpuState *cpu, int mode) {
    const bool blk = mode != 0;
    const bool halts_in = blk && mode != 3 && bridge_blk_halts_in_block();
    if (mode == 3) {   /* the next beam point where an HDMA transfer can happen: a block with an HDMA inside is placed (s_blk_hdma) */
        if (!g_snes || !cpu || !bridge_blk_halts_in_block()) return UINT64_MAX;
        if (bridge_publish_per_insn() || s_aot_chk_on > 0 || !snes_refresh_at_beam()) return 0;
        return snes_next_beam_stall(g_snes);   /* the point where a channel transfers or loads (UINT64_MAX with none enabled) */
    }
    extern bool RtlGuestScopeActive(void) __attribute__((weak));
    extern FILE *g_beam_trace __attribute__((weak));
    if (!g_snes || !cpu) return 0;
    if (blk) {
        g_cpu_aot_blk_hooks = g_interp_bridge_pc_hook != NULL || g_interp_hb_stats_on;
        static int cyc_watch = -1;
        if (cyc_watch < 0) cyc_watch = getenv("SNESRECOMP_CYC_WATCH") != NULL;
        if (bridge_publish_per_insn()) { s_blk_why[0]++; return 0; }
        if (s_aot_chk_on > 0) { s_blk_why[1]++; return 0; }
        if (cyc_watch) { s_blk_why[3]++; return 0; }
    } else if (g_cpu_aot_instruction_pc_hook || s_alog.on || s_alog_end_due) return 0;
    if ((RtlGuestScopeActive && RtlGuestScopeActive()) || (&g_beam_trace && g_beam_trace)) { if (blk) s_blk_why[4]++; return 0; }
    if (!snes_refresh_at_beam()) { if (blk) s_blk_why[5]++; return 0; }
    uint64_t due = cpu->master_cycles + 65536u;   /* the watchdog tick */
    int who = 0;
    if (s_lle_master_deadline && s_lle_master_deadline < due) { due = s_lle_master_deadline; who = 1; }
    if (!halts_in) {
        extern uint64_t g_refresh_charged_upto;
        const uint64_t r = snes_next_refresh(g_snes, g_refresh_charged_upto > cpu->master_cycles ? cpu->master_cycles
                                                                                                 : g_refresh_charged_upto);
        if (r < due) { due = r; who = 2; }
    }
    if (!halts_in) {
        const uint64_t beam = snes_next_beam_point(g_snes);
        if (beam < due) { due = beam; who = 3; }
    }
    if (s_irq_next_latch) {
        /* mode 0 (one instruction) and mode 2 keep both checks; mode 1: for a block entered with I set, which no IRQ is taken at or inside (irq_poll_i): the IRQ line and a coprocessor's
         * quiet horizon do not bound it (the head picks the due time by I, CPU_AOT_BLK_FITS) */
        if (mode != 1 && g_snes->inIrq) { if (mode == 2) s_blk_why[6]++; return 0; }
        if (mode != 1 && s_irq_cart_line) {
            const uint64_t q = mode == 2 ? cart_coproc_irq_quiet_until(g_snes->cart, cpu->master_cycles)
                                         : cart_coproc_quiet_until(g_snes->cart, cpu->master_cycles);
            if (q <= cpu->master_cycles) {
                /* the SA-1 can raise the line and nothing says when: a block runs it to the block end, stopping at its raise
                 * (cpu_aot_blk_enter); a line already up, or any other chip, keeps the per-instruction path */
                if (mode == 2 && bridge_blk_probe_on() && cart_sa1_probe_ok(g_snes->cart) && !sa1_irq_line_now(g_snes->cart->sa1)) { s_blk_probe_due++; }
                else { if (mode == 2) s_blk_why[7]++; return 0; }
            } else if (q < due) { due = q; who = 4; }
            if (g_snes->cart->twoWay >= 2) {   /* the chip's next announced line change is this source's due time, like the H/V latch */
                const uint64_t t = cart_link_irq_due(g_snes->cart);
                if (t < due) { due = t; who = 4; }
            }
        }
        const uint64_t latch = s_irq_next_latch();
        if (latch && latch < due) { due = latch; who = 5; }
    }
    if (s_apu_pending_master && !halts_in) {
        const uint64_t thresh = bridge_bounce_flush_thresh();
        const uint64_t at = cpu->master_cycles + (thresh > s_apu_pending_master ? thresh - s_apu_pending_master : 0);
        if (at < due) { due = at; who = 6; }
    }
    if (mode == 1) { s_blk_who[who]++; const uint64_t g = due - cpu->master_cycles; s_blk_gap[g < 16 ? 0 : g < 64 ? 1 : g < 256 ? 2 : g < 1024 ? 3 : 4]++; }
    return due;
}
uint64_t interp_bridge_edge_due(const CpuState *cpu) { return bridge_edge_due_impl(cpu, 0); }
uint64_t interp_bridge_blk_beam_due(const CpuState *cpu) { return bridge_edge_due_impl(cpu, 3); }
/* Does an HDMA channel read or write work RAM (its table or indirect data in it, or its destination the WRAM port)? A merged block that
 * touches memory is not run past such a transfer (the transfer would see its stores, or it would see the transfer's); true when unsure. */
bool interp_bridge_hdma_touches_ram(void) {
    if (!g_snes || !g_snes->dma) return true;
    for (int i = 0; i < 8; i++) {
        const DmaChannel *ch = &g_snes->dma->channel[i];
        if (!ch->hdmaActive) continue;
        if (ch->bAdr >= 0x7Du && ch->bAdr <= 0x80u) return true;
        const uint8_t ab = ch->aBank, ib = ch->indBank;
        if (ab == 0x7E || ab == 0x7F || ((ab & 0x7Fu) < 0x40u && ch->aAdr < 0x2000u)) return true;
        if (ch->indirect && (ib == 0x7E || ib == 0x7F || (ib & 0x7Fu) < 0x40u)) return true;
    }
    return false;
}
/* Quiet edges (cpu_aot_edge_slow): an edge whose full run would change nothing but the bookkeeping replayed here.
 * The slow path is entered at due 0 after a register access or an interpreter run (the due time is only stale), and at a
 * beam point where the walk charges nothing. When the due time recomputed from the state is still ahead of the clock, no
 * refresh, beam stall, APU flush, IRQ latch, deadline or watchdog tick is due, so the events and the deadline poll do what
 * the missing run would have: set the IRQ boundary mark, take the poll's mark/hold bookkeeping, record the edge.
 * Not taken on a board with a coprocessor IRQ line (the poll then catches the chip up at every edge). */
static void bridge_edge_quiet_poll_effects(const CpuState *cpu) {
    const int ctx = !cpu_aot_resume_armed() && s_lle_sched_depth > 0 && s_interp_bounce_owner_depth > 0;
    if (ctx && s_irq_next_latch) {   /* irq_deadline_hit's state changes when it finds nothing */
        s_aot_boundary_marked = 0;
        if (s_irq_hold && cpu->master_cycles != s_irq_hold_master) s_irq_hold = 0;
    }
}
/* Entered with the due time reset to 0. Returns 1 when the edge was a no-op: the three due times are then set. */
int interp_bridge_edge_quiet_reset(CpuState *cpu, uint16_t pc16) {
    if (!g_snes || !cpu || s_irq_cart_line || g_cpu_aot_instruction_boundary_hook != bridge_aot_boundary_hook) return 0;
    const uint64_t due = bridge_edge_due_impl(cpu, 0);
    if (due <= cpu->master_cycles) return 0;
    if (s_irq_next_latch) { s_aot_boundary_master = cpu->master_cycles; s_aot_boundary_marked = 1; }   /* the boundary hook */
    g_cpu_aot_edge_pc24 = ((uint32_t)cpu->PB << 16) | pc16;
    g_cpu_aot_edge_master = cpu->master_cycles;
    bridge_edge_quiet_poll_effects(cpu);
    g_cpu_aot_edge_due = due;
    extern uint64_t interp_bridge_blk_due(const CpuState *), interp_bridge_blk_irq_due(const CpuState *), interp_bridge_blk_beam_due(const CpuState *);
    g_cpu_aot_blk_due = interp_bridge_blk_due(cpu);
    g_cpu_aot_blk_irq_due = interp_bridge_blk_irq_due(cpu);
    g_cpu_aot_blk_beam_due = interp_bridge_blk_beam_due(cpu);
    return 1;
}
/* After the edge events: the due times they computed are ahead of the clock, so the deadline poll and the second
 * recompute would find and change nothing. Returns 1 when the rest of the slow path can be skipped. */
int interp_bridge_edge_quiet_post(CpuState *cpu) {
    if (!g_snes || !cpu || s_irq_cart_line || g_cpu_aot_edge_due <= cpu->master_cycles) return 0;
    bridge_edge_quiet_poll_effects(cpu);
    return 1;
}
uint64_t interp_bridge_blk_due(const CpuState *cpu) {   /* for a block entered with I set */
    const uint64_t d = bridge_edge_due_impl(cpu, 1);
    s_blk_due_n++; if (!d) s_blk_due0++;
    return d;
}
uint64_t interp_bridge_blk_irq_due(const CpuState *cpu) { return bridge_edge_due_impl(cpu, 2); }

/* The block due times at the end of a slow edge. A due time computed earlier and still ahead of the clock stays valid: it is the earliest
 * of the refresh, beam, APU-flush, IRQ-latch and chip-horizon times as they were, and everything that moves one of them (a register
 * access, an interpreter run, an event the edge handled) resets it to 0 (CPU_AOT_EDGE_RESET) or has passed it, which is what makes the
 * time stale and recomputed here. Only a due time that is 0 or behind the clock is recomputed; a log-publishing board's edge due is 0 at
 * every head, so this is what keeps its heads from recomputing both block times at every instruction.
 * SNESRECOMP_DUE_CHECK=1 recomputes anyway and counts the kept times that were later than the recomputed one (a kept time may only be
 * earlier: an earlier due time costs a slow edge, a later one would run a block over an event). */
static int s_due_check = -1;
static unsigned long long s_due_kept, s_due_late;
static void bridge_due_check_report(void) {
    fprintf(stderr, "[due_check] kept=%llu later_than_recomputed=%llu\n", s_due_kept, s_due_late);
}
void interp_bridge_blk_dues_refresh(const CpuState *cpu) {
    if (s_due_check < 0) {
        const char *e = getenv("SNESRECOMP_DUE_CHECK");
        s_due_check = e && e[0] && e[0] != '0';
        if (s_due_check) atexit(bridge_due_check_report);
    }
    const uint64_t now = cpu->master_cycles;
    if (s_due_check) {
        if (g_cpu_aot_blk_due > now) { s_due_kept++; if (g_cpu_aot_blk_due > interp_bridge_blk_due(cpu)) s_due_late++; }
        if (g_cpu_aot_blk_irq_due > now) { s_due_kept++; if (g_cpu_aot_blk_irq_due > interp_bridge_blk_irq_due(cpu)) s_due_late++; }
    }
    if (g_cpu_aot_blk_due <= now) g_cpu_aot_blk_due = interp_bridge_blk_due(cpu);
    if (g_cpu_aot_blk_irq_due <= now) g_cpu_aot_blk_irq_due = interp_bridge_blk_irq_due(cpu);
    if (g_cpu_aot_blk_beam_due <= now) g_cpu_aot_blk_beam_due = interp_bridge_blk_beam_due(cpu);
}   /* with I clear */

/* Install (or remove) the capture hooks for this run. */
static void bridge_aot_capture_install(void) {
    if (s_aot_chk_on < 0) {
        const char *e = getenv("SNESRECOMP_AOT_LOG_CHECK");
        s_aot_chk_on = e && e[0] && e[0] != '0';
        if (s_aot_chk_on) atexit(bridge_aot_check_report);
    }
    /* Compiled instructions go into the central bus queue on every board with a consumer of the S-CPU's cycles or of an access's
     * time (cart->logPublishes; SNESRECOMP_AOT_SA1_LOG=0 off) */
    static int env_on = -1;
    if (env_on < 0) {
        const char *e = getenv("SNESRECOMP_AOT_SA1_LOG");
        env_on = !(e && e[0] == '0');
        if (env_on && (s_aot_chk_on || getenv("SNESRECOMP_AOT_SA1_LOG_STATS"))) atexit(bridge_alog_report);
    }
    Cart *const cart = g_snes ? g_snes->cart : NULL;
    const bool on = env_on && cart && cart->logPublishes && cart->noteCpuCycle;
    if (!on && s_alog.on) bridge_alog_drop();
    s_alog.on = on;
    {
        static int ib_env = -1;
        if (ib_env < 0) { const char *e = getenv("SNESRECOMP_SA1_INTERP_PATTERN"), *l = getenv("SNESRECOMP_SA1_PATTERN_LOCKS"); ib_env = !(e && e[0] == '0') && !(l && l[0] == '0'); }
        s_ib.on = on && ib_env && cart->noteCpuPattern;
        if (!s_ib.on) s_ib.published = false;
        static int qc_env = -1;   /* cached: this runs at every interp_bridge_run_ex2, and an uncached getenv scans the environment */
        if (qc_env < 0) qc_env = getenv("SNESRECOMP_INTERP_QUEUE_CHECK") != NULL || (DESYNC_CHECK_BUILD && desync_audit());
        s_ib.check_abort = qc_env;
    }
    if (on) bridge_ses_report_once();
    g_cpu_aot_note_hook = s_aot_chk_on || on ? bridge_aot_note : NULL;
    g_cpu_aot_instruction_pc_hook = s_aot_chk_on || on ? bridge_aot_record_close : NULL;
    if (cart) {
        cart->sa1PresyncHook = on ? bridge_alog_partial : NULL;
        cart->cycleLogHook = on ? bridge_alog_foreign : NULL;
    }
}

/* A region-paced compiled instruction that stays compiled, at its start: the
 * host's per-instruction hook, as the interpreter calls it (a frame driver that
 * judges the last instruction before an interrupt needs every one), and
 * SNESRECOMP_CYC_WATCH's line with the start clock (the interpreter's
 * `start=`). */
void cpu_aot_insn_begin(const CpuState *cpu, uint32_t pc16) {
    s_insn_begun++;
    s_blk_hdma.on = false;   /* a merged block is no longer the latest instruction */
    const uint32_t pc24 = ((uint32_t)cpu->PB << 16) | (pc16 & 0xFFFF);
    if (s_alog.active) bridge_alog_settle(cpu, pc24);   /* before the record below is replaced */
    if (g_interp_hb_stats_on) interp_hb_stats_insn();
    /* The latest instruction now, for an event the next beam walk places. */
    s_aot_insn.pc24 = pc24;
    s_aot_insn.start = cpu->master_cycles;
    s_aot_insn.cpu = cpu; s_cio_last = false;
    if (g_cpu_aot_note_hook) bridge_aot_record_begin(cpu, pc24);
    if (s_alog.on) bridge_alog_begin(cpu, pc24);
    s_halt_n = 0;   /* the halts noted from here on are this instruction's (interp_bridge_last_cycle_start) */
    if (g_interp_bridge_pc_hook)
        g_interp_bridge_pc_hook(pc24, cpu->m_flag ? 1 : 0, cpu->x_flag ? 1 : 0);
    static int on = -1;
    static unsigned long lo, hi;
    if (on < 0) {
        const char *e = getenv("SNESRECOMP_CYC_WATCH");
        on = (e && e[0] && sscanf(e, "%lx-%lx", &lo, &hi) == 2) ? 1 : 0;
    }
    if (!on || pc24 < lo || pc24 > hi) return;
    extern int snes_frame_counter;
    fprintf(stderr, "[acyc] f=%d pc=$%06X start=%llu\n", snes_frame_counter,
            (unsigned)pc24, (unsigned long long)cpu->master_cycles);
}

/* Plain boards' merged runs (generated code, g_cpu_aot_blk_hooks set): the host's per-instruction hook and the statistics see each
 * member where its own begin would have reported it. */
void cpu_aot_blk_member(const CpuState *cpu, uint32_t pc24, unsigned mx) {
    (void)cpu;
    if (g_interp_hb_stats_on) interp_hb_stats_insn();
    if (g_interp_bridge_pc_hook) g_interp_bridge_pc_hook(pc24, (mx & 2u) ? 1 : 0, (mx & 1u) ? 1 : 0);
}
/* The last member of a plain board's merged run begins: what cpu_aot_insn_begin leaves for the next boundary's beam walk (the latest
 * instruction, its start clock, the halts noted from here on). */
void cpu_aot_blk_mark(const CpuState *cpu, uint32_t pc16, unsigned n) {
    s_blk_entered++; s_blk_insns += n;
    s_aot_insn.pc24 = ((uint32_t)cpu->PB << 16) | (pc16 & 0xFFFF);
    s_aot_insn.start = cpu->master_cycles;
    s_aot_insn.cpu = cpu; s_cio_last = false;
    s_halt_n = 0;
}
/* A plain board's run whose head found a beam point (an HDMA) possibly inside it: its cycles in bus order, replayed member after member on
 * a scratch interpreter from the registers the run starts with (writes go nowhere), so the beam walk at the run's end places the halt as
 * it does inside the same instructions run one by one. Valid while the run's last member is the latest instruction (cpu_aot_blk_mark
 * sets its start): the start the last member will have is kept here. Nothing is kept when the replay does not fit. */
void cpu_aot_blk_halt_prep(const CpuState *cpu, const CpuAotBlkInsn *in, unsigned n) {
    s_blk_hdma.on = false;
    if (!g_snes || !n || cpu->emulation > 1) return;
    BridgeReplay r;
    Interp816 st;
    uint32_t clk = 0, last_off = 0;
    unsigned cn = 0;
    for (unsigned i = 0; i < n; i++) {
        if (!i) bridge_replay_once(cpu, in[0].pc24, cpu->S, &r, &st);
        else {
            memset(&r, 0, sizeof r);
            st.mem = &r;
            st.pc = (uint16_t)in[i].pc24; st.k = (uint8_t)(in[i].pc24 >> 16);
            (void)interp816_replayOpcode(&st);
        }
        if (!r.n || r.n > kBridgeCycleMax || cn + r.n > kBlkCyclesMax) return;
        if (i + 1 == n) last_off = clk;
        for (unsigned k = 0; k < r.n; k++) {
            clk += r.cycles[k].speed;
            s_blk_hdma.cycles[cn + k] = (BridgeCycle){(uint16_t)clk, r.cycles[k].speed, r.cycles[k].read};
        }
        cn += r.n;
    }
    s_blk_hdma.n = cn; s_blk_hdma.start = cpu->master_cycles; s_blk_hdma.pc24 = in[n - 1].pc24;
    s_blk_hdma.next_pc = ((uint32_t)st.k << 16) | st.pc;
    s_blk_hdma.last_start = cpu->master_cycles + last_off; s_blk_hdma.total = clk; s_blk_hdma.plain = true;
    s_blk_hdma.on = true;
}

/* A merged block of no-access instructions at the head of a run (generated code in block mode; designs/central-queue.md, C). The head
 * has seen that nothing is due inside the block (CPU_AOT_BLK_FITS). The previous instruction closes first, as the head of an
 * instruction closes it; then the block begins and its cycles are published whole in start order, contiguous, as entries of the
 * pattern size (an instruction's cycles are never split), exactly the cycles the instructions would publish one by one; its end
 * is the block's, closed by whatever comes next (bridge_alog_close_blk). False (nothing changed but that close): the block is
 * not published here, the per-instruction path runs it. */
enum { kBlkMaxInsns = 24, kBlkMaxCycles = 96 };
/* The host's per-instruction hook (the beam frame driver's last-instruction record, a coverage recorder) sees every instruction of the
 * block, in order, as the instructions' own begins would report them: nothing it can observe moves inside a block. */
static void blk_pc_hook(const CpuAotBlkInsn *in, unsigned n) {
    if (!g_interp_bridge_pc_hook) return;
    for (unsigned i = 0; i < n; i++) g_interp_bridge_pc_hook(in[i].pc24, (in[i].mx & 2u) ? 1 : 0, (in[i].mx & 1u) ? 1 : 0);
}
bool cpu_aot_blk_enter(CpuState *cpu, const CpuAotBlkInsn *in, unsigned n) {
    const uint32_t pc24 = in[0].pc24;
    if (s_alog.active) cpu_aot_instruction_boundary_at(cpu, (uint16_t)pc24);
    if (g_interp_hb_stats_on) for (unsigned i = 0; i < n; i++) interp_hb_stats_insn();
    if (!s_alog.on) {   /* no consumer of the cycles: what an instruction's begin leaves for the beam walk */
        blk_pc_hook(in, n);
        s_aot_insn.pc24 = pc24; s_aot_insn.start = cpu->master_cycles; s_aot_insn.cpu = cpu; s_cio_last = false;
        s_halt_n = 0;
        return true;
    }
    if (!s_ib.on || s_sa1_early_next || n > kBlkMaxInsns) { s_blk_declined++; return false; }
    AotBusCycle bc[kBlkMaxCycles];
    unsigned ci[kBlkMaxInsns + 1], cn = 0;   /* the first cycle of each instruction */
    static const AotAccess none[INTERP816_DECODE_DATA];
    static const AotAccess nostack[8];
    /* An access member (mx bit 2: the head tested that every access it makes is work RAM, direct page or stack, which no coprocessor
     * reads or writes and which all run at the slow bus speed): its data and stack cycles are published at a work-RAM address; on a board
     * whose log keeps no history (cpu_log_append moves only the frontier) the address is not read by anyone. */
    static const AotAccess wram_data[INTERP816_DECODE_DATA] = { {0x7E0100u, 0x7E0101u}, {0x7E0100u, 0x7E0101u}, {0x7E0100u, 0x7E0101u}, {0x7E0100u, 0x7E0101u} };
    static const AotAccess wram_stack[8] = { {0x000100u, 0x000100u}, {0x000100u, 0x000100u}, {0x000100u, 0x000100u}, {0x000100u, 0x000100u},
                                             {0x000100u, 0x000100u}, {0x000100u, 0x000100u}, {0x000100u, 0x000100u}, {0x000100u, 0x000100u} };
    const bool acc_ok = g_snes->cart->logLean && !g_snes->cart->sa1;
    uint32_t total = 0;
    for (unsigned i = 0; i < n; i++) {
        const AotShape *sh = aot_cycle_shape(in[i].op, cpu->emulation, in[i].mx & 2u, in[i].mx & 1u, 0u);
        const bool acc = (in[i].mx & 4u) != 0;
        if (!sh || ((sh->n_stack || sh->n_data) && !(acc && acc_ok)) || sh->n_data > INTERP816_DECODE_DATA || sh->n_stack > 8 ||
            sh->n > SA1_PATTERN_MAX || cn + sh->n > kBlkMaxCycles) return false;
        ci[i] = cn;
        cn += aot_shape_expand(sh, in[i].pc24, acc ? wram_data : none, acc ? wram_stack : nostack, bc + cn);
    }
    ci[n] = cn;
    uint8_t len[kBlkMaxCycles];
    for (unsigned k = 0; k < cn; k++) { len[k] = bc[k].kind == AOT_CY_INTERNAL ? 6u : (uint8_t)bridge_region_speed(bc[k].addr); total += len[k]; }
    const uint64_t i0 = cpu->master_cycles;
    /* A DRAM refresh point inside the block: published in its place (the entry follows the cycle the point falls in, the cycles after it are
     * 40 clocks later, as the per-cycle path publishes it); the clock takes the stall at the next boundary. The SA-1's boards keep it out. */
    unsigned rk = cn;   /* the refresh follows cycle rk-1 (rk == cn: after the block's last cycle; none when no point falls in it) */
    bool has_refresh = false;
    if (snes_refresh_at_beam()) {
        const uint64_t p = snes_next_refresh(g_snes, i0 - 1u), point = p >= i0 ? p - i0 : 0;
        if (point <= total) {
            if (!bridge_blk_halts_in_block()) { s_ib_fallback[F_REFRESH]++; s_blk_declined++; return false; }
            uint32_t off = 0;
            for (unsigned k = 0; k < cn; k++) { off += len[k]; if (point <= off) { rk = k + 1; break; } }
            has_refresh = true;
        }
    }
    /* The SA-1 can raise its IRQ line inside this block (I clear, the line low, nothing says when): it is run to the block end, stopping at
     * its raise (part 2). Caught up to where the S-CPU is first, as the boundary before the block does in per-instruction mode. */
    Cart *const cart = g_snes->cart;
    bool probe = false;
    s_blk_enter_i[cpu->_flag_I ? 1 : 0]++;
    const bool force_cut = cart->sa1 && n >= 2 && bridge_blk_probe_mode() == 3 && cart->twoWay >= 2 && !cart->superfx && !cart->cx4 && !cart->dsp1 && !cart->sdd1;
    if (force_cut) {
        if (cart_link_irq_due(cart) != UINT64_MAX || !cart_sa1_probe_prepare(cart) || cart_link_irq_due(cart) != UINT64_MAX || s_confirm.left) { s_probe_declined++; s_blk_declined++; return false; }
        probe = true;
    } else if (s_irq_cart_line && cart->sa1 && bridge_blk_probe_on() && sa1_cpu_irq_enabled(cart->sa1) &&
        !cpu->_flag_I && (bridge_blk_probe_mode() == 2 || !sa1_cpu_irq_quiet_until(cart->sa1, i0))) {
        if (!cart_sa1_probe_ok(cart) || sa1_irq_line_now(cart->sa1) || !cart_sa1_probe_prepare(cart) ||
            !cart_sa1_probe_ok(cart) || sa1_irq_line_now(cart->sa1) || s_confirm.left) { s_probe_declined++; s_blk_declined++; return false; }
        probe = true;
    }
    s_blk_entered++; s_blk_insns += n;
    blk_pc_hook(in, n);
    s_aot_insn.pc24 = pc24; s_aot_insn.start = i0; s_aot_insn.cpu = cpu; s_cio_last = false;
    bridge_alog_begin(cpu, pc24);
    s_halt_n = 0;
    s_alog.busy = true; s_ses_busy = true;
    uint32_t last = bc[0].addr & 0xffffffu, off = 0;
    if (probe) {
        /* Each instruction is published as its own entry with its anticipated fetch, exactly as the per-instruction path publishes it
         * (so the SA-1 log is the same), and a mark of the log's bookkeeping is kept after each: the entries after a boundary can then be
         * popped. The last instruction is ended by whatever follows the block. */
        CpuLogMark marks[kBlkMaxInsns];
        uint64_t ends[kBlkMaxInsns];
        for (unsigned k = 0; k < cn; k++) if (bc[k].kind != AOT_CY_INTERNAL) last = bc[k].addr & 0xffffffu;
        uint64_t t = i0;
        for (unsigned i = 0; i < n; i++) {
            const AotShape *sh = aot_cycle_shape(in[i].op, cpu->emulation, in[i].mx & 2u, in[i].mx & 1u, 0u);
            uint32_t own = 0;
            for (unsigned k = ci[i]; k < ci[i + 1]; k++) own += len[k];
            bridge_sa1_insn_begin(t);
            bridge_ib_publish(in[i].pc24, sh, none, nostack, NULL);
            if (!s_ib.published) { fprintf(stderr, "[block] probe: instruction %u at %06X not published\n", i, (unsigned)in[i].pc24); abort(); }
            s_ib.k = s_ib.n;
            t += own; ends[i] = t; off += own;
            if (i + 1 < n) { bridge_sa1_insn_end(own, t, in[i + 1].pc24); cpu_log_mark(cart, &marks[i]); }
        }
        s_alog.busy = false; s_ses_busy = false;
        s_alog.pre = true; s_alog.blk = true; s_alog.blk_n = n; s_alog.blk_last = last;
        s_alog.n = s_alog.logged = 0; s_alog.off = off;
        s_probe_runs++;
        const uint64_t sync0 = sa1_sync_clock(cart->sa1);
        uint64_t raise;
        uint64_t run_to = t;
        if (force_cut) run_to = ends[(unsigned)((i0 * 0x9E3779B97F4A7C15ull) >> 40) % (n - 1)];
        const bool rz = cart_sa1_run_to_raise(cart, run_to, &raise);
        const bool forced = force_cut && !rz;
        if (forced) raise = run_to;
        if (rz || forced) {
            if (rz) s_probe_raises++;
            if (raise <= i0) { fprintf(stderr, "[block] probe: the raise at %llu is not after the block start %llu\n", (unsigned long long)raise, (unsigned long long)i0); abort(); }
            unsigned kk = 0;
            while (kk < n && ends[kk] < raise) kk++;
            if (kk + 1 < n) {   /* the take edge is inside the block: instructions 0..kk run, confirmed; the entries after it go */
                if (!sa1_log_cut_after(cart->sa1, ends[kk])) { fprintf(stderr, "[block] probe: no entry at %llu to cut after\n", (unsigned long long)ends[kk]); abort(); }
                cpu_log_cut_to(cart, &marks[kk]);
                sa1_set_sync_clock(cart->sa1, sync0);   /* the S-CPU has asked for no more than it had */
                s_probe_cuts++;
                s_confirm.left = kk + 1;
                s_alog.active = s_alog.closed = s_alog_end_due = s_alog.busy = s_alog.pre = s_alog.blk = false;
                s_alog.logged = s_alog.n = s_alog.acc_seen = 0; s_alog.off = 0;
                s_aot_insn.live = false;
                s_ses_active = false; s_ib.published = false;
                s_blk_entered--; s_blk_insns -= n;
                return false;
            }
            s_probe_late++;
            CPU_AOT_EDGE_RESET();   /* the raise is at the block's end: the next head takes the slow path and polls there */
        }
        return true;
    }
    /* Units: the instructions, with the one the refresh falls in split after its cycle. */
    unsigned cu[kBlkMaxInsns + 2], nu = 0;
    for (unsigned i = 0; i <= n; i++) {
        if (has_refresh && rk > ci[i] && i < n && rk < ci[i + 1]) cu[nu++] = ci[i], cu[nu++] = rk;
        else cu[nu++] = ci[i];
    }
    nu--;   /* units are cu[u]..cu[u+1] */
    uint64_t shift = 0;   /* the refresh stall once it is published */
    bool refresh_end = false;
    for (unsigned a = 0; a < nu;) {
        unsigned b = a;   /* units a..b-1 make one entry: as many whole units as the pattern holds, none across the refresh */
        while (b < nu && cu[b + 1] - cu[a] <= SA1_PATTERN_MAX && !(has_refresh && cu[b] == rk && b > a)) b++;
        if (has_refresh && b == a) b = a + 1;
        Sa1Pattern pat;
        pat.starts = 0;
        uint32_t addr[SA1_PATTERN_MAX], mem = 0, sum = 0;
        for (unsigned i = a; i < b; i++) if (i > a) pat.starts |= (uint16_t)(1u << (cu[i] - cu[a]));   /* the instruction boundaries inside the entry */
        for (unsigned k = cu[a]; k < cu[b]; k++) {
            const unsigned j = k - ci[a];
            if (bc[k].kind != AOT_CY_INTERNAL) { last = bc[k].addr & 0xffffffu; mem = aot_lock_mem_class(last); }
            addr[j] = last;
            pat.len[j] = len[k];
            pat.mem[j] = (uint8_t)mem;
            sum += len[k];
        }
        pat.n = (uint8_t)(cu[b] - cu[a]);
        pat.own = (uint16_t)sum;
        pat.first_addr = addr[0];
        pat.last_addr = last;
        pat.addr = addr;
        cpu_log_append_pattern(g_snes->cart, i0 + off + shift, &pat);
        off += sum;
        s_ib_entries++; s_ib_cycles += pat.n;
        a = b;
        if (has_refresh && !shift && cu[a] == rk) {
            s_sa1_refresh_logged = true; s_sa1_refresh_len = 40u;
            if (rk < cn) {   /* before the next cycle, on its address (an internal cycle keeps the one before) */
                const uint32_t radr = bc[rk].kind != AOT_CY_INTERNAL ? (bc[rk].addr & 0xffffffu) : last;
                ses_publish_refresh(i0 + off, radr);
                shift = 40u;
            } else { s_sa1_refresh_pending = true; s_sa1_refresh_at = i0 + off; refresh_end = true; }   /* published by the instruction's end, before the next fetch */
        }
    }
    (void)refresh_end;
    s_alog.busy = false; s_ses_busy = false;
    s_ses_end = i0 + off + (shift ? shift : 0);
    s_alog.pre = true;
    s_alog.blk = true;
    s_alog.blk_n = n;
    s_alog.blk_last = last;
    s_alog.n = s_alog.logged = 0;
    s_alog.off = off;
    {   /* the block's cycles, for a halt that falls inside it */
        uint32_t clk = 0;
        for (unsigned k = 0; k < cn; k++) {
            clk += len[k];
            s_blk_hdma.cycles[k] = (BridgeCycle){(uint16_t)clk, len[k], bc[k].kind != AOT_CY_INTERNAL && bc[k].read};
        }
        s_blk_hdma.n = cn; s_blk_hdma.start = i0; s_blk_hdma.pc24 = pc24;
        s_blk_hdma.next_pc = (in[n - 1].pc24 & 0xFF0000u) | (uint16_t)(in[n - 1].pc24 + in[n - 1].len);
        s_blk_hdma.on = true;
    }
    return true;
}

int interp_bridge_lle_master_deadline_reached(const CpuState *cpu) {
    /* SNESRECOMP_DEADLINE_DIAG=1: report why the bound is not firing.
     *
     * Every generated block polls this, so a host that arms a deadline and
     * still hangs cannot tell whether the deadline was never reached or one of
     * the two depth guards is zero -- the guards are file-static and invisible
     * from outside. Rate-limited to a handful of lines. */
    if (cpu && s_lle_master_deadline != 0 &&
        cpu->master_cycles >= s_lle_master_deadline &&
        !(s_lle_sched_depth > 0 && s_interp_bounce_owner_depth > 0)) {
        static int diag_n = -1;
        if (diag_n < 0) diag_n = getenv("SNESRECOMP_DEADLINE_DIAG") ? 0 : 1000;
        if (diag_n < 8) {
            diag_n++;
            fprintf(stderr,
                    "[deadline_diag] past deadline but suppressed: "
                    "sched_depth=%d bounce_owner_depth=%d master=%llu "
                    "deadline=%llu\n",
                    s_lle_sched_depth, s_interp_bounce_owner_depth,
                    (unsigned long long)cpu->master_cycles,
                    (unsigned long long)s_lle_master_deadline);
        }
    }
    /* A refresh stop (the host's own deadline is the next DRAM refresh point and nothing harder is due) is charged
     * here and compiled code goes on: no unwind, no class-1 handback. The boundary mark follows the clock the
     * stall moved, so the IRQ judgement below still sees this edge. */
    if (__builtin_expect(s_refresh_inplace != NULL, 0) && cpu && !cpu_aot_resume_armed() && s_lle_sched_depth > 0 &&
        s_interp_bounce_owner_depth > 0 && s_lle_master_deadline != 0 && cpu->master_cycles >= s_lle_master_deadline) {
        const int marked = s_aot_boundary_marked && cpu->master_cycles == s_aot_boundary_master;
        uint64_t next = 0;
        if (s_refresh_inplace(&next) && next > cpu->master_cycles) {
            s_lle_master_deadline = next;
            s_refresh_inplace_n++;
            if (marked) s_aot_boundary_master = cpu->master_cycles;
        }
    }
    const int ctx = cpu && !cpu_aot_resume_armed() && s_lle_sched_depth > 0 && s_interp_bounce_owner_depth > 0;
    const int dl = ctx && s_lle_master_deadline != 0 && cpu->master_cycles >= s_lle_master_deadline;
    int reached = dl || (ctx && irq_deadline_hit(cpu));
    /* An IRQ due at an edge of region-paced code: the host may take it here (interp_bridge.h, EDGE_IRQ_*). The edge
     * must be the one cpu_aot_edge_events just reached at this very clock, and the interpreter's multiply/divide must
     * not be running. */
    if (reached && !dl && s_edge_irq_hook && g_snes && !g_snes->aluCtr && g_cpu_aot_edge_pc24 &&
        g_cpu_aot_edge_master == cpu->master_cycles) {
        uint64_t next = 0;
        uint32_t redirect = 0;
        const uint32_t pc24 = g_cpu_aot_edge_pc24;
        g_cpu_aot_edge_pc24 = 0;                      /* one decision per edge */
        const int r = s_edge_irq_hook(pc24, &next, &redirect);
        if (r == EDGE_IRQ_WAIT) {
            reached = 0;
        } else if (r == EDGE_IRQ_TAKEN) {
            reached = 0;
            s_edge_irq_n++;
            s_aot_boundary_marked = 0;
            if (next) s_lle_master_deadline = next;
        } else if (r == EDGE_IRQ_DIVERTED) {
            s_edge_irq_n++;
            s_edge_redirect_pc24 = redirect;          /* the frame's yield unwinds to here, not to its own block */
            s_edge_redirect_valid = redirect != 0;
        }
    }
    if (reached) {
        s_lle_next_unwind_is_deadline = 1;
        static int fired = -1;
        if (fired < 0) fired = getenv("SNESRECOMP_DEADLINE_DIAG") ? 0 : 1000;
        if (fired < 4) {
            fired++;
            fprintf(stderr, "[deadline_diag] FIRED master=%llu deadline=%llu "
                    "sched=%d bounce=%d S=%04X X=%04X Y=%04X "
                    "DB=%02X D=%04X PB=%02X m=%u x=%u\n",
                    (unsigned long long)cpu->master_cycles,
                    (unsigned long long)s_lle_master_deadline,
                    s_lle_sched_depth, s_interp_bounce_owner_depth,
                    (unsigned)cpu->S, (unsigned)cpu->X, (unsigned)cpu->Y,
                    (unsigned)cpu->DB, (unsigned)cpu->D, (unsigned)cpu->PB,
                    (unsigned)cpu->m_flag, (unsigned)cpu->x_flag);
        }
    }
    return reached;
}

RecompReturn interp_bridge_aot_rti(CpuState *cpu, uint32 popped_pc24) {
    s_last_rti_pc24 = popped_pc24 & 0xFFFFFFu;
    if (s_interp_bridge_depth > 0 && s_interp_owner_is_scheduler) {
        /* The handler's frame is done, not suspended: nothing to resume later. */
        s_aot_captured = 1;
        return interp_bridge_lle_yield_unwind(cpu, popped_pc24 & 0xFFFFFFu);
    }
    return RECOMP_RETURN_NORMAL;
}

RecompReturn interp_bridge_lle_yield_unwind(CpuState *cpu, uint32 resume_pc24) {
    /* An interrupt taken at this edge whose handler did not return to it: the owner goes on where the handler
     * returned. The frame's record (aot_resume_capture) would name the wrong place, so none is made. */
    if (s_edge_redirect_valid) {
        resume_pc24 = s_edge_redirect_pc24;
        s_edge_redirect_valid = 0;
        s_aot_captured = 1;
    }
    if (g_interp_hb_stats_on)
        interp_hb_stats_unwind(cpu, resume_pc24, s_lle_next_unwind_is_deadline, s_lle_master_deadline);
    /* DIAGNOSTIC (SNESRECOMP_TRAP_YIELD=<lo>-<hi> hex pc24 range): print every
     * LLE yield unwind whose resume PC falls in the range, with the live guest
     * S and the function that yielded. A yield mid-body returns the unwind
     * sentinel, which every caller propagates as `return _r - 1` — so a yield
     * deep in a call chain makes each ancestor exit without its epilogue. This
     * names the originating block. Env-gated, zero cost when unset. */
    {
        static int s_ty_init = 0;
        static unsigned long s_ty_lo = 0, s_ty_hi = 0;
        if (!s_ty_init) {
            s_ty_init = 1;
            const char *e = getenv("SNESRECOMP_TRAP_YIELD");
            if (!e || sscanf(e, "%lx-%lx", &s_ty_lo, &s_ty_hi) != 2) {
                s_ty_lo = 1; s_ty_hi = 0;   /* empty range = disabled */
            }
        }
        if (s_ty_lo <= s_ty_hi &&
            (unsigned long)(resume_pc24 & 0xFFFFFFu) >= s_ty_lo &&
            (unsigned long)(resume_pc24 & 0xFFFFFFu) <= s_ty_hi) {
            extern int snes_frame_counter;
            extern const char *g_last_recomp_func;
            fprintf(stderr,
                "[trap-yield] f%d resume=$%06X S=$%04X func=%s deadline=%d depth=%d\n",
                snes_frame_counter, (unsigned)(resume_pc24 & 0xFFFFFFu),
                (unsigned)cpu->S,
                g_last_recomp_func ? g_last_recomp_func : "?",
                (int)s_lle_next_unwind_is_deadline,
                (int)s_interp_bounce_owner_depth);
            fflush(stderr);
        }
    }
    (void)cpu;
    /* A JMP-reached primitive (task-die / scheduler-dispatch) arrives via a
     * gen tail-call that armed a tailcall return context for a callee that
     * never takes it (the hle wrapper has no prologue). Swallow it here so
     * the NEXT emitted function entered (the next bounce) can't adopt a
     * stale _entry_s/_hrv. */
    /* Every unwind from compiled code to the scheduler: a deadline, or a
     * transfer the variant cannot follow (a branch out of its CFG). */
#if SNESRECOMP_TRACE
    if (s_lle_next_unwind_is_deadline) cpu_trace_beam_retract(resume_pc24);
#endif
    if (!s_aot_captured) aot_resume_capture(cpu, resume_pc24);
    s_aot_captured = 0;
    cpu_take_tailcall_return_context(NULL, NULL);
    lle_unwind_arm(resume_pc24, s_interp_bounce_owner_depth,
                   s_lle_next_unwind_is_deadline,
                   INTERP_RESUME_SITE_YIELD_PRIMITIVE, cpu ? cpu->S : 0);
    s_lle_next_unwind_is_deadline = 0;
    return (RecompReturn)RECOMP_RETURN_LLE_UNWIND_BASE;
}

int interp_bridge_has_direct_paired_bounce(void) {
    if (s_interp_bounce_owner_depth <= 0)
        return 0;
    if (s_interp_bounce_recomp_base < 0 ||
        g_recomp_stack_top <= s_interp_bounce_recomp_base + 1)
        return 1;

    /* A generated root may reach its terminal return through one or more
     * architectural tail transfers. Those transfers add host frames, but
     * every callee inherits the root's _entry_s watermark; semantically they
     * are still the direct paired bounce owned by the active interpreter.
     *
     * A real nested JSR/JSL has a lower entry S and therefore fails this
     * test. Its rewritten return continues to use the compiled-ancestor
     * SKIP path, while a pure tail chain is handed back to the interpreter. */
    const int base = s_interp_bounce_recomp_base;
    const uint16_t root_entry_s = g_cpu_entry_s[base];
    for (int i = base + 1; i < g_recomp_stack_top; i++) {
        if (g_cpu_entry_s[i] != root_entry_s)
            return 0;
    }
    return 1;
}

int interp_bridge_return_targets_owner(uint16 ret_s, uint16 post_s) {
    if (s_interp_bounce_owner_depth <= 0 ||
        s_interp_bounce_recomp_base < 0 ||
        !s_interp_owner_exit_valid)
        return 0;

    const int base = s_interp_bounce_recomp_base;
    if (base >= g_recomp_stack_top)
        return 0;

    /* A generated child can manually discard enough guest-stack data that its
     * final RTS/RTL returns past the generated bounce root and into a caller
     * that is currently being interpreted. That caller has no entry in
     * g_cpu_entry_s[], so the ordinary compiled-ancestor lookup cannot name
     * it. The real continuation is the PC just popped by the return; the
     * caller uses this predicate to arm the existing LLE unwind sentinel and
     * hand that PC back to the owning interpreter.
     *
     * Require both boundaries:
     *   1. ret_s is shallower than the generated bounce root, proving that the
     *      popped frame is not owned by any frame in this bounce; and
     *   2. the return stays inside this interpreter, or consumes precisely
     *      its own entry frame. The latter completes a finite host call;
     *      its popped PC must not be interpreted as a compiled ancestor's
     *      continuation.
     *
     * The 65816 stack grows downward; a small positive unsigned delta means
     * "shallower", while zero/large deltas remain at or below the watermark. */
    const uint16 root_delta = (uint16)(ret_s - g_cpu_entry_s[base]);
    if (root_delta == 0 || root_delta >= 0x8000u)
        return 0;

    return !interp_owner_crossed(post_s) || ret_s == s_interp_owner_exit_s;
}

void interp_bridge_set_lle_bounce_exclusions(const uint32 *targets,
                                              size_t count) {
    if (count > sizeof(s_lle_bounce_exclusions) /
                    sizeof(s_lle_bounce_exclusions[0]))
        count = sizeof(s_lle_bounce_exclusions) /
                sizeof(s_lle_bounce_exclusions[0]);
    s_lle_bounce_exclusion_count = count;
    for (size_t i = 0; i < count; i++)
        s_lle_bounce_exclusions[i] = targets[i] & 0xFFFFFFu;
}

/* Yield-mode bounce switch. Env SNESRECOMP_LLE_BOUNCE overrides; the build
 * default comes from SNESRECOMP_LLE_BOUNCE_DEFAULT so an immature variant
 * can ship interpret-everything while its cfg is enriched (Rockman X JP:
 * its auto-discovered compiled bodies have never passed a fixes pass, and
 * the bounced-vs-interpreted differential splits wholesale at cp2 — bounce
 * stays off there until the tier-2 loop matures the cfg). Rich validated
 * cfgs default ON — compiled task bodies are the point. The env is also the
 * co-sim differential lever: bounced (=1) vs interpreted (=0) must be
 * guest-state bit-exact; any persistent split is a recompiler bug. */
#ifndef SNESRECOMP_LLE_BOUNCE_DEFAULT
#define SNESRECOMP_LLE_BOUNCE_DEFAULT 1
#endif
static int s_scheduler_aot_policy = -1;
void interp_bridge_set_scheduler_aot_policy(int enabled) {
    s_scheduler_aot_policy = enabled < 0 ? -1 : enabled != 0;
}
static int lle_yield_bounce_enabled(void) {
    if (s_scheduler_aot_policy >= 0) return s_scheduler_aot_policy;
    static int v = -1;
    if (v < 0) {
        const char *e = getenv("SNESRECOMP_LLE_BOUNCE");
        v = (e && e[0]) ? (e[0] != '0') : SNESRECOMP_LLE_BOUNCE_DEFAULT;
    }
    return v;
}

/* Target-scoped LLE differential: keep the rich scheduler/AOT bounce enabled
 * globally while forcing one suspect call through the byte interpreter.
 * Value is a hex PC24 (LoROM mirrors compare equal). */
static int lle_bounce_target_excluded(uint32_t target_pc24) {
    static int s_init;
    static uint32_t s_target = 0xFFFFFFFFu;
    if (!s_init) {
        const char *v = getenv("SNESRECOMP_LLE_INTERP_TARGET");
        if (v && *v)
            s_target = (uint32_t)strtoul(v, NULL, 16) & 0xFFFFFFu;
        ensure_interp_file_targets_loaded();
        s_init = 1;
    }
    if (s_target != 0xFFFFFFFFu &&
        (target_pc24 & 0x7FFFFFu) == (s_target & 0x7FFFFFu))
        return 1;
    for (size_t i = 0; i < s_lle_bounce_exclusion_count; i++) {
        if ((target_pc24 & 0x7FFFFFu) ==
            (s_lle_bounce_exclusions[i] & 0x7FFFFFu))
            return 1;
    }
    if (s_interp_file_count) {
        uint32_t key = target_pc24 & 0xFFFFFFu;
        if (bsearch(&key, s_interp_file_targets, s_interp_file_count,
                    sizeof key, interp_file_target_cmp))
            return 1;
    }
    return 0;
}

/* Safety cap: a coverage gap must never wedge the host in an unbounded loop.
 * A real self-contained routine is thousands–tens-of-thousands of steps; a
 * bail means the interpreted routine didn't terminate (an infinite loop —
 * e.g. a garbage indirect target from upstream-corrupted state, as the
 * $0FE8B7 / JMP ($0012)=$FFFF investigation showed). Default 2M is well clear
 * of any real routine while keeping a bail's freeze short; tunable via
 * SNESRECOMP_INTERP_STEP_CAP. (A proper fix detects the tight repeating-PC
 * loop and bails early — future work.) Native host suspension ends an
 * uninterrupted run: a resumed task receives a fresh budget, so this guard
 * cannot limit a correctly yielding coroutine's lifetime. */
static long interp_step_cap(void) {
    static long v = 0;
    if (v == 0) {
        const char *e = getenv("SNESRECOMP_INTERP_STEP_CAP");
        v = e ? atol(e) : 2000000L;
        if (v < 1000) v = 1000;
    }
    return v;
}

/* Opt-in diagnostic (SNESRECOMP_INTERP_TRACE=1): on a step-cap BAIL, dump the
 * entry path + the loop the interpreter was stuck in, so we can classify a
 * bail as hardware-wait spin vs wrong-target vs mis-decode. Off by default. */
typedef struct { uint32_t pc; uint8_t op; } ITraceEnt;
static int itrace_enabled(void) {
    static int v = -1;
    if (v < 0) v = getenv("SNESRECOMP_INTERP_TRACE") ? 1 : 0;
    return v;
}
static void itrace_dump(uint32_t entry, const ITraceEnt *head, int nhead,
                        const ITraceEnt *ring, long total) {
    fprintf(stderr, "[interp_trace] BAIL entry=$%06X total_steps=%ld\n",
            entry, total);
    fprintf(stderr, "[interp_trace] entry path:\n");
    for (int i = 0; i < nhead; i++)
        fprintf(stderr, "    [%d] $%06X op=$%02X\n", i, head[i].pc, head[i].op);
    /* Last 48 steps = the loop it is stuck in. */
    long start = total > 48 ? total - 48 : 0;
    fprintf(stderr, "[interp_trace] last %ld steps (the spin):\n", total - start);
    for (long i = start; i < total; i++) {
        const ITraceEnt *e = &ring[i & 255];
        fprintf(stderr, "    $%06X op=$%02X\n", e->pc, e->op);
    }
}

/* ── Always-on global interp step ring ─────────────────────────────────
 * The per-run head[]/ring[] above are stack locals — invisible to a
 * post-mortem or halt fired mid-run. This ring records EVERY interpreted
 * step (pc, op, sp, frame) continuously so a late observer can read the
 * interpreter's recent control flow backward (ring-buffer doctrine: no
 * arm-then-capture). 8192 entries ≈ several frames of pure-interp code. */
#define ITRACE_RECENT_LEN 8192
typedef struct { uint32_t pc; int32_t frame; uint16_t sp; uint8_t op; uint8_t pad; } ITraceRecentEnt;
static ITraceRecentEnt g_itrace_recent[ITRACE_RECENT_LEN];
static uint64_t g_itrace_recent_n = 0;

void interp_bridge_dump_recent_steps(int n, FILE *out) {
    if (!out) out = stderr;
    if (n <= 0 || (uint64_t)n > g_itrace_recent_n) n = (int)(g_itrace_recent_n < ITRACE_RECENT_LEN
                                                            ? g_itrace_recent_n : ITRACE_RECENT_LEN);
    if ((uint64_t)n > g_itrace_recent_n) n = (int)g_itrace_recent_n;
    fprintf(out, "[interp_recent] last %d interp steps (of %llu total):\n",
            n, (unsigned long long)g_itrace_recent_n);
    for (int i = n; i >= 1; i--) {
        const ITraceRecentEnt *e =
            &g_itrace_recent[(g_itrace_recent_n - (uint64_t)i) & (ITRACE_RECENT_LEN - 1)];
        fprintf(out, "  f%-6d $%06X op=%02X sp=%04X\n", e->frame, e->pc, e->op, e->sp);
    }
}

/* ── Always-on interpreter control-flow edge ring ──────────────────────
 * The step ring above answers "what ran last", which stops being useful the
 * moment the guest spins: 8192 steps of a two-instruction poll leave nothing
 * of the path that reached it, and a bail or halt reports only the spin.
 * This ring records control transfers instead -- a taken branch, a jump, a
 * call, a return, a BRK/COP vector, an interrupt or resume landing, a bounce
 * into compiled code, an entry into the bridge -- and folds a transfer that
 * repeats one of the last INTERP_EDGE_FOLD records into that record's count.
 * A spin costs one record per distinct transfer in its loop however long it
 * runs, so the arrival stays readable after the fact.
 *
 * Questions previously answered by arming a catch before the run (dump the
 * ring at the first / nth arrival at a PC; dump it when execution first
 * fetches from register or open-bus space) are queries over this ring: an
 * arrival is an edge whose to_pc24 is that PC. Debug-server `interp_edges`
 * filters it; halts and traps dump its tail.
 *
 * Detection is by discontinuity, so it needs no per-opcode hooks: each step
 * knows where the previous opcode would have fallen through to, and a PC
 * anywhere else is an edge from that opcode. */
#define INTERP_EDGE_RING_LEN 16384
#define INTERP_EDGE_FOLD 8
static InterpEdge g_interp_edges[INTERP_EDGE_RING_LEN];
static uint64_t g_interp_edges_n = 0;

/* 65816 instruction length at M=1/X=1; the eight accumulator immediates grow
 * by one when M=0 and the four index immediates when X=0. Generated from
 * recompiler/snes65816.py's opcode table. */
static const uint8_t k_interp_op_len[256] = {
    2, 2, 2, 2, 2, 2, 2, 2, 1, 2, 1, 1, 3, 3, 3, 4,  /* 0_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 3, 1, 1, 3, 3, 3, 4,  /* 1_ */
    3, 2, 4, 2, 2, 2, 2, 2, 1, 2, 1, 1, 3, 3, 3, 4,  /* 2_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 3, 1, 1, 3, 3, 3, 4,  /* 3_ */
    1, 2, 2, 2, 3, 2, 2, 2, 1, 2, 1, 1, 3, 3, 3, 4,  /* 4_ */
    2, 2, 2, 2, 3, 2, 2, 2, 1, 3, 1, 1, 4, 3, 3, 4,  /* 5_ */
    1, 2, 3, 2, 2, 2, 2, 2, 1, 2, 1, 1, 3, 3, 3, 4,  /* 6_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 3, 1, 1, 3, 3, 3, 4,  /* 7_ */
    2, 2, 3, 2, 2, 2, 2, 2, 1, 2, 1, 1, 3, 3, 3, 4,  /* 8_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 3, 1, 1, 3, 3, 3, 4,  /* 9_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 2, 1, 1, 3, 3, 3, 4,  /* A_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 3, 1, 1, 3, 3, 3, 4,  /* B_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 2, 1, 1, 3, 3, 3, 4,  /* C_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 3, 1, 1, 3, 3, 3, 4,  /* D_ */
    2, 2, 2, 2, 2, 2, 2, 2, 1, 2, 1, 1, 3, 3, 3, 4,  /* E_ */
    2, 2, 2, 2, 3, 2, 2, 2, 1, 3, 1, 1, 3, 3, 3, 4,  /* F_ */
};

unsigned rp_op_len(uint8_t op, int mf, int xf);
static unsigned interp_op_len(uint8_t op, int mf, int xf) {
    unsigned len = k_interp_op_len[op];
    if (!mf && (op & 0x1F) == 0x09) len++;          /* ORA/AND/EOR/ADC/BIT/LDA/CMP/SBC #imm */
    if (!xf && (op == 0xA0 || op == 0xA2 || op == 0xC0 || op == 0xE0)) len++;
    return len;
}

#ifdef SNESRECOMP_RAM_PROBE
unsigned rp_op_len(uint8_t op, int mf, int xf) { return interp_op_len(op, mf, xf); }
#endif

/* Where an opcode that does not transfer control falls through to. Program
 * counter increments wrap within the bank on the 65816. */
static uint32_t interp_fallthrough_pc(uint32_t pc24, uint8_t op, int mf, int xf) {
    return (pc24 & 0xFF0000u) |
           (uint16_t)((uint16_t)pc24 + interp_op_len(op, mf, xf));
}

static uint8_t interp_edge_kind_for_op(uint8_t op) {
    switch (op) {
    case 0x10: case 0x30: case 0x50: case 0x70: case 0x90: case 0xB0:
    case 0xD0: case 0xF0: case 0x80: case 0x82: return INTERP_EDGE_BRANCH;
    case 0x4C: case 0x5C: case 0x6C: case 0x7C: case 0xDC: return INTERP_EDGE_JUMP;
    case 0x20: case 0x22: case 0xFC: return INTERP_EDGE_CALL;
    case 0x60: case 0x6B: case 0x40: return INTERP_EDGE_RETURN;
    case 0x00: case 0x02: return INTERP_EDGE_VECTOR;
    default: return INTERP_EDGE_EXTERNAL;
    }
}

static void interp_edge_note(uint32_t from_pc24, uint32_t to_pc24,
                             uint8_t kind, uint8_t op, uint16_t sp) {
    extern int snes_frame_counter;
    from_pc24 &= 0xFFFFFFu;
    to_pc24 &= 0xFFFFFFu;
    const uint64_t n = g_interp_edges_n;
    const uint64_t back = n < INTERP_EDGE_FOLD ? n : INTERP_EDGE_FOLD;
    for (uint64_t i = 1; i <= back; i++) {
        InterpEdge *e = &g_interp_edges[(n - i) & (INTERP_EDGE_RING_LEN - 1)];
        if (e->to_pc24 == to_pc24 && e->from_pc24 == from_pc24 &&
            e->kind == kind) {
            e->count++;
            e->last_frame = snes_frame_counter;
            return;
        }
    }
    InterpEdge *e = &g_interp_edges[n & (INTERP_EDGE_RING_LEN - 1)];
    e->from_pc24 = from_pc24;
    e->to_pc24 = to_pc24;
    e->first_frame = e->last_frame = snes_frame_counter;
    e->count = 1;
    e->sp = sp;
    e->kind = kind;
    e->op = op;
    g_interp_edges_n = n + 1;
}

uint64_t interp_bridge_edge_total(void) { return g_interp_edges_n; }
int interp_bridge_edge_capacity(void) { return INTERP_EDGE_RING_LEN; }
int interp_bridge_edge_get(uint64_t seq, InterpEdge *out) {
    if (!out || seq >= g_interp_edges_n ||
        g_interp_edges_n - seq > INTERP_EDGE_RING_LEN)
        return 0;
    *out = g_interp_edges[seq & (INTERP_EDGE_RING_LEN - 1)];
    return 1;
}

const char *interp_bridge_edge_kind_name(int kind) {
    static const char *const names[INTERP_EDGE_KIND_COUNT] = {
        "?", "branch", "jump", "call", "return", "vector", "external",
        "aot_call", "entry",
    };
    return (kind > 0 && kind < INTERP_EDGE_KIND_COUNT) ? names[kind] : "?";
}

void interp_bridge_dump_recent_edges(int n, FILE *out) {
    if (!out) out = stderr;
    const uint64_t have = g_interp_edges_n < INTERP_EDGE_RING_LEN
                              ? g_interp_edges_n : INTERP_EDGE_RING_LEN;
    if (n <= 0 || (uint64_t)n > have) n = (int)have;
    fprintf(out, "[interp_edges] last %d control transfers (of %llu recorded):\n",
            n, (unsigned long long)g_interp_edges_n);
    for (uint64_t seq = g_interp_edges_n - (uint64_t)n; seq < g_interp_edges_n; seq++) {
        const InterpEdge *e = &g_interp_edges[seq & (INTERP_EDGE_RING_LEN - 1)];
        fprintf(out, "  f%-6d..%-6d %-8s $%06X -> $%06X op=%02X sp=%04X x%u\n",
                e->first_frame, e->last_frame,
                interp_bridge_edge_kind_name(e->kind),
                (unsigned)e->from_pc24, (unsigned)e->to_pc24, e->op,
                (unsigned)e->sp, (unsigned)e->count);
    }
}

static int interp_diag_decided(void);
int interp_bridge_rings_enabled(void) { return interp_diag_decided(); }

void interp_bridge_dump_recent(int n, FILE *out) {
    if (!out) out = stderr;
    if (!interp_diag_decided()) {
        fprintf(out, "[interp_recent] step and control-flow history is not recorded in this run; "
                     "set SNESRECOMP_CRASH_LOG=1 (or --crash-log, or CrashLog = 1 in [General]) to record it\n");
    } else {
        interp_bridge_dump_recent_steps(n, out);
        interp_bridge_dump_recent_edges(n / 4 > 0 ? n / 4 : n, out);
    }
    interp_bridge_dump_resume_ring(64, out);
    if (g_snes && g_snes->cart && g_snes->cart->superfx) {
        const SuperFx *gsu = g_snes->cart->superfx;
        if (!superfx_trace_enabled()) {
            fprintf(out, "[superfx_trace] GSU instruction history is not recorded in this run; "
                         "set SNESRECOMP_CRASH_LOG=1 (or --crash-log, or CrashLog = 1 in [General]) to record it\n");
        } else {
            const uint64_t cnt = gsu->instruction_count;
            fprintf(out, "[superfx_trace] last GSU instructions (of %llu):\n", (unsigned long long)cnt);
            for (uint64_t q = cnt > 16 ? cnt - 15 : 1; q <= cnt; q++) {
                const SuperFxTraceEntry *t = &gsu->trace[q & 255];
                fprintf(out, "  #%llu r15=%04X sfr=%04X pbr=%02X op=%02X\n", (unsigned long long)t->sequence,
                        (unsigned)t->r15, (unsigned)t->sfr, (unsigned)t->pbr, (unsigned)t->opcode);
            }
        }
    }
}

/* Install the ring dump as cpu_state.c's halt-path hook (explicit hook, not
 * a PE weak symbol — see cpu_state.c). Runs at image load.
 *
 * __attribute__((constructor)) is a GCC/Clang extension; MSVC rejects it
 * outright ("syntax error: missing ')' before '('"), which broke every target
 * that compiles this file. MSVC's equivalent is a function pointer placed in
 * the .CRT$XCU section, which the CRT walks before main(). */
static void itrace_install_dump_hook(void);
#if defined(_MSC_VER)
#  pragma section(".CRT$XCU", read)
__declspec(allocate(".CRT$XCU"))
/* External linkage: /include: below needs a symbol the linker can see,
 * and it stops the section pointer being discarded. */
void (*itrace_install_dump_hook_ctor)(void) = itrace_install_dump_hook;
#  if defined(_M_IX86)
#    pragma comment(linker, "/include:_itrace_install_dump_hook_ctor")
#  else
#    pragma comment(linker, "/include:itrace_install_dump_hook_ctor")
#  endif
static void itrace_install_dump_hook(void)
#else
__attribute__((constructor))
static void itrace_install_dump_hook(void)
#endif
{
    g_interp_recent_dump_hook = interp_bridge_dump_recent;
}

/* Tier-2 coverage table (definitions below, § gap manifest): shared by the
 * tier-down entries AND the in-bridge gap recorders in the core loop. */
enum { TIER2_KIND_DISPATCH = 0, TIER2_KIND_INDIRECT_GOTO = 1,
       TIER2_KIND_BANK_MISS = 2,
       /* In-bridge sightings (recorded as observations — they are observations,
        * not bounded runs): a JSR/JSL/JSR(abs,X) whose target has no compiled
        * variant for the live (m,x) (the interp runs it inline), and an
        * indirect JMP/JML landing with no compiled variant (JMP arrivals are
        * never bounced). Together these are the cfg-enrichment worklist for
        * minimal-cfg variants (Rockman X JP): tools/tier2_ingest.py folds
        * their targets into `func` directives, the next regen compiles them,
        * and the bridge then bounces instead of interpreting. */
       TIER2_KIND_CALL_GAP = 3, TIER2_KIND_GOTO_GAP = 4 };
static void tier2_record(uint32_t site, uint32_t target, uint8_t mx,
                         uint8_t kind, int clean);
static uint8_t tier2_entry_mx(const CpuState *cpu);

/* Core: interpret from entry_pc24 until an RTS/RTL leaves cpu->S strictly
 * above `s_exit` (the routine returned to its caller). `s_exit` is the FRAME
 * BASE to unwind to — for a tail-dispatch / PEA+JMP re-interpret it is the
 * enclosing function's _entry_s, NOT the current cpu->S (a PEA may have pushed
 * a return below entry, and the target's RTS-to-PEA must NOT end the bridge). */
/* yield_pc != 0 selects "cooperative-loop" mode: the interpreted routine is an
 * infinite loop (e.g. MMX's $8099 task scheduler) that never returns — it only
 * yields when it reaches yield_pc with the vblank flag at yield_flag_addr
 * cleared (0), i.e. it is about to block waiting for the next NMI. In this mode
 * the return-past-entry watermark exit is DISABLED, because such loops reset
 * their own stack (MMX: LDX #$02FF; TXS at $8099), which would otherwise trip
 * the is_ret watermark on the first task RTS. */
#ifdef SNESRECOMP_INTERP_PROFILE
/* Dev-only per-PC histogram of interpreted steps. Compiled ONLY when the
 * cosim toolchain passes -DSNESRECOMP_INTERP_PROFILE; production builds
 * (2.Beta / 1.Release) never define it, so they are byte-identical in
 * behavior. Dumps the top PCs to stderr at exit. */
#define PROFILE_HIST_CAP 65536
uint64_t g_interp_total_steps = 0;
typedef struct { uint32_t pc24; uint64_t n; double ms; } InterpHistEnt;
static InterpHistEnt s_interp_hist[PROFILE_HIST_CAP];
static long s_interp_prof_start = -1;
static long s_interp_prof_end = -1;
static long s_interp_ppu_start_frame = -1;   /* bracket for per-frame PPU split */
static void interp_hist_add(uint32_t pc24) {
    uint32_t h = (pc24 * 2654435761u) & (PROFILE_HIST_CAP - 1);
    for (unsigned i = 0; i < PROFILE_HIST_CAP; i++) {
        uint32_t idx = (h + i) & (PROFILE_HIST_CAP - 1);
        if (s_interp_hist[idx].pc24 == pc24) { s_interp_hist[idx].n++; return; }
        if (s_interp_hist[idx].pc24 == 0 && s_interp_hist[idx].n == 0) {
            s_interp_hist[idx].pc24 = pc24; s_interp_hist[idx].n = 1; return;
        }
    }
}
static void interp_hist_time(uint32_t pc24, double dms) {
    if (dms <= 0.0) return;
    uint32_t h = (pc24 * 2654435761u) & (PROFILE_HIST_CAP - 1);
    for (unsigned i = 0; i < PROFILE_HIST_CAP; i++) {
        uint32_t idx = (h + i) & (PROFILE_HIST_CAP - 1);
        if (s_interp_hist[idx].pc24 == pc24) { s_interp_hist[idx].ms += dms; return; }
        if (s_interp_hist[idx].pc24 == 0 && s_interp_hist[idx].n == 0) {
            s_interp_hist[idx].pc24 = pc24; s_interp_hist[idx].ms = dms; return;
        }
    }
}
static int _hist_cmp(const void *a, const void *b) {
    const double na = ((const InterpHistEnt *)a)->ms;
    const double nb = ((const InterpHistEnt *)b)->ms;
    return na < nb ? 1 : (na > nb ? -1 : 0);
}
static void interp_hist_dump(void) {
    unsigned count = 0;
    for (unsigned i = 0; i < PROFILE_HIST_CAP; i++)
        if (s_interp_hist[i].n) count++;
    fprintf(stderr, "\n[interp_profile] %u distinct PCs, top 60 by host-ms (n = steps):\n", count);
    qsort(s_interp_hist, PROFILE_HIST_CAP, sizeof s_interp_hist[0], _hist_cmp);
    double total_ms = 0.0;
    uint64_t total = 0;
    for (unsigned i = 0; i < PROFILE_HIST_CAP; i++) { total += s_interp_hist[i].n; total_ms += s_interp_hist[i].ms; }
    for (unsigned i = 0; i < 60 && i < PROFILE_HIST_CAP && s_interp_hist[i].n; i++)
        fprintf(stderr, "  $%06X  %10.1f ms  %12llu  (%5.2f%% ms)\n",
                (unsigned)s_interp_hist[i].pc24,
                s_interp_hist[i].ms,
                (unsigned long long)s_interp_hist[i].n,
                total_ms > 0.0 ? 100.0 * s_interp_hist[i].ms / total_ms : 0.0);
    extern int snes_frame_counter;
    extern void ppu_sec_read(double*, double*, double*, double*, double*, double*);
    double ev = 0, ln = 0, bg = 0, sp = 0, cp = 0, hd = 0;
    ppu_sec_read(&ev, &ln, &bg, &sp, &cp, &hd);
    long nframes = snes_frame_counter - s_interp_ppu_start_frame;
    if (nframes <= 0) nframes = 1;
    /* Per-bank LLE coverage: distinct PCs and steps per ROM bank. AOT'd
     * blocks are not interpreted, so they never appear here; complement
     * with the VFF/AOT logs when judging candidates. */
    unsigned bank_pcs[256] = {0};
    unsigned long long bank_steps[256] = {0};
    for (unsigned i = 0; i < PROFILE_HIST_CAP; i++)
        if (s_interp_hist[i].n) {
            unsigned b = (s_interp_hist[i].pc24 >> 16) & 0xff;
            bank_pcs[b]++;
            bank_steps[b] += s_interp_hist[i].n;
        }
    fprintf(stderr, "\n[coverage] per-bank LLE (distinct PCs / steps):\n");
    for (unsigned b = 0; b < 256; b++)
        if (bank_pcs[b])
            fprintf(stderr, "  $%02X  %5u PCs  %12llu steps\n", b, bank_pcs[b],
                    (unsigned long long)bank_steps[b]);
    fprintf(stderr,
        "\n[ppu_split] frames=%ld facade=%.1fms => phases per frame:\n",
        nframes, (ln + hd) / nframes);
    fprintf(stderr,
        "  eval(sprites-oam) %8.3f ms/f  %6.1f%%\n"
        "  bg(main+sub)      %8.3f ms/f  %6.1f%%   <- BG1/BG2/BG3 tile blit\n"
        "  sprites(draw)     %8.3f ms/f  %6.1f%%\n"
        "  compose/colormath %8.3f ms/f  %6.1f%%   <- window+color math mix\n"
        "  hdma              %8.3f ms/f  %6.1f%%\n",
        ev / nframes, ev / (ln + hd) * 100.0,
        bg / nframes, bg / (ln + hd) * 100.0,
        sp / nframes, sp / (ln + hd) * 100.0,
        cp / nframes, cp / (ln + hd) * 100.0,
        hd / nframes, hd / (ln + hd) * 100.0);
}
static void interp_hist_init(void) {
    static int _done = 0;
    if (!_done) {
        _done = 1;
        const char *s = getenv("SNESRECOMP_INTERP_PROFILE_START");
        const char *e = getenv("SNESRECOMP_INTERP_PROFILE_END");
        if (s && *s) s_interp_prof_start = strtol(s, NULL, 0);
        if (e && *e) s_interp_prof_end = strtol(e, NULL, 0);
        atexit(interp_hist_dump);
    }
}
#endif

static uint32_t aot_resume_return_pc(CpuState *cpu, uint16_t entry_s, uint8_t hrv,
                                     uint32_t pc24) {
    /* The stack is in bank $00's WRAM mirror: read the RAM itself, no bus cycle. */
    const uint8_t *st = cpu->ram;
    const uint16_t lo = st[(uint16_t)(entry_s + 1u) & 0x1FFFu];
    const uint16_t hi = st[(uint16_t)(entry_s + 2u) & 0x1FFFu];
    (void)pc24;
    const uint32_t bank = hrv == 3 ? st[(uint16_t)(entry_s + 3u) & 0x1FFFu] : cpu->PB;
    return (bank << 16) | (uint16_t)(((hi << 8) | lo) + 1u);
}

/* The step loop is instantiated twice when the reverse-debugger build switch is on: once plain, once with the
 * per-instruction debugger hook (rdb_loop). The variant is chosen where a run starts, from the attach flag, so no
 * per-instruction test is needed (rule 6). A build with the switch off has the plain loop only. */
enum { INTERP_MODE_DIAG = 1u, INTERP_MODE_RDB = 2u };
#if defined(__GNUC__)
#define INTERP_RUN_INLINE static inline __attribute__((always_inline))
#else
#define INTERP_RUN_INLINE static inline
#endif
INTERP_RUN_INLINE int _interp_run_core_body(CpuState *cpu, uint32_t entry_pc24,
                                 uint16_t s_exit, uint32_t *out_landing,
                                 uint32_t *out_return_pc,
                                 uint32_t yield_pc, uint16_t yield_flag_addr,
                                 uint8_t yield_flag_value,
                                 int reset_cap_on_bounce,
                                 const uint32_t *stop_pcs, int n_stop,
                                 int stop_on_rti, RunRings *rings,
                                 const unsigned mode) {
    /* mode bits (constants once the wrapper's call is inlined): INTERP_MODE_DIAG keeps the diagnostic rings and the
     * handback counters (edge ring, step ring, interp_hb_stats_*); INTERP_MODE_RDB adds the debugger hook. */
    const int diag = (mode & INTERP_MODE_DIAG) != 0;
    const int rdb_loop = (mode & INTERP_MODE_RDB) != 0;
    (void)diag; (void)rdb_loop;
    s_op_peek_valid = false;   /* a ROM patch lands between runs, not inside one */
    const int auto_quiescent = yield_pc == 0xFFFFFFFEu;
    const int compiled_resume = auto_quiescent && aot_resume_on();
    /* The owner-root probe's bitmap, fetched once per run: a run does not change the selected program. */
    const uint8_t *owner_root_bits = compiled_resume && aot_owner_root_on() ? cpu_aot_resume_bits() : NULL;
    /* Local interpreter context → nesting (an AOT bounce that itself traps and
     * re-enters the bridge) gets its own frame; no shared mutable interp. */
    Interp816 in;
    memset(&in, 0, sizeof in);
    in.mem = cpu;
    in.read = bridge_bus_read;
    in.write = bridge_bus_write;
    in.read_word = bridge_bus_read_word;
    in.write_word = bridge_bus_write_word;
    in.idle = bridge_idle;
    in.brkHookEnabled = true;
    g_snes_dma_edge_hook = bridge_dma_edge;
    g_snes_hdma_edge_hook = bridge_hdma_edge;
    static int wlog_state_sync = -1;
    if (wlog_state_sync < 0) wlog_state_sync = getenv("SNESRECOMP_WLOG_STATE") != NULL;

    sync_cpu_to_interp(cpu, &in);
    in.k  = (uint8)((entry_pc24 >> 16) & 0xFF);
    in.pc = (uint16)(entry_pc24 & 0xFFFF);

    /* Frame base: the routine has returned to its caller when an RTS/RTL pops
     * cpu->S strictly above this. */
    const uint16_t s_enter = s_exit;
    /* Set once this frame has executed TCS/TXS: from then on the stack the code runs on may be another task's, and
     * "S above the entry watermark" no longer means the frame's own return (a task's RTS on its private stack lands
     * above any lower entry depth). See interp_frame_returned. */
    int stack_switched = 0;

    /* Focused bridge trace: SNESRECOMP_IBRWATCH="lo-hi" (hex pc24). When the
     * bridge entry_pc24 is in range, log every call/ret with sp + the AOT-bounce
     * return value, to localize a tail-dispatch over-pop step by step.
     * SNESRECOMP_IBRWATCH_FRAME optionally restricts it to one host frame. */
    int _ibrw = 0;
    {
        extern int snes_frame_counter;
        static int _iw_init = 0;
        static int _iw_has_range = 0;
        static unsigned long _iw_lo = 0, _iw_hi = 0;
        static long _iw_frame = -1;
        if (!_iw_init) { _iw_init = 1;
            const char *_e = getenv("SNESRECOMP_IBRWATCH");
            const char *_f = getenv("SNESRECOMP_IBRWATCH_FRAME");
            if (_e) _iw_has_range = sscanf(_e, "%lx-%lx", &_iw_lo, &_iw_hi) == 2;
            if (_f && *_f) _iw_frame = strtol(_f, NULL, 0);
        }
        if (_iw_has_range && (unsigned long)entry_pc24 >= _iw_lo &&
            (unsigned long)entry_pc24 <= _iw_hi &&
            (_iw_frame < 0 || snes_frame_counter == _iw_frame)) {
            _ibrw = 1;
            fprintf(stderr,
                    "[ibr] ENTER frame=%d pc=$%06X s_exit=$%04X cpu->S=$%04X\n",
                    snes_frame_counter, (unsigned)entry_pc24,
                    (unsigned)s_exit, (unsigned)cpu->S);
        }
    }

    const int trace = itrace_enabled();
    static int dtrace = -1;
    if (dtrace < 0)
        dtrace = getenv("SNESRECOMP_INTERP_DTRACE") ? 1 : 0;
    ITraceEnt head[8], ring[256];
    long itn = 0;
    /* Edge-ring cursor: the opcode last executed by THIS frame and where it
     * falls through to. A nested frame keeps its own, so a bounce never
     * looks like a transfer in the frame that made it. */
    uint32_t edge_from = 0, edge_expect = entry_pc24 & 0xFFFFFFu;
    uint8_t edge_op = 0;
    if (diag) interp_edge_note(0, entry_pc24, INTERP_EDGE_ENTRY, 0, (uint16_t)cpu->S);

    const uint64_t run = ++s_interp_run_epoch;
    QuiescentState *const qring = rings->qring;   /* slots valid only when .run == run */
    /* What each step cost, parallel to qring, for replaying a declared idle
     * poll's cycle (interp_bridge_set_idle_poll). Recorded on every step, so
     * a poll declared while a run is live never replays a stale entry. */
    IdleStepCost *const idle_cost = rings->idle_cost;   /* likewise */
    /* The quiescent detector's candidates, bucketed by a hash of every field
     * both matchers compare (PC, registers, flags, widths, write epoch and
     * idle-live read epoch). The ordinary matcher still compares its full
     * continuous-read epoch; the idle matcher also compares volatile reads.
     * An entry
     * that matches has the same hash, so it is in now's bucket: qbucket[b]
     * has bit s set while ring slot s holds a state hashing to b, and
     * the slot's `bucket` says which bucket that is (a slot not written this
     * run is empty).
     * Every slot in the bucket is a candidate, not just the latest visit to
     * the PC -- a loop whose state at a PC alternates matches only an older
     * one -- and they are compared in full in ascending slot order, so the
     * entry chosen, and with it the repeat count, is the one the full
     * 64-entry scan chooses. A collision only costs a compare. */
    uint64_t qbucket[64];
    memset(qbucket, 0, sizeof qbucket);
    /* Stable-poll detector state: the architectural state at the last few
     * loop heads this frame branched back to (see the detector below). */
    typedef struct PollHeadState {
        uint32_t pc;
        uint16_t a, x, y, sp, dp;
        uint8_t db, c, z, v, n, i, d, mf, xf, e;
        uint64_t write_epoch;
        uint64_t volatile_read_epoch;
        long step;
    } PollHeadState;
    PollHeadState poll_heads[4];
    memset(poll_heads, 0, sizeof poll_heads);
    unsigned poll_head_next = 0;
    uint64_t idle_ff_retry = 0;   /* no fast-forward before this clock */

    const long step_cap = interp_step_cap();
    long steps = 0;
    uint64_t cap_host_resume_epoch = s_native_host_resume_epoch;
    uint64_t progress_write_epoch=g_interp_bridge_write_epoch;
    uint64_t progress_dynamic_epoch=s_interp_dynamic_progress_epoch;
    /* The pre-opcode poll-shape recognition below reads instruction bytes
     * only under an explicit cooperative scheduler, including its nested
     * fallbacks. Auto-quiescent schedulers use their own state-cycle detector.
     * SNESRECOMP_NO_POLLGATE=1 disables the shape recognizers for diagnostics.
     * The reads happen outside
     * the bus-timing window (s_interp_bus_timing_active), so they never
     * contributed to master_cycles. */
    static int s_poll_gate = -1;
    static int s_d9ff = -1;
    if (s_d9ff < 0) {
        const char *_e = getenv("SNESRECOMP_NO_D9FF");
        s_d9ff = (_e && _e[0] && _e[0] != '0') ? 0 : 1;
    }
    if (s_poll_gate < 0) {
        const char *_e = getenv("SNESRECOMP_NO_POLLGATE");
        s_poll_gate = (_e && _e[0] && _e[0] != '0') ? 0 : 1;
    }
    for (;; steps++) {
        /* A native scheduler can suspend this very C stack across frames.
         * Check resume progress before testing the limit, including a yield
         * on its last permitted opcode. Other tasks do not inherit its budget. */
        if (cap_host_resume_epoch != s_native_host_resume_epoch) {
            cap_host_resume_epoch = s_native_host_resume_epoch;
            steps = 0;
        }
        if (steps >= step_cap) break;
        RtlGuestScopeCheckpoint();
        const uint32_t pc_before = ((uint32_t)in.k << 16) | in.pc;
        if (__builtin_expect(g_rp_on, 0)) rp_scpu_begin(pc_before, in.mf, in.xf);
        if (__builtin_expect(g_tier2_capture_active, 0) && g_snes && g_snes->ram) {
            /* RAM-code recorder (SNESRECOMP_TIER2_CAPTURE=1): the instruction's bytes as they are before it runs */
            const uint8_t cb = (uint8_t)(pc_before >> 16);
            const uint16_t ca = (uint16_t)pc_before;
            int32_t coff = -1;
            if (cb == 0x7E) coff = ca; else if (cb == 0x7F) coff = 0x10000 + ca;
            else if ((cb < 0x40 || (cb >= 0x80 && cb < 0xC0)) && ca < 0x2000) coff = ca;
            if (coff >= 0) {
                uint8_t cbytes[4];
                for (unsigned ci = 0; ci < 4; ci++) cbytes[ci] = g_snes->ram[((uint32_t)coff + ci) & 0x1FFFFu];
                ram_code_capture_exec(RCT_WRAM, pc_before, (uint32_t)coff, interp_op_len(cbytes[0], in.mf, in.xf), cbytes,
                                      (uint8_t)((in.mf << 1) | in.xf), (uint8_t)in.e);
            }
        }
        /* Settle the DRAM refresh tax owed by clocks generated code charged
         * after its last per-block settlement: the interpreter settles after
         * each of its own opcodes, so without this the first interpreted step
         * after a compiled body samples the deadline and IRQs 40 master
         * clocks early per owed line. A no-op when the previous step was
         * interpreted. */
        snes_refresh_charge();
#ifdef SNESRECOMP_INTERP_PROFILE
        g_interp_total_steps++;
        interp_hist_init();
        if ((steps & 255u) == 0) {
            static int _it_on = -1;
            if (_it_on < 0) { const char *_e = getenv("SNESRECOMP_INTERP_MS_PROF");
                              _it_on = (_e && _e[0] && _e[0] != '0') ? 1 : 0; }
            if (_it_on == 1) {
                static clock_t _it_last = 0;
                static uint32_t _it_pc = 0;
                clock_t _now = clock();
                if (_it_last) interp_hist_time(_it_pc,
                    1000.0 * (double)(_now - _it_last) / CLOCKS_PER_SEC);
                _it_last = _now;
                _it_pc = pc_before;
            }
        }
        if ((s_interp_prof_start < 0 || snes_frame_counter >= s_interp_prof_start) &&
            (s_interp_prof_end < 0 || snes_frame_counter <= s_interp_prof_end)) {
            if (s_interp_prof_start >= 0 && s_interp_ppu_start_frame < 0) {
                extern void ppu_sec_reset(void);
                s_interp_ppu_start_frame = snes_frame_counter;
                ppu_sec_reset();   /* PPU phase-ms split covers window only */
            }
            interp_hist_add(pc_before);
        }
#endif
        /* SNESRECOMP_INTERP_PCTRACE=N: print the PC every N steps. For the case
         * the bail-time trace cannot reach -- a run that never bails and never
         * returns, where the question is simply "where is it". */
        { static long pct = -1;
          if (pct < 0) { const char *e = getenv("SNESRECOMP_INTERP_PCTRACE");
                         pct = e ? atol(e) : 0; if (pct < 0) pct = 0;
                         s_interp_pctrace = pct != 0; }
          if (pct && (steps % pct) == 0)
            fprintf(stderr, "[pctrace] step=%ld pc=%06X op=%02X\n", steps,
                    (unsigned)pc_before, bridge_bus_read(cpu, pc_before)); }
#if SNESRECOMP_REVERSE_DEBUG
        /* The reverse debugger must observe whichever execution tier owns the
         * next guest instruction. AOT blocks arrive through cpu_trace_block;
         * interpreted instructions arrive here. Synchronize the live bridge
         * registers so breakpoint-time TCP snapshots report the state the
         * interpreter will execute, then accept debugger register edits before
         * continuing. Compiled out unless the reverse-debugger build switch is on, and
         * then run only in the loop variant a run selects once a debugger is attached. */
        if (rdb_loop) {
            sync_interp_to_cpu(&in, cpu);
            debug_on_block_enter(pc_before, in.a, in.x, in.y);
            sync_cpu_to_interp(cpu, &in);
        }
#endif
        /* IRQs are sampled between instructions.  An auto-quiescent whole-
         * program run must return to its owning scheduler as soon as either
         * the CPU H/V comparator or a coprocessor asserts IRQ; otherwise a
         * perfectly live hardware-poll loop can monopolize the bridge and
         * starve the handler forever. */
        if (auto_quiescent && steps && !irq_poll_i(cpu, in.i) && g_snes &&
            (g_snes->inIrq ||
             /* The GSU asserts the line at STOP, and the Cx4 when its program
              * halts with interrupts enabled ($7F51 bit 0 clear); omitting
              * either would starve the handler. Their sync is lazy: the call
              * runs the chip up to this boundary's clock only when it could
              * have raised the line. */
             (g_snes->cart && cart_coproc_irq_pending(g_snes->cart)) ||
             (g_snes->cart && g_snes->cart->sa1 &&
              sa1_cpu_irq_pending(g_snes->cart->sa1)))) {
            lle_resume_set(pc_before, INTERP_RESUME_SITE_IRQ_PENDING, in.sp);
            sync_interp_to_cpu(&in,cpu);
            bridge_apu_flush(cpu);
            return 1;
        }
        if (auto_quiescent && s_lle_master_deadline &&
            cpu->master_cycles >= s_lle_master_deadline) {
            lle_resume_set(pc_before, INTERP_RESUME_SITE_DEADLINE, in.sp);
            sync_interp_to_cpu(&in,cpu);
            bridge_apu_flush(cpu);
            return 1;
        }
        /* A balanced run inside a compiled frame (an unproven call, a tail the compiled caller cannot run) stops at the slice
         * deadline as compiled code does at its edges, and leaves through the same unwind: its caller takes the unwind as the
         * ack that the call did not return to its continuation, and the owner goes on at this instruction. */
        if (!auto_quiescent && s_lle_sched_depth > 0 && s_interp_bounce_owner_depth > 0 && !yield_pc && !stop_on_rti &&
            ((s_lle_master_deadline && cpu->master_cycles >= s_lle_master_deadline) ||
             (steps && s_irq_next_latch && g_snes && (g_snes->hIrqEnabled || g_snes->vIrqEnabled || s_irq_cart_line)))) {
            /* The IRQ poll of compiled code's edges (irq_deadline_hit) at this instruction boundary: an interrupt
             * that falls inside the run takes the same unwind as the deadline, so the owner takes it where the
             * interpreter alone would (not at the run's end). The boundary is this instruction's start. */
            s_aot_boundary_marked = 1; s_aot_boundary_master = cpu->master_cycles;
            sync_interp_to_cpu(&in,cpu);
            if (interp_bridge_lle_master_deadline_reached(cpu)) {
                bridge_apu_flush(cpu);
                (void)interp_bridge_lle_yield_unwind(cpu, pc_before);
                return 1;
            }
        }
#if SNESRECOMP_TRACE
        /* The beam trace (cpu_trace.c) for interpreted instructions, marked " I". After the slice-end checks above: an instruction the slice
         * stops before is not logged here, as compiled code logs only the blocks it starts. */
        if (g_beam_trace) {
            extern void snes_beam_now(int *v_out, int *h_out);
            extern uint64_t rtl_cpu_master_now(void);
        extern uint64_t rtl_cpu_master_now(void);
            int bv, bh;
            snes_beam_now(&bv, &bh);
            const unsigned p = (in.n ? 0x80u : 0) | (in.v ? 0x40u : 0) | (in.mf ? 0x20u : 0) | (in.xf ? 0x10u : 0) |
                               (in.d ? 0x08u : 0) | (in.i ? 0x04u : 0) | (in.z ? 0x02u : 0) | (in.c ? 0x01u : 0);
            fprintf(g_beam_trace, "%02X/%04X A:%04X X:%04X Y:%04X S:%04X D:%04X B:%02X P:%02X M:%llu V:%3d H:%4d I\n",
                    (unsigned)(pc_before >> 16), (unsigned)(pc_before & 0xFFFF), (unsigned)in.a, (unsigned)in.x,
                    (unsigned)in.y, (unsigned)in.sp, (unsigned)in.dp, (unsigned)in.db, p,
                    (unsigned long long)rtl_cpu_master_now(), bv, bh);
        }
#endif
        /* Star Ocean battle $00D9 work-wait specialization. This does not skip
         * the wait; it executes the LDA $00D9 / BEQ loop with the same master
         * timing and IRQ/deadline sampling, but avoids the full interpreter bus
         * dispatch overhead in the battle vIRQ case. */
        if (s_d9ff && auto_quiescent && g_snes && !in.i &&
            !s_interp_bus_timing_active && in.mf && !in.e && !in.dp &&
            in.k == 0xC0u && (in.pc == 0x84B2u || in.pc == 0x84B4u) &&
            g_snes->vIrqEnabled && g_snes->vTimer == 216u) {
            static int s_d9_bytes_ok = -1;
            if (s_d9_bytes_ok < 0) {
                s_d9_bytes_ok =
                    bridge_bus_read(cpu, 0xC084B2u) == 0xA5u &&
                    bridge_bus_read(cpu, 0xC084B3u) == 0xD9u &&
                    bridge_bus_read(cpu, 0xC084B4u) == 0xF0u &&
                    bridge_bus_read(cpu, 0xC084B5u) == 0xFCu;
            }
            if (s_d9_bytes_ok) {
                for (;;) {
                    if (auto_quiescent && !in.i && g_snes && g_snes->inIrq) {
                        lle_resume_set(((uint32_t)in.k << 16) | in.pc, INTERP_RESUME_SITE_D9_IRQ, in.sp);
                        sync_interp_to_cpu(&in, cpu);
                        bridge_apu_flush(cpu);
                        return 1;
                    }
                    if (auto_quiescent && s_lle_master_deadline &&
                        cpu->master_cycles >= s_lle_master_deadline) {
                        lle_resume_set(((uint32_t)in.k << 16) | in.pc, INTERP_RESUME_SITE_D9_DEADLINE, in.sp);
                        sync_interp_to_cpu(&in, cpu);
                        bridge_apu_flush(cpu);
                        return 1;
                    }
                    if (in.pc == 0x84B4u) {
                        if (in.z) {
                            BRIDGE_CHARGE_REPLAYED(cpu, 3u);
                            cpu_clock_charge(cpu, 18u);
                            in.pc = 0x84B2u;
                        } else {
                            BRIDGE_CHARGE_REPLAYED(cpu, 2u);
                            cpu_clock_charge(cpu, 12u);
                            in.pc = 0x84B5u;
                        }
                        if (g_snes) snes_sync_master_clock(g_snes, cpu->master_cycles);
                        if (g_snes && g_snes->cart)
                            cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
                        if (in.pc == 0x84B5u) break;
                        continue;
                    }

                    BRIDGE_CHARGE_REPLAYED(cpu, 3u);
                    cpu_clock_charge(cpu, 18u);
                    {
                        const uint8_t v = (uint8_t)cpu->ram[0x00D9u];
                        in.a = (uint16_t)((in.a & 0xFF00u) | v);
                        in.z = (v == 0);
                        in.n = (v & 0x80u) != 0;
                    }
                    if (g_snes) snes_sync_master_clock(g_snes, cpu->master_cycles);
                    if (g_snes && g_snes->cart)
                        cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
                    if (auto_quiescent && !in.i && g_snes && g_snes->inIrq) {
                        lle_resume_set(0xC084B4u, INTERP_RESUME_SITE_D9_IRQ, in.sp);
                        sync_interp_to_cpu(&in, cpu);
                        bridge_apu_flush(cpu);
                        return 1;
                    }
                    if (auto_quiescent && s_lle_master_deadline &&
                        cpu->master_cycles >= s_lle_master_deadline) {
                        lle_resume_set(0xC084B4u, INTERP_RESUME_SITE_D9_DEADLINE, in.sp);
                        sync_interp_to_cpu(&in, cpu);
                        bridge_apu_flush(cpu);
                        return 1;
                    }
                    if (in.z) {
                        BRIDGE_CHARGE_REPLAYED(cpu, 3u);
                        cpu_clock_charge(cpu, 18u);
                        if (g_snes) snes_sync_master_clock(g_snes, cpu->master_cycles);
                        if (g_snes && g_snes->cart)
                            cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
                    } else {
                        BRIDGE_CHARGE_REPLAYED(cpu, 2u);
                        cpu_clock_charge(cpu, 12u);
                        in.pc = 0x84B5u;
                        if (g_snes) snes_sync_master_clock(g_snes, cpu->master_cycles);
                        if (g_snes && g_snes->cart)
                            cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
                        break;
                    }
                }
                continue;
            }
        }
        /* --- Star Ocean vblank-spin fast-forward ---
         * The game has several copies of the same beam-wait routine: the
         * main loop ($C8:F40F/F414/F425/F42A), battle engine ($CC:0538/3D/4E/53),
         * title screen ($CA:6D13/18), intro ($C2:0B51/57 � LDA-long 0xAF),
         * text screens ($C2:DB39/3E), and text zone ($C6:18D1/D6).
         * Each pair is LDA $4212 + branch: BMI = vblank-end wait (vPos 225..261),
         * BPL = vblank-start wait (vPos 1..224). The reads advance nothing
         * while g_interp_apu_driving=1, the SPC is batch-synced, and the
         * beam advance is path-independent (one big snes_sync_master_clock
         * equals the sum of per-opcode advances), so jumping the beam to
         * the natural exit point and flushing the skipped SPC time is
         * state-exact. Disabled with SNESRECOMP_NO_VBLANK_FF=1. */
        if (auto_quiescent && g_snes && !in.i && !s_lle_master_deadline &&
            ((pc_before == 0xC8F425u || pc_before == 0xC8F42Au ||
              pc_before == 0xC8F40Fu || pc_before == 0xC8F414u ||
              pc_before == 0xCC0538u || pc_before == 0xCC053Du ||
              pc_before == 0xCC054Eu || pc_before == 0xCC0553u
              /* C2 text-screen vblank spin DB39/DB3E: byte-verified pure
               * (LDA $4212; BMI-BPL), no per-iter work. Added 20260828+
               * per FASE 2b so the spin FF-aligns the beam to the 42-mpq
               * boundary while the dump (DB43+) runs AOT. Distinguish from
               * $CA/$C2:0B51/$C6 which DO carry real work and stay out. */
              || pc_before == 0xC2DB39u || pc_before == 0xC2DB3Eu
              /* FASE 2b step 2 (20260828): title wait $CA:6D13/18 tried
               * individually — validate A/B before keeping. */
              || pc_before == 0xCA6D13u || pc_before == 0xCA6D18u
              /* FASE 2b step 3 (20260828): text-zone $C6:18D1/D6 tried
               * individually (intro $C2:0B51/57 REVERTED — diverges f284:
               * its vblank spin is pure but NOT frame-last; FF from mid-
               * field (v=138) shifts the phase of the title task's real
               * work (writewatch: $01E5 writers ca6d13->ca6d16, ca6430->
               * ca642f). Left LLE; see HANDOFF §4.8). */
              || pc_before == 0xC618D1u || pc_before == 0xC618D6u
              /* Intro $C2:0B51/57 (LDA-long 0xAF) — validated 20260828 (§4.9):
               * its spin iteration costs 48 master cycles, not the 42 of the
               * LDA-abs spins, so it needs the step=48 target rounding below.
               * A/B 3050 frames bit-exact. */
              || pc_before == 0xC20B51u || pc_before == 0xC20B57u
              /* Field copy of the vblank wait at $C2:0B82/87 (LDA abs
               * $4212; BMI/BPL, step 42 — same family as C8/CC/DB/6D/18).
               * Added 20260830: game ground-truth profile showed this spin
               * at ~57% of the field's interpreted opcodes (PC-watch:
               * $C20B87/$C20B8A), with NO guard covering it. */
              || pc_before == 0xC20B82u || pc_before == 0xC20B87u
              || pc_before == 0xC0849Eu || pc_before == 0xC084A1u
              || pc_before == 0xC084A3u || pc_before == 0xC084A6u))) {
            static int s_vff_ok = -1;
            static int s_vff_log = -1;
            if (s_vff_ok < 0) {
                const char *_e = getenv("SNESRECOMP_NO_VBLANK_FF");
                s_vff_ok = (_e && _e[0] && _e[0] != '0') ? 0 : 1;
                const char *_l = getenv("SNESRECOMP_VFF_LOG");
                s_vff_log = (_l && _l[0] && _l[0] != '0') ? 1 : 0;
            }
            extern int snes_frame_counter;
            if (s_vff_log) {
                fprintf(stderr, "[VFF] entry f=%d pc=%06X m=%llu intra=%llu v=%u h=%u beamML=%llu apu_pend=%llu\n",
                        snes_frame_counter, (unsigned)pc_before,
                        (unsigned long long)cpu->master_cycles,
                        (unsigned long long)(cpu->master_cycles % 357368u),
                        g_snes->vPos, g_snes->hPos,
                        (unsigned long long)g_snes->beamMasterLast,
                        (unsigned long long)s_apu_pending_master);
            }
            if (s_vff_ok) {
                extern int snes_frame_counter;
                if (snes_frame_counter > 10 && !g_snes->hIrqEnabled &&
                    !(g_snes->ppu && g_snes->ppu->frameOverscan)) { /* the spin assumes vblank at 225 */
                    const uint8_t op = bridge_bus_read(cpu, pc_before);
                    const uint8_t lo = bridge_bus_read(cpu, pc_before + 1);
                    const uint8_t hi = bridge_bus_read(cpu, pc_before + 2);
                    /* Both LDA abs (0xAD, branch at pc+3) and LDA long
                     * (0xAF, branch at pc+4) read $4212. Detect variant
                     * and locate the branch opcode accordingly. */
                    int is_abs = (op == 0xAD && lo == 0x12 && hi == 0x42);
                    int is_long = (op == 0xAF && lo == 0x12 && hi == 0x42);
                    if (is_abs || is_long) {
                        const int br_off = is_long ? 4 : 3;
                        const uint8_t br = bridge_bus_read(cpu, pc_before + br_off);
                        const int is_bmi = (br == 0x30);
                        const int is_bpl = (br == 0x10);
                        const uint32_t v = g_snes->vPos;
                        /* Step of the spin loop's repeated iteration in
                         * master cycles: LDA abs $4212 + branch costs 42
                         * (measured: validated spins C8/CC/DB/6D/18 all
                         * bit-exact with mpq-42); the LDA LONG $4212 + branch
                         * variant (0xAF, intro C2:0B51/57) costs 48 per
                         * iteration (measured 20260828 f284: LLE reads at
                         * intra 306894->306942 = +48; FF rounded to 42
                         * landed 30 cycles early and shifted the phase of
                         * the title task's real work). Use the variant's
                         * real step so the FF lands on the same read the
                         * LLE makes when it detects the vblank edge. */
                        const uint64_t step = is_long ? 48u : 42u;
                        uint64_t target = 0;
                        if (is_bpl && v >= 1u && v < 225u) {
                            if (!(g_snes->vIrqEnabled && g_snes->vTimer > v &&
                                  g_snes->vTimer <= 224u)) {
                                const uint64_t d = 225u * 1364u -
                                    (cpu->master_cycles % 357368u);
                                if (d >= step)
                                    target = cpu->master_cycles +
                                             step * ((d + step - 1u) / step);
                            } else {
                                const uint64_t trig =
                                    (uint64_t)g_snes->vTimer * 1364u;
                                const uint64_t pos =
                                    cpu->master_cycles % 357368u;
                                if (trig > pos) {
                                    const uint64_t d = trig - pos;
                                    const uint64_t k = (d - 1u) / step;
                                    if (k >= 1u)
                                        target = cpu->master_cycles + step * k;
                                }
                            }
                        } else if (is_bmi && v >= 225u && v <= 261u) {
                            if (!(g_snes->vIrqEnabled && g_snes->vTimer >= v &&
                                  g_snes->vTimer <= 261u)) {
                                const uint64_t d = 357368u -
                                    (cpu->master_cycles % 357368u);
                                if (d >= step)
                                    target = cpu->master_cycles +
                                             step * (d / step);
                            }
                        }
                        if (target > cpu->master_cycles) {
                            const uint64_t skip = target - cpu->master_cycles;
                            if (s_vff_log) {
                                fprintf(stderr, "[VFF] fire f=%d pc=%06X m=%llu v=%u h=%u d=%llu target=%llu skip=%llu\n",
                                        snes_frame_counter, (unsigned)pc_before,
                                        (unsigned long long)cpu->master_cycles,
                                        g_snes->vPos, g_snes->hPos,
                                        (unsigned long long)(target - cpu->master_cycles),
                                        (unsigned long long)target,
                                        (unsigned long long)skip);
                            }
                            /* CRITICAL: flush SPC BEFORE jumping master.
                             * bridge_apu_flush -> rtl_sync_apu_to_cpu_locked
                             * re-anchors SPC to current master. If master
                             * is already at target, the first chunk pulls
                             * portClock to full-skip and subsequent chunks
                             * advance AGAIN (double count). Flushing
                             * pre-jump anchors to pre-skip guest time
                             * (no-op re-anchor), catchup adds exactly
                             * skip * kInterpApuPerMaster. */
                            s_apu_pending_master += skip;
                            for (int _g = 0; s_apu_pending_master && _g < 64;
                                 _g++) {
                                const uint64_t _max_feed =
                                    (uint64_t)(9000.0 / kInterpApuPerMaster);
                                uint64_t _chunk = s_apu_pending_master;
                                if (_chunk > _max_feed) _chunk = _max_feed;
                                uint64_t _rest = s_apu_pending_master - _chunk;
                                s_apu_pending_master = _chunk;
                                bridge_apu_flush(cpu);
                                s_apu_pending_master += _rest;
                                if (!_chunk) break;
                            }
                            cpu_clock_set(cpu, target);
                            snes_sync_master_clock_parked(g_snes, target);
                        }
                    }
                }
            }
        }
        if (auto_quiescent) {
            QuiescentState now;
            memset(&now, 0, sizeof now);
            now.pc=pc_before; now.a=in.a; now.x=in.x; now.y=in.y;
            now.sp=in.sp; now.dp=in.dp; now.db=in.db; now.k=in.k;
            now.c=in.c; now.z=in.z; now.v=in.v; now.n=in.n; now.i=in.i;
            now.d=in.d; now.mf=in.mf; now.xf=in.xf; now.e=in.e;
            now.write_epoch=g_interp_bridge_write_epoch; now.step=steps;
            now.run = run;
            idle_cost[steps & 63].run = run;
            idle_cost[steps & 63].step = -1;   /* until its opcode's cost is in */
            now.continuous_read_epoch=s_interp_continuous_read_epoch;
            now.idle_live_epoch=s_interp_idle_live_epoch;
            now.volatile_read_epoch=s_interp_volatile_read_epoch;
            int idle_seen = 0;
            unsigned qb;
            {
                const uint64_t k = 0x9E3779B97F4A7C15ull;
                uint64_t h = now.pc;
                h = h * k ^ ((uint64_t)now.a << 32 | (uint64_t)now.x << 16 | now.y);
                h = h * k ^ ((uint64_t)now.sp << 32 | (uint64_t)now.dp << 16 |
                             (uint64_t)now.db << 8 | now.k);
                h = h * k ^ ((uint64_t)now.c | (uint64_t)now.z << 8 |
                             (uint64_t)now.v << 16 | (uint64_t)now.n << 24 |
                             (uint64_t)now.i << 32 | (uint64_t)now.d << 40 |
                             (uint64_t)now.mf << 48 | (uint64_t)now.xf << 56);
                h = h * k ^ now.e;
                h = h * k ^ now.write_epoch;
                h = h * k ^ now.idle_live_epoch;
                h *= k;
                qb = (unsigned)(h >> 58);
            }
            for (uint64_t qm = qbucket[qb]; qm; qm &= qm - 1) {
                QuiescentState *old=&qring[bridge_ctz64(qm)];
                if (!(old->step && steps-old->step<=256 &&
                      old->pc==now.pc && old->a==now.a && old->x==now.x &&
                      old->y==now.y && old->sp==now.sp && old->dp==now.dp &&
                      old->db==now.db && old->k==now.k && old->c==now.c &&
                      old->z==now.z && old->v==now.v && old->n==now.n &&
                      old->i==now.i && old->d==now.d && old->mf==now.mf &&
                      old->xf==now.xf && old->e==now.e &&
                      old->write_epoch==now.write_epoch))
                    continue;
                /* A declared idle poll's cycle: same state, no write, no
                 * volatile read, and no live read but the declared poll's.
                 * Replay it to the deadline (docs/IDLE_POLL.md). Every guard
                 * that fails leaves the run to the detector below, exactly
                 * as if nothing were declared. */
                if (s_idle_poll_count && !idle_seen &&
                    old->idle_live_epoch==now.idle_live_epoch &&
                    old->volatile_read_epoch==now.volatile_read_epoch) {
                    idle_seen = 1;
                    now.idle_repeats=old->idle_repeats+1;
                    if (now.idle_repeats>=2 && s_lle_master_deadline &&
                        bridge_idle_replay_allowed(&in, steps - old->step,
                                                   cpu->master_cycles, s_lle_master_deadline)) {
                        const long first = old->step;
                        const long period = steps - old->step;
                        int idle = 0, irq_unmasked = 0;
                        for (long j = 0; j < period; j++) {
                            const QuiescentState *state = qring_at(qring, (unsigned)(first + j), run);
                            idle |= bridge_is_idle_poll(state->pc);
                            irq_unmasked |= !state->i;
                        }
                        /* Equal endpoint flags do not prove I stayed set:
                         * SEI / poll / CLI can recur at a masked phase while
                         * an armed timer is observable elsewhere in the cycle. */
                        if (idle && !(irq_unmasked &&
                            (g_snes->hIrqEnabled || g_snes->vIrqEnabled))) {
                            const int apu_pending =
                                rtl_apu_extended_frame_timing() ||
                                !interp_bridge_use_absolute_apu_timeline(
                                    rtl_apu_frame_timeline_active(),
                                    cart_has_sa1(g_snes->cart), false);
                            const QuiescentState *at = qring_at(qring, (unsigned)first, run);
                            int capped = 0;
                            /* The beam walk an interpreted step makes after
                             * each opcode is made here only from the first
                             * clock it can matter: an HDMA stall, or the IRQ
                             * latch. From there each replayed step syncs the
                             * beam as the interpreted one does, so the stall
                             * lands at its instruction boundary and the clock
                             * the loop's phase and the deadline see is the
                             * spinning one. */
                            uint64_t beam_event = idle_beam_event(g_snes, 1);
                            for (long j = 0;; j++) {
                                const long e = (first + j % period) & 63;
                                at = qring_at(qring, (unsigned)e, run);
                                /* The checks the interpreted loop makes before
                                 * each step, in its order: the step cap, then
                                 * the deadline. */
                                if (steps + j >= step_cap) { capped = 1; break; }
                                if (cpu->master_cycles >= s_lle_master_deadline)
                                    break;
                                g_interp_bridge_steps++;
                                BRIDGE_CHARGE_REPLAYED(cpu, idle_cost_at(idle_cost, (unsigned)e, run)->cyc);
                                cpu_clock_charge(cpu, idle_cost_at(idle_cost, (unsigned)e, run)->master);
                                snes_refresh_charge();
                                cpu->open_bus = idle_cost_at(idle_cost, (unsigned)e, run)->open_bus;
                                if (cpu->master_cycles >= beam_event) {
                                    snes_sync_master_clock(g_snes, cpu->master_cycles);
                                    beam_event = idle_beam_event(g_snes, 1);
                                }
                                if (apu_pending) {
                                    s_apu_pending_master += idle_cost_at(idle_cost, (unsigned)e, run)->master;
                                    if (s_apu_pending_master >= bridge_bounce_flush_thresh()) {
                                        snes_sync_master_clock(g_snes, cpu->master_cycles);
                                        bridge_apu_flush(cpu);
                                    }
                                }
                            }
                            in.k = at->k; in.pc = (uint16_t)at->pc;
                            in.a = at->a; in.x = at->x; in.y = at->y;
                            in.sp = at->sp; in.dp = at->dp; in.db = at->db;
                            in.c = at->c; in.z = at->z; in.v = at->v; in.n = at->n;
                            in.i = at->i; in.d = at->d; in.mf = at->mf;
                            in.xf = at->xf; in.e = at->e;
                            snes_sync_master_clock(g_snes, cpu->master_cycles);
                            if (g_snes->cart)
                                cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
                            if (capped) {
                                steps = step_cap;
                                goto idle_replay_step_cap;
                            }
                            lle_resume_set(at->pc, INTERP_RESUME_SITE_DEADLINE, in.sp);
                            sync_interp_to_cpu(&in, cpu);
                            bridge_apu_flush(cpu);
                            return 1;
                        }
                    }
                }
                if (old->continuous_read_epoch==now.continuous_read_epoch) {
                    now.repeats=old->repeats+1;
                    if (now.repeats>=2) {
                        /* Stable CPU/memory state is a genuine cooperative
                         * wait.  The owning scheduler advances idle hardware
                         * to the next timer comparator or vblank and resumes
                         * here after servicing that event.  Burning the poll
                         * inside the interpreter until any enabled timer fired
                         * made a single host frame consume many guest frames
                         * and could starve rendering.  Live MMIO polls are not
                         * mistaken for this path: continuous_read_epoch changes
                         * on every such read. */
                        lle_resume_set(pc_before,
                                       INTERP_RESUME_SITE_QUIESCENT, in.sp);
                        s_lle_quiescent_yield = 1;
                        /* Flush accumulated SPC time BEFORE yielding so the
                         * SPC700 processes any pending port writes (Star Ocean
                         * boot handshake: CPU writes to $2140-$2143 and polls
                         * $2140 for response; without this flush the SPC stays
                         * frozen and the game hangs at $C8F425). */
                        bridge_apu_flush(cpu);
                        sync_interp_to_cpu(&in,cpu);
                        return 1;
                    }
                    break;
                }
            }
            {
                const unsigned qs = (unsigned)(steps & 63);
                if (qring[qs].run == run)
                    qbucket[qring[qs].bucket] &= ~(1ull << qs);
                qbucket[qb] |= 1ull << qs;
                now.bucket = (uint8_t)qb;
            }
            qring[steps & 63]=now;
        }
        /* Idle-loop fast-forward (docs/IDLE_POLL.md, "Table loops"): at a
         * table loop's head, reached by a backward branch after one full interpreted
         * iteration from the same state, charge the iterations that end
         * before the next event and come back here, at the head, to run the
         * rest normally. */
        if (s_bl_interp_on && auto_quiescent && s_idle_loops && steps > 0 &&
            ((pc_before ^ edge_from) & 0xFF0000u) == 0 && (uint16_t)pc_before < (uint16_t)edge_from &&
            (uint16_t)((uint16_t)edge_from - (uint16_t)pc_before) < 64u && idle_loop_head_bit(pc_before))
            bl_interp_lap(&in, pc_before);
        if (auto_quiescent && s_idle_loops && steps > 0 &&
            ((pc_before ^ edge_from) & 0xFF0000u) == 0 &&
            (uint16_t)pc_before < (uint16_t)edge_from &&
            (uint16_t)((uint16_t)edge_from - (uint16_t)pc_before) < 64u &&
            (idle_loop_head_bit(pc_before) || idle_loop_ram_head(pc_before)) && cpu->master_cycles >= idle_ff_retry) {
            const long skipped = bridge_idle_ff_interp(cpu, &in, pc_before, steps,
                                                       step_cap, qring, idle_cost, run,
                                                       &idle_ff_retry);
            if (skipped > 0) {
                steps += skipped - 1;   /* the loop's increment adds the last */
                continue;
            }
        }
        if (s_pre_opcode_hook_count > 0) {
            const uint32_t key = pc_before & 0x7FFFFFu;
            bool redirected = false;
            /* Snapshot this PC's callbacks first: one may add or remove
             * registrations (a mod_hook disarming itself), which reorders the
             * table under a live index. */
            InterpPreOpcodeHook matched[kInterpPreOpcodeHookSlots];
            const int matched_count = snapshot_pre_opcode_hooks(key, matched, NULL);
            for (int hi = 0; hi < matched_count; hi++) {
                {
                    sync_interp_to_cpu(&in, cpu);
                    s_pre_opcode_redirect_valid = 0;
                    s_pre_opcode_redirect_is_return = 0;
                    matched[hi](cpu, pc_before);
                    sync_cpu_to_interp(cpu, &in);
                    if (s_pre_opcode_redirect_valid) {
                        in.k = (uint8_t)((s_pre_opcode_redirect_pc24 >> 16) & 0xFF);
                        in.pc = (uint16_t)(s_pre_opcode_redirect_pc24 & 0xFFFF);
                        s_pre_opcode_redirect_valid = 0;
                        /* A native primitive may have consumed a real guest
                         * return frame (including a tail-inherited frame).
                         * Honor the same watermark as an interpreted RTS/RTL;
                         * do not execute its caller inside this bridge frame. */
                        if (s_pre_opcode_redirect_is_return && !yield_pc &&
                            !stop_on_rti && interp_frame_returned(in.sp, s_enter, stack_switched)) {
                            if (out_return_pc)
                                *out_return_pc = ((uint32_t)in.k << 16) | in.pc;
                            s_pre_opcode_redirect_is_return = 0;
                            sync_interp_to_cpu(&in, cpu);
                            bridge_apu_flush(cpu);
                            return 1;
                        }
                        s_pre_opcode_redirect_is_return = 0;
                        redirected = true;
                        break;
                    }
                }
            }
            /* Restart opcode decoding at the destination, including
             * call/return bookkeeping. A redirect completes handling for the
             * original PC (later hooks composed on it do not run). Continuing
             * with the old pc_before would execute one opcode and classify
             * another, and could miss a terminal RTS. */
            if (redirected) continue;
        }
        /* Opt-in control-flow tripwire: game code normally executes from the
         * LoROM $8000-$FFFF half of a bank.  If a return/jump crosses from ROM
         * into the low I/O/RAM half, capture the transition and a substantial
         * predecessor window immediately; continuing through zero-filled I/O
         * space would otherwise erase the causal tail before a later COP/cap. */
        if (trace && itn > 0 && (pc_before & 0xFFFFu) < 0x8000u) {
            const ITraceEnt *_prev = &ring[(itn - 1) & 255];
            if ((_prev->pc & 0xFFFFu) >= 0x8000u) {
                static int s_low_exec_reports;
                if (s_low_exec_reports < 8) {
                    s_low_exec_reports++;
                    fprintf(stderr,
                            "[interp_low_exec] from=$%06X/%02X to=$%06X "
                            "m=%u x=%u db=$%02X sp=$%04X a=$%04X prior:",
                            (unsigned)_prev->pc, _prev->op,
                            (unsigned)pc_before, in.mf, in.xf, in.db,
                            in.sp, in.a);
                    long _low_start = itn > 64 ? itn - 64 : 0;
                    for (long _li = _low_start; _li < itn; _li++) {
                        const ITraceEnt *_le = &ring[_li & 255];
                        fprintf(stderr, " $%06X/%02X",
                                (unsigned)_le->pc, _le->op);
                    }
                    fputc('\n', stderr);
                }
            }
        }
#ifdef SNES_COSIM
        /* Instruction-granular co-sim checkpoint: sync the live interp state into
         * g_cpu (what cosim_state snapshots on the recomp A-side) and offer this
         * opcode boundary. No-op unless SNES_COSIM_SYNC_PC is armed. */
        sync_interp_to_cpu(&in, cpu);
        cosim_insn(pc_before);
#endif
        /* Cooperative-loop yield: stop when the loop reaches its wait point with
         * the vblank flag cleared (one frame's dispatch complete). Checked BEFORE
         * executing so we don't re-enter the spin.
         *
         * Compared bank-mirrored (& 0x7FFFFF), like the stop-PC intercept below:
         * a LoROM scheduler loop re-enters $8099 in whichever of the $00/$80
         * mirror banks the last transfer left in K. MMX's boot walk lands the
         * loop back in bank $00 while yield_pc is given as $80:80A1, so an exact
         * compare never matches — the interp spins the vblank wait to the step
         * cap and bails (JP boot froze here at Task0 state=3). */
        const int _cooperative_poll = s_poll_gate &&
            ((yield_pc && !auto_quiescent) ||
             (!yield_pc && s_lle_sched_depth > 0 &&
              s_sched_yield_pc && s_sched_yield_pc != 0xFFFFFFFEu &&
              s_interp_bridge_depth > 1));
        const uint8_t _poll_op =
            _cooperative_poll
                ? bridge_peek8(cpu, pc_before) : 0;
        /* Stable-state poll: the general form of an interrupt wait.
         *
         * A loop that branches back to its head with the CPU in exactly the
         * state it had there last time -- every register, every flag, the
         * stack -- having written nothing and read only WRAM and ROM in
         * between, will do so forever: the machine is deterministic and none
         * of its inputs can change until an interrupt handler or DMA writes
         * memory. That is the definition of waiting for an interrupt, whatever
         * the instructions are (`LDA v; CMP v; BEQ`, `LDA flag; BMI`, `BIT
         * flag; BPL`, `LDA dp; AND #mask; BNE`, an indexed or long read ...),
         * so it needs no opcode pattern and no game address.
         *
         * In a frame that owns a yield contract the scheduler resumes here
         * after delivering the interrupt. A NESTED frame (no contract of its
         * own) can never see the interrupt -- the host is below it on the
         * stack -- so bridge_cooperative_yield hands the block outward to the
         * frame that can. Resuming at the loop head is exact: it is the PC
         * whose state just repeated.
         *
         * MMIO and coprocessor reads (s_interp_volatile_read_epoch) and any
         * write (g_interp_bridge_write_epoch) disqualify a lap, so device
         * polls ($4212, APU ports, SA-1 / Super FX status) keep running here
         * where time advances. Only short backward transfers are loop heads;
         * the check is a handful of compares per taken back-branch. */
        if (_cooperative_poll &&
            ((pc_before ^ edge_from) & 0xFF0000u) == 0 &&
            (uint16_t)pc_before < (uint16_t)edge_from &&
            (uint16_t)((uint16_t)edge_from - (uint16_t)pc_before) <= 64u) {
            PollHeadState now;
            memset(&now, 0, sizeof now);
            now.pc = pc_before; now.a = in.a; now.x = in.x; now.y = in.y;
            now.sp = in.sp; now.dp = in.dp; now.db = in.db;
            now.c = in.c; now.z = in.z; now.v = in.v; now.n = in.n;
            now.i = in.i; now.d = in.d; now.mf = in.mf; now.xf = in.xf;
            now.e = in.e;
            now.write_epoch = g_interp_bridge_write_epoch;
            now.volatile_read_epoch = s_interp_volatile_read_epoch;
            now.step = steps;
            PollHeadState *slot = NULL;
            for (unsigned hi = 0; hi < 4; hi++)
                if (poll_heads[hi].step && poll_heads[hi].pc == now.pc)
                    slot = &poll_heads[hi];
            if (slot && now.step - slot->step <= 256 &&
                slot->a == now.a && slot->x == now.x && slot->y == now.y &&
                slot->sp == now.sp && slot->dp == now.dp &&
                slot->db == now.db && slot->c == now.c && slot->z == now.z &&
                slot->v == now.v && slot->n == now.n && slot->i == now.i &&
                slot->d == now.d && slot->mf == now.mf &&
                slot->xf == now.xf && slot->e == now.e &&
                slot->write_epoch == now.write_epoch &&
                slot->volatile_read_epoch == now.volatile_read_epoch) {
                return bridge_cooperative_yield(cpu, &in, pc_before, yield_pc,
                                                INTERP_RESUME_SITE_STABLE_POLL);
            }
            if (!slot) slot = &poll_heads[poll_head_next++ & 3];
            *slot = now;
        }
        /* Canonical automatic-joypad wait used by synchronous message boxes:
         *
         *   loop: LDA $4212      ; wait for auto-read to finish
         *         BIT #$01
         *         BNE loop
         *         LDA $4218      ; controller 1 low byte/word
         *         BNE done
         *         LDA $4219
         *         BEQ loop
         *
         * With no button held this is intentionally an input-owned blocking
         * loop.  A single-threaded scheduler cannot let it spin atomically:
         * the host must process input and advance a frame before the register
         * can change.  Recognise the register/opcode shape (not a game PC) at
         * the final taken BEQ, yield to the owning LLE scheduler, and resume at
         * the backward target so $4212/$4218/$4219 are sampled again. */
        if (_cooperative_poll && _poll_op == 0xF0 && in.z &&
            bridge_peek8(cpu, pc_before - 8) == 0xAD &&
            bridge_peek8(cpu, pc_before - 7) == 0x18 &&
            bridge_peek8(cpu, pc_before - 6) == 0x42 &&
            bridge_peek8(cpu, pc_before - 5) == 0xD0 &&
            bridge_peek8(cpu, pc_before - 4) == 0x05 &&
            bridge_peek8(cpu, pc_before - 3) == 0xAD &&
            bridge_peek8(cpu, pc_before - 2) == 0x19 &&
            bridge_peek8(cpu, pc_before - 1) == 0x42) {
            const int8_t _rel = (int8_t)bridge_peek8(cpu, pc_before + 1);
            if (_rel < 0) {
                const uint32_t resume = (pc_before & 0xFF0000u) |
                    (uint16_t)(pc_before + 2 + _rel);
                return bridge_cooperative_yield(cpu, &in, resume, yield_pc,
                                                INTERP_RESUME_SITE_JOYPAD_WAIT);
            }
        }
        /* A NESTED frame (yield_pc == 0) standing on the active scheduler's
         * yield PC. It has no yield contract of its own: the handshake flag is
         * cleared by the NMI the host delivers between scheduler frames, and
         * this frame is below the scheduler on the host stack, so the host
         * cannot run until it returns. Interpreting the wait loop here spins to
         * the step cap, and the cap is a BAIL -- interp_tier_dispatch_balanced
         * then abandons the site with its handler's side effects skipped, which
         * is silent state corruption rather than a stall.
         *
         * Measured (Super Metroid, Ceres entrance, frame 2619, deterministic
         * from boot with no input): StartGameplay_Async $80:A07B and
         * InitAndLoadGameData_Async $82:8000 each reach an unresolved dispatch
         * that opens a nested frame ($80:A0A7 / $82:8063). Inside it a bounce
         * into the WaitForNMI HLE arms the LLE yield unwind; this frame -- not
         * the scheduler -- consumed it and resumed interpreting $80:8338, whose
         * loop at $80:8343 it can never satisfy. 32k steps later: two abandons,
         * then ppu_read's `assert(0)` on the state they left behind.
         *
         * Hand the block OUTWARD instead: arm the unwind at this PC for the
         * next frame out and end this one. The tier helper re-emits the
         * sentinel into its compiled caller, every emitted callsite propagates
         * it, and the frame that owns the yield contract resumes interpreting
         * here -- where the wait loop is the contract's own block point and is
         * serviced normally. A frame between here and the scheduler that also
         * cannot yield re-arms one level further out, so this walks outward to
         * the scheduler from any depth. */
        /* A nested frame on any OTHER interrupt wait -- a stable-value poll
         * that is not the scheduler's own yield PC (Super Metroid's message
         * box waits a frame at $85:813C, reached through a PLM dispatch) --
         * is the same block point, and the stable-poll detector above hands
         * it outward through the same unwind. */
        if (!yield_pc && s_lle_sched_depth > 0 && s_sched_yield_pc &&
            s_interp_bridge_depth > 1 &&
            (pc_before & 0x7FFFFF) == (s_sched_yield_pc & 0x7FFFFF)) {
            const uint8_t _sched_flag =
                bridge_bus_read(cpu, s_sched_yield_flag_addr);
            const int _blocked = _sched_flag == s_sched_yield_flag_value;
            if (_blocked) {
                lle_unwind_arm(pc_before, s_interp_bridge_depth - 1, 0,
                               INTERP_RESUME_SITE_NESTED_HANDOFF, in.sp);
                if (_ibrw)
                    fprintf(stderr,
                            "[ibr] nested yield hand-off -> $%06X sp=$%04X "
                            "flag=$%02X owner_depth=%d\n",
                            (unsigned)s_lle_unwind_pc24, (unsigned)in.sp,
                            _sched_flag, s_interp_bridge_depth - 1);
                sync_interp_to_cpu(&in, cpu);
                bridge_apu_flush(cpu);
                return 1;
            }
        }
        if (yield_pc && !auto_quiescent &&
            (pc_before & 0x7FFFFF) == (yield_pc & 0x7FFFFF)) {
            const uint8_t _yield_flag = bridge_bus_read(cpu, yield_flag_addr);
            /* Canonical byte wait loop: LDA <flag>; BNE -5.  A synthetic
             * scheduler resume can arrive with DB/M inherited from a compiled
             * coroutine rather than the PHK/PLB + SEP prologue that precedes
             * this loop in ROM.  When the real low flag is clear, repair the
             * instruction-local state before executing LDA; otherwise a
             * 16-bit or foreign-bank read can see an adjacent nonzero byte and
             * spin to the step cap.  Match the bytes and operand so this is a
             * reusable loop contract, not a game/address special case. */
            const int _canonical_wait_loop =
                bridge_bus_read(cpu, pc_before) == 0xAD &&
                bridge_bus_read(cpu, pc_before + 1) ==
                    (uint8_t)yield_flag_addr &&
                bridge_bus_read(cpu, pc_before + 2) ==
                    (uint8_t)(yield_flag_addr >> 8) &&
                bridge_bus_read(cpu, pc_before + 3) == 0xD0 &&
                bridge_bus_read(cpu, pc_before + 4) == 0xFB;
            if (_yield_flag != yield_flag_value && _canonical_wait_loop) {
                in.mf = 1;
                in.db = in.k;
            }
            if (bridge_yield_diag() &&
                _yield_flag != yield_flag_value && steps > 16) {
                static int _yield_diag_n;
                if (_yield_diag_n < 64) {
                    _yield_diag_n++;
                    fprintf(stderr,
                            "[yield_diag] pc=$%06X flag=$%02X want=$%02X "
                            "m=%u x=%u db=$%02X sp=$%04X a=$%04X z=%u\n",
                            (unsigned)pc_before, _yield_flag,
                            yield_flag_value, in.mf, in.xf, in.db, in.sp,
                            in.a, in.z);
                }
            }
            if (_yield_flag == yield_flag_value) {
                lle_resume_set(pc_before, INTERP_RESUME_SITE_YIELD_FLAG, in.sp);
                sync_interp_to_cpu(&in, cpu);
                bridge_apu_flush(cpu);
                return 1;
            }
            /* If the validated wait loop recurs after normal execution had a
             * chance to leave it, treat that recurrence as the cooperative
             * block point.  This contains a stale/corrupt flag without a
             * multi-million-instruction spin; the next host frame injects NMI
             * and resumes through the same architectural contract. */
            if (_canonical_wait_loop && steps > 16) {
                sync_interp_to_cpu(&in, cpu);
                bridge_apu_flush(cpu);
                return 1;
            }
        }
        /* Stop-PC intercept (task-resume mode): JMP/BRA arrival at a PC whose
         * real asm is incompatible with interpretation (fiber-HLE'd machinery
         * like MMX's task-die $80F8). Run its registered HLE body instead and
         * treat the task frame as ended. JSR arrivals never get here — they
         * bounce via the paired-call path below. Compared bank-mirrored. */
        if (n_stop) {
            const uint32_t pc_norm = pc_before & 0x7FFFFF;
            for (int si = 0; si < n_stop; si++) {
                if ((stop_pcs[si] & 0x7FFFFF) == pc_norm) {
                    sync_interp_to_cpu(&in, cpu);
                    bridge_apu_flush(cpu);
                    if (cpu_dispatch_has_entry(cpu, pc_before)) {
                        cpu_dispatch_pc_paired(cpu, pc_before, 0);
                        if (s_apu_pending_master) {
                            snes_refresh_charge();
                            cpu_aot_instruction_boundary(cpu);
                        }
                    }
                    return 1;
                }
            }
        }
        const uint8_t  op = bridge_fetch_op(cpu, pc_before);
#ifdef SNESRECOMP_INTERP_PROFILE
        if ((steps & 8191u) == 0) {
            static clock_t _rl_last = 0;
            static uint32_t _rl_start_step = 0;
            static int _rl_on = -1;
            if (_rl_on < 0) _rl_on = getenv("SNESRECOMP_INTERP_RATE_LOG") ? 1 : 0;
            if (_rl_on == 1) {
                clock_t _now = clock();
                if (_rl_last) {
                    double _ms = 1000.0 * (double)(_now - _rl_last) / CLOCKS_PER_SEC;
                    fprintf(stderr, "[rate] step=%ld pc=$%06X m=%llu 8192 steps in %.1f ms (%.0f ns/step)\n",
                            (long)steps, (unsigned)pc_before,
                            (unsigned long long)cpu->master_cycles, _ms,
                            _ms * 1e6 / 8192.0);
                }
                _rl_last = _now;
                _rl_start_step = (long)steps;
            }
        }
#endif
        /* A COP reached by interpreted game code vectors to the ROM's invalid-
         * interrupt crash loop.  When the opt-in instruction trace is active,
         * report the first few COP arrivals with their immediate predecessor
         * path before that crash loop erases the useful tail of the ring. */
        if (trace && op == 0x02) {
            static int s_cop_reports;
            if (s_cop_reports < 8) {
                s_cop_reports++;
                fprintf(stderr,
                        "[interp_cop] pc=$%06X m=%u x=%u db=$%02X "
                        "sp=$%04X a=$%04X prior:",
                        (unsigned)pc_before, in.mf, in.xf, in.db,
                        in.sp, in.a);
                long _cop_start = itn > 16 ? itn - 16 : 0;
                for (long _ci = _cop_start; _ci < itn; _ci++) {
                    const ITraceEnt *_ce = &ring[_ci & 255];
                    fprintf(stderr, " $%06X/%02X",
                            (unsigned)_ce->pc, _ce->op);
                }
                fputc('\n', stderr);
            }
        }
        /* Focused mode-switch trace (SNESRECOMP_XCE_TRACE=1): every interpreted
         * XCE with pc/frame/e-before — localizes which guest routine leaves the
         * frame in emulation mode when an A/B run splits on the E flag. */
        {
            static int _xt = -1;
            if (_xt < 0) _xt = getenv("SNESRECOMP_XCE_TRACE") ? 1 : 0;
            if (_xt && op == 0xFB) {
                extern int snes_frame_counter;
                /* post-XCE e = pre-XCE carry */
                fprintf(stderr, "[xce] f=%d pc=$%06X e=%d->%d sp=$%04X\n",
                        snes_frame_counter, (unsigned)pc_before,
                        (int)in.e, (int)in.c, (unsigned)in.sp);
            }
        }
        {
            ITraceEnt _e = { pc_before, op };
            if (itn < 8) head[itn] = _e;
            if (trace) ring[itn & 255] = _e;
            itn++;
            if (diag) {
            extern int snes_frame_counter;
            ITraceRecentEnt *_g =
                &g_itrace_recent[g_itrace_recent_n++ & (ITRACE_RECENT_LEN - 1)];
            _g->pc = pc_before; _g->frame = snes_frame_counter;
            _g->sp = in.sp; _g->op = op; _g->pad = 0;
            if ((pc_before & 0xFFFFFFu) != edge_expect && itn > 1)
                interp_edge_note(edge_from, pc_before,
                                 interp_edge_kind_for_op(edge_op), edge_op,
                                 in.sp);
            }
            edge_from = pc_before & 0xFFFFFFu;
            edge_op = op;
            edge_expect = interp_fallthrough_pc(pc_before, op, in.mf, in.xf);
        }
        /* Env-gated diagnostic (SNESRECOMP_C2WATCH=1): log every interpreted
         * opcode in the menu-blit range $C2:FC40-$C2:FF00 with the live mode
         * bits and the instruction bytes AS THE RECOMP FETCHES THEM through
         * the runtime mapping (cpu_read8). Decisive for the C2 AOT: runtime
         * bytes vs static ROM at addr&0xFFFFF (SDD1 MMC) vs classic LoROM
         * ((bank-0xC0)<<15 | (pc16-0x8000)), and the real entry/mx. Capped
         * at 3000 entries; off by default, zero cost when off. Reads happen
         * outside the bus-timing window (pre-runOpcode), so no cycle effect. */
        static int s_c2w = -1;
        if (s_c2w < 0) s_c2w = getenv("SNESRECOMP_C2WATCH") ? 1 : 0;
        if (s_c2w) {
            static int s_c2w_n = 0;
            if (s_c2w_n < 3000 && pc_before >= 0xC2FC40u &&
                pc_before <= 0xC2FF00u) {
                s_c2w_n++;
                extern int snes_frame_counter;
                uint8_t _r4804 = 0xFF, _r4805 = 0xFF, _r4806 = 0xFF,
                        _r4807 = 0xFF;
                if (g_snes && g_snes->cart && g_snes->cart->sdd1) {
                    _r4804 = sdd1_read(g_snes->cart->sdd1, 0x4804);
                    _r4805 = sdd1_read(g_snes->cart->sdd1, 0x4805);
                    _r4806 = sdd1_read(g_snes->cart->sdd1, 0x4806);
                    _r4807 = sdd1_read(g_snes->cart->sdd1, 0x4807);
                }
                fprintf(stderr,
                        "[c2w] f=%d pc=$%06X m=%u x=%u e=%u db=$%02X "
                        "sp=$%04X a=$%04X b=%02X %02X %02X %02X "
                        "r4804=%02X r4805=%02X r4806=%02X r4807=%02X\n",
                        snes_frame_counter, (unsigned)pc_before,
                        in.mf, in.xf, in.e, in.db, in.sp, in.a, op,
                        (unsigned)cpu_read8(cpu, in.k,
                                            (uint16)(pc_before + 1)),
                        (unsigned)cpu_read8(cpu, in.k,
                                            (uint16)(pc_before + 2)),
                        (unsigned)cpu_read8(cpu, in.k,
                                            (uint16)(pc_before + 3)),
                        _r4804, _r4805, _r4806, _r4807);
            }
        }

        /* DIAGNOSTIC (SNESRECOMP_TRAP_BADPB=1): the interpreter must never
         * step into a program bank this cartridge does not have. For a LoROM
         * image the valid exec banks are $00-$3F, their $80-$BF mirrors, and
         * WRAM $7E/$7F; a PB in $40-$7D or $C0-$FF means a control transfer
         * handed us a corrupted target (e.g. an RTL that popped a garbage
         * return-frame bank byte). Trap the FIRST such step and dump the
         * recent ring — the transfer that produced it is the last few lines.
         * Env-gated so it costs nothing in normal runs. */
        {
            static int _tbp = -1;
            if (_tbp < 0) _tbp = getenv("SNESRECOMP_TRAP_BADPB") ? 1 : 0;
            if (_tbp) {
                uint8_t _pbnk = (uint8_t)((pc_before >> 16) & 0xFF);
                int _valid = (_pbnk <= 0x3F) ||
                             (_pbnk >= 0x80 && _pbnk <= 0xBF) ||
                             (_pbnk == 0x7E || _pbnk == 0x7F);
                if (!_valid) {
                    extern int snes_frame_counter;
                    fprintf(stderr,
                        "[trap-badpb] interp entered PB=$%02X at pc=$%06X "
                        "op=$%02X frame=%d sp=$%04X — corrupted control transfer\n",
                        _pbnk, (unsigned)pc_before, op, snes_frame_counter,
                        (unsigned)in.sp);
                    /* Step history at the trap: this run's entry path
                     * (`head`, always recorded; the 256-entry `ring` only
                     * fills under SNESRECOMP_ITRACE, so total=0 when
                     * untraced), then the always-on global ring, which
                     * spans runs and needs no arming. */
                    itrace_dump(entry_pc24, head, (int)(itn < 8 ? itn : 8),
                                ring, trace ? itn : 0);
                    interp_bridge_dump_recent(512, stderr);
                    fflush(stderr);
                    exit(43);
                }
            }
        }

        /* Subroutine calls: JSR abs (0x20, 3B), JSL (0x22, 4B),
         * JSR (abs,X) (0xFC, 3B). RTS (0x60) / RTL (0x6B) are returns. */
        const int is_call  = (op == 0x20 || op == 0x22 || op == 0xFC);
        const int call_len = (op == 0x22) ? 4 : 3;
        const int is_ret   = (op == 0x60 || op == 0x6B);
        if (op == 0x1B || op == 0x9A) stack_switched = 1;   /* TCS / TXS */

        /* Compiled resume: this instruction continues a frame a deadline
         * suspended (see AotResumeRec). It runs compiled from here, through
         * the call bounce below. */
        uint32_t target = 0;
        RecompReturn (*resume_fn)(CpuState *) = NULL;
        uint16_t resume_entry_s = 0;
        uint8_t resume_hrv = 0;
        if (compiled_resume) {
            /* Compiled code just handed this instruction back (a region-paced
             * fallback: unmodeled, MMIO, a pointer it cannot preview). Run it here
             * once; resuming at it again would hand it back again, forever. */
            const int resume_skip = aot_resume_take_handback(pc_before);
            /* Outcome for the stats (reason codes: interp_handback_stats.h). */
            int hb_r = resume_skip ? 2 : !s_aot_resume_n ? 1 : in.e ? 6 : 3;
            if (s_aot_resume_n && !in.e && !resume_skip) {
                /* A suspended frame continues here (its record's S). */
                while (s_aot_resume_n && in.sp > s_aot_resume[s_aot_resume_n - 1].s)
                    s_aot_resume_n--;
                const AotResumeRec *r = s_aot_resume_n ? &s_aot_resume[s_aot_resume_n - 1] : NULL;
                if (!r) hb_r = 1;
                if (r && in.sp == r->s) {
                    s_aot_resume_n--;
                    hb_r = 4;
                    if (!r->pc || cpu_dispatch_pc_matches(r->pc, pc_before)) {
                        hb_r = 5;
                        sync_interp_to_cpu(&in, cpu);
                        resume_fn = cpu_aot_resume_variant(cpu, pc_before, r->fn);
                        if (resume_fn) {
                            /* At a run's first step it is the first
                             * instruction: no IRQ before it, as above. */
                            s_irq_hold = !steps;
                            s_irq_hold_master = cpu->master_cycles;
                            target = pc_before;
                            resume_entry_s = r->entry_s;
                            resume_hrv = r->hrv;
                            s_native_resumes++;
                            if (diag && g_interp_hb_stats_on) interp_hb_stats_resume(0);
                            goto aot_bounce;
                        }
                    }
                }
            }
            /* Owner root: no record names this frame, but a compiled variant holds this instruction for the live
             * M/X. Enter it mid-routine; its RTS/RTL/RTI returns here through the unwind (return contract 4), and
             * the next probe or the interpreter goes on at the popped PC. Not for an instruction compiled code
             * just handed back (resume_skip), emulation mode, or the stack range the generated prologue refuses. */
            /* Not while the hardware multiply/divide the interpreter started is running: its steps are counted in
             * interpreted S-CPU cycles (snes.c), compiled code does not number its cycles and would settle it early. */
            if (owner_root_bits && !resume_skip && !in.e && !(g_snes && g_snes->aluCtr) &&
                ((owner_root_bits[(pc_before & 0xFFFFFFu) >> 3] >> (pc_before & 7)) & 1) &&
                (uint16_t)(in.sp - 0x1FFBu) >= (uint16_t)(0x6005u - 0x1FFBu)) {
                sync_interp_to_cpu(&in, cpu);
                resume_fn = cpu_aot_resume_fn(cpu, pc_before);
                if (resume_fn) {
                    s_irq_hold = !steps;
                    s_irq_hold_master = cpu->master_cycles;
                    target = pc_before;
                    resume_entry_s = in.sp;
                    resume_hrv = HRV_OWNER_ROOT;
                    s_native_resumes++;
                    if (diag && g_interp_hb_stats_on) interp_hb_stats_resume(7);
                    goto aot_bounce;
                }
            }
            if (diag && g_interp_hb_stats_on) interp_hb_stats_resume(hb_r);
        }
        const uint8_t coverage_mx = (uint8_t)((in.mf << 1) | in.xf);
        const uint8_t coverage_e = in.e;
        const uint16_t dp_before = in.dp;
        const uint16_t sp_before = in.sp;
        /* A compiled instruction not yet ended in the SA-1's log ends here, before this step's cycles. */
        if (__builtin_expect(s_alog.active, 0)) bridge_alog_settle(cpu, pc_before);
        s_interp_bus_master=0;
        s_interp_bus_cycles=0;
        s_interp_idle_master=0;
        s_ncycles=0;
        s_last_insn.valid=false;
        s_aot_insn.cpu=NULL; s_aot_insn.live=false; s_cio_last = false;
        s_interp_bus_timing_active=1;
        s_interp_bus_cpu=cpu;
        s_sa1_log = g_snes && g_snes->cart && g_snes->cart->logPublishes && g_snes->cart->noteCpuCycle;
        bridge_sa1_insn_begin(cpu->master_cycles);
        if (s_ib.on) bridge_ib_predict(&in, NULL);   /* SA-1 boards only */
        s_halt_n = 0;
        s_access_adr=0;
        /* Optional first-divergence observability: bus callbacks receive only
         * CpuState, while the live interpreter registers normally stay in the
         * local Interp816 struct until a bridge boundary.  Publish the pre-op
         * state so an address write-log can compare the exact store-site
         * registers against AOT.  Completely inert unless explicitly armed. */
        g_interp_wlog_pc24 = pc_before & 0xFFFFFFu;
        if (wlog_state_sync)
            sync_interp_to_cpu(&in, cpu);
        if (s_interp_pctrace && steps < 4)
            fprintf(stderr, "[pctrace] step=%ld pre-runOpcode pc=%06X\n",
                    steps, (unsigned)pc_before);
        if (g_interp_bridge_pc_hook)
            g_interp_bridge_pc_hook(pc_before & 0xFFFFFFu,
                                    in.mf ? 1 : 0, in.xf ? 1 : 0);
        if (s_idle_poll_count) s_idle_poll_now = bridge_is_idle_poll(pc_before);
        if (cio_on()) bridge_cycle_resync(cpu);
        const uint8_t i_before = in.i;
        const Interp816 *running_before = s_interp_running;
        s_interp_running = &in;
        int _cyc = interp816_runOpcode(&in);   /* executes the opcode; pushes/pops frames */
        s_interp_running = running_before;
        /* STP keeps the CPU on itself (below): the instruction after it is the STP again */
        const uint32_t next_pc24 = in.stopped ? (pc_before & 0xFFFFFFu) : (((uint32_t)in.k << 16) | in.pc);
        if (s_sa1_log) { s_ses_next_pc = next_pc24; s_ses_next_known = true; s_ses_more = false; }
        s_idle_poll_now = 0;
        if (s_interp_pctrace && steps < 4)
            fprintf(stderr, "[pctrace] step=%ld post-runOpcode cyc=%d pc=%02X:%04X\n",
                    steps, _cyc, in.k, in.pc);
        s_interp_bus_timing_active=0;
        if (dtrace && in.dp != dp_before) {
            extern int snes_frame_counter;
            fprintf(stderr,
                    "[interp_d] f=%d pc=$%06X op=$%02X D=$%04X->$%04X "
                    "S=$%04X->$%04X\n",
                    snes_frame_counter, (unsigned)pc_before, (unsigned)op,
                    (unsigned)dp_before, (unsigned)in.dp,
                    (unsigned)sp_before, (unsigned)in.sp);
        }

        /* Guest-time-anchored APU: advance the guest clock + SPC by this opcode's
         * cycles, so the SPC runs continuously during interpreted code (its IPL
         * reaches the $AABB handshake write before the CPU polls it). Mirrors the
         * ref oracle (master = cyc*8 slowROM approx, SPC at the true ratio). Keep
         * g_apu_last_sync_master current so a later AOT bounce's accurate-mode
         * catch-up delta excludes what we already advanced here. */
        if (_cyc <= 0) _cyc = 1;
        if (g_tier2_capture_active) {
            tier2_capture_instruction(pc_before, coverage_mx, coverage_e, (unsigned)_cyc);
            ram_code_capture_cycles((unsigned)_cyc);
            static unsigned checkpoint_opcodes;
            if (!(++checkpoint_opcodes & 16383u)) Tier2CoverageTick(snes_frame_counter);
        }
        {
            unsigned _internal = (unsigned)_cyc > s_interp_bus_cycles
                               ? (unsigned)_cyc - s_interp_bus_cycles : 0;
            uint64_t _master = s_interp_bus_master + (uint64_t)_internal * 6u;
            /* The beam walk below may place a line's HDMA in this instruction. */
            s_last_insn.valid = s_ncycles && s_ncycles <= kBridgeCycleMax &&
                s_cycles[s_ncycles - 1].end == _master;
            if (s_last_insn.valid) {
                s_last_insn.start = cpu->master_cycles;
                s_last_insn.next_pc = ((uint32_t)in.k << 16) | in.pc;
                s_last_insn.n = s_ncycles;
                memcpy(s_last_insn.cycles, s_cycles, s_ncycles * sizeof *s_cycles);
            }
            g_interp_bridge_steps++;
            cpu->cycles        += (uint64_t)_cyc;
            s_cyc_ref = cpu->cycles; s_cyc_ref_set = 1;   /* this step's cycles are in the index already */
            if (diag && g_interp_hb_stats_on) interp_hb_stats_step(pc_before, (unsigned)_cyc, in.sp, steps == 0);
            if (__builtin_expect(g_rp_on, 0)) rp_scpu_end(_cyc);
            interp816_account(INTERP816_DOMAIN_SCPU, (uint64_t)_cyc);
            cpu_clock_charge(cpu, _master);
            if (irq_poll_sees_old_i(op))
                interp_bridge_irq_poll_sampled(cpu, i_before);
            /* DRAM refresh tax — shared watermark with the AOT tier's
             * WatchdogCheck charge; see common_cpu_infra.c. */
            snes_refresh_charge();
            if (g_snes) snes_sync_master_clock(g_snes, cpu->master_cycles);
            if (s_sa1_log) {
                /* The SA-1 may be brought up to here before the next instruction runs: the
                 * next cycle is its opcode fetch. */
                bridge_sa1_insn_end(_master, cpu->master_cycles, next_pc24);
            }
            if (g_snes && g_snes->cart)
                cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
#ifdef SNES_COSIM
            /* Shared APU clock (common_rtl.h): the guest-time advance is a
             * per-side clock (master-cycle accounting differs between the
             * interp and compiled models), so under SNES_COSIM_APU_SHARED the
             * SPC is paced ONLY by the HW-touch estimate — identical on both
             * sides of an A/B pair. The opcode's own port access (if any)
             * paces via rtl_accumulate_apu_catchup like compiled code. */
            if (!cosim_apu_shared_clock())
#endif
            {
                /* Guest-time APU, batched (see bridge_apu_flush): accumulate;
                 * convert on APU-port access / ~4096 master / exits. */
                if (rtl_apu_extended_frame_timing() ||
                    !interp_bridge_use_absolute_apu_timeline(
                        rtl_apu_frame_timeline_active(),
                        g_snes && cart_has_sa1(g_snes->cart), false)) {
                    s_apu_pending_master += _master;
                    if (s_apu_pending_master >= bridge_bounce_flush_thresh()) bridge_apu_flush(cpu);
                }
            }
            idle_cost[steps & 63].run = run;
            idle_cost[steps & 63].master = _master;
            idle_cost[steps & 63].step = steps;
            idle_cost[steps & 63].cyc = (uint8_t)_cyc;
            idle_cost[steps & 63].open_bus = cpu->open_bus;
        }

        /* Env-gated per-instruction cycle watch (SNESRECOMP_CYC_WATCH="lo-hi"
         * hex pc24): log the LLE charge components for each interpreted
         * opcode in range, to diff against the AOT block charges and isolate
         * cycle-accounting mismatches (e.g. the C2 blit AOT drift). */
        static int s_cycw = -1;
        static unsigned long s_cycw_lo = 0, s_cycw_hi = 0;
        if (s_cycw < 0) {
            const char *_e = getenv("SNESRECOMP_CYC_WATCH");
            s_cycw = (_e && _e[0] &&
                      sscanf(_e, "%lx-%lx", &s_cycw_lo, &s_cycw_hi) == 2) ? 1 : 0;
        }
        if (s_cycw && pc_before >= s_cycw_lo && pc_before <= s_cycw_hi) {
            extern int snes_frame_counter;
            fprintf(stderr,
                    "[cyc] f=%d pc=$%06X op=$%02X cyc=%d bus_xfers=%u "
                    "bus_master=%llu internal=%u master_delta=%llu now=%llu\n",
                    snes_frame_counter, (unsigned)pc_before, (unsigned)op,
                    _cyc, s_interp_bus_cycles,
                    (unsigned long long)s_interp_bus_master,
                    (unsigned)((unsigned)_cyc > s_interp_bus_cycles
                                   ? (unsigned)_cyc - s_interp_bus_cycles : 0),
                    (unsigned long long)(s_interp_bus_master +
                        (uint64_t)((unsigned)_cyc > s_interp_bus_cycles
                                       ? (unsigned)_cyc - s_interp_bus_cycles
                                       : 0) * 6u),
                    (unsigned long long)cpu->master_cycles);
        }

        if (auto_quiescent &&
            (progress_write_epoch != g_interp_bridge_write_epoch ||
             progress_dynamic_epoch != s_interp_dynamic_progress_epoch)) {
            progress_write_epoch=g_interp_bridge_write_epoch;
            progress_dynamic_epoch=s_interp_dynamic_progress_epoch;
            /* Flush accumulated SPC time on every progress checkpoint so the
             * SPC700 keeps pace during boot handshakes (Star Ocean: SPC700
             * upload → poll $2140 for response).  Without this the SPC only
             * advances at port accesses and threshold crossings, which may
             * leave it frozen during long code sequences. */
            bridge_apu_flush(cpu);
            steps=0;
        }

        /* STP: the clock stops and only a reset restarts the CPU. The core only
         * sets a flag; the next opcode would run, so a test ROM that ends in
         * STP fell into whatever follows it. Keep the CPU on the STP: the
         * instruction's cycles pass each time, nothing else executes. */
        /* One test serves STP and WAI: the two halt flags sit together and are read as one 16-bit value, so the
         * common instruction (neither) costs what the WAI test alone did. */
        _Static_assert(offsetof(Interp816, stopped) == offsetof(Interp816, waiting) + 1, "halt flags adjacent");
        uint16_t halt_flags;
        memcpy(&halt_flags, &in.waiting, sizeof halt_flags);
        if (__builtin_expect(halt_flags != 0, 0)) {
        if (in.stopped) {
            in.stopped = false;
            in.pc = (uint16_t)pc_before;
            in.k = (uint8_t)(pc_before >> 16);
        }

        /* WAI: halt until the host delivers NMI/IRQ. Without this yield the
         * next opcode runs immediately (waiting is never consulted), so games
         * that STZ $4200 / install a temp NMI hook / STA $4200=$81 / WAI
         * restore the old hook before the custom NMI can run (Metal Warriors
         * LucasArts logo at $00:B7A3). Resume PC is the instruction after WAI.
         * Only yield from scheduler/quiescent runs — never from a host
         * interrupt handler (stop_on_rti), where nested delivery isn't set up. */
        if (in.waiting) {
            in.waiting = false;
            if (auto_quiescent || yield_pc) {
                lle_resume_set(((uint32_t)in.k << 16) | in.pc, INTERP_RESUME_SITE_WAI, in.sp);
                s_lle_wai_yield = 1;
                sync_interp_to_cpu(&in, cpu);
                bridge_apu_flush(cpu);
                return 1;
            }
        }
        }

        /* A host-invoked architectural interrupt handler is paired with the
         * real interrupt frame pushed by cpu_push_interrupt_frame(). Its RTI
         * is the host boundary, just as RTS/RTL crossing the entry watermark
         * is for an ordinary subroutine. The interpreter has already popped
         * P/PC/PB here; host control flow deliberately discards guest PC/PB.
         * Do not continue interpreting at the placeholder return address. */
        if (stop_on_rti && op == 0x40) {
            s_last_rti_pc24 = ((uint32_t)in.k << 16) | in.pc;
            sync_interp_to_cpu(&in, cpu);
            bridge_apu_flush(cpu);
            return 1;
        }

        /* Resolved-landing capture (Phase 2 manifest): the PC reached after
         * the FIRST opcode. When entered at an indirect JMP/JML (the
         * unresolved-IndirectGoto tier-down), this is the dynamically resolved
         * target — the actual entry to record, not the JMP site. For a direct
         * dispatch target the caller already knows the entry and ignores it. */
        if (steps == 0 && out_landing)
            *out_landing = ((uint32_t)in.k << 16) | in.pc;

        /* In-bridge goto-gap sighting: an indirect JMP/JML's dynamically
         * resolved landing with no compiled variant — task entry points and
         * jump-table targets a minimal cfg hasn't named yet. JMP arrivals are
         * never bounced (no return-frame contract), so without this record
         * they leave no trail at all. JMP (abs)=$6C, JMP (abs,X)=$7C,
         * JML [abs]=$DC. */
        if (op == 0x6C || op == 0x7C || op == 0xDC) {
            const uint32_t landing = ((uint32_t)in.k << 16) | in.pc;
            sync_interp_to_cpu(&in, cpu);   /* live (m,x) for the probe */
            if (!cpu_dispatch_has_entry(cpu, landing))
                tier2_record(pc_before, landing, tier2_entry_mx(cpu),
                             TIER2_KIND_GOTO_GAP, 2);
        }

        if (is_call) {
            /* The interp just pushed the real hardware return frame (return-1)
             * and set pc to the target. If the target has a compiled body for
             * the current (m,x), run it compiled. */
            sync_interp_to_cpu(&in, cpu);          /* expose (m,x) + frame to AOT */
            target = ((uint32_t)in.k << 16) | in.pc;
            /* Cooperative-scheduler (yield_pc) mode bounces too (fiber-free
             * rich-LLE, docs/LLE_SCHEDULER.md): a bounced body that reaches a
             * yield primitive no longer corrupts the paired-call stack — its
             * LLE-aware hle stub arms the yield unwind and the sentinel below
             * brings control back here, where we resume interpreting the real
             * coroutine switch. SNESRECOMP_LLE_BOUNCE=0 restores the
             * interpret-everything behavior (A/B differential lever). */
            const int bounce_ok =
                (!yield_pc || lle_yield_bounce_enabled()) &&
                !lle_bounce_target_excluded(target);
            const int has_body  = cpu_dispatch_has_entry(cpu, target);
            if (bounce_ok && has_body) {
                /* Paired-call ABI: the interp already pushed the return frame, so
                 * run the target with hrv=frame_size and let its RTS/RTL
                 * HOST-RETURN to us (frame popped, S restored to pre-call). We
                 * then resume interpreting at the return address. Using the
                 * dispatch ABI (cpu_dispatch_pc, hrv=0) instead would re-dispatch
                 * on the popped return addr — and over-pop whenever that addr is
                 * itself a registered function entry (e.g. $90:EB55 sub_90EB55
                 * right after HandleChargingBeamGfxAudio's JSR), the Samus-draw
                 * +2 leak. frame: JSL(0x22)=3, JSR/JSR(abs,X)=2.
                 * A compiled resume joins here with the frame's own size. */
              aot_bounce:;
                CPU_AOT_EDGE_RESET();   /* the interpreter ran since the last edge: recompute at the first one */
                const uint8_t _fs = resume_fn ? resume_hrv : (op == 0x22) ? 3 : 2;
                uint16_t _sp_pre = in.sp;
                /* Compiled body paces its own APU (RtlApuRead/Write); un-suppress
                 * the per-touch catch-up for its duration, then restore the
                 * PRE-CALL value (not literal 1 — under the co-sim shared APU
                 * clock the flag is 0 for the whole bridge run and must stay 0). */
                /* Optimization (NOT the turbo-wedge fix — that is the raster-IRQ
                 * decoupling in the game main loop): bring the SPC roughly current
                 * for the compiled body without taking the APU lock on every
                 * bounce. Yield-mode rich-LLE bounces fire thousands of times per
                 * frame (scheduler tick → compiled task body → yield → repeat); an
                 * unconditional flush here is RtlApuLock + a real snes_catchupApu
                 * against the audio thread EVERY bounce — redundant lock traffic in
                 * the same contention class as the fixed per-opcode-lock crawl.
                 * Flush only once the interp has banked ~one output sample of
                 * pending SPC time (>= 4096 master, the same threshold the periodic
                 * batch flush at the accumulate site uses); below that the
                 * staleness the body sees is < 1 sample and its own first port
                 * touch (rtl_accumulate_apu_catchup) closes it. Interp APU-port
                 * accesses still flush unconditionally (bridge_bus_*), so the
                 * correctness-critical upload/handshake reads stay exact. The
                 * pending is a static that persists across the bounce, so no SPC
                 * time is dropped — only deferred to the next real flush. (No-op
                 * under SNES_COSIM_APU_SHARED: pending never accumulates there, so
                 * the co-sim gates are unaffected.) */
                if (s_apu_pending_master >= bridge_bounce_flush_thresh())
                    bridge_apu_flush(cpu);
                int _apu_drv = g_interp_apu_driving;
                g_interp_apu_driving = 0;
                int _saved_bounce_base = s_interp_bounce_recomp_base;
                int _saved_bounce_owner = s_interp_bounce_owner_depth;
                s_interp_bounce_recomp_base = g_recomp_stack_top;
                s_interp_bounce_owner_depth = s_interp_bridge_depth;
                g_interp_bridge_bounces++;
                if (g_interp_bridge_bounce_hook)
                    g_interp_bridge_bounce_hook(target & 0xFFFFFFu,
                                                cpu->m_flag ? 1 : 0,
                                                cpu->x_flag ? 1 : 0);
                s_lle_next_unwind_is_deadline = 0;
                if (diag) interp_edge_note(pc_before, target, INTERP_EDGE_AOT_CALL, op,
                                 (uint16_t)_sp_pre);
                g_interp_wlog_pc24 = 0;
                if (diag && g_interp_hb_stats_on) interp_hb_stats_run_begin(resume_fn != NULL, cpu->cycles);
                RecompReturn _air = resume_fn
                    ? cpu_dispatch_resume_paired(cpu, target, resume_entry_s, _fs, resume_fn)
                    : cpu_dispatch_pc_paired(cpu, target, _fs);
                if (diag && g_interp_hb_stats_on && resume_fn) interp_hb_stats_run_end(cpu->cycles);
                if (resume_fn && resume_hrv == HRV_OWNER_ROOT && !(_air != RECOMP_RETURN_NORMAL && s_lle_unwind_active)) {
                    /* A root has no host caller: it leaves only through an unwind to its owner. */
                    extern const char *g_last_recomp_func;
                    fprintf(stderr, "[interp_bridge] owner-root frame at $%06X returned %d without an unwind (S=$%04X, in %s)\n",
                            (unsigned)target, (int)_air, (unsigned)cpu->S, g_last_recomp_func ? g_last_recomp_func : "?");
                    abort();
                }
                if (__builtin_expect(s_alog.active, 0)) {
                    /* The compiled run's last instruction (an RTS/RTL, or the end of a body) ends in the SA-1's log before the
                     * walk below, with the pc the interpreter goes on at. */
                    const uint32_t r0 = resume_fn
                        ? aot_resume_return_pc(cpu, resume_entry_s, _fs, pc_before)
                        : (pc_before & 0xFF0000u) | ((pc_before + (uint32_t)call_len +
                                                      (uint32_t)cpu_dispatch_inline_arg_bytes(target)) & 0xFFFFu);
                    s_alog.bounce_settled++;
                    /* A yield or deadline unwind resumes the interpreter at the unwind's pc, not at the return. */
                    bridge_alog_settle(cpu, _air != RECOMP_RETURN_NORMAL && s_lle_unwind_active
                                                ? s_lle_unwind_pc24
                                                : ((_fs == 3 ? (r0 >> 16) & 0xFFu : (uint32_t)cpu->PB) << 16) | (r0 & 0xFFFFu));
                }
                if (s_apu_pending_master) {
                    snes_refresh_charge();
                    cpu_aot_instruction_boundary(cpu);
                }
                s_interp_bounce_owner_depth = _saved_bounce_owner;
                s_interp_bounce_recomp_base = _saved_bounce_base;
                g_interp_apu_driving = _apu_drv;
                /* The beam to the end of the compiled run, as the interpreter
                 * leaves it after each of its own instructions: a slice that
                 * ends here (a deadline) hands the host a current beam, which
                 * the host's beam-gated events (auto-joypad read) read. */
                if (g_snes) snes_sync_master_clock(g_snes, cpu->master_cycles);
                sync_cpu_to_interp(cpu, &in);
                if (_ibrw)
                    fprintf(stderr, "[ibr] call op=$%02X pc=$%06X -> $%06X "
                            "sp_pre=$%04X aot_ret=%d sp_post=$%04X\n",
                            op, (unsigned)pc_before, (unsigned)target,
                            (unsigned)_sp_pre, (int)_air, (unsigned)in.sp);
                /* Sequential code and inline arguments advance the 16-bit
                 * PC within the caller's program bank. */
                const uint32_t ret = resume_fn
                    ? aot_resume_return_pc(cpu, resume_entry_s, _fs, pc_before)
                    : (pc_before & 0xFF0000u) |
                      ((pc_before + (uint32_t)call_len +
                        (uint32_t)cpu_dispatch_inline_arg_bytes(target)) & 0xFFFFu);
                edge_expect = ret;
                if (_air != RECOMP_RETURN_NORMAL) {
                    if (s_lle_unwind_active) {
                        if (s_lle_unwind_is_deadline) {
                            /* A deadline returns to the scheduler host, not
                             * the immediate bounce owner. Clearing it in a
                             * nested gap lets its compiled caller continue
                             * with inner guest frames still on the stack.
                             * Preserve the sentinel through every gap; only
                             * the scheduler publishes the suspended PC. */
                            if (yield_pc) {
                                lle_resume_set(s_lle_unwind_pc24,
                                               INTERP_RESUME_SITE_DEADLINE_UNWIND,
                                               in.sp);
                                s_lle_unwind_active = 0;
                                s_lle_unwind_owner_depth = 0;
                                s_lle_unwind_is_deadline = 0;
                            }
                            sync_interp_to_cpu(&in, cpu);
                            bridge_apu_flush(cpu);
                            return 1;
                        }
                        if (s_lle_unwind_owner_depth == s_interp_bridge_depth) {
                            static int s_ysd = -1;
                            if (s_ysd < 0) s_ysd = getenv("SNESRECOMP_YIELD_STACK_DIAG") != NULL;
                            if (s_ysd &&
                                snes_frame_counter >= 5390) {
                                fprintf(stderr,
                                        "[yield_stack] frame=%d bounce=$%06X "
                                        "sp_pre=$%04X sp_unwind=$%04X "
                                        "resume=$%06X\n",
                                        snes_frame_counter, (unsigned)target,
                                        (unsigned)_sp_pre, (unsigned)in.sp,
                                        (unsigned)s_lle_unwind_pc24);
                            }
                            /* Fiber-free yield: the bounced body reached a
                             * yield primitive; its stub unwound the host
                             * stack to here. Consume the request and resume
                             * interpreting at the primitive's REAL ROM entry
                             * — cpu is exactly as the compiled callsite left
                             * it (JSR frame pushed for JSR-reached
                             * primitives), so the interpreted coroutine
                             * switch runs byte-exact. */
                            resume_ring_note(INTERP_RESUME_SITE_YIELD_UNWIND,
                                             INTERP_RESUME_KIND_UNWIND_CONSUME,
                                             pc_before, s_lle_unwind_pc24,
                                             cpu->S);
                            s_lle_unwind_active = 0;
                            s_lle_unwind_owner_depth = 0;
                            s_lle_unwind_is_deadline = 0;
                            sync_cpu_to_interp(cpu, &in);
                            /* A compiled non-local return may have consumed
                             * this finite interpreter owner's own call frame.
                             * Apply the same return-past-entry boundary as an
                             * interpreted RTS/RTL before following its popped
                             * PC. Scheduler/interrupt owners retain their
                             * existing continuation rules. */
                            if (!yield_pc && !stop_on_rti &&
                                interp_frame_returned(in.sp, s_enter, stack_switched)) {
                                if (out_return_pc)
                                    *out_return_pc = s_lle_unwind_pc24;
                                sync_interp_to_cpu(&in, cpu);
                                bridge_apu_flush(cpu);
                                return 1;
                            }
                            in.k  = (uint8)((s_lle_unwind_pc24 >> 16) & 0xFF);
                            in.pc = (uint16)(s_lle_unwind_pc24 & 0xFFFF);
                            if (diag) interp_edge_note(pc_before, s_lle_unwind_pc24,
                                             INTERP_EDGE_EXTERNAL, op, in.sp);
                            edge_expect = s_lle_unwind_pc24 & 0xFFFFFFu;
                            if (_ibrw)
                                fprintf(stderr, "[ibr] yield-unwind -> $%06X "
                                        "sp=$%04X yield_pc=$%06X sched=%d "
                                        "depth=%d\n",
                                        (unsigned)s_lle_unwind_pc24,
                                        (unsigned)in.sp,
                                        (unsigned)yield_pc,
                                        s_lle_sched_depth,
                                        s_interp_bridge_depth);
                            continue;
                        }
                        /* Nested non-scheduler frame during an active yield
                         * unwind: end this frame; the tier helper that owns
                         * it re-emits the sentinel into its compiled caller
                         * so the unwind keeps propagating. */
                        sync_interp_to_cpu(&in, cpu);
                        return 1;
                    }
                    /* SKIP_1 normally means the bounced AOT root's guest
                     * return frame was already consumed. When S remains at or
                     * below this interpreter's entry watermark, the
                     * interpreter is that root's caller: consume the single
                     * host-frame skip and resume at the post-call
                     * continuation. This is the mixed-tier equivalent of a
                     * generated caller receiving SKIP_1 and returning NORMAL
                     * after skipping its body.
                     *
                     * SKIP_2+, or even SKIP_1 after S crossed above this
                     * interpreter's watermark, belongs to an ancestor outside
                     * this interpreter frame. Preserve that non-local return
                     * instead of resuming at ret. */
                    const int _skip_crossed_owner =
                        interp_owner_crossed(in.sp);
                    if (_air != RECOMP_RETURN_SKIP_1 ||
                        _skip_crossed_owner) {
                        if (yield_pc) {
                            /* Nothing outside a scheduler frame can consume a
                             * multi-level skip: it IS the outermost guest
                             * program. Reporting the frame complete resumes
                             * the next one at a stale PC over a half-unwound
                             * stack. Bail contained instead, so the host sees
                             * a failed frame rather than a wrong one. */
                            static int s_ynlr_logged = 0;
                            if (s_ynlr_logged < 8) {
                                s_ynlr_logged++;
                                fprintf(stderr, "[interp_bridge] yield-mode NLR "
                                        "exit (non-unwind) _air=%d target=$%06X "
                                        "frame=%d site=$%06X sp_pre=$%04X "
                                        "sp=$%04X s_enter=$%04X - contained bail\n",
                                        (int)_air, (unsigned)target,
                                        snes_frame_counter, (unsigned)pc_before,
                                        (unsigned)_sp_pre, (unsigned)in.sp,
                                        (unsigned)s_enter);
                            }
                            sync_interp_to_cpu(&in, cpu);
                            bridge_apu_flush(cpu);
                            return 0;
                        }
                        sync_interp_to_cpu(&in, cpu);
                        /* A nested non-scheduler tier run belongs to a compiled
                         * caller. Preserve SKIP_N so that caller can unwind the
                         * host frame whose guest epilogue was already consumed.
                         * Top-level scheduler runs retain their contained boolean
                         * completion contract. */
                        if (!yield_pc && s_interp_bridge_depth > 1)
                            return (int)_air + 2;
                        return 1;
                    }
                }
                /* An RTS returns in the program bank in effect when it ran,
                 * which the callee may have changed by JML (in.k holds it
                 * from the sync above); an RTL's comes from its frame. */
                if (_fs == 3) in.k = (uint8)((ret >> 16) & 0xFF);
                in.pc = (uint16)(ret & 0xFFFF);
                edge_expect = ((uint32_t)in.k << 16) | in.pc;
                /* Resume-task mode: a successful bounce is forward progress
                 * (incl. a bounced yield that just slept a frame on its fiber);
                 * the cap should only catch interp-side wedges, not bound the
                 * resumed task's lifetime. */
                if (reset_cap_on_bounce) steps = 0;
            } else {
                /* No compiled variant for the live (m,x) → keep interpreting
                 * into the target (coverage-gap path). Recorded independent
                 * of bounce POLICY (a bounce-off harvest soak must still see
                 * gaps) but only for genuine gaps — never for targets that
                 * have a body and merely weren't bounced. */
                if (!has_body)
                    tier2_record(pc_before, target, tier2_entry_mx(cpu),
                                 TIER2_KIND_CALL_GAP, 2);
                if (_ibrw)
                    fprintf(stderr, "[ibr] call op=$%02X pc=$%06X -> $%06X "
                            "(interp into target) sp=$%04X\n",
                            op, (unsigned)pc_before, (unsigned)target, (unsigned)in.sp);
            }
            continue;
        }

        /* Host-invoked interrupt handlers (stop_on_rti) must NOT use the
         * RTS/RTL-past-s_enter watermark. Games commonly switch to a private
         * NMI/IRQ stack (TCS to a higher S) and JSR helpers there; the first
         * RTS on that stack would look like "returned past entry" and abort
         * the handler mid-flight — leaving re-entrancy guards stuck (Metal
         * Warriors: TSB $12=#$8000, never TRB) and DMA queues unserviced.
         * Interrupt runs exit only on the architectural RTI below. */
        if (is_ret && !yield_pc && !stop_on_rti) {
            if (_ibrw)
                fprintf(stderr, "[ibr] ret  op=$%02X pc=$%06X sp=$%04X "
                        "(s_enter=$%04X exit=%d)\n",
                        op, (unsigned)pc_before, (unsigned)in.sp,
                        (unsigned)s_enter, (int)((uint16_t)in.sp > s_enter));
            if (interp_frame_returned(in.sp, s_enter, stack_switched)) {
                /* The interpreted routine returned past its entry depth. */
                if (out_return_pc)
                    *out_return_pc = ((uint32_t)in.k << 16) | in.pc;
                sync_interp_to_cpu(&in, cpu);
                bridge_apu_flush(cpu);
                return 1;
            }
        }
    }

    /* Step cap hit — contained bail. Sync so observable state is consistent;
     * the caller treats a 0 return as "gap not cleanly resolved". */
    {
        static int s_cap_reports;
        if (s_cap_reports < 32) {
            const uint32_t last_pc = ((uint32_t)in.k << 16) | in.pc;
            s_cap_reports++;
            fprintf(stderr,
                    "[interp_cap] entry=$%06X last=$%06X op=$%02X "
                    "m=%u x=%u db=$%02X sp=$%04X a=$%04X flag=$%02X\n",
                    (unsigned)entry_pc24, (unsigned)last_pc,
                    bridge_bus_read(cpu, last_pc), in.mf, in.xf, in.db,
                    in.sp, in.a,
                    yield_pc ? bridge_bus_read(cpu, yield_flag_addr) : 0);
            fprintf(stderr,                    "[interp_cap] head:");
            for (int hi = 0; hi < 8 && hi < itn; hi++)
                fprintf(stderr, " $%06X/%02X", (unsigned)head[hi].pc,
                        head[hi].op);
            fputc('\n', stderr);
            /* The step ring holds only the spin by now; the folded edge
             * ring still holds the transfers that led into it. */
            fprintf(stderr, "[interp_cap] edges:");
            for (uint64_t ei = g_interp_edges_n > 8 ? g_interp_edges_n - 8 : 0;
                 ei < g_interp_edges_n; ei++) {
                const InterpEdge *e =
                    &g_interp_edges[ei & (INTERP_EDGE_RING_LEN - 1)];
                fprintf(stderr, " $%06X>$%06X(%s x%u)",
                        (unsigned)e->from_pc24, (unsigned)e->to_pc24,
                        interp_bridge_edge_kind_name(e->kind),
                        (unsigned)e->count);
            }
            fputc('\n', stderr);

        }
    }
idle_replay_step_cap:
    if (trace) {
        itrace_dump(entry_pc24, head, (int)(itn < 8 ? itn : 8), ring, itn);
        interp_bridge_dump_recent_edges(64, stderr);
        interp_bridge_dump_resume_ring(32, stderr);
    }
    /* Save the current PC so the frame driver can resume from where the
     * interpreter left off, rather than restarting at the RESET vector.
     * Without this, a step-cap bail during a vblank-poll or SPC-handshake
     * loop causes the game to re-enter boot code every frame, stalling
     * at $C8F425/$C085CD forever.
     *
     * CRITICAL: skip this for interrupt handlers (stop_on_rti). If an NMI
     * or IRQ handler hits the step cap mid-execution, saving its PC as the
     * resume point causes the main bridge to resume INSIDE the handler on
     * the next frame — creating an infinite loop of NMI→step-cap→NMI.
     * Interrupt handlers must complete (RTI) or be discarded entirely;
     * the caller (so_rtl.c) saves/restores the CPU stack to handle bail. */
    if (!stop_on_rti)
        lle_resume_set(((uint32_t)in.k << 16) | in.pc, INTERP_RESUME_SITE_STEP_CAP, in.sp);
    sync_interp_to_cpu(&in, cpu);
    bridge_apu_flush(cpu);
    /* Post-sync diagnostic: decode the instruction at step-cap PC */
    {
        static uint32_t s_last_diag_pc;
        uint32_t pc24 = ((uint32_t)in.k << 16) | in.pc;
        if (pc24 != s_last_diag_pc) {
            s_last_diag_pc = pc24;
            uint8_t op = bridge_bus_read(cpu, pc24);
            fprintf(stderr, "[diag] PC=$%06X op=$%02X m=%u x=%u db=$%02X a=$%04X x16=$%04X y16=$%04X sp=$%04X\n",
                    (unsigned)pc24, (unsigned)op, (unsigned)in.mf, (unsigned)in.xf,
                    (unsigned)in.db, (unsigned)in.a, (unsigned)in.x, (unsigned)in.y, (unsigned)in.sp);
            if (op == 0xCD) { /* CMP abs */
                uint8_t lo = bridge_bus_read(cpu, pc24 + 1);
                uint8_t hi8 = bridge_bus_read(cpu, pc24 + 2);
                uint16_t addr16 = (uint16_t)lo | ((uint16_t)hi8 << 8);
                uint8_t memval = cpu_read8(cpu, in.db, addr16);
                fprintf(stderr, "  -> CMP $%04X mem=$%02X\n",
                        (unsigned)addr16, (unsigned)memval);
            }
        }
    }
#ifdef SNESRECOMP_INTERP_PROFILE
    { extern uint64_t g_interp_total_steps;
      g_interp_total_steps += (uint64_t)(steps > 0 ? steps : 0); }
#endif
    return 0;
}

/* Whether the interpreter keeps its diagnostic rings (control-flow edge ring with its dedupe scan, the step ring) and
 * the handback counters, decided once per process: always in a debug-rings build (SNESRECOMP_TRACE, which owns the
 * forensic histories), and in a release build only when asked for: SNESRECOMP_HANDBACK_STATS=FILE (counters),
 * SNESRECOMP_INTERP_TRACE (bail dump), or SNESRECOMP_INTERP_RINGS=1 (rings and dump hooks). */
static int s_interp_diag = -1;
void interp_bridge_set_diagnostics(int on) { s_interp_diag = on ? 1 : 0; }
/* The user-facing switch (SNESRECOMP_CRASH_LOG=1, the command-line flag --crash-log, config [General] CrashLog = 1; the
 * host calls this once at startup): every history a halt/trap dump prints is recorded. Release builds default to off. */
void snesrecomp_crash_log_enable(void) {
    interp_bridge_set_diagnostics(1);
    superfx_set_trace(1);
}
/* Whether the interpreter's histories are being recorded (decided once, as for the loop variants). */
int interp_bridge_rings_enabled(void);
static int interp_diag_decided(void) {
    int v = s_interp_diag;
    if (v < 0) {
#if defined(SNESRECOMP_TRACE) && SNESRECOMP_TRACE
        v = 1;
#else
        const char *r = getenv("SNESRECOMP_INTERP_RINGS");
        const char *c = getenv("SNESRECOMP_CRASH_LOG");
        v = g_interp_hb_stats_on || getenv("SNESRECOMP_INTERP_TRACE") ||
            (r && r[0] && r[0] != '0') || (c && c[0] && c[0] != '0') ? 1 : 0;
#endif
        s_interp_diag = v;
    }
    return v;
}

static int _interp_run_core_impl(CpuState *cpu, uint32_t entry_pc24,
                                 uint16_t s_exit, uint32_t *out_landing,
                                 uint32_t *out_return_pc,
                                 uint32_t yield_pc, uint16_t yield_flag_addr,
                                 uint8_t yield_flag_value,
                                 int reset_cap_on_bounce,
                                 const uint32_t *stop_pcs, int n_stop,
                                 int stop_on_rti, RunRings *rings) {
#define INTERP_RUN_BODY(m) \
    _interp_run_core_body(cpu, entry_pc24, s_exit, out_landing, out_return_pc, yield_pc, yield_flag_addr, \
                          yield_flag_value, reset_cap_on_bounce, stop_pcs, n_stop, stop_on_rti, rings, (m))
#if SNESRECOMP_REVERSE_DEBUG
    if (g_rdb_attached) return INTERP_RUN_BODY(INTERP_MODE_DIAG | INTERP_MODE_RDB);
#endif
    if (interp_diag_decided()) return INTERP_RUN_BODY(INTERP_MODE_DIAG);
    return INTERP_RUN_BODY(0u);
#undef INTERP_RUN_BODY
}

/* A debugger attached while the interpreter may be mid-run: pull the deadline to now so a run that spans
 * slices unwinds at the next instruction edge, and the resumed run selects the debug loop. Only an armed
 * deadline is pulled (0 = none armed, the run ends on its own). Called from the debug server's network
 * thread: one aligned 64-bit store, and the hook only moves the deadline earlier. */
void interp_bridge_debugger_attached(void) {
#if SNESRECOMP_REVERSE_DEBUG
    g_rdb_attached = 1;
    const uint64_t dl = s_lle_master_deadline;
    const uint64_t now = g_cpu.master_cycles;
    if (dl && now < dl) s_lle_master_deadline = now ? now : 1;
    CPU_AOT_EDGE_RESET();
#endif
}

static int _interp_run_core(CpuState *cpu, uint32_t entry_pc24,
                                 uint16_t s_exit, uint32_t *out_landing,
                                 uint32_t *out_return_pc,
                                 uint32_t yield_pc, uint16_t yield_flag_addr,
                                 uint8_t yield_flag_value,
                                 int reset_cap_on_bounce,
                                 const uint32_t *stop_pcs, int n_stop,
                                 int stop_on_rti) {
    RunRings spill;   /* only a run nested deeper than the pool touches it */
    RunRings *rings;
    if (s_run_rings_depth < RUN_RINGS_POOL) {
        rings = &s_run_rings_pool[s_run_rings_depth];
    } else {
        memset(&spill, 0, sizeof spill);
        rings = &spill;
    }
    s_run_rings_depth++;
    const int r = _interp_run_core_impl(cpu, entry_pc24, s_exit, out_landing,
                                        out_return_pc, yield_pc, yield_flag_addr,
                                        yield_flag_value, reset_cap_on_bounce,
                                        stop_pcs, n_stop, stop_on_rti, rings);
    s_run_rings_depth--;
    return r;
}


/* ── interpreter attribution scope ────────────────────────────────────────
 *
 * Every bridge run pushes a synthesized name (interp@$XXXXXX, the entry PC)
 * onto the recomp call stack and installs it as g_last_recomp_func for the
 * run's duration. The debug server's write rings (VramTraceEntry.func/stack,
 * OamWriteEntry.func) copy those at write time, so without this an
 * interpreted write is attributed to the stale enclosing AOT frame — or, in
 * a whole-program-LLE port, to nothing at all. The entry PC is the useful
 * identity: it is the exact guest continuation being interpreted, which may
 * be inside a function. This scope is not a compiled return target. Nested
 * calls that bounce to compiled
 * bodies push their own names over this one, so only still-interpreted
 * depth stays attributed to the bridge entry.
 *
 * Names are interned in a fixed open-addressed table: RecompStackPush keeps
 * the pointer, not a copy, so it must outlive the run. On table overflow a
 * shared static name is returned rather than evicting — attribution degrades
 * to "some interpreted code", never to a dangling pointer.
 */
extern const char *g_last_recomp_func; /* common_cpu_infra.c */

#define INTERP_SCOPE_NAMES 4096u /* power of two; ~1400 tier sites seen in MMX */
static char s_interp_scope_names[INTERP_SCOPE_NAMES][20];
static uint32_t s_interp_scope_pc[INTERP_SCOPE_NAMES];
static uint8_t s_interp_scope_used[INTERP_SCOPE_NAMES];

static const char *interp_scope_name(uint32_t pc24) {
    pc24 &= 0xFFFFFFu;
    uint32_t h = (pc24 * 2654435761u) & (INTERP_SCOPE_NAMES - 1u);
    for (uint32_t probe = 0; probe < INTERP_SCOPE_NAMES; probe++) {
        uint32_t slot = (h + probe) & (INTERP_SCOPE_NAMES - 1u);
        if (!s_interp_scope_used[slot]) {
            s_interp_scope_used[slot] = 1;
            s_interp_scope_pc[slot] = pc24;
            snprintf(s_interp_scope_names[slot],
                     sizeof(s_interp_scope_names[slot]),
                     "interp@$%06X", (unsigned)pc24);
            return s_interp_scope_names[slot];
        }
        if (s_interp_scope_pc[slot] == pc24)
            return s_interp_scope_names[slot];
    }
    return "interp@(table full)";
}

/* Wrapper: mark the interp tier as APU-driving for the whole run (nesting-safe
 * save/restore) so rtl_accumulate_apu_catchup skips the per-touch synthetic
 * estimate — the core advances the SPC per opcode instead. */
static int interp_bridge_run_ex2(CpuState *cpu, uint32_t entry_pc24,
                                 uint16_t s_exit, uint32_t *out_landing,
                                 uint32_t *out_return_pc,
                                 uint32_t yield_pc, uint16_t yield_flag_addr,
                                 uint8_t yield_flag_value,
                                 int reset_cap_on_bounce,
                                 const uint32_t *stop_pcs, int n_stop,
                                 int stop_on_rti) {
    g_cpu_aot_master_credit_hook = bridge_aot_credit_master;
    g_cpu_aot_instruction_boundary_hook = bridge_aot_boundary_hook;
    bridge_aot_capture_install();
    CPU_AOT_EDGE_RESET();
    int _saved = g_interp_apu_driving;
#ifdef SNES_COSIM
    /* Shared APU clock: leave the flag clear so interpreted HW touches pace
     * the SPC through the same per-touch path compiled code uses. */
    if (!cosim_apu_shared_clock())
#endif
    g_interp_apu_driving = 1;
    if (yield_pc) s_lle_sched_depth++;
    const uint32_t _saved_sched_yield_pc    = s_sched_yield_pc;
    const uint16_t _saved_sched_flag_addr   = s_sched_yield_flag_addr;
    const uint8_t  _saved_sched_flag_value  = s_sched_yield_flag_value;
    if (yield_pc && yield_pc != 0xFFFFFFFEu) {
        s_sched_yield_pc         = yield_pc;
        s_sched_yield_flag_addr  = yield_flag_addr;
        s_sched_yield_flag_value = yield_flag_value;
    }
    const uint16_t _saved_owner_exit_s = s_interp_owner_exit_s;
    const int _saved_owner_exit_valid = s_interp_owner_exit_valid;
    const int _saved_owner_is_scheduler = s_interp_owner_is_scheduler;
    s_interp_owner_exit_s = s_exit;
    s_interp_owner_exit_valid = 1;
    s_interp_owner_is_scheduler = yield_pc != 0;
    s_interp_bridge_depth++;
    /* Attribution scope (see interp_scope_name above). Saved/restored rather
     * than assumed clean: a bounce chain re-enters this wrapper with an AOT
     * name installed, and that name must come back on our exit. */
    const char *_saved_func = g_last_recomp_func;
    const char *_scope_name = interp_scope_name(entry_pc24);
    g_last_recomp_func = _scope_name;
    RecompStackPushInterpreter(_scope_name);
    int _r = _interp_run_core(cpu, entry_pc24, s_exit, out_landing,
                              out_return_pc, yield_pc,
                              yield_flag_addr, yield_flag_value,
                              reset_cap_on_bounce, stop_pcs, n_stop,
                              stop_on_rti);
    g_interp_wlog_pc24 = 0;  /* control returns to compiled code */
    RecompStackPop();
    g_last_recomp_func = _saved_func;
    s_interp_bridge_depth--;
    s_interp_owner_exit_s = _saved_owner_exit_s;
    s_interp_owner_exit_valid = _saved_owner_exit_valid;
    s_interp_owner_is_scheduler = _saved_owner_is_scheduler;
    s_sched_yield_pc         = _saved_sched_yield_pc;
    s_sched_yield_flag_addr  = _saved_sched_flag_addr;
    s_sched_yield_flag_value = _saved_sched_flag_value;
    if (yield_pc) {
        s_lle_sched_depth--;
        /* A pending yield unwind must have been consumed by this frame's
         * bounce site; anything still armed here would mis-fire on a later
         * unrelated non-NORMAL return. Contained: clear + log. */
        if (s_lle_unwind_active) {
            s_lle_unwind_active = 0;
            s_lle_unwind_owner_depth = 0;
            s_lle_unwind_is_deadline = 0;
            s_lle_next_unwind_is_deadline = 0;
            fprintf(stderr, "[interp_bridge] stale LLE yield unwind cleared "
                    "at scheduler exit (pc=$%06X)\n",
                    (unsigned)s_lle_unwind_pc24);
        }
    }
    g_interp_apu_driving = _saved;
    return _r;
}

/* Public entry: exit watermark = the current stack depth (the routine is
 * entered balanced at cpu->S). */
int interp_bridge_run(CpuState *cpu, uint32_t entry_pc24) {
    return interp_bridge_run_ex2(cpu, entry_pc24, cpu->S, NULL, NULL,
                                 0, 0, 0, 0, NULL, 0, 0);
}

/* Save-state task resume: interpret a suspended task from its recorded yield
 * return address (an arbitrary mid-function guest PC) with a caller-supplied
 * base-stack watermark. Calls bounce to compiled bodies via the paired ABI —
 * including the yield HLEs, which suspend the hosting fiber exactly like the
 * compiled path. Returns 1 when the task's top-level RTS unwinds past
 * task_base_s (task finished), 0 on a step-cap wedge bail. The cap resets on
 * every successful bounce, so it bounds interp-side wedges, not task life. */
int interp_bridge_resume_task(CpuState *cpu, uint32_t resume_pc24,
                              uint16_t task_base_s,
                              const uint32_t *stop_pcs, int n_stop) {
    return interp_bridge_run_ex2(cpu, resume_pc24, task_base_s, NULL, NULL,
                                 0, 0, 0, 1, stop_pcs, n_stop, 0);
}

/* Faithful LLE of an infinite cooperative-scheduler loop: run the real guest
 * scheduler under interp816 from entry_pc24, dispatching its tasks (which bounce
 * to compiled bodies via the paired ABI), and yield after one frame's slot walk
 * — when the loop reaches yield_pc (its vblank-wait spin) with the flag at
 * flag_addr cleared. Replaces a hand-written C scheduler HLE with the actual
 * ROM code. Returns 1 on clean yield, 0 on step-cap bail. */
int interp_bridge_run_scheduler(CpuState *cpu, uint32_t entry_pc24,
                                uint32_t yield_pc, uint16_t flag_addr) {
    return interp_bridge_run_loop(cpu, entry_pc24, yield_pc, flag_addr, 0);
}

int interp_bridge_run_loop(CpuState *cpu, uint32_t entry_pc24,
                           uint32_t yield_pc, uint16_t flag_addr,
                           uint8_t flag_value) {
    return interp_bridge_run_ex2(cpu, entry_pc24, cpu->S, NULL, NULL, yield_pc,
                                 flag_addr, flag_value, 0, NULL, 0, 0);
}

#ifdef SNESRECOMP_INTERP_PROFILE
extern uint64_t bridgeq_prof_calls;
extern double bridgeq_prof_ms;
#endif
int interp_bridge_run_until_quiescent(CpuState *cpu, uint32_t entry_pc24) {
#ifdef SNESRECOMP_INTERP_PROFILE
    { clock_t _t0 = clock();
      bridgeq_prof_calls++;
      int _r = interp_bridge_run_ex2(cpu, entry_pc24, cpu->S, NULL, NULL,
                                     0xFFFFFFFEu, 0, 0, 0, NULL, 0, 0);
      bridgeq_prof_ms += 1000.0 * ((double)(clock() - _t0)) / CLOCKS_PER_SEC;
      return _r; }
#endif
    return interp_bridge_run_ex2(cpu, entry_pc24, cpu->S, NULL, NULL,
                                 0xFFFFFFFEu, 0, 0, 0, NULL, 0, 0);
}

int interp_bridge_run_interrupt(CpuState *cpu, uint32_t entry_pc24) {
    /* Always-on per-frame tally. This is the single choke point every host
     * runs an architectural interrupt handler through, so counting here
     * cannot miss a delivery the way a per-host hook would. */
    ppudma_note_interrupt(g_snes && g_snes->inNmi);
    return interp_bridge_run_ex2(cpu, entry_pc24, cpu->S, NULL, NULL,
                                 0, 0, 0, 0, NULL, 0, 1);
}

/* The handler of an interrupt taken at an instruction edge of a compiled frame, run to its RTI inside that frame. The
 * frame sits in an auto-quiescent scheduler (depth > 0), whose deadline polls must not fire in the handler: the
 * host-delivered handler of the frame driver runs with no scheduler depth, and so does this one. */
int interp_bridge_run_interrupt_nested(CpuState *cpu, uint32_t entry_pc24) {
    const int depth = s_lle_sched_depth;
    s_lle_sched_depth = 0;
    const int r = interp_bridge_run_interrupt(cpu, entry_pc24);
    s_lle_sched_depth = depth;
    return r;
}

/* ── tier-down entry (called from generated indirect-dispatch defaults) ───── */

extern int snes_frame_counter;

static long s_tier_hits = 0;
long interp_tier_hit_count(void) { return s_tier_hits; }

/* Aggregate tier-2 coverage stats for the interp_stats TCP command. */
void interp_tier2_stats(int *sites, unsigned long long *clean,
                        unsigned long long *bail);

/* Count each coverage-gap tier-down. The value is exposed through structured
 * coverage manifests and tests; runtime execution does not print per-hit
 * diagnostics. */
static void interp_tier_note(uint32_t target_pc24) {
    (void)target_pc24;
    ++s_tier_hits;
#if SNESRECOMP_QA_STOP_ON_MISS
    fprintf(stderr, "[execution_mode] qa-stop: uncompiled target $%06X\n",
            (unsigned)target_pc24);
    exit(2);
#endif
}

/* Optional bounded coverage observations. Completion is evidence about this
 * invocation, never proof that an address is a function or safe to compile.
 * Counters are cumulative within an identity-bound capture session. */
typedef struct {
    uint32_t site_pc24;
    uint32_t target_pc24;
    uint8_t  mx;    /* ((m_flag&1)<<1)|(x_flag&1): 0=M0X0 1=M0X1 2=M1X0 3=M1X1 */
    uint8_t  kind;  /* TIER2_KIND_* */
    uint64_t clean_hits; /* completed bounded invocations only */
    uint64_t observed_hits, yielded_hits, pending_hits, sequence;
    unsigned journaled_outcomes;
    const char *fallback_reason;
    uint64_t bail_hits;
    int32_t  first_frame;
    int32_t  last_frame;
} Tier2CovSite;
static Tier2CovSite *g_tier2_cov;
static int          g_tier2_cov_count;
static int          g_tier2_cov_capacity;
static uint64_t     g_tier2_cov_overflow;
static uint64_t     g_tier2_journal_failures;
static uint32_t *g_tier2_lookup; /* 2x maximum tuple count, allocated only when enabled */
static void tier2_emit_row(FILE *f, const Tier2CovSite *s);
static void tier2_journal_row(Tier2CovSite *s);
static int tier2_outcome(int ok) {
    return (s_lle_unwind_active || s_lle_wai_yield) ? 3 : (ok ? 1 : 0);
}

void interp_tier2_stats(int *sites, unsigned long long *clean,
                        unsigned long long *bail) {
    unsigned long long c = 0, b = 0;
    for (int i = 0; i < g_tier2_cov_count; i++) {
        c += g_tier2_cov[i].clean_hits;
        b += g_tier2_cov[i].bail_hits;
    }
    if (sites) *sites = g_tier2_cov_count;
    if (clean) *clean = c;
    if (bail)  *bail  = b;
}

static const char *tier2_mx_str(uint8_t mx);
static const char *tier2_kind_str(uint8_t k);

/* ── RAM-resident routine discovery (static-coverage burn-down) ────────────
 * A tier-2 target in a RAM bank ($7E/$7F) is code the game built/copied into
 * RAM at runtime — it is not in ROM, so the static analyzer never sees it and
 * it can only run via the interpreter. We snapshot every such routine here so
 * an offline pass can declare it per-game and AOT-compile the *actual bytes*
 * (faithful literal recompilation of RAM code, guarded by a runtime byte-match;
 * NOT a semantic HLE reimplementation). Deduped by entry PC.
 *
 * Faithfulness gate: on the first sightings we re-hash the live bytes; any
 * change flags the routine `nondeterministic` — meaning a snapshot is NOT safe
 * to hardcode and it must stay on the interpreter. A deterministic routine
 * (e.g. SMW OAMResetRoutine, an unrolled OAM clear built from constants) is
 * safe to promote. Always-on and bounded; an overflow counter never lies. */
#define RAM_ROUTINE_MAX      64
#define RAM_ROUTINE_SNAP     512   /* bytes captured from the entry PC */
#define RAM_ROUTINE_VERIFY   64    /* first N sightings, then every 256 hits */
typedef struct {
    uint32_t entry_pc24;
    uint32_t first_caller;      /* site of the first dispatch we saw */
    uint8_t  mx;                /* entry (m,x) at first sighting */
    uint8_t  nondeterministic;  /* live bytes changed between sightings */
    uint16_t likely_len;        /* entry..first RTL/RTS/RTI (<=SNAP); 0 = none */
    uint32_t hash;              /* FNV-1a over [entry, likely_len) */
    uint64_t hits;
    int32_t  first_frame;
    uint8_t  snap[RAM_ROUTINE_SNAP];
} RamRoutine;
static RamRoutine g_ram_routines[RAM_ROUTINE_MAX];
static int        g_ram_routine_count;
static uint64_t   g_ram_routine_overflow;

static uint32_t ram_routine_hash(const uint8_t *b, uint32_t n) {
    uint32_t h = 2166136261u;
    for (uint32_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h;
}

/* Preserve the full bounded snapshot. Offline decoding, with its entry mode,
 * establishes extent; a return-shaped operand must never truncate code. */
static void ram_routine_snapshot(uint32_t entry, uint8_t *snap,
                                 uint16_t *likely_len) {
    extern CpuState g_cpu;
    uint8_t  bank = (uint8_t)((entry >> 16) & 0xFF);
    uint16_t addr = (uint16_t)(entry & 0xFFFF);
    uint16_t term = 0; /* extent deliberately unknown until decoded offline */
    for (uint32_t i = 0; i < RAM_ROUTINE_SNAP; i++) {
        uint8_t v = cpu_read8(&g_cpu, bank, (uint16_t)(addr + i));
        snap[i] = v;
        /* Return opcode bytes in operands are not instruction boundaries. */
    }
    *likely_len = term;
}

/* Record a RAM-bank dispatch target. No-op for ROM targets. Called from the
 * tier-2 recorder chokepoint so it dedups with the gap table. */
static void ram_routine_note(uint32_t target, uint32_t site, uint8_t mx) {
    extern int snes_frame_counter;
    uint8_t bank = (uint8_t)(target >> 16);
    /* A numeric target above $7E:0000 is not necessarily RAM: SA-1 LoROM
     * maps ordinary cartridge ROM into $C0-$FF. Only the dedicated $7E/$7F
     * WRAM banks satisfy this recorder's contract. */
    if (bank != 0x7E && bank != 0x7F) return;
    int i;
    for (i = 0; i < g_ram_routine_count; i++)
        if (g_ram_routines[i].entry_pc24 == target && g_ram_routines[i].mx == mx) break;
    if (i == g_ram_routine_count) {
        if (i >= RAM_ROUTINE_MAX) { g_ram_routine_overflow++; return; }
        g_ram_routine_count++;
        RamRoutine *r = &g_ram_routines[i];
        r->entry_pc24       = target;
        r->first_caller     = site;
        r->mx               = mx;
        r->nondeterministic = 0;
        r->hits             = 0;
        r->first_frame      = snes_frame_counter;
        ram_routine_snapshot(target, r->snap, &r->likely_len);
        r->hash = ram_routine_hash(r->snap,
                    r->likely_len ? r->likely_len : RAM_ROUTINE_SNAP);
    } else {
        RamRoutine *r = &g_ram_routines[i];
        /* Bounded determinism re-check: enough to catch a routine that varies,
         * without re-hashing 512 bytes on every hit of a hot path. */
        if (!r->nondeterministic && (r->hits < RAM_ROUTINE_VERIFY || !(r->hits & 255u))) {
            uint8_t  cur[RAM_ROUTINE_SNAP];
            uint16_t ll;
            ram_routine_snapshot(target, cur, &ll);
            uint32_t h = ram_routine_hash(cur, ll ? ll : RAM_ROUTINE_SNAP);
            if (h != r->hash || ll != r->likely_len) r->nondeterministic = 1;
        }
    }
    g_ram_routines[i].hits++;
}

extern const char *rtl_game_title(void);

/* Find or add a tuple and journal its first sighting. outcome is -1 when the
 * target has not run yet, 0 for a contained bail, and 1 for a clean return. */
static int tier2_discover(uint32_t site, uint32_t target, uint8_t mx,
                          uint8_t kind, int outcome) {
    if (!tier2_capture_enabled()) return -1;
    /* Preserve guest addresses. Mapper-aware aliases are an offline view. */
    if (!g_tier2_lookup) {
        g_tier2_lookup = (uint32_t *)calloc(131072, sizeof(uint32_t));
        if (!g_tier2_lookup) { g_tier2_cov_overflow++; return -1; }
    }
    uint32_t h = (site ^ (target * 2654435761u) ^
                  ((uint32_t)mx << 8) ^ kind) & 131071u;
    int i;
    for (;;) {
        if (!g_tier2_lookup[h]) { i = g_tier2_cov_count; break; }
        i = (int)g_tier2_lookup[h] - 1;
        if (g_tier2_cov[i].site_pc24 == site &&
            g_tier2_cov[i].target_pc24 == target &&
            g_tier2_cov[i].mx == mx && g_tier2_cov[i].kind == kind) break;
        h = (h + 1) & 131071u;
    }
    {
        if (i == g_tier2_cov_count) {
            if (i == g_tier2_cov_capacity) {
                if (g_tier2_cov_capacity >= 65536) { g_tier2_cov_overflow++; return -1; }
                int next = g_tier2_cov_capacity ? g_tier2_cov_capacity * 2 : 256;
                Tier2CovSite *grown = (Tier2CovSite *)realloc(
                    g_tier2_cov, (size_t)next * sizeof(*g_tier2_cov));
                if (!grown) { g_tier2_cov_overflow++; return -1; }
                g_tier2_cov = grown;
                g_tier2_cov_capacity = next;
            }
            g_tier2_cov_count++;
            memset(&g_tier2_cov[i], 0, sizeof g_tier2_cov[i]);
            g_tier2_cov[i].site_pc24   = site;
            g_tier2_cov[i].target_pc24 = target;
            g_tier2_cov[i].mx          = mx;
            g_tier2_cov[i].kind        = kind;
            g_tier2_cov[i].fallback_reason = tier2_capture_entry_reason(target, mx);
            g_tier2_cov[i].clean_hits  = 0;
            g_tier2_cov[i].bail_hits   = 0;
            g_tier2_cov[i].first_frame = snes_frame_counter;
            g_tier2_cov[i].last_frame  = snes_frame_counter;

        }
        g_tier2_lookup[h] = (uint32_t)(i + 1);
    }
    if (outcome < 0) {
        g_tier2_cov[i].pending_hits++;
        g_tier2_cov[i].sequence = tier2_capture_next_sequence();
        if (!(g_tier2_cov[i].journaled_outcomes & 1u)) {
            g_tier2_cov[i].journaled_outcomes |= 1u;
            tier2_journal_row(&g_tier2_cov[i]);
        }
    }
    return i;
}

/* Gap tuples remain in a growable structured set for manifest consumers. The
 * first sighting is buffered before target execution. Periodic flush bounds
 * crash loss without putting file I/O on every transfer. */
static void tier2_record(uint32_t site, uint32_t target, uint8_t mx,
                         uint8_t kind, int clean) {
    int i = tier2_discover(site, target, mx, kind, clean ? 1 : 0);
    if (i < 0) return;
    Tier2CovSite *row = &g_tier2_cov[i];
    if (clean == 2) row->observed_hits++;
    else {
        if (row->pending_hits) row->pending_hits--;
        if (clean == 3) row->yielded_hits++;
        else if (clean) row->clean_hits++;
        else row->bail_hits++;
    }
    row->sequence = tier2_capture_next_sequence();
    g_tier2_cov[i].last_frame = snes_frame_counter;
    /* RAM-bank targets are runtime-built code the static pass can't see; snapshot
     * them for the offline AOT-declaration pass. No-op for ROM targets. */
    ram_routine_note(target, site, mx);
    unsigned flag = 1u << (clean + 1);
    if (!(row->journaled_outcomes & flag)) {
        row->journaled_outcomes |= flag;
        tier2_journal_row(row);
    }
}

#ifdef SNESRECOMP_TIER2_TEST
void Tier2CoverageTestRecord(uint32_t site, uint32_t target, uint8_t mx,
                             uint8_t kind, int clean) {
    tier2_record(site, target, mx, kind, clean);
}
#endif

static uint8_t tier2_entry_mx(const CpuState *cpu) {
    return (uint8_t)(((cpu->emulation & 1) << 2) | ((cpu->m_flag & 1) << 1) | (cpu->x_flag & 1));
}

static int interp_run_propagated_return(int result, RecompReturn *out) {
    if (result <= 1) return 0;
    if (out) *out = (RecompReturn)(result - 2);
    return 1;
}

RecompReturn interp_tier_dispatch(CpuState *cpu, uint32_t target_pc24) {
    interp_tier_note(target_pc24);
    const uint8_t mx = tier2_entry_mx(cpu);
    tier2_discover(target_pc24 & 0xFFFFFF, target_pc24 & 0xFFFFFF, mx,
                   TIER2_KIND_DISPATCH, -1);
    /* Interpret the routine the static pass couldn't resolve. It shares cpu's
     * stack, so its RTS/RTL pops the inherited caller frame and the bridge
     * exits past entry; control then unwinds to the dispatcher's caller, same
     * as an AOT tail-dispatch would. (Bail -> still NORMAL: contained, the
     * caller continues; a wedged gap is a bug to surface, not to hang on.) */
    int ok = interp_bridge_run(cpu, target_pc24 & 0xFFFFFF);
    /* No site PC at this absolute-indirect default entry; record site==target
     * so the worklist still names the discovered entry. */
    tier2_record(target_pc24 & 0xFFFFFF, target_pc24 & 0xFFFFFF, mx,
                 TIER2_KIND_DISPATCH, tier2_outcome(ok));
    if (s_lle_unwind_active)   /* yield unwound through this nested frame */
        return (RecompReturn)RECOMP_RETURN_LLE_UNWIND_BASE;
    RecompReturn propagated;
    if (interp_run_propagated_return(ok, &propagated))
        return propagated;
    return RECOMP_RETURN_NORMAL;
}

RecompReturn interp_tier_dispatch_interrupt(CpuState *cpu,
                                            uint32_t target_pc24) {
    cpu_interrupt_context_enter();
    interp_tier_note(target_pc24);
    const uint8_t mx = tier2_entry_mx(cpu);
    tier2_discover(target_pc24 & 0xFFFFFF, target_pc24 & 0xFFFFFF, mx,
                   TIER2_KIND_DISPATCH, -1);
    int ok = interp_bridge_run_ex2(
        cpu, target_pc24 & 0xFFFFFF, cpu->S, NULL, NULL,
        0, 0, 0, 0, NULL, 0, 1);
    tier2_record(target_pc24 & 0xFFFFFF, target_pc24 & 0xFFFFFF, mx,
                 TIER2_KIND_DISPATCH, tier2_outcome(ok));
    RecompReturn result = s_lle_unwind_active
        ? (RecompReturn)RECOMP_RETURN_LLE_UNWIND_BASE
        : RECOMP_RETURN_NORMAL;
    (void)interp_run_propagated_return(ok, &result);
    cpu_interrupt_context_leave();
    return result;
}

RecompReturn interp_tier_dispatch_tail(CpuState *cpu, uint32_t target_pc24,
                                       uint32_t site_pc24, uint16_t entry_s,
                                       uint8_t hrv) {
    return interp_tier_dispatch_tail_ex(cpu, target_pc24, site_pc24,
                                       entry_s, hrv, false);
}

RecompReturn interp_tier_dispatch_tail_ex(CpuState *cpu, uint32_t target_pc24,
    uint32_t site_pc24, uint16_t entry_s, uint8_t hrv, bool from_indirect) {
    /* This tail transfer abandons every compiled guest frame beneath the AOT
     * root that the active interpreter bounced into.  Starting a new nested
     * interpreter here leaves those host frames live; if the guest continuation
     * loops back through another compiled call (DKC2's sprite dispatcher is one
     * example), each iteration recursively nests another AOT/LLE pair until the
     * host stack overflows.  Use the existing arbitrary-depth control-transfer
     * sentinel to unwind to the owning interpreter and resume there at the tail
     * target.  The guest S/register state is untouched, and ordinary top-level
     * AOT tail fallbacks retain the balanced nested-interpreter path below. */
    aot_resume_note_handback(target_pc24, site_pc24);
    if (s_interp_bounce_owner_depth > 0) {
        if (g_interp_hb_stats_on) interp_hb_stats_tail(site_pc24, target_pc24);
        aot_resume_capture_tail(cpu, target_pc24, entry_s, hrv);
        return interp_bridge_lle_yield_unwind(cpu, target_pc24);
    }
    /* A subroutine called inside NMI/IRQ still returns with RTS/RTL. Let an
     * owning interpreter resume first; a nested interrupt interpreter would
     * consume its continuation and RTI before returning to a live AOT caller.
     * Only a tail with no paired subroutine return frame is an interrupt root. */
    if (cpu_interrupt_context_active() && hrv == 0)
        return interp_tier_dispatch_interrupt(cpu, target_pc24);
    return interp_tier_dispatch_balanced(cpu, target_pc24, site_pc24,
                                            entry_s, hrv, from_indirect);
}

/* Single-step in place (SNESRECOMP_HANDBACK_INPLACE=1, default off). Region-
 * paced code reaches a data instruction it cannot run (an MMIO access, found
 * by a dynamic guard) and used to hand it back: unwind to the owning
 * interpreter, run it, then keep the rest of the routine interpreted. Here the
 * one instruction runs on the interpreter's own bus code and the compiled
 * frame goes on at the next instruction. Everything the interpreter's step
 * does around the opcode is repeated (PC hook, bus timing window, cycle and
 * master charge, DRAM refresh, APU batch, coprocessor sync); what it checks
 * between instructions (deadline, IRQ) the next compiled block checks at the
 * same clock. A caller state the interpreter would treat specially is refused
 * (return 0) and handed back as before. */
static int s_inplace_mode = -1;
#define INPLACE_RING 4
static struct { uint32_t pc; uint64_t epoch; } s_inplace_ring[INPLACE_RING];
static unsigned s_inplace_ring_n;

int interp_bridge_step_in_place(CpuState *cpu, uint32_t pc24, unsigned len) {
    if (s_inplace_mode <= 0) {
        if (s_inplace_mode < 0) {
            const char *e = getenv("SNESRECOMP_HANDBACK_INPLACE");
            s_inplace_mode = (e && e[0] && e[0] != '0') ? 1 : 0;
        }
        if (!s_inplace_mode) return 0;
    }
    pc24 &= 0xFFFFFFu;
    /* Not under an owning interpreter (a nested balanced run), emulation mode,
     * or a cart whose coprocessor lines the compiled boundary does not poll. */
    if (s_interp_bounce_owner_depth <= 0 || cpu->emulation || !g_snes ||
        !aot_resume_on() || s_interp_running)
        return 0;
    /* SA-1 logs the S-CPU's cycles (noteCpuCycle), which this step does not:
     * refused. The GSU and Cx4 are synced by clock alone, as the interpreted
     * step does after the opcode (below); in place only while they are
     * stopped, so no IRQ they would raise goes unpolled between here and the
     * next boundary the owning interpreter would have polled it at. */
    if (g_snes->cart && g_snes->cart->logPublishes)
        return 0;
    if (g_snes->cart) cart_catch_up_coprocessors(g_snes->cart);   /* lazily synced */
    if (g_snes->cart && g_snes->cart->superfx &&
        superfx_quiet_until(g_snes->cart->superfx, cpu->master_cycles) <= cpu->master_cycles)
        return 0;
    if (g_snes->cart && g_snes->cart->cx4 &&
        cx4_quiet_until(g_snes->cart->cx4, cpu->master_cycles) <= cpu->master_cycles)
        return 0;
    static int wlog_on = -1;
    if (wlog_on < 0) wlog_on = getenv("SNESRECOMP_WLOG_STATE") != NULL;
    if (g_tier2_capture_active || wlog_on)
        return 0;
    const uint32_t key = pc24 & 0x7FFFFFu;
    /* Pre-opcode hooks and declared idle polls belong to the interpreter. */
    if (s_pre_opcode_hook_count > 0 &&
        (s_pre_opcode_hook_bits[(key & 0xFFFFu) >> 3] & (1u << (key & 7))))
        return 0;
    if (s_idle_poll_count && bridge_is_idle_poll(pc24))
        return 0;
    /* A read-only poll (the same few PCs, no write between): the interpreter
     * detects and replays those, so it keeps them. */
    for (unsigned i = 0; i < INPLACE_RING; i++)
        if (s_inplace_ring[i].pc == pc24 && s_inplace_ring[i].epoch == g_interp_bridge_write_epoch)
            return 0;
    s_inplace_ring[s_inplace_ring_n % INPLACE_RING].pc = pc24;
    s_inplace_ring[s_inplace_ring_n % INPLACE_RING].epoch = g_interp_bridge_write_epoch;
    s_inplace_ring_n++;

    Interp816 in;
    memset(&in, 0, sizeof in);
    in.mem = cpu;
    in.read = bridge_bus_read;
    in.write = bridge_bus_write;
    in.read_word = bridge_bus_read_word;
    in.write_word = bridge_bus_write_word;
    in.idle = bridge_idle;
    in.brkHookEnabled = true;
    sync_cpu_to_interp(cpu, &in);
    in.k = (uint8_t)(pc24 >> 16);
    in.pc = (uint16_t)pc24;
    g_snes_dma_edge_hook = bridge_dma_edge;
    g_snes_hdma_edge_hook = bridge_hdma_edge;

    snes_refresh_charge();
    s_interp_bus_master = 0;
    s_interp_bus_cycles = 0;
    s_interp_idle_master = 0;
    s_ncycles = 0;
    s_last_insn.valid = false;
    s_aot_insn.cpu = NULL; s_aot_insn.live = false; s_cio_last = false;
    s_interp_bus_timing_active = 1;
    s_interp_bus_cpu = cpu;
    s_sa1_log = 0;
    bridge_sa1_insn_begin(cpu->master_cycles);
    s_halt_n = 0;
    s_access_adr = 0;
    g_interp_wlog_pc24 = pc24;
    if (g_interp_bridge_pc_hook)
        g_interp_bridge_pc_hook(pc24, in.mf ? 1 : 0, in.xf ? 1 : 0);
    if (s_idle_poll_count) s_idle_poll_now = 0;
    /* The interpreter's own settings for the opcode (compiled code runs with
     * the per-touch APU catch-up on; the interpreter batches). */
    const int apu_drv = g_interp_apu_driving;
    g_interp_apu_driving = 1;
    if (cio_on()) bridge_cycle_resync(cpu);
    s_interp_running = &in;
    int cyc = interp816_runOpcode(&in);
    s_interp_running = NULL;
    s_interp_bus_timing_active = 0;
    if (cyc <= 0) cyc = 1;
    {
        const unsigned internal = (unsigned)cyc > s_interp_bus_cycles
                                ? (unsigned)cyc - s_interp_bus_cycles : 0;
        const uint64_t master = s_interp_bus_master + (uint64_t)internal * 6u;
        s_last_insn.valid = s_ncycles && s_ncycles <= kBridgeCycleMax &&
            s_cycles[s_ncycles - 1].end == master;
        if (s_last_insn.valid) {
            s_last_insn.start = cpu->master_cycles;
            s_last_insn.next_pc = ((uint32_t)in.k << 16) | in.pc;
            s_last_insn.n = s_ncycles;
            memcpy(s_last_insn.cycles, s_cycles, s_ncycles * sizeof *s_cycles);
        }
        g_interp_bridge_steps++;
        cpu->cycles += (uint64_t)cyc;
        s_cyc_ref = cpu->cycles; s_cyc_ref_set = 1;
        interp816_account(INTERP816_DOMAIN_SCPU, (uint64_t)cyc);
        cpu_clock_charge(cpu, master);
        snes_refresh_charge();
        snes_sync_master_clock(g_snes, cpu->master_cycles);
        if (g_snes->cart)
            cart_sync_coprocessors(g_snes->cart, cpu->master_cycles);
        if (rtl_apu_extended_frame_timing() ||
            !interp_bridge_use_absolute_apu_timeline(
                rtl_apu_frame_timeline_active(), cart_has_sa1(g_snes->cart), false)) {
            s_apu_pending_master += master;
            if (s_apu_pending_master >= bridge_bounce_flush_thresh()) bridge_apu_flush(cpu);
        }
    }
    g_interp_apu_driving = apu_drv;
    sync_interp_to_cpu(&in, cpu);
    if (g_interp_hb_stats_on) interp_hb_stats_inplace();
    if (in.k != (uint8_t)(pc24 >> 16) || in.pc != (uint16_t)(pc24 + len) ||
        in.waiting || cpu->emulation) {
        fprintf(stderr, "[inplace] $%06X left the straight line (pc=%02X:%04X len=%u)\n",
                (unsigned)pc24, in.k, in.pc, len);
        abort();
    }
    return 1;
}

/* ---- Compiled I/O (architecture Rule 3: compiled code does its own I/O) ----
 * A region-paced data instruction whose effective address falls in the register window ($2000-$5FFF of a system bank) used to
 * unwind to the interpreter (the guard in recompiler/v2/region_pacing.py mmio_guard). With interp_bridge_io_ok true the
 * compiled instruction makes the access itself, through the very functions the interpreter's bus uses (bridge_bus_read/
 * bridge_bus_write and their word forms, so the same APU flush, epochs, claimed 16-bit accesses and cpu_read8/cpu_write8
 * underneath), and at the access's own time: the clock stays at the instruction's START while it runs (the interpreter charges
 * it after the opcode), the bus-cycle counters hold the fetch cycles and the earlier accesses (bridge_timing_bus), so
 * interp_bridge_access_lead gives the device the same lead as for an interpreted instruction. The instruction's whole charge
 * (fetches, accesses, internal cycles, dynamic extras) is paid once at its end (interp_bridge_io_end). SNESRECOMP_COMPILED_IO=0
 * restores the handback for every class.
 * What stays with the interpreter (interp_bridge_io_ok false): registers whose side effects need the interpreter's cycle
 * numbering or edge info ($4202-$4206 and $4214-$4217 multiply/divide unit, $420B/$420C/$420D DMA/HDMA start and memory speed),
 * every register outside the allowed list (coprocessor windows), a multiply/divide in flight, emulation mode, and a word that
 * crosses a bank or page edge. */
static int s_cio_mode = -1;
static struct {
    uint64_t extra, internal;
    uint64_t idx0, cyc0;   /* the unit's cycle index and cpu->cycles where the instruction began */
    int apu_driving;
} s_cio;

static int cio_on(void) {
    if (s_cio_mode < 0) {
        const char *e = getenv("SNESRECOMP_COMPILED_IO");
        s_cio_mode = !(e && e[0] == '0');
    }
    return s_cio_mode;
}

/* kind: 0 read, 1 write, 2 read-modify-write. The register classes compiled code runs itself, one class per step of the job. */
static int cio_reg_ok(uint16_t a, int kind) {
    if (a >= 0x2100 && a < 0x2140) return 1;                    /* the PPU registers */
    if (a >= 0x2140 && a < 0x2180) return 1;                    /* the APU ports (and their mirrors) */
    if (a >= 0x2180 && a < 0x2200) return 1;                    /* the WRAM port and open bus */
    if (a == 0x4016 || a == 0x4017) return 1;                   /* joypads */
    if (a == 0x4200 || a == 0x4201) return 1;                   /* NMITIMEN, WRIO */
    if (a >= 0x4207 && a <= 0x420A) return 1;                   /* H/V timers */
    if (a >= 0x4210 && a <= 0x4213) return kind == 0;           /* RDNMI, TIMEUP, HVBJOY, RDIO */
    if (a >= 0x4218 && a <= 0x421F) return kind == 0;           /* auto-joypad results */
    if (a >= 0x4300 && a < 0x4380) return 1;                    /* DMA channel registers */
    if (a >= 0x4202 && a <= 0x4206) return kind == 1;           /* multiplicand/multiplier/dividend/divisor: the unit starts in the write (numbered from cpu->cycles) */
    if (a >= 0x4214 && a <= 0x4217) return kind == 0;           /* quotient/product: read at its cycle number */
    if (a >= 0x420B && a <= 0x420D) return 1;                   /* DMA and HDMA enable, memory speed (the DMA edge comes from the access's position) */
    if (a >= 0x4800 && a <= 0x4807) return 1;                   /* S-DD1 registers (the cart's own register file; its DMA hook runs inside the $420B write) */
    if (a >= 0x2200 && a < 0x2400) return 1;                    /* SA-1 registers, S-CPU side */
    if (a >= 0x3000 && a < 0x3800) return 1;                    /* SA-1 I-RAM, Super FX registers and RAM: the cart's own register file and RAM (its sync points are the interpreter's) */
    return 0;
}

int interp_bridge_io_ok(CpuState *cpu, uint32_t ea, uint8_t bank, unsigned width, unsigned kind) {
    if (!cio_on() || !g_snes || cpu->emulation || s_interp_running || s_interp_bus_timing_active) return 0;
    if ((uint8_t)(ea >> 16) != bank || (bank & 0x7Fu) >= 0x40u) return 0;
    if (width > 1 && (ea & 0xFFFFu) == 0xFFFFu) return 0;
    for (unsigned i = 0; i < width; i++) {
        const uint16_t a = (uint16_t)(ea + i);
        if (a >= 0x2000 && a < 0x6000 && !cio_reg_ok(a, (int)kind)) return 0;
    }
    return 1;
}

/* At the instruction's start, before its begin hook: what the interpreter's step does first (the refresh stall owed). */
void interp_bridge_io_begin(CpuState *cpu) {
    bridge_cycle_resync(cpu);
    s_cio.idx0 = s_cpu_cycle_index; s_cio.cyc0 = cpu->cycles;
    snes_refresh_charge();
}
/* After the begin hook (and the instruction's publish, which needs the cart's log hooks as the compiled path has them): the
 * interpreter's own bus-timing window with the fetch cycles in it (the leads count bus cycles only), and the static charge noted
 * as the paced code notes it (fetches plus internal cycles) but paid at the end. */
void interp_bridge_io_precharge(CpuState *cpu, uint32_t pc24, unsigned len, uint64_t internal_clocks) {
    s_cio_next_pc = (pc24 & 0xFF0000u) | ((pc24 + len) & 0xFFFFu);
    s_cio_quiet = 1;   /* the instruction's own entry is the compiled publish, not the interpreter's per-cycle log; the log stays on for the halts, the refresh and the cart's sync floor */
    s_cio.apu_driving = g_interp_apu_driving; g_interp_apu_driving = 1;
    s_cio.extra = 0; s_cio.internal = internal_clocks;
    s_interp_bus_master = 0; s_interp_bus_cycles = 0; s_interp_idle_master = 0; s_ncycles = 0;
    s_interp_bus_cpu = cpu;
    s_access_adr = 0;
    s_interp_bus_timing_active = 1;
    for (unsigned i = 0; i < len; i++)
        bridge_timing_bus((pc24 & 0xFF0000u) | ((pc24 + i) & 0xFFFFu), true);
    if (__builtin_expect(g_cpu_aot_note_hook != NULL, 0))
        g_cpu_aot_note_hook(cpu, CPU_AOT_NOTE_CHARGE, 0, (uint16_t)(s_interp_bus_master + internal_clocks));
}
void interp_bridge_io_extra(CpuState *cpu, uint64_t clocks) {
    if (__builtin_expect(g_cpu_aot_note_hook != NULL, 0))
        g_cpu_aot_note_hook(cpu, CPU_AOT_NOTE_CHARGE, 0, (uint16_t)clocks);
    s_cio.extra += clocks;
}
uint8_t interp_bridge_io_read8(CpuState *cpu, uint8_t bank, uint16_t addr) {
    s_interp_idle_master = (uint32_t)(s_cio.internal + s_cio.extra);   /* the internal cycles all precede the write the DMA edge is placed from */
    cio_number_access(cpu, 1u);
    if (__builtin_expect(g_cpu_aot_note_hook != NULL, 0)) g_cpu_aot_note_hook(cpu, CPU_AOT_NOTE_R8, bank, addr);
    return bridge_bus_read(cpu, ((uint32_t)bank << 16) | addr);
}
uint16_t interp_bridge_io_read16(CpuState *cpu, uint8_t bank, uint16_t addr) {
    s_interp_idle_master = (uint32_t)(s_cio.internal + s_cio.extra);   /* the internal cycles all precede the write the DMA edge is placed from */
    cio_number_access(cpu, 2u);
    if (__builtin_expect(g_cpu_aot_note_hook != NULL, 0)) g_cpu_aot_note_hook(cpu, CPU_AOT_NOTE_R16, bank, addr);
    const uint32_t lo = ((uint32_t)bank << 16) | addr, hi = lo + 1u;
    uint16_t v;
    if (bridge_bus_read_word(cpu, lo, hi, &v)) return v;
    const uint8_t l = bridge_bus_read(cpu, lo);
    return (uint16_t)(l | ((uint16_t)bridge_bus_read(cpu, hi) << 8));
}
void interp_bridge_io_write8(CpuState *cpu, uint8_t bank, uint16_t addr, uint8_t v) {
    s_interp_idle_master = (uint32_t)(s_cio.internal + s_cio.extra);   /* the internal cycles all precede the write the DMA edge is placed from */
    cio_number_access(cpu, 1u);
    if (__builtin_expect(g_cpu_aot_note_hook != NULL, 0)) g_cpu_aot_note_hook(cpu, CPU_AOT_NOTE_W8, bank, addr);
    bridge_bus_write(cpu, ((uint32_t)bank << 16) | addr, v);
}
/* `reversed`: a read-modify-write's write-back (high byte first when the pair is not claimed as one word). */
void interp_bridge_io_write16(CpuState *cpu, uint8_t bank, uint16_t addr, uint16_t v, unsigned reversed) {
    s_interp_idle_master = (uint32_t)(s_cio.internal + s_cio.extra);   /* the internal cycles all precede the write the DMA edge is placed from */
    cio_number_access(cpu, 2u);
    if (__builtin_expect(g_cpu_aot_note_hook != NULL, 0)) g_cpu_aot_note_hook(cpu, CPU_AOT_NOTE_W16, bank, addr);
    const uint32_t lo = ((uint32_t)bank << 16) | addr, hi = lo + 1u;
    if (bridge_bus_write_word(cpu, lo, hi, v, reversed != 0)) return;
    if (reversed) { bridge_bus_write(cpu, hi, (uint8_t)(v >> 8)); bridge_bus_write(cpu, lo, (uint8_t)v); }
    else { bridge_bus_write(cpu, lo, (uint8_t)v); bridge_bus_write(cpu, hi, (uint8_t)(v >> 8)); }
}
/* The access's cycle number from the compiled instruction's own count: the data access is the instruction's last bus cycle(s)
 * (a load, store or compare; a read-modify-write is kept from the unit), so the cycles before it are the instruction's cpu->cycles
 * so far less its own bytes. */
static void cio_number_access(const CpuState *cpu, unsigned nbytes) {
    const uint64_t so_far = cpu->cycles - s_cio.cyc0;
    s_cpu_cycle_index = s_cio.idx0 + (so_far > nbytes ? so_far - nbytes : 0);
}
/* The instruction ends: pay its whole charge at once, as the paced path's pieces add up to. */
void interp_bridge_io_end(CpuState *cpu) {
    s_interp_bus_timing_active = 0;
    s_access_adr = 0;
    s_cio_quiet = 0;
    g_interp_apu_driving = s_cio.apu_driving;
    s_cpu_cycle_index = s_cio.idx0 + (cpu->cycles - s_cio.cyc0);   /* the instruction's cycles are in the index now */
    s_cyc_ref = cpu->cycles; s_cyc_ref_set = 1;
    const uint64_t total = s_interp_bus_master + s_cio.internal + s_cio.extra;
    s_last_insn.valid = s_ncycles && s_ncycles <= kBridgeCycleMax && s_cycles[s_ncycles - 1].end == total;
    if (s_last_insn.valid) {
        s_last_insn.start = cpu->master_cycles;
        s_last_insn.next_pc = s_cio_next_pc;
        s_last_insn.n = s_ncycles;
        memcpy(s_last_insn.cycles, s_cycles, s_ncycles * sizeof *s_cycles);
    }
    s_cio_last = !s_cio.internal && !s_cio.extra;   /* an instruction with internal cycles keeps the compiled replay: the interpreter lists them as cycles of their own */
    cpu_clock_charge(cpu, total);
    if (g_cpu_aot_master_credit_hook) g_cpu_aot_master_credit_hook(cpu, total);
}

/* Upgrade of an unresolved tail-dispatch site (one that would otherwise call
 * cpu_unresolved_abandon_balanced): run the target instead of dropping it. On
 * a clean return the routine's RTS/RTL has balanced the stack; on a bail fall
 * back to the stack-safe abandon so we are never worse than the drop path. */
RecompReturn interp_tier_dispatch_balanced(CpuState *cpu, uint32_t target_pc24,
    uint32_t site_pc24, uint16_t entry_s, uint8_t hrv, bool from_indirect) {
    if (hrv == HRV_OWNER_ROOT && s_interp_bounce_owner_depth > 0) {
        /* A root frame (compiled-top-level.md, D1) was entered mid-function by its owning interpreter and has no host
         * caller: a continuation it cannot run (a truncated tail) goes on in the owner at the target, never in a nested
         * interpreter whose RTS would return NORMAL to the owner as the frame's own return. */
        if (g_interp_hb_stats_on) interp_hb_stats_tail(site_pc24, target_pc24);
        aot_resume_capture_tail(cpu, target_pc24, entry_s, hrv);
        return interp_bridge_lle_yield_unwind(cpu, target_pc24);
    }
    if (g_interp_hb_stats_on) interp_hb_stats_balanced(target_pc24);
    interp_tier_note(target_pc24);
    const uint8_t mx = tier2_entry_mx(cpu);
    const uint8_t kind = from_indirect ? TIER2_KIND_INDIRECT_GOTO
                                      : TIER2_KIND_DISPATCH;
    /* Capture the live guest jump PC, not the canonical generated mirror. */
    if (from_indirect) site_pc24 = target_pc24;
    if (kind == TIER2_KIND_DISPATCH)
        tier2_discover(site_pc24 & 0xFFFFFF, target_pc24 & 0xFFFFFF, mx,
                       kind, -1);
    uint32_t landing = target_pc24 & 0xFFFFFF;
    /* Write-log scope: capture the interp's write sequence for a targeted node
     * so it can be first-divergence-diffed against the AOT body. Gated to the
     * function under investigation; a leaf runs exactly its own writes here. */
    static int wlog_target_init = 0;
    static uint32_t wlog_target_pc24 = 0xBB8CB5u;
    if (!wlog_target_init) {
        const char *wlog_target_env = getenv("SNESRECOMP_WLOG_INTERP_TARGET");
        if (wlog_target_env && *wlog_target_env)
            wlog_target_pc24 = (uint32_t)strtoul(
                wlog_target_env, NULL, 16) & 0xFFFFFFu;
        wlog_target_init = 1;
    }
    const int wlog_this = (
        (target_pc24 & 0xFFFFFFu) == wlog_target_pc24);
    if (wlog_this) wlog_scope_enter("interp:scoped_target");
    /* Unwind watermark is the enclosing function's entry_s (NOT the current S:
     * a PEA+JMP idiom may have pushed a return below entry). Exit when the
     * function RTS/RTLs past entry_s. */
    int ok = interp_bridge_run_ex2(cpu, target_pc24 & 0xFFFFFF, entry_s,
                                   &landing, NULL, 0, 0, 0, 0, NULL, 0, 0);
    if (wlog_this) wlog_scope_exit();
    /* For an indirect goto the recorded target is where the JMP actually
     * resolved (the dynamically computed entry); for a dispatch default the
     * passed target already IS the entry. */
    uint32_t rec_target = (kind == TIER2_KIND_INDIRECT_GOTO)
                          ? (landing & 0xFFFFFF) : (target_pc24 & 0xFFFFFF);
    tier2_record(site_pc24 & 0xFFFFFF, rec_target, mx, kind, tier2_outcome(ok));
    if (s_lle_unwind_active)   /* yield unwound through this nested frame */
        return (RecompReturn)RECOMP_RETURN_LLE_UNWIND_BASE;
    RecompReturn propagated;
    if (interp_run_propagated_return(ok, &propagated))
        return propagated;
    if (ok) {
        /* A shared suffix may perform a guest non-local return (for example,
         * PLA; PLA; RTS) after an AOT function tails into LLE past its static
         * ownership boundary.  The interpreter has then consumed not only
         * this function's return frame, but one or more compiled ancestors'
         * frames as well.  Resuming the immediate C caller would execute code
         * that the guest already returned past.
         *
         * The generated RTS path resolves the same condition from its
         * pre-RTS S.  A completed interpreter run exposes post-RTS S instead,
         * so use the post-return resolver to translate that architectural
         * stack position into the existing SKIP_N host-unwind contract.  A
         * normal tail return cannot match an ancestor's post-return S and
         * remains NORMAL. */
        const uint16_t expected_post_s = (uint16_t)(entry_s + hrv);
        if (cpu->S != expected_post_s) {
            int skip = cpu_resolve_post_return_skip(cpu->S);
            if (skip > 0)
                return (RecompReturn)skip;
        }
        return RECOMP_RETURN_NORMAL;
    }
    return cpu_unresolved_abandon_balanced(cpu, site_pc24, entry_s, hrv);
}

RecompReturn interp_tier_dispatch_popped_return(CpuState *cpu,
                                                uint32_t target_pc24,
                                                uint32_t site_pc24,
                                                uint16_t miss_restore_s) {
    target_pc24 &= 0xFFFFFFu;
    site_pc24 &= 0xFFFFFFu;
    interp_tier_note(target_pc24);
    const uint8_t mx = tier2_entry_mx(cpu);
    tier2_discover(site_pc24, target_pc24, mx, TIER2_KIND_DISPATCH, -1);

    /* cpu_dispatch_pc_from is entered after the previous compiled routine has
     * already popped the RTS/RTL that selected target_pc24.  The target thus
     * inherits the next guest return frame.  Starting from the current S and
     * stopping when its RTS/RTL moves above it exactly matches an hrv=0 AOT
     * tail dispatch; using the enclosing routine's entry_s would conflate two
     * distinct stack frames. */
    const uint16_t target_entry_s = cpu->S;
    uint32_t landing = target_pc24;
    int ok = interp_bridge_run_ex2(cpu, target_pc24, target_entry_s, &landing,
                                   NULL, 0, 0, 0, 0, NULL, 0, 0);
    tier2_record(site_pc24, target_pc24, mx, TIER2_KIND_DISPATCH, tier2_outcome(ok));
    if (s_lle_unwind_active)
        return (RecompReturn)RECOMP_RETURN_LLE_UNWIND_BASE;
    RecompReturn propagated;
    if (interp_run_propagated_return(ok, &propagated))
        return propagated;
    if (!ok)
        cpu->S = miss_restore_s;
    return RECOMP_RETURN_NORMAL;
}

RecompReturn interp_tier_dispatch_rewritten_return(CpuState *cpu,
                                                    uint32_t target_pc24,
                                                    uint32_t site_pc24) {
    target_pc24 &= 0xFFFFFFu;
    site_pc24 &= 0xFFFFFFu;

    /* A paired AOT body bounced from an LLE interpreter frame has no compiled
     * guest caller to skip.  If that body deliberately rewrites and pops its
     * return frame (inline arguments are the common case), hand the rewritten
     * continuation back to the already-active interpreter.  The existing LLE
     * unwind sentinel crosses any compiled frames nested inside the bounce;
     * the owning scheduler bridge consumes it and resumes byte interpretation
     * at target_pc24 with the post-return S/register state intact.
     *
     * Interpreting the continuation in a new nested tier frame would run until
     * the interpreted caller itself returned, then manufacture SKIP_N for a
     * host caller that does not exist.  In Super Metroid that abandoned the
     * live scheduler after SpawnHardcodedPlm skipped its four inline bytes and
     * immediately corrupted S.  This branch is context/ABI based, not tied to
     * that function or address. */
    if (interp_bridge_has_direct_paired_bounce()) {
        /* If S crossed above this interpreter's entry watermark, the rewrite
         * landed in a compiled ancestor. Let the nested tier below consume
         * that ancestor continuation and return the matching SKIP_N. */
        const int crossed_into_compiled_ancestor =
            s_interp_bounce_recomp_base > 0 &&
            interp_owner_crossed(cpu->S);
        if (!crossed_into_compiled_ancestor)
            return interp_bridge_lle_yield_unwind(cpu, target_pc24);
    }

    interp_tier_note(target_pc24);
    const uint8_t mx = tier2_entry_mx(cpu);
    tier2_discover(site_pc24, target_pc24, mx, TIER2_KIND_DISPATCH, -1);
    const uint16_t post_pop_s = cpu->S;
    uint32_t landing = target_pc24;
    int ok = interp_bridge_run_ex2(cpu, target_pc24, post_pop_s, &landing,
                                   NULL, 0, 0, 0, 0, NULL, 0, 0);
    tier2_record(site_pc24, target_pc24, mx, TIER2_KIND_DISPATCH, tier2_outcome(ok));
    if (s_lle_unwind_active)
        return (RecompReturn)RECOMP_RETURN_LLE_UNWIND_BASE;
    RecompReturn propagated;
    if (interp_run_propagated_return(ok, &propagated))
        return propagated;
    if (!ok) {
        cpu->S = post_pop_s;
        return RECOMP_RETURN_NORMAL;
    }

    /* Starting at an internal return PC means the interpreter ran inside the
     * paired host caller.  It exits only after an RTS/RTL moves S above the
     * entry watermark, so at least that immediate caller has already returned
     * in guest control flow.  Propagate SKIP_N instead of resuming its C body
     * and executing the epilogue twice.  The stack model normally identifies
     * the exact (possibly deeper) ancestor; SKIP_1 is the conservative minimum
     * for this dedicated rewritten-return path. */
    int skip = cpu_resolve_post_return_skip(cpu->S);
    if (skip < 1) skip = 1;
    return (RecompReturn)skip;
}

/* Interpreter-tier fallback for a runtime-pointer JSR (abs,X) call whose
 * loaded target has no AOT body for the live (m,x). cpu_dispatch_call_pc has
 * ALREADY pushed the 2-byte JSR return frame, so:
 *   - watermark = current S (post-push): the target's own RTS pops that
 *     frame and lifts S strictly above the watermark, exiting the bridge.
 *   - post_call = S + frame_size: balanced S after the frame is consumed.
 * On a normal clean return the target's RTS already left S == post_call. A
 * clean return past post_call is a guest non-local return (for example, a
 * 16-bit PLA followed by RTL consumes this JSR frame and an outer JSL frame);
 * translate that post-return S into the existing SKIP_N host-unwind contract.
 * On a bail (step cap) restore post_call ourselves so the unconsumed frame is
 * discarded and the caller still falls through balanced. Recorded in the
 * tier-2 gap manifest (kind=dispatch) for the worklist. */
RecompReturn interp_tier_run_call_frame(CpuState *cpu, uint32_t target_pc24,
                                        uint32_t source_pc24,
                                        uint8_t frame_size,
                                        uint32_t *return_pc24) {
    target_pc24 &= 0xFFFFFF;
    source_pc24 &= 0xFFFFFF;
    interp_tier_note(target_pc24);
    const uint8_t mx = tier2_entry_mx(cpu);
    tier2_discover(source_pc24, target_pc24, mx, TIER2_KIND_DISPATCH, -1);
    const uint16_t watermark = cpu->S;
    const uint16_t post_call = (uint16_t)(cpu->S + frame_size);
    uint32_t landing = target_pc24;
    int ok = interp_bridge_run_ex2(cpu, target_pc24, watermark, &landing,
                                   return_pc24, 0, 0, 0, 0, NULL, 0, 0);
    tier2_record(source_pc24, target_pc24, mx, TIER2_KIND_DISPATCH, tier2_outcome(ok));
    if (s_lle_unwind_active)   /* yield unwound through this nested frame */
        return (RecompReturn)RECOMP_RETURN_LLE_UNWIND_BASE;
    RecompReturn propagated;
    if (interp_run_propagated_return(ok, &propagated))
        return propagated;
    if (!ok) {
        cpu->S = post_call;  /* bail: discard the unconsumed JSR frame */
        return RECOMP_RETURN_NORMAL;
    }
    if (cpu->S != post_call) {
        int skip = cpu_resolve_post_return_skip(cpu->S);
        if (skip < 1) skip = 1;
        return (RecompReturn)skip;
    }
    return RECOMP_RETURN_NORMAL;
}

RecompReturn interp_tier_run_call(CpuState *cpu, uint32_t target_pc24,
                                  uint32_t source_pc24) {
    return interp_tier_run_call_frame(cpu, target_pc24, source_pc24, 2, NULL);
}

/* Phase-4 bank-miss tier-down (opt-in). The generated stub for an untranslated
 * cross-ROM-bank function calls this instead of the no-op trap; we run the
 * real bytes at addr_pc24 (site == target == the function entry). On a bail
 * fall back to the same stack-safe abandon the no-op stub used, so it is never
 * worse than the drop path. Recorded distinctly as kind=bank_miss. */
RecompReturn interp_tier_dispatch_bank_miss(CpuState *cpu, uint32_t addr_pc24,
                                             uint16_t entry_s, uint8_t hrv) {
    addr_pc24 &= 0xFFFFFF;
    interp_tier_note(addr_pc24);
    const uint8_t mx = tier2_entry_mx(cpu);
    tier2_discover(addr_pc24, addr_pc24, mx, TIER2_KIND_BANK_MISS, -1);
    uint32_t landing = addr_pc24;
    int ok = interp_bridge_run_ex2(cpu, addr_pc24, entry_s, &landing, NULL,
                                   0, 0, 0, 0, NULL, 0, 0);
    tier2_record(addr_pc24, addr_pc24, mx, TIER2_KIND_BANK_MISS, tier2_outcome(ok));
    if (s_lle_unwind_active)   /* yield unwound through this nested frame */
        return (RecompReturn)RECOMP_RETURN_LLE_UNWIND_BASE;
    RecompReturn propagated;
    if (interp_run_propagated_return(ok, &propagated))
        return propagated;
    if (ok)
        return RECOMP_RETURN_NORMAL;
    return cpu_unresolved_abandon_balanced(cpu, addr_pc24, entry_s, hrv);
}

/* ── manifest serializers ──────────────────────────────────────────────────*/

static const char *tier2_mx_str(uint8_t mx) {
    switch (mx & 3) {
        case 0:  return "M0X0";
        case 1:  return "M0X1";
        case 2:  return "M1X0";
        default: return "M1X1";
    }
}
static const char *tier2_kind_str(uint8_t k) {
    switch (k) {
        case TIER2_KIND_INDIRECT_GOTO: return "indirect_goto";
        case TIER2_KIND_BANK_MISS:     return "bank_miss";
        case TIER2_KIND_CALL_GAP:      return "call_gap";
        case TIER2_KIND_GOTO_GAP:      return "goto_gap";
        default:                       return "indirect_dispatch";
    }
}

static int tier2_verbose(void) {
    static int checked;
    static int verbose;
    if (!checked) {
        const char *value = getenv("SNESRECOMP_TIER2_VERBOSE");
        verbose = value && *value && *value != '0';
        checked = 1;
    }
    return verbose;
}

/* Each row is a cumulative snapshot. Sequence orders journal/checkpoint copies. */
static void tier2_emit_row(FILE *f, const Tier2CovSite *s) {
    fprintf(f, "{\"site_pc24\":\"0x%06X\",\"target_pc24\":\"0x%06X\","
        "\"entry_mx\":\"%s\",\"emulation\":%u,\"site_kind\":\"%s\","
        "\"fallback_reason\":\"%s\","
        "\"observed_hits\":%llu,\"completed_hits\":%llu,\"yielded_hits\":%llu,"
        "\"pending_hits\":%llu,\"bail_hits\":%llu,\"sequence\":%llu,"
        "\"first_frame\":%d,\"last_frame\":%d}",
        s->site_pc24, s->target_pc24, tier2_mx_str(s->mx), (s->mx >> 2) & 1,
        tier2_kind_str(s->kind), s->fallback_reason, (unsigned long long)s->observed_hits,
        (unsigned long long)s->clean_hits, (unsigned long long)s->yielded_hits,
        (unsigned long long)s->pending_hits, (unsigned long long)s->bail_hits,
        (unsigned long long)s->sequence, s->first_frame, s->last_frame);
}
static void tier2_journal_row(Tier2CovSite *s) {
    FILE *f = tier2_capture_journal(rtl_game_title());
    if (!f) { g_tier2_journal_failures++; return; }
    tier2_capture_write_header(f, rtl_game_title(), 1);
    fputs("\"row\":", f);
    tier2_emit_row(f, s);
    fputs("}\n", f);
    if (ferror(f)) g_tier2_journal_failures++;
}
static void tier2_emit_discoveries(FILE *f, const char *indent) {
    for (int i = 0; i < g_tier2_cov_count; ++i) {
        fprintf(f, "%s%s", i ? ",\n" : "\n", indent);
        tier2_emit_row(f, &g_tier2_cov[i]);
    }
}

void InterpExecutionShareGet(InterpExecutionShare *out) {
    extern CpuState g_cpu;
    extern int snes_frame_counter;
    /* The S-CPU's own terms only. The SA-1 core runs the same interpreter but
     * on its own clock; it is reported separately and never enters the
     * S-CPU's share. */
    if (g_snes && g_snes->cart && g_snes->cart->sa1) sa1_catch_up(g_snes->cart->sa1);
    out->interp_insns = interp816_domain_insns(INTERP816_DOMAIN_SCPU);
    out->interp_cycles = interp816_domain_cycles(INTERP816_DOMAIN_SCPU);
    out->scpu_replayed_cycles = s_scpu_replayed_cycles;
    out->sa1_interp_insns = interp816_domain_insns(INTERP816_DOMAIN_SA1);
    out->sa1_interp_cycles = interp816_domain_cycles(INTERP816_DOMAIN_SA1);
    out->native_resumes = s_native_resumes;
    out->cpu_cycles = g_cpu.cycles;
    out->master_cycles = g_cpu.master_cycles;
    out->frame = snes_frame_counter;
    /* Every cycle charged to g_cpu.cycles is interpreted (charged per opcode
     * above), replayed (charged without an opcode), or compiled (the rest), so
     * the subtraction cannot go negative unless g_cpu.cycles was reset while
     * these counters were not. Guard that one case instead of wrapping. */
    const uint64_t not_native = out->interp_cycles + out->scpu_replayed_cycles;
    out->native_cycles = out->cpu_cycles > not_native
        ? out->cpu_cycles - not_native : 0;
    double pct = out->cpu_cycles
        ? 100.0 * (double)out->interp_cycles / (double)out->cpu_cycles : 0.0;
    /* The interpreter's bus-cycle rounding can put it a hair over the total;
     * a headline above 100% is a sub-percent accounting artifact. */
    if (pct > 100.0) pct = 100.0;
    out->interp_cycle_pct = pct;
    out->aot_cycle_pct = out->cpu_cycles ? 100.0 - pct : 0.0;
}

void InterpExecutionShareDumpJson(FILE *f) {
    InterpExecutionShare s;
    InterpExecutionShareGet(&s);
    fprintf(f, "  \"execution_share\": {\"frame\": %d, \"interp_insns\": %llu, "
               "\"interp_cycles\": %llu, \"cpu_cycles\": %llu, "
               "\"master_cycles\": %llu, \"interp_cycle_pct\": %.4f, "
               "\"aot_cycle_pct\": %.4f, \"native_cycles\": %llu, "
               "\"scpu_idle_replayed_cycles\": %llu, "
               "\"sa1_interp_insns\": %llu, \"sa1_interp_cycles\": %llu, "
               "\"native_resumes\": %llu},\n",
            s.frame, (unsigned long long)s.interp_insns,
            (unsigned long long)s.interp_cycles,
            (unsigned long long)s.cpu_cycles,
            (unsigned long long)s.master_cycles,
            s.interp_cycle_pct, s.aot_cycle_pct,
            (unsigned long long)s.native_cycles,
            (unsigned long long)s.scpu_replayed_cycles,
            (unsigned long long)s.sa1_interp_insns,
            (unsigned long long)s.sa1_interp_cycles,
            (unsigned long long)s.native_resumes);
}

void Tier2CoverageDumpJson(FILE *f) {
    fprintf(f, "  \"tier2_coverage\": {\n"
               "    \"total_tier_hits\": %ld,\n"
               "    \"distinct_sites\": %d,\n"
               "    \"overflowed_tuples\": %llu,\n"
               "    \"journal_write_failures\": %llu,\n"
               "    \"discoveries\": [",
            interp_tier_hit_count(), g_tier2_cov_count,
            (unsigned long long)g_tier2_cov_overflow,
            (unsigned long long)(g_tier2_journal_failures + tier2_capture_journal_failed()));
    tier2_emit_discoveries(f, "      ");
    fprintf(f, "\n    ]\n  },\n");
}

/* Emit the discovered RAM-resident routines (runtime-built/copied code the
 * static analyzer can't see). `bytes` is the hex-encoded snapshot up to the
 * likely terminator; the offline pass decodes it, confirms determinism, and
 * declares it per-game for AOT. */
static void ram_routines_emit(FILE *f, const char *indent) {
    for (int i = 0; i < g_ram_routine_count; i++) {
        RamRoutine *r = &g_ram_routines[i];
        uint32_t n = r->likely_len ? r->likely_len : RAM_ROUTINE_SNAP;
        fprintf(f,
            "%s%s{\"entry_pc24\":\"0x%06X\",\"likely_len\":%u,"
            "\"terminated\":%s,\"hash\":\"0x%08X\",\"hits\":%llu,"
            "\"first_frame\":%d,\"first_caller\":\"0x%06X\",\"entry_mx\":\"%s\","
            "\"emulation\":%u,\"nondeterministic\":%s,\"bytes\":\"",
            (i ? ",\n" : "\n"), indent,
            r->entry_pc24, (unsigned)n, r->likely_len ? "true" : "false",
            r->hash, (unsigned long long)r->hits, r->first_frame,
            r->first_caller, tier2_mx_str(r->mx),
            (r->mx >> 2) & 1, r->nondeterministic ? "true" : "false");
        for (uint32_t b = 0; b < n; b++) fprintf(f, "%02X", r->snap[b]);
        fprintf(f, "\"}");
    }
}

void Tier2CoverageWriteManifest(const char *path, const char *rom_title) {
    if (!tier2_capture_enabled() || !path || !*path) return;
    char temp[1100];
    if (snprintf(temp, sizeof temp, "%s.tmp", path) >= (int)sizeof temp) return;
    FILE *f = fopen(temp, "w");
    if (!f) {
        fprintf(stderr, "[coverage] cannot write checkpoint: %s\n", temp);
        return;
    }
    tier2_capture_next_sequence();
    tier2_capture_write_header(f, rom_title, 0);
    fprintf(f, "\"total_tier_hits\":%ld,\"distinct_sites\":%d,"
        "\"overflowed_tuples\":%llu,\"journal_write_failures\":%llu,\"discoveries\":[",
        interp_tier_hit_count(), g_tier2_cov_count,
        (unsigned long long)g_tier2_cov_overflow,
        (unsigned long long)(g_tier2_journal_failures + tier2_capture_journal_failed()));
    tier2_emit_discoveries(f, "  ");
    fprintf(f, "],\"ram_routines_overflow\":%llu,\"ram_routines\":[",
            (unsigned long long)g_ram_routine_overflow);
    ram_routines_emit(f, "  ");
    fputs("],", f);
    {
        const uint8_t *rcc_mem[RCC_NSPACE] = { g_snes ? g_snes->ram : NULL, NULL, NULL };
        ram_code_capture_emit(f, rcc_mem);
    }
    tier2_capture_write_costs(f);
    fputs("\"checkpoint_complete\":true}\n", f);
    int failed = ferror(f);
    if (fclose(f)) failed = 1;
    if (failed || !tier2_capture_replace(temp, path))
        fprintf(stderr, "[coverage] checkpoint failed; previous export retained: %s\n", path);
    tier2_capture_flush();
}

/* Wall-clock checkpoint every five seconds and journal flush every second.
 * Also called by the interpreter so a stalled guest still exports evidence. */
void Tier2CoverageTick(int frame) {
    (void)frame;
    static time_t flushed, checkpointed;
    if (!g_tier2_capture_active) return;
    time_t now = time(NULL);
    if (!checkpointed) checkpointed = now;
    if (now != flushed) { tier2_capture_flush(); flushed = now; }
    if (now - checkpointed >= 5) {
        Tier2CoverageWriteDefaultManifest(rtl_game_title());
        checkpointed = now;
    }
}

void Tier2CoverageReset(void) {
    if (tier2_capture_has_identity()) Tier2CoverageWriteDefaultManifest(rtl_game_title());
    free(g_tier2_cov);
    free(g_tier2_lookup); g_tier2_lookup = NULL;
    g_tier2_cov = NULL;
    g_tier2_cov_count = g_tier2_cov_capacity = 0;
    g_tier2_cov_overflow = g_tier2_journal_failures = 0;
    g_ram_routine_count = 0;
    g_ram_routine_overflow = 0;
    s_tier_hits = 0;
}

void Tier2CoverageWriteDefaultManifest(const char *rom_title) {
    if (!tier2_capture_enabled() || !tier2_capture_has_identity()) return;
    const char *path = tier2_capture_manifest_path(rom_title);
    Tier2CoverageWriteManifest(path, rom_title);
    if (tier2_verbose())
        fprintf(stderr, "[tier2] per-run coverage manifest: %s\n", path);
}

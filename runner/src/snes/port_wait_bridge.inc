/* port_wait_bridge.inc: included by interp_bridge.c after interp_bridge_idle_loop_ff. The compiled tier's entry for a pure poll
 * loop on an APU port (recompiler/v2/poll_loops.py proves the shape; the emitted loop's back edge calls this): wait on the SPC700's
 * announced port writes instead of spinning (runner/src/snes/port_wait_core.h has the model and its tests). Reuses the idle-loop
 * table (cycle shapes), idle_loop_limit (the next event) and idle_loop_charge (the clock, refresh, APU credit and counters). */
/* The tests that link interp_bridge.c on its own do not link announce.c or the APU: the port wait's references are weak, and it
 * refuses to run when they are absent. */
#pragma weak announce_init
#pragma weak announce_publish
#pragma weak announce_advance
#pragma weak announce_next
#pragma weak announce_space
#pragma weak announce_run_to
#pragma weak apu_pub_valid
#pragma weak apu_pub_known_through
#pragma weak apu_runThroughCycleStop
#pragma weak g_apu_pace_cycles_estimate
#include "port_wait_core.h"

extern bool rtl_apu_read_last_at(uint64_t m, uint64_t *cycle) __attribute__((weak));
extern uint64_t rtl_apu_visible_master(uint64_t c) __attribute__((weak));
extern bool rtl_port_wait_env_ok(void) __attribute__((weak));
extern bool rtl_apu_recent_port_read(unsigned back, uint16_t *adr, uint64_t *m) __attribute__((weak));
extern void RtlApuUnlock(void) __attribute__((weak));

typedef struct InterpPortWaitStats { uint64_t calls, waits, iterations, hits, refused_limit, refused_base, refused_room, refused_shape, room_deadline, room_event, zero_change, refused_history, crossed, nocross_query, nocross_deadline; } InterpPortWaitStats;
static InterpPortWaitStats s_pw_stats;
static PwApuDev s_pw_dev;

void interp_bridge_port_wait_stats(InterpPortWaitStats *out) { if (out) *out = s_pw_stats; }

/* SNESRECOMP_PORT_WAIT=0 spins as before (default on). */
static int pw_enabled(void) {
    static int on = -1;
    if (on < 0) { const char *e = getenv("SNESRECOMP_PORT_WAIT"); on = !(e && e[0] == '0'); }
    return on;
}

extern bool snes_beam_frame_driver_refresh_crossable(uint64_t *soft, uint64_t *limit) __attribute__((weak));
/* SNESRECOMP_PORT_WAIT_CROSS=0: stop at refresh deadlines (default on). */
static int pw_cross_enabled(void) {
    static int on = -1;
    if (on < 0) { const char *e = getenv("SNESRECOMP_PORT_WAIT_CROSS"); on = !(e && e[0] == '0'); }
    return on;
}
static bool pw_clk_read_last(void *ctx, uint64_t m, uint64_t *c) { (void)ctx; return rtl_apu_read_last_at(m, c); }
static uint64_t pw_clk_visible(void *ctx, uint64_t c) { (void)ctx; return rtl_apu_visible_master(c); }
static const PwClock s_pw_clock = { NULL, pw_clk_read_last, pw_clk_visible };

static uint64_t pw_env_refresh_next(void *ctx, uint64_t after) { (void)ctx; return snes_next_refresh(g_snes, after); }
static uint32_t pw_env_refresh_stall(void *ctx, uint64_t start, uint32_t lead) { (void)ctx; return snes_refresh_stall(g_snes, start, lead); }
static bool pw_env_value_at(void *ctx, unsigned port, uint64_t m, uint8_t *v) { return pw_apu_value_at((PwApuDev *)ctx, port, m, v); }
static int pw_env_next_change(void *ctx, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t upto, uint64_t when[4], uint64_t *known) {
    return pw_apu_next_change((PwApuDev *)ctx, mask, base, after, upto, when, known);
}

/* `cpu` stands at the back edge of a poll loop, after an iteration it ran for real (the closing branch just taken). Returns the
 * iterations charged; the caller goes on to the loop head, where the iteration that sees the change (or the next event) runs. */
uint64_t interp_bridge_port_wait(CpuState *cpu, uint32_t head_pc24) {
    if (!s_idle_loops || cpu->emulation || !idle_loop_head_bit(head_pc24) || !pw_enabled()) return 0;
    if (!announce_init || !announce_run_to || !apu_runThroughCycleStop || !&g_apu_pace_cycles_estimate || !rtl_port_wait_env_ok || !rtl_apu_read_last_at || !rtl_apu_visible_master || !RtlApuUnlock || !rtl_apu_recent_port_read) return 0;
    if (!g_snes || !g_snes->apu || !snes_refresh_at_beam() || !rtl_port_wait_env_ok()) return 0;
    s_pw_stats.calls++;
    const IdleLoopEntry *first;
    const unsigned n = idle_loop_find(head_pc24, (uint8_t)(((cpu->m_flag & 1u) << 1) | (cpu->x_flag & 1u)), &first);
    const IdleLoopRegs r = { cpu->PB, cpu->DB, (uint8_t)(cpu->m_flag & 1u), (uint8_t)(cpu->x_flag & 1u),
                             (uint16_t)head_pc24, cpu->D, cpu->X, cpu->Y };
    for (unsigned k = 0; k < n; k++) {
        IdleLoopCost c;
        s_idle_cost_ports = 1;
        const int ok = idle_loop_cost(&first[k], &r, &c);
        s_idle_cost_ports = 0;
        if (!ok) continue;
        if (!c.n_port) return 0;
        /* Compiled code leaves the beam behind its clock; a back edge is an instruction boundary, where the walk is due to be synced. */
        if (g_snes->beamMasterLast < cpu->master_cycles) snes_sync_master_clock(g_snes, cpu->master_cycles);
        /* A refresh stop that the frame driver takes in place is no event for the wait: the stalls are charged as the spinning
         * path charges them and the stale deadline is handled by the next watchdog call. The limit is the first real stop. */
        uint64_t deadline = s_lle_master_deadline, soft = 0, hard = 0;
        int nocross = 0;
        /* On a board whose coprocessor reads the S-CPU's log the wait stops at the frame driver's refresh deadline instead of crossing it (the crossed run
         * leaves the log and the APU timeline differently from the stepped one there: measured on both SA-1 games). */
        if (s_refresh_inplace && snes_beam_frame_driver_refresh_crossable && pw_cross_enabled() && !(g_snes->cart && g_snes->cart->logPublishes)) {
            if (!snes_beam_frame_driver_refresh_crossable(&soft, &hard)) nocross = 1;
            else if (soft != deadline || hard <= deadline) nocross = 2;
            else { deadline = hard; s_pw_stats.crossed++; }
        }
        const uint64_t limit = idle_loop_limit_ex(cpu, deadline, 1);
        if (!limit) { s_pw_stats.refused_limit++; return 0; }
        PwLoop L; memset(&L, 0, sizeof L);
        L.n_steps = (unsigned)c.n; L.n_reads = c.n_port;
        for (int i = 0; i < c.n; i++) L.master[i] = c.master[i];
        for (unsigned i = 0; i < c.n_port; i++) { L.reads[i].step = c.port[i].step; L.reads[i].port = c.port[i].port; L.reads[i].lead = c.port[i].lead; }
        const PwEnv env = { &s_pw_dev, pw_env_refresh_next, pw_env_refresh_stall, pw_env_value_at, pw_env_next_change };
        const uint64_t room = s_idle_ff_margin < 0 ? 0 : (uint64_t)(s_idle_ff_margin + 1) * (c.iter_master + IDLE_FF_REFRESH_CLOCKS);
        extern uint64_t g_refresh_charged_upto;
        /* The sample clocks the iteration that just ran really read at: its last n_reads port reads, newest last. */
        uint64_t observed[PW_MAX_READS]; bool observed_ok = true;
        for (unsigned k = 0; k < L.n_reads && observed_ok; k++) {
            uint16_t adr; uint64_t m;
            if (!rtl_apu_recent_port_read(L.n_reads - 1u - k, &adr, &m) || (adr & 3u) != L.reads[k].port || m > cpu->master_cycles) observed_ok = false;
            else observed[k] = m;
        }
        PwPlan plan;
        RtlApuLock();
        pw_apu_open(&s_pw_dev, g_snes->apu, &s_pw_clock);
        s_pw_dev.fold_before = 0;
        if (observed_ok) { s_pw_dev.fold_before = observed[0]; for (unsigned k = 1; k < L.n_reads; k++) if (observed[k] < s_pw_dev.fold_before) s_pw_dev.fold_before = observed[k]; }
        int planned = pw_plan(&env, &L, cpu->master_cycles, g_refresh_charged_upto, limit, room, UINT64_MAX, observed_ok ? observed : NULL, &plan);
        RtlApuUnlock();
        if (!planned || !plan.iterations) {
            if (planned && plan.change) s_pw_stats.zero_change++;
            else if (plan.why == 1) { s_pw_stats.refused_room++; if (nocross == 1) s_pw_stats.nocross_query++; else if (nocross == 2) s_pw_stats.nocross_deadline++; if (limit == s_lle_master_deadline) s_pw_stats.room_deadline++; else s_pw_stats.room_event++; }
            else if (plan.why == 2) s_pw_stats.refused_base++;
            else if (plan.why == 3 || plan.why == 4) s_pw_stats.refused_history++;
            else s_pw_stats.refused_shape++;
            return 0;
        }
        const uint64_t done = idle_loop_charge(cpu, &c, limit, plan.iterations);
        /* The read epochs advance as the skipped iterations' reads would have advanced them (the interpreter's idle skip does the same). */
        for (unsigned i = 0; i < c.n_port; i++) {
            s_interp_volatile_read_epoch += done;
            if (bridge_continuous_read(c.port[i].adr)) {
                s_interp_continuous_read_epoch += done;
                if (!s_idle_poll_now) s_interp_idle_live_epoch += done;
            }
        }
        /* The APU pacing credit: 256 per port access (a 16-bit access is one: cpu_state.c cpu_pace_cycles_word). */
        { extern uint64_t g_apu_pace_cycles_estimate; unsigned mask = 0;
          for (unsigned i = 0; i < c.n_port; i++) mask |= 1u << c.port[i].step;
          g_apu_pace_cycles_estimate += 256u * done * (uint64_t)__builtin_popcount(mask); }
        s_pw_stats.waits++;
        s_pw_stats.iterations += done;
        s_pw_stats.hits += plan.change != 0;
        return done;
    }
    return 0;
}

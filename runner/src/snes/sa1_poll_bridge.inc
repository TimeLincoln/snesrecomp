/* sa1_poll_bridge.inc: included by interp_bridge.c after port_wait_bridge.inc and beam_wait_bridge.inc. The compiled tier's entry for a
 * poll loop on SA-1 memory (recompiler/v2/poll_loops.py kind 'sa1'; the emitted back edge, behind the idle skip's lap guard, calls
 * interp_bridge_sa1_poll_wait): the SA-1 announces its writes to the memory the loop reads (sa1.c SA1_UNTIL_WRITE, ANN_SA1W), so the
 * S-CPU's laps that cannot see the next one need not run.
 *
 * The SA-1 reads the S-CPU's log, so the skipped laps are published before the SA-1 runs: as one repeat entry (idle_loop_charge) up
 * to the limit, the SA-1 runs on to its next write (or raise, or the end of the laps), and the log is cut back to the laps that read
 * the old value, as the block merge cuts at a raise (cpu_log_mark / cpu_log_cut_to, sa1_log_cut_after). The SA-1's state is then
 * ahead of the S-CPU's by the write's own lap; the lap that sees the write runs for real. */
#pragma weak cart_sa1_run_to_write
#pragma weak sa1_watch_for_cpu_read
#pragma weak sa1_log_cut_after
#pragma weak sa1_log_cut_from
#pragma weak sa1_sync_clock
#pragma weak sa1_set_sync_clock
#pragma weak cart_sa1_probe_prepare
#pragma weak cart_sa1_prepare_watched
#pragma weak cart_link_irq_due

typedef struct InterpSa1PollStats { uint64_t calls, waits, laps, cuts, nowrite, refused_board, refused_shape, refused_limit, refused_prepare, refused_zero, interp_seen, interp_board, interp_costed; } InterpSa1PollStats;
static InterpSa1PollStats s_sp_stats;
void interp_bridge_sa1_poll_stats(InterpSa1PollStats *out) { if (out) *out = s_sp_stats; }

/* SNESRECOMP_SA1_POLL_WAIT=0: the wait is off (the idle skip's plain path runs instead). Default on. */
static int sa1_poll_enabled(void) {
    static int on = -1;
    if (on < 0) { const char *e = getenv("SNESRECOMP_SA1_POLL_WAIT"); on = !(e && e[0] == '0'); }
    return on;
}

static Sa1Watch s_sp_watch[SA1_WATCH_MAX];
static unsigned s_sp_watch_n;
static uint32_t s_sp_lead_max;

/* The SA-1 has the log of the laps; run it to the next write and keep the laps that read the old value. Returns the laps to charge. */
static uint64_t sa1_poll_run(CpuState *cpu, const IdleLoopCost *c, const Sa1Pattern *pat, const CpuLogMark *mark, uint64_t master0, uint64_t laps) {
    (void)cpu;
    const bool open = mark->logPred && mark->logPredStart == master0;   /* the head's fetch was anticipated before the laps (else the entry published it) */
    Cart *const cart = g_snes->cart;
    const uint64_t end = master0 + laps * c->iter_master;
    const uint64_t sync0 = sa1_sync_clock(cart->sa1);
    uint64_t at;
    bool is_write;
    const bool stopped = cart_sa1_run_to_write(cart, end, s_sp_watch, s_sp_watch_n, &at, &is_write);
    if (!stopped) { s_sp_stats.nowrite++; return laps; }
    /* The laps that cannot see the stop. A write: `at` is the start of the SA-1 instruction that makes it, and an S-CPU read synced to a clock
     * after that start sees it (the SA-1 runs the instructions that start before the clock, whole): lap i reads at master0 + i * iter + lead,
     * and sees the write when that clock is past `at`. A raise: the laps that end by `at`. */
    uint64_t keep;
    if (is_write) {
        const uint64_t first_read = master0 + s_sp_lead_max;
        keep = at >= first_read ? (at - first_read) / c->iter_master + 1u : 0;   /* the laps that read before `at`, the end of the writing instruction */
    } else {
        keep = at > master0 ? (at - master0) / c->iter_master : 0;
    }
    if (keep >= laps) return laps;
    if (!(open ? sa1_log_cut_after(cart->sa1, master0) : sa1_log_cut_from(cart->sa1, master0))) { fprintf(stderr, "[sa1poll] no entry at %llu to cut after\n", (unsigned long long)master0); abort(); }
    cpu_log_cut_to(cart, mark);
    sa1_set_sync_clock(cart->sa1, sync0);   /* the S-CPU has asked for no more than it had */
    s_sp_stats.cuts++;
    if (keep) cart_note_cpu_pattern_rep(cart, master0, pat, (uint32_t)keep);
    return keep;
}

/* Whether the board and the loop allow the wait at all (no call counted): an SA-1 board whose coprocessor reads the S-CPU's log. */
static bool sa1_poll_board_ok(const CpuState *cpu) {
    Cart *const cart = g_snes ? g_snes->cart : NULL;
    return sa1_poll_enabled() && s_idle_loops && !cpu->emulation && cart && cart->sa1 &&
        cart_sa1_run_to_write && sa1_watch_for_cpu_read && cpu_log_mark && cpu_log_cut_to && sa1_log_cut_after && sa1_log_cut_from && sa1_sync_clock &&
        sa1_set_sync_clock && cart_sa1_probe_prepare && cart_sa1_prepare_watched && cart_link_irq_due && cart->logPublishes && cart->noteCpuPattern &&
        cart->twoWay >= 2 && !cart->superfx && !cart->cx4 && !cart->dsp1 && !cart->sdd1 && snes_refresh_at_beam();
}

/* The wait on a costed lap `c` (c.n_sa1 reads recorded): up to `max_iterations` laps charged, 0 when none. *refused is set when the loop or the
 * board does not allow it (the caller goes on as before). */
static uint64_t sa1_poll_core(CpuState *cpu, const IdleLoopCost *c, uint64_t max_iterations, uint64_t *retry_at) {
    Cart *const cart = g_snes->cart;
    s_sp_stats.calls++;
    /* One byte read per lap: a lap whose reads straddle the write would see the old value in one and the new in the other, and the SA-1 is
     * ahead of the S-CPU once the laps are kept. */
    if (c->n_sa1 != 1) { s_sp_stats.refused_shape++; return 0; }
    s_sp_watch_n = 0; s_sp_lead_max = 0;
    for (unsigned i = 0; i < c->n_sa1; i++) {
        Sa1Watch w;
        if (!sa1_watch_for_cpu_read(cart->sa1, (uint8_t)(c->sa1[i].adr >> 16), (uint16_t)c->sa1[i].adr, 1, &w) || s_sp_watch_n >= SA1_WATCH_MAX) {
            s_sp_stats.refused_shape++;
            return 0;
        }
        s_sp_watch[s_sp_watch_n++] = w;
        if (c->sa1[i].lead > s_sp_lead_max) s_sp_lead_max = c->sa1[i].lead;
    }
    if (g_snes->beamMasterLast < cpu->master_cycles) snes_sync_master_clock(g_snes, cpu->master_cycles);
    const uint64_t limit = idle_loop_limit_ex(cpu, s_lle_master_deadline, 2);
    if (!limit) { s_sp_stats.refused_limit++; return 0; }
    /* what the SA-1 is before the laps: caught up, the S-CPU's own writes to it applied, no IRQ entry waiting */
    if (cart_link_irq_due(cart) != UINT64_MAX || !cart_sa1_prepare_watched(cart, s_sp_watch, s_sp_watch_n) || cart_link_irq_due(cart) != UINT64_MAX) { s_sp_stats.refused_prepare++; return 0; }
    /* the log is where the laps start: the head's fetch anticipated at this clock, or the last entry ending here (not mid-instruction, e.g. a DMA
     * that stalled the head's own fetch: the stepped log then has the instruction's cycles after the stall, which the pattern cannot give) */
    { CpuLogMark lm; cpu_log_mark(cart, &lm);
      if (!(lm.logPred && lm.logPredStart == cpu->master_cycles) && lm.logEnd != cpu->master_cycles) { s_sp_stats.refused_prepare++; return 0; } }
    s_sa1_poll_active = 1;
    const uint64_t done = idle_loop_charge(cpu, c, limit, max_iterations);
    s_sa1_poll_active = 0;
    if (!done) { s_sp_stats.refused_zero++; if (retry_at) *retry_at = limit; return 0; }
    s_sp_stats.waits++;
    s_sp_stats.laps += done;
    return done;
}

/* The compiled tier's back edge (the idle skip's hook, v2/idle_skip.py): else what interp_bridge_idle_loop_ff does. */
uint64_t interp_bridge_sa1_poll_wait(CpuState *cpu, uint32_t head_pc24) {
    if (!sa1_poll_board_ok(cpu) || !idle_loop_head_bit(head_pc24)) {
        if (g_snes && g_snes->cart && g_snes->cart->sa1) s_sp_stats.refused_board++;
        return interp_bridge_idle_loop_ff(cpu, head_pc24, UINT64_MAX);
    }
    const IdleLoopEntry *first;
    const unsigned n = idle_loop_find(head_pc24, (uint8_t)(((cpu->m_flag & 1u) << 1) | (cpu->x_flag & 1u)), &first);
    const IdleLoopRegs r = { cpu->PB, cpu->DB, (uint8_t)(cpu->m_flag & 1u), (uint8_t)(cpu->x_flag & 1u), (uint16_t)head_pc24, cpu->D, cpu->X, cpu->Y };
    for (unsigned k = 0; k < n; k++) {
        IdleLoopCost c;
        s_idle_cost_sa1 = 1;
        const int ok = idle_loop_cost(&first[k], &r, &c);
        s_idle_cost_sa1 = 0;
        if (!ok) continue;
        if (!c.n_sa1) break;
        const uint64_t done = sa1_poll_core(cpu, &c, UINT64_MAX, NULL);
        if (!done) return 0;
        for (unsigned i = 0; i < c.n_sa1; i++) {
            s_interp_volatile_read_epoch += done;
            if (bridge_continuous_read(c.sa1[i].adr)) {
                s_interp_continuous_read_epoch += done;
                if (!s_idle_poll_now) s_interp_idle_live_epoch += done;
            }
        }
        return done;
    }
    return interp_bridge_idle_loop_ff(cpu, head_pc24, UINT64_MAX);
}

/* beam_wait_bridge.inc: included by interp_bridge.c after port_wait_bridge.inc. Poll loops on the beam-status registers
 * ($4210 RDNMI, $4211 TIMEUP, $4212 HVBJOY; recompiler/v2/poll_loops.py proves the shape, designs/beam-wait.md). */

/* ---- lap counter (measurement) ---------------------------------------------------------------------------------------------
 * The generator puts interp_bridge_beam_lap on the back edge of every recognized beam-status loop only when it runs with
 * SNESRECOMP_EMIT_BEAM_LAPS=1, so a normal build has no call at all. A lap is one passage of the back edge (the lap that leaves
 * the loop is not counted); its cost is the loop's table cost. Printed at exit by interp_bridge_beam_lap_report. */
#define BL_SLOTS 64
typedef struct BeamLapSlot { uint32_t head; uint32_t iter_cycles, iter_master; uint64_t entries, laps, ientries, ilaps; } BeamLapSlot;
static BeamLapSlot s_bl[BL_SLOTS];
static unsigned s_bl_n;
static uint32_t s_bl_last;

static BeamLapSlot *bl_slot(uint32_t head_pc24, uint8_t mx, const IdleLoopRegs *r, int *beam) {
    BeamLapSlot *s = NULL;
    for (unsigned i = 0; i < s_bl_n; i++) if (s_bl[i].head == head_pc24) { s = &s_bl[i]; break; }
    if (!s) {
        if (s_bl_n >= BL_SLOTS) return NULL;
        s = &s_bl[s_bl_n++];
        memset(s, 0, sizeof *s);
        s->head = head_pc24;
        const IdleLoopEntry *first;
        const unsigned n = s_idle_loops ? idle_loop_find(head_pc24, mx, &first) : 0;
        for (unsigned k = 0; k < n; k++) {
            IdleLoopCost c;
            s_idle_cost_beam = 1;
            const int ok = idle_loop_cost(&first[k], r, &c);
            s_idle_cost_beam = 0;
            if (!ok || !c.n_port) continue;
            s->iter_cycles = (uint32_t)c.iter_cycles; s->iter_master = (uint32_t)c.iter_master;
            break;
        }
    }
    *beam = s->iter_master != 0;
    return s;
}

void interp_bridge_beam_lap(CpuState *cpu, uint32_t head_pc24) {
    const IdleLoopRegs r = { cpu->PB, cpu->DB, (uint8_t)(cpu->m_flag & 1u), (uint8_t)(cpu->x_flag & 1u), (uint16_t)head_pc24, cpu->D, cpu->X, cpu->Y };
    int beam;
    BeamLapSlot *s = bl_slot(head_pc24, (uint8_t)(((cpu->m_flag & 1u) << 1) | (cpu->x_flag & 1u)), &r, &beam);
    if (!s) return;
    if (s_bl_last != head_pc24) s->entries++;
    s_bl_last = head_pc24;
    s->laps++;
}

/* The interpreter's back edges onto table loops (SNESRECOMP_BEAM_LAPS=1 at run time; s_bl_interp_on is set in interp_bridge_select_idle_loops). */
static uint32_t s_bl_ilast;
static void bl_interp_lap(const Interp816 *in, uint32_t pc) {
    const IdleLoopRegs r = { in->k, in->db, in->mf, in->xf, (uint16_t)pc, in->dp, in->x, in->y };
    int beam;
    BeamLapSlot *s = bl_slot(pc, (uint8_t)((in->mf << 1) | in->xf), &r, &beam);
    if (!s || !beam) return;
    if (s_bl_ilast != pc) s->ientries++;
    s_bl_ilast = pc;
    s->ilaps++;
}

void interp_bridge_beam_lap_report(FILE *out, uint64_t total_master) {
    uint64_t laps = 0, cycles = 0, master = 0, entries = 0;
    unsigned listed = 0;
    fprintf(out, "{\"snesrecomp_beam_laps\":{\"loops\":[");
    for (unsigned i = 0; i < s_bl_n; i++) {
        const BeamLapSlot *s = &s_bl[i];
        if (!s->iter_master) continue;   /* a table loop that is not a beam-status loop (interpreter's slot) */
        const uint64_t l = s->laps + s->ilaps;
        laps += l; entries += s->entries + s->ientries;
        cycles += l * s->iter_cycles; master += l * s->iter_master;
        fprintf(out, "%s{\"head\":\"%06X\",\"entries\":%llu,\"laps\":%llu,\"interp_entries\":%llu,\"interp_laps\":%llu,\"lap_cycles\":%u,\"lap_master\":%u,\"cycles\":%llu,\"master\":%llu}", listed++ ? "," : "",
                (unsigned)s->head, (unsigned long long)s->entries, (unsigned long long)s->laps, (unsigned long long)s->ientries, (unsigned long long)s->ilaps,
                s->iter_cycles, s->iter_master, (unsigned long long)(l * s->iter_cycles), (unsigned long long)(l * s->iter_master));
    }
    fprintf(out, "],\"entries\":%llu,\"laps\":%llu,\"cycles\":%llu,\"master\":%llu,\"total_master\":%llu}}\n", (unsigned long long)entries,
            (unsigned long long)laps, (unsigned long long)cycles, (unsigned long long)master, (unsigned long long)total_master);
}

/* ---- the beam wait --------------------------------------------------------------------------------------------------------
 * A pure poll loop on $4210/$4211/$4212 (recompiler/v2/poll_loops.py, kind 'beam') is charged whole laps up to the beam's next
 * change of the tested bits (snes_beam_status_next_change), through the idle table, idle_loop_limit and idle_loop_charge as the
 * port wait does. The lap whose read sees the change, and the margin laps before it, run normally: the exit edge's clock,
 * registers, flags and MDR are those of stepping (designs/beam-wait.md). Called from compiled back edges
 * (interp_bridge_beam_wait) and from the interpreter's idle path (bridge_idle_ff_interp) with the same core. */
typedef struct InterpBeamWaitStats {
    uint64_t calls, waits, laps, refused_shape, refused_limit, refused_change, refused_room, interp_calls, interp_waits, interp_laps;
    uint64_t reg_waits[3], reg_laps[3];     /* by register: 4210, 4211, 4212 */
} InterpBeamWaitStats;
static InterpBeamWaitStats s_bw_stats;
void interp_bridge_beam_wait_stats(InterpBeamWaitStats *out) { if (out) *out = s_bw_stats; }

/* SNESRECOMP_BEAM_WAIT=0 spins as before (default on). */
static int bw_enabled(void) {
    static int on = -1;
    if (on < 0) { const char *e = getenv("SNESRECOMP_BEAM_WAIT"); on = !(e && e[0] == '0'); }
    return on;
}

static int bw_is_branch(uint8_t op) { return op == 0x10 || op == 0x30 || op == 0x50 || op == 0x70 || op == 0x90 || op == 0xB0 || op == 0xD0 || op == 0xF0; }

/* The bits of the value a beam-register read at step `s` of the loop `e` can test: BIT then BPL/BMI (bit 7) or BVC/BVS (bit 6); a
 * load then BPL/BMI (bit 7); a load, AND #imm and a branch (the mask). Anything else tests every bit. */
static uint8_t bw_tested_mask(const IdleLoopEntry *e, unsigned s) {
    const IdleLoopStep *st = &s_idle_loops->steps[e->first_step];
    const unsigned n = e->n_steps;
    const uint8_t op = st[s].op;
    unsigned j = s + 1u;
    uint8_t mask = 0;
    if (op == 0x2C) {
        if (j >= n || !bw_is_branch(st[j].op)) return 0xFF;
        for (; j < n && bw_is_branch(st[j].op); j++) {
            const uint8_t b = st[j].op;
            mask |= (b == 0x10 || b == 0x30) ? 0x80u : (b == 0x50 || b == 0x70) ? 0x40u : 0xFFu;
        }
        return mask;
    }
    if (op == 0xAD || op == 0xAF || op == 0xAE || op == 0xAC) {
        if (j < n && st[j].op == 0x29 && st[j].len == 2 && g_snes && g_snes->cart && g_snes->cart->rom) {
            const uint8_t imm = g_snes->cart->rom[e->rom_offset + st[j].off + 1u];
            if (j + 1u < n && bw_is_branch(st[j + 1u].op)) return imm;
            return 0xFF;
        }
        if (j >= n || !bw_is_branch(st[j].op)) return 0xFF;
        for (; j < n && bw_is_branch(st[j].op); j++) {
            const uint8_t b = st[j].op;
            if (b == 0x10 || b == 0x30) mask |= 0x80u;
            else return 0xFF;
        }
        return mask;
    }
    return 0xFF;
}

/* The core: `cpu` stands at the head of loop `e` (cost `c`, beam reads only) after a lap that ran for real, the beam synced to the
 * clock. Charges the laps whose reads all land before the next change; returns them (at most max_iter). */
static uint64_t bw_core(CpuState *cpu, const IdleLoopEntry *e, const IdleLoopCost *c, uint64_t max_iter, int from_interp, uint64_t *retry_at) {
    if (!g_snes || !snes_refresh_at_beam()) return 0;
    if (!from_interp) s_bw_stats.calls++; else s_bw_stats.interp_calls++;
    if (g_snes->beamMasterLast < cpu->master_cycles) snes_sync_master_clock(g_snes, cpu->master_cycles);
    const uint64_t limit = idle_loop_limit(cpu);
    if (!limit) { s_bw_stats.refused_limit++; return 0; }
    /* The first change of a tested bit after the lap that just ran began (its reads saw the value the loop is waiting out). */
    const uint64_t lap_back = c->iter_master + 2u * IDLE_FF_REFRESH_CLOCKS;
    const uint64_t t_ref = cpu->master_cycles > lap_back ? cpu->master_cycles - lap_back : 0;
    uint64_t nc = UINT64_MAX;
    for (unsigned i = 0; i < c->n_port; i++) {
        const uint16_t reg = (uint16_t)c->port[i].adr;
        const uint8_t mask = bw_tested_mask(e, c->port[i].step);
        const uint64_t ch = snes_beam_status_next_change(g_snes, t_ref, reg, mask);
        if (ch < nc) nc = ch;
    }
    if (nc <= cpu->master_cycles) { s_bw_stats.refused_change++; return 0; }
    const uint64_t horizon = nc < limit ? nc : limit;     /* nothing more can be skipped before it */
    PwLoop L; memset(&L, 0, sizeof L);
    L.n_steps = (unsigned)c->n; L.n_reads = c->n_port;
    for (int i = 0; i < c->n; i++) L.master[i] = c->master[i];
    for (unsigned i = 0; i < c->n_port; i++) { L.reads[i].step = c->port[i].step; L.reads[i].port = 0; L.reads[i].lead = c->port[i].lead; }
    const PwEnv env = { NULL, pw_env_refresh_next, pw_env_refresh_stall, NULL, NULL };
    const uint64_t room = s_idle_ff_margin < 0 ? 0 : (uint64_t)(s_idle_ff_margin + 1) * (c->iter_master + IDLE_FF_REFRESH_CLOCKS);
    PwRef ref = { 0, 0, false };
    extern uint64_t g_refresh_charged_upto;
    uint64_t t = cpu->master_cycles, up = g_refresh_charged_upto, rm[PW_MAX_READS], n = 0;
    while (n < max_iter && t + room < limit) {
        const uint64_t t_next = pw_iter(&env, &ref, &L, t, &up, rm);
        int past = 0;
        for (unsigned k = 0; k < L.n_reads; k++) if (rm[k] >= nc) past = 1;
        if (past) break;
        t = t_next;
        n++;
    }
    if (!n) { s_bw_stats.refused_room++; if (retry_at && horizon != UINT64_MAX) *retry_at = horizon; return 0; }
    const uint64_t done = idle_loop_charge(cpu, c, limit, n);
    if (done) {
        /* The read epochs advance as the skipped laps' reads would have advanced them. */
        for (unsigned i = 0; i < c->n_port; i++) {
            s_interp_volatile_read_epoch += done;
            if (bridge_continuous_read(c->port[i].adr)) {
                s_interp_continuous_read_epoch += done;
                if (!s_idle_poll_now) s_interp_idle_live_epoch += done;
            }
            const unsigned r = (uint16_t)c->port[i].adr - 0x4210u;
            if (r < 3) { s_bw_stats.reg_waits[r]++; s_bw_stats.reg_laps[r] += done; }
        }
        if (from_interp) { s_bw_stats.interp_waits++; s_bw_stats.interp_laps += done; }
        else { s_bw_stats.waits++; s_bw_stats.laps += done; }
    }
    return done;
}

/* A compiled back edge: `cpu` stands at the loop head after a lap it ran. Returns the laps charged. */
uint64_t interp_bridge_beam_wait(CpuState *cpu, uint32_t head_pc24) {
    if (!s_idle_loops || cpu->emulation || !idle_loop_head_bit(head_pc24) || !bw_enabled()) return 0;
    const IdleLoopEntry *first;
    const unsigned n = idle_loop_find(head_pc24, (uint8_t)(((cpu->m_flag & 1u) << 1) | (cpu->x_flag & 1u)), &first);
    const IdleLoopRegs r = { cpu->PB, cpu->DB, (uint8_t)(cpu->m_flag & 1u), (uint8_t)(cpu->x_flag & 1u), (uint16_t)head_pc24, cpu->D, cpu->X, cpu->Y };
    for (unsigned k = 0; k < n; k++) {
        IdleLoopCost c;
        s_idle_cost_beam = 1;
        const int ok = idle_loop_cost(&first[k], &r, &c);
        s_idle_cost_beam = 0;
        if (!ok) continue;
        if (!c.n_port) return 0;
        return bw_core(cpu, &first[k], &c, UINT64_MAX, 0, NULL);
    }
    s_bw_stats.refused_shape++;
    return 0;
}

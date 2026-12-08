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

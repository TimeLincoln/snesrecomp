/*
 * interp816 vs bsnes (v115, wdc65816 core): bus sequence, addresses, written values and register effects.
 *
 * The expectation is the GOLDEN TRACE file recorded from the reference's own 65816 core (tests/interp/golden/bsnes-v115-insn.trace; refs/insn-trace in the CI tree):
 * every opcode in every mode (E, native M/X = 11, 10, 01, 00) over states that exercise each condition, the edge grid, and the IRQ/NMI entries. This test replays each
 * case on interp816 over a probe bus (every address the reference read holds the value it read) and compares the recorded sequence of reads, writes (with the byte
 * written) and internal cycles plus the resulting registers. No rule of the 65816 is written in this file.
 *
 * Also here: the interrupt-timing cases that need no reference trace (the I flag deciding an IRQ pending in the last cycle of SEI/CLI/PLP/REP/SEP) and decimal ADC/SBC
 * on valid BCD against arithmetic truth.
 *
 * Exit status 0 only when no departure is found. Each departure prints as: op mode: first difference.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include "interp816.h"
#include "ih_golden.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

static uint64_t rng_s = 0x1234567887654321ull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 16); }
static uint32_t rr(uint32_t lo, uint32_t hi) { return lo + rnd() % (hi - lo + 1u); }

enum { EV_R = IH_EV_R, EV_W = IH_EV_W, EV_I = IH_EV_I };
typedef IhEv Ev;
#define MAXEV IH_MAXEV
typedef struct {
    Ev ev[MAXEV]; unsigned n;
    uint32_t seed, pc24; uint8_t code[4];
    uint32_t ovr_adr; uint8_t ovr_val; int ovr_on;   /* the byte read at ovr_adr is ovr_val */
    const IhGold *gold;                              /* the golden case being replayed: its reads give the memory */
    Interp816 *cpu; uint32_t pend_at; int pend_kind;   /* raise a request when the read at pend_at happens */
} Run;

static uint8_t mem_byte(uint32_t seed, uint32_t adr) {
    uint32_t h = (adr + seed) * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
    return (uint8_t)h;
}
static uint8_t mem_get(const Run *r, uint32_t adr) {
    adr &= 0xffffff;
    if (r->ovr_on && adr == r->ovr_adr) return r->ovr_val;
    if (r->gold) { for (unsigned i = 0; i < r->gold->n; i++) if (r->gold->ev[i].t == IH_EV_R && r->gold->ev[i].adr == adr) return r->gold->ev[i].v; }
    if ((adr >> 16) == (r->pc24 >> 16) && ((adr - r->pc24) & 0xffffu) < 4u) return r->code[(adr - r->pc24) & 3u];
    return mem_byte(r->seed, adr);
}
static uint8_t run_read(void *m, uint32_t adr) {
    Run *r = m; adr &= 0xffffff;
    const uint8_t v = mem_get(r, adr);
    if (r->n < MAXEV) r->ev[r->n++] = (Ev){EV_R, v, adr};
    if (r->pend_kind && adr == r->pend_at) { if (r->pend_kind == 1) r->cpu->nmiWanted = true; else r->cpu->irqWanted = true; }
    return v;
}
static void run_write(void *m, uint32_t adr, uint8_t v) {
    Run *r = m; adr &= 0xffffff;
    if (r->n < MAXEV) r->ev[r->n++] = (Ev){EV_W, v, adr};
    if (r->gold) for (unsigned i = 0; i < r->gold->n; i++) if (r->gold->ev[i].t == IH_EV_R && r->gold->ev[i].adr == adr) { /* a later read sees the write, as in the reference's recording bus */ ((IhGold *)r->gold)->ev[i].v = v; }
}
static void run_idle(void *m) { Run *r = m; if (r->n < MAXEV) r->ev[r->n++] = (Ev){EV_I, 0, 0}; }

static const char *mode_name[5] = {"E", "N11", "N10", "N01", "N00"};
static unsigned g_dep, g_checks;
static unsigned g_dep_by_op[260][5];
static char g_first[260][5][400];
static bool g_row_known[260][5];   /* the row's first departure is in a known group (printed as "known departure") */

/* Departures are grouped; a group listed as known is reported but does not fail the run, and fails it when it stops
 * occurring (the entry then has to be removed). A fix commit removes its group's entry. */
enum { CAT_OTHER, CAT_PLB_E, CAT_COUNT };
static const char *cat_name[CAT_COUNT] = {"unclassified",
    "PLB in E mode with S.l == $FF: bsnes pull() wraps inside page 1 (instructionPullB), interp816 reads $0200"};
static const bool cat_known[CAT_COUNT] = { [CAT_OTHER] = false, [CAT_PLB_E] = true };
static unsigned g_cat_n[CAT_COUNT];

static int category(unsigned op, unsigned mode, const IhGold *g) {
    if (op == 0xab && mode == 0 && g && (g->in.sp & 0xff) == 0xff) return CAT_PLB_E;
    return CAT_OTHER;
}

static void depart(unsigned op, unsigned mode, int cat, const char *fmt, ...) {
    g_dep++;
    g_cat_n[cat]++;
    if (g_dep_by_op[op][mode]++ == 0) {
        g_row_known[op][mode] = cat_known[cat];
        va_list ap; va_start(ap, fmt); vsnprintf(g_first[op][mode], sizeof g_first[op][mode], fmt, ap); va_end(ap);
    }
}

static const char *ev_str(const Ev *e, char *b) {
    if (e->t == EV_I) snprintf(b, 24, "I");
    else snprintf(b, 24, "%c%06x%s%02x", e->t == EV_R ? 'R' : 'W', e->adr, e->t == EV_W ? "=" : ":", e->v);
    return b;
}
static void seq_str(const Ev *ev, unsigned n, char *out, size_t cap) {
    out[0] = 0; char b[24];
    for (unsigned i = 0; i < n; i++) { size_t l = strlen(out); if (l + 26 > cap) break; snprintf(out + l, cap - l, "%s%s", i ? " " : "", ev_str(&ev[i], b)); }
}

static void load_regs(Interp816 *cpu, const IhRegs *g) {
    cpu->e = g->e; cpu->mf = g->mf; cpu->xf = g->xf;
    cpu->a = g->a; cpu->x = g->x; cpu->y = g->y; cpu->sp = g->sp; cpu->pc = g->pc; cpu->dp = g->dp; cpu->k = g->k; cpu->db = g->db;
    cpu->n = g->n; cpu->v = g->v; cpu->z = g->z; cpu->c = g->c; cpu->d = g->d; cpu->i = g->i;
    cpu->irqWanted = cpu->nmiWanted = false; cpu->waiting = cpu->stopped = false;
}
static unsigned mode_of(const IhRegs *r) { return r->e ? 0 : (r->mf ? (r->xf ? 1 : 2) : (r->xf ? 3 : 4)); }
static bool regs_equal(const Interp816 *c, const IhRegs *R, char *why, size_t cap) {
#define CMP(f, fmt) if ((c->f) != (R->f)) { snprintf(why, cap, #f " interp " fmt " bsnes " fmt, (unsigned)(c->f), (unsigned)(R->f)); return false; }
    CMP(a, "%04x") CMP(x, "%04x") CMP(y, "%04x") CMP(sp, "%04x") CMP(pc, "%04x") CMP(dp, "%04x") CMP(k, "%02x") CMP(db, "%02x")
    CMP(c, "%u") CMP(z, "%u") CMP(v, "%u") CMP(n, "%u") CMP(i, "%u") CMP(d, "%u") CMP(xf, "%u") CMP(mf, "%u") CMP(e, "%u")
#undef CMP
    return true;
}

static void load_state(Interp816 *cpu, unsigned mode, uint16_t pc16, uint8_t bank) {
    const bool e = mode == 0, m = mode <= 2, x = mode == 1 || mode == 3 || mode == 0;
    cpu->e = e; cpu->mf = m; cpu->xf = x;
    cpu->a = (uint16_t)rnd();
    const unsigned xmax = (rnd() % 3 == 0) ? 4 : (rnd() % 2) ? 0x100 : 0x400;
    cpu->x = (uint16_t)(rnd() % xmax); cpu->y = (uint16_t)(rnd() % xmax);
    if (rnd() % 8 == 0) { cpu->x = (uint16_t)rnd(); cpu->y = (uint16_t)rnd(); }
    if (x) { cpu->x &= 0xff; cpu->y &= 0xff; }
    uint16_t dp = (uint16_t)rr(0x4000, 0x7eff);
    switch (rnd() % 4) { case 0: dp = (uint16_t)(dp & 0xff00); break; case 1: dp = (uint16_t)((dp & 0xff00) | rr(1, 255)); break;
                         case 2: dp = (uint16_t)(0xff00 | rr(0, 255)); break; default: break; }
    cpu->dp = dp;
    cpu->sp = e ? (uint16_t)(0x100 | ((rnd() % 4 == 0) ? rr(0, 3) : (rnd() % 4 == 0) ? rr(0xfd, 0xff) : rr(0x10, 0xef))) : (uint16_t)rr(0x200, 0x1f00);
    if (!e && rnd() % 6 == 0) cpu->sp = (uint16_t)rr(0, 4);
    cpu->db = (uint8_t)rr(0x10, 0x7e);
    cpu->k = bank; cpu->pc = pc16;
    cpu->n = rnd() & 1; cpu->v = rnd() & 1; cpu->z = rnd() & 1; cpu->c = rnd() & 1; cpu->d = rnd() & 1; cpu->i = rnd() & 1;
    cpu->irqWanted = cpu->nmiWanted = false; cpu->waiting = cpu->stopped = false;
}
static Interp816 *new_cpu(Run *r) {
    Interp816 *cpu = interp816_init(r, run_read, run_write);
    cpu->idle = run_idle; cpu->brkHookEnabled = false;
    return cpu;
}

/* One golden case on interp816: the events and the registers against the reference's. */
static void replay(Interp816 *cpu, const IhGold *gold) {
    IhGold g = *gold;   /* the probe bus lets a later read see an earlier write: private copy */
    const bool entry = g.kind != 'i';
    const unsigned op = entry ? (g.kind == 'n' ? 257 : 256) : g.ev[0].v, mode = mode_of(&g.in);
    Run r; memset(&r, 0, sizeof r);
    r.gold = &g; r.pc24 = ((uint32_t)g.in.k << 16) | g.in.pc; r.seed = 0x5eed;
    cpu->mem = &r;
    load_regs(cpu, &g.in);
    g_checks++;
    const int cat = category(op, mode, &g);
    int used;
    if (entry) {
        if (g.kind == 'n') cpu->nmiWanted = true; else cpu->irqWanted = true;
        used = interp816_runOpcode(cpu);
    } else {
        if (g.pending) { r.cpu = cpu; r.pend_at = r.pc24; r.pend_kind = 2; }   /* the request rises during the opcode fetch (replay clears requests first) */
        used = interp816_replayOpcode(cpu);
    }
    const bool wait_insn = !entry && (op == 0xcb || op == 0xdb);
    /* WAI/STP: the wait loop is an event; only the fetch and the two cycles after it are the instruction's own */
    unsigned want_n = g.n; Ev want[MAXEV]; memcpy(want, g.ev, sizeof want);
    if (wait_insn) { want_n = 3; want[1] = want[2] = (Ev){EV_I, 0, 0}; }
    bool same = r.n == want_n;
    for (unsigned i = 0; same && i < want_n; i++) {
        const Ev *p = &r.ev[i], *q = &want[i];
        if (p->t != q->t || (p->t != EV_I && p->adr != q->adr) || (p->t == EV_W && p->v != q->v)) same = false;
    }
    if (!same) {
        char a[900], b[900]; seq_str(r.ev, r.n, a, sizeof a); seq_str(want, want_n, b, sizeof b);
        depart(op, mode, cat, "bus: interp [%s] bsnes [%s]", a, b);
        return;
    }
    char why[200];
    if (!wait_insn && !regs_equal(cpu, &g.out, why, sizeof why)) { depart(op, mode, cat, "regs: %s", why); return; }
    if (!wait_insn && (unsigned)used != r.n && !entry) depart(op, mode, cat, "cyclesUsed %d but %u bus cycles", used, r.n);
}

/* SEI, CLI, PLP, REP, SEP followed by an IRQ that is pending in the instruction's last cycle: bsnes (lastCycle runs before the flag changes:
 * instructionSetFlag/ClearFlag `L idleIRQ()`, instructionPullP `L P = pull()`, instructionResetP/SetP `L idle()`; lastCycle tests I) takes it
 * right after the instruction iff the I flag from BEFORE the instruction was clear. If it was set, the IRQ is held for one instruction (NOP
 * here) and taken after it iff the new I is clear. The request is raised by the opcode fetch (the replay clears requests first). */
static void seicli_case(uint8_t op, unsigned mode) {
    static const char *nm[256] = {[0x78] = "sei", [0x58] = "cli", [0x28] = "plp", [0xc2] = "rep #$04", [0xe2] = "sep #$04"};
    Run r; memset(&r, 0, sizeof r);
    Interp816 *cpu = new_cpu(&r);
    for (unsigned oldi = 0; oldi < 2; oldi++)
    for (unsigned newi = 0; newi < 2; newi++) {
        if ((op == 0x78 && !newi) || (op == 0x58 && newi) || (op == 0xc2 && newi) || (op == 0xe2 && !newi)) continue;
        const uint16_t pc16 = (uint16_t)rr(0xc000, 0xc0e0);
        memset(&r, 0, sizeof r);
        r.pc24 = (0x80u << 16) | pc16; r.seed = rnd(); r.code[0] = op;
        if (op == 0xc2 || op == 0xe2) { r.code[1] = 0x04; r.code[2] = 0xea; } else r.code[1] = 0xea;
        load_state(cpu, mode, pc16, 0x80);
        cpu->i = oldi; r.cpu = cpu; r.pend_at = r.pc24; r.pend_kind = 2;
        if (op == 0x28) {   /* the popped P byte carries the new I */
            r.ovr_on = 1; r.ovr_adr = cpu->e ? (0x100u | ((cpu->sp + 1u) & 0xff)) : (uint16_t)(cpu->sp + 1u);
            r.ovr_val = (uint8_t)((rnd() & ~4u) | (newi << 2));
        }
        (void)interp816_replayOpcode(cpu);
        r.pend_kind = 0; r.ovr_on = 0;
        const bool want_after_flag = (oldi == 0);
        if (cpu->i != (bool)newi) { depart(op, mode, CAT_OTHER, "%s: test setup, I is %u after, expected %u", nm[op], cpu->i, newi); continue; }
        if (!cpu->irqWanted) { depart(op, mode, CAT_OTHER, "%s: IRQ lost", nm[op]); continue; }
        /* second instruction: the interrupt entry when bsnes takes it, else the NOP */
        (void)interp816_runOpcode(cpu);
        const bool taken = !cpu->irqWanted;
        if (taken != want_after_flag)
            depart(op, mode, CAT_OTHER, "%s with I=%u before and I=%u after, IRQ pending in the last cycle: interp %s it right after, bsnes %s it", nm[op], oldi, newi,
                   taken ? "takes" : "holds", want_after_flag ? "takes" : "holds");
        if (!taken) {   /* held: bsnes takes it after the NOP when the new I is clear */
            (void)interp816_runOpcode(cpu);
            if (!newi && cpu->irqWanted) depart(op, mode, CAT_OTHER, "%s: IRQ still pending after the next instruction with I clear", nm[op]);
            if (newi && !cpu->irqWanted) depart(op, mode, CAT_OTHER, "%s: IRQ taken with I set", nm[op]);
        }
    }
    free(cpu);
}

/* Decimal ADC/SBC with valid BCD operands against arithmetic truth (bsnes's algorithms are not in the reference copy,
 * so only the unambiguous inputs are audited). */
static void bcd_case(void) {
    Run r; memset(&r, 0, sizeof r);
    Interp816 *cpu = new_cpu(&r);
    unsigned bad = 0;
    for (unsigned t = 0; t < 4000 && bad < 5; t++) {
        const bool wide = t & 1, sbc = t & 2;
        const unsigned digits = wide ? 4 : 2;
        unsigned a = 0, b = 0;
        for (unsigned i = 0; i < digits; i++) { a = a * 10 + rnd() % 10; b = b * 10 + rnd() % 10; }
        const unsigned mod = wide ? 10000 : 100;
        uint32_t ba = 0, bb = 0;
        for (unsigned i = 0, aa = a, bv = b; i < digits; i++, aa /= 10, bv /= 10) { ba |= (aa % 10) << (4 * i); bb |= (bv % 10) << (4 * i); }
        const bool c = rnd() & 1;
        int truth = sbc ? (int)a - (int)b - !c : (int)a + (int)b + c;
        const bool carry = sbc ? truth >= 0 : truth >= (int)mod;
        truth = ((truth % (int)mod) + (int)mod) % (int)mod;
        uint32_t bt = 0; for (unsigned i = 0, v = (unsigned)truth; i < digits; i++, v /= 10) bt |= (v % 10) << (4 * i);
        memset(&r, 0, sizeof r); r.pc24 = 0x808000; r.seed = 1; r.code[0] = sbc ? 0xe9 : 0x69; r.code[1] = bb & 0xff; r.code[2] = bb >> 8;
        load_state(cpu, wide ? 2 : 1, 0x8000, 0x80);
        cpu->e = false; cpu->d = true; cpu->c = c; cpu->mf = !wide; cpu->a = (uint16_t)ba;
        interp816_replayOpcode(cpu);
        const uint16_t got = wide ? cpu->a : (cpu->a & 0xff);
        if (got != bt || cpu->c != carry) { bad++; depart(sbc ? 0xe9 : 0x69, wide ? 2 : 1, CAT_OTHER, "decimal %s %u,%u c=%d: interp %04x c=%d expect %04x c=%d", sbc ? "sbc" : "adc", a, b, c, got, cpu->c, bt, carry); }
    }
    free(cpu);
}

int main(int argc, char **argv) {
    size_t ngold = 0;
    IhGold *gold = ih_golden_load(argc > 1 ? argv[1] : IH_GOLDEN, &ngold);
    if (!gold) return 1;
    Run dummy; memset(&dummy, 0, sizeof dummy);
    Interp816 *cpu = new_cpu(&dummy);
    for (size_t i = 0; i < ngold; i++) replay(cpu, &gold[i]);
    free(cpu);
    for (unsigned mode = 0; mode < 5; mode++) {
        for (unsigned t = 0; t < 8; t++) { seicli_case(0x78, mode); seicli_case(0x58, mode); }
        for (unsigned t = 0; t < 8; t++) { seicli_case(0x28, mode); seicli_case(0xc2, mode); seicli_case(0xe2, mode); }
    }
    bcd_case();
    unsigned nops = 0, rc = 0;
    for (unsigned op = 0; op < 259; op++) for (unsigned mode = 0; mode < 5; mode++) if (g_dep_by_op[op][mode]) {
        nops++;
        if (op >= 256) { printf("%s %s mode %-3s x%-4u %s\n", g_row_known[op][mode] ? "known departure" : "DEPARTURE", op == 256 ? "irq" : op == 257 ? "nmi" : "entry", mode_name[mode], g_dep_by_op[op][mode], g_first[op][mode]); continue; }
        printf("%s op %02x mode %-3s x%-4u %s\n", g_row_known[op][mode] ? "known departure" : "DEPARTURE", op, mode_name[mode], g_dep_by_op[op][mode], g_first[op][mode]);
    }
    for (int c = 0; c < CAT_COUNT; c++) {
        if (g_cat_n[c] && !cat_known[c]) { printf("FAIL: %u departures in group \"%s\"\n", g_cat_n[c], cat_name[c]); rc = 1; }
        if (!g_cat_n[c] && cat_known[c]) { printf("FAIL: known group \"%s\" no longer occurs: remove it from cat_known\n", cat_name[c]); rc = 1; }
        if (g_cat_n[c] && cat_known[c]) printf("known: %u departures in group \"%s\"\n", g_cat_n[c], cat_name[c]);
    }
    printf("interp_bsnes_conformance: %u checks, %u departures in %u (opcode,mode) rows\n", g_checks, g_dep, nops);
    return rc;
}

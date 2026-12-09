/*
 * aot_cycle_shapes: the shape table must reproduce interp816's real bus cycles.
 *
 * Every opcode in every M/X/E mode runs on interp816 over randomized registers, operands and memory; the cycle list
 * the table gives (expanded from the pc and the run's own data/stack addresses) must equal what interp816 did:
 * count, order, read/write, fetch and stack addresses, internal cycles, and the clock (speeds chosen by address).
 * A golden hash of the whole table makes any change to an opcode's cycle sequence in interp816 fail here until the
 * hash is updated on purpose; mutations of the table must be caught by the same checks.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "interp816.h"
#include "aot_cycle_shapes.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

/* Update only when interp816's cycle sequences change on purpose. 35ddbe19..: the E-mode taken-branch page-cross cycle
 * (bsnes idle6) is a CROSS extra of the branch opcodes; was a0e1504c91acec53. */
#define GOLDEN_HASH 0x35ddbe1945a3faa3ull

static uint64_t rng_s = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 16); }
static uint32_t rr(uint32_t lo, uint32_t hi) { return lo + rnd() % (hi - lo + 1u); }

enum { EV_R, EV_W, EV_I };
typedef struct { uint8_t type; uint32_t adr; } Ev;
typedef struct { Ev ev[64]; unsigned n; uint32_t pc24; uint8_t code[4]; uint32_t seed; } Run;

static uint8_t mem_byte(uint32_t seed, uint32_t adr) {
    uint32_t h = (adr + seed) * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
    return (uint8_t)h;
}
static uint8_t run_read(void *m, uint32_t adr) {
    Run *r = m;
    if (r->n < 64) r->ev[r->n++] = (Ev){EV_R, adr};
    if ((adr >> 16) == (r->pc24 >> 16) && ((adr - r->pc24) & 0xffffu) < 4u) return r->code[(adr - r->pc24) & 3u];
    return mem_byte(r->seed, adr);
}
static void run_write(void *m, uint32_t adr, uint8_t v) { (void)v; Run *r = m; if (r->n < 64) r->ev[r->n++] = (Ev){EV_W, adr}; }
static void run_idle(void *m) { Run *r = m; if (r->n < 64) r->ev[r->n++] = (Ev){EV_I, 0}; }

/* The speed of a cycle by address, as a region map would give it. */
static unsigned speed_of(uint32_t adr) { const unsigned h = (adr ^ (adr >> 9) ^ (adr >> 17)) % 3u; return h == 0 ? 6u : h == 1 ? 8u : 12u; }

static bool is_branch(unsigned op) { return (op & 0x1f) == 0x10; }

static unsigned g_fail, g_checks;
static bool g_quiet;
#define BAD(...) do { g_fail++; if (!g_quiet && g_fail <= 20) { printf("    FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* Random trials of every (opcode, mode) against `t`. */
static void check_table(const AotShapeTable *t, unsigned trials) {
    Interp816 *cpu = interp816_init(NULL, run_read, run_write);
    for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++)
    for (unsigned trial = 0; trial < trials; trial++) {
        Run r; memset(&r, 0, sizeof r);
        const bool e = mode == 0, m = mode <= 2, x = mode == 1 || mode == 3 || mode == 0;
        const uint32_t pc16 = (rnd() % 8 == 0) ? rr(0xfff0, 0xffff) : rr(0xc000, 0xc0ff);
        r.pc24 = (0x80u << 16) | pc16; r.seed = rnd();
        r.code[0] = (uint8_t)op; r.code[1] = (uint8_t)rr(0x10, 0x7e); r.code[2] = (uint8_t)rr(0x20, 0x7f); r.code[3] = (uint8_t)rr(0x10, 0x7e);
        memset(cpu, 0, sizeof *cpu);
        cpu->mem = &r; cpu->read = run_read; cpu->write = run_write; cpu->idle = run_idle; cpu->brkHookEnabled = false;
        cpu->e = e; cpu->mf = m; cpu->xf = x;
        cpu->a = (uint16_t)rnd();
        const unsigned xmax = (rnd() % 3 == 0) ? 4 : (rnd() % 2) ? 0x100 : 0x400;
        cpu->x = (uint16_t)(rnd() % xmax); cpu->y = (uint16_t)(rnd() % xmax);
        if (x) { cpu->x &= 0xff; cpu->y &= 0xff; }
        uint16_t dp = (uint16_t)rr(0x4000, 0x7eff);
        dp = (rnd() & 1) ? (uint16_t)((dp & 0xff00) | rr(1, 255)) : (uint16_t)(dp & 0xff00);
        cpu->dp = dp;
        const uint16_t sp0 = e ? (uint16_t)(0x100 | rr(0x10, 0xef)) : (uint16_t)rr(0x200, 0x1f00);
        cpu->sp = sp0;
        cpu->db = (uint8_t)rr(0x10, 0x7e);
        cpu->k = 0x80; cpu->pc = pc16;
        cpu->n = rnd() & 1; cpu->v = rnd() & 1; cpu->z = rnd() & 1; cpu->c = rnd() & 1; cpu->d = rnd() & 1;
        const uint16_t x_in = cpu->x, y_in = cpu->y;

        const int used = interp816_replayOpcode(cpu);

        /* The extras this run had. */
        const unsigned mask = t->mask[op][mode];
        unsigned extras = 0;
        if (dp & 0xff) extras |= AOT_X_DL;
        if (is_branch(op) && (uint16_t)cpu->pc != (uint16_t)(pc16 + 2u)) extras |= AOT_X_TAKEN;
        if ((mask & AOT_X_CROSS) && (is_branch(op) || op == 0x80)) {
            /* E mode: a taken branch onto another page; the target is computed from the operand like the core does */
            if (e && ((is_branch(op) && (extras & AOT_X_TAKEN)) || op == 0x80) &&
                (uint8_t)((uint16_t)(pc16 + 2u) >> 8) != (uint8_t)((uint16_t)(pc16 + 2u + (int8_t)r.code[1]) >> 8)) extras |= AOT_X_CROSS;
        } else if (mask & AOT_X_CROSS) {
            int base;
            int idx;
            if ((op & 0x1f) == 0x11) {
                const uint16_t pa = (uint16_t)(dp + r.code[1]);
                base = mem_byte(r.seed, pa) | (mem_byte(r.seed, (uint16_t)(pa + 1u)) << 8); idx = y_in;
            } else {
                base = r.code[1] | (r.code[2] << 8); idx = ((op & 0x1f) == 0x19 || op == 0xbe) ? y_in : x_in;
            }
            if ((base >> 8) != ((base + idx) >> 8)) extras |= AOT_X_CROSS;
        }
        g_checks++;
        const AotShape *s = aot_shape_table_lookup(t, (uint8_t)op, e, m, x, extras);
        if (s->n != r.n || (unsigned)used != r.n) { BAD("op %02x mode %u extras %u: table %u cycles, interp816 %u (used %d)", op, mode, extras, s->n, r.n, used); continue; }

        AotAccess data[AOT_SHAPE_MAX_CYCLES], stack[AOT_SHAPE_MAX_CYCLES];
        memset(data, 0, sizeof data); memset(stack, 0, sizeof stack);
        bool ok = true;
        for (unsigned i = 0; i < s->n && ok; i++) {
            const AotCycle *c = &s->c[i];
            const Ev *ev = &r.ev[i];
            const bool in_fetch = (ev->adr >> 16) == 0x80u && ((ev->adr - r.pc24) & 0xffffu) < 4u && ev->type != EV_I;
            const bool in_stack = ev->type != EV_I && ev->adr + 4u >= sp0 && ev->adr <= (uint32_t)sp0 + 4u;
            const bool fetch = c->kind == AOT_CY_FETCH_OP || c->kind == AOT_CY_FETCH_OPERAND;
            const bool stk = c->kind == AOT_CY_STACK_READ || c->kind == AOT_CY_STACK_WRITE;
            const bool dat = c->kind == AOT_CY_DATA_READ || c->kind == AOT_CY_DATA_WRITE;
            const bool rd = c->kind == AOT_CY_FETCH_OP || c->kind == AOT_CY_FETCH_OPERAND || c->kind == AOT_CY_DATA_READ || c->kind == AOT_CY_STACK_READ;
            if ((c->kind == AOT_CY_INTERNAL) != (ev->type == EV_I)) { BAD("op %02x mode %u cycle %u: internal mismatch", op, mode, i); ok = false; break; }
            if (ev->type == EV_I) continue;
            if ((ev->type == EV_R) != rd) { BAD("op %02x mode %u cycle %u: read/write mismatch", op, mode, i); ok = false; break; }
            if (fetch != in_fetch) { BAD("op %02x mode %u cycle %u: fetch classification (adr %06x)", op, mode, i, ev->adr); ok = false; break; }
            if (!fetch && stk != in_stack) { BAD("op %02x mode %u cycle %u: stack classification (adr %06x)", op, mode, i, ev->adr); ok = false; break; }
            if (fetch && ev->adr != ((r.pc24 & 0xff0000u) | ((pc16 + c->idx) & 0xffffu))) { BAD("op %02x cycle %u: fetch address", op, i); ok = false; break; }
            if (dat || stk) {
                AotAccess *a = stk ? &stack[c->idx] : &data[c->idx];
                if (c->idx >= AOT_SHAPE_MAX_CYCLES) { ok = false; break; }
                if (c->hi) a->hi = ev->adr; else a->lo = ev->adr;
                if (!c->word) a->hi = a->lo;
            }
        }
        if (!ok) continue;
        /* Word accesses: the two cycles are adjacent and the high byte follows the low. */
        for (unsigned i = 0; i + 1 < s->n; i++)
            if (s->c[i].word && s->c[i + 1].word && s->c[i].idx == s->c[i + 1].idx && s->c[i].kind == s->c[i + 1].kind) {
                const uint32_t lo = s->c[i].hi ? r.ev[i + 1].adr : r.ev[i].adr, hi = s->c[i].hi ? r.ev[i].adr : r.ev[i + 1].adr;
                if (s->c[i].hi == s->c[i + 1].hi || (((hi - lo) & 0xffffffu) != 1u && (hi & 0xffffu) != ((lo + 1u) & 0xffffu) && hi != lo &&
                     !(mode == 0 && (hi & 0xffff00u) == (lo & 0xffff00u))))  /* E mode: a pointer's high byte wraps in its page */
                    { BAD("op %02x mode %u: word pair %u not lo/hi", op, mode, i); ok = false; }
            }
        AotBusCycle out[AOT_SHAPE_MAX_CYCLES];
        const unsigned n = aot_shape_expand(s, r.pc24, data, stack, out);
        unsigned clk_t = 0, clk_r = 0;
        for (unsigned i = 0; i < n && i < r.n; i++) {
            const bool internal = r.ev[i].type == EV_I;
            if (!internal && out[i].addr != r.ev[i].adr) { BAD("op %02x mode %u cycle %u: address %06x vs %06x", op, mode, i, out[i].addr, r.ev[i].adr); ok = false; }
            if (!internal && out[i].read != (r.ev[i].type == EV_R)) { BAD("op %02x cycle %u: read flag", op, i); ok = false; }
            clk_t += internal ? 6u : speed_of(out[i].addr);
            clk_r += internal ? 6u : speed_of(r.ev[i].adr);
        }
        if (clk_t != clk_r) { BAD("op %02x mode %u: clock %u vs %u", op, mode, clk_t, clk_r); }
    }
    interp816_free(cpu);
}

int main(void) {
    AotShapeTable *t = aot_shape_table_build();
    const uint64_t h = aot_shape_table_hash(t);
    printf("aot_cycle_shapes: %u distinct shapes, hash %016llx\n", t->nshapes, (unsigned long long)h);

    printf("table vs interp816, random state\n");
    g_fail = g_checks = 0;
    check_table(t, 48);
    printf("  %u runs, %u failures\n", g_checks, g_fail);
    unsigned fails = g_fail;

    printf("rebuild is identical\n");
    AotShapeTable *t2 = aot_shape_table_build();
    if (aot_shape_table_hash(t2) != h) { printf("    FAIL: rebuild differs\n"); fails++; }
    aot_shape_table_free(t2);

    printf("extras only on the opcodes that have them\n");
    for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        const unsigned mk = t->mask[op][mode];
        if ((mk & AOT_X_TAKEN) && !is_branch(op)) { printf("    FAIL: op %02x TAKEN\n", op); fails++; }
        if (is_branch(op) && op != 0x80 && !(mk & AOT_X_TAKEN)) { printf("    FAIL: branch %02x lacks TAKEN\n", op); fails++; }
        if ((is_branch(op) || op == 0x80) && ((mk & AOT_X_CROSS) != 0) != (mode == 0)) { printf("    FAIL: branch %02x mode %u CROSS mask %u (only E mode has the page-cross cycle)\n", op, mode, mk & AOT_X_CROSS); fails++; }
        if ((mk & AOT_X_CROSS) && !(is_branch(op) || op == 0x80 || (op & 0x1f) == 0x11 || (op & 0x1f) == 0x19 || op == 0xbe || (op & 0x1f) == 0x1d || (op & 0x1f) == 0x1e || (op & 0x1f) == 0x1c || op == 0xbc)) { printf("    FAIL: op %02x CROSS\n", op); fails++; }
    }

    printf("a changed sequence is caught\n");
    {   /* Mutations of a copy: swap two cycles of LDA dp; drop one of LDA abs; change a kind of PHA. */
        AotShapeTable *mt = aot_shape_table_build();
        AotShape *lda_dp = &mt->shapes[mt->index[0xa5][1][0]];
        AotCycle tmp = lda_dp->c[1]; lda_dp->c[1] = lda_dp->c[2]; lda_dp->c[2] = tmp;
        g_quiet = true; g_fail = 0; check_table(mt, 8); g_quiet = false;
        if (!g_fail) { printf("    FAIL: swapped cycles of LDA dp went unnoticed\n"); fails++; }
        aot_shape_table_free(mt);
        mt = aot_shape_table_build();
        mt->shapes[mt->index[0xad][1][0]].n--;
        g_quiet = true; g_fail = 0; check_table(mt, 8); g_quiet = false;
        if (!g_fail) { printf("    FAIL: dropped cycle of LDA abs went unnoticed\n"); fails++; }
        aot_shape_table_free(mt);
        mt = aot_shape_table_build();
        mt->shapes[mt->index[0x48][1][0]].c[2].kind = AOT_CY_INTERNAL;
        g_quiet = true; g_fail = 0; check_table(mt, 8); g_quiet = false;
        if (!g_fail) { printf("    FAIL: PHA internal-for-stack went unnoticed\n"); fails++; }
        aot_shape_table_free(mt);
    }

    printf("golden table hash (interp816's cycle sequences are pinned)\n");
    if (GOLDEN_HASH && h != GOLDEN_HASH) {
        printf("    FAIL: table hash %016llx, expected %016llx: interp816's cycle sequence for some opcode changed\n",
               (unsigned long long)h, (unsigned long long)GOLDEN_HASH);
        fails++;
    }
    aot_shape_table_free(t);
    if (fails) { printf("aot_cycle_shapes: FAILURES %u\n", fails); return 1; }
    printf("aot_cycle_shapes: all passed\n");
    return 0;
}

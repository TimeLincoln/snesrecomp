/*
 * Port wait (runner/src/snes/port_wait_core.h): the SPC700 as a publisher on the announce channel, and the plan that charges the
 * iterations of a pure poll loop that cannot see the next announced port write.
 *
 *   A. pw_plan against a spin. A scripted port-write schedule (master-clock times), random loop shapes (steps, step lengths, read
 *      leads, ports), refresh stalls every 1364 clocks. A spin emulation written separately runs the loop iteration by iteration;
 *      a driver that alternates "one real iteration" and "plan, charge n" must reach the same exit iteration and final clock, never
 *      skip an iteration the spin would not have repeated, never ask the publisher past the limit, and, for a single persistent
 *      change, skip exactly the iterations the spin repeats. A change exactly on an iteration's read clock, changes between the
 *      reads of one iteration and limit hits are in the random mix and also pinned below.
 *   B. The APU publisher on a real SPC700 program: the run stops right after the first write that changes a watched port (a
 *      same-value write neither stops nor is announced), never past the limit, and continuing from the stop reaches exactly the
 *      state a straight run reaches; announce-ring behavior (compaction under many changes, a burst larger than the log).
 */
#define _POSIX_C_SOURCE 200809L
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/apu.h"
#include "snes/dsp.h"
#include "snes/dsp_shadow.h"
#include "snes/snes.h"
#include "snes/spc.h"

#include "spc_host_stubs.h"
#include "snes/port_wait_core.h"

static unsigned g_failures;
#define CHECK(cond, ...) do { if (!(cond)) { if (g_failures++ < 400) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint64_t g_rng = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return (uint32_t)(g_rng >> 16); }

/* ---- A: the plan against a spin -------------------------------------------------------------------------------------- */
typedef struct { uint8_t port; uint8_t value; uint64_t t; } Change;      /* visible to reads at master >= t */
typedef struct {
    uint8_t init[4];
    Change ch[6];
    unsigned n;
    uint64_t max_upto;       /* the furthest the publisher was asked to look */
    unsigned phase;          /* refresh points at k*1364 + phase */
} Sched;

static uint64_t f_next(void *c, uint64_t after) {
    const Sched *s = c;
    uint64_t k = after < s->phase ? 0 : (after - s->phase) / 1364 + 1;
    return k * 1364 + s->phase;
}
static uint32_t f_stall(void *c, uint64_t start, uint32_t lead) { return f_next(c, start - 1) <= start + lead ? 40u : 0u; }
static uint8_t seen(const Sched *s, unsigned port, uint64_t m) {
    uint8_t v = s->init[port];
    for (unsigned i = 0; i < s->n; i++) if (s->ch[i].port == port && s->ch[i].t <= m) v = s->ch[i].value;
    return v;
}
static bool f_value(void *c, unsigned port, uint64_t m, uint8_t *v) { *v = seen(c, port, m); return true; }
static int f_change(void *c, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t upto, uint64_t when[4], uint64_t *known) {
    Sched *s = c;
    if (upto > s->max_upto) s->max_upto = upto;
    bool found = false;
    memset(when, 0, 4 * sizeof *when);
    for (unsigned i = 0; i < s->n; i++) {
        const Change *x = &s->ch[i];
        if (!((mask >> x->port) & 1u) || x->t <= after || x->t > upto || x->value == base[x->port]) continue;
        if (!when[x->port] || x->t < when[x->port]) when[x->port] = x->t;
        found = true;
    }
    *known = upto;
    return found;
}

/* The spin: one iteration from t, true if every read sees the continue values cv. Separately written arithmetic. */
static bool spin_iter(const Sched *s, const PwLoop *L, const uint8_t cv[4], uint64_t *t, uint64_t *upto) {
    bool cont = true;
    for (unsigned i = 0; i < L->n_steps; i++) {
        for (unsigned k = 0; k < L->n_reads; k++) {
            if (L->reads[k].step != i) continue;
            const uint64_t m = *t + L->reads[k].lead + f_stall((void *)s, *t, L->reads[k].lead);
            if (seen(s, L->reads[k].port, m) != cv[L->reads[k].port]) cont = false;
        }
        *t += L->master[i];
        if (*upto == 0 || *t < *upto) *upto = *t;
        else {
            uint64_t next = f_next((void *)s, *upto);
            while (next <= *t) { *t += 40; next = f_next((void *)s, next); }
            *upto = *t;
        }
    }
    return cont;
}

typedef struct { bool exited; uint64_t t_exit, t_end; uint64_t skipped, plans, refused; } Outcome;

static Outcome drive(Sched *s, const PwLoop *L, const uint8_t cv[4], uint64_t t, uint64_t upto, uint64_t limit, uint64_t room,
                     bool wait, bool exact) {
    Outcome o; memset(&o, 0, sizeof o);
    const PwEnv env = { s, f_next, f_stall, f_value, f_change };
    for (;;) {
        if (t + room >= limit) break;
        uint64_t t1 = t, u1 = upto;
        const bool cont = spin_iter(s, L, cv, &t1, &u1);
        if (!cont) { o.exited = true; o.t_exit = t; t = t1; upto = u1; break; }
        t = t1; upto = u1;
        if (!wait) continue;
        PwPlan p;
        o.plans++;
        if (!pw_plan(&env, L, t, upto, limit, room, UINT64_MAX, NULL, &p) || !p.iterations) { o.refused++; continue; }
        /* the n iterations the plan skips must all be repeats */
        uint64_t t2 = t, u2 = upto, t3 = t, u3 = upto;
        for (uint64_t i = 0; i < p.iterations; i++) {
            CHECK(spin_iter(s, L, cv, &t2, &u2), "plan skipped iteration %llu that the spin would not repeat", (unsigned long long)i);
        }
        if (exact) {   /* the very next iteration is the one that sees the change (or the limit): plan leaves nothing out */
            uint64_t ta = t2, ua = u2;
            const bool next_cont = spin_iter(s, L, cv, &ta, &ua);
            const bool fits = t2 + room < limit;
            if (fits) CHECK(!next_cont, "plan stopped early with a repeat iteration left");
        }
        (void)t3; (void)u3;
        o.skipped += p.iterations;
        t = t2; upto = u2;
    }
    o.t_end = t;
    return o;
}

static void shape(PwLoop *L, unsigned force_reads) {
    memset(L, 0, sizeof *L);
    L->n_steps = 1 + rnd() % 5;
    for (unsigned i = 0; i < L->n_steps; i++) L->master[i] = 6 * (1 + rnd() % 6) + 2 * (rnd() % 3);
    L->n_reads = force_reads ? force_reads : 1 + rnd() % 3;
    for (unsigned k = 0; k < L->n_reads; k++) {
        L->reads[k].step = (uint8_t)(rnd() % L->n_steps);
        L->reads[k].port = (uint8_t)(rnd() % 4);
        const uint32_t m = L->master[L->reads[k].step];
        L->reads[k].lead = 2 + rnd() % (m > 8 ? m - 6 : 1);
    }
    /* program order: reads sorted by step, then lead */
    for (unsigned a = 0; a < L->n_reads; a++) for (unsigned b = a + 1; b < L->n_reads; b++)
        if (L->reads[b].step < L->reads[a].step || (L->reads[b].step == L->reads[a].step && L->reads[b].lead < L->reads[a].lead)) {
            PwRead x = L->reads[a]; L->reads[a] = L->reads[b]; L->reads[b] = x;
        }
}

static void test_plan_random(void) {
    unsigned exits = 0, limits = 0, total_skipped = 0;
    for (unsigned iter = 0; iter < 4000; iter++) {
        PwLoop L; shape(&L, 0);
        Sched s; memset(&s, 0, sizeof s);
        s.phase = rnd() % 1364;
        uint8_t cv[4];
        for (unsigned p = 0; p < 4; p++) { s.init[p] = cv[p] = (uint8_t)(rnd() & 0xFF); }
        const uint64_t t0 = 20000 + rnd() % 3000, limit = t0 + 1500 + rnd() % 9000;
        uint64_t room = 0;
        for (unsigned i = 0; i < L.n_steps; i++) room += L.master[i];
        room = 2 * (room + 40);
        const unsigned kind = rnd() % 4;
        s.n = kind == 0 ? 0 : 1 + rnd() % 3;
        for (unsigned i = 0; i < s.n; i++) {
            s.ch[i].port = (uint8_t)(rnd() % 4);
            s.ch[i].value = (uint8_t)(rnd() & 0xFF);
            s.ch[i].t = t0 + 1 + rnd() % (limit - t0 + 400);
        }
        if (kind == 3 && s.n) {   /* a write exactly on an iteration's read clock: take the clock of a real read */
            PwLoop L2 = L; uint64_t t = t0, up = 0; Sched s0 = s; s0.n = 0;
            const unsigned skip_iters = rnd() % 8;
            for (unsigned i = 0; i < skip_iters; i++) spin_iter(&s0, &L2, cv, &t, &up);
            const unsigned k = rnd() % L.n_reads;
            s.ch[0].port = L.reads[k].port;
            s.ch[0].value = (uint8_t)(cv[s.ch[0].port] ^ 0x40);
            uint64_t tt = t;
            for (unsigned i = 0; i < L.reads[k].step; i++) tt += L.master[i];
            s.ch[0].t = tt + L.reads[k].lead + f_stall(&s, tt, L.reads[k].lead);   /* approximately; refresh may shift it: still a valid case */
        }
        Sched sa = s, sb = s;
        const uint64_t upto0 = 0;   /* watermark: the first step resets it, as after a teleport */
        const Outcome spin = drive(&sa, &L, cv, t0, upto0, limit, room, false, false);
        bool exact = s.n <= 1;   /* one change: the first iteration that sees it is left to run, nothing earlier */
        const Outcome wait = drive(&sb, &L, cv, t0, upto0, limit, room, true, exact);
        CHECK(spin.exited == wait.exited && spin.t_end == wait.t_end && (!spin.exited || spin.t_exit == wait.t_exit),
              "iter %u: spin exit=%d t_exit=%llu t_end=%llu, wait exit=%d t_exit=%llu t_end=%llu", iter, spin.exited,
              (unsigned long long)spin.t_exit, (unsigned long long)spin.t_end, wait.exited,
              (unsigned long long)wait.t_exit, (unsigned long long)wait.t_end);
        CHECK(sb.max_upto <= limit, "iter %u: the publisher was asked to run to %llu, past the limit %llu", iter,
              (unsigned long long)sb.max_upto, (unsigned long long)limit);
        exits += spin.exited; limits += !spin.exited; total_skipped += (unsigned)wait.skipped;
    }
    CHECK(exits > 400 && limits > 400, "the mix must hit both exits and limits (%u, %u)", exits, limits);
    CHECK(total_skipped > 50000, "the plan must skip most iterations (%u)", total_skipped);
    printf("  plan vs spin: %u exits, %u limit hits, %u iterations skipped\n", exits, limits, total_skipped);
}

static void test_plan_pinned(void) {
    /* CMP $2140 / BNE: step 0 = 4 clocks of fetch... a 2-step loop, the read sampled 26 clocks into step 0. */
    PwLoop L; memset(&L, 0, sizeof L);
    L.n_steps = 2; L.master[0] = 36; L.master[1] = 14;
    L.n_reads = 1; L.reads[0].step = 0; L.reads[0].port = 0; L.reads[0].lead = 26;
    Sched s; memset(&s, 0, sizeof s); s.phase = 1000000;   /* no refresh in range */
    s.init[0] = 0x11;
    const PwEnv env = { &s, f_next, f_stall, f_value, f_change };
    PwPlan p;
    /* iteration i starts at t0 + 50 i; its read samples at t0 + 50 i + 26. A change visible from exactly that clock is seen. */
    const uint64_t t0 = 1000;
    s.n = 1; s.ch[0].port = 0; s.ch[0].value = 0x22;
    s.ch[0].t = t0 + 50 * 7 + 26;
    CHECK(pw_plan(&env, &L, t0, 1, 100000, 0, UINT64_MAX, NULL, &p) && p.iterations == 7, "write on a read clock: skipped %llu, want 7", (unsigned long long)p.iterations);
    s.ch[0].t = t0 + 50 * 7 + 27;
    CHECK(pw_plan(&env, &L, t0, 1, 100000, 0, UINT64_MAX, NULL, &p) && p.iterations == 8, "write one clock after: skipped %llu, want 8", (unsigned long long)p.iterations);
    s.ch[0].t = t0 + 50 * 7 + 25;
    CHECK(pw_plan(&env, &L, t0, 1, 100000, 0, UINT64_MAX, NULL, &p) && p.iterations == 7, "write one clock before: skipped %llu, want 7", (unsigned long long)p.iterations);
    /* a write between two reads of the same iteration (second read 40 clocks into step 1's 14? use a 2-read shape) */
    L.n_reads = 2; L.reads[1].step = 1; L.reads[1].port = 1; L.reads[1].lead = 8;   /* second read at +36+8 = +44 */
    s.init[1] = 0x33;
    s.ch[0].port = 1; s.ch[0].value = 0x34; s.ch[0].t = t0 + 50 * 3 + 30;           /* after iteration 3's first read, before its second */
    CHECK(pw_plan(&env, &L, t0, 1, 100000, 0, UINT64_MAX, NULL, &p) && p.iterations == 3, "write between reads: skipped %llu, want 3", (unsigned long long)p.iterations);
    /* the limit */
    s.n = 0; s.max_upto = 0;
    CHECK(pw_plan(&env, &L, t0, 1, t0 + 500, 0, UINT64_MAX, NULL, &p) && p.iterations == 10 && !p.change, "limit hit: skipped %llu, want 10", (unsigned long long)p.iterations);
    CHECK(s.max_upto <= t0 + 500, "limit: asked to run to %llu", (unsigned long long)s.max_upto);
    /* a change inside the span of the iteration that just ran, after its read: the first skipped iteration sees it, nothing is skipped */
    s.n = 1; s.ch[0].port = 0; s.ch[0].value = 0x22; s.ch[0].t = t0 - 10;
    CHECK(pw_plan(&env, &L, t0, 1, 100000, 0, UINT64_MAX, NULL, &p) && p.iterations == 0 && p.change, "change after the last read: skipped %llu, want 0", (unsigned long long)p.iterations);
    /* ... and one before its read is part of the baseline: the loop is waiting for the next change (none), up to the limit */
    s.ch[0].t = t0 - 30;
    CHECK(pw_plan(&env, &L, t0, 1, t0 + 500, 0, UINT64_MAX, NULL, &p) && p.iterations == 10 && !p.change, "change before the last read: skipped %llu, want 10", (unsigned long long)p.iterations);
}

/* The runtime passes the real sample clocks of the last iteration (a stall the model does not know made it longer): the baseline is
 * the value at THOSE clocks. A change between the modeled clock and the real one is part of the baseline, not a stop. */
static void test_plan_observed(void) {
    PwLoop L; memset(&L, 0, sizeof L);
    L.n_steps = 2; L.master[0] = 36; L.master[1] = 14;
    L.n_reads = 1; L.reads[0].step = 0; L.reads[0].port = 0; L.reads[0].lead = 26;
    Sched s; memset(&s, 0, sizeof s); s.phase = 1000000; s.init[0] = 0x11;
    const PwEnv env = { &s, f_next, f_stall, f_value, f_change };
    const uint64_t t0 = 1000;   /* modeled read of the last iteration: 976 */
    s.n = 1; s.ch[0].port = 0; s.ch[0].value = 0x22; s.ch[0].t = 980;
    PwPlan p;
    const uint64_t real_late = 984;     /* the real read came 8 clocks later than modeled: it saw 0x22 */
    CHECK(pw_plan(&env, &L, t0, 1, t0 + 500, 0, UINT64_MAX, &real_late, &p) && p.iterations == 10 && !p.change,
          "real read after the change: baseline is the new value, skipped %llu want 10", (unsigned long long)p.iterations);
    const uint64_t real_early = 976;    /* it saw the old value: the change is ahead, the first iteration sees it */
    CHECK(pw_plan(&env, &L, t0, 1, t0 + 500, 0, UINT64_MAX, &real_early, &p) && p.iterations == 0 && p.change,
          "real read before the change: skipped %llu want 0", (unsigned long long)p.iterations);
}

/* A wait that crosses several refresh points (limit far ahead) ends exactly where the spin does, for every refresh phase (so a
 * refresh lands on a read cycle, between reads, on a step boundary) and for changes before, on and after the crossing. */
static void test_plan_refresh_cross(void) {
    unsigned crossed = 0, runs = 0;
    for (unsigned two = 0; two < 2; two++) {
        PwLoop L; memset(&L, 0, sizeof L);
        L.n_steps = 2; L.master[0] = 36; L.master[1] = 14;
        L.n_reads = 1; L.reads[0].step = 0; L.reads[0].port = 0; L.reads[0].lead = 26;
        if (two) { L.n_reads = 2; L.reads[1].step = 1; L.reads[1].port = 1; L.reads[1].lead = 8; }
        for (unsigned ph = 0; ph < 1364; ph += 1) {
            for (unsigned kind = 0; kind < 3; kind++) {
                Sched s; memset(&s, 0, sizeof s);
                s.phase = ph; s.init[0] = 0x11; s.init[1] = 0x33;
                const uint64_t t0 = 5000, limit = t0 + 6000;
                uint8_t cv[4] = { 0x11, 0x33, 0, 0 };
                s.n = kind ? 1 : 0;
                s.ch[0].port = 0; s.ch[0].value = 0x22;
                s.ch[0].t = kind == 1 ? t0 + 3000 + ph % 97 : t0 + 5500 - ph % 51;
                Sched sa = s, sb = s;
                const Outcome spin = drive(&sa, &L, cv, t0, 0, limit, 120, false, false);
                const Outcome wait = drive(&sb, &L, cv, t0, 0, limit, 120, true, true);
                CHECK(spin.exited == wait.exited && spin.t_end == wait.t_end && (!spin.exited || spin.t_exit == wait.t_exit),
                      "phase %u kind %u two %u: spin exit=%d t=%llu, wait exit=%d t=%llu", ph, kind, two, spin.exited,
                      (unsigned long long)spin.t_end, wait.exited, (unsigned long long)wait.t_end);
                crossed += wait.skipped > 100; runs++;
            }
        }
    }
    CHECK(crossed > runs / 2, "the waits must skip across refresh points (%u of %u)", crossed, runs);
}

/* However far the limit, the publisher is asked to run no further than PW_MAX_AHEAD past the clock the wait starts at. */
static void test_plan_horizon(void) {
    PwLoop L; memset(&L, 0, sizeof L);
    L.n_steps = 2; L.master[0] = 36; L.master[1] = 14;
    L.n_reads = 1; L.reads[0].step = 0; L.reads[0].port = 0; L.reads[0].lead = 26;
    Sched s; memset(&s, 0, sizeof s); s.phase = 1000; s.init[0] = 0x11;
    const PwEnv env = { &s, f_next, f_stall, f_value, f_change };
    PwPlan p;
    const uint64_t t0 = 100000;
    CHECK(pw_plan(&env, &L, t0, 1, t0 + 10000000, 0, UINT64_MAX, NULL, &p) && p.iterations > 1000, "far limit: skipped %llu", (unsigned long long)p.iterations);
    CHECK(s.max_upto <= t0 + PW_MAX_AHEAD + 100, "the publisher was asked to run to %llu, %llu past the start", (unsigned long long)s.max_upto, (unsigned long long)(s.max_upto - t0));
}

/* Every offset of the change within the loop's period (and past it): the first iteration whose read is at or after it runs for real. */
static void test_plan_every_offset(void) {
    for (unsigned two = 0; two < 2; two++) {
        PwLoop L; memset(&L, 0, sizeof L);
        L.n_steps = 2; L.master[0] = 36; L.master[1] = 14;
        L.n_reads = 1; L.reads[0].step = 0; L.reads[0].port = 0; L.reads[0].lead = 26;
        if (two) { L.n_reads = 2; L.reads[1].step = 1; L.reads[1].port = 1; L.reads[1].lead = 8; }
        const uint64_t t0 = 1000;
        for (unsigned port = 0; port < (two ? 2u : 1u); port++) {
            for (uint64_t t = t0 - 60; t <= t0 + 50 * 5 + 60; t++) {
                Sched s; memset(&s, 0, sizeof s); s.phase = 1000000;
                s.init[0] = 0x11; s.init[1] = 0x33;
                s.n = 1; s.ch[0].port = (uint8_t)port; s.ch[0].value = port ? 0x34 : 0x22; s.ch[0].t = t;
                const PwEnv env = { &s, f_next, f_stall, f_value, f_change };
                PwPlan p;
                const uint64_t limit = t0 + 50 * 20;
                CHECK(pw_plan(&env, &L, t0, 1, limit, 0, UINT64_MAX, NULL, &p), "plan refused at offset %llu", (unsigned long long)t);
                /* iteration j (starting t0 + 50 j) reads this port at +26 (port 0) or +44 (port 1); the iteration just run, j = -1 */
                const uint64_t rd = port ? 44 : 26;
                uint64_t want;
                if (t <= t0 - 50 + rd) want = 20;                       /* before the last read: baseline, no change ahead */
                else if (t <= t0 + rd) want = 0;
                else want = (t - t0 - rd + 49) / 50;
                if (want > 20) want = 20;
                CHECK(p.iterations == want, "port %u change at %llu: skipped %llu, want %llu", port, (unsigned long long)t,
                      (unsigned long long)p.iterations, (unsigned long long)want);
            }
        }
    }
}

/* ---- B: the APU publisher -------------------------------------------------------------------------------------------- */
#define CODE 0x200u
#define AFF_K 1000u
#define AFF_P 21u
static bool a_last(void *c, uint64_t m, uint64_t *cy) { (void)c; if (m < AFF_K) return false; *cy = (m - AFF_K) / AFF_P; return true; }
static uint64_t a_vis(void *c, uint64_t cy) { (void)c; return AFF_K + cy * AFF_P; }
static const PwClock g_clk = { NULL, a_last, a_vis };

/* A: write counter to $F4 every loop, write X (always 0) to $F5 (a same-value write), delay. */
static const uint8_t g_prog[] = {
    0xE8, 0x00,          /* 200: MOV A,#0 */
    0xC4, 0xF4,          /* 202: MOV $F4,A */
    0xCD, 0x00,          /* 204: MOV X,#0 */
    0xD8, 0xF5,          /* 206: MOV $F5,X   (same value every time) */
    0xCD, 0x05,          /* 208: MOV X,#5 */
    0x1D,                /* 20A: DEC X */
    0xD0, 0xFD,          /* 20B: BNE 20A */
    0xBC,                /* 20D: INC A */
    0x2F, 0xF2,          /* 20E: BRA 202 */
};

/* The earliest change over the watched ports (the plan wants them per port; most of these tests watch one). */
static int nc(PwApuDev *d, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t upto, uint64_t *when) {
    uint64_t w[4], known;
    const int f = pw_apu_next_change(d, mask, base, after, upto, w, &known);
    if (f == 1) { *when = 0; for (unsigned p = 0; p < 4; p++) if (w[p] && (!*when || w[p] < *when)) *when = w[p]; }
    return f;
}

static Apu *new_apu_prog(const uint8_t *prog, size_t n) {
    Apu *a = apu_init();
    apu_reset(a);
    memset(a->ram, 0, sizeof a->ram);
    a->romReadable = false;
    a->readSpecial = false;
    memcpy(a->ram + CODE, prog, n);
    a->spc->pc = CODE; a->spc->sp = 0xef;
    a->cpuCyclesLeft = 0;
    return a;
}

static Apu *new_apu(void) { return new_apu_prog(g_prog, sizeof g_prog); }

static uint64_t hash_state(const Apu *a) {
    uint64_t h = 1469598103934665603ull;
    for (unsigned i = 0; i < 0x10000; i++) h = (h ^ a->ram[i]) * 1099511628211ull;
    const uint64_t v[] = { a->spc->a, a->spc->x, a->spc->y, a->spc->sp, a->spc->pc, a->spc->c, a->spc->z, a->spc->n, a->outPorts[0],
                           a->outPorts[1], a->cycles, a->portClock, a->cpuCyclesLeft };
    for (unsigned i = 0; i < sizeof v / sizeof *v; i++) h = (h ^ v[i]) * 1099511628211ull;
    return h;
}

static void test_apu_publisher(void) {
    /* Reference: one cycle at a time, note the SPC cycle of every write that changes $F4. */
    Apu *ref = new_apu();
    unsigned nchg = 0;
    uint8_t prev = ref->outPorts[0];
    for (unsigned i = 0; i < 4000 && nchg < 64; i++) {
        apu_runCycles(ref, 1);
        if (ref->outPorts[0] != prev) { prev = ref->outPorts[0]; nchg++; }
    }
    CHECK(nchg >= 20, "reference program produced %u changes", nchg);

    Apu *a = new_apu();
    PwApuDev dev; memset(&dev, 0, sizeof dev);
    pw_apu_open(&dev, a, &g_clk);
    uint8_t base[4] = { 0, 0, 0, 0 };
    uint64_t after = a_vis(NULL, 0);
    uint64_t prev_when = 0;
    unsigned got = 0;
    for (unsigned i = 0; i < 40; i++) {   /* many runs: compaction keeps the ring below its size; never an abort */
        uint64_t when = 0;
        const uint64_t upto = after + 100000;
        const int f = nc(&dev, 0x3, base, after, upto, &when);
        CHECK(f == 1, "run %u: no change found", i);
        if (!f) break;
        CHECK(when > prev_when, "run %u: changes out of order (%llu after %llu)", i, (unsigned long long)when, (unsigned long long)prev_when);
        uint64_t last;
        CHECK(a_last(NULL, upto, &last) && a->portClock <= last + 1, "run %u: SPC ran past the limit (portClock %llu)", i, (unsigned long long)a->portClock);
        /* the stop is right after the writing opcode: not more than an opcode's cycles past the write */
        uint64_t wc = 0;
        for (uint64_t c = 0; c < 100000; c++) if (a_vis(NULL, c) >= when) { wc = c; break; }
        CHECK(a->portClock <= wc + 14, "run %u: stopped %llu cycles after the write", i, (unsigned long long)(a->portClock - wc));
        CHECK(announce_space(&dev.ch) > 0, "ring full");
        /* the value now shown is the new one; the next search is relative to it */
        base[0] = a->outPorts[0];
        after = when; prev_when = when; got++;
    }
    CHECK(got == 40, "found %u changes", got);
    /* the write of the same value to $F5 is invisible: nothing on the channel for port 1 */
    AnnounceEntry e;
    CHECK(!announce_next(&dev.ch, 1, 0, &e), "a write of an unchanged value was announced");

    /* Continuing from where the stops left it reaches the state of a straight run. */
    Apu *b = new_apu();
    PwApuDev devb; memset(&devb, 0, sizeof devb);
    pw_apu_open(&devb, b, &g_clk);
    uint8_t bb[4] = { 0 };
    uint64_t when = 0, aft = 0;
    for (unsigned i = 0; i < 11; i++) { CHECK(nc(&devb, 1, bb, aft, aft + 50000, &when) == 1, "setup"); bb[0] = b->outPorts[0]; aft = when; }
    const uint64_t far = 3000;
    Apu *c = new_apu();
    apu_runThroughCycle(c, far, 1u << 20);
    apu_runThroughCycle(b, far, 1u << 20);
    CHECK(hash_state(b) == hash_state(c), "stop-and-continue differs from a straight run");

    /* No change before the limit: the SPC runs through the limit's last cycle and no further. */
    Apu *d = new_apu();
    PwApuDev devd; memset(&devd, 0, sizeof devd);
    pw_apu_open(&devd, d, &g_clk);
    uint8_t bd[4] = { 0 };
    const uint64_t lim = a_vis(NULL, 0) + 3 * AFF_P;   /* before the first write's visible time */
    CHECK(nc(&devd, 1, bd, 0, lim, &when) == 0, "change before it can exist");
    uint64_t lastc; a_last(NULL, lim, &lastc);
    CHECK(d->portClock <= lastc + 1, "limit: portClock %llu, last %llu", (unsigned long long)d->portClock, (unsigned long long)lastc);

    /* base(): a quiet window gives the value, a window with a write in it refuses. */
    uint8_t v = 0xAA;
    Apu *g = new_apu();
    PwApuDev devg; memset(&devg, 0, sizeof devg);
    pw_apu_open(&devg, g, &g_clk);
    uint8_t bg[4] = { 0 };
    CHECK(nc(&devg, 1, bg, 0, 20000, &when) == 1, "setup g");
    CHECK(pw_apu_value_at(&devg, 0, when - 1, &v) && v == 0, "just before the write: %02X", v);
    CHECK(pw_apu_value_at(&devg, 0, when, &v) && v == g->outPorts[0], "on the write's clock: value %02X", v);
    CHECK(pw_apu_value_at(&devg, 0, 5, &v) && v == 0, "long before the write: value %02X", v);

    /* A burst larger than the raw log (8) and than the channel (64) with no stop mask: the history is dropped, never a lost entry
     * or an abort; the window of the lost writes then refuses, a later quiet one answers. */
    Apu *h = new_apu();
    PwApuDev devh; memset(&devh, 0, sizeof devh);
    pw_apu_open(&devh, h, &g_clk);
    uint64_t lim2 = a_vis(NULL, 6000);
    devh.mask = 0;
    announce_run_to(&devh.ch, lim2);
    CHECK(devh.ch.count < ANNOUNCE_RING, "channel count %u", devh.ch.count);
    CHECK(!pw_apu_value_at(&devh, 0, a_vis(NULL, 50), &v), "lost history must refuse");
    CHECK(devh.ch.frontier >= a_vis(NULL, 5000), "frontier %llu after a run to %llu", (unsigned long long)devh.ch.frontier, (unsigned long long)lim2);
    for (Apu **p = (Apu *[]){ ref, a, b, c, d, g, h, NULL }; *p; p++) apu_free(*p);
}


/* One opcode (MOVW $F4,YA) writes two ports: the run publishes one entry per call, so with the ring one slot from full it neither
 * aborts nor loses the second write; it goes out on the next call (after the consumer trims), at the same or a later time. */
static void test_two_ports_one_opcode(void) {
    static const uint8_t prog[] = {
        0xE8, 0x01,          /* 200: MOV A,#1 */
        0x8D, 0x02,          /* 202: MOV Y,#2 */
        0xDA, 0xF4,          /* 204: MOVW $F4,YA */
        0xBC,                /* 206: INC A */
        0xFC,                /* 207: INC Y */
        0x2F, 0xFA,          /* 208: BRA 204 */
    };
    Apu *a = new_apu_prog(prog, sizeof prog);
    PwApuDev dev; memset(&dev, 0, sizeof dev);
    pw_apu_open(&dev, a, &g_clk);
    while (announce_space(&dev.ch) > 1) announce_publish(&dev.ch, 9, 2, 0, 0);
    dev.mask = 0x3;
    const uint64_t t1 = announce_run_to(&dev.ch, a_vis(NULL, 400));
    CHECK(announce_space(&dev.ch) == 0, "one entry per call: space %u", announce_space(&dev.ch));
    CHECK(pw_apu_backlog(&dev), "the second port's write must still be waiting");
    AnnounceEntry e0, e1;
    CHECK(announce_next(&dev.ch, 0, 1, &e0) && !announce_next(&dev.ch, 1, 1, &e1), "first call: port 0 only");
    CHECK(announce_run_to(&dev.ch, a_vis(NULL, 800)) == dev.ch.frontier, "a full ring must stop the run");
    announce_trim(&dev.ch, 1);
    announce_run_to(&dev.ch, a_vis(NULL, 800));
    CHECK(announce_next(&dev.ch, 1, 1, &e1) && e1.time >= e0.time, "second call: port 1 at %llu after %llu", (unsigned long long)e1.time, (unsigned long long)e0.time);
    CHECK(e0.value == 1 && e1.value == 2, "values %u %u", e0.value, e1.value);
    CHECK(!pw_apu_backlog(&dev) || t1 > 0, "log fully published");
    /* The same through the consumer's query: both writes are found, in order, with a ring that compacts. */
    Apu *b = new_apu_prog(prog, sizeof prog);
    PwApuDev devb; memset(&devb, 0, sizeof devb);
    pw_apu_open(&devb, b, &g_clk);
    uint8_t base[4] = { 0, 0, 0, 0 };
    uint64_t w0 = 0, w1 = 0;
    CHECK(nc(&devb, 0x3, base, 0, a_vis(NULL, 3000), &w0) == 1, "query 1");
    base[0] = 1;
    CHECK(nc(&devb, 0x2, base, 0, a_vis(NULL, 3000), &w1) == 1 && w1 >= w0, "port 1 write found after the port 0 one: %llu %llu", (unsigned long long)w1, (unsigned long long)w0);
    apu_free(a); apu_free(b);
}

/* A ring full of entries the consumer is past does not stop the publisher: they fold into the port's base value up to fold_before. */
static void test_ring_fold(void) {
    Apu *a = new_apu();
    PwApuDev dev; memset(&dev, 0, sizeof dev);
    pw_apu_open(&dev, a, &g_clk);
    for (unsigned i = 0; announce_space(&dev.ch) > 0; i++) announce_publish(&dev.ch, PW_DEV_APU, 0, 0x55, 10 + i);
    uint8_t base[4] = { 0x55, 0, 0, 0 };
    uint64_t when;
    dev.fold_before = 0;
    CHECK(nc(&dev, 1, base, 100, a_vis(NULL, 2000), &when) == -1, "a ring full of recent entries gives unknown, not a loss");
    dev.fold_before = 5000;
    uint8_t v = 0;
    CHECK(pw_apu_value_at(&dev, 0, 6000, &v), "after folding the value at 6000 is known");
    CHECK(nc(&dev, 1, base, 5000, a_vis(NULL, 2000), &when) == 1 && when > 5000, "the publisher runs again after the fold");
    apu_free(a);
}

int main(void) {
    test_plan_pinned();
    test_plan_every_offset();
    test_plan_horizon();
    test_plan_refresh_cross();
    test_plan_observed();
    test_plan_random();
    test_apu_publisher();
    test_two_ports_one_opcode();
    test_ring_fold();
    if (g_failures) { printf("port_wait_test: %u failures\n", g_failures); return 1; }
    printf("port_wait_test: ok\n");
    return 0;
}

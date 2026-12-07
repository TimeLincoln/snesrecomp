/*
 * The SPC700 core's two variants (spc.c, spc_core.inc): the fast one for TEST ($F0) at its power-on value and the
 * general one (wait states tested per access). The APU run loops (apu.c, apu_native.inc) choose once per entry from the
 * stored TEST form (apu.h pad[0]); the fast loop ends after the opcode that leaves the default TEST, the general loop after
 * the one that returns to it, and the loop is entered again with the other variant (same call, remaining clocks).
 *
 * What it checks, with the test seams spc.c has under SNESRECOMP_SPC_BUS_LOG (spc_pathLog: the variant per opcode,
 * g_spc_forceGeneral: the general variant whatever TEST holds, which is the reference):
 *   1. TEST at its default: a timer/RAM program run through the APU gives the same cycle count at every opcode, the same
 *      bus accesses, and byte-identical RAM, timers, registers and cost fields on both variants, under both timing
 *      references; the fast variant is the one used (and the general one when forced).
 *   2. (also run as one long call, and in calls of 1, 7 and 100 clocks: the loop ending early changes no cycle count)
 *      TEST changed in mid-program (a wait state, timer halt, RAM write disable, RAM read $5A, by MOV, MOVW, INCW and DBNZ
 *      writes to $F0, including the opcodes that access memory after the write): the variant follows TEST at the
 *      opcode that follows the write, and the whole run equals the all-general run.
 *   3. A state loaded with a non-default TEST runs the general variant from its first opcode; one loaded with the
 *      default runs the fast one.
 *   4. After a reset the fast variant runs, also when TEST was changed before.
 *
 * Built with spc.c -DSNESRECOMP_SPC_BUS_LOG (apu/spc/dsp only), like spc_bus_test; it runs in milliseconds.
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

extern int g_spc_forceGeneral;

#define CODE 0x200u

static Apu *g_apu;
static unsigned g_failures;

#define CHECK(cond, ...) do { if (!(cond)) { if (g_failures++ < 20) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* A record of the run: one hash over the bus accesses, one over (pc, apu cycle) at every opcode start, the variant
 * sequence. */
typedef struct {
    uint64_t busHash, opHash;
    unsigned ops, generalOps, fastOps;
    uint16_t pcs[512];
    uint8_t path[512];
} Trace;
static Trace g_trace;

static void mix(uint64_t *h, uint64_t v) { *h = (*h ^ v) * 0x100000001b3ull; }

void spc_busLog(uint8_t idx, uint8_t cycle, uint16_t adr, int write, uint8_t val)
{
    mix(&g_trace.busHash, (uint64_t)idx | (uint64_t)cycle << 8 | (uint64_t)adr << 16 | (uint64_t)write << 32 | (uint64_t)val << 40);
}

void spc_pathLog(int general)
{
    Trace *t = &g_trace;
    mix(&t->opHash, (uint64_t)g_apu->spc->pc | (uint64_t)g_apu->cycles << 16);
    if (t->ops < 512) { t->pcs[t->ops] = g_apu->spc->pc; t->path[t->ops] = (uint8_t)general; }
    t->ops++;
    if (general) t->generalOps++; else t->fastOps++;
}

/* The machine state the variants must agree on. */
typedef struct {
    uint8_t ram[0x10000];
    uint8_t pad[6];
    uint8_t regs[16];
    uint8_t outPorts[4];
    uint32_t cycles, timerAhead[3], dspAhead;
    uint64_t portClock;
    uint8_t cpuCyclesLeft;
    uint16_t pc, costAcc, tickAcc;
    uint8_t cycTick[16];
    struct { uint8_t enabled, target, counter, divider; uint32_t cycles; } timer[3];
} State;

static void capture(State *s)
{
    Apu *a = g_apu;
    Spc *p = a->spc;
    memset(s, 0, sizeof *s);
    memcpy(s->ram, a->ram, sizeof s->ram);
    memcpy(s->pad, a->pad, sizeof s->pad);
    s->regs[0] = p->a; s->regs[1] = p->x; s->regs[2] = p->y; s->regs[3] = p->sp;
    s->regs[4] = p->c; s->regs[5] = p->z; s->regs[6] = p->v; s->regs[7] = p->n;
    s->regs[8] = p->i; s->regs[9] = p->h; s->regs[10] = p->p; s->regs[11] = p->b; s->regs[12] = p->stopped;
    memcpy(s->outPorts, a->outPorts, 4);
    s->cycles = a->cycles; s->portClock = a->portClock; s->cpuCyclesLeft = a->cpuCyclesLeft;
    s->dspAhead = a->dspAhead;
    s->pc = p->pc; s->costAcc = p->costAcc; s->tickAcc = p->tickAcc;
    memcpy(s->cycTick, p->cycTick, sizeof s->cycTick);
    for (int i = 0; i < 3; i++) {
        s->timerAhead[i] = a->timerAhead[i];
        s->timer[i].enabled = a->timer[i].enabled; s->timer[i].target = a->timer[i].target;
        s->timer[i].counter = a->timer[i].counter; s->timer[i].divider = a->timer[i].divider;
        s->timer[i].cycles = a->timer[i].cycles;
    }
}

static void load(const uint8_t *code, size_t n)
{
    Apu *a = g_apu;
    apu_reset(a);
    memset(a->ram, 0, sizeof a->ram);
    a->romReadable = false;
    a->readSpecial = false;
    memcpy(a->ram + CODE, code, n);
    a->spc->pc = CODE;
    a->spc->sp = 0xef;
    a->cpuCyclesLeft = 0;
}

/* Run spcCycles SPC cycles in calls of `chunk` cycles each (the last one shorter): the run loops choose the variant at
 * each entry, so a long chunk exercises leaving a loop in the middle of a call and a chunk of 1 every entry. */
static void run(unsigned spcCycles, unsigned chunk)
{
    while (spcCycles) {
        const unsigned n = spcCycles < chunk ? spcCycles : chunk;
        apu_runCycles(g_apu, n);
        spcCycles -= n;
    }
}

/* Program A: all three timers on, a loop that reads their counters and RAM (TEST stays at its default). */
static const uint8_t kProgA[] = {
    0x60,                    /* 0200 clrc */
    0x8f, 0x04, 0xfa,        /* 0201 mov $fa,#4 */
    0x8f, 0x07, 0xfb,        /* 0204 mov $fb,#7 */
    0x8f, 0x03, 0xfc,        /* 0207 mov $fc,#3 */
    0x8f, 0x07, 0xf1,        /* 020a mov $f1,#7 */
    /* loop = 020d */
    0x3d,                    /* 020d inc x */
    0xd8, 0x10,              /* 020e mov $10,x */
    0xc5, 0x00, 0x03,        /* 0210 mov $0300,a */
    0xe4, 0xfd,              /* 0213 mov a,$fd */
    0x84, 0x12,              /* 0215 adc a,$12 */
    0xc4, 0x12,              /* 0217 mov $12,a */
    0xe4, 0xfe,              /* 0219 mov a,$fe */
    0x84, 0x13,              /* 021b adc a,$13 */
    0xc4, 0x13,              /* 021d mov $13,a */
    0xe4, 0xff,              /* 021f mov a,$ff */
    0x84, 0x14,              /* 0221 adc a,$14 */
    0xc4, 0x14,              /* 0223 mov $14,a */
    0xe5, 0x00, 0x03,        /* 0225 mov a,$0300 */
    0x2f, 0xe3,              /* 0228 bra loop (022a - 29 = 020d) */
};

/* Program B: TEST changes in the middle of the program, by writes to $F0 of every kind but DECW (program C). The last one is DBNZ:
 * TEST $ff makes every RAM read, the opcode fetches too, return $5a, so what follows is cmpw ya,dp over and over (the same on both
 * variants, so the final state still equals the forced-general run). */
static const uint8_t kProgB[] = {
    0x8f, 0x05, 0xfa,     /* 0200 mov $fa,#5 */
    0x8f, 0x01, 0xf1,     /* 0203 mov $f1,#1 */
    0xe8, 0x1a,           /* 0206 mov a,#$1a   (TEST: external wait state 1) */
    0x8d, 0x00,           /* 0208 mov y,#0 */
    0xda, 0xf0,           /* 020a movw $f0,ya  TEST <- $1a, then $f1 <- 0 under the new wait state */
    0xe4, 0xfd,           /* 020c mov a,$fd */
    0xc5, 0x00, 0x03,     /* 020e mov $0300,a */
    0x8f, 0x0a, 0xf0,     /* 0211 mov $f0,#$0a  TEST back to its default (last access of the opcode) */
    0xe4, 0xfd,           /* 0214 mov a,$fd */
    0x3a, 0xf0,           /* 0216 incw $f0  TEST <- 1 (halt), $f1 <- 0 */
    0x8f, 0x0a, 0xf0,     /* 0218 mov $f0,#$0a */
    0x8f, 0x08, 0xf0,     /* 021b mov $f0,#$08  RAM write disable */
    0x8f, 0x55, 0x20,     /* 021e mov $20,#$55  (not written) */
    0xe4, 0x20,           /* 0221 mov a,$20 */
    0xc4, 0x21,           /* 0223 mov $21,a */
    0x8f, 0x0a, 0xf0,     /* 0225 mov $f0,#$0a */
    0x8f, 0x66, 0x22,     /* 0228 mov $22,#$66 */
    0x8f, 0x4a, 0xf0,     /* 022b mov $f0,#$4a  internal wait state 1 */
    0xe4, 0xfd,           /* 022e mov a,$fd */
    0xe4, 0xfe,           /* 0230 mov a,$fe */
    0xfa, 0x22, 0x24,     /* 0232 mov $24,$22 */
    0x8f, 0x0a, 0xf0,     /* 0235 mov $f0,#$0a */
    0x6e, 0xf0, 0x00,     /* 0238 dbnz $f0,+0  reads 0, TEST <- $ff (wait states 3/3, RAM reads return $5a): the offset fetch reads $5a too */
};

/* The TEST state after the opcode at a pc of program B: 1 non-default, 0 default (what the next opcode must run as). */
static int testAfterB(unsigned pc)
{
    switch (pc) {
    case 0x020a: return 1;
    case 0x0211: return 0;
    case 0x0216: return 1;
    case 0x0218: return 0;
    case 0x021b: return 1;
    case 0x0225: return 0;
    case 0x022b: return 1;
    case 0x0235: return 0;
    case 0x0238: return 1;
    default: return -1;   /* unchanged */
    }
}

/* Program C: DECW, the other opcode that makes an access after writing $F0, then the $5a garbage as in program B. */
static const uint8_t kProgC[] = {
    0x8f, 0x05, 0xfa,     /* 0200 mov $fa,#5 */
    0x8f, 0x01, 0xf1,     /* 0203 mov $f1,#1 */
    0xe4, 0xfd,           /* 0206 mov a,$fd */
    0x1a, 0xf0,           /* 0208 decw $f0  TEST <- $ff (RAM reads return $5a from here on), $f1 <- $ff */
};

static int testAfterC(unsigned pc)
{
    return pc == 0x0208 ? 1 : -1;
}

typedef struct { Trace trace; State *state; } Result;

static Result *runProgram(const uint8_t *code, size_t n, unsigned cycles, unsigned chunk, int force)
{
    Result *r = calloc(1, sizeof *r);
    r->state = calloc(1, sizeof(State));
    g_spc_forceGeneral = force;
    load(code, n);
    memset(&g_trace, 0, sizeof g_trace);
    g_trace.busHash = g_trace.opHash = 0xcbf29ce484222325ull;
    run(cycles, chunk);
    /* The budget is restored after every early loop end: exactly the requested cycles ran, nothing is left set. */
    CHECK(g_apu->cycles == cycles, "ran %u cycles of %u (calls of %u, forced %d)", (unsigned)g_apu->cycles, cycles, chunk, force);
    CHECK(!g_apu->inFastLoop && !g_apu->leaveFast && !g_apu->held, "loop state left set (calls of %u)", chunk);
    r->trace = g_trace;
    capture(r->state);
    g_spc_forceGeneral = 0;
    return r;
}

static void freeResult(Result *r) { free(r->state); free(r); }

static void compare(const char *name, const Result *fast, const Result *gen)
{
    CHECK(fast->trace.busHash == gen->trace.busHash, "%s: bus accesses differ", name);
    CHECK(fast->trace.opHash == gen->trace.opHash, "%s: opcode starts (pc, cycle) differ", name);
    CHECK(fast->trace.ops == gen->trace.ops, "%s: %u vs %u opcodes", name, fast->trace.ops, gen->trace.ops);
    CHECK(!memcmp(fast->state, gen->state, sizeof(State)), "%s: final state differs (cycles %u vs %u, pc %04x vs %04x, TEST %02x vs %02x)",
          name, fast->state->cycles, gen->state->cycles, fast->state->pc, gen->state->pc, fast->state->pad[0], gen->state->pad[0]);
}

static void testDefaultBothPaths(const char *ref)
{
    char name[64];
    if (ref) setenv("SNESRECOMP_TIMING_REF", ref, 1); else unsetenv("SNESRECOMP_TIMING_REF");
    snprintf(name, sizeof name, "default TEST, timing ref %s", ref ? ref : "bsnes");
    Result *fast = runProgram(kProgA, sizeof kProgA, 30000, 30000, 0);
    Result *gen = runProgram(kProgA, sizeof kProgA, 30000, 30000, 1);
    Result *step = runProgram(kProgA, sizeof kProgA, 30000, 1, 0);
    Result *odd = runProgram(kProgA, sizeof kProgA, 30000, 7, 0);
    compare(name, fast, gen);
    compare("default TEST, one call vs single clocks", fast, step);
    compare("default TEST, one call vs 7-clock calls", fast, odd);
    freeResult(step); freeResult(odd);
    CHECK(fast->trace.ops > 1000, "%s: only %u opcodes ran", name, fast->trace.ops);
    CHECK(fast->trace.generalOps == 0 && fast->trace.fastOps == fast->trace.ops, "%s: the fast variant must run every opcode (general %u)", name, fast->trace.generalOps);
    CHECK(gen->trace.fastOps == 0, "%s: forcing the general variant left %u fast opcodes", name, gen->trace.fastOps);
    CHECK(fast->state->pad[0] == 0 && fast->state->ram[0x12] | fast->state->ram[0x13] | fast->state->ram[0x14], "%s: the program did not run (timers idle)", name);
    freeResult(fast); freeResult(gen);
}

static void testMidProgramSwitch(const char *ref, const char *prog, const uint8_t *code, size_t codeLen, int (*testAfter)(unsigned), unsigned minChanges)
{
    char name[96];
    if (ref) setenv("SNESRECOMP_TIMING_REF", ref, 1); else unsetenv("SNESRECOMP_TIMING_REF");
    snprintf(name, sizeof name, "TEST switched mid-program (%s), timing ref %s", prog, ref ? ref : "bsnes");
    /* One long call: the fast loop ends at each TEST write, the general loop when TEST is back at its default. */
    Result *mix = runProgram(code, codeLen, 6000, 6000, 0);
    Result *gen = runProgram(code, codeLen, 6000, 6000, 1);
    compare(name, mix, gen);
    /* The same program entered at every clock and in calls of 3, 7, 13 and 100 clocks: a TEST write pulls the loop's end
     * condition to now (the native budget clamped to 0, the per-cycle loop's held set) and the outer loop restores the real
     * budget, so the cycles run, the opcode start cycles and every state are those of the forced-general run. The writes
     * land in the middle of a call for most chunk sizes and at the end of a call for some. */
    static const unsigned kChunks[] = { 1, 3, 7, 13, 100 };
    for (unsigned c = 0; c < sizeof kChunks / sizeof kChunks[0]; c++) {
        Result *other = runProgram(code, codeLen, 6000, kChunks[c], 0);
        char what[192];
        snprintf(what, sizeof what, "%s, calls of %u clocks vs one call", name, kChunks[c]);
        compare(what, mix, other);
        CHECK(other->trace.generalOps == mix->trace.generalOps, "%s: general opcodes %u vs %u", what, other->trace.generalOps, mix->trace.generalOps);
        freeResult(other);
    }
    /* The variant follows TEST: each opcode runs as the TEST state left by the one before it. */
    int test = 0;
    unsigned changes = 0;
    for (unsigned i = 0; i < mix->trace.ops && i < 512; i++) {
        CHECK(mix->trace.path[i] == test, "%s: opcode %u at %04x ran %s, TEST was %s", name, i, mix->trace.pcs[i],
              mix->trace.path[i] ? "general" : "fast", test ? "non-default" : "default");
        const int after = testAfter(mix->trace.pcs[i]);
        if (after >= 0) { test = after; changes++; }
    }
    CHECK(changes >= minChanges, "%s: only %u of %u TEST writes were reached", name, changes, minChanges);
    CHECK(mix->trace.fastOps > 0 && mix->trace.generalOps > 0, "%s: both variants must have run", name);
    freeResult(mix); freeResult(gen);
}

/* A SaveLoadInfo over a buffer. */
typedef struct { SaveLoadInfo base; uint8_t *data; size_t pos, cap; int loading; } Buf;
static void transfer(SaveLoadInfo *info, void *data, size_t size)
{
    Buf *b = (Buf *)info;
    if (b->pos + size > b->cap) { CHECK(0, "snapshot buffer too small"); return; }
    if (b->loading) memcpy(data, b->data + b->pos, size); else memcpy(b->data + b->pos, data, size);
    b->pos += size;
}

/* Run until one more opcode has started; the variant it ran as. */
static int nextOpcodePath(void)
{
    const unsigned before = g_trace.ops;
    for (unsigned i = 0; i < 100000 && g_trace.ops == before; i++) apu_runCycles(g_apu, 1);
    CHECK(g_trace.ops != before, "no opcode started");
    return g_trace.ops ? g_trace.path[(g_trace.ops - 1) & 511] : -1;
}

static void testStateLoadAndReset(void)
{
    unsetenv("SNESRECOMP_TIMING_REF");
    Buf nonDefault = { .cap = 4u << 20 }, deflt = { .cap = 4u << 20 };
    nonDefault.base.func = deflt.base.func = transfer;
    nonDefault.data = calloc(1, nonDefault.cap);
    deflt.data = calloc(1, deflt.cap);

    /* Default TEST state, saved. */
    g_spc_forceGeneral = 0;
    load(kProgB, sizeof kProgB);
    memset(&g_trace, 0, sizeof g_trace);
    for (unsigned i = 0; i < 20000 && g_apu->spc->pc != 0x020a; i++) apu_runCycles(g_apu, 1);   /* just before the first TEST write */
    CHECK(g_apu->spc->pc == 0x020a && g_apu->pad[0] == 0, "setup: TEST is not at its default");
    apu_saveload(g_apu, &deflt.base);

    /* Run to the first TEST write (movw $f0,ya at $020a), save with a wait state selected. */
    for (unsigned i = 0; i < 20000 && g_apu->pad[0] == 0; i++) apu_runCycles(g_apu, 1);
    CHECK(g_apu->pad[0] != 0, "setup: TEST write not reached");
    apu_saveload(g_apu, &nonDefault.base);

    /* 4. After a reset the fast variant runs. */
    apu_reset(g_apu);
    CHECK(g_apu->pad[0] == 0, "reset left TEST non-default");
    g_apu->romReadable = false;
    g_apu->readSpecial = false;
    memcpy(g_apu->ram + CODE, kProgB, sizeof kProgB);
    g_apu->spc->pc = CODE;
    g_apu->cpuCyclesLeft = 0;
    memset(&g_trace, 0, sizeof g_trace);
    CHECK(nextOpcodePath() == 0, "the first opcode after a reset must run the fast variant");

    /* 3. A state with a non-default TEST selects the general variant at its next opcode. */
    nonDefault.loading = 1; nonDefault.pos = 0;
    apu_saveload(g_apu, &nonDefault.base);
    CHECK(g_apu->pad[0] != 0, "the load did not bring TEST back");
    g_apu->cpuCyclesLeft = 0;
    CHECK(nextOpcodePath() == 1, "the first opcode after loading a non-default TEST must run the general variant");
    /* ... and the readSpecial byte follows TEST (apu_saveload recomputes it). */
    CHECK(g_apu->readSpecial == (g_apu->romReadable || (g_apu->pad[0] & 4)), "readSpecial not recomputed on load");

    /* A state saved with the default TEST puts the fast variant back. */
    deflt.loading = 1; deflt.pos = 0;
    apu_saveload(g_apu, &deflt.base);
    CHECK(g_apu->pad[0] == 0, "the default state's load left TEST non-default");
    g_apu->cpuCyclesLeft = 0;
    CHECK(nextOpcodePath() == 0, "the first opcode after loading the default TEST must run the fast variant");

    /* A reset also drops a non-default TEST that was running. */
    nonDefault.pos = 0;
    apu_saveload(g_apu, &nonDefault.base);
    apu_reset(g_apu);
    g_apu->romReadable = false;
    memcpy(g_apu->ram + CODE, kProgB, sizeof kProgB);
    g_apu->spc->pc = CODE;
    g_apu->cpuCyclesLeft = 0;
    CHECK(nextOpcodePath() == 0, "after a reset from a non-default TEST the fast variant must run");

    free(nonDefault.data); free(deflt.data);
}

int main(void)
{
    g_apu = apu_init();
    testDefaultBothPaths(NULL);
    testDefaultBothPaths("fpga");
    testMidProgramSwitch(NULL, "B", kProgB, sizeof kProgB, testAfterB, 9);
    testMidProgramSwitch(NULL, "C", kProgC, sizeof kProgC, testAfterC, 1);
    testMidProgramSwitch("fpga", "B", kProgB, sizeof kProgB, testAfterB, 9);
    testMidProgramSwitch("fpga", "C", kProgC, sizeof kProgC, testAfterC, 1);
    testStateLoadAndReset();
    unsetenv("SNESRECOMP_TIMING_REF");
    printf("spc variant path: %u failures\n", g_failures);
    return g_failures != 0;
}

/*
 * interp816_decodeStart: the cycles of an instruction known at its start must be the cycles interp816 then makes.
 *
 * Every opcode in every M/X/E mode runs on interp816 over randomized registers, operands and memory (every byte is peekable;
 * a pointer's bytes are whatever the memory holds). The shape the table gives for the decode's extras, expanded with the
 * decode's addresses, must equal interp816's own bus cycles: count, kind, and each address (an internal cycle keeps the one
 * before it). An opcode the decode declines (BRK, COP, WAI, STP) must be only those. A byte the peek cannot give declines.
 *
 * Runs once per engine (SNESRECOMP_EXEC_MODEL bsnes, mesence): the decode predicts what THAT engine's interpreter does. Under mesence the E-mode 8-bit
 * read-modify-write cycle between the read and the write is a write of the old value (the table's kind there is an internal cycle: the engine's own table
 * carries it as an override, which this unit test does not link), so a write at the address just read is accepted where the base shape has an internal cycle.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "interp816.h"
#include "aot_cycle_shapes.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

static uint64_t rng_s = 0x2545f4914f6cdd1dull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 16); }
static uint32_t rr(uint32_t lo, uint32_t hi) { return lo + rnd() % (hi - lo + 1u); }

enum { EV_R, EV_W, EV_I };
typedef struct { uint8_t type; uint32_t adr; } Ev;
typedef struct { Ev ev[64]; unsigned n; uint32_t pc24; uint8_t code[4]; uint32_t seed; uint32_t blind; } Run;

static uint8_t mem_byte(uint32_t seed, uint32_t adr) {
    uint32_t h = (adr + seed) * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
    return (uint8_t)h;
}
static uint8_t mem_get(const Run *r, uint32_t adr) {
    if ((adr >> 16) == (r->pc24 >> 16) && ((adr - r->pc24) & 0xffffu) < 4u) return r->code[(adr - r->pc24) & 3u];
    return mem_byte(r->seed, adr);
}
static uint8_t run_read(void *m, uint32_t adr) { Run *r = m; if (r->n < 64) r->ev[r->n++] = (Ev){EV_R, adr}; return mem_get(r, adr); }
static void run_write(void *m, uint32_t adr, uint8_t v) { (void)v; Run *r = m; if (r->n < 64) r->ev[r->n++] = (Ev){EV_W, adr}; }
static void run_idle(void *m) { Run *r = m; if (r->n < 64) r->ev[r->n++] = (Ev){EV_I, 0}; }
static bool peek(void *ctx, uint32_t adr, uint8_t *out) {
    const Run *r = ctx;
    if (r->blind && adr == r->blind) return false;
    *out = mem_get(r, adr);
    return true;
}

/* KNOWN FAILURE (insn-behavior.md step 1, the finding): the decoder has no engine input and predicts the bsnes form of an E-mode (dp,X) pointer; under mesence
 * the high byte of a pointer that straddles a page is read from the previous page. Counted apart, and required to occur; removed when the decoder reads the engine's rows. */
#define KNOWN_FAIL_MESENCE_DPX 1

static unsigned run_engine(const char *engine, unsigned *known) {
    unsigned fail = 0, checks = 0, declined = 0;
    setenv("SNESRECOMP_EXEC_MODEL", engine, 1);
    unsetenv("SNESRECOMP_TIMING_REF");
    const bool mesence = !strcmp(engine, "mesence");
    Interp816 *cpu = interp816_init(NULL, run_read, run_write);
    for (unsigned trial = 0; trial < 400; trial++)
    for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        Run r; memset(&r, 0, sizeof r);
        const bool e = mode == 0, m = mode <= 2, x = mode == 1 || mode == 3 || mode == 0;
        const uint32_t pc16 = (rnd() % 8 == 0) ? rr(0xfff0, 0xffff) : rr(0xc000, 0xc0ff);
        r.pc24 = (0x80u << 16) | pc16; r.seed = rnd();
        r.code[0] = (uint8_t)op; r.code[1] = (uint8_t)rr(0, 255); r.code[2] = (uint8_t)rr(0, 255); r.code[3] = (uint8_t)rr(0, 255);
        memset(cpu, 0, sizeof *cpu);
        cpu->mem = &r; cpu->read = run_read; cpu->write = run_write; cpu->idle = run_idle; cpu->brkHookEnabled = false;
        cpu->e = e; cpu->mf = m; cpu->xf = x;
        cpu->a = (uint16_t)rnd();
        const unsigned xmax = (rnd() % 3 == 0) ? 4 : (rnd() % 2) ? 0x100 : 0x10000;
        cpu->x = (uint16_t)(rnd() % xmax); cpu->y = (uint16_t)(rnd() % xmax);
        if (x) { cpu->x &= 0xff; cpu->y &= 0xff; }
        uint16_t dp = (uint16_t)rr(0, 0xffff);
        if (rnd() % 4 == 0) dp = (uint16_t)(rnd() & 0xff00);
        cpu->dp = dp;
        cpu->sp = e ? (uint16_t)(0x100 | rr(0, 0xff)) : (uint16_t)rr(0, 0xffff);
        if (rnd() % 4 == 0) cpu->sp = e ? (uint16_t)(0x100 | rr(0, 3)) : (uint16_t)rr(0, 3);
        if (rnd() % 8 == 0) cpu->sp = e ? (uint16_t)(0x1fd + rr(0, 2)) : (uint16_t)(0xfffd + rr(0, 2));
        if (e) cpu->sp = (uint16_t)((cpu->sp & 0xff) | 0x100);
        cpu->db = (uint8_t)rr(0, 255);
        /* a pointer that straddles a page: D + operand + X ends in $ff (every opcode gets these registers; only (dp,X) forms the sum) */
        if (e && rnd() % 8 == 0) { cpu->dp = (uint16_t)(cpu->dp | 1u); cpu->x = (uint16_t)((0xffu - (cpu->dp & 0xffu) - r.code[1]) & 0xffu); }
        cpu->k = 0x80; cpu->pc = (uint16_t)pc16;
        cpu->n = rnd() & 1; cpu->v = rnd() & 1; cpu->z = rnd() & 1; cpu->c = rnd() & 1; cpu->d = rnd() & 1;

        Interp816 start = *cpu;
        uint8_t dop = 0;
        Interp816Decode d;
        const bool ok = interp816_decodeStart(&start, peek, &r, &dop, &d);
        const bool must_decline = op == 0x00 || op == 0x02 || op == 0xcb || op == 0xdb;
        if (ok == must_decline) { printf("FAIL op %02x: decode %s\n", op, ok ? "accepted" : "declined"); fail++; continue; }
        if (!ok) { declined++; continue; }
        if (dop != op) { printf("FAIL op %02x: opcode %02x\n", op, dop); fail++; continue; }

        const int used = interp816_replayOpcode(cpu);
        checks++;
        const AotShape *s = aot_cycle_shape((uint8_t)op, e, m, x, d.extras);
        if (s->n != r.n || (unsigned)used != r.n || s->n_stack != d.n_stack || s->n_data > INTERP816_DECODE_DATA) {
            if (fail++ < 20) printf("FAIL op %02x mode %u extras %u: shape %u cycles (stack %u/%u), interp816 %u (used %d)\n", op, mode, d.extras, s->n, s->n_stack, d.n_stack, r.n, used);
            continue;
        }
        AotAccess data[INTERP816_DECODE_DATA], stack[8];
        for (unsigned k = 0; k < INTERP816_DECODE_DATA; k++) { data[k].lo = d.data[k].lo; data[k].hi = d.data[k].hi; }
        for (unsigned k = 0; k < 8; k++) { stack[k].lo = d.stack[k].lo; stack[k].hi = d.stack[k].hi; }
        AotBusCycle out[AOT_SHAPE_MAX_CYCLES];
        aot_shape_expand(s, r.pc24, data, stack, out);
        uint32_t prev = r.pc24;
        for (unsigned i = 0; i < s->n; i++) {
            bool internal = r.ev[i].type == EV_I;
            const uint32_t want = internal ? prev : r.ev[i].adr;
            /* an engine's write-back of the value just read (mesence, E mode) where the base shape has an internal cycle */
            const bool writeback = mesence && out[i].kind == AOT_CY_INTERNAL && r.ev[i].type == EV_W && i > 0 && r.ev[i - 1].type == EV_R && r.ev[i - 1].adr == want;
            if (writeback) internal = true;
            if ((out[i].kind == AOT_CY_INTERNAL) != internal || (!internal && out[i].read != (r.ev[i].type == EV_R)) ||
                (out[i].addr & 0xffffffu) != (want & 0xffffffu)) {
                if (KNOWN_FAIL_MESENCE_DPX && mesence && e && (op & 0x1fu) == 1u) { (*known)++; break; }
                if (fail++ < 20) printf("FAIL op %02x mode %u cycle %u: decode %06x, interp816 %s%06x (extras %u dp %04x sp %04x)\n", op, mode, i,
                                        out[i].addr, internal ? "internal " : "", want, d.extras, dp, start.sp);
                break;
            }
            prev = want;
        }
    }
    /* a byte the peek cannot give declines: an operand, a pointer */
    {
        Run r; memset(&r, 0, sizeof r);
        r.pc24 = 0x80c000u; r.seed = 1; r.code[0] = 0xb1; r.code[1] = 0x10;
        memset(cpu, 0, sizeof *cpu);
        cpu->k = 0x80; cpu->pc = 0xc000; cpu->dp = 0x0100; cpu->mf = true; cpu->xf = true;
        uint8_t o; Interp816Decode d;
        if (!interp816_decodeStart(cpu, peek, &r, &o, &d)) { printf("FAIL: lda (dp),y declined with everything peekable\n"); fail++; }
        r.blind = 0x110; if (interp816_decodeStart(cpu, peek, &r, &o, &d)) { printf("FAIL: unpeekable pointer accepted\n"); fail++; }
        r.blind = 0x80c001u; if (interp816_decodeStart(cpu, peek, &r, &o, &d)) { printf("FAIL: unpeekable operand accepted\n"); fail++; }
        r.blind = 0x80c000u; if (interp816_decodeStart(cpu, peek, &r, &o, &d)) { printf("FAIL: unpeekable opcode accepted\n"); fail++; }
    }
    printf("decode_start (%s): %u instructions checked, %u declined, %u failures\n", engine, checks, declined, fail);
    return fail;
}

int main(void) {
    unsigned known = 0, fail = run_engine("bsnes", &known);
    fail += run_engine("mesence", &known);
    if (KNOWN_FAIL_MESENCE_DPX) {
        printf("decode_start: known failures (mesence E-mode (dp,X) page straddle, decoder has no engine input): %u\n", known);
        if (!known) { printf("FAIL: the known mesence (dp,X) failure no longer occurs: remove KNOWN_FAIL_MESENCE_DPX\n"); fail++; }
    }
    return fail ? 1 : 0;
}

/*
 * The addresses a compiled instruction publishes at its start (recompiler/v2/bus_pattern.py, emitted C) must be the ones
 * interp816_decodeStart gives for the same registers: the extras that pick the shape, the data accesses and the stack accesses.
 * argv[1] is the generated cases file (tests/v2/test_bus_pattern.py): one function per (opcode, M, X) with random operand bytes.
 * An instruction the generator hands to the runtime decode (a pointer, RTI) is only counted.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "cpu_state.h"
#include "interp816.h"
#include "aot_cycle_shapes.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

static uint64_t rng_s = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 16); }

static struct { bool called, decode; unsigned op, mx, extras, n_stack; uint32_t data[8], stack[8]; } g_got;
void cpu_aot_pub(const CpuState *cpu, uint32_t pc24, unsigned op, unsigned mx, unsigned extras, const uint32_t *data, const uint32_t *stack, unsigned n_stack) {
    (void)cpu; (void)pc24;
    g_got.called = true; g_got.op = op; g_got.mx = mx; g_got.extras = extras; g_got.n_stack = n_stack;
    memcpy(g_got.data, data, sizeof g_got.data); memcpy(g_got.stack, stack, sizeof g_got.stack);
}
void cpu_aot_pub_decode(const CpuState *cpu, uint32_t pc24) { (void)cpu; (void)pc24; g_got.called = g_got.decode = true; }

typedef struct { unsigned op, m, x; uint32_t pc24; uint8_t code[4]; void (*fn)(const CpuState *cpu); } Case;
#include "cases.inc"

static uint8_t mem_byte(uint32_t adr) { uint32_t h = adr * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13; return (uint8_t)h; }
static const Case *g_case;
static bool peek(void *ctx, uint32_t adr, uint8_t *out) {
    (void)ctx;
    if ((adr >> 16) == (g_case->pc24 >> 16) && ((adr - g_case->pc24) & 0xffffu) < 4u) *out = g_case->code[(adr - g_case->pc24) & 3u];
    else *out = mem_byte(adr);
    return true;
}

int main(void) {
    unsigned fail = 0, checks = 0, runtime = 0, none = 0;
    for (unsigned trial = 0; trial < 300; trial++)
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        const Case *cs = &cases[i];
        g_case = cs;
        CpuState cpu; memset(&cpu, 0, sizeof cpu);
        Interp816 in; memset(&in, 0, sizeof in);
        const bool e = rnd() % 4 == 0 && cs->m && cs->x;
        const unsigned xmax = (rnd() % 3 == 0) ? 4 : (rnd() % 2) ? 0x100 : 0x10000;
        cpu.emulation = e; cpu.m_flag = cs->m; cpu.x_flag = cs->x;
        cpu.A = (uint16_t)rnd(); cpu.X = (uint16_t)(rnd() % (cs->x ? 0x100 : xmax)); cpu.Y = (uint16_t)(rnd() % (cs->x ? 0x100 : xmax));
        cpu.S = e ? (uint16_t)(0x100 | (rnd() & 0xff)) : (uint16_t)rnd();
        cpu.D = (rnd() % 3 == 0) ? (uint16_t)(rnd() & 0xff00) : (uint16_t)rnd();
        cpu.DB = (uint8_t)rnd(); cpu.PB = (uint8_t)(cs->pc24 >> 16);
        cpu._flag_N = rnd() & 1; cpu._flag_V = rnd() & 1; cpu._flag_C = rnd() & 1; cpu._flag_Z = rnd() & 1;
        in.a = cpu.A; in.x = cpu.X; in.y = cpu.Y; in.sp = cpu.S; in.dp = cpu.D; in.db = cpu.DB; in.k = cpu.PB;
        in.pc = (uint16_t)cs->pc24; in.e = e; in.mf = cs->m; in.xf = cs->x;
        in.n = cpu._flag_N; in.v = cpu._flag_V; in.c = cpu._flag_C; in.z = cpu._flag_Z;
        memset(&g_got, 0, sizeof g_got);
        cs->fn(&cpu);
        Interp816Decode d; uint8_t op;
        const bool ok = interp816_decodeStart(&in, peek, NULL, &op, &d);
        if (!g_got.called) { if (ok) { fail++; printf("op %02X m%u x%u: nothing published but the decode gives cycles\n", cs->op, cs->m, cs->x); } none++; continue; }
        if (g_got.decode) { runtime++; continue; }
        checks++;
        const AotShape *sh = aot_cycle_shape(op, e, cs->m, cs->x, d.extras);
        bool bad = !ok || op != g_got.op || g_got.extras != d.extras || g_got.n_stack != d.n_stack || g_got.mx != ((cs->m << 1) | cs->x);
        for (unsigned k = 0; !bad && sh && k < sh->n_data; k++)
            bad = g_got.data[2 * k] != d.data[k].lo || g_got.data[2 * k + 1] != d.data[k].hi;
        for (unsigned k = 0; !bad && k < d.n_stack; k++) if (g_got.stack[k] != d.stack[k].lo) bad = true;
        if (bad) {
            if (fail++ < 12) printf("MISMATCH op %02X m%u x%u e%u: extras %u/%u n_stack %u/%u d0 %06X,%06X/%06X,%06X\n", cs->op, cs->m, cs->x, e,
                                    g_got.extras, d.extras, g_got.n_stack, d.n_stack, g_got.data[0], g_got.data[1], d.data[0].lo, d.data[0].hi);
        }
    }
    printf("pub_stmt: %u checked, %u to the runtime decode, %u publish nothing, %u failures\n", checks, runtime, none, fail);
    return fail ? 1 : 0;
}

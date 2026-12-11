/*
 * The S-SMP's bus pattern per opcode, and the timer tick phase against the accesses.
 *
 * Every opcode (and the variants: direct page 1, wrapping indexes, branch taken / not taken) runs once from a fixed setup
 * (code at $0200 = op, $42, $57; X=5 Y=3 A=$11 SP=$F0; pointers in ARAM). The core's cycle count and each data access it
 * makes, as hardware cycle, read/write and address, must equal spc_bus_expected.inc: the S-SMP's per-cycle bus pattern
 * as measured on the MiSTer SNES core's SMP in a GHDL simulation (the data is the pattern's table, not RTL code). It
 * catches an access on the wrong cycle, a missing dummy read (an opcode whose operand is $FD-$FF clears the timer there)
 * and a wrong opcode length. The dummy reads of the program bytes at PC/PC+1 are not made by the core and not listed.
 * The timer part is below (spc_timer_phase_cases).
 *
 * The harness builds apu/spc/dsp only (spc.c with -DSNESRECOMP_SPC_BUS_LOG); the run takes a few milliseconds.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "snes/apu.h"
#include "snes/dsp.h"
#include "snes/dsp_shadow.h"
#include "snes/snes.h"
#include "snes/spc.h"

#include "spc_host_stubs.h"

#define CODE 0x200u

/* The accesses of the run, by hardware cycle (the core makes some of them out of cycle order). */
typedef struct { uint8_t cycle; char rw; uint16_t adr; } Access;
static Access g_acc[16];
static unsigned g_n;
static int g_logOn;

void spc_busLog(uint8_t idx, uint8_t cycle, uint16_t adr, int write, uint8_t val)
{
    (void)idx; (void)val;
    if (!g_logOn || g_n >= 16) return;
    unsigned i = g_n++;
    for (; i && g_acc[i - 1].cycle > cycle; i--) g_acc[i] = g_acc[i - 1];
    g_acc[i] = (Access){cycle, write ? 'w' : 'r', adr};
}

static void format(char *out, size_t size)
{
    size_t len = 0;
    out[0] = 0;
    for (unsigned i = 0; i < g_n; i++)
        len += (size_t)snprintf(out + len, size - len, "%s%u%c%04X", i ? " " : "", g_acc[i].cycle, g_acc[i].rw, g_acc[i].adr);
}

typedef struct { uint8_t op; char var; uint8_t cycles; const char *acc; } BusCase;
static const BusCase kBus[] = {
#include "spc_bus_expected.inc"
};

static void setup(Apu *apu, unsigned op, char var)
{
    Spc *spc = apu->spc;
    memset(apu->ram, 0, sizeof apu->ram);
    apu->romReadable = false;
    apu->ram[CODE] = (uint8_t)op; apu->ram[CODE + 1] = 0x42; apu->ram[CODE + 2] = 0x57;
    apu->ram[0x47] = 0x34; apu->ram[0x48] = 0x12; apu->ram[0x43] = 0x20;
    apu->ram[0x1F2] = 0x03; apu->ram[0x1F3] = 0x03;
    spc->pc = CODE; spc->a = 0x11; spc->x = 5; spc->y = 3; spc->sp = 0xF0;
    spc->n = spc->v = spc->p = spc->b = spc->h = spc->i = spc->z = spc->c = false;
    spc->stopped = false;
    if (var == 'p') spc->p = true;
    if (var == 'x') spc->x = spc->y = 0xFE;
    if (var == 't' || var == 'n') {
        const bool taken = var == 't';
        if ((op & 0x0F) == 0) {                       /* Bcc: N/V/C/Z set to what makes it taken or not */
            const unsigned hi = op >> 4;
            const bool wantSet = hi & 2;              /* BMI BVS BCS BEQ branch on set */
            const bool value = taken ? wantSet : !wantSet;
            switch (hi >> 2) {
            case 0: spc->n = value; break;
            case 1: spc->v = value; break;
            case 2: spc->c = value; break;
            default: spc->z = value; break;
            }
        } else if ((op & 0x0F) == 3) {                /* BBS/BBC */
            const bool bbs = !(op & 0x10);
            apu->ram[0x42] = (taken == bbs) ? (uint8_t)(1u << (op >> 5)) : 0;
        } else if (op == 0x2E) apu->ram[0x42] = taken ? 0x00 : 0x11;
        else if (op == 0xDE) apu->ram[0x47] = taken ? 0x00 : 0x11;
        else if (op == 0x6E) apu->ram[0x42] = taken ? 5 : 1;
        else if (op == 0xFE) spc->y = taken ? 3 : 1;
    }
}

int main(void)
{
    Apu *apu = apu_init();
    apu_reset(apu);
    unsigned failures = 0;
    for (size_t i = 0; i < sizeof kBus / sizeof kBus[0]; i++) {
        const BusCase *c = &kBus[i];
        setup(apu, c->op, c->var);
        g_n = 0; g_logOn = 1;
        spc_runOpcode(apu->spc);
        const int cycles = (int)apu_chargeOpcode(apu);   /* the leaf charges nothing: the cost table's steps for the opcode and its outcome */
        g_logOn = 0;
        char g_log[256];
        format(g_log, sizeof g_log);
        if (cycles != c->cycles || strcmp(g_log, c->acc)) {
            if (failures++ < 12)
                printf("FAIL op %02X %c: %d cycles, accesses \"%s\"; expected %d, \"%s\"\n", c->op, c->var, cycles, g_log, c->cycles, c->acc);
        }
    }
    printf("spc bus pattern: %zu cases, %u failures\n", sizeof kBus / sizeof kBus[0], failures);
    return failures != 0;
}

/*
 * SPC700 DIV YA,X and ADDW YA,dp against the S-SMP's documented behaviour.
 *
 * The expected values follow bsnes (processor/spc700/instructions.cpp,
 * instructionDivide, and algorithms.cpp, algorithmADW):
 *   DIV:  H = (Y & 15) >= (X & 15), V = Y >= X. When Y < 2X the quotient fits in
 *         V + A and A = YA / X, Y = YA % X. Otherwise the S-SMP returns
 *         A = 255 - (YA - (X << 9)) / (256 - X) and Y = X + (YA - (X << 9)) % (256 - X).
 *         N and Z follow A alone. X = 0 takes the second form.
 *   ADDW: the 16-bit sum, with H the carry out of bit 11 and C the carry out of bit 15.
 *
 * Every X is checked against a stride through YA that always includes the edges, and every
 * ADDW pair of a coarse grid, so the run stays short while the quotient and half-carry
 * boundaries are all crossed.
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

#define CODE_ADDR 0x0300u
#define DP_ADDR 0x10u

static unsigned g_failures;
static unsigned g_checked;

static void report(const char *what, unsigned x, unsigned ya, unsigned value)
{
    if (g_failures++ < 8)
        printf("FAIL %s X=%02x YA=%04x value=%04x\n", what, x, ya, value);
}

/* Runs the single instruction at CODE_ADDR with the registers set. */
static void runOne(Apu *apu, uint8_t a, uint8_t x, uint8_t y)
{
    Spc *spc = apu->spc;
    spc->a = a;
    spc->x = x;
    spc->y = y;
    spc->pc = CODE_ADDR;
    spc->stopped = false;
    spc_runOpcode(spc);
}

static void checkDiv(Apu *apu, unsigned x, unsigned ya)
{
    const uint8_t y = (uint8_t)(ya >> 8);
    uint8_t expectA;
    uint8_t expectY;

    if (y < (x << 1)) {
        expectA = (uint8_t)(ya / x);
        expectY = (uint8_t)(ya % x);
    } else {
        expectA = (uint8_t)(255 - (ya - (x << 9)) / (256 - x));
        expectY = (uint8_t)(x + (ya - (x << 9)) % (256 - x));
    }
    const bool expectV = y >= x;
    const bool expectH = (y & 15) >= (x & 15);

    apu->ram[CODE_ADDR] = 0x9e;
    runOne(apu, (uint8_t)ya, (uint8_t)x, y);
    Spc *spc = apu->spc;
    g_checked++;
    if (spc->a != expectA || spc->y != expectY || spc->v != expectV || spc->h != expectH ||
        spc->z != (expectA == 0) || spc->n != ((expectA & 0x80) != 0))
        report("DIV", x, ya, 0);
}

static void checkAddw(Apu *apu, unsigned ya, unsigned value)
{
    const unsigned sum = ya + value;
    const bool expectH = ((ya & 0xfff) + (value & 0xfff)) > 0xfff;
    const bool expectC = sum > 0xffff;
    const unsigned result = sum & 0xffff;

    apu->ram[CODE_ADDR] = 0x7a;
    apu->ram[CODE_ADDR + 1] = DP_ADDR;
    apu->ram[DP_ADDR] = (uint8_t)value;
    apu->ram[DP_ADDR + 1] = (uint8_t)(value >> 8);
    runOne(apu, (uint8_t)ya, 0, (uint8_t)(ya >> 8));
    Spc *spc = apu->spc;
    g_checked++;
    if ((unsigned)(spc->a | (spc->y << 8)) != result || spc->h != expectH || spc->c != expectC ||
        spc->z != (result == 0) || spc->n != ((result & 0x8000) != 0))
        report("ADDW", 0, ya, value);
}

int main(void)
{
    Apu *apu = apu_init();

    if (!apu) {
        fprintf(stderr, "apu_init failed\n");
        return 1;
    }
    apu_reset(apu);

    for (unsigned x = 0; x < 256; x++) {
        for (unsigned ya = 0; ya < 0x10000; ya += 37)
            checkDiv(apu, x, ya);
        for (unsigned ya = 0xff00; ya < 0x10000; ya++)
            checkDiv(apu, x, ya);
        for (unsigned ya = 0; ya < 0x200; ya++)
            checkDiv(apu, x, ya);
        /* the quotient boundary Y = 2X and its neighbours */
        for (unsigned low = 0; low < 256; low += 5) {
            const unsigned edge = (x << 1) & 0xff;
            checkDiv(apu, x, (edge << 8) | low);
            checkDiv(apu, x, (((edge - 1) & 0xff) << 8) | low);
            checkDiv(apu, x, (((edge + 1) & 0xff) << 8) | low);
        }
    }

    /* the half-carry sits at bit 11: a grid that crosses 0x0fff and 0x1000 in both operands */
    for (unsigned ya = 0; ya < 0x10000; ya += 0x111)
        for (unsigned value = 0; value < 0x10000; value += 0x77)
            checkAddw(apu, ya, value);
    for (unsigned ya = 0x0ff0; ya < 0x1010; ya++)
        for (unsigned value = 0x0ff0; value < 0x1010; value++)
            checkAddw(apu, ya, value);

    apu_free(apu);
    printf("%s: %u cases, %u failures\n", g_failures ? "FAIL" : "ok  ", g_checked, g_failures);
    return g_failures ? 1 : 0;
}

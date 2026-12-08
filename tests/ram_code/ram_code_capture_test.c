/* The RAM-code capture recorder: ranges, entries, versions, the image bytes (synthetic code only). */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/ram_code_capture.h"

static unsigned failures;
#define CHECK(c, msg) do { if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", msg, __LINE__); failures++; } } while (0)

static uint8_t wram[0x20000];
static char out[1 << 16];

static void emit(void) {
    FILE *f = tmpfile();
    const uint8_t *mem[RCC_NSPACE] = { wram, NULL, NULL };
    ram_code_capture_emit(f, mem);
    rewind(f);
    size_t n = fread(out, 1, sizeof out - 1, f);
    out[n] = 0;
    fclose(f);
}
static unsigned count(const char *needle) {
    unsigned n = 0;
    for (const char *p = out; (p = strstr(p, needle)); p++) n++;
    return n;
}
static void exec(uint32_t pc24, uint32_t off, const uint8_t *b, unsigned len, uint8_t mx) {
    ram_code_capture_exec(RCT_WRAM, pc24, off, len, b, mx, 0);
    ram_code_capture_cycles(len * 2);
}

int main(void) {
    ram_code_capture_reset();
    emit();
    CHECK(strstr(out, "\"ram_code\":[],"), "nothing recorded: an empty array");

    /* a 3-instruction routine at $7E:2000: LDA #$01 (A9 01), STA $10 (85 10), RTS (60); entered once, looped twice */
    const uint8_t i1[] = {0xA9, 0x01}, i2[] = {0x85, 0x10}, i3[] = {0x60};
    for (int k = 0; k < 3; k++) {
        exec(0x7E2000, 0x2000, i1, 2, 3);
        exec(0x7E2002, 0x2002, i2, 2, 3);
        exec(0x7E2004, 0x2004, i3, 1, 3);
    }
    /* another routine 0x300 further on (a separate range), entered through its mirror bank */
    const uint8_t j1[] = {0xEA}, j2[] = {0x60};
    exec(0x002300, 0x2300, j1, 1, 3);
    exec(0x002301, 0x2301, j2, 1, 3);
    wram[0x2003] = 0x10; wram[0x2002] = 0x85;            /* live bytes (what a gap would read) */
    emit();
    CHECK(count("\"space\":\"wram\"") == 2, "two ranges");
    CHECK(strstr(out, "\"off\":8192,\"len\":5,"), "range $2000-$2004 is five bytes");
    CHECK(strstr(out, "\"bytes\":\"A9018510" "60\""), "the image is the instruction bytes in order");
    CHECK(strstr(out, "\"versions\":1,\"modified\":false,\"execs\":9,\"cycles\":") != NULL, "no change: one version, nine executions");
    CHECK(strstr(out, "\"entries\":[{\"pc\":\"0x7E2000\",\"m\":1,\"x\":1,\"e\":0,\"count\":1}]"), "one entry, at the first instruction (the loop's later passes follow the previous pc by under 32 bytes)");
    CHECK(strstr(out, "{\"pc\":\"0x002300\""), "the mirror bank entry keeps its pc24");
    CHECK(strstr(out, "\"off\":8960,\"len\":2,"), "the second range is two bytes at $2300");

    /* a gap of 3 bytes between two instructions joins them; the gap bytes come from the live memory */
    ram_code_capture_reset();
    wram[0x4002] = 0xAA; wram[0x4003] = 0xBB; wram[0x4004] = 0xCC;
    exec(0x7E4000, 0x4000, i1, 2, 3);
    exec(0x7E4005, 0x4005, i3, 1, 3);
    emit();
    CHECK(count("\"space\":\"wram\"") == 1 && strstr(out, "\"len\":6,"), "a gap of at most eight bytes joins the ranges");
    CHECK(strstr(out, "\"bytes\":\"A901AABBCC60\""), "gap bytes are taken from the live memory");

    /* a patched operand: same pc, new bytes -> modified, versions counted */
    ram_code_capture_reset();
    const uint8_t v1[] = {0xA9, 0x01}, v2[] = {0xA9, 0x02}, v3[] = {0xA9, 0x03};
    exec(0x7E5000, 0x5000, v1, 2, 3);
    exec(0x7E5000, 0x5000, v1, 2, 3);
    exec(0x7E5000, 0x5000, v2, 2, 3);
    exec(0x7E5000, 0x5000, v3, 2, 3);
    emit();
    CHECK(strstr(out, "\"versions\":3,\"modified\":true"), "two changes: three versions, modified");
    CHECK(strstr(out, "\"bytes\":\"A901\""), "the image keeps the first-seen bytes");

    /* different m/x give a different length at the same pc: both are kept */
    ram_code_capture_reset();
    const uint8_t w8[] = {0xA9, 0x01, 0x00}, w16[] = {0xA9, 0x01, 0x00};
    exec(0x7E6000, 0x6000, w8, 2, 3);
    exec(0x7E6000, 0x6000, w16, 3, 0);
    emit();
    CHECK(strstr(out, "\"len\":3,"), "the 16-bit form is three bytes");

    if (failures) { fprintf(stderr, "ram_code_capture_test: %u failures\n", failures); return 1; }
    printf("ram_code_capture_test: PASS\n");
    return 0;
}

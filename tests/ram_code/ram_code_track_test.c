/* RAM-code write tracking: regions, generation counters, state-load bump and the bounded write log (synthetic bytes only). */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ram_code_track.h"

static unsigned failures;
#define CHECK(c, msg) do { if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", msg, __LINE__); failures++; } } while (0)

static uint8_t mem[RCT_WRAM_BYTES];

static void test_regions(void) {
    rct_reset();
    int a = rct_region_add(RCT_WRAM, 0x100, 0x10), b = rct_region_add(RCT_WRAM, 0x108, 0x18), c = rct_region_add(RCT_IRAM, 0x100, 0x10);
    CHECK(a == 0 && b == 1 && c == 2, "region ids are sequential");
    uint32_t ga = rct_region_gen(a), gb = rct_region_gen(b), gc = rct_region_gen(c);

    rct_write(RCT_WRAM, mem, 0xFF, 1, 1, RCT_P_STORE);          /* one before */
    rct_write(RCT_WRAM, mem, 0x120, 1, 1, RCT_P_STORE);         /* one after b */
    rct_write(RCT_WRAM, mem, 0x1100, 2, 1, RCT_P_STORE);
    CHECK(rct_region_gen(a) == ga && rct_region_gen(b) == gb && rct_region_gen(c) == gc, "writes outside every region bump nothing");

    rct_write(RCT_WRAM, mem, 0x100, 1, 7, RCT_P_STORE);
    CHECK(rct_region_gen(a) == ga + 1 && rct_region_gen(b) == gb && rct_region_gen(c) == gc, "a write in region a bumps exactly a");
    rct_write(RCT_WRAM, mem, 0x10C, 1, 7, RCT_P_DMA);
    CHECK(rct_region_gen(a) == ga + 2 && rct_region_gen(b) == gb + 1, "overlay bytes bump both regions");
    rct_write(RCT_WRAM, mem, 0xFF, 2, 0x1234, RCT_P_STORE);     /* 16-bit store straddling the first byte */
    CHECK(rct_region_gen(a) == ga + 3, "a 16-bit store whose second byte lands in the region bumps it");
    rct_write(RCT_WRAM, mem, 0x11F, 2, 0, RCT_P_STORE);         /* last byte of b, one past */
    CHECK(rct_region_gen(b) == gb + 2, "a 16-bit store whose first byte lands in the region bumps it");
    CHECK(rct_region_gen(c) == gc, "another space is untouched");
    rct_write(RCT_IRAM, mem, 0x10F, 1, 0, RCT_P_SA1_STORE);
    CHECK(rct_region_gen(c) == gc + 1, "I-RAM region bumps on an I-RAM write");

    uint32_t h = g_rct_hit_count;
    rct_note_range(RCT_WRAM, mem, 0x200, 0x1000, RCT_P_LOAD);
    CHECK(g_rct_hit_count == h, "a bulk range that misses every region bumps nothing");
    rct_note_range(RCT_WRAM, mem, 0xF0, 0x20, RCT_P_LOAD);
    CHECK(rct_region_gen(a) == ga + 4 && rct_region_gen(b) == gb + 3 && rct_region_gen(c) == gc + 1, "a bulk range bumps the regions it overlaps");

    {
        const uint32_t before = rct_region_gen(a);
        rct_write(RCT_WRAM, mem, 0x104, 2, 0x1234, RCT_P_STORE);
        CHECK(rct_region_gen(a) == before + 1, "a 16-bit store with both bytes in a region bumps it once");
    }
    ga++;   /* the store above */
    rct_bump_all();
    CHECK(rct_region_gen(a) == ga + 5 && rct_region_gen(b) == gb + 4 && rct_region_gen(c) == gc + 2, "state load bumps every region");
    CHECK(rct_region_add(RCT_WRAM, RCT_WRAM_BYTES - 4, 8) == -1 && rct_region_add(RCT_WRAM, 0, 0) == -1, "bad ranges are refused");
    rct_reset();
    rct_write(RCT_WRAM, mem, 0x100, 1, 7, RCT_P_STORE);
    CHECK(rct_region_count() == 0 && g_rct_hit_count == 0, "reset drops the regions and the bitmaps");
}

#if SNESRECOMP_LOG_CHECK || SNESRECOMP_TRACE
static char *slurp(const char *path, size_t *n) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    char *b = malloc(1 << 20);
    *n = fread(b, 1, (1 << 20) - 1, f);
    b[*n] = 0;
    fclose(f);
    return b;
}
static unsigned count_lines(const char *b, const char *prefix) {
    unsigned n = 0;
    for (const char *p = b; p && *p; ) {
        if (!strncmp(p, prefix, strlen(prefix))) n++;
        p = strchr(p, '\n');
        if (p) p++;
    }
    return n;
}

#endif

static void test_log(const char *path) {
#if SNESRECOMP_LOG_CHECK || SNESRECOMP_TRACE
    rct_reset();
    static uint64_t clk = 1234;
    rct_set_clock(&clk);
    rct_region_add(RCT_WRAM, 0x100, 0x10);
    CHECK(rct_log_open(path, 3, 0) == 0, "log opens");
    for (int i = 0; i < 10; i++) { mem[0x101] = (uint8_t)i; rct_write(RCT_WRAM, mem, 0x101, 1, (uint32_t)(i + 1), RCT_P_STORE); }
    for (int i = 0; i < 5; i++) rct_write(RCT_WRAM, mem, 0x102, 1, 9, RCT_P_DMA);
    rct_write(RCT_WRAM, mem, 0x300, 1, 9, RCT_P_DMA);            /* untracked: not logged */
    rct_log_close();
    size_t n;
    char *b = slurp(path, &n);
    CHECK(b != NULL, "log readable");
    if (b) {
        CHECK(count_lines(b, "clk=1234 wram:00101 old=00 new=01") == 1, "an entry carries clock, address, old and new byte");
        CHECK(count_lines(b, "clk=") == 6, "at most N=3 entries per site: 3 store + 3 dma of 15 hits");
        CHECK(count_lines(b, "# site path=store") == 1 && strstr(b, "path=store tier=c") && strstr(b, "count=10 logged=3"), "summary keeps the full count of a capped site");
        CHECK(strstr(b, "path=dma tier=x") && strstr(b, "count=5 logged=3"), "a second site is counted separately");
        CHECK(strstr(b, "# summary: 15 hits"), "summary total");
        free(b);
    }
    /* global byte cap: after it only the counts are kept */
    rct_reset();
    rct_region_add(RCT_WRAM, 0x100, 0x100);
    CHECK(rct_log_open(path, 1000, 400) == 0, "log opens with a byte cap");
    for (int i = 0; i < 200; i++) rct_write(RCT_WRAM, mem, 0x100u + (unsigned)(i & 0xFF), 1, 1, RCT_P_STORE);
    rct_log_close();
    b = slurp(path, &n);
    if (b) {
        CHECK(count_lines(b, "clk=") < 12 && count_lines(b, "clk=") >= 1, "the file stays under the byte cap");
        CHECK(strstr(b, "count=200"), "every hit is still counted after the cap");
        free(b);
    }
#else
    (void)path;
    CHECK(rct_log_open("/dev/null", 1, 0) == -1, "a release build has no write log");
#endif
}

int main(int argc, char **argv) {
    test_regions();
    test_log(argc > 1 ? argv[1] : "/tmp/ram_code_track_test.log");
    if (failures) { fprintf(stderr, "ram_code_track_test: %u failures\n", failures); return 1; }
    printf("ram_code_track_test: PASS\n");
    return 0;
}

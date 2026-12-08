/* The A-bus/B-bus WRAM writes of snes.c (DMA, HDMA, WMDATA), the reset fill and the state load ask the tracker. Real dma.c + snes.c. */
#define main hdma_peripheral_fixture_main
#include "../dma/hdma_timing_test.c"
#undef main
#include "ram_code_track.h"

static unsigned failures;
#define CHECK(c, msg) do { if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", msg, __LINE__); failures++; } } while (0)

static void sli_noop(SaveLoadInfo *i, void *d, size_t n) { (void)i; (void)d; (void)n; }

int main(void) {
    static Snes s; static Dma d;
    memset(&s, 0, sizeof s); memset(&d, 0, sizeof d); memset(ram, 0, sizeof ram);
    static Cpu cpu_obj; s.cpu = &cpu_obj;
    d.snes = &s; s.dma = &d; s.ram = ram;
    rct_reset();
    const int r = rct_region_add(RCT_WRAM, 0x100, 8), hi = rct_region_add(RCT_WRAM, 0x10200, 8);
    uint32_t g = rct_region_gen(r), gh = rct_region_gen(hi);

    snes_write(&s, 0x7E0150, 1);
    snes_write(&s, 0x7F0100, 1);
    CHECK(rct_region_gen(r) == g && rct_region_gen(hi) == gh, "A-bus writes elsewhere (and $7F:0100) bump nothing");
    snes_write(&s, 0x7E0104, 1);
    CHECK(rct_region_gen(r) == g + 1, "snes_write to $7E:0104 bumps");
    snes_write(&s, 0x000105, 1);
    snes_write(&s, 0xBF0106, 1);
    CHECK(rct_region_gen(r) == g + 3, "snes_write through the low-WRAM mirror bumps");
    snes_write(&s, 0x7F0200, 1);
    CHECK(rct_region_gen(hi) == gh + 1, "$7F:0200 is flat $10200");

    /* WMDATA ($2180) stream */
    g = rct_region_gen(r);
    s.ramAdr = 0xFE;
    for (int i = 0; i < 4; i++) snes_writeBBus(&s, 0x80, (uint8_t)i);   /* writes 0xFE,0xFF,0x100,0x101 */
    CHECK(rct_region_gen(r) == g + 2, "WMDATA bytes at $0100 and $0101 bump the region");

    /* general DMA, A bus -> $2180, 6 bytes onto $00FC-$0101 from a source in ram */
    g = rct_region_gen(r);
    for (int i = 0; i < 6; i++) ram[0x400 + i] = (uint8_t)(0x10 + i);
    s.ramAdr = 0xFC;
    dma_write(&d, 0x4300, 0x00); dma_write(&d, 0x4301, 0x80);
    dma_write(&d, 0x4302, 0x00); dma_write(&d, 0x4303, 0x04); dma_write(&d, 0x4304, 0x7E);
    dma_write(&d, 0x4305, 6); dma_write(&d, 0x4306, 0);
    dma_startDma(&d, 1, false);
    dma_runDmaTimed(&d, NULL);
    CHECK(ram[0xFC] == 0x10 && ram[0x101] == 0x15, "the DMA moved its bytes");
    CHECK(rct_region_gen(r) == g + 2, "a DMA to $2180 bumps the region once per byte that lands on it");

    /* general DMA, B bus -> A bus (a write to WRAM through snes_write) */
    g = rct_region_gen(r);
    dma_write(&d, 0x4300, 0x80); dma_write(&d, 0x4301, 0x80);     /* B->A, target $2180 (reads WRAM via WMDATA) */
    dma_write(&d, 0x4302, 0x04); dma_write(&d, 0x4303, 0x01); dma_write(&d, 0x4304, 0x7E);   /* A = $7E:0104 */
    dma_write(&d, 0x4305, 3); dma_write(&d, 0x4306, 0);
    s.ramAdr = 0x400;
    dma_startDma(&d, 1, false);
    dma_runDmaTimed(&d, NULL);
    CHECK(rct_region_gen(r) == g + 3, "a B->A DMA writing $7E:0104-0106 bumps the region");

    /* reset fill and state load */
    g = rct_region_gen(r); gh = rct_region_gen(hi);
    snes_reset(&s, true);
    CHECK(rct_region_gen(r) > g && rct_region_gen(hi) > gh, "a hard reset (WRAM fill) bumps every region");
    g = rct_region_gen(r);
    snes_reset(&s, false);
    CHECK(rct_region_gen(r) == g, "a soft reset keeps WRAM and bumps nothing");
    SaveLoadInfo sli = { sli_noop, NULL, false };
    snes_saveload(&s, &sli);
    CHECK(rct_region_gen(r) == g, "a save does not bump");
    sli.loading = true;
    snes_saveload(&s, &sli);
    CHECK(rct_region_gen(r) > g && rct_region_gen(hi) > gh, "a state load bumps every region");

    if (failures) { fprintf(stderr, "ram_code_snes_write_test: %u failures\n", failures); return 1; }
    printf("ram_code_snes_write_test: PASS\n");
    return 0;
}

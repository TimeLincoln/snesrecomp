/* Every S-CPU WRAM write path asks the tracker: cpu_write8/16 (interpreted and compiled stores both end here, MVN/MVP included:
 * the generator and the interpreter issue one cpu_write8 per byte) and the direct g_ram helpers. Synthetic bytes only. */
#define main cart_fixture_main
#include "../cart/cart_unmapped_read_test.c"
#undef main
#include "common_rtl.h"
#include "ram_code_track.h"

static unsigned failures;
#define CHECK(c, msg) do { if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", msg, __LINE__); failures++; } } while (0)

int main(void) {
    static Snes snes;
    static Cart cart;
    static CpuState cpu;
    memset(&snes, 0, sizeof snes);
    memset(&cart, 0, sizeof cart);
    memset(g_ram, 0, sizeof g_ram);
    memset(&cpu, 0, sizeof cpu);
    cpu.ram = g_ram;
    g_snes = &snes;
    snes.cart = &cart;
    cart.snes = &snes;
    static uint8 rom[0x10000];
    cart_load(&cart, 0, rom, sizeof rom, 0);
    rct_reset();
    const int r = rct_region_add(RCT_WRAM, 0x1D5, 0x10);       /* a tracked range at $01D5-$01E4 */
    const int other = rct_region_add(RCT_WRAM, 0x12000, 0x10);
    uint32_t g = rct_region_gen(r), go = rct_region_gen(other);

    cpu_write8(&cpu, 0x7E, 0x0100, 1);
    cpu_write8(&cpu, 0x00, 0x01F0, 1);
    CHECK(rct_region_gen(r) == g, "cpu_write8 outside the region bumps nothing");
    cpu_write8(&cpu, 0x7E, 0x01D5, 0xAA);
    CHECK(rct_region_gen(r) == g + 1 && rct_region_gen(other) == go, "cpu_write8 to $7E:01D5 bumps the region");
    cpu_write8(&cpu, 0x00, 0x01D6, 0xAA);
    cpu_write8(&cpu, 0x80, 0x01D7, 0xAA);
    CHECK(rct_region_gen(r) == g + 3, "the low-WRAM mirrors in banks $00 and $80 reach the same bytes");
    cpu_write16(&cpu, 0x7E, 0x01D4, 0x1234);
    CHECK(rct_region_gen(r) == g + 4, "cpu_write16 whose high byte lands in the region bumps it");
    cpu_write16(&cpu, 0x7E, 0x01E4, 0x1234);
    CHECK(rct_region_gen(r) == g + 5, "cpu_write16 whose low byte lands in the region bumps it");
    cpu_write16(&cpu, 0x7E, 0x01E5, 0x1234);
    CHECK(rct_region_gen(r) == g + 5, "cpu_write16 just past the region does not");
    cpu_write8(&cpu, 0x7F, 0x2000, 0x55);
    CHECK(rct_region_gen(other) == go + 1 && rct_region_gen(r) == g + 5, "$7F:2000 bumps the bank-$7F region only");

    /* a block move is one cpu_write8 per byte: three bytes onto the region bump it three times */
    g = rct_region_gen(r);
    for (int i = 0; i < 3; i++) cpu_write8(&cpu, 0x7E, (uint16)(0x01D8 + i), (uint8)i);
    CHECK(rct_region_gen(r) == g + 3, "a MVN-style byte run bumps per byte written");

    /* the direct g_ram helpers (hand-written code, IndirWrite*) */
    g = rct_region_gen(r);
    LongPtr p = MAKE_LONG(0x01DA, 0x7E);
    IndirWriteByte(p, 0, 9);
    IndirWriteWord(p, 2, 0x0102);
    CHECK(rct_region_gen(r) == g + 2, "IndirWriteByte/Word onto the region bump it");
    g = rct_region_gen(r);
    IndirWriteByte(MAKE_LONG(0x0100, 0x7E), 0, 9);
    CHECK(rct_region_gen(r) == g, "IndirWriteByte elsewhere does not");

    if (failures) { fprintf(stderr, "ram_code_cpu_write_test: %u failures\n", failures); return 1; }
    printf("ram_code_cpu_write_test: PASS\n");
    return 0;
}

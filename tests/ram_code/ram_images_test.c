/* RAM images and the wait-loop contract (ram_image_at, ram_region_gen): validity by generation + one compare, overlays by bytes. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ram_images.h"

static unsigned failures;
#define CHECK(c, msg) do { if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", msg, __LINE__); failures++; } } while (0)

static uint8_t wram[RCT_WRAM_BYTES];

static void store(uint32_t off, uint8_t v) {       /* what every write path does: the hook, then the store */
    rct_write(RCT_WRAM, wram, off, 1, v, RCT_P_STORE);
    wram[off] = v;
}

int main(void) {
    ram_images_reset();
    ram_images_set_memory(RCT_WRAM, wram, sizeof wram);
    static const uint8_t code_a[] = {0xA9, 0x01, 0x85, 0x10, 0x60, 0xEA, 0xEA};
    static const uint8_t code_b[] = {0xA9, 0x02, 0x85, 0x10, 0x60, 0xEA, 0xEA};
    const RamImage *a = ram_image_register(RCT_WRAM, 0x2000, code_a, sizeof code_a, ram_image_fnv64(code_a, sizeof code_a));
    const RamImage *b = ram_image_register(RCT_WRAM, 0x2000, code_b, sizeof code_b, ram_image_fnv64(code_b, sizeof code_b));
    CHECK(a && b && a != b && ram_image_count() == 2, "two overlays at one address");
    CHECK(ram_image_register(RCT_WRAM, 0x2000, code_a, sizeof code_a, a->hash) == a, "the same image registered twice is one");

    CHECK(ram_image_at(RCT_WRAM, 0x2000) == NULL, "nothing valid while the RAM holds other bytes");
    memcpy(wram + 0x2000, code_a, sizeof code_a);
    rct_bump_all();                                   /* the loader of a state or a copy: bytes changed wholesale */
    CHECK(ram_image_at(RCT_WRAM, 0x2000) == a, "image a is found once its bytes are there");
    CHECK(ram_image_at(RCT_WRAM, 0x2004) == a, "an address inside the image finds it");
    CHECK(ram_image_at(RCT_WRAM, 0x2007) == NULL && ram_image_at(RCT_WRAM, 0x1FFF) == NULL, "addresses outside it do not");
    CHECK(ram_image_find_base(RCT_WRAM, 0x2000) == a && ram_image_find_base(RCT_WRAM, 0x2002) == NULL, "dispatch finds by base");

    const uint32_t g = ram_region_gen(a);
    CHECK(ram_image_valid(a) && ram_region_gen(a) == g, "validation does not move the generation");
    store(0x3000, 5);
    CHECK(ram_region_gen(a) == g, "a write elsewhere leaves the generation alone");
    store(0x2005, 0xEA);                              /* same value written onto the image */
    CHECK(ram_region_gen(a) == g + 1, "a write onto the image moves its generation even with the same value");
    CHECK(ram_image_valid(a), "the same bytes re-verify by compare");
    store(0x2001, 0x02);                              /* patch the operand: now it is image b */
    CHECK(!ram_image_valid(a) && ram_image_at(RCT_WRAM, 0x2001) == b, "one changed byte: a is invalid, the overlay b takes over");
    CHECK(ram_region_gen(b) == ram_region_gen(a), "overlays share bytes and so share the bump");
    store(0x2001, 0x01);
    CHECK(ram_image_at(RCT_WRAM, 0x2001) == a && !ram_image_valid(b), "restoring the byte brings a back");

    /* the proof key (image id, region gen): changes exactly when bytes could change */
    const uint32_t k = ram_region_gen(a);
    store(0x2003, 0x10);
    CHECK(ram_region_gen(a) != k, "a poke of the same value still changes the key (the proof must re-validate)");

    /* mirror and bank forms */
    ram_images_reset();
    ram_images_set_memory(RCT_WRAM, wram, sizeof wram);
    memcpy(wram + 0x1E80, code_a, sizeof code_a);
    const RamImage *m = ram_image_register(RCT_WRAM, 0x1E80, code_a, sizeof code_a, ram_image_fnv64(code_a, sizeof code_a));
    rct_bump_all();
    CHECK(ram_image_at_pc24(0x7E1E80) == m && ram_image_at_pc24(0x001E80) == m && ram_image_at_pc24(0x101E80) == m && ram_image_at_pc24(0x801E80) == m, "$7E, $00, $10 and $80 all reach the low-WRAM image");
    CHECK(ram_image_at_pc24(0x7F1E80) == NULL && ram_image_at_pc24(0x002080) == NULL, "other banks and addresses do not");
    memcpy(wram + 0x10000 + 0x8000, code_b, sizeof code_b);
    const RamImage *h = ram_image_register(RCT_WRAM, 0x18000, code_b, sizeof code_b, ram_image_fnv64(code_b, sizeof code_b));
    rct_bump_all();
    CHECK(ram_image_at_pc24(0x7F8000) == h, "$7F:8000 is flat $18000");

    /* a state load bumps every region: the images re-verify */
    store(0x1E81, 0x77);                               /* corrupt: invalid */
    CHECK(ram_image_at_pc24(0x7E1E80) == NULL, "changed bytes: no image");
    memcpy(wram + 0x1E80, code_a, sizeof code_a);      /* a state load that restores them, then the bump the load does */
    rct_bump_all();
    CHECK(ram_image_at_pc24(0x7E1E80) == m, "after a load that restored the bytes the image is valid again");

    /* SA-1 spaces: an I-RAM image is verified against the SA-1's own array, and an SA-1 store onto it moves its generation */
    static uint8_t iram[RCT_IRAM_BYTES];
    ram_images_set_memory(RCT_IRAM, iram, sizeof iram);
    static const uint8_t code_c[] = {0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0x60};
    const RamImage *ic = ram_image_register(RCT_IRAM, 0x100, code_c, sizeof code_c, ram_image_fnv64(code_c, sizeof code_c));
    CHECK(ic != NULL && ic->space == RCT_IRAM, "an I-RAM image registers");
    CHECK(ram_image_at(RCT_IRAM, 0x100) == NULL, "not valid while I-RAM holds other bytes");
    memcpy(iram + 0x100, code_c, sizeof code_c);
    rct_bump_all();
    CHECK(ram_image_at(RCT_IRAM, 0x103) == ic, "valid once I-RAM holds the bytes");
    CHECK(ram_image_at(RCT_WRAM, 0x103) == NULL, "the same offset in WRAM is another space");
    const uint32_t ig = ram_region_gen(ic);
    rct_write(RCT_IRAM, iram, 0x102, 1, 0x00, RCT_P_SA1_STORE);
    iram[0x102] = 0x00;
    CHECK(ram_region_gen(ic) == ig + 1 && ram_image_at(RCT_IRAM, 0x103) == NULL, "an SA-1 store onto the image invalidates it");

    if (failures) { fprintf(stderr, "ram_images_test: %u failures\n", failures); return 1; }
    printf("ram_images_test: PASS\n");
    return 0;
}

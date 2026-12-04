/* ExHiROM and ExLoROM header detection on synthetic images (no game content).
 *
 * cart_load is replaced so the test sees the mapper type, SRAM size and the
 * bus-mirrored ROM size that snes_loadRom selects. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cart.h"
#include "snes.h"

static int loaded_type;
static int loaded_rom_size;
static int loaded_ram_size;

void cart_load(Cart *cart, int type, uint8_t *rom, int rom_size, int ram_size) {
  (void)cart;
  (void)rom;
  loaded_type = type;
  loaded_rom_size = rom_size;
  loaded_ram_size = ram_size;
}

static int check(int cond, const char *msg) {
  if (!cond) {
    fprintf(stderr, "FAIL: %s\n", msg);
    return 1;
  }
  return 0;
}

/* Write a plausible header at `base` (the file offset of CPU $xx:FFC0 for the
 * layout being built) with a reset vector into a valid first opcode. */
static void put_header_at(uint8_t *rom, size_t skew, size_t base,
                          uint8_t map_mode, uint8_t cartridge_type) {
  base += skew;
  memcpy(rom + base, "SYNTHETIC TEST ROM    ", 21);
  rom[base + 0x15] = map_mode;
  rom[base + 0x16] = cartridge_type;
  rom[base + 0x17] = 0x0d;
  rom[base + 0x18] = 3;
  rom[base + 0x19] = 1;
  rom[base + 0x1c] = 0x34;
  rom[base + 0x1d] = 0x12;
  rom[base + 0x1e] = 0xcb;
  rom[base + 0x1f] = 0xed;
  rom[base + 0x3c] = 0x00;
  rom[base + 0x3d] = 0x80;
  /* The reset vector $8000 resolves to the start of the 32 KB half that
   * holds the header; put a valid first opcode (sei) there. */
  rom[((base - skew) & ~(size_t)0x7fff) + skew] = 0x78;
}

static void put_header(uint8_t *rom, size_t base, uint8_t map_mode,
                       uint8_t cartridge_type) {
  put_header_at(rom, 0, base, map_mode, cartridge_type);
}

static uint8_t *make_image(size_t size) {
  uint8_t *rom = calloc(1, size);
  if (!rom) abort();
  return rom;
}

static int load(Snes *snes, const uint8_t *rom, size_t size) {
  loaded_type = 0;
  loaded_rom_size = 0;
  loaded_ram_size = -1;
  return snes_loadRom(snes, rom, (int)size);
}

int main(void) {
  Snes snes;
  Cart cart;
  int fails = 0;

  memset(&snes, 0, sizeof snes);
  memset(&cart, 0, sizeof cart);
  snes.cart = &cart;

  /* 6 MB ExHiROM, header in the second half at file offset $40FFC0. */
  {
    const size_t size = 0x600000;
    uint8_t *rom = make_image(size);
    put_header(rom, 0x40ffc0, 0x25, 0x02);
    fails += check(load(&snes, rom, size), "ExHiROM $25 image loads");
    fails += check(loaded_type == CART_EXHIROM,
                   "map mode $25 at $40FFC0 selects ExHiROM");
    fails += check(loaded_ram_size == 8 * 1024, "header SRAM size is used");
    fails += check(loaded_rom_size == 0x800000,
                   "6 MB image is mirrored up to 8 MB");

    /* FastROM variant of the map mode. */
    put_header(rom, 0x40ffc0, 0x35, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_EXHIROM,
                   "map mode $35 selects ExHiROM");
    free(rom);
  }

  /* Same image behind a 512-byte copier header. */
  {
    const size_t size = 0x600000 + 0x200;
    uint8_t *rom = make_image(size);
    put_header_at(rom, 0x200, 0x40ffc0, 0x25, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_EXHIROM,
                   "copier-headered ExHiROM image is detected");
    fails += check(loaded_rom_size == 0x800000,
                   "copier header is not counted in the ROM size");
    free(rom);
  }

  /* Header with a map mode that is not ExHiROM is not a candidate there. */
  {
    const size_t size = 0x600000;
    uint8_t *rom = make_image(size);
    put_header(rom, 0x7fc0, 0x20, 0x00);
    put_header(rom, 0x40ffc0, 0x21, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_LOROM,
                   "non-ExHiROM map mode at $40FFC0 is ignored");
    free(rom);
  }

  /* Existing layouts keep their detection even in images over 4 MB. */
  {
    const size_t size = 0x600000;
    uint8_t *rom = make_image(size);
    put_header(rom, 0xffc0, 0x21, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_HIROM,
                   "HiROM header still selects HiROM");
    free(rom);

    rom = make_image(0x400000);
    put_header(rom, 0xffc0, 0x21, 0x02);
    fails += check(load(&snes, rom, 0x400000) && loaded_type == CART_HIROM &&
                       loaded_rom_size == 0x400000,
                   "4 MB HiROM image is unchanged");
    free(rom);

    rom = make_image(0x100000);
    put_header(rom, 0x7fc0, 0x20, 0x00);
    fails += check(load(&snes, rom, 0x100000) && loaded_type == CART_LOROM,
                   "LoROM header still selects LoROM");
    free(rom);
  }

  /* An ExHiROM header that asks for an unmodeled coprocessor is refused. */
  {
    const size_t size = 0x600000;
    uint8_t *rom = make_image(size);
    put_header(rom, 0x40ffc0, 0x25, 0x13);
    fails += check(!load(&snes, rom, size),
                   "ExHiROM header with a coprocessor is rejected");
    free(rom);
  }

  /* Too small to hold the third header location: no ExHiROM candidate. */
  {
    const size_t size = 0x410000 - 0x10;
    uint8_t *rom = make_image(size);
    put_header(rom, 0xffc0, 0x21, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_HIROM,
                   "image shorter than the third header is not ExHiROM");
    free(rom);
  }

  /* ExLoROM: LoROM-type header in the second 4 MB half at file offset
   * $407FC0. */
  {
    const size_t size = 0x600000;
    uint8_t *rom = make_image(size);
    put_header(rom, 0x7fc0, 0x20, 0x02);
    put_header(rom, 0x407fc0, 0x20, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_EXLOROM,
                   "LoROM-type header at $407FC0 selects ExLoROM");
    fails += check(loaded_ram_size == 8 * 1024, "ExLoROM uses the header SRAM size");
    fails += check(loaded_rom_size == 0x800000,
                   "6 MB ExLoROM image is mirrored up to 8 MB");
    put_header(rom, 0x407fc0, 0x30, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_EXLOROM,
                   "FastROM map mode $30 selects ExLoROM");
    put_header(rom, 0x407fc0, 0x22, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_EXLOROM,
                   "map mode $22 without the S-DD1 coprocessor selects ExLoROM");
    free(rom);

    /* Without a header in the first half either. */
    rom = make_image(size);
    put_header(rom, 0x407fc0, 0x20, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_EXLOROM,
                   "ExLoROM header alone is enough");
    free(rom);
  }
  {
    const size_t size = 0x600000 + 0x200;
    uint8_t *rom = make_image(size);
    put_header_at(rom, 0x200, 0x407fc0, 0x20, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_EXLOROM &&
                       loaded_rom_size == 0x800000,
                   "copier-headered ExLoROM image is detected");
    free(rom);
  }

  /* Not ExLoROM: other map modes, coprocessor boards, small images. */
  {
    const size_t size = 0x600000;
    uint8_t *rom = make_image(size);
    put_header(rom, 0x7fc0, 0x20, 0x02);
    put_header(rom, 0x407fc0, 0x21, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_LOROM,
                   "HiROM-type map mode at $407FC0 is ignored");
    free(rom);

    /* S-DD1 board (map $22, coprocessor 4, extended header) that also has
     * clean LoROM-looking bytes at $407FC0 must stay S-DD1. */
    rom = make_image(size);
    put_header(rom, 0x7fc0, 0x22, 0x45);
    rom[0x7fc0 + 0x1a] = 0x33;
    put_header(rom, 0x407fc0, 0x20, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_SDD1,
                   "S-DD1 image is not taken for ExLoROM");
    free(rom);

    /* The S-DD1 signature at $407FC0 itself is not an ExLoROM header. */
    rom = make_image(size);
    put_header(rom, 0x7fc0, 0x20, 0x02);
    put_header(rom, 0x407fc0, 0x22, 0x45);
    rom[0x407fc0 + 0x1a] = 0x33;
    fails += check(load(&snes, rom, size) && loaded_type == CART_LOROM,
                   "S-DD1 signature at $407FC0 is not ExLoROM");
    free(rom);

    /* Other coprocessor boards at the normal location (SA-1 here). */
    rom = make_image(size);
    put_header(rom, 0x7fc0, 0x23, 0x35);
    put_header(rom, 0x407fc0, 0x20, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_SA1,
                   "SA-1 image is not taken for ExLoROM");
    free(rom);

    rom = make_image(size);
    put_header(rom, 0x407fc0, 0x20, 0x13);
    fails += check(!load(&snes, rom, size),
                   "ExLoROM header with a coprocessor is rejected");
    free(rom);

    /* Up to 4 MB nothing changes, even with a second-looking header. */
    rom = make_image(0x400000);
    put_header(rom, 0x7fc0, 0x20, 0x02);
    fails += check(load(&snes, rom, 0x400000) && loaded_type == CART_LOROM &&
                       loaded_rom_size == 0x400000,
                   "4 MB LoROM image is unchanged");
    free(rom);

    /* Too short to hold the $407FC0 header. */
    rom = make_image(0x408000 - 0x10);
    put_header(rom, 0x7fc0, 0x20, 0x02);
    fails += check(load(&snes, rom, 0x408000 - 0x10) && loaded_type == CART_LOROM,
                   "image shorter than the $407FC0 header is not ExLoROM");
    free(rom);

    /* An ExHiROM image is not taken for ExLoROM. */
    rom = make_image(size);
    put_header(rom, 0x40ffc0, 0x25, 0x02);
    fails += check(load(&snes, rom, size) && loaded_type == CART_EXHIROM,
                   "ExHiROM image is not taken for ExLoROM");
    free(rom);
  }

  if (fails) return 1;
  puts("exhirom_header_test: PASS");
  return 0;
}

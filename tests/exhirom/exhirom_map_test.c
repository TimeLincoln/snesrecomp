/* ExHiROM CPU-address mapping through the real cart.c on synthetic images.
 *
 * Every 64 KB page of the image carries its own marker byte, so a read shows
 * which page of the file a CPU address reached. The expected page is derived
 * here from the hardware rule, not from the implementation:
 *   - CPU address bit 23 clear selects the second 4 MB half, set the first;
 *   - the bank's low six bits pick the 64 KB page within that half;
 *   - $00-$3F / $80-$BF reach ROM only at $8000-$FFFF, $40-$7D / $C0-$FF
 *     everywhere in the bank;
 *   - an image that is not a power of two repeats its top chunk, the way an
 *     address-decoded ROM wraps (see mirror_page below).
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cart.h"
#include "snes.h"
#include "superfx.h"

/* The SA-1 core this file links for cart.c's coprocessor hooks reports to the
 * capture facility; nothing runs it here. */
int g_tier2_capture_active;
void tier2_capture_cpu_instruction(uint8_t processor, uint32_t pc, uint8_t mx,
                                   uint8_t emulation, unsigned guest_cycles) {
  (void)processor; (void)pc; (void)mx; (void)emulation; (void)guest_cycles;
}
uint32_t snes_saveload_get_version(void) { return 0; }
void cpu_trace_offrails(const char *where, uint32_t addr) {
  (void)where;
  (void)addr;
}
SuperFx *superfx_create(uint8_t *rom, uint32_t rom_size, uint8_t *ram,
                        uint32_t ram_size) {
  (void)rom; (void)rom_size; (void)ram; (void)ram_size;
  return NULL;
}
void superfx_destroy(SuperFx *fx) { (void)fx; }
void superfx_reset(SuperFx *fx) { (void)fx; }
void superfx_set_link(SuperFx *fx, struct AnnounceChannel *link) { (void)fx; (void)link; }
uint64_t superfx_quiet_until(const SuperFx *fx, uint64_t now) { (void)fx; return now; }
void superfx_sync(SuperFx *fx, uint64_t clock) { (void)fx; (void)clock; }
bool superfx_lazy_ok(const SuperFx *fx) { (void)fx; return true; }
bool superfx_irq_possible(const SuperFx *fx) { (void)fx; return false; }
void superfx_saveload(SuperFx *fx, struct SaveLoadInfo *sli) {
  (void)fx; (void)sli;
}
void superfx_saveload_flight(SuperFx *fx, struct SaveLoadInfo *sli, bool present) { (void)fx; (void)sli; (void)present; }
uint8_t superfx_cpu_read_io(SuperFx *fx, uint16_t a) { (void)fx; (void)a; return 0; }
void superfx_cpu_write_io(SuperFx *fx, uint16_t a, uint8_t v) {
  (void)fx; (void)a; (void)v;
}
uint8_t superfx_cpu_read_rom(SuperFx *fx, uint32_t a, uint8_t ob) {
  (void)fx; (void)a; return ob;
}
uint8_t superfx_cpu_read_ram(SuperFx *fx, uint32_t a, uint8_t ob) {
  (void)fx; (void)a; return ob;
}
void superfx_cpu_write_ram(SuperFx *fx, uint32_t a, uint8_t v) {
  (void)fx; (void)a; (void)v;
}

static int g_fails;

static void check(int cond, const char *what, unsigned bank, unsigned adr) {
  if (!cond) {
    fprintf(stderr, "FAIL: %s at $%02X:%04X\n", what, bank, adr);
    g_fails++;
  }
}

/* Wrap `addr` into `size` units: keep the largest power-of-two block that
 * fits and repeat the chunk below it for the remainder (units are 64 KB
 * pages here). This is how a ROM of a non-power-of-two size answers
 * addresses past its end. */
static unsigned wrap_into(unsigned addr, unsigned size) {
  unsigned base = 0, mask = 0x80000000u;
  while (addr >= size) {
    while (!(addr & mask)) mask >>= 1;
    addr -= mask;
    if (size > mask) {
      size -= mask;
      base += mask;
    }
    mask >>= 1;
  }
  return base + addr;
}

/* The 64 KB page a CPU bank reaches. The second half starts at page $40 and
 * wraps within the bytes the image actually has beyond 4 MB. */
static unsigned page_for(unsigned bank, unsigned pages) {
  if (bank & 0x80) return wrap_into(bank & 0x3f, pages);
  return 0x40 + wrap_into(0x40 | (bank & 0x3f), pages - 0x40);
}

static uint8_t marker(unsigned page) { return (uint8_t)(page * 5 + 1); }

static void make_header(uint8_t *rom, uint8_t map_mode) {
  const size_t h = 0x40ffc0;
  memcpy(rom + h, "SYNTHETIC TEST ROM    ", 21);
  rom[h + 0x15] = map_mode;
  rom[h + 0x16] = 0x02;
  rom[h + 0x17] = 0x0d;
  rom[h + 0x18] = 3;
  rom[h + 0x19] = 1;
  rom[h + 0x1c] = 0x34;
  rom[h + 0x1d] = 0x12;
  rom[h + 0x1e] = 0xcb;
  rom[h + 0x1f] = 0xed;
  rom[h + 0x3c] = 0x00;
  rom[h + 0x3d] = 0x80;
  rom[0x408000] = 0x78;
}

static void run(unsigned pages) {
  const size_t size = (size_t)pages << 16;
  uint8_t *img = malloc(size);
  for (unsigned p = 0; p < pages; p++) memset(img + ((size_t)p << 16), marker(p), 0x10000);
  make_header(img, 0x25);

  Snes snes;
  memset(&snes, 0, sizeof snes);
  Cart *cart = cart_init(&snes);
  snes.cart = cart;
  if (!snes_loadRom(&snes, img, (int)size)) {
    fprintf(stderr, "FAIL: image of %u pages did not load\n", pages);
    g_fails++;
    return;
  }
  check(cart->type == CART_EXHIROM, "image selects the ExHiROM mapper", 0, 0);
  check(cart->romSize == 0x800000, "ROM is padded to 8 MB", 0, 0);
  check(cart->romImageSize == size, "image size is kept", 0, 0);

  /* The probe offsets avoid the header block and the reset opcode. */
  static const uint16_t offs[] = {0x9234, 0xa001, 0xf000};
  for (unsigned bank = 0; bank < 0x100; bank++) {
    if (bank == 0x7e || bank == 0x7f) continue;
    for (unsigned i = 0; i < 3; i++) {
      unsigned adr = offs[i];
      uint8_t want = marker(page_for(bank, pages));
      check(cart_read(cart, bank, adr) == want, "$8000+ read", bank, adr);
      uint8_t *p = cart_getRomPtr(cart, bank, adr);
      check(p != NULL && *p == want, "pointer matches read", bank, adr);
    }
    /* Below $8000 only the full banks $40-$7D and $C0-$FF are ROM. */
    int full = (bank >= 0x40 && bank < 0x7e) || bank >= 0xc0;
    uint8_t *p = cart_getRomPtr(cart, bank, 0x1234);
    if (full) {
      check(p && *p == marker(page_for(bank, pages)), "full-bank low read", bank, 0x1234);
      check(cart_read(cart, bank, 0x1234) == marker(page_for(bank, pages)),
            "full-bank low cart_read", bank, 0x1234);
    } else {
      check(p == NULL, "system-bank low address is not ROM", bank, 0x1234);
    }
  }

  /* Direct offsets: first half at $C0/$80, second half at $40/$00. */
  check(cart_getRomPtr(cart, 0xc0, 0x0000) == cart->rom, "$C0:0000 is file offset 0", 0xc0, 0);
  check(cart_getRomPtr(cart, 0x80, 0x8000) == cart->rom + 0x8000, "$80:8000 is file offset $8000", 0x80, 0x8000);
  check(cart_getRomPtr(cart, 0xff, 0xffff) == cart->rom + 0x3fffff, "$FF:FFFF ends the first half", 0xff, 0xffff);
  check(cart_getRomPtr(cart, 0x40, 0x0000) == cart->rom + 0x400000, "$40:0000 starts the second half", 0x40, 0);
  check(cart_getRomPtr(cart, 0x00, 0x8000) == cart->rom + 0x408000, "$00:8000 is file offset $408000", 0, 0x8000);
  check(cart_getRomPtr(cart, 0x00, 0xffc0) == cart->rom + 0x40ffc0, "$00:FFC0 is the header", 0, 0xffc0);
  check(cart_read(cart, 0x00, 0xfffd) == 0x80, "reset vector high byte is read", 0, 0xfffd);
  check(cart_getRomPtr(cart, 0x7e, 0x8000) == NULL, "WRAM bank is not ROM", 0x7e, 0x8000);
  check(cart_getRomPtr(cart, 0x7f, 0x8000) == NULL, "WRAM bank is not ROM", 0x7f, 0x8000);

  /* ROM is read-only. */
  uint8_t before = cart_read(cart, 0xc0, 0x9000);
  cart_write(cart, 0xc0, 0x9000, (uint8_t)~before);
  cart_write(cart, 0x40, 0x9000, 0xee);
  check(cart_read(cart, 0xc0, 0x9000) == before, "ROM write is ignored", 0xc0, 0x9000);

  /* SRAM: 8 KB (header byte 3) at $20-$3F / $A0-$BF : $6000-$7FFF. */
  check(cart->ramSize == 8192, "SRAM size comes from the header", 0, 0);
  cart_write(cart, 0x20, 0x6000, 0xa5);
  check(cart->ram[0] == 0xa5, "$20:6000 is the first SRAM byte", 0x20, 0x6000);
  check(cart_read(cart, 0xa0, 0x6000) == 0xa5, "$A0:6000 mirrors $20:6000", 0xa0, 0x6000);
  check(cart_read(cart, 0x30, 0x6000) == 0xa5, "8 KB SRAM repeats across banks", 0x30, 0x6000);
  cart_write(cart, 0x3f, 0x7fff, 0x5a);
  check(cart->ram[0x1fff] == 0x5a, "$3F:7FFF is the last SRAM byte", 0x3f, 0x7fff);
  check(cart_read(cart, 0xbf, 0x7fff) == 0x5a, "$BF:7FFF mirrors $3F:7FFF", 0xbf, 0x7fff);
  cart_write(cart, 0x10, 0x6000, 0x11);
  check(cart->ram[0] == 0xa5, "$00-$1F:6000 is not SRAM", 0x10, 0x6000);
  check(cart_getRomPtr(cart, 0x20, 0x6000) == NULL, "SRAM window is not ROM", 0x20, 0x6000);
  cart_write(cart, 0x40, 0x6000, 0x22);
  check(cart->ram[0] == 0xa5, "$40:6000 is ROM, not SRAM", 0x40, 0x6000);
  check(cart_read(cart, 0x40, 0x6000) == marker(page_for(0x40, pages)),
        "$40:6000 reads ROM", 0x40, 0x6000);

  cart_free(cart);
  free(img);
}

int main(void) {
  /* 5, 6, 7 and 8 MB: every non-power-of-two size and the full image. */
  run(0x50);
  run(0x60);
  run(0x70);
  run(0x80);
  if (g_fails) {
    fprintf(stderr, "exhirom_map_test: %d failure(s)\n", g_fails);
    return 1;
  }
  puts("exhirom_map_test: PASS");
  return 0;
}

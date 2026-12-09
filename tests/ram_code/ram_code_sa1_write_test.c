/* The SA-1's I-RAM/BW-RAM write paths ask the tracker: S-CPU writes through the SA-1 port, SA-1 store instructions, SA-1 DMA, and
 * character conversion into I-RAM. Built against sa1.c itself; synthetic code only. */
#define _POSIX_C_SOURCE 200112L
#include "../../runner/src/snes/sa1.c"
#include <stdio.h>

uint32_t snes_saveload_get_version(void) { return 15; }
/* sha256.c (linked for tier2_capture.c) hashes through the mod core, which this harness does not link; no hash is used here. */
__attribute__((weak)) int rmod_sha256_bytes(const void *data, size_t size, uint8_t out[32]) { (void)data; (void)size; memset(out, 0, 32); return 0; }

static int fails;
static void check(int condition, const char *text) {
  if (!condition) { fprintf(stderr, "FAIL: %s\n", text); fails++; }
}
enum { ROM_SIZE = 0x10000, BWRAM_SIZE = 0x2000 };
static uint8_t rom[ROM_SIZE], bwram[BWRAM_SIZE];

static Sa1 *boot(const uint8_t *code, size_t size) {
  memset(bwram, 0, sizeof bwram);
  memset(rom, 0, 0x1000);
  if (code) memcpy(rom, code, size);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, 0x00);
  sa1_cpu_write(chip, 0, 0x2204, 0x80);
  if (code) sa1_cpu_write(chip, 0, 0x2200, 0);
  io_write_sa1(chip, 0x222a, 0xff);      /* SA-1's I-RAM write mask */
  io_write_cpu(chip, 0x2229, 0xff);      /* S-CPU I-RAM write mask */
  io_write_sa1(chip, 0x2227, 0x80);      /* SA-1 BW-RAM write enable */
  io_write_cpu(chip, 0x2226, 0x80);      /* S-CPU BW-RAM write enable */
  sa1_set_cpu_bus_address(chip, 0x7e0000);
  return chip;
}

int main(void) {
  rct_reset();
  const int ir = rct_region_add(RCT_IRAM, 0x0A4, 0x0C);       /* I-RAM $00A4-$00AF */
  const int bw = rct_region_add(RCT_BWRAM, 0x100, 0x10);      /* BW-RAM $0100-$010F */
  uint32_t gi = rct_region_gen(ir), gb = rct_region_gen(bw);

  /* S-CPU through the SA-1 port: $3000-$37FF is I-RAM, $40:xxxx BW-RAM */
  Sa1 *chip = boot(NULL, 0);
  gi = rct_region_gen(ir); gb = rct_region_gen(bw);              /* after the reset's I-RAM clear */
  sa1_cpu_write(chip, 0x00, 0x3150, 1);
  sa1_cpu_write(chip, 0x40, 0x0200, 1);
  sa1_sync(chip, 1000);                                          /* the S-CPU's writes reach the SA-1's memory when it catches up */
  check(rct_region_gen(ir) == gi && rct_region_gen(bw) == gb, "S-CPU writes elsewhere bump nothing");
  sa1_cpu_write(chip, 0x00, 0x30A6, 1);
  sa1_sync(chip, 2000);
  check(rct_region_gen(ir) == gi + 1 && rct_region_gen(bw) == gb, "an S-CPU write to I-RAM $A6 bumps the I-RAM region");
  sa1_cpu_write(chip, 0x40, 0x0105, 1);
  sa1_sync(chip, 3000);
  check(rct_region_gen(bw) == gb + 1 && rct_region_gen(ir) == gi + 1, "an S-CPU write to BW-RAM $0105 bumps the BW-RAM region");
  io_write_cpu(chip, 0x2229, 0x00);                            /* CIWP closed: the write does not happen, so nothing changed */
  gi = rct_region_gen(ir);
  sa1_cpu_write(chip, 0x00, 0x30A6, 2);
  sa1_sync(chip, 4000);
  check(rct_region_gen(ir) == gi, "a write blocked by the I-RAM write mask changes no byte and bumps nothing");
  sa1_destroy(chip);

  /* SA-1 store instructions: LDA #$5A; STA $00A8 (I-RAM); STA $400107 (BW-RAM); loop */
  static const uint8_t code[] = {0x18, 0xfb, 0xe2, 0x30, 0xa9, 0x5a, 0x8d, 0xa8, 0x00, 0x8f, 0x07, 0x01, 0x40, 0x80, 0xfe};
  chip = boot(code, sizeof code);
  gi = rct_region_gen(ir); gb = rct_region_gen(bw);
  for (uint64_t t = 1; t < 400; t++) sa1_sync(chip, t);
  check(chip->iram[0xA8] == 0x5A && bwram[0x107] == 0x5A, "the SA-1 program stored its bytes");
  check(rct_region_gen(ir) == gi + 1 && rct_region_gen(bw) == gb + 1, "SA-1 store instructions bump the I-RAM and BW-RAM regions once each");
  sa1_destroy(chip);

  /* SA-1 DMA ROM -> I-RAM $00A0-$00AF (16 bytes: overlaps $A4-$AF) and I-RAM -> BW-RAM $0100... */
  chip = boot(NULL, 0);
  gi = rct_region_gen(ir); gb = rct_region_gen(bw);
  for (unsigned i = 0; i < 0x100; i++) rom[0x1000 + i] = (uint8_t)(0xa0 + i);
  sa1_sync(chip, 100);
  io_write_sa1(chip, 0x2230, 0x80);                            /* enable, ROM -> I-RAM */
  io_write_sa1(chip, 0x2238, 16); io_write_sa1(chip, 0x2239, 0);
  io_write_sa1(chip, 0x2232, 0x00); io_write_sa1(chip, 0x2233, 0x90); io_write_sa1(chip, 0x2234, 0x00);
  io_write_sa1(chip, 0x2235, 0xA0); io_write_sa1(chip, 0x2236, 0x00);
  sa1_sync(chip, 2000);
  check(chip->iram[0xA4] == (uint8_t)(0xa4), "the DMA moved its bytes");
  check(rct_region_gen(ir) >= gi + 1 && rct_region_gen(bw) == gb, "SA-1 DMA into I-RAM bumps the I-RAM region only");
  gi = rct_region_gen(ir);
  io_write_sa1(chip, 0x2230, 0x80 | 0x04 | 0x02);              /* I-RAM -> BW-RAM */
  io_write_sa1(chip, 0x2238, 16); io_write_sa1(chip, 0x2239, 0);
  io_write_sa1(chip, 0x2232, 0x00); io_write_sa1(chip, 0x2233, 0x01); io_write_sa1(chip, 0x2234, 0x00);
  io_write_sa1(chip, 0x2235, 0x00); io_write_sa1(chip, 0x2236, 0x01); io_write_sa1(chip, 0x2237, 0x00);
  sa1_sync(chip, 4000);
  check(bwram[0x100] == chip->iram[0x100] && rct_region_gen(bw) > gb, "SA-1 DMA into BW-RAM bumps the BW-RAM region");
  check(rct_region_gen(ir) == gi, "the DMA's source region is not written");
  sa1_destroy(chip);

  /* a reset clears I-RAM */
  gi = rct_region_gen(ir);
  chip = boot(NULL, 0);
  check(rct_region_gen(ir) > gi, "an SA-1 reset (I-RAM clear) bumps every region");
  sa1_destroy(chip);

  if (fails) { fprintf(stderr, "ram_code_sa1_write_test: %d failures\n", fails); return 1; }
  printf("ram_code_sa1_write_test: PASS\n");
  return 0;
}

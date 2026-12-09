/* S-DD1 rate table against the old core (sdd1.c linked directly): decoding takes no clock (no API carries one, sdd1_sync changes
 * nothing), every requested byte is available at once, and the register writes take effect at the write. Synthetic stream. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdd1.h"
#include "shapes/sdd1_timing.h"

static int g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

int main(int argc, char **argv) {
  const char *name = argc > 1 ? argv[1] : "bsnes";
  const DevRef ref = !strcmp(name, "fpga") ? DEV_REF_FPGA : DEV_REF_BSNES;
  setenv("SNESRECOMP_TIMING_REF", name, 1);
  static uint8_t rom[0x100000];
  uint32_t x = 0x12345u;
  for (size_t i = 0; i < sizeof rom; i++) { x = x * 1664525u + 1013904223u; rom[i] = (uint8_t)(x >> 24); }
  Sdd1 *s = sdd1_create(rom, sizeof rom, NULL, 0);
  CHECK(s);
  sdd1_reset(s);
  const DevTable *t = sdd1_rate_table(ref);
  /* armed by the register writes themselves */
  sdd1_write(s, 0x4800, 0x01); sdd1_write(s, 0x4801, 0x01);
  CHECK(s->r4800 == 1 && s->r4801 == 1 && dev_entry(t, SDD1_E_ARM)->due == 0);
  sdd1_dma_init(s, 0, 0xc00100u, 512);
  CHECK(sdd1_dma_active(s, 0));
  Sdd1 snap = *s;
  sdd1_sync(s, 123456789u);              /* no clock input does anything */
  CHECK(!memcmp(&snap, s, sizeof snap));
  for (unsigned i = 0; i < 512; i++) (void)sdd1_dma_get_byte(s, 0);
  CHECK(s->dma_state[0].header_read && s->dma_state[0].decomp_pos == 512);   /* all 512 bytes handed out, no wait */
  CHECK(sdd1_bytes_ready_clocks(ref, 512) == 0 && dev_entry(t, SDD1_E_DMA_STALL)->length == 0);
  /* the MMC window: the register holds the new bank at the write */
  sdd1_write(s, 0x4804, 0x02);
  CHECK(s->r4804 == 2 && dev_entry(t, SDD1_E_MMC_WRITE)->due == 0);
  /* a channel not armed does not decode */
  sdd1_dma_init(s, 3, 0xc00100u, 16);
  CHECK(!sdd1_dma_active(s, 3));
  sdd1_destroy(s);
  const QmShapeTable *q = sdd1_rate_shapes(ref);
  CHECK(q->cls == QM_SHAPE_EVENT && q->count == SDD1_E_COUNT && !qm_shape_lookup(q, SDD1_E_COUNT, 0));
  CHECK(sdd1_rate_shapes(DEV_REF_BSNES)->hash == sdd1_rate_shapes(DEV_REF_FPGA)->hash);
  printf("sdd1 hash %016llx\n", (unsigned long long)q->hash);
  CHECK(q->hash == 0x3cb0297cacf57c37ull);   /* pinned */
  printf("sdd1 timing [%s]: %d checks PASS\n", name, g_checks);
  return 0;
}

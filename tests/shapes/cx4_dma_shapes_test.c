/* The Cx4's DMA shapes (runner/src/snes/shapes/cx4_dma_shapes.c) against cx4.c, per timing reference: a DMA of `len` bytes between each pair of
 * spaces (ROM, cart RAM, data RAM) at several wait-register settings; the master clocks from the $7F47 write to the end of the chip's bus
 * ownership must equal len * (source access + destination access) Cx4 clocks, converted at 20 MHz / 21.477272 MHz, where an access costs
 * access_base + the region's wait, and the fpga set takes src_adjust_dst_ram off a source wait above src_adjust_min_wait when the destination
 * is the data RAM. The same-space transfer wedges the bus (DMA_OV_BUS_LOCK). */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/cx4.h"
#include "snes/timing_ref.h"
#include "snes/shapes/device_shapes.h"
#include "snes/shapes/dma_shape.h"

#define PIN_CX4_DMA_BSNES_HASH 0x6c493d21b393939aull
#define PIN_CX4_DMA_FPGA_HASH 0xdfcbfa5a91eb8c12ull

static int fails;
static void expect(int ok, const char *what) { if (!ok) { fprintf(stderr, "FAIL: %s\n", what); fails++; } }

enum Space { ROM, RAM, DRAM };
static const uint32_t base_addr[3] = { 0x008000u, 0x700000u, 0x006000u };

/* the Cx4 clocks one byte takes by the table */
static unsigned table_byte(const DmaShape *s, enum Space src, enum Space dst, unsigned wrom, unsigned wram) {
  const unsigned sw = s->access_base + (src == ROM ? wrom : src == RAM ? wram : 0u) - (src == DRAM ? s->access_base - 1u : 0u);
  unsigned srcw = src == DRAM ? 1u : sw;
  const unsigned dstw = dst == DRAM ? 1u : s->access_base + (dst == ROM ? wrom : wram);
  if (dst == DRAM && s->src_adjust_dst_ram && srcw > s->src_adjust_min_wait) srcw = (unsigned)((int)srcw + s->src_adjust_dst_ram);
  return srcw + dstw;
}

/* Master clocks from the $7F4F start of a one-instruction program (HALT) to its end, with a DMA started just before it (len 0: none). The DMA
 * is made in one go inside the chip's catch-up and leaves its Cx4 clocks as a debt the program waits out (cx4.c cx4_dma: "executed in one go
 * and leaves its cycles"), so the DMA's own length is the difference to the run without it. */
static long long run_prog(int with_dma, enum Space src, enum Space dst, unsigned wrom, unsigned wram, unsigned len, int *locked) {
  static uint8_t rom[0x10000], ram[0x40000];
  memset(rom, 0, sizeof rom); memset(ram, 0, sizeof ram);
  rom[0] = 0x00; rom[1] = 0xfc;   /* HALT */
  Cx4 *c = cx4_create(rom, sizeof rom, ram, sizeof ram);
  assert(c);
  uint64_t t = 1000;
  cx4_sync(c, t);
  cx4_write(c, 0x7f50, (uint8_t)(wram | (wrom << 4)));
  if (with_dma) {
    const uint32_t a = base_addr[src], b = base_addr[dst] + (dst == ROM ? 0x1000u : 0u);
    cx4_write(c, 0x7f40, (uint8_t)a); cx4_write(c, 0x7f41, (uint8_t)(a >> 8)); cx4_write(c, 0x7f42, (uint8_t)(a >> 16));
    cx4_write(c, 0x7f43, (uint8_t)len); cx4_write(c, 0x7f44, (uint8_t)(len >> 8));
    cx4_write(c, 0x7f45, (uint8_t)b); cx4_write(c, 0x7f46, (uint8_t)(b >> 8));
    cx4_write(c, 0x7f47, (uint8_t)(b >> 16));   /* starts the DMA */
    cx4_sync(c, ++t);
  }
  *locked = cx4_locked(c);
  cx4_write(c, 0x7f49, 0); cx4_write(c, 0x7f4a, 0x80); cx4_write(c, 0x7f4b, 0);
  cx4_write(c, 0x7f4f, 0);
  const uint64_t t0 = t;
  while ((cx4_read(c, 0x7f5e) & 0x40) && t - t0 < 400000) cx4_sync(c, ++t);
  cx4_destroy(c);
  return (long long)(t - t0);
}
static long long run(enum Space src, enum Space dst, unsigned wrom, unsigned wram, unsigned len, int *locked) {
  int l0;
  const long long base = run_prog(0, src, dst, wrom, wram, 0, &l0);
  return run_prog(1, src, dst, wrom, wram, len, locked) - base;
}

int main(void) {
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    setenv("SNESRECOMP_TIMING_REF", r == SHAPE_REF_FPGA ? "fpga" : "bsnes", 1);
    unsigned count; const DmaShape *s = cx4_dma_shapes((ShapeRef)r, &count);
    expect(count == 1 && s->unit_kind == QM_UNIT_DMA_CX4 && s->clock_num == 21477272u && s->clock_den == 20000000u && (s->overrides & DMA_OV_BUS_LOCK) && !(s->flags & DMA_F_HALTS_CPU), "cx4 shape identity");
    static const struct { enum Space src, dst; } pairs[] = { {ROM, DRAM}, {ROM, RAM}, {RAM, DRAM}, {RAM, ROM}, {DRAM, RAM}, {DRAM, ROM} };
    for (unsigned p = 0; p < sizeof pairs / sizeof *pairs; p++)
      for (unsigned wrom = 0; wrom < 8; wrom += 3)
        for (unsigned wram = 0; wram < 8; wram += 3) {
          const unsigned len = 200;
          int locked;
          const long long got = run(pairs[p].src, pairs[p].dst, wrom, wram, len, &locked);
          const double want = (double)len * table_byte(s, pairs[p].src, pairs[p].dst, wrom, wram) * (double)s->clock_num / (double)s->clock_den;
          if (locked || got < want - 3 || got > want + 3) {
            fprintf(stderr, "%s src %d dst %d wrom %u wram %u: cx4.c %lld master clocks, table %.1f (locked %d)\n", shape_ref_name((ShapeRef)r), pairs[p].src, pairs[p].dst, wrom, wram, got, want, locked);
            expect(0, "DMA length = len * (src + dst access) from the table");
          }
        }
    int locked;
    (void)run(ROM, ROM, 3, 3, 8, &locked); expect(locked, "ROM->ROM wedges the bus");
    (void)run(RAM, RAM, 3, 3, 8, &locked); expect(locked, "RAM->RAM wedges the bus");
    fprintf(stderr, "cx4 dma %s hash %016" PRIx64 "\n", shape_ref_name((ShapeRef)r), cx4_dma_shapes_hash((ShapeRef)r));
  }
  expect(cx4_dma_shapes_hash(SHAPE_REF_BSNES) != cx4_dma_shapes_hash(SHAPE_REF_FPGA), "bsnes and fpga differ");
  expect(cx4_dma_shapes_hash(SHAPE_REF_BSNES) == PIN_CX4_DMA_BSNES_HASH, "cx4 bsnes hash pinned");
  expect(cx4_dma_shapes_hash(SHAPE_REF_FPGA) == PIN_CX4_DMA_FPGA_HASH, "cx4 fpga hash pinned");
  device_shape_registry_clear();
  expect(cx4_dma_shapes_register() == 0, "register cx4");
  const QmShapeTable *b = device_shape_find("cx4", SHAPE_REF_BSNES, QM_SHAPE_DMA), *f = device_shape_find("cx4", SHAPE_REF_FPGA, QM_SHAPE_DMA);
  expect(b && f && cx4_dma_shapes(SHAPE_REF_BSNES, NULL) != cx4_dma_shapes(SHAPE_REF_FPGA, NULL) && b->hash != f->hash, "cx4: own tables, own hashes");
  if (fails) return 1;
  puts("cx4_dma_shapes_test: PASS");
  return 0;
}

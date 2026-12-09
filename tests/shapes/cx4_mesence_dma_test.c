/* The Cx4's mesence DMA shape (runner/src/snes/shapes/cx4_dma_shapes.c, cx4_dma_shapes(SHAPE_REF_MESENCE)) against
 *  1. an independent model of MesenCE's ProcessDma (Cx4.cpp:216-249) and GetAccessDelay (251-263): per byte Step(delay(source)), read, Step(delay(dest)), write, a delay of
 *     1 + the region's wait for ROM and save RAM and 1 for any other space, converted at 20,000,000 / 21,477,270; run on the table's fields for 9 space pairs x 8 x 8 wait settings;
 *  2. the leaf core cx4.c under the bsnes reference (its charge of 1 for the data RAM equals MesenCE's rule, so the timing must agree where neither side locks);
 *  3. the lock rule: MesenCE wedges the bus when the two spaces are equal or the destination is ROM (Cx4.cpp:216-232); the leaf wedges only equal spaces. The pairs where they differ are listed
 *     (a behavior difference, now the mesence variant of cx4_behavior_mesence.inc; tests/shapes/cx4_behavior_test.c runs it), the edge granularity (MesenCE yields to the target cycle after every byte, 240-242; the leaf runs the transfer whole) and the pinned hash.
 */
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

#define PIN_CX4_DMA_MESENCE_HASH 0x62a1f84d9a859229ull

static int fails;
static void expect(int ok, const char *what) { if (!ok) { fprintf(stderr, "FAIL: %s\n", what); fails++; } }

enum Space { ROM, RAM, DRAM };
static const uint32_t base_addr[3] = { 0x008000u, 0x700000u, 0x006000u };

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


/* MesenCE: the clocks of one byte, from its own rules */
static unsigned mc_delay(enum Space s, unsigned wrom, unsigned wram) { return s == ROM ? 1u + wrom : s == RAM ? 1u + wram : 1u; }
static int mc_locks(enum Space src, enum Space dst) { return src == dst || dst == ROM; }   /* Cx4.cpp:225-232: equal handler types, or a ROM destination */

int main(void) {
  setenv("SNESRECOMP_TIMING_REF", "bsnes", 1);
  unsigned count; const DmaShape *s = cx4_dma_shapes(SHAPE_REF_MESENCE, &count);
  expect(count == 1 && s->unit_kind == QM_UNIT_DMA_CX4 && s->clock_num == 21477270u && s->clock_den == 20000000u && (s->overrides & DMA_OV_BUS_LOCK) && (s->flags & DMA_F_OWN_CLOCK) && !(s->flags & DMA_F_HALTS_CPU), "cx4 mesence shape identity");
  expect(s->access_base == 1 && s->src_adjust_dst_ram == 0 && s->native.device.access_other_adjust == 0, "base 1, no adjustments (a non-ROM/RAM access costs 1: GetAccessDelay 262)");
  expect(s->edge_granularity == DMA_EDGE_SLOT && s->cut_slot == QM_ANY_EVENT && s->cut_setup == 0 && s->cut_end == 0, "MesenCE yields after every byte (Cx4.cpp:240-242): every event may cut at a slot boundary; nothing inside a byte's two Steps (233-236)");
  /* step rows (spec 5.3): the byte's source and destination Steps (Cx4.cpp:233-236) are two steps; the boundary between them is listed and not cuttable, the one after the second is the slot edge (cut_slot) */
  expect(s->native.steps.n == 1 && s->native.steps.row[0].after_step == 1 && s->native.steps.row[0].cut_mask == 0, "intra-slot step row: after step 1, empty mask");
  { unsigned nb; const DmaShape *b = cx4_dma_shapes(SHAPE_REF_BSNES, &nb), *f = cx4_dma_shapes(SHAPE_REF_FPGA, &nb); expect(!b->native.steps.n && !f->native.steps.n, "bsnes and fpga rows have no step rows (hashes unchanged)"); }
  static const struct { enum Space src, dst; } pairs[] = { {ROM, DRAM}, {ROM, RAM}, {RAM, DRAM}, {RAM, ROM}, {DRAM, RAM}, {DRAM, ROM}, {ROM, ROM}, {RAM, RAM}, {DRAM, DRAM} };
  unsigned diff_lock = 0;
  for (unsigned p = 0; p < sizeof pairs / sizeof *pairs; p++) {
    for (unsigned wrom = 0; wrom < 8; wrom += 3)
      for (unsigned wram = 0; wram < 8; wram += 3) {
        const unsigned len = 200;
        int locked;
        const long long got = run(pairs[p].src, pairs[p].dst, wrom, wram, len, &locked);
        /* the table's own formula, the model's rule */
        const unsigned tbl = (s->access_base + (pairs[p].src == ROM ? wrom : pairs[p].src == RAM ? wram : 0u) - (pairs[p].src == DRAM ? s->access_base - 1u : 0u)) + (pairs[p].dst == DRAM ? 1u : s->access_base + (pairs[p].dst == ROM ? wrom : wram));
        const unsigned mc = mc_delay(pairs[p].src, wrom, wram) + mc_delay(pairs[p].dst, wrom, wram);
        expect(tbl == mc, "table formula equals the MesenCE rule");
        const double want = (double)len * mc * (double)s->clock_num / (double)s->clock_den;
        if (!locked && !mc_locks(pairs[p].src, pairs[p].dst) && (got < (long long)(want * 21477272.0 / 21477270.0) - 3 || got > (long long)(want * 21477272.0 / 21477270.0) + 3)) {
          fprintf(stderr, "src %d dst %d wrom %u wram %u: cx4.c %lld master clocks, MesenCE rule %.1f\n", pairs[p].src, pairs[p].dst, wrom, wram, got, want);
          expect(0, "DMA length equals the MesenCE rule where the leaf does not lock");
        }
        if (wrom == 0 && wram == 0 && (!!locked != mc_locks(pairs[p].src, pairs[p].dst))) { diff_lock++; fprintf(stderr, "lock differs: src %d dst %d leaf %d MesenCE %d\n", pairs[p].src, pairs[p].dst, locked, mc_locks(pairs[p].src, pairs[p].dst)); }
      }
  }
  /* the pairs that differ are exactly the ones the leaf does not lock but MesenCE does (a ROM destination from RAM or the data RAM, and data RAM to data RAM) */
  expect(diff_lock == 3, "lock rule differs for exactly RAM->ROM, DRAM->ROM and DRAM->DRAM (behavior, needs-approval)");
  fprintf(stderr, "cx4 dma mesence hash %016" PRIx64 "\n", cx4_dma_shapes_hash(SHAPE_REF_MESENCE));
  expect(cx4_dma_shapes_hash(SHAPE_REF_MESENCE) == PIN_CX4_DMA_MESENCE_HASH, "cx4 mesence hash pinned");
  expect(cx4_dma_shapes_hash(SHAPE_REF_MESENCE) != cx4_dma_shapes_hash(SHAPE_REF_BSNES) && cx4_dma_shapes_hash(SHAPE_REF_BSNES) == 0xaa307d2d21fdd7d2ull && cx4_dma_shapes_hash(SHAPE_REF_FPGA) == 0xdfcbfa5a91eb8c12ull, "bsnes and fpga hashes unchanged");
  device_shape_registry_clear();
  expect(cx4_dma_shapes_register() == 0 && cx4_dma_shapes_register_mesence() == 0, "register");
  const QmShapeTable *m = device_shape_find("cx4", SHAPE_REF_MESENCE, QM_SHAPE_DMA);
  expect(m && m->hash == cx4_dma_shapes_hash(SHAPE_REF_MESENCE) && !device_shape_find("cx4", SHAPE_REF_MESENCE, QM_SHAPE_INSN), "cx4 mesence DMA registered under QM_SHAPE_DMA");
  if (fails) return 1;
  puts("cx4_mesence_dma_test: PASS");
  return 0;
}

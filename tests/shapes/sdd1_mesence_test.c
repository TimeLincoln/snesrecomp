/* S-DD1 mesence rows: events (runner/src/snes/shapes/sdd1_timing.c, DEV_REF_MESENCE) and the DMA row (sdd1_dma_shapes.c, SHAPE_REF_MESENCE).
 *
 * MesenCE decodes at the moment the DMA's source read is intercepted (Sdd1Mmc::Read, Sdd1Mmc.cpp:44-75: Init on the first byte, GetDecompressedByte per read) and charges no clock for it;
 * the DMA is the standard S-CPU DMA (SnesDmaController.cpp:74-110: 8 master clocks of overhead and 8 per byte). Checks:
 *  1. the event rows: every row the same number as the bsnes table (the old core decodes instantly too), each with its MesenCE citation; bytes ready at once for any count;
 *  2. the DMA row: equal to the S-CPU mesence general row in every numeric field, with the byte-source and arming overrides, halting the S-CPU; slot 8 clocks (SnesDmaController.cpp:91);
 *  3. BEHAVIOR differences from the leaf sdd1.c, measured on it: $4804-$4807 are stored and read unmasked in MesenCE (Sdd1.cpp:75-80, 58-65), the leaf keeps val & 0x8f;
 *     $4802/$4803 read through to the S-CPU register handler in MesenCE, the leaf returns 0. Needs-approval: a leaf change. Counted and pinned;
 *  4. registration, hash pins, other models untouched. */
#define _POSIX_C_SOURCE 200809L
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdd1.h"
#include "shapes/sdd1_timing.h"
#include "shapes/device_shapes.h"
#include "shapes/dma_shape.h"

#define PIN_EVENTS_MESENCE 0x3cb0297cacf57c37ull   /* the DMA row is not pinned to a literal: it is the S-CPU mesence general row (feat/core's table) plus two overrides, recomputed below */
static int fails, checks;
#define EXPECT(c, what) do { checks++; if (!(c)) { fprintf(stderr, "FAIL: %s\n", what); fails++; } } while (0)

int main(void) {
  const DevTable *m = sdd1_rate_table(DEV_REF_MESENCE), *b = sdd1_rate_table(DEV_REF_BSNES);
  EXPECT(m->count == SDD1_E_COUNT && m->cls == QM_SHAPE_EVENT, "event table shape");
  for (unsigned i = 0; i < SDD1_E_COUNT; i++) {
    const DevEntry *a = dev_entry(m, i), *c = dev_entry(b, i);
    EXPECT(a && a->id == i && a->due == c->due && a->length == c->length && a->count == c->count && a->visible == c->visible && a->flags == c->flags && a->unit == c->unit && a->anchor == c->anchor, "row equals the bsnes row (no clock charged)");
    EXPECT(a->source && (strstr(a->source, "Sdd1") || strstr(a->source, "SnesDmaController")), "row cites MesenCE");
  }
  for (uint32_t n = 0; n < 70000; n += 997) EXPECT(sdd1_bytes_ready_clocks(DEV_REF_MESENCE, n) == 0, "decoded bytes available at once");
  EXPECT(m->hash == b->hash, "same numbers: same hash as bsnes");

  /* 2. DMA */
  unsigned ng, ns;
  const DmaShape *gs = scpu_dma_shapes(SHAPE_REF_MESENCE, &ng);   /* ng is set before the call that reads it (argument evaluation order is unspecified) */
  const DmaShape *g = dma_shape_find(gs, ng, QM_UNIT_DMA_GENERAL);
  const DmaShape *d = sdd1_dma_shapes(SHAPE_REF_MESENCE, &ns);
  EXPECT(g && d && ns == 1 && d->unit_kind == QM_UNIT_DMA_SDD1, "entries");
  DmaShape x = *g, y = *d;
  x.name = y.name = ""; x.unit_kind = y.unit_kind = 0; x.overrides = y.overrides = 0;
  EXPECT(!memcmp(&x, &y, sizeof x), "every field but name, kind and overrides equals the S-CPU mesence general row");
  EXPECT((d->overrides & (DMA_OV_BYTE_SOURCE | DMA_OV_ARM)) == (DMA_OV_BYTE_SOURCE | DMA_OV_ARM) && (d->flags & DMA_F_HALTS_CPU), "halts the S-CPU; byte source and arming overrides");
  EXPECT(d->slot_clocks == 8, "8 master clocks per byte (SnesDmaController.cpp:91)");
  EXPECT(sdd1_dma_shapes(SHAPE_REF_BSNES, NULL) != d, "bsnes and mesence rows are separate storage");

  /* 3. behavior differences, measured on the leaf */
  static uint8_t rom[0x100000];
  Sdd1 *s = sdd1_create(rom, sizeof rom, NULL, 0);
  EXPECT(s != NULL, "leaf created");
  unsigned nbeh = 0;
  if (s) {
    sdd1_reset(s);
    for (unsigned r = 4; r < 8; r++) { sdd1_write(s, (uint16_t)(0x4800 + r), 0xff); nbeh += sdd1_read(s, (uint16_t)(0x4800 + r)) != 0xff; }   /* MesenCE returns 0xFF */
    EXPECT(nbeh == 4, "the leaf masks $4804-$4807 with 0x8f; MesenCE keeps all 8 bits");
    sdd1_write(s, 0x4802, 0x5a); sdd1_write(s, 0x4803, 0x5a);
    EXPECT(sdd1_read(s, 0x4802) == 0 && sdd1_read(s, 0x4803) == 0, "the leaf reads $4802/$4803 as 0; MesenCE forwards them to the S-CPU register handler");
    nbeh += 2;
  }
  printf("sdd1 mesence: events equal bsnes (timing: none), DMA = S-CPU mesence general row + byte source + arming, %u behavior differences (4 masked bank registers, 2 read-through)\n", nbeh);

  /* 4. registration */
  device_shape_registry_clear();
  EXPECT(sdd1_mesence_register() == 0, "register");
  EXPECT(device_shape_find("sdd1", SHAPE_REF_MESENCE, QM_SHAPE_EVENT) == sdd1_rate_shapes(DEV_REF_MESENCE) && device_shape_find("sdd1", SHAPE_REF_MESENCE, QM_SHAPE_DMA), "both classes registered under mesence");
  const DeviceShapeSet *set = device_shape_set("sdd1", SHAPE_REF_MESENCE);
  EXPECT((set->flags & DSS_F_EXPERIMENTAL) && set->source && !strcmp(set->source, "mesence"), "marked experimental, source mesence");
  EXPECT(!device_shape_find("sdd1", SHAPE_REF_BSNES, QM_SHAPE_DMA) && !device_shape_find("sdd1", SHAPE_REF_FPGA, QM_SHAPE_EVENT), "other models untouched");
  fprintf(stderr, "sdd1 mesence events %016" PRIx64 " dma %016" PRIx64 "\n", m->hash, sdd1_dma_shapes_hash(SHAPE_REF_MESENCE));
  EXPECT(m->hash == PIN_EVENTS_MESENCE, "event hash pin");
  { DmaShape want = *g; want.name = "sdd1.dma"; want.unit_kind = QM_UNIT_DMA_SDD1; want.overrides |= DMA_OV_BYTE_SOURCE | DMA_OV_ARM;
    EXPECT(sdd1_dma_shapes_hash(SHAPE_REF_MESENCE) == dma_shape_set_hash(&want, 1), "DMA hash = hash of the S-CPU mesence general row with the two overrides"); }
  if (fails) return 1;
  printf("sdd1_mesence_test: PASS (%d checks)\n", checks);
  return 0;
}

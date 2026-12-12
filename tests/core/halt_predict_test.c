#define _POSIX_C_SOURCE 200809L
/* Predicted halt lengths (bus-wrapper.md Q1; main's ruling 2026-12-09 on 942c51e1): the S-CPU's access clock (core_scpu_access_clock) adds the
 * halts publication will place before the access, each asked its length placed at its edge before it runs. The check build compares every
 * such prediction with the halt publication then places (same event, same edge, same length: CoreScpu.halts_checked counts the ones confirmed;
 * a difference or a predicted halt that is not placed is a core_fail, counted here) and every clock handed out with the published log.
 *
 * Synthetic program (assembled here), bsnes, fpga, mesence: HDMA channel 1 writes $2122 on every displayed line; the main loop starts a general
 * DMA (ROM to the WRAM port) of a size that changes every pass (1..1023 bytes, so refreshes and HDMA line halts fall inside it at every offset),
 * then polls $4212, $2137, $213C, $4210, $4212 at once (the DMA lands inside the first poll, after its opcode fetch and before its read) and
 * waits a pass-dependent number of loops, so the HDMA line halts and the refreshes also sweep across the polls themselves. Then two 16-bit writes
 * (the math unit, the VRAM address): a write's clock is its cycle's end, and a halt landing at that edge (between the two bytes) comes after it.
 * Values too (spec 4.2: a halt's bus effects come before the accesses after its edge): the first poll is LDX $4305, the DMA's own byte count.
 * The expected value comes from the published log of that instruction (the model's halt rows place the DMA): when the DMA's entries come before
 * its read cycle, X is the count the DMA left (0); otherwise (fpga: an HDMA line halt landing there first moves the DMA to the next instruction)
 * X is the count as written. (behavior, timing) pairs: (bsnes, bsnes), (fpga, fpga), (mesence, mesence). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
#define PIN_EV_CALLS 680, 713, 722                                                     /* bsnes (684 / 0xb0659b3ae8379e73 before dma.native_general end_lands), fpga, mesence */
#define PIN_EV_HASH 0x9abc3a383aa0dca7ull, 0xc1d004fbbc763254ull, 0xa32fdfd30a198f72ull
static int g_fail, g_core_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static void on_fail(const char *m) { if (g_core_fail++ < 4) fprintf(stderr, "  core_fail: %s\n", m); }

typedef struct Asm { uint8_t b[0x200]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }

static void run(const char *model) {
  setenv("SNESRECOMP_EXEC_MODEL", model, 1);
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);                                          /* CLC XCE */
  sta(&a, 0x00, 0x4310); sta(&a, 0x22, 0x4311); sta(&a, 0x00, 0x4312); sta(&a, 0x88, 0x4313); sta(&a, 0x00, 0x4314);   /* HDMA: table $00:8800 */
  sta(&a, 0x02, 0x420c);
  sta(&a, 0x00, 0x4300); sta(&a, 0x80, 0x4301); sta(&a, 0x00, 0x4304);   /* DMA: ROM to $2180 */
  e2(&a, 0x64, 0x10);                                                  /* STZ $10: the pass counter */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e2(&a, 0xe6, 0x10);                                                  /* INC $10 */
  sta(&a, 0x00, 0x2181); sta(&a, 0x20, 0x2182); sta(&a, 0x00, 0x2183);
  e2(&a, 0xa5, 0x10); e2(&a, 0x09, 0x01); e3(&a, 0x8d, 0x4305);        /* DAS = (n | 1) + ((n & 3) << 8) */
  e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x03); e3(&a, 0x8d, 0x4306);
  sta(&a, 0x00, 0x4302); sta(&a, 0x90, 0x4303);                        /* A1T = $9000 */
  sta(&a, 0x01, 0x420b);                                               /* the DMA */
  e3(&a, 0xae, 0x4305); e3(&a, 0xad, 0x2137); e3(&a, 0xad, 0x213c); e3(&a, 0xad, 0x4210); e3(&a, 0xad, 0x4212);   /* the polls (LDX $4305: the DAS) */
  e2(&a, 0xc2, 0x20); e3(&a, 0x8d, 0x4202); e3(&a, 0x8d, 0x2116); e2(&a, 0xe2, 0x20);   /* 16-bit writes (REP #$20, STA $4202, STA $2116, SEP #$20) */
  e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x1f); e1(&a, 0xaa);                /* X = n & 31 */
  e1(&a, 0xca); e2(&a, 0x10, 0xfd);                                    /* DEX BPL */
  e3(&a, 0x4c, loop);
  uint8_t *rom = calloc(0x10000, 1);
  memcpy(rom, a.b, a.n);
  for (unsigned k = 0; k < 2; k++) { rom[0x800 + k * 128] = 0xff; for (unsigned i = 1; i < 128; i++) rom[0x800 + k * 128 + i] = (uint8_t)(i * 3 + k); }   /* $FF: 127 lines, one byte each */
  for (unsigned i = 0; i < 1024; i++) rom[0x1000 + i] = (uint8_t)(i * 7 + 1);
  const ShapeModel *m = shape_model_find(model);
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CorePpu *p = calloc(1, sizeof *p); CoreSched s;
  CHECK(m && core_board_init(b, CART_LOROM, rom, 0x10000, 0));
  CHECK(core_scpu_init(c, &b->bus, m)); CHECK(core_ppu_init(p, m));
  core_sched_init(&s); core_sched_add(&s, &c->part, &c->log); core_sched_add(&s, &p->part, &p->log);
  core_board_attach_scpu(b, c); core_board_attach_ppu(b, p); core_board_attach_sched(b, &s);
  core_scpu_set_pc(c, 0x008000); c->cpu->sp = 0x1ff;
  g_core_fail = 0;
  core_set_fail_handler(on_fail);
  unsigned ldx_after = 0, ldx_before = 0, ldx_bad = 0;
  while (core_log_clock(&c->log) < 1800000 && g_core_fail < 50) {
    const uint8_t das = b->dma[0][5];
    const size_t first = c->log.count;
    core_scpu_step(&s, &s.member[0], c);
    if ((c->last_key & 0xff) != 0xae || ((c->last_key >> 11) & 7) != S65_CLS_INSN) continue;
    int dma_first = 0;   /* a general DMA entry before the read cycle (cycle 3) */
    for (size_t i = first; i < c->log.count; i++) {
      if (c->log.e[i].kind == QM_UNIT_INSN && c->log.e[i].pos >= 3) break;
      if (c->log.e[i].kind == QM_UNIT_DMA_GENERAL) dma_first = 1;
    }
    const uint8_t want = dma_first ? b->dma[0][5] : das;
    if (dma_first) ldx_after++; else ldx_before++;
    if ((uint8_t)c->cpu->x != want && ldx_bad++ < 3) fprintf(stderr, "  [%s] LDX $4305: read %02x, want %02x\n", model, (uint8_t)c->cpu->x, want);
  }
  core_set_fail_handler(NULL);
  const uint64_t *k = c->halts_checked;   /* [kind - QM_EVENT_HALT_HDMA]: HDMA, refresh, DMA */
  const unsigned pass = b->wram[0x10];
  printf("  [%s] LDX $4305: %u read after the DMA (0), %u before it (the count written), %u wrong\n", model, ldx_after, ldx_before, ldx_bad);
  CHECK(ldx_bad == 0 && ldx_after >= 20);
  if (g_core_fail || k[2] < 100 || k[0] < 20 || k[1] < 20)
    fprintf(stderr, "  [%s] %d core failures; predictions confirmed: DMA %llu, HDMA %llu, refresh %llu; pass %u\n", model, g_core_fail,
            (unsigned long long)k[2], (unsigned long long)k[0], (unsigned long long)k[1], pass);
  else printf("  [%s] predictions confirmed: DMA %llu, HDMA %llu, refresh %llu (%u passes)\n", model, (unsigned long long)k[2], (unsigned long long)k[0], (unsigned long long)k[1], pass);
  CHECK(g_core_fail == 0);
  CHECK(k[2] >= 100 && k[0] >= 20 && k[1] >= 20);
  /* the board's snapshot (its dry hook) is taken only by a prediction that takes an event, once; the clocks those predictions hand out are
   * pinned. The predictions are the access clock's walks and core_scpu_effects_slow's (spec 4.2: its walk at the access's cycle start takes the
   * halts first and publishes the ones with bus effects as a prefix), so most events are taken by the effects walk (measured 2026-12-09 at the
   * feat/live-window merge: access clock 65/48/49, effects 670/645/641 with an event; the pins before fix/halt-effects counted the access clock's
   * walks alone, 432/420/410). */
  const unsigned mi = !strcmp(model, "bsnes") ? 0 : !strcmp(model, "fpga") ? 1 : 2;
  static const uint64_t pin_calls[3] = { PIN_EV_CALLS }, pin_hash[3] = { PIN_EV_HASH };
  printf("  [%s] predictions: %llu without an event (%llu snapshots), %llu with (%llu snapshots), clocks hash %016llx\n", model, (unsigned long long)c->dry_calls[0],
         (unsigned long long)c->dry_snaps[0], (unsigned long long)c->dry_calls[1], (unsigned long long)c->dry_snaps[1], (unsigned long long)c->dry_event_hash);
  CHECK(c->dry_calls[0] > 0 && c->dry_snaps[0] == 0);
  CHECK(c->dry_calls[1] > 0 && c->dry_snaps[1] == c->dry_calls[1]);
  CHECK(c->dry_calls[1] == pin_calls[mi] && c->dry_event_hash == pin_hash[mi]);
  core_scpu_free(c); core_ppu_free(p); core_board_free(b); free(c); free(p); free(b); free(rom);
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) run(models[i]);
  if (g_fail) { fprintf(stderr, "core halt prediction: %d failures\n", g_fail); return 1; }
  printf("core halt prediction: ok\n");
  return 0;
}

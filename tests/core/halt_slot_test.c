#define _POSIX_C_SOURCE 200809L
/* A halt the access clock predicts is the halt publication places, whichever of the board's event objects carries it (bus-wrapper.md Q1, the check
 * build's prediction compare in core_scpu.c).
 *
 * The board keeps a pool of four refresh events and plans each line's refresh into the first slot not pending. The access clock's
 * walk applies a general DMA dry (no bus effects); publication applies it for real, and a DMA to a PPU port catches the PPU up on its writes, so
 * the PPU's line hook plans the lines the DMA spans in another order than the dry walk did, and a line's refresh can sit in another slot. The
 * refresh after the DMA (landing in the instruction after STA $420B, before its later accesses) is then the same halt (kind, due, edge, length)
 * in another object. The compare identifies a halt by what it is, not by the object.
 *
 * Synthetic program (assembled here): a JSR to a routine that starts a general DMA (ROM to CGDATA $2122, 1..255 bytes, a size that changes every
 * pass) and returns with RTS (its opcode fetch, then the DMA, then two idles and the two stack reads: the refresh after the DMA lands before the
 * reads), then a pass-dependent delay loop, so the refresh sweeps across the DMA's end. (behavior, timing) pairs: (bsnes, bsnes), (fpga, fpga),
 * (mesence, mesence): SNESRECOMP_EXEC_MODEL selects interp816's variant, the model passed selects the tables. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail, g_core_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static const CoreScpu *g_c;
static void on_fail(const char *m) {
  if (g_core_fail++ < 4) fprintf(stderr, "  core_fail: %s (clock %llu pc %06x)\n", m, (unsigned long long)core_log_clock(&g_c->log), g_c->last_pc24);
}

typedef struct Asm { uint8_t b[0x200]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }

static void run(const char *model) {
  setenv("SNESRECOMP_EXEC_MODEL", model, 1);
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);                                          /* CLC XCE (native, 8-bit A and X) */
  sta(&a, 0x00, 0x4300); sta(&a, 0x22, 0x4301); sta(&a, 0x00, 0x4304);   /* channel 0: A to B, $2122 (CGDATA), bank $00 */
  e2(&a, 0x64, 0x10);                                                  /* STZ $10: the pass */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e2(&a, 0xe6, 0x10);                                                  /* INC $10 */
  const unsigned jsr = a.n; e3(&a, 0x20, 0);                           /* JSR dma (patched below) */
  e2(&a, 0xa5, 0x10); e1(&a, 0x4a); e1(&a, 0x4a); e1(&a, 0x4a); e1(&a, 0xaa);   /* X = n >> 3 */
  e1(&a, 0xca); e2(&a, 0x10, 0xfd);                                    /* DEX BPL */
  e3(&a, 0x4c, loop);
  const uint16_t sub = (uint16_t)(0x8000 + a.n);
  a.b[jsr + 1] = (uint8_t)sub; a.b[jsr + 2] = (uint8_t)(sub >> 8);
  e2(&a, 0xa5, 0x10); e2(&a, 0x09, 0x01); e3(&a, 0x8d, 0x4305); e3(&a, 0x9c, 0x4306);   /* DAS = n | 1 */
  sta(&a, 0x00, 0x4302); sta(&a, 0x90, 0x4303);                        /* A1T = $9000 */
  sta(&a, 0x01, 0x420b);                                               /* the DMA */
  e1(&a, 0x60);                                                        /* RTS: the DMA lands after its opcode fetch */
  uint8_t *rom = calloc(0x10000, 1);
  memcpy(rom, a.b, a.n);
  for (unsigned i = 0; i < 0x100; i++) rom[0x1000 + i] = (uint8_t)(i * 7 + 1);
  const ShapeModel *m = shape_model_find(model);
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CorePpu *p = calloc(1, sizeof *p); CoreSched s;
  g_c = c;
  CHECK(m && core_board_init(b, CART_LOROM, rom, 0x10000, 0));
  CHECK(core_scpu_init(c, &b->bus, m)); CHECK(core_ppu_init(p, m));
  core_sched_init(&s); core_sched_add(&s, &c->part, &c->log); core_sched_add(&s, &p->part, &p->log);
  core_board_attach_scpu(b, c); core_board_attach_ppu(b, p); core_board_attach_sched(b, &s);
  core_scpu_set_pc(c, 0x008000); c->cpu->sp = 0x1ff;
  g_core_fail = 0;
  core_set_fail_handler(on_fail);
  while (core_log_clock(&c->log) < 40000000 && g_core_fail < 50) core_scpu_step(&s, &s.member[0], c);
  core_set_fail_handler(NULL);
  const uint64_t *k = c->halts_checked;   /* [kind - QM_EVENT_HALT_HDMA]: HDMA, refresh, DMA */
  printf("  [%s] %d core failures; predictions confirmed: DMA %llu, refresh %llu\n", model, g_core_fail, (unsigned long long)k[2], (unsigned long long)k[1]);
  CHECK(g_core_fail == 0);
  CHECK(k[2] >= 1000 && k[1] >= 100);
  core_scpu_free(c); core_ppu_free(p); core_board_free(b); free(c); free(p); free(b); free(rom);
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) run(models[i]);
  if (g_fail) { fprintf(stderr, "core halt slot: %d failures\n", g_fail); return 1; }
  printf("core halt slot: ok\n");
  return 0;
}

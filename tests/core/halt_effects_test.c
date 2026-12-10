#define _POSIX_C_SOURCE 200809L
/* A halt's bus effects come before the accesses after its edge (spec I4: a halt takes effect at its edge and cuts the instruction running there).
 * A general DMA started by a write is seen at the write's end and takes the bus inside the next instruction, after its opcode fetch (bsnes, fpga;
 * halt_predict_test checks the clocks). That instruction's reads then come after the DMA and must see what it did: its channel registers (DAS
 * counted down to 0, A1T advanced) and the WRAM it wrote. A wait for the end of a DMA written as `STA $420B / LDX $4305 / BNE` (re-trigger while
 * DAS is not 0) relies on it: a stale DAS starts a second DMA of 64 KiB.
 *
 * Synthetic program (assembled here), plain board, bsnes, fpga, mesence: each pass runs three DMAs (ROM to the WRAM port, 32..39 bytes), and the
 * instruction right after each STA $420B reads $4305 (must be 0), WRAM $7E:2000 (the second DMA's first byte, which differs from the first
 * DMA's), and $4302 (A1T low after the third DMA). A wrong value counts in WRAM $60/$61/$62.
 *
 * HDMA: channel 1 writes M7B ($211C) on every line, a new value each line (M7A = $0101, so MPYL and MPYM both read it back); the loop is a 16-bit
 * LDA $2134 (two reads, MPYL then MPYM). The expected value of each read comes from the published log of its own instruction (the model's halt rows
 * place the HDMA line halt): a read whose cycle comes after the halt's entries sees the line's new value, a read before them the old one; a halt
 * between the two reads gives the old low byte and the new high byte. (behavior, timing) pairs: (bsnes, bsnes), (fpga, fpga), (mesence, mesence):
 * SNESRECOMP_EXEC_MODEL selects interp816's variant, the model passed selects the tables. */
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
static void on_fail(const char *m) { if (g_core_fail++ < 4) fprintf(stderr, "  core_fail: %s\n", m); }

typedef struct Asm { uint8_t b[0x200]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }
/* a DMA of DAS = $20 + (pass & 7) bytes from $00:src to WRAM $7E:2000 */
static void dma(Asm *a, uint16_t src) {
  sta(a, 0x00, 0x2181); sta(a, 0x20, 0x2182); sta(a, 0x00, 0x2183);
  e2(a, 0xa5, 0x10); e2(a, 0x29, 0x07); e1(a, 0x18); e2(a, 0x69, 0x20); e3(a, 0x8d, 0x4305); e3(a, 0x9c, 0x4306);
  sta(a, (uint8_t)src, 0x4302); sta(a, (uint8_t)(src >> 8), 0x4303);
  sta(a, 0x01, 0x420b);
}
static void count_unless_equal(Asm *a, uint8_t cmp, uint8_t counter) { e2(a, 0xc9, cmp); e2(a, 0xf0, 2); e2(a, 0xe6, counter); }   /* CMP #; BEQ +2; INC dp */
static void count_unless_dp(Asm *a, uint8_t dp, uint8_t counter) { e2(a, 0xc5, dp); e2(a, 0xf0, 2); e2(a, 0xe6, counter); }          /* CMP dp; BEQ +2; INC dp */

static void run(const char *model) {
  setenv("SNESRECOMP_EXEC_MODEL", model, 1);
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);                                          /* CLC XCE (native, 8-bit A and X) */
  sta(&a, 0x00, 0x4300); sta(&a, 0x80, 0x4301); sta(&a, 0x00, 0x4304);   /* channel 0: A to B, $2180, bank $00 */
  e2(&a, 0x64, 0x10); e2(&a, 0x64, 0x60); e2(&a, 0x64, 0x61); e2(&a, 0x64, 0x62);
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e2(&a, 0xe6, 0x10);                                                  /* INC $10: the pass */
  dma(&a, 0x9000);
  e3(&a, 0xad, 0x4305); count_unless_equal(&a, 0x00, 0x60);            /* LDA $4305: DAS counted down to 0 */
  dma(&a, 0x9100);
  e1(&a, 0xaf); e1(&a, 0x00); e1(&a, 0x20); e1(&a, 0x7e); count_unless_equal(&a, 0x5a, 0x61);   /* LDA $7E2000: the second DMA's first byte */
  e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x07); e1(&a, 0x18); e2(&a, 0x69, 0x20); e2(&a, 0x85, 0x63);   /* $63 = the DAS: A1T low after the DMA */
  dma(&a, 0x9000);
  e3(&a, 0xad, 0x4302); count_unless_dp(&a, 0x63, 0x62);              /* LDA $4302: $00 + DAS */
  e3(&a, 0x4c, loop);
  uint8_t *rom = calloc(0x10000, 1);
  memcpy(rom, a.b, a.n);
  for (unsigned i = 0; i < 0x100; i++) rom[0x1000 + i] = (uint8_t)(i * 7 + 1);   /* the first DMA's bytes: $01 first */
  for (unsigned i = 0; i < 0x100; i++) rom[0x1100 + i] = (uint8_t)(0x5a + i);    /* the second's: $5A first */
  const ShapeModel *m = shape_model_find(model);
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CorePpu *p = calloc(1, sizeof *p); CoreSched s;
  CHECK(m && core_board_init(b, CART_LOROM, rom, 0x10000, 0));
  CHECK(core_scpu_init(c, &b->bus, m)); CHECK(core_ppu_init(p, m));
  core_sched_init(&s); core_sched_add(&s, &c->part, &c->log); core_sched_add(&s, &p->part, &p->log);
  core_board_attach_scpu(b, c); core_board_attach_ppu(b, p); core_board_attach_sched(b, &s);
  core_scpu_set_pc(c, 0x008000); c->cpu->sp = 0x1ff;
  g_core_fail = 0;
  core_set_fail_handler(on_fail);
  while (core_log_clock(&c->log) < 1200000 && g_core_fail < 50) core_scpu_step(&s, &s.member[0], c);
  core_set_fail_handler(NULL);
  const unsigned pass = b->wram[0x10], bad_das = b->wram[0x60], bad_wram = b->wram[0x61], bad_a1t = b->wram[0x62];
  printf("  [%s] %u passes; reads that missed the DMA before them: DAS %u, WRAM %u, A1T %u; %d core failures\n", model, pass, bad_das, bad_wram, bad_a1t, g_core_fail);
  CHECK(g_core_fail == 0);
  CHECK(pass >= 20);
  CHECK(bad_das == 0); CHECK(bad_wram == 0); CHECK(bad_a1t == 0);
  core_scpu_free(c); core_ppu_free(p); core_board_free(b); free(c); free(p); free(b); free(rom);
}

static void run_hdma(const char *model) {
  setenv("SNESRECOMP_EXEC_MODEL", model, 1);
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);                                          /* CLC XCE */
  sta(&a, 0x01, 0x211b); sta(&a, 0x01, 0x211b);                        /* M7A = $0101 */
  sta(&a, 0x00, 0x4310); sta(&a, 0x1c, 0x4311); sta(&a, 0x00, 0x4312); sta(&a, 0x88, 0x4313); sta(&a, 0x00, 0x4314);   /* HDMA: table $00:8800 to $211C */
  sta(&a, 0x02, 0x420c);
  e2(&a, 0xc2, 0x20);                                                  /* REP #$20 */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x2134); e2(&a, 0x80, 0xfb);                            /* LDA $2134 (16-bit); BRA loop */
  (void)loop;
  uint8_t *rom = calloc(0x10000, 1);
  memcpy(rom, a.b, a.n);
  for (unsigned k = 0; k < 2; k++) { rom[0x800 + k * 128] = 0xff; for (unsigned i = 1; i < 128; i++) rom[0x800 + k * 128 + i] = (uint8_t)((i * 5 + k * 3) & 0x7f); }   /* 127 lines each, positive values, consecutive ones differ */
  const ShapeModel *m = shape_model_find(model);
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CorePpu *p = calloc(1, sizeof *p); CoreSched s;
  CHECK(m && core_board_init(b, CART_LOROM, rom, 0x10000, 0));
  CHECK(core_scpu_init(c, &b->bus, m)); CHECK(core_ppu_init(p, m));
  core_sched_init(&s); core_sched_add(&s, &c->part, &c->log); core_sched_add(&s, &p->part, &p->log);
  core_board_attach_scpu(b, c); core_board_attach_ppu(b, p); core_board_attach_sched(b, &s);
  core_scpu_set_pc(c, 0x008000); c->cpu->sp = 0x1ff;
  g_core_fail = 0;
  core_set_fail_handler(on_fail);
  unsigned n_before = 0, n_between = 0, n_after = 0, bad = 0;
  while (core_log_clock(&c->log) < 1800000 && g_core_fail < 50) {
    const uint8_t old = (uint8_t)(p->ppu->m7matrix[1] >> 8);
    const size_t first = c->log.count;
    core_scpu_step(&s, &s.member[0], c);
    if ((c->last_key & 0xff) != 0xad || ((c->last_key >> 11) & 7) != S65_CLS_INSN || c->cpu->mf) continue;
    const uint8_t now = (uint8_t)(p->ppu->m7matrix[1] >> 8);
    /* where the HDMA entries sit among the instruction's cycles: before read cycle 3 (MPYL), before cycle 4 (MPYM), or neither */
    int hdma_at = -1; unsigned seen_pos = 0;
    for (size_t i = first; i < c->log.count; i++) {
      const QmEntry *e = &c->log.e[i];
      if (e->kind == QM_UNIT_INSN) { if (e->pos > seen_pos) seen_pos = e->pos; }
      else if (e->kind == QM_UNIT_DMA_HDMA && hdma_at < 0) hdma_at = (int)seen_pos + 1;   /* the first cycle after it (a cut cycle's second piece has the same pos) */
    }
    if (hdma_at >= 0 && now == old) continue;   /* the line's value equals the previous one (the table wraps): nothing to tell apart */
    const uint8_t lo = (uint8_t)c->cpu->a, hi = (uint8_t)(c->cpu->a >> 8);
    const uint8_t want_lo = hdma_at >= 0 && hdma_at <= 3 ? now : old, want_hi = hdma_at >= 0 && hdma_at <= 4 ? now : old;
    if (hdma_at < 0) n_after++; else if (hdma_at <= 3) n_before++; else if (hdma_at == 4) n_between++; else n_after++;
    if (lo != want_lo || hi != want_hi) { if (bad++ < 3) fprintf(stderr, "  [%s] LDA $2134: read %02x%02x, want %02x%02x (HDMA before cycle %d)\n", model, hi, lo, want_hi, want_lo, hdma_at); }
  }
  core_set_fail_handler(NULL);
  printf("  [%s] HDMA: reads after the halt %u, halt between the two reads %u, no halt before them %u; wrong values %u; %d core failures\n", model, n_before, n_between, n_after, bad, g_core_fail);
  CHECK(g_core_fail == 0);
  CHECK(n_before >= 20 && n_between >= 20 && n_after >= 100);
  CHECK(bad == 0);
  core_scpu_free(c); core_ppu_free(p); core_board_free(b); free(c); free(p); free(b); free(rom);
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) { run(models[i]); run_hdma(models[i]); }
  if (g_fail) { fprintf(stderr, "core halt effects: %d failures\n", g_fail); return 1; }
  printf("core halt effects: ok\n");
  return 0;
}

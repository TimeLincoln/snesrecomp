#define _POSIX_C_SOURCE 200809L
/* The VRAM data-port gate in the new core, in both tiers (spec: the board supplies the beam; the execution model's rule). While the PPU displays (display on, the
 * beam on a visible line: line < vdisp, line 0 included) a write to $2118 is dropped and the address still advances; in V-blank and in forced blank it lands. The
 * execution model's ppu_hdma_vram_block (ShapeScpuPoints) says whether an HDMA write is dropped as a CPU write is (1) or exempt (0). The value and the points
 * (the first V-blank line, the line rows) are read from the execution model here; the test fixes none of them. bsnes_exec_test.c vramblk checks the leaf's rule with the beam
 * and the HDMA tag supplied by the test; this one runs a synthetic ROM (assembled here, no game data) through core_run_rom, where the board has to supply both:
 * interpreted, compiled with every member published as an instruction, and compiled with blocks merged, under every (execution, cost) pair (the axis switches),
 * the three runs equal. Eight phases (k & 7), each frame writing eight values $41.. to VRAM words 0..7 of its own region (word $100 * phase) and the next V-blank
 * reading them back (WRAM $1000 + 8 * phase):
 *   bit 0   forced blank ($2100 = $80) for the frame, else the display on ($0f)
 *   bit 1   the writer: 0 HDMA (channel 1, mode 0, B $18, one byte per line from line 0), 1 the CPU
 *   bit 2   the CPU's write at the first V-blank line (display state as bit 0) instead of line 0 of the frame (bits 1 = 1 only)
 * Wanted: a word lands unless the display is on and the writer is on a visible line, the HDMA's exempt only where the model says (ppu_hdma_vram_block 0). */
#define RUN_COMPILED_TEST_PARTS_ONLY
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#include "run_compiled_test.c"
#pragma GCC diagnostic pop
#include "shapes/scpu_timing.h"
#include "shapes/halt_shapes.h"

static void put8(Asm *a) { for (unsigned i = 0; i < 8; i++) sta(a, (uint8_t)(0x41 + i), 0x2118); }
static uint8_t *make_vram_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm a = { rom, 0x8000, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb);                            /* SEI CLC XCE */
  e2(&a, 0xc2, 0x30); e3(&a, 0xa2, 0x1fff); e1(&a, 0x9a); e2(&a, 0xe2, 0x30);   /* REP #$30 LDX #$1FFF TXS SEP #$30 */
  e2(&a, 0x64, 0x10);
  sta(&a, 0x00, 0x4310); sta(&a, 0x18, 0x4311); sta(&a, 0x00, 0x4312); sta(&a, 0x88, 0x4313); sta(&a, 0x00, 0x4314);   /* HDMA 1: table $00:8800, mode 0, B $18 */
  sta(&a, 0x80, 0x2100);
  const uint16_t loop = here(&a);
  { const uint16_t w = here(&a); e3(&a, 0xad, 0x4212); br(&a, 0x10, w); }   /* wait for V-blank */
  sta(&a, 0x80, 0x2100); sta(&a, 0x80, 0x2115);
  e2(&a, 0xa5, 0x10); e1(&a, 0x3a); e2(&a, 0x29, 0x07); e2(&a, 0x85, 0x11);   /* $11 = (k - 1) & 7: the phase to read back */
  e3(&a, 0x9c, 0x2116); e2(&a, 0xa5, 0x11); e3(&a, 0x8d, 0x2117);
  e2(&a, 0xa5, 0x11); e1(&a, 0x0a); e1(&a, 0x0a); e1(&a, 0x0a); e1(&a, 0xaa); e2(&a, 0xa0, 0x08);   /* X = $11 * 8, Y = 8 */
  e3(&a, 0xad, 0x2139); e3(&a, 0xad, 0x213a);                          /* the read port's first word is the buffer's stale one: a dummy read */
  { const uint16_t l = here(&a); e3(&a, 0xad, 0x2139); e3(&a, 0x9d, 0x1000); e3(&a, 0xad, 0x213a); e1(&a, 0xe8); e1(&a, 0x88); br(&a, 0xd0, l); }
  e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x07); e2(&a, 0x85, 0x13);          /* $13 = this phase */
  e3(&a, 0x9c, 0x2116); e2(&a, 0xa5, 0x13); e3(&a, 0x8d, 0x2117); sta(&a, 0x00, 0x2115);
  e2(&a, 0xa5, 0x13); e2(&a, 0x29, 0x01); e2(&a, 0xf0, 0x04); e2(&a, 0xa9, 0x80); e2(&a, 0x80, 0x02); e2(&a, 0xa9, 0x0f); e3(&a, 0x8d, 0x2100);   /* INIDISP */
  e2(&a, 0xa5, 0x13); e2(&a, 0x29, 0x02); e2(&a, 0xd0, 0x07); sta(&a, 0x02, 0x420c); e2(&a, 0x80, 0x03); e3(&a, 0x9c, 0x420c);   /* HDMA for the HDMA phases */
  e2(&a, 0xa5, 0x13); e2(&a, 0x29, 0x06); e2(&a, 0xc9, 0x06);          /* the CPU's write in V-blank (phases 6, 7) */
  { const uint16_t skip = here(&a); e2(&a, 0xd0, 0x00); put8(&a); rom[skip - 0x8000 + 1] = (uint8_t)(here(&a) - skip - 2); }
  { const uint16_t w = here(&a); e3(&a, 0xad, 0x4212); br(&a, 0x30, w); }   /* wait for the frame */
  e2(&a, 0xa5, 0x13); e2(&a, 0x29, 0x06); e2(&a, 0xc9, 0x02);          /* the CPU's write on the frame's first line (phases 2, 3) */
  { const uint16_t skip = here(&a); e2(&a, 0xd0, 0x00); put8(&a); rom[skip - 0x8000 + 1] = (uint8_t)(here(&a) - skip - 2); }
  e2(&a, 0xe6, 0x10);
  e3(&a, 0x4c, loop);
  if (a.n > 0x800) { fprintf(stderr, "program too long\n"); exit(2); }
  rom[0x800] = 0xff; for (unsigned i = 0; i < 127; i++) rom[0x801 + i] = (uint8_t)(0x41 + i); rom[0x880] = 0x00;   /* the table at $8800 */
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE PPU BEAM VRAM    ", 21);
  h[0x15] = 0x20; h[0x16] = 0x00; h[0x17] = 0x06; h[0x18] = 0x00; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* LoROM, 64 KiB, no SRAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                              /* reset $8000 */
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

static void test_pair(const char *exec, const char *cost, const uint8_t *rom, const CeModule *mod) {
  enum { N = 12 };
  setenv("SNESRECOMP_EXEC_MODEL", exec, 1); setenv("SNESRECOMP_COST_MODEL", cost, 1);
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc), *rm = calloc(1, sizeof *rm);
  CoreRunOpts oi = { .frames = N }, oc = oi, om = oi;
  oc.module = mod; oc.merged = 0; om.module = mod; om.merged = 1;
  CHECK(core_run_rom(rom, ROM_SIZE, &oi, ri) == 1 && ri->ok && ri->compiled_steps == 0);
  CHECK(core_run_rom(rom, ROM_SIZE, &oc, rc) == 1 && rc->ok);
  CHECK(core_run_rom(rom, ROM_SIZE, &om, rm) == 1 && rm->ok);
  if (!ri->ok || !rc->ok || !rm->ok) fprintf(stderr, "  [%s, %s] a run failed: %s / %s / %s\n", exec, cost, ri->fail, rc->fail, rm->fail);
  /* the execution model's value and points */
  const ShapeModel *em = shape_model_find(exec);
  const unsigned hd = shape_model_scpu(em)->ppu_hdma_vram_block;
  unsigned nh = 0; const HaltShape *hs = scpu_halt_shapes(shape_ref_parse(exec, SHAPE_REF_BSNES), &nh);
  const HaltShape *ln = hs ? halt_shape_find(hs, nh, HALT_ROLE_REFRESH) : NULL;
  CHECK(ln != NULL && ln->native.vdisp_normal > 127);   /* the HDMA table's 127 lines, and the CPU's frame-start writes, are on visible lines */
  const CoreRunResult *const rs[3] = { ri, rc, rm };
  const char *const tier[3] = { "interpreted", "compiled", "merged" };
  for (unsigned t = 0; t < 3; t++) {
    unsigned bad = 0;
    for (unsigned p = 0; p < 8; p++) {
      unsigned shown = 0;
      const int blank = p & 1, cpu = (p >> 1) & 1, vbl = cpu && (p >> 2);
      const int landed = blank || vbl || (!cpu && !hd);
      for (unsigned i = 0; i < 8; i++) {
        const uint8_t want = landed ? (uint8_t)(0x41 + i) : 0, got = rs[t]->wram[0x1000 + p * 8 + i];
        if (got != want && (bad++, shown++ < 2))
          fprintf(stderr, "  [%s, %s] %s: phase %u (%s, %s%s) word %u = %02x, want %02x (ppu_hdma_vram_block %u)\n", exec, cost, tier[t], p, cpu ? "CPU" : "HDMA",
                  blank ? "forced blank" : "display on", vbl ? ", V-blank" : "", i, got, want, hd);
      }
    }
    CHECK(bad == 0);
  }
  CHECK(!memcmp(ri->wram, rc->wram, 0x2000) && !memcmp(ri->wram, rm->wram, 0x2000));
  CHECK(rc->frame_hash == ri->frame_hash && rc->wram_hash == ri->wram_hash && rc->ppu_hash == ri->ppu_hash && rc->clock == ri->clock && rc->steps == ri->steps);
  CHECK(rm->frame_hash == ri->frame_hash && rm->wram_hash == ri->wram_hash && rm->ppu_hash == ri->ppu_hash && rm->clock == ri->clock && rm->steps == ri->steps);
  CHECK(rc->compiled_steps * 10 > rc->steps * 9);
  printf("  [%s, %s] ppu_hdma_vram_block %u: eight phases, interpreted = compiled = merged (%llu steps, %llu compiled)\n", exec, cost, hd, (unsigned long long)ri->steps,
         (unsigned long long)rc->compiled_steps);
  free(ri); free(rc); free(rm);
}

int main(void) {
  static const char *const models[] = { "bsnes", "mesence", "fpga" };
  const char *b0 = getenv("SNESRECOMP_EXEC_MODEL"), *t0 = getenv("SNESRECOMP_COST_MODEL");
  char *kb = b0 ? strdup(b0) : NULL, *kt = t0 ? strdup(t0) : NULL;
  uint8_t *rom = make_vram_rom();
  char rom_path[600];
  const CeModule *mod = build_module(rom, rom_path, sizeof rom_path, "build", NULL);
  CHECK(mod != NULL);
  if (mod) for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) test_pair(models[e], models[c], rom, mod);
  if (kb) setenv("SNESRECOMP_EXEC_MODEL", kb, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  if (kt) setenv("SNESRECOMP_COST_MODEL", kt, 1); else unsetenv("SNESRECOMP_COST_MODEL");
  free(kb); free(kt); free(rom);
  if (g_fail) { fprintf(stderr, "ppu beam (compiled): %d failures\n", g_fail); return 1; }
  printf("ppu beam (compiled): ok\n");
  return 0;
}

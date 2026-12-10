#define _POSIX_C_SOURCE 200809L
/* The PPU's read side while it displays, in the new core, in both tiers (the beam hook answers the addresses whose rule the execution model carries). Rules read
 * from the execution model here (ShapeScpuPoints), none fixed by the test:
 *   ppu_access_rule     a $2138 / $213B read with the display on and the beam on a visible line (line 1..vdisp-1, 88 <= H < 1096 for CGRAM): 0 the CPU's address,
 *                       1 bsnes v115's latch (OAM byte 0, CGRAM entry 0), 2 MesenCE's (the PPU's sprite-fetch address; with no layer enabled CGRAM entry 0)
 *   ppu_vram_read_gate  1: the read prefetch ($2116 / $2117 write) and the buffer reload ($2139 / $213A) load 0 while the display is on and V < vdisp, else the VRAM word
 * (raster INIDISP dot: the new core has no raster machine, see handoff/ppu-display-reads.md; nothing to test.) A synthetic ROM (assembled here, no game data) goes through
 * core_run_rom: interpreted, compiled with every member published as an instruction, and compiled with blocks merged, under every (execution, cost) pair, the three runs equal.
 * Eight phases (k & 7), each frame one access sequence: OAM = $55 everywhere but byte 0 = $11 and byte $22 = $AA; CGRAM low bytes $55 but entry 0 = $11, entry 5 = $AA;
 * VRAM word 0 = $A55B; CPU OAM address $11 (byte $22), CGADD 5.
 *   bit 0   forced blank ($2100 = $80) throughout, else the display on
 *   bit 1   the sequence on line 2 of the next frame (0), or at the first V-blank line (1)
 *   bit 2   mode R (0 = W): the VRAM address is written in forced blank and the display turned on before the reads; W: the address is written in the phase's display state
 * The sequence: $2116 / $2117 = 0, (R: $2100 = $0f), OAM address, CGADD, reads $2138 and $213B, then $2139, $213A, $2139 (VMAIN $80: the reload is on the high read).
 * Wanted (WRAM $1000 + 8 * phase: A B C OAM CGRAM): OAM / CGRAM per ppu_access_rule when the display is on on a visible line, else the CPU's ($AA); VRAM A B C: W: all 0
 * when gated, R: A B = the word, C = 0 when gated; gated = ppu_vram_read_gate and display on on a visible line. */
#define RUN_COMPILED_TEST_PARTS_ONLY
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#include "run_compiled_test.c"
#pragma GCC diagnostic pop
#include "shapes/scpu_timing.h"
#include "shapes/halt_shapes.h"

static unsigned fwd(Asm *a, uint8_t op) { e2(a, op, 0); return a->n - 1; }              /* a forward branch; patched by to_here */
static void to_here(Asm *a, unsigned at) { a->b[at] = (uint8_t)(a->n - (at + 1)); }
/* the access sequence (see the header) */
static void seq(Asm *a) {
  sta(a, 0x00, 0x2116); sta(a, 0x00, 0x2117);
  e2(a, 0xa5, 0x13); e2(a, 0x29, 0x05); e2(a, 0xc9, 0x04);                 /* mode R and the display on: turn it on before the reads */
  { const unsigned f = fwd(a, 0xd0); sta(a, 0x0f, 0x2100); to_here(a, f); }
  sta(a, 0x11, 0x2102); sta(a, 0x00, 0x2103); sta(a, 0x05, 0x2121);
  e2(a, 0xa5, 0x13); e1(a, 0x0a); e1(a, 0x0a); e1(a, 0x0a); e1(a, 0xaa);   /* X = phase * 8 */
  e3(a, 0xad, 0x2138); e3(a, 0x9d, 0x1003);
  e3(a, 0xad, 0x213b); e3(a, 0x9d, 0x1004);
  e3(a, 0xad, 0x2139); e3(a, 0x9d, 0x1000);
  e3(a, 0xad, 0x213a); e3(a, 0x9d, 0x1001);
  e3(a, 0xad, 0x2139); e3(a, 0x9d, 0x1002);
}
static void fill256(Asm *a, uint8_t v, uint16_t reg) {                      /* 256 writes of v to reg */
  e2(a, 0xa2, 0x00); { const uint16_t l = here(a); sta(a, v, reg); e1(a, 0xca); br(a, 0xd0, l); }
}
static uint8_t *make_reads_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm a = { rom, 0x8000, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb);                                  /* SEI CLC XCE */
  e2(&a, 0xc2, 0x30); e3(&a, 0xa2, 0x1fff); e1(&a, 0x9a); e2(&a, 0xe2, 0x30);   /* REP #$30 LDX #$1FFF TXS SEP #$30 */
  e2(&a, 0x64, 0x10);
  sta(&a, 0x80, 0x2100);
  sta(&a, 0x00, 0x2102); sta(&a, 0x00, 0x2103);                              /* OAM: $55 everywhere (3 x 256 writes), byte 0 = $11, byte $22 = $AA */
  for (unsigned i = 0; i < 3; i++) fill256(&a, 0x55, 0x2104);
  sta(&a, 0x00, 0x2102); sta(&a, 0x00, 0x2103); sta(&a, 0x11, 0x2104); sta(&a, 0x55, 0x2104);
  sta(&a, 0x11, 0x2102); sta(&a, 0x00, 0x2103); sta(&a, 0xaa, 0x2104); sta(&a, 0x55, 0x2104);
  sta(&a, 0x00, 0x2121); fill256(&a, 0x55, 0x2122); fill256(&a, 0x00, 0x2122);   /* CGRAM: low $55, high 0 (256 low then 256 high writes: entries 0..127 = $0055 / $5500 pairs; only low bytes are read) */
  sta(&a, 0x00, 0x2121); sta(&a, 0x11, 0x2122); sta(&a, 0x00, 0x2122);
  sta(&a, 0x05, 0x2121); sta(&a, 0xaa, 0x2122); sta(&a, 0x00, 0x2122);
  sta(&a, 0x80, 0x2115); sta(&a, 0x00, 0x2116); sta(&a, 0x00, 0x2117); sta(&a, 0x5b, 0x2118); sta(&a, 0xa5, 0x2119);   /* VRAM word 0 = $A55B */
  const uint16_t loop = here(&a);
  { const uint16_t w = here(&a); e3(&a, 0xad, 0x4212); br(&a, 0x10, w); }   /* wait for V-blank */
  e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x07); e2(&a, 0x85, 0x13);               /* $13 = this phase */
  sta(&a, 0x80, 0x2115);
  e2(&a, 0xa5, 0x13); e2(&a, 0x29, 0x05);                                    /* $2100: the display on only for W mode with the display on */
  { const unsigned f = fwd(&a, 0xf0); sta(&a, 0x80, 0x2100); const unsigned g = fwd(&a, 0x80); to_here(&a, f); sta(&a, 0x0f, 0x2100); to_here(&a, g); }
  e2(&a, 0xa5, 0x13); e2(&a, 0x29, 0x02);                                    /* the sequence at the first V-blank line (phases with bit 1) */
  { const unsigned f = fwd(&a, 0xf0); seq(&a); to_here(&a, f); }
  { const uint16_t w = here(&a); e3(&a, 0xad, 0x4212); br(&a, 0x30, w); }   /* wait for the frame */
  for (unsigned l = 0; l < 2; l++) {                                         /* line 0 -> line 2: two H-blanks */
    { const uint16_t w = here(&a); e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x40); br(&a, 0xf0, w); }
    { const uint16_t w = here(&a); e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x40); br(&a, 0xd0, w); }
  }
  e2(&a, 0xa5, 0x13); e2(&a, 0x29, 0x02);
  { const unsigned f = fwd(&a, 0xd0); seq(&a); to_here(&a, f); }             /* the sequence on line 2 (phases without bit 1) */
  e2(&a, 0xe6, 0x10);
  e3(&a, 0x4c, loop);
  if (a.n > 0x800) { fprintf(stderr, "program too long\n"); exit(2); }
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE PPU DISPLAY READS", 21);
  h[0x15] = 0x20; h[0x16] = 0x00; h[0x17] = 0x06; h[0x18] = 0x00; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* LoROM, 64 KiB, no SRAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                                    /* reset $8000 */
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
  const ShapeScpuPoints *x = shape_model_scpu(shape_model_find(exec));
  const unsigned rule = x->ppu_access_rule, gate = x->ppu_vram_read_gate;
  const CoreRunResult *const rs[3] = { ri, rc, rm };
  const char *const tier[3] = { "interpreted", "compiled", "merged" };
  static const char *const nm[5] = { "VRAM A", "VRAM B", "VRAM C", "OAM", "CGRAM" };
  for (unsigned t = 0; t < 3; t++) {
    unsigned bad = 0;
    for (unsigned p = 0; p < 8; p++) {
      const int blank = p & 1, vbl = (p >> 1) & 1, modeR = p >> 2;
      const int live = !blank && !vbl;                                       /* display on, a visible line */
      const int g = gate && live;
      uint8_t want[5];
      want[0] = (uint8_t)(modeR ? 0x5b : (g ? 0x00 : 0x5b));
      want[1] = (uint8_t)(modeR ? 0xa5 : (g ? 0x00 : 0xa5));
      want[2] = g ? 0x00 : 0x5b;
      want[3] = live ? (rule == 1 ? 0x11 : rule == 2 ? 0x55 : 0xaa) : 0xaa;
      want[4] = live ? (rule >= 1 ? 0x11 : 0xaa) : 0xaa;
      unsigned shown = 0;
      for (unsigned i = 0; i < 5; i++) {
        const uint8_t got = rs[t]->wram[0x1000 + p * 8 + i];
        if (got != want[i] && (bad++, shown++ < 2))
          fprintf(stderr, "  [%s, %s] %s: phase %u (%s, %s, mode %c) %s = %02x, want %02x (ppu_access_rule %u, ppu_vram_read_gate %u)\n", exec, cost, tier[t], p,
                  blank ? "forced blank" : "display on", vbl ? "V-blank" : "line 2", modeR ? 'R' : 'W', nm[i], got, want[i], rule, gate);
      }
    }
    CHECK(bad == 0);
  }
  CHECK(!memcmp(ri->wram, rc->wram, 0x2000) && !memcmp(ri->wram, rm->wram, 0x2000));
  CHECK(rc->frame_hash == ri->frame_hash && rc->wram_hash == ri->wram_hash && rc->ppu_hash == ri->ppu_hash && rc->clock == ri->clock && rc->steps == ri->steps);
  CHECK(rm->frame_hash == ri->frame_hash && rm->wram_hash == ri->wram_hash && rm->ppu_hash == ri->ppu_hash && rm->clock == ri->clock && rm->steps == ri->steps);
  CHECK(rc->compiled_steps * 10 > rc->steps * 9);
  printf("  [%s, %s] ppu_access_rule %u, ppu_vram_read_gate %u: eight phases, interpreted = compiled = merged (%llu steps, %llu compiled)\n", exec, cost, rule, gate,
         (unsigned long long)ri->steps, (unsigned long long)rc->compiled_steps);
  free(ri); free(rc); free(rm);
}

int main(void) {
  static const char *const models[] = { "bsnes", "mesence", "fpga" };
  const char *b0 = getenv("SNESRECOMP_EXEC_MODEL"), *t0 = getenv("SNESRECOMP_COST_MODEL");
  char *kb = b0 ? strdup(b0) : NULL, *kt = t0 ? strdup(t0) : NULL;
  uint8_t *rom = make_reads_rom();
  char rom_path[600];
  const CeModule *mod = build_module(rom, rom_path, sizeof rom_path, "build", NULL);
  CHECK(mod != NULL);
  if (mod) for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) test_pair(models[e], models[c], rom, mod);
  if (kb) setenv("SNESRECOMP_EXEC_MODEL", kb, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  if (kt) setenv("SNESRECOMP_COST_MODEL", kt, 1); else unsetenv("SNESRECOMP_COST_MODEL");
  free(kb); free(kt); free(rom);
  if (g_fail) { fprintf(stderr, "ppu display reads (compiled): %d failures\n", g_fail); return 1; }
  printf("ppu display reads (compiled): ok\n");
  return 0;
}

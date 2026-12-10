#define _POSIX_C_SOURCE 200809L
/* A halt's bus effects before the accesses after its edge, in both tiers (spec 4.2, I6; halt_effects_test.c checks the values interpreted).
 * A synthetic ROM (assembled here, no game data) goes through tools/newcore_build.py; core_run_rom runs it interpreted, compiled with every member
 * published as an instruction, and compiled with blocks merged where they can be. The program, in a loop: three general DMAs (ROM to the WRAM
 * port), the instruction right after each STA $420B reading $4305 (the DAS: 0 after the DMA), WRAM $7E:2000 (the second DMA's first byte) and
 * $4302 (A1T advanced by the DAS), a wrong value counted in WRAM $60/$61/$62; then 16-bit LDA $2134 reads while HDMA channel 1 writes M7B on every
 * line (M7A = $0101: MPYL and MPYM read back the line's value), each read stored in a WRAM ring. HDMA is off during the DMAs (under fpga an
 * HDMA line halt landing first moves a DMA past the read: halt_predict_test.c checks that case from the log). Checks, (behavior, timing) = (bsnes, bsnes),
 * (fpga, fpga), (mesence, mesence) (SNESRECOMP_EXEC_MODEL set with the model): no wrong DMA read in any tier; the compiled runs' frame, WRAM (the
 * ring holds every HDMA read's value), PPU and log hashes, clock and step count equal the interpreted run's (per instruction; merged: frame,
 * WRAM, clock, steps). */
#define RUN_COMPILED_TEST_PARTS_ONLY
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"   /* the run test's own checks are not used here: its ROM builder, module build and helpers are */
#include "run_compiled_test.c"
#pragma GCC diagnostic pop

static uint8_t *make_effects_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm a = { rom, 0x8000, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb);                            /* SEI CLC XCE */
  e2(&a, 0xc2, 0x30); e3(&a, 0xa2, 0x1fff); e1(&a, 0x9a); e2(&a, 0xe2, 0x30);   /* REP #$30 LDX #$1FFF TXS SEP #$30 */
  e2(&a, 0x64, 0x10); e2(&a, 0x64, 0x60); e2(&a, 0x64, 0x61); e2(&a, 0x64, 0x62);
  sta(&a, 0x00, 0x4300); sta(&a, 0x80, 0x4301); sta(&a, 0x00, 0x4304); /* channel 0: A to B, $2180, bank $00 */
  sta(&a, 0x01, 0x211b); sta(&a, 0x01, 0x211b);                        /* M7A = $0101 */
  sta(&a, 0x00, 0x4310); sta(&a, 0x1c, 0x4311); sta(&a, 0x00, 0x4312); sta(&a, 0x88, 0x4313); sta(&a, 0x00, 0x4314);   /* HDMA 1: table $00:8800 to $211C */
  sta(&a, 0x02, 0x420c);
  const uint16_t loop = here(&a);
  e2(&a, 0xe6, 0x10);                                                  /* INC $10: the pass */
  e3(&a, 0x9c, 0x420c);                                                /* STZ $420C: no HDMA line halt during the DMAs (fpga: one landing first moves the DMA past the read) */
  for (unsigned d = 0; d < 3; d++) {
    const uint16_t src = d == 1 ? 0x9100 : 0x9000;
    if (d == 2) { e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x07); e1(&a, 0x18); e2(&a, 0x69, 0x20); e2(&a, 0x85, 0x63); }   /* $63 = the DAS: A1T low after the DMA */
    sta(&a, 0x00, 0x2181); sta(&a, 0x20, 0x2182); sta(&a, 0x00, 0x2183);
    e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x07); e1(&a, 0x18); e2(&a, 0x69, 0x20); e3(&a, 0x8d, 0x4305); e3(&a, 0x9c, 0x4306);   /* DAS = $20 + (pass & 7) */
    sta(&a, (uint8_t)src, 0x4302); sta(&a, (uint8_t)(src >> 8), 0x4303);
    sta(&a, 0x01, 0x420b);
    if (d == 0) { e3(&a, 0xad, 0x4305); e2(&a, 0xc9, 0x00); }          /* LDA $4305: 0 */
    else if (d == 1) { e4(&a, 0xaf, 0x7e2000u); e2(&a, 0xc9, 0x5a); }  /* LDA $7E2000: the second DMA's first byte */
    else { e3(&a, 0xad, 0x4302); e2(&a, 0xc5, 0x63); }                 /* LDA $4302: $00 + DAS */
    e2(&a, 0xf0, 0x02); e2(&a, 0xe6, (uint8_t)(0x60 + d));             /* BEQ +2; INC $60+d */
  }
  sta(&a, 0x02, 0x420c);                                               /* HDMA on for the reads */
  e2(&a, 0xc2, 0x20); e2(&a, 0xa2, 0x00);                              /* REP #$20 LDX #0 */
  { const uint16_t r = here(&a); e3(&a, 0xad, 0x2134); e3(&a, 0x9d, 0x1000); e1(&a, 0xe8); e1(&a, 0xe8); br(&a, 0xd0, r); }   /* LDA $2134 STA $1000,X INX INX BNE */
  e2(&a, 0xe2, 0x20);                                                  /* SEP #$20 */
  e3(&a, 0x4c, loop);
  for (unsigned k = 0; k < 2; k++) { rom[0x800 + k * 128] = 0xff; for (unsigned i = 1; i < 128; i++) rom[0x800 + k * 128 + i] = (uint8_t)((i * 5 + k * 3) & 0x7f); }
  for (unsigned i = 0; i < 0x100; i++) { rom[0x1000 + i] = (uint8_t)(i * 7 + 1); rom[0x1100 + i] = (uint8_t)(0x5a + i); }
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE HALT EFFECTS    ", 21);
  h[0x15] = 0x20; h[0x16] = 0x00; h[0x17] = 0x06; h[0x18] = 0x00; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* LoROM, 64 KiB, no SRAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                              /* reset $8000 */
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

static void test_effects(const char *model, const uint8_t *rom, const CeModule *mod) {
  enum { N = 6 };
  setenv("SNESRECOMP_EXEC_MODEL", model, 1);
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc), *rm = calloc(1, sizeof *rm);
  CoreRunOpts oi = { .frames = N, .model = model };
  CoreRunOpts oc = { .frames = N, .model = model }; oc.module = mod; oc.merged = 0;
  CoreRunOpts om = { .frames = N, .model = model }; om.module = mod; om.merged = 1;
  CHECK(core_run_rom(rom, ROM_SIZE, &oi, ri) == 1 && ri->ok && ri->compiled_steps == 0);
  CHECK(core_run_rom(rom, ROM_SIZE, &oc, rc) == 1 && rc->ok);
  CHECK(core_run_rom(rom, ROM_SIZE, &om, rm) == 1 && rm->ok);
  if (!ri->ok || !rc->ok || !rm->ok) fprintf(stderr, "  [%s] a run failed: %s / %s / %s\n", model, ri->fail, rc->fail, rm->fail);
  const CoreRunResult *const rs[3] = { ri, rc, rm };
  static const char *const tier[3] = { "interpreted", "compiled", "merged" };
  for (unsigned k = 0; k < 3; k++) {
    const uint8_t *w = rs[k]->wram;
    printf("  [%s %s] %u passes; reads that missed the DMA before them: DAS %u, WRAM %u, A1T %u\n", model, tier[k], w[0x10], w[0x60], w[0x61], w[0x62]);
    CHECK(w[0x10] >= 20 && w[0x60] == 0 && w[0x61] == 0 && w[0x62] == 0);
  }
  CHECK(rc->compiled_steps * 10 > rc->steps * 9);
  CHECK(rc->frame_hash == ri->frame_hash && rc->wram_hash == ri->wram_hash && rc->ppu_hash == ri->ppu_hash);
  CHECK(rc->log_hash == ri->log_hash && rc->log_entries == ri->log_entries && rc->clock == ri->clock && rc->steps == ri->steps);
  CHECK(rm->frame_hash == ri->frame_hash && rm->wram_hash == ri->wram_hash && rm->clock == ri->clock && rm->steps == ri->steps && rm->blocks > 0);
  printf("  [%s] interpreted = compiled = merged: wram %016llx log %016llx clock %llu (%llu compiled steps, %llu merged blocks)\n", model,
         (unsigned long long)ri->wram_hash, (unsigned long long)ri->log_hash, (unsigned long long)ri->clock, (unsigned long long)rc->compiled_steps,
         (unsigned long long)rm->blocks);
  free(ri); free(rc); free(rm);
}

int main(void) {
  uint8_t *rom = make_effects_rom();
  char rom_path[600];
  const CeModule *mod = build_module(rom, rom_path, sizeof rom_path, "build", NULL);
  CHECK(mod != NULL);
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  if (mod) for (unsigned i = 0; i < 3; i++) test_effects(models[i], rom, mod);
  free(rom);
  if (g_fail) { fprintf(stderr, "core halt effects (compiled): %d failures\n", g_fail); return 1; }
  printf("core halt effects (compiled): ok\n");
  return 0;
}

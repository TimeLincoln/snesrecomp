#define _POSIX_C_SOURCE 200809L
/* The DMA family's rules between requests (D12 cut, D14 join, MD7 shared delay, D16 stale acceptance) in the compiled tiers: dma_cut_join_test.c checks
 * the mechanics interpreted; this test runs one program interpreted, compiled with every member published as an instruction, and compiled with blocks
 * merged, under (behavior, timing) = (bsnes, bsnes), (fpga, fpga), (mesence, mesence), and requires the same frame, WRAM, PPU, log, clock and step count
 * (merged: frame, WRAM, clock, steps). A synthetic ROM (assembled here, no game data) goes through tools/newcore_build.py. The program, in a loop whose
 * delay changes every pass (the pass count & 63), with HDMA channel 1 writing B $FF on every line:
 *   cut    a DMA of channels 1 (the HDMA's channel: cut by its line HDMA) and 2, 64 bytes each; the DAS of both stored in a WRAM ring;
 *   empty  a DMA of channel 1 alone, 2 bytes (the HDMA's cut can leave it no channel); its DAS stored;
 *   stale  STZ $420C, then a DMA of channel 0, then HDMA back on (a request withdrawn after its acceptance).
 * The interpreted run must show cuts (some pass with channel 1's DAS strictly between 0 and 64, and channel 2's always 0): the rules are reached. */
#define RUN_COMPILED_TEST_PARTS_ONLY
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"   /* the run test's own checks are not used here: its ROM builder, module build and helpers are */
#include "run_compiled_test.c"
#pragma GCC diagnostic pop

static void dma_regs(Asm *a, unsigned ch, uint16_t src, uint8_t n) {
  const uint16_t base = (uint16_t)(0x4300 + 0x10 * ch);
  sta(a, (uint8_t)src, (uint16_t)(base + 2)); sta(a, (uint8_t)(src >> 8), (uint16_t)(base + 3)); sta(a, n, (uint16_t)(base + 5)); sta(a, 0x00, (uint16_t)(base + 6));
}
static void delay(Asm *a, uint8_t mask) {   /* X = pass & mask, DEX BPL: (X + 1) passes; the pass's bit 6 adds a NOP */
  e2(a, 0xa5, 0x10); e2(a, 0x29, mask); e1(a, 0xaa);
  { const uint16_t d = here(a); e1(a, 0xca); br(a, 0x10, d); }
  e2(a, 0xa5, 0x10); e2(a, 0x29, 0x40); e2(a, 0xf0, 0x01); e1(a, 0xea);
}
static uint8_t *make_cut_join_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm a = { rom, 0x8000, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb);                            /* SEI CLC XCE */
  e2(&a, 0xc2, 0x30); e3(&a, 0xa2, 0x1fff); e1(&a, 0x9a); e2(&a, 0xe2, 0x30);   /* REP #$30 LDX #$1FFF TXS SEP #$30 */
  e2(&a, 0x64, 0x10);
  for (unsigned ch = 0; ch < 3; ch++) { sta(&a, 0x00, (uint16_t)(0x4300 + 0x10 * ch)); sta(&a, 0xff, (uint16_t)(0x4301 + 0x10 * ch)); sta(&a, 0x00, (uint16_t)(0x4304 + 0x10 * ch)); }
  sta(&a, 0x00, 0x4312); sta(&a, 0x88, 0x4313);                        /* HDMA 1: table $00:8800 to B $FF */
  sta(&a, 0x02, 0x420c);
  const uint16_t loop = here(&a);
  e2(&a, 0xe6, 0x10);                                                  /* INC $10: the pass */
  /* cut */
  dma_regs(&a, 1, 0x9000, 0x40); dma_regs(&a, 2, 0x9100, 0x40);
  delay(&a, 0x3f);
  sta(&a, 0x06, 0x420b);
  e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x7f); e1(&a, 0xaa);               /* X = pass & 127 */
  e3(&a, 0xad, 0x4315); e3(&a, 0x9d, 0x1000); e3(&a, 0xad, 0x4325); e3(&a, 0x9d, 0x1080);
  /* empty */
  dma_regs(&a, 1, 0x9000, 0x02);
  delay(&a, 0x1f);
  sta(&a, 0x02, 0x420b);
  e2(&a, 0xa5, 0x10); e2(&a, 0x29, 0x7f); e1(&a, 0xaa);
  e3(&a, 0xad, 0x4315); e3(&a, 0x9d, 0x1100);
  /* stale */
  dma_regs(&a, 0, 0x9000, 0x04);
  delay(&a, 0x1f);
  e3(&a, 0x9c, 0x420c); sta(&a, 0x01, 0x420b); sta(&a, 0x02, 0x420c);
  sta(&a, 0x00, 0x4312); sta(&a, 0x88, 0x4313);                        /* channel 1's A1T back to the table (the next frame's init reads it) */
  e3(&a, 0x4c, loop);
  if (a.n > 0x800) { fprintf(stderr, "program too long\n"); exit(2); }
  for (unsigned k = 0; k < 2; k++) { rom[0x800 + k * 128] = 0xff; for (unsigned i = 1; i < 128; i++) rom[0x800 + k * 128 + i] = (uint8_t)((i * 5 + k * 3) & 0x7f); }
  for (unsigned i = 0; i < 0x200; i++) rom[0x1000 + i] = (uint8_t)(i * 7 + 1);
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE DMA CUT JOIN    ", 21);
  h[0x15] = 0x20; h[0x16] = 0x00; h[0x17] = 0x06; h[0x18] = 0x00; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* LoROM, 64 KiB, no SRAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                              /* reset $8000 */
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

static void test_cut_join(const char *model, const uint8_t *rom, const CeModule *mod) {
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
  const uint8_t *w = ri->wram;
  unsigned partial = 0, whole = 0, ch2_left = 0, empty_cut = 0;
  for (unsigned i = 0; i < 128; i++) {
    const uint8_t d1 = w[0x1000 + i], d2 = w[0x1080 + i], de = w[0x1100 + i];
    if (d1 > 0 && d1 < 0x40) partial++;
    if (d1 == 0x40) whole++;
    if (d2) ch2_left++;
    if (de) empty_cut++;
  }
  printf("  [%s] pass count %u (mod 256); last 128: channel 1 cut after some bytes %u, before its first %u; channel 2 left bytes %u; the 2-byte DMA cut %u\n",
         model, w[0x10], partial, whole, ch2_left, empty_cut);
  CHECK(ri->ok && partial > 0 && ch2_left == 0);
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
  uint8_t *rom = make_cut_join_rom();
  char rom_path[600];
  const CeModule *mod = build_module(rom, rom_path, sizeof rom_path, "build", NULL);
  CHECK(mod != NULL);
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  if (mod) for (unsigned i = 0; i < 3; i++) test_cut_join(models[i], rom, mod);
  free(rom);
  if (g_fail) { fprintf(stderr, "dma cut/join (compiled): %d failures\n", g_fail); return 1; }
  printf("dma cut/join (compiled): ok\n");
  return 0;
}

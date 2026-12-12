#define _POSIX_C_SOURCE 200809L
/* The runner entry of the new core (bus-wrapper.md step 8; core_run.h): a ROM given at run time boots on the plain board (S-CPU, PPU, APU on
 * its link, interpreted tier) and runs N frames headless; the result is the frame checksum (WRAM, VRAM, CGRAM, OAM at the end), the S-CPU log's
 * hash and its first entries. The ROM is synthetic, assembled here (no game data): a LoROM image with a valid header whose reset code counts
 * V-blanks in WRAM ($4210 polled), sends 32 bytes to CGRAM by DMA and its counter to $2140 every frame. Checks, bsnes, fpga and mesence:
 *   - core_run_rom boots it from the reset vector, reaches N frames without a core_fail, the counter is N, CGRAM holds the DMA's bytes;
 *   - the first S-CPU log entry is the reset code's first opcode fetch at clock 0;
 *   - two runs give the same checksum and log hash; a run of N + 1 frames gives another;
 *   - core_run_main with the ROM in a file (argv) prints the same checksum, frame count and log head; a missing file and a coprocessor header
 *     are refused with a message, not a crash. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "core_run.h"
#include "snes/shape_model.h"
#include "snes/shape65.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Asm { uint8_t b[0x200]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }

enum { ROM_SIZE = 0x10000 };
static uint8_t *make_rom(uint8_t chipset) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb);                            /* SEI CLC XCE */
  e2(&a, 0x64, 0x10);                                                  /* STZ $10 */
  sta(&a, 0x02, 0x4300); sta(&a, 0x22, 0x4301); sta(&a, 0x00, 0x4304); /* DMA: ROM to $2122 (mode 2) */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4210);                                                /* LDA $4210: clear the flag */
  const uint16_t wait = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4210); e2(&a, 0x10, (uint8_t)(wait - (0x8000 + a.n + 2)));   /* until it rises */
  e2(&a, 0xe6, 0x10);                                                  /* INC $10 */
  sta(&a, 0x00, 0x2121); sta(&a, 0x00, 0x4302); sta(&a, 0x90, 0x4303); sta(&a, 0x20, 0x4305); sta(&a, 0x00, 0x4306); sta(&a, 0x01, 0x420b);
  e2(&a, 0xa5, 0x10); e3(&a, 0x8d, 0x2140);
  e3(&a, 0x4c, loop);
  uint8_t *rom = calloc(ROM_SIZE, 1);
  memcpy(rom, a.b, a.n);
  for (unsigned i = 0; i < 32; i++) rom[0x1000 + i] = (uint8_t)(i * 11 + 3);
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE RUN TEST        ", 21);
  h[0x15] = 0x20; h[0x16] = chipset; h[0x17] = 0x06; h[0x18] = 0x00; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* LoROM, 64 KiB, no SRAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                              /* reset vector $8000 */
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

static void test_model(const char *model) {
  uint8_t *rom = make_rom(0x00);
  enum { N = 4 };
  CoreRunOpts o = { .frames = N, .log_head = 8, .model = model };
  CoreRunResult r, r2, r3;
  CHECK(core_run_rom(rom, ROM_SIZE, &o, &r) == 1);
  if (!r.ok) fprintf(stderr, "  [%s] failed: %s\n", model, r.fail);
  CHECK(r.ok && r.frames == N && r.wram[0x10] == N);
  CHECK(r.nhead == 8 && r.head[0].start == 0 && r.head[0].kind == QM_UNIT_INSN);   /* the log starts with the reset entry (reset_entry_test.c checks its cycles and the first fetch) */
  const uint16_t cgmask = shape_model_scpu(shape_model_find(model))->ppu_cgram_15bit ? 0x7fffu : 0xffffu;   /* the execution model's CGRAM width (PPU-38) */
  int cg = 1; for (unsigned i = 0; i < 16; i++) cg &= r.cgram[i] == (uint16_t)((rom[0x1000 + 2 * i] | rom[0x1001 + 2 * i] << 8) & cgmask);
  CHECK(cg);
  CHECK(core_run_rom(rom, ROM_SIZE, &o, &r2) == 1 && r2.frame_hash == r.frame_hash && r2.log_hash == r.log_hash && r2.clock == r.clock);
  o.frames = N + 1;
  CHECK(core_run_rom(rom, ROM_SIZE, &o, &r3) == 1 && r3.ok && r3.frames == N + 1 && r3.frame_hash != r.frame_hash && r3.wram[0x10] == N + 1);
  printf("  [%s] %u frames, clock %llu, %llu steps, frame %016llx, log %016llx\n", model, r.frames, (unsigned long long)r.clock, (unsigned long long)r.steps,
         (unsigned long long)r.frame_hash, (unsigned long long)r.log_hash);
  /* the CLI: the ROM from a file */
  char path[] = "/tmp/core_run_test_XXXXXX";
  const int fd = mkstemp(path);
  CHECK(fd >= 0);
  if (fd >= 0) {
    CHECK(write(fd, rom, ROM_SIZE) == ROM_SIZE); close(fd);
    char out[] = "/tmp/core_run_out_XXXXXX";
    const int ofd = mkstemp(out); close(ofd);
    FILE *f = fopen(out, "w");
    char fr[8]; snprintf(fr, sizeof fr, "%u", N);
    char *argv[] = { "core_run", "--frames", fr, "--log-head", "8", "--model", (char *)model, path, NULL };
    CHECK(core_run_main(8, argv, f) == 0);
    fclose(f);
    char buf[4096] = { 0 }; f = fopen(out, "r"); const size_t n = fread(buf, 1, sizeof buf - 1, f); fclose(f); buf[n] = 0;
    char want[64]; snprintf(want, sizeof want, "frame %016llx", (unsigned long long)r.frame_hash);
    CHECK(strstr(buf, want) != NULL);
    snprintf(want, sizeof want, "frames %u", N); CHECK(strstr(buf, want) != NULL);
    CHECK(strstr(buf, "head 0: 0 ") != NULL);
    unlink(out); unlink(path);
    char *bad[] = { "core_run", "/nonexistent/core_run_rom", NULL };
    f = fopen("/dev/null", "w"); CHECK(core_run_main(2, bad, f) != 0); fclose(f);
  }
  free(rom);
  /* a coprocessor board is not the plain board: refused */
  rom = make_rom(0x03);   /* ROM + coprocessor 0 (DSP) + RAM + battery: no wrapper yet (the SA-1 and Super FX boards have one) */
  rom[0x7fd5] = 0x20;
  CoreRunOpts o2 = { .frames = 1, .log_head = 0, .model = model };
  CHECK(core_run_rom(rom, ROM_SIZE, &o2, &r) == 0 && !r.ok && r.fail[0]);
  free(rom);
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  /* the edge cache in check mode (shape65.h): every unit's cached edges are compared with the fresh ones through all of the above */
  setenv("SNESRECOMP_EDGE_CACHE_CHECK", "1", 1);
  for (unsigned i = 0; i < 3; i++) test_model(models[i]);
  { uint64_t checked, mism; shape65_edge_cache_global_check(&checked, &mism); CHECK(checked > 1000 && mism == 0); }
  if (g_fail) { fprintf(stderr, "core run: %d failures\n", g_fail); return 1; }
  printf("core run: ok\n");
  return 0;
}

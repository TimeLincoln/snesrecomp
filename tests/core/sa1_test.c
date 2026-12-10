#define _POSIX_C_SOURCE 200809L
/* The SA-1 participant of the new core (core_sa1.h): a synthetic SA-1 ROM (assembled here, no game data) boots through the runner entry
 * (core_run_rom) on the SA-1 board under bsnes, fpga and mesence, interpreted tier. The S-CPU and the SA-1 exchange through every path the
 * wrapper carries:
 *   - handshake: the S-CPU sets the SA-1's reset vector ($2203/$2204) and releases it ($2200); the SA-1 answers with message 5 in $2209,
 *     which the S-CPU polls in $2300;
 *   - shared memory: the SA-1 writes I-RAM ($3000) and BW-RAM ($6000); the S-CPU reads both (and the reverse: the S-CPU writes I-RAM $3002,
 *     the SA-1 polls it);
 *   - the arithmetic unit, modes 0 (multiply), 1 (divide), 2 (cumulative sum): results stored by the SA-1 in I-RAM, read by the S-CPU;
 *   - SA-1 DMA, ROM -> I-RAM (16 bytes), and character conversion DMA type 2 (one 8x8 2bpp line of bitmap bytes -> planar, $2240-$224F);
 *   - interrupts both ways: S-CPU -> SA-1 ($2200 bit 7, SA-1 handler counts in I-RAM and clears $220B), SA-1 -> S-CPU ($2209 bit 7 with SIE,
 *     S-CPU handler reads $2300, clears $2202);
 *   - the SA-1 H timer IRQ (HCNT, TMC H enable, CIE bit 6): the SA-1's handler counts in I-RAM, the S-CPU copies the count every frame (mesence
 *     behavior has no SA-1 timer: none);
 *   - bus arbitration: the SA-1 counts in BW-RAM for one frame while the S-CPU polls WRAM, then BW-RAM: the shared case counts less.
 * The S-CPU copies every result to WRAM, which core_run reports. Checks per model: the run reaches N frames without a core_fail, every
 * result is the hardware's, the SA-1 participant ran (its clock reached the S-CPU's) and two runs are equal (frame and log hashes). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_run.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
#include "state_pair.h"

enum { ROM_SIZE = 0x10000, SCPU_ORG = 0x0000, SA1_ORG = 0x0800, SA1_IRQ_ORG = 0x0c00, SCPU_IRQ_ORG = 0x0e00, DMA_SRC = 0x1000, CC_SRC = 0x1100 };
typedef struct Asm { uint8_t *rom; unsigned at; } Asm;
static uint16_t here(const Asm *a) { return (uint16_t)(0x8000 + a->at); }
static void e1(Asm *a, uint8_t x) { a->rom[a->at++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }       /* LDA #v; STA reg */
static void copy(Asm *a, uint16_t from, uint16_t to) { e3(a, 0xad, from); e3(a, 0x8d, to); }  /* LDA from; STA to */
static void bra_to(Asm *a, uint8_t op, uint16_t target) { e2(a, op, (uint8_t)(target - (here(a) + 2))); }

static uint8_t *make_rom(uint16_t poll) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  /* ---- the S-CPU (emulation mode, I set) ---- */
  Asm s = { rom, SCPU_ORG };
  sta(&s, 0x80, 0x2226); sta(&s, 0xff, 0x2229);                       /* S-CPU BW-RAM and I-RAM writes enabled */
  sta(&s, 0x80, 0x2201);                                               /* SIE: the SA-1's IRQ to the S-CPU enabled */
  sta(&s, (uint8_t)(0x8000 + SA1_ORG), 0x2203); sta(&s, (uint8_t)((0x8000 + SA1_ORG) >> 8), 0x2204);           /* CRV */
  sta(&s, (uint8_t)(0x8000 + SA1_IRQ_ORG), 0x2207); sta(&s, (uint8_t)((0x8000 + SA1_IRQ_ORG) >> 8), 0x2208);   /* CIV */
  e3(&s, 0x9c, 0x2200);                                                /* STZ $2200: the SA-1 runs */
  const uint16_t w1 = here(&s);
  e3(&s, 0xad, 0x2300); e2(&s, 0x29, 0x0f); e2(&s, 0xc9, 0x05); bra_to(&s, 0xd0, w1);   /* until message 5 */
  copy(&s, 0x3000, 0x0010); copy(&s, 0x6000, 0x0011);                 /* I-RAM, BW-RAM */
  for (unsigned i = 0; i < 9; i++) copy(&s, (uint16_t)(0x3010 + i), (uint16_t)(0x0020 + i));   /* math results */
  for (unsigned i = 0; i < 16; i++) copy(&s, (uint16_t)(0x3100 + i), (uint16_t)(0x0030 + i));  /* the DMA's bytes */
  for (unsigned i = 0; i < 16; i++) copy(&s, (uint16_t)(0x3200 + i), (uint16_t)(0x0040 + i));  /* the CC2 DMA's bytes */
  sta(&s, 0x80, 0x2200);                                               /* IRQ to the SA-1 */
  const uint16_t w2 = here(&s);
  e3(&s, 0xad, 0x3020); bra_to(&s, 0xf0, w2);                          /* until the SA-1's handler counted it */
  e3(&s, 0x8d, 0x0012);
  sta(&s, 0x01, 0x3002);                                               /* the SA-1 may go on */
  e1(&s, 0x58);                                                        /* CLI */
  const uint16_t w3 = here(&s);
  e3(&s, 0xad, 0x0013); bra_to(&s, 0xf0, w3);                          /* until the SA-1's IRQ was taken */
  /* arbitration: two frames of the S-CPU polling `poll` (BW-RAM: shared with the SA-1's counter loop; WRAM: not) while the SA-1 counts in
   * BW-RAM; the counter is taken at both V-blank rises */
  e3(&s, 0xad, 0x4210);
  const uint16_t v1 = here(&s);
  e3(&s, 0xad, poll); e3(&s, 0xad, 0x4210); bra_to(&s, 0x10, v1);
  copy(&s, 0x6020, 0x0018); copy(&s, 0x6021, 0x0019);
  const uint16_t v2 = here(&s);
  e3(&s, 0xad, poll); e3(&s, 0xad, 0x4210); bra_to(&s, 0x10, v2);
  copy(&s, 0x6020, 0x0016); copy(&s, 0x6021, 0x0017);
  const uint16_t main_loop = here(&s);
  copy(&s, 0x3021, 0x0014);                                            /* the SA-1 timer IRQ count */
  e3(&s, 0x4c, main_loop);
  /* the S-CPU's IRQ handler (emulation vector $FFFE) */
  Asm si = { rom, SCPU_IRQ_ORG };
  e1(&si, 0x48); copy(&si, 0x2300, 0x0015); sta(&si, 0x80, 0x2202); e3(&si, 0xee, 0x0013); e1(&si, 0x68); e1(&si, 0x40);   /* PHA ... INC $13 PLA RTI */

  /* ---- the SA-1 (emulation mode after its reset) ---- */
  Asm a = { rom, SA1_ORG };
  sta(&a, 0x80, 0x2227); sta(&a, 0xff, 0x222a);                       /* SA-1 BW-RAM and I-RAM writes enabled */
  sta(&a, 0xa5, 0x3000); sta(&a, 0x5a, 0x6000);
  /* multiply: $1234 * $0056 */
  e3(&a, 0x9c, 0x2250); sta(&a, 0x34, 0x2251); sta(&a, 0x12, 0x2252); sta(&a, 0x56, 0x2253); e3(&a, 0x9c, 0x2254);
  e1(&a, 0xea); e1(&a, 0xea);   /* NOP NOP: past the unit's latency (mesence 5 SA-1 cycles) whatever the bus phase; the reads test the path, not the latency */
  for (unsigned i = 0; i < 4; i++) copy(&a, (uint16_t)(0x2306 + i), (uint16_t)(0x3010 + i));
  /* divide: 1000 / 7 */
  sta(&a, 0x01, 0x2250); sta(&a, 0xe8, 0x2251); sta(&a, 0x03, 0x2252); sta(&a, 0x07, 0x2253); e3(&a, 0x9c, 0x2254);
  e1(&a, 0xea); e1(&a, 0xea);
  for (unsigned i = 0; i < 4; i++) copy(&a, (uint16_t)(0x2306 + i), (uint16_t)(0x3014 + i));
  /* cumulative sum: 3*4 + 10*10 */
  sta(&a, 0x02, 0x2250);
  sta(&a, 0x03, 0x2251); e3(&a, 0x9c, 0x2252); sta(&a, 0x04, 0x2253); e3(&a, 0x9c, 0x2254);
  sta(&a, 0x0a, 0x2251); e3(&a, 0x9c, 0x2252); sta(&a, 0x0a, 0x2253); e3(&a, 0x9c, 0x2254);
  e1(&a, 0xea); e1(&a, 0xea);
  copy(&a, 0x2306, 0x3018);
  /* DMA ROM ($00:9000) -> I-RAM $0100, 16 bytes; writing DDA's high byte starts it */
  sta(&a, 0x80, 0x2230);
  sta(&a, 0x00, 0x2232); sta(&a, (uint8_t)((0x8000 + DMA_SRC) >> 8), 0x2233); e3(&a, 0x9c, 0x2234);
  sta(&a, 0x10, 0x2238); e3(&a, 0x9c, 0x2239);
  e3(&a, 0x9c, 0x2235); sta(&a, 0x01, 0x2236);
  const uint16_t dw = here(&a);
  e3(&a, 0xad, 0x010f); e2(&a, 0xc9, (uint8_t)(15 * 13 + 7)); bra_to(&a, 0xd0, dw);   /* until the DMA's last byte is in I-RAM */
  /* character conversion type 2: CDMA 2bpp ($2231 = 1), one row of 8 pixels written to $2240-$2247, the planar bytes to I-RAM $0200 */
  sta(&a, 0xa0, 0x2230);                                               /* enable, character conversion, type 2 (bit 4 clear) */
  sta(&a, 0x02, 0x2231);                                               /* 2bpp (CDMA bits 0-1 = 2) */
  e3(&a, 0x9c, 0x2235); sta(&a, 0x02, 0x2236);                         /* destination I-RAM $0200 */
  for (unsigned i = 0; i < 8; i++) copy(&a, (uint16_t)(0x8000 + CC_SRC + i), (uint16_t)(0x2240 + i));
  e3(&a, 0x9c, 0x2230);                                                /* DMA off */
  sta(&a, 0x05, 0x2209);                                               /* message 5 to the S-CPU */
  sta(&a, 0x80, 0x220a); e1(&a, 0x58);                                 /* IRQ from the S-CPU enabled; CLI */
  const uint16_t aw = here(&a);
  e3(&a, 0xad, 0x3002); bra_to(&a, 0xf0, aw);                          /* until the S-CPU says so */
  sta(&a, 0x86, 0x2209);                                               /* IRQ to the S-CPU, message 6 */
  sta(&a, 0x64, 0x2212); e3(&a, 0x9c, 0x2213); sta(&a, 0x01, 0x2210);  /* H timer at HCNT 100 */
  sta(&a, 0xc0, 0x220a); e3(&a, 0x9c, 0x2211);                         /* timer IRQ enabled too; counters reset */
  const uint16_t al = here(&a);
  e3(&a, 0xee, 0x6020); e2(&a, 0xd0, 3); e3(&a, 0xee, 0x6021); bra_to(&a, 0x80, al);   /* count in BW-RAM for ever */
  /* the SA-1's IRQ handler: S-CPU IRQ (CFR bit 7) and timer (bit 6) */
  Asm ai = { rom, SA1_IRQ_ORG };
  e1(&ai, 0x48);
  e3(&ai, 0xad, 0x2301); e2(&ai, 0x29, 0x80); e2(&ai, 0xf0, 8); e3(&ai, 0xee, 0x3020); sta(&ai, 0x80, 0x220b);   /* bit 7: count, clear */
  e3(&ai, 0xad, 0x2301); e2(&ai, 0x29, 0x40); e2(&ai, 0xf0, 8); e3(&ai, 0xee, 0x3021); sta(&ai, 0x40, 0x220b);   /* bit 6: count, clear */
  e1(&ai, 0x68); e1(&ai, 0x40);
  for (unsigned i = 0; i < 16; i++) rom[DMA_SRC + i] = (uint8_t)(i * 13 + 7);
  static const uint8_t px[8] = { 0, 1, 2, 3, 3, 2, 1, 0 };   /* one row of 2bpp pixels, one per bitmap register ($2240-$2247) */
  for (unsigned i = 0; i < 8; i++) rom[CC_SRC + i] = px[i];

  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE SA1 TEST        ", 21);
  h[0x15] = 0x23; h[0x16] = 0x35; h[0x17] = 0x06; h[0x18] = 0x03; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* SA-1, 64 KiB, 8 KiB BW-RAM */
  rom[0x7ffc] = (uint8_t)(0x8000 + SCPU_ORG); rom[0x7ffd] = (uint8_t)((0x8000 + SCPU_ORG) >> 8);
  rom[0x7ffe] = (uint8_t)(0x8000 + SCPU_IRQ_ORG); rom[0x7fff] = (uint8_t)((0x8000 + SCPU_IRQ_ORG) >> 8);
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

static unsigned counted(const uint8_t *w) { return (unsigned)(((w[0x16] | w[0x17] << 8) - (w[0x18] | w[0x19] << 8)) & 0xffff); }
static void test_model(const char *model) {
  uint8_t *rom = make_rom(0x0050);
  enum { N = 6 };
  CoreRunOpts o = { .frames = N, .log_head = 4, .model = model };
  CoreRunResult r, r2;
  CHECK(core_run_rom(rom, ROM_SIZE, &o, &r) == 1);
  if (!r.ok) fprintf(stderr, "  [%s] failed: %s\n", model, r.fail);
  CHECK(r.ok && r.frames == N);
  const uint8_t *w = r.wram;
  CHECK(w[0x10] == 0xa5 && w[0x11] == 0x5a);                                         /* I-RAM and BW-RAM written by the SA-1 */
  CHECK(w[0x20] == 0x78 && w[0x21] == 0x1d && w[0x22] == 0x06 && w[0x23] == 0x00);   /* $1234 * $56 = $061D78 */
  CHECK(w[0x24] == 0x8e && w[0x25] == 0x00 && w[0x26] == 0x06 && w[0x27] == 0x00);   /* 1000 / 7 = 142 remainder 6 */
  CHECK(w[0x28] == 112);                                                             /* 3*4 + 10*10 */
  int dma = 1; for (unsigned i = 0; i < 16; i++) dma &= w[0x30 + i] == rom[DMA_SRC + i];
  CHECK(dma);
  /* CC2 2bpp: row 0 of the character = plane 0 byte, plane 1 byte (pixels 0 1 2 3 3 2 1 0, msb first) */
  CHECK(w[0x40] == 0x5a && w[0x41] == 0x3c);
  CHECK(w[0x12] == 1);                                                               /* the SA-1 took the S-CPU's IRQ once */
  CHECK(w[0x13] >= 1);                                                               /* the S-CPU took the SA-1's IRQ */
  CHECK((w[0x15] & 0x8f) == 0x86);                                                   /* $2300 in the handler: flag and message 6 */
  const int mes = !strcmp(model, "mesence");
  CHECK(mes ? w[0x14] == 0 : w[0x14] > 0);                                           /* the SA-1's H timer IRQ ran (mesence: no SA-1 timer, behavior) */
  CHECK(core_run_rom(rom, ROM_SIZE, &o, &r2) == 1 && r2.ok && r2.frame_hash == r.frame_hash && r2.log_hash == r.log_hash && r2.clock == r.clock);
  /* the same with the S-CPU polling BW-RAM: the SA-1's BW-RAM counter loop waits for the S-CPU's cycles there (the leaf's arbitration over the
   * S-CPU's log as the wrapper feeds it), so it counts less in the frame */
  uint8_t *rom_c = make_rom(0x6010);
  CoreRunResult rc;
  CHECK(core_run_rom(rom_c, ROM_SIZE, &o, &rc) == 1 && rc.ok);
  CHECK(counted(r.wram) > 0 && counted(rc.wram) > 0 && counted(rc.wram) < counted(r.wram));
  printf("  [behavior %s, timing %s] SA-1 BW-RAM counter in one frame: %u (S-CPU on WRAM), %u (S-CPU on BW-RAM)\n", model, model, counted(r.wram), counted(rc.wram));
  free(rom_c);
  printf("  [behavior %s, timing %s] %u frames, clock %llu, frame %016llx, log %016llx, timer irqs %u\n", model, model, r.frames, (unsigned long long)r.clock,
         (unsigned long long)r.frame_hash, (unsigned long long)r.log_hash, w[0x14]);
  free(rom);
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) {
    setenv("SNESRECOMP_EXEC_MODEL", models[i], 1);   /* the pair (behavior, timing) = (model, model): --model sets only timing until fix/model-pair */
    test_model(models[i]);
  }
  /* a state loaded under another pair on the SA-1 board (spec I10, 6.14, §13 Q2): the run switches to the state's pair, the SA-1's behavior variant
   * and lengths included, and equals the run that stayed under it. No behavior switch set: a named model is both axes for every device. */
  unsetenv("SNESRECOMP_EXEC_MODEL");
  {
    uint8_t *rom = make_rom(0x0050);
    state_pair_switch("SA-1 (mesence, mesence) state", "mesence", "mesence", "mesence", "bsnes", NULL, rom, ROM_SIZE, 3, 2, 3);
    state_pair_switch("SA-1 (bsnes, bsnes) state", "bsnes", "bsnes", "bsnes", "fpga", NULL, rom, ROM_SIZE, 2, 3, 2);
    /* the SA-1's behavior follows the named model: mesence has no SA-1 timer IRQ (w[0x14] stays 0), bsnes has */
    CoreRunOpts o = { .frames = 6, .model = "mesence" }; CoreRunResult *r = calloc(1, sizeof *r);
    CHECK(core_run_rom(rom, ROM_SIZE, &o, r) == 1 && r->ok && r->wram[0x14] == 0);
    if (!r->ok) fprintf(stderr, "  [SA-1 named mesence] failed: %s\n", r->fail);
    free(r); free(rom);
  }
  if (g_fail) { fprintf(stderr, "core sa1: %d failures\n", g_fail); return 1; }
  printf("core sa1: ok\n");
  return 0;
}

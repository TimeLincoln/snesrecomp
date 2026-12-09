/* GPU PPU fuzz test (designs/vulkan-ppu.md, pass A): random fields drawn by the software drawer (SnesRasterImageMaterialize, the
 * reference) and by the GPU path (gpu_ppu_draw); the pictures must be equal byte for byte.
 *
 * A field: a random origin PPU (registers, VRAM, CGRAM, OAM, high OAM, field flag) and 224 lines; each line keeps the previous line's
 * registers or changes some of them (scrolls, windows, color math, screens, modes, brightness, forced blank, OBJ settings), and now and
 * then a line starts a new VRAM, CGRAM or OAM image (a mid-field write). Modes are 0 and 1 mostly; a few lines use other modes or mosaic,
 * so the software lines are exercised too. Sprites crowd a band of lines so the 32-sprite and 34-sliver limits are reached.
 * Checks: 0 differing bytes over every line; most lines are drawn on the GPU (the test is not vacuous); drawing a field twice gives the
 * same picture. No Vulkan device at all: the test says so loudly (SKIP line with the reason) and exits 0. Device: the CPU one (lavapipe)
 * when present, else any (SNESRECOMP_GPU_DEVICE overrides). Usage: gpu_ppu_fuzz_test [FIELDS [SEED]]. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gpu_ppu.h"

static uint32_t s_seed;
static uint32_t rnd(void) { s_seed ^= s_seed << 13; s_seed ^= s_seed >> 17; s_seed ^= s_seed << 5; return s_seed; }
static unsigned rn(unsigned n) { return rnd() % n; }
static int chance(unsigned pct) { return rn(100) < pct; }

enum { H = 224, W = 256, MAX_IMG = 64 };
typedef struct Field {
  uint8_t regs[H][PPU_SAVESTATE_REGS_SIZE];
  const uint16_t *vram[H], *cgram[H], *oam[H];
  const uint8_t *high[H];
  uint16_t vimg[MAX_IMG][0x8000], cimg[MAX_IMG][0x100], oimg[MAX_IMG][0x100];
  uint8_t himg[MAX_IMG][0x20];
  unsigned nv, nc, no;
} Field;

static bool read_line(const void *ctx, unsigned y, SnesRasterImageLine *l) {
  const Field *f = ctx;
  if (y >= H) return false;
  l->registers = f->regs[y]; l->palette = f->cgram[y]; l->oam = f->oam[y]; l->high_oam = f->high[y]; l->vram = f->vram[y];
  return true;
}

static uint8_t pick_mode(void) { return chance(94) ? (uint8_t)rn(2) : (uint8_t)(2 + rn(6)); }

/* the register record: a random but plausible state */
static void random_regs(Ppu *p) {
  p->inidisp = (uint8_t)(chance(6) ? 0x80 | rn(16) : rn(16));
  p->obsel = (uint8_t)rnd();
  p->oamaddl = (uint8_t)rnd(); p->oamaddh = (uint8_t)(rnd() & 0x81);
  p->bgmode = (uint8_t)((rnd() & 0xf8) | pick_mode());
  p->mosaic = (uint8_t)(chance(90) ? rnd() & 0x0f : rnd());
  for (int i = 0; i < 4; i++) { p->bgXsc[i] = (uint8_t)rnd(); p->hScroll[i] = (uint16_t)(rnd() & 0x3ff); p->vScroll[i] = (uint16_t)(rnd() & 0x3ff); }
  p->bgTileAdr = (uint16_t)rnd();
  p->m7sel = (uint8_t)rnd(); p->setini = (uint8_t)(rnd() & (chance(80) ? 0x02 : 0xff));
  for (int i = 0; i < 8; i++) p->m7matrix[i] = (int16_t)rnd();
  p->fixedColor = (uint16_t)(rnd() & 0x7fff);
  p->windowsel = chance(30) ? 0 : rnd() & 0xffffff;
  p->window1left = (uint8_t)rnd(); p->window1right = (uint8_t)rnd(); p->window2left = (uint8_t)rnd(); p->window2right = (uint8_t)rnd();
  if (chance(50)) { if (p->window1left > p->window1right) { uint8_t t = p->window1left; p->window1left = p->window1right; p->window1right = t; } }
  p->wbgobjlog = (uint16_t)(rnd() & 0xfff);
  p->screenEnabled[0] = (uint8_t)(chance(90) ? rnd() & 0x1f : rnd()); p->screenEnabled[1] = (uint8_t)(chance(70) ? rnd() & 0x1f : chance(50) ? 0 : rnd());
  p->screenWindowed[0] = (uint8_t)rnd(); p->screenWindowed[1] = (uint8_t)rnd();
  p->cgadsub = (uint8_t)rnd(); p->cgwsel = (uint8_t)rnd();
}

/* one line's change of a few registers */
static void mutate_regs(Ppu *p) {
  const unsigned n = 1 + rn(3);
  for (unsigned k = 0; k < n; k++) switch (rn(16)) {
    case 0: { const int l = (int)rn(4); p->hScroll[l] = (uint16_t)((p->hScroll[l] + rn(9) - 4) & 0x3ff); break; }
    case 1: { const int l = (int)rn(4); p->vScroll[l] = (uint16_t)(rnd() & 0x3ff); break; }
    case 2: p->window1left = (uint8_t)rnd(); p->window1right = (uint8_t)(p->window1left + rn(120)); break;
    case 3: p->window2left = (uint8_t)rnd(); p->window2right = (uint8_t)rnd(); break;
    case 4: p->windowsel = rnd() & 0xffffff; p->wbgobjlog = (uint16_t)(rnd() & 0xfff); break;
    case 5: p->cgadsub = (uint8_t)rnd(); break;
    case 6: p->cgwsel = (uint8_t)rnd(); break;
    case 7: p->fixedColor = (uint16_t)(rnd() & 0x7fff); break;
    case 8: p->inidisp = (uint8_t)(chance(10) ? 0x80 | rn(16) : rn(16)); break;
    case 9: p->screenEnabled[rn(2)] = (uint8_t)rnd(); break;
    case 10: p->screenWindowed[rn(2)] = (uint8_t)rnd(); break;
    case 11: p->bgmode = (uint8_t)((rnd() & 0xf8) | pick_mode()); break;
    case 12: p->obsel = (uint8_t)rnd(); break;
    case 13: p->oamaddl = (uint8_t)rnd(); p->oamaddh = (uint8_t)(rnd() & 0x81); break;
    case 14: p->bgXsc[rn(4)] = (uint8_t)rnd(); p->bgTileAdr = (uint16_t)rnd(); break;
    default: p->mosaic = (uint8_t)(chance(85) ? rnd() & 0x0f : rnd()); break;
  }
}

static void random_vram(uint16_t *v) { for (unsigned i = 0; i < 0x8000; i++) v[i] = (uint16_t)rnd(); if (chance(50)) for (unsigned i = 0; i < 0x8000; i += 1 + rn(8)) v[i] = 0; }
static void random_oam(uint16_t *o, uint8_t *hi) {
  const unsigned band = rn(200);   /* sprites crowd lines band..band+40: range and time over */
  for (unsigned s = 0; s < 128; s++) {
    const unsigned x = rn(300), y = chance(60) ? band + rn(40) : rn(256);
    o[2 * s] = (uint16_t)((x & 0xff) | (y & 0xff) << 8);
    o[2 * s + 1] = (uint16_t)rnd();
  }
  for (unsigned i = 0; i < 0x20; i++) hi[i] = (uint8_t)rnd();
}

static void make_field(Field *f, Ppu *origin) {
  ppu_reset(origin);
  random_regs(origin);
  origin->evenFrame = (bool)rn(2);
  f->nv = f->nc = f->no = 0;
  random_vram(f->vimg[f->nv++]);
  for (unsigned i = 0; i < 0x100; i++) f->cimg[0][i] = (uint16_t)(rnd() & 0x7fff);
  f->nc = 1;
  random_oam(f->oimg[0], f->himg[0]); f->no = 1;
  Ppu *p = calloc(1, sizeof *p);
  *p = *origin;
  for (unsigned y = 0; y < H; y++) {
    if (y && chance(55)) mutate_regs(p);
    if (y && chance(3)) random_regs(p);
    if (y && chance(3) && f->nv < MAX_IMG) {   /* a mid-field VRAM write: a new image */
      memcpy(f->vimg[f->nv], f->vimg[f->nv - 1], sizeof f->vimg[0]);
      for (unsigned k = 0; k < 64; k++) f->vimg[f->nv][rn(0x8000)] = (uint16_t)rnd();
      f->nv++;
    }
    if (y && chance(6) && f->nc < MAX_IMG) { memcpy(f->cimg[f->nc], f->cimg[f->nc - 1], sizeof f->cimg[0]); f->cimg[f->nc][rn(256)] = (uint16_t)(rnd() & 0x7fff); f->nc++; }
    if (y && chance(3) && f->no < MAX_IMG) { random_oam(f->oimg[f->no], f->himg[f->no]); f->no++; }
    memcpy(f->regs[y], p, PPU_SAVESTATE_REGS_SIZE);
    f->vram[y] = f->vimg[f->nv - 1]; f->cgram[y] = f->cimg[f->nc - 1]; f->oam[y] = f->oimg[f->no - 1]; f->high[y] = f->himg[f->no - 1];
  }
  free(p);
  /* the drawer's origin carries the first line's memories (core_video's draw_field) */
  memcpy(origin->vram, f->vram[0], sizeof origin->vram); memcpy(origin->cgram, f->cgram[0], sizeof origin->cgram);
  memcpy(origin->oam, f->oam[0], sizeof origin->oam); memcpy(origin->highOam, f->high[0], sizeof origin->highOam);
  PpuSpriteListsInvalidate(origin);
}

int main(int argc, char **argv) {
  const unsigned fields = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 10) : 40;
  s_seed = argc > 2 ? (uint32_t)strtoul(argv[2], NULL, 10) : 0x5eed1234u;
  if (!s_seed) s_seed = 1;
  char why[256] = "";
  GpuPpu *g = gpu_ppu_create(GPU_PPU_PREFER_CPU, why, sizeof why);
  if (!g) {
    printf("SKIP gpu ppu fuzz: no usable Vulkan device (%s). Nothing was compared. For a CPU-only Vulkan device install Mesa's lavapipe "
           "(Arch/Manjaro: vulkan-swrast; Debian/Ubuntu: mesa-vulkan-drivers).\n", why);
    return 0;
  }
  printf("gpu ppu fuzz: device %s, %u fields, seed %u\n", gpu_ppu_device_name(g), fields, (unsigned)s_seed);
  Field *f = calloc(1, sizeof *f);
  SnesRasterImage *img = calloc(1, sizeof *img);
  Ppu *origin = calloc(1, sizeof *origin);
  uint32_t *sw = calloc(W * H, 4), *gpu = calloc(W * H, 4), *again = calloc(W * H, 4);
  uint64_t lines = 0, bad_lines = 0, bad_bytes = 0;
  int fails = 0, repeat_bad = 0;
  for (unsigned n = 0; n < fields; n++) {
    make_field(f, origin);
    /* the reference: the software drawer, as core_video draws a field */
    memset(sw, 0, W * H * 4);
    SnesRasterImageReset(img);
    img->origin = *origin;
    img->valid = true; img->inspection = true; img->layer_mask = 0xff;
    for (unsigned line = 1; line <= H; line++) SnesRasterImageClaim(img, line);
    const bool was = PpuSetPixelsRequested(true);
    const bool ok = SnesRasterImageMaterializePrefix(img, sw, read_line, f, H);
    PpuSetPixelsRequested(was);
    if (!ok) { fprintf(stderr, "FAIL field %u: the software drawer refused the field\n", n); fails++; continue; }
    if (!gpu_ppu_draw(g, origin, read_line, f, H, NULL, gpu)) { fprintf(stderr, "FAIL field %u: gpu_ppu_draw failed\n", n); fails++; continue; }
    for (unsigned y = 0; y < H; y++) {
      lines++;
      if (!memcmp(sw + y * W, gpu + y * W, W * 4)) continue;
      unsigned first = W, nb = 0;
      for (unsigned x = 0; x < W; x++) if (sw[y * W + x] != gpu[y * W + x]) { nb++; if (first == W) first = x; }
      if (!bad_lines) {
        const Ppu *r = (const Ppu *)(const void *)f->regs[y];
        fprintf(stderr, "first mismatch: field %u line %u x %u: software %06x gpu %06x (%u pixels on the line); mode %u inidisp %02x TM %02x TS %02x "
                "TMW %02x TSW %02x CGWSEL %02x CGADSUB %02x obsel %02x\n", n, y + 1, first, (unsigned)sw[y * W + first], (unsigned)gpu[y * W + first], nb,
                r->bgmode & 7, r->inidisp, r->screenEnabled[0], r->screenEnabled[1], r->screenWindowed[0], r->screenWindowed[1], r->cgwsel, r->cgadsub, r->obsel);
      }
      bad_lines++; bad_bytes += nb * 4u;
    }
    if (n < 3) {   /* the same field again: the same picture */
      if (!gpu_ppu_draw(g, origin, read_line, f, H, NULL, again) || memcmp(again, gpu, W * H * 4)) repeat_bad++;
    }
  }
  GpuPpuStats st; gpu_ppu_stats(g, &st);
  gpu_ppu_print_stats(g, stdout);
  printf("gpu ppu fuzz: %llu lines compared, %llu differ (%llu bytes); repeat mismatches %d\n", (unsigned long long)lines, (unsigned long long)bad_lines,
         (unsigned long long)bad_bytes, repeat_bad);
  if (bad_lines) { fprintf(stderr, "FAIL gpu ppu fuzz: %llu lines differ from the software drawer\n", (unsigned long long)bad_lines); fails++; }
  if (repeat_bad) { fprintf(stderr, "FAIL gpu ppu fuzz: a field drawn twice gave two pictures\n"); fails++; }
  if (st.lines_gpu * 10 < (st.lines_gpu + st.lines_sw) * 7) {
    fprintf(stderr, "FAIL gpu ppu fuzz: only %llu of %llu lines were drawn on the GPU\n", (unsigned long long)st.lines_gpu, (unsigned long long)(st.lines_gpu + st.lines_sw));
    fails++;
  }
  if (lines < 1000) { fprintf(stderr, "FAIL gpu ppu fuzz: too few lines (%llu)\n", (unsigned long long)lines); fails++; }
  gpu_ppu_destroy(g);
  free(f); free(img); free(origin); free(sw); free(gpu); free(again);
  if (fails) return 1;
  printf("gpu ppu fuzz: ok\n");
  return 0;
}

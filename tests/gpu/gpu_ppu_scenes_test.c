/* GPU PPU scenes (designs/vulkan-ppu.md, pass A): fixed scenes after the ones of tests/ppu (ppu_obj_priority_test's OBJ-over-BG grid,
 * ppu_sprite_limit_test's range/time over, color math and windows, brightness), drawn as whole fields by the software drawer
 * (SnesRasterImageMaterialize) and by the GPU path; the pictures must be equal byte for byte and not blank.
 *   1. OBJ priority: modes 0 and 1, each BG layer of the mode, tile priority 0/1, OBJ priority 0-3 (a solid layer of colour 1, sprites over
 *      it), one combination per band of lines (registers per line).
 *   2. Sprite limits: 40 8x8 sprites on lines 10..17 (range over), 18 32x32 sprites crossing lines 60..91 (time over: 72 slivers), with the
 *      OAM priority rotation ($2103 bit 7) per line and an X = -256 sprite; the same with NoSpriteLimits.
 *   3. Color math: BG1 on the main screen, BG2 on the sub screen, OBJ on both; per line a different CGWSEL/CGADSUB (add/subtract, half,
 *      fixed color or sub screen, clip and prevent modes) and window setting (W1/W2, inversion, the four logics, color window).
 *   4. Brightness 0..15 by line bands, big (16x16) tiles on every layer, mode 1 BG3 priority, scrolling per line, forced blank lines.
 * No Vulkan device: SKIP with the reason, exit 0. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gpu_ppu.h"

enum { H = 224, W = 256 };
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Scene { uint8_t regs[H][PPU_SAVESTATE_REGS_SIZE]; Ppu *base; } Scene;
static bool read_line(const void *ctx, unsigned y, SnesRasterImageLine *l) {
  const Scene *s = ctx;
  if (y >= H) return false;
  l->registers = s->regs[y]; l->palette = s->base->cgram; l->oam = s->base->oam; l->high_oam = s->base->highOam; l->vram = s->base->vram;
  return true;
}

typedef void PerLine(Ppu *p, unsigned line);
/* draw `base` as a field (per-line registers from `per`), both ways; returns the mismatching lines */
static unsigned run_scene(GpuPpu *g, const char *name, Ppu *base, PerLine *per, uint32_t render_flags) {
  Scene *s = calloc(1, sizeof *s);
  Ppu *p = calloc(1, sizeof *p), *origin = calloc(1, sizeof *origin);
  SnesRasterImage *img = calloc(1, sizeof *img);
  uint32_t *sw = calloc(W * H, 4), *gp = calloc(W * H, 4);
  base->renderFlags = render_flags;
  PpuSpriteListsInvalidate(base);
  *p = *base;
  s->base = base;
  for (unsigned y = 0; y < H; y++) { memcpy(p, base, PPU_SAVESTATE_REGS_SIZE); if (per) per(p, y + 1); memcpy(s->regs[y], p, PPU_SAVESTATE_REGS_SIZE); }
  *origin = *base;
  SnesRasterImageReset(img);
  img->origin = *origin; img->valid = true; img->inspection = true; img->layer_mask = 0xff;
  for (unsigned line = 1; line <= H; line++) SnesRasterImageClaim(img, line);
  CHECK(SnesRasterImageMaterializePrefix(img, sw, read_line, s, H));
  CHECK(gpu_ppu_draw(g, origin, read_line, s, H, NULL, gp));
  unsigned bad = 0, lit = 0;
  for (unsigned i = 0; i < W * H; i++) lit += sw[i] != 0;
  for (unsigned y = 0; y < H; y++)
    if (memcmp(sw + y * W, gp + y * W, W * 4)) {
      if (!bad) { unsigned x = 0; while (sw[y * W + x] == gp[y * W + x]) x++; fprintf(stderr, "  %s: line %u x %u software %06x gpu %06x\n", name, y + 1, x, (unsigned)sw[y * W + x], (unsigned)gp[y * W + x]); }
      bad++;
    }
  printf("  %s: %u lines differ, %u lit pixels\n", name, bad, lit);
  CHECK(bad == 0);
  CHECK(lit > W * 8);
  free(s); free(p); free(origin); free(img); free(sw); free(gp);
  return bad;
}

static void solid_tiles(Ppu *p) {
  /* characters at word 0x1000 (BG, all layers): tile 1 colour 1 (2bpp and 4bpp), tile 2 colour 3/15 stripes; OBJ tiles at word 0 */
  for (int row = 0; row < 8; row++) {
    p->vram[0x1000 + 8 + row] = 0x00ff;                 /* 2bpp tile 1 */
    p->vram[0x1000 + 16 + row] = 0x00ff;                /* 4bpp tile 1 (planes 0/1 word) */
    p->vram[0x1000 + 32 + row] = 0xf0ff; p->vram[0x1000 + 40 + row] = 0x0f0f;   /* 4bpp tile 2 */
    p->vram[0x1000 + 16 + row + 8] = 0;
    for (int t = 0; t < 64; t++) p->vram[t * 16 + row] = (uint16_t)(0x00ff ^ (t * 0x1111)), p->vram[t * 16 + row + 8] = (uint16_t)(t * 0x0101);
  }
}

static void base_ppu(Ppu *p) {
  ppu_reset(p);
  memset(p->vram, 0, sizeof p->vram);
  p->inidisp = 0x0f;
  p->bgXsc[0] = 0x04; p->bgXsc[1] = 0x08; p->bgXsc[2] = 0x0c; p->bgXsc[3] = 0x10;
  p->bgTileAdr = 0x1111;
  solid_tiles(p);
  for (int i = 0; i < 256; i++) p->cgram[i] = (uint16_t)((i * 0x0421 + 0x1234) & 0x7fff);
  p->cgram[0] = 0x0842;
  for (int i = 0; i < 128; i++) p->oam[i * 2] = 0xf000;
  memset(p->highOam, 0, sizeof p->highOam);
}

/* 1. OBJ priority: band b of 8 lines = (layer, tile priority, obj priority) */
static uint8_t s_mode;
static void obj_prio_line(Ppu *p, unsigned line) {
  const unsigned band = (line / 7) % 32, layers = s_mode == 0 ? 4 : 3;
  const unsigned layer = band % layers, obj_prio = (band / layers) % 4;
  p->bgmode = s_mode | (line > 150 ? 0x08 : 0);
  p->screenEnabled[0] = (uint8_t)(0x10 | (1u << layer));
  p->oamaddh = (uint8_t)(obj_prio << 1);   /* ignored by the drawing; varies the record */
}
static void obj_prio_scene(GpuPpu *g, uint8_t mode) {
  Ppu *p = calloc(1, sizeof *p);
  base_ppu(p);
  s_mode = mode;
  /* each layer's map: tile 1, priority bit on even columns */
  for (int l = 0; l < 4; l++) for (int i = 0; i < 32 * 32; i++) p->vram[(l + 1) * 0x400 + i] = (uint16_t)(1 | ((i & 1) ? 0x2000 : 0) | ((i / 32 % 8) << 10));
  for (int s = 0; s < 64; s++) {   /* sprites over the screen, priority s % 4, palette s % 8 */
    p->oam[s * 2] = (uint16_t)(((s * 29) & 0xff) | (((s * 7) & 0xff) << 8));
    p->oam[s * 2 + 1] = (uint16_t)((s % 64) | (s % 4) << 12 | (s % 8) << 9 | ((s & 16) ? 0x4000 : 0) | ((s & 32) ? 0x8000 : 0));
  }
  p->obsel = 0x02;   /* 8x8 / 16x16, characters at word 0 */
  memset(p->highOam, 0xaa, 8);
  char name[32]; snprintf(name, sizeof name, "obj priority mode %u", mode);
  run_scene(g, name, p, obj_prio_line, 0);
  free(p);
}

/* 2. sprite limits */
static void limits_line(Ppu *p, unsigned line) { p->oamaddl = (uint8_t)(line * 6); p->oamaddh = (line & 32) ? 0x80 : 0; }
static void limits_scene(GpuPpu *g, uint32_t flags, const char *name) {
  Ppu *p = calloc(1, sizeof *p);
  base_ppu(p);
  p->bgmode = 1; p->screenEnabled[0] = 0x11; p->screenEnabled[1] = 0x02;
  for (int i = 0; i < 32 * 32; i++) p->vram[0x400 + i] = (uint16_t)(2 | (i & 7) << 10);
  p->obsel = 0x60;   /* 16x16 / 32x32 */
  for (int s = 0; s < 40; s++) {   /* 40 small sprites on lines 10..17 */
    p->oam[s * 2] = (uint16_t)((s * 6) | (10 - 1) << 8);
    p->oam[s * 2 + 1] = (uint16_t)(s | (s % 8) << 9 | (s % 4) << 12);
  }
  for (int s = 40; s < 58; s++) {   /* 18 large sprites crossing lines 60..91 */
    p->oam[s * 2] = (uint16_t)(((s - 40) * 13) | (60 - 1) << 8);
    p->oam[s * 2 + 1] = (uint16_t)((s - 40) | (s % 8) << 9 | 3 << 12);
    p->highOam[s >> 2] |= (uint8_t)(2u << ((s & 3) * 2));
  }
  p->oam[60 * 2] = (uint16_t)(0x00 | (12 - 1) << 8); p->highOam[60 >> 2] |= (uint8_t)(1u << ((60 & 3) * 2));   /* X = -256 */
  run_scene(g, name, p, limits_line, flags);
  free(p);
}

/* 3. color math and windows */
static void math_line(Ppu *p, unsigned line) {
  const unsigned k = line * 2654435761u >> 7;
  p->cgwsel = (uint8_t)((k & 0xf2) | ((line & 8) ? 2 : 0));
  p->cgadsub = (uint8_t)(k >> 8);
  p->fixedColor = (uint16_t)((line * 0x0843) & 0x7fff);
  p->windowsel = (k >> 3) & 0xffffff;
  p->wbgobjlog = (uint16_t)(k >> 11 & 0xfff);
  p->window1left = (uint8_t)(line); p->window1right = (uint8_t)(line + 60);
  p->window2left = (uint8_t)(200 - line / 2); p->window2right = (uint8_t)(250 - line / 3);
  p->screenWindowed[0] = (uint8_t)(k >> 16); p->screenWindowed[1] = (uint8_t)(k >> 20);
  p->hScroll[0] = (uint16_t)line; p->hScroll[1] = (uint16_t)(3 * line);
}
static void math_scene(GpuPpu *g) {
  Ppu *p = calloc(1, sizeof *p);
  base_ppu(p);
  p->bgmode = 1; p->screenEnabled[0] = 0x11; p->screenEnabled[1] = 0x12;
  for (int i = 0; i < 32 * 32; i++) { p->vram[0x400 + i] = (uint16_t)((i % 3 ? 2 : 0) | (i % 8) << 10); p->vram[0x800 + i] = (uint16_t)(1 | ((i / 5) % 8) << 10); }
  for (int s = 0; s < 48; s++) { p->oam[s * 2] = (uint16_t)(((s * 41) & 0xff) | ((s * 17) & 0xff) << 8); p->oam[s * 2 + 1] = (uint16_t)(s | (s % 8) << 9 | (s % 4) << 12); }
  run_scene(g, "color math and windows", p, math_line, 0);
  free(p);
}

/* 4. brightness, big tiles, BG3 priority, scrolls, forced blank */
static void misc_line(Ppu *p, unsigned line) {
  p->inidisp = (uint8_t)((line % 50 == 7) ? 0x80 : (line / 14) & 15);
  p->bgmode = (uint8_t)((line & 64) ? 0xf1 : (line & 32) ? 0x09 : (line & 16) ? 0x70 : 0x01);
  for (int l = 0; l < 4; l++) { p->hScroll[l] = (uint16_t)((line * (l + 1) * 5) & 0x3ff); p->vScroll[l] = (uint16_t)((line * 3 + l * 100) & 0x3ff); }
  p->bgXsc[0] = (uint8_t)(0x04 | (line & 3));
}
static void misc_scene(GpuPpu *g) {
  Ppu *p = calloc(1, sizeof *p);
  base_ppu(p);
  p->screenEnabled[0] = 0x1f; p->screenEnabled[1] = 0x00;
  for (int l = 0; l < 4; l++) for (int i = 0; i < 0x800; i++) p->vram[(l + 1) * 0x400 + i] = (uint16_t)(((i * (l + 3)) % 5) | ((i & 1) ? 0x2000 : 0) | (i % 8) << 10 | ((i & 4) ? 0x4000 : 0) | ((i & 8) ? 0x8000 : 0));
  for (int s = 0; s < 30; s++) { p->oam[s * 2] = (uint16_t)(((s * 37) & 0xff) | ((s * 31) & 0xff) << 8); p->oam[s * 2 + 1] = (uint16_t)(s | (s % 8) << 9 | (s % 4) << 12); }
  run_scene(g, "brightness, big tiles, BG3 priority, forced blank", p, misc_line, 0);
  free(p);
}

int main(void) {
  char why[256] = "";
  GpuPpu *g = gpu_ppu_create(GPU_PPU_PREFER_CPU, why, sizeof why);
  if (!g) { printf("SKIP gpu ppu scenes: no usable Vulkan device (%s). Nothing was compared.\n", why); return 0; }
  printf("gpu ppu scenes: device %s\n", gpu_ppu_device_name(g));
  obj_prio_scene(g, 0);
  obj_prio_scene(g, 1);
  limits_scene(g, 0, "sprite limits (range/time over)");
  limits_scene(g, kPpuRenderFlags_NoSpriteLimits, "sprite limits off (NoSpriteLimits)");
  math_scene(g);
  misc_scene(g);
  GpuPpuStats st; gpu_ppu_stats(g, &st);
  gpu_ppu_print_stats(g, stdout);
  CHECK(st.lines_sw == 0 && st.lines_gpu == 6 * H && st.lines_blank > 0);
  gpu_ppu_destroy(g);
  if (g_fail) { fprintf(stderr, "gpu ppu scenes: %d failures\n", g_fail); return 1; }
  printf("gpu ppu scenes: ok\n");
  return 0;
}

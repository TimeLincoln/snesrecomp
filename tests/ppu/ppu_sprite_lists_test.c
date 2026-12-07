/* Differential test for the per-line OBJ candidate sets (derived data patched
 * where OAM and the size configuration change). Every check runs the real
 * ppu_evaluateSprites on a copy of the PPU with the sets and on another copy
 * forced to the full 128-entry walk, and compares what the walk is meant to
 * produce: the selected sprites in order, the drawn line, $213E range/time
 * flags and the return value. ROM-free; ppu.c is included to reach its
 * static functions. */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ppu.c"

Snes *g_snes;
int snes_frame_counter;
unsigned char g_snesrecomp_last_hdmaen;

uint16_t WsShadowTile(int layer, int screen_x, uint32_t wrapped_y, uint16_t h_scroll,
                      uint16_t map_word_adr, uint16_t real_tile) {
  (void)layer; (void)screen_x; (void)wrapped_y; (void)h_scroll; (void)map_word_adr;
  return real_tile;
}
bool WsShadowLayerActive(int layer) { (void)layer; return false; }
uint32_t WsShadowWorldX(int layer) { (void)layer; return 0; }
uint32_t WsShadowPresentWorldY(int layer, int screen_x) { (void)layer; (void)screen_x; return 0; }
uint32_t WsShadowScrollY(int layer) { (void)layer; return 0; }
void WsShadowOnVramWrite(uint16_t word_adr, uint16_t value) { (void)word_adr; (void)value; }

enum { kPitch = kPpuXPixels * 4 };

static int g_failed;
static unsigned g_checks;
static uint32_t g_rng = 0x1234567u;

static uint32_t rnd(void) {
  g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5;
  return g_rng;
}

#define CHECK(cond, ...) do { \
    g_checks++; \
    if (!(cond)) { \
      if (g_failed < 20) { fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__); \
                           fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } \
      g_failed++; \
    } } while (0)

static void put_obj(Ppu *ppu, int slot, int raw_x, int y, bool large, uint16_t oam1) {
  int hi = slot >> 2, shift = (slot & 3) * 2;
  ppu->oam[slot * 2] = (uint16_t)((y << 8) | (raw_x & 0xff));
  ppu->oam[slot * 2 + 1] = oam1;
  ppu->highOam[hi] &= (uint8_t)~(3u << shift);
  ppu->highOam[hi] |= (uint8_t)((((raw_x >> 8) & 1) | (large ? 2 : 0)) << shift);
}

static void fresh(Ppu *ppu, uint8_t *pixels, int obsel_mode, int obj_interlace) {
  ppu_reset(ppu);
  PpuBeginDrawing(ppu, pixels, kPitch, kPpuRenderFlags_NewRenderer);
  ppu->inidisp = 0x0f;
  ppu->obsel = (uint8_t)(obsel_mode << 5);
  ppu->setini = (uint8_t)(obj_interlace ? 2 : 0);
  memset(ppu->highOam, 0, sizeof ppu->highOam);
  for (int slot = 0; slot < 128; slot++) ppu->oam[slot * 2] = 0xf000;
  /* tile 0 row 0 solid so selected sprites leave visible pixels */
  for (int row = 0; row < 8; row++) { ppu->vram[row] = 0xffff; ppu->vram[8 + row] = 0; }
  ppu->cgram[1] = 0x7fff;
}

static void random_oam(Ppu *ppu, unsigned crowd) {
  for (int s = 0; s < 128; s++) {
    unsigned r = rnd();
    int y = (r % 5 == 0) ? 248 + (int)((r >> 8) % 8)      /* wraps past 255 */
                         : (int)((r >> 8) % (crowd ? crowd : 240));
    int x = (int)((r >> 16) % 512);
    if (r % 11 == 0) x = 256;                              /* X = -256 */
    put_obj(ppu, s, x, y & 255, (r >> 4) & 1, (uint16_t)(rnd() & 0xf0ff));
  }
}

/* Compare the walk and the sets for one line; the sets keep their state. */
static void compare_line(Ppu *a, int line, const char *what) {
  static Ppu *b;
  if (!b) b = malloc(sizeof *b);
  memcpy(b, a, sizeof *b);
  memset(&a->objBuffer, 0, sizeof a->objBuffer);
  memset(&b->objBuffer, 0, sizeof b->objBuffer);
  a->rangeOver = a->timeOver = b->rangeOver = b->timeOver = false;

  uint8_t first = PPU_objPriority(a) ? (uint8_t)((a->oamaddl & 0xfe) >> 1) : 0;
  uint8_t lc[128], wc[128];
  int ln = ppu_spriteCandidates(a, line, first, lc);
  int wn = ppu_spriteCandidatesWalk(a, line, first, wc);
  CHECK(ln == wn && memcmp(lc, wc, (size_t)ln) == 0,
        "%s: line %d candidate list differs (%d vs %d)", what, line, ln, wn);

  g_ppu_sprite_walk_force = 0;
  bool ra = ppu_evaluateSprites(a, line);
  g_ppu_sprite_walk_force = 1;
  bool rb = ppu_evaluateSprites(b, line);
  g_ppu_sprite_walk_force = 0;
  CHECK(ra == rb, "%s: line %d return differs", what, line);
  CHECK(a->rangeOver == b->rangeOver, "%s: line %d range-over flag %d vs %d", what, line,
        a->rangeOver, b->rangeOver);
  CHECK(a->timeOver == b->timeOver, "%s: line %d time-over flag %d vs %d", what, line,
        a->timeOver, b->timeOver);
  CHECK(memcmp(&a->objBuffer, &b->objBuffer, sizeof a->objBuffer) == 0,
        "%s: line %d drawn sprite line differs", what, line);
}

static void compare_all_lines(Ppu *ppu, const char *what) {
  for (int line = 0; line < 256; line++) compare_line(ppu, line, what);
}

static bool has_slot(Ppu *ppu, int line, uint8_t slot) {
  uint8_t c[128];
  int n = ppu_spriteCandidates(ppu, line, 0, c);
  for (int i = 0; i < n; i++) if (c[i] == slot) return true;
  return false;
}

/* Random and edge OAM, every OBSEL size mode, OBJ interlace, rotation. */
static void test_random(Ppu *ppu, uint8_t *pixels) {
  for (int round = 0; round < 6; round++)
    for (int mode = 0; mode < 8; mode++)
      for (int il = 0; il < 2; il++) {
        fresh(ppu, pixels, mode, il);
        random_oam(ppu, round < 3 ? 40 : 0);   /* crowded lines, then spread */
        for (int rot = 0; rot < 3; rot++) {
          if (rot == 0) { ppu->oamaddh = 0; }
          else { ppu->oamaddh = 0x80; ppu->oamaddl = (uint8_t)(rnd() & 0xfe); }
          compare_all_lines(ppu, "random");
        }
      }
}

/* Hand-built cases: y wrap, X = -256, over 32 sprites, over 34 slivers. */
static void test_edges(Ppu *ppu, uint8_t *pixels) {
  /* y = 250, 64 rows tall (mode 3 large = 64x64): covers 250..255 and 0..57 */
  fresh(ppu, pixels, 5, 0);
  put_obj(ppu, 3, 40, 250, true, 0);
  compare_all_lines(ppu, "y wrap");
  uint8_t c[128];
  CHECK(has_slot(ppu, 57, 3), "wrapped sprite on line 57");
  CHECK(!has_slot(ppu, 58, 3), "wrapped sprite gone on line 58");
  CHECK(has_slot(ppu, 255, 3), "wrapped sprite on line 255");
  CHECK(!has_slot(ppu, 249, 3), "wrapped sprite not above its Y");
  (void)c;

  /* X = -256 counts toward the limit but draws nothing */
  fresh(ppu, pixels, 0, 0);
  for (int s = 0; s < 40; s++) put_obj(ppu, s, s == 5 ? 256 : 6 * s, 20, false, 0);
  compare_all_lines(ppu, "x=-256 over 32");
  ppu_evaluateSprites(ppu, 20);
  CHECK(ppu->rangeOver, "40 sprites set the range-over flag");

  /* priority rotation moves which sprites are dropped */
  for (int rot = 0; rot < 128; rot += 7) {
    ppu->oamaddh = 0x80; ppu->oamaddl = (uint8_t)(rot << 1);
    compare_line(ppu, 20, "rotation");
    compare_line(ppu, 19, "rotation");
  }
  ppu->oamaddh = 0;

  /* more than 34 slivers: 8 sprites of 32 columns = 32+ slivers per 4 */
  for (int mode = 0; mode < 8; mode++) {
    fresh(ppu, pixels, mode, 0);
    for (int s = 0; s < 16; s++) put_obj(ppu, s, 16 * s, 8, true, 0);
    compare_all_lines(ppu, "slivers");
    memset(&ppu->objBuffer, 0, sizeof ppu->objBuffer);
    ppu->timeOver = false;
    ppu_evaluateSprites(ppu, 8);
    if (mode >= 3) CHECK(ppu->timeOver, "mode %d: 16 large sprites exceed 34 slivers", mode);
  }

  /* all 128 sprites on one line, in each interlace state */
  for (int il = 0; il < 2; il++) {
    fresh(ppu, pixels, 1, il);
    for (int s = 0; s < 128; s++) put_obj(ppu, s, (s * 3) & 0xff, 100, s & 1, 0);
    compare_all_lines(ppu, "128 on a line");
  }
}

static bool walk_has(Ppu *ppu, int line, uint8_t slot) {
  uint8_t c[128];
  int n = ppu_spriteCandidatesWalk(ppu, line, 0, c);
  for (int i = 0; i < n; i++) if (c[i] == slot) return true;
  return false;
}

/* Direct pokes: with the guard off they are seen after PpuSpriteListsInvalidate
 * (and not before: the sets are only patched where writes are known); with the
 * guard on an un-invalidated poke is detected. */
static void test_poke_invalidate_and_guard(Ppu *ppu, uint8_t *pixels) {
  const int saved_guard = s_spriteListsGuard;
  s_spriteListsGuard = 0;
  for (int mode = 0; mode < 8; mode += 2) {
    fresh(ppu, pixels, mode, mode & 1);
    random_oam(ppu, 0);
    compare_all_lines(ppu, "poke: before");           /* sets are built */
    put_obj(ppu, 5, 40, 100, false, 0);                /* was elsewhere */
    put_obj(ppu, 6, 400 & 511, 101, true, 0);          /* Y, X high bit and size */
    ppu->highOam[10] ^= 0xaa;                          /* sizes of sprites 40..43 */
    ppu->oam[2 * 41] = (uint16_t)(ppu->oam[2 * 41] + 0x1100);
    ppu->oam[1] = 0x1234;                              /* tile/attr only */
    PpuSpriteListsInvalidate(ppu);
    compare_all_lines(ppu, "poke: invalidated, guard off");
  }
  /* guard off, no invalidate: stale by design (documents the contract) */
  fresh(ppu, pixels, 0, 0);
  put_obj(ppu, 5, 40, 200, false, 0);
  compare_all_lines(ppu, "poke: setup");
  put_obj(ppu, 5, 40, 100, false, 0);
#if !PPU_SPRITE_WALK_LEGACY && !PPU_SPRITE_LISTS_VERIFY
  /* (the legacy walk always sees the poke, and the verify build aborts on a stale set: both are the point of those switches) */
  CHECK(walk_has(ppu, 100, 5) && !has_slot(ppu, 100, 5),
        "guard off: an un-invalidated poke is not seen");
#endif
  PpuSpriteListsInvalidate(ppu);
  CHECK(has_slot(ppu, 100, 5), "guard off: seen after Invalidate");

  /* guard on: the same un-invalidated poke is detected */
  s_spriteListsGuard = 1;
  fresh(ppu, pixels, 0, 0);
  put_obj(ppu, 5, 40, 200, false, 0);
  compare_all_lines(ppu, "guard: setup");
  put_obj(ppu, 5, 40, 100, false, 0);
  CHECK(has_slot(ppu, 100, 5), "guard on: an un-invalidated poke is detected");
  put_obj(ppu, 7, 80, 30, true, 0);
  compare_all_lines(ppu, "guard: poke without invalidate");
  s_spriteListsGuard = saved_guard;
}

/* Writes between lines through the register interface take effect on the next
 * line evaluated, exactly as the walk would see them. */
static void test_midframe(Ppu *ppu, uint8_t *pixels) {
  fresh(ppu, pixels, 0, 0);
  random_oam(ppu, 60);
  for (int line = 0; line < 240; line++) {
    switch (rnd() % 6) {
      case 0: {   /* low table word: Y + X of a sprite */
        unsigned slot = rnd() & 127;
        ppu_write(ppu, OAMADDL & 0xff, (uint8_t)(slot << 1));
        ppu_write(ppu, OAMADDH & 0xff, (uint8_t)(ppu->oamaddh & 0x80));
        ppu_write(ppu, OAMDATA & 0xff, (uint8_t)rnd());
        ppu_write(ppu, OAMDATA & 0xff, (uint8_t)(rnd() % 3 ? (uint32_t)line : rnd()));
        break;
      }
      case 1: {   /* high table byte: size and X bit of four sprites */
        ppu_write(ppu, OAMADDL & 0xff, (uint8_t)(rnd() & 15));
        ppu_write(ppu, OAMADDH & 0xff, (uint8_t)(0x01 | (ppu->oamaddh & 0x80)));
        ppu_write(ppu, OAMDATA & 0xff, (uint8_t)rnd());
        ppu_write(ppu, OAMDATA & 0xff, (uint8_t)rnd());
        break;
      }
      case 2: ppu_write(ppu, OBSEL & 0xff, (uint8_t)(rnd() & 0xff)); break;
      case 3: ppu_write(ppu, SETINI & 0xff, (uint8_t)(rnd() & 0x0f)); break;
      case 4: ppu_write(ppu, OAMADDH & 0xff, (uint8_t)((rnd() & 1) << 7)); break;
      default: {  /* a run of writes without a line in between */
        for (int k = 0; k < 6; k++) {
          ppu_write(ppu, OAMADDL & 0xff, (uint8_t)(rnd() & 0xfe));
          ppu_write(ppu, OAMADDH & 0xff, (uint8_t)(ppu->oamaddh & 0x80));
          ppu_write(ppu, OAMDATA & 0xff, (uint8_t)rnd());
          ppu_write(ppu, OAMDATA & 0xff, (uint8_t)line);
        }
        break;
      }
    }
    compare_line(ppu, line, "mid-frame");
  }
  /* a direct poke of ppu->oam (no register write) is seen after Invalidate */
  put_obj(ppu, 9, 30, 77, false, 0);
  PpuSpriteListsInvalidate(ppu);
  compare_line(ppu, 77, "direct poke");
  CHECK(has_slot(ppu, 77, 9), "poked sprite appears on its line");
  /* forced blank: evaluation is skipped by the caller; lists stay consistent */
  ppu->inidisp = 0x8f;
  put_obj(ppu, 9, 30, 90, true, 0);
  PpuSpriteListsInvalidate(ppu);
  ppu->inidisp = 0x0f;
  compare_all_lines(ppu, "after forced blank");
}

typedef struct MemSli { SaveLoadInfo base; uint8_t *buf; size_t pos; bool save; } MemSli;
static void mem_func(SaveLoadInfo *info, void *data, size_t size) {
  MemSli *m = (MemSli *)info;
  if (m->save) memcpy(m->buf + m->pos, data, size);
  else memcpy(data, m->buf + m->pos, size);
  m->pos += size;
}

/* A state loaded over a PPU whose sets were built for other OAM, and into a
 * fresh PPU, selects the same sprites as the walk on every line. */
static void test_state_load(Ppu *ppu, uint8_t *pixels) {
  static uint8_t blob[0x20000];
  Ppu *other = calloc(1, sizeof *other);
  uint8_t *px2 = malloc((size_t)kPitch * 240);
  for (int mode = 0; mode < 8; mode += 3) {
    fresh(ppu, pixels, mode, mode & 1);
    random_oam(ppu, 50);
    compare_all_lines(ppu, "before save");
    MemSli save = { { mem_func, NULL, false }, blob, 0, true };
    ppu_saveload(ppu, &save.base);

    fresh(other, px2, (mode + 1) & 7, 0);      /* different OAM and OBSEL */
    random_oam(other, 30);
    compare_all_lines(other, "other, pre-load");
    MemSli load = { { mem_func, NULL, true }, blob, 0, false };
    ppu_saveload(other, &load.base);
    CHECK(memcmp(other->oam, ppu->oam, sizeof ppu->oam) == 0, "loaded OAM equals saved");
    compare_all_lines(other, "after load");

    ppu_reset(other);                           /* reset drops the sets too */
    compare_all_lines(other, "after reset");
  }
  free(px2);
  free(other);
}

int main(void) {
  static uint8_t pixels[kPitch * 240];
  Ppu *ppu = ppu_init();
  test_random(ppu, pixels);
  test_edges(ppu, pixels);
  test_midframe(ppu, pixels);
  test_poke_invalidate_and_guard(ppu, pixels);
  test_state_load(ppu, pixels);
  ppu_free(ppu);
  if (g_failed) { fprintf(stderr, "%d of %u check(s) failed\n", g_failed, g_checks); return 1; }
  printf("ppu_sprite_lists_test: ok (%u checks)\n", g_checks);
  return 0;
}

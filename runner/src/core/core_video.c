/* core_video.c: see core_video.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_video.h"

struct CoreVideo {
  CorePpuVideoSink sink;
  CoreVideoField field;            /* the field being recorded */
  SnesRasterImage drawing;         /* the drawer's private PPU pair */
  uint32_t pixels[CORE_VIDEO_WIDTH * CORE_VIDEO_HEIGHT];
  CoreVideoOnField *on_field; void *on_field_ctx;
  unsigned dump_at; char *dump_path;
  CoreVideoStats st;
  int verify;
  Ppu *ref;                        /* verify: the live PPU's copy, drawn per line */
  uint32_t ref_pixels[CORE_VIDEO_WIDTH * CORE_VIDEO_HEIGHT];
  CoreVideoDrawer drawer;          /* draw == NULL: none */
  uint32_t drawer_pixels[CORE_VIDEO_WIDTH * CORE_VIDEO_HEIGHT];
  uint8_t force_sw[CORE_VIDEO_HEIGHT];
};

#define FNV0 0xcbf29ce484222325ull
static uint64_t fnv(uint64_t h, const void *p, size_t n) { const uint8_t *b = p; for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }

static void field_reset(CoreVideoField *f) { f->count = 0; f->flags = 0; }

/* the line's capture: the old record (registers + shared memory images); line 1 starts the field and takes the origin */
static void on_line(void *ctx, const Ppu *ppu, uint32_t v) {
  CoreVideo *cv = ctx;
  CoreVideoField *f = &cv->field;
  if (v == 1) {
    field_reset(f);
    if (!SnesRasterSnapshotBegin(&f->vram, sizeof ppu->vram, CORE_VIDEO_HEIGHT) || !SnesRasterSnapshotBegin(&f->palette, sizeof ppu->cgram, CORE_VIDEO_HEIGHT) ||
        !SnesRasterSnapshotBegin(&f->oam, sizeof ppu->oam, CORE_VIDEO_HEIGHT) || !SnesRasterSnapshotBegin(&f->high_oam, sizeof ppu->highOam, CORE_VIDEO_HEIGHT)) {
      f->flags |= CORE_VIDEO_INCOMPLETE; return;
    }
    memcpy(f->origin, ppu, sizeof f->origin);
    uint8_t *no_output = NULL;
    memcpy(f->origin + offsetof(Ppu, renderBuffer), &no_output, sizeof no_output);
    /* the drawer runs line 0 on its copy, which flips the field flag the leaf flipped already at this field's line 0 */
    f->origin[offsetof(Ppu, evenFrame)] ^= 1;
  }
  if (v > CORE_VIDEO_HEIGHT) { f->flags |= CORE_VIDEO_OVERSCAN; return; }
  if (v != f->count + 1 || (f->flags & CORE_VIDEO_INCOMPLETE)) { f->flags |= CORE_VIDEO_INCOMPLETE; return; }
  if (ppu->setini & 3) f->flags |= CORE_VIDEO_INTERLACE;
  if ((ppu->bgmode & 7) == 5 || (ppu->bgmode & 7) == 6 || (ppu->setini & 8)) f->flags |= CORE_VIDEO_HIRES;
  uint8_t *regs = f->registers[v - 1];
  memcpy(regs, ppu, PPU_SAVESTATE_REGS_SIZE);
  CoreVideoLine *l = &f->lines[v - 1];
  l->image.registers = regs;
  l->image.high_oam = SnesRasterSnapshotCapture(&f->high_oam, ppu->highOam, true);
  l->image.palette = SnesRasterSnapshotCapture(&f->palette, ppu->cgram, true);
  l->image.oam = SnesRasterSnapshotCapture(&f->oam, ppu->oam, true);
  l->image.vram = SnesRasterSnapshotCapture(&f->vram, ppu->vram, true);
  l->nsplit = 0; l->splits = NULL;
  if (!l->image.high_oam || !l->image.palette || !l->image.oam || !l->image.vram) { f->flags |= CORE_VIDEO_INCOMPLETE; return; }
  f->count = v;
  if (cv->verify && cv->ref) {   /* the reference: the whole live PPU, this line drawn from it */
    memcpy(cv->ref, ppu, sizeof *cv->ref);
    Ppu *r = cv->ref;
    r->renderBuffer = (uint8_t *)cv->ref_pixels; r->renderPitch = CORE_VIDEO_WIDTH * 4; r->renderVram = NULL;
    r->hdFrame = NULL; r->hdCapture = NULL; r->hiresBuffer = NULL; r->extraObjects = NULL; r->extraObjectCount = 0;
    r->widescreenLineEnhancer = NULL; r->widescreenLineEnhancerContext = NULL;
    memset(r->overlayRenderBuffer, 0, sizeof r->overlayRenderBuffer);
    const bool was = PpuSetPixelsRequested(true);
    ppu_drawInspectionLine(r, (int)v, true);
    PpuSetPixelsRequested(was);
  }
}

static bool read_line(const void *context, unsigned y, SnesRasterImageLine *out) {
  const CoreVideoField *f = context;
  if (y >= f->count) return false;
  *out = f->lines[y].image;
  return true;
}

/* the drawer's origin: the leaf before line 1 with the first line's memories (raster_inspection.h's SnesRasterInspectionDraw, on this field type) */
static void prepare_origin(CoreVideo *cv) {
  const CoreVideoField *f = &cv->field;
  SnesRasterImage *d = &cv->drawing;
  const SnesRasterImageLine *first = &f->lines[0].image;
  SnesRasterImageReset(d);
  memcpy(&d->origin, f->origin, sizeof f->origin);
  memcpy(d->origin.cgram, first->palette, sizeof d->origin.cgram);
  memcpy(d->origin.oam, first->oam, sizeof d->origin.oam);
  memcpy(d->origin.highOam, first->high_oam, sizeof d->origin.highOam);
  PpuSpriteListsInvalidate(&d->origin);
  memcpy(d->origin.vram, first->vram, sizeof d->origin.vram);
}

/* the field with the old drawer */
static int draw_field(CoreVideo *cv) {
  const CoreVideoField *f = &cv->field;
  memset(cv->pixels, 0, sizeof cv->pixels);
  if (!f->count) return 0;
  SnesRasterImage *d = &cv->drawing;
  prepare_origin(cv);
  d->valid = true; d->inspection = true; d->layer_mask = 0xff;
  for (unsigned line = 1; line <= f->count; line++) SnesRasterImageClaim(d, line);
  const bool was = PpuSetPixelsRequested(true);
  const bool ok = SnesRasterImageMaterializePrefix(d, cv->pixels, read_line, f, f->count);
  PpuSetPixelsRequested(was);
  return ok;
}

/* the field with the drawer, into `out` */
static int draw_field_drawer(CoreVideo *cv, uint32_t *out) {
  const CoreVideoField *f = &cv->field;
  memset(out, 0, sizeof cv->pixels);
  if (!f->count) return 0;
  prepare_origin(cv);
  for (unsigned y = 0; y < f->count; y++) cv->force_sw[y] = f->lines[y].nsplit != 0;
  return cv->drawer.draw(cv->drawer.ctx, &cv->drawing.origin, read_line, f, f->count, cv->force_sw, out);
}

static void on_field_end(void *ctx) {
  CoreVideo *cv = ctx;
  CoreVideoField *f = &cv->field;
  const unsigned number = ++cv->st.fields;
  const int dump = cv->dump_at && number == cv->dump_at;
  if (!f->count) return;   /* no displayed line recorded (nothing since the last field end) */
  if (cv->on_field || dump || cv->verify || cv->drawer.draw) {
    if (f->count < CORE_VIDEO_HEIGHT) f->flags |= CORE_VIDEO_INCOMPLETE;
    if (cv->drawer.draw && !cv->drawer.verify) {   /* the drawer's picture is the field's; the software one when it cannot draw */
      if (draw_field_drawer(cv, cv->pixels)) cv->st.drawer_fields++;
      else { cv->st.drawer_failed++; if (!draw_field(cv)) f->flags |= CORE_VIDEO_INCOMPLETE; }
    } else {
      if (!draw_field(cv)) f->flags |= CORE_VIDEO_INCOMPLETE;
      if (cv->drawer.draw) {   /* verify: both, byte for byte */
        if (!draw_field_drawer(cv, cv->drawer_pixels)) cv->st.drawer_failed++;
        else {
          cv->st.drawer_fields++;
          for (unsigned y = 0; y < CORE_VIDEO_HEIGHT; y++) {
            const uint32_t *a = cv->pixels + y * CORE_VIDEO_WIDTH, *b = cv->drawer_pixels + y * CORE_VIDEO_WIDTH;
            cv->st.drawer_verify_lines++;
            if (!memcmp(a, b, CORE_VIDEO_WIDTH * 4)) continue;
            if (!cv->st.drawer_mismatch_lines) {
              unsigned x = 0; while (a[x] == b[x]) x++;
              cv->st.drawer_first_field = number; cv->st.drawer_first_line = y + 1; cv->st.drawer_first_x = x;
              cv->st.drawer_first_software = a[x]; cv->st.drawer_first_drawer = b[x];
            }
            cv->st.drawer_mismatch_lines++;
          }
        }
      }
    }
    cv->st.drawn++;
    cv->st.picture_hash = fnv(cv->st.picture_hash ? cv->st.picture_hash : FNV0, cv->pixels, sizeof cv->pixels);
    if (cv->verify && cv->ref)
      for (unsigned y = 0; y < f->count; y++) {
        cv->st.verify_lines++;
        if (memcmp(cv->pixels + y * CORE_VIDEO_WIDTH, cv->ref_pixels + y * CORE_VIDEO_WIDTH, CORE_VIDEO_WIDTH * 4)) {
          if (!cv->st.verify_mismatch_lines++) { cv->st.verify_first_field = number; cv->st.verify_first_line = y + 1; }
        }
      }
    CoreVideoFrame fr = { number, cv->pixels, CORE_VIDEO_WIDTH, CORE_VIDEO_HEIGHT, f->vram.count, f->palette.count, f->oam.count, f->flags };
    if (dump) cv->st.dumped = core_video_write_png(cv->dump_path, cv->pixels, CORE_VIDEO_WIDTH, CORE_VIDEO_HEIGHT) ? 1 : -1;
    if (cv->on_field) cv->on_field(cv->on_field_ctx, &fr);
  }
  field_reset(f);
}

CoreVideo *core_video_create(int verify) {
  CoreVideo *cv = calloc(1, sizeof *cv);
  if (!cv) return NULL;
  cv->verify = verify;
  if (verify && !(cv->ref = calloc(1, sizeof *cv->ref))) { free(cv); return NULL; }
  cv->sink.line = on_line; cv->sink.field_end = on_field_end; cv->sink.ctx = cv;
  return cv;
}
void core_video_destroy(CoreVideo *cv) {
  if (!cv) return;
  SnesRasterSnapshotDestroy(&cv->field.vram); SnesRasterSnapshotDestroy(&cv->field.palette);
  SnesRasterSnapshotDestroy(&cv->field.oam); SnesRasterSnapshotDestroy(&cv->field.high_oam);
  free(cv->ref); free(cv->dump_path); free(cv);
}
const CorePpuVideoSink *core_video_sink(CoreVideo *cv) { return &cv->sink; }
void core_video_on_field(CoreVideo *cv, CoreVideoOnField *fn, void *ctx) { cv->on_field = fn; cv->on_field_ctx = ctx; }
void core_video_set_drawer(CoreVideo *cv, const CoreVideoDrawer *d) { if (d && d->draw) cv->drawer = *d; else memset(&cv->drawer, 0, sizeof cv->drawer); }
void core_video_dump_at(CoreVideo *cv, unsigned number, const char *path) {
  free(cv->dump_path); cv->dump_path = NULL;
  if (path && (cv->dump_path = malloc(strlen(path) + 1))) memcpy(cv->dump_path, path, strlen(path) + 1);
  cv->dump_at = cv->dump_path ? number : 0;
}
void core_video_stats(const CoreVideo *cv, CoreVideoStats *out) { *out = cv->st; }

/* ---- PNG: stored deflate blocks, no zlib (as desktop/headless_capture.c) ---- */
static uint32_t png_crc(uint32_t crc, const uint8_t *p, size_t n) {
  static uint32_t t[256]; static int ready;
  if (!ready) { for (uint32_t i = 0; i < 256; i++) { uint32_t c = i; for (int j = 0; j < 8; j++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1; t[i] = c; } ready = 1; }
  crc = ~crc;
  while (n--) crc = t[(crc ^ *p++) & 0xff] ^ (crc >> 8);
  return ~crc;
}
static void be32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }
static int chunk(FILE *f, const char *type, const uint8_t *d, size_t n) {
  uint8_t h[8]; be32(h, (uint32_t)n); memcpy(h + 4, type, 4);
  uint32_t crc = png_crc(0, (const uint8_t *)type, 4);
  if (n) crc = png_crc(crc, d, n);
  uint8_t t[4]; be32(t, crc);
  return fwrite(h, 1, 8, f) == 8 && (!n || fwrite(d, 1, n, f) == n) && fwrite(t, 1, 4, f) == 4;
}
int core_video_write_png(const char *path, const uint32_t *px, unsigned w, unsigned h) {
  if (!path || !px || !w || !h) return 0;
  const size_t row = (size_t)w * 3 + 1, raw_len = row * h, blocks = (raw_len + 65534) / 65535;
  uint8_t *raw = malloc(raw_len), *z = malloc(2 + raw_len + blocks * 5 + 4);
  FILE *f = (raw && z) ? fopen(path, "wb") : NULL;
  int ok = 0;
  if (f) {
    for (unsigned y = 0; y < h; y++) {
      uint8_t *r = raw + y * row; r[0] = 0;
      for (unsigned x = 0; x < w; x++) { const uint32_t c = px[(size_t)y * w + x]; r[1 + 3 * x] = (uint8_t)(c >> 16); r[2 + 3 * x] = (uint8_t)(c >> 8); r[3 + 3 * x] = (uint8_t)c; }
    }
    size_t zo = 0, done = 0; uint32_t a = 1, b = 0;
    z[zo++] = 0x78; z[zo++] = 0x01;
    while (done < raw_len) {
      const size_t n = raw_len - done > 65535 ? 65535 : raw_len - done;
      z[zo++] = done + n == raw_len; z[zo++] = (uint8_t)n; z[zo++] = (uint8_t)(n >> 8); z[zo++] = (uint8_t)~n; z[zo++] = (uint8_t)(~n >> 8);
      memcpy(z + zo, raw + done, n);
      for (size_t i = 0; i < n; i++) { a = (a + raw[done + i]) % 65521; b = (b + a) % 65521; }
      zo += n; done += n;
    }
    be32(z + zo, b << 16 | a); zo += 4;
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', 13, 10, 26, 10 };
    uint8_t ihdr[13]; be32(ihdr, w); be32(ihdr + 4, h); ihdr[8] = 8; ihdr[9] = 2; ihdr[10] = ihdr[11] = ihdr[12] = 0;
    ok = fwrite(sig, 1, 8, f) == 8 && chunk(f, "IHDR", ihdr, 13) && chunk(f, "IDAT", z, zo) && chunk(f, "IEND", NULL, 0);
    ok = (fclose(f) == 0) && ok;
  }
  free(raw); free(z);
  return ok;
}
#else
typedef int core_video_disabled;
#endif

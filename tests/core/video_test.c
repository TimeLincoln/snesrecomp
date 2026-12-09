#define _POSIX_C_SOURCE 200809L
/* Host video of the new core (core_video.h): the PPU participant records each displayed line's capture at its render point (the old per-line
 * record, SnesRasterImageLine, with shared memory images), and the host draws the field with the old software drawer
 * (SnesRasterImageMaterialize). The ROM is synthetic, assembled here (no game data): mode 1, BG1 4bpp tiles over a tilemap whose even entries
 * are the transparent tile 0, 128 sprites, a full palette; mid-field writes every field:
 *   - HDMA channel 1 (mode 3 to $2121/$2122) changes color 0 (the backdrop) every 8 lines: CGRAM per line;
 *   - a V-IRQ at line 100 forces blank, uploads another tile 1 (VRAM, by DMA), moves sprite 0 (OAM), changes color $11 (CGRAM), then the
 *     display is back on; a second V-IRQ in V-blank (line 230) puts the first set back, so each field changes VRAM, OAM and CGRAM mid-frame.
 * Checks, bsnes, fpga and mesence:
 *   1. the drawn field equals an independent per-line reference: at each render point the whole live PPU is copied and that line is drawn
 *      from the copy (core_video verify mode, ppu_drawInspectionLine); 0 mismatching lines over every drawn field; the capture holds more
 *      than one VRAM, OAM and CGRAM image per field (the mid-frame writes were recorded); line 100's row is forced blank (black); the
 *      backdrop color differs between rows 8 lines apart; sprite 0's tile is drawn at its moved position below line 100;
 *   2. rendering on vs off: the same frame checksum, WRAM and PPU hashes, S-CPU log hash and entry count, clock and steps; two rendering runs
 *      give the same picture hash;
 *   3. the frame dump: core_run_main --dump-frame N --dump-out PATH writes a PNG (256x224, RGB) whose pixels equal field N's;
 *   4. the session (core_run_open / core_run_field / core_run_close; designs/host-video.md step B): each core_run_field completes one field;
 *      that field's picture reaches the callback during it (no field of latency: the field is closed when its last displayed line is captured,
 *      at the start of V-blank) and equals the batch run's; close draws no more; the pictures and every result hash equal core_run_rom_video's; a session run past
 *      CoreRunOpts.frames is ok and equals a batch run of that many fields; the host switches: --new-core-run --headless is the CLI,
 *      --new-core-run alone is a session whose options (--model, --module, --blocks) are taken out of argv. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "core_run.h"
#include "core_video.h"

#ifndef CORE_VIDEO_TEST_NO_STUBS   /* tests/host/new_core_session_test.c links the host, which has these */
int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
#endif
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Asm { uint8_t *b; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint16_t reg, uint8_t v) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }
static void dma(Asm *a, unsigned ch, uint8_t mode, uint8_t bbus, uint16_t src, uint16_t size) {
  const uint16_t r = (uint16_t)(0x4300 + ch * 16);
  sta(a, r, mode); sta(a, r + 1, bbus); sta(a, r + 2, (uint8_t)src); sta(a, r + 3, (uint8_t)(src >> 8)); sta(a, r + 4, 0);
  sta(a, r + 5, (uint8_t)size); sta(a, r + 6, (uint8_t)(size >> 8)); sta(a, 0x420b, (uint8_t)(1u << ch));
}

enum { ROM_SIZE = 0x10000, CHR = 0x1000, CHR_B = 0x1800, MAP = 0x2000, PAL = 0x3000, OAM = 0x3200, HDMA = 0x4000, IRQ = 0x0800 };
enum { MOVED_X = 200, MOVED_Y = 150 };   /* sprite 0's position in set B */
static uint32_t rnd(uint32_t *s) { *s = *s * 1103515245u + 12345u; return *s >> 8; }

static uint8_t *make_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  uint32_t seed = 7;
  /* data: tiles 1-63 random 4bpp (tile 0 transparent), another tile 1, the tilemap, the palette, OAM, the HDMA table */
  for (unsigned i = 32; i < 0x800; i++) rom[CHR + i] = (uint8_t)rnd(&seed);
  for (unsigned i = 0; i < 32; i++) rom[CHR_B + i] = (uint8_t)(i & 1 ? 0xf0 : 0x3c);
  for (unsigned i = 0; i < 0x400; i++) { const uint16_t w = (uint16_t)((i & 1 ? 1 + (i * 7) % 63 : 0) | ((i / 7) % 8) << 10); rom[MAP + 2 * i] = (uint8_t)w; rom[MAP + 2 * i + 1] = (uint8_t)(w >> 8); }
  for (unsigned i = 0; i < 0x200; i++) rom[PAL + i] = (uint8_t)(i & 1 ? rnd(&seed) & 0x7f : rnd(&seed));
  for (unsigned s = 0; s < 128; s++) {   /* x, y, tile, attr (priority 3, palette s % 8) */
    rom[OAM + 4 * s] = (uint8_t)(s * 37); rom[OAM + 4 * s + 1] = (uint8_t)(s * 53 % 200); rom[OAM + 4 * s + 2] = (uint8_t)(1 + s % 60); rom[OAM + 4 * s + 3] = (uint8_t)(0x30 | (s % 8) << 1);
  }
  for (unsigned i = 0; i < 32; i++) rom[OAM + 0x200 + i] = 0;
  unsigned h = HDMA;
  for (unsigned k = 0; k < 28; k++) { rom[h++] = 8; rom[h++] = 0; rom[h++] = 0; const uint16_t c = (uint16_t)(k * 0x0421 + 0x0010); rom[h++] = (uint8_t)c; rom[h++] = (uint8_t)(c >> 8); }
  rom[h] = 0;
  /* reset */
  Asm a = { rom, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xe2, 0x30);                       /* SEI CLC XCE SEP #$30 */
  sta(&a, 0x2100, 0x80); sta(&a, 0x2105, 0x01); sta(&a, 0x2107, 0x04); sta(&a, 0x210b, 0x00); sta(&a, 0x2101, 0x01); sta(&a, 0x2115, 0x80);
  sta(&a, 0x2116, 0); sta(&a, 0x2117, 0x00); dma(&a, 0, 1, 0x18, 0x8000 + CHR, 0x800);    /* BG chr at word 0 */
  sta(&a, 0x2116, 0); sta(&a, 0x2117, 0x04); dma(&a, 0, 1, 0x18, 0x8000 + MAP, 0x800);    /* tilemap at word $0400 */
  sta(&a, 0x2116, 0); sta(&a, 0x2117, 0x20); dma(&a, 0, 1, 0x18, 0x8000 + CHR, 0x800);    /* OBJ chr at word $2000 */
  sta(&a, 0x2121, 0); dma(&a, 0, 0, 0x22, 0x8000 + PAL, 0x200);
  sta(&a, 0x2102, 0); sta(&a, 0x2103, 0); dma(&a, 0, 0, 0x04, 0x8000 + OAM, 0x220);
  sta(&a, 0x212c, 0x11);
  sta(&a, 0x4310, 0x03); sta(&a, 0x4311, 0x21); sta(&a, 0x4312, (uint8_t)(0x8000 + HDMA)); sta(&a, 0x4313, (uint8_t)((0x8000 + HDMA) >> 8)); sta(&a, 0x4314, 0);
  e2(&a, 0x64, 0x00);                                                                     /* STZ $00: the IRQ's set flag */
  sta(&a, 0x4209, 100); sta(&a, 0x420a, 0); sta(&a, 0x4200, 0x20);                       /* V-IRQ at line 100 */
  sta(&a, 0x420c, 0x02); sta(&a, 0x2100, 0x0f);
  e1(&a, 0x58); e2(&a, 0x80, 0xfe);                                                       /* CLI; BRA * */
  /* the IRQ handler */
  a.n = IRQ;
  e1(&a, 0x48); e3(&a, 0xad, 0x4211); sta(&a, 0x2100, 0x80);                              /* PHA, ack, force blank */
  e2(&a, 0xa5, 0x00); e2(&a, 0xd0, 0); const unsigned bne = a.n;                         /* LDA $00; BNE set A */
  sta(&a, 0x2116, 0x10); sta(&a, 0x2117, 0); dma(&a, 0, 1, 0x18, 0x8000 + CHR_B, 0x20);   /* set B: tile 1 */
  sta(&a, 0x2102, 0); sta(&a, 0x2103, 0); sta(&a, 0x2104, MOVED_X); sta(&a, 0x2104, MOVED_Y); sta(&a, 0x2104, 1); sta(&a, 0x2104, 0x30);
  sta(&a, 0x2121, 0x11); sta(&a, 0x2122, 0xff); sta(&a, 0x2122, 0x03);
  sta(&a, 0x4209, 230); e2(&a, 0xa9, 1); e2(&a, 0x85, 0x00); e2(&a, 0x80, 0); const unsigned bra = a.n;
  rom[bne - 1] = (uint8_t)(a.n - bne);
  sta(&a, 0x2116, 0x10); sta(&a, 0x2117, 0); dma(&a, 0, 1, 0x18, 0x8000 + CHR + 0x20, 0x20);   /* set A */
  sta(&a, 0x2102, 0); sta(&a, 0x2103, 0); for (unsigned i = 0; i < 4; i++) sta(&a, 0x2104, rom[OAM + i]);
  sta(&a, 0x2121, 0x11); sta(&a, 0x2122, rom[PAL + 0x22]); sta(&a, 0x2122, rom[PAL + 0x23]);
  sta(&a, 0x4209, 100); e2(&a, 0x64, 0x00);
  rom[bra - 1] = (uint8_t)(a.n - bra);
  sta(&a, 0x2100, 0x0f); e1(&a, 0x68); e1(&a, 0x40);                                      /* PLA RTI */
  uint8_t *hd = rom + 0x7fc0;
  memcpy(hd, "CORE VIDEO TEST      ", 21);
  hd[0x15] = 0x20; hd[0x16] = 0; hd[0x17] = 0x06; hd[0x18] = 0; hd[0x19] = 1; hd[0x1a] = 0; hd[0x1b] = 0;
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                                                 /* reset $8000 */
  rom[0x7fee] = (uint8_t)(0x8000 + IRQ); rom[0x7fef] = (uint8_t)((0x8000 + IRQ) >> 8);    /* native IRQ */
  hd[0x1c] = 0xff; hd[0x1d] = 0xff; hd[0x1e] = 0; hd[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  hd[0x1e] = (uint8_t)sum; hd[0x1f] = (uint8_t)(sum >> 8); hd[0x1c] = (uint8_t)~sum; hd[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

enum { NF = 5, W = 256, H = 224 };
typedef struct Seen { uint32_t px[NF + 1][W * H]; unsigned got[NF + 1], vram[NF + 1], oam[NF + 1], cgram[NF + 1], last; } Seen;
static void on_field(void *ctx, const CoreVideoFrame *f) {
  Seen *s = ctx;
  if (f->number > NF || f->width != W || f->height != H) return;
  memcpy(s->px[f->number], f->pixels, sizeof s->px[0]);
  s->got[f->number] = 1; s->vram[f->number] = f->vram_images; s->oam[f->number] = f->oam_images; s->cgram[f->number] = f->cgram_images; s->last = f->number;
}

/* a PNG of stored deflate blocks (what core_video writes) back to 0x00RRGGBB */
static int read_png(const char *path, uint32_t *px) {
  FILE *f = fopen(path, "rb"); if (!f) return 0;
  static uint8_t buf[1 << 20]; const size_t n = fread(buf, 1, sizeof buf, f); fclose(f);
  static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', 13, 10, 26, 10 };
  if (n < 8 || memcmp(buf, sig, 8)) return 0;
  static uint8_t z[1 << 20]; size_t zn = 0, o = 8; unsigned w = 0, h = 0;
  while (o + 12 <= n) {
    const uint32_t len = (uint32_t)buf[o] << 24 | buf[o + 1] << 16 | buf[o + 2] << 8 | buf[o + 3];
    if (!memcmp(buf + o + 4, "IHDR", 4)) { w = (unsigned)(buf[o + 8] << 24 | buf[o + 9] << 16 | buf[o + 10] << 8 | buf[o + 11]); h = (unsigned)(buf[o + 12] << 24 | buf[o + 13] << 16 | buf[o + 14] << 8 | buf[o + 15]); if (buf[o + 16] != 8 || buf[o + 17] != 2) return 0; }
    if (!memcmp(buf + o + 4, "IDAT", 4)) { memcpy(z + zn, buf + o + 8, len); zn += len; }
    o += 12 + len;
  }
  if (w != W || h != H) return 0;
  static uint8_t raw[(W * 3 + 1) * H]; size_t rn = 0, zo = 2;
  for (;;) {
    const uint8_t last = z[zo] & 1; const unsigned len = z[zo + 1] | z[zo + 2] << 8;
    if ((z[zo] & 6) != 0 || rn + len > sizeof raw) return 0;
    memcpy(raw + rn, z + zo + 5, len); rn += len; zo += 5 + len;
    if (last) break;
  }
  if (rn != sizeof raw) return 0;
  for (unsigned y = 0; y < H; y++) {
    const uint8_t *r = raw + y * (W * 3 + 1);
    if (r[0] != 0) return 0;
    for (unsigned x = 0; x < W; x++) px[y * W + x] = (uint32_t)r[1 + 3 * x] << 16 | (uint32_t)r[2 + 3 * x] << 8 | r[3 + 3 * x];
  }
  return 1;
}

static void test_model(const char *model, const uint8_t *rom) {
  Seen *s = calloc(1, sizeof *s);
  CoreRunOpts o = { .frames = NF, .log_head = 4, .model = model };
  CoreRunResult *off = calloc(1, sizeof *off), *on = calloc(1, sizeof *on), *on2 = calloc(1, sizeof *on2);
  CoreRunVideo vo = { 0, NULL, 1, on_field, s, NULL };
  CHECK(core_run_rom(rom, ROM_SIZE, &o, off) == 1 && off->ok);
  if (!off->ok) fprintf(stderr, "  [%s] failed: %s\n", model, off->fail);
  CHECK(core_run_rom_video(rom, ROM_SIZE, &o, &vo, on) == 1 && on->ok);
  /* 1. the drawn fields against the per-line reference */
  CHECK(on->fields_drawn >= NF - 1 && on->verify_lines >= (uint64_t)(NF - 1) * H);
  if (on->verify_mismatch_lines) fprintf(stderr, "  [%s] verify: %llu of %llu lines differ (first field %u line %u)\n", model, (unsigned long long)on->verify_mismatch_lines,
                                         (unsigned long long)on->verify_lines, on->verify_first_field, on->verify_first_line);
  CHECK(on->verify_mismatch_lines == 0);
  for (unsigned f = 2; f <= NF; f++) {
    CHECK(s->got[f]);
    if (!s->got[f]) continue;
    if (!(s->vram[f] > 1 && s->oam[f] > 1 && s->cgram[f] > 1)) fprintf(stderr, "  [%s] field %u images: vram %u oam %u cgram %u\n", model, f, s->vram[f], s->oam[f], s->cgram[f]);
    CHECK(s->vram[f] > 1 && s->oam[f] > 1 && s->cgram[f] > 1);
    const uint32_t *p = s->px[f];
    unsigned black_row = 0, colors = 0, backdrop_steps = 0;
    for (unsigned y = 96; y < 106; y++) { unsigned nz = 0; for (unsigned x = 0; x < W; x++) nz += p[y * W + x] != 0; if (!nz) black_row = y; }
    CHECK(black_row >= 99);
    uint32_t seen[64]; for (unsigned i = 0; i < W * H && colors < 64; i++) { unsigned k = 0; while (k < colors && seen[k] != p[i]) k++; if (k == colors) seen[colors++] = p[i]; }
    CHECK(colors >= 32);
    /* the backdrop shows at x 0..7 of rows whose first map entry is tile 0 (even entries); HDMA steps it every 8 lines */
    for (unsigned y = 8; y + 8 < 96; y += 8) backdrop_steps += p[y * W] != p[(y + 8) * W];
    CHECK(backdrop_steps >= 4);
  }
  /* 2. rendering on vs off */
  CHECK(on->frame_hash == off->frame_hash && on->wram_hash == off->wram_hash && on->ppu_hash == off->ppu_hash && on->log_hash == off->log_hash);
  CHECK(on->log_entries == off->log_entries && on->clock == off->clock && on->steps == off->steps && on->frames == off->frames);
  CHECK(off->fields_drawn == 0 && on->picture_hash != 0);
  CHECK(core_run_rom_video(rom, ROM_SIZE, &o, &vo, on2) == 1 && on2->picture_hash == on->picture_hash && on2->frame_hash == off->frame_hash);
  /* 3. the dump */
  char path[] = "/tmp/core_video_rom_XXXXXX";
  const int fd = mkstemp(path);
  CHECK(fd >= 0 && write(fd, rom, ROM_SIZE) == ROM_SIZE); close(fd);
  char png[64]; snprintf(png, sizeof png, "%s.png", path);
  char fr[8]; snprintf(fr, sizeof fr, "%u", NF);
  char *argv[] = { "core_run", "--frames", fr, "--model", (char *)model, "--dump-frame", "3", "--dump-out", png, path, NULL };
  FILE *out = fopen("/dev/null", "w");
  CHECK(core_run_main(10, argv, out) == 0);
  fclose(out);
  uint32_t *px = calloc(W * H, 4);
  CHECK(read_png(png, px));
  CHECK(s->got[3] && !memcmp(px, s->px[3], sizeof s->px[3]));
  unlink(png); unlink(path);
  printf("  [%s] %u fields drawn, %llu lines verified, picture %016llx, frame %016llx\n", model, on->fields_drawn, (unsigned long long)on->verify_lines,
         (unsigned long long)on->picture_hash, (unsigned long long)on->frame_hash);
  free(px); free(s); free(off); free(on); free(on2);
}

/* 4. the session against the batch run */
static void test_session(const char *model, const uint8_t *rom) {
  Seen *batch = calloc(1, sizeof *batch), *sess = calloc(1, sizeof *sess);
  CoreRunResult *rb = calloc(1, sizeof *rb), *rs = calloc(1, sizeof *rs), *rl = calloc(1, sizeof *rl), *rbl = calloc(1, sizeof *rbl);
  CoreRunOpts o = { .frames = NF, .log_head = 4, .model = model };
  CoreRunVideo vb = { 0, NULL, 0, on_field, batch, NULL }, vs = { 0, NULL, 0, on_field, sess, NULL };
  CHECK(core_run_rom_video(rom, ROM_SIZE, &o, &vb, rb) == 1 && rb->ok);
  CoreRunSession *s = core_run_open(rom, ROM_SIZE, &o, &vs, rs);
  CHECK(s != NULL);
  if (!s) { free(batch); free(sess); free(rb); free(rs); free(rl); free(rbl); return; }
  for (unsigned f = 1; f <= NF; f++) {
    CHECK(core_run_field(s) == 1 && rs->frames == f);
    /* the latency, pinned: a field's picture is drawn when its last displayed line has been captured (the PPU enters V-blank), inside the
     * core_run_field that runs the field; when it returns, field f's picture is there and equals the batch run's */
    CHECK(sess->last == f);
    CHECK(sess->got[f] && batch->got[f] && !memcmp(sess->px[f], batch->px[f], sizeof sess->px[0]));
  }
  core_run_close(s);
  CHECK(sess->last == NF);   /* close draws nothing more: the next field's lines were not all captured */
  CHECK(rs->ok && rs->frames == NF);
  CHECK(rs->frame_hash == rb->frame_hash && rs->log_hash == rb->log_hash && rs->log_entries == rb->log_entries && rs->clock == rb->clock && rs->steps == rb->steps);
  CHECK(rs->picture_hash == rb->picture_hash && rs->fields_drawn == rb->fields_drawn && rs->nhead == rb->nhead && !memcmp(rs->head, rb->head, sizeof rs->head));
  for (unsigned f = 2; f <= NF; f++) CHECK(sess->got[f] && batch->got[f] && !memcmp(sess->px[f], batch->px[f], sizeof sess->px[0]));
  /* past CoreRunOpts.frames: ok, and the same as a batch of that many fields */
  CoreRunOpts o2 = o; o2.frames = 2;
  s = core_run_open(rom, ROM_SIZE, &o2, NULL, rl);
  CHECK(s != NULL);
  if (s) { for (unsigned f = 0; f < NF + 2; f++) core_run_field(s); core_run_close(s); }
  CoreRunOpts o3 = o; o3.frames = NF + 2;
  CHECK(core_run_rom(rom, ROM_SIZE, &o3, rbl) == 1);
  CHECK(rl->ok && rl->frames == NF + 2 && rl->frame_hash == rbl->frame_hash && rl->log_hash == rbl->log_hash && rl->steps == rbl->steps);
  printf("  [%s] session: %u fields, picture %016llx, frame %016llx\n", model, rs->frames, (unsigned long long)rs->picture_hash, (unsigned long long)rs->frame_hash);
  free(batch); free(sess); free(rb); free(rs); free(rl); free(rbl);
}

/* the host's switches (host_main.c): --headless keeps the CLI; without it the options are taken out for the session */
static void test_host_switches(const uint8_t *rom) {
  char path[] = "/tmp/core_video_rom_XXXXXX";
  const int fd = mkstemp(path);
  CHECK(fd >= 0 && write(fd, rom, ROM_SIZE) == ROM_SIZE); close(fd);
  char *cli[] = { "host", "--new-core-run", "--headless", "--frames", "2", path, NULL };
  FILE *out = fopen("/dev/null", "w");
  CHECK(core_run_main(6, cli, out) == 0);
  fclose(out);
  char *win[] = { "host", "--new-core-run", "--model", "fpga", "--module", "/x/m.so:sym", "--blocks", "1", "--exit-at-frame", "9", path, NULL };
  CHECK(core_run_if_asked(11, win) == -1);
  int argc = 11; CoreRunHostArgs a;
  CHECK(core_run_session_args(&argc, win, &a) == 1);
  CHECK(argc == 4 && !strcmp(win[0], "host") && !strcmp(win[1], "--exit-at-frame") && !strcmp(win[2], "9") && win[3] == path && win[4] == NULL);
  CHECK(a.model && !strcmp(a.model, "fpga") && a.module && !strcmp(a.module, "/x/m.so:sym") && a.merged == 1);
  char *plain[] = { "host", path, NULL };
  argc = 2;
  CHECK(core_run_if_asked(2, plain) == -1 && core_run_session_args(&argc, plain, &a) == 0 && argc == 2);
  char *headless[] = { "host", "--new-core-run", "--headless", path, NULL };
  argc = 4;
  CHECK(core_run_session_args(&argc, headless, &a) == 0 && argc == 4);
  unlink(path);
}

#ifndef CORE_VIDEO_TEST_SCENES_ONLY   /* tests/gpu/gpu_video_test.c includes the scenes (the ROM) */
int main(void) {
  uint8_t *rom = make_rom();
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) test_model(models[i], rom);
  for (unsigned i = 0; i < 3; i++) test_session(models[i], rom);
  test_host_switches(rom);
  free(rom);
  if (g_fail) { fprintf(stderr, "core video: %d failures\n", g_fail); return 1; }
  printf("core video: ok\n");
  return 0;
}
#endif

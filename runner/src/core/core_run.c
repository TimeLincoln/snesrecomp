/* core_run.c: see core_run.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdlib.h>
#include <string.h>
#include "core_run.h"
#include "core_board.h"
#include "core_ppu.h"
#include "core_apu.h"
#include "core_sched.h"
#include "snes/snes.h"
#include "snes/cart.h"

/* ---- the run's core_fail: the first message is kept, the run stops at the next instruction edge ---- */
static char s_fail[200];
static int s_failed;
static void on_fail(const char *m) { if (!s_failed) snprintf(s_fail, sizeof s_fail, "%s", m); s_failed = 1; }

#define FNV0 0xcbf29ce484222325ull
static uint64_t fnv(uint64_t h, const void *p, size_t n) { const uint8_t *b = p; for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }

/* the S-CPU log since the last call: hashed, the head kept, then trimmed (the run keeps memory bounded) */
static void drain(CoreCursor *cur, CoreLog *log, CoreRunResult *r, unsigned want_head) {
  QmEntry e;
  while (core_cursor_next(cur, &e)) {
    if (r->nhead < want_head) r->head[r->nhead++] = e;
    const uint64_t f[5] = { e.start, e.length, e.kind, e.arg, e.reserved };
    r->log_hash = fnv(r->log_hash, f, sizeof f);
    r->log_entries++;
  }
  core_log_trim(log);
}
static void drop_all(CoreCursor *cur, CoreLog *log) { QmEntry e; while (core_cursor_next(cur, &e)) {} core_log_trim(log); }

/* the old loader's header choice on a scratch context: map, ROM image (copier header removed, as loaded), SRAM size */
static int load_cart(const uint8_t *rom, size_t len, CoreRunResult *r, uint8_t **img, uint32_t *img_size) {
  uint8_t *ram = calloc(0x20000, 1);
  Snes *s = ram ? snes_init(ram) : NULL;
  int ok = 0;
  if (!s) snprintf(r->fail, sizeof r->fail, "out of memory");
  else if (len > 0x7fffffff || !snes_loadRom(s, rom, (int)len)) snprintf(r->fail, sizeof r->fail, "the loader refused the ROM");
  else {
    const int t = s->cart->type;
    if (t != CART_LOROM && t != CART_HIROM && t != CART_EXHIROM && t != CART_EXLOROM) snprintf(r->fail, sizeof r->fail, "not a plain board (cartridge type %d)", t);
    else if (!(*img = malloc(s->cart->romSize))) snprintf(r->fail, sizeof r->fail, "out of memory");
    else { memcpy(*img, s->cart->rom, s->cart->romSize); *img_size = s->cart->romSize; r->cart_type = t; r->ram_size = s->cart->ramSize; ok = 1; }
  }
  if (s) snes_free(s);
  free(ram);
  return ok;
}

int core_run_rom(const uint8_t *rom, size_t len, const CoreRunOpts *o, CoreRunResult *r) { return core_run_rom_video(rom, len, o, NULL, r); }

int core_run_rom_video(const uint8_t *rom, size_t len, const CoreRunOpts *o, const CoreRunVideo *vo, CoreRunResult *r) {
  memset(r, 0, sizeof *r);
  const ShapeModel *m = o->model ? shape_model_find(o->model) : shape_model_current();
  if (!m) { snprintf(r->fail, sizeof r->fail, "unknown timing model"); return 0; }
  uint8_t *img = NULL; uint32_t img_size = 0;
  if (!load_cart(rom, len, r, &img, &img_size)) return 0;
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CorePpu *p = calloc(1, sizeof *p); CoreApu *a = calloc(1, sizeof *a);
  CoreSched *s = calloc(1, sizeof *s);
  /* host video: only when something wants pictures */
  CoreVideo *video = vo && (vo->dump_frame || vo->verify || vo->on_field || vo->drawer) ? core_video_create(vo->verify) : NULL;
  int ran = 0;
  s_failed = 0; s_fail[0] = 0;
  core_set_fail_handler(on_fail);
  if (!b || !c || !p || !a || !s) snprintf(r->fail, sizeof r->fail, "out of memory");
  else if (!core_board_init(b, r->cart_type, img, img_size, r->ram_size) || !core_scpu_init(c, &b->bus, o->model ? m : NULL) || !core_ppu_init(p, m)
           || !core_apu_init(a, (DevRef)shape_ref_parse(m->name, SHAPE_REF_BSNES)))
    snprintf(r->fail, sizeof r->fail, "the board could not be built%s%s", s_failed ? ": " : "", s_fail);
  else {
    ran = 1;
    /* the S-CPU came out of reset on the board's bus (interp816_reset read the vector) */
    core_sched_init(s);
    core_sched_add(s, &c->part, &c->log); core_sched_add(s, &p->part, &p->log); core_sched_add_linked(s, &a->part, &a->log, &a->link);
    core_board_attach_scpu(b, c); core_board_attach_ppu(b, p); core_board_attach_apu(b, a); core_board_attach_sched(b, s);
    if (video) {
      core_video_on_field(video, vo->on_field, vo->on_field_ctx);
      core_video_set_drawer(video, vo->drawer);
      if (vo->dump_frame && vo->dump_path) core_video_dump_at(video, vo->dump_frame, vo->dump_path);
      p->video = core_video_sink(video);
    }
    CoreCursor cc, pc, ac; core_cursor_attach(&cc, &c->log); core_cursor_attach(&pc, &p->log); core_cursor_attach(&ac, &a->log);
    r->log_hash = FNV0;
    const unsigned want_head = o->log_head < CORE_RUN_MAX_HEAD ? o->log_head : CORE_RUN_MAX_HEAD;
    CoreBeam bm; core_ppu_beam_at(p, core_log_clock(&c->log), &bm);
    uint32_t prev_v = bm.v;
    while (r->frames < o->frames && !s_failed) {
      core_scpu_step(s, &s->member[0], c);
      r->steps++;
      core_ppu_beam_at(p, core_log_clock(&c->log), &bm);
      if (bm.v < prev_v) {   /* a field ended: the APU is brought along (bsnes syncs it every line; not observable, it bounds the leaf's port queue) */
        r->frames++;
        CoreLinkAck ack; core_link_catch_up(&a->link, &a->part, core_log_clock(&c->log), &ack);
        drain(&cc, &c->log, r, want_head); drop_all(&pc, &p->log); drop_all(&ac, &a->log);
      }
      prev_v = bm.v;
    }
    const uint64_t end = core_log_clock(&c->log);
    if (!s_failed) {
      core_ppu_catch_up(p, end);
      CoreLinkAck ack; core_link_catch_up(&a->link, &a->part, end, &ack);
    }
    drain(&cc, &c->log, r, want_head);
    core_cursor_detach(&cc); core_cursor_detach(&pc); core_cursor_detach(&ac);
    r->clock = end; r->pc = ((uint32_t)c->cpu->k << 16) | c->cpu->pc;
    memcpy(r->wram, b->wram, sizeof r->wram); memcpy(r->cgram, p->ppu->cgram, sizeof r->cgram);
    r->wram_hash = fnv(FNV0, b->wram, sizeof b->wram);
    uint64_t h = fnv(FNV0, p->ppu->vram, sizeof p->ppu->vram);
    h = fnv(h, p->ppu->cgram, sizeof p->ppu->cgram); h = fnv(h, p->ppu->oam, sizeof p->ppu->oam); h = fnv(h, p->ppu->highOam, sizeof p->ppu->highOam);
    r->ppu_hash = h;
    r->frame_hash = fnv(r->wram_hash, &r->ppu_hash, sizeof r->ppu_hash);
    if (video) {
      CoreVideoStats vs; core_video_stats(video, &vs);
      r->fields_drawn = vs.drawn; r->picture_hash = vs.picture_hash; r->dumped = vs.dumped;
      r->verify_lines = vs.verify_lines; r->verify_mismatch_lines = vs.verify_mismatch_lines;
      r->verify_first_field = vs.verify_first_field; r->verify_first_line = vs.verify_first_line;
      r->drawer_fields = vs.drawer_fields; r->drawer_failed = vs.drawer_failed;
      r->drawer_verify_lines = vs.drawer_verify_lines; r->drawer_mismatch_lines = vs.drawer_mismatch_lines;
      r->drawer_first_field = vs.drawer_first_field; r->drawer_first_line = vs.drawer_first_line; r->drawer_first_x = vs.drawer_first_x;
      r->drawer_first_software = vs.drawer_first_software; r->drawer_first_drawer = vs.drawer_first_drawer;
    }
    r->ok = !s_failed && r->frames == o->frames;
    if (s_failed) snprintf(r->fail, sizeof r->fail, "%s", s_fail);
  }
  core_set_fail_handler(NULL);
  if (a && a->apu) core_apu_free(a);
  if (p && p->ppu) core_ppu_free(p);
  if (c && c->cpu) core_scpu_free(c);
  if (b) core_board_free(b);
  free(a); free(p); free(c); free(b); free(s); free(img);
  core_video_destroy(video);
  return ran;
}

#ifdef SNESRECOMP_GPU_PPU
#include "gpu_ppu.h"
static int gpu_draw(void *ctx, const Ppu *origin, SnesRasterImageReadLine *read, const void *rctx, unsigned rows, const uint8_t *force_sw, uint32_t *out) {
  return gpu_ppu_draw(ctx, origin, read, rctx, rows, force_sw, out);
}
#endif

static const char *map_name(int t) { return t == CART_LOROM ? "LoROM" : t == CART_HIROM ? "HiROM" : t == CART_EXHIROM ? "ExHiROM" : t == CART_EXLOROM ? "ExLoROM" : "?"; }
static unsigned env_uint(const char *name, unsigned dflt) { const char *v = getenv(name); return v && *v ? (unsigned)strtoul(v, NULL, 10) : dflt; }

int core_run_main(int argc, char **argv, FILE *out) {
  if (!out) out = stdout;
  CoreRunOpts o = { env_uint("SNESRECOMP_NEW_CORE_FRAMES", 60), env_uint("SNESRECOMP_NEW_CORE_LOG_HEAD", 16), NULL };
  const char *path = getenv("SNESRECOMP_NEW_CORE_ROM");
  CoreRunVideo vo = { env_uint("SNESRECOMP_NEW_CORE_DUMP_FRAME", 0), getenv("SNESRECOMP_NEW_CORE_DUMP_OUT"), 0, NULL, NULL, NULL };
  const char *gpu_mode = getenv("SNESRECOMP_GPU_PPU");
  int gpu_arg = 0;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--new-core-run")) continue;
    if (!strcmp(argv[i], "--frames") && i + 1 < argc) o.frames = (unsigned)strtoul(argv[++i], NULL, 10);
    else if (!strcmp(argv[i], "--log-head") && i + 1 < argc) o.log_head = (unsigned)strtoul(argv[++i], NULL, 10);
    else if (!strcmp(argv[i], "--model") && i + 1 < argc) o.model = argv[++i];
    else if (!strcmp(argv[i], "--dump-frame") && i + 1 < argc) vo.dump_frame = (unsigned)strtoul(argv[++i], NULL, 10);
    else if (!strcmp(argv[i], "--dump-out") && i + 1 < argc) vo.dump_path = argv[++i];
    else if (!strcmp(argv[i], "--gpu-ppu") && i + 1 < argc) { gpu_mode = argv[++i]; gpu_arg = 1; }
    else if (argv[i][0] != '-') path = argv[i];
    else { fprintf(out, "core run: unknown argument %s\n", argv[i]); return 2; }
  }
  if (vo.dump_frame && (!vo.dump_path || !*vo.dump_path)) { fprintf(out, "core run: --dump-frame needs --dump-out PATH\n"); return 2; }
  const int gpu = !gpu_mode || !*gpu_mode || !strcmp(gpu_mode, "off") ? 0 : !strcmp(gpu_mode, "on") ? 1 : !strcmp(gpu_mode, "verify") ? 2 : -1;
  if (gpu < 0) { fprintf(out, "core run: --gpu-ppu takes off, on or verify\n"); return 2; }
#ifndef SNESRECOMP_GPU_PPU
  if (gpu && gpu_arg) { fprintf(out, "core run: --gpu-ppu: this build has no GPU PPU (SNESRECOMP_GPU_PPU)\n"); return 2; }
  if (gpu) fprintf(out, "core run: SNESRECOMP_GPU_PPU ignored: this build has no GPU PPU\n");
#endif
  (void)gpu_arg;
  if (!path || !*path) { fprintf(out, "core run: no ROM (give a path or SNESRECOMP_NEW_CORE_ROM)\n"); return 2; }
  FILE *f = fopen(path, "rb");
  if (!f) { fprintf(out, "core run: cannot open the ROM\n"); return 2; }
  fseek(f, 0, SEEK_END); const long n = ftell(f); fseek(f, 0, SEEK_SET);
  uint8_t *rom = n > 0 ? malloc((size_t)n) : NULL;
  const int got = rom && fread(rom, 1, (size_t)n, f) == (size_t)n;
  fclose(f);
  if (!got) { free(rom); fprintf(out, "core run: cannot read the ROM\n"); return 2; }
  CoreRunResult *r = calloc(1, sizeof *r);
  if (!r) { free(rom); return 2; }
#ifdef SNESRECOMP_GPU_PPU
  GpuPpu *gp = NULL; CoreVideoDrawer drawer = { gpu_draw, NULL, gpu == 2 };
  if (gpu) {
    char why[256] = "";
    if ((gp = gpu_ppu_create(GPU_PPU_PREFER_GPU, why, sizeof why))) { drawer.ctx = gp; vo.drawer = &drawer; }
    else fprintf(out, "gpu ppu: unavailable: %s; the software drawer draws\n", why);
  }
#endif
  const int ran = core_run_rom_video(rom, (size_t)n, &o, &vo, r);
  free(rom);
  int status = 2;
  if (!ran) fprintf(out, "core run: refused: %s\n", r->fail);
  else {
    fprintf(out, "core run: %ld bytes, %s, SRAM %u, model %s\n", n, map_name(r->cart_type), (unsigned)r->ram_size, o.model ? o.model : shape_model_current()->name);
    fprintf(out, "frames %u clock %llu steps %llu\n", r->frames, (unsigned long long)r->clock, (unsigned long long)r->steps);
    fprintf(out, "frame %016llx wram %016llx ppu %016llx log %016llx entries %llu\n", (unsigned long long)r->frame_hash, (unsigned long long)r->wram_hash,
            (unsigned long long)r->ppu_hash, (unsigned long long)r->log_hash, (unsigned long long)r->log_entries);
    for (unsigned i = 0; i < r->nhead; i++) {
      const QmEntry *e = &r->head[i];
      fprintf(out, "head %u: %llu %llu %02x %06x %u\n", i, (unsigned long long)e->start, (unsigned long long)e->length, (unsigned)e->kind, (unsigned)e->arg, (unsigned)e->reserved);
    }
    if (vo.dump_frame)
      fprintf(out, "dump %u %s: %s picture %016llx\n", vo.dump_frame, vo.dump_path, r->dumped > 0 ? "written" : r->dumped < 0 ? "failed" : "not reached",
              (unsigned long long)r->picture_hash);
#ifdef SNESRECOMP_GPU_PPU
    if (gp) {
      gpu_ppu_print_stats(gp, out);
      fprintf(out, "gpu verify: %s fields %u failed %u lines %llu mismatching %llu", gpu == 2 ? "on" : "off", r->drawer_fields, r->drawer_failed,
              (unsigned long long)r->drawer_verify_lines, (unsigned long long)r->drawer_mismatch_lines);
      if (r->drawer_mismatch_lines) fprintf(out, " first field %u line %u x %u software %06x gpu %06x", r->drawer_first_field, r->drawer_first_line, r->drawer_first_x,
                                            (unsigned)r->drawer_first_software, (unsigned)r->drawer_first_drawer);
      fprintf(out, "\n");
      if ((r->drawer_mismatch_lines || r->drawer_failed) && r->ok) { r->ok = 0; snprintf(r->fail, sizeof r->fail, "the GPU PPU's picture differs from the software drawer's, or it could not draw"); }
    }
#endif
    if (!r->ok) fprintf(out, "failed: %s at clock %llu pc %06x\n", r->fail[0] ? r->fail : "frames not reached", (unsigned long long)r->clock, (unsigned)r->pc);
    status = r->ok ? 0 : 1;
  }
  free(r);
#ifdef SNESRECOMP_GPU_PPU
  gpu_ppu_destroy(gp);
#endif
  return status;
}

int core_run_if_asked(int argc, char **argv) {
  int asked = getenv("SNESRECOMP_NEW_CORE_ROM") && *getenv("SNESRECOMP_NEW_CORE_ROM");
  for (int i = 1; i < argc; i++) if (!strcmp(argv[i], "--new-core-run")) asked = 1;
  return asked ? core_run_main(argc, argv, stdout) : -1;
}
#else
typedef int core_run_disabled;
#endif

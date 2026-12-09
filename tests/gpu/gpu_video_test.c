#define _POSIX_C_SOURCE 200809L
/* The GPU PPU on the new core (designs/vulkan-ppu.md): the synthetic ROM of tests/core/video_test.c (mode 1, BG1 4bpp, 128 sprites, HDMA
 * CGRAM per line, a mid-field forced blank with VRAM/OAM/CGRAM uploads) run through core_run_rom_video with the GPU PPU as the field drawer,
 * three models. Checks:
 *   1. verify mode: every field drawn by the GPU and by the software drawer, byte for byte equal (0 mismatching lines), and the per-line
 *      reference of core_video still agrees; the GPU drew lines (this ROM uses only mode 1 and forced blank: no software line);
 *   2. GPU on (no software picture): the picture hash equals the software run's; the emulation is unaffected: frame checksum, WRAM and PPU
 *      hashes, S-CPU log hash and entry count, clock and steps are those of a run without video;
 *   3. the CLI: core_run_main --gpu-ppu verify exits 0 and reports 0 mismatching lines.
 * No Vulkan device at all: a SKIP line with the reason, exit 0. */
#define CORE_VIDEO_TEST_SCENES_ONLY
#include "../core/video_test.c"
#include "gpu_ppu.h"

static int gpu_draw(void *ctx, const Ppu *origin, SnesRasterImageReadLine *read, const void *rctx, unsigned rows, const uint8_t *force_sw, uint32_t *out) {
  return gpu_ppu_draw(ctx, origin, read, rctx, rows, force_sw, out);
}

static void gpu_model(GpuPpu *g, const char *model, const uint8_t *rom) {
  Seen *s = calloc(1, sizeof *s);
  CoreRunOpts o = { .frames = NF, .log_head = 4, .model = model };
  CoreRunResult *off = calloc(1, sizeof *off), *sw = calloc(1, sizeof *sw), *ver = calloc(1, sizeof *ver), *on = calloc(1, sizeof *on);
  CoreVideoDrawer dv = { gpu_draw, g, 1 }, don = { gpu_draw, g, 0 };
  CoreRunVideo vsw = { 0, NULL, 0, on_field, s, NULL }, vver = { 0, NULL, 1, on_field, s, &dv }, von = { 0, NULL, 0, on_field, s, &don };
  GpuPpuStats a, b;
  CHECK(core_run_rom(rom, ROM_SIZE, &o, off) == 1 && off->ok);
  CHECK(core_run_rom_video(rom, ROM_SIZE, &o, &vsw, sw) == 1 && sw->ok);
  gpu_ppu_stats(g, &a);
  CHECK(core_run_rom_video(rom, ROM_SIZE, &o, &vver, ver) == 1 && ver->ok);
  gpu_ppu_stats(g, &b);
  /* 1. verify */
  CHECK(ver->drawer_fields >= NF - 1 && ver->drawer_failed == 0 && ver->drawer_verify_lines >= (uint64_t)(NF - 1) * H);
  if (ver->drawer_mismatch_lines)
    fprintf(stderr, "  [%s] gpu verify: %llu of %llu lines differ; first field %u line %u x %u software %06x gpu %06x\n", model,
            (unsigned long long)ver->drawer_mismatch_lines, (unsigned long long)ver->drawer_verify_lines, ver->drawer_first_field, ver->drawer_first_line,
            ver->drawer_first_x, (unsigned)ver->drawer_first_software, (unsigned)ver->drawer_first_drawer);
  CHECK(ver->drawer_mismatch_lines == 0);
  CHECK(ver->verify_mismatch_lines == 0 && ver->verify_lines >= (uint64_t)(NF - 1) * H);
  CHECK(b.lines_gpu - a.lines_gpu >= (uint64_t)(NF - 1) * H && b.lines_sw == a.lines_sw && b.lines_blank > a.lines_blank);
  CHECK(ver->picture_hash == sw->picture_hash);
  /* 2. GPU on */
  CHECK(core_run_rom_video(rom, ROM_SIZE, &o, &von, on) == 1 && on->ok);
  CHECK(on->drawer_fields >= NF - 1 && on->drawer_failed == 0 && on->picture_hash == sw->picture_hash);
  const CoreRunResult *runs[3] = { sw, ver, on };
  for (int i = 0; i < 3; i++) {
    const CoreRunResult *r = runs[i];
    CHECK(r->frame_hash == off->frame_hash && r->wram_hash == off->wram_hash && r->ppu_hash == off->ppu_hash && r->log_hash == off->log_hash);
    CHECK(r->log_entries == off->log_entries && r->clock == off->clock && r->steps == off->steps && r->frames == off->frames);
  }
  printf("  [%s] gpu: %u fields verified (%llu lines, %llu on the GPU), picture %016llx = software\n", model, ver->drawer_fields,
         (unsigned long long)ver->drawer_verify_lines, (unsigned long long)(b.lines_gpu - a.lines_gpu), (unsigned long long)on->picture_hash);
  free(s); free(off); free(sw); free(ver); free(on);
}

int main(void) {
  char why[256] = "";
  GpuPpu *g = gpu_ppu_create(GPU_PPU_PREFER_CPU, why, sizeof why);
  if (!g) {
    printf("SKIP gpu video: no usable Vulkan device (%s). Nothing was compared.\n", why);
    return 0;
  }
  printf("gpu video: device %s\n", gpu_ppu_device_name(g));
  uint8_t *rom = make_rom();
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) gpu_model(g, models[i], rom);
  gpu_ppu_destroy(g);
  /* 3. the CLI (it opens its own device: SNESRECOMP_GPU_DEVICE picks it) */
  char path[] = "/tmp/gpu_video_rom_XXXXXX", log[64];
  const int fd = mkstemp(path);
  CHECK(fd >= 0 && write(fd, rom, ROM_SIZE) == ROM_SIZE); close(fd);
  snprintf(log, sizeof log, "%s.log", path);
  char fr[8]; snprintf(fr, sizeof fr, "%u", NF);
  char *argv[] = { "core_run", "--frames", fr, "--model", "bsnes", "--gpu-ppu", "verify", path, NULL };
  FILE *out = fopen(log, "w+");
  CHECK(out && core_run_main(8, argv, out) == 0);
  if (out) {
    rewind(out);
    char line[512]; int verified = 0;
    while (fgets(line, sizeof line, out)) {
      if (!strncmp(line, "gpu verify: on", 14)) { verified = strstr(line, "mismatching 0") != NULL; printf("  cli: %s", line); }
      if (!strncmp(line, "gpu ppu: unavailable", 20)) printf("  cli: %s", line);
    }
    CHECK(verified);
    fclose(out);
  }
  unlink(log); unlink(path);
  free(rom);
  if (g_fail) { fprintf(stderr, "gpu video: %d failures\n", g_fail); return 1; }
  printf("gpu video: ok\n");
  return 0;
}
